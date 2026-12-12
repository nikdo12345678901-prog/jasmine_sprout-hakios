/*
 * Touchscreen driver for Xiaomi Mi A2 (jasmine-sprout, SDM660):
 * Novatek NT36672A in-cell TDDI controller on BLSP1 I2C1 (I2C address 0x01).
 *
 * Activated by boot-arg touchscreen=1 (optional: touch_poll_us=N, touch_debug=1).
 * Posts multi-touch samples to /dev/hakios-touch (sys/hakios.input.h).
 *
 * Hardware map (from jasmine_sprout.dtb and u-boot pinctrl-sdm660.c):
 *   TLMM SOUTH  0x03100000: gpio2 = I2C1 SDA (+0x2000), gpio3 = I2C1 SCL (+0x3000)
 *   TLMM NORTH  0x03900000: gpio66 = TS reset (+0x42000, active-low), gpio67 = TS IRQ (+0x43000)
 *   Power: PM660 L11 (iovcc-supply) is shared with the display panel and already enabled by ABL.
 *
 * Uses open-drain bit-banged I2C (~200-250 kHz timed via mach_absolute_time) directly on TLMM
 * GPIOs so it needs no GCC clock or QUP DMA setup.
 *
 * Protocol (Linux drivers/input/touchscreen/novatek-nvt-ts.c):
 *   Reg 0x78 (16 bytes): parameters (BE16 width @ +4, BE16 height @ +6, max_touches @ +9,
 *                        wake_type @ +12, chip_id @ +14)
 *   Reg 0x00 (max_touches * 6 bytes): 6-byte slots:
 *     byte 0: [7:3] = 1-based touch ID (1..10), [2:0] = state (1=NEW, 2=UPDATE, 3=RELEASE)
 *     byte 1: X[11:4]
 *     byte 2: Y[11:4]
 *     byte 3: [7:4] = X[3:0], [3:0] = Y[3:0]
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <pexpert/pexpert.h>
#include <sys/hakios.input.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern kern_return_t thread_terminate(thread_t thread);
extern void hakios_tl(const char *format, ...) __printflike(1, 2);

/* SDM660 TLMM tiles and pins */
#define TLMM_SOUTH_PHYS         0x03100000UL
#define TLMM_SOUTH_SIZE         0x10000UL
#define TLMM_NORTH_PHYS         0x03900000UL
#define TLMM_NORTH_SIZE         0x50000UL

#define PIN_SDA                 2       /* SOUTH */
#define PIN_SCL                 3       /* SOUTH */
#define PIN_RST                 66      /* NORTH, active-low */
#define PIN_INT                 67      /* NORTH */

#define GPIO_PULL_NONE          0u
#define GPIO_PULL_DOWN          1u
#define GPIO_PULL_UP            3u
#define GPIO_OE                 (1u << 9)

#define NVT_I2C_ADDR            0x01u
#define NVT_REG_TOUCH_START     0x00u
#define NVT_REG_PARAMS_START    0x78u
#define NVT_PARAMS_SIZE         16u
#define NVT_TOUCH_SIZE          6u
#define NVT_MAX_TOUCHES         10u

#define NVT_STATE_NEW           1u
#define NVT_STATE_UPDATE        2u
#define NVT_STATE_RELEASE       3u

static vm_offset_t tlmm_south;
static vm_offset_t tlmm_north;
static uint64_t ticks_half_bit;
static uint32_t nvt_width = 1080;
static uint32_t nvt_height = 2160;
static uint32_t nvt_max_touches = NVT_MAX_TOUCHES;
static uint32_t nvt_poll_us = 8000;
static uint32_t nvt_debug = 0;
static uint32_t nvt_force_reset = 0;

static inline uint32_t
rd32(vm_offset_t addr)
{
	return *(volatile uint32_t *)addr;
}

static inline void
wr32(vm_offset_t addr, uint32_t val)
{
	*(volatile uint32_t *)addr = val;
}

static inline vm_offset_t
pin_base(unsigned pin)
{
	if (pin == PIN_SDA || pin == PIN_SCL) {
		return tlmm_south + (vm_offset_t)pin * 0x1000UL;
	}
	return tlmm_north + (vm_offset_t)pin * 0x1000UL;
}

static inline void
gpio_cfg(unsigned pin, unsigned pull, unsigned ma, bool output)
{
	uint32_t drv = ma >= 2 ? ((ma / 2 - 1) & 7u) : 0u;
	wr32(pin_base(pin), (pull & 3u) | (drv << 6) | (output ? GPIO_OE : 0u));
	__asm__ volatile ("dsb sy" ::: "memory");
}

static inline void
gpio_out(unsigned pin, bool high)
{
	wr32(pin_base(pin) + 4, high ? 2u : 0u);
	__asm__ volatile ("dsb sy" ::: "memory");
}

static inline bool
gpio_in(unsigned pin)
{
	return (rd32(pin_base(pin) + 4) & 1u) != 0;
}

static void
busy_wait_ticks(uint64_t ticks)
{
	uint64_t end = mach_absolute_time() + ticks;
	while (mach_absolute_time() < end) {
		__builtin_arm_yield();
	}
}

static void
sleep_us(uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

static void
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

/* ---- Open-drain bit-banged I2C on GPIO2 (SDA) / GPIO3 (SCL) ---- */

static inline void
sda_low(void)
{
	gpio_out(PIN_SDA, false);
	gpio_cfg(PIN_SDA, GPIO_PULL_UP, 2, true);
}

static inline void
sda_high(void)
{
	gpio_cfg(PIN_SDA, GPIO_PULL_UP, 2, false);
}

static inline bool
sda_get(void)
{
	return gpio_in(PIN_SDA);
}

static inline void
scl_low(void)
{
	gpio_out(PIN_SCL, false);
	gpio_cfg(PIN_SCL, GPIO_PULL_UP, 2, true);
}

static inline bool
scl_high(void)
{
	gpio_cfg(PIN_SCL, GPIO_PULL_UP, 2, false);
	uint64_t deadline = mach_absolute_time() + ticks_half_bit * 1000ULL;
	while (!gpio_in(PIN_SCL)) {
		if (mach_absolute_time() >= deadline) {
			return false;
		}
	}
	return true;
}

static inline void
i2c_delay(void)
{
	busy_wait_ticks(ticks_half_bit);
}

static void
i2c_start(void)
{
	sda_high();
	scl_high();
	i2c_delay();
	sda_low();
	i2c_delay();
	scl_low();
	i2c_delay();
}

static void
i2c_stop(void)
{
	sda_low();
	i2c_delay();
	scl_high();
	i2c_delay();
	sda_high();
	i2c_delay();
}

static void
i2c_recover(void)
{
	sda_high();
	scl_high();
	i2c_delay();
	for (int i = 0; i < 9 && !sda_get(); i++) {
		scl_low();
		i2c_delay();
		scl_high();
		i2c_delay();
	}
	i2c_stop();
}

static bool
i2c_write_byte(uint8_t byte)
{
	for (int bit = 7; bit >= 0; bit--) {
		if ((byte >> bit) & 1u) {
			sda_high();
		} else {
			sda_low();
		}
		i2c_delay();
		if (!scl_high()) {
			return false;
		}
		i2c_delay();
		scl_low();
	}
	/* Release SDA for ACK bit */
	sda_high();
	i2c_delay();
	if (!scl_high()) {
		return false;
	}
	i2c_delay();
	bool ack = !sda_get();
	scl_low();
	i2c_delay();
	return ack;
}

static bool
i2c_read_byte(uint8_t *out, bool send_ack)
{
	uint8_t val = 0;

	sda_high();
	for (int bit = 7; bit >= 0; bit--) {
		i2c_delay();
		if (!scl_high()) {
			return false;
		}
		i2c_delay();
		if (sda_get()) {
			val |= (uint8_t)(1u << bit);
		}
		scl_low();
	}
	if (send_ack) {
		sda_low();
	} else {
		sda_high();
	}
	i2c_delay();
	if (!scl_high()) {
		return false;
	}
	i2c_delay();
	scl_low();
	sda_high();
	i2c_delay();
	*out = val;
	return true;
}

static bool
i2c_probe_addr(uint8_t addr)
{
	i2c_start();
	bool ok = i2c_write_byte((uint8_t)(addr << 1));
	i2c_stop();
	return ok;
}

static bool
i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *buf, unsigned len)
{
	i2c_start();
	if (!i2c_write_byte((uint8_t)(addr << 1))) {
		i2c_stop();
		return false;
	}
	if (!i2c_write_byte(reg)) {
		i2c_stop();
		return false;
	}
	/* Repeated START */
	i2c_start();
	if (!i2c_write_byte((uint8_t)((addr << 1) | 1u))) {
		i2c_stop();
		return false;
	}
	for (unsigned i = 0; i < len; i++) {
		if (!i2c_read_byte(&buf[i], i + 1 < len)) {
			i2c_stop();
			return false;
		}
	}
	i2c_stop();
	return true;
}

static void
i2c_scan_bus(void)
{
	printf("nvt_ts: scanning I2C1 (gpio2/gpio3):");
	int found = 0;
	for (uint8_t a = 1; a < 0x78; a++) {
		if (i2c_probe_addr(a)) {
			printf(" 0x%02x", a);
			found++;
		}
	}
	printf(" (%d found)\n", found);
}

/* ---- Novatek NT36672A polling thread ---- */

static void
nvt_ts_thread(__unused void *arg, __unused wait_result_t wr_unused)
{
	uint8_t params[NVT_PARAMS_SIZE];
	uint8_t buf[NVT_MAX_TOUCHES * NVT_TOUCH_SIZE];
	uint32_t prev_down = 0;
	uint32_t last_x[NVT_MAX_TOUCHES] = { 0 };
	uint32_t last_y[NVT_MAX_TOUCHES] = { 0 };
	uint32_t logged_events = 0;
	uint32_t read_errors = 0;

	tlmm_south = ml_io_map(TLMM_SOUTH_PHYS, TLMM_SOUTH_SIZE);
	tlmm_north = ml_io_map(TLMM_NORTH_PHYS, TLMM_NORTH_SIZE);
	if (tlmm_south == 0 || tlmm_north == 0) {
		printf("nvt_ts: failed to map SDM660 TLMM tiles\n");
		thread_terminate(current_thread());
		return;
	}

	/* Compute ~2.5 us half-bit delay (~200 kHz I2C clock) */
	nanoseconds_to_absolutetime(2500, &ticks_half_bit);
	if (ticks_half_bit == 0) {
		ticks_half_bit = 48;
	}

	hakios_tl("nvt_ts: initial TLMM gpio2(SDA)=%#x/%u gpio3(SCL)=%#x/%u gpio66(RST)=%#x/%u gpio67(INT)=%#x/%u\n",
	    rd32(pin_base(PIN_SDA)), gpio_in(PIN_SDA),
	    rd32(pin_base(PIN_SCL)), gpio_in(PIN_SCL),
	    rd32(pin_base(PIN_RST)), gpio_in(PIN_RST),
	    rd32(pin_base(PIN_INT)), gpio_in(PIN_INT));

	/* Configure INT pin as input with pull-up, and release I2C lines */
	gpio_cfg(PIN_INT, GPIO_PULL_UP, 2, false);
	i2c_recover();

	hakios_tl("nvt_ts: after I2C idle: SDA=%u SCL=%u RST=%u INT=%u\n",
	    gpio_in(PIN_SDA), gpio_in(PIN_SCL), gpio_in(PIN_RST), gpio_in(PIN_INT));

	bool ok = false;
	if (!nvt_force_reset) {
		ok = i2c_read_reg(NVT_I2C_ADDR, NVT_REG_PARAMS_START, params, NVT_PARAMS_SIZE);
	}
	if (!ok && !nvt_force_reset) {
		hakios_tl("nvt_ts: 0x%02x NACK before reset; releasing gpio66 (RST) HIGH\n", NVT_I2C_ADDR);
		gpio_out(PIN_RST, true);
		gpio_cfg(PIN_RST, GPIO_PULL_UP, 16, true);
		sleep_ms(120);
		i2c_recover();
		ok = i2c_read_reg(NVT_I2C_ADDR, NVT_REG_PARAMS_START, params, NVT_PARAMS_SIZE);
	}
	if (!ok) {
		hakios_tl("nvt_ts: pulsing gpio66 (RST) LOW 10ms -> HIGH 150ms\n");
		gpio_out(PIN_RST, false);
		gpio_cfg(PIN_RST, GPIO_PULL_NONE, 16, true);
		sleep_ms(10);
		gpio_out(PIN_RST, true);
		sleep_ms(150);
		i2c_recover();
		ok = i2c_read_reg(NVT_I2C_ADDR, NVT_REG_PARAMS_START, params, NVT_PARAMS_SIZE);
	}
	if (!ok) {
		hakios_tl("nvt_ts: 0x%02x did not respond; running bus scan\n", NVT_I2C_ADDR);
		i2c_scan_bus();
		thread_terminate(current_thread());
		return;
	}

	hakios_tl("nvt_ts: params[0x78..0x87]: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x\n",
	    params[0], params[1], params[2], params[3], params[4], params[5], params[6], params[7],
	    params[8], params[9], params[10], params[11], params[12], params[13], params[14], params[15]);

	uint32_t w = ((uint32_t)params[4] << 8) | params[5];
	uint32_t h = ((uint32_t)params[6] << 8) | params[7];
	uint32_t mt = params[9];
	if (w >= 200 && w <= 4096) {
		nvt_width = w;
	}
	if (h >= 200 && h <= 4096) {
		nvt_height = h;
	}
	if (mt >= 1 && mt <= NVT_MAX_TOUCHES) {
		nvt_max_touches = mt;
	}
	hakios_tl("nvt_ts: Novatek NT36672A online: %ux%u, max_touches=%u, wake_type=0x%02x, chip_id=0x%02x, poll=%u us\n",
	    nvt_width, nvt_height, nvt_max_touches, params[12], params[14], nvt_poll_us);

	unsigned read_len = nvt_max_touches * NVT_TOUCH_SIZE;
	uint8_t prev_raw[18] = { 0 };
	uint32_t polls = 0, raw_changes = 0, int_lo = 0, int_hi = 0, total_errs = 0;
	uint64_t last_seen_tick[NVT_MAX_TOUCHES] = { 0 };
	uint64_t release_ticks = 0;
	nanoseconds_to_absolutetime(35ULL * NSEC_PER_MSEC, &release_ticks);

	for (;;) {
		bool int_val = gpio_in(PIN_INT);
		if (int_val) {
			int_hi++;
		} else {
			int_lo++;
		}
		if (!i2c_read_reg(NVT_I2C_ADDR, NVT_REG_TOUCH_START, buf, read_len)) {
			read_errors++;
			total_errs++;
			if (read_errors <= 5 || (read_errors % 100) == 0) {
				hakios_tl("nvt_ts: read error #%u (SDA=%u SCL=%u INT=%u)\n", read_errors, gpio_in(PIN_SDA), gpio_in(PIN_SCL), int_val);
			}
			i2c_recover();
			sleep_ms(10);
			continue;
		}
		read_errors = 0;
		polls++;

		if (nvt_debug) {
			if (polls == 1 || (raw_changes < 40 && memcmp(buf, prev_raw, 18) != 0)) {
				memcpy(prev_raw, buf, 18);
				raw_changes++;
				hakios_tl("nvt_ts: raw#%u INT=%u: %02x %02x %02x %02x %02x %02x | %02x %02x %02x %02x %02x %02x\n",
				    raw_changes, int_val,
				    buf[0], buf[1], buf[2], buf[3], buf[4], buf[5],
				    buf[6], buf[7], buf[8], buf[9], buf[10], buf[11]);
			}
		}

		/*
		 * NT36672A clears its touch register buffer to 0xff (or 0x77 idle/ESD)
		 * once read, until the next hardware scan frame (~12-16 ms later).
		 * Ignore empty/0x77 frames for release until release_ticks (35 ms) have
		 * elapsed without seeing a finger; if a frame DOES report active fingers
		 * or explicit NVT_STATE_RELEASE, lift missing/released fingers right away.
		 */
		uint64_t now = mach_absolute_time();
		uint32_t seen_down = 0;
		uint32_t explicit_up = 0;
		bool any_valid_slot = false;

		if (buf[0] != 0x77) {
			for (unsigned i = 0; i < nvt_max_touches; i++) {
				const uint8_t *t = &buf[i * NVT_TOUCH_SIZE];
				uint8_t b0 = t[0];
				if (b0 == 0x00 || b0 == 0xff || b0 == 0x77) {
					continue;
				}
				uint32_t id = (uint32_t)(b0 >> 3);
				uint32_t state = (uint32_t)(b0 & 0x07u);
				if (id == 0 || id > NVT_MAX_TOUCHES) {
					continue;
				}
				uint32_t finger = id - 1;
				any_valid_slot = true;

				if (state == NVT_STATE_NEW || state == NVT_STATE_UPDATE) {
					uint32_t rx = ((uint32_t)t[1] << 4) | (uint32_t)(t[3] >> 4);
					uint32_t ry = ((uint32_t)t[2] << 4) | (uint32_t)(t[3] & 0x0fu);
					if (rx >= nvt_width) {
						rx = nvt_width - 1;
					}
					if (ry >= nvt_height) {
						ry = nvt_height - 1;
					}
					uint32_t sx = (rx * 65535u) / (nvt_width > 1 ? nvt_width - 1 : 1);
					uint32_t sy = (ry * 65535u) / (nvt_height > 1 ? nvt_height - 1 : 1);

					seen_down |= (1u << finger);
					last_seen_tick[finger] = now;
					if ((prev_down & (1u << finger)) == 0) {
						last_x[finger] = sx;
						last_y[finger] = sy;
						hakios_touch_post(HAKIOS_TOUCH_DOWN, finger, sx, sy);
						if (nvt_debug || logged_events < 12) {
							logged_events++;
							hakios_tl("nvt_ts: DOWN f=%u raw=(%u,%u) scaled=(%u,%u)\n", finger, rx, ry, sx, sy);
						}
					} else if (sx != last_x[finger] || sy != last_y[finger]) {
						last_x[finger] = sx;
						last_y[finger] = sy;
						hakios_touch_post(HAKIOS_TOUCH_MOVE, finger, sx, sy);
					}
				} else if (state == NVT_STATE_RELEASE) {
					explicit_up |= (1u << finger);
				}
			}
		}

		uint32_t new_down = prev_down | seen_down;
		uint32_t to_lift = explicit_up & new_down;
		if (any_valid_slot) {
			/* Real touch report arrived: any previously down finger absent from it lifted. */
			to_lift |= (prev_down & ~seen_down);
		} else if (prev_down != 0) {
			/* Empty/0xff/0x77 poll between frames: lift only fingers silent > 35 ms. */
			for (uint32_t f = 0; f < NVT_MAX_TOUCHES; f++) {
				if ((prev_down & (1u << f)) && (now - last_seen_tick[f] >= release_ticks)) {
					to_lift |= (1u << f);
				}
			}
		}

		for (uint32_t f = 0; to_lift != 0 && f < NVT_MAX_TOUCHES; f++) {
			if (to_lift & (1u << f)) {
				new_down &= ~(1u << f);
				hakios_touch_post(HAKIOS_TOUCH_UP, f, last_x[f], last_y[f]);
				if (nvt_debug || logged_events < 12) {
					logged_events++;
					hakios_tl("nvt_ts: UP f=%u scaled=(%u,%u)\n", f, last_x[f], last_y[f]);
				}
			}
		}
		prev_down = new_down;

		/* Faster polling while fingers are touching for responsive gestures */
		uint32_t delay = prev_down != 0 && nvt_poll_us > 4000 ? 4000 : nvt_poll_us;
		sleep_us(delay);
	}
}

void
hakios_nvt_ts_init(void)
{
	uint32_t on = 0, poll = 0, dbg = 0, rst = 0;
	thread_t thread;

	if (!PE_parse_boot_argn("touchscreen", &on, sizeof(on)) || on == 0) {
		return;
	}
	if (PE_parse_boot_argn("touch_poll_us", &poll, sizeof(poll)) && poll >= 1000 && poll <= 50000) {
		nvt_poll_us = poll;
	}
	if (PE_parse_boot_argn("touch_debug", &dbg, sizeof(dbg)) && dbg != 0) {
		nvt_debug = 1;
	}
	if (PE_parse_boot_argn("touch_reset", &rst, sizeof(rst)) && rst != 0) {
		nvt_force_reset = 1;
	}
	if (kernel_thread_start(nvt_ts_thread, NULL, &thread) != KERN_SUCCESS) {
		printf("nvt_ts: cannot start polling thread\n");
		return;
	}
	thread_set_thread_name(thread, "hakios-nvt-ts");
	thread_deallocate(thread);
}
