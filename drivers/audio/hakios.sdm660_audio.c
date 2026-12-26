/*
 * Qualcomm SDM660 Audio & Bluetooth Hardware Bring-Up Driver for Xiaomi Mi A2 (jasmine-sprout).
 *
 * Hardware map (verified from devices/jasmine-sprout/prebuilt/device-tree.dtb):
 *   - TI TAS2557 SmartAmp speaker amplifier: I2C6 (GPIO 22 SDA / GPIO 23 SCL, CENTER), addr 0x4c,
 *     Reset GPIO 77 (NORTH, active-low), IRQ GPIO 73 (NORTH), Primary MI2S (GPIO 12..15, NORTH)
 *   - SDM660 ADSP (remoteproc@15700000, PAS ID 1): reserved RAM 0x92a00000 (30 MiB),
 *     SMEM partition (0, 2), SMP2P items 429 (ours) / 443 (theirs),
 *     APCS_IPC (0x17911008) bit 10 (SMP2P) / bit 9 (GLINK), GLINK channel "apr_audio_svc"
 *   - WCN3990 Bluetooth UART (serial@c1af000): GPIO 16..19 (CENTER, blsp_uart5)
 *
 * Boot-args:
 *   sdm660_audio=1  TLMM pin probe (MI2S, I2C6, BT UART), TI TAS2557 I2C ID probe, SMEM/ADSP check
 *   sdm660_audio=2  same + boot SDM660 ADSP (PAS 1 @ 0x92a00000), SMP2P, GLINK "apr_audio_svc", APR v2 ping
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/systm.h>
#include <sys/hakios.audio.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern void ml_io_unmap(vm_offset_t addr, vm_size_t sz);
extern uint64_t kvtophys(vm_offset_t va);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern void hakios_image_release(const char *dir, const char *name);
extern void hakios_tl(const char *format, ...) __printflike(1, 2);

/* ---- SDM660 Hardware Addresses ---- */
#define TLMM_CENTER_PHYS        0x03500000UL
#define TLMM_CENTER_SIZE        0x00020000UL
#define TLMM_NORTH_PHYS         0x03900000UL
#define TLMM_NORTH_SIZE         0x00050000UL

#define PIN_MI2S_SCK            12u     /* NORTH */
#define PIN_MI2S_WS             13u     /* NORTH */
#define PIN_MI2S_D0             14u     /* NORTH */
#define PIN_MI2S_D1             15u     /* NORTH */
#define PIN_BT_TX               16u     /* CENTER */
#define PIN_BT_RX               17u     /* CENTER */
#define PIN_BT_CTS              18u     /* CENTER */
#define PIN_BT_RTS              19u     /* CENTER */
#define PIN_I2C6_SDA            22u     /* CENTER */
#define PIN_I2C6_SCL            23u     /* CENTER */
#define PIN_TAS_IRQ             73u     /* NORTH */
#define PIN_TAS_RST             77u     /* NORTH, active-low */

#define GPIO_OE                 (1u << 9)
#define TAS2557_I2C_ADDR        0x4cu

#define ADSP_MEM_PHYS           0x92a00000UL
#define ADSP_MEM_SIZE           0x01e00000UL    /* 30 MiB */
#define PAS_ADSP                1u

#define SMEM_PHYS               0x86000000UL
#define SMEM_SIZE               0x00200000u
#define SMEM_CANARY             0xa5a5u
#define SMEM_HOST_APPS          0u
#define SMEM_HOST_LPASS         2u

#define ITEM_ADSP_CRASH         423u
#define ITEM_SMP2P_OURS         429u
#define ITEM_SMP2P_THEIRS       443u
#define ITEM_GLINK_DESC         478u
#define ITEM_GLINK_OUR_Q        479u
#define ITEM_GLINK_THEIR_Q      480u

#define SMP2P_MAGIC             0x504d5324u     /* "$SMP" */
#define SMP2P_VERSION           1u
#define SMP2P_RESTART_ACKS      1u
#define SMP2P_RESTART_DONE      (1u << 0)
#define SMP2P_RESTART_ACK       (1u << 1)
#define DSP_FATAL               (1u << 0)
#define DSP_READY               (1u << 1)
#define DSP_HANDOVER            (1u << 2)
#define DSP_STOP_ACK            (1u << 3)

#define APCS_IPC_PHYS           0x17911000UL
#define APCS_IPC_REG            0x008u
#define APCS_IPC_ADSP_GLINK_BIT (1u << 9)
#define APCS_IPC_ADSP_SMP2P_BIT (1u << 10)

/* SCM PAS constants (SMC64 std SIP) */
#define SCM_64                  (1ULL << 30)
#define SCM_SIP                 (2ULL << 24)
#define SCM_CALL(svc, cmd)      (((uint64_t)(svc) << 8) | (cmd))
#define SCM_PAS_INIT_IMAGE      SCM_CALL(2, 1)
#define SCM_PAS_MEM_SETUP       SCM_CALL(2, 2)
#define SCM_PAS_AUTH_AND_RESET  SCM_CALL(2, 5)
#define SCM_PAS_SHUTDOWN        SCM_CALL(2, 6)
#define SCM_PAS_IS_SUPPORTED    SCM_CALL(2, 7)
#define SCM_ONE_VALUE           1ULL
#define SCM_THREE_VALUES        3ULL
#define SCM_VALUE_AND_BUFFER    (2ULL | (2ULL << 6))
#define SCM_INTERRUPTED         1ULL

/* GLINK commands (Qualcomm glink_smem.c) */
#define GLINK_CMD_VERSION       0u
#define GLINK_CMD_VERSION_ACK   1u
#define GLINK_CMD_OPEN          2u
#define GLINK_CMD_CLOSE         3u
#define GLINK_CMD_OPEN_ACK      4u
#define GLINK_CMD_INTENT        5u
#define GLINK_CMD_RX_DONE       6u
#define GLINK_CMD_RX_INTENT_REQ 7u
#define GLINK_CMD_RX_INTENT_REQ_ACK 8u
#define GLINK_CMD_TX_DATA       9u
#define GLINK_CMD_CLOSE_ACK     11u
#define GLINK_CMD_TX_DATA_CONT  12u

/* APR v2 */
#define APR_DOMAIN_ADSP         4u
#define APR_DOMAIN_APPS         5u
#define APR_SVC_ADSP_CORE       3u
#define APR_MSG_TYPE_SEQ_CMD    2u
#define APR_MSG_TYPE_EVENT      0u
#define APR_HDR_FIELD(type, bytes) ((uint16_t)(((type) << 8) | (((bytes) / 4) << 4)))
#define AVCS_GET_VERSIONS       0x00012905u
#define AVCS_GET_VERSIONS_RSP   0x00012906u
#define AVCS_CMD_ADSP_GET_STATE 0x0001290cu
#define AVCS_RSP_ADSP_GET_STATE 0x0001290du

#define APR_SVC_AFE                             4u
#define APR_SVC_ASM                             7u
#define APR_SVC_ADM                             8u
#define APR_BASIC_RSP_RESULT                    0x000110e8u
#define AFE_PORT_ID_PRIMARY_MI2S_RX             0x1000u
#define AFE_PORT_CMD_DEVICE_START               0x000100e5u
#define AFE_PORT_CMD_DEVICE_STOP                0x000100e6u
#define AFE_PORT_CMD_SET_PARAM_V2               0x000100efu
#define AFE_SVC_CMD_SET_PARAM                   0x000100f3u

/* ADM / ASM opcodes (identical to drivers/audio/hakios.sound.c) */
#define ADM_CMD_DEVICE_OPEN_V5                  0x00010326u
#define ADM_CMDRSP_DEVICE_OPEN_V5               0x00010329u
#define ADM_CMD_DEVICE_CLOSE_V5                 0x00010327u
#define ADM_CMD_MATRIX_MAP_ROUTINGS_V5          0x00010325u
#define ADM_PATH_PLAYBACK                       1u
#define ADM_MATRIX_AUDIO_RX                     0u
#define ADM_TOPOLOGY_NONE                       0x00010312u

#define ASM_CMD_SHARED_MEM_MAP_REGIONS          0x00010d92u
#define ASM_CMDRSP_SHARED_MEM_MAP_REGIONS       0x00010d93u
#define ASM_CMD_SHARED_MEM_UNMAP_REGIONS        0x00010d94u
#define ASM_STREAM_CMD_OPEN_WRITE_V3            0x00010db3u
#define ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2        0x00010d98u
#define ASM_SESSION_CMD_RUN_V2                  0x00010daau
#define ASM_DATA_CMD_WRITE_V2                   0x00010dabu
#define ASM_DATA_EVENT_WRITE_DONE_V2            0x00010d99u
#define ASM_SESSION_EVENT_RX_UNDERFLOW          0x00010c17u
#define ASM_STREAM_CMD_CLOSE                    0x00010bcdu
#define ASM_TOPOLOGY_NONE                       0x00010c68u
#define ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2      0x00010da5u
#define ASM_SHMEM_4K_POOL                       3u
#define ASM_SESSION_ID                          1u
#define ASM_STREAM_PORT                         ((ASM_SESSION_ID << 8) | 1u)
#define ASM_WRITE_TOKEN_MASK                    0x80000000u

static volatile uint32_t g_asm_write_done, g_asm_write_err, g_asm_underflow, g_asm_returned;

struct smem_toc_hdr { uint8_t magic[4]; uint32_t version, count, reserved[5]; };
struct smem_toc_entry { uint32_t offset, size, flags; uint16_t host0, host1; uint32_t cacheline, reserved[7]; };
struct smem_prt_hdr { uint8_t magic[4]; uint16_t host0, host1; uint32_t size, free_uncached, free_cached, reserved[3]; };
struct smem_item_hdr { uint16_t canary, item; uint32_t size; uint16_t pad_data, pad_hdr; uint32_t reserved; };
struct smp2p_entry { char name[16]; uint32_t value; };
struct smp2p_item {
	uint32_t magic, version;
	uint16_t local_pid, remote_pid, total_entries, valid_entries;
	uint32_t flags;
	struct smp2p_entry entry[16];
};

struct elf32_hdr {
	uint8_t  ident[16];
	uint16_t type, machine;
	uint32_t version, entry, phoff, shoff, flags;
	uint16_t ehsize, phentsize, phnum, shentsize, shnum, shstrndx;
};
struct elf32_phdr {
	uint32_t type, offset, vaddr, paddr, filesz, memsz, flags, align;
};

struct glink_msg {
	uint16_t cmd;
	uint16_t param1;
	uint32_t param2;
	uint8_t  data[];
} __attribute__((packed));

struct apr_hdr {
	uint16_t field;
	uint16_t size;
	uint8_t  from_svc;
	uint8_t  from_domain;
	uint16_t from_port;
	uint8_t  to_svc;
	uint8_t  to_domain;
	uint16_t to_port;
	uint32_t token;
	uint32_t opcode;
} __attribute__((packed));

static vm_offset_t g_tlmm_center, g_tlmm_north, g_apcs_ipc;
static volatile uint8_t *g_smem;
static uint32_t g_lpass_prt_off, g_lpass_prt_sz, g_lpass_prt_cl;
static uint32_t g_smp2p_ours_off;
static bool g_smp2p_agreed, g_smp2p_restart_acked;
static bool g_adsp_booted;
static uint64_t g_i2c_half_ticks;

/* GLINK state for LPASS */
static uint32_t g_gl_desc_off, g_gl_tx_off, g_gl_tx_sz, g_gl_rx_off, g_gl_rx_sz;
static bool g_gl_ver_acked;
static uint16_t g_apr_lcid = 1, g_apr_rcid;
static bool g_apr_local_open, g_apr_remote_open;
struct gl_intent {
	uint32_t id, size;
	bool     valid, busy;
};
static struct gl_intent g_tx_int[32];
static uint32_t g_apr_rx_iid_next = 1;
static uint32_t g_apr_wait_token;
static uint32_t g_apr_last_opcode, g_apr_last_token;
static uint8_t  g_apr_last_payload[512];
static uint32_t g_apr_last_plen;
static bool     g_apr_got_rsp;

static inline uint32_t rd32(vm_offset_t a) { return *(volatile uint32_t *)a; }
static inline void     wr32(vm_offset_t a, uint32_t v) { *(volatile uint32_t *)a = v; }
static inline void     dsb_sy(void) { __asm__ volatile ("dsb sy" ::: "memory"); }

static void
sleep_ms(uint32_t ms)
{
	delay_for_interval(ms, NSEC_PER_MSEC);
}

static void
io_zero(vm_offset_t dst, size_t len)
{
	size_t i = 0;
	if ((dst & 7u) == 0) {
		volatile uint64_t *p = (volatile uint64_t *)dst;
		for (; i + 8u <= len; i += 8u) {
			p[i / 8u] = 0ULL;
		}
	}
	volatile uint8_t *b = (volatile uint8_t *)dst;
	for (; i < len; i++) {
		b[i] = 0;
	}
}

static void
io_copy(vm_offset_t dst, const uint8_t *src, size_t len)
{
	size_t i = 0;
	if ((dst & 7u) == 0) {
		volatile uint64_t *p = (volatile uint64_t *)dst;
		for (; i + 8u <= len; i += 8u) {
			uint64_t w;
			memcpy(&w, src + i, 8u);
			p[i / 8u] = w;
		}
	}
	volatile uint8_t *b = (volatile uint8_t *)dst;
	for (; i < len; i++) {
		b[i] = src[i];
	}
}

/* ---- TLMM GPIO & bit-banged I2C6 (GPIO 22 SDA / GPIO 23 SCL, CENTER) ---- */

static inline vm_offset_t
gpio_base(unsigned pin)
{
	if (pin >= 16 && pin <= 23) {
		return g_tlmm_center + (vm_offset_t)pin * 0x1000UL;
	}
	return g_tlmm_north + (vm_offset_t)pin * 0x1000UL;
}

static inline void
gpio_cfg(unsigned pin, unsigned pull, unsigned ma, bool out)
{
	uint32_t drv = ma >= 2 ? ((ma / 2 - 1) & 7u) : 0u;
	wr32(gpio_base(pin), (pull & 3u) | (drv << 6) | (out ? GPIO_OE : 0u));
	dsb_sy();
}

static inline void
gpio_out(unsigned pin, bool high)
{
	wr32(gpio_base(pin) + 4, high ? 2u : 0u);
	dsb_sy();
}

static inline bool
gpio_in(unsigned pin)
{
	return (rd32(gpio_base(pin) + 4) & 1u) != 0;
}

static void
i2c_wait(void)
{
	uint64_t end = mach_absolute_time() + g_i2c_half_ticks;
	while (mach_absolute_time() < end) {
	}
}

static inline void i2c_sda_hi(void) { gpio_cfg(PIN_I2C6_SDA, 3, 2, false); }
static inline void i2c_sda_lo(void) { gpio_out(PIN_I2C6_SDA, false); gpio_cfg(PIN_I2C6_SDA, 0, 2, true); }
static inline void i2c_scl_hi(void) {
	gpio_cfg(PIN_I2C6_SCL, 3, 2, false);
	uint64_t end = mach_absolute_time() + g_i2c_half_ticks * 40;
	while (!gpio_in(PIN_I2C6_SCL) && mach_absolute_time() < end) {
	}
}
static inline void i2c_scl_lo(void) { gpio_out(PIN_I2C6_SCL, false); gpio_cfg(PIN_I2C6_SCL, 0, 2, true); }

static void
i2c_start(void)
{
	i2c_sda_hi(); i2c_scl_hi(); i2c_wait();
	i2c_sda_lo(); i2c_wait();
	i2c_scl_lo(); i2c_wait();
}

static void
i2c_stop(void)
{
	i2c_sda_lo(); i2c_wait();
	i2c_scl_hi(); i2c_wait();
	i2c_sda_hi(); i2c_wait();
}

static bool
i2c_write_byte(uint8_t byte)
{
	for (int b = 7; b >= 0; b--) {
		if (byte & (1u << b)) i2c_sda_hi(); else i2c_sda_lo();
		i2c_wait();
		i2c_scl_hi(); i2c_wait();
		i2c_scl_lo();
	}
	i2c_sda_hi(); i2c_wait();
	i2c_scl_hi(); i2c_wait();
	bool ack = !gpio_in(PIN_I2C6_SDA);
	i2c_scl_lo(); i2c_wait();
	return ack;
}

static uint8_t
i2c_read_byte(bool ack)
{
	uint8_t v = 0;
	i2c_sda_hi();
	for (int b = 7; b >= 0; b--) {
		i2c_wait();
		i2c_scl_hi(); i2c_wait();
		if (gpio_in(PIN_I2C6_SDA)) v |= (uint8_t)(1u << b);
		i2c_scl_lo();
	}
	if (ack) i2c_sda_lo(); else i2c_sda_hi();
	i2c_wait();
	i2c_scl_hi(); i2c_wait();
	i2c_scl_lo();
	i2c_sda_hi(); i2c_wait();
	return v;
}

static int
tas_wr(uint8_t reg, uint8_t val)
{
	i2c_start();
	bool ok = i2c_write_byte((TAS2557_I2C_ADDR << 1) | 0u) &&
	    i2c_write_byte(reg) && i2c_write_byte(val);
	i2c_stop();
	return ok ? 0 : EIO;
}

static int
tas_rd(uint8_t reg, uint8_t *val)
{
	i2c_start();
	if (!i2c_write_byte((TAS2557_I2C_ADDR << 1) | 0u) || !i2c_write_byte(reg)) {
		i2c_stop();
		return EIO;
	}
	i2c_start();
	if (!i2c_write_byte((TAS2557_I2C_ADDR << 1) | 1u)) {
		i2c_stop();
		return EIO;
	}
	*val = i2c_read_byte(false);
	i2c_stop();
	return 0;
}

static void
probe_pins_and_tas2557(void)
{
	static const struct { unsigned pin; const char *name; } pins[] = {
		{ PIN_MI2S_SCK, "MI2S_SCK" }, { PIN_MI2S_WS, "MI2S_WS" },
		{ PIN_MI2S_D0, "MI2S_D0" },   { PIN_MI2S_D1, "MI2S_D1" },
		{ PIN_BT_TX, "BT_UART_TX" },  { PIN_BT_RX, "BT_UART_RX" },
		{ PIN_BT_CTS, "BT_UART_CTS" },{ PIN_BT_RTS, "BT_UART_RTS" },
		{ PIN_I2C6_SDA, "I2C6_SDA" }, { PIN_I2C6_SCL, "I2C6_SCL" },
		{ PIN_TAS_IRQ, "TAS_IRQ" },   { PIN_TAS_RST, "TAS_RST" },
	};
	for (unsigned i = 0; i < sizeof(pins) / sizeof(pins[0]); i++) {
		uint32_t cfg = rd32(gpio_base(pins[i].pin));
		uint32_t io  = rd32(gpio_base(pins[i].pin) + 4);
		hakios_tl("sdm660_audio: pin gpio%u (%s): func=%u pull=%u oe=%u in=%u out=%u\n",
		    pins[i].pin, pins[i].name, (cfg >> 2) & 0xf, cfg & 3, (cfg >> 9) & 1, io & 1, (io >> 1) & 1);
	}

	/* Wake TI TAS2557 @ 0x4c by deasserting active-low reset (GPIO 77 HIGH), probe ID, then return to safe reset */
	uint32_t saved_sda = rd32(gpio_base(PIN_I2C6_SDA));
	uint32_t saved_scl = rd32(gpio_base(PIN_I2C6_SCL));
	uint32_t saved_rst = rd32(gpio_base(PIN_TAS_RST));

	gpio_out(PIN_TAS_RST, true);
	gpio_cfg(PIN_TAS_RST, 0, 2, true);
	sleep_ms(5);
	i2c_sda_hi();
	i2c_scl_hi();
	i2c_wait();

	uint8_t rev = 0, pwr1 = 0, pwr2 = 0, mute = 0;
	int err = tas_wr(0x00, 0x00);  /* Page 0 */
	if (err == 0) err = tas_wr(0x7f, 0x00); /* Book 0 */
	if (err == 0) err = tas_rd(0x7d, &rev);
	if (err == 0) {
		(void)tas_rd(0x04, &pwr1);
		(void)tas_rd(0x05, &pwr2);
		(void)tas_rd(0x07, &mute);
		hakios_tl("sdm660_audio: TI TAS2557 @ 0x4c FOUND! rev(0x7d)=%#x pwr1=%#x pwr2=%#x mute=%#x\n",
		    rev, pwr1, pwr2, mute);
	} else {
		hakios_tl("sdm660_audio: TI TAS2557 @ 0x4c no ACK (sda=%u scl=%u)\n",
		    gpio_in(PIN_I2C6_SDA), gpio_in(PIN_I2C6_SCL));
	}
	/* Return amplifier cleanly to reset and restore I2C6 pins */
	gpio_out(PIN_TAS_RST, false);
	wr32(gpio_base(PIN_TAS_RST), saved_rst);
	wr32(gpio_base(PIN_I2C6_SDA), saved_sda);
	wr32(gpio_base(PIN_I2C6_SCL), saved_scl);
	dsb_sy();
}

/* ---- TrustZone SCM PAS ---- */

static int32_t
scm_call(uint64_t fn, uint64_t arginfo, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3, uint64_t *ans_out)
{
	uint64_t session = 0;
	fn |= SCM_64 | SCM_SIP;
	for (int i = 0; i < 100; i++) {
		register uint64_t x0 __asm__("x0") = (i == 0) ? fn : SCM_INTERRUPTED;
		register uint64_t x1 __asm__("x1") = arginfo;
		register uint64_t x2 __asm__("x2") = a0;
		register uint64_t x3 __asm__("x3") = a1;
		register uint64_t x4 __asm__("x4") = a2;
		register uint64_t x5 __asm__("x5") = a3;
		register uint64_t x6 __asm__("x6") = session;
		register uint64_t x7 __asm__("x7") = 0;
		__asm__ volatile ("smc #0"
		    : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
		    :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		session = x6;
		if (x0 != SCM_INTERRUPTED) {
			if (ans_out) *ans_out = x1;
			return (int32_t)x0;
		}
	}
	return -1;
}

/* ---- SMEM / SMP2P / GLINK for LPASS (remote PID 2) ---- */

static uint32_t smem_rd32(uint32_t off) { return *(volatile uint32_t *)(g_smem + off); }
static void     smem_wr32(uint32_t off, uint32_t v) { *(volatile uint32_t *)(g_smem + off) = v; }

static void
smem_read(uint32_t off, void *dst, size_t len)
{
	uint8_t *d = (uint8_t *)dst;
	for (size_t i = 0; i < len; i++) {
		d[i] = g_smem[off + i];
	}
}

static bool
smem_find_lpass_prt(void)
{
	if (g_lpass_prt_off != 0) return true;
	if (!g_smem) g_smem = (volatile uint8_t *)ml_io_map_unmappable(SMEM_PHYS, SMEM_SIZE, VM_WIMG_WCOMB);
	if (!g_smem) return false;
	struct smem_toc_hdr toc;
	smem_read(SMEM_SIZE - 4096u, &toc, sizeof(toc));
	if (memcmp(toc.magic, "$TOC", 4) != 0) return false;
	for (uint32_t i = 0; i < toc.count && i < 64u; i++) {
		struct smem_toc_entry e;
		smem_read(SMEM_SIZE - 4096u + (uint32_t)sizeof(toc) + i * (uint32_t)sizeof(e), &e, sizeof(e));
		if ((e.host0 == SMEM_HOST_APPS && e.host1 == SMEM_HOST_LPASS) ||
		    (e.host0 == SMEM_HOST_LPASS && e.host1 == SMEM_HOST_APPS)) {
			g_lpass_prt_off = e.offset;
			g_lpass_prt_sz  = e.size;
			g_lpass_prt_cl  = e.cacheline;
			return true;
		}
	}
	return false;
}

static uint32_t
smem_lpass_find(uint16_t item_id, uint32_t *size_out)
{
	if (!smem_find_lpass_prt()) return 0;
	struct smem_prt_hdr p;
	smem_read(g_lpass_prt_off, &p, sizeof(p));
	if (memcmp(p.magic, "$PRT", 4) != 0) return 0;
	/* Uncached region (grows up) */
	uint32_t at = (uint32_t)sizeof(p);
	while (at + sizeof(struct smem_item_hdr) <= p.free_uncached && at < p.size) {
		struct smem_item_hdr ih;
		smem_read(g_lpass_prt_off + at, &ih, sizeof(ih));
		if (ih.canary != SMEM_CANARY || ih.size > p.size) break;
		if (ih.item == item_id) {
			if (size_out) *size_out = ih.size - ih.pad_data;
			return g_lpass_prt_off + at + (uint32_t)sizeof(ih) + ih.pad_hdr;
		}
		at += (uint32_t)sizeof(ih) + ih.pad_hdr + ih.size;
	}
	/* Cached region (grows down) -- where remote DSP allocates its GLINK RX queue (480) */
	if (g_lpass_prt_cl && (g_lpass_prt_cl & (g_lpass_prt_cl - 1u)) == 0) {
		uint32_t step = ((uint32_t)sizeof(struct smem_item_hdr) + g_lpass_prt_cl - 1u) & ~(g_lpass_prt_cl - 1u);
		at = p.size - step;
		while (at > p.free_cached && at < p.size) {
			struct smem_item_hdr ih;
			smem_read(g_lpass_prt_off + at, &ih, sizeof(ih));
			if (ih.canary != SMEM_CANARY || ih.size > at) break;
			if (ih.item == item_id) {
				if (size_out) *size_out = ih.size - ih.pad_data;
				return g_lpass_prt_off + at - ih.size;
			}
			if (at < ih.size + step) break;
			at -= ih.size + step;
		}
	}
	return 0;
}

static uint32_t
smem_lpass_alloc(uint16_t item_id, uint32_t bytes)
{
	uint32_t sz = 0;
	uint32_t existing = smem_lpass_find(item_id, &sz);
	if (existing != 0 && sz >= bytes) return existing;
	if (existing != 0) {
		hakios_tl("sdm660_audio: SMEM item %u already exists with size %u < %u\n", item_id, sz, bytes);
		return 0;
	}
	if (!smem_find_lpass_prt()) return 0;
	struct smem_prt_hdr p;
	smem_read(g_lpass_prt_off, &p, sizeof(p));
	if (memcmp(p.magic, "$PRT", 4) != 0 || p.free_uncached > p.free_cached) return 0;
	uint32_t aligned = (bytes + 7u) & ~7u;
	uint32_t need = (uint32_t)sizeof(struct smem_item_hdr) + aligned;
	if (p.free_uncached + need > p.free_cached) return 0;
	uint32_t at = p.free_uncached;
	smem_wr32(g_lpass_prt_off + at + 0u, SMEM_CANARY | ((uint32_t)item_id << 16));
	smem_wr32(g_lpass_prt_off + at + 4u, aligned);
	smem_wr32(g_lpass_prt_off + at + 8u, aligned - bytes);
	smem_wr32(g_lpass_prt_off + at + 12u, 0u);
	uint32_t data_off = g_lpass_prt_off + at + (uint32_t)sizeof(struct smem_item_hdr);
	for (uint32_t z = 0; z < aligned; z += 4u) {
		smem_wr32(data_off + z, 0u);
	}
	dsb_sy();
	smem_wr32(g_lpass_prt_off + 12u, at + need);
	dsb_sy();
	return data_off;
}

static void
adsp_smp2p_setup(void)
{
	g_smp2p_ours_off = smem_lpass_alloc(ITEM_SMP2P_OURS, sizeof(struct smp2p_item));
	if (!g_smp2p_ours_off) return;
	for (uint32_t z = 0; z < sizeof(struct smp2p_item); z += 4u) {
		smem_wr32(g_smp2p_ours_off + z, 0u);
	}
	dsb_sy();
	smem_wr32(g_smp2p_ours_off + 0u, SMP2P_MAGIC);
	smem_wr32(g_smp2p_ours_off + 8u, SMEM_HOST_APPS | ((uint32_t)SMEM_HOST_LPASS << 16));
	uint32_t nm[4] = { 0 };
	strlcpy((char *)nm, "master-kernel", sizeof(nm));
	for (uint32_t i = 0; i < 4u; i++) {
		smem_wr32(g_smp2p_ours_off + 20u + 4u * i, nm[i]);
	}
	smem_wr32(g_smp2p_ours_off + 12u, 16u | (1u << 16));
	smem_wr32(g_smp2p_ours_off + 4u, (SMP2P_RESTART_ACKS << 8));
	dsb_sy();
	smem_wr32(g_smp2p_ours_off + 4u, (SMP2P_RESTART_ACKS << 8) | SMP2P_VERSION);
	dsb_sy();
	g_smp2p_agreed = false;
	g_smp2p_restart_acked = false;
	if (g_apcs_ipc) wr32(g_apcs_ipc + APCS_IPC_REG, APCS_IPC_ADSP_SMP2P_BIT);
}

static void
adsp_smp2p_handle_theirs(const struct smp2p_item *t)
{
	if (!g_smp2p_ours_off) return;
	struct smp2p_item o;
	smem_read(g_smp2p_ours_off, &o, sizeof(o));
	if (!g_smp2p_agreed && (t->version & 0xffu) == SMP2P_VERSION) {
		uint32_t feat = (o.version >> 8) & (t->version >> 8);
		if (feat != (o.version >> 8)) {
			smem_wr32(g_smp2p_ours_off + 4u, (feat << 8) | SMP2P_VERSION);
			dsb_sy();
		}
		g_smp2p_agreed = true;
	}
	bool done = (t->flags & SMP2P_RESTART_DONE) != 0;
	if (done != g_smp2p_restart_acked) {
		g_smp2p_restart_acked = done;
		uint32_t nf = (o.flags & ~SMP2P_RESTART_ACK) | (done ? SMP2P_RESTART_ACK : 0u);
		smem_wr32(g_smp2p_ours_off + 16u, nf);
		dsb_sy();
		if (g_apcs_ipc) wr32(g_apcs_ipc + APCS_IPC_REG, APCS_IPC_ADSP_SMP2P_BIT);
	}
}

/* ---- GLINK SMEM transport for LPASS ---- */

static void
gl_tx_write(const void *buf, uint32_t len)
{
	if (!g_gl_desc_off || !g_gl_tx_off || !g_gl_tx_sz) return;
	uint32_t aligned = (len + 7u) & ~7u;
	uint32_t head = smem_rd32(g_gl_desc_off + 4u);
	const uint8_t *s = (const uint8_t *)buf;
	for (uint32_t i = 0; i < aligned; i++) {
		g_smem[g_gl_tx_off + ((head + i) % g_gl_tx_sz)] = (i < len) ? s[i] : 0u;
	}
	dsb_sy();
	smem_wr32(g_gl_desc_off + 4u, (head + aligned) % g_gl_tx_sz);
	dsb_sy();
	if (g_apcs_ipc) wr32(g_apcs_ipc + APCS_IPC_REG, APCS_IPC_ADSP_GLINK_BIT);
}

static uint32_t
gl_rx_avail(void)
{
	uint32_t tail = smem_rd32(g_gl_desc_off + 8u);
	uint32_t head = smem_rd32(g_gl_desc_off + 12u);
	return (head >= tail) ? (head - tail) : (g_gl_rx_sz - tail + head);
}

static void
gl_rx_peek(uint32_t skip, void *dst, uint32_t len)
{
	uint32_t tail = (smem_rd32(g_gl_desc_off + 8u) + skip) % g_gl_rx_sz;
	uint8_t *d = (uint8_t *)dst;
	for (uint32_t i = 0; i < len; i++) {
		d[i] = g_smem[g_gl_rx_off + ((tail + i) % g_gl_rx_sz)];
	}
}

static void
gl_rx_advance(uint32_t n)
{
	uint32_t aligned = (n + 7u) & ~7u;
	uint32_t tail = smem_rd32(g_gl_desc_off + 8u);
	smem_wr32(g_gl_desc_off + 8u, (tail + aligned) % g_gl_rx_sz);
	dsb_sy();
	if (g_apcs_ipc) wr32(g_apcs_ipc + APCS_IPC_REG, APCS_IPC_ADSP_GLINK_BIT);
}

static void
gl_send_cmd(uint16_t cmd, uint16_t p1, uint32_t p2, const void *extra, uint32_t elen)
{
	uint8_t pkt[128];
	if (8u + elen > sizeof(pkt)) return;
	struct glink_msg *m = (struct glink_msg *)pkt;
	m->cmd = cmd; m->param1 = p1; m->param2 = p2;
	if (elen && extra) memcpy(m->data, extra, elen);
	gl_tx_write(pkt, 8u + elen);
}

static void
gl_queue_rx_intent(uint32_t sz)
{
	uint32_t iid = g_apr_rx_iid_next++;
	uint32_t pair[2] = { sz, iid };
	/* GLINK_CMD_INTENT always uses OUR local channel ID (g_apr_lcid). */
	gl_send_cmd(GLINK_CMD_INTENT, g_apr_lcid, 1u, pair, sizeof(pair));
}

static void
gl_poll_once(void)
{
	if (!g_gl_desc_off) return;
	while (gl_rx_avail() >= 8u) {
		struct glink_msg m;
		gl_rx_peek(0, &m, 8u);
		uint32_t consume = 8u;
		if (m.cmd == GLINK_CMD_VERSION) {
			gl_send_cmd(GLINK_CMD_VERSION_ACK, m.param1, m.param2 & 0u, NULL, 0);
		} else if (m.cmd == GLINK_CMD_VERSION_ACK) {
			g_gl_ver_acked = true;
		} else if (m.cmd == GLINK_CMD_OPEN) {
			char name[64];
			uint32_t nlen = m.param2 < sizeof(name) ? m.param2 : sizeof(name) - 1;
			if (gl_rx_avail() < 8u + m.param2) break;
			gl_rx_peek(8u, name, nlen);
			name[nlen] = 0;
			consume = 8u + m.param2;
			if (strcmp(name, "apr_audio_svc") == 0) {
				g_apr_rcid = m.param1;
				g_apr_remote_open = true;
				gl_send_cmd(GLINK_CMD_OPEN_ACK, m.param1, 0, NULL, 0);
				if (g_apr_local_open) {
					for (int k = 0; k < 4; k++) gl_queue_rx_intent(1024u);
				}
				hakios_tl("sdm660_audio: GLINK remote opened \"apr_audio_svc\" (rcid=%u)\n", g_apr_rcid);
			}
		} else if (m.cmd == GLINK_CMD_OPEN_ACK) {
			if (m.param1 == g_apr_lcid) {
				g_apr_local_open = true;
				for (int k = 0; k < 4; k++) gl_queue_rx_intent(1024u);
				hakios_tl("sdm660_audio: GLINK local \"apr_audio_svc\" OPEN_ACK\n");
			}
		} else if (m.cmd == GLINK_CMD_INTENT) {
			uint32_t cnt = m.param2;
			if (gl_rx_avail() < 8u + cnt * 8u) break;
			for (uint32_t i = 0; i < cnt; i++) {
				uint32_t pair[2];
				gl_rx_peek(8u + i * 8u, pair, 8u);
				/* Remote intents are tagged with remote's channel ID (g_apr_rcid). */
				if (m.param1 == g_apr_rcid) {
					for (uint32_t s = 0; s < 32u; s++) {
						if (!g_tx_int[s].valid) {
							g_tx_int[s].size  = pair[0];
							g_tx_int[s].id    = pair[1];
							g_tx_int[s].valid = true;
							g_tx_int[s].busy  = false;
							break;
						}
					}
				}
			}
			consume = 8u + cnt * 8u;
		} else if (m.cmd == GLINK_CMD_RX_DONE) {
			if (m.param1 == g_apr_rcid) {
				for (uint32_t s = 0; s < 32u; s++) {
					if (g_tx_int[s].valid && g_tx_int[s].id == m.param2) {
						g_tx_int[s].busy = false;
						break;
					}
				}
			}
		} else if (m.cmd == GLINK_CMD_RX_INTENT_REQ) {
			if (m.param1 == g_apr_rcid) {
				gl_send_cmd(GLINK_CMD_RX_INTENT_REQ_ACK, g_apr_rcid, 1u, NULL, 0);
				gl_queue_rx_intent(m.param2 < 1024u ? 1024u : m.param2);
			}
		} else if (m.cmd == GLINK_CMD_TX_DATA || m.cmd == GLINK_CMD_TX_DATA_CONT) {
			if (gl_rx_avail() < 16u) break;
			uint32_t chunk_sz = 0, left = 0;
			gl_rx_peek(8u, &chunk_sz, 4u);
			gl_rx_peek(12u, &left, 4u);
			if (gl_rx_avail() < 16u + chunk_sz) break;
			if (m.param1 == g_apr_rcid && chunk_sz >= sizeof(struct apr_hdr)) {
				uint8_t buf[532];
				uint32_t take = chunk_sz < sizeof(buf) ? chunk_sz : sizeof(buf);
				gl_rx_peek(16u, buf, take);
				const struct apr_hdr *ah = (const struct apr_hdr *)buf;
				uint32_t hlen = ((ah->field >> 4) & 0xfu) * 4u;
				if (hlen < sizeof(*ah) || hlen > take) hlen = (uint32_t)sizeof(*ah);
				if (ah->to_svc == APR_SVC_ASM || ah->from_svc == APR_SVC_ASM) {
					if (ah->opcode == ASM_DATA_EVENT_WRITE_DONE_V2 && (ah->token & ASM_WRITE_TOKEN_MASK)) {
						if (take > hlen + 12u) {
							uint32_t st = 0;
							memcpy(&st, buf + hlen + 12u, 4u);
							if (st != 0) g_asm_write_err++;
						}
						g_asm_write_done++;
						g_asm_returned |= (1u << (ah->token & 31u));
					} else if (ah->opcode == APR_BASIC_RSP_RESULT && (ah->token & ASM_WRITE_TOKEN_MASK)) {
						g_asm_write_err++;
						g_asm_write_done++;
						g_asm_returned |= (1u << (ah->token & 31u));
					} else if (ah->opcode == ASM_SESSION_EVENT_RX_UNDERFLOW) {
						g_asm_underflow++;
					}
				}
				if (ah->token == g_apr_wait_token && g_apr_wait_token != 0) {
					g_apr_last_opcode = ah->opcode;
					g_apr_last_token  = ah->token;
					g_apr_last_plen   = take > hlen ? (take - hlen) : 0u;
					if (g_apr_last_plen > sizeof(g_apr_last_payload)) g_apr_last_plen = sizeof(g_apr_last_payload);
					if (g_apr_last_plen) memcpy(g_apr_last_payload, buf + hlen, g_apr_last_plen);
					g_apr_got_rsp = true;
				}
			}
			if (left == 0) {
				/* RX_DONE uses OUR local channel ID (g_apr_lcid) for the intent we offered. */
				gl_send_cmd(GLINK_CMD_RX_DONE, g_apr_lcid, m.param2, NULL, 0);
				if (m.param1 == g_apr_rcid) {
					gl_queue_rx_intent(1024u);
				}
			}
			consume = 16u + chunk_sz;
		}
		gl_rx_advance(consume);
	}
}

static int
gl_pick_tx_intent(uint32_t need)
{
	int pick = -1;
	for (uint32_t s = 0; s < 32u; s++) {
		if (g_tx_int[s].valid && !g_tx_int[s].busy && g_tx_int[s].size >= need) {
			if (pick < 0 || g_tx_int[s].size < g_tx_int[pick].size) pick = (int)s;
		}
	}
	return pick;
}

static bool
apr_send_port_and_wait(uint8_t svc, uint16_t from_port, uint16_t to_port, uint32_t opcode, uint32_t token,
    const void *payload, uint32_t plen, uint32_t timeout_ms)
{
	if (!g_apr_local_open || !g_apr_remote_open) return false;
	uint32_t total = (uint32_t)sizeof(struct apr_hdr) + plen;
	if (total > 256u) return false;
	int slot = gl_pick_tx_intent(total);
	if (slot < 0) {
		gl_send_cmd(GLINK_CMD_RX_INTENT_REQ, g_apr_lcid, total < 64u ? 64u : total, NULL, 0);
		for (uint32_t ms = 0; ms < 500u && slot < 0; ms += 5u) {
			gl_poll_once();
			slot = gl_pick_tx_intent(total);
			if (slot < 0) sleep_ms(5);
		}
		if (slot < 0) {
			hakios_tl("sdm660_audio: APR op=%#x NO TX INTENT (need=%u)\n", opcode, total);
			return false;
		}
	}
	uint8_t pkt[16 + 256];
	struct glink_msg *gm = (struct glink_msg *)pkt;
	gm->cmd = GLINK_CMD_TX_DATA;
	gm->param1 = g_apr_lcid;
	gm->param2 = g_tx_int[slot].id;
	g_tx_int[slot].busy = true;
	uint32_t left = 0;
	memcpy(pkt + 8, &total, 4);
	memcpy(pkt + 12, &left, 4);
	struct apr_hdr *ah = (struct apr_hdr *)(pkt + 16);
	bzero(ah, sizeof(*ah));
	ah->field       = APR_HDR_FIELD(APR_MSG_TYPE_SEQ_CMD, sizeof(*ah));
	ah->size        = (uint16_t)total;
	ah->from_svc    = svc;
	ah->from_domain = APR_DOMAIN_APPS;
	ah->from_port   = from_port;
	ah->to_svc      = svc;
	ah->to_domain   = APR_DOMAIN_ADSP;
	ah->to_port     = to_port;
	ah->token       = token;
	ah->opcode      = opcode;
	if (plen && payload) {
		memcpy(pkt + 16 + sizeof(*ah), payload, plen);
	}

	if (timeout_ms == 0) {
		gl_tx_write(pkt, 16u + total);
		return true;
	}
	g_apr_wait_token = token;
	g_apr_got_rsp = false;
	g_apr_last_opcode = 0;
	g_apr_last_plen = 0;
	gl_tx_write(pkt, 16u + total);
	for (uint32_t ms = 0; ms < timeout_ms; ms += 5u) {
		gl_poll_once();
		if (g_apr_got_rsp) {
			g_apr_wait_token = 0;
			return true;
		}
		sleep_ms(5);
	}
	g_apr_wait_token = 0;
	return false;
}

static bool
apr_send_payload_and_wait(uint8_t svc, uint32_t opcode, uint32_t token, const void *payload, uint32_t plen, uint32_t timeout_ms)
{
	return apr_send_port_and_wait(svc, 0, 0, opcode, token, payload, plen, timeout_ms);
}

static bool
apr_send_and_wait(uint8_t svc, uint32_t opcode, uint32_t token, uint32_t timeout_ms)
{
	return apr_send_payload_and_wait(svc, opcode, token, NULL, 0, timeout_ms);
}

/* SDM660 LPASS SMMU (iommu@5100000, q6asm stream 0x01) */
#define LPASS_SMMU_PHYS                         0x05100000UL
#define LPASS_SMMU_SIZE                         0x00040000UL
#define LPASS_AUDIO_STREAM                      0x01u
#define LPASS_AUDIO_IOVA                        0x10000000ULL
#define LPASS_SMMU_SCR0                         0x000u
#define LPASS_SMMU_IDR0                         0x020u
#define LPASS_SMMU_IDR1                         0x024u
#define LPASS_SMMU_SGFSR                        0x048u
#define LPASS_SMMU_SGFSYNR1                     0x054u
#define LPASS_SMMU_SMR(n)                       (0x800u + 4u * (n))
#define LPASS_SMMU_S2CR(n)                      (0xc00u + 4u * (n))
#define LPASS_SMMU_CBAR(n)                      (4u * (n))
#define LPASS_SMMU_CBAR_STAGE_1                 ((1u << 16) | (3u << 8) | (0xfu << 12))
#define LPASS_SMMU_CBA2R(n)                     (0x800u + 4u * (n))
#define LPASS_SMMU_CBA2R_64_BIT                 1u
#define LPASS_SMMU_CB_SCTLR                     0x00u
#define LPASS_SMMU_CB_TCR2                      0x10u
#define LPASS_SMMU_CB_TTBR0                     0x20u
#define LPASS_SMMU_CB_TTBR1                     0x28u
#define LPASS_SMMU_CB_TCR                       0x30u
#define LPASS_SMMU_CB_MAIR0                     0x38u
#define LPASS_SMMU_CB_MAIR1                     0x3cu
#define LPASS_SMMU_CB_FSR                       0x58u
#define LPASS_SMMU_CB_FAR                       0x60u
#define LPASS_SMMU_CB_FSYNR0                    0x68u
#define LPASS_SMMU_CB_TLBIASID                  0x610u
#define LPASS_SMMU_CB_TLBSYNC                   0x7f0u
#define LPASS_SMMU_CB_TLBSTATUS                 0x7f4u
#define LPASS_SMMU_SCTLR_ON                     ((1u << 0) | (1u << 1) | (1u << 2) | (1u << 8) | (1u << 12))
#define LPASS_SMMU_TCR_39_BITS                  (25u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23))
#define LPASS_SMMU_TCR2                         (1u | (1u << 4) | (7u << 15))
#define LPASS_SMMU_MAIR0                        0xf404ff44u
#define LPASS_SMMU_FSR_ALL                      0xc00001feu
#define LPASS_AUDIO_PTE                         (3ULL | (1ULL << 6) | (2ULL << 8) | (1ULL << 10) | (1ULL << 11))

#define AUDIO_PERIODS                           8u
#define AUDIO_PERIOD_FRAMES                     960u    /* 20 ms at 48 kHz */
#define AUDIO_PERIOD_BYTES                      (AUDIO_PERIOD_FRAMES * 4u)
#define AUDIO_BUFFER_BYTES                      (AUDIO_PERIODS * 4096u)
#define AFE_MODULE_AUDIO_DEV_INTERFACE          0x0001020cu
#define AFE_PARAM_ID_I2S_CONFIG                 0x0001020du
#define AFE_MODULE_CLOCK_SET                    0x0001028fu
#define AFE_PARAM_ID_CLOCK_SET                  0x00010290u
#define AFE_CLK_ID_PRI_MI2S_IBIT                0x100u

struct afe_param_hdr {
	uint32_t module, param;
	uint16_t size, reserved;
} __attribute__((packed));

struct afe_clk_set {
	uint32_t version, id, hz;
	uint16_t attr, root;
	uint32_t enable;
} __attribute__((packed));

struct afe_i2s_cfg {
	uint32_t version;
	uint16_t bit_width, channel_mode, mono_stereo, ws_src;
	uint32_t sample_rate;
	uint16_t data_format, reserved;
} __attribute__((packed));

static void
afe_log_rsp(const char *tag, bool got)
{
	if (!got) {
		hakios_tl("sdm660_audio: AFE %s: NO ANSWER\n", tag);
		return;
	}
	const uint32_t *w = (const uint32_t *)g_apr_last_payload;
	uint32_t w0 = g_apr_last_plen >= 4 ? w[0] : 0;
	uint32_t w1 = g_apr_last_plen >= 8 ? w[1] : 0;
	hakios_tl("sdm660_audio: AFE %s: op=%#x plen=%u w0=%#x w1=%#x\n", tag, g_apr_last_opcode, g_apr_last_plen, w0, w1);
}

static bool
afe_svc_set(const char *tag, uint32_t module, uint32_t param, const void *data, uint16_t size)
{
	uint8_t buf[16 + sizeof(struct afe_param_hdr) + 32];
	bzero(buf, sizeof(buf));
	*(uint32_t *)buf = (uint32_t)sizeof(struct afe_param_hdr) + size;
	struct afe_param_hdr *p = (struct afe_param_hdr *)(buf + 16);
	p->module = module; p->param = param; p->size = size;
	memcpy(buf + 16 + sizeof(*p), data, size);
	bool got = apr_send_payload_and_wait(APR_SVC_AFE, AFE_SVC_CMD_SET_PARAM, 0x300u, buf, 16u + (uint32_t)sizeof(*p) + size, 1000u);
	afe_log_rsp(tag, got);
	return got && g_apr_last_opcode == 0x110e8u && g_apr_last_plen >= 8 && ((const uint32_t *)g_apr_last_payload)[1] == 0;
}

static bool
afe_port_set(const char *tag, uint16_t port, uint32_t module, uint32_t param, const void *data, uint16_t size)
{
	uint8_t buf[16 + sizeof(struct afe_param_hdr) + 32];
	bzero(buf, sizeof(buf));
	*(uint16_t *)buf = port;
	*(uint16_t *)(buf + 2) = (uint16_t)(sizeof(struct afe_param_hdr) + size);
	struct afe_param_hdr *p = (struct afe_param_hdr *)(buf + 16);
	p->module = module; p->param = param; p->size = size;
	memcpy(buf + 16 + sizeof(*p), data, size);
	bool got = apr_send_payload_and_wait(APR_SVC_AFE, AFE_PORT_CMD_SET_PARAM_V2, 0x301u, buf, 16u + (uint32_t)sizeof(*p) + size, 1000u);
	afe_log_rsp(tag, got);
	return got && g_apr_last_opcode == 0x110e8u && g_apr_last_plen >= 8 && ((const uint32_t *)g_apr_last_payload)[1] == 0;
}

static void
count_pin_toggles(unsigned pin, uint32_t *changes, uint32_t *ones)
{
	uint32_t last = gpio_in(pin);
	*changes = 0; *ones = 0;
	for (uint32_t i = 0; i < 20000u; i++) {
		uint32_t v = gpio_in(pin);
		if (v != last) (*changes)++;
		*ones += v;
		last = v;
	}
}

static const int16_t g_sine_1khz[48] = {
	0, 428, 848, 1254, 1638, 1995, 2317, 2600, 2838, 3028, 3165, 3249,
	3277, 3249, 3165, 3028, 2838, 2600, 2317, 1995, 1638, 1254, 848, 428,
	0, -428, -848, -1254, -1638, -1995, -2317, -2600, -2838, -3028, -3165, -3249,
	-3277, -3249, -3165, -3028, -2838, -2600, -2317, -1995, -1638, -1254, -848, -428,
};

static bool
adsp_test_playback_dma(void)
{
	vm_offset_t smmu = ml_io_map(LPASS_SMMU_PHYS, LPASS_SMMU_SIZE);
	if (!smmu) {
		hakios_tl("sdm660_audio: LPASS SMMU map failed\n");
		return false;
	}
	uint32_t scr0 = rd32(smmu + LPASS_SMMU_SCR0);
	uint32_t idr0 = rd32(smmu + LPASS_SMMU_IDR0);
	uint32_t idr1 = rd32(smmu + LPASS_SMMU_IDR1);
	uint32_t nmatch = idr0 & 0xffu;
	uint32_t nctx   = idr1 & 0xffu;
	uint32_t pg_sz  = (idr1 >> 31) ? 0x10000u : 0x1000u;
	uint32_t n_glb  = 2u << ((idr1 >> 28) & 7u);
	hakios_tl("sdm660_audio: LPASS SMMU scr0=%#x idr0=%#x idr1=%#x matches=%u ctxs=%u pg=%#x glb=%u\n",
	    scr0, idr0, idr1, nmatch, nctx, pg_sz, n_glb);

	bool used[64] = { false };
	uint32_t match = ~0u, old_smr = 0, old_s2cr = 0;
	bool bypassed = false;
	for (uint32_t n = 0; n < nmatch && n < 128u && LPASS_SMMU_SMR(n) < 0xc00u; n++) {
		uint32_t smr = rd32(smmu + LPASS_SMMU_SMR(n));
		uint32_t s2cr = rd32(smmu + LPASS_SMMU_S2CR(n));
		if (smr >> 31) {
			uint32_t st = smr & 0x7fffu, mk = (smr >> 16) & 0x7fffu;
			if ((s2cr & 0xffu) < 64u) used[s2cr & 0xffu] = true;
			if (((st ^ LPASS_AUDIO_STREAM) & ~mk) == 0) {
				hakios_tl("sdm660_audio: LPASS SMMU match %u already covers stream 0x1 (smr=%#x s2cr=%#x)\n", n, smr, s2cr);
				if (((s2cr >> 16) & 3u) == 1u) {
					bypassed = true;
				} else {
					ml_io_unmap(smmu, LPASS_SMMU_SIZE);
					return false;
				}
			}
		} else if (match == ~0u) {
			match = n;
			old_smr = smr;
			old_s2cr = s2cr;
		}
	}
	uint32_t ctx = 0;
	for (; ctx < nctx && ctx < 64u && used[ctx]; ctx++) { }

	vm_offset_t dma_buf = 0, tables = 0;
	if (kmem_alloc(kernel_map, &dma_buf, AUDIO_BUFFER_BYTES, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		ml_io_unmap(smmu, LPASS_SMMU_SIZE);
		return false;
	}
	uint64_t iova = bypassed ? kvtophys(dma_buf) : LPASS_AUDIO_IOVA;
	bool smmu_on = false;
	vm_offset_t smmu_glb1 = smmu + pg_sz;
	vm_offset_t smmu_cb = smmu + (n_glb + ctx) * pg_sz;
	if (!bypassed) {
		if (match == ~0u || (n_glb + ctx + 1u) * pg_sz > LPASS_SMMU_SIZE) {
			hakios_tl("sdm660_audio: LPASS SMMU no free match/ctx (match=%u ctx=%u)\n", match, ctx);
			kmem_free(kernel_map, dma_buf, AUDIO_BUFFER_BYTES);
			ml_io_unmap(smmu, LPASS_SMMU_SIZE);
			return false;
		}
		/* Program stream 0x1 in SMMU bypass mode (S2CR type=1) and pass real PA.
		 * First 4 periods fit inside one contiguous 16 KB XNU page. */
		wr32(smmu + LPASS_SMMU_S2CR(match), (1u << 16));
		wr32(smmu + LPASS_SMMU_SMR(match), (1u << 31) | LPASS_AUDIO_STREAM);
		dsb_sy();
		iova = kvtophys(dma_buf);
		bypassed = true;
		hakios_tl("sdm660_audio: LPASS SMMU BYPASS stream 0x1 match %u pa=%#llx\n", match, iova);
	}
	if (!bypassed) {
		if (kmem_alloc(kernel_map, &tables, 3 * 4096, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			kmem_free(kernel_map, dma_buf, AUDIO_BUFFER_BYTES);
			ml_io_unmap(smmu, LPASS_SMMU_SIZE);
			return false;
		}
		uint64_t *l1 = (uint64_t *)tables;
		uint64_t *l2 = (uint64_t *)(tables + 4096);
		uint64_t *l3 = (uint64_t *)(tables + 8192);
		l1[(LPASS_AUDIO_IOVA >> 30) & 0x1ffu] = kvtophys((vm_offset_t)l2) | 3ULL;
		l2[(LPASS_AUDIO_IOVA >> 21) & 0x1ffu] = kvtophys((vm_offset_t)l3) | 3ULL;
		for (uint32_t p = 0; p < AUDIO_BUFFER_BYTES / 4096u; p++) {
			l3[((LPASS_AUDIO_IOVA >> 12) & 0x1ffu) + p] = kvtophys(dma_buf + 4096u * p) | LPASS_AUDIO_PTE;
		}
		for (vm_offset_t a = tables; a < tables + 3 * 4096; a += 64) {
			__asm__ volatile ("dc civac, %0" :: "r"(a));
		}
		dsb_sy();
		uint64_t ttbr = kvtophys(tables) | ((uint64_t)ctx << 48);
		wr32(smmu_cb + LPASS_SMMU_CB_SCTLR, 0u);
		wr32(smmu_glb1 + LPASS_SMMU_CBA2R(ctx), LPASS_SMMU_CBA2R_64_BIT);
		wr32(smmu_glb1 + LPASS_SMMU_CBAR(ctx), LPASS_SMMU_CBAR_STAGE_1);
		wr32(smmu_cb + LPASS_SMMU_CB_TCR2, LPASS_SMMU_TCR2);
		wr32(smmu_cb + LPASS_SMMU_CB_TCR, LPASS_SMMU_TCR_39_BITS);
		wr32(smmu_cb + LPASS_SMMU_CB_TTBR0, (uint32_t)ttbr);
		wr32(smmu_cb + LPASS_SMMU_CB_TTBR0 + 4u, (uint32_t)(ttbr >> 32));
		wr32(smmu_cb + LPASS_SMMU_CB_TTBR1, 0u);
		wr32(smmu_cb + LPASS_SMMU_CB_TTBR1 + 4u, 0u);
		wr32(smmu_cb + LPASS_SMMU_CB_MAIR0, LPASS_SMMU_MAIR0);
		wr32(smmu_cb + LPASS_SMMU_CB_MAIR1, 0u);
		wr32(smmu_cb + LPASS_SMMU_CB_FSR, LPASS_SMMU_FSR_ALL);
		wr32(smmu_cb + LPASS_SMMU_CB_TLBIASID, ctx);
		wr32(smmu_cb + LPASS_SMMU_CB_TLBSYNC, 1u);
		for (uint32_t ms = 0; ms < 100u && (rd32(smmu_cb + LPASS_SMMU_CB_TLBSTATUS) & 1u); ms++) sleep_ms(1);
		wr32(smmu_cb + LPASS_SMMU_CB_SCTLR, LPASS_SMMU_SCTLR_ON);
		wr32(smmu + LPASS_SMMU_S2CR(match), ctx);
		wr32(smmu + LPASS_SMMU_SMR(match), (1u << 31) | LPASS_AUDIO_STREAM);
		dsb_sy();
		smmu_on = true;
		hakios_tl("sdm660_audio: LPASS SMMU mapped stream 0x1 -> ctx %u match %u iova=%#llx\n", ctx, match, iova);
	}

	/* Fill all 8 periods with quiet -20 dBFS 1 kHz stereo sine wave */
	uint32_t pos = 0;
	for (uint32_t p = 0; p < AUDIO_PERIODS; p++) {
		int16_t *s = (int16_t *)(dma_buf + 4096u * p);
		for (uint32_t f = 0; f < AUDIO_PERIOD_FRAMES; f++) {
			int16_t v = g_sine_1khz[pos++ % 48u];
			s[2 * f] = v;
			s[2 * f + 1] = v;
		}
		for (vm_offset_t a = dma_buf + 4096u * p; a < dma_buf + 4096u * p + AUDIO_PERIOD_BYTES; a += 64) {
			__asm__ volatile ("dc cvac, %0" :: "r"(a));
		}
	}
	dsb_sy();

	struct {
		uint16_t pool, regions;
		uint32_t prop, low, high, size;
	} __attribute__((packed)) map = { ASM_SHMEM_4K_POOL, 1u, 0u, (uint32_t)iova, (uint32_t)(iova >> 32), AUDIO_BUFFER_BYTES };
	bool mapped = apr_send_port_and_wait(APR_SVC_ASM, 0, 0, ASM_CMD_SHARED_MEM_MAP_REGIONS, 0x401u, &map, sizeof(map), 1000u);
	afe_log_rsp("asm_map", mapped);
	uint32_t map_handle = (mapped && g_apr_last_opcode == ASM_CMDRSP_SHARED_MEM_MAP_REGIONS && g_apr_last_plen >= 4u)
	    ? *(const uint32_t *)g_apr_last_payload : 0u;
	mapped = (map_handle != 0);

	bool copp_open = false, stream_open = false;
	uint16_t copp = 0;
	if (mapped) {
		struct {
			uint16_t flags, mode, ep1, ep2;
			uint32_t topology;
			uint16_t channels, bits;
			uint32_t rate;
			uint8_t chmap[8];
		} __attribute__((packed)) open = { 0, ADM_PATH_PLAYBACK, AFE_PORT_ID_PRIMARY_MI2S_RX, 0xffffu,
			ADM_TOPOLOGY_NONE, 2u, 16u, 48000u, { 1, 2 } };
		bool ok = apr_send_port_and_wait(APR_SVC_ADM, 0, AFE_PORT_ID_PRIMARY_MI2S_RX,
		    ADM_CMD_DEVICE_OPEN_V5, 0x402u, &open, sizeof(open), 1000u);
		afe_log_rsp("adm_open", ok);
		if (ok && g_apr_last_opcode == ADM_CMDRSP_DEVICE_OPEN_V5 && g_apr_last_plen >= 8u) {
			const uint32_t *w = (const uint32_t *)g_apr_last_payload;
			if (w[0] == 0) {
				copp = (uint16_t)(w[1] & 0xffffu);
				copp_open = true;
			}
		}
	}
	if (copp_open) {
		struct {
			uint32_t flags;
			uint16_t sink, bits;
			uint32_t topology, format;
		} __attribute__((packed)) sopen = { 0, 0, 16u, ASM_TOPOLOGY_NONE, ASM_MEDIA_FMT_MULTI_CHANNEL_PCM_V2 };
		bool ok = apr_send_port_and_wait(APR_SVC_ASM, ASM_STREAM_PORT, ASM_STREAM_PORT,
		    ASM_STREAM_CMD_OPEN_WRITE_V3, 0x403u, &sopen, sizeof(sopen), 1000u);
		afe_log_rsp("asm_open_write", ok);
		stream_open = ok && g_apr_last_opcode == APR_BASIC_RSP_RESULT &&
		    g_apr_last_plen >= 8u && ((const uint32_t *)g_apr_last_payload)[1] == 0;
	}
	if (stream_open) {
		struct {
			uint32_t matrix, sessions;
			uint16_t session, copps;
			uint16_t copp_ids[2];
		} __attribute__((packed)) route = { ADM_MATRIX_AUDIO_RX, 1u, ASM_SESSION_ID, 1u, { copp, 0u } };
		afe_log_rsp("adm_route", apr_send_port_and_wait(APR_SVC_ADM, 0, 0,
		    ADM_CMD_MATRIX_MAP_ROUTINGS_V5, 0x404u, &route, sizeof(route), 1000u));
		struct {
			uint32_t size;
			uint16_t channels, bits;
			uint32_t rate;
			uint16_t is_signed, reserved;
			uint8_t chmap[8];
		} __attribute__((packed)) fmt = { 20u, 2u, 16u, 48000u, 1u, 0u, { 1, 2 } };
		afe_log_rsp("asm_fmt", apr_send_port_and_wait(APR_SVC_ASM, ASM_STREAM_PORT, ASM_STREAM_PORT,
		    ASM_DATA_CMD_MEDIA_FMT_UPDATE_V2, 0x405u, &fmt, sizeof(fmt), 1000u));
		uint32_t run[3] = { 0, 0, 0 };
		afe_log_rsp("asm_run", apr_send_port_and_wait(APR_SVC_ASM, ASM_STREAM_PORT, ASM_STREAM_PORT,
		    ASM_SESSION_CMD_RUN_V2, 0x406u, run, sizeof(run), 1000u));

		g_asm_write_done = 0; g_asm_write_err = 0; g_asm_underflow = 0; g_asm_returned = 0;
		uint32_t sent = 0;
		hakios_tl("sdm660_audio: sending %u ASM_DATA_CMD_WRITE_V2 periods (copp=%u iova=%#llx)...\n",
		    AUDIO_PERIODS, copp, iova);
		for (uint32_t p = 0; p < (bypassed ? 4u : AUDIO_PERIODS); p++) {
			uint64_t paddr = iova + 4096u * p;
			uint32_t wcmd[8] = { (uint32_t)paddr, (uint32_t)(paddr >> 32), map_handle, AUDIO_PERIOD_BYTES, p, 0, 0, 0 };
			if (p == 0) hakios_tl("sdm660_audio: write[0] apr_send...\n");
			bool ok = apr_send_port_and_wait(APR_SVC_ASM, ASM_STREAM_PORT, ASM_STREAM_PORT,
			    ASM_DATA_CMD_WRITE_V2, ASM_WRITE_TOKEN_MASK | p, wcmd, sizeof(wcmd), 0u);
			if (ok) sent++;
			if (p == 0) hakios_tl("sdm660_audio: write[0] apr_send=%d, polling...\n", (int)ok);
			gl_poll_once();
			if (p == 0) hakios_tl("sdm660_audio: write[0] polled, sleeping...\n");
			sleep_ms(2);
			if (p == 0) {
				hakios_tl("sdm660_audio: write[0] reading SMMU fsr/sgfsr...\n");
				uint32_t f0 = smmu_on ? rd32(smmu_cb + LPASS_SMMU_CB_FSR) : 0u;
				uint32_t g0 = rd32(smmu + LPASS_SMMU_SGFSR);
				hakios_tl("sdm660_audio: after write[0]: sent=%u done=%u SMMU(fsr=%#x sgfsr=%#x)\n",
				    sent, g_asm_write_done, f0, g0);
			}
		}
		hakios_tl("sdm660_audio: sent %u/%u writes, sampling D0...\n", sent, AUDIO_PERIODS);
		uint32_t d0_c = 0, d0_1 = 0;
		sleep_ms(30);
		count_pin_toggles(PIN_MI2S_D0, &d0_c, &d0_1);
		for (uint32_t ms = 0; ms < 400u && g_asm_write_done < sent; ms += 5u) {
			gl_poll_once();
			sleep_ms(5);
		}
		uint32_t fsr = smmu_on ? rd32(smmu_cb + LPASS_SMMU_CB_FSR) : 0u;
		uint32_t sgfsr = rd32(smmu + LPASS_SMMU_SGFSR);
		hakios_tl("sdm660_audio: DMA playback done=%u/%u err=%u underflow=%u D0(chg=%u ones=%u) SMMU(fsr=%#x sgfsr=%#x)\n",
		    g_asm_write_done, sent, g_asm_write_err, g_asm_underflow, d0_c, d0_1, fsr, sgfsr);
	}

	if (stream_open) {
		afe_log_rsp("asm_close", apr_send_port_and_wait(APR_SVC_ASM, ASM_STREAM_PORT, ASM_STREAM_PORT,
		    ASM_STREAM_CMD_CLOSE, 0x407u, NULL, 0, 1000u));
	}
	if (copp_open) {
		afe_log_rsp("adm_close", apr_send_port_and_wait(APR_SVC_ADM, 0, copp,
		    ADM_CMD_DEVICE_CLOSE_V5, 0x408u, NULL, 0, 1000u));
	}
	if (mapped) {
		afe_log_rsp("asm_unmap", apr_send_port_and_wait(APR_SVC_ASM, 0, 0,
		    ASM_CMD_SHARED_MEM_UNMAP_REGIONS, 0x409u, &map_handle, sizeof(map_handle), 1000u));
	}
	if (smmu_on) {
		wr32(smmu + LPASS_SMMU_SMR(match), old_smr);
		wr32(smmu + LPASS_SMMU_S2CR(match), old_s2cr);
		wr32(smmu_cb + LPASS_SMMU_CB_SCTLR, 0u);
		dsb_sy();
	}
	if (tables) kmem_free(kernel_map, tables, 3 * 4096);
	kmem_free(kernel_map, dma_buf, AUDIO_BUFFER_BYTES);
	ml_io_unmap(smmu, LPASS_SMMU_SIZE);
	return stream_open && g_asm_write_done > 0 && g_asm_write_err == 0;
}

static void
adsp_probe_pri_mi2s(bool do_dma)
{
	/* SDM660 TLMM: GPIO12=pri_mi2s(f2), GPIO13=pri_mi2s_ws(f3), GPIO14/15=pri_mi2s(f3), 8mA */
	uint32_t saved[4] = {
		rd32(gpio_base(PIN_MI2S_SCK)), rd32(gpio_base(PIN_MI2S_WS)),
		rd32(gpio_base(PIN_MI2S_D0)),  rd32(gpio_base(PIN_MI2S_D1)),
	};
	wr32(gpio_base(PIN_MI2S_SCK), (2u << 2) | (3u << 6) | GPIO_OE);
	wr32(gpio_base(PIN_MI2S_WS),  (3u << 2) | (3u << 6) | GPIO_OE);
	wr32(gpio_base(PIN_MI2S_D0),  (3u << 2) | (3u << 6));
	wr32(gpio_base(PIN_MI2S_D1),  (3u << 2) | (3u << 6));
	dsb_sy();

	struct afe_clk_set clk = { 1u, AFE_CLK_ID_PRI_MI2S_IBIT, 1536000u, 4u, 0u, 1u };
	bool clk_ok = afe_svc_set("pri_mi2s_clk_on", AFE_MODULE_CLOCK_SET, AFE_PARAM_ID_CLOCK_SET, &clk, sizeof(clk));
	struct afe_i2s_cfg i2s = { 1u, 16u, 1u /* SD0 */, 1u /* STEREO */, 1u /* INTERNAL */, 48000u, 0u /* LINEAR */, 0u };
	bool cfg_ok = afe_port_set("pri_mi2s_cfg", AFE_PORT_ID_PRIMARY_MI2S_RX, AFE_MODULE_AUDIO_DEV_INTERFACE, AFE_PARAM_ID_I2S_CONFIG, &i2s, sizeof(i2s));
	uint16_t start[2] = { AFE_PORT_ID_PRIMARY_MI2S_RX, 0u };
	bool st_got = apr_send_payload_and_wait(APR_SVC_AFE, AFE_PORT_CMD_DEVICE_START, 0x302u, start, sizeof(start), 1000u);
	afe_log_rsp("pri_mi2s_start", st_got);
	(void)clk_ok; (void)cfg_ok;

	sleep_ms(20);
	uint32_t sck_c = 0, sck_1 = 0, ws_c = 0, ws_1 = 0;
	count_pin_toggles(PIN_MI2S_SCK, &sck_c, &sck_1);
	count_pin_toggles(PIN_MI2S_WS,  &ws_c,  &ws_1);
	hakios_tl("sdm660_audio: MI2S live pins: SCK changes=%u ones=%u, WS changes=%u ones=%u\n", sck_c, sck_1, ws_c, ws_1);

	if (do_dma && clk_ok && cfg_ok && st_got) {
		(void)adsp_test_playback_dma();
	}

	/* Cleanly stop port & disable clock for probe mode */
	afe_log_rsp("pri_mi2s_stop", apr_send_payload_and_wait(APR_SVC_AFE, AFE_PORT_CMD_DEVICE_STOP, 0x303u, start, sizeof(start), 1000u));
	clk.enable = 0u;
	(void)afe_svc_set("pri_mi2s_clk_off", AFE_MODULE_CLOCK_SET, AFE_PARAM_ID_CLOCK_SET, &clk, sizeof(clk));
	wr32(gpio_base(PIN_MI2S_SCK), saved[0]);
	wr32(gpio_base(PIN_MI2S_WS),  saved[1]);
	wr32(gpio_base(PIN_MI2S_D0),  saved[2]);
	wr32(gpio_base(PIN_MI2S_D1),  saved[3]);
	dsb_sy();
}

static void
adsp_boot_and_probe(uint32_t mode)
{
	uint64_t mdt_sz = 0;
	const uint8_t *mdt = hakios_image_file("fw", "adsp.mdt", &mdt_sz, NULL);
	if (!mdt || mdt_sz < sizeof(struct elf32_hdr)) {
		hakios_tl("sdm660_audio: fw/adsp.mdt missing (rebuild userland with fw-audio/)\n");
		return;
	}
	const struct elf32_hdr *eh = (const struct elf32_hdr *)mdt;
	if (eh->ident[0] != 0x7f || eh->ident[1] != 'E' || eh->ident[2] != 'L' || eh->ident[3] != 'F') {
		hakios_tl("sdm660_audio: fw/adsp.mdt bad ELF magic\n");
		hakios_image_release("fw", "adsp.mdt");
		return;
	}
	uint64_t min_pa = ~0ULL, max_pa = 0;
	for (uint16_t i = 0; i < eh->phnum; i++) {
		const struct elf32_phdr *ph = (const struct elf32_phdr *)(mdt + eh->phoff + (uint32_t)i * eh->phentsize);
		if (ph->type != 1u || ph->memsz == 0 || (ph->flags & (7u << 24)) == (2u << 24)) continue;
		if (ph->paddr < min_pa) min_pa = ph->paddr;
		if ((uint64_t)ph->paddr + ph->memsz > max_pa) max_pa = (uint64_t)ph->paddr + ph->memsz;
	}
	uint64_t span = (max_pa - min_pa + 0xfffULL) & ~0xfffULL;
	hakios_tl("sdm660_audio: adsp.mdt valid (%u phdrs, span=%#llx..%#llx = %llu KB)\n",
	    eh->phnum, min_pa, max_pa, span >> 10);
	if (span == 0 || span > ADSP_MEM_SIZE) {
		hakios_tl("sdm660_audio: ADSP ELF span exceeds 30 MiB reserved region\n");
		hakios_image_release("fw", "adsp.mdt");
		return;
	}

	/* Copy metadata header into contiguous cache-flushed buffer for TrustZone PAS_INIT_IMAGE */
	vm_offset_t mdt_va = 0;
	size_t mdt_alloc = (size_t)((mdt_sz + PAGE_MASK) & ~PAGE_MASK);
	if (kmem_alloc_contig(kernel_map, &mdt_va, mdt_alloc, PAGE_MASK, 0, 0, KMA_KOBJECT, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		hakios_image_release("fw", "adsp.mdt");
		return;
	}
	memcpy((void *)mdt_va, mdt, (size_t)mdt_sz);
	for (vm_offset_t line = mdt_va; line < mdt_va + mdt_alloc; line += 64) {
		__asm__ volatile ("dc civac, %0" :: "r"(line));
	}
	dsb_sy();

	uint64_t ans = 0;
	int32_t rc = scm_call(SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER, PAS_ADSP, kvtophys(mdt_va), 0, 0, &ans);
	kmem_free(kernel_map, mdt_va, mdt_alloc);
	hakios_tl("sdm660_audio: PAS_INIT_IMAGE(adsp): rc=%d ans=%#llx\n", rc, ans);
	if (rc != 0 || ans != 0) {
		hakios_image_release("fw", "adsp.mdt");
		return;
	}

	rc = scm_call(SCM_PAS_MEM_SETUP, SCM_THREE_VALUES, PAS_ADSP, ADSP_MEM_PHYS, span, 0, &ans);
	hakios_tl("sdm660_audio: PAS_MEM_SETUP(adsp, %#lx, %#llx): rc=%d ans=%#llx\n", ADSP_MEM_PHYS, span, rc, ans);
	if (rc != 0 || ans != 0) {
		hakios_image_release("fw", "adsp.mdt");
		return;
	}

	/* Load ELF segments into adsp@92a00000 */
	vm_offset_t adsp_va = ml_io_map_unmappable(ADSP_MEM_PHYS, (vm_size_t)span, VM_WIMG_WCOMB);
	if (!adsp_va) {
		hakios_image_release("fw", "adsp.mdt");
		return;
	}
	io_zero(adsp_va, (size_t)span);
	uint32_t loaded = 0;
	for (uint16_t i = 0; i < eh->phnum; i++) {
		const struct elf32_phdr *ph = (const struct elf32_phdr *)(mdt + eh->phoff + (uint32_t)i * eh->phentsize);
		if (ph->type != 1u || ph->memsz == 0 || (ph->flags & (7u << 24)) == (2u << 24)) continue;
		uint64_t rel = ph->paddr - min_pa;
		if (ph->filesz > 0) {
			char sname[24];
			snprintf(sname, sizeof(sname), "adsp.b%02u", i);
			uint64_t ssz = 0;
			const uint8_t *sf = hakios_image_file("fw", sname, &ssz, NULL);
			if (!sf || ssz < ph->filesz) {
				hakios_tl("sdm660_audio: missing segment fw/%s (%llu < %u)\n", sname, ssz, ph->filesz);
				if (sf) hakios_image_release("fw", sname);
				ml_io_unmap(adsp_va, (vm_size_t)span);
				hakios_image_release("fw", "adsp.mdt");
				return;
			}
			io_copy(adsp_va + (vm_offset_t)rel, sf, ph->filesz);
			hakios_image_release("fw", sname);
			loaded++;
		}
	}
	dsb_sy();
	ml_io_unmap(adsp_va, (vm_size_t)span);
	hakios_image_release("fw", "adsp.mdt");
	hakios_tl("sdm660_audio: loaded %u ADSP ELF segments into 0x%lx\n", loaded, ADSP_MEM_PHYS);

	/* Pre-allocate SMP2P & GLINK SMEM items before starting ADSP (desc 478 MUST be 32 bytes!) */
	adsp_smp2p_setup();
	g_gl_desc_off = smem_lpass_alloc(ITEM_GLINK_DESC, 32u);
	g_gl_tx_off   = smem_lpass_alloc(ITEM_GLINK_OUR_Q, 16384u);
	g_gl_tx_sz    = 16384u;
	if (g_gl_desc_off) {
		for (uint32_t o = 0; o < 32u; o += 4u) smem_wr32(g_gl_desc_off + o, 0u);
		dsb_sy();
	}
	hakios_tl("sdm660_audio: pre-alloc GLINK desc(478)=%#x tx(479)=%#x\n", g_gl_desc_off, g_gl_tx_off);

	rc = scm_call(SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_ADSP, 0, 0, 0, &ans);
	hakios_tl("sdm660_audio: PAS_AUTH_AND_RESET(adsp): rc=%d ans=%#llx\n", rc, ans);
	if (rc != 0 || ans != 0) {
		return;
	}
	g_adsp_booted = true;

	/* Wait up to 4 seconds for ADSP SMP2P READY (skip first 50 ms so stale state from prior run clears) */
	sleep_ms(60);
	bool ready = false;
	for (uint32_t ms = 0; ms < 4000u; ms += 10u) {
		uint32_t tsz = 0;
		uint32_t toff = smem_lpass_find(ITEM_SMP2P_THEIRS, &tsz);
		if (toff && tsz >= sizeof(struct smp2p_item)) {
			struct smp2p_item t;
			smem_read(toff, &t, sizeof(t));
			if (t.magic == SMP2P_MAGIC) {
				adsp_smp2p_handle_theirs(&t);
				for (uint32_t e = 0; e < t.valid_entries && e < 16u; e++) {
					if (t.entry[e].value & DSP_FATAL) {
						hakios_tl("sdm660_audio: ADSP FATAL at %u ms (val=%#x)\n", ms, t.entry[e].value);
						return;
					}
					if (t.entry[e].value & DSP_READY) {
						hakios_tl("sdm660_audio: ADSP SMP2P READY in %u ms (\"%.16s\"=%#x)!\n",
						    ms, t.entry[e].name, t.entry[e].value);
						ready = true;
						break;
					}
				}
			}
		}
		if (ready) break;
		sleep_ms(10);
	}
	if (!ready) {
		hakios_tl("sdm660_audio: ADSP SMP2P READY timeout\n");
		return;
	}

	/* Locate ADSP's GLINK RX queue and perform GLINK version + open "apr_audio_svc" */
	for (uint32_t ms = 0; ms < 2000u && g_gl_rx_off == 0; ms += 10u) {
		g_gl_rx_off = smem_lpass_find(ITEM_GLINK_THEIR_Q, &g_gl_rx_sz);
		if (!g_gl_rx_off) sleep_ms(10);
	}
	if (!g_gl_rx_off) {
		struct smem_prt_hdr p;
		smem_read(g_lpass_prt_off, &p, sizeof(p));
		hakios_tl("sdm660_audio: ADSP GLINK RX queue (480) not found (free_u=%#x free_c=%#x cl=%u)\n",
		    p.free_uncached, p.free_cached, g_lpass_prt_cl);
		uint32_t at = (uint32_t)sizeof(p);
		while (at + sizeof(struct smem_item_hdr) <= p.free_uncached && at < p.size) {
			struct smem_item_hdr ih;
			smem_read(g_lpass_prt_off + at, &ih, sizeof(ih));
			if (ih.canary != SMEM_CANARY || ih.size > p.size) break;
			hakios_tl("sdm660_audio:   SMEM-U item=%u sz=%u\n", ih.item, ih.size - ih.pad_data);
			at += (uint32_t)sizeof(ih) + ih.pad_hdr + ih.size;
		}
		if (g_lpass_prt_cl && (g_lpass_prt_cl & (g_lpass_prt_cl - 1u)) == 0) {
			uint32_t step = ((uint32_t)sizeof(struct smem_item_hdr) + g_lpass_prt_cl - 1u) & ~(g_lpass_prt_cl - 1u);
			at = p.size - step;
			while (at > p.free_cached && at < p.size) {
				struct smem_item_hdr ih;
				smem_read(g_lpass_prt_off + at, &ih, sizeof(ih));
				if (ih.canary != SMEM_CANARY || ih.size > at) break;
				hakios_tl("sdm660_audio:   SMEM-C item=%u sz=%u\n", ih.item, ih.size - ih.pad_data);
				if (at < ih.size + step) break;
				at -= ih.size + step;
			}
		}
		return;
	}
	hakios_tl("sdm660_audio: GLINK LPASS queues ready (tx=%#x/%u rx=%#x/%u)\n",
	    g_gl_tx_off, g_gl_tx_sz, g_gl_rx_off, g_gl_rx_sz);
	gl_send_cmd(GLINK_CMD_VERSION, 1u, 0u, NULL, 0);
	for (uint32_t ms = 0; ms < 1000u && !g_gl_ver_acked; ms += 5u) {
		gl_poll_once();
		sleep_ms(5);
	}
	if (!g_gl_ver_acked) {
		hakios_tl("sdm660_audio: GLINK VERSION_ACK timeout\n");
		return;
	}
	const char *ch = "apr_audio_svc";
	gl_send_cmd(GLINK_CMD_OPEN, g_apr_lcid, (uint32_t)strlen(ch) + 1u, ch, (uint32_t)strlen(ch) + 1u);
	for (uint32_t ms = 0; ms < 2000u && (!g_apr_local_open || !g_apr_remote_open); ms += 5u) {
		gl_poll_once();
		sleep_ms(5);
	}
	if (!g_apr_local_open || !g_apr_remote_open) {
		hakios_tl("sdm660_audio: GLINK apr_audio_svc open incomplete (local=%u remote=%u)\n",
		    g_apr_local_open, g_apr_remote_open);
		return;
	}

	/* Poll AVCS_CMD_ADSP_EVENT_GET_STATE and query AVCS_GET_VERSIONS */
	for (int tries = 0; tries < 10; tries++) {
		if (apr_send_and_wait(APR_SVC_ADSP_CORE, AVCS_CMD_ADSP_GET_STATE, 0x100u + tries, 300u) &&
		    g_apr_last_opcode == AVCS_RSP_ADSP_GET_STATE) {
			uint32_t st = g_apr_last_plen >= 4 ? *(const uint32_t *)g_apr_last_payload : 0;
			hakios_tl("sdm660_audio: APR AVCS_GET_STATE=%#x\n", st);
			if (st == 1u) break;
		}
		sleep_ms(100);
	}
	if (apr_send_and_wait(APR_SVC_ADSP_CORE, AVCS_GET_VERSIONS, 0x200u, 1000u) &&
	    g_apr_last_opcode == AVCS_GET_VERSIONS_RSP && g_apr_last_plen >= 8u) {
		uint32_t build = *(const uint32_t *)(g_apr_last_payload + 0);
		uint32_t nsvc  = *(const uint32_t *)(g_apr_last_payload + 4);
		hakios_tl("sdm660_audio: ADSP APR ALIVE! build=%#x services=%u\n", build, nsvc);
	} else {
		const uint32_t *w = (const uint32_t *)g_apr_last_payload;
		hakios_tl("sdm660_audio: APR AVCS_GET_VERSIONS last_op=%#x plen=%u w0=%#x w1=%#x w2=%#x w3=%#x\n",
		    g_apr_last_opcode, g_apr_last_plen,
		    g_apr_last_plen >= 4 ? w[0] : 0, g_apr_last_plen >= 8 ? w[1] : 0,
		    g_apr_last_plen >= 12 ? w[2] : 0, g_apr_last_plen >= 16 ? w[3] : 0);
	}
	if (mode >= 3) {
		adsp_probe_pri_mi2s(mode >= 4);
	}
}

void
hakios_adsp_init(void)
{
	uint32_t mode = 0;
	if (!PE_parse_boot_argn("sdm660_audio", &mode, sizeof(mode)) || mode == 0) {
		return;
	}
	uint64_t ticks = 0;
	nanoseconds_to_absolutetime(5000ULL, &ticks); /* ~100 kHz I2C */
	g_i2c_half_ticks = ticks ? ticks : 100;

	g_tlmm_center = ml_io_map(TLMM_CENTER_PHYS, TLMM_CENTER_SIZE);
	g_tlmm_north  = ml_io_map(TLMM_NORTH_PHYS, TLMM_NORTH_SIZE);
	g_apcs_ipc    = ml_io_map(APCS_IPC_PHYS, 0x1000UL);
	if (!g_tlmm_center || !g_tlmm_north) {
		hakios_tl("sdm660_audio: TLMM map failed\n");
		return;
	}

	probe_pins_and_tas2557();

	bool has_prt = smem_find_lpass_prt();
	uint64_t mdt_sz = 0;
	const uint8_t *mdt = hakios_image_file("fw", "adsp.mdt", &mdt_sz, NULL);
	hakios_tl("sdm660_audio: SMEM LPASS prt=%s (off=%#x sz=%#x), fw/adsp.mdt=%s (%llu B)\n",
	    has_prt ? "found" : "missing", g_lpass_prt_off, g_lpass_prt_sz,
	    mdt ? "present" : "missing", mdt_sz);
	if (mdt) hakios_image_release("fw", "adsp.mdt");

	if (mode >= 2) {
		adsp_boot_and_probe(mode);
	}
}

void
hakios_adsp_stop(void)
{
	if (!g_adsp_booted) return;
	if (g_smp2p_ours_off && g_apcs_ipc) {
		uint32_t cur = smem_rd32(g_smp2p_ours_off + 36u);
		smem_wr32(g_smp2p_ours_off + 36u, cur | 1u);
		dsb_sy();
		wr32(g_apcs_ipc + APCS_IPC_REG, APCS_IPC_ADSP_SMP2P_BIT);
		sleep_ms(100);
	}
	uint64_t ans = 0;
	int32_t rc = scm_call(SCM_PAS_SHUTDOWN, SCM_ONE_VALUE, PAS_ADSP, 0, 0, 0, &ans);
	hakios_tl("sdm660_audio: PAS_SHUTDOWN(adsp): rc=%d ans=%#llx\n", rc, ans);
	g_adsp_booted = false;
}

void
hakios_adsp_quiesce(void)
{
	if (!g_adsp_booted) return;
	uint64_t ans = 0;
	(void)scm_call(SCM_PAS_SHUTDOWN, SCM_ONE_VALUE, PAS_ADSP, 0, 0, 0, &ans);
	g_adsp_booted = false;
}
