/*
 * Qualcomm SDM660 eMMC Host Controller (sdhci-msm-v5 @ 0x0c0c4000) for Xiaomi Mi A2 (jasmine-sprout).
 *
 * 100% READ-ONLY BY CONSTRUCTION:
 *   - sdhci_cmd() strictly whitelists only init/status/read commands (CMD0,1,2,3,6,7,8,9,12,13,16,17,18).
 *   - No write or erase command opcode exists anywhere in this driver.
 *   - Block and character devices refuse FWRITE and B_WRITE with EROFS.
 *
 * Exposes the whole disk (/dev/emmc0, /dev/remmc0) and every GPT partition
 * (/dev/emmc_<NAME>, /dev/remmc_<NAME>) to XNU VFS/APFS (e.g. root_apfs=emmc_darwin).
 *
 * Boot-args:
 *   emmc=1      enable eMMC read-only driver, parse GPT, expose /dev/emmc_*
 *   emmc=2      same + run read-only PIO vs ADMA2 hash verification & throughput benchmark
 *   emmc_pio=1  force PIO transfers instead of 64-bit ADMA2
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <miscfs/devfs/devfs.h>
#include <pexpert/pexpert.h>
#include <sys/buf.h>
#include <sys/conf.h>
#include <sys/disk.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
#include <sys/systm.h>
#include <sys/uio.h>
#include <sys/hakios.input.h>
#include <vm/vm_kern.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t va);
extern void FlushPoC_DcacheRegion(vm_offset_t va, size_t length);
extern void IOSleep(unsigned int milliseconds);
extern void hakios_tl(const char *format, ...) __printflike(1, 2);

/* ---- Hardware addresses (SDM660 / Xiaomi Mi A2 DT: mmc@c0c4000) ---- */
#define GCC_PHYS                0x00100000UL
#define GCC_SIZE                0x00020000UL
#define GCC_SDCC1_APPS_CBCR     0x16004u
#define GCC_SDCC1_AHB_CBCR      0x16008u
#define GCC_SDCC1_ICE_CBCR      0x1600cu
#define GCC_SDCC1_APPS_CMD_RCGR 0x1602cu
#define GCC_SDCC1_APPS_CFG_RCGR 0x16030u
#define GCC_SDCC1_APPS_M        0x16034u
#define GCC_SDCC1_APPS_N        0x16038u
#define GCC_SDCC1_APPS_D        0x1603cu

#define SDHC1_PHYS              0x0c0c4000UL
#define SDHC1_SIZE              0x00001000UL
#define CQHCI_PHYS              0x0c0c5000UL
#define CQHCI_SIZE              0x00001000UL
#define CQHCI_CFG               0x08u

/* Standard SDHCI registers */
#define SDHCI_DMA_ADDRESS       0x00u
#define SDHCI_BLOCK_SIZE        0x04u
#define SDHCI_BLOCK_COUNT       0x06u
#define SDHCI_ARGUMENT          0x08u
#define SDHCI_TRANSFER_MODE     0x0cu
#define SDHCI_COMMAND           0x0eu
#define SDHCI_RESPONSE          0x10u
#define SDHCI_BUFFER            0x20u
#define SDHCI_PRESENT_STATE     0x24u
#define SDHCI_HOST_CONTROL      0x28u
#define SDHCI_POWER_CONTROL     0x29u
#define SDHCI_CLOCK_CONTROL     0x2cu
#define SDHCI_TIMEOUT_CONTROL   0x2eu
#define SDHCI_SOFTWARE_RESET    0x2fu
#define SDHCI_INT_STATUS        0x30u
#define SDHCI_INT_ENABLE        0x34u
#define SDHCI_SIGNAL_ENABLE     0x38u
#define SDHCI_ACMD12_ERR        0x3cu
#define SDHCI_HOST_CONTROL2     0x3eu
#define SDHCI_CAPABILITIES      0x40u
#define SDHCI_CAPABILITIES_1    0x44u
#define SDHCI_ADMA_ERROR        0x54u
#define SDHCI_ADMA_ADDRESS      0x58u
#define SDHCI_ADMA_ADDRESS_HI   0x5cu
#define SDHCI_HOST_VERSION      0xfeu

/* Qualcomm sdhci-msm-v5 vendor registers (from Linux sdhci-msm.c) */
#define V5_DLL_CONFIG           0x200u
#define V5_DLL_STATUS           0x208u
#define V5_VENDOR_SPEC          0x20cu
#define V5_PWRCTL_STATUS        0x240u
#define V5_PWRCTL_MASK          0x244u
#define V5_PWRCTL_CLEAR         0x248u
#define V5_PWRCTL_CTL           0x24cu
#define V5_VENDOR_SPEC3         0x250u
#define V5_VERSION              0x318u

#define CORE_PWRCTL_BUS_OFF     (1u << 0)
#define CORE_PWRCTL_BUS_ON      (1u << 1)
#define CORE_PWRCTL_IO_LOW      (1u << 2)
#define CORE_PWRCTL_IO_HIGH     (1u << 3)
#define CORE_PWRCTL_BUS_SUCCESS (1u << 0)
#define CORE_PWRCTL_IO_SUCCESS  (1u << 2)

/* SDHCI bits */
#define SDHCI_CMD_INHIBIT       (1u << 0)
#define SDHCI_DATA_INHIBIT      (1u << 1)
#define SDHCI_DATA_AVAILABLE    (1u << 11)

#define SDHCI_CTRL_4BITBUS      (1u << 1)
#define SDHCI_CTRL_HISPD        (1u << 2)
#define SDHCI_CTRL_DMA_MASK     (3u << 3)
#define SDHCI_CTRL_ADMA64       (3u << 3)
#define SDHCI_CTRL_8BITBUS      (1u << 5)

#define SDHCI_CLOCK_INT_EN      (1u << 0)
#define SDHCI_CLOCK_INT_STABLE  (1u << 1)
#define SDHCI_CLOCK_CARD_EN     (1u << 2)

#define SDHCI_RESET_ALL         0x01u
#define SDHCI_RESET_CMD         0x02u
#define SDHCI_RESET_DATA        0x04u

#define SDHCI_TRNS_DMA          (1u << 0)
#define SDHCI_TRNS_BLK_CNT_EN   (1u << 1)
#define SDHCI_TRNS_ACMD12       (1u << 2)
#define SDHCI_TRNS_READ         (1u << 4)
#define SDHCI_TRNS_MULTI        (1u << 5)

#define SDHCI_CMD_RESP_NONE     0x00u
#define SDHCI_CMD_RESP_LONG     0x01u
#define SDHCI_CMD_RESP_SHORT    0x02u
#define SDHCI_CMD_RESP_SHORT_B  0x03u
#define SDHCI_CMD_CRC           0x08u
#define SDHCI_CMD_INDEX         0x10u
#define SDHCI_CMD_DATA          0x20u

#define SDHCI_INT_RESPONSE      (1u << 0)
#define SDHCI_INT_DATA_END      (1u << 1)
#define SDHCI_INT_DMA_END       (1u << 3)
#define SDHCI_INT_DATA_AVAIL    (1u << 5)
#define SDHCI_INT_ERROR         (1u << 15)
#define SDHCI_INT_ERR_MASK      0xffff8000u

#define EMMC_SECTOR             512u
#define EMMC_MAX_SECTORS        1024u   /* 512 KiB per ADMA2 transfer (8 x 64 KiB descriptors) */
#define EMMC_PIO_MAX_SECTORS    128u    /* 64 KiB per PIO transfer */
#define EMMC_BUF_BYTES          (EMMC_MAX_SECTORS * EMMC_SECTOR)
#define EMMC_MAX_PARTS          128u

/* SDHCI v3.00 64-bit ADMA2 descriptor (96-bit / 12 bytes: 16b attr, 16b len, 64b addr) */
struct adma2_desc64 {
	uint16_t attr;
	uint16_t len;
	uint32_t addr_lo;
	uint32_t addr_hi;
} __attribute__((packed));

#define ADMA2_VALID             (1u << 0)
#define ADMA2_END               (1u << 1)
#define ADMA2_ACT_TRAN          (2u << 4)

struct emmc_part {
	char     name[40];
	uint64_t start_lba;     /* in 512-byte sectors */
	uint64_t sectors;       /* in 512-byte sectors */
	uint32_t bsize;         /* current logical block size (default 512 or 4096) */
};

static vm_offset_t gcc_va, sdhc_va, cqhci_va;
static lck_grp_t *emmc_lck_grp;
static lck_mtx_t *emmc_mtx;

static bool     emmc_ready;
static bool     emmc_use_adma;
static bool     emmc_high_cap = true;
static uint16_t emmc_rca = 1;
static uint64_t emmc_total_sectors;

static uint8_t *emmc_dma_buf;           /* contiguous 64 KiB bounce buffer */
static uint64_t emmc_dma_pa;
static struct adma2_desc64 *emmc_adma_desc;
static uint64_t emmc_adma_pa;

static struct emmc_part emmc_parts[EMMC_MAX_PARTS];
static uint32_t emmc_nparts;            /* index 0 = whole disk "emmc0" */
static int      emmc_bmajor = -1, emmc_cmajor = -1;

static uint64_t stat_reads, stat_bytes, stat_errors, stat_pio_fallbacks;

static inline uint32_t rd32(vm_offset_t base, uint32_t off) { return *(volatile uint32_t *)(base + off); }
static inline uint16_t rd16(vm_offset_t base, uint32_t off) { return *(volatile uint16_t *)(base + off); }
static inline uint8_t  rd8(vm_offset_t base, uint32_t off)  { return *(volatile uint8_t *)(base + off); }
static inline void     wr32(vm_offset_t base, uint32_t off, uint32_t v) { *(volatile uint32_t *)(base + off) = v; }
static inline void     wr16(vm_offset_t base, uint32_t off, uint16_t v) { *(volatile uint16_t *)(base + off) = v; }
static inline void     wr8(vm_offset_t base, uint32_t off, uint8_t v)   { *(volatile uint8_t *)(base + off) = v; }

static inline void
dmb_sy(void)
{
	__asm__ volatile ("dmb sy" ::: "memory");
}

static uint64_t
now_us(void)
{
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / NSEC_PER_USEC;
}

/* Acknowledge Qualcomm v5 power control handshake so the controller never stalls. */
static void
sdhci_ack_pwrctl(void)
{
	uint32_t st = rd32(sdhc_va, V5_PWRCTL_STATUS);
	if (st == 0) {
		return;
	}
	wr32(sdhc_va, V5_PWRCTL_CLEAR, st);
	dmb_sy();
	uint32_t ack = 0;
	if (st & (CORE_PWRCTL_BUS_ON | CORE_PWRCTL_BUS_OFF)) {
		ack |= CORE_PWRCTL_BUS_SUCCESS;
	}
	if (st & (CORE_PWRCTL_IO_LOW | CORE_PWRCTL_IO_HIGH)) {
		ack |= CORE_PWRCTL_IO_SUCCESS;
	}
	if (ack) {
		wr32(sdhc_va, V5_PWRCTL_CTL, ack);
		dmb_sy();
	}
}

static void
sdhci_sw_reset(uint8_t mask)
{
	wr8(sdhc_va, SDHCI_SOFTWARE_RESET, mask);
	dmb_sy();
	uint64_t t0 = now_us();
	while ((rd8(sdhc_va, SDHCI_SOFTWARE_RESET) & mask) != 0 && now_us() - t0 < 50000ULL) {
		sdhci_ack_pwrctl();
		delay(10);
	}
}

static int
sdhci_enable_clocks(void)
{
	/* Ensure AHB and APPS branch clocks are unhalted without touching RCG if already active. */
	uint32_t ahb = rd32(gcc_va, GCC_SDCC1_AHB_CBCR);
	uint32_t apps = rd32(gcc_va, GCC_SDCC1_APPS_CBCR);
	if ((ahb & 1u) == 0) {
		wr32(gcc_va, GCC_SDCC1_AHB_CBCR, ahb | 1u);
	}
	if ((apps & 1u) == 0) {
		wr32(gcc_va, GCC_SDCC1_APPS_CBCR, apps | 1u);
	}
	dmb_sy();
	uint64_t t0 = now_us();
	while (((rd32(gcc_va, GCC_SDCC1_AHB_CBCR) | rd32(gcc_va, GCC_SDCC1_APPS_CBCR)) & (1u << 31)) != 0) {
		if (now_us() - t0 > 50000ULL) {
			hakios_tl("sdhci_msm: GCC SDCC1 clocks still halted (ahb=%#x apps=%#x)\n",
			    rd32(gcc_va, GCC_SDCC1_AHB_CBCR), rd32(gcc_va, GCC_SDCC1_APPS_CBCR));
			return ETIMEDOUT;
		}
		delay(10);
	}
	return 0;
}

static void
gcc_set_sdcc1_rcg(uint32_t src_sel, uint32_t hid_div, uint32_t m, uint32_t n)
{
	uint32_t cfg = ((src_sel & 7u) << 8) | ((hid_div & 0x1fu) << 0);
	if (n != 0) {
		cfg |= (2u << 12); /* dual-edge MND mode */
		wr32(gcc_va, GCC_SDCC1_APPS_M, m & 0xffu);
		wr32(gcc_va, GCC_SDCC1_APPS_N, (~(n - m)) & 0xffu);
		wr32(gcc_va, GCC_SDCC1_APPS_D, (~n) & 0xffu);
	}
	wr32(gcc_va, GCC_SDCC1_APPS_CFG_RCGR, cfg);
	wr32(gcc_va, GCC_SDCC1_APPS_CMD_RCGR, rd32(gcc_va, GCC_SDCC1_APPS_CMD_RCGR) | 1u);
	dmb_sy();
	uint64_t t0 = now_us();
	while ((rd32(gcc_va, GCC_SDCC1_APPS_CMD_RCGR) & 1u) != 0 && now_us() - t0 < 20000ULL) {
		delay(10);
	}
}

/* Strict read-only command whitelist: no write/erase opcodes are ever permitted. */
static bool
cmd_allowed(uint8_t cmd)
{
	switch (cmd) {
	case 0:  /* GO_IDLE_STATE */
	case 1:  /* SEND_OP_COND */
	case 2:  /* ALL_SEND_CID */
	case 3:  /* SET_RELATIVE_ADDR */
	case 6:  /* SWITCH (bus width / timing only) */
	case 7:  /* SELECT_CARD */
	case 8:  /* SEND_EXT_CSD */
	case 9:  /* SEND_CSD */
	case 12: /* STOP_TRANSMISSION */
	case 13: /* SEND_STATUS */
	case 16: /* SET_BLOCKLEN */
	case 17: /* READ_SINGLE_BLOCK */
	case 18: /* READ_MULTIPLE_BLOCK */
		return true;
	default:
		return false;
	}
}

static int
sdhci_wait_inhibit(uint32_t mask, uint64_t timeout_us)
{
	uint64_t t0 = now_us();
	while ((rd32(sdhc_va, SDHCI_PRESENT_STATE) & mask) != 0) {
		if (now_us() - t0 > timeout_us) {
			return ETIMEDOUT;
		}
		delay(2);
	}
	return 0;
}

static int
sdhci_cmd_nodata(uint8_t cmd, uint32_t arg, uint16_t flags, uint32_t resp[4])
{
	if (!cmd_allowed(cmd)) {
		return EROFS;
	}
	uint32_t inhibit = SDHCI_CMD_INHIBIT | ((flags & SDHCI_CMD_RESP_SHORT_B) == SDHCI_CMD_RESP_SHORT_B ? SDHCI_DATA_INHIBIT : 0u);
	if (sdhci_wait_inhibit(inhibit, 200000ULL) != 0) {
		sdhci_sw_reset(SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		if (sdhci_wait_inhibit(inhibit, 50000ULL) != 0) {
			return ETIMEDOUT;
		}
	}
	wr32(sdhc_va, SDHCI_INT_STATUS, 0xffffffffu);
	wr32(sdhc_va, SDHCI_ARGUMENT, arg);
	wr16(sdhc_va, SDHCI_TRANSFER_MODE, 0);
	dmb_sy();
	wr16(sdhc_va, SDHCI_COMMAND, (uint16_t)(((uint16_t)cmd << 8) | (flags & 0xffu)));
	dmb_sy();

	uint64_t t0 = now_us();
	uint32_t st;
	for (;;) {
		st = rd32(sdhc_va, SDHCI_INT_STATUS);
		if (st & (SDHCI_INT_RESPONSE | SDHCI_INT_ERROR)) {
			break;
		}
		if (now_us() - t0 > 200000ULL) {
			sdhci_sw_reset(SDHCI_RESET_CMD);
			return ETIMEDOUT;
		}
		delay(2);
	}
	if (st & SDHCI_INT_ERROR) {
		wr32(sdhc_va, SDHCI_INT_STATUS, st);
		sdhci_sw_reset(SDHCI_RESET_CMD);
		return EIO;
	}
	wr32(sdhc_va, SDHCI_INT_STATUS, SDHCI_INT_RESPONSE);

	if ((flags & 0x3u) == SDHCI_CMD_RESP_SHORT_B) {
		t0 = now_us();
		while ((rd32(sdhc_va, SDHCI_INT_STATUS) & (SDHCI_INT_DATA_END | SDHCI_INT_ERROR)) == 0) {
			if (now_us() - t0 > 500000ULL) {
				sdhci_sw_reset(SDHCI_RESET_DATA);
				return ETIMEDOUT;
			}
			delay(5);
		}
		st = rd32(sdhc_va, SDHCI_INT_STATUS);
		wr32(sdhc_va, SDHCI_INT_STATUS, st);
		if (st & SDHCI_INT_ERROR) {
			sdhci_sw_reset(SDHCI_RESET_DATA);
			return EIO;
		}
	}

	if (resp != NULL) {
		resp[0] = rd32(sdhc_va, SDHCI_RESPONSE + 0);
		resp[1] = rd32(sdhc_va, SDHCI_RESPONSE + 4);
		resp[2] = rd32(sdhc_va, SDHCI_RESPONSE + 8);
		resp[3] = rd32(sdhc_va, SDHCI_RESPONSE + 12);
	}
	return 0;
}

static int
sdhci_read_pio(uint8_t cmd, uint32_t arg, uint8_t *dst, uint32_t nblocks)
{
	if (cmd != 8 && cmd != 17 && cmd != 18) {
		return EROFS;
	}
	if (sdhci_wait_inhibit(SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT, 200000ULL) != 0) {
		sdhci_sw_reset(SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		if (sdhci_wait_inhibit(SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT, 50000ULL) != 0) {
			return ETIMEDOUT;
		}
	}

	uint8_t hc1 = rd8(sdhc_va, SDHCI_HOST_CONTROL);
	wr8(sdhc_va, SDHCI_HOST_CONTROL, hc1 & ~SDHCI_CTRL_DMA_MASK);
	wr32(sdhc_va, SDHCI_INT_STATUS, 0xffffffffu);
	wr8(sdhc_va, SDHCI_TIMEOUT_CONTROL, 0x0eu);
	wr16(sdhc_va, SDHCI_BLOCK_SIZE, (7u << 12) | EMMC_SECTOR);
	wr16(sdhc_va, SDHCI_BLOCK_COUNT, (uint16_t)nblocks);
	wr32(sdhc_va, SDHCI_ARGUMENT, arg);
	uint16_t xfer = SDHCI_TRNS_READ | SDHCI_TRNS_BLK_CNT_EN;
	if (nblocks > 1) {
		xfer |= SDHCI_TRNS_MULTI | SDHCI_TRNS_ACMD12;
	}
	wr16(sdhc_va, SDHCI_TRANSFER_MODE, xfer);
	dmb_sy();
	wr16(sdhc_va, SDHCI_COMMAND, (uint16_t)(((uint16_t)cmd << 8) | SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC | SDHCI_CMD_INDEX | SDHCI_CMD_DATA));
	dmb_sy();

	uint64_t t0 = now_us();
	uint32_t st;
	for (;;) {
		st = rd32(sdhc_va, SDHCI_INT_STATUS);
		if (st & (SDHCI_INT_RESPONSE | SDHCI_INT_ERROR)) {
			break;
		}
		if (now_us() - t0 > 200000ULL) {
			hakios_tl("sdhci_msm: PIO cmd%u(arg=%#x) resp timeout st=%#x ps=%#x\n", cmd, arg, st, rd32(sdhc_va, SDHCI_PRESENT_STATE));
			sdhci_sw_reset(SDHCI_RESET_CMD | SDHCI_RESET_DATA);
			wr8(sdhc_va, SDHCI_HOST_CONTROL, hc1);
			return ETIMEDOUT;
		}
		delay(2);
	}
	if (st & SDHCI_INT_ERROR) {
		hakios_tl("sdhci_msm: PIO cmd%u(arg=%#x) resp err st=%#x ps=%#x\n", cmd, arg, st, rd32(sdhc_va, SDHCI_PRESENT_STATE));
		wr32(sdhc_va, SDHCI_INT_STATUS, st);
		sdhci_sw_reset(SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		wr8(sdhc_va, SDHCI_HOST_CONTROL, hc1);
		return EIO;
	}
	wr32(sdhc_va, SDHCI_INT_STATUS, SDHCI_INT_RESPONSE);

	for (uint32_t b = 0; b < nblocks; b++) {
		t0 = now_us();
		for (;;) {
			st = rd32(sdhc_va, SDHCI_INT_STATUS);
			if (st & SDHCI_INT_ERROR) {
				hakios_tl("sdhci_msm: PIO cmd%u(arg=%#x) data err blk=%u st=%#x ps=%#x\n", cmd, arg, b, st, rd32(sdhc_va, SDHCI_PRESENT_STATE));
				wr32(sdhc_va, SDHCI_INT_STATUS, st);
				sdhci_sw_reset(SDHCI_RESET_CMD | SDHCI_RESET_DATA);
				wr8(sdhc_va, SDHCI_HOST_CONTROL, hc1);
				return EIO;
			}
			if ((st & SDHCI_INT_DATA_AVAIL) || (b > 0 && (rd32(sdhc_va, SDHCI_PRESENT_STATE) & SDHCI_DATA_AVAILABLE))) {
				break;
			}
			if (now_us() - t0 > 500000ULL) {
				hakios_tl("sdhci_msm: PIO cmd%u(arg=%#x) data timeout blk=%u st=%#x ps=%#x\n", cmd, arg, b, st, rd32(sdhc_va, SDHCI_PRESENT_STATE));
				sdhci_sw_reset(SDHCI_RESET_CMD | SDHCI_RESET_DATA);
				wr8(sdhc_va, SDHCI_HOST_CONTROL, hc1);
				if (cmd == 18) {
					(void)sdhci_cmd_nodata(12, 0, SDHCI_CMD_RESP_SHORT_B | SDHCI_CMD_CRC | SDHCI_CMD_INDEX, NULL);
				}
				return ETIMEDOUT;
			}
			delay(2);
		}
		wr32(sdhc_va, SDHCI_INT_STATUS, SDHCI_INT_DATA_AVAIL);
		uint32_t *p = (uint32_t *)(dst + (size_t)b * EMMC_SECTOR);
		for (uint32_t w = 0; w < EMMC_SECTOR / 4; w++) {
			uint64_t tw = now_us();
			while ((rd32(sdhc_va, SDHCI_PRESENT_STATE) & SDHCI_DATA_AVAILABLE) == 0) {
				if (now_us() - tw > 100000ULL) {
					break;
				}
			}
			p[w] = rd32(sdhc_va, SDHCI_BUFFER);
		}
	}

	t0 = now_us();
	for (;;) {
		st = rd32(sdhc_va, SDHCI_INT_STATUS);
		if (st & (SDHCI_INT_DATA_END | SDHCI_INT_ERROR)) {
			break;
		}
		if (now_us() - t0 > 500000ULL) {
			hakios_tl("sdhci_msm: PIO cmd%u(arg=%#x) end timeout st=%#x ps=%#x\n", cmd, arg, st, rd32(sdhc_va, SDHCI_PRESENT_STATE));
			sdhci_sw_reset(SDHCI_RESET_CMD | SDHCI_RESET_DATA);
			wr8(sdhc_va, SDHCI_HOST_CONTROL, hc1);
			if (cmd == 18) {
				(void)sdhci_cmd_nodata(12, 0, SDHCI_CMD_RESP_SHORT_B | SDHCI_CMD_CRC | SDHCI_CMD_INDEX, NULL);
			}
			return ETIMEDOUT;
		}
		delay(2);
	}
	wr32(sdhc_va, SDHCI_INT_STATUS, st);
	wr8(sdhc_va, SDHCI_HOST_CONTROL, hc1);
	if (st & SDHCI_INT_ERROR) {
		hakios_tl("sdhci_msm: PIO cmd%u(arg=%#x) end err st=%#x\n", cmd, arg, st);
		sdhci_sw_reset(SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		return EIO;
	}
	return 0;
}

static int
sdhci_read_adma64(uint8_t cmd, uint32_t arg, uint8_t *dst, uint32_t nblocks)
{
	if (cmd != 8 && cmd != 17 && cmd != 18) {
		return EROFS;
	}
	if (!emmc_dma_buf || !emmc_adma_desc || nblocks == 0 || nblocks > EMMC_MAX_SECTORS) {
		return EINVAL;
	}
	if (sdhci_wait_inhibit(SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT, 200000ULL) != 0) {
		sdhci_sw_reset(SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		if (sdhci_wait_inhibit(SDHCI_CMD_INHIBIT | SDHCI_DATA_INHIBIT, 50000ULL) != 0) {
			return ETIMEDOUT;
		}
	}

	uint32_t bytes = nblocks * EMMC_SECTOR;
	/* Build 64-bit ADMA2 descriptor chain (up to 8 x 64 KiB = 512 KiB; len == 0 encodes 65536 bytes). */
	uint32_t ndesc = 0;
	uint32_t rem = bytes;
	uint64_t pa = emmc_dma_pa;
	while (rem > 0) {
		uint32_t seg = rem > 65536u ? 65536u : rem;
		rem -= seg;
		emmc_adma_desc[ndesc].attr = ADMA2_VALID | ADMA2_ACT_TRAN | (rem == 0 ? ADMA2_END : 0u);
		emmc_adma_desc[ndesc].len = (seg == 65536u) ? 0u : (uint16_t)seg;
		emmc_adma_desc[ndesc].addr_lo = (uint32_t)(pa & 0xffffffffULL);
		emmc_adma_desc[ndesc].addr_hi = (uint32_t)(pa >> 32);
		pa += seg;
		ndesc++;
	}
	FlushPoC_DcacheRegion((vm_offset_t)emmc_adma_desc, ndesc * sizeof(struct adma2_desc64));
	FlushPoC_DcacheRegion((vm_offset_t)emmc_dma_buf, bytes);
	dmb_sy();

	uint8_t hc1 = rd8(sdhc_va, SDHCI_HOST_CONTROL);
	wr8(sdhc_va, SDHCI_HOST_CONTROL, (hc1 & ~SDHCI_CTRL_DMA_MASK) | SDHCI_CTRL_ADMA64);
	wr32(sdhc_va, SDHCI_ADMA_ADDRESS, (uint32_t)(emmc_adma_pa & 0xffffffffULL));
	wr32(sdhc_va, SDHCI_ADMA_ADDRESS_HI, (uint32_t)(emmc_adma_pa >> 32));
	wr32(sdhc_va, SDHCI_INT_STATUS, 0xffffffffu);
	wr8(sdhc_va, SDHCI_TIMEOUT_CONTROL, 0x0eu);
	wr16(sdhc_va, SDHCI_BLOCK_SIZE, (7u << 12) | EMMC_SECTOR);
	wr16(sdhc_va, SDHCI_BLOCK_COUNT, (uint16_t)nblocks);
	wr32(sdhc_va, SDHCI_ARGUMENT, arg);
	uint16_t xfer = SDHCI_TRNS_READ | SDHCI_TRNS_DMA | SDHCI_TRNS_BLK_CNT_EN;
	if (nblocks > 1) {
		xfer |= SDHCI_TRNS_MULTI | SDHCI_TRNS_ACMD12;
	}
	wr16(sdhc_va, SDHCI_TRANSFER_MODE, xfer);
	dmb_sy();
	wr16(sdhc_va, SDHCI_COMMAND, (uint16_t)(((uint16_t)cmd << 8) | SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC | SDHCI_CMD_INDEX | SDHCI_CMD_DATA));
	dmb_sy();

	uint64_t t0 = now_us();
	uint32_t st;
	for (;;) {
		st = rd32(sdhc_va, SDHCI_INT_STATUS);
		if (st & (SDHCI_INT_DATA_END | SDHCI_INT_ERROR)) {
			break;
		}
		if (now_us() - t0 > 1000000ULL) {
			hakios_tl("sdhci_msm: ADMA64 timeout cmd%u(arg=%#x n=%u) st=%#x ps=%#x adma_err=%#x\n",
			    cmd, arg, nblocks, st, rd32(sdhc_va, SDHCI_PRESENT_STATE), rd32(sdhc_va, SDHCI_ADMA_ERROR));
			sdhci_sw_reset(SDHCI_RESET_CMD | SDHCI_RESET_DATA);
			return ETIMEDOUT;
		}
		delay(2);
	}
	wr32(sdhc_va, SDHCI_INT_STATUS, st);
	if (st & SDHCI_INT_ERROR) {
		uint32_t adma_err = rd32(sdhc_va, SDHCI_ADMA_ERROR);
		hakios_tl("sdhci_msm: ADMA64 error int=%#x adma_err=%#x (lba=%#x n=%u)\n", st, adma_err, arg, nblocks);
		sdhci_sw_reset(SDHCI_RESET_CMD | SDHCI_RESET_DATA);
		return EIO;
	}
	FlushPoC_DcacheRegion((vm_offset_t)emmc_dma_buf, bytes);
	dmb_sy();
	memcpy(dst, emmc_dma_buf, bytes);
	return 0;
}

static int
emmc_read_sectors_locked(uint64_t lba, uint8_t *dst, uint32_t count)
{
	while (count > 0) {
		uint32_t limit = emmc_use_adma ? EMMC_MAX_SECTORS : EMMC_PIO_MAX_SECTORS;
		uint32_t chunk = count > limit ? limit : count;
		uint8_t cmd = chunk > 1 ? 18 : 17;
		uint32_t arg = emmc_high_cap ? (uint32_t)lba : (uint32_t)(lba * EMMC_SECTOR);
		int err;

		if (emmc_use_adma) {
			err = sdhci_read_adma64(cmd, arg, dst, chunk);
			if (err != 0) {
				stat_pio_fallbacks++;
				emmc_use_adma = false;
				hakios_tl("sdhci_msm: ADMA64 failed (%d), falling back to PIO\n", err);
				err = sdhci_read_pio(cmd, arg, dst, chunk);
			}
		} else {
			err = sdhci_read_pio(cmd, arg, dst, chunk);
		}
		if (err != 0) {
			stat_errors++;
			return err;
		}
		stat_reads++;
		stat_bytes += (uint64_t)chunk * EMMC_SECTOR;
		lba += chunk;
		dst += (size_t)chunk * EMMC_SECTOR;
		count -= chunk;
	}
	return 0;
}

static int
emmc_read_bytes(uint32_t part, uint64_t offset, uint8_t *dst, uint64_t len)
{
	if (!emmc_ready || part >= emmc_nparts) {
		return ENXIO;
	}
	uint64_t pbytes = emmc_parts[part].sectors * EMMC_SECTOR;
	if (offset > pbytes || len > pbytes - offset) {
		return EINVAL;
	}
	if (len == 0) {
		return 0;
	}
	uint64_t base_lba = emmc_parts[part].start_lba;
	uint8_t tmp[EMMC_SECTOR];

	lck_mtx_lock(emmc_mtx);
	int err = 0;
	while (len > 0 && err == 0) {
		uint64_t lba = base_lba + (offset / EMMC_SECTOR);
		uint32_t off_in_sec = (uint32_t)(offset % EMMC_SECTOR);
		if (off_in_sec == 0 && len >= EMMC_SECTOR) {
			uint32_t nsec = (uint32_t)(len / EMMC_SECTOR);
			if (nsec > EMMC_MAX_SECTORS) {
				nsec = EMMC_MAX_SECTORS;
			}
			err = emmc_read_sectors_locked(lba, dst, nsec);
			uint64_t done = (uint64_t)nsec * EMMC_SECTOR;
			offset += done;
			dst += done;
			len -= done;
		} else {
			err = emmc_read_sectors_locked(lba, tmp, 1);
			if (err == 0) {
				uint32_t take = EMMC_SECTOR - off_in_sec;
				if (take > len) {
					take = (uint32_t)len;
				}
				memcpy(dst, tmp + off_in_sec, take);
				offset += take;
				dst += take;
				len -= take;
			}
		}
	}
	lck_mtx_unlock(emmc_mtx);
	return err;
}

/* ---- Card detection & initialization ---- */

static int
emmc_probe_live_card(void)
{
	uint32_t resp[4] = { 0 };
	static const uint16_t try_rca[2] = { 1, 2 };

	for (int i = 0; i < 2; i++) {
		if (sdhci_cmd_nodata(13, (uint32_t)try_rca[i] << 16, SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC | SDHCI_CMD_INDEX, resp) == 0) {
			uint32_t state = (resp[0] >> 9) & 0xfu;
			hakios_tl("sdhci_msm: live card answered CMD13(rca=%u): r1=%#x state=%u\n", try_rca[i], resp[0], state);
			emmc_rca = try_rca[i];
			if (state == 3) { /* STBY -> select to TRAN */
				(void)sdhci_cmd_nodata(7, (uint32_t)emmc_rca << 16, SDHCI_CMD_RESP_SHORT_B | SDHCI_CMD_CRC | SDHCI_CMD_INDEX, resp);
			} else if (state == 5) { /* DATA -> stop transmission back to TRAN */
				(void)sdhci_cmd_nodata(12, 0, SDHCI_CMD_RESP_SHORT_B | SDHCI_CMD_CRC | SDHCI_CMD_INDEX, resp);
			}
			return 0;
		}
	}
	return ENOENT;
}

static int
emmc_cold_init(void)
{
	uint32_t resp[4] = { 0 };

	hakios_tl("sdhci_msm: running clean eMMC init (400 kHz -> 50 MHz 8-bit HS)...\n");
	/* Disable DLL before dropping clock below 100 MHz (per Qualcomm sdhci-msm) */
	uint32_t dll = rd32(sdhc_va, V5_DLL_CONFIG);
	wr32(sdhc_va, V5_DLL_CONFIG, dll | (1u << 30));
	dmb_sy();
	wr32(sdhc_va, V5_DLL_CONFIG, dll | (1u << 30) | (1u << 29));
	dmb_sy();
	/* 400 kHz from XO (19.2 MHz, div=12, M=1, N=4) */
	gcc_set_sdcc1_rcg(0, 23, 1, 4);
	sdhci_sw_reset(SDHCI_RESET_ALL);
	wr32(sdhc_va, V5_VENDOR_SPEC, 0xa9cu);
	wr16(sdhc_va, SDHCI_HOST_CONTROL2, 0);
	wr8(sdhc_va, SDHCI_POWER_CONTROL, 0x0fu);
	sdhci_ack_pwrctl();
	wr16(sdhc_va, SDHCI_CLOCK_CONTROL, SDHCI_CLOCK_INT_EN);
	uint64_t t0 = now_us();
	while ((rd16(sdhc_va, SDHCI_CLOCK_CONTROL) & SDHCI_CLOCK_INT_STABLE) == 0 && now_us() - t0 < 50000ULL) {
		delay(10);
	}
	wr16(sdhc_va, SDHCI_CLOCK_CONTROL, SDHCI_CLOCK_INT_EN | SDHCI_CLOCK_CARD_EN);
	wr32(sdhc_va, SDHCI_INT_ENABLE, 0xffffffffu);
	wr32(sdhc_va, SDHCI_SIGNAL_ENABLE, 0);
	delay(2000);

	/* CMD0: GO_IDLE_STATE */
	if (sdhci_cmd_nodata(0, 0, SDHCI_CMD_RESP_NONE, NULL) != 0) {
		return EIO;
	}
	delay(1000);

	/* CMD1: SEND_OP_COND (high-capacity sector addressing) */
	t0 = now_us();
	uint32_t ocr = 0;
	for (;;) {
		if (sdhci_cmd_nodata(1, 0x40ff8080u, SDHCI_CMD_RESP_SHORT, resp) == 0) {
			ocr = resp[0];
			if (ocr & (1u << 31)) {
				break;
			}
		}
		if (now_us() - t0 > 1000000ULL) {
			hakios_tl("sdhci_msm: CMD1 OCR timeout (last=%#x)\n", ocr);
			return ETIMEDOUT;
		}
		delay(2000);
	}
	emmc_high_cap = (ocr & (1u << 30)) != 0;

	/* CMD2: ALL_SEND_CID, CMD3: SET_RELATIVE_ADDR(1), CMD7: SELECT_CARD(1) */
	if (sdhci_cmd_nodata(2, 0, SDHCI_CMD_RESP_LONG | SDHCI_CMD_CRC, resp) != 0) {
		return EIO;
	}
	emmc_rca = 1;
	if (sdhci_cmd_nodata(3, (uint32_t)emmc_rca << 16, SDHCI_CMD_RESP_SHORT | SDHCI_CMD_CRC | SDHCI_CMD_INDEX, resp) != 0) {
		return EIO;
	}
	if (sdhci_cmd_nodata(7, (uint32_t)emmc_rca << 16, SDHCI_CMD_RESP_SHORT_B | SDHCI_CMD_CRC | SDHCI_CMD_INDEX, resp) != 0) {
		return EIO;
	}
	/* CMD6: HS_TIMING = 1 (High-Speed) and BUS_WIDTH = 2 (8-bit) */
	(void)sdhci_cmd_nodata(6, 0x03b90100u, SDHCI_CMD_RESP_SHORT_B | SDHCI_CMD_CRC | SDHCI_CMD_INDEX, resp);
	(void)sdhci_cmd_nodata(6, 0x03b70200u, SDHCI_CMD_RESP_SHORT_B | SDHCI_CMD_CRC | SDHCI_CMD_INDEX, resp);

	/* Switch GCC SDCC1 APPS to 50 MHz (GPLL0=600MHz, src=1, hid=23 -> div 12) */
	wr16(sdhc_va, SDHCI_CLOCK_CONTROL, SDHCI_CLOCK_INT_EN);
	gcc_set_sdcc1_rcg(1, 23, 0, 0);
	wr8(sdhc_va, SDHCI_HOST_CONTROL, SDHCI_CTRL_8BITBUS | SDHCI_CTRL_HISPD);
	wr16(sdhc_va, SDHCI_CLOCK_CONTROL, SDHCI_CLOCK_INT_EN | SDHCI_CLOCK_CARD_EN);
	delay(1000);
	return 0;
}

static void
emmc_parse_gpt(void)
{
	uint8_t sec[EMMC_SECTOR];
	if (emmc_read_sectors_locked(1, sec, 1) != 0) {
		hakios_tl("sdhci_msm: failed to read GPT header (LBA 1)\n");
		return;
	}
	if (memcmp(sec, "EFI PART", 8) != 0) {
		hakios_tl("sdhci_msm: LBA 1 has no GPT signature (%02x %02x %02x %02x)\n", sec[0], sec[1], sec[2], sec[3]);
		return;
	}
	uint64_t last_lba = *(const uint64_t *)(sec + 48);
	uint64_t part_lba = *(const uint64_t *)(sec + 72);
	uint32_t num_ents = *(const uint32_t *)(sec + 80);
	uint32_t ent_size = *(const uint32_t *)(sec + 84);
	if (emmc_total_sectors == 0 && last_lba > 0) {
		emmc_total_sectors = last_lba + 34;
	}
	emmc_parts[0].sectors = emmc_total_sectors;
	hakios_tl("sdhci_msm: GPT valid: %u entries (ent=%uB @ LBA %llu), disk=%llu MB\n",
	    num_ents, ent_size, part_lba, (emmc_total_sectors * EMMC_SECTOR) >> 20);

	if (ent_size < 128 || ent_size > 512 || (EMMC_SECTOR % ent_size) != 0) {
		return;
	}
	uint32_t per_sec = EMMC_SECTOR / ent_size;
	uint32_t max_ents = num_ents > 128 ? 128 : num_ents;
	for (uint32_t i = 0; i < max_ents && emmc_nparts < EMMC_MAX_PARTS; i += per_sec) {
		if (emmc_read_sectors_locked(part_lba + (i / per_sec), sec, 1) != 0) {
			break;
		}
		for (uint32_t j = 0; j < per_sec && (i + j) < max_ents && emmc_nparts < EMMC_MAX_PARTS; j++) {
			const uint8_t *e = sec + j * ent_size;
			uint64_t type_lo = *(const uint64_t *)(e + 0);
			uint64_t type_hi = *(const uint64_t *)(e + 8);
			uint64_t first = *(const uint64_t *)(e + 32);
			uint64_t last = *(const uint64_t *)(e + 40);
			if ((type_lo == 0 && type_hi == 0) || last < first) {
				continue;
			}
			struct emmc_part *p = &emmc_parts[emmc_nparts];
			bzero(p, sizeof(*p));
			p->start_lba = first;
			p->sectors = last - first + 1;
			p->bsize = EMMC_SECTOR;
			/* Decode UTF-16LE GPT partition name to ASCII */
			size_t k = 0;
			for (; k < 36; k++) {
				uint16_t ch = (uint16_t)(e[56 + 2 * k] | (e[57 + 2 * k] << 8));
				if (ch == 0) {
					break;
				}
				p->name[k] = (ch >= 0x20 && ch < 0x7f && ch != '/') ? (char)ch : '_';
			}
			p->name[k] = 0;
			if (p->name[0] == 0) {
				snprintf(p->name, sizeof(p->name), "p%u", emmc_nparts);
			}
			if (p->sectors >= 32768 || strcmp(p->name, "darwin") == 0 ||
			    strncmp(p->name, "boot", 4) == 0 || strncmp(p->name, "modem", 5) == 0 ||
			    strncmp(p->name, "system", 6) == 0 || strcmp(p->name, "userdata") == 0) {
				hakios_tl("sdhci_msm:   part[%2u] %-16s lba=%llu..%llu (%llu MB)\n",
				    emmc_nparts, p->name, first, last, (p->sectors * EMMC_SECTOR) >> 20);
			}
			emmc_nparts++;
		}
	}
}

/* ---- XNU block & character devices (read-only) ---- */

static int
emmc_open(dev_t dev, int flags, __unused int devtype, __unused proc_t p)
{
	uint32_t part = (uint32_t)minor(dev);
	if (!emmc_ready || part >= emmc_nparts) {
		return ENXIO;
	}
	if (flags & FWRITE) {
		return EROFS;
	}
	return 0;
}

static int
emmc_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused proc_t p)
{
	return 0;
}

static void
emmc_strategy(buf_t bp)
{
	uint32_t part = (uint32_t)minor(buf_device(bp));
	if (!emmc_ready || part >= emmc_nparts) {
		buf_seterror(bp, ENXIO);
		buf_biodone(bp);
		return;
	}
	if (!(buf_flags(bp) & B_READ)) {
		buf_seterror(bp, EROFS);
		buf_biodone(bp);
		return;
	}
	uint64_t size = emmc_parts[part].sectors * EMMC_SECTOR;
	uint64_t offset = (uint64_t)buf_blkno(bp) * emmc_parts[part].bsize;
	uint64_t len = buf_count(bp);
	if (offset >= size) {
		buf_setresid(bp, (uint32_t)len);
		buf_biodone(bp);
		return;
	}
	if (len > size - offset) {
		len = size - offset;
	}
	caddr_t va = NULL;
	int err = buf_map(bp, &va);
	if (err == 0) {
		err = emmc_read_bytes(part, offset, (uint8_t *)va, len);
		buf_unmap(bp);
	}
	if (err != 0) {
		buf_seterror(bp, err);
	} else {
		buf_setresid(bp, (uint32_t)(buf_count(bp) - len));
	}
	buf_biodone(bp);
}

static int
emmc_ioctl(dev_t dev, u_long cmd, caddr_t data, __unused int fflag, __unused proc_t p)
{
	uint32_t part = (uint32_t)minor(dev);
	if (!emmc_ready || part >= emmc_nparts) {
		return ENXIO;
	}
	switch (cmd) {
	case DKIOCGETBLOCKSIZE:
		*(uint32_t *)data = emmc_parts[part].bsize;
		return 0;
	case DKIOCSETBLOCKSIZE: {
		uint32_t bs = *(uint32_t *)data;
		if (bs < 512 || bs > 4096 || (bs & (bs - 1)) != 0) {
			return EINVAL;
		}
		emmc_parts[part].bsize = bs;
		return 0;
	}
	case DKIOCGETPHYSICALBLOCKSIZE:
		*(uint32_t *)data = EMMC_SECTOR;
		return 0;
	case DKIOCGETBLOCKCOUNT:
		*(uint64_t *)data = (emmc_parts[part].sectors * EMMC_SECTOR) / emmc_parts[part].bsize;
		return 0;
	case DKIOCISWRITABLE:
		*(uint32_t *)data = 0;
		return 0;
	case DKIOCGETMAXBLOCKCOUNTREAD:
		*(uint64_t *)data = EMMC_BUF_BYTES / emmc_parts[part].bsize;
		return 0;
	default:
		return ENOTTY;
	}
}

static int
emmc_psize(dev_t dev)
{
	uint32_t part = (uint32_t)minor(dev);
	return (emmc_ready && part < emmc_nparts) ? (int)emmc_parts[part].bsize : -1;
}

static int
emmc_cread(dev_t dev, struct uio *uio, __unused int ioflag)
{
	uint32_t part = (uint32_t)minor(dev);
	if (!emmc_ready || part >= emmc_nparts) {
		return ENXIO;
	}
	if (uio_offset(uio) < 0) {
		return EINVAL;
	}
	uint64_t size = emmc_parts[part].sectors * EMMC_SECTOR;
	uint8_t *bounce = kalloc_data(EMMC_BUF_BYTES, Z_WAITOK);
	if (bounce == NULL) {
		return ENOMEM;
	}
	int err = 0;
	while (err == 0 && uio_resid(uio) > 0 && (uint64_t)uio_offset(uio) < size) {
		uint64_t at = (uint64_t)uio_offset(uio);
		uint64_t want = (uint64_t)uio_resid(uio);
		if (want > EMMC_BUF_BYTES) {
			want = EMMC_BUF_BYTES;
		}
		if (want > size - at) {
			want = size - at;
		}
		err = emmc_read_bytes(part, at, bounce, want);
		if (err == 0) {
			err = uiomove((caddr_t)bounce, (int)want, uio);
		}
	}
	kfree_data(bounce, EMMC_BUF_BYTES);
	return err;
}

static int
emmc_cwrite(__unused dev_t dev, __unused struct uio *uio, __unused int ioflag)
{
	return EROFS;
}

static const struct bdevsw emmc_bdevsw = {
	.d_open     = emmc_open,
	.d_close    = emmc_close,
	.d_strategy = emmc_strategy,
	.d_ioctl    = emmc_ioctl,
	.d_dump     = eno_dump,
	.d_psize    = emmc_psize,
	.d_type     = D_DISK,
};

static const struct cdevsw emmc_cdevsw = {
	.d_open       = emmc_open,
	.d_close      = emmc_close,
	.d_read       = emmc_cread,
	.d_write      = emmc_cwrite,
	.d_ioctl      = emmc_ioctl,
	.d_stop       = eno_stop,
	.d_reset      = eno_reset,
	.d_ttys       = NULL,
	.d_select     = eno_select,
	.d_mmap       = eno_mmap,
	.d_strategy   = eno_strat,
	.d_reserved_1 = eno_getc,
	.d_reserved_2 = eno_putc,
	.d_type       = D_DISK,
};

static uint64_t
fnv1a(const uint8_t *buf, size_t len, uint64_t h)
{
	for (size_t i = 0; i < len; i++) {
		h = (h ^ buf[i]) * 0x100000001b3ULL;
	}
	return h;
}

static void
emmc_run_bench(void)
{
	/* Pick a large read-only partition (prefer boot_a / boot_b / system_a) for 4 MiB verify + speed test */
	uint32_t part = 0;
	for (uint32_t i = 1; i < emmc_nparts; i++) {
		if (emmc_parts[i].sectors >= 8192) {
			part = i;
			if (strncmp(emmc_parts[i].name, "boot", 4) == 0 ||
			    strncmp(emmc_parts[i].name, "system", 6) == 0) {
				break;
			}
		}
	}
	uint8_t *buf = kalloc_data(EMMC_BUF_BYTES, Z_WAITOK);
	if (!buf) {
		return;
	}
	const uint64_t test_bytes = 4ULL * 1024 * 1024;
	bool saved_adma = emmc_use_adma;

	/* Verify first 64 KiB matches between single-sector CMD17 and multi-sector CMD18 ADMA64 */
	const uint32_t verify_len = 65536u;
	uint64_t h_single = 0xcbf29ce484222325ULL;
	int e1 = 0;
	for (uint32_t off = 0; off < verify_len && e1 == 0; off += EMMC_SECTOR) {
		e1 = emmc_read_bytes(part, off, buf + off, EMMC_SECTOR);
	}
	if (e1 == 0) {
		h_single = fnv1a(buf, verify_len, h_single);
	}
	uint64_t h_multi = 0xcbf29ce484222325ULL;
	int e2 = emmc_read_bytes(part, 0, buf, verify_len);
	if (e2 == 0) {
		h_multi = fnv1a(buf, verify_len, h_multi);
	}
	hakios_tl("sdhci_msm: verify %s 64KB: cmd17=%llx(e=%d) cmd18=%llx(e=%d) %s hdr=\"%.8s\"\n",
	    emmc_parts[part].name, h_single, e1, h_multi, e2,
	    (e1 == 0 && e2 == 0 && h_single == h_multi) ? "MATCH" : "MISMATCH",
	    (e2 == 0 && buf[0] >= 0x20 && buf[0] < 0x7f) ? (const char *)buf : "bin");
	(void)saved_adma;

	/* Sequential 4 MiB throughput test */
	uint64_t t0 = now_us();
	uint64_t h = 0xcbf29ce484222325ULL;
	int err = 0;
	for (uint64_t off = 0; off < test_bytes && err == 0; off += EMMC_BUF_BYTES) {
		err = emmc_read_bytes(part, off, buf, EMMC_BUF_BYTES);
		if (err == 0) {
			h = fnv1a(buf, EMMC_BUF_BYTES, h);
		}
	}
	uint64_t us = now_us() - t0;
	hakios_tl("sdhci_msm: bench %s 4MB (%s): err=%d time=%llu ms speed=%llu MB/s fnv=%llx\n",
	    emmc_parts[part].name, emmc_use_adma ? "ADMA64" : "PIO",
	    err, us / 1000ULL, us ? (test_bytes * 1000000ULL / us) >> 20 : 0ULL, h);
	kfree_data(buf, EMMC_BUF_BYTES);
}

/* ---- HakiOS storage hooks ---- */

void
hakios_ufs_init(void)
{
	uint32_t emmc = 0, pio_only = 0;
	if (!PE_parse_boot_argn("emmc", &emmc, sizeof(emmc)) || emmc == 0) {
		return;
	}
	(void)PE_parse_boot_argn("emmc_pio", &pio_only, sizeof(pio_only));

	gcc_va = ml_io_map(GCC_PHYS, GCC_SIZE);
	sdhc_va = ml_io_map(SDHC1_PHYS, SDHC1_SIZE);
	cqhci_va = ml_io_map(CQHCI_PHYS, CQHCI_SIZE);
	if (!gcc_va || !sdhc_va) {
		hakios_tl("sdhci_msm: ml_io_map failed\n");
		return;
	}
	if (sdhci_enable_clocks() != 0) {
		return;
	}

	uint16_t h_ver = rd16(sdhc_va, SDHCI_HOST_VERSION);
	uint32_t v5_ver = rd32(sdhc_va, V5_VERSION);
	uint32_t cap0 = rd32(sdhc_va, SDHCI_CAPABILITIES);
	uint32_t cap1 = rd32(sdhc_va, SDHCI_CAPABILITIES_1);
	uint32_t pstate = rd32(sdhc_va, SDHCI_PRESENT_STATE);
	uint32_t vspec = rd32(sdhc_va, V5_VENDOR_SPEC);
	uint8_t  hc1 = rd8(sdhc_va, SDHCI_HOST_CONTROL);
	uint16_t hc2 = rd16(sdhc_va, SDHCI_HOST_CONTROL2);
	uint16_t clk = rd16(sdhc_va, SDHCI_CLOCK_CONTROL);
	uint8_t  pwr = rd8(sdhc_va, SDHCI_POWER_CONTROL);
	uint32_t cqcfg = cqhci_va ? rd32(cqhci_va, CQHCI_CFG) : 0;

	hakios_tl("sdhci_msm: SDHC1 @ 0x%lx h_ver=%#x v5=%#x cap=%#x/%#x pstate=%#x hc=%#x/%#x clk=%#x pwr=%#x vspec=%#x cq=%#x\n",
	    SDHC1_PHYS, h_ver, v5_ver, cap0, cap1, pstate, hc1, hc2, clk, pwr, vspec, cqcfg);
	hakios_tl("sdhci_msm: GCC apps_cbcr=%#x ahb=%#x ice=%#x cmd_rcg=%#x cfg_rcg=%#x m=%#x n=%#x d=%#x dll=%#x/%#x vspec3=%#x\n",
	    rd32(gcc_va, GCC_SDCC1_APPS_CBCR), rd32(gcc_va, GCC_SDCC1_AHB_CBCR), rd32(gcc_va, GCC_SDCC1_ICE_CBCR),
	    rd32(gcc_va, GCC_SDCC1_APPS_CMD_RCGR), rd32(gcc_va, GCC_SDCC1_APPS_CFG_RCGR),
	    rd32(gcc_va, GCC_SDCC1_APPS_M), rd32(gcc_va, GCC_SDCC1_APPS_N), rd32(gcc_va, GCC_SDCC1_APPS_D),
	    rd32(sdhc_va, V5_DLL_CONFIG), rd32(sdhc_va, V5_DLL_STATUS), rd32(sdhc_va, V5_VENDOR_SPEC3));

	/* Disable CQHCI if ABL left command queueing on, so legacy SDHCI commands work cleanly. */
	if (cqhci_va && (cqcfg & 1u)) {
		wr32(cqhci_va, CQHCI_CFG, cqcfg & ~1u);
		dmb_sy();
	}
	sdhci_ack_pwrctl();
	wr32(sdhc_va, SDHCI_INT_ENABLE, 0xffffffffu);
	wr32(sdhc_va, SDHCI_SIGNAL_ENABLE, 0);

	/* Allocate contiguous DMA bounce buffer and ADMA2 descriptor page. */
	vm_offset_t dma_va = 0, desc_va = 0;
	if (!pio_only && (cap0 & (1u << 19)) && (cap0 & (1u << 28))) {
		if (kmem_alloc_contig(kernel_map, &dma_va, EMMC_BUF_BYTES, PAGE_MASK, 0, 0, KMA_KOBJECT, VM_KERN_MEMORY_IOKIT) == KERN_SUCCESS &&
		    kmem_alloc_contig(kernel_map, &desc_va, PAGE_SIZE, PAGE_MASK, 0, 0, KMA_KOBJECT, VM_KERN_MEMORY_IOKIT) == KERN_SUCCESS) {
			emmc_dma_buf = (uint8_t *)dma_va;
			emmc_dma_pa = kvtophys(dma_va);
			emmc_adma_desc = (struct adma2_desc64 *)desc_va;
			emmc_adma_pa = kvtophys(desc_va);
			emmc_use_adma = (emmc_dma_pa != 0 && emmc_adma_pa != 0);
			hakios_tl("sdhci_msm: 64-bit ADMA2 buffer pa=%#llx desc=%#llx\n", emmc_dma_pa, emmc_adma_pa);
		}
	}

	emmc_lck_grp = lck_grp_alloc_init("sdhci_msm", LCK_GRP_ATTR_NULL);
	emmc_mtx = lck_mtx_alloc_init(emmc_lck_grp, LCK_ATTR_NULL);

	/* Try live card left initialized by ABL first (ADMA64 first so HS200/HS400 stays untouched, then PIO). */
	bool need_cold = (emmc_probe_live_card() != 0);
	if (!need_cold) {
		uint8_t test[EMMC_SECTOR];
		bzero(test, sizeof(test));
		int r_dma = emmc_use_adma ? sdhci_read_adma64(17, 1, test, 1) : ENXIO;
		if (r_dma == 0 && memcmp(test, "EFI PART", 8) == 0) {
			hakios_tl("sdhci_msm: live LBA 1 ADMA64 MATCH (keeping ABL HS200/HS400 mode!)\n");
		} else {
			hakios_tl("sdhci_msm: live LBA 1 ADMA64 rc=%d sig=%02x%02x%02x%02x%02x%02x%02x%02x\n",
			    r_dma, test[0], test[1], test[2], test[3], test[4], test[5], test[6], test[7]);
			bzero(test, sizeof(test));
			int r_pio = sdhci_read_pio(17, 1, test, 1);
			if (r_pio == 0 && memcmp(test, "EFI PART", 8) == 0) {
				hakios_tl("sdhci_msm: live LBA 1 PIO MATCH (keeping ABL mode)\n");
			} else {
				hakios_tl("sdhci_msm: live LBA 1 PIO rc=%d sig=%02x%02x%02x%02x%02x%02x%02x%02x, running cold init\n",
				    r_pio, test[0], test[1], test[2], test[3], test[4], test[5], test[6], test[7]);
				need_cold = true;
			}
		}
	}
	if (need_cold && emmc_cold_init() != 0) {
		hakios_tl("sdhci_msm: eMMC init failed\n");
		return;
	}

	/* Read EXT_CSD (CMD8) to get exact sector count */
	uint8_t ext_csd[EMMC_SECTOR];
	int ext_err = emmc_use_adma ? sdhci_read_adma64(8, 0, ext_csd, 1) : ENXIO;
	if (ext_err != 0) {
		ext_err = sdhci_read_pio(8, 0, ext_csd, 1);
	}
	if (ext_err == 0) {
		emmc_total_sectors = (uint64_t)(*(const uint32_t *)(ext_csd + 212));
		hakios_tl("sdhci_msm: EXT_CSD rev=%u sec_count=%llu (%llu MB)\n",
		    ext_csd[192], emmc_total_sectors, (emmc_total_sectors * EMMC_SECTOR) >> 20);
	} else {
		hakios_tl("sdhci_msm: CMD8 EXT_CSD failed (%d)\n", ext_err);
	}

	/* Entry 0: whole eMMC device */
	bzero(&emmc_parts[0], sizeof(emmc_parts[0]));
	strlcpy(emmc_parts[0].name, "emmc0", sizeof(emmc_parts[0].name));
	emmc_parts[0].start_lba = 0;
	emmc_parts[0].sectors = emmc_total_sectors;
	emmc_parts[0].bsize = EMMC_SECTOR;
	emmc_nparts = 1;

	emmc_parse_gpt();

	emmc_bmajor = bdevsw_add(-1, &emmc_bdevsw);
	emmc_cmajor = emmc_bmajor < 0 ? -1 : cdevsw_add_with_bdev(-1, &emmc_cdevsw, emmc_bmajor);
	if (emmc_cmajor < 0) {
		hakios_tl("sdhci_msm: failed to register block/char major\n");
		return;
	}

	/* Create /dev/emmc0, /dev/remmc0 and /dev/emmc_<NAME>, /dev/remmc_<NAME> */
	(void)devfs_make_node(makedev(emmc_bmajor, 0), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "emmc0");
	(void)devfs_make_node(makedev(emmc_cmajor, 0), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "remmc0");
	uint32_t made = 0;
	for (uint32_t i = 1; i < emmc_nparts; i++) {
		if (devfs_make_node(makedev(emmc_bmajor, i), DEVFS_BLOCK, UID_ROOT, GID_OPERATOR, 0640, "emmc_%s", emmc_parts[i].name) != NULL) {
			(void)devfs_make_node(makedev(emmc_cmajor, i), DEVFS_CHAR, UID_ROOT, GID_OPERATOR, 0640, "remmc_%s", emmc_parts[i].name);
			made++;
		}
	}
	emmc_ready = true;
	hakios_tl("sdhci_msm: eMMC READY (read-only, %s, %u partitions as /dev/emmc_NAME)\n",
	    emmc_use_adma ? "64-bit ADMA2" : "PIO", made);

	if (emmc >= 2) {
		emmc_run_bench();
	}
}

void
hakios_ufs_report(const char *when)
{
	if (!emmc_ready) {
		return;
	}
	hakios_tl("sdhci_msm: %s: reads=%llu bytes=%llu KB errors=%llu pio_fallbacks=%llu\n",
	    when ? when : "", stat_reads, stat_bytes >> 10, stat_errors, stat_pio_fallbacks);
}

bool
hakios_ufs_dev(dev_t dev)
{
	return emmc_ready && (major(dev) == emmc_bmajor || major(dev) == emmc_cmajor);
}

int
hakios_ufs_read_partition(const char *name, uint64_t offset, uint8_t *dst, uint64_t len, uint64_t *bytes)
{
	if (!emmc_ready || name == NULL) {
		return ENXIO;
	}
	for (uint32_t i = 1; i < emmc_nparts; i++) {
		if (strcmp(emmc_parts[i].name, name) == 0) {
			int err = emmc_read_bytes(i, offset, dst, len);
			if (bytes) {
				*bytes = (err == 0) ? len : 0;
			}
			return err;
		}
	}
	return ENOENT;
}

void
hakios_ufs_quiesce(void)
{
	/* Nothing to undo: read-only polled controller with no IRQs enabled. */
}

void
hakios_var_save_on_return(void)
{
}
