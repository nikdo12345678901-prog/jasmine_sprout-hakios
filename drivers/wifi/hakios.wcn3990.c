/*
 * Qualcomm WCN3990 Wi-Fi (SNOC) bring-up driver for Xiaomi Mi A2 (jasmine-sprout, SDM660).
 *
 * Hardware map from devices/jasmine-sprout/prebuilt/device-tree.dtb + vendor SDM660 DTB:
 *   SMEM                 : 0x86000000 (2 MB), APSS (0) <-> MPSS (1) partition
 *   MPSS PIL (q6v5-mss)  : qdsp6 @ 0x04080000 (qdsp6v62-1-5), rmb @ 0x04180000
 *                          halt_q6 @ 0x01f63000, halt_modem @ 0x01f65000, halt_nc @ 0x01f64000
 *                          GCC @ 0x00100000, restart_reg @ 0x00179000
 *                          APCS IPC @ 0x17911008 bit 14 (smp2p) / bit 15 (glink)
 *   MPSS memory          : mba @ 0x94800000 (2 MB), mpss @ 0x8ac00000 (126 MB), mdata @ 0x94a00000 (16 KB)
 *                          wlan-msa @ 0x85700000 (1 MB)
 *   WCN3990 SNOC         : 0x18800000 (8 MB), Apps SMMU @ 0x016c0000 (SIDs 0x1a00, 0x1a01)
 *   WCN3990 rails (RPM)  : PM660 ldoa L5 (0.848V cx-mx), L6 (1.304V rfa), L9 (1.8V xo), L19 (3.312V ch0)
 *
 * Boot-arg wifi=N (step-by-step bring-up):
 *   wifi=1 : read-only hardware survey (SMEM TOC/MPSS partition, Apps SMMU, TZ PAS check, firmware check)
 *   wifi=2 : step 1 + enable WCN3990 PM660 L5/L6/L9/L19 rails via SDM660 GLINK-RPM / SMD-RPM
 *   wifi=3 : step 2 + boot mba.mbn on SDM660 MPSS Hexagon QDSP6 (RMB PBL=1 MBA=2 XPU unlocked)
 *   wifi=4 : step 3 + load/auth modem.mdt + modem.b* -> SMP2P ready -> MPSS GLINK "IPCRTR" -> QRTR services (WLFW 0x45)
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <stdarg.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/hakios.input.h>
#include <sys/hakios.sta.h>
#include <sys/systm.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
extern void ml_io_unmap(vm_offset_t addr, vm_size_t sz);
extern uint64_t kvtophys(vm_offset_t va);
extern void hakios_tl(const char *format, ...) __printflike(1, 2);
extern void thread_set_thread_name(thread_t thread, const char *name);
extern void hakios_apple80211_summary(void);
extern void hakios_image_release(const char *dir, const char *name);

static LCK_GRP_DECLARE(g_wcn_lck_grp, "hakios-wcn3990");
static LCK_MTX_DECLARE(g_wcn_qmi_lck, &g_wcn_lck_grp);

static void mpss_shutdown(void);
static void smmu_wcn_restore(void);
static void sleep_ms(uint32_t ms);
static volatile bool g_glink_bg_run;
static volatile bool g_async_running;

void
hakios_wifi_stop(void)
{
	for (unsigned ms = 0; g_async_running && ms < 30000; ms += 10) {
		sleep_ms(10);
	}
	hakios_apple80211_summary();
	hakios_lx_stop();
	g_glink_bg_run = false;
	mpss_shutdown();
	smmu_wcn_restore();
}

void
hakios_wifi_quiesce(void)
{
	/* Interrupts may be off (panic / 5-finger exit): no mutexes or sleeps here */
	hakios_apple80211_summary();
	g_glink_bg_run = false;
	smmu_wcn_restore();
}

static inline uint32_t
rd(vm_offset_t addr)
{
	return *(volatile uint32_t *)addr;
}

static inline void
wr(vm_offset_t addr, uint32_t val)
{
	*(volatile uint32_t *)addr = val;
}

static inline void
dsb(void)
{
	__asm__ volatile("dsb sy" ::: "memory");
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

/* Safe MMIO/WCOMB copy & zero: never call XNU bzero() (uses dc zva) on VM_WIMG_WCOMB */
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
		b[i] = 0u;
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

/* ---- TrustZone SCM helpers (SMC64 std SIP convention, same as hakios.mpss.c) ---- */
#define SCM_64                  (1ULL << 30)
#define SCM_SIP                 (2ULL << 24)
#define SCM_CALL(svc, cmd)      (((uint64_t)(svc) << 8) | (cmd))
#define SCM_PAS_IS_SUPPORTED    SCM_CALL(2, 7)
#define SCM_MP_ASSIGN           SCM_CALL(0xc, 0x16)
#define SCM_ASSIGN_ARGS         0x1117ULL       /* 7 args: RO, VAL, RO, VAL, RO, VAL, VAL */
#define SCM_INTERRUPTED         1ULL

#define VMID_HLOS               3u
#define VMID_MSS_MSA            15u
#define VMID_WLAN               24u
#define VMID_WLAN_CE            25u
#define VM_PERM_RW              6u
#define VM_PERM_RWX             7u
#define OWNER_HLOS              (1u << 0)
#define OWNER_MSS               (1u << 1)
#define OWNER_WLAN              (1u << 2)
#define OWNER_WLAN_CE           (1u << 3)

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

		__asm__ volatile("smc #0"
		    : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
		    :
		    : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		session = x6;
		if (x0 != SCM_INTERRUPTED) {
			if (ans_out) {
				*ans_out = x1;
			}
			return (int32_t)x0;
		}
	}
	return -1;
}

static bool
scm_xfer_owner(uint64_t phys, uint64_t size, uint32_t *cur_mask, uint32_t new_mask, const char *tag)
{
	if (*cur_mask == new_mask) {
		return true;
	}
	struct {
		uint64_t address, size;                 /* +0 */
		uint64_t pad0[6];
		uint32_t sources[4];                    /* +64 */
		uint32_t pad1[12];
		struct {                                /* +128 */
			uint32_t vmid, permission;
			uint64_t context;
			uint32_t context_size, unused;
		} dests[4];
		uint8_t  pad2[16];
		uint64_t more[7];                       /* +240 */
	} *page;
	vm_offset_t mem = 0;
	if (kmem_alloc(kernel_map, &mem, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		hakios_tl("wcn3990: scm_xfer(%s): kmem_alloc failed\n", tag);
		return false;
	}
	page = (void *)mem;
	page->address = phys;
	page->size = size;
	uint32_t nsrc = 0, ndst = 0;
	if (*cur_mask & OWNER_HLOS)    page->sources[nsrc++] = VMID_HLOS;
	if (*cur_mask & OWNER_MSS)     page->sources[nsrc++] = VMID_MSS_MSA;
	if (*cur_mask & OWNER_WLAN)    page->sources[nsrc++] = VMID_WLAN;
	if (*cur_mask & OWNER_WLAN_CE) page->sources[nsrc++] = VMID_WLAN_CE;
	if (new_mask & OWNER_HLOS) {
		page->dests[ndst].vmid = VMID_HLOS;
		page->dests[ndst].permission = VM_PERM_RWX;
		ndst++;
	}
	if (new_mask & OWNER_MSS) {
		page->dests[ndst].vmid = VMID_MSS_MSA;
		page->dests[ndst].permission = VM_PERM_RW;
		ndst++;
	}
	if (new_mask & OWNER_WLAN) {
		page->dests[ndst].vmid = VMID_WLAN;
		page->dests[ndst].permission = VM_PERM_RW;
		ndst++;
	}
	if (new_mask & OWNER_WLAN_CE) {
		page->dests[ndst].vmid = VMID_WLAN_CE;
		page->dests[ndst].permission = VM_PERM_RW;
		ndst++;
	}
	uint64_t pa = kvtophys(mem);
	page->more[0] = nsrc * 4u;
	page->more[1] = pa + 128u;
	page->more[2] = ndst * sizeof(page->dests[0]);
	page->more[3] = 0u;
	for (vm_offset_t line = mem; line < mem + PAGE_SIZE; line += 64) {
		__asm__ volatile("dc civac, %0" :: "r"(line));
	}
	dsb();
	uint64_t ans = ~0ULL;
	int32_t rc = scm_call(SCM_MP_ASSIGN, SCM_ASSIGN_ARGS, pa, 16u, pa + 64u, pa + 240u, &ans);
	kmem_free(kernel_map, mem, PAGE_SIZE);
	hakios_tl("wcn3990: scm_xfer(%s %#llx+%#llx %u->%u): rc=%d ans=%#llx\n",
	    tag, phys, size, *cur_mask, new_mask, rc, ans);
	if (rc == 0 && ans == 0) {
		*cur_mask = new_mask;
		return true;
	}
	return false;
}

/* ---- SMEM & SMP2P helpers (APSS <-> MPSS partition) ---- */
#define SMEM_PHYS               0x86000000UL
#define SMEM_SIZE               0x00200000u
#define SMEM_CANARY             0xa5a5u
#define SMEM_HOST_APPS          0u
#define SMEM_HOST_MPSS          1u
#define SMEM_HOST_GLOBAL        0xfffeu

#define ITEM_CRASH_REASON       421u
#define ITEM_SMP2P_OURS         428u
#define ITEM_SMP2P_THEIRS       435u
#define ITEM_GLINK_DESC         478u
#define ITEM_GLINK_OUR_Q        479u
#define ITEM_GLINK_THEIR_Q      480u

#define SMP2P_MAGIC             0x504d5324u /* "$SMP" */
#define SMP2P_VERSION           1u
#define SMP2P_RESTART_ACKS      1u
#define SMP2P_RESTART_DONE      (1u << 0)
#define SMP2P_RESTART_ACK       (1u << 1)
#define DSP_FATAL               (1u << 0)
#define DSP_READY               (1u << 1)
#define DSP_HANDOVER            (1u << 2)
#define DSP_STOP_ACK            (1u << 3)
#define DSP_SHUTDOWN_ACK        (1u << 7)

#define APPS_SMMU_PHYS          0x016c0000UL
#define APPS_SMMU_SIZE          0x00040000u
#define APCS_IPC_PHYS           0x17911000UL
#define APCS_IPC_REG            0x008u
#define APCS_IPC_RPM_BIT        (1u << 0)
#define APCS_IPC_MPSS_SMP2P_BIT (1u << 14)
#define APCS_IPC_MPSS_GLINK_BIT (1u << 15)

struct smem_toc_hdr {
	uint8_t  magic[4];
	uint32_t version, count, reserved[5];
};

struct smem_toc_entry {
	uint32_t offset, size, flags;
	uint16_t host0, host1;
	uint32_t cacheline, reserved[7];
};

struct smem_prt_hdr {
	uint8_t  magic[4];
	uint16_t host0, host1;
	uint32_t size, free_uncached, free_cached, reserved[3];
};

struct smem_item_hdr {
	uint16_t canary, item;
	uint32_t size;
	uint16_t padding_data, padding_header;
	uint32_t reserved;
};

struct smp2p_entry {
	char     name[16];
	uint32_t value;
};

struct smp2p_item {
	uint32_t magic;
	uint32_t version;       /* low8=ver, hi=features */
	uint16_t local_pid, remote_pid;
	uint16_t total_entries, valid_entries;
	uint32_t flags;
	struct smp2p_entry entry[16];
};

static volatile uint8_t *g_smem;
static uint32_t g_mpss_prt_off, g_mpss_prt_sz, g_mpss_prt_cl;
static vm_offset_t g_apcs_ipc;

static bool
smem_ensure(void)
{
	if (!g_smem) {
		g_smem = (volatile uint8_t *)ml_io_map_unmappable(SMEM_PHYS, SMEM_SIZE, VM_WIMG_WCOMB);
	}
	if (!g_apcs_ipc) {
		g_apcs_ipc = ml_io_map(APCS_IPC_PHYS, 0x1000);
	}
	return g_smem != NULL;
}

static void
smem_read(uint32_t off, void *dst, uint32_t len)
{
	uint8_t *out = (uint8_t *)dst;
	for (uint32_t i = 0; i < len; i++) {
		out[i] = g_smem[off + i];
	}
}

static uint32_t
smem_rd32(uint32_t off)
{
	return *(volatile uint32_t *)(g_smem + off);
}

static void
smem_wr32(uint32_t off, uint32_t val)
{
	*(volatile uint32_t *)(g_smem + off) = val;
}

static bool
smem_find_mpss_prt(void)
{
	if (g_mpss_prt_off != 0) return true;
	if (!smem_ensure()) return false;
	struct smem_toc_hdr toc;
	smem_read(SMEM_SIZE - 0x1000u, &toc, sizeof(toc));
	if (memcmp(toc.magic, "$TOC", 4) != 0 || toc.count > 64u) return false;
	for (uint32_t i = 0; i < toc.count; i++) {
		struct smem_toc_entry e;
		smem_read(SMEM_SIZE - 0x1000u + (uint32_t)sizeof(toc) + i * (uint32_t)sizeof(e), &e, sizeof(e));
		if ((e.host0 == SMEM_HOST_APPS && e.host1 == SMEM_HOST_MPSS) ||
		    (e.host0 == SMEM_HOST_MPSS && e.host1 == SMEM_HOST_APPS)) {
			g_mpss_prt_off = e.offset;
			g_mpss_prt_sz  = e.size;
			g_mpss_prt_cl  = e.cacheline;
			return true;
		}
	}
	return false;
}

static uint32_t
smem_mpss_find(uint32_t item_id, uint32_t *size_out)
{
	if (!smem_find_mpss_prt()) return 0;
	struct smem_prt_hdr p;
	smem_read(g_mpss_prt_off, &p, sizeof(p));
	if (memcmp(p.magic, "$PRT", 4) != 0) return 0;
	/* Uncached region (grows up) */
	uint32_t at = (uint32_t)sizeof(p);
	while (at + sizeof(struct smem_item_hdr) <= p.free_uncached && at < p.size) {
		struct smem_item_hdr ih;
		smem_read(g_mpss_prt_off + at, &ih, sizeof(ih));
		if (ih.canary != SMEM_CANARY || ih.size > p.size) break;
		if (ih.item == item_id) {
			if (size_out) *size_out = ih.size - ih.padding_data;
			return g_mpss_prt_off + at + (uint32_t)sizeof(ih) + ih.padding_header;
		}
		at += (uint32_t)sizeof(ih) + ih.padding_header + ih.size;
	}
	/* Cached region (grows down) */
	if (g_mpss_prt_cl && (g_mpss_prt_cl & (g_mpss_prt_cl - 1u)) == 0) {
		uint32_t step = ((uint32_t)sizeof(struct smem_item_hdr) + g_mpss_prt_cl - 1u) & ~(g_mpss_prt_cl - 1u);
		at = p.size - step;
		while (at > p.free_cached && at < p.size) {
			struct smem_item_hdr ih;
			smem_read(g_mpss_prt_off + at, &ih, sizeof(ih));
			if (ih.canary != SMEM_CANARY || ih.size > at) break;
			if (ih.item == item_id) {
				if (size_out) *size_out = ih.size - ih.padding_data;
				return g_mpss_prt_off + at - ih.size;
			}
			if (at < ih.size + step) break;
			at -= ih.size + step;
		}
	}
	return 0;
}

/* Allocate uncached item in APSS<->MPSS partition (only called before MPSS runs, so no HW spinlock contention) */
static uint32_t
smem_mpss_alloc(uint32_t item_id, uint32_t bytes)
{
	uint32_t sz = 0;
	uint32_t existing = smem_mpss_find(item_id, &sz);
	if (existing != 0 && sz >= bytes) {
		return existing;
	}
	if (!smem_find_mpss_prt()) return 0;
	struct smem_prt_hdr p;
	smem_read(g_mpss_prt_off, &p, sizeof(p));
	if (memcmp(p.magic, "$PRT", 4) != 0 || p.free_uncached > p.free_cached) return 0;
	uint32_t aligned = (bytes + 7u) & ~7u;
	uint32_t need = (uint32_t)sizeof(struct smem_item_hdr) + aligned;
	if (p.free_uncached + need > p.free_cached) return 0;
	uint32_t at = p.free_uncached;
	smem_wr32(g_mpss_prt_off + at + 0u, SMEM_CANARY | (item_id << 16));
	smem_wr32(g_mpss_prt_off + at + 4u, aligned);
	smem_wr32(g_mpss_prt_off + at + 8u, aligned - bytes);
	smem_wr32(g_mpss_prt_off + at + 12u, 0u);
	uint32_t data_off = g_mpss_prt_off + at + (uint32_t)sizeof(struct smem_item_hdr);
	for (uint32_t z = 0; z < aligned; z += 4u) {
		smem_wr32(data_off + z, 0u);
	}
	dsb();
	smem_wr32(g_mpss_prt_off + 12u, at + need); /* p.free_uncached */
	dsb();
	return data_off;
}

static uint32_t g_smp2p_ours_off;
static bool g_smp2p_agreed, g_smp2p_restart_acked;

static void
smp2p_setup_ours(void)
{
	g_smp2p_ours_off = smem_mpss_alloc(ITEM_SMP2P_OURS, sizeof(struct smp2p_item));
	if (!g_smp2p_ours_off) {
		hakios_tl("wcn3990: 4: failed to allocate SMP2P item %u\n", ITEM_SMP2P_OURS);
		return;
	}
	for (uint32_t z = 0; z < sizeof(struct smp2p_item); z += 4u) {
		smem_wr32(g_smp2p_ours_off + z, 0u);
	}
	dsb();
	smem_wr32(g_smp2p_ours_off + 0u, SMP2P_MAGIC);
	smem_wr32(g_smp2p_ours_off + 8u, SMEM_HOST_APPS | (SMEM_HOST_MPSS << 16));
	uint32_t nm[4] = { 0 };
	strlcpy((char *)nm, "master-kernel", sizeof(nm));
	for (uint32_t i = 0; i < 4u; i++) {
		smem_wr32(g_smp2p_ours_off + 20u + 4u * i, nm[i]);
	}
	smem_wr32(g_smp2p_ours_off + 12u, 16u | (1u << 16)); /* total=16, valid=1 */
	smem_wr32(g_smp2p_ours_off + 4u, (SMP2P_RESTART_ACKS << 8));
	dsb();
	smem_wr32(g_smp2p_ours_off + 4u, (SMP2P_RESTART_ACKS << 8) | SMP2P_VERSION);
	dsb();
	g_smp2p_agreed = false;
	g_smp2p_restart_acked = false;
	if (g_apcs_ipc) {
		wr(g_apcs_ipc + APCS_IPC_REG, APCS_IPC_MPSS_SMP2P_BIT);
	}
	hakios_tl("wcn3990: 4: SMP2P item %u ready at SMEM+%#x\n", ITEM_SMP2P_OURS, g_smp2p_ours_off);
}

static void
smp2p_handle_theirs(const struct smp2p_item *t)
{
	if (!g_smp2p_ours_off) return;
	struct smp2p_item o;
	smem_read(g_smp2p_ours_off, &o, sizeof(o));
	if (!g_smp2p_agreed && (t->version & 0xffu) == SMP2P_VERSION) {
		uint32_t feat = (o.version >> 8) & (t->version >> 8);
		if (feat != (o.version >> 8)) {
			smem_wr32(g_smp2p_ours_off + 4u, (feat << 8) | SMP2P_VERSION);
			dsb();
		}
		g_smp2p_agreed = true;
	}
	bool done = (t->flags & SMP2P_RESTART_DONE) != 0;
	if (done != g_smp2p_restart_acked) {
		g_smp2p_restart_acked = done;
		uint32_t nf = (o.flags & ~SMP2P_RESTART_ACK) | (done ? SMP2P_RESTART_ACK : 0u);
		smem_wr32(g_smp2p_ours_off + 16u, nf);
		dsb();
		if (g_apcs_ipc) {
			wr(g_apcs_ipc + APCS_IPC_REG, APCS_IPC_MPSS_SMP2P_BIT);
		}
	}
}

/* ---- Step 1: Read-only SMEM + Apps SMMU + TZ + FW survey ---- */
static uint32_t
smem_prt_find(uint32_t prt_off, uint32_t prt_sz, uint16_t item, uint32_t *out_sz)
{
	struct smem_prt_hdr p;
	smem_read(prt_off, &p, sizeof(p));
	if (memcmp(p.magic, "$PRT", 4) != 0) return 0;
	uint32_t at = (uint32_t)sizeof(p);
	while (at + sizeof(struct smem_item_hdr) <= p.free_uncached && at < prt_sz) {
		struct smem_item_hdr ih;
		smem_read(prt_off + at, &ih, sizeof(ih));
		if (ih.canary != SMEM_CANARY || ih.size > prt_sz) break;
		if (ih.item == item) {
			if (out_sz) *out_sz = ih.size - ih.padding_data;
			return prt_off + at + (uint32_t)sizeof(ih) + ih.padding_header;
		}
		at += (uint32_t)sizeof(ih) + ih.padding_header + ih.size;
	}
	uint32_t cat = prt_sz;
	while (cat > p.free_cached && cat >= p.free_uncached + sizeof(struct smem_item_hdr)) {
		struct smem_item_hdr ih;
		smem_read(prt_off + cat - (uint32_t)sizeof(ih), &ih, sizeof(ih));
		if (ih.canary != SMEM_CANARY || ih.size > prt_sz || ih.size > cat) break;
		uint32_t data_off = cat - (uint32_t)sizeof(ih) - ih.size;
		if (ih.item == item) {
			if (out_sz) *out_sz = ih.size - ih.padding_data;
			return prt_off + data_off;
		}
		cat = data_off;
	}
	return 0;
}

static void
mpss_dump_smem_diag(const char *tag)
{
	if (!smem_find_mpss_prt()) return;
	uint32_t tsz = 0, toff = smem_mpss_find(ITEM_SMP2P_THEIRS, &tsz);
	if (toff && tsz >= sizeof(struct smp2p_item)) {
		struct smp2p_item t;
		smem_read(toff, &t, sizeof(t));
		if (t.magic == SMP2P_MAGIC) {
			for (uint32_t e = 0; e < t.valid_entries && e < 16u; e++) {
				hakios_tl("wcn3990: %s: SMP2P[%u] \"%.16s\"=%#x\n",
				    tag, e, t.entry[e].name, t.entry[e].value);
			}
		}
	}
	/* Search both MPSS partition and GLOBAL partition (0x1000) for SMEM_SSR_REASON_MSS0 (421) */
	uint32_t csz = 0, coff = smem_mpss_find(ITEM_CRASH_REASON, &csz);
	if (!coff) {
		coff = smem_prt_find(0x1000u, 0xf8000u, ITEM_CRASH_REASON, &csz);
	}
	if (coff && csz > 0) {
		char msg[256];
		uint32_t cp = csz < sizeof(msg) - 1 ? csz : (uint32_t)sizeof(msg) - 1;
		smem_read(coff, msg, cp);
		msg[cp] = 0;
		hakios_tl("wcn3990: %s: MPSS CRASH_REASON(421) (%u bytes): \"%s\"\n", tag, csz, msg);
	}
}

static void
step_1_survey(void)
{
	if (smem_ensure()) {
		struct smem_toc_hdr toc;
		smem_read(SMEM_SIZE - 0x1000u, &toc, sizeof(toc));
		hakios_tl("wcn3990: 1: SMEM @ %#lx magic=%.4s ver=%u count=%u\n",
		    SMEM_PHYS, toc.magic, toc.version, toc.count);
		if (memcmp(toc.magic, "$TOC", 4) == 0 && toc.count <= 64u) {
			for (uint32_t i = 0; i < toc.count; i++) {
				struct smem_toc_entry e;
				smem_read(SMEM_SIZE - 0x1000u + (uint32_t)sizeof(toc) + i * (uint32_t)sizeof(e), &e, sizeof(e));
				if (e.offset == 0 || e.size == 0 || e.offset + e.size > SMEM_SIZE) continue;
				if ((e.host0 == SMEM_HOST_APPS && e.host1 == SMEM_HOST_MPSS) ||
				    (e.host0 == SMEM_HOST_MPSS && e.host1 == SMEM_HOST_APPS) ||
				    (e.host0 == SMEM_HOST_GLOBAL && e.host1 == SMEM_HOST_GLOBAL)) {
					struct smem_prt_hdr p;
					smem_read(e.offset, &p, sizeof(p));
					hakios_tl("wcn3990: 1:   SMEM prt[%u] %u<->%u off=%#x sz=%#x magic=%.4s unc=%#x cac=%#x\n",
					    i, e.host0, e.host1, e.offset, e.size, p.magic, p.free_uncached, p.free_cached);
				}
			}
		}
	}

	vm_offset_t smmu = ml_io_map(APPS_SMMU_PHYS, APPS_SMMU_SIZE);
	if (smmu) {
		uint32_t idr0 = rd(smmu + 0x20), idr1 = rd(smmu + 0x24), idr2 = rd(smmu + 0x28), cr0 = rd(smmu + 0x00);
		hakios_tl("wcn3990: 1: Apps SMMU @ %#lx idr0=%#x idr1=%#x idr2=%#x cr0=%#x smrs=%u cbs=%u\n",
		    APPS_SMMU_PHYS, idr0, idr1, idr2, cr0, idr0 & 0xffu, idr1 & 0xffu);
	}

	static const char *const fws[] = { "mba.mbn", "modem.mdt", "wlanmdsp.mbn", "bdwlan.bin" };
	for (unsigned i = 0; i < sizeof(fws) / sizeof(fws[0]); i++) {
		uint64_t sz = 0;
		int disk = -1;
		const uint8_t *p = hakios_image_file("fw", fws[i], &sz, &disk);
		if (!p && strcmp(fws[i], "modem.mdt") == 0) {
			p = hakios_image_file("fw-mpss", fws[i], &sz, &disk);
		}
		hakios_tl("wcn3990: 1: fw/%s: %s (%llu bytes, md%d)\n", fws[i], p ? "present" : "missing", sz, disk);
	}
	mpss_dump_smem_diag("1");
}

/* ---- Shared SDM660 GLINK-RPM / SMD-RPM transport ---- */
#define RPM_MSG_RAM_PHYS        0x00778000UL
#define RPM_MSG_RAM_SIZE        0x7000u
#define RPM_TOC_SIZE            256u
#define RPM_TOC_MAGIC           0x67727430u
#define RPM_TX_FIFO_ID          0x61703272u
#define RPM_RX_FIFO_ID          0x72326170u

#define GLINK_VERSION           0u
#define GLINK_VERSION_ACK       1u
#define GLINK_OPEN              2u
#define GLINK_CLOSE             3u
#define GLINK_OPEN_ACK          4u
#define GLINK_INTENT            5u
#define GLINK_DONE              6u
#define GLINK_INTENT_REQ        7u
#define GLINK_INTENT_REQ_ACK    8u
#define GLINK_TX_DATA           9u
#define GLINK_TX_DATA_MORE      12u
#define GLINK_READ_NOTIFY       13u
#define GLINK_DONE_REUSE        14u
#define GLINK_FEAT_INTENT_REUSE (1u << 0)
#define GLINK_FEAT_INTENTLESS   (1u << 1)

#define SMD_RPM_REQ             0x00716572u /* "req\0" */
#define SMD_RPM_ACTIVE          0u
#define SMD_RPM_LDOA            0x616f646cu /* "ldoa" */
#define SMD_RPM_RWCX            0x78637772u /* "rwcx" */
#define SMD_RPM_RWMX            0x786d7772u /* "rwmx" */
#define SMD_RPM_CLKA            0x616b6c63u /* "clka" */
#define SMD_RPM_MISC_CLK        0x306b6c63u /* "clk0" */
#define RPM_KEY_SWEN            0x6e657773u /* "swen" */
#define RPM_KEY_UV              0x00007675u /* "uv\0\0" */
#define RPM_KEY_VLVL            0x6c766c76u /* "vlvl" */
#define RPM_KEY_PCCB            0x62636370u /* "pccb" (pin-ctrl clk buf) */
#define RPM_KEY_ENABLE          0x62616e45u /* "Enab" */
#define RPM_KEY_STATE           0x54415453u /* "STAT" */
#define RPM_LEVEL_TURBO         384u        /* 0x180 */

struct rpm_pipe {
	vm_offset_t tail, head, fifo;
	uint32_t    len;
};

struct rpm_ctx {
	vm_offset_t msg_ram;
	struct rpm_pipe tx, rx;
	uint32_t msg_id;
	bool     ready, ver_ok, local_open, remote_open, ack_seen;
	uint32_t ack_w[8];
	uint32_t ack_len;
};

static struct rpm_ctx g_rpm;

static uint32_t
rpm_rx_avail(struct rpm_ctx *c)
{
	uint32_t h = rd(c->rx.head), t = rd(c->rx.tail);
	if (h >= c->rx.len || t >= c->rx.len) return 0;
	return (h >= t) ? (h - t) : (c->rx.len - t + h);
}

static void
rpm_rx_peek(struct rpm_ctx *c, uint32_t off, void *dst, uint32_t n)
{
	uint32_t pos = (rd(c->rx.tail) + off) % c->rx.len;
	uint32_t *w = (uint32_t *)dst;
	for (uint32_t i = 0; i < (n + 3u) / 4u; i++) {
		w[i] = rd(c->rx.fifo + ((pos + i * 4u) % c->rx.len));
	}
}

static void
rpm_rx_adv(struct rpm_ctx *c, uint32_t n)
{
	uint32_t next = (rd(c->rx.tail) + n) % c->rx.len;
	dsb();
	wr(c->rx.tail, next);
}

static bool
rpm_tx_send(struct rpm_ctx *c, const void *h, uint32_t hl, const void *b, uint32_t bl)
{
	uint32_t buf[64];
	uint32_t pad = (hl + bl + 7u) & ~7u;
	if (pad > sizeof(buf) || pad >= c->tx.len) return false;
	uint32_t head = rd(c->tx.head), tail = rd(c->tx.tail);
	if (head >= c->tx.len || tail >= c->tx.len) return false;
	uint32_t room = (tail <= head) ? (c->tx.len - head + tail) : (tail - head);
	if (room <= pad + 8u) return false;
	bzero(buf, pad);
	if (hl) memcpy((uint8_t *)buf, h, hl);
	if (bl) memcpy((uint8_t *)buf + hl, b, bl);
	for (uint32_t i = 0; i < pad / 4u; i++) {
		wr(c->tx.fifo + ((head + i * 4u) % c->tx.len), buf[i]);
	}
	dsb();
	wr(c->tx.head, (head + pad) % c->tx.len);
	dsb();
	wr(g_apcs_ipc + APCS_IPC_REG, APCS_IPC_RPM_BIT);
	return true;
}

static void
rpm_glink_say(struct rpm_ctx *c, uint16_t cmd, uint16_t p1, uint32_t p2, const void *b, uint32_t bl)
{
	struct { uint16_t cmd, p1; uint32_t p2; } m = { cmd, p1, p2 };
	rpm_tx_send(c, &m, sizeof(m), b, bl);
}

static void
rpm_glink_pump(struct rpm_ctx *c)
{
	for (int it = 0; it < 64; it++) {
		uint32_t av = rpm_rx_avail(c);
		if (av < 8u) return;
		uint32_t hdr[2];
		rpm_rx_peek(c, 0, hdr, 8u);
		uint16_t cmd = (uint16_t)(hdr[0] & 0xffffu);
		uint16_t p1  = (uint16_t)(hdr[0] >> 16);
		uint32_t p2  = hdr[1];
		uint32_t need = 8u, csz = 0;
		if (cmd == GLINK_OPEN) {
			need = 8u + (p2 & 0xffffu);
		} else if (cmd == GLINK_TX_DATA) {
			if (av < 16u) return;
			uint32_t dh[2];
			rpm_rx_peek(c, 8u, dh, 8u);
			csz = dh[0];
			need = 16u + csz;
		}
		uint32_t pad = (need + 7u) & ~7u;
		if (pad > c->rx.len - 8u || pad > 256u || av < pad) return;

		if (cmd == GLINK_VERSION) {
			rpm_rx_adv(c, pad);
			rpm_glink_say(c, GLINK_VERSION_ACK, 1, p2 & GLINK_FEAT_INTENTLESS, NULL, 0);
		} else if (cmd == GLINK_VERSION_ACK) {
			rpm_rx_adv(c, pad);
			if (p1 == 1) c->ver_ok = true;
		} else if (cmd == GLINK_OPEN) {
			uint32_t nb[16];
			bzero(nb, sizeof(nb));
			uint32_t nl = p2 < sizeof(nb) - 4u ? p2 : (uint32_t)(sizeof(nb) - 4u);
			if (nl) rpm_rx_peek(c, 8u, nb, nl);
			rpm_rx_adv(c, pad);
			if (strcmp((const char *)nb, "rpm_requests") == 0) {
				c->remote_open = true;
				rpm_glink_say(c, GLINK_OPEN_ACK, p1, 0, NULL, 0);
			}
		} else if (cmd == GLINK_OPEN_ACK) {
			rpm_rx_adv(c, pad);
			if (p1 == 1u) c->local_open = true;
		} else if (cmd == GLINK_TX_DATA) {
			uint32_t cp = csz < sizeof(c->ack_w) ? csz : (uint32_t)sizeof(c->ack_w);
			bzero(c->ack_w, sizeof(c->ack_w));
			if (cp) rpm_rx_peek(c, 16u, c->ack_w, cp);
			rpm_rx_adv(c, pad);
			c->ack_len = csz;
			c->ack_seen = true;
		} else {
			rpm_rx_adv(c, pad);
		}
	}
}

static bool
rpm_open(void)
{
	struct rpm_ctx *c = &g_rpm;
	if (c->ready) return true;
	smem_ensure();
	bzero(c, sizeof(*c));
	c->msg_ram = ml_io_map(RPM_MSG_RAM_PHYS, RPM_MSG_RAM_SIZE);
	if (!c->msg_ram || !g_apcs_ipc) {
		hakios_tl("wcn3990: RPM map failed\n");
		return false;
	}
	uint32_t toc_off = RPM_MSG_RAM_SIZE - RPM_TOC_SIZE;
	if (rd(c->msg_ram + toc_off) != RPM_TOC_MAGIC) {
		hakios_tl("wcn3990: bad RPM TOC magic %#x\n", rd(c->msg_ram + toc_off));
		return false;
	}
	uint32_t cnt = rd(c->msg_ram + toc_off + 4u);
	for (uint32_t i = 0; i < cnt && i < 20u; i++) {
		uint32_t b = toc_off + 8u + i * 12u;
		uint32_t id = rd(c->msg_ram + b), off = rd(c->msg_ram + b + 4u), sz = rd(c->msg_ram + b + 8u);
		if (off + 8u + sz <= RPM_MSG_RAM_SIZE && sz >= 64u) {
			if (id == RPM_TX_FIFO_ID) {
				c->tx.tail = c->msg_ram + off; c->tx.head = c->msg_ram + off + 4u;
				c->tx.fifo = c->msg_ram + off + 8u; c->tx.len = sz;
			} else if (id == RPM_RX_FIFO_ID) {
				c->rx.tail = c->msg_ram + off; c->rx.head = c->msg_ram + off + 4u;
				c->rx.fifo = c->msg_ram + off + 8u; c->rx.len = sz;
			}
		}
	}
	if (!c->tx.len || !c->rx.len) return false;
	uint32_t tx_t = rd(c->tx.tail), tx_h = rd(c->tx.head), rx_h = rd(c->rx.head);
	if (tx_h >= c->tx.len) wr(c->tx.head, tx_t < c->tx.len ? tx_t : 0u);
	if (rd(c->rx.tail) != rx_h && rx_h < c->rx.len) wr(c->rx.tail, rx_h);

	if (tx_t == 0u && rd(c->tx.head) == 0u && rx_h == 0u) {
		rpm_glink_say(c, GLINK_VERSION, 1, GLINK_FEAT_INTENTLESS, NULL, 0);
		bool open_sent = false;
		for (int i = 0; i < 3000; i++) {
			rpm_glink_pump(c);
			if (c->ver_ok && !open_sent) {
				static const char ch[] = "rpm_requests";
				rpm_glink_say(c, GLINK_OPEN, 1u, (uint32_t)sizeof(ch), ch, (uint32_t)sizeof(ch));
				open_sent = true;
			}
			if (c->local_open && c->remote_open) break;
			sleep_us(100);
		}
		if (!c->local_open) return false;
	} else {
		c->local_open = true;
		c->msg_id = (tx_t & 0xffffu) + 500u;
	}
	c->ready = true;
	return true;
}

static bool
rpm_send_kv1(const char *tag, uint32_t type, uint32_t id, uint32_t key, uint32_t val)
{
	struct rpm_ctx *c = &g_rpm;
	if (!c->ready) return false;
	struct { uint16_t cmd, lcid; uint32_t liid, chunk_size, left_size; } gh = { GLINK_TX_DATA, 1u, 0u, 40u, 0u };
	struct {
		uint32_t service_type, length, msg_id, flags, type, id, data_len;
		uint32_t k1, n1, v1;
	} req = { SMD_RPM_REQ, 32u, ++c->msg_id, SMD_RPM_ACTIVE, type, id, 12u, key, 4u, val };
	c->ack_seen = false;
	if (!rpm_tx_send(c, &gh, sizeof(gh), &req, sizeof(req))) return false;
	for (int i = 0; i < 2000 && !c->ack_seen; i++) {
		rpm_glink_pump(c);
		if (!c->ack_seen) sleep_us(100);
	}
	hakios_tl("wcn3990: rpm %s: %s (len=%u)\n", tag, c->ack_seen ? "ACK" : "TIMEOUT", c->ack_len);
	return c->ack_seen;
}

static bool
rpm_ldoa_enable(const char *name, uint32_t ldo_id, uint32_t uv)
{
	struct rpm_ctx *c = &g_rpm;
	if (!c->ready) return false;
	struct { uint16_t cmd, lcid; uint32_t liid, chunk_size, left_size; } gh = { GLINK_TX_DATA, 1u, 0u, 52u, 0u };
	struct {
		uint32_t service_type, length, msg_id, flags, type, id, data_len;
		uint32_t k1, n1, v1, k2, n2, v2;
	} req = { SMD_RPM_REQ, 44u, ++c->msg_id, SMD_RPM_ACTIVE, SMD_RPM_LDOA, ldo_id, 24u,
	          RPM_KEY_UV, 4u, uv, RPM_KEY_SWEN, 4u, 1u };
	c->ack_seen = false;
	if (!rpm_tx_send(c, &gh, sizeof(gh), &req, sizeof(req))) return false;
	for (int i = 0; i < 2000 && !c->ack_seen; i++) {
		rpm_glink_pump(c);
		if (!c->ack_seen) sleep_us(100);
	}
	hakios_tl("wcn3990: 2: %s (ldoa %u @ %u uV): %s (len=%u)\n",
	    name, ldo_id, uv, c->ack_seen ? "ACK" : "TIMEOUT", c->ack_len);
	return c->ack_seen;
}

static bool
step_2_rails(void)
{
	if (!rpm_open()) return false;
	rpm_ldoa_enable("vdd-0.8-cx-mx (L5)",  5u,   848000u);
	rpm_ldoa_enable("vdd-1.3-rfa (L6)",    6u,  1304000u);
	rpm_ldoa_enable("vdd-1.8-xo (L9)",     9u,  1800000u);
	rpm_ldoa_enable("vdd-3.3-ch0 (L19)",  19u,  3312000u);
	rpm_send_kv1("rf_clk2_pin=1", SMD_RPM_CLKA, 5u, RPM_KEY_PCCB, 1u);
	return true;
}

/* ---- Step 3 & 4: SDM660 MPSS QDSP6 MBA + Modem Boot ---- */
#define GCC_PHYS                0x00100000UL
#define GCC_SIZE                0x00090000u
#define GCC_BOOT_ROM_EN         0x52004u
#define GCC_BOOT_ROM_HALT       0x38004u
#define GCC_GPLL0_MSS_EN        0x5200cu
#define GCC_BIMC_MSS_Q6_AXI     0x4401cu
#define GCC_MSS_CFG_AHB         0x8a000u
#define GCC_MSS_MNOC_BIMC_AXI   0x8a004u
#define GCC_MSS_SNOC_AXI        0x8a03cu
#define GCC_MSS_RESTART_REG     0x79000u

#define TCSR_HALT_PHYS          0x01f60000UL
#define TCSR_HALT_SIZE          0x00006000u
#define TCSR_HALT_Q6            0x3000u
#define TCSR_HALT_NC            0x4000u
#define TCSR_HALT_MODEM         0x5000u
#define AXI_HALTREQ             0x0u
#define AXI_HALTACK             0x4u
#define AXI_IDLE                0x8u

#define QDSP6_PHYS              0x04080000UL
#define QDSP6_SIZE              0x00001000u
#define QDSP6SS_RESET_REG       0x014u
#define QDSP6SS_GFMUX_CTL_REG   0x020u
#define QDSP6SS_PWR_CTL_REG     0x030u
#define QDSP6V6SS_MEM_PWR_CTL   0x034u
#define QDSP6SS_XO_CBCR         0x038u
#define QDSP6V62SS_BHS_STATUS   0x0c4u

#define MPSS_RMB_PHYS           0x04180000UL
#define MPSS_RMB_SIZE           0x00001000u
#define RMB_MBA_IMAGE_REG       0x00u
#define RMB_PBL_STATUS_REG      0x04u
#define RMB_MBA_COMMAND_REG     0x08u
#define RMB_MBA_STATUS_REG      0x0cu
#define RMB_PMI_META_DATA_REG   0x10u
#define RMB_PMI_CODE_START_REG  0x14u
#define RMB_PMI_CODE_LENGTH_REG 0x18u
#define RMB_PBL_SUCCESS         0x1u
#define RMB_CMD_META_DATA_READY 0x1u
#define RMB_CMD_LOAD_READY      0x2u
#define RMB_MBA_META_AUTH_OK    0x3u
#define RMB_MBA_AUTH_COMPLETE   0x4u

#define MBA_PHYS                0x94800000UL
#define MBA_SIZE                0x00200000u
#define MPSS_PHYS               0x8ac00000UL
#define MPSS_SIZE               0x07e00000u
#define MDATA_PHYS              0xb0000000UL    /* inside DTB mpss-metadata 0xa0000000..0xc0000000 */
#define MDATA_SIZE              0x00004000u
#define RMTFS_PHYS              0x85e00000UL    /* DTB qcom,rmtfs-mem (2 MB, vmid 15) */
#define RMTFS_SIZE              0x00200000u
#define WLAN_MSA_PHYS           0x85700000UL    /* DTB wlan-msa-mem@85700000 (1 MB) */
#define WLAN_MSA_SIZE           0x00100000u
#define WCN3990_SNOC_PHYS       0x18800000UL    /* DTB wifi@18800000 (8 MB) */
#define WCN3990_CE_BASE_OFF     0x00240000u
#define WCN3990_CE_WRAP_OFF     0x0024C000u

static vm_offset_t g_gcc, g_tcsr, g_qdsp6, g_rmb;
static uint32_t g_mba_owner = OWNER_HLOS, g_mpss_owner = OWNER_HLOS, g_mdata_owner = OWNER_HLOS;
static uint32_t g_rmtfs_owner = OWNER_HLOS;
static struct { uint64_t addr; uint32_t size; uint32_t owner; } g_msa_regs[4];
static uint32_t g_msa_reg_cnt;
static bool g_mpss_started;

static bool
gcc_branch_enable(const char *name, uint32_t en_reg, uint32_t mask, uint32_t halt_reg)
{
	wr(g_gcc + en_reg, rd(g_gcc + en_reg) | mask);
	dsb();
	if (halt_reg == 0) {
		sleep_us(20);
		return true;
	}
	for (int i = 0; i < 500; i++) {
		if ((rd(g_gcc + halt_reg) & (1u << 31)) == 0) return true;
		sleep_us(1);
	}
	hakios_tl("wcn3990: clk %s halt timeout (%#x)\n", name, rd(g_gcc + halt_reg));
	return false;
}

static void
mpss_shutdown(void)
{
	if (!g_mpss_started) return;
	/* Only send polite SMP2P stop on quiesce so we never stall AXI bus during loader return */
	if (g_smp2p_ours_off && g_apcs_ipc) {
		smem_wr32(g_smp2p_ours_off + 36u, 1u);
		dsb();
		wr(g_apcs_ipc + APCS_IPC_REG, APCS_IPC_MPSS_SMP2P_BIT);
		for (int ms = 0; ms < 250; ms += 10) {
			uint32_t tsz = 0, toff = smem_mpss_find(ITEM_SMP2P_THEIRS, &tsz);
			if (toff && tsz >= sizeof(struct smp2p_item)) {
				struct smp2p_item t;
				smem_read(toff, &t, sizeof(t));
				for (uint32_t e = 0; e < t.valid_entries && e < 16u; e++) {
					if (strncmp(t.entry[e].name, "slave-kernel", 16) == 0 &&
					    (t.entry[e].value & DSP_STOP_ACK)) {
						hakios_tl("wcn3990: MPSS stop-ack in %dms\n", ms);
						smem_wr32(g_smp2p_ours_off + 36u, 0u);
						dsb();
						g_mpss_started = false;
						return;
					}
				}
			}
			sleep_ms(10);
		}
		smem_wr32(g_smp2p_ours_off + 36u, 0u);
		dsb();
	}
	g_mpss_started = false;
}

static bool
step_3_mba_boot(bool keep_running)
{
	uint64_t mba_sz = 0;
	const uint8_t *mba_fw = hakios_image_file("fw", "mba.mbn", &mba_sz, NULL);
	if (!mba_fw || mba_sz < 0x1000 || mba_sz > 0x100000) {
		hakios_tl("wcn3990: 3: fw/mba.mbn missing or bad size (%llu)\n", mba_sz);
		return false;
	}

	if (!rpm_open()) return false;
	rpm_send_kv1("cx=turbo", SMD_RPM_RWCX, 0u, RPM_KEY_VLVL, RPM_LEVEL_TURBO);
	rpm_send_kv1("mx=turbo", SMD_RPM_RWMX, 0u, RPM_KEY_VLVL, RPM_LEVEL_TURBO);
	rpm_send_kv1("xo=1",     SMD_RPM_MISC_CLK, 0u, RPM_KEY_ENABLE, 1u);
	rpm_send_kv1("qdss=1",   SMD_RPM_MISC_CLK, 1u, RPM_KEY_STATE,  1u);

	if (!g_gcc)   g_gcc   = ml_io_map(GCC_PHYS, GCC_SIZE);
	if (!g_tcsr)  g_tcsr  = ml_io_map(TCSR_HALT_PHYS, TCSR_HALT_SIZE);
	if (!g_qdsp6) g_qdsp6 = ml_io_map(QDSP6_PHYS, QDSP6_SIZE);
	if (!g_rmb)   g_rmb   = ml_io_map(MPSS_RMB_PHYS, MPSS_RMB_SIZE);
	if (!g_gcc || !g_tcsr || !g_qdsp6 || !g_rmb) return false;

	gcc_branch_enable("mem",       GCC_BOOT_ROM_EN,       (1u << 10), GCC_BOOT_ROM_HALT);
	gcc_branch_enable("iface",     GCC_MSS_CFG_AHB,       1u,         GCC_MSS_CFG_AHB);
	gcc_branch_enable("bus",       GCC_BIMC_MSS_Q6_AXI,   1u,         GCC_BIMC_MSS_Q6_AXI);
	gcc_branch_enable("gpll0_mss", GCC_GPLL0_MSS_EN,      (1u << 2),  0u);
	gcc_branch_enable("mnoc_axi",  GCC_MSS_MNOC_BIMC_AXI, 1u,         GCC_MSS_MNOC_BIMC_AXI);
	gcc_branch_enable("snoc_axi",  GCC_MSS_SNOC_AXI,      1u,         GCC_MSS_SNOC_AXI);

	wr(g_gcc + GCC_MSS_RESTART_REG, 1u); dsb(); sleep_us(50);
	wr(g_gcc + GCC_MSS_RESTART_REG, 0u); dsb(); sleep_us(50);

	/* Prepare our SMP2P item (428) + GLINK descriptor (478) & TX FIFO (479) before MPSS starts */
	smp2p_setup_ours();
	{
		uint32_t d = smem_mpss_alloc(ITEM_GLINK_DESC, 32u);
		uint32_t f = smem_mpss_alloc(ITEM_GLINK_OUR_Q, 16384u);
		if (d) {
			for (uint32_t z = 0; z < 32u; z += 4u) smem_wr32(d + z, 0u);
			dsb();
		}
		hakios_tl("wcn3990: 4: pre-alloc GLINK desc(478)=SMEM+%#x tx_fifo(479)=SMEM+%#x\n", d, f);
	}

	/* Copy mba.mbn into 0x94800000 while HLOS owns it */
	vm_offset_t mba_va = ml_io_map_unmappable(MBA_PHYS, MBA_SIZE, VM_WIMG_WCOMB);
	if (!mba_va) return false;
	io_copy(mba_va, mba_fw, (size_t)mba_sz);
	dsb();
	ml_io_unmap(mba_va, MBA_SIZE);

	if (!scm_xfer_owner(MPSS_PHYS, MPSS_SIZE, &g_mpss_owner, OWNER_MSS, "mpss")) return false;
	if (!scm_xfer_owner(MBA_PHYS,  MBA_SIZE,  &g_mba_owner,  OWNER_MSS, "mba")) {
		mpss_shutdown();
		return false;
	}

	wr(g_rmb + RMB_MBA_IMAGE_REG, (uint32_t)MBA_PHYS);
	dsb();

	/* Xiaomi Mi A2 qdsp6v62-1-5 reset release */
	uint32_t v;
	wr(g_qdsp6 + QDSP6SS_RESET_REG, rd(g_qdsp6 + QDSP6SS_RESET_REG) | 0x7u); dsb();
	wr(g_qdsp6 + QDSP6SS_XO_CBCR, rd(g_qdsp6 + QDSP6SS_XO_CBCR) | 0x1u); dsb();
	for (int i = 0; i < 200 && (rd(g_qdsp6 + QDSP6SS_XO_CBCR) & (1u << 31)); i++) sleep_us(1);

	wr(g_qdsp6 + QDSP6SS_PWR_CTL_REG, rd(g_qdsp6 + QDSP6SS_PWR_CTL_REG) | (1u << 24)); dsb(); sleep_us(1);
	for (int i = 0; i < 200 && !(rd(g_qdsp6 + QDSP6V62SS_BHS_STATUS) & 1u); i++) sleep_us(1);

	wr(g_qdsp6 + QDSP6SS_PWR_CTL_REG, rd(g_qdsp6 + QDSP6SS_PWR_CTL_REG) | (3u << 24)); dsb();
	v = rd(g_qdsp6 + QDSP6SS_PWR_CTL_REG) & ~(1u << 22);
	wr(g_qdsp6 + QDSP6SS_PWR_CTL_REG, v);
	wr(g_qdsp6 + QDSP6SS_PWR_CTL_REG, v | (3u << 18)); dsb();

	uint32_t mv = rd(g_qdsp6 + QDSP6V6SS_MEM_PWR_CTL);
	for (int i = 29; i >= 0; i--) {
		mv |= (1u << i);
		wr(g_qdsp6 + QDSP6V6SS_MEM_PWR_CTL, mv);
		mv = rd(g_qdsp6 + QDSP6V6SS_MEM_PWR_CTL);
		sleep_us(1);
	}
	v = rd(g_qdsp6 + QDSP6SS_PWR_CTL_REG) & ~(1u << 21);
	wr(g_qdsp6 + QDSP6SS_PWR_CTL_REG, v);
	wr(g_qdsp6 + QDSP6SS_PWR_CTL_REG, v & ~(1u << 20)); dsb();

	wr(g_qdsp6 + QDSP6SS_RESET_REG, rd(g_qdsp6 + QDSP6SS_RESET_REG) & ~0x3u);
	wr(g_qdsp6 + QDSP6SS_GFMUX_CTL_REG, rd(g_qdsp6 + QDSP6SS_GFMUX_CTL_REG) | 0x2u);
	dsb();
	g_mpss_started = true;

	uint32_t pbl = 0, mba = 0;
	bool ok = false;
	for (int ms = 0; ms < 3000; ms += 5) {
		pbl = rd(g_rmb + RMB_PBL_STATUS_REG);
		mba = rd(g_rmb + RMB_MBA_STATUS_REG);
		if (pbl == RMB_PBL_SUCCESS && (mba == 1u || mba == 2u)) {
			ok = true;
			hakios_tl("wcn3990: 3: MBA XPU unlocked in %dms (pbl=%#x mba=%#x)\n", ms, pbl, mba);
			break;
		}
		if ((int32_t)pbl < 0 || (int32_t)mba < 0) break;
		sleep_ms(5);
	}
	if (!ok) {
		hakios_tl("wcn3990: 3: MBA boot FAILED (pbl=%#x mba=%#x)\n", pbl, mba);
		mpss_shutdown();
		return false;
	}
	if (!keep_running) mpss_shutdown();
	return true;
}

/* ---- Step 4: MPSS ELF load + MBA auth + MPSS GLINK "IPCRTR" + QRTR service discovery ---- */
struct elf32_hdr {
	uint8_t  e_ident[16];
	uint16_t e_type, e_machine;
	uint32_t e_version, e_entry, e_phoff, e_shoff, e_flags;
	uint16_t e_ehsize, e_phentsize, e_phnum, e_shentsize, e_shnum, e_shstrndx;
};

struct elf32_phdr {
	uint32_t p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_flags, p_align;
};

static bool
phdr_loadable(const struct elf32_phdr *ph)
{
	return ph->p_type == 1u && ph->p_memsz > 0u && (ph->p_flags & 0x07000000u) != 0x02000000u;
}

/* Minimal MPSS GLINK + QRTR engine for Step 4 service discovery (and Step 5 QMI WLFW!) */
struct mpss_glink {
	uint32_t desc, tx_off, tx_sz, rx_off, rx_sz;
	uint32_t features;
	bool     up, agreed;
	uint32_t rcid;          /* MPSS channel id for "IPCRTR" */
	bool     local_open, remote_open, intents_sent, intent_req_sent;
	uint32_t trace_left;
	struct { uint32_t id, size; bool valid, busy; } their_int[64];
	struct { uint32_t id, size, fill; uint8_t *buf; } our_int[32];
	uint32_t our_int_cnt, next_liid;
};

static struct mpss_glink g_mg;
static uint32_t g_qrtr_peer;
static bool g_qrtr_hello_rx, g_qrtr_hello_tx;
static uint32_t g_wlfw_node, g_wlfw_port, g_wlfw_inst;

static uint32_t
mg_rx_avail(void)
{
	uint32_t h = smem_rd32(g_mg.desc + 12u), t = smem_rd32(g_mg.desc + 8u);
	if (h >= g_mg.rx_sz || t >= g_mg.rx_sz) return 0;
	return (h >= t) ? (h - t) : (g_mg.rx_sz - t + h);
}

static void
mg_rx_peek(void *dst, uint32_t off, uint32_t len)
{
	uint32_t pos = (smem_rd32(g_mg.desc + 8u) + off) % g_mg.rx_sz;
	uint8_t *out = (uint8_t *)dst;
	for (uint32_t i = 0; i < len; i++) {
		out[i] = g_smem[g_mg.rx_off + ((pos + i) % g_mg.rx_sz)];
	}
}

static void
mg_rx_adv(uint32_t len)
{
	uint32_t next = (smem_rd32(g_mg.desc + 8u) + len) % g_mg.rx_sz;
	dsb();
	smem_wr32(g_mg.desc + 8u, next);
	dsb();
	wr(g_apcs_ipc + APCS_IPC_REG, APCS_IPC_MPSS_GLINK_BIT);
}

static bool
mg_tx_raw(const void *h, uint32_t hl, const void *b, uint32_t bl)
{
	uint32_t pad = (hl + bl + 7u) & ~7u;
	if (pad >= g_mg.tx_sz) return false;
	uint32_t head = smem_rd32(g_mg.desc + 4u), tail = smem_rd32(g_mg.desc + 0u);
	if (head >= g_mg.tx_sz || tail >= g_mg.tx_sz) return false;
	uint32_t room = (tail <= head) ? (g_mg.tx_sz - head + tail) : (tail - head);
	if (room <= pad + 8u) return false;
	const uint8_t *hp = (const uint8_t *)h, *bp = (const uint8_t *)b;
	for (uint32_t i = 0; i < pad; i++) {
		uint8_t byte = (i < hl) ? hp[i] : ((i < hl + bl) ? bp[i - hl] : 0u);
		g_smem[g_mg.tx_off + ((head + i) % g_mg.tx_sz)] = byte;
	}
	dsb();
	smem_wr32(g_mg.desc + 4u, (head + pad) % g_mg.tx_sz);
	dsb();
	wr(g_apcs_ipc + APCS_IPC_REG, APCS_IPC_MPSS_GLINK_BIT);
	return true;
}

static void
mg_say(uint16_t cmd, uint16_t p1, uint32_t p2, const void *b, uint32_t bl)
{
	struct { uint16_t cmd, p1; uint32_t p2; } m = { cmd, p1, p2 };
	mg_tx_raw(&m, sizeof(m), b, bl);
}

static void
mg_offer_intent(uint32_t size)
{
	if (size == 0 || size > 0x10000u) return;
	uint32_t slot = g_mg.our_int_cnt;
	if (slot >= 32u) return;
	if (!g_mg.our_int[slot].buf || g_mg.our_int[slot].size != size) {
		g_mg.our_int[slot].buf = kalloc_data(size, Z_WAITOK | Z_ZERO);
	}
	if (!g_mg.our_int[slot].buf) return;
	uint32_t liid = ++g_mg.next_liid;
	g_mg.our_int[slot].id = liid;
	g_mg.our_int[slot].size = size;
	g_mg.our_int[slot].fill = 0;
	g_mg.our_int_cnt++;
	uint32_t w[2] = { size, liid };
	mg_say(GLINK_INTENT, 1u, 1u, w, sizeof(w));
}

static void
mg_reoffer_slot(uint32_t slot)
{
	uint32_t liid = ++g_mg.next_liid;
	g_mg.our_int[slot].id = liid;
	g_mg.our_int[slot].fill = 0;
	uint32_t w[2] = { g_mg.our_int[slot].size, liid };
	mg_say(GLINK_INTENT, 1u, 1u, w, sizeof(w));
}

static bool
mg_send_ipcrtr(const void *data, uint32_t len)
{
	int pick = -1;
	for (int tries = 0; tries < 200; tries++) {
		for (int i = 0; i < 64; i++) {
			if (g_mg.their_int[i].valid && !g_mg.their_int[i].busy && g_mg.their_int[i].size >= len) {
				if (pick < 0 || g_mg.their_int[i].size < g_mg.their_int[pick].size) pick = i;
			}
		}
		if (pick >= 0) break;
		sleep_us(200);
	}
	if (pick < 0) {
		hakios_tl("wcn3990: 4: mg_send_ipcrtr(%u): NO FREE TX INTENT!\n", len);
		return false;
	}
	g_mg.their_int[pick].busy = true;
	struct { uint16_t cmd, lcid; uint32_t riid, csz, lsz; } dh = {
		GLINK_TX_DATA, 1u, g_mg.their_int[pick].id, len, 0u
	};
	return mg_tx_raw(&dh, sizeof(dh), data, len);
}

/* QRTR v1/v2 header parsing + in-kernel RMTFS (14), SERVREG (64), TFTP (4096) servers */
#define QRTR_US                 1u
#define QRTR_CTRL_PORT          0xfffffffeu
#define QRTR_DATA               1u
#define QRTR_HELLO              2u
#define QRTR_NEW_SERVER         4u
#define QRTR_RESUME_TX          7u
#define QRTR_NEW_LOOKUP         10u

#define PORT_RMTFS              0x4001u
#define PORT_SERVREG            0x4002u
#define PORT_TFTP               0x4003u
#define PORT_WLFW               0x4004u
#define PORT_DIAG_CTRL          0x4005u
#define PORT_DIAG_DATA          0x4006u
#define PORT_DIAG_DCI_DATA      0x4007u
#define PORT_TFTP_XFER_BASE     0x4010u
#define TFTP_MAX_XFERS          8u
#define TFTP_MAX_BLK            1536u
#define TFTP_MAX_WIN            1u
#define TFTP_RRQ                1u
#define TFTP_WRQ                2u
#define TFTP_DATA               3u
#define TFTP_ACK                4u
#define TFTP_ERROR              5u
#define TFTP_OACK               6u
#define SVC_RMTFS               14u
#define SVC_SERVREG             64u
#define SVC_TFTP                4096u
#define SVC_DIAG                4097u /* 0x1001: MPSS diag_task blocks infinitely in qpoll(-1) waiting for inst 0/2/4 */

struct qrtr_v1 {
	uint32_t ver, type, src_node, src_port, confirm, size, dst_node, dst_port;
};

struct qrtr_ctrl_pkt {
	uint32_t cmd, w0, w1, w2, w3;
};

static volatile uint8_t *g_rmtfs_win;
static struct {
	const char *path;
	uint8_t    *buf;
	uint32_t    size;
	bool        open;
} g_rmtfs_files[4] = {
	{ "/boot/modem_fs1", NULL, 0x200000u, false },
	{ "/boot/modem_fs2", NULL, 0x200000u, false },
	{ "/boot/modem_fsc", NULL, 0x010000u, false },
	{ "/boot/modem_fsg", NULL, 0x200000u, false },
};
static uint32_t g_rmtfs_reqs, g_servreg_reqs, g_tftp_reqs, g_diag_rx_pkts;

static bool
rmtfs_prepare(void)
{
	if (!g_rmtfs_win) {
		g_rmtfs_win = (volatile uint8_t *)ml_io_map_unmappable(RMTFS_PHYS, RMTFS_SIZE, VM_WIMG_WCOMB);
		if (!g_rmtfs_win) return false;
		io_zero((vm_offset_t)g_rmtfs_win, RMTFS_SIZE);
		dsb();
	}
	for (int i = 0; i < 4; i++) {
		if (!g_rmtfs_files[i].buf) {
			g_rmtfs_files[i].buf = kalloc_data(g_rmtfs_files[i].size, Z_WAITOK | Z_ZERO);
		}
	}
	return scm_xfer_owner(RMTFS_PHYS, RMTFS_SIZE, &g_rmtfs_owner, OWNER_HLOS | OWNER_MSS, "rmtfs-share");
}

static bool
qrtr_send_pkt(uint32_t type, uint32_t sport, uint32_t dnode, uint32_t dport, const void *payload, uint32_t plen)
{
	uint32_t pad = (plen + 3u) & ~3u;
	uint32_t tot = (uint32_t)sizeof(struct qrtr_v1) + pad;
	uint8_t *pkt = kalloc_data(tot, Z_WAITOK | Z_ZERO);
	if (!pkt) return false;
	struct qrtr_v1 *h = (struct qrtr_v1 *)pkt;
	h->ver = 1u;
	h->type = type;
	h->src_node = QRTR_US;
	h->src_port = sport;
	h->size = plen;
	h->dst_node = dnode;
	h->dst_port = dport;
	if (plen) memcpy(pkt + sizeof(*h), payload, plen);
	bool ok = mg_send_ipcrtr(pkt, tot);
	kfree_data(pkt, tot);
	return ok;
}

static void
qrtr_announce_srv(uint32_t dnode, uint32_t svc, uint32_t inst, uint32_t port)
{
	struct qrtr_ctrl_pkt c = { QRTR_NEW_SERVER, svc, inst, QRTR_US, port };
	qrtr_send_pkt(QRTR_NEW_SERVER, QRTR_CTRL_PORT, dnode, QRTR_CTRL_PORT, &c, sizeof(c));
}

static bool
qrtr_send_hello(void)
{
	struct qrtr_ctrl_pkt c = { QRTR_HELLO, 0, 0, 0, 0 };
	if (!qrtr_send_pkt(QRTR_HELLO, QRTR_CTRL_PORT, g_qrtr_peer, QRTR_CTRL_PORT, &c, sizeof(c))) {
		return false;
	}
	qrtr_announce_srv(g_qrtr_peer, SVC_RMTFS,   1u,   PORT_RMTFS);
	qrtr_announce_srv(g_qrtr_peer, SVC_SERVREG, 257u, PORT_SERVREG);
	qrtr_announce_srv(g_qrtr_peer, SVC_TFTP,    1u,   PORT_TFTP);
	qrtr_announce_srv(g_qrtr_peer, SVC_DIAG,    0u,   PORT_DIAG_CTRL);
	qrtr_announce_srv(g_qrtr_peer, SVC_DIAG,    2u,   PORT_DIAG_DATA);
	qrtr_announce_srv(g_qrtr_peer, SVC_DIAG,    4u,   PORT_DIAG_DCI_DATA);
	return true;
}

static const uint8_t *
qmi_find_tlv(const uint8_t *m, uint32_t len, uint8_t type, uint16_t *sz_out)
{
	for (uint32_t at = 7u; at + 3u <= len;) {
		uint16_t n = (uint16_t)(m[at + 1u] | (m[at + 2u] << 8));
		if (at + 3u + n > len) return NULL;
		if (m[at] == type) {
			if (sz_out) *sz_out = n;
			return m + at + 3u;
		}
		at += 3u + n;
	}
	return NULL;
}

static uint32_t
rd_le32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void
handle_rmtfs(uint32_t snode, uint32_t sport, const uint8_t *m, uint32_t len)
{
	if (len < 7u || m[0] != 0u) return; /* QMI_REQUEST = 0 */
	uint16_t msg = (uint16_t)(m[3] | (m[4] << 8));
	uint8_t ans[64];
	bzero(ans, sizeof(ans));
	ans[0] = 2u; /* QMI_RESPONSE */
	ans[1] = m[1]; ans[2] = m[2]; ans[3] = m[3]; ans[4] = m[4];
	uint16_t res = 0, err = 0;
	uint32_t extra = 0;
	uint8_t *tlv = ans + 14;
	uint16_t sz = 0;
	g_rmtfs_reqs++;

	if (msg == 1u) { /* OPEN */
		const uint8_t *v = qmi_find_tlv(m, len, 1u, &sz);
		int f = -1;
		for (int i = 0; i < 4 && v; i++) {
			if (strlen(g_rmtfs_files[i].path) == sz && memcmp(g_rmtfs_files[i].path, v, sz) == 0) {
				f = i; break;
			}
		}
		if (f >= 0 && g_rmtfs_files[f].buf) {
			g_rmtfs_files[f].open = true;
			hakios_tl("wcn3990: 4: rmtfs OPEN \"%s\" -> caller=%d\n", g_rmtfs_files[f].path, f + 1);
			tlv[0] = 0x10; tlv[1] = 4; tlv[2] = 0; tlv[3] = (uint8_t)(f + 1);
			extra = 7u;
		} else {
			hakios_tl("wcn3990: 4: rmtfs OPEN unknown \"%.*s\"\n", v ? (int)(sz < 40 ? sz : 40) : 0, v ? (const char *)v : "");
			res = 1; err = 1;
		}
	} else if (msg == 2u) { /* CLOSE */
		const uint8_t *v = qmi_find_tlv(m, len, 1u, &sz);
		if (v && sz == 4u && rd_le32(v) >= 1u && rd_le32(v) <= 4u) {
			g_rmtfs_files[rd_le32(v) - 1u].open = false;
		}
	} else if (msg == 4u) { /* ALLOC_BUFF */
		const uint8_t *v = qmi_find_tlv(m, len, 2u, &sz);
		uint32_t want = (v && sz == 4u) ? rd_le32(v) : 0u;
		hakios_tl("wcn3990: 4: rmtfs ALLOC_BUFF(%u) -> %#lx\n", want, RMTFS_PHYS);
		if (want <= RMTFS_SIZE && g_rmtfs_win) {
			tlv[0] = 0x10; tlv[1] = 8; tlv[2] = 0;
			uint64_t pa = RMTFS_PHYS;
			for (int b = 0; b < 8; b++) tlv[3 + b] = (uint8_t)(pa >> (8 * b));
			extra = 11u;
		} else {
			res = 1; err = 1;
		}
	} else if (msg == 3u) { /* RW_IOVEC */
		const uint8_t *cid = qmi_find_tlv(m, len, 1u, &sz);
		uint16_t dsz = 0, esz = 0;
		const uint8_t *dir = qmi_find_tlv(m, len, 2u, &dsz);
		const uint8_t *ent = qmi_find_tlv(m, len, 3u, &esz);
		uint32_t f = (cid && sz == 4u && rd_le32(cid) >= 1u && rd_le32(cid) <= 4u) ? (rd_le32(cid) - 1u) : 4u;
		if (f < 4u && g_rmtfs_files[f].buf && dir && dsz == 1u && ent && esz >= 1u && esz == 1u + 12u * ent[0]) {
			bool wr_op = (dir[0] != 0u);
			for (unsigned e = 0; e < ent[0]; e++) {
				uint64_t sec = rd_le32(ent + 1u + 12u * e);
				uint64_t phy = rd_le32(ent + 5u + 12u * e);
				uint64_t cnt = rd_le32(ent + 9u + 12u * e);
				uint64_t bytes = cnt * 512ULL;
				if (phy < RMTFS_PHYS || phy - RMTFS_PHYS + bytes > RMTFS_SIZE || sec * 512ULL + bytes > g_rmtfs_files[f].size) {
					res = 1; err = 2; break;
				}
				if (wr_op) {
					for (uint64_t k = 0; k < bytes; k++) {
						g_rmtfs_files[f].buf[sec * 512ULL + k] = g_rmtfs_win[phy - RMTFS_PHYS + k];
					}
				} else {
					for (uint64_t k = 0; k < bytes; k++) {
						g_rmtfs_win[phy - RMTFS_PHYS + k] = g_rmtfs_files[f].buf[sec * 512ULL + k];
					}
				}
			}
			dsb();
			hakios_tl("wcn3990: 4: rmtfs %s %s (%u iovs): %s\n",
			    wr_op ? "WRITE" : "READ", g_rmtfs_files[f].path, ent[0], res ? "ERR" : "OK");
		} else {
			hakios_tl("wcn3990: 4: rmtfs RW_IOVEC bad args f=%u\n", f);
			res = 1; err = 2;
		}
	} else if (msg == 5u) { /* GET_DEV_ERROR */
		tlv[0] = 0x10; tlv[1] = 1; tlv[2] = 0; tlv[3] = 0;
		extra = 4u;
	} else {
		res = 1; err = 2;
	}
	ans[5] = (uint8_t)(7u + extra); ans[6] = (uint8_t)((7u + extra) >> 8);
	ans[7] = 2u; ans[8] = 4u; ans[9] = 0u;
	ans[10] = (uint8_t)res; ans[11] = (uint8_t)(res >> 8);
	ans[12] = (uint8_t)err; ans[13] = (uint8_t)(err >> 8);
	qrtr_send_pkt(QRTR_DATA, PORT_RMTFS, snode, sport, ans, 14u + extra);
}

static void
handle_servreg(uint32_t snode, uint32_t sport, const uint8_t *m, uint32_t len)
{
	if (len < 7u || m[0] != 0u) return;
	uint16_t msg = (uint16_t)(m[3] | (m[4] << 8));
	uint8_t ans[64];
	bzero(ans, sizeof(ans));
	ans[0] = 2u; ans[1] = m[1]; ans[2] = m[2]; ans[3] = m[3]; ans[4] = m[4];
	ans[7] = 2u; ans[8] = 4u;
	uint32_t at = 14u;
	uint16_t sz = 0;
	g_servreg_reqs++;
	if (msg == 0x21u) { /* GET_DOMAIN_LIST */
		const uint8_t *v = qmi_find_tlv(m, len, 1u, &sz);
		hakios_tl("wcn3990: 4: servreg GET_DOMAIN_LIST \"%.*s\"\n", v ? (int)(sz < 48 ? sz : 48) : 0, v ? (const char *)v : "");
		ans[at++] = 0x10; ans[at++] = 2; ans[at++] = 0; ans[at++] = 0; ans[at++] = 0;
		ans[at++] = 0x11; ans[at++] = 2; ans[at++] = 0; ans[at++] = 1; ans[at++] = 0;
	} else {
		hakios_tl("wcn3990: 4: servreg msg=%#x\n", msg);
	}
	ans[5] = (uint8_t)(at - 7u); ans[6] = (uint8_t)((at - 7u) >> 8);
	qrtr_send_pkt(QRTR_DATA, PORT_SERVREG, snode, sport, ans, at);
}

struct tftp_xfer {
	bool           active, writing;
	uint32_t       lport, node, peer;
	const uint8_t *rdata;
	uint64_t       rsize_file;
	uint32_t       blksize, wsize, rsize, seek, expected;
	uint8_t       *wbuf;
	uint32_t       wlen;
	char           name[96];
};
static struct tftp_xfer g_txfer[TFTP_MAX_XFERS];
static struct {
	char     name[96];
	uint8_t *data;
	uint32_t size;
} g_tfiles[8];

static void
tftp_send_err(uint32_t lport, uint32_t node, uint32_t peer, uint16_t code, const char *msg)
{
	uint8_t pkt[64];
	size_t n = strlen(msg) + 1u;
	if (n > sizeof(pkt) - 4u) n = sizeof(pkt) - 4u;
	pkt[0] = 0; pkt[1] = TFTP_ERROR;
	pkt[2] = (uint8_t)(code >> 8); pkt[3] = (uint8_t)code;
	memcpy(pkt + 4, msg, n);
	pkt[4 + n - 1] = 0;
	qrtr_send_pkt(QRTR_DATA, lport, node, peer, pkt, (uint32_t)(4u + n));
}

static void
tftp_xfer_close(struct tftp_xfer *t)
{
	if (t->wbuf) {
		kfree_data(t->wbuf, 65536u);
		t->wbuf = NULL;
	}
	t->active = false;
}

static void
tftp_send_window(struct tftp_xfer *t, uint32_t from_blk)
{
	uint8_t *pkt = kalloc_data(t->blksize + 4u, Z_WAITOK);
	if (!pkt) return;
	for (uint32_t w = 0; w < t->wsize; w++) {
		uint32_t blk = from_blk + 1u + w;
		uint64_t off = (uint64_t)t->seek + (uint64_t)(blk - 1u) * t->blksize;
		uint32_t n = (off >= t->rsize_file) ? 0u :
		    (uint32_t)((t->rsize_file - off < t->blksize) ? (t->rsize_file - off) : t->blksize);
		if (t->rsize != 0 && (uint64_t)(blk - 1u) * t->blksize >= t->rsize) break;
		if (t->rsize != 0 && (uint64_t)blk * t->blksize > t->rsize) {
			uint32_t left = (uint32_t)(t->rsize - (uint64_t)(blk - 1u) * t->blksize);
			if (left < n) n = left;
		}
		pkt[0] = 0; pkt[1] = TFTP_DATA;
		pkt[2] = (uint8_t)(blk >> 8); pkt[3] = (uint8_t)blk;
		if (n) memcpy(pkt + 4, t->rdata + off, n);
		if (!qrtr_send_pkt(QRTR_DATA, t->lport, t->node, t->peer, pkt, 4u + n)) break;
		if (n < t->blksize) break;
	}
	kfree_data(pkt, t->blksize + 4u);
}

static void
handle_tftp_xfer(uint32_t slot, uint32_t snode, uint32_t sport, const uint8_t *m, uint32_t len)
{
	struct tftp_xfer *t = &g_txfer[slot];
	if (!t->active || len < 4u) return;
	uint16_t op  = (uint16_t)((m[0] << 8) | m[1]);
	uint16_t blk = (uint16_t)((m[2] << 8) | m[3]);
	if (op == TFTP_ERROR) {
		if (blk != 8u) {
			hakios_tl("wcn3990: 4: tftp ERR %u \"%.*s\" on \"%s\"\n",
			    blk, (int)((len > 4u) ? (len - 4u) : 0u), (const char *)(m + 4), t->name);
		}
		tftp_xfer_close(t);
		return;
	}
	if (t->writing && op == TFTP_DATA) {
		uint32_t n = len - 4u;
		if (blk == t->expected && t->wbuf && t->wlen + n <= 65536u) {
			memcpy(t->wbuf + t->wlen, m + 4, n);
			t->wlen += n;
			t->expected++;
		}
		if (blk % t->wsize == 0u || n < t->blksize) {
			uint8_t ack[4] = { 0, TFTP_ACK, (uint8_t)(blk >> 8), (uint8_t)blk };
			qrtr_send_pkt(QRTR_DATA, t->lport, snode, sport, ack, sizeof(ack));
		}
		if (n < t->blksize) {
			int fs = -1;
			for (int i = 0; i < 8; i++) {
				if (g_tfiles[i].data && strcmp(g_tfiles[i].name, t->name) == 0) { fs = i; break; }
				if (!g_tfiles[i].data && fs < 0) fs = i;
			}
			if (fs >= 0) {
				if (g_tfiles[fs].data) kfree_data(g_tfiles[fs].data, g_tfiles[fs].size ? g_tfiles[fs].size : 1u);
				g_tfiles[fs].data = kalloc_data(t->wlen ? t->wlen : 1u, Z_WAITOK | Z_ZERO);
				if (g_tfiles[fs].data && t->wlen) memcpy(g_tfiles[fs].data, t->wbuf, t->wlen);
				g_tfiles[fs].size = t->wlen;
				strlcpy(g_tfiles[fs].name, t->name, sizeof(g_tfiles[fs].name));
			}
			hakios_tl("wcn3990: 4: tftp WRQ done \"%s\" (%u bytes)\n", t->name, t->wlen);
			tftp_xfer_close(t);
		}
		return;
	}
	if (!t->writing && op == TFTP_ACK) {
		if ((uint64_t)t->seek + (uint64_t)blk * t->blksize >= t->rsize_file ||
		    (t->rsize != 0 && (uint64_t)blk * t->blksize >= t->rsize)) {
			hakios_tl("wcn3990: 4: tftp RRQ done \"%s\" (%u blks)\n", t->name, blk);
			tftp_xfer_close(t);
			return;
		}
		tftp_send_window(t, blk);
	}
}

static void
handle_tftp(uint32_t snode, uint32_t sport, const uint8_t *m, uint32_t len)
{
	g_tftp_reqs++;
	if (len < 4u) return;
	uint16_t op = (uint16_t)((m[0] << 8) | m[1]);
	if (op != TFTP_RRQ && op != TFTP_WRQ) {
		tftp_send_err(PORT_TFTP, snode, sport, 4u, "bad op");
		return;
	}
	const char *end = (const char *)(m + len);
	const char *name = (const char *)(m + 2);
	const char *p = name;
	while (p < end && *p) p++;
	if (p >= end) return;
	p++; /* mode */
	while (p < end && *p) p++;
	if (p >= end) return;
	p++;

	uint32_t blksize = 512u, wsize = 1u, rsize = 0u, seek = 0u;
	bool tsize = false, has_opts = false;
	while (p < end) {
		const char *opt = p;
		while (p < end && *p) p++;
		if (p >= end) break;
		const char *val = ++p;
		while (p < end && *p) p++;
		if (p >= end) break;
		p++;
		has_opts = true;
		if (strcmp(opt, "blksize") == 0)      blksize = (uint32_t)strtoul(val, NULL, 10);
		else if (strcmp(opt, "wsize") == 0)   wsize   = (uint32_t)strtoul(val, NULL, 10);
		else if (strcmp(opt, "rsize") == 0)   rsize   = (uint32_t)strtoul(val, NULL, 10);
		else if (strcmp(opt, "seek") == 0)    seek    = (uint32_t)strtoul(val, NULL, 10);
		else if (strcmp(opt, "tsize") == 0)   tsize   = true;
	}
	if (blksize < 8u) blksize = 8u;
	if (blksize > TFTP_MAX_BLK) blksize = TFTP_MAX_BLK;
	if (wsize < 1u) wsize = 1u;
	if (wsize > TFTP_MAX_WIN) wsize = TFTP_MAX_WIN;

	int slot = -1;
	for (uint32_t i = 0; i < TFTP_MAX_XFERS; i++) {
		if (!g_txfer[i].active) { slot = (int)i; break; }
	}
	if (slot < 0) {
		tftp_send_err(PORT_TFTP, snode, sport, 1u, "busy");
		return;
	}
	struct tftp_xfer *t = &g_txfer[slot];
	bzero(t, sizeof(*t));
	t->lport = PORT_TFTP_XFER_BASE + (uint32_t)slot;
	t->node = snode; t->peer = sport;
	t->blksize = blksize; t->wsize = wsize; t->rsize = rsize; t->seek = seek;
	strlcpy(t->name, name, sizeof(t->name));

	if (op == TFTP_WRQ) {
		t->wbuf = kalloc_data(65536u, Z_WAITOK | Z_ZERO);
		if (!t->wbuf) { tftp_send_err(PORT_TFTP, snode, sport, 1u, "nomem"); return; }
		t->writing = true;
		t->expected = 1u;
		t->active = true;
		hakios_tl("wcn3990: 4: tftp WRQ \"%s\" (blk=%u win=%u)\n", name, blksize, wsize);
		if (!has_opts) {
			uint8_t ack[4] = { 0, TFTP_ACK, 0, 0 };
			qrtr_send_pkt(QRTR_DATA, t->lport, snode, sport, ack, sizeof(ack));
			return;
		}
	} else {
		/* RRQ: check written files first, then fw/<basename> */
		const uint8_t *fdata = NULL;
		uint64_t fsz = 0;
		for (int i = 0; i < 8; i++) {
			if (g_tfiles[i].data && strcmp(g_tfiles[i].name, name) == 0) {
				fdata = g_tfiles[i].data; fsz = g_tfiles[i].size; break;
			}
		}
		if (!fdata) {
			const char *base = name;
			for (const char *s = name; *s; s++) {
				if (*s == '/') base = s + 1;
			}
			fdata = hakios_image_file("fw", base, &fsz, NULL);
		}
		if (!fdata) {
			hakios_tl("wcn3990: 4: tftp RRQ \"%s\" -> ENOENT\n", name);
			tftp_send_err(PORT_TFTP, snode, sport, 1u, "file not found");
			return;
		}
		t->rdata = fdata;
		t->rsize_file = fsz;
		t->active = true;
		hakios_tl("wcn3990: 4: tftp RRQ \"%s\" (%llu bytes, blk=%u win=%u rsz=%u seek=%u)\n",
		    name, fsz, blksize, wsize, rsize, seek);
		if (!has_opts) {
			tftp_send_window(t, 0u);
			return;
		}
	}
	uint8_t oack[160];
	oack[0] = 0; oack[1] = TFTP_OACK;
	uint32_t at = 2u;
	at += (uint32_t)snprintf((char *)oack + at, sizeof(oack) - at, "blksize") + 1u;
	at += (uint32_t)snprintf((char *)oack + at, sizeof(oack) - at, "%u", blksize) + 1u;
	at += (uint32_t)snprintf((char *)oack + at, sizeof(oack) - at, "timeoutms") + 1u;
	at += (uint32_t)snprintf((char *)oack + at, sizeof(oack) - at, "1000") + 1u;
	if (tsize && !t->writing) {
		at += (uint32_t)snprintf((char *)oack + at, sizeof(oack) - at, "tsize") + 1u;
		at += (uint32_t)snprintf((char *)oack + at, sizeof(oack) - at, "%llu", t->rsize_file) + 1u;
	}
	at += (uint32_t)snprintf((char *)oack + at, sizeof(oack) - at, "wsize") + 1u;
	at += (uint32_t)snprintf((char *)oack + at, sizeof(oack) - at, "%u", wsize) + 1u;
	if (rsize != 0) {
		at += (uint32_t)snprintf((char *)oack + at, sizeof(oack) - at, "rsize") + 1u;
		at += (uint32_t)snprintf((char *)oack + at, sizeof(oack) - at, "%u", rsize) + 1u;
	}
	if (seek != 0) {
		at += (uint32_t)snprintf((char *)oack + at, sizeof(oack) - at, "seek") + 1u;
		at += (uint32_t)snprintf((char *)oack + at, sizeof(oack) - at, "%u", seek) + 1u;
	}
	qrtr_send_pkt(QRTR_DATA, t->lport, snode, sport, oack, at);
}

static uint8_t  g_wlfw_resp[1024];
static uint32_t g_wlfw_resp_len;
static uint16_t g_wlfw_resp_txn, g_wlfw_resp_msg;
static bool     g_wlfw_resp_ready;
static bool     g_wlfw_fw_ready_ind, g_wlfw_msa_ready_ind;
static uint16_t g_wlfw_next_txn = 1u;

static void
handle_wlfw_rx(const uint8_t *m, uint32_t len)
{
	if (len < 7u) return;
	uint8_t  ctl = m[0];
	uint16_t txn = (uint16_t)(m[1] | (m[2] << 8));
	uint16_t msg = (uint16_t)(m[3] | (m[4] << 8));
	if (ctl == 4u) { /* QMI_INDICATION */
		hakios_tl("wcn3990: 5: WLFW IND msg=%#x txn=%u len=%u\n", msg, txn, len);
		if (msg == 0x0021u) g_wlfw_fw_ready_ind = true;
		if (msg == 0x002fu) g_wlfw_msa_ready_ind = true;
	} else if (ctl == 2u) { /* QMI_RESPONSE */
		uint32_t cp = len < sizeof(g_wlfw_resp) ? len : (uint32_t)sizeof(g_wlfw_resp);
		memcpy(g_wlfw_resp, m, cp);
		g_wlfw_resp_len = cp;
		g_wlfw_resp_txn = txn;
		g_wlfw_resp_msg = msg;
		g_wlfw_resp_ready = true;
	}
}

static void
qrtr_on_packet(const uint8_t *buf, uint32_t len)
{
	if (len < 16u) return;
	uint32_t ver;
	memcpy(&ver, buf, 4u);
	uint32_t type = 0, snode = 0, sport = 0, dport = 0, confirm = 0, psize = 0, hdr_sz = 0;
	if (ver == 1u && len >= 32u) {
		struct qrtr_v1 h;
		memcpy(&h, buf, sizeof(h));
		type = h.type; snode = h.src_node; sport = h.src_port;
		confirm = h.confirm; psize = h.size; dport = h.dst_port; hdr_sz = 32u;
	} else if (ver == 2u) {
		type = buf[1]; confirm = (buf[2] & 1u);
		uint16_t sn, sp, dp;
		memcpy(&sn, buf + 8, 2); memcpy(&sp, buf + 10, 2); memcpy(&dp, buf + 14, 2);
		snode = sn; sport = (sp == 0xffffu) ? QRTR_CTRL_PORT : sp;
		dport = (dp == 0xffffu) ? QRTR_CTRL_PORT : dp;
		memcpy(&psize, buf + 4, 4); hdr_sz = 16u;
	} else {
		return;
	}
	if (hdr_sz + psize > len) return;
	g_qrtr_peer = snode;
	if (type == QRTR_DATA) {
		if (confirm) {
			struct qrtr_ctrl_pkt r = { QRTR_RESUME_TX, QRTR_US, dport, 0, 0 };
			qrtr_send_pkt(QRTR_RESUME_TX, dport, snode, sport, &r, sizeof(r));
		}
		if (dport == PORT_RMTFS) {
			handle_rmtfs(snode, sport, buf + hdr_sz, psize);
		} else if (dport == PORT_SERVREG) {
			handle_servreg(snode, sport, buf + hdr_sz, psize);
		} else if (dport == PORT_TFTP) {
			handle_tftp(snode, sport, buf + hdr_sz, psize);
		} else if (dport == PORT_WLFW) {
			handle_wlfw_rx(buf + hdr_sz, psize);
		} else if (dport == PORT_DIAG_CTRL || dport == PORT_DIAG_DATA || dport == PORT_DIAG_DCI_DATA) {
			g_diag_rx_pkts++;
			if (g_diag_rx_pkts <= 4u) {
				hakios_tl("wcn3990: 4: DIAG rx #%u dport=%#x from port=%u len=%u\n",
				    g_diag_rx_pkts, dport, sport, psize);
			}
		} else if (dport >= PORT_TFTP_XFER_BASE && dport < PORT_TFTP_XFER_BASE + TFTP_MAX_XFERS) {
			handle_tftp_xfer(dport - PORT_TFTP_XFER_BASE, snode, sport, buf + hdr_sz, psize);
		} else {
			hakios_tl("wcn3990: 4: QRTR DATA unhandled dport=%u from node=%u port=%u len=%u\n",
			    dport, snode, sport, psize);
		}
	} else if (type == QRTR_HELLO) {
		g_qrtr_hello_rx = true;
		hakios_tl("wcn3990: 4: QRTR HELLO from node %u (ver=%u)\n", snode, ver);
		if (qrtr_send_hello()) {
			g_qrtr_hello_tx = true;
			hakios_tl("wcn3990: 4: QRTR HELLO + RMTFS/SERVREG/TFTP/DIAG announced!\n");
		}
	} else if (type == QRTR_NEW_SERVER && psize >= 20u) {
		struct qrtr_ctrl_pkt c;
		memcpy(&c, buf + hdr_sz, sizeof(c));
		hakios_tl("wcn3990: 4: QRTR SERVER svc=%#x (%u) inst=%#x node=%u port=%u%s\n",
		    c.w0, c.w0, c.w1, c.w2, c.w3, (c.w0 == 0x45u) ? "  <-- QMI WLFW (WLAN_FW)!!" : "");
		if (c.w0 == 0x45u) {
			g_wlfw_node = c.w2;
			g_wlfw_port = c.w3;
			g_wlfw_inst = c.w1;
		}
	} else if (type == QRTR_NEW_LOOKUP && psize >= 20u) {
		struct qrtr_ctrl_pkt c;
		memcpy(&c, buf + hdr_sz, sizeof(c));
		hakios_tl("wcn3990: 4: QRTR LOOKUP svc=%#x inst=%#x\n", c.w0, c.w1);
		if (c.w0 == SVC_RMTFS)   qrtr_announce_srv(snode, SVC_RMTFS,   1u,   PORT_RMTFS);
		if (c.w0 == SVC_SERVREG) qrtr_announce_srv(snode, SVC_SERVREG, 257u, PORT_SERVREG);
		if (c.w0 == SVC_TFTP)    qrtr_announce_srv(snode, SVC_TFTP,    1u,   PORT_TFTP);
		if (c.w0 == SVC_DIAG) {
			qrtr_announce_srv(snode, SVC_DIAG, 0u, PORT_DIAG_CTRL);
			qrtr_announce_srv(snode, SVC_DIAG, 2u, PORT_DIAG_DATA);
			qrtr_announce_srv(snode, SVC_DIAG, 4u, PORT_DIAG_DCI_DATA);
		}
	}
}

static void
mg_pump(void)
{
	for (int it = 0; it < 128 && g_mg.up; it++) {
		uint32_t av = mg_rx_avail();
		if (av < 8u) break;
		uint32_t hdr[2];
		mg_rx_peek(hdr, 0, 8u);
		uint16_t cmd = (uint16_t)(hdr[0] & 0xffffu);
		uint16_t p1  = (uint16_t)(hdr[0] >> 16);
		uint32_t p2  = hdr[1];
		uint32_t need = 8u, csz = 0, lsz = 0;
		if (cmd == GLINK_OPEN) {
			need = 8u + (p2 & 0xffffu);
		} else if (cmd == GLINK_INTENT) {
			need = 8u + 8u * p2;
		} else if (cmd == GLINK_TX_DATA || cmd == GLINK_TX_DATA_MORE) {
			if (av < 16u) break;
			uint32_t dh[2];
			mg_rx_peek(dh, 8u, 8u);
			csz = dh[0]; lsz = dh[1];
			need = 16u + csz;
		}
		uint32_t pad = (need + 7u) & ~7u;
		if (pad > g_mg.rx_sz - 8u || av < pad) break;
		if (g_mg.trace_left > 0 && cmd != GLINK_TX_DATA && cmd != GLINK_TX_DATA_MORE && cmd != GLINK_INTENT) {
			g_mg.trace_left--;
			hakios_tl("wcn3990: 4: glink < cmd=%u p1=%u p2=%#x\n", cmd, p1, p2);
		}

		if (cmd == GLINK_VERSION) {
			if (p1 == 1u) g_mg.features &= p2;
			mg_rx_adv(pad);
			mg_say(GLINK_VERSION_ACK, 1u, g_mg.features, NULL, 0);
		} else if (cmd == GLINK_VERSION_ACK) {
			mg_rx_adv(pad);
			if (p1 == 1u) {
				g_mg.features &= p2;
				g_mg.agreed = true;
			}
		} else if (cmd == GLINK_OPEN) {
			char nm[33];
			uint32_t nlen = p2 & 0xffffu;
			bzero(nm, sizeof(nm));
			mg_rx_peek(nm, 8u, nlen < 32u ? nlen : 32u);
			mg_rx_adv(pad);
			hakios_tl("wcn3990: 4: MPSS GLINK remote open \"%s\" (rcid=%u, feat=%#x)\n", nm, p1, g_mg.features);
			mg_say(GLINK_OPEN_ACK, p1, 0u, NULL, 0);
			if (strcmp(nm, "IPCRTR") == 0) {
				g_mg.rcid = p1;
				g_mg.remote_open = true;
				if (!g_mg.local_open) {
					static const char ch[] = "IPCRTR";
					mg_say(GLINK_OPEN, 1u, (uint32_t)sizeof(ch), ch, (uint32_t)sizeof(ch));
				}
			}
		} else if (cmd == GLINK_OPEN_ACK) {
			mg_rx_adv(pad);
			if (p1 == 1u) g_mg.local_open = true;
		} else if (cmd == GLINK_INTENT) {
			if (p1 == g_mg.rcid) {
				for (uint32_t i = 0; i < p2; i++) {
					uint32_t iw[2];
					mg_rx_peek(iw, 8u + 8u * i, 8u);
					for (int k = 0; k < 64; k++) {
						if (!g_mg.their_int[k].valid || g_mg.their_int[k].id == iw[1]) {
							g_mg.their_int[k].valid = true;
							g_mg.their_int[k].busy  = false;
							g_mg.their_int[k].size  = iw[0];
							g_mg.their_int[k].id    = iw[1];
							break;
						}
					}
				}
			}
			mg_rx_adv(pad);
		} else if (cmd == GLINK_DONE || cmd == GLINK_DONE_REUSE) {
			if (p1 == g_mg.rcid) {
				for (int k = 0; k < 64; k++) {
					if (g_mg.their_int[k].valid && g_mg.their_int[k].id == p2) {
						g_mg.their_int[k].busy = false;
						g_mg.their_int[k].valid = (cmd == GLINK_DONE_REUSE);
					}
				}
			}
			mg_rx_adv(pad);
		} else if (cmd == GLINK_INTENT_REQ) {
			mg_rx_adv(pad);
			if (p1 == g_mg.rcid) {
				mg_offer_intent(p2);
				mg_say(GLINK_INTENT_REQ_ACK, 1u, 1u, NULL, 0);
			}
		} else if (cmd == GLINK_TX_DATA || cmd == GLINK_TX_DATA_MORE) {
			int slot = -1;
			for (uint32_t s = 0; s < g_mg.our_int_cnt; s++) {
				if (g_mg.our_int[s].id == p2) { slot = (int)s; break; }
			}
			if (p1 == g_mg.rcid && slot >= 0 && g_mg.our_int[slot].buf) {
				uint32_t f = g_mg.our_int[slot].fill;
				if (f + csz <= g_mg.our_int[slot].size) {
					mg_rx_peek(g_mg.our_int[slot].buf + f, 16u, csz);
					g_mg.our_int[slot].fill = f + csz;
				}
				mg_rx_adv(pad);
				if (lsz == 0u) {
					uint32_t tot = g_mg.our_int[slot].fill;
					g_mg.our_int[slot].fill = 0u;
					qrtr_on_packet(g_mg.our_int[slot].buf, tot);
					bool reuse = (g_mg.features & GLINK_FEAT_INTENT_REUSE) != 0;
					mg_say(reuse ? GLINK_DONE_REUSE : GLINK_DONE, 1u, p2, NULL, 0);
					if (!reuse) {
						mg_reoffer_slot((uint32_t)slot);
					}
				}
			} else {
				mg_rx_adv(pad);
			}
		} else {
			mg_rx_adv(pad);
		}
	}
	if (g_mg.remote_open && !g_mg.intents_sent) {
		g_mg.intents_sent = true;
		for (int i = 0; i < 6; i++) mg_offer_intent(0x800u);
		for (int i = 0; i < 4; i++) mg_offer_intent(0x2000u);
		for (int i = 0; i < 2; i++) mg_offer_intent(0x4400u);
		hakios_tl("wcn3990: 4: offered 12 IPCRTR RX intents\n");
	}
	if (g_mg.local_open && g_mg.remote_open && !g_qrtr_hello_tx) {
		if (qrtr_send_hello()) {
			g_qrtr_hello_tx = true;
			hakios_tl("wcn3990: 4: QRTR HELLO sent!\n");
		} else if (!g_mg.intent_req_sent) {
			g_mg.intent_req_sent = true;
			mg_say(GLINK_INTENT_REQ, 1u, 0x800u, NULL, 0);
		}
	}
}

static bool
step_4_mpss_boot(bool keep_running)
{
	uint64_t mdt_sz = 0;
	const char *mpss_dir = "fw-mpss";
	const uint8_t *mdt = hakios_image_file(mpss_dir, "modem.mdt", &mdt_sz, NULL);
	if (!mdt) {
		mpss_dir = "fw";
		mdt = hakios_image_file(mpss_dir, "modem.mdt", &mdt_sz, NULL);
	}
	if (!mdt || mdt_sz < sizeof(struct elf32_hdr) || mdt_sz > MDATA_SIZE) {
		hakios_tl("wcn3990: 4: modem.mdt missing or bad size (%llu)\n", mdt_sz);
		mpss_shutdown();
		return false;
	}
	const struct elf32_hdr *eh = (const struct elf32_hdr *)mdt;
	if (memcmp(eh->e_ident, "\x7f""ELF", 4) != 0 || eh->e_ident[4] != 1u ||
	    eh->e_phoff + (uint64_t)eh->e_phnum * sizeof(struct elf32_phdr) > mdt_sz) {
		hakios_tl("wcn3990: 4: modem.mdt invalid ELF32 header\n");
		mpss_shutdown();
		return false;
	}

	/* 1. Authenticate modem.mdt metadata with MBA */
	hakios_tl("wcn3990: 4: copying modem.mdt (%llu bytes) to %#lx\n", mdt_sz, MDATA_PHYS);
	wr(g_rmb + RMB_PMI_CODE_LENGTH_REG, 0u);
	dsb();
	vm_offset_t md_va = ml_io_map_unmappable(MDATA_PHYS, MDATA_SIZE, VM_WIMG_WCOMB);
	if (!md_va) { mpss_shutdown(); return false; }
	io_zero(md_va, MDATA_SIZE);
	io_copy(md_va, mdt, (size_t)mdt_sz);
	dsb();
	ml_io_unmap(md_va, MDATA_SIZE);

	if (!scm_xfer_owner(MDATA_PHYS, MDATA_SIZE, &g_mdata_owner, OWNER_MSS, "mdata")) {
		mpss_shutdown();
		return false;
	}
	hakios_tl("wcn3990: 4: kicking MBA metadata auth (%#lx)\n", MDATA_PHYS);
	wr(g_rmb + RMB_PMI_META_DATA_REG, (uint32_t)MDATA_PHYS);
	wr(g_rmb + RMB_MBA_COMMAND_REG, RMB_CMD_META_DATA_READY);
	dsb();

	uint32_t st = 0;
	bool meta_ok = false;
	for (int ms = 0; ms < 5000; ms += 5) {
		st = rd(g_rmb + RMB_MBA_STATUS_REG);
		if (st == RMB_MBA_META_AUTH_OK) {
			meta_ok = true;
			hakios_tl("wcn3990: 4: modem.mdt metadata AUTH OK in %dms (mba=%#x)\n", ms, st);
			break;
		}
		if ((int32_t)st < 0) break;
		sleep_ms(5);
	}
	scm_xfer_owner(MDATA_PHYS, MDATA_SIZE, &g_mdata_owner, OWNER_HLOS, "mdata-reclaim");
	if (!meta_ok) {
		hakios_tl("wcn3990: 4: metadata auth FAILED (mba=%#x)\n", st);
		mpss_shutdown();
		return false;
	}

	/* 2. Share MPSS region with HLOS + MSS while loading segments */
	if (!scm_xfer_owner(MPSS_PHYS, MPSS_SIZE, &g_mpss_owner, OWNER_HLOS | OWNER_MSS, "mpss-share")) {
		mpss_shutdown();
		return false;
	}

	const struct elf32_phdr *phdrs = (const struct elf32_phdr *)(mdt + eh->e_phoff);
	uint32_t min_pa = ~0u;
	for (uint16_t i = 0; i < eh->e_phnum; i++) {
		if (phdr_loadable(&phdrs[i]) && phdrs[i].p_paddr < min_pa) {
			min_pa = phdrs[i].p_paddr;
		}
	}
	uint32_t total_size = 0, loaded_segs = 0;
	for (uint16_t i = 0; i < eh->e_phnum; i++) {
		const struct elf32_phdr *ph = &phdrs[i];
		if (!phdr_loadable(ph)) continue;
		uint32_t off = ph->p_paddr - min_pa;
		if (off + ph->p_memsz > MPSS_SIZE) {
			hakios_tl("wcn3990: 4: seg %u out of range (%#x+%#x)\n", i, off, ph->p_memsz);
			mpss_shutdown();
			return false;
		}
		uint64_t pa = MPSS_PHYS + off;
		uint64_t map_pa = pa & ~0x3fffULL;
		uint64_t map_sz = ((pa + ph->p_memsz + 0x3fffULL) & ~0x3fffULL) - map_pa;
		vm_offset_t map_va = ml_io_map_unmappable(map_pa, map_sz, VM_WIMG_WCOMB);
		if (!map_va) {
			hakios_tl("wcn3990: 4: map seg %u (%#llx+%#llx) failed\n", i, map_pa, map_sz);
			mpss_shutdown();
			return false;
		}
		vm_offset_t seg_va = map_va + (pa - map_pa);
		if (ph->p_filesz > 0) {
			char segname[24];
			snprintf(segname, sizeof(segname), "modem.b%02u", i);
			uint64_t ssz = 0;
			const uint8_t *sf = hakios_image_file(mpss_dir, segname, &ssz, NULL);
			if (!sf || ssz < ph->p_filesz) {
				hakios_tl("wcn3990: 4: missing %s/%s (got %llu, need %u)\n", mpss_dir, segname, ssz, ph->p_filesz);
				ml_io_unmap(map_va, map_sz);
				hakios_image_release(mpss_dir, segname);
				hakios_image_release(mpss_dir, "modem.mdt");
				mpss_shutdown();
				return false;
			}
			io_copy(seg_va, sf, ph->p_filesz);
			hakios_image_release(mpss_dir, segname);
			if (ph->p_memsz > ph->p_filesz) {
				io_zero(seg_va + ph->p_filesz, ph->p_memsz - ph->p_filesz);
			}
		} else {
			io_zero(seg_va, ph->p_memsz);
		}
		dsb();
		ml_io_unmap(map_va, map_sz);
		total_size += ph->p_memsz;
		loaded_segs++;
	}
	hakios_image_release(mpss_dir, "modem.mdt");
	hakios_tl("wcn3990: 4: loaded %u modem ELF segments (%u bytes, min_pa=%#x)\n",
	    loaded_segs, total_size, min_pa);

	/* Prepare RMTFS shared 2 MB buffer (0x85e00000) before MPSS boots */
	rmtfs_prepare();

	/* 3. Hand MPSS exclusively to MSS, then kick MBA authentication & boot! */
	if (!scm_xfer_owner(MPSS_PHYS, MPSS_SIZE, &g_mpss_owner, OWNER_MSS, "mpss-exec")) {
		mpss_shutdown();
		return false;
	}
	wr(g_rmb + RMB_PMI_CODE_START_REG, (uint32_t)MPSS_PHYS);
	wr(g_rmb + RMB_MBA_COMMAND_REG, RMB_CMD_LOAD_READY);
	wr(g_rmb + RMB_PMI_CODE_LENGTH_REG, total_size);
	dsb();

	bool auth_ok = false;
	for (int ms = 0; ms < 10000; ms += 10) {
		st = rd(g_rmb + RMB_MBA_STATUS_REG);
		if (st == RMB_MBA_AUTH_COMPLETE) {
			auth_ok = true;
			hakios_tl("wcn3990: 4: MPSS AUTH COMPLETE in %dms (mba=%#x) -> MODEM BOOTING!\n", ms, st);
			break;
		}
		if ((int32_t)st < 0) break;
		sleep_ms(10);
	}
	if (!auth_ok) {
		hakios_tl("wcn3990: 4: MPSS auth FAILED (mba=%#x)\n", st);
		mpss_shutdown();
		return false;
	}
	/* MBA is done; reclaim MBA 2 MB region */
	scm_xfer_owner(MBA_PHYS, MBA_SIZE, &g_mba_owner, OWNER_HLOS, "mba-done");

	/* 4. Watch SMP2P (item 435) + GLINK (items 478/479/480) + QRTR services! */
	uint32_t last_state = ~0u;
	bool glink_init = false;
	for (int ms = 0; ms < 10000; ms += 2) {
		uint32_t tsz = 0, toff = smem_mpss_find(ITEM_SMP2P_THEIRS, &tsz);
		if (toff && tsz >= sizeof(struct smp2p_item)) {
			struct smp2p_item t;
			smem_read(toff, &t, sizeof(t));
			if (t.magic == SMP2P_MAGIC) {
				smp2p_handle_theirs(&t);
				for (uint32_t e = 0; e < t.valid_entries && e < 16u; e++) {
					if (strncmp(t.entry[e].name, "slave-kernel", 16) == 0) {
						if (t.entry[e].value != last_state) {
							last_state = t.entry[e].value;
							hakios_tl("wcn3990: 4: t=%dms SMP2P slave-kernel=%#x (ready=%u handover=%u fatal=%u)\n",
							    ms, last_state,
							    (last_state & DSP_READY) != 0,
							    (last_state & DSP_HANDOVER) != 0,
							    (last_state & DSP_FATAL) != 0);
						}
					}
				}
				if (last_state != ~0u && (last_state & DSP_FATAL)) {
					uint32_t csz = 0, coff = smem_mpss_find(ITEM_CRASH_REASON, &csz);
					if (coff && csz > 0) {
						char msg[128];
						uint32_t cp = csz < sizeof(msg) - 1 ? csz : (uint32_t)sizeof(msg) - 1;
						smem_read(coff, msg, cp);
						msg[cp] = 0;
						hakios_tl("wcn3990: 4: MPSS FATAL crash reason: %s\n", msg);
					}
					break;
				}
			}
		}

		/* Check if MPSS created GLINK SMEM items 478/479/480 */
		if (!glink_init) {
			uint32_t dsz = 0, osz = 0, tqsz = 0;
			uint32_t desc = smem_mpss_find(ITEM_GLINK_DESC, &dsz);
			uint32_t oq   = smem_mpss_find(ITEM_GLINK_OUR_Q, &osz);
			uint32_t tq   = smem_mpss_find(ITEM_GLINK_THEIR_Q, &tqsz);
			if (desc && dsz == 32u && oq && tq && osz >= 1024u && tqsz >= 1024u) {
				bzero(&g_mg, sizeof(g_mg));
				g_mg.desc = desc; g_mg.tx_off = oq; g_mg.tx_sz = osz;
				g_mg.rx_off = tq; g_mg.rx_sz = tqsz;
				g_mg.features = GLINK_FEAT_INTENT_REUSE;
				g_mg.trace_left = 40u;
				g_mg.up = true;
				g_qrtr_hello_rx = false;
				g_qrtr_hello_tx = false;
				smem_wr32(desc + 4u, 0u);
				smem_wr32(desc + 8u, 0u);
				dsb();
				hakios_tl("wcn3990: 4: t=%dms MPSS GLINK found (tx=%u rx=%u) -> starting handshake\n",
				    ms, osz, tqsz);
				mg_say(GLINK_VERSION, 1u, g_mg.features, NULL, 0);
				glink_init = true;
			}
		}
		if (glink_init) {
			bool busy = false;
			for (int p = 0; p < 64; p++) {
				if (mg_rx_avail() < 8u) break;
				mg_pump();
				busy = true;
			}
			mg_pump();
			if (busy) {
				sleep_us(50);
				continue;
			}
		}
		if (g_wlfw_port != 0 && ms > 3000) {
			break;
		}
		sleep_ms(2);
	}

	hakios_tl("wcn3990: 4: summary: smp2p=%#x glink=%u ipcrtr=%u rmtfs=%u servreg=%u tftp=%u wlfw=(node=%u port=%u inst=%#x)\n",
	    last_state, glink_init, g_mg.intents_sent, g_rmtfs_reqs, g_servreg_reqs, g_tftp_reqs,
	    g_wlfw_node, g_wlfw_port, g_wlfw_inst);
	if (!glink_init && smem_find_mpss_prt()) {
		struct smem_prt_hdr p;
		smem_read(g_mpss_prt_off, &p, sizeof(p));
		hakios_tl("wcn3990: 4: SMEM MPSS prt unc=%#x cac=%#x (cl=%u)\n",
		    p.free_uncached, p.free_cached, g_mpss_prt_cl);
		uint32_t at = (uint32_t)sizeof(p);
		for (int n = 0; at + sizeof(struct smem_item_hdr) <= p.free_uncached && n < 24; n++) {
			struct smem_item_hdr ih;
			smem_read(g_mpss_prt_off + at, &ih, sizeof(ih));
			if (ih.canary != SMEM_CANARY || ih.size > p.size) break;
			hakios_tl("wcn3990: 4:   unc item %u sz=%u\n", ih.item, ih.size - ih.padding_data);
			at += (uint32_t)sizeof(ih) + ih.padding_header + ih.size;
		}
	}

	if (!keep_running) mpss_shutdown();
	return g_wlfw_port != 0;
}

/* ---- Step 5: QMI WLFW (0x45) Handshake + MSA + CAP + BDF (bdwlan.bin) + Mission Mode ---- */
static uint32_t
tlv_put_u8(uint8_t *b, uint32_t at, uint8_t tag, uint8_t val)
{
	b[at++] = tag; b[at++] = 1u; b[at++] = 0u; b[at++] = val;
	return at;
}

static uint32_t
tlv_put_u16(uint8_t *b, uint32_t at, uint8_t tag, uint16_t val)
{
	b[at++] = tag; b[at++] = 2u; b[at++] = 0u;
	b[at++] = (uint8_t)val; b[at++] = (uint8_t)(val >> 8);
	return at;
}

static uint32_t
put_le16(uint8_t *b, uint32_t at, uint16_t v)
{
	b[at++] = (uint8_t)v; b[at++] = (uint8_t)(v >> 8);
	return at;
}

static uint32_t
put_le32(uint8_t *b, uint32_t at, uint32_t v)
{
	b[at++] = (uint8_t)v; b[at++] = (uint8_t)(v >> 8);
	b[at++] = (uint8_t)(v >> 16); b[at++] = (uint8_t)(v >> 24);
	return at;
}

static uint32_t
tlv_put_u32(uint8_t *b, uint32_t at, uint8_t tag, uint32_t val)
{
	b[at++] = tag; b[at++] = 4u; b[at++] = 0u;
	return put_le32(b, at, val);
}

static uint32_t
tlv_put_u64(uint8_t *b, uint32_t at, uint8_t tag, uint64_t val)
{
	b[at++] = tag; b[at++] = 8u; b[at++] = 0u;
	for (int i = 0; i < 8; i++) b[at++] = (uint8_t)(val >> (8 * i));
	return at;
}

static bool
wlfw_rpc(const char *name, uint16_t msg_id, const uint8_t *tlvs, uint32_t tlv_len, uint16_t *qmi_res, uint16_t *qmi_err)
{
	uint32_t tot = 7u + tlv_len;
	uint8_t *req = kalloc_data(tot, Z_WAITOK | Z_ZERO);
	if (!req) return false;
	uint16_t txn = g_wlfw_next_txn++;
	req[0] = 0u; /* QMI_REQUEST */
	req[1] = (uint8_t)txn; req[2] = (uint8_t)(txn >> 8);
	req[3] = (uint8_t)msg_id; req[4] = (uint8_t)(msg_id >> 8);
	req[5] = (uint8_t)tlv_len; req[6] = (uint8_t)(tlv_len >> 8);
	if (tlv_len) memcpy(req + 7, tlvs, tlv_len);

	g_wlfw_resp_ready = false;
	bool sent = qrtr_send_pkt(QRTR_DATA, PORT_WLFW, g_wlfw_node, g_wlfw_port, req, tot);
	kfree_data(req, tot);
	if (!sent) {
		hakios_tl("wcn3990: 5: WLFW %s (%#x): TX failed\n", name, msg_id);
		return false;
	}
	for (int ms = 0; ms < 5000; ms += 2) {
		for (int p = 0; p < 32 && mg_rx_avail() >= 8u; p++) mg_pump();
		mg_pump();
		if (g_wlfw_resp_ready && g_wlfw_resp_txn == txn && g_wlfw_resp_msg == msg_id) {
			uint16_t sz = 0, r = 0xffffu, e = 0xffffu;
			const uint8_t *rv = qmi_find_tlv(g_wlfw_resp, g_wlfw_resp_len, 2u, &sz);
			if (rv && sz >= 4u) {
				r = (uint16_t)(rv[0] | (rv[1] << 8));
				e = (uint16_t)(rv[2] | (rv[3] << 8));
			}
			if (qmi_res) *qmi_res = r;
			if (qmi_err) *qmi_err = e;
			hakios_tl("wcn3990: 5: WLFW %s (%#x): res=%u err=%u (len=%u, %dms)\n",
			    name, msg_id, r, e, g_wlfw_resp_len, ms);
			return (r == 0u);
		}
		sleep_ms(2);
	}
	hakios_tl("wcn3990: 5: WLFW %s (%#x): TIMEOUT\n", name, msg_id);
	return false;
}

/* WCN3990 SNOC CE target/service/shadow tables (matches Linux ath10k/snoc.c) */
static const struct { uint32_t num, dir, nent, nmax, flags; } g_wcn3990_tgt_ce[12] = {
	{  0, 2,   32,  2048, 0 },  /* CE0:  OUT HTC ctrl */
	{  1, 1,   32,  2048, 0 },  /* CE1:  IN  HTT+HTC */
	{  2, 1,   64,  2048, 0 },  /* CE2:  IN  WMI */
	{  3, 2,   32,  2048, 0 },  /* CE3:  OUT WMI */
	{  4, 2,  256,   256, 8 },  /* CE4:  OUT HTT (DIS_INTR) */
	{  5, 2, 1024,    64, 8 },  /* CE5:  OUT HTT (DIS_INTR) */
	{  6, 3,   32, 16384, 0 },  /* CE6:  INOUT autonomous */
	{  7, 4,    0,     0, 8 },  /* CE7:  host-only */
	{  8, 1,   32,  2048, 0 },  /* CE8:  IN  uMC */
	{  9, 1,   32,  2048, 0 },  /* CE9:  IN  HTT */
	{ 10, 1,   32,  2048, 0 },  /* CE10: IN  HTT */
	{ 11, 1,   32,  2048, 0 },  /* CE11: IN  qcache/pktlog */
};

static const struct { uint32_t svc, dir, pipe; } g_wcn3990_svc_ce[21] = {
	{ 0x0104, 2,  3 }, { 0x0104, 1,  2 }, /* WMI_DATA_VO */
	{ 0x0102, 2,  3 }, { 0x0102, 1,  2 }, /* WMI_DATA_BK */
	{ 0x0101, 2,  3 }, { 0x0101, 1,  2 }, /* WMI_DATA_BE */
	{ 0x0103, 2,  3 }, { 0x0103, 1,  2 }, /* WMI_DATA_VI */
	{ 0x0100, 2,  3 }, { 0x0100, 1,  2 }, /* WMI_CONTROL */
	{ 0x0001, 2,  0 }, { 0x0001, 1,  2 }, /* RSVD_CTRL */
	{ 0xfe00, 2,  0 }, { 0xfe00, 1,  2 }, /* TEST_RAW */
	{ 0x0300, 2,  4 }, { 0x0300, 1,  1 }, /* HTT_DATA_MSG */
	{ 0xfe00, 2,  5 },                    /* TEST_RAW */
	{ 0x0301, 1,  9 },                    /* HTT_DATA2_MSG */
	{ 0x0302, 1, 10 },                    /* HTT_DATA3_MSG */
	{ 0x0600, 1, 11 },                    /* HTT_LOG_MSG */
	{ 0x0000, 0,  0 },                    /* terminator */
};

static const struct { uint16_t id, off; } g_wcn3990_shadow[12] = {
	{  0, 0x3c }, {  3, 0x3c }, {  4, 0x3c }, {  5, 0x3c }, {  7, 0x3c },
	{  1, 0x40 }, {  2, 0x40 }, {  7, 0x40 }, {  8, 0x40 }, {  9, 0x40 }, { 10, 0x40 }, { 11, 0x40 },
};

static bool g_wcn_mission_on;

static bool
wlfw_send_cfg_and_mode(bool on)
{
	uint8_t *buf = kalloc_data(1024u, Z_WAITOK | Z_ZERO);
	if (!buf) return false;
	uint32_t at;
	uint16_t r = 0, e = 0;
	bool ok = false;

	if (on) {
		/* WLAN_CFG (0x0023): CE target pipes (TLV 0x11), svc-to-CE map (TLV 0x12), shadow regs (TLV 0x13) */
		at = 0;
		buf[at++] = 0x11u;
		at = put_le16(buf, at, (uint16_t)(1u + 12u * 20u));
		buf[at++] = 12u;
		for (int i = 0; i < 12; i++) {
			at = put_le32(buf, at, g_wcn3990_tgt_ce[i].num);
			at = put_le32(buf, at, g_wcn3990_tgt_ce[i].dir);
			at = put_le32(buf, at, g_wcn3990_tgt_ce[i].nent);
			at = put_le32(buf, at, g_wcn3990_tgt_ce[i].nmax);
			at = put_le32(buf, at, g_wcn3990_tgt_ce[i].flags);
		}
		buf[at++] = 0x12u;
		at = put_le16(buf, at, (uint16_t)(1u + 21u * 12u));
		buf[at++] = 21u;
		for (int i = 0; i < 21; i++) {
			at = put_le32(buf, at, g_wcn3990_svc_ce[i].svc);
			at = put_le32(buf, at, g_wcn3990_svc_ce[i].dir);
			at = put_le32(buf, at, g_wcn3990_svc_ce[i].pipe);
		}
		buf[at++] = 0x13u;
		at = put_le16(buf, at, (uint16_t)(1u + 12u * 4u));
		buf[at++] = 12u;
		for (int i = 0; i < 12; i++) {
			at = put_le16(buf, at, g_wcn3990_shadow[i].id);
			at = put_le16(buf, at, g_wcn3990_shadow[i].off);
		}
		if (!wlfw_rpc("WLAN_CFG", 0x0023u, buf, at, &r, &e)) goto out;

		at = 0;
		at = tlv_put_u32(buf, at, 0x01u, 0u); /* QMI_WLFW_MISSION_V01 = 0 */
		at = tlv_put_u8(buf,  at, 0x10u, 0u);
		ok = wlfw_rpc("WLAN_MODE(MISSION)", 0x0022u, buf, at, &r, &e);
		if (ok) g_wcn_mission_on = true;
	} else {
		if (!g_wcn_mission_on) {
			ok = true;
			goto out;
		}
		at = 0;
		at = tlv_put_u32(buf, at, 0x01u, 4u); /* QMI_WLFW_OFF_V01 = 4 */
		at = tlv_put_u8(buf,  at, 0x10u, 0u);
		ok = wlfw_rpc("WLAN_MODE(OFF)", 0x0022u, buf, at, &r, &e);
		g_wcn_mission_on = false;
	}
out:
	kfree_data(buf, 1024u);
	return ok;
}

static void
mpss_glink_bg_thread(__unused void *arg, __unused wait_result_t wr_res)
{
	uint32_t last_smp2p = ~0u;
	uint32_t ticks = 0;
	while (g_glink_bg_run) {
		lck_mtx_lock(&g_wcn_qmi_lck);
		if (g_mg.up) {
			for (int p = 0; p < 32 && mg_rx_avail() >= 8u; p++) {
				mg_pump();
			}
			mg_pump();
		}
		lck_mtx_unlock(&g_wcn_qmi_lck);
		if ((ticks++ % 40u) == 0u) { /* every 200ms check MPSS SMP2P health */
			uint32_t tsz = 0, toff = smem_mpss_find(ITEM_SMP2P_THEIRS, &tsz);
			if (toff && tsz >= sizeof(struct smp2p_item)) {
				struct smp2p_item t;
				smem_read(toff, &t, sizeof(t));
				if (t.magic == SMP2P_MAGIC) {
					for (uint32_t e = 0; e < t.valid_entries && e < 16u; e++) {
						if (strncmp(t.entry[e].name, "slave-kernel", 16) == 0 &&
						    t.entry[e].value != last_smp2p) {
							last_smp2p = t.entry[e].value;
							hakios_tl("wcn3990: bg: SMP2P slave-kernel=%#x (ready=%u handover=%u fatal=%u)\n",
							    last_smp2p, (last_smp2p & DSP_READY) != 0,
							    (last_smp2p & DSP_HANDOVER) != 0, (last_smp2p & DSP_FATAL) != 0);
							if (last_smp2p & DSP_FATAL) {
								mpss_dump_smem_diag("bg-fatal");
							}
						}
					}
				}
			}
		}
		sleep_ms(5);
	}
}

/* ---- Apps SMMU (0x016c0000) Stage-1 page tables in CB[6] for WCN3990 SIDs 0x1a00 / 0x1a01 ---- */
#define WCN_IOVA_BASE           0xa0000000ULL
#define WCN_SMMU_TABLES         32u /* 32 * 4KB = 128KB: L1 + L2 + 30 L3s (covers up to 60 MB at 4KB pages) */
#define WCN_PTE_MEM             (3ULL | (1ULL << 6) | (2ULL << 8) | (1ULL << 10) | (1ULL << 11))
#define WCN_PTE_ADDR_MASK       0x0000fffffffff000ULL
#define WCN_CBAR_STAGE1         ((1u << 16) | (3u << 8) | (0xfu << 12))
#define WCN_SCTLR_ON            ((1u << 0) | (1u << 1) | (1u << 2) | (1u << 5) | (1u << 8) | (1u << 12))
#define WCN_TCR_39B             (25u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23))
#define WCN_TCR2_36B            (1u | (1u << 4) | (7u << 15))
#define WCN_MAIR0               0xf404ff44u
#define WCN_FSR_ALL             0xc00001feu

static vm_offset_t g_smmu_va;
static vm_offset_t g_smmu_tables;
static uint32_t g_smmu_table_cnt;
static uint64_t g_smmu_next_iova = WCN_IOVA_BASE;
static int g_smmu_smr_idx = -1;
static uint32_t g_smmu_saved_smr, g_smmu_saved_s2cr, g_smmu_saved_cbar, g_smmu_saved_sctlr;
static uint32_t g_smmu_cb = 6u; /* SDM660 A2NOC SMMU: 21 total CBs, CBs 7..20 TZ-protected, CB 6 is highest HLOS CB */
static uint32_t g_smmu_cb_base = 0x20000u;

static uint64_t *
smmu_table_ptr(uint32_t idx)
{
	return (uint64_t *)(g_smmu_tables + (vm_offset_t)idx * 4096u);
}

static uint64_t *
smmu_next_table(uint64_t *entry)
{
	if (*entry & 1ULL) {
		uint64_t pa = *entry & WCN_PTE_ADDR_MASK;
		for (uint32_t i = 0; i < g_smmu_table_cnt; i++) {
			if (kvtophys((vm_offset_t)smmu_table_ptr(i)) == pa) {
				return smmu_table_ptr(i);
			}
		}
		return NULL;
	}
	if (g_smmu_table_cnt >= WCN_SMMU_TABLES) return NULL;
	uint64_t *tbl = smmu_table_ptr(g_smmu_table_cnt++);
	*entry = kvtophys((vm_offset_t)tbl) | 3ULL;
	return tbl;
}

static bool
smmu_wcn_map_pages(uint64_t iova, uint64_t phys, uint64_t size)
{
	if (!g_smmu_tables) {
		if (kmem_alloc(kernel_map, &g_smmu_tables, round_page(4096u * WCN_SMMU_TABLES),
		    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			hakios_tl("wcn3990: smmu: failed to allocate page tables\n");
			return false;
		}
		g_smmu_table_cnt = 1u;
	}
	for (uint64_t off = 0; off < size; off += 4096u) {
		uint64_t at = iova + off;
		uint64_t *l2 = smmu_next_table(&smmu_table_ptr(0)[(at >> 30) & 0x1ffu]);
		uint64_t *l3 = l2 ? smmu_next_table(&l2[(at >> 21) & 0x1ffu]) : NULL;
		if (!l3) {
			hakios_tl("wcn3990: smmu: out of page tables at iova=%#llx\n", at);
			return false;
		}
		l3[(at >> 12) & 0x1ffu] = (phys + off) | WCN_PTE_MEM;
	}
	for (vm_offset_t line = g_smmu_tables; line < g_smmu_tables + 4096u * WCN_SMMU_TABLES; line += 64u) {
		__asm__ volatile("dc civac, %0" :: "r"(line));
	}
	dsb();
	return true;
}

static void
smmu_wcn_enable_cb(void)
{
	if (g_smmu_smr_idx >= 0) return;
	if (!g_smmu_va) {
		g_smmu_va = ml_io_map_unmappable(APPS_SMMU_PHYS, APPS_SMMU_SIZE, VM_WIMG_IO);
		if (!g_smmu_va) {
			hakios_tl("wcn3990: smmu: failed to map %#lx\n", APPS_SMMU_PHYS);
			return;
		}
	}
	uint32_t scr0 = rd(g_smmu_va + 0x000u);
	uint32_t idr0 = rd(g_smmu_va + 0x020u);
	uint32_t idr1 = rd(g_smmu_va + 0x024u);
	uint32_t smrs = idr0 & 0xffu;
	uint32_t cbs  = idr1 & 0xffu;
	uint32_t pgshift = (idr1 & (1u << 31)) ? 16u : 12u;
	uint32_t numpage = 1u << (((idr1 >> 28) & 7u) + 1u);
	uint32_t gr1_off = 1u << pgshift;
	g_smmu_cb_base = numpage << pgshift;
	g_smmu_cb = (cbs == 21u) ? 6u : (cbs > 0u ? cbs - 1u : 0u);
	bool wide = (scr0 & (1u << 3)) != 0;

	int free_idx = -1;
	for (uint32_t i = 0; i < smrs && i < 128u; i++) {
		uint32_t smr  = rd(g_smmu_va + 0x800u + 4u * i);
		uint32_t s2cr = rd(g_smmu_va + 0xc00u + 4u * i);
		bool valid = wide ? ((s2cr & (1u << 10)) != 0) : ((smr >> 31) != 0);
		if (!valid && free_idx < 0) free_idx = (int)i;
	}
	if (free_idx < 0) {
		hakios_tl("wcn3990: smmu: no free SMR!\n");
		return;
	}
	uint32_t cb = g_smmu_cb;
	uint32_t cbar_off  = gr1_off + 4u * cb;
	uint32_t cba2r_off = gr1_off + 0x800u + 4u * cb;
	uint32_t cb_off    = g_smmu_cb_base + (cb << pgshift);
	g_smmu_smr_idx     = free_idx;
	g_smmu_saved_smr   = rd(g_smmu_va + 0x800u + 4u * (uint32_t)free_idx);
	g_smmu_saved_s2cr  = rd(g_smmu_va + 0xc00u + 4u * (uint32_t)free_idx);
	g_smmu_saved_cbar  = rd(g_smmu_va + cbar_off);
	g_smmu_saved_sctlr = rd(g_smmu_va + cb_off);

	uint64_t root = kvtophys(g_smmu_tables) | ((uint64_t)cb << 48);
	wr(g_smmu_va + cb_off + 0x00u, 0u);                /* SCTLR = 0 */
	wr(g_smmu_va + cba2r_off, 1u);                     /* CBA2R = AArch64 */
	wr(g_smmu_va + cbar_off, WCN_CBAR_STAGE1);         /* CBAR = Stage-1 */
	wr(g_smmu_va + cb_off + 0x10u, WCN_TCR2_36B);      /* TCR2 */
	wr(g_smmu_va + cb_off + 0x30u, WCN_TCR_39B);       /* TCR */
	wr(g_smmu_va + cb_off + 0x20u, (uint32_t)root);    /* TTBR0 lo */
	wr(g_smmu_va + cb_off + 0x24u, (uint32_t)(root >> 32)); /* TTBR0 hi */
	wr(g_smmu_va + cb_off + 0x28u, 0u);                /* TTBR1 lo */
	wr(g_smmu_va + cb_off + 0x2cu, 0u);                /* TTBR1 hi */
	wr(g_smmu_va + cb_off + 0x38u, WCN_MAIR0);         /* MAIR0 */
	wr(g_smmu_va + cb_off + 0x3cu, 0u);                /* MAIR1 */
	wr(g_smmu_va + cb_off + 0x58u, WCN_FSR_ALL);       /* clear FSR */
	wr(g_smmu_va + cb_off + 0x610u, cb);               /* TLBIASID */
	wr(g_smmu_va + cb_off + 0x7f0u, 1u);               /* TLBSYNC */
	dsb();
	for (int ms = 0; ms < 50 && (rd(g_smmu_va + cb_off + 0x7f4u) & 1u); ms++) sleep_ms(1);
	wr(g_smmu_va + cb_off + 0x00u, WCN_SCTLR_ON);      /* SCTLR = ON */
	dsb();
	uint32_t want_s2cr = cb | (wide ? (1u << 10) : 0u);
	uint32_t want_smr  = (wide ? 0u : (1u << 31)) | (0x0001u << 16) | 0x1a00u;
	wr(g_smmu_va + 0xc00u + 4u * (uint32_t)free_idx, want_s2cr);
	wr(g_smmu_va + 0x800u + 4u * (uint32_t)free_idx, want_smr);
	dsb();
	hakios_tl("wcn3990: smmu: Stage-1 CB[%u] root=%#llx tables=%u sctlr=%#x cbar=%#x SMR[%d]=%#x S2CR=%#x\n",
	    cb, root & WCN_PTE_ADDR_MASK, g_smmu_table_cnt,
	    rd(g_smmu_va + cb_off), rd(g_smmu_va + cbar_off),
	    free_idx, rd(g_smmu_va + 0x800u + 4u * (uint32_t)free_idx),
	    rd(g_smmu_va + 0xc00u + 4u * (uint32_t)free_idx));
}

static void
smmu_wcn_restore(void)
{
	if (g_smmu_va && g_smmu_smr_idx >= 0) {
		uint32_t cb_off = g_smmu_cb_base + (g_smmu_cb << 12);
		hakios_tl("wcn3990: smmu: faults SGFSR=%#x SGFSYNR0=%#x SGFSYNR1=%#x CB[%u]_FSR=%#x FAR=%#llx\n",
		    rd(g_smmu_va + 0x048u), rd(g_smmu_va + 0x050u), rd(g_smmu_va + 0x054u),
		    g_smmu_cb, rd(g_smmu_va + cb_off + 0x58u),
		    (uint64_t)rd(g_smmu_va + cb_off + 0x60u) | ((uint64_t)rd(g_smmu_va + cb_off + 0x64u) << 32));
		wr(g_smmu_va + 0x800u + 4u * (uint32_t)g_smmu_smr_idx, g_smmu_saved_smr);
		wr(g_smmu_va + 0xc00u + 4u * (uint32_t)g_smmu_smr_idx, g_smmu_saved_s2cr);
		wr(g_smmu_va + cb_off, g_smmu_saved_sctlr);
		wr(g_smmu_va + 0x1000u + 4u * g_smmu_cb, g_smmu_saved_cbar);
		dsb();
		g_smmu_smr_idx = -1;
	}
}

/* ---- HakiOS Wi-Fi / lx_os_* kernel callbacks (used by hakios.lx.c / hakios.sta.c / ath10k.o) ---- */

int
lx_os_wcn3990_mode(int on)
{
	lck_mtx_lock(&g_wcn_qmi_lck);
	bool ok = wlfw_send_cfg_and_mode(on != 0);
	lck_mtx_unlock(&g_wcn_qmi_lck);
	return ok ? 0 : EIO;
}

int
hakios_wifi_say(const char *format, ...)
{
	if (hakios_wifi_option("wifi_quiet")) {
		return 0;
	}
	char line[320];
	va_list ap;
	va_start(ap, format);
	int n = vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	hakios_tl("%s", line);
	return n;
}

int
hakios_wifi_tell(const char *format, ...)
{
	char line[320];
	va_list ap;
	va_start(ap, format);
	int n = vsnprintf(line, sizeof(line), format, ap);
	va_end(ap);
	hakios_tl("%s", line);
	return n;
}

uint32_t
hakios_wifi_option(const char *name)
{
	uint32_t val = 0;
	if (PE_parse_boot_argn(name, &val, sizeof(val))) {
		return val;
	}
	uint32_t wifi = 0;
	PE_parse_boot_argn("wifi", &wifi, sizeof(wifi));
	if (wifi == 1u) {
		if (strcmp(name, "wifi_station") == 0) return 1u;
		if (strcmp(name, "wifi_quiet") == 0)   return 1u;
		if (strcmp(name, "wifi_ba") == 0)      return 1u;
		if (strcmp(name, "wifi_wide") == 0)    return 1u;
	}
	return 0u;
}

const uint8_t *
hakios_wifi_file(const char *name, uint64_t *size)
{
	return hakios_image_file("fw", name, size, NULL);
}

/* Synthetic WCN3990 firmware-5.bin metadata IE (actual DSP code is already loaded via wlanmdsp.mbn) */
static uint8_t g_wcn3990_fw5[128];
static uint32_t g_wcn3990_fw5_len;

static void
build_wcn3990_fw5(void)
{
	if (g_wcn3990_fw5_len) return;
	uint8_t *b = g_wcn3990_fw5;
	uint32_t at = 0;
	/* Magic "QCA-ATH10K\0" padded to 4 bytes (12 bytes) */
	memcpy(b, "QCA-ATH10K", 11);
	at = 12u;
	/* IE 0: ATH10K_FW_IE_FW_VERSION */
	static const char ver[] = "WLAN.HL.1.0.1";
	at = put_le32(b, at, 0u);
	at = put_le32(b, at, (uint32_t)sizeof(ver));
	memcpy(b + at, ver, sizeof(ver));
	at += (uint32_t)((sizeof(ver) + 3u) & ~3u);
	/* IE 2: ATH10K_FW_IE_FEATURES: bit 18 (MGMT_TX_BY_REF) | bit 19 (NON_BMI) | bit 20 (SINGLE_CHAN_INFO) */
	at = put_le32(b, at, 2u);
	at = put_le32(b, at, 8u);
	uint32_t feat = (1u << 18) | (1u << 19) | (1u << 20);
	at = put_le32(b, at, feat);
	at = put_le32(b, at, 0u);
	/* IE 5: ATH10K_FW_IE_WMI_OP_VERSION = 4 (TLV) */
	at = put_le32(b, at, 5u);
	at = put_le32(b, at, 4u);
	at = put_le32(b, at, 4u);
	/* IE 6: ATH10K_FW_IE_HTT_OP_VERSION = 3 (TLV) */
	at = put_le32(b, at, 6u);
	at = put_le32(b, at, 4u);
	at = put_le32(b, at, 3u);
	g_wcn3990_fw5_len = at;
}

const uint8_t *
hakios_wifi_driver_file(const char *name, uint64_t *size)
{
	if (!name) return NULL;
	const char *base = name;
	for (const char *s = name; *s; s++) {
		if (*s == '/') base = s + 1;
	}
	if (strcmp(base, "firmware-5.bin") == 0) {
		build_wcn3990_fw5();
		if (size) *size = g_wcn3990_fw5_len;
		return g_wcn3990_fw5;
	}
	if (strcmp(base, "board.bin") == 0 || strcmp(base, "bdwlan.bin") == 0) {
		return hakios_image_file("fw", "bdwlan.bin", size, NULL);
	}
	return NULL;
}

bool
hakios_wifi_dsp_is_up(void)
{
	return g_wlfw_port != 0 && g_wlfw_fw_ready_ind;
}

bool
hakios_wifi_radio_map(uint64_t physical, uint64_t size, unsigned long long *address)
{
	uint64_t iova = g_smmu_next_iova;
	if (!smmu_wcn_map_pages(iova, physical, size)) {
		return false;
	}
	g_smmu_next_iova += (size + 0xfffULL) & ~0xfffULL;
	smmu_wcn_enable_cb();
	if (address) *address = iova;
	hakios_tl("wcn3990: radio_map phys=%#llx sz=%#llx -> iova=%#llx\n", physical, size, iova);
	return true;
}

bool
hakios_wifi_radio_msi(__unused unsigned long long *address, __unused uint32_t *data, __unused uint32_t *first_spi)
{
	return false;
}

bool
hakios_wifi_radio_address(uint8_t *address)
{
	static const uint8_t fallback[6] = { 0x02, 0x66, 0x0a, 0xa2, 0x39, 0x90 };
	char mac_str[32];
	if (PE_parse_boot_argn("wifi_mac", mac_str, sizeof(mac_str))) {
		unsigned b[6];
		if (sscanf(mac_str, "%x:%x:%x:%x:%x:%x", &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6) {
			for (int i = 0; i < 6; i++) address[i] = (uint8_t)b[i];
			return true;
		}
	}
	memcpy(address, fallback, 6);
	return true;
}

bool
hakios_wifi_network(uint8_t *name, unsigned *name_length, uint8_t *passphrase, unsigned *passphrase_length)
{
	uint64_t size = 0;
	const uint8_t *file = hakios_image_file("fw", "network", &size, NULL);
	if (!file || size == 0) {
		return false;
	}
	const uint8_t *end = file + size, *line = file;
	unsigned lengths[2] = { 0, 0 }, sizes[2] = { *name_length, *passphrase_length };
	uint8_t *where[2] = { name, passphrase };
	for (unsigned n = 0; n < 2 && line < end; n++) {
		const uint8_t *stop = line;
		while (stop < end && *stop != '\n') stop++;
		lengths[n] = (unsigned)(stop - line) - (stop > line && stop[-1] == '\r' ? 1u : 0u);
		if (lengths[n] > sizes[n]) {
			lengths[n] = 0;
		} else {
			memcpy(where[n], line, lengths[n]);
		}
		line = stop + 1;
	}
	if (lengths[0] == 0 || lengths[1] < 8 || lengths[1] > 63) {
		return false;
	}
	*name_length = lengths[0];
	*passphrase_length = lengths[1];
	return true;
}

static bool
step_5_wlfw_handshake(bool leave_for_ath10k)
{
	if (!g_wlfw_port) {
		hakios_tl("wcn3990: 5: WLFW service not found\n");
		return false;
	}
	uint8_t *buf = kalloc_data(1024u, Z_WAITOK | Z_ZERO);
	if (!buf) return false;
	uint32_t at;
	uint16_t r = 0, e = 0;
	bool ok = false;

	/* 1. IND_REGISTER (0x0020): WCN3990 ath10k TLVs: 0x10=fw_ready, 0x13=msa_ready, 0x15=client_id */
	at = 0;
	at = tlv_put_u8(buf,  at, 0x10u, 1u);
	at = tlv_put_u8(buf,  at, 0x13u, 1u);
	at = tlv_put_u32(buf, at, 0x15u, 0x4b4e454cu);
	if (!wlfw_rpc("IND_REGISTER", 0x0020u, buf, at, &r, &e)) goto out;

	/* 2. HOST_CAP (0x0034): SDM660 Mi A2 8-bit quirk */
	at = 0;
	at = tlv_put_u8(buf, at, 0x10u, 0u);
	if (!wlfw_rpc("HOST_CAP(8bit)", 0x0034u, buf, at, &r, &e) && e != 94u) goto out;

	/* 3. MSA_INFO (0x002D) */
	vm_offset_t msa_va = ml_io_map_unmappable(WLAN_MSA_PHYS, WLAN_MSA_SIZE, VM_WIMG_WCOMB);
	if (msa_va) {
		io_zero(msa_va, WLAN_MSA_SIZE);
		dsb();
		ml_io_unmap(msa_va, WLAN_MSA_SIZE);
	}
	at = 0;
	at = tlv_put_u64(buf, at, 0x01u, WLAN_MSA_PHYS);
	at = tlv_put_u32(buf, at, 0x02u, WLAN_MSA_SIZE);
	if (!wlfw_rpc("MSA_INFO", 0x002du, buf, at, &r, &e)) goto out;

	uint16_t msz = 0;
	const uint8_t *mr = qmi_find_tlv(g_wlfw_resp, g_wlfw_resp_len, 0x03u, &msz);
	if (!mr || msz < 1u) {
		hakios_tl("wcn3990: 5: MSA_INFO missing TLV 0x03 (resp_len=%u)\n", g_wlfw_resp_len);
		goto out;
	}
	sleep_ms(20);
	uint8_t cnt = mr[0];
	hakios_tl("wcn3990: 5: MSA_INFO returned %u region(s) (tlv=%u bytes)\n", cnt, msz);
	g_msa_reg_cnt = 0;
	for (uint8_t i = 0; i < cnt && i < 4u && (uint32_t)(1u + (i + 1u) * 13u) <= msz; i++) {
		const uint8_t *re = mr + 1u + i * 13u;
		uint64_t raddr = (uint64_t)rd_le32(re) | ((uint64_t)rd_le32(re + 4) << 32);
		uint32_t rsize = rd_le32(re + 8);
		uint8_t  rsec  = re[12];
		hakios_tl("wcn3990: 5:   MSA region[%u]: addr=%#llx size=%#x sec=%u\n", i, raddr, rsize, rsec);
		if (raddr >= WLAN_MSA_PHYS && raddr + rsize <= WLAN_MSA_PHYS + WLAN_MSA_SIZE) {
			uint32_t dst_mask = OWNER_MSS | OWNER_WLAN | (rsec ? 0u : OWNER_WLAN_CE);
			g_msa_regs[g_msa_reg_cnt].addr = raddr;
			g_msa_regs[g_msa_reg_cnt].size = rsize;
			g_msa_regs[g_msa_reg_cnt].owner = OWNER_HLOS;
			if (!scm_xfer_owner(raddr, rsize, &g_msa_regs[g_msa_reg_cnt].owner, dst_mask, "wlan-msa")) {
				goto out;
			}
			g_msa_reg_cnt++;
		}
	}

	/* 4. MSA_READY (0x002E) */
	if (!wlfw_rpc("MSA_READY", 0x002eu, NULL, 0u, &r, &e)) goto out;

	/* 5. CAP (0x0024) */
	if (wlfw_rpc("CAP", 0x0024u, NULL, 0u, &r, &e)) {
		uint16_t sz = 0;
		const uint8_t *v;
		if ((v = qmi_find_tlv(g_wlfw_resp, g_wlfw_resp_len, 0x10u, &sz)) && sz >= 8u) {
			hakios_tl("wcn3990: 5:   chip_id=%#x chip_family=%#x\n", rd_le32(v), rd_le32(v + 4));
		}
		if ((v = qmi_find_tlv(g_wlfw_resp, g_wlfw_resp_len, 0x12u, &sz)) && sz >= 4u) {
			hakios_tl("wcn3990: 5:   soc_id=%#x\n", rd_le32(v));
		}
		if ((v = qmi_find_tlv(g_wlfw_resp, g_wlfw_resp_len, 0x13u, &sz)) && sz >= 4u) {
			hakios_tl("wcn3990: 5:   fw_version=%#x ts=\"%.*s\"\n",
			    rd_le32(v), (int)(sz > 4u ? (sz - 4u < 32u ? sz - 4u : 32u) : 0u), (const char *)(v + 4));
		}
		if ((v = qmi_find_tlv(g_wlfw_resp, g_wlfw_resp_len, 0x14u, &sz)) && sz > 0u) {
			hakios_tl("wcn3990: 5:   fw_build_id=\"%.*s\"\n", (int)(sz < 64u ? sz : 64u), (const char *)v);
		}
	}

	/* 6. BDF_DOWNLOAD (0x0025) */
	uint64_t bdf_sz = 0;
	const uint8_t *bdf = hakios_image_file("fw", "bdwlan.bin", &bdf_sz, NULL);
	if (bdf && bdf_sz > 0 && bdf_sz <= 0x40000u) {
		uint8_t *cbuf = kalloc_data(1200u, Z_WAITOK);
		if (cbuf) {
			uint32_t seg = 0;
			bool bdf_ok = true;
			for (uint32_t off = 0; off < (uint32_t)bdf_sz; off += 1024u, seg++) {
				uint32_t clen = ((uint32_t)bdf_sz - off > 1024u) ? 1024u : ((uint32_t)bdf_sz - off);
				bool last = (off + clen >= (uint32_t)bdf_sz);
				at = 0;
				at = tlv_put_u8(cbuf,  at, 0x01u, 1u);
				at = tlv_put_u32(cbuf, at, 0x10u, 0u);
				at = tlv_put_u32(cbuf, at, 0x11u, (uint32_t)bdf_sz);
				at = tlv_put_u32(cbuf, at, 0x12u, seg);
				cbuf[at++] = 0x13u;
				uint16_t tlen = (uint16_t)(2u + clen);
				cbuf[at++] = (uint8_t)tlen; cbuf[at++] = (uint8_t)(tlen >> 8);
				cbuf[at++] = (uint8_t)clen; cbuf[at++] = (uint8_t)(clen >> 8);
				memcpy(cbuf + at, bdf + off, clen);
				at += clen;
				at = tlv_put_u8(cbuf,  at, 0x14u, last ? 1u : 0u);
				if (!wlfw_rpc(last ? "BDF_DL(last)" : "BDF_DL", 0x0025u, cbuf, at, &r, &e)) {
					if (!(last && e == 1u)) {
						bdf_ok = false;
						break;
					}
				}
			}
			kfree_data(cbuf, 1200u);
			hakios_tl("wcn3990: 5: BDF download %s (%u segs, %llu bytes)\n",
			    bdf_ok ? "SUCCEEDED" : "FAILED", seg, bdf_sz);
			if (!bdf_ok) goto out;
		}
	}

	/* 7. CAL_REPORT (0x0026) */
	at = 0;
	at = tlv_put_u8(buf, at, 0x01u, 0u);
	if (!wlfw_rpc("CAL_REPORT", 0x0026u, buf, at, &r, &e)) goto out;

	/* 8. Wait up to 3s for FW_READY_IND (0x0021) */
	for (int ms = 0; ms < 3000 && !g_wlfw_fw_ready_ind; ms += 5) {
		for (int p = 0; p < 16 && mg_rx_avail() >= 8u; p++) mg_pump();
		sleep_ms(5);
	}
	hakios_tl("wcn3990: 5: WLFW status: fw_ready_ind=%u msa_ready_ind=%u\n",
	    g_wlfw_fw_ready_ind, g_wlfw_msa_ready_ind);
	if (!g_wlfw_fw_ready_ind) goto out;

	if (leave_for_ath10k) {
		ok = true;
		goto out;
	}

	/* Standalone Step 5 test: enter MISSION, read CE regs, turn OFF */
	if (wlfw_send_cfg_and_mode(true)) {
		vm_offset_t ce_va = ml_io_map_unmappable(WCN3990_SNOC_PHYS + WCN3990_CE_BASE_OFF, 0x10000u, VM_WIMG_IO);
		if (ce_va) {
			hakios_tl("wcn3990: 5: SNOC LIVE REGS @ 0x18a40000: CE0..3_ctrl1=%#x,%#x,%#x,%#x wrap=%#x\n",
			    rd(ce_va + 0x0018u), rd(ce_va + 0x1018u), rd(ce_va + 0x2018u), rd(ce_va + 0x3018u),
			    rd(ce_va + 0xc000u));
			ml_io_unmap(ce_va, 0x10000u);
		}
		wlfw_send_cfg_and_mode(false);
		ok = true;
	}
out:
	kfree_data(buf, 1024u);
	(void)tlv_put_u16;
	return ok;
}

static void
step_6_ath10k(void)
{
	/* Start background GLINK/QRTR pump thread so MPSS services stay alive */
	if (!g_glink_bg_run) {
		thread_t th = THREAD_NULL;
		g_glink_bg_run = true;
		if (kernel_thread_start(mpss_glink_bg_thread, NULL, &th) == KERN_SUCCESS) {
			thread_set_thread_name(th, "mpss-glink");
			thread_deallocate(th);
		}
	}
	hakios_tl("wcn3990: 6: starting Linux ath10k on WCN3990 SNOC...\n");
	int err = hakios_lx_start();
	hakios_tl("wcn3990: 6: hakios_lx_start returned %d\n", err);
	uint32_t watch = 0;
	if (PE_parse_boot_argn("wifi_watch", &watch, sizeof(watch)) && watch > 0) {
		hakios_tl("wcn3990: 6: watching MPSS + WCN3990 for %u s (diag_rx=%u)...\n", watch, g_diag_rx_pkts);
		for (uint32_t s = 0; s < watch; s++) {
			sleep_ms(1000);
			hakios_tl("wcn3990: 6: watch t=%us (diag_rx=%u)\n", s + 1u, g_diag_rx_pkts);
			if (s + 1u == 22u && watch >= 28u) {
				struct hakios_sta_scan sc;
				bzero(&sc, sizeof(sc));
				hakios_tl("wcn3990: 6: triggering delayed live scan at t=22s...\n");
				hakios_sta_ask_scan(&sc);
			}
		}
		mpss_dump_smem_diag("watch-end");
	}
}

static void
wcn3990_join_given(void)
{
	uint64_t size = 0;
	uint32_t given = 1;
	if (!hakios_image_file("fw", "network", &size, NULL)) {
		hakios_tl("wcn3990: no fw/network given; radio ready for iOS Settings -> Wi-Fi\n");
		return;
	}
	if (PE_parse_boot_argn("wifi_file", &given, sizeof(given)) && given == 0) {
		return;
	}
	static struct hakios_sta_join what;
	unsigned nlen = sizeof(what.ssid), plen = sizeof(what.passphrase);
	bzero(&what, sizeof(what));
	if (!hakios_wifi_network(what.ssid, &nlen, what.passphrase, &plen)) {
		return;
	}
	what.ssid_length = (uint8_t)nlen;
	what.passphrase_length = (uint8_t)plen;
	what.security = HAKIOS_STA_WPA2_PSK;
	(void)hakios_sta_ask_join_standing(&what);
	bzero(&what, sizeof(what));
}

static void
wcn3990_async_boot(__unused void *arg, __unused wait_result_t wr_res)
{
	step_1_survey();
	if (step_2_rails() && step_3_mba_boot(true) && step_4_mpss_boot(true) && step_5_wlfw_handshake(true)) {
		step_6_ath10k();
		wcn3990_join_given();
	}
	g_async_running = false;
}

void
hakios_wifi_init(void)
{
	uint32_t steps = 0;
	if (!PE_parse_boot_argn("wifi", &steps, sizeof(steps)) || steps == 0) {
		return;
	}
	/* Standard iOS boot (wifi=1 without wifi_step=): attach en0 early & boot WCN3990 asynchronously */
	uint32_t step_only = 0;
	PE_parse_boot_argn("wifi_step", &step_only, sizeof(step_only));
	if (steps == 1u && step_only == 0u) {
		hakios_tl("wcn3990: wifi=1 full iOS mode: preparing DMA pool & early en0, booting WCN3990 async\n");
		(void)hakios_lx_prepare();
		hakios_lx_net_early();
		thread_t th = THREAD_NULL;
		g_async_running = true;
		if (kernel_thread_start(wcn3990_async_boot, NULL, &th) == KERN_SUCCESS) {
			thread_set_thread_name(th, "wcn3990-boot");
			thread_deallocate(th);
		} else {
			g_async_running = false;
		}
		return;
	}
	if (step_only != 0u) {
		steps = step_only;
	}
	uint32_t keep = 0;
	PE_parse_boot_argn("wifi_keep", &keep, sizeof(keep));
	hakios_tl("wcn3990: starting SDM660 WCN3990 bring-up (steps 1..%u)\n", steps);
	if (steps >= 6u) {
		(void)hakios_lx_prepare();
	}
	step_1_survey();
	if (steps >= 2u) {
		if (!step_2_rails()) return;
	}
	if (steps >= 3u) {
		if (!step_3_mba_boot(keep != 0 || steps >= 4u)) return;
	}
	if (steps >= 4u) {
		uint32_t do_stop = 0;
		PE_parse_boot_argn("wifi_stop", &do_stop, sizeof(do_stop));
		if (!step_4_mpss_boot(do_stop == 0 || steps >= 5u)) return;
	}
	if (steps >= 5u) {
		if (!step_5_wlfw_handshake(steps >= 6u)) return;
	}
	if (steps >= 6u) {
		step_6_ath10k();
	}
}
