/*
 * Adreno 512 GPU driver for Qualcomm SDM660 (Xiaomi Mi A2, jasmine-sprout).
 *
 * Implements step-by-step bring-up (adreno=N) and the HakiosGPU backend interface
 * (gpu=1 or adreno_keep=1) for Mesa Gallium freedreno (libOSMesa.8.dylib).
 *
 * Hardware map (from jasmine_sprout.dtb and Linux gpucc-sdm660 / gcc-sdm660 / a5xx_gpu):
 *   GCC    0x00100000 (size 0x80000)
 *   QFPROM 0x00780000 (size 0x8000)
 *   GPU    0x05000000 (size 0x40000) - Adreno 512 (chipid 0x05010200, GMEM 272 KB)
 *   SMMU   0x05040000 (size 0x10000) - qcom,sdm630-smmu-v2 (stream 0, context 0)
 *   GPUCC  0x05065000 (size 0x10000) - qcom,gpucc-sdm660 (CX/GX GDSCs, GFX3D RCG)
 *   ZAP    0xfed00000 (reserved 10 MB, PAS ID 13, a512_zap.mdt + a512_zap.b02)
 */
#include <kern/clock.h>
#include <kern/kalloc.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/hakios.input.h>
#include <sys/systm.h>
#include <vm/vm_kern.h>

extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern vm_offset_t ml_io_map_wcomb(vm_offset_t phys_addr, vm_size_t size);
extern uint64_t kvtophys(vm_offset_t addr);
extern const uint8_t *hakios_image_file(const char *dir, const char *name, uint64_t *size, int *disk_out);
extern void hakios_tl(const char *format, ...) __printflike(1, 2);
extern void HakiosGPUStart(void);
extern void HakiosGPUStop(void);

uint32_t gpu_log = 0;

/* ---- MMIO blocks ---- */
struct reg_block {
	const char *name;
	uint64_t phys;
	uint32_t size;
	vm_offset_t base;
};

static struct reg_block gcc    = { "gcc",    0x00100000ULL, 0x80000, 0 };
static struct reg_block qfprom = { "qfprom", 0x00780000ULL, 0x08000, 0 };
static struct reg_block gpu    = { "gpu",    0x05000000ULL, 0x40000, 0 };
static struct reg_block smmu   = { "smmu",   0x05040000ULL, 0x10000, 0 };
static struct reg_block gpucc  = { "gpucc",  0x05065000ULL, 0x10000, 0 };

static bool
map_block(struct reg_block *b)
{
	if (b->base == 0) {
		b->base = ml_io_map((vm_offset_t)b->phys, b->size);
	}
	return b->base != 0;
}

static inline uint32_t
rd(vm_offset_t addr)
{
	uint32_t v = *(volatile uint32_t *)addr;
	__asm__ volatile ("dsb ld" ::: "memory");
	return v;
}

static inline void
wr(vm_offset_t addr, uint32_t val)
{
	*(volatile uint32_t *)addr = val;
	__asm__ volatile ("dsb st" ::: "memory");
}

static inline void
settle(void)
{
	__asm__ volatile ("dsb sy" ::: "memory");
}

static void
to_memory(vm_offset_t start, vm_size_t size)
{
	if (start == 0 || size == 0) {
		settle();
		return;
	}
	for (vm_offset_t line = start & ~(vm_offset_t)63; line < start + size; line += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (line) : "memory");
	}
	settle();
}

static void
sleep_us(uint32_t us)
{
	delay_for_interval(us, NSEC_PER_USEC);
}

static bool
wait_bits(struct reg_block *b, uint32_t off, uint32_t mask, uint32_t want, uint32_t timeout_ms)
{
	uint32_t loops = timeout_ms * 10;
	for (uint32_t i = 0; i <= loops; i++) {
		if ((rd(b->base + off) & mask) == want) {
			return true;
		}
		sleep_us(100);
	}
	return false;
}

/* ---- GCC and GPUCC offsets (SDM660) ---- */
#define GCC_GPU_CFG_AHB_CBCR        0x71004u
#define GCC_GPU_BIMC_GFX_CBCR       0x71010u
#define GCC_BIMC_GFX_CBCR           0x7106cu
#define GCC_GPU_GPLL0_ENA_VOTE      0x5200cu /* bit 4 = gpll0, bit 3 = gpll0_div */

#define QFPROM_GPU_SPEED_BIN        0x041a0u

#define GPUCC_PLL0_MODE             0x0000u
#define GPUCC_PLL1_MODE             0x0040u
#define GPUCC_GX_CLAMP_IO_CTRL      0x0130u
#define GPUCC_CX_BCR                0x1000u
#define GPUCC_CX_GDSCR              0x1004u
#define GPUCC_CX_HW_CTRL            0x1008u
#define GPUCC_CXO_CBCR              0x1020u
#define GPUCC_RBCPR_CMD_RCGR        0x1030u
#define GPUCC_RBCPR_CFG_RCGR        0x1034u
#define GPUCC_RBCPR_CBCR            0x1054u
#define GPUCC_GFX3D_CMD_RCGR        0x1070u
#define GPUCC_GFX3D_CFG_RCGR        0x1074u
#define GPUCC_GX_BCR                0x1090u
#define GPUCC_GX_GDSCR              0x1094u
#define GPUCC_GFX3D_CBCR            0x1098u
#define GPUCC_RBBMTIMER_CMD_RCGR    0x10b0u
#define GPUCC_RBBMTIMER_CFG_RCGR    0x10b4u
#define GPUCC_RBBMTIMER_CBCR        0x10d0u

#define GDSC_SW_COLLAPSE            (1u << 0)
#define GDSC_POWER_ON               (1u << 31)
#define CBCR_CLK_ENABLE             (1u << 0)
#define CBCR_CLK_OFF                (1u << 31)

/* ---- Adreno 512 registers (word-addressed, *4 for byte offset) ---- */
#define GPU_CHIP_ID                 0x05010200ULL
#define GPU_GMEM_BASE               0x00100000ULL
#define GPU_GMEM_SIZE               (256u * 1024u + 16u * 1024u) /* 272 KB */
#define GPU_HIGHEST_BANK_BIT        14u
#define GPU_UCHE_TRAP_BASE          0x0001ffffffff0000ULL
#define GPU_REG(w)                  (4u * (w))

#define A5XX_RBBM_INT_CLEAR_CMD             GPU_REG(0x0037)
#define A5XX_RBBM_INT_0_MASK                GPU_REG(0x0038)
#define A5XX_RBBM_SW_RESET_CMD              GPU_REG(0x0043)
#define A5XX_RBBM_CLOCK_CNTL                GPU_REG(0x0067)
#define A5XX_RBBM_AHB_CNTL0                 GPU_REG(0x0093)
#define A5XX_RBBM_AHB_CNTL1                 GPU_REG(0x0094)
#define A5XX_RBBM_AHB_CNTL2                 GPU_REG(0x0095)
#define A5XX_RBBM_INTERFACE_HANG_INT_CNTL   GPU_REG(0x002f)
#define A5XX_RBBM_PERFCTR_CNTL              GPU_REG(0x0464)
#define A5XX_RBBM_PERFCTR_RBBM_SEL_0        GPU_REG(0x046b)
#define A5XX_RBBM_PERFCTR_GPU_BUSY_MASKED   GPU_REG(0x046f)
#define A5XX_RBBM_ALWAYSON_COUNTER_LO       GPU_REG(0x04d2)
#define A5XX_RBBM_ALWAYSON_COUNTER_HI       GPU_REG(0x04d3)
#define A5XX_RBBM_INT_0_STATUS              GPU_REG(0x04e1)
#define A5XX_RBBM_STATUS                    GPU_REG(0x04f5)
#define A5XX_RBBM_STATUS3                   GPU_REG(0x0530)
#define A5XX_RBBM_ISDB_CNT                  GPU_REG(0x0533)
#define A5XX_RBBM_SECVID_TRUST_CNTL         GPU_REG(0xf400)
#define A5XX_RBBM_SECVID_TSB_TRUSTED_BASE   GPU_REG(0xf800)
#define A5XX_RBBM_SECVID_TSB_TRUSTED_SIZE   GPU_REG(0xf802)
#define A5XX_RBBM_SECVID_TSB_CNTL           GPU_REG(0xf803)
#define A5XX_RBBM_SECVID_TSB_ADDR_MODE_CNTL GPU_REG(0xf810)

#define A5XX_VBIF_GATE_OFF_WRREQ_EN         GPU_REG(0x302a)
#define A5XX_VBIF_ROUND_ROBIN_QOS_ARB       GPU_REG(0x3049)
#define A5XX_VBIF_XIN_HALT_CTRL0            GPU_REG(0x3080)
#define A5XX_VBIF_XIN_HALT_CTRL1            GPU_REG(0x3081)

#define A5XX_CP_RB_BASE                     GPU_REG(0x0800)
#define A5XX_CP_RB_CNTL                     GPU_REG(0x0802)
#define A5XX_CP_RB_RPTR_ADDR                GPU_REG(0x0804)
#define A5XX_CP_RB_RPTR                     GPU_REG(0x0806)
#define A5XX_CP_RB_WPTR                     GPU_REG(0x0807)
#define A5XX_CP_ROQ_THRESHOLDS_1            GPU_REG(0x081f)
#define A5XX_CP_ROQ_THRESHOLDS_2            GPU_REG(0x0820)
#define A5XX_CP_MEQ_THRESHOLDS              GPU_REG(0x0825)
#define A5XX_CP_MERCIU_SIZE                 GPU_REG(0x0826)
#define A5XX_CP_PFP_ME_CNTL                 GPU_REG(0x0832)
#define A5XX_CP_CHICKEN_DBG                 GPU_REG(0x0833)
#define A5XX_CP_PFP_INSTR_BASE              GPU_REG(0x0835)
#define A5XX_CP_ME_INSTR_BASE               GPU_REG(0x0838)
#define A5XX_CP_ADDR_MODE_CNTL              GPU_REG(0x0860)
#define A5XX_CP_PROTECT(i)                  GPU_REG(0x0880 + (i))
#define A5XX_CP_PROTECT_CNTL                GPU_REG(0x08a0)
#define A5XX_CP_INTERRUPT_STATUS            GPU_REG(0x0b18)
#define A5XX_CP_HW_FAULT                    GPU_REG(0x0b1a)
#define A5XX_CP_PROTECT_STATUS              GPU_REG(0x0b1c)
#define A5XX_CP_IB1_BASE                    GPU_REG(0x0b1f)
#define A5XX_CP_IB1_BUFSZ                   GPU_REG(0x0b21)
#define A5XX_CP_IB2_BASE                    GPU_REG(0x0b22)
#define A5XX_CP_IB2_BUFSZ                   GPU_REG(0x0b24)
#define A5XX_CP_SCRATCH_REG2_WORD           0x0b7au
#define A5XX_CP_PERFCTR_CP_SEL_0            GPU_REG(0x0bb0)

#define A5XX_VSC_ADDR_MODE_CNTL             GPU_REG(0x0bc1)
#define A5XX_GRAS_ADDR_MODE_CNTL            GPU_REG(0x0c81)
#define A5XX_RB_DBG_ECO_CNTL                GPU_REG(0x0cc4)
#define A5XX_RB_ADDR_MODE_CNTL              GPU_REG(0x0cc5)
#define A5XX_RB_MODE_CNTL                   GPU_REG(0x0cc6)
#define A5XX_PC_DBG_ECO_CNTL                GPU_REG(0x0d00)
#define A5XX_PC_ADDR_MODE_CNTL              GPU_REG(0x0d01)
#define A5XX_HLSQ_DBG_ECO_CNTL              GPU_REG(0x0e04)
#define A5XX_HLSQ_ADDR_MODE_CNTL            GPU_REG(0x0e05)
#define A5XX_VFD_ADDR_MODE_CNTL             GPU_REG(0x0e41)
#define A5XX_VPC_DBG_ECO_CNTL               GPU_REG(0x0e60)
#define A5XX_VPC_ADDR_MODE_CNTL             GPU_REG(0x0e61)
#define A5XX_UCHE_ADDR_MODE_CNTL            GPU_REG(0x0e80)
#define A5XX_UCHE_MODE_CNTL                 GPU_REG(0x0e81)
#define A5XX_UCHE_WRITE_THRU_BASE           GPU_REG(0x0e87)
#define A5XX_UCHE_TRAP_BASE                 GPU_REG(0x0e89)
#define A5XX_UCHE_GMEM_RANGE_MIN            GPU_REG(0x0e8b)
#define A5XX_UCHE_GMEM_RANGE_MAX            GPU_REG(0x0e8d)
#define A5XX_UCHE_DBG_ECO_CNTL_2            GPU_REG(0x0e8f)
#define A5XX_UCHE_CACHE_WAYS                GPU_REG(0x0e96)
#define A5XX_SP_ADDR_MODE_CNTL              GPU_REG(0x0ec1)
#define A5XX_SP_PERFCTR_SP_SEL_0            GPU_REG(0x0ed0)
#define A5XX_TPL1_ADDR_MODE_CNTL            GPU_REG(0x0f01)
#define A5XX_TPL1_MODE_CNTL                 GPU_REG(0x0f02)

/* PM4 opcodes */
#define CP_WAIT_FOR_IDLE                    38u
#define CP_MEM_WRITE                        61u
#define CP_REG_TO_MEM                       62u
#define CP_INDIRECT_BUFFER_PFE              63u
#define CP_EVENT_WRITE                      70u
#define CP_ME_INIT                          72u
#define CP_SET_PROTECTED_MODE               95u
#define CP_SET_SECURE_MODE                  102u
#define CP_SET_RENDER_MODE                  108u
#define EVENT_CACHE_FLUSH_TS                4u
#define EVENT_CACHE_FLUSH_AND_INV_TS        20u

#define CP_RB_CNTL_VALUE                    (12u | (2u << 8) | (1u << 27))

static inline uint32_t
ilog2_u32(uint32_t v)
{
	uint32_t r = 0;
	while (v > 1) {
		v >>= 1;
		r++;
	}
	return r;
}

#define ADRENO_PROTECT_RW(reg, len) \
	((1u << 30) | (1u << 29) | ((ilog2_u32(len) & 0x1fu) << 24) | ((reg) & 0x1ffffu))

/* ---- ARM SMMU v2 (0x05040000) ---- */
#define SMMU_CR0                    0x000u
#define SMMU_IDR0                   0x020u
#define SMMU_IDR1                   0x024u
#define SMMU_IDR2                   0x028u
#define SMMU_SGFSR                  0x048u
#define SMMU_SMR(n)                 (0x800u + 4u * (n))
#define SMMU_S2CR(n)                (0xc00u + 4u * (n))
#define SMMU_CBAR(n)                (0x000u + 4u * (n)) /* page 1 */
#define SMMU_CBA2R(n)               (0x800u + 4u * (n)) /* page 1 */
#define SMMU_CB_SCTLR               0x000u
#define SMMU_CB_TCR2                0x010u
#define SMMU_CB_TTBR0               0x020u
#define SMMU_CB_TTBR1               0x028u
#define SMMU_CB_TCR                 0x030u
#define SMMU_CB_MAIR0               0x038u
#define SMMU_CB_MAIR1               0x03cu
#define SMMU_CB_FSR                 0x058u
#define SMMU_CB_FAR                 0x060u
#define SMMU_CB_FSYNR0              0x068u
#define SMMU_CB_TLBIASID            0x610u
#define SMMU_CB_TLBSYNC             0x7f0u
#define SMMU_CB_TLBSTATUS           0x7f4u

#define SMMU_SMR_VALID              (1u << 31)
#define SMMU_S2CR_FAULT             (2u << 16)
#define SMMU_CBAR_STAGE_1           ((1u << 16) | (3u << 8) | (0xfu << 12))
#define SMMU_CBA2R_64_BIT           1u
#define SMMU_SCTLR_ON               ((1u << 0) | (1u << 1) | (1u << 2) | (1u << 5) | (1u << 8) | (1u << 12))
#define SMMU_TCR_39_BITS            (25u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23))
#define SMMU_TCR2                   (1u | (1u << 4) | (7u << 15))
#define SMMU_MAIR0                  0xf404ff44u
#define SMMU_FSR_ALL                0xc00001feu

#define PTE_TABLE                   3ULL
#define PTE_PAGE                    3ULL
#define PTE_CACHED                  (1ULL << 2)
#define PTE_UNPRIVILEGED            (1ULL << 6)
#define PTE_READ_ONLY               (1ULL << 7)
#define PTE_SHARED                  (2ULL << 8)
#define PTE_ACCESSED                (1ULL << 10)
#define PTE_NOT_GLOBAL              (1ULL << 11)
#define PTE_ADDRESS                 0x0000fffffffff000ULL
/* Match hakios.adreno.c: GPU SMMU pages use uncached MAIR0 attr 0 to match kIOMapWriteCombineCache buffers. */
#define PTE_CORE                    (PTE_UNPRIVILEGED | PTE_SHARED | PTE_ACCESSED | PTE_NOT_GLOBAL)

#define SPACE_TABLES                1024u

struct gpu_space {
	uint32_t context;
	uint32_t table_count;
	uint64_t *root;
	struct {
		uint64_t phys;
		uint64_t *table;
		bool changed;
	} tables[SPACE_TABLES];
	uint64_t *last_entry;
	uint64_t *last_table;
	uint32_t last_changed;
};

struct gpu_block {
	uint64_t address;
	uint32_t size;
	vm_offset_t memory;
};

/* GPU virtual address map */
#define CORE_RING_ADDRESS           0x01000000ULL
#define CORE_RING_SIZE              32768u
#define RING_WORDS                  (CORE_RING_SIZE / 4u)
#define CORE_PM4_ADDRESS            0x01010000ULL
#define CORE_PFP_ADDRESS            0x01020000ULL
#define CORE_SCRATCH_ADDRESS        0x01030000ULL
#define GPU_USER_BASE               0x02000000ULL
#define GPU_USER_SIZE               0x7e000000ULL

#define GPU_TEST_AT                 0x000u
#define GPU_FENCE_AT                0x040u
#define GPU_TIMES_AT                0x100u
#define GPU_TIMES                   64u

/* TrustZone SCM definitions */
#define SCM_FAST                    (1ULL << 31)
#define SCM_64                      (1ULL << 30)
#define SCM_SIP                     (2ULL << 24)
#define SCM_CALL(s, c)              (((uint64_t)(s) << 8) | (c))
#define SCM_IS_CALL_AVAILABLE       SCM_CALL(6, 1)
#define SCM_PAS_INIT_IMAGE          SCM_CALL(2, 1)
#define SCM_PAS_MEM_SETUP           SCM_CALL(2, 2)
#define SCM_PAS_AUTH_AND_RESET      SCM_CALL(2, 5)
#define SCM_PAS_SHUTDOWN            SCM_CALL(2, 6)
#define SCM_PAS_IS_SUPPORTED        SCM_CALL(2, 7)
#define SCM_ONE_VALUE               1ULL
#define SCM_VALUE_AND_BUFFER        (2ULL | (2ULL << 6))
#define SCM_THREE_VALUES            3ULL
#define SCM_INTERRUPTED             1ULL
#define PAS_GPU                     13u
#define ZAP_MEMORY_PHYS             0xfed00000ULL
#define ZAP_MEMORY_SIZE             0x2000u

/* Driver state */
static uint32_t smmu_page = 4096;
static uint32_t smmu_pages = 8;
static uint32_t smmu_cbs = 5;
static uint32_t smmu_smrs = 0;
static struct gpu_space core_space = { .context = 0 };
static struct gpu_block core_ring, core_pm4, core_pfp, core_scratch;
static uint32_t ring_at = 0, ring_sent = 0;
static uint32_t gpu_fence = 0, gpu_timed = 0, gpu_timed_count = 0;
static uint64_t gpu_ticks = 0;
static uint32_t gpu_timed_by[7];
static uint32_t speed_bin = 0;
static uint32_t core_khz = 300000;
static uint64_t scm_how = SCM_FAST | SCM_64 | SCM_SIP;
static bool cx_on = false, gx_on = false, smmu_on = false, core_runs = false, zap_loaded = false, gpu_kept = false;

static struct {
	uint64_t start, size;
} gpu_free[512];
static unsigned gpu_free_count = 0;

/* ---- GPU register helpers ---- */
static inline void
gpu_wr(uint32_t off, uint32_t val)
{
	wr(gpu.base + off, val);
}

static inline uint32_t
gpu_rd(uint32_t off)
{
	return rd(gpu.base + off);
}

static inline void
gpu_wr64(uint32_t off, uint64_t val)
{
	wr(gpu.base + off, (uint32_t)val);
	wr(gpu.base + off + 4, (uint32_t)(val >> 32));
}

static inline void
gpu_rmw(uint32_t off, uint32_t clear_mask, uint32_t set_mask)
{
	uint32_t v = gpu_rd(off);
	gpu_wr(off, (v & ~clear_mask) | set_mask);
}

/* ---- SMMU page tables ---- */
static uint64_t *
space_new_table(struct gpu_space *space)
{
	static vm_offset_t spare;
	static unsigned spare_left;
	uint64_t *table;

	if (space->table_count == SPACE_TABLES) {
		return NULL;
	}
	if (spare_left == 0) {
		if (kmem_alloc(kernel_map, &spare, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			return NULL;
		}
		spare_left = PAGE_SIZE / 4096;
	}
	table = (uint64_t *)(spare + PAGE_SIZE - 4096 * spare_left--);
	space->tables[space->table_count].phys = kvtophys((vm_offset_t)table);
	space->tables[space->table_count++].table = table;
	return table;
}

static void
space_changed(struct gpu_space *space, const uint64_t *entry)
{
	if (space->table_count > 0 &&
	    (uintptr_t)entry - (uintptr_t)space->tables[space->last_changed].table < 4096) {
		space->tables[space->last_changed].changed = true;
		return;
	}
	for (uint32_t i = space->table_count; i-- > 0;) {
		if ((uintptr_t)entry - (uintptr_t)space->tables[i].table < 4096) {
			space->tables[i].changed = true;
			space->last_changed = i;
			return;
		}
	}
}

static void
space_commit(struct gpu_space *space)
{
	for (uint32_t i = 0; i < space->table_count; i++) {
		if (space->tables[i].changed) {
			to_memory((vm_offset_t)space->tables[i].table, 4096);
			space->tables[i].changed = false;
		}
	}
}

static uint64_t *
space_next(struct gpu_space *space, uint64_t *entry)
{
	if (*entry & 1ULL) {
		for (uint32_t i = 0; i < space->table_count; i++) {
			if (space->tables[i].phys == (*entry & PTE_ADDRESS)) {
				return space->tables[i].table;
			}
		}
		return NULL;
	}
	uint64_t *table = space_new_table(space);
	if (table != NULL) {
		*entry = kvtophys((vm_offset_t)table) | PTE_TABLE;
		space_changed(space, entry);
	}
	return table;
}

static bool
space_map(struct gpu_space *space, uint64_t address, uint64_t phys, uint64_t attr)
{
	if ((address >> 39) != 0) {
		return false;
	}
	if (space->root == NULL && (space->root = space_new_table(space)) == NULL) {
		return false;
	}
	uint64_t *l2 = space_next(space, &space->root[(address >> 30) & 0x1ff]);
	if (l2 == NULL) {
		return false;
	}
	uint64_t *l3;
	if (space->last_entry == &l2[(address >> 21) & 0x1ff]) {
		l3 = space->last_table;
	} else {
		l3 = space_next(space, &l2[(address >> 21) & 0x1ff]);
		space->last_entry = &l2[(address >> 21) & 0x1ff];
		space->last_table = l3;
	}
	if (l3 == NULL) {
		space->last_entry = NULL;
		return false;
	}
	l3[(address >> 12) & 0x1ff] = (phys == 0 && attr == 0) ? 0ULL : (phys | attr | PTE_PAGE);
	space_changed(space, l3);
	return true;
}

static bool
block_new(struct gpu_space *space, struct gpu_block *b, uint64_t address, uint32_t size, uint64_t attr)
{
	b->address = address;
	b->size = (size + 4095u) & ~4095u;
	if (kmem_alloc(kernel_map, &b->memory, round_page(b->size), KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return false;
	}
	for (uint32_t off = 0; off < b->size; off += 4096) {
		if (!space_map(space, address + off, kvtophys(b->memory + off), attr)) {
			return false;
		}
	}
	to_memory(b->memory, b->size);
	return true;
}

static inline uint32_t
smmu_cb_off(uint32_t cb)
{
	return (smmu_pages + cb) * smmu_page;
}

static bool
space_faulted(struct gpu_space *space)
{
	uint32_t cb = smmu_cb_off(space->context);
	uint32_t fsr = rd(smmu.base + cb + SMMU_CB_FSR);
	if ((fsr & SMMU_FSR_ALL) == 0) {
		return false;
	}
	uint64_t far = ((uint64_t)rd(smmu.base + cb + SMMU_CB_FAR + 4) << 32) | rd(smmu.base + cb + SMMU_CB_FAR);
	hakios_tl("adreno512: SMMU fault cb%u fsr=%#x far=%#llx fsynr0=%#x\n",
	    space->context, fsr, far, rd(smmu.base + cb + SMMU_CB_FSYNR0));
	return true;
}

/* ---- TrustZone SMC ---- */
static int32_t
scm_call(uint64_t fn, uint64_t arginfo, uint64_t a0, uint64_t a1, uint64_t a2, uint64_t *ans)
{
	uint64_t session = 0;
	for (int i = 0; i < 100; i++) {
		register uint64_t x0 __asm__("x0") = (i == 0) ? fn : SCM_INTERRUPTED;
		register uint64_t x1 __asm__("x1") = arginfo;
		register uint64_t x2 __asm__("x2") = a0;
		register uint64_t x3 __asm__("x3") = a1;
		register uint64_t x4 __asm__("x4") = a2;
		register uint64_t x5 __asm__("x5") = 0;
		register uint64_t x6 __asm__("x6") = session;
		register uint64_t x7 __asm__("x7") = 0;
		__asm__ volatile ("smc #0"
		    : "+r" (x0), "+r" (x1), "+r" (x2), "+r" (x3), "+r" (x4), "+r" (x5), "+r" (x6), "+r" (x7)
		    :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
		session = x6;
		if (x0 != SCM_INTERRUPTED) {
			if (ans != NULL) {
				*ans = x1;
			}
			return (int32_t)x0;
		}
	}
	return -1;
}

/* ---- Ring buffer helpers ---- */
static inline uint32_t
odd_parity(uint32_t v)
{
	return (uint32_t)(1 ^ (__builtin_parity(v)));
}

static inline void
ring_put(uint32_t w)
{
	((volatile uint32_t *)core_ring.memory)[ring_at] = w;
	ring_at = (ring_at + 1u) % RING_WORDS;
}

static inline void
ring_pkt7(uint32_t opcode, uint32_t count)
{
	ring_put((7u << 28) | (count & 0x7fffu) | (odd_parity(count) << 15) |
	    ((opcode & 0x7fu) << 16) | (odd_parity(opcode) << 23));
}

static inline void
ring_pkt4(uint32_t reg_word, uint32_t count)
{
	ring_put((4u << 28) | (count & 0x7fu) | (odd_parity(count) << 7) |
	    ((reg_word & 0x3ffffu) << 8) | (odd_parity(reg_word) << 27));
}

static void
ring_send(void)
{
	if (ring_at >= ring_sent) {
		to_memory(core_ring.memory + 4u * ring_sent, 4u * (ring_at - ring_sent));
	} else {
		to_memory(core_ring.memory + 4u * ring_sent, 4u * (RING_WORDS - ring_sent));
		to_memory(core_ring.memory, 4u * ring_at);
	}
	ring_sent = ring_at;
	gpu_wr(A5XX_CP_RB_WPTR, ring_at);
}

static bool
ring_wait_idle(const char *what)
{
	uint32_t rptr = ~0u, status = ~0u;
	ring_send();
	for (int i = 0; i < 20000; i++) {
		rptr = gpu_rd(A5XX_CP_RB_RPTR);
		status = gpu_rd(A5XX_RBBM_STATUS);
		if (rptr == ring_at && (status & ~1u) == 0) {
			break;
		}
		sleep_us(100);
	}
	uint32_t fault = gpu_rd(A5XX_CP_HW_FAULT);
	if (rptr == ring_at && (status & ~1u) == 0 && fault == 0 && !space_faulted(&core_space)) {
		hakios_tl("adreno512: %s OK (rptr=%u status=%#x)\n", what, rptr, status);
		return true;
	}
	hakios_tl("adreno512: %s FAILED: rptr=%u/%u status=%#x int0=%#x fault=%#x cpint=%#x prot=%#x\n",
	    what, rptr, ring_at, status, gpu_rd(A5XX_RBBM_INT_0_STATUS), fault,
	    gpu_rd(A5XX_CP_INTERRUPT_STATUS), gpu_rd(A5XX_CP_PROTECT_STATUS));
	space_faulted(&core_space);
	return false;
}

/* ---- Step 1: Read-only GCC/GPUCC/QFPROM survey ---- */
static bool
step_1_survey(void)
{
	if (!map_block(&gcc) || !map_block(&qfprom) || !map_block(&gpucc) || !map_block(&smmu) || !map_block(&gpu)) {
		hakios_tl("adreno512: 1: failed to map MMIO blocks\n");
		return false;
	}
	uint32_t fuse = rd(qfprom.base + QFPROM_GPU_SPEED_BIN);
	speed_bin = (fuse >> 21) & 0xffu;
	hakios_tl("adreno512: 1: GCC ahb=%#x gpu_bimc=%#x bimc=%#x gpll0_vote=%#x | QFPROM=%#x bin=%u\n",
	    rd(gcc.base + GCC_GPU_CFG_AHB_CBCR), rd(gcc.base + GCC_GPU_BIMC_GFX_CBCR),
	    rd(gcc.base + GCC_BIMC_GFX_CBCR), rd(gcc.base + GCC_GPU_GPLL0_ENA_VOTE), fuse, speed_bin);
	hakios_tl("adreno512: 1: GPUCC cx_gdsc=%#x cx_hw=%#x gx_gdsc=%#x clamp=%#x cxo=%#x gfx3d_rcg=%#x/%#x gfx3d_cbcr=%#x rbbm=%#x rbcpr=%#x\n",
	    rd(gpucc.base + GPUCC_CX_GDSCR), rd(gpucc.base + GPUCC_CX_HW_CTRL),
	    rd(gpucc.base + GPUCC_GX_GDSCR), rd(gpucc.base + GPUCC_GX_CLAMP_IO_CTRL),
	    rd(gpucc.base + GPUCC_CXO_CBCR), rd(gpucc.base + GPUCC_GFX3D_CMD_RCGR),
	    rd(gpucc.base + GPUCC_GFX3D_CFG_RCGR), rd(gpucc.base + GPUCC_GFX3D_CBCR),
	    rd(gpucc.base + GPUCC_RBBMTIMER_CBCR), rd(gpucc.base + GPUCC_RBCPR_CBCR));
	return true;
}

/* ---- Step 2: Power & Clocks (GCC + GPUCC CX/GX GDSCs + GFX3D @ 300 MHz on GPLL0) ---- */
static bool
rcg_update(uint32_t cmd_off, uint32_t cfg_val)
{
	wr(gpucc.base + cmd_off + 4u, cfg_val);
	wr(gpucc.base + cmd_off, rd(gpucc.base + cmd_off) | 1u);
	return wait_bits(&gpucc, cmd_off, 1u, 0u, 20);
}

static bool
step_2_power_clocks(void)
{
	/* Enable GCC GPU clocks and GPLL0 votes */
	wr(gcc.base + GCC_GPU_CFG_AHB_CBCR, rd(gcc.base + GCC_GPU_CFG_AHB_CBCR) | CBCR_CLK_ENABLE);
	wr(gcc.base + GCC_BIMC_GFX_CBCR, rd(gcc.base + GCC_BIMC_GFX_CBCR) | CBCR_CLK_ENABLE);
	wr(gcc.base + GCC_GPU_BIMC_GFX_CBCR, rd(gcc.base + GCC_GPU_BIMC_GFX_CBCR) | CBCR_CLK_ENABLE);
	wr(gcc.base + GCC_GPU_GPLL0_ENA_VOTE, rd(gcc.base + GCC_GPU_GPLL0_ENA_VOTE) | (1u << 4) | (1u << 3));
	sleep_us(200);
	wait_bits(&gcc, GCC_GPU_CFG_AHB_CBCR, CBCR_CLK_OFF, 0, 50);
	wait_bits(&gcc, GCC_BIMC_GFX_CBCR, CBCR_CLK_OFF, 0, 50);
	wait_bits(&gcc, GCC_GPU_BIMC_GFX_CBCR, CBCR_CLK_OFF, 0, 50);

	/* Enable GPU CX GDSC */
	wr(gpucc.base + GPUCC_CX_GDSCR, rd(gpucc.base + GPUCC_CX_GDSCR) & ~GDSC_SW_COLLAPSE);
	if (!wait_bits(&gpucc, GPUCC_CX_GDSCR, GDSC_POWER_ON, GDSC_POWER_ON, 100)) {
		hakios_tl("adreno512: 2: CX GDSC did not power on (gdscr=%#x hw=%#x)\n",
		    rd(gpucc.base + GPUCC_CX_GDSCR), rd(gpucc.base + GPUCC_CX_HW_CTRL));
		return false;
	}
	cx_on = true;

	/* Enable GPUCC CXO, RBBMTIMER, RBCPR */
	wr(gpucc.base + GPUCC_CXO_CBCR, rd(gpucc.base + GPUCC_CXO_CBCR) | CBCR_CLK_ENABLE);
	wait_bits(&gpucc, GPUCC_CXO_CBCR, CBCR_CLK_OFF, 0, 50);

	rcg_update(GPUCC_RBBMTIMER_CMD_RCGR, 0u); /* XO 19.2 MHz */
	wr(gpucc.base + GPUCC_RBBMTIMER_CBCR, rd(gpucc.base + GPUCC_RBBMTIMER_CBCR) | CBCR_CLK_ENABLE);
	wait_bits(&gpucc, GPUCC_RBBMTIMER_CBCR, CBCR_CLK_OFF, 0, 50);

	rcg_update(GPUCC_RBCPR_CMD_RCGR, 0u); /* XO 19.2 MHz */
	wr(gpucc.base + GPUCC_RBCPR_CBCR, rd(gpucc.base + GPUCC_RBCPR_CBCR) | CBCR_CLK_ENABLE);
	wait_bits(&gpucc, GPUCC_RBCPR_CBCR, CBCR_CLK_OFF, 0, 50);

	/* Configure GFX3D RCG: GPLL0 (src=5, 600 MHz), hid_div=3->300MHz, 2->400MHz, 1->600MHz */
	uint32_t gpu_div = 2;
	PE_parse_boot_argn("gpu_div", &gpu_div, sizeof(gpu_div));
	if (gpu_div < 1 || gpu_div > 7) {
		gpu_div = 2;
	}
	if (!rcg_update(GPUCC_GFX3D_CMD_RCGR, (5u << 8) | gpu_div)) {
		hakios_tl("adreno512: 2: GFX3D RCG update timeout (%#x)\n", rd(gpucc.base + GPUCC_GFX3D_CMD_RCGR));
	}
	core_khz = (gpu_div == 1u) ? 600000u : (1200000u / (gpu_div + 1u));

	/* Enable GFX3D branch clock (cxcs) before GX GDSC power-up, matching Linux gdsc.c CLAMP_IO */
	wr(gpucc.base + GPUCC_GFX3D_CBCR, (rd(gpucc.base + GPUCC_GFX3D_CBCR) & ~2u) | CBCR_CLK_ENABLE);
	/* Power on GPU GX GDSC (SW_COLLAPSE=0, then clear CLAMP_IO) */
	wr(gpucc.base + GPUCC_GX_GDSCR, rd(gpucc.base + GPUCC_GX_GDSCR) & ~GDSC_SW_COLLAPSE);
	sleep_us(20);
	wr(gpucc.base + GPUCC_GX_CLAMP_IO_CTRL, rd(gpucc.base + GPUCC_GX_CLAMP_IO_CTRL) & ~1u);
	bool gx_ok = wait_bits(&gpucc, GPUCC_GX_GDSCR, GDSC_POWER_ON, GDSC_POWER_ON, 100);
	bool gfx_clk_ok = wait_bits(&gpucc, GPUCC_GFX3D_CBCR, CBCR_CLK_OFF, 0, 50);

	hakios_tl("adreno512: 2: CX=%#x GX=%#x(ok=%u) clamp=%#x gfx3d=%#x(ok=%u) rbbmtimer=%#x gcc_ahb=%#x bimc=%#x/%#x\n",
	    rd(gpucc.base + GPUCC_CX_GDSCR), rd(gpucc.base + GPUCC_GX_GDSCR), gx_ok,
	    rd(gpucc.base + GPUCC_GX_CLAMP_IO_CTRL), rd(gpucc.base + GPUCC_GFX3D_CBCR), gfx_clk_ok,
	    rd(gpucc.base + GPUCC_RBBMTIMER_CBCR), rd(gcc.base + GCC_GPU_CFG_AHB_CBCR),
	    rd(gcc.base + GCC_BIMC_GFX_CBCR), rd(gcc.base + GCC_GPU_BIMC_GFX_CBCR));
	if (!gx_ok || !gfx_clk_ok) {
		hakios_tl("adreno512: 2: GX power or GFX3D clock did not come up (may need PM660L S5 / RPM rail)\n");
		return false;
	}
	gx_on = true;
	return true;
}

/* ---- Step 3: Probe SMMU and first GPU registers ---- */
static bool
step_3_smmu_and_gpu_probe(void)
{
	uint32_t idr0 = rd(smmu.base + SMMU_IDR0);
	uint32_t idr1 = rd(smmu.base + SMMU_IDR1);
	uint32_t idr2 = rd(smmu.base + SMMU_IDR2);
	smmu_page = (idr1 & (1u << 31)) ? 65536u : 4096u;
	smmu_pages = 1u << (((idr1 >> 28) & 7u) + 1u);
	smmu_cbs = idr1 & 0xffu;
	smmu_smrs = idr0 & 0xffu;

	hakios_tl("adreno512: 3: SMMU idr0=%#x idr1=%#x idr2=%#x cr0=%#x page=%u pages=%u cbs=%u smrs=%u\n",
	    idr0, idr1, idr2, rd(smmu.base + SMMU_CR0), smmu_page, smmu_pages, smmu_cbs, smmu_smrs);
	hakios_tl("adreno512: 3: SMMU smr0=%#x s2cr0=%#x smr1=%#x s2cr1=%#x cb0_sctlr=%#x cbar0=%#x\n",
	    rd(smmu.base + SMMU_SMR(0)), rd(smmu.base + SMMU_S2CR(0)),
	    rd(smmu.base + SMMU_SMR(1)), rd(smmu.base + SMMU_S2CR(1)),
	    rd(smmu.base + smmu_cb_off(0) + SMMU_CB_SCTLR), rd(smmu.base + smmu_page + SMMU_CBAR(0)));

	uint32_t ao1 = gpu_rd(A5XX_RBBM_ALWAYSON_COUNTER_LO);
	sleep_us(200);
	uint32_t ao2 = gpu_rd(A5XX_RBBM_ALWAYSON_COUNTER_LO);
	hakios_tl("adreno512: 3: GPU rbbm_status=%#x status3=%#x alwayson=%#x->%#x (+%u) secvid_trust=%#x\n",
	    gpu_rd(A5XX_RBBM_STATUS), gpu_rd(A5XX_RBBM_STATUS3), ao1, ao2, ao2 - ao1,
	    gpu_rd(A5XX_RBBM_SECVID_TRUST_CNTL));
	return (ao2 != ao1);
}

/* ---- Step 4: TrustZone probe and firmware presence check ---- */
static bool
step_4_trustzone_and_fw(void)
{
	uint64_t ans = 0;
	scm_how = SCM_FAST | SCM_64 | SCM_SIP;
	if (scm_call(scm_how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE, SCM_SIP | SCM_IS_CALL_AVAILABLE, 0, 0, &ans) != 0 || ans != 1) {
		scm_how = SCM_FAST | SCM_SIP;
		if (scm_call(scm_how | SCM_IS_CALL_AVAILABLE, SCM_ONE_VALUE, SCM_SIP | SCM_IS_CALL_AVAILABLE, 0, 0, &ans) != 0 || ans != 1) {
			hakios_tl("adreno512: 4: TrustZone SCM unavailable\n");
			return false;
		}
	}
	uint64_t sup = 0;
	scm_call((scm_how & ~SCM_FAST) | SCM_PAS_IS_SUPPORTED, SCM_ONE_VALUE, PAS_GPU, 0, 0, &sup);

	uint64_t sz_pm4 = 0, sz_pfp = 0, sz_mdt = 0, sz_b02 = 0;
	int d1 = -1, d2 = -1, d3 = -1, d4 = -1;
	const uint8_t *pm4 = hakios_image_file("fw", "a530_pm4.fw", &sz_pm4, &d1);
	const uint8_t *pfp = hakios_image_file("fw", "a530_pfp.fw", &sz_pfp, &d2);
	const uint8_t *mdt = hakios_image_file("fw", "a512_zap.mdt", &sz_mdt, &d3);
	const uint8_t *b02 = hakios_image_file("fw", "a512_zap.b02", &sz_b02, &d4);

	hakios_tl("adreno512: 4: TZ ok (how=%#llx pas13_sup=%llu) fw: pm4=%llu pfp=%llu zap.mdt=%llu zap.b02=%llu\n",
	    scm_how, sup, sz_pm4, sz_pfp, sz_mdt, sz_b02);
	if (!pm4 || !pfp || !mdt || !b02) {
		hakios_tl("adreno512: 4: missing GPU firmware files in root.apfs /fw\n");
		return false;
	}
	return true;
}

/* ---- Step 5: SMMU context 0 and microcode/ring allocation ---- */
static bool
step_5_smmu_space(void)
{
	uint64_t sz_pm4 = 0, sz_pfp = 0;
	const uint8_t *pm4 = hakios_image_file("fw", "a530_pm4.fw", &sz_pm4, NULL);
	const uint8_t *pfp = hakios_image_file("fw", "a530_pfp.fw", &sz_pfp, NULL);
	if (!pm4 || !pfp || sz_pm4 < 8 || sz_pfp < 8) {
		return false;
	}
	if (!block_new(&core_space, &core_ring, CORE_RING_ADDRESS, CORE_RING_SIZE, PTE_CORE) ||
	    !block_new(&core_space, &core_pm4, CORE_PM4_ADDRESS, (uint32_t)(sz_pm4 - 4), PTE_CORE | PTE_READ_ONLY) ||
	    !block_new(&core_space, &core_pfp, CORE_PFP_ADDRESS, (uint32_t)(sz_pfp - 4), PTE_CORE | PTE_READ_ONLY) ||
	    !block_new(&core_space, &core_scratch, CORE_SCRATCH_ADDRESS, 4096, PTE_CORE)) {
		hakios_tl("adreno512: 5: failed to allocate GPU kernel buffers\n");
		return false;
	}
	memcpy((void *)core_pm4.memory, pm4 + 4, (size_t)(sz_pm4 - 4));
	to_memory(core_pm4.memory, core_pm4.size);
	memcpy((void *)core_pfp.memory, pfp + 4, (size_t)(sz_pfp - 4));
	to_memory(core_pfp.memory, core_pfp.size);

	for (uint32_t i = 0; i < core_space.table_count; i++) {
		to_memory((vm_offset_t)core_space.tables[i].table, 4096);
		core_space.tables[i].changed = false;
	}

	uint32_t cb = smmu_cb_off(core_space.context);
	uint64_t root = core_space.tables[0].phys | ((uint64_t)core_space.context << 48);

	wr(smmu.base + cb + SMMU_CB_SCTLR, 0);
	wr(smmu.base + smmu_page + SMMU_CBA2R(core_space.context), SMMU_CBA2R_64_BIT);
	wr(smmu.base + smmu_page + SMMU_CBAR(core_space.context), SMMU_CBAR_STAGE_1);
	wr(smmu.base + cb + SMMU_CB_TCR2, SMMU_TCR2);
	wr(smmu.base + cb + SMMU_CB_TCR, SMMU_TCR_39_BITS);
	wr(smmu.base + cb + SMMU_CB_TTBR0, (uint32_t)root);
	wr(smmu.base + cb + SMMU_CB_TTBR0 + 4, (uint32_t)(root >> 32));
	wr(smmu.base + cb + SMMU_CB_TTBR1, 0);
	wr(smmu.base + cb + SMMU_CB_TTBR1 + 4, 0);
	wr(smmu.base + cb + SMMU_CB_MAIR0, SMMU_MAIR0);
	wr(smmu.base + cb + SMMU_CB_MAIR1, 0);
	wr(smmu.base + cb + SMMU_CB_FSR, SMMU_FSR_ALL);
	wr(smmu.base + cb + SMMU_CB_TLBIASID, core_space.context);
	wr(smmu.base + cb + SMMU_CB_TLBSYNC, 1);
	wait_bits(&smmu, cb + SMMU_CB_TLBSTATUS, 1u, 0u, 50);
	wr(smmu.base + cb + SMMU_CB_SCTLR, SMMU_SCTLR_ON);

	/* Route stream 0 to context 0 (only write QHEE-trapped global SMR/S2CR if not already set) */
	if (rd(smmu.base + SMMU_S2CR(0)) != core_space.context) {
		wr(smmu.base + SMMU_S2CR(0), core_space.context);
	}
	if (rd(smmu.base + SMMU_SMR(0)) != (SMMU_SMR_VALID | 0u)) {
		wr(smmu.base + SMMU_SMR(0), SMMU_SMR_VALID | 0u);
	}
	uint32_t smr0 = rd(smmu.base + SMMU_SMR(0));
	uint32_t s2cr0 = rd(smmu.base + SMMU_S2CR(0));
	uint32_t sctlr0 = rd(smmu.base + cb + SMMU_CB_SCTLR);
	hakios_tl("adreno512: 5: SMMU cb0 configured: smr0=%#x s2cr0=%#x sctlr0=%#x ttbr0=%#llx\n",
	    smr0, s2cr0, sctlr0, root);
	if ((sctlr0 & 1u) == 0 || (smr0 & SMMU_SMR_VALID) == 0) {
		hakios_tl("adreno512: 5: SMMU did not accept context 0 configuration\n");
		return false;
	}
	smmu_on = true;
	return true;
}

/* ---- Step 6: Adreno 512 hardware init (exact Linux a5xx_hw_init) ---- */
static const struct {
	uint32_t reg_word;
	uint32_t val;
} a512_hwcg[] = {
	{ 0x0068, 0x02222222 }, { 0x0069, 0x02222222 },
	{ 0x006c, 0x02222220 }, { 0x006d, 0x02222220 },
	{ 0x0070, 0x0000F3CF }, { 0x0071, 0x0000F3CF },
	{ 0x0074, 0x00000080 }, { 0x0075, 0x00000080 },
	{ 0x004a, 0x22222222 }, { 0x004b, 0x22222222 },
	{ 0x004e, 0x22222222 }, { 0x004f, 0x22222222 },
	{ 0x0052, 0x00002222 }, { 0x0053, 0x00002222 },
	{ 0x00b0, 0x77777777 }, { 0x00b1, 0x77777777 },
	{ 0x00b4, 0x77777777 }, { 0x00b5, 0x77777777 },
	{ 0x00b8, 0x00007777 }, { 0x00b9, 0x00007777 },
	{ 0x00a4, 0x11111111 }, { 0x00a5, 0x11111111 },
	{ 0x00a8, 0x11111111 }, { 0x00a9, 0x11111111 },
	{ 0x00ac, 0x00001111 }, { 0x00ad, 0x00001111 },
	{ 0x005a, 0x22222222 }, { 0x005b, 0x22222222 },
	{ 0x005c, 0x22222222 }, { 0x005d, 0x00222222 },
	{ 0x005e, 0x00444444 }, { 0x005f, 0x00000002 },
	{ 0x0078, 0x22222222 }, { 0x0079, 0x22222222 },
	{ 0x007c, 0x00222222 }, { 0x007d, 0x00222222 },
	{ 0x0082, 0x00022220 }, { 0x0083, 0x00022220 },
	{ 0x008a, 0x05522222 }, { 0x008b, 0x00505555 },
	{ 0x0086, 0x04040404 }, { 0x0087, 0x04040404 },
	{ 0x0080, 0x07444044 }, { 0x008c, 0x00000002 },
	{ 0x008d, 0x00000002 }, { 0x0081, 0x00010011 },
	{ 0x0063, 0x04222222 }, { 0x0060, 0x02222222 },
	{ 0x0091, 0x00002222 }, { 0x0064, 0x00000000 },
	{ 0x0062, 0x04104004 }, { 0x0090, 0x00000000 },
	{ 0x0066, 0x00000000 }, { 0x0065, 0x00004000 },
	{ 0x0061, 0x00000200 }, { 0x0092, 0x00002222 },
};

static bool
step_6_hw_init(void)
{
	/* Soft reset RBBM first so state is clean across kernel runs */
	gpu_wr(A5XX_RBBM_SW_RESET_CMD, 1);
	(void)gpu_rd(A5XX_RBBM_SW_RESET_CMD);
	gpu_wr(A5XX_RBBM_SW_RESET_CMD, 0);
	sleep_us(100);

	gpu_wr(A5XX_VBIF_ROUND_ROBIN_QOS_ARB, 0x00000003);
	gpu_wr(A5XX_VBIF_GATE_OFF_WRREQ_EN, 0x00000009);
	gpu_wr(A5XX_RBBM_PERFCTR_GPU_BUSY_MASKED, 0xffffffff);
	gpu_wr(A5XX_RBBM_AHB_CNTL0, 0x00000001);
	gpu_wr(A5XX_RBBM_INTERFACE_HANG_INT_CNTL, (1u << 30) | 0xffffu);
	gpu_wr(A5XX_RBBM_PERFCTR_CNTL, 0x01);
	gpu_wr(A5XX_CP_PERFCTR_CP_SEL_0, 0x00);
	gpu_wr(A5XX_RBBM_PERFCTR_RBBM_SEL_0, 6);
	gpu_wr(A5XX_SP_PERFCTR_SP_SEL_0, 0x00);

	gpu_wr(A5XX_UCHE_CACHE_WAYS, 0x02);
	gpu_wr64(A5XX_UCHE_TRAP_BASE, GPU_UCHE_TRAP_BASE);
	gpu_wr64(A5XX_UCHE_WRITE_THRU_BASE, GPU_UCHE_TRAP_BASE);
	gpu_wr64(A5XX_UCHE_GMEM_RANGE_MIN, GPU_GMEM_BASE);
	gpu_wr64(A5XX_UCHE_GMEM_RANGE_MAX, GPU_GMEM_BASE + GPU_GMEM_SIZE - 1);

	gpu_wr(A5XX_CP_MEQ_THRESHOLDS, 0x40);
	gpu_wr(A5XX_CP_MERCIU_SIZE, 0x400);
	gpu_wr(A5XX_CP_ROQ_THRESHOLDS_2, 0x80000060);
	gpu_wr(A5XX_CP_ROQ_THRESHOLDS_1, 0x40201b16);

	gpu_wr(A5XX_PC_DBG_ECO_CNTL, (0x200u << 11) | (0x200u << 22));
	gpu_rmw(A5XX_RB_DBG_ECO_CNTL, 0, (1u << 9));
	gpu_wr(A5XX_UCHE_MODE_CNTL, (1u << 29));
	gpu_wr(A5XX_CP_CHICKEN_DBG, 0x02000000);
	gpu_wr(A5XX_RBBM_AHB_CNTL1, 0xa6ffffff);

	/* A512 manual RBBM resume + HWCG (Linux a5xx_pm_resume + a5xx_set_hwcg) */
	gpu_wr(A5XX_RBBM_CLOCK_CNTL, 0x00000055);
	for (unsigned i = 0; i < sizeof(a512_hwcg) / sizeof(a512_hwcg[0]); i++) {
		gpu_wr(GPU_REG(a512_hwcg[i].reg_word), a512_hwcg[i].val);
	}
	gpu_wr(A5XX_RBBM_CLOCK_CNTL, 0xaaa8aa00);
	gpu_wr(A5XX_RBBM_ISDB_CNT, 0x182);

	gpu_wr(A5XX_RBBM_AHB_CNTL2, 0x0000003f);
	uint32_t hbb = GPU_HIGHEST_BANK_BIT - 13u; /* 1 */
	gpu_wr(A5XX_TPL1_MODE_CNTL, hbb << 7);
	gpu_wr(A5XX_RB_MODE_CNTL, hbb << 1);
	gpu_wr(A5XX_UCHE_DBG_ECO_CNTL_2, hbb);
	gpu_rmw(A5XX_VPC_DBG_ECO_CNTL, 0, (1u << 10));

	/* Leave CP register protection disabled (matching hakios.adreno.c) so ring_time()
	 * and Mesa freedreno's fd5_emit_restore register writes do not trap on CP_PROTECT. */
	gpu_wr(A5XX_CP_PROTECT_CNTL, 0);

	gpu_wr(A5XX_RBBM_SECVID_TSB_CNTL, 0);
	gpu_wr64(A5XX_RBBM_SECVID_TSB_TRUSTED_BASE, 0);
	gpu_wr(A5XX_RBBM_SECVID_TSB_TRUSTED_SIZE, 0);

	/* 64-bit addressing mode */
	gpu_wr(A5XX_CP_ADDR_MODE_CNTL, 1);
	gpu_wr(A5XX_VSC_ADDR_MODE_CNTL, 1);
	gpu_wr(A5XX_GRAS_ADDR_MODE_CNTL, 1);
	gpu_wr(A5XX_RB_ADDR_MODE_CNTL, 1);
	gpu_wr(A5XX_PC_ADDR_MODE_CNTL, 1);
	gpu_wr(A5XX_HLSQ_ADDR_MODE_CNTL, 1);
	gpu_wr(A5XX_VFD_ADDR_MODE_CNTL, 1);
	gpu_wr(A5XX_VPC_ADDR_MODE_CNTL, 1);
	gpu_wr(A5XX_UCHE_ADDR_MODE_CNTL, 1);
	gpu_wr(A5XX_SP_ADDR_MODE_CNTL, 1);
	gpu_wr(A5XX_TPL1_ADDR_MODE_CNTL, 1);
	gpu_wr(A5XX_RBBM_SECVID_TSB_ADDR_MODE_CNTL, 1);

	/* A512 quirk: ADRENO_QUIRK_LMLOADKILL_DISABLE */
	gpu_rmw(A5XX_VPC_DBG_ECO_CNTL, 0, (1u << 23));
	gpu_rmw(A5XX_HLSQ_DBG_ECO_CNTL, (1u << 18), 0);

	/* Program PM4, PFP, and RB addresses */
	gpu_wr64(A5XX_CP_ME_INSTR_BASE, CORE_PM4_ADDRESS);
	gpu_wr64(A5XX_CP_PFP_INSTR_BASE, CORE_PFP_ADDRESS);
	gpu_wr64(A5XX_CP_RB_BASE, CORE_RING_ADDRESS);
	gpu_wr(A5XX_CP_RB_CNTL, CP_RB_CNTL_VALUE);
	ring_at = 0;
	ring_sent = 0;
	gpu_wr(A5XX_CP_RB_WPTR, 0);
	gpu_wr(A5XX_RBBM_INT_CLEAR_CMD, 0xffffffff);
	gpu_wr(A5XX_RBBM_INT_0_MASK, 0);

	/* Unhalt PFP and ME */
	uint32_t me_cntl_before = gpu_rd(A5XX_CP_PFP_ME_CNTL);
	gpu_wr(A5XX_CP_PFP_ME_CNTL, 0);
	sleep_us(200);
	core_runs = true;
	hakios_tl("adreno512: 6: hw_init done, CP unhalted (was %#x): status=%#x rptr=%u fault=%#x\n",
	    me_cntl_before, gpu_rd(A5XX_RBBM_STATUS), gpu_rd(A5XX_CP_RB_RPTR), gpu_rd(A5XX_CP_HW_FAULT));
	return !space_faulted(&core_space);
}

/* ---- Step 7: CP_ME_INIT ---- */
static bool
step_7_me_init(void)
{
	ring_pkt7(CP_ME_INIT, 8);
	ring_put(0x0000002f);
	ring_put(0x00000003);
	ring_put(0x20000000);
	ring_put(0x00000000);
	ring_put(0x00000000);
	ring_put(0x00000000); /* A512: no ME workaround flags */
	ring_put(0x00000000);
	ring_put(0x00000000);
	return ring_wait_idle("7: CP_ME_INIT");
}

/* ---- Step 8: Load a512_zap via TrustZone PAS 13 and exit secure mode ---- */
static bool
zap_unload(void)
{
	uint64_t ans = 0;
	int32_t rc = scm_call((scm_how & ~SCM_FAST) | SCM_PAS_SHUTDOWN, SCM_ONE_VALUE, PAS_GPU, 0, 0, &ans);
	return rc == 0 && ans == 0;
}

static bool
step_8_zap_load(void)
{
	uint64_t sz_mdt = 0, sz_b02 = 0, ans = 0;
	const uint8_t *mdt = hakios_image_file("fw", "a512_zap.mdt", &sz_mdt, NULL);
	const uint8_t *b02 = hakios_image_file("fw", "a512_zap.b02", &sz_b02, NULL);
	if (!mdt || !b02 || sz_mdt > 16384 || sz_b02 > ZAP_MEMORY_SIZE) {
		hakios_tl("adreno512: 8: invalid zap files\n");
		return false;
	}

	/* Shutdown any stale zap from a prior run */
	bool unloaded = zap_unload();
	hakios_tl("adreno512: 8: pre-unload zap=%u\n", unloaded);

	vm_offset_t mdt_buf = 0;
	if (kmem_alloc(kernel_map, &mdt_buf, PAGE_SIZE, KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return false;
	}
	memcpy((void *)mdt_buf, mdt, (size_t)sz_mdt);
	to_memory(mdt_buf, PAGE_SIZE);

	int32_t rc1 = scm_call((scm_how & ~SCM_FAST) | SCM_PAS_INIT_IMAGE, SCM_VALUE_AND_BUFFER,
	    PAS_GPU, kvtophys(mdt_buf), 0, &ans);
	hakios_tl("adreno512: 8: PAS_INIT_IMAGE rc=%d ans=%#llx\n", rc1, ans);
	if (rc1 != 0 || ans != 0) {
		kmem_free(kernel_map, mdt_buf, PAGE_SIZE);
		return false;
	}

	int32_t rc2 = scm_call((scm_how & ~SCM_FAST) | SCM_PAS_MEM_SETUP, SCM_THREE_VALUES,
	    PAS_GPU, ZAP_MEMORY_PHYS, ZAP_MEMORY_SIZE, &ans);
	hakios_tl("adreno512: 8: PAS_MEM_SETUP(%#llx, %#x) rc=%d ans=%#llx\n",
	    ZAP_MEMORY_PHYS, ZAP_MEMORY_SIZE, rc2, ans);
	if (rc2 != 0 || ans != 0) {
		kmem_free(kernel_map, mdt_buf, PAGE_SIZE);
		return false;
	}

	volatile uint8_t *zap_map = (volatile uint8_t *)ml_io_map_wcomb((vm_offset_t)ZAP_MEMORY_PHYS, ZAP_MEMORY_SIZE);
	if (zap_map == NULL) {
		kmem_free(kernel_map, mdt_buf, PAGE_SIZE);
		return false;
	}
	for (uint32_t i = 0; i < ZAP_MEMORY_SIZE; i++) {
		zap_map[i] = i < sz_b02 ? b02[i] : 0;
	}
	settle();

	int32_t rc3 = scm_call((scm_how & ~SCM_FAST) | SCM_PAS_AUTH_AND_RESET, SCM_ONE_VALUE, PAS_GPU, 0, 0, &ans);
	kmem_free(kernel_map, mdt_buf, PAGE_SIZE);
	hakios_tl("adreno512: 8: PAS_AUTH_AND_RESET rc=%d ans=%#llx\n", rc3, ans);
	if (rc3 != 0 || ans != 0) {
		return false;
	}
	zap_loaded = true;

	ring_pkt7(CP_SET_PROTECTED_MODE, 1);
	ring_put(0);
	ring_pkt7(CP_SET_SECURE_MODE, 1);
	ring_put(0);
	if (!ring_wait_idle("8: CP_SET_SECURE_MODE(0)")) {
		return false;
	}
	hakios_tl("adreno512: 8: secvid_trust_cntl=%#x\n", gpu_rd(A5XX_RBBM_SECVID_TRUST_CNTL));
	return true;
}

/* ---- Step 9: Verify GPU memory write through SMMU ---- */
static bool
step_9_mem_write(void)
{
	volatile uint32_t *slot = (volatile uint32_t *)(core_scratch.memory + GPU_TEST_AT);
	*slot = 0xdeadbeef;
	to_memory(core_scratch.memory, 4096);

	ring_pkt7(CP_MEM_WRITE, 3);
	ring_put((uint32_t)(CORE_SCRATCH_ADDRESS + GPU_TEST_AT));
	ring_put((uint32_t)((CORE_SCRATCH_ADDRESS + GPU_TEST_AT) >> 32));
	ring_put(0x12345678u);
	ring_pkt7(CP_EVENT_WRITE, 4);
	ring_put(EVENT_CACHE_FLUSH_TS);
	ring_put((uint32_t)(CORE_SCRATCH_ADDRESS + GPU_FENCE_AT));
	ring_put((uint32_t)((CORE_SCRATCH_ADDRESS + GPU_FENCE_AT) >> 32));
	ring_put(1u);

	if (!ring_wait_idle("9: CP_MEM_WRITE + CACHE_FLUSH_TS")) {
		return false;
	}
	to_memory(core_scratch.memory, 4096);
	uint32_t got = *slot;
	uint32_t fence = *(volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT);
	hakios_tl("adreno512: 9: scratch readback=%#x (want 0x12345678) fence=%u\n", got, fence);
	if (got != 0x12345678u || fence != 1u) {
		return false;
	}
	gpu_fence = 1;
	gpu_timed = 1;
	return true;
}

/* ---- Clean shutdown ---- */
static void
gpu_block_stop(void)
{
	if (core_runs) {
		hakios_tl("adreno512: stop: halting CP and resetting RBBM\n");
		gpu_wr(A5XX_CP_PFP_ME_CNTL, 0x303);
		gpu_wr(A5XX_VBIF_XIN_HALT_CTRL0, 0xf);
		for (int i = 0; i < 10000 && (gpu_rd(A5XX_VBIF_XIN_HALT_CTRL1) & 0xf) != 0xf; i++) {
		}
		gpu_wr(A5XX_VBIF_XIN_HALT_CTRL0, 0);
		gpu_wr(A5XX_RBBM_SW_RESET_CMD, 1);
		(void)gpu_rd(A5XX_RBBM_SW_RESET_CMD);
		gpu_wr(A5XX_RBBM_SW_RESET_CMD, 0);
		sleep_us(200);
		core_runs = false;
	}
	if (zap_loaded) {
		hakios_tl("adreno512: stop: unloading zap shader\n");
		(void)zap_unload();
		zap_loaded = false;
	}
	if (smmu_on) {
		uint32_t cb = smmu_cb_off(core_space.context);
		hakios_tl("adreno512: stop: disabling SMMU cb0 (sctlr0)\n");
		wr(smmu.base + cb + SMMU_CB_SCTLR, 0);
		wr(smmu.base + cb + SMMU_CB_TLBIASID, core_space.context);
		wr(smmu.base + cb + SMMU_CB_TLBSYNC, 1);
		wait_bits(&smmu, cb + SMMU_CB_TLBSTATUS, 1u, 0u, 20);
		hakios_tl("adreno512: stop: SMMU cb0 disabled\n");
		smmu_on = false;
	}
	/* Leave CX/GX GDSCs up across runs (bouncing GX GDSC can lock the AHB bus on A5xx). */
	gx_on = false;
	cx_on = false;
}

/* ---- HakiosGPU backend interface (called by drivers/gpu/hakios.gpu.cpp) ---- */
bool
hakios_gpu_ready(void)
{
	return gpu_kept;
}

bool
hakios_gpu_parameter(uint32_t which, uint64_t *value)
{
	switch (which) {
	case 0x01: /* MSM_PARAM_GPU_ID */
		*value = 512;
		return true;
	case 0x02: /* MSM_PARAM_GMEM_SIZE */
		*value = GPU_GMEM_SIZE;
		return true;
	case 0x03: /* MSM_PARAM_CHIP_ID */
		*value = GPU_CHIP_ID | ((uint64_t)speed_bin << 32);
		return true;
	case 0x04: /* MSM_PARAM_MAX_FREQ */
		*value = (uint64_t)core_khz * 1000ULL;
		return true;
	case 0x05: /* MSM_PARAM_TIMESTAMP */
		*value = mach_absolute_time();
		return true;
	case 0x06: /* MSM_PARAM_GMEM_BASE */
		*value = GPU_GMEM_BASE;
		return true;
	case 0x07: /* MSM_PARAM_PRIORITIES */
		*value = 1;
		return true;
	case 0x08: /* PP_PGTABLE */
	case 0x09: /* FAULTS */
	case 0x0a: /* SUSPENDS */
	case 0x11: /* RAYTRACING */
		*value = 0;
		return true;
	case 0x10: /* HIGHEST_BANK_BIT */
		*value = GPU_HIGHEST_BANK_BIT;
		return true;
	case 0x14: /* UCHE_TRAP_BASE */
		*value = GPU_UCHE_TRAP_BASE;
		return true;
	default:
		return false;
	}
}

uint64_t
hakios_gpu_address(uint64_t size)
{
	size = (size + 0xffffULL) & ~0xffffULL;
	for (unsigned i = 0; i < gpu_free_count; i++) {
		if (gpu_free[i].size >= size) {
			uint64_t addr = gpu_free[i].start;
			gpu_free[i].start += size;
			gpu_free[i].size -= size;
			if (gpu_free[i].size == 0) {
				memmove(&gpu_free[i], &gpu_free[i + 1], (--gpu_free_count - i) * sizeof(gpu_free[0]));
			}
			return addr;
		}
	}
	return 0;
}

void
hakios_gpu_address_free(uint64_t address, uint64_t size)
{
	unsigned at;
	size = (size + 0xffffULL) & ~0xffffULL;
	for (at = 0; at < gpu_free_count && gpu_free[at].start < address; at++) {
	}
	if ((at > 0 && gpu_free[at - 1].start + gpu_free[at - 1].size > address) ||
	    (at < gpu_free_count && address + size > gpu_free[at].start)) {
		return;
	}
	if (at > 0 && gpu_free[at - 1].start + gpu_free[at - 1].size == address) {
		gpu_free[at - 1].size += size;
		if (at < gpu_free_count && address + size == gpu_free[at].start) {
			gpu_free[at - 1].size += gpu_free[at].size;
			memmove(&gpu_free[at], &gpu_free[at + 1], (--gpu_free_count - at) * sizeof(gpu_free[0]));
		}
	} else if (at < gpu_free_count && address + size == gpu_free[at].start) {
		gpu_free[at].start = address;
		gpu_free[at].size += size;
	} else if (gpu_free_count < sizeof(gpu_free) / sizeof(gpu_free[0])) {
		memmove(&gpu_free[at + 1], &gpu_free[at], (gpu_free_count++ - at) * sizeof(gpu_free[0]));
		gpu_free[at].start = address;
		gpu_free[at].size = size;
	}
}

bool
hakios_gpu_map(uint64_t address, uint64_t phys, bool read_only)
{
	return space_map(&core_space, address, phys, PTE_CORE | (read_only ? PTE_READ_ONLY : 0ULL));
}

void
hakios_gpu_mapped(void)
{
	space_commit(&core_space);
}

void
hakios_gpu_unmap(uint64_t address, uint64_t size)
{
	uint32_t cb = smmu_cb_off(core_space.context);
	for (uint64_t off = 0; off < size; off += 4096) {
		space_map(&core_space, address + off, 0, 0);
	}
	space_commit(&core_space);
	wr(smmu.base + cb + SMMU_CB_TLBIASID, core_space.context);
	wr(smmu.base + cb + SMMU_CB_TLBSYNC, 1);
	for (int i = 0; i < 1000 && (rd(smmu.base + cb + SMMU_CB_TLBSTATUS) & 1u); i++) {
	}
}

void
hakios_gpu_to_memory(void *start, uint64_t size)
{
	to_memory((vm_offset_t)start, (vm_size_t)size);
}

bool
hakios_gpu_done(uint32_t fence)
{
	volatile uint32_t *word = (volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT);
	to_memory((vm_offset_t)word, 4);
	return (int32_t)(*word - fence) >= 0;
}

uint32_t
hakios_gpu_last(void)
{
	return gpu_fence;
}

static void
ring_time(uint32_t fence, uint32_t end)
{
	ring_pkt7(CP_REG_TO_MEM, 3);
	ring_put(0x04d2u | (2u << 18) | (1u << 30)); /* RBBM_ALWAYSON_COUNTER 64-bit */
	ring_put((uint32_t)(CORE_SCRATCH_ADDRESS + GPU_TIMES_AT + 16u * (fence % GPU_TIMES) + 8u * end));
	ring_put(0);
}

static void
gpu_times_update(void)
{
	volatile uint64_t *times = (volatile uint64_t *)(core_scratch.memory + GPU_TIMES_AT);
	to_memory(core_scratch.memory, 4096);
	uint32_t done = *(volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT);
	if (done - gpu_timed > GPU_TIMES) {
		gpu_timed = done - GPU_TIMES;
	}
	while (gpu_timed != done) {
		uint32_t slot = ++gpu_timed % GPU_TIMES;
		if (gpu_timed != 0 && times[2 * slot + 1] > times[2 * slot]) {
			static const uint32_t under[6] = { 1920, 4800, 9600, 19200, 38400, 76800 };
			uint64_t ticks = times[2 * slot + 1] - times[2 * slot];
			unsigned by = 0;
			while (by < 6 && ticks >= under[by]) {
				by++;
			}
			gpu_timed_by[by]++;
			gpu_ticks += ticks;
			gpu_timed_count++;
		}
	}
}

void
hakios_gpu_worked(uint64_t *microseconds, uint32_t *submissions, uint32_t by[7])
{
	gpu_times_update();
	*microseconds = gpu_ticks * 10 / 192;
	*submissions = gpu_timed_count;
	memcpy(by, gpu_timed_by, sizeof(gpu_timed_by));
	bzero(gpu_timed_by, sizeof(gpu_timed_by));
	gpu_ticks = 0;
	gpu_timed_count = 0;
}

uint32_t
hakios_gpu_submit(const uint64_t *addresses, const uint32_t *words, uint32_t count)
{
	uint32_t wanted = 32u + 4u * count, room = 0;
	for (int i = 0; i < 20000; i++) {
		room = (gpu_rd(A5XX_CP_RB_RPTR) + RING_WORDS - ring_at - 1u) % RING_WORDS;
		if (room >= wanted) {
			break;
		}
		sleep_us(100);
	}
	if (room < wanted) {
		return 0;
	}
	gpu_times_update();
	if (++gpu_fence == 0) {
		gpu_fence = 1;
	}
	ring_time(gpu_fence, 0);
	for (uint32_t i = 0; i < count; i++) {
		ring_pkt7(CP_INDIRECT_BUFFER_PFE, 3);
		ring_put((uint32_t)addresses[i]);
		ring_put((uint32_t)(addresses[i] >> 32));
		ring_put(words[i]);
	}
	ring_pkt7(CP_SET_RENDER_MODE, 5);
	ring_put(0); ring_put(0); ring_put(0); ring_put(0); ring_put(0);
	ring_time(gpu_fence, 1);
	ring_pkt4(A5XX_CP_SCRATCH_REG2_WORD, 1);
	ring_put(gpu_fence);
	ring_pkt7(CP_EVENT_WRITE, 4);
	ring_put(EVENT_CACHE_FLUSH_TS);
	ring_put((uint32_t)(CORE_SCRATCH_ADDRESS + GPU_FENCE_AT));
	ring_put((uint32_t)((CORE_SCRATCH_ADDRESS + GPU_FENCE_AT) >> 32));
	ring_put(gpu_fence);
	ring_send();
	return gpu_fence;
}

void
hakios_gpu_report(const char *why)
{
	uint32_t cb = smmu_cb_off(core_space.context);
	hakios_tl("adreno512: gpu: %s: fence=%u done=%u rptr=%u wptr=%u status=%#x int0=%#x fault=%#x cpint=%#x prot=%#x\n",
	    why, gpu_fence, *(volatile uint32_t *)(core_scratch.memory + GPU_FENCE_AT),
	    gpu_rd(A5XX_CP_RB_RPTR), ring_at, gpu_rd(A5XX_RBBM_STATUS), gpu_rd(A5XX_RBBM_INT_0_STATUS),
	    gpu_rd(A5XX_CP_HW_FAULT), gpu_rd(A5XX_CP_INTERRUPT_STATUS), gpu_rd(A5XX_CP_PROTECT_STATUS));
	hakios_tl("adreno512: gpu:   IB1=%#llx(%u) IB2=%#llx(%u)\n",
	    ((uint64_t)gpu_rd(A5XX_CP_IB1_BASE + 4) << 32) | gpu_rd(A5XX_CP_IB1_BASE), gpu_rd(A5XX_CP_IB1_BUFSZ),
	    ((uint64_t)gpu_rd(A5XX_CP_IB2_BASE + 4) << 32) | gpu_rd(A5XX_CP_IB2_BASE), gpu_rd(A5XX_CP_IB2_BUFSZ));
	if (space_faulted(&core_space)) {
		wr(smmu.base + cb + SMMU_CB_FSR, SMMU_FSR_ALL);
	}
}

void
hakios_gpu_stop(void)
{
	if (!gpu_kept) {
		return;
	}
	gpu_kept = false;
	for (int i = 0; i < 500 && !hakios_gpu_done(gpu_fence); i++) {
		sleep_us(1000);
	}
	gpu_block_stop();
}

void
hakios_adreno_stop(void)
{
	if (gpu_kept) {
		HakiosGPUStop();
	}
}

void
hakios_adreno_quiesce(void)
{
	gpu_kept = false;
	gpu_block_stop();
}

void
hakios_adreno_minute(void)
{
}

static uint32_t
sdm660_loop_speed(void)
{
	volatile uint64_t sink = 0;
	uint64_t start = mach_absolute_time(), nanos;

	for (uint32_t i = 0; i < 2000000; i++) {
		sink += i;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - start, &nanos);
	return nanos ? (uint32_t)(2000000ULL * 1000 / nanos) : 0;
}

static bool
huayra_slew(vm_offset_t pll, const char *name, uint32_t target_l)
{
	uint32_t mode = rd(pll + 0x00);
	uint32_t cur_l = rd(pll + 0x04) & 0xffu;

	if ((mode & 0x7u) != 0x7u || target_l < 16u || target_l > 115u) {
		hakios_tl("sdm660_cpufreq: %s skip (mode=%#x cur_l=%u target_l=%u)\n", name, mode, cur_l, target_l);
		return false;
	}
	uint32_t l = cur_l;
	while (l != target_l) {
		if (l < target_l) {
			l = (l + 8u < target_l) ? (l + 8u) : target_l;
		} else {
			l = (l > target_l + 8u) ? (l - 8u) : target_l;
		}
		wr(pll + 0x04, l);
		wr(pll + 0x08, 0);
		wr(pll + 0x00, rd(pll + 0x00) | (1u << 22));
		for (int i = 0; i < 2000 && (rd(pll + 0x00) & (1u << 22)); i++) {
			sleep_us(5);
		}
		sleep_us(200);
	}
	hakios_tl("sdm660_cpufreq: %s slewed L=%u (%u MHz) -> L=%u (%u MHz), mode=%#x\n",
	    name, cur_l, (cur_l * 19200u) / 1000u, rd(pll + 0x04) & 0xffu,
	    ((rd(pll + 0x04) & 0xffu) * 19200u) / 1000u, rd(pll + 0x00));
	return true;
}

static void
sdm660_cpufreq_init(void)
{
	uint32_t mode = 0, perf_l = 0, pwr_l = 0;
	PE_parse_boot_argn("cpufreq", &mode, sizeof(mode));
	PE_parse_boot_argn("perf_l", &perf_l, sizeof(perf_l));
	PE_parse_boot_argn("pwr_l", &pwr_l, sizeof(pwr_l));
	if (mode == 0 && perf_l == 0 && pwr_l == 0) {
		return;
	}
	/* Default safe nominal clocks when cpufreq=2 is passed without explicit L values */
	if (mode >= 2 && perf_l == 0) {
		perf_l = 91; /* 1,747 MHz (SDM660 Gold nominal OPP) */
	}
	if (mode >= 2 && pwr_l == 0) {
		pwr_l = 80;  /* 1,536 MHz (SDM660 Silver nominal OPP) */
	}
	uint64_t mpidr = __builtin_arm_rsr64("MPIDR_EL1") & 0xffffULL;
	uint32_t before = sdm660_loop_speed();
	hakios_tl("sdm660_cpufreq: mode=%u mpidr=%#llx loop_speed_before=%u perf_l=%u pwr_l=%u\n",
	    mode, mpidr, before, perf_l, pwr_l);

	vm_offset_t pwr_pll = ml_io_map(0x17916000UL, 0x1000);
	vm_offset_t perf_pll = ml_io_map(0x17816000UL, 0x1000);
	vm_offset_t pwr_rcg = ml_io_map(0x17911000UL, 0x1000);
	vm_offset_t perf_rcg = ml_io_map(0x17811000UL, 0x1000);
	uint32_t pwr_cfg = 0, perf_cfg = 0;

	if (pwr_rcg) {
		pwr_cfg = rd(pwr_rcg + 0x54);
		hakios_tl("sdm660_cpufreq: pwr_rcg(0x17911050): cmd=%#x cfg=%#x\n",
		    rd(pwr_rcg + 0x50), pwr_cfg);
	}
	if (perf_rcg) {
		perf_cfg = rd(perf_rcg + 0x54);
		hakios_tl("sdm660_cpufreq: perf_rcg(0x17811050): cmd=%#x cfg=%#x\n",
		    rd(perf_rcg + 0x50), perf_cfg);
	}
	if (pwr_pll) {
		hakios_tl("sdm660_cpufreq: pwrcl_pll(0x17916000): 00=%#x 04=%#x (%u MHz) 10=%#x\n",
		    rd(pwr_pll + 0x00), rd(pwr_pll + 0x04), ((rd(pwr_pll + 0x04) & 0xffu) * 19200u) / 1000u,
		    rd(pwr_pll + 0x10));
		if (pwr_l != 0) {
			huayra_slew(pwr_pll, "pwrcl_pll", pwr_l);
		}
	}
	if (perf_pll) {
		hakios_tl("sdm660_cpufreq: perfcl_pll(0x17816000): 00=%#x 04=%#x (%u MHz) 10=%#x\n",
		    rd(perf_pll + 0x00), rd(perf_pll + 0x04), ((rd(perf_pll + 0x04) & 0xffu) * 19200u) / 1000u,
		    rd(perf_pll + 0x10));
		if (perf_l != 0) {
			huayra_slew(perf_pll, "perfcl_pll", perf_l);
		}
	}
	if (mode >= 2 && perf_rcg && pwr_cfg != 0 && perf_cfg != pwr_cfg) {
		wr(perf_rcg + 0x54, pwr_cfg);
		wr(perf_rcg + 0x50, rd(perf_rcg + 0x50) | 1u);
		for (int i = 0; i < 2000 && (rd(perf_rcg + 0x50) & 1u); i++) {
			sleep_us(5);
		}
		hakios_tl("sdm660_cpufreq: perf_rcg switched cfg %#x -> %#x (cmd=%#x)\n",
		    perf_cfg, rd(perf_rcg + 0x54), rd(perf_rcg + 0x50));
	}
	if (perf_l != 0 || pwr_l != 0 || mode >= 2) {
		uint32_t after = sdm660_loop_speed();
		hakios_tl("sdm660_cpufreq: mpidr=%#llx loop_speed %u -> %u\n", mpidr, before, after);
	}
}

/* ---- SDM660 GLINK-RPM / SMD-RPM DDR & bus clock boost ----
 * Hardware layout from devices/jasmine-sprout/prebuilt/device-tree.dtb:
 *   qcom,rpm-msg-ram @ 0x00778000 (size 0x7000), TOC ("grt0") in last 256 bytes
 *   qcom,sdm660-apcs-hmss-global @ 0x17911000, IPC doorbell @ +0x008 bit 0
 *   Channel "rpm_requests" over intentless GLINK (GLINK_FEATURE_INTENTLESS = 0x2)
 *   SMD-RPM clock resources (Linux drivers/clk/qcom/clk-smd-rpm.c, sdm660):
 *     bimc_clk: QCOM_SMD_RPM_MEM_CLK (0x326b6c63 "clk2"), id 0
 *     snoc_clk: QCOM_SMD_RPM_BUS_CLK (0x316b6c63 "clk1"), id 1
 *     cnoc_clk: QCOM_SMD_RPM_BUS_CLK (0x316b6c63 "clk1"), id 2
 */
#define SDM660_RPM_MSG_RAM_PHYS   0x00778000UL
#define SDM660_RPM_MSG_RAM_SIZE   0x7000u
#define SDM660_RPM_TOC_SIZE       256u
#define SDM660_RPM_TOC_MAGIC      0x67727430u /* "grt0" */
#define SDM660_RPM_TX_FIFO_ID     0x61703272u /* "ap2r" */
#define SDM660_RPM_RX_FIFO_ID     0x72326170u /* "r2ap" */
#define SDM660_APCS_IPC_PHYS      0x17911000UL
#define SDM660_APCS_IPC_REG       0x008u
#define SDM660_APCS_IPC_RPM_BIT   (1u << 0)

#define GLINK_CMD_VERSION         0u
#define GLINK_CMD_VERSION_ACK     1u
#define GLINK_CMD_OPEN            2u
#define GLINK_CMD_CLOSE           3u
#define GLINK_CMD_OPEN_ACK        4u
#define GLINK_CMD_TX_DATA         9u
#define GLINK_CMD_CLOSE_ACK       11u
#define GLINK_FEATURE_INTENTLESS  (1u << 1)

#define SMD_RPM_SERVICE_REQ       0x00716572u /* "req\0" */
#define SMD_RPM_ACTIVE_STATE      0u
#define SMD_RPM_BUS_CLK           0x316b6c63u /* "clk1" */
#define SMD_RPM_MEM_CLK           0x326b6c63u /* "clk2" */
#define SMD_RPM_KEY_KHZ           0x007a484bu /* "KHz\0" */

struct sdm660_rpm_pipe {
	vm_offset_t tail;
	vm_offset_t head;
	vm_offset_t fifo;
	uint32_t    len;
};

struct sdm660_rpm_state {
	vm_offset_t msg_ram;
	vm_offset_t apcs_ipc;
	struct sdm660_rpm_pipe tx;
	struct sdm660_rpm_pipe rx;
	uint32_t msg_id;
	uint32_t rcid;
	bool     version_ok;
	bool     local_open;
	bool     remote_open;
	bool     ack_seen;
	uint32_t ack_words[12];
	uint32_t ack_len;
};

static uint32_t
sdm660_mem_bw_mbs(void)
{
	const size_t sz = 4u * 1024u * 1024u;
	vm_offset_t a = 0, b = 0;

	if (kmem_alloc(kernel_map, &a, sz, KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		return 0;
	}
	if (kmem_alloc(kernel_map, &b, sz, KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		kmem_free(kernel_map, a, sz);
		return 0;
	}
	memset((void *)a, 0x5a, sz);
	memset((void *)b, 0xa5, sz);
	uint64_t t0 = mach_absolute_time(), ns = 0;
	for (int i = 0; i < 4; i++) {
		memcpy((void *)b, (const void *)a, sz);
		memcpy((void *)a, (const void *)b, sz);
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	kmem_free(kernel_map, b, sz);
	kmem_free(kernel_map, a, sz);
	/* 8 copies * 4 MB = 32 MB copied (64 MB read+write traffic); report copy MB/s */
	return ns ? (uint32_t)((32ULL * 1000000000ULL) / ns) : 0;
}

static void
rpm_kick(struct sdm660_rpm_state *st)
{
	__asm__ volatile("dsb sy" ::: "memory");
	wr(st->apcs_ipc + SDM660_APCS_IPC_REG, SDM660_APCS_IPC_RPM_BIT);
}

static uint32_t
rpm_rx_avail(struct sdm660_rpm_state *st)
{
	uint32_t head = rd(st->rx.head);
	uint32_t tail = rd(st->rx.tail);
	if (head >= st->rx.len || tail >= st->rx.len) {
		return 0;
	}
	return (head >= tail) ? (head - tail) : (st->rx.len - tail + head);
}

static void
rpm_rx_peek(struct sdm660_rpm_state *st, uint32_t off, void *dst, uint32_t bytes)
{
	uint32_t tail = rd(st->rx.tail);
	uint32_t pos = (tail + off) % st->rx.len;
	uint32_t *out = (uint32_t *)dst;
	uint32_t words = (bytes + 3u) / 4u;

	for (uint32_t i = 0; i < words; i++) {
		out[i] = rd(st->rx.fifo + ((pos + i * 4u) % st->rx.len));
	}
}

static void
rpm_rx_advance(struct sdm660_rpm_state *st, uint32_t bytes)
{
	uint32_t tail = rd(st->rx.tail);
	uint32_t next = (tail + bytes) % st->rx.len;
	__asm__ volatile("dsb sy" ::: "memory");
	wr(st->rx.tail, next);
}

static bool
rpm_tx_send(struct sdm660_rpm_state *st, const void *hdr, uint32_t hdr_len,
    const void *body, uint32_t body_len)
{
	uint32_t buf[64];
	uint32_t total = hdr_len + body_len;
	uint32_t padded = (total + 7u) & ~7u;
	if (padded > sizeof(buf) || padded >= st->tx.len) {
		return false;
	}
	uint32_t head = rd(st->tx.head);
	uint32_t tail = rd(st->tx.tail);
	if (head >= st->tx.len || tail >= st->tx.len) {
		return false;
	}
	uint32_t room = (tail <= head) ? (st->tx.len - head + tail) : (tail - head);
	if (room <= padded + 8u) {
		return false;
	}
	bzero(buf, padded);
	if (hdr_len) {
		memcpy((uint8_t *)buf, hdr, hdr_len);
	}
	if (body_len) {
		memcpy((uint8_t *)buf + hdr_len, body, body_len);
	}
	uint32_t words = padded / 4u;
	for (uint32_t i = 0; i < words; i++) {
		wr(st->tx.fifo + ((head + i * 4u) % st->tx.len), buf[i]);
	}
	__asm__ volatile("dsb sy" ::: "memory");
	wr(st->tx.head, (head + padded) % st->tx.len);
	rpm_kick(st);
	return true;
}

static void
rpm_glink_say(struct sdm660_rpm_state *st, uint16_t cmd, uint16_t param1, uint32_t param2,
    const void *body, uint32_t body_len)
{
	struct {
		uint16_t cmd;
		uint16_t param1;
		uint32_t param2;
	} msg = { cmd, param1, param2 };
	rpm_tx_send(st, &msg, sizeof(msg), body, body_len);
}

static void
rpm_glink_pump(struct sdm660_rpm_state *st)
{
	for (int iter = 0; iter < 64; iter++) {
		uint32_t avail = rpm_rx_avail(st);
		if (avail < 8u) {
			return;
		}
		uint32_t hdr[2];
		rpm_rx_peek(st, 0, hdr, 8u);
		uint16_t cmd = (uint16_t)(hdr[0] & 0xffffu);
		uint16_t p1  = (uint16_t)(hdr[0] >> 16);
		uint32_t p2  = hdr[1];
		uint32_t need = 8u;
		uint32_t chunk_sz = 0, left_sz = 0;

		if (cmd == GLINK_CMD_OPEN) {
			need = 8u + p2;
		} else if (cmd == GLINK_CMD_TX_DATA) {
			if (avail < 16u) {
				return;
			}
			uint32_t dhdr[2];
			rpm_rx_peek(st, 8u, dhdr, 8u);
			chunk_sz = dhdr[0];
			left_sz = dhdr[1];
			need = 16u + chunk_sz;
		}
		uint32_t padded = (need + 7u) & ~7u;
		if (padded > st->rx.len - 8u || padded > 256u) {
			hakios_tl("sdm660_rpm: bad glink rx cmd=%u p1=%u p2=%#x padded=%u\n", cmd, p1, p2, padded);
			return;
		}
		if (avail < padded) {
			return;
		}

		if (cmd == GLINK_CMD_VERSION) {
			rpm_rx_advance(st, padded);
			hakios_tl("sdm660_rpm: < VERSION v=%u feat=%#x\n", p1, p2);
			rpm_glink_say(st, GLINK_CMD_VERSION_ACK, 1, p2 & GLINK_FEATURE_INTENTLESS, NULL, 0);
		} else if (cmd == GLINK_CMD_VERSION_ACK) {
			rpm_rx_advance(st, padded);
			hakios_tl("sdm660_rpm: < VERSION_ACK v=%u feat=%#x\n", p1, p2);
			if (p1 == 1) {
				st->version_ok = true;
			}
		} else if (cmd == GLINK_CMD_OPEN) {
			uint32_t nbuf[16];
			bzero(nbuf, sizeof(nbuf));
			uint32_t nlen = (p2 < sizeof(nbuf) - 4u) ? p2 : (uint32_t)(sizeof(nbuf) - 4u);
			if (nlen) {
				rpm_rx_peek(st, 8u, nbuf, nlen);
			}
			rpm_rx_advance(st, padded);
			const char *cname = (const char *)nbuf;
			hakios_tl("sdm660_rpm: < OPEN rcid=%u name='%s'\n", p1, cname);
			if (strcmp(cname, "rpm_requests") == 0) {
				st->rcid = p1;
				st->remote_open = true;
				rpm_glink_say(st, GLINK_CMD_OPEN_ACK, p1, 0, NULL, 0);
			}
		} else if (cmd == GLINK_CMD_OPEN_ACK) {
			rpm_rx_advance(st, padded);
			hakios_tl("sdm660_rpm: < OPEN_ACK lcid=%u\n", p1);
			if (p1 == 1u) {
				st->local_open = true;
			}
		} else if (cmd == GLINK_CMD_CLOSE) {
			rpm_rx_advance(st, padded);
			hakios_tl("sdm660_rpm: < CLOSE rcid=%u\n", p1);
			rpm_glink_say(st, GLINK_CMD_CLOSE_ACK, p1, 0, NULL, 0);
		} else if (cmd == GLINK_CMD_TX_DATA) {
			uint32_t cpy = (chunk_sz < sizeof(st->ack_words)) ? chunk_sz : (uint32_t)sizeof(st->ack_words);
			bzero(st->ack_words, sizeof(st->ack_words));
			if (cpy) {
				rpm_rx_peek(st, 16u, st->ack_words, cpy);
			}
			rpm_rx_advance(st, padded);
			st->ack_len = chunk_sz;
			st->ack_seen = true;
			(void)left_sz;
		} else {
			rpm_rx_advance(st, padded);
			hakios_tl("sdm660_rpm: < cmd=%u p1=%u p2=%#x (%u bytes)\n", cmd, p1, p2, padded);
		}
	}
}

static bool
rpm_smd_clk_vote(struct sdm660_rpm_state *st, const char *name, uint32_t type, uint32_t id, uint32_t khz)
{
	struct {
		uint16_t cmd;
		uint16_t lcid;
		uint32_t liid;
		uint32_t chunk_size;
		uint32_t left_size;
	} ghdr = { GLINK_CMD_TX_DATA, 1u, 0u, 40u, 0u };
	struct {
		uint32_t service_type;
		uint32_t length;
		uint32_t msg_id;
		uint32_t flags;
		uint32_t type;
		uint32_t id;
		uint32_t data_len;
		uint32_t key;
		uint32_t nbytes;
		uint32_t value;
	} req = {
		.service_type = SMD_RPM_SERVICE_REQ,
		.length       = 32u,
		.msg_id       = ++st->msg_id,
		.flags        = SMD_RPM_ACTIVE_STATE,
		.type         = type,
		.id           = id,
		.data_len     = 12u,
		.key          = SMD_RPM_KEY_KHZ,
		.nbytes       = 4u,
		.value        = khz,
	};

	st->ack_seen = false;
	if (!rpm_tx_send(st, &ghdr, sizeof(ghdr), &req, sizeof(req))) {
		hakios_tl("sdm660_rpm: %s (%#x id=%u %u kHz): TX send failed\n", name, type, id, khz);
		return false;
	}
	for (int i = 0; i < 2000 && !st->ack_seen; i++) {
		rpm_glink_pump(st);
		if (!st->ack_seen) {
			sleep_us(100);
		}
	}
	if (!st->ack_seen) {
		hakios_tl("sdm660_rpm: %s (%#x id=%u %u kHz): ACK timeout (tx h=%u t=%u rx h=%u t=%u)\n",
		    name, type, id, khz, rd(st->tx.head), rd(st->tx.tail), rd(st->rx.head), rd(st->rx.tail));
		return false;
	}
	hakios_tl("sdm660_rpm: %s (%u kHz): ACK len=%u w0=%#x w1=%#x w2=%#x w3=%#x w4=%#x w5=%#x\n",
	    name, khz, st->ack_len, st->ack_words[0], st->ack_words[1], st->ack_words[2],
	    st->ack_words[3], st->ack_words[4], st->ack_words[5]);
	return true;
}

static void
sdm660_rpm_init(void)
{
	uint32_t rpm_ddr = 0;
	PE_parse_boot_argn("rpm_ddr", &rpm_ddr, sizeof(rpm_ddr));
	if (rpm_ddr == 0) {
		return;
	}

	struct sdm660_rpm_state st;
	bzero(&st, sizeof(st));
	st.msg_ram = ml_io_map(SDM660_RPM_MSG_RAM_PHYS, SDM660_RPM_MSG_RAM_SIZE);
	st.apcs_ipc = ml_io_map(SDM660_APCS_IPC_PHYS, 0x1000);
	if (!st.msg_ram || !st.apcs_ipc) {
		hakios_tl("sdm660_rpm: ml_io_map failed\n");
		return;
	}

	/* Locate RPM TOC ("grt0") at end of rpm-msg-ram (Linux qcom_glink_rpm.c) */
	uint32_t toc_off = SDM660_RPM_MSG_RAM_SIZE - SDM660_RPM_TOC_SIZE;
	uint32_t magic = rd(st.msg_ram + toc_off);
	if (magic != SDM660_RPM_TOC_MAGIC) {
		/* Fallback scan at 256-byte intervals in case TOC is elsewhere */
		for (uint32_t off = 0; off < SDM660_RPM_MSG_RAM_SIZE; off += 256u) {
			if (rd(st.msg_ram + off) == SDM660_RPM_TOC_MAGIC) {
				toc_off = off;
				magic = SDM660_RPM_TOC_MAGIC;
				break;
			}
		}
	}
	uint32_t count = rd(st.msg_ram + toc_off + 4u);
	hakios_tl("sdm660_rpm: msg_ram=%#lx toc_off=%#x magic=%#x count=%u\n",
	    SDM660_RPM_MSG_RAM_PHYS, toc_off, magic, count);
	if (magic != SDM660_RPM_TOC_MAGIC || count == 0 || count > 20u) {
		hakios_tl("sdm660_rpm: invalid RPM TOC\n");
		return;
	}

	for (uint32_t i = 0; i < count; i++) {
		uint32_t base = toc_off + 8u + i * 12u;
		uint32_t id   = rd(st.msg_ram + base);
		uint32_t off  = rd(st.msg_ram + base + 4u);
		uint32_t size = rd(st.msg_ram + base + 8u);
		char tag[5] = {
			(char)(id & 0xff), (char)((id >> 8) & 0xff),
			(char)((id >> 16) & 0xff), (char)((id >> 24) & 0xff), 0
		};
		hakios_tl("sdm660_rpm:   toc[%u] id=%#x ('%s') off=%#x size=%#x\n", i, id, tag, off, size);
		if (off + 8u + size <= SDM660_RPM_MSG_RAM_SIZE && size >= 64u && (size & 3u) == 0) {
			if (id == SDM660_RPM_TX_FIFO_ID) {
				st.tx.tail = st.msg_ram + off;
				st.tx.head = st.msg_ram + off + 4u;
				st.tx.fifo = st.msg_ram + off + 8u;
				st.tx.len  = size;
			} else if (id == SDM660_RPM_RX_FIFO_ID) {
				st.rx.tail = st.msg_ram + off;
				st.rx.head = st.msg_ram + off + 4u;
				st.rx.fifo = st.msg_ram + off + 8u;
				st.rx.len  = size;
			}
		}
	}

	if (!st.tx.len || !st.rx.len) {
		hakios_tl("sdm660_rpm: missing ap2r/r2ap FIFOs\n");
		return;
	}

	uint32_t bw_before = sdm660_mem_bw_mbs();
	hakios_tl("sdm660_rpm: init tx(t=%u h=%u len=%u) rx(t=%u h=%u len=%u) mem_bw=%u MB/s\n",
	    rd(st.tx.tail), rd(st.tx.head), st.tx.len,
	    rd(st.rx.tail), rd(st.rx.head), st.rx.len, bw_before);

	if (rpm_ddr < 2u) {
		return;
	}

	/* Sync pointers cleanly without corrupting RPM state across warm loader returns.
	 * On a cold boot both FIFOs start at (0,0) and we run the GLINK VERSION + OPEN
	 * handshake; on a warm re-run in the same loader session the "rpm_requests"
	 * channel (lcid=1) is already open, so we reuse it directly without closing. */
	uint32_t tx_t = rd(st.tx.tail), tx_h = rd(st.tx.head);
	uint32_t rx_t = rd(st.rx.tail), rx_h = rd(st.rx.head);
	if (tx_h >= st.tx.len) {
		wr(st.tx.head, (tx_t < st.tx.len) ? tx_t : 0u);
		tx_h = rd(st.tx.head);
	}
	if (rx_t >= st.rx.len || rx_t != rx_h) {
		wr(st.rx.tail, (rx_h < st.rx.len) ? rx_h : 0u);
	}

	if (tx_t == 0u && tx_h == 0u && rx_h == 0u) {
		/* Cold boot: GLINK VERSION + OPEN ("rpm_requests") handshake */
		rpm_glink_say(&st, GLINK_CMD_VERSION, 1, GLINK_FEATURE_INTENTLESS, NULL, 0);
		bool open_sent = false;
		for (int i = 0; i < 3000; i++) {
			rpm_glink_pump(&st);
			if (st.version_ok && !open_sent) {
				static const char ch[] = "rpm_requests";
				rpm_glink_say(&st, GLINK_CMD_OPEN, 1u, (uint32_t)sizeof(ch), ch, (uint32_t)sizeof(ch));
				open_sent = true;
			}
			if (st.local_open && st.remote_open) {
				break;
			}
			sleep_us(100);
		}
		hakios_tl("sdm660_rpm: handshake version_ok=%u local_open=%u remote_open=%u rcid=%u\n",
		    st.version_ok, st.local_open, st.remote_open, st.rcid);
		if (!st.local_open) {
			return;
		}
	} else {
		/* Warm re-run: keep existing open channel (lcid=1) and bump msg_id */
		st.local_open = true;
		st.msg_id = (tx_t & 0xffffu) + 100u;
		hakios_tl("sdm660_rpm: warm reuse of open rpm_requests channel (tx_t=%u msg_id_base=%u)\n",
		    tx_t, st.msg_id);
	}

	/* Vote high DDR (BIMC) and bus (SNOC, CNOC) frequencies via SMD-RPM.
	 * Keep the channel open (matching Linux smd-rpm.c) so active votes stay live. */
	uint32_t ddr_khz = 1804800u, snoc_khz = 342857u, cnoc_khz = 75000u;
	PE_parse_boot_argn("ddr_khz", &ddr_khz, sizeof(ddr_khz));
	PE_parse_boot_argn("snoc_khz", &snoc_khz, sizeof(snoc_khz));
	PE_parse_boot_argn("cnoc_khz", &cnoc_khz, sizeof(cnoc_khz));
	if (ddr_khz < 547200u) {
		ddr_khz = 547200u; /* never starve display/CPU below safe DDR floor */
	}

	rpm_smd_clk_vote(&st, "bimc_clk", SMD_RPM_MEM_CLK, 0u, ddr_khz);
	rpm_smd_clk_vote(&st, "snoc_clk", SMD_RPM_BUS_CLK, 1u, snoc_khz);
	rpm_smd_clk_vote(&st, "cnoc_clk", SMD_RPM_BUS_CLK, 2u, cnoc_khz);

	uint32_t bw_after = sdm660_mem_bw_mbs();
	hakios_tl("sdm660_rpm: mem_bw %u -> %u MB/s\n", bw_before, bw_after);
}

void
hakios_adreno_init(void)
{
	uint32_t max_step = 0, gpu_on = 0, keep = 0;

	sdm660_cpufreq_init();
	sdm660_rpm_init();

	PE_parse_boot_argn("adreno", &max_step, sizeof(max_step));
	PE_parse_boot_argn("gpu", &gpu_on, sizeof(gpu_on));
	PE_parse_boot_argn("adreno_keep", &keep, sizeof(keep));
	PE_parse_boot_argn("gpu_log", &gpu_log, sizeof(gpu_log));

	if (gpu_on != 0) {
		max_step = 9;
		keep = 1;
	}
	if (max_step == 0) {
		return;
	}
	if (max_step > 9) {
		max_step = 9;
	}

	static bool (*const steps[])(void) = {
		step_1_survey,
		step_2_power_clocks,
		step_3_smmu_and_gpu_probe,
		step_4_trustzone_and_fw,
		step_5_smmu_space,
		step_6_hw_init,
		step_7_me_init,
		step_8_zap_load,
		step_9_mem_write,
	};

	hakios_tl("adreno512: starting bring-up (steps 1..%u, keep=%u)\n", max_step, keep);
	bool ok = true;
	for (uint32_t s = 1; s <= max_step; s++) {
		hakios_tl("adreno512: --- step %u ---\n", s);
		if (!steps[s - 1]()) {
			hakios_tl("adreno512: stopped at step %u\n", s);
			ok = false;
			break;
		}
	}

	if (ok && keep && max_step >= 9) {
		gpu_free[0].start = GPU_USER_BASE;
		gpu_free[0].size = GPU_USER_SIZE;
		gpu_free_count = 1;
		gpu_kept = true;
		HakiosGPUStart();
		hakios_tl("adreno512: Adreno 512 ONLINE and registered as HakiosGPU (chip=%#llx gmem=%uKB @ %uMHz)\n",
		    GPU_CHIP_ID, GPU_GMEM_SIZE / 1024u, core_khz / 1000u);
	} else {
		gpu_block_stop();
		hakios_tl("adreno512: bring-up %s (GPU stopped cleanly)\n", ok ? "completed" : "failed");
	}
}
