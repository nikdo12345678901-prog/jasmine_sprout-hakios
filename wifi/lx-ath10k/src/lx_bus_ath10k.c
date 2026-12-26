/*
 * WCN3990 SNOC bus & LinuxKPI bridge for unmodified Linux 7.0.14 ath10k on HakiOS XNU.
 *
 * Stands in for ath10k/snoc.c + ath10k/qmi.c + ath/regd.c, mirroring wifi/lx/src/lx_bus.c
 * (for ath11k) so the entire mac80211/station/WPA2/en0/Apple80211 stack (lx_base.c,
 * lx_80211.c, lx_wpa.c, hakios.lx.c, hakios.sta.c, hakios.apple80211.c, hakios.wlan.cpp)
 * is shared unmodified.
 *
 * QMI WLFW (WLAN_CFG + WLAN_MODE MISSION/OFF) is handled on the kernel side by
 * drivers/wifi/hakios.wcn3990.c via lx_os_wcn3990_mode(on).
 */
#include <linux/kernel.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/skbuff.h>
#include <linux/timer.h>
#include <net/cfg80211.h>
#include <net/mac80211.h>

#include "core.h"
#include "ce.h"
#include "debug.h"
#include "hif.h"
#include "htc.h"
#include "htt.h"
#include "hw.h"
#include "mac.h"

#include <lx_os.h>
#include "lx.h"

/* Provided by drivers/wifi/hakios.wcn3990.c: 1 = WLAN_CFG + MISSION, 0 = OFF */
extern int lx_os_wcn3990_mode(int on);

#define WCN3990_SNOC_PHYS       0x18800000ULL
#define WCN3990_SNOC_SIZE       0x00400000UL
#define CE_POLL_PIPE            4

/* ---- Driver logging (mirrors ath11k_* in lx_bus.c) ---- */

static void
driver_says(const char *kind, const char *format, va_list list)
{
	char line[320];
	size_t length;

	vsnprintf(line, sizeof(line), format, list);
	length = strlen(line);
	printf("ath10k%s: %s%s", kind, line, length != 0 && line[length - 1] == '\n' ? "" : "\n");
}

void
ath10k_info(struct ath10k *ar, const char *format, ...)
{
	va_list list;

	va_start(list, format);
	driver_says("", format, list);
	va_end(list);
}

static void
driver_complains(const char *kind, const char *format, va_list list)
{
	char line[320];

	vsnprintf(line, sizeof(line), format, list);
	lx_tell("ath10k %s: %s%s", kind, line, line[0] != 0 && line[strlen(line) - 1] == '\n' ? "" : "\n");
}

void
ath10k_warn(struct ath10k *ar, const char *format, ...)
{
	va_list list;

	va_start(list, format);
	driver_complains("WARNS", format, list);
	va_end(list);
}

void
ath10k_err(struct ath10k *ar, const char *format, ...)
{
	va_list list;

	va_start(list, format);
	driver_complains("ERROR", format, list);
	va_end(list);
}

void
ath10k_debug_print_hwfw_info(struct ath10k *ar)
{
	ath10k_info(ar, "%s target 0x%08x chip_id 0x%08x sub %04x:%04x\n",
	    ar->hw_params.name, ar->target_version, ar->chip_id, ar->id.subsystem_vendor, ar->id.subsystem_device);
	ath10k_info(ar, "firmware ver %s api %d htt-ver %d.%d wmi-op %d htt-op %d\n",
	    ar->hw->wiphy->fw_version, ar->fw_api, ar->htt.target_version_major, ar->htt.target_version_minor,
	    ar->normal_mode_fw.fw_file.wmi_op_version, ar->normal_mode_fw.fw_file.htt_op_version);
}

void
ath10k_debug_print_board_info(struct ath10k *ar)
{
}

void
ath10k_debug_print_boot_info(struct ath10k *ar)
{
}

/* ---- Small LinuxKPI / FreeBSD / ath helpers needed by ath10k ---- */

const unsigned char rfc1042_header[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };

void
DELAY(int usec)
{
	unsigned long long until = lx_os_nanoseconds() + (unsigned long long)(usec > 0 ? usec : 1) * 1000ULL;
	while (lx_os_nanoseconds() < until) {
		__asm__ volatile("yield" ::: "memory");
	}
}

void
nanouptime(struct timespec *ts)
{
	unsigned long long ns = lx_os_nanoseconds();
	ts->tv_sec = (time_t)(ns / 1000000000ULL);
	ts->tv_nsec = (long)(ns % 1000000000ULL);
}

struct net_device *
linuxkpi_alloc_netdev(size_t priv_size, const char *name, uint32_t assign_type, void (*setup)(struct net_device *))
{
	struct net_device *ndev = kzalloc(sizeof(*ndev) + priv_size, GFP_KERNEL);
	if (ndev != NULL && setup != NULL) {
		setup(ndev);
	}
	return (ndev);
}

void
linuxkpi_free_netdev(struct net_device *ndev)
{
	kfree(ndev);
}

void linuxkpi_napi_enable(struct napi_struct *napi) {}
void linuxkpi_napi_disable(struct napi_struct *napi) {}
void linuxkpi_napi_synchronize(struct napi_struct *napi) {}

struct sk_buff *
linuxkpi_skb_copy(const struct sk_buff *skb, gfp_t gfp)
{
	if (skb == NULL) {
		return (NULL);
	}
	size_t head = (size_t)(skb->data - skb->head);
	struct sk_buff *copy = dev_alloc_skb(head + skb->len + 64);
	if (copy == NULL) {
		return (NULL);
	}
	skb_reserve(copy, (int)head);
	memcpy(skb_put(copy, skb->len), skb->data, skb->len);
	memcpy(copy->cb, skb->cb, sizeof(copy->cb));
	return (copy);
}

void *
lkpi_devres_alloc(void (*release)(struct device *, void *), size_t size, gfp_t gfp)
{
	return (kzalloc(size, gfp));
}

void lkpi_devres_add(struct device *dev, void *res) {}
void lkpi_devm_kmalloc_release(struct device *dev, void *res) { kfree(res); }

uint8_t
linuxkpi_ieee80211_get_tid(struct ieee80211_hdr *hdr, bool qos)
{
	u16 fc = le16_to_cpu(hdr->frame_control);
	if ((fc & (IEEE80211_FCTL_FTYPE | IEEE80211_STYPE_QOS_DATA)) == (IEEE80211_FTYPE_DATA | IEEE80211_STYPE_QOS_DATA)) {
		const u8 *qc = ieee80211_get_qos_ctl(hdr);
		return (qc[0] & IEEE80211_QOS_CTL_TID_MASK);
	}
	return (0);
}

void linuxkpi_ieee80211_stop_queue(struct ieee80211_hw *hw, int q) {}
void linuxkpi_ieee80211_wake_queue(struct ieee80211_hw *hw, int q) {}
void linuxkpi_ieee80211_txq_schedule_start(struct ieee80211_hw *hw, uint8_t ac) {}
struct ieee80211_txq *linuxkpi_ieee80211_next_txq(struct ieee80211_hw *hw, uint8_t ac) { return (NULL); }
void linuxkpi_ieee80211_schedule_txq(struct ieee80211_hw *hw, struct ieee80211_txq *txq, bool force) {}
struct sk_buff *linuxkpi_ieee80211_tx_dequeue(struct ieee80211_hw *hw, struct ieee80211_txq *txq) { return (NULL); }
void
linuxkpi_ieee80211_txq_get_depth(struct ieee80211_txq *txq, unsigned long *frame_cnt, unsigned long *byte_cnt)
{
	if (frame_cnt) *frame_cnt = 0;
	if (byte_cnt)  *byte_cnt = 0;
}

uint32_t
linuxkpi_cfg80211_calculate_bitrate(struct rate_info *rate)
{
	return (rate ? (uint32_t)rate->legacy : 0u);
}

struct linuxkpi_ieee80211_regdomain *
lkpi_get_linuxkpi_ieee80211_regdomain(size_t n_rules)
{
	return (kzalloc(sizeof(struct linuxkpi_ieee80211_regdomain) + n_rules * sizeof(struct ieee80211_reg_rule), GFP_KERNEL));
}

static struct reg_dmn_pair_mapping g_default_regpair = {
	.reg_domain   = 0x64, /* WOR0_WORLD */
	.reg_5ghz_ctl = 0x10, /* CTL_FCC */
	.reg_2ghz_ctl = 0x10, /* CTL_FCC */
};

int
ath_regd_init(struct ath_regulatory *reg, struct wiphy *wiphy,
    void (*reg_notifier)(struct wiphy *wiphy, struct regulatory_request *request))
{
	if (reg) {
		reg->country_code = CTRY_DEFAULT;
		reg->alpha2[0] = '0';
		reg->alpha2[1] = '0';
		reg->current_rd = 0x64;
		reg->regpair = &g_default_regpair;
	}
	return (0);
}

void
ath_reg_notifier_apply(struct wiphy *wiphy, struct regulatory_request *request, struct ath_regulatory *reg)
{
}

bool
ath_is_world_regd(struct ath_regulatory *reg)
{
	return (true);
}

const void *
of_get_property(const struct device_node *np, const char *name, int *lenp)
{
	if (lenp) *lenp = 0;
	return (NULL);
}

int
of_property_read_string(const struct device_node *np, const char *name, const char **out)
{
	return (-EINVAL);
}

int
linuxkpi_device_get_mac_address(struct device *dev, char *address)
{
	return (lx_os_radio_address((unsigned char *)address) ? 0 : -ENOENT);
}

/* ---- WCN3990 SNOC Copy Engine tables & HIF (matches Linux ath10k/snoc.c) ---- */

struct lx_snoc_pipe {
	struct ath10k_ce_pipe *ce_hdl;
	uint8_t                pipe_num;
	struct ath10k         *ar;
	size_t                 buf_sz;
};

struct lx_snoc {
	struct ath10k_ce       ce;
	struct ath10k         *ar;
	void __iomem          *mem;
	struct lx_snoc_pipe    pipes[CE_COUNT_MAX];
	struct mutex           ce_poll_lock;
	volatile bool          mission;
	volatile bool          polling;
	volatile bool          poll_alive;
	unsigned long long     poll_cycles;
	unsigned long long     rx_pkts;
	unsigned long long     tx_pkts;
};

static inline struct lx_snoc *
lx_snoc_of(struct ath10k *ar)
{
	return ((struct lx_snoc *)ar->drv_priv);
}

static void lx_snoc_htc_tx_cb(struct ath10k_ce_pipe *ce_state);
static void lx_snoc_htt_tx_cb(struct ath10k_ce_pipe *ce_state);
static void lx_snoc_htc_rx_cb(struct ath10k_ce_pipe *ce_state);
static void lx_snoc_htt_rx_cb(struct ath10k_ce_pipe *ce_state);
static void lx_snoc_htt_htc_rx_cb(struct ath10k_ce_pipe *ce_state);
static void lx_snoc_pktlog_rx_cb(struct ath10k_ce_pipe *ce_state);

static struct ce_attr host_ce_config_wlan[CE_COUNT_MAX] = {
	/* All polled host CEs set CE_ATTR_DIS_INTR so ath10k reads SRRI/DRRI from DDR (rri_on_ddr)
	 * instead of MMIO registers, preventing SError bus faults when WCN3990 clock-gates idle CEs. */
	/* CE0: host->target HTC control */
	{ .flags = CE_ATTR_FLAGS | CE_ATTR_DIS_INTR, .src_nentries = 16, .src_sz_max = 2048, .dest_nentries = 0, .send_cb = lx_snoc_htc_tx_cb },
	/* CE1: target->host HTT + HTC control */
	{ .flags = CE_ATTR_FLAGS | CE_ATTR_DIS_INTR, .src_nentries = 0, .src_sz_max = 2048, .dest_nentries = 256, .recv_cb = lx_snoc_htt_htc_rx_cb },
	/* CE2: target->host WMI */
	{ .flags = CE_ATTR_FLAGS | CE_ATTR_DIS_INTR, .src_nentries = 0, .src_sz_max = 2048, .dest_nentries = 64, .recv_cb = lx_snoc_htc_rx_cb },
	/* CE3: host->target WMI */
	{ .flags = CE_ATTR_FLAGS | CE_ATTR_DIS_INTR, .src_nentries = 32, .src_sz_max = 2048, .dest_nentries = 0, .send_cb = lx_snoc_htc_tx_cb },
	/* CE4: host->target HTT */
	{ .flags = CE_ATTR_FLAGS | CE_ATTR_DIS_INTR, .src_nentries = 512, .src_sz_max = 256, .dest_nentries = 0, .send_cb = lx_snoc_htt_tx_cb },
	/* CE5: target->host HTT */
	{ .flags = CE_ATTR_FLAGS | CE_ATTR_DIS_INTR, .src_nentries = 0, .src_sz_max = 512, .dest_nentries = 256, .recv_cb = lx_snoc_htt_rx_cb },
	/* CE6: target autonomous hif_memcpy */
	{ .flags = CE_ATTR_FLAGS | CE_ATTR_DIS_INTR, .src_nentries = 0, .src_sz_max = 0, .dest_nentries = 0 },
	/* CE7: diagnostic */
	{ .flags = CE_ATTR_FLAGS | CE_ATTR_DIS_INTR, .src_nentries = 2, .src_sz_max = 2048, .dest_nentries = 2 },
	/* CE8: target to uMC */
	{ .flags = CE_ATTR_FLAGS | CE_ATTR_DIS_INTR, .src_nentries = 0, .src_sz_max = 2048, .dest_nentries = 64 },
	/* CE9: target->host HTT */
	{ .flags = CE_ATTR_FLAGS | CE_ATTR_DIS_INTR, .src_nentries = 0, .src_sz_max = 2048, .dest_nentries = 256, .recv_cb = lx_snoc_htt_htc_rx_cb },
	/* CE10: target->host HTT */
	{ .flags = CE_ATTR_FLAGS | CE_ATTR_DIS_INTR, .src_nentries = 0, .src_sz_max = 2048, .dest_nentries = 256, .recv_cb = lx_snoc_htt_htc_rx_cb },
	/* CE11: target->host PKTLOG */
	{ .flags = CE_ATTR_FLAGS | CE_ATTR_DIS_INTR, .src_nentries = 0, .src_sz_max = 2048, .dest_nentries = 64, .recv_cb = lx_snoc_pktlog_rx_cb },
};

static const struct ce_service_to_pipe target_service_to_ce_map_wlan[] = {
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_WMI_DATA_VO), __cpu_to_le32(PIPEDIR_OUT), __cpu_to_le32(3) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_WMI_DATA_VO), __cpu_to_le32(PIPEDIR_IN),  __cpu_to_le32(2) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_WMI_DATA_BK), __cpu_to_le32(PIPEDIR_OUT), __cpu_to_le32(3) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_WMI_DATA_BK), __cpu_to_le32(PIPEDIR_IN),  __cpu_to_le32(2) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_WMI_DATA_BE), __cpu_to_le32(PIPEDIR_OUT), __cpu_to_le32(3) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_WMI_DATA_BE), __cpu_to_le32(PIPEDIR_IN),  __cpu_to_le32(2) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_WMI_DATA_VI), __cpu_to_le32(PIPEDIR_OUT), __cpu_to_le32(3) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_WMI_DATA_VI), __cpu_to_le32(PIPEDIR_IN),  __cpu_to_le32(2) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_WMI_CONTROL), __cpu_to_le32(PIPEDIR_OUT), __cpu_to_le32(3) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_WMI_CONTROL), __cpu_to_le32(PIPEDIR_IN),  __cpu_to_le32(2) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_RSVD_CTRL),   __cpu_to_le32(PIPEDIR_OUT), __cpu_to_le32(0) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_RSVD_CTRL),   __cpu_to_le32(PIPEDIR_IN),  __cpu_to_le32(2) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_TEST_RAW_STREAMS), __cpu_to_le32(PIPEDIR_OUT), __cpu_to_le32(0) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_TEST_RAW_STREAMS), __cpu_to_le32(PIPEDIR_IN),  __cpu_to_le32(2) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_HTT_DATA_MSG), __cpu_to_le32(PIPEDIR_OUT), __cpu_to_le32(4) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_HTT_DATA_MSG), __cpu_to_le32(PIPEDIR_IN),  __cpu_to_le32(1) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_TEST_RAW_STREAMS), __cpu_to_le32(PIPEDIR_OUT), __cpu_to_le32(5) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_HTT_DATA2_MSG), __cpu_to_le32(PIPEDIR_IN), __cpu_to_le32(9) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_HTT_DATA3_MSG), __cpu_to_le32(PIPEDIR_IN), __cpu_to_le32(10) },
	{ __cpu_to_le32(ATH10K_HTC_SVC_ID_HTT_LOG_MSG),   __cpu_to_le32(PIPEDIR_IN), __cpu_to_le32(11) },
	{ 0, 0, 0 },
};

static u32
lx_snoc_read32(struct ath10k *ar, u32 offset)
{
	struct lx_snoc *snoc = lx_snoc_of(ar);
	if (!snoc->mission || !snoc->mem || offset >= WCN3990_SNOC_SIZE) {
		return (0);
	}
	return (readl((const volatile uint8_t *)snoc->mem + offset));
}

static void
lx_snoc_write32(struct ath10k *ar, u32 offset, u32 value)
{
	struct lx_snoc *snoc = lx_snoc_of(ar);
	if (!snoc->mission || !snoc->mem || offset >= WCN3990_SNOC_SIZE) {
		return;
	}
	writel(value, (volatile uint8_t *)snoc->mem + offset);
}

static const struct ath10k_bus_ops lx_snoc_bus_ops = {
	.read32  = lx_snoc_read32,
	.write32 = lx_snoc_write32,
};

static int
lx_snoc_rx_post_buf(struct lx_snoc_pipe *pipe)
{
	struct ath10k_ce_pipe *ce_pipe = pipe->ce_hdl;
	struct ath10k *ar = pipe->ar;
	struct ath10k_ce *ce = ath10k_ce_priv(ar);
	struct sk_buff *skb = dev_alloc_skb(pipe->buf_sz);
	dma_addr_t paddr;
	int ret;

	if (!skb) {
		return (-ENOMEM);
	}
	paddr = dma_map_single(ar->dev, skb->data, skb->len + skb_tailroom(skb), DMA_FROM_DEVICE);
	if (dma_mapping_error(ar->dev, paddr)) {
		dev_kfree_skb_any(skb);
		return (-EIO);
	}
	ATH10K_SKB_RXCB(skb)->paddr = paddr;
	spin_lock_bh(&ce->ce_lock);
	ret = ce_pipe->ops->ce_rx_post_buf(ce_pipe, skb, paddr);
	spin_unlock_bh(&ce->ce_lock);
	if (ret) {
		dma_unmap_single(ar->dev, paddr, skb->len + skb_tailroom(skb), DMA_FROM_DEVICE);
		dev_kfree_skb_any(skb);
	}
	return (ret);
}

static void
lx_snoc_rx_post_pipe(struct lx_snoc_pipe *pipe)
{
	struct ath10k *ar = pipe->ar;
	struct ath10k_ce *ce = ath10k_ce_priv(ar);
	struct ath10k_ce_pipe *ce_pipe = pipe->ce_hdl;
	int num;

	if (pipe->buf_sz == 0 || !ce_pipe->dest_ring) {
		return;
	}
	spin_lock_bh(&ce->ce_lock);
	num = __ath10k_ce_rx_num_free_bufs(ce_pipe);
	spin_unlock_bh(&ce->ce_lock);
	while (num-- > 0) {
		if (lx_snoc_rx_post_buf(pipe) != 0) {
			break;
		}
	}
}

static void
lx_snoc_rx_post_all(struct ath10k *ar)
{
	struct lx_snoc *snoc = lx_snoc_of(ar);
	for (int i = 0; i < CE_COUNT; i++) {
		lx_snoc_rx_post_pipe(&snoc->pipes[i]);
	}
}

static void
lx_snoc_process_rx_cb(struct ath10k_ce_pipe *ce_state, void (*callback)(struct ath10k *ar, struct sk_buff *skb))
{
	struct ath10k *ar = ce_state->ar;
	struct lx_snoc *snoc = lx_snoc_of(ar);
	struct lx_snoc_pipe *pipe = &snoc->pipes[ce_state->id];
	struct sk_buff_head list;
	struct sk_buff *skb;
	void *ctx;
	unsigned int nbytes, max_nbytes;
	int got = 0;

	__skb_queue_head_init(&list);
	while (ath10k_ce_completed_recv_next(ce_state, &ctx, &nbytes) == 0) {
		skb = ctx;
		max_nbytes = skb->len + skb_tailroom(skb);
		dma_unmap_single(ar->dev, ATH10K_SKB_RXCB(skb)->paddr, max_nbytes, DMA_FROM_DEVICE);
		if (nbytes > max_nbytes) {
			dev_kfree_skb_any(skb);
			got++;
			continue;
		}
		skb_put(skb, nbytes);
		__skb_queue_tail(&list, skb);
		snoc->rx_pkts++;
		got++;
	}
	while ((skb = __skb_dequeue(&list)) != NULL) {
		callback(ar, skb);
	}
	if (got > 0) {
		lx_snoc_rx_post_pipe(pipe);
	}
}

static void lx_snoc_htc_rx_cb(struct ath10k_ce_pipe *ce_state)
{
	lx_snoc_process_rx_cb(ce_state, ath10k_htc_rx_completion_handler);
}

static void lx_snoc_htt_htc_rx_cb(struct ath10k_ce_pipe *ce_state)
{
	struct ath10k_ce *ce = ath10k_ce_priv(ce_state->ar);
	lx_snoc_htt_tx_cb(&ce->ce_states[CE_POLL_PIPE]);
	lx_snoc_process_rx_cb(ce_state, ath10k_htc_rx_completion_handler);
}

static void lx_snoc_pktlog_rx_cb(struct ath10k_ce_pipe *ce_state)
{
	lx_snoc_process_rx_cb(ce_state, ath10k_htc_rx_completion_handler);
}

static void lx_snoc_htt_rx_deliver(struct ath10k *ar, struct sk_buff *skb)
{
	skb_pull(skb, sizeof(struct ath10k_htc_hdr));
	ath10k_htt_t2h_msg_handler(ar, skb);
}

static void lx_snoc_htt_rx_cb(struct ath10k_ce_pipe *ce_state)
{
	struct ath10k_ce *ce = ath10k_ce_priv(ce_state->ar);
	lx_snoc_htt_tx_cb(&ce->ce_states[CE_POLL_PIPE]);
	lx_snoc_process_rx_cb(ce_state, lx_snoc_htt_rx_deliver);
}

static void lx_snoc_htc_tx_cb(struct ath10k_ce_pipe *ce_state)
{
	struct ath10k *ar = ce_state->ar;
	struct lx_snoc *snoc = lx_snoc_of(ar);
	struct sk_buff_head list;
	struct sk_buff *skb;

	__skb_queue_head_init(&list);
	while (ath10k_ce_completed_send_next(ce_state, (void **)&skb) == 0) {
		if (!skb) continue;
		__skb_queue_tail(&list, skb);
		snoc->tx_pkts++;
	}
	while ((skb = __skb_dequeue(&list)) != NULL) {
		ath10k_htc_tx_completion_handler(ar, skb);
	}
}

static void lx_snoc_htt_tx_cb(struct ath10k_ce_pipe *ce_state)
{
	struct ath10k *ar = ce_state->ar;
	struct lx_snoc *snoc = lx_snoc_of(ar);
	struct sk_buff *skb;

	while (ath10k_ce_completed_send_next(ce_state, (void **)&skb) == 0) {
		if (!skb) continue;
		dma_unmap_single(ar->dev, ATH10K_SKB_CB(skb)->paddr, skb->len, DMA_TO_DEVICE);
		ath10k_htt_hif_tx_complete(ar, skb);
		snoc->tx_pkts++;
	}
}

static void
lx_snoc_poll_thread(void *arg)
{
	struct ath10k *ar = arg;
	struct lx_snoc *snoc = lx_snoc_of(ar);

	while (snoc->polling) {
		if (snoc->mission) {
			mutex_lock(&snoc->ce_poll_lock);
			if (snoc->mission) {
				struct ath10k_ce *ce = ath10k_ce_priv(ar);
				/* Poll strictly via DDR (dest_ring desc->nbytes and vaddr_rri[ce_id]):
				 * NEVER touch sleepable CE MMIO registers when idle, or WCN3990 raises SError! */
				for (int ce_id = 0; ce_id < CE_COUNT; ce_id++) {
					struct ath10k_ce_pipe *ce_state = &ce->ce_states[ce_id];
					if (ce_state->recv_cb && ce_state->dest_ring &&
					    ce_state->dest_ring->base_addr_owner_space) {
						struct ce_desc_64 *base = ce_state->dest_ring->base_addr_owner_space;
						if (base[ce_state->dest_ring->sw_index].nbytes != 0) {
							ce_state->recv_cb(ce_state);
						}
					}
					if (ce_state->send_cb && ce_state->src_ring && ce->vaddr_rri) {
						unsigned int rri = ce->vaddr_rri[ce_id] & ce_state->src_ring->nentries_mask;
						if (rri != ce_state->src_ring->sw_index) {
							ce_state->send_cb(ce_state);
						}
					}
				}
				/* Drain HTT RX/TX NAPI completions (data frames, EAPOL 4-way handshake, DHCP, IP) */
				if (ar->htt.rx_ring.netbufs_ring != NULL &&
				    (!skb_queue_empty(&ar->htt.rx_in_ord_compl_q) ||
				     !skb_queue_empty(&ar->htt.rx_msdus_q) ||
				     atomic_read(&ar->htt.num_mpdus_ready) > 0 ||
				     !kfifo_is_empty(&ar->htt.txdone_fifo))) {
					ath10k_htt_txrx_compl_task(ar, 64);
				}
				snoc->poll_cycles++;
			}
			mutex_unlock(&snoc->ce_poll_lock);
		}
		lx_pause_ms(1);
	}
	snoc->poll_alive = false;
	lx_os_lock();
	lx_os_wakeup((const void *)&snoc->poll_alive);
	lx_os_unlock();
}

static void
lx_strip_txbf(struct ath10k *ar)
{
	/* WCN3990 WLAN.HL.1.0.1 crashes in wlan_txbf.c (PC=0xb00c8760) if ath10k sends
	 * WMI_TLV_VDEV_PARAM_TXBF before WMI_VDEV_UP. ath10k_wmi_event_service_ready_work()
	 * reloads ar->vht_cap_info on every WLAN_MODE(MISSION), so clear the 4 beamforming
	 * bits whenever they reappear (80 MHz VHT 802.11ac still works). */
	const u32 txbf_mask = IEEE80211_VHT_CAP_SU_BEAMFORMEE_CAPABLE |
	                      IEEE80211_VHT_CAP_MU_BEAMFORMEE_CAPABLE |
	                      IEEE80211_VHT_CAP_SU_BEAMFORMER_CAPABLE |
	                      IEEE80211_VHT_CAP_MU_BEAMFORMER_CAPABLE;
	if (ar == NULL) {
		return;
	}
	if (ar->vht_cap_info & txbf_mask) {
		ar->vht_cap_info &= ~txbf_mask;
	}
	if (ar->hw && ar->hw->wiphy && ar->hw->wiphy->bands[NL80211_BAND_5GHZ] &&
	    (ar->hw->wiphy->bands[NL80211_BAND_5GHZ]->vht_cap.cap & txbf_mask)) {
		ar->hw->wiphy->bands[NL80211_BAND_5GHZ]->vht_cap.cap &= ~txbf_mask;
	}
}

static int
lx_snoc_hif_tx_sg(struct ath10k *ar, u8 pipe_id, struct ath10k_hif_sg_item *items, int n_items)
{
	struct lx_snoc *snoc = lx_snoc_of(ar);
	struct ath10k_ce *ce = ath10k_ce_priv(ar);
	struct ath10k_ce_pipe *ce_pipe = snoc->pipes[pipe_id].ce_hdl;
	int err, i;

	lx_strip_txbf(ar);

	spin_lock_bh(&ce->ce_lock);
	for (i = 0; i < n_items - 1; i++) {
		err = ath10k_ce_send_nolock(ce_pipe, items[i].transfer_context, items[i].paddr,
		    items[i].len, items[i].transfer_id, CE_SEND_FLAG_GATHER);
		if (err) goto err;
	}
	err = ath10k_ce_send_nolock(ce_pipe, items[i].transfer_context, items[i].paddr,
	    items[i].len, items[i].transfer_id, 0);
	if (err) goto err;
	spin_unlock_bh(&ce->ce_lock);
	return (0);
err:
	for (; i > 0; i--) {
		__ath10k_ce_send_revert(ce_pipe);
	}
	spin_unlock_bh(&ce->ce_lock);
	return (err);
}

static int
lx_snoc_hif_get_target_info(struct ath10k *ar, struct bmi_target_info *target_info)
{
	target_info->version = ATH10K_HW_WCN3990;
	target_info->type = ATH10K_HW_WCN3990;
	return (0);
}

static u16
lx_snoc_hif_get_free_queue_number(struct ath10k *ar, u8 pipe)
{
	return (ath10k_ce_num_free_src_entries(lx_snoc_of(ar)->pipes[pipe].ce_hdl));
}

static void
lx_snoc_hif_send_complete_check(struct ath10k *ar, u8 pipe, int force)
{
	struct ath10k_ce *ce = ath10k_ce_priv(ar);
	struct ath10k_ce_pipe *ce_state = &ce->ce_states[pipe];
	if (!force && lx_snoc_hif_get_free_queue_number(ar, pipe) > (host_ce_config_wlan[pipe].src_nentries >> 1)) {
		return;
	}
	if (ce_state->send_cb) {
		ce_state->send_cb(ce_state);
	}
}

static int
lx_snoc_hif_map_service_to_pipe(struct ath10k *ar, u16 service_id, u8 *ul_pipe, u8 *dl_pipe)
{
	bool ul_set = false, dl_set = false;
	for (unsigned i = 0; i < ARRAY_SIZE(target_service_to_ce_map_wlan); i++) {
		const struct ce_service_to_pipe *e = &target_service_to_ce_map_wlan[i];
		if (__le32_to_cpu(e->service_id) != service_id) continue;
		switch (__le32_to_cpu(e->pipedir)) {
		case PIPEDIR_IN:
			*dl_pipe = (u8)__le32_to_cpu(e->pipenum);
			dl_set = true;
			break;
		case PIPEDIR_OUT:
			*ul_pipe = (u8)__le32_to_cpu(e->pipenum);
			ul_set = true;
			break;
		case PIPEDIR_INOUT:
			*dl_pipe = *ul_pipe = (u8)__le32_to_cpu(e->pipenum);
			dl_set = ul_set = true;
			break;
		}
	}
	return (ul_set && dl_set ? 0 : -ENOENT);
}

static void
lx_snoc_hif_get_default_pipe(struct ath10k *ar, u8 *ul_pipe, u8 *dl_pipe)
{
	(void)lx_snoc_hif_map_service_to_pipe(ar, ATH10K_HTC_SVC_ID_RSVD_CTRL, ul_pipe, dl_pipe);
}

static void
lx_snoc_buffer_cleanup(struct ath10k *ar)
{
	struct lx_snoc *snoc = lx_snoc_of(ar);
	for (int p = 0; p < CE_COUNT; p++) {
		struct lx_snoc_pipe *sp = &snoc->pipes[p];
		if (!sp->buf_sz) continue;
		struct ath10k_ce_ring *dr = sp->ce_hdl->dest_ring;
		if (dr) {
			for (unsigned i = 0; i < dr->nentries; i++) {
				struct sk_buff *skb = dr->per_transfer_context[i];
				if (!skb) continue;
				dr->per_transfer_context[i] = NULL;
				dma_unmap_single(ar->dev, ATH10K_SKB_RXCB(skb)->paddr, skb->len + skb_tailroom(skb), DMA_FROM_DEVICE);
				dev_kfree_skb_any(skb);
			}
		}
		struct ath10k_ce_ring *sr = sp->ce_hdl->src_ring;
		if (sr) {
			for (unsigned i = 0; i < sr->nentries; i++) {
				struct sk_buff *skb = sr->per_transfer_context[i];
				if (!skb) continue;
				sr->per_transfer_context[i] = NULL;
				ath10k_htc_tx_completion_handler(ar, skb);
			}
		}
	}
}

static int
lx_snoc_hif_start(struct ath10k *ar)
{
	struct lx_snoc *snoc = lx_snoc_of(ar);

	lx_snoc_rx_post_all(ar);
	if (!snoc->poll_alive) {
		snoc->polling = true;
		snoc->poll_alive = true;
		if (lx_os_thread("wcn3990-ce", lx_snoc_poll_thread, ar) != 0) {
			snoc->polling = false;
			snoc->poll_alive = false;
			return (-ENOMEM);
		}
	}
	return (0);
}

static void
lx_snoc_hif_stop(struct ath10k *ar)
{
	struct lx_snoc *snoc = lx_snoc_of(ar);

	if (snoc->poll_alive) {
		snoc->polling = false;
		lx_os_lock();
		while (snoc->poll_alive) {
			lx_os_sleep((const void *)&snoc->poll_alive, 100000000ULL);
		}
		lx_os_unlock();
	}
	lx_snoc_buffer_cleanup(ar);
}

static int
lx_snoc_hif_power_up(struct ath10k *ar, enum ath10k_firmware_mode fw_mode)
{
	struct lx_snoc *snoc = lx_snoc_of(ar);
	int ret;

	ret = lx_os_wcn3990_mode(1);
	if (ret != 0) {
		ath10k_err(ar, "wcn3990 QMI MISSION mode failed: %d\n", ret);
		return (-EIO);
	}
	snoc->mission = true;
	ath10k_ce_alloc_rri(ar);
	for (int i = 0; i < CE_COUNT; i++) {
		ret = ath10k_ce_init_pipe(ar, i, &host_ce_config_wlan[i]);
		if (ret) {
			ath10k_err(ar, "failed to init CE pipe %d: %d\n", i, ret);
			ath10k_ce_free_rri(ar);
			snoc->mission = false;
			lx_os_wcn3990_mode(0);
			return (ret);
		}
	}
	ath10k_ce_enable_interrupts(ar);
	return (0);
}

static void
lx_snoc_hif_power_down(struct ath10k *ar)
{
	struct lx_snoc *snoc = lx_snoc_of(ar);

	mutex_lock(&snoc->ce_poll_lock);
	if (snoc->mission) {
		snoc->mission = false;
		ath10k_ce_free_rri(ar);
	}
	mutex_unlock(&snoc->ce_poll_lock);
	lx_os_wcn3990_mode(0);
}

static int
lx_snoc_hif_set_target_log_mode(struct ath10k *ar, u8 fw_log_mode)
{
	return (0);
}

static const struct ath10k_hif_ops lx_snoc_hif_ops = {
	.read32                  = lx_snoc_read32,
	.write32                 = lx_snoc_write32,
	.start                   = lx_snoc_hif_start,
	.stop                    = lx_snoc_hif_stop,
	.map_service_to_pipe     = lx_snoc_hif_map_service_to_pipe,
	.get_default_pipe        = lx_snoc_hif_get_default_pipe,
	.power_up                = lx_snoc_hif_power_up,
	.power_down              = lx_snoc_hif_power_down,
	.tx_sg                   = lx_snoc_hif_tx_sg,
	.send_complete_check     = lx_snoc_hif_send_complete_check,
	.get_free_queue_number   = lx_snoc_hif_get_free_queue_number,
	.get_target_info         = lx_snoc_hif_get_target_info,
	.set_target_log_mode     = lx_snoc_hif_set_target_log_mode,
};

/* ---- Management RX filter (deduplicate late/retried 802.11 Auth responses) ---- */

extern void linuxkpi_ieee80211_rx(struct ieee80211_hw *, struct sk_buff *,
    struct ieee80211_sta *, struct napi_struct *, struct list_head *);

void
ath10k_lx_rx(struct ieee80211_hw *hw, struct sk_buff *skb,
    struct ieee80211_sta *sta, struct napi_struct *napi, struct list_head *list)
{
	static uint8_t last_auth_ta[6];
	static unsigned long long last_auth_ns;
	const uint8_t *f = skb->data;

	if (hw != NULL) {
		lx_strip_txbf(hw->priv);
	}
	if (skb->len >= 30 && f[0] == 0xb0) {
		unsigned step = f[26] | ((unsigned)f[27] << 8);
		unsigned status = f[28] | ((unsigned)f[29] << 8);
		if (step == 2 && status == 0) {
			unsigned long long now = lx_os_nanoseconds();
			if (last_auth_ns != 0 && now - last_auth_ns < 1500000000ULL &&
			    memcmp(last_auth_ta, f + 10, 6) == 0) {
				/* Late/retransmitted Auth-accept would confuse lx_80211 while waiting for Assoc-resp. */
				dev_kfree_skb_any(skb);
				return;
			}
			memcpy(last_auth_ta, f + 10, 6);
			last_auth_ns = now;
		}
	} else if (skb->len >= 26 && (f[0] == 0x10 || f[0] == 0xc0 || f[0] == 0xa0)) {
		/* Assoc response, deauth, or disassoc: allow immediate re-authentication. */
		last_auth_ns = 0;
	}
	linuxkpi_ieee80211_rx(hw, skb, sta, napi, list);
}

/* ---- Exported entries for drivers/wifi/hakios.lx.c ---- */

static struct ath10k *volatile g_driver;

int
lx_prepare(void)
{
	return (lx_base_init() != 0 || lx_pool_init() != 0 ? ENOMEM : 0);
}

int
lx_start(void)
{
	static struct device device;
	static struct device_node node;
	struct ath10k *ar;
	struct lx_snoc *snoc;
	struct ath10k_bus_params bus_params;
	unsigned long long began;
	int ret;

	if (lx_prepare() != 0) {
		lx_tell("lx-ath10k: lx_prepare failed (no thread or DMA pool)\n");
		return (ENOMEM);
	}
	ath10k_frame_mode = ATH10K_HW_TXRX_ETHERNET;
	device.of_node = &node;
	device.kobj.name = "wcn3990";

	ar = ath10k_core_create(sizeof(*snoc), &device, ATH10K_BUS_SNOC, ATH10K_HW_WCN3990, &lx_snoc_hif_ops);
	if (ar == NULL) {
		lx_tell("lx-ath10k: ath10k_core_create failed\n");
		return (ENOMEM);
	}
	snoc = lx_snoc_of(ar);
	bzero(snoc, sizeof(*snoc));
	snoc->ar = ar;
	mutex_init(&snoc->ce_poll_lock);
	snoc->mem = lx_os_map_registers(WCN3990_SNOC_PHYS, WCN3990_SNOC_SIZE);
	if (!snoc->mem) {
		lx_tell("lx-ath10k: failed to map SNOC 0x%llx\n", WCN3990_SNOC_PHYS);
		ath10k_core_destroy(ar);
		return (ENOMEM);
	}
	ar->ce_priv = &snoc->ce;
	snoc->ce.bus_ops = &lx_snoc_bus_ops;
	spin_lock_init(&snoc->ce.ce_lock);

	for (int i = 0; i < CE_COUNT; i++) {
		snoc->pipes[i].ce_hdl = &snoc->ce.ce_states[i];
		snoc->pipes[i].pipe_num = (uint8_t)i;
		snoc->pipes[i].ar = ar;
		snoc->pipes[i].buf_sz = host_ce_config_wlan[i].src_sz_max;
		ret = ath10k_ce_alloc_pipe(ar, i, &host_ce_config_wlan[i]);
		if (ret) {
			lx_tell("lx-ath10k: ath10k_ce_alloc_pipe(%d) failed: %d\n", i, ret);
			ath10k_core_destroy(ar);
			return (-ret);
		}
	}

	bzero(&bus_params, sizeof(bus_params));
	bus_params.dev_type = ATH10K_DEV_TYPE_LL;
	bus_params.chip_id = 0x40050000u; /* WCN3990 soc_id from QMI CAP */

	lx_tell("lx-ath10k: starting ath10k_core_register for WCN3990 SNOC...\n");
	ret = ath10k_core_register(ar, &bus_params);
	if (ret) {
		lx_tell("lx-ath10k: ath10k_core_register failed: %d\n", ret);
		ath10k_core_destroy(ar);
		return (-ret);
	}

	began = lx_os_nanoseconds();
	while (!test_bit(ATH10K_FLAG_CORE_REGISTERED, &ar->dev_flags) &&
	    lx_os_nanoseconds() - began < 20000000000ULL) {
		lx_pause_ms(10);
	}
	if (!test_bit(ATH10K_FLAG_CORE_REGISTERED, &ar->dev_flags)) {
		lx_tell("lx-ath10k: core register TIMED OUT after %llu ms (polls=%llu rx=%llu tx=%llu)\n",
		    (lx_os_nanoseconds() - began) / 1000000ULL, snoc->poll_cycles, snoc->rx_pkts, snoc->tx_pkts);
		ath10k_core_unregister(ar);
		ath10k_core_destroy(ar);
		return (ETIMEDOUT);
	}
	lx_tell("lx-ath10k: WCN3990 REGISTERED in %llu ms (mac=%02x:%02x:%02x:%02x:%02x:%02x polls=%llu rx=%llu tx=%llu)!\n",
	    (lx_os_nanoseconds() - began) / 1000000ULL,
	    ar->mac_addr[0], ar->mac_addr[1], ar->mac_addr[2], ar->mac_addr[3], ar->mac_addr[4], ar->mac_addr[5],
	    snoc->poll_cycles, snoc->rx_pkts, snoc->tx_pkts);

	lx_strip_txbf(ar);

	g_driver = ar;
	if (lx_os_option("wifi_station")) {
		if ((ret = lx_station_offer()) == 0) {
			return (0);
		}
	} else if (lx_os_option("wifi_join")) {
		if ((ret = lx_station_join()) == 0) {
			if (lx_os_option("wifi_hold")) {
				lx_pause_ms(1000 * lx_os_option("wifi_hold"));
				lx_station_say();
			}
			return (0);
		}
	} else if (lx_os_option("wifi_scan")) {
		ret = lx_station_scan();
	} else {
		ret = 0;
	}
	lx_stop();
	return (ret);
}

void
lx_stop(void)
{
	struct ath10k *ar = g_driver;
	if (ar == NULL) {
		return;
	}
	g_driver = NULL;
	lx_station_withdraw();
	lx_station_leave();
	ath10k_core_unregister(ar);
	ath10k_core_destroy(ar);
	lx_tell("lx-ath10k: driver stopped cleanly\n");
}

int
lx_transmit(const unsigned char *frame, unsigned long length)
{
	return (g_driver != NULL ? lx_station_send(frame, length) : ENETDOWN);
}
