/* SPDX-License-Identifier: MIT */
/*
 * Option 1: Minimal Bare-Metal Cortex-R5F (mcu2_0 / 5c00000.r5f) VPAC0/VISS0
 * Hardware ISP Firmware.
 *
 * - Zero FreeRTOS, zero OpenVX, zero TIOVX, zero RPMSG.
 * - Compatible with STOCK UNMODIFIED sysfw.itb (uses MAIN_0_R5_0 host 35's
 *   default VPAC_TC1 External UTC channels echan 204..205 = UTC1 ch 0..1).
 * - Shares the exact same vpac_viss_hw.c engine as Option 2 (Pure Linux A72).
 */
#include <stdint.h>
#include <stddef.h>

#include "vpac_viss_hw.h"
#include "vpac_r5f_ipc.h"

/* Minimal Linux remoteproc resource table (ver=1, num=0) */
struct rproc_rsc_table {
	uint32_t ver;
	uint32_t num;
	uint32_t reserved[2];
};

__attribute__((section(".resource_table"), used))
const struct rproc_rsc_table resource_table = {
	.ver = 1U,
	.num = 0U,
	.reserved = { 0U, 0U },
};

/* Minimal freestanding memcpy/memset (zero libc dependency) */
void *memset(void *s, int c, size_t n)
{
	uint8_t *p = (uint8_t *)s;
	while (n--)
		*p++ = (uint8_t)c;
	return s;
}

void *memcpy(void *dst, const void *src, size_t n)
{
	uint8_t *d = (uint8_t *)dst;
	const uint8_t *s = (const uint8_t *)src;
	while (n--)
		*d++ = *s++;
	return dst;
}

/* Memory barriers & MMIO helpers */
static inline void dmb(void) { __asm__ volatile("dmb" ::: "memory"); }
static inline void dsb(void) { __asm__ volatile("dsb" ::: "memory"); }

static inline uint32_t rd32(uintptr_t a) { return *(volatile uint32_t *)a; }
static inline void wr32(uintptr_t a, uint32_t v) { *(volatile uint32_t *)a = v; }
static inline uint64_t rd64(uintptr_t a) { return *(volatile uint64_t *)a; }
static inline void wr64(uintptr_t a, uint64_t v) { *(volatile uint64_t *)a = v; }

static inline uint32_t rd_cycles(void)
{
	uint32_t c;
	__asm__ volatile("mrc p15, 0, %0, c9, c13, 0" : "=r"(c));
	return c;
}

static void delay_us(uint32_t us)
{
	uint32_t start = rd_cycles();
	uint32_t ticks = us * 1000U; /* Cortex-R5F @ 1000 MHz */
	while ((uint32_t)(rd_cycles() - start) < ticks)
		;
}

/* ---------------- Hardware constants (J721E MAIN_0_R5_0) ---------------- */

#define NAVSS_ID        199U
#define RINGACC_ID      211U
#define UDMAP_ID        212U
#define VPAC0_DEV_ID    290U

/* MAIN_0_R5_0 (mcu2_0) Secure Proxy threads (proven on BBAI-64) */
#define SPROXY_DATA_BASE 0x32C00000U
#define SPROXY_RT_BASE   0x32400000U
#define SPROXY_HOST_ID   35U
#define SPROXY_TX_THRD   63U
#define SPROXY_RX_THRD   61U

/* NAVSS RingAcc & UDMAP realtime register pages */
#define RING_RT(n)       (0x3C000000U + (uint32_t)(n) * 0x1000U)
#define RING_RT_DB       0x10U
#define RING_RT_OCC      0x18U
#define TCHAN_RT(n)      (0x35000000U + (uint32_t)(n) * 0x1000U)
#define TCHAN_RT_CTL     0x000U

/* VPAC0_DRU1 registers */
#define DRU1_BASE            0x0F300000U
#define DRU1_QUEUE_CFG(y)    (DRU1_BASE + 0x08000U + (uint32_t)(y) * 8U)
#define DRU1_CHNRT_CFG(j)    (DRU1_BASE + 0x40000U + (uint32_t)(j) * 0x100U + 0x00U)
#define DRU1_CHNRT_CHOES0(j) (DRU1_BASE + 0x40000U + (uint32_t)(j) * 0x100U + 0x20U)
#define DRU1_CHNRT_SCHED(j)  (DRU1_BASE + 0x40000U + (uint32_t)(j) * 0x100U + 0x60U)
#define DRU1_CHRT_CTL(j)     (DRU1_BASE + 0x60000U + (uint32_t)(j) * 0x100U + 0x00U)

/* TI-SCI message IDs and flags */
#define TISCI_MSG_SET_DEVICE_STATE      0x0200U
#define TISCI_MSG_RM_RING_CFG           0x1110U
#define TISCI_MSG_RM_UDMAP_TX_CH_CFG    0x1205U
#define TISCI_MSG_RM_PSIL_WRITE         0x1283U
#define TISCI_MSG_RM_GET_RESOURCE_RANGE 0x1500U

#define TISCI_FLAG_AOP                  (1U << 1)
#define TISCI_FLAG_ACK                  (1U << 1)

#define PSILCFG_REG_ENABLE              0x0002U
#define PSILCFG_REG_RT_ENABLE           0x0408U

#define RING_ELEMS                      16U
#define CH_VISS_IN                      0U
#define CH_VISS_OUT0                    1U
#define CH_VISS_OUT1                    2U
#define CH_MSC_IN                       3U
#define CH_MSC_OUT                      4U
#define NUM_CH                          5U

/* Uncached DMA structures in 0xA2001000 */
struct ring_buf {
	uint64_t entries[RING_ELEMS];
	uint64_t pad[16];
} __attribute__((aligned(256)));

struct r5f_dma_mem {
	struct vpac_trpd desc[NUM_CH];
	struct ring_buf  tx_ring[NUM_CH];
	struct ring_buf  cq_ring[NUM_CH];
};

/* ---------------- TI-SCI Wire Structs (exact Linux ti_sci.h ABI) ---------------- */

struct tisci_hdr {
	uint16_t type;
	uint8_t  host;
	uint8_t  seq;
	uint32_t flags;
} __attribute__((packed));

struct tisci_set_dev_req {
	struct tisci_hdr hdr;
	uint32_t id;
	uint32_t reserved;
	uint8_t  state;
} __attribute__((packed));

struct tisci_get_range_req {
	struct tisci_hdr hdr;
	uint16_t type;
	uint8_t  subtype;
	uint8_t  secondary_host;
} __attribute__((packed));

struct tisci_get_range_resp {
	struct tisci_hdr hdr;
	uint16_t range_start;
	uint16_t range_num;
	uint16_t range_start_sec;
	uint16_t range_num_sec;
} __attribute__((packed));

struct tisci_ring_cfg_req {
	struct tisci_hdr hdr;
	uint32_t valid_params;
	uint16_t nav_id;
	uint16_t index;
	uint32_t addr_lo;
	uint32_t addr_hi;
	uint32_t count;
	uint8_t  mode;
	uint8_t  size;
	uint8_t  order_id;
	uint16_t virtid;
	uint8_t  asel;
} __attribute__((packed));

struct tisci_udmap_tx_cfg_req {
	struct tisci_hdr hdr;
	uint32_t valid_params;
	uint16_t nav_id;
	uint16_t index;
	uint8_t  tx_pause_on_err;
	uint8_t  tx_filt_einfo;
	uint8_t  tx_filt_pswords;
	uint8_t  tx_atype;
	uint8_t  tx_chan_type;
	uint8_t  tx_supr_tdpkt;
	uint16_t tx_fetch_size;
	uint8_t  tx_credit_count;
	uint16_t txcq_qnum;
	uint8_t  tx_priority;
	uint8_t  tx_qos;
	uint8_t  tx_orderid;
	uint16_t fdepth;
	uint8_t  tx_sched_priority;
	uint8_t  tx_burst_size;
	uint8_t  tx_tdtype;
	uint8_t  extended_ch_type;
} __attribute__((packed));

struct tisci_psil_write_req {
	struct tisci_hdr hdr;
	uint32_t valid;
	uint16_t nav;
	uint16_t thread;
	uint16_t taddr;
	uint32_t data;
} __attribute__((packed));

static uint8_t g_sp_seq = 1U;

static int sproxy_xfer(const void *req, size_t rlen, void *resp, size_t plen)
{
	uintptr_t txd = SPROXY_DATA_BASE + SPROXY_TX_THRD * 0x1000U;
	uintptr_t rxd = SPROXY_DATA_BASE + SPROXY_RX_THRD * 0x1000U;
	uintptr_t txr = SPROXY_RT_BASE   + SPROXY_TX_THRD * 0x1000U;
	uintptr_t rxr = SPROXY_RT_BASE   + SPROXY_RX_THRD * 0x1000U;
	const uint8_t *p = (const uint8_t *)req;
	uint8_t *q = (uint8_t *)resp;
	uint32_t off, i;

	if (rd32(txr) & (1U << 31))
		return -1;
	while (rd32(rxr) & 0xffU) {
		for (off = 0x04U; off <= 0x3cU; off += 4U)
			(void)rd32(rxd + off);
	}
	for (off = 0x04U; off <= 0x3cU; off += 4U) {
		uint32_t w = 0U;
		size_t at = off - 0x04U;
		if (at < rlen) {
			size_t cp = rlen - at;
			if (cp > 4U) cp = 4U;
			memcpy(&w, p + at, cp);
		}
		dsb();
		wr32(txd + off, w);
	}
	for (i = 0U; i < 400000U; i++) {
		if (rd32(rxr) & 0xffU)
			break;
		delay_us(2U);
	}
	if (!(rd32(rxr) & 0xffU))
		return -2;
	for (off = 0x04U; off <= 0x3cU; off += 4U) {
		uint32_t w = rd32(rxd + off);
		size_t at = off - 0x04U;
		if (q && at < plen) {
			size_t cp = plen - at;
			if (cp > 4U) cp = 4U;
			memcpy(q + at, &w, cp);
		}
	}
	return 0;
}

static int tisci_set_device(uint32_t dev_id, uint8_t state)
{
	struct tisci_set_dev_req req;
	struct tisci_hdr resp;
	int ret;

	memset(&req, 0, sizeof(req));
	memset(&resp, 0, sizeof(resp));
	req.hdr.type = TISCI_MSG_SET_DEVICE_STATE;
	req.hdr.host = SPROXY_HOST_ID;
	req.hdr.seq  = g_sp_seq++;
	req.hdr.flags = TISCI_FLAG_AOP;
	req.id = dev_id;
	req.state = state;
	ret = sproxy_xfer(&req, sizeof(req), &resp, sizeof(resp));
	if (ret) return ret;
	return (resp.flags & TISCI_FLAG_ACK) ? 0 : -10;
}

static int tisci_get_range(uint16_t type, uint8_t subtype,
			   uint16_t *start, uint16_t *num)
{
	struct tisci_get_range_req req;
	struct tisci_get_range_resp resp;
	int ret;

	memset(&req, 0, sizeof(req));
	memset(&resp, 0, sizeof(resp));
	req.hdr.type = TISCI_MSG_RM_GET_RESOURCE_RANGE;
	req.hdr.host = SPROXY_HOST_ID;
	req.hdr.seq  = g_sp_seq++;
	req.hdr.flags = TISCI_FLAG_AOP;
	req.type = type;
	req.subtype = subtype;
	req.secondary_host = 0xffU;
	ret = sproxy_xfer(&req, sizeof(req), &resp, sizeof(resp));
	if (ret) return ret;
	if (!(resp.hdr.flags & TISCI_FLAG_ACK)) return -11;
	*start = resp.range_start;
	*num   = resp.range_num;
	return 0;
}

static int tisci_ring_cfg(uint16_t index, uint32_t phys_addr)
{
	struct tisci_ring_cfg_req req;
	struct tisci_hdr resp;
	int ret;

	memset(&req, 0, sizeof(req));
	memset(&resp, 0, sizeof(resp));
	req.hdr.type = TISCI_MSG_RM_RING_CFG;
	req.hdr.host = SPROXY_HOST_ID;
	req.hdr.seq  = g_sp_seq++;
	req.hdr.flags = TISCI_FLAG_AOP;
	req.valid_params = 0x1fU; /* addr_lo | addr_hi | count | mode | size */
	req.nav_id  = RINGACC_ID;
	req.index   = index;
	req.addr_lo = phys_addr;
	req.addr_hi = 0U;
	req.count   = RING_ELEMS;
	req.mode    = 0U; /* RING_MODE_RING */
	req.size    = 1U; /* 8-byte elements */
	ret = sproxy_xfer(&req, sizeof(req), &resp, sizeof(resp));
	if (ret) return ret;
	return (resp.flags & TISCI_FLAG_ACK) ? 0 : -12;
}

static int tisci_udmap_tx_cfg(uint16_t echan, uint16_t cq_ring)
{
	struct tisci_udmap_tx_cfg_req req;
	struct tisci_hdr resp;
	int ret;

	memset(&req, 0, sizeof(req));
	memset(&resp, 0, sizeof(resp));
	req.hdr.type = TISCI_MSG_RM_UDMAP_TX_CH_CFG;
	req.hdr.host = SPROXY_HOST_ID;
	req.hdr.seq  = g_sp_seq++;
	req.hdr.flags = TISCI_FLAG_AOP;
	/* atype(1) | chan_type(2) | fetch_size(3) | cq_qnum(4) | credit(12) | burst(14) */
	req.valid_params = (1U << 1) | (1U << 2) | (1U << 3) | (1U << 4) |
			   (1U << 12) | (1U << 14);
	req.nav_id          = UDMAP_ID;
	req.index           = echan;
	req.tx_atype        = 0U;
	req.tx_chan_type    = 10U; /* 3RDP_PBRR */
	req.tx_fetch_size   = 16U;
	req.tx_credit_count = 3U;
	req.txcq_qnum       = cq_ring;
	req.tx_burst_size   = 2U;  /* 128 bytes */
	ret = sproxy_xfer(&req, sizeof(req), &resp, sizeof(resp));
	if (ret) return ret;
	return (resp.flags & TISCI_FLAG_ACK) ? 0 : -13;
}

static int tisci_psil_write(uint16_t thrd, uint16_t taddr, uint32_t val)
{
	struct tisci_psil_write_req req;
	struct tisci_hdr resp;
	int ret;

	memset(&req, 0, sizeof(req));
	memset(&resp, 0, sizeof(resp));
	req.hdr.type = TISCI_MSG_RM_PSIL_WRITE;
	req.hdr.host = SPROXY_HOST_ID;
	req.hdr.seq  = g_sp_seq++;
	req.hdr.flags = TISCI_FLAG_AOP;
	req.valid  = 0xffffU;
	req.nav    = NAVSS_ID;
	req.thread = thrd;
	req.taddr  = taddr;
	req.data   = val;
	ret = sproxy_xfer(&req, sizeof(req), &resp, sizeof(resp));
	if (ret) return ret;
	return (resp.flags & TISCI_FLAG_ACK) ? 0 : -14;
}

static void drain_ring(uint16_t ring_idx)
{
	uint32_t occ = rd32(RING_RT(ring_idx) + RING_RT_OCC) & 0x1fffffU;
	if (occ)
		wr32(RING_RT(ring_idx) + RING_RT_DB, (uint32_t)(-(int32_t)occ));
}

static void utc_teardown_ch(uint16_t echan, uint16_t utc_ch,
			    uint16_t cq_ring, uint16_t psil_thrd)
{
	uint32_t i;

	tisci_psil_write(psil_thrd, PSILCFG_REG_ENABLE, (1U << 30));
	for (i = 0U; i < 500U; i++) {
		if (!(rd64(DRU1_CHRT_CTL(utc_ch)) & (1ULL << 31)))
			break;
		delay_us(10U);
	}
	wr32(TCHAN_RT(echan) + TCHAN_RT_CTL, 0U);
	tisci_psil_write(psil_thrd, PSILCFG_REG_RT_ENABLE, 0U);
	tisci_psil_write(psil_thrd, PSILCFG_REG_ENABLE, 0U);
	drain_ring(echan);
	drain_ring(cq_ring);
}

static int utc_setup_ch(struct r5f_dma_mem *dma, uint32_t c,
			uint16_t echan, uint16_t utc_ch,
			uint16_t cq_ring, uint16_t psil_thrd,
			uint32_t *tx_widx_out)
{
	int ret;

	/* Writing CHNRT_* on a channel that is still enabled raises a bus error */
	if (rd64(DRU1_CHRT_CTL(utc_ch)) & (1ULL << 31))
		utc_teardown_ch(echan, utc_ch, cq_ring, psil_thrd);
	if (rd64(DRU1_CHRT_CTL(utc_ch)) & (1ULL << 31))
		return -16;

	wr64(DRU1_CHNRT_CFG(utc_ch), (1ULL << 19)); /* PSI-L owner */
	wr64(DRU1_CHNRT_CHOES0(utc_ch), 0ULL);
	wr64(DRU1_CHNRT_SCHED(utc_ch), 0ULL);
	(void)rd64(DRU1_CHNRT_CFG(utc_ch));

	ret = tisci_ring_cfg(echan, (uint32_t)(uintptr_t)&dma->tx_ring[c]);
	if (ret) return ret;
	ret = tisci_ring_cfg(cq_ring, (uint32_t)(uintptr_t)&dma->cq_ring[c]);
	if (ret) return ret;
	ret = tisci_udmap_tx_cfg(echan, cq_ring);
	if (ret) return ret;
	ret = tisci_psil_write(psil_thrd, PSILCFG_REG_ENABLE, (1U << 31));
	if (ret) return ret;
	ret = tisci_psil_write(psil_thrd, PSILCFG_REG_RT_ENABLE, (1U << 31));
	if (ret) return ret;
	wr32(TCHAN_RT(echan) + TCHAN_RT_CTL, (1U << 31));
	*tx_widx_out = 0U;
	return 0;
}

void viss_udelay(viss_u32 us)
{
	delay_us(us);
}

/* Bring one engine back after a frame timeout; returns nonzero if it is stuck */
static uint32_t recover_hw(uint32_t engine, const struct r5f_dma_mem *dma,
			   const uint16_t ch_utc[NUM_CH], const uint16_t ch_cq[NUM_CH],
			   uint32_t first_ch, uint32_t num_ch)
{
	uint32_t c;

	if (vpac_hw_recover(engine,
			    (viss_iomem_t)((engine == VPAC_ENGINE_VISS) ?
					   VPAC0_VISS_PHYS : VPAC0_MSC_PHYS),
			    (viss_iomem_t)VPAC0_HTS_PHYS, (viss_iomem_t)VPAC0_DRU1_PHYS,
			    &dma->desc[first_ch], &ch_utc[first_ch], num_ch) != 0)
		return 1U;
	/* Completing the transfers also queued their completions */
	delay_us(100U);
	for (c = first_ch; c < first_ch + num_ch; c++)
		drain_ring(ch_cq[c]);
	return 0U;
}

static void start_msc_pass(struct r5f_dma_mem *dma,
			   const uint16_t ch_echan[NUM_CH],
			   const uint16_t ch_utc[NUM_CH],
			   const uint16_t ch_cq[NUM_CH],
			   uint32_t tx_widx[NUM_CH],
			   uint64_t src_pa, uint64_t dst_pa,
			   uint16_t in_w, uint16_t in_h, uint16_t in_stride,
			   uint16_t out_w, uint16_t out_h, uint16_t out_stride,
			   uint8_t uv_mode)
{
	uint32_t chs[2] = { CH_MSC_IN, CH_MSC_OUT };
	uint32_t k;

	vpac_msc_hw_configure((viss_iomem_t)VPAC0_MSC_PHYS,
			      (viss_iomem_t)VPAC0_HTS_PHYS,
			      in_w, in_h, out_w, out_h, uv_mode,
			      ch_utc[CH_MSC_IN], ch_utc[CH_MSC_OUT]);

	vpac_msc_hw_build_trpds(&dma->desc[CH_MSC_IN], &dma->desc[CH_MSC_OUT],
				src_pa, dst_pa,
				in_w, in_h, in_stride,
				out_w, out_h, out_stride,
				ch_cq[CH_MSC_IN], ch_cq[CH_MSC_OUT]);
	dsb();

	for (k = 0U; k < 2U; k++) {
		uint32_t c = chs[k];
		dma->tx_ring[c].entries[tx_widx[c]] =
			(uint64_t)(uintptr_t)&dma->desc[c];
		tx_widx[c] = (tx_widx[c] + 1U) % RING_ELEMS;
		dsb();
		wr32(RING_RT(ch_echan[c]) + RING_RT_DB, 1U);
	}

	vpac_msc_hw_trigger((viss_iomem_t)VPAC0_HTS_PHYS);
}

static int finish_msc_pass(struct r5f_dma_mem *dma,
			   const uint16_t ch_cq[NUM_CH],
			   uint32_t done,
			   uint32_t *out_r0, uint32_t *out_r1)
{
	uint32_t chs[2] = { CH_MSC_IN, CH_MSC_OUT };
	uint32_t k, r0, r1;

	dmb();
	for (k = 0U; k < 2U; k++) {
		uint32_t c = chs[k];
		uint32_t occ = rd32(RING_RT(ch_cq[c]) + RING_RT_OCC) & 0x1fffffU;
		if (occ)
			wr32(RING_RT(ch_cq[c]) + RING_RT_DB, (uint32_t)(-(int32_t)occ));
	}
	r0 = vpac_trpd_get_response(&dma->desc[CH_MSC_IN]);
	r1 = vpac_trpd_get_response(&dma->desc[CH_MSC_OUT]);
	*out_r0 = r0;
	*out_r1 = r1;
	return (done && r0 == 0U && r1 == 0U) ? 0 : (done ? 2 : 1);
}

int main(void)
{
	volatile struct vpac_r5f_shm *shm =
		(volatile struct vpac_r5f_shm *)(uintptr_t)VPAC_R5F_SHM_PHYS;
	struct r5f_dma_mem *dma =
		(struct r5f_dma_mem *)(uintptr_t)(VPAC_R5F_SHM_PHYS + VPAC_R5F_DMA_OFF);
	uint16_t gp_start = 0, gp_num = 0;
	uint16_t ch_echan[NUM_CH] = { 204U, 205U, 206U, 207U, 208U };
	uint16_t ch_utc[NUM_CH]   = {   0U,   1U,   2U,   3U,   4U };
	uint16_t ch_psil[NUM_CH]  = { 0x4840U, 0x4841U, 0x4842U, 0x4843U, 0x4844U };
	uint16_t ch_cq[NUM_CH];
	uint32_t tx_widx[NUM_CH]  = { 0U, 0U, 0U, 0U, 0U };
	struct vpac_viss_hw_cache hw_cache;
	uint32_t c;
	int ret;

	/* Initialize shared memory & DMA structures */
	memset(&hw_cache, 0, sizeof(hw_cache));
	memset((void *)shm, 0, sizeof(*shm));
	memset(dma, 0, sizeof(*dma));
	shm->version = VPAC_R5F_VERSION;
	shm->state   = VPAC_R5F_STATE_BOOTING;
	shm->magic   = VPAC_R5F_MAGIC;
	dsb();

	/* Step 1: Power on VPAC0 via TI-SCI */
	shm->init_step = 1U;
	ret = tisci_set_device(VPAC0_DEV_ID, 2U); /* STATE_ON */
	if (ret) { shm->init_err = ret; shm->state = VPAC_R5F_STATE_ERROR; return ret; }

	/* Load VPAC0 MSC0 32-phase 5-tap polyphase filter coefficients once */
	vpac_msc_hw_init_coefs((viss_iomem_t)VPAC0_MSC_PHYS);

	/* Step 2: Query MAIN_0_R5_0's assigned GP rings (subtype 0x01) for CQ */
	shm->init_step = 2U;
	ret = tisci_get_range(RINGACC_ID, 0x01U, &gp_start, &gp_num);
	if (ret || gp_num < NUM_CH) {
		shm->init_err = ret ? ret : -20;
		shm->state = VPAC_R5F_STATE_ERROR;
		return -1;
	}
	for (c = 0U; c < NUM_CH; c++)
		ch_cq[c] = (uint16_t)(gp_start + c);

	/* Step 3: Configure DRU1 + Rings + UDMAP TX ECHAN 204..208 + PSI-L */
	shm->init_step = 3U;
	wr64(DRU1_QUEUE_CFG(0U), (4ULL << 16));

	for (c = 0U; c < NUM_CH; c++) {
		shm->init_step = 10U + c * 10U;
		ret = utc_setup_ch(dma, c, ch_echan[c], ch_utc[c],
				   ch_cq[c], ch_psil[c], &tx_widx[c]);
		if (ret) { shm->init_err = ret; shm->state = VPAC_R5F_STATE_ERROR; return ret; }
	}

	shm->utc_in_ch      = ch_utc[CH_VISS_IN];
	shm->utc_out_ch     = ch_utc[CH_VISS_OUT0];
	shm->cq_in_ring     = ch_cq[CH_VISS_IN];
	shm->cq_out_ring    = ch_cq[CH_VISS_OUT0];
	shm->utc_msc_in_ch  = ch_utc[CH_MSC_IN];
	shm->utc_msc_out_ch = ch_utc[CH_MSC_OUT];
	shm->init_step      = 99U;
	dmb();
	shm->state          = VPAC_R5F_STATE_READY;
	dsb();

/* J721E mailbox0_cluster1 (0x31F81000, 5c00000.r5f / mcu2_0 remoteproc mailbox):
 * Linux ti,mbox-tx = FIFO 1 (R5F RX), Linux ti,mbox-rx = FIFO 0 (R5F TX).
 */
#define R5F_MBOX_BASE		0x31F81000U
#define R5F_MBOX_TX_MSG		(R5F_MBOX_BASE + 0x40U) /* FIFO 0 -> Linux */
#define R5F_MBOX_RX_MSG		(R5F_MBOX_BASE + 0x44U) /* FIFO 1 <- Linux */
#define R5F_MBOX_RX_STATUS	(R5F_MBOX_BASE + 0xC4U) /* FIFO 1 msg count */
#define RP_MBOX_ECHO_REQUEST	0xFFFFFF00U
#define RP_MBOX_ECHO_REPLY	0xFFFFFF01U
#define RP_MBOX_SHUTDOWN	0xFFFFFF14U
#define RP_MBOX_SHUTDOWN_ACK	0xFFFFFF15U

	/* Concurrent non-blocking VISS0 (PIPE0) + MSC0 (PIPE1) state machines.
	 * Both hardware engines own disjoint SL2 regions and UTC1 channels so
	 * frame N can run in VISS0 while frame N-1 scales in MSC0 simultaneously.
	 */
	uint32_t viss_dead = 0U, msc_dead = 0U; /* recovery failed: needs a reboot */
	uint32_t viss_busy = 0U, viss_seq = 0U, viss_cyc0 = 0U;
	uint32_t viss_is_semi = 0U, viss_n_ch = 2U;

	uint32_t msc_stage = 0U; /* 0=idle, 1=Y pass active, 2=UV pass active */
	uint32_t msc_seq = 0U, msc_cyc0 = 0U, msc_us0 = 0U;
	uint32_t msc_r0 = 0U, msc_r1 = 0U;
	uint64_t msc_src_pa = 0ULL, msc_dst_pa = 0ULL;
	struct vpac_msc_params msc_m;

	for (;;) {
		/* Service Linux TI K3 remoteproc shutdown/echo mailbox messages */
		if (rd32(R5F_MBOX_RX_STATUS) & 0x7FU) {
			uint32_t mbox_msg = rd32(R5F_MBOX_RX_MSG);
			if (mbox_msg == RP_MBOX_SHUTDOWN) {
				if (viss_busy)
					(void)recover_hw(VPAC_ENGINE_VISS, dma, ch_utc, ch_cq,
							 CH_VISS_IN, viss_n_ch);
				if (msc_stage != 0U)
					(void)recover_hw(VPAC_ENGINE_MSC, dma, ch_utc, ch_cq,
							 CH_MSC_IN, 2U);
				for (c = 0U; c < NUM_CH; c++)
					utc_teardown_ch(ch_echan[c], ch_utc[c], ch_cq[c], ch_psil[c]);
				if (vpac_viss_hw_is_idle((viss_iomem_t)VPAC0_HTS_PHYS) &&
				    vpac_msc_hw_is_idle((viss_iomem_t)VPAC0_HTS_PHYS))
					tisci_set_device(VPAC0_DEV_ID, 0U); /* AUTO_OFF */
				shm->state = VPAC_R5F_STATE_STOPPED;
				dsb();
				wr32(R5F_MBOX_TX_MSG, RP_MBOX_SHUTDOWN_ACK);
				dsb();
				break;
			} else if (mbox_msg == RP_MBOX_ECHO_REQUEST) {
				wr32(R5F_MBOX_TX_MSG, RP_MBOX_ECHO_REPLY);
			}
		}

		/* ---- Channel 0: VISS0 (PIPE0) start / poll ---- */
		if (!viss_busy) {
			uint32_t seq = shm->cmd_seq;
			if (seq != shm->ack_seq) {
				dmb();
				if (shm->cmd == VPAC_R5F_CMD_SHUTDOWN) {
					if (msc_stage == 0U) {
						for (c = 0U; c < NUM_CH; c++)
							utc_teardown_ch(ch_echan[c], ch_utc[c], ch_cq[c], ch_psil[c]);
						if (vpac_viss_hw_is_idle((viss_iomem_t)VPAC0_HTS_PHYS) &&
						    vpac_msc_hw_is_idle((viss_iomem_t)VPAC0_HTS_PHYS))
							tisci_set_device(VPAC0_DEV_ID, 0U);
						shm->status = 0U;
						shm->state  = VPAC_R5F_STATE_STOPPED;
						dmb();
						shm->ack_seq = seq;
						dsb();
						for (;;) {
							if (rd32(R5F_MBOX_RX_STATUS) & 0x7FU) {
								uint32_t mbox_msg = rd32(R5F_MBOX_RX_MSG);
								if (mbox_msg == RP_MBOX_SHUTDOWN) {
									wr32(R5F_MBOX_TX_MSG, RP_MBOX_SHUTDOWN_ACK);
									dsb();
									break;
								}
							}
						}
						break;
					}
				} else if (shm->cmd == VPAC_R5F_CMD_FRAME && viss_dead) {
					shm->status = VPAC_R5F_STATUS_STUCK;
					shm->frames_err++;
					dmb();
					shm->ack_seq = seq;
					dsb();
				} else if (shm->cmd == VPAC_R5F_CMD_FRAME) {
					struct vpac_viss_params p;
					uint64_t src_pa = shm->src_pa;
					uint64_t dst_pa = shm->dst_pa;

					memcpy(&p, (const void *)&shm->params, sizeof(p));
					viss_is_semi = (p.out_fmt == VPAC_OUT_FMT_NV16) ? 1U : 0U;
					viss_n_ch = viss_is_semi ? 3U : 2U;

					vpac_viss_hw_apply_frame((viss_iomem_t)VPAC0_VISS_PHYS,
								 (viss_iomem_t)VPAC0_HTS_PHYS,
								 &hw_cache, &p,
								 (const struct vpac_lsc_table *)(VPAC_R5F_SHM_PHYS + VPAC_R5F_LSC_OFF),
								 ch_utc[CH_VISS_IN], ch_utc[CH_VISS_OUT0],
								 ch_utc[CH_VISS_OUT1]);

					vpac_viss_hw_build_trpds(&dma->desc[CH_VISS_IN],
								 &dma->desc[CH_VISS_OUT0],
								 viss_is_semi ? &dma->desc[CH_VISS_OUT1] : NULL,
								 src_pa, dst_pa,
								 ch_cq[CH_VISS_IN], ch_cq[CH_VISS_OUT0],
								 ch_cq[CH_VISS_OUT1], &p);
					dsb();

					for (c = 0U; c < viss_n_ch; c++) {
						dma->tx_ring[c].entries[tx_widx[c]] =
							(uint64_t)(uintptr_t)&dma->desc[c];
						tx_widx[c] = (tx_widx[c] + 1U) % RING_ELEMS;
						dsb();
						wr32(RING_RT(ch_echan[c]) + RING_RT_DB, 1U);
					}

					viss_cyc0 = rd_cycles();
					vpac_viss_hw_trigger((viss_iomem_t)VPAC0_HTS_PHYS);
					viss_seq  = seq;
					viss_busy = 1U;
				} else {
					shm->status = 0U;
					dmb();
					shm->ack_seq = seq;
					dsb();
				}
			}
		} else {
			uint32_t occ0_f = rd32(RING_RT(ch_cq[CH_VISS_IN])   + RING_RT_OCC) & 0x1fffffU;
			uint32_t occ1_f = rd32(RING_RT(ch_cq[CH_VISS_OUT0]) + RING_RT_OCC) & 0x1fffffU;
			uint32_t occ2_f = viss_is_semi ?
					  (rd32(RING_RT(ch_cq[CH_VISS_OUT1]) + RING_RT_OCC) & 0x1fffffU) : 1U;
			uint32_t elapsed = (uint32_t)(rd_cycles() - viss_cyc0);
			uint32_t done = (occ0_f && occ1_f && occ2_f &&
					 vpac_viss_hw_is_idle((viss_iomem_t)VPAC0_HTS_PHYS)) ? 1U : 0U;

			if (done || elapsed > 200000000U) { /* 200 ms timeout @ 1 GHz */
				uint32_t r0, r1, r2 = 0U;

				dmb();
				for (c = 0U; c < viss_n_ch; c++) {
					uint32_t occ = rd32(RING_RT(ch_cq[c]) + RING_RT_OCC) & 0x1fffffU;
					if (occ)
						wr32(RING_RT(ch_cq[c]) + RING_RT_DB, (uint32_t)(-(int32_t)occ));
				}

				r0 = vpac_trpd_get_response(&dma->desc[CH_VISS_IN]);
				r1 = vpac_trpd_get_response(&dma->desc[CH_VISS_OUT0]);
				if (viss_is_semi)
					r2 = vpac_trpd_get_response(&dma->desc[CH_VISS_OUT1]);

				shm->resp_in      = done ? r0 : viss_rd32((viss_iomem_t)(VPAC0_VISS_PHYS + VISS_LSE_OFF), 0x08U);
				shm->resp_out     = done ? (r1 | r2) : viss_rd32((viss_iomem_t)(VPAC0_VISS_PHYS + VISS_LSE_OFF), 0x04U);
				shm->hw_us        = elapsed / 1000U;
				shm->pipe0_status = (viss_rd32((viss_iomem_t)VPAC0_HTS_PHYS, HTS_PIPE0_CTL) & 0xfU) |
						    ((occ0_f ? 1U : 0U) << 4) |
						    ((occ1_f ? 1U : 0U) << 5) |
						    ((occ2_f ? 1U : 0U) << 6) |
						    (((viss_rd32((viss_iomem_t)VPAC0_HTS_PHYS, HTS_HWA0_PROD2C) >> 16) & 0xffU) << 8) |
						    (((viss_rd32((viss_iomem_t)VPAC0_HTS_PHYS, HTS_HWA0_PROD3C) >> 16) & 0xffU) << 16);
				if (done && r0 == 0U && r1 == 0U && r2 == 0U) {
					shm->status = 0U;
					shm->frames_ok++;
				} else {
					shm->status = done ? 2U : 1U;
					shm->frames_err++;
					/* Finish the DMA before Linux gets its buffers back */
					viss_dead = recover_hw(VPAC_ENGINE_VISS, dma, ch_utc,
							       ch_cq, CH_VISS_IN, viss_n_ch);
					hw_cache.valid = 0U;
				}
				dmb();
				shm->ack_seq = viss_seq;
				dsb();
				viss_busy = 0U;
			}
		}

		/* ---- Channel 1: MSC0 (PIPE1) start / poll (concurrent with VISS0) ---- */
		if (msc_stage == 0U) {
			uint32_t mseq = shm->msc_cmd_seq;
			if (mseq != shm->msc_ack_seq && msc_dead) {
				shm->msc_status = VPAC_R5F_STATUS_STUCK;
				dmb();
				shm->msc_ack_seq = mseq;
				dsb();
			} else if (mseq != shm->msc_ack_seq) {
				dmb();
				msc_src_pa = shm->msc_src_pa;
				msc_dst_pa = shm->msc_dst_pa;
				memcpy(&msc_m, (const void *)&shm->msc_params, sizeof(msc_m));
				msc_seq   = mseq;
				msc_us0   = 0U;
				msc_r0    = 0U;
				msc_r1    = 0U;
				msc_cyc0  = rd_cycles();
				start_msc_pass(dma, ch_echan, ch_utc, ch_cq, tx_widx,
					       msc_src_pa, msc_dst_pa,
					       msc_m.in_width, msc_m.in_height, msc_m.in_stride,
					       msc_m.out_width, msc_m.out_height, msc_m.out_stride,
					       0U);
				msc_stage = 1U;
			}
		} else {
			uint32_t occ0 = rd32(RING_RT(ch_cq[CH_MSC_IN])  + RING_RT_OCC) & 0x1fffffU;
			uint32_t occ1 = rd32(RING_RT(ch_cq[CH_MSC_OUT]) + RING_RT_OCC) & 0x1fffffU;
			uint32_t elapsed = (uint32_t)(rd_cycles() - msc_cyc0);
			uint32_t done = (occ0 && occ1 &&
					 vpac_msc_hw_is_idle((viss_iomem_t)VPAC0_HTS_PHYS)) ? 1U : 0U;

			if (done || elapsed > 200000000U) {
				uint32_t ra = 0U, rb = 0U;
				int st = finish_msc_pass(dma, ch_cq, done, &ra, &rb);

				if (msc_stage == 1U && st == 0 &&
				    (msc_m.fmt == VPAC_MSC_FMT_NV12 || msc_m.fmt == VPAC_MSC_FMT_NV16_NV12)) {
					uint16_t in_str  = msc_m.in_stride  ? msc_m.in_stride  : msc_m.in_width;
					uint16_t out_str = msc_m.out_stride ? msc_m.out_stride : msc_m.out_width;
					uint64_t uv_src  = msc_src_pa + (uint64_t)in_str  * msc_m.in_height;
					uint64_t uv_dst  = msc_dst_pa + (uint64_t)out_str * msc_m.out_height;
					uint16_t uv_in_h = (msc_m.fmt == VPAC_MSC_FMT_NV16_NV12) ?
							   msc_m.in_height : (uint16_t)(msc_m.in_height / 2U);
					uint16_t uv_out_h = (uint16_t)(msc_m.out_height / 2U);
					uint16_t uv_in_stride = in_str;

					if (msc_m.fmt == VPAC_MSC_FMT_NV16_NV12 &&
					    (uv_in_h & 3U) == 0U &&
					    uv_in_h >= (uint16_t)(uv_out_h * 2U)) {
						uv_in_h = (uint16_t)(uv_in_h / 2U);
						uv_in_stride = (uint16_t)(uv_in_stride * 2U);
					} else if (uv_in_h > (uint16_t)(uv_out_h * 4U)) {
						uv_in_h = (uint16_t)(uv_in_h / 2U);
						uv_in_stride = (uint16_t)(uv_in_stride * 2U);
					}
					msc_us0   = elapsed / 1000U;
					msc_r0    = ra;
					msc_r1    = rb;
					msc_cyc0  = rd_cycles();
					start_msc_pass(dma, ch_echan, ch_utc, ch_cq, tx_widx,
						       uv_src, uv_dst,
						       msc_m.in_width, uv_in_h, uv_in_stride,
						       msc_m.out_width, uv_out_h, out_str,
						       1U);
					msc_stage = 2U;
				} else {
					uint32_t us_now = elapsed / 1000U;
					shm->msc_resp_in      = msc_r0 | ra;
					shm->msc_resp_out     = msc_r1 | rb;
					shm->msc_hw_us        = (msc_stage == 2U) ? (msc_us0 + us_now) : us_now;
					shm->msc_pipe1_status = viss_rd32((viss_iomem_t)VPAC0_HTS_PHYS, HTS_PIPE1_CTL);
					shm->msc_status       = (uint32_t)st;
					if (st != 0)
						msc_dead = recover_hw(VPAC_ENGINE_MSC, dma, ch_utc,
								      ch_cq, CH_MSC_IN, 2U);
					dmb();
					shm->msc_ack_seq = msc_seq;
					dsb();
					msc_stage = 0U;
				}
			}
		}
	}

	return 0;
}
