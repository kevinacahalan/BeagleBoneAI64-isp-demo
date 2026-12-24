// SPDX-License-Identifier: GPL-2.0
/*
 * Option 2: Pure Linux A72 V4L2 M2M Driver for TI J721E (TDA4VM) VPAC0/VISS0.
 *
 * Drives VPAC0/VISS0 + HTS + VPAC0_DRU1 (VPAC_TC1 External UTC) directly from
 * Linux ARM Cortex-A72 with zero R5F firmware, zero OpenVX/TIOVX, and zero RPMSG.
 *
 * Requires patched sysfw.itb granting A72 (host 12) VPAC_TC1 External UTC
 * channels (echan 252..267 = UTC1 ch 48..63) via tools/vpac_isp/patch_sysfw_rm.py.
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/dma-mapping.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/slab.h>
#include <linux/soc/ti/ti_sci_protocol.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>

#include "../vpac_viss/vpac_viss_hw.h"

#define DRV_NAME "ti-vpac-viss"

/* TI-SCI device IDs on J721E */
#define NAVSS_ID        199
#define RINGACC_ID      211
#define UDMAP_ID        212
#define VPAC0_DEV_ID    290

/* Patched sysfw.itb A72 VPAC_TC1 External UTC channels:
 *   UTC1 ch 48..50 (echan 252..254): VISS0 IN, OUT0 (YUYV/Y8), OUT1 (NV16/NV12 UV8)
 *   UTC1 ch 51..52 (echan 255..256): MSC0 IN, OUT (concurrent with VISS0)
 */
#define CH_VISS_IN      0
#define CH_VISS_OUT0    1
#define CH_VISS_OUT1    2
#define CH_MSC_IN       3
#define CH_MSC_OUT      4
#define NUM_CH          5

static const u16 ch_echan[NUM_CH] = { 252, 253, 254, 255, 256 };
static const u16 ch_utc[NUM_CH]   = {  48,  49,  50,  51,  52 };
static const u16 ch_cq[NUM_CH]    = { 589, 588, 587, 586, 585 };
static const u16 ch_psil[NUM_CH]  = { 0x4870, 0x4871, 0x4872, 0x4873, 0x4874 };

/* Hardware physical bases */
#define RING_RT_BASE     0x3C000000ULL
#define TCHAN_RT_BASE    0x35000000ULL
#define SPROXY_DATA_BASE 0x32C00000ULL
#define SPROXY_RT_BASE   0x32400000ULL

/* Unused non-secure A72_3 Secure Proxy host/threads for TISCI_MSG_RM_PSIL_WRITE */
#define SPROXY_HOST_ID   13
#define SPROXY_TX_THRD   18
#define SPROXY_RX_THRD   16

#define TISCI_MSG_RM_PSIL_WRITE  0x1283
#define TISCI_FLAG_AOP           BIT(1)
#define TISCI_FLAG_ACK           BIT(1)
#define PSILCFG_REG_ENABLE       0x0002
#define PSILCFG_REG_RT_ENABLE    0x0408

#define RING_RT_DB       0x10
#define RING_RT_OCC      0x18
#define TCHAN_RT_CTL     0x000

#define DRU1_QUEUE_CFG(y)    (0x08000U + (y) * 8U)
#define DRU1_CHNRT_CFG(j)    (0x40000U + (j) * 0x100U + 0x00U)
#define DRU1_CHNRT_CHOES0(j) (0x40000U + (j) * 0x100U + 0x20U)
#define DRU1_CHNRT_SCHED(j)  (0x40000U + (j) * 0x100U + 0x60U)
#define DRU1_CHRT_CTL(j)     (0x60000U + (j) * 0x100U + 0x00U)

#define RING_ELEMS       16
#define MIN_W            64
#define MAX_W            4096
#define MIN_H            16
#define MAX_H            3072
#define DEF_W            1640
#define DEF_H            1232

struct tisci_hdr {
	u16 type;
	u8  host;
	u8  seq;
	u32 flags;
} __packed;

struct tisci_psil_write_req {
	struct tisci_hdr hdr;
	u32 valid;
	u16 nav;
	u16 thread;
	u16 taddr;
	u32 data;
} __packed;

struct ring_buf {
	u64 entries[RING_ELEMS];
	u64 pad[16];
} __aligned(256);

struct vpac_dma_mem {
	struct vpac_trpd desc[NUM_CH];
	struct ring_buf  tx_ring[NUM_CH];
	struct ring_buf  cq_ring[NUM_CH];
};

struct vpac_viss_dev {
	struct platform_device *pdev;
	struct platform_device *sci_pdev;
	const struct ti_sci_handle *sci;

	void __iomem *dru1;
	void __iomem *viss;
	void __iomem *msc;
	void __iomem *hts;
	void __iomem *sl2_h3a_io;
	u8 h3a_raw_buf[VPAC_H3A_ROWS * 320U];
	void __iomem *sp_data;
	void __iomem *sp_rt;
	void __iomem *tx_ring_rt[NUM_CH];
	void __iomem *cq_ring_rt[NUM_CH];
	void __iomem *tchan_rt[NUM_CH];

	struct vpac_dma_mem *dma_mem;
	dma_addr_t dma_base;
	u32 tx_widx[NUM_CH];
	u8 sp_seq;
	bool dev_got;
	bool ch_en[NUM_CH];

	/* Cached VISS hardware state */
	struct vpac_viss_hw_cache hw_cache;
	u32 lsc_gen_seq;

	/* V4L2 M2M: VPAC0 VISS0 */
	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex lock;
	bool dead[2]; /* by VPAC_ENGINE_*: recovery failed, do not start it again */
	struct mutex hw_lock;
	struct mutex sp_lock;
	struct workqueue_struct *wq;
	struct work_struct job_work;

	/* Second V4L2 M2M device: VPAC0 MSC0 Hardware Multi-Scaler (concurrent) */
	struct video_device msc_vfd;
	struct v4l2_m2m_dev *msc_m2m_dev;
	struct mutex msc_lock;
	struct mutex msc_hw_lock;
	struct workqueue_struct *msc_wq;
	struct work_struct msc_job_work;

	/* Runtime stats exposed via sysfs */
	u64 frames_ok;
	u64 frames_err;
	u64 last_hw_us;
	u64 total_hw_us;
	u64 msc_ok;
	u64 msc_err;
	u64 last_msc_us;
	u64 total_msc_us;
};

/* An M2M device reports the OUTPUT queue's colorimetry on its CAPTURE queue */
struct vpac_colorimetry {
	u32 colorspace, ycbcr_enc, quantization, xfer_func;
};

static void vpac_get_color(const struct vpac_colorimetry *c, struct v4l2_pix_format *pix)
{
	pix->colorspace   = c->colorspace ? c->colorspace : V4L2_COLORSPACE_SRGB;
	pix->ycbcr_enc    = c->ycbcr_enc;
	pix->quantization = c->quantization;
	pix->xfer_func    = c->xfer_func;
}

static void vpac_set_color(struct vpac_colorimetry *c, const struct v4l2_pix_format *pix)
{
	c->colorspace   = pix->colorspace;
	c->ycbcr_enc    = pix->ycbcr_enc;
	c->quantization = pix->quantization;
	c->xfer_func    = pix->xfer_func;
}

struct vpac_msc_ctx {
	struct v4l2_fh fh;
	struct vpac_colorimetry color;
	struct vpac_viss_dev *dev;
	u32 in_width, in_height, in_bytesperline, in_sizeimage;
	u32 out_width, out_height, out_bytesperline, out_sizeimage;
	u32 in_fourcc;  /* V4L2_PIX_FMT_NV16, V4L2_PIX_FMT_NV12, or V4L2_PIX_FMT_GREY */
	u32 out_fourcc; /* V4L2_PIX_FMT_NV12 or V4L2_PIX_FMT_GREY */
};

struct vpac_viss_ctx {
	struct v4l2_fh fh;
	struct vpac_colorimetry color;
	struct vpac_viss_dev *dev;
	struct v4l2_ctrl_handler ctrl_hdl;

	u32 width;
	u32 height;
	u32 in_fourcc;
	u32 out_fourcc;
	u32 in_bytesperline;
	u32 in_sizeimage;
	u32 out_bytesperline;
	u32 out_sizeimage;

	/* V4L2 control values */
	u16 r_gain_milli;
	u16 b_gain_milli;
	u16 global_gain_milli;
	u16 black_level;
	u16 gamma_centi;
	u16 contrast_pct;
	u16 saturation_pct;
	u8  ee_strength;
	u8  nsf4_strength;
	u8  dpc_strength;
	u8  lsc_strength;
	u8  glbce_strength;
	u8  use_ccm;
	u32 lsc_custom_gen;
	struct vpac_lsc_table lsc_tbl;
	struct vpac_h3a_stats h3a_stats;
	u32 h3a_seq;
};

static struct vpac_viss_dev *g_viss_dev;

/* ---------------- Polled Secure Proxy for PSI-L UTC enable ---------------- */

static int sproxy_xfer(struct vpac_viss_dev *dev,
		       const void *req, size_t rlen, void *resp, size_t plen)
{
	void __iomem *txd = dev->sp_data + SPROXY_TX_THRD * 0x1000U;
	void __iomem *rxd = dev->sp_data + SPROXY_RX_THRD * 0x1000U;
	void __iomem *txr = dev->sp_rt + SPROXY_TX_THRD * 0x1000U;
	void __iomem *rxr = dev->sp_rt + SPROXY_RX_THRD * 0x1000U;
	u32 off, i;
	const u8 *p = req;
	u8 *q = resp;

	if (readl(txr) & BIT(31))
		return -EIO;
	while (readl(rxr) & 0xffU)
		for (off = 0x04; off <= 0x3c; off += 4)
			(void)readl(rxd + off);

	for (off = 0x04; off <= 0x3c; off += 4) {
		u32 w = 0;
		size_t at = off - 0x04;

		if (at < rlen)
			memcpy(&w, p + at, min_t(size_t, 4, rlen - at));
		wmb();
		writel(w, txd + off);
	}
	for (i = 0; i < 100000; i++) {
		if (readl(rxr) & 0xffU)
			break;
		udelay(5);
	}
	if (!(readl(rxr) & 0xffU))
		return -ETIMEDOUT;

	for (off = 0x04; off <= 0x3c; off += 4) {
		u32 w = readl(rxd + off);
		size_t at = off - 0x04;

		if (q && at < plen)
			memcpy(q + at, &w, min_t(size_t, 4, plen - at));
	}
	return 0;
}

static int psil_write(struct vpac_viss_dev *dev, u16 thrd, u16 taddr, u32 val)
{
	struct tisci_psil_write_req req = {0};
	struct tisci_hdr resp = {0};
	int ret;

	mutex_lock(&dev->sp_lock);
	req.hdr.type = TISCI_MSG_RM_PSIL_WRITE;
	req.hdr.host = SPROXY_HOST_ID;
	req.hdr.seq  = ++dev->sp_seq;
	req.hdr.flags = TISCI_FLAG_AOP;
	req.valid  = 0xffffU;
	req.nav    = NAVSS_ID;
	req.thread = thrd;
	req.taddr  = taddr;
	req.data   = val;

	ret = sproxy_xfer(dev, &req, sizeof(req), &resp, sizeof(resp));
	mutex_unlock(&dev->sp_lock);
	if (ret)
		return ret;
	return (resp.flags & TISCI_FLAG_ACK) ? 0 : -EACCES;
}

/* ---------------- VPAC_TC1 External UTC channel setup/teardown ---------------- */

static void vpac_drain_ring(void __iomem *ring_rt)
{
	u32 occ = readl(ring_rt + RING_RT_OCC) & 0x1fffffu;

	if (occ)
		writel((u32)-(s32)occ, ring_rt + RING_RT_DB);
}

static void vpac_utc_teardown_ch(struct vpac_viss_dev *dev, int c)
{
	int i;

	/* TI PDK Udma_chDisableExtChan sequence */
	psil_write(dev, ch_psil[c], PSILCFG_REG_ENABLE, BIT(30)); /* TEARDOWN */
	for (i = 0; i < 500; i++) {
		if (!(readq(dev->dru1 + DRU1_CHRT_CTL(ch_utc[c])) & BIT_ULL(31)))
			break;
		udelay(10);
	}
	writel(0, dev->tchan_rt[c] + TCHAN_RT_CTL);
	psil_write(dev, ch_psil[c], PSILCFG_REG_RT_ENABLE, 0);
	psil_write(dev, ch_psil[c], PSILCFG_REG_ENABLE, 0);
	vpac_drain_ring(dev->tx_ring_rt[c]);
	vpac_drain_ring(dev->cq_ring_rt[c]);
	dev->ch_en[c] = false;
}

static int vpac_utc_setup_ch(struct vpac_viss_dev *dev, int c)
{
	struct ti_sci_msg_rm_ring_cfg rcfg;
	struct ti_sci_msg_rm_udmap_tx_ch_cfg tcfg;
	int ret;

	/* Writing CHNRT_* on a channel that is still enabled raises an SError */
	if (readq(dev->dru1 + DRU1_CHRT_CTL(ch_utc[c])) & BIT_ULL(31))
		vpac_utc_teardown_ch(dev, c);
	if (readq(dev->dru1 + DRU1_CHRT_CTL(ch_utc[c])) & BIT_ULL(31)) {
		dev_err(&dev->pdev->dev, "UTC ch %u is stuck; reboot to use VPAC0 again\n",
			ch_utc[c]);
		return -EBUSY;
	}

	writeq(BIT_ULL(19), dev->dru1 + DRU1_CHNRT_CFG(ch_utc[c]));
	writeq(0ULL, dev->dru1 + DRU1_CHNRT_CHOES0(ch_utc[c]));
	writeq(0ULL, dev->dru1 + DRU1_CHNRT_SCHED(ch_utc[c]));
	(void)readq(dev->dru1 + DRU1_CHNRT_CFG(ch_utc[c]));

	memset(&rcfg, 0, sizeof(rcfg));
	rcfg.valid_params = TI_SCI_MSG_VALUE_RM_RING_ADDR_LO_VALID |
			    TI_SCI_MSG_VALUE_RM_RING_ADDR_HI_VALID |
			    TI_SCI_MSG_VALUE_RM_RING_COUNT_VALID |
			    TI_SCI_MSG_VALUE_RM_RING_MODE_VALID |
			    TI_SCI_MSG_VALUE_RM_RING_SIZE_VALID;
	rcfg.nav_id = RINGACC_ID;
	rcfg.count  = RING_ELEMS;
	rcfg.mode   = 0; /* RING_MODE_RING */
	rcfg.size   = 1; /* 8-byte elements */

	rcfg.index   = ch_echan[c];
	rcfg.addr_lo = lower_32_bits(dev->dma_base +
				     offsetof(struct vpac_dma_mem, tx_ring[c]));
	rcfg.addr_hi = upper_32_bits(dev->dma_base +
				     offsetof(struct vpac_dma_mem, tx_ring[c]));
	ret = dev->sci->ops.rm_ring_ops.set_cfg(dev->sci, &rcfg);
	if (ret)
		return ret;

	rcfg.index   = ch_cq[c];
	rcfg.addr_lo = lower_32_bits(dev->dma_base +
				     offsetof(struct vpac_dma_mem, cq_ring[c]));
	rcfg.addr_hi = upper_32_bits(dev->dma_base +
				     offsetof(struct vpac_dma_mem, cq_ring[c]));
	ret = dev->sci->ops.rm_ring_ops.set_cfg(dev->sci, &rcfg);
	if (ret)
		return ret;

	dev->tx_widx[c] = 0;

	memset(&tcfg, 0, sizeof(tcfg));
	tcfg.valid_params = TI_SCI_MSG_VALUE_RM_UDMAP_CH_ATYPE_VALID |
			    TI_SCI_MSG_VALUE_RM_UDMAP_CH_CHAN_TYPE_VALID |
			    TI_SCI_MSG_VALUE_RM_UDMAP_CH_FETCH_SIZE_VALID |
			    TI_SCI_MSG_VALUE_RM_UDMAP_CH_CQ_QNUM_VALID |
			    TI_SCI_MSG_VALUE_RM_UDMAP_CH_BURST_SIZE_VALID |
			    TI_SCI_MSG_VALUE_RM_UDMAP_CH_TX_CREDIT_COUNT_VALID;
	tcfg.nav_id          = UDMAP_ID;
	tcfg.index           = ch_echan[c];
	tcfg.tx_chan_type    = TI_SCI_RM_UDMAP_CHAN_TYPE_3RDP_PBRR;
	tcfg.tx_fetch_size   = 16;
	tcfg.txcq_qnum       = ch_cq[c];
	tcfg.tx_burst_size   = TI_SCI_RM_UDMAP_CHAN_BURST_SIZE_128_BYTES;
	tcfg.tx_credit_count = 3;
	ret = dev->sci->ops.rm_udmap_ops.tx_ch_cfg(dev->sci, &tcfg);
	if (ret)
		return ret;

	ret = psil_write(dev, ch_psil[c], PSILCFG_REG_ENABLE, BIT(31));
	if (ret)
		return ret;
	ret = psil_write(dev, ch_psil[c], PSILCFG_REG_RT_ENABLE, BIT(31));
	if (ret)
		return ret;
	writel(BIT(31), dev->tchan_rt[c] + TCHAN_RT_CTL);
	dev->ch_en[c] = true;
	return 0;
}

/* Bring one engine back after a frame timeout. Call with its hw lock held. */
static void vpac_recover(struct vpac_viss_dev *dev, u32 engine, int first_ch, int num_ch)
{
	bool is_viss = engine == VPAC_ENGINE_VISS;
	int c;

	if (vpac_hw_recover(engine, is_viss ? dev->viss : dev->msc, dev->hts, dev->dru1,
			    &dev->dma_mem->desc[first_ch], &ch_utc[first_ch], num_ch)) {
		dev->dead[engine] = true;
		dev_err(&dev->pdev->dev, "%s is stuck; reboot to use it again\n",
			is_viss ? "VISS0" : "MSC0");
		return;
	}
	/*
	 * Reset the channels too. A leftover trigger would start the next frame one
	 * line early, and that frame and all later ones would fail.
	 */
	for (c = first_ch; c < first_ch + num_ch; c++) {
		vpac_utc_teardown_ch(dev, c);
		if (vpac_utc_setup_ch(dev, c)) {
			dev->dead[engine] = true;
			return;
		}
	}
	if (is_viss)
		dev->hw_cache.valid = 0;
}

static int vpac_hw_init(struct vpac_viss_dev *dev)
{
	int ret, c;

	ret = dev->sci->ops.dev_ops.get_device(dev->sci, VPAC0_DEV_ID);
	if (ret) {
		dev_err(&dev->pdev->dev, "get_device(VPAC0) failed: %d\n", ret);
		return ret;
	}
	dev->dev_got = true;

	dev->dru1    = ioremap(VPAC0_DRU1_PHYS, VPAC0_DRU1_SIZE);
	dev->viss    = ioremap(VPAC0_VISS_PHYS, VPAC0_VISS_SIZE);
	dev->msc     = ioremap(VPAC0_MSC_PHYS,  VPAC0_MSC_SIZE);
	dev->hts     = ioremap(VPAC0_HTS_PHYS,  VPAC0_HTS_SIZE);
	dev->sp_data = ioremap(SPROXY_DATA_BASE, 0x100000);
	dev->sp_rt   = ioremap(SPROXY_RT_BASE,   0x100000);
	if (!dev->dru1 || !dev->viss || !dev->msc || !dev->hts || !dev->sp_data || !dev->sp_rt)
		return -ENOMEM;

	/* Load VPAC0 MSC0 32-phase 5-tap polyphase filter coefficients once */
	vpac_msc_hw_init_coefs(dev->msc);

	for (c = 0; c < NUM_CH; c++) {
		dev->tx_ring_rt[c] = ioremap(RING_RT_BASE + ch_echan[c] * 0x1000ULL, 0x1000);
		dev->cq_ring_rt[c] = ioremap(RING_RT_BASE + ch_cq[c]    * 0x1000ULL, 0x1000);
		dev->tchan_rt[c]   = ioremap(TCHAN_RT_BASE + ch_echan[c] * 0x1000ULL, 0x1000);
		if (!dev->tx_ring_rt[c] || !dev->cq_ring_rt[c] || !dev->tchan_rt[c])
			return -ENOMEM;
	}

	dev->dma_mem = dma_alloc_coherent(&dev->pdev->dev, sizeof(*dev->dma_mem),
					  &dev->dma_base, GFP_KERNEL);
	if (!dev->dma_mem)
		return -ENOMEM;
	memset(dev->dma_mem, 0, sizeof(*dev->dma_mem));

	/* Configure DRU1 queue 0 */
	writeq((4ULL << 16), dev->dru1 + DRU1_QUEUE_CFG(0));

	for (c = 0; c < NUM_CH; c++) {
		ret = vpac_utc_setup_ch(dev, c);
		if (ret)
			return ret;
	}
	dev->sl2_h3a_io = ioremap_wc(VPAC0_SL2_PHYS + VPAC_SL2_H3A_OFF, VPAC_SL2_H3A_SIZE);

	return 0;
}

static void vpac_hw_cleanup(struct vpac_viss_dev *dev)
{
	bool idle = true;
	int c, i;

	for (c = 0; c < NUM_CH; c++) {
		if (dev->ch_en[c])
			vpac_utc_teardown_ch(dev, c);
	}
	if (dev->hts) {
		for (i = 0; i < 200; i++) {
			if (vpac_viss_hw_is_idle(dev->hts) &&
			    vpac_msc_hw_is_idle(dev->hts))
				break;
			udelay(100);
		}
		idle = vpac_viss_hw_is_idle(dev->hts) && vpac_msc_hw_is_idle(dev->hts) &&
		       !dev->dead[VPAC_ENGINE_VISS] && !dev->dead[VPAC_ENGINE_MSC];
	}

	if (dev->dma_mem) {
		if (idle) {
			dma_free_coherent(&dev->pdev->dev, sizeof(*dev->dma_mem),
					  dev->dma_mem, dev->dma_base);
		} else {
			dev_err(&dev->pdev->dev,
				"VPAC0 not idle during cleanup; leaking DMA descriptors to prevent UAF\n");
		}
		dev->dma_mem = NULL;
	}
	for (c = 0; c < NUM_CH; c++) {
		if (dev->tchan_rt[c]) iounmap(dev->tchan_rt[c]);
		if (dev->cq_ring_rt[c]) iounmap(dev->cq_ring_rt[c]);
		if (dev->tx_ring_rt[c]) iounmap(dev->tx_ring_rt[c]);
	}
	if (dev->sp_rt) iounmap(dev->sp_rt);
	if (dev->sp_data) iounmap(dev->sp_data);
	if (dev->sl2_h3a_io) iounmap(dev->sl2_h3a_io);
	if (dev->hts) iounmap(dev->hts);
	if (dev->msc) iounmap(dev->msc);
	if (dev->viss) iounmap(dev->viss);
	if (dev->dru1) iounmap(dev->dru1);

	if (dev->dev_got && idle) {
		dev->sci->ops.dev_ops.put_device(dev->sci, VPAC0_DEV_ID);
		dev->dev_got = false;
	}
}

/* ---------------- Frame Execution Worker ---------------- */

static void vpac_viss_job_work(struct work_struct *work)
{
	struct vpac_viss_dev *dev = container_of(work, struct vpac_viss_dev, job_work);
	struct vpac_viss_ctx *ctx = v4l2_m2m_get_curr_priv(dev->m2m_dev);
	struct vb2_v4l2_buffer *src_vb, *dst_vb;
	struct vpac_viss_params p;
	dma_addr_t src_pa, dst_pa;
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	u32 resp0, resp1, resp2 = 0;
	ktime_t t0, t1;
	int i, c, n_viss_ch;
	bool is_semi;
	bool done = false;

	if (!ctx)
		return;

	src_vb = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (!src_vb || !dst_vb) {
		if (src_vb) v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_ERROR);
		if (dst_vb) v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_ERROR);
		v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);
		return;
	}

	src_pa = vb2_dma_contig_plane_dma_addr(&src_vb->vb2_buf, 0);
	dst_pa = vb2_dma_contig_plane_dma_addr(&dst_vb->vb2_buf, 0);

	if (ctx->in_fourcc == V4L2_PIX_FMT_SGRBG8 || ctx->in_fourcc == V4L2_PIX_FMT_SGRBG10)
		vpac_viss_params_default_vd66gy(&p, ctx->width, ctx->height);
	else
		vpac_viss_params_default_imx219(&p, ctx->width, ctx->height);
	p.in_stride = ctx->in_bytesperline;
	p.out_stride = ctx->out_bytesperline;
	p.in_bayer = (ctx->in_fourcc == V4L2_PIX_FMT_SGRBG8 ||
		      ctx->in_fourcc == V4L2_PIX_FMT_SGRBG10) ?
		     VPAC_BAYER_GRBG : VPAC_BAYER_RGGB;
	p.in_bits = (ctx->in_fourcc == V4L2_PIX_FMT_SGRBG8) ? 8 :
		    ((ctx->in_fourcc == V4L2_PIX_FMT_SRGGB12) ? 12 : 10);
	if (ctx->out_fourcc == V4L2_PIX_FMT_NV16)
		p.out_fmt = VPAC_OUT_FMT_NV16;
	else if (ctx->out_fourcc == V4L2_PIX_FMT_UYVY)
		p.out_fmt = VPAC_OUT_FMT_UYVY;
	else
		p.out_fmt = VPAC_OUT_FMT_YUYV;
	is_semi = (p.out_fmt == VPAC_OUT_FMT_NV16);
	n_viss_ch = is_semi ? 3 : 2;
	p.r_gain_milli = ctx->r_gain_milli;
	p.g_gain_milli = 1000;
	p.b_gain_milli = ctx->b_gain_milli;
	p.global_gain_milli = ctx->global_gain_milli;
	p.black_level = ctx->black_level;
	p.gamma_enable = (ctx->gamma_centi > 102 || ctx->contrast_pct != 100) ? 1 : 0;
	p.gamma_centi = ctx->gamma_centi;
	p.contrast_pct = ctx->contrast_pct;
	p.saturation_pct = ctx->saturation_pct;
	p.ee_strength = ctx->ee_strength;
	p.nsf4_strength = ctx->nsf4_strength;
	p.dpc_strength = ctx->dpc_strength;
	p.lsc_strength = ctx->lsc_strength;
	p.glbce_strength = ctx->glbce_strength;
	p.use_ccm = ctx->use_ccm;
	p.lsc_custom_gen = ctx->lsc_custom_gen;

	mutex_lock(&dev->hw_lock);
	if (dev->dead[VPAC_ENGINE_VISS]) {
		dev->frames_err++;
		goto out_unlock;
	}

	vpac_viss_hw_apply_frame(dev->viss, dev->hts, &dev->hw_cache, &p,
				 &ctx->lsc_tbl,
				 ch_utc[CH_VISS_IN], ch_utc[CH_VISS_OUT0],
				 ch_utc[CH_VISS_OUT1]);

	vpac_viss_hw_build_trpds(&dev->dma_mem->desc[CH_VISS_IN],
				 &dev->dma_mem->desc[CH_VISS_OUT0],
				 is_semi ? &dev->dma_mem->desc[CH_VISS_OUT1] : NULL,
				 (u64)src_pa, (u64)dst_pa,
				 ch_cq[CH_VISS_IN], ch_cq[CH_VISS_OUT0],
				 ch_cq[CH_VISS_OUT1], &p);
	wmb();

	for (c = 0; c < n_viss_ch; c++) {
		dev->dma_mem->tx_ring[c].entries[dev->tx_widx[c]] =
			dev->dma_base + offsetof(struct vpac_dma_mem, desc[c]);
		dev->tx_widx[c] = (dev->tx_widx[c] + 1U) % RING_ELEMS;
		wmb();
		writel(1, dev->tx_ring_rt[c] + RING_RT_DB);
	}

	t0 = ktime_get();
	vpac_viss_hw_trigger(dev->hts);

	/* Adaptive sleep-poll: low A72 CPU overhead with ~30 us completion jitter */
	for (i = 0; i < 4000; i++) {
		u32 occ0 = readl(dev->cq_ring_rt[CH_VISS_IN]   + RING_RT_OCC) & 0x1fffffu;
		u32 occ1 = readl(dev->cq_ring_rt[CH_VISS_OUT0] + RING_RT_OCC) & 0x1fffffu;
		u32 occ2 = is_semi ?
			   (readl(dev->cq_ring_rt[CH_VISS_OUT1] + RING_RT_OCC) & 0x1fffffu) : 1U;

		if (occ0 && occ1 && occ2 && vpac_viss_hw_is_idle(dev->hts)) {
			done = true;
			break;
		}
		usleep_range(25, 50);
	}
	t1 = ktime_get();
	rmb();

	for (c = 0; c < n_viss_ch; c++) {
		u32 occ = readl(dev->cq_ring_rt[c] + RING_RT_OCC) & 0x1fffffu;

		if (occ)
			writel((u32)-(s32)occ, dev->cq_ring_rt[c] + RING_RT_DB);
	}

	resp0 = vpac_trpd_get_response(&dev->dma_mem->desc[CH_VISS_IN]);
	resp1 = vpac_trpd_get_response(&dev->dma_mem->desc[CH_VISS_OUT0]);
	if (is_semi)
		resp2 = vpac_trpd_get_response(&dev->dma_mem->desc[CH_VISS_OUT1]);

	if (done && resp0 == 0 && resp1 == 0 && resp2 == 0) {
		u64 us = (u64)ktime_to_us(ktime_sub(t1, t0));

		if (dev->sl2_h3a_io) {
			memcpy_fromio(dev->h3a_raw_buf, dev->sl2_h3a_io,
				      sizeof(dev->h3a_raw_buf));
			vpac_viss_hw_parse_h3a(dev->h3a_raw_buf, &p,
					       ++ctx->h3a_seq, &ctx->h3a_stats);
		}
		dev->last_hw_us = us;
		dev->total_hw_us += us;
		dev->frames_ok++;
		state = VB2_BUF_STATE_DONE;
	} else {
		dev->frames_err++;
		dev_err_ratelimited(&dev->pdev->dev,
				    "frame failed: done=%d pipe0=0x%x resp=[0x%x,0x%x,0x%x]\n",
				    done, viss_rd32(dev->hts, HTS_PIPE0_CTL),
				    resp0, resp1, resp2);
		/* Finish the DMA before the buffers go back to user space */
		vpac_recover(dev, VPAC_ENGINE_VISS, CH_VISS_IN, n_viss_ch);
	}
out_unlock:
	mutex_unlock(&dev->hw_lock);

	v4l2_m2m_buf_copy_metadata(src_vb, dst_vb);
	vb2_set_plane_payload(&dst_vb->vb2_buf, 0, ctx->out_sizeimage);

	v4l2_m2m_buf_done(src_vb, state);
	v4l2_m2m_buf_done(dst_vb, state);
	v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);
}

static void vpac_viss_device_run(void *priv)
{
	struct vpac_viss_ctx *ctx = priv;

	queue_work(ctx->dev->wq, &ctx->dev->job_work);
}

static const struct v4l2_m2m_ops vpac_viss_m2m_ops = {
	.device_run = vpac_viss_device_run,
};

/* ---------------- V4L2 Controls ---------------- */

static int vpac_viss_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vpac_viss_ctx *ctx =
		container_of(ctrl->handler, struct vpac_viss_ctx, ctrl_hdl);

	switch (ctrl->id) {
	case V4L2_CID_RED_BALANCE:    ctx->r_gain_milli = ctrl->val; break;
	case V4L2_CID_BLUE_BALANCE:   ctx->b_gain_milli = ctrl->val; break;
	case V4L2_CID_GAIN:           ctx->global_gain_milli = ctrl->val; break;
	case V4L2_CID_BRIGHTNESS:     ctx->black_level = ctrl->val; break;
	case V4L2_CID_GAMMA:          ctx->gamma_centi = ctrl->val; break;
	case V4L2_CID_CONTRAST:       ctx->contrast_pct = ctrl->val; break;
	case V4L2_CID_SATURATION:     ctx->saturation_pct = ctrl->val; break;
	case V4L2_CID_SHARPNESS:      ctx->ee_strength = ctrl->val; break;
	case VPAC_CID_NSF4_STRENGTH:  ctx->nsf4_strength = ctrl->val; break;
	case VPAC_CID_DPC_STRENGTH:   ctx->dpc_strength = ctrl->val; break;
	case VPAC_CID_LSC_STRENGTH:   ctx->lsc_strength = ctrl->val; break;
	case VPAC_CID_GLBCE_STRENGTH: ctx->glbce_strength = ctrl->val; break;
	case VPAC_CID_CCM_ENABLE:     ctx->use_ccm = ctrl->val ? 1 : 0; break;
	case VPAC_CID_LSC_TABLE:
		memcpy(&ctx->lsc_tbl, ctrl->p_new.p_u8, sizeof(ctx->lsc_tbl));
		ctx->lsc_custom_gen = (ctx->lsc_tbl.magic == VPAC_LSC_MAGIC) ?
				      ++ctx->dev->lsc_gen_seq : 0U;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int vpac_viss_g_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vpac_viss_ctx *ctx =
		container_of(ctrl->handler, struct vpac_viss_ctx, ctrl_hdl);

	if (ctrl->id == VPAC_CID_H3A_STATS) {
		memcpy(ctrl->p_new.p_u8, &ctx->h3a_stats, sizeof(ctx->h3a_stats));
		return 0;
	}
	return -EINVAL;
}

static const struct v4l2_ctrl_ops vpac_viss_ctrl_ops = {
	.s_ctrl = vpac_viss_s_ctrl,
	.g_volatile_ctrl = vpac_viss_g_volatile_ctrl,
};

static const struct v4l2_ctrl_config vpac_custom_ctrls[] = {
	{
		.ops  = &vpac_viss_ctrl_ops,
		.id   = VPAC_CID_NSF4_STRENGTH,
		.name = "Spatial Denoise (NSF4V)",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min  = 0, .max = 100, .step = 1, .def = 30,
	},
	{
		.ops  = &vpac_viss_ctrl_ops,
		.id   = VPAC_CID_DPC_STRENGTH,
		.name = "Defect Pixel (OTF DPC)",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min  = 0, .max = 100, .step = 1, .def = 50,
	},
	{
		.ops  = &vpac_viss_ctrl_ops,
		.id   = VPAC_CID_LSC_STRENGTH,
		.name = "Lens Shading (LSC)",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min  = 0, .max = 100, .step = 1, .def = 45,
	},
	{
		.ops  = &vpac_viss_ctrl_ops,
		.id   = VPAC_CID_GLBCE_STRENGTH,
		.name = "Local WDR Contrast (GLBCE)",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min  = 0, .max = 100, .step = 1, .def = 0,
	},
	{
		.ops  = &vpac_viss_ctrl_ops,
		.id   = VPAC_CID_CCM_ENABLE,
		.name = "Color Matrix (CCM)",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.min  = 0, .max = 1, .step = 1, .def = 1,
	},
	{
		.ops  = &vpac_viss_ctrl_ops,
		.id   = VPAC_CID_LSC_TABLE,
		.name = "Flat-Field LSC Table",
		.type = V4L2_CTRL_TYPE_U8,
		.min  = 0, .max = 255, .step = 1, .def = 0,
		.dims = { sizeof(struct vpac_lsc_table) },
	},
	{
		.ops   = &vpac_viss_ctrl_ops,
		.id    = VPAC_CID_H3A_STATS,
		.name  = "H3A AE/AWB Statistics",
		.type  = V4L2_CTRL_TYPE_U8,
		.flags = V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_READ_ONLY,
		.min   = 0, .max = 255, .step = 1, .def = 0,
		.dims  = { sizeof(struct vpac_h3a_stats) },
	},
};

/* ---------------- VB2 Queue Ops ---------------- */

static int vpac_vb2_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
				unsigned int *nplanes, unsigned int sizes[],
				struct device *alloc_devs[])
{
	struct vpac_viss_ctx *ctx = vb2_get_drv_priv(vq);
	unsigned int size = V4L2_TYPE_IS_OUTPUT(vq->type) ?
			    ctx->in_sizeimage : ctx->out_sizeimage;

	if (*nplanes)
		return sizes[0] < size ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int vpac_vb2_buf_prepare(struct vb2_buffer *vb)
{
	struct vpac_viss_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	unsigned int size = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
			    ctx->in_sizeimage : ctx->out_sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static void vpac_vb2_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vpac_viss_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void vpac_vb2_stop_streaming(struct vb2_queue *q)
{
	struct vpac_viss_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(q->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops vpac_vb2_ops = {
	.queue_setup     = vpac_vb2_queue_setup,
	.buf_prepare     = vpac_vb2_buf_prepare,
	.buf_queue       = vpac_vb2_buf_queue,
	.stop_streaming  = vpac_vb2_stop_streaming,
};

static int vpac_queue_init(void *priv, struct vb2_queue *src_vq,
			   struct vb2_queue *dst_vq)
{
	struct vpac_viss_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &vpac_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->lock;
	src_vq->dev = &ctx->dev->pdev->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &vpac_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->allow_cache_hints = 1;
	dst_vq->lock = &ctx->dev->lock;
	dst_vq->dev = &ctx->dev->pdev->dev;
	return vb2_queue_init(dst_vq);
}

/* ---------------- V4L2 IOCTLs ---------------- */

static void vpac_update_sizes(struct vpac_viss_ctx *ctx)
{
	u32 in_bpp = (ctx->in_fourcc == V4L2_PIX_FMT_SGRBG8) ? 1 : 2;

	ctx->in_bytesperline  = ctx->width * in_bpp;
	ctx->in_sizeimage     = ctx->in_bytesperline * ctx->height;
	if (ctx->out_fourcc == V4L2_PIX_FMT_NV16) {
		ctx->out_bytesperline = ctx->width;
		ctx->out_sizeimage    = ctx->width * ctx->height * 2U;
	} else {
		ctx->out_bytesperline = ctx->width * 2;
		ctx->out_sizeimage    = ctx->out_bytesperline * ctx->height;
	}
}

static int vpac_querycap(struct file *file, void *priv,
			 struct v4l2_capability *cap)
{
	strscpy(cap->driver, DRV_NAME, sizeof(cap->driver));
	strscpy(cap->card, "TI VPAC0 VISS0 ISP (Pure Linux A72)", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:" DRV_NAME, sizeof(cap->bus_info));
	return 0;
}

static int vpac_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index == 0) {
		f->pixelformat = V4L2_PIX_FMT_SRGGB10;
		return 0;
	}
	if (f->index == 1) {
		f->pixelformat = V4L2_PIX_FMT_SGRBG10;
		return 0;
	}
	if (f->index == 2) {
		f->pixelformat = V4L2_PIX_FMT_SGRBG8;
		return 0;
	}
	if (f->index == 3) {
		f->pixelformat = V4L2_PIX_FMT_SRGGB12;
		return 0;
	}
	return -EINVAL;
}

static int vpac_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index == 0) { f->pixelformat = V4L2_PIX_FMT_YUYV; return 0; }
	if (f->index == 1) { f->pixelformat = V4L2_PIX_FMT_UYVY; return 0; }
	if (f->index == 2) { f->pixelformat = V4L2_PIX_FMT_NV16; return 0; }
	return -EINVAL;
}

static int vpac_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct vpac_viss_ctx *ctx;
	bool is_out = V4L2_TYPE_IS_OUTPUT(f->type);

	if (!fh)
		return -EINVAL;
	ctx = container_of(fh, struct vpac_viss_ctx, fh);

	f->fmt.pix.width        = ctx->width;
	f->fmt.pix.height       = ctx->height;
	f->fmt.pix.pixelformat  = is_out ? ctx->in_fourcc : ctx->out_fourcc;
	f->fmt.pix.field        = V4L2_FIELD_NONE;
	f->fmt.pix.bytesperline = is_out ? ctx->in_bytesperline : ctx->out_bytesperline;
	f->fmt.pix.sizeimage    = is_out ? ctx->in_sizeimage : ctx->out_sizeimage;
	vpac_get_color(&ctx->color, &f->fmt.pix);
	return 0;
}

static int vpac_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct vpac_viss_ctx *ctx = fh ? container_of(fh, struct vpac_viss_ctx, fh) : NULL;
	bool is_out = V4L2_TYPE_IS_OUTPUT(f->type);
	u32 w = clamp_t(u32, f->fmt.pix.width, MIN_W, MAX_W) & ~3U;
	u32 h = clamp_t(u32, f->fmt.pix.height, MIN_H, MAX_H) & ~1U;
	u32 fourcc = f->fmt.pix.pixelformat;
	u32 bpp;

	if (is_out) {
		if (fourcc != V4L2_PIX_FMT_SRGGB10 &&
		    fourcc != V4L2_PIX_FMT_SRGGB12 &&
		    fourcc != V4L2_PIX_FMT_SGRBG10 &&
		    fourcc != V4L2_PIX_FMT_SGRBG8)
			fourcc = V4L2_PIX_FMT_SRGGB10;
		bpp = (fourcc == V4L2_PIX_FMT_SGRBG8) ? 1 : 2;
		f->fmt.pix.bytesperline = w * bpp;
		f->fmt.pix.sizeimage    = w * bpp * h;
	} else {
		if (fourcc != V4L2_PIX_FMT_YUYV && fourcc != V4L2_PIX_FMT_UYVY &&
		    fourcc != V4L2_PIX_FMT_NV16)
			fourcc = V4L2_PIX_FMT_YUYV;
		if (fourcc == V4L2_PIX_FMT_NV16) {
			f->fmt.pix.bytesperline = w;
			f->fmt.pix.sizeimage    = w * h * 2U;
		} else {
			f->fmt.pix.bytesperline = w * 2;
			f->fmt.pix.sizeimage    = w * 2 * h;
		}
	}

	f->fmt.pix.width        = w;
	f->fmt.pix.height       = h;
	f->fmt.pix.pixelformat  = fourcc;
	f->fmt.pix.field        = V4L2_FIELD_NONE;
	if (!is_out && ctx)
		vpac_get_color(&ctx->color, &f->fmt.pix);
	else if (!f->fmt.pix.colorspace)
		f->fmt.pix.colorspace = V4L2_COLORSPACE_SRGB;
	return 0;
}

static int vpac_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct vpac_viss_ctx *ctx;
	struct vb2_queue *out_vq, *cap_vq;
	int ret;

	if (!fh)
		return -EINVAL;
	ctx = container_of(fh, struct vpac_viss_ctx, fh);

	out_vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT);
	cap_vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE);
	if (vb2_is_busy(V4L2_TYPE_IS_OUTPUT(f->type) ? out_vq : cap_vq))
		return -EBUSY;

	ret = vpac_try_fmt(file, priv, f);
	if (ret)
		return ret;
	/* Width/height are shared: do not resize under the other queue's buffers */
	if ((f->fmt.pix.width != ctx->width || f->fmt.pix.height != ctx->height) &&
	    (vb2_is_busy(out_vq) || vb2_is_busy(cap_vq)))
		return -EBUSY;
	ctx->width = f->fmt.pix.width;
	ctx->height = f->fmt.pix.height;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->in_fourcc = f->fmt.pix.pixelformat;
		vpac_set_color(&ctx->color, &f->fmt.pix);
	} else {
		ctx->out_fourcc = f->fmt.pix.pixelformat;
	}
	vpac_update_sizes(ctx);
	return 0;
}

static const struct v4l2_ioctl_ops vpac_ioctl_ops = {
	.vidioc_querycap          = vpac_querycap,
	.vidioc_enum_fmt_vid_out  = vpac_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap  = vpac_enum_fmt_cap,
	.vidioc_g_fmt_vid_out     = vpac_g_fmt,
	.vidioc_g_fmt_vid_cap     = vpac_g_fmt,
	.vidioc_try_fmt_vid_out   = vpac_try_fmt,
	.vidioc_try_fmt_vid_cap   = vpac_try_fmt,
	.vidioc_s_fmt_vid_out     = vpac_s_fmt,
	.vidioc_s_fmt_vid_cap     = vpac_s_fmt,
	.vidioc_reqbufs           = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf          = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf              = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf             = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf            = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon          = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff         = v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event   = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* ---------------- V4L2 File Ops ---------------- */

static int vpac_open(struct file *file)
{
	struct vpac_viss_dev *dev = video_drvdata(file);
	struct vpac_viss_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	ctx->width = DEF_W;
	ctx->height = DEF_H;
	ctx->in_fourcc = V4L2_PIX_FMT_SRGGB10;
	ctx->out_fourcc = V4L2_PIX_FMT_YUYV;
	vpac_update_sizes(ctx);

	ctx->r_gain_milli = 1000;
	ctx->b_gain_milli = 1000;
	ctx->global_gain_milli = 1000;
	ctx->black_level = 64;
	ctx->gamma_centi = 220;
	ctx->contrast_pct = 100;
	ctx->saturation_pct = 100;
	ctx->ee_strength = 25;
	ctx->nsf4_strength = 30;
	ctx->dpc_strength = 50;
	ctx->lsc_strength = 45;
	ctx->glbce_strength = 0;
	ctx->use_ccm = 1;

	v4l2_fh_init(&ctx->fh, &dev->vfd);
	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, 15);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_viss_ctrl_ops,
			  V4L2_CID_RED_BALANCE, 100, 4000, 1, 1000);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_viss_ctrl_ops,
			  V4L2_CID_BLUE_BALANCE, 100, 4000, 1, 1000);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_viss_ctrl_ops,
			  V4L2_CID_GAIN, 100, 4000, 1, 1000);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_viss_ctrl_ops,
			  V4L2_CID_BRIGHTNESS, 0, 1023, 1, 64);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_viss_ctrl_ops,
			  V4L2_CID_GAMMA, 100, 300, 1, 220);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_viss_ctrl_ops,
			  V4L2_CID_CONTRAST, 50, 150, 1, 100);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_viss_ctrl_ops,
			  V4L2_CID_SATURATION, 0, 200, 1, 100);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_viss_ctrl_ops,
			  V4L2_CID_SHARPNESS, 0, 100, 1, 25);
	for (ret = 0; ret < ARRAY_SIZE(vpac_custom_ctrls); ret++)
		v4l2_ctrl_new_custom(&ctx->ctrl_hdl, &vpac_custom_ctrls[ret], NULL);
	if (ctx->ctrl_hdl.error) {
		ret = ctx->ctrl_hdl.error;
		goto err_ctrl;
	}
	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev, ctx, vpac_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrl;
	}

	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int vpac_release(struct file *file)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct vpac_viss_ctx *ctx = container_of(fh, struct vpac_viss_ctx, fh);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations vpac_fops = {
	.owner          = THIS_MODULE,
	.open           = vpac_open,
	.release        = vpac_release,
	.poll           = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap           = v4l2_m2m_fop_mmap,
};

/* ---------------- VPAC0 MSC0 V4L2 M2M Device (Concurrent with VISS0) ---------------- */

static u32 msc_payload_size(u32 fourcc, u32 w, u32 h)
{
	if (fourcc == V4L2_PIX_FMT_NV16)
		return w * h * 2U;
	if (fourcc == V4L2_PIX_FMT_NV12)
		return (w * h * 3U) / 2U;
	return w * h; /* GREY */
}

static u32 msc_sizeimage(u32 fourcc, u32 w, u32 h, bool is_cap)
{
	u32 sz = msc_payload_size(fourcc, w, h);

	/* Pad NV12 capture sizeimage consistently across G/S/TRY_FMT, queue_setup,
	 * and buf_prepare to match VXE384's 64x16 MB alignment (e.g. 1920x1088).
	 */
	if (is_cap && fourcc == V4L2_PIX_FMT_NV12) {
		u32 vxe_min = (ALIGN(w, 64U) * ALIGN(h, 16U) * 3U) / 2U;

		if (sz < vxe_min)
			sz = vxe_min;
	}
	return sz;
}

static u32 msc_min_dim(u32 in_dim, u32 abs_min)
{
	/* Round UP to an even integer so out_dim * 4 >= in_dim is always satisfied */
	u32 m = (((in_dim + 3U) / 4U) + 1U) & ~1U;

	if (m < abs_min)
		m = abs_min;
	if (m > in_dim)
		m = in_dim & ~1U;
	return m;
}

static void msc_update_sizes(struct vpac_msc_ctx *ctx)
{
	ctx->in_bytesperline  = ctx->in_width;
	ctx->in_sizeimage     = msc_sizeimage(ctx->in_fourcc, ctx->in_width,
					      ctx->in_height, false);
	ctx->out_bytesperline = ctx->out_width;
	ctx->out_sizeimage    = msc_sizeimage(ctx->out_fourcc, ctx->out_width,
					      ctx->out_height, true);
}

static int run_msc_pass_a72(struct vpac_viss_dev *dev,
			    u64 src_pa, u64 dst_pa,
			    u16 in_w, u16 in_h, u16 in_stride,
			    u16 out_w, u16 out_h, u16 out_stride,
			    u8 uv_mode, u64 *out_us, u32 *out_r0, u32 *out_r1)
{
	static const int chs[2] = { CH_MSC_IN, CH_MSC_OUT };
	ktime_t t0, t1;
	int i, k;
	bool done = false;
	u32 r0, r1;

	if (dev->dead[VPAC_ENGINE_MSC])
		return -EIO;

	vpac_msc_hw_configure(dev->msc, dev->hts,
			      in_w, in_h, out_w, out_h, uv_mode,
			      ch_utc[CH_MSC_IN], ch_utc[CH_MSC_OUT]);

	vpac_msc_hw_build_trpds(&dev->dma_mem->desc[CH_MSC_IN],
				&dev->dma_mem->desc[CH_MSC_OUT],
				src_pa, dst_pa,
				in_w, in_h, in_stride,
				out_w, out_h, out_stride,
				ch_cq[CH_MSC_IN], ch_cq[CH_MSC_OUT]);
	wmb();

	for (k = 0; k < 2; k++) {
		int c = chs[k];

		dev->dma_mem->tx_ring[c].entries[dev->tx_widx[c]] =
			dev->dma_base + offsetof(struct vpac_dma_mem, desc[c]);
		dev->tx_widx[c] = (dev->tx_widx[c] + 1U) % RING_ELEMS;
		wmb();
		writel(1, dev->tx_ring_rt[c] + RING_RT_DB);
	}

	t0 = ktime_get();
	vpac_msc_hw_trigger(dev->hts);

	for (i = 0; i < 4000; i++) {
		u32 occ0 = readl(dev->cq_ring_rt[CH_MSC_IN]  + RING_RT_OCC) & 0x1fffffu;
		u32 occ1 = readl(dev->cq_ring_rt[CH_MSC_OUT] + RING_RT_OCC) & 0x1fffffu;

		if (occ0 && occ1 && vpac_msc_hw_is_idle(dev->hts)) {
			done = true;
			break;
		}
		usleep_range(25, 50);
	}
	t1 = ktime_get();
	rmb();

	for (k = 0; k < 2; k++) {
		int c = chs[k];
		u32 occ = readl(dev->cq_ring_rt[c] + RING_RT_OCC) & 0x1fffffu;

		if (occ)
			writel((u32)-(s32)occ, dev->cq_ring_rt[c] + RING_RT_DB);
	}

	r0 = vpac_trpd_get_response(&dev->dma_mem->desc[CH_MSC_IN]);
	r1 = vpac_trpd_get_response(&dev->dma_mem->desc[CH_MSC_OUT]);
	*out_us = (u64)ktime_to_us(ktime_sub(t1, t0));
	*out_r0 = r0;
	*out_r1 = r1;
	return (done && r0 == 0 && r1 == 0) ? 0 : (done ? 2 : 1);
}

/* Scale one frame: the Y pass, then the UV pass for NV12. Leaves the engine to be
 * recovered by the caller if it returns nonzero.
 */
static int vpac_msc_run_frame(struct vpac_viss_dev *dev, struct vpac_msc_ctx *ctx,
			      u64 src_pa, u64 dst_pa, u64 *us)
{
	u64 us0 = 0, us1 = 0;
	u32 r0 = 0, r1 = 0;
	u8 uv = 0;
	int st;

	st = run_msc_pass_a72(dev, src_pa, dst_pa,
			      ctx->in_width, ctx->in_height, ctx->in_bytesperline,
			      ctx->out_width, ctx->out_height, ctx->out_bytesperline,
			      0, &us0, &r0, &r1);
	if (st == 0 && ctx->in_fourcc != V4L2_PIX_FMT_GREY &&
	    ctx->out_fourcc == V4L2_PIX_FMT_NV12) {
		u16 in_str = ctx->in_bytesperline;
		u16 out_str = ctx->out_bytesperline;
		u64 uv_src = src_pa + (u64)in_str * ctx->in_height;
		u64 uv_dst = dst_pa + (u64)out_str * ctx->out_height;
		u16 uv_in_h = (ctx->in_fourcc == V4L2_PIX_FMT_NV16) ?
			      ctx->in_height : (ctx->in_height / 2U);
		u16 uv_out_h = ctx->out_height / 2U;
		u16 uv_in_stride = in_str;

		/* For NV16->NV12 downscales (in_h >= 2*uv_out_h), pre-skip odd UV lines
		 * in DRU1 by doubling input stride; halves MSC0 UV pass time (~2x faster
		 * UV pass, lifting 4K NV12 from ~31 to ~45 fps and 4K->1080p to ~60 fps).
		 */
		if (ctx->in_fourcc == V4L2_PIX_FMT_NV16 &&
		    (uv_in_h & 3U) == 0U && uv_in_h >= (u16)(uv_out_h * 2U)) {
			uv_in_h /= 2U;
			uv_in_stride *= 2U;
		} else if (uv_in_h > (u16)(uv_out_h * 4U)) {
			uv_in_h /= 2U;
			uv_in_stride *= 2U;
		}
		uv = 1;
		st = run_msc_pass_a72(dev, uv_src, uv_dst,
				      ctx->in_width, uv_in_h, uv_in_stride,
				      ctx->out_width, uv_out_h, out_str,
				      1, &us1, &r0, &r1);
	}
	*us = us0 + us1;
	if (st && !dev->dead[VPAC_ENGINE_MSC])
		dev_err_ratelimited(&dev->pdev->dev,
				    "A72 MSC failed: %ux%u->%ux%u %s st=%d resp=[0x%x,0x%x] pipe1=0x%x sch=[0x%x,0x%x,0x%x] left=[0x%llx,0x%llx]\n",
				    ctx->in_width, ctx->in_height,
				    ctx->out_width, ctx->out_height,
				    uv ? "UV" : "Y", st, r0, r1,
				    readl(dev->hts + HTS_PIPE1_CTL),
				    readl(dev->hts + HTS_DMA32_SCH),
				    readl(dev->hts + HTS_HWA4_SCH),
				    readl(dev->hts + HTS_DMA304_SCH),
				    readq(dev->dru1 + DRU_CHRT_STATUS_CNT(ch_utc[CH_MSC_IN])),
				    readq(dev->dru1 + DRU_CHRT_STATUS_CNT(ch_utc[CH_MSC_OUT])));
	return st;
}

static void vpac_msc_job_work(struct work_struct *work)
{
	struct vpac_viss_dev *dev = container_of(work, struct vpac_viss_dev, msc_job_work);
	struct vpac_msc_ctx *ctx = v4l2_m2m_get_curr_priv(dev->msc_m2m_dev);
	struct vb2_v4l2_buffer *src_vb, *dst_vb;
	dma_addr_t src_pa, dst_pa;
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	u64 us = 0;
	int st;

	if (!ctx)
		return;

	src_vb = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (!src_vb || !dst_vb) {
		if (src_vb) v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_ERROR);
		if (dst_vb) v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_ERROR);
		v4l2_m2m_job_finish(dev->msc_m2m_dev, ctx->fh.m2m_ctx);
		return;
	}

	src_pa = vb2_dma_contig_plane_dma_addr(&src_vb->vb2_buf, 0);
	dst_pa = vb2_dma_contig_plane_dma_addr(&dst_vb->vb2_buf, 0);

	mutex_lock(&dev->msc_hw_lock);
	st = vpac_msc_run_frame(dev, ctx, src_pa, dst_pa, &us);
	if (st == 0) {
		dev->last_msc_us = us;
		dev->total_msc_us += us;
		dev->msc_ok++;
		state = VB2_BUF_STATE_DONE;
	} else {
		dev->msc_err++;
		/* Finish the DMA before the buffers go back to user space */
		if (!dev->dead[VPAC_ENGINE_MSC])
			vpac_recover(dev, VPAC_ENGINE_MSC, CH_MSC_IN, 2);
	}
	mutex_unlock(&dev->msc_hw_lock);

	v4l2_m2m_buf_copy_metadata(src_vb, dst_vb);
	vb2_set_plane_payload(&dst_vb->vb2_buf, 0,
			      msc_payload_size(ctx->out_fourcc,
					       ctx->out_width, ctx->out_height));

	v4l2_m2m_buf_done(src_vb, state);
	v4l2_m2m_buf_done(dst_vb, state);
	v4l2_m2m_job_finish(dev->msc_m2m_dev, ctx->fh.m2m_ctx);
}

static void vpac_msc_device_run(void *priv)
{
	struct vpac_msc_ctx *ctx = priv;

	queue_work(ctx->dev->msc_wq, &ctx->dev->msc_job_work);
}

static const struct v4l2_m2m_ops vpac_msc_m2m_ops = {
	.device_run = vpac_msc_device_run,
};

static int msc_vb2_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			       unsigned int *nplanes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct vpac_msc_ctx *ctx = vb2_get_drv_priv(vq);
	unsigned int size = V4L2_TYPE_IS_OUTPUT(vq->type) ?
			    ctx->in_sizeimage : ctx->out_sizeimage;

	if (*nplanes)
		return sizes[0] < size ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int msc_vb2_buf_prepare(struct vb2_buffer *vb)
{
	struct vpac_msc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	bool is_out = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type);
	unsigned int min_size = is_out ? ctx->in_sizeimage : ctx->out_sizeimage;
	unsigned int payload = is_out ? ctx->in_sizeimage :
			       msc_payload_size(ctx->out_fourcc,
						ctx->out_width, ctx->out_height);

	if (vb2_plane_size(vb, 0) < min_size)
		return -EINVAL;
	vb2_set_plane_payload(vb, 0, payload);
	return 0;
}

static int msc_vb2_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vpac_msc_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;

	if ((ctx->in_fourcc == V4L2_PIX_FMT_GREY &&
	     ctx->out_fourcc == V4L2_PIX_FMT_NV12) ||
	    ctx->out_width > ctx->in_width ||
	    ctx->out_height > ctx->in_height ||
	    ctx->out_width * 4U < ctx->in_width ||
	    ctx->out_height * 4U < ctx->in_height) {
		for (;;) {
			if (V4L2_TYPE_IS_OUTPUT(q->type))
				vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
			else
				vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
			if (!vbuf)
				break;
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_QUEUED);
		}
		return -EINVAL;
	}
	return 0;
}

static void msc_vb2_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vpac_msc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void msc_vb2_stop_streaming(struct vb2_queue *q)
{
	struct vpac_msc_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(q->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops msc_vb2_ops = {
	.queue_setup     = msc_vb2_queue_setup,
	.buf_prepare     = msc_vb2_buf_prepare,
	.buf_queue       = msc_vb2_buf_queue,
	.start_streaming = msc_vb2_start_streaming,
	.stop_streaming  = msc_vb2_stop_streaming,
};

static int msc_queue_init(void *priv, struct vb2_queue *src_vq,
			  struct vb2_queue *dst_vq)
{
	struct vpac_msc_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &msc_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->msc_lock;
	src_vq->dev = &ctx->dev->pdev->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &msc_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->allow_cache_hints = 1;
	dst_vq->lock = &ctx->dev->msc_lock;
	dst_vq->dev = &ctx->dev->pdev->dev;
	return vb2_queue_init(dst_vq);
}

static int msc_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "ti-vpac-msc", sizeof(cap->driver));
	strscpy(cap->card, "TI VPAC0 MSC0 Scaler (Pure Linux A72)", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:ti-vpac-msc", sizeof(cap->bus_info));
	return 0;
}

static int msc_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index == 0) { f->pixelformat = V4L2_PIX_FMT_NV16; return 0; }
	if (f->index == 1) { f->pixelformat = V4L2_PIX_FMT_NV12; return 0; }
	if (f->index == 2) { f->pixelformat = V4L2_PIX_FMT_GREY; return 0; }
	return -EINVAL;
}

static int msc_enum_fmt_cap(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index == 0) { f->pixelformat = V4L2_PIX_FMT_NV12; return 0; }
	if (f->index == 1) { f->pixelformat = V4L2_PIX_FMT_GREY; return 0; }
	return -EINVAL;
}

static int msc_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct vpac_msc_ctx *ctx;
	bool is_out = V4L2_TYPE_IS_OUTPUT(f->type);

	if (!fh)
		return -EINVAL;
	ctx = container_of(fh, struct vpac_msc_ctx, fh);
	f->fmt.pix.width        = is_out ? ctx->in_width : ctx->out_width;
	f->fmt.pix.height       = is_out ? ctx->in_height : ctx->out_height;
	f->fmt.pix.pixelformat  = is_out ? ctx->in_fourcc : ctx->out_fourcc;
	f->fmt.pix.field        = V4L2_FIELD_NONE;
	f->fmt.pix.bytesperline = is_out ? ctx->in_bytesperline : ctx->out_bytesperline;
	f->fmt.pix.sizeimage    = is_out ? ctx->in_sizeimage : ctx->out_sizeimage;
	vpac_get_color(&ctx->color, &f->fmt.pix);
	return 0;
}

static int msc_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct vpac_msc_ctx *ctx = fh ? container_of(fh, struct vpac_msc_ctx, fh) : NULL;
	bool is_out = V4L2_TYPE_IS_OUTPUT(f->type);
	u32 w = clamp_t(u32, f->fmt.pix.width, 32U, MAX_W) & ~1U;
	u32 h = clamp_t(u32, f->fmt.pix.height, 16U, MAX_H) & ~1U;
	u32 fourcc = f->fmt.pix.pixelformat;

	if (is_out) {
		if (fourcc != V4L2_PIX_FMT_NV16 && fourcc != V4L2_PIX_FMT_NV12 &&
		    fourcc != V4L2_PIX_FMT_GREY)
			fourcc = V4L2_PIX_FMT_NV16;
	} else {
		if (fourcc != V4L2_PIX_FMT_NV12 && fourcc != V4L2_PIX_FMT_GREY)
			fourcc = V4L2_PIX_FMT_NV12;
		if (ctx) {
			u32 min_w = msc_min_dim(ctx->in_width, 32U);
			u32 min_h = msc_min_dim(ctx->in_height, 16U);

			if (ctx->in_fourcc == V4L2_PIX_FMT_GREY)
				fourcc = V4L2_PIX_FMT_GREY;
			w = clamp_t(u32, w, min_w, ctx->in_width) & ~1U;
			h = clamp_t(u32, h, min_h, ctx->in_height) & ~1U;
		}
	}

	f->fmt.pix.width        = w;
	f->fmt.pix.height       = h;
	f->fmt.pix.pixelformat  = fourcc;
	f->fmt.pix.field        = V4L2_FIELD_NONE;
	f->fmt.pix.bytesperline = w;
	f->fmt.pix.sizeimage    = msc_sizeimage(fourcc, w, h, !is_out);
	if (!is_out && ctx)
		vpac_get_color(&ctx->color, &f->fmt.pix);
	else if (!f->fmt.pix.colorspace)
		f->fmt.pix.colorspace = V4L2_COLORSPACE_SRGB;
	return 0;
}

static int msc_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct vpac_msc_ctx *ctx;
	struct vb2_queue *vq;
	int ret;

	if (!fh)
		return -EINVAL;
	ctx = container_of(fh, struct vpac_msc_ctx, fh);
	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (vb2_is_busy(vq))
		return -EBUSY;

	ret = msc_try_fmt(file, priv, f);
	if (ret)
		return ret;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		u32 new_in_w = f->fmt.pix.width;
		u32 new_in_h = f->fmt.pix.height;
		u32 new_in_fcc = f->fmt.pix.pixelformat;
		u32 min_w = msc_min_dim(new_in_w, 32U);
		u32 min_h = msc_min_dim(new_in_h, 16U);
		u32 new_out_w = clamp_t(u32, ctx->out_width, min_w, new_in_w) & ~1U;
		u32 new_out_h = clamp_t(u32, ctx->out_height, min_h, new_in_h) & ~1U;
		u32 new_out_fcc = (new_in_fcc == V4L2_PIX_FMT_GREY) ?
				  V4L2_PIX_FMT_GREY : ctx->out_fourcc;
		struct vb2_queue *cap_vq =
			v4l2_m2m_get_vq(ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_CAPTURE);

		if ((new_out_w != ctx->out_width || new_out_h != ctx->out_height ||
		     new_out_fcc != ctx->out_fourcc) && vb2_is_busy(cap_vq))
			return -EBUSY;

		ctx->in_fourcc  = new_in_fcc;
		vpac_set_color(&ctx->color, &f->fmt.pix);
		ctx->in_width   = new_in_w;
		ctx->in_height  = new_in_h;
		ctx->out_fourcc = new_out_fcc;
		ctx->out_width  = new_out_w;
		ctx->out_height = new_out_h;
	} else {
		ctx->out_fourcc = f->fmt.pix.pixelformat;
		ctx->out_width  = f->fmt.pix.width;
		ctx->out_height = f->fmt.pix.height;
	}
	msc_update_sizes(ctx);
	return 0;
}

static const struct v4l2_ioctl_ops msc_ioctl_ops = {
	.vidioc_querycap         = msc_querycap,
	.vidioc_enum_fmt_vid_out = msc_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = msc_enum_fmt_cap,
	.vidioc_g_fmt_vid_out    = msc_g_fmt,
	.vidioc_g_fmt_vid_cap    = msc_g_fmt,
	.vidioc_try_fmt_vid_out  = msc_try_fmt,
	.vidioc_try_fmt_vid_cap  = msc_try_fmt,
	.vidioc_s_fmt_vid_out    = msc_s_fmt,
	.vidioc_s_fmt_vid_cap    = msc_s_fmt,
	.vidioc_reqbufs          = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf         = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf             = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf            = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf           = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon         = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff        = v4l2_m2m_ioctl_streamoff,
};

static int msc_open(struct file *file)
{
	struct vpac_viss_dev *dev = video_drvdata(file);
	struct vpac_msc_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev        = dev;
	ctx->in_width   = DEF_W;
	ctx->in_height  = DEF_H;
	ctx->out_width  = DEF_W / 2;
	ctx->out_height = DEF_H / 2;
	ctx->in_fourcc  = V4L2_PIX_FMT_NV16;
	ctx->out_fourcc = V4L2_PIX_FMT_NV12;
	msc_update_sizes(ctx);

	v4l2_fh_init(&ctx->fh, &dev->msc_vfd);
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dev->msc_m2m_dev, ctx, msc_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}

	v4l2_fh_add(&ctx->fh, file);
	return 0;
}

static int msc_release(struct file *file)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct vpac_msc_ctx *ctx = container_of(fh, struct vpac_msc_ctx, fh);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations msc_fops = {
	.owner          = THIS_MODULE,
	.open           = msc_open,
	.release        = msc_release,
	.poll           = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap           = v4l2_m2m_fop_mmap,
};

/* ---------------- Sysfs stats for benchmarking ---------------- */

static ssize_t stats_show(struct device *d, struct device_attribute *attr, char *buf)
{
	struct vpac_viss_dev *dev = g_viss_dev;
	u64 avg = dev->frames_ok ? div64_u64(dev->total_hw_us, dev->frames_ok) : 0;
	u64 avg_msc = dev->msc_ok ? div64_u64(dev->total_msc_us, dev->msc_ok) : 0;

	return sysfs_emit(buf,
			  "frames_ok=%llu frames_err=%llu last_hw_us=%llu avg_hw_us=%llu "
			  "utc=[%u,%u,%u] msc_ok=%llu msc_err=%llu last_msc_us=%llu avg_msc_us=%llu "
			  "msc_utc=[%u,%u]\n",
			  dev->frames_ok, dev->frames_err, dev->last_hw_us, avg,
			  ch_utc[CH_VISS_IN], ch_utc[CH_VISS_OUT0], ch_utc[CH_VISS_OUT1],
			  dev->msc_ok, dev->msc_err, dev->last_msc_us, avg_msc,
			  ch_utc[CH_MSC_IN], ch_utc[CH_MSC_OUT]);
}
static DEVICE_ATTR_RO(stats);

/* ---------------- Module Init / Exit ---------------- */

static int __init ti_vpac_viss_init(void)
{
	struct device_node *sci_np, *navss_np;
	struct vpac_viss_dev *dev;
	int ret;

	dev = kzalloc(sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	mutex_init(&dev->lock);
	mutex_init(&dev->hw_lock);
	mutex_init(&dev->sp_lock);
	mutex_init(&dev->msc_lock);
	mutex_init(&dev->msc_hw_lock);
	INIT_WORK(&dev->job_work, vpac_viss_job_work);
	INIT_WORK(&dev->msc_job_work, vpac_msc_job_work);

	sci_np = of_find_compatible_node(NULL, NULL, "ti,sci-pm-domain");
	if (!sci_np) {
		ret = -ENODEV;
		goto err_free;
	}
	dev->sci_pdev = of_find_device_by_node(sci_np);
	of_node_put(sci_np);
	if (!dev->sci_pdev) {
		ret = -ENODEV;
		goto err_free;
	}
	dev->sci = ti_sci_get_handle(&dev->sci_pdev->dev);
	if (IS_ERR(dev->sci)) {
		ret = PTR_ERR(dev->sci);
		goto err_sci;
	}

	dev->pdev = platform_device_register_simple(DRV_NAME, -1, NULL, 0);
	if (IS_ERR(dev->pdev)) {
		ret = PTR_ERR(dev->pdev);
		goto err_sci;
	}
	dma_coerce_mask_and_coherent(&dev->pdev->dev, DMA_BIT_MASK(48));

	/*
	 * NAVSS and the VPAC DRU read memory through the CPU caches. This device has
	 * no DT node to say so, and with uncached buffers they could pick up old data
	 * from a stale cache line, so take the DMA setup from NAVSS.
	 */
	navss_np = of_find_compatible_node(NULL, NULL, "ti,j721e-navss-main-udmap");
	if (!navss_np) {
		ret = -ENODEV;
		goto err_hw;
	}
	ret = of_dma_configure(&dev->pdev->dev, navss_np, true);
	of_node_put(navss_np);
	if (ret)
		goto err_hw;

	ret = vpac_hw_init(dev);
	if (ret)
		goto err_hw;

	dev->wq = alloc_workqueue("vpac_viss_wq", WQ_HIGHPRI | WQ_UNBOUND, 1);
	if (!dev->wq) {
		ret = -ENOMEM;
		goto err_hw;
	}
	dev->msc_wq = alloc_workqueue("vpac_msc_wq", WQ_HIGHPRI | WQ_UNBOUND, 1);
	if (!dev->msc_wq) {
		ret = -ENOMEM;
		goto err_wq;
	}

	strscpy(dev->v4l2_dev.name, DRV_NAME, sizeof(dev->v4l2_dev.name));
	ret = v4l2_device_register(&dev->pdev->dev, &dev->v4l2_dev);
	if (ret)
		goto err_wq;

	dev->m2m_dev = v4l2_m2m_init(&vpac_viss_m2m_ops);
	if (IS_ERR(dev->m2m_dev)) {
		ret = PTR_ERR(dev->m2m_dev);
		goto err_v4l2;
	}

	strscpy(dev->vfd.name, DRV_NAME, sizeof(dev->vfd.name));
	dev->vfd.fops        = &vpac_fops;
	dev->vfd.ioctl_ops   = &vpac_ioctl_ops;
	dev->vfd.release     = video_device_release_empty;
	dev->vfd.v4l2_dev    = &dev->v4l2_dev;
	dev->vfd.vfl_dir     = VFL_DIR_M2M;
	dev->vfd.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	dev->vfd.lock        = &dev->lock;
	video_set_drvdata(&dev->vfd, dev);

	ret = video_register_device(&dev->vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	/* Register second V4L2 M2M device for VPAC0 MSC0 Hardware Scaler */
	dev->msc_m2m_dev = v4l2_m2m_init(&vpac_msc_m2m_ops);
	if (IS_ERR(dev->msc_m2m_dev)) {
		ret = PTR_ERR(dev->msc_m2m_dev);
		goto err_vfd;
	}

	strscpy(dev->msc_vfd.name, "ti-vpac-msc", sizeof(dev->msc_vfd.name));
	dev->msc_vfd.fops        = &msc_fops;
	dev->msc_vfd.ioctl_ops   = &msc_ioctl_ops;
	dev->msc_vfd.release     = video_device_release_empty;
	dev->msc_vfd.v4l2_dev    = &dev->v4l2_dev;
	dev->msc_vfd.vfl_dir     = VFL_DIR_M2M;
	dev->msc_vfd.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	dev->msc_vfd.lock        = &dev->msc_lock;
	video_set_drvdata(&dev->msc_vfd, dev);

	ret = video_register_device(&dev->msc_vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_msc_m2m;

	g_viss_dev = dev;
	device_create_file(&dev->pdev->dev, &dev_attr_stats);

	dev_info(&dev->pdev->dev,
		 "Pure Linux A72 VPAC0 VISS0 (/dev/%s) + MSC0 (/dev/%s) registered (UTC1 ch %u..%u)\n",
		 video_device_node_name(&dev->vfd),
		 video_device_node_name(&dev->msc_vfd),
		 ch_utc[0], ch_utc[NUM_CH - 1]);
	return 0;

err_msc_m2m:
	v4l2_m2m_release(dev->msc_m2m_dev);
err_vfd:
	video_unregister_device(&dev->vfd);
err_m2m:
	v4l2_m2m_release(dev->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&dev->v4l2_dev);
err_wq:
	if (dev->msc_wq)
		destroy_workqueue(dev->msc_wq);
	destroy_workqueue(dev->wq);
err_hw:
	vpac_hw_cleanup(dev);
	platform_device_unregister(dev->pdev);
err_sci:
	put_device(&dev->sci_pdev->dev);
err_free:
	kfree(dev);
	return ret;
}

static void __exit ti_vpac_viss_exit(void)
{
	struct vpac_viss_dev *dev = g_viss_dev;

	if (!dev)
		return;
	device_remove_file(&dev->pdev->dev, &dev_attr_stats);
	video_unregister_device(&dev->msc_vfd);
	v4l2_m2m_release(dev->msc_m2m_dev);
	video_unregister_device(&dev->vfd);
	v4l2_m2m_release(dev->m2m_dev);
	v4l2_device_unregister(&dev->v4l2_dev);
	flush_workqueue(dev->wq);
	flush_workqueue(dev->msc_wq);
	destroy_workqueue(dev->msc_wq);
	destroy_workqueue(dev->wq);
	vpac_hw_cleanup(dev);
	platform_device_unregister(dev->pdev);
	put_device(&dev->sci_pdev->dev);
	kfree(dev);
	g_viss_dev = NULL;
}

module_init(ti_vpac_viss_init);
module_exit(ti_vpac_viss_exit);
MODULE_LICENSE("GPL");
MODULE_AUTHOR("BeagleBoneAI64-isp-demo");
MODULE_DESCRIPTION("Pure Linux A72 V4L2 M2M ISP + MSC0 driver for TI J721E VPAC0");
