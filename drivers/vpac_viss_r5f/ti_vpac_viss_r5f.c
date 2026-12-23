// SPDX-License-Identifier: GPL-2.0
/*
 * Option 1: Linux V4L2 M2M Frontend for Bare-Metal Cortex-R5F (mcu2_0)
 * VPAC0/VISS0 Hardware ISP Firmware (j7-main-r5f0_0-fw).
 *
 * Exposes the exact same V4L2 M2M API (/dev/videoN, RG10/BA10/GRBG -> YUYV/UYVY/NV16,
 * WB/gain/black-level/gamma/CCM controls) as Option 2 (ti_vpac_viss.ko),
 * while running VPAC0/VISS0 + VPAC_TC1 UTC1 ch 0..1 on mcu2_0 so it works on
 * STOCK UNMODIFIED sysfw.itb.
 */
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/dma-mapping.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/slab.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-event.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>

#include "../vpac_viss/vpac_r5f_ipc.h"

#define DRV_NAME "ti-vpac-viss-r5f"

#define MIN_W 64
#define MAX_W 4096
#define MIN_H 16
#define MAX_H 3072
#define DEF_W 1640
#define DEF_H 1232

struct vpac_r5f_dev {
	struct platform_device *pdev;
	void __iomem *shm_io;
	void __iomem *sl2_h3a_io;
	u8 h3a_raw_buf[VPAC_H3A_ROWS * 320U];

	struct v4l2_device v4l2_dev;
	struct video_device vfd;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex lock;
	struct work_struct job_work;

	/* Second V4L2 M2M device: VPAC0 MSC0 Hardware Multi-Scaler */
	struct video_device msc_vfd;
	struct v4l2_m2m_dev *msc_m2m_dev;
	struct mutex msc_lock;
	struct work_struct msc_job_work;

	struct mutex rpc_lock;
	struct mutex msc_rpc_lock;
	struct workqueue_struct *wq;
	struct workqueue_struct *msc_wq;

	u32 seq;
	u32 msc_seq;
	u32 lsc_gen_seq;
	u32 shm_lsc_gen;
	u32 utc_in_ch, utc_out_ch, cq_in_ring, cq_out_ring;
	u32 utc_msc_in_ch, utc_msc_out_ch;

	/* Runtime stats */
	u64 frames_ok;
	u64 frames_err;
	u64 last_hw_us;
	u64 total_hw_us;
	u64 last_rpc_us;
	u64 total_rpc_us;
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
	struct vpac_r5f_dev *dev;
	u32 in_width, in_height, in_bytesperline, in_sizeimage;
	u32 out_width, out_height, out_bytesperline, out_sizeimage;
	u32 in_fourcc;  /* V4L2_PIX_FMT_NV16, V4L2_PIX_FMT_NV12, or V4L2_PIX_FMT_GREY */
	u32 out_fourcc; /* V4L2_PIX_FMT_NV12 or V4L2_PIX_FMT_GREY */
};

struct vpac_r5f_ctx {
	struct v4l2_fh fh;
	struct vpac_colorimetry color;
	struct vpac_r5f_dev *dev;
	struct v4l2_ctrl_handler ctrl_hdl;

	u32 width;
	u32 height;
	u32 in_fourcc;
	u32 out_fourcc;
	u32 in_bytesperline;
	u32 in_sizeimage;
	u32 out_bytesperline;
	u32 out_sizeimage;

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

static struct vpac_r5f_dev *g_r5f_dev;

/* ---------------- Shared-Memory RPC to mcu2_0 R5F ---------------- */

static int r5f_send_cmd(struct vpac_r5f_dev *dev, u32 cmd,
			u64 src_pa, u64 dst_pa,
			const struct vpac_viss_params *p,
			u32 *out_hw_us, u32 *out_status,
			u32 *out_r0, u32 *out_r1)
{
	struct vpac_r5f_shm __iomem *shm = (struct vpac_r5f_shm __iomem *)dev->shm_io;
	ktime_t deadline;
	u32 seq;

	if (p)
		memcpy_toio(&shm->params, p, sizeof(*p));
	writeq(src_pa, &shm->src_pa);
	writeq(dst_pa, &shm->dst_pa);
	writel(cmd, &shm->cmd);
	wmb();

	seq = ++dev->seq;
	writel(seq, &shm->cmd_seq);
	wmb();

	/* Outwait the R5F: 200 ms frame timeout plus recovery of either engine */
	deadline = ktime_add_ms(ktime_get(), 600);
	do {
		if (readl(&shm->ack_seq) == seq) {
			rmb();
			if (out_hw_us)  *out_hw_us  = readl(&shm->hw_us);
			if (out_status) *out_status = readl(&shm->status);
			if (out_r0)     *out_r0     = readl(&shm->resp_in);
			if (out_r1)     *out_r1     = readl(&shm->resp_out);
			return 0;
		}
		usleep_range(25, 50);
	} while (ktime_before(ktime_get(), deadline));
	return -ETIMEDOUT;
}

static int r5f_send_msc(struct vpac_r5f_dev *dev,
			u64 src_pa, u64 dst_pa,
			const struct vpac_msc_params *m,
			u32 *out_hw_us, u32 *out_status,
			u32 *out_r0, u32 *out_r1)
{
	struct vpac_r5f_shm __iomem *shm = (struct vpac_r5f_shm __iomem *)dev->shm_io;
	ktime_t deadline;
	u32 seq;

	memcpy_toio(&shm->msc_params, m, sizeof(*m));
	writeq(src_pa, &shm->msc_src_pa);
	writeq(dst_pa, &shm->msc_dst_pa);
	wmb();

	seq = ++dev->msc_seq;
	writel(seq, &shm->msc_cmd_seq);
	wmb();

	/* Outwait the R5F: 2 x 200 ms Y+UV timeout plus recovery of either engine */
	deadline = ktime_add_ms(ktime_get(), 600);
	do {
		if (readl(&shm->msc_ack_seq) == seq) {
			rmb();
			if (out_hw_us)  *out_hw_us  = readl(&shm->msc_hw_us);
			if (out_status) *out_status = readl(&shm->msc_status);
			if (out_r0)     *out_r0     = readl(&shm->msc_resp_in);
			if (out_r1)     *out_r1     = readl(&shm->msc_resp_out);
			return 0;
		}
		usleep_range(25, 50);
	} while (ktime_before(ktime_get(), deadline));
	return -ETIMEDOUT;
}

static void vpac_r5f_job_work(struct work_struct *work)
{
	struct vpac_r5f_dev *dev = container_of(work, struct vpac_r5f_dev, job_work);
	struct vpac_r5f_ctx *ctx = v4l2_m2m_get_curr_priv(dev->m2m_dev);
	struct vb2_v4l2_buffer *src_vb, *dst_vb;
	struct vpac_viss_params p;
	dma_addr_t src_pa, dst_pa;
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	u32 hw_us = 0, st = 0, r0 = 0, r1 = 0;
	ktime_t t0, t1;
	int ret;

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

	mutex_lock(&dev->rpc_lock);
	if (ctx->lsc_custom_gen && dev->shm_lsc_gen != ctx->lsc_custom_gen) {
		memcpy_toio(dev->shm_io + VPAC_R5F_LSC_OFF,
			    &ctx->lsc_tbl, sizeof(ctx->lsc_tbl));
		dev->shm_lsc_gen = ctx->lsc_custom_gen;
	}
	t0 = ktime_get();
	ret = r5f_send_cmd(dev, VPAC_R5F_CMD_FRAME, (u64)src_pa, (u64)dst_pa,
			   &p, &hw_us, &st, &r0, &r1);
	t1 = ktime_get();

	if (ret == 0 && st == 0) {
		u64 rpc_us = (u64)ktime_to_us(ktime_sub(t1, t0));

		if (dev->sl2_h3a_io) {
			memcpy_fromio(dev->h3a_raw_buf, dev->sl2_h3a_io,
				      sizeof(dev->h3a_raw_buf));
			vpac_viss_hw_parse_h3a(dev->h3a_raw_buf, &p,
					       ++ctx->h3a_seq, &ctx->h3a_stats);
		}
		dev->last_hw_us = hw_us;
		dev->total_hw_us += hw_us;
		dev->last_rpc_us = rpc_us;
		dev->total_rpc_us += rpc_us;
		dev->frames_ok++;
		state = VB2_BUF_STATE_DONE;
	} else {
		dev->frames_err++;
		dev_err_ratelimited(&dev->pdev->dev,
				    "R5F frame failed: ret=%d status=%u resp=[0x%x,0x%x] pipe0=0x%x\n",
				    ret, st, r0, r1,
				    readl(&((struct vpac_r5f_shm __iomem *)dev->shm_io)->pipe0_status));
	}
	mutex_unlock(&dev->rpc_lock);

	v4l2_m2m_buf_copy_metadata(src_vb, dst_vb);
	vb2_set_plane_payload(&dst_vb->vb2_buf, 0, ctx->out_sizeimage);

	v4l2_m2m_buf_done(src_vb, state);
	v4l2_m2m_buf_done(dst_vb, state);
	v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);
}

static void vpac_r5f_device_run(void *priv)
{
	struct vpac_r5f_ctx *ctx = priv;

	queue_work(ctx->dev->wq, &ctx->dev->job_work);
}

static const struct v4l2_m2m_ops vpac_r5f_m2m_ops = {
	.device_run = vpac_r5f_device_run,
};

/* ---------------- V4L2 Controls ---------------- */

static int vpac_r5f_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vpac_r5f_ctx *ctx =
		container_of(ctrl->handler, struct vpac_r5f_ctx, ctrl_hdl);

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
	default: return -EINVAL;
	}
	return 0;
}

static int vpac_r5f_g_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vpac_r5f_ctx *ctx =
		container_of(ctrl->handler, struct vpac_r5f_ctx, ctrl_hdl);

	if (ctrl->id == VPAC_CID_H3A_STATS) {
		memcpy(ctrl->p_new.p_u8, &ctx->h3a_stats, sizeof(ctx->h3a_stats));
		return 0;
	}
	return -EINVAL;
}

static const struct v4l2_ctrl_ops vpac_r5f_ctrl_ops = {
	.s_ctrl = vpac_r5f_s_ctrl,
	.g_volatile_ctrl = vpac_r5f_g_volatile_ctrl,
};

static const struct v4l2_ctrl_config vpac_custom_ctrls[] = {
	{
		.ops  = &vpac_r5f_ctrl_ops,
		.id   = VPAC_CID_NSF4_STRENGTH,
		.name = "Spatial Denoise (NSF4V)",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min  = 0, .max = 100, .step = 1, .def = 30,
	},
	{
		.ops  = &vpac_r5f_ctrl_ops,
		.id   = VPAC_CID_DPC_STRENGTH,
		.name = "Defect Pixel (OTF DPC)",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min  = 0, .max = 100, .step = 1, .def = 50,
	},
	{
		.ops  = &vpac_r5f_ctrl_ops,
		.id   = VPAC_CID_LSC_STRENGTH,
		.name = "Lens Shading (LSC)",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min  = 0, .max = 100, .step = 1, .def = 45,
	},
	{
		.ops  = &vpac_r5f_ctrl_ops,
		.id   = VPAC_CID_GLBCE_STRENGTH,
		.name = "Local WDR Contrast (GLBCE)",
		.type = V4L2_CTRL_TYPE_INTEGER,
		.min  = 0, .max = 100, .step = 1, .def = 0,
	},
	{
		.ops  = &vpac_r5f_ctrl_ops,
		.id   = VPAC_CID_CCM_ENABLE,
		.name = "Color Matrix (CCM)",
		.type = V4L2_CTRL_TYPE_BOOLEAN,
		.min  = 0, .max = 1, .step = 1, .def = 1,
	},
	{
		.ops  = &vpac_r5f_ctrl_ops,
		.id   = VPAC_CID_LSC_TABLE,
		.name = "Flat-Field LSC Table",
		.type = V4L2_CTRL_TYPE_U8,
		.min  = 0, .max = 255, .step = 1, .def = 0,
		.dims = { sizeof(struct vpac_lsc_table) },
	},
	{
		.ops   = &vpac_r5f_ctrl_ops,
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
	struct vpac_r5f_ctx *ctx = vb2_get_drv_priv(vq);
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
	struct vpac_r5f_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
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
	struct vpac_r5f_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void vpac_vb2_stop_streaming(struct vb2_queue *q)
{
	struct vpac_r5f_ctx *ctx = vb2_get_drv_priv(q);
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
	.queue_setup    = vpac_vb2_queue_setup,
	.buf_prepare    = vpac_vb2_buf_prepare,
	.buf_queue      = vpac_vb2_buf_queue,
	.stop_streaming = vpac_vb2_stop_streaming,
};

static int vpac_queue_init(void *priv, struct vb2_queue *src_vq,
			   struct vb2_queue *dst_vq)
{
	struct vpac_r5f_ctx *ctx = priv;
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

static void vpac_update_sizes(struct vpac_r5f_ctx *ctx)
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
	strscpy(cap->card, "TI VPAC0 VISS0 ISP (R5F mcu2_0)", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:" DRV_NAME, sizeof(cap->bus_info));
	return 0;
}

static int vpac_enum_fmt_out(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index == 0) { f->pixelformat = V4L2_PIX_FMT_SRGGB10; return 0; }
	if (f->index == 1) { f->pixelformat = V4L2_PIX_FMT_SGRBG10; return 0; }
	if (f->index == 2) { f->pixelformat = V4L2_PIX_FMT_SGRBG8;  return 0; }
	if (f->index == 3) { f->pixelformat = V4L2_PIX_FMT_SRGGB12; return 0; }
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
	struct vpac_r5f_ctx *ctx;
	bool is_out = V4L2_TYPE_IS_OUTPUT(f->type);

	if (!fh)
		return -EINVAL;
	ctx = container_of(fh, struct vpac_r5f_ctx, fh);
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
	struct vpac_r5f_ctx *ctx = fh ? container_of(fh, struct vpac_r5f_ctx, fh) : NULL;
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
	struct vpac_r5f_ctx *ctx;
	struct vb2_queue *out_vq, *cap_vq;
	int ret;

	if (!fh)
		return -EINVAL;
	ctx = container_of(fh, struct vpac_r5f_ctx, fh);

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
	.vidioc_querycap         = vpac_querycap,
	.vidioc_enum_fmt_vid_out = vpac_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = vpac_enum_fmt_cap,
	.vidioc_g_fmt_vid_out    = vpac_g_fmt,
	.vidioc_g_fmt_vid_cap    = vpac_g_fmt,
	.vidioc_try_fmt_vid_out  = vpac_try_fmt,
	.vidioc_try_fmt_vid_cap  = vpac_try_fmt,
	.vidioc_s_fmt_vid_out    = vpac_s_fmt,
	.vidioc_s_fmt_vid_cap    = vpac_s_fmt,
	.vidioc_reqbufs          = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf         = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf             = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf            = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf           = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon         = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff        = v4l2_m2m_ioctl_streamoff,
	.vidioc_subscribe_event  = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int vpac_open(struct file *file)
{
	struct vpac_r5f_dev *dev = video_drvdata(file);
	struct vpac_r5f_ctx *ctx;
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
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_r5f_ctrl_ops,
			  V4L2_CID_RED_BALANCE, 100, 4000, 1, 1000);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_r5f_ctrl_ops,
			  V4L2_CID_BLUE_BALANCE, 100, 4000, 1, 1000);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_r5f_ctrl_ops,
			  V4L2_CID_GAIN, 100, 4000, 1, 1000);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_r5f_ctrl_ops,
			  V4L2_CID_BRIGHTNESS, 0, 1023, 1, 64);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_r5f_ctrl_ops,
			  V4L2_CID_GAMMA, 100, 300, 1, 220);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_r5f_ctrl_ops,
			  V4L2_CID_CONTRAST, 50, 150, 1, 100);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_r5f_ctrl_ops,
			  V4L2_CID_SATURATION, 0, 200, 1, 100);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &vpac_r5f_ctrl_ops,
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
	struct vpac_r5f_ctx *ctx = container_of(fh, struct vpac_r5f_ctx, fh);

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

/* ---------------- VPAC0 MSC0 Hardware Multi-Scaler M2M Device ---------------- */

static u32 msc_payload_size(u32 fourcc, u32 w, u32 h)
{
	if (fourcc == V4L2_PIX_FMT_NV16)
		return w * h * 2U;
	if (fourcc == V4L2_PIX_FMT_NV12)
		return (w * h * 3U) / 2U;
	return w * h;
}

static u32 msc_sizeimage(u32 fourcc, u32 w, u32 h, bool is_cap)
{
	u32 sz = msc_payload_size(fourcc, w, h);

	if (is_cap && fourcc == V4L2_PIX_FMT_NV12) {
		u32 vxe_min = (ALIGN(w, 64U) * ALIGN(h, 16U) * 3U) / 2U;

		if (sz < vxe_min)
			sz = vxe_min;
	}
	return sz;
}

static u32 msc_min_dim(u32 in_dim, u32 abs_min)
{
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

static void vpac_msc_job_work(struct work_struct *work)
{
	struct vpac_r5f_dev *dev = container_of(work, struct vpac_r5f_dev, msc_job_work);
	struct vpac_msc_ctx *ctx = v4l2_m2m_get_curr_priv(dev->msc_m2m_dev);
	struct vb2_v4l2_buffer *src_vb, *dst_vb;
	struct vpac_msc_params m;
	dma_addr_t src_pa, dst_pa;
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	u32 hw_us = 0, st = 0, r0 = 0, r1 = 0;
	int ret;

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

	memset(&m, 0, sizeof(m));
	m.in_width   = ctx->in_width;
	m.in_height  = ctx->in_height;
	m.in_stride  = ctx->in_bytesperline;
	m.out_width  = ctx->out_width;
	m.out_height = ctx->out_height;
	m.out_stride = ctx->out_bytesperline;
	if (ctx->in_fourcc == V4L2_PIX_FMT_NV16 && ctx->out_fourcc == V4L2_PIX_FMT_NV12)
		m.fmt = VPAC_MSC_FMT_NV16_NV12;
	else if (ctx->in_fourcc != V4L2_PIX_FMT_GREY &&
		 ctx->out_fourcc == V4L2_PIX_FMT_NV12)
		m.fmt = VPAC_MSC_FMT_NV12;
	else
		m.fmt = VPAC_MSC_FMT_GREY;

	mutex_lock(&dev->msc_rpc_lock);
	ret = r5f_send_msc(dev, (u64)src_pa, (u64)dst_pa,
			   &m, &hw_us, &st, &r0, &r1);
	if (ret == 0 && st == 0) {
		dev->last_msc_us = hw_us;
		dev->total_msc_us += hw_us;
		dev->msc_ok++;
		state = VB2_BUF_STATE_DONE;
	} else {
		dev->msc_err++;
		dev_err_ratelimited(&dev->pdev->dev,
				    "R5F MSC failed: %ux%u->%ux%u ret=%d st=%u resp=[0x%x,0x%x]\n",
				    m.in_width, m.in_height, m.out_width, m.out_height,
				    ret, st, r0, r1);
	}
	mutex_unlock(&dev->msc_rpc_lock);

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
	strscpy(cap->driver, "ti-vpac-msc-r5f", sizeof(cap->driver));
	strscpy(cap->card, "TI VPAC0 MSC0 Scaler (R5F mcu2_0)", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:ti-vpac-msc-r5f", sizeof(cap->bus_info));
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
	struct vpac_r5f_dev *dev = video_drvdata(file);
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

/* ---------------- Sysfs stats ---------------- */

static ssize_t stats_show(struct device *d, struct device_attribute *attr, char *buf)
{
	struct vpac_r5f_dev *dev = g_r5f_dev;
	u64 avg_hw  = dev->frames_ok ? div64_u64(dev->total_hw_us, dev->frames_ok) : 0;
	u64 avg_rpc = dev->frames_ok ? div64_u64(dev->total_rpc_us, dev->frames_ok) : 0;
	u64 avg_msc = dev->msc_ok ? div64_u64(dev->total_msc_us, dev->msc_ok) : 0;

	return sysfs_emit(buf,
			  "frames_ok=%llu frames_err=%llu last_hw_us=%llu avg_hw_us=%llu "
			  "last_rpc_us=%llu avg_rpc_us=%llu utc=[%u,%u] cq=[%u,%u] "
			  "msc_ok=%llu msc_err=%llu last_msc_us=%llu avg_msc_us=%llu msc_utc=[%u,%u]\n",
			  dev->frames_ok, dev->frames_err,
			  dev->last_hw_us, avg_hw, dev->last_rpc_us, avg_rpc,
			  dev->utc_in_ch, dev->utc_out_ch,
			  dev->cq_in_ring, dev->cq_out_ring,
			  dev->msc_ok, dev->msc_err,
			  dev->last_msc_us, avg_msc,
			  dev->utc_msc_in_ch, dev->utc_msc_out_ch);
}
static DEVICE_ATTR_RO(stats);

/* ---------------- Module Init / Exit ---------------- */

static int __init ti_vpac_viss_r5f_init(void)
{
	struct vpac_r5f_dev *dev;
	struct vpac_r5f_shm __iomem *shm;
	struct device_node *navss_np;
	u32 magic = 0, state = 0;
	int ret, i;

	dev = kzalloc(sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	mutex_init(&dev->lock);
	mutex_init(&dev->msc_lock);
	mutex_init(&dev->rpc_lock);
	mutex_init(&dev->msc_rpc_lock);
	INIT_WORK(&dev->job_work, vpac_r5f_job_work);
	INIT_WORK(&dev->msc_job_work, vpac_msc_job_work);

	dev->pdev = platform_device_register_simple(DRV_NAME, -1, NULL, 0);
	if (IS_ERR(dev->pdev)) {
		ret = PTR_ERR(dev->pdev);
		goto err_free;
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
		goto err_pdev;
	}
	ret = of_dma_configure(&dev->pdev->dev, navss_np, true);
	of_node_put(navss_np);
	if (ret)
		goto err_pdev;

	dev->shm_io = ioremap_wc(VPAC_R5F_SHM_PHYS, VPAC_R5F_SHM_SIZE);
	if (!dev->shm_io) {
		ret = -ENOMEM;
		goto err_pdev;
	}
	dev->sl2_h3a_io = ioremap_wc(VPAC0_SL2_PHYS + VPAC_SL2_H3A_OFF, VPAC_SL2_H3A_SIZE);
	shm = (struct vpac_r5f_shm __iomem *)dev->shm_io;

	/* Wait up to 2s for mcu2_0 R5F firmware to reach READY */
	for (i = 0; i < 200; i++) {
		magic = readl(&shm->magic);
		state = readl(&shm->state);
		if (magic == VPAC_R5F_MAGIC && state == VPAC_R5F_STATE_READY)
			break;
		if (magic == VPAC_R5F_MAGIC && state == VPAC_R5F_STATE_ERROR) {
			dev_err(&dev->pdev->dev,
				"R5F firmware init error: step=%u err=%d\n",
				readl(&shm->init_step), (s32)readl(&shm->init_err));
			ret = -EIO;
			goto err_shm;
		}
		msleep(10);
	}
	if (magic != VPAC_R5F_MAGIC || state != VPAC_R5F_STATE_READY ||
	    readl(&shm->version) != VPAC_R5F_VERSION) {
		dev_err(&dev->pdev->dev,
			"R5F firmware not ready (magic=0x%x ver=%u exp=%u state=%u step=%u err=%d)\n",
			magic, readl(&shm->version), VPAC_R5F_VERSION,
			state, readl(&shm->init_step), (s32)readl(&shm->init_err));
		ret = -ENODEV;
		goto err_shm;
	}

	dev->seq            = readl(&shm->ack_seq);
	dev->msc_seq        = readl(&shm->msc_ack_seq);
	dev->utc_in_ch      = readl(&shm->utc_in_ch);
	dev->utc_out_ch     = readl(&shm->utc_out_ch);
	dev->cq_in_ring     = readl(&shm->cq_in_ring);
	dev->cq_out_ring    = readl(&shm->cq_out_ring);
	dev->utc_msc_in_ch  = readl(&shm->utc_msc_in_ch);
	dev->utc_msc_out_ch = readl(&shm->utc_msc_out_ch);

	dev->wq = alloc_workqueue("vpac_r5f_viss_wq", WQ_HIGHPRI | WQ_UNBOUND, 1);
	if (!dev->wq) {
		ret = -ENOMEM;
		goto err_shm;
	}
	dev->msc_wq = alloc_workqueue("vpac_r5f_msc_wq", WQ_HIGHPRI | WQ_UNBOUND, 1);
	if (!dev->msc_wq) {
		ret = -ENOMEM;
		goto err_wq;
	}

	strscpy(dev->v4l2_dev.name, DRV_NAME, sizeof(dev->v4l2_dev.name));
	ret = v4l2_device_register(&dev->pdev->dev, &dev->v4l2_dev);
	if (ret)
		goto err_wq;

	dev->m2m_dev = v4l2_m2m_init(&vpac_r5f_m2m_ops);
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

	strscpy(dev->msc_vfd.name, "ti-vpac-msc-r5f", sizeof(dev->msc_vfd.name));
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

	g_r5f_dev = dev;
	device_create_file(&dev->pdev->dev, &dev_attr_stats);

	dev_info(&dev->pdev->dev,
		 "R5F mcu2_0 VPAC0 VISS0 (/dev/%s) + MSC0 (/dev/%s) registered (UTC1 ch %u..%u)\n",
		 video_device_node_name(&dev->vfd),
		 video_device_node_name(&dev->msc_vfd),
		 dev->utc_in_ch, dev->utc_msc_out_ch);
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
err_shm:
	if (dev->sl2_h3a_io)
		iounmap(dev->sl2_h3a_io);
	iounmap(dev->shm_io);
err_pdev:
	platform_device_unregister(dev->pdev);
err_free:
	kfree(dev);
	return ret;
}

static void __exit ti_vpac_viss_r5f_exit(void)
{
	struct vpac_r5f_dev *dev = g_r5f_dev;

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

	/* Leave R5F firmware idle and ready so modprobe can re-attach without
	 * restarting remoteproc. Stopping 5c00000.r5f via remoteproc sends
	 * RP_MBOX_SHUTDOWN, which tears down VPAC0 UTC channels cleanly.
	 */

	if (dev->sl2_h3a_io)
		iounmap(dev->sl2_h3a_io);
	iounmap(dev->shm_io);
	platform_device_unregister(dev->pdev);
	kfree(dev);
	g_r5f_dev = NULL;
}

module_init(ti_vpac_viss_r5f_init);
module_exit(ti_vpac_viss_r5f_exit);
MODULE_LICENSE("GPL");
MODULE_AUTHOR("BeagleBoneAI64-isp-demo");
MODULE_DESCRIPTION("Linux V4L2 M2M frontend for bare-metal mcu2_0 R5F VPAC0/VISS0 ISP");
