/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * OS-independent TI J721E (TDA4VM) VPAC0/VISS0 + HTS + DRU1 Type-9 TR
 * hardware programming engine.
 *
 * Shared verbatim between:
 *   - Option 1: Pure Linux A72 V4L2 M2M kernel driver (ti_vpac_viss.ko)
 *   - Option 2: Bare-metal Cortex-R5F mcu2_0 firmware (j7-main-r5f0_0-fw)
 */
#ifndef VPAC_VISS_HW_H
#define VPAC_VISS_HW_H

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/io.h>
#include <linux/string.h>
typedef u8  viss_u8;
typedef u16 viss_u16;
typedef u32 viss_u32;
typedef u64 viss_u64;
typedef s16 viss_s16;
typedef s32 viss_s32;
typedef void __iomem *viss_iomem_t;
static inline viss_u32 viss_rd32(viss_iomem_t base, viss_u32 off)
{
	return readl(base + off);
}
static inline void viss_wr32(viss_iomem_t base, viss_u32 off, viss_u32 val)
{
	writel(val, base + off);
}
#else
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>
typedef uint8_t  viss_u8;
typedef uint16_t viss_u16;
typedef uint32_t viss_u32;
typedef uint64_t viss_u64;
typedef int16_t  viss_s16;
typedef int32_t  viss_s32;
typedef uintptr_t viss_iomem_t;
static inline viss_u32 viss_rd32(viss_iomem_t base, viss_u32 off)
{
	return *(volatile uint32_t *)(base + off);
}
static inline void viss_wr32(viss_iomem_t base, viss_u32 off, viss_u32 val)
{
	*(volatile uint32_t *)(base + off) = val;
}
#endif

/* Physical addresses on J721E / TDA4VM */
#define VPAC0_HTS_PHYS       0x0F008000ULL
#define VPAC0_HTS_SIZE       0x00004000U
#define VPAC0_VISS_PHYS      0x0F080000ULL
#define VPAC0_VISS_SIZE      0x00060000U
#define VPAC0_DRU1_PHYS      0x0F300000ULL
#define VPAC0_DRU1_SIZE      0x00080000U
#define VPAC0_SL2_PHYS       0x4F00000000ULL

/* VISS sub-block offsets from VPAC0_VISS_PHYS */
#define VISS_TOP_OFF         0x00000U
#define VISS_LSE_OFF         0x00400U
#define VISS_GLBCE_OFF       0x03800U
#define VISS_CFA_OFF         0x08000U
#define VISS_FCC_OFF         0x10000U
#define VISS_RAWFE_OFF       0x20000U
#define VISS_RAWFE_LSC_OFF   0x28000U
#define VISS_NSF4V_OFF       0x40000U
#define VISS_EE_OFF          0x50000U

/* HTS register offsets from VPAC0_HTS_PHYS */
#define HTS_PIPE0_CTL        0x0000U
#define HTS_HWA0_SCH         0x0050U
#define HTS_HWA0_HOP         0x0054U
#define HTS_HWA0_WD          0x0058U
#define HTS_HWA0_BW          0x005CU
#define HTS_HWA0_CONS0       0x0060U
#define HTS_HWA0_PROD2       0x00A0U
#define HTS_HWA0_PROD2B      0x00A4U
#define HTS_HWA0_PROD2C      0x00A8U
#define HTS_HWA0_PROD3       0x00B4U
#define HTS_HWA0_PROD3B      0x00B8U
#define HTS_HWA0_PROD3C      0x00BCU
#define HTS_DMA0_SCH         0x09A8U
#define HTS_DMA0_HOP         0x09ACU
#define HTS_DMA0_PROD0       0x09B8U
#define HTS_DMA0_PROD0B      0x09BCU
#define HTS_DMA0_PROD0C      0x09C0U
#define HTS_DMA242_SCH       0x21DCU
#define HTS_DMA242_C0        0x21ECU
#define HTS_DMA243_SCH       0x21F0U
#define HTS_DMA243_C0        0x2200U

/* SL2 circular line-buffer layout (within 2 MB VPAC0_SL2)
 * 28 input lines (93 KB @ 1640px) gives >=20-line preload headroom so even the
 * full RAWFE + NSF4V(7L) + GLBCE(1L) + CFA(3L) + EE(2L) pipe never races DMA0.
 */
#define VPAC_CBUF_IN_LINES   28U
#define VPAC_CBUF_OUT_LINES  8U
#define VPAC_SL2_IN_OFF      0x00000U
#define VPAC_SL2_OUT0_OFF    0x20000U

/* Supported Bayer patterns */
#define VPAC_BAYER_RGGB      0U
#define VPAC_BAYER_GRBG      1U
#define VPAC_BAYER_GBRG      2U
#define VPAC_BAYER_BGGR      3U

/* Supported output formats */
#define VPAC_OUT_FMT_YUYV    0U
#define VPAC_OUT_FMT_UYVY    1U

/* Custom V4L2 user control IDs (shared by Option 1, Option 2, and Python client) */
#define VPAC_CID_BASE            (0x00980900U + 0x1000U)
#define VPAC_CID_NSF4_STRENGTH   (VPAC_CID_BASE + 0U) /* 0..100: Spatial Denoise (NSF4V) */
#define VPAC_CID_DPC_STRENGTH    (VPAC_CID_BASE + 1U) /* 0..100: Defect Pixel (OTF DPC) */
#define VPAC_CID_LSC_STRENGTH    (VPAC_CID_BASE + 2U) /* 0..100: Lens Shading (LSC) */
#define VPAC_CID_GLBCE_STRENGTH  (VPAC_CID_BASE + 3U) /* 0..100: Local WDR Contrast (GLBCE) */
#define VPAC_CID_CCM_ENABLE      (VPAC_CID_BASE + 4U) /* 0..1:   IMX219 D65 3x3 CCM */

/*
 * CPPI5 Type-9 Transfer Request (64 bytes, 64-byte aligned).
 * VPAC0_DRU1 supports TR Types 8, 9, 10, 11 (not Type 15).
 */
struct vpac_tr9 {
	viss_u32 flags;
	viss_u16 icnt0;
	viss_u16 icnt1;
	viss_u64 addr;
	viss_s32 dim1;
	viss_u16 icnt2;
	viss_u16 icnt3;
	viss_s32 dim2;
	viss_s32 dim3;
	viss_u32 fmtflags;
	viss_s32 ddim1;
	viss_u64 daddr;
	viss_s32 ddim2;
	viss_s32 ddim3;
	viss_u16 dicnt0;
	viss_u16 dicnt1;
	viss_u16 dicnt2;
	viss_u16 dicnt3;
} __attribute__((packed, aligned(64)));

/*
 * CPPI5 TR Packet Descriptor supporting 1 or 2 Type-9 TR records
 * (2nd TR handles tail lines when height is not divisible by CBUF lines).
 * Response word(s) immediately follow the last TR record (at tr[ntr]).
 * Total size: 256 bytes, 256-byte aligned.
 */
struct vpac_trpd {
	viss_u32 info0;
	viss_u32 info1;
	viss_u32 info2;
	viss_u32 tag;
	viss_u8  pad[48];
	struct vpac_tr9 tr[2];
	viss_u32 response[2];
	viss_u32 pad2[14];
} __attribute__((aligned(256)));

struct vpac_viss_params {
	viss_u16 width;
	viss_u16 height;
	viss_u16 in_stride;    /* DDR input bytes per line (0 => width * bpp) */
	viss_u16 out_stride;   /* DDR output bytes per line (0 => width * 2) */
	viss_u8  in_bayer;     /* VPAC_BAYER_* */
	viss_u8  in_bits;      /* 10 (16-bit container RG10) or 8 */
	viss_u8  out_fmt;      /* VPAC_OUT_FMT_YUYV or UYVY */
	viss_u8  gamma_enable; /* 1 = hardware 513-entry gamma/contrast LUT, 0 = linear */
	viss_u16 black_level;  /* subtracted in RAWFE WB2 (IMX219: 64) */
	/* Gains in 1/1000ths (1000 = 1.000x). Auto-scaled for 10->12b RAWFE! */
	viss_u16 r_gain_milli;
	viss_u16 g_gain_milli;
	viss_u16 b_gain_milli;
	viss_u16 global_gain_milli;
	/* Optional 3x3 CCM in S12Q8 (256 = 1.0). Set use_ccm=1 to apply. */
	viss_u8  use_ccm;
	viss_s16 ccm[3][3];
	/* Full VISS0 hardware ISP tuning controls */
	viss_u8  dpc_strength;   /* 0=off, 1..100 (RAWFE OTF DPC) */
	viss_u8  lsc_strength;   /* 0=off, 1..100 (RAWFE 2D LSC) */
	viss_u8  nsf4_strength;  /* 0=off, 1..100 (VISS NSF4V spatial denoiser) */
	viss_u8  glbce_strength; /* 0=off, 1..100 (VISS GLBCE local WDR contrast) */
	viss_u8  ee_strength;    /* 0=off, 1..100 (FCP EE 5x5 edge sharpener) */
	viss_u8  rsv_pad;
	viss_u16 gamma_centi;    /* 100..300 (1.00..3.00, default 220 = 2.20) */
	viss_u16 contrast_pct;   /* 50..150 (default 100) */
	viss_u16 saturation_pct; /* 0..200 (default 100) */
};

/* Cached hardware state so per-frame updates only touch changed LUTs/blocks */
struct vpac_viss_hw_cache {
	viss_u8  valid;
	viss_u8  in_bayer;
	viss_u8  in_bits;
	viss_u8  out_fmt;
	viss_u16 width;
	viss_u16 height;
	viss_u8  dpc_strength;
	viss_u8  lsc_strength;
	viss_u8  nsf4_strength;
	viss_u8  glbce_strength;
	viss_u8  ee_strength;
	viss_u8  gamma_enable;
	viss_u16 gamma_centi;
	viss_u16 contrast_pct;
	viss_u8  glbce_inited;
};

void vpac_viss_params_default_imx219(struct vpac_viss_params *p,
				     viss_u16 width, viss_u16 height);

void vpac_viss_hw_configure(viss_iomem_t viss, viss_iomem_t hts,
			    const struct vpac_viss_params *p,
			    viss_u16 utc_in_ch, viss_u16 utc_out_ch);

void vpac_viss_hw_apply_frame(viss_iomem_t viss, viss_iomem_t hts,
			      struct vpac_viss_hw_cache *cache,
			      const struct vpac_viss_params *p,
			      viss_u16 utc_in_ch, viss_u16 utc_out_ch);

void vpac_viss_hw_update_wb_ccm(viss_iomem_t viss,
				const struct vpac_viss_params *p);

void vpac_viss_hw_build_trpds(struct vpac_trpd *in_desc,
			      struct vpac_trpd *out_desc,
			      viss_u64 src_pa, viss_u64 dst_pa,
			      viss_u16 cq_in, viss_u16 cq_out,
			      const struct vpac_viss_params *p);

static inline viss_u32 vpac_trpd_get_response(const struct vpac_trpd *d)
{
	viss_u32 ntr = (d->info0 & 0x3fffU) + 1U;
	/* Response array begins right after tr[ntr - 1] (offset 64 + ntr*64) */
	const viss_u32 *resp = (const viss_u32 *)((const viss_u8 *)d + 64U + ntr * 64U);
	return resp[ntr - 1U];
}

static inline void vpac_viss_hw_trigger(viss_iomem_t hts)
{
	viss_wr32(hts, HTS_PIPE0_CTL, 1U);
}

static inline int vpac_viss_hw_is_idle(viss_iomem_t hts)
{
	return (viss_rd32(hts, HTS_PIPE0_CTL) == 0U);
}

#endif /* VPAC_VISS_HW_H */
