/* SPDX-License-Identifier: GPL-2.0 OR MIT */
/*
 * OS-independent TI J721E (TDA4VM) VPAC0/VISS0 + HTS + DRU1 Type-9 TR
 * hardware programming engine.
 *
 * Shared verbatim between:
 *   - Option 1: Bare-metal Cortex-R5F mcu2_0 firmware (j7-main-r5f0_0-fw)
 *   - Option 2: Pure Linux A72 V4L2 M2M kernel driver (ti_vpac_viss.ko)
 */
#ifndef VPAC_VISS_HW_H
#define VPAC_VISS_HW_H

#ifdef __KERNEL__
#include <linux/types.h>
#include <linux/delay.h>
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
static inline void viss_udelay(viss_u32 us)
{
	if (us >= 10U)
		usleep_range(us, us * 2U);
	else
		udelay(us);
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
void viss_udelay(viss_u32 us); /* provided by the firmware */
#endif

/* Physical addresses on J721E / TDA4VM */
#define VPAC0_HTS_PHYS       0x0F008000ULL
#define VPAC0_HTS_SIZE       0x00004000U
#define VPAC0_VISS_PHYS      0x0F080000ULL
#define VPAC0_VISS_SIZE      0x00060000U
#define VPAC0_MSC_PHYS       0x0F1C0000ULL
#define VPAC0_MSC_SIZE       0x00001000U
#define VPAC0_DRU1_PHYS      0x0F300000ULL
#define VPAC0_DRU1_SIZE      0x00080000U
#define VPAC0_SL2_PHYS       0x4F00000000ULL

/* MSC sub-block offsets from VPAC0_MSC_PHYS */
#define MSC_CORE_OFF         0x0000U
#define MSC_LSE_OFF          0x0800U

/* VISS sub-block offsets from VPAC0_VISS_PHYS */
#define VISS_TOP_OFF         0x00000U
#define VISS_LSE_OFF         0x00400U
#define VISS_GLBCE_OFF       0x03800U
#define VISS_CFA_OFF         0x08000U
#define VISS_FCC_OFF         0x10000U
#define VISS_RAWFE_OFF       0x20000U
#define VISS_H3A_OFF         0x20400U
#define VISS_RAWFE_LSC_OFF   0x28000U
#define VISS_NSF4V_OFF       0x40000U
#define VISS_EE_OFF          0x50000U

/* HTS register offsets from VPAC0_HTS_PHYS */
#define HTS_PIPE0_CTL        0x0000U
#define HTS_PIPE1_CTL        0x0004U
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
#define HTS_HWA4_SCH         0x0330U
#define HTS_HWA4_HOP         0x0334U
#define HTS_HWA4_WD          0x0338U
#define HTS_HWA4_BW          0x033CU
#define HTS_HWA4_CONS0       0x0340U
#define HTS_HWA4_PROD0       0x0348U
#define HTS_HWA4_PROD0B      0x034CU
#define HTS_HWA4_PROD0C      0x0350U
#define HTS_DMA0_SCH         0x09A8U
#define HTS_DMA0_HOP         0x09ACU
#define HTS_DMA0_PROD0       0x09B8U
#define HTS_DMA0_PROD0B      0x09BCU
#define HTS_DMA0_PROD0C      0x09C0U
#define HTS_DMA32_SCH        0x0D40U
#define HTS_DMA32_HOP        0x0D44U
#define HTS_DMA32_PROD0      0x0D50U
#define HTS_DMA32_PROD0B     0x0D54U
#define HTS_DMA32_PROD0C     0x0D58U
#define HTS_DMA242_SCH       0x21DCU
#define HTS_DMA242_C0        0x21ECU
#define HTS_DMA243_SCH       0x21F0U
#define HTS_DMA243_C0        0x2200U
#define HTS_DMA304_SCH       0x2344U
#define HTS_DMA304_C0        0x2354U

/* DRU channel progress, offset from VPAC0_DRU1_PHYS: lines (31:16) and wraps (47:32) left */
#define DRU_CHRT_STATUS_CNT(ch) (0x60018U + (viss_u32)(ch) * 0x100U)

/* SL2 circular line-buffer layout (within 512 KB VPAC0_SL2: 0x00000..0x80000)
 * VISS0 (PIPE0) and MSC0 (PIPE1) use strictly non-overlapping SL2 partitions so
 * both hardware blocks execute concurrently in silicon without DDR/lock stalls:
 *   0x00000..0x58000 (352 KB): VISS0 IN  (44 lines @ 4056 px 10/12b = 8128 B/ln)
 *   0x58000..0x62000 ( 40 KB): VISS0 OUT0 (10 lines @ 4096 B/ln Y8; 5 @ YUYV)
 *   0x62000..0x6C000 ( 40 KB): VISS0 OUT1 (10 lines @ 4096 B/ln UV8)
 *   0x6C000..0x78000 ( 48 KB): MSC0 IN   (12 lines @ 4096 B/ln, DEPTH=6 -> 6-line guard > 5-tap)
 *   0x78000..0x7E000 ( 24 KB): MSC0 OUT  ( 6 lines @ 4096 B/ln, DEPTH=4 -> 2..20-line guard)
 *   0x7E000..0x80000 (  8 KB): H3A 8x6 linear AE/AWB stats buffer
 */
#define VPAC_CBUF_IN_LINES   44U
#define VPAC_CBUF_IN_DEPTH   38U
#define VPAC_CBUF_IN_THRESH  30U
#define VPAC_CBUF_OUT_LINES  10U
#define VPAC_CBUF_OUT_DEPTH  6U
#define VPAC_CBUF_UV_LINES   10U
#define VPAC_CBUF_UV_DEPTH   6U
#define VPAC_SL2_IN_OFF      0x00000U
#define VPAC_SL2_IN_SIZE     0x58000U /* 352 KB VISS0 input ring (0x00000..0x58000) */
#define VPAC_SL2_OUT0_OFF    0x58000U /*  40 KB VISS0 YUYV/Y8 output ring (0x58000..0x62000) */
#define VPAC_SL2_OUT0_SIZE   0x0A000U
#define VPAC_SL2_OUT1_OFF    0x62000U /*  40 KB VISS0 NV16/NV12 UV8 ring (0x62000..0x6C000) */
#define VPAC_SL2_OUT1_SIZE   0x0A000U
#define VPAC_SL2_MSC_IN_OFF  0x6C000U /*  48 KB MSC0 input ring (0x6C000..0x78000) */
#define VPAC_SL2_MSC_IN_SIZE 0x0C000U
#define VPAC_SL2_MSC_OUT_OFF 0x78000U /*  24 KB MSC0 output ring (0x78000..0x7E000) */
#define VPAC_SL2_MSC_OUT_SIZE 0x06000U
#define VPAC_SL2_H3A_OFF     0x7E000U /*   8 KB linear H3A AE/AWB stats ring (0x7E000..0x80000) */
#define VPAC_SL2_H3A_SIZE    0x02000U
#define VPAC_MSC_IN_LINES    12U
#define VPAC_MSC_OUT_LINES   6U
#define VPAC_MSC_IN_DEPTH    6U   /* Strictly < VPAC_MSC_IN_LINES: 6-line guard > 5-tap vertical kernel */
#define VPAC_MSC_OUT_DEPTH   4U   /* Strictly < VPAC_MSC_OUT_LINES: 2-line guard for DMA304 drain */

/* Supported Bayer patterns */
#define VPAC_BAYER_RGGB      0U
#define VPAC_BAYER_GRBG      1U
#define VPAC_BAYER_GBRG      2U
#define VPAC_BAYER_BGGR      3U

/* Supported output formats */
#define VPAC_OUT_FMT_YUYV    0U
#define VPAC_OUT_FMT_UYVY    1U
#define VPAC_OUT_FMT_NV16    2U /* Semi-planar 4:2:2 (Y8 + UV8, full H each) */

/* Supported MSC0 modes */
#define VPAC_MSC_FMT_GREY       0U /* GREY -> GREY */
#define VPAC_MSC_FMT_NV12       1U /* NV12 -> NV12 */
#define VPAC_MSC_FMT_NV16_NV12  2U /* NV16 -> NV12 (scales & converts 4:2:2->4:2:0) */

/* Custom V4L2 user control IDs (shared by Option 1, Option 2, and Python client) */
#define VPAC_CID_BASE            (0x00980900U + 0x1000U)
#define VPAC_CID_NSF4_STRENGTH   (VPAC_CID_BASE + 0U) /* 0..100: Spatial Denoise (NSF4V) */
#define VPAC_CID_DPC_STRENGTH    (VPAC_CID_BASE + 1U) /* 0..100: Defect Pixel (OTF DPC) */
#define VPAC_CID_LSC_STRENGTH    (VPAC_CID_BASE + 2U) /* 0..100: Lens Shading (LSC) */
#define VPAC_CID_GLBCE_STRENGTH  (VPAC_CID_BASE + 3U) /* 0..100: Local WDR Contrast (GLBCE) */
#define VPAC_CID_CCM_ENABLE      (VPAC_CID_BASE + 4U) /* 0..1:   Color Correction Matrix */
#define VPAC_CID_LSC_TABLE       (VPAC_CID_BASE + 5U) /* U8[3088]: Custom 2D Flat-Field LSC */
#define VPAC_CID_H3A_STATS       (VPAC_CID_BASE + 6U) /* U8[400]:  Hardware H3A 8x6 AE/AWB stats */

/* Hardware H3A 8x6 AE/AWB statistics grid (48 paxels, 400 bytes total) */
#define VPAC_H3A_MAGIC           0x48334131U /* "H3A1" */
#define VPAC_H3A_COLS            8U
#define VPAC_H3A_ROWS            6U
#define VPAC_H3A_PAXELS          (VPAC_H3A_COLS * VPAC_H3A_ROWS)

struct vpac_h3a_paxel {
	viss_u16 r_avg;    /* 10-bit mean R [0..1023] */
	viss_u16 g_avg;    /* 10-bit mean G [0..1023] */
	viss_u16 b_avg;    /* 10-bit mean B [0..1023] */
	viss_u16 unsat;    /* unsaturated 2x2 block count */
};

struct vpac_h3a_stats {
	viss_u32 magic;       /* VPAC_H3A_MAGIC */
	viss_u16 cols;        /* 8 */
	viss_u16 rows;        /* 6 */
	viss_u16 blk_per_win; /* total 2x2 subsampled blocks per paxel */
	viss_u16 in_bits;     /* 10 or 8 (H3A always outputs 10-bit scale) */
	viss_u32 frame_seq;   /* monotonic frame counter */
	struct vpac_h3a_paxel paxels[VPAC_H3A_PAXELS];
};

/* Custom 2D Flat-Field LSC table (64x64 grid, up to 32x24 = 768 entries) */
#define VPAC_LSC_MAGIC           0x4C534331U /* "LSC1" */
#define VPAC_LSC_MAX_ENTRIES     3584U /* 64x64 grid up to 4096x3072 (65x49=3185 <= 3584) */

struct vpac_lsc_table {
	viss_u32 magic;    /* VPAC_LSC_MAGIC when valid; 0 to revert to radial */
	viss_u16 gw;       /* grid width  = ceil(W/64) + 1 (27 for 1640, 19 for 1120) */
	viss_u16 gh;       /* grid height = ceil(H/64) + 1 (21 for 1232, 23 for 1360) */
	viss_u32 gen;      /* monotonic generation counter (0 = inactive) */
	viss_u32 flags;    /* reserved (0) */
	viss_u32 entries[VPAC_LSC_MAX_ENTRIES]; /* packed [c3<<24|c2<<16|c1<<8|c0] Q8+1 */
};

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
	viss_u32 lsc_custom_gen; /* 0 = parametric radial, >0 = custom flat-field LSC gen */
};

/* Cached hardware state so per-frame updates & dual-camera switches only touch changed blocks */
struct vpac_viss_hw_cache {
	viss_u8  valid;
	viss_u8  in_bayer;
	viss_u8  in_bits;
	viss_u8  out_fmt;
	viss_u16 width;
	viss_u16 height;
	viss_u8  dpc_strength;
	viss_u8  dpc_bits;
	viss_u8  lsc_strength;
	viss_u8  lsc_bayer;
	viss_u16 lsc_width;
	viss_u16 lsc_height;
	viss_u8  nsf4_strength;
	viss_u8  glbce_strength;
	viss_u16 glbce_width;
	viss_u16 glbce_height;
	viss_u8  ee_strength;
	viss_u8  gamma_enable;
	viss_u16 gamma_centi;
	viss_u16 contrast_pct;
	viss_u8  glbce_inited;
	viss_u8  ee_lut_zeroed;
	viss_u32 lsc_custom_gen;
};

void vpac_viss_params_default_imx219(struct vpac_viss_params *p,
				     viss_u16 width, viss_u16 height);

void vpac_viss_params_default_vd66gy(struct vpac_viss_params *p,
				     viss_u16 width, viss_u16 height);

void vpac_viss_hw_configure(viss_iomem_t viss, viss_iomem_t hts,
			    struct vpac_viss_hw_cache *cache,
			    const struct vpac_viss_params *p,
			    const struct vpac_lsc_table *lsc_tbl,
			    viss_u16 utc_in_ch, viss_u16 utc_out0_ch,
			    viss_u16 utc_out1_ch);

void vpac_viss_hw_apply_frame(viss_iomem_t viss, viss_iomem_t hts,
			      struct vpac_viss_hw_cache *cache,
			      const struct vpac_viss_params *p,
			      const struct vpac_lsc_table *lsc_tbl,
			      viss_u16 utc_in_ch, viss_u16 utc_out0_ch,
			      viss_u16 utc_out1_ch);

void vpac_viss_hw_update_wb_ccm(viss_iomem_t viss,
				const struct vpac_viss_params *p);

void vpac_viss_hw_parse_h3a(const void *sl2_h3a_raw,
			    const struct vpac_viss_params *p,
			    viss_u32 frame_seq,
			    struct vpac_h3a_stats *out);

void vpac_viss_hw_build_trpds(struct vpac_trpd *in_desc,
			      struct vpac_trpd *out0_desc,
			      struct vpac_trpd *out1_desc,
			      viss_u64 src_pa, viss_u64 dst_pa,
			      viss_u16 cq_in, viss_u16 cq_out0,
			      viss_u16 cq_out1,
			      const struct vpac_viss_params *p);

/* VPAC0 MSC0 (5-tap 32-phase polyphase hardware multi-scaler) */
struct vpac_msc_params {
	viss_u16 in_width;
	viss_u16 in_height;
	viss_u16 in_stride;
	viss_u16 out_width;
	viss_u16 out_height;
	viss_u16 out_stride;
	viss_u8  fmt;      /* VPAC_MSC_FMT_GREY or VPAC_MSC_FMT_NV12 */
	viss_u8  uv_pass;  /* internal: 0=luma/grey, 1=interleaved UV */
	viss_u16 rsv;
};

void vpac_msc_hw_init_coefs(viss_iomem_t msc);

void vpac_msc_hw_configure(viss_iomem_t msc, viss_iomem_t hts,
			   viss_u16 in_w, viss_u16 in_h,
			   viss_u16 out_w, viss_u16 out_h,
			   viss_u8 uv_mode,
			   viss_u16 utc_in_ch, viss_u16 utc_out_ch);

void vpac_msc_hw_build_trpds(struct vpac_trpd *in_desc,
			     struct vpac_trpd *out_desc,
			     viss_u64 src_pa, viss_u64 dst_pa,
			     viss_u16 in_w, viss_u16 in_h, viss_u16 in_stride,
			     viss_u16 out_w, viss_u16 out_h, viss_u16 out_stride,
			     viss_u16 cq_in, viss_u16 cq_out);

static inline void vpac_msc_hw_trigger(viss_iomem_t hts)
{
	viss_wr32(hts, HTS_PIPE1_CTL, 1U);
}

static inline int vpac_msc_hw_is_idle(viss_iomem_t hts)
{
	return (viss_rd32(hts, HTS_PIPE1_CTL) == 0U);
}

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

#define VPAC_ENGINE_VISS 0U
#define VPAC_ENGINE_MSC  1U

/*
 * Recover one engine after a frame timed out. Returns 0 when it is ready for
 * the next frame, or -1 when it is stuck and must not be started again.
 * desc[i] and utc_ch[i] describe the num_ch channels the frame used.
 */
int vpac_hw_recover(viss_u32 engine, viss_iomem_t core, viss_iomem_t hts,
		    viss_iomem_t dru, const struct vpac_trpd *desc,
		    const viss_u16 *utc_ch, viss_u32 num_ch);

#endif /* VPAC_VISS_HW_H */
