// SPDX-License-Identifier: GPL-2.0 OR MIT
/*
 * OS-independent TI J721E (TDA4VM) VPAC0/VISS0 + HTS + DRU1 Type-9 TR
 * hardware programming engine.
 *
 * Full VISS0 pipeline blocks implemented:
 *   - RAWFE: Black level, WB2 gains, OTF DPC, 2D 64x64 Lens Shading (LSC)
 *   - NSF4V: 3-level multi-band hardware spatial noise filter (0x0F0C0000)
 *   - GLBCE: Hardware Iridix global/local WDR tone mapping (0x0F083800)
 *   - FCP_CFA: 6x6 Bayer demosaic (RGGB/GRBG/GBRG/BGGR)
 *   - FCP_FCC: 3x3 CCM, dynamic 513-pt gamma+contrast LUT, saturation, RGB2YUV 4:2:2
 *   - FCP_EE:  5x5 hardware Edge Sharpener (YES) with halo reduction (0x0F0D0000)
 *   - LSE + HTS: Frame-mode circular SL2 streaming
 */
#include "vpac_viss_hw.h"

static inline viss_u32 align64(viss_u32 v)
{
	return (v + 63U) & ~63U;
}

/* 513-entry 12-bit sRGB transfer curve (IEC 61966-2-1, output 0..4095) */
static const viss_u16 vpac_srgb_lut[513] = {
	   0,  103,  203,  282,  347,  403,  452,  497,  538,  577,  613,  647,
	 679,  710,  739,  767,  794,  820,  845,  870,  894,  917,  939,  961,
	 982, 1003, 1023, 1043, 1062, 1081, 1099, 1118, 1136, 1153, 1170, 1187,
	1204, 1220, 1237, 1252, 1268, 1284, 1299, 1314, 1329, 1343, 1358, 1372,
	1386, 1400, 1414, 1427, 1441, 1454, 1467, 1480, 1493, 1506, 1518, 1531,
	1543, 1555, 1567, 1579, 1591, 1603, 1615, 1626, 1638, 1649, 1660, 1671,
	1683, 1694, 1704, 1715, 1726, 1737, 1747, 1758, 1768, 1779, 1789, 1799,
	1809, 1819, 1829, 1839, 1849, 1859, 1868, 1878, 1888, 1897, 1907, 1916,
	1926, 1935, 1944, 1953, 1962, 1972, 1981, 1990, 1998, 2007, 2016, 2025,
	2034, 2042, 2051, 2060, 2068, 2077, 2085, 2094, 2102, 2110, 2119, 2127,
	2135, 2143, 2151, 2159, 2168, 2176, 2184, 2192, 2199, 2207, 2215, 2223,
	2231, 2238, 2246, 2254, 2261, 2269, 2277, 2284, 2292, 2299, 2307, 2314,
	2321, 2329, 2336, 2343, 2351, 2358, 2365, 2372, 2379, 2387, 2394, 2401,
	2408, 2415, 2422, 2429, 2436, 2443, 2449, 2456, 2463, 2470, 2477, 2484,
	2490, 2497, 2504, 2510, 2517, 2524, 2530, 2537, 2543, 2550, 2557, 2563,
	2570, 2576, 2582, 2589, 2595, 2602, 2608, 2614, 2621, 2627, 2633, 2639,
	2646, 2652, 2658, 2664, 2670, 2677, 2683, 2689, 2695, 2701, 2707, 2713,
	2719, 2725, 2731, 2737, 2743, 2749, 2755, 2761, 2767, 2773, 2778, 2784,
	2790, 2796, 2802, 2807, 2813, 2819, 2825, 2830, 2836, 2842, 2847, 2853,
	2859, 2864, 2870, 2876, 2881, 2887, 2892, 2898, 2903, 2909, 2914, 2920,
	2925, 2931, 2936, 2942, 2947, 2953, 2958, 2963, 2969, 2974, 2979, 2985,
	2990, 2995, 3001, 3006, 3011, 3017, 3022, 3027, 3032, 3037, 3043, 3048,
	3053, 3058, 3063, 3069, 3074, 3079, 3084, 3089, 3094, 3099, 3104, 3109,
	3114, 3119, 3124, 3129, 3134, 3139, 3144, 3149, 3154, 3159, 3164, 3169,
	3174, 3179, 3184, 3189, 3194, 3199, 3203, 3208, 3213, 3218, 3223, 3228,
	3232, 3237, 3242, 3247, 3252, 3256, 3261, 3266, 3271, 3275, 3280, 3285,
	3289, 3294, 3299, 3303, 3308, 3313, 3317, 3322, 3327, 3331, 3336, 3340,
	3345, 3350, 3354, 3359, 3363, 3368, 3372, 3377, 3382, 3386, 3391, 3395,
	3400, 3404, 3409, 3413, 3418, 3422, 3426, 3431, 3435, 3440, 3444, 3449,
	3453, 3457, 3462, 3466, 3471, 3475, 3479, 3484, 3488, 3492, 3497, 3501,
	3505, 3510, 3514, 3518, 3523, 3527, 3531, 3535, 3540, 3544, 3548, 3552,
	3557, 3561, 3565, 3569, 3574, 3578, 3582, 3586, 3590, 3594, 3599, 3603,
	3607, 3611, 3615, 3619, 3624, 3628, 3632, 3636, 3640, 3644, 3648, 3652,
	3656, 3661, 3665, 3669, 3673, 3677, 3681, 3685, 3689, 3693, 3697, 3701,
	3705, 3709, 3713, 3717, 3721, 3725, 3729, 3733, 3737, 3741, 3745, 3749,
	3753, 3757, 3761, 3765, 3769, 3772, 3776, 3780, 3784, 3788, 3792, 3796,
	3800, 3804, 3807, 3811, 3815, 3819, 3823, 3827, 3831, 3834, 3838, 3842,
	3846, 3850, 3854, 3857, 3861, 3865, 3869, 3873, 3876, 3880, 3884, 3888,
	3891, 3895, 3899, 3903, 3906, 3910, 3914, 3918, 3921, 3925, 3929, 3933,
	3936, 3940, 3944, 3947, 3951, 3955, 3958, 3962, 3966, 3969, 3973, 3977,
	3980, 3984, 3988, 3991, 3995, 3999, 4002, 4006, 4009, 4013, 4017, 4020,
	4024, 4027, 4031, 4035, 4038, 4042, 4045, 4049, 4053, 4056, 4060, 4063,
	4067, 4070, 4074, 4077, 4081, 4084, 4088, 4091, 4095,
};

void vpac_viss_params_default_imx219(struct vpac_viss_params *p,
				     viss_u16 width, viss_u16 height)
{
	memset(p, 0, sizeof(*p));
	p->width = width;
	p->height = height;
	p->in_stride = width * 2U;
	p->out_stride = width * 2U;
	p->in_bayer = VPAC_BAYER_RGGB;
	p->in_bits = 10U;
	p->out_fmt = VPAC_OUT_FMT_YUYV;
	p->gamma_enable = 1U;
	p->black_level = 64U;
	p->r_gain_milli = 1000U;
	p->g_gain_milli = 1000U;
	p->b_gain_milli = 1000U;
	p->global_gain_milli = 1000U;
	/* Calibrated IMX219 D65 CCM (S12Q8, row sums = 256) */
	p->use_ccm = 1U;
	p->ccm[0][0] =  461; p->ccm[0][1] = -154; p->ccm[0][2] =  -51;
	p->ccm[1][0] =  -64; p->ccm[1][1] =  384; p->ccm[1][2] =  -64;
	p->ccm[2][0] =  -20; p->ccm[2][1] = -133; p->ccm[2][2] =  409;
	/* Full hardware ISP tuning defaults */
	p->dpc_strength   = 50U;
	p->lsc_strength   = 45U;
	p->nsf4_strength  = 30U;
	p->glbce_strength = 0U;
	p->ee_strength    = 25U;
	p->gamma_centi    = 220U;
	p->contrast_pct   = 100U;
	p->saturation_pct = 100U;
}

/* ---------------- Pure-integer fixed-point Gamma + Contrast LUT ---------------- */

static viss_s32 log2_q16(viss_u32 x_q16)
{
	viss_s32 k = 0;
	viss_u32 tmp = x_q16;
	viss_u32 m, f;
	viss_s32 t, frac;

	while (tmp > 1U) {
		tmp >>= 1;
		k++;
	}
	m = (k <= 16) ? (x_q16 << (16 - k)) : (x_q16 >> (k - 16));
	f = m - 65536U;
	/* Minimax quartic for log2(1 + u) on [0, 1] in Q16 */
	t = -9642;
	t = (viss_s32)(((long long)t * (long long)f) >> 16) + 25736;
	t = (viss_s32)(((long long)t * (long long)f) >> 16) - 44821;
	t = (viss_s32)(((long long)t * (long long)f) >> 16) + 94263;
	frac = (viss_s32)(((long long)t * (long long)f) >> 16);
	return ((k - 16) << 16) + frac;
}

static viss_u32 exp2_q16(viss_s32 y_q16)
{
	viss_s32 n, t;
	viss_u32 f, val;

	if (y_q16 >= 0)
		return 65536U;
	if (y_q16 <= -(16 << 16))
		return 0U;
	n = y_q16 >> 16; /* arithmetic shift: floor */
	f = (viss_u32)(y_q16 - (n << 16));
	t = 729;
	t = (viss_s32)(((long long)t * (long long)f) >> 16) + 3638;
	t = (viss_s32)(((long long)t * (long long)f) >> 16) + 15743;
	t = (viss_s32)(((long long)t * (long long)f) >> 16) + 45426;
	val = 65536U + (viss_u32)(((long long)t * (long long)f) >> 16);
	return val >> (viss_u32)(-n);
}

static viss_u16 eval_gamma_contrast_u12(viss_u32 idx, viss_u16 gamma_centi,
					viss_u16 contrast_pct)
{
	viss_s32 v;

	if (idx == 0U) {
		v = 0;
	} else if (idx >= 512U) {
		v = 4095;
	} else if (gamma_centi == 220U && contrast_pct == 100U) {
		return vpac_srgb_lut[idx];
	} else if (gamma_centi == 220U) {
		v = (viss_s32)vpac_srgb_lut[idx];
	} else {
		viss_u32 g = (gamma_centi < 100U) ? 100U :
			     (gamma_centi > 300U ? 300U : gamma_centi);
		viss_u32 inv_g_q16 = (100U * 65536U + g / 2U) / g;
		viss_s32 l = log2_q16(idx << 7); /* idx / 512 in Q16 */
		viss_s32 y = (viss_s32)(((long long)l * (long long)inv_g_q16) >> 16);
		viss_u32 out_q16 = exp2_q16(y);
		v = (viss_s32)((out_q16 * 4095U + 32768U) >> 16);
	}

	if (contrast_pct != 100U) {
		viss_s32 c = (viss_s32)contrast_pct;
		if (c < 50) c = 50;
		if (c > 150) c = 150;
		v = 2048 + ((v - 2048) * c) / 100;
	}
	if (v < 0) v = 0;
	if (v > 4095) v = 4095;
	return (viss_u16)v;
}

static void program_fcc_gamma_luts(viss_iomem_t fcc, viss_u16 gamma_centi,
				   viss_u16 contrast_pct)
{
	viss_u32 y;

	for (y = 0U; y <= 256U; y++) {
		viss_u32 l0 = eval_gamma_contrast_u12(y * 2U, gamma_centi, contrast_pct);
		viss_u32 l1 = (y < 256U) ?
			      eval_gamma_contrast_u12(y * 2U + 1U, gamma_centi, contrast_pct) : 0U;
		viss_u32 word = (l1 << 16) | l0;

		viss_wr32(fcc, 0x0800U + y * 4U, word); /* CONTRASTC1 (R) */
		viss_wr32(fcc, 0x1000U + y * 4U, word); /* CONTRASTC2 (G) */
		viss_wr32(fcc, 0x1800U + y * 4U, word); /* CONTRASTC3 (B) */
	}
}

/* ---------------- RAWFE OTF DPC & 2D LSC ---------------- */

static void program_rawfe_dpc(viss_iomem_t rawfe, viss_u8 in_bits, viss_u8 strength)
{
	if (in_bits <= 8U || strength == 0U) {
		viss_wr32(rawfe, 0x158U, 0U);
		return;
	}
	/* Higher strength = lower threshold (more aggressive hot-pixel rejection) */
	if (strength > 100U)
		strength = 100U;
	{
		viss_u32 base = 72U - ((viss_u32)strength * 56U) / 100U; /* 71 -> 16 */
		viss_u32 slp  = 24U - ((viss_u32)strength * 8U) / 100U;  /* 24 -> 16 in S12Q8 */
		static const viss_u16 step_off[8] = { 0, 40, 80, 160, 320, 640, 1280, 2560 };
		viss_u32 k;

		for (k = 0U; k < 8U; k++) {
			viss_u32 thr = base + step_off[k];
			if (thr > 65535U) thr = 65535U;
			viss_wr32(rawfe, 0x15CU + k * 4U, (slp << 16) | thr);
		}
		viss_wr32(rawfe, 0x158U, 1U); /* OTFDPC_EN = 1 */
	}
}

static void program_rawfe_lsc(viss_iomem_t viss, const struct vpac_viss_params *p)
{
	viss_iomem_t rawfe = viss + VISS_RAWFE_OFF;
	viss_iomem_t lsc_ram = viss + VISS_RAWFE_LSC_OFF;
	viss_u32 w = p->width;
	viss_u32 h = p->height;
	viss_u32 strength = p->lsc_strength;
	viss_u32 gw, gh, gx, gy, idx = 0U;
	viss_s32 cx, cy, rx2, ry2;

	if (strength == 0U || w < 64U || h < 64U) {
		viss_wr32(rawfe, 0x17CU, 0U);
		return;
	}
	if (strength > 100U)
		strength = 100U;

	/* Disable LSC while updating LSC LUT RAM */
	viss_wr32(rawfe, 0x17CU, 0U);

	/* 64x64 downsampled gain grid (MODE_M=6, MODE_N=6, GAIN_FORMAT=1 => Q8+1: gain = 1 + v/256) */
	gw = ((w + 63U) / 64U) + 1U;
	gh = ((h + 63U) / 64U) + 1U;
	if (gw * gh > 4750U) {
		/* Fallback to 128x128 if frame > 4K */
		viss_wr32(rawfe, 0x17CU, 0U);
		return;
	}

	cx = (viss_s32)(w / 2U);
	cy = (viss_s32)(h / 2U);
	rx2 = cx * cx;
	ry2 = cy * cy;
	if (rx2 < 1) rx2 = 1;
	if (ry2 < 1) ry2 = 1;

	/*
	 * Radial luminance + IMX219 color-shading compensation:
	 * IMX219 lens exhibits slightly stronger R/B corner falloff than G
	 * (pink center / green edges). At strength=100: corner boost ~1.62x R, 1.42x G, 1.56x B.
	 */
	for (gy = 0U; gy < gh; gy++) {
		viss_s32 py = (viss_s32)(gy * 64U);
		viss_s32 dy = py - cy;
		viss_u32 ny2_q8 = (viss_u32)(((long long)dy * (long long)dy * 256LL) / (long long)ry2);

		for (gx = 0U; gx < gw; gx++) {
			viss_s32 px = (viss_s32)(gx * 64U);
			viss_s32 dx = px - cx;
			viss_u32 nx2_q8 = (viss_u32)(((long long)dx * (long long)dx * 256LL) / (long long)rx2);
			/* r2_q8 in [0 .. 512], average corners ~256..512 -> divide by 2 => [0..256] */
			viss_u32 r2_q8 = (nx2_q8 + ny2_q8) >> 1;
			viss_u32 vr, vg, vb, c0, c1, c2, c3;

			if (r2_q8 > 320U) r2_q8 = 320U;
			/* Q8+1 fractional offset (0..255 => 1.000x .. 1.996x) */
			vr = (r2_q8 * strength * 136U) / (256U * 100U);
			vg = (r2_q8 * strength * 108U) / (256U * 100U);
			vb = (r2_q8 * strength * 126U) / (256U * 100U);
			if (vr > 255U) vr = 255U;
			if (vg > 255U) vg = 255U;
			if (vb > 255U) vb = 255U;

			switch (p->in_bayer & 3U) {
			case VPAC_BAYER_GRBG: c0 = vg; c1 = vr; c2 = vb; c3 = vg; break;
			case VPAC_BAYER_GBRG: c0 = vg; c1 = vb; c2 = vr; c3 = vg; break;
			case VPAC_BAYER_BGGR: c0 = vb; c1 = vg; c2 = vg; c3 = vr; break;
			default:              c0 = vr; c1 = vg; c2 = vg; c3 = vb; break;
			}
			viss_wr32(lsc_ram, idx * 4U,
				  (c3 << 24) | (c2 << 16) | (c1 << 8) | c0);
			idx++;
		}
	}

	/* GAIN_FORMAT=1 (Q8+1), MODE_N=6 (64x), MODE_M=6 (64x), EN=1 */
	viss_wr32(rawfe, 0x17CU, (1U << 7) | (6U << 4) | (6U << 1) | 1U);
}

/* ---------------- VISS_NSF4V (Spatial Noise Filter v4) ---------------- */

static void program_nsf4v(viss_iomem_t viss, const struct vpac_viss_params *p)
{
	viss_iomem_t top   = viss + VISS_TOP_OFF;
	viss_iomem_t nsf4v = viss + VISS_NSF4V_OFF;
	viss_u32 cntl = viss_rd32(top, 0x10U);
	viss_u32 strength = p->nsf4_strength;
	viss_u32 j, k;

	if (strength == 0U) {
		viss_wr32(top, 0x10U, cntl & ~(1U << 1));
		(void)viss_rd32(top, 0x10U);
		return;
	}
	if (strength > 100U)
		strength = 100U;

	/* MUST enable NSF4V_EN in VISS_CNTL and read back before accessing NSF4V regs */
	viss_wr32(top, 0x10U, cntl | (1U << 1));
	(void)viss_rd32(top, 0x10U);

	/* Independent per-color TN & U_MODE, LSCC disabled (RAWFE LSC handles shading) */
	viss_wr32(nsf4v, 0x08U, 0x1FU);
	/* DIM: (height - 1) << 16 | (width - 1) */
	viss_wr32(nsf4v, 0x0CU,
		  (((viss_u32)p->height - 1U) << 16) | ((viss_u32)p->width - 1U));
	/* Unity white-balance inside NSF4V (U4.9: 512 = 1.0x; RAWFE WB2 already applied) */
	viss_wr32(nsf4v, 0x24U, (512U << 16) | 512U);
	viss_wr32(nsf4v, 0x28U, (512U << 16) | 512U);
	/* U suppression knee (U0.6: 16 = 0.25) */
	viss_wr32(nsf4v, 0x20U, 16U);
	/* Multi-band TN scaling (U3.5: 32=1.0x): clean fine grain (L1) strongly, preserve structure (L2/L3) */
	viss_wr32(nsf4v, 0x1CU, (12U << 16) | (24U << 8) | 40U);

	/*
	 * 12-segment piecewise-linear noise threshold curve T_n(LL2) per Bayer plane.
	 * Shot+read noise model over 12-bit [0..4095]:
	 *   strength=30 -> tn ~ 14..42 (clean mild denoise)
	 *   strength=100 -> tn ~ 50..150 (strong smooth denoise for high ISO)
	 */
	{
		static const viss_u16 x_pts[12] = {
			0, 64, 128, 256, 512, 768, 1024, 1536, 2048, 2560, 3072, 4095
		};
		static const viss_u16 y_rel[12] = {
			35, 42, 49, 58, 70, 78, 84, 91, 95, 98, 100, 100
		};
		viss_u32 y_pts[12];
		viss_u32 max_tn = (strength * 150U) / 100U;
		if (max_tn < 4U) max_tn = 4U;

		for (k = 0U; k < 12U; k++)
			y_pts[k] = (max_tn * y_rel[k]) / 100U;

		for (j = 0U; j < 4U; j++) {
			for (k = 0U; k < 12U; k++) {
				viss_u32 off0 = 0x60U + j * 0x60U + k * 8U;
				viss_s32 slope = 0;

				if (k < 11U) {
					viss_s32 dx = (viss_s32)x_pts[k + 1U] - (viss_s32)x_pts[k];
					viss_s32 dy = (viss_s32)y_pts[k + 1U] - (viss_s32)y_pts[k];
					if (dx > 0)
						slope = (dy * 2048) / dx; /* S5.11 */
				}
				viss_wr32(nsf4v, off0,
					  ((y_pts[k] & 0x7FFFU) << 16) | (viss_u32)x_pts[k]);
				viss_wr32(nsf4v, off0 + 4U, ((viss_u32)slope) & 0xFFFFU);
			}
		}
	}
}

/* ---------------- VISS_GLBCE (Global/Local WDR Tone Mapping) ---------------- */

static void glbce_wait_filt_done(viss_iomem_t top)
{
	viss_u32 i;

	viss_wr32(top, 0x100U, 1U); /* GLBCE_PCLKFREE = 1 */
	for (i = 0U; i < 100000U; i++) {
		if (viss_rd32(top, 0x108U) & (1U << 3))
			break;
	}
	viss_wr32(top, 0x100U, 0U); /* GLBCE_PCLKFREE = 0 */
	viss_wr32(top, 0x108U, 0x7FU); /* Clear GLBCE_INT_STAT (W1C) */
}

static void program_glbce(viss_iomem_t viss, struct vpac_viss_hw_cache *cache,
			  const struct vpac_viss_params *p)
{
	viss_iomem_t top   = viss + VISS_TOP_OFF;
	viss_iomem_t glbce = viss + VISS_GLBCE_OFF;
	viss_u32 cntl = viss_rd32(top, 0x10U);
	viss_u32 strength = p->glbce_strength;
	viss_u32 need_init = (!cache || !cache->glbce_inited);

	if (strength == 0U || p->width < 480U || p->height < 240U) {
		viss_wr32(top, 0x100U, 0U);
		viss_wr32(top, 0x10U, cntl & ~1U);
		(void)viss_rd32(top, 0x10U);
		if (cache)
			cache->glbce_inited = 0U;
		return;
	}
	if (strength > 100U)
		strength = 100U;

	/* Enable GLBCE_EN in VISS_CNTL and read back before accessing GLBCE regs */
	viss_wr32(top, 0x10U, cntl | 1U);
	(void)viss_rd32(top, 0x10U);

	/* Configure Iridix GLBCE core (keeps hardware default perceptual/asymmetry LUTs) */
	viss_wr32(glbce, 0x04U, 0U); /* MODE: continuous */
	viss_wr32(glbce, 0xB8U, p->width);  /* VISS_GLBCE_FRAME_WIDTH (required, AUTOSIZE=0) */
	viss_wr32(glbce, 0xBCU, p->height); /* VISS_GLBCE_FRAME_HEIGHT */
	viss_wr32(glbce, 0x10U, 0U); /* Black level = 0 (RAWFE WB2 already subtracted) */
	viss_wr32(glbce, 0x14U, 4095U); /* White level = 12-bit full scale */
	viss_wr32(glbce, 0x18U, 0x41U); /* Variance intensity=4, space=1 */
	viss_wr32(glbce, 0x1CU, 0x00U); /* Amplification limits (TRM recommended 0) */
	viss_wr32(glbce, 0x20U, 0U);    /* No dither */
	viss_wr32(glbce, 0x24U, 72U);   /* Slope max limit (TRM recommended 72) */
	viss_wr32(glbce, 0x28U, 64U);   /* Slope min limit (TRM recommended 64) */
	viss_wr32(glbce, 0x0CU, 6U);    /* CONTROL1 = default 6 */
	viss_wr32(glbce, 0xC0U, (strength * 240U) / 100U); /* STRENGTH_IR (0..255) */
	viss_wr32(glbce, 0xC4U, 3U);    /* PERCEPT_EN: Forward + Reverse perceptual LUTs */
	viss_wr32(glbce, 0x08U, (1U << 3) | 1U); /* CONTROL0: MB=1 | ONOFF=1 */

	/* Startup sequence (TRM 6.9.4.1.6.2.1): ~5400 free-running PCLKs until FILT_DONE */
	if (need_init) {
		viss_wr32(top, 0x108U, 0x7FU);
		glbce_wait_filt_done(top);
		if (cache)
			cache->glbce_inited = 1U;
	}
}

/* ---------------- VISS_FCP_EE (5x5 Hardware Edge Sharpener) ---------------- */

static void program_fcp_ee(viss_iomem_t viss, const struct vpac_viss_params *p)
{
	viss_iomem_t ee = viss + VISS_EE_OFF;
	viss_u32 strength = p->ee_strength;
	viss_u32 egain, ggain, i;

	viss_wr32(ee, 0x00U, ((viss_u32)p->height << 16) | p->width);
	if (strength == 0U) {
		viss_wr32(ee, 0x04U, 0U);
		viss_wr32(ee, 0x08U, 0U);
		return;
	}
	if (strength > 100U)
		strength = 100U;

	/*
	 * Route YUV8 through 12-bit Edge Sharpener (YES) with 4-bit shift up/down
	 * (TRM 6.9.4.7.1: EE operates on 12-bit MSB-aligned luma and clips to U12):
	 *   YUV8_CL_ALIGN (BIT24) | EE_FE_MUX_SEL=yuv8 (BIT22) |
	 *   SHIFTLEFT_NUM=2 (<<4, BITS 19:18) | SHIFTRIGHT_NUM=2 (>>4, BITS 17:16) |
	 *   LLSE8_MUX_SEL=EE (BIT4) | CLSE8_MUX_SEL=EE (BIT0)
	 */
	viss_wr32(ee, 0x04U,
		  (1U << 24) | (1U << 22) | (2U << 18) | (2U << 16) |
		  (1U << 4)  | (1U << 0));

	/* Zero HPF/LUT branch so halo-free YES Edge Sharpener drives enhancement */
	viss_wr32(ee, 0x0CU, 0U);
	viss_wr32(ee, 0x10U, 0U); viss_wr32(ee, 0x14U, 0U); viss_wr32(ee, 0x18U, 0U);
	viss_wr32(ee, 0x20U, 0U); viss_wr32(ee, 0x24U, 0U); viss_wr32(ee, 0x28U, 0U);
	viss_wr32(ee, 0x30U, 0U); viss_wr32(ee, 0x34U, 0U); viss_wr32(ee, 0x38U, 0U);
	viss_wr32(ee, 0x40U, 0U);
	for (i = 0U; i < 2048U; i++)
		viss_wr32(ee, 0x2000U + i * 4U, 0U);

	/* Enable YES Edge Sharpener with Halo Reduction (12-bit scaled per Table 6-133) */
	egain = (strength * 160U) / 100U; /* u12q6: 0..2.5x */
	ggain = (egain * 3U) / 2U;        /* TRM: usually 1.5x YES_E_GAIN (u8q6) */
	if (ggain > 255U)
		ggain = 255U;

	viss_wr32(ee, 0x44U, 1U);        /* YEE_MERGESEL = 1 (absmax with YES) */
	viss_wr32(ee, 0x48U, 1U);        /* YES_E_HAL = 1 (halo reduction ON) */
	viss_wr32(ee, 0x4CU, ggain);     /* YES_G_GAIN (u8q6) */
	viss_wr32(ee, 0x50U, egain);     /* YES_E_GAIN (u12q6) */
	viss_wr32(ee, 0x54U, 180U << 6); /* YES_E_THR1 (u16q6, 12-bit coring ~11 LSB in 8b) */
	viss_wr32(ee, 0x58U, 480U);      /* YES_E_THR2 (u10, 12-bit clip = +/-30 LSB in 8b) */
	viss_wr32(ee, 0x5CU, 160U);      /* YES_G_OFT  (u10, 12-bit base halo offset) */
	viss_wr32(ee, 0x08U, 1U);        /* YEE_ENABLE = 1 */
}

/* ---------------- VISS_FCP_CFA (6x6 Bayer Demosaic) ---------------- */

static void set_cfa_coef(viss_iomem_t cfa, int core, int dir, int phase,
			 const viss_s16 k6x6[6][6])
{
	int r, n;

	for (r = 0; r < 6; r++) {
		for (n = 0; n < 3; n++) {
			viss_u32 c0 = ((viss_u32)k6x6[r][n * 2 + 0]) & 0x1ffU;
			viss_u32 c1 = ((viss_u32)k6x6[r][n * 2 + 1]) & 0x1ffU;
			viss_u32 off = 0x100CU + (viss_u32)(core * 0x360) +
				       (viss_u32)(dir * 0x120) +
				       (viss_u32)(phase * 0x48) +
				       (viss_u32)(r * 0xC) +
				       (viss_u32)(n * 4);
			viss_wr32(cfa, off, (c1 << 16) | c0);
		}
	}
}

/*
 * Sliding per-pixel 6x6 window centered at (2,2), S9Q8 (unit=255, half=128, qtr=64).
 * Maps any 2x2 Bayer phase order (RGGB, GRBG, GBRG, BGGR) into:
 *   Core 0 = R, Core 1 = G, Core 2 = B.
 */
static void program_cfa_bayer(viss_iomem_t cfa, viss_u8 bayer)
{
	static const viss_u8 phase_map[4][4] = {
		/* RGGB: 0=R,  1=Gr, 2=Gb, 3=B  */ { 0, 1, 2, 3 },
		/* GRBG: 0=Gr, 1=R,  2=B,  3=Gb */ { 1, 0, 3, 2 },
		/* GBRG: 0=Gb, 1=B,  2=R,  3=Gr */ { 2, 3, 0, 1 },
		/* BGGR: 0=B,  1=Gb, 2=Gr, 3=R  */ { 3, 2, 1, 0 },
	};
	const viss_s16 U = 255, H = 128, Q = 64;
	const viss_u8 *pm = phase_map[bayer & 3U];
	viss_s16 k[6][6];
	int d;

	for (d = 0; d < 3; d++) {
		/* Core 0 = R */
		memset(k, 0, sizeof(k)); k[2][2] = U;
		set_cfa_coef(cfa, 0, d, pm[0], k);
		memset(k, 0, sizeof(k)); k[2][1] = H; k[2][3] = H;
		set_cfa_coef(cfa, 0, d, pm[1], k);
		memset(k, 0, sizeof(k)); k[1][2] = H; k[3][2] = H;
		set_cfa_coef(cfa, 0, d, pm[2], k);
		memset(k, 0, sizeof(k)); k[1][1] = Q; k[1][3] = Q; k[3][1] = Q; k[3][3] = Q;
		set_cfa_coef(cfa, 0, d, pm[3], k);

		/* Core 1 = G (directional: d=0 horizontal, d=1 vertical, d=2 omni) */
		memset(k, 0, sizeof(k));
		if (d == 0) { k[2][1] = H; k[2][3] = H; }
		else if (d == 1) { k[1][2] = H; k[3][2] = H; }
		else { k[1][2] = Q; k[3][2] = Q; k[2][1] = Q; k[2][3] = Q; }
		set_cfa_coef(cfa, 1, d, pm[0], k);
		memset(k, 0, sizeof(k)); k[2][2] = U;
		set_cfa_coef(cfa, 1, d, pm[1], k);
		memset(k, 0, sizeof(k)); k[2][2] = U;
		set_cfa_coef(cfa, 1, d, pm[2], k);
		memset(k, 0, sizeof(k));
		if (d == 0) { k[2][1] = H; k[2][3] = H; }
		else if (d == 1) { k[1][2] = H; k[3][2] = H; }
		else { k[1][2] = Q; k[3][2] = Q; k[2][1] = Q; k[2][3] = Q; }
		set_cfa_coef(cfa, 1, d, pm[3], k);

		/* Core 2 = B */
		memset(k, 0, sizeof(k)); k[1][1] = Q; k[1][3] = Q; k[3][1] = Q; k[3][3] = Q;
		set_cfa_coef(cfa, 2, d, pm[0], k);
		memset(k, 0, sizeof(k)); k[1][2] = H; k[3][2] = H;
		set_cfa_coef(cfa, 2, d, pm[1], k);
		memset(k, 0, sizeof(k)); k[2][1] = H; k[2][3] = H;
		set_cfa_coef(cfa, 2, d, pm[2], k);
		memset(k, 0, sizeof(k)); k[2][2] = U;
		set_cfa_coef(cfa, 2, d, pm[3], k);
	}
}

/* ---------------- RAWFE WB2 + FCP_FCC CCM + Saturation ---------------- */

static viss_u32 calc_wb2_gain(viss_u32 ch_milli, viss_u32 global_milli,
			      viss_u8 in_bits, viss_u16 black_level)
{
	viss_u32 max_in = (1U << in_bits) - 1U;
	viss_u32 denom = (max_in > black_level) ? (max_in - black_level) : max_in;
	viss_u64 g = (viss_u64)512U * 4095U;

	g = (g * ch_milli) / 1000U;
	g = (g * global_milli) / 1000U;
	g = (g + denom / 2U) / denom;
	if (g > 8191U)
		g = 8191U;
	return (viss_u32)g;
}

static inline viss_s32 scale_sat(viss_s32 coef, viss_u32 sat_pct)
{
	viss_s32 v = (coef * (viss_s32)sat_pct) / 100;
	if (v > 2047) v = 2047;
	if (v < -2048) v = -2048;
	return v;
}

void vpac_viss_hw_update_wb_ccm(viss_iomem_t viss,
				const struct vpac_viss_params *p)
{
	viss_iomem_t rawfe = viss + VISS_RAWFE_OFF;
	viss_iomem_t fcc = viss + VISS_FCC_OFF;
	viss_u32 neg_bl = (viss_u32)((viss_u16)(-(viss_s16)p->black_level));
	viss_u32 gr, gg, gb, gph[4];
	viss_u32 sat = p->saturation_pct;
	viss_s16 ccm[3][3];
	viss_s32 cb_r, cb_g, cb_b, cr_r, cr_g, cr_b;
	int r, c;

	if (sat > 200U)
		sat = 200U;

	gr = calc_wb2_gain(p->r_gain_milli ? p->r_gain_milli : 1000U,
			   p->global_gain_milli ? p->global_gain_milli : 1000U,
			   p->in_bits, p->black_level);
	gg = calc_wb2_gain(p->g_gain_milli ? p->g_gain_milli : 1000U,
			   p->global_gain_milli ? p->global_gain_milli : 1000U,
			   p->in_bits, p->black_level);
	gb = calc_wb2_gain(p->b_gain_milli ? p->b_gain_milli : 1000U,
			   p->global_gain_milli ? p->global_gain_milli : 1000U,
			   p->in_bits, p->black_level);

	switch (p->in_bayer & 3U) {
	case VPAC_BAYER_GRBG: gph[0] = gg; gph[1] = gr; gph[2] = gb; gph[3] = gg; break;
	case VPAC_BAYER_GBRG: gph[0] = gg; gph[1] = gb; gph[2] = gr; gph[3] = gg; break;
	case VPAC_BAYER_BGGR: gph[0] = gb; gph[1] = gg; gph[2] = gg; gph[3] = gr; break;
	default:              gph[0] = gr; gph[1] = gg; gph[2] = gg; gph[3] = gb; break;
	}

	viss_wr32(rawfe, 0x180U, (neg_bl << 16) | neg_bl);
	viss_wr32(rawfe, 0x184U, (neg_bl << 16) | neg_bl);
	viss_wr32(rawfe, 0x188U, (gph[1] << 16) | gph[0]);
	viss_wr32(rawfe, 0x18CU, (gph[3] << 16) | gph[2]);

	if (p->use_ccm) {
		for (r = 0; r < 3; r++)
			for (c = 0; c < 3; c++)
				ccm[r][c] = p->ccm[r][c];
	} else {
		memset(ccm, 0, sizeof(ccm));
		ccm[0][0] = 256; ccm[1][1] = 256; ccm[2][2] = 256;
	}

	/* FCP_FCC 3x3 CCM (S12Q8, 12-bit two's complement per weight) */
	viss_wr32(fcc, 0x14U, ((((viss_u32)ccm[0][1]) & 0xfffU) << 16) |
			      (((viss_u32)ccm[0][0]) & 0xfffU));
	viss_wr32(fcc, 0x18U, ((viss_u32)ccm[0][2]) & 0xfffU);
	viss_wr32(fcc, 0x1CU, 0U);

	viss_wr32(fcc, 0x20U, ((((viss_u32)ccm[1][1]) & 0xfffU) << 16) |
			      (((viss_u32)ccm[1][0]) & 0xfffU));
	viss_wr32(fcc, 0x24U, ((viss_u32)ccm[1][2]) & 0xfffU);
	viss_wr32(fcc, 0x28U, 0U);

	viss_wr32(fcc, 0x2CU, ((((viss_u32)ccm[2][1]) & 0xfffU) << 16) |
			      (((viss_u32)ccm[2][0]) & 0xfffU));
	viss_wr32(fcc, 0x30U, ((viss_u32)ccm[2][2]) & 0xfffU);
	viss_wr32(fcc, 0x34U, 0U);

	/* BT.601 full-range RGB -> YCbCr with live chroma saturation scaling */
	cb_r = scale_sat(-43, sat);  cb_g = scale_sat(-85, sat);  cb_b = scale_sat(128, sat);
	cr_r = scale_sat(128, sat);  cr_g = scale_sat(-107, sat); cr_b = scale_sat(-21, sat);

	viss_wr32(fcc, 0x38U, (150U << 16) | 77U);
	viss_wr32(fcc, 0x3CU, 29U);
	viss_wr32(fcc, 0x40U, ((((viss_u32)cb_g) & 0xfffU) << 16) | (((viss_u32)cb_r) & 0xfffU));
	viss_wr32(fcc, 0x44U, (512U << 16) | (((viss_u32)cb_b) & 0xfffU));
	viss_wr32(fcc, 0x48U, ((((viss_u32)cr_g) & 0xfffU) << 16) | (((viss_u32)cr_r) & 0xfffU));
	viss_wr32(fcc, 0x4CU, (512U << 16) | (((viss_u32)cr_b) & 0xfffU));

	/* Contrast / Gamma LUT enable */
	viss_wr32(fcc, 0x08U,
		  (12U << 13) | (12U << 9) | (p->gamma_enable ? (1U << 8) : 0U));
}

/* ---------------- Full Configure & Smart Cached Per-Frame Apply ---------------- */

void vpac_viss_hw_configure(viss_iomem_t viss, viss_iomem_t hts,
			    const struct vpac_viss_params *p,
			    viss_u16 utc_in_ch, viss_u16 utc_out_ch)
{
	viss_iomem_t top   = viss + VISS_TOP_OFF;
	viss_iomem_t lse   = viss + VISS_LSE_OFF;
	viss_iomem_t cfa   = viss + VISS_CFA_OFF;
	viss_iomem_t fcc   = viss + VISS_FCC_OFF;
	viss_iomem_t rawfe = viss + VISS_RAWFE_OFF;
	viss_u32 w = p->width;
	viss_u32 h = p->height;
	viss_u32 in_bpp = (p->in_bits > 8U) ? 2U : 1U;
	viss_u32 sl2_in_stride = align64(w * in_bpp);
	viss_u32 sl2_out_stride = align64(w * 2U);
	viss_u32 lse_in_pw = (p->in_bits > 8U) ? 2U : 0U;
	viss_u32 lse_dst2_cfg;
	viss_u16 gc = p->gamma_centi ? p->gamma_centi : 220U;
	viss_u16 cp = p->contrast_pct ? p->contrast_pct : 100U;

	/* VISS_TOP: start with NSF4V & GLBCE disabled before programming them */
	viss_wr32(top, 0x10U, 0U);
	(void)viss_rd32(top, 0x10U);

	/* VISS_RAWFE: single exposure on IN_CH0 -> PWL3 (Very Short) -> OTFDPC -> LSC -> WB2 */
	viss_wr32(rawfe, 0x00U, (h << 16) | w);
	viss_wr32(rawfe, 0x04U, 0U);
	viss_wr32(rawfe, 0x08U, 0x0000FFFFU);
	viss_wr32(rawfe, 0x2CU, 0xFFFFFF00U);
	viss_wr32(rawfe, 0x4CU, 0x0000FFFFU);
	viss_wr32(rawfe, 0x40U, (512U << 16) | 512U);
	viss_wr32(rawfe, 0x44U, (512U << 16) | 512U);
	viss_wr32(rawfe, 0x50U, 0x0000FFFFU);
	viss_wr32(rawfe, 0x74U, 0xFFFFFF00U);
	viss_wr32(rawfe, 0x7CU, 0x0000FFFFU);
	viss_wr32(rawfe, 0x90U, (512U << 16) | 512U);
	viss_wr32(rawfe, 0x94U, (512U << 16) | 512U);
	/* PWL3 (active single-exposure input path) */
	viss_wr32(rawfe, 0x98U, 0x0000FFFFU);
	viss_wr32(rawfe, 0x9CU, 0U);
	viss_wr32(rawfe, 0xBCU, 0xFFFFFF00U);
	viss_wr32(rawfe, 0xC0U, 0U);
	viss_wr32(rawfe, 0xC4U, 0x0000FFFFU);
	viss_wr32(rawfe, 0xC8U, 0U);
	viss_wr32(rawfe, 0xCCU, 0U);
	viss_wr32(rawfe, 0xD0U, 0U);
	viss_wr32(rawfe, 0xD4U, 0U);
	viss_wr32(rawfe, 0xD8U, (512U << 16) | 512U);
	viss_wr32(rawfe, 0xDCU, (512U << 16) | 512U);
	/* WDRMRG1/2 bypass, LUTDPC bypass */
	viss_wr32(rawfe, 0xE0U, 0U);
	viss_wr32(rawfe, 0x114U, 0x000FFFFFU);
	viss_wr32(rawfe, 0x118U, 0U);
	viss_wr32(rawfe, 0x14CU, 0x000FFFFFU);
	viss_wr32(rawfe, 0x150U, 0xFFFF0000U);
	viss_wr32(rawfe, 0x154U, 0U);

	program_rawfe_dpc(rawfe, p->in_bits, p->dpc_strength);
	program_rawfe_lsc(viss, p);

	/* VISS_NSF4V & VISS_GLBCE */
	program_nsf4v(viss, p);
	program_glbce(viss, NULL, p);

	/* VISS_FCP_CFA: 6x6 Bayer demosaic -> 12-bit RGB */
	viss_wr32(cfa, 0x1004U, (h << 16) | w);
	viss_wr32(cfa, 0x1008U, (1U << 11) | 12U);
	viss_wr32(cfa, 0x1D8CU, 0U);
	program_cfa_bayer(cfa, p->in_bayer);

	/* VISS_FCP_FCC: CCM -> Gamma/Contrast LUT -> BT.601 RGB2YUV 4:2:2 */
	viss_wr32(fcc, 0x00U, (h << 16) | w);
	viss_wr32(fcc, 0x04U, (1U << 27) | (1U << 16) | (1U << 14) | (1U << 4));
	program_fcc_gamma_luts(fcc, gc, cp);
	vpac_viss_hw_update_wb_ccm(viss, p);

	/* VISS_FCP_EE: 5x5 hardware Edge Sharpener */
	program_fcp_ee(viss, p);

	/* VISS_LSE: Frame Mode (IN_CH_SYNC_MODE=1), IN_CH0 -> OUT_CH2 YUYV422 */
	viss_wr32(lse, 0x0CU, (1U << 5));
	viss_wr32(lse, 0x10U, (32U << 22) | (0U << 4) | (lse_in_pw << 2) | 3U);
	viss_wr32(lse, 0x14U, 0U);
	viss_wr32(lse, 0x18U, (h << 16) | w);
	viss_wr32(lse, 0x1CU, (VPAC_CBUF_IN_LINES << 16) | sl2_in_stride);
	viss_wr32(lse, 0x20U, (1U << 31) | VPAC_SL2_IN_OFF);
	viss_wr32(lse, 0x24U, 0U);
	viss_wr32(lse, 0x28U, 0U);
	viss_wr32(lse, 0x5CU, 0U);
	viss_wr32(lse, 0x6CU, 0U);
	viss_wr32(lse, 0x7CU, 0U);
	viss_wr32(lse, 0x8CU, 0U);
	viss_wr32(lse, 0x9CU, 0U);
	viss_wr32(lse, 0xF8U, 0U);

	lse_dst2_cfg = (1U << 28) | (1U << 4);
	if (p->out_fmt == VPAC_OUT_FMT_YUYV)
		lse_dst2_cfg |= (1U << 29);
	viss_wr32(lse, 0x70U, lse_dst2_cfg);
	viss_wr32(lse, 0x74U, (VPAC_CBUF_OUT_LINES << 16) | sl2_out_stride);
	viss_wr32(lse, 0x7CU, (1U << 31) | VPAC_SL2_OUT0_OFF);

	/* VPAC_HTS: DMA0 -> HWA0 -> DMA242 */
	viss_wr32(hts, HTS_HWA0_SCH, 0U);
	viss_wr32(hts, HTS_DMA0_SCH, 0U);
	viss_wr32(hts, HTS_DMA242_SCH, 0U);
	viss_wr32(hts, HTS_DMA243_SCH, 0U);
	viss_wr32(hts, HTS_HWA0_PROD2, 0U);
	viss_wr32(hts, HTS_HWA0_PROD3, 0U);

	viss_wr32(hts, HTS_DMA0_HOP, (h << 1) | 1U);
	viss_wr32(hts, HTS_DMA0_PROD0, 1U);
	viss_wr32(hts, HTS_DMA0_PROD0B, (1U << 21) | (20U << 13) | VPAC_CBUF_IN_LINES);
	viss_wr32(hts, HTS_DMA0_PROD0C, (19U << 8));
	viss_wr32(hts, HTS_DMA0_SCH, ((viss_u32)utc_in_ch << 13) | 1U);

	viss_wr32(hts, HTS_HWA0_HOP, 0U);
	viss_wr32(hts, HTS_HWA0_WD, 0U);
	viss_wr32(hts, HTS_HWA0_BW, 0U);
	viss_wr32(hts, HTS_HWA0_CONS0, 1U);
	viss_wr32(hts, HTS_HWA0_PROD2, 1U);
	viss_wr32(hts, HTS_HWA0_PROD2B, (1U << 21) | (1U << 13) | VPAC_CBUF_OUT_LINES);
	viss_wr32(hts, HTS_HWA0_PROD2C, 0U);
	viss_wr32(hts, HTS_DMA242_C0, 1U);
	viss_wr32(hts, HTS_DMA242_SCH, ((viss_u32)utc_out_ch << 13) | 1U);
	viss_wr32(hts, HTS_HWA0_SCH, 1U);
}

void vpac_viss_hw_apply_frame(viss_iomem_t viss, viss_iomem_t hts,
			      struct vpac_viss_hw_cache *cache,
			      const struct vpac_viss_params *p,
			      viss_u16 utc_in_ch, viss_u16 utc_out_ch)
{
	viss_u16 gc = p->gamma_centi ? p->gamma_centi : 220U;
	viss_u16 cp = p->contrast_pct ? p->contrast_pct : 100U;

	if (!cache->valid ||
	    cache->width != p->width || cache->height != p->height ||
	    cache->in_bayer != p->in_bayer || cache->in_bits != p->in_bits ||
	    cache->out_fmt != p->out_fmt) {
		memset(cache, 0, sizeof(*cache));
		vpac_viss_hw_configure(viss, hts, p, utc_in_ch, utc_out_ch);
		cache->valid          = 1U;
		cache->width          = p->width;
		cache->height         = p->height;
		cache->in_bayer       = p->in_bayer;
		cache->in_bits        = p->in_bits;
		cache->out_fmt        = p->out_fmt;
		cache->dpc_strength   = p->dpc_strength;
		cache->lsc_strength   = p->lsc_strength;
		cache->nsf4_strength  = p->nsf4_strength;
		cache->glbce_strength = p->glbce_strength;
		cache->ee_strength    = p->ee_strength;
		cache->gamma_enable   = p->gamma_enable;
		cache->gamma_centi    = gc;
		cache->contrast_pct   = cp;
		cache->glbce_inited   = (p->glbce_strength > 0U) ? 1U : 0U;
		return;
	}

	/* Always apply fast WB2 + CCM + Saturation (~1 us) */
	vpac_viss_hw_update_wb_ccm(viss, p);

	/* Differentially update heavier LUT/filter blocks only when sliders move */
	if (cache->dpc_strength != p->dpc_strength) {
		program_rawfe_dpc(viss + VISS_RAWFE_OFF, p->in_bits, p->dpc_strength);
		cache->dpc_strength = p->dpc_strength;
	}
	if (cache->lsc_strength != p->lsc_strength) {
		program_rawfe_lsc(viss, p);
		cache->lsc_strength = p->lsc_strength;
	}
	if (cache->nsf4_strength != p->nsf4_strength) {
		program_nsf4v(viss, p);
		cache->nsf4_strength = p->nsf4_strength;
	}
	if (cache->glbce_strength != p->glbce_strength) {
		program_glbce(viss, cache, p);
		cache->glbce_strength = p->glbce_strength;
	} else if (p->glbce_strength > 0U && cache->glbce_inited) {
		viss_u32 gst = viss_rd32(viss + VISS_TOP_OFF, 0x108U);
		if ((gst & (1U << 2)) && !(gst & (1U << 3)))
			glbce_wait_filt_done(viss + VISS_TOP_OFF);
		else if (gst & 0x7FU)
			viss_wr32(viss + VISS_TOP_OFF, 0x108U, 0x7FU);
	}
	if (cache->ee_strength != p->ee_strength) {
		program_fcp_ee(viss, p);
		cache->ee_strength = p->ee_strength;
	}
	if (cache->gamma_centi != gc || cache->contrast_pct != cp) {
		program_fcc_gamma_luts(viss + VISS_FCC_OFF, gc, cp);
		cache->gamma_centi = gc;
		cache->contrast_pct = cp;
	}
	cache->gamma_enable = p->gamma_enable;
}

/* ---------------- DRU1 Type-9 TR Packet Descriptor Builder ---------------- */

static void fill_trpd_cbuf(struct vpac_trpd *d, viss_u16 cq_ring,
			   viss_u64 src_pa, viss_u64 dst_pa,
			   viss_u16 line_bytes, viss_u16 cbuf_lines,
			   viss_u16 total_lines,
			   viss_s32 ddr_stride, viss_s32 sl2_stride,
			   int is_ddr_to_sl2)
{
	viss_u16 full_wraps = total_lines / cbuf_lines;
	viss_u16 rem_lines  = total_lines % cbuf_lines;
	viss_u32 ntr = (rem_lines > 0U && full_wraps > 0U) ? 2U : 1U;
	viss_u32 *resp;

	memset(d, 0, sizeof(*d));
	d->info0 = (3U << 30) | (ntr - 1U);
	d->info1 = (2U << 24) | 0x3fffU;
	d->info2 = cq_ring;

	if (full_wraps > 0U) {
		struct vpac_tr9 *t = &d->tr[0];
		t->flags = 9U | (1U << 6) | (3U << 8) | (0U << 10);
		t->addr = src_pa;
		t->daddr = dst_pa;
		t->icnt0 = line_bytes; t->icnt1 = cbuf_lines; t->icnt2 = full_wraps; t->icnt3 = 1U;
		t->dicnt0 = line_bytes; t->dicnt1 = cbuf_lines; t->dicnt2 = full_wraps; t->dicnt3 = 1U;
		if (is_ddr_to_sl2) {
			t->dim1 = ddr_stride;  t->dim2 = (viss_s32)cbuf_lines * ddr_stride;
			t->ddim1 = sl2_stride; t->ddim2 = 0;
		} else {
			t->dim1 = sl2_stride;  t->dim2 = 0;
			t->ddim1 = ddr_stride; t->ddim2 = (viss_s32)cbuf_lines * ddr_stride;
		}
	}

	if (rem_lines > 0U) {
		viss_u32 idx = (full_wraps > 0U) ? 1U : 0U;
		viss_u64 ddr_off = (viss_u64)full_wraps * (viss_u64)cbuf_lines * (viss_u64)ddr_stride;
		struct vpac_tr9 *t = &d->tr[idx];
		t->flags = 9U | (1U << 6) | (3U << 8) | (0U << 10);
		t->addr  = is_ddr_to_sl2 ? (src_pa + ddr_off) : src_pa;
		t->daddr = is_ddr_to_sl2 ? dst_pa : (dst_pa + ddr_off);
		t->icnt0 = line_bytes; t->icnt1 = rem_lines; t->icnt2 = 1U; t->icnt3 = 1U;
		t->dicnt0 = line_bytes; t->dicnt1 = rem_lines; t->dicnt2 = 1U; t->dicnt3 = 1U;
		t->dim1 = is_ddr_to_sl2 ? ddr_stride : sl2_stride;
		t->ddim1 = is_ddr_to_sl2 ? sl2_stride : ddr_stride;
	}

	resp = (viss_u32 *)((viss_u8 *)d + 64U + ntr * 64U);
	resp[0] = 0xdeadbeefU;
	if (ntr > 1U)
		resp[1] = 0xdeadbeefU;
}

void vpac_viss_hw_build_trpds(struct vpac_trpd *in_desc,
			      struct vpac_trpd *out_desc,
			      viss_u64 src_pa, viss_u64 dst_pa,
			      viss_u16 cq_in, viss_u16 cq_out,
			      const struct vpac_viss_params *p)
{
	viss_u32 in_bpp = (p->in_bits > 8U) ? 2U : 1U;
	viss_u16 in_line = (viss_u16)(p->width * in_bpp);
	viss_u16 out_line = (viss_u16)(p->width * 2U);
	viss_s32 in_ddr_stride = p->in_stride ? (viss_s32)p->in_stride : (viss_s32)in_line;
	viss_s32 out_ddr_stride = p->out_stride ? (viss_s32)p->out_stride : (viss_s32)out_line;
	viss_s32 sl2_in_stride = (viss_s32)align64(in_line);
	viss_s32 sl2_out_stride = (viss_s32)align64(out_line);

	fill_trpd_cbuf(in_desc, cq_in,
		       src_pa, VPAC0_SL2_PHYS + VPAC_SL2_IN_OFF,
		       in_line, VPAC_CBUF_IN_LINES, p->height,
		       in_ddr_stride, sl2_in_stride, 1);

	fill_trpd_cbuf(out_desc, cq_out,
		       VPAC0_SL2_PHYS + VPAC_SL2_OUT0_OFF, dst_pa,
		       out_line, VPAC_CBUF_OUT_LINES, p->height,
		       out_ddr_stride, sl2_out_stride, 0);
}
