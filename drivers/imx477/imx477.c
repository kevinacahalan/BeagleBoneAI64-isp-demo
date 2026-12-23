// SPDX-License-Identifier: GPL-2.0
/*
 * A V4L2 driver for Sony IMX477 cameras (2-lane and 4-lane MIPI CSI-2).
 *
 * Based on Raspberry Pi's imx477.c (Copyright (C) 2020 Raspberry Pi (Trading) Ltd),
 * updated for Linux 7.x V4L2 subdev active state + enable_streams/disable_streams
 * API and 4-lane MIPI CSI-2 operation on TI J721E (BeagleBone AI-64).
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mediabus.h>

static int dpc_enable = 1;
module_param(dpc_enable, int, 0644);
MODULE_PARM_DESC(dpc_enable, "Enable on-sensor DPC");

/* Chip ID */
#define IMX477_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX477_CHIP_ID			0x0477
#define IMX378_CHIP_ID			0x0378

#define IMX477_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX477_MODE_STANDBY		0x00
#define IMX477_MODE_STREAMING		0x01

#define IMX477_REG_ORIENTATION		CCI_REG8(0x0101)
#define IMX477_REG_SW_RESET		CCI_REG8(0x0103)
#define IMX477_REG_GROUP_HOLD		CCI_REG8(0x0104)

#define IMX477_REG_CSI_DT_FMT_H		CCI_REG8(0x0112)
#define IMX477_REG_CSI_DT_FMT_L		CCI_REG8(0x0113)
#define IMX477_REG_CSI_LANE_MODE	CCI_REG8(0x0114)

#define IMX477_XCLK_FREQ		24000000
#define IMX477_DEFAULT_LINK_FREQ	450000000

/* Pixel rate is fixed at 840 MHz for all modes */
#define IMX477_PIXEL_RATE		840000000

/* V_TIMING internal */
#define IMX477_REG_FRAME_LENGTH		CCI_REG16(0x0340)
#define IMX477_VBLANK_MIN		64
#define IMX477_FRAME_LENGTH_MAX		0xffdc

/* H_TIMING internal */
#define IMX477_REG_LINE_LENGTH		CCI_REG16(0x0342)
#define IMX477_LINE_LENGTH_MAX		0xfff0

/* Long exposure multiplier */
#define IMX477_LONG_EXP_SHIFT_MAX	7
#define IMX477_LONG_EXP_SHIFT_REG	CCI_REG8(0x3100)

/* Exposure control */
#define IMX477_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX477_EXPOSURE_OFFSET		22
#define IMX477_EXPOSURE_MIN		4
#define IMX477_EXPOSURE_STEP		1
#define IMX477_EXPOSURE_DEFAULT		0x0640
#define IMX477_EXPOSURE_MAX		(IMX477_FRAME_LENGTH_MAX - \
					 IMX477_EXPOSURE_OFFSET)

/* Analog gain control: gain = 1024 / (1024 - reg), reg in [0..978] (~22.3x) */
#define IMX477_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX477_ANA_GAIN_MIN		0
#define IMX477_ANA_GAIN_MAX		978
#define IMX477_ANA_GAIN_STEP		1
#define IMX477_ANA_GAIN_DEFAULT		0x0

/* Digital gain control (8.8 fixed point, 256 = 1.0x) */
#define IMX477_REG_DIGITAL_GAIN		CCI_REG16(0x020e)
#define IMX477_DGTL_GAIN_MIN		0x0100
#define IMX477_DGTL_GAIN_MAX		0xffff
#define IMX477_DGTL_GAIN_DEFAULT	0x0100
#define IMX477_DGTL_GAIN_STEP		1

#define IMX477_REG_IOP_PXCK_DIV		CCI_REG8(0x0309)
#define IMX477_REG_IOP_SYSCK_DIV	CCI_REG8(0x030b)
#define IMX477_IOP_SYSCK_DIV		0x02
#define IMX477_REG_IOP_PREDIV		CCI_REG8(0x030d)
#define IMX477_IOP_PREDIV		0x02
#define IMX477_REG_IOP_MPY		CCI_REG16(0x030e)
#define IMX477_IOP_VCO_MIN_HZ		840000000ULL
#define IMX477_IOP_VCO_MAX_HZ		2100000000ULL

/* Test Pattern Control */
#define IMX477_REG_TEST_PATTERN		CCI_REG16(0x0600)
#define IMX477_TEST_PATTERN_DISABLE	0
#define IMX477_TEST_PATTERN_SOLID_COLOR	1
#define IMX477_TEST_PATTERN_COLOR_BARS	2
#define IMX477_TEST_PATTERN_GREY_COLOR	3
#define IMX477_TEST_PATTERN_PN9		4

#define IMX477_REG_DPHY_CTRL		CCI_REG8(0x0808)
#define IMX477_DPHY_CTRL_AUTO		0
#define IMX477_DPHY_CTRL_UI		1
#define IMX477_DPHY_CTRL_REGISTER	2
#define IMX477_REG_REQ_LINK_BIT_RATE	CCI_REG32(0x0820)

#define IMX477_REG_ADBIT_MODE		CCI_REG8(0x3f0d)

/* IMX477 native and active pixel array size */
#define IMX477_NATIVE_WIDTH		4072U
#define IMX477_NATIVE_HEIGHT		3176U
#define IMX477_PIXEL_ARRAY_LEFT		8U
#define IMX477_PIXEL_ARRAY_TOP		16U
#define IMX477_PIXEL_ARRAY_WIDTH	4056U
#define IMX477_PIXEL_ARRAY_HEIGHT	3040U

#define IMX477_XCLR_MIN_DELAY_US	10000
#define IMX477_XCLR_DELAY_RANGE_US	2000

struct imx477_reg_list {
	unsigned int num_of_regs;
	const struct cci_reg_sequence *regs;
};

struct imx477_mode {
	unsigned int width;
	unsigned int height;
	struct v4l2_rect crop;
	unsigned int frm_length_default;
	unsigned int min_line_length_10bit;
	unsigned int min_line_length_12bit;
	bool supports_12bit;
	struct imx477_reg_list reg_list;
};

static const struct cci_reg_sequence mode_common_regs[] = {
	{CCI_REG8(0x0136), 0x18},
	{CCI_REG8(0x0137), 0x00},
	{CCI_REG8(0x0138), 0x01},
	{CCI_REG8(0xe000), 0x00},
	{CCI_REG8(0xe07a), 0x01},
	{IMX477_REG_DPHY_CTRL, IMX477_DPHY_CTRL_REGISTER},
	{CCI_REG8(0x4ae9), 0x18},
	{CCI_REG8(0x4aea), 0x08},
	{CCI_REG8(0xf61c), 0x04},
	{CCI_REG8(0xf61e), 0x04},
	{CCI_REG8(0x4ae9), 0x21},
	{CCI_REG8(0x4aea), 0x80},
	{CCI_REG8(0x38a8), 0x1f},
	{CCI_REG8(0x38a9), 0xff},
	{CCI_REG8(0x38aa), 0x1f},
	{CCI_REG8(0x38ab), 0xff},
	{CCI_REG8(0x55d4), 0x00},
	{CCI_REG8(0x55d5), 0x00},
	{CCI_REG8(0x55d6), 0x07},
	{CCI_REG8(0x55d7), 0xff},
	{CCI_REG8(0x55e8), 0x07},
	{CCI_REG8(0x55e9), 0xff},
	{CCI_REG8(0x55ea), 0x00},
	{CCI_REG8(0x55eb), 0x00},
	{CCI_REG8(0x574c), 0x07},
	{CCI_REG8(0x574d), 0xff},
	{CCI_REG8(0x574e), 0x00},
	{CCI_REG8(0x574f), 0x00},
	{CCI_REG8(0x5754), 0x00},
	{CCI_REG8(0x5755), 0x00},
	{CCI_REG8(0x5756), 0x07},
	{CCI_REG8(0x5757), 0xff},
	{CCI_REG8(0x5973), 0x04},
	{CCI_REG8(0x5974), 0x01},
	{CCI_REG8(0x5d13), 0xc3},
	{CCI_REG8(0x5d14), 0x58},
	{CCI_REG8(0x5d15), 0xa3},
	{CCI_REG8(0x5d16), 0x1d},
	{CCI_REG8(0x5d17), 0x65},
	{CCI_REG8(0x5d18), 0x8c},
	{CCI_REG8(0x5d1a), 0x06},
	{CCI_REG8(0x5d1b), 0xa9},
	{CCI_REG8(0x5d1c), 0x45},
	{CCI_REG8(0x5d1d), 0x3a},
	{CCI_REG8(0x5d1e), 0xab},
	{CCI_REG8(0x5d1f), 0x15},
	{CCI_REG8(0x5d21), 0x0e},
	{CCI_REG8(0x5d22), 0x52},
	{CCI_REG8(0x5d23), 0xaa},
	{CCI_REG8(0x5d24), 0x7d},
	{CCI_REG8(0x5d25), 0x57},
	{CCI_REG8(0x5d26), 0xa8},
	{CCI_REG8(0x5d37), 0x5a},
	{CCI_REG8(0x5d38), 0x5a},
	{CCI_REG8(0x5d77), 0x7f},
	{CCI_REG8(0x7b75), 0x0e},
	{CCI_REG8(0x7b76), 0x0b},
	{CCI_REG8(0x7b77), 0x08},
	{CCI_REG8(0x7b78), 0x0a},
	{CCI_REG8(0x7b79), 0x47},
	{CCI_REG8(0x7b7c), 0x00},
	{CCI_REG8(0x7b7d), 0x00},
	{CCI_REG8(0x8d1f), 0x00},
	{CCI_REG8(0x8d27), 0x00},
	{CCI_REG8(0x9004), 0x03},
	{CCI_REG8(0x9200), 0x50},
	{CCI_REG8(0x9201), 0x6c},
	{CCI_REG8(0x9202), 0x71},
	{CCI_REG8(0x9203), 0x00},
	{CCI_REG8(0x9204), 0x71},
	{CCI_REG8(0x9205), 0x01},
	{CCI_REG8(0x9371), 0x6a},
	{CCI_REG8(0x9373), 0x6a},
	{CCI_REG8(0x9375), 0x64},
	{CCI_REG8(0x991a), 0x00},
	{CCI_REG8(0x996b), 0x8c},
	{CCI_REG8(0x996c), 0x64},
	{CCI_REG8(0x996d), 0x50},
	{CCI_REG8(0x9a4c), 0x0d},
	{CCI_REG8(0x9a4d), 0x0d},
	{CCI_REG8(0xa001), 0x0a},
	{CCI_REG8(0xa003), 0x0a},
	{CCI_REG8(0xa005), 0x0a},
	{CCI_REG8(0xa006), 0x01},
	{CCI_REG8(0xa007), 0xc0},
	{CCI_REG8(0xa009), 0xc0},
	{CCI_REG8(0x3d8a), 0x01},
	{CCI_REG8(0x4421), 0x04},
	{CCI_REG8(0x7b3b), 0x01},
	{CCI_REG8(0x7b4c), 0x00},
	{CCI_REG8(0x9905), 0x00},
	{CCI_REG8(0x9907), 0x00},
	{CCI_REG8(0x9909), 0x00},
	{CCI_REG8(0x990b), 0x00},
	{CCI_REG8(0x9944), 0x3c},
	{CCI_REG8(0x9947), 0x3c},
	{CCI_REG8(0x994a), 0x8c},
	{CCI_REG8(0x994b), 0x50},
	{CCI_REG8(0x994c), 0x1b},
	{CCI_REG8(0x994d), 0x8c},
	{CCI_REG8(0x994e), 0x50},
	{CCI_REG8(0x994f), 0x1b},
	{CCI_REG8(0x9950), 0x8c},
	{CCI_REG8(0x9951), 0x1b},
	{CCI_REG8(0x9952), 0x0a},
	{CCI_REG8(0x9953), 0x8c},
	{CCI_REG8(0x9954), 0x1b},
	{CCI_REG8(0x9955), 0x0a},
	{CCI_REG8(0x9a13), 0x04},
	{CCI_REG8(0x9a14), 0x04},
	{CCI_REG8(0x9a19), 0x00},
	{CCI_REG8(0x9a1c), 0x04},
	{CCI_REG8(0x9a1d), 0x04},
	{CCI_REG8(0x9a26), 0x05},
	{CCI_REG8(0x9a27), 0x05},
	{CCI_REG8(0x9a2c), 0x01},
	{CCI_REG8(0x9a2d), 0x03},
	{CCI_REG8(0x9a2f), 0x05},
	{CCI_REG8(0x9a30), 0x05},
	{CCI_REG8(0x9a41), 0x00},
	{CCI_REG8(0x9a46), 0x00},
	{CCI_REG8(0x9a47), 0x00},
	{CCI_REG8(0x9c17), 0x35},
	{CCI_REG8(0x9c1d), 0x31},
	{CCI_REG8(0x9c29), 0x50},
	{CCI_REG8(0x9c3b), 0x2f},
	{CCI_REG8(0x9c41), 0x6b},
	{CCI_REG8(0x9c47), 0x2d},
	{CCI_REG8(0x9c4d), 0x40},
	{CCI_REG8(0x9c6b), 0x00},
	{CCI_REG8(0x9c71), 0xc8},
	{CCI_REG8(0x9c73), 0x32},
	{CCI_REG8(0x9c75), 0x04},
	{CCI_REG8(0x9c7d), 0x2d},
	{CCI_REG8(0x9c83), 0x40},
	{CCI_REG8(0x9c94), 0x3f},
	{CCI_REG8(0x9c95), 0x3f},
	{CCI_REG8(0x9c96), 0x3f},
	{CCI_REG8(0x9c97), 0x00},
	{CCI_REG8(0x9c98), 0x00},
	{CCI_REG8(0x9c99), 0x00},
	{CCI_REG8(0x9c9a), 0x3f},
	{CCI_REG8(0x9c9b), 0x3f},
	{CCI_REG8(0x9c9c), 0x3f},
	{CCI_REG8(0x9ca0), 0x0f},
	{CCI_REG8(0x9ca1), 0x0f},
	{CCI_REG8(0x9ca2), 0x0f},
	{CCI_REG8(0x9ca3), 0x00},
	{CCI_REG8(0x9ca4), 0x00},
	{CCI_REG8(0x9ca5), 0x00},
	{CCI_REG8(0x9ca6), 0x1e},
	{CCI_REG8(0x9ca7), 0x1e},
	{CCI_REG8(0x9ca8), 0x1e},
	{CCI_REG8(0x9ca9), 0x00},
	{CCI_REG8(0x9caa), 0x00},
	{CCI_REG8(0x9cab), 0x00},
	{CCI_REG8(0x9cac), 0x09},
	{CCI_REG8(0x9cad), 0x09},
	{CCI_REG8(0x9cae), 0x09},
	{CCI_REG8(0x9cbd), 0x50},
	{CCI_REG8(0x9cbf), 0x50},
	{CCI_REG8(0x9cc1), 0x50},
	{CCI_REG8(0x9cc3), 0x40},
	{CCI_REG8(0x9cc5), 0x40},
	{CCI_REG8(0x9cc7), 0x40},
	{CCI_REG8(0x9cc9), 0x0a},
	{CCI_REG8(0x9ccb), 0x0a},
	{CCI_REG8(0x9ccd), 0x0a},
	{CCI_REG8(0x9d17), 0x35},
	{CCI_REG8(0x9d1d), 0x31},
	{CCI_REG8(0x9d29), 0x50},
	{CCI_REG8(0x9d3b), 0x2f},
	{CCI_REG8(0x9d41), 0x6b},
	{CCI_REG8(0x9d47), 0x42},
	{CCI_REG8(0x9d4d), 0x5a},
	{CCI_REG8(0x9d6b), 0x00},
	{CCI_REG8(0x9d71), 0xc8},
	{CCI_REG8(0x9d73), 0x32},
	{CCI_REG8(0x9d75), 0x04},
	{CCI_REG8(0x9d7d), 0x42},
	{CCI_REG8(0x9d83), 0x5a},
	{CCI_REG8(0x9d94), 0x3f},
	{CCI_REG8(0x9d95), 0x3f},
	{CCI_REG8(0x9d96), 0x3f},
	{CCI_REG8(0x9d97), 0x00},
	{CCI_REG8(0x9d98), 0x00},
	{CCI_REG8(0x9d99), 0x00},
	{CCI_REG8(0x9d9a), 0x3f},
	{CCI_REG8(0x9d9b), 0x3f},
	{CCI_REG8(0x9d9c), 0x3f},
	{CCI_REG8(0x9d9d), 0x1f},
	{CCI_REG8(0x9d9e), 0x1f},
	{CCI_REG8(0x9d9f), 0x1f},
	{CCI_REG8(0x9da0), 0x0f},
	{CCI_REG8(0x9da1), 0x0f},
	{CCI_REG8(0x9da2), 0x0f},
	{CCI_REG8(0x9da3), 0x00},
	{CCI_REG8(0x9da4), 0x00},
	{CCI_REG8(0x9da5), 0x00},
	{CCI_REG8(0x9da6), 0x1e},
	{CCI_REG8(0x9da7), 0x1e},
	{CCI_REG8(0x9da8), 0x1e},
	{CCI_REG8(0x9da9), 0x00},
	{CCI_REG8(0x9daa), 0x00},
	{CCI_REG8(0x9dab), 0x00},
	{CCI_REG8(0x9dac), 0x09},
	{CCI_REG8(0x9dad), 0x09},
	{CCI_REG8(0x9dae), 0x09},
	{CCI_REG8(0x9dc9), 0x0a},
	{CCI_REG8(0x9dcb), 0x0a},
	{CCI_REG8(0x9dcd), 0x0a},
	{CCI_REG8(0x9e17), 0x35},
	{CCI_REG8(0x9e1d), 0x31},
	{CCI_REG8(0x9e29), 0x50},
	{CCI_REG8(0x9e3b), 0x2f},
	{CCI_REG8(0x9e41), 0x6b},
	{CCI_REG8(0x9e47), 0x2d},
	{CCI_REG8(0x9e4d), 0x40},
	{CCI_REG8(0x9e6b), 0x00},
	{CCI_REG8(0x9e71), 0xc8},
	{CCI_REG8(0x9e73), 0x32},
	{CCI_REG8(0x9e75), 0x04},
	{CCI_REG8(0x9e94), 0x0f},
	{CCI_REG8(0x9e95), 0x0f},
	{CCI_REG8(0x9e96), 0x0f},
	{CCI_REG8(0x9e97), 0x00},
	{CCI_REG8(0x9e98), 0x00},
	{CCI_REG8(0x9e99), 0x00},
	{CCI_REG8(0x9ea0), 0x0f},
	{CCI_REG8(0x9ea1), 0x0f},
	{CCI_REG8(0x9ea2), 0x0f},
	{CCI_REG8(0x9ea3), 0x00},
	{CCI_REG8(0x9ea4), 0x00},
	{CCI_REG8(0x9ea5), 0x00},
	{CCI_REG8(0x9ea6), 0x3f},
	{CCI_REG8(0x9ea7), 0x3f},
	{CCI_REG8(0x9ea8), 0x3f},
	{CCI_REG8(0x9ea9), 0x00},
	{CCI_REG8(0x9eaa), 0x00},
	{CCI_REG8(0x9eab), 0x00},
	{CCI_REG8(0x9eac), 0x09},
	{CCI_REG8(0x9ead), 0x09},
	{CCI_REG8(0x9eae), 0x09},
	{CCI_REG8(0x9ec9), 0x0a},
	{CCI_REG8(0x9ecb), 0x0a},
	{CCI_REG8(0x9ecd), 0x0a},
	{CCI_REG8(0x9f17), 0x35},
	{CCI_REG8(0x9f1d), 0x31},
	{CCI_REG8(0x9f29), 0x50},
	{CCI_REG8(0x9f3b), 0x2f},
	{CCI_REG8(0x9f41), 0x6b},
	{CCI_REG8(0x9f47), 0x42},
	{CCI_REG8(0x9f4d), 0x5a},
	{CCI_REG8(0x9f6b), 0x00},
	{CCI_REG8(0x9f71), 0xc8},
	{CCI_REG8(0x9f73), 0x32},
	{CCI_REG8(0x9f75), 0x04},
	{CCI_REG8(0x9f94), 0x0f},
	{CCI_REG8(0x9f95), 0x0f},
	{CCI_REG8(0x9f96), 0x0f},
	{CCI_REG8(0x9f97), 0x00},
	{CCI_REG8(0x9f98), 0x00},
	{CCI_REG8(0x9f99), 0x00},
	{CCI_REG8(0x9f9a), 0x2f},
	{CCI_REG8(0x9f9b), 0x2f},
	{CCI_REG8(0x9f9c), 0x2f},
	{CCI_REG8(0x9f9d), 0x00},
	{CCI_REG8(0x9f9e), 0x00},
	{CCI_REG8(0x9f9f), 0x00},
	{CCI_REG8(0x9fa0), 0x0f},
	{CCI_REG8(0x9fa1), 0x0f},
	{CCI_REG8(0x9fa2), 0x0f},
	{CCI_REG8(0x9fa3), 0x00},
	{CCI_REG8(0x9fa4), 0x00},
	{CCI_REG8(0x9fa5), 0x00},
	{CCI_REG8(0x9fa6), 0x1e},
	{CCI_REG8(0x9fa7), 0x1e},
	{CCI_REG8(0x9fa8), 0x1e},
	{CCI_REG8(0x9fa9), 0x00},
	{CCI_REG8(0x9faa), 0x00},
	{CCI_REG8(0x9fab), 0x00},
	{CCI_REG8(0x9fac), 0x09},
	{CCI_REG8(0x9fad), 0x09},
	{CCI_REG8(0x9fae), 0x09},
	{CCI_REG8(0x9fc9), 0x0a},
	{CCI_REG8(0x9fcb), 0x0a},
	{CCI_REG8(0x9fcd), 0x0a},
	{CCI_REG8(0xa14b), 0xff},
	{CCI_REG8(0xa151), 0x0c},
	{CCI_REG8(0xa153), 0x50},
	{CCI_REG8(0xa155), 0x02},
	{CCI_REG8(0xa157), 0x00},
	{CCI_REG8(0xa1ad), 0xff},
	{CCI_REG8(0xa1b3), 0x0c},
	{CCI_REG8(0xa1b5), 0x50},
	{CCI_REG8(0xa1b9), 0x00},
	{CCI_REG8(0xa24b), 0xff},
	{CCI_REG8(0xa257), 0x00},
	{CCI_REG8(0xa2ad), 0xff},
	{CCI_REG8(0xa2b9), 0x00},
	{CCI_REG8(0xb21f), 0x04},
	{CCI_REG8(0xb35c), 0x00},
	{CCI_REG8(0xb35e), 0x08},
	{CCI_REG8(0x0350), 0x00},
	{CCI_REG8(0xbcf1), 0x02},
	{CCI_REG8(0x3ff9), 0x01},
	{CCI_REG8(0x0220), 0x00},
	{CCI_REG8(0x0221), 0x11},
	{CCI_REG8(0x0381), 0x01},
	{CCI_REG8(0x0383), 0x01},
	{CCI_REG8(0x0385), 0x01},
	{CCI_REG8(0x0387), 0x01},
	{CCI_REG8(0x0902), 0x02},
	{CCI_REG8(0x3140), 0x02},
	{CCI_REG8(0x3c00), 0x00},
	{CCI_REG8(0x9e9a), 0x2f},
	{CCI_REG8(0x9e9b), 0x2f},
	{CCI_REG8(0x9e9c), 0x2f},
	{CCI_REG8(0x9e9d), 0x00},
	{CCI_REG8(0x9e9e), 0x00},
	{CCI_REG8(0x9e9f), 0x00},
	{CCI_REG8(0x0301), 0x05},
	{CCI_REG8(0x0303), 0x02},
	{IMX477_REG_IOP_SYSCK_DIV, IMX477_IOP_SYSCK_DIV},
	{IMX477_REG_IOP_PREDIV, IMX477_IOP_PREDIV},
	{CCI_REG8(0x0310), 0x01},
	{CCI_REG8(0x080a), 0x00},
	{CCI_REG8(0x080b), 0x7f},
	{CCI_REG8(0x080c), 0x00},
	{CCI_REG8(0x080d), 0x4f},
	{CCI_REG8(0x080e), 0x00},
	{CCI_REG8(0x080f), 0x77},
	{CCI_REG8(0x0810), 0x00},
	{CCI_REG8(0x0811), 0x5f},
	{CCI_REG8(0x0812), 0x00},
	{CCI_REG8(0x0813), 0x57},
	{CCI_REG8(0x0814), 0x00},
	{CCI_REG8(0x0815), 0x4f},
	{CCI_REG8(0x0816), 0x01},
	{CCI_REG8(0x0817), 0x27},
	{CCI_REG8(0x0818), 0x00},
	{CCI_REG8(0x0819), 0x3f},
	{CCI_REG8(0x3e20), 0x01},
	{CCI_REG8(0x3e37), 0x00},
	{CCI_REG8(0x3f50), 0x00},
};

/* 12.3 MP full resolution (4056x3040) */
static const struct cci_reg_sequence mode_4056x3040_regs[] = {
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x00},
	{CCI_REG8(0x0347), 0x00},
	{CCI_REG8(0x0348), 0x0f},
	{CCI_REG8(0x0349), 0xd7},
	{CCI_REG8(0x034a), 0x0b},
	{CCI_REG8(0x034b), 0xdf},
	{CCI_REG8(0x00e3), 0x00},
	{CCI_REG8(0x00e4), 0x00},
	{CCI_REG8(0x00fc), 0x0a},
	{CCI_REG8(0x00fd), 0x0a},
	{CCI_REG8(0x00fe), 0x0a},
	{CCI_REG8(0x00ff), 0x0a},
	{CCI_REG8(0x0900), 0x00},
	{CCI_REG8(0x0901), 0x11},
	{CCI_REG8(0x3c01), 0x03},
	{CCI_REG8(0x3c02), 0xa2},
	{CCI_REG8(0x5748), 0x07},
	{CCI_REG8(0x5749), 0xff},
	{CCI_REG8(0x574a), 0x00},
	{CCI_REG8(0x574b), 0x00},
	{CCI_REG8(0x7b75), 0x0a},
	{CCI_REG8(0x7b76), 0x0c},
	{CCI_REG8(0x7b77), 0x07},
	{CCI_REG8(0x7b78), 0x06},
	{CCI_REG8(0x7b79), 0x3c},
	{CCI_REG8(0x7b53), 0x01},
	{CCI_REG8(0x9369), 0x5a},
	{CCI_REG8(0x936b), 0x55},
	{CCI_REG8(0x936d), 0x28},
	{CCI_REG8(0x9304), 0x00},
	{CCI_REG8(0x9305), 0x00},
	{CCI_REG8(0xa2a9), 0x60},
	{CCI_REG8(0xa2b7), 0x00},
	{CCI_REG8(0x0401), 0x00},
	{CCI_REG8(0x0404), 0x00},
	{CCI_REG8(0x0405), 0x10},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040a), 0x00},
	{CCI_REG8(0x040b), 0x00},
	{CCI_REG8(0x040c), 0x0f},
	{CCI_REG8(0x040d), 0xd8},
	{CCI_REG8(0x040e), 0x0b},
	{CCI_REG8(0x040f), 0xe0},
	{CCI_REG8(0x034c), 0x0f},
	{CCI_REG8(0x034d), 0xd8},
	{CCI_REG8(0x034e), 0x0b},
	{CCI_REG8(0x034f), 0xe0},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x01},
	{CCI_REG8(0x0307), 0x5e},
	{CCI_REG8(0xe04c), 0x00},
	{CCI_REG8(0xe04d), 0x7f},
	{CCI_REG8(0xe04e), 0x00},
	{CCI_REG8(0xe04f), 0x1f},
	{CCI_REG8(0x3f56), 0x02},
	{CCI_REG8(0x3f57), 0xae},
};

/* 4K2K 16:9 full-width mode (4056x2288, ~80 fps 10-bit / ~52 fps 12-bit in 4-lane) */
static const struct cci_reg_sequence mode_4056x2288_regs[] = {
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x01},
	{CCI_REG8(0x0347), 0x78},
	{CCI_REG8(0x0348), 0x0f},
	{CCI_REG8(0x0349), 0xd7},
	{CCI_REG8(0x034a), 0x0a},
	{CCI_REG8(0x034b), 0x67},
	{CCI_REG8(0x00e3), 0x00},
	{CCI_REG8(0x00e4), 0x00},
	{CCI_REG8(0x00fc), 0x0a},
	{CCI_REG8(0x00fd), 0x0a},
	{CCI_REG8(0x00fe), 0x0a},
	{CCI_REG8(0x00ff), 0x0a},
	{CCI_REG8(0x0900), 0x00},
	{CCI_REG8(0x0901), 0x11},
	{CCI_REG8(0x3c01), 0x03},
	{CCI_REG8(0x3c02), 0xa2},
	{CCI_REG8(0x5748), 0x07},
	{CCI_REG8(0x5749), 0xff},
	{CCI_REG8(0x574a), 0x00},
	{CCI_REG8(0x574b), 0x00},
	{CCI_REG8(0x7b75), 0x0a},
	{CCI_REG8(0x7b76), 0x0c},
	{CCI_REG8(0x7b77), 0x07},
	{CCI_REG8(0x7b78), 0x06},
	{CCI_REG8(0x7b79), 0x3c},
	{CCI_REG8(0x7b53), 0x01},
	{CCI_REG8(0x9369), 0x5a},
	{CCI_REG8(0x936b), 0x55},
	{CCI_REG8(0x936d), 0x28},
	{CCI_REG8(0x9304), 0x00},
	{CCI_REG8(0x9305), 0x00},
	{CCI_REG8(0xa2a9), 0x60},
	{CCI_REG8(0xa2b7), 0x00},
	{CCI_REG8(0x0401), 0x00},
	{CCI_REG8(0x0404), 0x00},
	{CCI_REG8(0x0405), 0x10},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040a), 0x00},
	{CCI_REG8(0x040b), 0x00},
	{CCI_REG8(0x040c), 0x0f},
	{CCI_REG8(0x040d), 0xd8},
	{CCI_REG8(0x040e), 0x08},
	{CCI_REG8(0x040f), 0xf0},
	{CCI_REG8(0x034c), 0x0f},
	{CCI_REG8(0x034d), 0xd8},
	{CCI_REG8(0x034e), 0x08},
	{CCI_REG8(0x034f), 0xf0},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x01},
	{CCI_REG8(0x0307), 0x5e},
	{CCI_REG8(0xe04c), 0x00},
	{CCI_REG8(0xe04d), 0x7f},
	{CCI_REG8(0xe04e), 0x00},
	{CCI_REG8(0xe04f), 0x1f},
	{CCI_REG8(0x3f56), 0x02},
	{CCI_REG8(0x3f57), 0xae},
};

/* 4K 16:9 cropped (4056x2160) */
static const struct cci_reg_sequence mode_4056x2160_regs[] = {
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x01},
	{CCI_REG8(0x0347), 0xb8},
	{CCI_REG8(0x0348), 0x0f},
	{CCI_REG8(0x0349), 0xd7},
	{CCI_REG8(0x034a), 0x0a},
	{CCI_REG8(0x034b), 0x27},
	{CCI_REG8(0x00e3), 0x00},
	{CCI_REG8(0x00e4), 0x00},
	{CCI_REG8(0x00fc), 0x0a},
	{CCI_REG8(0x00fd), 0x0a},
	{CCI_REG8(0x00fe), 0x0a},
	{CCI_REG8(0x00ff), 0x0a},
	{CCI_REG8(0x0900), 0x00},
	{CCI_REG8(0x0901), 0x11},
	{CCI_REG8(0x3c01), 0x03},
	{CCI_REG8(0x3c02), 0xa2},
	{CCI_REG8(0x5748), 0x07},
	{CCI_REG8(0x5749), 0xff},
	{CCI_REG8(0x574a), 0x00},
	{CCI_REG8(0x574b), 0x00},
	{CCI_REG8(0x7b75), 0x0a},
	{CCI_REG8(0x7b76), 0x0c},
	{CCI_REG8(0x7b77), 0x07},
	{CCI_REG8(0x7b78), 0x06},
	{CCI_REG8(0x7b79), 0x3c},
	{CCI_REG8(0x7b53), 0x01},
	{CCI_REG8(0x9369), 0x5a},
	{CCI_REG8(0x936b), 0x55},
	{CCI_REG8(0x936d), 0x28},
	{CCI_REG8(0x9304), 0x00},
	{CCI_REG8(0x9305), 0x00},
	{CCI_REG8(0xa2a9), 0x60},
	{CCI_REG8(0xa2b7), 0x00},
	{CCI_REG8(0x0401), 0x00},
	{CCI_REG8(0x0404), 0x00},
	{CCI_REG8(0x0405), 0x10},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040a), 0x00},
	{CCI_REG8(0x040b), 0x00},
	{CCI_REG8(0x040c), 0x0f},
	{CCI_REG8(0x040d), 0xd8},
	{CCI_REG8(0x040e), 0x08},
	{CCI_REG8(0x040f), 0x70},
	{CCI_REG8(0x034c), 0x0f},
	{CCI_REG8(0x034d), 0xd8},
	{CCI_REG8(0x034e), 0x08},
	{CCI_REG8(0x034f), 0x70},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x01},
	{CCI_REG8(0x0307), 0x5e},
	{CCI_REG8(0xe04c), 0x00},
	{CCI_REG8(0xe04d), 0x7f},
	{CCI_REG8(0xe04e), 0x00},
	{CCI_REG8(0xe04f), 0x1f},
	{CCI_REG8(0x3f56), 0x02},
	{CCI_REG8(0x3f57), 0xae},
};

/* 2x2 binned full-FoV mode (2028x1520, ~60 fps in 4-lane) */
static const struct cci_reg_sequence mode_2028x1520_regs[] = {
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x00},
	{CCI_REG8(0x0347), 0x00},
	{CCI_REG8(0x0348), 0x0f},
	{CCI_REG8(0x0349), 0xd7},
	{CCI_REG8(0x034a), 0x0b},
	{CCI_REG8(0x034b), 0xdf},
	{CCI_REG8(0x0900), 0x01},
	{CCI_REG8(0x0901), 0x22},
	{CCI_REG8(0x3c01), 0x03},
	{CCI_REG8(0x3c02), 0xa2},
	{CCI_REG8(0x5748), 0x07},
	{CCI_REG8(0x5749), 0xff},
	{CCI_REG8(0x574a), 0x00},
	{CCI_REG8(0x574b), 0x00},
	{CCI_REG8(0x7b53), 0x01},
	{CCI_REG8(0x9369), 0x73},
	{CCI_REG8(0x936b), 0x64},
	{CCI_REG8(0x936d), 0x5f},
	{CCI_REG8(0x9304), 0x00},
	{CCI_REG8(0x9305), 0x00},
	{CCI_REG8(0xa2a9), 0x60},
	{CCI_REG8(0xa2b7), 0x00},
	{CCI_REG8(0x0401), 0x00},
	{CCI_REG8(0x0404), 0x00},
	{CCI_REG8(0x0405), 0x20},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040a), 0x00},
	{CCI_REG8(0x040b), 0x00},
	{CCI_REG8(0x040c), 0x0f},
	{CCI_REG8(0x040d), 0xd8},
	{CCI_REG8(0x040e), 0x0b},
	{CCI_REG8(0x040f), 0xe0},
	{CCI_REG8(0x034c), 0x07},
	{CCI_REG8(0x034d), 0xec},
	{CCI_REG8(0x034e), 0x05},
	{CCI_REG8(0x034f), 0xf0},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x01},
	{CCI_REG8(0x0307), 0x5e},
	{CCI_REG8(0xe04c), 0x00},
	{CCI_REG8(0xe04d), 0x7f},
	{CCI_REG8(0xe04e), 0x00},
	{CCI_REG8(0xe04f), 0x1f},
	{CCI_REG8(0x3f56), 0x01},
	{CCI_REG8(0x3f57), 0x6c},
};

/* 1080p 16:9 2x2 binned mode (2028x1128, 240 fps 10-bit in 4-lane) */
static const struct cci_reg_sequence mode_2028x1128_regs[] = {
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x01},
	{CCI_REG8(0x0347), 0x88},
	{CCI_REG8(0x0348), 0x0f},
	{CCI_REG8(0x0349), 0xd7},
	{CCI_REG8(0x034a), 0x0a},
	{CCI_REG8(0x034b), 0x57},
	{CCI_REG8(0x0900), 0x01},
	{CCI_REG8(0x0901), 0x22},
	{CCI_REG8(0x3c01), 0x03},
	{CCI_REG8(0x3c02), 0xa2},
	{CCI_REG8(0x5748), 0x07},
	{CCI_REG8(0x5749), 0xff},
	{CCI_REG8(0x574a), 0x00},
	{CCI_REG8(0x574b), 0x00},
	{CCI_REG8(0x7b53), 0x01},
	{CCI_REG8(0x9369), 0x73},
	{CCI_REG8(0x936b), 0x64},
	{CCI_REG8(0x936d), 0x5f},
	{CCI_REG8(0x9304), 0x00},
	{CCI_REG8(0x9305), 0x00},
	{CCI_REG8(0xa2a9), 0x60},
	{CCI_REG8(0xa2b7), 0x00},
	{CCI_REG8(0x0401), 0x00},
	{CCI_REG8(0x0404), 0x00},
	{CCI_REG8(0x0405), 0x20},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040a), 0x00},
	{CCI_REG8(0x040b), 0x00},
	{CCI_REG8(0x040c), 0x0f},
	{CCI_REG8(0x040d), 0xd8},
	{CCI_REG8(0x040e), 0x04},
	{CCI_REG8(0x040f), 0x68},
	{CCI_REG8(0x034c), 0x07},
	{CCI_REG8(0x034d), 0xec},
	{CCI_REG8(0x034e), 0x04},
	{CCI_REG8(0x034f), 0x68},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x01},
	{CCI_REG8(0x0307), 0x5e},
	{CCI_REG8(0xe04c), 0x00},
	{CCI_REG8(0xe04d), 0x7f},
	{CCI_REG8(0xe04e), 0x00},
	{CCI_REG8(0xe04f), 0x1f},
	{CCI_REG8(0x3f56), 0x01},
	{CCI_REG8(0x3f57), 0x6c},
};

/* 1080p 2x2 binned 16:9 cropped (2028x1080) */
static const struct cci_reg_sequence mode_2028x1080_regs[] = {
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x01},
	{CCI_REG8(0x0347), 0xb8},
	{CCI_REG8(0x0348), 0x0f},
	{CCI_REG8(0x0349), 0xd7},
	{CCI_REG8(0x034a), 0x0a},
	{CCI_REG8(0x034b), 0x27},
	{CCI_REG8(0x0900), 0x01},
	{CCI_REG8(0x0901), 0x22},
	{CCI_REG8(0x3c01), 0x03},
	{CCI_REG8(0x3c02), 0xa2},
	{CCI_REG8(0x5748), 0x07},
	{CCI_REG8(0x5749), 0xff},
	{CCI_REG8(0x574a), 0x00},
	{CCI_REG8(0x574b), 0x00},
	{CCI_REG8(0x7b53), 0x01},
	{CCI_REG8(0x9369), 0x73},
	{CCI_REG8(0x936b), 0x64},
	{CCI_REG8(0x936d), 0x5f},
	{CCI_REG8(0x9304), 0x00},
	{CCI_REG8(0x9305), 0x00},
	{CCI_REG8(0xa2a9), 0x60},
	{CCI_REG8(0xa2b7), 0x00},
	{CCI_REG8(0x0401), 0x00},
	{CCI_REG8(0x0404), 0x00},
	{CCI_REG8(0x0405), 0x20},
	{CCI_REG8(0x0408), 0x00},
	{CCI_REG8(0x0409), 0x00},
	{CCI_REG8(0x040a), 0x00},
	{CCI_REG8(0x040b), 0x00},
	{CCI_REG8(0x040c), 0x0f},
	{CCI_REG8(0x040d), 0xd8},
	{CCI_REG8(0x040e), 0x04},
	{CCI_REG8(0x040f), 0x38},
	{CCI_REG8(0x034c), 0x07},
	{CCI_REG8(0x034d), 0xec},
	{CCI_REG8(0x034e), 0x04},
	{CCI_REG8(0x034f), 0x38},
	{CCI_REG8(0x0305), 0x04},
	{CCI_REG8(0x0306), 0x01},
	{CCI_REG8(0x0307), 0x5e},
	{CCI_REG8(0xe04c), 0x00},
	{CCI_REG8(0xe04d), 0x7f},
	{CCI_REG8(0xe04e), 0x00},
	{CCI_REG8(0xe04f), 0x1f},
	{CCI_REG8(0x3f56), 0x01},
	{CCI_REG8(0x3f57), 0x6c},
};

/* High-speed 720p 16:9 cropped 2x2 binned mode (1348x750, 240..351 fps 10-bit) */
static const struct cci_reg_sequence mode_1348x750_regs[] = {
	{CCI_REG8(0x420b), 0x01},
	{CCI_REG8(0x990c), 0x00},
	{CCI_REG8(0x990d), 0x08},
	{CCI_REG8(0x9956), 0x8c},
	{CCI_REG8(0x9957), 0x64},
	{CCI_REG8(0x9958), 0x50},
	{CCI_REG8(0x9a48), 0x06},
	{CCI_REG8(0x9a49), 0x06},
	{CCI_REG8(0x9a4a), 0x06},
	{CCI_REG8(0x9a4b), 0x06},
	{CCI_REG8(0x9a4c), 0x06},
	{CCI_REG8(0x9a4d), 0x06},
	{CCI_REG8(0x0340), 0x03},
	{CCI_REG8(0x0341), 0x2e},
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x03},
	{CCI_REG8(0x0347), 0x00},
	{CCI_REG8(0x0348), 0x0f},
	{CCI_REG8(0x0349), 0xd7},
	{CCI_REG8(0x034a), 0x08},
	{CCI_REG8(0x034b), 0xef},
	{CCI_REG8(0x00e3), 0x00},
	{CCI_REG8(0x00e4), 0x00},
	{CCI_REG8(0x00fc), 0x0a},
	{CCI_REG8(0x00fd), 0x0a},
	{CCI_REG8(0x00fe), 0x0a},
	{CCI_REG8(0x00ff), 0x0a},
	{CCI_REG8(0xe013), 0x00},
	{CCI_REG8(0x0220), 0x00},
	{CCI_REG8(0x0221), 0x11},
	{CCI_REG8(0x0381), 0x01},
	{CCI_REG8(0x0383), 0x01},
	{CCI_REG8(0x0385), 0x01},
	{CCI_REG8(0x0387), 0x01},
	{CCI_REG8(0x0900), 0x01},
	{CCI_REG8(0x0901), 0x22},
	{CCI_REG8(0x0902), 0x02},
	{CCI_REG8(0x3140), 0x02},
	{CCI_REG8(0x3c00), 0x00},
	{CCI_REG8(0x3c01), 0x01},
	{CCI_REG8(0x3c02), 0x9c},
	{CCI_REG8(0x5748), 0x00},
	{CCI_REG8(0x5749), 0x00},
	{CCI_REG8(0x574a), 0x00},
	{CCI_REG8(0x574b), 0xa4},
	{CCI_REG8(0x7b75), 0x0e},
	{CCI_REG8(0x7b76), 0x09},
	{CCI_REG8(0x7b77), 0x08},
	{CCI_REG8(0x7b78), 0x06},
	{CCI_REG8(0x7b79), 0x34},
	{CCI_REG8(0x7b53), 0x00},
	{CCI_REG8(0x9369), 0x73},
	{CCI_REG8(0x936b), 0x64},
	{CCI_REG8(0x936d), 0x5f},
	{CCI_REG8(0x9304), 0x03},
	{CCI_REG8(0x9305), 0x80},
	{CCI_REG8(0xa2a9), 0x27},
	{CCI_REG8(0xa2b7), 0x03},
	{CCI_REG8(0x0401), 0x00},
	{CCI_REG8(0x0404), 0x00},
	{CCI_REG8(0x0405), 0x10},
	{CCI_REG8(0x0408), 0x01},
	{CCI_REG8(0x0409), 0x54},
	{CCI_REG8(0x040a), 0x00},
	{CCI_REG8(0x040b), 0x00},
	{CCI_REG8(0x040c), 0x05},
	{CCI_REG8(0x040d), 0x44},
	{CCI_REG8(0x040e), 0x02},
	{CCI_REG8(0x040f), 0xee},
	{CCI_REG8(0x034c), 0x05},
	{CCI_REG8(0x034d), 0x44},
	{CCI_REG8(0x034e), 0x02},
	{CCI_REG8(0x034f), 0xee},
	{CCI_REG8(0x0305), 0x02},
	{CCI_REG8(0x0306), 0x00},
	{CCI_REG8(0x0307), 0xaf},
	{CCI_REG8(0xe04c), 0x00},
	{CCI_REG8(0xe04d), 0x5f},
	{CCI_REG8(0xe04e), 0x00},
	{CCI_REG8(0xe04f), 0x1f},
	{CCI_REG8(0x3f56), 0x00},
	{CCI_REG8(0x3f57), 0xbf},
};

/* High-speed cropped binned mode (1332x990) */
static const struct cci_reg_sequence mode_1332x990_regs[] = {
	{CCI_REG8(0x420b), 0x01},
	{CCI_REG8(0x990c), 0x00},
	{CCI_REG8(0x990d), 0x08},
	{CCI_REG8(0x9956), 0x8c},
	{CCI_REG8(0x9957), 0x64},
	{CCI_REG8(0x9958), 0x50},
	{CCI_REG8(0x9a48), 0x06},
	{CCI_REG8(0x9a49), 0x06},
	{CCI_REG8(0x9a4a), 0x06},
	{CCI_REG8(0x9a4b), 0x06},
	{CCI_REG8(0x9a4c), 0x06},
	{CCI_REG8(0x9a4d), 0x06},
	{CCI_REG8(0x0340), 0x04},
	{CCI_REG8(0x0341), 0x1a},
	{CCI_REG8(0x0344), 0x00},
	{CCI_REG8(0x0345), 0x00},
	{CCI_REG8(0x0346), 0x02},
	{CCI_REG8(0x0347), 0x10},
	{CCI_REG8(0x0348), 0x0f},
	{CCI_REG8(0x0349), 0xd7},
	{CCI_REG8(0x034a), 0x09},
	{CCI_REG8(0x034b), 0xcf},
	{CCI_REG8(0x00e3), 0x00},
	{CCI_REG8(0x00e4), 0x00},
	{CCI_REG8(0x00fc), 0x0a},
	{CCI_REG8(0x00fd), 0x0a},
	{CCI_REG8(0x00fe), 0x0a},
	{CCI_REG8(0x00ff), 0x0a},
	{CCI_REG8(0xe013), 0x00},
	{CCI_REG8(0x0220), 0x00},
	{CCI_REG8(0x0221), 0x11},
	{CCI_REG8(0x0381), 0x01},
	{CCI_REG8(0x0383), 0x01},
	{CCI_REG8(0x0385), 0x01},
	{CCI_REG8(0x0387), 0x01},
	{CCI_REG8(0x0900), 0x01},
	{CCI_REG8(0x0901), 0x22},
	{CCI_REG8(0x0902), 0x02},
	{CCI_REG8(0x3140), 0x02},
	{CCI_REG8(0x3c00), 0x00},
	{CCI_REG8(0x3c01), 0x01},
	{CCI_REG8(0x3c02), 0x9c},
	{CCI_REG8(0x5748), 0x00},
	{CCI_REG8(0x5749), 0x00},
	{CCI_REG8(0x574a), 0x00},
	{CCI_REG8(0x574b), 0xa4},
	{CCI_REG8(0x7b75), 0x0e},
	{CCI_REG8(0x7b76), 0x09},
	{CCI_REG8(0x7b77), 0x08},
	{CCI_REG8(0x7b78), 0x06},
	{CCI_REG8(0x7b79), 0x34},
	{CCI_REG8(0x7b53), 0x00},
	{CCI_REG8(0x9369), 0x73},
	{CCI_REG8(0x936b), 0x64},
	{CCI_REG8(0x936d), 0x5f},
	{CCI_REG8(0x9304), 0x03},
	{CCI_REG8(0x9305), 0x80},
	{CCI_REG8(0xa2a9), 0x27},
	{CCI_REG8(0xa2b7), 0x03},
	{CCI_REG8(0x0401), 0x00},
	{CCI_REG8(0x0404), 0x00},
	{CCI_REG8(0x0405), 0x10},
	{CCI_REG8(0x0408), 0x01},
	{CCI_REG8(0x0409), 0x5c},
	{CCI_REG8(0x040a), 0x00},
	{CCI_REG8(0x040b), 0x00},
	{CCI_REG8(0x040c), 0x05},
	{CCI_REG8(0x040d), 0x34},
	{CCI_REG8(0x040e), 0x03},
	{CCI_REG8(0x040f), 0xde},
	{CCI_REG8(0x034c), 0x05},
	{CCI_REG8(0x034d), 0x34},
	{CCI_REG8(0x034e), 0x03},
	{CCI_REG8(0x034f), 0xde},
	{CCI_REG8(0x0305), 0x02},
	{CCI_REG8(0x0306), 0x00},
	{CCI_REG8(0x0307), 0xaf},
	{CCI_REG8(0xe04c), 0x00},
	{CCI_REG8(0xe04d), 0x5f},
	{CCI_REG8(0xe04e), 0x00},
	{CCI_REG8(0xe04f), 0x1f},
	{CCI_REG8(0x3f56), 0x00},
	{CCI_REG8(0x3f57), 0xbf},
};

static const struct imx477_mode supported_modes[] = {
	{
		.width = 4056,
		.height = 3040,
		.crop = {
			.left = IMX477_PIXEL_ARRAY_LEFT,
			.top = IMX477_PIXEL_ARRAY_TOP,
			.width = 4056,
			.height = 3040,
		},
		.frm_length_default = 3040 + IMX477_VBLANK_MIN,
		.min_line_length_10bit = 4460,
		.min_line_length_12bit = 6764,
		.supports_12bit = true,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_4056x3040_regs),
			.regs = mode_4056x3040_regs,
		},
	},
	{
		.width = 4056,
		.height = 2288,
		.crop = {
			.left = IMX477_PIXEL_ARRAY_LEFT,
			.top = IMX477_PIXEL_ARRAY_TOP + 376,
			.width = 4056,
			.height = 2288,
		},
		.frm_length_default = 2288 + IMX477_VBLANK_MIN,
		.min_line_length_10bit = 4460,
		.min_line_length_12bit = 6764,
		.supports_12bit = true,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_4056x2288_regs),
			.regs = mode_4056x2288_regs,
		},
	},
	{
		.width = 4056,
		.height = 2160,
		.crop = {
			.left = IMX477_PIXEL_ARRAY_LEFT,
			.top = IMX477_PIXEL_ARRAY_TOP + 440,
			.width = 4056,
			.height = 2160,
		},
		.frm_length_default = 2160 + IMX477_VBLANK_MIN,
		.min_line_length_10bit = 4460,
		.min_line_length_12bit = 6764,
		.supports_12bit = true,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_4056x2160_regs),
			.regs = mode_4056x2160_regs,
		},
	},
	{
		.width = 2028,
		.height = 1520,
		.crop = {
			.left = IMX477_PIXEL_ARRAY_LEFT,
			.top = IMX477_PIXEL_ARRAY_TOP,
			.width = 4056,
			.height = 3040,
		},
		.frm_length_default = 1520 + IMX477_VBLANK_MIN,
		.min_line_length_10bit = 2936,
		.min_line_length_12bit = 6000,
		.supports_12bit = true,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_2028x1520_regs),
			.regs = mode_2028x1520_regs,
		},
	},
	{
		.width = 2028,
		.height = 1128,
		.crop = {
			.left = IMX477_PIXEL_ARRAY_LEFT,
			.top = IMX477_PIXEL_ARRAY_TOP + 392,
			.width = 4056,
			.height = 2256,
		},
		.frm_length_default = 1128 + IMX477_VBLANK_MIN,
		.min_line_length_10bit = 2936,
		.min_line_length_12bit = 6000,
		.supports_12bit = true,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_2028x1128_regs),
			.regs = mode_2028x1128_regs,
		},
	},
	{
		.width = 2028,
		.height = 1080,
		.crop = {
			.left = IMX477_PIXEL_ARRAY_LEFT,
			.top = IMX477_PIXEL_ARRAY_TOP + 440,
			.width = 4056,
			.height = 2160,
		},
		.frm_length_default = 1080 + IMX477_VBLANK_MIN,
		.min_line_length_10bit = 2936,
		.min_line_length_12bit = 6000,
		.supports_12bit = true,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_2028x1080_regs),
			.regs = mode_2028x1080_regs,
		},
	},
	{
		.width = 1348,
		.height = 750,
		.crop = {
			.left = IMX477_PIXEL_ARRAY_LEFT + 680,
			.top = IMX477_PIXEL_ARRAY_TOP + 768,
			.width = 2696,
			.height = 1500,
		},
		.frm_length_default = 750 + IMX477_VBLANK_MIN,
		.min_line_length_10bit = 2936,
		.min_line_length_12bit = 2936,
		.supports_12bit = false,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_1348x750_regs),
			.regs = mode_1348x750_regs,
		},
	},
	{
		.width = 1332,
		.height = 990,
		.crop = {
			.left = IMX477_PIXEL_ARRAY_LEFT + 696,
			.top = IMX477_PIXEL_ARRAY_TOP + 528,
			.width = 2664,
			.height = 1980,
		},
		.frm_length_default = 990 + IMX477_VBLANK_MIN,
		.min_line_length_10bit = 2936,
		.min_line_length_12bit = 2936,
		.supports_12bit = false,
		.reg_list = {
			.num_of_regs = ARRAY_SIZE(mode_1332x990_regs),
			.regs = mode_1332x990_regs,
		},
	},
};

/*
 * Supported formats: 4 flip combinations per bit depth
 * (no flip, hflip, vflip, h&v flip).
 * Default to 10-bit (natively supported by TI j721e-csi2rx & VPAC0 VISS0).
 */
static const u32 codes[] = {
	/* 10-bit modes */
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,
	/* 12-bit modes */
	MEDIA_BUS_FMT_SRGGB12_1X12,
	MEDIA_BUS_FMT_SGRBG12_1X12,
	MEDIA_BUS_FMT_SGBRG12_1X12,
	MEDIA_BUS_FMT_SBGGR12_1X12,
	/* 8-bit modes */
	MEDIA_BUS_FMT_SRGGB8_1X8,
	MEDIA_BUS_FMT_SGRBG8_1X8,
	MEDIA_BUS_FMT_SGBRG8_1X8,
	MEDIA_BUS_FMT_SBGGR8_1X8,
};

static const char * const imx477_test_pattern_menu[] = {
	"Disabled",
	"Color Bars",
	"Solid Color",
	"Grey Color Bars",
	"PN9",
};

static const int imx477_test_pattern_val[] = {
	IMX477_TEST_PATTERN_DISABLE,
	IMX477_TEST_PATTERN_COLOR_BARS,
	IMX477_TEST_PATTERN_SOLID_COLOR,
	IMX477_TEST_PATTERN_GREY_COLOR,
	IMX477_TEST_PATTERN_PN9,
};

static const char * const imx477_supply_names[] = {
	"VANA",  /* Analog (2.8V) supply */
	"VDIG",  /* Digital Core (1.05V) supply */
	"VDDL",  /* IF (1.8V) supply */
};

#define IMX477_NUM_SUPPLIES ARRAY_SIZE(imx477_supply_names)

struct imx477_compatible_data {
	unsigned int chip_id;
	struct imx477_reg_list extra_regs;
};

struct imx477 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;

	struct clk *xclk;
	u32 xclk_freq;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[IMX477_NUM_SUPPLIES];

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;

	unsigned int num_data_lanes;
	s64 link_freq_value;
	u8 iop_sysck_div;
	u16 iop_pll_mpy;

	const struct imx477_mode *mode;
	const struct imx477_mode *last_streamed_mode;
	u32 fmt_code;

	bool common_regs_written;
	bool streaming;
	unsigned int long_exp_shift;
	const struct imx477_compatible_data *compatible_data;
};

static inline struct imx477 *to_imx477(struct v4l2_subdev *_sd)
{
	return container_of(_sd, struct imx477, sd);
}

static u32 imx477_get_format_code(struct imx477 *imx477, u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(codes); i++)
		if (codes[i] == code)
			break;

	if (i >= ARRAY_SIZE(codes))
		i = 0;

	i = (i & ~3U) | (imx477->vflip->val ? 2U : 0U) |
	    (imx477->hflip->val ? 1U : 0U);

	return codes[i];
}

static int imx477_get_bpp(u32 code)
{
	switch (code) {
	case MEDIA_BUS_FMT_SRGGB12_1X12:
	case MEDIA_BUS_FMT_SGRBG12_1X12:
	case MEDIA_BUS_FMT_SGBRG12_1X12:
	case MEDIA_BUS_FMT_SBGGR12_1X12:
		return 12;
	case MEDIA_BUS_FMT_SRGGB8_1X8:
	case MEDIA_BUS_FMT_SGRBG8_1X8:
	case MEDIA_BUS_FMT_SGBRG8_1X8:
	case MEDIA_BUS_FMT_SBGGR8_1X8:
		return 8;
	default:
		return 10;
	}
}

static void imx477_adjust_exposure_range(struct imx477 *imx477)
{
	int exposure_max, exposure_def;

	exposure_max = imx477->mode->height + imx477->vblank->val -
		       IMX477_EXPOSURE_OFFSET;
	if (exposure_max < IMX477_EXPOSURE_MIN)
		exposure_max = IMX477_EXPOSURE_MIN;
	exposure_def = min(exposure_max, imx477->exposure->val);
	__v4l2_ctrl_modify_range(imx477->exposure, IMX477_EXPOSURE_MIN,
				 exposure_max, IMX477_EXPOSURE_STEP,
				 exposure_def);
}

static int imx477_set_frame_length(struct imx477 *imx477, unsigned int val)
{
	int ret = 0;

	imx477->long_exp_shift = 0;
	while (val > IMX477_FRAME_LENGTH_MAX &&
	       imx477->long_exp_shift < IMX477_LONG_EXP_SHIFT_MAX) {
		imx477->long_exp_shift++;
		val >>= 1;
	}

	/*
	 * Latch FRAME_LENGTH, LONG_EXP_SHIFT, and shifted EXPOSURE atomically
	 * so transitions across the long-exposure boundary and __v4l2_ctrl_handler_setup
	 * (where EXPOSURE runs before VBLANK) always program consistent registers.
	 */
	cci_write(imx477->regmap, IMX477_REG_GROUP_HOLD, 1, &ret);
	cci_write(imx477->regmap, IMX477_REG_FRAME_LENGTH, val, &ret);
	cci_write(imx477->regmap, IMX477_LONG_EXP_SHIFT_REG,
		  imx477->long_exp_shift, &ret);
	cci_write(imx477->regmap, IMX477_REG_EXPOSURE,
		  imx477->exposure->val >> imx477->long_exp_shift, &ret);
	cci_write(imx477->regmap, IMX477_REG_GROUP_HOLD, 0, &ret);
	return ret;
}

static void imx477_set_framing_limits(struct imx477 *imx477)
{
	const struct imx477_mode *mode = imx477->mode;
	unsigned int hblank_min, vblank_def, mode_min_ll;
	u64 line_length_min;
	int bpp;

	imx477->long_exp_shift = 0;

	vblank_def = (mode->frm_length_default > mode->height + IMX477_VBLANK_MIN) ?
		     (mode->frm_length_default - mode->height) : IMX477_VBLANK_MIN;

	__v4l2_ctrl_modify_range(imx477->vblank,
				 IMX477_VBLANK_MIN,
				 ((1U << IMX477_LONG_EXP_SHIFT_MAX) *
				  IMX477_FRAME_LENGTH_MAX) - mode->height,
				 1, vblank_def);
	__v4l2_ctrl_s_ctrl(imx477->vblank, vblank_def);

	bpp = imx477_get_bpp(imx477->fmt_code);

	/*
	 * Minimum line length based on MIPI CSI-2 link bandwidth across all lanes,
	 * plus 404 pixel-clock packet/LP overhead, quantized up to a multiple of 4
	 * (IMX477 quantizes LINE_LENGTH_PCK internally to LL & ~3).
	 */
	line_length_min = div64_u64((u64)mode->width * bpp * IMX477_PIXEL_RATE,
				    (u64)imx477->link_freq_value * 2ULL *
				    imx477->num_data_lanes) + 404;
	line_length_min = ALIGN(line_length_min, 4);

	/* Respect sensor ADC line-time floor for the selected bit depth */
	mode_min_ll = (bpp == 12) ? mode->min_line_length_12bit :
				    mode->min_line_length_10bit;
	if (line_length_min < mode_min_ll)
		line_length_min = mode_min_ll;

	hblank_min = (unsigned int)line_length_min - mode->width;
	__v4l2_ctrl_modify_range(imx477->hblank, hblank_min,
				 (IMX477_LINE_LENGTH_MAX - mode->width) & ~3U,
				 4, hblank_min);
	__v4l2_ctrl_s_ctrl(imx477->hblank, hblank_min);
}

static int imx477_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx477 *imx477 =
		container_of(ctrl->handler, struct imx477, ctrl_handler);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK)
		imx477_adjust_exposure_range(imx477);

	if (pm_runtime_get_if_in_use(imx477->dev) <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(imx477->regmap, IMX477_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(imx477->regmap, IMX477_REG_EXPOSURE,
				ctrl->val >> imx477->long_exp_shift, NULL);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = cci_write(imx477->regmap, IMX477_REG_DIGITAL_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(imx477->regmap, IMX477_REG_TEST_PATTERN,
				imx477_test_pattern_val[ctrl->val], NULL);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = cci_write(imx477->regmap, IMX477_REG_ORIENTATION,
				imx477->hflip->val | (imx477->vflip->val << 1),
				NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = imx477_set_frame_length(imx477,
					      imx477->mode->height + ctrl->val);
		break;
	case V4L2_CID_HBLANK:
		ret = cci_write(imx477->regmap, IMX477_REG_LINE_LENGTH,
				imx477->mode->width + ctrl->val, NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(imx477->dev);
	return ret;
}

static const struct v4l2_ctrl_ops imx477_ctrl_ops = {
	.s_ctrl = imx477_set_ctrl,
};

static void imx477_fill_pad_format(struct imx477 *imx477,
				   const struct imx477_mode *mode,
				   u32 code,
				   struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = imx477_get_format_code(imx477, code);
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx477_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct imx477 *imx477 = to_imx477(sd);

	if (code->index >= (ARRAY_SIZE(codes) / 4))
		return -EINVAL;

	code->code = imx477_get_format_code(imx477, codes[code->index * 4]);
	return 0;
}

static int imx477_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx477 *imx477 = to_imx477(sd);
	unsigned int i, match = 0;
	int bpp;

	if (fse->code != imx477_get_format_code(imx477, fse->code))
		return -EINVAL;

	bpp = imx477_get_bpp(fse->code);
	for (i = 0; i < ARRAY_SIZE(supported_modes); i++) {
		if (bpp == 12 && !supported_modes[i].supports_12bit)
			continue;
		if (match == fse->index) {
			fse->min_width = supported_modes[i].width;
			fse->max_width = fse->min_width;
			fse->min_height = supported_modes[i].height;
			fse->max_height = fse->min_height;
			return 0;
		}
		match++;
	}

	return -EINVAL;
}

static int imx477_get_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx477 *imx477 = to_imx477(sd);
	struct v4l2_mbus_framefmt *framefmt;

	framefmt = v4l2_subdev_state_get_format(sd_state, fmt->pad);
	fmt->format = *framefmt;
	fmt->format.code = imx477_get_format_code(imx477, framefmt->code);
	return 0;
}

static int imx477_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx477 *imx477 = to_imx477(sd);
	struct v4l2_mbus_framefmt *framefmt;
	struct v4l2_rect *crop;
	const struct imx477_mode *mode;
	u32 code = imx477_get_format_code(imx477, fmt->format.code);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && imx477->streaming)
		return -EBUSY;

	mode = v4l2_find_nearest_size(supported_modes,
				      ARRAY_SIZE(supported_modes),
				      width, height,
				      fmt->format.width,
				      fmt->format.height);

	/* 1332x990 uses 10-bit-only readout timing; fall back to 10-bit if 12-bit asked */
	if (imx477_get_bpp(code) == 12 && !mode->supports_12bit)
		code = imx477_get_format_code(imx477, MEDIA_BUS_FMT_SRGGB10_1X10);

	imx477_fill_pad_format(imx477, mode, code, &fmt->format);

	framefmt = v4l2_subdev_state_get_format(sd_state, fmt->pad);
	*framefmt = fmt->format;

	crop = v4l2_subdev_state_get_crop(sd_state, fmt->pad);
	*crop = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		imx477->mode = mode;
		imx477->fmt_code = fmt->format.code;
		imx477_set_framing_limits(imx477);
	}

	return 0;
}

static int imx477_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(sd_state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX477_NATIVE_WIDTH;
		sel->r.height = IMX477_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = IMX477_PIXEL_ARRAY_LEFT;
		sel->r.top = IMX477_PIXEL_ARRAY_TOP;
		sel->r.width = IMX477_PIXEL_ARRAY_WIDTH;
		sel->r.height = IMX477_PIXEL_ARRAY_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int imx477_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *sd_state)
{
	struct imx477 *imx477 = to_imx477(sd);
	struct v4l2_mbus_framefmt *fmt;
	struct v4l2_rect *crop;

	fmt = v4l2_subdev_state_get_format(sd_state, 0);
	imx477_fill_pad_format(imx477, &supported_modes[0],
			       MEDIA_BUS_FMT_SRGGB10_1X10, fmt);

	crop = v4l2_subdev_state_get_crop(sd_state, 0);
	*crop = supported_modes[0].crop;
	return 0;
}

static int imx477_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 u32 pad, u64 streams_mask)
{
	struct imx477 *imx477 = to_imx477(sd);
	const struct imx477_reg_list *reg_list;
	const struct imx477_reg_list *extra_regs;
	u64 bit_rate_mbps;
	int bpp, ret;

	ret = pm_runtime_resume_and_get(imx477->dev);
	if (ret < 0)
		return ret;

	/*
	 * Reset sensor to factory register defaults when switching modes while
	 * still powered (within 5 s autosuspend), because high-speed cropped
	 * modes (1348x750, 1332x990) override tuning registers (0x420b,
	 * 0x990c..0x9958, 0x9a48..0x9a4b, 0xe013) not covered by mode_common_regs.
	 */
	if (imx477->common_regs_written &&
	    imx477->last_streamed_mode != imx477->mode) {
		if (imx477->reset_gpio) {
			gpiod_set_value_cansleep(imx477->reset_gpio, 0);
			usleep_range(1000, 2000);
			gpiod_set_value_cansleep(imx477->reset_gpio, 1);
		} else {
			cci_write(imx477->regmap, IMX477_REG_SW_RESET, 0x01, NULL);
		}
		usleep_range(IMX477_XCLR_MIN_DELAY_US,
			     IMX477_XCLR_MIN_DELAY_US + IMX477_XCLR_DELAY_RANGE_US);
		imx477->common_regs_written = false;
	}

	if (!imx477->common_regs_written) {
		ret = cci_multi_reg_write(imx477->regmap, mode_common_regs,
					  ARRAY_SIZE(mode_common_regs), NULL);

		extra_regs = &imx477->compatible_data->extra_regs;
		if (extra_regs->num_of_regs)
			cci_multi_reg_write(imx477->regmap, extra_regs->regs,
					    extra_regs->num_of_regs, &ret);

		/* Program link-frequency IOP PLL divider and multiplier */
		cci_write(imx477->regmap, IMX477_REG_IOP_SYSCK_DIV,
			  imx477->iop_sysck_div, &ret);
		cci_write(imx477->regmap, IMX477_REG_IOP_MPY,
			  imx477->iop_pll_mpy, &ret);

		/*
		 * Aggregate bit rate = link_freq * 2 (DDR) * num_data_lanes,
		 * encoded in Mbps as 16.16 fixed-point.
		 */
		bit_rate_mbps = ((u64)imx477->link_freq_value / 1000000ULL) *
				2ULL * imx477->num_data_lanes;
		cci_write(imx477->regmap, IMX477_REG_REQ_LINK_BIT_RATE,
			  bit_rate_mbps << 16, &ret);

		/* Use automatic D-PHY timings when not at default 450 MHz */
		if (imx477->link_freq_value != IMX477_DEFAULT_LINK_FREQ)
			cci_write(imx477->regmap, IMX477_REG_DPHY_CTRL,
				  IMX477_DPHY_CTRL_AUTO, &ret);

		if (ret) {
			dev_err(imx477->dev, "failed to write common regs: %d\n", ret);
			goto err_rpm_put;
		}
		imx477->common_regs_written = true;
	}

	reg_list = &imx477->mode->reg_list;
	ret = cci_multi_reg_write(imx477->regmap, reg_list->regs,
				  reg_list->num_of_regs, NULL);
	if (ret) {
		dev_err(imx477->dev, "failed to write mode regs: %d\n", ret);
		goto err_rpm_put;
	}

	/* Program CSI-2 lane count: 0x01 = 2 lanes, 0x03 = 4 lanes */
	cci_write(imx477->regmap, IMX477_REG_CSI_LANE_MODE,
		  imx477->num_data_lanes - 1, &ret);

	/* Program data format bit depth (10-bit default, 12-bit, or 8-bit) */
	bpp = imx477_get_bpp(imx477->fmt_code);
	cci_write(imx477->regmap, IMX477_REG_CSI_DT_FMT_H, bpp, &ret);
	cci_write(imx477->regmap, IMX477_REG_CSI_DT_FMT_L, bpp, &ret);
	cci_write(imx477->regmap, IMX477_REG_IOP_PXCK_DIV, bpp, &ret);
	cci_write(imx477->regmap, IMX477_REG_ADBIT_MODE, bpp == 12 ? 1 : 0, &ret);

	/* On-sensor DPC */
	cci_write(imx477->regmap, CCI_REG8(0x0b05), !!dpc_enable, &ret);
	cci_write(imx477->regmap, CCI_REG8(0x0b06), !!dpc_enable, &ret);

	if (ret)
		goto err_rpm_put;

	/* Apply current V4L2 control values (vblank, hblank, exposure, gains, flips) */
	ret = __v4l2_ctrl_handler_setup(imx477->sd.ctrl_handler);
	if (ret)
		goto err_rpm_put;

	usleep_range(2000, 3000);

	ret = cci_write(imx477->regmap, IMX477_REG_MODE_SELECT,
			IMX477_MODE_STREAMING, NULL);
	if (ret) {
		dev_err(imx477->dev, "failed to start streaming: %d\n", ret);
		goto err_rpm_put;
	}

	imx477->last_streamed_mode = imx477->mode;
	imx477->streaming = true;
	__v4l2_ctrl_grab(imx477->vflip, true);
	__v4l2_ctrl_grab(imx477->hflip, true);
	return 0;

err_rpm_put:
	pm_runtime_put(imx477->dev);
	return ret;
}

static int imx477_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  u32 pad, u64 streams_mask)
{
	struct imx477 *imx477 = to_imx477(sd);
	int ret;

	ret = cci_write(imx477->regmap, IMX477_REG_MODE_SELECT,
			IMX477_MODE_STANDBY, NULL);
	if (ret)
		dev_err(imx477->dev, "failed to stop streaming: %d\n", ret);

	imx477->streaming = false;
	__v4l2_ctrl_grab(imx477->vflip, false);
	__v4l2_ctrl_grab(imx477->hflip, false);

	pm_runtime_mark_last_busy(imx477->dev);
	pm_runtime_put_autosuspend(imx477->dev);
	return 0;
}

static int imx477_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx477 *imx477 = to_imx477(sd);
	int ret;

	ret = regulator_bulk_enable(IMX477_NUM_SUPPLIES, imx477->supplies);
	if (ret) {
		dev_err(dev, "failed to enable regulators: %d\n", ret);
		return ret;
	}

	ret = clk_prepare_enable(imx477->xclk);
	if (ret) {
		dev_err(dev, "failed to enable xclk: %d\n", ret);
		goto err_reg;
	}

	gpiod_set_value_cansleep(imx477->reset_gpio, 1);
	usleep_range(IMX477_XCLR_MIN_DELAY_US,
		     IMX477_XCLR_MIN_DELAY_US + IMX477_XCLR_DELAY_RANGE_US);
	return 0;

err_reg:
	regulator_bulk_disable(IMX477_NUM_SUPPLIES, imx477->supplies);
	return ret;
}

static int imx477_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx477 *imx477 = to_imx477(sd);

	gpiod_set_value_cansleep(imx477->reset_gpio, 0);
	clk_disable_unprepare(imx477->xclk);
	regulator_bulk_disable(IMX477_NUM_SUPPLIES, imx477->supplies);

	imx477->common_regs_written = false;
	imx477->last_streamed_mode = NULL;
	return 0;
}

static int imx477_identify_module(struct imx477 *imx477, u32 expected_id)
{
	u64 val;
	int ret;

	ret = cci_read(imx477->regmap, IMX477_REG_CHIP_ID, &val, NULL);
	if (ret)
		return dev_err_probe(imx477->dev, ret,
				     "failed to read chip id 0x%04x\n",
				     expected_id);

	if (val != expected_id)
		return dev_err_probe(imx477->dev, -EIO,
				     "chip id mismatch: expected 0x%04x, got 0x%04llx\n",
				     expected_id, val);

	dev_info(imx477->dev,
		 "Detected Sony IMX%04llx (%u-lane CSI-2, %lld MHz link, IOP div=%u mpy=%u)\n",
		 val, imx477->num_data_lanes,
		 imx477->link_freq_value / 1000000LL,
		 imx477->iop_sysck_div, imx477->iop_pll_mpy);
	return 0;
}

static const struct v4l2_subdev_core_ops imx477_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops imx477_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx477_pad_ops = {
	.enum_mbus_code = imx477_enum_mbus_code,
	.enum_frame_size = imx477_enum_frame_size,
	.get_fmt = imx477_get_pad_format,
	.set_fmt = imx477_set_pad_format,
	.get_selection = imx477_get_selection,
	.enable_streams = imx477_enable_streams,
	.disable_streams = imx477_disable_streams,
};

static const struct v4l2_subdev_ops imx477_subdev_ops = {
	.core = &imx477_core_ops,
	.video = &imx477_video_ops,
	.pad = &imx477_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx477_internal_ops = {
	.init_state = imx477_init_state,
};

static int imx477_init_controls(struct imx477 *imx477)
{
	struct v4l2_ctrl_handler *ctrl_hdlr = &imx477->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	int ret;

	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 14);
	if (ret)
		return ret;

	imx477->pixel_rate = v4l2_ctrl_new_std(ctrl_hdlr, &imx477_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       IMX477_PIXEL_RATE,
					       IMX477_PIXEL_RATE, 1,
					       IMX477_PIXEL_RATE);
	if (imx477->pixel_rate)
		imx477->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx477->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, &imx477_ctrl_ops,
						   V4L2_CID_LINK_FREQ, 0, 0,
						   &imx477->link_freq_value);
	if (imx477->link_freq)
		imx477->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx477->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx477_ctrl_ops,
					   V4L2_CID_VBLANK, IMX477_VBLANK_MIN,
					   0xffff, 1, IMX477_VBLANK_MIN);
	imx477->hblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx477_ctrl_ops,
					   V4L2_CID_HBLANK, 0, 0xfff0, 4, 0);
	imx477->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &imx477_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX477_EXPOSURE_MIN,
					     IMX477_EXPOSURE_MAX,
					     IMX477_EXPOSURE_STEP,
					     IMX477_EXPOSURE_DEFAULT);
	v4l2_ctrl_new_std(ctrl_hdlr, &imx477_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX477_ANA_GAIN_MIN, IMX477_ANA_GAIN_MAX,
			  IMX477_ANA_GAIN_STEP, IMX477_ANA_GAIN_DEFAULT);
	v4l2_ctrl_new_std(ctrl_hdlr, &imx477_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX477_DGTL_GAIN_MIN, IMX477_DGTL_GAIN_MAX,
			  IMX477_DGTL_GAIN_STEP, IMX477_DGTL_GAIN_DEFAULT);

	imx477->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx477_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (imx477->hflip)
		imx477->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	imx477->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx477_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (imx477->vflip)
		imx477->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &imx477_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx477_test_pattern_menu) - 1,
				     0, 0, imx477_test_pattern_menu);

	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(imx477->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &imx477_ctrl_ops,
					      &props);
	if (ret)
		goto err_free;

	imx477->sd.ctrl_handler = ctrl_hdlr;
	mutex_lock(ctrl_hdlr->lock);
	imx477_set_framing_limits(imx477);
	mutex_unlock(ctrl_hdlr->lock);
	return 0;

err_free:
	v4l2_ctrl_handler_free(ctrl_hdlr);
	return ret;
}

static int imx477_check_link_freq(u64 link_frequency, u8 *sysck_div_out,
				  u16 *mpy_out)
{
	static const u8 sysck_divs[] = { 2, 1 };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sysck_divs); i++) {
		u8 div = sysck_divs[i];
		u64 vco = link_frequency * 2ULL * div;
		u64 mpy, tmp;

		if (vco < IMX477_IOP_VCO_MIN_HZ || vco > IMX477_IOP_VCO_MAX_HZ)
			continue;

		mpy = vco * IMX477_IOP_PREDIV;
		do_div(mpy, IMX477_XCLK_FREQ);

		tmp = mpy * (IMX477_XCLK_FREQ / IMX477_IOP_PREDIV);
		do_div(tmp, div * 2ULL);

		if (tmp == link_frequency) {
			if (sysck_div_out)
				*sysck_div_out = div;
			if (mpy_out)
				*mpy_out = (u16)mpy;
			return 0;
		}
	}

	return -EINVAL;
}

static int imx477_check_hwcfg(struct device *dev, struct imx477 *imx477)
{
	struct fwnode_handle *endpoint;
	struct v4l2_fwnode_endpoint ep_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	int ret = -EINVAL;
	unsigned int i;

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!endpoint) {
		dev_err(dev, "endpoint node not found\n");
		return -EINVAL;
	}

	if (v4l2_fwnode_endpoint_alloc_parse(endpoint, &ep_cfg)) {
		dev_err(dev, "could not parse endpoint\n");
		goto err_out;
	}

	if (ep_cfg.bus.mipi_csi2.num_data_lanes != 2 &&
	    ep_cfg.bus.mipi_csi2.num_data_lanes != 4) {
		dev_err(dev, "unsupported CSI2 data lanes: %u (expected 2 or 4)\n",
			ep_cfg.bus.mipi_csi2.num_data_lanes);
		goto err_out;
	}
	imx477->num_data_lanes = ep_cfg.bus.mipi_csi2.num_data_lanes;

	if (!ep_cfg.nr_of_link_frequencies) {
		dev_err(dev, "link-frequencies property not found in DT\n");
		goto err_out;
	}

	for (i = 0; i < ep_cfg.nr_of_link_frequencies; i++) {
		if (!imx477_check_link_freq(ep_cfg.link_frequencies[i],
					    &imx477->iop_sysck_div,
					    &imx477->iop_pll_mpy)) {
			imx477->link_freq_value = ep_cfg.link_frequencies[i];
			break;
		}
	}
	if (i == ep_cfg.nr_of_link_frequencies) {
		dev_err(dev, "no supported link frequency configured\n");
		goto err_out;
	}

	ret = 0;

err_out:
	v4l2_fwnode_endpoint_free(&ep_cfg);
	fwnode_handle_put(endpoint);
	return ret;
}

static const struct imx477_compatible_data imx477_compatible = {
	.chip_id = IMX477_CHIP_ID,
	.extra_regs = { .num_of_regs = 0, .regs = NULL },
};

static const struct cci_reg_sequence imx378_regs[] = {
	{CCI_REG8(0x3e35), 0x01},
	{CCI_REG8(0x4421), 0x08},
	{CCI_REG8(0x3ff9), 0x00},
};

static const struct imx477_compatible_data imx378_compatible = {
	.chip_id = IMX378_CHIP_ID,
	.extra_regs = {
		.num_of_regs = ARRAY_SIZE(imx378_regs),
		.regs = imx378_regs,
	},
};

static const struct of_device_id imx477_dt_ids[] = {
	{ .compatible = "sony,imx477", .data = &imx477_compatible },
	{ .compatible = "sony,imx378", .data = &imx378_compatible },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx477_dt_ids);

static int imx477_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx477 *imx477;
	unsigned int i;
	int ret;

	imx477 = devm_kzalloc(dev, sizeof(*imx477), GFP_KERNEL);
	if (!imx477)
		return -ENOMEM;

	imx477->dev = dev;
	imx477->compatible_data = device_get_match_data(dev);
	if (!imx477->compatible_data)
		return -ENODEV;

	v4l2_i2c_subdev_init(&imx477->sd, client, &imx477_subdev_ops);

	imx477->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx477->regmap))
		return dev_err_probe(dev, PTR_ERR(imx477->regmap),
				     "failed to initialize CCI\n");

	ret = imx477_check_hwcfg(dev, imx477);
	if (ret)
		return ret;

	imx477->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(imx477->xclk))
		return dev_err_probe(dev, PTR_ERR(imx477->xclk),
				     "failed to get xclk\n");

	imx477->xclk_freq = clk_get_rate(imx477->xclk);
	if (imx477->xclk_freq != IMX477_XCLK_FREQ) {
		dev_err(dev, "xclk frequency not supported: %u Hz\n",
			imx477->xclk_freq);
		return -EINVAL;
	}

	for (i = 0; i < IMX477_NUM_SUPPLIES; i++)
		imx477->supplies[i].supply = imx477_supply_names[i];

	ret = devm_regulator_bulk_get(dev, IMX477_NUM_SUPPLIES,
				      imx477->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	imx477->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_LOW);
	if (IS_ERR(imx477->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx477->reset_gpio),
				     "failed to get reset gpio\n");

	ret = imx477_power_on(dev);
	if (ret)
		return ret;

	ret = imx477_identify_module(imx477, imx477->compatible_data->chip_id);
	if (ret)
		goto err_power_off;

	imx477->mode = &supported_modes[0];
	imx477->fmt_code = MEDIA_BUS_FMT_SRGGB10_1X10;

	ret = imx477_init_controls(imx477);
	if (ret)
		goto err_power_off;

	imx477->sd.internal_ops = &imx477_internal_ops;
	imx477->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			    V4L2_SUBDEV_FL_HAS_EVENTS;
	imx477->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	imx477->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&imx477->sd.entity, 1, &imx477->pad);
	if (ret)
		goto err_free_ctrls;

	imx477->sd.state_lock = imx477->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&imx477->sd);
	if (ret < 0)
		goto err_media_entity;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 5000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&imx477->sd);
	if (ret < 0)
		goto err_subdev_cleanup;

	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);
	return 0;

err_subdev_cleanup:
	v4l2_subdev_cleanup(&imx477->sd);
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_put_noidle(dev);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
err_media_entity:
	media_entity_cleanup(&imx477->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(imx477->sd.ctrl_handler);
err_power_off:
	imx477_power_off(dev);
	return ret;
}

static void imx477_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_dont_use_autosuspend(&client->dev);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx477_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct dev_pm_ops imx477_pm_ops = {
	SET_RUNTIME_PM_OPS(imx477_power_off, imx477_power_on, NULL)
};

static struct i2c_driver imx477_i2c_driver = {
	.driver = {
		.name = "imx477",
		.of_match_table = imx477_dt_ids,
		.pm = &imx477_pm_ops,
	},
	.probe = imx477_probe,
	.remove = imx477_remove,
};

module_i2c_driver(imx477_i2c_driver);

MODULE_AUTHOR("Naushir Patuck <naush@raspberrypi.com>");
MODULE_DESCRIPTION("Sony IMX477 2-lane/4-lane CSI-2 sensor driver");
MODULE_LICENSE("GPL");
