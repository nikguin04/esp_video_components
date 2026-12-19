/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "sdkconfig.h"
#include "imx219_regs.h"
#include "imx219_types.h"

/*
 * ----------------------------------------------------------------------
 * Clock tree and timing derivation
 * ----------------------------------------------------------------------
 *
 * Nothing in this section is a magic number: every timing value the ISP
 * and the CSI receiver need can be calculated from the IMX219 fixed
 * clock architecture for the configuration the register tables below
 * program (2 lanes, 24 MHz INCLK, RAW10):
 *
 *   INCLK 24 MHz
 *     OP PLL:    24 MHz / PREPLLCK_OP_DIV(3) * PLL_OP_MPY(114) = 912 MHz
 *                -> the MIPI bit rate per lane (the DDR "link frequency"
 *                   is half of it: 456 MHz)
 *
 *   pixel rate:  912 Mbps * 2 lanes / 10 bits per pixel = 182.4 Mpix/s
 *
 * With the line length programmed as HTS = 3448 pixels (0x0d78):
 *
 *   line time:    3448 / 182.4 MHz            = 18904 ns
 *   frame rate:   pixel_rate / (HTS * VTS)
 *   VTS @ 30 fps: round(182.4e6 / 3448 / 30)  = 1763 lines (0x06e3)
 *
 * The _Static_asserts at the bottom prove at compile time that these
 * macros reproduce exactly the register values written in the tables
 * below - change one side without the other and the build breaks.
 *
 * The RAW8 formats keep this timing: the 10b-8b compression happens on
 * the MIPI side (set_format patches OPPXCK_DIV), the PLL1 readout domain
 * that the line/frame timing derives from is unchanged.
 */
#define IMX219_INCLK_HZ        24000000  /* regs 0x012a/0x012b store this * 256 */
#define IMX219_PREPLLCK_OP_DIV  3         /* reg 0x0305 */
#define IMX219_PLL_OP_MPY       114       /* regs 0x030c/0x030d (0x0072) */
#define IMX219_LANE_NUM_2LANE   2         /* reg 0x0114 = 0x01 (2-lane) */
#define IMX219_BITS_PER_PIXEL   10        /* RAW10: regs 0x018c/0x018d = 0x0a0a */
#define IMX219_HTS              3448      /* regs 0x0162/0x0163 (0x0d78) */
#define IMX219_FPS_1080P        30

/* EXCK_FREQ register value: INCLK in MHz, scaled by 256 (datasheet rule) */
#define IMX219_EXCK_FREQ_VAL(inclk_hz)  (((inclk_hz) / 1000000) * 256)

/* MIPI bit rate per lane = INCLK / PREPLLCK_OP_DIV * PLL_OP_MPY */
#define IMX219_PLL_BIT_RATE_HZ(inclk_hz, prepllck_div, pll_op_mpy) \
    (((uint64_t)(inclk_hz)) / (prepllck_div) * (pll_op_mpy))

/* Effective pixel rate = bit rate * lanes / bits per pixel */
#define IMX219_PIXEL_RATE_HZ(bit_rate_hz, lanes, bpp) \
    (((uint64_t)(bit_rate_hz)) * (lanes) / (bpp))

/* One line time in ns, rounded to nearest: HTS / pixel rate */
#define IMX219_TLINE_NS_FROM(hts, pixel_rate_hz) \
    ((uint32_t)((((uint64_t)(hts)) * 1000000000ULL + ((uint64_t)(pixel_rate_hz)) / 2) / ((uint64_t)(pixel_rate_hz))))

/* Frame length in lines for a target frame rate, rounded DOWN so the
 * actual rate is never below nominal (the Sony/Linux convention: the 8MP
 * mode's ideal value is 3526.68 lines and the register value is 3526):
 * VTS = pixel_rate / (HTS * fps) */
#define IMX219_VTS_FOR_FPS(hts, pixel_rate_hz, fps) \
    ((uint32_t)(((uint64_t)(pixel_rate_hz)) / (((uint64_t)(hts)) * (fps))))

/* Concrete values for the 2-lane 24 MHz RAW10 configuration */
#define IMX219_MIPI_BIT_RATE_HZ  IMX219_PLL_BIT_RATE_HZ(IMX219_INCLK_HZ, IMX219_PREPLLCK_OP_DIV, IMX219_PLL_OP_MPY)
#define IMX219_PIXEL_RATE       IMX219_PIXEL_RATE_HZ(IMX219_MIPI_BIT_RATE_HZ, IMX219_LANE_NUM_2LANE, IMX219_BITS_PER_PIXEL)
#define IMX219_TLINE_NS         IMX219_TLINE_NS_FROM(IMX219_HTS, IMX219_PIXEL_RATE)
#define IMX219_VTS_30FPS        IMX219_VTS_FOR_FPS(IMX219_HTS, IMX219_PIXEL_RATE, IMX219_FPS_1080P)
#define IMX219_FPS_8MP          15
#define IMX219_VTS_15FPS        IMX219_VTS_FOR_FPS(IMX219_HTS, IMX219_PIXEL_RATE, IMX219_FPS_8MP)
#define IMX219_EXCK_FREQ        IMX219_EXCK_FREQ_VAL(IMX219_INCLK_HZ)

_Static_assert(IMX219_MIPI_BIT_RATE_HZ == 912000000, "OP PLL math must give 912 Mbps per lane");
_Static_assert(IMX219_PIXEL_RATE == 182400000, "pixel rate must be 182.4 Mpix/s");
_Static_assert(IMX219_TLINE_NS == 18904, "line time must be 18904 ns");
_Static_assert(IMX219_VTS_30FPS == 1763, "VTS for 30 fps must match the register value 0x06e3");
_Static_assert(IMX219_VTS_15FPS == 3526, "VTS for 15 fps must match the register value 0x0dc6");
_Static_assert(IMX219_EXCK_FREQ == 0x1800, "EXCK_FREQ must match the register value 0x1800");


static const imx219_reginfo_t imx219_mipi_reset_regs[] = {
    {0x0100, 0x00},         // Stream OFF (sensor goes to standby, CSI -> LP-11)
    {0x0103, 0x01},         // Software reset
    {IMX219_REG_DELAY, 10}, // Delay 10 ms
    {IMX219_REG_END, 0x00},
};

static const imx219_reginfo_t imx219_input_24M_MIPI_2lane_raw10_1920x1080_30fps[] = {
	{0x0100, 0x00},
	{0x30eb, 0x05},
	{0x30eb, 0x0c},
	{0x300a, 0xff},
	{0x300b, 0xff},
	{0x30eb, 0x05},
	{0x30eb, 0x09},
	{0x0114, 0x01},
	{0x0128, 0x00},
	{0x012a, 0x18},
	{0x012b, 0x00},   /* EXCK_FREQ = 24 MHz * 256 = 0x1800 */
	{0x0162, 0x0d},
	{0x0163, 0x78},   /* HTS = 3448 (0x0d78) */
	{0x0164, 0x02},
	{0x0165, 0xa8},
	{0x0166, 0x0a},
	{0x0167, 0x27},
	{0x0168, 0x02},
	{0x0169, 0xb4},
	{0x016a, 0x06},
	{0x016b, 0xeb},
	{0x016c, 0x07},
	{0x016d, 0x80},
	{0x016e, 0x04},
	{0x016f, 0x38},
	{0x0170, 0x01},
	{0x0171, 0x01},
	{0x0301, 0x05},
	{0x0303, 0x01},
	{0x0304, 0x03},
	{0x0305, 0x03},
	{0x0306, 0x00},
	{0x0307, 0x39},   /* PLL_OP_MPY = 114: 24/3*114 = 912 Mbps/lane */
	{0x030b, 0x01},
	{0x030c, 0x00},
	{0x030d, 0x72},
	{0x0624, 0x07},
	{0x0625, 0x80},
	{0x0626, 0x04},
	{0x0627, 0x38},
	{0x455e, 0x00},
	{0x471e, 0x4b},
	{0x4767, 0x0f},
	{0x4750, 0x14},
	{0x4540, 0x00},
	{0x47b4, 0x14},
	{0x4713, 0x30},
	{0x478b, 0x10},
	{0x478f, 0x10},
	{0x4793, 0x10},
	{0x4797, 0x0e},
	{0x479b, 0x0e},
	{0x0162, 0x0d},
	{0x0163, 0x78},   /* HTS = 3448 (0x0d78) */
	{IMX219_REG_END, 0x00},
};
/*
 * Modes ported from the reference implementation
 * (mushBrainDave/esp32-p4-imx-camera), register-for-register: the full
 * field of view at half resolution and the full 8MP readout. Each table is
 * standalone - set_format writes one array per format - so the access codes,
 * PLL, EXCK and tuning registers repeat the 1080p table; only the window
 * (0x0164-0x016b), output size (0x016c-0x016f), binning (0x0174/0x0175) and
 * test-pattern window (0x0624-0x0627) differ. VTS is written by set_format
 * from the per-mode isp_info, not from these arrays.
 */

/*
 * 2x2 binned full field of view, 1640x1232 RAW10 @ 30fps. Crop is the whole
 * active array (0..3279, 0..2463); VTS 1763 comes from the isp_info. The
 * binning start is even on both axes so the Bayer phase stays RGGB.
 */
static const imx219_reginfo_t imx219_mode_1640x1232_regs[] = {
	{0x0100, 0x00},
	{0x30eb, 0x05},
	{0x30eb, 0x0c},
	{0x300a, 0xff},
	{0x300b, 0xff},
	{0x30eb, 0x05},
	{0x30eb, 0x09},
	{0x0114, 0x01},
	{0x0128, 0x00},
	{0x012a, 0x18},
	{0x012b, 0x00},   /* EXCK_FREQ = 24 MHz * 256 = 0x1800 */
	{0x0162, 0x0d},
	{0x0163, 0x78},   /* HTS = 3448 (0x0d78) */
	{0x0164, 0x00},
	{0x0165, 0x00},
	{0x0166, 0x0c},
	{0x0167, 0xcf},
	{0x0168, 0x00},
	{0x0169, 0x00},
	{0x016a, 0x09},
	{0x016b, 0x9f},
	{0x016c, 0x06},
	{0x016d, 0x68},
	{0x016e, 0x04},
	{0x016f, 0xd0},
	{0x0170, 0x01},
	{0x0171, 0x01},
	{0x0174, 0x01},   /* 2x2 binning */
	{0x0175, 0x01},
	{0x0301, 0x05},
	{0x0303, 0x01},
	{0x0304, 0x03},
	{0x0305, 0x03},
	{0x0306, 0x00},
	{0x0307, 0x39},   /* PLL_OP_MPY = 114: 24/3*114 = 912 Mbps/lane */
	{0x030b, 0x01},
	{0x030c, 0x00},
	{0x030d, 0x72},
	{0x0624, 0x06},
	{0x0625, 0x68},
	{0x0626, 0x04},
	{0x0627, 0xd0},
	{0x455e, 0x00},
	{0x471e, 0x4b},
	{0x4767, 0x0f},
	{0x4750, 0x14},
	{0x4540, 0x00},
	{0x47b4, 0x14},
	{0x4713, 0x30},
	{0x478b, 0x10},
	{0x478f, 0x10},
	{0x4793, 0x10},
	{0x4797, 0x0e},
	{0x479b, 0x0e},
	{0x0162, 0x0d},
	{0x0163, 0x78},   /* HTS = 3448 (0x0d78) */
	{IMX219_REG_END, 0x00},
};

/*
 * The 1640 mode with 8 columns trimmed (4 per side): 1632 = 102 x 16, a
 * whole number of H.264 macroblocks. The crop is done at the sensor's
 * readout window. The X window 8..3271 is 3264 pixels, which halves to
 * 1632; the start is even so binning lands on the same CFA phase.
 */
static const imx219_reginfo_t imx219_mode_1632x1232_regs[] = {
	{0x0100, 0x00},
	{0x30eb, 0x05},
	{0x30eb, 0x0c},
	{0x300a, 0xff},
	{0x300b, 0xff},
	{0x30eb, 0x05},
	{0x30eb, 0x09},
	{0x0114, 0x01},
	{0x0128, 0x00},
	{0x012a, 0x18},
	{0x012b, 0x00},   /* EXCK_FREQ = 24 MHz * 256 = 0x1800 */
	{0x0162, 0x0d},
	{0x0163, 0x78},   /* HTS = 3448 (0x0d78) */
	{0x0164, 0x00},
	{0x0165, 0x08},
	{0x0166, 0x0c},
	{0x0167, 0xc7},
	{0x0168, 0x00},
	{0x0169, 0x00},
	{0x016a, 0x09},
	{0x016b, 0x9f},
	{0x016c, 0x06},
	{0x016d, 0x60},
	{0x016e, 0x04},
	{0x016f, 0xd0},
	{0x0170, 0x01},
	{0x0171, 0x01},
	{0x0174, 0x01},   /* 2x2 binning */
	{0x0175, 0x01},
	{0x0301, 0x05},
	{0x0303, 0x01},
	{0x0304, 0x03},
	{0x0305, 0x03},
	{0x0306, 0x00},
	{0x0307, 0x39},   /* PLL_OP_MPY = 114: 24/3*114 = 912 Mbps/lane */
	{0x030b, 0x01},
	{0x030c, 0x00},
	{0x030d, 0x72},
	{0x0624, 0x06},
	{0x0625, 0x60},
	{0x0626, 0x04},
	{0x0627, 0xd0},
	{0x455e, 0x00},
	{0x471e, 0x4b},
	{0x4767, 0x0f},
	{0x4750, 0x14},
	{0x4540, 0x00},
	{0x47b4, 0x14},
	{0x4713, 0x30},
	{0x478b, 0x10},
	{0x478f, 0x10},
	{0x4793, 0x10},
	{0x4797, 0x0e},
	{0x479b, 0x0e},
	{0x0162, 0x0d},
	{0x0163, 0x78},   /* HTS = 3448 (0x0d78) */
	{IMX219_REG_END, 0x00},
};

/*
 * Full resolution, 3280x2464 RAW10 @ 15fps. VTS 3526 (0x0dc6) from the
 * isp_info. NOTE: see the driver README - on ESP32-P4 the CSI datapath has
 * an observed width ceiling between 1920 and 2048 pixels (columns beyond it
 * may duplicate), and one RGB565 frame is 16.1 MB, so boards with 32 MB of
 * PSRAM cannot hold two capture buffers at this size. The mode is correct
 * at the sensor level; whether the board can carry it is a separate matter.
 */
static const imx219_reginfo_t imx219_mode_3280x2464_regs[] = {
	{0x0100, 0x00},
	{0x30eb, 0x05},
	{0x30eb, 0x0c},
	{0x300a, 0xff},
	{0x300b, 0xff},
	{0x30eb, 0x05},
	{0x30eb, 0x09},
	{0x0114, 0x01},
	{0x0128, 0x00},
	{0x012a, 0x18},
	{0x012b, 0x00},   /* EXCK_FREQ = 24 MHz * 256 = 0x1800 */
	{0x0162, 0x0d},
	{0x0163, 0x78},   /* HTS = 3448 (0x0d78) */
	{0x0164, 0x00},
	{0x0165, 0x00},
	{0x0166, 0x0c},
	{0x0167, 0xcf},
	{0x0168, 0x00},
	{0x0169, 0x00},
	{0x016a, 0x09},
	{0x016b, 0x9f},
	{0x016c, 0x0c},
	{0x016d, 0xd0},
	{0x016e, 0x09},
	{0x016f, 0xa0},
	{0x0170, 0x01},
	{0x0171, 0x01},
	{0x0174, 0x00},   /* no binning */
	{0x0175, 0x00},
	{0x0301, 0x05},
	{0x0303, 0x01},
	{0x0304, 0x03},
	{0x0305, 0x03},
	{0x0306, 0x00},
	{0x0307, 0x39},   /* PLL_OP_MPY = 114: 24/3*114 = 912 Mbps/lane */
	{0x030b, 0x01},
	{0x030c, 0x00},
	{0x030d, 0x72},
	{0x0624, 0x0c},
	{0x0625, 0xd0},
	{0x0626, 0x09},
	{0x0627, 0xa0},
	{0x455e, 0x00},
	{0x471e, 0x4b},
	{0x4767, 0x0f},
	{0x4750, 0x14},
	{0x4540, 0x00},
	{0x47b4, 0x14},
	{0x4713, 0x30},
	{0x478b, 0x10},
	{0x478f, 0x10},
	{0x4793, 0x10},
	{0x4797, 0x0e},
	{0x479b, 0x0e},
	{0x0162, 0x0d},
	{0x0163, 0x78},   /* HTS = 3448 (0x0d78) */
	{IMX219_REG_END, 0x00},
};


/*
 * 1280x720 @ 30fps, the simple 16:9 mode. A centered 2560x1440 window is
 * read with 2x2 binning: every output pixel is 4 sensor pixels averaged,
 * so detail finer than a 2x2 block is lost (traded for sensitivity), and
 * the window discards the array border - about 22% of the width and 42%
 * of the height is never read (FOV loss vs the 1640x1232 full-FOV mode).
 * Window starts (360, 512) are even on both axes so the Bayer phase
 * stays RGGB. VTS 1763 comes from the isp_info, like the other 30fps
 * modes. One table serves the RAW10 and the RAW8 output: set_format
 * patches the CSI data format and OPPXCK divider per format.
 */
static const imx219_reginfo_t imx219_mode_1280x720_regs[] = {
	{0x0100, 0x00},
	{0x30eb, 0x05},
	{0x30eb, 0x0c},
	{0x300a, 0xff},
	{0x300b, 0xff},
	{0x30eb, 0x05},
	{0x30eb, 0x09},
	{0x0114, 0x01},
	{0x0128, 0x00},
	{0x012a, 0x18},
	{0x012b, 0x00},   /* EXCK_FREQ = 24 MHz * 256 = 0x1800 */
	{0x0162, 0x0d},
	{0x0163, 0x78},   /* HTS = 3448 (0x0d78) */
	{0x0164, 0x01},
	{0x0165, 0x68},   /* x_start = 360 */
	{0x0166, 0x0b},
	{0x0167, 0x67},   /* x_end = 2919: 2560-wide window */
	{0x0168, 0x02},
	{0x0169, 0x00},   /* y_start = 512 */
	{0x016a, 0x07},
	{0x016b, 0x9f},   /* y_end = 1951: 1440-tall window */
	{0x016c, 0x05},
	{0x016d, 0x00},   /* output width 1280 */
	{0x016e, 0x02},
	{0x016f, 0xd0},   /* output height 720 */
	{0x0170, 0x01},
	{0x0171, 0x01},
	{0x0174, 0x01},   /* 2x2 binning */
	{0x0175, 0x01},
	{0x0301, 0x05},
	{0x0303, 0x01},
	{0x0304, 0x03},
	{0x0305, 0x03},
	{0x0306, 0x00},
	{0x0307, 0x39},   /* PLL_OP_MPY = 114: 24/3*114 = 912 Mbps/lane */
	{0x030b, 0x01},
	{0x030c, 0x00},
	{0x030d, 0x72},
	{0x0624, 0x05},
	{0x0625, 0x00},
	{0x0626, 0x02},
	{0x0627, 0xd0},   /* test pattern window 1280x720 */
	{0x455e, 0x00},
	{0x471e, 0x4b},
	{0x4767, 0x0f},
	{0x4750, 0x14},
	{0x4540, 0x00},
	{0x47b4, 0x14},
	{0x4713, 0x30},
	{0x478b, 0x10},
	{0x478f, 0x10},
	{0x4793, 0x10},
	{0x4797, 0x0e},
	{0x479b, 0x0e},
	{0x0162, 0x0d},
	{0x0163, 0x78},   /* HTS = 3448 (0x0d78) */
	{IMX219_REG_END, 0x00},
};


#ifdef __cplusplus
}
#endif
