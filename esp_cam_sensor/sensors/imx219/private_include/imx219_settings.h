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

// TODO: NONE OF THESE ARE EDITED YET
#define BIT(nr)                                    (1UL << (nr))
//#define IMX219_IDI_CLOCK_RATE_1920x1080_30FPS      (81666700ULL)
//#define IMX219_MIPI_CSI_LINE_RATE_1920x1080_30FPS  (IMX219_IDI_CLOCK_RATE_1920x1080_30FPS * 5)

// #define PIX_PER_SEC (1920*1080*30)
// #define TOTAL_BITRATE (PIX_PER_SEC*10)
// #define LANES 2
// #define PER_LANE_BITRATE TOTAL_BITRATE/LANES
// #define MIPI_BYTE_CLOCK PER_LANE_BITRATE/8

// #define IMX219_MIPI_CSI_LINE_RATE_1920x1080_30FPS   MIPI_BYTE_CLOCK //old: 114000000ULL
#define IMX219_MIPI_CSI_LINE_RATE_1920x1080_30FPS	456000000

// #define IMX219_MIPI_CTRL00_CLOCK_LANE_GATE         BIT(5)
// #define IMX219_MIPI_CTRL00_LINE_SYNC_ENABLE        BIT(4)
// #define IMX219_MIPI_CTRL00_BUS_IDLE                BIT(2)
// #define IMX219_MIPI_CTRL00_CLOCK_LANE_DISABLE      BIT(0)


// Not used anymore - initialization is done in proper sequence
static const imx219_reginfo_t imx219_mipi_reset_regs[] = {
    {0x0100, 0x00},         // Stream OFF (s24M_MIPI_2laneensor goes to standby, CSI -> LP-11)
    {0x0103, 0x01},         // Software reset
    {IMX219_REG_DELAY, 10}, // Delay 10 ms
    {IMX219_REG_END, 0x00},
};

static const imx219_reginfo_t imx219_input_24M_MIPI_2lane_raw8_1920x1080_30fps[] = {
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
	{0x012b, 0x00},
	{0x0162, 0x0d},
	{0x0163, 0x78},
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
	{0x0307, 0x39},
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
	{0x0163, 0x78},
	{IMX219_REG_END, 0x00},
};

// static const imx219_reginfo_t imx219_input_24M_MIPI_2lane_raw10_3280x2464_15fps[] = {
// 	{0x0100, 0x00},     // Mode Select: Standby
// 	{0x30eb, 0x0c},     // Access sequence for manufacturer specific regs
// 	{0x30eb, 0x05},
// 	{0x300a, 0xff},
// 	{0x300b, 0xff},
// 	{0x30eb, 0x05},
// 	{0x30eb, 0x09},
// 	{0x0114, 0x01},     // CSI_LANE_MODE: 2-lane
// 	{0x0128, 0x00},     // DPHY_CTRL: auto mode
// 	{0x012a, 0x18},     // EXCK_FREQ[15:8]  = 0x18 (24MHz)
// 	{0x012b, 0x00},     // EXCK_FREQ[7:0]   = 0x00
// 	{0x0164, 0x00},     // X_ADD_STA_A[11:8] = 0x00
// 	{0x0165, 0x00},     // X_ADD_STA_A[7:0]  = 0x00
// 	{0x0166, 0x0c},     // X_ADD_END_A[11:8] = 0x0c
// 	{0x0167, 0xcf},     // X_ADD_END_A[7:0]  = 0xcf (3279)
// 	{0x0168, 0x00},     // Y_ADD_STA_A[11:8] = 0x00
// 	{0x0169, 0x00},     // Y_ADD_STA_A[7:0]  = 0x00
// 	{0x016a, 0x09},     // Y_ADD_END_A[11:8] = 0x09
// 	{0x016b, 0x9f},     // Y_ADD_END_A[7:0]  = 0x9f (2463)
// 	{0x016c, 0x0c},     // X_OUTPUT_SIZE[11:8] = 0x0c
// 	{0x016d, 0xd0},     // X_OUTPUT_SIZE[7:0]  = 0xd0 (3280)
// 	{0x016e, 0x09},     // Y_OUTPUT_SIZE[11:8] = 0x09
// 	{0x016f, 0xa0},     // Y_OUTPUT_SIZE[7:0]  = 0xa0 (2464)
// 	{0x0170, 0x01},     // X_ODD_INC = 1
// 	{0x0171, 0x01},     // Y_ODD_INC = 1
// 	{0x0301, 0x05},     // VTPXCK_DIV = 5
// 	{0x0303, 0x01},     // VTSYCK_DIV = 1
// 	{0x0304, 0x03},     // PREPLLCK_VT_DIV = 3
// 	{0x0305, 0x03},     // PREPLLCK_OP_DIV = 3
// 	{0x0306, 0x00},     // PLL_VT_MPY[10:8] = 0
// 	{0x0307, 0x39},     // PLL_VT_MPY[7:0] = 57
// 	{0x030b, 0x01},     // OPSYCK_DIV = 1
// 	{0x030c, 0x00},     // PLL_OP_MPY[10:8] = 0
// 	{0x030d, 0x72},     // PLL_OP_MPY[7:0] = 114
// 	{0x0624, 0x0c},     // FIFO_READ_START[11:8] = 0x0c
// 	{0x0625, 0xd0},     // FIFO_READ_START[7:0]  = 0xd0
// 	{0x0626, 0x09},     // FIFO_READ_END[11:8] = 0x09
// 	{0x0627, 0xa0},     // FIFO_READ_END[7:0]  = 0xa0
// 	{0x455e, 0x00},     // Manufacturer specific
// 	{0x471e, 0x4b},
// 	{0x4767, 0x0f},
// 	{0x4750, 0x14},
// 	{0x4540, 0x00},
// 	{0x47b4, 0x14},
// 	{0x4713, 0x30},
// 	{0x478b, 0x10},
// 	{0x478f, 0x10},
// 	{0x4793, 0x10},
// 	{0x4797, 0x0e},
// 	{0x479b, 0x0e},
// 	{0x0160, 0x0d},     // FRM_LENGTH_A[15:8] (VTS) = 0x0d
// 	{0x0161, 0xc6},     // FRM_LENGTH_A[7:0] (VTS)  = 0xc6 (3526 lines for 15fps)
// 	{0x0162, 0x0d},     // LINE_LENGTH_A[15:8] (HTS) = 0x0d
// 	{0x0163, 0x78},     // LINE_LENGTH_A[7:0] (HTS)  = 0x78 (3448 pixels)
// 	{IMX219_REG_END, 0x00},  // End marker
// };


// Format
#define MEDIA_BUS_FMT_SGRBG10_1X10 0x300a
#define MEDIA_BUS_FMT_SRGGB10_1X10 0x300f
#define MEDIA_BUS_FMT_SGBRG10_1X10 0x300e
#define MEDIA_BUS_FMT_SBGGR10_1X10 0x3007
#define MEDIA_BUS_FMT_SRGGB8_1X8 0x3014
#define MEDIA_BUS_FMT_SGRBG8_1X8 0x3002
#define MEDIA_BUS_FMT_SGBRG8_1X8 0x3013
#define MEDIA_BUS_FMT_SBGGR8_1X8 0x3001
static const uint32_t codes[] = {
	// https://docs.kernel.org/userspace-api/media/v4l/subdev-formats.html
	MEDIA_BUS_FMT_SRGGB10_1X10,
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SGBRG10_1X10,
	MEDIA_BUS_FMT_SBGGR10_1X10,

	MEDIA_BUS_FMT_SRGGB8_1X8,
	MEDIA_BUS_FMT_SGRBG8_1X8,
	MEDIA_BUS_FMT_SGBRG8_1X8,
	MEDIA_BUS_FMT_SBGGR8_1X8,
};
static const imx219_reginfo_t raw8_framefmt_regs[] = {
	{0x018c, 0x08},  // CSI_DATA_FORMAT_A[15:8] = 0x08 (RAW8)
	{0x018d, 0x08},  // CSI_DATA_FORMAT_A[7:0]  = 0x08
	{0x0309, 0x08},  // OPPXCK_DIV = 8
	{IMX219_REG_END, 0x00},
};

static const imx219_reginfo_t raw10_framefmt_regs[] = {
	{0x018c, 0x0a},  // CSI_DATA_FORMAT_A[15:8] = 0x0a (RAW10)
	{0x018d, 0x0a},  // CSI_DATA_FORMAT_A[7:0]  = 0x0a
	{0x0309, 0x0a},  // OPPXCK_DIV = 10
	{IMX219_REG_END, 0x00},
};

// Binning
#define IMX219_REG_BINNING_MODE		0x0174
#define IMX219_BINNING_NONE		0x0000
#define IMX219_BINNING_2X2		0x0101
#define IMX219_BINNING_2X2_ANALOG	0x0303


#ifdef __cplusplus
}
#endif
