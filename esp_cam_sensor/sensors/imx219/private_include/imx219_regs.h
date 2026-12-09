/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * IMX219 register definitions.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#define IMX219_REG_END              0xffff
#define IMX219_REG_DELAY            0xeeee

#define IMX219_REG_SENSOR_ID        0x0000
#define IMX219_REG_MODE_SELECT      0x0100
#define IMX219_REG_SW_RESET         0x0103
#define IMX219_REG_CSI_LANE_MODE    0x0114
#define IMX219_REG_GAIN             0x0157
#define IMX219_REG_COARSE_INTEG_H   0x015a
#define IMX219_REG_COARSE_INTEG_L   0x015b
#define IMX219_REG_FRAME_LENGTH_H   0x0160
#define IMX219_REG_FRAME_LENGTH_L   0x0161
#define IMX219_REG_LINE_LENGTH_H    0x0162
#define IMX219_REG_LINE_LENGTH_L    0x0163
#define IMX219_REG_ORIENTATION      0x0172
#define IMX219_ORIENTATION_HMIRROR   0x01    /*!< bit 0: horizontal mirror */
#define IMX219_ORIENTATION_VFLIP     0x02    /*!< bit 1: vertical flip      */

/*
 * CSI data format is a 16-bit big-endian register pair:
 * RAW10 = 0x0a0a, RAW8 = 0x0808.
 */
#define IMX219_REG_CSI_DATA_FORMAT_H 0x018c
#define IMX219_REG_CSI_DATA_FORMAT_L 0x018d
#define IMX219_CSI_DATA_FORMAT_RAW8  0x08
#define IMX219_CSI_DATA_FORMAT_RAW10 0x0a

/* OP pixel clock divider - must match the output data format */
#define IMX219_REG_OPPXCK_DIV       0x0309
#define IMX219_OPPXCK_DIV_RAW8      8
#define IMX219_OPPXCK_DIV_RAW10     10

/* Test pattern is a 16-bit register pair, not a single toggle bit */
#define IMX219_REG_TEST_PATTERN_H   0x0600
#define IMX219_REG_TEST_PATTERN_L   0x0601
#define IMX219_TEST_PATTERN_DISABLE   0x0000
#define IMX219_TEST_PATTERN_COLORBARS 0x0002

#define IMX219_MODE_STREAMING       0x01
#define IMX219_MODE_STANDBY         0x00

#define IMX219_EXPOSURE_MIN         4
#define IMX219_EXPOSURE_STEP        1
#define IMX219_EXP_MAX_OFFSET       25

/* One line time: HTS 3448 pixels at the 182.4 MHz pixel rate = 18904 ns */
#define IMX219_TLINE_NS             18904

#ifdef __cplusplus
}
#endif
