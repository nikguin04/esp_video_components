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
#define IMX219_REG_TEST_PATTERN     0x0600
#define IMX219_REG_CSI_DATA_FORMAT  0x018c
#define IMX219_CSI_DATA_FORMAT_RAW8  0x0a
#define IMX219_CSI_DATA_FORMAT_RAW10 0x0b

#define IMX219_MODE_STREAMING       0x01
#define IMX219_MODE_STANDBY         0x00

#define IMX219_EXPOSURE_MIN         4
#define IMX219_EXPOSURE_STEP        1
#define IMX219_EXP_MAX_OFFSET       25

#ifdef __cplusplus
}
#endif
