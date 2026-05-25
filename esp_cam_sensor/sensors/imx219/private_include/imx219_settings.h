/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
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
 * ── IMX219 Clock Tree & Frame Timing ─────────────────────────────
 *
 * The IMX219 has two internal PLLs: a Video Timing (VT) PLL that drives the
 * sensor array readout, and an Output (OP) PLL that drives the MIPI CSI-2
 * serializer.  All values below are for the Raspberry Pi 1920×1080@30fps
 * mode, adapted from the mainline Linux driver.
 *
 *   Input clock: xclk = 24 000 000 Hz  (IMX219_XCLK_FREQ)
 *
 * ── VT PLL (Video Timing) ────────────────────────────────────────
 *
 *   Registers:
 *     0x0306:0x0307  PLL_VT_MPY     = 57     (multiplier)
 *     0x0304         PREPLLCK_VT_DIV = 3      (pre-divider)
 *     0x0301         VTPXCK_DIV      = 5      (post-divider)
 *     0x0303         VTSYCK_DIV      = 1      (sync divider)
 *
 *   VCO_VT  = xclk × PLL_VT_MPY / PREPLLCK_VT_DIV
 *           = 24 MHz × 57 / 3
 *           = 456 MHz
 *
 *   VTPXCK  = VCO_VT / (VTPXCK_DIV × VTSYCK_DIV)
 *           = 456 MHz / (5 × 1)
 *           = 91.2 MHz
 *
 *   The sensor outputs 2 pixels per VTPXCK cycle in all-pixel (non-binned)
 *   mode, therefore the effective pixel clock is:
 *
 *     pixel_rate = 2 × VTPXCK = 2 × 91.2 MHz = 182.4 MHz
 *
 *   (Matches IMX219_PIXEL_RATE = 182400000 in the Linux driver)
 *
 * ── OP PLL (Output / MIPI) ───────────────────────────────────────
 *
 *   Registers:
 *     0x030c:0x030d  PLL_OP_MPY      = 114    (multiplier)
 *     0x0305         PREPLLCK_OP_DIV  = 3      (pre-divider)
 *     0x030b         OPSYCK_DIV       = 1      (output divider)
 *     0x0309         OPPXCK_DIV       = 8 / 10 (per pixel depth)
 *
 *   VCO_OP  = xclk × PLL_OP_MPY / PREPLLCK_OP_DIV
 *           = 24 MHz × 114 / 3
 *           = 912 MHz
 *
 *   The MIPI clock lane frequency (from datasheet §7-2) is half the OP VCO:
 *
 *     MIPI clock lane = VCO_OP / 2 = 912 MHz / 2 = 456 MHz
 *
 *   (Matches IMX219_DEFAULT_LINK_FREQ = 456000000 in the Linux driver,
 *    which is the V4L2 "link frequency" = clock lane frequency.)
 *
 *   Each MIPI data lane operates in HS DDR (Double Data Rate) mode,
 *   transmitting 2 bits per clock cycle.  The per-lane data rate is:
 *
 *     data rate per lane = 2 × clock lane = 2 × 456 MHz = 912 Mbps
 *
 *   This 912 Mbps value is what the ESP32 CSI framework expects in the
 *   `.mipi_clk` field — it's the per-lane data rate, NOT the clock
 *   lane frequency (despite the misleading "clock Lane" in the doc).
 *
 *   For 2 MIPI lanes, the total serial bit rate is:
 *
 *     total bit rate = 2 lanes × 912 Mbps = 1824 Mbps
 *
 *   The pixel data rate for 1920×1080 RAW8 @ 30 fps:
 *     1920 × 1080 × 30 × 8 bits/pixel = 497.66 Mbps
 *   which is well within the 1824 Mbps bus capacity.
 *
 * ── Frame Timing for 1920×1080 @ 30 fps ──────────────────────────
 *
 *   HTS (LINE_LENGTH_A,  0x0162:0x0163) = 3448  (0x0D78)
 *     HTS = active_width + h_blank = 1920 + 1528 = 3448
 *
 *   VTS (FRM_LENGTH_A,   0x0160:0x0161) = 1763  (0x06E3)
 *
 *     VTS = pixel_rate / (HTS × target_fps)
 *         = 182,400,000 / (3448 × 30)
 *         = 182,400,000 / 103,440
 *         = 1763.33… → truncate to 1763 (= 0x06E3)
 *
 *     VTS = active_height + v_blank = 1080 + 683 = 1763
 *
 *   Frame period = VTS × HTS / pixel_rate
 *                = 1763 × 3448 / 182,400,000
 *                = 6,078,824 / 182,400,000
 *                ≈ 33.33 ms  →  30.0 fps  ✓
 *
 *   Maximum exposure = VTS - 4 = 1763 - 4 = 1759 lines
 *
 * ── Cropping for 1920×1080 (mode_1920_1080 from Linux driver) ────
 *
 *   X_ADD_STA = 0x02A8 =  680     Y_ADD_STA = 0x02B4 =  692
 *   X_ADD_END = 0x0A27 = 2599     Y_ADD_END = 0x06EB = 1771
 *
 *   The crop window is centered on the full 3280×2464 pixel array:
 *     X range: 680 … 2599 → width = 2599 - 680 + 1 = 1920
 *     Y range: 692 … 1771 → height = 1771 - 692 + 1 = 1080
 *
 *   (Note: the Linux driver reports crop.left=688, crop.top=700, but the
 *   actual register values in mode_1920_1080_regs are as shown above.)
 */

/* ── MIPI CSI-2 lane data rate ──────────────────────────────────── */
/*
 * The ESP32 CSI framework interprets `.mipi_clk` as the per-lane data
 * rate in bits per second (not the clock lane frequency).
 *
 *   MIPI clock lane frequency  = 456 MHz  (VCO_OP / 2 = 912 / 2)
 *   MIPI data rate per lane    = 2 × 456 MHz = 912 Mbps  (DDR)
 *
 * So the `mipi_clk` field must be set to 912,000,000 bps — the DDR
 * data rate per lane, not the 456 MHz clock frequency.
 *
 * The Linux driver's IMX219_DEFAULT_LINK_FREQ = 456 MHz is the V4L2
 * "link frequency" (clock lane frequency).  The ESP32 framework uses
 * "lane bitrate" which is the DDR data rate = 2 × clock freq.
 */
#define IMX219_MIPI_CSI_LANE_DATA_RATE_1920x1080_30FPS  912000000

/* ── Reset sequence (not used — LP-11 init done in imx219_detect) ─ */
static const imx219_reginfo_t imx219_mipi_reset_regs[] = {
    {0x0100, 0x00},         // MODE_SELECT → Standby
    {0x0103, 0x01},         // Software reset
    {IMX219_REG_DELAY, 10}, // 10 ms delay
    {IMX219_REG_END, 0x00},
};

/*
 * ── Register table: 1920×1080 (cropped), RAW8, 30 fps ────────────
 *
 * This is an exact port of `mode_1920_1080_regs` from the Raspberry Pi
 * Linux driver (imx219_linux.c).  The only addition is the explicit
 * VTS/FRM_LENGTH write at 0x0160:0x0161 — the Linux driver sets VTS
 * through a V4L2 VBLANK control handler, but this ESP-IDF driver writes
 * it directly in the register table.
 *
 * The sensor must be in Standby (0x0100=0x00) while registers are written;
 * the first entry ensures this.
 */
static const imx219_reginfo_t imx219_input_24M_MIPI_2lane_raw8_1920x1080_30fps[] = {
    /* ─ Software Reset ─ (matching SC2336 pattern) */
    {0x0103, 0x01},         // Software reset — returns all regs to defaults
    {0x0100, 0x00},         // MODE_SELECT → Standby (CSI lanes → LP-11)

    /* ─ Access sequence for mfr-specific registers ─ */
    {0x30eb, 0x05},
    {0x30eb, 0x0c},
    {0x300a, 0xff},         // mfr-specific
    {0x300b, 0xff},         // mfr-specific
    {0x30eb, 0x05},
    {0x30eb, 0x09},

    /* ─ CSI & DPHY setup ─ */
    {0x0114, 0x01},         // CSI_LANE_MODE: 2-lane
    {0x0128, 0x00},         // DPHY_CTRL: auto timing mode
    {0x012a, 0x18},         // EXCK_FREQ[15:8] = 0x18 — indicates 24 MHz XCLK
    {0x012b, 0x00},         // EXCK_FREQ[7:0]  = 0x00

    /* ─ Frame Timing ────────────────────────────────── */
    /*
     * HTS = LINE_LENGTH_A (0x0162:0x0163) = 3448
     *   Written twice (early + late) as the Linux driver does — the
     *   intermediate cropping-register writes require HTS to be set
     *   first for proper internal timing calculation.
     */
    {0x0162, 0x0d},         // HTS[15:8]
    {0x0163, 0x78},         // HTS[7:0]  →  0x0D78 = 3448

    /*
     * VTS = FRM_LENGTH_A (0x0160:0x0161) = 1763
     *
     *   VTS = pixel_rate / (HTS × fps)
     *       = 182,400,000 / (3448 × 30)
     *       = 1763.33… → 1763 = 0x06E3
     */
    {0x0160, 0x06},         // VTS[15:8]
    {0x0161, 0xe3},         // VTS[7:0]  →  0x06E3 = 1763

    /* ─ Cropping (centered 1920×1080 window on 3280×2464 array) ─ */
    {0x0164, 0x02},         // X_ADD_STA_A[11:8] = 0x02
    {0x0165, 0xa8},         // X_ADD_STA_A[7:0]  = 0xA8 → start X = 680
    {0x0166, 0x0a},         // X_ADD_END_A[11:8] = 0x0A
    {0x0167, 0x27},         // X_ADD_END_A[7:0]  = 0x27 → end X   = 2599
    {0x0168, 0x02},         // Y_ADD_STA_A[11:8] = 0x02
    {0x0169, 0xb4},         // Y_ADD_STA_A[7:0]  = 0xB4 → start Y = 692
    {0x016a, 0x06},         // Y_ADD_END_A[11:8] = 0x06
    {0x016b, 0xeb},         // Y_ADD_END_A[7:0]  = 0xEB → end Y   = 1771

    /* ─ Output size ─ */
    {0x016c, 0x07},         // X_OUTPUT_SIZE[11:8] = 0x07
    {0x016d, 0x80},         // X_OUTPUT_SIZE[7:0]  = 0x80 → 1920
    {0x016e, 0x04},         // Y_OUTPUT_SIZE[11:8] = 0x04
    {0x016f, 0x38},         // Y_OUTPUT_SIZE[7:0]  = 0x38 → 1080

    /* ─ Subsampling increment ─ */
    {0x0170, 0x01},         // X_ODD_INC = 1
    {0x0171, 0x01},         // Y_ODD_INC = 1

    /* ─ PLL Configuration ───────────────────────────── */
    /*     See clock-tree documentation above.           */
    {0x0301, 0x05},         // VTPXCK_DIV      = 5
    {0x0303, 0x01},         // VTSYCK_DIV      = 1
    {0x0304, 0x03},         // PREPLLCK_VT_DIV = 3
    {0x0305, 0x03},         // PREPLLCK_OP_DIV = 3
    {0x0306, 0x00},         // PLL_VT_MPY[10:8] = 0
    {0x0307, 0x39},         // PLL_VT_MPY[7:0]  = 57  →  total VT multiply = 57
    {0x030b, 0x01},         // OPSYCK_DIV      = 1
    {0x030c, 0x00},         // PLL_OP_MPY[10:8] = 0
    {0x030d, 0x72},         // PLL_OP_MPY[7:0]  = 114 → total OP multiply = 114

    /* ─ Line-length FIFO read window ─ */
    {0x0624, 0x07},         // FIFO_READ_START[11:8] = 0x07
    {0x0625, 0x80},         // FIFO_READ_START[7:0]  = 0x80 → 1920
    {0x0626, 0x04},         // FIFO_READ_END[11:8]   = 0x04
    {0x0627, 0x38},         // FIFO_READ_END[7:0]    = 0x38 → 1080

    /* ─ Manufacturer-specific (from Raspberry Pi firmware) ─ */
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

    /* ─ HTS: written again after internal registers are set ─ */
    {0x0162, 0x0d},         // HTS[15:8] = 0x0D
    {0x0163, 0x78},         // HTS[7:0]  = 0x78 → 0x0D78 = 3448

    {IMX219_REG_END, 0x00},
};

/*
 * ── Register table: 3280×2464 (full res), RAW10, 15 fps ──────────
 *   (commented out — enable when adding full-res format support)
 */
// static const imx219_reginfo_t imx219_input_24M_MIPI_2lane_raw10_3280x2464_15fps[] = {
// 	{0x0100, 0x00},
// 	{0x30eb, 0x0c},
// 	{0x30eb, 0x05},
// 	{0x300a, 0xff},
// 	{0x300b, 0xff},
// 	{0x30eb, 0x05},
// 	{0x30eb, 0x09},
// 	{0x0114, 0x01},
// 	{0x0128, 0x00},
// 	{0x012a, 0x18},
// 	{0x012b, 0x00},
// 	{0x0164, 0x00},
// 	{0x0165, 0x00},
// 	{0x0166, 0x0c},
// 	{0x0167, 0xcf},
// 	{0x0168, 0x00},
// 	{0x0169, 0x00},
// 	{0x016a, 0x09},
// 	{0x016b, 0x9f},
// 	{0x016c, 0x0c},
// 	{0x016d, 0xd0},
// 	{0x016e, 0x09},
// 	{0x016f, 0xa0},
// 	{0x0170, 0x01},
// 	{0x0171, 0x01},
// 	{0x0301, 0x05},
// 	{0x0303, 0x01},
// 	{0x0304, 0x03},
// 	{0x0305, 0x03},
// 	{0x0306, 0x00},
// 	{0x0307, 0x39},
// 	{0x030b, 0x01},
// 	{0x030c, 0x00},
// 	{0x030d, 0x72},
// 	{0x0624, 0x0c},
// 	{0x0625, 0xd0},
// 	{0x0626, 0x09},
// 	{0x0627, 0xa0},
// 	{0x455e, 0x00},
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
//
// 	// VTS for 15 fps: pixel_rate / (HTS × fps)
// 	//   = 182,400,000 / (3448 × 15)
// 	//   = 182,400,000 / 51,720 = 3526.7… → 3526 = 0x0DC6
// 	{0x0160, 0x0d},
// 	{0x0161, 0xc6},
//
// 	{0x0162, 0x0d},
// 	{0x0163, 0x78},
// 	{IMX219_REG_END, 0x00},
// };

/* ── Frame-format register tables ─────────────────────────────────
 *
 * These are written AFTER the main mode register table in
 * imx219_set_framefmt().  They set:
 *   0x018C:0x018D  CSI_DATA_FORMAT_A  — bit depth per pixel
 *   0x0309         OPPXCK_DIV          — OP PLL output pixel clock divider
 *
 * OPPXCK_DIV adjusts the MIPI lane rate based on pixel depth so that
 * the serial bitstream rate stays at ~456 MHz per lane regardless of
 * RAW8 (8-bit) or RAW10 (10-bit) packing.
 */

static const imx219_reginfo_t raw8_framefmt_regs[] = {
    {0x018c, 0x08},         // CSI_DATA_FORMAT = RAW8
    {0x018d, 0x08},
    {0x0309, 0x08},         // OPPXCK_DIV = 8 (8-bit pixels)
    {IMX219_REG_END, 0x00},
};

static const imx219_reginfo_t raw10_framefmt_regs[] = {
    {0x018c, 0x0a},         // CSI_DATA_FORMAT = RAW10
    {0x018d, 0x0a},
    {0x0309, 0x0a},         // OPPXCK_DIV = 10 (10-bit pixels)
    {IMX219_REG_END, 0x00},
};

/* ── Binning ────────────────────────────────────────────────────── */
#define IMX219_REG_BINNING_MODE     0x0174
#define IMX219_BINNING_NONE         0x0000
#define IMX219_BINNING_2X2          0x0101
#define IMX219_BINNING_2X2_ANALOG   0x0303

#ifdef __cplusplus
}
#endif
