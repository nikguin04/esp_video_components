/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

#include "esp_cam_sensor.h"
#include "esp_cam_sensor_detect.h"
#include "imx219_settings.h"
#include "imx219.h"

typedef struct {
    uint32_t exposure_val;
    uint32_t exposure_max;
    uint32_t gain_index;
    uint8_t  hmirror;   /*!< cached 0x0172 bit 0 */
    uint8_t  vflip;     /*!< cached 0x0172 bit 1 */
    /*
     * Per-device shadow of the selected format. The static format table is
     * const and shared between devices; the shadow exists so bayer_type can
     * follow the flip state at runtime.
     */
    esp_cam_sensor_format_t   format;
    esp_cam_sensor_isp_info_t isp_info;
} imx219_para_t;

struct imx219_cam {
    imx219_para_t imx219_para;
};

#ifndef portTICK_RATE_MS
#define portTICK_RATE_MS portTICK_PERIOD_MS
#endif
#define delay_ms(ms)  vTaskDelay((ms > portTICK_PERIOD_MS ? ms/ portTICK_PERIOD_MS : 1))

/*
 * V4L2_CID_EXPOSURE_ABSOLUTE works in 100 us units and esp_video passes the
 * value straight through to the sensor driver, so this driver converts
 * to/from sensor lines (one line is IMX219_TLINE_NS nanoseconds) itself,
 * the same way the other sensors in this component do.
 */
#define IMX219_EXP_LINES_TO_V4L2(lines)  ((uint32_t)(((uint64_t)(lines) * IMX219_TLINE_NS + 50000) / 100000))
#define IMX219_EXP_V4L2_TO_LINES(v)     ((uint32_t)(((uint64_t)(v) * 100000 + IMX219_TLINE_NS / 2) / IMX219_TLINE_NS))

static const char *TAG = "imx219";

/* Compile-time guard: the Kconfig default index must exist in the table. */
#if CONFIG_CAMERA_IMX219_MIPI_IF_FORMAT_INDEX_DEFAULT >= 10
#error "CAMERA_IMX219_MIPI_IF_FORMAT_INDEX_DEFAULT is out of range - see imx219_format_info[]"
#endif

static const uint32_t imx219_gain_val_map[] = {
    1000, 1032, 1067, 1103, 1143, 1185, 1231, 1280, 1333, 1391,
    1455, 1524, 1600, 1684, 1778, 1882, 2000, 2133, 2286, 2462,
    2667, 2909, 3200, 3556, 4000, 4571, 5333, 6400, 8000, 10667,
};

static const uint8_t imx219_gain_reg_map[] = {
    0x00, 0x08, 0x10, 0x18, 0x20, 0x28, 0x30, 0x38, 0x40, 0x48,
    0x50, 0x58, 0x60, 0x68, 0x70, 0x78, 0x80, 0x88, 0x90, 0x98,
    0xa0, 0xa8, 0xb0, 0xb8, 0xc0, 0xc8, 0xd0, 0xd8, 0xe0, 0xe8,
};

/*
 * Output modes, ordered by index:
 *   0: 1920x1080 30fps - cropped unbinned readout, narrowest FOV
 *   1: 1640x1232 30fps - 2x2 binned, full FOV
 *   2: 1632x1232 30fps - the binned mode with 8 columns trimmed so the
 *      width is a whole number of 16-pixel H.264 macroblocks
 *   3: 3280x2464 15fps - full 8MP readout
 *   4: 1632x1232 15fps - the binned macroblock-safe mode with VTS 3526,
 *      the low-light mode: the exposure ceiling doubles to ~66 ms at
 *      the cost of the frame rate. Same register table as index 2 -
 *      only the VTS (from isp_info) differs.
 *   5: 1280x720 30fps - 2x2 binned 16:9 center window (the simple mode)
 *   6-9: the RAW8 twins of modes 5, 0, 2 and 3. Same register
 *      tables - set_format programs the CSI data format 0x0808 and
 *      OPPXCK_DIV 8, and the sensor compresses 10 bits to the top 8
 *      on the wire. Readout timing is unchanged, so the RAW8 entries
 *      share their RAW10 twin's isp_info.
 * There is NO RAW8 twin of the 1640x1232 mode. Measured on ESP32-P4:
 *      RAW8 captures garble at width 1640 (rows horizontally shifted,
 *      the CSI eventually stalls) while RAW8 works at 1280/1632/1920
 *      and RAW10 works at 1640 - the P4 ISP input path rejects that
 *      line geometry somehow, and the full-FOV binned width is fixed
 *      at 1640 by the 3280-wide array, so no register change can
 *      align it. The 1632 RAW8 twin (8 columns trimmed) is the
 *      closest working full-FOV RAW8 mode.
 * Modes 1-3 are register-identical to the reference implementation
 * (mushBrainDave/esp32-p4-imx-camera). All crop windows start on even
 * coordinates, so every mode is RGGB at default orientation.
 */
enum {
    IMX219_FMT_1920x1080_RAW10_30FPS = 0,
    IMX219_FMT_1640x1232_RAW10_30FPS,
    IMX219_FMT_1632x1232_RAW10_30FPS,
    IMX219_FMT_3280x2464_RAW10_15FPS,
    IMX219_FMT_1632x1232_RAW10_15FPS,
    IMX219_FMT_1280x720_RAW10_30FPS,
    IMX219_FMT_1280x720_RAW8_30FPS,
    IMX219_FMT_1920x1080_RAW8_30FPS,
    IMX219_FMT_1632x1232_RAW8_30FPS,
    IMX219_FMT_3280x2464_RAW8_15FPS,
};

#define IMX219_EXP_DEFAULT  0x0640
#define IMX219_GAIN_DEFAULT 13

static const esp_cam_sensor_isp_info_t imx219_isp_info[] = {
    [IMX219_FMT_1920x1080_RAW10_30FPS] = {
        .isp_v1_info = {
            .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
            .pclk = IMX219_PIXEL_RATE,
            .vts = IMX219_VTS_30FPS,
            .hts = IMX219_HTS,
            .tline_ns = IMX219_TLINE_NS,
            /*
             * Fallback brightness for the frames before AE converges (and for
             * builds without the ISP pipeline controller): 0x0640 lines
             * (~30 ms at 18.904 us/line) at 1.68x analog gain - gain menu
             * index 13, register code 0x68 = 104, i.e. 256/(256-104).
             */
            .exp_def = IMX219_EXP_DEFAULT,
            .gain_def = IMX219_GAIN_DEFAULT,
            .bayer_type = ESP_CAM_SENSOR_BAYER_RGGB,
        }
    },
    [IMX219_FMT_1640x1232_RAW10_30FPS] = {
        .isp_v1_info = {
            .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
            .pclk = IMX219_PIXEL_RATE,
            .vts = IMX219_VTS_30FPS,
            .hts = IMX219_HTS,
            .tline_ns = IMX219_TLINE_NS,
            .exp_def = IMX219_EXP_DEFAULT,
            .gain_def = IMX219_GAIN_DEFAULT,
            .bayer_type = ESP_CAM_SENSOR_BAYER_RGGB,
        }
    },
    [IMX219_FMT_1632x1232_RAW10_30FPS] = {
        .isp_v1_info = {
            .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
            .pclk = IMX219_PIXEL_RATE,
            .vts = IMX219_VTS_30FPS,
            .hts = IMX219_HTS,
            .tline_ns = IMX219_TLINE_NS,
            .exp_def = IMX219_EXP_DEFAULT,
            .gain_def = IMX219_GAIN_DEFAULT,
            .bayer_type = ESP_CAM_SENSOR_BAYER_RGGB,
        }
    },
    [IMX219_FMT_3280x2464_RAW10_15FPS] = {
        .isp_v1_info = {
            .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
            .pclk = IMX219_PIXEL_RATE,
            .vts = IMX219_VTS_15FPS,
            .hts = IMX219_HTS,
            .tline_ns = IMX219_TLINE_NS,
            .exp_def = IMX219_EXP_DEFAULT,
            .gain_def = IMX219_GAIN_DEFAULT,
            .bayer_type = ESP_CAM_SENSOR_BAYER_RGGB,
        }
    },
    [IMX219_FMT_1632x1232_RAW10_15FPS] = {
        .isp_v1_info = {
            .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
            .pclk = IMX219_PIXEL_RATE,
            .vts = IMX219_VTS_15FPS,
            .hts = IMX219_HTS,
            .tline_ns = IMX219_TLINE_NS,
            .exp_def = IMX219_EXP_DEFAULT,
            .gain_def = IMX219_GAIN_DEFAULT,
            .bayer_type = ESP_CAM_SENSOR_BAYER_RGGB,
        }
    },
    [IMX219_FMT_1280x720_RAW10_30FPS] = {
        .isp_v1_info = {
            .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
            .pclk = IMX219_PIXEL_RATE,
            .vts = IMX219_VTS_30FPS,
            .hts = IMX219_HTS,
            .tline_ns = IMX219_TLINE_NS,
            .exp_def = IMX219_EXP_DEFAULT,
            .gain_def = IMX219_GAIN_DEFAULT,
            .bayer_type = ESP_CAM_SENSOR_BAYER_RGGB,
        }
    },
};

static const esp_cam_sensor_format_t imx219_format_info[] = {
    [IMX219_FMT_1920x1080_RAW10_30FPS] = {
        .name = "MIPI_2lane_24Minput_RAW10_1920x1080_30fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW10,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 1920,
        .height = 1080,
        .regs = imx219_input_24M_MIPI_2lane_raw10_1920x1080_30fps,
        .regs_size = ARRAY_SIZE(imx219_input_24M_MIPI_2lane_raw10_1920x1080_30fps),
        .fps = 30,
        .isp_info = &imx219_isp_info[IMX219_FMT_1920x1080_RAW10_30FPS],
        .mipi_info = {
            .mipi_clk = IMX219_MIPI_BIT_RATE_HZ,
            .lane_num = 2,
            .line_sync_en = false,
        },
        .reserved = NULL,
    },
    [IMX219_FMT_1640x1232_RAW10_30FPS] = {
        .name = "MIPI_2lane_24Minput_RAW10_1640x1232_30fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW10,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 1640,
        .height = 1232,
        .regs = imx219_mode_1640x1232_regs,
        .regs_size = ARRAY_SIZE(imx219_mode_1640x1232_regs),
        .fps = 30,
        .isp_info = &imx219_isp_info[IMX219_FMT_1640x1232_RAW10_30FPS],
        .mipi_info = {
            .mipi_clk = IMX219_MIPI_BIT_RATE_HZ,
            .lane_num = 2,
            .line_sync_en = false,
        },
        .reserved = NULL,
    },
    [IMX219_FMT_1632x1232_RAW10_30FPS] = {
        .name = "MIPI_2lane_24Minput_RAW10_1632x1232_30fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW10,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 1632,
        .height = 1232,
        .regs = imx219_mode_1632x1232_regs,
        .regs_size = ARRAY_SIZE(imx219_mode_1632x1232_regs),
        .fps = 30,
        .isp_info = &imx219_isp_info[IMX219_FMT_1632x1232_RAW10_30FPS],
        .mipi_info = {
            .mipi_clk = IMX219_MIPI_BIT_RATE_HZ,
            .lane_num = 2,
            .line_sync_en = false,
        },
        .reserved = NULL,
    },
    [IMX219_FMT_3280x2464_RAW10_15FPS] = {
        .name = "MIPI_2lane_24Minput_RAW10_3280x2464_15fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW10,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 3280,
        .height = 2464,
        .regs = imx219_mode_3280x2464_regs,
        .regs_size = ARRAY_SIZE(imx219_mode_3280x2464_regs),
        .fps = 15,
        .isp_info = &imx219_isp_info[IMX219_FMT_3280x2464_RAW10_15FPS],
        .mipi_info = {
            .mipi_clk = IMX219_MIPI_BIT_RATE_HZ,
            .lane_num = 2,
            .line_sync_en = false,
        },
        .reserved = NULL,
    },
    [IMX219_FMT_1632x1232_RAW10_15FPS] = {
        /* Same register table as the 30fps variant: the frame length comes
         * from the isp_info, so only the VTS differs (3526 vs 1763). */
        .name = "MIPI_2lane_24Minput_RAW10_1632x1232_15fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW10,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 1632,
        .height = 1232,
        .regs = imx219_mode_1632x1232_regs,
        .regs_size = ARRAY_SIZE(imx219_mode_1632x1232_regs),
        .fps = 15,
        .isp_info = &imx219_isp_info[IMX219_FMT_1632x1232_RAW10_15FPS],
        .mipi_info = {
            .mipi_clk = IMX219_MIPI_BIT_RATE_HZ,
            .lane_num = 2,
            .line_sync_en = false,
        },
        .reserved = NULL,
    },
    [IMX219_FMT_1280x720_RAW10_30FPS] = {
        .name = "MIPI_2lane_24Minput_RAW10_1280x720_30fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW10,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 1280,
        .height = 720,
        .regs = imx219_mode_1280x720_regs,
        .regs_size = ARRAY_SIZE(imx219_mode_1280x720_regs),
        .fps = 30,
        .isp_info = &imx219_isp_info[IMX219_FMT_1280x720_RAW10_30FPS],
        .mipi_info = {
            .mipi_clk = IMX219_MIPI_BIT_RATE_HZ,
            .lane_num = 2,
            .line_sync_en = false,
        },
        .reserved = NULL,
    },
    /*
     * The RAW8 twins: same register tables as their RAW10 counterparts -
     * set_format programs the CSI data format 0x0808 and OPPXCK_DIV 8
     * from the .format field, and the sensor compresses 10 bits to the
     * top 8 on the wire. The readout (PLL1) domain is untouched, so the
     * line/frame timing and the exposure math are identical and each
     * twin reuses its RAW10 counterpart's isp_info.
     */
    [IMX219_FMT_1280x720_RAW8_30FPS] = {
        .name = "MIPI_2lane_24Minput_RAW8_1280x720_30fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW8,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 1280,
        .height = 720,
        .regs = imx219_mode_1280x720_regs,
        .regs_size = ARRAY_SIZE(imx219_mode_1280x720_regs),
        .fps = 30,
        .isp_info = &imx219_isp_info[IMX219_FMT_1280x720_RAW10_30FPS],
        .mipi_info = {
            .mipi_clk = IMX219_MIPI_BIT_RATE_HZ,
            .lane_num = 2,
            .line_sync_en = false,
        },
        .reserved = NULL,
    },
    [IMX219_FMT_1920x1080_RAW8_30FPS] = {
        .name = "MIPI_2lane_24Minput_RAW8_1920x1080_30fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW8,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 1920,
        .height = 1080,
        .regs = imx219_input_24M_MIPI_2lane_raw10_1920x1080_30fps,
        .regs_size = ARRAY_SIZE(imx219_input_24M_MIPI_2lane_raw10_1920x1080_30fps),
        .fps = 30,
        .isp_info = &imx219_isp_info[IMX219_FMT_1920x1080_RAW10_30FPS],
        .mipi_info = {
            .mipi_clk = IMX219_MIPI_BIT_RATE_HZ,
            .lane_num = 2,
            .line_sync_en = false,
        },
        .reserved = NULL,
    },
    /*
     * No RAW8 twin for the 1640x1232 mode - see the mode list comment
     * above: measured on ESP32-P4, RAW8 garbles at width 1640 and the
     * full-FOV binned width cannot be changed. The 1632 RAW8 twin is
     * the closest working full-FOV RAW8 mode.
     */
    [IMX219_FMT_1632x1232_RAW8_30FPS] = {
        .name = "MIPI_2lane_24Minput_RAW8_1632x1232_30fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW8,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 1632,
        .height = 1232,
        .regs = imx219_mode_1632x1232_regs,
        .regs_size = ARRAY_SIZE(imx219_mode_1632x1232_regs),
        .fps = 30,
        .isp_info = &imx219_isp_info[IMX219_FMT_1632x1232_RAW10_30FPS],
        .mipi_info = {
            .mipi_clk = IMX219_MIPI_BIT_RATE_HZ,
            .lane_num = 2,
            .line_sync_en = false,
        },
        .reserved = NULL,
    },
    [IMX219_FMT_3280x2464_RAW8_15FPS] = {
        .name = "MIPI_2lane_24Minput_RAW8_3280x2464_15fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW8,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 3280,
        .height = 2464,
        .regs = imx219_mode_3280x2464_regs,
        .regs_size = ARRAY_SIZE(imx219_mode_3280x2464_regs),
        .fps = 15,
        .isp_info = &imx219_isp_info[IMX219_FMT_3280x2464_RAW10_15FPS],
        .mipi_info = {
            .mipi_clk = IMX219_MIPI_BIT_RATE_HZ,
            .lane_num = 2,
            .line_sync_en = false,
        },
        .reserved = NULL,
    },
};

/*
 * Base CFA phase and the flip rotation table.
 *
 * The Sony documentation (and the Linux driver) puts the IMX219 CFA at
 * RGGB, and the flip rotations follow from that. Measured empirically on
 * THIS module: the sensor's synthetic test pattern - generated after the
 * color filters, following the documented position map - demosaics
 * correctly as RGGB, but real light does not: a red object in front of
 * the lens renders blue with the RGGB phase and red with the BGGR phase.
 * This module's physical color filter array is the BGGR variant (seen on
 * clone modules), so CAMERA_IMX219_CFA_BGGR starts the table from BGGR.
 *
 * Note: with CAMERA_IMX219_CFA_BGGR the synthetic test pattern's red and
 * blue bars render swapped - the pattern is injected at the documented
 * positions and inherits the phase correction. Real colors are what
 * count; trust the lens, not the bars, when the option is set.
 */
#if CONFIG_CAMERA_IMX219_CFA_BGGR
static const esp_cam_sensor_bayer_pattern_t imx219_bayer_by_flip[4] = {
    [0] = ESP_CAM_SENSOR_BAYER_BGGR,    /* no flip  */
    [1] = ESP_CAM_SENSOR_BAYER_GBRG,    /* h mirror */
    [2] = ESP_CAM_SENSOR_BAYER_GRBG,    /* v flip   */
    [3] = ESP_CAM_SENSOR_BAYER_RGGB,    /* both     */
};
#else
static const esp_cam_sensor_bayer_pattern_t imx219_bayer_by_flip[4] = {
    [0] = ESP_CAM_SENSOR_BAYER_RGGB,    /* no flip  */
    [1] = ESP_CAM_SENSOR_BAYER_GRBG,    /* h mirror */
    [2] = ESP_CAM_SENSOR_BAYER_GBRG,    /* v flip   */
    [3] = ESP_CAM_SENSOR_BAYER_BGGR,    /* both     */
};
#endif

static esp_err_t imx219_read(esp_sccb_io_handle_t sccb_handle, uint16_t reg, uint8_t *read_buf)
{
    return esp_sccb_transmit_receive_reg_a16v8(sccb_handle, reg, read_buf);
}

static esp_err_t imx219_write(esp_sccb_io_handle_t sccb_handle, uint16_t reg, uint8_t data)
{
    return esp_sccb_transmit_reg_a16v8(sccb_handle, reg, data);
}

static esp_err_t imx219_write_array(esp_sccb_io_handle_t sccb_handle, const imx219_reginfo_t *regarray)
{
    int i = 0;
    esp_err_t ret = ESP_OK;
    while ((ret == ESP_OK) && regarray[i].reg != IMX219_REG_END) {
        if (regarray[i].reg != IMX219_REG_DELAY) {
            ret = imx219_write(sccb_handle, regarray[i].reg, regarray[i].val);
        } else {
            delay_ms(regarray[i].val);
        }
        i++;
    }
    ESP_LOGD(TAG, "count=%d", i);
    return ret;
}

static esp_err_t imx219_set_reg_bits(esp_sccb_io_handle_t sccb_handle, uint16_t reg, uint8_t offset, uint8_t length, uint8_t value)
{
    esp_err_t ret = ESP_OK;
    uint8_t reg_data = 0;

    ret = imx219_read(sccb_handle, reg, &reg_data);
    if (ret != ESP_OK) {
        return ret;
    }
    uint8_t mask = ((1 << length) - 1) << offset;
    value = (reg_data & ~mask) | ((value << offset) & mask);
    ret = imx219_write(sccb_handle, reg, value);
    return ret;
}

static esp_err_t imx219_set_test_pattern(esp_cam_sensor_device_t *dev, int enable)
{
    /* 16-bit register pair: select a pattern code, not a toggle bit */
    uint16_t pattern = enable ? IMX219_TEST_PATTERN_COLORBARS : IMX219_TEST_PATTERN_DISABLE;
    esp_err_t ret = imx219_write(dev->sccb_handle, IMX219_REG_TEST_PATTERN_H, (pattern >> 8) & 0xFF);
    if (ret == ESP_OK) {
        ret = imx219_write(dev->sccb_handle, IMX219_REG_TEST_PATTERN_L, pattern & 0xFF);
    }
    return ret;
}

static esp_err_t imx219_hw_reset(esp_cam_sensor_device_t *dev)
{
    if (dev->reset_pin >= 0) {
        gpio_set_level(dev->reset_pin, 0);
        delay_ms(10);
        gpio_set_level(dev->reset_pin, 1);
        delay_ms(10);
    }
    return ESP_OK;
}

static esp_err_t imx219_soft_reset(esp_cam_sensor_device_t *dev)
{
    esp_err_t ret = imx219_set_reg_bits(dev->sccb_handle, IMX219_REG_SW_RESET, 0, 1, 0x01);
    delay_ms(5);
    return ret;
}

static esp_err_t imx219_get_sensor_id(esp_cam_sensor_device_t *dev, esp_cam_sensor_id_t *id)
{
    uint8_t pid_h, pid_l;
    esp_err_t ret = imx219_read(dev->sccb_handle, IMX219_REG_SENSOR_ID, &pid_h);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "read sensor id high failed");

    ret = imx219_read(dev->sccb_handle, IMX219_REG_SENSOR_ID + 1, &pid_l);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "read sensor id low failed");

    uint16_t pid = (pid_h << 8) | pid_l;
    if (pid) {
        id->pid = pid;
    }
    return ret;
}

static esp_err_t imx219_set_stream(esp_cam_sensor_device_t *dev, int enable)
{
    esp_err_t ret = imx219_write(dev->sccb_handle, IMX219_REG_MODE_SELECT,
                                 enable ? IMX219_MODE_STREAMING : IMX219_MODE_STANDBY);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "failed to set stream");

    dev->stream_status = enable;

    ESP_LOGI(TAG, "Stream=%d (reg 0x0100=0x%02x)", enable, enable ? 0x01 : 0x00);
    return ret;
}

/* Push the cached flip state to the sensor and update the shadowed Bayer
 * phase so the ISP demosaics on the tile the flipped sensor really emits. */
static esp_err_t imx219_apply_orientation(esp_cam_sensor_device_t *dev)
{
    struct imx219_cam *cam_imx219 = (struct imx219_cam *)dev->priv;
    uint8_t regval = 0;

    if (cam_imx219 == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (cam_imx219->imx219_para.hmirror) {
        regval |= IMX219_ORIENTATION_HMIRROR;
    }
    if (cam_imx219->imx219_para.vflip) {
        regval |= IMX219_ORIENTATION_VFLIP;
    }

    esp_err_t ret = imx219_write(dev->sccb_handle, IMX219_REG_ORIENTATION, regval);
    if (ret != ESP_OK) {
        return ret;
    }

    cam_imx219->imx219_para.isp_info.isp_v1_info.bayer_type =
        imx219_bayer_by_flip[(cam_imx219->imx219_para.vflip ? 2 : 0) | (cam_imx219->imx219_para.hmirror ? 1 : 0)];
    return ESP_OK;
}

static esp_err_t imx219_set_orientation(esp_cam_sensor_device_t *dev, int hmirror, int vflip)
{
    struct imx219_cam *cam_imx219 = (struct imx219_cam *)dev->priv;

    if (cam_imx219 == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    cam_imx219->imx219_para.hmirror = hmirror ? 1 : 0;
    cam_imx219->imx219_para.vflip = vflip ? 1 : 0;

    if (dev->stream_status) {
        ESP_LOGW(TAG, "flip changed while streaming: the sensor obeys now, but the ISP keeps the Bayer phase it latched - re-set the sensor format to pick it up");
    }
    return imx219_apply_orientation(dev);
}

static esp_err_t imx219_set_exp_val(esp_cam_sensor_device_t *dev, uint32_t u32_val)
{
    esp_err_t ret;
    struct imx219_cam *cam_imx219 = (struct imx219_cam *)dev->priv;
    uint32_t value_buf = MAX(u32_val, IMX219_EXPOSURE_MIN);
    value_buf = MIN(value_buf, cam_imx219->imx219_para.exposure_max);

    ESP_LOGD(TAG, "set exposure 0x%" PRIx32, value_buf);
    ret = imx219_write(dev->sccb_handle, IMX219_REG_COARSE_INTEG_H, (value_buf >> 8) & 0xFF);
    ret |= imx219_write(dev->sccb_handle, IMX219_REG_COARSE_INTEG_L, value_buf & 0xFF);
    if (ret == ESP_OK) {
        cam_imx219->imx219_para.exposure_val = value_buf;
    }
    return ret;
}

static esp_err_t imx219_set_total_gain_val(esp_cam_sensor_device_t *dev, uint32_t u32_val)
{
    esp_err_t ret;
    struct imx219_cam *cam_imx219 = (struct imx219_cam *)dev->priv;
    u32_val = MIN(u32_val, (uint32_t)(ARRAY_SIZE(imx219_gain_reg_map) - 1));

    ESP_LOGD(TAG, "gain idx %" PRIu32 " reg 0x%02" PRIx8, u32_val, imx219_gain_reg_map[u32_val]);
    ret = imx219_write(dev->sccb_handle, IMX219_REG_GAIN, imx219_gain_reg_map[u32_val]);
    if (ret == ESP_OK) {
        cam_imx219->imx219_para.gain_index = u32_val;
    }
    return ret;
}

static esp_err_t imx219_query_para_desc(esp_cam_sensor_device_t *dev, esp_cam_sensor_param_desc_t *qdesc)
{
    esp_err_t ret = ESP_OK;
    switch (qdesc->id) {
    case ESP_CAM_SENSOR_EXPOSURE_VAL:
        qdesc->type = ESP_CAM_SENSOR_PARAM_TYPE_NUMBER;
        qdesc->number.minimum = IMX219_EXPOSURE_MIN;
        qdesc->number.maximum = dev->cur_format->isp_info->isp_v1_info.vts - IMX219_EXPOSURE_OFFSET;
        qdesc->number.step = IMX219_EXPOSURE_STEP;
        qdesc->default_value = dev->cur_format->isp_info->isp_v1_info.exp_def;
        break;
    case ESP_CAM_SENSOR_EXPOSURE_US:
        /* esp_video maps this to V4L2_CID_EXPOSURE_ABSOLUTE, whose value is
         * in 100 us units. The minimum must be greater than 1. */
        qdesc->type = ESP_CAM_SENSOR_PARAM_TYPE_NUMBER;
        qdesc->number.minimum = MAX((uint32_t)1, IMX219_EXP_LINES_TO_V4L2(IMX219_EXPOSURE_MIN));
        qdesc->number.maximum = IMX219_EXP_LINES_TO_V4L2(dev->cur_format->isp_info->isp_v1_info.vts - IMX219_EXPOSURE_OFFSET);
        qdesc->number.step = 1;
        qdesc->default_value = IMX219_EXP_LINES_TO_V4L2(dev->cur_format->isp_info->isp_v1_info.exp_def);
        break;
    case ESP_CAM_SENSOR_GAIN:
        qdesc->type = ESP_CAM_SENSOR_PARAM_TYPE_ENUMERATION;
        qdesc->enumeration.count = ARRAY_SIZE(imx219_gain_val_map);
        qdesc->enumeration.elements = imx219_gain_val_map;
        qdesc->default_value = dev->cur_format->isp_info->isp_v1_info.gain_def;
        break;
    case ESP_CAM_SENSOR_VFLIP:
    case ESP_CAM_SENSOR_HMIRROR:
        qdesc->type = ESP_CAM_SENSOR_PARAM_TYPE_NUMBER;
        qdesc->number.minimum = 0;
        qdesc->number.maximum = 1;
        qdesc->number.step = 1;
        qdesc->default_value = 0;
        break;
    default: {
        ESP_LOGD(TAG, "id=%"PRIx32" is not supported", qdesc->id);
        ret = ESP_ERR_INVALID_ARG;
        break;
    }
    }
    return ret;
}

static esp_err_t imx219_get_para_value(esp_cam_sensor_device_t *dev, uint32_t id, void *arg, size_t size)
{
    esp_err_t ret = ESP_OK;
    struct imx219_cam *cam_imx219 = (struct imx219_cam *)dev->priv;
    switch (id) {
    case ESP_CAM_SENSOR_EXPOSURE_VAL: {
        *(uint32_t *)arg = cam_imx219->imx219_para.exposure_val;
        break;
    }
    case ESP_CAM_SENSOR_EXPOSURE_US: {
        *(uint32_t *)arg = IMX219_EXP_LINES_TO_V4L2(cam_imx219->imx219_para.exposure_val);
        break;
    }
    case ESP_CAM_SENSOR_GAIN: {
        *(uint32_t *)arg = cam_imx219->imx219_para.gain_index;
        break;
    }
    case ESP_CAM_SENSOR_VFLIP: {
        *(uint32_t *)arg = cam_imx219->imx219_para.vflip;
        break;
    }
    case ESP_CAM_SENSOR_HMIRROR: {
        *(uint32_t *)arg = cam_imx219->imx219_para.hmirror;
        break;
    }
    default: {
        ret = ESP_ERR_NOT_SUPPORTED;
        break;
    }
    }
    return ret;
}

static esp_err_t imx219_set_para_value(esp_cam_sensor_device_t *dev, uint32_t id, const void *arg, size_t size)
{
    esp_err_t ret = ESP_OK;

    switch (id) {
    case ESP_CAM_SENSOR_EXPOSURE_VAL: {
        uint32_t u32_val = *(uint32_t *)arg;
        ret = imx219_set_exp_val(dev, u32_val);
        break;
    }
    case ESP_CAM_SENSOR_GAIN: {
        uint32_t u32_val = *(uint32_t *)arg;
        ret = imx219_set_total_gain_val(dev, u32_val);
        break;
    }
    case ESP_CAM_SENSOR_VFLIP: {
        struct imx219_cam *cam_imx219 = (struct imx219_cam *)dev->priv;
        ret = imx219_set_orientation(dev, cam_imx219 ? cam_imx219->imx219_para.hmirror : 0, *(int *)arg);
        break;
    }
    case ESP_CAM_SENSOR_HMIRROR: {
        struct imx219_cam *cam_imx219 = (struct imx219_cam *)dev->priv;
        ret = imx219_set_orientation(dev, *(int *)arg, cam_imx219 ? cam_imx219->imx219_para.vflip : 0);
        break;
    }
    case ESP_CAM_SENSOR_EXPOSURE_US: {
        /* Value arrives in V4L2 100 us units, not raw microseconds. */
        uint32_t lines = IMX219_EXP_V4L2_TO_LINES(*(const uint32_t *)arg);
        ret = imx219_set_exp_val(dev, lines);
        break;
    }
    case ESP_CAM_SENSOR_GROUP_EXP_GAIN: {
        /* Exposure and gain applied together so a frame never lands with one
         * updated and the other not. */
        const esp_cam_sensor_gh_exp_gain_t *gh = (const esp_cam_sensor_gh_exp_gain_t *)arg;
        uint32_t lines;
        if (gh->exposure_val != 0) {
            lines = gh->exposure_val;
        } else if (gh->exposure_us != 0) {
            lines = (uint32_t)(((uint64_t)gh->exposure_us * 1000) / IMX219_TLINE_NS);
        } else {
            ret = ESP_ERR_INVALID_ARG;
            break;
        }
        ret = imx219_set_exp_val(dev, lines);
        if (ret == ESP_OK) {
            ret = imx219_set_total_gain_val(dev, gh->gain_index);
        }
        break;
    }
    default: {
        ESP_LOGE(TAG, "set id=%" PRIx32 " is not supported", id);
        ret = ESP_ERR_INVALID_ARG;
        break;
    }
    }

    return ret;
}

static esp_err_t imx219_query_support_formats(esp_cam_sensor_device_t *dev, esp_cam_sensor_format_array_t *formats)
{
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, formats);

    formats->count = ARRAY_SIZE(imx219_format_info);
    formats->format_array = &imx219_format_info[0];
    return ESP_OK;
}

static esp_err_t imx219_query_support_capability(esp_cam_sensor_device_t *dev, esp_cam_sensor_capability_t *sensor_cap)
{
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, sensor_cap);

    sensor_cap->fmt_raw = 1;
    return ESP_OK;
}

/*
 * Point dev->cur_format at a per-device shadow of `format` instead of into
 * imx219_format_info[], so imx219_apply_orientation() has a bayer_type it is
 * allowed to write. The static table stays the menu: entries handed out by
 * query_support_formats() are still what callers pass back in here.
 */
static esp_err_t imx219_select_format(esp_cam_sensor_device_t *dev, const esp_cam_sensor_format_t *format)
{
    struct imx219_cam *cam_imx219 = (struct imx219_cam *)dev->priv;

    if (cam_imx219 == NULL) {
        dev->cur_format = format;
        return ESP_ERR_INVALID_STATE;
    }

    cam_imx219->imx219_para.format = *format;
    if (format->isp_info) {
        /*
         * memcpy, not assignment: the version member of isp_v1_info is const,
         * which makes the whole union non-assignable. Skipped when the source
         * already is the shadow: memcpy may not overlap.
         */
        if (format->isp_info != &cam_imx219->imx219_para.isp_info) {
            memcpy(&cam_imx219->imx219_para.isp_info, format->isp_info, sizeof(cam_imx219->imx219_para.isp_info));
        }
        cam_imx219->imx219_para.format.isp_info = &cam_imx219->imx219_para.isp_info;
    }
    dev->cur_format = &cam_imx219->imx219_para.format;
    return ESP_OK;
}

static esp_err_t imx219_set_format(esp_cam_sensor_device_t *dev, const esp_cam_sensor_format_t *format)
{
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);

    struct imx219_cam *cam_imx219 = (struct imx219_cam *)dev->priv;
    esp_err_t ret = ESP_OK;

    if (format == NULL) {
        if (dev->sensor_port == ESP_CAM_SENSOR_MIPI_CSI) {
            format = &imx219_format_info[CONFIG_CAMERA_IMX219_MIPI_IF_FORMAT_INDEX_DEFAULT];
        } else {
            ESP_LOGE(TAG, "Not support DVP port");
            return ESP_ERR_INVALID_ARG;
        }
    }

    ESP_LOGI(TAG, "set_format: %s (%dx%d)", format->name, format->width, format->height);

    ret = imx219_write_array(dev->sccb_handle, imx219_mipi_reset_regs);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write reset regs failed");

    ret = imx219_write_array(dev->sccb_handle, (const imx219_reginfo_t *)format->regs);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write fmt regs failed");

    /*
     * CSI data format is a 16-bit big-endian register pair (0x018c/0x018d):
     * RAW10 = 0x0a0a, RAW8 = 0x0808. The OP pixel clock divider must match
     * the format or the MIPI transmitter timing is wrong.
     */
    uint8_t csi_format = IMX219_CSI_DATA_FORMAT_RAW10;
    uint8_t oppxck_div = IMX219_OPPXCK_DIV_RAW10;
    if (format->format == ESP_CAM_SENSOR_PIXFORMAT_RAW8) {
        csi_format = IMX219_CSI_DATA_FORMAT_RAW8;
        oppxck_div = IMX219_OPPXCK_DIV_RAW8;
    }
    ret = imx219_write(dev->sccb_handle, IMX219_REG_CSI_DATA_FORMAT_H, csi_format);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write CSI data format high failed");
    ret = imx219_write(dev->sccb_handle, IMX219_REG_CSI_DATA_FORMAT_L, csi_format);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write CSI data format low failed");
    ret = imx219_write(dev->sccb_handle, IMX219_REG_OPPXCK_DIV, oppxck_div);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write OPPXCK div failed");
    ESP_LOGI(TAG, "CSI data format=0x%02x%02x (RAW%d), OPPXCK_DIV=%d",
             csi_format, csi_format, (csi_format == IMX219_CSI_DATA_FORMAT_RAW10) ? 10 : 8, oppxck_div);

    uint16_t vts = format->isp_info->isp_v1_info.vts;
    ret = imx219_write(dev->sccb_handle, IMX219_REG_FRAME_LENGTH_H, (vts >> 8) & 0xFF);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write VTS high failed");
    ret = imx219_write(dev->sccb_handle, IMX219_REG_FRAME_LENGTH_L, vts & 0xFF);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write VTS low failed");
    ESP_LOGI(TAG, "VTS=0x%04X (%d lines), HTS=0x%04X (%d), pclk=%d",
             vts, vts, format->isp_info->isp_v1_info.hts,
             format->isp_info->isp_v1_info.hts, format->isp_info->isp_v1_info.pclk);

    /* Shadow the format before anything derives from cur_format - the
     * exposure ceiling below comes from the shadowed VTS. */
    ret = imx219_select_format(dev, format);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "no device state to shadow the format into");

    /* Re-apply flip state: the software reset above cleared the orientation
     * register, and rebuilding the shadow reset the Bayer phase. */
    ret = imx219_apply_orientation(dev);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "apply orientation failed");

    uint32_t exp_def = format->isp_info->isp_v1_info.exp_def;
    ret = imx219_write(dev->sccb_handle, IMX219_REG_COARSE_INTEG_H, (exp_def >> 8) & 0xFF);
    ret |= imx219_write(dev->sccb_handle, IMX219_REG_COARSE_INTEG_L, exp_def & 0xFF);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write default exposure failed");

    uint32_t gain_idx = format->isp_info->isp_v1_info.gain_def;
    ret = imx219_write(dev->sccb_handle, IMX219_REG_GAIN, imx219_gain_reg_map[gain_idx]);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write default gain failed");

    ESP_LOGI(TAG, "Exposure=0x%04" PRIx32 " lines, Gain=idx %" PRIu32 " (reg 0x%02x)",
             exp_def, gain_idx, imx219_gain_reg_map[gain_idx]);

    cam_imx219->imx219_para.exposure_val = exp_def;
    cam_imx219->imx219_para.gain_index = gain_idx;
    cam_imx219->imx219_para.exposure_max = vts - IMX219_EXPOSURE_OFFSET;

    return ret;
}

static esp_err_t imx219_get_format(esp_cam_sensor_device_t *dev, esp_cam_sensor_format_t *format)
{
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, format);

    esp_err_t ret = ESP_FAIL;

    if (dev->cur_format != NULL) {
        memcpy(format, dev->cur_format, sizeof(esp_cam_sensor_format_t));
        ret = ESP_OK;
    }
    return ret;
}

static esp_err_t imx219_priv_ioctl(esp_cam_sensor_device_t *dev, uint32_t cmd, void *arg)
{
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);

    esp_err_t ret = ESP_FAIL;
    uint8_t regval;
    esp_cam_sensor_reg_val_t *sensor_reg;
    switch (cmd) {
    case ESP_CAM_SENSOR_IOC_HW_RESET:
        ret = imx219_hw_reset(dev);
        break;
    case ESP_CAM_SENSOR_IOC_SW_RESET:
        ret = imx219_soft_reset(dev);
        break;
    case ESP_CAM_SENSOR_IOC_S_REG:
        sensor_reg = (esp_cam_sensor_reg_val_t *)arg;
        ret = imx219_write(dev->sccb_handle, sensor_reg->regaddr, sensor_reg->value);
        break;
    case ESP_CAM_SENSOR_IOC_S_STREAM:
        ret = imx219_set_stream(dev, *(int *)arg);
        break;
    case ESP_CAM_SENSOR_IOC_S_TEST_PATTERN:
        ret = imx219_set_test_pattern(dev, *(int *)arg);
        break;
    case ESP_CAM_SENSOR_IOC_G_REG:
        sensor_reg = (esp_cam_sensor_reg_val_t *)arg;
        ret = imx219_read(dev->sccb_handle, sensor_reg->regaddr, &regval);
        if (ret == ESP_OK) {
            sensor_reg->value = regval;
        }
        break;
    case ESP_CAM_SENSOR_IOC_G_CHIP_ID:
        ret = imx219_get_sensor_id(dev, arg);
        break;
    default:
        ret = ESP_ERR_INVALID_ARG;
        break;
    }
    return ret;
}

static esp_err_t imx219_power_on(esp_cam_sensor_device_t *dev)
{
    esp_err_t ret = ESP_OK;

    if (dev->pwdn_pin >= 0) {
        gpio_config_t conf = { 0 };
        conf.pin_bit_mask = 1LL << dev->pwdn_pin;
        conf.mode = GPIO_MODE_OUTPUT;
        ret = gpio_config(&conf);
        ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "pwdn pin config failed");

        gpio_set_level(dev->pwdn_pin, 1);
        delay_ms(10);
        gpio_set_level(dev->pwdn_pin, 0);
        delay_ms(10);
    }

    if (dev->reset_pin >= 0) {
        gpio_config_t conf = { 0 };
        conf.pin_bit_mask = 1LL << dev->reset_pin;
        conf.mode = GPIO_MODE_OUTPUT;
        ret = gpio_config(&conf);
        ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "reset pin config failed");

        gpio_set_level(dev->reset_pin, 0);
        delay_ms(10);
        gpio_set_level(dev->reset_pin, 1);
        delay_ms(10);
    }

    /*
     * The Linux driver pulses the sensor through one streaming -> standby
     * cycle right after power-up: the IMX219 does not enter the LP-11 idle
     * state after a cold power-up until it has been through streaming at
     * least once, and the CSI receiver needs LP-11 to lock.
     */
    imx219_write(dev->sccb_handle, IMX219_REG_MODE_SELECT, IMX219_MODE_STREAMING);
    delay_ms(1);
    imx219_write(dev->sccb_handle, IMX219_REG_MODE_SELECT, IMX219_MODE_STANDBY);
    delay_ms(1);

    return ret;
}

static esp_err_t imx219_power_off(esp_cam_sensor_device_t *dev)
{
    if (dev->pwdn_pin >= 0) {
        gpio_set_level(dev->pwdn_pin, 0);
        delay_ms(10);
        gpio_set_level(dev->pwdn_pin, 1);
        delay_ms(10);
    }

    if (dev->reset_pin >= 0) {
        gpio_set_level(dev->reset_pin, 1);
        delay_ms(10);
        gpio_set_level(dev->reset_pin, 0);
        delay_ms(10);
    }

    return ESP_OK;
}

static esp_err_t imx219_delete(esp_cam_sensor_device_t *dev)
{
    ESP_LOGD(TAG, "del imx219 (%p)", dev);
    if (dev) {
        if (dev->priv) {
            free(dev->priv);
            dev->priv = NULL;
        }
        free(dev);
        dev = NULL;
    }

    return ESP_OK;
}

static const esp_cam_sensor_ops_t imx219_ops = {
    .query_para_desc = imx219_query_para_desc,
    .get_para_value = imx219_get_para_value,
    .set_para_value = imx219_set_para_value,
    .query_support_formats = imx219_query_support_formats,
    .query_support_capability = imx219_query_support_capability,
    .set_format = imx219_set_format,
    .get_format = imx219_get_format,
    .priv_ioctl = imx219_priv_ioctl,
    .del = imx219_delete
};

esp_cam_sensor_device_t *imx219_detect(esp_cam_sensor_config_t *config)
{
    esp_cam_sensor_device_t *dev = NULL;
    struct imx219_cam *cam_imx219;

    if (config == NULL) {
        return NULL;
    }

    dev = calloc(1, sizeof(esp_cam_sensor_device_t));
    if (dev == NULL) {
        ESP_LOGE(TAG, "No memory for camera");
        return NULL;
    }

    cam_imx219 = heap_caps_calloc(1, sizeof(struct imx219_cam), MALLOC_CAP_DEFAULT);
    if (!cam_imx219) {
        ESP_LOGE(TAG, "failed to calloc cam");
        free(dev);
        return NULL;
    }

    dev->name = (char *)IMX219_SENSOR_NAME;
    dev->sccb_handle = config->sccb_handle;
    dev->xclk_pin = config->xclk_pin;
    dev->reset_pin = config->reset_pin;
    dev->pwdn_pin = config->pwdn_pin;
    dev->sensor_port = config->sensor_port;
    dev->ops = &imx219_ops;

    dev->priv = cam_imx219;

    if (config->sensor_port == ESP_CAM_SENSOR_MIPI_CSI) {
        /* Shadow the default mode immediately: esp_video reads bayer_type
         * out of cur_format at device open, before any set_format call. */
        imx219_select_format(dev, &imx219_format_info[CONFIG_CAMERA_IMX219_MIPI_IF_FORMAT_INDEX_DEFAULT]);
    } else {
        ESP_LOGE(TAG, "Not support DVP port");
        goto err_free_handler;
    }

    cam_imx219->imx219_para.exposure_val = dev->cur_format->isp_info->isp_v1_info.exp_def;
    cam_imx219->imx219_para.gain_index = dev->cur_format->isp_info->isp_v1_info.gain_def;
    cam_imx219->imx219_para.exposure_max = dev->cur_format->isp_info->isp_v1_info.vts - IMX219_EXPOSURE_OFFSET;

    if (imx219_power_on(dev) != ESP_OK) {
        ESP_LOGE(TAG, "Camera power on failed");
        goto err_free_handler;
    }

    if (imx219_get_sensor_id(dev, &dev->id) != ESP_OK) {
        ESP_LOGE(TAG, "Get sensor ID failed");
        goto err_free_handler;
    } else if (dev->id.pid != IMX219_PID) {
        ESP_LOGE(TAG, "Camera sensor is not IMX219, PID=0x%x", dev->id.pid);
        goto err_free_handler;
    }
    ESP_LOGI(TAG, "Detected Camera sensor PID=0x%x", dev->id.pid);

    return dev;

err_free_handler:
    imx219_power_off(dev);
    if (dev->priv) {
        free(dev->priv);
    }
    free(dev);

    return NULL;
}

#if CONFIG_CAMERA_IMX219_AUTO_DETECT_MIPI_INTERFACE_SENSOR
ESP_CAM_SENSOR_DETECT_FN(imx219_detect, ESP_CAM_SENSOR_MIPI_CSI, IMX219_SCCB_ADDR)
{
    ((esp_cam_sensor_config_t *)config)->sensor_port = ESP_CAM_SENSOR_MIPI_CSI;
    return imx219_detect(config);
}
#endif
