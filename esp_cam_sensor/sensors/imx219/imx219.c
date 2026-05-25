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
#include "esp_log.h"

#include "esp_cam_sensor.h"
#include "esp_cam_sensor_detect.h"
#include "imx219_settings.h"
#include "imx219.h"

#define IMX219_IO_MUX_LOCK(mux)
#define IMX219_IO_MUX_UNLOCK(mux)
#define IMX219_ENABLE_OUT_CLOCK(pin,clk)
#define IMX219_DISABLE_OUT_CLOCK(pin)

/*
 * Default manual exposure value (in sensor line units).
 *   0x0640 = 1600 lines.
 *
 *   Maximum exposure = VTS - 4 = 1763 - 4 = 1759 lines.
 *   For 1920×1080@30fps this gives:
 *     exposure_time = 1600 × HTS / pixel_rate
 *                   = 1600 × 3448 / 182,400,000
 *                   ≈ 30.2 ms  (frame period is 33.3 ms)
 */
#define IMX219_EXPOSURE_DEFAULT (0x640)

/*
 * VTS = FRM_LENGTH for 1920×1080 @ 30 fps.
 *
 *   VTS = pixel_rate / (HTS × fps)
 *       = 182,400,000 / (3448 × 30)
 *       = 182,400,000 / 103,440
 *       = 1763.33... → 1763 = 0x06E3
 *
 *   HTS = LINE_LENGTH = 3448 = 0x0D78
 */
#define IMX219_VTS_30FPS_1080P  0x06E3
#define IMX219_PPL_DEFAULT      0x0D78

#ifndef portTICK_RATE_MS
#define portTICK_RATE_MS portTICK_PERIOD_MS
#endif
#define delay_ms(ms)  vTaskDelay((ms > portTICK_PERIOD_MS ? ms/ portTICK_PERIOD_MS : 1))
#define IMX219_SUPPORT_NUM CONFIG_CAMERA_IMX219_MAX_SUPPORT

static const char *TAG = "imx219";

/*
 * ── ISP Info ─────────────────────────────────────────────────────
 *
 * This tells the ESP32 ISP hardware about the sensor's timing so it
 * can correctly process the incoming RAW frames.
 *
 *   pclk  = 182.4 MHz  (2 pixels per VTPXCK cycle; see clock-tree
 *                        documentation in imx219_settings.h)
 *
 *   hts   = 3448  (total pixels per line: 1920 active + 1528 blanking)
 *   vts   = 1763  (total lines per frame: 1080 active + 683 blanking)
 *
 *   tline_ns  = one line time in nanoseconds
 *             = hts / pclk × 1e9
 *             = 3448 / 182,400,000 × 1,000,000,000
 *             = 18907 ns
 *
 *   exp_def   = default exposure = 1600 lines (0x0640)
 *
 *   Frame period verification:
 *     frame_time = hts × vts / pclk
 *                = 3448 × 1763 / 182,400,000
 *                = 6,078,824 / 182,400,000
 *                ≈ 0.03333 s  → 30.0 fps  ✓
 *
 *   Bayer pattern: RGGB (confirmed by IMX219 datasheet for this
 *   cropping window; the Linux driver uses MEDIA_BUS_FMT_SRGGB10_1X10
 *   as default.)
 */
static const esp_cam_sensor_isp_info_t imx219_isp_info[] = {
    {
        .isp_v1_info = {
            .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
            .pclk = 182400000,
            .vts = IMX219_VTS_30FPS_1080P,
            .hts = IMX219_PPL_DEFAULT,
            .tline_ns = 18907,
            .exp_def = 0x0640,
            .gain_def = 0,
            .bayer_type = ESP_CAM_SENSOR_BAYER_RGGB,
        }
    }
};

/*
 * ── Supported Formats ────────────────────────────────────────────
 *
 * RAW10 is the Linux driver default and the recommended format for
 * the IMX219.  With RAW10:
 *   per-lane pixel data rate = pclk × 10 bpp / 2 lanes = 912 Mbps
 *   which EXACTLY matches the DDR lane rate (456 MHz × 2 = 912 Mbps).
 *   No LP idle periods are needed between pixels — the MIPI bus and
 *   the pixel data are perfectly synchronized.
 *
 * RAW8 is also supported but uses a slightly lower effective bus
 * utilization (~80%) which can be less robust on some platforms.
 */
static const esp_cam_sensor_format_t imx219_format_info[] = {
    {
        .name = "MIPI_2lane_24Minput_RAW10_1920x1080_30fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW10,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 1920,
        .height = 1080,
        .regs = imx219_input_24M_MIPI_2lane_raw8_1920x1080_30fps,
        .regs_size = ARRAY_SIZE(imx219_input_24M_MIPI_2lane_raw8_1920x1080_30fps),
        .fps = 30,
        .isp_info = &imx219_isp_info[0],
        .mipi_info = {
            /*
             * Per-lane DDR data rate = 912 Mbps.
             *   MIPI clock lane freq = VCO_OP / 2 = 912 MHz / 2 = 456 MHz
             *   DDR data rate per lane = 2 × 456 MHz = 912 Mbps
             *
             * For RAW10, pixel data per lane = pclk × 10 bpp / 2 lanes
             *   = 182.4M × 10 / 2 = 912 Mbps → EXACT match to bus rate.
             *
             * The ESP32 framework expects the DDR lane data rate, not
             * the clock lane frequency (which is what V4L2 uses).
             */
            .mipi_clk = IMX219_MIPI_CSI_LANE_DATA_RATE_1920x1080_30FPS,
            .lane_num = 2,
            .line_sync_en = false,
        },
        .reserved = NULL,
    }
};

static esp_err_t imx219_read(esp_sccb_io_handle_t sccb_handle, uint16_t reg, uint8_t *read_buf)
{
    return esp_sccb_transmit_receive_reg_a16v8(sccb_handle, reg, read_buf);
}

static esp_err_t imx219_write(esp_sccb_io_handle_t sccb_handle, uint16_t reg, uint8_t data)
{
    return esp_sccb_transmit_reg_a16v8(sccb_handle, reg, data);
}

/* write a array of registers */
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
    return imx219_set_reg_bits(dev->sccb_handle, 0x0600, 0, 1, enable ? 0x01 : 0x00);
}

static esp_err_t imx219_hw_reset(esp_cam_sensor_device_t *dev)
{
    if (dev->reset_pin >= 0) {
        gpio_set_level(dev->reset_pin, 0);
        delay_ms(10);
        gpio_set_level(dev->reset_pin, 1);
        delay_ms(10);
    }
    return 0;
}

static esp_err_t imx219_soft_reset(esp_cam_sensor_device_t *dev)
{
    esp_err_t ret = imx219_set_reg_bits(dev->sccb_handle, 0x0103, 0, 1, 0x01);
    delay_ms(5);
    return ret;
}

static esp_err_t imx219_get_sensor_id(esp_cam_sensor_device_t *dev, esp_cam_sensor_id_t *id)
{
    uint8_t pid_h, pid_l;
    esp_err_t ret = imx219_read(dev->sccb_handle, IMX219_REG_SENSOR_ID, &pid_h);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "read lower sensor id failed");

    ret = imx219_read(dev->sccb_handle, IMX219_REG_SENSOR_ID+1, &pid_l);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "read upper sensor id failed");

    uint16_t pid = (pid_h << 8) | pid_l;
    if (pid) {
        id->pid = pid;
    }
    return ret;
}

static int imx219_get_hts(esp_cam_sensor_device_t *dev)
{
    /* read HTS from register settings */
    int hts = 0;
    uint8_t temp1, temp2;

    imx219_read(dev->sccb_handle, 0x0162, &temp1);
    imx219_read(dev->sccb_handle, 0x0163, &temp2);
    hts = (temp1 << 8) + temp2;

    return hts;
}

static int imx219_get_vts(esp_cam_sensor_device_t *dev)
{
    /* read VTS from register settings */
    int vts = 0;
    uint8_t temp1, temp2;

    /* total vertical size[15:8] high byte */
    imx219_read(dev->sccb_handle, 0x0160, &temp1);
    imx219_read(dev->sccb_handle, 0x0161, &temp2);

    vts = (temp1 << 8) + temp2;

    return vts;
}

static esp_err_t imx219_set_stream(esp_cam_sensor_device_t *dev, int enable)
{
    esp_err_t ret;

    ret = imx219_write(dev->sccb_handle, IMX219_REG_SLEEP_MODE, enable ? 0x01 : 0x00);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "failed to set stream");

    if (enable) {
        delay_ms(10);  // Allow sensor to stabilize

        // Verify streaming started
        uint8_t mode;
        imx219_read(dev->sccb_handle, IMX219_REG_SLEEP_MODE, &mode);
        ESP_LOGI(TAG, "Stream mode = 0x%02X", mode);

        uint16_t vts = imx219_get_vts(dev);
        uint16_t hts = imx219_get_hts(dev);
        /*
         * Frame rate = pixel_rate / (HTS × VTS)
         *            = 182,400,000 / (HTS × VTS)
         */
        uint32_t frame_period_ns = (uint32_t)hts * (uint32_t)vts * 1000000000ULL / 182400000;
        ESP_LOGI(TAG, "Frame timing: VTS=%d (0x%04X), HTS=%d (0x%04X) "
                 "→ frame_period=%lu us (%lu.%lu ms)",
                 vts, vts, hts, hts,
                 frame_period_ns / 1000, frame_period_ns / 1000000,
                 (frame_period_ns / 1000) % 1000);
    }

    dev->stream_status = enable;
    ESP_LOGI(TAG, "Streaming %s", enable ? "ENABLED" : "DISABLED");

    return ret;
}

// TODO: Mirror/vflip registers verified against Linux driver
static esp_err_t imx219_set_mirror(esp_cam_sensor_device_t *dev, int enable)
{
    return imx219_set_reg_bits(dev->sccb_handle, 0x0172, 0, 1, enable ? 0x01 : 0x00); 
}

static esp_err_t imx219_set_vflip(esp_cam_sensor_device_t *dev, int enable)
{
    return imx219_set_reg_bits(dev->sccb_handle, 0x0172, 1, 1, enable ? 0x01 : 0x00);
}

/*
 * Set manual exposure time (coarse integration time in lines).
 *
 * Register 0x015A:0x015B = coarse integration time
 *   0x015A → exposure[15:8] (high byte)
 *   0x015B → exposure[7:0]  (low byte)
 *
 * Actual exposure time = coarse_integration_lines × HTS / pixel_rate
 *   e.g. 1600 lines × 3448 / 182,400,000 ≈ 30.2 ms
 *
 * Maximum valid exposure = VTS - 4 = 1759 lines (for VTS = 1763).
 * The sensor needs at least 4 lines of blanking.
 */
static esp_err_t imx219_set_AE_target(esp_cam_sensor_device_t *dev, int target)
{
    esp_err_t ret = ESP_OK;
    uint16_t t = (uint16_t)target;

    ret = imx219_write(dev->sccb_handle, 0x015A, (uint8_t)(t >> 8));
    if (ret != ESP_OK) {
        return ret;
    }
    ret = imx219_write(dev->sccb_handle, 0x015B, (uint8_t)(t & 0xFF));

    return ret;
}


static esp_err_t imx219_query_para_desc(esp_cam_sensor_device_t *dev, esp_cam_sensor_param_desc_t *qdesc)
{
    esp_err_t ret = ESP_OK;
    switch (qdesc->id) {
    case ESP_CAM_SENSOR_VFLIP:
    case ESP_CAM_SENSOR_HMIRROR:
        qdesc->type = ESP_CAM_SENSOR_PARAM_TYPE_NUMBER;
        qdesc->number.minimum = 0;
        qdesc->number.maximum = 1;
        qdesc->number.step = 1;
        qdesc->default_value = 0;
        break;
    case ESP_CAM_SENSOR_EXPOSURE_VAL:
        qdesc->type = ESP_CAM_SENSOR_PARAM_TYPE_NUMBER;
        qdesc->number.minimum = 4;
        /*
         * Maximum exposure = VTS - 4 = 1763 - 4 = 1759 lines.
         *   The sensor requires at least 4 lines of blanking
         *   (IMX219_VBLANK_MIN = 4 in the Linux driver).
         */
        qdesc->number.maximum = IMX219_VTS_30FPS_1080P - 4;
        qdesc->number.step = 1;
        qdesc->default_value = IMX219_EXPOSURE_DEFAULT;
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
    return ESP_ERR_NOT_SUPPORTED;
}

static esp_err_t imx219_set_para_value(esp_cam_sensor_device_t *dev, uint32_t id, const void *arg, size_t size)
{
    esp_err_t ret = ESP_OK;

    switch (id) {
    case ESP_CAM_SENSOR_VFLIP: {
        int *value = (int *)arg;

        ret = imx219_set_vflip(dev, *value);
        break;
    }
    case ESP_CAM_SENSOR_HMIRROR: {
        int *value = (int *)arg;

        ret = imx219_set_mirror(dev, *value);
        break;
    }
    case ESP_CAM_SENSOR_EXPOSURE_VAL: {
        int *value = (int *)arg;

        ret = imx219_set_AE_target(dev, *value);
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

// TODO: two following functions only renamed, not looked at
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

// TODO: get_sysclk and banding-filter not yet ported from OV5647

/*
 * Set the frame format (CSI data type and output clock divider).
 *
 * This must be called AFTER the mode register table because it
 * writes:
 *   0x018C:0x018D — CSI_DATA_FORMAT_A (bits per pixel)
 *   0x0309       — OPPXCK_DIV (OP PLL output pixel clock divider)
 *
 * The OPPXCK_DIV adjusts the serial bit rate so that the MIPI
 * lane rate stays at 456 MHz regardless of RAW8 (8-bit) vs RAW10
 * (10-bit) pixel packing.
 */
static int imx219_set_framefmt(esp_sccb_io_handle_t sccb_handle, const esp_cam_sensor_format_t *format)
{
    esp_err_t ret = ESP_OK;

    // Set binning mode (none for 1920x1080 cropped mode)
    imx219_write(sccb_handle, IMX219_REG_BINNING_MODE, IMX219_BINNING_NONE >> 8);
    imx219_write(sccb_handle, IMX219_REG_BINNING_MODE + 1, IMX219_BINNING_NONE & 0xFF);

    // Set CSI data format and OPPXCK_DIV based on actual pixel format
    switch (format->format) {
    case ESP_CAM_SENSOR_PIXFORMAT_RAW8:
        ret = imx219_write_array(sccb_handle, raw8_framefmt_regs);
        break;
    case ESP_CAM_SENSOR_PIXFORMAT_RAW10:
        ret = imx219_write_array(sccb_handle, raw10_framefmt_regs);
        break;
    default:
        ESP_LOGE(TAG, "Unsupported pixel format: %d", format->format);
        return ESP_FAIL;
    }

    return ret;
}

/*
 * Sensor initialization sequence (matching the Linux driver flow):
 *
 *   1. Write the mode register table (includes PLL, cropping, timing)
 *      The first register is MODE_SELECT=Standby to ensure safe writes.
 *
 *   2. Set the frame format (CSI_DATA_FORMAT + OPPXCK_DIV)
 *      This configures the MIPI output data type (RAW8/RAW10).
 *
 *   3. Set binning mode (none for the 1920×1080 cropped mode)
 *
 *   4. Set default exposure (coarse integration time)
 *
 * NOTE: VTS (FRM_LENGTH at 0x0160:0x0161) is written as part of the
 * register table in step 1.  This is critical — without it the sensor
 * uses an undefined frame length and may produce no output.
 */
static esp_err_t imx219_set_format(esp_cam_sensor_device_t *dev, const esp_cam_sensor_format_t *format)
{
    ESP_LOGI(TAG, "Starting set_format");
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);

    esp_err_t ret = ESP_OK;
    /* Depending on the interface type, an available configuration is automatically loaded.
    You can set the output format of the sensor without using query_format().*/
    if (format == NULL) {
        format = &imx219_format_info[CONFIG_CAMERA_IMX219_MIPI_IF_FORMAT_INDEX_DEFAULT];
        ESP_LOGI(TAG, "Using default format");
    }

    // Write format related regs (this includes standby mode at the start)
    ret = imx219_write_array(dev->sccb_handle, (const imx219_reginfo_t *)format->regs);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write fmt regs failed");

    ret = imx219_set_framefmt(dev->sccb_handle, format);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write framefmt failed");

    ret = imx219_set_AE_target(dev, IMX219_EXPOSURE_DEFAULT);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "set ae target failed");

    dev->cur_format = format;

    ESP_LOGI(TAG, "Format configuration complete");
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

    IMX219_IO_MUX_LOCK(mux);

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
        ESP_LOGW(TAG, "Unknown ioctl cmd: 0x%x", cmd);
        ret = ESP_ERR_INVALID_ARG;
        break;
    }

    IMX219_IO_MUX_UNLOCK(mux);

    return ret;
}

static esp_err_t imx219_power_on(esp_cam_sensor_device_t *dev)
{
    esp_err_t ret = ESP_OK;

    if (dev->xclk_pin >= 0) {
        IMX219_ENABLE_OUT_CLOCK(dev->xclk_pin, dev->xclk_freq_hz);
    }

    if (dev->pwdn_pin >= 0) {
        gpio_config_t conf = { 0 };
        conf.pin_bit_mask = 1LL << dev->pwdn_pin;
        conf.mode = GPIO_MODE_OUTPUT;
        ret = gpio_config(&conf);
        ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "pwdn pin config failed");

        // carefully, logic is inverted compared to reset pin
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

    return ret;
}

static esp_err_t imx219_power_off(esp_cam_sensor_device_t *dev)
{
    esp_err_t ret = ESP_OK;

    if (dev->xclk_pin >= 0) {
        IMX219_DISABLE_OUT_CLOCK(dev->xclk_pin);
    }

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

    return ret;
}

static esp_err_t imx219_delete(esp_cam_sensor_device_t *dev)
{
    ESP_LOGD(TAG, "del imx219 (%p)", dev);
    if (dev) {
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

// We need manage these devices, and maybe need to add it into the private member of esp_device
esp_cam_sensor_device_t *imx219_detect(esp_cam_sensor_config_t *config)
{
    esp_cam_sensor_device_t *dev = NULL;

    if (config == NULL) {
        return NULL;
    }

    dev = calloc(1, sizeof(esp_cam_sensor_device_t));
    if (dev == NULL) {
        ESP_LOGE(TAG, "No memory for camera");
        return NULL;
    }

    dev->name = (char *)IMX219_SENSOR_NAME;
    dev->sccb_handle = config->sccb_handle;
    dev->xclk_pin = config->xclk_pin;
    dev->reset_pin = config->reset_pin;
    dev->pwdn_pin = config->pwdn_pin;
    dev->sensor_port = config->sensor_port;
    dev->ops = &imx219_ops;
    dev->cur_format = &imx219_format_info[CONFIG_CAMERA_IMX219_MIPI_IF_FORMAT_INDEX_DEFAULT];

    // Configure sensor power, clock, and SCCB port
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

    /* Critical: IMX219 doesn't enter LP-11 state upon power up until streaming is started
     * then stopped. This is required for the MIPI CSI receiver to synchronize properly.
     * From Linux driver: "sensor doesn't enter LP-11 state upon power up until and unless
     * streaming is started, so upon power up switch the modes to: streaming -> standby"
     */
    ESP_LOGI(TAG, "Initializing LP-11 state (streaming -> standby)");
    if (imx219_write(dev->sccb_handle, IMX219_REG_SLEEP_MODE, 0x01) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start streaming for LP-11 init");
        goto err_free_handler;
    }
    delay_ms(1);  // Brief delay for sensor to enter streaming

    if (imx219_write(dev->sccb_handle, IMX219_REG_SLEEP_MODE, 0x00) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to return to standby for LP-11 init");
        goto err_free_handler;
    }
    delay_ms(1);  // Brief delay for sensor to enter LP-11
    ESP_LOGI(TAG, "LP-11 state initialized successfully");

    return dev;

err_free_handler:
    imx219_power_off(dev);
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
