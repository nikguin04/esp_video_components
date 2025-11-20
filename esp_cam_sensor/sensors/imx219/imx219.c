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

#define IMX219_AE_TARGET_DEFAULT (0x640)

#ifndef portTICK_RATE_MS
#define portTICK_RATE_MS portTICK_PERIOD_MS
#endif
#define delay_ms(ms)  vTaskDelay((ms > portTICK_PERIOD_MS ? ms/ portTICK_PERIOD_MS : 1))
#define IMX219_SUPPORT_NUM CONFIG_CAMERA_IMX219_MAX_SUPPORT

static const char *TAG = "imx219";

// DONE
static const esp_cam_sensor_isp_info_t imx219_isp_info[] = {
    { // supported_modes
        .isp_v1_info = {
            .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
            .pclk = 182400000, // Same pixel clock for all modes
            .vts = 0x06e3, // VTS for 1080p 30fps
            .hts = 3448, // 3448 Taken from PPL_DEFAULT
            .bayer_type = ESP_CAM_SENSOR_BAYER_RGGB,
        }
    }
};

// DONE
static const esp_cam_sensor_format_t imx219_format_info[] = {
    {
        .name = "MIPI_2lane_24Minput_RAW10_1920x1080_30fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW10,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 1920,
        .height = 1080,
        .regs = imx219_input_24M_MIPI_2lane_raw10_1920x1080_30fps,
        .regs_size = ARRAY_SIZE(imx219_input_24M_MIPI_2lane_raw10_1920x1080_30fps),
        .fps = 30,
        .isp_info = &imx219_isp_info[0],
        .mipi_info = {
            // 9-2 Clock Setting Example in datasheet
            .mipi_clk = IMX219_MIPI_CSI_LINE_RATE_1920x1080_30FPS,
            .lane_num = 2,
            //.line_sync_en = CONFIG_CAMERA_IMX219_CSI_LINESYNC_ENABLE ? true : false, Disabled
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
    //imx219_set_test_pattern(dev, 1);
    // Write mode_select register (0x0100) to enable/disable streaming
    // 0x00 = standby mode, 0x01 = operating mode (streaming)
    ret = imx219_write(dev->sccb_handle, 0x0100, enable ? 0x01 : 0x00);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "failed to set stream");

    // Small delay to ensure sensor state is stable
    if (enable) {
        delay_ms(10);
        uint8_t mode;
        imx219_read(dev->sccb_handle, 0x0100, &mode);
        ESP_LOGI(TAG, "STREAM state after enable = 0x%02X", mode);

        uint16_t vts = imx219_get_vts(dev);
        ESP_LOGI(TAG, "STREAM vts = 0x%04X", vts);
        uint16_t hts = imx219_get_hts(dev);
        ESP_LOGI(TAG, "STREAM hts = 0x%04X", hts);
    }
    

    dev->stream_status = enable;

    ESP_LOGW(TAG, "Stream=%d", enable);
    return ret;
}

// TODO: Double check this
static esp_err_t imx219_set_mirror(esp_cam_sensor_device_t *dev, int enable)
{
    return imx219_set_reg_bits(dev->sccb_handle, 0x0172, 0, 1, enable ? 0x01 : 0x00); 
}

static esp_err_t imx219_set_vflip(esp_cam_sensor_device_t *dev, int enable)
{
    return imx219_set_reg_bits(dev->sccb_handle, 0x0172, 1, 1, enable ? 0x01 : 0x00);
}

static esp_err_t imx219_set_AE_target(esp_cam_sensor_device_t *dev, int target)
{
    esp_err_t ret = ESP_OK;
    /* stable in high */
    // int fast_high, fast_low;
    // int AE_low = target * 23 / 25;  /* 0.92 */
    // int AE_high = target * 27 / 25; /* 1.08 */

    // fast_high = AE_high << 1;
    // if (fast_high > 255) {
    //     fast_high = 255;
    // }

    // fast_low = AE_low >> 1;

    // ret |= ov5647_write(dev->sccb_handle, 0x3a0f, AE_high);
    // ret |= ov5647_write(dev->sccb_handle, 0x3a10, AE_low);
    // ret |= ov5647_write(dev->sccb_handle, 0x3a1b, AE_high);
    // ret |= ov5647_write(dev->sccb_handle, 0x3a1e, AE_low);
    // ret |= ov5647_write(dev->sccb_handle, 0x3a11, fast_high);
    // ret |= ov5647_write(dev->sccb_handle, 0x3a1f, fast_low);
    uint16_t t = (uint16_t)target;
    imx219_write(dev->sccb_handle, 0x015A, (uint8_t)(t>>8)); // write high then low
    imx219_write(dev->sccb_handle, 0x015B, (uint8_t)t);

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
        qdesc->number.maximum = 65535;
        qdesc->number.step = 1;
        qdesc->default_value = IMX219_AE_TARGET_DEFAULT;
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

// static int ov5647_get_sysclk(esp_cam_sensor_device_t *dev)
// {
//     /* calculate sysclk */
//     int xvclk = dev->cur_format->xclk / 10000;
//     int sysclk = 0;
//     uint8_t temp1, temp2;
//     int pre_div02x, div_cnt7b, sdiv0, pll_rdiv, bit_div2x, sclk_div, VCO;
//     const int pre_div02x_map[] = {2, 2, 4, 6, 8, 3, 12, 5, 16, 2, 2, 2, 2, 2, 2, 2};
//     const int sdiv0_map[] = {16, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
//     const int pll_rdiv_map[] = {1, 2};
//     const int bit_div2x_map[] = {2, 2, 2, 2, 2, 2, 2, 2, 4, 2, 5, 2, 2, 2, 2, 2};
//     const int sclk_div_map[] = {1, 2, 4, 1};

//     ov5647_read(dev->sccb_handle, 0x3037, &temp1);
//     temp2 = temp1 & 0x0f;
//     pre_div02x = pre_div02x_map[temp2];
//     temp2 = (temp1 >> 4) & 0x01;
//     pll_rdiv = pll_rdiv_map[temp2];
//     ov5647_read(dev->sccb_handle, 0x3036, &temp1);

//     div_cnt7b = temp1;

//     VCO = xvclk * 2 / pre_div02x * div_cnt7b;
//     ov5647_read(dev->sccb_handle, 0x3035, &temp1);
//     temp2 = temp1 >> 4;
//     sdiv0 = sdiv0_map[temp2];
//     ov5647_read(dev->sccb_handle, 0x3034, &temp1);
//     temp2 = temp1 & 0x0f;
//     bit_div2x = bit_div2x_map[temp2];
//     ov5647_read(dev->sccb_handle, 0x3106, &temp1);
//     temp2 = (temp1 >> 2) & 0x03;
//     sclk_div = sclk_div_map[temp2];
//     sysclk = VCO * 2 / sdiv0 / pll_rdiv / bit_div2x / sclk_div;
//     return sysclk;
// }



// static int ov5647_get_light_freq(esp_cam_sensor_device_t *dev)
// {
//     /* get banding filter value */
//     uint8_t temp, temp1;
//     int light_freq = 0;

//     ov5647_read(dev->sccb_handle, 0x3c01, &temp);

//     if (temp & 0x80) {
//         /* manual */
//         ov5647_read(dev->sccb_handle, 0x3c00, &temp1);
//         if (temp1 & 0x04) {
//             /* 50Hz */
//             light_freq = 50;
//         } else {
//             /* 60Hz */
//             light_freq = 60;
//         }
//     } else {
//         /* auto */
//         ov5647_read(dev->sccb_handle, 0x3c0c, &temp1);
//         if (temp1 & 0x01) {
//             /* 50Hz */
//             light_freq = 50;
//         } else {
//             light_freq = 60;
//         }
//     }
//     return light_freq;
// }

// static esp_err_t ov5647_set_bandingfilter(esp_cam_sensor_device_t *dev)
// {
//     esp_err_t ret;
//     int prev_sysclk, prev_VTS, prev_HTS;
//     int band_step60, max_band60, band_step50, max_band50;

//     /* read preview PCLK */
//     prev_sysclk = ov5647_get_sysclk(dev); // UNIMPLEMENTED!!
//     /* read preview HTS */
//     prev_HTS = ov5647_get_hts(dev);

//     /* read preview VTS */
//     prev_VTS = ov5647_get_vts(dev);

//     /* calculate banding filter */
//     /* 60Hz */
//     band_step60 = prev_sysclk * 100 / prev_HTS * 100 / 120;
//     ret = ov5647_write(dev->sccb_handle, 0x3a0a, (uint8_t)(band_step60 >> 8));
//     ret |= ov5647_write(dev->sccb_handle, 0x3a0b, (uint8_t)(band_step60 & 0xff));

//     max_band60 = (int)((prev_VTS - 4) / band_step60);
//     ret |= ov5647_write(dev->sccb_handle, 0x3a0d, (uint8_t)max_band60);

//     /* 50Hz */
//     band_step50 = prev_sysclk * 100 / prev_HTS;
//     ret |= ov5647_write(dev->sccb_handle, 0x3a08, (uint8_t)(band_step50 >> 8));
//     ret |= ov5647_write(dev->sccb_handle, 0x3a09, (uint8_t)(band_step50 & 0xff));

//     max_band50 = (int)((prev_VTS - 4) / band_step50);
//     ret |= ov5647_write(dev->sccb_handle, 0x3a0e, (uint8_t)max_band50);
//     return ret;
// }

// TODO: Dont hardcode format
static int imx219_set_framefmt(esp_sccb_io_handle_t sccb_handle)
{
    // Note: this is combined with binning
    esp_err_t ret = ESP_OK;
    imx219_write(sccb_handle, IMX219_REG_BINNING_MODE, IMX219_BINNING_NONE >> 8);
    imx219_write(sccb_handle, IMX219_REG_BINNING_MODE+1, IMX219_BINNING_NONE);
    uint32_t format = MEDIA_BUS_FMT_SRGGB10_1X10;
	switch (format) {
	case MEDIA_BUS_FMT_SRGGB8_1X8:
	case MEDIA_BUS_FMT_SGRBG8_1X8:
	case MEDIA_BUS_FMT_SGBRG8_1X8:
	case MEDIA_BUS_FMT_SBGGR8_1X8:
        ret = imx219_write(sccb_handle, IMX219_REG_BINNING_MODE, IMX219_BINNING_2X2_ANALOG >> 8);
        ret = imx219_write(sccb_handle, IMX219_REG_BINNING_MODE+1, IMX219_BINNING_2X2_ANALOG);
        ret = imx219_write_array(sccb_handle, raw8_framefmt_regs);
        return ret;

	case MEDIA_BUS_FMT_SRGGB10_1X10:
	case MEDIA_BUS_FMT_SGRBG10_1X10:
	case MEDIA_BUS_FMT_SGBRG10_1X10:
	case MEDIA_BUS_FMT_SBGGR10_1X10:
        ret = imx219_write(sccb_handle, IMX219_REG_BINNING_MODE, IMX219_BINNING_2X2 >> 8);
        ret = imx219_write(sccb_handle, IMX219_REG_BINNING_MODE+1, IMX219_BINNING_2X2);
		ret = imx219_write_array(sccb_handle, raw10_framefmt_regs);
        return ret;
	}

	return ESP_FAIL;
}

static esp_err_t imx219_set_format(esp_cam_sensor_device_t *dev, const esp_cam_sensor_format_t *format)
{  
    ESP_LOGW(TAG, "Starting set_format");
    ESP_CAM_SENSOR_NULL_POINTER_CHECK(TAG, dev);

    esp_err_t ret = ESP_OK;
    /* Depending on the interface type, an available configuration is automatically loaded.
    You can set the output format of the sensor without using query_format().*/
    if (format == NULL) {
        if (dev->sensor_port == ESP_CAM_SENSOR_MIPI_CSI) {
            format = &imx219_format_info[CONFIG_CAMERA_IMX219_MIPI_IF_FORMAT_INDEX_DEFAULT];
        } else {
            ESP_LOGE(TAG, "Not support DVP port");
        }
    }
    // reset
    // ret = imx219_write_array(dev->sccb_handle, imx219_mipi_reset_regs); // TEMP!
    // ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write reset regs failed");
    // write format related regs
    ret = imx219_write_array(dev->sccb_handle, (const imx219_reginfo_t *)format->regs);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write fmt regs failed");
    dev->cur_format = format;
    
    // ret = imx219_set_framefmt(dev->sccb_handle);
	// ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write framefmt failed");

    // ret = imx219_set_AE_target(dev, IMX219_AE_TARGET_DEFAULT);
    // ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "set ae target failed");
    // //ov5647_set_bandingfilter(dev); // TEMP! This should most likely be enabled 

    // TEMP! Write the VTS value hardcoded
    uint16_t vts = format->isp_info->isp_v1_info.vts;
    ret = imx219_write(dev->sccb_handle, 0x0160, vts>>8);
    ret = imx219_write(dev->sccb_handle, 0x0160+1, vts);
    ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write vts failed");

    // // stop stream default
    // ret = imx219_set_stream(dev, 0);
    // ESP_RETURN_ON_FALSE(ret == ESP_OK, ret, TAG, "write stream regs failed");
    // // ESP_LOGD(TAG, "light freq=0x%x", ov5647_get_light_freq(dev));
    
    dev->cur_format = format;

    ESP_LOGW(TAG, "Returning set_format");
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
    ESP_LOGW(TAG, "Entered ioctl esp, %d", cmd);

    esp_err_t ret = ESP_FAIL;
    uint8_t regval;
    esp_cam_sensor_reg_val_t *sensor_reg;
    ESP_LOGW(TAG, "mux1");
    IMX219_IO_MUX_LOCK(mux);
    ESP_LOGW(TAG, "mux2");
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
    ESP_LOGW(TAG, "Mux3");
    IMX219_IO_MUX_UNLOCK(mux);
    ESP_LOGW(TAG, "Mux4");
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
    if (config->sensor_port == ESP_CAM_SENSOR_MIPI_CSI) {
        dev->cur_format = &imx219_format_info[CONFIG_CAMERA_IMX219_MIPI_IF_FORMAT_INDEX_DEFAULT];
    } else {
        ESP_LOGE(TAG, "Not support DVP port");
    }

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
