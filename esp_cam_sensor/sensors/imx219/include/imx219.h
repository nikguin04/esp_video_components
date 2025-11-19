/*
 * SPDX-FileCopyrightText: 2024 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#include "esp_cam_sensor_types.h"

#define IMX219_SCCB_ADDR   0b0010000 // Maybe correct 0010000 + 0(RW), i assume rw is appended later
#define IMX219_PID         0x0219
#define IMX219_SENSOR_NAME "IMX219"

/**
 * @brief Power on camera sensor device and detect the device connected to the designated sccb bus.
 *
 * @param[in] config Configuration related to device power-on and detection.
 * @return
 *      - Camera device handle on success, otherwise, failed.
 */
esp_cam_sensor_device_t *imx219_detect(esp_cam_sensor_config_t *config);

#ifdef __cplusplus
}
#endif
