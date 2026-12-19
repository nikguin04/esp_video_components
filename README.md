# esp-video-components

[![alt text][doc-latest]](https://docs.espressif.com/projects/esp-video-components/en/latest/esp32p4/index.html)

[doc-latest]: https://img.shields.io/badge/docs-latest-blue

This is the repository for a some video related components, which aims to be uploaded to [IDF Component Registry](https://components.espressif.com/).

## Component list in this project

- esp_cam_sensor
- esp_sccb_intf
- esp_video
- esp_ipa

## What this fork adds (temporary)

On top of upstream this repository carries an IMX219 MIPI-CSI sensor driver in `esp_cam_sensor`, kept on the `imx219` branch so it can be merged upstream as-is. Remove this section once it lands.

- RAW10 modes at 1920x1080, 1640x1232, 1632x1232 (plus a 15 fps low-light variant) and 1280x720, with RAW8 variants that send the top 8 bits of the 10-bit readout
- Kconfig: default output format selection, `CAMERA_IMX219_CFA_BGGR` for clone modules with a BGGR filter array, and a default IPA JSON configuration
- Register programming aligned with the Linux kernel driver, with the timing constants derived from the clock tree

No 3280x2464 mode is offered: per the ESP32-P4 datasheet, section 4.2.1.2 "Image Signal Processor (ISP)", the ISP maximum resolution is 1920 x 1080. There is also no RAW8 1640x1232 mode (RAW8 garbles at that width).

## License

| Component | License |
|:-|:-|
| esp_cam_sensor | [Apache V2.0 License](esp_cam_sensor/LICENSE) |
| esp_sccb_intf | [Apache V2.0 License](esp_sccb_intf/LICENSE) |
| esp_video | [ESPRESSIF MIT License](esp_video/LICENSE) |
| esp_ipa | [ESPRESSIF MIT License](esp_ipa/LICENSE) |
