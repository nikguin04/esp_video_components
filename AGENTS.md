# AGENTS.md

## Project overview

Monorepo of ESP-IDF components for camera/video on ESP32. Components are published to the [IDF Component Registry](https://components.espressif.com/).

| Component | Purpose | IDF min |
|---|---|---|
| `esp_cam_sensor` | Camera sensor drivers (OV2640, OV5640, IMX219, etc.) | >=5.3 |
| `esp_sccb_intf` | SCCB/I2C interface for camera sensors | — |
| `esp_video` | Main video framework (V4L2-style), video device abstraction | >=5.4 |
| `esp_ipa` | Image Processing Algorithm — prebuilt closed-source `.a` libraries | — |

## No top-level build

There is no root `CMakeLists.txt`. Each component is an independent IDF package. Examples and test apps within each component are standalone IDF projects with their own `project()` call and `CMakeLists.txt`.

Local development uses `override_path` in `idf_component.yml` so components reference each other from the repo rather than the registry. This is already configured — do not remove `override_path` entries.

## Building examples and tests

Build an example or test app by treating its directory as an IDF project:

```
cd esp_video/examples/simple_video_server
idf.py set-target esp32s3
idf.py build
```

Test apps use the IDF unit-test framework (unity + test_utils):
```
cd esp_video/test_apps/posix
idf.py set-target esp32p4
idf.py build
```

Supported targets per component (from `idf_component.yml`): `esp32p4`, `esp32s3`, `esp32c3`, `esp32c5`, `esp32c6`, `esp32c61`.

## `esp_ipa` prebuilt libraries

The `esp_ipa` component does NOT build from source. It links prebuilt static libraries from `esp_ipa/lib/<target>/<idf_version>/libesp_ipa.a`. The IDF version determines which library is selected (v5.4-, v5.5, v6.0+). Do not remove or modify these `.a` files.

`esp_ipa` also generates `esp_video_ipa_config.c` at build time via `esp_ipa/tools/config/esp_ipa_config.py`. The source JSON config path comes from the `ESP_IPA_JSON_CONFIG_FILE_PATH` CMake variable.

## Code style

Formatting enforced by pre-commit (astyle):
```
--style=otbs --indent=spaces=4 --convert-tabs --align-pointer=name --align-reference=name --keep-one-line-statements --pad-header --pad-oper
```

- Pointer/reference alignment: `type *name`, `type &name`
- Brace style: One True Brace Style (opening brace on same line)
- Indentation: 4 spaces, no tabs

Exception: `esp_video/include/linux/` is excluded from astyle — these headers intentionally match Linux kernel style.

## Pre-commit hooks

Run before committing:
```
pre-commit run --all-files
```

Hooks: copyright header check, astyle formatting, codespell (config in `.codespellrc`), end-of-file newline, LF line endings, trailing whitespace.

Branch naming rules enforced by pre-commit: no more than one slash, no uppercase letters.

## CI

GitLab CI (`gitlab-ci.yml`). A `pre_check` stage runs pre-commit on modified files. Build jobs compile all examples and test apps across IDF v5.4, v5.5, v6.0, and latest for multiple target chips.

Build jobs use `idf_build_apps` with `.build-test-rules.yml` manifests in each test/example directory.

## Component dependency graph

```
esp_video -> esp_cam_sensor -> esp_sccb_intf
esp_video -> esp_ipa (optional, esp32p4 only)
```

`esp_video` depends on `esp_cam_sensor` which depends on `esp_sccb_intf`. `esp_ipa` is an optional dependency for `esp_video` on esp32p4 (ISP pipeline).

## Kconfig

`esp_video` has extensive Kconfig options that control which device backends and features are compiled:
- CSI, DVP, SPI, USB-UVC, H264, JPEG video devices
- ISP pipeline (esp32p4 only)
- Data reprocessing (swap short/byte for esp32p4)
- Auto-detect sensors link with `-u <sensor>_detect` to force symbol inclusion

Changes to `esp_video` source selection logic live in `esp_video/CMakeLists.txt` conditional blocks.
