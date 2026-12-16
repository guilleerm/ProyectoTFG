# Build, flash and monitor

**English** · [Español](BUILD.es.md)

Self-contained instructions to build the VEGA firmware from a clean clone. The same steps run in CI ([`.github/workflows/build.yml`](../.github/workflows/build.yml)).

## Toolchain

| Item | Version | Source |
|---|---|---|
| Build system | PlatformIO Core | `pip install platformio` |
| Platform | `espressif32@6.12.0` | `platformio.ini` |
| Framework | ESP-IDF via PlatformIO package `framework-espidf @ 3.50500.0` = **ESP-IDF 5.5.0** | build output; `dependencies.lock` (`idf: version: 5.5.0`) |
| Compiler | `toolchain-xtensa-esp-elf @ 14.2.0+20241119` | build output |
| Environment | `esp32-s3-devkitm-1` (the only one) | `platformio.ini` |
| Bluetooth controller library | Bluepad32 **5.0.0-beta0** (commit `80d6314`) + BTstack, patched | `herramientas/traer_bluepad32.sh` |

Python 3.12 is what CI uses; any Python supported by PlatformIO works locally.

## Dependencies and where they come from

| Path | In the repository? | How it gets there |
|---|---|---|
| `components/esp_simplefoc/` | yes | Espressif's SimpleFOC port, version 1.2.3 (`components/esp_simplefoc/idf_component.yml`) |
| `components/sh2_bno08x/` | yes | SH2 driver for the BNO085 |
| `managed_components/` | no (`.gitignore`) | downloaded by the ESP-IDF component manager on the first build, pinned by `dependencies.lock`: `espressif/arduino-foc` 2.3.0~3, `espressif/i2c_bus` 1.5.1, `espressif/iqmath` 1.11.0~1, `espressif/cmake_utilities` 1.3.0 |
| `external/bluepad32/` | no (`.gitignore`) | `bash herramientas/traer_bluepad32.sh` clones tag `5.0.0-beta0` recursively from GitHub, applies the BTstack patches shipped with Bluepad32 and fails if the commit is not `80d6314` |

The root `CMakeLists.txt` points ESP-IDF at `external/bluepad32` (`BTSTACK_ROOT` and `EXTRA_COMPONENT_DIRS`), so **the build fails if the fetch script has not been run**.

## Build

```bash
git clone https://github.com/guilleerm/ProyectoTFG.git
cd ProyectoTFG

# 1. Fetch Bluepad32 + BTstack into external/ (once; needs network access to GitHub)
bash herramientas/traer_bluepad32.sh

# 2. Build (the first run also downloads the platform, the toolchain and managed_components/)
pio run -e esp32-s3-devkitm-1
```

If PlatformIO was installed with its own installer instead of `pip`, the binary is `~/.platformio/penv/bin/pio`.

Expected output of the fetch script, ending with:

```
bluepad32 80d6314e46f871719fbb4b721a2cc02227c4f369
btstack   8a8b616e04b07612a273978131efad32a083b1ed
etiqueta comprobada: 5.0.0-beta0
```

Artifacts in `.pio/build/esp32-s3-devkitm-1/`: `bootloader.bin`, `partitions.bin`, `firmware.bin`, `firmware.elf`.

Verified on 15/12/2026 from a clean clone of `main` (`3c88625`): both steps succeed, `[SUCCESS] Took 56.52 seconds`, `firmware.bin` = 1 034 256 bytes, and `git status` stays clean afterwards. The only compiler warnings come from Bluepad32's `uni_console_esp32.c` (unused functions).

## Configuration files

| File | Role |
|---|---|
| `platformio.ini` | environment, `board_build.partitions = particiones_mando.csv`, `board_upload.flash_size = 16MB`, monitor speed 115200 and filters |
| `sdkconfig.defaults` | source of truth for the ESP-IDF configuration: 16 MB flash, `CONFIG_FREERTOS_HZ=1000` (required by `esp_simplefoc`; also enforced by a `static_assert` in `src/main.cpp:61-62`), custom partition table, BLE controller only on core 1, Bluepad32 options |
| `particiones_mando.csv` | NVS at 0x9000 (24 KB, unchanged from the default table so stored calibration survives), `phy_init`, 3 MB app |
| `dependencies.lock` | pinned ESP-IDF components |
| `sdkconfig.esp32-s3-devkitm-1` | generated on build, ignored by git (`.gitignore`) |

## Flash

```bash
pio run -e esp32-s3-devkitm-1 -t upload
```

Do **not** erase the flash (`-t erase`): the NVS partition holds the motor electrical zeros and directions used by `g`, the encoder correction tables, the boot counter and the paired controller address (`src/hw/vega_nvs.cpp:5-10`). Without valid motor zeros, `g` refuses to start (`RZ_SIN_NVS`, `src/lazo/vega_lazo.cpp:1088`) and the autonomous start aborts (`src/mando/vega_mando.cpp:552-553`); they would have to be re-measured with `c` and saved with `k` (see [TESTING.md](TESTING.md#calibrations)).

## Monitor

```bash
pio device monitor -e esp32-s3-devkitm-1
```

`platformio.ini` sets `monitor_filters = default, esp32_exception_decoder, log2file, vega`, applied in that order:

- `esp32_exception_decoder` turns a panic backtrace into function/file/line;
- `log2file` saves the **complete** console to `logs/device-monitor-<date>.log` (ignored by git);
- `vega` (`monitor/filter_vega.py`) only changes what is shown on screen; see [TESTING.md](TESTING.md#monitor-filter).

Complete console on screen, without the `vega` filter:

```bash
pio device monitor -f default -f esp32_exception_decoder -f log2file
```

The keyboard goes through the same native USB port; keys typed in the first 3 s after opening the monitor are discarded as echo (`src/ui/vega_ui.cpp:804-806`). Press `h` or `?` for the key list.

## Continuous integration

[`.github/workflows/build.yml`](../.github/workflows/build.yml) runs on every push and pull request: Python 3.12, `pip install platformio`, the Bluepad32 fetch script, `pio run -e esp32-s3-devkitm-1`, and uploads `firmware.bin`, `bootloader.bin`, `partitions.bin` and `firmware.elf` as a build artifact. PlatformIO packages are cached between runs, keyed on `platformio.ini` and `dependencies.lock`.
