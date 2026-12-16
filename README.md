<div align="center">

<img src="assets/banner.svg" alt="VEGA — wheel-legged biped robot" width="880">

# VEGA · firmware for a wheel-legged biped robot

**English** · [Español](README.es.md)

[![ESP-IDF 5.5](https://img.shields.io/badge/ESP--IDF-5.5-E7352C?style=for-the-badge&logo=espressif&logoColor=white)](https://docs.espressif.com/projects/esp-idf/en/v5.5/)
[![PlatformIO](https://img.shields.io/badge/PlatformIO-espressif32%206.12.0-F5822A?style=for-the-badge&logo=platformio&logoColor=white)](platformio.ini)
[![C/C++](https://img.shields.io/badge/C%2FC%2B%2B-firmware-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)](src/)
[![ESP32-S3](https://img.shields.io/badge/MCU-ESP32--S3-1f2328?style=for-the-badge&logo=espressif&logoColor=white)](src/config/vega_pines.h)
[![Status](https://img.shields.io/badge/status-working%20prototype-2ea043?style=for-the-badge)](#status)
[![TFG](https://img.shields.io/badge/TFG-ETSISI%20%C2%B7%20UPM-0b5394?style=for-the-badge)](#vega-in-three-lines)
[![License: MIT](https://img.shields.io/badge/License-MIT-f34402?style=for-the-badge)](LICENSE)

<img src="docs/img/vega_perfil.jpg" alt="VEGA balancing on its two wheels, right side view" width="440">

</div>

> [!NOTE]
> This is the **firmware of a Bachelor's thesis (TFG)** at ETSISI, Universidad Politécnica de Madrid: *Diseño y control de un robot bípedo sobre ruedas con estabilización dinámica y control de altura*, by Guillermo Rojo Martín, supervised by Alberto Díaz Álvarez. The design, the measurements and the bench evidence are in the thesis report. · [Leer en español](README.es.md)

## Contents

- [VEGA in three lines](#vega-in-three-lines)
- [Hardware](#hardware)
- [3D models and CAD](#3d-models-and-cad)
- [KiCad project](#kicad-project)
- [How it works](#how-it-works)
- [Code layout](#code-layout)
- [Build and flash](#build-and-flash)
- [Usage](#usage)
- [Protections](#protections)
- [Status](#status)

## VEGA in three lines

A two-wheeled robot that **balances on its wheels** and uses two four-bar legs, each driven by a servo, to **change its height** between three postures.
It **starts on its own** and is balancing ~17 s after power-on; it is driven with an **Xbox controller over BLE**, holds its position and follows a heading — or from a PC keyboard through the serial monitor.
Everything runs on one **ESP32-S3** (ESP-IDF 5.5, FreeRTOS, built with PlatformIO): a 3 ms balance loop alone on core 0, everything else on core 1.

| Low | Nominal | High |
|:---:|:---:|:---:|
| <img src="docs/img/vega_altura_baja.jpg" alt="VEGA at low height" width="260"> | <img src="docs/img/vega_altura_nominal.jpg" alt="VEGA at nominal height" width="260"> | <img src="docs/img/vega_altura_alta.jpg" alt="VEGA at high height" width="260"> |
| controller **X** | controller **Y** | controller **B** |

## Hardware

| Part | What it is | Connection |
|---|---|---|
| Microcontroller | ESP32-S3 (16 MB flash) | — |
| Wheel motors | 2 × GM3506 gimbal motors (11 pole pairs), FOC control with [SimpleFOC](https://simplefoc.com/) | 2 three-phase drivers (3PWM, MCPWM) |
| Encoders | 2 × AS5600 (magnetic angle) | I²C, one bus per wheel |
| IMU | BNO085 (rotation vector and gyroscope, 100 Hz) | SPI |
| Legs | 2 × DS3218MG servos | LEDC at 300 Hz |
| Battery | 3S LiPo | voltage divider to the ADC |
| Controller | Xbox (BLE) via [Bluepad32](https://github.com/ricardoquesada/bluepad32) | Bluetooth |

All pins are defined in [`src/config/vega_pines.h`](src/config/vega_pines.h). The finished prototype weighs 1.380 kg, with €239.69 of material consumed (figures from the thesis report).

## 3D models and CAD

The printed parts and the FreeCAD project of the robot are in [`3d/`](3d/): the STL files that were actually printed (legs, wheels, board supports and battery holder) in [`3d/stl/`](3d/stl/) and the FreeCAD assembly in [`3d/cad/CuerpoRobot.FCStd`](3d/cad/CuerpoRobot.FCStd). Part list, print settings and how to export are in [`3d/README.md`](3d/README.md).

## KiCad project

The KiCad project of the control and power board (perfboard) is in [`kicad/`](kicad/), zipped as [`kicad/perfboard_test_kicad.zip`](kicad/perfboard_test_kicad.zip): project, schematic, board layout, the schematic of appendix B of the thesis report and the local footprint library. Contents and how to open it are in [`kicad/README.md`](kicad/README.md).

## How it works

<p align="center"><img src="docs/img/arquitectura.svg" alt="Firmware architecture: FreeRTOS tasks on the two cores, the 3 ms loop, peripherals and protections" width="100%"></p>

- **Balance loop every 3 ms, alone on core 0** (task `lazo`, priority 5). Each pass: orders from the queue → watchdog check → calibration and leg-height ramps → **balance law** → FOC on both motors (`loopFOC` + `move`) → pass timing and cuts → rest one period. The loop never prints: it reports through a warnings queue.
- **The balance law** reads the encoders and the IMU and computes the forward voltage from the tilt error, the tilt rate and the wheel speed, plus friction compensation, with a ceiling. The position-hold term moves θ0 so the robot does not roll away, and the heading term is added on one wheel and subtracted on the other:

$$
u = K_p\,(\theta-\theta_0) + K_d\,\dot\theta + K_v\,(\omega-\omega_{ref}) + u_{fric}
\qquad
u_{turn} = K_\psi\,(\psi-\psi_{ref}) + K_r\,g_z
\qquad
u_{1,2} = u \pm u_{turn}
$$

- **Everything else runs on core 1**: `perro` (priority 11, the watchdog that disables the motor drivers if the loop is 50 ms without a pass), `imu` (10, woken by the BNO085 interrupt, publishes an IMU snapshot), `bt` (3, Bluepad32), `informe` (2, every 10 ms: keys, warnings, leg servos, controller and console lines) and `vigilante` (1, I²C probe of the encoders every 5 s). Priorities and stacks are in [`src/config/vega_config.h`](src/config/vega_config.h).

## Code layout

Identifiers and comments in the code are in Spanish.

```
src/
  main.cpp                 startup (app_main) and task creation
  config/                  program constants, pins, types and the shared state (vega_estado_t)
  hw/                      motors, encoders, servos and battery · IMU (vega_imu) · NVS (vega_nvs)
  lazo/                    the 3 ms loop: balance law, commands, height · measurements for the console
  mando/                   controller state machine and autonomous start · bridge to Bluepad32
  calibracion/             calibrations (θ0, wheel signs, encoder table, pendulum…)
  ensayos/                 bench tests (wheel start-up, stall, torque pulse, 10-minute run…)
  ui/                      keyboard, help, console lines and loop warnings
components/                SimpleFOC for ESP-IDF and SH2 driver for the BNO085
monitor/filter_vega.py     monitor filter: translates warnings and shows the state on the bench
herramientas/              refactor verification scripts and the Bluepad32 fetch script
particiones_mando.csv      partition table (3 MB app, NVS at 0x9000)
docs/img/                  photos and architecture diagram used in this README
3d/                        printed STL parts and the FreeCAD project (see 3d/README.md)
  stl/ step/              printed parts (STL) and the designed parts as STEP solids
  cad/                     FreeCAD project and the posed copy used for the drawings
  scripts/                 scripts that generate the dimensioned drawings (see 3d/scripts/README.md)
kicad/                     KiCad project of the perfboard, zipped (see kicad/README.md)
```

Each module receives the shared state through a pointer when it is initialised (`vega_X_iniciar(&estado)`). There are no `extern` variables.

## Build and flash

Requirements: PlatformIO (`~/.platformio/penv/bin/pio`) and git.

```bash
# 1. Fetch Bluepad32 (once; it goes to external/, outside the repository)
bash herramientas/traer_bluepad32.sh

# 2. Build
~/.platformio/penv/bin/pio run

# 3. Flash (never with -t erase: it would wipe the motor calibration and the paired controller)
~/.platformio/penv/bin/pio run -t upload

# 4. Monitor (everything is saved to logs/device-monitor-<date>.log)
~/.platformio/penv/bin/pio device monitor
```

> [!WARNING]
> **Never flash with `-t erase`**: it would wipe the motor calibration and the paired controller, both stored in the NVS.

`managed_components/` is downloaded automatically from `dependencies.lock` on the first build.

## Usage

**Autonomous start.** There is an 8 s window after power-on. If nothing is pressed, the robot arms itself, moves the legs to the nominal height and waits for you to hold it upright. Then it starts balancing.

| Controller | Action |
|---|---|
| Left stick | drive (max 0.10 m/s) and turn (max 30 °/s) |
| X / Y / B | low / nominal / high height |
| LB + RB | remove torque (kill) |
| Hold A for 1 s | re-arm after a cut |
| Board BOOT button, 5 s | pair a new controller |

**Manual mode.** Pressing a key during the 8 s window puts the robot in manual mode, operated from the keyboard:

| Key | Action |
|---|---|
| `i` | arm |
| `s` | engage the legs |
| `g` | close the motor loop |
| `q` | start balancing |
| SPACE | remove torque immediately |
| `?` or `h` | print the full key list (in Spanish) |

## Protections

Any of these cuts removes the wheel torque on its own (thresholds in [`src/config/vega_config.h`](src/config/vega_config.h)):

| Cut | Trigger |
|---|---|
| Fall | \|pitch − θ0\| > 20° for 20 ms, or roll > 30° |
| Stale IMU | IMU data older than 50 ms |
| Saturation | forward voltage ≥ 98 % of the 2.8 V ceiling for 300 ms |
| Travel / spin | one wheel > 720° from the start (≈ 0.50 m), or the two wheels differ by > 720° |
| Heading | heading error > 30° above its minimum since the last change, for 200 ms |
| Encoder | 5 failed I²C reads in a row |
| Overlong loop pass | one pass takes > 20 ms |
| Watchdog | the `perro` task sees the loop 50 ms without a pass and disables both drivers (EN = 0) |
| Controller tracking | in controller mode, > 25 cm from the reference for 500 ms |
| Manual | SPACE (keyboard) or LB + RB (controller) |

After 3 abnormal resets in a row the Bluetooth stack is not started (it could be the cause) and the robot stays usable from the keyboard.

## Status

- **Working prototype.** The stable firmware is on `main`. Its last full bench test, tag **`fase22`**, passed on **06/11/2026** with the same results as the previous version: balancing **17.3 s** after power-on, **0.5–0.8° rms** tilt error, and each of the three height changes in **~1 s**.
- `main` now sits at tag **`fase23`**, which only comments and reorders the code of `fase22` (same console strings, no behaviour change); it was powered on and checked on 10/11/2026 (autonomous start OK, 0.64° rms tilt error).
- The firmware of each test phase is marked with tags (`pre-refactor-21`, `pre-simplificar`, `pre-estructura`, `fase22`, `fase23`…).
