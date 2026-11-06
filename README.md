# VEGA · firmware for a wheel-legged biped robot

**English** · [Español](README.es.md)

Firmware for a Bachelor's thesis (TFG, ETSISI, Universidad Politécnica de Madrid): a two-wheeled robot that balances on its wheels and has two four-bar legs, each driven by a servo, to change its height. It runs on an **ESP32-S3** with **ESP-IDF 5.5** and is built with **PlatformIO**.

The robot starts on its own and is balancing ~17 s after power-on. It is driven with an Xbox controller over Bluetooth (BLE), switches between three heights, holds its position and follows a heading. Without the controller, it can be operated from a PC keyboard through the serial monitor.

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

All pins are defined in [`src/config/vega_pines.h`](src/config/vega_pines.h).

## How it works, one loop at a time

- **Balance loop every 3 ms** (core 0). It reads the encoders and the IMU and computes the voltage for each wheel as
  `u = Kp·(θ − θ0) + Kd·θ̇ + Kv·(ω − ω_ref)`,
  plus the position-hold, heading and friction-compensation terms.
- **Everything else runs on core 1**: console and keys, controller, leg servos, IMU, and a watchdog that cuts the motors if the loop stalls.
- **Protections:** the robot cuts power by itself on a fall, stale IMU data, saturation, excessive travel or spin, heading error, encoder failure or an overlong loop pass. SPACE (keyboard) or LB+RB (controller) remove torque immediately.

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

**Manual mode.** Pressing a key during the 8 s window puts the robot in manual mode, operated from the keyboard: `i` arms, `s` engages the legs, `g` closes the motor loop and `q` starts balancing. `?` or `h` prints the full key list (in Spanish).

## Status

- The stable version is `main` (tag `fase22`). It passed the bench test on 06/11/2026 with the same results as the previous version: balancing 17.3 s after power-on, 0.5–0.8° rms tilt error, and each of the three height changes in ~1 s.
- The firmware of each test phase is marked with tags (`pre-refactor-21`, `pre-simplificar`, `pre-estructura`, `fase22`…).
