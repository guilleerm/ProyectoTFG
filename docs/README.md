# Technical documentation

**English** · [Español](README.es.md)

Technical reference for the VEGA firmware (wheel-legged balancing robot, ESP32-S3 + ESP-IDF). The project overview, part list and quick start are in the [main README](../README.md). Every figure in these documents is taken from the source and cited as `file:line`; identifiers and code comments are in Spanish and are quoted verbatim.

| Document | Contents |
|---|---|
| [ARCHITECTURE.md](ARCHITECTURE.md) | Module map, start-up sequence, FreeRTOS tasks per core with priorities, the 3 ms loop pass, the shared state `vega_estado_t`, IMU → loop → motors data flow (Mermaid diagram), autonomous-start state machine |
| [CONTROL.md](CONTROL.md) | The balance law as implemented: Kp/Kd/Kv term, friction compensation, 2.8 V ceiling and entry ramp, heading term, wheel voltages, θ₀ (position hold Kx, auto-trim, height table), controller references, start-up gains |
| [PROTECTIONS.md](PROTECTIONS.md) | Every cut and interlock with its threshold and location: fall, roll, stale IMU, saturation, 720° travel, spin, heading error, tracking, encoder I²C failure, overspeed, long pass, watchdog, SPACE / LB+RB kill, voltage limits, start-up safeguards |
| [HARDWARE.md](HARDWARE.md) | Pin map from `src/config/vega_pines.h`, peripheral configuration, power-on state of the outputs |
| [BUILD.md](BUILD.md) | Toolchain versions, dependencies, build, flash, monitor and CI |
| [TESTING.md](TESTING.md) | Bench tests (`src/ensayos/`), tracking tests, calibrations, console lines and the monitor filter `monitor/filter_vega.py` |

Source tree at a glance:

```
src/main.cpp            app_main: start-up and task creation
src/config/             constants (vega_config.h), pins (vega_pines.h), types, shared state
src/hw/                 motors, encoders, servos, battery, IMU, NVS
src/lazo/               3 ms control loop, balance law, cuts, watchdog
src/mando/              Xbox BLE controller and autonomous start
src/calibracion/        calibrations (c k n N x l L r e 7)
src/ensayos/            bench tests (a + - t p o b 1 2 z Z M T U u P)
src/ui/                 console keys, report lines, warning texts
```
