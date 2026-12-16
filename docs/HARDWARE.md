# Hardware interface

**English** · [Español](HARDWARE.es.md)

Pin map and peripheral configuration as defined in [`src/config/vega_pines.h`](../src/config/vega_pines.h) and the related constants in [`src/config/vega_config.h`](../src/config/vega_config.h). For the part list (motor, IMU and servo models, battery) see the [project README](../README.md#hardware).

*"Si se recablea la placa, solo cambia este fichero."* (`src/config/vega_pines.h:6`)

## Board

| Item | Value | Where |
|---|---|---|
| Board definition | `esp32-s3-devkitm-1` | `platformio.ini` (`board = esp32-s3-devkitm-1`) |
| Flash | 16 MB (definition says 8 MB, overridden: *"el chip es de 16 MB (esptool flash_id, 30/10/2026)"*) | `platformio.ini` (`board_upload.flash_size = 16MB`); `sdkconfig.defaults:16` |
| Partition table | `nvs` 0x9000 (24 KB), `phy_init` 0xF000, `factory` app 0x10000, 3 MB | `particiones_mando.csv` |
| Console / keyboard | native USB (USB-Serial-JTAG) | `teclado_init`, `src/ui/vega_ui.cpp:916-929` |

## Pin map

| Function | Signal | GPIO | Peripheral | Defined at |
|---|---|---|---|---|
| Motor driver **FOC1** | IN1 / IN2 / IN3 (phases, PWM) | 7 / 6 / 5 | MCPWM group 0 | `vega_pines.h:24` |
| | EN (enable; 0 = no torque) | 4 | GPIO | `vega_pines.h:24` |
| Motor driver **FOC2** | IN1 / IN2 / IN3 | 18 / 17 / 16 | MCPWM group 1 | `vega_pines.h:25` |
| | EN | 15 | GPIO | `vega_pines.h:25` |
| Encoder **ENC1** (AS5600, FOC1) | SCL / SDA | 41 / 42 | `I2C_NUM_0` | `vega_pines.h:35` |
| Encoder **ENC2** (AS5600, FOC2) | SCL / SDA | 39 / 40 | `I2C_NUM_1` | `vega_pines.h:36` |
| Leg servo **S1** (L, `pIZQ`) | signal | 47 | LEDC channel 2 | `vega_pines.h:47`; leg names `vega_config.h:308` |
| Leg servo **S2** (R, `pDER`) | signal | 48 | LEDC channel 3 | `vega_pines.h:48` |
| IMU **BNO085** | SCK | 12 | `SPI2_HOST` | `vega_pines.h:57-58` |
| | MISO | 11 | | `vega_pines.h:59` |
| | MOSI | 13 | | `vega_pines.h:60` |
| | CS | 10 | | `vega_pines.h:61` |
| | INT (data ready, active low) | 14 | GPIO interrupt | `vega_pines.h:62` |
| | RST | 9 | GPIO | `vega_pines.h:63` |
| Battery divider | analog in | 1 (ADC1 channel 0) | ADC1, 12 dB attenuation | `vega_pines.h:66-68` |
| **BOOT** button | input, pull-up, low when pressed | 0 | GPIO | `vega_pines.h:71`; `src/main.cpp:270-277` |

The two AS5600 share address `0x36`, which is why each one has its own I²C bus (`vega_pines.h:28`).

## Peripherals

| Peripheral | Configuration | Where |
|---|---|---|
| Wheel motors | brushless gimbal, 11 pole pairs; SimpleFOC `BLDCMotor` + `BLDCDriver3PWM`; sine PWM; voltage torque control; phase resistance 2.8 Ω (*"5,6 ohm fase-fase / 2"*) | `vega_config.h:54-58`; `src/hw/vega_hw.cpp:66-69`; `src/lazo/vega_lazo.cpp:1061-1063` |
| Driver supply / limit | declared supply 12.6 V; driver voltage limit 8.4 V | `V_ALIM_DECLARADA`, `V_LIMITE_DRIVER`, `vega_config.h:55-57` |
| Encoders | AS5600, 4096 counts/turn, I²C at 400 kHz, 64-segment correction table | `vega_config.h:150-153` |
| IMU | BNO085 over SPI at 3 MHz; rotation vector + calibrated gyroscope at 100 Hz (selectable 100/200/400 Hz with `H`); mounted −90° about Z (*"delante = -Y del sensor"*) | `vega_pines.h:64`; `vega_config.h:117-124` |
| Leg servos | LEDC timer 2, low-speed mode, 14-bit, 300 Hz (*"datasheet DS3218MG 4-6: 50-330 Hz"*); anchor 1500 µs = −55° in the CAD convention | `vega_pines.h:51-54`; `vega_config.h:296-300` |
| Servo ranges | L 1265–1582 µs (nominal 1424), R 1408–1733 µs (nominal 1571); 10.21 / 10.14 µs per degree | `vega_config.h:302-307` |
| Battery | 32-sample average, factory ADC calibration if present; battery V = pin V × 4.0215; readable up to 3100 mV at the pin | `vega_config.h:138-143`; `bat_volts`, `src/hw/vega_hw.cpp:357-385` |
| Bluetooth | BLE controller only, pinned to core 1; host stack BTstack via Bluepad32; one device | `sdkconfig.defaults:56-67` |

## Power-on state of the outputs

- Driver EN pins untouched until `i` (arm): *"REPOSO: EN1 (GPIO4) y EN2 (GPIO15) SIN TOCAR hasta pulsar i; los motores giran libres a mano"* (`src/main.cpp:241`).
- Servo channels configured with duty 0, no pulse until `s` (`src/hw/vega_hw.cpp:242-272`).
- Any cut or kill drives both EN pins low (`hw_quitar_en`, `src/hw/vega_hw.cpp:105-109`); see [PROTECTIONS.md](PROTECTIONS.md).
