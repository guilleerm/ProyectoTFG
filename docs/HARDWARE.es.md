# Interfaz de hardware

[English](HARDWARE.md) · **Español**

Mapa de pines y configuración de periféricos tal como están definidos en [`src/config/vega_pines.h`](../src/config/vega_pines.h) y en las constantes relacionadas de [`src/config/vega_config.h`](../src/config/vega_config.h). La lista de piezas (modelos de motor, IMU y servo, batería) está en el [README del proyecto](../README.es.md#hardware).

*"Si se recablea la placa, solo cambia este fichero."* (`src/config/vega_pines.h:6`)

## Placa

| Elemento | Valor | Dónde |
|---|---|---|
| Definición de placa | `esp32-s3-devkitm-1` | `platformio.ini` (`board = esp32-s3-devkitm-1`) |
| Flash | 16 MB (la definición indica 8 MB y se sobrescribe: *"el chip es de 16 MB (esptool flash_id, 30/10/2026)"*) | `platformio.ini` (`board_upload.flash_size = 16MB`); `sdkconfig.defaults:16` |
| Tabla de particiones | `nvs` 0x9000 (24 KB), `phy_init` 0xF000, aplicación `factory` 0x10000, 3 MB | `particiones_mando.csv` |
| Consola / teclado | USB nativo (USB-Serial-JTAG) | `teclado_init`, `src/ui/vega_ui.cpp:916-929` |

## Mapa de pines

| Función | Señal | GPIO | Periférico | Definido en |
|---|---|---|---|---|
| Driver de motor **FOC1** | IN1 / IN2 / IN3 (fases, PWM) | 7 / 6 / 5 | MCPWM grupo 0 | `vega_pines.h:24` |
| | EN (habilitación; 0 = sin par) | 4 | GPIO | `vega_pines.h:24` |
| Driver de motor **FOC2** | IN1 / IN2 / IN3 | 18 / 17 / 16 | MCPWM grupo 1 | `vega_pines.h:25` |
| | EN | 15 | GPIO | `vega_pines.h:25` |
| Encoder **ENC1** (AS5600, FOC1) | SCL / SDA | 41 / 42 | `I2C_NUM_0` | `vega_pines.h:35` |
| Encoder **ENC2** (AS5600, FOC2) | SCL / SDA | 39 / 40 | `I2C_NUM_1` | `vega_pines.h:36` |
| Servo de pata **S1** (izq., `pIZQ`) | señal | 47 | LEDC canal 2 | `vega_pines.h:47`; nombres de las patas `vega_config.h:308` |
| Servo de pata **S2** (der., `pDER`) | señal | 48 | LEDC canal 3 | `vega_pines.h:48` |
| IMU **BNO085** | SCK | 12 | `SPI2_HOST` | `vega_pines.h:57-58` |
| | MISO | 11 | | `vega_pines.h:59` |
| | MOSI | 13 | | `vega_pines.h:60` |
| | CS | 10 | | `vega_pines.h:61` |
| | INT (dato listo, activa a nivel bajo) | 14 | interrupción GPIO | `vega_pines.h:62` |
| | RST | 9 | GPIO | `vega_pines.h:63` |
| Divisor de la batería | entrada analógica | 1 (ADC1 canal 0) | ADC1, atenuación de 12 dB | `vega_pines.h:66-68` |
| Botón **BOOT** | entrada, pull-up, a nivel bajo al pulsarlo | 0 | GPIO | `vega_pines.h:71`; `src/main.cpp:270-277` |

Los dos AS5600 comparten la dirección `0x36`, por lo que cada uno tiene su propio bus I²C (`vega_pines.h:28`).

## Periféricos

| Periférico | Configuración | Dónde |
|---|---|---|
| Motores de las ruedas | gimbal sin escobillas, 11 pares de polos; `BLDCMotor` + `BLDCDriver3PWM` de SimpleFOC; PWM senoidal; control de par por tensión; resistencia de fase 2,8 Ω (*"5,6 ohm fase-fase / 2"*) | `vega_config.h:54-58`; `src/hw/vega_hw.cpp:66-69`; `src/lazo/vega_lazo.cpp:1061-1063` |
| Alimentación / límite del driver | alimentación declarada 12,6 V; límite de tensión del driver 8,4 V | `V_ALIM_DECLARADA`, `V_LIMITE_DRIVER`, `vega_config.h:55-57` |
| Encoders | AS5600, 4096 cuentas/vuelta, I²C a 400 kHz, tabla de corrección de 64 segmentos | `vega_config.h:150-153` |
| IMU | BNO085 por SPI a 3 MHz; vector de rotación + giroscopio calibrado a 100 Hz (seleccionable 100/200/400 Hz con `H`); montada a −90° sobre Z (*"delante = -Y del sensor"*) | `vega_pines.h:64`; `vega_config.h:117-124` |
| Servos de las patas | LEDC temporizador 2, modo de baja velocidad, 14 bits, 300 Hz (*"datasheet DS3218MG 4-6: 50-330 Hz"*); referencia 1500 µs = −55° en el convenio del CAD | `vega_pines.h:51-54`; `vega_config.h:296-300` |
| Recorridos de los servos | izq. 1265–1582 µs (nominal 1424), der. 1408–1733 µs (nominal 1571); 10,21 / 10,14 µs por grado | `vega_config.h:302-307` |
| Batería | media de 32 muestras, calibración de fábrica del ADC si existe; V de batería = V del pin × 4,0215; legible hasta 3100 mV en el pin | `vega_config.h:138-143`; `bat_volts`, `src/hw/vega_hw.cpp:357-385` |
| Bluetooth | solo controlador BLE, fijado al núcleo 1; pila del host BTstack mediante Bluepad32; un dispositivo | `sdkconfig.defaults:56-67` |

## Estado de las salidas al encender

- Pines EN de los drivers sin tocar hasta `i` (armar): *"REPOSO: EN1 (GPIO4) y EN2 (GPIO15) SIN TOCAR hasta pulsar i; los motores giran libres a mano"* (`src/main.cpp:241`).
- Canales de los servos configurados con ciclo de trabajo 0, sin pulso hasta `s` (`src/hw/vega_hw.cpp:242-272`).
- Cualquier corte o parada pone a nivel bajo los dos pines EN (`hw_quitar_en`, `src/hw/vega_hw.cpp:105-109`); véase [PROTECTIONS.es.md](PROTECTIONS.es.md).
