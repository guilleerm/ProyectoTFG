# VEGA · firmware del robot bípedo con ruedas

[English](README.md) · **Español**

Firmware del Trabajo Fin de Grado (ETSISI, UPM): un robot de dos ruedas que se mantiene en equilibrio sobre ellas y tiene dos patas de cuatro barras movidas por servo para cambiar de altura. Corre en un **ESP32-S3** con **ESP-IDF 5.5** y se compila con **PlatformIO**.

El robot arranca solo y entra en equilibrio a los ~17 s de encenderlo. Se conduce con un mando de Xbox por Bluetooth (BLE), cambia entre tres alturas, se queda quieto en el sitio y sigue un rumbo. Sin mando, se maneja por teclado desde el PC con el monitor serie.

## Hardware

| Pieza | Qué es | Cómo se conecta |
|---|---|---|
| Microcontrolador | ESP32-S3 (16 MB de flash) | — |
| Motores de las ruedas | 2 × gimbal GM3506 (11 pares de polos), control FOC con [SimpleFOC](https://simplefoc.com/) | 2 drivers trifásicos (3PWM, MCPWM) |
| Encoders | 2 × AS5600 (ángulo magnético) | I²C, un bus por rueda |
| IMU | BNO085 (vector de rotación y giroscopio, 100 Hz) | SPI |
| Patas | 2 × servo DS3218MG | LEDC a 300 Hz |
| Batería | LiPo 3S | divisor de tensión al ADC |
| Mando | Xbox (BLE) con [Bluepad32](https://github.com/ricardoquesada/bluepad32) | Bluetooth |

Todos los pines están en [`src/config/vega_pines.h`](src/config/vega_pines.h).

## Cómo funciona, en una vuelta

- **Lazo de equilibrio cada 3 ms** (núcleo 0). Lee los encoders y la IMU y calcula la tensión de cada rueda con
  `u = Kp·(θ − θ0) + Kd·θ̇ + Kv·(ω − ω_ref)`.
  A eso le suma los términos de posición (quedarse quieto), rumbo y fricción.
- **Todo lo demás corre en el núcleo 1**: la consola y las teclas, el mando, los servos de las patas, la IMU y un vigilante que corta los motores si el lazo se para.
- **Protecciones:** el robot corta solo por caída, IMU sin datos, saturación, recorrido, giro, rumbo, encoder o pasada larga del lazo. ESPACIO (teclado) o LB+RB (mando) quitan el par al momento.

## Estructura del código

```
src/
  main.cpp                 arranque (app_main) y creación de las tareas
  config/                  números del programa, pines, tipos y el estado compartido (vega_estado_t)
  hw/                      motores, encoders, servos y batería · IMU (vega_imu) · NVS (vega_nvs)
  lazo/                    la vuelta de 3 ms: ley de equilibrio, órdenes, altura · medidas para la consola
  mando/                   máquina de estados del mando y arranque autónomo · puente con Bluepad32
  calibracion/             calibraciones (θ0, signos, tabla del encoder, péndulo…)
  ensayos/                 ensayos de banco (arranque de rueda, bloqueo, pulso, 10 min…)
  ui/                      teclado, ayuda, líneas de la consola y avisos del lazo
components/                SimpleFOC para ESP-IDF y driver SH2 del BNO085
monitor/filter_vega.py     filtro del monitor: traduce avisos y muestra el estado en el banco
herramientas/              scripts de verificación de los refactors y para traer Bluepad32
particiones_mando.csv      tabla de particiones (app de 3 MB, NVS en 0x9000)
```

Cada módulo recibe el estado compartido por puntero al iniciarse (`vega_X_iniciar(&estado)`). No hay variables `extern`.

## Compilar y flashear

Requisitos: PlatformIO (`~/.platformio/penv/bin/pio`) y git.

```bash
# 1. Traer Bluepad32 (una sola vez; queda en external/, fuera del repositorio)
bash herramientas/traer_bluepad32.sh

# 2. Compilar
~/.platformio/penv/bin/pio run

# 3. Flashear (nunca con -t erase: borraría la calibración de los motores y el mando emparejado)
~/.platformio/penv/bin/pio run -t upload

# 4. Monitor (guarda todo en logs/device-monitor-<fecha>.log)
~/.platformio/penv/bin/pio device monitor
```

`managed_components/` se descarga solo a partir de `dependencies.lock` en la primera compilación.

## Uso

**Arranque autónomo.** Al encender hay una ventana de 8 s. Si no se pulsa nada, el robot se arma solo, lleva las patas a la altura nominal y espera a que lo sujetes erguido. Después entra en equilibrio.

| Mando | Qué hace |
|---|---|
| Stick izquierdo | avanzar (tope 0,10 m/s) y girar (tope 30 °/s) |
| X / Y / B | altura baja / nominal / alta |
| LB + RB | quitar el par (matar) |
| A mantenido 1 s | volver a armar después de un corte |
| BOOT de la placa 5 s | emparejar un mando nuevo |

**Modo manual.** Si se pulsa una tecla en la ventana de 8 s, el robot queda en modo manual. Se maneja desde el teclado: `i` arma, `s` engancha las patas, `g` cierra el lazo y `q` entra en equilibrio. Con `?` o `h` se ve la lista completa de teclas.

## Estado

- La versión estable es la de `main` (tag `fase22`). Pasó el banco del 06/11/2026 con los mismos números que la versión anterior: equilibrio a los 17,3 s del arranque, error de inclinación de 0,5–0,8° rms, y las tres alturas en ~1 s cada una.
- Las versiones de cada fase de pruebas están marcadas con tags (`pre-refactor-21`, `pre-simplificar`, `pre-estructura`, `fase22`…).
