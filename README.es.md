<div align="center">

<img src="assets/banner.svg" alt="VEGA — wheel-legged biped robot" width="880">

# VEGA · firmware del robot bípedo con ruedas

[English](README.md) · **Español**

[![ESP-IDF 5.5](https://img.shields.io/badge/ESP--IDF-5.5-E7352C?style=for-the-badge&logo=espressif&logoColor=white)](https://docs.espressif.com/projects/esp-idf/es/v5.5/)
[![PlatformIO](https://img.shields.io/badge/PlatformIO-espressif32%206.12.0-F5822A?style=for-the-badge&logo=platformio&logoColor=white)](platformio.ini)
[![C/C++](https://img.shields.io/badge/C%2FC%2B%2B-firmware-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)](src/)
[![ESP32-S3](https://img.shields.io/badge/MCU-ESP32--S3-1f2328?style=for-the-badge&logo=espressif&logoColor=white)](src/config/vega_pines.h)
[![Estado](https://img.shields.io/badge/estado-prototipo%20funcional-2ea043?style=for-the-badge)](#estado)
[![TFG](https://img.shields.io/badge/TFG-ETSISI%20%C2%B7%20UPM-0b5394?style=for-the-badge)](#qué-es-vega)
[![License: MIT](https://img.shields.io/badge/License-MIT-f34402?style=for-the-badge)](LICENSE)

<img src="docs/img/vega_perfil.jpg" alt="VEGA en equilibrio sobre sus dos ruedas, vista lateral derecha" width="440">

</div>

> [!NOTE]
> Este es el **firmware de un Trabajo Fin de Grado (TFG)** de la ETSISI, Universidad Politécnica de Madrid: *Diseño y control de un robot bípedo sobre ruedas con estabilización dinámica y control de altura*, de Guillermo Rojo Martín, dirigido por Alberto Díaz Álvarez. El diseño, las medidas y las evidencias de banco están en la memoria del TFG. · [Read in English](README.md)

## Contenido

- [¿Qué es VEGA?](#qué-es-vega)
- [Hardware](#hardware)
- [Modelos 3D y CAD](#modelos-3d-y-cad)
- [Proyecto de KiCad](#proyecto-de-kicad)
- [Cómo funciona](#cómo-funciona)
- [Estructura del código](#estructura-del-código)
- [Compilar y flashear](#compilar-y-flashear)
- [Uso](#uso)
- [Protecciones](#protecciones)
- [Estado](#estado)

## ¿Qué es VEGA?

Un robot de dos ruedas que **se mantiene en equilibrio sobre ellas** y usa dos patas de cuatro barras, cada una movida por un servo, para **cambiar de altura** entre tres posturas.
**Arranca solo** y entra en equilibrio a los ~17 s de encenderlo; se conduce con un **mando de Xbox por BLE**, se queda quieto en el sitio y sigue un rumbo, o se maneja por teclado desde el PC con el monitor serie.
Todo corre en un **ESP32-S3** (ESP-IDF 5.5, FreeRTOS, compilado con PlatformIO): un lazo de equilibrio de 3 ms solo en el núcleo 0 y todo lo demás en el núcleo 1.

| Baja | Nominal | Alta |
|:---:|:---:|:---:|
| <img src="docs/img/vega_altura_baja.jpg" alt="VEGA en la altura baja" width="260"> | <img src="docs/img/vega_altura_nominal.jpg" alt="VEGA en la altura nominal" width="260"> | <img src="docs/img/vega_altura_alta.jpg" alt="VEGA en la altura alta" width="260"> |
| mando **X** | mando **Y** | mando **B** |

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

Todos los pines están en [`src/config/vega_pines.h`](src/config/vega_pines.h). El prototipo terminado pesa 1,380 kg, con 239,69 € de material consumido (cifras de la memoria del TFG).

## Modelos 3D y CAD

Las piezas impresas y el proyecto de FreeCAD del robot están en [`3d/`](3d/): los STL que se imprimieron de verdad (patas, ruedas, soportes de placa y sujeción de la batería) en [`3d/stl/`](3d/stl/) y el ensamblaje de FreeCAD en [`3d/cad/CuerpoRobot.FCStd`](3d/cad/CuerpoRobot.FCStd). La lista de piezas, los parámetros de impresión y cómo exportar están en [`3d/README.es.md`](3d/README.es.md).

## Proyecto de KiCad

El proyecto de KiCad de la placa de control y potencia (*perfboard*) está en [`kicad/`](kicad/), comprimido en [`kicad/perfboard_test_kicad.zip`](kicad/perfboard_test_kicad.zip): proyecto, esquemático, diseño de la placa, el esquemático del anexo B de la memoria y la librería local de huellas. El contenido y cómo abrirlo están en [`kicad/README.es.md`](kicad/README.es.md).

## Cómo funciona

<p align="center"><img src="docs/img/arquitectura.es.svg" alt="Arquitectura del firmware: tareas de FreeRTOS en los dos núcleos, el lazo de 3 ms, periféricos y protecciones" width="100%"></p>

- **Lazo de equilibrio cada 3 ms, solo en el núcleo 0** (tarea `lazo`, prioridad 5). En cada vuelta: órdenes de la cola → comprobación del perro → calibración y rampas de altura de las patas → **ley de equilibrio** → FOC de los dos motores (`loopFOC` + `move`) → medida de la vuelta y cortes → descanso de un periodo. El lazo nunca imprime: cuenta lo que pasa por una cola de avisos.
- **La ley de equilibrio** lee los encoders y la IMU y calcula la tensión de avance a partir del error de inclinación, la velocidad de inclinación y la velocidad de las ruedas, más la compensación de fricción, con un techo. El término de posición mueve θ0 para que el robot no se escape rodando, y el término de rumbo se suma en una rueda y se resta en la otra:

$$
u = K_p\,(\theta-\theta_0) + K_d\,\dot\theta + K_v\,(\omega-\omega_{ref}) + u_{fric}
\qquad
u_{giro} = K_\psi\,(\psi-\psi_{ref}) + K_r\,g_z
\qquad
u_{1,2} = u \pm u_{giro}
$$

- **Todo lo demás corre en el núcleo 1**: `perro` (prioridad 11, el perro guardián que desactiva los drivers de los motores si el lazo lleva 50 ms sin pasada), `imu` (10, la despierta la interrupción del BNO085 y publica una foto de la IMU), `bt` (3, Bluepad32), `informe` (2, cada 10 ms: teclas, avisos, servos de las patas, mando y líneas de la consola) y `vigilante` (1, sondeo I²C de los encoders cada 5 s). Las prioridades y las pilas están en [`src/config/vega_config.h`](src/config/vega_config.h).

## Estructura del código

Los identificadores y los comentarios del código están en español.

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
docs/img/                  fotos y diagrama de arquitectura de este README
3d/                        piezas impresas (STL) y proyecto de FreeCAD (ver 3d/README.es.md)
  stl/ step/              piezas impresas (STL) y piezas diseñadas como sólidos STEP
  cad/                     proyecto de FreeCAD y la copia en postura usada para los planos
  scripts/                 scripts que generan los planos acotados (ver 3d/scripts/README.es.md)
kicad/                     proyecto de KiCad de la perfboard, comprimido (ver kicad/README.es.md)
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

> [!WARNING]
> **Nunca flashees con `-t erase`**: borraría la calibración de los motores y el mando emparejado, que se guardan en la NVS.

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

**Modo manual.** Si se pulsa una tecla en la ventana de 8 s, el robot queda en modo manual y se maneja desde el teclado:

| Tecla | Qué hace |
|---|---|
| `i` | arma |
| `s` | engancha las patas |
| `g` | cierra el lazo de los motores |
| `q` | entra en equilibrio |
| ESPACIO | quita el par al momento |
| `?` o `h` | muestra la lista completa de teclas |

## Protecciones

Cualquiera de estos cortes quita solo el par de las ruedas (umbrales en [`src/config/vega_config.h`](src/config/vega_config.h)):

| Corte | Cuándo salta |
|---|---|
| Caída | \|pitch − θ0\| > 20° durante 20 ms, o alabeo (roll) > 30° |
| IMU sin datos | dato de la IMU con más de 50 ms |
| Saturación | tensión de avance ≥ 98 % del techo de 2,8 V durante 300 ms |
| Recorrido / giro | una rueda > 720° desde la entrada (≈ 0,50 m), o las dos ruedas difieren en > 720° |
| Rumbo | error de rumbo > 30° por encima de su mínimo desde el último cambio, durante 200 ms |
| Encoder | 5 lecturas I²C fallidas seguidas |
| Pasada larga del lazo | una vuelta tarda > 20 ms |
| Perro guardián | la tarea `perro` ve el lazo 50 ms sin pasada y desactiva los dos drivers (EN = 0) |
| Seguimiento con mando | en modo mando, a > 25 cm de la referencia durante 500 ms |
| Manual | ESPACIO (teclado) o LB + RB (mando) |

Tras 3 reinicios anómalos seguidos no se arranca el Bluetooth (puede ser el que los provoca) y el robot sigue funcionando con el teclado.

## Estado

- **Prototipo funcional.** El firmware estable está en `main`. Su último ensayo de banco completo, tag **`fase22`**, pasó el **06/11/2026** con los mismos números que la versión anterior: equilibrio a los **17,3 s** del arranque, error de inclinación de **0,5–0,8° rms**, y las tres alturas en **~1 s** cada una.
- `main` está ahora en el tag **`fase23`**, que solo comenta y reordena el código de `fase22` (mismas cadenas de consola, sin cambios de comportamiento); se encendió y comprobó el 10/11/2026 (arranque solo correcto, error de inclinación de 0,64° rms).
- Las versiones de cada fase de pruebas están marcadas con tags (`pre-refactor-21`, `pre-simplificar`, `pre-estructura`, `fase22`, `fase23`…).
