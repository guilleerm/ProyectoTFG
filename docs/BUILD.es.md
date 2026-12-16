# Compilar, flashear y monitorizar

[English](BUILD.md) · **Español**

Instrucciones autocontenidas para compilar el firmware de VEGA a partir de un clon limpio. Los mismos pasos se ejecutan en la integración continua ([`.github/workflows/build.yml`](../.github/workflows/build.yml)).

## Cadena de herramientas

| Elemento | Versión | Origen |
|---|---|---|
| Sistema de compilación | PlatformIO Core | `pip install platformio` |
| Plataforma | `espressif32@6.12.0` | `platformio.ini` |
| Framework | ESP-IDF mediante el paquete de PlatformIO `framework-espidf @ 3.50500.0` = **ESP-IDF 5.5.0** | salida de la compilación; `dependencies.lock` (`idf: version: 5.5.0`) |
| Compilador | `toolchain-xtensa-esp-elf @ 14.2.0+20241119` | salida de la compilación |
| Entorno | `esp32-s3-devkitm-1` (el único) | `platformio.ini` |
| Biblioteca del mando Bluetooth | Bluepad32 **5.0.0-beta0** (commit `80d6314`) + BTstack, parcheada | `herramientas/traer_bluepad32.sh` |

La integración continua usa Python 3.12; en local sirve cualquier versión de Python compatible con PlatformIO.

## Dependencias y su procedencia

| Ruta | ¿En el repositorio? | Cómo llega ahí |
|---|---|---|
| `components/esp_simplefoc/` | sí | Adaptación de SimpleFOC de Espressif, versión 1.2.3 (`components/esp_simplefoc/idf_component.yml`) |
| `components/sh2_bno08x/` | sí | Driver SH2 del BNO085 |
| `managed_components/` | no (`.gitignore`) | lo descarga el gestor de componentes de ESP-IDF en la primera compilación, con versiones fijadas por `dependencies.lock`: `espressif/arduino-foc` 2.3.0~3, `espressif/i2c_bus` 1.5.1, `espressif/iqmath` 1.11.0~1, `espressif/cmake_utilities` 1.3.0 |
| `external/bluepad32/` | no (`.gitignore`) | `bash herramientas/traer_bluepad32.sh` clona de forma recursiva la etiqueta `5.0.0-beta0` desde GitHub, aplica los parches de BTstack que incluye Bluepad32 y falla si el commit no es `80d6314` |

El `CMakeLists.txt` de la raíz apunta ESP-IDF a `external/bluepad32` (`BTSTACK_ROOT` y `EXTRA_COMPONENT_DIRS`), por lo que **la compilación falla si no se ha ejecutado el script de descarga**.

## Compilación

```bash
git clone https://github.com/guilleerm/ProyectoTFG.git
cd ProyectoTFG

# 1. Traer Bluepad32 + BTstack a external/ (una sola vez; requiere acceso a GitHub por red)
bash herramientas/traer_bluepad32.sh

# 2. Compilar (la primera vez también descarga la plataforma, la cadena de herramientas y managed_components/)
pio run -e esp32-s3-devkitm-1
```

Si PlatformIO se instaló con su propio instalador en lugar de con `pip`, el binario es `~/.platformio/penv/bin/pio`.

Salida esperada del script de descarga, que termina con:

```
bluepad32 80d6314e46f871719fbb4b721a2cc02227c4f369
btstack   8a8b616e04b07612a273978131efad32a083b1ed
etiqueta comprobada: 5.0.0-beta0
```

Artefactos en `.pio/build/esp32-s3-devkitm-1/`: `bootloader.bin`, `partitions.bin`, `firmware.bin`, `firmware.elf`.

Verificado el 15/12/2026 a partir de un clon limpio de `main` (`3c88625`): los dos pasos terminan bien, `[SUCCESS] Took 56.52 seconds`, `firmware.bin` = 1 034 256 bytes, y `git status` sigue limpio después. Los únicos avisos del compilador proceden de `uni_console_esp32.c` de Bluepad32 (funciones sin usar).

## Ficheros de configuración

| Fichero | Función |
|---|---|
| `platformio.ini` | entorno, `board_build.partitions = particiones_mando.csv`, `board_upload.flash_size = 16MB`, velocidad del monitor 115200 y filtros |
| `sdkconfig.defaults` | fuente de verdad de la configuración de ESP-IDF: flash de 16 MB, `CONFIG_FREERTOS_HZ=1000` (lo exige `esp_simplefoc`; también lo impone un `static_assert` en `src/main.cpp:61-62`), tabla de particiones propia, controlador BLE solo en el núcleo 1, opciones de Bluepad32 |
| `particiones_mando.csv` | NVS en 0x9000 (24 KB, sin cambios respecto a la tabla por defecto para que la calibración guardada se conserve), `phy_init`, aplicación de 3 MB |
| `dependencies.lock` | componentes de ESP-IDF con versión fijada |
| `sdkconfig.esp32-s3-devkitm-1` | se genera al compilar; git lo ignora (`.gitignore`) |

## Flasheo

```bash
pio run -e esp32-s3-devkitm-1 -t upload
```

**No** borres la flash (`-t erase`): la partición NVS guarda los ceros eléctricos y los sentidos de los motores que usa `g`, las tablas de corrección de los encoders, el contador de arranques y la dirección del mando emparejado (`src/hw/vega_nvs.cpp:5-10`). Sin ceros de motor válidos, `g` se niega a arrancar (`RZ_SIN_NVS`, `src/lazo/vega_lazo.cpp:1088`) y el arranque autónomo se aborta (`src/mando/vega_mando.cpp:552-553`); habría que volver a medirlos con `c` y guardarlos con `k` (véase [TESTING.es.md](TESTING.es.md#calibraciones)).

## Monitor

```bash
pio device monitor -e esp32-s3-devkitm-1
```

`platformio.ini` define `monitor_filters = default, esp32_exception_decoder, log2file, vega`, que se aplican en ese orden:

- `esp32_exception_decoder` convierte la traza de un pánico en función/fichero/línea;
- `log2file` guarda la consola **completa** en `logs/device-monitor-<date>.log` (ignorado por git);
- `vega` (`monitor/filter_vega.py`) solo cambia lo que se muestra en pantalla; véase [TESTING.es.md](TESTING.es.md#filtro-del-monitor).

Consola completa en pantalla, sin el filtro `vega`:

```bash
pio device monitor -f default -f esp32_exception_decoder -f log2file
```

El teclado usa el mismo puerto USB nativo; las teclas pulsadas en los 3 primeros segundos tras abrir el monitor se descartan como eco (`src/ui/vega_ui.cpp:804-806`). Pulsa `h` o `?` para ver la lista de teclas.

## Integración continua

[`.github/workflows/build.yml`](../.github/workflows/build.yml) se ejecuta en cada push y cada pull request: Python 3.12, `pip install platformio`, el script de descarga de Bluepad32, `pio run -e esp32-s3-devkitm-1`, y sube `firmware.bin`, `bootloader.bin`, `partitions.bin` y `firmware.elf` como artefacto de la compilación. Los paquetes de PlatformIO se guardan en caché entre ejecuciones, con `platformio.ini` y `dependencies.lock` como clave.
