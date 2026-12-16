# Documentación técnica

[English](README.md) · **Español**

Referencia técnica del firmware de VEGA (robot de equilibrio con patas y ruedas, ESP32-S3 + ESP-IDF). La presentación del proyecto, la lista de piezas y el inicio rápido están en el [README principal](../README.es.md). Todas las cifras de estos documentos se toman del código fuente y se citan como `fichero:línea`; los identificadores y los comentarios del código están en español y se citan tal cual.

| Documento | Contenido |
|---|---|
| [ARCHITECTURE.es.md](ARCHITECTURE.es.md) | Mapa de módulos, secuencia de arranque, tareas de FreeRTOS por núcleo con sus prioridades, la pasada del lazo de 3 ms, el estado compartido `vega_estado_t`, flujo de datos IMU → lazo → motores (diagrama Mermaid), máquina de estados del arranque autónomo |
| [CONTROL.es.md](CONTROL.es.md) | La ley de equilibrio tal como está implementada: término Kp/Kd/Kv, compensación de fricción, techo de 2,8 V y rampa de entrada, término de rumbo, tensiones de las ruedas, θ₀ (mantenimiento de posición Kx, autoajuste, tabla de alturas), referencias del mando, ganancias de arranque |
| [PROTECTIONS.es.md](PROTECTIONS.es.md) | Todos los cortes y enclavamientos con su umbral y ubicación: caída, alabeo, IMU sin datos, saturación, recorrido de 720°, giro, error de rumbo, seguimiento, fallo I²C del encoder, sobrevelocidad, pasada larga, perro guardián, parada con ESPACIO / LB+RB, límites de tensión, salvaguardas de arranque |
| [HARDWARE.es.md](HARDWARE.es.md) | Mapa de pines de `src/config/vega_pines.h`, configuración de periféricos, estado de las salidas al encender |
| [BUILD.es.md](BUILD.es.md) | Versiones de la cadena de herramientas, dependencias, compilación, flasheo, monitor e integración continua |
| [TESTING.es.md](TESTING.es.md) | Ensayos de banco (`src/ensayos/`), ensayos de seguimiento, calibraciones, líneas de la consola y el filtro del monitor `monitor/filter_vega.py` |

Vista rápida del árbol de código:

```
src/main.cpp            app_main: arranque y creación de las tareas
src/config/             constantes (vega_config.h), pines (vega_pines.h), tipos, estado compartido
src/hw/                 motores, encoders, servos, batería, IMU, NVS
src/lazo/               lazo de control de 3 ms, ley de equilibrio, cortes, perro guardián
src/mando/              mando Xbox por BLE y arranque autónomo
src/calibracion/        calibraciones (c k n N x l L r e 7)
src/ensayos/            ensayos de banco (a + - t p o b 1 2 z Z M T U u P)
src/ui/                 teclas de la consola, líneas de informe, textos de avisos
```
