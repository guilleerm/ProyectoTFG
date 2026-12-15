# Third-party components

The MIT licence in [`LICENSE`](LICENSE) covers the code written for this project
(`src/`, `monitor/`, `herramientas/`, ...). The following parts come from
third parties and keep their own licences:

| Path | Component | Licence |
| --- | --- | --- |
| `components/esp_simplefoc/` | SimpleFOC port for ESP-IDF (fork of [SimpleFOC](https://github.com/simplefoc/Arduino-FOC), MIT) | Apache-2.0 — see `components/esp_simplefoc/license.txt` |
| `components/sh2_bno08x/` | SH-2 sensor hub driver (CEVA, Inc.) | Proprietary notice — see `components/sh2_bno08x/NOTICE.txt`. Not covered by the MIT licence of this repository |
| `external/bluepad32/` (fetched at build time, not in the repository) | [Bluepad32](https://github.com/ricardoquesada/bluepad32) | Apache-2.0 (with the BlueKitchen BTstack licence terms) |
| ESP-IDF, managed components | Espressif / third parties | See `managed_components/` and `dependencies.lock` |
