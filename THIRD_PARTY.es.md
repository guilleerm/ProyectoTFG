# Componentes de terceros

[English](THIRD_PARTY.md) · **Español**

La licencia MIT de [`LICENSE`](LICENSE) cubre el código escrito para este proyecto
(`src/`, `monitor/`, `herramientas/`, ...). Las siguientes partes proceden de
terceros y mantienen sus propias licencias:

| Ruta | Componente | Licencia |
| --- | --- | --- |
| `components/esp_simplefoc/` | Port de SimpleFOC para ESP-IDF (fork de [SimpleFOC](https://github.com/simplefoc/Arduino-FOC), MIT) | Apache-2.0 — ver `components/esp_simplefoc/license.txt` |
| `components/sh2_bno08x/` | Driver del concentrador de sensores SH-2 (CEVA, Inc.) | Aviso propietario — ver `components/sh2_bno08x/NOTICE.txt`. No está cubierto por la licencia MIT de este repositorio |
| `external/bluepad32/` (se descarga al compilar, no está en el repositorio) | [Bluepad32](https://github.com/ricardoquesada/bluepad32) | Apache-2.0 (con las condiciones de licencia de BTstack de BlueKitchen) |
| `3d/cad/CuerpoRobot.FCStd` (solo los modelos importados) | Modelos de referencia de piezas compradas (p. ej. servo DS3218MG, AS5600, GY-BNO08X, LM2596 y otras placas) de sus fabricantes o de terceros | Las condiciones de sus autores. Las piezas diseñadas para VEGA (cuerpo, patas, ruedas, soportes) y los STL de `3d/stl/` están cubiertos por la licencia MIT |
| ESP-IDF, componentes gestionados | Espressif / terceros | Ver `managed_components/` y `dependencies.lock` |
