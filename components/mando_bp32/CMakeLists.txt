# (fase 21) mando_bp32: el enlace con el mando de Xbox (Bluepad32 + BTstack), sin cambios, como componente
# propio (antes en src/). Ver _NOTAS_ASISTENTE/40_MAPA_CODIGO.md. Su UNICA llamada hacia arriba es
# mando_matar() (corte LB+RB desde la tarea BLE), definida en vega_mando: se resuelve al enlazar.
idf_component_register(
    SRCS "mando_bp32.c"
    INCLUDE_DIRS "include"
    REQUIRES bluepad32 btstack freertos esp_timer log
)
