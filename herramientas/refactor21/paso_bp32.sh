#!/bin/bash
# C5: mando_bp32 pasa a ser su propio componente (driver), sin tocar su codigo. $1 = raiz; $2 = "git" para git mv
set -e; cd "$1"; mkdir -p components/mando_bp32/include
if [ "$2" = git ]; then git mv src/mando_bp32.c components/mando_bp32/mando_bp32.c; git mv src/mando_bp32.h components/mando_bp32/include/mando_bp32.h
else mv src/mando_bp32.c components/mando_bp32/; mv src/mando_bp32.h components/mando_bp32/include/; fi
cat > components/mando_bp32/CMakeLists.txt <<'EOT'
# (fase 21) mando_bp32: el enlace con el mando de Xbox (Bluepad32 + BTstack), sin cambios, como componente
# propio (antes en src/). Ver _NOTAS_ASISTENTE/40_MAPA_CODIGO.md. Su UNICA llamada hacia arriba es
# mando_matar() (corte LB+RB desde la tarea BLE), definida en vega_mando: se resuelve al enlazar.
idf_component_register(
    SRCS "mando_bp32.c"
    INCLUDE_DIRS "include"
    REQUIRES bluepad32 btstack freertos esp_timer log
)
EOT
