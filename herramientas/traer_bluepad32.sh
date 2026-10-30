#!/usr/bin/env bash
# Trae Bluepad32 en la version fijada por el diseno del mando (36_DISENO_MANDO.md):
# 5.0.0-beta0, la primera que declara ESP-IDF 5.5 (el proyecto compila con 5.5.3).
# Se clona en external/ (fuera del repositorio, ver .gitignore) y se aplican los
# parches de BTstack que pide la documentacion de Bluepad32 para ESP-IDF.
# Uso: bash herramientas/traer_bluepad32.sh   (desde la raiz del proyecto)
set -euo pipefail
ETIQUETA="5.0.0-beta0"
HASH_ESPERADO="80d6314"          # commit de la etiqueta en GitHub
DESTINO="external/bluepad32"
if [ -d "$DESTINO" ]; then
    echo "ya existe $DESTINO: no se vuelve a clonar"
else
    git clone --recursive --branch "$ETIQUETA" https://github.com/ricardoquesada/bluepad32.git "$DESTINO"
    # parches de BTstack (paso 3 de la guia de ESP-IDF de Bluepad32)
    ( cd "$DESTINO/external/btstack" && git apply ../patches/*.patch )
fi
H_BP=$(git -C "$DESTINO" rev-parse HEAD)
H_BT=$(git -C "$DESTINO/external/btstack" rev-parse HEAD)
echo "bluepad32 $H_BP"
echo "btstack   $H_BT"
case "$H_BP" in
    ${HASH_ESPERADO}*) echo "etiqueta comprobada: $ETIQUETA" ;;
    *) echo "ERROR: el commit no es el de la etiqueta $ETIQUETA ($HASH_ESPERADO)"; exit 1 ;;
esac
