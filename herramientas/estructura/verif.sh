#!/usr/bin/env bash
# verif.sh [huella_ref]  -> compila desde cero los objetos de src, cuenta avisos de src, compara huella y cadenas con HEAD
cd "$(dirname "$0")/../.." && mkdir -p "${TMPDIR:-/tmp}/vega_rev"
find .pio/build/esp32-s3-devkitm-1/src -name '*.o' -delete 2>/dev/null
~/.platformio/penv/bin/pio run > ${TMPDIR:-/tmp}/vega_rev/build.txt 2>&1; rc=$?
echo "rc=$rc $(grep -oE '\[(SUCCESS|FAILED)\]' ${TMPDIR:-/tmp}/vega_rev/build.txt | tail -1)"
echo "avisos/errores en src: $(grep -E '(^|[ /])src/(main\.cpp|config/|hw/|lazo/|calibracion/|ensayos/|mando/|ui/)[^ ]*:[0-9]+:[0-9]+: (warning|error)' ${TMPDIR:-/tmp}/vega_rev/build.txt | wc -l)"
grep -E '(^|[ /])src/(main\.cpp|config/|hw/|lazo/|calibracion/|ensayos/|mando/|ui/)[^ ]*:[0-9]+:[0-9]+: (warning|error)' ${TMPDIR:-/tmp}/vega_rev/build.txt | head -5
herramientas/simplificar/huella.sh ${TMPDIR:-/tmp}/vega_rev/huella_actual.txt
if [ -n "$1" ]; then diff -q "$1" ${TMPDIR:-/tmp}/vega_rev/huella_actual.txt >/dev/null && echo "HUELLA IDENTICA a $1" || { echo "HUELLA DISTINTA"; diff "$1" ${TMPDIR:-/tmp}/vega_rev/huella_actual.txt; }; fi
python3 herramientas/simplificar/cadenas.py HEAD | tail -3
