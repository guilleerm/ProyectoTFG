#!/usr/bin/env bash
# Huella del firmware compilado: sha256 de cada seccion con codigo o datos del ELF.
# Uso: herramientas/simplificar/huella.sh [salida.txt]   (compila antes con pio run)
# Si dos huellas coinciden, el codigo maquina y los datos son identicos byte a byte.
set -euo pipefail
cd "$(dirname "$0")/../.."
ELF=.pio/build/esp32-s3-devkitm-1/firmware.elf
OC=~/.platformio/packages/toolchain-xtensa-esp-elf/bin/xtensa-esp32s3-elf-objcopy
TMP=$(mktemp -d)
OUT=${1:-/dev/stdout}
{
for s in .iram0.text .iram0.vectors .flash.text .flash.rodata .dram0.data; do
    if "$OC" -O binary --only-section="$s" "$ELF" "$TMP/s.bin" 2>/dev/null; then
        printf '%-16s %8d  %s\n' "$s" "$(stat -c %s "$TMP/s.bin")" "$(sha256sum "$TMP/s.bin" | cut -c1-16)"
    fi
done
} > "$OUT"
rm -rf "$TMP"
# .flash.appdesc no entra: lleva la hora de compilacion. .bss no tiene bytes: solo su tamano.
SZ=~/.platformio/packages/toolchain-xtensa-esp-elf/bin/xtensa-esp32s3-elf-size
"$SZ" -A "$ELF" | awk '$1==".dram0.bss"{printf "%-16s %8d\n", $1, $2}' >> "$OUT"
