#!/usr/bin/env bash
# nmcmp.sh <nombre_nuevo> [ref]: guarda "nombre tamano" del ELF actual y lo compara con ref
D=${TMPDIR:-/tmp}/vega_rev/nm; mkdir -p $D; NM=~/.platformio/packages/toolchain-xtensa-esp-elf/bin/xtensa-esp32s3-elf-nm
$NM -S "$(dirname "$0")/../.."/.pio/build/esp32-s3-devkitm-1/firmware.elf | awk 'NF==4{print $4, $2}' | sort > $D/$1.txt
if [ -n "$2" ]; then diff $D/$2.txt $D/$1.txt | grep '^[<>]' | head -40; echo "difs: $(diff $D/$2.txt $D/$1.txt | grep -c '^[<>]')"; fi
