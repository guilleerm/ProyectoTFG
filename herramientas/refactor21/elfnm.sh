#!/bin/bash
TC=~/.platformio/packages/toolchain-xtensa-esp-elf/bin
$TC/xtensa-esp32s3-elf-nm -S -C --defined-only /home/guille/Documentos/PlatformIO/Projects/ProyectoTFG/.pio/build/esp32-s3-devkitm-1/firmware.elf | awk 'NF>=4 && $3 ~ /[tTdDbBrR]/ {s=$2; $1="";$2="";$3=""; print substr($0,4) "\t" s}' | sort > $1
