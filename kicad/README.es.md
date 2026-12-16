# Proyecto de KiCad

[English](README.md) · **Español**

Proyecto de KiCad de la placa de control y potencia de VEGA, montada sobre una placa perforada
(*perfboard*) de prototipado. Va en un único zip, [`perfboard_test_kicad.zip`](perfboard_test_kicad.zip).

## Contenido del zip

Los ficheros están directamente en la raíz del zip (sin carpeta contenedora):

| Fichero | Qué es |
|---|---|
| `perfboard_test.kicad_pro` | fichero de proyecto de KiCad — es el que hay que abrir |
| `perfboard_test.kicad_sch` | esquemático de la placa, tal como se cableó |
| `perfboard_test.kicad_pcb` | diseño de la placa (PCB) |
| `perfboard_test.kicad_prl` | ajustes locales del proyecto (estado de la vista) |
| `perfboard_anexoB.kicad_sch` | copia del esquemático con el cajetín rellenado; es el esquemático del anexo B de la memoria |
| `fp-lib-table` | tabla de librerías de huellas del proyecto; apunta a `${KIPRJMOD}/perfboard.pretty` |
| `perfboard.pretty/` | librería local de huellas (`Sin título.kicad_mod`) |

El esquemático tiene 29 conectores, J1–J19 y J22–J31 (no hay J20 ni J21); el anexo B de la memoria
mantiene las mismas referencias y da la asignación de pines.

## Cómo abrirlo

1. Descomprime `perfboard_test_kicad.zip` en una carpeta vacía.
2. Abre `perfboard_test.kicad_pro` con [KiCad](https://www.kicad.org/).

Los ficheros se guardaron con **KiCad 10.0** (`generator_version "10.0"` en el `.kicad_sch` y el
`.kicad_pcb`); las versiones anteriores no los abren. La librería local de huellas se carga a través
de `fp-lib-table`, así que `perfboard.pretty/` tiene que quedar junto al proyecto.

Las copias de seguridad automáticas de KiCad (`perfboard_test-backups/`) no se incluyen.

## Licencia

El esquemático y el diseño de la placa son obra del autor y se publican bajo la licencia MIT del
repositorio, ver [`../LICENSE`](../LICENSE). Los componentes de terceros mantienen sus propios
términos, ver [`../THIRD_PARTY.es.md`](../THIRD_PARTY.es.md).
