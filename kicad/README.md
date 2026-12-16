# KiCad project

**English** · [Español](README.es.md)

KiCad project of VEGA's control and power board, built on a perfboard (prototyping board). It is
shipped as a single zip, [`perfboard_test_kicad.zip`](perfboard_test_kicad.zip). File names are in
Spanish, like the code.

## Contents of the zip

The files sit directly at the root of the zip (no top-level folder):

| File | What it is |
|---|---|
| `perfboard_test.kicad_pro` | KiCad project file — open this one |
| `perfboard_test.kicad_sch` | schematic of the board, as it was wired |
| `perfboard_test.kicad_pcb` | board layout |
| `perfboard_test.kicad_prl` | local project settings (view state) |
| `perfboard_anexoB.kicad_sch` | copy of the schematic with the title block filled in, used for the schematic in appendix B of the thesis report |
| `fp-lib-table` | project footprint library table; points to `${KIPRJMOD}/perfboard.pretty` |
| `perfboard.pretty/` | local footprint library (`Sin título.kicad_mod`) |

The schematic has 29 connectors, J1–J19 and J22–J31 (there is no J20 or J21); appendix B of the
thesis report keeps the same references and gives the pin assignment.

## Opening it

1. Unzip `perfboard_test_kicad.zip` into an empty folder.
2. Open `perfboard_test.kicad_pro` with [KiCad](https://www.kicad.org/).

The files were saved with **KiCad 10.0** (`generator_version "10.0"` in the `.kicad_sch` and
`.kicad_pcb`); older versions will not open them. The local footprint library is loaded through
`fp-lib-table`, so keep `perfboard.pretty/` next to the project.

KiCad's automatic backups (`perfboard_test-backups/`) are not included.

## Licence

The schematic and the board layout are the author's work and are released under the MIT licence
of the repository, see [`../LICENSE`](../LICENSE). Third-party components keep their own terms,
see [`../THIRD_PARTY.md`](../THIRD_PARTY.md).
