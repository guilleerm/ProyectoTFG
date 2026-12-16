# 3D models and CAD

**English** · [Español](README.es.md)

Mechanical design of VEGA: the STL files that were actually printed for the robot and the FreeCAD
project they come from. File and part names are in Spanish, like the code.

```
3d/
  stl/      printed parts, one STL per part (exported from the FreeCAD project)
  step/     the parts designed for the robot as STEP solids (exported from the FreeCAD project)
  cad/      CuerpoRobot.FCStd — the FreeCAD project with the robot assembly
            CuerpoRobot_ensamblado.FCStd — copy with the left leg in its nominal posture
  scripts/  scripts that generate the dimensioned drawings of the report (see scripts/README.md)
```

## `stl/` — printed parts

These are the STL files used for the parts that were printed and mounted on the robot; no figures,
renders or experiments. They are kept exactly as exported (same names, same bytes). `L` / `R` in a
name means left / right leg; the right leg is the mirror of the left one in the CAD.

| Part | Left | Right | What it is |
|---|---|---|---|
| Femur | `CuerpoRobot-FemurL.stl` | `CuerpoRobot-FemurR.stl` | thigh link |
| Tibia | `CuerpoRobot-TibiaL.stl` | `CuerpoRobot-TibiaR.stl` | lower leg; it also acts as the back cover of the wheel motor |
| Coupler (*biela*) | `CuerpoRobot-BielaL.stl` | `CuerpoRobot-BielaR.stl` | four-bar coupler link |
| Coupler anchor | `CuerpoRobot-AnclajeBielaL.stl` | `CuerpoRobot-AnclajeBielaR.stl` | anchor of the coupler on the body |
| Coupler cross-piece | `CuerpoRobot-BielaTransversalL.stl` | `CuerpoRobot-BielaTransversalR.stl` | cross-piece of the coupler |
| Tibia cross-piece 1 | `CuerpoRobot-TibiaTransversal1L.stl` | `CuerpoRobot-TibiaTransversal1R.stl` | cross-piece of the tibia |
| Tibia cross-piece 2 | `CuerpoRobot-TibiaTransversal2L.stl` | `CuerpoRobot-TibiaTransversal2R.stl` | cross-piece of the tibia |

Wheel (one file per part, printed twice):

| File | What it is |
|---|---|
| `piernaRobotPrueba-rueda.stl` | tyre, Ø80 mm, with tread grooves |
| `piernaRobotPrueba-ruedaChasis.stl` | wheel rim / hub |
| `piernaRobotPrueba-ruedaFijacion.stl` | wheel fixing piece |
| `piernaRobotPrueba-tapaEncoder.stl` | encoder cover |

Body (one of each):

| File | What it is |
|---|---|
| `CuerpoRobot-SoportePlacaPrincipal.stl` | support for the main board |
| `CuerpoRobot-SoportePlacaSecundaria.stl` | support for the secondary board (power distribution and IMU) |
| `CuerpoRobot-SujecionBateria.stl` | battery holder |

> [!NOTE]
> The panels of the body box (base, side walls, front, rear and lid) are not in `stl/`. They are
> in the FreeCAD project and can be exported from it as described below.

### Print settings (from the thesis report)

The thesis report (chapter 5, table 5.3) gives these settings for the printed parts:

| Group | Material | Infill | Layer height |
|---|---|---|---|
| Body and board supports | PLA+ (white) | 25 % gyroid | 0.28 mm |
| Legs (femur, coupler, tibia, coupler anchor, pins) ×2 | PETG (orange) | 25 % gyroid | 0.28 mm |
| Tyre ×2 | TPU | 25 % gyroid | 0.28 mm |
| Rim, fixing piece and encoder cover ×2 | PETG (orange) | 25 % gyroid | 0.28 mm |

Printed on a modified Ender 3 running Klipper, sliced with OrcaSlicer 2.4.2. The report does not
state the nozzle size. The parts are joined with M3 heat-set inserts and M2/M2.5/M3/M4 screws; the
full list is in the report.

## `step/` — STEP models

The 27 parts designed by the author, one solid per file (STEP AP214), for opening or modifying the
parts in any CAD program. They were exported with FreeCAD 26.3 from `cad/CuerpoRobot.FCStd`, each
in its place in the assembly (the same coordinates as the project), and checked by reading each file
back: one valid solid with the volume of the part in the model. Purchased components (servos, motors,
boards, battery, encoder) are not included.

| Group | Files |
|---|---|
| Body box | `CuerpoRobot-Base.step`, `CuerpoRobot-pIZQ.step`, `CuerpoRobot-pDER.step` (side walls), `CuerpoRobot-pFRONTAL.step`, `CuerpoRobot-pTRASERA.step`, `CuerpoRobot-Tapa.step` (lid) |
| Body supports | `CuerpoRobot-SoportePlacaPrincipal.step`, `CuerpoRobot-SoportePlacaSecundaria.step`, `CuerpoRobot-SujecionBateria.step` |
| Legs (`L` and `R` of each) | `CuerpoRobot-Femur*.step`, `CuerpoRobot-Biela*.step`, `CuerpoRobot-AnclajeBiela*.step`, `CuerpoRobot-BielaTransversal*.step`, `CuerpoRobot-Tibia*.step`, `CuerpoRobot-TibiaTransversal1*.step`, `CuerpoRobot-TibiaTransversal2*.step` |
| Wheel (left one; printed twice) | `CuerpoRobot-RuedaL.step` (tyre), `CuerpoRobot-RuedaChasisL.step` (rim), `CuerpoRobot-RuedaFijacionL.step` (fixing piece), `CuerpoRobot-TapaEncoderL.step` (encoder cover) |

## `cad/` — FreeCAD project

`CuerpoRobot.FCStd` is the FreeCAD project of the robot: the body, both legs, the wheels and the
mounted electronics, assembled in the design posture. Open it with [FreeCAD](https://www.freecad.org/)
(it was saved with a FreeCAD 26.3 development build; older versions may not open it correctly). The
left leg is modelled; the right leg is derived from it by symmetry and updates automatically.

`CuerpoRobot_ensamblado.FCStd` is a copy of the project with the left leg moved to its nominal
posture; it is the model the drawing scripts in [`scripts/`](scripts/README.md) read.

### Exporting an STL

1. Open `CuerpoRobot.FCStd` in FreeCAD.
2. In the model tree, select the body of the part (for example `FemurL`).
3. **File → Export…**, choose *STL Mesh (\*.stl)* and save it as `CuerpoRobot-<Part>.stl`.

Mesh resolution can be adjusted under **Edit → Preferences → Import-Export → Mesh Formats**
(maximum deviation) before exporting.

## Licence

The parts designed by the author (the STL files and the models in the FreeCAD project) are released
under the MIT licence of the repository, see [`../LICENSE`](../LICENSE). The FreeCAD project also
contains reference models of purchased components (motors, servos, boards, bearing…) imported from
their manufacturers or third parties; those keep their own terms, see
[`../THIRD_PARTY.md`](../THIRD_PARTY.md).
