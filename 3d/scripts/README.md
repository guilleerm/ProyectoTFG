# Drawing scripts

**English** · [Español](README.es.md)

The two Python scripts that produce the dimensioned technical drawings of the thesis report from the
FreeCAD model: the general arrangement drawing of the robot and the detail drawings of the left-leg
parts. They are kept exactly as they were used for the report (comments and names in Spanish), so
some default paths point to the author's machine; see [Paths](#paths) before running them.

> **Status.** The scripts are shared as they were used for the thesis, as a starting point for anyone
> who wants to adapt them. Their default paths are absolute paths on the author's machine, and they
> depend on FreeCAD (`freecadcmd`), `rsvg-convert`, `magick` and the osifont font from FreeCAD's
> package, which may not exist depending on how FreeCAD is installed (see [Requirements](#requirements)).
> Check those paths and tools before running them; they are not guaranteed to work unchanged.

| Script | What it produces | Output files |
|---|---|---|
| [`plano_conjunto.py`](plano_conjunto.py) | general arrangement drawing of the robot: three views (first-angle projection: front, left, top) of the 27 exterior parts with the leg in its nominal posture, overall dimensions, title band, scale 1:2.5 and a 100 mm graphic scale bar | `fig5_4_plano.svg`, `.png` (300 ppi), `.pdf` |
| [`plano_pieza.py`](plano_pieza.py) | detail drawings of the left leg: tibia, femur and coupler (*biela*), each in three views at 1:1 with ISO dimensions, hidden features and title block, on a 157.5 mm wide sheet (the text width of the report) | `figC_2_tibia`, `figC_3_femur`, `figC_4_biela` (`.png` 300 ppi and `.pdf`) |

Both read [`../cad/CuerpoRobot_ensamblado.FCStd`](../cad/CuerpoRobot_ensamblado.FCStd), a copy of
`CuerpoRobot.FCStd` with the left leg posed in its nominal posture. They work on a copy of it in a
scratch folder and never save the model.

## How they work

Both run in two stages:

1. **FreeCAD stage** (needs `freecadcmd`). Opens the model copy, builds a TechDraw page with a
   first-angle projection group (`DrawProjGroup`: Front, Left, Top), runs the hidden-line removal and
   takes each view as SVG with `TechDraw.viewPartAsSvg`. It also measures the model: extents from a
   fine tessellation (0.05 mm, because `BoundBox` is loose on curved faces), hole centres and radii
   from the cylindrical faces, thicknesses from the planar faces. Everything is stored as JSON in the
   scratch folder. `plano_pieza.py` first moves each part to its own frame (Z = axis between its two
   reference holes, Y = thickness) with a rigid transform, so planes and cylinders stay exact.
2. **Composition stage** (plain Python, standard library only). Lays out the views, draws the ISO
   dimensions from the measured values (TechDraw's own dimensions only render with the GUI), adds the
   title block or band, and converts the SVG to PNG and PDF with `rsvg-convert` and `magick`.

`SOLO_COMPONER=1` skips stage 1 and recomposes the sheets from the JSON of the last run, in about a
second; useful to change the layout without repeating the hidden-line removal.

## Requirements

- **FreeCAD** with the TechDraw workbench, run headless with `freecadcmd`. The scripts were written
  and used with FreeCAD 1.1 (Arch Linux package). The model was last saved with a FreeCAD 26.3
  development build, so an older version may not open it.
- **librsvg** (`rsvg-convert`) and **ImageMagick 7** (`magick`) on the `PATH`.
- FreeCAD's resources at **`/usr/share/freecad/`**: both scripts copy the TechDraw font
  `Mod/TechDraw/Resources/fonts/osifont-lgpl3fe.ttf` from there (into a private fontconfig, nothing
  is installed), and `plano_conjunto.py` also reads the template
  `Mod/TechDraw/Templates/ISO/A4_Landscape_blank.svg` from there. This is where a distribution
  package puts them; with an AppImage, Flatpak or another prefix that path does not exist and the
  scripts stop at the copy, so the path has to be adjusted to the installation.
- Run time: about 75 s for `plano_conjunto.py` (hidden-line removal of 27 parts) and a few seconds
  per part for `plano_pieza.py`.

## Running them

Run them **with `freecadcmd -c` and `exec`**, not as `freecadcmd script.py`: with FreeCAD 1.1 the
second form can return without running the script body. From the root of the repository:

```bash
# general arrangement drawing (scale 1:2.5)
ORIGEN=3d/cad/CuerpoRobot_ensamblado.FCStd OUTDIR=planos SCR=/tmp/vega_conjunto \
  freecadcmd -c "exec(open('3d/scripts/plano_conjunto.py').read())"

# detail drawings of the left leg: tibia, femur, biela or todas (all three, default)
PIEZA=todas ORIGEN=3d/cad/CuerpoRobot_ensamblado.FCStd OUTDIR=planos SCR=/tmp/vega_despiece \
  freecadcmd -c "exec(open('3d/scripts/plano_pieza.py').read())"

# recompose only, from the JSON of the previous run (no FreeCAD needed)
SOLO_COMPONER=1 OUTDIR=planos SCR=/tmp/vega_despiece python3 3d/scripts/plano_pieza.py
```

## Paths

The scripts take every path from environment variables; the defaults are the author's folders and
are **not** relative to the repository, so set them when running from a clone.

| Variable | Used by | Default | Meaning |
|---|---|---|---|
| `ORIGEN` | both | `/home/guille/Compartidos/TFG/3D/CuerpoRobot_ensamblado.FCStd` | model to read; in the repository it is `3d/cad/CuerpoRobot_ensamblado.FCStd` |
| `OUTDIR` | both | `/home/guille/Compartidos/TFG/memoria/figuras` | where the PNG and PDF are written (created if missing) |
| `SCR` | both | `~/.hermes/cache/scratch/fig4` (conjunto), `~/.hermes/cache/scratch/despiece` (pieza) | scratch folder: model copy, fonts, intermediate SVG and JSON |
| `ESCALA` | `plano_conjunto.py` | `0.4` (1:2.5) | drawing scale |
| `PIEZA` | `plano_pieza.py` | `todas` | `tibia`, `femur`, `biela` or `todas` |
| `SOLO_COMPONER` | both | unset | if set, skip the FreeCAD stage and reuse the JSON in `SCR` |

The parts are looked up by their internal FreeCAD names (`Body015` tibia, `Body011` femur, `Body014`
coupler; the 27 exterior objects are listed in `plano_conjunto.py`), so the scripts only work on this
model or a copy of it with the same object names. Each script stops with an assertion if one of them
is missing.

Besides the final sheets, the scratch folder keeps the measured values: `cotas.json` /
`cotas_<part>.json` (every dimension drawn, with its value) and, for the leg, `barras.json` (the
four-bar link lengths measured on the model).

## Licence

MIT, like the rest of the repository; see [`../../LICENSE`](../../LICENSE).
