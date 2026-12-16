# Scripts de los planos

[English](README.md) · **Español**

Los dos scripts de Python que generan los planos acotados de la memoria del TFG a partir del modelo
de FreeCAD: el plano de conjunto del robot y los planos de despiece de las piezas de la pata
izquierda. Se guardan tal cual se usaron para la memoria (comentarios y nombres en español), así que
algunas rutas por defecto apuntan a la máquina del autor; ver [Rutas](#rutas) antes de ejecutarlos.

> **Estado.** Los scripts se comparten tal como se usaron en el TFG, como punto de partida para quien
> quiera adaptarlos. Sus rutas por defecto son rutas absolutas de la máquina del autor y dependen de
> FreeCAD (`freecadcmd`), `rsvg-convert`, `magick` y la fuente osifont del paquete de FreeCAD, que
> puede no existir según cómo se instale FreeCAD (ver [Requisitos](#requisitos)). Hay que revisar esas
> rutas y herramientas antes de ejecutarlos; no se garantiza que funcionen sin cambios.

| Script | Qué genera | Ficheros de salida |
|---|---|---|
| [`plano_conjunto.py`](plano_conjunto.py) | plano de conjunto del robot: tres vistas (primer diedro: alzado, perfil izquierdo y planta) de las 27 piezas exteriores con la pata en postura nominal, cotas generales, banda de título, escala 1:2,5 y escala gráfica de 100 mm | `fig5_4_plano.svg`, `.png` (300 ppp), `.pdf` |
| [`plano_pieza.py`](plano_pieza.py) | planos de despiece de la pata izquierda: tibia, fémur y biela, cada una en tres vistas a 1:1 con cotas ISO, detalles ocultos y cajetín, en una lámina de 157,5 mm de ancho (el ancho de texto de la memoria) | `figC_2_tibia`, `figC_3_femur`, `figC_4_biela` (`.png` a 300 ppp y `.pdf`) |

Los dos leen [`../cad/CuerpoRobot_ensamblado.FCStd`](../cad/CuerpoRobot_ensamblado.FCStd), una copia
de `CuerpoRobot.FCStd` con la pata izquierda en su postura nominal. Trabajan sobre una copia en una
carpeta temporal y nunca guardan el modelo.

## Cómo funcionan

Los dos tienen dos etapas:

1. **Etapa de FreeCAD** (necesita `freecadcmd`). Abre la copia del modelo, crea una página de
   TechDraw con un grupo de proyecciones en primer diedro (`DrawProjGroup`: Front, Left, Top), hace la
   eliminación de líneas ocultas y saca cada vista en SVG con `TechDraw.viewPartAsSvg`. Además mide el
   modelo: extremos a partir de un teselado fino (0,05 mm, porque `BoundBox` es holgada en caras
   curvas), centros y radios de los agujeros a partir de las caras cilíndricas y espesores a partir de
   las caras planas. Todo se guarda en JSON en la carpeta temporal. `plano_pieza.py` lleva antes cada
   pieza a su propio sistema de referencia (Z = eje entre sus dos agujeros de referencia, Y = espesor)
   con una transformación rígida, para que planos y cilindros sigan siendo exactos.
2. **Etapa de composición** (Python, solo biblioteca estándar). Coloca las vistas, dibuja las cotas
   ISO con los valores medidos (las cotas de TechDraw solo se dibujan con interfaz gráfica), añade el
   cajetín o la banda de título y pasa el SVG a PNG y PDF con `rsvg-convert` y `magick`.

`SOLO_COMPONER=1` se salta la etapa 1 y rehace las láminas con el JSON de la última pasada, en un
segundo; sirve para cambiar la composición sin repetir la eliminación de líneas ocultas.

## Requisitos

- **FreeCAD** con el banco TechDraw, ejecutado sin interfaz con `freecadcmd`. Los scripts se
  escribieron y usaron con FreeCAD 1.1 (paquete de Arch Linux). El modelo se guardó por última vez con
  una versión de desarrollo de FreeCAD 26.3, así que una versión anterior puede no abrirlo.
- **librsvg** (`rsvg-convert`) e **ImageMagick 7** (`magick`) en el `PATH`.
- Los recursos de FreeCAD en **`/usr/share/freecad/`**: los dos scripts copian de ahí la fuente de
  TechDraw `Mod/TechDraw/Resources/fonts/osifont-lgpl3fe.ttf` (a un fontconfig propio, no se instala
  nada) y `plano_conjunto.py` lee además de ahí la plantilla
  `Mod/TechDraw/Templates/ISO/A4_Landscape_blank.svg`. Es donde los deja el paquete de una
  distribución; con un AppImage, un Flatpak u otro prefijo esa ruta no existe y los scripts se paran
  en la copia, así que hay que ajustar la ruta a la instalación.
- Tiempo: unos 75 s `plano_conjunto.py` (líneas ocultas de 27 piezas) y pocos segundos por pieza
  `plano_pieza.py`.

## Cómo se ejecutan

Se ejecutan **con `freecadcmd -c` y `exec`**, no como `freecadcmd script.py`: con FreeCAD 1.1 la
segunda forma puede terminar sin ejecutar el cuerpo del script. Desde la raíz del repositorio:

```bash
# plano de conjunto (escala 1:2,5)
ORIGEN=3d/cad/CuerpoRobot_ensamblado.FCStd OUTDIR=planos SCR=/tmp/vega_conjunto \
  freecadcmd -c "exec(open('3d/scripts/plano_conjunto.py').read())"

# despiece de la pata izquierda: tibia, femur, biela o todas (las tres, por defecto)
PIEZA=todas ORIGEN=3d/cad/CuerpoRobot_ensamblado.FCStd OUTDIR=planos SCR=/tmp/vega_despiece \
  freecadcmd -c "exec(open('3d/scripts/plano_pieza.py').read())"

# solo recomponer, con el JSON de la pasada anterior (sin FreeCAD)
SOLO_COMPONER=1 OUTDIR=planos SCR=/tmp/vega_despiece python3 3d/scripts/plano_pieza.py
```

## Rutas

Los scripts toman todas las rutas de variables de entorno; los valores por defecto son carpetas del
autor y **no** son relativos al repositorio, así que hay que darlas al ejecutar desde un clon.

| Variable | La usa | Por defecto | Qué es |
|---|---|---|---|
| `ORIGEN` | los dos | `/home/guille/Compartidos/TFG/3D/CuerpoRobot_ensamblado.FCStd` | modelo que se lee; en el repositorio es `3d/cad/CuerpoRobot_ensamblado.FCStd` |
| `OUTDIR` | los dos | `/home/guille/Compartidos/TFG/memoria/figuras` | dónde se escriben el PNG y el PDF (se crea si no existe) |
| `SCR` | los dos | `~/.hermes/cache/scratch/fig4` (conjunto), `~/.hermes/cache/scratch/despiece` (pieza) | carpeta temporal: copia del modelo, fuentes, SVG y JSON intermedios |
| `ESCALA` | `plano_conjunto.py` | `0.4` (1:2,5) | escala del plano |
| `PIEZA` | `plano_pieza.py` | `todas` | `tibia`, `femur`, `biela` o `todas` |
| `SOLO_COMPONER` | los dos | sin definir | si se define, se salta la etapa de FreeCAD y reutiliza el JSON de `SCR` |

Las piezas se buscan por su nombre interno de FreeCAD (`Body015` tibia, `Body011` fémur, `Body014`
biela; los 27 objetos exteriores están listados en `plano_conjunto.py`), así que los scripts solo
funcionan con este modelo o con una copia con los mismos nombres de objeto. Si falta alguno, el script
se para con una aserción.

Además de las láminas, la carpeta temporal guarda los valores medidos: `cotas.json` /
`cotas_<pieza>.json` (cada cota dibujada con su valor) y, para la pata, `barras.json` (las longitudes
de las barras del cuadrilátero medidas en el modelo).

## Licencia

MIT, como el resto del repositorio; ver [`../../LICENSE`](../../LICENSE).
