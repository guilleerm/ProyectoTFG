# Identidad visual de VEGA

[English](README.md) · **Español**

| Fichero | Uso |
|---|---|
| `banner.svg` | cabecera del README (1280 × 400), generada por `fuente/banner_minimal.py` |
| `vega-logo.svg` | logotipo cuadrado / avatar (256 × 256) |
| `vega-wordmark.svg` | logotipo «V.E.G.A», dibujado como la placa trasera impresa del robot |
| `social-preview.png` | vista previa social de GitHub (1280 × 640) |
| `../docs/img/*.jpg` | fotos del prototipo, redimensionadas para la web |

**Banner.** Un «cartel de producto» minimalista al estilo de los anuncios impresos de Sony de
1999–2004: un único fondo plano de tinta cálida `#15100C` (con un grano de impresión tenue),
el robot como protagonista, dibujado como un plano de conjunto en isométrica real (30°) — trazo
fino color crema, sin rellenos de color, líneas ocultas tapadas por caras rellenas con el color del
fondo, sin cotas —, con la geometría tomada del plano de conjunto de la memoria del TFG (fig. 5.4).
Una retícula isométrica de puntos tenue (la misma malla de 30° que el dibujo, difuminada radialmente)
sirve de base al robot, que es un 15 % más grande que antes y está centrado en vertical. A la
izquierda, un bloque centrado en vertical: el logotipo «V.E.G.A.» junto a la retícula de 4 × 4 puntos
del ojo derecho del robot (encendido el punto de la fila 2 / columna 3), una línea fina, una línea
corta de texto y la línea de catálogo «ESP32-S3 - ESP-IDF - FOC» en crema con separadores lima; en el
robot, los agujeros 1–5 del anillo del ojo izquierdo (contados en sentido antihorario desde el de
arriba) y la mitad izquierda de la ranura de la boca van en naranja. A la derecha, «OPEN SOURCE» en
una sola línea girada 90° (se lee de abajo arriba) dentro de una insignia con contorno fino lima,
centrada respecto al robot. Solo tres colores sobre el fondo: crema `#F3E6CC`, naranja `#F34402` y
lima `#D8F23A`. Para regenerar solo el banner:
`python assets/fuente/banner_minimal.py` (Inter + DejaVu Sans Mono).

**Resto de piezas.** Colores: naranja `#FF5A1F` (patas y ruedas), blanco `#F4F5F7` (cuerpo),
tinta `#14181F`, fondo `#0D1117 → #1B2230`. Fuente: Inter (convertida a trazados, así los SVG no
dependen de las fuentes instaladas). Cada pieza lleva su propio fondo, de modo que se lee bien en los
temas claro y oscuro de GitHub.

Para regenerarlo todo:

```bash
pip install fonttools
python assets/fuente/generar.py      # necesita Inter, rsvg-convert e ImageMagick
```
