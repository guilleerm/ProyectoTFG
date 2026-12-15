#!/usr/bin/env python3
"""Banner del README (assets/banner.svg), versión minimalista «cartel de producto».

Inspirado en los carteles de producto de Sony de 1999-2004: un único color de
fondo plano (tinta casi negra cálida), mucho aire, el producto como héroe
—dibujado como el alzado de un plano de conjunto CAD: line art crema de trazo
fino, sin rellenos, sin cotas ni rótulos—, logotipo pequeño arriba a la
izquierda y detalles tipográficos diminutos. Paleta: fondo + crema, naranja y lima.

Todo es vectorial y autónomo: el texto se convierte a trazados con fontTools
reutilizando Fuente/cargar() de generar.py; no hay <text>, <image> ni fuentes.

Uso:
    python assets/fuente/banner_minimal.py [--inter /ruta/Inter.ttc]
                                           [--mono /ruta/DejaVuSansMono-Bold.ttf]
                                           [--mono-fino /ruta/DejaVuSansMono.ttf]

generar.py también llama a banner() de este módulo al regenerar la identidad.
"""
import argparse
import math
import pathlib
import sys

from fontTools.ttLib import TTFont

AQUI = pathlib.Path(__file__).resolve().parent
ASSETS = AQUI.parent
sys.path.insert(0, str(AQUI))

from generar import Fuente, cargar  # noqa: E402

W, H = 1280, 400

# ---- Paleta (fondo + tres colores) ----------------------------------------
FONDO = "#15100c"    # tinta casi negra cálida, plana
CREMA = "#f3e6cc"    # texto, logotipo, puntos de la rejilla
NARANJA = "#f34402"  # punto (2,3) del ojo y banda de rodadura
LIMA = "#d8f23a"     # un único acento tipográfico: «OPEN SOURCE»

# Ojo derecho: rejilla 4 x 4, punto encendido en fila 2 / columna 3 (1-indexado)
REJILLA_N = 4
REJILLA_ROJO = (2, 3)


def n(v):
    return f"{v:.1f}".rstrip("0").rstrip(".")


# ---------------------------------------------------------------------------
# Robot: alzado frontal en line art, como el plano de conjunto de la memoria
# (fig. 5.4) pero sin cotas ni rótulos. Coordenadas en mm: x desde el eje de
# simetría (positivo hacia la derecha), y desde el suelo (positivo hacia
# arriba); robot() las lleva a píxeles. Sin rellenos de color: las piezas se
# rellenan con el fondo para tapar las líneas ocultas de las que hay detrás.
# ---------------------------------------------------------------------------

def defs():
    return '''<defs>
<filter id="fGrano" x="0" y="0" width="100%" height="100%">
 <feTurbulence type="fractalNoise" baseFrequency=".9" numOctaves="2" seed="7" result="r"/>
 <feColorMatrix in="r" type="matrix" values="0 0 0 0 1  0 0 0 0 .95  0 0 0 0 .85  0 0 0 .9 -.38"/>
</filter>
</defs>'''


class Plano:
    """Acumula primitivas en mm y las emite en píxeles del banner."""

    def __init__(self, cx, suelo, esc):
        self.cx, self.suelo, self.esc = cx, suelo, esc
        self.o = []

    def X(self, x):
        return n(self.cx + x * self.esc)

    def Y(self, y):
        return n(self.suelo - y * self.esc)

    def L(self, v):
        return n(v * self.esc)

    def _estilo(self, trazo, ancho, relleno):
        return (f'fill="{relleno or "none"}" stroke="{trazo}" stroke-width="{ancho}"')

    def rect(self, x0, y0, x1, y1, r=0, trazo=CREMA, ancho=1.1, relleno=FONDO):
        x0, x1 = min(x0, x1), max(x0, x1)
        y0, y1 = min(y0, y1), max(y0, y1)
        rr = f' rx="{self.L(r)}"' if r else ""
        self.o.append(f'<rect x="{self.X(x0)}" y="{self.Y(y1)}" width="{self.L(x1 - x0)}" '
                      f'height="{self.L(y1 - y0)}"{rr} {self._estilo(trazo, ancho, relleno)}/>')

    def circ(self, x, y, r, trazo=CREMA, ancho=1.1, relleno=FONDO):
        self.o.append(f'<circle cx="{self.X(x)}" cy="{self.Y(y)}" r="{self.L(r)}" '
                      f'{self._estilo(trazo, ancho, relleno)}/>')

    def elipse(self, x, y, rx, ry, trazo=CREMA, ancho=1.1, relleno=FONDO):
        self.o.append(f'<ellipse cx="{self.X(x)}" cy="{self.Y(y)}" rx="{self.L(rx)}" ry="{self.L(ry)}" '
                      f'{self._estilo(trazo, ancho, relleno)}/>')

    def linea(self, pts, trazo=CREMA, ancho=1.1, cerrar=False, relleno=None, extra=""):
        d = "M" + "L".join(f"{self.X(x)} {self.Y(y)}" for x, y in pts) + ("Z" if cerrar else "")
        self.o.append(f'<path d="{d}" {self._estilo(trazo, ancho, relleno)}{extra}/>')

    def capsula(self, a, b, w, trazo=CREMA, ancho=1.1, relleno=FONDO):
        """Barra de extremos redondos (eslabón) de a a b y anchura w."""
        (x0, y0), (x1, y1) = a, b
        L = math.hypot(x1 - x0, y1 - y0)
        ux, uy = (x1 - x0) / L, (y1 - y0) / L
        px, py = -uy * w / 2, ux * w / 2
        r = self.L(w / 2)
        # en píxeles el eje y está invertido: el barrido de los arcos se invierte
        d = (f"M{self.X(x0 + px)} {self.Y(y0 + py)}L{self.X(x1 + px)} {self.Y(y1 + py)}"
             f"A{r} {r} 0 0 0 {self.X(x1 - px)} {self.Y(y1 - py)}"
             f"L{self.X(x0 - px)} {self.Y(y0 - py)}A{r} {r} 0 0 0 {self.X(x0 + px)} {self.Y(y0 + py)}Z")
        self.o.append(f'<path d="{d}" {self._estilo(trazo, ancho, relleno)}/>')

    def svg(self):
        return f'<g stroke-linejoin="round" stroke-linecap="round">{"".join(self.o)}</g>'


# Grosores de línea en px (uniformes, como en un plano)
T_CONTORNO = 1.25
T_DETALLE = 0.9


def pata(P, s):
    """Pata de cuatro barras de un lado (s = +1 derecha, -1 izquierda)."""
    t, d = T_CONTORNO, T_DETALLE
    # cables: del lateral del cuerpo al motor (detrás de todo)
    for i, k in enumerate((0, 2.6)):
        x0 = 90 + k
        P.o.append(
            f'<path d="M{P.X(s * x0)} {P.Y(150 - i * 3)}C{P.X(s * (x0 + 16))} {P.Y(130)} '
            f'{P.X(s * (x0 + 2))} {P.Y(92)} {P.X(s * (x0 + 9 + k))} {P.Y(76)}" '
            f'fill="none" stroke="{CREMA}" stroke-width="{d}" opacity=".55"/>')
    # eslabón trasero (paralelo del cuatro barras, asoma por fuera)
    P.capsula((s * 108, 190), (s * 117, 113), 6.5, ancho=d)
    # eslabón superior (muslo)
    P.capsula((s * 99, 194), (s * 106, 110), 10, ancho=t)
    P.linea([(s * 99, 186), (s * 105.2, 118)], ancho=d, extra=' opacity=".5"')
    # bisagra superior: bloque atornillado al lateral, con perno pasante
    P.rect(s * 92, 184, s * 110, 204, r=1.5, ancho=t)
    P.rect(s * 110, 189.5, s * 116, 198.5, r=0.8, ancho=d)      # cabeza del perno
    P.linea([(s * 116, 192), (s * 118.5, 192), (s * 118.5, 196), (s * 116, 196)], ancho=d)
    P.circ(s * 101, 194, 3.6, ancho=d)
    P.circ(s * 101, 194, 1.3, ancho=d)
    # eslabón inferior (tibia) hasta el soporte del motor
    P.capsula((s * 107, 112), (s * 111, 58), 13, ancho=t)
    P.rect(s * (107 - 2.6), 92, s * (108.5 + 2.6), 76, r=1.3, ancho=d)   # ranura de aligeramiento
    # rodilla: cilindro (perno) que atraviesa los dos eslabones
    P.rect(s * 98, 108, s * 121, 116, r=2, ancho=t)
    P.linea([(s * 102, 108), (s * 102, 116)], ancho=d)
    P.linea([(s * 117, 108), (s * 117, 116)], ancho=d)
    P.circ(s * 109.5, 112, 1.6, ancho=d)
    # soporte del motor
    P.rect(s * 99, 74, s * 119, 64, r=1.5, ancho=t)
    P.circ(s * 104, 69, 1.4, ancho=d)
    P.circ(s * 114, 69, 1.4, ancho=d)
    # motor (cilindro visto de lado): carcasa, aletas y tapa
    P.rect(s * 101, 64, s * 120, 18, r=2.5, ancho=t)
    for yy in (56, 48, 40, 32, 26):
        P.linea([(s * 103.5, yy), (s * 117.5, yy)], ancho=d, extra=' opacity=".7"')
    P.rect(s * 104, 18, s * 117, 13.5, r=1, ancho=d)
    # rueda Ø80 girada (cara exterior a la vista): goma, llanta, buje y tornillos
    cx, cy = s * 127, 40
    P.elipse(cx - s * 4.5, cy, 9.5, 40, ancho=t)                  # canto interior de la goma
    P.linea([(cx - s * 4.5, 80), (cx, 80)], ancho=t)
    P.linea([(cx - s * 4.5, 0), (cx, 0)], ancho=t)
    P.elipse(cx, cy, 9.5, 40, trazo=NARANJA, ancho=t)             # banda de rodadura
    P.elipse(cx, cy, 8, 34, ancho=d)                              # talón / llanta
    for k in range(20):                                           # tacos de la goma
        a = 2 * math.pi * k / 20
        P.linea([(cx + s * 8 * math.cos(a), cy + 34 * math.sin(a)),
                 (cx + s * 9.5 * math.cos(a), cy + 40 * math.sin(a))], ancho=d, extra=' opacity=".75"')
    P.elipse(cx + s * 0.6, cy, 5.8, 24, ancho=d)                  # aro de la llanta
    P.elipse(cx + s * 1, cy, 3.4, 12.5, ancho=d)                  # buje
    P.elipse(cx + s * 1.2, cy, 1.4, 4.5, ancho=d)                 # eje
    for a in (45, 135, 225, 315):                                 # tornillos del buje
        r = math.radians(a)
        P.elipse(cx + s * (1 + 4.7 * math.cos(r)), cy + 18 * math.sin(r), 0.75, 2.4, ancho=d)


def cuerpo(P):
    t, d = T_CONTORNO, T_DETALLE
    # placas laterales (más altas que la tapa)
    for s in (-1, 1):
        P.rect(s * 86, 120, s * 93, 212, r=1.2, ancho=t)
        P.circ(s * 89.5, 204, 1.3, ancho=d)
        P.circ(s * 89.5, 128, 1.3, ancho=d)
    # panel frontal y canto inferior (doble línea)
    P.rect(-86, 120, 86, 194, ancho=t)
    P.linea([(-86, 124.5), (86, 124.5)], ancho=d)
    # tapa: canto frontal con ranuras de ventilación
    P.rect(-86, 194, 86, 208, ancho=t)
    for i in range(10):
        x = -40.5 + i * 9
        P.rect(x - 1.4, 197.5, x + 1.4, 204.5, r=1.4, ancho=d)
    # interruptor sobre la tapa (marco + balancín)
    P.rect(-64, 208, -42, 211, r=0.6, ancho=d)
    P.linea([(-61, 211), (-59, 216.5), (-47, 216.5), (-45, 211)], ancho=t)
    P.linea([(-53, 211), (-53, 216.5)], ancho=d)
    # ojo izquierdo: anillo de 12 agujeros
    ex, ey = -33, 164
    for k in range(12):
        a = math.radians(k * 30)
        P.circ(ex + 14 * math.cos(a), ey + 14 * math.sin(a), 1.75, ancho=d)
    # ojo derecho: rejilla 4 x 4, (fila 2, col 3) en naranja
    gx, gy, p = 20, 176.5, 8.3
    for f in range(REJILLA_N):
        for c in range(REJILLA_N):
            if (f + 1, c + 1) == REJILLA_ROJO:
                P.circ(gx + c * p, gy - f * p, 1.9, trazo=NARANJA, ancho=d, relleno=NARANJA)
            else:
                P.circ(gx + c * p, gy - f * p, 1.75, ancho=d)
    # dos pares de ranuras verticales
    for x in (-70, -63.5, 63.5, 70):
        P.rect(x - 1.7, 132, x + 1.7, 145, r=1.7, ancho=d)
    # boca: ranura central partida
    P.rect(-30, 135.5, 30, 141, r=2.75, ancho=d)
    P.linea([(0, 135.5), (0, 141)], ancho=d)


def robot(cx, suelo, esc):
    """Alzado del robot con el eje en x = cx y el suelo en y = suelo (px)."""
    P = Plano(cx, suelo, esc)
    for s in (-1, 1):
        pata(P, s)
    cuerpo(P)
    # línea de suelo, como la línea de referencia del plano
    P.linea([(-150, 0), (150, 0)], ancho=T_DETALLE, extra=' opacity=".35"')
    return P.svg()


# ---------------------------------------------------------------------------
# Tipografía
# ---------------------------------------------------------------------------

def rejilla_puntos(x, y, lado, color=CREMA):
    """Rejilla 4 x 4 del ojo derecho (cuadrado de `lado` px con esquina en x, y)."""
    p = lado / (REJILLA_N - 1)
    r = lado * 0.085
    o = []
    for f in range(REJILLA_N):
        for c in range(REJILLA_N):
            col = NARANJA if (f + 1, c + 1) == REJILLA_ROJO else color
            o.append(f'<circle cx="{n(x + c * p)}" cy="{n(y + f * p)}" r="{n(r)}" fill="{col}"/>')
    return "".join(o)


def banner(F, mono_fino=None):
    mf = mono_fino or F["mono"]
    c = [f'<rect width="{W}" height="{H}" fill="{FONDO}"/>', defs()]
    # grano de impresión (sutil, mismo color: no cambia el fondo)
    c.append(f'<rect width="{W}" height="{H}" filter="url(#fGrano)" opacity=".06"/>')

    # producto: alzado en line art, grande y descentrado a la derecha
    c.append(robot(790, 366, 1.52))

    # logotipo arriba a la izquierda (mismo dibujo, escalado)
    x0, base = 64, 104
    tam, k = 104, 0.46
    aw = F["black"].ancho("V.E.G.A", tam, 4) * k
    c.append(f'<g transform="translate({x0} {base}) scale({k})">'
             f'<path d="{F["black"].path("V.E.G.A", 0, 0, tam, 4)}" fill="{CREMA}"/></g>')
    cap = 0.727 * tam * k          # altura de mayúscula de Inter Display
    gx = x0 + aw + 22
    c.append(rejilla_puntos(gx + cap * 0.085, base - cap + cap * 0.085, cap * 0.83))

    # una línea + microtexto de catálogo, abajo a la izquierda
    c.append(f'<path d="{F["medium"].path("Wheel-legged biped robot.", x0 + 2, 318, 19, 0.2)}" fill="{CREMA}"/>')
    c.append(f'<path d="{mf.path("ESP32-S3 - ESP-IDF - FOC", x0 + 2, 344, 10.5, 0.6)}" fill="{CREMA}" opacity=".55"/>')

    # pie, abajo a la derecha, en lima
    c.append(f'<path d="{mf.path("OPEN SOURCE", W - 64, 344, 10.5, 0.8, ancla="end")}" fill="{LIMA}"/>')

    titulo = "VEGA — wheel-legged biped robot, front elevation line drawing (ESP32-S3, ESP-IDF, FOC). Open source."
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
            f'role="img" aria-label="{titulo}"><title>{titulo}</title>{"".join(c)}</svg>\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--inter", default="/usr/share/fonts/inter/Inter.ttc")
    ap.add_argument("--mono", default="/usr/share/fonts/TTF/DejaVuSansMono-Bold.ttf")
    ap.add_argument("--mono-fino", default="/usr/share/fonts/TTF/DejaVuSansMono.ttf")
    ap.add_argument("-o", "--salida", type=pathlib.Path, default=ASSETS / "banner.svg")
    a = ap.parse_args()
    F = cargar(a.inter, a.mono)
    fino = Fuente(TTFont(a.mono_fino)) if pathlib.Path(a.mono_fino).exists() else None
    a.salida.write_text(banner(F, fino))
    print("ok:", a.salida, f"{a.salida.stat().st_size / 1024:.1f} KB")


if __name__ == "__main__":
    main()
