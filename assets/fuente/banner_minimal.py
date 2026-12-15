#!/usr/bin/env python3
"""Banner del README (assets/banner.svg), versión minimalista «cartel de producto».

Inspirado en los carteles de producto de Sony de 1999-2004: un único color de
fondo plano (tinta casi negra cálida), mucho aire, el producto como héroe
fotográfico, logotipo pequeño arriba a la izquierda y detalles tipográficos
diminutos. Paleta: fondo + crema, naranja y lima (más blancos/negros del robot).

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
NARANJA = "#f34402"  # PLA de patas y ruedas, punto (2,3) del ojo
LIMA = "#d8f23a"     # un único acento: cable y «now on GitHub»

# Tonos del robot (blanco/crema y negros, sombreados de la misma pieza)
CASCO_LUZ = "#fbf8f1"
CASCO = "#ece6da"
CASCO_SOMBRA = "#bdb4a5"
CASCO_OSC = "#8a8174"
NAR_LUZ = "#ff7a3f"
NAR_SOMBRA = "#9e2c00"
NAR_OSC = "#5e1a00"
NEGRO = "#0b0806"
GOMA = "#1d1814"

# Ojo derecho: rejilla 4 x 4, punto encendido en fila 2 / columna 3 (1-indexado)
REJILLA_N = 4
REJILLA_ROJO = (2, 3)


def n(v):
    return f"{v:.1f}".rstrip("0").rstrip(".")


# ---------------------------------------------------------------------------
# Robot (coordenadas en el marco de la foto frontal, ~1400 x 1050 px)
# ---------------------------------------------------------------------------

def defs():
    return f'''<defs>
<linearGradient id="gFrente" x1="0" y1="0" x2="1" y2="1">
 <stop offset="0" stop-color="{CASCO_LUZ}"/><stop offset=".55" stop-color="{CASCO}"/><stop offset="1" stop-color="{CASCO_SOMBRA}"/>
</linearGradient>
<linearGradient id="gTapa" x1="0" y1="0" x2="0" y2="1">
 <stop offset="0" stop-color="#ffffff"/><stop offset="1" stop-color="{CASCO}"/>
</linearGradient>
<linearGradient id="gLateral" x1="0" y1="0" x2="1" y2="0">
 <stop offset="0" stop-color="{CASCO}"/><stop offset="1" stop-color="{CASCO_SOMBRA}"/>
</linearGradient>
<linearGradient id="gLateralD" x1="0" y1="0" x2="1" y2="0">
 <stop offset="0" stop-color="{CASCO_SOMBRA}"/><stop offset="1" stop-color="{CASCO_OSC}"/>
</linearGradient>
<linearGradient id="gNar" x1="0" y1="0" x2="1" y2="0">
 <stop offset="0" stop-color="{NAR_SOMBRA}"/><stop offset=".35" stop-color="{NARANJA}"/>
 <stop offset=".6" stop-color="{NAR_LUZ}"/><stop offset="1" stop-color="{NAR_SOMBRA}"/>
</linearGradient>
<linearGradient id="gNarV" x1="0" y1="0" x2="0" y2="1">
 <stop offset="0" stop-color="{NAR_LUZ}"/><stop offset=".5" stop-color="{NARANJA}"/><stop offset="1" stop-color="{NAR_SOMBRA}"/>
</linearGradient>
<radialGradient id="gHueco" cx=".5" cy=".5" r=".6">
 <stop offset="0" stop-color="#ff5a14"/><stop offset=".6" stop-color="#7a1c00"/><stop offset="1" stop-color="{NEGRO}"/>
</radialGradient>
<radialGradient id="gPunto" cx=".5" cy=".5" r=".5">
 <stop offset="0" stop-color="#ffd2b0"/><stop offset=".45" stop-color="{NARANJA}"/><stop offset="1" stop-color="{NAR_SOMBRA}"/>
</radialGradient>
<radialGradient id="gSombra" cx=".5" cy=".5" r=".5">
 <stop offset="0" stop-color="#000" stop-opacity=".75"/><stop offset="1" stop-color="#000" stop-opacity="0"/>
</radialGradient>
<filter id="fGrano" x="0" y="0" width="100%" height="100%">
 <feTurbulence type="fractalNoise" baseFrequency=".9" numOctaves="2" seed="7" result="r"/>
 <feColorMatrix in="r" type="matrix" values="0 0 0 0 1  0 0 0 0 .95  0 0 0 0 .85  0 0 0 .9 -.38"/>
</filter>
<filter id="fBlur" x="-20%" y="-50%" width="140%" height="200%"><feGaussianBlur stdDeviation="10"/></filter>
<filter id="fBlur2" x="-50%" y="-50%" width="200%" height="200%"><feGaussianBlur stdDeviation="2.5"/></filter>
</defs>'''


def rueda(cx, cy, lado):
    """Rueda con algo de caída: cara de la llanta naranja hacia fuera, banda de
    goma negra y buje interior, más el motor (cilindro naranja) hacia dentro."""
    s = -1 if lado == "izq" else 1   # hacia fuera
    o = []
    # motor
    mx = cx - s * 112
    o.append(f'<rect x="{n(mx - 52)}" y="{n(cy - 100)}" width="104" height="200" rx="14" fill="url(#gNar)"/>')
    o.append(f'<ellipse cx="{n(mx - s * 52)}" cy="{n(cy)}" rx="14" ry="100" fill="{NAR_SOMBRA}"/>')
    o.append(f'<path d="M{n(mx - 52)} {n(cy - 30)}H{n(mx + 52)}M{n(mx - 52)} {n(cy + 30)}H{n(mx + 52)}" '
             f'stroke="{NAR_OSC}" stroke-width="3" opacity=".45"/>')
    # buje interior (entre motor y goma)
    o.append(f'<ellipse cx="{n(cx - s * 40)}" cy="{n(cy)}" rx="30" ry="150" fill="url(#gNar)"/>')
    # banda de goma
    o.append(f'<ellipse cx="{n(cx - s * 8)}" cy="{n(cy)}" rx="48" ry="180" fill="{NEGRO}"/>')
    for k in range(-8, 9):
        yy = cy + k * 20
        f = math.sqrt(max(0, 1 - ((yy - cy) / 176) ** 2))
        x1 = cx - s * 8 - s * 44 * f
        o.append(f'<path d="M{n(x1)} {n(yy)}h{n(s * 18 * f)}" stroke="{GOMA}" stroke-width="7" stroke-linecap="round"/>')
    o.append(f'<path d="M{n(cx - s * 40)} {n(cy - 150)}Q{n(cx - s * 62)} {n(cy)} {n(cx - s * 40)} {n(cy + 150)}" '
             f'fill="none" stroke="#3a312a" stroke-width="4" opacity=".9"/>')
    # cara exterior de la llanta
    hx = cx + s * 22
    o.append(f'<ellipse cx="{n(hx)}" cy="{n(cy)}" rx="44" ry="164" fill="url(#gNar)"/>')
    o.append(f'<ellipse cx="{n(hx + s * 8)}" cy="{n(cy)}" rx="30" ry="118" fill="{NAR_SOMBRA}" opacity=".5"/>')
    o.append(f'<ellipse cx="{n(hx + s * 12)}" cy="{n(cy)}" rx="22" ry="88" fill="url(#gNarV)"/>')
    for a in (-60, 0, 60, 120, 180, 240):
        yy = cy + 62 * math.sin(math.radians(a))
        xx = hx + s * 12 + 9 * math.cos(math.radians(a))
        o.append(f'<circle cx="{n(xx)}" cy="{n(yy)}" r="4.5" fill="{NEGRO}" opacity=".8"/>')
    o.append(f'<path d="M{n(hx - s * 30)} {n(cy - 115)}Q{n(hx - s * 42)} {n(cy)} {n(hx - s * 30)} {n(cy + 105)}" '
             f'fill="none" stroke="{NAR_LUZ}" stroke-width="5" stroke-linecap="round" opacity=".75"/>')
    return "".join(o)


def pata(lado):
    """Cuatro barras: bisagra superior, barra lateral y biela inferior al motor."""
    o = []
    if lado == "izq":
        bx, mx = 250, 245          # borde del cuerpo, eje del motor
        wx = 150
    else:
        bx, mx = 1150, 1155
        wx = 1250
    s = -1 if lado == "izq" else 1
    # bisagra superior (bloque naranja asomando en la esquina)
    o.append(f'<rect x="{n(bx + s * 0 - (85 if s < 0 else 0))}" y="100" width="85" height="80" rx="8" fill="url(#gNarV)"/>')
    o.append(f'<circle cx="{n(bx + s * 72)}" cy="140" r="9" fill="{NAR_OSC}"/>')
    # barra lateral (detrás del cuerpo, asoma por el lado)
    o.append(f'<rect x="{n(bx + s * 6 - (30 if s < 0 else 0))}" y="170" width="30" height="430" fill="{NAR_SOMBRA}"/>')
    o.append(f'<rect x="{n(bx + s * 6 - (30 if s < 0 else 0))}" y="170" width="30" height="430" fill="{NAR_OSC}" opacity=".35"/>')
    # biela inferior: del canto inferior del cuerpo al motor
    x0 = bx - s * 40
    pts = [(x0 - 55, 590), (x0 + 55, 590), (mx + 55 - s * 20, 760), (mx - 55 - s * 20, 760)]
    o.append('<path d="M' + "L".join(f"{n(a)} {n(b)}" for a, b in pts) + 'Z" fill="url(#gNar)"/>')
    o.append(f'<rect x="{n(x0 - 60)}" y="585" width="120" height="26" rx="6" fill="{NAR_SOMBRA}"/>')
    o.append(rueda(wx, 840, lado))
    return "".join(o)


def cables(lado):
    s = -1 if lado == "izq" else 1
    bx = 250 if lado == "izq" else 1150
    colores = [NEGRO, "#2b2420", LIMA, NEGRO]
    o = []
    for i, c in enumerate(colores):
        d = 8 * i
        x1 = bx + s * (18 + d)
        o.append(f'<path d="M{n(bx + s * 4)} {230 + d}C{n(x1 + s * 70)} {300 + d} {n(x1 + s * 30)} {460 + d} '
                 f'{n(x1 + s * 20)} {500 + d}S{n(bx + s * 40)} {690 + d} {n(bx - s * 10)} {700 + d}" '
                 f'fill="none" stroke="{c}" stroke-width="6" stroke-linecap="round" '
                 f'opacity="{".85" if c == LIMA else "1"}"/>')
    return "".join(o)


def cuerpo():
    o = []
    # cuerpo (frente)
    o.append('<rect x="262" y="182" width="876" height="412" rx="6" fill="url(#gFrente)"/>')
    # cantos laterales del frente (grosor del panel)
    o.append('<rect x="250" y="176" width="14" height="420" fill="url(#gLateral)"/>')
    o.append('<rect x="1136" y="176" width="16" height="420" fill="url(#gLateralD)"/>')
    o.append(f'<rect x="262" y="586" width="876" height="10" fill="{CASCO_SOMBRA}"/>')
    # placas laterales blancas (sobresalen por encima de la tapa)
    o.append('<path d="M244 76Q244 66 254 66H272V596H244Z" fill="url(#gLateral)"/>')
    o.append('<path d="M1130 66H1146Q1156 66 1156 76V596H1130Z" fill="url(#gLateralD)"/>')
    o.append('<path d="M244 76Q244 66 254 66H272" fill="none" stroke="#ffffff" stroke-width="2"/>')
    # tapa: superficie superior (vista un poco desde arriba) + canto frontal
    o.append('<path d="M272 82H1130V150H272Z" fill="url(#gTapa)"/>')
    o.append(f'<path d="M272 150H1130V176H272Z" fill="{CASCO}"/>')
    o.append(f'<path d="M272 150H1130" stroke="#ffffff" stroke-width="2.5"/>')
    o.append(f'<path d="M272 176H1130V184H272Z" fill="{CASCO_OSC}" opacity=".7"/>')
    # rendija de luz entre tapa y frente
    o.append(f'<path d="M520 180H880" stroke="{NARANJA}" stroke-width="3" opacity=".75"/>')
    o.append(f'<ellipse cx="640" cy="180" rx="40" ry="5" fill="{NARANJA}" opacity=".5" filter="url(#fBlur2)"/>')
    # ranuras de la tapa
    for i in range(10):
        x = 458 + i * 50
        o.append(f'<path d="M{x} 98H{x + 22}L{x + 19} 140H{x - 3}Z" fill="{NEGRO}"/>')
        o.append(f'<path d="M{x + 3} 112H{x + 19}L{x + 18} 140H{x + 2}Z" fill="url(#gHueco)" opacity=".75"/>')
        o.append(f'<path d="M{x - 3} 140H{x + 19}" stroke="#ffffff" stroke-width="2" opacity=".9"/>')
    # interruptor rojo
    o.append(f'<rect x="372" y="70" width="128" height="22" rx="3" fill="{NEGRO}"/>')
    o.append(f'<path d="M394 44H480L488 72H386Z" fill="#d81e05"/>')
    o.append(f'<path d="M394 44H480L482 50H392Z" fill="#ff6a4a"/>')
    o.append(f'<path d="M437 52v8M433 64h8" stroke="#ffd9cc" stroke-width="2.5" stroke-linecap="round" opacity=".8"/>')
    # ojo izquierdo: anillo de 12 agujeros
    for k in range(12):
        a = math.radians(k * 30 - 90)
        x, y = 562 + 82 * math.cos(a), 362 + 78 * math.sin(a)
        brilla = k in (7, 8, 9)
        o.append(f'<circle cx="{n(x)}" cy="{n(y)}" r="10" fill="{"url(#gHueco)" if brilla else NEGRO}"/>')
        o.append(f'<path d="M{n(x - 8)} {n(y + 6)}A10 10 0 0 0 {n(x + 8)} {n(y + 6)}" stroke="#ffffff" '
                 f'stroke-width="2" fill="none" opacity=".9"/>')
    # ojo derecho: rejilla 4 x 4
    for f in range(REJILLA_N):
        for c in range(REJILLA_N):
            x, y = 762 + c * 46, 298 + f * 45
            if (f + 1, c + 1) == REJILLA_ROJO:
                o.append(f'<circle cx="{x}" cy="{y}" r="16" fill="{NARANJA}" opacity=".35" filter="url(#fBlur2)"/>')
                o.append(f'<circle cx="{x}" cy="{y}" r="10" fill="url(#gPunto)"/>')
            else:
                o.append(f'<circle cx="{x}" cy="{y}" r="9.5" fill="{NEGRO}"/>')
                o.append(f'<path d="M{x - 8} {y + 6}A9.5 9.5 0 0 0 {x + 8} {y + 6}" stroke="#ffffff" '
                         f'stroke-width="2" fill="none" opacity=".9"/>')
    # ranuras verticales inferiores
    for x0 in (372, 412, 952, 992):
        o.append(f'<rect x="{x0}" y="474" width="18" height="58" rx="9" fill="{NEGRO}"/>')
    o.append(f'<rect x="958" y="486" width="8" height="30" rx="4" fill="{NARANJA}" opacity=".45"/>')
    # boca: ranura con barra naranja a medias
    o.append(f'<rect x="548" y="486" width="290" height="26" rx="13" fill="{NEGRO}"/>')
    o.append(f'<rect x="552" y="490" width="150" height="18" rx="9" fill="{NARANJA}"/>')
    o.append(f'<rect x="560" y="491" width="130" height="4" rx="2" fill="{NAR_LUZ}" opacity=".8"/>')
    # brillo de estudio en el canto superior izquierdo del frente
    o.append('<path d="M266 186H700" stroke="#ffffff" stroke-width="3" opacity=".9"/>')
    o.append('<path d="M266 186V560" stroke="#ffffff" stroke-width="2" opacity=".6"/>')
    return "".join(o)


def robot(tx, ty, s):
    sombra = (f'<ellipse cx="{n(tx + 700 * s)}" cy="{n(ty + 1012 * s)}" rx="{n(640 * s)}" ry="{n(22 * s)}" '
              f'fill="url(#gSombra)" opacity=".9"/>')
    for wx in (150, 1250):
        sombra += (f'<ellipse cx="{n(tx + wx * s)}" cy="{n(ty + 1018 * s)}" rx="{n(70 * s)}" ry="{n(9 * s)}" '
                   f'fill="#000" opacity=".8" filter="url(#fBlur2)"/>')
    return (sombra + f'<g transform="translate({n(tx)} {n(ty)}) scale({s})">'
            + cables("izq") + cables("der")
            + pata("izq") + pata("der")
            + cuerpo() + '</g>')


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


def flecha(x, y, largo, color):
    return (f'<path d="M{n(x)} {n(y)}H{n(x + largo)}" stroke="{color}" stroke-width="1.2"/>'
            f'<path d="M{n(x + largo)} {n(y)}l-6 -3.5v7Z" fill="{color}"/>')


def banner(F, mono_fino=None):
    mf = mono_fino or F["mono"]
    c = [f'<rect width="{W}" height="{H}" fill="{FONDO}"/>', defs()]
    # grano de impresión (sutil, mismo color: no cambia el fondo)
    c.append(f'<rect width="{W}" height="{H}" filter="url(#fGrano)" opacity=".06"/>')

    # producto: grande, descentrado a la derecha, con aire
    s = 0.335
    tx, ty = 790 - 700 * s, 26
    c.append(robot(tx, ty, s))

    # logotipo arriba a la izquierda (mismo dibujo, escalado)
    x0, base = 64, 104
    tam, k = 104, 0.46
    aw = F["black"].ancho("V.E.G.A", tam, 4) * k
    c.append(f'<g transform="translate({x0} {base}) scale({k})">'
             f'<path d="{F["black"].path("V.E.G.A", 0, 0, tam, 4)}" fill="{CREMA}"/></g>')
    cap = 0.727 * tam * k          # altura de mayúscula de Inter Display
    gx = x0 + aw + 22
    c.append(rejilla_puntos(gx + cap * 0.085, base - cap + cap * 0.085, cap * 0.83))

    # arriba a la derecha: firma tipo «TECHNOLOGY»
    c.append(f'<path d="{F["bold"].path("VEGA ROBOTICS", W - 64, 64, 11, 3.2, ancla="end")}" fill="{CREMA}"/>')
    c.append(f'<path d="{mf.path("No. 01", W - 64, 82, 10, 0.5, ancla="end")}" fill="{CREMA}" opacity=".45"/>')

    # llamada al producto, como el «MDR-GS1 →» del cartel
    ly = ty + 300 * s
    fin = tx + 160 * s - 16       # la punta se queda a un palmo de la bisagra
    c.append(flecha(fin - 120, ly, 120, CREMA))
    c.append(f'<path d="{mf.path("VEGA-01", fin - 132, ly + 3.6, 11, 1, ancla="end")}" fill="{CREMA}"/>')

    # una línea + microtexto de catálogo, abajo a la izquierda
    c.append(f'<path d="{F["medium"].path("Wheel-legged biped robot.", x0 + 2, 318, 19, 0.2)}" fill="{CREMA}"/>')
    c.append(f'<path d="{mf.path("ESP32-S3 · ESP-IDF · FOC · 3 ms", x0 + 2, 344, 10.5, 0.6)}" fill="{CREMA}" opacity=".55"/>')

    # pie: «IN STORE NOW» -> lima, diminuto
    c.append(f'<path d="{mf.path("OPEN SOURCE — NOW ON GITHUB", W - 64, 344, 10.5, 0.8, ancla="end")}" fill="{LIMA}"/>')

    titulo = "VEGA — wheel-legged biped robot (ESP32-S3, ESP-IDF, FOC)"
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
