#!/usr/bin/env python3
"""Genera la identidad visual de VEGA (logo, wordmark, banner y social preview).

Todo el texto se convierte a trazados (paths) para que los SVG se vean igual en
cualquier sitio, aunque el visor no tenga la fuente instalada.

Requisitos: fonttools (pip install fonttools), la fuente Inter (Inter.ttc) y
rsvg-convert + ImageMagick para el PNG de la vista previa social.

Uso:
    python assets/fuente/generar.py [--inter /ruta/Inter.ttc] [--mono /ruta/DejaVuSansMono-Bold.ttf]
                                    [--foto /ruta/foto_robot.jpg]
"""
import argparse
import base64
import pathlib
import subprocess

from fontTools.pens.svgPathPen import SVGPathPen
from fontTools.pens.transformPen import TransformPen
from fontTools.ttLib import TTCollection, TTFont

AQUI = pathlib.Path(__file__).resolve().parent
ASSETS = AQUI.parent

# Paleta fija (se lee bien sobre el tema claro y el oscuro de GitHub porque
# cada pieza lleva su propio fondo).
NARANJA = "#FF5A1F"   # patas y ruedas impresas en PLA naranja
NARANJA_OSC = "#D9440F"
BLANCO = "#F4F5F7"    # carcasa blanca
TINTA = "#14181F"     # texto sobre la placa blanca
FONDO_1 = "#0D1117"
FONDO_2 = "#1B2230"
GRIS = "#8B949E"
GRIS_CLARO = "#C9D1D9"
NEUMATICO = "#2A3038"


class Fuente:
    def __init__(self, font):
        self.f = font
        self.gs = font.getGlyphSet()
        self.cmap = font.getBestCmap()
        self.upm = font["head"].unitsPerEm
        self.hmtx = font["hmtx"]

    def ancho(self, texto, tam, espaciado=0.0):
        a = 0.0
        for ch in texto:
            a += self.hmtx[self.cmap[ord(ch)]][0] * tam / self.upm + espaciado
        return a - espaciado if texto else 0.0

    def path(self, texto, x, y, tam, espaciado=0.0, ancla="start"):
        """Devuelve el atributo d de un <path> con el texto en (x, línea base y)."""
        if ancla == "middle":
            x -= self.ancho(texto, tam, espaciado) / 2
        elif ancla == "end":
            x -= self.ancho(texto, tam, espaciado)
        esc = tam / self.upm
        partes = []
        for ch in texto:
            g = self.cmap[ord(ch)]
            pen = SVGPathPen(self.gs, ntos=lambda v: f"{v:.1f}".rstrip("0").rstrip("."))
            self.gs[g].draw(TransformPen(pen, (esc, 0, 0, -esc, x, y)))
            partes.append(pen.getCommands())
            x += self.hmtx[g][0] * esc + espaciado
        return " ".join(p for p in partes if p)


def cargar(inter, mono):
    col = TTCollection(inter)
    por_nombre = {f["name"].getDebugName(4): f for f in col.fonts}
    return {
        "black": Fuente(por_nombre["Inter Display Black"]),
        "bold": Fuente(por_nombre["Inter Bold"]),
        "semi": Fuente(por_nombre["Inter SemiBold"]),
        "medium": Fuente(por_nombre["Inter Medium"]),
        "mono": Fuente(TTFont(mono)),
    }


# --------------------------------------------------------------------------
# Piezas
# --------------------------------------------------------------------------

def robot(cx, cy, s=1.0):
    """Robot VEGA visto de frente, centrado en (cx, cy); s = escala (1 -> 200 px)."""
    def t(v):
        return f"{v:.1f}".rstrip("0").rstrip(".")
    X = lambda dx: t(cx + dx * s)
    Y = lambda dy: t(cy + dy * s)
    L = lambda v: t(v * s)
    ranuras = "".join(
        f'<rect x="{X(18 + i * 14)}" y="{Y(-46)}" width="{L(7)}" height="{L(30)}" rx="{L(3.5)}" fill="{NARANJA}"/>'
        for i in range(4)
    )
    pata = (
        f'<path d="M{X(-70)} {Y(-20)} L{X(-86)} {Y(22)} L{X(-74)} {Y(56)}" fill="none" '
        f'stroke="{NARANJA}" stroke-width="{L(13)}" stroke-linecap="round" stroke-linejoin="round"/>'
        f'<path d="M{X(70)} {Y(-20)} L{X(86)} {Y(22)} L{X(74)} {Y(56)}" fill="none" '
        f'stroke="{NARANJA}" stroke-width="{L(13)}" stroke-linecap="round" stroke-linejoin="round"/>'
    )
    articulaciones = "".join(
        f'<circle cx="{X(dx)}" cy="{Y(22)}" r="{L(5)}" fill="{NARANJA_OSC}" stroke="{BLANCO}" stroke-width="{L(1.6)}"/>'
        for dx in (-86, 86)
    )
    ruedas = "".join(
        f'<rect x="{X(dx - 11)}" y="{Y(28)}" width="{L(22)}" height="{L(58)}" rx="{L(8)}" fill="{NEUMATICO}" stroke="#4A525E" stroke-width="{L(1.5)}"/>'
        f'<rect x="{X(dx - 6)}" y="{Y(38)}" width="{L(12)}" height="{L(38)}" rx="{L(5)}" fill="{NARANJA}"/>'
        for dx in (-82, 82)
    )
    cuerpo = (
        f'<rect x="{X(-74)}" y="{Y(-66)}" width="{L(148)}" height="{L(70)}" rx="{L(10)}" fill="{BLANCO}"/>'
        f'<rect x="{X(-74)}" y="{Y(-6)}" width="{L(148)}" height="{L(10)}" rx="{L(4)}" fill="#D5D9DF"/>'
        # "ojo" de ventilación circular de la tapa frontal
        f'<circle cx="{X(-34)}" cy="{Y(-31)}" r="{L(17)}" fill="none" stroke="{TINTA}" stroke-width="{L(3)}" stroke-dasharray="{L(4)} {L(4.9)}"/>'
        f'<circle cx="{X(-34)}" cy="{Y(-31)}" r="{L(5)}" fill="{NARANJA}"/>'
        + ranuras +
        # interruptor rojo
        f'<rect x="{X(48)}" y="{Y(-76)}" width="{L(14)}" height="{L(10)}" rx="{L(2)}" fill="#E0242B"/>'
    )
    sombra = f'<ellipse cx="{X(0)}" cy="{Y(92)}" rx="{L(108)}" ry="{L(7)}" fill="#000" opacity=".35"/>'
    return f'<g>{sombra}{pata}{ruedas}{articulaciones}{cuerpo}</g>'


def placa(F, x, y, w, h, texto_tam):
    """Placa trasera con 'V.E.G.A' y las cuatro ranuras, como la pieza impresa."""
    th = texto_tam * 0.727  # altura de mayúscula de Inter
    ancho_txt = F["black"].ancho("V.E.G.A", texto_tam, texto_tam * 0.04)
    ran_w, ran_gap = texto_tam * 0.16, texto_tam * 0.13
    ancho_ran = 4 * ran_w + 3 * ran_gap
    hueco = texto_tam * 0.32
    total = ancho_txt + hueco + ancho_ran
    x0 = x + (w - total) / 2
    base = y + h / 2 + th / 2
    d = F["black"].path("V.E.G.A", x0, base, texto_tam, texto_tam * 0.04)
    rx0 = x0 + ancho_txt + hueco
    rh = th * 1.35
    ry = y + (h - rh) / 2
    ranuras = "".join(
        f'<rect x="{rx0 + i * (ran_w + ran_gap):.1f}" y="{ry:.1f}" width="{ran_w:.1f}" height="{rh:.1f}" rx="{ran_w / 2:.1f}" fill="{TINTA}"/>'
        for i in range(4)
    )
    tornillos = "".join(
        f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{h * 0.045:.1f}" fill="none" stroke="#9AA3AE" stroke-width="{h * 0.02:.1f}"/>'
        for cx, cy in ((x + h * 0.14, y + h * 0.14), (x + w - h * 0.14, y + h * 0.14),
                       (x + h * 0.14, y + h * 0.86), (x + w - h * 0.14, y + h * 0.86))
    )
    return (
        f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{h * 0.1:.1f}" fill="{BLANCO}" stroke="#C3C9D1" stroke-width="{h * 0.02:.1f}"/>'
        f'{tornillos}<path d="{d}" fill="{TINTA}"/>{ranuras}'
    )


def escudo(F, x, y, etiqueta, valor, color):
    """Escudo tipo shields.io dibujado en vector. Devuelve (svg, ancho)."""
    tam, pad, h = 15, 11, 30
    wl = F["semi"].ancho(etiqueta, tam) + 2 * pad
    wv = F["bold"].ancho(valor, tam) + 2 * pad
    base = y + h / 2 + tam * 0.36
    svg = (
        f'<g><rect x="{x:.1f}" y="{y}" width="{wl + wv:.1f}" height="{h}" rx="6" fill="#2D3440"/>'
        f'<path d="M{x + wl:.1f} {y}h{wv - 6:.1f}a6 6 0 0 1 6 6v{h - 12}a6 6 0 0 1 -6 6h-{wv - 6:.1f}z" fill="{color}"/>'
        f'<path d="{F["semi"].path(etiqueta, x + pad, base, tam)}" fill="{GRIS_CLARO}"/>'
        f'<path d="{F["bold"].path(valor, x + wl + pad, base, tam)}" fill="#fff"/></g>'
    )
    return svg, wl + wv


ESCUDOS = [
    ("MCU", "ESP32-S3", "#C0392B"),
    ("framework", "ESP-IDF 5.5", "#2F6FBF"),
    ("build", "PlatformIO", "#D66A00"),
    ("motors", "BLDC · FOC", "#1F8A5B"),
    ("IMU", "BNO085", "#7A4FBF"),
    ("TFG", "ETSISI · UPM", "#3A5A80"),
]


def fondo(w, h, idd):
    rejilla = "".join(f'<path d="M{x} 0V{h}" />' for x in range(0, w + 1, 40)) + \
              "".join(f'<path d="M0 {y}H{w}" />' for y in range(0, h + 1, 40))
    return (
        f'<defs><linearGradient id="{idd}" x1="0" y1="0" x2="1" y2="1">'
        f'<stop offset="0" stop-color="{FONDO_2}"/><stop offset="1" stop-color="{FONDO_1}"/></linearGradient>'
        f'<radialGradient id="{idd}r" cx=".22" cy=".55" r=".5"><stop offset="0" stop-color="{NARANJA}" stop-opacity=".18"/>'
        f'<stop offset="1" stop-color="{NARANJA}" stop-opacity="0"/></radialGradient></defs>'
        f'<rect width="{w}" height="{h}" fill="url(#{idd})"/>'
        f'<g stroke="#FFFFFF" stroke-opacity=".035" stroke-width="1">{rejilla}</g>'
        f'<rect width="{w}" height="{h}" fill="url(#{idd}r)"/>'
    )


def svg(w, h, cuerpo, titulo):
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" '
        f'width="{w}" height="{h}" viewBox="0 0 {w} {h}" role="img" aria-label="{titulo}">'
        f'<title>{titulo}</title>{cuerpo}</svg>\n'
    )


# --------------------------------------------------------------------------
# Ficheros
# --------------------------------------------------------------------------

def logo():
    cuerpo = (
        f'<defs><linearGradient id="lg" x1="0" y1="0" x2="0" y2="1"><stop offset="0" stop-color="{FONDO_2}"/>'
        f'<stop offset="1" stop-color="{FONDO_1}"/></linearGradient></defs>'
        f'<rect x="4" y="4" width="248" height="248" rx="56" fill="url(#lg)" stroke="{NARANJA}" stroke-width="6"/>'
        + robot(128, 120, 0.92)
    )
    return svg(256, 256, cuerpo, "VEGA logo")


def wordmark(F):
    return svg(640, 200, placa(F, 4, 4, 632, 192, 92), "V.E.G.A")


def banner(F):
    W, H = 1280, 400
    c = [fondo(W, H, "bg")]
    c.append(robot(230, 192, 1.45))
    x = 440
    c.append(f'<path d="{F["black"].path("V.E.G.A", x, 160, 104, 4)}" fill="{BLANCO}"/>')
    aw = F["black"].ancho("V.E.G.A", 104, 4)
    for i in range(4):
        c.append(f'<rect x="{x + aw + 34 + i * 27:.1f}" y="76" width="15" height="90" rx="7.5" fill="{NARANJA}"/>')
    c.append(f'<path d="{F["bold"].path("Wheel-legged biped robot that balances on two wheels", x + 2, 212, 30)}" fill="{BLANCO}"/>')
    c.append(f'<path d="{F["medium"].path("and changes its height with two four-bar legs.", x + 2, 250, 30)}" fill="{GRIS}"/>')
    bx, by = x + 2, 290
    for i, (e, v, col) in enumerate(ESCUDOS):
        if i == 3:
            bx, by = x + 2, by + 42
        s, wdt = escudo(F, bx, by, e, v, col)
        c.append(s)
        bx += wdt + 12
    c.append(f'<path d="{F["mono"].path("u = Kp·(θ − θ0) + Kd·dθ/dt + Kv·(ω − ω_ref)   every 3 ms", W - 36, H - 26, 14, ancla="end")}" fill="{GRIS}" opacity=".7"/>')
    c.append(f'<rect x="0" y="{H - 6}" width="{W}" height="6" fill="{NARANJA}"/>')
    return svg(W, H, "".join(c), "VEGA — wheel-legged biped robot (ESP32-S3, ESP-IDF, FOC)")


def social(F, foto):
    W, H = 1280, 640
    c = [fondo(W, H, "bg")]
    if foto:
        b64 = base64.b64encode(foto.read_bytes()).decode()
        fx, fy, fw, fh = 800, 50, 400, 540
        c.append(
            f'<defs><clipPath id="cf"><rect x="{fx}" y="{fy}" width="{fw}" height="{fh}" rx="28"/></clipPath></defs>'
            f'<rect x="{fx - 6}" y="{fy - 6}" width="{fw + 12}" height="{fh + 12}" rx="32" fill="{NARANJA}"/>'
            f'<image clip-path="url(#cf)" x="{fx}" y="{fy}" width="{fw}" height="{fh}" preserveAspectRatio="xMidYMid slice" '
            f'xlink:href="data:image/jpeg;base64,{b64}"/>'
        )
    else:
        c.append(robot(1000, 320, 2.0))
    x = 80
    c.append(f'<path d="{F["black"].path("V.E.G.A", x, 210, 132, 5)}" fill="{BLANCO}"/>')
    aw = F["black"].ancho("V.E.G.A", 132, 5)
    for i in range(4):
        c.append(f'<rect x="{x + aw + 36 + i * 30:.1f}" y="100" width="17" height="112" rx="8.5" fill="{NARANJA}"/>')
    c.append(f'<path d="{F["bold"].path("A wheel-legged biped robot", x + 4, 290, 40)}" fill="{BLANCO}"/>')
    c.append(f'<path d="{F["medium"].path("Balances on two FOC-driven wheels, changes", x + 4, 340, 28)}" fill="{GRIS_CLARO}"/>')
    c.append(f'<path d="{F["medium"].path("height with four-bar legs, runs on an ESP32-S3.", x + 4, 378, 28)}" fill="{GRIS_CLARO}"/>')
    bx, by = x + 4, 430
    for i, (e, v, col) in enumerate(ESCUDOS):
        if i == 3:
            bx, by = x + 4, by + 42
        s, wdt = escudo(F, bx, by, e, v, col)
        c.append(s)
        bx += wdt + 12
    c.append(f'<path d="{F["semi"].path("github.com/guilleerm/ProyectoTFG", x + 4, 584, 22)}" fill="{GRIS}"/>')
    c.append(f'<rect x="0" y="{H - 8}" width="{W}" height="8" fill="{NARANJA}"/>')
    return svg(W, H, "".join(c), "VEGA social preview")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--inter", default="/usr/share/fonts/inter/Inter.ttc")
    ap.add_argument("--mono", default="/usr/share/fonts/TTF/DejaVuSansMono-Bold.ttf")
    ap.add_argument("--foto", type=pathlib.Path, default=ASSETS.parent / "docs/img/vega-front.jpg")
    a = ap.parse_args()
    F = cargar(a.inter, a.mono)
    (ASSETS / "vega-logo.svg").write_text(logo())
    (ASSETS / "vega-wordmark.svg").write_text(wordmark(F))
    # El banner del README vive en banner_minimal.py (cartel de producto
    # minimalista); banner() de aquí queda como versión anterior.
    from banner_minimal import banner as banner_minimal
    from fontTools.ttLib import TTFont as _TTFont
    fino = pathlib.Path("/usr/share/fonts/TTF/DejaVuSansMono.ttf")
    (ASSETS / "banner.svg").write_text(banner_minimal(F, Fuente(_TTFont(fino)) if fino.exists() else None))
    foto = a.foto if a.foto and a.foto.exists() else None
    tmp = AQUI / "_social.svg"
    tmp.write_text(social(F, foto))
    png = ASSETS / "social-preview.png"
    subprocess.run(["rsvg-convert", "-w", "1280", "-h", "640", "-o", str(png), str(tmp)], check=True)
    # Sin metadatos y compresión máxima (GitHub exige <= 1 MB)
    subprocess.run(["magick", str(png), "-strip", "-define", "png:compression-level=9",
                    f"PNG24:{png}"], check=True)
    tmp.unlink()
    print("ok:", ", ".join(p.name for p in sorted(ASSETS.glob("*.*"))))


if __name__ == "__main__":
    main()
