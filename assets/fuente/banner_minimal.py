#!/usr/bin/env python3
"""Banner del README (assets/banner.svg), versión minimalista «cartel de producto».

Inspirado en los carteles de producto de Sony de 1999-2004: un único color de
fondo plano (tinta casi negra cálida), mucho aire, el producto como héroe
—dibujado como una isométrica de plano de conjunto (fig. 5.4 de la memoria):
line art crema de trazo fino, sin rellenos de color ni cotas—, apoyado en una
retícula isométrica de puntos muy tenue. A la izquierda, un bloque centrado en
vertical: logotipo «V.E.G.A.» + rejilla 4 x 4, filete fino, frase y microtexto
(guiones separadores en lima). A la derecha, «OPEN SOURCE» en una línea girada
90° (se lee de abajo arriba) dentro de un badge de trazo fino lima.
Paleta: fondo + crema, naranja y lima.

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
NARANJA = "#f34402"  # puntos de los ojos y mitad izquierda de la boca
LIMA = "#d8f23a"     # acento: badge «OPEN SOURCE» y guiones del microtexto

# Ojo derecho: rejilla 4 x 4, punto encendido en fila 2 / columna 3 (1-indexado)
REJILLA_N = 4
REJILLA_ROJO = (2, 3)


def n(v):
    return f"{v:.1f}".rstrip("0").rstrip(".")


def defs():
    return ['<filter id="fGrano" x="0" y="0" width="100%" height="100%">',
            '  <feTurbulence type="fractalNoise" baseFrequency=".9" numOctaves="2" seed="7" result="r"/>',
            '  <feColorMatrix in="r" type="matrix" values="0 0 0 0 1  0 0 0 0 .95  0 0 0 0 .85  0 0 0 .9 -.38"/>',
            '</filter>']


# ---------------------------------------------------------------------------
# Robot: vista isométrica (30°) en line art limpio, sin cotas. Toda la geometría
# está en mm y sale del plano de conjunto de la memoria (fig. 5.4, «Plano de
# conjunto — robot VEGA», cotas en mm):
#   A = lateral (0 en el eje de simetría; +A = lado izquierdo del robot, que
#       en el alzado del plano queda a la derecha), B = longitudinal (+B hacia
#       el frente; cara frontal en B = 83,9, trasera de la placa en -68,2),
#   z = altura sobre el suelo.
# Proyección isométrica: sx = (A - B)·cos30, sy = (A + B)·sen30 - z.
# Sin colores de relleno: cada pieza se rellena con el fondo y se pinta de
# atrás adelante para tapar las líneas ocultas (algoritmo del pintor).
# ---------------------------------------------------------------------------

C30, S30 = math.cos(math.radians(30)), 0.5

# Grosores de línea en px (uniformes, como en un plano)
T_CONTORNO = 1.15
T_DETALLE = 0.75

# Ojo izquierdo: anillo de 12 agujeros, numerados desde el de arriba (= 1) en
# sentido antihorario visto de frente; los de OJO_IZQ_NARANJA van en naranja.
OJO_IZQ_N = 12
OJO_IZQ_NARANJA = [1, 2, 3, 4, 5]
OJO_IZQ_ANTIHORARIO = True


def _hull(pts):
    """Envolvente convexa (cadena monótona) de puntos 2D."""
    pts = sorted(set(pts))
    if len(pts) < 3:
        return pts

    def cruz(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cruz(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cruz(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]


def perfil_rect(b0, z0, b1, z1, r=0.0, rs=None, k=6):
    """Rectángulo en el plano (B, z) con esquinas redondeadas (antihorario).
    rs = radios por esquina (b1z1, b0z1, b0z0, b1z0) si no son todos iguales."""
    rs = rs or (r, r, r, r)
    esquinas = ((b1, z1, 0), (b0, z1, 90), (b0, z0, 180), (b1, z0, 270))
    out = []
    for (bx, bz, a0), rr in zip(esquinas, rs):
        sx = -1 if bx == b1 else 1
        sz = -1 if bz == z1 else 1
        if rr <= 0:
            out.append((bx, bz))
            continue
        ccx, ccz = bx + sx * rr, bz + sz * rr
        for i in range(k + 1):
            a = math.radians(a0 + 90 * i / k)
            out.append((ccx + rr * math.cos(a), ccz + rr * math.sin(a)))
    return out


def perfil_circ(cb, cz, r, k=48):
    return [(cb + r * math.cos(2 * math.pi * i / k), cz + r * math.sin(2 * math.pi * i / k))
            for i in range(k)]


def perfil_capsula(a, b, w, k=12):
    (x0, y0), (x1, y1) = a, b
    ang = math.atan2(y1 - y0, x1 - x0)
    r = w / 2
    out = []
    for i in range(k + 1):        # extremo b
        t = ang - math.pi / 2 + math.pi * i / k
        out.append((x1 + r * math.cos(t), y1 + r * math.sin(t)))
    for i in range(k + 1):        # extremo a
        t = ang + math.pi / 2 + math.pi * i / k
        out.append((x0 + r * math.cos(t), y0 + r * math.sin(t)))
    return out


class Iso:
    """Acumula primitivas 3D (mm) y las emite proyectadas en píxeles."""

    def __init__(self, cx, cy, esc):
        self.cx, self.cy, self.esc = cx, cy, esc
        self.o = []
        self.pts = []          # todos los puntos emitidos, para la caja envolvente

    def caja_px(self):
        xs = [x for x, _ in self.pts]
        ys = [y for _, y in self.pts]
        return min(xs), min(ys), max(xs), max(ys)

    def p(self, A, B, z):
        return (self.cx + (A - B) * C30 * self.esc, self.cy + ((A + B) * S30 - z) * self.esc)

    @staticmethod
    def _d(pts, cerrar=True):
        return "M" + "L".join(f"{n(x)} {n(y)}" for x, y in pts) + ("Z" if cerrar else "")

    def path2d(self, pts, trazo=CREMA, ancho=T_DETALLE, relleno=None, cerrar=True, extra=""):
        self.pts.extend(pts)
        self.o.append(f'<path d="{self._d(pts, cerrar)}" fill="{relleno or "none"}" '
                      f'stroke="{trazo}" stroke-width="{ancho}"{extra}/>')

    def poli(self, pts3, **kw):
        self.path2d([self.p(*q) for q in pts3], **kw)

    # --- sólidos -------------------------------------------------------------
    def prisma(self, perfil, a0, a1, trazo=CREMA, ancho=T_CONTORNO, relleno=FONDO, arista=22):
        """Extrusión de un perfil convexo (B, z) entre A = a0 y A = a1 (a1 > a0).
        Se ve la cara +A, la tapa +z y la cara +B: se dibuja la silueta
        (envolvente de las dos caras), la cara a1 y las aristas laterales vivas
        que separan caras visibles."""
        q0 = [self.p(a0, b, z) for b, z in perfil]
        q1 = [self.p(a1, b, z) for b, z in perfil]
        self.path2d(_hull(q0 + q1), trazo=trazo, ancho=ancho, relleno=relleno)
        m = len(perfil)
        # orientación del perfil (para las normales hacia fuera)
        area = sum(perfil[i][0] * perfil[(i + 1) % m][1] - perfil[(i + 1) % m][0] * perfil[i][1]
                   for i in range(m))
        sg = 1 if area > 0 else -1
        vis = []
        for i in range(m):
            (b0, z0), (b1, z1) = perfil[i], perfil[(i + 1) % m]
            nb, nz = sg * (z1 - z0), -sg * (b1 - b0)        # normal exterior
            vis.append(nb + nz > 1e-9)                       # mirando a (+B, +z)
        for i in range(m):
            if not (vis[i] or vis[i - 1]):
                continue
            (pb, pz), (b, z), (nb_, nz_) = perfil[i - 1], perfil[i], perfil[(i + 1) % m]
            u = (b - pb, z - pz)
            v = (nb_ - b, nz_ - z)
            cosang = (u[0] * v[0] + u[1] * v[1]) / (math.hypot(*u) * math.hypot(*v) + 1e-12)
            if math.degrees(math.acos(max(-1, min(1, cosang)))) < arista:
                continue
            self.path2d([q0[i], q1[i]], trazo=trazo, ancho=ancho, cerrar=False)
        self.path2d(q1, trazo=trazo, ancho=ancho, relleno=relleno)

    def caja(self, A0, A1, B0, B1, z0, z1, **kw):
        self.prisma(perfil_rect(B0, z0, B1, z1), A0, A1, **kw)

    # --- detalles planos sobre caras -----------------------------------------
    def en_cara_frontal(self, pts_az, B, **kw):            # plano B = cte, coords (A, z)
        self.poli([(a, B, z) for a, z in pts_az], **kw)

    def en_cara_lateral(self, pts_bz, A, **kw):            # plano A = cte, coords (B, z)
        self.poli([(A, b, z) for b, z in pts_bz], **kw)

    def en_tapa(self, pts_ab, z, **kw):                    # plano z = cte, coords (A, B)
        self.poli([(a, b, z) for a, b in pts_ab], **kw)

    def svg(self):
        return "\n".join(['<g stroke-linejoin="round" stroke-linecap="round">',
                          *("  " + e for e in self.o), "</g>"])


# --- piezas -------------------------------------------------------------------
# Datos del plano (fig. 5.4), en mm:
B_FRENTE, B_FONDO = 83.9, -68.2          # 152,1 de fondo del cuerpo
Z_BASE, Z_PLACA = 120.4, 211.4           # altura libre bajo la base / altura total
A_PLACA = 90.0                           # 180 de anchura del cuerpo
A_RUEDA, R_RUEDA = 128.5, 40.0           # vía 257 / Ø80
A_EXT = 143.5                            # anchura total 287
EJE = (18.8, 40.0)                       # eje de la rueda en la vista lateral (B, z)
RODILLA = (-74.0, 124.4)                 # extremo superior de la tibia
CADERA = (-52.0, 188.0)                  # extremo superior del fémur
SERVO = (-16.1, 138.4)                   # eje del servo (manivela)
BIELA_T = (-46.5, 99.5)                  # unión biela-tibia


def _espejo(s, a0, a1):
    return (a0, a1) if s > 0 else (-a1, -a0)


def pata(I, s, piezas):
    """Pata de un lado. s = +1 cara visible (+A), -1 lado del fondo.
    `piezas` = subconjunto ordenado de nombres a dibujar."""
    t, d = T_CONTORNO, T_DETALLE
    for pz in piezas:
        if pz == "servo":
            a0, a1 = _espejo(s, 90, 93.5)
            I.prisma(perfil_rect(-26.2, 128.7, 13.5, 148.5, 1), a0, a1, ancho=t)
            if s > 0:
                for b, z in ((-30.1, 143.4), (17.9, 133.4), (17.9, 143.4)):
                    I.en_cara_lateral(perfil_circ(b, z, 1.6, 16), 90, ancho=d)
        elif pz == "biela":
            a0, a1 = _espejo(s, 93.5, 97.5)
            I.prisma(perfil_capsula(SERVO, BIELA_T, 16), a0, a1, ancho=t)
            if s > 0:
                for c in (SERVO, BIELA_T):
                    I.en_cara_lateral(perfil_circ(*c, 2.8, 20), a1, ancho=d)
        elif pz == "femur":
            a0, a1 = _espejo(s, 95.7, 100.7)
            I.prisma(perfil_capsula(RODILLA, CADERA, 14), a0, a1, ancho=t)
        elif pz == "cadera":
            a0, a1 = _espejo(s, 90, 106)
            I.prisma(perfil_rect(-67.4, 189.4, -18.2, 201.4, rs=(1, 6, 6, 1)), a0, a1, ancho=t)
            if s > 0:
                for b in (-63.1, -55.9, -38.4, -24.1):
                    I.en_cara_lateral(perfil_circ(b, 195.4, 2.4, 18), a1, ancho=d)
        elif pz == "tibia":
            a0, a1 = _espejo(s, 100.7, 110)
            I.prisma(perfil_capsula(RODILLA, EJE, 19), a0, a1, ancho=t)
            if s > 0:
                for c in (RODILLA, (-53.0, 105.4), (-40.1, 93.6)):
                    I.en_cara_lateral(perfil_circ(*c, 3.0, 20), a1, ancho=d)
                # ranura de aligeramiento a lo largo de la tibia
                u = (EJE[0] - RODILLA[0], EJE[1] - RODILLA[1])
                L = math.hypot(*u)
                p0 = (RODILLA[0] + u[0] * 0.50, RODILLA[1] + u[1] * 0.50)
                p1 = (RODILLA[0] + u[0] * 0.72, RODILLA[1] + u[1] * 0.72)
                I.en_cara_lateral(perfil_capsula(p0, p1, 6, 8), a1, ancho=d)
        elif pz == "cables":
            # dos cables del lateral del cuerpo al motor, por fuera de la tibia
            for off in (0.0, 3.2):
                pts = []
                P0 = (s * 92.0, -2.0 + off, 126.0)
                P1 = (s * 118.0, -6.0 + off, 112.0)
                P2 = (s * 116.0, 6.0 + off, 78.0)
                P3 = (s * 114.0, 10.0 + off, 62.0)
                for i in range(25):
                    tt = i / 24
                    pts.append(tuple((1 - tt) ** 3 * a + 3 * (1 - tt) ** 2 * tt * b
                                     + 3 * (1 - tt) * tt ** 2 * c + tt ** 3 * e_
                                     for a, b, c, e_ in zip(P0, P1, P2, P3)))
                I.poli(pts, ancho=d, cerrar=False, extra=' opacity=".7"')
        elif pz == "motor":
            a0, a1 = _espejo(s, 106, 120)
            I.prisma(perfil_circ(*EJE, 22, 40), a0, a1, ancho=t)
        elif pz == "rueda":
            a0, a1 = _espejo(s, 121, 135.5)
            I.prisma(perfil_circ(*EJE, R_RUEDA, 72), a0, a1, ancho=t)
            I.en_cara_lateral(perfil_circ(*EJE, 36.6, 64), a1, ancho=d)
            I.en_cara_lateral(perfil_circ(*EJE, 33.6, 64), a1, ancho=d)
            for k in range(36):                             # tacos de la goma
                a = 2 * math.pi * k / 36
                I.en_cara_lateral([(EJE[0] + 36.6 * math.cos(a), EJE[1] + 36.6 * math.sin(a)),
                                   (EJE[0] + 40 * math.cos(a), EJE[1] + 40 * math.sin(a))],
                                  a1, ancho=d, cerrar=False, extra=' opacity=".6"')
            for a in (45, 135, 225, 315):                   # tornillos de la llanta
                r = math.radians(a)
                I.en_cara_lateral(perfil_circ(EJE[0] + 28.6 * math.cos(r), EJE[1] + 28.6 * math.sin(r),
                                              1.8, 14), a1, ancho=d)
        elif pz == "buje":
            a0, a1 = _espejo(s, 135.5, A_EXT)
            I.prisma(perfil_circ(*EJE, 23, 48), a0, a1, ancho=t)
            if s > 0:
                for a in (0, 90, 180, 270):
                    r = math.radians(a)
                    I.en_cara_lateral(perfil_circ(EJE[0] + 10 * math.cos(r), EJE[1] + 10 * math.sin(r),
                                                  1.6, 14), a1, ancho=d)
                I.en_cara_lateral(perfil_circ(*EJE, 4.2, 20), a1, ancho=d)


ORDEN_PATA = ["servo", "biela", "femur", "cadera", "tibia", "cables", "motor", "rueda", "buje"]


def cuerpo(I):
    t, d = T_CONTORNO, T_DETALLE
    placa = perfil_rect(B_FONDO, 123.4, B_FRENTE, Z_PLACA, rs=(1, 7, 1, 1))
    I.caja(-A_PLACA, A_PLACA, -64.1, B_FRENTE, Z_BASE, 123.4, ancho=t)        # base
    I.prisma(placa, -A_PLACA, -85, ancho=t)                                   # placa lateral del fondo
    I.caja(-85, 85, -64.1, B_FRENTE, 203.4, 208.4, ancho=t)                   # tapa
    I.caja(-85, 85, 80.9, B_FRENTE, 123.4, 203.4, ancho=t)                    # panel frontal
    I.prisma(placa, 85, A_PLACA, ancho=t)                                     # placa lateral visible

    # tapa: 11 ranuras longitudinales (vista superior del plano) + interruptor
    for a, b0, b1 in ((0, -22.8, 60.6), (10.8, -22.2, 59.9), (21.6, -20.3, 58.0),
                      (32.4, -16.8, 54.6), (43.2, -11.4, 49.2), (54.0, -2.7, 40.4)):
        for sa in ((1,) if a == 0 else (-1, 1)):
            pts = perfil_rect(b0 - 1.8, sa * a - 1.8, b1 + 1.8, sa * a + 1.8, r=1.8, k=5)
            I.en_tapa([(aa, bb) for bb, aa in pts], 208.4, ancho=d)
    I.en_tapa([(aa, bb) for bb, aa in perfil_rect(-39.1, -74, -9.1, -52.2, 1)], 208.4, ancho=d)
    I.en_tapa([(aa, bb) for bb, aa in perfil_rect(-35.1, -70, -13.1, -56.2, 0.8)], 208.4, ancho=d)

    # cara frontal (plano B = 83,9): ojos, ranuras y boca, con las medidas del alzado
    ex, ez, er = -27.0, 168.4, 16.0
    for i in range(1, OJO_IZQ_N + 1):
        paso = 360 / OJO_IZQ_N * (1 if OJO_IZQ_ANTIHORARIO else -1)
        a = math.radians(90 + (i - 1) * paso)
        hx, hz = ex + er * math.cos(a), ez + er * math.sin(a)
        if i in OJO_IZQ_NARANJA:
            I.en_cara_frontal(perfil_circ(hx, hz, 2.0, 16), B_FRENTE, trazo=NARANJA, relleno=NARANJA, ancho=d)
        else:
            I.en_cara_frontal(perfil_circ(hx, hz, 1.75, 16), B_FRENTE, ancho=d)
    cols = (13.1, 22.4, 31.6, 40.9)
    filas = (182.3, 173.0, 163.8, 154.5)
    for f, z in enumerate(filas):
        for c, a in enumerate(cols):
            if (f + 1, c + 1) == REJILLA_ROJO:
                I.en_cara_frontal(perfil_circ(a, z, 2.0, 16), B_FRENTE, trazo=NARANJA, relleno=NARANJA, ancho=d)
            else:
                I.en_cara_frontal(perfil_circ(a, z, 1.75, 16), B_FRENTE, ancho=d)
    for a in (-63.6, -55.0, 55.0, 63.6):                                       # ranuras verticales
        I.en_cara_frontal(perfil_rect(a - 2.25, 131.6, a + 2.25, 144.6, r=2.25, k=5), B_FRENTE, ancho=d)
    # boca: ranura central partida; la mitad izquierda, rellena de naranja
    z0, z1, r = 138.13, 142.63, 2.25
    izq = [(0, z1), (-27 + r, z1)] + [(-27 + r + r * math.cos(math.radians(a)), (z0 + z1) / 2 + r * math.sin(math.radians(a)))
                                       for a in range(90, 271, 15)] + [(-27 + r, z0), (0, z0)]
    I.en_cara_frontal(perfil_rect(-27, z0, 27, z1, r=r, k=5), B_FRENTE, ancho=d)
    I.en_cara_frontal(izq, B_FRENTE, trazo=NARANJA, relleno=NARANJA, ancho=d)
    I.en_cara_frontal([(0, z0), (0, z1)], B_FRENTE, ancho=d, cerrar=False)
    # placa lateral visible (plano A = 90): rejilla de ventilación, ranura y puntos
    for b, z0_, z1_ in ((-9.6, 161.0, 172.7), (-0.1, 159.8, 174.0), (9.4, 159.1, 174.7),
                        (18.9, 158.9, 174.9), (28.4, 159.1, 174.7), (37.9, 159.8, 174.0),
                        (47.4, 161.0, 172.7), (56.5, 163.0, 170.8)):
        I.en_cara_lateral(perfil_rect(b - 2, z0_ - 2, b + 2, z1_ + 2, r=2, k=5), A_PLACA, ancho=d)
    I.en_cara_lateral(perfil_rect(13.9, 183.4, 41.9, 191.4, r=4, k=6), A_PLACA, ancho=d)
    for b in (36.6, 44.8, 53.0, 61.2):
        for z in (146.2, 138.0):
            I.en_cara_lateral(perfil_circ(b, z, 1.9, 14), A_PLACA, ancho=d)


def robot(cx, cy, esc):
    """Isométrica del robot con el origen (A = B = z = 0) en (cx, cy) px.
    Devuelve (svg, caja) con caja = (x0, y0, x1, y1) del dibujo en px."""
    I = Iso(cx, cy, esc)
    for pz in reversed(ORDEN_PATA):          # pata del fondo: de fuera hacia dentro
        pata(I, -1, [pz])
    cuerpo(I)
    pata(I, 1, ORDEN_PATA)                   # pata visible: de dentro hacia fuera
    return I.svg(), I.caja_px()


# ---------------------------------------------------------------------------
# Tipografía y composición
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
    return o, x + lado + r          # (círculos, borde derecho de la tinta)


def _caja_glifo(fuente, ch):
    from fontTools.pens.boundsPen import BoundsPen
    bp = BoundsPen(fuente.gs)
    fuente.gs[fuente.cmap[ord(ch)]].draw(bp)
    return bp.bounds          # (xmin, ymin, xmax, ymax) en unidades de fuente


def _tinta_h(fuente, texto, x, tam, espaciado=0.0):
    """(x izq., x dcha.) de la tinta de `texto` colocado con origen en x."""
    esc = tam / fuente.upm
    izq, dcho = None, x
    for ch in texto:
        g = fuente.cmap[ord(ch)]
        caja = _caja_glifo(fuente, ch)
        if caja:
            izq = x + caja[0] * esc if izq is None else izq
            dcho = max(dcho, x + caja[2] * esc)
        x += fuente.hmtx[g][0] * esc + espaciado
    return izq, dcho


def _x_letras(fuente, texto, x, tam, espaciado=0.0):
    """Origen x de cada letra de `texto` colocado con origen en x."""
    xs = []
    for ch in texto:
        xs.append(x)
        x += fuente.hmtx[fuente.cmap[ord(ch)]][0] * tam / fuente.upm + espaciado
    return xs


# Robot: escala en px por mm (0,88 en la versión anterior; +15 %, el máximo
# que cabe en 400 px de alto) y centro: ROBOT_CX = None lo centra en horizontal
# entre la tinta de la columna izquierda y el badge; ROBOT_CY = None, en
# vertical en el lienzo.
ROBOT_CX, ROBOT_CY, ROBOT_ESC = None, None, round(0.88 * 1.15, 3)

MARGEN = 64                  # px de los bordes izquierdo y derecho a la tinta

# Columna izquierda: logotipo + filete + dos líneas, como un bloque centrado
# en vertical (líneas base relativas a la del logotipo, en px)
LOGO_TAM, LOGO_K = 104, 0.655          # tamaño de diseño y escala del logotipo
FILETE_DY = 30                         # línea base del logo -> filete
LINEA_DY = 40                          # filete -> línea base de la frase
MICRO_DY = 27                          # frase -> línea base del microtexto
MICRO_TAM, MICRO_ESP = 12.5, 0.8       # microtexto «ESP32-S3 - ESP-IDF - FOC»

# Badge «OPEN SOURCE»: una línea en vertical (se lee de abajo arriba) dentro de
# un rectángulo de trazo fino lima, sin relleno, centrado con el robot
BADGE_TAM, BADGE_ESP = 13, 3.2         # mono negrita, px y espaciado entre letras
BADGE_PAD_L, BADGE_PAD_T = 15, 9       # relleno interior: a lo largo / a lo ancho
BADGE_TRAZO = 1

# Retícula de anclaje detrás del robot: puntos sobre la red isométrica del
# dibujo (paso RET_PASO mm), con un degradado radial que los apaga
RET_PASO = 20
RET_OPACIDAD = 0.22


def reticula(cx, cy, esc, caja):
    """defs + rect de la retícula isométrica de puntos, centrada en el robot."""
    s = RET_PASO * esc
    w, h = 2 * C30 * s, s                  # celda: dos puntos de la red isométrica
    x0, y0, x1, y1 = caja
    mx, my = (x0 + x1) / 2, (y0 + y1) / 2 + (y1 - y0) * 0.12
    rx, ry = (x1 - x0) * 0.80, (y1 - y0) * 0.62
    defs_ = [
        f'<pattern id="pRet" patternUnits="userSpaceOnUse" x="{n(cx)}" y="{n(cy)}" '
        f'width="{w:.3f}" height="{h:.3f}">',
        f'  <circle cx="{w / 4:.3f}" cy="{h / 4:.3f}" r=".95" fill="{CREMA}"/>',
        f'  <circle cx="{3 * w / 4:.3f}" cy="{3 * h / 4:.3f}" r=".95" fill="{CREMA}"/>',
        '</pattern>',
        f'<radialGradient id="gRet" gradientUnits="userSpaceOnUse" cx="{n(mx)}" cy="{n(my)}" r="{n(rx)}" '
        f'gradientTransform="translate({n(mx)} {n(my)}) scale(1 {f"{ry / rx:.3f}".lstrip("0")}) translate({n(-mx)} {n(-my)})">',
        '  <stop offset="0" stop-color="#fff"/>',
        '  <stop offset=".55" stop-color="#fff" stop-opacity=".55"/>',
        '  <stop offset="1" stop-color="#fff" stop-opacity="0"/>',
        '</radialGradient>',
        '<mask id="mRet" maskUnits="userSpaceOnUse" x="0" y="0" width="100%" height="100%">',
        f'  <rect width="{W}" height="{H}" fill="url(#gRet)"/>',
        '</mask>',
    ]
    uso = (f'<rect width="{W}" height="{H}" fill="url(#pRet)" mask="url(#mRet)" '
           f'opacity="{str(RET_OPACIDAD).lstrip("0")}"/>')
    return defs_, uso


def badge(fuente, x_dcho, cy, color=LIMA):
    """«OPEN SOURCE» girado 90° (de abajo arriba) en un rectángulo fino.
    Devuelve (elementos, caja (x0, y0, x1, y1) del rectángulo)."""
    texto = "OPEN SOURCE"
    esc = BADGE_TAM / fuente.upm
    cap = _caja_glifo(fuente, "E")[3] * esc
    ti, td = _tinta_h(fuente, texto, 0, BADGE_TAM, BADGE_ESP)
    largo, ancho = td - ti + 2 * BADGE_PAD_L, cap + 2 * BADGE_PAD_T
    # rectángulo con los bordes en medio píxel (trazo de 1 px nítido)
    x1 = round(x_dcho) - 0.5
    x0 = x1 - round(ancho)
    y0 = round(cy - largo / 2) + 0.5
    y1 = y0 + round(largo)
    bx, by = (x0 + x1) / 2, (y0 + y1) / 2
    # texto en un sistema girado -90°: (u, v) -> (bx + v, by - u)
    u0 = -(ti + td) / 2
    texto_d = fuente.path(texto, u0, cap / 2, BADGE_TAM, BADGE_ESP)
    o = [f'<rect x="{n(x0)}" y="{n(y0)}" width="{n(x1 - x0)}" height="{n(y1 - y0)}" fill="none" '
         f'stroke="{color}" stroke-width="{BADGE_TRAZO}"/>',
         f'<path transform="translate({n(bx)} {n(by)}) rotate(-90)" d="{texto_d}" fill="{color}"/>']
    return o, (x0 - BADGE_TRAZO / 2, y0 - BADGE_TRAZO / 2, x1 + BADGE_TRAZO / 2, y1 + BADGE_TRAZO / 2)


def banner(F, mono_fino=None):
    mf = mono_fino or F["mono"]

    # --- columna izquierda: medidas -----------------------------------------
    x0 = MARGEN
    logo = "V.E.G.A."
    cap = 0.727 * LOGO_TAM * LOGO_K        # altura de mayúscula de Inter Display
    aw = F["black"].ancho(logo, LOGO_TAM, 4) * LOGO_K
    alto_bloque = cap + FILETE_DY + LINEA_DY + MICRO_DY
    base = round((H - alto_bloque) / 2 + cap)          # línea base del logotipo
    y_filete = base + FILETE_DY + 0.5
    y_linea = base + FILETE_DY + LINEA_DY
    y_micro = y_linea + MICRO_DY
    gx = x0 + aw + 31
    rejilla, rejilla_dcho = rejilla_puntos(gx + cap * 0.085, base - cap + cap * 0.085, cap * 0.83)
    frase = (F["medium"], "Wheel-legged biped robot.", y_linea, 19, 0.2)
    micro = "ESP32-S3 - ESP-IDF - FOC"
    izq_dcho = max(rejilla_dcho,
                   _tinta_h(frase[0], frase[1], x0 + 2, frase[3], frase[4])[1],
                   _tinta_h(mf, micro, x0 + 2, MICRO_TAM, MICRO_ESP)[1])

    # --- robot y badge -------------------------------------------------------
    _, (b0, a0, b1, a1) = robot(0, 0, ROBOT_ESC)
    cy = ROBOT_CY if ROBOT_CY is not None else (H - (a1 - a0)) / 2 - a0
    badge_o, caja_b = badge(F["mono"], W - MARGEN, cy + (a0 + a1) / 2)
    cx = ROBOT_CX if ROBOT_CX is not None else (izq_dcho + caja_b[0]) / 2 - (b0 + b1) / 2
    svg_robot, caja_r = robot(cx, cy, ROBOT_ESC)
    rx0, ry0, rx1, ry1 = caja_r
    ret_defs, ret_uso = reticula(cx, cy, ROBOT_ESC, caja_r)

    # --- SVG -------------------------------------------------------------------
    c = [f'<rect width="{W}" height="{H}" fill="{FONDO}"/>',
         '<defs>', *("  " + l for l in defs() + ret_defs), '</defs>',
         # grano de impresión (sutil, mismo color: no cambia el fondo)
         f'<rect width="{W}" height="{H}" filter="url(#fGrano)" opacity=".06"/>',
         # anclaje: retícula isométrica de puntos, muy tenue, detrás del robot
         ret_uso,
         svg_robot]

    # logotipo (mismo dibujo, escalado) + rejilla 4 x 4 del ojo derecho
    c.append(f'<path transform="translate({x0} {base}) scale({LOGO_K})" '
             f'd="{F["black"].path(logo, 0, 0, LOGO_TAM, 4)}" fill="{CREMA}"/>')
    c += rejilla
    # filete fino que une el logotipo con las líneas de abajo
    c.append(f'<path d="M{x0 + 2} {n(y_filete)}H{n(rejilla_dcho)}" stroke="{CREMA}" '
             f'stroke-width="1" opacity=".22"/>')
    f, t, y, tm, e = frase
    c.append(f'<path d="{f.path(t, x0 + 2, y, tm, e)}" fill="{CREMA}"/>')
    # microtexto en crema; los guiones separadores (« - »), en lima
    xs = _x_letras(mf, micro, x0 + 2, MICRO_TAM, MICRO_ESP)
    sep = {i for i, ch in enumerate(micro) if ch == "-" and micro[i - 1] == " "}
    d_crema = " ".join(p for i, ch in enumerate(micro) if i not in sep and ch != " "
                       for p in [mf.path(ch, xs[i], y_micro, MICRO_TAM)])
    d_lima = " ".join(mf.path("-", xs[i], y_micro, MICRO_TAM) for i in sorted(sep))
    c.append(f'<path d="{d_crema}" fill="{CREMA}"/>')
    c.append(f'<path d="{d_lima}" fill="{LIMA}"/>')

    # «OPEN SOURCE»: badge vertical a la derecha
    c += badge_o

    print(f"robot: esc {ROBOT_ESC} px/mm, x {rx0:.1f}-{rx1:.1f}, y {ry0:.1f}-{ry1:.1f} "
          f"({rx1 - rx0:.1f} x {ry1 - ry0:.1f}); columna izq.: x {x0}-{izq_dcho:.1f}, "
          f"y {base - cap:.1f}-{y_micro:.1f}; badge: x {caja_b[0]:.1f}-{caja_b[2]:.1f}, "
          f"y {caja_b[1]:.1f}-{caja_b[3]:.1f}; huecos: izq. {rx0 - izq_dcho:.1f}, "
          f"dcho. {caja_b[0] - rx1:.1f}", file=sys.stderr)

    titulo = ("VEGA — wheel-legged biped robot, isometric line drawing. "
              "ESP32-S3, ESP-IDF, FOC. Open source.")
    cuerpo_svg = "\n".join("  " + l for l in "\n".join(c).split("\n"))
    return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
            f'role="img" aria-label="{titulo}">\n  <title>{titulo}</title>\n{cuerpo_svg}\n</svg>\n')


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
