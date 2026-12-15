#!/usr/bin/env python3
"""Banner del README (assets/banner.svg), versión minimalista «cartel de producto».

Inspirado en los carteles de producto de Sony de 1999-2004: un único color de
fondo plano (tinta casi negra cálida), mucho aire, el producto como héroe
—dibujado como una isométrica de plano de conjunto: line art crema de trazo
fino, sin rellenos de color y con cotas reales del plano de la memoria
(fig. 5.4)—, logotipo arriba a la izquierda y detalles tipográficos pequeños.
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
LIMA = "#d8f23a"     # un único acento tipográfico: «OPEN SOURCE»

# Ojo derecho: rejilla 4 x 4, punto encendido en fila 2 / columna 3 (1-indexado)
REJILLA_N = 4
REJILLA_ROJO = (2, 3)


def n(v):
    return f"{v:.1f}".rstrip("0").rstrip(".")


def defs():
    return '''<defs>
<filter id="fGrano" x="0" y="0" width="100%" height="100%">
 <feTurbulence type="fractalNoise" baseFrequency=".9" numOctaves="2" seed="7" result="r"/>
 <feColorMatrix in="r" type="matrix" values="0 0 0 0 1  0 0 0 0 .95  0 0 0 0 .85  0 0 0 .9 -.38"/>
</filter>
</defs>'''


# ---------------------------------------------------------------------------
# Robot: vista isométrica (30°) en line art, como un plano de conjunto, con
# cotas reales tomadas del plano de la memoria (fig. 5.4, «Plano de conjunto —
# robot VEGA», cotas en mm). Toda la geometría está en mm y sale de ese plano:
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
T_COTA = 0.7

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

    def p(self, A, B, z):
        return (self.cx + (A - B) * C30 * self.esc, self.cy + ((A + B) * S30 - z) * self.esc)

    @staticmethod
    def _d(pts, cerrar=True):
        return "M" + "L".join(f"{n(x)} {n(y)}" for x, y in pts) + ("Z" if cerrar else "")

    def path2d(self, pts, trazo=CREMA, ancho=T_DETALLE, relleno=None, cerrar=True, extra=""):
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
        return f'<g stroke-linejoin="round" stroke-linecap="round">{"".join(self.o)}</g>'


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

    # cara frontal (plano B = 83,9): ojos, ranuras y boca, con las cotas del alzado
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


# --- cotas -------------------------------------------------------------------
# Cifras del plano de conjunto (fig. 5.4), con coma decimal. Cada cota se dibuja
# en su plano: líneas de referencia desde la arista medida, línea de cota con
# flechas y la cifra en mono pequeña, alineada con la línea.

class Cotas:
    def __init__(self, I, fuente, tam=11.0):
        self.I, self.F, self.tam = I, fuente, tam
        self.o = []

    def _l(self, a, b, ancho=T_COTA, op=".85"):
        self.o.append(f'<path d="M{n(a[0])} {n(a[1])}L{n(b[0])} {n(b[1])}" stroke="{CREMA}" '
                      f'stroke-width="{ancho}" opacity="{op}" fill="none"/>')

    def _flecha(self, punta, hacia):
        """Flecha rellena con la punta en `punta`, apuntando en dirección `hacia` (2D)."""
        ux, uy = hacia
        L = math.hypot(ux, uy)
        ux, uy = ux / L, uy / L
        lf, af = 6.5, 1.9
        b = (punta[0] - ux * lf, punta[1] - uy * lf)
        p1 = (b[0] - uy * af, b[1] + ux * af)
        p2 = (b[0] + uy * af, b[1] - ux * af)
        self.o.append(f'<path d="M{n(punta[0])} {n(punta[1])}L{n(p1[0])} {n(p1[1])}L{n(p2[0])} {n(p2[1])}Z" '
                      f'fill="{CREMA}" opacity=".9"/>')

    def _texto(self, M, ang, texto, sep=3.2, lado=1):
        cap = 0.73 * self.tam
        y = -sep if lado > 0 else sep + cap
        d = self.F.path(texto, 0, y, self.tam, 0.3, ancla="middle")
        self.o.append(f'<g transform="translate({n(M[0])} {n(M[1])}) rotate({n(ang)})">'
                      f'<path d="{d}" fill="{CREMA}"/></g>')

    def lineal(self, q1, q2, p1, p2, texto, lado=1, hueco=2.0, sobra=3.0, pos=0.5):
        """q1, q2: puntos medidos (3D); p1, p2: extremos de la línea de cota (3D)."""
        I = self.I
        for q, p in ((q1, p1), (q2, p2)):
            v = [pi - qi for pi, qi in zip(p, q)]
            L = math.sqrt(sum(c * c for c in v))
            if L < 1e-6:
                continue
            u = [c / L for c in v]
            a = I.p(*[qi + ui * hueco for qi, ui in zip(q, u)])
            b = I.p(*[pi + ui * sobra for pi, ui in zip(p, u)])
            self._l(a, b, op=".6")
        P1, P2 = I.p(*p1), I.p(*p2)
        self._l(P1, P2)
        self._flecha(P1, (P1[0] - P2[0], P1[1] - P2[1]))
        self._flecha(P2, (P2[0] - P1[0], P2[1] - P1[1]))
        dx, dy = P2[0] - P1[0], P2[1] - P1[1]
        if dx < -1e-6 or (abs(dx) < 1e-6 and dy > 0):
            dx, dy = -dx, -dy
        ang = math.degrees(math.atan2(dy, dx))
        M = (P1[0] + (P2[0] - P1[0]) * pos, P1[1] + (P2[1] - P1[1]) * pos)
        self._texto(M, ang, texto, lado=lado)

    def diametro(self, q, codo, fin, texto):
        """Cota de diámetro con línea de referencia: flecha en q (2D), codo y
        repisa horizontal hasta `fin`, con la cifra encima."""
        self._l(codo, q)
        self._l(codo, fin)
        self._flecha(q, (q[0] - codo[0], q[1] - codo[1]))
        x = min(codo[0], fin[0]) + 2
        d = self.F.path(texto, x, codo[1] - 3.2, self.tam, 0.3)
        self.o.append(f'<path d="{d}" fill="{CREMA}"/>')

    def svg(self):
        return f'<g stroke-linecap="round">{"".join(self.o)}</g>'


def robot(F_cota, cx, cy, esc):
    """Isométrica del robot con el origen (A = B = z = 0) en (cx, cy) px."""
    I = Iso(cx, cy, esc)
    # suelo: línea de contacto entre las dos ruedas (z = 0, B = eje de rueda)
    I.poli([(-A_RUEDA, EJE[0], 0), (A_RUEDA, EJE[0], 0)], ancho=T_DETALLE, cerrar=False, extra=' opacity=".3"')
    for pz in reversed(ORDEN_PATA):          # pata del fondo: de fuera hacia dentro
        pata(I, -1, [pz])
    cuerpo(I)
    pata(I, 1, ORDEN_PATA)                   # pata visible: de dentro hacia fuera

    K = Cotas(I, F_cota)
    bz = EJE[0]
    # 211,4: altura total, del suelo (contacto de la rueda) a lo alto de las placas
    K.lineal((-A_EXT - 3, bz, 0), (-A_PLACA, bz, Z_PLACA),
             (-185, bz, 0), (-185, bz, Z_PLACA), "211,4")
    # 120,4: altura libre bajo la base, en la arista frontal inferior
    K.lineal((40, bz, 0), (40, B_FRENTE, Z_BASE), (40, 92, 0), (40, 92, Z_BASE), "120,4")
    # 257: vía (planos medios de las ruedas) y 287: anchura total (caras exteriores)
    K.lineal((-A_RUEDA, bz, 0), (A_RUEDA, bz, 0), (-A_RUEDA, 98, 0), (A_RUEDA, 98, 0), "257")
    K.lineal((-A_EXT, bz + 23, 0), (A_EXT, bz + 23, 0), (-A_EXT, 126, 0), (A_EXT, 126, 0), "287")
    # Ø80: rueda visible
    a = math.radians(-35)
    q = I.p(135.5, EJE[0] - R_RUEDA * math.cos(a), EJE[1] + R_RUEDA * math.sin(a))
    codo = (q[0] + 26, q[1] + 24)
    K.diametro(q, codo, (codo[0] + 34, codo[1]), "Ø80")
    return I.svg() + K.svg()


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


# Posición y escala del robot (px): origen A = B = z = 0 y px por mm
ROBOT_CX, ROBOT_CY, ROBOT_ESC = 850, 264, 0.80


def banner(F, mono_fino=None):
    mf = mono_fino or F["mono"]
    c = [f'<rect width="{W}" height="{H}" fill="{FONDO}"/>', defs()]
    # grano de impresión (sutil, mismo color: no cambia el fondo)
    c.append(f'<rect width="{W}" height="{H}" filter="url(#fGrano)" opacity=".06"/>')

    # producto: isométrica acotada, descentrada a la derecha
    c.append(robot(mf, ROBOT_CX, ROBOT_CY, ROBOT_ESC))

    # cajetín discreto arriba a la derecha
    c.append(f'<path d="{mf.path("VEGA · PLANO DE CONJUNTO · COTAS EN MM", W - 64, 52, 9, 0.6, ancla="end")}" '
             f'fill="{CREMA}" opacity=".5"/>')

    # logotipo arriba a la izquierda (mismo dibujo, escalado)
    x0, base = 64, 116
    tam, k = 104, 0.655
    aw = F["black"].ancho("V.E.G.A", tam, 4) * k
    c.append(f'<g transform="translate({x0} {base}) scale({k})">'
             f'<path d="{F["black"].path("V.E.G.A", 0, 0, tam, 4)}" fill="{CREMA}"/></g>')
    cap = 0.727 * tam * k          # altura de mayúscula de Inter Display
    gx = x0 + aw + 31
    c.append(rejilla_puntos(gx + cap * 0.085, base - cap + cap * 0.085, cap * 0.83))

    # una línea + microtexto de catálogo, abajo a la izquierda
    c.append(f'<path d="{F["medium"].path("Wheel-legged biped robot.", x0 + 2, 318, 19, 0.2)}" fill="{CREMA}"/>')
    c.append(f'<path d="{mf.path("ESP32-S3 - ESP-IDF - FOC", x0 + 2, 344, 10.5, 0.6)}" fill="{CREMA}" opacity=".55"/>')

    # pie, abajo a la derecha, en lima
    c.append(f'<path d="{mf.path("OPEN SOURCE", W - 64, 344, 16, 1.0, ancla="end")}" fill="{LIMA}"/>')

    titulo = ("VEGA — wheel-legged biped robot, isometric assembly drawing with real dimensions in mm "
              "(287 overall width, 257 track, 211.4 height, 120.4 ground clearance, 80 mm wheels). "
              "ESP32-S3, ESP-IDF, FOC. Open source.")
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
