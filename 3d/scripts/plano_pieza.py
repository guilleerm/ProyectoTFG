# plano_pieza.py — Anexo C: láminas de despiece acotadas de la pata L (tibia, fémur, biela).
#
# Uso (sin ventana, no toca 3D/):
#   PIEZA=tibia freecadcmd -c "exec(open('/home/guille/Compartidos/TFG/DocumentosVarios/figuras_src/plano_pieza.py').read())"
#   PIEZA=todas …            (las tres; es el valor por defecto)
#   SOLO_COMPONER=1 python3 plano_pieza.py   (rehace solo las láminas desde el HLR guardado; stdlib)
#
# Etapa 1 (FreeCAD/TechDraw): copia el modelo a scratch, lleva cada pieza a su marco propio
#   (Z = eje entre los dos agujeros de referencia, Y = espesor = eje x del CAD, X = Y × Z),
#   crea DrawPage (A4_Landscape_blank) + DrawProjGroup en primer diedro (Front, Left, Top),
#   hace el HLR, saca cada vista con TechDraw.viewPartAsSvg y mide la pieza en ese marco:
#   caras cilíndricas (centro, radio, extensión en Y), planos de espesor y extremos por
#   teselado fino (0,05 mm), no por BoundBox.
# Etapa 2 (Python): compone la lámina (vistas + cotas ISO dibujadas con los valores medidos +
#   cajetín) en un SVG de 157,48 mm de ancho (1860 px exactos a 300 ppp), que es el ancho de
#   texto de upm-report.cls (448,13 pt = 157,5 mm) por debajo: con width=\linewidth la escala
#   del cajetín se cumple (error 0,01 %) sin desbordar el margen. PNG 300 ppp y PDF con rsvg-convert.
import os, shutil, subprocess, json, math, re, sys

SCR = os.environ.get('SCR', os.path.expanduser('~/.hermes/cache/scratch/despiece'))
os.makedirs(SCR, exist_ok=True)
ORIGEN = os.environ.get('ORIGEN', '/home/guille/Compartidos/TFG/3D/CuerpoRobot_ensamblado.FCStd')
OUTDIR = os.environ.get('OUTDIR', '/home/guille/Compartidos/TFG/memoria/figuras')
PIEZA = os.environ.get('PIEZA', 'todas')

# Piezas: objeto, agujero de referencia inferior y superior en coordenadas (y, z) locales del
# Body (las del diseño; el Placement de la postura no cuenta), escala y nombre de fichero.
PIEZAS = {
    'tibia': dict(obj='Body015', nombre='Tibia izquierda (TibiaL)', abajo=(-53.328, -34.36), arriba=(69.0, -34.36),
                  escala=1.0, fichero='figC_2_tibia', material='PETG naranja'),
    'femur': dict(obj='Body011', nombre='Fémur izquierdo (FemurL)', abajo=(35.0, -34.36), arriba=(35.0, 15.0),
                  escala=1.0, fichero='figC_3_femur', material='PETG naranja'),
    'biela': dict(obj='Body014', nombre='Biela izquierda (BielaL)', abajo=(66.0, -5.0), arriba=(66.019, 72.0),
                  escala=1.0, fichero='figC_4_biela', material='PETG naranja'),
}
lista = list(PIEZAS) if PIEZA == 'todas' else [PIEZA]

fdir = os.path.join(SCR, 'fonts'); os.makedirs(fdir, exist_ok=True)
shutil.copy('/usr/share/freecad/Mod/TechDraw/Resources/fonts/osifont-lgpl3fe.ttf', fdir)
open(os.path.join(SCR, 'fonts.conf'), 'w').write(
    '<?xml version="1.0"?><!DOCTYPE fontconfig SYSTEM "fonts.dtd"><fontconfig>'
    '<include ignore_missing="yes">/etc/fonts/fonts.conf</include><dir>%s</dir>'
    '<cachedir>%s/fontcache</cachedir></fontconfig>' % (fdir, SCR))
os.environ['FONTCONFIG_FILE'] = os.path.join(SCR, 'fonts.conf')

# ======================= ETAPA 1 =======================
if not os.environ.get('SOLO_COMPONER'):
    import FreeCAD as App, TechDraw, time
    MODELO = os.path.join(SCR, 'modelo.FCStd')
    shutil.copy(ORIGEN, MODELO)                     # copia; nunca se guarda
    d = App.openDocument(MODELO)
    for clave in lista:
        cfg = PIEZAS[clave]
        o = d.getObject(cfg['obj'])
        assert o is not None, cfg['obj']
        loc = o.Shape.copy(); loc.Placement = App.Placement()        # geometría de diseño del Body
        (ya, za), (yb, zb) = cfg['abajo'], cfg['arriba']
        L = math.hypot(yb - ya, zb - za)
        ez = App.Vector(0, (yb - ya) / L, (zb - za) / L)             # Z: del agujero de abajo al de arriba
        ey = App.Vector(1, 0, 0)                                     # Y: espesor (x del CAD)
        ex = ey.cross(ez)                                            # X = Y × Z (triedro directo)
        m = App.Matrix(ex.x, ex.y, ex.z, 0, ey.x, ey.y, ey.z, 0, ez.x, ez.y, ez.z, 0, 0, 0, 0, 1)
        org = App.Vector(0, ya, za)
        # el origen x se pone en la cara de fuera (mínimo x local), para que Y empiece en 0
        xmin_loc = min(p.x for p in loc.tessellate(0.05)[0])
        org.x = xmin_loc
        m.move(-(m.multVec(org)))
        sh = loc.copy()
        sh.transformShape(m)                                         # rígida: conserva planos y cilindros
        assert abs(sh.Volume - o.Shape.Volume) < 1e-6, (sh.Volume, o.Shape.Volume)
        pts = sh.tessellate(0.05)[0] + [v.Point for v in sh.Vertexes]
        ext = {a + f: (min if f == 'min' else max)(getattr(p, a) for p in pts) for a in 'xyz' for f in ('min', 'max')}
        ob = sh.optimalBoundingBox(False, False)                     # exacta sobre la geometría (sin malla)
        ext_opt = dict(xmin=ob.XMin, xmax=ob.XMax, ymin=ob.YMin, ymax=ob.YMax, zmin=ob.ZMin, zmax=ob.ZMax)
        cil = []
        for i, f in enumerate(sh.Faces):
            if type(f.Surface).__name__ == 'Cylinder':
                c = f.Surface; ax = c.Axis; fb = f.BoundBox
                cil.append(dict(cara=i + 1, r=c.Radius, ax=[ax.x, ax.y, ax.z],
                                c=[c.Center.x, c.Center.y, c.Center.z],
                                bb=[fb.XMin, fb.XMax, fb.YMin, fb.YMax, fb.ZMin, fb.ZMax], area=f.Area))
        planos = []
        for i, f in enumerate(sh.Faces):
            if type(f.Surface).__name__ == 'Plane':
                n = f.normalAt(0, 0); fb = f.BoundBox
                planos.append(dict(cara=i + 1, n=[n.x, n.y, n.z], p=[f.Vertexes[0].Point.x, f.Vertexes[0].Point.y, f.Vertexes[0].Point.z],
                                   bb=[fb.XMin, fb.XMax, fb.YMin, fb.YMax, fb.ZMin, fb.ZMax], area=f.Area))
        # contorno de la vista de perfil: puntos teselados para buscar extremos locales
        pf = d.addObject('Part::Feature', 'Pieza_' + clave); pf.Shape = sh
        pg = d.addObject('TechDraw::DrawPage', 'Pag_' + clave)
        tp = d.addObject('TechDraw::DrawSVGTemplate', 'Tpl_' + clave)
        tp.Template = App.getResourceDir() + 'Mod/TechDraw/Templates/ISO/A4_Landscape_blank.svg'
        pg.Template = tp; pg.Scale = cfg['escala']
        g = d.addObject('TechDraw::DrawProjGroup', 'Grupo_' + clave)
        pg.addView(g)
        g.Source = [pf]; g.ProjectionType = 'First angle'; g.ScaleType = 'Custom'; g.Scale = cfg['escala']
        for v in ('Front', 'Left', 'Top'):
            g.addProjection(v)
        g.Anchor.Direction = App.Vector(0, -1, 0); g.Anchor.XDirection = App.Vector(1, 0, 0)
        t0 = time.time(); d.recompute()
        for it in g.Views:
            while not it.getVisibleEdges() and time.time() - t0 < 300:
                time.sleep(1)
        vistas = {}
        for it in g.Views:
            vistas[it.Type] = dict(svg=TechDraw.viewPartAsSvg(it), scale=it.getScale(),
                                   dir=[it.Direction.x, it.Direction.y, it.Direction.z],
                                   xdir=[it.XDirection.x, it.XDirection.y, it.XDirection.z])
            print(clave, it.Type, vistas[it.Type]['dir'], vistas[it.Type]['xdir'], 'escala', it.getScale())
        # puntos (en el marco de la pieza) para el recorte y para buscar extremos
        json.dump(dict(clave=clave, cfg=cfg, volumen=sh.Volume, area=sh.Area, L_ref=L, ext=ext, ext_opt=ext_opt, cil=cil, planos=planos,
                       vistas=vistas, pts=[[p.x, p.y, p.z] for p in pts[::3]], t_hlr=time.time() - t0),
                  open(os.path.join(SCR, 'hlr_%s.json' % clave), 'w'))
        print('%s V=%.3f mm3  ext %s  opt %s  HLR %.1f s' % (clave, sh.Volume, {k: round(v, 3) for k, v in ext.items()},
              {k: round(v, 4) for k, v in ext_opt.items()}, time.time() - t0))
    # comprobación de las barras de la pata con la geometría del CAD (marco global, postura del fichero)
    def glob(n, y, z):
        ob = d.getObject(n); p = ob.Placement.multVec(App.Vector(0, y, z)); return (p.y, p.z)
    Ag = glob('Body011', 35.0, 15.0); Bg = glob('Body011', 35.0, -34.36); Bt = glob('Body015', 35.0, -34.36)
    Ct = glob('Body015', 69.0, -34.36); Cb = glob('Body014', 66.0, -5.0); Db = glob('Body014', 66.019, 72.0)
    Da = glob('Body012', 66.0, 72.0); Et = glob('Body015', -53.328, -34.36)
    dd = lambda p, q: math.hypot(p[0] - q[0], p[1] - q[1])
    barras = dict(A=Ag, B_femur=Bg, B_tibia=Bt, C_tibia=Ct, C_biela=Cb, D_biela=Db, D_anclaje=Da, E=Et,
                  AB=dd(Ag, Bg), BC=dd(Bt, Ct), CD=dd(Cb, Db), DA=dd(Da, Ag), EB=dd(Et, Bt),
                  BB=dd(Bg, Bt), CC=dd(Ct, Cb), DD=dd(Db, Da))
    tyre = d.getObject('Part__Feature035').Shape
    zs = min(p.z for p in tyre.tessellate(0.05)[0]); base = d.getObject('Body').Shape
    zb = min(p.z for p in base.tessellate(0.05)[0])
    barras.update(z_suelo=zs, z_base_inf=zb, altura_libre=zb - zs)
    json.dump(barras, open(os.path.join(SCR, 'barras.json'), 'w'), indent=1)
    print(json.dumps(barras, indent=1))
    App.closeDocument(d.Name)                       # sin guardar

# ======================= ETAPA 2 =======================
# Todo en mm de papel. A escala 1:1 un mm de papel es un mm de pieza.
PPP = 300
PX = 25.4 / PPP                     # 1 px a 300 ppp en mm
LW = 1860 * PX                      # 157,48 mm ≤ \linewidth (157,5 mm); múltiplo exacto de px
CW = 78.0                           # ancho del cajetín (80 con la lámina de 160; 78 para que no pise la planta de la tibia)
W_VIS, W_FINA = 0.35, 0.18          # aristas vistas / líneas finas (cota, auxiliar, eje)
TXT = 3.5                           # altura del texto de cota (mínimo pedido)
FLECHA_L, FLECHA_A = 3.0, 1.0
SOBRE, HUECO = 2.0, 1.0             # exceso de la línea auxiliar y separación a la pieza
NIVEL = 8.0                         # separación entre líneas de cota paralelas
EJE = '6,1,1,1'                     # trazo y punto (ejes)
OCULTA = '2,1'                      # trazo (aristas ocultas dibujadas a mano)
FONT = 'osifont, DejaVu Sans, sans-serif'
CHAR = 0.50                         # ancho medio de carácter de osifont / altura (medido: 0,46)


def num(v):
    """Valor de cota: entero si está a menos de 0,02 mm de un entero; si no, 1 o 2 decimales con coma."""
    if abs(v - round(v)) < 0.02:
        return '%d' % round(v)
    r2 = round(v, 2)
    t = ('%.1f' % r2) if abs(r2 * 10 - round(r2 * 10)) < 1e-6 else ('%.2f' % r2)
    return t.replace('.', ',')


def numv(v):
    return float(num(v).replace(',', '.'))


class Lamina:
    def __init__(self, H):
        self.H = H
        self.s = H['cfg']['escala']
        self.out = []          # cotas y anotaciones
        self.cotas = []        # (descripción, valor medido, texto)
        self.cajas_txt = []    # cajas de texto en papel (para la comprobación de solapes)
        E = H['ext_opt']
        self.rng = {'x': (E['xmin'], E['xmax']), 'y': (E['ymin'], E['ymax']), 'z': (E['zmin'], E['zmax'])}
        self.vis = {}
        for k, v in H['vistas'].items():
            dr, xd = v['dir'], v['xdir']
            vd = [dr[1] * xd[2] - dr[2] * xd[1], dr[2] * xd[0] - dr[0] * xd[2], dr[0] * xd[1] - dr[1] * xd[0]]
            # extremos exactos de la vista: proyección de la caja (las vistas son paralelas a los ejes)
            def rngp(vec):
                ax = max(range(3), key=lambda i: abs(vec[i])); lo, hi = self.rng['xyz'[ax]]
                return sorted((lo * vec[ax], hi * vec[ax]))
            self.vis[k] = dict(xd=xd, vd=vd, u=rngp(xd), v=rngp(vd))
        self.pos = {}

    def size(self, k):
        u, v = self.vis[k]['u'], self.vis[k]['v']
        return (self.s * (u[1] - u[0]), self.s * (v[1] - v[0]))

    def P(self, k, x, y, z):
        V = self.vis[k]; p = (x, y, z)
        u = sum(p[i] * V['xd'][i] for i in range(3)); v = sum(p[i] * V['vd'][i] for i in range(3))
        cu = (V['u'][0] + V['u'][1]) / 2; cv = (V['v'][0] + V['v'][1]) / 2
        X, Y = self.pos[k]
        return (X + self.s * (u - cu), Y - self.s * (v - cv))

    def caja(self, k):          # caja de la vista en papel: x0, y0, x1, y1
        w, h = self.size(k); X, Y = self.pos[k]
        return (X - w / 2, Y - h / 2, X + w / 2, Y + h / 2)

    # ---------- primitivas
    def line(self, a, b, w=W_FINA, dash=None):
        da = ' stroke-dasharray="%s"' % dash if dash else ''
        self.out.append('<line x1="%.3f" y1="%.3f" x2="%.3f" y2="%.3f" stroke="#000" stroke-width="%.2f"%s/>'
                        % (a[0], a[1], b[0], b[1], w, da))

    def circle(self, c, r, w=W_FINA, dash=None):
        da = ' stroke-dasharray="%s"' % dash if dash else ''
        self.out.append('<circle cx="%.3f" cy="%.3f" r="%.3f" fill="none" stroke="#000" stroke-width="%.2f"%s/>'
                        % (c[0], c[1], r, w, da))

    def arrow(self, tip, d):    # d = vector unitario hacia la punta
        nx, ny = -d[1], d[0]
        bx, by = tip[0] - d[0] * FLECHA_L, tip[1] - d[1] * FLECHA_L
        self.out.append('<path d="M%.3f %.3f L%.3f %.3f L%.3f %.3f Z" fill="#000" stroke="none"/>'
                        % (tip[0], tip[1], bx + nx * FLECHA_A / 2, by + ny * FLECHA_A / 2,
                           bx - nx * FLECHA_A / 2, by - ny * FLECHA_A / 2))

    def text(self, p, t, rot=0, anchor='middle', size=TXT):
        self.out.append('<text x="%.3f" y="%.3f" font-family="%s" font-size="%.2f" text-anchor="%s" fill="#000"%s>%s</text>'
                        % (p[0], p[1], FONT, size, anchor,
                           ' transform="rotate(%g %.3f %.3f)"' % (rot, p[0], p[1]) if rot else '', t))
        L = CHAR * size * len(t)
        x0 = {'start': 0, 'middle': -L / 2, 'end': -L}[anchor]
        if rot == 0:
            self.cajas_txt.append((t, p[0] + x0, p[1] - size * 0.75, p[0] + x0 + L, p[1] + size * 0.05))
        else:                    # -90: el texto sube
            self.cajas_txt.append((t, p[0] - size * 0.75, p[1] - x0 - L, p[0] + size * 0.05, p[1] - x0))

    def tw(self, t, size=TXT):
        return CHAR * size * len(t)

    # ---------- cotas
    def cota_h(self, a, b, y, valor, desc, ext_a=True, ext_b=True, txt=None, lado=0, term=None):
        """Cota horizontal entre los puntos de papel a y b; línea de cota a la altura y.
        lado: 0 = texto centrado; -1/+1 = texto fuera, a la izquierda/derecha (cotas cortas).
        term = (izq, der) para cadenas de cotas cortas: 'in' flecha por dentro, 'out' flecha por fuera,
        'pt' punto (ISO 129 en cadenas sin sitio); con term, lado vale 'c', -1 o +1 para el texto."""
        t = txt or num(valor)
        for p, e in ((a, ext_a), (b, ext_b)):
            if e:
                sg = 1 if y > p[1] else -1
                self.line((p[0], p[1] + sg * HUECO), (p[0], y + sg * SOBRE))
        xa, xb = sorted((a[0], b[0]))
        if term:
            lo, hi = xa, xb
            for x, tt, sg in ((xa, term[0], -1), (xb, term[1], 1)):
                if tt == 'in':
                    self.arrow((x, y), (sg, 0))
                elif tt == 'out':
                    self.arrow((x, y), (-sg, 0))
                    lo, hi = (min(lo, x - FLECHA_L - 2), hi) if sg < 0 else (lo, max(hi, x + FLECHA_L + 2))
                else:
                    self.out.append('<circle cx="%.3f" cy="%.3f" r="0.55" fill="#000" stroke="none"/>' % (x, y))
            if lado in ('c', 0):
                self.text(((xa + xb) / 2, y - 1.0), t)
            elif lado > 0:
                hi = max(hi, xb + FLECHA_L + 3 + self.tw(t)); self.text((xb + FLECHA_L + 3, y - 1.0), t, anchor='start')
            else:
                lo = min(lo, xa - FLECHA_L - 3 - self.tw(t)); self.text((xa - FLECHA_L - 3, y - 1.0), t, anchor='end')
            self.line((lo, y), (hi, y))
            self.cotas.append((desc, valor, t))
            return
        corta = (xb - xa) < max(self.tw(t) + 1.0, 2 * FLECHA_L + 1.0)
        if corta and lado == 0:
            lado = 1
        if lado == 'r':          # flechas por dentro y texto fuera, a la derecha
            self.line((xa, y), (xb + self.tw(t) + 3, y))
            self.arrow((xa, y), (-1, 0)); self.arrow((xb, y), (1, 0))
            self.text((xb + 2, y - 1.0), t, anchor='start')
        elif lado == 'c':        # flechas por fuera y texto centrado encima (cabe el texto, no las flechas)
            self.line((xa - FLECHA_L - 2, y), (xb + FLECHA_L + 2, y))
            self.arrow((xa, y), (1, 0)); self.arrow((xb, y), (-1, 0))
            self.text(((xa + xb) / 2, y - 1.0), t)
        elif not corta and lado == 0:
            self.line((xa, y), (xb, y))
            self.arrow((xa, y), (-1, 0)); self.arrow((xb, y), (1, 0))
            self.text(((xa + xb) / 2, y - 1.0), t)
        else:                    # flechas por fuera, apuntando hacia dentro
            self.line((xa - FLECHA_L - 2, y), (xb + FLECHA_L + 2, y)) if lado == 0 else None
            if lado > 0:
                self.line((xa - FLECHA_L - 2, y), (xb + FLECHA_L + 2 + self.tw(t) + 1, y))
                self.text((xb + FLECHA_L + 3, y - 1.0), t, anchor='start')
            else:
                self.line((xa - FLECHA_L - 3 - self.tw(t), y), (xb + FLECHA_L + 2, y))
                self.text((xa - FLECHA_L - 3, y - 1.0), t, anchor='end')
            self.arrow((xa, y), (1, 0)); self.arrow((xb, y), (-1, 0))
        self.cotas.append((desc, valor, t))

    def cota_v(self, a, b, x, valor, desc, ext_a=True, ext_b=True, txt=None, lado=0):
        """Cota vertical; línea de cota en x. Texto girado -90° a la izquierda de la línea.
        lado: 0 centrado; +1 fuera por arriba; -1 fuera por abajo."""
        t = txt or num(valor)
        for p, e in ((a, ext_a), (b, ext_b)):
            if e:
                sg = 1 if x > p[0] else -1
                self.line((p[0] + sg * HUECO, p[1]), (x + sg * SOBRE, p[1]))
        ya, yb = sorted((a[1], b[1]))
        corta = (yb - ya) < max(self.tw(t) + 1.0, 2 * FLECHA_L + 1.0)
        if corta and lado == 0:
            lado = 1
        if not corta and lado == 0:
            self.line((x, ya), (x, yb))
            self.arrow((x, ya), (0, -1)); self.arrow((x, yb), (0, 1))
            self.text((x - 1.0, (ya + yb) / 2), t, rot=-90)
        else:
            if lado > 0:         # texto por encima de la cota
                self.line((x, ya - FLECHA_L - 3 - self.tw(t)), (x, yb + FLECHA_L + 2))
                self.text((x - 1.0, ya - FLECHA_L - 3), t, rot=-90, anchor='start')
            else:
                self.line((x, ya - FLECHA_L - 2), (x, yb + FLECHA_L + 3 + self.tw(t)))
                self.text((x - 1.0, yb + FLECHA_L + 3), t, rot=-90, anchor='end')
            self.arrow((x, ya), (0, 1)); self.arrow((x, yb), (0, -1))
        self.cotas.append((desc, valor, t))

    def nota(self, c, r, ang, largo, t, desc=None, valor=None, hombro=4.0):
        """Indicación con línea de referencia: flecha en la circunferencia (centro c, radio r en papel),
        a 'ang' grados (convenio matemático, y de papel hacia abajo), tramo oblicuo 'largo' y hombro horizontal."""
        a = math.radians(ang); u = (math.cos(a), -math.sin(a))
        tip = (c[0] + u[0] * r, c[1] + u[1] * r)
        k = (tip[0] + u[0] * largo, tip[1] + u[1] * largo)
        sg = 1 if u[0] >= 0 else -1
        e = (k[0] + sg * hombro, k[1])
        self.line(tip, k); self.line(k, e)
        self.arrow(tip, (-u[0], -u[1]))
        self.text((e[0] + sg * 0.8, e[1] + TXT * 0.35), t, anchor='start' if sg > 0 else 'end')
        if desc:
            self.cotas.append((desc, valor, t))

    def eje_cruz(self, c, r, extra=2.0):
        self.line((c[0] - r - extra, c[1]), (c[0] + r + extra, c[1]), dash=EJE)
        self.line((c[0], c[1] - r - extra), (c[0], c[1] + r + extra), dash=EJE)


def cil(H, r, z, x=0.0, tol=0.06):
    """Cara cilíndrica de eje Y (perpendicular al plano de la pieza) con radio r y centro (x, z)."""
    c = [c for c in H['cil'] if abs(abs(c['ax'][1]) - 1) < 1e-6 and abs(c['r'] - r) < 0.01
         and abs(c['c'][2] - z) < tol and abs(c['c'][0] - x) < tol]
    assert c, ('no encuentro el cilindro', H['clave'], r, x, z)
    return c[0]


def yplanos(H):
    return sorted({round(p['p'][1], 4) for p in H['planos'] if abs(abs(p['n'][1]) - 1) < 1e-6})


def plano_x(H, sg, lmin):
    """X de la cara plana lateral (normal ±X) más larga en Z que lmin, del lado sg."""
    c = [p for p in H['planos'] if abs(p['n'][0] - sg) < 1e-6 and p['bb'][5] - p['bb'][4] > lmin]
    assert c, ('no encuentro la cara lateral', H['clave'], sg)
    return max(c, key=lambda p: p['bb'][5] - p['bb'][4])['bb'][0]


# ---------------------------------------------------------------------------------------------
# Especificación de cada lámina: qué se acota y dónde. Todos los valores salen de H (el modelo).
# Marco de la pieza: X transversal en el plano del eslabón, Y espesor (0 = cara exterior de la
# pata), Z a lo largo del eslabón con origen en el agujero de referencia inferior.
# ---------------------------------------------------------------------------------------------
def esp_tibia(L, H):
    E = cil(H, 9.4, 0.0); B = cil(H, 4.0, 88.328); C = cil(H, 4.0, 122.328)
    zE, zB, zC = E['c'][2], B['c'][2], C['c'][2]
    xE = E['c'][0]
    ins = [cil(H, 2.0, z) for z in (79.578, 97.078, 113.578, 131.078)]          # insertos de las bridas
    mot = [cil(H, 1.25, sz * 12.021, sx * 12.021) for sx in (-1, 1) for sz in (-1, 1)]
    cab = cil(H, 2.27, 12.021, 12.021)                                              # rebaje de cabeza (cara int.)
    tE = [cil(H, 2.0, -15.5, 0.0), cil(H, 2.0, 2.0, -15.5), cil(H, 2.0, 2.0, 15.5)]  # insertos de tapaEncoder
    ex = H['ext_opt']
    x0, y0, x1, y1 = L.caja('Front')
    F = lambda x, z: L.P('Front', x, 0, z)
    # ejes
    L.line(F(0, ex['zmin'] - 3), F(0, ex['zmax'] + 3), dash=EJE)
    for h in (E, B, C):
        L.eje_cruz(F(h['c'][0], h['c'][2]), h['r'] * L.s)
    for h in ins:
        L.line(F(-h['r'] - 2, h['c'][2]), F(h['r'] + 2, h['c'][2]), dash=EJE)
    rpcd = math.hypot(mot[0]['c'][0] - xE, mot[0]['c'][2] - zE)
    L.circle(F(xE, zE), rpcd * L.s, dash=EJE)
    for h in mot:
        a = math.atan2(h['c'][2] - zE, h['c'][0] - xE)
        L.line(F(xE + (rpcd - 3.5) * math.cos(a), zE + (rpcd - 3.5) * math.sin(a)),
               F(xE + (rpcd + 3.5) * math.cos(a), zE + (rpcd + 3.5) * math.sin(a)), dash=EJE)
    for h in tE:                                    # ocultos: ciegos desde la cara interior
        L.circle(F(h['c'][0], h['c'][2]), h['r'] * L.s, w=W_FINA, dash=OCULTA)
        L.eje_cruz(F(h['c'][0], h['c'][2]), h['r'] * L.s, extra=1.5)
    # cotas verticales a la izquierda del alzado
    xa = x0 - NIVEL
    L.cota_v(F(0, ins[0]['c'][2]), F(0, ins[1]['c'][2]), xa, ins[1]['c'][2] - ins[0]['c'][2],
             'Entre centros de los insertos M3 de la brida de B (simétricos respecto a B)')
    L.cota_v(F(0, ins[2]['c'][2]), F(0, ins[3]['c'][2]), xa, ins[3]['c'][2] - ins[2]['c'][2],
             'Entre centros de los insertos M3 de la brida de C (simétricos respecto a C)')
    xb = x0 - 2 * NIVEL
    L.cota_v(F(0, zE), F(0, zB), xb, zB - zE, 'Entre centros E–B (eje de la rueda – rodilla)')
    L.cota_v(F(0, zB), F(0, zC), xb, zC - zB, 'Entre centros B–C (rodilla – unión con la biela)', ext_a=False)
    xc = x0 - 3 * NIVEL
    L.cota_v(F(0, ex['zmin']), F(0, ex['zmax']), xc, ex['zmax'] - ex['zmin'], 'Longitud total')
    # insertos de tapaEncoder: posición respecto a E
    yb = y1 + NIVEL
    L.cota_h(F(tE[1]['c'][0], tE[1]['c'][2]), F(tE[2]['c'][0], tE[2]['c'][2]), yb,
             tE[2]['c'][0] - tE[1]['c'][0], 'Entre centros de los dos insertos laterales de la tapa del codificador')
    L.cota_v(F(tE[0]['c'][0], tE[0]['c'][2]), F(xE, zE), xa, zE - tE[0]['c'][2],
             'De E al inserto inferior de la tapa del codificador', ext_b=False)
    L.cota_v(F(xE, zE), F(tE[1]['c'][0], tE[1]['c'][2]), xa, tE[1]['c'][2] - zE,
             'De E a los insertos laterales de la tapa del codificador', ext_a=False, lado=1)
    # anchura del vástago (arriba): caras planas laterales X = ±10 del vástago, medidas
    xl = plano_x(H, -1, 50); xr_ = plano_x(H, 1, 50)
    L.cota_h(F(xl, ex['zmax'] - 10), F(xr_, ex['zmax'] - 10), y0 - NIVEL, xr_ - xl, 'Anchura del vástago')
    # indicaciones de diámetros (a la derecha)
    xr = x1
    L.nota(F(C['c'][0], zC), C['r'] * L.s, 20, 14, '2× Ø' + num(2 * C['r']), 'Agujeros de B y C (pasan las dos placas)', 2 * C['r'])
    L.nota(F(0, ins[3]['c'][2]), ins[3]['r'] * L.s, 40, 9, '4× Ø' + num(2 * ins[3]['r']) + ' prof. ' + num(ins[3]['bb'][3] - ins[3]['bb'][2]),
           'Insertos M3 de las bridas (cara exterior)', 2 * ins[3]['r'])
    L.nota(F(xE, zE), E['r'] * L.s, 62, 34, 'Ø' + num(2 * E['r']), 'Ventana del eje del motor', 2 * E['r'])
    L.nota(F(mot[3]['c'][0], mot[3]['c'][2]), mot[3]['r'] * L.s, 50, 15, '4× Ø' + num(2 * mot[3]['r']) + ' sobre Ø' + num(2 * rpcd),
           'Tornillos M2,5 del motor (círculo de centros)', 2 * mot[3]['r'])
    L.cotas.append(('Diámetro del círculo de centros de los tornillos del motor', 2 * rpcd, num(2 * rpcd)))
    L.nota(F(tE[2]['c'][0], tE[2]['c'][2]), tE[2]['r'] * L.s, -25, 12,
           '3× Ø' + num(2 * tE[2]['r']) + ' prof. ' + num(tE[2]['bb'][3] - tE[2]['bb'][2]) + ' (int.)',
           'Insertos M3 de la tapa del codificador (ciegos desde la cara interior)', 2 * tE[2]['r'])
    # perfil (vista izquierda): espesores
    k = 'Left'; Lf = lambda y, z: L.P(k, 0, y, z)
    lx0, ly0, lx1, ly1 = L.caja(k)
    ys = yplanos(H)
    zt = ex['zmax'] - 1
    yi0 = min(y for y in ys if y > 15)                   # cara interior de la placa interior (20,2)
    L.cota_h(Lf(0, zt), Lf(7.0, zt), ly0 - NIVEL, 7.0 - 0.0, 'Espesor de la placa exterior', lado='c', term=('pt', 'out'))
    L.cota_h(Lf(7.0, zt), Lf(yi0, zt), ly0 - NIVEL, yi0 - 7.0, 'Hueco entre placas (alojamiento del fémur)', lado='c', term=('pt', 'pt'))
    L.cota_h(Lf(yi0, zt), Lf(ex['ymax'], zt), ly0 - NIVEL, ex['ymax'] - yi0, 'Espesor de la placa interior', lado=-1, term=('out', 'pt'))
    # (el espesor total auxiliar va en la planta, a su izquierda: así sobra un nivel de cotas encima
    #  del perfil y la lámina cabe en el alto de página)
    for h in (B, C, E):
        L.line(Lf(-2, h['c'][2]), Lf(ex['ymax'] + 2, h['c'][2]), dash=EJE)
    # planta: anchura total
    k = 'Top'; T = lambda x, y: L.P(k, x, y, ex['zmax'])
    tx0, ty0, tx1, ty1 = L.caja(k)
    L.cota_h(L.P(k, ex['xmin'], ex['ymin'], 0), L.P(k, ex['xmax'], ex['ymin'], 0), ty1 + NIVEL, ex['xmax'] - ex['xmin'],
             'Anchura total (cubo del motor)')
    # espesor total (auxiliar): de la cara exterior (abajo, cubo) a la interior (arriba, vástago de ±10)
    L.cota_v(T(xl, ex['ymax']), T(ex['xmin'], ex['ymin']), tx0 - NIVEL, ex['ymax'] - ex['ymin'],
             'Espesor total (cota auxiliar)', txt='(%s)' % num(ex['ymax'] - ex['ymin']))
    L.notas_xy = (LW - 3.0 - CW + 1.5, F(0, ex['zmin'])[1] - 6)
    L.notas = ['Ø2,5: rebaje Ø%s prof. %s' % (num(2 * cab['r']), num(cab['bb'][3] - cab['bb'][2])), 'desde la cara interior.']
    L.cotas.append(('Rebaje de cabeza de los Ø2,5 (diámetro)', 2 * cab['r'], num(2 * cab['r'])))
    L.cotas.append(('Rebaje de cabeza de los Ø2,5 (profundidad)', cab['bb'][3] - cab['bb'][2], num(cab['bb'][3] - cab['bb'][2])))



def polilinea(L, pts, dash=None):
    L.out.append('<polyline points="%s" fill="none" stroke="#000" stroke-width="%.2f"%s/>'
                 % (' '.join('%.3f,%.3f' % p for p in pts), W_FINA, ' stroke-dasharray="%s"' % dash if dash else ''))


def arco(c, r, a0, a1, n=48):
    return [(c[0] + r * math.cos(a0 + (a1 - a0) * i / n), c[1] + r * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]


def esp_femur(L, H):
    B = cil(H, 4.0, 0.0)                                   # rodilla (dos placas)
    A = cil(H, 7.983, 49.36)                               # eje del servo: alojamiento del cubo del brazo
    A3 = cil(H, 1.5, 49.36); A55 = cil(H, 2.75, 49.36)     # tornillo central del brazo: Ø3 y rebaje Ø5,5
    T3 = cil(H, 1.5, 24.86); T55 = cil(H, 2.75, 24.86)     # tornillo del brazo
    T43 = cil(H, 4.3, 24.86)                               # extremo del alojamiento del brazo
    Rg = [c for c in H['cil'] if abs(c['r'] - 75.354) < 0.01]
    ex = H['ext_opt']
    zB, zA, zT = B['c'][2], A['c'][2], T3['c'][2]
    assert abs(A3['c'][2] - zA) < 1e-6 and abs(A3['c'][0] - A['c'][0]) < 1e-6, 'el tornillo central no es coaxial con el alojamiento'
    x0, y0, x1, y1 = L.caja('Front')
    F = lambda x, z: L.P('Front', x, 0, z)
    L.line(F(0, ex['zmin'] - 3), F(0, ex['zmax'] + 3), dash=EJE)
    for h in (B, A55, T55):
        L.eje_cruz(F(h['c'][0], h['c'][2]), h['r'] * L.s)
    # alojamiento del brazo del servo (cara interior, oculto): contorno exacto con los arcos medidos
    rA, rT = A['r'], T43['r']; Rr = Rg[0]['r']; cR = abs(Rg[0]['c'][0])
    d = math.hypot(cR, zT - zA)
    tg = (rA * cR / d, zA + rA * (zT - zA) / d)              # tangencia R75,35 – Ø15,97
    pts = []
    pts += arco((0, zT), rT, math.pi, 2 * math.pi)                         # semicírculo inferior R4,3
    a0 = math.atan2(zT - zT, 0 + rT - cR); a1 = math.atan2(tg[1] - zT, tg[0] - cR)
    pts += arco((cR, zT), Rr, a0, a1)                                      # arco R75,35 derecho
    b0 = math.atan2(tg[1] - zA, tg[0]); b1 = math.pi - b0 + 2 * math.pi if b0 < 0 else math.pi - b0
    pts += arco((0, zA), rA, b0, math.pi - b0 if b0 > 0 else math.pi - b0)
    pts += arco((-cR, zT), Rr, math.pi - a1, math.pi - a0)                 # arco R75,35 izquierdo
    polilinea(L, [F(x, z) for x, z in pts], dash=OCULTA)
    # cotas verticales (izquierda)
    xa = x0 - NIVEL
    L.cota_v(F(0, zT), F(0, zA), xa, zA - zT, 'Entre centros de los dos tornillos del brazo del servo')
    L.cota_v(F(0, zB), F(0, zA), x0 - 2 * NIVEL, zA - zB, 'Entre centros A–B (eje del servo – rodilla)')
    L.cota_v(F(0, ex['zmin']), F(0, ex['zmax']), x0 - 3 * NIVEL, ex['zmax'] - ex['zmin'], 'Longitud total')
    # anchuras
    xl = plano_x(H, -1, 40); xr = plano_x(H, 1, 40)
    L.cota_h(F(xl, ex['zmax'] - 10), F(xr, ex['zmax'] - 10), y0 - NIVEL, xr - xl, 'Anchura del eslabón')
    L.cota_h(F(ex['xmin'], ex['zmin'] + 10), F(ex['xmax'], 29.86), y1 + NIVEL, ex['xmax'] - ex['xmin'],
             'Anchura total (con la oreja lateral)')
    # indicaciones (derecha)
    L.nota(F(0, zB), B['r'] * L.s, -20, 12, 'Ø' + num(2 * B['r']), 'Agujero de B (pasa las dos placas)', 2 * B['r'])
    L.nota(F(0, zT), T55['r'] * L.s, 15, 18, '2× Ø%s, rebaje Ø%s' % (num(2 * T3['r']), num(2 * T55['r'])),
           'Tornillos del brazo del servo: paso y rebaje de cabeza (cara exterior del brazo)', 2 * T3['r'])
    L.cotas.append(('Rebaje de cabeza de los tornillos del brazo (diámetro)', 2 * T55['r'], num(2 * T55['r'])))
    L.cotas.append(('Rebaje de cabeza de los tornillos del brazo (profundidad)', T55['bb'][3] - T55['bb'][2], num(T55['bb'][3] - T55['bb'][2])))
    L.nota(F(0, zA), rA * L.s, 40, 9, 'Ø' + num(2 * rA) + ' prof. ' + num(A['bb'][3] - A['bb'][2]) + ' (int.)',
           'Alojamiento del cubo del brazo del servo, centrado en A (cara interior)', 2 * rA)
    L.cotas.append(('Profundidad del alojamiento del brazo del servo', A['bb'][3] - A['bb'][2], num(A['bb'][3] - A['bb'][2])))
    L.nota(F(0, ex['zmax'] - 10), 10 * L.s, 120, 6, '2× R10', 'Radio de los dos extremos', 10.0)
    # perfil: espesores
    k = 'Left'; Lf = lambda y, z: L.P(k, 0, y, z)
    lx0, ly0, lx1, ly1 = L.caja(k)
    zt = ex['zmax'] - 1; zb = ex['zmin'] + 1
    ys = yplanos(H)
    ybr = min(y for y in ys if y > 7.5)                   # cara exterior del brazo (8)
    L.cota_h(Lf(0, zb), Lf(4.0, zb), ly1 + NIVEL, 4.0, 'Espesor de la placa exterior de la horquilla de B', lado=1, term=('pt', 'out'))
    L.cota_h(Lf(4.0, zb), Lf(9.0, zb), ly1 + NIVEL, 5.0, 'Hueco de la horquilla de B', ext_a=False, lado='c', term=('pt', 'pt'))
    L.cota_h(Lf(9.0, zb), Lf(13.0, zb), ly1 + NIVEL, 4.0, 'Espesor de la placa interior de la horquilla de B', ext_a=False, lado=-1, term=('out', 'pt'))
    L.cota_h(Lf(ybr, zt), Lf(ex['ymax'], zt), ly0 - NIVEL, ex['ymax'] - ybr, 'Espesor del brazo (zona del servo)', lado='c')
    L.cota_h(Lf(0, zb), Lf(ex['ymax'], zb), ly1 + 2 * NIVEL, ex['ymax'] - ex['ymin'], 'Espesor total (cota auxiliar)',
             txt='(%s)' % num(ex['ymax'] - ex['ymin']))
    for h in (B, A):
        L.line(Lf(-2, h['c'][2]), Lf(ex['ymax'] + 2, h['c'][2]), dash=EJE)
    L.notas_xy = (None, None)
    L.notas = ['Rebajes Ø%s prof. %s en la cara exterior' % (num(2 * T55['r']), num(T55['bb'][3] - T55['bb'][2])),
               'del brazo. Alojamiento del brazo del servo',
               '(oculto) en la cara interior.']


def esp_biela(L, H):
    C = cil(H, 4.0, 0.0); D = cil(H, 4.0, 77.0)
    Re = cil(H, 7.5, 0.0)
    ex = H['ext_opt']
    zC, zD = C['c'][2], D['c'][2]
    x0, y0, x1, y1 = L.caja('Front')
    F = lambda x, z: L.P('Front', x, 0, z)
    L.line(F(0, ex['zmin'] - 3), F(0, ex['zmax'] + 3), dash=EJE)
    for h in (C, D):
        L.eje_cruz(F(h['c'][0], h['c'][2]), h['r'] * L.s)
    L.cota_v(F(0, zC), F(0, zD), x0 - NIVEL, zD - zC, 'Entre centros C–D (unión con la tibia – pivote en el anclaje)')
    L.cota_v(F(0, ex['zmin']), F(0, ex['zmax']), x0 - 2 * NIVEL, ex['zmax'] - ex['zmin'], 'Longitud total')
    xl = plano_x(H, -1, 40); xr = plano_x(H, 1, 40)         # caras laterales (inclinadas 0,02 mm en 83)
    L.cota_h(F(-Re['r'], ex['zmax'] - 3), F(Re['r'], ex['zmax'] - 3), y0 - NIVEL, 2 * Re['r'],
             'Anchura (= 2 × R del ojo de C; caras laterales X %.3f / %.3f)' % (xl, xr))
    L.nota(F(0, zD), D['r'] * L.s, 25, 12, '2× Ø' + num(2 * D['r']), 'Agujeros de C y D (pasan las dos placas de cada horquilla)', 2 * D['r'])
    L.nota(F(0, zC), Re['r'] * L.s, -35, 8, 'R' + num(Re['r']), 'Radio del ojo de C', Re['r'])
    k = 'Left'; Lf = lambda y, z: L.P(k, 0, y, z)
    lx0, ly0, lx1, ly1 = L.caja(k)
    ys = yplanos(H)
    zt = ex['zmax'] - 1; zb = ex['zmin'] + 1
    yD = [y for y in ys if y > 0.3 and abs(y - 7.812) > 0.01 and abs(y - 12.812) > 0.01 and y not in (4.0, 9.0, 13.0)]
    y1d, y2d, y3d, y4d = sorted(yD)                       # 0,627 · 5,627 · 13,427 · 18,427
    L.cota_h(Lf(y1d, zt), Lf(y2d, zt), ly0 - NIVEL, y2d - y1d, 'Espesor de la placa exterior de la horquilla de D', lado='c', term=('pt', 'out'))
    L.cota_h(Lf(y2d, zt), Lf(y3d, zt), ly0 - NIVEL, y3d - y2d, 'Hueco de la horquilla de D (pasador del anclaje)', ext_a=False, lado='c', term=('pt', 'pt'))
    L.cota_h(Lf(y3d, zt), Lf(y4d, zt), ly0 - NIVEL, y4d - y3d, 'Espesor de la placa interior de la horquilla de D', ext_a=False, lado='c', term=('out', 'pt'))
    L.cotas.append(('Retranqueo de la horquilla de D respecto a la cara exterior de la de C (no acotado; = 18,43 − 17,8)', y1d, num(y1d)))
    L.cota_h(Lf(0, zb), Lf(y4d, 66.0), ly1 + 2 * NIVEL, ex['ymax'] - ex['ymin'], 'Espesor total (cara exterior de C a cara interior de D)')
    L.cota_h(Lf(0, zb), Lf(4.0, zb), ly1 + NIVEL, 4.0, 'Espesor de la placa exterior de la horquilla de C', lado=1, term=('pt', 'out'))
    L.cota_h(Lf(4.0, zb), Lf(9.0, zb), ly1 + NIVEL, 5.0, 'Hueco de la horquilla de C (tibia)', ext_a=False, lado='c', term=('pt', 'pt'))
    L.cota_h(Lf(9.0, zb), Lf(13.0, zb), ly1 + NIVEL, 4.0, 'Espesor de la placa interior de la horquilla de C', ext_a=False, lado=-1, term=('out', 'pt'))
    zm = 40.0
    L.cota_h(Lf(0, 12.0), Lf(7.812, zm), Lf(0, zm)[1], 7.812, 'De la cara exterior de C a la cara exterior de la barra', ext_b=False, lado='r')
    L.cota_h(Lf(7.812, zm), Lf(12.812, zm), Lf(0, zm + 12)[1], 5.0, 'Espesor de la barra', lado=-1)
    for h in (C, D):
        L.line(Lf(-2, h['c'][2]), Lf(ex['ymax'] + 2, h['c'][2]), dash=EJE)


ESPEC = {'tibia': esp_tibia, 'femur': esp_femur, 'biela': esp_biela}
# Colocación (mm de papel): espacio de cotas a la izquierda del alzado, hueco entre alzado y perfil,
# espacio de cotas encima, hueco entre alzado y planta, y espacio de cotas bajo planta y perfil.
DISPOSICION = {
    'tibia': dict(izq=3 * NIVEL + 5, hueco=48, arriba=NIVEL + 4, entre=NIVEL + 3, abajoT=NIVEL + 2, abajoL=4),
    'femur': dict(izq=3 * NIVEL + 5, hueco=58, arriba=NIVEL + 6, entre=NIVEL + 10, abajoT=4, abajoL=2 * NIVEL + 4),
    'biela': dict(izq=2 * NIVEL + 5, hueco=50, arriba=2 * NIVEL + 4, entre=NIVEL + 10, abajoT=4, abajoL=2 * NIVEL + 4),
}


def componer(clave):
    H = json.load(open(os.path.join(SCR, 'hlr_%s.json' % clave)))
    cfg = H['cfg']; D = DISPOSICION[clave]
    L = Lamina(H); L.notas = []
    wF, hF = L.size('Front'); wL, hL = L.size('Left'); wT, hT = L.size('Top')
    M = 3.0                                                    # margen del recuadro
    total = D['izq'] + wF + D['hueco'] + wL + 6
    libre = LW - 2 * M - total
    assert libre >= 0, ('no cabe a lo ancho', clave, total)
    xF0 = M + libre / 2 + D['izq']
    yF0 = M + 1 + D['arriba']
    L.pos['Front'] = (xF0 + wF / 2, yF0 + hF / 2)
    L.pos['Left'] = (xF0 + wF + D['hueco'] + wL / 2, yF0 + hF / 2)
    L.pos['Top'] = (xF0 + wF / 2, yF0 + hF + D['entre'] + hT / 2)
    ESPEC[clave](L, H)
    # ---------- notas y cajetín (abajo a la derecha)
    FH = 7.5
    filas = 4
    CH = filas * FH + 1.5
    yLbot = L.caja('Left')[3] + D['abajoL']
    yTbot = L.caja('Top')[3] + D['abajoT']
    xn, yn = getattr(L, 'notas_xy', (None, None))
    xn = LW - M - CW + 1.5 if xn is None else xn
    yn = yLbot + 4 if yn is None else yn
    notas_svg = []
    for t in L.notas:
        yn += TXT + 2.0
        notas_svg.append((xn, yn, t))
        L.cajas_txt.append((t, xn, yn - TXT * 0.75, xn + L.tw(t), yn + 0.2))
    ycaj = max(yn + 4, yLbot + 4)                              # arriba del cajetín
    LH = math.ceil((max(ycaj + CH, yTbot) + M) / PX) * PX       # alto en px enteros: escala igual en x e y
    ycaj = LH - M - CH
    xcaj = LW - M - CW
    # comprobación: el cajetín no pisa la planta ni sus cotas
    tx0, ty0, tx1, ty1 = L.caja('Top')
    caja_ocupada = [('vista ' + k, *L.caja(k)) for k in ('Front', 'Left', 'Top')] + L.cajas_txt
    pisa = [n for n, a0, b0, a1, b1 in caja_ocupada if a1 > xcaj - 1.5 and a0 < LW - M and b1 > ycaj - 1.5 and b0 < LH - M]
    if pisa:                                                   # no cabe al lado de la planta: va debajo de todo
        print('  cajetín bajo el dibujo (al lado pisaba: %s)' % ', '.join(pisa[:3]))
        fondo = max(b1 for n, a0, b0, a1, b1 in caja_ocupada)
        ycaj = fondo + 4; LH = math.ceil((ycaj + CH + M) / PX) * PX; ycaj = LH - M - CH
    # ---------- SVG
    def T(x, y, t, size=TXT, anchor='start', peso=''):
        return ('<text x="%.3f" y="%.3f" font-family="%s" font-size="%.2f" text-anchor="%s" fill="#000"%s>%s</text>'
                % (x, y, FONT, size, anchor, peso, t))
    caj = ['<rect x="%.3f" y="%.3f" width="%.3f" height="%.3f" fill="#fff" stroke="#000" stroke-width="%.2f"/>'
           % (xcaj, ycaj, CW, CH, W_VIS)]
    def hl(y): caj.append('<line x1="%.3f" y1="%.3f" x2="%.3f" y2="%.3f" stroke="#000" stroke-width="%.2f"/>' % (xcaj, y, xcaj + CW, y, W_FINA))
    def vl(x, y0_, y1_): caj.append('<line x1="%.3f" y1="%.3f" x2="%.3f" y2="%.3f" stroke="#000" stroke-width="%.2f"/>' % (x, y0_, x, y1_, W_FINA))
    r = [ycaj + i * FH for i in range(filas + 1)]
    for y in r[1:filas]:
        hl(y)
    c1, c2 = xcaj + 36, xcaj + 56
    vl(c1, r[1], r[3]); vl(c2, r[1], r[3])
    def celda(x, y, etiqueta, valor, size=TXT):
        caj.append(T(x + 1.2, y + 2.4, etiqueta, size=1.8))
        caj.append(T(x + 1.2, y + FH - 1.3, valor, size=size))
    celda(xcaj, r[0], 'Pieza', cfg['nombre'])
    celda(xcaj, r[1], 'Material', cfg['material']); celda(c1, r[1], 'Escala', '1:%g' % (1 / cfg['escala']))
    celda(c2, r[1], 'Unidades', 'mm')
    celda(xcaj, r[2], 'Fecha', '26/11/2026'); celda(c1, r[2], 'Rev.', '1.0'); celda(c2, r[2], 'Proyección', '1.er diedro')
    caj.append(T(xcaj + CW / 2, r[3] + FH - 2.2, 'TFG — Guillermo Rojo Martín — ETSISI UPM', anchor='middle'))
    for x, y, t in notas_svg:
        caj.append(T(x, y, t))
    vist = []
    for k in ('Front', 'Left', 'Top'):
        sv = H['vistas'][k]['svg']
        sv = re.sub(r'stroke-width="[^"]*"', 'stroke-width="%.2f"' % W_VIS, sv, count=1)
        sv = sv.replace('stroke-linecap="butt"', 'stroke-linecap="round"').replace('stroke-linejoin="miter"', 'stroke-linejoin="round"')
        vist.append('<g id="vista_%s" transform="translate(%.3f %.3f)">%s</g>' % (k, L.pos[k][0], L.pos[k][1], sv))
    svg = ('<?xml version="1.0" encoding="UTF-8"?>\n<svg xmlns="http://www.w3.org/2000/svg" width="%gmm" height="%gmm" viewBox="0 0 %g %g">\n'
           % (round(LW, 4), round(LH, 4), round(LW, 4), round(LH, 4))
           + '<rect x="0" y="0" width="%g" height="%g" fill="#fff"/>\n' % (round(LW, 4), round(LH, 4))
           + '<rect x="%g" y="%g" width="%g" height="%g" fill="none" stroke="#000" stroke-width="%.2f"/>\n' % (M, M, LW - 2 * M, LH - 2 * M, W_VIS)
           + '\n'.join(vist) + '\n<g id="cotas">\n' + '\n'.join(L.out) + '\n</g>\n<g id="cajetin">\n' + '\n'.join(caj) + '\n</g>\n</svg>\n')
    os.makedirs(OUTDIR, exist_ok=True)
    base = os.path.join(OUTDIR, cfg['fichero'])
    open(os.path.join(SCR, cfg['fichero'] + '.svg'), 'w').write(svg)
    env = dict(os.environ)
    pw, ph = round(LW / 25.4 * PPP), round(LH / 25.4 * PPP)
    subprocess.run(['rsvg-convert', '-w', str(pw), '-h', str(ph), '-b', 'white', os.path.join(SCR, cfg['fichero'] + '.svg'),
                    '-o', base + '.png'], check=True, env=env)
    subprocess.run(['magick', base + '.png', '-units', 'PixelsPerInch', '-density', str(PPP), base + '.png'], check=True)
    subprocess.run(['rsvg-convert', '-f', 'pdf', os.path.join(SCR, cfg['fichero'] + '.svg'), '-o', base + '.pdf'], check=True, env=env)
    # solapes de texto entre sí (estimación por cajas)
    cj = L.cajas_txt
    for i in range(len(cj)):
        for j in range(i + 1, len(cj)):
            a, b = cj[i], cj[j]
            if a[3] > b[1] and b[3] > a[1] and a[4] > b[2] and b[4] > a[2]:
                print('  AVISO solape de textos: %r / %r' % (a[0], b[0]))
    print('== %s: lámina %g × %g mm, PNG %d × %d px a %d ppp, escala 1:%g, V = %.3f mm³'
          % (clave, LW, LH, pw, ph, PPP, 1 / cfg['escala'], H['volumen']))
    for dsc, v, t in L.cotas:
        print('   %-80s %10.4f  -> %s' % (dsc, v, t))
    json.dump(dict(cotas=L.cotas, volumen=H['volumen'], lamina_mm=[LW, LH], png_px=[pw, ph], escala=cfg['escala']),
              open(os.path.join(SCR, 'cotas_%s.json' % clave), 'w'), indent=1, ensure_ascii=False)


for clave in lista:
    if clave in ESPEC:
        componer(clave)
