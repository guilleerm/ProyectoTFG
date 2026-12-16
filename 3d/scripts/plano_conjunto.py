# plano_conjunto.py — Figura 4 de la memoria: plano de conjunto acotado (A4 apaisado, primer diedro).
#
# Uso (no abre ventana, no toca 3D/):
#   freecadcmd -c "exec(open('/home/guille/Compartidos/TFG/DocumentosVarios/plano_conjunto.py').read())"
# Variables opcionales: ORIGEN (FCStd), ESCALA (0.4 = 1:2,5), OUTDIR (carpeta de salida),
#   SOLO_COMPONER=1 (reutiliza el hlr.json de la última pasada y solo rehace la lámina).
# La lámina final se recorta al contenido (vistas + cotas, margen 5 mm) y lleva una banda de pie
#   con título, escala y escala gráfica 0–50–100 mm reales (100·ESCALA mm de papel); el PNG sale a
#   300 ppp del tamaño real de esa lámina, así que la barra mide lo que dice a cualquier reproducción.
#
# Etapa 1 (FreeCAD/TechDraw): copia el modelo a scratch, crea DrawPage + plantilla A4_Landscape_blank
#   + DrawProjGroup (First angle; Front, Left, Top) con las 27 piezas exteriores, hace el HLR y
#   saca cada vista con TechDraw.viewPartAsSvg; mide en el modelo (teselado fino) las cotas.
# Etapa 2 (Python): monta la lámina SVG (vistas + cotas ISO dibujadas con los valores medidos;
#   la representación de DrawViewDimension solo existe con GUI) y la pasa a PNG 300 ppp y PDF.
import os, shutil, subprocess
SCR = os.environ.get('SCR', os.path.expanduser('~/.hermes/cache/scratch/fig4'))
os.makedirs(SCR, exist_ok=True)
ORIGEN = os.environ.get('ORIGEN', '/home/guille/Compartidos/TFG/3D/CuerpoRobot_ensamblado.FCStd')   # pata L en postura nominal
os.environ.setdefault('OUTDIR', '/home/guille/Compartidos/TFG/memoria/figuras')
os.environ['HLRJSON'] = os.path.join(SCR, 'hlr.json')
os.environ['SALIDA'] = os.environ['HLRJSON']
# fuente osifont (la de TechDraw) para rsvg-convert, sin instalar nada en el sistema
fdir = os.path.join(SCR, 'fonts'); os.makedirs(fdir, exist_ok=True)
shutil.copy('/usr/share/freecad/Mod/TechDraw/Resources/fonts/osifont-lgpl3fe.ttf', fdir)
open(os.path.join(SCR, 'fonts.conf'), 'w').write(
    '<?xml version="1.0"?><!DOCTYPE fontconfig SYSTEM "fonts.dtd"><fontconfig>'
    '<include ignore_missing="yes">/etc/fonts/fonts.conf</include><dir>%s</dir>'
    '<cachedir>%s/fontcache</cachedir></fontconfig>' % (fdir, SCR))
os.environ['FONTCONFIG_FILE'] = os.path.join(SCR, 'fonts.conf')
if not os.environ.get('SOLO_COMPONER'):
    os.environ['MODELO'] = os.path.join(SCR, 'modelo.FCStd')
    shutil.copy(ORIGEN, os.environ['MODELO'])        # se trabaja sobre una copia; nunca se guarda
    exec(compile(r"""
import FreeCAD as App, TechDraw, json, os, re, time, math

MODELO = os.environ['MODELO']
SALIDA = os.environ['SALIDA']
ESCALA = float(os.environ.get('ESCALA', '0.4'))

EXTERIORES = ['Body', 'Body005', 'pDER', 'Body006', 'Body009', 'Body019',
    'Body011', 'Body012', 'Body013', 'Body014', 'Body015', 'Body017', 'Body018',
    'FemurR', 'AnclajeBielaR', 'BielaTransversalR', 'BielaR', 'TibiaR',
    'TibiaTransversal1R', 'TibiaTransversal2R',
    'Body016', 'GM3506SimplifiedR',
    'Part__Feature033', 'Part__Feature034', 'Part__Feature035', 'Part__Feature036',
    'RuedaEncoderR']

d = App.openDocument(MODELO)
objs = [d.getObject(n) for n in EXTERIORES]
faltan = [n for n, o in zip(EXTERIORES, objs) if o is None]
assert not faltan, faltan

# ---------- medidas exactas (puntos de teselado fino, no BoundBox, que es holgado en curvas)
def puntos(shape, tol=0.05):
    return shape.tessellate(tol)[0] + [v.Point for v in shape.Vertexes]

P = {}
allpts = []
for o in objs:
    pts = puntos(o.Shape)
    P[o.Name] = pts
    allpts += pts
def ext(pts):
    return dict(xmin=min(p.x for p in pts), xmax=max(p.x for p in pts),
                ymin=min(p.y for p in pts), ymax=max(p.y for p in pts),
                zmin=min(p.z for p in pts), zmax=max(p.z for p in pts))
med = {'total': ext(allpts)}
for n in ['Body', 'Body005', 'pDER', 'Body019', 'Part__Feature035', 'Part__Feature033', 'Body016']:
    med[n] = ext(P[n])
# neumático derecho = sólido de RuedaEncoderR con el volumen del izquierdo
ymx = max(p.y for p in P['Body005']); zr = [p.z for p in P['Body005'] if p.y > ymx - 1e-3]
med['trasera_lateral'] = dict(y=ymx, zmin=min(zr), zmax=max(zr))   # arista trasera del lateral
tf = [p for p in P['Body019'] if abs(p.y - min(q.y for q in P['Body019'])) < 1e-6]
med['tapa_frente'] = dict(y=tf[0].y, z=max(p.z for p in tf))
# punto más trasero de todo el conjunto (con la pata en postura nominal es la rodilla, no el lateral)
nt, pt = max(((n, p) for n in P for p in P[n]), key=lambda t: t[1].y)
med['punto_trasero'] = dict(y=pt.y, z=pt.z, objeto=nt)
vL = d.getObject('Part__Feature035').Shape.Volume
solR = min(d.getObject('RuedaEncoderR').Shape.Solids, key=lambda s: abs(s.Volume - vL))
med['neumaticoR'] = ext(puntos(solR))
# eje y radio de la rueda: eje del motor (cilindro de revolución, eje x)
t = med['Part__Feature035']
cy = (t['ymin'] + t['ymax']) / 2; cz = (t['zmin'] + t['zmax']) / 2
r = max(math.hypot(p.y - cy, p.z - cz) for p in P['Part__Feature035'])
cyl = [f.Surface for f in d.getObject('Body016').Shape.Faces if 'Cylinder' in type(f.Surface).__name__]
ejes = sorted({(round(c.Center.y, 3), round(c.Center.z, 3), round(abs(c.Axis.x), 3)) for c in cyl})
med['rueda'] = dict(cy=cy, cz=cz, radio=r, ejes_motor=ejes[:6])
med['nL_mid'] = (med['Part__Feature035']['xmin'] + med['Part__Feature035']['xmax']) / 2
med['nR_mid'] = (med['neumaticoR']['xmin'] + med['neumaticoR']['xmax']) / 2
print(json.dumps(med, indent=1))

# ---------- página, plantilla y grupo de proyecciones (primer diedro)
pg = d.addObject('TechDraw::DrawPage', 'PlanoConjunto')
tp = d.addObject('TechDraw::DrawSVGTemplate', 'Plantilla')
tp.Template = App.getResourceDir() + 'Mod/TechDraw/Templates/ISO/A4_Landscape_blank.svg'
pg.Template = tp
pg.Scale = ESCALA
g = d.addObject('TechDraw::DrawProjGroup', 'Grupo')
pg.addView(g)
g.Source = objs
g.ProjectionType = 'First angle'
g.ScaleType = 'Page'
g.Scale = ESCALA
g.addProjection('Front')
g.addProjection('Left')
g.addProjection('Top')
g.Anchor.Direction = App.Vector(0, -1, 0)
g.Anchor.XDirection = App.Vector(1, 0, 0)
t0 = time.time()
d.recompute()
# en consola el HLR es síncrono; por si acaso, esperar a que todas tengan aristas
for it in g.Views:
    while not it.getVisibleEdges() and time.time() - t0 < 600:
        time.sleep(1)
t_hlr = time.time() - t0
print('HLR %.1f s' % t_hlr)

vistas = {}
for it in g.Views:
    svg = TechDraw.viewPartAsSvg(it)
    vistas[it.Type] = dict(svg=svg, scale=it.getScale(),
        dir=[it.Direction.x, it.Direction.y, it.Direction.z],
        xdir=[it.XDirection.x, it.XDirection.y, it.XDirection.z],
        nedges=len(it.getVisibleEdges()))
    # viewPartAsSvg: y hacia abajo, origen en el centro de la caja envolvente proyectada, ya escalado
    print(it.Type, vistas[it.Type]['dir'], vistas[it.Type]['xdir'], 'aristas', vistas[it.Type]['nedges'], 'escala', it.getScale())

json.dump(dict(medidas=med, vistas=vistas, t_hlr=t_hlr, escala=ESCALA, objetos=EXTERIORES),
          open(SALIDA, 'w'))
App.closeDocument(d.Name)   # sin guardar
print('OK', SALIDA)

""", 'etapa1', 'exec'))

# ======================= ETAPA 2 =======================
import json, math, os, re, subprocess

H = json.load(open(os.environ.get('HLRJSON', '/home/guille/.hermes/cache/scratch/fig4/hlr.json')))
OUT = os.environ.get('OUTDIR', '/home/guille/.hermes/cache/scratch/fig4/out')
BASE = os.path.join(OUT, 'fig5_4_plano')
os.makedirs(OUT, exist_ok=True)
M = H['medidas']; T = M['total']; s = H['escala']
W_VIS, W_FINA = 0.35, 0.25          # grupo de grosores FC 0.35mm
TXT = 3.5                           # altura de texto de cota
FLECHA_L, FLECHA_A = 3.0, 1.0       # longitud y anchura de flecha (mm de papel)
SOBRE, HUECO = 2.0, 1.0             # exceso de línea auxiliar y separación a la pieza

def num(v, dec=1):
    r = round(v, dec)
    t = ('%d' % round(v)) if abs(r - round(r)) < 1e-9 else ('%.*f' % (dec, r))
    return t.replace('.', ',')

# ---------- vistas: (u, v) proyectados -> papel.  Front u=x v=z ; Left u=-y v=z ; Top u=x v=y
proj = {'Front': lambda x, y, z: (x, z), 'Left': lambda x, y, z: (-y, z), 'Top': lambda x, y, z: (x, y)}
ub = {'Front': ((T['xmin'], T['xmax']), (T['zmin'], T['zmax'])),
      'Left': ((-T['ymax'], -T['ymin']), (T['zmin'], T['zmax'])),
      'Top': ((T['xmin'], T['xmax']), (T['ymin'], T['ymax']))}
size = {k: (s * (u[1] - u[0]), s * (v[1] - v[0])) for k, (u, v) in ub.items()}
cen = {k: ((u[0] + u[1]) / 2, (v[0] + v[1]) / 2) for k, (u, v) in ub.items()}

# ---------- colocación en primer diedro: perfil izquierdo a la derecha del alzado, planta debajo
MARG_IZQ, HUECO_H, HUECO_V, ARRIBA = 14.0, 30.0, 24.0, 24.0
anchura = MARG_IZQ + size['Front'][0] + HUECO_H + size['Left'][0] + 14.0
x0 = (297 - anchura) / 2 + MARG_IZQ
alto = ARRIBA + size['Front'][1] + HUECO_V + size['Top'][1] + 16.0
y0 = (210 - alto) / 2 + ARRIBA
pos = {'Front': (x0 + size['Front'][0] / 2, y0 + size['Front'][1] / 2)}
pos['Left'] = (x0 + size['Front'][0] + HUECO_H + size['Left'][0] / 2, pos['Front'][1])
pos['Top'] = (pos['Front'][0], y0 + size['Front'][1] + HUECO_V + size['Top'][1] / 2)

def P(view, x, y, z):
    u, v = proj[view](x, y, z)
    X, Y = pos[view]
    return (X + s * (u - cen[view][0]), Y - s * (v - cen[view][1]))

out = []
def line(a, b, w=W_FINA, dash=None):
    da = ' stroke-dasharray="%s"' % dash if dash else ''
    out.append('<line x1="%.3f" y1="%.3f" x2="%.3f" y2="%.3f" stroke="#000" stroke-width="%.2f"%s/>'
               % (a[0], a[1], b[0], b[1], w, da))
def arrow(tip, d):          # d = vector unitario hacia la punta
    nx, ny = -d[1], d[0]
    bx, by = tip[0] - d[0] * FLECHA_L, tip[1] - d[1] * FLECHA_L
    out.append('<path d="M%.3f %.3f L%.3f %.3f L%.3f %.3f Z" fill="#000" stroke="none"/>'
               % (tip[0], tip[1], bx + nx * FLECHA_A / 2, by + ny * FLECHA_A / 2,
                  bx - nx * FLECHA_A / 2, by - ny * FLECHA_A / 2))
def text(p, t, rot=0, anchor='middle'):
    out.append('<text x="%.3f" y="%.3f" font-family="osifont, DejaVu Sans, sans-serif" font-size="%.2f" '
               'text-anchor="%s" fill="#000"%s>%s</text>'
               % (p[0], p[1], TXT, anchor, ' transform="rotate(%g %.3f %.3f)"' % (rot, p[0], p[1]) if rot else '', t))

def cota_h(a, b, y, valor, ext_a=True, ext_b=True):
    """Cota horizontal entre los puntos de papel a y b, con la línea de cota a la altura y."""
    for p, e in ((a, ext_a), (b, ext_b)):
        if e:
            sg = 1 if y > p[1] else -1
            line((p[0], p[1] + sg * HUECO), (p[0], y + sg * SOBRE))
    xa, xb = sorted((a[0], b[0]))
    line((xa, y), (xb, y))
    arrow((xa, y), (-1, 0)); arrow((xb, y), (1, 0))
    text(((xa + xb) / 2, y - 1.0), valor)

def cota_v(a, b, x, valor, ext_a=True, ext_b=True):
    for p, e in ((a, ext_a), (b, ext_b)):
        if e:
            sg = 1 if x > p[0] else -1
            line((p[0] + sg * HUECO, p[1]), (x + sg * SOBRE, p[1]))
    ya, yb = sorted((a[1], b[1]))
    line((x, ya), (x, yb))
    arrow((x, ya), (0, -1)); arrow((x, yb), (0, 1))
    text((x - 1.0, (ya + yb) / 2), valor, rot=-90)

cotas = []
# ===== ALZADO =====
zs, zt = T['zmin'], T['zmax']                      # suelo (neumático) y punto más alto
xl, xr = T['xmin'], T['xmax']                      # caras exteriores de las ruedas
xnL, xnR = M['nL_mid'], M['nR_mid']               # planos medios de los neumáticos
yF = T['ymin']
ytop = pos['Front'][1] - size['Front'][1] / 2
# línea de suelo (fina) tangente a los dos neumáticos, prolongada hasta la cota de altura
g0 = P('Front', xnL, yF, zs); g1 = P('Front', xnR, yF, zs)
xcota_alt = P('Front', xl, yF, zs)[0] - 9.0
line((xcota_alt - SOBRE, g0[1]), (g1[0] + 6, g1[1]))
# 1) anchura total y 2) vía
cota_h(P('Front', xl, yF, M['Part__Feature033']['zmax']), P('Front', xr, yF, M['Part__Feature033']['zmax']),
       ytop - 16.0, num(xr - xl)); cotas.append(('Anchura total (caras exteriores de las ruedas)', xr - xl))
for xm in (xnL, xnR):       # ejes (planos medios) de los neumáticos: trazo y punto dentro, continua fuera
    pb = P('Front', xm, yF, zs - 4 / s); pt = P('Front', xm, yF, M['Part__Feature035']['zmax'])
    line(pb, pt, dash='6,1,1,1')
    line((pt[0], pt[1] - HUECO), (pt[0], ytop - 8.0 - SOBRE))
cota_h(P('Front', xnL, yF, 0), P('Front', xnR, yF, 0), ytop - 8.0, num(xnR - xnL), False, False)
cotas.append(('Vía (entre planos medios de los neumáticos)', xnR - xnL))
# 3) altura total
cota_v(P('Front', xl, yF, zs), P('Front', -90, yF, zt), xcota_alt, num(zt - zs), ext_a=False)
cotas.append(('Altura total (suelo a parte superior de los laterales)', zt - zs))
# 4) altura libre bajo la base
zb = M['Body']['zmin']
cota_v(P('Front', 0, yF, zs), P('Front', 0, yF, zb), P('Front', 0, yF, 0)[0], num(zb - zs), False, False)
cotas.append(('Altura libre (suelo a cara inferior de la base)', zb - zs))

# ===== PERFIL IZQUIERDO =====
R = M['rueda']; cy, cz, r = R['cy'], R['cz'], R['radio']
xL = T['xmin']
c = P('Left', xL, cy, cz)
rp = r * s
for d in ((1, 0), (0, 1)):  # marca de centro
    line((c[0] - d[0] * (rp + 2), c[1] - d[1] * (rp + 2)), (c[0] + d[0] * (rp + 2), c[1] + d[1] * (rp + 2)),
         dash='6,1,1,1')
ang = math.radians(45)     # hacia abajo a la derecha (y de papel hacia abajo), lejos de las cotas de arriba
u = (math.cos(ang), math.sin(ang))
p1 = (c[0] - u[0] * rp, c[1] - u[1] * rp); p2 = (c[0] + u[0] * rp, c[1] + u[1] * rp)
p3 = (p2[0] + u[0] * 6, p2[1] + u[1] * 6); p4 = (p3[0] + 8, p3[1])
line(p1, p3); line(p3, p4)
arrow(p1, (-u[0], -u[1])); arrow(p2, u)
text((p3[0] + 0.5, p3[1] - 1.0), 'Ø' + num(2 * r), anchor='start')
cotas.append(('Diámetro de rueda', 2 * r))
# 5) fondo de la caja y 6) profundidad total, apiladas encima del perfil; las dos parten
#    del frente de la caja (tapa/frontal, y mínima). Con la pata en postura nominal la rueda
#    queda bajo la caja y lo más trasero es la rodilla (punto_trasero), no el lateral.
tl = M['trasera_lateral']; tf = M['tapa_frente']; pt = M['punto_trasero']
assert abs(tf['y'] - T['ymin']) < 0.05, 'lo más adelantado ya no es el frente de la caja'
pa = P('Left', xL, tl['y'], tl['zmax'])                     # punto más trasero del lateral
pt_ = P('Left', xL, pt['y'], pt['z'])                       # punto más trasero del conjunto
pf = P('Left', xL, tf['y'], tf['z'])                        # frente de la tapa
ytopL = pos['Left'][1] - size['Left'][1] / 2
cota_h(pf, pa, ytopL - 8.0, num(tl['y'] - tf['y']))
cotas.append(('Fondo de la caja (frente de la tapa a trasera del lateral)', tl['y'] - tf['y']))
cota_h(pf, pt_, ytopL - 16.0, num(T['ymax'] - T['ymin']))
cotas.append(('Profundidad total (frente de la caja a trasera de la pata, %s)' % pt['objeto'], T['ymax'] - T['ymin']))

# ===== PLANTA =====
b = M['Body']
tb = pos['Top'][1] + size['Top'][1] / 2
cota_h(P('Top', b['xmin'], b['ymin'], 0), P('Top', b['xmax'], b['ymin'], 0), tb + 8.0, num(b['xmax'] - b['xmin']))
cotas.append(('Anchura de la caja (base y laterales)', b['xmax'] - b['xmin']))

# ---------- vistas TechDraw
vist = []
for k in ('Front', 'Left', 'Top'):
    sv = H['vistas'][k]['svg']
    sv = re.sub(r'stroke-width="[^"]*"', 'stroke-width="%.2f"' % W_VIS, sv, count=1)
    sv = sv.replace('stroke-linecap="butt"', 'stroke-linecap="round"').replace('stroke-linejoin="miter"', 'stroke-linejoin="round"')
    vist.append('<g id="vista_%s" transform="translate(%.3f %.3f)">%s</g>' % (k, pos[k][0], pos[k][1], sv))

tpl = open('/usr/share/freecad/Mod/TechDraw/Templates/ISO/A4_Landscape_blank.svg').read()
cuerpo = '\n'.join(vist) + '\n<g id="cotas">\n' + '\n'.join(out) + '\n</g>\n'
env = dict(os.environ, FONTCONFIG_FILE=os.environ.get('FONTCONFIG_FILE', ''))

# ---------- recorte al contenido: se rasteriza la composición en el A4 a 20 px/mm y se mide
#            la caja del dibujo (vistas + cotas) con magick -trim; la lámina final es esa caja
#            más un margen y la banda de pie, en mm de papel (la escala del dibujo no cambia).
PXMM, MARGEN, BANDA_H, BANDA_SEP = 20, 5.0, 12.0, 4.0
tmp = os.path.join(os.path.dirname(os.environ['HLRJSON']), 'recorte')
open(tmp + '.svg', 'w').write(tpl.replace('</svg>', cuerpo + '</svg>'))
subprocess.run(['rsvg-convert', '-w', str(297 * PXMM), '-h', str(210 * PXMM), '-b', 'white',
                tmp + '.svg', '-o', tmp + '.png'], check=True, env=env)
g = subprocess.run(['magick', tmp + '.png', '-format', '%@', 'info:'], check=True,
                   capture_output=True, text=True, env=env).stdout          # WxH+X+Y en px
gw, gh, gx, gy = map(int, re.match(r'(\d+)x(\d+)\+(\d+)\+(\d+)', g).groups())
cx0, cy0, cx1, cy1 = gx / PXMM, gy / PXMM, (gx + gw) / PXMM, (gy + gh) / PXMM
vx, vy = math.floor(cx0 - MARGEN), math.floor(cy0 - MARGEN)            # mm enteros: px exactos a 300 ppp
LW = math.ceil(cx1 + MARGEN) - vx
LH = math.ceil(cy1 + BANDA_SEP + BANDA_H + MARGEN) - vy

# ---------- banda de pie (cajetín mínimo), mismo trazo fino que las cotas
pie = []
def pline(a, b, w=W_FINA):
    pie.append('<line x1="%.3f" y1="%.3f" x2="%.3f" y2="%.3f" stroke="#000" stroke-width="%.2f"/>'
               % (a[0], a[1], b[0], b[1], w))
def ptext(p, t, anchor='middle', size=TXT):
    pie.append('<text x="%.3f" y="%.3f" font-family="osifont, DejaVu Sans, sans-serif" font-size="%.2f" '
               'text-anchor="%s" fill="#000">%s</text>' % (p[0], p[1], size, anchor, t))
bx0, bx1 = vx + MARGEN, vx + LW - MARGEN
by0 = vy + LH - MARGEN - BANDA_H; by1 = by0 + BANDA_H
pie.append('<rect x="%.3f" y="%.3f" width="%.3f" height="%.3f" fill="none" stroke="#000" stroke-width="%.2f"/>'
           % (bx0, by0, bx1 - bx0, BANDA_H, W_FINA))
BW = bx1 - bx0
xs1, xs2 = bx0 + 0.38 * BW, bx0 + 0.70 * BW                              # separadores de casillas
pline((xs1, by0), (xs1, by1)); pline((xs2, by0), (xs2, by1))
ybase = by0 + BANDA_H / 2 + TXT * 0.35
ptext((bx0 + 3, ybase), 'Plano de conjunto — robot VEGA', anchor='start')
ptext(((xs1 + xs2) / 2, ybase), 'Escala 1:%s · cotas en mm' % ('%g' % round(1 / s, 3)).replace('.', ','))
# escala gráfica 0–50–100 mm reales: 10 tramos de 10 mm alternos negro/blanco
REAL, TRAMO, BARRA_H, TXT_E = 100.0, 10.0, 1.6, TXT   # rótulos al tamaño de cota
Lb = REAL * s                                                            # 40 mm de papel a 1:2,5
ex0 = (xs2 + bx1) / 2 - Lb / 2 - 3.5; ey = by1 - 2.5 - BARRA_H
for i in range(int(REAL / TRAMO)):
    pie.append('<rect x="%.4f" y="%.3f" width="%.4f" height="%.3f" fill="%s" stroke="none"/>'
               % (ex0 + i * TRAMO * s, ey, TRAMO * s, BARRA_H, '#000' if i % 2 == 0 else '#fff'))
pie.append('<rect id="escala_grafica" x="%.4f" y="%.3f" width="%.4f" height="%.3f" fill="none" stroke="#000" '
           'stroke-width="%.2f"/>' % (ex0, ey, Lb, BARRA_H, W_FINA))
for v in (0, 50, 100):
    xv = ex0 + v * s
    pline((xv, ey - 1.0), (xv, ey + BARRA_H))
    ptext((xv, ey - 1.6), '%d' % v, size=TXT_E)
ptext((ex0 + Lb + 2.0, ey + BARRA_H), 'mm', anchor='start', size=TXT_E)

svg = tpl.replace('width="297mm" height="210mm"', 'width="%gmm" height="%gmm"' % (LW, LH)) \
         .replace('viewBox="0 0 297 210"', 'viewBox="%g %g %g %g"' % (vx, vy, LW, LH))
assert 'viewBox="%g %g' % (vx, vy) in svg
svg = svg.replace('</svg>', '<rect x="%g" y="%g" width="%g" height="%g" fill="#fff"/>\n' % (vx, vy, LW, LH)
                  + cuerpo + '<g id="banda_pie">\n' + '\n'.join(pie) + '\n</g>\n</svg>')
open(BASE + '.svg', 'w').write(svg)
PPP = 300
pw, ph = round(LW / 25.4 * PPP), round(LH / 25.4 * PPP)
json.dump(dict(cotas=cotas, pos=pos, size=size, lamina_mm=[LW, LH], viewbox=[vx, vy, LW, LH],
               contenido_mm=[cx0, cy0, cx1, cy1], banda_mm=[bx0, by0, bx1, by1],
               escala_grafica_mm=[ex0, ey, Lb, BARRA_H], png_px=[pw, ph]),
          open(os.path.join(os.path.dirname(os.environ['HLRJSON']), 'cotas.json'), 'w'), indent=1)
subprocess.run(['rsvg-convert', '-w', str(pw), '-h', str(ph), '-b', 'white', BASE + '.svg', '-o', BASE + '.png'], check=True, env=env)
subprocess.run(['magick', BASE + '.png', '-units', 'PixelsPerInch', '-density', str(PPP), BASE + '.png'], check=True)
print('Lámina %g × %g mm (contenido %.1f–%.1f × %.1f–%.1f mm) · PNG %d × %d px a %d ppp'
      % (LW, LH, cx0, cx1, cy0, cy1, pw, ph, PPP))
print('Escala gráfica: %.2f mm de papel = %.1f px' % (Lb, Lb / 25.4 * PPP))
subprocess.run(['rsvg-convert', '-f', 'pdf', BASE + '.svg', '-o', BASE + '.pdf'], check=True, env=env)
for n, v in cotas:
    print('%-62s %8.2f' % (n, v))
