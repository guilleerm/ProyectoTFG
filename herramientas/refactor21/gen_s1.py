#!/usr/bin/env python3
"""Paso S1 (fase 21): reparte src/main.cpp en ficheros por modulo SIN TOCAR NI UNA LINEA.
Cada linea del original acaba exactamente una vez en uno de los ficheros de salida; lo unico
nuevo son las lineas de pegamento (include guards, #include de los trozos y prototipos).
Compilacion unitaria: main.cpp sigue siendo la unica unidad de traduccion e incluye los trozos.
Uso: gen_s1.py <main.cpp original> <dir de salida (raiz del proyecto)>"""
import json, os, re, sys
from collections import Counter

SRC, OUT = sys.argv[1], sys.argv[2]
HERE = os.path.dirname(os.path.abspath(__file__))
raw = open(SRC).read()
RL = raw.split('\n')
# ---------------------------------------------------------------- limpieza (comentarios/cadenas)
code = open(os.path.join(HERE, 'inv.py')).read().split('lines=s.split')[0]
code = code.replace("src=open(sys.argv[1],encoding='utf-8',errors='replace').read()", "src=raw")
ns = {'raw': raw}; exec('import re\n' + code, ns); S = ns['s']; SL = S.split('\n')
assert len(RL) == len(SL)
# ---------------------------------------------------------------- trozos de nivel superior
def comment_open(a, b):
    # True si en las lineas a..b del original queda un /* sin cerrar (sobre el texto sin cadenas)
    txt = '\n'.join(RL[a:b + 1]); st = 0; k = 0; inc = False
    while k < len(txt):
        if not inc and txt.startswith('//', k):
            e = txt.find('\n', k); k = len(txt) if e < 0 else e; continue
        if not inc and txt[k] in '"\'':
            q = txt[k]; k += 1
            while k < len(txt) and txt[k] != q: k += 2 if txt[k] == '\\' else 1
            k += 1; continue
        if not inc and txt.startswith('/*', k): inc = True; k += 2; continue
        if inc and txt.startswith('*/', k): inc = False; k += 2; continue
        k += 1
    return inc
def extend(a, b):
    while comment_open(a, b): b += 1
    return b
chunks = []; cur = 0; depth = 0; i = 0; N = len(SL); pend = None
while i < N:
    st = SL[i].strip()
    if depth == 0 and st.startswith('#'):
        j = i
        while RL[j].rstrip().endswith('\\'): j += 1
        j = extend(cur, j)
        chunks.append(dict(a=cur, item=i, b=j, kind='pp')); cur = j + 1; i = j + 1; continue
    if depth == 0 and st == '':
        i += 1; continue
    if depth == 0 and pend is None: pend = i
    for c in SL[i]:
        if c in '{(': depth += 1
        elif c in '})': depth -= 1
    if depth == 0 and pend is not None and (st.endswith(';') or st.endswith('}')):
        i = extend(cur, i)
        chunks.append(dict(a=cur, item=pend, b=i, kind='item')); cur = i + 1; pend = None
    i += 1
assert pend is None and depth == 0
TAIL = (cur, N - 1)            # lineas en blanco finales
def stext(c): return re.sub(r'\s+', ' ', ' '.join(SL[c['item']:c['b'] + 1])).strip()
def rtext(c): return '\n'.join(RL[c['item']:c['b'] + 1])
# ---------------------------------------------------------------- funciones y su modulo
FM = json.load(open(os.path.join(HERE, 'func_mod.json')))
FM['panico_de_prueba'] = 'ui'
def fname(c):
    t = stext(c)
    if not re.search(r'\)\s*(const)?\s*\{', t) or t.startswith(('typedef', 'class', 'struct', 'extern "C" {')):
        return None
    head = t.split('{')[0]
    if '=' in head.split('(')[0]: return None
    m = re.findall(r'([A-Za-z_]\w*)\s*\(', head)
    m = [x for x in m if x not in ('__attribute__', 'noinline')]
    return m[0] if m else None
for c in chunks:
    c['fn'] = fname(c) if c['kind'] == 'item' else None
funcs = [c for c in chunks if c['fn']]
assert all(c['fn'] in FM for c in funcs), [c['fn'] for c in funcs if c['fn'] not in FM]
# ---------------------------------------------------------------- nombres que declara cada trozo
def declared(c):
    t = stext(c)
    if c['kind'] == 'pp':
        m = re.match(r'#\s*define\s+(\w+)', t); return [m.group(1)] if m else []
    if c['fn']: return [c['fn']]
    if t.startswith('typedef'):
        return [re.findall(r'(\w+)\s*;\s*$', t)[0]] + re.findall(r'\b([A-Z][A-Z0-9_]+)\b\s*(?:=[^,}]*)?[,}]', t.split('{', 1)[1]) if '{' in t else re.findall(r'(\w+)\s*;\s*$', t)
    if t.startswith('class'):
        return [re.match(r'class\s+(\w+)', t).group(1)]
    if t.startswith('extern "C" {') or t.startswith('static_assert'): return []
    # variables: quitar inicializadores y dimensiones
    d = t.rstrip(';')
    d = re.sub(r'\{.*\}', '', d)
    d = re.sub(r'\([^()]*\)\s*$', '', d)                       # constructor: BLDCMotor motor1(11)
    d = re.sub(r'=[^,]*', '', d); d = re.sub(r'\[[^\]]*\]', '', d)
    parts = d.split(',')
    out = [re.findall(r'[A-Za-z_]\w*', parts[0])[-1]]
    for p in parts[1:]:
        w = re.findall(r'[A-Za-z_]\w*', p)
        if w: out.append(w[-1])
    return out
for c in chunks: c['decl'] = declared(c)
# ---------------------------------------------------------------- quien usa cada nombre
def ids(c): return set(re.findall(r'[A-Za-z_]\w*', '\n'.join(SL[c['item']:c['b'] + 1])))
users = {}
for c in chunks:
    if c['fn']:
        for x in ids(c): users.setdefault(x, set()).add(FM[c['fn']])
HW_CLASS = {'AS5600Seguro'}
for c in chunks:
    t = stext(c)
    if t.startswith('class AS5600Seguro'):
        for x in ids(c): users.setdefault(x, set()).add('hw')
# ---------------------------------------------------------------- destino de cada trozo
HEAD_END = next(k for k, c in enumerate(chunks) if c['kind'] == 'pp' and stext(c).startswith('#define'))
HWOBJ = {'driver1', 'driver2', 'motor1', 'motor2', 'enc1', 'enc2', 'DRV', 'MOT', 'ENC', 'lut_error', 'AS5600Seguro'}
CFG_TYPES = {'foc_def_t', 'servo_def_t'}
def is_const_table(t):
    if not t.startswith('static const'): return False
    if re.match(r'static const char \*(?!const)', t): return False   # puntero mutable (TAG, g_prod_motivo)
    return '=' in t
for k, c in enumerate(chunks):
    t = stext(c)
    if k < HEAD_END: c['dst'] = 'main_head'; continue
    if c['kind'] == 'pp':
        assert t.startswith('#define'), t
        c['dst'] = 'cfg'; continue
    if c['fn']:
        c['dst'] = 'main_tail' if FM[c['fn']] == 'main' else FM[c['fn']]; continue
    if t.startswith('typedef'):
        c['dst'] = 'cfg' if c['decl'][0] in CFG_TYPES else 'tipos'; continue
    if set(c['decl']) & HWOBJ: c['dst'] = 'hw'; continue
    if t.startswith('class'):
        u = users.get('consola', set()); assert len(u) == 1, u
        c['dst'] = next(iter(u)); continue
    if t.startswith('static ConsolaUSB'):
        c['dst'] = next(iter(users['consola'])); continue
    if is_const_table(t) and k < 600 and c['item'] < 2053:
        c['dst'] = 'cfg'; continue
    if c['decl'] == ['servo_us_limitado']:        # prototipo que ya estaba entre las funciones de la altura
        c['dst'] = 'ctl'; continue
    us = set()
    for n in c['decl']: us |= users.get(n, set())
    if 'RTC_NOINIT_ATTR' in t: us = us or {'main'}
    if len(us) == 1:
        m = next(iter(us)); c['dst'] = 'main_tail' if m == 'main' else m
    else:
        c['dst'] = 'shared'
    c['users'] = sorted(us)
# los RTC_NOINIT se quedan con app_main si solo los usa main
# ---------------------------------------------------------------- comprobaciones de orden
pos = {}
for k, c in enumerate(chunks):
    for n in c['decl']: pos.setdefault(n, k)
ORDER = ['main_head', 'cfg', 'tipos', 'shared', 'PROTO', 'hw', 'lazo', 'mando', 'ui', 'main_tail']
REN = {'ctl': 'lazo', 'md': 'mando'}
for c in chunks: c['dst'] = REN.get(c['dst'], c['dst'])
rank = {d: r for r, d in enumerate(ORDER)}
problems = []
defined_in = {}
for k, c in enumerate(chunks):
    if c['decl'] == ['servo_us_limitado']: continue      # prototipo: la funcion tiene el suyo en el bloque
    for n in c['decl']: defined_in.setdefault(n, (c['dst'], k))
for k, c in enumerate(chunks):
    if c['fn'] or c['kind'] == 'pp': continue   # funciones: prototipo; macros: se expanden donde se usan
    for x in ids(c):
        if x in defined_in and x not in c['decl']:
            d, kk = defined_in[x]
            if chunks[kk]['fn']: continue
            # x tiene que estar antes: o en un destino anterior, o en el mismo y antes en el original
            if rank[d] > rank[c['dst']] or (d == c['dst'] and kk > k):
                problems.append((stext(c)[:60], c['dst'], x, d))
for k, c in enumerate(chunks):
    if not c['fn']: continue
    for x in ids(c):
        if x in defined_in and not chunks[defined_in[x][1]]['fn']:
            d, kk = defined_in[x]
            if rank[d] > rank[c['dst']] or (d == c['dst'] and kk > k):
                problems.append((c['fn'], c['dst'], x, d))
if problems:
    for p in problems: print('ORDEN', p)
    sys.exit(1)
# ---------------------------------------------------------------- prototipos
protos = []
for c in funcs:
    if c['dst'] == 'main_tail' and c['fn'] == 'app_main': continue
    if c['fn'] == 'mando_matar': continue          # ya declarado en mando_bp32.h (extern "C")
    txt = '\n'.join(RL[c['item']:c['b'] + 1])
    # cabecera hasta la llave del cuerpo (sobre el texto limpio, misma longitud)
    stxt = '\n'.join(SL[c['item']:c['b'] + 1])
    m = re.search(r'\)\s*(const)?\s*\{', stxt)
    head = txt[:m.end() - 1].rstrip()
    head = re.sub(r'/\*.*?\*/', '', head, flags=re.S); head = re.sub(r'//[^\n]*', '', head)
    head = re.sub(r'\s+', ' ', head).strip()
    protos.append(head + ';')
# ---------------------------------------------------------------- escribir
files = {d: [] for d in ORDER}
for c in chunks:
    files[c['dst']].append('\n'.join(RL[c['a']:c['b'] + 1]))
tail_txt = '\n'.join(RL[TAIL[0]:TAIL[1] + 1]) if TAIL[0] <= TAIL[1] else ''
P = {
 'cfg':   'components/vega_config/include/vega_config.h',
 'tipos': 'components/vega_config/include/vega_tipos.h',
 'hw':    'components/vega_hw/vega_hw.cpp',
 'lazo':  'components/vega_lazo/vega_lazo.cpp',
 'mando': 'components/vega_mando/vega_mando.cpp',
 'ui':    'components/vega_ui/vega_ui.cpp',
}
GLUE = {}
def W(path, text):
    full = os.path.join(OUT, path); os.makedirs(os.path.dirname(full), exist_ok=True)
    open(full, 'w').write(text)
hdr = lambda g: ('#pragma once\n', '')
W(P['cfg'],   '#pragma once\n' + '\n'.join(files['cfg']) + '\n')
W(P['tipos'], '#pragma once\n' + '\n'.join(files['tipos']) + '\n')
for d in ('hw', 'lazo', 'mando', 'ui'):
    W(P[d], '\n'.join(files[d]) + '\n')
inc = lambda p: '#include "../' + p + '"'
main = []
main.append('\n'.join(files['main_head']))
main.append(inc(P['cfg'])); main.append(inc(P['tipos']))
main.append('\n'.join(files['shared']))
main.append('/* (fase 21) prototipos de las funciones que siguen en esta unidad (cada una se va con su modulo) */\n' + '\n'.join(protos))
for d in ('hw', 'lazo', 'mando', 'ui'): main.append(inc(P[d]))
main.append('\n'.join(files['main_tail']))
W('src/main.cpp', '\n'.join(main) + ('\n' + tail_txt if tail_txt else '') )
# ---------------------------------------------------------------- prueba: cada linea una vez
outlines = Counter()
for d in ['cfg', 'tipos', 'hw', 'lazo', 'mando', 'ui']:
    outlines.update(open(os.path.join(OUT, P[d])).read().split('\n'))
outlines.update(open(os.path.join(OUT, 'src/main.cpp')).read().split('\n'))
orig = Counter(RL)
missing = orig - outlines
added = outlines - orig
assert not missing, list(missing.items())[:5]
print('lineas originales', sum(orig.values()), '| anadidas', sum(added.values()))
for l, n in added.items():
    if l.strip() and not (l.startswith('#include "../components') or l == '#pragma once' or l.endswith(';') and l.startswith(('static', 'void', 'extern'))):
        print('  ANADIDA RARA:', n, l[:100])
summ = Counter(c['dst'] for c in chunks)
print('trozos por destino', dict(summ), '| prototipos', len(protos))
json.dump([dict(l0=c['a'] + 1, l1=c['b'] + 1, dst=c['dst'], decl=c['decl'][:3], users=c.get('users')) for c in chunks],
          open(os.path.join(HERE, 's1_reparto.json'), 'w'), ensure_ascii=False)
