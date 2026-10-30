#!/usr/bin/env python3
"""Paso S2 (fase 21): las variables globales que usan DOS o mas modulos pasan a UNA estructura,
vega_estado_t (components/vega_config/include/vega_estado.h). Cada declaracion se copia tal cual
(mismo tipo, mismo volatile, mismo valor inicial, mismo comentario) quitando 'static' y el prefijo
'g_' del nombre; cada USO en el codigo pasa de g_x a E->x. Los comentarios y las cadenas NO se
tocan (se sustituye solo sobre el texto de codigo).
Uso: gen_estado.py <raiz del proyecto>  (trabaja en el sitio)"""
import os, re, sys, json
ROOT = sys.argv[1]
HERE = os.path.dirname(os.path.abspath(__file__))
FILES = ['src/main.cpp', 'components/vega_hw/vega_hw.cpp', 'components/vega_lazo/vega_lazo.cpp',
         'components/vega_mando/vega_mando.cpp', 'components/vega_ui/vega_ui.cpp',
         'components/vega_config/include/vega_config.h', 'components/vega_config/include/vega_tipos.h']

def strip(raw):
    out = []; i = 0; n = len(raw)
    while i < n:
        if raw.startswith('//', i):
            j = raw.find('\n', i); j = n if j < 0 else j; out.append(' ' * (j - i)); i = j
        elif raw.startswith('/*', i):
            j = raw.find('*/', i + 2); j = n if j < 0 else j + 2; out.append(re.sub(r'[^\n]', ' ', raw[i:j])); i = j
        elif raw[i] in '"\'':
            q = raw[i]; j = i + 1
            while j < n and raw[j] != q: j += 2 if raw[j] == '\\' else 1
            out.append(q + ' ' * (j - i - 1) + q); i = j + 1
        else:
            out.append(raw[i]); i += 1
    return ''.join(out)

main_p = os.path.join(ROOT, 'src/main.cpp')
main = open(main_p).read()
# el bloque compartido esta entre el include de vega_tipos.h y el primer prototipo
a = main.index('#include "../components/vega_config/include/vega_tipos.h"\n') + len('#include "../components/vega_config/include/vega_tipos.h"\n')
b = main.index('\nstatic float lut_error(int i, float a);')
block = main[a:b]
sblock = strip(block)
# declaraciones de nivel superior del bloque, por lineas; un comentario que empieza en la linea
# del ';' y sigue en las siguientes va con esa declaracion
BL = block.split('\n'); SBL = sblock.split('\n')
def open_after(lines_raw):
    t = '\n'.join(lines_raw); k = 0; inc = False
    while k < len(t):
        if not inc and t.startswith('//', k):
            e = t.find('\n', k); k = len(t) if e < 0 else e; continue
        if not inc and t[k] in '"\'':
            q = t[k]; k += 1
            while k < len(t) and t[k] != q: k += 2 if t[k] == '\\' else 1
            k += 1; continue
        if not inc and t.startswith('/*', k): inc = True; k += 2; continue
        if inc and t.startswith('*/', k): inc = False; k += 2; continue
        k += 1
    return inc
decls = []; depth = 0; cur = 0; i = 0
while i < len(BL):
    for ch in SBL[i]:
        if ch in '{(': depth += 1
        elif ch in '})': depth -= 1
    if depth == 0 and SBL[i].rstrip().endswith(';'):
        while open_after(BL[cur:i + 1]): i += 1
        decls.append((cur, i)); cur = i + 1
    i += 1
rest = '\n'.join(BL[cur:])
assert not strip(rest).strip(), repr(rest[:200])
names = {}            # viejo -> nuevo
fields = []
SKIP = {'servo_us_limitado'}
keep_in_main = []
for (s, e) in decls:
    txt = '\n'.join(BL[s:e + 1]) + '\n'; st = strip(txt)
    code = re.sub(r'\s+', ' ', st).strip()
    if 'servo_us_limitado' in code:           # prototipo heredado: se queda donde estaba
        keep_in_main.append(txt); continue
    assert code.startswith('static '), code
    d = code
    while re.search(r'\{[^{}]*\}', d): d = re.sub(r'\{[^{}]*\}', '', d)
    d = re.sub(r'=[^,;]*', '', d); d = re.sub(r'\[[^\]]*\]', '', d)
    olds = []
    parts = d.rstrip(';').split(',')
    for p in parts:
        w = re.findall(r'[A-Za-z_]\w*', p)
        assert w, (code, d)
        olds.append(w[-1])
    for o in olds:
        new = o[2:] if o.startswith('g_') else o
        names[o] = new
    # texto del campo: quitar 'static ' (la primera aparicion en el codigo) y renombrar en el codigo
    fs = strip(txt)
    i0 = fs.index('static ')
    ftxt = txt[:i0] + txt[i0 + 7:]
    fields.append(ftxt)
# renombrar dentro de los campos (solo nombres declarados, solo en codigo)
def rename(raw, mapping, prefix):
    s = strip(raw)
    pat = re.compile(r'(?<![\w.])(?<!->)(?<!::)\b(' + '|'.join(sorted(map(re.escape, mapping), key=len, reverse=True)) + r')\b')
    out = []; last = 0; cnt = 0
    for m in pat.finditer(s):
        out.append(raw[last:m.start()]); out.append(prefix + mapping[m.group(1)]); last = m.end(); cnt += 1
    out.append(raw[last:])
    return ''.join(out), cnt
fields2 = []
for f in fields:
    f2, _ = rename(f, names, '')
    fields2.append(f2)
hdr = []
hdr.append('#pragma once\n')
hdr.append('#include "freertos/FreeRTOS.h"\n#include "freertos/queue.h"\n#include "vega_config.h"\n#include "vega_tipos.h"\n\n')
hdr.append('typedef struct vega_estado {')
hdr.append(''.join(fields2).rstrip() + '\n')
hdr.append('} vega_estado_t;\n')
open(os.path.join(ROOT, 'components/vega_config/include/vega_estado.h'), 'w').write('\n'.join(hdr))
# main.cpp: el bloque se sustituye por la estructura
new_block = '#include "../components/vega_config/include/vega_estado.h"\nstatic vega_estado_t s_estado;\nstatic vega_estado_t *const E = &s_estado;\n' + ''.join(keep_in_main) + rest
main = main[:a] + new_block + main[b:]
open(main_p, 'w').write(main)
tot = 0
for f in FILES:
    p = os.path.join(ROOT, f)
    raw = open(p).read()
    if f.endswith('vega_estado.h'): continue
    r2, c = rename(raw, names, 'E->')
    open(p, 'w').write(r2); tot += c
    print(f, c)
print('variables', len(names), 'campos', len(fields), 'usos renombrados', tot)
json.dump(names, open(os.path.join(HERE, 'estado_nombres.json'), 'w'), indent=0)
