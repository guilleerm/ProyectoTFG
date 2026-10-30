#!/usr/bin/env python3
"""Fase 21, pasos C6..C9: separa UN modulo (hw, lazo, mando o ui) de la compilacion unitaria y lo
convierte en su componente de ESP-IDF. Solo pegamento; el cuerpo de las funciones no cambia:
  - include/vega_X.h: prototipos (sin 'static') de lo que llaman los demas + vega_X_iniciar();
  - vega_X.cpp: includes, TAG = "robot", puntero E al estado compartido, los objetos del hardware
    que usa (enlazados a los de vega_hw), prototipos de sus funciones privadas; 'static' fuera
    SOLO en las exportadas; vega_X_iniciar() al final;
  - CMakeLists.txt; main.cpp: fuera sus prototipos y su #include "...cpp", dentro su cabecera y
    la llamada a vega_X_iniciar() al principio de app_main.
Uso: gen_mod.py <raiz> <hw|lazo|mando|ui>"""
import os, re, sys, json
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from vegalib import strip
ROOT, X = sys.argv[1], sys.argv[2]
MODS = ['hw', 'lazo', 'mando', 'ui']
SRC = {m: f'components/vega_{m}/vega_{m}.cpp' for m in MODS}
MAIN = 'src/main.cpp'
rd = lambda p: open(os.path.join(ROOT, p)).read()
def wr(p, t):
    full = os.path.join(ROOT, p); os.makedirs(os.path.dirname(full), exist_ok=True); open(full, 'w').write(t)
main = rd(MAIN)
PMARK = '/* (fase 21) prototipos de las funciones que siguen en esta unidad (cada una se va con su modulo) */\n'
pa = main.index(PMARK) + len(PMARK)
pb = main.index('#include "../components/vega_', pa)
proto_lines = main[pa:pb].split('\n')
def pname(p):
    h = re.sub(r'__attribute__\(\([^)]*\)\)', '', p).split('(')[0]
    return re.findall(r'(\w+)\s*$', h)[0]
pmap = {pname(p): p for p in proto_lines if p.strip()}
FM = json.load(open(os.path.join(HERE, 'func_mod.json')))
REN = {'ctl': 'lazo', 'md': 'mando'}
owner = {n: REN.get(FM.get(n), FM.get(n)) for n in pmap}
owner['panico_de_prueba'] = 'ui'
assert all(owner[n] in MODS for n in pmap), [n for n in pmap if owner[n] not in MODS]
mine = [n for n in pmap if owner[n] == X]
assert mine, 'el modulo %s ya esta separado' % X
unity = [m for m in MODS if '#include "../components/vega_%s/vega_%s.cpp"' % (m, m) in main]
assert X in unity
# codigo (sin comentarios ni cadenas) de cada sitio
code = {m: strip(rd(SRC[m])) for m in MODS}
code['main'] = strip(main[:pa] + main[pb:])
def used(n, where): return re.search(r'(?<![\w.>])' + re.escape(n) + r'\b', code[where]) is not None
exported = [n for n in mine if any(used(n, w) for w in MODS + ['main'] if w != X)]
# el modulo no puede llamar a funciones que siguen siendo 'static' en la unidad de main
for n, m in owner.items():
    if m != X and m in unity and used(n, X):
        sys.exit('ERROR: %s llama a %s, que sigue en la unidad de main (%s)' % (X, n, m))
owner_all = {n: REN.get(m, m) for n, m in FM.items()}
owner_all['panico_de_prueba'] = 'ui'
deps = {m for n, m in owner_all.items() if m in MODS and m != X and used(n, X)}
if X != 'hw' and re.search(r'(?<![\w.>])(MOT|DRV|ENC|motor[12]|enc[12]|AS5600Seguro)\b', code[X]): deps.add('hw')
deps = sorted(deps)
# ---- includes del original
head_end = main.index('static const char *TAG = "robot";')
inc = []; in_c = False
for raw_l, s_l in zip(main[:head_end].split('\n'), strip(main[:head_end]).split('\n')):
    t = s_l.strip()
    if t.startswith('#include') or t.startswith('extern "') or (in_c and t == '}'):
        inc.append(raw_l)
        if t.startswith('extern "'): in_c = True
        if t == '}': in_c = False
INC = '\n'.join(inc)
uses_bp32 = re.search(r'\b(mando_bp32_\w+|MB_[A-Z]+|mando_foto_t|mando_matar)\b', code[X]) is not None
if not uses_bp32:
    INC = re.sub(r'\n#include "mando_bp32\.h"[^\n]*', '', INC, count=1)
HWOBJ = [
 ('MOT', 'static BLDCMotor *const MOT[2] = { vega_hw_motor(0), vega_hw_motor(1) };'),
 ('DRV', 'static BLDCDriver3PWM *const DRV[2] = { vega_hw_driver(0), vega_hw_driver(1) };'),
 ('ENC', 'static AS5600Seguro *const ENC[2] = { vega_hw_encoder(0), vega_hw_encoder(1) };'),
 ('motor1', 'static BLDCMotor &motor1 = *vega_hw_motor(0);'),
 ('motor2', 'static BLDCMotor &motor2 = *vega_hw_motor(1);'),
 ('enc1', 'static AS5600Seguro &enc1 = *vega_hw_encoder(0);'),
 ('enc2', 'static AS5600Seguro &enc2 = *vega_hw_encoder(1);'),
]
def hwobj_for(c): return [v for k, v in HWOBJ if re.search(r'(?<![\w.>])' + k + r'\b', c)]
if X == 'hw':          # el prototipo 'static' heredado (en vega_lazo) chocaria con el de vega_hw.h
    lz = rd(SRC['lazo'])
    lz, k = re.subn(r'(?m)^static int servo_us_limitado\(int i, int us\);[^\n]*\n', '', lz, count=1); assert k == 1
    wr(SRC['lazo'], lz); code['lazo'] = strip(lz)
raw = rd(SRC[X])
# ---- quitar 'static' de las exportadas (solo en la linea de la definicion)
s = strip(raw); cuts = []
for n in exported:
    m = re.search(r'(?m)^static\s+(?=[^;{}]*\b' + re.escape(n) + r'\s*\([^;{}]*\)\s*\{)', s)
    assert m, n
    cuts.append((m.start(), m.end()))
for a, b in sorted(cuts, reverse=True): raw = raw[:a] + raw[b:]
cls_h = ''
if X == 'hw':
    a = raw.index('class AS5600Seguro : public AS5600 {'); b = raw.index('\n};\n', a) + 4
    cls = raw[a:b]
    ga = cls.index('    float getSensorAngle() override\n    {\n'); gb = cls.index('\n    }\n', ga) + 7
    body = cls[ga:gb].rstrip('\n').split('\n')
    cls_h = cls[:ga] + '    float getSensorAngle() override;      /* (fase 21) definida en vega_hw.cpp, mismo cuerpo */\n' + cls[gb:]
    outb = ['float AS5600Seguro::getSensorAngle()'] + [l[4:] if l.startswith('    ') else l for l in body[1:]]
    raw = raw[:a] + '/* (fase 21) la clase AS5600Seguro se declara en vega_hw.h; aqui su metodo con cuerpo */\n' + '\n'.join(outb) + '\n' + raw[b:]
    raw += ('\n/* (fase 21) los demas modulos usan los MISMOS objetos (MOT[i], ENC[i], DRV[i]) a traves de estas tres */\n'
            'BLDCMotor      *vega_hw_motor(int i)   { return MOT[i]; }\n'
            'BLDCDriver3PWM *vega_hw_driver(int i)  { return DRV[i]; }\n'
            'AS5600Seguro   *vega_hw_encoder(int i) { return ENC[i]; }\n')
g = ['/* ---- (fase 21) pegamento del modulo vega_%s: includes, etiqueta, estado compartido, prototipos ---- */' % X,
     INC, '', '#include "vega_config.h"', '#include "vega_tipos.h"', '#include "vega_estado.h"']
for d in MODS:
    if d == X or d in deps: g.append('#include "vega_%s.h"' % d)
g.append('')
if re.search(r'\bTAG\b', code[X]):
    g.append('static const char *TAG = "robot";   /* la misma etiqueta en todo el programa: es la de las lineas de evidencia */')
g.append('static vega_estado_t *E = NULL;        /* estado compartido: lo fija vega_%s_iniciar() al principio de app_main */' % X)
if X != 'hw': g += hwobj_for(code[X])
priv = [pmap[n] for n in mine if n not in exported]
if priv: g += ['', '/* funciones privadas del modulo (definidas mas abajo) */'] + priv
g += ['/* ---- fin del pegamento ---- */', '']
raw = '\n'.join(g) + '\n' + raw
raw += ('\n/* (fase 21) el modulo recibe el estado compartido una vez, al principio de app_main */\n'
        'void vega_%s_iniciar(vega_estado_t *e)\n{\n    E = e;\n}\n' % X)
wr(SRC[X], raw)
h = ['#pragma once', '/* (fase 21) interfaz del modulo vega_%s: lo que llaman los demas modulos y app_main. */' % X,
     '#include <stdint.h>', '#include <stdbool.h>', '#include "vega_config.h"', '#include "vega_tipos.h"', '#include "vega_estado.h"']
if X == 'hw':
    h += ['#include "esp_system.h"', '#include "esp_simplefoc.h"', 'extern "C" {', '#include "sh2.h"', '#include "sh2_SensorValue.h"', '}', '', cls_h.rstrip()]
h += ['', 'void vega_%s_iniciar(vega_estado_t *e);' % X]
if X == 'hw':
    h += ['BLDCMotor      *vega_hw_motor(int i);', 'BLDCDriver3PWM *vega_hw_driver(int i);', 'AS5600Seguro   *vega_hw_encoder(int i);']
h += [re.sub(r'^static\s+', '', pmap[n]) for n in exported]
wr('components/vega_%s/include/vega_%s.h' % (X, X), '\n'.join(h) + '\n')
COMMON = 'freertos esp_timer esp_system driver esp_adc nvs_flash esp_rom log esp_driver_usb_serial_jtag vfs esp_simplefoc sh2_bno08x'
req = ['vega_config'] + ['vega_%s' % d for d in deps] + (['mando_bp32'] if uses_bp32 else []) + (['espressif__i2c_bus'] if X == 'hw' else [])
wr('components/vega_%s/CMakeLists.txt' % X,
   '# (fase 21) componente vega_%s: ver _NOTAS_ASISTENTE/40_MAPA_CODIGO.md\nidf_component_register(\n    SRCS "vega_%s.cpp"\n    INCLUDE_DIRS "include"\n    REQUIRES %s %s\n)\n' % (X, X, ' '.join(req), COMMON))
if not os.path.exists(os.path.join(ROOT, 'components/vega_config/CMakeLists.txt')):
    wr('components/vega_config/CMakeLists.txt',
       '# (fase 21) vega_config: solo cabeceras (numeros, tipos y el estado compartido)\nidf_component_register(\n    INCLUDE_DIRS "include"\n    REQUIRES freertos driver esp_adc\n)\n')
# ---- main.cpp
keep = [l for l in proto_lines if not (l.strip() and pname(l) in mine)]
main = main[:pa] + '\n'.join(keep) + main[pb:]
main = main.replace('#include "../components/vega_%s/vega_%s.cpp"\n' % (X, X), '')
for hname in ('vega_config', 'vega_tipos', 'vega_estado'):
    main = main.replace('#include "../components/vega_config/include/%s.h"' % hname, '#include "%s.h"' % hname)
main = main.replace('#include "vega_estado.h"\n', '#include "vega_estado.h"\n#include "vega_%s.h"\n' % X, 1)
# objetos del hardware que necesita lo que queda en la unidad de main (se regenera en cada paso)
HB = '/* (fase 21) objetos del hardware que usa esta unidad (enlazados a los de vega_hw) */\n'
HE = '/* (fin de los objetos del hardware) */\n'
if HB in main:
    i0 = main.index(HB); i1 = main.index(HE) + len(HE); main = main[:i0] + main[i1:]
rest_code = strip(main) + ''.join(code[m] for m in unity if m != X)
if X == 'hw' or 'vega_hw.h' in main:
    objs = hwobj_for(rest_code)
    if objs:
        anchor = 'static vega_estado_t *const E = &s_estado;\n'
        main = main.replace(anchor, anchor + HB + '\n'.join(objs) + '\n' + HE, 1)
k = main.index('extern "C" void app_main(void)\n{\n') + len('extern "C" void app_main(void)\n{\n')
IB = '    /* (fase 21) cada modulo recibe el estado compartido antes de que corra nada */\n'
if IB not in main:
    main = main[:k] + IB + '\n' + main[k:]
k = main.index(IB) + len(IB)
calls_end = k
while main[calls_end:].startswith('    vega_'): calls_end = main.index('\n', calls_end) + 1
main = main[:calls_end] + '    vega_%s_iniciar(&s_estado);\n' % X + main[calls_end:]
wr(MAIN, main)
print('modulo', X, '| exportadas', len(exported), exported, '| privadas', len(priv), '| depende de', deps, '| bp32', uses_bp32)
