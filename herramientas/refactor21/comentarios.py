#!/usr/bin/env python3
"""Fase 21 (DECIDIDO 30/10/2026, alumno): comentarios al minimo.
Fuera el historial de fases, las fechas y los «antes era...». Queda:
  - una linea de cabecera por fichero;
  - una linea encima de cada funcion, tipo o tabla de primer nivel (la de comentarios_funciones.json
    si existe; si no, la primera frase de su comentario, limpia);
  - los comentarios detras de codigo que dan una UNIDAD, recortados;
  - las notas de SEGURIDAD, en una frase.
Solo toca comentarios: comprueba que el codigo (sin comentarios ni espacios) queda identico.
Uso: comentarios.py [--ovr comentarios_funciones.json] [--listar] <fichero>..."""
import json, re, sys

CABECERA = {
    'main.cpp': 'VEGA: arranque del programa (app_main) y creacion de las tareas.',
    'vega_config.h': 'VEGA: todos los numeros del programa (pines, tensiones, ganancias, posturas, cortes, tareas).',
    'vega_tipos.h': 'VEGA: tipos compartidos entre modulos.',
    'vega_estado.h': 'VEGA: estado compartido entre modulos (una instancia, en main.cpp).',
    'vega_hw.cpp': 'VEGA hw: motores FOC, encoders, IMU, servos, bateria, NVS y vigilante I2C.',
    'vega_hw.h': 'VEGA hw: interfaz del hardware.',
    'vega_lazo.cpp': 'VEGA lazo: la vuelta de control (ordenes, ley de equilibrio, posicion, giro, altura, cortes).',
    'vega_lazo.h': 'VEGA lazo: interfaz de la tarea de control.',
    'vega_mando.cpp': 'VEGA mando: maquina de estados del mando y arranque autonomo.',
    'vega_mando.h': 'VEGA mando: interfaz de la maquina del mando.',
    'mando_bp32.c': 'VEGA mando: enlace BLE con el mando de Xbox (Bluepad32 + BTstack).',
    'mando_bp32.h': 'VEGA mando: interfaz del enlace BLE.',
    'vega_ui.cpp': 'VEGA ui: teclas, ayuda y lineas de registro de la consola.',
    'vega_ui.h': 'VEGA ui: interfaz de la consola.',
}
UNIDAD = re.compile(r'(?<![\w/])(V|mV|A|mA|ms|us|µs|s|Hz|kHz|rad|rad/s|gr|gr/s|grados|cm|cm/s|mm|m|m/s|m/s2|%|B|bytes|ohm|Ω|ticks?|bits?|uT|g)(?![\w])')
SEGURIDAD = re.compile(r'SEGURIDAD|PELIGRO|peligro|NUNCA')

VISTOS = set(); LISTA = []; OVR = {}


def comentarios(raw):
    out = []; i = 0; n = len(raw)
    while i < n:
        if raw.startswith('//', i):
            j = raw.find('\n', i); j = n if j < 0 else j; out.append((i, j)); i = j
        elif raw.startswith('/*', i):
            j = raw.find('*/', i + 2); j = n if j < 0 else j + 2; out.append((i, j)); i = j
        elif raw[i] in '"\'':
            q = raw[i]; j = i + 1
            while j < n and raw[j] != q:
                j += 2 if raw[j] == '\\' else 1
            i = j + 1
        else:
            i += 1
    return out


def sin_coment(raw, cs):
    s = list(raw)
    for a, b in cs:
        for k in range(a, b):
            if s[k] != '\n':
                s[k] = ' '
    return ''.join(s)


def limpiar(t):
    t = re.sub(r'^/\*+|\*+/$|^//', '', t.strip())
    t = re.sub(r'\n\s*(\*(?!/)|//)?', ' ', t)
    t = re.sub(r'\(\s*(?:fase|FASE)[^()]*(?:\([^()]*\)[^()]*)*\)', '', t)
    t = re.sub(r'\b(?:FASE|fase|Fase)\s+\d+[a-z]?\b\s*[:.\-,]?', '', t)
    t = re.sub(r'\b\d{1,2}/\d{1,2}/\d{2,4}\b', '', t)
    t = re.sub(r'\(\s*(?:robot|R\d+|B\d+)\s*,?\s*\)', '', t)
    t = re.sub(r'\b(?:cabecera|Cabecera) [A-Z]\d+\b', '', t)
    t = re.sub(r'\b\d\d_[A-Z_]+\.md\b\s*(?:§\s*\d+)?', '', t)
    t = re.sub(r'`?\b[0-9a-f]{7}\b`?', '', t)
    t = re.sub(r'[=\-]{3,}', ' ', t)
    t = re.sub(r'\(\s*[,;]?\s*\)', '', t)
    t = re.sub(r'\s+', ' ', t).strip(' .;:-,')
    while True:
        t2 = re.sub(r'\s+\b(de|del|la|el|en|y|con|por|que|los|las|segun|ver|hasta|como|desde)$', '', t).strip(' .;:-,(')
        if t2 == t:
            return t
        t = t2


def primera_frase(t, maximo=100):
    m = re.search(r'(?<![0-9])[.;](?=\s|$)|: (?=[A-ZÁÉÍÓÚ])', t)
    f = (t[:m.start()] if m else t).strip(' .;:-,')
    if len(f) > maximo:
        c = max(f.rfind(', ', 0, maximo), f.rfind(' (', 0, maximo), f.rfind(': ', 0, maximo))
        if c < 30:
            c = f.rfind(' ', 0, maximo)
        f = f[:c].rstrip(' ,;:(')
    if f.count('(') > f.count(')'):
        f = f[:f.rfind('(')].rstrip(' ,;:')
    while True:
        f2 = re.sub(r'\s+\b(de|del|la|el|en|y|con|por|que|los|las|segun|ver|hasta|como|desde)$', '', f).strip(' .;:-,(')
        if f2 == f:
            return f
        f = f2


def es_definicion(sig):
    m = re.match(r'\s*([^;{]*)([;{])', sig, re.S)
    if not m or not m.group(1).strip() or m.group(1).strip().startswith('#'):
        return False
    cab = m.group(1).strip()
    if re.match(r'(if|for|while|switch|do|else|return)\b', cab):
        return False
    return m.group(2) == '{'


def nombre_def(sig):
    cab = re.match(r'\s*([^;{]*)', sig, re.S).group(1).strip()
    if cab.startswith(('typedef', 'struct', 'enum', 'class')):
        return 'tipo@' + ' '.join(cab.split())[:40]
    m = [x for x in re.findall(r'([A-Za-z_][\w:]*)\s*\(', cab) if x not in ('__attribute__', 'noinline')]
    if m:
        return m[0]
    m = re.findall(r'([A-Za-z_]\w*)\s*(?:\[[^\]]*\])*\s*=?\s*$', cab)
    return m[0] if m else cab[:40]


def profundidades(code, cs):
    """Profundidad de llaves al empezar cada comentario, sin contar extern "C" {."""
    d = {}; pila = []; starts = sorted(a for a, _ in cs); k = 0
    for pos, ch in enumerate(code):
        while k < len(starts) and starts[k] == pos:
            d[pos] = sum(1 for x in pila if x != 'C'); k += 1
        if ch == '{':
            pila.append('C' if code[:pos].rstrip().endswith('extern "C"') else 'x')
        elif ch == '}' and pila:
            pila.pop()
    return d


def insertar_faltan(raw, code):
    """Funciones de primer nivel sin comentario encima: se pone el de OVR si existe."""
    ed = []
    for mm in re.finditer(r'(?m)^(?:static\s+|extern "C"\s+)?[A-Za-z_][\w \t\*&:<>,]*?\b([A-Za-z_][\w:]*)\s*\([^;{}]*\)\s*\{', code):
        nom = mm.group(1)
        if nom in ('if', 'for', 'while', 'switch') or nom in VISTOS:
            continue
        if nom not in OVR:
            LISTA.append(('?', nom, '-')); continue
        if raw[:mm.start()].rstrip(' \t\n').endswith('*/'):
            continue
        VISTOS.add(nom)
        ed.append((mm.start(), mm.start(), '/* %s */\n' % OVR[nom]))
    return ed


def procesar(path):
    raw = open(path).read()
    nombre = path.split('/')[-1]
    cs = comentarios(raw)
    code = sin_coment(raw, cs)
    prof = profundidades(code, cs)
    edits = []
    for idx, (a, b) in enumerate(cs):
        texto = raw[a:b]
        ini = raw.rfind('\n', 0, a) + 1
        fin = raw.find('\n', b); fin = len(raw) if fin < 0 else fin
        solo = raw[ini:a].strip() == '' and raw[b:fin].strip() == ''
        sangria = raw[ini:a]
        if idx == 0 and code[:a].strip() in ('', '#pragma once'):
            edits.append((ini, fin + 1, '/* %s */\n' % CABECERA.get(nombre, nombre)))
            continue
        if solo:
            resto = code[b:]
            sig = resto.lstrip()
            hueco = raw[b:b + len(resto) - len(sig)]
            pegado = '\n\n' not in hueco
            otro_detras = idx + 1 < len(cs) and cs[idx + 1][0] < b + len(resto) - len(sig)
            if prof.get(a, 0) == 0 and pegado and es_definicion(sig):
                if otro_detras:
                    edits.append((ini, fin + 1, '')); continue
                g = idx
                while g > 0 and raw[cs[g - 1][1]:cs[g][0]].strip() == '' and '\n\n' not in raw[cs[g - 1][1]:cs[g][0]]:
                    g -= 1
                f = primera_frase(limpiar(raw[cs[g][0]:cs[g][1]]) or limpiar(texto))
                nom = nombre_def(sig)
                VISTOS.add(nom); LISTA.append((nombre, nom, f))
                f = OVR.get(nom, f)
                edits.append((ini, fin + 1, (sangria + '/* %s */\n' % f) if f else ''))
                continue
            if SEGURIDAD.search(texto):
                f = primera_frase(limpiar(texto))
                edits.append((ini, fin + 1, (sangria + '/* %s */\n' % f) if f else ''))
                continue
            edits.append((ini, fin + 1, ''))
            continue
        lt = limpiar(texto)
        if lt and (UNIDAD.search(lt) or SEGURIDAD.search(texto)):
            f = primera_frase(lt, 70)
            if f:
                edits.append((a, b, '/* %s */' % f)); continue
        if raw[b:fin].strip() == '':
            a2 = a
            while a2 > ini and raw[a2 - 1] in ' \t':
                a2 -= 1
            edits.append((a2, b, ''))
        else:
            edits.append((a, b, ' '))
    edits += insertar_faltan(raw, code)
    nuevo = raw
    for a, b, t in sorted(edits, key=lambda e: (e[0], e[1]), reverse=True):
        nuevo = nuevo[:a] + t + nuevo[b:]
    nuevo = re.sub(r'[ \t]+\n', '\n', nuevo)
    nuevo = re.sub(r'\n{3,}', '\n\n', nuevo)
    norm = lambda r: re.sub(r'\s+', '', sin_coment(r, comentarios(r)))
    assert norm(raw) == norm(nuevo), path
    open(path, 'w').write(nuevo)
    print('%-16s lineas %5d -> %5d | comentarios %4d -> %4d' % (
        nombre, raw.count('\n'), nuevo.count('\n'), len(cs), len(comentarios(nuevo))))


if __name__ == '__main__':
    args = sys.argv[1:]
    if args[:1] == ['--ovr']:
        OVR = json.load(open(args[1])); args = args[2:]
    listar = args[:1] == ['--listar']
    if listar:
        args = args[1:]
    for p in args:
        VISTOS.clear()
        procesar(p)
    if listar:
        for f, n, t in LISTA:
            print('%s\t%s\t%s' % (f, n, t))
