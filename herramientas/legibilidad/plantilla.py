#!/usr/bin/env python3
"""Rehace un .c/.cpp/.h a partir de una plantilla, copiando el codigo TAL CUAL del original.

plantilla.py <original> <plantilla.txt> <salida>
Lineas de la plantilla:
  @F nombre        la funcion `nombre` del original, entera, SIN su comentario de una linea de encima
  @L texto         una linea del original que empieza por `texto` (tiene que haber una sola)
  cualquier otra   se copia tal cual (comentarios nuevos, separadores, lineas en blanco)
Al acabar comprueba que el original y la salida tienen las mismas piezas de primer nivel
(funciones, variables, tipos, #include), sin contar comentarios ni espacios, y dice cuales
cambian de orden. Si sobra o falta alguna pieza, falla y no escribe nada.
"""
import os, re, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'simplificar'))
from agrupar import mascara
from mover import bloques_funcion


def funcion_sin_comentario(s, nombre):
    a, b = bloques_funcion(s, mascara(s), nombre)
    txt = s[a:b]
    if txt.startswith('/*'):
        txt = txt[txt.index('\n') + 1:]
    return txt.rstrip('\n')


def piezas(s):
    """Piezas de primer nivel, sin comentarios y con los espacios normalizados."""
    m = mascara(s)
    # las cadenas se vuelven a poner: mascara las tapa, pero cuentan como codigo
    sin_com = re.sub(r'/\*.*?\*/|//[^\n]*', ' ', s, flags=re.S)
    out, ini, prof, i = [], 0, 0, 0
    lineas_pp = []
    for l in sin_com.split('\n'):
        if l.lstrip().startswith('#'):
            lineas_pp.append(' '.join(l.split()))
    t = '\n'.join(l for l in sin_com.split('\n') if not l.lstrip().startswith('#'))
    mt = mascara(t)
    while i < len(mt):
        c = mt[i]
        if c == '{':
            prof += 1
        elif c == '}':
            prof -= 1
            if prof == 0:
                j = i + 1
                while j < len(mt) and mt[j] in ' \t\n':
                    j += 1
                if j < len(mt) and mt[j] == ';':
                    i = j
                # extern "C" { ... } y similares: se trocea por dentro
                out.append(t[ini:i + 1]); ini = i + 1
        elif c == ';' and prof == 0:
            out.append(t[ini:i + 1]); ini = i + 1
        i += 1
    resto = t[ini:].strip()
    if resto:
        out.append(resto)
    return lineas_pp + [' '.join(p.split()) for p in out if p.strip()]


def main(orig, plantilla, salida):
    s = open(orig).read()
    lineas = s.split('\n')
    res = []
    for l in open(plantilla).read().split('\n'):
        if l.startswith('@F '):
            res.append(funcion_sin_comentario(s, l[3:].strip()))
        elif l.startswith('@L '):
            pref = l[3:]
            c = [x for x in lineas if x == pref]          # primero, la linea exacta
            if not c:
                c = [x for x in lineas if x.startswith(pref)]
            assert len(c) >= 1 and len(set(c)) == 1, (pref, len(c))
            res.append(c[0])
        else:
            res.append(l)
    nuevo = '\n'.join(res).rstrip('\n') + '\n'
    a, b = piezas(s), piezas(nuevo)
    if sorted(a) != sorted(b):
        fa, fb = set(a), set(b)
        print('FALTAN:', [x[:90] for x in a if x not in fb])
        print('SOBRAN:', [x[:90] for x in b if x not in fa])
        sys.exit(1)
    movidas = sum(1 for x, y in zip(a, b) if x != y)
    open(salida, 'w').write(nuevo)
    print('piezas %d iguales; en otro orden: %d posiciones' % (len(a), movidas))


if __name__ == '__main__':
    main(*sys.argv[1:4])
