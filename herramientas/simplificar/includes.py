#!/usr/bin/env python3
"""Quita los #include que sobran en los .c/.cpp de src/, uno a uno, en una COPIA del proyecto.
Un #include se quita solo si, sin el, compila y el binario es identico (huella.sh).
Uso: includes.py <copia>   -> escribe <copia>/includes_quitados.txt (fichero:linea:texto)"""
import os, subprocess, sys, glob

copia = sys.argv[1]
PIO = os.path.expanduser('~/.platformio/penv/bin/pio')


def compila_igual(ref):
    r = subprocess.run([PIO, 'run'], cwd=copia, capture_output=True, text=True)
    if r.returncode != 0:
        return False
    h = subprocess.run(['herramientas/simplificar/huella.sh'], cwd=copia, capture_output=True, text=True).stdout
    return h == ref


assert subprocess.run([PIO, 'run'], cwd=copia, capture_output=True).returncode == 0
ref = subprocess.run(['herramientas/simplificar/huella.sh'], cwd=copia, capture_output=True, text=True).stdout
quitados = []
for f in sorted(glob.glob(copia + '/src/**/*.c*', recursive=True)):
    L = open(f).read().split('\n')
    i = 0
    while i < len(L):
        if L[i].lstrip().startswith('#include'):
            prueba = L[:i] + ['/*QUITADO*/'] + L[i + 1:]       # misma cuenta de lineas
            open(f, 'w').write('\n'.join(prueba))
            if compila_igual(ref):
                quitados.append('%s:%d:%s' % (os.path.relpath(f, copia), i + 1, L[i]))
                print('fuera', quitados[-1], flush=True)
                L = prueba
            else:
                open(f, 'w').write('\n'.join(L))
        i += 1
    open(f, 'w').write('\n'.join(L))
open(copia + '/includes_quitados.txt', 'w').write('\n'.join(quitados) + '\n')
print('quitados', len(quitados))
