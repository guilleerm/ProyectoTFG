#!/usr/bin/env python3
"""Compara el multiconjunto de cadenas literales de src/ entre un commit y el arbol de trabajo.
Si coinciden, ninguna linea de consola ha cambiado de texto ni de formato.
Uso: cadenas.py [commit]   (por defecto HEAD)"""
import subprocess, re, collections, sys, os
sys.path.insert(0, os.path.dirname(__file__)); import agrupar
rev = sys.argv[1] if len(sys.argv) > 1 else 'HEAD'
def lits(t):
    t = re.sub(r'(?m)^\s*#\s*include[^\n]*', '', t)
    t = t.replace('extern "C"', '')
    m = agrupar.mascara(t)
    return [x.group(0) for x in re.finditer(r'"(?:[^"\\\n]|\\.)*"', t) if m[x.start()] == ' ']
def todas(leer, fs):
    c = collections.Counter()
    for f in fs:
        c.update(lits(leer(f)))
    return c
fa = subprocess.run(['git', 'ls-tree', '-r', '--name-only', rev, 'src'], capture_output=True, text=True).stdout.split()
fb = subprocess.run("git ls-files -co --exclude-standard src", shell=True, capture_output=True, text=True).stdout.split()
ok = lambda f: f.endswith(('.c', '.cpp', '.h'))
a = todas(lambda f: subprocess.run(['git', 'show', rev + ':' + f], capture_output=True, text=True).stdout, [f for f in fa if ok(f)])
b = todas(lambda f: open(f).read(), [f for f in fb if ok(f) and os.path.exists(f)])
print('cadenas', sum(a.values()), '->', sum(b.values()))
if a != b:
    print('solo antes:', list((a - b).items())[:10]); print('solo despues:', list((b - a).items())[:10]); sys.exit(1)
print('IGUALES')
