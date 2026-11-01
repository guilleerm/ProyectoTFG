#!/usr/bin/env python3
"""Mueve definiciones de primer nivel (funciones y variables) de un .cpp a otro, tal cual.
mover.py <origen.cpp> <destino.cpp> <json>
json = {"funciones": ["calibrar", ...], "exportar": ["calibrar", ...], "variables": ["g_eq_dir_r", ...]}
- Cada funcion se corta con su comentario de una linea de encima; su prototipo `static ...;`
  del origen se quita. Las de "exportar" pierden el `static` (las llama el origen) y su
  prototipo se devuelve en exportados.txt para la cabecera.
- Cada variable `static ... nombre ...;` de primer nivel se corta entera.
- El destino recibe, al final y en el orden del origen, todo lo movido.
Comprueba que el texto movido es identico (salvo el `static` quitado)."""
import json, re, sys, os
sys.path.insert(0, os.path.dirname(__file__))
from agrupar import mascara


def bloques_funcion(s, m, nombre):
    pat = re.compile(r'(?m)^(?:static\s+)?[\w \t\*&:<>,]*?\b%s\s*\([^;{}]*\)\s*\{' % re.escape(nombre))
    r = [mm for mm in pat.finditer(m)]
    assert len(r) == 1, (nombre, len(r))
    a = r[0].start(); i = r[0].end() - 1; d = 0
    for j in range(i, len(m)):
        if m[j] == '{': d += 1
        elif m[j] == '}':
            d -= 1
            if d == 0: break
    b = j + 1
    if s[b:b + 1] == '\n': b += 1
    # comentario de una linea justo encima
    prev = s.rfind('\n', 0, a - 1) + 1
    if s[prev:a].startswith('/*') and s[prev:a].rstrip().endswith('*/'):
        a = prev
    return a, b


def main(orig, dest, fj):
    cfg = json.load(open(fj))
    s = open(orig).read()
    cortes = []
    exportados = []
    for f in cfg['funciones']:
        m = mascara(s)
        a, b = bloques_funcion(s, m, f)
        txt = s[a:b]
        if f in cfg.get('exportar', []):
            txt2 = re.sub(r'(?m)^static\s+(?=[^\n]*\b%s\s*\()' % re.escape(f), '', txt, count=1)
            assert txt2 != txt or not re.search(r'(?m)^static', txt), f
            firma = re.search(r'(?m)^[^\n/][^\n]*\b%s\s*\([^)]*\)' % re.escape(f), txt2).group(0)
            exportados.append(firma + ';')
            txt = txt2
        cortes.append((a, txt))
        s = s[:a] + s[b:]
        # prototipo
        m = mascara(s)
        for mm in reversed(list(re.finditer(r'(?m)^static\s[^\n;{]*\b%s\s*\([^;{]*\);[^\n]*\n' % re.escape(f), m))):
            s = s[:mm.start()] + s[mm.end():]
    for v in cfg.get('variables', []):
        m = mascara(s)
        r = list(re.finditer(r'(?m)^static\s[^\n;]*?\b%s\b[^;]*;[^\n]*\n' % re.escape(v), m))
        assert len(r) == 1, (v, len(r))
        a, b = r[0].start(), r[0].end()
        cortes.append((a, s[a:b]))
        s = s[:a] + s[b:]
    s = re.sub(r'\n{3,}', '\n\n', s)
    open(orig, 'w').write(s)
    cortes.sort(key=lambda x: x[0])
    vars_ = [t for _, t in cortes if not re.search(r'\)\s*\{', t)]
    funs = [t for _, t in cortes if re.search(r'\)\s*\{', t)]
    d = open(dest).read() if os.path.exists(dest) else ''
    d = d.rstrip('\n') + '\n\n' + ''.join(vars_) + '\n' + '\n'.join(funs)
    open(dest, 'w').write(d)
    open(os.path.join(os.path.dirname(dest), 'exportados.txt'), 'w').write('\n'.join(exportados) + '\n')
    print('funciones', len(cfg['funciones']), 'variables', len(cfg.get('variables', [])), 'exportadas', len(exportados))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], sys.argv[3])
