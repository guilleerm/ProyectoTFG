#!/usr/bin/env python3
"""Saca a funciones static el cuerpo de varios case de un switch, sin tocar su contenido.
extraer_case.py <fichero> <json>
json = {"funcion": "static void tecla(char c)", "var": "c", "tipo_var": "char",
        "casos": [[["'A'"], "tecla_trim_auto", "descripcion"], [["'K'","'J'"], "tecla_pos_kx", "..."], ...]}
Para cada grupo de etiquetas (que tienen que ir seguidas y compartir un unico cuerpo que acaba en
`break;`), el cuerpo pasa a `static void nombre(void)` (o `(char c)` si usa la variable del
switch) justo antes de la funcion, con 4 espacios menos de sangria, y el case queda como
`case X: nombre(); break;`. Para si dentro del cuerpo hay otro break, continue o return."""
import json, re, sys


def main(f, fj):
    cfg = json.load(open(fj))
    L = open(f).read().split('\n')
    ini = L.index(cfg['funcion'])
    fin = next(i for i in range(ini, len(L)) if L[i] == '}')
    nuevas = []
    for etiquetas, nombre, desc in cfg['casos']:
        primera = '    case %s:' % etiquetas[0]
        i = next(k for k in range(ini, fin) if L[k].startswith(primera))
        for n, e in enumerate(etiquetas):
            assert L[i + n].startswith('    case %s:' % e), (e, L[i + n])
        ult = i + len(etiquetas) - 1
        cab = L[ult]
        resto_cab = cab[len('    case %s:' % etiquetas[-1]):].strip()
        llave = resto_cab == '{'
        assert resto_cab in ('', '{'), ('cuerpo en la misma linea', cab)
        # fin del cuerpo
        j = ult + 1
        while not (L[j] == '        break;' and (not llave or L[j + 1] == '    }')):
            j += 1
        cuerpo = L[ult + 1:j]
        for l in cuerpo:
            assert not re.search(r'\b(break|continue|return)\b', l.split('"')[0]), (nombre, l)
        txt = '\n'.join(cuerpo)
        usa = re.search(r'\b%s\b' % cfg['var'], re.sub(r'"(?:[^"\\]|\\.)*"', '""', txt))
        firma = 'static void %s(%s)' % (nombre, (cfg['tipo_var'] + ' ' + cfg['var']) if usa else 'void')
        fn = ['/* %s */' % desc, firma, '{'] + [l[4:] if l.startswith('    ') else l for l in cuerpo] + ['}', '']
        nuevas.append(fn)
        llamada = '%s(%s)' % (nombre, cfg['var'] if usa else '')
        hasta = j + 2 if llave else j + 1
        nuevo_case = L[i:ult] + ['    case %s: %s; break;' % (etiquetas[-1], llamada)]
        L[i:hasta] = nuevo_case
        fin = next(k for k in range(ini, len(L)) if L[k] == '}')
    ini = L.index(cfg['funcion'])
    # quitar un comentario justo encima de la funcion para reponerlo despues de las nuevas
    cab = []
    if L[ini - 1].startswith('/*'):
        cab = [L[ini - 1]]; ini -= 1
    bloque = []
    for fn in nuevas:
        bloque += fn
    L[ini:ini] = bloque
    open(f, 'w').write('\n'.join(L))
    print('funciones', len(nuevas))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
