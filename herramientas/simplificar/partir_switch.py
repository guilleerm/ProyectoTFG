#!/usr/bin/env python3
"""Parte el switch de una funcion en funciones por grupo, sin tocar el cuerpo de ningun case.
partir_switch.py <fichero> <json>
json = {"funcion": "imprimir_avisos", "linea_switch": "        switch (a.cod) {",
        "firma": "static void %s(const aviso_t &a%s)", "args_extra": {"mi": "int mi", "mot": "const char *mot"},
        "grupos": [["avisos_motores", "Los motores: armado, arranque, lazo, cortes", ["AV_ARMADO", ...]], ...]}
Cada grupo pasa a ser una funcion static con su propio switch (los case, con su cuerpo, tal
cual y en el mismo orden, quitando 4 espacios de sangria) y `default: break;`. El switch
original queda como despachador. Comprueba: todos los case asignados a un solo grupo, y el
texto de cada case identico (salvo la sangria)."""
import json, re, sys


def main(f, fj):
    cfg = json.load(open(fj))
    s = open(f).read()
    L = s.split('\n')
    ini = next(i for i, l in enumerate(L) if l == 'static void %s(void)' % cfg['funcion'])
    sw = next(i for i in range(ini, len(L)) if L[i] == cfg['linea_switch'])
    ind = re.match(r'\s*', L[sw]).group(0)
    sys.path.insert(0, __import__('os').path.dirname(__file__))
    from agrupar import mascara
    m = mascara('\n'.join(L[sw:])).split('\n')
    prof = 0
    for k, l in enumerate(m):
        prof += l.count('{') - l.count('}')
        if k > 0 and prof == 0:
            fin_sw = sw + k
            break
    assert L[fin_sw] == ind + '}', L[fin_sw]
    # trocear los case: un bloque empieza en una linea 'ind + case X:' y va hasta el siguiente case/default
    marcas = [i for i in range(sw + 1, fin_sw) if re.match(re.escape(ind) + r'(case \w+:|default:)', L[i])]
    bloques = []
    for k, i in enumerate(marcas):
        j = marcas[k + 1] if k + 1 < len(marcas) else fin_sw
        etiqueta = re.match(re.escape(ind) + r'(case (\w+):|default:)', L[i]).group(2) or 'default'
        bloques.append((etiqueta, L[i:j]))
    asignado = {}
    for g, _, cs in cfg['grupos']:
        for c in cs:
            assert c not in asignado, c
            asignado[c] = g
    etiquetas = [e for e, _ in bloques]
    sin = [e for e in etiquetas if e != 'default' and e not in asignado]
    assert not sin, ('sin grupo', sin)
    sobran = [c for c in asignado if c not in etiquetas]
    assert not sobran, ('no existen', sobran)
    default = [b for e, b in bloques if e == 'default']
    # funciones nuevas
    nuevas = []
    for g, desc, cs in cfg['grupos']:
        cuerpo = []
        for e, b in bloques:
            if asignado.get(e) == g:
                cuerpo += [l[4:] if l.startswith('    ') else l for l in b]
        texto = '\n'.join(cuerpo)
        extra = ''.join(', ' + d for v, d in cfg['args_extra'].items() if re.search(r'\b%s\b' % v, texto))
        nuevas.append((g, desc, extra, cuerpo))
    out = []
    for g, desc, extra, cuerpo in nuevas:
        out.append('/* %s */' % desc)
        out.append(cfg['firma'] % (g, extra))
        out.append('{')
        out.append('    switch (a.cod) {')
        out += cuerpo
        out.append('    default:')
        out.append('        break;')
        out.append('    }')
        out.append('}')
        out.append('')
    # despachador
    desp = [L[sw]]
    for g, desc, extra, cuerpo in nuevas:
        cs = [e for e, _ in bloques if asignado.get(e) == g]
        for c in cs:
            desp.append(ind + 'case %s:' % c)
        args = ''.join(', ' + v for v, d in cfg['args_extra'].items() if d in extra)
        desp.append(ind + '    %s(a%s);' % (g, args))
        desp.append(ind + '    break;')
    for b in default:
        desp += b
    desp.append(L[fin_sw])
    nuevoL = L[:ini] + out + L[ini:sw] + desp + L[fin_sw + 1:]
    open(f, 'w').write('\n'.join(nuevoL))
    # comprobacion: cada bloque aparece tal cual (con 4 espacios menos) en el fichero nuevo
    n = '\n'.join(nuevoL)
    for e, b in bloques:
        if e == 'default':
            continue
        t = '\n'.join(l[4:] if l.startswith('    ') else l for l in b)
        assert n.count(t) >= 1, e
    print('case', len(bloques), 'funciones', len(nuevas))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
