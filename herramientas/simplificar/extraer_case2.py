#!/usr/bin/env python3
"""Saca a funciones static el cuerpo de los case de un switch (version 2).
extraer_case2.py <fichero> <json>
json = {"funcion": "static void aplicar_orden(orden_t o, int64_t *t_pico_us)",
        "linea_switch": "    switch (o) {",
        "params": {"o": "orden_t o", "est": "int est", "t_pico_us": "int64_t *t_pico_us"},
        "casos": [["ORD_EQ_SIGNOS", "orden_eq_signos", "r: ..."], ...]}   (la primera etiqueta del grupo)
Para cada caso: el grupo de etiquetas que empieza en esa etiqueta (varias por linea valen) y su
cuerpo hasta el `break;` final a la sangria del case + 4 (y la `}` si el cuerpo va entre llaves).
El cuerpo pasa a `static void nombre(<los params que use>)` con 4 espacios menos de sangria; cada
`break;` que salia del switch (no esta dentro de un for/while/do/switch del propio cuerpo) pasa a
`return;`. Se para si encuentra un `continue`, un `return` previo, o un for/while sin llaves que
contenga un break. El case queda `case X: nombre(args); break;`."""
import json, re, sys, os
sys.path.insert(0, os.path.dirname(__file__))
from agrupar import mascara


def breaks_a_return(cuerpo):
    txt = '\n'.join(cuerpo)
    m = mascara(txt)
    assert not re.search(r'\breturn\b', m), 'return'
    for mm in re.finditer(r'\b(for|while)\s*\(', m):
        # parentesis de la condicion
        k = mm.end() - 1; prof = 0
        while True:
            if m[k] == '(': prof += 1
            elif m[k] == ')':
                prof -= 1
                if prof == 0: break
            k += 1
        sig = m[k + 1:].lstrip()
        if not sig.startswith('{') and not sig.startswith(';'):
            stmt = sig[:sig.find(';') + 1]
            assert 'break' not in stmt, 'bucle sin llaves con break'
    pila = []; salida = []
    i = 0
    for mm in re.finditer(r'\{|\}|\bbreak\s*;|\bcontinue\b', m):
        tok = mm.group(0)
        if tok == '{':
            antes = m[:mm.start()].rstrip()
            tipo = 'otro'
            # el '{' de un for/while/switch: lo que hay antes acaba en ')' de esa palabra, o es 'do'
            if antes.endswith('do'):
                tipo = 'bucle'
            elif antes.endswith(')'):
                prof = 0; k = len(antes) - 1
                while k >= 0:
                    if antes[k] == ')': prof += 1
                    elif antes[k] == '(':
                        prof -= 1
                        if prof == 0: break
                    k -= 1
                pal = re.search(r'(\w+)\s*$', antes[:k])
                if pal and pal.group(1) in ('for', 'while', 'switch'):
                    tipo = 'bucle'
            pila.append(tipo)
        elif tok == '}':
            pila.pop()
        elif tok == 'continue':
            assert 'bucle' in pila, 'continue fuera de un bucle'
        else:
            if 'bucle' not in pila:
                salida.append(mm.start())
    for p in reversed(salida):
        mm = re.match(r'break\s*;', txt[p:])
        txt = txt[:p] + 'return;' + txt[p + mm.end():]
    return txt.split('\n'), len(salida)


def main(f, fj):
    cfg = json.load(open(fj))
    L = open(f).read().split('\n')
    ini = L.index(cfg['funcion'])
    sw = next(i for i in range(ini, len(L)) if L[i] == cfg['linea_switch'])
    ind = re.match(r'\s*', L[sw]).group(0)
    nuevas = []; total_ret = 0
    for etiqueta, nombre, desc in cfg['casos']:
        i = next(k for k in range(sw, len(L)) if re.match(re.escape(ind) + r'case %s:' % etiqueta, L[k]))
        # lineas de etiquetas seguidas
        ult = i
        while True:
            resto = re.sub(r'case \w+:\s*', '', L[ult].strip())
            if resto in ('', '{'):
                if resto == '{':
                    break
                if re.match(re.escape(ind) + r'case \w+:', L[ult + 1]):
                    ult += 1; continue
                break
            raise AssertionError(('cuerpo en la linea de la etiqueta', L[ult]))
        llave = L[ult].rstrip().endswith('{')
        j = ult + 1
        while not (L[j] == ind + '    break;' and (not llave or L[j + 1] == ind + '}')):
            assert not re.match(re.escape(ind) + r'(case \w+:|default:)', L[j]), ('cuerpo sin break final', etiqueta)
            j += 1
        cuerpo = L[ult + 1:j]
        cuerpo = [l[4:] if l.startswith('    ') else l for l in cuerpo]
        if ind == '    ' and llave:
            pass
        cuerpo, n_ret = breaks_a_return(cuerpo)
        total_ret += n_ret
        texto = mascara('\n'.join(cuerpo))
        usados = [(v, d) for v, d in cfg['params'].items() if re.search(r'\b%s\b' % v, texto)]
        firma = 'static void %s(%s)' % (nombre, ', '.join(d for _, d in usados) or 'void')
        nuevas.append(['/* %s */' % desc, firma, '{'] + cuerpo + ['}', ''])
        llamada = '%s(%s)' % (nombre, ', '.join(v for v, _ in usados))
        etiquetas_txt = L[ult].rstrip()
        if llave:
            etiquetas_txt = etiquetas_txt[:-1].rstrip()
        hasta = j + 2 if llave else j + 1
        L[i:hasta] = L[i:ult] + ['%s %s; break;' % (etiquetas_txt, llamada)]
    ini = L.index(cfg['funcion'])
    if L[ini - 1].startswith('/*'):
        ini -= 1
    bloque = []
    for fn in nuevas:
        bloque += fn
    L[ini:ini] = bloque
    open(f, 'w').write('\n'.join(L))
    print('funciones', len(nuevas), 'break->return', total_ret)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
