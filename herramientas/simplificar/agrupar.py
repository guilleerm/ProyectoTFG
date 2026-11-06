#!/usr/bin/env python3
"""Agrupa los campos de vega_estado_t en sub-structs por subsistema, sin cambiar el codigo.

Entrada: mapa.json = {"campo_viejo": "grupo.campo_nuevo", ...} con TODOS los campos, y
         grupos.json = [["grupo", "tipo_c", "una linea: que es"], ...] en el orden en que se declaran.
Hace:
  1. vega_estado.h: cada declaracion (con su tipo, volatile, inicializador y comentario, tal cual)
     pasa a `struct <tipo_c> { ... };` y el estado queda como una lista de grupos. Las
     declaraciones con varios nombres (`float a = 0, b = 0;`) se parten en una por nombre.
  2. En los .c/.cpp/.h: `E->viejo` -> `E->grupo.nuevo` fuera de comentarios y cadenas.
  3. Comprueba: (a) todos los campos estan en el mapa y no hay dos viejos al mismo nuevo;
     (b) deshaciendo el renombrado, cada fichero de codigo queda IDENTICO al original;
     (c) no queda ningun `E->viejo`.
Uso (desde src/): agrupar.py mapa.json grupos.json"""
import json, re, sys, glob

EST = 'config/vega_estado.h'


def mascara(raw):
    """Copia del texto con comentarios y cadenas tapados (mismas posiciones)."""
    s = list(raw); i = 0; n = len(raw)
    while i < n:
        if raw.startswith('//', i):
            j = raw.find('\n', i); j = n if j < 0 else j
        elif raw.startswith('/*', i):
            j = raw.find('*/', i + 2); j = n if j < 0 else j + 2
        elif raw[i] in '"\'':
            q = raw[i]; j = i + 1
            while j < n and raw[j] != q:
                j += 2 if raw[j] == '\\' else 1
            j += 1
        else:
            i += 1; continue
        for k in range(i, j):
            if s[k] != '\n':
                s[k] = ' '
        i = j
    return ''.join(s)


def declaraciones(cuerpo):
    """Parte el cuerpo del struct en declaraciones: (texto_completo, nombres)."""
    m = mascara(cuerpo)
    out = []; ini = 0; prof = 0
    for i, c in enumerate(m):
        if c in '{(':
            prof += 1
        elif c in '})':
            prof -= 1
        elif c == ';' and prof == 0:
            fin = cuerpo.find('\n', i); fin = len(cuerpo) if fin < 0 else fin
            out.append(cuerpo[ini:fin + 1]); ini = fin + 1
    resto = cuerpo[ini:]
    return out, resto


def partir(decl):
    """Una declaracion -> lista de (nombre, texto de una declaracion con solo ese nombre)."""
    m = mascara(decl)
    pc = m.rfind(';')
    cuerpo_m = m[:pc]; cola = decl[pc:]                      # ';' + comentario + '\n'
    lineas_ant = ''
    # comentarios de linea completa antes de la declaracion
    mm = re.match(r'(\s*(?:/\*.*?\*/|//[^\n]*)\s*\n)*', decl, re.S)
    # separar por comas de primer nivel
    partes = []; prof = 0; ini = 0
    for i, c in enumerate(cuerpo_m):
        if c in '{([':
            prof += 1
        elif c in '})]':
            prof -= 1
        elif c == ',' and prof == 0:
            partes.append((ini, i)); ini = i + 1
    partes.append((ini, pc))
    primero = decl[partes[0][0]:partes[0][1]]
    mp = mascara(primero)
    # nombre del primer declarador: ultimo identificador antes de '=', '[' o fin
    corte = len(mp)
    for ch in '=[':
        k = mp.find(ch)
        if k >= 0:
            corte = min(corte, k)
    nombre0 = re.findall(r'([A-Za-z_]\w*)\s*$', mp[:corte])[0]
    pos0 = mp[:corte].rfind(nombre0)
    tipo = primero[:pos0]                                    # incluye sangria y comentarios previos
    res = [(nombre0, primero + cola)]
    for a, b in partes[1:]:
        d = decl[a:b].strip()
        md = mascara(d)
        c2 = len(md)
        for ch in '=[':
            k = md.find(ch)
            if k >= 0:
                c2 = min(c2, k)
        nom = re.findall(r'([A-Za-z_]\w*)\s*$', md[:c2])[0]
        sangria = re.match(r'\s*', tipo.split('\n')[-1]).group(0)
        tipo_limpio = tipo.split('\n')[-1].strip() + ' '
        res.append((nom, sangria + tipo_limpio + d + ';\n'))
    if len(res) > 1:                                         # el comentario de cola, solo en el primero
        res[0] = (res[0][0], primero + ';' + cola[1:])
    return res


def main(fmapa, fgrupos):
    mapa = json.load(open(fmapa))
    grupos = json.load(open(fgrupos))
    raw = open(EST).read()
    a = raw.index('typedef struct vega_estado {')
    a2 = raw.index('{', a) + 1
    b = raw.index('} vega_estado_t;', a2)
    cuerpo = raw[a2:b]
    decls, resto = declaraciones(cuerpo)
    assert resto.strip() == '', resto
    campos = []                                              # (nombre, texto)
    for d in decls:
        campos += partir(d)
    nombres = [n for n, _ in campos]
    falta = [n for n in nombres if n not in mapa]
    sobra = [n for n in mapa if n not in nombres]
    assert not falta and not sobra, ('falta', falta, 'sobra', sobra)
    nuevos = list(mapa.values())
    assert len(set(nuevos)) == len(nuevos), 'dos campos al mismo destino'
    gnames = [g for g, _, _ in grupos]
    for v in nuevos:
        assert v.split('.')[0] in gnames, v

    # 1) nuevo vega_estado.h
    por_grupo = {g: [] for g in gnames}
    for n, t in campos:
        g, nuevo = mapa[n].split('.', 1)
        if nuevo != n:
            mt = mascara(t)
            k = [m.start() for m in re.finditer(r'\b%s\b' % re.escape(n), mt)][0]
            t = t[:k] + nuevo + t[k + len(n):]
        t = '\n'.join(('    ' + l if l.strip() else l) for l in t.rstrip('\n').split('\n')) + '\n'
        por_grupo[g].append(t)
    tipos = ''
    miembros = ''
    for g, tipo_c, desc in grupos:
        tipos += '/* %s */\nstruct %s {\n%s};\n\n' % (desc, tipo_c, ''.join(por_grupo[g]))
        miembros += '    %s %s;\n' % (tipo_c, g)
    nuevo_h = raw[:a] + tipos + 'typedef struct vega_estado {\n' + miembros + raw[b:]
    open(EST, 'w').write(nuevo_h)

    # 2) renombrado en el codigo
    pat = re.compile(r'\bE(\s*)->(\s*)([A-Za-z_]\w*)\b')
    ficheros = [f for f in glob.glob('**/*.c*', recursive=True) + glob.glob('**/*.h', recursive=True) if f != EST]
    total = 0
    for f in ficheros:
        src = open(f).read()
        m = mascara(src)
        out = []; ult = 0; n_f = 0
        for mt in pat.finditer(m):
            nom = mt.group(3)
            if nom not in mapa:
                continue
            out.append(src[ult:mt.start(3)]); out.append(mapa[nom]); ult = mt.end(3); n_f += 1
        out.append(src[ult:])
        nuevo = ''.join(out)
        if n_f:
            # (b) deshacer y comparar
            inv = {v: k for k, v in mapa.items()}
            mn = mascara(nuevo)
            back = []; u = 0
            for mt in re.finditer(r'\bE(\s*)->(\s*)([A-Za-z_]\w*\.[A-Za-z_]\w*)\b', mn):
                if mt.group(3) in inv:
                    back.append(nuevo[u:mt.start(3)]); back.append(inv[mt.group(3)]); u = mt.end(3)
            back.append(nuevo[u:])
            assert ''.join(back) == src, f
            open(f, 'w').write(nuevo)
        total += n_f
        print('%-28s %4d' % (f, n_f))
    # (c)
    for f in ficheros:
        m = mascara(open(f).read())
        for mt in pat.finditer(m):
            assert mt.group(3) in gnames, (f, mt.group(0))
    print('campos', len(campos), 'grupos', len(grupos), 'usos renombrados', total)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
