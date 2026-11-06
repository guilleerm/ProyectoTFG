#!/usr/bin/env python3
"""Quita los #include que no hacen falta, comprobando fichero a fichero con el compilador real.
Para cada .c/.cpp: prueba a quitar cada include; si el fichero sigue compilando (mismo comando que
usa el proyecto, sacado de compile_commands.json), el include se queda fuera.
Solo quita cabeceras de sistema/IDF; nunca las que empiezan por vega_, mando_ o esp_simplefoc.
Uso (desde la raiz del proyecto): incluir.py [--seco]"""
import json, os, re, subprocess, sys, tempfile

CC = '.pio/build/esp32-s3-devkitm-1/compile_commands.json'
PROTEGIDAS = re.compile(r'"(vega_|mando_|esp_simplefoc|sh2|bno08x|shtp)')


def comandos():
    d = json.load(open(CC))
    out = {}
    for e in d:
        f = e['file']
        if '/src/' in f and ('/src/hw/' in f or '/src/lazo/' in f or '/src/ui/' in f or
                             '/src/mando/' in f or '/src/calibracion/' in f or '/src/ensayos/' in f or
                             f.endswith('/src/main.cpp')):
            out[f] = e['command'] if e.get('command') else ' '.join(e['arguments'])
    return out


def compila(cmd, fichero):
    c = cmd.replace(f'-o {os.path.basename(fichero)}.obj', '')
    c = re.sub(r'-o \S+\.obj', '-o /dev/null', c)
    c = c.replace(' -c ' + fichero, ' -c ' + fichero)
    c = c.replace(' -o ' + fichero + '.obj', ' -o /dev/null')
    r = subprocess.run(c, shell=True, cwd=os.getcwd(), capture_output=True, text=True)
    return r.returncode == 0, r.stderr


def main(seco):
    for f, cmd in sorted(comandos().items()):
        src = open(f).read()
        incs = re.findall(r'(?m)^#include\s+([<"][^>"]+[>"])\s*\n', src)
        cand = [i for i in incs if not PROTEGIDAS.search(i)]
        quitados = []
        actual = src
        for inc in cand:
            prueba = actual.replace('#include %s\n' % inc, '', 1)
            open(f, 'w').write(prueba)
            ok, _ = compila(cmd, f)
            if ok:
                actual = prueba; quitados.append(inc)
            else:
                open(f, 'w').write(actual)
        open(f, 'w').write(src if seco else actual)
        print('%-34s includes %2d -> %2d  quitados: %s' % (f.split('/src/')[1], len(incs), len(incs) - len(quitados),
                                                          ' '.join(quitados) if quitados else '-'))
        sys.stdout.flush()


if __name__ == '__main__':
    main('--seco' in sys.argv)
