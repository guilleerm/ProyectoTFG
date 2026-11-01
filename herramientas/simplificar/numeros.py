#!/usr/bin/env python3
"""Pone nombre a numeros sueltos sin mover ninguna linea de los .cpp.
Cada sustitucion es (fichero, linea, literal, nombre): el literal tiene que estar en ESA linea
(si no, se para). Las constantes se definen con `static constexpr auto NOMBRE = <literal>;` al
final de vega_config.h: `auto` conserva el tipo del literal, asi que el codigo maquina no cambia
(se comprueba con huella.sh).  Uso: numeros.py <tanda>   (tanda = conversiones | umbrales)"""
import re, sys

TANDAS = {
 'conversiones': {
  'cabecera': '/* Conversiones de unidad */',
  'const': [('US_POR_S', '1e6f', 'microsegundos en un segundo'),
            ('CM_POR_M', '100.0f', 'centimetros en un metro'),
            ('MEDIA_VUELTA_GR', '180.0f', 'grados'),
            ('VUELTA_GR', '360.0f', 'grados'),
            ('EDAD_TOPE_US', '0x7FFFFFFF', 'tope de una edad en us (cabe en uint32)')],
  'sitios': [('US_POR_S', 'hw/vega_hw.cpp', [371]),
             ('US_POR_S', 'lazo/vega_lazo.cpp', [197, 236, 271, 313, 428, 498, 570, 579, 597, 634, 839, 949, 996, 1044, 1057, 1063, 1697]),
             ('US_POR_S', 'mando/vega_mando.cpp', [84, 305, 527]),
             ('US_POR_S', 'ui/vega_ui.cpp', [342, 402, 415, 1225, 1315, 1318, 1356]),
             ('CM_POR_M', 'lazo/vega_lazo.cpp', [172, 174, 186, 956, 957, 1023]),
             ('MEDIA_VUELTA_GR', 'lazo/vega_lazo.cpp', [258, 259, 317]),
             ('VUELTA_GR', 'lazo/vega_lazo.cpp', [258, 259]),
             ('MEDIA_VUELTA_GR', 'ui/vega_ui.cpp', [1244, 1245]),
             ('VUELTA_GR', 'ui/vega_ui.cpp', [1244, 1245]),
             ('EDAD_TOPE_US', 'hw/vega_hw.cpp', [293]),
             ('EDAD_TOPE_US', 'lazo/vega_lazo.cpp', [919])],
 },
 'umbrales': {
  'cabecera': '/* Umbrales y tiempos sueltos */',
  'const': [('DT_TOPE_S', '0.01f', 'tope del dt de los integradores del mando y del theta0 automatico'),
            ('POS_DT_TOPE_S', '0.05f', 'tope del dt del termino de posicion'),
            ('ORDEN_LARGA_US', '5000', 'una orden que tarda mas reinicia la medida del periodo'),
            ('ALT_MARGEN_POSTURA_GR', '0.3f', 'margen para elegir la postura siguiente'),
            ('LIN_ASIENTO_PASOS', '125', 'pasos de asiento antes de la prueba de linealidad'),
            ('LUTM_ASIENTO_PASOS', '150', 'pasos de asiento antes de medir la tabla'),
            ('AS5600_PASOS_VUELTA', '4096.0f', 'cuentas del AS5600 por vuelta'),
            ('POTENCIA_FACTOR_DQ', '1.5f', 'P = 3/2 Uq^2 / R'),
            ('MANDO_STICK_ESCALA', '512.0f', 'fondo de escala del stick de Bluepad32'),
            ('I2C_CLK_HZ', '400 * 1000', 'reloj del bus I2C de los encoders'),
            ('PULSO_PICO_VENTANA_US', '600000u', 'ventana del pico tras un pulso de par'),
            ('PEND_MAX_CRUCES', '96', 'pasos por cero que guarda el pendulo'),
            ('PITCH_CENTINELA_GR', '999.0f', 'valor inicial de los minimos/maximos'),
            ('AUTO_ARMAR_MAX_US', '2000000', 'tiempo maximo para que arme'),
            ('AUTO_ABORTADO_REPITE_US', '2000000', 'cada cuanto se repite la linea AUTO ABORTADO'),
            ('AUTO_PARAR_ESPERA_US', '200000', 'en CORTADO, espera antes de parar el lazo')],
  'sitios': [('DT_TOPE_S', 'lazo/vega_lazo.cpp', [999, 1046]),
             ('POS_DT_TOPE_S', 'lazo/vega_lazo.cpp', [1060, 1066]),
             ('ORDEN_LARGA_US', 'lazo/vega_lazo.cpp', [2107]),
             ('ALT_MARGEN_POSTURA_GR', 'lazo/vega_lazo.cpp', [371]),
             ('LIN_ASIENTO_PASOS', 'lazo/vega_lazo.cpp', [1505]),
             ('LUTM_ASIENTO_PASOS', 'lazo/vega_lazo.cpp', [1540]),
             ('AS5600_PASOS_VUELTA', 'ui/vega_ui.cpp', [599]),
             ('POTENCIA_FACTOR_DQ', 'ui/vega_ui.cpp', [348, 362]),
             ('MANDO_STICK_ESCALA', 'mando/vega_mando.cpp', [340, 634]),
             ('I2C_CLK_HZ', 'hw/vega_hw.cpp', [719]),
             ('PULSO_PICO_VENTANA_US', 'ui/vega_ui.cpp', [377]),
             ('PEND_MAX_CRUCES', 'ui/vega_ui.cpp', [1132, 1133, 1136]),
             ('PITCH_CENTINELA_GR', 'ui/vega_ui.cpp', [1075, 1367, 1368]),
             ('AUTO_ARMAR_MAX_US', 'mando/vega_mando.cpp', [488]),
             ('AUTO_ABORTADO_REPITE_US', 'mando/vega_mando.cpp', [614]),
             ('AUTO_PARAR_ESPERA_US', 'mando/vega_mando.cpp', [597])],
 },
}


def patron(lit):
    return re.compile(r'(?<![\w.])' + re.escape(lit) + r'(?![\w.])')


def main(tanda):
    t = TANDAS[tanda]
    valor = {n: v for n, v, _ in t['const']}
    ficheros = {}
    for nombre, f, lineas in t['sitios']:
        if f not in ficheros:
            ficheros[f] = open(f).read().split('\n')
        L = ficheros[f]
        for n in lineas:
            linea = L[n - 1]
            p = patron(valor[nombre])
            assert p.search(linea), (f, n, valor[nombre], linea)
            assert '"' not in p.split(linea)[0][-1:], (f, n)
            L[n - 1] = p.sub(nombre, linea)
            print('%-24s %s:%d' % (nombre, f, n))
    for f, L in ficheros.items():
        open(f, 'w').write('\n'.join(L))
    cfg = 'config/vega_config.h'
    s = open(cfg).read().rstrip('\n') + '\n\n' + t['cabecera'] + '\n'
    ancho = max(len(n) for n, _, _ in t['const'])
    for n, v, c in t['const']:
        s += 'static constexpr auto %s = %s;  /* %s */\n' % (n.ljust(ancho), v, c)
    open(cfg, 'w').write(s)


if __name__ == '__main__':
    main(sys.argv[1])
