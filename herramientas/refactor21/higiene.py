#!/usr/bin/env python3
"""Fase 21, C10 (higiene, sin cambio de comportamiento):
  1. los 3 #define sin ningun uso fuera (SERVO_NEUTRO_US, IMU_RV_RATE_HZ, ADC_ERROR_MV);
  2. los #define de vega_config.h pasan a 'static constexpr auto' (mismo valor, el tipo lo deduce
     el compilador de la misma expresion); quedan como macro los que la necesitan;
  3. las tareas: nombre, stack, prioridad y nucleo como constantes con nombre, en un solo sitio
     (vega_config.h) con su tabla; app_main las usa;
  4. el comentario de prototipos que quedo vacio en main.cpp.
Uso: higiene.py <raiz>"""
import os, re, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vegalib import strip
R = sys.argv[1]
P = os.path.join(R, 'components/vega_config/include/vega_config.h')
s = open(P).read()
# 1. muertos
for n in ('SERVO_NEUTRO_US', 'IMU_RV_RATE_HZ', 'ADC_ERROR_MV'):
    s, k = re.subn(r'(?m)^#define ' + n + r'\b[^\n]*\n', '', s); assert k == 1, n
# 2. constexpr
KEEP = {'EQ_KXD_INICIAL'}   # vale EQ_POS_KXD_INICIAL, que se define despues: como macro no importa el orden
lines = s.split('\n'); out = []; defined = set(); conv = 0; kept = []
st = strip(s).split('\n')
names_all = re.findall(r'(?m)^#define\s+(\w+)', s)
for raw, sl in zip(lines, st):
    m = re.match(r'#define\s+(\w+)(\s+)(.*)$', sl)
    if not m:
        out.append(raw); continue
    name = m.group(1)
    # valor y comentario sobre el texto original (misma longitud que el limpio)
    vstart = m.start(3); val_clean = m.group(3).rstrip()
    val = raw[vstart:vstart + len(val_clean)].rstrip()
    rest = raw[vstart + len(val_clean):]
    refs = set(re.findall(r'[A-Za-z_]\w*', val_clean)) & set(names_all)
    if name in KEEP or (refs - defined):
        kept.append(name); out.append(raw); defined.add(name); continue
    pad = m.group(2)
    out.append('static constexpr auto %s%s= %s;%s' % (name, pad, val, rest))
    defined.add(name); conv += 1
s = '\n'.join(out)
# cabeceras que necesitan los valores ahora que se evaluan aqui
s = s.replace('#pragma once\n', '#pragma once\n/* (fase 21) los valores se evaluan aqui (constexpr): estas cabeceras dan M_PI, GPIO_NUM_x, LEDC_x,\n * SPI2_HOST y ADC_x */\n#include <math.h>\n#include <stdint.h>\n#include "driver/gpio.h"\n#include "driver/ledc.h"\n#include "driver/spi_common.h"\n#include "hal/adc_types.h"\n#include "freertos/FreeRTOS.h"\n', 1)
# 3. tareas
TAREAS = '''
/* ---------------------------------------------------------------------------------------------
 * (fase 21) LAS TAREAS, EN UN SOLO SITIO. Los numeros son los de siempre (app_main y
 * mando_bp32.c); aqui solo se les pone nombre. Nucleo 0 = solo el lazo; nucleo 1 = el resto.
 *   tarea      stack  prio  nucleo  por que
 *   lazo        8192     5     0    la vuelta de equilibrio (3 ms nominal): ordenes, ley, FOC,
 *                                   cortes. Sola en su nucleo para que nada le robe tiempo
 *   perro       2048    11     1    vigila que el lazo pase; si no pasa en EQ_PERRO_MS corta.
 *                                   La prioridad mas alta: tiene que poder interrumpir a todos
 *   imu         4096    10     1    vacia la IMU (SH2) al bajar H_INTN; alta para que la foto
 *                                   de la IMU llegue al lazo con poca edad
 *   bt          8192     3     1    Bluepad32/BTstack (mando_bp32.c; el numero esta alli)
 *   informe     6144     2     1    lineas de 1 s, teclado, tick de los servos (10 ms) y la
 *                                   maquina del mando/arranque autonomo
 *   vigilante   3072     1     1    sondeo del 0x36 en los dos buses I2C (tecla z)
 * ------------------------------------------------------------------------------------------- */
static constexpr uint32_t    TAREA_LAZO_STACK      = 8192;
static constexpr UBaseType_t TAREA_LAZO_PRIO       = 5;
static constexpr BaseType_t  TAREA_LAZO_NUCLEO     = 0;
static constexpr uint32_t    TAREA_INFORME_STACK   = 6144;
static constexpr UBaseType_t TAREA_INFORME_PRIO    = 2;
static constexpr BaseType_t  TAREA_INFORME_NUCLEO  = 1;
static constexpr uint32_t    TAREA_IMU_STACK       = 4096;
static constexpr UBaseType_t TAREA_IMU_PRIO        = 10;
static constexpr BaseType_t  TAREA_IMU_NUCLEO      = 1;
static constexpr uint32_t    TAREA_PERRO_STACK     = 2048;
static constexpr UBaseType_t TAREA_PERRO_PRIO      = 11;
static constexpr BaseType_t  TAREA_PERRO_NUCLEO    = 1;
static constexpr uint32_t    TAREA_VIGILANTE_STACK = 3072;
static constexpr UBaseType_t TAREA_VIGILANTE_PRIO  = 1;
static constexpr BaseType_t  TAREA_VIGILANTE_NUCLEO = 1;
'''
s = s.rstrip('\n') + '\n' + TAREAS
open(P, 'w').write(s)
M = os.path.join(R, 'src/main.cpp'); m = open(M).read()
rep = [
 ('xTaskCreatePinnedToCore(tarea_lazo, "lazo", 8192, NULL, 5, NULL, 0)',
  'xTaskCreatePinnedToCore(tarea_lazo, "lazo", TAREA_LAZO_STACK, NULL, TAREA_LAZO_PRIO, NULL, TAREA_LAZO_NUCLEO)'),
 ('xTaskCreatePinnedToCore(tarea_informe, "informe", 6144, NULL, 2, NULL, 1)',
  'xTaskCreatePinnedToCore(tarea_informe, "informe", TAREA_INFORME_STACK, NULL, TAREA_INFORME_PRIO, NULL, TAREA_INFORME_NUCLEO)'),
 ('xTaskCreatePinnedToCore(tarea_imu, "imu", 4096, NULL, 10, NULL, 1)',
  'xTaskCreatePinnedToCore(tarea_imu, "imu", TAREA_IMU_STACK, NULL, TAREA_IMU_PRIO, NULL, TAREA_IMU_NUCLEO)'),
 ('xTaskCreatePinnedToCore(tarea_perro, "perro", 2048, NULL, 11, NULL, 1)',
  'xTaskCreatePinnedToCore(tarea_perro, "perro", TAREA_PERRO_STACK, NULL, TAREA_PERRO_PRIO, NULL, TAREA_PERRO_NUCLEO)'),
 ('xTaskCreatePinnedToCore(tarea_vigilante, "vigilante", 3072, NULL, 1, NULL, 1)',
  'xTaskCreatePinnedToCore(tarea_vigilante, "vigilante", TAREA_VIGILANTE_STACK, NULL, TAREA_VIGILANTE_PRIO, NULL, TAREA_VIGILANTE_NUCLEO)'),
]
for a, b in rep:
    assert m.count(a) == 1, a; m = m.replace(a, b)
PM = '/* (fase 21) prototipos de las funciones que siguen en esta unidad (cada una se va con su modulo) */\n'
assert m.count(PM) == 1; m = m.replace(PM, '')
open(M, 'w').write(m)
print('constexpr', conv, '| siguen como macro', kept)
