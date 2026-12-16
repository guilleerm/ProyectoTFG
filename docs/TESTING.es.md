# Ensayos de banco, calibraciones y filtro del monitor

[English](TESTING.md) · **Español**

El firmware incluye sus propios instrumentos de ensayo. Se manejan desde el teclado del PC a través del monitor serie e informan mediante líneas de consola que se guardan en `logs/` (véase [BUILD.es.md](BUILD.es.md#monitor)). En el repositorio no hay pruebas unitarias que se ejecuten en el PC.

Todos los ensayos de banco y las calibraciones **solo se aceptan en modo MANUAL** (una tecla o BOOT pulsados durante la ventana de arranque de 8 s): fuera de él, `aplicar_orden()` rechaza toda orden que no forme parte del programa final (`RZ_NO_MANUAL`, `src/lazo/vega_lazo.cpp:1216-1219`), y las teclas que se ejecutan en la tarea de informe comprueban `E->ensayos.ok` (mapa de teclas de `src/ui/vega_ui.cpp`: `7`, `u`, `P`).

- [Ensayos de banco (`src/ensayos/`)](#ensayos-de-banco)
- [Ensayos de seguimiento en equilibrio](#ensayos-de-seguimiento-en-equilibrio)
- [Calibraciones (`src/calibracion/`)](#calibraciones)
- [Líneas de informe de la consola](#líneas-de-informe-de-la-consola)
- [Filtro del monitor](#filtro-del-monitor)

---

## Ensayos de banco

Código: `src/ensayos/vega_ensayos.cpp` (lista de teclas en su cabecera, líneas 4-24). *"No dejan ningun dato que use el programa final (salvo M, que puede poner U_f) y solo valen en MANUAL."* Constantes en `src/config/vega_config.h` §19 (líneas 482-533).

| Tecla | Ensayo | Qué hace / mide | Parámetros | Código |
|---|---|---|---|---|
| `a` | Escalón de ángulo | alterna el objetivo de las dos ruedas entre la posición en lazo cerrado y +20° (modo ángulo) | `OBJ_AMPLITUD_RAD` = 20° (`:494`) | `orden_obj`, `vega_ensayos.cpp:317-327` |
| `+` / `-` | Techo de tensión | techo de U_q 2,0 / 2,8 / 4,2 V; el escalón de pico de 4,2 V vuelve solo a 2,8 V | `UQ_ESCALON`, `T_PICO_MS` = 10 s (`:66-70`) | `orden_escalon_uq`, `:330-343` |
| `t` | Periodo del lazo | recorre el periodo del lazo entre 1, 2, 3 y 5 ms; los tiempos de cada periodo se guardan para el resumen | `PERIODO_MS` (`:104`) | `orden_periodo`, `:346-351` |
| `p` / `o` | Ganancia P de velocidad | recorre la P del lazo de velocidad de la biblioteca por `{0.9, 0.6, 0.4, 0.25, 0.15}` | `P_VEL_ESCALON` (`:73`) | `orden_p_vel`, `:375-385` |
| `b` | Ensayo de 10 minutos | los dos motores alternan entre 0 y +20° cada 5 s durante 600 s; imprime un resumen al final | `ENSAYO_S` = 600, `PASO_OBJ_S` = 5 (`:492-494`) | `orden_ensayo` `:354-365`, `lazo_ensayo_10min` `:392-399` |
| `1` / `2` | Motor bloqueado (FOC1 / FOC2) | eje sujeto con la mano, objetivo +90° durante 3 s con el techo de 2,8 V; registra U_q (máxima, media, proporción de pasadas ≥ 98 % del techo) y cuánto se movió el eje. *"la corriente se calcula, no se mide"* | `BLOQUEO_MS` = 3000, `BLOQUEO_OBJ_RAD` = 90°, `BLOQUEO_SAT` = 0.98 (`:487-490`) | `orden_bloqueo` `:427-448`, `lazo_bloqueo` `:452-477` |
| `z` | Vigilancia del I²C | activa y desactiva la tarea que sondea los dos encoders cada 5 s | `VIGILANTE_MS` (`:157`) | `orden_vigilante`, `:368-372` |
| `Z` y después `M` | Arranque de rueda (fricción) | `Z` elige FOC1 / FOC2 / ambas / giro; `M` ejecuta 3 rampas por sentido: 1 s a 0 V (ruido de velocidad), después +20 mV cada 250 ms hasta que la rueda gira 10° (tensión de arranque, máximo 1,5 V), y después escalones de −20 mV hasta que se para (< 1° en la segunda mitad de un escalón). Con las dos ruedas, la media pasa a ser U_f. La serie se aborta a los 720° de recorrido | `ARR_*` (`:496-510`) | `arr_pasada` `:90-158`, `orden_arr` `:403-424` |
| `T` (`U` fija la amplitud) | Pulso de par en equilibrio | suma +A V a las dos ruedas durante 150 ms y registra el error de inclinación durante 4 s; informa de la razón de rebote B/A. Se permite 2 s después de la entrada y con \|e\| < 1° | A ∈ {0,5; 1,0; 1,5; 2,0} V; criterio B/A ≤ 0,5; A ≥ 2° para que la razón sea fiable; «vuelve» = \|e\| ≤ 1° (`:519-530`) | `orden_eq_pulso` `:278-309`, `ley_pulso_pasada` `:258-274`; aplicado en `src/lazo/vega_lazo.cpp:776` |
| `u` | Comprobación de signos de la IMU | captura de 3 s mientras se inclina el robot con la mano; imprime el cambio de cada ángulo y los picos del giroscopio frente a lo esperado | `IMU_CAPTURA_MS` = 3000 (`:129`) | `ens_captura_tecla` `:500-510`, `ens_captura_tick` `:514-535` |
| `P` `P` | Pánico de prueba | escritura deliberada en la dirección 0 para comprobar el decodificador de trazas y el camino de reinicio; la segunda `P` debe llegar entre 0,2 y 3 s después de la primera; se rechaza con los motores habilitados | `PANICO_SEPARACION_MS`, `PANICO_VENTANA_MS` (`:532-533`) | `ens_panico_tecla`, `:547-573` |

## Ensayos de seguimiento en equilibrio

Se ejecutan dentro de una sesión de equilibrio e imprimen una línea de superado/no superado con sus criterios (`src/lazo/vega_lazo_medida.cpp`).

| Tecla | Seguimiento | Criterio (constantes en `src/config/vega_config.h`) |
|---|---|---|
| `E` | escalón de posición de 5 cm (`EQ POS`) | alcanza \|x − x_ref\| ≤ 1 cm en ≤ 4 s y después se mantiene dentro de ±2 cm durante 10 s; se cierra si no lo alcanza en 14 s (`:247-252`) |
| `T` | posición tras un pulso de par | de vuelta dentro de 2 cm durante los 3 últimos segundos de una ventana de 10 s (`:253-254`) |
| `3 4 5 6` | escalón de rumbo ±15° / ±45° (`EQ GIRO`) | alcanza ±2°; línea del escalón a los 6 s, línea de mantenimiento a los 36 s (30 s manteniendo) (`:280-285`) |
| `< >` (o X/Y/B) | cambio de altura (`EQ ALT`) | \|pitch − θ₀\| ≤ 5° durante el cambio; asentado (\|e\| ≤ 2°) en los 2 s siguientes al final de la rampa; línea 5 s después de la rampa (`:344-347`) |
| `=` | 30 s quieto (`QUIETO`) | pitch rms ≤ 1° (`:348-350`) |

## Calibraciones

Código: `src/calibracion/vega_calibracion.cpp` (cabecera, líneas 6-20). A diferencia de los ensayos de banco, estas dejan datos que usa el programa final.

| Tecla | Calibración | Resultado | Código |
|---|---|---|---|
| `c` | initFOC con las ruedas en el aire: cero eléctrico y sentido de cada motor (antes, 3 s de espera; alineación a 2,8 V) | `k` lo guarda en la NVS; después `g` arranca sin mover las ruedas | `orden_calibrar` `:279-289`, `calibrar` `:425-451` |
| `n` / `N` | guardar / borrar los ceros escritos en `vega_config.h` (`CERO_MEDIDO_FASE10`) | NVS | `orden_nvs`, `:458-465` |
| `x` | linealidad del encoder: una vuelta eléctrica por segmento, 11 segmentos, 250 pasos × 4 ms | consola | `linealidad`, `:396-421` |
| `l` / `L` | tabla de corrección del encoder: una vuelta de rueda hacia delante y otra hacia atrás, error en 64 segmentos; `L` la guarda | se usa en cada lectura del encoder (`src/hw/vega_hw.cpp:149-154`) | `medir_tabla` `:314-392`, `orden_grabar_tabla` `:255-263` |
| `r` | signos de avance de las ruedas: rodar el robot ~10 cm hacia delante en menos de 3 s (≥ 60°, relación entre ruedas 0,8–1,25) | `E->eq.signo` (`q` se niega sin ellos) | `orden_eq_signos` `:193-206`, `eq_r_revisar` `:159-184` |
| `e` | θ₀: 1 s quieto en el punto de equilibrio (\|media\| ≤ 15°, desviación ≤ 0,5°); en equilibrio, guarda θ₀ para la postura actual | `E->eq.th0_gr` / tabla de alturas | `orden_eq_th0` `:209-239`, `eq_e_muestrear` `:89-154` |
| `7` | péndulo: robot colgado boca abajo durante 12 s, motores apagados; el periodo de oscilación de cada postura reescala Kd ([CONTROL.es.md §7.1](CONTROL.es.md#71-tabla-de-alturas)) | `E->alt.kd` | `cal_pendulo_tecla` `:488-511`, `pend_analizar` `:522-606` |

## Líneas de informe de la consola

La tarea de informe imprime, una vez por segundo, las líneas `A`, `B`, `I`, `M` y `C` y, durante el equilibrio, una línea `EQ` cada 100 ms (`src/ui/vega_ui.cpp:870-874`, `891-910`). La leyenda de sus campos la imprime el propio programa en el arranque (`src/main.cpp:377-379`). Otras teclas útiles: `m` deja una marca en el registro, `j` imprime un resumen, `h`/`?` la lista de teclas.

## Filtro del monitor

`monitor/filter_vega.py` es un filtro del monitor de PlatformIO (clase `VegaBanco`, `NAME = "vega"`). Figura el último en `monitor_filters`, después de `log2file`, de modo que **el fichero de registro conserva la consola completa y el filtro solo cambia lo que se muestra en pantalla** (`platformio.ini`; docstring en `monitor/filter_vega.py:9-28`). No modifica el firmware.

Qué muestra (`monitor/filter_vega.py:19-26`):

- los avisos que deciden algo (armado, patas, lazo cerrado, entrada/salida del equilibrio, ganancias, cortes, rechazos, marcas, errores, pánicos), traducidos a una línea corta;
- durante el equilibrio, dos líneas por segundo con la inclinación y una barra;
- fuera del equilibrio, una línea `ESTADO` con la siguiente tecla que hay que pulsar, cuando cambia o cada 10 s;
- tras cada sesión de equilibrio, una lectura automática y la siguiente tecla sugerida (`_fin`, `monitor/filter_vega.py:806-858`):

| Lectura | Regla (en orden) | Tecla sugerida |
|---|---|---|
| se escapa el rumbo | sesión terminada por `CORTE_RUMBO` | parar e informar |
| gira | sesión terminada por `CORTE_GIRO` | repetir |
| `ZUMBA` | ≥ 10 cruces por cero/s | `D` (menos amortiguamiento) |
| `VAIVEN` | ≥ 1 cruce/s y error máximo ≥ 2° | `d` (más amortiguamiento) |
| `SE VA RODANDO` | Kd ≥ 1,2, < 1 cruce/s y corte por recorrido/saturación o velocidad media de las ruedas ≥ 1 rad/s | `y` (más Kv) |
| `LENTO` (se cae) | error máximo > 5° o cualquier corte | `f` (más Kp) |
| `BIEN` | rms ≤ 1°, máximo ≤ 2°, saturado ≤ 5 %, duración ≥ 10 s | ninguna |

También lleva estadísticas por fase (`_fase15` … `_fase20`). Para prescindir de él: `pio device monitor -f default -f esp32_exception_decoder -f log2file`.
