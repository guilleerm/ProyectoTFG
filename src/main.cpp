/*
 * ===========================================================================
 *  TFG: robot bipedo con ruedas (ETSISI-UPM) - VEGA
 *
 *  (FASE 20, 30/10/2026) MANDO BLUETOOTH Y ARRANQUE AUTONOMO. Diseno:
 *  _NOTAS_ASISTENTE/36_DISEÑO_MANDO.md. El programa anterior (fase 19) esta en
 *  el commit dabbe21 (git show dabbe21:src/main.cpp).
 *   - Mando de Xbox Series (1914) por BLE con Bluepad32 5.0.0-beta0 (src/mando_bp32.c),
 *     tarea "bt" y controlador BLE en el nucleo 1. Tabla de particiones propia
 *     (particiones_mando.csv): NVS en 0x9000 sin mover, app de 3 MB.
 *   - Al encender: ventana de 8 s (una tecla o BOOT = modo MANUAL, el programa
 *     de siempre); si no, i y s solos, theta0 de la tabla (sin e) y signos de
 *     EQ_SIGNO_INICIAL (sin r); espera SIN PAR a que lo sujeten erguido 2 s; g; q.
 *   - Stick izquierdo: avance (0,10 m/s, tope unico) y giro (30 gr/s),
 *     con rampas; la ley pasa a Kv (w_s - w_ref) y Kr (gz - w_ref) y x_ref y el
 *     rumbo de referencia avanzan con las referencias. X/Y/B altura, LB+RB
 *     matar (EN a 0 desde la tarea BLE), A 1 s re-armar tras un corte.
 *   - En modo mando CORTE_RECORRIDO y CORTE_GIRO se cambian por
 *     CORTE_SEGUIMIENTO (|x - x_ref| > 25 cm 500 ms); el resto de cortes igual.
 *   - Sin enlace (sin foto del mando en 500 ms): referencias a cero con rampa y
 *     se queda equilibrando. Linea nueva "robot: C" cada segundo.
 *   - En MANUAL todo es como en la fase 19 (la ley no ve el mando; solo LB+RB).
 *  Programa del ROBOT MONTADO, FASE 14: el PRIMER LAZO DE EQUILIBRIO, encima
 *  del programa de la fase 13 (integracion de la fase 12 con la geometria
 *  real de las patas, la IMU al derecho, la calibracion de initFOC() en el
 *  robot y la tabla de correccion de los encoders).
 * ===========================================================================
 *
 *  FASE 19 - LA ALTURA: TRES POSTURAS (29/10/2026)
 *  ---------------------------------------------------------------------------
 *  El programa de la fase 18 (`c7ade33`) sigue recuperable con
 *  `git show c7ade33:src/main.cpp`. El punto de trabajo de arranque NO cambia
 *  (Kp 27 / Kd 3,0 / Kv 0,30, compensacion 0,30 V, Kx 0,40, Kpsi 4,5 / Kr 0,6,
 *  IMU a 100 Hz, periodo 3 ms): solo se anade lo que mueve las patas.
 *  A1) LAS TRES POSTURAS (DECIDIDO 29/10/2026, alumno: opcion (b), 2,5 gr
 *      dentro de cada extremo de los limites en vigor). Las dos patas van al
 *      MISMO theta calculado (ancla 1500 us = -55 gr, 10,21 / 10,14 us/gr),
 *      para que suban a la misma altura:
 *        BAJA    theta -34,5 calc: L 1291 us, R 1708 us
 *        NOMINAL (la de siempre):  L 1424 us, R 1571 us (-47,6 / -48,0 calc)
 *        ALTA    theta -60,5 calc: L 1556 us, R 1444 us
 *      Recoger (theta menos negativo) BAJA el cuerpo; extender lo SUBE. La R
 *      no llega a su propio limite de extender (1408): se queda en el angulo
 *      al que llega la L. Todo pulso sigue pasando por servo_us_limitado().
 *  A2) EL CAMBIO DE POSTURA (teclas < baja una, > sube una): las dos patas se
 *      mueven con UNA rampa comun, lambda de 0 a 1 en el tiempo, us_i =
 *      us_salida_i + lambda (us_llegada_i - us_salida_i): las dos empiezan y
 *      acaban a la vez. Tiempo de la rampa (tecla *): 1 / 2 / 3 / 4 s para TODO
 *      el recorrido de baja a alta (26 gr calc), arranca en 2 s (el del
 *      encargo); un cambio de una sola postura (13 gr) tarda la mitad. La
 *      rampa la lleva la tarea del LAZO (es la duena de la transicion y de la
 *      ley); el tick de 10 ms de los servos solo saca el pulso. Vale en
 *      REPOSO/ARMADO con las patas enganchadas (para el pendulo y la regla) y
 *      EN EQUILIBRIO (el lazo sigue mandando durante el cambio). Se rechaza
 *      con el lazo en modo angulo, con un barrido v, un ensayo o un pulso T
 *      en marcha. ESPACIO, q o un corte la CONGELAN: las patas se quedan
 *      sujetas donde estaban (postura INTERMEDIA); la siguiente < o > sale de
 *      ahi hacia la postura de ese lado.
 *  A3) LA TABLA DE THETA0 Y Kd POR POSTURA (solo en RAM, nada en la NVS):
 *      - theta0: tecla e EN EQUILIBRIO (antes se rechazaba: con el termino de
 *        posicion encendido, theta0 = base + termino se recalcula en cada
 *        pasada y una e lo habria pisado). Ahora en equilibrio la e NO cambia
 *        nada: MIDE 1 s el pitch medio (que con el robot quieto es su punto de
 *        equilibrio real en esa postura) y lo guarda en la tabla, media de las
 *        tomas de este arranque. Fuera del equilibrio la e es la de siempre.
 *      - Kd: Kd_postura = 3,0 x T_postura / T_nominal. POR QUE: el diseno (26
 *        par. 4 y 8) da Kd ~ 1,4 Kp_min / omega0, o sea Kd proporcional a 1/omega0
 *        = T/(2 pi), con Kp_min = m g r / Ktau que NO depende de la altura; pero
 *        en la nominal esa formula da 1,5-2,6 y la escalera eligio 3,0 en el
 *        banco. Se conserva la dependencia del diseno y se ancla en el valor
 *        medido: es una decision del programa, no una medida. T sale de la
 *        tecla 7 (A4), la nominal incluida, en el MISMO arranque. d / D
 *        cambian el Kd en vigor y lo apuntan en la tabla de la postura en que
 *        estan las patas (dentro o fuera del equilibrio). Con la tabla
 *        encendida, al entrar con q manda el Kd de la tabla de esa postura.
 *      - Como se usa (tecla /): APAGADA (no toca nada: control) -> SALTO (al
 *        LLEGAR a la postura, theta0 base = el de la tabla y Kd = el de la
 *        tabla, de golpe) -> INTERPOLA (durante la rampa, de lo que hay al de
 *        la tabla, con el mismo lambda que las patas). Arranca en SALTO: lo
 *        simple primero, y se mide si da golpe. Al aplicar la tabla el
 *        integrador lento del termino de posicion (Ti 20 s, +-3 gr) pasa a 0:
 *        el theta0 de la tabla es el punto de equilibrio ENTERO (la media del
 *        pitch ya incluye lo que el integrador estaba compensando). En
 *        INTERPOLA el integrador se suma a la base al empezar (sin escalon). Si
 *        la postura de llegada no tiene theta0 (o Kd) medido, ese no se toca.
 *  A4) EL PENDULO COLGADO (tecla 7, motores SIN par: REPOSO o ARMADO, patas
 *      enganchadas en una postura): graba 12 s del giroscopo gy (100 Hz, con la
 *      hora de cada muestra del BNO085) y cuenta los pasos por cero con
 *      histeresis de 0,05 rad/s; solo valen las medias oscilaciones cuyo pico
 *      pasa de 0,15 rad/s (la cola amortiguada no), y la primera de la tanda
 *      se descarta si sobran (puede llevar el empujon). T = 2 (t_ultimo -
 *      t_primero) / medias oscilaciones; omega0 = 2 pi / T; l = g / omega0^2
 *      (longitud equivalente: cota del centro de masas, no su altura). Sustituye
 *      al cronometro del movil (+-0,09 s por medida en la fase 14).
 *  A5) SEGUIMIENTO 'EQ ALT k' de cada cambio en equilibrio: a los 5 s del
 *      final de la rampa, una linea con |err| max (err = pitch - theta0, el de
 *      la ley) durante la rampa y despues, el asentamiento (ultima vez con
 *      |err| > 2 gr, contada desde el final de la rampa), el roll (al empezar,
 *      min/max, el cambio maximo y al final), u max, sat, dx max, el theta0
 *      base y el Kd antes y despues y el salto; CUMPLE = |err| <= 5 gr y
 *      asentado <= 2 s. Despues 'EQ ALT k QUIETO' a los 30 s: err rms / max,
 *      dx max / rms, roll medio, sat; CUMPLE = rms <= 1 gr y dx max <= 1,60 cm
 *      (el de la nominal, fase 17). La tecla = abre un QUIETO de 30 s sin
 *      cambio de postura (el equilibrio en cada postura). OJO: el criterio
 *      '|pitch| <= 5 gr' del encargo se aplica al ERROR: el pitch absoluto de
 *      pie es +7..+8 gr con el robot quieto.
 *  A6) La linea EQ n lleva la postura, lambda y la base de theta0; EQ ENTRA y
 *      EQ FIN el Kd en vigor (que ya no tiene por que ser un escalon de la
 *      escalera) y la postura. Nada se guarda en la NVS.
 *  A7) (tras el banco del 29/10/2026) La tabla arranca con lo MEDIDO: theta0
 *      BAJA +8,62 / NOMINAL +6,77 / ALTA +6,60 gr, Kd 2,76 / 3,00 / 3,00, y en
 *      INTERPOLA (SALTO dio golpe en los cambios con la BAJA). La toma e en
 *      equilibrio admite hasta 1,5 gr de desviacion (la ALTA vibra). Esto
 *      ultimo, sin probar en el banco.
 *  No se toca: Kp, Kv, la compensacion, Kx, el giro, Kxd, el periodo, la tasa
 *  de la IMU, la geometria, la calibracion ni los signos.
 *
 *  FASE 18 - EL GIRO: RUMBO MANDADO (28/10/2026)
 *  ---------------------------------------------------------------------------
 *  El programa de la fase 17 (`95e3675`) sigue recuperable con
 *  `git show 95e3675:src/main.cpp`. Sobre el punto de trabajo DECIDIDO
 *  28/10/2026 (alumno), que ahora es el de ARRANQUE (no hace falta X, K ni O):
 *  compensacion de friccion ENCENDIDA a 0,30 V, termino de posicion
 *  ENCENDIDO con Kx 0,40 gr/cm, Kxd apagado, Kp 27 / Kd 3,0 / Kv 0,30, IMU a
 *  100 Hz. No se toca nada de eso: solo cambia el u_giro.
 *  R1) DE DONDE SALE EL RUMBO (leido en este fichero, no supuesto): el yaw es
 *      el del informe SH2_ROTATION_VECTOR, que el BNO085 fusiona CON el
 *      magnetometro (el que va sin magnetometro es el GAME_ROTATION_VECTOR,
 *      que este programa no pide). O sea: no se integra solo del giroscopo;
 *      lo que hay que medir es si deriva y si los imanes de los motores lo
 *      tuercen. Para comparar, el programa integra ADEMAS gz (yaw_g, solo
 *      giroscopo) y lo imprime en la linea I con la precision que da el
 *      BNO085 al vector de rotacion (rv acc, gr, y su calidad 0-3).
 *  R2) LA SUJECION DE RUMBO DE LA FASE 14 NO LEIA LA IMU: llevaba a 0 la
 *      mitad de la diferencia de avance de las ruedas, a_d = (av1 - av2)/2.
 *      En el log 261028-133858 el yaw del vector de rotacion sigue a a_d con
 *      pendiente +0,323 (r2 0,99, 133 muestras de 1 s, residuo 0,66 gr rms):
 *      INFERENCIA, rumbo = +0,323 a_d, o sea via ~ 2 r / 0,323 = 0,25 m y
 *      FOC1 = rueda DERECHA (si FOC1 avanza mas, el robot gira a su
 *      izquierda, yaw +). Con eso las ganancias de hoy (1,0 V/rad de a_d y
 *      0,2 V/(rad/s)) equivalen a ~3,1 V/rad y ~0,6 V/(rad/s) de rumbo.
 *  R3) LA LEY DEL GIRO (sustituye a la de la fase 14):
 *        e_psi  = envolver180(psi - psi_ref)          [gr, CAMINO CORTO]
 *        u_giro = -SIGNO x (Kpsi x e_psi + Kr x gz)    [V]
 *        target_1 = s1 (u + u_giro),  target_2 = s2 (u - u_giro)
 *      psi_ref = envolver180(psi_entrada + desfase), desfase de las teclas
 *      0 / 3 / 4 / 5 / 6 = 0, +15 (izquierda), -15 (derecha), +45, -45 gr.
 *      Un escalon es la DIFERENCIA entre dos desfases: 30 gr = 4 y luego 3;
 *      90 gr = 6 y luego 5. El error va por el camino corto: un giro que
 *      cruza +-180 no da la vuelta larga. SIGNO = EQ_GIRO_SIGNO (+1 = u_giro
 *      positivo gira a la izquierda), de la inferencia R2: SE COMPRUEBA en el
 *      banco con la serie GIRO de Z/M (ruedas en el aire) y con la tecla u.
 *      Escaleras: Kpsi (C sube, V baja) y Kr (. sube, , baja); arrancan en
 *      3,0 y 0,6, lo equivalente a la sujecion de hoy (R2).
 *  R4) PRESUPUESTO: el equilibrio manda. |u| + |u_giro| <= techo: el u_giro
 *      se recorta a min(0,8 V, techo - |u|), asi u llega entero a las dos
 *      ruedas (antes se recortaba cada rueda por su lado y el recorte se
 *      comia parte de u). Se cuenta en cada pasada si el giro va en su tope
 *      de 0,8 V ('tope') o recortado por el presupuesto ('presu').
 *  R5) FUENTE DEL RUMBO (tecla I, solo fuera del equilibrio): vector de
 *      rotacion -> giroscopo integrado -> ruedas (+0,323 a_d, la inferencia
 *      de R2). La amortiguacion es siempre Kr x gz. CORREGIDO 29/10/2026: la
 *      de arranque pasa a ser el GIROSCOPO (log 261029-111158): quieto 10
 *      min, yaw_g deriva +0,018 gr/min (0,15 gr) y el yaw con magnetometro
 *      da un salto de 2,1 gr con calidad 0 (precision 64-109 gr); tras girar
 *      el robot 90 gr a mano, yaw_g marca +89,2 y el del magnetometro +108 y
 *      sigue moviendose solo otros ~39 gr en un minuto con el robot quieto
 *      (calidad 0 -> 3). No sirve para cerrar un lazo de rumbo.
 *  R6) CORTES: CORTE_GIRO (diferencia de ruedas) pasa de 360 a 720 gr
 *      (~116 gr de rumbo con R2): con 360 un giro mandado de +-45 + 10 % de
 *      sobrepaso se quedaba a ~20 gr del corte. NUEVO CORTE_RUMBO: con la
 *      sujecion encendida, |e_psi| mas de 30 gr por encima del minimo
 *      desde el ultimo cambio de referencia durante 200 ms (signo del giro
 *      al reves, o algo que lo engancha de lado).
 *  R7) SEGUIMIENTO 'EQ GIRO k' (cada cambio de referencia): a los 6 s una
 *      linea con la llegada a +-2 gr, el sobrepaso (gr y % del escalon), si
 *      cruzo +-180, el pitch rms, u max, sat, tope y presu (%) y dx max; a
 *      los 36 s 'EQ GIRO k SOSTENIDO' con |e_psi| max / rms / media de los
 *      30 s, pitch rms y dx max. Otra referencia en los 6 primeros segundos
 *      se rechaza; despues cierra el sostenido como INTERRUMPIDO.
 *  R8) Linea viva EQ n: rumbo psi / ref / e, u_giro [min max], tope, presu,
 *      Kpsi, Kr y el seguimiento en curso. EQ FIN: lo mismo de la sesion.
 *
 *  FASE 17 - LA FRICCION DE RETENCION Y EL ESTIMADOR DE VELOCIDAD (28/10/2026)
 *  ---------------------------------------------------------------------------
 *  El programa de la fase 16 (`7aead03`) sigue recuperable con
 *  `git show 7aead03:src/main.cpp`. El robot se queda dentro de 2,7 cm con un
 *  vaiven de ~3 s mucho menos amortiguado de lo que da el modelo (zeta medido
 *  ~0,1 frente a 0,7-0,9); esta fase busca de donde sale ese amortiguamiento
 *  perdido. Lo que cambia, y por que:
 *  G1) ENSAYO DE ARRANQUE (teclas Z y M, en LAZO y FUERA del equilibrio): sube
 *      la Uq de una rueda (FOC1 o FOC2, en el aire) o de las dos (en el suelo,
 *      con la mano encima) a escalones de 20 mV cada 250 ms desde 0 V, y apunta
 *      la tension a la que ARRANCA (la rueda ha girado 10 gr desde el principio
 *      de la rampa; 10 gr son mas de dos periodos del par de retencion
 *      magnetico de un 12N14P, 360/84 = 4,3 gr, asi que no es el rotor
 *      acomodandose). En cuanto arranca, baja a escalones de 20 mV y apunta la
 *      tension a la que se PARA (menos de 1 gr en la segunda mitad de un
 *      escalon): la diferencia es la histeresis (friccion estatica frente a la
 *      de rodar). Tres rampas por sentido, alternando + - + - + - (en el suelo
 *      el robot vuelve a donde estaba). Antes de cada rampa, 1 s a 0 V que mide
 *      el ruido de wrel en reposo (sirve para la zona muerta de G2). Lineas
 *      ARR INICIO, ARR k (una por rampa) y ARR FIN (resumen). Tope 1,5 V: si no
 *      arranca, la rampa acaba en NO ARRANCA. Cortes: 720 gr de recorrido desde
 *      el principio de la serie (los mismos 0,50 m del equilibrio, que aqui no
 *      corre), mas los de siempre (|w| > 20 rad/s 100 ms, I2C, pasada larga).
 *      El de error de posicion (40 gr) NO se mira en el motor del ensayo: va en
 *      modo par y su target son voltios. Mientras dura, todas las ordenes salvo
 *      ESPACIO se rechazan. ESPACIO lo corta.
 *      OJO, resolucion: el PWM tiene 500 cuentas por periodo (10 MHz / 20 kHz,
 *      esp_hal_bldc_3pwm.h) con V_alim declarada 12,6 V, asi que cada fase se
 *      mueve a saltos de ~25 mV: el escalon de 20 mV esta por debajo de la
 *      resolucion real (CALCULO, no medido). Las tensiones son las MANDADAS (las
 *      mismas unidades que la u de la ley); la aplicada es x Vbat / 12,6.
 *  G2) COMPENSACION DE LA FRICCION (tecla O si/no; 8 / 9 bajan / suben U_f
 *      20 mV): u_comp = U_f x signo(wrel), con zona muerta e histeresis (entra
 *      con |wrel| > 0,15 rad/s, sale con |wrel| < 0,075 rad/s), sumada a u
 *      ANTES del recorte y en las dos ruedas. Es un AVANCE, no un lazo: no toca
 *      Kv ni consume su cota. El signo es el de wrel (rueda respecto al CUERPO,
 *      con el filtro de 0,05 s de la libreria) y no el de ws: la friccion del
 *      motor frena el giro rotor-estator, y con la rueda parada ws = gy es casi
 *      solo la vibracion de las patas (DECIDIDO 28/10/2026, alumno). U_f arranca
 *      en 0,30 V (medida del Bloque 2, log 261028-160441) y la fija sola una serie ARR de LAS DOS completa (en el suelo):
 *      la media de las tensiones de PARADA, que es la friccion de rodar;
 *      compensar con la de ARRANQUE sobrecompensaria con la rueda en marcha. La
 *      compensacion arranca APAGADA. Zona muerta: 0,15 rad/s es el 12 % del pico
 *      de velocidad del vaiven (2,5 cm a 3,05 s = 1,3 rad/s de rueda) y unas 5
 *      veces el salto de una cuenta del AS5600 despues del filtro (CALCULO); el
 *      ensayo ARR imprime el ruido medido en reposo para comprobarlo.
 *  G3) ESTIMADOR DE VELOCIDAD (tecla W): el wrel del termino Kv x ws (y del
 *      theta0 automatico) pasa de la velocidad de la libreria (filtro de
 *      0,05 s: ~6 gr de fase a 3 s) a dx/dt sobre 10 pasadas (~36 ms: ~2 gr de
 *      fase, 0,043 rad/s de resolucion). OJO: el filtro de 0,4 s NO esta en la
 *      ley en vigor, solo lo usa Kxd, que esta apagado. Se espera que no cambie
 *      nada; se mide para cerrar la hipotesis (DECIDIDO 28/10/2026, alumno).
 *      Arranca en la libreria. La compensacion G2 usa SIEMPRE la de la libreria,
 *      para que G2 y G3 sean dos variables separadas.
 *  G4) x SUMA EL GIRO DEL CUERPO: x = r [1/2 (s1 av1 + s2 av2) + (pitch -
 *      pitch al entrar)], 0,7 mm por grado. Siempre puesto en esta fase.
 *  Todas las lineas EQ (ENTRA, n, FIN, POS y T INICIO) dicen la
 *  configuracion: "comp on/off Uf .. V" y "vel lib/10p". No se toca el periodo,
 *  la tasa de la IMU (100 Hz), la geometria, las patas, la calibracion, los
 *  signos ni Kxd (sigue apagado de arranque). El giro y la altura no entran.
 *  Nada se guarda en la NVS.
 *
 *  FASE 16 - QUEDARSE QUIETO: EL LAZO DE POSICION (28/10/2026)
 *  ---------------------------------------------------------------------------
 *  El programa de la fase 15 (`0cdf950`, monitor `5d5de67`) sigue
 *  recuperable con `git show 5d5de67:src/main.cpp`. Lo que cambia, y por que:
 *  P1) LA POSICION x DEL ROBOT, en cm, sacada de los encoders:
 *        x = r x 1/2 (s1 av1 + s2 av2),  r = 0,040 m (rueda de 80 mm con
 *        neumatico, medida por el alumno el 26/10/2026), av = avance de cada
 *        rueda desde la entrada (rad, ya con su signo s_i "adelante").
 *      x = 0 al entrar (q). Es una POSICION MUERTA: giro de las ruedas
 *      integrado, sin referencia externa; un patinazo la falsea y no se
 *      entera. Tampoco suma el giro del cuerpo (r x d(pitch): 0,7 mm por
 *      grado). "Quieto" quiere decir quieto respecto a donde empezo la
 *      tirada, no una posicion absoluta. Sale en EQ n, EQ ENTRA y EQ FIN.
 *  P2) TERMINO DE POSICION EXPLICITO (tecla X lo enciende / apaga):
 *        theta0 = theta0_base - signo x [ Kx (x - x_ref) + Kxd v ]
 *      v = r x wrel (cm/s, la derivada de la misma x). theta0_base = el
 *      theta0 en vigor al encender el termino (o al entrar con q), x_ref =
 *      la x en ese momento (0 al entrar). theta0 no se aleja mas de 8 gr de
 *      theta0_base (tope). Mientras esta encendido, el THETA0 AUTOMATICO
 *      (fase 14) NO CORRE: una cosa cada vez, y X alterna entre los dos para
 *      compararlos. Al apagarlo (o al salir), theta0 vuelve a theta0_base.
 *      POR QUE: el theta0 automatico (theta0 -= K_trim ws dt) ya es un termino
 *      de posicion (integrar ws es contar giro de rueda), pero sin referencia
 *      que se pueda fijar, sin amortiguamiento propio y con tope de 5 gr: el
 *      robot rueda y se mece con un vaiven de ~7 s entre -9 y +5 cm (fase
 *      14). Aqui la posicion se mide, la referencia se fija y se puede mover.
 *      SIGNO: el mismo que el theta0 automatico (signo +1): si el robot esta
 *      por delante de x_ref, theta0 baja, el error sube y la ley empuja las
 *      ruedas adelante para echar el cuerpo atras y volver. NO SE SUPONE: se
 *      comprueba en el banco con Kx pequeno (tecla S lo invierte, solo fuera
 *      del equilibrio).
 *      Kx en gr de theta0 por cm (teclas K sube / J baja; arranca en 0,02 =
 *      el 20 % del theta0 automatico, que equivale a 0,4 gr / rad de rueda =
 *      0,1 gr/cm). Kxd = factor x 2 raiz(Kx / g) en unidades SI (tecla B:
 *      factor 1 -> 0 -> 0,5 -> 1): es la regla "Kxd = 2 raiz(Kx)" del
 *      encargo escrita con sus unidades (amortiguamiento critico de
 *      x'' = -g Kx x - g Kxd x', modelo de masa puntual: INFERENCIA, no
 *      medida). Ojo, Kxd entra en la u como Kp x Kxd x r x wrel, o sea como
 *      un Kv mas sobre la rueda: la linea de ganancias lo dice en V/(rad/s).
 *  P3) TECLAS R (x_ref = aqui) y E (escalon: x_ref = x + 5 cm), y el
 *      SEGUIMIENTO de la posicion: tras un escalon E o un pulso T, la linea
 *      'EQ POS k' dice cuando llega a 1 cm, el sobrepaso, cuanto se aleja
 *      despues (escalon: 10 s tras llegar; pulso: 10 s desde el pulso) y si
 *      cumple los criterios de la fase 16.
 *  No se toca: el lazo de pitch (Kp 27 / Kd 3,0 / Kv 0,30 de arranque), la
 *  tasa de la IMU (100 Hz, DECIDIDO 28/10/2026), el periodo de 3 ms, la
 *  geometria, las patas, la calibracion ni los signos. Los cortes siguen
 *  todos (recorrido 720 gr = 0,50 m, caida 20 gr, techo 2,8 V). El programa
 *  ARRANCA COMO EL DE LA FASE 15 (termino de posicion APAGADO, theta0
 *  automatico 0,4): sin pulsar X no cambia nada. Nada se guarda en la NVS.
 *
 *  FASE 15 - EL REBOTE: PRIMERO EL RETARDO (28/10/2026)
 *  ---------------------------------------------------------------------------
 *  El programa de la fase 14 (`c1f06b5`) sigue recuperable con
 *  `git show c1f06b5:src/main.cpp`. Lo que cambia, y por que:
 *  F1) TASA DE LA IMU EN MARCHA (tecla H, fuera del equilibrio): 100 -> 200
 *      -> 400 -> 100 Hz, el vector de rotacion Y el giroscopo a la vez (el
 *      datasheet del BNO08X, Fig. 6-16, da 400 Hz de maximo a los dos). Se
 *      arranca en 100 Hz, como hasta ahora. La reconfiguracion la hace la
 *      PROPIA tarea de la IMU (el SH-2 no es reentrante). Nada en la NVS.
 *  F2) LA MEDIDA DEL RETARDO, CORREGIDA Y COMPLETADA:
 *      - 'lat max' (linea B) medio el maximo DESDE EL ARRANQUE y no se ponia
 *        nunca a cero: los 19 179 us del 28/10 salen ya en 'B n 1' y no cambian
 *        en toda la tirada (artefacto del primer vaciado). Ahora es el maximo
 *        de CADA VENTANA de 1 s, y solo cuenta flancos nuevos (ni el primer
 *        vaciado ni el de los 1 s sin flanco). Sigue midiendo lo mismo: del
 *        flanco de H_INTN a que la tarea de la IMU empieza a vaciar.
 *      - 'bno lat' (linea B, nuevo): lo que tarda el PROPIO BNO085 desde que
 *        toma la muestra hasta que avisa por H_INTN (la fusion interna). Lo
 *        dice cada informe (campo delay del SH-2: sh2.c:725-727 calcula
 *        timestamp_uS = hora del aviso + delay_uS, asi que hora del aviso -
 *        hora de la muestra = -delay_uS). Se imprime min y max para que el
 *        banco confirme el signo (tiene que salir positivo, unos ms).
 *      - 'muestra max' (lineas EQ n y EQ FIN, nuevo): edad de la MUESTRA
 *        cuando la ley la usa = ahora - hora de la muestra (la del BNO085), la
 *        mas vieja de las dos (pitch y gy). Esta SI lo incluye todo: fusion,
 *        aviso, despertar, SPI, decodificar y la espera hasta la pasada.
 *        'imu edad max' se queda como estaba (desde que se decodifica).
 *  F3) PULSO DE PAR REPETIBLE (tecla T en equilibrio; tecla U elige la
 *      amplitud 0,5 / 1,0 / 1,5 / 2,0 V, arranca en 0,5): suma +A voltios a
 *      la u de las dos ruedas durante 150 ms y graba el error 4 s. Al acabar,
 *      una linea 'EQ T k' con el pico A, el rebote B al otro lado, B/A, el
 *      tiempo de vuelta a 1 gr y los cruces. Motivo: los empujones a mano no
 *      se repiten; el rebote se mide asi siempre con la misma entrada. Por que
 *      esos numeros, en las constantes EQ_PULSO_*.
 *  F4) ESCALERA DE Kd ALARGADA: ... 3,0 -> 4,0 -> 5,0 -> 6,0 (se arranca en
 *      3,0, como hasta ahora). Solo se usa si la tasa no baja el rebote.
 *  Las lineas EQ ENTRA, EQ n y EQ FIN llevan ademas la tasa en vigor ('imu N
 *  Hz'), para que cada tirada diga con que configuracion se hizo. No se toca:
 *  el periodo de 3 ms, la geometria, las patas, el modo angulo (P 0,15), la
 *  calibracion ni los signos.
 *
 *  FASE 14 - MODO EQUILIBRIO
 *  ---------------------------------------------------------------------------
 *  El diseno (que se implementa y POR QUE) esta en
 *  `_NOTAS_ASISTENTE/26_DISEÑO_EQUILIBRIO.md` (en adelante «26»). El
 *  programa anterior (fase 13, sin equilibrio) sigue
 *  recuperable con `git show a5faa50:src/main.cpp`.
 *
 *  ARQUITECTURA (26 par. 1): en equilibrio cada motor pasa a
 *  MotionControlType::torque con TorqueControlType::voltage. Este programa NO
 *  da phase_resistance al motor (BLDCMotor(PARES_POLOS)), y en ese caso la
 *  libreria hace (managed_components/espressif__arduino-foc/src/BLDCMotor.cpp,
 *  lineas 402-406, leidas el 26/10/2026):
 *      case MotionControlType::torque:
 *        if(torque_controller == TorqueControlType::voltage){
 *          if(!_isset(phase_resistance))  voltage.q = target;
 *          else  voltage.q =  target*phase_resistance + voltage_bemf;
 *          voltage.q = _constrain(voltage.q, -voltage_limit, voltage_limit);
 *  o sea: Uq = target (en voltios), recortado a +-voltage_limit. Uq es la
 *  tension que el FOC pone "empujando" al rotor (la que da par); la ley la
 *  calcula y la escribe en target. El modo angulo (P 0,15 a 3 ms, DECIDIDO
 *  13/10/2026) NO se toca y sigue siendo el de las demas pruebas.
 *
 *  LA LEY (dentro de la tarea del lazo, cada 3 ms, solo con g_eq = 1). Signos
 *  del convenio MEDIDO de la IMU (R2 mas abajo): pitch + = morro abajo, gy +
 *  mientras el morro baja.
 *      e    = (pitch - theta0)                       [rad]
 *      wrel = 1/2 (s1 w1 + s2 w2)                    [rad/s, ruedas respecto al cuerpo, + = adelante]
 *      ws   = wrel + gy                              [rad/s, rueda respecto al SUELO]
 *      u    = Kp e + Kd gy + Kv ws                   [V, + = empujar adelante]
 *      u    recortado a +-techo (rampa 0 -> 2,8 V en 500 ms al entrar)
 *      target_i = s_i (u +- u_giro), con u_giro = 0 (reservado para el giro)
 *  theta0 = punto de equilibrio (tecla e); s_i = signo "adelante" de cada
 *  rueda (tecla r, MEDIDO rodando el robot a mano; no se supone). Kv lleva el
 *  MISMO signo que Kp: para frenar, el robot tiene que inclinarse atras, y
 *  para eso las ruedas aceleran primero adelante. Sin integrador ni termino
 *  de posicion (26 par. 3). Ganancias en escaleras, nada en la NVS (26 par. 4).
 *  La IMU NO se lee dentro del lazo: la tarea de la IMU deja una "foto" con
 *  su hora y el lazo solo la copia (26 par. 2).
 *
 *  SEGURIDAD EN EQUILIBRIO (26 par. 5): cortes por caida (|pitch - theta0| >
 *  20 gr 20 ms seguidos, o |roll| > 30 gr), IMU vieja (> 50 ms), saturacion
 *  (300 ms seguidos), recorrido (> 720 gr de una rueda) y giro (> 180 gr de
 *  diferencia). ESPACIO pone a 0 los EN de los drivers DESDE LA TAREA DE
 *  TECLADO, sin esperar al lazo, y un perro guardian (tarea propia, cada
 *  10 ms) hace lo mismo si el lazo lleva 50 ms sin dar una pasada. El corte
 *  por error de posicion (modo angulo) baja de 180 a 40 grados.
 *
 *  TECLAS NUEVAS: r signos de las ruedas (ARMADO, rodar 10 cm adelante en
 *  3 s) | e theta0 (1 s quieto en el punto en que no pesa) | q entrar / salir
 *  del equilibrio | f/F Kp sube/baja | d/D Kd sube/baja | y/Y Kv sube/baja.
 *  Orden de habilitacion: i -> s -> g -> e -> q. DESDE EL COMMIT 2 los signos
 *  de las ruedas van fijos en EQ_SIGNO_INICIAL (medidos tres veces con r, ver
 *  la constante): r ya no hace falta en cada arranque y queda como
 *  comprobacion (en ARMADO, antes de g); su linea dice si coincide.
 *  27/10/2026 (banco del Bloque 2): THETA0 AUTOMATICO (tecla A, 0,4 al
 *  encender) y SUJECION DE RUMBO (tecla G, encendida). Motivo y numeros en
 *  las constantes EQ_TRIM y EQ_GIRO_*: el pitch ya se sujetaba pero el robot
 *  se iba rodando (theta0 de la e nunca exacto) y giraba sobre si mismo.
 *  CORTE_GIRO pasa de 180 a 360 gr.
 *  Lineas nuevas: EQ r, EQ e, EQ ENTRA, EQ n (cada 100 ms), EQ FIN, EQ
 *  ganancias, CORTE perro guardian. Filtro: grep -E "EQ |CORTE|LAZO".
 *
 *  ===== Lo que sigue es la cabecera de la fase 13, sin cambios de fondo =====
 *
 *  ESTE FICHERO SUSTITUYE AL PROGRAMA DE LA FASE 12 (`a35dfb4`, que sigue
 *  recuperable con `git show a35dfb4:src/main.cpp`). Las cifras de las fases
 *  3-12 las produjeron los programas de esas fases, no este.
 *
 *  QUE CAMBIA RESPECTO A LA FASE 12 (y por que) - todo lo demas es igual
 *  ---------------------------------------------------------------------------
 *  R1) GEOMETRIA REAL DE LAS PATAS (DECIDIDO 26/10/2026 (alumno), barrido del
 *      robot montado, `_NOTAS_ASISTENTE/23_INFORME_BARRIDO_PATAS.md`). Un solo
 *      convenio: theta del femur del CAD (desde la horizontal hacia el lado de
 *      la biela, NEGATIVO hacia abajo; mas negativo = extender), anclado en el
 *      par medido 1500 us = -55 grados (brazo puesto con el eje en el neutro,
 *      24/10/2026) y con las pendientes de la fase 8 (10,21 us/grado en S1 y
 *      10,14 en S2). OJO: NO se usan las ordenadas del ajuste de la fase 8
 *      (1488,8 y 1494,5): mezclarlas con el ancla ya costo 1 grado.
 *        S1 = pata L (pIZQ, GPIO47): 1265 ... 1582 us; subir us EXTIENDE.
 *        S2 = pata R (pDER, GPIO48): 1408 ... 1733 us; subir us RECOGE.
 *        Nominal = punto medio: 1424 us (L, theta ~ -47,5) y 1571 us (R, ~ -48,0).
 *      Recorrido 31,0 / 32,0 grados -> trabajo +-15,5 / +-16,0 alrededor de la
 *      nominal. Los topes de +-20 grados y la nominal -52 de la fase 8 DEJAN DE
 *      EXISTIR aqui. Ningun pulso sale fuera de [min, max] de su pata (lo
 *      garantiza servo_us_limitado(), por donde pasa todo pulso). Enganchar
 *      ('s') lleva cada pata a SU nominal. El barrido lento 'v' va de limite a
 *      limite y solo con el lazo abierto; el rapido 'w' se ha retirado.
 *  R2) IMU GIRADA RESPECTO AL ROBOT, corregida EN EL CODIGO (decision del
 *      alumno: sin tocar el sensor), detras de IMU_GIRO_MONTAJE_GRADOS. El
 *      registro del CAD (3D/Registro_CAD_pata_v7.md, par. 5) decia 180 grados
 *      (flecha X hacia atras: pitch = -pitch, roll = -roll, giroscopos X e Y
 *      con el signo cambiado, yaw + 180); la prueba de signos del banco
 *      (26/10/2026, dos veces) da -90: delante = -Y del sensor, izquierda =
 *      +X. La correccion es la general (cuaternion girado alrededor de Z), y
 *      con 180 reproduce exactamente la de antes. Convenio de signos que
 *      fija este programa (ejes del robot x delante, y izquierda, z arriba,
 *      regla de la mano derecha, el de ROS REP-103):
 *        MORRO HACIA ABAJO     -> pitch POSITIVO y, mientras baja, gy POSITIVO
 *        LADEADO A LA IZQUIERDA -> roll NEGATIVO y, mientras se ladea, gx NEGATIVO
 *      Se activa el informe del giroscopo calibrado (100 Hz) ademas del vector
 *      de rotacion. La tecla 'u' es la prueba de signos (ver TECLADO).
 *  R3) CALIBRACION DE initFOC() EN EL ROBOT: 'c' repite la busqueda de la
 *      fase 10 en los DOS motores (sentido + cero electrico, el motor se mueve
 *      solo ~1/11 de vuelta: RUEDAS EN EL AIRE), imprime lo medido junto a lo
 *      que hay en la NVS y la diferencia. 'k' graba en la NVS LO RECIEN MEDIDO
 *      (y lo relee); 'n' sigue grabando los valores de la fase 10.
 *  R4) CIFRAS DE LA SUSTENTACION en una linea M nueva (cada segundo, solo con
 *      el lazo cerrado), por motor: posicion del eje respecto a donde estaba
 *      al pulsar g (media [min max] de la ventana de 1 s) y |Uq| media y
 *      maxima de la ventana, con el periodo y la P en vigor. Y una linea I
 *      (cada segundo): los tres angulos y las tres velocidades de la IMU ya
 *      corregidos, con el pitch minimo y maximo de la ventana.
 *  R5) ESPACIO quita el par de los MOTORES y para cualquier barrido, pero deja
 *      los SERVOS SUJETOS donde estan: con el robot de pie, soltar las patas lo
 *      deja caer sobre ellas, y el par que hay que poder quitar de golpe es el
 *      de las ruedas. Las patas se sueltan con 's', solo con el lazo abierto.
 *      Con el lazo cerrado tampoco se aceptan 's' ni 'v'. El ensayo 'b' ya no
 *      barre los servos.
 *
 *  LO QUE VIENE DE LA FASE 12 (cabecera original, sin cambios de fondo)
 *  ---------------------------------------------------------------------------
 *  ESTE FICHERO SUSTITUYE AL ENSAYO DE LA FASE 11 (integracion completa), que
 *  sigue recuperable con `git show 825868a:src/main.cpp` (es el mismo codigo
 *  que corrio en el banco el 12/10/2026, `d9aa9dc`, con dos mensajes
 *  corregidos). Los de las fases anteriores: fase 10 `3c33d48`, fase 9
 *  `ea0d845`, fase 8 `73b74b4`, fase 7 `40b0763` (a 3 MHz: `1afcb20`), fase 6
 *  `2c40776`, fase 5 `feb9113` / `88a1623`, fase 4 `bd0dfb3`, fase 3
 *  `7e9f231`. Las cifras de esas fases las produjeron ESOS programas.
 *
 *  QUE CAMBIA RESPECTO A LA FASE 11 (y por que) - todo lo demas es igual
 *  ---------------------------------------------------------------------------
 *  1) DATOS DE PRODUCCION EN NVS (criterio 5 del plan). El cero electrico y el
 *     sentido de cada motor (medidos en la fase 10) ya NO son una constante
 *     que use el arranque: la tecla 'n' los graba UNA vez en la NVS (la zona
 *     de la flash que guarda datos entre apagados, particion "nvs" de la
 *     tabla por defecto) con un numero de version y un CRC32; en cada
 *     arranque el programa los LEE, comprueba el CRC, la version y que los
 *     valores tengan sentido, y los imprime. 'g' (arranque de produccion)
 *     usa LO LEIDO; si la NVS esta vacia o los datos no valen, 'g' SE NIEGA.
 *     Asi se demuestra que lo que arranca el motor sin calibrar es lo que se
 *     recupero de la flash. 'N' borra solo esos datos (para repetir la
 *     prueba). Las constantes medidas solo aparecen en grabar_nvs_produccion().
 *  2) CONTADOR DE ARRANQUES Y TESTIGO DEL ULTIMO APAGADO (criterio 3). En la
 *     NVS se guarda tambien cuantas veces ha arrancado la placa y una marca
 *     "en_marcha" que se pone a 1 justo ANTES de habilitar los motores ('g')
 *     y a 0 justo DESPUES de deshabilitarlos (ESPACIO, corte, fin de ensayo).
 *     Si se quita la bateria con el lazo cerrado, la marca se queda en 1 y el
 *     arranque siguiente lo dice: "ultimo apagado: CON EL LAZO CERRADO". La
 *     flash SOLO se escribe con los motores DESHABILITADOS: escribirla para
 *     la cache de los dos nucleos unos milisegundos, y con el lazo en marcha
 *     eso seria una pasada larga.
 *  3) ENSAYO DE MOTOR BLOQUEADO (criterio 1): teclas '1' (FOC1) y '2' (FOC2),
 *     solo con el lazo cerrado. Antes de nada fija los DOS motores al escalon
 *     continuo, Uq max = 2,8 V: el SimpleFOC Mini NO limita corriente, y lo
 *     unico que la limita es la tension que se deja aplicar; con la R de fase
 *     medida (2,8 ohm) eso son ~1,0 A por fase = I_cont (con el bobinado
 *     caliente la R sube y la corriente BAJA: el limite falla hacia el lado
 *     seguro). Luego manda ese motor a +90 grados con el eje SUJETO: el lazo
 *     de posicion satura y Uq se queda en el techo. A los 3 s exactos (criterio
 *     del plan) el objetivo vuelve a donde estaba el eje y el motor queda
 *     sujetando sin par. Cada 250 ms imprime una linea BLOQUEO con la Uq, lo
 *     que se ha movido el eje y la corriente CALCULADA (fase y bateria); el
 *     multimetro en serie con el positivo del driver da la MEDIDA.
 *  4) PANICO DE PRUEBA (criterio 4, SUSTITUIDO por decision del alumno el
 *     13/10/2026: no se activa el core dump en flash). 'P' dos veces (entre
 *     0,2 y 3 s), solo con los motores deshabilitados: el programa escribe a
 *     proposito en la direccion 0 desde panico_de_prueba() y la CPU salta con
 *     una excepcion. El manejador de panico de ESP-IDF imprime el "Guru
 *     Meditation Error", los registros y el backtrace por la consola del USB
 *     nativo (panic.c lo saca tambien por la consola secundaria), el filtro
 *     esp32_exception_decoder del monitor lo traduce a funcion:fichero:linea, y
 *     tras el reinicio cada linea dice `reset 4 (PANIC)`.
 *  5) SIN BARRIDOS DEL BUS I2C (lo aprendido en la fase 11, [DATO PENDIENTE]
 *     n. 10 cerrado): el barrido del bus de ENC2 inventa direcciones (cada una
 *     con NACK) y algunas bloquean el bus 200 ms y cuestan una lectura del
 *     encoder. Se han quitado el barrido al armar, el del final del ensayo y la
 *     tecla 'k'. El vigilante solo prueba 0x36 (los encoders), y su campo dice
 *     ahora tambien en cuantas tandas: `vig 0x36 a/b de N`.
 *  6) Dos defectos de formato de la fase 11, corregidos: el campo `bat` de la
 *     linea B ya imprime la tension (antes iba vacio si la lectura era buena),
 *     y el filtro de teclas descarta la AUTORREPETICION (el mismo byte otra vez
 *     antes de 60 ms; en la fase 10 una tecla mantenida dio 41 MARCAS en 1,7 s,
 *     una cada ~41 ms). Pulsar dos veces la misma tecla a mano tarda mas.
 *
 *  LO QUE NO HACE (y queda escrito en el plan)
 *  ---------------------------------------------------------------------------
 *   - NO hay corte por bateria baja: el criterio de los 9,6 V se DESCARTO el
 *     13/10/2026 (decision del alumno, no hay fuente para llegar ahi). Queda el
 *     aviso a 10,5 V de la fase 11, que solo imprime.
 *   - NO hay core dump en flash (criterio 4 sustituido, ver arriba).
 *   - El periodo y la P NO se guardan en la NVS: son constantes del programa.
 *     Desde el 13/10/2026 el programa ARRANCA con el lazo a 3 ms (decision de
 *     la fase 11) y la P del PID de velocidad a 0,15 (decision del alumno en
 *     la fase 12: a 3 ms, con P 0,9 / 0,6 los dos motores oscilan tras un paso
 *     de +20 grados; con 0,15 llegan y se quedan). 't' y 'p'/'o' siguen
 *     cambiandolos en caliente, pero cada encendido vuelve a 3 ms y P 0,15.
 *
 *  LO QUE LLEGA YA MEDIDO Y NO SE VUELVE A DERIVAR
 *  ---------------------------------------------------------------------------
 *   - initFOC() de produccion: FOC1 (2,1936 rad, CCW), FOC2 (1,1167 rad, CCW)
 *     (fase 10). Validos CON EL IMAN Y LA CARCASA COMO ESTAN MONTADOS.
 *   - R de fase 2,8 ohm (5,6 ohm fase-fase / 2, medido el 23/09/2026,
 *     [DATO PENDIENTE] n. 5; 5,4 y 5,6 ohm fase-fase otra vez en la fase 9).
 *   - Pines (continuidad del 06/10/2026): FOC1 IN1/IN2/IN3 = 7/6/5, EN 4,
 *     MCPWM 0, ENC1; FOC2 = 18/17/16, EN 15, MCPWM 1, ENC2. ENC1 = I2C_NUM_0
 *     (SCL 41, SDA 42); ENC2 = I2C_NUM_1 (SCL 39, SDA 40).
 *   - Configuracion: tick 1000 Hz, SPI de la IMU 3 MHz, voltage_power_supply
 *     12,6 V, limite del driver 8,4 V (= 2 x 4,2), escalera 2,0/2,8/4,2 V, y el
 *     lazo a 3 ms (fase 11) pulsando 't' dos veces.
 *   - Servos: la recta de la fase 8 (S1 us = 1488,8 + 10,21*theta, S2 us =
 *     1494,5 + 10,14*theta, servo suelto) YA NO SE USA: en el robot, R1.
 *   - Divisor de bateria: ratio 4,0215.
 *
 *  TRAMPAS QUE ESTE PROGRAMA YA TIENE EN CUENTA (todas leidas en el codigo)
 *  ---------------------------------------------------------------------------
 *   a) `motor.init()` HABILITA EL DRIVER por su cuenta (BLDCMotor.cpp:64-99):
 *      no se llama al armar sino al cerrar el lazo.
 *   b) `initFOC(cero, sentido)` con los dos valores puestos no busca nada.
 *      OJO CON LA PRUEBA: `MOT: Align sensor.` SIEMPRE sale (es la entrada de
 *      alignSensor()); lo que NO puede salir es `MOT: sensor_direction==...`,
 *      `MOT: PP check:` ni `MOT: Zero elec. angle:`, ni moverse el eje.
 *   c) `motor.init()` iguala PID_velocity.limit a voltage_limit UNA vez: cada
 *      cambio de escalon toca LOS DOS (fijar_uq_max()).
 *   d) UNA LECTURA I2C PUEDE BLOQUEAR HASTA 200 ms (CONFIG_I2C_MS_TO_WAIT):
 *      corte por PASADA LARGA (> 20 ms) y por 5 lecturas fallidas seguidas.
 *   e) La clase AS5600 devuelve -1 si falla la lectura: AS5600Seguro devuelve
 *      el ultimo angulo bueno, cuenta el fallo y mide lo que dura la lectura.
 *   f) Servos en LEDC_TIMER_2, canales 2 y 3 (el 0 es del puerto FOC).
 *   g) La IMU necesita la ventana del reset por NRST para la primera escritura:
 *      los ~3 SHTP_BAD_SN del arranque son de ese reset.
 *   h) El LED RGB de la DevKitM-1 cuelga del GPIO48 (S2).
 *   i) El eco del PC al abrir el puerto entra como teclas: filtro de los
 *      primeros 3 s, de rafagas de mas de 2 bytes en 10 ms y (nuevo) de la
 *      autorrepeticion.
 *   j) El monitor del USB nativo se engancha ~0,6 s despues del arranque: el
 *      motivo del reset, el periodo, el contador de arranques y el estado de
 *      la NVS van en CADA linea, no solo en el bloque de arranque.
 *   k) (nuevo) En un panico el manejador de ESP-IDF para las CPU, pero los
 *      PERIFERICOS siguen: el MCPWM seguiria sacando la ultima Uq con la EN
 *      arriba hasta el reinicio. Por eso el panico de prueba solo se acepta
 *      con los motores deshabilitados (eleccion del procedimiento).
 *
 *  TENSIONES Y LIMITES
 *  ---------------------------------------------------------------------------
 *   - driver.voltage_power_supply = 12,6 V: la tension real nunca supera la
 *     ordenada (con la bateria a V_bat sale V_bat/12,6 de lo ordenado).
 *   - driver.voltage_limit = 8,4 V = 2 x 4,2: senoidal sin recorte hasta 4,2 V.
 *   - Limite de Uq: 2,0 / 2,8 / 4,2 V. 2,8 V = 1,0 A continuos (R_fase 2,8 ohm);
 *     4,2 V = 1,5 A de pico y SOLO 10 s. El bloqueo usa SIEMPRE 2,8 V.
 *
 *  GANANCIAS: PUNTO DE PARTIDA (test oficial del componente), NO DATO DEL MOTOR
 *  ---------------------------------------------------------------------------
 *   PID_velocity P 0,9 / I 2,2, Tf 0,05 s; P_angle P 15,5 / D 0,05;
 *   velocity_limit 10 rad/s (pensadas para un lazo a 1 kHz). A 3 ms la P de
 *   ARRANQUE es 0,15, el escalon mas bajo (ver arriba): no es una sintonia,
 *   es la primera P de la escalera con la que el paso de +20 grados no oscila
 *   en el banco, con las ruedas libres. 'o' sube la P por escalones y 'p' la
 *   baja.
 *
 *  SEGURIDAD (lo que hace el programa; lo que hace el alumno va en el plan)
 *  ---------------------------------------------------------------------------
 *   - REPOSO al arrancar: EN1 (GPIO4) y EN2 (GPIO15) no se tocan.
 *   - CORTE AUTOMATICO (umbrales = eleccion del procedimiento): error de
 *     posicion > 40 grados (fase 14; 180 solo durante el bloqueo, y nada en
 *     equilibrio), |w| > 20 rad/s 100 ms, 5 lecturas I2C fallidas
 *     seguidas, pasada de mas de 20 ms. Deshabilita los DOS motores.
 *     El corte quita el PAR, NO la tension: si algo huele, QUITAR LA BATERIA.
 *   - El bloqueo dura 3 s y lo termina el programa; ESPACIO lo para antes.
 *   - El lazo NO imprime NUNCA: ordenes por una cola, avisos por otra.
 *
 *  TECLADO (en `pio device monitor`)
 *  ---------------------------------------------------------------------------
 *     i        ARMAR: inicia los dos drivers (DESHABILITADOS) y los encoders
 *     c        (robot) CALIBRAR initFOC() en los DOS motores (se mueven solos;
 *              RUEDAS EN EL AIRE); no graba nada
 *     k        (robot) grabar en la NVS lo que acaba de medir 'c' (motores parados)
 *     n        grabar en la NVS el cero y el sentido de la fase 10 (motores parados)
 *     N        borrar de la NVS esos datos (motores parados)
 *     g        ARRANQUE DE PRODUCCION con lo LEIDO de la NVS + LAZO
 *     a        objetivo: 0 / +20 grados
 *     +/-      escalon del limite de Uq (2,0 / 2,8 / 4,2 V; 4,2 = pico 10 s)
 *     t        periodo del lazo: 3 -> 5 -> 1 -> 2 -> 3 ms (arranca en 3 ms)
 *     b        ENSAYO DE 10 MINUTOS (los dos motores; los servos NO barren)
 *     1 / 2    ENSAYO DE MOTOR BLOQUEADO de FOC1 / FOC2 (3 s, Uq 2,8 V)
 *     s        (robot) patas: engancharlas en SU nominal / soltarlas (lazo abierto)
 *     v        (robot) patas: barrido lento de limite a limite (lazo abierto)
 *     u        (robot) PRUEBA DE SIGNOS DE LA IMU: 3 s de captura y UNA linea
 *     x        (robot) PRUEBA DEL ENCODER: cada rueda da una vuelta en lazo
 *              abierto y se mide cada 1/11 de vuelta (RUEDAS EN EL AIRE)
 *     z        vigilante I2C (0x36) ON/OFF
 *     r        (fase 14) SIGNOS DE LAS RUEDAS: en ARMADO, rodar 10 cm adelante en 3 s
 *     e        (fase 14) THETA0: 1 s quieto en el punto de equilibrio
 *     q        (fase 14) ENTRAR / SALIR del modo equilibrio
 *     f / F    (fase 14) Kp sube / baja      d / D  Kd sube / baja
 *     y / Y    (fase 14) Kv sube / baja
 *     m        MARCA numerada (se apunta junto a ella la lectura del multimetro)
 *     j        resumen
 *     P P      PANICO DE PRUEBA (dos veces entre 0,2 y 3 s; motores parados)
 *     espacio  PARAR: motores deshabilitados y barridos parados; las PATAS
 *              SIGUEN SUJETAS (R5)
 *     h / ?    ayuda
 *
 *  Lo que NO toca: el pin 3V3, el ajuste de los bucks, el sdkconfig, la tabla
 *  de particiones ni ningun componente.
 */

#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"           /* (fase 20) RTC_NOINIT_ATTR: guardian de reinicios */
#include "esp_chip_info.h"
#include "esp_heap_caps.h"      /* (fase 20) heap interno minimo en la linea C */
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_crc.h"        /* esp_rom_crc32_le: CRC de los datos de la NVS */
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "i2c_bus.h"            /* i2c_bus_create: handle del bus para el vigilante */
#include "nvs.h"
#include "nvs_flash.h"

#include "esp_simplefoc.h"      /* BLDCMotor, BLDCDriver3PWM, AS5600, Print */

extern "C" {
#include "bno08x_hal_spi.h"     /* hal SPI del BNO085 (fase 7) */
#include "sh2.h"
#include "sh2_err.h"
#include "sh2_SensorValue.h"
#include "mando_bp32.h"         /* (fase 20) mando de Xbox por BLE (Bluepad32) */
#include "shtp.h"               /* SHTP_BAD_SN (6): evento de transporte */
}

/* Con menos de 1000 Hz, delay() del puerto redondea a 0 y las esperas de la
 * libreria no esperan (fases 9 y 10). Mejor que no compile a que mienta. */
static_assert(configTICK_RATE_HZ >= 1000,
              "fase 12: CONFIG_FREERTOS_HZ tiene que ser 1000 (sdkconfig, commit f2fc35f)");

static const char *TAG = "robot";
#include "../components/vega_config/include/vega_config.h"
#include "../components/vega_config/include/vega_tipos.h"
static float         g_lut[2][LUT_N];        /* error (rad) en el centro de cada trozo */
static volatile bool g_lut_on[2] = { false, false };
static volatile bool g_lut_crudo = false;    /* true = leer SIN corregir (mientras se mide) */

static servo_est_t SERVO_EST[2];       /* lo ESCRIBE el lazo (ordenes) y lo
                                        * lee/escribe el tick de control de los
                                        * servos (tarea de informe): son
                                        * palabras de 32 bits, atomicas en el
                                        * Xtensa, y un valor viejo dura un tick
                                        * de 10 ms. */
static bool        g_ledc_ok = false;

static volatile int  g_estado = EST_REPOSO;
static volatile int  g_escalon = ESCALON_ARRANQUE;
static volatile int  g_p_idx = P_VEL_INICIAL;
static volatile int  g_periodo = PERIODO_INICIAL;   /* indice en PERIODO_MS */
static volatile int  g_obj_20 = 0;                  /* 0: posicion inicial, 1: +20 grados */
static volatile int  g_pico_queda_s = 0;
static volatile uint32_t g_cortes = 0;
static volatile int  g_ensayo = 0;                  /* 1 = ensayo de 10 min en marcha */
static volatile int64_t g_ensayo_fin_us = 0;
static prod_t PROD[2] = { { 0, 0, 0, 0, 0.0f }, { 0, 0, 0, 0, 0.0f } };
static cal_t CAL[2] = { { 0, 0, 0, 0.0f, 0 }, { 0, 0, 0, 0.0f, 0 } };
static float LIN[2][LIN_TRAMOS];        /* grados de eje medidos en cada tramo (con signo) */

static nvs_prod_t        g_prod_nvs;               /* lo leido (o recien grabado y releido) */
static volatile bool     g_prod_ok = false;        /* hay datos de produccion validos */
static const char       *g_prod_motivo = "sin leer";
static uint32_t          g_arranques = 0;          /* contador de arranques (este incluido) */
static int               g_apagado_en_marcha = -1; /* como acabo el arranque anterior: -1 ?, 0 parado, 1 en marcha */
static bloqueo_t        BLQ;
static volatile int     g_bloqueo = 0;             /* copia rapida de BLQ.activo */
static uint32_t         g_bloqueos = 0;            /* ensayos de bloqueo hechos */

static QueueHandle_t q_orden = NULL;
static QueueHandle_t q_aviso = NULL;

static portMUX_TYPE mux_lazo = portMUX_INITIALIZER_UNLOCKED;
static vent_t VENT;                    /* ventana en curso */
static acum_t AC[N_PERIODOS] = {
    { 1, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    { 2, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    { 3, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    { 5, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
};
static portMUX_TYPE mux_imu = portMUX_INITIALIZER_UNLOCKED;
static imu_est_t IMU;
static volatile bool g_imu_lista = false;
/* (fase 15) tasa de la IMU: la tecla H escribe la PEDIDA (indice en
 * IMU_HZ_ESC) y despierta a la tarea de la IMU, que es la unica que habla con
 * el SH-2; cuando la ha aplicado, escribe la APLICADA. Las lineas imprimen la
 * aplicada. */
static volatile int g_imu_hz_pedida = IMU_HZ_INICIAL;
static volatile int g_imu_hz_aplicada = IMU_HZ_INICIAL;

/* ------------------------------- Vigilante ------------------------------- */
static volatile int      g_vigilante = 1;
static volatile uint32_t g_vig_tandas = 0;      /* rondas hechas */
static volatile uint32_t g_vig_0x36[2] = { 0, 0 };

/* ------------------------------- Teclado --------------------------------- */
static bool     g_teclado_ok = false;

/* ---------------------------- Contadores del banco ----------------------- */
static uint32_t g_pasadas_total = 0;

static volatile bool  g_md_modo = false;     /* true = modo mando (fuera de MANUAL y de la ventana) */
static volatile float g_md_v_obj = 0.0f;     /* m/s que pide el stick (zona muerta y tope ya puestos) */
static volatile float g_md_w_obj = 0.0f;     /* gr/s que pide el stick */
static volatile float g_md_v_ref = 0.0f;     /* m/s con rampa (SOLO la escribe el lazo) */
static volatile float g_md_w_ref = 0.0f;     /* gr/s con rampa (SOLO la escribe el lazo) */
static volatile float g_md_dx_cm = 0.0f;     /* x - x_ref de la ultima pasada */
static volatile float g_md_epsi_gr = 0.0f;   /* error de rumbo de la ultima pasada */
static volatile float g_md_u_abs = 0.0f;     /* |u| de avance de la ultima pasada (V) */

static volatile int   g_eq = 0;                     /* 1 = la ley de equilibrio manda los motores */
static volatile int   g_eq_kp_idx = EQ_KP_INICIAL;  /* indices en las escaleras (26 par. 4) */
static volatile int   g_eq_kv_idx = EQ_KV_INICIAL;
static volatile float g_eq_th0_gr = 0.0f;           /* theta0 = punto de equilibrio (tecla e), grados;
                                                     * en equilibrio lo corrige el theta0 automatico */
static volatile float g_eq_th0_ref = 0.0f;          /* el theta0 de la ultima e aceptada (el automatico no se aleja mas de 5 gr) */
static volatile int   g_eq_trim_idx = EQ_TRIM_INICIAL;  /* theta0 automatico (tecla A) */
static volatile bool  g_eq_giro_on = true;          /* sujecion de rumbo (tecla G) */
/* (fase 18, cabecera R3-R7) Rumbo mandado. Quien escribe que:
 *  - teclado: los indices de Kpsi / Kr, la fuente (fuera del equilibrio), el
 *    desfase pedido y el CONTADOR de peticiones (no pierde pulsaciones);
 *  - lazo: todo lo demas (rumbo de entrada, desfase en vigor, seguimiento). */
static volatile int   g_giro_kpsi_idx = EQ_KPSI_INICIAL;
static volatile int   g_giro_kr_idx = EQ_KR_INICIAL;
static volatile int   g_giro_fuente = GIRO_FUENTE_GIRO;   /* (29/10/2026) arranca en el GIROSCOPO: Bloques 1-2 del
                                                     * log 261029-111158, el yaw con magnetometro se movio 39 gr
                                                     * solo tras un giro de 90 (calidad 0 -> 3) */
static volatile int   g_giro_off_pedido = 0;        /* gr respecto al rumbo de entrada: 0, +-15, +-45 */
static volatile uint32_t g_giro_off_pide = 0;       /* pulsaciones de 0 3 4 5 6 */
static int            s_giro_fuente = GIRO_FUENTE_GIRO; /* SOLO el lazo: la de esta sesion (se fija al entrar) */
static volatile float g_giro_psi0_gr = 0.0f;        /* copias para las lineas */
static volatile float g_giro_ref_gr = 0.0f;
static volatile int   g_giro_off_de = 0;            /* desfase anterior (linea del cambio) */
static volatile char  g_giro_tecla = '0';          /* la ultima tecla de rumbo (para el texto de un rechazo) */
static gir_t GIR;
static gir_t GIR_ESC;
static gir_t GIR_SOS;
static alt_rampa_t ALR;                              /* SOLO el lazo */
static volatile int   g_alt_rampa_activa = 0;        /* copia de ALR.activo para las otras tareas */
static volatile float g_alt_lambda = 0.0f;           /* copia de ALR.lambda (lineas) */
static volatile int   g_alt_post = -1;               /* postura en la que estan las patas (-1 = intermedia o sueltas) */
static volatile int   g_alt_rampa_idx = ALT_RAMPA_INICIAL;   /* tecla * */
static volatile int   g_alt_tabla_modo = ALT_TABLA_INICIAL;  /* tecla / */
/* Tabla de arranque = la MEDIDA del banco del 29/10/2026 (volcados 261029-195227 / -200020):
 * theta0 = media de las tomas e en equilibrio aceptadas (3 / 3 / 2) y Kd = el que paso los
 * 30 s y los cambios (BAJA 2,76 = 3,0 x 0,675/0,735 de la ultima captura; ALTA 3,00 tras D,
 * la vibracion no bajo con el). Las tomas e nuevas se promedian con estas. */
static volatile float g_alt_th0[ALT_N] = { 8.62f, 6.77f, 6.60f };  /* theta0 medido en equilibrio (gr): media de las tomas */
static volatile int   g_alt_th0_n[ALT_N] = { 3, 3, 2 };          /* tomas e (las del banco + las de este arranque) */
static volatile float g_alt_kd[ALT_N] = { 2.76f, ALT_KD_REF, 3.00f };   /* Kd de cada postura (V/(rad/s)) */
static volatile int   g_alt_kd_ok[ALT_N] = { 1, 1, 1 };          /* las tres medidas en el banco */
static volatile int   g_alt_kd_mano[ALT_N] = { 1, 0, 1 };        /* 1 = fijo (banco o d/D): la tecla 7 no lo pisa */
static volatile float g_eq_kd_v = ALT_KD_REF;        /* (fase 19) Kd EN VIGOR (V/(rad/s)): la ley usa este, no EQ_KD[idx] */
static volatile int   g_alt_e_post = -1;             /* postura de la toma e en equilibrio en curso */
static volatile bool  g_pend_activa = false;         /* captura del pendulo (tecla 7) en marcha: la escribe la tarea de informe */
static alt_seg_t ALS;
static alt_seg_t ALS_CAMBIO;
static alt_seg_t ALS_QUIETO;
/* La ultima tabla aplicada (aviso AV_ALT_TABLA): lo escribe el lazo */
static volatile float g_alt_av_th0_de = 0.0f, g_alt_av_th0_a = 0.0f, g_alt_av_kd_de = 0.0f, g_alt_av_kd_a = 0.0f;
static volatile int   g_alt_av_post = -1, g_alt_av_th0_ok = 0, g_alt_av_kd_ok = 0;
/* (fase 16) Termino de posicion. Quien escribe que:
 *  - teclado: g_pos_pedido (el estado que se quiere, tecla X), los indices de
 *    Kx / Kxd y el signo (S, solo fuera del equilibrio), y los CONTADORES de
 *    peticiones de R y E (un contador no pierde pulsaciones);
 *  - lazo: todo lo demas (g_pos_on, theta0_base, x_ref, la x de cada pasada).
 *    El lazo aplica las peticiones al principio de su pasada en equilibrio,
 *    que es donde sabe la x. */
static volatile int   g_pos_pedido = 1;             /* 1 = el alumno quiere el termino explicito (tecla X). (fase 18) arranca
                                                     * ENCENDIDO con Kx 0,40: DECIDIDO 28/10/2026 (alumno) */
static volatile int   g_pos_on = 0;                 /* 1 = el termino manda en esta sesion (lo pone el lazo) */
static volatile int   g_pos_kx_idx = EQ_KX_INICIAL;
static volatile int   g_pos_kxd_idx = EQ_KXD_INICIAL;
static volatile int   g_pos_signo = EQ_POS_SIGNO_INICIAL;
static volatile uint32_t g_pos_ref_pide = 0;        /* pulsaciones de R */
static volatile uint32_t g_pos_esc_pide = 0;        /* pulsaciones de E */
static volatile float g_pos_th0_base = 0.0f;        /* theta0_base (gr) */
static volatile float g_pos_xref_cm = 0.0f;         /* x_ref (cm) */
static volatile float g_pos_x_cm = 0.0f;            /* x de la ultima pasada (cm) */
static float          s_pos_v_filt_cms;             /* SOLO el lazo: v filtrada (EQ_POS_TAU_V_S) */
static float          s_pos_int_gr;                 /* SOLO el lazo: integrador lento sobre theta0_base */
static volatile float g_pos_aviso_x_cm = 0.0f;      /* x en el momento del ultimo aviso AV_EQ_POS_* */
static volatile bool  g_eq_th0_ok = false;          /* theta0 aceptado EN ESTE ARRANQUE (no se guarda) */
static volatile int   g_eq_signo[2] = { EQ_SIGNO_INICIAL[0], EQ_SIGNO_INICIAL[1] };  /* signo "adelante" de cada rueda: los medidos (commit 2); una r aceptada los sustituye */
static volatile int64_t g_eq_t0_us = 0;             /* hora de la entrada (la rampa y el campo t) */

/* ---- (fase 17) compensacion de la friccion (G2), estimador (G3) y x con
 * el giro del cuerpo (G4). El teclado solo cambia estos tres valores (int y
 * float alineado: escritura atomica); el resto es SOLO del lazo. ---- */
static volatile int   g_f17_comp_on = 1;            /* tecla O: compensacion. (fase 18) arranca ENCENDIDA: DECIDIDO 28/10/2026 (alumno) */
static volatile float g_f17_uf_v = F17_UF_INICIAL_V;   /* U_f (V): 8 / 9, o la fija una serie ARR de LAS DOS */
static volatile int   g_f17_vel10 = 0;              /* tecla W: 1 = wrel del termino Kv por dx/dt de 10 pasadas */
static volatile int   g_f17_uf_auto = 0;            /* 1 = U_f la ha puesto una serie ARR (para la linea) */
static arr_t ARR;
static volatile int g_arr_obj = ARR_OBJ_FOC1;       /* tecla Z: lo que ensayara la siguiente M */
static volatile uint32_t g_perro_disparos = 0;      /* cortes del perro desde el arranque (lo imprime el informe) */
static eqv_t EQV;                                  /* ventana de la linea EQ (mux_lazo) */
static eqfin_t EQF;
static eq_r_t EQR;
static eq_e_t EQE;
static eq_pulso_t PUL;
static volatile int g_pulso_idx = EQ_PULSO_INICIAL;  /* tecla U */
static eq_seg_t SEG;
static float LUTM_MAX[2] = { 0, 0 };    /* error maximo medido (rad) */
static int   LUTM_VACIOS[2] = { 0, 0 }; /* trozos sin muestras (tendria que ser 0) */
static float LUTM_VUELTA[2] = { 0, 0 }; /* recorrido del encoder en la ida (rad) */

static volatile int64_t g_md_t_app_fin = 0;   /* hora de 'app_main termina' (empieza la ventana) */
static volatile bool    g_md_ble_on = false;  /* se ha creado la tarea BLE */
static uint32_t g_md_anomalos = 0;            /* reinicios anomalos seguidos (guardian de la RTC) */
/* (fase 21) prototipos de las funciones que siguen en esta unidad (cada una se va con su modulo) */
static float lut_error(int i, float a);
static const char *nombre_reset(esp_reset_reason_t r);
static const char *nombre_sentido(int s);
static const char *texto_corte(uint8_t m);
static const char *nombre_corte(uint8_t m);
static const char *texto_eq_motivo(uint8_t m);
static const char *texto_eq_rechazo(uint8_t m);
static const char *texto_rechazo(uint8_t m);
static void avisar(aviso_cod_t cod, int motor, uint8_t motivo, float valor);
static void fijar_uq_max(BLDCMotor *m, float uq);
static uint32_t crc_prod(const nvs_prod_t *d);
static bool prod_valido(const nvs_prod_t *d, const char **motivo);
static void nvs_arranque(void);
static void nvs_marcha(uint8_t v);
static esp_err_t grabar_nvs_valores(const float cero[2], const int8_t sentido[2]);
static esp_err_t grabar_nvs_produccion(void);
static esp_err_t borrar_nvs_produccion(void);
static void eq_foto(eq_imu_t *f);
static uint32_t eq_edad_us(const eq_imu_t *f, int64_t ahora);
static float pos_kxd_critico(float kx_gr_cm);
static float pos_kxd_actual(void);
static float pos_kxd_como_kv(void);
static void seg_empezar(int tipo, uint32_t pulso_k, int64_t ahora, float x_cm, float xref_cm);
static void seg_cerrar(bool interrumpido, uint8_t motivo);
static void seg_pasada(int64_t ahora, float x_cm);
static float envolver180(float a);
static void gir_empezar(int64_t ahora, int off_de, int off_a, float psi);
static void gir_publicar(int que, bool interrumpido, uint8_t motivo);
static void gir_cerrar(bool interrumpido, uint8_t motivo);
static void gir_pasada(int64_t ahora, float e, float psi, float err, float u, float ug, bool sat, bool tope, bool presu, float dx);
static float alt_theta_L(int us);
static int alt_destino(int sube);
static float alt_base_actual(void);
static void alt_fijar_base(float b);
static void alt_rampa_empezar(int a, int64_t ahora);
static void alt_rampa_pasada(int64_t ahora);
static void alt_rampa_parar(uint8_t motivo);
static void alt_seg_publicar(int que, bool interrumpido, uint8_t motivo);
static void alt_seg_cerrar(bool interrumpido, uint8_t motivo);
static void alt_seg_empezar(int tipo, int64_t ahora, int de, int a, float dur);
static void alt_aplicar_tabla(void);
static void alt_seg_pasada(int64_t ahora, float err, float pitch, float roll, float u, bool sat, float dx);
static void eq_cerrar(uint8_t motivo);
static void eqv_sumar(eqv_t *v, const eq_pasada_t *p, uint32_t dt, uint32_t calc);
static inline bool arr_usa(int i);
static float arr_angulo(void);
static float arr_vel(void);
static void arr_mandar(float u);
static void arr_acabar(uint8_t motivo);
static void arr_cerrar_rampa(float phi);
static void arr_pasada(int64_t ahora);
static void parar_todo(void);
static void cortar(int m, corte_t motivo, float valor);
static void eq_ley(int64_t ahora, eq_pasada_t *p);
static uint8_t eq_entrar(int est, float *valor);
static void eq_r_revisar(int64_t ahora);
static void eq_e_muestrear(int64_t ahora);
static void arrancar_produccion(void);
static void calibrar(int m);
static void linealidad(int m);
static void medir_tabla(int m);
static esp_err_t grabar_tablas(void);
static void aplicar_orden(orden_t o, int64_t *t_pico_us);
static void tarea_lazo(void *arg);
static void sh2_event_cb(void *cookie, sh2_AsyncEvent_t *pEvent);
static int64_t imu_hora_muestra(const sh2_SensorEvent_t *pEvent, int64_t t_llegada);
static void on_sensor(void *cookie, sh2_SensorEvent_t *pEvent);
static bool imu_robot(imu_robot_t *r);
static void drain_pending_reports(bool medir);
static void eq_foto_publicar(void);
static void imu_aplicar_tasa(int idx);
static void tarea_imu(void *arg);
static void tarea_perro(void *arg);
static void vigilante_tanda(void);
static void tarea_vigilante(void *arg);
static uint32_t us_a_duty(int us);
static float duty_a_us(uint32_t d);
static int servo_us_limitado(int i, int us);
static float servo_theta_de_us(int i, int us);
static bool servo_ledc_init(void);
static void servo_aplicar(int i);
static void servo_control_tick(void);
static bool adc_init(void);
static float bat_volts(bat_lectura_t *l);
static void recoger_ventana(vent_t *v, uint32_t *pasadas);
static void recoger_imu(imu_est_t *d);
static void resumen(const char *quien, uint32_t segundos);
static void imprimir_bloqueo(bool final);
static void imprimir_pulso(void);
static void texto_pos(char *b, size_t n, int on, float kx, float kxd, int signo, int comp_on, float uf, int vel10);
static void imprimir_seg(void);
static void imprimir_avisos(void);
static char en_mandada(int i);
static void marca(void);
static void tecla_captura(void);
static void tecla_pendulo(void);
static void pend_analizar(void);
static void imu_tick(void);
static void eq_linea(void);
static void informar(uint32_t n, int64_t ventana_us, esp_reset_reason_t motivo, float bat, const bat_lectura_t *l);
static void enviar(orden_t o);
static void ayuda(void);
static void __attribute__((noinline)) panico_de_prueba(void);
static void tecla_panico(void);
static void tecla(char c);
static float md_t_s(int64_t t);
static void md_cambiar(md_est_t e, int64_t ahora);
static bool md_motores_sin_par(void);
static void md_abortar(const char *motivo, int64_t ahora);
static bool md_erguido(int64_t ahora, bool enlace, bool centrado, float *dp, float *rl, float *gyg);
static float md_zona_muerta(float n);
static void md_mac_txt(const uint8_t *m, char *b);
static void md_nvs_leer_mac(void);
static void md_nvs_tick(void);
static void md_tramo_cerrar(void);
static void md_tramo_tick(int64_t ahora, float dt);
static void md_volcar(void);
static bool mando_filtrar_tecla(char c, int64_t ahora);
static void mando_tick(int64_t ahora);
static void md_linea_c(uint32_t n, esp_reset_reason_t motivo);
static void leer_teclado(void);
static void tarea_informe(void *arg);
static bool teclado_init(void);
static void preparar_vigilante(void);
#include "../components/vega_hw/vega_hw.cpp"
#include "../components/vega_lazo/vega_lazo.cpp"
#include "../components/vega_mando/vega_mando.cpp"
#include "../components/vega_ui/vega_ui.cpp"
static RTC_NOINIT_ATTR uint32_t s_rtc_magia;
static RTC_NOINIT_ATTR uint32_t s_rtc_anomalos;

extern "C" void app_main(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    const esp_reset_reason_t motivo = esp_reset_reason();
    {
        if (s_rtc_magia != RTC_MAGIA_MANDO) { s_rtc_magia = RTC_MAGIA_MANDO; s_rtc_anomalos = 0; }
        const bool anomalo = (motivo == ESP_RST_PANIC || motivo == ESP_RST_INT_WDT || motivo == ESP_RST_TASK_WDT ||
                              motivo == ESP_RST_WDT || motivo == ESP_RST_BROWNOUT);
        s_rtc_anomalos = anomalo ? s_rtc_anomalos + 1u : 0u;
        g_md_anomalos = s_rtc_anomalos;
    }

    ESP_LOGI(TAG, "=== (FASE 20: mando Bluetooth y arranque autonomo) ROBOT MONTADO (FASE 14): primer lazo de EQUILIBRIO (Uq directo, teclas r e q) sobre la fase 13 ===");
    ESP_LOGI(TAG, "firmware ESP-IDF %s | chip ESP32-S3 rev %u.%u, %u nucleo(s)", esp_get_idf_version(),
             (unsigned)(chip.revision / 100), (unsigned)(chip.revision % 100), (unsigned)chip.cores);
    ESP_LOGI(TAG, "motivo del ultimo reset: %d = %s (si es 9 BROWNOUT, el riel bajo del umbral de 2,80 V +- 0,05 V)",
             (int)motivo, nombre_reset(motivo));
    ESP_LOGI(TAG, "tick FreeRTOS %d Hz | lazo en el nucleo 0, informe+servos+IMU+vigilante en el 1", (int)configTICK_RATE_HZ);
    for (int i = 0; i < 2; i++) {
        ESP_LOGI(TAG, "%s: IN1/IN2/IN3 = GPIO %d/%d/%d, EN = GPIO%d, MCPWM grupo %d, encoder ENC%d "
                      "(I2C %s, SCL %d, SDA %d)",
                 FOC[i].nombre, FOC[i].in1, FOC[i].in2, FOC[i].in3, FOC[i].en, FOC[i].grupo_mcpwm, i + 1,
                 i == 0 ? "I2C_NUM_0" : "I2C_NUM_1", i == 0 ? 41 : 39, i == 0 ? 42 : 40);
    }
    /* NVS: datos de produccion, contador de arranques y testigo del ultimo
     * apagado. Antes de crear las tareas: aqui todavia no hay nada en marcha. */
    nvs_arranque();
    ESP_LOGW(TAG, "NVS: arranque n. %" PRIu32 " | datos de produccion: %s%s | ultimo apagado: %s",
             g_arranques, g_prod_ok ? "" : "NO VALIDOS -> ", g_prod_motivo,
             g_apagado_en_marcha == 1 ? "CON EL LAZO CERRADO (corte de alimentacion en marcha)" :
             (g_apagado_en_marcha == 0 ? "con los motores parados" : "desconocido (primera vez)"));
    if (g_prod_ok) {
        ESP_LOGW(TAG, "NVS: RECUPERADO al arrancar -> FOC1 cero %.4f rad %s | FOC2 cero %.4f rad %s "
                      "(es lo que usara g; NO calibra, NO mueve el motor)",
                 (double)g_prod_nvs.cero[0], nombre_sentido(g_prod_nvs.sentido[0]),
                 (double)g_prod_nvs.cero[1], nombre_sentido(g_prod_nvs.sentido[1]));
    }
    ESP_LOGI(TAG, "motor: %d pares de polos | Uq max %.1f/%.1f/%.1f V (arranca en %.1f, pico %d s) | "
                  "V_alim declarada %.1f V | limite del driver %.1f V | ganancias: P vel %.2f I %.1f Tf %.2f, "
                  "P_angle %.1f D %.2f, vel limite %.0f rad/s",
             PARES_POLOS, (double)UQ_ESCALON[0], (double)UQ_ESCALON[1], (double)UQ_ESCALON[2],
             (double)UQ_ESCALON[ESCALON_ARRANQUE], T_PICO_MS / 1000, (double)V_ALIM_DECLARADA,
             (double)V_LIMITE_DRIVER, (double)P_VEL_ESCALON[P_VEL_INICIAL], (double)I_VEL, (double)TF_VEL_S,
             (double)P_ANG, (double)D_ANG, (double)VEL_LIMITE_RAD_S);
    ESP_LOGI(TAG, "corte: error > %.0f grados (%.0f durante el bloqueo; no en equilibrio), |w| > %.0f rad/s %d pasadas, "
                  "%d fallos I2C seguidos, pasada > %d ms",
             (double)(CORTE_ERR_RAD * RAD_A_GRADOS), (double)(CORTE_ERR_BLOQUEO_RAD * RAD_A_GRADOS),
             (double)CORTE_VEL_RAD_S, CORTE_VEL_MS, CORTE_I2C_SEGUIDAS, CORTE_PASADA_US / 1000);
    ESP_LOGI(TAG, "EQUILIBRIO (fase 14, 26_DISEÑO_EQUILIBRIO.md): u = Kp e + Kd gy + Kv ws, techo %.1f V (rampa %d ms) | "
                  "arranque Kp %.1f Kd %.2f Kv %.2f | cortes: caida %.0f gr %d ms o roll %.0f gr, IMU > %d ms, saturacion "
                  "%d ms, recorrido %.0f gr, giro %.0f gr, perro %d ms",
             (double)EQ_TECHO_V, EQ_RAMPA_MS, (double)EQ_KP[EQ_KP_INICIAL], (double)EQ_KD[EQ_KD_INICIAL],
             (double)EQ_KV[EQ_KV_INICIAL], (double)EQ_CAIDA_GR, EQ_CAIDA_MS, (double)EQ_ROLL_GR, EQ_IMU_EDAD_MAX_MS,
             EQ_SAT_MS, (double)EQ_RECORRIDO_GR, (double)EQ_DIFERENCIA_GR, EQ_PERRO_MS);
    ESP_LOGI(TAG, "QUEDARSE QUIETO (fase 16): x = r 1/2 (s1 av1 + s2 av2), r %.3f m (posicion MUERTA, 0 al entrar) | "
                  "termino de posicion %s al arrancar (X), Kx %.2f gr/cm, Kxd %.1f x critico, signo %+d, tope th0 %.0f gr, "
                  "escalon E %+.1f cm",
             (double)EQ_RUEDA_R_M, g_pos_pedido ? "ENCENDIDO" : "APAGADO", (double)EQ_KX[EQ_KX_INICIAL],
             (double)EQ_KXD_FACTOR[EQ_KXD_INICIAL], EQ_POS_SIGNO_INICIAL, (double)EQ_POS_TH0_MAX_GR,
             (double)EQ_POS_ESCALON_CM);
    ESP_LOGI(TAG, "FRICCION Y ESTIMADOR (fase 17): ensayo de arranque Z / M a %.0f mV cada %d ms hasta %.2f V | "
                  "compensacion O APAGADA, U_f %.2f V, zona muerta %.3f / %.3f rad/s | estimador W libreria | "
                  "x con r x d(pitch)",
             (double)(ARR_PASO_V * 1000.0f), ARR_PASO_MS, (double)ARR_UQ_MAX_V, (double)g_f17_uf_v,
             (double)F17_ZM_ENTRA_RAD_S, (double)F17_ZM_SALE_RAD_S);
    for (int i = 0; i < 2; i++) {
        ESP_LOGI(TAG, "pata %s: %s GPIO%d canal %d | limites %d..%d us (theta calc %+.1f..%+.1f) | nominal %d us "
                      "(theta calc %+.1f) | subir us %s | ancla 1500 us = -55 grados, %.2f us/grado",
                 SERVO_PATA[i], SERVO[i].nombre, SERVO[i].gpio, (int)SERVO[i].canal, SERVO_MIN_US[i], SERVO_MAX_US[i],
                 (double)servo_theta_de_us(i, SERVO_MIN_US[i]), (double)servo_theta_de_us(i, SERVO_MAX_US[i]),
                 SERVO_NOMINAL_US[i], (double)servo_theta_de_us(i, SERVO_NOMINAL_US[i]),
                 SERVO_SIGNO[i] < 0 ? "EXTIENDE" : "RECOGE", (double)SERVO_US_POR_GRADO[i]);
    }
    ESP_LOGI(TAG, "servos: LEDC_TIMER_2 a %d Hz, SIN PULSOS hasta pulsar s | montaje IMU %d gr alrededor de Z "
                  "(-90: delante = -Y del sensor, izquierda = +X; medido en el banco el 26/10/2026)",
             SERVO_FREQ_HZ, (int)IMU_GIRO_MONTAJE_GRADOS);
    ESP_LOGI(TAG, "divisor de bateria: GPIO1 / ADC1_CH0, atenuacion 12 dB, ratio %.4f, techo de lectura %.2f V",
             (double)BAT_RATIO, (double)((ADC_TECHO_MV / 1000.0f) * BAT_RATIO));
    ESP_LOGI(TAG, "IMU: SPI%d a %d kHz, SCK %d MISO %d MOSI %d CS %d INT %d RST %d | vector de rotacion a %d Hz | "
                  "en el arnes, ROJO (RST) y NEGRO (INT) son SENALES",
             (int)IMU_SPI_HOST, IMU_SPI_CLOCK_HZ / 1000, (int)IMU_SCK_GPIO, (int)IMU_MISO_GPIO,
             (int)IMU_MOSI_GPIO, (int)IMU_CS_GPIO, (int)IMU_INT_GPIO, (int)IMU_RST_GPIO, IMU_HZ_ESC[IMU_HZ_INICIAL]);
    ESP_LOGW(TAG, "REPOSO: EN1 (GPIO4) y EN2 (GPIO15) SIN TOCAR hasta pulsar i; los motores giran libres a mano");

    q_orden = xQueueCreate(8, sizeof(orden_t));
    q_aviso = xQueueCreate(16, sizeof(aviso_t));
    if (q_orden == NULL || q_aviso == NULL) {
        ESP_LOGE(TAG, "no se han podido crear las colas: el programa se queda en REPOSO");
        return;
    }

    /* 1) Encoders (los dos buses I2C) y el handle para el vigilante */
    enc1.init();
    enc2.init();
    preparar_vigilante();

    /* 2) ADC del divisor */
    if (!adc_init()) ESP_LOGE(TAG, "ADC sin configurar: la columna de bateria de las lineas saldra vacia");

    /* 3) LEDC de los servos: se configura, pero SIN PULSOS hasta pulsar s */
    g_ledc_ok = servo_ledc_init();
    ESP_LOGI(TAG, "LEDC de los servos: %s | f %" PRIu32 " Hz (pedidos %d), %d bits, %.3f us por cuenta",
             g_ledc_ok ? "OK" : "NO", g_ledc_ok ? ledc_get_freq(SERVO_MODO, SERVO_TIMER) : 0u, SERVO_FREQ_HZ,
             14, (double)(SERVO_PERIODO_US / SERVO_CUENTAS));

    /* 4) Teclado por el USB nativo */
    g_teclado_ok = teclado_init();
    /* (fase 20) boton BOOT (GPIO0) como entrada: en la ventana = modo manual;
     * 5 s con los motores sin par = emparejar el mando. Al arrancar ya no es
     * pin de arranque (eso solo cuenta en el reset). */
    {
        gpio_config_t bc = {};
        bc.pin_bit_mask = 1ULL << BOOT_GPIO;
        bc.mode = GPIO_MODE_INPUT;
        bc.pull_up_en = GPIO_PULLUP_ENABLE;
        gpio_config(&bc);
    }
    md_nvs_leer_mac();
    ESP_LOGI(TAG, "teclado por el USB nativo: %s", g_teclado_ok ? "OK" : "NO");

    /* 5) IMU: hal SPI, sh2_open, vector de rotacion y espera del primer informe
     *    (aqui, en app_main: la tarea de servicio todavia no existe). */
    bno08x_hal_spi_config_t cfg = {
        .host     = IMU_SPI_HOST,
        .sck_pin  = IMU_SCK_GPIO,
        .miso_pin = IMU_MISO_GPIO,
        .mosi_pin = IMU_MOSI_GPIO,
        .cs_pin   = IMU_CS_GPIO,
        .intn_pin = IMU_INT_GPIO,
        .rst_pin  = IMU_RST_GPIO,
        .clock_hz = IMU_SPI_CLOCK_HZ,
    };
    sh2_Hal_t *hal = bno08x_hal_spi_init(&cfg);
    if (hal == nullptr) {
        ESP_LOGE(TAG, "IMU: no se ha podido inicializar el bus SPI");
    } else if (sh2_open(hal, sh2_event_cb, nullptr) != SH2_OK) {
        ESP_LOGE(TAG, "IMU: sh2_open ha fallado: el modulo no da senales de vida");
    } else {
        sh2_setSensorCallback(on_sensor, nullptr);
        sh2_SensorConfig_t rv = {};
        rv.reportInterval_us = IMU_RV_PERIOD_US;
        if (sh2_setSensorConfig(SH2_ROTATION_VECTOR, &rv) != SH2_OK) {
            ESP_LOGE(TAG, "IMU: no se ha podido activar el vector de rotacion");
        } else {
            /* (robot) giroscopo calibrado a 100 Hz: las velocidades de la
             * prueba de signos y las que necesitara el control */
            sh2_SensorConfig_t gy = {};
            gy.reportInterval_us = IMU_GYRO_PERIOD_US;
            if (sh2_setSensorConfig(SH2_GYROSCOPE_CALIBRATED, &gy) != SH2_OK) {
                ESP_LOGE(TAG, "IMU: no se ha podido activar el giroscopo calibrado (las velocidades saldran a 0)");
            }
            int64_t t0 = esp_timer_get_time();
            while (!IMU.primer_informe && (esp_timer_get_time() - t0) < IMU_ESPERA_PRIMER_US) {
                sh2_service();
                vTaskDelay(1);
            }
            if (!IMU.primer_informe) {
                ESP_LOGE(TAG, "IMU: ningun informe de rotacion en %d s: el sensor no se ha activado",
                         (int)(IMU_ESPERA_PRIMER_US / 1000000));
            } else {
                ESP_LOGI(TAG, "IMU: primer informe %lld ms despues de activar el sensor",
                         (esp_timer_get_time() - t0) / 1000);
                sh2_ProductIds_t ids;
                if (sh2_getProdIds(&ids) == SH2_OK && ids.numEntries > 0) {
                    ESP_LOGI(TAG, "IMU: SW v%u.%u.%u, parte 0x%08" PRIX32 ", causa de reset %u",
                             ids.entry[0].swVersionMajor, ids.entry[0].swVersionMinor,
                             ids.entry[0].swVersionPatch, ids.entry[0].swPartNumber, ids.entry[0].resetCause);
                }
                g_imu_lista = true;
            }
        }
    }

    ayuda();
    ESP_LOGW(TAG, "SEGURIDAD: ESPACIO quita el par, NO la tension. Si un motor acelera solo, algo huele, "
                  "quema al tacto o suena raro: QUITA LA BATERIA");

    /* 6) Tareas: lazo en el nucleo 0 (prioridad alta), lo demas en el 1 */
    if (xTaskCreatePinnedToCore(tarea_lazo, "lazo", 8192, NULL, 5, NULL, 0) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_informe, "informe", 6144, NULL, 2, NULL, 1) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_imu, "imu", 4096, NULL, 10, NULL, 1) != pdPASS ||
        xTaskCreatePinnedToCore(tarea_perro, "perro", 2048, NULL, 11, NULL, 1) != pdPASS ||   /* (fase 14) */
        xTaskCreatePinnedToCore(tarea_vigilante, "vigilante", 3072, NULL, 1, NULL, 1) != pdPASS) {
        ESP_LOGE(TAG, "no se han podido crear las tareas");
        return;
    }
    /* (fase 20) La tarea BLE (Bluepad32), en el nucleo 1, salvo que el guardian lo impida */
    if (g_md_anomalos >= 3) {
        ESP_LOGE(TAG, "MANDO DESACTIVADO: %" PRIu32 " reinicios anomalos seguidos (apaga y enciende para borrar la cuenta)", g_md_anomalos);
    } else {
        mando_bp32_arrancar();
        g_md_ble_on = true;
    }
    /* (fase 19) las tres posturas, con su theta calculado; y la comprobacion de que la
     * NOMINAL de la tabla es la de la fase 13 */
    ESP_LOGW(TAG, "FASE 19 ALTURA | posturas (DECIDIDO 29/10/2026, opcion b): BAJA L %d R %d us (theta calc %+.1f / %+.1f) | "
                  "NOMINAL L %d R %d us (%+.1f / %+.1f)%s | ALTA L %d R %d us (%+.1f / %+.1f) | rampa %.0f s de baja a alta | "
                  "tabla %s | Kd NOMINAL %.2f (BAJA y ALTA: con la tecla 7)",
             ALT_US[0][0], ALT_US[0][1], (double)servo_theta_de_us(0, ALT_US[0][0]), (double)servo_theta_de_us(1, ALT_US[0][1]),
             ALT_US[1][0], ALT_US[1][1], (double)servo_theta_de_us(0, ALT_US[1][0]), (double)servo_theta_de_us(1, ALT_US[1][1]),
             (ALT_US[1][0] == SERVO_NOMINAL_US[0] && ALT_US[1][1] == SERVO_NOMINAL_US[1]) ? "" : " OJO: NO ES LA NOMINAL DE LA FASE 13",
             ALT_US[2][0], ALT_US[2][1], (double)servo_theta_de_us(0, ALT_US[2][0]), (double)servo_theta_de_us(1, ALT_US[2][1]),
             (double)ALT_RAMPA_S[ALT_RAMPA_INICIAL], ALT_TABLA_TXT[ALT_TABLA_INICIAL], (double)ALT_KD_REF);
    /* (fase 18) aqui y no con el bloque de los servos: ese sale antes de que el monitor se
     * enganche al USB (log 261029-111158: el volcado empieza a los 686 ms) y se perdia */
    ESP_LOGW(TAG, "FASE 18 RUMBO MANDADO | arranque: compensacion %s U_f %.2f V, termino de posicion %s Kx %.2f gr/cm "
                  "(DECIDIDO 28/10/2026) | rumbo: fuente %s, Kpsi %.1f V/rad, Kr %.2f V/(rad/s), signo %+d (inferencia, se "
                  "comprueba), tope %.1f V dentro del presupuesto |u|+|u_giro| <= techo | CORTE_GIRO %.0f gr de ruedas, "
                  "CORTE_RUMBO +%.0f gr durante %d ms",
             g_f17_comp_on ? "ENCENDIDA" : "APAGADA", (double)g_f17_uf_v, g_pos_pedido ? "ENCENDIDO" : "APAGADO",
             (double)EQ_KX[EQ_KX_INICIAL], GIRO_FUENTE_TXT[g_giro_fuente], (double)EQ_GIRO_KPSI[EQ_KPSI_INICIAL],
             (double)EQ_GIRO_KR[EQ_KR_INICIAL], (int)EQ_GIRO_SIGNO, (double)EQ_GIRO_MAX_V, (double)EQ_DIFERENCIA_GR,
             (double)EQ_GIRO_CORTE_GR, EQ_GIRO_CORTE_MS);
    ESP_LOGW(TAG, "FASE 20 MANDO | Xbox 1914 por BLE (Bluepad32 5.0.0-beta0), BLE %s, reinicios anomalos seguidos %" PRIu32
                  " | BOOT %s | ventana %d s (tecla o BOOT = MANUAL), luego i s g q solos | tope %.2f m/s, %.0f gr/s, "
                  "acel %.2f frena %.2f m/s2, zona muerta %.0f %% | LB+RB matar, A 1 s re-armar, X/Y/B altura | "
                  "teclas # emparejar, $ olvidar, ! tramos, Q Q manual | enlace = conexion BLE (supervision 500 ms pedida)",
             g_md_ble_on ? "on" : "OFF", g_md_anomalos, gpio_get_level(BOOT_GPIO) ? "suelto" : "PULSADO", AUTO_VENTANA_MS / 1000,
             (double)MANDO_V_MAX_M_S, (double)MANDO_W_MAX_GRS, (double)MANDO_ACEL_M_S2,
             (double)MANDO_FRENA_M_S2, (double)(MANDO_ZONA_MUERTA * 100.0f));
    ESP_LOGI(TAG, "app_main termina | IMU %s | dos lineas de informe por segundo (A: lazo y desglose, "
                  "B: sensores, servos y bateria); la leyenda de cada campo esta en la cabecera del programa",
             g_imu_lista ? "lista" : "NO lista");
    g_md_t_app_fin = esp_timer_get_time();       /* (fase 20) empieza la ventana de 8 s */
}

