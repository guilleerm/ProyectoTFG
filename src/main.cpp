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
 *   - Stick izquierdo: avance (0,05 m/s, 0,10 con la cruceta) y giro (30 gr/s),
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

/* ------------------------------- Motores --------------------------------- */
#define PARES_POLOS        11          /* GM3506: 22 polos = 11 pares */

/* Valores MEDIDOS de initFOC() (fase 10, 12/10/2026). En la fase 12 el
 * arranque YA NO los usa: solo los usa grabar_nvs_produccion() (tecla n) para
 * escribirlos en la NVS. 'g' arranca con lo que LEE de la NVS, y si no hay
 * datos validos se niega. Validos con el iman y la carcasa como estan. */
static const float  CERO_MEDIDO_FASE10[2]    = { 2.1936f, 1.1167f };
static const int8_t SENTIDO_MEDIDO_FASE10[2] = { -1, -1 };   /* Direction::CCW en los dos */

/* Tensiones (ver la cabecera) */
#define V_ALIM_DECLARADA   12.6f        /* bateria 3S llena: la real nunca supera la ordenada */
#define UQ_MAX_V           4.2f         /* 1,5 A de pico x 2,8 ohm */
#define V_LIMITE_DRIVER    (2.0f * UQ_MAX_V)   /* 8,4 V: senoidal sin recorte hasta 4,2 V */
#define V_ALINEACION       2.0f         /* no se usa (produccion), por si acaso */
/* (robot) Tension de alineacion de la calibracion 'c' en el robot: 2,8 V, no
 * los 2,0 V de la fase 10. Motivo (banco, 26/10/2026, logs/device-monitor-
 * 261026-163412.log): con la rueda y el neumatico montados, a 2,0 V ordenados
 * y la bateria a 11,67 V (~1,85 V reales, ~0,66 A) el barrido de initFOC() se
 * queda corto -- el encoder ve 26,1 grados (FOC1) y 29,4 (FOC2) de los 32,7
 * que tocan -- y la comprobacion de pares de polos falla en los dos. 2,8 V es
 * el mismo techo continuo del lazo (1,0 A con R_fase 2,8 ohm, bateria llena):
 * no pasa de ningun limite medido, solo dura los ~4 s del barrido. */
#define V_ALINEACION_CAL   2.8f
static const float UQ_ESCALON[] = { 2.0f, 2.8f, 4.2f };
#define N_ESCALONES        3
#define ESCALON_ARRANQUE   1            /* 2,8 V = 1,0 A continuos */
#define ESCALON_CONTINUO   1
#define T_PICO_MS          10000        /* eleccion del procedimiento, no dato del motor */

/* Ganancias: punto de partida (ver la cabecera) */
static const float P_VEL_ESCALON[] = { 0.9f, 0.6f, 0.4f, 0.25f, 0.15f };
#define N_P_VEL            5
#define P_VEL_INICIAL      4            /* indice de 0,15: decision del alumno (fase 12, 13/10/2026) */
#define I_VEL              2.2f
#define TF_VEL_S           0.05f
#define P_ANG              15.5f
#define D_ANG              0.05f
#define VEL_LIMITE_RAD_S   10.0f

/* Corte automatico (eleccion del procedimiento)
 * (fase 14) CORTE_ERR_RAD baja de 180 a 40 grados: con el cero electrico malo
 * FOC1 giro 95 grados sin cortar (tablero, par. 4), y con 180 el corte no
 * servia de nada. 26 par. 5. El ensayo de bloqueo de la fase 12 manda un
 * objetivo de +90 grados con el eje sujeto: mientras g_bloqueo != 0 rige
 * CORTE_ERR_BLOQUEO_RAD (180). En equilibrio NO se evalua (target son
 * voltios, no angulos). */
#define CORTE_ERR_RAD      (40.0f * (float)M_PI / 180.0f)
#define CORTE_ERR_BLOQUEO_RAD ((float)M_PI)
#define CORTE_VEL_RAD_S    20.0f
#define CORTE_VEL_MS       100
#define CORTE_I2C_SEGUIDAS 5
#define CORTE_PASADA_US    20000        /* 20 ms: el lazo bloqueado (el tope real del I2C es 200 ms) */
#define AVISO_BAT_V        10.5f        /* umbral de aviso del plan; el corte a 9,6 V se DESCARTO (alumno, 13/10/2026) */

/* Ensayo de motor bloqueado (fase 12, criterio 1) */
#define BLOQUEO_MS         3000         /* el criterio del plan: 3 s */
#define BLOQUEO_OBJ_RAD    ((float)M_PI / 2.0f)   /* +90 grados: con el eje sujeto, el lazo satura */
#define BLOQUEO_INFORME_MS 250          /* una linea BLOQUEO cada 250 ms (la imprime la tarea de informe) */
#define BLOQUEO_SAT        0.98f        /* "saturada" = |Uq| >= 98 % del techo */
#define R_FASE_OHM         2.8f         /* 5,6 ohm fase-fase / 2 (23/09/2026, [DATO PENDIENTE] n. 5) */

/* NVS (fase 12, criterios 3 y 5) */
#define NVS_ESPACIO        "tfg_foc"
#define NVS_CLAVE_PROD     "prod"       /* cero y sentido de los dos motores (blob con CRC) */
#define NVS_CLAVE_ARR      "arranques"  /* contador de arranques (u32) */
#define NVS_CLAVE_MARCHA   "en_marcha"  /* 1 = los motores estaban habilitados (u8) */
#define NVS_VERSION        1u

/* Panico de prueba (fase 12, criterio 4 sustituido) */
#define PANICO_SEPARACION_MS 200        /* dos P mas juntas que esto = eco, no persona */
#define PANICO_VENTANA_MS    3000

/* ------------------------- Periodo del lazo ------------------------------ */
/* El trabajo principal de la fase: con que periodo CADA pasada cabe. El
 * programa recorre esta escalera con 't' y acumula, para cada valor, el peor
 * caso del desglose y cuantas pasadas no caben. */
static const int PERIODO_MS[] = { 1, 2, 3, 5 };
#define N_PERIODOS         4
#define PERIODO_INICIAL    2            /* 3 ms: decision de la fase 11; de arranque desde el 13/10/2026 */
#define MARGEN_CABE        0.8f         /* el criterio del plan: calc <= 0,8 * periodo */

/* -------------------------------- Servos --------------------------------- */
#define SERVO_FREQ_HZ      300          /* datasheet DS3218MG 4-6: 50-330 Hz */
#define SERVO_RES          LEDC_TIMER_14_BIT
#define SERVO_CUENTAS      16384.0f     /* 2^14 cuentas = un periodo */
#define SERVO_TIMER        LEDC_TIMER_2 /* NO el 0: es el de la ruta LEDC de esp_simplefoc */
#define SERVO_MODO         LEDC_LOW_SPEED_MODE
#define SERVO_PERIODO_US   (1000000.0f / SERVO_FREQ_HZ)
#define SERVO_NEUTRO_US    1500         /* datosheet 4-3 */
#define RAMPA_US_TICK      5            /* barrido lento: 5 us por tick de 10 ms = 500 us/s */
#define CONTROL_MS         10           /* periodo de la tarea de control (servos) */
#define VAIVEN_PAUSA_S     3            /* parada en cada extremo del barrido */

/* Geometria real de las patas en el robot (R1 de la cabecera).
 * DECIDIDO 26/10/2026 (alumno): limites del barrido del robot montado con 2
 * grados de margen antes del contacto tibia-base, nominal en el punto medio.
 * Convenio unico: theta del femur del CAD, negativo hacia abajo, anclado en
 * 1500 us = -55 grados. us(theta) = ANCLA_US + SIGNO*k*(theta - ANCLA_THETA):
 *   S1 (pata L): SIGNO -1 -> subir us baja theta = EXTIENDE
 *   S2 (pata R): SIGNO +1 -> subir us sube theta = RECOGE
 * Las ordenadas del ajuste de la fase 8 (1488,8 / 1494,5) NO entran aqui. */
#define SERVO_ANCLA_US      1500.0f     /* par medido con transportador (24/10/2026) */
#define SERVO_ANCLA_THETA   (-55.0f)    /* ... = -55 grados en el convenio del CAD */
static const float SERVO_US_POR_GRADO[2] = { 10.21f, 10.14f };   /* pendientes de la fase 8 */
static const int   SERVO_SIGNO[2]        = { -1, +1 };           /* signo de d(us)/d(theta) */
static const int   SERVO_MIN_US[2]       = { 1265, 1408 };       /* L: recoger; R: extender */
static const int   SERVO_MAX_US[2]       = { 1582, 1733 };       /* L: extender; R: recoger */
static const int   SERVO_NOMINAL_US[2]   = { 1424, 1571 };       /* punto medio de [min, max] */
static const char *const SERVO_PATA[2]   = { "L (pIZQ)", "R (pDER)" };

/* ------------------------------- IMU BNO085 ------------------------------ */
/* R2 de la cabecera. Cuanto esta girada la GY-BNO08X alrededor de la vertical
 * respecto a los ejes del robot (R_mundo_robot = R_mundo_sensor * Rz(a)); se
 * corrige aqui, al leer el sensor, sin tocar el montaje.
 *   ~~180: flecha X hacia atras (registro del CAD, par. 5)~~ -> la prueba de
 *   signos del banco lo REFUTA (26/10/2026, dos repeticiones, volcados
 *   logs/device-monitor-261026-154206.log y -154745.log): con 180, morro abajo
 *   salio como roll (-26,6 / -31,6 grados) y ladeado a la izquierda como
 *   pitch (-18,1 / -24,0): los ejes estaban girados 90 grados, no 180.
 *   -90: lo que dicen esas medidas -> delante = -Y del sensor, izquierda = +X.
 * Valores posibles: 0, 90, -90, 180. */
#define IMU_GIRO_MONTAJE_GRADOS  (-90)
#define IMU_GYRO_PERIOD_US (10000)     /* giroscopo calibrado a 100 Hz */
#define IMU_CAPTURA_MS   3000          /* tecla u: ventana de la prueba de signos */
#define IMU_SPI_HOST     SPI2_HOST
#define IMU_SCK_GPIO     GPIO_NUM_12   /* amarillo */
#define IMU_MISO_GPIO    GPIO_NUM_11   /* verde  */
#define IMU_MOSI_GPIO    GPIO_NUM_13   /* azul   */
#define IMU_CS_GPIO      GPIO_NUM_10   /* blanco */
#define IMU_INT_GPIO     GPIO_NUM_14   /* negro (H_INTN) */
#define IMU_RST_GPIO     GPIO_NUM_9    /* rojo  (NRST) */
#define IMU_SPI_CLOCK_HZ (3000 * 1000) /* el techo del componente (BNO08X_SPI_MAX_CLOCK_HZ) */
#define IMU_RV_PERIOD_US (10000)       /* vector de rotacion a 100 Hz (el ARRANQUE; la tecla H lo cambia) */
#define IMU_RV_RATE_HZ   (1000000 / IMU_RV_PERIOD_US)
/* (fase 15) Tasas que admite la tecla H, para el vector de rotacion y el
 * giroscopo a la vez. Techo del datasheet (BNO08X, Fig. 6-16): 400 Hz para
 * los dos; el mismo apartado avisa de que no todos los sensores pueden ir a
 * la vez a su maximo, por eso la linea B y la I imprimen la tasa REAL de cada
 * uno (el modulo puede dar entre 0,9 y 2,1 veces lo pedido, 6.9). Latencia
 * tipica del datasheet (Fig. 6-15): 6,6 ms a 100 Hz, 3,7 ms a 200 Hz. */
static const int IMU_HZ_ESC[] = { 100, 200, 400 };
#define IMU_N_HZ           3
#define IMU_HZ_INICIAL     0            /* 100 Hz al encender, como hasta la fase 14 */
#define IMU_EDAD_MUESTRA_MAX_US 200000  /* una edad de muestra mayor que esto no es creible: se cuenta como invalida */
#define IMU_ESPERA_PRIMER_US (5000000) /* 5 s para el primer informe */

/* --------------------------- Divisor de bateria --------------------------- */
#define BAT_RATIO       4.0215f         /* (R10 + R9) / R9 medido en circuito (fase 4) */
#define BAT_CH          ADC_CHANNEL_0   /* GPIO1 = ADC1_CH0 */
#define BAT_ATTEN       ADC_ATTEN_DB_12
#define ADC_MUESTRAS    32              /* promedio por linea (como la fase 4) */
#define ADC_RAW_MAX     4095
#define ADC_TECHO_MV    3100            /* datasheet ESP32-S3, atenuacion 12 dB */
#define ADC_ERROR_MV    50

/* ------------------------------- Ritmos ---------------------------------- */
#define PERIODO_TECLADO_MS 10
#define PERIODO_INFORME_MS 1000
#define PASADAS_ENC_OTRO   10           /* fuera del lazo, los dos encoders cada 10 ms */
#define IGNORAR_TECLAS_MS  3000         /* lo que llegue antes se tira (eco del arranque) */
#define MAX_BYTES_LECTURA  2            /* mas bytes en 10 ms = rafaga de eco */
#define AUTOREPETICION_MS  60           /* el mismo byte antes de 60 ms = tecla mantenida (fase 10: ~41 ms) */
#define VIGILANTE_MS       5000         /* prueba de 0x36 en los dos buses */
#define VIGILANTE_TIMEOUT_MS 20

/* --------------------------- Ensayo de 10 min ---------------------------- */
#define ENSAYO_S           600          /* 10 minutos: el criterio del plan */
#define PASO_OBJ_S         5            /* cada 5 s, los dos motores cambian de extremo */
#define OBJ_AMPLITUD_RAD   (20.0f * (float)M_PI / 180.0f)   /* +-20 grados */

#define RAD_A_GRADOS       (180.0f / (float)M_PI)

/* ---------------------- (FASE 14) Modo equilibrio ------------------------ */
/* Todos estos numeros salen de _NOTAS_ASISTENTE/26_DISEÑO_EQUILIBRIO.md («26»);
 * entre parentesis, el parrafo. Son eleccion del procedimiento salvo lo que
 * se dice MEDIDO o CALCULADO.
 *
 * Escaleras de ganancias (26 par. 4). Una pulsacion = un escalon; en los
 * topes la tecla no hace nada. Arranque 3 / 0 / 0 en CADA encendido: nada
 * se guarda en la NVS. CALCULADO por el arquitecto (no medido): Kp_min =
 * m g r / Ktau = 7,7-12,9 V/rad (m 1,380 kg y r 0,040 m MEDIDOS; Ktau
 * 0,042-0,070 N m/V del datasheet y R_fase 2,8 ohm), Kp de trabajo esperado
 * 15-26 (escalones 18 y 27); Kd de partida 1,4 Kp_min / w0 = 1,5-2,6
 * V/(rad/s) con w0 = 7,0 rad/s MEDIDO (pendulo colgado, 26/10/2026); por eso
 * la escalera de Kd llega a 3,0. */
static const float EQ_KP[] = { 3.0f, 5.0f, 8.0f, 12.0f, 18.0f, 27.0f, 40.0f };        /* V/rad */
/* (fase 15) Kd sigue mas alla de 3,0 (4, 5, 6): el rebote tras un empujon
 * pide mas amortiguamiento y 3,0 era el tope. Se arranca en 3,0 igual. */
static const float EQ_KD[] = { 0.0f, 0.1f, 0.2f, 0.35f, 0.5f, 0.8f, 1.2f, 2.0f, 3.0f,
                               4.0f, 5.0f, 6.0f };                                       /* V/(rad/s) */
static const float EQ_KV[] = { 0.0f, 0.05f, 0.10f, 0.15f, 0.20f, 0.30f };             /* V/(rad/s) */
#define EQ_N_KP            ((int)(sizeof(EQ_KP) / sizeof(EQ_KP[0])))
#define EQ_N_KD            ((int)(sizeof(EQ_KD) / sizeof(EQ_KD[0])))
#define EQ_N_KV            ((int)(sizeof(EQ_KV) / sizeof(EQ_KV[0])))
/* DECIDIDO 27/10/2026 (alumno): las ganancias con las que el robot se
 * sostuvo 155 s sin caerse (log 261027-205857: err rms 0,54 gr, max 1,48 gr,
 * 0 % saturado, recorrido -9..+5 cm, rumbo FOC1 130 / FOC2 133 gr; la mano lo
 * rozo al principio y despues nada, segun el alumno) pasan a ser las de
 * arranque, con el theta0 automatico a 0,4 y la sujecion de rumbo encendida.
 * Antes: indices 0/0/0 (Kp 3, Kd 0, Kv 0), la escalera de 26 par. 4. Las
 * teclas f/F d/D y/Y A G siguen cambiandolas en marcha; nada se guarda en
 * la NVS. */
#define EQ_KP_INICIAL      5            /* Kp 27 */
#define EQ_KD_INICIAL      8            /* Kd 3,0 */
#define EQ_KV_INICIAL      5            /* Kv 0,30 */

/* Techo de Uq (26 par. 5): 2,8 V = 1,0 A continuos con R_fase 2,8 ohm. El
 * pico de 4,2 V NO se usa en esta fase. La rampa lleva el techo de 0 a 2,8 V
 * en 500 ms al entrar, para que la primera pasada no de un golpe. */
#define EQ_TECHO_V         2.8f
#define EQ_RAMPA_MS        500
/* Cortes en equilibrio (26 par. 5) */
#define EQ_CAIDA_GR        20.0f        /* |pitch - theta0| > 20 gr ... */
#define EQ_CAIDA_MS        20           /* ... durante 20 ms seguidos: CORTE_CAIDA */
#define EQ_ROLL_GR         30.0f        /* |roll| > 30 gr: CORTE_CAIDA inmediato */
#define EQ_IMU_EDAD_MAX_MS 50           /* foto de la IMU mas vieja que esto: CORTE_IMU */
#define EQ_IMU_EDAD_ENTRAR_MS 30        /* para ENTRAR, la foto tiene que ser mas nueva que esto */
#define EQ_SAT_FRAC        0.98f        /* "saturada" = |u_avance| >= 98 % del techo de 2,8 V */
#define EQ_SAT_MS          300          /* saturada 300 ms seguidos: CORTE_SATURACION */
#define EQ_RECORRIDO_GR    720.0f       /* una rueda > 720 gr desde la entrada (0,50 m con r 0,040 m): CORTE_RECORRIDO */
#define EQ_DIFERENCIA_GR   720.0f       /* |avance FOC1 - avance FOC2| > 720 gr: CORTE_GIRO.
                                         * CORREGIDO 28/10/2026 (fase 18, cabecera R6): era 360, que con
                                         * la inferencia rumbo = 0,323 a_d son ~58 gr de rumbo; un giro
                                         * mandado de +-45 gr lo rozaba. 720 = ~116 gr de rumbo.
                                         * CORREGIDO 27/10/2026: era 180. Sin control de giro el robot
                                         * gira libre hacia cualquier lado (FOC1 74/FOC2 254 y FOC1 198/
                                         * FOC2 18 en el mismo log 261027-204521) y el corte acababa la
                                         * mitad de las tiradas; ahora hay sujecion de rumbo (abajo) y
                                         * el corte queda solo para un giro de verdad (~media vuelta). */
/* (27/10/2026) THETA0 AUTOMATICO. Con Kp 27, Kd 3 y Kv 0,30 el pitch ya se
 * sujeta (err rms 0,39-0,73 gr) pero el robot se va rodando a velocidad
 * casi constante (ws 1-2,7 rad/s, log 261027-204521): el theta0 de la tecla
 * e no es el punto de equilibrio de verdad (una diferencia de decimas de
 * grado basta) y, sin termino de posicion, la ley lo compensa rodando. La
 * correccion: mientras equilibra, theta0 se mueve despacio en contra del
 * rodar: theta0 -= K_trim x ws x dt (si rueda adelante, theta0 baja, el error
 * sube y la ley empuja mas adelante para echar el cuerpo atras y frenar).
 * Es lo mismo que un termino de POSICION de la rueda con el mismo signo que
 * Kp (Kx = Kp x K_trim, en rad: con Kp 27 y K_trim 0,4 gr/rad, 0,19 V por
 * radian de rueda). Se limita a +-5 gr del theta0 de la e, y el valor
 * corregido se queda para la tirada siguiente (no hace falta repetir e).
 * Tecla A: 0 -> 0,2 -> 0,4 -> 0,8 -> 0 (gr/s por rad/s). */
static const float EQ_TRIM[] = { 0.0f, 0.2f, 0.4f, 0.8f };   /* (gr/s)/(rad/s) = gr por rad de rueda */
#define EQ_N_TRIM          4
#define EQ_TRIM_INICIAL    2            /* 0,4 */
#define EQ_TRIM_MAX_GR     5.0f         /* theta0 no se aleja mas de 5 gr del de la e */
/* (fase 16) QUEDARSE QUIETO: termino de posicion explicito (cabecera, P1-P3).
 *  - Radio de rueda: 0,040 m (rueda de 80 mm con neumatico, medida con regla
 *    por el alumno el 26/10/2026; 26_DISENO_EQUILIBRIO.md par. 4).
 *  - Kx en gr de theta0 por cm de posicion. Referencia: el theta0 automatico
 *    a 0,4 gr por rad de rueda = 0,4 gr / 4 cm = 0,1 gr/cm. La escalera
 *    arranca en 0,02 (el 20 %, como pide el encargo) y sube hasta 0,4: un
 *    lazo de posicion LENTO (periodo de 3-5 s) puede pedir mas Kx que el del
 *    theta0 automatico, que se mecia con ~7 s; el banco decide hasta donde.
 *    Si el robot empieza a mecerse adelante y atras, J (bajar) ANTES de nada.
 *  - Kxd: factor x 2 raiz(Kx / g) en SI (critico del modelo de masa puntual,
 *    inferencia). Factor 1 al encender, tecla B: 1 -> 0 -> 0,5 -> 1.
 *  - Tope de theta0: 8 gr alrededor de theta0_base (el encargo pide 8-10;
 *    con Kx 0,4 gr/cm eso son 20 cm, y el corte de recorrido esta a 50 cm).
 *  - Escalon de la tecla E: +5 cm (adelante) desde donde esta el robot.
 *  - Criterios de la linea EQ POS (los del encargo de la fase 16): escalon,
 *    llegar a |x - x_ref| <= 1 cm en <= 4 s y quedarse dentro de +-2 cm los
 *    10 s siguientes; pulso T, volver a <= 2 cm (se mira que los ultimos 3 s
 *    de una ventana de 10 s esten dentro). */
#define EQ_RUEDA_R_M       0.040f
static const float EQ_KX[] = { 0.01f, 0.02f, 0.05f, 0.10f, 0.20f, 0.30f, 0.40f };   /* gr / cm */
#define EQ_N_KX            ((int)(sizeof(EQ_KX) / sizeof(EQ_KX[0])))
#define EQ_KX_INICIAL      6            /* 0,40 gr/cm: DECIDIDO 28/10/2026 (alumno), fase 18. Era 1 (0,02) */
/* (28/10/2026, banco) El critico del modelo es DEMASIADO para este robot: con
 * factor 1,0 y Kx 0,30 se cae (theta0 salta 12 gr en 0,6 s). La escalera de la
 * tecla B baja hasta 0,1 para poder meter amortiguamiento sin tumbar el lazo. */
static const float EQ_KXD_FACTOR[] = { 0.0f, 0.1f, 0.25f, 0.5f, 1.0f };   /* x el critico; tecla B cicla en este orden */
#define EQ_N_KXD           5
#define EQ_KXD_INICIAL     EQ_POS_KXD_INICIAL   /* indice 0 = factor 0,0: medido que con 1,0 el robot se cae */
#define EQ_POS_SIGNO_INICIAL (+1)       /* el del theta0 automatico; se comprueba en el banco (tecla S) */
/* Filtro de la velocidad para el amortiguamiento Kxd (28/10/2026, banco de la
 * fase 16): la velocidad de la rueda que sale del encoder es ruidosa (+-1 rad/s
 * pasada a pasada) y con Kxd sin filtrar metia en theta0 saltos de ~1 gr cada
 * 100 ms; con Kx 0,30 aquello toco el tope de 8 gr y tumbo el robot. Se
 * amortigua con un pasa-bajos de primer orden de 0,4 s: a 1 Hz quita el 63 %
 * del ruido y al periodo del lazo de posicion (~3,4 s medido) solo cuesta 36
 * grados de fase, que la derivada (90) sigue dejando en amortiguamiento. */
#define EQ_POS_TAU_V_S     0.4f

/* (28/10/2026, banco de la fase 16) EL AMORTIGUAMIENTO Kxd NO VALE AQUI, y se
 * deja apagado de arranque: con Kx 0,30 el lazo oscila con un periodo de 3,4 s
 * y +-2,5 cm SIN Kxd (31 s y 98 s sin caerse), y con Kxd al critico se cae a
 * los 5-7 s (logs 261028-123527 y -130844: theta0 pasaba de +12,7 a -0,9 gr en
 * 0,6 s, porque 15-20 cm/s de velocidad dan 4-5 gr de theta0 y el lazo de
 * pitch no llega). La regla 2 raiz(Kx/g) supone un cuerpo rigido sobre las
 * ruedas; este robot ya lleva el amortiguamiento en Kv + Kd. Tecla B lo puede
 * volver a encender para comparar.
 *
 * LO QUE QUEDA: un integrador LENTO sobre theta0_base quita el desfase que
 * deja parado el robot a delta/Kx de la referencia (0,48 gr -> 2,4 cm con
 * Kx 0,20). Tiempo integral 20 s (cinco veces el periodo del lazo, para que no
 * anime la oscilacion) y tope de +-3 gr, con el mismo signo que la P. Se pone
 * a cero al entrar y cada vez que se mueve x_ref. */
#define EQ_POS_KXD_INICIAL 0            /* indice 0 de EQ_KXD_FACTOR = factor 0,0: Kxd apagado (medido) */
#define EQ_POS_TI_S        20.0f
#define EQ_POS_INT_MAX_GR  3.0f
#define EQ_POS_TH0_MAX_GR  8.0f
#define EQ_POS_ESCALON_CM  5.0f
#define EQ_G_MS2           9.81f
#define EQ_SEG_LLEGA_CM    1.0f         /* escalon: "llega" = |x - x_ref| <= 1 cm */
#define EQ_SEG_LLEGA_MAX_S 4.0f         /* ... en <= 4 s */
#define EQ_SEG_DENTRO_CM   2.0f         /* y despues dentro de +-2 cm (pulso: vuelve a <= 2 cm) */
#define EQ_SEG_QUEDA_S     10.0f        /* ... durante 10 s */
#define EQ_SEG_NO_LLEGA_S  14.0f        /* escalon sin llegar en 14 s: se cierra el seguimiento */
#define EQ_SEG_PULSO_S     10.0f        /* pulso: ventana de 10 s */
#define EQ_SEG_PULSO_FIN_S 3.0f         /* ... y "vuelve" = los ultimos 3 s dentro de 2 cm */

/* (fase 17, cabecera G1) Ensayo de arranque: rampa de Uq a escalones */
#define ARR_PASO_V         0.020f       /* escalon de 20 mV (el del encargo) */
#define ARR_PASO_MS        250          /* cada escalon dura 250 ms */
#define ARR_UQ_MAX_V       1.50f        /* tope de la rampa: si no arranca aqui, NO ARRANCA (1,5 V / 2,8 ohm = 0,54 A) */
#define ARR_GIRA_GR        10.0f        /* "arranca" = 10 gr desde el principio de la rampa (> 2 periodos de 4,3 gr del par de retencion) */
#define ARR_QUIETO_GR      1.0f         /* "se para" = menos de 1 gr en la segunda mitad de un escalon */
#define ARR_REPOSO_MS      1000         /* 1 s a 0 V antes de cada rampa: mide el ruido de wrel en reposo */
#define ARR_POR_SENTIDO    3            /* repeticiones por sentido (el encargo pide 3) */
#define ARR_N              (2 * ARR_POR_SENTIDO)   /* rampas por serie: + - + - + - */
#define ARR_RECORRIDO_GR   720.0f       /* corte de la serie: el mismo 720 gr (0,50 m) del equilibrio */
#define ARR_OBJ_FOC1       0
#define ARR_OBJ_FOC2       1
#define ARR_OBJ_LAS_DOS    2
#define ARR_OBJ_GIRO       3            /* (fase 18) las dos ruedas en sentidos opuestos: el signo de u_giro, EN EL AIRE */
#define ARR_N_OBJ          4
/* (fase 17, cabecera G2) Compensacion de la friccion */
#define F17_UF_PASO_V      0.020f       /* teclas 8 / 9 */
#define F17_UF_MAX_V       1.00f        /* tope de seguridad de U_f (elegido, no medido) */
/* U_f de arranque (28/10/2026, Bloque 2, log 261028-160441): tension de PARADA de las dos ruedas en el
 * suelo, media de las 8 rampas no descartadas = 0,30 V (sin las 2 dudosas, 0,37). Se toma la
 * baja: quedarse corto es seguro, pasarse puede crear un ciclo limite. La compensacion sigue APAGADA al
 * arrancar (tecla O): esto solo ahorra 15 pulsaciones de 9 tras cada apagado. */
#define F17_UF_INICIAL_V   0.30f
#define F17_ZM_ENTRA_RAD_S 0.15f        /* |wrel| por encima: la compensacion toma el signo */
#define F17_ZM_SALE_RAD_S  0.075f       /* |wrel| por debajo: vuelve a 0 (histeresis: no castanetea en reposo) */
/* (fase 17, cabecera G3) Estimador dx/dt sobre 10 pasadas */
#define F17_VEL_PASADAS    10
/* (27/10/2026) SUJECION DE RUMBO (el u_giro reservado en 26 par. 8). Lleva
 * las dos ruedas a avanzar lo mismo: u_giro = -(KP x a_d + KD x w_d), con
 * a_d = (avance FOC1 - avance FOC2)/2 en rad y w_d igual con las velocidades
 * (las dos en el sentido "adelante" de cada rueda). Si FOC1 va por delante,
 * u_giro < 0: FOC1 empuja menos y FOC2 mas. Tope de 0,8 V, con la misma rampa
 * de entrada. Tecla G: encender / apagar. */
#define EQ_GIRO_MAX_V      0.8f
/* (fase 18, cabecera R3-R7) RUMBO MANDADO. La sujecion de arriba (a_d de las
 * ruedas) se sustituye por un seguidor del rumbo con la IMU. */
#define EQ_GIRO_SIGNO      (+1)         /* +1: u_giro positivo (FOC1 adelante, FOC2 atras) gira el robot a su
                                         * IZQUIERDA (yaw +). INFERENCIA del log 261028-133858 (yaw / a_d =
                                         * +0,323, r2 0,99): FOC1 es la rueda derecha. Se comprueba en el banco. */
static const float EQ_GIRO_KPSI[] = { 1.0f, 2.0f, 3.0f, 4.5f, 6.0f, 8.0f, 10.0f };   /* V/rad de rumbo */
#define EQ_N_KPSI          ((int)(sizeof(EQ_GIRO_KPSI) / sizeof(EQ_GIRO_KPSI[0])))
#define EQ_KPSI_INICIAL    3            /* 4,5 V/rad: elegida por la escalera del Bloque 5 (log 261029-120352: 90 gr en 1,03-1,07 s, 1 %; con 3,0 el de +90 tardaba 3,43 s y se quedaba 2,3 gr pasado, log 261029-115619). Era 2 (3,0) */
static const float EQ_GIRO_KR[] = { 0.0f, 0.2f, 0.4f, 0.6f, 0.9f, 1.2f, 1.6f };      /* V/(rad/s) de gz */
#define EQ_N_KR            ((int)(sizeof(EQ_GIRO_KR) / sizeof(EQ_GIRO_KR[0])))
#define EQ_KR_INICIAL      3            /* 0,6 V/(rad/s) ~ 0,2 / 0,323 (inferencia) */
#define EQ_GIRO_K_ODO      0.323f       /* rumbo = SIGNO x 0,323 x a_d (fuente RUEDAS): INFERENCIA, cabecera R2 */
#define GIRO_FUENTE_RV     0            /* yaw del vector de rotacion (con magnetometro) */
#define GIRO_FUENTE_GIRO   1            /* gz integrado (solo giroscopo): el de ARRANQUE desde el 29/10/2026 */
#define GIRO_FUENTE_RUEDAS 2            /* a_d de los encoders x 0,323 */
#define GIRO_N_FUENTES     3
static const char *const GIRO_FUENTE_TXT[GIRO_N_FUENTES] = { "IMU", "GIROSCOPO", "RUEDAS" };
#define EQ_GIRO_LLEGA_GR   2.0f         /* criterio (a): llegar a +-2 gr */
#define EQ_GIRO_FASE1_S    6.0f         /* la linea del escalon sale a los 6 s */
#define EQ_GIRO_FASE2_S    36.0f        /* la del sostenido, a los 36 s (30 s de sostener) */
#define EQ_GIRO_CORTE_GR   30.0f        /* CORTE_RUMBO: |e| > minimo desde el cambio + 30 gr ... */
#define EQ_GIRO_CORTE_MS   200          /* ... durante 200 ms */

/* (fase 19, cabecera A1-A5) La altura: tres posturas de las patas */
#define ALT_N              3
#define ALT_BAJA           0
#define ALT_NOMINAL        1
#define ALT_ALTA           2
static const char *const ALT_NOMBRE[ALT_N] = { "BAJA", "NOMINAL", "ALTA" };
/* us de [postura][pata L (S1), pata R (S2)]. DECIDIDO 29/10/2026 (alumno), opcion (b):
 * 2,5 gr dentro de los limites en vigor (L 1265..1582, R 1408..1733), las dos al mismo
 * theta calculado: BAJA -34,5 gr, ALTA -60,5 gr. La NOMINAL es SERVO_NOMINAL_US (fase 13). */
static const int ALT_US[ALT_N][2] = { { 1291, 1708 }, { 1424, 1571 }, { 1556, 1444 } };
static const float ALT_RAMPA_S[] = { 1.0f, 2.0f, 3.0f, 4.0f };   /* s para TODO el recorrido baja <-> alta (tecla *) */
#define ALT_N_RAMPA        4
#define ALT_RAMPA_INICIAL  1            /* 2 s: el del encargo ("empieza en 2 s y ajustala") */
#define ALT_RECORRIDO_GR   26.0f        /* theta calc de BAJA (-34,5) a ALTA (-60,5) */
#define ALT_RAMPA_MIN_S    0.2f         /* una rampa nunca mas corta que esto (un resto de pocos us) */
#define ALT_TABLA_OFF      0            /* tecla /: la tabla no se aplica (control) */
#define ALT_TABLA_SALTO    1            /* al llegar, theta0 y Kd de la tabla de golpe */
#define ALT_TABLA_INTERP   2            /* durante la rampa, con el mismo lambda que las patas */
#define ALT_TABLA_INICIAL  ALT_TABLA_INTERP  /* MEDIDO 29/10/2026: SALTO da golpe en los cambios con la BAJA
                                                (dx 3,7-4,3 cm, err 2,19 gr tras la rampa); INTERPOLA no
                                                (dx 0,9-1,4 cm, err <= 1,34 gr). Volcados 261029-200545 / -200916 */
static const char *const ALT_TABLA_TXT[3] = { "APAGADA", "SALTO", "INTERPOLA" };
#define ALT_KD_REF         3.0f         /* Kd de la nominal (escalera de la fase 14, 4273b87) */
#define ALT_KD_MIN         1.0f         /* recorte del Kd calculado por postura (seguridad, no medido) */
#define ALT_KD_MAX         6.0f         /* = el tope de la escalera de Kd */
#define ALT_ERR_MAX_GR     5.0f         /* criterio del cambio: |pitch - theta0| <= 5 gr */
#define ALT_ASIENTA_GR     2.0f         /* "asentado" = |err| <= 2 gr (el maximo de una tirada quieta buena,
                                         * criterio 'bien' de 26 par. 4; quieto se han medido 1,4-1,7 gr) */
#define ALT_ASIENTA_MAX_S  2.0f         /* criterio: asentado en <= 2 s desde el final de la rampa */
#define ALT_FASE1_S        5.0f         /* la linea EQ ALT k sale 5 s despues del final de la rampa */
#define ALT_QUIETO_S       30.0f        /* y la de QUIETO, 30 s despues de esa (o de la tecla =) */
#define ALT_QUIETO_RMS_GR  1.0f         /* criterio: pitch rms <= 1 gr ... */
#define ALT_QUIETO_DX_CM   1.60f        /* ... y vaiven <= el de la nominal (fase 17, 1,60 cm) */
#define ALT_E_DESV_MAX_GR  1.5f         /* toma de theta0 en equilibrio: mas desviacion en 1 s = se movia.
                                           Era 1,0: en la ALTA el robot vibra (desv 0,95-1,19 gr) y 5 de 7
                                           tomas se rechazaban con la media dentro de 6,37-6,74 gr. SIN PROBAR */
#define PEND_MS            12000        /* tecla 7: 12 s de captura del giroscopo */
#define PEND_N             1400         /* muestras (12 s a 100 Hz, con margen) */
#define PEND_HIST_RAD_S    0.05f        /* histeresis del paso por cero */
#define PEND_PICO_MIN_RAD_S 0.15f       /* una media oscilacion vale si su pico pasa de esto */
#define PEND_MIN_MEDIAS    4            /* menos medias oscilaciones validas = no se da T */
/* Condiciones para entrar con q (26 par. 5) */
#define EQ_ENTRAR_ERR_GR   5.0f         /* |pitch - theta0| < 5 gr */
#define EQ_ENTRAR_ROLL_GR  10.0f        /* |roll| < 10 gr */
/* Tecla e: theta0 = media del pitch durante 1 s (26 par. 3) */
#define EQ_TH0_MAX_GR      15.0f        /* |media| <= 15 gr */
#define EQ_TH0_DESV_MAX_GR 0.5f         /* desviacion <= 0,5 gr (si no, no estaba quieto) */
#define EQ_TH0_MS          1000
/* Tecla r: signos de las ruedas rodando el robot a mano (26 par. 3) */
#define EQ_RUEDAS_MS       3000         /* ventana para rodarlo unos 10 cm hacia delante */
#define EQ_RUEDAS_MIN_GR   60.0f        /* cada rueda tiene que girar al menos esto */
#define EQ_RUEDAS_COC_MIN  0.8f         /* 0,8 <= |d1|/|d2| <= 1,25: las dos ruedas giran lo mismo */
#define EQ_RUEDAS_COC_MAX  1.25f
/* (fase 14, commit 2) SIGNOS "ADELANTE" DE LAS RUEDAS, MEDIDOS: ya no hace
 * falta la tecla r en cada arranque. Medidos con r tres veces con el mismo
 * resultado (FOC1 hacia atras = -1, FOC2 hacia delante = +1, por el espejo):
 * logs device-monitor-261027-185623 (Bloque 0, d -174,4 / +191,8 gr),
 * 261027-191141 (-194,2 / +212,4) y 261027-191733 (-202,5 / +238,4), y el
 * Bloque 1 (inclinar morro abajo) llevo las dos ruedas hacia delante con
 * ellos (261027-191141 y -191733). Valen con el sentido del encoder de la
 * NVS con el que se midieron: CCW (-1) en los dos; si la NVS se regraba con
 * otro sentido, q lo rechaza (EQRZ_SENTIDO) y hay que volver a medir con r.
 * La tecla r queda como COMPROBACION: dice si lo medido coincide con esto.
 * Nota (26/10-27/10/2026): en las seis r, FOC2 giro siempre un 10-30 % mas
 * que FOC1 (|d1|/|d2| 0,68-0,91): el robot se curva hacia FOC1 al rodarlo o
 * las ruedas no son iguales; sin explicar, se vigila en el equilibrio. */
static const int EQ_SIGNO_INICIAL[2]     = { -1, +1 };
static const int EQ_SIGNO_DIR_INICIAL[2] = { -1, -1 };   /* sentido de la NVS al medirlos (CCW) */
/* Registro y vigilancia */
#define EQ_LINEA_MS        100          /* una linea EQ cada 100 ms en equilibrio */
#define EQ_PERRO_MS        50           /* el lazo lleva 50 ms sin pasada: EN a 0 */
#define EQ_PERRO_TICK_MS   10           /* el perro mira cada 10 ms */
#define EQ_CRUCE_HIST_GR   0.3f         /* histeresis de los cruces por cero del error (que el ruido no cuente) */
/* (fase 15) PULSO DE PAR REPETIBLE (tecla T, solo en equilibrio). Suma +A
 * voltios a la u comun de las dos ruedas durante EQ_PULSO_MS y graba el error
 * de cada pasada durante EQ_PULSO_VENTANA_MS; luego la tarea de informe saca
 * de ese registro el pico A, el rebote B y B/A (linea EQ T).
 *  - Amplitudes (tecla U): 0,5 / 1,0 / 1,5 / 2,0 V, empezando por la mas
 *    pequena (seguridad: no se sube hasta que la pequena se recupere limpia).
 *    Escala: con Kp 27 V/rad, 1 V es lo que la ley pone ante un error de
 *    1/27 rad = 2,1 gr, o sea del orden de los empujones de la fase 14
 *    (2,8-6,2 gr). En reposo la u llega a 1,14-1,31 V (EQ FIN, logs del
 *    27-28/10): con 1,5 V el total roza el techo de 2,8 V y con 2,0 V lo pasa
 *    (se recorta: el pulso real es menor; la linea lo dice con 'sat').
 *  - 150 ms: un sexto del periodo del pendulo colgado (0,90 s, MEDIDO), corto
 *    frente a la recuperacion (~2 s): actua como un golpe, no como un empuje
 *    sostenido; y por debajo de los 300 ms del CORTE_SATURACION, asi que el
 *    pulso por si solo no puede disparar ese corte (ni con 2,0 V).
 *  - 4 s de registro: el doble de los 2 s del criterio de vuelta.
 *  - Signo: siempre +A (empuja las ruedas adelante); con eso el cuerpo se va
 *    primero hacia atras. Un solo sentido = una sola entrada, repetible; el
 *    otro sentido queda sin medir (limite declarado). */
static const float EQ_PULSO_V[] = { 0.5f, 1.0f, 1.5f, 2.0f };
#define EQ_N_PULSO         4
#define EQ_PULSO_INICIAL   0            /* 0,5 V */
#define EQ_PULSO_MS        150
#define EQ_PULSO_VENTANA_MS 4000
#define EQ_PULSO_N         1600         /* pasadas grabadas: 4 s a 400/s de sobra (el lazo va a ~275/s) */
#define EQ_PULSO_ESPERA_MS 2000         /* desde la entrada (rampa de 500 ms + asentarse) */
#define EQ_PULSO_ERR_INI_GR 1.0f        /* para disparar, |err| < 1 gr: que salga de quieto */
#define EQ_PULSO_VUELTA_GR 1.0f         /* 'vuelve' = |err| <= 1 gr hasta el final del registro */
#define EQ_PULSO_A_MIN_GR  2.0f         /* un pico A menor que esto es poca perturbacion para un B/A fiable */
#define EQ_PULSO_BA_MAX    0.5f         /* criterio de la fase 15: B/A <= 0,5 */

/* --------------------- Consola para los mensajes de la libreria ---------- */
/* SimpleFOCDebug escribe en un objeto Print; el Serial del puerto es la UART0,
 * que aqui no se mira (la consola es el USB nativo). */
class ConsolaUSB : public Print {
public:
    size_t write(uint8_t c) override { vigilar(c); return (fputc((int)c, stdout) == EOF) ? 0 : 1; }
    size_t write(const uint8_t *b, size_t n) override { for (size_t k = 0; k < n; k++) vigilar(b[k]); return fwrite(b, 1, n, stdout); }

    /* (robot) La comprobacion de pares de polos de initFOC() NO cambia lo que
     * devuelve initFOC() en esta version de arduino-foc (BLDCMotor.cpp:251-254:
     * solo imprime "MOT: PP check: fail"). Para que una calibracion con ese
     * fallo no salga como buena (y 'k' no la grabe), se vigila el texto que
     * la libreria escribe aqui: "fail" pone pp_fallo a 1. calibrar() lo
     * borra antes y lo mira despues. */
    volatile bool pp_fallo = false;

private:
    void vigilar(uint8_t c)
    {
        static const char PATRON[] = "PP check: fail";
        if (c == (uint8_t)PATRON[pos]) {
            pos++;
            if (PATRON[pos] == '\0') { pp_fallo = true; pos = 0; }
        } else {
            pos = (c == (uint8_t)PATRON[0]) ? 1 : 0;
        }
    }
    size_t pos = 0;
};
static ConsolaUSB consola;

/* ------------------ AS5600 que no confunde un fallo con un angulo -------- */
/* Ademas de lo de la fase 10 (devolver el ultimo angulo bueno y contar el
 * fallo), MIDE lo que dura la lectura I2C: es el trozo que hay que desglosar
 * para saber en que se van los 1,13 ms del lazo. Solo la llama la tarea del
 * lazo (y el init, antes de arrancar las tareas). */
/* ---------- (robot) Tabla de correccion del encoder (decision del alumno) ----------
 * DECIDIDO 26/10/2026 (alumno): los imanes pegados quedaron algo descentrados y
 * el angulo del AS5600 no es lineal a lo largo de la vuelta (prueba 'x', log
 * 261026-165657: tramos de 1/11 de vuelta entre 26,5 y 39,4 grados en FOC1 y
 * entre 28,4 y 38,4 en FOC2, cuando todos tendrian que medir 32,73). No se
 * desmonta nada: se corrige por programa. La tabla guarda, para LUT_N trozos
 * de la vuelta del encoder, el error medido (rad de eje); al leer se resta
 * interpolando entre trozos. Se mide con 'l' (lazo abierto, ida y vuelta para
 * cancelar el retraso del rotor) y se graba en la NVS con 'L'. */
#define LUT_N              64
static float         g_lut[2][LUT_N];        /* error (rad) en el centro de cada trozo */
static volatile bool g_lut_on[2] = { false, false };
static volatile bool g_lut_crudo = false;    /* true = leer SIN corregir (mientras se mide) */

static float lut_error(int i, float a)       /* a en [0, 2pi) */
{
    const float paso = 2.0f * (float)M_PI / (float)LUT_N;
    float f = a / paso - 0.5f;                /* posicion respecto a los centros */
    int   k = (int)floorf(f);
    const float w = f - (float)k;
    const int k0 = (k % LUT_N + LUT_N) % LUT_N;
    const int k1 = (k0 + 1) % LUT_N;
    return g_lut[i][k0] * (1.0f - w) + g_lut[i][k1] * w;
}

class AS5600Seguro : public AS5600 {
public:
    AS5600Seguro(i2c_port_t p, gpio_num_t scl, gpio_num_t sda, int indice) : AS5600(p, scl, sda), idx(indice) {}

    float getSensorAngle() override
    {
        const int64_t t0 = esp_timer_get_time();
        float a = AS5600::getSensorAngle();
        const int64_t t1 = esp_timer_get_time();

        us_lectura = (uint32_t)(t1 - t0);
        lecturas   = lecturas + 1;

        if (a < 0.0f) {                    /* la clase devuelve -1 si falla el I2C */
            errores  = errores + 1;        /* sin ++: C++20 lo desaconseja en volatile */
            seguidos = seguidos + 1;
            return ultimo_angulo;          /* el ultimo bueno: no es un salto de vuelta */
        }
        seguidos = 0;
        ultimo_crudo = a;
        if (g_lut_on[idx] && !g_lut_crudo) {          /* (robot) correccion de la tabla */
            a -= lut_error(idx, a);
            const float dos_pi = 2.0f * (float)M_PI;
            if (a < 0.0f)    a += dos_pi;
            if (a >= dos_pi) a -= dos_pi;
        }
        ultimo_angulo = a;
        return a;
    }

    volatile uint32_t errores = 0;         /* fallos de I2C desde el arranque */
    volatile uint32_t seguidos = 0;        /* fallos seguidos (para el corte) */
    volatile uint32_t lecturas = 0;        /* lecturas buenas+fallidas desde el arranque */
    volatile uint32_t us_lectura = 0;      /* lo que duro LA ULTIMA lectura (us) */
    volatile float    ultimo_crudo = 0.0f; /* (robot) ultimo angulo SIN corregir, [0, 2pi) */

private:
    const int idx;
    float ultimo_angulo = 0.0f;
};

/* --------------------- Drivers, motores y encoders ----------------------- */
typedef struct {
    const char *nombre;
    int in1, in2, in3, en;
    int grupo_mcpwm;
} foc_def_t;

static const foc_def_t FOC[2] = {
    { "FOC1",  7,  6,  5,  4, 0 },   /* IN1 7, IN2 6, IN3 5, EN 4 (continuidad 06/10/2026) */
    { "FOC2", 18, 17, 16, 15, 1 },   /* IN1 18, IN2 17, IN3 16, EN 15 */
};

static BLDCDriver3PWM driver1(7, 6, 5, 4);       /* (IN1, IN2, IN3, EN) */
static BLDCDriver3PWM driver2(18, 17, 16, 15);
static BLDCMotor      motor1(PARES_POLOS);       /* sin R de fase: Uq = salida del PID */
static BLDCMotor      motor2(PARES_POLOS);
/* OJO: el constructor del AS5600 es (puerto, SCL, SDA) */
static AS5600Seguro   enc1(I2C_NUM_0, GPIO_NUM_41, GPIO_NUM_42, 0);
static AS5600Seguro   enc2(I2C_NUM_1, GPIO_NUM_39, GPIO_NUM_40, 1);

static BLDCDriver3PWM *const DRV[2] = { &driver1, &driver2 };
static BLDCMotor      *const MOT[2] = { &motor1, &motor2 };
static AS5600Seguro   *const ENC[2] = { &enc1, &enc2 };

/* -------------------------------- Servos --------------------------------- */
typedef struct {
    const char     *nombre;
    int             gpio;
    ledc_channel_t  canal;
} servo_def_t;

static const servo_def_t SERVO[2] = {
    { "S1", 47, LEDC_CHANNEL_2 },
    { "S2", 48, LEDC_CHANNEL_3 },
};

typedef enum { SERVO_PARADO = 0, SERVO_LENTO, SERVO_RAPIDO } servo_modo_t;

typedef struct {
    bool     activo;            /* recibe pulsos */
    servo_modo_t modo;          /* que hace el barrido */
    int      objetivo_us;       /* a donde se le ha mandado ir */
    int      actual_us;         /* lo que esta saliendo (avanza con la rampa) */
    uint32_t duty;              /* cuentas LEDC que estan saliendo (0 = sin pulso) */
    uint32_t err_ledc;          /* llamadas al LEDC con error desde el arranque */
    int      extremo;           /* 0 = theta -40, 1 = theta +40 (barrido) */
    int      espera_ms;         /* ms que lleva parado en el extremo */
} servo_est_t;

static servo_est_t SERVO_EST[2];       /* lo ESCRIBE el lazo (ordenes) y lo
                                        * lee/escribe el tick de control de los
                                        * servos (tarea de informe): son
                                        * palabras de 32 bits, atomicas en el
                                        * Xtensa, y un valor viejo dura un tick
                                        * de 10 ms. */
static bool        g_ledc_ok = false;

/* ---------------------------------------------------------------- Estado -- */
typedef enum { EST_REPOSO = 0, EST_ARMADO, EST_ARRANCANDO, EST_LAZO, EST_CALIBRANDO } estado_t;
static const char *const NOMBRE_ESTADO[] = { "REPOSO", "ARMADO", "ARRANCANDO", "LAZO", "CALIBRANDO" };

static volatile int  g_estado = EST_REPOSO;
static volatile int  g_escalon = ESCALON_ARRANQUE;
static volatile int  g_p_idx = P_VEL_INICIAL;
static volatile int  g_periodo = PERIODO_INICIAL;   /* indice en PERIODO_MS */
static volatile int  g_obj_20 = 0;                  /* 0: posicion inicial, 1: +20 grados */
static volatile int  g_pico_queda_s = 0;
static volatile uint32_t g_cortes = 0;
static volatile int  g_ensayo = 0;                  /* 1 = ensayo de 10 min en marcha */
static volatile int64_t g_ensayo_t0_us = 0;
static volatile int64_t g_ensayo_fin_us = 0;

/* Datos del arranque de produccion (lo que se anota a mano) */
typedef struct {
    volatile int hecha;          /* 0 nunca, 1 bien, -1 fallo */
    volatile int ms_init;        /* lo que duro motor.init() */
    volatile int ms_initfoc;     /* lo que duro motor.initFOC() */
    volatile int sentido;        /* motor.sensor_direction aplicado */
    volatile float cero;         /* motor.zero_electric_angle aplicado */
} prod_t;
static prod_t PROD[2] = { { 0, 0, 0, 0, 0.0f }, { 0, 0, 0, 0, 0.0f } };

/* (robot) R3: lo que mide 'c' (la busqueda de la fase 10, repetida en el
 * robot). Solo vive en la RAM: no llega a la NVS hasta pulsar 'k'. */
typedef struct {
    volatile int   hecha;        /* 0 nunca, 1 bien, -1 fallo (la ULTIMA 'c') */
    volatile int   veces;        /* 'c' hechas en este arranque */
    volatile int   sentido;      /* motor.sensor_direction encontrado */
    volatile float cero;         /* motor.zero_electric_angle encontrado (rad electricos) */
    volatile int   ms;           /* lo que duro initFOC() */
} cal_t;
static cal_t CAL[2] = { { 0, 0, 0, 0.0f, 0 }, { 0, 0, 0, 0.0f, 0 } };
#define ESPERA_CAL_MS      3000        /* aviso -> manos fuera -> initFOC() (como la fase 10) */

/* (robot) Prueba de linealidad del encoder ('x'): el campo da UNA vuelta de
 * eje entera en lazo abierto (11 vueltas electricas) y se apunta lo que mide
 * el encoder al final de cada vuelta electrica. Cada tramo tendria que medir
 * 360/11 = 32,73 grados; si los tramos varian mucho alrededor de la vuelta,
 * el encoder no es lineal (iman descentrado o inclinado), que es lo que haria
 * fallar la comprobacion de pares de polos aunque la vuelta entera mida 360. */
#define LIN_TRAMOS         PARES_POLOS
#define LIN_PASOS_TRAMO    250          /* pasos del campo por vuelta electrica */
#define LIN_PASO_MS        4            /* 250 x 4 ms = 1 s por tramo, 11 s por motor */
static float LIN[2][LIN_TRAMOS];        /* grados de eje medidos en cada tramo (con signo) */
static int   LIN_OK[2] = { 0, 0 };

/* ---------------------------- NVS (fase 12) ------------------------------ */
/* Lo que se guarda: version, cero y sentido de los dos motores y un CRC32 de
 * todo lo anterior. Al leer se exige version, CRC, sentido = +-1 y cero en
 * [0, 2*pi): un dato que no cumpla todo eso NO arranca el motor. */
typedef struct {
    uint32_t version;
    float    cero[2];             /* zero_electric_angle (rad) */
    int8_t   sentido[2];          /* sensor_direction: +1 CW, -1 CCW */
    uint8_t  relleno[2];
    uint32_t crc;                 /* esp_rom_crc32_le de los bytes anteriores */
} nvs_prod_t;

static nvs_prod_t        g_prod_nvs;               /* lo leido (o recien grabado y releido) */
static volatile bool     g_prod_ok = false;        /* hay datos de produccion validos */
static const char       *g_prod_motivo = "sin leer";
static bool              g_nvs_ok = false;         /* la NVS arranco */
static uint32_t          g_arranques = 0;          /* contador de arranques (este incluido) */
static int               g_apagado_en_marcha = -1; /* como acabo el arranque anterior: -1 ?, 0 parado, 1 en marcha */
static uint8_t           g_marcha_nvs = 0;         /* ultimo valor escrito de "en_marcha" */

/* ----------------------- Motor bloqueado (fase 12) ----------------------- */
/* Lo ESCRIBE la tarea del lazo y lo LEE la de informe, dentro de mux_lazo. */
typedef struct {
    int      activo;              /* 1 mientras dura el bloqueo */
    int      motor;               /* 0 = FOC1, 1 = FOC2 */
    int      cancelado;           /* 1 si lo paro ESPACIO o un corte */
    int64_t  t0_us;
    int      ms;                  /* duracion real al terminar */
    float    base;                /* shaft_angle al empezar (rad) */
    uint32_t n, n_sat;            /* pasadas y pasadas con Uq saturada */
    float    uq_max, uq_sum;      /* |Uq| maxima y suma (para la media) */
    float    mov_max;             /* |shaft_angle - base| maximo (rad) */
    float    uq, ua, ub, uc, mov; /* la ultima pasada */
} bloqueo_t;
static bloqueo_t        BLQ;
static volatile int     g_bloqueo = 0;             /* copia rapida de BLQ.activo */
static uint32_t         g_bloqueos = 0;            /* ensayos de bloqueo hechos */
static volatile float   g_bat_ultima = NAN;        /* ultima lectura del divisor (V) */

/* Posicion (rad de eje, con el sentido ya calibrado) al cerrar el lazo */
static float g_base[2] = { 0.0f, 0.0f };

/* ------------------------------ Ordenes y avisos ------------------------- */
typedef enum {
    ORD_ARMAR, ORD_ARRANCAR, ORD_OBJ, ORD_SUBIR, ORD_BAJAR, ORD_PERIODO, ORD_ENSAYO,
    ORD_SERVO_ENGANCHAR, ORD_SERVO_LENTO, ORD_SERVO_RAPIDO, ORD_VIGILANTE,
    ORD_P_BAJA, ORD_P_SUBE, ORD_PARAR, ORD_BLOQUEO1, ORD_BLOQUEO2, ORD_GRABAR_NVS, ORD_BORRAR_NVS,
    ORD_CALIBRAR, ORD_GRABAR_CAL,                    /* (robot) R3 */
    ORD_LINEALIDAD,                                  /* (robot) prueba del encoder */
    ORD_MEDIR_TABLA, ORD_GRABAR_TABLA,               /* (robot) tabla de correccion */
    ORD_EQ_SIGNOS, ORD_EQ_TH0, ORD_EQ_Q,             /* (fase 14) teclas r, e, q */
    ORD_EQ_KP_SUBE, ORD_EQ_KP_BAJA, ORD_EQ_KD_SUBE,  /* (fase 14) f F d D y Y */
    ORD_EQ_KD_BAJA, ORD_EQ_KV_SUBE, ORD_EQ_KV_BAJA,
    ORD_EQ_PULSO,                                    /* (fase 15) tecla T */
    ORD_ARR,                                         /* (fase 17) tecla M: ensayo de arranque */
    ORD_ALT_BAJA, ORD_ALT_SUBE, ORD_ALT_QUIETO,      /* (fase 19) teclas < > = */
    ORD_ALT_IR_BAJA, ORD_ALT_IR_NOMINAL, ORD_ALT_IR_ALTA   /* (fase 20) botones X Y B del mando */
} orden_t;

typedef enum {
    AV_ARMADO, AV_ARMADO_FALLO, AV_ARRANCANDO, AV_ARRANQUE_FIN, AV_LAZO, AV_PARA,
    AV_UQ, AV_OBJ, AV_PERIODO, AV_ENSAYO, AV_ENSAYO_FIN, AV_PICO_FIN, AV_CORTE, AV_RECHAZO,
    AV_SERVO, AV_VIGILANTE, AV_P, AV_BLOQUEO, AV_BLOQUEO_FIN, AV_NVS,
    AV_CAL_AVISO, AV_CAL_FIN,                        /* (robot) R3 */
    AV_LIN_AVISO, AV_LIN_FIN,                        /* (robot) prueba del encoder */
    AV_TABLA_AVISO, AV_TABLA_FIN, AV_TABLA_NVS,      /* (robot) tabla de correccion */
    AV_EQ_R_INICIO, AV_EQ_R_FIN, AV_EQ_E_INICIO,     /* (fase 14) */
    AV_EQ_E_FIN, AV_EQ_ENTRA, AV_EQ_FIN, AV_EQ_RECHAZO, AV_EQ_GANANCIAS,
    AV_EQ_PULSO_INI, AV_EQ_PULSO_FIN,                /* (fase 15) */
    AV_EQ_POS_MODO, AV_EQ_POS_REF, AV_EQ_POS_FIN,    /* (fase 16) */
    AV_ARR_INI, AV_ARR_RAMPA, AV_ARR_FIN,            /* (fase 17) ensayo de arranque */
    AV_EQ_GIRO_REF, AV_EQ_GIRO_ESC, AV_EQ_GIRO_SOS,  /* (fase 18) cambio de rumbo y las dos lineas EQ GIRO */
    AV_ALT_EMPIEZA, AV_ALT_LLEGA, AV_ALT_PARADA,     /* (fase 19) rampa de las patas: empieza, llega, se congela */
    AV_ALT_CAMBIO, AV_ALT_QUIETO, AV_ALT_TABLA,      /* (fase 19) lineas EQ ALT k / QUIETO y la tabla aplicada */
    AV_ALT_QUIETO_INI                                /* (fase 19) tecla = */
} aviso_cod_t;

typedef enum {
    RZ_NO_ARMADO, RZ_EN_MARCHA, RZ_YA_ARMADO, RZ_NO_LAZO, RZ_TECHO, RZ_SUELO,
    RZ_SIN_PRODUCCION, RZ_P_TECHO, RZ_P_SUELO, RZ_ENSAYO, RZ_SIN_NVS, RZ_BLOQUEO,
    RZ_PATAS_LAZO, RZ_SIN_RAPIDO, RZ_SIN_CAL,        /* (robot) */
    RZ_EQ, RZ_R_EN_MARCHA,                           /* (fase 14) */
    RZ_ARR, RZ_ARR_ESTADO,                           /* (fase 17) ensayo de arranque en marcha / fuera de LAZO */
    RZ_ALT_RAMPA                                     /* (fase 19) las patas estan en una rampa de altura */
} rechazo_t;

/* (fase 14) Motivos de rechazo de las teclas r, e y q (aviso AV_EQ_RECHAZO;
 * la tecla va en el campo motor del aviso). Cada uno dice QUE falta. */
typedef enum {
    EQRZ_NO_LAZO = 1, EQRZ_ENSAYO, EQRZ_BLOQUEO, EQRZ_SIN_SIGNOS, EQRZ_SENTIDO, EQRZ_SIN_TH0,
    EQRZ_IMU, EQRZ_IMU_EDAD, EQRZ_ERR, EQRZ_ROLL, EQRZ_PATAS,
    EQRZ_R_ESTADO, EQRZ_R_YA, EQRZ_R_SIN_NVS, EQRZ_E_ESTADO, EQRZ_E_YA,
    EQRZ_T_NO_EQ, EQRZ_T_YA, EQRZ_T_ESPERA, EQRZ_T_ERR,   /* (fase 15) tecla T */
    EQRZ_IMU_TASA,                                   /* (fase 15) cambio de tasa (H) sin aplicar todavia */
    EQRZ_POS_OFF, EQRZ_POS_SEG,                      /* (fase 16) escalon E sin termino de posicion / con seguimiento abierto */
    EQRZ_ARR,                                        /* (fase 17) ensayo de arranque en marcha */
    EQRZ_GIRO_OFF, EQRZ_GIRO_SEG,                    /* (fase 18) rumbo sin sujecion (G) / escalon de rumbo en sus 6 s */
    EQRZ_ALT_ESTADO, EQRZ_ALT_PATAS, EQRZ_ALT_RAMPA, /* (fase 19) teclas < > = e 7: estado, patas, rampa en marcha */
    EQRZ_ALT_SEG, EQRZ_ALT_TOPE, EQRZ_ALT_OCUPADO,   /* (fase 19) seguimiento abierto / ya en el extremo / pulso o giro */
    EQRZ_ALT_POSTURA,                                /* (fase 19) las patas no estan en una de las tres posturas */
    EQRZ_ALT_NO_EQ                                   /* (fase 19) tecla = fuera del equilibrio */
} eq_rechazo_t;

/* Resultado de las ordenes de la NVS (campo motivo del aviso AV_NVS) */
typedef enum { NVS_GRABADO = 1, NVS_GRABADO_FALLO, NVS_BORRADO, NVS_BORRADO_FALLO } nvs_res_t;

typedef enum {
    CORTE_ERROR = 1, CORTE_VELOCIDAD, CORTE_I2C, CORTE_PASADA,
    /* (fase 14) cortes del modo equilibrio (26 par. 5) */
    CORTE_CAIDA, CORTE_CAIDA_ROLL, CORTE_IMU, CORTE_SATURACION, CORTE_RECORRIDO, CORTE_GIRO, CORTE_PERRO,
    CORTE_RUMBO,                                     /* (fase 18) el rumbo se aleja de la referencia */
    CORTE_SEGUIMIENTO                                /* (fase 20) modo mando: |x - x_ref| > 25 cm 500 ms */
} corte_t;

/* (fase 14) Motivo de la linea EQ FIN: 0 tecla q, 1 ESPACIO, EQM_CORTE + corte_t */
#define EQM_TECLA_Q        0
#define EQM_ESPACIO        1
#define EQM_CORTE          16

typedef struct {
    uint8_t cod;      /* aviso_cod_t */
    int8_t  motor;    /* 0 / 1 / -1 */
    uint8_t motivo;   /* rechazo_t, corte_t, o mascara de fallos */
    float   valor;
} aviso_t;

static QueueHandle_t q_orden = NULL;
static QueueHandle_t q_aviso = NULL;

/* --------------------- Desglose del tiempo de la pasada ------------------ */
/* Todo en microsegundos. Lo ESCRIBE la tarea del lazo, lo LEE la de informe
 * (siempre dentro de mux_lazo). i2c* se mide dentro de AS5600Seguro: es el
 * trozo de loopFOC() que es lectura del sensor; lf* es el loopFOC() completo
 * (calculo + lectura); mv* es el move(); resto es lo que queda de la pasada
 * (cola de ordenes, cortes, contadores). */
typedef struct {
    uint32_t n;                        /* pasadas de la ventana */
    uint32_t dt_max;                   /* mayor separacion entre dos pasadas */
    uint32_t calc_max, calc_sum;       /* pasada completa */
    uint32_t i2c_max[2], i2c_sum[2];
    uint32_t lf_max[2],  lf_sum[2];
    uint32_t mv_max[2],  mv_sum[2];
    uint32_t resto_max, resto_sum;
    uint32_t sobre_T, sobre_08T;       /* pasadas que no caben en el periodo / en 0,8T */
    uint32_t pasada_larga;             /* pasadas de mas de CORTE_PASADA_US */
    /* (robot) R4: lo que hacen los motores en la ventana (rad de eje respecto
     * a g_base, y |Uq| en V). pos_min > pos_max = ventana sin pasadas. */
    float    pos_min[2], pos_max[2], pos_sum[2];
    float    uq_max[2], uq_sum[2];
} vent_t;

static portMUX_TYPE mux_lazo = portMUX_INITIALIZER_UNLOCKED;
static vent_t VENT;                    /* ventana en curso */

/* Acumulado del peor caso POR PERIODO (el que se cita en el plan). Lo escribe
 * la tarea del lazo; lo lee la de informe dentro del mismo mux. */
typedef struct {
    int      periodo_ms;
    uint32_t n;
    uint32_t calc_max;
    uint32_t i2c_max[2], lf_max[2], mv_max[2], resto_max;
    uint32_t dt_max;
    uint32_t sobre_T, sobre_08T;
} acum_t;
static acum_t AC[N_PERIODOS] = {
    { 1, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    { 2, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    { 3, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
    { 5, 0, 0, { 0, 0 }, { 0, 0 }, { 0, 0 }, 0, 0, 0, 0 },
};

/* ------------------------------- IMU ------------------------------------- */
typedef struct {
    uint32_t rv_total;          /* informes de rotacion desde el arranque */
    uint32_t huecos;            /* saltos del numero de secuencia */
    uint32_t bad_sn_total;      /* eventos SHTP_BAD_SN (6) del transporte */
    uint32_t bad_sn_tras_1o;    /* los mismos, contados DESPUES del 1er informe */
    bool     primer_informe;
    uint32_t sin_flancos_1s;    /* veces que H_INTN no dio un flanco en 1 s */
    uint32_t lat_max_us, lat_sum_us, lat_n;
    uint32_t lecturas;          /* llamadas a sh2_service() desde el arranque */
    /* (robot) lo ultimo que ha llegado, en los ejes DEL SENSOR (sin corregir) */
    float    qw, qi, qj, qk;    /* vector de rotacion (cuaternion) */
    float    gx, gy, gz;        /* giroscopo calibrado, rad/s */
    uint32_t gyro_total;        /* informes del giroscopo desde el arranque */
    bool     hay_gyro;
    /* (fase 14) hora (esp_timer, us) a la que llego el ULTIMO informe de cada
     * tipo. Es la hora a la que on_sensor() lo decodifica, no la de la
     * muestra: la latencia de H_INTN y la de la fusion del BNO085 (no medida,
     * 26 par. 2) no estan dentro, asi que la edad que sale es una cota baja. */
    int64_t  t_rv_us;
    int64_t  t_gyro_us;
    /* (fase 15) hora de la MUESTRA de cada informe (la que da el propio
     * BNO085, pasada al reloj esp_timer): hora de llegada - lo que tardo
     * desde la muestra hasta que se decodifico. Incluye la fusion interna. */
    int64_t  t_rv_m_us;
    int64_t  t_gyro_m_us;
    /* (fase 15) lo que tarda el BNO085 de la muestra al aviso H_INTN
     * (-delay_uS del SH-2), min y max de la ventana de 1 s, y cuantos
     * informes traian una edad no creible (se usan con la hora de llegada) */
    int32_t  bno_lat_min_us, bno_lat_max_us;
    uint32_t bno_lat_n;
    uint32_t muestra_invalida;
    uint32_t lat_max_arr_us;    /* (fase 15) el maximo de lat desde el arranque (solo flancos nuevos) */
} imu_est_t;
static portMUX_TYPE mux_imu = portMUX_INITIALIZER_UNLOCKED;
static imu_est_t IMU;
static volatile bool g_imu_lista = false;
/* (fase 15) tasa de la IMU: la tecla H escribe la PEDIDA (indice en
 * IMU_HZ_ESC) y despierta a la tarea de la IMU, que es la unica que habla con
 * el SH-2; cuando la ha aplicado, escribe la APLICADA. Las lineas imprimen la
 * aplicada. */
static volatile int g_imu_hz_pedida = IMU_HZ_INICIAL;
static volatile int g_imu_hz_aplicada = IMU_HZ_INICIAL;

/* ------------------------------- Divisor --------------------------------- */
static adc_oneshot_unit_handle_t s_adc = NULL;
static adc_cali_handle_t         s_cali = NULL;      /* NULL = sin calibracion de fabrica */

typedef struct {
    float v;            /* tension de bateria en V, o NAN si saturada/error */
    int   mv_pin;
    int   raw_medio, raw_min, raw_max;
    int   n_ok;
    bool  sat_raw, sat_techo, error;
} bat_lectura_t;

/* ------------------------------- Vigilante ------------------------------- */
static volatile int      g_vigilante = 1;
static volatile uint32_t g_vig_tandas = 0;      /* rondas hechas */
static volatile uint32_t g_vig_0x36[2] = { 0, 0 };
static volatile uint32_t g_vig_err[2] = { 0, 0 };
static i2c_master_bus_handle_t g_bus_master[2] = { NULL, NULL };
static i2c_bus_handle_t        g_bus_legacy[2] = { NULL, NULL };

/* ------------------------------- Teclado --------------------------------- */
static bool     g_teclado_ok = false;
static uint32_t g_teclas = 0, g_descartados = 0, g_marcas = 0;
static uint32_t g_autorrepeticion = 0;      /* bytes tirados por autorrepeticion */

/* ---------------------------- Contadores del banco ----------------------- */
static uint32_t g_pasadas_total = 0;
static float    g_bat_min = 99.0f, g_bat_max = 0.0f;
static int      g_pin_max_mv = 0;
static uint32_t g_bat_sat = 0, g_bat_err = 0;
static uint32_t g_aviso_bat = 0;

/* =================== (FASE 14) Estado del modo equilibrio ================== */
/* Quien escribe cada cosa (para que nadie pise a nadie):
 *  - la tarea del LAZO (nucleo 0) es la duena de todo lo del equilibrio: entra,
 *    sale, cambia ganancias, mide r y e, calcula la ley y los cortes;
 *  - la tarea de la IMU (nucleo 1) solo escribe g_eq_imu (bajo mux_imu);
 *  - el PERRO GUARDIAN (nucleo 1) solo puede poner g_eq a 0 y levantar
 *    g_perro_pend (y bajar los EN);
 *  - la tarea de informe solo LEE (y vacia EQV bajo mux_lazo). */

/* Foto de la IMU para el lazo (26 par. 2). La IMU NO se lee dentro del lazo:
 * el SH-2 no es reentrante (solo lo atiende la tarea de la IMU) y una
 * transaccion SPI se comeria parte de los ~50 us de margen que quedan a 3 ms
 * (CALCULO max 2350 de 2400 us). La tarea de la IMU deja aqui, tras cada
 * vaciado, los angulos y gy YA en ejes del robot y la hora de cada informe;
 * el lazo la copia bajo mux_imu y calcula la edad = ahora - la mas vieja de
 * las dos horas. */
typedef struct {
    float   pitch_gr, roll_gr;  /* ejes del robot (R2): pitch + = morro abajo */
    float   gy;                 /* rad/s, + mientras el morro baja */
    int64_t t_rv_us, t_gyro_us; /* hora de llegada del vector de rotacion y del giroscopo */
    bool    valida;             /* ya ha llegado al menos un vector de rotacion */
    int64_t t_rv_m_us, t_gyro_m_us; /* (fase 15) hora de la MUESTRA de cada uno (la del BNO085) */
    uint32_t lat_us;            /* (fase 15) despertar de la tarea en el vaciado que trajo esta foto */
    float   yaw_gr;             /* (fase 18) yaw del vector de rotacion en ejes del robot (gr, +-180, + = a la izquierda) */
    float   yaw_g_gr;           /* (fase 18) gz integrado desde el arranque (gr, sin envolver; solo giroscopo) */
    float   gz;                 /* (fase 18) rad/s, + mientras gira a su izquierda (visto desde arriba, antihorario) */
} eq_imu_t;
static eq_imu_t g_eq_imu = { 0.0f, 0.0f, 0.0f, 0, 0, false, 0, 0, 0, 0.0f, 0.0f, 0.0f };   /* SIEMPRE bajo mux_imu */

/* ===================== (FASE 20) MANDO: constantes y lo compartido ==========
 * Diseno: _NOTAS_ASISTENTE/36_DISEÑO_MANDO.md (§2 estados, §4 velocidad).
 * La tarea de informe (nucleo 1) deja los objetivos del stick (g_md_v_obj,
 * g_md_w_obj); el LAZO (nucleo 0) decide si el enlace vale mirando la hora de
 * la foto del mando, hace las rampas, mueve x_ref y el rumbo de referencia, y
 * deja sus valores para la linea C. En MANUAL nada de esto actua: la ley es la
 * de la fase 19 al pie de la letra. */
/* (B4, 30/10/2026) El enlace lo decide la CONEXION BLE, no la edad del informe:
 * el mando de Xbox solo informa cuando algo cambia (huecos de hasta 80 s con el
 * stick quieto, log 261030-122105). La perdida sin aviso la detecta el
 * supervision timeout pedido al mando (500 ms, ver mando_bp32.c). */
#define MANDO_V_N             2
static const float MANDO_V_MAX_M_S[MANDO_V_N] = { 0.05f, 0.10f };   /* tope: 0 al arrancar; cruceta arriba/abajo */
#define MANDO_W_MAX_GRS       30.0f    /* los escalones de 30 gr llegan en 0,95-1,28 s */
#define MANDO_ACEL_M_S2       0.10f    /* inclinacion atan(a/g) = 0,6 gr */
#define MANDO_FRENA_M_S2      0.20f    /* 1,2 gr; de 0,10 a 0 en 0,5 s y 2,5 cm */
#define MANDO_ACEL_W_GRS2     60.0f
#define MANDO_FRENA_W_GRS2    120.0f
#define MANDO_ZONA_MUERTA     0.15f    /* por eje, reescalada */
#define MANDO_CENTRADO        0.15f    /* "centrado" = los dos ejes por debajo (B4: el mando reposa en 0,07-0,09; era 0,10) */
#define MANDO_SIGNO_V         (+1)     /* stick adelante (axis_y < 0) = avance +; se comprueba en B4 */
#define MANDO_SIGNO_W         (+1)     /* stick a la izquierda (axis_x < 0) = giro a la izquierda (psi +) */
#define MANDO_SEG_CONGELA_CM  5.0f     /* |x - x_ref| mayor: x_ref deja de avanzar */
#define MANDO_SEG_CORTE_CM    25.0f    /* CORTE_SEGUIMIENTO ... */
#define MANDO_SEG_CORTE_MS    500      /* ... durante 500 ms */
#define MANDO_PSI_CONGELA_GR  10.0f    /* |e_psi| mayor: el rumbo de referencia deja de avanzar */

static volatile bool  g_md_modo = false;     /* true = modo mando (fuera de MANUAL y de la ventana) */
static volatile float g_md_v_obj = 0.0f;     /* m/s que pide el stick (zona muerta y tope ya puestos) */
static volatile float g_md_w_obj = 0.0f;     /* gr/s que pide el stick */
static volatile float g_md_v_ref = 0.0f;     /* m/s con rampa (SOLO la escribe el lazo) */
static volatile float g_md_w_ref = 0.0f;     /* gr/s con rampa (SOLO la escribe el lazo) */
static volatile float g_md_dx_cm = 0.0f;     /* x - x_ref de la ultima pasada */
static volatile float g_md_epsi_gr = 0.0f;   /* error de rumbo de la ultima pasada */
static volatile float g_md_u_abs = 0.0f;     /* |u| de avance de la ultima pasada (V) */
static volatile bool  g_md_enlace_lazo = false;  /* el enlace segun el lazo (foto reciente) */
static float   s_md_psi_gr = 0.0f;           /* SOLO el lazo: rumbo de referencia acumulado por el stick */
static float   s_md_epsi_prev = 0.0f;        /* SOLO el lazo: e_psi de la pasada anterior */
static int64_t s_md_ult_us = 0;              /* SOLO el lazo: hora de la pasada anterior (dt) */
static int64_t s_md_seg_desde_us = 0;        /* SOLO el lazo: desde cuando |dx| > 25 cm */
static volatile uint32_t g_md_matar = 0;     /* pulsaciones de LB+RB (las cuenta el hilo BLE) */
/* (fase 18, cabecera R1) gz integrado y precision del vector de rotacion: los
 * escribe on_sensor() y los lee imu_robot(), los dos bajo mux_imu. */
static float g_imu_yaw_g_rad = 0.0f;
static float g_imu_rv_acc_rad = 0.0f;
static int   g_imu_rv_cal = 0;

static volatile int   g_eq = 0;                     /* 1 = la ley de equilibrio manda los motores */
static bool           s_eq_sesion = false;          /* SOLO el lazo: hay una sesion abierta cuyo EQ FIN
                                                     * aun no ha salido (el perro puede bajar g_eq, pero
                                                     * quien cierra la sesion y avisa es el lazo) */
static volatile int   g_eq_kp_idx = EQ_KP_INICIAL;  /* indices en las escaleras (26 par. 4) */
static volatile int   g_eq_kd_idx = EQ_KD_INICIAL;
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
static uint32_t       s_giro_off_visto = 0;         /* SOLO el lazo: las ya atendidas */
static int            s_giro_off = 0;               /* SOLO el lazo: desfase en vigor */
static int            s_giro_fuente = GIRO_FUENTE_GIRO; /* SOLO el lazo: la de esta sesion (se fija al entrar) */
static bool           s_giro_ini = false;           /* SOLO el lazo: rumbo de entrada ya tomado */
static float          s_giro_psi0 = 0.0f;           /* SOLO el lazo: rumbo de entrada (gr) */
static float          s_giro_e_min = 0.0f;          /* SOLO el lazo: |e| minimo desde el ultimo cambio (CORTE_RUMBO) */
static int64_t        s_giro_corte_desde_us = 0;    /* SOLO el lazo: desde cuando se pasa del margen (0 = no) */
static volatile float g_giro_psi0_gr = 0.0f;        /* copias para las lineas */
static volatile float g_giro_ref_gr = 0.0f;
static volatile int   g_giro_off_de = 0;            /* desfase anterior (linea del cambio) */
static volatile char  g_giro_tecla = '0';          /* la ultima tecla de rumbo (para el texto de un rechazo) */
/* Seguimiento de un cambio de rumbo (cabecera R7). Lo escribe SOLO el lazo;
 * al cerrar cada fase copia el registro en GIR_ESC / GIR_SOS (mux_lazo) para
 * la tarea de informe. */
typedef struct {
    volatile int estado;          /* 0 nada; 1 escalon (0-6 s); 2 sostenido (6-36 s) */
    uint32_t k;
    int64_t  t0_us;
    float    t_entrada_s;
    int      off_de, off_a;       /* desfases (gr) antes y despues */
    float    escalon_gr;          /* off_a - off_de */
    float    dir;                 /* sentido del escalon (+1 si es 0) */
    float    t_llega_s;           /* primera vez |e| <= 2 gr (-1 = no llego) */
    float    t_fuera_s;           /* ultima vez |e| > 2 gr en la fase 1 (asentamiento) */
    float    sobrepaso_gr;        /* maximo de dir x e: pasarse de la referencia */
    bool     cruza180;            /* el rumbo ha pasado por +-180 durante el seguimiento */
    float    psi_ant;
    float    e_fin;
    uint32_t n1, sat1, tope1, presu1;          /* fase 1 */
    float    p2_1, pmax_1, umax_1, ugmax_1, dx_max_1;
    uint32_t n2, sat2, presu2;                 /* fase 2 */
    float    e2_sum, e2_sum2, e2_max, p2_2, dx_max_2;
    float    dur_s;
    bool     interrumpido;
    uint8_t  motivo_fin;
    float    kpsi, kr;
    int      fuente;
} gir_t;
static gir_t GIR;
static gir_t GIR_ESC;
static gir_t GIR_SOS;
/* (fase 19, cabecera A2-A5) La altura. Quien escribe que:
 *  - teclado: el indice del tiempo de rampa (*) y el modo de la tabla (/),
 *    que son ints (escritura atomica), y la captura del pendulo (7), que es
 *    toda de la tarea de informe (como la prueba u);
 *  - lazo: la rampa (ALR), la postura en vigor, la tabla de theta0, el Kd en
 *    vigor y el seguimiento (ALS); al cerrar cada fase copia ALS en
 *    ALS_CAMBIO / ALS_QUIETO (mux_lazo) para la tarea de informe;
 *  - informe: T y el Kd calculado de cada postura al acabar una captura 7
 *    (floats y flags: escrituras atomicas; el lazo solo los lee al llegar). */
typedef struct {
    int      activo;              /* 1 = las patas se estan moviendo */
    uint32_t k;                   /* rampas desde el arranque */
    int64_t  t0_us;
    float    dur_s;
    int      us0[2], us1[2];      /* us de salida y de llegada de cada pata */
    int      de, a;               /* postura de salida (-1 = intermedia) y de llegada */
    float    lambda;              /* 0..1 */
    int      llego;               /* 1 SOLO en la pasada en que acaba (la consume la ley) */
    int      en_eq;               /* empezo con el equilibrio mandando */
} alt_rampa_t;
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
static volatile float g_alt_T[ALT_N] = { 0.0f, 0.0f, 0.0f };     /* periodo del pendulo (s), 0 = sin medir */
static volatile float g_alt_kd[ALT_N] = { 2.76f, ALT_KD_REF, 3.00f };   /* Kd de cada postura (V/(rad/s)) */
static volatile int   g_alt_kd_ok[ALT_N] = { 1, 1, 1 };          /* las tres medidas en el banco */
static volatile int   g_alt_kd_mano[ALT_N] = { 1, 0, 1 };        /* 1 = fijo (banco o d/D): la tecla 7 no lo pisa */
static volatile float g_eq_kd_v = ALT_KD_REF;        /* (fase 19) Kd EN VIGOR (V/(rad/s)): la ley usa este, no EQ_KD[idx] */
static volatile int   g_alt_e_post = -1;             /* postura de la toma e en equilibrio en curso */
static volatile bool  g_pend_activa = false;         /* captura del pendulo (tecla 7) en marcha: la escribe la tarea de informe */
/* Seguimiento de un cambio (o de un quieto con =). Lo escribe SOLO el lazo. */
typedef struct {
    volatile int estado;          /* 0 nada; 1 rampa; 2 tras la rampa (5 s); 3 quieto (30 s) */
    uint32_t k;
    int      tipo;                /* 0 cambio de postura; 1 quieto sin cambio (tecla =) */
    int      de, a;               /* posturas (-1 = intermedia) */
    int      modo_tabla;
    float    dur_rampa_s;
    int64_t  t0_us, t_fin_us, t_q0_us;
    float    t_entrada_s;
    float    th0_antes, th0_desp, kd_antes, kd_desp;   /* base de theta0 (con el integrador) y Kd */
    float    salto_gr;            /* escalon de theta0 aplicado al llegar (SALTO) */
    bool     salto;
    float    err_max_r, err_max_t;   /* |err| maximo en la rampa y despues (gr) */
    float    t_fuera_s;           /* ultima vez |err| > 2 gr, desde el final de la rampa (-1 = nunca) */
    float    pitch_ini, pitch_fin;
    float    roll_ini, roll_min, roll_max, droll_max, roll_fin;
    float    u_max, dx_max_1, dx_fin;
    uint32_t n1, sat1;
    uint32_t n3, sat3;            /* quieto */
    float    e3_sum2, e3_max, dx3_max, dx3_sum2, roll3_sum;
    float    dur_q_s;
    bool     interrumpido;
    uint8_t  motivo_fin;          /* EQM_* o 253 = otra postura */
} alt_seg_t;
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
static uint32_t       s_pos_ref_visto = 0;          /* SOLO el lazo: las ya atendidas */
static uint32_t       s_pos_esc_visto = 0;
static volatile float g_pos_th0_base = 0.0f;        /* theta0_base (gr) */
static volatile float g_pos_xref_cm = 0.0f;         /* x_ref (cm) */
static volatile float g_pos_x_cm = 0.0f;            /* x de la ultima pasada (cm) */
static float          s_pos_v_filt_cms;             /* SOLO el lazo: v filtrada (EQ_POS_TAU_V_S) */
static int64_t        s_pos_v_ult_us = 0;           /* SOLO el lazo: ultima pasada que la filtro */
static float          s_pos_int_gr;                 /* SOLO el lazo: integrador lento sobre theta0_base */
static int64_t        s_pos_i_ult_us = 0;
static volatile float g_pos_aviso_x_cm = 0.0f;      /* x en el momento del ultimo aviso AV_EQ_POS_* */
static volatile uint8_t g_pos_aviso_motivo = 0;     /* AV_EQ_POS_REF: 0 tecla R, 1 escalon E */
static int64_t        s_eq_trim_ult_us = 0;         /* ultima pasada del theta0 automatico (solo la tarea del lazo) */
static volatile bool  g_eq_th0_ok = false;          /* theta0 aceptado EN ESTE ARRANQUE (no se guarda) */
static volatile int   g_eq_signo[2] = { EQ_SIGNO_INICIAL[0], EQ_SIGNO_INICIAL[1] };  /* signo "adelante" de cada rueda: los medidos (commit 2); una r aceptada los sustituye */
static volatile int   g_eq_dir_r[2] = { EQ_SIGNO_DIR_INICIAL[0], EQ_SIGNO_DIR_INICIAL[1] };     /* sentido del encoder con el que se midio r (el de la NVS):
                                                     * si al entrar el motor tiene otro, r ya no vale */
static volatile int64_t g_eq_t0_us = 0;             /* hora de la entrada (la rampa y el campo t) */

/* ---- (fase 17) compensacion de la friccion (G2), estimador (G3) y x con
 * el giro del cuerpo (G4). El teclado solo cambia estos tres valores (int y
 * float alineado: escritura atomica); el resto es SOLO del lazo. ---- */
static volatile int   g_f17_comp_on = 1;            /* tecla O: compensacion. (fase 18) arranca ENCENDIDA: DECIDIDO 28/10/2026 (alumno) */
static volatile float g_f17_uf_v = F17_UF_INICIAL_V;   /* U_f (V): 8 / 9, o la fija una serie ARR de LAS DOS */
static volatile int   g_f17_vel10 = 0;              /* tecla W: 1 = wrel del termino Kv por dx/dt de 10 pasadas */
static volatile int   g_f17_uf_auto = 0;            /* 1 = U_f la ha puesto una serie ARR (para la linea) */
static int            s_f17_lado = 0;               /* SOLO el lazo: signo de la compensacion (-1, 0, +1) */
static float          s_f17_phi[F17_VEL_PASADAS + 1];   /* SOLO el lazo: angulo medio de rueda (rad, + adelante) */
static int64_t        s_f17_t[F17_VEL_PASADAS + 1];     /* ... y la hora de su pasada */
static int            s_f17_n = 0;                  /* muestras validas en el anillo (0 al entrar) */
static int            s_f17_i = 0;                  /* siguiente posicion del anillo */
static float          s_f17_pitch0_gr = 0.0f;       /* pitch de la primera pasada de la tirada (G4) */
static bool           s_f17_pitch0_ok = false;

/* ---- (fase 17, G1) ensayo de arranque. Lo arranca aplicar_orden (tarea del
 * lazo) y lo lleva arr_pasada() en la misma tarea; la de informe lee los
 * resultados al llegar cada aviso, dentro de mux_lazo. ---- */
typedef struct {
    int8_t  sentido;              /* +1 adelante, -1 atras */
    float   u_arr;                /* V a la que arranco (-1 = no arranco hasta ARR_UQ_MAX_V) */
    float   t_arr_s;              /* s desde el principio de la rampa hasta que arranco */
    float   u_par;                /* V a la que se paro al bajar (-1 = no aplica) */
    float   ruido_w;              /* |wrel| maximo en el segundo a 0 V de antes (rad/s) */
    float   giro_gr;              /* giro total de la rampa (grados, + adelante) */
} arr_rampa_t;
typedef struct {
    volatile int activo;          /* 1 = serie en marcha */
    int      objetivo;            /* ARR_OBJ_FOC1 / FOC2 / LAS_DOS */
    int      k;                   /* rampa en curso (0..ARR_N-1) */
    int      fase;                /* 0 reposo a 0 V, 1 sube, 2 baja */
    int      pasos;               /* escalones: u = pasos x ARR_PASO_V */
    int64_t  t_fase_us, t_paso_us, t_rampa_us;
    float    a_serie, a_rampa, a_mitad;   /* angulos (rad, + adelante) */
    bool     mitad_ok;
    float    ruido;
    uint8_t  motivo_fin;          /* 0 completa, 1 ESPACIO o corte, 2 recorrido */
    float    giro_serie_gr;       /* recorrido al acabar (grados) */
    arr_rampa_t r[ARR_N];
} arr_t;
static arr_t ARR;
static volatile int g_arr_obj = ARR_OBJ_FOC1;       /* tecla Z: lo que ensayara la siguiente M */
static const char *const ARR_NOMBRE[ARR_N_OBJ] = { "FOC1", "FOC2", "LAS DOS", "GIRO" };
static float          g_eq_pos0[2] = { 0.0f, 0.0f };/* shaft_angle de cada rueda al entrar (rad) */
static volatile int64_t g_eq_caida_desde_us = 0;    /* desde cuando |pitch - theta0| > 20 gr (0 = no) */
static volatile int64_t g_eq_sat_desde_us = 0;      /* desde cuando |u_avance| >= 0,98 x 2,8 V (0 = no) */
static int            s_eq_cruce_lado = 0;          /* SOLO el lazo: -1 / +1 = lado del ultimo error fuera
                                                     * de la histeresis de +-0,3 gr; 0 = aun ninguno */
static volatile int   g_perro_pend = 0;             /* el perro ha cortado: el lazo cierra la sesion */
static volatile uint32_t g_perro_disparos = 0;      /* cortes del perro desde el arranque (lo imprime el informe) */

/* Ventana de las lineas EQ (cada 100 ms, como VENT pero propia) y acumulado
 * de la sesion (para EQ FIN). Las escribe el lazo al final de cada pasada en
 * equilibrio, dentro de mux_lazo; la de informe copia y vacia EQV. */
typedef struct {
    uint32_t n;                                    /* pasadas en equilibrio */
    float    err_min, err_max, err_sum, err_sum2;  /* pitch - theta0 (grados) */
    float    gy_min, gy_max, gy_sum, gy_sum2;      /* rad/s */
    float    u_min, u_max, u_sum, u_sum2;          /* u ya recortado (V) */
    uint32_t n_sat;                                /* pasadas con |u_avance| >= 0,98 x 2,8 V */
    float    ws_sum;                               /* rueda respecto al suelo (rad/s) */
    float    av[2];                                /* avance de cada rueda en la ULTIMA pasada (grados, + adelante) */
    float    av_max[2];                            /* |avance| maximo (grados) */
    uint32_t cruces;                               /* cruces por cero del error con histeresis */
    uint32_t edad_max_us;                          /* edad maxima de la foto de la IMU */
    uint32_t dt_max, calc_max;                     /* us */
    float    techo;                                /* techo en la ULTIMA pasada (V) */
    uint32_t muestra_max_us;                       /* (fase 15) edad maxima de la MUESTRA (fusion incluida) */
    uint32_t lat_max_us;                           /* (fase 15) despertar maximo de la tarea de la IMU */
    float    x_cm, xref_cm;                        /* (fase 16) posicion y referencia en la ULTIMA pasada */
    float    dx_max_cm, dx_sum2;                   /* (fase 16) |x - x_ref| maximo y suma de cuadrados */
    uint32_t n_th0_tope;                           /* (fase 16) pasadas con theta0 en su tope de 8 gr */
    float    uc_sum;                               /* (fase 17) suma de u_comp (V) */
    uint32_t n_comp;                               /* (fase 17) pasadas con la compensacion empujando (signo != 0) */
    uint32_t comp_cambios;                         /* (fase 17) cambios del signo de la compensacion (0 -> +-1, +1 <-> -1) */
    float    psi, ref, e_psi;                      /* (fase 18) rumbo, referencia y error en la ULTIMA pasada (gr) */
    float    e_psi_max, e_psi_sum2;                /* (fase 18) |error de rumbo| maximo y suma de cuadrados */
    float    ug_min, ug_max, ug_sum2;              /* (fase 18) u_giro (V) */
    uint32_t n_gtope, n_gpresu;                    /* (fase 18) pasadas con el giro en su tope / recortado por el presupuesto */
} eqv_t;
static eqv_t EQV;                                  /* ventana de la linea EQ (mux_lazo) */
static eqv_t EQS;                                  /* sesion entera (mux_lazo) */

/* Lo que imprime EQ FIN: copia de EQS al cerrar, con el motivo y las
 * ganancias en vigor. La escribe el lazo (mux_lazo) y la lee el informe. */
typedef struct {
    eqv_t   s;
    uint8_t motivo;
    float   dur_s;
    float   kp, kd, kv, th0;
    int     pos_on, pos_signo;    /* (fase 16) termino de posicion al cerrar */
    float   pos_kx, pos_kxd, pos_th0_base;
    int     comp_on, vel10;       /* (fase 17) configuracion al cerrar */
    float   uf;
    int     giro_on, giro_fuente; /* (fase 18) rumbo al cerrar */
    float   kpsi, kr;
} eqfin_t;
static eqfin_t EQF;

/* Teclas r y e: las mide el lazo (sin bloquearse) y la de informe imprime el
 * resultado al llegar el aviso. Entre el aviso y otra pulsacion de la misma
 * tecla nadie las cambia. */
typedef struct {
    int      activo;
    int64_t  t0_us;
    float    a0[2];               /* angulo del encoder al pulsar r (rad, sin el sentido) */
    int      dir[2];              /* sentido del encoder de la NVS (+1 / -1) */
    float    d_gr[2];             /* giro de cada rueda en el sentido del eje del motor (grados) */
    int      ok;
    float    cociente;            /* |d1| / |d2| */
    const char *motivo;
} eq_r_t;
static eq_r_t EQR;

typedef struct {
    int      activo;
    int64_t  t0_us;
    int64_t  ult_t_rv;            /* hora del ultimo informe contado (solo cuenta los NUEVOS) */
    uint32_t n;
    float    ref, s, s2;          /* sumas respecto a la primera muestra (precision en float) */
    float    media, desv;
    int      ok;
    const char *motivo;
    /* (fase 19, cabecera A3) toma de theta0 EN EQUILIBRIO: no cambia nada, mide */
    int      en_eq;               /* 1 = toma en equilibrio (va a la tabla de la postura) */
    int      post;                /* la postura de la toma */
    float    th0_s, roll_s;       /* sumas del theta0 en vigor (base + termino) y del roll */
    uint32_t n_lazo;              /* pasadas sumadas para th0_s / roll_s */
    float    th0_media, roll_media, tabla_media;
    int      tabla_n;
} eq_e_t;
static eq_e_t EQE;

/* (fase 15) Pulso de par (tecla T). Quien escribe que:
 *  - estado 0 = libre: el lazo puede empezar un pulso (ORD_EQ_PULSO);
 *  - estado 1 = grabando: SOLO el lazo escribe (suma el pulso los primeros
 *    150 ms y graba t y err de cada pasada durante 4 s);
 *  - estado 2 = listo: el lazo ya no toca nada; la tarea de informe lo
 *    analiza, imprime la linea EQ T y lo devuelve a 0.
 * Los cambios de estado van bajo mux_lazo (hacen de barrera entre nucleos). */
typedef struct {
    volatile int estado;
    uint32_t k;                   /* numero de pulso desde el arranque */
    int64_t  t0_us;               /* hora del disparo */
    float    amp;                 /* V sumados a u (con su signo) */
    float    t_entrada_s;         /* s desde la entrada (el campo t de las lineas EQ n) */
    uint32_t n;                   /* pasadas grabadas */
    uint32_t t_us[EQ_PULSO_N];    /* us desde el disparo */
    float    err[EQ_PULSO_N];     /* pitch - theta0 (gr) en cada pasada */
    float    u_max;               /* |u| maximo ya recortado (V) */
    uint32_t n_sat;               /* pasadas con u en el techo */
    float    th0_ini;             /* theta0 al disparar (el automatico lo mueve) */
    bool     interrumpido;        /* la tirada acabo (q, ESPACIO o corte) antes de los 4 s */
    uint8_t  motivo_fin;          /* EQM_* si se interrumpio */
    float    kp, kd, kv, trim;    /* ganancias en vigor al disparar */
    int      imu_hz;              /* tasa de la IMU en vigor */
} eq_pulso_t;
static eq_pulso_t PUL;
static volatile int g_pulso_idx = EQ_PULSO_INICIAL;  /* tecla U */

/* (fase 16) Seguimiento de la posicion tras un escalon E o un pulso T. Mismo
 * reparto que PUL: estado 0 libre, 1 midiendo (SOLO el lazo escribe), 2 listo
 * (la tarea de informe imprime la linea EQ POS y lo devuelve a 0). No graba
 * muestras: el lazo va llevando los maximos y los tiempos en cada pasada. */
typedef struct {
    volatile int estado;
    uint32_t k;                   /* numero de seguimiento desde el arranque */
    int      tipo;                /* 0 escalon E, 1 pulso T */
    uint32_t pulso_k;             /* el numero del pulso T (tipo 1) */
    int64_t  t0_us;
    float    t_entrada_s;         /* s desde la entrada (el campo t de EQ n) */
    float    x0_cm, xref_cm;      /* x al empezar y la referencia que se sigue */
    float    dir;                 /* signo de (x_ref - x0) en un escalon (+1 / -1) */
    float    t_llega_s;           /* escalon: primera vez con |x - x_ref| <= 1 cm (-1 = aun no) */
    float    sobrepaso_cm;        /* escalon: lo que se pasa de x_ref en el sentido del escalon (>= 0) */
    float    dx_max_cm;           /* |x - x_ref| maximo en toda la ventana */
    float    t_dx_max_s;
    float    dx_tras_cm;          /* escalon: |x - x_ref| maximo desde que llega */
    float    t_fuera_s;           /* ultima vez con |x - x_ref| > 2 cm (-1 = nunca) */
    float    dx_fin_cm;           /* x - x_ref en la ultima pasada */
    float    dur_s;
    bool     interrumpido;
    uint8_t  motivo_fin;          /* EQM_* o 255 = cambio de modo / de referencia */
    float    kx, kxd;             /* en vigor al empezar */
    int      signo, pos_on;
} eq_seg_t;
static eq_seg_t SEG;

/* ========================= Utilidades ==================================== */

static const char *nombre_reset(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_UNKNOWN:    return "UNKNOWN";
    case ESP_RST_POWERON:    return "POWERON";
    case ESP_RST_EXT:        return "EXT";
    case ESP_RST_SW:         return "SW";
    case ESP_RST_PANIC:      return "PANIC";
    case ESP_RST_INT_WDT:    return "INT_WDT";
    case ESP_RST_TASK_WDT:   return "TASK_WDT";
    case ESP_RST_WDT:        return "WDT";
    case ESP_RST_DEEPSLEEP:  return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:   return "BROWNOUT";
    case ESP_RST_SDIO:       return "SDIO";
    case ESP_RST_USB:        return "USB";
    case ESP_RST_JTAG:       return "JTAG";
    case ESP_RST_EFUSE:      return "EFUSE";
    case ESP_RST_PWR_GLITCH: return "PWR_GLITCH";
    case ESP_RST_CPU_LOCKUP: return "CPU_LOCKUP";
    default:                 return "?";
    }
}

static const char *nombre_sentido(int s)
{
    if (s == (int)Direction::CW)  return "CW (+1)";
    if (s == (int)Direction::CCW) return "CCW (-1)";
    return "?";
}

static const char *texto_corte(uint8_t m)
{
    switch (m) {
    case CORTE_ERROR:     return "error de posicion de mas de 40 grados (180 durante el bloqueo): sentido o cero mal?";
    case CORTE_VELOCIDAD: return "velocidad por encima de 20 rad/s durante 100 ms (EMBALADO)";
    case CORTE_I2C:       return "lecturas I2C fallidas seguidas en el encoder de ese motor";
    case CORTE_PASADA:    return "PASADA LARGA: el lazo se ha quedado bloqueado (lectura I2C)";
    /* (fase 14) */
    case CORTE_CAIDA:      return "CORTE_CAIDA: |pitch - theta0| por encima de 20 grados durante 20 ms (valor = pitch - theta0, gr)";
    case CORTE_CAIDA_ROLL: return "CORTE_CAIDA: |roll| por encima de 30 grados (valor = roll, gr)";
    case CORTE_IMU:        return "CORTE_IMU: la foto de la IMU tiene mas de 50 ms o no es valida (valor = edad en ms; -1 = sin foto)";
    case CORTE_SATURACION: return "CORTE_SATURACION: u pegado al techo de 2,8 V durante 300 ms (falta fuerza; valor = ms)";
    case CORTE_RECORRIDO:  return "CORTE_RECORRIDO: una rueda ha avanzado mas de 720 grados (0,50 m) desde la entrada (valor = grados)";
    case CORTE_GIRO:       return "CORTE_GIRO: las dos ruedas se han separado mas de 720 grados (valor = FOC1 - FOC2, grados)";
    case CORTE_SEGUIMIENTO: return "CORTE_SEGUIMIENTO: (modo mando) el robot va mas de 25 cm por detras/delante de la referencia durante 500 ms: las ruedas no siguen al mando (valor = x - x_ref, cm)";
    case CORTE_RUMBO:      return "CORTE_RUMBO: el error de rumbo ha crecido mas de 30 gr sobre su minimo desde el ultimo cambio de referencia, 200 ms (signo del giro al reves o algo lo engancha; valor = error de rumbo, gr)";
    case CORTE_PERRO:      return "CORTE perro guardian: el lazo llevaba 50 ms sin pasada (EN ya a 0 desde la tarea del perro)";
    default:              return "?";
    }
}

/* (fase 14) Nombre corto para el campo motivo de EQ FIN */
static const char *nombre_corte(uint8_t m)
{
    switch (m) {
    case CORTE_ERROR:      return "CORTE_ERROR";
    case CORTE_VELOCIDAD:  return "CORTE_VELOCIDAD";
    case CORTE_I2C:        return "CORTE_I2C";
    case CORTE_PASADA:     return "CORTE_PASADA";
    case CORTE_CAIDA:      return "CORTE_CAIDA";
    case CORTE_CAIDA_ROLL: return "CORTE_CAIDA (roll)";
    case CORTE_IMU:        return "CORTE_IMU";
    case CORTE_SATURACION: return "CORTE_SATURACION";
    case CORTE_RECORRIDO:  return "CORTE_RECORRIDO";
    case CORTE_GIRO:       return "CORTE_GIRO";
    case CORTE_RUMBO:      return "CORTE_RUMBO";
    case CORTE_SEGUIMIENTO: return "CORTE_SEGUIMIENTO";
    case CORTE_PERRO:      return "CORTE_PERRO (perro guardian)";
    default:               return "CORTE_?";
    }
}

static const char *texto_eq_motivo(uint8_t m)
{
    if (m == EQM_TECLA_Q) return "tecla q";
    if (m == EQM_ESPACIO) return "ESPACIO";
    return nombre_corte((uint8_t)(m - EQM_CORTE));
}

static const char *texto_eq_rechazo(uint8_t m)
{
    switch (m) {
    case EQRZ_NO_LAZO:    return "el lazo no esta cerrado: pulsa g";
    case EQRZ_ENSAYO:     return "hay un ensayo de 10 min (b) en marcha: ESPACIO primero";
    case EQRZ_BLOQUEO:    return "hay un ensayo de bloqueo en marcha";
    case EQRZ_SIN_SIGNOS: return "faltan los signos de las ruedas: ESPACIO, r en ARMADO (rodar 10 cm adelante) y g otra vez";
    case EQRZ_SENTIDO:    return "el sentido del encoder ha cambiado desde que se midio r (NVS regrabada): repite r";
    case EQRZ_SIN_TH0:    return "falta theta0 de este arranque: sujeta el robot en el punto en que no pesa y pulsa e";
    case EQRZ_IMU:        return "la IMU no tiene foto valida (sin informes)";
    case EQRZ_IMU_EDAD:   return "la foto de la IMU es vieja (valor = edad en ms, tiene que ser < 30)";
    case EQRZ_ERR:        return "el robot no esta cerca del equilibrio (valor = pitch - theta0 en gr, tiene que ser |.| < 5)";
    case EQRZ_ROLL:       return "el robot esta ladeado (valor = roll en gr, tiene que ser |.| < 10)";
    case EQRZ_PATAS:      return "las dos patas tienen que estar enganchadas (s, con el lazo abierto: ESPACIO, s, g)";
    case EQRZ_R_ESTADO:   return "r solo con los motores sin fuerza (ARMADO): pulsa i; si el lazo esta cerrado, ESPACIO primero";
    case EQRZ_R_YA:       return "ya hay una medida r en marcha (3 s)";
    case EQRZ_R_SIN_NVS:  return "no hay datos de produccion validos en la NVS (hace falta el sentido de cada encoder)";
    case EQRZ_E_ESTADO:   return "e solo en ARMADO o con el lazo cerrado, y fuera del equilibrio";
    case EQRZ_E_YA:       return "ya hay una medida e en marcha (1 s)";
    case EQRZ_IMU_TASA:   return "la tasa de la IMU pedida con H todavia no se ha aplicado: espera la linea 'IMU tasa ... OK'";
    case EQRZ_T_NO_EQ:    return "el pulso T solo va en EQUILIBRIO (q primero)";
    case EQRZ_T_YA:       return "todavia no ha acabado el registro del pulso anterior (4 s): espera a la linea EQ T";
    case EQRZ_T_ESPERA:   return "espera 2 s desde la entrada (q) antes del primer pulso (valor = s desde la entrada)";
    case EQRZ_T_ERR:      return "el robot no esta quieto: |pitch - theta0| tiene que ser < 1 gr para disparar (valor = err en gr)";
    case EQRZ_POS_OFF:    return "el escalon E solo con el termino de posicion encendido (X)";
    case EQRZ_POS_SEG:    return "todavia no ha acabado el seguimiento anterior (escalon o pulso): espera a la linea EQ POS";
    case EQRZ_ARR:        return "hay un ensayo de arranque en marcha (M): espera a la linea ARR FIN";
    case EQRZ_GIRO_OFF:   return "la sujecion de rumbo esta APAGADA: pulsa G y vuelve a pedir el rumbo";
    case EQRZ_GIRO_SEG:   return "el escalon de rumbo anterior todavia no ha cumplido sus 6 s: espera a la linea EQ GIRO";
    case EQRZ_ALT_ESTADO: return "la altura se cambia con los motores SIN par (REPOSO / ARMADO) o EN EQUILIBRIO; con el lazo en modo angulo, no (ESPACIO o q)";
    case EQRZ_ALT_PATAS:  return "las dos patas tienen que estar enganchadas y sin barrido (s; el barrido v se para con v)";
    case EQRZ_ALT_RAMPA:  return "las patas todavia se estan moviendo: espera a la linea 'ALT llega'";
    case EQRZ_ALT_SEG:    return "el cambio anterior todavia no ha dado su linea EQ ALT (5 s tras la rampa): espera";
    case EQRZ_ALT_TOPE:   return "ya esta en la postura de ese extremo (BAJA o ALTA)";
    case EQRZ_ALT_OCUPADO: return "hay un pulso T, un escalon de rumbo (6 s) o una medida e en marcha, o el equilibrio acaba de entrar (0,5 s): espera a su linea";
    case EQRZ_ALT_POSTURA: return "las patas no estan en una de las tres posturas (rampa congelada): < o > primero";
    case EQRZ_ALT_NO_EQ:  return "el quieto de 30 s (=) solo va en EQUILIBRIO (q primero)";
    default:              return "?";
    }
}

static const char *texto_rechazo(uint8_t m)
{
    switch (m) {
    case RZ_NO_ARMADO:       return "no esta armado: pulsa i primero";
    case RZ_EN_MARCHA:       return "hay motores en marcha o arrancando: para con ESPACIO";
    case RZ_YA_ARMADO:       return "ya estaba armado";
    case RZ_NO_LAZO:         return "el lazo no esta cerrado: pulsa g";
    case RZ_TECHO:           return "ya esta en el escalon mas alto (4,2 V, limite de pico)";
    case RZ_SUELO:           return "ya esta en el escalon mas bajo (2,0 V)";
    case RZ_SIN_PRODUCCION:  return "el arranque de produccion no ha salido bien: trae el volcado";
    case RZ_P_TECHO:         return "la P ya esta en el valor del test oficial (0,9)";
    case RZ_P_SUELO:         return "la P ya esta en el escalon mas bajo (0,15)";
    case RZ_ENSAYO:          return "el ensayo de 10 min esta en marcha: paralo con ESPACIO";
    case RZ_SIN_NVS:         return "no hay datos de produccion validos en la NVS: pulsa n (con los motores parados) para grabarlos";
    case RZ_BLOQUEO:         return "hay un ensayo de bloqueo en marcha (dura 3 s; ESPACIO lo para)";
    case RZ_PATAS_LAZO:      return "con el lazo cerrado las patas no se sueltan ni se barren (el robot puede estar de pie): ESPACIO primero";
    case RZ_SIN_RAPIDO:      return "el barrido rapido de las patas esta retirado en el robot montado (v = lento, de limite a limite)";
    case RZ_SIN_CAL:         return "no hay una calibracion buena de los DOS motores en esta sesion: pulsa c primero";
    case RZ_EQ:              return "en EQUILIBRIO no se acepta esta tecla (solo ESPACIO, q, f F d D y Y, A G, T U, < > = e * /, m, j, u, z, h): sal con q o ESPACIO";
    case RZ_R_EN_MARCHA:     return "hay una medida r en marcha (3 s): espera a la linea EQ r";
    case RZ_ARR:             return "hay un ensayo de arranque en marcha (M): solo vale ESPACIO; espera a la linea ARR FIN";
    case RZ_ARR_ESTADO:      return "el ensayo de arranque (M) va en LAZO y FUERA del equilibrio, sin ensayo ni bloqueo: i, s, g primero (o q para salir)";
    case RZ_ALT_RAMPA:       return "las patas estan en una rampa de altura: espera a la linea 'ALT llega' (o ESPACIO la congela)";
    default:                 return "?";
    }
}

static void avisar(aviso_cod_t cod, int motor, uint8_t motivo, float valor)
{
    aviso_t a;
    a.cod    = (uint8_t)cod;
    a.motor  = (int8_t)motor;
    a.motivo = motivo;
    a.valor  = valor;
    (void)xQueueSend(q_aviso, &a, 0);   /* sin esperar: el lazo no se bloquea nunca */
}

/* Limite de Uq en lazo cerrado: hay que tocar LOS DOS (trampa c de la cabecera) */
static void fijar_uq_max(BLDCMotor *m, float uq)
{
    m->voltage_limit      = uq;
    m->PID_velocity.limit = uq;
}

/* ============================ NVS (fase 12) ============================== */

static uint32_t crc_prod(const nvs_prod_t *d)
{
    return esp_rom_crc32_le(0, (const uint8_t *)d, (uint32_t)offsetof(nvs_prod_t, crc));
}

/* Un dato de produccion solo vale si TODO cuadra: version, CRC, sentido +-1 y
 * cero en [0, 2*pi). Si algo falla, 'g' no arranca (y se dice por que). */
static bool prod_valido(const nvs_prod_t *d, const char **motivo)
{
    if (d->version != NVS_VERSION) { *motivo = "version distinta"; return false; }
    if (crc_prod(d) != d->crc)     { *motivo = "CRC MAL (dato corrupto)"; return false; }
    for (int i = 0; i < 2; i++) {
        if (d->sentido[i] != 1 && d->sentido[i] != -1) { *motivo = "sentido fuera de +-1"; return false; }
        if (!(d->cero[i] >= 0.0f && d->cero[i] < 2.0f * (float)M_PI)) { *motivo = "cero fuera de [0, 2pi)"; return false; }
    }
    *motivo = "OK (version y CRC comprobados)";
    return true;
}

/* En app_main, ANTES de crear las tareas y con los motores en REPOSO: arranca
 * la NVS, lee los datos de produccion, suma uno al contador de arranques y lee
 * (y pone a 0) la marca del ultimo apagado. Si la NVS no arranca NO se borra
 * nada (el ejemplo de ESP-IDF borra la particion; aqui eso destruiria el dato
 * que se quiere demostrar): se dice y 'g' queda bloqueado. */
static void nvs_arranque(void)
{
    esp_err_t r = nvs_flash_init();
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "NVS: nvs_flash_init ha devuelto %s: sin NVS (no se borra nada); g no arrancara",
                 esp_err_to_name(r));
        g_prod_motivo = "la NVS no arranca";
        return;
    }
    nvs_handle_t h;
    r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "NVS: nvs_open(\"%s\") ha devuelto %s", NVS_ESPACIO, esp_err_to_name(r));
        g_prod_motivo = "no se puede abrir el espacio de la NVS";
        return;
    }
    g_nvs_ok = true;

    /* (robot) Tablas de correccion de los encoders: si estan, se aplican desde ya */
    for (int i = 0; i < 2; i++) {
        size_t tl = sizeof(g_lut[i]);
        const esp_err_t rl = nvs_get_blob(h, i == 0 ? "lut1" : "lut2", g_lut[i], &tl);
        g_lut_on[i] = (rl == ESP_OK && tl == sizeof(g_lut[i]));
        if (!g_lut_on[i]) memset(g_lut[i], 0, sizeof(g_lut[i]));
        float mx = 0.0f;
        for (int k = 0; k < LUT_N; k++) if (fabsf(g_lut[i][k]) > mx) mx = fabsf(g_lut[i][k]);
        ESP_LOGW(TAG, "NVS: tabla del encoder %d %s (error max %.1f grados de eje)", i + 1,
                 g_lut_on[i] ? "CARGADA y aplicada" : "NO grabada: el encoder se lee SIN corregir (mide con l, graba con L)",
                 (double)(mx * RAD_A_GRADOS));
    }

    size_t tam = sizeof(g_prod_nvs);
    r = nvs_get_blob(h, NVS_CLAVE_PROD, &g_prod_nvs, &tam);
    if (r == ESP_ERR_NVS_NOT_FOUND)                  g_prod_motivo = "VACIA (nunca se han grabado: pulsa n)";
    else if (r != ESP_OK || tam != sizeof(g_prod_nvs)) g_prod_motivo = "ilegible (tamano o error de lectura)";
    else                                              g_prod_ok = prod_valido(&g_prod_nvs, &g_prod_motivo);

    uint32_t arr = 0;
    (void)nvs_get_u32(h, NVS_CLAVE_ARR, &arr);       /* si no existe, se queda en 0 */
    g_arranques = arr + 1;
    (void)nvs_set_u32(h, NVS_CLAVE_ARR, g_arranques);

    uint8_t marcha = 0;
    r = nvs_get_u8(h, NVS_CLAVE_MARCHA, &marcha);
    g_apagado_en_marcha = (r == ESP_OK) ? (int)marcha : -1;
    (void)nvs_set_u8(h, NVS_CLAVE_MARCHA, 0);
    g_marcha_nvs = 0;

    r = nvs_commit(h);
    nvs_close(h);
    if (r != ESP_OK) ESP_LOGE(TAG, "NVS: nvs_commit ha devuelto %s", esp_err_to_name(r));
}

/* Marca "en_marcha". SOLO se llama con los motores DESHABILITADOS: escribir
 * la flash para la cache de los dos nucleos unos ms (con el lazo cerrado eso
 * seria una pasada larga). Si el valor no cambia, no escribe. */
static void nvs_marcha(uint8_t v)
{
    if (!g_nvs_ok || v == g_marcha_nvs) return;
    nvs_handle_t h;
    if (nvs_open(NVS_ESPACIO, NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_u8(h, NVS_CLAVE_MARCHA, v) == ESP_OK && nvs_commit(h) == ESP_OK) g_marcha_nvs = v;
    nvs_close(h);
}

/* Tecla n: graba los valores medidos en la fase 10; tecla k (robot): graba
 * los que acaba de medir 'c'. Los dos los RELEEN para comprobarlos (lo que
 * queda en g_prod_nvs es lo releido, no lo escrito). */
static esp_err_t grabar_nvs_valores(const float cero[2], const int8_t sentido[2])
{
    if (!g_nvs_ok) return ESP_ERR_INVALID_STATE;
    nvs_prod_t d;
    memset(&d, 0, sizeof(d));
    d.version = NVS_VERSION;
    for (int i = 0; i < 2; i++) {
        d.cero[i]    = cero[i];
        d.sentido[i] = sentido[i];
    }
    d.crc = crc_prod(&d);

    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r != ESP_OK) return r;
    r = nvs_set_blob(h, NVS_CLAVE_PROD, &d, sizeof(d));
    if (r == ESP_OK) r = nvs_commit(h);
    if (r == ESP_OK) {
        size_t tam = sizeof(g_prod_nvs);
        r = nvs_get_blob(h, NVS_CLAVE_PROD, &g_prod_nvs, &tam);
        if (r == ESP_OK && tam != sizeof(g_prod_nvs)) r = ESP_ERR_INVALID_SIZE;
    }
    nvs_close(h);
    if (r == ESP_OK) g_prod_ok = prod_valido(&g_prod_nvs, &g_prod_motivo);
    return r;
}

static esp_err_t grabar_nvs_produccion(void)
{
    return grabar_nvs_valores(CERO_MEDIDO_FASE10, SENTIDO_MEDIDO_FASE10);
}

/* Tecla N: borra SOLO los datos de produccion (el contador de arranques se queda). */
static esp_err_t borrar_nvs_produccion(void)
{
    if (!g_nvs_ok) return ESP_ERR_INVALID_STATE;
    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r != ESP_OK) return r;
    r = nvs_erase_key(h, NVS_CLAVE_PROD);
    if (r == ESP_ERR_NVS_NOT_FOUND) r = ESP_OK;   /* ya estaba vacia */
    if (r == ESP_OK) r = nvs_commit(h);
    nvs_close(h);
    if (r == ESP_OK) { g_prod_ok = false; g_prod_motivo = "BORRADA con N (pulsa n para grabarla)"; }
    return r;
}

/* ===================== (FASE 14) Modo equilibrio: utilidades ============== */

/* Copia de la foto de la IMU (la deja la tarea de la IMU; aqui solo se lee). */
static void eq_foto(eq_imu_t *f)
{
    portENTER_CRITICAL(&mux_imu);
    *f = g_eq_imu;
    portEXIT_CRITICAL(&mux_imu);
}

/* Edad de la foto en us = ahora - la hora MAS VIEJA de los dos informes que
 * usa la ley (vector de rotacion para el pitch, giroscopo para gy). Sin
 * giroscopo (t_gyro_us = 0) sale enorme: corte / rechazo, que es lo que
 * toca, porque sin gy la ley no tiene su termino derivativo. */
static uint32_t eq_edad_us(const eq_imu_t *f, int64_t ahora)
{
    const int64_t t_viejo = (f->t_rv_us < f->t_gyro_us) ? f->t_rv_us : f->t_gyro_us;
    int64_t e = ahora - t_viejo;
    if (e < 0) e = 0;                       /* la foto puede ser de despues de 'ahora' (otro nucleo) */
    if (e > 0x7FFFFFFF) e = 0x7FFFFFFF;
    return (uint32_t)e;
}

/* ===================== (FASE 16) Termino de posicion ======================
 * Kxd critico del modelo de masa puntual (INFERENCIA, cabecera P2): con el
 * lazo de pitch rapido, inclinar theta0 un angulo d acelera el robot g x d,
 * asi que x'' = -g (Kx x + Kxd x'), en SI (rad/m, rad/(m/s)); critico si
 * g Kxd = 2 raiz(g Kx), o sea Kxd = 2 raiz(Kx / g). Entra Kx en gr/cm y sale
 * Kxd en gr/(cm/s). Ejemplos: Kx 0,02 -> 0,068; 0,1 -> 0,153; 0,4 -> 0,305. */
static float pos_kxd_critico(float kx_gr_cm)
{
    const float kx_si = kx_gr_cm / RAD_A_GRADOS * 100.0f;          /* rad/m */
    const float kxd_si = 2.0f * sqrtf(kx_si / EQ_G_MS2);            /* rad/(m/s) */
    return kxd_si * RAD_A_GRADOS / 100.0f;                          /* gr/(cm/s) */
}

static float pos_kxd_actual(void)
{
    return EQ_KXD_FACTOR[g_pos_kxd_idx] * pos_kxd_critico(EQ_KX[g_pos_kx_idx]);
}

/* Lo que Kxd anade a la u, visto como un Kv sobre la rueda: u += Kp x Kxd
 * x r x wrel (theta0 baja Kxd x v, el error sube lo mismo). En V/(rad/s). */
static float pos_kxd_como_kv(void)
{
    const float kxd_si = pos_kxd_actual() / RAD_A_GRADOS * 100.0f;  /* rad/(m/s) */
    return EQ_KP[g_eq_kp_idx] * kxd_si * EQ_RUEDA_R_M;
}

/* Empieza un seguimiento (SOLO la tarea del lazo; SEG.estado tiene que ser 0) */
static void seg_empezar(int tipo, uint32_t pulso_k, int64_t ahora, float x_cm, float xref_cm)
{
    SEG.k++;
    SEG.tipo = tipo;
    SEG.pulso_k = pulso_k;
    SEG.t0_us = ahora;
    SEG.t_entrada_s = (float)(ahora - g_eq_t0_us) / 1e6f;
    SEG.x0_cm = x_cm;
    SEG.xref_cm = xref_cm;
    SEG.dir = (xref_cm >= x_cm) ? 1.0f : -1.0f;
    SEG.t_llega_s = -1.0f;
    SEG.sobrepaso_cm = 0.0f;
    SEG.dx_max_cm = 0.0f;
    SEG.t_dx_max_s = 0.0f;
    SEG.dx_tras_cm = 0.0f;
    SEG.t_fuera_s = -1.0f;
    SEG.dx_fin_cm = x_cm - xref_cm;
    SEG.dur_s = 0.0f;
    SEG.interrumpido = false;
    SEG.motivo_fin = 0;
    SEG.kx = EQ_KX[g_pos_kx_idx];
    SEG.kxd = pos_kxd_actual();
    SEG.signo = g_pos_signo;
    SEG.pos_on = g_pos_on;
    portENTER_CRITICAL(&mux_lazo);
    SEG.estado = 1;
    portEXIT_CRITICAL(&mux_lazo);
}

/* Cierra el seguimiento y lo pasa a la tarea de informe (SOLO el lazo) */
static void seg_cerrar(bool interrumpido, uint8_t motivo)
{
    if (SEG.estado != 1) return;
    portENTER_CRITICAL(&mux_lazo);
    SEG.interrumpido = interrumpido;
    SEG.motivo_fin = motivo;
    SEG.estado = 2;
    portEXIT_CRITICAL(&mux_lazo);
    avisar(AV_EQ_POS_FIN, -1, 0, 0.0f);
}

/* Una pasada del seguimiento (SOLO el lazo, con la x de esta pasada) */
static void seg_pasada(int64_t ahora, float x_cm)
{
    if (SEG.estado != 1) return;
    const float t = (float)(ahora - SEG.t0_us) / 1e6f;
    const float dx = x_cm - SEG.xref_cm;
    const float adx = fabsf(dx);
    SEG.dur_s = t;
    SEG.dx_fin_cm = dx;
    if (adx > SEG.dx_max_cm) { SEG.dx_max_cm = adx; SEG.t_dx_max_s = t; }
    if (adx > EQ_SEG_DENTRO_CM) SEG.t_fuera_s = t;
    if (SEG.tipo == 0) {
        const float pasa = SEG.dir * dx;                     /* > 0 = se ha pasado de x_ref */
        if (pasa > SEG.sobrepaso_cm) SEG.sobrepaso_cm = pasa;
        if (SEG.t_llega_s < 0.0f && adx <= EQ_SEG_LLEGA_CM) SEG.t_llega_s = t;
        if (SEG.t_llega_s >= 0.0f && adx > SEG.dx_tras_cm) SEG.dx_tras_cm = adx;
        const bool fin = (SEG.t_llega_s >= 0.0f) ? (t >= SEG.t_llega_s + EQ_SEG_QUEDA_S) : (t >= EQ_SEG_NO_LLEGA_S);
        if (fin) seg_cerrar(false, 0);
    } else {
        if (t >= EQ_SEG_PULSO_S) seg_cerrar(false, 0);
    }
}

/* ===================== (FASE 18) Seguimiento de un cambio de rumbo ==========
 * Cabecera R7. SOLO la tarea del lazo. */
static float envolver180(float a)
{
    while (a > 180.0f)   a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
}

static void gir_empezar(int64_t ahora, int off_de, int off_a, float psi)
{
    const uint32_t k = GIR.k + 1;
    portENTER_CRITICAL(&mux_lazo);
    memset((void *)&GIR, 0, sizeof(GIR));
    GIR.k = k;
    GIR.t0_us = ahora;
    GIR.t_entrada_s = (float)(ahora - g_eq_t0_us) / 1e6f;
    GIR.off_de = off_de;
    GIR.off_a = off_a;
    GIR.escalon_gr = (float)(off_a - off_de);
    GIR.dir = (off_a >= off_de) ? 1.0f : -1.0f;
    GIR.t_llega_s = -1.0f;
    GIR.psi_ant = psi;
    GIR.kpsi = EQ_GIRO_KPSI[g_giro_kpsi_idx];
    GIR.kr = EQ_GIRO_KR[g_giro_kr_idx];
    GIR.fuente = s_giro_fuente;
    GIR.estado = 1;
    portEXIT_CRITICAL(&mux_lazo);
}

/* Copia el registro para la tarea de informe y avisa: que = 1 la linea del
 * escalon, 2 la del sostenido */
static void gir_publicar(int que, bool interrumpido, uint8_t motivo)
{
    portENTER_CRITICAL(&mux_lazo);
    GIR.interrumpido = interrumpido;
    GIR.motivo_fin = motivo;
    if (que == 1) GIR_ESC = GIR;
    else          GIR_SOS = GIR;
    portEXIT_CRITICAL(&mux_lazo);
    avisar(que == 1 ? AV_EQ_GIRO_ESC : AV_EQ_GIRO_SOS, -1, 0, 0.0f);
}

/* Cierra el seguimiento en curso (otra referencia, q, ESPACIO o un corte) */
static void gir_cerrar(bool interrumpido, uint8_t motivo)
{
    if (GIR.estado == 1)      gir_publicar(1, interrumpido, motivo);
    else if (GIR.estado == 2) gir_publicar(2, interrumpido, motivo);
    else return;
    portENTER_CRITICAL(&mux_lazo);
    GIR.estado = 0;
    portEXIT_CRITICAL(&mux_lazo);
}

/* Una pasada del seguimiento. e = psi - ref (gr), err = pitch - theta0 (gr),
 * dx = x - x_ref (cm). Fase 1 (0-6 s): llegada, sobrepaso, asentamiento y lo
 * que le cuesta al equilibrio. Fase 2 (6-36 s): sostener. */
static void gir_pasada(int64_t ahora, float e, float psi, float err, float u, float ug,
                       bool sat, bool tope, bool presu, float dx)
{
    if (GIR.estado == 0) return;
    const float t = (float)(ahora - GIR.t0_us) / 1e6f;
    const float ae = fabsf(e);
    GIR.dur_s = t;
    GIR.e_fin = e;
    if (fabsf(psi - GIR.psi_ant) > 180.0f) GIR.cruza180 = true;   /* salto de +180 a -180 (o al reves) */
    GIR.psi_ant = psi;
    if (GIR.estado == 1) {
        GIR.n1++;
        GIR.p2_1 += err * err;
        if (fabsf(err) > GIR.pmax_1) GIR.pmax_1 = fabsf(err);
        if (fabsf(u) > GIR.umax_1) GIR.umax_1 = fabsf(u);
        if (fabsf(ug) > GIR.ugmax_1) GIR.ugmax_1 = fabsf(ug);
        if (sat) GIR.sat1++;
        if (tope) GIR.tope1++;
        if (presu) GIR.presu1++;
        if (fabsf(dx) > GIR.dx_max_1) GIR.dx_max_1 = fabsf(dx);
        const float pasa = GIR.dir * e;                  /* > 0 = se ha pasado de la referencia */
        if (pasa > GIR.sobrepaso_gr) GIR.sobrepaso_gr = pasa;
        if (GIR.t_llega_s < 0.0f && ae <= EQ_GIRO_LLEGA_GR) GIR.t_llega_s = t;
        if (ae > EQ_GIRO_LLEGA_GR) GIR.t_fuera_s = t;
        if (t >= EQ_GIRO_FASE1_S) {
            gir_publicar(1, false, 0);
            portENTER_CRITICAL(&mux_lazo);
            GIR.estado = 2;
            portEXIT_CRITICAL(&mux_lazo);
        }
    } else {
        GIR.n2++;
        GIR.e2_sum += e;
        GIR.e2_sum2 += e * e;
        if (ae > GIR.e2_max) GIR.e2_max = ae;
        GIR.p2_2 += err * err;
        if (sat) GIR.sat2++;
        if (presu) GIR.presu2++;
        if (fabsf(dx) > GIR.dx_max_2) GIR.dx_max_2 = fabsf(dx);
        if (t >= EQ_GIRO_FASE2_S) gir_cerrar(false, 0);
    }
}

/* ===================== (FASE 19) La altura: rampa, tabla y seguimiento =====
 * Cabecera A2-A5. Todo esto lo llama SOLO la tarea del lazo. */
static int servo_us_limitado(int i, int us);   /* (mas abajo, con el LEDC) */

/* theta calculado de la pata L para unos us: sirve para ordenar posturas */
static float alt_theta_L(int us)
{
    return SERVO_ANCLA_THETA + ((float)us - SERVO_ANCLA_US) / ((float)SERVO_SIGNO[0] * SERVO_US_POR_GRADO[0]);
}

/* Postura de llegada de < (sube = 0) o > (sube = 1), o -1 si ya esta en ese
 * extremo. Desde una postura, la de al lado; desde una rampa congelada
 * (intermedia), la mas cercana hacia ese lado. Subir = extender = theta MAS
 * negativo. */
static int alt_destino(int sube)
{
    const int p = g_alt_post;
    if (p >= 0) {
        const int a = p + (sube ? 1 : -1);
        return (a >= 0 && a < ALT_N) ? a : -1;
    }
    const float th = alt_theta_L(SERVO_EST[0].actual_us);
    int mejor = -1;
    float dmejor = 1e9f;
    for (int q = 0; q < ALT_N; q++) {
        const float tq = alt_theta_L(ALT_US[q][0]);
        const float d = sube ? (th - tq) : (tq - th);    /* > 0 = esta hacia ese lado */
        if (d > 0.3f && d < dmejor) { dmejor = d; mejor = q; }
    }
    return mejor;
}

/* Base del theta0 que esta mandando (gr): con el termino de posicion, la base
 * MAS el integrador lento (lo que queda cuando x = x_ref); con el theta0
 * automatico, el theta0 en vigor. */
static float alt_base_actual(void)
{
    return g_pos_on ? (g_pos_th0_base + s_pos_int_gr) : g_eq_th0_gr;
}

/* Pone la base del theta0 (gr). Con el termino de posicion, el integrador
 * pasa a 0 (cabecera A3): b es el punto de equilibrio entero. */
static void alt_fijar_base(float b)
{
    if (g_pos_on) {
        g_pos_th0_base = b;
        s_pos_int_gr = 0.0f;
    } else {
        g_eq_th0_gr = b;
        g_eq_th0_ref = b;
    }
}

/* Empieza la rampa hacia la postura a (las patas ya estan enganchadas y
 * quietas: lo ha comprobado quien llama). La duracion es proporcional al
 * angulo de la pata que mas se mueve. */
static void alt_rampa_empezar(int a, int64_t ahora)
{
    float dmax = 0.0f;
    for (int i = 0; i < 2; i++) {
        ALR.us0[i] = SERVO_EST[i].actual_us;
        ALR.us1[i] = servo_us_limitado(i, ALT_US[a][i]);
        const float d = fabsf((float)(ALR.us1[i] - ALR.us0[i])) / SERVO_US_POR_GRADO[i];
        if (d > dmax) dmax = d;
        SERVO_EST[i].modo = SERVO_PARADO;
    }
    float dur = ALT_RAMPA_S[g_alt_rampa_idx] * dmax / ALT_RECORRIDO_GR;
    if (dur < ALT_RAMPA_MIN_S) dur = ALT_RAMPA_MIN_S;
    ALR.k++;
    ALR.t0_us  = ahora;
    ALR.dur_s  = dur;
    ALR.de     = g_alt_post;
    ALR.a      = a;
    ALR.lambda = 0.0f;
    ALR.llego  = 0;
    ALR.en_eq  = (s_eq_sesion && g_eq) ? 1 : 0;
    ALR.activo = 1;
    g_alt_rampa_activa = 1;
    g_alt_lambda = 0.0f;
    g_alt_post = -1;                                  /* mientras se mueve, intermedia */
    avisar(AV_ALT_EMPIEZA, -1, (uint8_t)a, dur);
}

/* Cada pasada del lazo, en CUALQUIER estado: avanza la rampa. Escribe el
 * objetivo ANTES que el actual: si el tick de 10 ms de los servos lee entre
 * medias, como mucho da un paso de 5 us hacia el sitio bueno, nunca hacia
 * atras. ALR.llego vale 1 solo en la pasada en que acaba (la consume la ley,
 * que va despues en esta misma pasada). */
static void alt_rampa_pasada(int64_t ahora)
{
    ALR.llego = 0;
    if (!ALR.activo) return;
    float lam = (float)(ahora - ALR.t0_us) / (ALR.dur_s * 1e6f);
    if (lam < 0.0f) lam = 0.0f;
    if (lam > 1.0f) lam = 1.0f;
    ALR.lambda = lam;
    g_alt_lambda = lam;
    for (int i = 0; i < 2; i++) {
        const int us = (int)lroundf((float)ALR.us0[i] + lam * (float)(ALR.us1[i] - ALR.us0[i]));
        SERVO_EST[i].objetivo_us = us;
        SERVO_EST[i].actual_us   = us;
    }
    if (lam >= 1.0f) {
        ALR.activo = 0;
        g_alt_rampa_activa = 0;
        ALR.llego = 1;
        g_alt_post = ALR.a;
        avisar(AV_ALT_LLEGA, -1, (uint8_t)ALR.a, ALR.dur_s);
    }
}

/* ESPACIO, q o un corte con la rampa en marcha: las patas se quedan sujetas
 * donde estan (postura intermedia, salvo que no hubiera empezado a moverse). */
static void alt_rampa_parar(uint8_t motivo)
{
    if (!ALR.activo) return;
    ALR.activo = 0;
    g_alt_rampa_activa = 0;
    for (int i = 0; i < 2; i++) SERVO_EST[i].objetivo_us = SERVO_EST[i].actual_us;
    g_alt_post = (ALR.lambda <= 0.0f) ? ALR.de : -1;
    avisar(AV_ALT_PARADA, -1, motivo, ALR.lambda);
}

/* Copia el seguimiento para la tarea de informe y avisa: que = 1 la linea del
 * cambio, 2 la del quieto */
static void alt_seg_publicar(int que, bool interrumpido, uint8_t motivo)
{
    portENTER_CRITICAL(&mux_lazo);
    ALS.interrumpido = interrumpido;
    ALS.motivo_fin = motivo;
    if (que == 1) ALS_CAMBIO = ALS;
    else          ALS_QUIETO = ALS;
    portEXIT_CRITICAL(&mux_lazo);
    avisar(que == 1 ? AV_ALT_CAMBIO : AV_ALT_QUIETO, -1, 0, 0.0f);
}

/* Cierra el seguimiento en curso (otra postura, q, ESPACIO o un corte) */
static void alt_seg_cerrar(bool interrumpido, uint8_t motivo)
{
    if (ALS.estado == 1 || ALS.estado == 2) alt_seg_publicar(1, interrumpido, motivo);
    else if (ALS.estado == 3)               alt_seg_publicar(2, interrumpido, motivo);
    else return;
    portENTER_CRITICAL(&mux_lazo);
    ALS.estado = 0;
    portEXIT_CRITICAL(&mux_lazo);
}

/* Abre un seguimiento: tipo 0 = un cambio de postura (empieza en la rampa),
 * tipo 1 = un quieto de 30 s sin cambio (tecla =) */
static void alt_seg_empezar(int tipo, int64_t ahora, int de, int a, float dur)
{
    const uint32_t k = ALS.k + 1;
    eq_imu_t f;
    eq_foto(&f);
    const float base = alt_base_actual();
    const float kd = g_eq_kd_v;
    portENTER_CRITICAL(&mux_lazo);
    memset((void *)&ALS, 0, sizeof(ALS));
    ALS.k = k;
    ALS.tipo = tipo;
    ALS.de = de;
    ALS.a = a;
    ALS.modo_tabla = g_alt_tabla_modo;
    ALS.dur_rampa_s = dur;
    ALS.t0_us = ahora;
    ALS.t_entrada_s = (float)(ahora - g_eq_t0_us) / 1e6f;
    ALS.th0_antes = ALS.th0_desp = base;
    ALS.kd_antes = ALS.kd_desp = kd;
    ALS.t_fuera_s = -1.0f;
    ALS.pitch_ini = ALS.pitch_fin = f.pitch_gr;
    ALS.roll_ini = ALS.roll_min = ALS.roll_max = ALS.roll_fin = f.roll_gr;
    if (tipo == 1) { ALS.t_q0_us = ahora; ALS.estado = 3; }
    else           { ALS.estado = 1; }
    portEXIT_CRITICAL(&mux_lazo);
    if (tipo == 1) avisar(AV_ALT_QUIETO_INI, -1, 0, 0.0f);
}

/* Inicio de la rampa en equilibrio con la tabla en INTERPOLA: lo que hay al
 * empezar (el integrador sumado a la base, sin escalon) */
static float s_alt_i_th0_0 = 0.0f;                   /* SOLO el lazo */
static float s_alt_i_kd0 = ALT_KD_REF;

/* Dentro de eq_ley, antes del theta0 automatico y del termino de posicion:
 * aplica la tabla de la postura de llegada (cabecera A3). */
static void alt_aplicar_tabla(void)
{
    if (!ALR.en_eq || ALR.a < 0) return;
    if (!ALR.activo && !ALR.llego) return;           /* solo durante la rampa y en la pasada en que llega */
    const int modo = ALS.modo_tabla;                 /* el de cuando empezo la rampa */
    if (modo == ALT_TABLA_OFF) return;
    const int a = ALR.a;
    const bool th_ok = g_alt_th0_n[a] > 0;
    const bool kd_ok = g_alt_kd_ok[a] != 0;
    if (modo == ALT_TABLA_INTERP) {
        const float lam = ALR.lambda;
        if (th_ok) alt_fijar_base(s_alt_i_th0_0 + lam * (g_alt_th0[a] - s_alt_i_th0_0));
        if (kd_ok) g_eq_kd_v = s_alt_i_kd0 + lam * (g_alt_kd[a] - s_alt_i_kd0);
        if (!ALR.llego) return;
        g_alt_av_th0_de = s_alt_i_th0_0;
        g_alt_av_kd_de = s_alt_i_kd0;
    } else {                                         /* SALTO: solo al llegar */
        if (!ALR.llego) return;
        g_alt_av_th0_de = alt_base_actual();
        g_alt_av_kd_de = g_eq_kd_v;
        if (th_ok) {
            ALS.salto_gr = g_alt_th0[a] - g_alt_av_th0_de;
            ALS.salto = true;
            alt_fijar_base(g_alt_th0[a]);
        }
        if (kd_ok) g_eq_kd_v = g_alt_kd[a];
    }
    g_alt_av_th0_a = alt_base_actual();
    g_alt_av_kd_a = g_eq_kd_v;
    g_alt_av_post = a;
    g_alt_av_th0_ok = th_ok ? 1 : 0;
    g_alt_av_kd_ok = kd_ok ? 1 : 0;
    avisar(AV_ALT_TABLA, -1, (uint8_t)modo, 0.0f);
}

/* Una pasada del seguimiento (dentro de eq_ley, despues de la ley). err =
 * pitch - theta0 (gr), dx = x - x_ref (cm). */
static void alt_seg_pasada(int64_t ahora, float err, float pitch, float roll, float u, bool sat, float dx)
{
    if (ALS.estado == 0) return;
    const float ae = fabsf(err);
    if (ALS.estado == 1 || ALS.estado == 2) {
        ALS.n1++;
        if (sat) ALS.sat1++;
        if (fabsf(u) > ALS.u_max) ALS.u_max = fabsf(u);
        if (fabsf(dx) > ALS.dx_max_1) ALS.dx_max_1 = fabsf(dx);
        ALS.dx_fin = dx;
        if (roll < ALS.roll_min) ALS.roll_min = roll;
        if (roll > ALS.roll_max) ALS.roll_max = roll;
        const float dr = fabsf(roll - ALS.roll_ini);
        if (dr > ALS.droll_max) ALS.droll_max = dr;
        ALS.roll_fin = roll;
        ALS.pitch_fin = pitch;
        if (ALS.estado == 1) {
            if (ae > ALS.err_max_r) ALS.err_max_r = ae;
            if (ALR.llego || !ALR.activo) {          /* la rampa acaba en esta pasada */
                ALS.t_fin_us = ahora;
                ALS.dur_rampa_s = (float)(ahora - ALS.t0_us) / 1e6f;
                ALS.th0_desp = alt_base_actual();
                ALS.kd_desp = g_eq_kd_v;
                portENTER_CRITICAL(&mux_lazo);
                ALS.estado = 2;
                portEXIT_CRITICAL(&mux_lazo);
            }
        } else {
            if (ae > ALS.err_max_t) ALS.err_max_t = ae;
            const float t = (float)(ahora - ALS.t_fin_us) / 1e6f;
            if (ae > ALT_ASIENTA_GR) ALS.t_fuera_s = t;
            if (t >= ALT_FASE1_S) {
                alt_seg_publicar(1, false, 0);
                portENTER_CRITICAL(&mux_lazo);
                ALS.estado = 3;
                ALS.t_q0_us = ahora;
                portEXIT_CRITICAL(&mux_lazo);
            }
        }
    } else {                                          /* 3: quieto */
        ALS.n3++;
        if (sat) ALS.sat3++;
        ALS.e3_sum2 += err * err;
        if (ae > ALS.e3_max) ALS.e3_max = ae;
        if (fabsf(dx) > ALS.dx3_max) ALS.dx3_max = fabsf(dx);
        ALS.dx3_sum2 += dx * dx;
        ALS.roll3_sum += roll;
        ALS.dur_q_s = (float)(ahora - ALS.t_q0_us) / 1e6f;
        if (ALS.dur_q_s >= ALT_QUIETO_S) alt_seg_cerrar(false, 0);
    }
}

/* Cierra la sesion de equilibrio (SOLO desde la tarea del lazo): devuelve los
 * dos motores al modo angulo sujetando donde estan (lo que hace 'q' al
 * salir, 26 par. 5), deja la copia para EQ FIN y avisa. Lo llaman la tecla q,
 * ESPACIO (ORD_PARAR), cortar() (cualquier corte con la sesion abierta) y el
 * perro guardian a traves del lazo. g_eq baja LO PRIMERO: asi el perro deja
 * de vigilar antes de cualquier escritura en la flash (parar_todo() escribe
 * la marca en_marcha y eso para la cache unos ms). En un corte, despues de
 * esto cortar() deshabilita los motores: el modo angulo queda preparado para
 * el siguiente 'g'. */
static void eq_cerrar(uint8_t motivo)
{
    g_eq = 0;
    s_eq_sesion = false;
    /* (fase 15) un pulso a medio grabar se da por interrumpido: la tarea de
     * informe imprime lo que haya con la marca INTERRUMPIDO */
    if (PUL.estado == 1) {
        portENTER_CRITICAL(&mux_lazo);
        PUL.interrumpido = true;
        PUL.motivo_fin = motivo;
        PUL.estado = 2;
        portEXIT_CRITICAL(&mux_lazo);
        avisar(AV_EQ_PULSO_FIN, -1, 0, 0.0f);
    }
    /* (fase 16) un seguimiento a medias, igual; y theta0 vuelve a su base
     * (despues de copiarlo a EQ FIN, abajo), para que la tirada siguiente
     * no herede el termino de posicion del final de esta. */
    seg_cerrar(true, motivo);
    gir_cerrar(true, motivo);                 /* (fase 18) un seguimiento de rumbo a medias, igual */
    alt_seg_cerrar(true, motivo);             /* (fase 19) un cambio de altura o un quieto a medias, igual */
    alt_rampa_parar(motivo);                  /* (fase 19) y las patas se quedan donde esten */
    const int64_t ahora = esp_timer_get_time();
    for (int i = 0; i < 2; i++) {
        BLDCMotor *m = MOT[i];
        m->controller = MotionControlType::angle;
        m->target = m->shaft_angle;                      /* sujeta donde esta, sin salto */
        m->PID_velocity.reset();
        m->P_angle.reset();
        fijar_uq_max(m, UQ_ESCALON[ESCALON_CONTINUO]);
        /* La referencia de 'a', 'b' y de la linea M pasa a ser donde ha
         * quedado la rueda: tras rodar hasta 720 gr, volver a la de 'g'
         * daria un error de posicion de mas de 40 gr y un CORTE_ERROR nada
         * mas pulsar 'a'. */
        g_base[i] = m->shaft_angle;
    }
    g_escalon = ESCALON_CONTINUO;
    g_obj_20 = 0;
    portENTER_CRITICAL(&mux_lazo);
    EQF.s      = EQS;
    EQF.motivo = motivo;
    EQF.dur_s  = (float)(ahora - g_eq_t0_us) / 1e6f;
    EQF.kp     = EQ_KP[g_eq_kp_idx];
    EQF.kd     = g_eq_kd_v;                /* (fase 19) el Kd EN VIGOR */
    EQF.kv     = EQ_KV[g_eq_kv_idx];
    EQF.th0    = g_eq_th0_gr;
    EQF.pos_on = g_pos_on;
    EQF.pos_signo = g_pos_signo;
    EQF.pos_kx = EQ_KX[g_pos_kx_idx];
    EQF.pos_kxd = pos_kxd_actual();
    EQF.pos_th0_base = g_pos_th0_base;
    EQF.comp_on = g_f17_comp_on;          /* (fase 17) */
    EQF.uf      = g_f17_uf_v;
    EQF.vel10   = g_f17_vel10;
    EQF.giro_on = g_eq_giro_on ? 1 : 0;   /* (fase 18) */
    EQF.giro_fuente = s_giro_fuente;
    EQF.kpsi    = EQ_GIRO_KPSI[g_giro_kpsi_idx];
    EQF.kr      = EQ_GIRO_KR[g_giro_kr_idx];
    portEXIT_CRITICAL(&mux_lazo);
    if (g_pos_on) {
        g_eq_th0_gr = g_pos_th0_base;
        g_pos_on = 0;
    }
    avisar(AV_EQ_FIN, -1, motivo, EQF.dur_s);
}

/* Suma una pasada a una ventana (EQV o EQS). Dentro de mux_lazo. */
typedef struct {
    bool     hecha;               /* la ley ha corrido en esta pasada */
    float    err_gr, gy, u, ws, techo;
    float    av_gr[2];
    bool     sat, cruce;
    uint32_t edad_us;
    uint32_t muestra_us;          /* (fase 15) edad de la muestra (la mas vieja de pitch y gy) */
    uint32_t lat_us;              /* (fase 15) despertar de la tarea de la IMU */
    float    x_cm, xref_cm;       /* (fase 16) posicion y referencia */
    bool     th0_tope;            /* (fase 16) theta0 en su tope de 8 gr */
    float    ucomp;               /* (fase 17) u_comp de esta pasada (V) */
    bool     comp_activa;         /* (fase 17) la compensacion empuja (O encendida y signo != 0) */
    bool     comp_cambio;         /* (fase 17) el signo de la compensacion ha cambiado a +-1 */
    float    psi, ref, e_psi, gz, ug;   /* (fase 18) rumbo, referencia, error (gr), gz (rad/s), u_giro (V) */
    bool     g_tope, g_presu;     /* (fase 18) giro en su tope de 0,8 V / recortado por el presupuesto */
} eq_pasada_t;

static void eqv_sumar(eqv_t *v, const eq_pasada_t *p, uint32_t dt, uint32_t calc)
{
    if (v->n == 0) {
        v->err_min = v->err_max = p->err_gr;
        v->gy_min  = v->gy_max  = p->gy;
        v->u_min   = v->u_max   = p->u;
    } else {
        if (p->err_gr < v->err_min) v->err_min = p->err_gr;
        if (p->err_gr > v->err_max) v->err_max = p->err_gr;
        if (p->gy < v->gy_min) v->gy_min = p->gy;
        if (p->gy > v->gy_max) v->gy_max = p->gy;
        if (p->u < v->u_min) v->u_min = p->u;
        if (p->u > v->u_max) v->u_max = p->u;
    }
    if (v->n == 0 || p->ug < v->ug_min) v->ug_min = p->ug;     /* (fase 18) */
    if (v->n == 0 || p->ug > v->ug_max) v->ug_max = p->ug;
    v->n++;
    v->err_sum += p->err_gr;  v->err_sum2 += p->err_gr * p->err_gr;
    v->gy_sum  += p->gy;      v->gy_sum2  += p->gy * p->gy;
    v->u_sum   += p->u;       v->u_sum2   += p->u * p->u;
    if (p->sat)   v->n_sat++;
    if (p->cruce) v->cruces++;
    v->ws_sum += p->ws;
    for (int i = 0; i < 2; i++) {
        v->av[i] = p->av_gr[i];
        if (fabsf(p->av_gr[i]) > v->av_max[i]) v->av_max[i] = fabsf(p->av_gr[i]);
    }
    if (p->edad_us > v->edad_max_us) v->edad_max_us = p->edad_us;
    if (p->muestra_us > v->muestra_max_us) v->muestra_max_us = p->muestra_us;   /* (fase 15) */
    if (p->lat_us > v->lat_max_us) v->lat_max_us = p->lat_us;
    if (dt > v->dt_max)     v->dt_max = dt;
    if (calc > v->calc_max) v->calc_max = calc;
    v->techo = p->techo;
    /* (fase 16) */
    v->x_cm = p->x_cm;
    v->xref_cm = p->xref_cm;
    const float dx = p->x_cm - p->xref_cm;
    if (fabsf(dx) > v->dx_max_cm) v->dx_max_cm = fabsf(dx);
    v->dx_sum2 += dx * dx;
    if (p->th0_tope) v->n_th0_tope++;
    v->uc_sum += p->ucomp;                /* (fase 17) */
    if (p->comp_activa) v->n_comp++;
    if (p->comp_cambio) v->comp_cambios++;
    v->psi = p->psi;                      /* (fase 18) */
    v->ref = p->ref;
    v->e_psi = p->e_psi;
    if (fabsf(p->e_psi) > v->e_psi_max) v->e_psi_max = fabsf(p->e_psi);
    v->e_psi_sum2 += p->e_psi * p->e_psi;
    v->ug_sum2 += p->ug * p->ug;
    if (p->g_tope) v->n_gtope++;
    if (p->g_presu) v->n_gpresu++;
}

/* ===================== (FASE 17, G1) Ensayo de arranque =====================
 * Rampa de Uq a escalones de 20 mV en una rueda (en el aire) o en las dos (en
 * el suelo), en modo par, desde la tarea del lazo. Nada de imprimir aqui: cada
 * rampa cerrada deja su resultado en ARR.r[k] (dentro de mux_lazo) y un aviso.
 * Los angulos y velocidades van con el signo "adelante" de cada rueda (s_i),
 * asi que + es siempre hacia delante del robot. shaft_angle / shaft_velocity
 * son los de la pasada anterior (los actualiza move()), como en la ley. */
static inline bool arr_usa(int i)
{
    return ARR.objetivo == ARR_OBJ_LAS_DOS || ARR.objetivo == ARR_OBJ_GIRO || ARR.objetivo == i;
}

static float arr_angulo(void)
{
    const float a0 = (float)g_eq_signo[0] * MOT[0]->shaft_angle;
    const float a1 = (float)g_eq_signo[1] * MOT[1]->shaft_angle;
    if (ARR.objetivo == ARR_OBJ_FOC1) return a0;
    if (ARR.objetivo == ARR_OBJ_FOC2) return a1;
    if (ARR.objetivo == ARR_OBJ_GIRO) return 0.5f * (a0 - a1);   /* (fase 18) a_d: FOC1 adelante y FOC2 atras = + */
    return 0.5f * (a0 + a1);
}

static float arr_vel(void)
{
    const float w0 = (float)g_eq_signo[0] * MOT[0]->shaft_velocity;
    const float w1 = (float)g_eq_signo[1] * MOT[1]->shaft_velocity;
    if (ARR.objetivo == ARR_OBJ_FOC1) return w0;
    if (ARR.objetivo == ARR_OBJ_FOC2) return w1;
    if (ARR.objetivo == ARR_OBJ_GIRO) return 0.5f * (w0 - w1);   /* (fase 18) */
    return 0.5f * (w0 + w1);
}

/* Uq de los motores del ensayo: u >= 0 y el sentido de la rampa en curso */
static void arr_mandar(float u)
{
    const float sentido = (ARR.k % 2 == 0) ? 1.0f : -1.0f;      /* + - + - + - */
    for (int i = 0; i < 2; i++) {
        /* (fase 18) GIRO: lo mismo que la ley con u = 0 y u_giro = sentido x u,
         * o sea target_1 = s1 (+u_giro), target_2 = s2 (-u_giro) */
        const float lado = (ARR.objetivo == ARR_OBJ_GIRO && i == 1) ? -1.0f : 1.0f;
        if (arr_usa(i)) MOT[i]->target = (float)g_eq_signo[i] * sentido * lado * u;
    }
}

/* Acaba la serie: los motores del ensayo vuelven a modo angulo sujetando
 * donde estan (como al salir del equilibrio), y si era una serie COMPLETA de
 * LAS DOS fija U_f = media de las tensiones de PARADA (cabecera G2). Lo llama
 * arr_pasada() y parar_todo() (ESPACIO o cualquier corte), los dos en la
 * tarea del lazo. */
static void arr_acabar(uint8_t motivo)
{
    if (!ARR.activo) return;
    for (int i = 0; i < 2; i++) {
        if (!arr_usa(i)) continue;
        BLDCMotor *m = MOT[i];
        m->target = 0.0f;
        m->controller = MotionControlType::angle;
        m->target = m->shaft_angle;                      /* sujeta donde esta, sin salto */
        m->PID_velocity.reset();
        m->P_angle.reset();
        fijar_uq_max(m, UQ_ESCALON[ESCALON_CONTINUO]);
        g_base[i] = m->shaft_angle;                      /* la referencia de 'a' y de la linea M, como en eq_cerrar */
    }
    portENTER_CRITICAL(&mux_lazo);
    ARR.motivo_fin = motivo;
    ARR.giro_serie_gr = (arr_angulo() - ARR.a_serie) * RAD_A_GRADOS;
    ARR.activo = 0;
    portEXIT_CRITICAL(&mux_lazo);
    if (motivo == 0 && ARR.objetivo == ARR_OBJ_LAS_DOS) {
        float suma = 0.0f;
        int n = 0;
        for (int k = 0; k < ARR_N; k++) {
            if (ARR.r[k].u_par >= 0.0f) { suma += ARR.r[k].u_par; n++; }
        }
        if (n > 0) {
            float uf = suma / (float)n;
            if (uf > F17_UF_MAX_V) uf = F17_UF_MAX_V;
            g_f17_uf_v = uf;
            g_f17_uf_auto = 1;
        }
    }
    avisar(AV_ARR_FIN, ARR.objetivo, motivo, 0.0f);
}

/* Cierra la rampa k (resultado en ARR.r[k]) y pasa a la siguiente, o acaba */
static void arr_cerrar_rampa(float phi)
{
    portENTER_CRITICAL(&mux_lazo);
    ARR.r[ARR.k].giro_gr = (phi - ARR.a_rampa) * RAD_A_GRADOS;
    portEXIT_CRITICAL(&mux_lazo);
    avisar(AV_ARR_RAMPA, ARR.objetivo, (uint8_t)ARR.k, 0.0f);
    ARR.k++;
    ARR.pasos = 0;
    arr_mandar(0.0f);
    if (ARR.k >= ARR_N) {
        arr_acabar(0);
        return;
    }
    ARR.fase = 0;                                         /* 1 s a 0 V antes de la siguiente */
    ARR.t_fase_us = esp_timer_get_time();
    ARR.ruido = 0.0f;
}

/* Una pasada del ensayo (en el lazo, ANTES de loopFOC()/move()) */
static void arr_pasada(int64_t ahora)
{
    if (!ARR.activo) return;
    const float phi = arr_angulo();
    const float w = arr_vel();
    /* Corte de recorrido de la serie: 720 gr (0,50 m) desde el principio */
    if (fabsf(phi - ARR.a_serie) * RAD_A_GRADOS > ARR_RECORRIDO_GR) {
        arr_mandar(0.0f);
        arr_acabar(2);
        return;
    }
    const int64_t paso_us = (int64_t)ARR_PASO_MS * 1000;
    arr_rampa_t *r = &ARR.r[ARR.k];
    switch (ARR.fase) {
    case 0:                                               /* reposo a 0 V: ruido de wrel */
        if (fabsf(w) > ARR.ruido) ARR.ruido = fabsf(w);
        if (ahora - ARR.t_fase_us >= (int64_t)ARR_REPOSO_MS * 1000) {
            portENTER_CRITICAL(&mux_lazo);
            r->sentido = (ARR.k % 2 == 0) ? 1 : -1;
            r->ruido_w = ARR.ruido;
            r->u_arr = -1.0f;
            r->u_par = -1.0f;
            r->t_arr_s = 0.0f;
            portEXIT_CRITICAL(&mux_lazo);
            ARR.fase = 1;
            ARR.t_fase_us = ARR.t_rampa_us = ARR.t_paso_us = ahora;
            ARR.a_rampa = phi;
            ARR.pasos = 1;                                /* primer escalon: 20 mV */
        }
        break;
    case 1:                                               /* sube */
        if (fabsf(phi - ARR.a_rampa) * RAD_A_GRADOS >= ARR_GIRA_GR) {
            /* ARRANCA: se apunta la tension de este escalon y se baja YA */
            portENTER_CRITICAL(&mux_lazo);
            r->u_arr = (float)ARR.pasos * ARR_PASO_V;
            r->t_arr_s = (float)(ahora - ARR.t_rampa_us) / 1e6f;
            portEXIT_CRITICAL(&mux_lazo);
            ARR.fase = 2;
            ARR.pasos--;
            ARR.t_paso_us = ahora;
            ARR.mitad_ok = false;
        } else if (ahora - ARR.t_paso_us >= paso_us) {
            ARR.pasos++;
            ARR.t_paso_us = ahora;
            if ((float)ARR.pasos * ARR_PASO_V > ARR_UQ_MAX_V + 0.001f) {   /* NO ARRANCA hasta el tope */
                arr_cerrar_rampa(phi);
                return;
            }
        }
        break;
    case 2:                                               /* baja */
        if (!ARR.mitad_ok && ahora - ARR.t_paso_us >= paso_us / 2) { ARR.a_mitad = phi; ARR.mitad_ok = true; }
        if (ahora - ARR.t_paso_us >= paso_us) {
            const bool quieta = ARR.mitad_ok && fabsf(phi - ARR.a_mitad) * RAD_A_GRADOS < ARR_QUIETO_GR;
            if (quieta || ARR.pasos <= 0) {
                /* SE PARA con la tension de este escalon (0 V = sigue girando
                 * hasta el final de la rampa: la inercia, no la friccion) */
                portENTER_CRITICAL(&mux_lazo);
                r->u_par = (float)ARR.pasos * ARR_PASO_V;
                portEXIT_CRITICAL(&mux_lazo);
                arr_cerrar_rampa(phi);
                return;
            }
            ARR.pasos--;
            ARR.t_paso_us = ahora;
            ARR.mitad_ok = false;
        }
        break;
    default:
        break;
    }
    arr_mandar((float)ARR.pasos * ARR_PASO_V);
}

static void parar_todo(void)
{
    motor1.disable();      /* PWM a 0 y EN a 0 (BLDCMotor.cpp:103-111) */
    motor2.disable();
    g_pico_queda_s = 0;
    arr_acabar(1);         /* (fase 17) un ensayo de arranque en marcha se da por cortado */
    if (g_bloqueo) {       /* un bloqueo en marcha se da por cancelado */
        portENTER_CRITICAL(&mux_lazo);
        BLQ.ms = (int)((esp_timer_get_time() - BLQ.t0_us) / 1000);
        BLQ.activo = 0;
        BLQ.cancelado = 1;
        portEXIT_CRITICAL(&mux_lazo);
        g_bloqueo = 0;
        avisar(AV_BLOQUEO_FIN, BLQ.motor, 1, 0.0f);
    }
    nvs_marcha(0);         /* motores YA deshabilitados: se puede escribir la flash */
}

/* ===================== TAREA DEL LAZO (nucleo 0) ========================= */

static int g_vel_alta_ms[2] = { 0, 0 };

/* Corte automatico: deshabilita los dos, vuelve a ARMADO y lo dice.
 * (fase 14) Si habia una sesion de equilibrio abierta, la cierra ANTES (modo
 * angulo, g_eq a 0, EQ FIN con el motivo del corte): todos los cortes, los
 * nuevos y los de siempre, pasan por aqui. */
static void cortar(int m, corte_t motivo, float valor)
{
    if (s_eq_sesion) eq_cerrar((uint8_t)(EQM_CORTE + (int)motivo));
    parar_todo();
    g_ensayo = 0;
    g_estado = EST_ARMADO;
    g_cortes = g_cortes + 1;
    avisar(AV_CORTE, m, (uint8_t)motivo, valor);
}

/* ===================== (FASE 14) La ley de equilibrio =====================
 * Corre en la tarea del lazo, dentro de if (en_lazo), ANTES de loopFOC() /
 * move(), solo con la sesion abierta. Nada de imprimir aqui: lo que hay que
 * contar se deja en *p y se suma a EQV/EQS al final de la pasada. Los
 * numeros de cada paso son los de la cabecera (26 par. 3 y 5).
 *
 * shaft_angle y shaft_velocity son los de la PASADA ANTERIOR (los actualiza
 * move(), que viene despues): un retraso de una pasada, 3 ms. OJO, dato de la
 * libreria (FOCMotor.cpp:67-71): shaft_velocity = sensor_direction x
 * LPF_velocity(sensor->getVelocity()), o sea, la velocidad de la rueda que
 * usa wrel pasa por el MISMO filtro de Tf = TF_VEL_S = 0,05 s que el PID de
 * velocidad (congelado, no se toca). gy no pasa por ningun filtro. */
static void eq_ley(int64_t ahora, eq_pasada_t *p)
{
    eq_imu_t f;
    eq_foto(&f);
    const uint32_t edad = eq_edad_us(&f, ahora);
    /* (fase 15) edad de la MUESTRA: la misma cuenta con la hora que da el
     * BNO085 a cada muestra (la mas vieja de las dos que usa la ley). Solo se
     * registra: los cortes siguen mirando 'edad', como en la fase 14. */
    uint32_t muestra;
    {
        const int64_t t_m = (f.t_rv_m_us < f.t_gyro_m_us) ? f.t_rv_m_us : f.t_gyro_m_us;
        int64_t e = ahora - t_m;
        if (e < 0) e = 0;
        if (e > 0x7FFFFFFF) e = 0x7FFFFFFF;
        muestra = (uint32_t)e;
    }
    const float s0 = (float)g_eq_signo[0];
    const float s1 = (float)g_eq_signo[1];

    /* Avance de cada rueda desde la entrada, en grados, + = adelante */
    float av[2];
    for (int i = 0; i < 2; i++) {
        av[i] = (float)g_eq_signo[i] * (MOT[i]->shaft_angle - g_eq_pos0[i]) * RAD_A_GRADOS;
    }

    /* CORTE_IMU: sin foto valida o mas vieja de 50 ms, la ley no tiene con
     * que trabajar. Antes que nada. */
    if (!f.valida || edad > (uint32_t)EQ_IMU_EDAD_MAX_MS * 1000u) {
        cortar(-1, CORTE_IMU, f.valida ? (float)edad / 1000.0f : -1.0f);
        return;
    }

    /* Rampa de entrada (paso 6), calculada aqui porque la usan tambien el
     * theta0 automatico y el rumbo */
    float frac = (float)(ahora - g_eq_t0_us) / ((float)EQ_RAMPA_MS * 1000.0f);
    if (frac < 0.0f) frac = 0.0f;
    if (frac > 1.0f) frac = 1.0f;

    /* 2. Ruedas respecto al cuerpo (+ = rodando adelante): el signo de cada
     *    rueda lo midio r, asi que s_i x w_i es "cuanto rueda adelante" */
    const float w_rel_lib = 0.5f * (s0 * MOT[0]->shaft_velocity + s1 * MOT[1]->shaft_velocity);
    /* 2a. (fase 17, cabecera G3) La misma velocidad como dx/dt sobre 10
     *     pasadas: phi = angulo medio de rueda respecto al cuerpo (rad, +
     *     adelante) en un anillo de 11 muestras; con el anillo lleno, la mas
     *     vieja es la de hace 10 pasadas. Se llena siempre (para poder cambiar
     *     con W en marcha); hasta que esta lleno (~36 ms tras entrar, dentro
     *     de la rampa de 500 ms) se usa la de la libreria. */
    const float phi = 0.5f * (s0 * MOT[0]->shaft_angle + s1 * MOT[1]->shaft_angle);
    float w_rel_10 = w_rel_lib;
    {
        const int viejo = (s_f17_i + 1) % (F17_VEL_PASADAS + 1);
        s_f17_phi[s_f17_i] = phi;
        s_f17_t[s_f17_i] = ahora;
        s_f17_i = viejo;
        if (s_f17_n < F17_VEL_PASADAS + 1) s_f17_n++;
        if (s_f17_n == F17_VEL_PASADAS + 1) {
            const float dt10 = (float)(ahora - s_f17_t[viejo]) / 1e6f;
            if (dt10 > 0.0f) w_rel_10 = (phi - s_f17_phi[viejo]) / dt10;
        }
    }
    /*     La que usa la ley (tecla W). La compensacion (4c) usa SIEMPRE la de
     *     la libreria: asi G2 y G3 son dos variables separadas. */
    const float w_rel = g_f17_vel10 ? w_rel_10 : w_rel_lib;
    /* 3. Rueda respecto al SUELO: la rueda gira con el cuerpo (gy) mas lo que
     *    gira respecto a el. Pitch + y rodar adelante son el mismo sentido de
     *    giro alrededor del eje y del robot (izquierda), por eso se suman. */
    const float w_s = w_rel + f.gy;
    /* 3a. (fase 16) Posicion x (cm, + = adelante, 0 al entrar) y su
     *     velocidad v = r x wrel (cm/s). Es posicion MUERTA (cabecera P1).
     *     (fase 17, G4) x suma el giro del cuerpo desde la primera pasada de
     *     la tirada, por la misma razon que ws suma gy: r x (pitch - pitch0),
     *     0,7 mm por grado. v (solo para Kxd, apagado) sigue con la libreria. */
    if (!s_f17_pitch0_ok) { s_f17_pitch0_gr = f.pitch_gr; s_f17_pitch0_ok = true; }
    const float x_cm = 100.0f * EQ_RUEDA_R_M * (0.5f * (av[0] + av[1]) + (f.pitch_gr - s_f17_pitch0_gr)) / RAD_A_GRADOS;
    const float v_cms = 100.0f * EQ_RUEDA_R_M * w_rel_lib;
    g_pos_x_cm = x_cm;
    /*     Peticiones del teclado: X (encender / apagar el termino), R (x_ref
     *     aqui) y E (escalon de +5 cm). Se aplican aqui, que es donde se sabe
     *     la x de esta pasada. */
    if (g_pos_pedido != g_pos_on) {
        if (g_pos_pedido) {
            g_pos_th0_base = g_eq_th0_gr;                 /* el theta0 en vigor (de la e o del automatico) */
            g_pos_xref_cm = x_cm;                         /* sin salto: el termino arranca en 0 */
        } else {
            g_eq_th0_gr = g_pos_th0_base;                 /* el automatico sigue desde la base */
        }
        g_pos_on = g_pos_pedido;
        seg_cerrar(true, 255);                            /* un seguimiento a medias ya no vale */
        g_pos_aviso_x_cm = x_cm;
        avisar(AV_EQ_POS_MODO, -1, (uint8_t)g_pos_on, 0.0f);
    }
    if (g_pos_ref_pide != s_pos_ref_visto) {
        s_pos_ref_visto = g_pos_ref_pide;
        seg_cerrar(true, 255);
        g_pos_xref_cm = x_cm;
        s_pos_int_gr = 0.0f;
        g_pos_aviso_x_cm = x_cm;
        g_pos_aviso_motivo = 0;
        avisar(AV_EQ_POS_REF, -1, 0, x_cm);
    }
    if (g_pos_esc_pide != s_pos_esc_visto) {
        s_pos_esc_visto = g_pos_esc_pide;
        /* el teclado ya comprobo que el termino esta encendido y que no hay
         * otro seguimiento; si entre medias ha cambiado algo, se rechaza */
        if (g_pos_on && SEG.estado == 0) {
            g_pos_xref_cm = x_cm + EQ_POS_ESCALON_CM;
            s_pos_int_gr = 0.0f;
            g_pos_aviso_x_cm = x_cm;
            g_pos_aviso_motivo = 1;
            seg_empezar(0, 0, ahora, x_cm, g_pos_xref_cm);
            avisar(AV_EQ_POS_REF, -1, 1, g_pos_xref_cm);
        } else {
            avisar(AV_EQ_RECHAZO, 'E', g_pos_on ? EQRZ_POS_SEG : EQRZ_POS_OFF, 0.0f);
        }
    }
    seg_pasada(ahora, x_cm);
    /* 3a''. (fase 20, 36_DISEÑO_MANDO §4) REFERENCIAS DEL MANDO. Solo en modo
     *       mando; en MANUAL v_ref = w_ref = 0 y la ley es la de la fase 19.
     *       El enlace lo decide el LAZO con la hora de la foto del mando (no
     *       depende de que el hilo BLE siga vivo): sin foto en 500 ms, objetivo 0
     *       y las rampas llevan las referencias a cero (<= 0,5 s). */
    if (g_md_modo) {
        if (s_md_ult_us < g_eq_t0_us) s_md_ult_us = ahora;      /* primera pasada de la sesion: dt 0 */
        float dt_md = (float)(ahora - s_md_ult_us) / 1e6f;
        s_md_ult_us = ahora;
        if (dt_md < 0.0f) dt_md = 0.0f;
        if (dt_md > 0.01f) dt_md = 0.01f;                        /* como el theta0 automatico */
        mando_foto_t mf;
        mando_bp32_foto(&mf);
        const bool enlace = mando_bp32_enlazado() && mf.t_us != 0;   /* (B4) la conexion, no la edad */
        g_md_enlace_lazo = enlace;
        float v_obj = enlace ? g_md_v_obj : 0.0f;
        float w_obj = enlace ? g_md_w_obj : 0.0f;
        const float dx_md = x_cm - g_pos_xref_cm;
        /* Topes de seguimiento: si el robot no sigue, la referencia no se escapa */
        if (fabsf(dx_md) > MANDO_SEG_CONGELA_CM) v_obj = 0.0f;
        if (fabsf(s_md_epsi_prev) > MANDO_PSI_CONGELA_GR) w_obj = 0.0f;
        /* Rampas: acelera hacia un objetivo mayor del mismo signo; frena en lo demas */
        {
            float v = g_md_v_ref;
            const bool acel_v = (fabsf(v_obj) > fabsf(v)) && (v_obj * v >= 0.0f);
            const float pv = (acel_v ? MANDO_ACEL_M_S2 : MANDO_FRENA_M_S2) * dt_md;
            if (v < v_obj) { v += pv; if (v > v_obj) v = v_obj; }
            else if (v > v_obj) { v -= pv; if (v < v_obj) v = v_obj; }
            g_md_v_ref = v;
            float w = g_md_w_ref;
            const bool acel_w = (fabsf(w_obj) > fabsf(w)) && (w_obj * w >= 0.0f);
            const float pw = (acel_w ? MANDO_ACEL_W_GRS2 : MANDO_FRENA_W_GRS2) * dt_md;
            if (w < w_obj) { w += pw; if (w > w_obj) w = w_obj; }
            else if (w > w_obj) { w -= pw; if (w < w_obj) w = w_obj; }
            g_md_w_ref = w;
        }
        /* x_ref avanza con v_ref (cm); el rumbo de referencia con w_ref (gr) */
        if (g_pos_on && fabsf(dx_md) <= MANDO_SEG_CONGELA_CM) g_pos_xref_cm += 100.0f * g_md_v_ref * dt_md;
        if (fabsf(s_md_epsi_prev) <= MANDO_PSI_CONGELA_GR) s_md_psi_gr = envolver180(s_md_psi_gr + g_md_w_ref * dt_md);
        g_md_dx_cm = dx_md;
        /* CORTE_SEGUIMIENTO (sustituye en modo mando a CORTE_RECORRIDO) */
        if (fabsf(dx_md) > MANDO_SEG_CORTE_CM) {
            if (s_md_seg_desde_us == 0) s_md_seg_desde_us = ahora;
            else if (ahora - s_md_seg_desde_us >= (int64_t)MANDO_SEG_CORTE_MS * 1000) {
                cortar(-1, CORTE_SEGUIMIENTO, dx_md);
                return;
            }
        } else {
            s_md_seg_desde_us = 0;
        }
    } else {
        /* MANUAL: sin velocidades de mando (el rumbo acumulado se queda: no hay salto) */
        g_md_v_ref = 0.0f;
        g_md_w_ref = 0.0f;
        g_md_enlace_lazo = false;
    }
    /* 3a'. (fase 19, cabecera A3) la tabla de theta0 y Kd de la postura de
     *      llegada: durante la rampa (INTERPOLA) o al llegar (SALTO). Antes del
     *      theta0 automatico y del termino de posicion, que parten de la base. */
    alt_aplicar_tabla();
    /* 3b. (27/10/2026) theta0 automatico: se mueve en contra del rodar, solo
     *     con la rampa ya completa, y sin alejarse 5 gr del de la e. El dt es el
     *     real entre pasadas (tope 10 ms, para que una pasada larga no de un
     *     salto); la primera pasada de cada entrada no suma nada.
     *     (fase 16) NO corre con el termino de posicion encendido. */
    bool th0_tope = false;
    {
        if (s_eq_trim_ult_us < g_eq_t0_us) s_eq_trim_ult_us = ahora;
        float dt_s = (float)(ahora - s_eq_trim_ult_us) / 1e6f;
        s_eq_trim_ult_us = ahora;
        if (dt_s > 0.01f) dt_s = 0.01f;
        const float k_trim = EQ_TRIM[g_eq_trim_idx];
        if (!g_pos_on && k_trim > 0.0f && frac >= 1.0f) {
            float th = g_eq_th0_gr - k_trim * w_s * dt_s;
            const float ref = g_eq_th0_ref;
            if (th > ref + EQ_TRIM_MAX_GR) th = ref + EQ_TRIM_MAX_GR;
            if (th < ref - EQ_TRIM_MAX_GR) th = ref - EQ_TRIM_MAX_GR;
            g_eq_th0_gr = th;
        }
    }
    /* 3c. (fase 16) Termino de posicion explicito:
     *       theta0 = theta0_base - signo x [Kx (x - x_ref) + Kxd v]
     *     con tope de 8 gr alrededor de la base. Mismo signo que el theta0
     *     automatico (signo +1): por delante de x_ref, theta0 baja. */
    if (g_pos_on) {
        /* v filtrada (EQ_POS_TAU_V_S), solo para el amortiguamiento */
        float dv = (float)(ahora - s_pos_v_ult_us) / 1e6f;
        s_pos_v_ult_us = ahora;
        if (dv < 0.0f) dv = 0.0f;
        if (dv > 0.05f) dv = 0.05f;
        if (s_pos_v_filt_cms != s_pos_v_filt_cms) s_pos_v_filt_cms = v_cms;   /* primera pasada */
        s_pos_v_filt_cms += (v_cms - s_pos_v_filt_cms) * (dv / (EQ_POS_TAU_V_S + dv));
        /* integral lento (EQ_POS_TI_S) del mismo error, con el signo de la P */
        float di = (float)(ahora - s_pos_i_ult_us) / 1e6f;
        s_pos_i_ult_us = ahora;
        if (di < 0.0f) di = 0.0f;
        if (di > 0.05f) di = 0.05f;
        s_pos_int_gr += -(float)g_pos_signo * EQ_KX[g_pos_kx_idx] * (x_cm - g_pos_xref_cm) * di / EQ_POS_TI_S;
        if (s_pos_int_gr >  EQ_POS_INT_MAX_GR) s_pos_int_gr =  EQ_POS_INT_MAX_GR;
        if (s_pos_int_gr < -EQ_POS_INT_MAX_GR) s_pos_int_gr = -EQ_POS_INT_MAX_GR;
        const float termino = EQ_KX[g_pos_kx_idx] * (x_cm - g_pos_xref_cm) + pos_kxd_actual() * s_pos_v_filt_cms;
        float d = -(float)g_pos_signo * termino + s_pos_int_gr;
        if (d >  EQ_POS_TH0_MAX_GR) { d =  EQ_POS_TH0_MAX_GR; th0_tope = true; }
        if (d < -EQ_POS_TH0_MAX_GR) { d = -EQ_POS_TH0_MAX_GR; th0_tope = true; }
        g_eq_th0_gr = g_pos_th0_base + d;
    }
    /* 1. Error de angulo respecto al punto de equilibrio */
    const float err_gr = f.pitch_gr - g_eq_th0_gr;
    const float e_rad  = err_gr / RAD_A_GRADOS;
    /* 4. La ley. Kv con el MISMO signo que Kp (cabecera): NO invertirlo. */
    const float kp = EQ_KP[g_eq_kp_idx];
    const float kd = g_eq_kd_v;                   /* (fase 19) el Kd EN VIGOR (escalera o tabla de la postura) */
    const float kv = EQ_KV[g_eq_kv_idx];
    /* (fase 20) Kv sobre (w_s - w_ref): con el mando, el equilibrio de la ley es
     * rodar a v_ref; sin w_ref haria falta 0,30 x 2,5 / 27 rad = 1,6 gr de
     * inclinacion para sostener 0,10 m/s. En MANUAL w_ref = 0: la ley de siempre. */
    const float w_ref_md = g_md_v_ref / EQ_RUEDA_R_M;
    float u_avance = kp * e_rad + kd * f.gy + kv * (w_s - w_ref_md);
    /* 4b. (fase 15) Pulso de par (tecla T): +A voltios los primeros 150 ms,
     *     ANTES del recorte (el total nunca pasa del techo). */
    if (PUL.estado == 1 && (ahora - PUL.t0_us) < (int64_t)EQ_PULSO_MS * 1000) u_avance += PUL.amp;
    /* 4c. (fase 17, cabecera G2) Compensacion de la friccion: un AVANCE
     *     u_comp = U_f x signo(wrel), no un lazo (no cambia Kv). El signo es el
     *     de wrel de la libreria (rueda respecto al cuerpo), con zona muerta e
     *     histeresis: toma signo por encima de 0,15 rad/s y vuelve a 0 por
     *     debajo de 0,075, para que en reposo no castanetee. Con la rueda
     *     parada no empuja: compensa la friccion de RODAR (la de parada de la
     *     serie ARR), no la de arranque. Lleva la rampa de entrada (frac). El
     *     estado del signo corre siempre; solo empuja con la tecla O. */
    int lado = s_f17_lado;
    if (w_rel_lib > F17_ZM_ENTRA_RAD_S)       lado = +1;
    else if (w_rel_lib < -F17_ZM_ENTRA_RAD_S) lado = -1;
    else if (fabsf(w_rel_lib) < F17_ZM_SALE_RAD_S) lado = 0;
    const bool comp_on = (g_f17_comp_on != 0);
    const bool comp_cambio = comp_on && (lado != s_f17_lado) && (lado != 0);
    s_f17_lado = lado;
    const float u_comp = comp_on ? g_f17_uf_v * (float)lado * frac : 0.0f;
    const float u_pedida = u_avance + u_comp;     /* lo que se pide antes del recorte */
    /* 5. Techo con rampa de 500 ms desde la entrada, y recorte de u. (fase 18)
     *    ANTES del giro: el giro se queda con lo que el equilibrio deja libre. */
    const float techo = EQ_TECHO_V * frac;
    float u = u_pedida;                           /* (fase 17) = u_avance + u_comp (u_comp = 0 sin O) */
    if (u >  techo) u =  techo;
    if (u < -techo) u = -techo;
    g_md_u_abs = fabsf(u);                        /* (fase 20) para los tramos del mando */
    /* 6. (fase 18, cabecera R3-R6) SEGUIDOR DE RUMBO.
     *  6a. Rumbo de la fuente de esta sesion, en gr, envuelto a +-180. RUEDAS:
     *      la inferencia rumbo = SIGNO x 0,323 x a_d (cabecera R2), 0 al entrar. */
    const float a_d_gr = 0.5f * (av[0] - av[1]);
    float psi;
    if (s_giro_fuente == GIRO_FUENTE_GIRO)        psi = envolver180(f.yaw_g_gr);
    else if (s_giro_fuente == GIRO_FUENTE_RUEDAS) psi = envolver180((float)EQ_GIRO_SIGNO * EQ_GIRO_K_ODO * a_d_gr);
    else                                          psi = envolver180(f.yaw_gr);
    if (!s_giro_ini) {                            /* primera pasada: el rumbo de entrada es la referencia */
        s_giro_ini = true;
        s_giro_psi0 = psi;
        s_giro_off = 0;
        s_giro_e_min = 0.0f;
        g_giro_psi0_gr = psi;
    }
    /*  6b. Peticion de rumbo (teclas 0 3 4 5 6): el teclado ya lo comprobo;
     *      si entre medias ha cambiado algo, se rechaza aqui. Con un
     *      seguimiento en su fase 2 (sostenido), este se cierra INTERRUMPIDO. */
    if (g_giro_off_pide != s_giro_off_visto) {
        s_giro_off_visto = g_giro_off_pide;
        if (!g_eq_giro_on) {
            avisar(AV_EQ_RECHAZO, (int)g_giro_tecla, EQRZ_GIRO_OFF, 0.0f);
        } else if (GIR.estado == 1) {
            avisar(AV_EQ_RECHAZO, (int)g_giro_tecla, EQRZ_GIRO_SEG, 0.0f);
        } else {
            gir_cerrar(true, 254);
            const int de = s_giro_off;
            s_giro_off = g_giro_off_pedido;
            const float ref_n = envolver180(s_giro_psi0 + (float)s_giro_off + s_md_psi_gr);
            s_giro_e_min = fabsf(envolver180(psi - ref_n));
            s_giro_corte_desde_us = 0;
            g_giro_off_de = de;
            g_giro_ref_gr = ref_n;
            gir_empezar(ahora, de, s_giro_off, psi);
            avisar(AV_EQ_GIRO_REF, -1, 0, (float)s_giro_off);
        }
    }
    const float ref = envolver180(s_giro_psi0 + (float)s_giro_off + s_md_psi_gr);   /* (fase 20) + el rumbo del stick */
    g_giro_ref_gr = ref;
    const float e_psi = envolver180(psi - ref);   /* CAMINO CORTO: nunca mas de 180 gr */
    s_md_epsi_prev = e_psi;                       /* (fase 20) para el tope del rumbo de la pasada siguiente */
    g_md_epsi_gr = e_psi;
    /*  6c. La ley del giro y su presupuesto: |u| + |u_giro| <= techo. */
    float u_giro = 0.0f;
    bool g_tope = false, g_presu = false;
    if (g_eq_giro_on) {
        u_giro = -(float)EQ_GIRO_SIGNO * (EQ_GIRO_KPSI[g_giro_kpsi_idx] * e_psi / RAD_A_GRADOS
                                          + EQ_GIRO_KR[g_giro_kr_idx] * (f.gz - g_md_w_ref / RAD_A_GRADOS));   /* (fase 20) - w_ref */
        const float tope_g = EQ_GIRO_MAX_V * frac;
        if (u_giro >  tope_g) { u_giro =  tope_g; g_tope = true; }
        if (u_giro < -tope_g) { u_giro = -tope_g; g_tope = true; }
        float presu = techo - fabsf(u);
        if (presu < 0.0f) presu = 0.0f;
        if (u_giro >  presu) { u_giro =  presu; g_presu = true; }
        if (u_giro < -presu) { u_giro = -presu; g_presu = true; }
    }
    /* 7. A cada motor, con su signo (Uq en voltios: modo torque). Con el
     *    presupuesto de 6c ninguna rueda pasa del techo; el recorte de cada
     *    una se deja como segunda barrera. */
    float c0 = u + u_giro, c1 = u - u_giro;
    if (c0 >  techo) c0 =  techo;
    if (c0 < -techo) c0 = -techo;
    if (c1 >  techo) c1 =  techo;
    if (c1 < -techo) c1 = -techo;
    MOT[0]->target = s0 * c0;
    MOT[1]->target = s1 * c1;

    /* 8. Lo que se cuenta (se suma al final de la pasada) */
    const bool sat = fabsf(u_pedida) >= EQ_SAT_FRAC * EQ_TECHO_V;   /* (fase 17) con la compensacion; sin O es u_avance */
    bool cruce = false;                     /* cruce por cero con histeresis de +-0,3 gr */
    if (err_gr > EQ_CRUCE_HIST_GR) {
        if (s_eq_cruce_lado < 0) cruce = true;
        s_eq_cruce_lado = 1;
    } else if (err_gr < -EQ_CRUCE_HIST_GR) {
        if (s_eq_cruce_lado > 0) cruce = true;
        s_eq_cruce_lado = -1;
    }
    p->hecha   = true;
    p->err_gr  = err_gr;
    p->gy      = f.gy;
    p->u       = u;
    p->ws      = w_s;
    p->techo   = techo;
    p->av_gr[0] = av[0];
    p->av_gr[1] = av[1];
    p->sat     = sat;
    p->cruce   = cruce;
    p->edad_us = edad;
    p->muestra_us = muestra;              /* (fase 15) */
    p->lat_us  = f.lat_us;
    p->x_cm    = x_cm;                    /* (fase 16) */
    p->xref_cm = g_pos_xref_cm;
    p->th0_tope = th0_tope;
    p->ucomp   = u_comp;                  /* (fase 17) */
    p->comp_activa = comp_on && lado != 0;
    p->comp_cambio = comp_cambio;
    p->psi     = psi;                     /* (fase 18) */
    p->ref     = ref;
    p->e_psi   = e_psi;
    p->gz      = f.gz;
    p->ug      = u_giro;
    p->g_tope  = g_tope;
    p->g_presu = g_presu;
    gir_pasada(ahora, e_psi, psi, err_gr, u, u_giro, sat, g_tope, g_presu, x_cm - g_pos_xref_cm);
    alt_seg_pasada(ahora, err_gr, f.pitch_gr, f.roll_gr, u, sat, x_cm - g_pos_xref_cm);   /* (fase 19) */

    /* (fase 15) Registro del pulso: t y err de cada pasada durante 4 s, el
     * |u| maximo y las pasadas en el techo. Al acabar, a la tarea de informe. */
    if (PUL.estado == 1) {
        const int64_t dtp = ahora - PUL.t0_us;
        if (PUL.n < EQ_PULSO_N) {
            PUL.t_us[PUL.n] = (uint32_t)dtp;
            PUL.err[PUL.n]  = err_gr;
            PUL.n++;
        }
        if (fabsf(u) > PUL.u_max) PUL.u_max = fabsf(u);
        if (fabsf(u) >= EQ_SAT_FRAC * EQ_TECHO_V) PUL.n_sat++;
        if (dtp >= (int64_t)EQ_PULSO_VENTANA_MS * 1000) {
            portENTER_CRITICAL(&mux_lazo);
            PUL.estado = 2;
            portEXIT_CRITICAL(&mux_lazo);
            avisar(AV_EQ_PULSO_FIN, -1, 0, 0.0f);
        }
    }

    /* ---- Cortes del equilibrio (26 par. 5). Cada uno llama a cortar(),
     * que cierra la sesion (EQ FIN con el motivo) y quita el par. ---- */
    if (fabsf(f.roll_gr) > EQ_ROLL_GR) { cortar(-1, CORTE_CAIDA_ROLL, f.roll_gr); return; }
    if (fabsf(err_gr) > EQ_CAIDA_GR) {
        if (g_eq_caida_desde_us == 0) g_eq_caida_desde_us = ahora;
        else if (ahora - g_eq_caida_desde_us >= (int64_t)EQ_CAIDA_MS * 1000) {
            cortar(-1, CORTE_CAIDA, err_gr);
            return;
        }
    } else {
        g_eq_caida_desde_us = 0;
    }
    if (sat) {
        if (g_eq_sat_desde_us == 0) g_eq_sat_desde_us = ahora;
        else if (ahora - g_eq_sat_desde_us >= (int64_t)EQ_SAT_MS * 1000) {
            cortar(-1, CORTE_SATURACION, (float)(ahora - g_eq_sat_desde_us) / 1000.0f);
            return;
        }
    } else {
        g_eq_sat_desde_us = 0;
    }
    /* (fase 20) En modo mando el robot rueda y gira a proposito: CORTE_RECORRIDO y
     * CORTE_GIRO saltarian (0,50 m; ~116 gr de giro). Los sustituyen
     * CORTE_SEGUIMIENTO (arriba) y CORTE_RUMBO (abajo, igual que siempre). */
    if (!g_md_modo) {
        for (int i = 0; i < 2; i++) {
            if (fabsf(av[i]) > EQ_RECORRIDO_GR) { cortar(i, CORTE_RECORRIDO, av[i]); return; }
        }
        if (fabsf(av[0] - av[1]) > EQ_DIFERENCIA_GR) { cortar(-1, CORTE_GIRO, av[0] - av[1]); return; }
    }
    /* (fase 18, cabecera R6) CORTE_RUMBO: con la sujecion encendida y la rampa
     * completa, el error de rumbo crece 30 gr por encima de su minimo desde el
     * ultimo cambio de referencia durante 200 ms. Un giro bueno solo baja el
     * error (y un sobrepaso del 10 % de 90 gr son 9 gr); un signo al reves o
     * algo que lo engancha de lado lo hace crecer. Con G apagada el minimo
     * sigue al error, para que al encenderla no salte. */
    {
        const float ae = fabsf(e_psi);
        if (!g_eq_giro_on || ae < s_giro_e_min) s_giro_e_min = ae;
        if (g_eq_giro_on && frac >= 1.0f && ae > s_giro_e_min + EQ_GIRO_CORTE_GR) {
            if (s_giro_corte_desde_us == 0) s_giro_corte_desde_us = ahora;
            else if (ahora - s_giro_corte_desde_us >= (int64_t)EQ_GIRO_CORTE_MS * 1000) {
                cortar(-1, CORTE_RUMBO, e_psi);
                return;
            }
        } else {
            s_giro_corte_desde_us = 0;
        }
    }
}

/* Tecla q, ENTRAR (dentro de aplicar_orden, en la tarea del lazo). Devuelve
 * 0 si entra o el motivo del rechazo (y en *valor, el numero que lo decide). */
static uint8_t eq_entrar(int est, float *valor)
{
    *valor = 0.0f;
    if (est != EST_LAZO) return EQRZ_NO_LAZO;
    if (g_ensayo)        return EQRZ_ENSAYO;
    if (g_bloqueo)       return EQRZ_BLOQUEO;
    if (ARR.activo)      return EQRZ_ARR;                /* (fase 17) */
    if (g_eq_signo[0] == 0 || g_eq_signo[1] == 0) return EQRZ_SIN_SIGNOS;
    for (int i = 0; i < 2; i++) {
        if ((int)MOT[i]->sensor_direction != g_eq_dir_r[i]) return EQRZ_SENTIDO;
    }
    if (!g_eq_th0_ok) return EQRZ_SIN_TH0;
    if (g_imu_hz_pedida != g_imu_hz_aplicada) return EQRZ_IMU_TASA;   /* (fase 15) */
    eq_imu_t f;
    eq_foto(&f);
    const int64_t ahora = esp_timer_get_time();
    if (!f.valida) return EQRZ_IMU;
    const uint32_t edad = eq_edad_us(&f, ahora);
    if (edad >= (uint32_t)EQ_IMU_EDAD_ENTRAR_MS * 1000u) { *valor = (float)edad / 1000.0f; return EQRZ_IMU_EDAD; }
    if (fabsf(f.pitch_gr - g_eq_th0_gr) >= EQ_ENTRAR_ERR_GR) { *valor = f.pitch_gr - g_eq_th0_gr; return EQRZ_ERR; }
    if (fabsf(f.roll_gr) >= EQ_ENTRAR_ROLL_GR) { *valor = f.roll_gr; return EQRZ_ROLL; }
    /* Patas enganchadas = el servo recibe pulsos (servo_est_t.activo, el
     * mismo campo que la linea "patas" imprime como "enganchada"). */
    if (!SERVO_EST[0].activo || !SERVO_EST[1].activo) return EQRZ_PATAS;
    if (ALR.activo) return EQRZ_ALT_RAMPA;               /* (fase 19) no se entra con las patas moviendose */

    /* ---- Entra ---- */
    /* (fase 19, cabecera A3) Kd en vigor: el de la tabla de la postura si la
     * tabla esta encendida y esa postura tiene Kd; si no, el de la escalera. */
    {
        const int p = g_alt_post;
        if (g_alt_tabla_modo != ALT_TABLA_OFF && p >= 0 && g_alt_kd_ok[p]) g_eq_kd_v = g_alt_kd[p];
        else                                                               g_eq_kd_v = EQ_KD[g_eq_kd_idx];
        ALS.estado = 0;
    }
    g_escalon = ESCALON_CONTINUO;                        /* el techo es 2,8 V; fuera el pico */
    g_pico_queda_s = 0;
    for (int i = 0; i < 2; i++) {
        BLDCMotor *m = MOT[i];
        fijar_uq_max(m, EQ_TECHO_V);                     /* voltage_limit = 2,8 V: segundo recorte, el de la libreria */
        m->target = 0.0f;                                /* 0 V antes de cambiar de modo: sin golpe */
        m->controller = MotionControlType::torque;       /* torque_controller sigue en voltage (ARMAR) */
        g_eq_pos0[i] = m->shaft_angle;
    }
    g_eq_caida_desde_us = 0;
    g_eq_sat_desde_us = 0;
    s_eq_cruce_lado = 0;
    /* (fase 16) x = 0 al entrar, y x_ref tambien (la fija la entrada). Si el
     * termino de posicion esta pedido (X), la primera pasada lo enciende con
     * theta0_base = el theta0 de ahora (y lo dice con la linea EQ pos). */
    g_pos_x_cm = 0.0f;
    g_pos_xref_cm = 0.0f;
    g_pos_on = 0;
    s_pos_int_gr = 0.0f;
    s_pos_i_ult_us = 0;
    s_pos_ref_visto = g_pos_ref_pide;
    s_pos_esc_visto = g_pos_esc_pide;
    /* (fase 17) anillo de dx/dt vacio, compensacion sin signo y pitch0 de G4
     * por tomar (lo toma la primera pasada) */
    s_f17_n = 0;
    s_f17_i = 0;
    s_f17_lado = 0;
    /* (fase 18) rumbo: la referencia es el rumbo de la primera pasada (desfase
     * 0), con la fuente elegida ahora; peticiones viejas, descartadas */
    s_giro_ini = false;
    s_giro_fuente = g_giro_fuente;
    s_giro_off = 0;
    g_giro_off_pedido = 0;
    s_giro_off_visto = g_giro_off_pide;
    s_giro_corte_desde_us = 0;
    s_giro_e_min = 0.0f;
    GIR.estado = 0;
    s_f17_pitch0_ok = false;
    /* (fase 20) referencias del mando a cero en cada entrada */
    g_md_v_ref = 0.0f;
    g_md_w_ref = 0.0f;
    s_md_psi_gr = 0.0f;
    s_md_epsi_prev = 0.0f;
    s_md_ult_us = 0;
    s_md_seg_desde_us = 0;
    portENTER_CRITICAL(&mux_lazo);
    memset(&EQV, 0, sizeof(EQV));
    memset(&EQS, 0, sizeof(EQS));
    portEXIT_CRITICAL(&mux_lazo);
    g_eq_t0_us = ahora;
    s_eq_sesion = true;
    g_eq = 1;
    avisar(AV_EQ_ENTRA, -1, 0, 0.0f);
    return 0;
}

/* Tecla r: lo que queda tras pulsarla. Corre en la tarea del lazo, en ARMADO,
 * justo despues de la lectura de los encoders de cada 10 pasadas. Pasados
 * 3 s compara cuanto ha girado cada rueda. El giro se expresa en el sentido
 * del EJE DEL MOTOR (el de shaft_angle y el de target), que es el sentido del
 * encoder por el sentido calibrado de la NVS: es el mismo que usara 'g'. */
static void eq_r_revisar(int64_t ahora)
{
    if (!EQR.activo || (ahora - EQR.t0_us) < (int64_t)EQ_RUEDAS_MS * 1000) return;
    EQR.activo = 0;
    for (int i = 0; i < 2; i++) {
        EQR.d_gr[i] = (float)EQR.dir[i] * (ENC[i]->getAngle() - EQR.a0[i]) * RAD_A_GRADOS;
    }
    const float a1 = fabsf(EQR.d_gr[0]), a2 = fabsf(EQR.d_gr[1]);
    EQR.cociente = (a2 > 0.0f) ? a1 / a2 : 0.0f;
    EQR.ok = 0;
    if (a1 < EQ_RUEDAS_MIN_GR || a2 < EQ_RUEDAS_MIN_GR) {
        EQR.motivo = "alguna rueda ha girado menos de 60 gr: rueda el robot unos 10 cm hacia delante dentro de los 3 s";
    } else if ((EQR.d_gr[0] > 0.0f) == (EQR.d_gr[1] > 0.0f)) {
        EQR.motivo = "mismo signo: contradice el espejo. PARA EL BANCO y trae el log";
    } else if (EQR.cociente < EQ_RUEDAS_COC_MIN || EQR.cociente > EQ_RUEDAS_COC_MAX) {
        EQR.motivo = "las dos ruedas no han girado lo mismo (|d1|/|d2| fuera de 0,8-1,25): ha patinado o girado; repite r en linea recta";
    } else {
        EQR.ok = 1;
        EQR.motivo = "ACEPTADO";
        for (int i = 0; i < 2; i++) {
            g_eq_signo[i] = (EQR.d_gr[i] > 0.0f) ? 1 : -1;
            g_eq_dir_r[i] = EQR.dir[i];
        }
    }
    avisar(AV_EQ_R_FIN, -1, (uint8_t)EQR.ok, 0.0f);
}

/* Tecla e: cada pasada (ARMADO o LAZO) mira si la foto de la IMU trae un
 * informe NUEVO y lo suma; pasado 1 s decide. Las sumas van respecto a la
 * primera muestra para no perder precision en float. */
static void eq_e_muestrear(int64_t ahora)
{
    if (!EQE.activo) return;
    eq_imu_t f;
    eq_foto(&f);
    if (f.valida && f.t_rv_us != EQE.ult_t_rv) {
        EQE.ult_t_rv = f.t_rv_us;
        if (EQE.n == 0) EQE.ref = f.pitch_gr;
        const float d = f.pitch_gr - EQE.ref;
        EQE.s  += d;
        EQE.s2 += d * d;
        EQE.n++;
    }
    /* (fase 19) en equilibrio, tambien el theta0 en vigor (base + termino de
     * posicion) y el roll de cada pasada */
    if (EQE.en_eq && f.valida) {
        EQE.th0_s  += g_eq_th0_gr;
        EQE.roll_s += f.roll_gr;
        EQE.n_lazo++;
    }
    if ((ahora - EQE.t0_us) < (int64_t)EQ_TH0_MS * 1000) return;
    EQE.activo = 0;
    EQE.ok = 0;
    if (EQE.n < 2) {
        EQE.media = 0.0f;
        EQE.desv = 0.0f;
        EQE.motivo = "la IMU no ha dado informes en 1 s";
    } else if (EQE.en_eq) {
        /* (fase 19, cabecera A3) toma en equilibrio: NO cambia theta0, lo apunta
         * en la tabla de la postura (media de las tomas de este arranque) */
        const float m = EQE.s / (float)EQE.n;
        float var = EQE.s2 / (float)EQE.n - m * m;
        if (var < 0.0f) var = 0.0f;
        EQE.media = EQE.ref + m;
        EQE.desv  = sqrtf(var);
        const float nl = EQE.n_lazo ? (float)EQE.n_lazo : 1.0f;
        EQE.th0_media  = EQE.th0_s / nl;
        EQE.roll_media = EQE.roll_s / nl;
        const int p = EQE.post;
        if (!(s_eq_sesion && g_eq))                  EQE.motivo = "el equilibrio se ha cerrado durante la toma";
        else if (p < 0 || g_alt_post != p)           EQE.motivo = "las patas han cambiado de postura durante la toma";
        else if (fabsf(EQE.media) > EQ_TH0_MAX_GR)   EQE.motivo = "|pitch medio| mayor de 15 gr: no estaba equilibrando quieto";
        else if (EQE.desv > ALT_E_DESV_MAX_GR)       EQE.motivo = "desviacion mayor de 1 gr: el robot se movia; repite e con el robot quieto";
        else {
            const int n = g_alt_th0_n[p];
            g_alt_th0[p] = (g_alt_th0[p] * (float)n + EQE.media) / (float)(n + 1);
            g_alt_th0_n[p] = n + 1;
            EQE.ok = 1;
            EQE.motivo = "ACEPTADO";
        }
        EQE.tabla_media = g_alt_th0[p >= 0 ? p : 0];
        EQE.tabla_n = (p >= 0) ? g_alt_th0_n[p] : 0;
    } else {
        const float m = EQE.s / (float)EQE.n;
        float var = EQE.s2 / (float)EQE.n - m * m;
        if (var < 0.0f) var = 0.0f;
        EQE.media = EQE.ref + m;
        EQE.desv  = sqrtf(var);
        if (fabsf(EQE.media) > EQ_TH0_MAX_GR)        EQE.motivo = "|theta0| mayor de 15 gr: no estaba en el punto de equilibrio";
        else if (EQE.desv > EQ_TH0_DESV_MAX_GR)      EQE.motivo = "desviacion mayor de 0,5 gr: no estaba quieto";
        else {
            EQE.ok = 1;
            EQE.motivo = "ACEPTADO";
            g_eq_th0_gr = EQE.media;
            g_eq_th0_ref = EQE.media;
            g_eq_th0_ok = true;
        }
    }
    avisar(AV_EQ_E_FIN, -1, (uint8_t)EQE.ok, 0.0f);
}

/* Arranque de produccion: initFOC(cero, sentido) con lo medido en la fase 10.
 * NO se busca el sentido ni el cero: la libreria imprime "Skip" y no mueve el
 * motor. init() SI habilita el driver (trampa a), por eso se llama aqui y no
 * al armar. */
static void arrancar_produccion(void)
{
    g_estado = EST_ARRANCANDO;
    /* Testigo del apagado: se escribe AHORA, con los motores todavia
     * deshabilitados (init() los habilita mas abajo). */
    nvs_marcha(1);
    for (int i = 0; i < 2; i++) {
        BLDCMotor *m = MOT[i];
        fijar_uq_max(m, UQ_ESCALON[ESCALON_ARRANQUE]);   /* antes de init() (trampa c) */
        m->voltage_sensor_align = V_ALINEACION;

        const int64_t t0 = esp_timer_get_time();
        m->init();                                       /* 1 s de esperas + habilita el driver */
        const int64_t t1 = esp_timer_get_time();
        /* LO LEIDO DE LA NVS, no una constante (criterio 5 de la fase 12) */
        const int ok = m->initFOC(g_prod_nvs.cero[i], (Direction)g_prod_nvs.sentido[i]);
        const int64_t t2 = esp_timer_get_time();

        PROD[i].hecha     = ok ? 1 : -1;
        PROD[i].ms_init   = (int)((t1 - t0) / 1000);
        PROD[i].ms_initfoc = (int)((t2 - t1) / 1000);
        PROD[i].sentido   = m->sensor_direction;
        PROD[i].cero      = m->zero_electric_angle;
    }
    if (PROD[0].hecha == 1 && PROD[1].hecha == 1) {
        /* Objetivo = donde esta cada eje AHORA (sin salto) y los dos habilitados */
        for (int i = 0; i < 2; i++) {
            ENC[i]->update();
            g_base[i] = MOT[i]->shaftAngle();
            MOT[i]->target = g_base[i];
            MOT[i]->PID_velocity.reset();
            MOT[i]->P_angle.reset();
            ENC[i]->seguidos = 0;
            MOT[i]->enable();                            /* EN arriba, PWM a 0 */
        }
        g_escalon = ESCALON_ARRANQUE;
        g_obj_20 = 0;
        g_vel_alta_ms[0] = g_vel_alta_ms[1] = 0;
        g_estado = EST_LAZO;
        avisar(AV_LAZO, -1, 0, 0.0f);
    } else {
        parar_todo();
        g_estado = EST_ARMADO;
        avisar(AV_ARRANQUE_FIN, -1, (uint8_t)((PROD[0].hecha != 1) | ((PROD[1].hecha != 1) << 1)), 0.0f);
    }
}

/* (robot) R3: la busqueda de initFOC() de la fase 10 (programa 3c33d48,
 * calibrar()), en el robot. El motor se mueve SOLO: una vuelta electrica
 * adelante y otra atras (~1/11 de vuelta de eje, ~33 grados) y 700 ms quieto
 * en el cero (BLDCMotor.cpp, alignSensor). Con las RUEDAS EN EL AIRE. Deja el
 * motor deshabilitado y lo medido en CAL[m]; NO graba nada (eso es 'k'). */
static void calibrar(int m)
{
    BLDCMotor *mot = MOT[m];
    MOT[1 - m]->disable();                 /* el otro, seguro que sin par */

    /* Olvidar el sentido y el cero que hubiera: con los dos puestos,
     * alignSensor() se salta las dos busquedas. Asi cada 'c' es una medida
     * nueva e independiente. */
    mot->sensor_direction     = (int)NOT_SET;
    mot->zero_electric_angle  = NOT_SET;
    mot->voltage_sensor_align = V_ALINEACION_CAL;        /* 2,8 V en el robot (ver la definicion) */
    fijar_uq_max(mot, UQ_ESCALON[ESCALON_ARRANQUE]);

    g_estado = EST_CALIBRANDO;
    consola.pp_fallo = false;
    mot->init();                                         /* habilita el driver (trampa a) */
    const int64_t t1 = esp_timer_get_time();
    const int ok = mot->initFOC();                       /* SIN argumentos: busca sentido y cero */
    const int64_t t2 = esp_timer_get_time();
    mot->disable();                                      /* sin par hasta 'g' */
    fijar_uq_max(mot, UQ_ESCALON[ESCALON_ARRANQUE]);

    /* -1 = initFOC() devolvio 0; -2 = devolvio 1 pero la comprobacion de
     * pares de polos fallo (el encoder no vio girar el eje lo que tocaba):
     * en los dos casos la calibracion NO vale y 'k' se niega a grabarla. */
    CAL[m].hecha   = !ok ? -1 : (consola.pp_fallo ? -2 : 1);
    CAL[m].sentido = mot->sensor_direction;
    CAL[m].cero    = mot->zero_electric_angle;
    CAL[m].ms      = (int)((t2 - t1) / 1000);
    CAL[m].veces   = CAL[m].veces + 1;
    g_estado = EST_ARMADO;
    avisar(AV_CAL_FIN, m, (uint8_t)(CAL[m].hecha == 1 ? 1 : (CAL[m].hecha == -2 ? 2 : 0)), 0.0f);
}

/* (robot) Prueba de linealidad del encoder del motor m (ver LIN_TRAMOS). Lazo
 * ABIERTO: el campo gira despacio con la tension de alineacion de la
 * calibracion (2,8 V = techo continuo) y el rotor lo sigue; no usa el cero ni
 * el sentido calibrados. Mueve la rueda UNA VUELTA ENTERA: ruedas en el aire. */
static void linealidad(int m)
{
    BLDCMotor *mot = MOT[m];
    MOT[1 - m]->disable();
    g_estado = EST_CALIBRANDO;
    mot->init();                                         /* habilita el driver */
    /* El campo quieto en 3pi/2 medio segundo: el rotor se coloca */
    for (int k = 0; k < 125; k++) { mot->setPhaseVoltage(V_ALINEACION_CAL, 0, _3PI_2); vTaskDelay(pdMS_TO_TICKS(LIN_PASO_MS)); }
    ENC[m]->update();
    float prev = ENC[m]->getAngle();
    for (int t = 0; t < LIN_TRAMOS; t++) {
        for (int k = 1; k <= LIN_PASOS_TRAMO; k++) {
            const float ang = _3PI_2 + _2PI * ((float)k / (float)LIN_PASOS_TRAMO);
            mot->setPhaseVoltage(V_ALINEACION_CAL, 0, ang);
            vTaskDelay(pdMS_TO_TICKS(LIN_PASO_MS));
        }
        vTaskDelay(pdMS_TO_TICKS(100));                  /* que se asiente antes de leer */
        ENC[m]->update();
        const float a = ENC[m]->getAngle();
        LIN[m][t] = (a - prev) * RAD_A_GRADOS;
        prev = a;
    }
    mot->setPhaseVoltage(0, 0, _3PI_2);
    mot->disable();
    LIN_OK[m] = 1;
    g_estado = EST_ARMADO;
    avisar(AV_LIN_FIN, m, 0, 0.0f);
}

/* (robot) Medida de la tabla de correccion del encoder del motor m ('l').
 * Lazo ABIERTO a V_ALINEACION_CAL: el campo da una vuelta de eje entera hacia
 * delante y otra hacia atras, despacio. En cada paso se compara el angulo
 * crudo del encoder con el que manda el campo (angulo electrico / 11). El
 * rotor va algo retrasado respecto al campo por el rozamiento, pero el retraso
 * cambia de signo al volver: promediando ida y vuelta se cancela y queda solo
 * el error del encoder. Se agrupa en LUT_N trozos del angulo CRUDO y se quita
 * la media (el desfase constante lo absorbe la calibracion 'c').
 * Mueve la rueda DOS VUELTAS (ida y vuelta): ruedas en el aire. */
#define LUTM_PASOS        1100          /* pasos por vuelta de eje (100 por vuelta electrica) */
#define LUTM_PASO_MS      5
static float LUTM_MAX[2] = { 0, 0 };    /* error maximo medido (rad) */
static int   LUTM_VACIOS[2] = { 0, 0 }; /* trozos sin muestras (tendria que ser 0) */
static float LUTM_VUELTA[2] = { 0, 0 }; /* recorrido del encoder en la ida (rad) */

static void medir_tabla(int m)
{
    static float suma[2][LUT_N];         /* [0] ida, [1] vuelta */
    static int   cnt[2][LUT_N];
    memset(suma, 0, sizeof(suma));
    memset(cnt, 0, sizeof(cnt));
    BLDCMotor *mot = MOT[m];
    const float dos_pi = 2.0f * (float)M_PI;

    MOT[1 - m]->disable();
    g_estado = EST_CALIBRANDO;
    g_lut_crudo = true;                  /* se mide SIN la tabla vieja */
    mot->init();
    for (int k = 0; k < 150; k++) { mot->setPhaseVoltage(V_ALINEACION_CAL, 0, 0.0f); vTaskDelay(pdMS_TO_TICKS(LUTM_PASO_MS)); }
    ENC[m]->update();
    const float a0 = ENC[m]->getAngle();

    /* Ida: sirve tambien para saber hacia donde ve el encoder girar el campo */
    float s = 0.0f;
    for (int dir = 0; dir < 2; dir++) {
        for (int k = 1; k <= LUTM_PASOS; k++) {
            const int   n  = (dir == 0) ? k : (LUTM_PASOS - k);
            const float th = dos_pi * (float)PARES_POLOS * (float)n / (float)LUTM_PASOS;  /* electrico */
            mot->setPhaseVoltage(V_ALINEACION_CAL, 0, th);
            vTaskDelay(pdMS_TO_TICKS(LUTM_PASO_MS));
            ENC[m]->update();
            const float a = ENC[m]->getAngle();
            if (dir == 0 && k == LUTM_PASOS) { LUTM_VUELTA[m] = a - a0; s = (a - a0) >= 0 ? 1.0f : -1.0f; }
            if (dir == 0 && k < 50) continue;            /* arranque de la ida: aun asentandose */
            /* error = medido - mandado (con el signo de la ida, que se usa en las dos) */
            const float sg = (dir == 0) ? ((a - a0) >= 0 ? 1.0f : -1.0f) : s;
            const float e  = (a - a0) - sg * dos_pi * (float)n / (float)LUTM_PASOS;
            float w = fmodf(a, dos_pi);
            if (w < 0) w += dos_pi;
            int b = (int)(w / dos_pi * (float)LUT_N);
            if (b >= LUT_N) b = LUT_N - 1;
            suma[dir][b] += e;
            cnt[dir][b]++;
        }
    }
    mot->setPhaseVoltage(0, 0, 0);
    mot->disable();
    g_lut_crudo = false;

    /* Promedio de ida y vuelta por trozo y quitar la media */
    float tab[LUT_N];
    float media = 0.0f;
    int vacios = 0, llenos = 0;
    for (int b = 0; b < LUT_N; b++) {
        if (cnt[0][b] && cnt[1][b]) {
            tab[b] = 0.5f * (suma[0][b] / cnt[0][b] + suma[1][b] / cnt[1][b]);
            media += tab[b]; llenos++;
        } else { tab[b] = NAN; vacios++; }
    }
    LUTM_VACIOS[m] = vacios;
    if (llenos == 0 || vacios > 4) {      /* no se ha movido o no ha dado la vuelta: no vale */
        g_estado = EST_ARMADO;
        avisar(AV_TABLA_FIN, m, 0, 0.0f);
        return;
    }
    media /= (float)llenos;
    float mx = 0.0f;
    for (int b = 0; b < LUT_N; b++) {
        if (isnan(tab[b])) {             /* hueco suelto: media de los vecinos llenos */
            float v = 0.0f; int c = 0;
            for (int d = 1; d < LUT_N && c == 0; d++) {
                const float p1 = tab[(b + d) % LUT_N], p2 = tab[(b - d + LUT_N) % LUT_N];
                if (!isnan(p1)) { v += p1; c++; }
                if (!isnan(p2)) { v += p2; c++; }
            }
            tab[b] = v / (float)c;
        }
    }
    for (int b = 0; b < LUT_N; b++) {
        g_lut[m][b] = tab[b] - media;
        if (fabsf(g_lut[m][b]) > mx) mx = fabsf(g_lut[m][b]);
    }
    LUTM_MAX[m] = mx;
    g_lut_on[m] = true;                  /* activa en RAM ya: 'x' y 'c' la usan; 'L' la graba */
    g_estado = EST_ARMADO;
    avisar(AV_TABLA_FIN, m, 1, 0.0f);
}

static esp_err_t grabar_tablas(void)
{
    nvs_handle_t h;
    esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
    if (r != ESP_OK) return r;
    r = nvs_set_blob(h, "lut1", g_lut[0], sizeof(g_lut[0]));
    if (r == ESP_OK) r = nvs_set_blob(h, "lut2", g_lut[1], sizeof(g_lut[1]));
    if (r == ESP_OK) r = nvs_commit(h);
    nvs_close(h);
    return r;
}

static void aplicar_orden(orden_t o, int64_t *t_pico_us)
{
    const int est = g_estado;

    /* (fase 14) En equilibrio solo se aceptan ESPACIO, q y las ganancias (y
     * lo que no toca los motores: z). Todo lo que mueve los motores por otro
     * camino, cambia el techo, el periodo o la P, escribe la flash o mueve las
     * patas se rechaza. '-' tambien: bajaria voltage_limit a 2,0 V por debajo
     * del techo de 2,8 V de la ley y la saturacion saldria mal contada. */
    if (s_eq_sesion) {
        switch (o) {
        case ORD_SUBIR: case ORD_BAJAR: case ORD_OBJ: case ORD_ENSAYO:
        case ORD_BLOQUEO1: case ORD_BLOQUEO2: case ORD_PERIODO: case ORD_P_BAJA: case ORD_P_SUBE:
        case ORD_ARR:                                    /* (fase 17) */
        case ORD_CALIBRAR: case ORD_LINEALIDAD: case ORD_MEDIR_TABLA: case ORD_GRABAR_TABLA:
        case ORD_GRABAR_NVS: case ORD_BORRAR_NVS: case ORD_GRABAR_CAL:
        case ORD_SERVO_ENGANCHAR: case ORD_SERVO_LENTO: case ORD_SERVO_RAPIDO:
            avisar(AV_RECHAZO, -1, RZ_EQ, 0);
            return;
        case ORD_EQ_SIGNOS:
            avisar(AV_EQ_RECHAZO, 'r', EQRZ_R_ESTADO, 0);
            return;
        default:
            break;
        }
    }
    /* (fase 14) Mientras dura la medida r (3 s, el alumno rodando el robot)
     * no se arranca ni se mueve ningun motor. */
    if (EQR.activo && (o == ORD_ARRANCAR || o == ORD_CALIBRAR || o == ORD_LINEALIDAD || o == ORD_MEDIR_TABLA)) {
        avisar(AV_RECHAZO, -1, RZ_R_EN_MARCHA, 0);
        return;
    }
    /* (fase 17) Con el ensayo de arranque en marcha solo vale ESPACIO (y el
     * vigilante, que no toca los motores): cualquier otra orden cambiaria el
     * target o el modo de un motor que esta en modo par. */
    if (ARR.activo && o != ORD_PARAR && o != ORD_VIGILANTE) {
        avisar(AV_RECHAZO, -1, RZ_ARR, 0);
        return;
    }

    switch (o) {
    case ORD_EQ_SIGNOS:
        /* (fase 14) Tecla r: signo "adelante" de cada rueda, con los motores
         * SIN FUERZA (ARMADO). Fuera del lazo los encoders se leen cada 10
         * pasadas; aqui se toma el angulo de partida y eq_r_revisar() cierra
         * la medida a los 3 s. */
        if (est != EST_ARMADO) { avisar(AV_EQ_RECHAZO, 'r', EQRZ_R_ESTADO, 0); break; }
        if (EQR.activo)        { avisar(AV_EQ_RECHAZO, 'r', EQRZ_R_YA, 0); break; }
        if (!g_prod_ok)        { avisar(AV_EQ_RECHAZO, 'r', EQRZ_R_SIN_NVS, 0); break; }
        /* (commit 2) r ya NO borra los signos al empezar: si sale rechazada se
         * quedan los que habia (los medidos de EQ_SIGNO_INICIAL o los de la
         * ultima r aceptada); solo una r aceptada los sustituye. */
        for (int i = 0; i < 2; i++) {
            ENC[i]->update();
            EQR.a0[i]  = ENC[i]->getAngle();
            EQR.dir[i] = (int)g_prod_nvs.sentido[i];
        }
        EQR.t0_us  = esp_timer_get_time();
        EQR.activo = 1;
        avisar(AV_EQ_R_INICIO, -1, 0, 0.0f);
        break;

    case ORD_EQ_TH0: {
        /* (fase 19, cabecera A3) EN EQUILIBRIO, la e MIDE el theta0 de la postura
         * (media del pitch 1 s) y lo apunta en la tabla; no cambia nada */
        if (s_eq_sesion) {
            if (!g_eq)                                 { avisar(AV_EQ_RECHAZO, 'e', EQRZ_E_ESTADO, 0); break; }
            if (EQE.activo)                            { avisar(AV_EQ_RECHAZO, 'e', EQRZ_E_YA, 0); break; }
            if (ALR.activo)                            { avisar(AV_EQ_RECHAZO, 'e', EQRZ_ALT_RAMPA, 0); break; }
            if (ALS.estado == 1 || ALS.estado == 2)    { avisar(AV_EQ_RECHAZO, 'e', EQRZ_ALT_SEG, 0); break; }
            if (g_alt_post < 0)                        { avisar(AV_EQ_RECHAZO, 'e', EQRZ_ALT_POSTURA, 0); break; }
            eq_imu_t f;
            eq_foto(&f);
            memset(&EQE, 0, sizeof(EQE));
            EQE.en_eq    = 1;
            EQE.post     = g_alt_post;
            EQE.ult_t_rv = f.t_rv_us;
            EQE.t0_us    = esp_timer_get_time();
            EQE.activo   = 1;
            g_alt_e_post = EQE.post;
            avisar(AV_EQ_E_INICIO, -1, 1, 0.0f);
            break;
        }
        /* (fase 14) Tecla e: theta0 = media del pitch durante 1 s */
        if (est != EST_ARMADO && est != EST_LAZO) { avisar(AV_EQ_RECHAZO, 'e', EQRZ_E_ESTADO, 0); break; }
        if (EQE.activo)                            { avisar(AV_EQ_RECHAZO, 'e', EQRZ_E_YA, 0); break; }
        eq_imu_t f;
        eq_foto(&f);
        g_eq_th0_ok = false;                             /* una e nueva invalida la anterior */
        memset(&EQE, 0, sizeof(EQE));
        EQE.ult_t_rv = f.t_rv_us;                        /* solo cuentan los informes que lleguen DESPUES */
        EQE.t0_us    = esp_timer_get_time();
        EQE.activo   = 1;
        avisar(AV_EQ_E_INICIO, -1, 0, 0.0f);
        break;
    }

    case ORD_EQ_Q: {
        /* (fase 14) Tecla q: con la sesion abierta, SALIR (modo angulo
         * sujetando donde esta); si no, intentar ENTRAR. */
        if (s_eq_sesion) { eq_cerrar(EQM_TECLA_Q); break; }
        float valor = 0.0f;
        const uint8_t rz = eq_entrar(est, &valor);
        if (rz != 0) avisar(AV_EQ_RECHAZO, 'q', rz, valor);
        break;
    }

    case ORD_EQ_PULSO: {
        /* (fase 15) Tecla T: dispara un pulso de par si hay equilibrio, han
         * pasado 2 s desde la entrada, no hay otro registro abierto y el
         * robot esta quieto (|err| < 1 gr). La amplitud es la de la tecla U
         * en este momento; las ganancias y la tasa de la IMU se apuntan. */
        if (!s_eq_sesion || !g_eq) { avisar(AV_EQ_RECHAZO, 'T', EQRZ_T_NO_EQ, 0); break; }
        if (PUL.estado != 0)       { avisar(AV_EQ_RECHAZO, 'T', EQRZ_T_YA, 0); break; }
        const int64_t ahora = esp_timer_get_time();
        const float desde_s = (float)(ahora - g_eq_t0_us) / 1e6f;
        if (desde_s < (float)EQ_PULSO_ESPERA_MS / 1000.0f) { avisar(AV_EQ_RECHAZO, 'T', EQRZ_T_ESPERA, desde_s); break; }
        eq_imu_t f;
        eq_foto(&f);
        const float err = f.pitch_gr - g_eq_th0_gr;
        if (fabsf(err) >= EQ_PULSO_ERR_INI_GR) { avisar(AV_EQ_RECHAZO, 'T', EQRZ_T_ERR, err); break; }
        PUL.k++;
        PUL.amp = EQ_PULSO_V[g_pulso_idx];
        PUL.t_entrada_s = desde_s;
        PUL.n = 0;
        PUL.u_max = 0.0f;
        PUL.n_sat = 0;
        PUL.th0_ini = g_eq_th0_gr;
        PUL.interrumpido = false;
        PUL.motivo_fin = 0;
        PUL.kp = EQ_KP[g_eq_kp_idx];
        PUL.kd = g_eq_kd_v;
        PUL.kv = EQ_KV[g_eq_kv_idx];
        PUL.trim = EQ_TRIM[g_eq_trim_idx];
        PUL.imu_hz = IMU_HZ_ESC[g_imu_hz_aplicada];
        PUL.t0_us = ahora;
        portENTER_CRITICAL(&mux_lazo);
        PUL.estado = 1;                                  /* desde la pasada siguiente, la ley lo suma */
        portEXIT_CRITICAL(&mux_lazo);
        avisar(AV_EQ_PULSO_INI, -1, 0, desde_s);
        /* (fase 16) y el seguimiento de la posicion durante 10 s, respecto a
         * la x_ref en vigor (si no hay otro abierto: un escalon a medias
         * manda, y la linea EQ T sale igual) */
        if (SEG.estado == 0) seg_empezar(1, PUL.k, ahora, g_pos_x_cm, g_pos_xref_cm);
        break;
    }

    case ORD_EQ_KP_SUBE: case ORD_EQ_KP_BAJA:
    case ORD_EQ_KD_SUBE: case ORD_EQ_KD_BAJA:
    case ORD_EQ_KV_SUBE: case ORD_EQ_KV_BAJA: {
        /* (fase 14) Un escalon por pulsacion, tambien en marcha. En los topes
         * no hace nada. */
        volatile int *idx;
        int n;
        const bool sube = (o == ORD_EQ_KP_SUBE || o == ORD_EQ_KD_SUBE || o == ORD_EQ_KV_SUBE);
        if (o == ORD_EQ_KD_SUBE || o == ORD_EQ_KD_BAJA) {
            /* (fase 19, cabecera A3) el Kd en vigor puede no ser un escalon (el
             * de la tabla de una postura): d va al escalon de la escalera justo
             * por encima, D al de justo por debajo. Con las patas quietas en una
             * postura (dentro o fuera del equilibrio), el nuevo Kd queda apuntado
             * en la tabla de esa postura: es el que usara al entrar o al llegar. */
            const float kv_ahora = g_eq_kd_v;
            int k = -1;
            if (sube) { for (int j = 0; j < EQ_N_KD; j++)      if (EQ_KD[j] > kv_ahora + 1e-3f) { k = j; break; } }
            else      { for (int j = EQ_N_KD - 1; j >= 0; j--) if (EQ_KD[j] < kv_ahora - 1e-3f) { k = j; break; } }
            if (k < 0) break;
            g_eq_kd_idx = k;
            g_eq_kd_v = EQ_KD[k];
            const int p = g_alt_post;
            if (p >= 0 && !ALR.activo) {
                g_alt_kd[p] = EQ_KD[k];
                g_alt_kd_ok[p] = 1;
                g_alt_kd_mano[p] = 1;
            }
            avisar(AV_EQ_GANANCIAS, -1, 0, 0.0f);
            break;
        }
        if (o == ORD_EQ_KP_SUBE || o == ORD_EQ_KP_BAJA) { idx = &g_eq_kp_idx; n = EQ_N_KP; }
        else                                            { idx = &g_eq_kv_idx; n = EQ_N_KV; }
        const int k = *idx + (sube ? 1 : -1);
        if (k < 0 || k >= n) break;
        *idx = k;
        avisar(AV_EQ_GANANCIAS, -1, 0, 0.0f);
        break;
    }

    case ORD_MEDIR_TABLA:
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        if (est != EST_ARMADO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); break; }
        avisar(AV_TABLA_AVISO, -1, 0, (float)ESPERA_CAL_MS);
        vTaskDelay(pdMS_TO_TICKS(ESPERA_CAL_MS));
        nvs_marcha(1);
        medir_tabla(0);
        medir_tabla(1);
        nvs_marcha(0);
        break;

    case ORD_GRABAR_TABLA: {
        if (est == EST_LAZO || est == EST_ARRANCANDO || est == EST_CALIBRANDO) {
            avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); break;
        }
        if (!g_lut_on[0] || !g_lut_on[1]) { avisar(AV_TABLA_NVS, -1, 0, 0); break; }
        const esp_err_t r = grabar_tablas();
        avisar(AV_TABLA_NVS, -1, (uint8_t)(r == ESP_OK ? 1 : 2), (float)r);
        break;
    }

    case ORD_LINEALIDAD:
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        if (est != EST_ARMADO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); break; }
        avisar(AV_LIN_AVISO, -1, 0, (float)ESPERA_CAL_MS);
        vTaskDelay(pdMS_TO_TICKS(ESPERA_CAL_MS));
        nvs_marcha(1);
        linealidad(0);
        linealidad(1);
        nvs_marcha(0);
        break;

    case ORD_CALIBRAR:
        /* (robot) R3: solo armado y con los motores parados */
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        if (est != EST_ARMADO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); break; }
        avisar(AV_CAL_AVISO, -1, 0, (float)ESPERA_CAL_MS);
        vTaskDelay(pdMS_TO_TICKS(ESPERA_CAL_MS));        /* manos fuera (orden larga: no entra en el desglose) */
        nvs_marcha(1);                                   /* testigo: motores a punto de habilitarse */
        calibrar(0);
        calibrar(1);
        nvs_marcha(0);                                   /* los dos ya deshabilitados */
        break;

    case ORD_GRABAR_CAL: {
        /* (robot) R3: graba LO MEDIDO por la ultima 'c' de cada motor, solo si
         * las dos salieron bien, y con los motores deshabilitados (flash). */
        if (est == EST_LAZO || est == EST_ARRANCANDO || est == EST_CALIBRANDO) {
            avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); break;
        }
        if (CAL[0].hecha != 1 || CAL[1].hecha != 1) { avisar(AV_RECHAZO, -1, RZ_SIN_CAL, 0); break; }
        const float  cero[2]    = { CAL[0].cero, CAL[1].cero };
        const int8_t sentido[2] = { (int8_t)CAL[0].sentido, (int8_t)CAL[1].sentido };
        const esp_err_t r = grabar_nvs_valores(cero, sentido);
        avisar(AV_NVS, -1, (uint8_t)(r == ESP_OK ? NVS_GRABADO : NVS_GRABADO_FALLO), (float)r);
        break;
    }
    case ORD_ARMAR: {
        if (est != EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_YA_ARMADO, 0); break; }
        uint8_t fallos = 0;
        for (int i = 0; i < 2; i++) {
            /* 1) latch de salida de EN a 0 ANTES de que el pin sea salida. */
            gpio_set_level((gpio_num_t)FOC[i].en, 0);
            DRV[i]->voltage_power_supply = V_ALIM_DECLARADA;
            DRV[i]->voltage_limit        = V_LIMITE_DRIVER;
            /* 2) MCPWM en su grupo (cada motor un grupo: la S3 tiene dos). */
            if (DRV[i]->init(FOC[i].grupo_mcpwm) != 1 || !DRV[i]->initialized) {
                fallos |= (uint8_t)(1u << i);
            }
            /* 3) deshabilitado: PWM a 0 y EN a 0. */
            DRV[i]->disable();
            BLDCMotor *m = MOT[i];
            m->linkDriver(DRV[i]);
            m->linkSensor(ENC[i]);                       /* ENC1 -> motor 1, ENC2 -> motor 2 */
            m->controller        = MotionControlType::angle;
            m->torque_controller = TorqueControlType::voltage;   /* sin sensor de corriente */
            m->foc_modulation    = FOCModulationType::SinePWM;   /* la validada en la fase 9 */
            m->PID_velocity.P    = P_VEL_ESCALON[g_p_idx];   /* 0,15 al encender */
            m->PID_velocity.I    = I_VEL;
            m->PID_velocity.D    = 0.0f;
            m->LPF_velocity.Tf   = TF_VEL_S;
            m->P_angle.P         = P_ANG;
            m->P_angle.D         = D_ANG;
            m->velocity_limit    = VEL_LIMITE_RAD_S;
            m->voltage_sensor_align = V_ALINEACION;
            fijar_uq_max(m, UQ_ESCALON[ESCALON_ARRANQUE]);
            m->useMonitoring(consola);   /* solo para los mensajes "MOT: ..." */
        }
        if (fallos == 0) {
            g_estado = EST_ARMADO;
            avisar(AV_ARMADO, -1, 0, 0);
        } else {
            avisar(AV_ARMADO_FALLO, -1, fallos, 0);
        }
        break;
    }

    case ORD_ARRANCAR:
        if (est == EST_REPOSO)  { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        if (est != EST_ARMADO)  { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); break; }
        if (!g_prod_ok)         { avisar(AV_RECHAZO, -1, RZ_SIN_NVS, 0); break; }
        avisar(AV_ARRANCANDO, -1, 0, 0);
        arrancar_produccion();
        break;

    case ORD_OBJ:
        if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); break; }
        if (g_ensayo)        { avisar(AV_RECHAZO, -1, RZ_ENSAYO, 0); break; }
        if (g_bloqueo)       { avisar(AV_RECHAZO, -1, RZ_BLOQUEO, 0); break; }
        g_obj_20 = !g_obj_20;
        for (int i = 0; i < 2; i++) {
            MOT[i]->target = g_base[i] + (g_obj_20 ? OBJ_AMPLITUD_RAD : 0.0f);
        }
        avisar(AV_OBJ, -1, 0, 0);
        break;

    case ORD_SUBIR:
    case ORD_BAJAR: {
        if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); break; }
        if (g_bloqueo)       { avisar(AV_RECHAZO, -1, RZ_BLOQUEO, 0); break; }   /* el bloqueo va SIEMPRE a 2,8 V */
        const int e = g_escalon + (o == ORD_SUBIR ? 1 : -1);
        if (e >= N_ESCALONES) { avisar(AV_RECHAZO, -1, RZ_TECHO, 0); break; }
        if (e < 0)            { avisar(AV_RECHAZO, -1, RZ_SUELO, 0); break; }
        g_escalon = e;
        fijar_uq_max(MOT[0], UQ_ESCALON[e]);
        fijar_uq_max(MOT[1], UQ_ESCALON[e]);
        if (e == N_ESCALONES - 1) *t_pico_us = esp_timer_get_time();
        else                      g_pico_queda_s = 0;
        avisar(AV_UQ, -1, 0, 0);
        break;
    }

    case ORD_PERIODO:
        if (est == EST_ARRANCANDO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); break; }
        g_periodo = (g_periodo + 1) % N_PERIODOS;
        avisar(AV_PERIODO, -1, 0, 0);
        break;

    case ORD_ENSAYO:
        if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); break; }
        if (g_ensayo)        { avisar(AV_RECHAZO, -1, RZ_ENSAYO, 0); break; }
        if (g_bloqueo)       { avisar(AV_RECHAZO, -1, RZ_BLOQUEO, 0); break; }
        g_ensayo_t0_us  = esp_timer_get_time();
        g_ensayo_fin_us = g_ensayo_t0_us + (int64_t)ENSAYO_S * 1000000;
        g_ensayo = 1;
        g_obj_20 = 0;
        for (int i = 0; i < 2; i++) MOT[i]->target = g_base[i];
        avisar(AV_ENSAYO, -1, 0, (float)ENSAYO_S);
        break;

    case ORD_SERVO_ENGANCHAR:
    case ORD_SERVO_LENTO:
    case ORD_SERVO_RAPIDO:
        /* (robot) con el lazo cerrado el robot puede estar de pie: ni se
         * sueltan ni se barren las patas (R5 de la cabecera). */
        if (est == EST_LAZO || est == EST_ARRANCANDO) { avisar(AV_RECHAZO, -1, RZ_PATAS_LAZO, 0); break; }
        if (o == ORD_SERVO_RAPIDO) { avisar(AV_RECHAZO, -1, RZ_SIN_RAPIDO, 0); break; }
        if (ALR.activo) { avisar(AV_RECHAZO, -1, RZ_ALT_RAMPA, 0); break; }   /* (fase 19) */
        if (o == ORD_SERVO_ENGANCHAR) {
            for (int i = 0; i < 2; i++) {
                SERVO_EST[i].activo   = !SERVO_EST[i].activo;
                if (SERVO_EST[i].activo) {
                    /* (robot) Enganchar es ir a la NOMINAL DE ESA PATA (punto
                     * medio de sus limites), no al neutro de 1500 us. El servo
                     * va a su propia velocidad. */
                    SERVO_EST[i].objetivo_us = SERVO_NOMINAL_US[i];
                    SERVO_EST[i].actual_us   = SERVO_NOMINAL_US[i];
                    SERVO_EST[i].espera_ms   = 0;
                    SERVO_EST[i].modo        = SERVO_PARADO;
                } else {
                    SERVO_EST[i].modo = SERVO_PARADO;
                }
            }
            /* (fase 19) enganchar = la NOMINAL; soltar = sin postura */
            g_alt_post = (SERVO_EST[0].activo && SERVO_EST[1].activo) ? ALT_NOMINAL : -1;
        } else {
            for (int i = 0; i < 2; i++) {
                if (!SERVO_EST[i].activo) {          /* encender y enganchar de una vez */
                    SERVO_EST[i].activo      = true;
                    SERVO_EST[i].objetivo_us = SERVO_NOMINAL_US[i];
                    SERVO_EST[i].actual_us   = SERVO_NOMINAL_US[i];
                }
                if (SERVO_EST[i].modo == SERVO_LENTO) {
                    SERVO_EST[i].modo = SERVO_PARADO;
                    SERVO_EST[i].objetivo_us = SERVO_NOMINAL_US[i];   /* al parar, vuelve a la nominal */
                } else {
                    SERVO_EST[i].modo = SERVO_LENTO;
                }
                SERVO_EST[i].espera_ms = 0;
            }
            /* (fase 19) barriendo no hay postura; al parar vuelve a la nominal
             * (las teclas < > esperan a que haya llegado: actual = objetivo) */
            g_alt_post = (SERVO_EST[0].modo == SERVO_LENTO) ? -1 : ALT_NOMINAL;
        }
        avisar(AV_SERVO, -1, 0, 0);
        break;

    case ORD_VIGILANTE:
        g_vigilante = !g_vigilante;
        avisar(AV_VIGILANTE, -1, 0, 0);
        break;

    case ORD_ALT_BAJA:
    case ORD_ALT_SUBE:
    case ORD_ALT_IR_BAJA:
    case ORD_ALT_IR_NOMINAL:
    case ORD_ALT_IR_ALTA: {
        /* (fase 19, cabecera A2) cambio de postura: < baja una, > sube una.
         * (fase 20) X / Y / B del mando: ir directamente a BAJA / NOMINAL / ALTA,
         * con la misma rampa y los mismos rechazos. */
        const bool sube = (o == ORD_ALT_SUBE);
        const int ir = (o == ORD_ALT_IR_BAJA) ? ALT_BAJA : (o == ORD_ALT_IR_NOMINAL) ? ALT_NOMINAL
                     : (o == ORD_ALT_IR_ALTA) ? ALT_ALTA : -1;
        const int tecla_c = (o == ORD_ALT_IR_BAJA) ? 'X' : (o == ORD_ALT_IR_NOMINAL) ? 'Y'
                          : (o == ORD_ALT_IR_ALTA) ? 'B' : (sube ? '>' : '<');
        const bool en_eq = s_eq_sesion && g_eq;
        const int64_t ahora = esp_timer_get_time();
        if (s_eq_sesion && !g_eq)                          { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_ESTADO, 0); break; }
        if (!en_eq && est != EST_REPOSO && est != EST_ARMADO) { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_ESTADO, 0); break; }
        if (ALR.activo)                                    { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_RAMPA, 0); break; }
        if (g_pend_activa)                                 { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_OCUPADO, 0); break; }
        bool patas_ok = g_ledc_ok;
        for (int i = 0; i < 2; i++) {
            if (!SERVO_EST[i].activo || SERVO_EST[i].modo != SERVO_PARADO ||
                SERVO_EST[i].actual_us != SERVO_EST[i].objetivo_us) patas_ok = false;
        }
        if (!patas_ok)                                     { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_PATAS, 0); break; }
        if (en_eq) {
            /* (fase 20, B8) con el mando no se esperan los 5 s de la medida de la fase 19
             * tras la rampa: la medida se cierra como interrumpida y se cambia ya */
            if (ir >= 0 && (ALS.estado == 1 || ALS.estado == 2) && !ALR.activo) alt_seg_cerrar(true, 253);
            if (ALS.estado == 1 || ALS.estado == 2)        { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_SEG, 0); break; }
            if (PUL.estado != 0 || GIR.estado == 1 || EQE.activo ||
                (ahora - g_eq_t0_us) < (int64_t)EQ_RAMPA_MS * 1000) {
                avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_OCUPADO, 0);
                break;
            }
        }
        const int a = (ir >= 0) ? ((ir == g_alt_post) ? -1 : ir) : alt_destino(sube ? 1 : 0);
        if (a < 0)                                         { avisar(AV_EQ_RECHAZO, tecla_c, EQRZ_ALT_TOPE, 0); break; }
        const int de = g_alt_post;
        if (en_eq) {
            if (ALS.estado == 3) alt_seg_cerrar(true, 253);  /* un quieto a medias: otra postura */
            /* INTERPOLA: el integrador pasa a la base sin escalon, y se apunta de donde se parte */
            if (g_alt_tabla_modo == ALT_TABLA_INTERP) {
                const float b = alt_base_actual();
                if (g_pos_on) { g_pos_th0_base = b; s_pos_int_gr = 0.0f; }
                s_alt_i_th0_0 = b;
                s_alt_i_kd0 = g_eq_kd_v;
            }
        }
        alt_rampa_empezar(a, ahora);
        if (en_eq) alt_seg_empezar(0, ahora, de, a, ALR.dur_s);
        break;
    }

    case ORD_ALT_QUIETO: {
        /* (fase 19, cabecera A5) tecla =: 30 s de quieto en la postura en que esta */
        if (!(s_eq_sesion && g_eq))                        { avisar(AV_EQ_RECHAZO, '=', EQRZ_ALT_NO_EQ, 0); break; }
        if (ALR.activo)                                    { avisar(AV_EQ_RECHAZO, '=', EQRZ_ALT_RAMPA, 0); break; }
        if (ALS.estado == 1 || ALS.estado == 2)            { avisar(AV_EQ_RECHAZO, '=', EQRZ_ALT_SEG, 0); break; }
        if (ALS.estado == 3) alt_seg_cerrar(true, 253);
        alt_seg_empezar(1, esp_timer_get_time(), g_alt_post, g_alt_post, 0.0f);
        break;
    }

    case ORD_ARR: {
        /* (fase 17, cabecera G1) Tecla M: ensayo de arranque de lo que diga
         * la tecla Z (FOC1, FOC2 o LAS DOS). En LAZO, fuera del equilibrio,
         * sin ensayo de 10 min ni bloqueo. Los motores del ensayo pasan a modo
         * par con 0 V (el otro, en una rueda sola, sigue sujetando en angulo). */
        if (est != EST_LAZO || s_eq_sesion || g_ensayo || g_bloqueo) { avisar(AV_RECHAZO, -1, RZ_ARR_ESTADO, 0); break; }
        g_escalon = ESCALON_CONTINUO;                    /* fuera el pico de 4,2 V si lo hubiera */
        g_pico_queda_s = 0;
        portENTER_CRITICAL(&mux_lazo);
        memset((void *)&ARR, 0, sizeof(ARR));
        ARR.objetivo = g_arr_obj;
        portEXIT_CRITICAL(&mux_lazo);
        for (int i = 0; i < 2; i++) {
            BLDCMotor *m = MOT[i];
            fijar_uq_max(m, UQ_ESCALON[ESCALON_CONTINUO]);   /* 2,8 V: la rampa nunca pasa de 1,5 */
            if (!arr_usa(i)) continue;
            m->target = 0.0f;                            /* 0 V antes de cambiar de modo: sin golpe */
            m->controller = MotionControlType::torque;   /* torque_controller sigue en voltage (ARMAR) */
        }
        ARR.a_serie = arr_angulo();
        ARR.fase = 0;
        ARR.t_fase_us = esp_timer_get_time();
        ARR.activo = 1;
        avisar(AV_ARR_INI, ARR.objetivo, 0, 0.0f);
        break;
    }

    case ORD_BLOQUEO1:
    case ORD_BLOQUEO2: {
        if (est != EST_LAZO) { avisar(AV_RECHAZO, -1, RZ_NO_LAZO, 0); break; }
        if (g_ensayo)        { avisar(AV_RECHAZO, -1, RZ_ENSAYO, 0); break; }
        if (g_bloqueo)       { avisar(AV_RECHAZO, -1, RZ_BLOQUEO, 0); break; }
        const int k = (o == ORD_BLOQUEO1) ? 0 : 1;
        /* 1) I_cont ANTES de bloquear: los DOS motores al escalon continuo
         *    (2,8 V = 1,0 A por fase con R_fase 2,8 ohm) y fuera el pico. El
         *    SimpleFOC Mini no limita corriente: este es el unico limite. */
        g_escalon = ESCALON_CONTINUO;
        fijar_uq_max(MOT[0], UQ_ESCALON[ESCALON_CONTINUO]);
        fijar_uq_max(MOT[1], UQ_ESCALON[ESCALON_CONTINUO]);
        g_pico_queda_s = 0;
        /* 2) Objetivo +90 grados desde donde esta el eje: con el eje sujeto,
         *    el lazo de posicion satura y Uq se queda en el techo. */
        portENTER_CRITICAL(&mux_lazo);
        memset(&BLQ, 0, sizeof(BLQ));
        BLQ.activo = 1;
        BLQ.motor  = k;
        BLQ.t0_us  = esp_timer_get_time();
        BLQ.base   = MOT[k]->shaft_angle;
        portEXIT_CRITICAL(&mux_lazo);
        MOT[k]->target = BLQ.base + BLOQUEO_OBJ_RAD;
        g_bloqueo = 1;
        g_bloqueos++;
        avisar(AV_BLOQUEO, k, 0, BLQ.base * RAD_A_GRADOS);
        break;
    }

    case ORD_GRABAR_NVS:
    case ORD_BORRAR_NVS: {
        /* La flash solo se escribe con los motores deshabilitados */
        if (est == EST_LAZO || est == EST_ARRANCANDO) { avisar(AV_RECHAZO, -1, RZ_EN_MARCHA, 0); break; }
        const esp_err_t r = (o == ORD_GRABAR_NVS) ? grabar_nvs_produccion() : borrar_nvs_produccion();
        const nvs_res_t res = (o == ORD_GRABAR_NVS) ? (r == ESP_OK ? NVS_GRABADO : NVS_GRABADO_FALLO)
                                                    : (r == ESP_OK ? NVS_BORRADO : NVS_BORRADO_FALLO);
        avisar(AV_NVS, -1, (uint8_t)res, (float)r);
        break;
    }

    case ORD_P_BAJA:
    case ORD_P_SUBE: {
        if (est == EST_REPOSO) { avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0); break; }
        const int k = g_p_idx + (o == ORD_P_BAJA ? 1 : -1);
        if (k >= N_P_VEL) { avisar(AV_RECHAZO, -1, RZ_P_SUELO, 0); break; }
        if (k < 0)        { avisar(AV_RECHAZO, -1, RZ_P_TECHO, 0); break; }
        g_p_idx = k;
        motor1.PID_velocity.P = P_VEL_ESCALON[k];
        motor2.PID_velocity.P = P_VEL_ESCALON[k];
        avisar(AV_P, -1, 0, 0);
        break;
    }

    case ORD_PARAR:
        if (est == EST_REPOSO) {
            alt_rampa_parar(EQM_ESPACIO);                /* (fase 19) las patas se pueden mover en REPOSO */
            avisar(AV_RECHAZO, -1, RZ_NO_ARMADO, 0);
            break;
        }
        /* (fase 14) Los EN ya los ha bajado la tarea de teclado al pulsar
         * ESPACIO. Aqui se cierra la sesion ANTES de parar_todo() (que
         * escribe la flash): modo angulo, g_eq = 0 y EQ FIN "ESPACIO". */
        if (s_eq_sesion) eq_cerrar(EQM_ESPACIO);
        alt_rampa_parar(EQM_ESPACIO);                    /* (fase 19) una rampa en ARMADO, tambien */
        parar_todo();
        g_ensayo = 0;
        /* (robot) R5: los barridos se paran, pero las patas SIGUEN SUJETAS
         * donde estan (con el robot de pie, soltarlas lo deja caer). */
        for (int i = 0; i < 2; i++) {
            SERVO_EST[i].modo = SERVO_PARADO;
            SERVO_EST[i].objetivo_us = SERVO_EST[i].actual_us;
        }
        g_estado = EST_ARMADO;
        avisar(AV_PARA, -1, 0, 0);
        break;
    }
}

static void tarea_lazo(void *arg)
{
    (void)arg;
    int64_t t_prev = esp_timer_get_time();
    int64_t t_pico_us = 0;

    for (;;) {
        /* ---- Ordenes del teclado. Se mide cuanto tardan: el arranque de
         * produccion son ~2 s de esperas de la libreria y un barrido I2C ~13 ms
         * por bus, y esa pasada NO puede entrar en el desglose (falsearia el
         * peor caso y el dt). ---- */
        const int64_t t_ord0 = esp_timer_get_time();
        orden_t o;
        while (xQueueReceive(q_orden, &o, 0) == pdTRUE) {
            aplicar_orden(o, &t_pico_us);
        }
        const int64_t t0 = esp_timer_get_time();
        const bool orden_larga = (t0 - t_ord0) > 5000;
        if (orden_larga) t_prev = t0;

        /* (fase 14) El perro guardian ha bajado los EN porque el lazo llevaba
         * 50 ms sin pasada: ahora que el lazo vuelve a correr, se deja todo
         * coherente (motores deshabilitados, ARMADO, modo angulo, EQ FIN). */
        if (g_perro_pend) {
            g_perro_pend = 0;
            if (g_estado == EST_LAZO) cortar(-1, CORTE_PERRO, (float)EQ_PERRO_MS);
            else if (s_eq_sesion)     eq_cerrar((uint8_t)(EQM_CORTE + CORTE_PERRO));
        }
        /* (fase 14) Tecla e: muestrear la foto de la IMU (ARMADO o LAZO) */
        eq_e_muestrear(t0);
        /* (fase 19, cabecera A2) la rampa de las patas, en cualquier estado;
         * antes de la ley, que en esta misma pasada usa su lambda */
        alt_rampa_pasada(t0);

        /* En que estado corre ESTA pasada (los cortes pueden cambiarlo a mitad) */
        const bool en_lazo = (g_estado == EST_LAZO);
        uint32_t lf[2] = { 0, 0 }, mv[2] = { 0, 0 }, i2c[2] = { 0, 0 };
        uint32_t pasada_larga = 0;
        eq_pasada_t eqp;                                  /* (fase 14) lo que la ley deja para contar */
        memset(&eqp, 0, sizeof(eqp));

        if (en_lazo) {
            /* Objetivo del ensayo: los dos motores cambian de extremo a la vez
             * cada PASO_OBJ_S (arranques e inversiones, que es lo que mira el
             * criterio del riel). */
            if (g_ensayo) {
                const int fase = (int)((t0 - g_ensayo_t0_us) / ((int64_t)PASO_OBJ_S * 1000000));
                const bool alto = (fase & 1) != 0;
                for (int i = 0; i < 2; i++) {
                    MOT[i]->target = g_base[i] + (alto ? OBJ_AMPLITUD_RAD : 0.0f);
                }
            }

            /* (fase 14) LA LEY DE EQUILIBRIO, antes de loopFOC()/move(): deja
             * en target la Uq de cada motor (y puede cortar). */
            if (s_eq_sesion && g_eq) eq_ley(t0, &eqp);
            /* (fase 17) el ensayo de arranque, tambien antes de loopFOC()/move() */
            arr_pasada(t0);

            /* ---- EL DESGLOSE: cada trozo con sus marcas de esp_timer ---- */
            for (int i = 0; i < 2; i++) {
                const int64_t a = esp_timer_get_time();
                MOT[i]->loopFOC();                        /* lectura I2C + calculo + Uq */
                const int64_t b = esp_timer_get_time();
                MOT[i]->move();                           /* lazo de posicion y de velocidad */
                const int64_t c = esp_timer_get_time();
                lf[i]  = (uint32_t)(b - a);
                mv[i]  = (uint32_t)(c - b);
                i2c[i] = ENC[i]->us_lectura;              /* lo que duro la lectura, por dentro */
            }

            /* ---- Ensayo de motor bloqueado (fase 12): se apunta lo que hace
             * el motor elegido en cada pasada y, a los 3 s, el objetivo vuelve
             * a donde estaba el eje. Nada de imprimir aqui. ---- */
            if (g_bloqueo) {
                const int k = BLQ.motor;                  /* solo lo escribe esta tarea */
                BLDCMotor *m = MOT[k];
                const float uq  = m->voltage.q;
                const float auq = fabsf(uq);
                const float mov = m->shaft_angle - BLQ.base;
                portENTER_CRITICAL(&mux_lazo);
                BLQ.n++;
                if (auq >= BLOQUEO_SAT * UQ_ESCALON[ESCALON_CONTINUO]) BLQ.n_sat++;
                if (auq > BLQ.uq_max) BLQ.uq_max = auq;
                BLQ.uq_sum += auq;
                if (fabsf(mov) > BLQ.mov_max) BLQ.mov_max = fabsf(mov);
                BLQ.uq = uq; BLQ.ua = m->Ua; BLQ.ub = m->Ub; BLQ.uc = m->Uc; BLQ.mov = mov;
                const bool fin = (t0 - BLQ.t0_us) >= (int64_t)BLOQUEO_MS * 1000;
                if (fin) {
                    BLQ.ms = (int)((t0 - BLQ.t0_us) / 1000);
                    BLQ.activo = 0;
                }
                portEXIT_CRITICAL(&mux_lazo);
                if (fin) {
                    m->target = BLQ.base;                 /* suelta: vuelve a donde estaba el eje */
                    g_bloqueo = 0;
                    avisar(AV_BLOQUEO_FIN, k, 0, 0.0f);
                }
            }

            /* ---- Cortes automaticos (ver la cabecera) ----
             * (fase 14) El de error de posicion NO se evalua en equilibrio
             * (target son voltios, no angulos); fuera de el, 40 grados, o 180
             * mientras dura el ensayo de bloqueo (objetivo +90 grados). */
            for (int i = 0; i < 2 && g_estado == EST_LAZO; i++) {
                BLDCMotor *m = MOT[i];
                const float err = m->target - m->shaft_angle;
                const float lim_err = g_bloqueo ? CORTE_ERR_BLOQUEO_RAD : CORTE_ERR_RAD;
                /* (fase 17) el motor del ensayo de arranque va en modo par: su
                 * target son voltios, no un angulo; no se mira su error */
                if (!s_eq_sesion && !(ARR.activo && arr_usa(i)) && fabsf(err) > lim_err) {
                    cortar(i, CORTE_ERROR, err * RAD_A_GRADOS);
                } else if (ENC[i]->seguidos >= CORTE_I2C_SEGUIDAS) {
                    cortar(i, CORTE_I2C, (float)ENC[i]->seguidos);
                } else {
                    if (fabsf(m->shaft_velocity) > CORTE_VEL_RAD_S) g_vel_alta_ms[i]++;
                    else                                            g_vel_alta_ms[i] = 0;
                    if (g_vel_alta_ms[i] >= CORTE_VEL_MS) cortar(i, CORTE_VELOCIDAD, m->shaft_velocity);
                }
            }

            /* ---- Pico de 4,2 V: vuelve solo a 2,8 V ---- */
            if (g_estado == EST_LAZO && g_escalon == N_ESCALONES - 1) {
                const int64_t queda_us = (int64_t)T_PICO_MS * 1000 - (t0 - t_pico_us);
                if (queda_us <= 0) {
                    g_escalon = ESCALON_CONTINUO;
                    fijar_uq_max(MOT[0], UQ_ESCALON[ESCALON_CONTINUO]);
                    fijar_uq_max(MOT[1], UQ_ESCALON[ESCALON_CONTINUO]);
                    g_pico_queda_s = 0;
                    avisar(AV_PICO_FIN, -1, 0, 0);
                } else {
                    g_pico_queda_s = (int)((queda_us + 999999) / 1000000);
                }
            }
        } else if ((g_pasadas_total % PASADAS_ENC_OTRO) == 0) {
            /* Fuera del lazo, los dos encoders cada 10 ms: instrumento y prueba
             * de que los dos buses siguen vivos. NO se hace dentro del lazo: en
             * la fase 10 esa lectura extra era parte del pico de 1,13 ms. */
            enc1.update();
            enc2.update();
            eq_r_revisar(t0);                             /* (fase 14) tecla r */
        }
        const int64_t t1 = esp_timer_get_time();

        const uint32_t calc = (uint32_t)(t1 - t0);
        const uint32_t dt   = (uint32_t)(t0 - t_prev);
        const uint32_t periodo_us = (uint32_t)PERIODO_MS[g_periodo] * 1000u;
        t_prev = t0;
        g_pasadas_total++;

        if (calc > CORTE_PASADA_US) pasada_larga = 1;

        /* ---- Contabilidad del desglose: ventana en curso y acumulado del
         * periodo. Solo cuentan las pasadas DEL LAZO (las de ARMADO no son el
         * ritmo que se cita) y no las de una orden larga. ---- */
        if (!orden_larga && en_lazo) {
            const uint32_t suma_trozos = lf[0] + mv[0] + lf[1] + mv[1];
            const uint32_t resto = (calc > suma_trozos) ? (calc - suma_trozos) : 0;
            portENTER_CRITICAL(&mux_lazo);
            VENT.n++;
            if (dt > VENT.dt_max) VENT.dt_max = dt;
            VENT.calc_sum += calc;
            if (calc > VENT.calc_max) VENT.calc_max = calc;
            VENT.resto_sum += resto;
            if (resto > VENT.resto_max) VENT.resto_max = resto;
            for (int i = 0; i < 2; i++) {
                VENT.lf_sum[i] += lf[i];
                if (lf[i] > VENT.lf_max[i]) VENT.lf_max[i] = lf[i];
                VENT.mv_sum[i] += mv[i];
                if (mv[i] > VENT.mv_max[i]) VENT.mv_max[i] = mv[i];
                VENT.i2c_sum[i] += i2c[i];
                if (i2c[i] > VENT.i2c_max[i]) VENT.i2c_max[i] = i2c[i];
                /* (robot) R4: posicion respecto a g_base y |Uq| de esta pasada */
                const float pos = MOT[i]->shaft_angle - g_base[i];
                const float auq = fabsf(MOT[i]->voltage.q);
                if (VENT.n == 1 || pos < VENT.pos_min[i]) VENT.pos_min[i] = pos;
                if (VENT.n == 1 || pos > VENT.pos_max[i]) VENT.pos_max[i] = pos;
                VENT.pos_sum[i] += pos;
                if (auq > VENT.uq_max[i]) VENT.uq_max[i] = auq;
                VENT.uq_sum[i] += auq;
            }
            if (calc > periodo_us)                           VENT.sobre_T++;
            if (calc > (uint32_t)(MARGEN_CABE * periodo_us)) VENT.sobre_08T++;
            VENT.pasada_larga += pasada_larga;

            acum_t *ac = &AC[g_periodo];
            ac->n++;
            if (calc > ac->calc_max) ac->calc_max = calc;
            if (dt > ac->dt_max) ac->dt_max = dt;
            if (resto > ac->resto_max) ac->resto_max = resto;
            if (calc > periodo_us)                           ac->sobre_T++;
            if (calc > (uint32_t)(MARGEN_CABE * periodo_us)) ac->sobre_08T++;
            for (int i = 0; i < 2; i++) {
                if (lf[i] > ac->lf_max[i]) ac->lf_max[i] = lf[i];
                if (mv[i] > ac->mv_max[i]) ac->mv_max[i] = mv[i];
                if (i2c[i] > ac->i2c_max[i]) ac->i2c_max[i] = i2c[i];
            }
            portEXIT_CRITICAL(&mux_lazo);
        }

        /* (fase 14) Lo que ha hecho la ley en esta pasada, a la ventana de la
         * linea EQ y al acumulado de la sesion (como VENT: al final de la
         * pasada, con su dt y su calculo). Si un corte ha cerrado la sesion en
         * esta misma pasada, no se suma (EQ FIN ya tiene su copia). */
        if (eqp.hecha && s_eq_sesion) {
            portENTER_CRITICAL(&mux_lazo);
            eqv_sumar(&EQV, &eqp, dt, calc);
            eqv_sumar(&EQS, &eqp, dt, calc);
            portEXIT_CRITICAL(&mux_lazo);
        }

        /* La pasada larga se corta FUERA del mux y fuera de la contabilidad
         * (cortar() avisa por la cola). */
        if (pasada_larga && g_estado == EST_LAZO) {
            cortar(-1, CORTE_PASADA, (float)calc);
        }

        vTaskDelay(pdMS_TO_TICKS(PERIODO_MS[g_periodo]));
    }
}

/* ====================== TAREA DE LA IMU (nucleo 1) ====================== */

static void sh2_event_cb(void *cookie, sh2_AsyncEvent_t *pEvent)
{
    (void)cookie;
    switch (pEvent->eventId) {
    case SH2_RESET:
        ESP_LOGW(TAG, "IMU: el modulo ha anunciado su reset ('reset complete', canal 1)");
        break;
    case SH2_SHTP_EVENT:
        portENTER_CRITICAL(&mux_imu);
        if (pEvent->shtpEvent == SHTP_BAD_SN) {
            IMU.bad_sn_total++;
            if (IMU.primer_informe) IMU.bad_sn_tras_1o++;
        }
        portEXIT_CRITICAL(&mux_imu);
        ESP_LOGW(TAG, "IMU: evento de transporte SHTP %u", (unsigned)pEvent->shtpEvent);
        break;
    default:
        break;
    }
}

/* (fase 15) La hora de la MUESTRA de un informe, en el reloj esp_timer, y lo
 * que tardo el BNO085 de la muestra al aviso. El SH-2 (sh2.c:725-727) da
 *   timestamp_uS = hora del aviso H_INTN (la que apunto la ISR, 32 bits del
 *                  esp_timer) + delay_uS
 * con delay_uS = (referenceDelta + delay) x 100 us, que sale de los campos
 * del propio informe. Asi que:
 *   - del aviso a la muestra: -delay_uS (la fusion interna; positivo si la
 *     lectura del manual es buena: lo confirma el banco con 'bno lat');
 *   - edad de la muestra al decodificar = (hora de ahora - timestamp_uS), con
 *     los 32 bits de abajo, que son los del esp_timer (aritmetica modular).
 * Si la edad no es creible (> 200 ms o 'negativa'), se cuenta como invalida y
 * se usa la hora de llegada (la de la fase 14). Llamar DENTRO de mux_imu. */
static int64_t imu_hora_muestra(const sh2_SensorEvent_t *pEvent, int64_t t_llegada)
{
    const int32_t lat_bno = (int32_t)(-pEvent->delay_uS);
    if (IMU.bno_lat_n == 0) {
        IMU.bno_lat_min_us = IMU.bno_lat_max_us = lat_bno;
    } else {
        if (lat_bno < IMU.bno_lat_min_us) IMU.bno_lat_min_us = lat_bno;
        if (lat_bno > IMU.bno_lat_max_us) IMU.bno_lat_max_us = lat_bno;
    }
    IMU.bno_lat_n++;
    const uint32_t edad = (uint32_t)t_llegada - (uint32_t)pEvent->timestamp_uS;
    if (edad > (uint32_t)IMU_EDAD_MUESTRA_MAX_US) {
        IMU.muestra_invalida++;
        return t_llegada;
    }
    return t_llegada - (int64_t)edad;
}

static void on_sensor(void *cookie, sh2_SensorEvent_t *pEvent)
{
    (void)cookie;
    sh2_SensorValue_t v;
    if (sh2_decodeSensorEvent(&v, pEvent) != SH2_OK) return;

    /* (robot) giroscopo calibrado: se guarda tal cual llega, en ejes del
     * sensor; la correccion del montaje se hace al leerlo (imu_robot()). */
    if (v.sensorId == SH2_GYROSCOPE_CALIBRATED) {
        const int64_t t = esp_timer_get_time();          /* (fase 14) hora de llegada */
        portENTER_CRITICAL(&mux_imu);
        IMU.gx = v.un.gyroscope.x;
        IMU.gy = v.un.gyroscope.y;
        IMU.gz = v.un.gyroscope.z;
        IMU.gyro_total++;
        IMU.hay_gyro = true;
        IMU.t_gyro_us = t;
        IMU.t_gyro_m_us = imu_hora_muestra(pEvent, t);   /* (fase 15) */
        /* (fase 18, cabecera R1) yaw solo del giroscopo: gz (el eje z del
         * sensor es el del robot: el montaje gira alrededor de z) por el dt
         * entre las horas de MUESTRA de dos informes seguidos. Un dt fuera de
         * 0-100 ms (el primero, o tras un hueco) no suma. */
        {
            static int64_t t_ant = 0;
            const int64_t tm = IMU.t_gyro_m_us;
            if (t_ant != 0) {
                const float dt = (float)(tm - t_ant) / 1e6f;
                if (dt > 0.0f && dt < 0.1f) g_imu_yaw_g_rad += v.un.gyroscope.z * dt;
            }
            t_ant = tm;
        }
        portEXIT_CRITICAL(&mux_imu);
        return;
    }
    if (v.sensorId != SH2_ROTATION_VECTOR) return;

    static uint8_t last_seq = 0;
    static bool    seq_ok   = false;
    const int64_t t = esp_timer_get_time();              /* (fase 14) hora de llegada */
    portENTER_CRITICAL(&mux_imu);
    if (seq_ok && (uint8_t)(v.sequence - last_seq) != 1) IMU.huecos++;
    last_seq = v.sequence;
    seq_ok   = true;
    IMU.rv_total++;
    IMU.primer_informe = true;
    IMU.qw = v.un.rotationVector.real;
    IMU.qi = v.un.rotationVector.i;
    IMU.qj = v.un.rotationVector.j;
    IMU.qk = v.un.rotationVector.k;
    g_imu_rv_acc_rad = v.un.rotationVector.accuracy;     /* (fase 18) precision que estima el BNO085 (rad) */
    g_imu_rv_cal = (int)(v.status & 0x03);               /* (fase 18) calidad 0-3 (bits 1-0 del estado, sh2_SensorValue.h:487) */
    IMU.t_rv_us = t;
    IMU.t_rv_m_us = imu_hora_muestra(pEvent, t);         /* (fase 15) */
    portEXIT_CRITICAL(&mux_imu);
}

/* (robot) Angulos y velocidades EN LOS EJES DEL ROBOT (x delante, y izquierda,
 * z arriba; R2 de la cabecera), en grados y rad/s.
 *
 * 1) Angulos de Euler Z-Y-X del cuaternion, en los ejes del sensor (formula
 *    estandar, escrita aqui y NO con q_to_ypr() del componente: su prototipo
 *    en euler.h:31 declara (pRoll, pPitch, pYaw), su euler.c:61 escribe
 *    (pYaw, pPitch, pRoll), y su "pitch" (euler.c:68-71) es asin(2(j k + r i)),
 *    un giro alrededor de X, no de Y):
 *      roll_s  = atan2(2(w i + j k), 1 - 2(i^2 + j^2))   giro alrededor de X
 *      pitch_s = asin (2(w j - k i))                      giro alrededor de Y
 *      yaw_s   = atan2(2(w k + i j), 1 - 2(j^2 + k^2))   giro alrededor de Z
 * 2) Giro del montaje alrededor de Z, IMU_GIRO_MONTAJE_GRADOS = a: los ejes
 *    del robot son los del sensor girados a grados (R_mundo_robot =
 *    R_mundo_sensor * Rz(a)). Se aplica EXACTO sobre el cuaternion antes de
 *    sacar los angulos: q_robot = q_sensor (x) (cos(a/2), 0, 0, sin(a/2)).
 *    Un vector medido por el sensor pasa al robot como v_r = Rz(a)^T v_s:
 *      gx_r =  cos(a) gx_s + sin(a) gy_s
 *      gy_r = -sin(a) gx_s + cos(a) gy_s,   gz_r = gz_s
 *    Con a = 180 esto es exactamente lo de la cabecera vieja (pitch = -pitch,
 *    roll = -roll, gx e gy con el signo cambiado, yaw + 180). Con a = -90
 *    (lo MEDIDO, ver la definicion): delante = -Y del sensor, izquierda = +X,
 *    gx_r = -gy_s, gy_r = +gx_s. Comprobado con un modelo en Python antes de
 *    escribirlo: con a = 180 el modelo reproduce lo que salio en el banco
 *    (morro abajo -> roll; ladeado -> pitch) y con a = -90 da los signos del
 *    convenio.
 * Con estos ejes: morro abajo = pitch positivo; ladeado a la izquierda (lado
 * izquierdo abajo) = roll negativo. Devuelve false si aun no hay datos. */
typedef struct { float pitch, roll, yaw, gx, gy, gz; int64_t t_rv_us, t_gyro_us, t_rv_m_us, t_gyro_m_us;
                 float yaw_g, rv_acc; int rv_cal; } imu_robot_t;   /* (fase 18) yaw_g (gr), rv_acc (gr), rv_cal (0-3) */

static bool imu_robot(imu_robot_t *r)
{
    float w0, i0, j0, k0, gxs, gys, gz;
    bool ok;
    portENTER_CRITICAL(&mux_imu);
    w0 = IMU.qw; i0 = IMU.qi; j0 = IMU.qj; k0 = IMU.qk;
    gxs = IMU.gx; gys = IMU.gy; gz = IMU.gz;
    ok = IMU.primer_informe;
    r->t_rv_us = IMU.t_rv_us;          /* (fase 14) las horas, en la MISMA copia que los datos */
    r->t_gyro_us = IMU.t_gyro_us;
    r->t_rv_m_us = IMU.t_rv_m_us;      /* (fase 15) */
    r->t_gyro_m_us = IMU.t_gyro_m_us;
    r->yaw_g = g_imu_yaw_g_rad * RAD_A_GRADOS;       /* (fase 18) */
    r->rv_acc = g_imu_rv_acc_rad * RAD_A_GRADOS;
    r->rv_cal = g_imu_rv_cal;
    portEXIT_CRITICAL(&mux_imu);
    if (!ok) return false;

    /* q_robot = q_sensor (x) qz(a): producto con un cuaternion que solo tiene
     * parte real y componente k */
    const float a  = (float)IMU_GIRO_MONTAJE_GRADOS / RAD_A_GRADOS;
    const float cw = cosf(0.5f * a), sk = sinf(0.5f * a);
    const float w = w0 * cw - k0 * sk;
    const float i = i0 * cw + j0 * sk;
    const float j = j0 * cw - i0 * sk;
    const float k = w0 * sk + k0 * cw;

    float s = 2.0f * (w * j - k * i);
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    r->roll  = atan2f(2.0f * (w * i + j * k), 1.0f - 2.0f * (i * i + j * j)) * RAD_A_GRADOS;
    r->pitch = asinf(s) * RAD_A_GRADOS;
    r->yaw   = atan2f(2.0f * (w * k + i * j), 1.0f - 2.0f * (j * j + k * k)) * RAD_A_GRADOS;

    const float ca = cosf(a), sa = sinf(a);
    r->gx =  ca * gxs + sa * gys;
    r->gy = -sa * gxs + ca * gys;
    r->gz = gz;
    return true;
}

/* (fase 15) despertar medido en el ultimo vaciado (lo copia la foto) */
static uint32_t s_ult_lat_us = 0;

static void drain_pending_reports(bool medir)
{
    /* Latencia de atencion de H_INTN: del flanco a empezar a vaciar (datasheet
     * 1.2.4.1: ~10 ms). H_INTN se libera en cuanto el modulo ve CS, asi que tras
     * una lectura puede volver a bajar: de ahi el bucle.
     * (fase 15) CORREGIDO: solo se cuenta si hay un flanco NUEVO desde el
     * ultimo vaciado contado y si el vaciado lo ha despertado ese flanco
     * (medir = true). Antes contaba tambien el primer vaciado, que mide desde
     * el ultimo flanco de la configuracion del arranque (de ahi los ~19 ms
     * fijos de 'lat max' desde 'B n 1'), y el de los 1 s sin flanco. */
    static uint32_t ult_flanco = 0;
    const uint32_t flanco = bno08x_hal_spi_last_edge_us();
    const uint32_t lat = (uint32_t)esp_timer_get_time() - flanco;
    const bool nuevo = (flanco != ult_flanco);
    ult_flanco = flanco;
    portENTER_CRITICAL(&mux_imu);
    IMU.lecturas++;
    if (medir && nuevo && lat < 0x7FFFFFFF) {
        if (lat > IMU.lat_max_us) IMU.lat_max_us = lat;
        if (lat > IMU.lat_max_arr_us) IMU.lat_max_arr_us = lat;
        IMU.lat_sum_us += lat;
        IMU.lat_n++;
        s_ult_lat_us = lat;
    }
    portEXIT_CRITICAL(&mux_imu);

    int guard = 0;
    while (gpio_get_level(IMU_INT_GPIO) == 0 && guard++ < 32) {
        sh2_service();
    }
    sh2_service();
}

/* (fase 14) Foto para el lazo, tras cada vaciado (26 par. 2): los angulos y
 * gy en ejes del robot y la hora de cada informe, copiados bajo mux_imu. El
 * coste (la cuenta de imu_robot(), unas decenas de us) va en el nucleo 1, no
 * en el lazo. */
static void eq_foto_publicar(void)
{
    imu_robot_t r;
    if (!imu_robot(&r)) return;
    portENTER_CRITICAL(&mux_imu);
    g_eq_imu.pitch_gr  = r.pitch;
    g_eq_imu.roll_gr   = r.roll;
    g_eq_imu.gy        = r.gy;
    g_eq_imu.t_rv_us   = r.t_rv_us;
    g_eq_imu.t_gyro_us = r.t_gyro_us;
    g_eq_imu.t_rv_m_us = r.t_rv_m_us;    /* (fase 15) */
    g_eq_imu.t_gyro_m_us = r.t_gyro_m_us;
    g_eq_imu.lat_us    = s_ult_lat_us;
    g_eq_imu.yaw_gr    = r.yaw;               /* (fase 18) */
    g_eq_imu.yaw_g_gr  = r.yaw_g;
    g_eq_imu.gz        = r.gz;
    g_eq_imu.valida    = true;
    portEXIT_CRITICAL(&mux_imu);
}

/* (fase 15) Tecla H: la tarea de la IMU cambia la tasa del vector de
 * rotacion y del giroscopo (los dos a la vez, la misma). Solo desde AQUI: el
 * SH-2 no es reentrante y esta es la unica tarea que lo atiende despues del
 * arranque. sh2_setSensorConfig() espera la respuesta del modulo atendiendo
 * el transporte ella misma, asi que los informes que lleguen mientras tanto
 * se decodifican igual. */
static void imu_aplicar_tasa(int idx)
{
    const int hz = IMU_HZ_ESC[idx];
    const uint32_t periodo_us = 1000000u / (uint32_t)hz;
    sh2_SensorConfig_t c = {};
    c.reportInterval_us = periodo_us;
    const int r1 = sh2_setSensorConfig(SH2_ROTATION_VECTOR, &c);
    sh2_SensorConfig_t g = {};
    g.reportInterval_us = periodo_us;
    const int r2 = sh2_setSensorConfig(SH2_GYROSCOPE_CALIBRATED, &g);
    if (r1 == SH2_OK && r2 == SH2_OK) {
        g_imu_hz_aplicada = idx;
        ESP_LOGW(TAG, "IMU tasa | pedidos %d Hz al vector de rotacion y al giroscopo (periodo %" PRIu32 " us) | OK | "
                      "mira la tasa REAL en la linea B ('IMU ... Hz') y en la I ('giro ... Hz')", hz, periodo_us);
    } else {
        ESP_LOGE(TAG, "IMU tasa | %d Hz | FALLO (vector de rotacion %d, giroscopo %d): sigue en %d Hz",
                 hz, r1, r2, IMU_HZ_ESC[g_imu_hz_aplicada]);
        g_imu_hz_pedida = g_imu_hz_aplicada;
    }
}

static void tarea_imu(void *arg)
{
    (void)arg;
    bno08x_hal_spi_set_int_task(xTaskGetCurrentTaskHandle());
    drain_pending_reports(false);                 /* (fase 15) este no se mide: viene del arranque */
    eq_foto_publicar();

    while (true) {
        const bool flanco = (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000)) != 0);
        if (!flanco) {
            portENTER_CRITICAL(&mux_imu);
            IMU.sin_flancos_1s++;
            portEXIT_CRITICAL(&mux_imu);
            ESP_LOGW(TAG, "IMU: 1 s sin flanco en H_INTN (¿sensor parado o interrupcion perdida?)");
        }
        drain_pending_reports(flanco);
        eq_foto_publicar();
        /* (fase 15) tecla H: cambio de tasa pedido (fuera del equilibrio) */
        const int pedida = g_imu_hz_pedida;
        if (pedida != g_imu_hz_aplicada && !g_eq) imu_aplicar_tasa(pedida);
    }
}

/* ================ (FASE 14) PERRO GUARDIAN (nucleo 1) ======================
 * Si la ley esta mandando (g_eq = 1) y el lazo lleva 50 ms sin dar una pasada
 * (g_pasadas_total no avanza), baja los EN de los dos drivers desde AQUI, sin
 * esperar a que el lazo vuelva. Tarea propia y no la de teclado: la de
 * teclado (tarea_informe) imprime en linea -- el resumen 'j' son una docena
 * de lineas largas, el informe de cada segundo cuatro, y al acabar el ensayo
 * espera 100 ms -- asi que no esta garantizado que mire cada 10 ms. Esta no
 * hace otra cosa ni imprime nada (la linea la saca la de informe). Prioridad
 * 11, por encima de la tarea de la IMU (10), en el nucleo 1.
 * Los EN solo los vuelve a subir motor.enable() (arranque 'g'): con
 * SinePWM, loopFOC() no toca los EN (BLDCDriver3PWM::setPhaseState solo se
 * llama en los modos trapezoidales y solo con tres pines EN; aqui hay uno). */
static void tarea_perro(void *arg)
{
    (void)arg;
    uint32_t ult = 0;
    int64_t  t_cambio = esp_timer_get_time();
    TickType_t tick = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&tick, pdMS_TO_TICKS(EQ_PERRO_TICK_MS));
        /* lectura volatil: g_pasadas_total la escribe el lazo en el otro nucleo */
        const uint32_t p = *(volatile uint32_t *)&g_pasadas_total;
        const int64_t ahora = esp_timer_get_time();
        if (p != ult || !g_eq) { ult = p; t_cambio = ahora; continue; }
        if (ahora - t_cambio >= (int64_t)EQ_PERRO_MS * 1000) {
            gpio_set_level((gpio_num_t)FOC[0].en, 0);
            gpio_set_level((gpio_num_t)FOC[1].en, 0);
            g_eq = 0;
            g_perro_pend = 1;
            g_perro_disparos = g_perro_disparos + 1;
            t_cambio = ahora;
        }
    }
}

/* ========================= Vigilante I2C ================================= */

/* Prueba de la direccion 0x36 (los encoders) en los DOS buses cada 5 s, con
 * i2c_master_probe sobre el bus que ya abrio la clase AS5600 (no se crea ni se
 * reconfigura nada). La 0x3A ya no se prueba: el [DATO PENDIENTE] n. 10 se
 * cerro el 13/10/2026 (era una direccion fantasma del barrido, no un
 * dispositivo). Y NO se barre el bus: ver la cabecera, punto 5. */
static void vigilante_tanda(void)
{
    for (int b = 0; b < 2; b++) {
        i2c_master_bus_handle_t h = g_bus_master[b];
        if (h == NULL) { g_vig_err[b] = g_vig_err[b] + 1; continue; }
        if (i2c_master_probe(h, 0x36, pdMS_TO_TICKS(VIGILANTE_TIMEOUT_MS)) == ESP_OK) g_vig_0x36[b] = g_vig_0x36[b] + 1;
    }
    g_vig_tandas = g_vig_tandas + 1;
}

static void tarea_vigilante(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(VIGILANTE_MS));
        if (g_vigilante) vigilante_tanda();
    }
}

/* ===================== TAREA DE INFORME Y TECLADO (nucleo 1) ============== */

/* ---- Servos ---- */
static uint32_t us_a_duty(int us)      { return (uint32_t)lroundf((float)us * SERVO_CUENTAS / SERVO_PERIODO_US); }
static float    duty_a_us(uint32_t d)  { return (float)d * SERVO_PERIODO_US / SERVO_CUENTAS; }

/* (robot) Todo pulso que sale hacia una pata pasa por aqui: nunca fuera de
 * [min, max] de SU pata (R1 de la cabecera). */
static int servo_us_limitado(int i, int us)
{
    if (us < SERVO_MIN_US[i]) us = SERVO_MIN_US[i];
    if (us > SERVO_MAX_US[i]) us = SERVO_MAX_US[i];
    return us;
}

/* theta (convenio del CAD, grados) que corresponde a un pulso, con el ancla
 * 1500 us = -55 grados y la pendiente de la fase 8. Es CALCULADO: ningun
 * theta del robot montado se ha medido con transportador. */
static float servo_theta_de_us(int i, int us)
{
    return SERVO_ANCLA_THETA + ((float)us - SERVO_ANCLA_US) / ((float)SERVO_SIGNO[i] * SERVO_US_POR_GRADO[i]);
}

static bool servo_ledc_init(void)
{
    ledc_timer_config_t t = {};
    t.speed_mode      = SERVO_MODO;
    t.duty_resolution = SERVO_RES;
    t.timer_num       = SERVO_TIMER;
    t.freq_hz         = SERVO_FREQ_HZ;
    t.clk_cfg         = LEDC_USE_APB_CLK;
    esp_err_t r = ledc_timer_config(&t);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config ha fallado (%s): 300 Hz con 14 bits no caben", esp_err_to_name(r));
        return false;
    }
    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t c = {};
        c.gpio_num   = SERVO[i].gpio;
        c.speed_mode = SERVO_MODO;
        c.channel    = SERVO[i].canal;
        c.timer_sel  = SERVO_TIMER;
        c.intr_type  = LEDC_INTR_DISABLE;
        c.duty       = 0;                    /* arranca SIN PULSOS */
        c.hpoint     = 0;
        r = ledc_channel_config(&c);
        if (r != ESP_OK) {
            ESP_LOGE(TAG, "ledc_channel_config de %s ha fallado (%s)", SERVO[i].nombre, esp_err_to_name(r));
            return false;
        }
    }
    return true;
}

static void servo_aplicar(int i)
{
    servo_est_t *e = &SERVO_EST[i];
    if (e->activo) e->actual_us = servo_us_limitado(i, e->actual_us);   /* (robot) cinturon y tirantes */
    const uint32_t d = e->activo ? us_a_duty(e->actual_us) : 0;
    if (d == e->duty) return;
    if (ledc_set_duty(SERVO_MODO, SERVO[i].canal, d) != ESP_OK ||
        ledc_update_duty(SERVO_MODO, SERVO[i].canal) != ESP_OK) {
        e->err_ledc++;
        ESP_LOGE(TAG, "%s: el LEDC ha devuelto error al cambiar el pulso (errores %" PRIu32 ")",
                 SERVO[i].nombre, e->err_ledc);
        return;
    }
    e->duty = d;
}

/* Un tick de control de 10 ms: rampa del barrido lento, o salto directo en el
 * rapido. El LEDC sigue emitiendo a 300 Hz por su cuenta. */
static void servo_control_tick(void)
{
    for (int i = 0; i < 2; i++) {
        servo_est_t *e = &SERVO_EST[i];
        if (!e->activo) { servo_aplicar(i); continue; }

        if (e->modo != SERVO_PARADO) {
            e->espera_ms += CONTROL_MS;
            if (e->espera_ms >= VAIVEN_PAUSA_S * 1000) {
                e->espera_ms = 0;
                e->extremo = !e->extremo;
                /* (robot) de limite a limite de SU pata, nunca mas alla */
                e->objetivo_us = e->extremo ? SERVO_MAX_US[i] : SERVO_MIN_US[i];
            }
        }
        e->objetivo_us = servo_us_limitado(i, e->objetivo_us);
        if (e->actual_us == e->objetivo_us) { servo_aplicar(i); continue; }

        if (e->modo == SERVO_RAPIDO) {
            e->actual_us = e->objetivo_us;         /* peor caso del buck */
        } else {
            const int paso = RAMPA_US_TICK;
            if (e->objetivo_us > e->actual_us) e->actual_us += (e->objetivo_us - e->actual_us > paso) ? paso : (e->objetivo_us - e->actual_us);
            else                               e->actual_us -= (e->actual_us - e->objetivo_us > paso) ? paso : (e->actual_us - e->objetivo_us);
        }
        servo_aplicar(i);
    }
}

/* ---- Divisor de bateria ---- */
static bool adc_init(void)
{
    adc_oneshot_unit_init_cfg_t unit = {};
    unit.unit_id = ADC_UNIT_1;
    if (adc_oneshot_new_unit(&unit, &s_adc) != ESP_OK) { ESP_LOGE(TAG, "ADC: fallo new_unit"); return false; }
    adc_oneshot_chan_cfg_t ch = {};
    ch.atten    = BAT_ATTEN;
    ch.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_oneshot_config_channel(s_adc, BAT_CH, &ch) != ESP_OK) { ESP_LOGE(TAG, "ADC: fallo config_channel"); return false; }
    adc_cali_curve_fitting_config_t cali = {};
    cali.unit_id  = ADC_UNIT_1;
    cali.chan     = BAT_CH;
    cali.atten    = BAT_ATTEN;
    cali.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cali, &s_cali) != ESP_OK) {
        s_cali = NULL;      /* regla de tres aproximada; la leyenda lo dice */
        ESP_LOGW(TAG, "ADC: sin calibracion de fabrica (eFuse): la tension sale por regla de tres");
    }
    return true;
}

static float bat_volts(bat_lectura_t *l)
{
    long acc = 0;
    l->n_ok = 0; l->raw_min = ADC_RAW_MAX; l->raw_max = 0;
    l->sat_raw = l->sat_techo = l->error = false;
    l->raw_medio = 0; l->mv_pin = 0;

    for (int i = 0; i < ADC_MUESTRAS; i++) {
        int r = 0;
        if (adc_oneshot_read(s_adc, BAT_CH, &r) != ESP_OK) continue;
        acc += r; l->n_ok++;
        if (r < l->raw_min) l->raw_min = r;
        if (r > l->raw_max) l->raw_max = r;
        if (r >= ADC_RAW_MAX) l->sat_raw = true;
    }
    if (l->n_ok < ADC_MUESTRAS) { l->error = true; return NAN; }

    l->raw_medio = (int)((acc + l->n_ok / 2) / l->n_ok);
    int mv = 0;
    if (s_cali) {
        if (adc_cali_raw_to_voltage(s_cali, l->raw_medio, &mv) != ESP_OK) { l->error = true; return NAN; }
    } else {
        mv = l->raw_medio * ADC_TECHO_MV / ADC_RAW_MAX;
    }
    l->mv_pin = mv;
    if (mv >= ADC_TECHO_MV) l->sat_techo = true;
    if (l->sat_raw || l->sat_techo) return NAN;
    return (mv / 1000.0f) * BAT_RATIO;
}

/* ---- Copias de las ventanas (una sola vez por linea de informe) ---- */
static void recoger_ventana(vent_t *v, uint32_t *pasadas)
{
    portENTER_CRITICAL(&mux_lazo);
    *v = VENT;
    VENT.n = 0;
    VENT.dt_max = 0;
    VENT.calc_max = VENT.calc_sum = 0;
    VENT.resto_max = VENT.resto_sum = 0;
    VENT.sobre_T = VENT.sobre_08T = VENT.pasada_larga = 0;
    for (int i = 0; i < 2; i++) {
        VENT.i2c_max[i] = VENT.i2c_sum[i] = 0;
        VENT.lf_max[i] = VENT.lf_sum[i] = 0;
        VENT.mv_max[i] = VENT.mv_sum[i] = 0;
        VENT.pos_min[i] = VENT.pos_max[i] = VENT.pos_sum[i] = 0.0f;   /* (robot) */
        VENT.uq_max[i] = VENT.uq_sum[i] = 0.0f;
    }
    *pasadas = g_pasadas_total;
    portEXIT_CRITICAL(&mux_lazo);
}

static void recoger_imu(imu_est_t *d)
{
    portENTER_CRITICAL(&mux_imu);
    *d = IMU;
    IMU.lat_sum_us = 0;
    IMU.lat_n = 0;
    IMU.lat_max_us = 0;          /* (fase 15) CORREGIDO: maximo POR VENTANA (antes, desde el arranque) */
    IMU.bno_lat_n = 0;           /* (fase 15) min/max de la fusion interna, por ventana */
    portEXIT_CRITICAL(&mux_imu);
}

/* ---- Resumen: la tabla por periodo y los contadores (lo que se cita) ---- */
static void resumen(const char *quien, uint32_t segundos)
{
    const esp_reset_reason_t motivo = esp_reset_reason();
    acum_t a[N_PERIODOS];
    uint32_t pasadas;
    portENTER_CRITICAL(&mux_lazo);
    memcpy(a, AC, sizeof(a));
    pasadas = g_pasadas_total;
    portEXIT_CRITICAL(&mux_lazo);

    ESP_LOGW(TAG, "================= RESUMEN %s =================", quien);
    ESP_LOGW(TAG, "duracion citada %" PRIu32 " s | pasadas del lazo desde el arranque %" PRIu32
                  " | periodo en vigor %d ms | Uq max %.1f V | P vel %.2f",
             segundos, pasadas, PERIODO_MS[g_periodo], (double)UQ_ESCALON[g_escalon],
             (double)P_VEL_ESCALON[g_p_idx]);
    ESP_LOGW(TAG, "criterio del lazo: cada pasada cabe si CALCULO <= 0,8 x periodo (0,8 = eleccion del procedimiento)");
    for (int k = 0; k < N_PERIODOS; k++) {
        const uint32_t T = (uint32_t)a[k].periodo_ms * 1000u;
        const float pct_T   = a[k].n ? (100.0f * a[k].sobre_T   / a[k].n) : 0.0f;
        const float pct_08T = a[k].n ? (100.0f * a[k].sobre_08T / a[k].n) : 0.0f;
        if (a[k].n == 0) {
            ESP_LOGW(TAG, "  periodo %d ms: sin datos (no se ha ensayado)", a[k].periodo_ms);
            continue;
        }
        ESP_LOGW(TAG, "  periodo %d ms (%u Hz): %" PRIu32 " pasadas | CALCULO max %" PRIu32 " us (%.0f %% de T) | "
                      "dt max %" PRIu32 " us | por trozos max: i2c1 %" PRIu32 " lf1 %" PRIu32 " mv1 %" PRIu32
                      " i2c2 %" PRIu32 " lf2 %" PRIu32 " mv2 %" PRIu32 " resto %" PRIu32 " | "
                      "no caben: %" PRIu32 " (%.1f %%) sobre T, %" PRIu32 " (%.1f %%) sobre 0,8T",
                 a[k].periodo_ms, 1000 / a[k].periodo_ms, a[k].n, a[k].calc_max,
                 100.0f * a[k].calc_max / (float)T, a[k].dt_max, a[k].i2c_max[0], a[k].lf_max[0],
                 a[k].mv_max[0], a[k].i2c_max[1], a[k].lf_max[1], a[k].mv_max[1], a[k].resto_max,
                 a[k].sobre_T, pct_T, a[k].sobre_08T, pct_08T);
    }
    imu_est_t im;
    recoger_imu(&im);
    const uint32_t lat_med = (im.lat_n > 0) ? (im.lat_sum_us / im.lat_n) : 0;
    const bno08x_hal_spi_stats_t *st = bno08x_hal_spi_stats();
    ESP_LOGW(TAG, "IMU: %" PRIu32 " informes | huecos de secuencia %" PRIu32 " | tramas SPI %" PRIu32
                  " ok / %" PRIu32 " descartadas | BAD_SN %" PRIu32 " (%" PRIu32 " despues del 1er informe) | "
                  "latencia H_INTN max %" PRIu32 " us desde el arranque, sin el primer vaciado (media de la ultima ventana %" PRIu32 " us) | "
                  "sin flancos 1 s: %" PRIu32 " | escrituras %" PRIu32
                  " (aplazadas %" PRIu32 ", resets %" PRIu32 ")",
             im.rv_total, im.huecos, st->frames_ok, st->frames_dropped, im.bad_sn_total,
             im.bad_sn_tras_1o, im.lat_max_arr_us, lat_med, im.sin_flancos_1s, st->writes_ok,
             st->writes_deferred, st->resets_for_write);
    ESP_LOGW(TAG, "encoders: ENC1 %" PRIu32 " lecturas, %" PRIu32 " fallos | ENC2 %" PRIu32 " lecturas, %" PRIu32
                  " fallos | vigilante: 0x36 contesto %" PRIu32 " (ENC1) y %" PRIu32 " (ENC2) de %" PRIu32
                  " tandas de 5 s | SIN barridos del bus (fase 12)",
             enc1.lecturas, enc1.errores, enc2.lecturas, enc2.errores,
             g_vig_0x36[0], g_vig_0x36[1], g_vig_tandas);
    ESP_LOGW(TAG, "bateria (divisor, ratio %.4f): min %.2f V, max %.2f V | pin max %d mV | lecturas saturadas %" PRIu32
                  " | errores %" PRIu32 " | avisos < %.1f V: %" PRIu32,
             (double)BAT_RATIO, (double)g_bat_min, (double)g_bat_max, g_pin_max_mv, g_bat_sat, g_bat_err,
             (double)AVISO_BAT_V, g_aviso_bat);
    ESP_LOGW(TAG, "servos: LEDC %s, f %" PRIu32 " Hz | S1 %d us (duty %" PRIu32 " = %.1f us, err %" PRIu32
                  ") | S2 %d us (duty %" PRIu32 " = %.1f us, err %" PRIu32 ") | %s",
             g_ledc_ok ? "OK" : "NO", g_ledc_ok ? ledc_get_freq(SERVO_MODO, SERVO_TIMER) : 0u,
             SERVO_EST[0].actual_us, SERVO_EST[0].duty, (double)duty_a_us(SERVO_EST[0].duty), SERVO_EST[0].err_ledc,
             SERVO_EST[1].actual_us, SERVO_EST[1].duty, (double)duty_a_us(SERVO_EST[1].duty), SERVO_EST[1].err_ledc,
             (SERVO_EST[0].activo || SERVO_EST[1].activo) ? "con pulsos" : "sin pulsos");
    ESP_LOGW(TAG, "cortes automaticos %" PRIu32 " | ensayos de bloqueo %" PRIu32 " | heap minimo %" PRIu32
                  " B | teclas %" PRIu32 " descartados %" PRIu32 " (autorrepeticion %" PRIu32 ") marcas %" PRIu32,
             g_cortes, g_bloqueos, esp_get_minimum_free_heap_size(), g_teclas, g_descartados,
             g_autorrepeticion, g_marcas);
    ESP_LOGW(TAG, "NVS: datos de produccion %s%s | arranque n. %" PRIu32 " | ultimo apagado (antes de este arranque): %s",
             g_prod_ok ? "" : "NO VALIDOS: ", g_prod_motivo, g_arranques,
             g_apagado_en_marcha == 1 ? "CON EL LAZO CERRADO" : (g_apagado_en_marcha == 0 ? "con los motores parados" : "desconocido"));
    ESP_LOGW(TAG, "reset %d (%s) | uptime %" PRId64 " s | ESP-IDF %s",
             (int)motivo, nombre_reset(motivo), esp_timer_get_time() / 1000000, esp_get_idf_version());
    ESP_LOGW(TAG, "comprobaciones de riel (sustituyen al osciloscopio): si el campo reset de las lineas "
                  "hubiera cambiado a 9 (BROWNOUT), el riel bajo de 2,80 V +- 0,05 V (fase 3); "
                  "pulsa m y apunta el minimo que vea el multimetro en el pin 3V3 de la ESP32");
    ESP_LOGW(TAG, "===================================================");
}

/* ---- Motor bloqueado: linea periodica y resumen ----
 * La corriente que se imprime es CALCULADA, no medida: con el rotor parado
 * no hay fuerza contraelectromotriz y la corriente de cada fase es su tension
 * respecto al neutro entre la R de fase. La tension real es la ordenada por
 * V_bat / 12,6 (el driver divide por los 12,6 V declarados). La de bateria
 * sale de la potencia en el cobre (1,5 * Uq_real^2 / R) entre V_bat. Lo que
 * MIDE es el multimetro en serie con el positivo del driver. */
static void imprimir_bloqueo(bool final)
{
    bloqueo_t b;
    portENTER_CRITICAL(&mux_lazo);
    b = BLQ;
    portEXIT_CRITICAL(&mux_lazo);
    const float vbat = g_bat_ultima;
    const bool  hay_v = !isnan(vbat) && vbat > 1.0f;
    const float kv = hay_v ? vbat / V_ALIM_DECLARADA : 1.0f;   /* sin V_bat: cota con 12,6 V */
    const float vb = hay_v ? vbat : V_ALIM_DECLARADA;
    const char *mot = FOC[b.motor].nombre;

    if (!final) {
        const float media = (b.ua + b.ub + b.uc) / 3.0f;
        const float ia = (b.ua - media) * kv / R_FASE_OHM;
        const float ib = (b.ub - media) * kv / R_FASE_OHM;
        const float ic = (b.uc - media) * kv / R_FASE_OHM;
        const float uqr = fabsf(b.uq) * kv;
        const float t_s = (float)(esp_timer_get_time() - b.t0_us) / 1e6f;
        ESP_LOGW(TAG, "BLOQUEO %s t %.2f s | Uq %+.2f V (saturada %" PRIu32 " de %" PRIu32 " pasadas) | eje %+.1f gr | "
                      "CALCULADO: Ifase a/b/c %+.2f/%+.2f/%+.2f A (pico %.2f A) Ibat %.2f A con V_bat %.2f V | "
                      "-> lee el multimetro",
                 mot, (double)t_s, (double)b.uq, b.n_sat, b.n, (double)(b.mov * RAD_A_GRADOS),
                 (double)ia, (double)ib, (double)ic, (double)(uqr / R_FASE_OHM),
                 (double)(1.5f * uqr * uqr / (R_FASE_OHM * vb)), (double)vb);
        return;
    }
    const float uq_med = b.n ? b.uq_sum / (float)b.n : 0.0f;
    const float uqr = b.uq_max * kv;
    ESP_LOGW(TAG, "BLOQUEO %s %s: %d ms | %" PRIu32 " pasadas, Uq saturada en %" PRIu32 " (%.0f %%) | |Uq| media %.2f V, "
                  "max %.2f V (techo %.1f V) | el eje se movio como mucho %.1f gr | CALCULADO con R_fase %.1f ohm y V_bat "
                  "%.2f V%s: pico de fase %.2f A, bateria %.2f A | -> APUNTA la lectura ESTABLE del multimetro durante el "
                  "bloqueo (A) y toca el chip del driver y el motor. Si el eje se movio mas de unos grados, NO estaba "
                  "sujeto y el ensayo no vale",
             mot, b.cancelado ? "CANCELADO" : "TERMINADO", b.ms, b.n, b.n_sat,
             b.n ? 100.0f * (float)b.n_sat / (float)b.n : 0.0f, (double)uq_med, (double)b.uq_max,
             (double)UQ_ESCALON[ESCALON_CONTINUO], (double)(b.mov_max * RAD_A_GRADOS), (double)R_FASE_OHM,
             (double)vb, hay_v ? "" : " (sin lectura del divisor: cota con 12,6 V)",
             (double)(uqr / R_FASE_OHM), (double)(1.5f * uqr * uqr / (R_FASE_OHM * vb)));
}

/* ---- Avisos ---- */
/* (fase 15) Lectura del registro de un pulso T (en la tarea de informe, con
 * PUL.estado == 2: el lazo ya no lo toca). Lo que sale, y como:
 *  - e0 = err en la primera pasada grabada (el robot estaba quieto, |e0| < 1).
 *  - lado = hacia donde se va primero: el signo de la mayor |err - e0| en los
 *    primeros 600 ms (no se supone por la fisica: se mide).
 *  - pico A = el mayor lado x err hasta el primer cruce al otro lado (con la
 *    misma histeresis de 0,3 gr que los cruces de la linea EQ n), buscado
 *    despues del extremo de los 600 ms. Es el pico de |err| del primer lobulo.
 *  - rebote B = el mayor -lado x err desde ese cruce hasta el final (4 s).
 *  - B/A, el criterio de la fase 15 (<= 0,5).
 *  - vuelve = la hora de la ultima pasada con |err| > 1 gr (desde ahi se queda
 *    dentro); si la ultima pasada sigue fuera, 'no vuelve en 4 s'.
 *  - cruces = cruces por cero con histeresis de 0,3 gr en los 4 s.
 * Al acabar, el registro queda libre (estado 0) para la siguiente T. */
static void imprimir_pulso(void)
{
    const uint32_t n = PUL.n;
    const char *veredicto;
    if (n < 2) {
        ESP_LOGW(TAG, "EQ T %" PRIu32 " | sin pasadas grabadas%s", PUL.k,
                 PUL.interrumpido ? " | INTERRUMPIDO por el fin de la tirada" : "");
    } else {
        const float e0 = PUL.err[0];
        float ext = 0.0f;
        uint32_t i_ext = 0;
        for (uint32_t i = 0; i < n && PUL.t_us[i] <= 600000u; i++) {
            const float d = PUL.err[i] - e0;
            if (fabsf(d) > fabsf(ext)) { ext = d; i_ext = i; }
        }
        const float lado = (ext >= 0.0f) ? 1.0f : -1.0f;
        float a = -1e9f, b = 0.0f;
        uint32_t i_a = 0, i_b = 0, c = n;
        for (uint32_t i = 0; i < n; i++) {
            const float v = lado * PUL.err[i];
            if (i >= i_ext && v < -EQ_CRUCE_HIST_GR) { c = i; break; }
            if (v > a) { a = v; i_a = i; }
        }
        for (uint32_t i = c; i < n; i++) {
            const float v = -lado * PUL.err[i];
            if (v > b) { b = v; i_b = i; }
        }
        int ult_fuera = -1;
        uint32_t cruces = 0;
        int lado_c = 0;
        for (uint32_t i = 0; i < n; i++) {
            if (fabsf(PUL.err[i]) > EQ_PULSO_VUELTA_GR) ult_fuera = (int)i;
            if (PUL.err[i] > EQ_CRUCE_HIST_GR)       { if (lado_c < 0) cruces++; lado_c = 1; }
            else if (PUL.err[i] < -EQ_CRUCE_HIST_GR) { if (lado_c > 0) cruces++; lado_c = -1; }
        }
        const bool vuelve = (ult_fuera < (int)n - 1);
        const float t_vuelta = (ult_fuera < 0) ? 0.0f : (float)PUL.t_us[ult_fuera] / 1e6f;
        const float ba = (a > 0.0f) ? b / a : 0.0f;
        if (PUL.interrumpido)          veredicto = "INTERRUMPIDO por el fin de la tirada: no cuenta";
        else if (a < EQ_PULSO_A_MIN_GR) veredicto = "A PEQUENO (< 2 gr): no cuenta para B/A, sube la amplitud con U";
        else if (ba <= EQ_PULSO_BA_MAX) veredicto = "CUMPLE B/A <= 0,5";
        else                            veredicto = "NO CUMPLE B/A <= 0,5";
        ESP_LOGW(TAG, "EQ T %" PRIu32 " | A %+.1f V %d ms | t %.1f s | e0 %+.2f gr | lado %s | pico A %.2f gr a %.2f s | "
                      "rebote B %.2f gr a %.2f s | B/A %.2f | vuelve a 1 gr %s%.2f s | cruces %" PRIu32 " | "
                      "u max %.2f V sat %" PRIu32 " | Kp %.1f Kd %.2f Kv %.2f auto-th0 %.1f th0 %+.2f | imu %d Hz | "
                      "n %" PRIu32 " en %.2f s | %s",
                 PUL.k, (double)PUL.amp, EQ_PULSO_MS, (double)PUL.t_entrada_s, (double)e0,
                 lado < 0.0f ? "atras (err -)" : "delante (err +)",
                 (double)a, (double)PUL.t_us[i_a] / 1e6, (double)b, (double)PUL.t_us[i_b] / 1e6, (double)ba,
                 vuelve ? "en " : "NO (sigue fuera a los ", (double)(vuelve ? t_vuelta : (float)PUL.t_us[n - 1] / 1e6f),
                 cruces, (double)PUL.u_max, PUL.n_sat, (double)PUL.kp, (double)PUL.kd, (double)PUL.kv,
                 (double)PUL.trim, (double)PUL.th0_ini, PUL.imu_hz, n, (double)PUL.t_us[n - 1] / 1e6, veredicto);
        if (PUL.interrumpido) {
            ESP_LOGW(TAG, "EQ T %" PRIu32 " | la tirada acabo a los %.2f s del pulso: %s", PUL.k,
                     (double)PUL.t_us[n - 1] / 1e6, texto_eq_motivo(PUL.motivo_fin));
        }
    }
    portENTER_CRITICAL(&mux_lazo);
    PUL.estado = 0;
    portEXIT_CRITICAL(&mux_lazo);
}

/* (fase 16) Texto del modo de posicion para las lineas EQ (ENTRA, n, FIN):
 * "EXPLICITO Kx .. Kxd .. signo .." o "auto-th0 .." (el theta0 automatico). */
static void texto_pos(char *b, size_t n, int on, float kx, float kxd, int signo, int comp_on, float uf, int vel10)
{
    /* (fase 17) detras, la configuracion de G2 y G3: "/ comp on Uf 0.18 V / vel 10p"
     * (sin '|', para no romper el ultimo campo que lee el filtro del monitor) */
    int l;
    if (on) l = snprintf(b, n, "EXPLICITO Kx %.2f gr/cm Kxd %.3f gr/(cm/s) signo %+d", (double)kx, (double)kxd, signo);
    else    l = snprintf(b, n, "auto-th0 %.1f (termino de posicion apagado)", (double)EQ_TRIM[g_eq_trim_idx]);
    if (l > 0 && (size_t)l < n) {
        snprintf(b + l, n - (size_t)l, " / comp %s Uf %.2f V / vel %s", comp_on ? "on" : "off", (double)uf,
                 vel10 ? "10p" : "lib");
    }
}

/* (fase 16) Linea EQ POS k: el seguimiento de la posicion tras un escalon E
 * o un pulso T. Los criterios son los del encargo de la fase 16 (constantes
 * EQ_SEG_*). Al acabar, SEG queda libre para el siguiente. */
static void imprimir_seg(void)
{
    eq_seg_t s;
    portENTER_CRITICAL(&mux_lazo);
    s = SEG;
    portEXIT_CRITICAL(&mux_lazo);
    char pos[144];
    texto_pos(pos, sizeof(pos), s.pos_on, s.kx, s.kxd, s.signo, g_f17_comp_on, g_f17_uf_v, g_f17_vel10);
    const char *motivo = (s.motivo_fin == 255) ? "cambio de modo o de referencia (X o R)" : texto_eq_motivo(s.motivo_fin);
    if (s.tipo == 0) {
        const char *ver;
        if (s.interrumpido)                            ver = "INTERRUMPIDO: no cuenta";
        else if (s.t_llega_s < 0.0f)                   ver = "NO CUMPLE: no llega a 1 cm";
        else if (s.t_llega_s > EQ_SEG_LLEGA_MAX_S)     ver = "NO CUMPLE: llega tarde (criterio <= 4 s)";
        else if (s.dx_tras_cm > EQ_SEG_DENTRO_CM)      ver = "NO CUMPLE: se sale de +-2 cm despues de llegar";
        else                                           ver = "CUMPLE (llega a 1 cm en <= 4 s y se queda en +-2 cm 10 s)";
        char llega[48];
        if (s.t_llega_s >= 0.0f) snprintf(llega, sizeof(llega), "en %.2f s", (double)s.t_llega_s);
        else                     snprintf(llega, sizeof(llega), "NO (en %.1f s)", (double)s.dur_s);
        ESP_LOGW(TAG, "EQ POS %" PRIu32 " | escalon %+.1f cm | t %.1f s | x %+.1f -> xref %+.1f cm | llega a 1 cm %s | "
                      "sobrepaso %.1f cm (%.0f %%) | despues max %.1f cm | max %.1f cm a %.2f s | fin dx %+.1f cm en %.1f s | "
                      "pos %s | %s",
                 s.k, (double)(s.xref_cm - s.x0_cm), (double)s.t_entrada_s, (double)s.x0_cm, (double)s.xref_cm, llega,
                 (double)s.sobrepaso_cm, (double)(100.0f * s.sobrepaso_cm / EQ_POS_ESCALON_CM), (double)s.dx_tras_cm,
                 (double)s.dx_max_cm, (double)s.t_dx_max_s, (double)s.dx_fin_cm, (double)s.dur_s, pos, ver);
    } else {
        const bool vuelve = !s.interrumpido && s.dur_s >= EQ_SEG_PULSO_S &&
                            (s.t_fuera_s < 0.0f || s.t_fuera_s <= s.dur_s - EQ_SEG_PULSO_FIN_S);
        char vuelta[48];
        if (s.t_fuera_s < 0.0f) snprintf(vuelta, sizeof(vuelta), "no sale de 2 cm");
        else                    snprintf(vuelta, sizeof(vuelta), "vuelve a 2 cm en %.2f s", (double)s.t_fuera_s);
        ESP_LOGW(TAG, "EQ POS %" PRIu32 " | tras el pulso T %" PRIu32 " | t %.1f s | x %+.1f xref %+.1f cm | max %.1f cm a %.2f s | "
                      "%s | fin dx %+.1f cm en %.1f s | pos %s | %s",
                 s.k, s.pulso_k, (double)s.t_entrada_s, (double)s.x0_cm, (double)s.xref_cm, (double)s.dx_max_cm,
                 (double)s.t_dx_max_s, vuelta, (double)s.dx_fin_cm, (double)s.dur_s, pos,
                 s.interrumpido ? "INTERRUMPIDO: no cuenta" :
                 vuelve ? "CUMPLE (los ultimos 3 s dentro de 2 cm)" : "NO CUMPLE (fuera de 2 cm en los ultimos 3 s)");
    }
    if (s.interrumpido) {
        ESP_LOGW(TAG, "EQ POS %" PRIu32 " | acabo a los %.1f s: %s", s.k, (double)s.dur_s, motivo);
    }
    portENTER_CRITICAL(&mux_lazo);
    SEG.estado = 0;
    portEXIT_CRITICAL(&mux_lazo);
}

static void imprimir_avisos(void)
{
    aviso_t a;
    while (xQueueReceive(q_aviso, &a, 0) == pdTRUE) {
        const int mi = (a.motor >= 0 && a.motor < 2) ? a.motor : -1;
        const char *mot = (mi >= 0) ? FOC[mi].nombre : "-";
        switch (a.cod) {
        case AV_ARMADO:
            ESP_LOGW(TAG, "ARMADO: FOC1 en MCPWM grupo 0 con ENC1 y FOC2 en grupo 1 con ENC2, los DOS "
                          "DESHABILITADOS (EN a 0). V_alim declarada %.1f V, limite del driver %.1f V. "
                          "Los encoders ya leen (SIN barrido del bus). NVS: %s. Pulsa g para el arranque de "
                          "produccion y el lazo",
                     (double)V_ALIM_DECLARADA, (double)V_LIMITE_DRIVER,
                     g_prod_ok ? "datos de produccion validos" : "SIN datos validos (g no arrancara: pulsa n)");
            break;
        case AV_ARMADO_FALLO:
            ESP_LOGE(TAG, "ARMADO FALLIDO: init() del driver ha devuelto error en %s%s. Trae este volcado",
                     (a.motivo & 1) ? "FOC1 " : "", (a.motivo & 2) ? "FOC2" : "");
            break;
        case AV_ARRANCANDO:
            ESP_LOGW(TAG, "ARRANQUE DE PRODUCCION con lo LEIDO DE LA NVS: init() + initFOC(%.4f rad, %s) y "
                          "initFOC(%.4f rad, %s) SIN CALIBRAR. El motor NO debe moverse. 'MOT: Align sensor.' sale "
                          "siempre. En el log tienen que salir 'MOT: Skip dir calib.' y 'MOT: Skip offset calib.'; "
                          "lo que NO puede salir es "
                          "'MOT: sensor_direction==...', 'MOT: PP check:' ni 'MOT: Zero elec. angle:' (esas tres "
                          "solo se imprimen cuando la libreria BUSCA, que es lo que aqui no debe pasar) ni "
                          "moverse el eje. Si pasa cualquiera de las dos cosas, NO se sigue",
                     (double)g_prod_nvs.cero[0], nombre_sentido((int)g_prod_nvs.sentido[0]),
                     (double)g_prod_nvs.cero[1], nombre_sentido((int)g_prod_nvs.sentido[1]));
            break;
        case AV_ARRANQUE_FIN:
            ESP_LOGE(TAG, "ARRANQUE DE PRODUCCION FALLIDO (mascara de motores %u): mira los mensajes MOT: de "
                          "arriba. NO se cierra el lazo", (unsigned)a.motivo);
            break;
        case AV_LAZO:
            ESP_LOGW(TAG, "LAZO CERRADO: los DOS motores sujetan la posicion actual. Arranque de produccion: "
                          "init() %d+%d ms, initFOC() %d+%d ms (esperado ~2000 ms en total, sin movimiento). "
                          "Aplicado (leido de la libreria tras initFOC): FOC1 %s cero %.4f rad, FOC2 %s cero %.4f "
                          "rad. Uq max %.1f V. Lazo a %d ms, P vel %.2f (en vigor). Pulsa a (+20 grados), b (ensayo), 1/2 (bloqueo)",
                     PROD[0].ms_init, PROD[1].ms_init, PROD[0].ms_initfoc, PROD[1].ms_initfoc,
                     nombre_sentido(PROD[0].sentido), (double)PROD[0].cero,
                     nombre_sentido(PROD[1].sentido), (double)PROD[1].cero,
                     (double)UQ_ESCALON[g_escalon], PERIODO_MS[g_periodo], (double)P_VEL_ESCALON[g_p_idx]);
            break;
        case AV_PARA:
            ESP_LOGW(TAG, "PARADO: EN de los dos motores a 0 (sin par), ensayo cancelado, barridos parados. Las PATAS "
                          "SIGUEN SUJETAS (L %d us, R %d us). La bateria SIGUE puesta",
                     SERVO_EST[0].activo ? SERVO_EST[0].actual_us : 0, SERVO_EST[1].activo ? SERVO_EST[1].actual_us : 0);
            break;
        case AV_TABLA_AVISO:
            ESP_LOGW(TAG, "TABLA DEL ENCODER EN %d s: cada rueda da UNA VUELTA hacia delante y OTRA hacia atras, despacio "
                          "(~12 s por rueda, primero FOC1), en lazo abierto a %.1f V. RUEDAS EN EL AIRE Y MANOS FUERA. "
                          "El teclado no actua mientras: la parada es QUITAR LA BATERIA", (int)a.valor / 1000,
                     (double)V_ALINEACION_CAL);
            break;
        case AV_TABLA_FIN:
            if (a.motivo == 1)
                ESP_LOGW(TAG, "TABLA %s MEDIDA (activa ya, SIN grabar): error max del encoder %.1f grados de eje, "
                              "recorrido de la ida %+.1f grados (tendria que ser 360), trozos vacios %d de %d. "
                              "Comprueba con x (cada tramo ~32.7); si vale, L la graba",
                         mot, (double)(LUTM_MAX[mi] * RAD_A_GRADOS), (double)(LUTM_VUELTA[mi] * RAD_A_GRADOS),
                         LUTM_VACIOS[mi], LUT_N);
            else
                ESP_LOGE(TAG, "TABLA %s NO VALE: recorrido de la ida %+.1f grados (tendria que ser 360), trozos vacios "
                              "%d de %d. La rueda no ha dado la vuelta. Se sigue con la tabla anterior",
                         mot, (double)(LUTM_VUELTA[mi] * RAD_A_GRADOS), LUTM_VACIOS[mi], LUT_N);
            break;
        case AV_TABLA_NVS:
            if (a.motivo == 1)      ESP_LOGW(TAG, "NVS: TABLAS DE LOS DOS ENCODERS GRABADAS (se cargan solas al arrancar)");
            else if (a.motivo == 0) ESP_LOGE(TAG, "NVS: L rechazada: falta medir la tabla de algun encoder (pulsa l)");
            else                    ESP_LOGE(TAG, "NVS: fallo al grabar las tablas (%s)", esp_err_to_name((esp_err_t)a.valor));
            break;
        case AV_LIN_AVISO:
            ESP_LOGW(TAG, "PRUEBA DEL ENCODER EN %d s: cada rueda va a dar UNA VUELTA ENTERA sola, despacio (~12 s cada "
                          "una, primero FOC1 y luego FOC2), en lazo abierto a %.1f V. RUEDAS EN EL AIRE Y MANOS FUERA. "
                          "El teclado no actua mientras: la parada es QUITAR LA BATERIA", (int)a.valor / 1000,
                     (double)V_ALINEACION_CAL);
            break;
        case AV_LIN_FIN: {
            /* Una linea: los 11 tramos y su dispersion. Cada tramo es una vuelta
             * electrica del campo = 1/11 de vuelta de eje = 32,73 grados. */
            char txt[160];
            int pos = 0;
            float mn = 1e9f, mx = -1e9f, suma = 0.0f;
            for (int t = 0; t < LIN_TRAMOS; t++) {
                const float v = fabsf(LIN[mi][t]);
                if (v < mn) mn = v;
                if (v > mx) mx = v;
                suma += LIN[mi][t];
                pos += snprintf(txt + pos, sizeof(txt) - pos, "%+.1f ", (double)LIN[mi][t]);
                if (pos >= (int)sizeof(txt)) break;
            }
            ESP_LOGW(TAG, "ENCODER %s: tramos (grados, cada uno tendria que ser 32.73): %s| min %.1f max %.1f | "
                          "vuelta entera %+.1f (tendria que ser 360)", mot, txt, (double)mn, (double)mx, (double)suma);
            break;
        }
        case AV_CAL_AVISO:
            ESP_LOGW(TAG, "CALIBRANDO FOC1 y luego FOC2 EN %d s: initFOC() va a MOVER CADA RUEDA SOLA (~1/11 de vuelta "
                          "adelante y atras, unos 5 s cada una). RUEDAS EN EL AIRE Y MANOS FUERA. Durante la calibracion "
                          "el teclado no actua: la parada es QUITAR LA BATERIA", (int)a.valor / 1000);
            break;
        case AV_CAL_FIN: {
            /* Lo medido, al lado de lo que hay en la NVS y de lo de la fase 10.
             * La diferencia va en radianes ELECTRICOS (lo que guarda la NVS),
             * envuelta a (-pi, pi], y en grados de eje (11 pares de polos). Un
             * paso del AS5600 son 2*pi/4096*11 = 0,0169 rad electricos. */
            const float ref  = g_prod_ok ? g_prod_nvs.cero[mi] : CERO_MEDIDO_FASE10[mi];
            float d = CAL[mi].cero - ref;
            while (d >  (float)M_PI) d -= 2.0f * (float)M_PI;
            while (d <= -(float)M_PI) d += 2.0f * (float)M_PI;
            if (a.motivo == 1) {
                ESP_LOGW(TAG, "CALIBRACION %s n. %d TERMINADA BIEN: sentido %s | cero %.4f rad | initFOC() duro %d ms | "
                              "%s: cero %.4f rad %s | DIFERENCIA %+.4f rad electricos (%+.2f grados de eje, %+.1f pasos "
                              "del AS5600) | sentido %s | -> ANOTA LOS DOS VALORES",
                         mot, CAL[mi].veces, nombre_sentido(CAL[mi].sentido), (double)CAL[mi].cero, CAL[mi].ms,
                         g_prod_ok ? "en la NVS" : "fase 10 (la NVS no tiene datos validos)", (double)ref,
                         nombre_sentido(g_prod_ok ? g_prod_nvs.sentido[mi] : SENTIDO_MEDIDO_FASE10[mi]),
                         (double)d, (double)(d / PARES_POLOS * RAD_A_GRADOS), (double)(d / (2.0f * (float)M_PI / 4096.0f * PARES_POLOS)),
                         (CAL[mi].sentido == (g_prod_ok ? g_prod_nvs.sentido[mi] : SENTIDO_MEDIDO_FASE10[mi])) ? "IGUAL" : "DISTINTO");
            } else if (a.motivo == 2) {
                ESP_LOGE(TAG, "CALIBRACION %s n. %d NO VALE: la comprobacion de pares de polos ha FALLADO (linea "
                              "'MOT: PP check: fail' de arriba: en el barrido el encoder no ha visto girar el eje el "
                              "1/11 de vuelta que tocaba). Sentido %s y cero %.4f rad NO son fiables. NO pulses k. "
                              "Causas a mirar: rueda que roza o se atasca, fase del motor suelta, iman/encoder",
                         mot, CAL[mi].veces, nombre_sentido(CAL[mi].sentido), (double)CAL[mi].cero);
            } else {
                ESP_LOGE(TAG, "CALIBRACION %s n. %d FALLIDA: initFOC() devolvio 0 (sentido %d, cero %.4f, %d ms). "
                              "Trae el volcado; NO pulses k", mot, CAL[mi].veces, CAL[mi].sentido, (double)CAL[mi].cero,
                         CAL[mi].ms);
            }
            break;
        }
        case AV_UQ:
            if (g_escalon == N_ESCALONES - 1) {
                ESP_LOGW(TAG, "Uq max -> %.1f V = LIMITE DE PICO en los DOS: vuelve solo a %.1f V en %d s",
                         (double)UQ_ESCALON[g_escalon], (double)UQ_ESCALON[ESCALON_CONTINUO], T_PICO_MS / 1000);
            } else {
                ESP_LOGW(TAG, "Uq max -> %.1f V en los dos motores", (double)UQ_ESCALON[g_escalon]);
            }
            break;
        case AV_PICO_FIN:
            ESP_LOGW(TAG, "FIN DEL PICO (%d s): Uq max vuelve a %.1f V", T_PICO_MS / 1000,
                     (double)UQ_ESCALON[ESCALON_CONTINUO]);
            break;
        case AV_OBJ:
            ESP_LOGW(TAG, "objetivo de los dos motores -> %s (+-20 grados)",
                     g_obj_20 ? "+20 grados" : "0 grados (posicion inicial)");
            break;
        case AV_PERIODO:
            ESP_LOGW(TAG, "periodo del lazo -> %d ms (%d Hz pedidos). La tabla acumulada de los cuatro "
                          "periodos sale con j", PERIODO_MS[g_periodo], 1000 / PERIODO_MS[g_periodo]);
            break;
        case AV_ENSAYO:
            ESP_LOGW(TAG, "ENSAYO DE %d MINUTOS EN MARCHA: los dos motores alternan extremo cada %d s y los "
                          "servos enganchados barren despacio. NO toques el banco: mira de reojo el "
                          "multimetro y el tacto. Termina solo y saca el resumen",
                     (int)a.valor / 60, PASO_OBJ_S);
            break;
        case AV_ENSAYO_FIN:
            ESP_LOGW(TAG, "ENSAYO TERMINADO: motores deshabilitados; las patas siguen como estaban");
            break;
        case AV_SERVO: {
            ESP_LOGW(TAG, "patas: L (S1) %s en %d us = theta %+.1f calc%s | R (S2) %s en %d us = theta %+.1f calc%s",
                     SERVO_EST[0].activo ? "enganchada" : "SUELTA", SERVO_EST[0].actual_us,
                     (double)servo_theta_de_us(0, SERVO_EST[0].actual_us),
                     SERVO_EST[0].modo == SERVO_LENTO ? " (barrido lento de limite a limite)" : "",
                     SERVO_EST[1].activo ? "enganchada" : "SUELTA", SERVO_EST[1].actual_us,
                     (double)servo_theta_de_us(1, SERVO_EST[1].actual_us),
                     SERVO_EST[1].modo == SERVO_LENTO ? " (barrido lento de limite a limite)" : "");
            break;
        }
        case AV_VIGILANTE:
            ESP_LOGW(TAG, "vigilante I2C (0x36 cada %d s) -> %s", VIGILANTE_MS / 1000,
                     g_vigilante ? "ON" : "OFF");
            break;
        case AV_BLOQUEO:
            ESP_LOGW(TAG, "BLOQUEO %s EN MARCHA durante %d s: objetivo +90 grados desde %+.1f gr con el eje SUJETO. "
                          "Uq max de los DOS a %.1f V (= %.1f A por fase con R_fase %.1f ohm; el driver no limita "
                          "corriente). LEE EL MULTIMETRO y apunta el valor estable. ESPACIO lo para",
                     mot, BLOQUEO_MS / 1000, (double)a.valor, (double)UQ_ESCALON[ESCALON_CONTINUO],
                     (double)(UQ_ESCALON[ESCALON_CONTINUO] / R_FASE_OHM), (double)R_FASE_OHM);
            break;
        case AV_BLOQUEO_FIN:
            imprimir_bloqueo(true);
            break;
        case AV_NVS:
            switch (a.motivo) {
            case NVS_GRABADO:
                ESP_LOGW(TAG, "NVS GRABADA Y RELEIDA: FOC1 cero %.4f rad %s, FOC2 cero %.4f rad %s | %s. Para la "
                              "prueba del criterio: QUITA LA BATERIA, vuelve a ponerla y mira la linea NVS del arranque",
                         (double)g_prod_nvs.cero[0], nombre_sentido(g_prod_nvs.sentido[0]),
                         (double)g_prod_nvs.cero[1], nombre_sentido(g_prod_nvs.sentido[1]), g_prod_motivo);
                break;
            case NVS_BORRADO:
                ESP_LOGW(TAG, "NVS: datos de produccion BORRADOS. g no arrancara hasta pulsar n");
                break;
            default:
                ESP_LOGE(TAG, "NVS: la orden ha FALLADO (%s). Trae este volcado",
                         esp_err_to_name((esp_err_t)a.valor));
                break;
            }
            break;
        case AV_P:
            ESP_LOGW(TAG, "P del PID de velocidad -> %.2f (I %.1f sin cambio)", (double)P_VEL_ESCALON[g_p_idx],
                     (double)I_VEL);
            break;
        case AV_EQ_R_INICIO:
            ESP_LOGW(TAG, "EQ r: midiendo %d s YA -> con el robot DE PIE y sujeto recto con las dos manos, ruedalo unos "
                          "10 cm HACIA DELANTE (motores sin fuerza) y para", EQ_RUEDAS_MS / 1000);
            break;
        case AV_EQ_R_FIN:
            /* El giro va en el sentido del eje del motor (el de target): el
             * signo de cada rueda es el que usara la ley. */
            {
                /* (commit 2) comprobacion contra los signos fijos: se mira el
                 * signo de lo girado aunque la r salga rechazada por el cociente */
                const int m0 = (EQR.d_gr[0] > 0.0f) ? 1 : -1, m1 = (EQR.d_gr[1] > 0.0f) ? 1 : -1;
                const bool giro = fabsf(EQR.d_gr[0]) >= EQ_RUEDAS_MIN_GR && fabsf(EQR.d_gr[1]) >= EQ_RUEDAS_MIN_GR;
                const char *coinc = !giro ? "sin saber (ha girado poco)"
                                  : (m0 == EQ_SIGNO_INICIAL[0] && m1 == EQ_SIGNO_INICIAL[1]) ? "si" : "NO (PARA y trae el log)";
                ESP_LOGW(TAG, "EQ r | d FOC1 %+.1f FOC2 %+.1f gr | signo adelante FOC1 %+d FOC2 %+d | %s%s | "
                              "coincide con EQ_SIGNO_INICIAL: %s | en uso FOC1 %+d FOC2 %+d",
                         (double)EQR.d_gr[0], (double)EQR.d_gr[1],
                         EQR.ok ? (int)g_eq_signo[0] : 0, EQR.ok ? (int)g_eq_signo[1] : 0,
                         EQR.ok ? "" : "RECHAZADO: ", EQR.motivo, coinc,
                         (int)g_eq_signo[0], (int)g_eq_signo[1]);
            }
            break;
        case AV_EQ_E_INICIO:
            if (a.motivo == 1) {                  /* (fase 19) toma en equilibrio */
                ESP_LOGW(TAG, "EQ e POSTURA %s: midiendo el pitch medio %d s YA (equilibrando) -> NO toques el robot; "
                              "no cambia theta0, va a la tabla", ALT_NOMBRE[g_alt_e_post >= 0 ? g_alt_e_post : 1],
                         EQ_TH0_MS / 1000);
            } else {
                ESP_LOGW(TAG, "EQ e: midiendo theta0 %d s YA -> sujeta el robot QUIETO en el punto en que no pesa",
                         EQ_TH0_MS / 1000);
            }
            break;
        case AV_EQ_E_FIN:
            if (EQE.en_eq) {                      /* (fase 19, cabecera A3) */
                const int pp = (EQE.post >= 0) ? EQE.post : 1;
                ESP_LOGW(TAG, "EQ e POSTURA %s | pitch medio %+.2f gr desv %.2f (n %" PRIu32 ") | th0 en vigor medio %+.2f gr "
                              "(err medio %+.2f) | roll medio %+.1f gr | patas L %d R %d us | tabla th0 %s %+.2f gr (media de %d "
                              "tomas) | %s%s",
                         ALT_NOMBRE[pp], (double)EQE.media, (double)EQE.desv, EQE.n, (double)EQE.th0_media,
                         (double)(EQE.media - EQE.th0_media), (double)EQE.roll_media, SERVO_EST[0].actual_us,
                         SERVO_EST[1].actual_us, ALT_NOMBRE[pp], (double)EQE.tabla_media, EQE.tabla_n,
                         EQE.ok ? "" : "RECHAZADO: ", EQE.motivo);
            } else {
                ESP_LOGW(TAG, "EQ e | th0 %+.2f gr | n %" PRIu32 " desv %.2f gr | %s%s",
                         (double)EQE.media, EQE.n, (double)EQE.desv, EQE.ok ? "" : "RECHAZADO: ", EQE.motivo);
            }
            break;
        case AV_EQ_ENTRA: {
            char pos[144];
            texto_pos(pos, sizeof(pos), g_pos_pedido, EQ_KX[g_pos_kx_idx], pos_kxd_actual(), g_pos_signo,
                      g_f17_comp_on, g_f17_uf_v, g_f17_vel10);
            ESP_LOGW(TAG, "EQ ENTRA | Kp %.1f V/rad Kd %.2f Kv %.2f V/(rad/s) | th0 %+.2f gr | signos FOC1 %+d FOC2 %+d | "
                          "techo %.1f V con rampa de %d ms | auto-th0 %.1f | rumbo %s (fuente %s Kpsi %.1f Kr %.2f signo %+d) | "
                          "ESPACIO para, q sale | imu %d Hz | pulso T %+.1f V %d ms | altura %s Kd %s tabla %s | "
                          "x 0 cm xref 0 cm | pos %s",
                     (double)EQ_KP[g_eq_kp_idx],
                     (double)g_eq_kd_v, (double)EQ_KV[g_eq_kv_idx], (double)g_eq_th0_gr,
                     (int)g_eq_signo[0], (int)g_eq_signo[1], (double)EQ_TECHO_V, EQ_RAMPA_MS,
                     (double)EQ_TRIM[g_eq_trim_idx], g_eq_giro_on ? "si" : "no",
                     GIRO_FUENTE_TXT[g_giro_fuente], (double)EQ_GIRO_KPSI[g_giro_kpsi_idx],   /* (fase 18) */
                     (double)EQ_GIRO_KR[g_giro_kr_idx], (int)EQ_GIRO_SIGNO,
                     IMU_HZ_ESC[g_imu_hz_aplicada], (double)EQ_PULSO_V[g_pulso_idx], EQ_PULSO_MS,
                     g_alt_post >= 0 ? ALT_NOMBRE[g_alt_post] : "INTERMEDIA",       /* (fase 19) */
                     (g_alt_tabla_modo != ALT_TABLA_OFF && g_alt_post >= 0 && g_alt_kd_ok[g_alt_post]) ? "de la tabla" : "de la escalera",
                     ALT_TABLA_TXT[g_alt_tabla_modo], pos);
            break;
        }
        case AV_EQ_FIN: {
            eqfin_t f;
            portENTER_CRITICAL(&mux_lazo);
            f = EQF;
            portEXIT_CRITICAL(&mux_lazo);
            const eqv_t &s = f.s;
            const float nn = s.n ? (float)s.n : 1.0f;
            const float err_max = fmaxf(fabsf(s.err_min), fabsf(s.err_max));
            const float u_max   = fmaxf(fabsf(s.u_min), fabsf(s.u_max));
            const float vbat = g_bat_ultima;
            char pos[144];
            texto_pos(pos, sizeof(pos), f.pos_on, f.pos_kx, f.pos_kxd, f.pos_signo, f.comp_on, f.uf, f.vel10);
            ESP_LOGW(TAG, "EQ FIN | motivo %s | dur %.1f s | Kp %.1f Kd %.2f Kv %.2f | th0 %+.2f | err rms %.2f max %.2f gr | "
                          "cruces/s %.1f | u rms %.2f max %.2f V | sat %.1f %% | ws media %+.1f rad/s | "
                          "av max FOC1 %.0f FOC2 %.0f gr | imu edad max %" PRIu32 " ms | dt max %" PRIu32 " us | "
                          "calc max %" PRIu32 " us | bat %.2f V | pasadas %" PRIu32
                          " | imu %d Hz | muestra max %.1f ms | lat max %" PRIu32 " us | auto-th0 %.1f"
                          " | comp act %.0f %% cambios/s %.2f uc media %+.3f V"
                          " | dx max %.1f rms %.1f cm | x fin %+.1f xref %+.1f cm | th0 tope %" PRIu32 " | pos %s"
                          " | rumbo %s fuente %s Kpsi %.1f Kr %.2f | e rumbo rms %.2f max %.1f gr | ug rms %.2f V | "
                          "giro tope %.1f %% presu %.1f %% | altura %s tabla %s",
                     texto_eq_motivo(f.motivo), (double)f.dur_s, (double)f.kp, (double)f.kd, (double)f.kv,
                     (double)f.th0, (double)sqrtf(s.err_sum2 / nn), (double)(s.n ? err_max : 0.0f),
                     (double)(f.dur_s > 0.0f ? (float)s.cruces / f.dur_s : 0.0f),
                     (double)sqrtf(s.u_sum2 / nn), (double)(s.n ? u_max : 0.0f),
                     (double)(100.0f * (float)s.n_sat / nn), (double)(s.ws_sum / nn),
                     (double)s.av_max[0], (double)s.av_max[1], s.edad_max_us / 1000u, s.dt_max, s.calc_max,
                     (double)vbat, s.n, IMU_HZ_ESC[g_imu_hz_aplicada], (double)s.muestra_max_us / 1000.0,
                     s.lat_max_us, (double)EQ_TRIM[g_eq_trim_idx],
                     (double)(100.0f * (float)s.n_comp / nn),
                     (double)(f.dur_s > 0.0f ? (float)s.comp_cambios / f.dur_s : 0.0f),
                     (double)(s.uc_sum / nn),
                     (double)s.dx_max_cm, (double)sqrtf(s.dx_sum2 / nn), (double)s.x_cm, (double)s.xref_cm,
                     s.n_th0_tope, pos,
                     f.giro_on ? "si" : "no", GIRO_FUENTE_TXT[f.giro_fuente], (double)f.kpsi, (double)f.kr,   /* (fase 18) */
                     (double)sqrtf(s.e_psi_sum2 / nn), (double)s.e_psi_max, (double)sqrtf(s.ug_sum2 / nn),
                     (double)(100.0f * (float)s.n_gtope / nn), (double)(100.0f * (float)s.n_gpresu / nn),
                     g_alt_post >= 0 ? ALT_NOMBRE[g_alt_post] : "INTERMEDIA", ALT_TABLA_TXT[g_alt_tabla_modo]);   /* (fase 19) */
            break;
        }
        case AV_EQ_RECHAZO:
            ESP_LOGW(TAG, "EQ %c RECHAZADO: %s (valor %.1f)", (char)a.motor, texto_eq_rechazo(a.motivo),
                     (double)a.valor);
            break;
        case AV_EQ_PULSO_INI:
            ESP_LOGW(TAG, "EQ T %" PRIu32 " INICIO | %+.1f V a las dos ruedas durante %d ms | t %.1f s desde la entrada | "
                          "imu %d Hz | grabando %d s: NO toques el robot (solo la mano cerca) | comp %s Uf %.2f V / vel %s",
                     PUL.k, (double)PUL.amp, EQ_PULSO_MS, (double)a.valor, PUL.imu_hz, EQ_PULSO_VENTANA_MS / 1000,
                     g_f17_comp_on ? "on" : "off", (double)g_f17_uf_v, g_f17_vel10 ? "10p" : "lib");
            break;
        case AV_EQ_PULSO_FIN:
            imprimir_pulso();
            break;
        case AV_EQ_POS_MODO:
            /* (fase 16) lo escribe el lazo al aplicar X (o al entrar con X pedido) */
            if (a.motivo) {
                ESP_LOGW(TAG, "EQ pos | termino de posicion ENCENDIDO (th0 automatico parado) | th0 base %+.2f gr | "
                              "xref %+.1f cm (x %+.1f) | Kx %.2f gr/cm Kxd %.3f gr/(cm/s) (= +%.2f V/(rad/s) sobre Kv) | "
                              "signo %+d | tope th0 +-%.0f gr",
                         (double)g_pos_th0_base, (double)g_pos_xref_cm, (double)g_pos_aviso_x_cm,
                         (double)EQ_KX[g_pos_kx_idx], (double)pos_kxd_actual(), (double)pos_kxd_como_kv(),
                         (int)g_pos_signo, (double)EQ_POS_TH0_MAX_GR);
            } else {
                ESP_LOGW(TAG, "EQ pos | termino de posicion APAGADO: vuelve el th0 automatico %.1f desde th0 %+.2f gr | x %+.1f cm",
                         (double)EQ_TRIM[g_eq_trim_idx], (double)g_pos_th0_base, (double)g_pos_aviso_x_cm);
            }
            break;
        case AV_EQ_POS_REF:
            if (a.motivo == 1) {
                ESP_LOGW(TAG, "EQ pos xref | ESCALON: xref %+.1f cm (x %+.1f, +%.1f cm adelante) | seguimiento EQ POS %" PRIu32
                              " empezado: NO toques el robot (la mano cerca)",
                         (double)a.valor, (double)g_pos_aviso_x_cm, (double)EQ_POS_ESCALON_CM, SEG.k);
            } else {
                ESP_LOGW(TAG, "EQ pos xref | AQUI: xref %+.1f cm", (double)a.valor);
            }
            break;
        case AV_EQ_POS_FIN:
            imprimir_seg();
            break;
        case AV_EQ_GIRO_REF:
            /* (fase 18) lo escribe el lazo al aplicar una tecla de rumbo */
            ESP_LOGW(TAG, "EQ giro ref | desfase %+d gr (antes %+d) | rumbo de entrada %+.1f gr -> referencia %+.1f gr | "
                          "escalon %+d gr | fuente %s Kpsi %.1f Kr %.2f | seguimiento EQ GIRO %" PRIu32
                          " empezado: NO toques el robot (la mano cerca)",
                     (int)a.valor, (int)g_giro_off_de, (double)g_giro_psi0_gr, (double)g_giro_ref_gr,
                     (int)a.valor - (int)g_giro_off_de, GIRO_FUENTE_TXT[s_giro_fuente],
                     (double)EQ_GIRO_KPSI[g_giro_kpsi_idx], (double)EQ_GIRO_KR[g_giro_kr_idx], GIR.k);
            break;
        case AV_EQ_GIRO_ESC: {
            /* (fase 18, cabecera R7) la linea del escalon, a los 6 s */
            gir_t g;
            portENTER_CRITICAL(&mux_lazo);
            g = GIR_ESC;
            portEXIT_CRITICAL(&mux_lazo);
            const float n1 = g.n1 ? (float)g.n1 : 1.0f;
            const float esc = fabsf(g.escalon_gr);
            const float sob_pc = (esc > 0.5f) ? 100.0f * g.sobrepaso_gr / esc : 0.0f;
            char llega[40], asienta[48], fin[48];
            if (g.t_llega_s >= 0.0f) snprintf(llega, sizeof(llega), "en %.2f s", (double)g.t_llega_s);
            else                     snprintf(llega, sizeof(llega), "NO LLEGA");
            if (fabsf(g.e_fin) <= EQ_GIRO_LLEGA_GR) snprintf(asienta, sizeof(asienta), "a %.2f s", (double)g.t_fuera_s);
            else                                     snprintf(asienta, sizeof(asienta), "NO (fuera al final)");
            const bool cumple = g.t_llega_s >= 0.0f && g.t_llega_s <= 3.0f && (esc < 0.5f || sob_pc <= 10.0f);
            if (g.interrumpido) snprintf(fin, sizeof(fin), "INTERRUMPIDO a %.1f s (%s)", (double)g.dur_s,
                                         g.motivo_fin == 254 ? "otra referencia" : texto_eq_motivo(g.motivo_fin));
            else                snprintf(fin, sizeof(fin), "%s", cumple ? "CUMPLE" : "NO CUMPLE");
            ESP_LOGW(TAG, "EQ GIRO %" PRIu32 " | escalon %+.0f gr (desfase %+d -> %+d) | t %.1f s | fuente %s Kpsi %.1f Kr %.2f | "
                          "llega a 2 gr %s | asentado en 2 gr %s | sobrepaso %.1f gr (%.0f %%) | cruza 180 %s | e fin %+.1f gr | "
                          "pitch rms %.2f max %.2f gr | u max %.2f V ug max %.2f V | sat %.1f %% tope %.1f %% presu %.1f %% | "
                          "dx max %.1f cm | %s (llega <= 3 s y sobrepaso <= 10 %%)",
                     g.k, (double)g.escalon_gr, g.off_de, g.off_a, (double)g.t_entrada_s, GIRO_FUENTE_TXT[g.fuente],
                     (double)g.kpsi, (double)g.kr, llega, asienta, (double)g.sobrepaso_gr, (double)sob_pc,
                     g.cruza180 ? "si" : "no", (double)g.e_fin, (double)sqrtf(g.p2_1 / n1), (double)g.pmax_1,
                     (double)g.umax_1, (double)g.ugmax_1, (double)(100.0f * (float)g.sat1 / n1),
                     (double)(100.0f * (float)g.tope1 / n1), (double)(100.0f * (float)g.presu1 / n1),
                     (double)g.dx_max_1, fin);
            break;
        }
        case AV_EQ_GIRO_SOS: {
            /* (fase 18, cabecera R7) la linea del sostenido, a los 36 s */
            gir_t g;
            portENTER_CRITICAL(&mux_lazo);
            g = GIR_SOS;
            portEXIT_CRITICAL(&mux_lazo);
            const float n2 = g.n2 ? (float)g.n2 : 1.0f;
            const float sost = g.dur_s - EQ_GIRO_FASE1_S;
            char fin[64];
            if (g.interrumpido) snprintf(fin, sizeof(fin), "INTERRUMPIDO (%s)",
                                         g.motivo_fin == 254 ? "otra referencia" : texto_eq_motivo(g.motivo_fin));
            else                snprintf(fin, sizeof(fin), "%s", g.e2_max <= 3.0f ? "CUMPLE" : "NO CUMPLE");
            ESP_LOGW(TAG, "EQ GIRO %" PRIu32 " SOSTENIDO | %.1f s de %.0f | desfase %+d gr | fuente %s Kpsi %.1f Kr %.2f | "
                          "e max %.1f rms %.2f media %+.2f gr | cruza 180 %s | pitch rms %.2f gr | sat %.1f %% presu %.1f %% | "
                          "dx max %.1f cm | %s (|e| <= 3 gr)",
                     g.k, (double)sost, (double)(EQ_GIRO_FASE2_S - EQ_GIRO_FASE1_S), g.off_a, GIRO_FUENTE_TXT[g.fuente],
                     (double)g.kpsi, (double)g.kr, (double)g.e2_max, (double)sqrtf(g.e2_sum2 / n2),
                     (double)(g.e2_sum / n2), g.cruza180 ? "si" : "no", (double)sqrtf(g.p2_2 / n2),
                     (double)(100.0f * (float)g.sat2 / n2), (double)(100.0f * (float)g.presu2 / n2),
                     (double)g.dx_max_2, fin);
            break;
        }
        case AV_EQ_GANANCIAS:
            ESP_LOGW(TAG, "EQ ganancias | Kp %.1f V/rad Kd %.2f Kv %.2f V/(rad/s) | tabla Kd: BAJA %s%.2f NOMINAL %s%.2f ALTA %s%.2f",
                     (double)EQ_KP[g_eq_kp_idx], (double)g_eq_kd_v, (double)EQ_KV[g_eq_kv_idx],
                     g_alt_kd_ok[0] ? "" : "(sin) ", (double)g_alt_kd[0], g_alt_kd_ok[1] ? "" : "(sin) ", (double)g_alt_kd[1],
                     g_alt_kd_ok[2] ? "" : "(sin) ", (double)g_alt_kd[2]);
            break;
        case AV_ARR_INI:
            /* (fase 17, G1) */
            ESP_LOGW(TAG, "ARR INICIO | %s | %s | %d rampas (+ - + - + -) de 0 a %.2f V a %.0f mV cada %d ms, con %d ms a 0 V "
                          "antes de cada una | arranca = %.0f gr de giro, se para = < %.0f gr en medio escalon | corte de "
                          "recorrido %.0f gr | ESPACIO lo corta",
                     ARR_NOMBRE[(a.motor >= 0 && a.motor < ARR_N_OBJ) ? a.motor : 0],
                     a.motor == ARR_OBJ_LAS_DOS ? "EN EL SUELO, la mano encima y nada delante" : "EN EL AIRE, rueda libre",
                     ARR_N, (double)ARR_UQ_MAX_V, (double)(ARR_PASO_V * 1000.0f), ARR_PASO_MS, ARR_REPOSO_MS,
                     (double)ARR_GIRA_GR, (double)ARR_QUIETO_GR, (double)ARR_RECORRIDO_GR);
            break;
        case AV_ARR_RAMPA: {
            arr_rampa_t r;
            const int k = (a.motivo < ARR_N) ? a.motivo : 0;
            portENTER_CRITICAL(&mux_lazo);
            r = ARR.r[k];
            portEXIT_CRITICAL(&mux_lazo);
            const char *nom = ARR_NOMBRE[(a.motor >= 0 && a.motor < ARR_N_OBJ) ? a.motor : 0];
            if (r.u_arr < 0.0f) {
                ESP_LOGW(TAG, "ARR %d | %s | sentido %+d | NO ARRANCA hasta %.2f V | ruido w reposo %.3f rad/s | giro %+.1f gr",
                         k + 1, nom, (int)r.sentido, (double)ARR_UQ_MAX_V, (double)r.ruido_w, (double)r.giro_gr);
            } else {
                ESP_LOGW(TAG, "ARR %d | %s | sentido %+d | arranca %.3f V a %.2f s | para %.3f V%s | histeresis %.3f V | "
                              "ruido w reposo %.3f rad/s | giro %+.1f gr",
                         k + 1, nom, (int)r.sentido, (double)r.u_arr, (double)r.t_arr_s, (double)r.u_par,
                         r.u_par <= 0.0f ? " (siguio girando hasta 0 V: inercia)" : "",
                         (double)(r.u_arr - r.u_par), (double)r.ruido_w, (double)r.giro_gr);
            }
            break;
        }
        case AV_ARR_FIN: {
            arr_t c;
            portENTER_CRITICAL(&mux_lazo);
            memcpy(&c, (const void *)&ARR, sizeof(c));
            portEXIT_CRITICAL(&mux_lazo);
            const int ob = (a.motor >= 0 && a.motor < ARR_N_OBJ) ? a.motor : 0;
            char ua[96], up[96];
            int la = 0, lp = 0;
            float sa[2] = { 0, 0 }, sp[2] = { 0, 0 }, ruido = 0.0f;
            int na[2] = { 0, 0 }, np[2] = { 0, 0 }, hechas = 0;
            for (int k = 0; k < ARR_N && k < c.k; k++) {
                const arr_rampa_t &r = c.r[k];
                const int d = (r.sentido > 0) ? 0 : 1;
                hechas++;
                if (r.ruido_w > ruido) ruido = r.ruido_w;
                if (r.u_arr >= 0.0f) { sa[d] += r.u_arr; na[d]++; la += snprintf(ua + la, sizeof(ua) - la, " %+.3f", (double)(r.sentido * r.u_arr)); }
                else                 { la += snprintf(ua + la, sizeof(ua) - la, " %cNO", r.sentido > 0 ? '+' : '-'); }
                if (r.u_par >= 0.0f) { sp[d] += r.u_par; np[d]++; lp += snprintf(up + lp, sizeof(up) - lp, " %+.3f", (double)(r.sentido * r.u_par)); }
                else                 { lp += snprintf(up + lp, sizeof(up) - lp, " %c-", r.sentido > 0 ? '+' : '-'); }
                if (la >= (int)sizeof(ua)) la = sizeof(ua) - 1;
                if (lp >= (int)sizeof(up)) lp = sizeof(up) - 1;
            }
            if (la == 0) snprintf(ua, sizeof(ua), " -");
            if (lp == 0) snprintf(up, sizeof(up), " -");
            const char *fin = (c.motivo_fin == 0) ? "completa" :
                              (c.motivo_fin == 2) ? "CORTADA por el recorrido de 720 gr" : "CORTADA (ESPACIO o corte)";
            ESP_LOGW(TAG, "ARR FIN | %s | %s | rampas %d de %d | arranca [%s ] V | para [%s ] V | "
                          "media arranca + %.3f - %.3f V | media para + %.3f - %.3f V | ruido w max %.3f rad/s | "
                          "giro serie %+.0f gr | bat %.2f V",
                     ARR_NOMBRE[ob], fin, hechas, ARR_N, ua, up,
                     (double)(na[0] ? sa[0] / na[0] : -1.0f), (double)(na[1] ? sa[1] / na[1] : -1.0f),
                     (double)(np[0] ? sp[0] / np[0] : -1.0f), (double)(np[1] ? sp[1] / np[1] : -1.0f),
                     (double)ruido, (double)c.giro_serie_gr, (double)g_bat_ultima);
            if (ob == ARR_OBJ_LAS_DOS && c.motivo_fin == 0) {
                ESP_LOGW(TAG, "F17 comp | U_f %.3f V = media de las paradas de esta serie (8 / 9 lo cambian; O enciende "
                              "la compensacion, ahora %s)", (double)g_f17_uf_v, g_f17_comp_on ? "ENCENDIDA" : "APAGADA");
            }
            break;
        }
        /* ---- (fase 19, cabecera A2-A5) la altura ---- */
        case AV_ALT_EMPIEZA: {
            const int aa = (int)a.motivo;
            ESP_LOGW(TAG, "ALT rampa %" PRIu32 " | %s -> %s | L %d -> %d us, R %d -> %d us (theta calc L %+.1f -> %+.1f gr) | "
                          "%.2f s (%.0f s para todo baja <-> alta) | %s | tabla %s",
                     ALR.k, ALR.de >= 0 ? ALT_NOMBRE[ALR.de] : "INTERMEDIA", ALT_NOMBRE[aa], ALR.us0[0], ALR.us1[0],
                     ALR.us0[1], ALR.us1[1], (double)alt_theta_L(ALR.us0[0]), (double)alt_theta_L(ALR.us1[0]),
                     (double)a.valor, (double)ALT_RAMPA_S[g_alt_rampa_idx],
                     ALR.en_eq ? "EQUILIBRANDO: la mano encima la primera vez; seguimiento EQ ALT abierto"
                               : "motores SIN par (patas solo)",
                     ALT_TABLA_TXT[g_alt_tabla_modo]);
            break;
        }
        case AV_ALT_LLEGA:
            ESP_LOGW(TAG, "ALT llega %" PRIu32 " | postura %s | L %d us R %d us (theta calc L %+.1f R %+.1f gr) | rampa %.2f s",
                     ALR.k, ALT_NOMBRE[(int)a.motivo], SERVO_EST[0].actual_us, SERVO_EST[1].actual_us,
                     (double)servo_theta_de_us(0, SERVO_EST[0].actual_us), (double)servo_theta_de_us(1, SERVO_EST[1].actual_us),
                     (double)a.valor);
            break;
        case AV_ALT_PARADA:
            ESP_LOGW(TAG, "ALT PARADA %" PRIu32 " | rampa congelada al %.0f %% (%s) | L %d us R %d us: las patas se quedan "
                          "sujetas AHI (postura %s); < o > sale de ahi",
                     ALR.k, (double)(100.0f * a.valor), texto_eq_motivo(a.motivo), SERVO_EST[0].actual_us,
                     SERVO_EST[1].actual_us, g_alt_post >= 0 ? ALT_NOMBRE[g_alt_post] : "INTERMEDIA");
            break;
        case AV_ALT_TABLA:
            ESP_LOGW(TAG, "EQ ALT tabla | %s | postura %s | th0 base %+.2f -> %+.2f gr (%s) | Kd %.2f -> %.2f (%s)",
                     ALT_TABLA_TXT[a.motivo < 3 ? a.motivo : 0], ALT_NOMBRE[g_alt_av_post >= 0 ? g_alt_av_post : 1],
                     (double)g_alt_av_th0_de, (double)g_alt_av_th0_a,
                     g_alt_av_th0_ok ? "de la tabla" : "SIN theta0 medido en esa postura: no se toca",
                     (double)g_alt_av_kd_de, (double)g_alt_av_kd_a,
                     g_alt_av_kd_ok ? "de la tabla" : "SIN Kd en esa postura: no se toca");
            break;
        case AV_ALT_QUIETO_INI:
            ESP_LOGW(TAG, "EQ ALT %" PRIu32 " QUIETO empezado | postura %s | %.0f s: SUELTA el robot (la mano cerca) | "
                          "criterio pitch rms <= %.1f gr, dx max <= %.2f cm, sin cortes",
                     ALS.k, g_alt_post >= 0 ? ALT_NOMBRE[g_alt_post] : "INTERMEDIA", (double)ALT_QUIETO_S,
                     (double)ALT_QUIETO_RMS_GR, (double)ALT_QUIETO_DX_CM);
            break;
        case AV_ALT_CAMBIO: {
            alt_seg_t g;
            portENTER_CRITICAL(&mux_lazo);
            g = ALS_CAMBIO;
            portEXIT_CRITICAL(&mux_lazo);
            const float n1 = g.n1 ? (float)g.n1 : 1.0f;
            const float err_max = fmaxf(g.err_max_r, g.err_max_t);
            const float asienta = (g.t_fuera_s < 0.0f) ? 0.0f : g.t_fuera_s;
            char fin[72];
            if (g.interrumpido) snprintf(fin, sizeof(fin), "INTERRUMPIDO (%s)",
                                         g.motivo_fin == 253 ? "otra postura" : texto_eq_motivo(g.motivo_fin));
            else snprintf(fin, sizeof(fin), "%s", (err_max <= ALT_ERR_MAX_GR && asienta <= ALT_ASIENTA_MAX_S) ? "CUMPLE" : "NO CUMPLE");
            ESP_LOGW(TAG, "EQ ALT %" PRIu32 " | %s -> %s | rampa %.2f s | t %.1f s | tabla %s | err max rampa %.2f despues %.2f gr | "
                          "asentado en %.0f gr a %.2f s | pitch %+.2f -> %+.2f gr | th0 base %+.2f -> %+.2f gr (salto %+.2f) | "
                          "Kd %.2f -> %.2f | roll %+.1f [%+.1f %+.1f] cambio max %.1f fin %+.1f gr | u max %.2f V sat %.1f %% | "
                          "dx max %.1f fin %+.1f cm | %s (|err| <= %.0f gr y asentado <= %.0f s)",
                     g.k, g.de >= 0 ? ALT_NOMBRE[g.de] : "INTERMEDIA", g.a >= 0 ? ALT_NOMBRE[g.a] : "?",
                     (double)g.dur_rampa_s, (double)g.t_entrada_s, ALT_TABLA_TXT[g.modo_tabla],
                     (double)g.err_max_r, (double)g.err_max_t, (double)ALT_ASIENTA_GR, (double)asienta,
                     (double)g.pitch_ini, (double)g.pitch_fin, (double)g.th0_antes, (double)g.th0_desp,
                     (double)(g.salto ? g.salto_gr : 0.0f), (double)g.kd_antes, (double)g.kd_desp,
                     (double)g.roll_ini, (double)g.roll_min, (double)g.roll_max, (double)g.droll_max, (double)g.roll_fin,
                     (double)g.u_max, (double)(100.0f * (float)g.sat1 / n1), (double)g.dx_max_1, (double)g.dx_fin,
                     fin, (double)ALT_ERR_MAX_GR, (double)ALT_ASIENTA_MAX_S);
            break;
        }
        case AV_ALT_QUIETO: {
            alt_seg_t g;
            portENTER_CRITICAL(&mux_lazo);
            g = ALS_QUIETO;
            portEXIT_CRITICAL(&mux_lazo);
            const float n3 = g.n3 ? (float)g.n3 : 1.0f;
            const float rms = sqrtf(g.e3_sum2 / n3);
            char fin[72];
            if (g.interrumpido) snprintf(fin, sizeof(fin), "INTERRUMPIDO a %.1f s (%s)", (double)g.dur_q_s,
                                         g.motivo_fin == 253 ? "otra postura" : texto_eq_motivo(g.motivo_fin));
            else snprintf(fin, sizeof(fin), "%s", (rms <= ALT_QUIETO_RMS_GR && g.dx3_max <= ALT_QUIETO_DX_CM) ? "CUMPLE" : "NO CUMPLE");
            ESP_LOGW(TAG, "EQ ALT %" PRIu32 " QUIETO | %.1f s de %.0f | postura %s (%s) | Kd %.2f | pitch rms %.2f max %.2f gr | "
                          "dx max %.2f rms %.2f cm | roll medio %+.1f gr | sat %.1f %% | %s (rms <= %.1f gr y dx max <= %.2f cm)",
                     g.k, (double)g.dur_q_s, (double)ALT_QUIETO_S, g.a >= 0 ? ALT_NOMBRE[g.a] : "INTERMEDIA",
                     g.tipo == 1 ? "tecla =" : "tras el cambio", (double)g.kd_desp, (double)rms, (double)g.e3_max,
                     (double)g.dx3_max, (double)sqrtf(g.dx3_sum2 / n3), (double)(g.roll3_sum / n3),
                     (double)(100.0f * (float)g.sat3 / n3), fin, (double)ALT_QUIETO_RMS_GR, (double)ALT_QUIETO_DX_CM);
            break;
        }
        case AV_CORTE:
            ESP_LOGE(TAG, "CORTE AUTOMATICO %s: %s (valor %.2f). Los dos motores deshabilitados. "
                          "Si el motor se embalo: BATERIA FUERA y trae el volcado", mot,
                     texto_corte(a.motivo), (double)a.valor);
            break;
        case AV_RECHAZO:
            ESP_LOGW(TAG, "orden rechazada: %s", texto_rechazo(a.motivo));
            break;
        default:
            break;
        }
    }
}

static char en_mandada(int i)
{
    (void)i;                                  /* en esta fase los dos van siempre juntos */
    if (g_estado == EST_REPOSO) return '-';
    if ((g_estado == EST_LAZO || g_estado == EST_ARRANCANDO || g_estado == EST_CALIBRANDO)) return '1';
    return '0';
}

static void marca(void)
{
    g_marcas++;
    ESP_LOGI(TAG, "MARCA %" PRIu32 " | t %.1f s | estado %s | periodo %d ms | Uq max %.1f V | "
                  "servos %d/%d us | ensayo %s | EN1 %c EN2 %c -> apunta junto a MARCA %" PRIu32
                  " la lectura del multimetro (con su unidad y donde estaba la punta roja)",
             g_marcas, (double)(esp_timer_get_time() / 1000000.0), NOMBRE_ESTADO[g_estado],
             PERIODO_MS[g_periodo], (double)UQ_ESCALON[g_escalon],
             SERVO_EST[0].actual_us, SERVO_EST[1].actual_us,
             g_ensayo ? "en marcha" : "parado", en_mandada(0), en_mandada(1), g_marcas);
}

/* ---- (robot) R2: pitch minimo/maximo de la ventana y prueba de signos 'u' ----
 * Todo esto lo usa SOLO la tarea de informe (imu_tick() cada 10 ms, la tecla
 * y la linea I), asi que no necesita mux propio. */
static float       g_pitch_min = 999.0f, g_pitch_max = -999.0f;
static bool        g_cap_activa = false;
static int64_t     g_cap_fin_us = 0;
static uint32_t    g_cap_n = 0;
static bool        g_cap_ini_ok = false;
static imu_robot_t g_cap_ini;
static float       g_cap_pico[3];      /* gx, gy, gz: el valor de mayor |.| de la ventana, CON su signo */

static void tecla_captura(void)
{
    if (g_cap_activa) { ESP_LOGW(TAG, "PRUEBA DE SIGNOS: ya hay una en marcha"); return; }
    g_cap_ini_ok = imu_robot(&g_cap_ini);
    g_cap_pico[0] = g_cap_pico[1] = g_cap_pico[2] = 0.0f;
    g_cap_fin_us = esp_timer_get_time() + (int64_t)IMU_CAPTURA_MS * 1000;
    g_cap_n++;
    g_cap_activa = true;
    ESP_LOGW(TAG, "PRUEBA DE SIGNOS u %" PRIu32 ": %d s de captura YA. Inclina el robot a la postura y quedate quieto "
                  "en ella hasta que salga la linea 'IMU u %" PRIu32 "'", g_cap_n, IMU_CAPTURA_MS / 1000, g_cap_n);
}

/* ---- (fase 19, cabecera A4) El pendulo colgado: tecla 7 ----
 * Toda de la tarea de informe (como la prueba u). Graba gy con la hora de la
 * MUESTRA que da el BNO085 (t_gyro_m_us) y, al acabar, cuenta los pasos por
 * cero. */
static int64_t  g_pend_t0_us = 0, g_pend_fin_us = 0, g_pend_ult_us = 0;
static uint32_t g_pend_k = 0, g_pend_n = 0;
static int      g_pend_post = -1;
static float    g_pend_t[PEND_N];             /* s desde la tecla */
static float    g_pend_gy[PEND_N];            /* rad/s */
static float    g_pend_pitch_s = 0.0f;

static void tecla_pendulo(void)
{
    const int est = g_estado;
    if (g_pend_activa) { ESP_LOGW(TAG, "PEND 7 RECHAZADO: ya hay una captura en marcha (12 s)"); return; }
    if (est != EST_REPOSO && est != EST_ARMADO) {
        ESP_LOGW(TAG, "PEND 7 RECHAZADO: el pendulo va con los motores SIN par (REPOSO o ARMADO): ESPACIO primero");
        return;
    }
    if (g_alt_rampa_activa || g_alt_post < 0 || !SERVO_EST[0].activo || !SERVO_EST[1].activo) {
        ESP_LOGW(TAG, "PEND 7 RECHAZADO: las patas tienen que estar enganchadas y quietas en una postura (s, y < o >)");
        return;
    }
    g_pend_k++;
    g_pend_post = g_alt_post;
    g_pend_n = 0;
    g_pend_pitch_s = 0.0f;
    g_pend_ult_us = 0;
    g_pend_t0_us = esp_timer_get_time();
    g_pend_fin_us = g_pend_t0_us + (int64_t)PEND_MS * 1000;
    g_pend_activa = true;
    ESP_LOGW(TAG, "PEND %" PRIu32 " | postura %s (L %d R %d us) | %d s de captura YA: robot boca abajo cogido por las DOS "
                  "ruedas, empuja el cuerpo unos 10 gr, SUELTALO y no lo toques hasta la linea 'PEND %" PRIu32 " |'",
             g_pend_k, ALT_NOMBRE[g_pend_post], SERVO_EST[0].actual_us, SERVO_EST[1].actual_us, PEND_MS / 1000, g_pend_k);
}

/* Cuenta los pasos por cero de gy y saca T. Una media oscilacion es el tramo
 * entre dos pasos por cero confirmados (histeresis de PEND_HIST_RAD_S) y vale
 * si su pico pasa de PEND_PICO_MIN_RAD_S; se usa la tanda mas larga de medias
 * oscilaciones validas seguidas. El paso por cero se interpola entre las dos
 * muestras en que gy cambia de signo. */
static void pend_analizar(void)
{
    const uint32_t n = g_pend_n;
    static float tc[96];                 /* hora de cada paso por cero confirmado (s); static: fuera de la pila */
    static float pk[96];                 /* pico |gy| de la media oscilacion que ACABA en ese paso */
    int nc = 0, lado = 0;
    float t_z = -1.0f, pico = 0.0f;
    for (uint32_t j = 1; j < n && nc < 96; j++) {
        const float g0 = g_pend_gy[j - 1], g1 = g_pend_gy[j];
        if (((g0 < 0.0f) != (g1 < 0.0f)) && g1 != g0) {
            t_z = g_pend_t[j - 1] + (0.0f - g0) * (g_pend_t[j] - g_pend_t[j - 1]) / (g1 - g0);
        }
        if (fabsf(g1) > pico) pico = fabsf(g1);
        int nuevo = lado;
        if (g1 > PEND_HIST_RAD_S)       nuevo = +1;
        else if (g1 < -PEND_HIST_RAD_S) nuevo = -1;
        if (nuevo != lado) {
            if (lado != 0 && t_z >= 0.0f) {
                tc[nc] = t_z;
                pk[nc] = pico;
                nc++;
                pico = 0.0f;
            } else if (lado == 0) {
                pico = fabsf(g1);        /* el primer lado: el pico empieza a contar aqui */
            }
            lado = nuevo;
        }
    }
    /* media oscilacion i (de tc[i-1] a tc[i]) valida si pk[i] >= minimo; la
     * tanda mas larga de validas seguidas */
    int mejor_i0 = -1, mejor_len = 0, i0 = -1, len = 0;
    for (int i = 1; i < nc; i++) {
        if (pk[i] >= PEND_PICO_MIN_RAD_S) {
            if (len == 0) i0 = i;
            len++;
            if (len > mejor_len) { mejor_len = len; mejor_i0 = i0; }
        } else {
            len = 0;
        }
    }
    const int p = g_pend_post;
    const float hz = (n > 1) ? (float)(n - 1) / (g_pend_t[n - 1] - g_pend_t[0] + 1e-6f) : 0.0f;
    const float pitch_m = n ? g_pend_pitch_s / (float)n : 0.0f;
    /* la primera media oscilacion de la tanda puede llevar todavia el empujon
     * de la mano: se descarta si sobran */
    if (mejor_len > PEND_MIN_MEDIAS) { mejor_i0++; mejor_len--; }
    if (mejor_len < PEND_MIN_MEDIAS) {
        ESP_LOGW(TAG, "PEND %" PRIu32 " | postura %s | NO VALE: %d medias oscilaciones con pico >= %.2f rad/s seguidas "
                      "(hacen falta %d; pasos por cero %d) | muestras %" PRIu32 " (%.0f Hz) | empujalo algo mas (~10 gr), "
                      "sueltalo y repite 7",
                 g_pend_k, ALT_NOMBRE[p >= 0 ? p : 1], mejor_len, (double)PEND_PICO_MIN_RAD_S, PEND_MIN_MEDIAS, nc, n,
                 (double)hz);
        return;
    }
    const int a = mejor_i0 - 1, b = mejor_i0 + mejor_len - 1;   /* pasos por cero de los extremos */
    const float T = 2.0f * (tc[b] - tc[a]) / (float)mejor_len;
    float hmin = 1e9f, hmax = 0.0f;
    for (int i = mejor_i0; i <= b; i++) {
        const float h = tc[i] - tc[i - 1];
        if (h < hmin) hmin = h;
        if (h > hmax) hmax = h;
    }
    const float w0 = 2.0f * (float)M_PI / T;
    const float l = EQ_G_MS2 / (w0 * w0);
    if (p >= 0) g_alt_T[p] = T;
    /* Kd de cada postura = 3,0 x T / T_nominal (cabecera A3), si las dos estan
     * medidas en este arranque y no lo ha puesto d/D a mano */
    char kdtxt[120];
    if (g_alt_T[ALT_NOMINAL] > 0.0f) {
        for (int q = 0; q < ALT_N; q++) {
            if (q == ALT_NOMINAL || g_alt_T[q] <= 0.0f || g_alt_kd_mano[q]) continue;
            float kd = ALT_KD_REF * g_alt_T[q] / g_alt_T[ALT_NOMINAL];
            if (kd < ALT_KD_MIN) kd = ALT_KD_MIN;
            if (kd > ALT_KD_MAX) kd = ALT_KD_MAX;
            g_alt_kd[q] = kd;
            g_alt_kd_ok[q] = 1;
        }
        if (p == ALT_NOMINAL) snprintf(kdtxt, sizeof(kdtxt), "NOMINAL: Kd %.2f de referencia", (double)ALT_KD_REF);
        else if (g_alt_kd_mano[p]) snprintf(kdtxt, sizeof(kdtxt), "Kd %s %.2f puesto a mano con d/D: no se cambia", ALT_NOMBRE[p], (double)g_alt_kd[p]);
        else snprintf(kdtxt, sizeof(kdtxt), "Kd %s = %.2f x T / T_nominal = %.2f x %.3f / %.3f = %.2f", ALT_NOMBRE[p],
                      (double)ALT_KD_REF, (double)ALT_KD_REF, (double)T, (double)g_alt_T[ALT_NOMINAL], (double)g_alt_kd[p]);
    } else {
        snprintf(kdtxt, sizeof(kdtxt), "falta T de la NOMINAL en este arranque para el Kd de %s", ALT_NOMBRE[p]);
    }
    /* la formula del diseno, para el registro (26 par. 4: Kp_min 7,7-12,9 V/rad, CALCULO) */
    ESP_LOGW(TAG, "PEND %" PRIu32 " | postura %s | medias oscilaciones %d (pasos por cero %d) | T %.3f s (media oscilacion "
                  "%.3f..%.3f s) | omega0 %.2f rad/s | l = g/omega0^2 %.3f m | pico gy %.2f -> %.2f rad/s | pitch medio %+.1f gr "
                  "| muestras %" PRIu32 " (%.0f Hz) | %s | diseno 1,4 Kp_min/omega0 = %.2f..%.2f (calculo)",
             g_pend_k, ALT_NOMBRE[p >= 0 ? p : 1], mejor_len, nc, (double)T, (double)hmin, (double)hmax, (double)w0,
             (double)l, (double)pk[mejor_i0], (double)pk[b], (double)pitch_m, n, (double)hz, kdtxt,
             (double)(1.4f * 7.7f / w0), (double)(1.4f * 12.9f / w0));
}

static void imu_tick(void)
{
    imu_robot_t r;
    if (!imu_robot(&r)) return;
    if (r.pitch < g_pitch_min) g_pitch_min = r.pitch;
    if (r.pitch > g_pitch_max) g_pitch_max = r.pitch;
    /* (fase 19) pendulo: una muestra por informe NUEVO del giroscopo */
    if (g_pend_activa) {
        if (r.t_gyro_m_us != g_pend_ult_us && g_pend_n < PEND_N) {
            g_pend_ult_us = r.t_gyro_m_us;
            g_pend_t[g_pend_n]  = (float)(r.t_gyro_m_us - g_pend_t0_us) / 1e6f;
            g_pend_gy[g_pend_n] = r.gy;
            g_pend_pitch_s += r.pitch;
            g_pend_n++;
        }
        if (esp_timer_get_time() >= g_pend_fin_us) {
            g_pend_activa = false;
            pend_analizar();
        }
    }
    if (!g_cap_activa) return;

    const float g[3] = { r.gx, r.gy, r.gz };
    for (int k = 0; k < 3; k++) if (fabsf(g[k]) > fabsf(g_cap_pico[k])) g_cap_pico[k] = g[k];
    if (esp_timer_get_time() < g_cap_fin_us) return;

    g_cap_activa = false;
    const imu_robot_t &a = g_cap_ini;
    /* UNA linea: los tres angulos de la postura final, lo que han cambiado
     * desde que se pulso u, y las tres velocidades (el pico con signo de la
     * ventana: en una postura quieta el giroscopo da ~0, el signo se ve
     * mientras se inclina). */
    /* (fase 18) el cambio de yaw por el camino corto (puede cruzar +-180) */
    float dyaw = g_cap_ini_ok ? (r.yaw - a.yaw) : 0.0f;
    while (dyaw > 180.0f) dyaw -= 360.0f;
    while (dyaw < -180.0f) dyaw += 360.0f;
    ESP_LOGW(TAG, "IMU u %" PRIu32 " | FINAL pitch %+.1f roll %+.1f yaw %+.1f gr | CAMBIO pitch %+.1f roll %+.1f gr"
                  " | PICO gx %+.3f gy %+.3f gz %+.3f rad/s | montaje IMU %d gr | esperado: morro abajo -> pitch + y gy +;"
                  " ladeado a la izquierda -> roll - y gx - | CAMBIO yaw %+.1f gr yaw_g %+.1f gr | esperado (fase 18):"
                  " girado a SU izquierda (antihorario visto desde arriba) -> yaw + y gz +",
             g_cap_n, (double)r.pitch, (double)r.roll, (double)r.yaw,
             g_cap_ini_ok ? (double)(r.pitch - a.pitch) : 0.0, g_cap_ini_ok ? (double)(r.roll - a.roll) : 0.0,
             (double)g_cap_pico[0], (double)g_cap_pico[1], (double)g_cap_pico[2], (int)IMU_GIRO_MONTAJE_GRADOS,
             (double)dyaw, g_cap_ini_ok ? (double)(r.yaw_g - a.yaw_g) : 0.0);
}

/* (fase 14) Linea EQ: cada 100 ms mientras la ley manda. Copia y vacia la
 * ventana EQV bajo mux_lazo (como recoger_ventana con VENT). */
static void eq_linea(void)
{
    static uint32_t n_linea = 0;
    static int64_t  t0_visto = -1;
    eqv_t v;
    portENTER_CRITICAL(&mux_lazo);
    v = EQV;
    memset(&EQV, 0, sizeof(EQV));
    portEXIT_CRITICAL(&mux_lazo);
    if (v.n == 0) return;
    const int64_t t0 = g_eq_t0_us;
    if (t0 != t0_visto) { t0_visto = t0; n_linea = 0; }   /* la cuenta empieza en cada entrada */
    n_linea++;
    const float nn = (float)v.n;
    ESP_LOGI(TAG, "EQ n %" PRIu32 " | t %.1f s | Kp %.1f Kd %.2f Kv %.2f | th0 %+.2f | err %+.2f [%+.2f %+.2f] gr | "
                  "gy %+.3f rad/s | u %+.2f [%+.2f %+.2f] V techo %.2f sat %" PRIu32 " | ws %+.1f rad/s | "
                  "av FOC1 %+.0f FOC2 %+.0f gr | cruces %" PRIu32 " | imu edad max %" PRIu32 " ms | "
                  "dt max %" PRIu32 " us calc max %" PRIu32 " us | bat %.2f V | imu %d Hz muestra max %.1f ms | "
                  "x %+.1f xref %+.1f cm dx max %.1f | pos %s %.2f int %+5.2f th0 tope %" PRIu32 " | seg %" PRIu32 " | v %+5.1f cm/s | "
                  "comp %s Uf %.2f V uc %+.3f act %.0f %% | vel %s | rumbo %s psi %+.1f ref %+.1f e %+.1f max %.1f gr | "
                  "ug rms %.2f [%+.2f %+.2f] V tope %" PRIu32 " presu %" PRIu32 " | Kpsi %.1f Kr %.2f | "
                  "ALT %s lam %.2f th0b %+.2f seg %" PRIu32 " | GIRO %" PRIu32 " | T %" PRIu32,
             n_linea, (double)((esp_timer_get_time() - t0) / 1e6), (double)EQ_KP[g_eq_kp_idx],
             (double)g_eq_kd_v, (double)EQ_KV[g_eq_kv_idx], (double)g_eq_th0_gr,
             (double)(v.err_sum / nn), (double)v.err_min, (double)v.err_max, (double)(v.gy_sum / nn),
             (double)(v.u_sum / nn), (double)v.u_min, (double)v.u_max, (double)v.techo, v.n_sat,
             (double)(v.ws_sum / nn), (double)v.av[0], (double)v.av[1], v.cruces, v.edad_max_us / 1000u,
             v.dt_max, v.calc_max, (double)g_bat_ultima, IMU_HZ_ESC[g_imu_hz_aplicada],
             (double)v.muestra_max_us / 1000.0,
             (double)v.x_cm, (double)v.xref_cm, (double)v.dx_max_cm,
             g_pos_on ? "Kx" : "auto", (double)(g_pos_on ? EQ_KX[g_pos_kx_idx] : EQ_TRIM[g_eq_trim_idx]),
             (double)s_pos_int_gr, v.n_th0_tope,
             (SEG.estado == 1) ? SEG.k : (uint32_t)0, (double)s_pos_v_filt_cms,
             g_f17_comp_on ? "on" : "off", (double)g_f17_uf_v, (double)(v.uc_sum / nn),
             (double)(100.0f * (float)v.n_comp / nn), g_f17_vel10 ? "10p" : "lib",
             g_eq_giro_on ? GIRO_FUENTE_TXT[s_giro_fuente] : "off",          /* (fase 18) */
             (double)v.psi, (double)v.ref, (double)v.e_psi, (double)v.e_psi_max,
             (double)sqrtf(v.ug_sum2 / nn), (double)v.ug_min, (double)v.ug_max, v.n_gtope, v.n_gpresu,
             (double)EQ_GIRO_KPSI[g_giro_kpsi_idx], (double)EQ_GIRO_KR[g_giro_kr_idx],
             g_alt_rampa_activa ? "RAMPA" : (g_alt_post >= 0 ? ALT_NOMBRE[g_alt_post] : "INTERMEDIA"),   /* (fase 19) */
             (double)g_alt_lambda, (double)(g_pos_on ? g_pos_th0_base : g_eq_th0_ref),
             (ALS.estado != 0) ? ALS.k : (uint32_t)0,
             (GIR.estado != 0) ? GIR.k : (uint32_t)0,
             (PUL.estado == 1) ? PUL.k : (uint32_t)0);
}

static void informar(uint32_t n, int64_t ventana_us, esp_reset_reason_t motivo, float bat, const bat_lectura_t *l)
{
    vent_t v;
    uint32_t pasadas;
    recoger_ventana(&v, &pasadas);
    (void)pasadas;                     /* el total de pasadas va en el resumen final */
    imu_est_t im;
    recoger_imu(&im);
    const bno08x_hal_spi_stats_t *st = bno08x_hal_spi_stats();

    /* Ritmo de la IMU de ESTA ventana: el contador de informes es acumulado, asi
     * que se calcula con la diferencia entre dos informes consecutivos. */
    static uint32_t rv_prev = 0;
    const float hz_imu = (ventana_us > 0) ? (float)(im.rv_total - rv_prev) * 1e6f / (float)ventana_us : 0.0f;
    rv_prev = im.rv_total;

    const float hz = (ventana_us > 0) ? (float)v.n * 1e6f / (float)ventana_us : 0.0f;
    const uint32_t periodo_us = (uint32_t)PERIODO_MS[g_periodo] * 1000u;
    const uint32_t calc = v.calc_max;
    const char *cabe = (calc <= (uint32_t)(MARGEN_CABE * periodo_us)) ? "CABE"
                     : (calc <= periodo_us ? "JUSTO" : "NO CABE");

    /* ---- linea A: motores, lazo y el desglose del tiempo ---- */
    ESP_LOGI(TAG, "A n %" PRIu32 " | t %.1f s | %s | lazo %d ms (%d Hz) %s%s | Uq max %.1f V%s%s%s"
                  "| CALCULO max %" PRIu32 " us (%.0f %% de T) | DESGLOSE max us: i2c1 %" PRIu32 " lf1 %" PRIu32
                  " mv1 %" PRIu32 " | i2c2 %" PRIu32 " lf2 %" PRIu32 " mv2 %" PRIu32 " | resto %" PRIu32
                  " | dt max %" PRIu32 " | no caben (T / 0,8T): %" PRIu32 "/%" PRIu32 " de %" PRIu32
                  " | lazo medio %.0f Hz | largas %" PRIu32 " | EQ %s",
             n, (double)(esp_timer_get_time() / 1e6), NOMBRE_ESTADO[g_estado], PERIODO_MS[g_periodo],
             1000 / PERIODO_MS[g_periodo], v.n ? "" : "SIN PASADAS DE LAZO ",
             cabe, (double)UQ_ESCALON[g_escalon],
             g_pico_queda_s > 0 ? " PICO" : "", g_ensayo ? " ENSAYO" : "", g_bloqueo ? " BLOQUEO " : " ",
             calc, 100.0f * (float)calc / (float)periodo_us,
             v.i2c_max[0], v.lf_max[0], v.mv_max[0], v.i2c_max[1], v.lf_max[1], v.mv_max[1],
             v.resto_max, v.dt_max, v.sobre_T, v.sobre_08T, v.n, (double)hz, v.pasada_larga,
             g_eq ? "si" : "no");

    /* ---- (robot) linea M: lo que hacen los motores en la ventana (R4). pos =
     * giro del eje respecto a donde estaba al pulsar g (grados de eje, con el
     * sentido calibrado): media [min max] del segundo. |Uq| = la tension que
     * el lazo ha tenido que poner (media y maxima del segundo). P y periodo
     * en vigor van en la misma linea: un registro tiene que decir con que
     * configuracion se tomo. ---- */
    if (v.n > 0) {
        const float k = RAD_A_GRADOS;
        ESP_LOGI(TAG, "M n %" PRIu32 " | lazo %d ms P %.2f Uq max %.1f V | M1 pos %+.2f [%+.2f %+.2f] gr |Uq| %.2f max %.2f V"
                      " | M2 pos %+.2f [%+.2f %+.2f] gr |Uq| %.2f max %.2f V | patas L %d R %d us",
                 n, PERIODO_MS[g_periodo], (double)P_VEL_ESCALON[g_p_idx], (double)UQ_ESCALON[g_escalon],
                 (double)(v.pos_sum[0] / v.n * k), (double)(v.pos_min[0] * k), (double)(v.pos_max[0] * k),
                 (double)(v.uq_sum[0] / v.n), (double)v.uq_max[0],
                 (double)(v.pos_sum[1] / v.n * k), (double)(v.pos_min[1] * k), (double)(v.pos_max[1] * k),
                 (double)(v.uq_sum[1] / v.n), (double)v.uq_max[1],
                 SERVO_EST[0].activo ? SERVO_EST[0].actual_us : 0, SERVO_EST[1].activo ? SERVO_EST[1].actual_us : 0);
    }

    /* ---- linea B: sensores, servos, bateria y contadores ---- */
    /* (fase 12) el campo bat imprime la tension; en la fase 11 iba vacio si la
     * lectura era buena y habia que reconstruirla desde el pin */
    char bat_txt[16];
    if (isnan(bat)) snprintf(bat_txt, sizeof(bat_txt), "%s", l->error ? "ERROR" : "SATURADA");
    else            snprintf(bat_txt, sizeof(bat_txt), "%.2f V", (double)bat);

    /* (robot) linea I: la IMU en los ejes del robot (R2), con el pitch
     * minimo y maximo de la ventana (muestreado cada 10 ms por imu_tick()). */
    imu_robot_t ir;
    static uint32_t gyro_prev = 0;
    const float hz_gyro = (ventana_us > 0) ? (float)(im.gyro_total - gyro_prev) * 1e6f / (float)ventana_us : 0.0f;
    gyro_prev = im.gyro_total;
    if (imu_robot(&ir)) {
        ESP_LOGI(TAG, "I n %" PRIu32 " | pitch %+.2f [%+.2f %+.2f] roll %+.2f yaw %+.1f gr | gx %+.3f gy %+.3f gz %+.3f rad/s"
                      " | giro %.1f Hz | montaje IMU %d gr | yaw_g %+.2f gr | rv acc %.1f gr cal %d",
                 n, (double)ir.pitch, (double)g_pitch_min, (double)g_pitch_max, (double)ir.roll, (double)ir.yaw,
                 (double)ir.gx, (double)ir.gy, (double)ir.gz, (double)hz_gyro, (int)IMU_GIRO_MONTAJE_GRADOS,
                 (double)ir.yaw_g, (double)ir.rv_acc, ir.rv_cal);   /* (fase 18) deriva del yaw: R1 de la cabecera */
    } else {
        ESP_LOGI(TAG, "I n %" PRIu32 " | IMU SIN DATOS | montaje IMU %d gr", n, (int)IMU_GIRO_MONTAJE_GRADOS);
    }
    g_pitch_min = 999.0f;
    g_pitch_max = -999.0f;
    ESP_LOGI(TAG, "B n %" PRIu32 " | ENC1 %+9.2f gr err %" PRIu32 " | ENC2 %+9.2f gr err %" PRIu32
                  " | IMU %.1f Hz (pedidos %d) huecos %" PRIu32 " desc %" PRIu32 " BAD_SN %" PRIu32 "(%" PRIu32
                  ") lat max %" PRIu32 " us (1 s) arr %" PRIu32 " us bno lat %" PRId32 "..%" PRId32 " us inval %" PRIu32
                  " | servos S1 %d us S2 %d us %s err LEDC %" PRIu32 "/%" PRIu32
                  " f %" PRIu32 " Hz | bat %s | bat min/max %.2f/%.2f V pin %d mV sat %" PRIu32
                  " err %" PRIu32 " | vig 0x36 %" PRIu32 "/%" PRIu32 " de %" PRIu32
                  " | cortes %" PRIu32 " | marcas %" PRIu32 " teclas %" PRIu32 " desc %" PRIu32
                  " | heap %" PRIu32 " | nvs %s arr %" PRIu32 " apag %s | reset %d (%s)",
             n, (double)(enc1.getAngle() * RAD_A_GRADOS), enc1.errores,
             (double)(enc2.getAngle() * RAD_A_GRADOS), enc2.errores,
             (double)hz_imu, IMU_HZ_ESC[g_imu_hz_aplicada], im.huecos, st->frames_dropped, im.bad_sn_total,
             im.bad_sn_tras_1o, im.lat_max_us, im.lat_max_arr_us,
             im.bno_lat_n ? im.bno_lat_min_us : (int32_t)0, im.bno_lat_n ? im.bno_lat_max_us : (int32_t)0,
             im.muestra_invalida,
             SERVO_EST[0].actual_us, SERVO_EST[1].actual_us,
             (SERVO_EST[0].modo == SERVO_LENTO || SERVO_EST[1].modo == SERVO_LENTO) ? "lento" :
             ((SERVO_EST[0].modo == SERVO_RAPIDO || SERVO_EST[1].modo == SERVO_RAPIDO) ? "rapido" : "parado"),
             SERVO_EST[0].err_ledc, SERVO_EST[1].err_ledc, g_ledc_ok ? ledc_get_freq(SERVO_MODO, SERVO_TIMER) : 0u,
             bat_txt,
             (double)g_bat_min, (double)g_bat_max, l->mv_pin, g_bat_sat, g_bat_err,
             g_vig_0x36[0], g_vig_0x36[1], g_vig_tandas,
             g_cortes, g_marcas, g_teclas, g_descartados, esp_get_minimum_free_heap_size(),
             g_prod_ok ? "OK" : "NO", g_arranques,
             g_apagado_en_marcha == 1 ? "LAZO" : (g_apagado_en_marcha == 0 ? "parado" : "?"),
             (int)motivo, nombre_reset(motivo));
}

static void enviar(orden_t o)
{
    if (xQueueSend(q_orden, &o, 0) != pdTRUE) {
        ESP_LOGW(TAG, "cola de ordenes llena: tecla perdida, repitela");
    }
}

static void ayuda(void)
{
    ESP_LOGI(TAG, "TECLAS: i ARMAR | c CALIBRAR initFOC los dos (RUEDAS EN EL AIRE) | k grabar en la NVS lo medido con c | "
                  "n grabar NVS fase 10 / N borrar NVS (motores parados) | g ARRANQUE DE PRODUCCION (con "
                  "la NVS) + LAZO | t periodo (arranca en 3 ms; 3/5/1/2 ms) | a objetivo 0/+20 grados | "
                  "+/- Uq max (2,0/2,8/4,2 V) | b ENSAYO 10 MIN | 1 / 2 BLOQUEO de FOC1 / FOC2 (3 s, 2,8 V) | "
                  "s patas enganchar (nominal L 1424 / R 1571 us) / soltar | v barrido lento de limite a limite | "
                  "u PRUEBA DE SIGNOS DE LA IMU | x PRUEBA DEL ENCODER (una vuelta de cada rueda) | l MEDIR TABLA DEL ENCODER / L grabarla | z vigilante I2C ON/OFF | "
                  "m MARCA | j resumen | P P panico de prueba (motores parados) | ESPACIO parar motores (las patas siguen "
                  "sujetas) | h ayuda");
    ESP_LOGI(TAG, "TECLAS EQUILIBRIO (fase 14): r SIGNOS DE LAS RUEDAS (en ARMADO: rodar el robot 10 cm adelante en 3 s) | "
                  "e THETA0 (1 s quieto en el punto en que no pesa) | q ENTRAR / SALIR del equilibrio | f/F Kp sube/baja | "
                  "d/D Kd sube/baja | y/Y Kv sube/baja | A theta0 automatico 0/0,2/0,4/0,8 | G sujecion de rumbo si/no | orden: i, s, g, e, q (los signos de las ruedas ya van fijos: r solo los comprueba) | en equilibrio solo valen ESPACIO, q, "
                  "f F d D y Y, m, j, u, z, h | ESPACIO baja los EN de los drivers desde el teclado");
    ESP_LOGI(TAG, "TECLAS FASE 19 (la altura) | < baja una postura, > sube una (BAJA / NOMINAL / ALTA; con las patas "
                  "enganchadas: en REPOSO/ARMADO o EN EQUILIBRIO) | * tiempo de la rampa 1/2/3/4 s de baja a alta (arranca en "
                  "2) | / tabla de theta0 y Kd APAGADA / SALTO / INTERPOLA (arranca en SALTO) y la imprime | e EN EQUILIBRIO: "
                  "mide el theta0 de la postura (1 s, no cambia nada) | = quieto de 30 s en la postura (en equilibrio) | 7 "
                  "pendulo colgado 12 s (motores sin par, robot boca abajo) | ESPACIO congela la rampa");
    ESP_LOGI(TAG, "TECLAS FASE 18 (rumbo mandado) | en equilibrio: 0 rumbo de entrada | 3 +15 gr (a SU izquierda) | "
                  "4 -15 gr (derecha) | 5 +45 gr (izquierda) | 6 -45 gr (derecha): un escalon es la diferencia entre dos "
                  "(30 gr = 4 y luego 3; 90 gr = 6 y luego 5) | C/V Kpsi sube/baja | . / , Kr sube/baja | G sujecion "
                  "si/no | fuera: I fuente del rumbo (IMU / GIROSCOPO / RUEDAS) | Z hasta GIRO y M: signo del giro EN EL AIRE");
    ESP_LOGI(TAG, "TECLAS FASE 15 (el rebote): H tasa de la IMU 100/200/400 Hz (FUERA del equilibrio; la linea B dice "
                  "la real) | T PULSO de par en equilibrio (+A V a las dos ruedas 150 ms, registro de 4 s, linea EQ T) | "
                  "U amplitud del pulso 0,5/1,0/1,5/2,0 V (arranca en 0,5) | Kd ya sube hasta 6,0 con d");
    ESP_LOGI(TAG, "TECLAS FASE 16 (quedarse quieto): X termino de posicion si/no (apaga / devuelve el theta0 automatico) | "
                  "K/J Kx sube/baja (0,01..0,4 gr/cm, arranca en 0,02) | B factor de Kxd 1/0/0,5 del critico | "
                  "S signo del termino (solo FUERA del equilibrio) | R xref = aqui | E escalon: xref = x + 5 cm "
                  "(con el termino encendido; linea EQ POS) | el pulso T tambien abre un seguimiento EQ POS de 10 s");
    ESP_LOGI(TAG, "TECLAS FASE 17 (friccion y estimador): Z rueda del ensayo de arranque FOC1 / FOC2 / LAS DOS | "
                  "M ensayo de arranque (en LAZO, fuera del equilibrio; lineas ARR) | O compensacion de friccion si/no | "
                  "8 / 9 U_f baja / sube 20 mV | W estimador de wrel: libreria (0,05 s) / dx/dt 10 pasadas");
}

/* Fallo DELIBERADO para el ensayo de la red de seguridad (fase 12, criterio
 * 4 sustituido). Escribe en la direccion 0, que en el ESP32-S3 no es memoria
 * escribible: la CPU salta con una excepcion y entra el manejador de panico de
 * ESP-IDF. La direccion se lee de una variable volatil para que el compilador
 * no pueda sustituir la escritura por otra cosa al ver un puntero nulo, y la
 * funcion es noinline para que salga CON SU NOMBRE en el backtrace. */
static volatile uintptr_t s_dir_panico = 0;

static void __attribute__((noinline)) panico_de_prueba(void)
{
    volatile uint32_t *const p = (volatile uint32_t *)s_dir_panico;
    *p = 0xDEADBEEFu;                         /* <- AQUI tiene que senalar el backtrace */
}

static void tecla_panico(void)
{
    static int64_t t_primera = 0;
    const int est = g_estado;
    if (est == EST_LAZO || est == EST_ARRANCANDO) {
        ESP_LOGW(TAG, "PANICO DE PRUEBA rechazado: solo con los motores DESHABILITADOS (ESPACIO primero). "
                      "En un panico el MCPWM seguiria sacando la ultima Uq hasta el reinicio");
        t_primera = 0;
        return;
    }
    const int64_t ahora = esp_timer_get_time();
    const int64_t dt = ahora - t_primera;
    if (t_primera == 0 || dt < (int64_t)PANICO_SEPARACION_MS * 1000 || dt > (int64_t)PANICO_VENTANA_MS * 1000) {
        t_primera = ahora;
        ESP_LOGW(TAG, "PANICO DE PRUEBA: pulsa P OTRA VEZ antes de %d s para provocarlo (la placa se reiniciara)",
                 PANICO_VENTANA_MS / 1000);
        return;
    }
    /* Servos sin pulso antes de caer (los motores ya estan deshabilitados) */
    for (int i = 0; i < 2; i++) { SERVO_EST[i].activo = false; SERVO_EST[i].modo = SERVO_PARADO; servo_aplicar(i); }
    ESP_LOGE(TAG, "PANICO DE PRUEBA EN 1 s: escritura deliberada en la direccion 0 desde panico_de_prueba(). "
                  "Tiene que salir 'Guru Meditation Error', los registros y un Backtrace que el monitor traduce a "
                  "funcion y linea; despues, reinicio y 'reset 4 (PANIC)' en cada linea. Arranque n. %" PRIu32,
             g_arranques);
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(1000));          /* que el texto salga entero por el USB */
    panico_de_prueba();
}

static void tecla(char c)
{
    g_teclas++;
    switch (c) {
    case 'i': enviar(ORD_ARMAR); break;
    case 'g': enviar(ORD_ARRANCAR); break;
    case 'a': enviar(ORD_OBJ); break;
    case '+': enviar(ORD_SUBIR); break;
    case '-': enviar(ORD_BAJAR); break;
    case 't': enviar(ORD_PERIODO); break;
    case 'b': enviar(ORD_ENSAYO); break;
    case 's': enviar(ORD_SERVO_ENGANCHAR); break;
    case 'v': enviar(ORD_SERVO_LENTO); break;
    case 'w': enviar(ORD_SERVO_RAPIDO); break;
    case 'z': enviar(ORD_VIGILANTE); break;
    case '1': enviar(ORD_BLOQUEO1); break;
    case '2': enviar(ORD_BLOQUEO2); break;
    case 'n': enviar(ORD_GRABAR_NVS); break;
    case 'N': enviar(ORD_BORRAR_NVS); break;
    case 'c': enviar(ORD_CALIBRAR); break;       /* (robot) */
    case 'k': enviar(ORD_GRABAR_CAL); break;     /* (robot) */
    case 'u': tecla_captura(); break;            /* (robot) */
    case 'x': enviar(ORD_LINEALIDAD); break;     /* (robot) */
    case 'l': enviar(ORD_MEDIR_TABLA); break;    /* (robot) */
    case 'L': enviar(ORD_GRABAR_TABLA); break;   /* (robot) */
    case 'P': tecla_panico(); break;
    case 'p': enviar(ORD_P_BAJA); break;
    case 'o': enviar(ORD_P_SUBE); break;
    /* (fase 14) modo equilibrio: por la cola de ordenes, como las demas */
    case 'r': enviar(ORD_EQ_SIGNOS); break;
    case 'e': enviar(ORD_EQ_TH0); break;
    case 'q': enviar(ORD_EQ_Q); break;
    case 'f': enviar(ORD_EQ_KP_SUBE); break;
    case 'F': enviar(ORD_EQ_KP_BAJA); break;
    case 'd': enviar(ORD_EQ_KD_SUBE); break;
    case 'D': enviar(ORD_EQ_KD_BAJA); break;
    case 'y': enviar(ORD_EQ_KV_SUBE); break;
    case 'Y': enviar(ORD_EQ_KV_BAJA); break;
    case 'A':
        /* (27/10/2026) theta0 automatico: 0 -> 0,2 -> 0,4 -> 0,8 -> 0. Solo
         * cambia un indice que el lazo lee (un int: escritura atomica). */
        g_eq_trim_idx = (g_eq_trim_idx + 1) % EQ_N_TRIM;
        ESP_LOGW(TAG, "EQ auto-th0 | %.1f gr/s por rad/s%s", (double)EQ_TRIM[g_eq_trim_idx],
                 EQ_TRIM[g_eq_trim_idx] > 0.0f ? "" : " (APAGADO)");
        break;
    case 'T': enviar(ORD_EQ_PULSO); break;       /* (fase 15) pulso de par (en equilibrio) */
    case 'U':
        /* (fase 15) amplitud del pulso T: 0,5 -> 1,0 -> 1,5 -> 2,0 -> 0,5 V.
         * Solo cambia un indice (escritura atomica); un pulso en marcha
         * conserva la suya. */
        g_pulso_idx = (g_pulso_idx + 1) % EQ_N_PULSO;
        ESP_LOGW(TAG, "EQ pulso | amplitud %+.1f V durante %d ms (T lo dispara, solo en equilibrio)",
                 (double)EQ_PULSO_V[g_pulso_idx], EQ_PULSO_MS);
        break;
    case 'H':
        /* (fase 15) tasa de la IMU: 100 -> 200 -> 400 -> 100 Hz. Fuera del
         * equilibrio: la reconfiguracion para los informes unos ms y la ley
         * cortaria por IMU vieja. La aplica la tarea de la IMU. */
        if (g_eq) {
            ESP_LOGW(TAG, "IMU tasa RECHAZADO: no se cambia en equilibrio; sal con q, pulsa H y vuelve a entrar");
        } else {
            const int sig = (g_imu_hz_aplicada + 1) % IMU_N_HZ;
            g_imu_hz_pedida = sig;
            ESP_LOGW(TAG, "IMU tasa | pedida %d Hz (ahora %d); la aplica la tarea de la IMU, espera la linea 'IMU tasa ... OK'",
                     IMU_HZ_ESC[sig], IMU_HZ_ESC[g_imu_hz_aplicada]);
        }
        break;
    case 'G':
        g_eq_giro_on = !g_eq_giro_on;
        ESP_LOGW(TAG, "EQ rumbo | sujecion de rumbo %s", g_eq_giro_on ? "ENCENDIDA" : "APAGADA");
        break;
    /* (fase 16) termino de posicion. El teclado solo cambia indices, el
     * estado pedido o un contador; lo que depende de la x lo aplica el lazo. */
    case 'X':
        g_pos_pedido = !g_pos_pedido;
        if (g_eq) {
            ESP_LOGW(TAG, "EQ pos | pedido %s (lo aplica el lazo: espera la linea 'EQ pos | termino de posicion ...')",
                     g_pos_pedido ? "ENCENDER el termino de posicion" : "APAGAR el termino de posicion");
        } else {
            ESP_LOGW(TAG, "EQ pos | %s al entrar con q (xref = donde entra, th0 base = el th0 de ese momento)",
                     g_pos_pedido ? "termino de posicion ENCENDIDO" : "termino de posicion APAGADO (th0 automatico)");
        }
        break;
    case 'K':
    case 'J': {
        const int k = g_pos_kx_idx + (c == 'K' ? 1 : -1);
        if (k >= 0 && k < EQ_N_KX) g_pos_kx_idx = k;
        /* (fase 16) si el termino esta apagado, Kx no hace nada: decirlo, que
         * una sesion entera se ha perdido cambiando Kx con el th0 automatico */
        if (!g_pos_pedido) {
            ESP_LOGW(TAG, "EQ pos ganancias | OJO: el termino de posicion esta APAGADO (la linea viva dice "
                          "'th0 auto'): Kx no hace nada hasta que pulses X");
        }
        ESP_LOGW(TAG, "EQ pos ganancias | Kx %.2f gr/cm Kxd %.3f gr/(cm/s) (factor %.1f del critico; = +%.2f V/(rad/s) "
                      "sobre Kv) | signo %+d%s",
                 (double)EQ_KX[g_pos_kx_idx], (double)pos_kxd_actual(), (double)EQ_KXD_FACTOR[g_pos_kxd_idx],
                 (double)pos_kxd_como_kv(), (int)g_pos_signo,
                 (k < 0 || k >= EQ_N_KX) ? (c == 'K' ? " | ya estaba en el tope" : " | ya estaba en el suelo") : "");
        break;
    }
    case 'B':
        g_pos_kxd_idx = (g_pos_kxd_idx + 1) % EQ_N_KXD;
        if (!g_pos_pedido) {
            ESP_LOGW(TAG, "EQ pos ganancias | OJO: el termino de posicion esta APAGADO: Kxd no hace nada hasta que pulses X");
        }
        ESP_LOGW(TAG, "EQ pos ganancias | Kx %.2f gr/cm Kxd %.3f gr/(cm/s) (factor %.1f del critico; = +%.2f V/(rad/s) "
                      "sobre Kv) | signo %+d",
                 (double)EQ_KX[g_pos_kx_idx], (double)pos_kxd_actual(), (double)EQ_KXD_FACTOR[g_pos_kxd_idx],
                 (double)pos_kxd_como_kv(), (int)g_pos_signo);
        break;
    case 'S':
        if (g_eq) {
            ESP_LOGW(TAG, "EQ S RECHAZADO: el signo del termino de posicion solo se cambia fuera del equilibrio "
                          "(sal con q o ESPACIO)");
        } else {
            g_pos_signo = -g_pos_signo;
            ESP_LOGW(TAG, "EQ pos ganancias | Kx %.2f gr/cm Kxd %.3f gr/(cm/s) (factor %.1f del critico; = +%.2f V/(rad/s) "
                          "sobre Kv) | signo %+d (CAMBIADO)",
                     (double)EQ_KX[g_pos_kx_idx], (double)pos_kxd_actual(), (double)EQ_KXD_FACTOR[g_pos_kxd_idx],
                     (double)pos_kxd_como_kv(), (int)g_pos_signo);
        }
        break;
    case 'R':
        if (!g_eq) ESP_LOGW(TAG, "EQ R RECHAZADO: x_ref solo se fija en equilibrio (al entrar ya se fija sola)");
        else if (SEG.estado != 0) ESP_LOGW(TAG, "EQ R RECHAZADO: %s", texto_eq_rechazo(EQRZ_POS_SEG));
        else g_pos_ref_pide = g_pos_ref_pide + 1;
        break;
    case 'E':
        if (!g_eq)                ESP_LOGW(TAG, "EQ E RECHAZADO: el escalon solo va en equilibrio (q primero)");
        else if (!g_pos_on)       ESP_LOGW(TAG, "EQ E RECHAZADO: %s", texto_eq_rechazo(EQRZ_POS_OFF));
        else if (SEG.estado != 0) ESP_LOGW(TAG, "EQ E RECHAZADO: %s", texto_eq_rechazo(EQRZ_POS_SEG));
        else g_pos_esc_pide = g_pos_esc_pide + 1;
        break;
    /* (fase 17) friccion y estimador. Z y M: ensayo de arranque (M va por la
     * cola de ordenes: lo arranca el lazo). O, 8, 9 y W solo cambian un valor
     * que el lazo lee (int / float: escritura atomica) y valen dentro y fuera
     * del equilibrio; cada linea EQ dice la configuracion en vigor. */
    case 'Z':
        if (ARR.activo) {
            ESP_LOGW(TAG, "ARR rueda RECHAZADO: hay un ensayo de arranque en marcha (espera a ARR FIN o ESPACIO)");
        } else {
            g_arr_obj = (g_arr_obj + 1) % ARR_N_OBJ;
            ESP_LOGW(TAG, "ARR rueda | %s (%s) | M lanza la serie", ARR_NOMBRE[g_arr_obj],
                     g_arr_obj == ARR_OBJ_LAS_DOS ? "EN EL SUELO: robot de pie, la mano encima, nada delante"
                     : g_arr_obj == ARR_OBJ_GIRO  ? "EN EL AIRE: robot sobre los libros, las dos ruedas libres; rampa 1 = "
                                                    "u_giro + (FOC1 adelante, FOC2 atras): mira que rueda va ADELANTE"
                                                  : "EN EL AIRE: robot sobre los libros, rueda libre");
        }
        break;
    case 'M': enviar(ORD_ARR); break;
    case 'O':
        g_f17_comp_on = !g_f17_comp_on;
        ESP_LOGW(TAG, "F17 comp | compensacion de friccion %s | U_f %.3f V%s | zona muerta %.3f / %.3f rad/s",
                 g_f17_comp_on ? "ENCENDIDA" : "APAGADA", (double)g_f17_uf_v,
                 g_f17_uf_auto ? " (de la serie ARR en el suelo)" : " (a mano)",
                 (double)F17_ZM_ENTRA_RAD_S, (double)F17_ZM_SALE_RAD_S);
        break;
    case '8':
    case '9': {
        float uf = g_f17_uf_v + (c == '9' ? F17_UF_PASO_V : -F17_UF_PASO_V);
        if (uf < 0.0f) uf = 0.0f;
        if (uf > F17_UF_MAX_V) uf = F17_UF_MAX_V;
        uf = roundf(uf / F17_UF_PASO_V) * F17_UF_PASO_V;   /* sin arrastrar el error de las sumas */
        g_f17_uf_v = uf;
        g_f17_uf_auto = 0;
        ESP_LOGW(TAG, "F17 comp | U_f %.3f V (a mano) | compensacion %s", (double)uf,
                 g_f17_comp_on ? "ENCENDIDA" : "APAGADA (O la enciende)");
        break;
    }
    case 'W':
        g_f17_vel10 = !g_f17_vel10;
        ESP_LOGW(TAG, "F17 vel | estimador de wrel del termino Kv: %s",
                 g_f17_vel10 ? "dx/dt sobre 10 pasadas (~36 ms)" : "libreria (filtro 0,05 s)");
        break;
    case ' ':
        /* (fase 14) PARADA QUE NO DEPENDE DEL LAZO (26 par. 5): los EN de los
         * dos drivers a 0 AQUI, desde la tarea de teclado, antes de mandar la
         * orden. Sin EN el driver deja las tres fases al aire (sin par) aunque
         * el lazo siga calculando o se haya quedado colgado. Despues ORD_PARAR
         * hace lo de siempre (parar_todo) y cierra el equilibrio. En REPOSO
         * los EN no son salidas todavia y no se tocan (REPOSO de la cabecera). */
        if (g_estado != EST_REPOSO) {
            gpio_set_level((gpio_num_t)FOC[0].en, 0);
            gpio_set_level((gpio_num_t)FOC[1].en, 0);
        }
        enviar(ORD_PARAR);
        break;
    /* (fase 18, cabecera R3) RUMBO MANDADO. El teclado solo comprueba y deja
     * el desfase pedido y un contador; el lazo lo aplica en su pasada. */
    case '0':
    case '3':
    case '4':
    case '5':
    case '6': {
        const int off = (c == '3') ? 15 : (c == '4') ? -15 : (c == '5') ? 45 : (c == '6') ? -45 : 0;
        g_giro_tecla = c;
        if (!g_eq) {
            ESP_LOGW(TAG, "EQ %c RECHAZADO: el rumbo solo se manda en equilibrio (q primero); al entrar, la referencia "
                          "es el rumbo de entrada", c);
        } else if (!g_eq_giro_on) {
            ESP_LOGW(TAG, "EQ %c RECHAZADO: %s", c, texto_eq_rechazo(EQRZ_GIRO_OFF));
        } else if (GIR.estado == 1) {
            ESP_LOGW(TAG, "EQ %c RECHAZADO: %s", c, texto_eq_rechazo(EQRZ_GIRO_SEG));
        } else {
            g_giro_off_pedido = off;
            g_giro_off_pide = g_giro_off_pide + 1;
            ESP_LOGW(TAG, "EQ giro pedido | desfase %+d gr respecto al rumbo de entrada (%s); lo aplica el lazo: espera "
                          "la linea 'EQ giro ref'", off,
                     off > 0 ? "a SU izquierda" : (off < 0 ? "a SU derecha" : "volver al de entrada"));
        }
        break;
    }
    case 'C':
    case 'V': {
        const int k = g_giro_kpsi_idx + (c == 'C' ? 1 : -1);
        const bool fuera = (k < 0 || k >= EQ_N_KPSI);
        if (!fuera) g_giro_kpsi_idx = k;
        ESP_LOGW(TAG, "EQ giro ganancias | Kpsi %.1f V/rad (%.3f V por gr) Kr %.2f V/(rad/s) | fuente %s | signo %+d | "
                      "tope %.1f V%s", (double)EQ_GIRO_KPSI[g_giro_kpsi_idx],
                 (double)(EQ_GIRO_KPSI[g_giro_kpsi_idx] / RAD_A_GRADOS), (double)EQ_GIRO_KR[g_giro_kr_idx],
                 GIRO_FUENTE_TXT[g_giro_fuente], (int)EQ_GIRO_SIGNO, (double)EQ_GIRO_MAX_V,
                 fuera ? (c == 'C' ? " | ya estaba en el tope" : " | ya estaba en el suelo") : "");
        break;
    }
    case '.':
    case ',': {
        const int k = g_giro_kr_idx + (c == '.' ? 1 : -1);
        const bool fuera = (k < 0 || k >= EQ_N_KR);
        if (!fuera) g_giro_kr_idx = k;
        ESP_LOGW(TAG, "EQ giro ganancias | Kpsi %.1f V/rad (%.3f V por gr) Kr %.2f V/(rad/s) | fuente %s | signo %+d | "
                      "tope %.1f V%s", (double)EQ_GIRO_KPSI[g_giro_kpsi_idx],
                 (double)(EQ_GIRO_KPSI[g_giro_kpsi_idx] / RAD_A_GRADOS), (double)EQ_GIRO_KR[g_giro_kr_idx],
                 GIRO_FUENTE_TXT[g_giro_fuente], (int)EQ_GIRO_SIGNO, (double)EQ_GIRO_MAX_V,
                 fuera ? (c == '.' ? " | ya estaba en el tope" : " | ya estaba en el suelo") : "");
        break;
    }
    case 'I':
        if (g_eq) {
            ESP_LOGW(TAG, "EQ I RECHAZADO: la fuente del rumbo solo se cambia fuera del equilibrio (sal con q o ESPACIO)");
        } else {
            g_giro_fuente = (g_giro_fuente + 1) % GIRO_N_FUENTES;
            ESP_LOGW(TAG, "EQ giro fuente | %s (%s) | se aplica al entrar con q", GIRO_FUENTE_TXT[g_giro_fuente],
                     g_giro_fuente == GIRO_FUENTE_RV ? "yaw del vector de rotacion, con magnetometro"
                     : g_giro_fuente == GIRO_FUENTE_GIRO ? "gz integrado, solo giroscopo"
                                                          : "a_d de las ruedas x 0,323 (inferencia)");
        }
        break;
    /* (fase 19, cabecera A2-A5) LA ALTURA. < > = van por la cola de ordenes
     * (los aplica el lazo, dueno de la rampa); * / solo cambian un indice
     * (int: escritura atomica), y no con las patas moviendose; 7 es de esta
     * tarea, como u. */
    case '<': enviar(ORD_ALT_BAJA); break;
    case '>': enviar(ORD_ALT_SUBE); break;
    case '=': enviar(ORD_ALT_QUIETO); break;
    case '7': tecla_pendulo(); break;
    case '*':
        if (g_alt_rampa_activa) {
            ESP_LOGW(TAG, "ALT * RECHAZADO: las patas se estan moviendo; espera a la linea 'ALT llega'");
        } else {
            g_alt_rampa_idx = (g_alt_rampa_idx + 1) % ALT_N_RAMPA;
            ESP_LOGW(TAG, "ALT rampa | %.0f s para todo el recorrido baja <-> alta (%.1f s de una postura a la de al lado)",
                     (double)ALT_RAMPA_S[g_alt_rampa_idx], (double)(0.5f * ALT_RAMPA_S[g_alt_rampa_idx]));
        }
        break;
    case '/':
        if (g_alt_rampa_activa) {
            ESP_LOGW(TAG, "ALT / RECHAZADO: las patas se estan moviendo; espera a la linea 'ALT llega'");
        } else {
            g_alt_tabla_modo = (g_alt_tabla_modo + 1) % 3;
            ESP_LOGW(TAG, "ALT tabla | modo %s | th0: BAJA %+.2f (%d tomas) NOMINAL %+.2f (%d) ALTA %+.2f (%d) gr | "
                          "T: BAJA %.3f NOMINAL %.3f ALTA %.3f s | Kd: BAJA %s%.2f NOMINAL %s%.2f ALTA %s%.2f",
                     ALT_TABLA_TXT[g_alt_tabla_modo], (double)g_alt_th0[0], g_alt_th0_n[0], (double)g_alt_th0[1],
                     g_alt_th0_n[1], (double)g_alt_th0[2], g_alt_th0_n[2], (double)g_alt_T[0], (double)g_alt_T[1],
                     (double)g_alt_T[2], g_alt_kd_ok[0] ? "" : "(sin) ", (double)g_alt_kd[0],
                     g_alt_kd_ok[1] ? "" : "(sin) ", (double)g_alt_kd[1], g_alt_kd_ok[2] ? "" : "(sin) ", (double)g_alt_kd[2]);
        }
        break;
    case 'm': marca(); break;
    case 'j': resumen("a peticion", (uint32_t)(esp_timer_get_time() / 1000000)); break;
    case 'h':
    case '?': ayuda(); break;
    case '\r':
    case '\n': g_teclas--; break;      /* el Intro no cuenta */
    default:
        ESP_LOGI(TAG, "tecla '%c' (0x%02X) sin uso; h = ayuda", (c >= 32 && c < 127) ? c : '?',
                 (unsigned)(uint8_t)c);
        break;
    }
}

/* ===================== (FASE 20) MANDO Y ARRANQUE AUTONOMO ====================
 * Diseno: _NOTAS_ASISTENTE/36_DISEÑO_MANDO.md. Corre en la tarea de informe
 * (nucleo 1, cada 10 ms) con mando_tick(). Los pasos de la cadena i s g q se
 * piden con enviar(ORD_...) como si fueran teclas, y el avance se decide
 * mirando el estado global (g_estado, g_eq, las patas), no los avisos.
 *
 *  VENTANA 8 s (tecla o BOOT = MANUAL) -> COMPROBAR -> PREPARAR (i, s, NOMINAL,
 *  theta0 de la tabla) -> ESPERA_ERGUIDO (sin par, 2 s erguido) -> MOTORES (g)
 *  -> ENTRAR (0,5 s erguido + q) -> QUIETO <-> CONDUCE, ALTURA -> CORTADO (A 1 s
 *  re-arma) ; ABORTADO (patas sueltas, solo se sale apagando) ; MANUAL.
 * ========================================================================== */
#define AUTO_VENTANA_MS        8000
#define AUTO_ESPERA_PATAS_MS   1500
#define AUTO_PREPARAR_MAX_MS   6000
#define AUTO_ERGUIDO_MS        2000
#define AUTO_RECHEQUEO_MS      500
#define AUTO_G_MAX_MS          6000
#define AUTO_PIERDE_ERGUIDO_MS 1000
#define AUTO_RECHAZOS_MAX      3
#define AUTO_Q_ESPERA_MS       300      /* lo que se espera a que la q abra la sesion */
#define AUTO_ERG_PITCH_GR      3.0f
#define AUTO_ERG_ROLL_GR       10.0f
#define AUTO_ERG_GY_GRS        20.0f
#define AUTO_IMU_EDAD_MS       30
#define MANDO_CENTRADO_MS      1000
#define MANDO_A_MANTENER_MS    1000
#define MANDO_BOOT_EMPAREJAR_MS 5000
#define MANDO_QQ_MS            1000
#define MANDO_STICK_LINEA_MS   500
#define MANDO_TRAMO_FIN_MS     2000
#define MANDO_N_TRAMOS         16
#define BOOT_GPIO              GPIO_NUM_0   /* boton BOOT de la DevKitM-1 (0 = pulsado) */
#define NVS_CLAVE_MANDO        "mando_mac"  /* direccion del mando emparejado (6 bytes) */

typedef enum { MD_VENTANA, MD_COMPROBAR, MD_PREPARAR, MD_ESPERA, MD_MOTORES, MD_ENTRAR, MD_QUIETO,
               MD_CONDUCE, MD_ALTURA, MD_CORTADO, MD_ABORTADO, MD_MANUAL, MD_N } md_est_t;
static const char *const MD_NOMBRE[MD_N] = { "VENTANA", "COMPROBAR", "PREPARAR", "ESPERA_ERGUIDO", "MOTORES",
                                             "ENTRAR", "QUIETO", "CONDUCE", "ALTURA", "CORTADO", "ABORTADO",
                                             "MANUAL" };

static volatile int64_t g_md_t_app_fin = 0;   /* hora de 'app_main termina' (empieza la ventana) */
static volatile bool    g_md_ble_on = false;  /* se ha creado la tarea BLE */
static uint32_t g_md_anomalos = 0;            /* reinicios anomalos seguidos (guardian de la RTC) */
static md_est_t s_md = MD_VENTANA;
static int64_t  s_md_t_est = 0;               /* hora de entrada en el estado */
static const char *s_md_motivo = "";
static char     s_md_motivo_buf[96];
static int      s_md_tope = 0;                /* indice de MANDO_V_MAX_M_S */
static int      s_md_rechazos = 0;
static uint32_t s_md_err_enc0[2] = { 0, 0 };  /* fallos I2C al empezar la ventana */
/* tiempos del auto-arranque (s desde el encendido; -1 = aun no) */
static float    s_md_tt[5] = { -1.0f, -1.0f, -1.0f, -1.0f, -1.0f };   /* fin ventana, patas, erguido, g fin, EQUILIBRIO */

typedef struct {
    float t0_s, dur_s, tope, v_media, x_cm, psi_gr, u_media, u_max, dx_max;
    uint32_t n, n_v, n_sat;
    float v_suma, u_suma, x0;
} md_tramo_t;
static md_tramo_t s_tramos[MANDO_N_TRAMOS];
static int s_tramo_n = 0;          /* tramos cerrados (el anillo guarda los ultimos 16) */
static md_tramo_t s_tramo;         /* el abierto */
static bool s_tramo_abierto = false;
static int64_t s_tramo_cero_desde = 0;

static float md_t_s(int64_t t) { return (float)t / 1e6f; }

static void md_cambiar(md_est_t e, int64_t ahora)
{
    if (e != s_md) ESP_LOGI(TAG, "MANDO estado %s -> %s", MD_NOMBRE[s_md], MD_NOMBRE[e]);
    s_md = e;
    s_md_t_est = ahora;
    g_md_modo = (e != MD_VENTANA && e != MD_MANUAL);
}

static bool md_motores_sin_par(void) { return g_estado == EST_REPOSO || g_estado == EST_ARMADO; }

static void md_abortar(const char *motivo, int64_t ahora)
{
    s_md_motivo = motivo;
    ESP_LOGE(TAG, "AUTO ABORTADO: %s (apaga y enciende, o PC)", motivo);
    if (g_estado != EST_REPOSO) enviar(ORD_PARAR);
    /* Patas SIN PULSOS: es la senal visible del aborto (no hay LED: GPIO48 es el servo S2).
     * ORD_SERVO_ENGANCHAR alterna; solo se manda si estan enganchadas. */
    if (SERVO_EST[0].activo || SERVO_EST[1].activo) enviar(ORD_SERVO_ENGANCHAR);
    if (mando_bp32_enlazado()) mando_bp32_vibrar(MV_LARGA3);
    md_cambiar(MD_ABORTADO, ahora);
}

/* "Erguido": cerca del theta0 de la postura, quieto, IMU fresca y, si hay mando
 * enlazado, el stick en el centro. */
static bool md_erguido(int64_t ahora, bool enlace, bool centrado, float *dp, float *rl, float *gyg)
{
    eq_imu_t f;
    eq_foto(&f);
    *dp = f.pitch_gr - g_eq_th0_gr;
    *rl = f.roll_gr;
    *gyg = f.gy * RAD_A_GRADOS;
    if (!f.valida) return false;
    if (eq_edad_us(&f, ahora) >= (uint32_t)AUTO_IMU_EDAD_MS * 1000u) return false;
    if (fabsf(*dp) >= AUTO_ERG_PITCH_GR || fabsf(*rl) >= AUTO_ERG_ROLL_GR || fabsf(*gyg) >= AUTO_ERG_GY_GRS) return false;
    if (enlace && !centrado) return false;
    return true;
}

static float md_zona_muerta(float n)
{
    const float a = fabsf(n);
    if (a < MANDO_ZONA_MUERTA) return 0.0f;
    const float r = (a - MANDO_ZONA_MUERTA) / (1.0f - MANDO_ZONA_MUERTA);
    return (n < 0.0f) ? -r : r;
}

static void md_mac_txt(const uint8_t *m, char *b) { sprintf(b, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]); }

/* Direccion del mando en la NVS: se lee en app_main y se escribe SOLO con los
 * motores sin par (una escritura en flash para la cache de los dos nucleos). */
static void md_nvs_leer_mac(void)
{
    uint8_t mac[6] = { 0 };
    size_t tam = sizeof(mac);
    nvs_handle_t h;
    bool ok = false;
    if (nvs_open(NVS_ESPACIO, NVS_READONLY, &h) == ESP_OK) {
        ok = (nvs_get_blob(h, NVS_CLAVE_MANDO, mac, &tam) == ESP_OK && tam == sizeof(mac));
        nvs_close(h);
    }
    mando_bp32_poner_mac(mac, ok);
    char t[20];
    md_mac_txt(mac, t);
    ESP_LOGW(TAG, "MANDO: emparejado guardado en la NVS: %s", ok ? t : "NINGUNO (pulsa # o BOOT 5 s con los motores sin par)");
}

static void md_nvs_tick(void)
{
    if (!md_motores_sin_par()) return;
    uint8_t mac[6];
    if (mando_bp32_mac_pendiente(mac)) {
        nvs_handle_t h;
        esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
        if (r == ESP_OK) {
            r = nvs_set_blob(h, NVS_CLAVE_MANDO, mac, sizeof(mac));
            if (r == ESP_OK) r = nvs_commit(h);
            nvs_close(h);
        }
        char t[20];
        md_mac_txt(mac, t);
        ESP_LOGW(TAG, "MANDO: %s grabado en la NVS: %s", t, esp_err_to_name(r));
        mando_bp32_mac_grabada();
    }
    if (mando_bp32_borrado_pendiente()) {
        nvs_handle_t h;
        esp_err_t r = nvs_open(NVS_ESPACIO, NVS_READWRITE, &h);
        if (r == ESP_OK) {
            r = nvs_erase_key(h, NVS_CLAVE_MANDO);
            if (r == ESP_ERR_NVS_NOT_FOUND) r = ESP_OK;
            if (r == ESP_OK) r = nvs_commit(h);
            nvs_close(h);
        }
        ESP_LOGW(TAG, "MANDO: direccion borrada de la NVS: %s", esp_err_to_name(r));
        mando_bp32_borrado_hecho();
    }
}

/* MATAR desde el hilo BLE (LB + RB): lo mismo que ESPACIO, sin pasar por el lazo. */
extern "C" void mando_matar(void)
{
    if (g_estado != EST_REPOSO) {
        gpio_set_level((gpio_num_t)FOC[0].en, 0);
        gpio_set_level((gpio_num_t)FOC[1].en, 0);
    }
    const orden_t o = ORD_PARAR;
    (void)xQueueSend(q_orden, &o, 0);
    g_md_matar = g_md_matar + 1;
}

static void md_tramo_cerrar(void)
{
    md_tramo_t *t = &s_tramo;
    t->v_media = t->n_v ? t->v_suma / (float)t->n_v : 0.0f;
    t->u_media = t->n ? t->u_suma / (float)t->n : 0.0f;
    t->x_cm = g_pos_x_cm - t->x0;
    s_tramos[s_tramo_n % MANDO_N_TRAMOS] = *t;
    s_tramo_n++;
    s_tramo_abierto = false;
}

/* Tramos: empiezan cuando el stick pide algo y acaban 2 s despues de volver a 0. */
static void md_tramo_tick(int64_t ahora, float dt)
{
    const bool pide = (g_md_v_obj != 0.0f || g_md_w_obj != 0.0f);
    const bool en_eq = (g_eq != 0);
    if (!s_tramo_abierto) {
        if (!(pide && en_eq)) return;
        memset(&s_tramo, 0, sizeof(s_tramo));
        s_tramo.t0_s = md_t_s(ahora);
        s_tramo.tope = MANDO_V_MAX_M_S[s_md_tope];
        s_tramo.x0 = g_pos_x_cm;
        s_tramo_abierto = true;
        s_tramo_cero_desde = 0;
    }
    md_tramo_t *t = &s_tramo;
    const float v = g_md_v_ref, u = g_md_u_abs, dx = fabsf(g_md_dx_cm);
    t->dur_s = md_t_s(ahora) - t->t0_s;
    t->tope = MANDO_V_MAX_M_S[s_md_tope];
    if (fabsf(v) >= 0.95f * t->tope) { t->v_suma += v; t->n_v++; }
    t->u_suma += u;
    t->n++;
    if (u > t->u_max) t->u_max = u;
    if (u >= 0.9f * EQ_TECHO_V) t->n_sat++;
    if (dx > t->dx_max) t->dx_max = dx;
    t->psi_gr += g_md_w_ref * dt;
    if (!en_eq) { md_tramo_cerrar(); return; }
    if (pide) s_tramo_cero_desde = 0;
    else if (s_tramo_cero_desde == 0) s_tramo_cero_desde = ahora;
    else if (ahora - s_tramo_cero_desde >= (int64_t)MANDO_TRAMO_FIN_MS * 1000) md_tramo_cerrar();
}

static void md_volcar(void)
{
    ESP_LOGW(TAG, "AUTO tiempos: fin ventana %.1f s, patas %.1f, erguido %.1f, g fin %.1f, EQUILIBRIO %.1f "
                  "(s desde el encendido; -1 = no ha pasado)",
             (double)s_md_tt[0], (double)s_md_tt[1], (double)s_md_tt[2], (double)s_md_tt[3], (double)s_md_tt[4]);
    const int n = (s_tramo_n < MANDO_N_TRAMOS) ? s_tramo_n : MANDO_N_TRAMOS;
    ESP_LOGW(TAG, "MANDO tramos: %d cerrados (se guardan los ultimos %d)%s", s_tramo_n, MANDO_N_TRAMOS,
             s_tramo_abierto ? " + 1 abierto (sale al cerrarse)" : "");
    for (int k = 0; k < n; k++) {
        const int idx = (s_tramo_n - n + k) % MANDO_N_TRAMOS;
        const md_tramo_t *t = &s_tramos[idx];
        ESP_LOGW(TAG, "MANDO tramo %d: t0 %.1f s dur %.1f s | tope %.2f v_ref media a tope %+.3f m/s (%" PRIu32
                      " muestras) | x %+.1f cm psi %+.0f gr | |u| medio %.2f max %.2f V sat %" PRIu32 " | dx max %.1f cm",
                 s_tramo_n - n + k + 1, (double)t->t0_s, (double)t->dur_s, (double)t->tope, (double)t->v_media,
                 t->n_v, (double)t->x_cm, (double)t->psi_gr, (double)t->u_media, (double)t->u_max, t->n_sat,
                 (double)t->dx_max);
    }
}

/* Teclas en modo mando. Devuelve true si la tecla sigue a tecla() (lo de siempre). */
static bool mando_filtrar_tecla(char c, int64_t ahora)
{
    /* Las teclas propias del mando valen en cualquier estado */
    if (c == '#' || c == '$') {
        if (!g_md_ble_on) { ESP_LOGW(TAG, "MANDO %c RECHAZADO: el BLE esta desactivado en este arranque", c); return false; }
        if (!md_motores_sin_par() || s_md == MD_MOTORES || s_md == MD_ENTRAR) {
            ESP_LOGW(TAG, "MANDO %c RECHAZADO: solo con los motores sin par (graba en la flash)", c);
            return false;
        }
        if (c == '#') mando_bp32_emparejar(); else mando_bp32_olvidar();
        return false;
    }
    if (c == '!') { md_volcar(); return false; }
    if (s_md == MD_VENTANA) {
        ESP_LOGW(TAG, "AUTO -> MANUAL (tecla '%c')", c);
        md_cambiar(MD_MANUAL, ahora);
        return true;
    }
    if (s_md == MD_MANUAL) return true;
    if (c == 'Q') {
        static int64_t t_q = 0;
        if (t_q != 0 && (ahora - t_q) < (int64_t)MANDO_QQ_MS * 1000 &&
            (s_md == MD_QUIETO || s_md == MD_ESPERA || s_md == MD_CORTADO || s_md == MD_ABORTADO)) {
            ESP_LOGW(TAG, "AUTO -> MANUAL (Q Q)");
            md_cambiar(MD_MANUAL, ahora);
            t_q = 0;
        } else {
            t_q = ahora;
            ESP_LOGW(TAG, "MANDO Q: otra Q en 1 s para pasar a MANUAL (en QUIETO, ESPERA_ERGUIDO, CORTADO o ABORTADO)");
        }
        return false;
    }
    if (c == ' ' && (s_md == MD_PREPARAR || s_md == MD_ESPERA || s_md == MD_MOTORES || s_md == MD_ENTRAR)) {
        ESP_LOGW(TAG, "AUTO: ESPACIO cancela el arranque autonomo -> CORTADO (A 1 s para re-armar)");
        md_cambiar(MD_CORTADO, ahora);
    }
    if (c == ' ' || c == 'j' || c == 'm' || c == '?' || c == 'h') return true;
    ESP_LOGW(TAG, "MANDO tecla '%c' RECHAZADO: en modo mando solo valen ESPACIO # $ ! j m ? Q Q", c);
    return false;
}

static void mando_tick(int64_t ahora)
{
    static int64_t t_prev = 0;
    const float dt = (t_prev == 0) ? 0.0f : (float)(ahora - t_prev) / 1e6f;
    t_prev = ahora;

    /* ---- Eventos del hilo BLE -> consola ---- */
    {
        uint8_t mac[6];
        char t[20];
        int ev;
        while ((ev = mando_bp32_evento(mac)) != ME_NADA) {
            md_mac_txt(mac, t);
            switch (ev) {
            case ME_CONECTADO:       ESP_LOGW(TAG, "MANDO conectado %s", t); break;
            case ME_DESCONECTADO:    ESP_LOGW(TAG, "MANDO desconectado %s", t); break;
            case ME_EMPAREJADO:      ESP_LOGW(TAG, "MANDO emparejado %s", t); break;
            case ME_EMPAREJAR_ABRE:  ESP_LOGW(TAG, "MANDO emparejar 60 s: enciende el mando y manten 3 s su boton de emparejar"); break;
            case ME_EMPAREJAR_NADIE: ESP_LOGW(TAG, "MANDO emparejar: nadie en 60 s"); break;
            case ME_OLVIDADO:        ESP_LOGW(TAG, "MANDO olvidado"); break;
            case ME_RECHAZADO:       ESP_LOGW(TAG, "MANDO RECHAZADO %s: no es el emparejado (# para emparejar otro)", t); break;
            default: break;
            }
            if (ev == ME_CONECTADO && s_md == MD_ABORTADO) mando_bp32_vibrar(MV_LARGA3);
        }
    }
    md_nvs_tick();

    /* ---- MATAR (LB+RB) ---- */
    static uint32_t matar_visto = 0;
    if (g_md_matar != matar_visto) {
        matar_visto = g_md_matar;
        ESP_LOGE(TAG, "MANDO MATAR (LB+RB): EN de FOC1 y FOC2 a 0 desde la tarea del BLE");
        if (mando_bp32_enlazado()) mando_bp32_vibrar(MV_LARGA1);
        if (s_md != MD_ABORTADO && s_md != MD_MANUAL && s_md != MD_VENTANA) md_cambiar(MD_CORTADO, ahora);
    }

    /* ---- Foto del mando y stick ---- */
    mando_foto_t mf;
    mando_bp32_foto(&mf);
    const bool enlace = mando_bp32_enlazado() && mf.t_us != 0;      /* (B4) la conexion, no la edad */
    float nx = (float)mf.ax / 512.0f, ny = (float)mf.ay / 512.0f;
    if (nx > 1.0f) nx = 1.0f;
    if (nx < -1.0f) nx = -1.0f;
    if (ny > 1.0f) ny = 1.0f;
    if (ny < -1.0f) ny = -1.0f;
    const bool centrado = fabsf(nx) < MANDO_CENTRADO && fabsf(ny) < MANDO_CENTRADO;
    static bool enganchado = false, enlace_prev = false, avisado = false;
    static int64_t centrado_desde = 0;
    if (enlace && !enlace_prev) { enganchado = false; avisado = false; centrado_desde = 0; }
    enlace_prev = enlace;
    if (!enlace) { enganchado = false; centrado_desde = 0; }
    else if (!enganchado) {
        if (centrado) {
            if (centrado_desde == 0) centrado_desde = ahora;
            else if (ahora - centrado_desde >= (int64_t)MANDO_CENTRADO_MS * 1000) { enganchado = true; avisado = false; }
        } else {
            centrado_desde = 0;
            if (!avisado) {
                avisado = true;
                mando_bp32_vibrar(MV_CORTA3);
                ESP_LOGW(TAG, "MANDO stick no centrado: ignorado hasta soltarlo 1 s");
            }
        }
    }
    /* Objetivos para el lazo (solo en QUIETO / CONDUCE) */
    float v_obj = 0.0f, w_obj = 0.0f;
    if (enlace && enganchado && (s_md == MD_QUIETO || s_md == MD_CONDUCE)) {
        v_obj = (float)MANDO_SIGNO_V * (-md_zona_muerta(ny)) * MANDO_V_MAX_M_S[s_md_tope];
        w_obj = (float)MANDO_SIGNO_W * (-md_zona_muerta(nx)) * MANDO_W_MAX_GRS;
    }
    g_md_v_obj = v_obj;
    g_md_w_obj = w_obj;

    /* ---- Botones (flancos) ---- */
    static uint16_t b_prev = 0;
    const uint16_t b = enlace ? mf.botones : 0;
    const uint16_t pulsa = (uint16_t)(b & ~b_prev);
    b_prev = b;
    if (md_motores_sin_par() && pulsa) {
        static const char *const NB[8] = { "A", "B", "X", "Y", "LB", "RB", "cruceta arriba", "cruceta abajo" };
        for (int k = 0; k < 8; k++) if (pulsa & (1u << k)) ESP_LOGI(TAG, "MANDO boton %s", NB[k]);
    }
    static int64_t t_stick = 0;
    if (md_motores_sin_par() && enlace && (md_zona_muerta(nx) != 0.0f || md_zona_muerta(ny) != 0.0f) &&
        (ahora - t_stick) >= (int64_t)MANDO_STICK_LINEA_MS * 1000) {
        t_stick = ahora;
        ESP_LOGI(TAG, "MANDO stick x %+.2f y %+.2f", (double)nx, (double)ny);
    }
    if (pulsa & (MB_ARRIBA | MB_ABAJO)) {
        const int nuevo = (pulsa & MB_ARRIBA) ? 1 : 0;
        if (nuevo != s_md_tope) {
            s_md_tope = nuevo;
            mando_bp32_vibrar(nuevo ? MV_CORTA2 : MV_CORTA1);
            ESP_LOGW(TAG, "MANDO tope %.2f m/s", (double)MANDO_V_MAX_M_S[s_md_tope]);
        }
    }
    /* Altura: X / Y / B, solo en QUIETO con las referencias a 0 desde hace >= 1 s */
    static int64_t ref0_desde = 0;
    if (fabsf(g_md_v_ref) < 1e-4f && fabsf(g_md_w_ref) < 1e-3f && v_obj == 0.0f && w_obj == 0.0f) {
        if (ref0_desde == 0) ref0_desde = ahora;
    } else {
        ref0_desde = 0;
    }
    if (pulsa & (MB_X | MB_Y | MB_B)) {
        const int dest = (pulsa & MB_X) ? ALT_BAJA : (pulsa & MB_Y) ? ALT_NOMINAL : ALT_ALTA;
        if (s_md != MD_QUIETO && s_md != MD_CONDUCE) {
            if (s_md != MD_MANUAL && !md_motores_sin_par()) ESP_LOGW(TAG, "MANDO altura RECHAZADO: no esta equilibrando quieto (estado %s)", MD_NOMBRE[s_md]);
        } else if (s_md == MD_CONDUCE || ref0_desde == 0 || (ahora - ref0_desde) < 1000000) {
            ESP_LOGW(TAG, "MANDO altura RECHAZADO: conduciendo (suelta el stick 1 s)");
        } else if (dest == g_alt_post) {
            ESP_LOGW(TAG, "MANDO altura: ya esta en esa postura");
        } else {
            enviar(dest == ALT_BAJA ? ORD_ALT_IR_BAJA : dest == ALT_NOMINAL ? ORD_ALT_IR_NOMINAL : ORD_ALT_IR_ALTA);
            md_cambiar(MD_ALTURA, ahora);
        }
    }

    /* ---- BOOT de la placa ---- */
    static int64_t boot_desde = 0;
    static bool boot_hecho = false;
    if (gpio_get_level(BOOT_GPIO) == 0) {
        if (boot_desde == 0) { boot_desde = ahora; boot_hecho = false; }
        if (s_md == MD_VENTANA && g_md_t_app_fin != 0) {
            ESP_LOGW(TAG, "AUTO -> MANUAL (BOOT)");
            md_cambiar(MD_MANUAL, ahora);
            boot_hecho = true;
        } else if (!boot_hecho && (ahora - boot_desde) >= (int64_t)MANDO_BOOT_EMPAREJAR_MS * 1000) {
            boot_hecho = true;
            if (g_md_ble_on && md_motores_sin_par() && s_md != MD_MOTORES && s_md != MD_ENTRAR) {
                ESP_LOGW(TAG, "MANDO: BOOT 5 s -> emparejar");
                mando_bp32_emparejar();
            } else {
                ESP_LOGW(TAG, "MANDO: BOOT 5 s RECHAZADO (motores con par o BLE desactivado)");
            }
        }
    } else {
        boot_desde = 0;
    }

    /* ---- Maquina de estados ---- */
    const int64_t en_est = ahora - s_md_t_est;
    static int64_t erg_desde = 0, no_erg_desde = 0, q_t = 0, t_cada_s = 0, a_desde = 0;
    static int prep_paso = 0;
    float dp = 0.0f, rl = 0.0f, gyg = 0.0f;
    const bool erg = md_erguido(ahora, enlace, centrado, &dp, &rl, &gyg);
    if (erg) { if (erg_desde == 0) erg_desde = ahora; no_erg_desde = 0; }
    else     { erg_desde = 0; if (no_erg_desde == 0) no_erg_desde = ahora; }
    const bool cada_s = (ahora - t_cada_s) >= 1000000;
    if (cada_s) t_cada_s = ahora;

    switch (s_md) {
    case MD_VENTANA: {
        if (g_md_t_app_fin == 0) break;
        if (s_md_t_est < g_md_t_app_fin) {               /* la ventana empieza en 'app_main termina' */
            s_md_t_est = g_md_t_app_fin;
            s_md_err_enc0[0] = enc1.errores;
            s_md_err_enc0[1] = enc2.errores;
        }
        const int64_t queda = (int64_t)AUTO_VENTANA_MS * 1000 - (ahora - s_md_t_est);
        if (cada_s && queda > 0)
            ESP_LOGW(TAG, "AUTO ventana: quedan %d s (tecla o BOOT = modo manual)", (int)((queda + 999999) / 1000000));
        if (queda <= 0) { s_md_tt[0] = md_t_s(ahora); md_cambiar(MD_COMPROBAR, ahora); }
        break;
    }
    case MD_COMPROBAR: {
        eq_imu_t f;
        eq_foto(&f);
        if (g_md_anomalos >= 1) {
            snprintf(s_md_motivo_buf, sizeof(s_md_motivo_buf), "reinicio por %s", nombre_reset(esp_reset_reason()));
            md_abortar(s_md_motivo_buf, ahora);
        } else if (!g_imu_lista || !f.valida || eq_edad_us(&f, ahora) >= (uint32_t)AUTO_IMU_EDAD_MS * 1000u) {
            md_abortar("IMU no lista o sin informes recientes", ahora);
        } else if (!g_prod_ok) {
            md_abortar("NVS de produccion no valida (ceros de initFOC): c/k con el PC, plan FASE 13", ahora);
        } else if ((int)g_prod_nvs.sentido[0] != EQ_SIGNO_DIR_INICIAL[0] || (int)g_prod_nvs.sentido[1] != EQ_SIGNO_DIR_INICIAL[1]) {
            md_abortar("sentido de la NVS distinto del de los signos medidos: haz r con el PC", ahora);
        } else if (g_alt_tabla_modo != ALT_TABLA_INTERP) {
            md_abortar("la tabla de posturas no esta en INTERPOLA", ahora);
        } else if (enc1.errores != s_md_err_enc0[0] || enc2.errores != s_md_err_enc0[1]) {
            snprintf(s_md_motivo_buf, sizeof(s_md_motivo_buf), "fallos I2C de encoder en la ventana: ENC1 %" PRIu32 " ENC2 %" PRIu32,
                     enc1.errores - s_md_err_enc0[0], enc2.errores - s_md_err_enc0[1]);
            md_abortar(s_md_motivo_buf, ahora);
        } else {
            ESP_LOGW(TAG, "AUTO comprobado: IMU, NVS, sentido, tabla INTERPOLA y encoders");
            prep_paso = 0;
            md_cambiar(MD_PREPARAR, ahora);
        }
        break;
    }
    case MD_PREPARAR: {
        /* paso 0: armar; 1: enganchar las patas o llevarlas a NOMINAL; 2: esperar a que lleguen */
        static int64_t t_paso = 0;
        if (en_est >= (int64_t)AUTO_PREPARAR_MAX_MS * 1000 + (int64_t)AUTO_ESPERA_PATAS_MS * 1000) {
            md_abortar("no se ha podido armar o llevar las patas a NOMINAL", ahora);
            break;
        }
        if (prep_paso == 0) {
            if (g_estado == EST_REPOSO) enviar(ORD_ARMAR);
            prep_paso = 1;
            t_paso = ahora;
        } else if (prep_paso == 1) {
            if (g_estado != EST_ARMADO) {
                if (ahora - t_paso > 2000000) md_abortar("armar (i) ha fallado", ahora);
                break;
            }
            ESP_LOGW(TAG, "AUTO paso i OK");
            if (!SERVO_EST[0].activo || !SERVO_EST[1].activo) enviar(ORD_SERVO_ENGANCHAR);
            else if (g_alt_post != ALT_NOMINAL && !ALR.activo) enviar(ORD_ALT_IR_NOMINAL);
            prep_paso = 2;
            t_paso = ahora;
        } else {
            const bool patas = SERVO_EST[0].activo && SERVO_EST[1].activo && !ALR.activo && g_alt_post == ALT_NOMINAL;
            if (!patas || (ahora - t_paso) < (int64_t)AUTO_ESPERA_PATAS_MS * 1000) break;
            if (s_md_tt[1] < 0.0f) s_md_tt[1] = md_t_s(ahora);
            ESP_LOGW(TAG, "AUTO paso s OK (NOMINAL)");
            ESP_LOGW(TAG, "AUTO paso r SALTADO (signos de EQ_SIGNO_INICIAL %+d %+d; sentido de la NVS coincide)",
                     EQ_SIGNO_INICIAL[0], EQ_SIGNO_INICIAL[1]);
            /* theta0 sin e: lo mismo que hace la aceptacion de la e, con el de la tabla */
            g_eq_th0_gr = g_alt_th0[ALT_NOMINAL];
            g_eq_th0_ref = g_alt_th0[ALT_NOMINAL];
            g_eq_th0_ok = true;
            ESP_LOGW(TAG, "AUTO paso e SALTADO (theta0 de la tabla NOMINAL %.2f gr)", (double)g_alt_th0[ALT_NOMINAL]);
            s_md_rechazos = 0;
            md_cambiar(MD_ESPERA, ahora);
        }
        break;
    }
    case MD_ESPERA: {
        /* (B9) A 1 s tambien aqui: vuelve a llevar las patas a NOMINAL y espera */
        if (b & MB_A) {
            if (a_desde == 0) a_desde = ahora;
            else if (ahora - a_desde >= (int64_t)MANDO_A_MANTENER_MS * 1000 && md_motores_sin_par()) {
                ESP_LOGW(TAG, "MANDO A: re-armar (patas a NOMINAL, luego sujetalo erguido)");
                a_desde = 0;
                prep_paso = 0;
                md_cambiar(MD_PREPARAR, ahora);
                break;
            }
        } else {
            a_desde = 0;
        }
        if (g_estado != EST_ARMADO) break;               /* sin par mientras espera */
        const bool emparejando = mando_bp32_emparejando();
        const float quieto = (erg && !emparejando) ? (float)(ahora - erg_desde) / 1e6f : 0.0f;
        if (cada_s)
            ESP_LOGI(TAG, "AUTO esperando erguido: pitch-th0 %+.1f roll %+.1f gy %+.0f stick %s quieto %.1f/2,0 s%s",
                     (double)dp, (double)rl, (double)gyg, !enlace ? "sin mando" : (centrado ? "centrado" : "NO centrado"),
                     (double)quieto, emparejando ? " (emparejando: espera)" : "");
        if (quieto >= (float)AUTO_ERGUIDO_MS / 1000.0f) {
            if (s_md_tt[2] < 0.0f) s_md_tt[2] = md_t_s(ahora);
            enviar(ORD_ARRANCAR);
            md_cambiar(MD_MOTORES, ahora);
        }
        break;
    }
    case MD_MOTORES:
        if (g_estado == EST_LAZO) {
            if (s_md_tt[3] < 0.0f) s_md_tt[3] = md_t_s(ahora);
            ESP_LOGW(TAG, "AUTO paso g OK (FOC1 init %d ms initFOC %d ms | FOC2 init %d ms initFOC %d ms)",
                     PROD[0].ms_init, PROD[0].ms_initfoc, PROD[1].ms_init, PROD[1].ms_initfoc);
            q_t = 0;
            md_cambiar(MD_ENTRAR, ahora);
        } else if (en_est >= (int64_t)AUTO_G_MAX_MS * 1000) {
            snprintf(s_md_motivo_buf, sizeof(s_md_motivo_buf), "g ha fallado (FOC1 %d FOC2 %d)", PROD[0].hecha, PROD[1].hecha);
            md_abortar(s_md_motivo_buf, ahora);
        }
        break;
    case MD_ENTRAR:
        if (q_t == 0) {
            if (g_estado != EST_LAZO) { md_cambiar(MD_ESPERA, ahora); break; }
            if (!erg && no_erg_desde != 0 && (ahora - no_erg_desde) >= (int64_t)AUTO_PIERDE_ERGUIDO_MS * 1000) {
                /* (B9) se ha caido mientras entraba: es un corte como otro cualquiera,
                 * y se re-arma con A (antes volvia a esperar solo y A no hacia nada) */
                ESP_LOGW(TAG, "AUTO: se ha caido antes de equilibrar: motores fuera -> CORTADO (A 1 s para re-armar)");
                enviar(ORD_PARAR);
                if (mando_bp32_enlazado()) mando_bp32_vibrar(MV_LARGA1);
                md_cambiar(MD_CORTADO, ahora);
                break;
            }
            if (erg && (ahora - erg_desde) >= (int64_t)AUTO_RECHEQUEO_MS * 1000 && !g_eq) {
                enviar(ORD_EQ_Q);
                q_t = ahora;
            }
        } else if (g_eq) {
            if (s_md_tt[4] < 0.0f) s_md_tt[4] = md_t_s(ahora);
            ESP_LOGW(TAG, "AUTO EQUILIBRIO a los %.1f s del arranque", (double)md_t_s(ahora));
            enganchado = false;                          /* el stick se vuelve a enganchar: 1 s centrado */
            centrado_desde = 0;
            md_cambiar(MD_QUIETO, ahora);
        } else if (ahora - q_t >= (int64_t)AUTO_Q_ESPERA_MS * 1000) {
            s_md_rechazos++;
            ESP_LOGW(TAG, "AUTO: q rechazada (%d de %d): motores fuera, vuelve a esperar", s_md_rechazos, AUTO_RECHAZOS_MAX);
            enviar(ORD_PARAR);
            if (s_md_rechazos >= AUTO_RECHAZOS_MAX) md_abortar("la q se ha rechazado 3 veces (mira las lineas EQ q RECHAZADO)", ahora);
            else md_cambiar(MD_ESPERA, ahora);
        }
        break;
    case MD_QUIETO:
    case MD_CONDUCE:
    case MD_ALTURA:
        if (!g_eq) {
            ESP_LOGE(TAG, "MANDO CORTADO: equilibrio fuera (el motivo va en la linea EQ FIN). A 1 s para re-armar");
            if (g_estado == EST_LAZO) enviar(ORD_PARAR);
            if (mando_bp32_enlazado()) mando_bp32_vibrar(MV_LARGA1);
            md_cambiar(MD_CORTADO, ahora);
            break;
        }
        if (s_md == MD_ALTURA) {
            if (en_est > (int64_t)AUTO_Q_ESPERA_MS * 1000 && !ALR.activo) md_cambiar(MD_QUIETO, ahora);
        } else {
            const md_est_t e = (v_obj != 0.0f || w_obj != 0.0f) ? MD_CONDUCE : MD_QUIETO;
            if (e != s_md) { s_md = e; s_md_t_est = ahora; }   /* sin linea: cambia cada vez que se toca el stick */
        }
        break;
    case MD_CORTADO:
        if (g_estado == EST_LAZO && !g_eq && en_est > 200000) { enviar(ORD_PARAR); s_md_t_est = ahora; }
        if (b & MB_A) {
            if (a_desde == 0) a_desde = ahora;
            else if (ahora - a_desde >= (int64_t)MANDO_A_MANTENER_MS * 1000 && md_motores_sin_par()) {
                ESP_LOGW(TAG, "MANDO A: re-armar (patas a NOMINAL, luego sujetalo erguido)");
                a_desde = 0;
                enganchado = false;
                centrado_desde = 0;
                avisado = false;
                prep_paso = 0;
                md_cambiar(MD_PREPARAR, ahora);
            }
        } else {
            a_desde = 0;
        }
        break;
    case MD_ABORTADO:
        if ((ahora - s_md_t_est) >= 2000000) {
            s_md_t_est = ahora;
            ESP_LOGE(TAG, "AUTO ABORTADO: %s (apaga y enciende, o PC)", s_md_motivo);
        }
        break;
    case MD_MANUAL:
    default:
        break;
    }
    md_tramo_tick(ahora, dt);
}

/* Linea C, una por segundo, despues de las A y B */
static void md_linea_c(uint32_t n, esp_reset_reason_t motivo)
{
    mando_foto_t mf;
    mando_bp32_foto(&mf);
    nvs_stats_t st = {};
    (void)nvs_get_stats(NULL, &st);
    const bool enl = mando_bp32_enlazado();
    float nx = (float)mf.ax / 512.0f, ny = (float)mf.ay / 512.0f;
    ESP_LOGI(TAG, "robot: C n %" PRIu32 " | modo %s est %s | enlace %s gap %" PRIu32 "/%" PRIu32 " ms bat %u | tope %.2f "
                  "v_obj %+.3f v_ref %+.3f m/s w_ref %+.1f gr/s | dx %+.1f cm epsi %+.1f gr | stick %+.2f %+.2f | "
                  "NVS libres %u/%u | heap min %u | BLE %s | reset %d",
             n, g_md_modo ? "MANDO" : (s_md == MD_VENTANA ? "VENTANA" : "MANUAL"), MD_NOMBRE[s_md],
             enl ? "SI" : (mando_bp32_emparejando() ? "EMPAREJANDO" : "NO"),
             mando_bp32_gap_ventana_ms(), mando_bp32_gap_total_ms(), (unsigned)mf.bateria,
             (double)MANDO_V_MAX_M_S[s_md_tope], (double)g_md_v_obj, (double)g_md_v_ref, (double)g_md_w_ref,
             (double)g_md_dx_cm, (double)g_md_epsi_gr, (double)nx, (double)ny, (unsigned)st.free_entries,
             (unsigned)st.total_entries, (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
             g_md_ble_on ? "on" : "OFF", (int)motivo);
}

static void leer_teclado(void)
{
    if (!g_teclado_ok) return;
    /* FILTRO DE TECLAS (el de la fase 8): el PC devuelve un trozo del texto de
     * arranque como si fueran teclas al abrir el puerto. (1) lo que llegue en
     * los primeros 3 s se tira; (2) nadie teclea mas de 2 teclas en 10 ms. */
    uint8_t buf[64];
    const int r = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);
    if (r <= 0) return;
    const bool arranque = esp_timer_get_time() < (int64_t)IGNORAR_TECLAS_MS * 1000;
    if (arranque || r > MAX_BYTES_LECTURA) {
        g_descartados += (uint32_t)r;
        ESP_LOGW(TAG, "DESCARTADOS %d bytes %s: no son teclas (eco del PC); total %" PRIu32,
                 r, arranque ? "en el arranque" : "de golpe en 10 ms", g_descartados);
        return;
    }
    /* (3) AUTORREPETICION (fase 12): el mismo byte otra vez antes de 60 ms es
     * una tecla mantenida, no otra pulsacion. Se mide desde el ultimo byte
     * igual (aceptado o tirado), asi que una rafaga entera se queda en uno. */
    static uint8_t ultimo = 0;
    static int64_t t_ultimo = 0;
    const int64_t ahora = esp_timer_get_time();
    for (int j = 0; j < r; j++) {
        if (buf[j] == ultimo && (ahora - t_ultimo) < (int64_t)AUTOREPETICION_MS * 1000) {
            g_descartados++;
            g_autorrepeticion++;
            t_ultimo = ahora;
            continue;
        }
        ultimo = buf[j];
        t_ultimo = ahora;
        if (!mando_filtrar_tecla((char)buf[j], ahora)) continue;   /* (fase 20) modo mando / teclas # $ ! Q */
        tecla((char)buf[j]);
    }
}

static void tarea_informe(void *arg)
{
    (void)arg;
    const esp_reset_reason_t motivo = esp_reset_reason();
    uint32_t n = 1;
    int64_t t_inf = esp_timer_get_time();
    float bat = NAN;
    bat_lectura_t l = {};
    TickType_t ultimo = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&ultimo, pdMS_TO_TICKS(PERIODO_TECLADO_MS));
        leer_teclado();
        imprimir_avisos();
        servo_control_tick();          /* los servos, cada 10 ms */
        imu_tick();                    /* (robot) pitch min/max y prueba de signos */
        mando_tick(esp_timer_get_time());   /* (fase 20) mando y arranque autonomo */

        const int64_t ahora = esp_timer_get_time();

        /* (fase 14) El perro guardian no imprime: la linea sale aqui */
        static uint32_t perro_visto = 0;
        if (g_perro_disparos != perro_visto) {
            perro_visto = g_perro_disparos;
            ESP_LOGE(TAG, "CORTE perro guardian: el lazo lleva %d ms sin pasada. EN de FOC1 y FOC2 a 0 desde la tarea "
                          "del perro; equilibrio fuera. Trae el log", EQ_PERRO_MS);
        }
        /* (fase 14) Linea EQ cada 100 ms mientras la ley manda */
        static int64_t t_eq = 0;
        if (g_eq && (ahora - t_eq) >= (int64_t)EQ_LINEA_MS * 1000) {
            eq_linea();
            t_eq = ahora;
        }

        /* Motor bloqueado: una linea cada 250 ms mientras dura */
        static int64_t t_blq = 0;
        if (g_bloqueo && (ahora - t_blq) >= (int64_t)BLOQUEO_INFORME_MS * 1000) {
            imprimir_bloqueo(false);
            t_blq = ahora;
        }

        /* Fin del ensayo de 10 min: lo decide esta tarea y lo ejecuta el lazo */
        if (g_ensayo && ahora >= g_ensayo_fin_us) {
            const orden_t fin = ORD_PARAR;
            if (xQueueSend(q_orden, &fin, 0) == pdTRUE) {
                vTaskDelay(pdMS_TO_TICKS(100));      /* que el lazo lo ejecute antes del resumen */
                resumen("FIN DEL ENSAYO DE 10 MINUTOS", (uint32_t)ENSAYO_S);
                /* (fase 12) sin barrido del bus al acabar: ver la cabecera, punto 5 */
            }
        }

        if (ahora - t_inf >= (int64_t)PERIODO_INFORME_MS * 1000) {
            /* Divisor: una lectura por segundo (32 muestras, como la fase 4) */
            bat = bat_volts(&l);
            g_bat_ultima = bat;                       /* para la corriente calculada del bloqueo */
            if (l.error)         g_bat_err++;
            if (l.sat_raw || l.sat_techo) g_bat_sat++;
            if (l.mv_pin > g_pin_max_mv) g_pin_max_mv = l.mv_pin;
            if (!isnan(bat)) {
                if (bat < g_bat_min) g_bat_min = bat;
                if (bat > g_bat_max) g_bat_max = bat;
                if (bat < AVISO_BAT_V) {
                    g_aviso_bat++;
                    ESP_LOGW(TAG, "AVISO: el divisor lee %.2f V, por debajo de %.1f V", (double)bat,
                             (double)AVISO_BAT_V);
                }
            }
            informar(n, ahora - t_inf, motivo, bat, &l);
            md_linea_c(n, motivo);                    /* (fase 20) */
            t_inf = ahora;
            n++;
        }
    }
}

static bool teclado_init(void)
{
    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t cfg = {};
        cfg.tx_buffer_size = 1024;
        cfg.rx_buffer_size = 256;
        if (usb_serial_jtag_driver_install(&cfg) != ESP_OK) {
            ESP_LOGE(TAG, "no se ha podido instalar el driver del USB nativo: SIN TECLADO");
            return false;
        }
    }
    usb_serial_jtag_vfs_use_driver();
    return true;
}

/* Recoger el handle del bus que ya abrio la clase AS5600, para el vigilante:
 * con el bus ya abierto, i2c_bus_create() devuelve el mismo (aviso "uses the
 * externally initialized bus handle"). OJO (fase 6): reutilizar un bus
 * abierto pone a 0 la cuenta de dispositivos y crea otro mutex; es inocuo
 * mientras nadie llame a deinit()/i2c_bus_delete(). En la fase 12 ya NO se
 * barre el bus con este handle (punto 5 de la cabecera). */
static void preparar_vigilante(void)
{
    for (int b = 0; b < 2; b++) {
        const i2c_port_t puerto = (b == 0) ? I2C_NUM_0 : I2C_NUM_1;
        const gpio_num_t scl = (b == 0) ? GPIO_NUM_41 : GPIO_NUM_39;
        const gpio_num_t sda = (b == 0) ? GPIO_NUM_42 : GPIO_NUM_40;
        i2c_config_t conf = {};
        conf.mode = I2C_MODE_MASTER;
        conf.sda_io_num = sda;
        conf.sda_pullup_en = GPIO_PULLUP_ENABLE;
        conf.scl_io_num = scl;
        conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
        conf.master.clk_speed = 400 * 1000;
        conf.clk_flags = 0;
        g_bus_legacy[b] = i2c_bus_create(puerto, &conf);
        if (g_bus_legacy[b] != NULL) {
            g_bus_master[b] = i2c_bus_get_internal_bus_handle(g_bus_legacy[b]);
        }
        ESP_LOGI(TAG, "bus %d (ENC%d) listo para el vigilante: %s", b, b + 1,
                 g_bus_master[b] ? "handle del driver nuevo OK" : "SIN handle");
    }
}

/* ================================ main =================================== */

/* (fase 20) GUARDIAN DE REINICIOS: sobrevive a los reinicios por software (no
 * a un apagado). Panico, perro guardian o brownout seguidos: el arranque
 * autonomo no se hace (ABORTADO) y con 3 seguidos no se arranca el BLE, que es
 * lo nuevo y lo primero de lo que sospechar. Un encendido normal lo pone a 0. */
#define RTC_MAGIA_MANDO 0x56454741u   /* "VEGA" */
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
                  " | BOOT %s | ventana %d s (tecla o BOOT = MANUAL), luego i s g q solos | tope %.2f/%.2f m/s, %.0f gr/s, "
                  "acel %.2f frena %.2f m/s2, zona muerta %.0f %% | LB+RB matar, A 1 s re-armar, X/Y/B altura, cruceta tope | "
                  "teclas # emparejar, $ olvidar, ! tramos, Q Q manual | enlace = conexion BLE (supervision 500 ms pedida)",
             g_md_ble_on ? "on" : "OFF", g_md_anomalos, gpio_get_level(BOOT_GPIO) ? "suelto" : "PULSADO", AUTO_VENTANA_MS / 1000,
             (double)MANDO_V_MAX_M_S[0], (double)MANDO_V_MAX_M_S[1], (double)MANDO_W_MAX_GRS, (double)MANDO_ACEL_M_S2,
             (double)MANDO_FRENA_M_S2, (double)(MANDO_ZONA_MUERTA * 100.0f));
    ESP_LOGI(TAG, "app_main termina | IMU %s | dos lineas de informe por segundo (A: lazo y desglose, "
                  "B: sensores, servos y bateria); la leyenda de cada campo esta en la cabecera del programa",
             g_imu_lista ? "lista" : "NO lista");
    g_md_t_app_fin = esp_timer_get_time();       /* (fase 20) empieza la ventana de 8 s */
}

