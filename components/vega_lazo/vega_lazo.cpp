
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
static volatile int64_t g_ensayo_t0_us = 0;
static int   LIN_OK[2] = { 0, 0 };

/* Posicion (rad de eje, con el sentido ya calibrado) al cerrar el lazo */
static float g_base[2] = { 0.0f, 0.0f };
static volatile bool  g_md_enlace_lazo = false;  /* el enlace segun el lazo (foto reciente) */
static float   s_md_psi_gr = 0.0f;           /* SOLO el lazo: rumbo de referencia acumulado por el stick */
static float   s_md_epsi_prev = 0.0f;        /* SOLO el lazo: e_psi de la pasada anterior */
static int64_t s_md_ult_us = 0;              /* SOLO el lazo: hora de la pasada anterior (dt) */
static int64_t s_md_seg_desde_us = 0;        /* SOLO el lazo: desde cuando |dx| > 25 cm */
static bool           s_eq_sesion = false;          /* SOLO el lazo: hay una sesion abierta cuyo EQ FIN
                                                     * aun no ha salido (el perro puede bajar g_eq, pero
                                                     * quien cierra la sesion y avisa es el lazo) */
static volatile int   g_eq_kd_idx = EQ_KD_INICIAL;
static uint32_t       s_giro_off_visto = 0;         /* SOLO el lazo: las ya atendidas */
static int            s_giro_off = 0;               /* SOLO el lazo: desfase en vigor */
static bool           s_giro_ini = false;           /* SOLO el lazo: rumbo de entrada ya tomado */
static float          s_giro_psi0 = 0.0f;           /* SOLO el lazo: rumbo de entrada (gr) */
static float          s_giro_e_min = 0.0f;          /* SOLO el lazo: |e| minimo desde el ultimo cambio (CORTE_RUMBO) */
static int64_t        s_giro_corte_desde_us = 0;    /* SOLO el lazo: desde cuando se pasa del margen (0 = no) */
static uint32_t       s_pos_ref_visto = 0;          /* SOLO el lazo: las ya atendidas */
static uint32_t       s_pos_esc_visto = 0;
static int64_t        s_pos_v_ult_us = 0;           /* SOLO el lazo: ultima pasada que la filtro */
static int64_t        s_pos_i_ult_us = 0;
static volatile uint8_t g_pos_aviso_motivo = 0;     /* AV_EQ_POS_REF: 0 tecla R, 1 escalon E */
static int64_t        s_eq_trim_ult_us = 0;         /* ultima pasada del theta0 automatico (solo la tarea del lazo) */
static volatile int   g_eq_dir_r[2] = { EQ_SIGNO_DIR_INICIAL[0], EQ_SIGNO_DIR_INICIAL[1] };     /* sentido del encoder con el que se midio r (el de la NVS):
                                                     * si al entrar el motor tiene otro, r ya no vale */
static int            s_f17_lado = 0;               /* SOLO el lazo: signo de la compensacion (-1, 0, +1) */
static float          s_f17_phi[F17_VEL_PASADAS + 1];   /* SOLO el lazo: angulo medio de rueda (rad, + adelante) */
static int64_t        s_f17_t[F17_VEL_PASADAS + 1];     /* ... y la hora de su pasada */
static int            s_f17_n = 0;                  /* muestras validas en el anillo (0 al entrar) */
static int            s_f17_i = 0;                  /* siguiente posicion del anillo */
static float          s_f17_pitch0_gr = 0.0f;       /* pitch de la primera pasada de la tirada (G4) */
static bool           s_f17_pitch0_ok = false;
static float          g_eq_pos0[2] = { 0.0f, 0.0f };/* shaft_angle de cada rueda al entrar (rad) */
static volatile int64_t g_eq_caida_desde_us = 0;    /* desde cuando |pitch - theta0| > 20 gr (0 = no) */
static volatile int64_t g_eq_sat_desde_us = 0;      /* desde cuando |u_avance| >= 0,98 x 2,8 V (0 = no) */
static int            s_eq_cruce_lado = 0;          /* SOLO el lazo: -1 / +1 = lado del ultimo error fuera
                                                     * de la histeresis de +-0,3 gr; 0 = aun ninguno */
static volatile int   g_perro_pend = 0;             /* el perro ha cortado: el lazo cierra la sesion */
static eqv_t EQS;                                  /* sesion entera (mux_lazo) */

static void avisar(aviso_cod_t cod, int motor, uint8_t motivo, float valor)
{
    aviso_t a;
    a.cod    = (uint8_t)cod;
    a.motor  = (int8_t)motor;
    a.motivo = motivo;
    a.valor  = valor;
    (void)xQueueSend(q_aviso, &a, 0);   /* sin esperar: el lazo no se bloquea nunca */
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

static void enviar(orden_t o)
{
    if (xQueueSend(q_orden, &o, 0) != pdTRUE) {
        ESP_LOGW(TAG, "cola de ordenes llena: tecla perdida, repitela");
    }
}
