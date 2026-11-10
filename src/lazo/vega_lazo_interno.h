#pragma once
/*
 * VEGA · lazo/vega_lazo_interno.h — lo que el lazo comparte solo con sus vecinos
 *
 * Lo incluyen vega_lazo.cpp, vega_lazo_medida.cpp, calibracion y ensayos, que corren dentro
 * de la tarea del lazo. El resto del programa no debe incluirlo: usa vega_lazo.h.
 */
#include <stdio.h>
#include "esp_simplefoc.h"
#include "vega_tipos.h"
#include "vega_estado.h"

/* Consola para los mensajes de SimpleFOC: los pasa a la consola USB y, de paso, busca el
   texto del PP check fallido (initFOC no ha visto bien los pares de polos) y lo marca en pp_fallo */
class ConsolaUSB : public Print {
public:
    size_t write(uint8_t c) override { vigilar(c); return (fputc((int)c, stdout) == EOF) ? 0 : 1; }
    size_t write(const uint8_t *b, size_t n) override { for (size_t k = 0; k < n; k++) vigilar(b[k]); return fwrite(b, 1, n, stdout); }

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

/* ---- De vega_lazo.cpp ---- */
void avisar(aviso_cod_t cod, int motor, uint8_t motivo, float valor);   /* aviso a la tarea de informe */
ConsolaUSB &lazo_consola(void);
bool lazo_sesion_eq(void);                   /* hay sesion de equilibrio abierta */
float *lazo_base(void);                      /* posicion de cada eje al cerrar el lazo (rad) */
void seg_empezar(int tipo, uint32_t pulso_k, int64_t ahora, float x_cm, float xref_cm);

/* Lo que deja una pasada de eq_ley para las medidas (lo suma eqv_sumar a la ventana y a la sesion) */
typedef struct {
    bool     hecha;
    float    err_gr, gy, u, ws, techo;
    float    av_gr[2];
    bool     sat, cruce;
    uint32_t edad_us;
    uint32_t muestra_us;
    uint32_t lat_us;
    float    x_cm, xref_cm;
    bool     th0_tope;            /* theta0 en su tope de 8 gr */
    float    ucomp;               /* u_comp de esta pasada (V) */
    bool     comp_activa;
    bool     comp_cambio;
    float    psi, ref, e_psi, gz, ug;   /* rumbo, referencia, error (gr), gz (rad/s), u_giro (V) */
    bool     g_tope, g_presu;     /* giro en su tope de 0,8 V / recortado por el presupuesto */
} eq_pasada_t;

/* ---- De vega_lazo_medida.cpp: seguimientos y ventanas ---- */
void vega_lazo_medida_iniciar(vega_estado_t *e);
void seg_cerrar(bool interrumpido, uint8_t motivo);
void seg_pasada(int64_t ahora, float x_cm);
void gir_empezar(int64_t ahora, int off_de, int off_a, float psi);
void gir_cerrar(bool interrumpido, uint8_t motivo);
void gir_pasada(int64_t ahora, float e, float psi, float err, float u, float ug,
                bool sat, bool tope, bool presu, float dx);
void alt_seg_cerrar(bool interrumpido, uint8_t motivo);
void alt_seg_empezar(int tipo, int64_t ahora, int de, int a, float dur);
void alt_seg_pasada(int64_t ahora, float err, float pitch, float roll, float u, bool sat, float dx);
void eqv_sumar(eqv_t *v, const eq_pasada_t *p, uint32_t dt, uint32_t calc);
/* ---- De vega_lazo.cpp, para vega_lazo_medida.cpp ---- */
float alt_base_actual(void);
