#pragma once
/* VEGA lazo: lo que el lazo comparte con su fichero de medida, calibracion y ensayos (no es para el resto de modulos). */
#include <stdio.h>
#include "esp_simplefoc.h"
#include "vega_tipos.h"
#include "vega_estado.h"

/* Consola para los mensajes de la libreria */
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

void avisar(aviso_cod_t cod, int motor, uint8_t motivo, float valor);
ConsolaUSB &lazo_consola(void);
bool lazo_sesion_eq(void);
float *lazo_base(void);
void seg_empezar(int tipo, uint32_t pulso_k, int64_t ahora, float x_cm, float xref_cm);

/* Suma una pasada a una ventana (EQV o EQS) */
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

/* vega_lazo_medida.cpp */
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
/* vega_lazo.cpp, para vega_lazo_medida.cpp */
float alt_base_actual(void);
