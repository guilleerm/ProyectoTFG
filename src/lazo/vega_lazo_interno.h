#pragma once
/* VEGA lazo: lo que el lazo comparte con calibracion y ensayos (no es para el resto de modulos). */
#include <stdio.h>
#include "esp_simplefoc.h"
#include "vega_tipos.h"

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
