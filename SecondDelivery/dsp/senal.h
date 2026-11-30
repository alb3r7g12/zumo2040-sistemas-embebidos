// Señales de prueba para la PC (test_tonos.c y banco.c): tonos y ruido blanco gaussiano.
#ifndef SENAL_H
#define SENAL_H

#include <stdint.h>

// Generador congruencial de 64 bits (reproducible con la semilla) y Box-Muller.
typedef struct { uint64_t s; int tiene; double guardado; } azar_t;
void azar_init(azar_t *a, uint64_t semilla);
double azar_uniforme(azar_t *a);   // (0, 1)
double azar_gauss(azar_t *a);      // media 0, varianza 1

// x[i] += amp·sin(2π·hz·(i + i0)/Fs) para i en [0, n).
void senal_tono(float *x, int n, double hz, double amp, long i0);

// Potencia media de x.
double senal_potencia(const float *x, int n);

#endif
