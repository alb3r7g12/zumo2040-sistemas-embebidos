#include "senal.h"
#include <math.h>
#include "tonos.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void azar_init(azar_t *a, uint64_t semilla) {
    a->s = semilla * 2862933555777941757ULL + 3037000493ULL;
    a->tiene = 0;
}

double azar_uniforme(azar_t *a) {
    a->s = a->s * 6364136223846793005ULL + 1442695040888963407ULL;
    return ((double)(a->s >> 11) + 0.5) / 9007199254740992.0;   // 2^53
}

double azar_gauss(azar_t *a) {
    if (a->tiene) { a->tiene = 0; return a->guardado; }
    double u1 = azar_uniforme(a), u2 = azar_uniforme(a);
    double r = sqrt(-2.0 * log(u1));
    a->guardado = r * sin(2.0 * M_PI * u2);
    a->tiene = 1;
    return r * cos(2.0 * M_PI * u2);
}

void senal_tono(float *x, int n, double hz, double amp, long i0) {
    double w = 2.0 * M_PI * hz / TONOS_FS_HZ;
    for (int i = 0; i < n; i++) x[i] += (float)(amp * sin(w * (double)(i + i0)));
}

double senal_potencia(const float *x, int n) {
    double s = 0.0;
    for (int i = 0; i < n; i++) s += (double)x[i] * x[i];
    return n ? s / n : 0.0;
}
