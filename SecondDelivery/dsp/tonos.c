#include "tonos.h"
#include <complex.h>
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

const float TONOS_HZ[TONOS_COUNT] = { 1250.0f, 1750.0f };   // campo 1, campo 2
const char *const FILTRO_NOMBRE[FILTRO_COUNT] = { "sin_filtro", "fir", "iir" };
const char *const VEREDICTO_NOMBRE[VENTANA_TONO + 1] = {
    "calibrando", "nada", "ambigua", "snr_baja", "tono" };

// ------------------------------------------------------------------- FIR ----

// Respuesta ideal: suma de pasa-bandas [f_k - B/2, f_k + B/2]. Cada uno es la resta
// de dos pasa-bajas ideales, sin(ω2·m)/(π·m) - sin(ω1·m)/(π·m) = 2·cos(ω0·m)·sin(Δ·m)/(π·m)
// con m = n - M/2 y Δ = π·B/Fs. Se trunca a M+1 muestras con la ventana de Hamming y se
// normaliza para que la ganancia promedio en los tonos sea 1.
void fir_disenar(fir_t *f) {
    const double half = 0.5 * FIR_ORDEN;
    const double delta = M_PI * TONOS_BANDA_HZ / TONOS_FS_HZ;
    for (int n = 0; n < FIR_TAPS; n++) {
        double m = n - half, hd = 0.0;
        for (int k = 0; k < TONOS_COUNT; k++) {
            double w0 = 2.0 * M_PI * TONOS_HZ[k] / TONOS_FS_HZ;
            hd += (m == 0.0) ? 2.0 * delta / M_PI : 2.0 * cos(w0 * m) * sin(delta * m) / (M_PI * m);
        }
        double w = 0.54 - 0.46 * cos(2.0 * M_PI * n / FIR_ORDEN);
        f->h[n] = (float)(hd * w);
    }
    double g = 0.0;
    for (int k = 0; k < TONOS_COUNT; k++) g += fir_magnitud(f, TONOS_HZ[k]);
    g /= TONOS_COUNT;
    for (int n = 0; n < FIR_TAPS; n++) f->h[n] = (float)(f->h[n] / g);
    memset(f->x, 0, sizeof f->x);
    f->i = 0;
}

// Coeficientes simétricos (h[k] = h[M-k]): se suman primero las dos muestras que
// comparten coeficiente, M/2 + 1 = 129 multiplicaciones en vez de 257.
TONOS_RAMFUNC float fir_filtrar(fir_t *f, float x) {
    f->i = (f->i == 0) ? FIR_TAPS - 1 : f->i - 1;
    f->x[f->i] = f->x[f->i + FIR_TAPS] = x;
    const float *w = &f->x[f->i];   // w[k] = x[n-k]
    // Cuatro sumas parciales: cada multiplicación-acumulación ya no espera a la anterior
    // (en el Cortex-M33 la cadena de una sola suma costaba ~11 µs por muestra).
    float a0 = f->h[FIR_ORDEN / 2] * w[FIR_ORDEN / 2], a1 = 0.0f, a2 = 0.0f, a3 = 0.0f;
    for (int k = 0; k < FIR_ORDEN / 2; k += 4) {
        a0 += f->h[k] * (w[k] + w[FIR_ORDEN - k]);
        a1 += f->h[k + 1] * (w[k + 1] + w[FIR_ORDEN - k - 1]);
        a2 += f->h[k + 2] * (w[k + 2] + w[FIR_ORDEN - k - 2]);
        a3 += f->h[k + 3] * (w[k + 3] + w[FIR_ORDEN - k - 3]);
    }
    return (a0 + a1) + (a2 + a3);
}

double fir_magnitud(const fir_t *f, double hz) {
    double w = 2.0 * M_PI * hz / TONOS_FS_HZ;
    double complex acc = 0.0;
    for (int n = 0; n < FIR_TAPS; n++) acc += f->h[n] * cexp(-I * w * n);
    return cabs(acc);
}

// ------------------------------------------------------------------- IIR ----

static double complex biquad_h(const biquad_t *s, double w) {
    double complex z1 = cexp(-I * w), z2 = z1 * z1;
    return (s->b0 + s->b1 * z1 + s->b2 * z2) / (1.0 + s->a1 * z1 + s->a2 * z2);
}

// Por tono:
//  1. Pre-warping de los bordes de banda: Ω = 2·Fs·tan(ω/2). Ω0 = √(Ω1·Ω2), B = Ω2 - Ω1.
//  2. Polos del prototipo Butterworth (Ωc = 1): p_m = e^{jπ(2m+N+1)/(2N)}.
//  3. Pasa-bajas -> pasa-banda: s -> (s² + Ω0²)/(B·s). Cada polo p da dos polos
//     s = (p·B ± √(p²B² - 4Ω0²))/2; con los de su conjugado forman dos bicuadráticas.
//     Los ceros quedan N en s = 0 y N en s = ∞.
//  4. Bilineal: z = (2Fs + s)/(2Fs - s). s = 0 -> z = 1 y s = ∞ -> z = -1, así que cada
//     sección lleva el numerador (1 - z⁻¹)(1 + z⁻¹) = 1 - z⁻²; sus polos son z y z*:
//     a1 = -2·Re(z), a2 = |z|².
//  5. La ganancia de cada sección se ajusta a 1 en la frecuencia del tono.
void iir_disenar(iir_banco_t *b) {
    const double fs2 = 2.0 * TONOS_FS_HZ;
    for (int k = 0; k < TONOS_COUNT; k++) {
        double f1 = TONOS_HZ[k] - 0.5 * TONOS_BANDA_HZ, f2 = TONOS_HZ[k] + 0.5 * TONOS_BANDA_HZ;
        double o1 = fs2 * tan(M_PI * f1 / TONOS_FS_HZ), o2 = fs2 * tan(M_PI * f2 / TONOS_FS_HZ);
        double o0sq = o1 * o2, bw = o2 - o1;
        int sec = 0;
        for (int m = 0; m < IIR_ORDEN_PROTO / 2; m++) {   // polos del semiplano superior
            double complex p = cexp(I * M_PI * (2.0 * m + IIR_ORDEN_PROTO + 1) / (2.0 * IIR_ORDEN_PROTO));
            if (cimag(p) < 0) p = conj(p);
            double complex r = csqrt(p * p * bw * bw - 4.0 * o0sq);
            double complex sp[2] = { 0.5 * (p * bw + r), 0.5 * (p * bw - r) };
            for (int j = 0; j < 2; j++) {
                double complex s = sp[j];
                if (cimag(s) < 0) s = conj(s);
                double complex z = (fs2 + s) / (fs2 - s);
                biquad_t *q = &b->s[k][sec++];
                q->b0 = 1.0f; q->b1 = 0.0f; q->b2 = -1.0f;
                q->a1 = (float)(-2.0 * creal(z));
                q->a2 = (float)(creal(z) * creal(z) + cimag(z) * cimag(z));
                q->polo_re = creal(z);
                q->polo_im = cimag(z);
                double g = 1.0 / cabs(biquad_h(q, 2.0 * M_PI * TONOS_HZ[k] / TONOS_FS_HZ));
                q->b0 = (float)g;
                q->b2 = (float)-g;
                q->w1 = q->w2 = 0.0f;
            }
        }
    }
}

TONOS_RAMFUNC static inline float biquad_paso(biquad_t *s, float x) {
    float w = x - s->a1 * s->w1 - s->a2 * s->w2;
    float y = s->b0 * w + s->b1 * s->w1 + s->b2 * s->w2;
    s->w2 = s->w1;
    s->w1 = w;
    return y;
}

TONOS_RAMFUNC float iir_filtrar(iir_banco_t *b, float x) {
    float y = 0.0f;
    for (int k = 0; k < TONOS_COUNT; k++) {
        float v = x;
        for (int s = 0; s < IIR_SECCIONES; s++) v = biquad_paso(&b->s[k][s], v);
        y += v;
    }
    return y;
}

double iir_magnitud_tono(const iir_banco_t *b, int tono, double hz) {
    double w = 2.0 * M_PI * hz / TONOS_FS_HZ;
    double complex h = 1.0;
    for (int s = 0; s < IIR_SECCIONES; s++) h *= biquad_h(&b->s[tono][s], w);
    return cabs(h);
}

double iir_magnitud(const iir_banco_t *b, double hz) {
    double w = 2.0 * M_PI * hz / TONOS_FS_HZ;
    double complex sum = 0.0;
    for (int k = 0; k < TONOS_COUNT; k++) {
        double complex h = 1.0;
        for (int s = 0; s < IIR_SECCIONES; s++) h *= biquad_h(&b->s[k][s], w);
        sum += h;
    }
    return cabs(sum);
}

// -------------------------------------------------------------- Goertzel ----

void goertzel_init(goertzel_t *g, float hz) {
    double k = round(TONOS_VENTANA * hz / TONOS_FS_HZ);
    g->coef = (float)(2.0 * cos(2.0 * M_PI * k / TONOS_VENTANA));
    g->s1 = g->s2 = 0.0f;
}

TONOS_RAMFUNC float goertzel_fin(goertzel_t *g) {
    float p = g->s1 * g->s1 + g->s2 * g->s2 - g->coef * g->s1 * g->s2;
    g->s1 = g->s2 = 0.0f;
    return p > 0.0f ? p : 0.0f;
}

// ---------------------------------------------------------------- canal ----

void canal_calibrar(canal_t *c) {
    c->cal_restantes = TONOS_CAL_VENTANAS;
    for (int k = 0; k < TONOS_COUNT; k++) c->cal_suma[k] = 0.0f;
    c->candidato = -1;
    c->racha = c->sin_tono = 0;
    c->enganchado = false;
}

void canal_init(canal_t *c, filtro_t filtro) {
    memset(c, 0, sizeof *c);
    c->filtro = filtro;
    if (filtro == FILTRO_FIR) fir_disenar(&c->f.fir);
    else if (filtro == FILTRO_IIR) iir_disenar(&c->f.iir);
    for (int k = 0; k < TONOS_COUNT; k++) goertzel_init(&c->g[k], TONOS_HZ[k]);
    canal_calibrar(c);
}

TONOS_RAMFUNC float canal_filtrar(canal_t *c, float x) {
    switch (c->filtro) {
    case FILTRO_FIR: return fir_filtrar(&c->f.fir, x);
    case FILTRO_IIR: return iir_filtrar(&c->f.iir, x);
    default:         return x;
    }
}

// Potencia de una senoidal de amplitud A en un bin exacto: |X(k)|² = (A·N/2)², y su
// potencia es A²/2 = 2·|X(k)|²/N².
#define POT_DE_GOERTZEL (2.0f / ((float)TONOS_VENTANA * (float)TONOS_VENTANA))

static void validar(canal_t *c, ventana_t *v) {
    int best = 0;
    for (int k = 1; k < TONOS_COUNT; k++) if (v->potencia[k] > v->potencia[best]) best = k;
    float otro = 0.0f;
    for (int k = 0; k < TONOS_COUNT; k++) if (k != best && v->potencia[k] > otro) otro = v->potencia[k];
    float ruido = v->potencia_salida - v->potencia[best];
    if (ruido < 1e-12f) ruido = 1e-12f;
    v->tono = best;
    v->snr_db = 10.0f * log10f((v->potencia[best] + 1e-12f) / ruido);
    v->comando = -1;

    if (c->cal_restantes > 0) {
        for (int k = 0; k < TONOS_COUNT; k++) c->cal_suma[k] += v->potencia[k];
        if (--c->cal_restantes == 0)
            for (int k = 0; k < TONOS_COUNT; k++) {
                float u = TONOS_FACTOR_CAL * c->cal_suma[k] / TONOS_CAL_VENTANAS;
                c->umbral[k] = u > TONOS_UMBRAL_MIN ? u : TONOS_UMBRAL_MIN;
            }
        v->veredicto = VENTANA_CALIBRANDO;
        return;
    }
    if (v->potencia[best] < c->umbral[best]) v->veredicto = VENTANA_NADA;
    else if (v->potencia[best] < TONOS_DOMINIO * otro) v->veredicto = VENTANA_AMBIGUA;
    else if (v->snr_db < TONOS_SNR_MIN_DB) v->veredicto = VENTANA_SNR_BAJA;
    else v->veredicto = VENTANA_TONO;

    if (v->veredicto == VENTANA_TONO) {
        if (best != c->candidato) { c->candidato = best; c->racha = 0; c->enganchado = false; }
        c->racha++;
        c->sin_tono = 0;
        if (c->racha >= TONOS_CONFIRMAR && !c->enganchado) {
            c->enganchado = true;
            v->comando = best;
        }
    } else {
        c->racha = 0;
        if (++c->sin_tono >= TONOS_LIBERAR) { c->candidato = -1; c->enganchado = false; }
    }
}

TONOS_RAMFUNC bool canal_muestra(canal_t *c, float x, ventana_t *v) {
    float y = c->y = canal_filtrar(c, x);
    for (int k = 0; k < TONOS_COUNT; k++) goertzel_paso(&c->g[k], y);
    c->suma_y2 += y * y;
    if (++c->n < TONOS_VENTANA) return false;
    for (int k = 0; k < TONOS_COUNT; k++) v->potencia[k] = POT_DE_GOERTZEL * goertzel_fin(&c->g[k]);
    v->potencia_salida = c->suma_y2 / TONOS_VENTANA;
    c->suma_y2 = 0.0f;
    c->n = 0;
    validar(c, v);
    return true;
}
