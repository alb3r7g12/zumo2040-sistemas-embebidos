// Pruebas unitarias del módulo DSP (tonos.c, el mismo que corre en la Pico 2 W).
// Cada caso imprime PASS o FAIL; el programa regresa 0 solo si todos pasan.
//   1-2. FIR: fase lineal, ganancia en los tonos, atenuación entre tonos y búfer circular
//        igual a la convolución directa.
//   3.   IIR: polos dentro del círculo unitario, 0 dB en el tono y -3 dB en los bordes.
//   4.   Respuesta medida con una senoidal = la calculada con los coeficientes.
//   5.   Goertzel = bin de la DFT calculado con la suma directa.
//   6-10. Detector: cada tono da su comando una sola vez, el ruido solo no da comando,
//        dos tonos a la vez se rechazan (ambiguo), un tono corto se rechaza (duración)
//        y con SNR baja el canal sin filtro rechaza mientras FIR e IIR aceptan.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "senal.h"
#include "tonos.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int n_pass = 0, n_fail = 0;

static void check(int ok, const char *name) {
    printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
    if (ok) n_pass++; else n_fail++;
}

static double db(double g) { return 20.0 * log10(g + 1e-15); }

// Frecuencias que deben quedar atenuadas: DC, red eléctrica, entre tonos y fuera.
static const double STOP_HZ[] = { 0, 60, 120, 500, 1000, 1500, 2000, 3000, 6000 };
#define N_STOP (int)(sizeof STOP_HZ / sizeof STOP_HZ[0])

static void test_fir(void) {
    static fir_t f;
    fir_disenar(&f);
    int sim = 1;
    for (int n = 0; n < FIR_TAPS; n++) if (f.h[n] != f.h[FIR_ORDEN - n]) sim = 0;
    check(sim, "FIR: coeficientes simetricos (fase lineal, retardo M/2 = 8 ms)");

    int ok = 1;
    for (int k = 0; k < TONOS_COUNT; k++) {
        double g = db(fir_magnitud(&f, TONOS_HZ[k]));
        printf("      %.0f Hz: %+.2f dB\n", TONOS_HZ[k], g);
        if (fabs(g) > 0.5) ok = 0;
    }
    double peor = -999.0;
    for (int i = 0; i < N_STOP; i++) {
        double g = db(fir_magnitud(&f, STOP_HZ[i]));
        if (g > peor) peor = g;
    }
    printf("      peor rechazo en DC, 60, 120, 500, 1000, 1500, 2000, 3000, 6000 Hz: %.1f dB\n", peor);
    check(ok && peor < -40.0, "FIR: 0 +-0.5 dB en los tonos y <= -40 dB entre y fuera de ellos");

    // Búfer circular contra la convolución directa en double.
    enum { N = 3000 };
    static float x[N];
    azar_t a;
    azar_init(&a, 7);
    for (int i = 0; i < N; i++) x[i] = (float)azar_gauss(&a);
    double err = 0.0;
    for (int n = 0; n < N; n++) {
        double ref = 0.0;
        for (int k = 0; k < FIR_TAPS && k <= n; k++) ref += (double)f.h[k] * x[n - k];
        double e = fabs(fir_filtrar(&f, x[n]) - ref);
        if (e > err) err = e;
    }
    printf("      error maximo contra la convolucion directa: %.2e\n", err);
    check(err < 1e-4, "FIR: bufer circular = convolucion directa (3000 muestras)");
}

static void test_iir(void) {
    static iir_banco_t b;
    iir_disenar(&b);
    double rmax = 0.0;
    for (int k = 0; k < TONOS_COUNT; k++)
        for (int s = 0; s < IIR_SECCIONES; s++) {
            double r = hypot(b.s[k][s].polo_re, b.s[k][s].polo_im);
            if (r > rmax) rmax = r;
        }
    printf("      |polo| maximo: %.5f\n", rmax);
    int ok = rmax < 1.0;
    for (int k = 0; k < TONOS_COUNT; k++) {
        double g0 = db(iir_magnitud_tono(&b, k, TONOS_HZ[k]));
        double g1 = db(iir_magnitud_tono(&b, k, TONOS_HZ[k] - 0.5 * TONOS_BANDA_HZ));
        double g2 = db(iir_magnitud_tono(&b, k, TONOS_HZ[k] + 0.5 * TONOS_BANDA_HZ));
        printf("      rama %.0f Hz: %+.2f dB en el tono, %+.2f / %+.2f dB en los bordes\n",
               TONOS_HZ[k], g0, g1, g2);
        if (fabs(g0) > 0.1 || fabs(g1 + 3.01) > 0.3 || fabs(g2 + 3.01) > 0.3) ok = 0;
    }
    double peor = -999.0;
    for (int i = 0; i < N_STOP; i++) {
        double g = db(iir_magnitud(&b, STOP_HZ[i]));
        if (g > peor) peor = g;
    }
    printf("      peor rechazo del banco en DC ... 6000 Hz: %.1f dB\n", peor);
    check(ok && peor < -40.0,
          "IIR: polos en |z| < 1, 0 dB en el tono, -3 dB en los bordes (pre-warping), <= -40 dB fuera");
}

// Amplitud de salida en estado estable con una senoidal de amplitud 1.
static double amplitud_medida(canal_t *c, double hz) {
    enum { N = 8000, M = 4000 };
    double s = 0.0;
    for (int i = 0; i < N; i++) {
        float y = canal_filtrar(c, (float)sin(2.0 * M_PI * hz * i / TONOS_FS_HZ));
        if (i >= N - M) s += (double)y * y;
    }
    return sqrt(2.0 * s / M);
}

static void test_respuesta_medida(void) {
    static canal_t c[2];
    canal_init(&c[0], FILTRO_FIR);
    canal_init(&c[1], FILTRO_IIR);
    const double hz[] = { 1250, 1290, 1500, 1750, 2200 };
    int ok = 1;
    for (int i = 0; i < 5; i++) {
        double mf = amplitud_medida(&c[0], hz[i]), cf = fir_magnitud(&c[0].f.fir, hz[i]);
        double mi = amplitud_medida(&c[1], hz[i]), ci = iir_magnitud(&c[1].f.iir, hz[i]);
        printf("      %4.0f Hz: FIR %+.2f/%+.2f dB, IIR %+.2f/%+.2f dB (medida/calculada)\n",
               hz[i], db(mf), db(cf), db(mi), db(ci));
        if (fabs(db(mf) - db(cf)) > 0.5 && db(cf) > -40) ok = 0;
        if (fabs(db(mi) - db(ci)) > 0.5 && db(ci) > -40) ok = 0;
    }
    check(ok, "FIR e IIR en float: respuesta medida = calculada (+-0.5 dB)");
}

static void test_goertzel(void) {
    float x[TONOS_VENTANA] = { 0 };
    senal_tono(x, TONOS_VENTANA, 1250.0, 0.3, 0);
    senal_tono(x, TONOS_VENTANA, 1312.5, 0.2, 0);   // otro bin, no debe sumar
    azar_t a;
    azar_init(&a, 3);
    for (int i = 0; i < TONOS_VENTANA; i++) x[i] += (float)(0.05 * azar_gauss(&a));
    int ok = 1;
    for (int k = 0; k < TONOS_COUNT; k++) {
        goertzel_t g;
        goertzel_init(&g, TONOS_HZ[k]);
        for (int i = 0; i < TONOS_VENTANA; i++) goertzel_paso(&g, x[i]);
        double pg = goertzel_fin(&g);
        int bin = (int)lround(TONOS_VENTANA * TONOS_HZ[k] / TONOS_FS_HZ);
        double re = 0, im = 0;
        for (int i = 0; i < TONOS_VENTANA; i++) {
            re += x[i] * cos(2.0 * M_PI * bin * i / TONOS_VENTANA);
            im -= x[i] * sin(2.0 * M_PI * bin * i / TONOS_VENTANA);
        }
        double pd = re * re + im * im;
        printf("      bin %d: Goertzel %.3f, DFT %.3f\n", bin, pg, pd);
        if (fabs(pg - pd) > 1e-3 * pd + 1e-3) ok = 0;
    }
    check(ok, "Goertzel = |X(k)|^2 de la DFT directa en los bins 40 y 56");
}

// ------------------------------------------------------------- detector ----

typedef struct { int n; int tono[8]; int ventana[8]; } comandos_t;

// Calibra con ruido solo y luego procesa x. Ruido gaussiano de desviación sigma.
static comandos_t correr(filtro_t filtro, const float *x, int n, double sigma, uint64_t semilla) {
    static canal_t c;
    canal_init(&c, filtro);
    azar_t a;
    azar_init(&a, semilla);
    ventana_t v;
    comandos_t out = { 0 };
    for (int i = 0; i < TONOS_CAL_VENTANAS * TONOS_VENTANA; i++)
        canal_muestra(&c, (float)(sigma * azar_gauss(&a)), &v);
    for (int i = 0, w = 0; i < n; i++)
        if (canal_muestra(&c, x[i] + (float)(sigma * azar_gauss(&a)), &v)) {
            if (v.comando >= 0 && out.n < 8) {
                out.tono[out.n] = v.comando;
                out.ventana[out.n++] = w;
            }
            w++;
        }
    return out;
}

#define SEG (TONOS_VENTANA * 32)   // 1.02 s
static float sig[3 * SEG];

static void armar(double a1, double a2, int largo) {
    for (int i = 0; i < 3 * SEG; i++) sig[i] = 0.0f;
    // El tono empieza a la mitad de una ventana (el peor caso para la confirmación).
    int ini = SEG + TONOS_VENTANA / 2;
    senal_tono(sig + ini, largo, TONOS_HZ[0], a1, 0);
    senal_tono(sig + ini, largo, TONOS_HZ[1], a2, 0);
}

static void test_detector(void) {
    const double sigma = 0.002;
    for (int t = 0; t < TONOS_COUNT; t++) {
        armar(t == 0 ? 0.1 : 0.0, t == 1 ? 0.1 : 0.0, SEG);
        int ok = 1;
        for (int f = 0; f < FILTRO_COUNT; f++) {
            comandos_t c = correr((filtro_t)f, sig, 3 * SEG, sigma, 11 + f);
            int latencia = c.n ? c.ventana[0] - 32 : -1;   // ventanas desde que empieza el tono
            printf("      %s: %d comando(s), tono %d, %d ventanas despues del inicio\n",
                   FILTRO_NOMBRE[f], c.n, c.n ? c.tono[0] + 1 : 0, latencia);
            if (c.n != 1 || c.tono[0] != t || latencia > TONOS_CONFIRMAR + 1) ok = 0;
        }
        char name[96];
        snprintf(name, sizeof name, "Detector: tono %.0f Hz -> un solo comando %d en <= %d ventanas",
                 TONOS_HZ[t], t + 1, TONOS_CONFIRMAR + 1);
        check(ok, name);
    }

    armar(0.0, 0.0, SEG);
    int ok = 1;
    for (int f = 0; f < FILTRO_COUNT; f++) if (correr((filtro_t)f, sig, 3 * SEG, sigma, 21).n) ok = 0;
    check(ok, "Detector: solo ruido (3 s) -> ningun comando");

    armar(0.1, 0.1, SEG);
    ok = 1;
    for (int f = 0; f < FILTRO_COUNT; f++) if (correr((filtro_t)f, sig, 3 * SEG, sigma, 31).n) ok = 0;
    check(ok, "Detector: los dos tonos con la misma amplitud -> rechazo por ambiguedad");

    armar(0.1, 0.0, (TONOS_CONFIRMAR - 2) * TONOS_VENTANA);
    ok = 1;
    for (int f = 0; f < FILTRO_COUNT; f++) if (correr((filtro_t)f, sig, 3 * SEG, sigma, 41).n) ok = 0;
    check(ok, "Detector: tono de 96 ms (menos de 5 ventanas) -> rechazo por duracion");

    // SNR de -10 dB en toda la banda (ruido de 8 kHz): el canal sin filtro estima la SNR
    // con toda la banda y rechaza; FIR e IIR dejan solo las bandas de los tonos.
    const double amp = 0.1, sigma_baja = amp / sqrt(2.0) * pow(10.0, 10.0 / 20.0);
    armar(amp, 0.0, SEG);
    comandos_t c0 = correr(FILTRO_NINGUNO, sig, 3 * SEG, sigma_baja, 51);
    comandos_t c1 = correr(FILTRO_FIR, sig, 3 * SEG, sigma_baja, 52);
    comandos_t c2 = correr(FILTRO_IIR, sig, 3 * SEG, sigma_baja, 53);
    printf("      SNR -10 dB: sin filtro %d, FIR %d, IIR %d comando(s)\n", c0.n, c1.n, c2.n);
    check(c0.n == 0 && c1.n == 1 && c1.tono[0] == 0 && c2.n == 1 && c2.tono[0] == 0,
          "Detector: SNR -10 dB -> sin filtro rechaza (SNR baja), FIR e IIR dan el comando 1");
}

int main(void) {
    test_fir();
    test_iir();
    test_respuesta_medida();
    test_goertzel();
    test_detector();
    printf("\n%d PASS, %d FAIL\n", n_pass, n_fail);
    return n_fail ? 1 : 0;
}
