// Banco de pruebas del módulo DSP en la PC. Usa el MISMO tonos.c que la Pico 2 W.
//
// La señal de prueba es un tono de comando contaminado con tres ruidos de la misma
// potencia (REQ-AUD-03): AWGN sintetizado aquí y dos archivos de NoiseX-92
// (ruidos/factory1.wav y ruidos/volvo.wav por omisión; RUIDO1 / RUIDO2 para cambiarlos).
// Los WAV de NoiseX vienen a 19.98 kHz y se llevan a 16 kHz con interpolación lineal.
// La SNR es la potencia del tono entre la potencia total del ruido, en toda la banda.
//
//   ./banco coef                 coeficientes FIR (coef_fir.csv) e IIR con polos (coef_iir.csv)
//   ./banco respuesta            |H| de FIR e IIR de 0 a 8 kHz (respuesta.csv)
//   ./banco espectro [snr] [t]   FFT antes/después y ganancia en SNR (espectro.csv); t = 1 o 2
//   ./banco estres [ensayos]     tasa de acierto de +10 a -25 dB, sin filtro/FIR/IIR (estres.csv)
//   ./banco tiempos              µs por muestra de cada canal en esta PC
//   ./banco wav <tono> <snr> <archivo.wav>   audio para reproducir en el laboratorio
//
// LIMPIA=captura.txt toma la señal limpia de una captura de la Pico (tecla c del monitor
// serial: una muestra del ADC por línea) en vez del tono sintetizado (solo espectro y wav).
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include "fft.h"
#include "senal.h"
#include "tonos.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define AMP_TONO 0.1   // amplitud del tono (±1 = escala completa del ADC)
#define FS ((int)TONOS_FS_HZ)

// ------------------------------------------------------------- archivos ----

static void morir(const char *msg) {
    fprintf(stderr, "%s\n", msg);
    exit(1);
}

static FILE *abrir(const char *nombre) {
    FILE *f = fopen(nombre, "w");
    if (!f) morir("no se pudo escribir un archivo de salida");
    return f;
}

static uint32_t le32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

// Lee un WAV PCM de 16 bits mono y lo pasa a 16 kHz (interpolación lineal), normalizado
// a potencia 1.
static float *leer_ruido(const char *nombre, long *n_out) {
    char ruta[256];
    snprintf(ruta, sizeof ruta, "ruidos/%s.wav", nombre);
    FILE *f = fopen(ruta, "rb");
    if (!f) {
        fprintf(stderr, "falta %s: corre `make ruidos` (descarga NoiseX-92)\n", ruta);
        exit(1);
    }
    uint8_t h[12], ch[8];
    if (fread(h, 1, 12, f) != 12 || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4)) morir("WAV invalido");
    uint32_t fs_in = 0;
    int16_t *pcm = NULL;
    long n_in = 0;
    while (fread(ch, 1, 8, f) == 8) {
        uint32_t len = le32(ch + 4);
        if (!memcmp(ch, "fmt ", 4)) {
            uint8_t fmt[16];
            if (len < 16 || fread(fmt, 1, 16, f) != 16) morir("WAV invalido");
            if (fmt[0] != 1 || fmt[2] != 1 || fmt[14] != 16) morir("el WAV debe ser PCM de 16 bits mono");
            fs_in = le32(fmt + 4);
            fseek(f, len - 16, SEEK_CUR);
        } else if (!memcmp(ch, "data", 4)) {
            n_in = len / 2;
            pcm = malloc(len);
            if (!pcm || fread(pcm, 2, n_in, f) != (size_t)n_in) morir("WAV truncado");
            break;
        } else {
            fseek(f, len, SEEK_CUR);
        }
    }
    fclose(f);
    if (!pcm || !fs_in) morir("WAV sin datos");

    long n = (long)((double)(n_in - 1) * FS / fs_in);
    float *out = malloc(sizeof(float) * n);
    double p = 0.0;
    for (long i = 0; i < n; i++) {
        double t = (double)i * fs_in / FS;
        long j = (long)t;
        double fr = t - j;
        out[i] = (float)((1.0 - fr) * pcm[j] + fr * pcm[j + 1]);
        p += (double)out[i] * out[i];
    }
    free(pcm);
    float g = (float)(1.0 / sqrt(p / n));
    for (long i = 0; i < n; i++) out[i] *= g;
    *n_out = n;
    return out;
}

typedef struct { float *x[2]; long n[2]; azar_t azar; } ruido_t;

static void ruido_init(ruido_t *r, uint64_t semilla) {
    const char *r1 = getenv("RUIDO1"), *r2 = getenv("RUIDO2");
    r->x[0] = leer_ruido(r1 ? r1 : "factory1", &r->n[0]);
    r->x[1] = leer_ruido(r2 ? r2 : "volvo", &r->n[1]);
    azar_init(&r->azar, semilla);
}

// y[i] += ruido de potencia total pot (AWGN + NoiseX 1 + NoiseX 2, un tercio cada uno),
// desde un punto al azar de cada archivo.
static void ruido_sumar(ruido_t *r, float *y, int n, double pot) {
    double g = sqrt(pot / 3.0);
    long ini[2];
    for (int k = 0; k < 2; k++) ini[k] = (long)(azar_uniforme(&r->azar) * (r->n[k] - n - 1));
    for (int i = 0; i < n; i++)
        y[i] += (float)(g * (azar_gauss(&r->azar) + r->x[0][ini[0] + i] + r->x[1][ini[1] + i]));
}

// Señal limpia: tono sintetizado o captura de la Pico (LIMPIA).
static float *limpia(int tono, int n) {
    float *x = calloc(n, sizeof(float));
    const char *ruta = getenv("LIMPIA");
    if (!ruta) {
        senal_tono(x, n, TONOS_HZ[tono], AMP_TONO, 0);
        return x;
    }
    FILE *f = fopen(ruta, "r");
    if (!f) morir("no se pudo abrir LIMPIA");
    int m = 0;
    double v, media = 0.0;
    while (m < n && fscanf(f, "%lf", &v) == 1) { x[m++] = (float)v; media += v; }
    fclose(f);
    if (m < TONOS_VENTANA) morir("LIMPIA tiene muy pocas muestras");
    media /= m;
    for (int i = 0; i < n; i++) x[i] = (float)((x[i % m] - media) / 2048.0);   // se repite si es corta
    return x;
}

// ---------------------------------------------------------- subcomandos ----

static void coef(void) {
    static fir_t f;
    static iir_banco_t b;
    fir_disenar(&f);
    iir_disenar(&b);
    FILE *o = abrir("coef_fir.csv");
    fprintf(o, "n,h\n");
    for (int n = 0; n < FIR_TAPS; n++) fprintf(o, "%d,%.9e\n", n, f.h[n]);
    fclose(o);
    o = abrir("coef_iir.csv");
    fprintf(o, "tono_hz,seccion,b0,b1,b2,a1,a2,polo_re,polo_im,polo_abs\n");
    printf("Banco IIR: Butterworth N=%d -> pasa-banda de orden %d por tono, %d bicuadraticas\n",
           IIR_ORDEN_PROTO, 2 * IIR_ORDEN_PROTO, IIR_SECCIONES);
    printf("H_i(z) = b0 (1 - z^-2) / (1 + a1 z^-1 + a2 z^-2); ceros en z = 1 y z = -1\n");
    for (int k = 0; k < TONOS_COUNT; k++)
        for (int s = 0; s < IIR_SECCIONES; s++) {
            const biquad_t *q = &b.s[k][s];
            double r = hypot(q->polo_re, q->polo_im);
            fprintf(o, "%.0f,%d,%.9e,%.9e,%.9e,%.9e,%.9e,%.9f,%.9f,%.9f\n", TONOS_HZ[k], s,
                    q->b0, q->b1, q->b2, q->a1, q->a2, q->polo_re, q->polo_im, r);
            printf("  %.0f Hz sec %d: b0=%.6e a1=%+.6f a2=%.6f  polo %.5f%+.5fj |p|=%.5f %s\n",
                   TONOS_HZ[k], s, q->b0, q->a1, q->a2, q->polo_re, q->polo_im, r,
                   r < 1.0 ? "estable" : "INESTABLE");
        }
    fclose(o);
    printf("FIR: M=%d (%d coeficientes), h[M/2]=%.6e; escrito coef_fir.csv y coef_iir.csv\n",
           FIR_ORDEN, FIR_TAPS, f.h[FIR_ORDEN / 2]);
}

static void respuesta(void) {
    static fir_t f;
    static iir_banco_t b;
    fir_disenar(&f);
    iir_disenar(&b);
    FILE *o = abrir("respuesta.csv");
    fprintf(o, "hz,fir_db,iir_db\n");
    for (double hz = 0.0; hz <= TONOS_FS_HZ / 2; hz += 2.0)
        fprintf(o, "%.1f,%.3f,%.3f\n", hz, 20.0 * log10(fir_magnitud(&f, hz) + 1e-12),
                20.0 * log10(iir_magnitud(&b, hz) + 1e-12));
    fclose(o);
    printf("escrito respuesta.csv\n");
}

// Periodograma promediado (ventana de Hann de 512, sin traslape), en dB.
static void espectro_db(const float *x, int n, double *out) {
    static float re[TONOS_VENTANA], im[TONOS_VENTANA];
    int bloques = n / TONOS_VENTANA;
    for (int k = 0; k <= TONOS_VENTANA / 2; k++) out[k] = 0.0;
    for (int b = 0; b < bloques; b++) {
        for (int i = 0; i < TONOS_VENTANA; i++) {
            double w = 0.5 - 0.5 * cos(2.0 * M_PI * i / TONOS_VENTANA);
            re[i] = (float)(w * x[b * TONOS_VENTANA + i]);
            im[i] = 0.0f;
        }
        fft_radix2(re, im, TONOS_VENTANA);
        for (int k = 0; k <= TONOS_VENTANA / 2; k++) out[k] += (double)re[k] * re[k] + (double)im[k] * im[k];
    }
    for (int k = 0; k <= TONOS_VENTANA / 2; k++) out[k] = 10.0 * log10(out[k] / bloques + 1e-20);
}

static void filtrar(filtro_t filtro, const float *x, float *y, int n) {
    static canal_t c;
    canal_init(&c, filtro);
    for (int i = 0; i < n; i++) y[i] = canal_filtrar(&c, x[i]);
}

static void espectro(double snr_db, int tono) {
    enum { N = 4 * FS };
    ruido_t r;
    ruido_init(&r, 1);
    float *s = limpia(tono, N);
    double ps = senal_potencia(s, N);
    float *ru = calloc(N, sizeof(float)), *x = malloc(sizeof(float) * N);
    ruido_sumar(&r, ru, N, ps / pow(10.0, snr_db / 10.0));
    for (int i = 0; i < N; i++) x[i] = s[i] + ru[i];

    static double e[5][TONOS_VENTANA / 2 + 1];
    float *y = malloc(sizeof(float) * N), *ys = malloc(sizeof(float) * N), *yr = malloc(sizeof(float) * N);
    espectro_db(s, N, e[0]);
    espectro_db(x, N, e[1]);
    printf("SNR de entrada %.1f dB (tono %.0f Hz, ruido AWGN + %s + %s)\n", snr_db,
           TONOS_HZ[tono], getenv("RUIDO1") ? getenv("RUIDO1") : "factory1",
           getenv("RUIDO2") ? getenv("RUIDO2") : "volvo");
    for (int f = FILTRO_FIR; f <= FILTRO_IIR; f++) {
        filtrar((filtro_t)f, x, y, N);
        espectro_db(y, N, e[f + 1]);
        // Por linealidad, la salida es filtro(limpia) + filtro(ruido): SNR exacta de salida.
        filtrar((filtro_t)f, s, ys, N);
        filtrar((filtro_t)f, ru, yr, N);
        int skip = FS / 4;   // sin el transitorio inicial
        double so = senal_potencia(ys + skip, N - skip), no = senal_potencia(yr + skip, N - skip);
        printf("  %s: SNR de salida %.1f dB (ganancia %.1f dB)\n", FILTRO_NOMBRE[f],
               10.0 * log10(so / no), 10.0 * log10(so / no) - snr_db);
    }
    FILE *o = abrir("espectro.csv");
    fprintf(o, "hz,limpia_db,contaminada_db,fir_db,iir_db\n");
    for (int k = 0; k <= TONOS_VENTANA / 2; k++)
        fprintf(o, "%.2f,%.2f,%.2f,%.2f,%.2f\n", k * TONOS_FS_HZ / TONOS_VENTANA, e[0][k], e[1][k],
                e[2][k], e[3][k]);
    fclose(o);
    printf("escrito espectro.csv\n");
}

// Un ensayo: calibración con ruido (0.8 s), 1 s de ruido, 1 s de tono + ruido, 1 s de
// ruido. Acierto = exactamente un comando, el correcto, durante el tono o hasta 6
// ventanas después; falso = cualquier comando en los tramos de solo ruido o equivocado.
static void ensayo(ruido_t *r, double snr_db, int tono, int *acierto, int *falso) {
    enum { CAL = TONOS_CAL_VENTANAS * TONOS_VENTANA, SEGM = 32 * TONOS_VENTANA, N = CAL + 3 * SEGM };
    static float x[N];
    memset(x, 0, sizeof x);
    double pot = AMP_TONO * AMP_TONO / 2.0 / pow(10.0, snr_db / 10.0);
    // El tono empieza en un punto al azar de la ventana.
    int ini = CAL + SEGM + (int)(azar_uniforme(&r->azar) * TONOS_VENTANA);
    senal_tono(x + ini, SEGM, TONOS_HZ[tono], AMP_TONO, 0);
    ruido_sumar(r, x, N, pot);
    for (int f = 0; f < FILTRO_COUNT; f++) {
        static canal_t c;
        canal_init(&c, (filtro_t)f);
        int buenos = 0, malos = 0;
        ventana_t v;
        for (int i = 0; i < N; i++) {
            if (!canal_muestra(&c, x[i], &v) || v.comando < 0) continue;
            int en_tono = i >= ini && i < ini + SEGM + (TONOS_CONFIRMAR + 1) * TONOS_VENTANA;
            if (en_tono && v.comando == tono) buenos++;
            else malos++;
        }
        acierto[f] += (buenos == 1 && malos == 0);
        falso[f] += malos;
    }
}

static void estres(int ensayos) {
    ruido_t r;
    ruido_init(&r, 2);
    FILE *o = abrir("estres.csv");
    fprintf(o, "snr_db,acierto_sin_filtro,acierto_fir,acierto_iir,falsos_sin_filtro,falsos_fir,falsos_iir\n");
    printf("SNR dB | acierto %% sin filtro / FIR / IIR | comandos falsos (de %d ensayos)\n", ensayos);
    for (double snr = 10.0; snr >= -25.0; snr -= 2.5) {
        int ac[FILTRO_COUNT] = { 0 }, fa[FILTRO_COUNT] = { 0 };
        for (int e = 0; e < ensayos; e++) ensayo(&r, snr, e % TONOS_COUNT, ac, fa);
        fprintf(o, "%.1f", snr);
        for (int f = 0; f < FILTRO_COUNT; f++) fprintf(o, ",%.1f", 100.0 * ac[f] / ensayos);
        for (int f = 0; f < FILTRO_COUNT; f++) fprintf(o, ",%d", fa[f]);
        fprintf(o, "\n");
        printf("%6.1f | %5.1f %5.1f %5.1f | %d %d %d\n", snr, 100.0 * ac[0] / ensayos,
               100.0 * ac[1] / ensayos, 100.0 * ac[2] / ensayos, fa[0], fa[1], fa[2]);
    }
    fclose(o);
    printf("escrito estres.csv\n");
}

static double ahora_s(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + 1e-9 * t.tv_nsec;
}

static void tiempos(void) {
    enum { N = 20 * FS };
    float *x = malloc(sizeof(float) * N);
    azar_t a;
    azar_init(&a, 5);
    for (int i = 0; i < N; i++) x[i] = (float)(0.1 * azar_gauss(&a));
    // MAC por muestra: FIR plegado M/2+1; IIR 5 por bicuadrática; Goertzel 1 por tono
    // (más el cuadrado de la potencia de salida).
    const int mac[FILTRO_COUNT] = { TONOS_COUNT + 1, FIR_ORDEN / 2 + 1 + TONOS_COUNT + 1,
                                    5 * TONOS_COUNT * IIR_SECCIONES + TONOS_COUNT + 1 };
    const int bytes[FILTRO_COUNT] = { 0, (int)sizeof(fir_t), (int)sizeof(float) * 7 * TONOS_COUNT * IIR_SECCIONES };
    printf("canal,us_por_muestra_pc,mac_por_muestra,memoria_filtro_bytes\n");
    for (int f = 0; f < FILTRO_COUNT; f++) {
        static canal_t c;
        canal_init(&c, (filtro_t)f);
        ventana_t v;
        volatile int ventanas = 0;
        double t0 = ahora_s();
        for (int i = 0; i < N; i++) ventanas += canal_muestra(&c, x[i], &v);
        double us = (ahora_s() - t0) * 1e6 / N;
        printf("%s,%.4f,%d,%d\n", FILTRO_NOMBRE[f], us, mac[f], bytes[f]);
    }
}

// WAV de 16 bits mono a 16 kHz: 0.5 s de ruido, 3 s de tono + ruido y 0.5 s de ruido.
static void wav(int tono, double snr_db, const char *nombre) {
    enum { N = 4 * FS, INI = FS / 2, LARGO = 3 * FS };
    ruido_t r;
    ruido_init(&r, 3);
    float *s = limpia(tono, LARGO), *x = calloc(N, sizeof(float));
    double ps = senal_potencia(s, LARGO);
    for (int i = 0; i < LARGO; i++) x[INI + i] = s[i];
    ruido_sumar(&r, x, N, ps / pow(10.0, snr_db / 10.0));
    float pico = 0.0f;
    for (int i = 0; i < N; i++) if (fabsf(x[i]) > pico) pico = fabsf(x[i]);
    double g = 0.9 * 32767.0 / pico;
    FILE *o = fopen(nombre, "wb");
    if (!o) morir("no se pudo escribir el WAV");
    uint32_t datos = 2 * N;
    uint8_t h[44] = "RIFF\0\0\0\0WAVEfmt \x10\0\0\0\x01\0\x01\0\0\0\0\0\0\0\0\0\x02\0\x10\0data";
    uint32_t v[] = { 36 + datos, FS, 2 * FS, datos };
    memcpy(h + 4, &v[0], 4);
    memcpy(h + 24, &v[1], 4);
    memcpy(h + 28, &v[2], 4);
    memcpy(h + 40, &v[3], 4);
    fwrite(h, 1, 44, o);
    for (int i = 0; i < N; i++) {
        int16_t m = (int16_t)lrint(x[i] * g);
        fwrite(&m, 2, 1, o);
    }
    fclose(o);
    printf("escrito %s: tono %.0f Hz de 0.5 a 3.5 s, SNR %.1f dB\n", nombre, TONOS_HZ[tono], snr_db);
}

int main(int argc, char **argv) {
    const char *cmd = argc > 1 ? argv[1] : "";
    if (!strcmp(cmd, "coef")) coef();
    else if (!strcmp(cmd, "respuesta")) respuesta();
    else if (!strcmp(cmd, "espectro"))
        espectro(argc > 2 ? atof(argv[2]) : 0.0, argc > 3 ? atoi(argv[3]) - 1 : 0);
    else if (!strcmp(cmd, "estres")) estres(argc > 2 ? atoi(argv[2]) : 40);
    else if (!strcmp(cmd, "tiempos")) tiempos();
    else if (!strcmp(cmd, "wav") && argc == 5) wav(atoi(argv[2]) - 1, atof(argv[3]), argv[4]);
    else {
        fprintf(stderr, "uso: banco coef | respuesta | espectro [snr] [tono] | estres [ensayos] | "
                        "tiempos | wav <tono 1|2> <snr> <archivo.wav>\n");
        return 2;
    }
    return 0;
}
