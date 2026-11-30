// Detección de tonos de comando con el micrófono (módulo DSP, Sistema 2).
//
// Cadena por muestra (Fs = 16 kHz):
//   x[n] -> filtro (ninguno, FIR multibanda o banco IIR) -> y[n] -> Goertzel en cada tono
// y cada TONOS_VENTANA muestras (32 ms) se valida la ventana:
//   1. potencia del tono más fuerte sobre el umbral calibrado en silencio,
//   2. dominio sobre el otro tono (si no, la ventana es ambigua),
//   3. SNR estimada a la salida del filtro sobre el mínimo,
// y el comando se confirma con TONOS_CONFIRMAR ventanas seguidas del mismo tono.
//
// Los coeficientes se calculan aquí con las fórmulas (método de ventaneo para el FIR;
// Butterworth -> pasa-banda -> bilineal con pre-warping para el IIR). No se usa ninguna
// función de diseño de filtros. La memoria de cálculo está en README.md de esta carpeta.
//
// C portable (sin Pico SDK): lo compilan igual la Pico 2 W (PicoLPBridge) y el banco de
// pruebas de la PC (banco.c, test_tonos.c).
#ifndef TONOS_H
#define TONOS_H

#include <stdbool.h>

// En la Pico, las funciones que corren con cada muestra van en RAM (CMakeLists.txt la
// define como sección .time_critical), así no compiten por la caché de la flash con el
// WiFi del otro núcleo. En la PC no hace nada.
#ifndef TONOS_RAMFUNC
#define TONOS_RAMFUNC
#endif

#define TONOS_FS_HZ      16000.0f   // 48 MHz / 3000 del ADC de la Pico 2 W
#define TONOS_COUNT      2
#define TONOS_VENTANA    512        // 32 ms; los dos tonos caen en bins exactos (k = 40 y 56)

// Frecuencias de los tonos (Hz). Separadas 500 Hz (el PDF pide >= 150 Hz y > 100 Hz).
extern const float TONOS_HZ[TONOS_COUNT];

// FIR multibanda: una ventana de paso de TONOS_BANDA_HZ centrada en cada tono.
#define FIR_ORDEN        256        // M; Hamming: Δf = 3.3·Fs/M = 206 Hz, τ = M/(2·Fs) = 8 ms
#define FIR_TAPS         (FIR_ORDEN + 1)   // FIR_ORDEN/2 debe ser múltiplo de 4 (fir_filtrar)
#define TONOS_BANDA_HZ   100.0f     // ancho de cada banda de paso (FIR y IIR, -3 dB en el IIR)

// Banco IIR: por tono, Butterworth de orden N = IIR_ORDEN_PROTO llevado a pasa-banda
// (orden 2·N) = N secciones bicuadráticas en cascada. Los tonos van en paralelo.
// N = 4 (par): con N = 2 el punto medio entre tonos (1500 Hz) solo bajaba 22 dB.
#define IIR_ORDEN_PROTO  4
#define IIR_SECCIONES    IIR_ORDEN_PROTO

// Validación de cada ventana.
#define TONOS_DOMINIO      4.0f     // el tono debe tener 4 veces (6 dB) la potencia del otro
#define TONOS_SNR_MIN_DB   0.0f     // SNR estimada mínima a la salida del filtro
#define TONOS_CONFIRMAR    5        // ventanas seguidas (160 ms) para aceptar el comando
#define TONOS_LIBERAR      31       // ~1 s sin tono para aceptar otra vez el mismo (un tono
                                    // largo con huecos no repite el GOTO)
#define TONOS_CAL_VENTANAS 25       // 0.8 s de silencio al arrancar para el umbral
#define TONOS_FACTOR_CAL   8.0f     // umbral = 8 veces (9 dB) la potencia en silencio
#define TONOS_UMBRAL_MIN   2e-6f    // potencia mínima: un tono de amplitud 0.002 (~4 cuentas)

typedef enum { FILTRO_NINGUNO, FILTRO_FIR, FILTRO_IIR, FILTRO_COUNT } filtro_t;
extern const char *const FILTRO_NOMBRE[FILTRO_COUNT];

// FIR de fase lineal (coeficientes simétricos). Búfer circular duplicado: cada muestra
// se escribe en x[i] y x[i + FIR_TAPS], así la ventana de FIR_TAPS muestras siempre es
// contigua y el lazo no necesita módulo ni mover memoria.
typedef struct {
    float h[FIR_TAPS];
    float x[2 * FIR_TAPS];
    int i;
} fir_t;

// Sección bicuadrática en forma directa II: w[n] = x[n] - a1·w[n-1] - a2·w[n-2],
// y[n] = b0·w[n] + b1·w[n-1] + b2·w[n-2]. w1, w2 son su búfer de 2 retardos.
typedef struct {
    float b0, b1, b2, a1, a2;
    float w1, w2;
    double polo_re, polo_im;   // polo superior en z (diagnóstico y prueba de estabilidad)
} biquad_t;

typedef struct {
    biquad_t s[TONOS_COUNT][IIR_SECCIONES];
} iir_banco_t;

typedef struct {
    float coef;   // 2·cos(2πk/N)
    float s1, s2;
} goertzel_t;

void fir_disenar(fir_t *f);
float fir_filtrar(fir_t *f, float x);
void iir_disenar(iir_banco_t *b);
float iir_filtrar(iir_banco_t *b, float x);

// Respuesta en frecuencia evaluada con los coeficientes (para pruebas y gráficas).
double fir_magnitud(const fir_t *f, double hz);
double iir_magnitud_tono(const iir_banco_t *b, int tono, double hz);
double iir_magnitud(const iir_banco_t *b, double hz);   // suma de las ramas en paralelo

void goertzel_init(goertzel_t *g, float hz);
static inline void goertzel_paso(goertzel_t *g, float x) {
    float s = x + g->coef * g->s1 - g->s2;
    g->s2 = g->s1;
    g->s1 = s;
}
// |X(k)|² de la ventana y reinicia el estado.
float goertzel_fin(goertzel_t *g);

typedef enum {
    VENTANA_CALIBRANDO,
    VENTANA_NADA,       // ningún tono supera su umbral
    VENTANA_AMBIGUA,    // dos tonos con potencia parecida
    VENTANA_SNR_BAJA,   // el tono supera el umbral pero la SNR estimada no alcanza
    VENTANA_TONO,
} veredicto_t;
extern const char *const VEREDICTO_NOMBRE[VENTANA_TONO + 1];

typedef struct {
    veredicto_t veredicto;
    int tono;                       // tono más fuerte (0-based)
    float potencia[TONOS_COUNT];    // potencia de cada tono a la salida del filtro
    float potencia_salida;          // potencia total a la salida del filtro
    float snr_db;                   // tono más fuerte contra el resto de la salida
    int comando;                    // tono confirmado en esta ventana, o -1
} ventana_t;

// Un canal = un filtro + Goertzel + validación. La Pico corre los tres a la vez sobre
// las mismas muestras para compararlos en vivo; uno de ellos manda el comando.
typedef struct {
    filtro_t filtro;
    union { fir_t fir; iir_banco_t iir; } f;
    goertzel_t g[TONOS_COUNT];
    float y;          // última salida del filtro (volcado de FFT en la Pico)
    float suma_y2;
    int n;
    int cal_restantes;
    float cal_suma[TONOS_COUNT];
    float umbral[TONOS_COUNT];
    int candidato, racha, sin_tono;
    bool enganchado;   // ya mandó el comando de esta racha
} canal_t;

void canal_init(canal_t *c, filtro_t filtro);   // diseña el filtro y empieza a calibrar
void canal_calibrar(canal_t *c);                // vuelve a medir el silencio
float canal_filtrar(canal_t *c, float x);       // solo el filtro (banco de pruebas)
// Procesa una muestra (normalizada a ±1, sin offset). Regresa true al cerrar una ventana
// y entonces llena *v.
bool canal_muestra(canal_t *c, float x, ventana_t *v);

#endif
