// Prueba en PC de claro.c (ir a la zona más clara), con un Zumo y un degradado simulados.
//
//   make test
//
// Compila el MISMO claro.c que el Zumo (../ZumoGrayLevel). El degradado sale de la
// calibración del laboratorio del 30/11 con la cámara (logs/gris_30nov.txt, 23:39,
// 0.23–1.52 m, incluso los puntos claros que no van en orden), con ruido por lectura y una ondulación de ±2 µs por sensor (brillos de las
// lámparas). Los casos "+ camara" tienen pose con ruido y la esquina blanca en (0,0).
// El Zumo gira solo el 41 % de lo que se le manda (180° en 1.3 s, medido el
// 30/11) y, mientras se mueve, las orugas mecen el chasis: la lectura oscila ±80 µs a
// 8 Hz (como en el log del lab del 30/11). Cada caso imprime PASS o FAIL; regresa 0 solo si todos pasan.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "claro.h"

#define PI          3.14159265f
#define DT          0.001f      // s, paso de integración
#define READ_S      0.0022f     // s por lectura (pausa de 2 ms + descarga)
#define SENSOR_D    0.04f       // m, sensores adelante del centro de giro
#define WHEEL_BASE  0.085f
#define R_PASS      0.80f       // m: debe terminar más cerca que esto de la esquina blanca
#define T_MAX       150.0f      // s
#define R_DARK      1.50f       // m: de aquí en adelante el degradado ya es negro parejo
#define R_CORNER    0.10f       // m: hacia lo claro con cámara debe terminar así de cerca

static const float S[CLARO_SENSORS] = {-0.045f, -0.010f, 0.0f, 0.010f, 0.045f};
#define N_CAL       6
static const float CAL_R[N_CAL] = {0.229f, 0.558f, 0.737f, 0.968f, 1.216f, 1.519f};
static const float CAL_T[CLARO_SENSORS][N_CAL] = {
    {84.15f, 76.76f, 85.41f, 105.68f, 139.27f, 398.97f},
    {57.57f, 53.57f, 60.39f, 67.40f, 99.45f, 328.76f},
    {40.65f, 36.78f, 43.41f, 46.94f, 72.66f, 240.33f},
    {55.85f, 53.57f, 58.08f, 66.35f, 93.28f, 350.77f},
    {76.95f, 79.43f, 72.09f, 93.35f, 124.11f, 381.32f},
};

static struct {
    float x, y, th, t;          // centro de giro (m), rumbo (rad), tiempo (s)
    float vl, vr;               // m/s de cada oruga
    float g_w, g_right;         // fracción del giro mandado; giro a la derecha relativo
    int stop_at_step;
} z;

static float gauss(void) {
    float u1 = (rand() + 1.0f) / (RAND_MAX + 2.0f), u2 = (rand() + 1.0f) / (RAND_MAX + 2.0f);
    return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * PI * u2);
}

static float gray(int i, float x, float y) {
    float r = fminf(sqrtf(x * x + y * y), R_DARK);   // esquina negra: ya no oscurece
    float t;
    if (r <= CAL_R[0]) {
        t = CAL_T[i][0];
    } else {
        int k = 0;
        while (k < N_CAL - 2 && r > CAL_R[k + 1]) k++;
        t = CAL_T[i][k] + (r - CAL_R[k]) * (CAL_T[i][k + 1] - CAL_T[i][k]) / (CAL_R[k + 1] - CAL_R[k]);
    }
    return t + 2.0f * sinf(x * 31.0f) * cosf(y * 23.0f);
}

static void advance(float s) {
    for (float e = 0.0f; e < s; e += DT) {
        float v = 0.5f * (z.vl + z.vr);
        float w = z.g_w * (z.vr - z.vl) / WHEEL_BASE;
        if (w < 0.0f) w *= z.g_right;
        z.x += v * cosf(z.th) * DT;
        z.y += v * sinf(z.th) * DT;
        z.th += w * DT;
        z.t += DT;
    }
}

static bool sim_read(float t_us[CLARO_SENSORS], int n) {
    for (int i = 0; i < CLARO_SENSORS; i++) t_us[i] = 0.0f;
    for (int k = 0; k < n; k++) {
        advance(READ_S);
        float hx = cosf(z.th), hy = sinf(z.th);
        float rock = (z.vl != 0.0f || z.vr != 0.0f) ? 16.0f * sinf(2.0f * PI * 8.0f * z.t) : 0.0f;
        for (int i = 0; i < CLARO_SENSORS; i++) {
            // s > 0 = lado derecho del Zumo
            float px = z.x + SENSOR_D * hx + S[i] * hy;
            float py = z.y + SENSOR_D * hy - S[i] * hx;
            t_us[i] += gray(i, px, py) + 1.5f * gauss() + rock;
        }
    }
    for (int i = 0; i < CLARO_SENSORS; i++) t_us[i] /= n;
    return true;
}

static float wheel(int32_t c) {
    float a = fabsf((float)c) - 850.0f;
    return a <= 0.0f ? 0.0f : copysignf(a / 7000.0f, (float)c);
}

static void sim_motors(int32_t l, int32_t r) { z.vl = wheel(l); z.vr = wheel(r); }
static uint32_t sim_now(void) { return (uint32_t)(z.t * 1000.0f); }
static void sim_wait(uint32_t ms) { advance(ms * 0.001f); }
static bool sim_stop(void) { return z.t > T_MAX; }

// Cámara: pose con ruido (±1 cm, ±3°) y 0.25 s por consulta (espera un cuadro nuevo).
static bool sim_pose(float *x, float *y, float *th) {
    advance(0.25f);
    *x = z.x + 0.01f * gauss();
    *y = z.y + 0.01f * gauss();
    *th = z.th + 0.05f * gauss();
    return true;
}

static int n_pass = 0, n_fail = 0;

static void run_case(const char *name, bool dark, bool cam, float r0, float bearing_deg, float head_deg,
                     float g_w, float g_right) {
    float b = bearing_deg * PI / 180.0f;
    z.x = r0 * cosf(b);
    z.y = r0 * sinf(b);
    z.th = head_deg * PI / 180.0f;
    z.t = 0.0f;
    z.vl = z.vr = 0.0f;
    z.g_w = g_w;
    z.g_right = g_right;
    const claro_hw_t hw = {sim_read, sim_motors, sim_now, sim_wait, sim_stop, sim_pose};
    const claro_corner_t corner = {0.0f, 0.0f};
    claro_result_t res = claro_run(&hw, dark, cam ? &corner : NULL);
    float r = sqrtf(z.x * z.x + z.y * z.y);
    bool ok = dark ? res == CLARO_SIN_MEJORA && r > R_DARK - 0.15f
              : cam  ? res == CLARO_ZONA_CLARA && r < R_CORNER
                     : res == CLARO_SIN_MEJORA && r < R_PASS;
    printf("%s  %-40s r %.2f -> %.2f m en %5.1f s  %s\n", ok ? "PASS" : "FAIL", name, r0, r, z.t,
           claro_result_name(res));
    if (ok) n_pass++; else n_fail++;
}

// claro_gradient (comando l): β = hacia dónde queda la esquina blanca respecto al frente.
static void run_gradient(float r0, float bearing_deg, float head_deg) {
    float b = bearing_deg * PI / 180.0f;
    z.x = r0 * cosf(b);
    z.y = r0 * sinf(b);
    z.th = head_deg * PI / 180.0f;
    z.t = 0.0f;
    z.vl = z.vr = 0.0f;
    z.g_w = 0.41f;
    z.g_right = 1.0f;
    const claro_hw_t hw = {sim_read, sim_motors, sim_now, sim_wait, sim_stop, sim_pose};
    float beta;
    bool ok = claro_gradient(&hw, &beta);
    float sx = z.x + SENSOR_D * cosf(z.th), sy = z.y + SENSOR_D * sinf(z.th);
    float want = atan2f(-sy, -sx) - z.th;
    float err = ok ? remainderf(beta - want, 2.0f * PI) * 180.0f / PI : NAN;
    ok = ok && fabsf(err) < 15.0f;
    printf("%s  gradiente: r %.2f, mirando %4.0f deg        error de beta %+5.1f deg\n",
           ok ? "PASS" : "FAIL", r0, head_deg, err);
    if (ok) n_pass++; else n_fail++;
}

int main(void) {
    srand(1);
    // Esquina blanca en (0,0); el degradado se oscurece hacia +x, +y.
    // El rumbo inicial se da relativo a la dirección hacia la esquina blanca.
    const float heads[] = {0.0f, 90.0f, 180.0f, 270.0f};
    char name[64];
    for (int i = 0; i < 4; i++) {
        float bearing = 30.0f + 15.0f * i;     // dónde está el Zumo
        float toward = bearing + 180.0f;       // rumbo que mira a la esquina blanca
        snprintf(name, sizeof name, "r 1.25, mirando %+.0f deg de lo claro", heads[i]);
        run_case(name, false, false, 1.25f, bearing, toward + heads[i], 0.41f, 1.0f);
    }
    run_case("r 1.05, de espaldas", false, false, 1.05f, 45.0f, 45.0f, 0.41f, 1.0f);
    run_case("gira mas lento (0.30)", false, false, 1.20f, 50.0f, 0.0f, 0.30f, 1.0f);
    run_case("gira 20 % menos a la derecha", false, false, 1.20f, 40.0f, 100.0f, 0.41f, 0.8f);
    run_case("gira 20 % mas a la derecha", false, false, 1.20f, 60.0f, 300.0f, 0.41f, 1.2f);
    run_case("oscuro: r 0.90, mirando a lo claro", true, false, 0.90f, 45.0f, 225.0f, 0.41f, 1.0f);
    run_case("oscuro: r 1.00, de lado", true, false, 1.00f, 30.0f, 120.0f, 0.41f, 1.0f);
    run_case("oscuro: r 1.10, gira mas lento", true, false, 1.10f, 60.0f, 0.0f, 0.30f, 1.0f);
    run_case("oscuro + camara: desde lo mas claro (r 0.35)", true, true, 0.35f, 45.0f, 45.0f, 0.41f, 1.0f);
    run_case("oscuro + camara: desde lo mas claro, de frente", true, true, 0.30f, 50.0f, 230.0f, 0.41f, 1.0f);
    run_case("oscuro + camara: r 0.20, de lado", true, true, 0.20f, 40.0f, 130.0f, 0.41f, 1.0f);
    run_case("oscuro + camara: ya fuera de lo plano", true, true, 1.00f, 45.0f, 45.0f, 0.41f, 1.0f);
    run_case("claro + camara: r 1.25, de espaldas", false, true, 1.25f, 45.0f, 45.0f, 0.41f, 1.0f);
    run_case("claro + camara: r 1.40, de lado", false, true, 1.40f, 30.0f, 300.0f, 0.41f, 1.0f);
    run_case("claro + camara: r 1.00, mirando a lo claro", false, true, 1.00f, 60.0f, 240.0f, 0.41f, 1.0f);
    run_case("claro + camara: gira mas lento", false, true, 1.20f, 20.0f, 100.0f, 0.30f, 1.0f);
    run_gradient(0.95f, 45.0f, 0.0f);
    run_gradient(1.05f, 30.0f, 200.0f);
    run_gradient(1.15f, 60.0f, 100.0f);
    run_gradient(1.30f, 45.0f, 300.0f);
    printf("%d PASS, %d FAIL\n", n_pass, n_fail);
    return n_fail ? 1 : 0;
}
