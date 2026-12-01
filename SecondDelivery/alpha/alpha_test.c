// Prueba unitaria de alpha.c (radio y α con los sensores de reflectancia).
//
//   make test
//
// Compila el MISMO alpha.c que el Zumo (../ZumoGrayLevel). Cada caso imprime PASS o
// FAIL; el programa regresa 0 solo si todos pasan. La tabla de prueba es la de
// ZumoReflectanceStage1 (3 radios); el terreno se simula con la geometría exacta
// (r_i = sqrt(r0² + 2·r0·s_i·sin α + s_i²)), no con la aproximación del método.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "alpha.h"

#define DEG (180.0f / 3.14159265f)

// Medianas de ZumoReflectanceStage1/mediciones.md (α = 0).
static const alpha_cal_t CAL = {
    .n = 3,
    .r = {0.07f, 1.00f, 2.05f},
    .t = {
        {70.0f, 88.5f, 464.0f},   // S1
        {52.0f, 68.0f, 384.0f},   // S2
        {39.0f, 49.5f, 242.0f},   // S3
        {53.0f, 67.0f, 293.0f},   // S4
        {76.0f, 101.0f, 397.0f},  // S5
    },
};

static int n_pass = 0, n_fail = 0;

static void check(int ok, const char *name) {
    printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
    if (ok) n_pass++; else n_fail++;
}

// Lectura que daría el sensor i a radio r (modelo directo, inverso de alpha_radius).
static float forward_t(int i, float r) {
    int k = 0;
    while (k < CAL.n - 2 && r > CAL.r[k + 1]) k++;
    return CAL.t[i][k] + (r - CAL.r[k]) * (CAL.t[i][k + 1] - CAL.t[i][k]) / (CAL.r[k + 1] - CAL.r[k]);
}

// Lecturas del terreno con el Zumo en r0 y ángulo α (grados), más ruido gaussiano.
static void terrain(float r0, float a_deg, float sigma, float t[ALPHA_SENSORS]) {
    float a = a_deg / DEG;
    for (int i = 0; i < ALPHA_SENSORS; i++) {
        float s = ALPHA_S[i];
        float u1 = (rand() + 1.0f) / (RAND_MAX + 2.0f), u2 = (rand() + 1.0f) / (RAND_MAX + 2.0f);
        float noise = sigma * sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
        t[i] = forward_t(i, sqrtf(r0 * r0 + 2.0f * r0 * s * sinf(a) + s * s)) + noise;
    }
}

static void test_radius(void) {
    float err = 0.0f;
    for (int i = 0; i < ALPHA_SENSORS; i++)
        for (int k = 0; k < CAL.n; k++)
            err = fmaxf(err, fabsf(alpha_radius(&CAL, i, CAL.t[i][k]) - CAL.r[k]));
    check(err < 1e-4f, "alpha_radius: en cada radio calibrado regresa ese radio (5 sensores)");

    float mid = 0.5f * (CAL.t[2][1] + CAL.t[2][2]);
    check(fabsf(alpha_radius(&CAL, 2, mid) - 0.5f * (CAL.r[1] + CAL.r[2])) < 1e-4f,
          "alpha_radius: interpola lineal entre dos radios");
}

// Sin ruido el único error es el de la aproximación r_i ≈ r0 + s_i·sin α.
static void test_geometry(void) {
    const float radii[] = {0.5f, 1.0f, 1.5f, 1.9f};
    const float alphas[] = {-60.0f, -30.0f, 0.0f, 30.0f, 60.0f};
    float ea = 0.0f, er = 0.0f;
    for (unsigned ir = 0; ir < 4; ir++)
        for (unsigned ia = 0; ia < 5; ia++) {
            float t[ALPHA_SENSORS], a, r0;
            terrain(radii[ir], alphas[ia], 0.0f, t);
            alpha_estimate(&CAL, t, &a, &r0);
            ea = fmaxf(ea, fabsf(a * DEG - alphas[ia]));
            er = fmaxf(er, fabsf(r0 - radii[ir]));
        }
    char name[128];
    snprintf(name, sizeof name, "Sin ruido, r 0.5-1.9 m y alfa +-60 deg: error max %.2f deg y %.1f mm "
             "(<= 2 deg, <= 5 mm)", ea, er * 1000.0f);
    check(ea <= 2.0f && er <= 0.005f, name);
}

static void test_sign_and_range(void) {
    float t[ALPHA_SENSORS], a, r0;
    terrain(1.5f, 20.0f, 0.0f, t);
    alpha_estimate(&CAL, t, &a, &r0);
    check(a > 0.0f, "Signo: S5 mas lejos de la esquina blanca -> alfa positivo");

    bool in = alpha_estimate(&CAL, t, &a, &r0);
    for (int i = 0; i < ALPHA_SENSORS; i++) t[i] = CAL.t[i][CAL.n - 1] + 50.0f;
    bool out = alpha_estimate(&CAL, t, &a, &r0);
    check(in && !out, "Rango: dentro de la tabla regresa true; mas oscuro que la tabla, false");
}

// Con ruido: en la parte clara del degradado el tiempo casi no cambia con r y α se
// vuelve inestable; se exige precisión donde la pendiente es útil (r >= 1.3 m).
static void test_noise(void) {
    const float sigma = 1.5f;             // µs, peor caso: lectura de 1 µs de Stage1
    const float radii[] = {0.5f, 1.0f, 1.3f, 1.6f, 1.9f};
    const float alphas[] = {0.0f, 30.0f, 60.0f};
    const int N = 500;
    float worst_bias = 0.0f, worst_sd = 0.0f;
    printf("\n  Ruido sigma = %.1f us, %d lecturas por punto\n", sigma, N);
    printf("   r0 (m) | alfa real | alfa medio | desv. est. | r0 medio\n");
    srand(2);
    for (unsigned ir = 0; ir < 5; ir++)
        for (unsigned ia = 0; ia < 3; ia++) {
            float sum = 0, sum2 = 0, sum_r = 0;
            for (int n = 0; n < N; n++) {
                float t[ALPHA_SENSORS], a, r0;
                terrain(radii[ir], alphas[ia], sigma, t);
                alpha_estimate(&CAL, t, &a, &r0);
                sum += a * DEG; sum2 += a * DEG * a * DEG; sum_r += r0;
            }
            float m = sum / N, sd = sqrtf(fmaxf(sum2 / N - m * m, 0.0f));
            printf("   %5.2f  |  %5.0f    |  %7.1f   |  %6.1f    | %.3f\n",
                   radii[ir], alphas[ia], m, sd, sum_r / N);
            if (radii[ir] >= 1.3f) {
                worst_bias = fmaxf(worst_bias, fabsf(m - alphas[ia]));
                worst_sd = fmaxf(worst_sd, sd);
            }
        }
    char name[128];
    snprintf(name, sizeof name, "Con ruido, r >= 1.3 m: sesgo max %.1f deg (<= 3) y desv. est. max %.1f deg (<= 12)",
             worst_bias, worst_sd);
    check(worst_bias <= 3.0f && worst_sd <= 12.0f, name);
}

int main(void) {
    test_radius();
    test_geometry();
    test_sign_and_range();
    test_noise();
    printf("\n%d PASS, %d FAIL\n", n_pass, n_fail);
    return n_fail ? 1 : 0;
}
