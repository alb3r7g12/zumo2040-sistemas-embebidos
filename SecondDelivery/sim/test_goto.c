// Prueba unitaria de goto_wp.c (ir a un waypoint elegido desde la GUI, adelante o
// atrás según el tono, girando sobre su eje si mira hacia el otro lado).
//
// Compila el MISMO goto_wp.c y follower.c que el Zumo. Cada caso imprime PASS o FAIL;
// el programa regresa 0 solo si todos pasan.
//   1. goto_locate: puntos sobre cada tramo (con ±2 cm de error lateral) se ubican
//      en ese tramo.
//   2. goto_plan: desde cada tramo, mirando hacia cada lado, a cada destino (392 casos),
//      detecta hacia dónde mira y el largo de las dos rutas coincide con sumar los
//      tramos a mano.
//   3. goto_build: en los dos sentidos la ruta empieza en el tramo del robot, termina
//      en el destino y no se salta waypoints.
//   4. Casos límite: destino inválido, robot ya en el destino, robot fuera de la pista,
//      y el ejemplo de P14 a P12 (atrás son 2 tramos; adelante, 12).
//   5. Giro sobre su eje: robot con giro real de 0.3 a 1.0 veces lo mandado, cámara a
//      8 Hz y 120 ms de retardo; queda a menos de PIVOT_END_TOL del rumbo en < 10 s.
//   6. Lazo cerrado: robot ideal; desde la mitad de cada tramo va a 3 destinos en cada
//      sentido y debe detenerse a menos de ARRIVE_TOL_M.
//   7. Completo: en P14 mirando a +y, destino P12 con el tono de atrás: gira y llega.
#include <math.h>
#include <stdio.h>
#include "goto_wp.h"

#define ARRIVE_TOL_M  0.04f
#define PIVOT_END_TOL 0.35f   // rad (~20°): lo que queda lo corrige el seguidor
#define PI_F          3.14159265f

static int n_pass = 0, n_fail = 0;

static void check(int ok, const char *name) {
    printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
    if (ok) n_pass++; else n_fail++;
}

// Punto del tramo s en el avance u ∈ [0,1], desplazado e_y a la izquierda, y rumbo.
static pose_t point_on(const segment_t *s, float u, float e_y) {
    pose_t p;
    if (s->type == SEG_LINE) {
        p.theta = atan2f(s->uy, s->ux);
        p.x = s->ax + u * (s->bx - s->ax) - s->uy * e_y;
        p.y = s->ay + u * (s->by - s->ay) + s->ux * e_y;
    } else {
        float phi = s->phi0 + s->dir * u * s->span;
        float r = s->r - s->dir * e_y;
        p.x = s->cx + r * cosf(phi);
        p.y = s->cy + r * sinf(phi);
        p.theta = phi + s->dir * 0.5f * PI_F;
    }
    return p;
}

static void test_locate(const follower_t *lap) {
    int ok = 1;
    for (int i = 0; i < lap->n_seg; i++)
        for (float u = 0.1f; u < 1.0f; u += 0.4f)
            for (float e = -0.02f; e <= 0.021f; e += 0.04f) {
                pose_t p = point_on(&lap->seg[i], u, e);
                int got = goto_locate(lap, &p);
                if (got != i) {
                    printf("      tramo %d u=%.1f e=%+.2f -> %d\n", i, u, e, got);
                    ok = 0;
                }
            }
    check(ok, "goto_locate ubica 84 puntos en su tramo");
}

// Ruta esperada sumando tramos a mano: en el sentido dir desde la mitad del tramo i.
static float expected_len(const follower_t *lap, int i, int target, int dir, int *n) {
    float len = 0.5f * lap->seg[i].length;
    int wp = (dir == GOTO_FWD) ? lap->seg[i].to : lap->seg[i].from;
    *n = 1;
    while (wp != target) {
        int k = (dir == GOTO_FWD) ? wp : (wp + WAYPOINT_COUNT - 1) % WAYPOINT_COUNT;
        len += lap->seg[k].length;   // el tramo k va de P(k) a P(k+1)
        wp = (dir == GOTO_FWD) ? (wp + 1) % WAYPOINT_COUNT : k;
        (*n)++;
    }
    return len;
}

static void test_plan(const follower_t *lap, const follower_params_t *prm) {
    int ok = 1;
    goto_plan_t pl;
    for (int i = 0; i < lap->n_seg; i++)
        for (int face = 0; face < 2; face++) {
            pose_t p = point_on(&lap->seg[i], 0.5f, 0.0f);
            if (face == GOTO_REV) p.theta += PI_F;
            for (int target = 0; target < WAYPOINT_COUNT; target++) {
                int good = goto_plan(prm, &p, target, &pl) == GOTO_OK && pl.seg == i &&
                           pl.facing == face;
                for (int d = 0; good && d < 2; d++) {
                    int n;
                    float len = expected_len(lap, i, target, d, &n);
                    good &= fabsf(pl.len[d] - len) < 1e-3f && pl.n_seg[d] == n;
                }
                if (!good) {
                    printf("      tramo %d mirando %d a P%d: largo %.3f/%.3f\n",
                           i, face, target + 1, pl.len[0], pl.len[1]);
                    ok = 0;
                }
            }
        }
    check(ok, "goto_plan: 392 planes ven hacia donde mira y el largo de las dos rutas");
}

static void test_build(const follower_t *lap, const follower_params_t *prm) {
    int ok = 1;
    static follower_t f;
    goto_plan_t pl;
    for (int i = 0; i < lap->n_seg; i++) {
        pose_t p = point_on(&lap->seg[i], 0.5f, 0.0f);
        for (int target = 0; target < WAYPOINT_COUNT; target++) {
            if (goto_plan(prm, &p, target, &pl) != GOTO_OK) { ok = 0; continue; }
            for (int d = 0; d < 2; d++) {
                goto_build(&f, prm, &pl, d);
                int good = f.n_seg == pl.n_seg[d] && f.seg[f.n_seg - 1].to == target;
                for (int k = 1; good && k < f.n_seg; k++) good &= f.seg[k].from == f.seg[k - 1].to;
                // El primer tramo contiene al robot, a la mitad.
                float t, e, th;
                follower_project(&f.seg[0], p.x, p.y, &t, &e, &th);
                good &= fabsf(t - 0.5f) < 0.01f && fabsf(e) < 1e-3f;
                if (!good) {
                    printf("      tramo %d a P%d sentido %d: %d tramos\n", i, target + 1, d, f.n_seg);
                    ok = 0;
                }
            }
        }
    }
    check(ok, "goto_build: 392 rutas (adelante y atras) sin saltarse waypoints");
}

static void test_limits(const follower_params_t *prm) {
    goto_plan_t pl;
    const waypoint_t *w = &WAYPOINTS[6];
    pose_t on_p7 = {w->x + 0.01f, w->y, 0.0f};
    pose_t far1 = {0.60f, 0.60f, 0.0f};   // fuera de la pista, a la derecha
    pose_t far2 = {0.00f, 1.30f, 0.0f};   // arriba de las vueltas de 180°
    check(goto_plan(prm, &on_p7, -1, &pl) == GOTO_BAD_TARGET &&
          goto_plan(prm, &on_p7, WAYPOINT_COUNT, &pl) == GOTO_BAD_TARGET,
          "destino fuera de 1..14 -> GOTO_BAD_TARGET");
    check(goto_plan(prm, &on_p7, 6, &pl) == GOTO_ALREADY_THERE,
          "robot a 1 cm de P7 con destino P7 -> GOTO_ALREADY_THERE");
    check(goto_plan(prm, &far1, 3, &pl) == GOTO_OFF_ROUTE &&
          goto_plan(prm, &far2, 3, &pl) == GOTO_OFF_ROUTE,
          "robot lejos de la pista -> GOTO_OFF_ROUTE");
    const waypoint_t *w14 = &WAYPOINTS[WAYPOINT_START];
    pose_t p14 = {w14->x, w14->y, w14->theta_deg * PI_F / 180.0f};
    int ok = goto_plan(prm, &p14, 11, &pl) == GOTO_OK && pl.facing == GOTO_FWD &&
             pl.n_seg[GOTO_REV] == 3 && pl.n_seg[GOTO_FWD] == 12;
    printf("      P14 -> P12: atras %.2f m (%d tramos), adelante %.2f m (%d)\n",
           pl.len[GOTO_REV], pl.n_seg[GOTO_REV], pl.len[GOTO_FWD], pl.n_seg[GOTO_FWD]);
    check(ok, "en P14 mirando a +y, destino P12: mira adelante; atras 3 tramos, adelante 12");
}

// Cámara simulada: foto cada cam_dt, llega delay después (cola FIFO).
typedef struct { pose_t q[8]; float qt[8]; int qh, qn; float next; } cam_t;

static void cam_step(cam_t *c, float t, float x, float y, float th) {
    const float cam_dt = 0.125f, delay = 0.12f;
    if (t < c->next) return;
    int i = (c->qh + c->qn) % 8;
    c->q[i] = (pose_t){x, y, th};
    c->qt[i] = t + delay;
    c->qn++;
    c->next += cam_dt;
}

static bool cam_take(cam_t *c, float t, pose_t *out) {
    if (c->qn == 0 || t < c->qt[c->qh]) return false;
    *out = c->q[c->qh];
    c->qh = (c->qh + 1) % 8;
    c->qn--;
    return true;
}

// Giro sobre su eje con un robot que gira g_rot veces lo mandado. Devuelve el error de
// rumbo final (rad) y *t_s = lo que tardó; -1 si no terminó en 10 s.
static float pivot_sim(pose_t *pose, float goal, float g_rot, float wheel_base, float *t_s) {
    pivot_t pv;
    cam_t cam = {0};
    pivot_start(&pv, pose->theta, goal);
    float vl = 0, vr = 0, last = 0;
    const float dt = 0.001f;
    for (float t = 0.0f; t < 10.0f; t += dt) {
        cam_step(&cam, t, pose->x, pose->y, pose->theta);
        pose_t m;
        if (cam_take(&cam, t, &m)) {
            bool turning = pivot_update(&pv, m.theta, t - last, 0.16f, &vl, &vr);
            last = t;
            if (!turning) {
                *t_s = t;
                // Lo que siguió girando mientras la cámara se retrasaba ya está en pose.
                return fabsf(follower_wrap_pi(goal - pose->theta));
            }
        }
        pose->theta += g_rot * (vr - vl) / wheel_base * dt;
    }
    return -1.0f;
}

static void test_pivot(const follower_params_t *prm) {
    int ok = 1;
    float worst = 0.0f, slowest = 0.0f;
    const float gains[] = {0.3f, 0.6f, 1.0f};
    for (int g = 0; g < 3; g++)
        for (int k = 0; k < 8; k++) {
            pose_t p = {0, 0, k * PI_F / 4.0f};
            float goal = follower_wrap_pi(p.theta + PI_F + (k % 2 ? 0.2f : -0.2f));
            float t_s, e = pivot_sim(&p, goal, gains[g], prm->wheel_base, &t_s);
            if (e < 0.0f || e > PIVOT_END_TOL) {
                printf("      g=%.1f rumbo %d: error %.1f deg\n", gains[g], k, e * 57.3f);
                ok = 0;
            }
            if (e > worst) worst = e;
            if (t_s > slowest) slowest = t_s;
        }
    char name[128];
    snprintf(name, sizeof name, "giro sobre su eje: 24 giros de ~180 deg quedan a < %.0f deg "
             "(peor %.1f deg, mas lento %.1f s)", PIVOT_END_TOL * 57.3f, worst * 57.3f, slowest);
    check(ok, name);
}

// Robot ideal (uniciclo) siguiendo la ruta ya armada en f. Devuelve la distancia final
// al destino, o -1 si no terminó en 120 s.
static float drive(follower_t *f, const follower_params_t *prm, pose_t start, int target) {
    cam_t cam = {0};
    float x = start.x, y = start.y, th = start.theta, vl = 0, vr = 0, last = 0;
    const float dt = 0.001f;
    for (float t = 0.0f; t < 120.0f; t += dt) {
        cam_step(&cam, t, x, y, th);
        pose_t meas;
        if (cam_take(&cam, t, &meas)) {
            if (!follower_update(f, &meas, t - last, &vl, &vr))
                return hypotf(x - WAYPOINTS[target].x, y - WAYPOINTS[target].y);
            last = t;
        }
        float v = 0.5f * (vl + vr), w = (vr - vl) / prm->wheel_base;
        x += v * cosf(th) * dt;
        y += v * sinf(th) * dt;
        th += w * dt;
    }
    return -1.0f;
}

static void test_closed_loop(const follower_t *lap, const follower_params_t *prm) {
    int ok = 1;
    float worst = 0.0f;
    static follower_t f;
    goto_plan_t pl;
    for (int i = 0; i < lap->n_seg; i++)
        for (int d = 0; d < 2; d++) {
            pose_t p = point_on(&lap->seg[i], 0.5f, 0.0f);
            if (d == GOTO_REV) p.theta += PI_F;   // ya girado hacia el otro sentido
            for (int k = 1; k <= 3; k++) {
                int target = (lap->seg[i].to + 4 * k) % WAYPOINT_COUNT;
                float dist = -1.0f;
                if (goto_plan(prm, &p, target, &pl) == GOTO_OK) {
                    goto_build(&f, prm, &pl, d);
                    dist = drive(&f, prm, p, target);
                }
                if (dist < 0.0f || dist > ARRIVE_TOL_M) {
                    printf("      desde tramo %d sentido %d a P%d: %s %.1f mm\n", i, d, target + 1,
                           dist < 0.0f ? "no llegó" : "se detuvo a", dist * 1000.0f);
                    ok = 0;
                }
                if (dist > worst) worst = dist;
            }
        }
    char name[128];
    snprintf(name, sizeof name, "lazo cerrado: 84 trayectos (42 en cada sentido) llegan a "
             "< %.0f mm (peor %.1f mm)", ARRIVE_TOL_M * 1000.0f, worst * 1000.0f);
    check(ok, name);
}

static void test_full(const follower_params_t *prm) {
    static follower_t f;
    goto_plan_t pl;
    const waypoint_t *w14 = &WAYPOINTS[WAYPOINT_START];
    pose_t p = {w14->x, w14->y, w14->theta_deg * PI_F / 180.0f};
    float t_s, e = -1.0f, dist = -1.0f;
    if (goto_plan(prm, &p, 11, &pl) == GOTO_OK && pl.facing == GOTO_FWD) {
        e = pivot_sim(&p, pl.heading[GOTO_REV], 0.6f, prm->wheel_base, &t_s);
        goto_build(&f, prm, &pl, GOTO_REV);
        dist = drive(&f, prm, p, 11);
    }
    char name[128];
    snprintf(name, sizeof name, "P14 -> P12 hacia atras: gira (queda a %.1f deg) y llega a %.1f mm",
             e * 57.3f, dist * 1000.0f);
    check(e >= 0.0f && e < PIVOT_END_TOL && dist >= 0.0f && dist < ARRIVE_TOL_M, name);
}

int main(void) {
    // Mismas velocidades y retardo que ZumoWaypointFollower/main.c.
    follower_params_t prm = follower_default_params();
    prm.v_straight = 0.15f;
    prm.v_arc = 0.10f;
    prm.latency = 0.16f;
    static follower_t lap;
    follower_init(&lap, &prm, WAYPOINTS, WAYPOINT_COUNT, 0, 1);

    test_locate(&lap);
    test_plan(&lap, &prm);
    test_build(&lap, &prm);
    test_limits(&prm);
    test_pivot(&prm);
    test_closed_loop(&lap, &prm);
    test_full(&prm);
    printf("\n%d PASS, %d FAIL\n", n_pass, n_fail);
    return n_fail ? 1 : 0;
}
