#include "goto_wp.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Un robot un poco antes del inicio de un tramo (t < 0) también cuenta como dentro,
// pero solo si ningún tramo lo contiene con t ≥ 0. Si no, al final de un arco
// (pegado al inicio de la recta siguiente) se elegiría la recta y el waypoint de
// salida del arco quedaría "atrás".
#define GOTO_BEFORE_START_M 0.03f

int goto_locate(const follower_t *lap, const pose_t *pose) {
    int best = -1;
    bool best_before = true;
    float best_e = GOTO_ROUTE_TOL_M;
    for (int i = 0; i < lap->n_seg; i++) {
        const segment_t *s = &lap->seg[i];
        float t, e_y, th;
        follower_project(s, pose->x, pose->y, &t, &e_y, &th);
        // t < 1: sobre el waypoint final de un tramo, ese punto ya es el inicio del siguiente.
        if (t * s->length < -GOTO_BEFORE_START_M || t >= 1.0f || fabsf(e_y) >= GOTO_ROUTE_TOL_M)
            continue;
        bool before = t < 0.0f;
        if ((best_before && !before) || (before == best_before && fabsf(e_y) < best_e)) {
            best = i;
            best_before = before;
            best_e = fabsf(e_y);
        }
    }
    return best;
}

goto_result_t goto_plan(const follower_params_t *p, const pose_t *pose, int target,
                        goto_plan_t *plan) {
    if (target < 0 || target >= WAYPOINT_COUNT) return GOTO_BAD_TARGET;
    const waypoint_t *w = &WAYPOINTS[target];
    if (hypotf(pose->x - w->x, pose->y - w->y) < GOTO_ARRIVED_M) return GOTO_ALREADY_THERE;

    static follower_t lap;
    follower_init(&lap, p, WAYPOINTS, WAYPOINT_COUNT, 0, 1);
    int seg = goto_locate(&lap, pose);
    if (seg < 0) return GOTO_OFF_ROUTE;
    const segment_t *s = &lap.seg[seg];
    float t, e_y, path_th;
    follower_project(s, pose->x, pose->y, &t, &e_y, &path_th);
    float u = t < 0.0f ? 0.0f : t;
    plan->seg = seg;
    plan->u = u;
    plan->facing = cosf(pose->theta - path_th) >= 0.0f ? GOTO_FWD : GOTO_REV;
    plan->heading[GOTO_FWD] = path_th;
    plan->heading[GOTO_REV] = follower_wrap_pi(path_th + (float)M_PI);

    // Adelante: desde el inicio del tramo del robot; atrás: desde su final. Si el destino
    // quedó atrás en ese sentido, da la vuelta completa.
    const int N = WAYPOINT_COUNT;
    plan->start[GOTO_FWD] = s->from;
    plan->start[GOTO_REV] = s->to;
    plan->n_seg[GOTO_FWD] = (target - s->from + N) % N;
    plan->n_seg[GOTO_REV] = (s->to - target + N) % N;
    for (int d = 0; d < 2; d++) {
        if (plan->n_seg[d] == 0) plan->n_seg[d] = N;
        // Largo = tramos completos menos lo que el robot ya avanzó del primero.
        float len = 0.0f;
        for (int k = 0; k < plan->n_seg[d]; k++)
            len += lap.seg[d == GOTO_FWD ? (s->from + k) % N : (s->from - k + N) % N].length;
        plan->len[d] = len - (d == GOTO_FWD ? u : 1.0f - u) * s->length;
    }
    return GOTO_OK;
}

void goto_build(follower_t *f, const follower_params_t *p, const goto_plan_t *plan, int dir) {
    follower_init(f, p, WAYPOINTS, WAYPOINT_COUNT, plan->start[dir], dir == GOTO_FWD ? 1 : -1);
    f->n_seg = plan->n_seg[dir];
}

// ---- Giro sobre su eje ----

void pivot_start(pivot_t *pv, float theta, float goal) {
    pv->goal = goal;
    pv->sense = follower_wrap_pi(goal - theta) >= 0.0f ? 1 : -1;
    pv->th = theta;
    pv->rate = 0.0f;
    pv->have = false;
}

bool pivot_update(pivot_t *pv, float theta, float dt, float latency,
                  float *v_left, float *v_right) {
    *v_left = *v_right = 0.0f;
    if (pv->have && dt > 0.0f)   // velocidad de giro vista por la cámara (filtrada)
        pv->rate = 0.5f * pv->rate + 0.5f * follower_wrap_pi(theta - pv->th) / dt;
    pv->th = theta;
    pv->have = true;
    // Lo que falta en el sentido elegido (puede pasar de π al inicio de una media vuelta)
    // menos lo que gira durante el retardo de la cámara.
    float rem = follower_wrap_pi(pv->goal - theta) * pv->sense;
    if (rem < -0.5f * (float)M_PI) rem += 2.0f * (float)M_PI;
    rem -= pv->rate * pv->sense * latency;
    if (rem < PIVOT_TOL_RAD) return false;   // llegó (o se pasó poco: lo corrige el seguidor)
    *v_left = -pv->sense * PIVOT_V;
    *v_right = pv->sense * PIVOT_V;
    return true;
}
