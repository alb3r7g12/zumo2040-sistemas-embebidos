// Ir a un waypoint elegido desde la GUI de la PC (función innovadora).
//
// El Zumo puede ir en los dos sentidos de la pista. Al recibir un destino:
//   1. goto_plan ubica al robot en la pista (tramo y avance), ve hacia dónde mira y
//      calcula cuánto mide la ruta hasta el destino en cada sentido.
//   2. main.c se detiene y espera el tono del micrófono que elige el sentido:
//      tono 1 = adelante (el sentido de la vuelta, hacia los picos de la "M" como
//      siempre), tono 2 = atrás (sentido contrario).
//   3. Si ya mira hacia ese sentido, arranca; si no, gira 180° sobre su eje (pivot_*).
//   4. goto_build arma en el follower los tramos de la ruta elegida, con el mismo
//      seguidor (follower.c) que la vuelta completa, en un sentido o en el otro.
//
// C portable (sin Pico SDK): se prueba en la PC con ../sim/test_goto.c.
#ifndef GOTO_WP_H
#define GOTO_WP_H

#include "follower.h"

#define GOTO_ROUTE_TOL_M  0.10f   // distancia máxima a la pista para aceptar el destino
#define GOTO_ARRIVED_M    0.03f   // más cerca que esto del destino = ya está ahí

typedef enum {
    GOTO_OK = 0,          // plan listo
    GOTO_ALREADY_THERE,   // el robot ya está sobre el destino
    GOTO_OFF_ROUTE,       // el robot está a más de GOTO_ROUTE_TOL_M de la pista
    GOTO_BAD_TARGET,      // índice fuera de 0..WAYPOINT_COUNT-1
} goto_result_t;

// Índice de cada sentido en los arreglos del plan.
enum { GOTO_FWD = 0, GOTO_REV = 1 };   // FWD = sentido de la vuelta (P1 → P2 …)

typedef struct {
    int seg;          // tramo de la vuelta (start 0, step +1) en el que está el robot
    float u;          // avance en ese tramo [0, 1]
    int facing;       // GOTO_FWD o GOTO_REV: hacia dónde mira el robot
    // Por sentido: waypoint donde empieza el follower, tramos y m de pista hasta el destino.
    int start[2], n_seg[2];
    float len[2];
    float heading[2]; // rad: rumbo de la pista en el robot para ir en cada sentido
} goto_plan_t;

// Índice (0-based) del tramo de la vuelta (follower_init con start_idx = 0, step = +1)
// en el que está la pose, o -1 si está a más de GOTO_ROUTE_TOL_M de la pista.
int goto_locate(const follower_t *lap, const pose_t *pose);

// Calcula las rutas en los dos sentidos desde la pose hasta el waypoint target (0-based).
goto_result_t goto_plan(const follower_params_t *p, const pose_t *pose, int target,
                        goto_plan_t *plan);

// Arma en f la ruta del plan en el sentido dir (GOTO_FWD o GOTO_REV).
void goto_build(follower_t *f, const follower_params_t *p, const goto_plan_t *plan, int dir);

// ---- Giro sobre su eje (antes de tomar la ruta en el otro sentido) ----
#define PIVOT_TOL_RAD  0.17f   // ~10°: el seguidor corrige lo que falte
// Velocidad fija de cada oruga (~2600 cuentas). Con 0.07 y 0.12 m/s el Zumo no vencía la
// fricción al pivotear, ni la calibración con 1500 cuentas (lab 28/11). El retardo de la
// cámara se compensa con la velocidad de giro medida para no pasarse.
#define PIVOT_V        0.25f   // m/s

typedef struct {
    float goal;       // rumbo final (rad)
    int sense;        // +1 antihorario, −1 horario (se fija al inicio: a 180° el ruido
                      // de la cámara haría cambiar de lado)
    float th, rate;   // último rumbo de la cámara y velocidad de giro medida (rad/s)
    bool have;
} pivot_t;

void pivot_start(pivot_t *pv, float theta, float goal);

// Con cada pose de la cámara (dt = s desde la anterior). latency = retardo de la cámara
// a compensar. Devuelve false cuando ya llegó al rumbo (orugas en 0).
bool pivot_update(pivot_t *pv, float theta, float dt, float latency,
                  float *v_left, float *v_right);

#endif
