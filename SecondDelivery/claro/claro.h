// Ir a la zona más clara (o a la más oscura) del degradado solo con los sensores de
// reflectancia.
//
// Como una bacteria (quimiotaxis "corre y voltea"): solo compara el gris de dos lugares
// separados ~13 cm, siempre leyendo quieto. No usa la tabla de calibración ni α, ni
// necesita saber cuánto gira el Zumo.
//
//   1. Mide aquí (suma de los 5 sensores, 32 lecturas) y avanza un tramo.
//   2. Si allá está más claro (o más oscuro, según la meta), se queda y sigue así.
//      Hacia lo oscuro funciona mejor: ahí el gris cambia mucho más con la distancia
//      (lab 30/11: entre 1.1 y 1.3 m la suma sube ~430 µs; entre 0.5 y 0.7 m, ~15 µs).
//   3. Si no, regresa, gira ~70° y prueba otra dirección.
//   4. Si da más de una vuelta (6 intentos) sin que ninguna dirección mejore: llegó.
//
// Hacia lo claro con cámara (ver descend() en claro.c): los sensores miden el gradiente
// probando dos rumbos a 90°, avanza cuesta abajo y, cuando la suma de los sensores ya es
// la de la zona clara, la cámara lo lleva a la esquina blanca (ahí el gris es plano).
//
// Apoyo de la cámara hacia lo oscuro: a menos de ~0.7 m de la esquina blanca el
// gris es plano y los sensores no tienen de dónde agarrarse (lab 30/11). Si hay pose de
// la cámara y se conoce dónde está la esquina blanca, primero se aleja de ella en línea
// recta hasta salir de esa zona; de ahí en adelante deciden los sensores.
//
// Es el mismo código en el Zumo (../ZumoGrayLevel) y en la PC (make test, con un
// terreno y un Zumo simulados).
#ifndef CLARO_H
#define CLARO_H

#include <stdbool.h>
#include <stdint.h>

#define CLARO_SENSORS 5

typedef struct {
    // Promedio de n lecturas de los 5 sensores (µs). false = algún sensor no bajó
    // (Zumo levantado o fuera del tapete).
    bool (*read)(float t_us[CLARO_SENSORS], int n);
    void (*motors)(int32_t left, int32_t right);   // cuentas, −6000..6000
    uint32_t (*now_ms)(void);
    void (*wait_ms)(uint32_t ms);
    bool (*stop_requested)(void);                  // botón de paro
    // Pose reciente de la cámara (m, m, rad; 0 = +x, antihorario). false = no hay.
    // NULL = sin cámara.
    bool (*pose)(float *x, float *y, float *theta);
} claro_hw_t;

typedef struct {
    float x, y;   // m, esquina blanca en coordenadas de la cámara
} claro_corner_t;

typedef enum {
    CLARO_SIN_MEJORA,   // ninguna dirección mejora: llegó
    CLARO_ZONA_CLARA,   // hacia lo claro con cámara: los sensores vieron la zona clara
    CLARO_PARO,         // botón de paro
    CLARO_SIN_PISO,     // sensores sin descarga
    CLARO_MAX_PASOS,    // se acabaron los pasos sin llegar
    CLARO_SIN_CAMARA,   // hacia lo claro con cámara: no llegó la pose
} claro_result_t;

// dark = false: hacia lo más claro; true: hacia lo más oscuro. corner = esquina blanca
// para el apoyo de la cámara (NULL = solo sensores).
claro_result_t claro_run(const claro_hw_t *hw, bool dark, const claro_corner_t *corner);
const char *claro_result_name(claro_result_t r);

// Mide con los sensores hacia dónde se aclara el gris: prueba cuatro rumbos a 90° (en cada
// uno avanza ~10 cm, mide y regresa; la cámara solo para girar exacto), toma la diferencia
// centrada en cada eje y vuelve al rumbo inicial.
// *beta (rad) = dirección hacia lo más claro respecto al frente del Zumo (0 = enfrente,
// positivo = a la izquierda). En el degradado radial es la dirección a la esquina blanca.
bool claro_gradient(const claro_hw_t *hw, float *beta);

#endif
