// Sensores de reflectancia del Zumo 2040 leídos como tiempo de descarga (como en
// ZumoReflectanceStage1), pero medido con el SysTick a la frecuencia del CPU en vez
// del timer de 1 µs.
//
// Por qué: en el degradado el tiempo cambia poco con el radio (S3 pasa de 39 a 49 µs
// entre r = 0.07 y 1.00 m, ~1 µs cada 9 cm), así que la resolución de 1 µs de Stage1
// limitaba el radio a ~9 cm y α a decenas de grados. Con el SysTick cada lectura
// queda con la resolución de una vuelta del lazo de sondeo (una fracción de µs), y el
// promedio de varias lecturas la baja todavía más.
#ifndef REFLECTANCE_H
#define REFLECTANCE_H

#include <stdint.h>

#define REFL_COUNT       5          // S1..S5, de izquierda a derecha del Zumo
#define REFL_TIMEOUT_US  5000.0f    // valor que queda en un sensor que no bajó

void refl_init(void);

// Promedio recortado de n lecturas (descarta la cuarta parte más alta y la más baja de
// cada sensor). t_us[i] en µs. Devuelve la máscara de sensores que no bajaron antes de
// REFL_TIMEOUT_US en alguna lectura (bit 0 = S1); 0 = lectura válida.
uint32_t refl_read_avg(float t_us[REFL_COUNT], int n);

#endif
