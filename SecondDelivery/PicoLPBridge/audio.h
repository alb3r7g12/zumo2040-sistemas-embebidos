// Micrófono (MAX4466 en GP26/ADC0) y detección de tonos de comando en la Pico 2 W.
//
// Adquisición determinista: el ADC corre solo a 16 kHz exactos (48 MHz / 3000) y dos
// canales de DMA encadenados llenan por turnos dos bloques de AUDIO_BLOQUE muestras
// (ping-pong), sin usar la CPU. Al terminar cada bloque, la interrupción del DMA lo
// pasa por una cola a la tarea audio.
//
// Tarea audio (núcleo 1, la de más prioridad ahí): corre los tres canales de ../dsp/tonos.c
// (sin filtro, FIR e IIR) sobre las mismas muestras para compararlos en vivo. El canal
// activo (FIR por omisión) es el que manda el comando. Cada ventana de 32 ms va por otra
// cola a la tarea monitor (núcleo 0), que imprime; así el printf no frena al DSP.
#ifndef AUDIO_H
#define AUDIO_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "tonos.h"

#define AUDIO_BLOQUE 256   // 16 ms por bloque de DMA; dos bloques = una ventana de Goertzel

typedef struct {
    uint32_t t_ms;
    uint16_t vpp, dc;               // del último bloque, en cuentas del ADC (nivel del micrófono)
    filtro_t activo;
    ventana_t v[FILTRO_COUNT];      // resultado de cada canal
} audio_ventana_t;

// Arranca la tarea audio en los núcleos de core_mask. on_comando corre en la tarea audio
// cuando el canal activo confirma un tono (0-based). Llamarla antes de vTaskStartScheduler().
void audio_start(UBaseType_t core_mask, UBaseType_t prio, void (*on_comando)(int tono));

// Siguiente ventana pendiente para imprimir (sin esperar). Desde la tarea monitor.
bool audio_ventana(audio_ventana_t *w);

// Teclas del monitor serial (desde la tarea monitor):
//   0 / 1 / 2 = canal que manda el comando (sin filtro / FIR / IIR)
//   k = volver a calibrar el silencio · f = FFT de una ventana · c = capturar 1 s crudo
// (cada comando confirmado también vuelca solo la FFT de la ventana siguiente)
// Regresa true si la tecla era de audio.
bool audio_tecla(int c);

// Imprime el volcado pedido con f o c cuando ya está listo. alive se llama cada tanto
// durante un volcado largo (para el watchdog).
void audio_volcar(void (*alive)(void));

// Contadores para el resumen: bloques procesados, bloques que el DSP no alcanzó a leer
// antes de que el DMA los volviera a escribir y ventanas que no cupieron en la cola.
void audio_contadores(uint32_t *bloques, uint32_t *atrasos, uint32_t *perdidas);

#endif
