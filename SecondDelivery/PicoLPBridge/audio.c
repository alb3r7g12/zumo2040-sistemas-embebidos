#include "audio.h"
#include <math.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "fft.h"
#include "rtos_stats.h"

#define MIC_GPIO       26      // ADC0 (pin 31 de la Pico 2 W)
#define MIC_ADC_INPUT  0
#define ADC_CLKDIV     2999.0f // 48 MHz / (1 + 2999) = 16 000 Hz
#define VENTANA_Q_LEN  8
#define CAPTURA_N      16000   // 1 s
#define STACK_AUDIO    1024

// Dos bloques ping-pong que llena el DMA (cada canal escribe el suyo y arranca al otro).
static uint16_t bloque[2][AUDIO_BLOQUE];
static int dma_ch[2];
static QueueHandle_t bloque_q;    // interrupción del DMA -> audio: índice del bloque lleno
static QueueHandle_t ventana_q;   // audio -> monitor
static void (*comando_cb)(int);

// Contadores: bloques y perdidas los escribe audio; atrasos, la interrupción del DMA.
static volatile uint32_t n_bloques, n_atrasos, n_perdidas;

// Lo escribe monitor (tecla) y lo lee audio.
static volatile filtro_t activo = FILTRO_FIR;
static volatile bool recalibrar;

// Volcado (teclas f y c, y una FFT automática con cada comando). Se pide solo con
// pedido == NADA (monitor con una tecla, audio con un comando); audio llena y avisa con
// el semáforo listo; monitor imprime y regresa pedido a NADA. Mientras lleno es true,
// audio no toca los búferes.
typedef enum { PEDIDO_NADA, PEDIDO_FFT, PEDIDO_CAPTURA } pedido_t;
static volatile pedido_t pedido;
static volatile bool lleno;
static SemaphoreHandle_t listo;
static float snap[FILTRO_COUNT][TONOS_VENTANA];   // salida de cada canal (sin filtro = cruda)
static uint16_t captura[CAPTURA_N];

static exec_time_t et_canal[FILTRO_COUNT] = {
    EXEC_TIME("dsp_sin_filtro"), EXEC_TIME("dsp_fir"), EXEC_TIME("dsp_iir") };

static void on_dma(void) {
    BaseType_t woken = pdFALSE;
    for (uint8_t i = 0; i < 2; i++) {
        if (!dma_channel_get_irq1_status(dma_ch[i])) continue;
        dma_channel_acknowledge_irq1(dma_ch[i]);
        // El otro canal ya arrancó (encadenado); este se deja listo para su siguiente turno.
        dma_channel_set_write_addr(dma_ch[i], bloque[i], false);
        // Si el bloque anterior sigue en la cola, el DSP va un bloque atrás y el DMA ya
        // está escribiendo sobre el que todavía no lee.
        if (uxQueueMessagesWaitingFromISR(bloque_q) > 0) n_atrasos++;
        xQueueSendFromISR(bloque_q, &i, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

// Se llama desde la tarea audio, así la interrupción del DMA queda en su núcleo.
static void adc_dma_init(void) {
    adc_init();
    adc_gpio_init(MIC_GPIO);
    adc_select_input(MIC_ADC_INPUT);
    adc_fifo_setup(true, true, 1, false, false);   // FIFO con DREQ por cada muestra
    adc_set_clkdiv(ADC_CLKDIV);

    for (int i = 0; i < 2; i++) dma_ch[i] = dma_claim_unused_channel(true);
    for (int i = 0; i < 2; i++) {
        dma_channel_config cfg = dma_channel_get_default_config(dma_ch[i]);
        channel_config_set_transfer_data_size(&cfg, DMA_SIZE_16);
        channel_config_set_read_increment(&cfg, false);
        channel_config_set_write_increment(&cfg, true);
        channel_config_set_dreq(&cfg, DREQ_ADC);
        channel_config_set_chain_to(&cfg, dma_ch[1 - i]);
        dma_channel_configure(dma_ch[i], &cfg, bloque[i], &adc_hw->fifo, AUDIO_BLOQUE, false);
        dma_channel_set_irq1_enabled(dma_ch[i], true);
    }
    irq_add_shared_handler(DMA_IRQ_1, on_dma, PICO_SHARED_IRQ_HANDLER_DEFAULT_ORDER_PRIORITY);
    irq_set_enabled(DMA_IRQ_1, true);
    dma_channel_start(dma_ch[0]);
    adc_run(true);
}

static void __not_in_flash_func(audio_task_fn)(void *arg) {
    (void)arg;
    static canal_t canal[FILTRO_COUNT];
    for (int f = 0; f < FILTRO_COUNT; f++) canal_init(&canal[f], (filtro_t)f);
    adc_dma_init();
    float offset = 2048.0f;   // media del bloque anterior (el MAX4466 está centrado en ~1.65 V)
    int snap_n = 0;
    while (true) {
        uint8_t b;
        xQueueReceive(bloque_q, &b, portMAX_DELAY);
        const uint16_t *raw = bloque[b];

        static float x[AUDIO_BLOQUE];
        uint32_t suma = 0;
        uint16_t lo = 4095, hi = 0;
        for (int i = 0; i < AUDIO_BLOQUE; i++) {
            uint16_t r = raw[i];
            suma += r;
            if (r < lo) lo = r;
            if (r > hi) hi = r;
            x[i] = ((float)r - offset) * (1.0f / 2048.0f);
        }
        offset = (float)suma / AUDIO_BLOQUE;

        if (recalibrar) {
            recalibrar = false;
            for (int f = 0; f < FILTRO_COUNT; f++) canal_calibrar(&canal[f]);
        }

        // Volcado pedido por el monitor.
        int tomar = 0;
        if (pedido == PEDIDO_CAPTURA && !lleno) {
            for (int i = 0; i < AUDIO_BLOQUE && snap_n < CAPTURA_N; i++) captura[snap_n++] = raw[i];
            if (snap_n == CAPTURA_N) { snap_n = 0; lleno = true; xSemaphoreGive(listo); }
        } else if (pedido == PEDIDO_FFT && !lleno) {
            tomar = TONOS_VENTANA - snap_n < AUDIO_BLOQUE ? TONOS_VENTANA - snap_n : AUDIO_BLOQUE;
        }

        audio_ventana_t w;
        bool cerro = false;
        for (int f = 0; f < FILTRO_COUNT; f++) {
            exec_begin(&et_canal[f]);
            for (int i = 0; i < AUDIO_BLOQUE; i++) {
                if (canal_muestra(&canal[f], x[i], &w.v[f])) cerro = true;
                if (i < tomar) snap[f][snap_n + i] = canal[f].y;
            }
            exec_end(&et_canal[f]);
        }
        if (tomar) {
            snap_n += tomar;
            if (snap_n == TONOS_VENTANA) { snap_n = 0; lleno = true; xSemaphoreGive(listo); }
        }
        n_bloques++;

        if (!cerro) continue;
        w.t_ms = to_ms_since_boot(get_absolute_time());
        w.vpp = hi - lo;
        w.dc = (uint16_t)offset;
        w.activo = activo;
        if (w.v[w.activo].comando >= 0) {
            comando_cb(w.v[w.activo].comando);
            // FFT automática de la ventana siguiente: el tono sigue sonando y así no hay
            // que atinarle con la tecla f.
            if (pedido == PEDIDO_NADA) pedido = PEDIDO_FFT;
        }
        if (xQueueSend(ventana_q, &w, 0) != pdTRUE) n_perdidas++;
    }
}

void audio_start(UBaseType_t core_mask, UBaseType_t prio, void (*on_comando)(int tono)) {
    comando_cb = on_comando;
    bloque_q = xQueueCreate(2, sizeof(uint8_t));
    ventana_q = xQueueCreate(VENTANA_Q_LEN, sizeof(audio_ventana_t));
    listo = xSemaphoreCreateBinary();
    for (int f = 0; f < FILTRO_COUNT; f++) exec_register(&et_canal[f]);
    xTaskCreateAffinitySet(audio_task_fn, "audio", STACK_AUDIO, NULL, prio, core_mask, NULL);
}

bool audio_ventana(audio_ventana_t *w) { return xQueueReceive(ventana_q, w, 0) == pdTRUE; }

bool audio_tecla(int c) {
    switch (c) {
    case '0': case '1': case '2':
        activo = (filtro_t)(c - '0');
        printf("# audio: manda el comando el canal %s\n", FILTRO_NOMBRE[activo]);
        return true;
    case 'k':
        recalibrar = true;
        printf("# audio: calibrando el silencio (%d ventanas, no hacer ruido)\n", TONOS_CAL_VENTANAS);
        return true;
    case 'f': case 'c':
        if (pedido != PEDIDO_NADA) return true;
        pedido = (c == 'f') ? PEDIDO_FFT : PEDIDO_CAPTURA;
        return true;
    default:
        return false;
    }
}

// FFT con ventana de Hann, en dB respecto a una senoidal de escala completa.
static void fft_db(const float *x, float *db) {
    static float re[TONOS_VENTANA], im[TONOS_VENTANA];
    for (int i = 0; i < TONOS_VENTANA; i++) {
        re[i] = x[i] * (0.5f - 0.5f * cosf(2.0f * 3.14159265f * i / TONOS_VENTANA));
        im[i] = 0.0f;
    }
    fft_radix2(re, im, TONOS_VENTANA);
    for (int k = 0; k <= TONOS_VENTANA / 2; k++)
        db[k] = 20.0f * log10f(hypotf(re[k], im[k]) / (TONOS_VENTANA / 4.0f) + 1e-9f);
}

void audio_volcar(void (*alive)(void)) {
    if (xSemaphoreTake(listo, 0) != pdTRUE) return;
    if (pedido == PEDIDO_CAPTURA) {
        printf("# captura: %d muestras del ADC a 16 kHz (lineas M,valor)\n", CAPTURA_N);
        for (int i = 0; i < CAPTURA_N; i++) {
            printf("M,%u\n", captura[i]);
            if ((i & 255) == 0) alive();
        }
    } else {
        static float db[FILTRO_COUNT][TONOS_VENTANA / 2 + 1];
        for (int f = 0; f < FILTRO_COUNT; f++) fft_db(snap[f], db[f]);
        printf("# FFT de 512 (Hann), dB: F,k,hz,cruda_db,fir_db,iir_db\n");
        for (int k = 0; k <= TONOS_VENTANA / 2; k++) {
            printf("F,%d,%.2f,%.1f,%.1f,%.1f\n", k, k * TONOS_FS_HZ / TONOS_VENTANA,
                   db[0][k], db[1][k], db[2][k]);
            if ((k & 63) == 0) alive();
        }
    }
    printf("# fin del volcado\n");
    pedido = PEDIDO_NADA;
    lleno = false;
}

void audio_contadores(uint32_t *bloques, uint32_t *atrasos, uint32_t *perdidas) {
    *bloques = n_bloques;
    *atrasos = n_atrasos;
    *perdidas = n_perdidas;
}
