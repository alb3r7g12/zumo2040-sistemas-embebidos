#include "reflectance.h"
#include <stdlib.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/structs/systick.h"
#include "hardware/sync.h"

#define SENSOR_MASK     (0x1Fu << 18)  // GP18..GP22
#define EMITTER_PIN     26u            // LEDs IR de los sensores de abajo
#define CHARGE_US       12u
#define LOW_CONFIRM_US  10u            // tiempo en bajo para aceptar la descarga (filtra picos)
#define SYST_MASK       0xFFFFFFu      // el SysTick es de 24 bits y cuenta hacia abajo
#define MAX_READS       64
#define READ_PAUSE_MS   2

// Orden S1..S5 (izquierda a derecha).
static const uint32_t SENSOR_PIN[REFL_COUNT] = {22, 21, 20, 19, 18};

static float us_per_cycle;
static uint32_t timeout_cycles, confirm_cycles;

void refl_init(void) {
    for (int i = 0; i < REFL_COUNT; i++) {
        gpio_init(SENSOR_PIN[i]);
        gpio_disable_pulls(SENSOR_PIN[i]);
    }
    // Motores (GP14/GP15) y LEDs IR del frente (GP16/GP17) apagados: no deben meter luz.
    for (uint32_t pin = 14; pin <= 17; pin++) {
        gpio_init(pin);
        gpio_put(pin, 0);
        gpio_set_dir(pin, GPIO_OUT);
    }
    gpio_init(EMITTER_PIN);
    gpio_put(EMITTER_PIN, 1);
    gpio_set_dir(EMITTER_PIN, GPIO_OUT);

    systick_hw->rvr = SYST_MASK;
    systick_hw->cvr = 0;
    systick_hw->csr = 0x5;               // habilitado, reloj del CPU, sin interrupción
    uint32_t hz = clock_get_hz(clk_sys);
    us_per_cycle = 1e6f / hz;
    timeout_cycles = (uint32_t)(REFL_TIMEOUT_US * 1e-6f * hz);
    confirm_cycles = (uint32_t)(LOW_CONFIRM_US * 1e-6f * hz);
    sleep_ms(2);
}

// Una lectura en ciclos del CPU. Corre desde RAM para que el sondeo no dependa de la
// caché de la flash. Devuelve la máscara de sensores que no bajaron.
static uint32_t __not_in_flash_func(read_cycles)(uint32_t cycles[REFL_COUNT]) {
    uint32_t first_low[REFL_COUNT] = {0};
    uint32_t low = 0, pending = (1u << REFL_COUNT) - 1u;
    for (int i = 0; i < REFL_COUNT; i++) cycles[i] = timeout_cycles;

    gpio_put_masked(SENSOR_MASK, SENSOR_MASK);   // carga los cinco capacitores
    gpio_set_dir_out_masked(SENSOR_MASK);
    busy_wait_us_32(CHARGE_US);

    uint32_t irq = save_and_disable_interrupts();
    uint32_t start = systick_hw->cvr;
    gpio_set_dir_in_masked(SENSOR_MASK);
    while (pending) {
        uint32_t level = sio_hw->gpio_in;
        uint32_t now = (start - systick_hw->cvr) & SYST_MASK;
        if (now >= timeout_cycles) break;
        for (int i = 0; i < REFL_COUNT; i++) {
            uint32_t bit = 1u << i;
            if (!(pending & bit)) continue;
            if (level & (1u << SENSOR_PIN[i])) {
                low &= ~bit;
            } else if (!(low & bit)) {
                first_low[i] = now;
                low |= bit;
            } else if (now - first_low[i] >= confirm_cycles) {
                cycles[i] = first_low[i];
                pending &= ~bit;
            }
        }
    }
    restore_interrupts(irq);
    return pending;
}

static int cmp_u32(const void *a, const void *b) {
    uint32_t x = *(const uint32_t *)a, y = *(const uint32_t *)b;
    return (x > y) - (x < y);
}

uint32_t refl_read_avg(float t_us[REFL_COUNT], int n) {
    static uint32_t c[REFL_COUNT][MAX_READS];
    if (n > MAX_READS) n = MAX_READS;
    uint32_t timeouts = 0;
    for (int k = 0; k < n; k++) {
        uint32_t one[REFL_COUNT];
        timeouts |= read_cycles(one);
        for (int i = 0; i < REFL_COUNT; i++) c[i][k] = one[i];
        sleep_ms(READ_PAUSE_MS);
    }
    int lo = n / 4, hi = n - n / 4;
    for (int i = 0; i < REFL_COUNT; i++) {
        qsort(c[i], (size_t)n, sizeof c[i][0], cmp_u32);
        uint64_t sum = 0;
        for (int k = lo; k < hi; k++) sum += c[i][k];
        t_us[i] = (float)sum / (float)(hi - lo) * us_per_cycle;
    }
    return timeouts;
}
