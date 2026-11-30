// Pico 2 W — puente WiFi -> CAN para la Second Delivery.
//
// La cámara del techo manda por UDP (puerto 5000) un JSON con los marcadores.
// Este programa toma el marcador 4 (el del Zumo) y lo manda por CAN:
//
//   LP_POSE  ID 0x100  DLC 6  big-endian
//     bytes 0-1: x [mm] int16 | bytes 2-3: y [mm] int16 | bytes 4-5: ángulo [0.1°] int16
//
// También es el puente de la GUI de la PC para ir a un waypoint (../gui/):
//   UDP 5002 "GOTO n" (n = 1..14) o "STOP" -> CAN WP_GOTO  ID 0x110 DLC 1 (byte 0 = n, 0 = alto)
//     y contesta "OK GOTO n" / "OK STOP" si el Zumo dio ACK, o "ERR CAN" si no.
//   CAN WP_STATUS ID 0x111 DLC 7 (estado, waypoint, sentido, largo hacia adelante y
//     hacia atrás en cm) -> UDP "ESTADO e n s f r" a la GUI (la dirección que mandó el último
//     comando; "HOLA" solo registra la dirección).
//
// Y escucha el micrófono (MAX4466 en GP26, audio.c y ../dsp/): un tono de comando
// confirmado va al Zumo como CAN WP_TONE ID 0x112 DLC 1 (byte 0 = 1 o 2) y se avisa a la
// GUI con "TONO t". Con un destino nuevo el Zumo espera quieto el tono que elige el
// sentido: 1250 Hz = adelante (el de la vuelta), 1750 Hz = atrás.
//
// Reparto entre núcleos, con FreeRTOS SMP (cada tarea fija a un núcleo):
//   núcleo 0: WiFi y lwIP. Tareas del SDK: la del chip WiFi (async_context, "cyw43") y
//             la de lwIP ("tcpip_thread", donde corren los callbacks UDP y el parseo del
//             JSON). Tareas propias: net (conexión, suscripción y respuestas a la GUI)
//             y monitor (LED, watchdog, resumen cada 2 s y tiempos cada 10 s).
//             monitor también imprime las ventanas del micrófono y atiende las teclas
//             del monitor serial (audio.h).
//   núcleo 1: tarea audio (la de más prioridad del núcleo): filtros y Goertzel sobre cada
//             bloque de 16 ms que deja el DMA del ADC. Tarea can, única dueña del MCP2515
//             (envío con su espera de ACK de hasta 10 ms e impresión de cada pose). Así el
//             ACK y el printf no detienen la recepción WiFi. Las dos duermen hasta que les
//             llega trabajo (cola desde la interrupción del DMA / notificación de tarea).
// Sincronización: colas de FreeRTOS. Del núcleo 0 al 1 van las poses y los WP_GOTO de la
// GUI (y una notificación para despertar a can); del 1 al 0, las respuestas para la GUI
// (texto) que manda net por UDP y las ventanas del micrófono que imprime monitor. Un tono
// confirmado pasa de audio a can por su propia cola (tone_q). lwIP se usa
// fuera de tcpip_thread solo entre cyw43_arch_lwip_begin()/end(). Los contadores los escribe una sola tarea y las demás
// solo los leen. El watchdog (3 s) solo se alimenta si can y net siguen vivas.
//
// LED de la Pico 2 W (montada en el Zumo normalmente no hay monitor serial):
//   parpadeo rápido   = conectando al WiFi
//   encendido fijo    = WiFi conectado, esperando poses de la cámara
//   parpadea con cada pose = la pose salió por CAN y el Zumo la confirmó (ACK)
//   apagado con WiFi  = llegan poses pero nadie da ACK (revisar bus CAN / Zumo)
//
// La red WiFi se configura en wifi_config.h (no se sube al repo).
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "pico/async_context_freertos.h"
#include "hardware/watchdog.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "lwip/udp.h"
#include "lwip/pbuf.h"
#include "lwip/etharp.h"
#include "audio.h"
#include "mcp2515.h"
#include "rtos_stats.h"
#include "wifi_config.h"   // WIFI_SSID y WIFI_PASSWORD (copiar de wifi_config.example.h)

#define TELEMETRY_PORT 5000
#define SUBSCRIBE_PORT 5001   // el servidor de la cámara acepta suscripciones en este puerto

#define MARKER_ID 4   // marcador del Zumo
#define LP_POSE_ID  0x100
#define LP_POSE_DLC 6
#define POSE_QUEUE_LEN 8      // la cámara manda ráfagas de 4-5 poses tras un hueco de WiFi
#define WP_CMD_PORT   5002
#define WP_GOTO_ID    0x110
#define WP_GOTO_DLC   1
#define WP_STATUS_ID  0x111
#define WP_STATUS_DLC 7
#define WP_TONE_ID    0x112
#define WP_TONE_DLC   1
#define WAYPOINT_COUNT 14
#define GUI_QUEUE_LEN 4
#define MAX_RX_FRAMES 4       // por pasada, como en el Zumo
#define CAN_RETRY_MS  1000    // reintento de arranque del MCP2515
#define ALIVE_MS      100     // can y net despiertan al menos así de seguido (watchdog)
#define STATUS_MS     2000
#define STATS_MS      10000   // tiempos de FreeRTOS (rtos_stats.h)
#define AUDIO_CADA    8       // imprime 1 de cada 8 ventanas del micrófono (256 ms)

// Sentido que elige cada tono en el Zumo (ver lp_can.h del Zumo).
static const char *const TONO_ACCION[TONOS_COUNT] = { "adelante", "atras" };

// Tareas. La prioridad solo compite entre tareas del mismo núcleo.
#define CORE0         (1u << 0)
#define CORE1         (1u << 1)
#define PRIO_AUDIO    5       // núcleo 1: el DSP no debe esperar al ACK del CAN
#define PRIO_CAN      4
#define PRIO_NET      3       // la del chip WiFi y la de lwIP son 4 (ver lwipopts.h)
#define PRIO_MONITOR  1
#define STACK_TASK    1024    // palabras de 4 bytes (printf con floats)
#define ASYNC_CONTEXT_STACK_WORDS 1024   // tarea del chip WiFi (async_context del SDK)

typedef struct {
    float x;      // m
    float y;      // m
    float angle;  // grados
    uint32_t t_us; // llegada del paquete UDP (time_us_32), para medir huecos y ráfagas
} pose_t;

static QueueHandle_t pose_q;   // tcpip_thread -> can
static QueueHandle_t goto_q;   // tcpip_thread -> can, byte del WP_GOTO (0 = alto)
static QueueHandle_t tone_q;   // audio -> can, tono confirmado (1 o 2)
static QueueHandle_t reply_q;  // can -> net, texto para la GUI
static TaskHandle_t can_task;

typedef struct { char text[32]; } gui_reply_t;   // "ESTADO e n s f r" cabe holgado

// Contadores acumulados. Cada uno lo escribe una sola tarea.
static volatile uint32_t n_rx, n_nomarker;          // tcpip_thread
static volatile uint32_t n_ok, n_fail, can_alive;   // can
static volatile bool can_ok;                        // can
static volatile uint32_t net_alive;                 // net
static volatile bool net_ready;                     // net: WiFi conectado y UDP abierto

static exec_time_t et_json = EXEC_TIME("udp_json"), et_pose = EXEC_TIME("can_pose");

static bool get_num(const char *obj, const char *key, float *out) {
    const char *k = strstr(obj, key);
    if (!k) return false;
    char *end;
    float v = strtof(k + strlen(key), &end);   // strtof ignora espacios iniciales
    if (end == k + strlen(key)) return false;
    *out = v;
    return true;
}

// Busca el marcador MARKER_ID en {"markers":[{"id":..,"x":..,"y":..,"angle":..},...]}.
// Funciona con o sin espacios después de los dos puntos (formato nuevo del servidor y
// formato de la guía). Misma idea que el gateway de otro equipo que ya funcionó.
static bool parse_marker(char *json, pose_t *out) {
    char *p = json;
    while ((p = strstr(p, "\"id\":")) != NULL) {
        int id = atoi(p + 5);                  // atoi también ignora espacios
        char *end = strchr(p, '}');
        if (!end) return false;
        if (id == MARKER_ID) {
            *end = '\0';                       // limita la búsqueda a este marcador
            bool ok = get_num(p, "\"x\":", &out->x) && get_num(p, "\"y\":", &out->y) &&
                      get_num(p, "\"angle\":", &out->angle);
            *end = '}';
            return ok;
        }
        p = end;
    }
    return false;
}

static void on_udp_packet(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                          const ip_addr_t *addr, u16_t port) {
    (void)arg; (void)pcb; (void)addr; (void)port;
    if (p == NULL) return;

    // static: el callback corre en la tarea tcpip_thread (strtof usa bastante pila);
    // 1 KB en la pila la desbordaba.
    static char json[1536];
    exec_begin(&et_json);
    uint16_t len = pbuf_copy_partial(p, json, sizeof(json) - 1, 0);
    json[len] = '\0';
    pbuf_free(p);

    n_rx++;
    pose_t pose;
    bool found = parse_marker(json, &pose);
    exec_end(&et_json);
    if (!found) { n_nomarker++; return; }
    pose.t_us = time_us_32();
    // Cola llena (can se atrasó): se tira la pose más vieja, nunca la nueva.
    if (xQueueSend(pose_q, &pose, 0) != pdTRUE) {
        pose_t old;
        xQueueReceive(pose_q, &old, 0);
        xQueueSend(pose_q, &pose, 0);
    }
    xTaskNotifyGive(can_task);
}

// Dirección de la GUI (la del último comando). La escribe tcpip_thread y la lee net con
// cyw43_arch_lwip_begin() tomado, así nunca a la vez.
static ip_addr_t gui_addr;
static u16_t gui_port = 0;   // 0 = la GUI todavía no manda nada

static void on_cmd_packet(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                          const ip_addr_t *addr, u16_t port) {
    (void)arg; (void)pcb;
    if (p == NULL) return;
    char text[16];
    uint16_t len = pbuf_copy_partial(p, text, sizeof(text) - 1, 0);
    text[len] = '\0';
    pbuf_free(p);

    int n;
    if (strcmp(text, "HOLA") == 0) {   // la GUI solo quiere recibir los avisos de tono
        ip_addr_copy(gui_addr, *addr);
        gui_port = port;
        return;
    }
    if (strcmp(text, "STOP") == 0) n = 0;
    else if (sscanf(text, "GOTO %d", &n) != 1 || n < 1 || n > WAYPOINT_COUNT) {
        printf("GUI: comando desconocido \"%s\"\n", text);
        return;
    }
    ip_addr_copy(gui_addr, *addr);
    gui_port = port;
    uint8_t wp = (uint8_t)n;
    if (xQueueSend(goto_q, &wp, 0) != pdTRUE) printf("GUI: cola de comandos llena, se descarta\n");
    else xTaskNotifyGive(can_task);
}

// Manda un texto por UDP (desde net, con lwIP tomado).
static void udp_send_text(struct udp_pcb *pcb, const char *text, const ip_addr_t *addr, u16_t port) {
    size_t len = strlen(text);
    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, len, PBUF_RAM);
    if (!p) return;
    memcpy(p->payload, text, len);
    udp_sendto(pcb, p, addr, port);
    pbuf_free(p);
}

static int16_t to_fixed(float value, float scale) {
    float scaled = value * scale;
    return (int16_t)(scaled >= 0.0f ? scaled + 0.5f : scaled - 0.5f);
}

static void put_i16(uint8_t *dst, int16_t value) {
    dst[0] = (uint8_t)((uint16_t)value >> 8);
    dst[1] = (uint8_t)value;
}

static bool send_pose(const pose_t *p) {
    can_frame_t frame = { .id = LP_POSE_ID, .dlc = LP_POSE_DLC };
    put_i16(&frame.data[0], to_fixed(p->x, 1000.0f));
    put_i16(&frame.data[2], to_fixed(p->y, 1000.0f));
    put_i16(&frame.data[4], to_fixed(p->angle, 10.0f));

    bool sent = mcp2515_send_message(&frame);

    // t = llegada por WiFi; cola = espera hasta salir por CAN. Si dos poses llegan
    // con t casi igual, la ráfaga viene del WiFi; si t está separado y la cola es
    // grande, el retraso es de la Pico.
    printf("LP t=%lu ms cola=%lu us x=%.3f y=%.3f ang=%.1f | TX ID=0x%03X DLC=%d Data=",
           (unsigned long)(p->t_us / 1000u), (unsigned long)(time_us_32() - p->t_us),
           p->x, p->y, p->angle, (unsigned)frame.id, frame.dlc);
    for (int i = 0; i < frame.dlc; i++) printf("%02X ", frame.data[i]);
    printf("%s\n", sent ? "OK" : "FALLO (sin ACK)");
    return sent;
}

// ---------------------------------------------------------- núcleo 1: can ----

static void push_reply(const char *text) {
    gui_reply_t r;
    snprintf(r.text, sizeof r.text, "%s", text);
    printf("-> GUI: %s\n", r.text);
    xQueueSend(reply_q, &r, 0);
}

// Tono confirmado (tarea audio, núcleo 1): se le pasa a can para mandarlo al Zumo.
static void on_tono(int tono) {
    uint8_t t = (uint8_t)(tono + 1);
    if (xQueueSend(tone_q, &t, 0) == pdTRUE) xTaskNotifyGive(can_task);
}

// WP_TONE hacia el Zumo; avisa a la GUI "TONO t" (o "ERR CAN" si nadie dio ACK).
static void send_tone(uint8_t t) {
    can_frame_t frame = { .id = WP_TONE_ID, .dlc = WP_TONE_DLC, .data = { t } };
    char text[24];
    if (!(can_ok && mcp2515_send_message(&frame))) snprintf(text, sizeof text, "ERR CAN");
    else snprintf(text, sizeof text, "TONO %u", t);
    push_reply(text);
}

// WP_GOTO de la GUI (o de un tono) hacia el Zumo; contesta si dio ACK.
static void send_goto(uint8_t wp) {
    can_frame_t frame = { .id = WP_GOTO_ID, .dlc = WP_GOTO_DLC, .data = { wp } };
    char text[24];
    if (!(can_ok && mcp2515_send_message(&frame))) snprintf(text, sizeof text, "ERR CAN");
    else if (wp == 0) snprintf(text, sizeof text, "OK STOP");
    else snprintf(text, sizeof text, "OK GOTO %u", wp);
    push_reply(text);
}

// WP_STATUS del Zumo hacia la GUI.
static void read_status(void) {
    can_frame_t rx;
    for (int n = 0; n < MAX_RX_FRAMES && mcp2515_read_message(&rx); n++) {
        if (rx.id != WP_STATUS_ID || rx.dlc < WP_STATUS_DLC) continue;
        char text[32];
        snprintf(text, sizeof text, "ESTADO %u %u %u %u %u", rx.data[0], rx.data[1], rx.data[2],
                 (unsigned)((rx.data[3] << 8) | rx.data[4]), (unsigned)((rx.data[5] << 8) | rx.data[6]));
        push_reply(text);
    }
}

static void on_can_irq(uint gpio, uint32_t events) {
    (void)gpio; (void)events;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(can_task, &woken);
    portYIELD_FROM_ISR(woken);
}

// Despierta con una pose o un WP_GOTO (notificación de tcpip_thread), con un WP_STATUS
// del Zumo (interrupción INT del MCP2515) o cada ALIVE_MS.
static void can_task_fn(void *arg) {
    (void)arg;
    const mcp2515_pins_t pins = MCP2515_PINS_PICO2W;
    mcp2515_init(pins);
    can_ok = mcp2515_start();
    printf("MCP2515: %s\n", can_ok ? "listo" : "no responde (se reintenta cada segundo)");
    gpio_set_irq_enabled_with_callback(pins.irq, GPIO_IRQ_EDGE_FALL, true, on_can_irq);
    uint32_t last_retry = to_ms_since_boot(get_absolute_time());
    while (true) {
        // INT en bajo sin flanco nuevo = quedan mensajes: se vuelve a leer en el siguiente tick.
        bool pending = can_ok && !gpio_get(pins.irq);
        ulTaskNotifyTake(pdTRUE, pending ? 1 : pdMS_TO_TICKS(ALIVE_MS));
        can_alive++;
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (!can_ok && now - last_retry >= CAN_RETRY_MS) {
            last_retry = now;
            can_ok = mcp2515_start();
        }
        uint8_t wp;
        while (xQueueReceive(goto_q, &wp, 0) == pdTRUE) send_goto(wp);
        while (xQueueReceive(tone_q, &wp, 0) == pdTRUE) send_tone(wp);
        if (can_ok && !gpio_get(pins.irq)) read_status();
        pose_t p;
        while (xQueueReceive(pose_q, &p, 0) == pdTRUE) {
            exec_begin(&et_pose);
            if (can_ok && send_pose(&p)) n_ok++;
            else n_fail++;
            exec_end(&et_pose);
        }
    }
}

// ------------------------------------------------- núcleo 0: net y monitor ----

static void led(bool on) { cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, on); }

static ip_addr_t server;   // servidor de la cámara (gateway); lo escribe net antes de net_ready

// Alimenta el watchdog solo si can y net avanzaron desde la última vez: si cualquiera
// de los dos núcleos se cuelga, la Pico se reinicia sola.
static void feed_watchdog(void) {
    static uint32_t seen_can, seen_net;
    uint32_t c = can_alive, n = net_alive;
    if (c != seen_can && n != seen_net) { seen_can = c; seen_net = n; watchdog_update(); }
}

// LED según los resultados que reporta can.
static void update_led(void) {
    static uint32_t seen_ok, seen_fail;
    uint32_t ok = n_ok, fail = n_fail;
    if (ok != seen_ok) { seen_ok = ok; led(ok & 1); }
    if (fail != seen_fail) { seen_fail = fail; led(false); }
}

// Resumen cada 2 s: sirve para medir cuántas poses por segundo manda la cámara.
static void print_status(void) {
    static uint32_t p_rx, p_nomarker, p_ok, p_fail;
    uint32_t rx = n_rx, nomarker = n_nomarker, ok = n_ok, fail = n_fail;
    printf("# 2 s: UDP=%lu sin_marcador4=%lu CAN_ok=%lu CAN_fallo=%lu MCP2515=%s\n",
           (unsigned long)(rx - p_rx), (unsigned long)(nomarker - p_nomarker),
           (unsigned long)(ok - p_ok), (unsigned long)(fail - p_fail),
           can_ok ? "ok" : "NO RESPONDE");
    if (rx == p_rx) {
        // No llegó nada: ¿la Pico ve al servidor de la cámara?
        struct eth_addr *mac; const ip4_addr_t *ipr;
        cyw43_arch_lwip_begin();
        bool arp = etharp_find_addr(netif_list, ip_2_ip4(&server), &mac, &ipr) >= 0;
        cyw43_arch_lwip_end();
        printf("#   no llega UDP; ARP del servidor %s\n",
               arp ? "OK (la red funciona, revisar la camara)" : "SIN respuesta (no hay comunicacion)");
    }
    p_rx = rx; p_nomarker = nomarker; p_ok = ok; p_fail = fail;
}

static void print_line(const char *line) { fputs(line, stdout); }

static void print_audio_status(void) {
    static uint32_t p_bloques;
    uint32_t bloques, atrasos, perdidas;
    audio_contadores(&bloques, &atrasos, &perdidas);
    printf("# 2 s: audio bloques=%lu (deben ser 125) atrasos_dma=%lu ventanas_perdidas=%lu\n",
           (unsigned long)(bloques - p_bloques), (unsigned long)atrasos, (unsigned long)perdidas);
    p_bloques = bloques;
}

// A,t_ms,vpp,dc,activo, y por canal (sin filtro, FIR, IIR): veredicto,snr_db.
static void print_ventana(const audio_ventana_t *w) {
    printf("A,%lu,%u,%u,%s", (unsigned long)w->t_ms, w->vpp, w->dc, FILTRO_NOMBRE[w->activo]);
    for (int f = 0; f < FILTRO_COUNT; f++) {
        const ventana_t *v = &w->v[f];
        if (v->veredicto == VENTANA_TONO) printf(",tono%d", v->tono + 1);
        else printf(",%s", VEREDICTO_NOMBRE[v->veredicto]);
        printf(",%.1f", v->snr_db);
    }
    printf("\n");
}

// Ventanas del micrófono: 1 de cada AUDIO_CADA, y siempre la que confirma un comando.
static void print_audio(void) {
    static uint32_t n;
    audio_ventana_t w;
    while (audio_ventana(&w)) {
        int cmd = w.v[w.activo].comando;
        if (n++ % AUDIO_CADA == 0 || cmd >= 0) print_ventana(&w);
        if (cmd >= 0)
            printf("# TONO %d (%.0f Hz, canal %s) -> WP_TONE: %s\n", cmd + 1,
                   TONOS_HZ[cmd], FILTRO_NOMBRE[w.activo], TONO_ACCION[cmd]);
    }
}

// Tarea monitor: watchdog, LED, micrófono y teclas cada 10 ms, resumen cada 2 s y
// tiempos cada 10 s.
static void monitor_task_fn(void *arg) {
    (void)arg;
    // Si algo se cuelga más de 3 s, la Pico se reinicia sola en vez de quedarse muerta.
    // Se activa cuando el chip WiFi ya arrancó (cyw43_arch_init tarda en cargar su firmware).
    while (net_alive == 0) {   // mientras arranca el WiFi, igual se vacía la cola del micrófono
        print_audio();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    watchdog_enable(3000, true);
    TickType_t wake = xTaskGetTickCount();
    uint32_t last_status = 0, last_stats = 0;
    while (true) {
        feed_watchdog();
        int c = getchar_timeout_us(0);
        if (c != PICO_ERROR_TIMEOUT && !audio_tecla(c)) printf("# teclas: 0/1/2 canal, k calibrar, f FFT, c captura\n");
        audio_volcar(feed_watchdog);
        print_audio();
        if (net_ready) {
            update_led();
            uint32_t now = to_ms_since_boot(get_absolute_time());
            if (now - last_status >= STATUS_MS) { last_status = now; print_status(); print_audio_status(); }
            if (now - last_stats >= STATS_MS) { last_stats = now; rtos_stats_report(print_line); }
        }
        xTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
    }
}

// El chip WiFi y lwIP trabajan en tareas del SDK; aquí se fijan al núcleo 0.
static bool wifi_init_core0(void) {
    static async_context_freertos_t ctx;
    async_context_freertos_config_t cfg = async_context_freertos_default_config();
    cfg.task_core_id = 0;
    // La pila por omisión (configMINIMAL_STACK_SIZE) quedaba con solo 47 palabras libres
    // en la primera prueba (28/11).
    cfg.task_stack_size = ASYNC_CONTEXT_STACK_WORDS;
    if (!async_context_freertos_init(&ctx, &cfg)) return false;
    cyw43_arch_set_async_context(&ctx.core);
    if (cyw43_arch_init()) return false;
    TaskHandle_t tcpip = xTaskGetHandle(TCPIP_THREAD_NAME);
    if (tcpip) vTaskCoreAffinitySet(tcpip, CORE0);
    return true;
}

// Tarea net: conecta, abre los puertos UDP y luego manda la suscripción cada 2 s y las
// respuestas para la GUI en cuanto can las deja en la cola.
static void net_task_fn(void *arg) {
    (void)arg;
    if (!wifi_init_core0()) {
        printf("Wi-Fi init failed\n");
        vTaskSuspend(NULL);
    }
    cyw43_arch_enable_sta_mode();

    printf("Conectando a \"%s\"...\n", WIFI_SSID);
    cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
    bool blink = false;
    while (cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA) != CYW43_LINK_UP) {
        int st = cyw43_tcpip_link_status(&cyw43_state, CYW43_ITF_STA);
        if (st == CYW43_LINK_FAIL || st == CYW43_LINK_NONET || st == CYW43_LINK_BADAUTH) {
            printf("Wi-Fi falló (estado %d), reintentando...\n", st);
            cyw43_arch_wifi_connect_async(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK);
        }
        led(blink = !blink);
        net_alive++;
        vTaskDelay(pdMS_TO_TICKS(ALIVE_MS));
    }
    {
        uint8_t b[6] = {0};
        cyw43_wifi_get_bssid(&cyw43_state, b);
        int32_t rssi = 0;
        cyw43_wifi_get_rssi(&cyw43_state, &rssi);
        cyw43_arch_lwip_begin();
        printf("Conectado, IP %s, AP %02X:%02X:%02X:%02X:%02X:%02X, RSSI %ld dBm\n",
               ip4addr_ntoa(netif_ip4_addr(netif_list)), b[0], b[1], b[2], b[3], b[4], b[5],
               (long)rssi);
        cyw43_arch_lwip_end();
    }
    led(true);

    // Sin esto el radio acumula los broadcast y llegan con segundos de retraso.
    cyw43_wifi_pm(&cyw43_state, CYW43_NO_POWERSAVE_MODE);
    cyw43_arch_lwip_begin();
    struct udp_pcb *pcb = udp_new();
    udp_bind(pcb, IP_ADDR_ANY, TELEMETRY_PORT);
    udp_recv(pcb, on_udp_packet, NULL);
    struct udp_pcb *cmd_pcb = udp_new();
    udp_bind(cmd_pcb, IP_ADDR_ANY, WP_CMD_PORT);
    udp_recv(cmd_pcb, on_cmd_packet, NULL);
    server = *netif_ip4_gw(netif_list);
    printf("servidor %s, escuchando UDP %d (camara) y %d (GUI de waypoints)\n",
           ip4addr_ntoa(&server), TELEMETRY_PORT, WP_CMD_PORT);
    cyw43_arch_lwip_end();
    net_ready = true;

    // El servidor de la cámara manda broadcast al 5000, pero ese broadcast puede no
    // salir por el hotspot. También acepta suscripciones en UDP 5001: le mandamos un
    // paquete (desde nuestro puerto 5000) y registra nuestra IP para enviarnos directo.
    // Se repite cada 2 s por si el servidor reinicia o expira la suscripción.
    uint32_t last_sub = 0;
    bool first = true;
    while (true) {
        net_alive++;
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (first || now - last_sub >= STATUS_MS) {
            first = false;
            last_sub = now;
            cyw43_arch_lwip_begin();
            udp_send_text(pcb, "subscribe", &server, SUBSCRIBE_PORT);   // inofensivo si el servidor no lo usa
            cyw43_arch_lwip_end();
        }
        gui_reply_t r;
        if (xQueueReceive(reply_q, &r, pdMS_TO_TICKS(ALIVE_MS)) != pdTRUE) continue;
        cyw43_arch_lwip_begin();
        do {
            if (gui_port != 0) udp_send_text(cmd_pcb, r.text, &gui_addr, gui_port);
        } while (xQueueReceive(reply_q, &r, 0) == pdTRUE);
        cyw43_arch_lwip_end();
    }
}

int main(void) {
    stdio_init_all();
    bool wd_reboot = watchdog_caused_reboot();
    sleep_ms(1500);   // tiempo para abrir el monitor serial
    if (wd_reboot) printf("AVISO: reinicio por watchdog (el programa se habia colgado)\n");

    pose_q = xQueueCreate(POSE_QUEUE_LEN, sizeof(pose_t));
    goto_q = xQueueCreate(GUI_QUEUE_LEN, sizeof(uint8_t));
    tone_q = xQueueCreate(GUI_QUEUE_LEN, sizeof(uint8_t));
    reply_q = xQueueCreate(GUI_QUEUE_LEN, sizeof(gui_reply_t));
    exec_register(&et_json);
    exec_register(&et_pose);
    // CAN y audio en el núcleo 1: así se puede revisar el bus aunque el WiFi tarde.
    audio_start(CORE1, PRIO_AUDIO, on_tono);
    xTaskCreateAffinitySet(can_task_fn, "can", STACK_TASK, NULL, PRIO_CAN, CORE1, &can_task);
    xTaskCreateAffinitySet(net_task_fn, "net", STACK_TASK, NULL, PRIO_NET, CORE0, NULL);
    xTaskCreateAffinitySet(monitor_task_fn, "monitor", STACK_TASK, NULL, PRIO_MONITOR, CORE0, NULL);
    vTaskStartScheduler();   // no regresa
}
