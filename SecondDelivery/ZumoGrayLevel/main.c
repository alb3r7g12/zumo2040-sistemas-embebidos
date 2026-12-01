// Zumo 2040 — Radio y ángulo α con los sensores de reflectancia (pruebas de
// integración 1 y 2 de la entrega final).
//
// En el degradado del tapete el gris depende solo de la distancia r a la esquina
// blanca. Con una tabla de calibración t_i(r) por sensor, cada lectura se convierte a
// un radio por sensor y la recta r_i vs s_i da r0 (radio de S3) y α (ver
// ../alpha/alpha.h; es el MISMO alpha.c que prueba la PC con `make test`).
//
// α = ángulo entre la fila de sensores y la tangente al arco: 0 = el Zumo apunta hacia
// la esquina negra (o hacia la blanca: la fila no tiene frente, α ≡ α + 180°).
// Positivo = el lado derecho (S5) queda más lejos de la esquina blanca. Rango ±90°.
//
// Botón B = ir a la zona más clara (o más oscura, ver B_A_LO_OSCURO) del degradado con los
// sensores (../claro/claro.h). Con el Zumo en marcha, B otra vez = paro.
//
// Cámara (opcional): recibe LP_POSE (0x100) de la Pico 2 W por CAN, como
// ZumoWaypointFollower, o la línea "P x y ang_deg" por el USB (la manda gui/gris_en_vivo.py).
// Con las esquinas blanca (0,0) y oscura (1,1) guardadas da la referencia real de r y α para calibrar y medir sin cinta ni transportador, y en "ir a
// lo más oscuro" lo saca de la zona plana junto a la esquina blanca.
//
// Se maneja desde el monitor serial (escribir el comando y "Send"). Comandos:
//   n          nueva calibración (borra la tabla y las estadísticas)
//   x          borra solo las estadísticas (entre la prueba de radio y la de α)
//   c R        calibra en el radio R (m) con α = 0: guarda los 5 tiempos
//   c          igual, con el radio que da la cámara (distancia a la esquina blanca)
//   t          imprime la tabla como código C para pegarla en CAL_DEFAULT
//   m          mide r0 y α
//   m R A      mide y compara contra la referencia: radio R (m) y α = A (grados)
//              (sin R A, si hay cámara y esquina blanca, la referencia la da la cámara)
//   s          resumen de errores de las mediciones con referencia
//   g          ir a lo más claro
//   o          ir a lo más oscuro
//   p          imprime la pose de la cámara
//   w          guarda la pose actual como esquina blanca, el (0,0) del degradado
//   k          guarda la pose actual como esquina oscura, el (1,1)
//   l          localiza con el gris: radio (tabla) y dirección de la esquina blanca
//              respecto al frente (gradiente); compara contra la cámara
//   v / q      empieza / deja de imprimir la línea D en vivo (la manda la GUI)
// Botón A = "m" sin referencia (prende el LED amarillo mientras lee).
//
// En vivo (GUI ../gui/gris_en_vivo.py, conectada a este mismo USB): "v" imprime cada 200 ms
// la línea D,r_m,suma_us,en_tabla (r = −1 sin piso); "q" la calla. β sale de la línea L.
//
// Salida en CSV para el reporte:
//   C,r_m,t1,t2,t3,t4,t5                          (calibración, µs)
//   M,t1..t5,r0_m,alfa_deg,en_tabla[,r_ref,a_ref,err_r_mm,err_a_deg]
//   G,iter,suma_us,cambio_a_us,cambio_b_us,rumbo_deg  (gradiente medido por los sensores)
//   L,r_sens_m,r_cam_m,err_r_mm,beta_sens_deg,beta_cam_deg,err_beta_deg,en_tabla  (comando l)
//   P,paso,accion,aqui_us,alla_us,mejora_us        ("ir a lo más claro/oscuro")
//   E,... / V,...                                   (movimientos con la cámara)
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include <pololu_zumo_2040_robot.h>
#include "alpha.h"
#include "claro.h"
#include "lp_can.h"
#include "reflectance.h"

_Static_assert(REFL_COUNT == ALPHA_SENSORS, "5 sensores en los dos módulos");

#define N_READS     32      // lecturas que se promedian en cada medición (~0.1 s)
#define R_SAME_M    0.005f  // dos calibraciones a menos de esto son el mismo radio
#define DEG         57.2957795f
// Meta del botón B: false = hacia lo claro (lo que pidió el profesor). Con la cámara, los
// sensores miden el gradiente y detectan la zona clara, y la cámara lo lleva a la esquina.
#define B_A_LO_OSCURO false
// Esquina blanca en coordenadas de la cámara (m), medida con "w" en el lab (30/11). Si se
// mueve el tapete o la cámara, volver a mandar "w" con el Zumo en la esquina y pegar aquí
// lo que imprime (NAN = sin apoyo de la cámara).
#define WHITE_X     0.592f
#define WHITE_Y     -1.209f
// Esquina oscura, el (1,1) del degradado: comando "k" con el Zumo en la esquina (30/11).
#define DARK_X      -0.390f
#define DARK_Y      -0.072f
#define SENSOR_AHEAD 0.055f  // m, del centro del marcador a la fila de sensores (regla, 30/11)
#define POSE_WAIT_MS 250    // espera un cuadro nuevo de la cámara (~8 por segundo)
#define POSE_MAX_MS 1500    // por el USB: si no llegó ninguno, espera hasta esto (huecos del WiFi)
#define LIVE_MS     200     // con "v": cada cuánto imprime la línea D (GUI en vivo)

// Tabla con la que arranca: calibración del laboratorio (30/11, 23:39) con el radio que da
// la cámara en la posición de los sensores (comando "c"), sobre la diagonal y apuntando a
// la esquina oscura. También se midió en r = 0.229 y 0.558 m, pero ahí el gris ya no
// crece (S5 baja entre 0.558 y 0.737; S1–S4 leen más oscuro en 0.229 que en 0.558), así
// que la zona útil es 0.74–1.52 m (ver logs/gris_30nov.txt). Para recalibrar: n, c ... y
// pegar "t".
static const alpha_cal_t CAL_DEFAULT = {
    .n = 4,
    .r = {0.737f, 0.968f, 1.216f, 1.519f},
    .t = {
        {85.41f, 105.68f, 139.27f, 398.97f},   // S1
        {60.39f, 67.40f, 99.45f, 328.76f},     // S2
        {43.41f, 46.94f, 72.66f, 240.33f},     // S3
        {58.08f, 66.35f, 93.28f, 350.77f},     // S4
        {72.09f, 93.35f, 124.11f, 381.32f},    // S5
    },
};

static alpha_cal_t cal;

// Errores de las mediciones con referencia (comando "s").
static struct {
    int n;
    float sum_r, sum_a, sq_r, sq_a, max_r, max_a;   // mm y grados, en valor absoluto
} st;

static bool can_ok;
static claro_corner_t corner = {WHITE_X, WHITE_Y};      // (0,0) del degradado
static claro_corner_t dark_corner = {DARK_X, DARK_Y};   // (1,1) del degradado

// Línea del serial armándose. La lee el lazo principal (comandos) y, mientras el Zumo se
// mueve, read_line desde camera_pose/claro_wait (ahí solo se atienden las líneas P).
static char line[48];
static int line_len;

// true cuando completa una línea (queda en line, sin el salto).
static bool read_line(void) {
    int ch;
    while ((ch = getchar_timeout_us(0)) >= 0) {
        if (ch == '\r' || ch == '\n') {
            if (line_len) { line[line_len] = '\0'; line_len = 0; return true; }
        } else if (line_len < (int)sizeof line - 1) {
            line[line_len++] = (char)ch;
        }
    }
    return false;
}

// Pose que manda la GUI por el USB ("P x y ang_deg", la misma cámara): no depende del CAN.
static struct { float x, y, th; uint32_t t_ms; bool ok; } usb_pose;

static bool parse_usb_pose(const char *l) {
    float x, y, a;
    if (l[0] != 'P' || sscanf(l + 1, "%f %f %f", &x, &y, &a) != 3) return false;
    usb_pose.x = x;
    usb_pose.y = y;
    usb_pose.th = a / DEG;
    usb_pose.t_ms = to_ms_since_boot(get_absolute_time());
    usb_pose.ok = true;
    return true;
}

// Mientras el Zumo está ocupado solo se atienden las poses de la GUI; lo demás se descarta.
static void poll_usb_pose(void) {
    while (read_line()) parse_usb_pose(line);
}

// Pose de la cámara: espera un cuadro nuevo (POSE_WAIT_MS; si la GUI manda poses por el USB y
// todavía no llega una nueva, hasta POSE_MAX_MS) y se queda con la última pose que llegó, por
// el USB (GUI) o por CAN (Pico). Antes vacía lo que el MCP2515 tenga guardado
// (puede ser viejo: solo guarda 2 mensajes).
static bool camera_pose(float *x, float *y, float *theta) {
    can_frame_t f;
    pose_t p;
    bool got = false;
    uint32_t t0 = to_ms_since_boot(get_absolute_time());
    while (can_ok && mcp2515_read_message(&f)) {}
    for (uint32_t dt = 0; dt < POSE_MAX_MS; dt = to_ms_since_boot(get_absolute_time()) - t0) {
        bool fresh = usb_pose.ok && usb_pose.t_ms - t0 <= dt;
        if (dt >= POSE_WAIT_MS && (fresh || !usb_pose.ok)) break;
        poll_usb_pose();
        sleep_ms(5);
    }
    while (can_ok && mcp2515_read_message(&f))
        if (lp_decode(&f, &p)) got = true;
    if (got) {
        *x = p.x;
        *y = p.y;
        *theta = p.theta;
        return true;
    }
    if (!usb_pose.ok || usb_pose.t_ms - t0 > POSE_MAX_MS) return false;   // sin pose nueva
    *x = usb_pose.x;
    *y = usb_pose.y;
    *theta = usb_pose.th;
    return true;
}

// Referencia de la cámara para el degradado, en la posición de S3 (SENSOR_AHEAD adelante
// del marcador: si no, al girar el Zumo los sensores se mueven y la cámara no lo ve):
// radio r (m) a la esquina blanca, α real
// (grados, misma convención que alpha.h) y, si se conoce la esquina oscura, coordenadas
// normalizadas u, v (esquina blanca = (0,0), oscura = (1,1); se supone el degradado
// cuadrado: los lados forman ±45° con la diagonal).
typedef struct {
    float r, a, u, v, side;   // side = lado del degradado (m)
    bool has_uv;
} gray_ref_t;

// Diferencia de ángulos con α ≡ α + 180°, en [−90°, 90°).
static float alpha_diff(float a, float b) {
    float d = fmodf(a - b + 90.0f, 180.0f);
    if (d < 0) d += 180.0f;
    return d - 90.0f;
}

static bool camera_ref(gray_ref_t *g) {
    float x, y, th;
    if (isnan(corner.x) || !camera_pose(&x, &y, &th)) return false;
    float dx = x + SENSOR_AHEAD * cosf(th) - corner.x, dy = y + SENSOR_AHEAD * sinf(th) - corner.y;
    g->r = sqrtf(dx * dx + dy * dy);
    g->a = alpha_diff((th - atan2f(dy, dx)) * DEG, 0.0f);
    g->has_uv = !isnan(dark_corner.x);
    if (g->has_uv) {
        float Dx = dark_corner.x - corner.x, Dy = dark_corner.y - corner.y;
        float side2 = 0.5f * (Dx * Dx + Dy * Dy);   // lado² del cuadrado
        // Ejes de los lados: la diagonal girada −45° y +45° (escalada por 1/√2).
        float ux = 0.5f * (Dx + Dy), uy = 0.5f * (Dy - Dx);
        float vx = 0.5f * (Dx - Dy), vy = 0.5f * (Dx + Dy);
        g->u = (dx * ux + dy * uy) / side2;
        g->v = (dx * vx + dy * vy) / side2;
        g->side = sqrtf(side2);
    }
    return true;
}

static void print_ref(const gray_ref_t *g) {
    printf("# camara: r=%.3f m, alfa=%.1f deg", g->r, g->a);
    if (g->has_uv) printf(" | normalizado: u=%.2f v=%.2f r=%.2f (oscura = 1.41)", g->u, g->v, g->r / g->side);
    printf("\n");
}

static bool measure(float t[REFL_COUNT]) {
    uint32_t to = refl_read_avg(t, N_READS);
    if (to) {
        printf("# sensores sin descarga (mascara 0x%02lX): ¿Zumo levantado?\n", (unsigned long)to);
        return false;
    }
    return true;
}

// La tabla debe crecer con r en cada sensor (alpha_radius la invierte por tramos).
static void cal_check(void) {
    for (int i = 0; i < ALPHA_SENSORS; i++)
        for (int k = 0; k + 1 < cal.n; k++)
            if (cal.t[i][k + 1] <= cal.t[i][k])
                printf("# AVISO: S%d no crece entre r=%.3f y r=%.3f (%.1f -> %.1f us)\n",
                       i + 1, cal.r[k], cal.r[k + 1], cal.t[i][k], cal.t[i][k + 1]);
}

// Guarda la lectura en el radio r, en orden; si ya había uno igual, lo reemplaza.
static void cal_add(float r) {
    float t[REFL_COUNT];
    if (r <= 0.0f) {                     // "c" sin número: el radio lo da la cámara
        gray_ref_t g;
        if (!camera_ref(&g)) { printf("# sin pose de la camara o sin esquina blanca (w): usa c R\n"); return; }
        print_ref(&g);
        if (fabsf(g.a) > 10.0f) printf("# AVISO: alfa = %.0f deg; para calibrar debe apuntar a la esquina oscura\n", g.a);
        r = g.r;
    }
    if (!measure(t)) return;
    int k = 0;
    while (k < cal.n && cal.r[k] < r - R_SAME_M) k++;
    if (k == cal.n || cal.r[k] > r + R_SAME_M) {
        if (cal.n == ALPHA_MAX_CAL) { printf("# tabla llena (%d radios)\n", ALPHA_MAX_CAL); return; }
        for (int j = cal.n; j > k; j--) {
            cal.r[j] = cal.r[j - 1];
            for (int i = 0; i < ALPHA_SENSORS; i++) cal.t[i][j] = cal.t[i][j - 1];
        }
        cal.n++;
    }
    cal.r[k] = r;
    for (int i = 0; i < ALPHA_SENSORS; i++) cal.t[i][k] = t[i];
    printf("C,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f\n", r, t[0], t[1], t[2], t[3], t[4]);
    printf("# %d radios en la tabla\n", cal.n);
    cal_check();
}

static void cal_print(void) {
    printf("static const alpha_cal_t CAL_DEFAULT = {\n    .n = %d,\n    .r = {", cal.n);
    for (int k = 0; k < cal.n; k++) printf("%s%.3ff", k ? ", " : "", cal.r[k]);
    printf("},\n    .t = {\n");
    for (int i = 0; i < ALPHA_SENSORS; i++) {
        printf("        {");
        for (int k = 0; k < cal.n; k++) printf("%s%.2ff", k ? ", " : "", cal.t[i][k]);
        printf("},   // S%d\n", i + 1);
    }
    printf("    },\n};\n");
}

static void run_measure(bool has_ref, float r_ref, float a_ref) {
    if (cal.n < 2) { printf("# primero calibra al menos 2 radios (c R)\n"); return; }
    gray_ref_t g;
    bool cam = !has_ref && camera_ref(&g);
    if (cam) {                           // sin referencia a mano: la da la cámara
        has_ref = true;
        r_ref = g.r;
        a_ref = g.a;
    }
    float t[REFL_COUNT];
    if (!measure(t)) return;
    float a, r0;
    bool in_range = alpha_estimate(&cal, t, &a, &r0);
    a *= DEG;
    printf("M,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.1f,%d", t[0], t[1], t[2], t[3], t[4], r0, a, in_range);
    if (has_ref) {
        float er = (r0 - r_ref) * 1000.0f, ea = alpha_diff(a, a_ref);
        printf(",%.3f,%.1f,%.0f,%.1f", r_ref, a_ref, er, ea);
        st.n++;
        st.sum_r += fabsf(er); st.sq_r += er * er; st.max_r = fmaxf(st.max_r, fabsf(er));
        st.sum_a += fabsf(ea); st.sq_a += ea * ea; st.max_a = fmaxf(st.max_a, fabsf(ea));
    }
    printf("\n# sensores: r0 = %.3f m, alfa = %.1f deg%s\n", r0, a,
           in_range ? "" : " (FUERA DE LA TABLA: no confiable)");
    if (cam) {
        print_ref(&g);
        if (g.has_uv) printf("# sensores normalizado: r=%.2f\n", r0 / g.side);
    }
}

static void print_stats(void) {
    if (!st.n) { printf("# sin mediciones con referencia (m R A)\n"); return; }
    printf("# %d mediciones | radio: prom |e| %.0f mm, RMS %.0f mm, max %.0f mm"
           " | alfa: prom |e| %.1f deg, RMS %.1f deg, max %.1f deg\n",
           st.n, st.sum_r / st.n, sqrtf(st.sq_r / st.n), st.max_r,
           st.sum_a / st.n, sqrtf(st.sq_a / st.n), st.max_a);
}

// p = imprime la pose; w / k = la guarda como esquina blanca (0,0) / oscura (1,1).
static void print_pose(char cmd) {
    float x, y, th;
    if (!camera_pose(&x, &y, &th)) {
        printf("# sin pose de la camara (%s)\n", can_ok ? "¿Pico y camara prendidas? ¿marcador visible?"
                                                         : "MCP2515 no responde: ¿switch en ON?");
        return;
    }
    printf("# pose: x=%.3f y=%.3f theta=%.1f deg\n", x, y, th * DEG);
    if (cmd == 'w' || cmd == 'k') {
        bool white = cmd == 'w';
        *(white ? &corner : &dark_corner) = (claro_corner_t){x, y};
        printf("# esquina %s guardada. Para no repetirlo, en main.c:\n"
               "#define %s_X     %.3ff\n#define %s_Y     %.3ff\n", white ? "blanca" : "oscura",
               white ? "WHITE" : "DARK", x, white ? "WHITE" : "DARK", y);
        return;
    }
    gray_ref_t g;
    if (camera_ref(&g)) print_ref(&g);
}

// Funciones del Zumo para claro.c.
static bool claro_read(float t_us[CLARO_SENSORS], int n) { return refl_read_avg(t_us, n) == 0; }
static uint32_t claro_now(void) { return to_ms_since_boot(get_absolute_time()); }
static void claro_wait(uint32_t ms) {
    poll_usb_pose();
    sleep_ms(ms);
}
static bool claro_stop(void) { return button_b_is_pressed(); }

static const claro_hw_t CLARO_HW = {
    .read = claro_read,
    .motors = motors_set_speeds,
    .now_ms = claro_now,
    .wait_ms = claro_wait,
    .stop_requested = claro_stop,
    .pose = camera_pose,
};

static void wait_release_b(void) {
    while (button_b_is_pressed()) sleep_ms(10);
    sleep_ms(50);
}

// Ir a lo más claro u oscuro: 1 s para quitar la mano, LED amarillo prendido mientras se mueve.
static void run_claro(bool dark) {
    printf("# arranca en 1 s (boton B = paro)\n");
    yellow_led(1);
    sleep_ms(1000);
    if (dark && isnan(corner.x)) printf("# sin esquina blanca (comando w): solo sensores\n");
    claro_run(&CLARO_HW, dark, isnan(corner.x) ? NULL : &corner);
    yellow_led(0);
    wait_release_b();
}

static float sum5(const float t[REFL_COUNT]) {
    float s = 0.0f;
    for (int i = 0; i < REFL_COUNT; i++) s += t[i];
    return s;
}

static bool live;   // "v" / "q": imprime o no la línea D cada LIVE_MS

// Línea D para la GUI en vivo: radio con la tabla (−1 = sin piso) y suma de los sensores.
static void print_live(void) {
    float t[REFL_COUNT], a, r0 = -1.0f;
    bool floor = refl_read_avg(t, N_READS) == 0;
    bool in_range = floor && alpha_estimate(&cal, t, &a, &r0);
    printf("D,%.3f,%.0f,%d\n", floor ? r0 : -1.0f, floor ? sum5(t) : 0.0f, in_range);
}

// Localización con el gris (comando "l"): el gris solo depende de la distancia a la
// esquina blanca, así que los sensores dan el radio r (tabla) y, con el gradiente, hacia
// dónde queda la esquina respecto al frente (β). Con r y β se sabe en qué arco está y hacia
// dónde mira respecto a la esquina; el punto exacto del arco no se puede saber con el gris
// (todo el arco se ve igual). La cámara da la referencia para comparar.
static void locate(void) {
    if (isnan(corner.x)) { printf("# sin esquina blanca (w)\n"); return; }
    float t[REFL_COUNT], a, r0, beta, x, y, th;
    if (!measure(t)) return;
    bool in_range = alpha_estimate(&cal, t, &a, &r0);
    if (!claro_gradient(&CLARO_HW, &beta)) return;
    if (!camera_pose(&x, &y, &th)) { printf("# no llega la pose de la camara\n"); return; }
    float sx = x + SENSOR_AHEAD * cosf(th), sy = y + SENSOR_AHEAD * sinf(th);
    float r_cam = hypotf(sx - corner.x, sy - corner.y);
    float b_cam = remainderf(atan2f(corner.y - sy, corner.x - sx) - th, 6.2831853f);
    float er = (r0 - r_cam) * 1000.0f, eb = remainderf(beta - b_cam, 6.2831853f) * DEG;
    printf("L,%.3f,%.3f,%.0f,%.1f,%.1f,%.1f,%d\n", r0, r_cam, er, beta * DEG, b_cam * DEG, eb, in_range);
    printf("# sensores: r = %.3f m, esquina blanca a %.0f deg del frente%s\n", r0, beta * DEG,
           in_range ? "" : " (r FUERA DE LA TABLA)");
    printf("# camara:   r = %.3f m, esquina blanca a %.0f deg del frente | error r %.0f mm, angulo %.0f deg\n",
           r_cam, b_cam * DEG, er, eb);
    if (!isnan(dark_corner.x)) {
        float side = hypotf(dark_corner.x - corner.x, dark_corner.y - corner.y) / sqrtf(2.0f);
        printf("# normalizado (lado = 1): r sensores %.2f, camara %.2f\n", r0 / side, r_cam / side);
    }
}

static void help(void) {
    printf("Comandos: n (nueva calibracion) | c [R] (calibrar en R m o con la camara, alfa 0) |\n"
           "          t (tabla) | m [R A] (medir; referencia R m y A deg o la camara) |\n"
           "          s (resumen) | x (borrar resumen) | g / o (ir a lo mas claro / oscuro) |\n"
           "          p (pose camara) | w / k (guardar esquina blanca (0,0) / oscura (1,1)) |\n"
           "          l (localizar con el gris: r y hacia donde queda la esquina blanca) |\n"
           "          v / q (lineas D en vivo para la GUI / callar).\n"
           "          Boton A = m, boton B = %s (y paro)\n", B_A_LO_OSCURO ? "o" : "g");
}

static void run_command(char *cmd) {
    float r = 0.0f, a = 0.0f;
    int k = sscanf(cmd + 1, "%f %f", &r, &a);
    switch (cmd[0]) {
    case 'n': cal.n = 0; memset(&st, 0, sizeof st); printf("# tabla y estadisticas borradas\n"); break;
    case 'c': cal_add(k >= 1 ? r : 0.0f); break;
    case 't': cal_print(); break;
    case 'm': run_measure(k == 2, r, a); break;
    case 's': print_stats(); break;
    case 'g': run_claro(false); break;
    case 'o': run_claro(true); break;
    case 'p': case 'w': case 'k': print_pose(cmd[0]); break;
    case 'l': locate(); break;
    case 'v': live = true; break;
    case 'q': live = false; break;
    case 'x': memset(&st, 0, sizeof st); printf("# estadisticas borradas\n"); break;
    default: help();
    }
}

int main(void) {
    stdio_init_all();
    refl_init();
    motors_init();   // después de refl_init: GP14/GP15 pasan de salida en bajo a PWM
    cal = CAL_DEFAULT;
    gpio_init(6);    // reloj de los LEDs RGB en bajo: GP3 (MOSI del MCP2515) es también sus datos
    gpio_put(6, 0);
    gpio_set_dir(6, GPIO_OUT);
    mcp2515_init(MCP2515_PINS_ZUMO);
    can_ok = mcp2515_start();
    // Espera al monitor serial a lo más 3 s: sin cable USB (solo pilas) también arranca.
    for (int i = 0; i < 60 && !stdio_usb_connected(); i++) sleep_ms(50);
    sleep_ms(500);
    printf("\n--- Zumo: radio y alfa con reflectancia (%d lecturas por medicion) ---\n", N_READS);
    printf("# CAN %s | esquina blanca: %s | esquina oscura: %s\n",
           can_ok ? "OK" : "SIN RESPUESTA (switch en ON?)",
           isnan(corner.x) ? "no guardada (comando w)" : "guardada",
           isnan(dark_corner.x) ? "no guardada (comando k)" : "guardada");
    cal_check();
    help();

    uint32_t last_live = 0;
    while (true) {
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (live && now - last_live >= LIVE_MS) {
            last_live = now;
            print_live();
        }
        if (read_line() && !parse_usb_pose(line)) run_command(line);
        if (button_a_is_pressed()) {
            while (button_a_is_pressed()) sleep_ms(10);
            yellow_led(1);
            run_measure(false, 0.0f, 0.0f);
            yellow_led(0);
        }
        if (button_b_is_pressed()) {
            wait_release_b();
            run_claro(B_A_LO_OSCURO);
        }
        sleep_ms(5);
    }
}
