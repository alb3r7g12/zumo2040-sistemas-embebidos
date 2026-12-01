# Second Delivery: vuelta a la pista con waypoints (TE2004B)

Reto: el Zumo 2040 da una vuelta completa a la pista en serpentina siguiendo 14 waypoints. Su pose (x, y, θ) viene de la cámara del techo: llega por WiFi a la Pico 2 W y de ahí por CAN al Zumo. También incluye un método para medir el ángulo α con los sensores de reflectancia (parte E).

| Carpeta | Qué es | Corre en |
|---|---|---|
| `PicoLPBridge/` | Firmware de la Pico 2 W: recibe la pose por WiFi (UDP) y la manda por CAN | Pico 2 W (en la PCB) |
| `ZumoPartA50cm/` | Parte A: avanzar 50 cm en y con la cámara, ya con la PCB | Zumo 2040 |
| `ZumoWaypointFollower/` | Firmware del Zumo: recibe la pose por CAN y sigue la ruta | Zumo 2040 |
| `common/` | Driver del MCP2515 que comparten la Pico 2 W y el Zumo (solo cambian los pines) | Pico 2 W y Zumo 2040 |
| `sim/` | Simulador del seguidor y prueba unitaria de `goto_wp.c`; compilan **el mismo** código del Zumo | PC |
| `gui/` | Función innovadora: GUI para mandar al Zumo a cualquiera de los 14 waypoints | PC (Python) |
| `dsp/` | Micrófono (Sistema 2 / módulo DSP): FIR multibanda, banco IIR, Goertzel y validación de tonos; banco de pruebas con AWGN + NoiseX-92. Ver `dsp/README.md` | Pico 2 W y PC |
| `analysis/` | Mapa de waypoints, gráfica de ruta deseada vs medida y análisis por tramo de los logs | PC (Python) |
| `ZumoGrayLevel/` | Radio y α con los sensores de reflectancia (pruebas de integración 1 y 2): calibración y medición desde el monitor serial; botón B = ir a la zona más clara | Zumo 2040 |
| `alpha/` | Método para r y α (`alpha.c`, el mismo que usa `ZumoGrayLevel/`) y su prueba unitaria (`make test`) | PC y Zumo 2040 |
| `claro/` | Ir a la zona más clara del degradado (`claro.c`, botón B de `ZumoGrayLevel/`) y su prueba en PC (`make test`) | PC y Zumo 2040 |
| `docs/diagramas.md` | Diagramas de contexto, despliegue y actividades; requisitos; justificación de waypoints | — |

## Prueba desde cero (con la PCB)

### Conexiones físicas
- **Conector VSW** de la PCB: pin 1 (cuadrado) a VSW del Zumo, pin 2 a GND. Es la única tierra común y la única alimentación de la PCB: la Pico (VSYS) y los dos TJA1050 (sockets VCC_CAN1/2) salen de VSW pasando por dos 1N4001 (~4.4 V con pilas). **El switch del Zumo debe estar en ON.**
- **Tira de 5 pines al Zumo:** 1 CS→GP1, 2 MISO→GP0, 3 MOSI→GP3, 4 SCK→GP2, 5 INT→GP28.
- **Módulo RASP:** pad cuadrado = VCC. **Módulo ZUMO:** pad cuadrado = INT; va en la misma orientación que el RASP. Cable de 5 V del transceptor a VCC_CAN1 (RASP) y VCC_CAN2 (ZUMO).
- **Bus CAN:** H con H y L con L. Las borneras HL_CAN1 y HL_CAN2 tienen el orden **invertido**: guiarse por la serigrafía. Jumper J1 (120 Ω) en **los dos** módulos; entre H y L, sin energía, debe medir ≈ 60 Ω.
- La PCB lleva el arreglo del bus SPI compartido (4 cortes y un puente de GP18 al pin 6 del módulo RASP). Ver `../pcb_agustin/cortes_pcb.png`.

### Orden de carga (una placa por USB a la vez)
1. **Pico 2 W:** abrir `PicoLPBridge/` en el IDE. Si no existe `wifi_config.h`, copiar `wifi_config.example.h` con ese nombre y poner la red del laboratorio. Compilar y cargar con *Run*. Si la Pico tiene MicroPython, entrar a BOOTSEL (mantener BOOTSEL al conectar el USB).
   - LED parpadeando rápido = conectando al WiFi; fijo = conectado; parpadea con cada pose = el Zumo la confirmó por CAN; apagado = llegan poses pero nadie da ACK.
   - En el monitor serial imprime cada 2 s cuántas poses llegaron por UDP y cuántas salieron por CAN.
2. **Zumo, parte A:** abrir `ZumoPartA50cm/`, compilar y cargar (si tiene MicroPython: mantener B y presionar Reset). Con la cámara viendo el marcador debe imprimir `pose: x=… y=…`. Colocar en el waypoint inicial mirando hacia +y, presionar A: avanza 500 mm y se detiene. Medir con cinta y grabar el video.
3. **Zumo, vuelta completa:** cargar `ZumoWaypointFollower/` y seguir la sección *En el Zumo* de abajo (primero calibración con B, luego vueltas con A).

Si el Zumo imprime `MCP2515 no responde`, revisar el switch en ON (sin él la PCB no tiene energía) y la tira de 5 pines. Si se detiene con `ALTO: sin pose`, la línea `# CAN: EFLG=… TEC=… REC=…` dice si falló el bus (TEC/REC altos, EFLG ≠ 0) o la cámara (todo en 0).

## Función innovadora: ir a un waypoint desde la GUI

En la PC se elige en un mapa a cuál de los 14 waypoints debe ir el Zumo, y con un **tono del micrófono** se elige el sentido. El Zumo siempre va **siguiendo la pista** (nunca cruza carriles), con el mismo `follower.c` de la vuelta, pero ahora en cualquiera de los dos sentidos:

1. Clic en un punto: el Zumo se detiene (si iba a otro lado), calcula cuánto mide la ruta en cada sentido, manda `WP_STATUS` 6 y **espera quieto** el tono. La GUI dibuja las dos rutas con su largo.
2. Tono 1 (1250 Hz, botón **ADELANTE**) = sentido de la vuelta, hacia los picos de la "M" como siempre. Tono 2 (1750 Hz, botón **ATRÁS**) = sentido contrario.
3. Si ya mira hacia ese sentido, arranca. Si no, **gira 180° sobre su eje** con la cámara (`WP_STATUS` 7) y luego sigue la pista al revés. Por ejemplo, de P14 a P12: adelante son 5.76 m (12 tramos); atrás, 0.74 m (P14 → P13 → P12) más el giro.

```
GUI (PC) --UDP 5002 "GOTO n"/"STOP"--> Pico 2 W --CAN 0x110 WP_GOTO--> Zumo
micrófono --> Pico 2 W (tarea audio) ----------- --CAN 0x112 WP_TONE--> Zumo
GUI (PC) <--UDP "ESTADO e n s f r"--- Pico 2 W <--CAN 0x111 WP_STATUS-- Zumo
GUI (PC) <--UDP "TONO t"------------- Pico 2 W
```

| ID | Nombre | Emisor → Receptor | DLC | Contenido |
|---|---|---|---|---|
| 0x110 | WP_GOTO | Pico 2 W → Zumo | 1 | byte 0: destino 1–14, 0 = alto |
| 0x111 | WP_STATUS | Zumo → Pico 2 W | 7 | byte 0: estado (0 en espera, 1 en camino, 2 llegó, 3 rechazado: sin pose o a más de 10 cm de la pista, 4 detenido: alto, botón B o sin pose, 5 obstáculo al frente, 6 esperando el tono, 7 girando 180°) · byte 1: destino 1–14 · byte 2: sentido (0 adelante, 1 atrás; en el estado 6, hacia dónde mira) · bytes 3–4: largo de la ruta adelante [cm] · bytes 5–6: largo atrás [cm] (uint16, big-endian) |
| 0x112 | WP_TONE | Pico 2 W → Zumo | 1 | byte 0: tono confirmado, 1 = 1250 Hz (adelante), 2 = 1750 Hz (atrás) |

- `ZumoWaypointFollower/goto_wp.c` (C portable): `goto_plan` ubica al Zumo en su tramo, ve hacia dónde mira y mide las dos rutas; `goto_build` arma los tramos en el sentido elegido (`follower_init(..., step = ±1)`: en reversa el rumbo de cada waypoint se voltea 180° y salen las mismas rectas y arcos recorridos al revés); `pivot_update` controla el giro sobre su eje (velocidad fija de 0.25 m/s por oruga, compensando el retardo de la cámara con la velocidad de giro medida; termina a menos de 10°).
- Un tono sin destino pendiente se ignora (el serial dice `tono ignorado`). Mientras espera el tono, **Alto**, otro clic o el botón B lo cancelan.
- Multinúcleo (FreeRTOS): en el Zumo la tarea `can` (núcleo 1) recibe el WP_GOTO y el WP_TONE y los pasa a la tarea `control` (núcleo 0) por dos colas; el WP_STATUS va de `control` a `can` por otra cola y lo envía `can` (dueña del MCP2515). El reporte de tiempos de cada recorrido agrega `ruta_plan` y `giro`. En la Pico, el callback UDP (tarea `tcpip_thread`, núcleo 0) encola el comando; la tarea `can` (núcleo 1) lo manda por CAN, lee el WP_STATUS y devuelve el texto por una cola para que la tarea `net` (núcleo 0) lo mande por UDP.
- `ZumoWaypointFollower/main.c`, `on_arrival()`: **lo que hace al llegar está pendiente de definir**; por ahora imprime `# LLEGO a Pn` y parpadea el LED amarillo.
- Un `GOTO` nuevo o `STOP` interrumpe cualquier recorrido, también la vuelta del botón A. Con un `GOTO` nuevo vuelve a planear desde donde quedó.

### Uso
1. PC conectada al WiFi del laboratorio (Python 3 con tkinter; no requiere instalar nada más).
2. Ver la IP de la Pico 2 W en su monitor serial (`Conectado, IP: …`).
3. `python gui/elegir_waypoint.py --pico <IP de la Pico>` (sin `--pico` manda broadcast). Clic en un punto y luego **ADELANTE** o **ATRÁS** (tocan el tono por la bocina de la laptop, con o sin ruido) = ir; **Alto** = detener. La GUI también se suscribe a la cámara y dibuja al Zumo en vivo con el rastro del recorrido; el destino parpadea mientras va, y un panel muestra la velocidad medida con la cámara, el tiempo del recorrido y los cm que faltan siguiendo la pista. Mientras espera el tono, el mapa dibuja la ruta adelante (naranja) y atrás (morado) con su largo; en camino, solo la elegida. Si el Zumo frena por un obstáculo, aparece un aviso rojo.
4. Prueba unitaria en la PC: `cd sim && make test` (10 casos con PASS/FAIL: planes y rutas en los dos sentidos desde los 14 tramos, 24 giros de 180° con giro real de 0.3 a 1.0 veces lo mandado, 84 trayectos en lazo cerrado que deben detenerse a menos de 40 mm del destino y el caso completo de P14 a P12 hacia atrás).
5. Vuelta completa al revés en el simulador "como en pista": `REVERSA=1 LAT=0.16 ./sim_follower 0.15 0.10 9.5 0.12`. Con 3 semillas de ruido: máx 26–36 mm y RMS 5.7–8.4 mm, contra 11–19 mm y 4.1–5.2 mm en el sentido normal (los peores puntos son los arcos P2 → P1 y P10 → P9). Dentro de lo medido en pista en el sentido normal (vuelta 10: máx 32 mm, RMS 10.6 mm), pero hay que confirmarlo en el laboratorio.

## Micrófono: tonos de comando (`dsp/`)

La Pico 2 W escucha el micrófono de la PCB (GP26). Un tono confirmado va al Zumo como `WP_TONE` (0x112) y elige el sentido del recorrido a un waypoint: 1250 Hz = adelante, 1750 Hz = atrás (ver la sección anterior). Los tres canales (sin filtro, FIR multibanda y banco IIR) corren a la vez en la tarea `audio` del núcleo 1 para compararlos; el FIR es el que manda por omisión (teclas `0`/`1`/`2` del monitor serial). Memoria de cálculo, pruebas (`cd dsp && make test`), curva de estrés y guía de laboratorio en `dsp/README.md`.

## Obstáculos al frente (`obstacle.c`)

Durante un recorrido (vuelta con A o GOTO de la GUI), si el sensor de proximidad IR del frente ve algo a ~10–15 cm, el Zumo frena, prende los LEDs RGB del frente (D y F) en ámbar como intermitentes y pita con el buzzer; manda `WP_STATUS` 5 y la GUI lo muestra. Cuando el obstáculo se quita (500 ms sin verlo) sigue la ruta con la siguiente pose de la cámara. No lo rodea.

- **Cómo mide:** los LEDs IR del frente se prenden con 6 brillos (pulsos de 56 kHz) y se cuenta con cuántos el TSSP770 del frente ve el reflejo: nivel 0 = nada, 6 = muy cerca. Frena con 2 lecturas seguidas (cada 50 ms) en `OBST_STOP_LEVEL` o más.
- **Tarea `obstacle` (núcleo 1):** mide el sensor y maneja intermitentes y buzzer. Los LEDs RGB comparten SPI0 y GP3 con el MCP2515, así que se turna el SPI con la tarea `can` mediante un mutex y, tras cada escritura a los LEDs, repone la configuración del SPI del CAN. La tarea `control` solo lee la bandera de obstáculo y decide frenar.
- **Calibrar (`OBST_STOP_LEVEL` en `obstacle.h`, ahora 6: con 5 frenaba demasiado lejos en la prueba del 26/11):** con el Zumo en reposo el serial imprime `frente: nivel N de 6` cada vez que cambia. Poner un objeto a 12 cm y usar ese N.

## Radio y α con reflectancia (`ZumoGrayLevel/`)

Pruebas de integración 1 (radio) y 2 (α) de la entrega final. En el degradado del tapete el gris solo depende de la distancia r a la esquina blanca. El Zumo lee los 5 sensores, convierte cada tiempo a un radio con la tabla de calibración t_i(r) de ese sensor y ajusta la recta r_i vs s_i: la ordenada es r0 (radio de **S3**, el sensor del centro) y la pendiente es sin α. El método y su prueba están en `alpha/` (`make test`: 6 casos con PASS/FAIL); el firmware compila **el mismo** `alpha.c`.

- **α** = ángulo entre la fila de sensores y la tangente al arco. 0° = el Zumo apunta hacia la esquina negra (o hacia la blanca: la fila no tiene frente, así que α ≡ α + 180°). **Positivo = girado a la izquierda** (antihorario visto desde arriba): el lado de S5 queda más lejos de la esquina blanca. Rango ±90°.
- **Lectura más fina que Stage1:** el tiempo de descarga se mide con el SysTick a la frecuencia del CPU (no con el timer de 1 µs) y cada medición es el promedio recortado de 32 lecturas (~0.1 s). Hacía falta: entre r = 0.07 y 1.00 m, S3 solo cambia de 39 a 49 µs (~1 µs cada 9 cm), así que con 1 µs de resolución el radio salía a ±9 cm y α a decenas de grados (en Stage1, cuatro puntos con α = 0 en r = 1 m daban 32°, 90°, −48° y 24°).
- **Dónde funciona bien:** en la simulación (`alpha/make test`), con ruido de 1.5 µs y la tabla de 3 radios de Stage1, α sale con sesgo ≤ 2° y desviación ≤ 10° a partir de r ≈ 1.3 m; antes de 1.0 m la desviación pasa de 30°, porque ahí el gris casi no cambia. Con la tabla real de más radios y la lectura fina debería mejorar; eso es lo que mide la prueba.
- Es un firmware aparte: después hay que volver a cargar `ZumoWaypointFollower/`. Los motores solo se usan en "ir a lo más claro" (abajo).

### Guía de laboratorio

Mismas condiciones en la calibración y en la prueba: pilas puestas, switch en ON, misma luz. Marcar en el chasis dónde queda **S3** (centro de la fila de sensores, al frente por abajo): todos los radios se miden con cinta desde la esquina blanca hasta ese punto. Guardar todo el serial en `logs/gris_<fecha>.txt` (las líneas `C,` y `M,` son el CSV para el reporte).

1. Cargar `ZumoGrayLevel/` y abrir el monitor serial. Los comandos se escriben y se mandan con **Send**.
2. **Calibración (α = 0):** `n` y luego, sobre la diagonal (de la esquina blanca a la negra), con el Zumo apuntando hacia la esquina negra, `c 0.30`, `c 0.50`, … `c 1.90` (cada 0.2 m; hasta 12 radios). Si sale `AVISO: Si no crece`, repetir ese radio. Al final `t` imprime la tabla en C: pegarla en `CAL_DEFAULT` de `main.c` (y subirla al repo) para no repetir la calibración.
3. **Prueba 1, radio:** fuera de la diagonal (el gris es radial: la dirección no importa) y en radios que no se calibraron, por ejemplo 0.6, 1.0, 1.4, 1.6 y 1.8 m, con α = 0: `m 1.40 0` (3 veces por punto, levantando y recolocando el Zumo). `s` imprime el error promedio, RMS y máximo del radio.
4. **Prueba 2, α:** en r = 1.4 y 1.7 m, con α = −60, −30, 0, 30 y 60° (transportador sobre la línea radial que pasa por S3): `x` (borra el resumen de la prueba 1) y luego `m 1.70 30`, etc. Al final, `s`.
5. Botón **A** = medir sin referencia (útil sin teclado; el LED amarillo prende mientras lee).

Criterio propuesto (ajustar con los datos reales antes de reportarlo): radio con |error| ≤ 50 mm y α con |error| ≤ 10° para r ≥ 1.3 m.

## Ir a la zona más clara (`claro/`, botón B de `ZumoGrayLevel/`)

Pedido del profesor (30/11): poner el Zumo en cualquier punto del degradado, apretar un botón y que llegue solo a la zona más clara usando los sensores de reflectancia. Está en el mismo firmware `ZumoGrayLevel/`: **botón B** (o el comando `g`) arranca y, en marcha, **B otra vez = paro**. El método está en `claro/claro.c` y su prueba en PC en `claro/` (`make test`: 8 casos con un Zumo y el degradado del 30/11 simulados).

**Método: "corre y voltea"** (como la quimiotaxis de una bacteria). Solo compara el gris de dos lugares separados ~13 cm, siempre leyendo **quieto** (32 lecturas, suma de los 5 sensores). No usa la tabla de calibración ni α, ni necesita saber cuánto gira el Zumo:

1. Mide aquí y avanza un tramo de 1 s (~13 cm).
2. Si allá está más claro (al menos 15 µs, para que los brillos no lo engañen), se queda y sigue en esa dirección.
3. Si no, regresa el tramo, gira ~70° (500 ms) y prueba otra dirección.
4. Si en 6 intentos seguidos (más de una vuelta) ninguna dirección aclara, llegó.

Historia (lab 30/11): la primera versión barría girando sobre su eje y buscaba hacia dónde leían más claro los sensores (están ~4 cm adelante del centro de giro). En el Zumo real la suma brincaba ±100 µs mientras giraba (el chasis se mece con las orugas) y esa diferencia es mayor que la del gris en un círculo de 8 cm, así que se perdía; leyendo quieto por pulsos tampoco funcionó. Comparar lugares a 13 cm da diferencias 3–4 veces mayores.

**Hacia lo oscuro (botón B por defecto, `B_A_LO_OSCURO` en `ZumoGrayLevel/main.c`; por serial `o` = oscuro y `g` = claro).** En el lab (30/11) hacia lo claro se quedaba a medio camino: abajo de ~0.9 m el gris casi no cambia (en la calibración, la suma de los 5 sensores sube ~15 µs entre 0.5 y 0.7 m contra ~430 µs entre 1.1 y 1.3 m), así que las diferencias quedan del tamaño del ruido y de los brillos. Hacia lo oscuro el gris cambia cada vez más, así que la señal crece conforme avanza.

En la simulación (`claro/make test`, con el meneo al moverse) llega de r = 1.25 m a 0.43–0.66 m en 29–54 s hacia lo claro, y de 0.9–1.1 m hasta la zona negra (1.45 m en el modelo) en ~30 s hacia lo oscuro, sin importar hacia dónde mire al inicio, aunque gire más lento o distinto a cada lado. Salida serial: `P,paso,accion,aqui_us,alla_us,mejora_us` por tramo (A = avanzó y se aclaró, R = regresa y gira).

**Hacia lo claro con la cámara (botón B, versión final del 30/11).** Con la calibración hecha con la cámara se vio que abajo de ~0.75 m el gris ya no cambia para los sensores (y ni siquiera va en orden), así que ahí ningún método solo con sensores puede seguir. Reparto (fusión de sensores):

1. **Los sensores deciden la dirección:** en cada punto prueba dos rumbos a 90° (avanza ~10 cm, mide y regresa). El cambio de la suma de los 5 sensores en cada rumbo es una componente del gradiente del gris; gira hacia donde baja más rápido (la cámara solo da el rumbo para girar exacto). Salida: `G,iter,suma_us,cambio_a_us,cambio_b_us,rumbo_deg`.
2. Avanza tramos de ~13 cm mientras aclare; si deja de aclarar, vuelve a medir el gradiente.
3. **Los sensores deciden cuándo llegó a la zona clara:** suma < 335 µs (≈0.8 m en la tabla del 30/11).
4. Ahí la cámara lo lleva a la esquina blanca (0,0): `V,...`.

En la simulación con la calibración real llega a ≤ 3 cm de la esquina blanca desde 1.0–1.4 m en 25–35 s (4 casos, 5 semillas). Sin cámara usa "corre y voltea" y se queda en el borde de la zona clara.

**Apoyo de la cámara (hacia lo oscuro, desde la esquina clara).** A menos de ~0.7 m de la esquina blanca el gris es plano y los sensores no tienen de dónde agarrarse (en el lab, desde ahí se paseaba hasta salirse del tapete, aun con tramos de 26 y 40 cm). Por eso `ZumoGrayLevel` recibe la pose LP_POSE (0x100) de la Pico 2 W por CAN, como `ZumoWaypointFollower`. Si al apretar B está a menos de 0.7 m de la esquina blanca, primero se orienta de espaldas a la esquina (pulsos de giro con el ángulo de la cámara) y avanza en recta por tramos de ~8 cm hasta salir de esa zona; de ahí en adelante deciden los sensores. Al terminar, si hay pose, **regresa con la cámara al punto donde midió lo más oscuro** (en la primera prueba con cámara llegó a 1186 µs en la orilla oscura, se pasó del tapete y, entre regresos y giros, terminó en 660 µs). Sin pose, o sin esquina guardada, funciona solo con sensores. Salida serial: `E,...` (alejarse de la esquina) y `V,...` (volver a lo mejor), con `mov,x,y,theta_deg,dist_m,error_rumbo_deg`.

- **Esquina blanca:** poner el Zumo en la esquina blanca y mandar `w`; imprime `#define WHITE_X`/`WHITE_Y` para pegarlos en `ZumoGrayLevel/main.c` y no repetirlo. `p` imprime la pose.
- Hace falta la Pico 2 W con `PicoLPBridge` y la cámara del lab, igual que en la vuelta.

**En vivo en la PC (`gui/gris_en_vivo.py`).** La GUI se conecta al **USB del Zumo** (el mismo del monitor serial, que debe estar cerrado; hace falta `pip install pyserial`) y a la cámara. Le manda `v` al Zumo, que imprime cada 200 ms `D,r_m,suma_us,en_tabla` con el radio de la tabla (`q` lo calla), y el botón **Medir ángulo** manda `l` y toma β de la línea `L`. La GUI también le pasa al Zumo la pose de la cámara por el USB (`P x y ang_deg`), así que para medir β no hace falta la pose por CAN. `python gui/gris_en_vivo.py --puerto COM6` dibuja el degradado (blanca = (0,0), oscura = (1,1)) y al Zumo según la cámara; **solo cuando la cámara lo ve dentro del degradado** dibuja en morado el arco de radio r que dicen los sensores y, si ya se midió β, el punto que sale de juntar r, β y el rumbo de la cámara, con sus errores contra la cámara. (Primero se intentó mandarlo por CAN y la Pico, pero en el lab el reenvío UDP Pico → laptop fallaba; por USB no depende de eso.)

**Localizar con el gris (comando `l`).** El degradado es radial: el gris solo depende de la distancia r a la esquina blanca. Por eso los sensores dan dos cosas: **r** (de la tabla de calibración, con `alpha_estimate`) y **β**, hacia dónde queda la esquina blanca respecto al frente del Zumo (0 = enfrente, positivo = a la izquierda), con el gradiente medido en cuatro rumbos a 90° (en cada uno avanza ~10 cm y regresa; diferencia centrada adelante − atrás en cada eje, que cancela la curvatura del degradado) y vuelve a su rumbo. En `make test` de `claro/` hay 4 casos de β (error < 15°; sale entre −10° y +10° con varias semillas). Con r y β se sabe en qué arco está y cómo está orientado respecto a la esquina, pero no en qué punto del arco: todo el arco se ve igual. Para x, y y θ absolutos hace falta la cámara (o saber de antemano sobre qué recta está). `l` imprime la comparación contra la cámara: `L,r_sens_m,r_cam_m,err_r_mm,beta_sens_deg,beta_cam_deg,err_beta_deg,en_tabla`. Prueba en el lab (30/11, 5 puntos en distintos rumbos, `logs/gris_30nov.txt`): entre 0.85 y 1.34 m, radio RMS 45 mm (máx 78) y β RMS 23° (máx 36°), contra α RMS 43° con el método de `alpha.c`; en 0.71 m (fuera de la tabla) el radio salió bien de suerte, pero β falló por 36°. Abajo de ~0.75 m el gris es plano y ni r ni β salen confiables.

Limitaciones: el logo blanco de la esquina oscura y la orilla blanca del tapete también son "más claros"; arrancar a más de ~15 cm de ellos. Los tiempos de avance y de giro son constantes de `claro.c` (`STEP_MS`, `TURN_MS`, `IMPROVE_MIN`, `PIVOT_COUNTS`, `FWD_COUNTS`).

## Cómo funciona el seguidor (`follower.c`)

1. **La ruta se arma a partir de los waypoints.** Entre dos waypoints con el mismo rumbo hay una recta. Entre dos con rumbo distinto hay un arco: su centro y su radio se calculan con los dos puntos medidos, y el sentido de giro con un producto cruz. Así se obtienen 7 rectas, 5 arcos de 180° y 2 de 90°, todos de R ≈ 7 cm.
2. **En cada pose nueva:**
   - se compensa el retardo de la cámara;
   - se proyecta la pose sobre el tramo actual (avance t y error lateral e_y);
   - si t ≥ 1, se pasa al siguiente tramo, en orden y sin saltarse waypoints.
3. **Giro:** ω = v/R (solo en arcos) + k_θ·(rumbo ref − θ), donde el rumbo de referencia es la tangente − atan(k_e·e_y). k_e se ajusta con la velocidad para mantener el amortiguamiento ζ constante. Si fuera fija, el Zumo serpentea al acelerar.
4. **Velocidad:** `v_recta` en las rectas, con frenado para llegar a `v_arco` justo al entrar a cada vuelta.
5. **Entre poses** (`follower_tick`, cada 20 ms): la pose se estima integrando (v, ω) y el control se recalcula. Por el WiFi, en ~40 % de la vuelta pasan más de 250 ms sin pose; antes el Zumo seguía a ciegas con el último comando.
6. **Ganancias medidas con la cámara:** el Zumo no hace lo que se le manda. En las vueltas del 17/11 avanzaba ~1.3 veces la v mandada en rectas y giraba solo ~0.3 veces la ω mandada en los arcos, por eso se abría 15–25 mm hacia afuera en **todos** los arcos. Se compara lo que avanzó y giró (cámara) contra lo que se mandó a las orugas (desplazado por el retardo) y se ajustan g_v y g_ω con un cociente de sumas con olvido. Los intervalos entre poses se juntan hasta tener ~1 cm o ~0.1 rad mandados, porque las poses llegan en grupos y un intervalo suelto no cuadra con su comando. g_ω solo se ajusta en los arcos y no baja de 0.25. La diferencia entre orugas se limita a 0.4 m/s (`diff_max`): con las orugas en ±0.6 m/s, en la vuelta 6 del 25/11 el Zumo pivoteaba en zigzag en los arcos. El comando a las orugas es v/g_v y ω/g_ω. Al terminar la vuelta se imprimen los valores medidos. `ADAPT_GAINS` en `main.c` lo apaga.
7. Se detiene al cerrar la vuelta en P14. Si pasan 800 ms sin pose se pausa, y si pasan 3 s termina.

## Reparto entre núcleos (FreeRTOS SMP)

Las dos placas corren **FreeRTOS SMP** (un solo kernel para los dos núcleos; submódulo `FreeRTOS-Kernel/` en la raíz del repo, configuración común en `common/FreeRTOSConfig.h`). Cada tarea está fija a un núcleo con `xTaskCreateAffinitySet`, cada recurso tiene una sola tarea dueña y las tareas se comunican con colas de FreeRTOS (`xQueueSend` / `xQueueReceive` sin espera para quien envía). Las tareas que esperan datos duermen (cola, notificación desde la interrupción INT del MCP2515 o `xTaskDelayUntil`) en vez de revisar en un ciclo, así el tiempo libre de cada núcleo queda en su tarea IDLE y se puede medir.

| Placa | Núcleo 0 | Núcleo 1 | Sincronización |
|---|---|---|---|
| Zumo 2040 (`ZumoWaypointFollower/`) | `control` (prio 5): lazo de control (`follower.c`), motores, botones, calibración, pausa/paro por pérdida de pose | `obstacle` (prio 4, cada 10 ms): sensor del frente cada 50 ms, intermitentes y buzzer · `can` (prio 3): MCP2515, despierta con la interrupción de INT/GP28 (que anota la hora de llegada de cada pose) · `log` (prio 1): toda la salida serial | Colas `can`→`control` (poses, WP_GOTO, WP_TONE), `control`→`can` (WP_STATUS) y `control`→`log` (muestras `L,...` y texto); **mutex** de SPI0 entre `can` y `obstacle` (LEDs RGB); notificaciones de tarea desde la interrupción |
| Pico 2 W (`PicoLPBridge/`) | Tareas del SDK: chip WiFi (`async_context`) y lwIP (`tcpip_thread`, donde se parsea el JSON) · `net` (prio 3): conexión, suscripción y respuestas a la GUI · `monitor` (prio 1, cada 10 ms): LED, watchdog, teclas, ventanas del micrófono y volcados de FFT, resumen cada 2 s y tiempos cada 10 s | `audio` (prio 5): FIR, IIR y Goertzel sobre cada bloque de 16 ms del ADC; despierta con la interrupción del DMA · `can` (prio 4): envío por CAN con su espera de ACK e impresión de cada pose; despierta con una notificación (pose, WP_GOTO o tono) o con INT/GP20 (WP_STATUS) | Colas DMA→`audio` (bloques), `audio`→`monitor` (ventanas), `tcpip_thread`→`can` (poses, WP_GOTO de la GUI), `audio`→`can` (tonos para WP_TONE) y `can`/`audio`→`net` (texto para la GUI); semáforo `audio`→`monitor` para los volcados; lwIP fuera de su tarea solo entre `cyw43_arch_lwip_begin()`/`end()` |

### Tiempos de ejecución y eficiencia (`common/rtos_stats.c`)

FreeRTOS cuenta, con el timer de 1 µs, cuánto ocupó cada tarea su núcleo (`configGENERATE_RUN_TIME_STATS`). Además cada trabajo importante mide cuánto tarda cada pasada y cada cuánto se ejecuta (`exec_begin`/`exec_end`). El **Zumo** lo imprime al terminar o detener un recorrido (cubre solo ese recorrido); la **Pico 2 W**, cada 10 s. Formato CSV para pegarlo en el reporte:

```
T,tarea,nucleo,prioridad,cpu_%,pila_libre_palabras    % de un núcleo que usó cada tarea (IDLE = lo que sobra)
C,nucleo_N,uso_%,…                                    suma de las tareas fijas a ese núcleo
E,trabajo,n,prom_us,max_us,periodo_prom_us,periodo_max_us
```

Trabajos medidos (`E,...`): Pico 2 W `dsp_sin_filtro`, `dsp_fir` y `dsp_iir` (un bloque de 256 muestras de cada canal; entre 256 = µs por muestra). Zumo `control_pose` (seguidor con cada pose nueva), `control_tick` (seguidor entre poses), `can` (cada vez que despierta la tarea), `obstaculo` (lectura del sensor, ~7 ms) y `log` (un `printf`); Pico 2 W `udp_json` (copiar y parsear un paquete de la cámara) y `can_pose` (mandar una pose por CAN con su ACK e imprimirla). Con eso se puede comparar contra la versión anterior (`multicore_launch_core1`): ya no hay ciclos de espera activa, así que el uso de cada núcleo es solo el trabajo real.

Detalles:
- **Zumo:** un `printf` por USB o una espera del SPI no pueden retrasar el comando a los motores: están en otro núcleo. `obstacle` tiene la prioridad más alta del núcleo 1 para que ninguna otra tarea alargue los pulsos IR de su medición. El programa corre desde RAM (`copy_to_ram`): leer el botón B desconecta un instante la flash (comparte pin con su CS) y el otro núcleo no puede estar ejecutando desde ella en ese momento.
- **Zumo:** al terminar o detener una vuelta imprime, además de los tiempos, `# nucleo 0: … actualizaciones, edad de la pose al usarla prom … ms / max … ms` y `# colas: … poses reemplazadas …, … mensajes de log perdidos`.
- **Pico 2 W:** el WiFi y lwIP corren en tareas del SDK que se fijan al núcleo 0. El watchdog (3 s) se activa cuando el chip WiFi ya arrancó y solo se alimenta si `can` y `net` siguen despertando, así que se reinicia si se cuelga cualquiera de los dos núcleos.
- Las esperas cortas de un código que ya existía (`sleep_us` de los pulsos IR, 1 ms del MCP2515) siguen siendo activas; `sleep_ms` de 2 ms o más cede el núcleo (`configSUPPORT_PICO_TIME_INTEROP`).
- **MCP2515:** lectura y escritura de cada mensaje en una sola transacción SPI (`READ RX BUFFER` / `LOAD TX BUFFER`) y rollover de RXB0 a RXB1, para no perder poses cuando llegan en ráfaga.

## Uso

### Simulador (PC)
```bash
cd sim && make
./sim_follower 0.15 0.10 > vuelta.csv   # v_recta v_arco (cámara 9.5 Hz / 120 ms)
./sim_follower 0.15 0.10 8 0.2          # v_recta v_arco Hz_cámara retardo_s
K_TH=5 ZETA=0.7 ./sim_follower 0.15 0.10            # probar otras ganancias
ADAPT=0 TICK=0 LAT=0.12 ./sim_follower 0.08 0.06    # como el firmware del 17/11
IDEAL=1 ./sim_follower 0.15 0.10                    # planta ideal (modelo anterior)
PARES=1 HOLD=0.02 DZ=0.12 WB_REAL=0.17 GAIN=1.0 ./sim_follower 0.12 0.08   # como la prueba del 25/11
```

### Gráficas (PC, con `uv`)
```bash
uv run analysis/plot_route.py                  # mapa de waypoints numerados
uv run analysis/plot_route.py sim/vuelta.csv   # ruta deseada vs simulada
uv run analysis/plot_route.py log_vuelta1.txt  # ruta deseada vs real (log serial del Zumo)
uv run analysis/analizar_vueltas.py logs/vuelta4.txt   # error, huecos y real/mandado por tramo
```

### En el Zumo
1. Abrir `ZumoWaypointFollower/` solo en el IDE, compilar y cargar con *Run*.
2. Al arrancar imprime la tabla de tramos. Después muestra la pose que recibe por CAN.
3. **Botón B, la primera vez:** calibración con la cámara. Avanza recto a dos velocidades (dejar ~1 m libre al frente) y luego gira en su lugar. Imprime `MOTOR_K`, `MOTOR_DEAD` (zona muerta del motor), `WHEEL_BASE`, las poses por segundo y el retardo efectivo. Copiar esos valores a `main.c`.
4. Colocar el Zumo sobre **P14** mirando hacia +y y presionar **A**. Al terminar imprime `# FIN en P14. Tiempo de vuelta: …`.
5. **B durante la vuelta = paro.** El **botón C no se usa**: comparte GP0 con el MISO del MCP2515. GP6 (reloj de los LEDs RGB) se mantiene en bajo, porque GP3 es a la vez MOSI y datos de los LEDs.
6. Cargar el código con **una sola placa conectada por USB**. Si no, picotool puede tomar la Pico 2 W y dejarla en BOOTSEL (problema 3 del reporte Wireless).
7. Guardar toda la salida serial en un `.txt` para la gráfica. Solo se usan las líneas `L,...`.

## Resultados del simulador

El modelo de planta se ajustó para que el firmware del 17/11 se equivoque igual que en pista (`analysis/analizar_vueltas.py` sobre `logs/vuelta4.txt`):
- orugas que van 1.3 veces lo mandado, con la izquierda 5 % más lenta, y respuesta de 80 ms;
- separación efectiva de orugas de 0.30 m (la geométrica es 0.085 m): así el Zumo se abre 15–25 mm en los arcos, como en pista;
- cámara a 9.5 Hz con 120 ms de retardo, ruido σ = 5 mm y 0.5°, y un hueco de 450 ms cada 0.8 s (las ráfagas del WiFi).

Promedio de 5 corridas con ruido distinto (`SEED=1..5`); el máximo es el peor de las 5.

| v_recta / v_arco | Firmware del 17/11 | Con `follower_tick` + ganancias medidas |
|---|---|---|
| 0.08 / 0.06 m/s | 75.6 s, máx 47 mm, RMS 16.2 mm | 84.5 s, máx 12 mm, RMS 3.1 mm |
| 0.12 / 0.08 m/s | 55.8 s, máx 69 mm, RMS 28.3 mm | 59.0 s, máx 15 mm, RMS 3.5 mm |
| 0.15 / 0.10 m/s | 46.8 s, máx 103 mm, RMS 40.9 mm | 47.6 s, máx 20 mm, RMS 4.6 mm |
| 0.20 / 0.12 m/s | 38.3 s, máx 122 mm, RMS 58.4 mm | 37.4 s, máx 30 mm, RMS 6.3 mm |

A la misma velocidad mandada, el firmware anterior da vueltas más cortas porque en rectas el Zumo iba más rápido de lo que se mandaba; el nuevo va a lo que se manda.

Ninguno de los cambios depende de conocer la planta. A 0.15 / 0.10 m/s, con separación efectiva de 0.20 o 0.41 m, con orugas exactas (ganancia 1.0) o con la planta ideal, el RMS queda entre 4.1 y 4.9 mm. Con 200 ms de retardo de cámara (compensando 160 ms) queda en ~9 mm. El retardo a compensar (`CAM_LATENCY`) funciona entre 0.12 y 0.20 s, y lo mejor fue 0.16 s (cámara + medio tiempo de respuesta del motor). k_θ = 4 y ζ = 0.8 siguen siendo buenos: con 3 o 5 cambia poco.

**Prueba en pista del 25/11 (0.12 / 0.08 m/s):** las rectas salieron bien (|e_y| < 35 mm), pero en los arcos las orugas se saturaban y el rumbo oscilaba. Había dos causas, y las dos se reprodujeron en el simulador:
- las poses llegaban de dos en dos cada 200 ms, así que g_v y g_ω se estimaban a la mitad;
- en las rectas, las correcciones caían en la zona muerta del giro, y eso bajaba g_ω al mínimo.

Se corrigió así: los intervalos se juntan, g_ω se ajusta solo en arcos con un mínimo de 0.25, y `main.c` espera 20 ms después de cada pose para usar solo la más reciente del grupo. Con poses en pares y una zona muerta de giro de 0.12 m/s (`PARES=1 HOLD=0.02 DZ=0.12 WB_REAL=0.17 GAIN=1.0`), a 0.12 / 0.08 m/s el simulador da RMS 14.8 mm. Con el control del 17/11 da 37.4 mm, y con la versión que falló en pista, 33.5 mm.

**Vueltas 6 y 7 del 25/11 (0.12 / 0.08 m/s), ya con ese arreglo:**
- La vuelta 6 salió completa en 62.8 s, pero los arcos P3–P4 y P7–P8 iban en zigzag, con las orugas en ±0.6 m/s. Por eso se agregó `diff_max`.
- La vuelta 7 salió completa en 63.0 s, sin zigzag (g_v = 1.19, g_ω = 0.26). Lo peor fue la primera recta: e_y crece de 5 a 32 mm porque g_ω todavía no se ajustaba. Ahora g_ω arranca en 0.27 (`FOLLOWER_GW0`). En el resto de los tramos, |e_y| ≤ 18 mm. La línea base era la vuelta 4: 89.0 s, con máximo de 92 mm.
- La vuelta 8 del 26/11, a 0.15 / 0.10 m/s y con g_ω inicial de 0.27, salió completa en 50.8 s (g_v = 0.90, g_ω = 0.25, sin pausas). La primera recta quedó con |e_y| ≤ 9 mm. El peor error fue de 28 mm hacia afuera en el arco P13–P14, y el resto de los tramos quedó en ≤ 22 mm. El equipo se quedó con estas velocidades.
- Después se probaron y **descartaron** (26/11) una entrada y salida graduales de los arcos y un PI de velocidad por oruga con los encoders: no mejoraron la vuelta de 50.8 s (la vuelta 9, `logs/vuelta9_zumo.txt`, salió en 52.7 s con máximo de 43 mm, y con el PI el Zumo serpenteaba). El código de esta rama es el de la vuelta 8.

Lo que no modela el simulador: que la cámara deje de ver el marcador por imagen movida (pasó a 0.20 m/s mandados, que en realidad eran ~0.26 m/s), el arrastre extra de las orugas al girar (en pista los arcos tardan más) y la caída de las pilas.

## Pendiente (requiere hardware o datos)

- [x] Formato CAN de la Pico 2 W (reporte Wireless): `LP_POSE`, ID 0x100, DLC 6, **big-endian**, x/y en mm y ángulo en **décimas** de grado. Se probó `lp_decode()` con los mensajes reales del reporte.
- [x] PCB fabricada, corregida (bus SPI compartido) y validada: SPI de cada micro en loopback y CAN Pico↔Zumo 10/10 en las dos direcciones, también solo con pilas.
- [ ] Parte A: fotos de las dos caras de la PCB y de los cortes, Zumo con PCB y marcador (foto) y video de los 50 cm (`ZumoPartA50cm/`).
- [x] Probar la versión multinúcleo en el laboratorio (Pico 2 W y Zumo): las vueltas 6–8 ya corrieron con ella (antes de FreeRTOS).
- [x] **Versión con FreeRTOS (Pico 2 W y Zumo), probada el 28/11:** WiFi, GUI (GOTO, Alto, ESTADO), obstáculo y vuelta 10 a 0.15 / 0.10 m/s en **51.41 s**, |e_y| máx 32 mm (arco P9–P10), RMS 10.6 mm (`logs/vuelta10_freertos_zumo.txt`). Durante la vuelta, el núcleo 0 se usó al 4.3 % y el núcleo 1 al 7.1 % (casi todo es la lectura del sensor de obstáculos, 6.9 ms cada 50 ms). El seguidor tarda 120 µs por pose (máx 173 µs) y la pose llega al control con 20 ms de edad (la espera de ráfaga). No se perdió ninguna pose ni mensaje de log.
- [ ] Medir VCC_CAN con pilas, con el Zumo quieto y con motores andando (para el reporte).
- [ ] Calibración con el botón B → `MOTOR_K`, `MOTOR_DEAD`, `WHEEL_BASE` y `CAM_LATENCY`.
- [ ] Vueltas en pista a 0.15 / 0.10 m/s (parte D): 3 tiempos, video y gráfica medida.
- [x] Probar en pista `follower_tick` + ganancias medidas (vueltas 6–8 del 25 y 26/11; ver "Resultados del simulador").
- [ ] Guardar en `logs/` los seriales de las vueltas 7 y 8 y sacar el RMS con `analysis/analizar_vueltas.py`.
- [x] GUI de waypoints en pista (26/11): GOTO, llegada, Alto y el dibujo del Zumo funcionan. Al llegar se queda el parpadeo del LED amarillo (decisión del equipo, 26/11).
- [x] Obstáculos en pista (26/11): frena bien con `OBST_STOP_LEVEL` 6 (el máximo). Si frena demasiado lejos, bajar la potencia de los LEDs IR.
- [x] Radio y α (`ZumoGrayLevel/`), lab 30/11 (`logs/gris_30nov.txt`). Abajo de 1 m el degradado deriva ~5 µs (más que su pendiente) y en la esquina oscura hay un logo blanco, así que se calibró en 1.0–1.3 m (tabla ya en `CAL_DEFAULT`). Radio (α = 0, 8 mediciones): |e| prom 35 mm, RMS 40 mm, máx 69 mm, 7/8 ≤ 50 mm. α en r = 1.20 m: 0/30/45/60/90° → errores +3.8/+10.0/−30.6/−23.3/−48.2° (bien hasta 30°; al girar, S3 se movió ~8 cm porque se giró sobre el centro del Zumo).
- [x] Función innovadora con tonos, lab 30/11 (`logs/innovadora_30nov_resumen.txt`): 4/4 viajes (2 con ruido de 0 dB y 2 con −5 dB), 2 con giro de 180°; error al llegar prom 10.5 mm, máx 20 mm.
