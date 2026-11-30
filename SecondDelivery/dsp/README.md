# Módulo DSP: tonos de comando con el micrófono (Sistema 2)

El micrófono MAX4466 de la PCB (GP26/ADC0 de la Pico 2 W) escucha dos tonos de comando. Cuando un tono pasa todos los criterios, la Pico se lo manda al Zumo con `WP_TONE` (0x112). Después de elegir un destino en la GUI, el Zumo espera quieto el tono que decide el sentido (ver "Función innovadora" en `../README.md`):

| Tono | Botón de la GUI | Sentido |
|---|---|---|
| 1250 Hz | ADELANTE | el de la vuelta (hacia los picos de la "M") |
| 1750 Hz | ATRÁS | el contrario; si mira hacia el otro lado, gira 180° antes |

Hasta el 28/11 los tonos mandaban al Zumo a P2 y P10 con `WP_GOTO`; la detección (filtros, Goertzel y criterios) no cambió, solo lo que hace el Zumo con el tono.

Parte del avance de Agustín (`Oido_Agustin.c`, 22/11): ADC a 16 kHz exactos, los dos tonos, Goertzel en ventanas de 512, umbral calibrado en silencio, dominio de 4× sobre el otro tono, confirmación de 5 ventanas y la FFT radix-2 (`fft.c`). Aquí se agregan los dos filtros, la estimación de SNR, el banco de pruebas con ruido y la integración con FreeRTOS y el CAN.

| Archivo | Qué es | Corre en |
|---|---|---|
| `tonos.c/.h` | Diseño de FIR e IIR con las fórmulas, filtrado con búferes circulares, Goertzel y validación | Pico 2 W y PC |
| `fft.c/.h` | FFT radix-2 para el diagnóstico (de Agustín) | Pico 2 W y PC |
| `test_tonos.c` | 12 pruebas unitarias con PASS/FAIL | PC |
| `banco.c`, `senal.c/.h` | Banco de pruebas: AWGN + NoiseX-92, FFT, curva de estrés, tiempos, WAV para el laboratorio | PC |
| `graficas.py` | Figuras del reporte a partir de los CSV del banco (`uv run`) | PC |
| `../PicoLPBridge/audio.c` | ADC con DMA, tarea `audio` y volcados por el monitor serial | Pico 2 W |

```bash
cd SecondDelivery/dsp
make test        # 12 PASS
make graficas    # descarga factory1 y volvo de NoiseX-92, corre el banco y deja las figuras en figuras/
./banco tiempos  # µs por muestra, MAC y memoria de cada canal
./banco wav 1 0 campo1_0dB.wav   # tono 1 con los tres ruidos a SNR 0 dB (los de la GUI están en ../gui/audio/)
```

**Sin cajas negras:** ningún coeficiente sale de `fir1`, `butter`, `designfilt` ni `scipy.signal`. `fir_disenar()` e `iir_disenar()` los calculan al arrancar con las fórmulas de abajo, y las pruebas comparan la respuesta medida contra la calculada.

## Cadena de procesamiento

```
MAX4466 -> ADC 16 kHz (DMA ping-pong, 2 x 256 muestras) -> x[n] = (cuenta - media del bloque anterior) / 2048
  -> canal sin filtro | FIR multibanda | banco IIR      (los tres a la vez sobre las mismas muestras)
  -> Goertzel en 1250 y 1750 Hz, ventana de 512 (32 ms)
  -> validación: umbral, dominio, SNR, 5 ventanas seguidas
  -> canal activo (FIR por omisión): WP_GOTO por CAN al Zumo
```

- **Muestreo (REQ-AUD-02):** Fs = 48 MHz / (1 + 2999) = 16 000 Hz, lo marca el reloj del ADC y no el software. Nyquist = 8 kHz, de sobra para los tonos y su 2.º y 3.er armónico (hasta 5.25 kHz). El DMA llena los bloques sin la CPU, así que la latencia del sistema operativo no cambia el intervalo entre muestras. Si el DSP se atrasara un bloque completo, se cuenta en `atrasos_dma`.
- **Ventana de Goertzel:** con N = 512, k = N·f/Fs = 40 y 56 son enteros: los dos tonos caen exactos en un bin, sin fuga espectral (análisis de Agustín).

## Memoria de cálculo

### FIR multibanda de fase lineal (REQ-AUD-04)

Respuesta ideal: una ventana de paso de B = 100 Hz centrada en cada tono f_k. Cada una es la resta de dos pasa-bajas ideales:

h_d[n] = Σ_k [sin(ω₂ₖ m) − sin(ω₁ₖ m)] / (π m) = Σ_k 2 cos(ω₀ₖ m) sin(Δ m) / (π m),  con m = n − M/2, Δ = π B / Fs y h_d = Σ_k 2Δ/π en m = 0.

Se trunca a M + 1 muestras con la ventana de **Hamming**, w[n] = 0.54 − 0.46 cos(2πn/M), y se normaliza para que la ganancia en los tonos sea 1.

- **Ventana:** Hamming tiene −53 dB en la banda de rechazo con un ancho de transición Δf ≈ 3.3·Fs/M. Hanning (−44 dB) deja pasar más del ruido industrial entre los tonos, y Blackman (−74 dB) pide Δf ≈ 5.5·Fs/M, casi el doble de orden para la misma transición.
- **Orden M:** la banda de rechazo debe empezar antes del punto medio entre tonos (1500 Hz): (f_k + B/2) + Δf/2 ≤ 1500 Hz → Δf ≤ 400 Hz → M ≥ 3.3·16000/400 = 132. Se eligió **M = 256** (el doble, por margen): Δf = 206 Hz, así que el rechazo empieza en 1403 Hz y en 1597 Hz.
- **Retardo de grupo:** τ = M/(2·Fs) = **8 ms**, constante para todas las frecuencias (coeficientes simétricos). Es la cuarta parte de una ventana de Goertzel, así que casi no retrasa la confirmación (5 ventanas = 160 ms).
- **Implementación:** búfer circular duplicado (cada muestra se escribe en x[i] y x[i + 257]), así la ventana siempre es contigua y no hay que mover memoria ni calcular módulos. La simetría h[k] = h[M − k] permite sumar primero las dos muestras de cada par: 129 multiplicaciones por muestra en vez de 257.
- **Resultado** (`make test`): 0.00 dB en los dos tonos. El peor caso de DC, 60, 120, 500, 1000, 1500, 2000, 3000 y 6000 Hz queda en −58 dB.

### Banco IIR desde un prototipo analógico (REQ-AUD-05)

Por tono:
1. **Prototipo:** Butterworth pasa-bajas de orden N = 4 con Ω_c = 1 rad/s. Sus polos son p_m = e^{jπ(2m + N + 1)/(2N)}: 0.383 ± 0.924j y 0.924 ± 0.383j, con signo negativo en la parte real.
2. **Pre-warping** de los bordes de banda f₁ = f_k − 50 Hz y f₂ = f_k + 50 Hz: Ω = 2·Fs·tan(π f / Fs).

   | Tono | Ω₁ (rad/s) | Ω₂ (rad/s) | Ω₀ = √(Ω₁Ω₂) | B = Ω₂ − Ω₁ |
   |---|---|---|---|---|
   | 1250 Hz | 7682.5 | 8350.3 | 8009.4 | 667.8 |
   | 1750 Hz | 11096.6 | 11805.4 | 11445.5 | 708.8 |

3. **Pasa-bajas → pasa-banda:** s → (s² + Ω₀²)/(B s). Cada polo p del prototipo da dos polos s = [pB ± √(p²B² − 4Ω₀²)]/2, y los ceros quedan N en s = 0 y N en s = ∞. Así, cada tono es un pasa-banda de orden 8, que se arma con 4 secciones bicuadráticas en cascada. Los dos tonos van **en paralelo**: la salida es la suma de las dos ramas.
4. **Bilineal:** z = (2Fs + s)/(2Fs − s). s = 0 → z = 1 y s = ∞ → z = −1, así que cada sección es

   H_i(z) = b₀ (1 − z⁻²) / (1 + a₁ z⁻¹ + a₂ z⁻²),  con a₁ = −2 Re(z_p), a₂ = |z_p|²,

   y b₀ ajusta su ganancia a 1 en f_k. Los coeficientes de las 8 secciones y sus polos salen con `./banco coef` (`coef_iir.csv`). Por ejemplo, la sección 0 de 1250 Hz da b₀ = 0.019162, a₁ = −1.767874, a₂ = 0.985590 y su polo es 0.88394 + 0.45193j.
5. **Estabilidad:** |p| máximo = **0.99277 < 1** (todas las secciones; la prueba falla si alguno llega a 1).

**Por qué bilineal y no invarianza al impulso:** la invarianza al impulso muestrea h_a(t), y como un pasa-banda no se hace cero arriba de Fs/2, el espectro se dobla (aliasing) y los ceros ya no caen en DC ni en Nyquist. La bilineal mapea todo el eje jΩ al círculo unitario sin aliasing y conserva los ceros en z = ±1. Su único costo es la compresión no lineal de las frecuencias, que el pre-warping corrige justo en los bordes de banda (la prueba mide −3.01 dB en f_k ± 50 Hz). La fase no lineal del IIR no importa aquí, porque Goertzel solo usa la energía.

**Por qué N = 4:** con N = 2 el punto medio entre tonos (1500 Hz) solo bajaba 22 dB. Con N = 4 baja 50.6 dB, y siguen siendo solo 40 MAC por muestra.

**Implementación:** forma directa II (dos retardos por sección: w[n] = x − a₁w₁ − a₂w₂, y = b₀w + b₁w₁ + b₂w₂). Se usa float, y la prueba compara la respuesta medida con una senoidal contra la calculada en double, con un margen de ±0.5 dB.

![Respuesta de los filtros](figuras/respuesta_filtros.png)
![Polos y ceros](figuras/polos_ceros.png)

### Goertzel y validación (REQ-AUD-07, 08, 10)

- Goertzel con coef = 2cos(2πk/N): s[n] = y[n] + coef·s[n−1] − s[n−2] y |X(k)|² = s₁² + s₂² − coef·s₁·s₂ al final de cada ventana. La potencia del tono es S_k = 2|X(k)|²/N², la de una senoidal de amplitud A en un bin exacto, A²/2. La prueba lo compara contra la DFT directa.
- **SNR estimada:** S del tono más fuerte dividida entre lo demás que sale del filtro, (Σy²/N − S). Sin filtro, ese "demás" es todo el ruido de 0 a 8 kHz. Con filtro, solo el ruido de las bandas de los tonos.
- Una ventana cuenta como tono si: (1) S supera el umbral, que es 8 veces la potencia medida en 0.8 s de silencio al arrancar o con la tecla `k`; (2) S ≥ 4 veces la del otro tono (si no, es **ambigua**); (3) SNR estimada ≥ 0 dB (si no, **SNR baja**).
- **Duración mínima:** el mismo tono en 5 ventanas seguidas (160 ms) da el comando una sola vez. Para volver a darlo hace falta ~1 s (31 ventanas) sin tono, así un tono largo con huecos no manda el mismo GOTO varias veces.

## Resultados del banco (PC, mismo `tonos.c`)

Ruido = AWGN + `factory1` + `volvo` de NoiseX-92, cada uno con un tercio de la potencia total. La SNR es la potencia del tono entre la potencia total del ruido, en toda la banda (0–8 kHz).

**Ganancia en SNR (`./banco espectro 0 1`):** con 0 dB a la entrada, la salida del FIR queda en 18.0 dB y la del IIR en 17.8 dB.

![FFT antes y después](figuras/espectro_antes_despues.png)

**Curva de estrés (`./banco estres`, 40 ensayos por punto, 20 de cada tono):** cada ensayo es 0.8 s de calibración, 1 s de ruido, 1 s de tono más ruido y 1 s de ruido. Acierto = exactamente un comando y que sea el correcto.

| SNR (dB) | +10 | +2.5 | 0 | −2.5 | −5 | −10 | −12.5 | −15 | −17.5 | −20 |
|---|---|---|---|---|---|---|---|---|---|---|
| Sin filtro | 100 % | 100 % | 67.5 % | 0 % | 0 % | 0 % | 0 % | 0 % | 0 % | 0 % |
| FIR | 100 % | 100 % | 100 % | 100 % | 100 % | 100 % | 100 % | 95 % | 75 % | 2.5 % |
| IIR | 100 % | 100 % | 100 % | 100 % | 100 % | 100 % | 100 % | 95 % | 72.5 % | 2.5 % |

En ningún punto hubo comandos falsos. Sin filtro, la SNR estimada es la de toda la banda, y por eso se rechaza en cuanto la SNR baja de 0 dB (REQ-AUD-08). Los filtros dejan solo las bandas de los tonos, lo que da unos 18 dB de margen, y aguantan hasta −12.5 dB.

![Curva de estrés](figuras/curva_estres_snr.png)

**Benchmark** (MAC y memoria por canal; en la PC son µs por muestra de referencia, los de la Pico salen de las líneas `E,dsp_*`):

| Canal | MAC por muestra | Memoria del filtro | µs/muestra en la PC | µs/muestra en la Pico 2 W |
|---|---|---|---|---|
| Sin filtro | 3 (Goertzel ×2 + potencia) | 0 | 0.005 | 0.78 → **0.64** |
| FIR (M = 256, plegado) | 132 | 3088 B (257 coef. + búfer de 514) | 0.026 | 11.0 → **8.77** |
| IIR (8 bicuadráticas) | 43 | 224 B (5 coef. + 2 estados por sección) | 0.014 | 2.38 → **2.20** |

Medido en la Pico 2 W el 28/11 (líneas `E,dsp_*` ÷ 256, con la cámara y el CAN funcionando), antes → después de optimizar. La primera versión ejecutaba desde la flash y el FIR tenía una sola suma, así que cada `vfma` esperaba a la anterior. La segunda tiene cuatro sumas parciales y las funciones por muestra en RAM (`TONOS_RAMFUNC`).

| | Antes | Después |
|---|---|---|
| Tarea `audio` (% del núcleo 1) | 23.3 % | **16.3 %** |
| Núcleo 1 total / núcleo 0 total | 24.8 % / 3.4 % | 17.2 % / 4.2 % |
| Bloque de 256 muestras, FIR: prom / máx | 2824 / 4248 µs | 2244 / 2254 µs |
| `can_pose` (envío de una pose): prom / máx | 4.5 / 14.8 ms | 4.2 / 8.1 ms |

Como el código ya no compite por la caché de la flash, el máximo quedó casi igual al promedio, es decir, el tiempo es determinista. Mientras `audio` procesa un bloque, la tarea `can` espera porque tiene menos prioridad. Esa espera, de unos 4 ms por pose, es poca contra el retardo de cámara de ~160 ms que el Zumo ya compensa.

## En la Pico 2 W

La tarea `audio` (núcleo 1, prioridad 5) procesa cada bloque de 256 muestras con los tres canales. Imprime en el monitor serial, desde la tarea `monitor` (núcleo 0):

```
A,t_ms,vpp,dc,canal_activo,ver_sin,snr_sin,ver_fir,snr_fir,ver_iir,snr_iir   (1 de cada 8 ventanas)
# TONO 1 (1250 Hz, canal fir) -> WP_TONE: adelante
# 2 s: audio bloques=125 (deben ser 125) atrasos_dma=0 ventanas_perdidas=0
E,dsp_fir,n,prom_us,max_us,...      prom_us / 256 = µs por muestra; cada 10 s con los demás tiempos
```

Cada vez que se confirma un tono, la Pico vuelca sola la FFT de la ventana siguiente (el tono sigue sonando), así no hay que atinarle con la tecla. Teclas del monitor serial: `0`/`1`/`2` cambian el canal que manda el comando (sin filtro, FIR o IIR), `k` vuelve a calibrar el silencio, `f` vuelca la FFT de una ventana (líneas `F,k,hz,cruda_db,fir_db,iir_db`, se grafican igual que los `.m` de Agustín) y `c` captura 1 s de muestras crudas (líneas `M,valor`). Esa captura se puede contaminar en la PC con `LIMPIA=captura.txt ./banco espectro 0` (se guardan solo los números de las líneas `M,`).

La GUI (`../gui/elegir_waypoint.py`) tiene los botones ADELANTE / ATRÁS que tocan el tono por la bocina y recibe `TONO t` (lo anota en su registro). Para eso manda `HOLA` cada 2 s, así la Pico sabe a dónde mandarlo aunque no se haya elegido ningún punto.

**FFT real (28/11, CAMPO 2 sin ruido por la bocina de la laptop, `datos/fft_pico_campo2.txt`):** el tono de 1750 Hz llega a −35.7 dB y el piso del micrófono queda en −75 a −90 dB. A la salida del FIR, el ruido fuera de las bandas baja a −140 dB, y a la del IIR a −165/−180 dB; en el punto medio entre tonos (1500 Hz) quedan en −122 y −124 dB, contra −89 dB del micrófono. El tono pasa igual por los dos (0 dB de pérdida). Se grafica con `uv run graficas.py datos/fft_pico_campo2.txt`.

![FFT medida en la Pico](figuras/fft_pico_campo2.png)

**Aciertos con ruido en el laboratorio (28/11):** 5 intentos por tono y nivel, con los botones de la GUI por la bocina de la laptop y el canal FIR mandando el comando (entonces los tonos mandaban a P2 y P10).

| Nivel de ruido | Tono 1 (1250 Hz) | Tono 2 (1750 Hz) | Total |
|---|---|---|---|
| Sin ruido | 5/5 | 5/5 | 10/10 |
| 0 dB | 5/5 | 5/5 | 10/10 |
| −5 dB | 5/5 | 5/5 | 10/10 |
| −10 dB | 0/5 | 0/5 | 0/10 |

Cubre el rango que pide el PDF (+10 a −5 dB) sin fallas ni comandos falsos. En la simulación el FIR aguanta hasta −12.5 dB; en el laboratorio el corte llega antes porque la mezcla se normaliza al pico (a −10 dB el tono sale más bajo de la bocina), la bocina y el micrófono no son planos y el cuarto agrega su propio ruido. A −10 dB el detector no confirma el tono, pero tampoco manda un destino equivocado.

### Prueba en el laboratorio
1. Cargar `PicoLPBridge` (una sola placa por USB). Dejar 1 s en silencio al arrancar (calibración); si hubo ruido, presionar `k`.
2. Abrir el monitor serial. Con la tecla `f` y un tono sonando deben verse picos en 1250 o 1750 Hz en `cruda_db`, y el ruido entre ellos debe quedar bajo en `fir_db` e `iir_db`. Revisar que `vpp` no llegue a ~4000 (saturación del ADC) y que `dc` ande cerca de 2048.
3. En la GUI, botones **ADELANTE** / **ATRÁS** (tarjeta *Micrófono*): suenan por la bocina de la laptop 3 s del tono, sin ruido o con AWGN + factory1 + volvo a 0, −5 o −10 dB (`../gui/audio/`, hechos con `./banco wav`; los archivos se siguen llamando `campo1_*` y `campo2_*`). Con ADELANTE debe aparecer `# TONO 1 ... adelante` en el serial y `TONO 1` en el registro de la GUI; si había un destino esperando, el Zumo arranca hacia adelante. Repetir con 0 dB y −10 dB y anotar los aciertos de cada canal (columnas `ver_*`).
4. Copiar un bloque de líneas `T,`, `C,` y `E,` (cada 10 s) para la tabla de tiempos del reporte.
5. Confirmar que la vuelta con el botón A y los obstáculos siguen igual (en la Pico `can` sigue en el núcleo 1, por debajo de `audio`).
