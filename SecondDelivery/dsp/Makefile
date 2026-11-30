# Módulo DSP en la PC (el mismo tonos.c que la Pico 2 W).
#   make test       -> pruebas unitarias (PASS/FAIL)
#   make ruidos     -> descarga los dos ruidos de NoiseX-92 (factory1 y volvo)
#   make graficas   -> corre el banco y hace las figuras del reporte en figuras/
NOISEX := https://raw.githubusercontent.com/speechdnn/Noises/master/NoiseX-92
DSP := tonos.c tonos.h senal.c senal.h
CFLAGS := -O2 -Wall -Wextra

test_tonos: test_tonos.c $(DSP)
	gcc $(CFLAGS) -o $@ test_tonos.c tonos.c senal.c -lm
banco: banco.c fft.c fft.h $(DSP)
	gcc $(CFLAGS) -o $@ banco.c tonos.c senal.c fft.c -lm
test: test_tonos
	./test_tonos
ruidos/%.wav:
	mkdir -p ruidos
	curl -sSfL -o $@ $(NOISEX)/$*.wav
ruidos: ruidos/factory1.wav ruidos/volvo.wav
graficas: banco ruidos
	./banco coef && ./banco respuesta && ./banco espectro 0 1 && ./banco estres
	uv run graficas.py
clean:
	rm -f test_tonos banco *.csv
.PHONY: test ruidos graficas clean
