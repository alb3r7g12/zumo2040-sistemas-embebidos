# Prueba en PC de claro.c (el mismo que usa ../ZumoGrayLevel).
#   make test   -> casos con PASS/FAIL
claro_test: claro_test.c claro.c claro.h
	gcc -O2 -Wall -Wextra -o $@ claro_test.c claro.c -lm
test: claro_test
	./claro_test | grep -v '^\(P,\|E,\|V,\|G,\|#\)'
clean:
	rm -f claro_test
.PHONY: test clean
