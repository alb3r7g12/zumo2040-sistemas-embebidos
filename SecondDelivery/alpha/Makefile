# Prueba unitaria en PC de alpha.c (el mismo que usa ../ZumoGrayLevel).
#   make test   -> casos con PASS/FAIL
alpha_test: alpha_test.c alpha.c alpha.h
	gcc -O2 -Wall -Wextra -o $@ alpha_test.c alpha.c -lm
test: alpha_test
	./alpha_test
clean:
	rm -f alpha_test
.PHONY: test clean
