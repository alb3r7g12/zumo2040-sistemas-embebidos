// FFT radix-2 (Cooley-Tukey, en el lugar) para el diagnóstico espectral (REQ-AUD-09).
// Es la del avance de Agustín (Oido_Agustin.c); la usan la Pico 2 W (volcado con la
// tecla f) y el banco de pruebas de la PC. n debe ser potencia de 2.
#ifndef FFT_H
#define FFT_H

void fft_radix2(float *re, float *im, int n);

#endif
