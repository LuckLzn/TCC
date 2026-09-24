// FFT radix-2 iterativa (Cooley-Tukey), in-place, em float.
// Implementação própria para não depender de bibliotecas externas e poder ser
// testada no PC. n deve ser potência de 2.
#pragma once
#include <cstddef>

namespace roaster {

bool isPowerOfTwo(size_t n);
void fft(float* re, float* im, size_t n);

// Janela de Hann (TCC, eq. 5): w(n) = 0,5 * [1 - cos(2*pi*n / (N-1))]
void hannWindow(float* w, size_t n);

}  // namespace roaster
