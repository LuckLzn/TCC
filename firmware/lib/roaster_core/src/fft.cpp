#include "fft.h"

#include <cmath>

namespace roaster {

static const float kPi = 3.14159265358979f;

bool isPowerOfTwo(size_t n) { return n >= 2 && (n & (n - 1)) == 0; }

void fft(float* re, float* im, size_t n) {
  if (!isPowerOfTwo(n)) return;

  // Permutação por inversão de bits.
  for (size_t i = 1, j = 0; i < n; ++i) {
    size_t bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      float t = re[i]; re[i] = re[j]; re[j] = t;
      t = im[i]; im[i] = im[j]; im[j] = t;
    }
  }

  // Borboletas.
  for (size_t len = 2; len <= n; len <<= 1) {
    const float ang = -2.0f * kPi / static_cast<float>(len);
    const float wr = cosf(ang), wi = sinf(ang);
    for (size_t i = 0; i < n; i += len) {
      float cr = 1.0f, ci = 0.0f;
      const size_t half = len >> 1;
      for (size_t k = 0; k < half; ++k) {
        const size_t a = i + k, b = a + half;
        const float xr = re[b] * cr - im[b] * ci;
        const float xi = re[b] * ci + im[b] * cr;
        re[b] = re[a] - xr;
        im[b] = im[a] - xi;
        re[a] += xr;
        im[a] += xi;
        const float ncr = cr * wr - ci * wi;
        ci = cr * wi + ci * wr;
        cr = ncr;
      }
    }
  }
}

void hannWindow(float* w, size_t n) {
  if (n < 2) {
    if (n == 1) w[0] = 1.0f;
    return;
  }
  for (size_t i = 0; i < n; ++i)
    w[i] = 0.5f * (1.0f - cosf(2.0f * kPi * static_cast<float>(i) / static_cast<float>(n - 1)));
}

}  // namespace roaster
