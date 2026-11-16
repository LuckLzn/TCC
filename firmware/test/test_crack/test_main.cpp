// Testes do FFT e do detector de first crack com áudio sintético:
// ruído grave do soprador + zumbido de 120 Hz + estalos (senoide amortecida em 3,5 kHz).
// Mesma configuração do firmware: fs ≈ 86,8 kHz (taxa real do I2S-ADC) e n = 512.
// O detector ignora os primeiros ~1,5 s (aquecimento do piso de ruído).
#include <unity.h>

#include <cmath>
#include <vector>

#include "crack_detector.h"
#include "fft.h"

using namespace roaster;

void setUp() {}
void tearDown() {}

static const float kPi = 3.14159265f;
static const float kFs = 86823.0f;
static const size_t kN = 512;  // cfg::kAudioBlock

static CrackDetectorConfig firmwareConfig() {
  CrackDetectorConfig c;
  c.fs_hz = kFs;
  c.n = kN;
  // O limiar de campo vem da Fase 2 (CRACK;thr;b/l + SAVE). Com este ruído sintético a
  // ~87 kHz, limiares abaixo de ~4 já geram falsos positivos (1,8 -> ~20 estalos em 10 s
  // só de soprador), por isso o teste fixa 5,0.
  c.threshold = 5.0f;
  c.band_over_low = 1.70f;
  return c;
}

struct Lcg {
  uint32_t s = 12345;
  float uniform() {  // [-1, 1)
    s = s * 1664525u + 1013904223u;
    return static_cast<float>(s >> 8) / 8388608.0f - 1.0f;
  }
};

// Ruído de fundo do leito fluidizado: ruído branco com passa-baixa de 2ª ordem
// (~400 Hz), zumbido de 120 Hz e um piso de ruído largo. RMS total ~0,7.
static std::vector<float> fanNoise(size_t n, uint32_t seed = 1) {
  Lcg rng;
  rng.s = seed;
  std::vector<float> x(n);
  const float a = expf(-2.0f * kPi * 400.0f / kFs);
  float lp = 0.0f, lp2 = 0.0f;
  for (size_t i = 0; i < n; ++i) {
    lp = a * lp + (1.0f - a) * rng.uniform();
    lp2 = a * lp2 + (1.0f - a) * lp;
    x[i] = 6.0f * lp2 + 0.2f * sinf(2.0f * kPi * 120.0f * i / kFs) + 0.03f * rng.uniform();
  }
  return x;
}

static void addBurst(std::vector<float>& x, float t_s, float freq, float amp, float decay_s) {
  const size_t start = static_cast<size_t>(t_s * kFs);
  for (size_t i = start; i < x.size() && i < start + static_cast<size_t>(8 * decay_s * kFs); ++i) {
    const float t = (i - start) / kFs;
    x[i] += amp * expf(-t / decay_s) * sinf(2.0f * kPi * freq * t);
  }
}

static size_t countPops(CrackDetector& det, const std::vector<float>& x) {
  const size_t n = det.config().n;
  size_t pops = 0;
  for (size_t i = 0; i + n <= x.size(); i += n)
    if (det.process(&x[i])) pops++;
  return pops;
}

void test_fft_peak_bin() {
  const size_t n = 256;
  std::vector<float> re(n), im(n, 0.0f);
  for (size_t i = 0; i < n; ++i) re[i] = sinf(2.0f * kPi * 16.0f * i / n);
  fft(re.data(), im.data(), n);
  size_t best = 0;
  float best_mag = 0.0f;
  for (size_t k = 0; k < n / 2; ++k) {
    const float m = re[k] * re[k] + im[k] * im[k];
    if (m > best_mag) {
      best_mag = m;
      best = k;
    }
  }
  TEST_ASSERT_EQUAL(16, best);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, n / 2.0f, sqrtf(best_mag));  // amplitude N/2 para seno unitário
}

void test_hann_window_shape() {
  float w[9];
  hannWindow(w, 9);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, w[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, w[4]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, w[8]);
}

void test_no_pops_in_fan_noise() {
  CrackDetector det(firmwareConfig());
  auto x = fanNoise(static_cast<size_t>(10 * kFs));
  TEST_ASSERT_EQUAL(0, countPops(det, x));
}

void test_detects_each_crack() {
  CrackDetector det(firmwareConfig());
  auto x = fanNoise(static_cast<size_t>(11 * kFs), 7);
  const float times[] = {2.3f, 3.0f, 4.7f, 6.1f, 6.9f, 9.4f};
  for (float t : times) addBurst(x, t, 3500.0f, 0.8f, 0.001f);  // pico abaixo do RMS do soprador
  TEST_ASSERT_EQUAL(6, countPops(det, x));
}

void test_ignores_low_frequency_thumps() {
  CrackDetector det(firmwareConfig());
  auto x = fanNoise(static_cast<size_t>(6 * kFs), 3);
  addBurst(x, 2.5f, 150.0f, 2.0f, 0.02f);  // batida de grão na parede / vibração do motor
  addBurst(x, 4.5f, 300.0f, 2.0f, 0.02f);
  TEST_ASSERT_EQUAL(0, countPops(det, x));
}

void test_refractory_merges_one_crack_split_across_blocks() {
  CrackDetector det(firmwareConfig());
  auto x = fanNoise(static_cast<size_t>(4 * kFs), 9);
  // Estalo bem na fronteira entre dois blocos de 512 amostras (após o aquecimento).
  const float boundary = static_cast<float>(kN) * 400.0f / kFs;
  addBurst(x, boundary - 0.0005f, 3500.0f, 0.8f, 0.002f);
  TEST_ASSERT_EQUAL(1, countPops(det, x));
}

void test_pop_window_counts_recent_pops() {
  PopWindow w;
  w.add(1000);
  w.add(4000);
  w.add(9000);
  TEST_ASSERT_EQUAL(3, w.countSince(10000, 10000));
  TEST_ASSERT_EQUAL(2, w.countSince(12000, 10000));
  TEST_ASSERT_EQUAL(0, w.countSince(30000, 10000));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_fft_peak_bin);
  RUN_TEST(test_hann_window_shape);
  RUN_TEST(test_no_pops_in_fan_noise);
  RUN_TEST(test_detects_each_crack);
  RUN_TEST(test_ignores_low_frequency_thumps);
  RUN_TEST(test_refractory_merges_one_crack_split_across_blocks);
  RUN_TEST(test_pop_window_counts_recent_pops);
  return UNITY_END();
}
