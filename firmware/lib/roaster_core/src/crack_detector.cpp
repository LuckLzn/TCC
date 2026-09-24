#include "crack_detector.h"

#include <cmath>

#include "fft.h"

namespace roaster {

CrackDetector::CrackDetector(const CrackDetectorConfig& cfg) { configure(cfg); }

void CrackDetector::configure(const CrackDetectorConfig& cfg) {
  cfg_ = cfg;
  if (!isPowerOfTwo(cfg_.n) || cfg_.n > kMaxN) cfg_.n = 512;
  hannWindow(window_, cfg_.n);
  reset();
}

void CrackDetector::reset() {
  noise_floor_ = 0.0f;
  band_energy_ = 0.0f;
  low_floor_ = 0.0f;
  low_energy_ = 0.0f;
  frames_ = 0;
  has_tail_ = false;
  refractory_left_ = 0;
  pops_ = 0;
}

bool CrackDetector::process(const float* x) {
  const size_t n = cfg_.n, half = n / 2;
  bool pop = false;
  if (has_tail_) {
    for (size_t i = 0; i < half; ++i) {
      frame_[i] = tail_[i];
      frame_[half + i] = x[i];
    }
    pop = analyzeFrame(frame_);
  }
  pop = analyzeFrame(x) || pop;
  for (size_t i = 0; i < half; ++i) tail_[i] = x[half + i];
  has_tail_ = true;
  return pop;
}

bool CrackDetector::analyzeFrame(const float* x) {
  const size_t n = cfg_.n;

  float mean = 0.0f;
  for (size_t i = 0; i < n; ++i) mean += x[i];
  mean /= static_cast<float>(n);
  for (size_t i = 0; i < n; ++i) {
    re_[i] = (x[i] - mean) * window_[i];
    im_[i] = 0.0f;
  }
  fft(re_, im_, n);

  const float bin_hz = cfg_.fs_hz / static_cast<float>(n);
  const size_t nyq = n / 2;
  auto binOf = [&](float hz) {
    size_t k = static_cast<size_t>(hz / bin_hz + 0.5f);
    return k > nyq ? nyq : (k < 1 ? static_cast<size_t>(1) : k);
  };
  const size_t b_lo = binOf(cfg_.band_lo_hz), b_hi = binOf(cfg_.band_hi_hz);
  const size_t l_lo = binOf(cfg_.low_lo_hz), l_hi = binOf(cfg_.low_hi_hz);

  float band = 0.0f, low = 0.0f;
  for (size_t k = 1; k <= nyq; ++k) {
    const float p = re_[k] * re_[k] + im_[k] * im_[k];
    if (k >= b_lo && k <= b_hi) band += p;
    if (k >= l_lo && k <= l_hi) low += p;
  }
  band_energy_ = band;
  low_energy_ = low;

  frames_++;
  if (frames_ <= cfg_.warmup_frames) {
    // Média simples durante o aquecimento para inicializar os pisos de ruído.
    noise_floor_ += (band - noise_floor_) / static_cast<float>(frames_);
    low_floor_ += (low - low_floor_) / static_cast<float>(frames_);
    return false;
  }

  if (refractory_left_ > 0) refractory_left_--;

  const float band_snr = noise_floor_ > 0.0f ? band / noise_floor_ : 0.0f;
  const float low_snr = low_floor_ > 0.0f ? low / low_floor_ : 1.0f;
  const bool loud = band_snr > cfg_.threshold;
  const bool high_pitched = band_snr >= cfg_.band_over_low * (low_snr > 1.0f ? low_snr : 1.0f);
  if (loud && high_pitched && refractory_left_ == 0) {
    pops_++;
    const float hop_s = static_cast<float>(n / 2) / cfg_.fs_hz;
    refractory_left_ = static_cast<size_t>(ceilf(cfg_.refractory_s / hop_s)) + 1;
    return true;
  }
  // Pisos só se adaptam em blocos "calmos" (um estalo não contamina a referência).
  if (!loud) {
    noise_floor_ += cfg_.noise_alpha * (band - noise_floor_);
    if (low_snr < cfg_.threshold) low_floor_ += cfg_.noise_alpha * (low - low_floor_);
  }
  return false;
}

void PopWindow::add(uint32_t t_ms) {
  t_[head_] = t_ms;
  head_ = (head_ + 1) % kCapacity;
  if (count_ < kCapacity) count_++;
}

size_t PopWindow::countSince(uint32_t now_ms, uint32_t window_ms) const {
  size_t c = 0;
  for (size_t i = 0; i < count_; ++i)
    if (now_ms - t_[i] <= window_ms) c++;  // aritmética sem sinal tolera overflow de millis()
  return c;
}

}  // namespace roaster
