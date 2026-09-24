#include "ror.h"

namespace roaster {

RorEstimator::RorEstimator(size_t window)
    : window_(window < 3 ? 3 : (window > kMaxWindow ? kMaxWindow : window)) {}

void RorEstimator::reset() {
  head_ = 0;
  count_ = 0;
}

void RorEstimator::add(float t_s, float temp_c) {
  t_[head_] = t_s;
  y_[head_] = temp_c;
  head_ = (head_ + 1) % window_;
  if (count_ < window_) count_++;
}

float RorEstimator::rorPerMin() const {
  if (!valid()) return 0.0f;
  // Centraliza o tempo para melhorar o condicionamento numérico em float.
  double t_mean = 0.0, y_mean = 0.0;
  for (size_t i = 0; i < count_; ++i) {
    t_mean += t_[i];
    y_mean += y_[i];
  }
  t_mean /= count_;
  y_mean /= count_;
  double sxy = 0.0, sxx = 0.0;
  for (size_t i = 0; i < count_; ++i) {
    const double dt = t_[i] - t_mean;
    sxy += dt * (y_[i] - y_mean);
    sxx += dt * dt;
  }
  if (sxx <= 0.0) return 0.0f;
  return static_cast<float>(60.0 * sxy / sxx);
}

}  // namespace roaster
