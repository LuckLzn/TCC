#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

struct TempFilterConfig {
  float min_c = -10.0f, max_c = 300.0f;  // fora da faixa física = inválida
  float max_dev_c = 12.0f;               // desvio máx. da mediana recente
  uint8_t accept_after = 4;              // 4 rejeições seguidas (1 s a 4 Hz) = degrau real
};

class TempFilter {
 public:
  explicit TempFilter(const TempFilterConfig& c = TempFilterConfig()) : c_(c) {}

  void reset() {
    head_ = 0;
    n_ = 0;
    rej_ = 0;
    has_last_ = 0;
  }


  // true => 'out' válido (atualiza last_tc_ok_ms). false => descarta amostra
  bool push(float raw, bool driver_ok, float& out) {
    if (!driver_ok || raw < c_.min_c || raw > c_.max_c) return false;

    if (n_ >= 3 && std::fabs(raw - median()) > c_.max_dev_c) {
      if (++rej_ < c_.accept_after) return false;
      n_ = 0;
      head_ = 0;
    }

    rej_ = 0;
    buf_[head_] = raw;
    head_ = (head_ + 1) % 5;
    if (n_ < 5) n_++;

    float candidate = median();

    // Limitador de taxa física (slew-rate) baseado na dinâmica real de 30 g
    if (has_last_) {
      constexpr float kMaxRisePerSec = 2.5f;  // °C/s em aquecimento
      constexpr float kMaxDropPerSec = 3.5f;  // °C/s na carga (CHARGE) e resfriamento (COOLING)
      const float delta = candidate - last_out_;
      if (delta > kMaxRisePerSec) {
        candidate = last_out_ + kMaxRisePerSec;
      } else if (delta < -kMaxDropPerSec) {
        candidate = last_out_ - kMaxDropPerSec;
      }
    }

    last_out_ = candidate;
    has_last_ = true;
    out = candidate;
    return true;
  }

 private:
  float median() const {
    float t[5];
    for (size_t i = 0; i < n_; ++i) t[i] = buf_[i];
    for (size_t i = 1; i < n_; ++i) {
      for (size_t j = i; j > 0 && t[j - 1] > t[j]; --j) {
        float x = t[j];
        t[j] = t[j - 1];
        t[j - 1] = x;
      }
    }
    return t[n_ / 2];
  }

  TempFilterConfig c_;
  float buf_[5] = {};
  size_t head_ = 0, n_ = 0;
  uint8_t rej_ = 0;
  float last_out_ = 0.0f;
  bool has_last_ = false;
};