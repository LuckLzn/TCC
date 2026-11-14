// temp_filter.h — mediana de 5 + faixa física + rejeição de salto persistente
#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>

struct TempFilterConfig {
  float min_c = -10.0f, max_c = 300.0f;  // fora disso: inválida (não "pico")
  float max_dev_c = 12.0f;               // desvio máx. da mediana recente
  uint8_t accept_after = 4;              // 4 rejeições seguidas = mudança real
};

class TempFilter {
 public:
  explicit TempFilter(const TempFilterConfig& c = TempFilterConfig()) : c_(c) {}

  void reset() {
    head_ = 0;
    n_ = 0;
    rej_ = 0;
  }

  // true => 'out' válido. false => sem leitura (não atualiza last_tc_ok_ms)
  bool push(float raw, bool driver_ok, float& out) {
    if (!driver_ok || raw < c_.min_c || raw > c_.max_c) return false;

    if (n_ >= 3 && std::fabs(raw - median()) > c_.max_dev_c) {
      if (++rej_ < c_.accept_after) return false;
      n_ = 0;
      head_ = 0;  // reinicia o índice circular junto com n_
    }

    rej_ = 0;
    buf_[head_] = raw;
    head_ = (head_ + 1) % 5;
    if (n_ < 5) n_++;

    out = median();
    return true;
  }

 private:
  float median() const {  // insertion sort em cópia de n_ valores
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
};