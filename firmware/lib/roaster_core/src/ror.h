// Rate of Rise (RF-03): taxa de variação da BT em °C/min, calculada por
// regressão linear (mínimos quadrados) sobre uma janela deslizante. A regressão
// é bem menos ruidosa que a diferença simples entre duas amostras.
#pragma once
#include <cstddef>

namespace roaster {

class RorEstimator {
 public:
  static constexpr size_t kMaxWindow = 120;

  // window: nº de amostras usadas (com Ts = 1 s, 30 amostras = 30 s).
  explicit RorEstimator(size_t window = 30);

  void reset();
  void add(float t_s, float temp_c);
  bool valid() const { return count_ >= 3; }
  float rorPerMin() const;  // 0 se ainda não houver amostras suficientes
  size_t count() const { return count_; }

 private:
  size_t window_;
  size_t head_ = 0;
  size_t count_ = 0;
  float t_[kMaxWindow];
  float y_[kMaxWindow];
};

}  // namespace roaster
