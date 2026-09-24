// Conversão potência -> ângulo/atraso de disparo do TRIAC (seção 2.11).
//
// Para carga resistiva, a potência entregue é proporcional a Vrms^2. Da eq. (6):
//   P(alpha)/P_max = (pi - alpha + sin(2*alpha)/2) / pi
// Essa relação não é linear em alpha. Para que o PID "enxergue" um atuador linear
// (u = 50 % -> metade da potência), invertemos numericamente P(alpha).
#pragma once
#include <cstdint>

namespace roaster {

// Fração de potência (0..1) para um ângulo de disparo alpha [rad] em [0, pi].
float powerFractionFromAlpha(float alpha_rad);

// Ângulo de disparo [rad] que entrega a fração de potência p (0..1). Bisseção.
float alphaFromPowerFraction(float p);

struct PhaseTiming {
  float half_period_us = 8333.3f;  // 60 Hz
  uint32_t min_delay_us = 150;     // perto do zero a tensão é baixa demais para o TRIAC travar
  uint32_t margin_us = 300;        // não disparar colado no próximo cruzamento
  int32_t zc_offset_us = 0;        // atraso do próprio detector de zero (calibrar com osciloscópio)
};

// Atraso após o cruzamento por zero, em µs, para a potência em % (0..100).
// Retorna 0 quando o TRIAC não deve ser disparado (potência ~0).
uint32_t firingDelayUs(float power_pct, const PhaseTiming& timing = PhaseTiming());

}  // namespace roaster
