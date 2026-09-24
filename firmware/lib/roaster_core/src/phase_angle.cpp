#include "phase_angle.h"

#include <cmath>

namespace roaster {

static const float kPi = 3.14159265358979f;

float powerFractionFromAlpha(float a) {
  if (a <= 0.0f) return 1.0f;
  if (a >= kPi) return 0.0f;
  return (kPi - a + 0.5f * sinf(2.0f * a)) / kPi;
}

float alphaFromPowerFraction(float p) {
  if (p >= 1.0f) return 0.0f;
  if (p <= 0.0f) return kPi;
  // P(alpha) é monotonicamente decrescente em [0, pi].
  float lo = 0.0f, hi = kPi;
  for (int i = 0; i < 30; ++i) {
    const float mid = 0.5f * (lo + hi);
    if (powerFractionFromAlpha(mid) > p)
      lo = mid;
    else
      hi = mid;
  }
  return 0.5f * (lo + hi);
}

uint32_t firingDelayUs(float power_pct, const PhaseTiming& tm) {
  if (power_pct < 0.5f) return 0;
  const float p = power_pct >= 100.0f ? 1.0f : power_pct / 100.0f;
  float d = alphaFromPowerFraction(p) / kPi * tm.half_period_us + static_cast<float>(tm.zc_offset_us);
  const float max_d = tm.half_period_us - static_cast<float>(tm.margin_us);
  if (d < static_cast<float>(tm.min_delay_us)) d = static_cast<float>(tm.min_delay_us);
  if (d > max_d) return 0;  // potência tão baixa que o disparo cairia no fim do semiciclo
  return static_cast<uint32_t>(d);
}

}  // namespace roaster
