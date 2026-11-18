#include "pid.h"

namespace roaster {

static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

Pid::Pid(const PidConfig& cfg) : cfg_(cfg) {}

void Pid::configure(const PidConfig& cfg) { cfg_ = cfg; }

void Pid::reset(float pv) {
  integral_ = 0.0f;
  d_ = 0.0f;
  p_ = 0.0f;
  prev_pv_ = pv;
  has_prev_ = true;
  saturated_ = false;
}

float Pid::update(float sp, float pv, float ff) {
  const float e = sp - pv;
  const float ts = cfg_.ts > 0.0f ? cfg_.ts : 1.0f;

  p_ = cfg_.gains.kp * e;

  // Derivada sobre a medição: -Kd * d(pv)/dt, filtrada.
  float d_raw = 0.0f;
  if (has_prev_) d_raw = -cfg_.gains.kd * (pv - prev_pv_) / ts;
  d_ = cfg_.d_alpha * d_raw + (1.0f - cfg_.d_alpha) * d_;
  prev_pv_ = pv;
  has_prev_ = true;

  // Integração condicional (clamping): só integra se isso não aprofundar a saturação.
  const float i_candidate = integral_ + cfg_.gains.ki * ts * e;
  const float u_candidate = ff + p_ + i_candidate + d_;
  const bool push_high = u_candidate > cfg_.out_max && e > 0.0f;
  const bool push_low = u_candidate < cfg_.out_min && e < 0.0f;
  const bool out_of_band = i_band_ > 0.0f && (e > i_band_ || e < -i_band_);
  if (!push_high && !push_low && !out_of_band) integral_ = i_candidate;

  const float u = ff + p_ + integral_ + d_;
  const float u_sat = clampf(u, cfg_.out_min, cfg_.out_max);
  saturated_ = (u != u_sat);
  return u_sat;
}

float fopdtFeedforward(const FopdtModel& m, float sp, float dsp_dt) {
  if (m.k <= 0.0f) return 0.0f;
  return (sp - m.t_amb + m.tau * dsp_dt) / m.k;
}

}  // namespace roaster
