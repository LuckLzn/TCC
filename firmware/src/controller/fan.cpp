#include "fan.h"
#include "config.h"

namespace fan {

namespace {
float g_duty = 0.0f;
}

void begin(uint8_t pin_pwm) {
  // Configura apenas o canal e o pino único para o Optoacoplador
  ledcSetup(cfg::kFanLedcChannel, cfg::kFanPwmHz, cfg::kFanPwmBits);
  ledcAttachPin(pin_pwm, cfg::kFanLedcChannel);
  setDuty(0.0f);
}

void setDuty(float pct) {
  if (pct < 0.0f) pct = 0.0f;
  if (pct > 100.0f) pct = 100.0f;
  g_duty = pct;
  const uint32_t max = (1u << cfg::kFanPwmBits) - 1;
  ledcWrite(cfg::kFanLedcChannel, static_cast<uint32_t>(pct / 100.0f * max + 0.5f));
}

float duty() { return g_duty; }

}  // namespace fan