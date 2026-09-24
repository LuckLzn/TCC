// Parâmetros ajustáveis em campo, gravados na NVS (flash) com o comando SAVE.
// Assim os ganhos obtidos na Fase 1 são aplicados sem recompilar o firmware.
#pragma once
#include "crack_detector.h"
#include "pid.h"

struct Settings {
  // Ganhos iniciais: SIMC para o modelo de referência K=2,6 °C/%, tau=90 s, theta=8 s
  // (mesmo da simulação). Substituir pelos valores da Fase 1.
  roaster::PidGains gains{2.16f, 0.034f, 0.0f};
  roaster::FopdtModel model{2.6f, 90.0f, 8.0f, 25.0f};  // K = 0 desliga o feedforward
  float crack_threshold = 4.0f;
  float crack_band_over_low = 2.0f;
  int32_t zc_offset_us = 0;
  char profile[12] = "MTMT";
  bool artisan_mode = false;  // false = modo LOG (CSV)
};

namespace settings {
void load(Settings& s);
bool save(const Settings& s);
}  // namespace settings
