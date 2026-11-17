// Parâmetros ajustáveis em campo, gravados na NVS (flash) com o comando SAVE.
// Assim os ganhos obtidos na Fase 1 são aplicados sem recompilar o firmware.
#pragma once
#include "crack_detector.h"
#include "pid.h"

struct Settings {
  // Padrões de fábrica (usados só se a NVS estiver vazia ou com versão antiga).
  // Ganhos e modelo vêm da identificação da Fase 1 (K=2,89 °C/%, tau=78,9 s, theta=5,1 s).
  // Os testes nativos ainda usam o modelo de referência K=2,6 / tau=90 / theta=8.
  roaster::PidGains gains{1.6913f, 0.02621f, 0.0f};
  roaster::FopdtModel model{2.8927f, 78.93f, 5.13f, 24.0f};  // K = 0 desliga o feedforward
  // Ganho estático da câmara VAZIA (pré-aquecimento), usado no feedforward só na PREHEAT.
  // Torra de 16/11/2026: 68 % seguravam 155 °C com soprador 85 % -> K ≈ 1,92 °C/%, contra
  // 2,89 com grãos. Reaprendido a cada CHARGE (média com o valor anterior); SAVE grava.
  float preheat_k = 1.92f;
  float crack_threshold = 1.8f;
  float crack_band_over_low = 1.5f;
  int32_t zc_offset_us = 0;
  char profile[12] = "MTMT";
  bool artisan_mode = false;  // false = modo LOG (CSV)
};

namespace settings {
void load(Settings& s);
bool save(const Settings& s);
}  // namespace settings
