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
  // Ganho estático da câmara VAZIA (pré-aquecimento), usado no feedforward só na PREHEAT,
  // um por perfil (índice de preheatIndex: HTST, MTMT, LTLT), porque cada perfil tem o seu
  // soprador e a sua temperatura de carga e K ∝ 1/vazão de ar. MTMT (155 °C, soprador 85 %):
  // 68 % seguravam 155 °C em 16/11/2026 -> 1,92. LTLT (140 °C, 80 %): 53-56 % seguravam
  // ~141 °C nas três torras de 17/11/2026 -> 2,08-2,21, padrão 2,15. HTST (180 °C, 90 %):
  // estimado por 1,92·85/90 ≈ 1,80, sem medição. Reaprendido a cada CHARGE (média com o
  // valor anterior do perfil); SAVE grava. Com grãos o K é outro (model.k = 2,89).
  float preheat_k[3] = {1.80f, 1.92f, 2.15f};
  float crack_threshold = 1.8f;
  float crack_band_over_low = 1.5f;
  int32_t zc_offset_us = 0;
  char profile[12] = "MTMT";
  bool artisan_mode = false;  // false = modo LOG (CSV)
};

// Índice do perfil em preheat_k (perfil desconhecido usa o do MTMT).
inline int preheatIndex(const char* name) {
  if (name && name[0] == 'H') return 0;
  if (name && name[0] == 'L') return 2;
  return 1;
}

namespace settings {
void load(Settings& s);
bool save(const Settings& s);
}  // namespace settings
