// Perfil de torra: curva de referência SP(t) da BT antes do primeiro crack e
// parâmetros da fase de desenvolvimento (reativa ao evento do produto).
#pragma once
#include <cstddef>

namespace roaster {

struct ProfilePoint {
  float t_s;   // tempo desde a carga (CHARGE) [s]
  float bt_c;  // temperatura de referência [°C]
};

struct Profile {
  static constexpr size_t kMaxPoints = 16;

  const char* name = "";
  ProfilePoint points[kMaxPoints] = {};
  size_t n_points = 0;

  float charge_temp_c = 150.0f;    // pré-aquecimento da câmara antes de carregar os grãos
  float fan_roast_pct = 85.0f;     // PWM do soprador durante a torra
  float fan_cool_pct = 100.0f;     // PWM do soprador no resfriamento
  float dry_end_temp_c = 160.0f;   // marco fim da secagem / início Maillard (só registro)
  float fc_arm_temp_c = 190.0f;    // arma o detector acústico (trava até sair da MAILLARD)
  float fc_fallback_temp_c = 212.0f;  // FC marcado por temperatura se não houver detecção
  float dev_ror_c_per_min = 6.0f;  // RoR alvo após o FC (SP re-ancorado na BT do FC)
  float dtr_target = 0.20f;        // razão de desenvolvimento alvo (0..1); com corte por cor é o teto
  // Corte por cor na DEVELOPMENT, com prioridade exclusiva: se drop_l_star > 0 só o
  // L* é avaliado; drop_hue_deg é usado apenas quando o L* está desativado (o matiz
  // sobe levemente após o FC e não serve como critério de descarga).
  float drop_l_star = 0.0f;        // corta se CIE L* <= valor (0 desativa); principal
  float drop_hue_deg = 0.0f;       // corta se matiz <= valor (0 desativa); fallback
  float drop_color_hold_s = 5.0f;  // tempo acumulado no alvo exigido para cortar [s]
  // DTR mínimo para aceitar o corte por cor neste perfil; < 0 usa FsmConfig::color_min_dtr.
  // HTST clara: o grão já chega ao FC perto da cor alvo (L* ~29-30 a 198 °C em 17/11/2026),
  // então 10 % de desenvolvimento a escureceria até L* ~25.
  float color_min_dtr = -1.0f;
  // Quanto do tempo acumulado se perde por segundo fora do alvo:
  //   0 = zera no primeiro quadro fora (debounce estrito);
  //   1 = decai 1 s por segundo fora (tolera o ±1,5 de L* dos grãos girando).
  float drop_color_decay = 0.0f;
  float drop_max_bt_c = 225.0f;    // corte por temperatura (limite de segurança do perfil)

  // SP(t) por interpolação linear, saturando nos extremos.
  float setpoint(float t_s) const;
  // Derivada de SP(t) no segmento corrente [°C/s] (usada pelo feedforward).
  float setpointSlope(float t_s) const;
  float endTime() const { return n_points ? points[n_points - 1].t_s : 0.0f; }
  // Instante do ponto mais baixo da curva (turning point previsto). 0 se a curva não
  // tem vale. O fim da secagem só é aceito depois dele: a carga pode ser mais quente
  // que dry_end_temp_c (HTST: carga 180 °C, fim da secagem 155 °C).
  float turningPointTime() const;
  bool valid() const;
};

// Tempo de desenvolvimento necessário para atingir o DTR alvo, dado o instante do FC:
//   DTR = t_dev / (t_fc + t_dev)  =>  t_dev = DTR * t_fc / (1 - DTR)
float developmentTimeForDtr(float t_fc_s, float dtr);

}  // namespace roaster
