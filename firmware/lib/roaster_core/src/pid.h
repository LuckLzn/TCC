// PID discreto na forma posicional (TCC, eq. 3) com:
//  - anti-windup por clamping (integração condicional);
//  - derivada calculada sobre a medição (evita "derivative kick" quando o SP muda);
//  - filtro passa-baixa de 1ª ordem opcional na derivada;
//  - termo de feedforward opcional (inversão estática do modelo FOPDT);
//  - banda de integração opcional: com |erro| > banda a integral fica congelada.
#pragma once

namespace roaster {

struct PidGains {
  float kp = 0.0f;  // [%/°C]
  float ki = 0.0f;  // [%/(°C·s)]
  float kd = 0.0f;  // [%·s/°C]
};

struct PidConfig {
  PidGains gains;
  float ts = 1.0f;        // período de amostragem [s] (RNF-02: 1 Hz)
  float out_min = 0.0f;   // saturação do atuador [%]
  float out_max = 100.0f;
  float d_alpha = 1.0f;   // 1 = sem filtro; 0 < alpha < 1 filtra a derivada
};

class Pid {
 public:
  explicit Pid(const PidConfig& cfg = PidConfig());

  void configure(const PidConfig& cfg);
  void setGains(const PidGains& g) { cfg_.gains = g; }
  // Integra só com |erro| <= band (0 = sempre). Usado no pré-aquecimento: na aproximação
  // de um degrau grande a integral acumulada empurra a BT além do SP.
  void setIntegralBand(float band) { i_band_ = band; }
  const PidConfig& config() const { return cfg_; }

  // Zera integral/derivada. pv: medição atual (evita pico de derivada no 1º passo).
  void reset(float pv);

  // Executa um passo. ff: feedforward em % (0 se não usado). Retorna u(k) saturado.
  float update(float sp, float pv, float ff = 0.0f);

  float integral() const { return integral_; }
  float lastP() const { return p_; }
  float lastD() const { return d_; }
  bool saturated() const { return saturated_; }

 private:
  PidConfig cfg_;
  float integral_ = 0.0f;
  float prev_pv_ = 0.0f;
  float d_ = 0.0f;
  float p_ = 0.0f;
  bool has_prev_ = false;
  bool saturated_ = false;
  float i_band_ = 0.0f;
};

// Feedforward a partir do modelo FOPDT identificado na Fase 1:
//   T(s) - T_amb = K/(tau s + 1) U(s)  =>  u_ff = (SP - T_amb + tau * dSP/dt) / K
// O tempo morto não é invertido (não causal); o PID corrige o resíduo.
struct FopdtModel {
  float k = 0.0f;       // [°C/%]  (0 desativa o feedforward)
  float tau = 0.0f;     // [s]
  float theta = 0.0f;   // [s]
  float t_amb = 25.0f;  // [°C]
};

float fopdtFeedforward(const FopdtModel& m, float sp, float dsp_dt);

}  // namespace roaster
