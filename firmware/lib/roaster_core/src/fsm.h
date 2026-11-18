// Máquina de Estados Finitos do torrador (RF-06, seção 3.5.3).
//
//  IDLE --START--> PREHEAT --CHARGE--> DRYING --BT>=dry_end--> MAILLARD
//  DRYING: a curva do perfil começa na temperatura de carga e já traz o vale do
//          turning point (ex.: MTMT 155 -> 110 °C aos 75 s). O SP parte da BT medida
//          e converge para a curva com charge_tau_s (só corrige a diferença entre a
//          BT na carga e o início da curva). DRY_END só vale depois do vale da curva.
//  MAILLARD --(armado BT>=fc_arm_temp_c [190 °C] e >=fc_min_pops [2] estalos em fc_window_s [20 s])
//             ou BT>=fallback ou fim da curva--> DEVELOPMENT
//  DEVELOPMENT --DTR alvo | cor alvo (L*, ou matiz se L* desativado, por drop_color_hold_s,
//                confirmada em color_confirm_samples amostras seguidas e só com
//                DTR >= color_min_dtr) | BT máx | DROP--> COOLING
//  COOLING --BT<50 °C--> DONE
//
//  O arme do detector é TRAVADO (latch): uma vez que a BT atinge fc_arm_temp_c na
//  MAILLARD, oscilações de ±1 °C do controle não zeram a contagem de estalos.
//  IDLE --STEP--> STEP_TEST (malha aberta, Fase 1)   IDLE --MANUAL--> MANUAL
//  qualquer estado --falha--> FAULT --RESET (falha eliminada)--> IDLE
//
// A FSM é pura (sem hardware): recebe as entradas de cada ciclo de 1 s e
// devolve o que a malha de controle deve fazer. Isso permite testá-la no PC.
#pragma once
#include <cstddef>
#include <cstdint>

#include "profile.h"
#include "safety.h"

namespace roaster {

enum class State : uint8_t {
  Idle,
  Preheat,
  Drying,
  Maillard,
  Development,
  Cooling,
  Done,
  StepTest,
  Manual,
  Fault,
};

enum class HeaterMode : uint8_t { Off, Pid, OpenLoop };

enum class RoastEvent : uint8_t {
  None,
  Start,
  Charge,
  DryEnd,
  FirstCrack,          // detectado pelo microfone
  FirstCrackFallback,  // marcado por temperatura (detecção falhou)
  Drop,
  CoolEnd,
  Fault,
};

enum class DropReason : uint8_t { None, Dtr, Color, MaxTemp, Manual, Abort };

const char* stateName(State s);
const char* eventName(RoastEvent e);
const char* dropReasonName(DropReason r);

struct FsmInputs {
  float t_s = 0.0f;           // relógio monotônico [s]
  float bt_c = 0.0f;
  size_t pops_in_window = 0;  // estalos nos últimos fc_window_s
  bool color_valid = false;
  float hue_deg = 0.0f;
  Fault fault = Fault::None;
  float l_star = 0.0f;        // CIE L* da câmera (só usado com color_valid)
  // Leitura de cor nova neste ciclo. false = cor repetida (mesma janela da câmera do
  // ciclo anterior, ou janela sem quadro válido): o critério de cor fica pausado,
  // sem somar nem zerar. color_valid = false (câmera muda por kCamStaleMs) zera.
  bool color_fresh = true;

  // Comandos (pulsos de 1 ciclo)
  bool cmd_start = false;
  bool cmd_charge = false;
  bool cmd_drop = false;
  bool cmd_abort = false;
  bool cmd_reset = false;
  bool cmd_step = false;
  bool cmd_manual = false;
  float cmd_pct = 0.0f;  // argumento de STEP/MANUAL
};

struct FsmOutputs {
  State state = State::Idle;
  HeaterMode heater = HeaterMode::Off;
  float sp_c = 0.0f;
  float sp_slope_c_per_s = 0.0f;
  float open_loop_pct = 0.0f;
  float fan_pct = 0.0f;
  bool crack_armed = false;
  bool preheat_ready = false;
  RoastEvent event = RoastEvent::None;
  DropReason drop_reason = DropReason::None;
  float roast_time_s = 0.0f;  // desde CHARGE
  float fc_time_s = -1.0f;    // instante do FC (tempo de torra), -1 se não houve
  float dev_time_s = 0.0f;
  float dtr = 0.0f;
  float color_hold_s = 0.0f;  // tempo acumulado com a cor no alvo (com decaimento)
  uint8_t color_hits = 0;     // amostras novas consecutivas com a cor no alvo
};

struct FsmConfig {
  // Ajuste da torra de 15/11/2026 (lote de 30 g): o início do FC tem estalos espaçados
  // de 5 a 17 s, então 2 estalos numa janela de 20 s homologam o evento sem perder a contagem.
  size_t fc_min_pops = 2;          // estalos (já armado) para homologar o FC
  float fc_window_s = 20.0f;
  float cool_end_c = 50.0f;
  // Pré-aquecido ("pronto" no STATUS) só com a BT a ±preheat_band_c da carga por
  // preheat_settle_s seguidos: carregar logo que a BT cruza o SP pega a câmara ainda sem
  // calor acumulado nas paredes (HTST de 17/11/2026 22:12: carga 5 s após cruzar, vale
  // 3 °C mais fundo e erro de até 7,5 °C na subida; 21 s estável: erro médio 1,78 °C, contra
  // 1,18 °C na HTST anterior, com 53 s estável).
  float preheat_band_c = 1.5f;
  float preheat_settle_s = 60.0f;
  // Transição da carga: SP = curva(t) + (BT_carga − curva(0))·exp(−t/charge_tau_s).
  // Como a curva começa na temperatura de carga, o offset é pequeno (a BT na carga
  // difere poucos graus do pré-aquecimento); a exponencial só evita degrau no erro.
  float charge_tau_s = 20.0f;
  // Proteção contra corte precoce por cor (ensaio de 15/11/2026: sombra/reflexo de um
  // quadro gerou DROP por COLOR 5 s após o FC, com DTR = 0,89 %):
  uint8_t color_confirm_samples = 3;  // amostras de 1 Hz seguidas no alvo (fora zera)
  float color_min_dtr = 0.10f;        // DTR mínimo para aceitar o corte por cor (padrão;
                                      // Profile::color_min_dtr >= 0 sobrepõe)
};

class RoastFsm {
 public:
  explicit RoastFsm(const FsmConfig& cfg = FsmConfig()) : cfg_(cfg) {}

  void setProfile(const Profile& p) { profile_ = p; }
  const Profile& profile() const { return profile_; }
  const FsmConfig& config() const { return cfg_; }

  FsmOutputs step(const FsmInputs& in);
  State state() const { return state_; }

 private:
  void enter(State s, FsmOutputs& out, RoastEvent ev);
  void dropTo(FsmOutputs& out, DropReason r);
  void resetColorHold();
  // SP da curva somado ao offset da carga, no tempo de torra t.
  float chargeBlendedSetpoint(float t) const;
  bool updateColorHold(const FsmInputs& in);

  FsmConfig cfg_;
  Profile profile_;
  State state_ = State::Idle;
  float t_charge_ = 0.0f;
  float t_fc_ = -1.0f;   // relógio absoluto
  float bt_fc_ = 0.0f;
  float charge_offset_ = 0.0f;  // BT na carga − curva(0), decai com charge_tau_s
  float open_loop_pct_ = 0.0f;
  float dev_time_final_ = 0.0f;
  float roast_time_final_ = 0.0f;
  DropReason drop_reason_ = DropReason::None;
  bool fc_armed_ = false;            // latch do arme acústico (só na MAILLARD)
  float preheat_stable_since_ = -1.0f;  // início do trecho com a BT na banda da carga
  float color_hold_s_ = 0.0f;        // tempo acumulado no alvo de cor
  float color_last_t_s_ = -1.0f;     // instante da última avaliação de cor
  uint8_t color_hits_ = 0;           // amostras consecutivas no alvo
};

}  // namespace roaster
