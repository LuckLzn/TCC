// Máquina de Estados Finitos do torrador (RF-06, seção 3.5.3).
//
//  IDLE --START--> PREHEAT --CHARGE--> DRYING --BT>=dry_end--> MAILLARD
//  DRYING: até o turning point (TP) a resistência fica na potência do fim do
//          pré-aquecimento (HeaterMode::Hold); no TP o SP é re-ancorado na BT medida
//          e converge para a curva em tp_merge_s. Assim o controle não corta o
//          aquecimento logo após a carga, quando a BT ainda lê o ar quente.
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

// Hold: manter a última potência aplicada (pré-aquecimento -> turning point).
enum class HeaterMode : uint8_t { Off, Pid, OpenLoop, Hold };

enum class RoastEvent : uint8_t {
  None,
  Start,
  Charge,
  TurningPoint,        // BT parou de cair após a carga: PID assume, SP re-ancorado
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
  float tp_time_s = -1.0f;    // instante do TP (tempo de torra), -1 se ainda não houve
  float color_hold_s = 0.0f;  // tempo acumulado com a cor no alvo (com decaimento)
  uint8_t color_hits = 0;     // amostras novas consecutivas com a cor no alvo
};

struct FsmConfig {
  // Ajuste da torra de 15/11/2026 (lote de 30 g): o início do FC tem estalos espaçados
  // de 5 a 17 s, então 2 estalos numa janela de 20 s homologam o evento sem perder a contagem.
  size_t fc_min_pops = 2;          // estalos (já armado) para homologar o FC
  float fc_window_s = 20.0f;
  float cool_end_c = 50.0f;
  float preheat_band_c = 3.0f;     // tolerância para considerar pré-aquecido
  // Turning point (torra de 16/11/2026: BT caiu de 153 para 120,5 °C em 44 s com o SP
  // em 100-115 °C, e o PID zerou a resistência por 17 s logo após a carga).
  float tp_min_s = 10.0f;    // não procura o TP antes disso (leitura ainda caindo)
  float tp_rise_c = 1.0f;    // TP = BT subiu isto acima do mínimo desde a carga
  float tp_max_s = 90.0f;    // sem TP até aqui: assume o TP (protege contra sensor travado)
  float tp_merge_s = 90.0f;  // tempo para o SP re-ancorado convergir para a curva
  // Proteção contra corte precoce por cor (ensaio de 15/11/2026: sombra/reflexo de um
  // quadro gerou DROP por COLOR 5 s após o FC, com DTR = 0,89 %):
  uint8_t color_confirm_samples = 3;  // amostras de 1 Hz seguidas no alvo (fora zera)
  float color_min_dtr = 0.10f;        // DTR mínimo para aceitar o corte por cor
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
  void markTurningPoint(const FsmInputs& in);
  // SP da curva com o offset do TP (e sua derivada), no tempo de torra t.
  float anchoredSetpoint(float t_abs, float t, float* slope) const;
  bool updateColorHold(const FsmInputs& in);

  FsmConfig cfg_;
  Profile profile_;
  State state_ = State::Idle;
  float t_charge_ = 0.0f;
  float t_fc_ = -1.0f;   // relógio absoluto
  float bt_fc_ = 0.0f;
  bool tp_done_ = false;
  float bt_min_ = 0.0f;      // mínimo da BT desde a carga (busca do TP)
  float t_tp_ = -1.0f;       // relógio absoluto do TP
  float tp_offset_ = 0.0f;   // BT(TP) - curva(TP), decai até 0 em tp_merge_s
  float open_loop_pct_ = 0.0f;
  float dev_time_final_ = 0.0f;
  float roast_time_final_ = 0.0f;
  DropReason drop_reason_ = DropReason::None;
  bool fc_armed_ = false;            // latch do arme acústico (só na MAILLARD)
  float color_hold_s_ = 0.0f;        // tempo acumulado no alvo de cor
  float color_last_t_s_ = -1.0f;     // instante da última avaliação de cor
  uint8_t color_hits_ = 0;           // amostras consecutivas no alvo
};

}  // namespace roaster
