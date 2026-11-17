#include "fsm.h"

namespace roaster {

const char* stateName(State s) {
  switch (s) {
    case State::Idle: return "IDLE";
    case State::Preheat: return "PREHEAT";
    case State::Drying: return "DRYING";
    case State::Maillard: return "MAILLARD";
    case State::Development: return "DEVELOPMENT";
    case State::Cooling: return "COOLING";
    case State::Done: return "DONE";
    case State::StepTest: return "STEP_TEST";
    case State::Manual: return "MANUAL";
    case State::Fault: return "FAULT";
  }
  return "?";
}

const char* eventName(RoastEvent e) {
  switch (e) {
    case RoastEvent::None: return "";
    case RoastEvent::Start: return "START";
    case RoastEvent::Charge: return "CHARGE";
    case RoastEvent::TurningPoint: return "TP";
    case RoastEvent::DryEnd: return "DRY_END";
    case RoastEvent::FirstCrack: return "FC";
    case RoastEvent::FirstCrackFallback: return "FC_FALLBACK";
    case RoastEvent::Drop: return "DROP";
    case RoastEvent::CoolEnd: return "COOL_END";
    case RoastEvent::Fault: return "FAULT";
  }
  return "?";
}

const char* dropReasonName(DropReason r) {
  switch (r) {
    case DropReason::None: return "";
    case DropReason::Dtr: return "DTR";
    case DropReason::Color: return "COLOR";
    case DropReason::MaxTemp: return "MAX_TEMP";
    case DropReason::Manual: return "MANUAL";
    case DropReason::Abort: return "ABORT";
  }
  return "?";
}

void RoastFsm::enter(State s, FsmOutputs& out, RoastEvent ev) {
  if (s != state_) {
    // Arme e debounce de cor nunca atravessam uma troca de estado.
    fc_armed_ = false;
    resetColorHold();
  }
  state_ = s;
  if (ev != RoastEvent::None) out.event = ev;
}

void RoastFsm::dropTo(FsmOutputs& out, DropReason r) {
  drop_reason_ = r;
  out.drop_reason = r;
  enter(State::Cooling, out, r == DropReason::Abort ? RoastEvent::None : RoastEvent::Drop);
}

void RoastFsm::markTurningPoint(const FsmInputs& in) {
  tp_done_ = true;
  t_tp_ = in.t_s;
  tp_offset_ = in.bt_c - profile_.setpoint(in.t_s - t_charge_);
}

float RoastFsm::anchoredSetpoint(float t_abs, float t, float* slope) const {
  float sp = profile_.setpoint(t);
  float ds = profile_.setpointSlope(t);
  if (tp_done_ && cfg_.tp_merge_s > 0.0f) {
    const float since = t_abs - t_tp_;
    if (since < cfg_.tp_merge_s) {
      const float w = 1.0f - (since > 0.0f ? since : 0.0f) / cfg_.tp_merge_s;
      sp += tp_offset_ * w;
      ds -= tp_offset_ / cfg_.tp_merge_s;
    }
  }
  if (slope) *slope = ds;
  return sp;
}

void RoastFsm::resetColorHold() {
  color_hold_s_ = 0.0f;
  color_last_t_s_ = -1.0f;
  color_hits_ = 0;
}

// Critério de cor da DEVELOPMENT. Prioridade exclusiva: L* quando configurado,
// matiz só como fallback. Cada amostra no alvo soma o intervalo desde a anterior
// (a 1 Hz, N quadros no alvo = N s, como contado no log). Fora do alvo o tempo
// zera (drop_color_decay = 0) ou decai drop_color_decay s por segundo. Câmera
// inválida sempre zera. Corta quando o acumulado atinge drop_color_hold_s E as
// últimas color_confirm_samples amostras novas estão todas no alvo (uma amostra
// fora ou câmera inválida zera essa contagem, mesmo com decaimento ativo).
// Leitura repetida (color_fresh = false) pausa tudo: não soma tempo nem amostra.
bool RoastFsm::updateColorHold(const FsmInputs& in) {
  float dt = color_last_t_s_ < 0.0f ? 1.0f : in.t_s - color_last_t_s_;
  if (dt < 0.0f) dt = 0.0f;
  if (dt > 2.0f) dt = 2.0f;  // lacuna longa não vira tempo "no alvo" de uma vez
  color_last_t_s_ = in.t_s;
  if (in.color_valid && !in.color_fresh) return false;  // pausa: estado de cor preservado

  bool enabled = true, hit = false;
  if (profile_.drop_l_star > 0.0f) {
    hit = in.l_star > 0.0f && in.l_star <= profile_.drop_l_star;
  } else if (profile_.drop_hue_deg > 0.0f) {
    hit = in.hue_deg <= profile_.drop_hue_deg;
  } else {
    enabled = false;
  }

  if (!enabled || !in.color_valid) {
    color_hold_s_ = 0.0f;
    color_hits_ = 0;
    return false;
  }
  if (hit) {
    color_hold_s_ += dt;
    if (color_hits_ < 255) ++color_hits_;
  } else {
    color_hold_s_ = profile_.drop_color_decay > 0.0f
                        ? color_hold_s_ - profile_.drop_color_decay * dt
                        : 0.0f;
    if (color_hold_s_ < 0.0f) color_hold_s_ = 0.0f;
    color_hits_ = 0;
  }
  return hit && color_hold_s_ >= profile_.drop_color_hold_s &&
         color_hits_ >= cfg_.color_confirm_samples;
}

FsmOutputs RoastFsm::step(const FsmInputs& in) {
  FsmOutputs out;
  const bool roasting = state_ == State::Drying || state_ == State::Maillard ||
                        state_ == State::Development;
  const bool active = roasting || state_ == State::Preheat || state_ == State::StepTest ||
                      state_ == State::Manual;

  // 1) Falha tem prioridade absoluta.
  if (in.fault != Fault::None && state_ != State::Fault) {
    enter(State::Fault, out, RoastEvent::Fault);
  } else if (state_ == State::Fault) {
    if (in.cmd_reset && in.fault == Fault::None) enter(State::Idle, out, RoastEvent::None);
  } else if (in.cmd_abort && active) {
    dropTo(out, DropReason::Abort);
  } else {
    // 2) Transições normais.
    switch (state_) {
      case State::Idle:
      case State::Done:
        if (in.cmd_start && profile_.valid()) {
          t_fc_ = -1.0f;
          t_tp_ = -1.0f;
          tp_done_ = false;
          tp_offset_ = 0.0f;
          fc_armed_ = false;
          resetColorHold();
          drop_reason_ = DropReason::None;
          dev_time_final_ = roast_time_final_ = 0.0f;
          enter(State::Preheat, out, RoastEvent::Start);
        } else if (in.cmd_step) {
          open_loop_pct_ = in.cmd_pct;
          enter(State::StepTest, out, RoastEvent::None);
        } else if (in.cmd_manual) {
          open_loop_pct_ = in.cmd_pct;
          enter(State::Manual, out, RoastEvent::None);
        } else if (in.cmd_reset) {
          enter(State::Idle, out, RoastEvent::None);
        }
        break;

      case State::Preheat:
        if (in.cmd_charge) {
          t_charge_ = in.t_s;
          tp_done_ = false;
          t_tp_ = -1.0f;
          tp_offset_ = 0.0f;
          bt_min_ = in.bt_c;
          enter(State::Drying, out, RoastEvent::Charge);
        }
        break;

      case State::Drying: {
        const float since_charge = in.t_s - t_charge_;
        if (!tp_done_ && in.bt_c < bt_min_) bt_min_ = in.bt_c;
        if (in.cmd_drop) {
          dropTo(out, DropReason::Manual);
        } else if (in.bt_c >= profile_.dry_end_temp_c) {
          if (!tp_done_) markTurningPoint(in);  // BT já alta: sem fase de espera
          enter(State::Maillard, out, RoastEvent::DryEnd);
        } else if (!tp_done_ && ((since_charge >= cfg_.tp_min_s &&
                                  in.bt_c >= bt_min_ + cfg_.tp_rise_c) ||
                                 since_charge >= cfg_.tp_max_s)) {
          markTurningPoint(in);
          out.event = RoastEvent::TurningPoint;
        }
        break;
      }

      case State::Maillard: {
        if (in.bt_c >= profile_.fc_arm_temp_c) fc_armed_ = true;  // latch
        if (in.cmd_drop) {
          dropTo(out, DropReason::Manual);
        } else if (fc_armed_ && in.pops_in_window >= cfg_.fc_min_pops) {
          t_fc_ = in.t_s;
          bt_fc_ = in.bt_c;
          enter(State::Development, out, RoastEvent::FirstCrack);
        } else if (in.bt_c >= profile_.fc_fallback_temp_c ||
                   in.t_s - t_charge_ >= profile_.endTime()) {
          // Fallback: temperatura limite ou fim da curva sem estalos homologados.
          t_fc_ = in.t_s;
          bt_fc_ = in.bt_c;
          enter(State::Development, out, RoastEvent::FirstCrackFallback);
        }
        break;
      }

      case State::Development: {
        const float t_fc_roast = t_fc_ - t_charge_;
        const float dev = in.t_s - t_fc_;

        // Trava de desenvolvimento mínimo: a cor continua sendo acompanhada, mas só
        // pode encerrar a torra depois de DTR >= color_min_dtr.
        const float roast_t = in.t_s - t_charge_;
        const float dtr_now = roast_t > 0.0f ? dev / roast_t : 0.0f;
        const bool color_drop = updateColorHold(in) && dtr_now >= cfg_.color_min_dtr;
        out.color_hold_s = color_hold_s_;
        out.color_hits = color_hits_;

        if (in.cmd_drop) {
          dropTo(out, DropReason::Manual);
        } else if (dev >= developmentTimeForDtr(t_fc_roast, profile_.dtr_target)) {
          dropTo(out, DropReason::Dtr);
        } else if (color_drop) {
          dropTo(out, DropReason::Color);
        } else if (in.bt_c >= profile_.drop_max_bt_c) {
          dropTo(out, DropReason::MaxTemp);
        }
        break;
      }

      case State::StepTest:
      case State::Manual:
        if (in.cmd_step || in.cmd_manual) open_loop_pct_ = in.cmd_pct;
        break;

      case State::Cooling:
        if (in.bt_c < cfg_.cool_end_c) enter(State::Done, out, RoastEvent::CoolEnd);
        break;

      case State::Fault:
        break;
    }
  }

  // Saída da torra (DROP, corte manual ou ABORT): congela os tempos do lote.
  if (roasting && state_ != State::Drying && state_ != State::Maillard &&
      state_ != State::Development) {
    roast_time_final_ = in.t_s - t_charge_;
    dev_time_final_ = t_fc_ >= 0.0f ? in.t_s - t_fc_ : 0.0f;
  }

  // 3) Saídas do estado corrente.
  out.state = state_;
  out.drop_reason = drop_reason_;
  switch (state_) {
    case State::Preheat:
      out.heater = HeaterMode::Pid;
      out.sp_c = profile_.charge_temp_c;
      out.fan_pct = profile_.fan_roast_pct;
      out.preheat_ready = in.bt_c >= profile_.charge_temp_c - cfg_.preheat_band_c;
      break;

    case State::Drying:
    case State::Maillard: {
      const float t = in.t_s - t_charge_;
      // Até o TP: potência do pré-aquecimento mantida; o SP mostrado é a curva.
      out.heater = tp_done_ ? HeaterMode::Pid : HeaterMode::Hold;
      out.sp_c = anchoredSetpoint(in.t_s, t, &out.sp_slope_c_per_s);
      out.fan_pct = profile_.fan_roast_pct;
      out.crack_armed = state_ == State::Maillard && fc_armed_;
      out.roast_time_s = t;
      break;
    }

    case State::Development: {
      // Segmento reativo: SP re-ancorado na BT do instante do FC, subindo no RoR alvo.
      const float dev = in.t_s - t_fc_;
      const float slope = profile_.dev_ror_c_per_min / 60.0f;
      float sp = bt_fc_ + slope * dev;
      if (sp > profile_.drop_max_bt_c) sp = profile_.drop_max_bt_c;
      out.heater = HeaterMode::Pid;
      out.sp_c = sp;
      out.sp_slope_c_per_s = sp < profile_.drop_max_bt_c ? slope : 0.0f;
      out.fan_pct = profile_.fan_roast_pct;
      out.roast_time_s = in.t_s - t_charge_;
      out.dev_time_s = dev;
      break;
    }

    case State::StepTest:
    case State::Manual:
      out.heater = HeaterMode::OpenLoop;
      out.open_loop_pct = open_loop_pct_;
      out.fan_pct = profile_.fan_roast_pct;
      break;

    case State::Cooling:
      out.fan_pct = profile_.fan_cool_pct;
      out.roast_time_s = roast_time_final_;
      out.dev_time_s = dev_time_final_;
      break;

    case State::Fault:
      out.fan_pct = 100.0f;  // ventila para retirar calor da câmara
      break;

    case State::Done:
      out.roast_time_s = roast_time_final_;
      out.dev_time_s = dev_time_final_;
      break;

    case State::Idle:
      break;
  }

  if (t_fc_ >= 0.0f) out.fc_time_s = t_fc_ - t_charge_;
  if (t_tp_ >= 0.0f) out.tp_time_s = t_tp_ - t_charge_;
  if (out.roast_time_s > 0.0f) out.dtr = out.dev_time_s / out.roast_time_s;
  return out;
}

}  // namespace roaster
