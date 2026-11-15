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
    color_since_s_ = -1.0f;
  }
  state_ = s;
  if (ev != RoastEvent::None) out.event = ev;
}

void RoastFsm::dropTo(FsmOutputs& out, DropReason r) {
  drop_reason_ = r;
  out.drop_reason = r;
  enter(State::Cooling, out, r == DropReason::Abort ? RoastEvent::None : RoastEvent::Drop);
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
          fc_armed_ = false;
          color_since_s_ = -1.0f;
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
          enter(State::Drying, out, RoastEvent::Charge);
        }
        break;

      case State::Drying:
        if (in.cmd_drop) {
          dropTo(out, DropReason::Manual);
        } else if (in.bt_c >= profile_.dry_end_temp_c) {
          enter(State::Maillard, out, RoastEvent::DryEnd);
        }
        break;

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

        // Critério de cor com debounce: precisa ficar atendido, com câmera válida,
        // por drop_color_hold_s segundos seguidos. Qualquer amostra fora do alvo ou
        // inválida reinicia a contagem.
        const bool use_l = profile_.drop_l_star > 0.0f;
        const bool use_h = profile_.drop_hue_deg > 0.0f;
        bool color_hit = false;
        if ((use_l || use_h) && in.color_valid && in.l_star > 0.0f) {
          color_hit = (!use_l || in.l_star <= profile_.drop_l_star) &&
                      (!use_h || in.hue_deg <= profile_.drop_hue_deg);
        }
        if (!color_hit) {
          color_since_s_ = -1.0f;
        } else if (color_since_s_ < 0.0f) {
          color_since_s_ = in.t_s;
        }
        const bool color_drop =
            color_hit && in.t_s - color_since_s_ >= profile_.drop_color_hold_s;
        out.color_hold_s = color_hit ? in.t_s - color_since_s_ : 0.0f;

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
      out.heater = HeaterMode::Pid;
      out.sp_c = profile_.setpoint(t);
      out.sp_slope_c_per_s = profile_.setpointSlope(t);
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
  if (out.roast_time_s > 0.0f) out.dtr = out.dev_time_s / out.roast_time_s;
  return out;
}

}  // namespace roaster
