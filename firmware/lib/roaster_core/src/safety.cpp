#include "safety.h"

namespace roaster {

const char* faultName(Fault f) {
  switch (f) {
    case Fault::None: return "NONE";
    case Fault::OverTemp: return "OVERTEMP";
    case Fault::TcOpen: return "TC_OPEN";
    case Fault::TcStale: return "TC_STALE";
    case Fault::NoZeroCross: return "NO_ZERO_CROSS";
    case Fault::FanLow: return "FAN_LOW";
  }
  return "?";
}

Fault SafetyMonitor::evaluate(const SafetyInputs& in) {
  if (in.tc_open) return Fault::TcOpen;
  if (in.now_ms - in.last_tc_ok_ms > cfg_.tc_stale_ms) return Fault::TcStale;

  // Ignora pico espúrio de SPI (>= 450 °C) sem resetar o temporizador caso já esteja pendente
  if (in.bt_c < 450.0f) {
    if (in.bt_c > cfg_.max_bt_c) {
      if (!overtemp_pending_) {
        overtemp_pending_ = true;
        overtemp_since_ms_ = in.now_ms;
      }
      if (overtemp_pending_ && (in.now_ms - overtemp_since_ms_ >= overtemp_grace_ms )) {
        return Fault::OverTemp;
      }
    } else {
      overtemp_pending_ = false;
    }
  }

  const bool heating = in.heater_pct > 0.5f;
  if (heating && in.now_ms - in.last_zc_ms > cfg_.zc_timeout_ms) return Fault::NoZeroCross;

  if (heating && in.fan_pct < cfg_.min_fan_for_heat_pct) {
    if (!fan_low_) {
      fan_low_ = true;
      fan_low_since_ms_ = in.now_ms;
    }
    if (in.now_ms - fan_low_since_ms_ > cfg_.fan_grace_ms) return Fault::FanLow;
  } else {
    fan_low_ = false;
  }
  return Fault::None;
}

Fault SafetyMonitor::check(const SafetyInputs& in) {
  const Fault f = evaluate(in);
  if (active_ == Fault::None && f != Fault::None) active_ = f;
  return active_;
}

bool SafetyMonitor::clear(const SafetyInputs& in) {
  SafetyInputs probe = in;
  probe.heater_pct = 0.0f;  // ao limpar, a resistência está desligada
  fan_low_ = false;
  overtemp_pending_ = false;
  if (evaluate(probe) != Fault::None) return false;
  if (in.bt_c > cfg_.max_bt_c - cfg_.clear_margin_c) return false;
  active_ = Fault::None;
  return true;
}

}  // namespace roaster
