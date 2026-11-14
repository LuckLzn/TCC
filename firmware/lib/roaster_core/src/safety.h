// Monitor de segurança (RNF-03). As falhas são travadas (latch): uma vez
// detectadas, a resistência só volta a ser liberada após RESET e com a causa
// eliminada.
#pragma once
#include <cstdint>

namespace roaster {

enum class Fault : uint8_t {
  None = 0,
  OverTemp,     // BT acima do limite absoluto
  TcOpen,       // MAX6675 sinalizou termopar desconectado (bit D2)
  TcStale,      // nenhuma leitura válida do termopar há muito tempo
  NoZeroCross,  // resistência comandada mas sem pulsos de passagem por zero
  FanLow,       // resistência ligada com soprador abaixo do mínimo (queima a resistência)
};

const char* faultName(Fault f);

struct SafetyConfig {
  float max_bt_c = 250.0f;
  float clear_margin_c = 20.0f;      // só libera RESET abaixo de max_bt - margem
  uint32_t tc_stale_ms = 3000;
  uint32_t zc_timeout_ms = 500;
  float min_fan_for_heat_pct = 40.0f;
  uint32_t fan_grace_ms = 3000;      // tolerância para a partida do motor
};

struct SafetyInputs {
  uint32_t now_ms = 0;
  float bt_c = 0.0f;
  bool tc_open = false;
  uint32_t last_tc_ok_ms = 0;
  float heater_pct = 0.0f;      // potência que se pretende aplicar
  uint32_t last_zc_ms = 0;
  float fan_pct = 0.0f;
};

class SafetyMonitor {
 public:
  explicit SafetyMonitor(const SafetyConfig& cfg = SafetyConfig()) : cfg_(cfg) {}
  void configure(const SafetyConfig& cfg) { cfg_ = cfg; }
  const SafetyConfig& config() const { return cfg_; }

  // Avalia as regras; retorna a falha ativa (travada).
  Fault check(const SafetyInputs& in);
  // Tenta limpar a falha. Só funciona se a condição de risco já não existir.
  bool clear(const SafetyInputs& in);
  Fault active() const { return active_; }

 private:
  Fault evaluate(const SafetyInputs& in);
  SafetyConfig cfg_;
  Fault active_ = Fault::None;
  uint32_t fan_low_since_ms_ = 0;
  uint32_t overtemp_grace_ms = 1500;
  bool fan_low_ = false;
  bool overtemp_pending_ = false;
  uint32_t overtemp_since_ms_ = 0;
};

}  // namespace roaster
