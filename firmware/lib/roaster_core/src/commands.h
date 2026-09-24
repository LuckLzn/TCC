// Comandos recebidos pela USB serial.
//
// Duas famílias convivem na mesma porta:
//  - protocolo TC4 usado pelo Artisan Scope (READ, CHAN, UNITS, FILT, OT1, OT2);
//  - comandos próprios do torrador (MODE, START, CHARGE, DROP, STEP, GAINS ...).
// Separador de argumentos: ';' (padrão TC4). Maiúsculas/minúsculas são ignoradas.
#pragma once
#include <cstddef>

namespace roaster {

enum class CmdType {
  None,
  Unknown,
  // TC4 / Artisan
  Read,
  Chan,
  Units,
  Filt,
  Ot1,  // potência da resistência em modo manual [%]
  Ot2,  // PWM do soprador [%]
  // Torrador
  Mode,     // MODE;LOG | MODE;ARTISAN
  Start,    // START;<perfil>  -> pré-aquecimento
  Charge,   // grãos colocados na câmara
  Drop,     // corte manual
  Abort,    // interrompe e resfria
  Reset,    // volta a IDLE (limpa falha se seguro)
  Step,     // STEP;<pct>  ensaio ao degrau em malha aberta (Fase 1)
  Manual,   // MANUAL;<pct> potência fixa sem PID
  Fan,      // FAN;<pct>
  Gains,    // GAINS;kp;ki;kd
  Model,    // MODEL;K;tau;theta;Tamb  (feedforward)
  Crack,    // CRACK;threshold;band_over_low
  ZcOffset, // ZCOFF;<us> atraso do detector de zero do módulo dimmer
  Save,     // grava configuração na NVS
  Status,   // imprime configuração
  Help,
};

struct Command {
  static constexpr size_t kMaxArgs = 4;
  CmdType type = CmdType::None;
  float args[kMaxArgs] = {};
  size_t nargs = 0;
  char text[16] = {};  // 1º argumento como texto (nome do perfil, modo, unidades...)
};

bool parseCommand(const char* line, Command& out);

// Resposta ao READ do TC4: "amb,ch1,ch2,ch3,ch4\n".
size_t formatTc4Read(float ambient, const float* channels, size_t n, char* buf, size_t len);

}  // namespace roaster
