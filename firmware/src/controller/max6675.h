// Leitura do MAX6675 (termopar tipo K, resolução 0,25 °C, conversão de ~220 ms).
#pragma once
#include <Arduino.h>

class Max6675 {
 public:
  Max6675(uint8_t sck, uint8_t cs, uint8_t so) : sck_(sck), cs_(cs), so_(so) {}
  void begin();

  // Lê a temperatura. Retorna false se o termopar estiver aberto (bit D2) ou se
  // a palavra lida for inválida (ex.: MISO preso em 0xFFFF por falta de alimentação).
  bool read(float& temp_c, bool& open_circuit);

 private:
  uint8_t sck_, cs_, so_;
};
