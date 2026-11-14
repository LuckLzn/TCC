// Leitura do MAX6675 (termopar tipo K, resolução 0,25 °C, conversão de ~220 ms).
#pragma once
#include <Arduino.h>

class Max6675 {
 public:
  Max6675(uint8_t sck, uint8_t cs, uint8_t so) : sck_(sck), cs_(cs), so_(so) {}
  void begin();

  // false = amostra inválida ou rejeitada (ruído, salto implausível).
  // open_circuit só vira true com D2 confirmado em 2 leituras seguidas.
  bool read(float& temp_c, bool& open_circuit);

  uint16_t lastRaw() const { return raw_; }     // última palavra crua, para diagnóstico
  uint32_t rejects() const { return rejects_; } // amostras descartadas desde o boot

 private:
  uint8_t sck_, cs_, so_;
  bool have_ = false;
  float last_c_ = 0.0f;
  uint8_t spikes_ = 0, open_cnt_ = 0;
  uint16_t raw_ = 0;
  uint32_t rejects_ = 0;
};