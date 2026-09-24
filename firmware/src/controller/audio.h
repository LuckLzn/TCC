// Aquisição contínua do microfone pelo ADC1 via I2S/DMA (modo ADC interno do ESP32).
//
// O modo I2S-ADC amostra com período exato (DMA), ao contrário de analogRead()
// em laço. Observação: em alguns lotes de ESP32 a taxa real no modo ADC sai
// diferente da configurada. O firmware mede a taxa efetiva (amostras lidas por
// segundo) e a mostra no comando STATUS; confira antes da Fase 2.
#pragma once
#include <Arduino.h>

namespace audio {

bool begin(uint32_t sample_rate);
// Lê exatamente n amostras (bloqueia até completar). Saída centrada em zero.
bool readBlock(float* out, size_t n);

}  // namespace audio
