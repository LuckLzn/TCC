// Controle de potência da resistência por ângulo de fase (seção 3.4.5).
//
// Um timer de hardware gera um "tick" a cada 50 µs. A interrupção de passagem
// por zero zera a contagem; quando a contagem atinge o atraso calculado para a
// potência pedida, o gate do TRIAC recebe um pulso de 100 µs.
#pragma once
#include <Arduino.h>

#include "phase_angle.h"

namespace dimmer {

// Teto operacional de potência [%]. O PID usa o mesmo valor como out_max.
constexpr float kMaxPowerPct = 99.0f;

void begin(uint8_t zc_pin, uint8_t gate_pin, float mains_hz);

// Potência de 0 a 100 % (linear em potência, ver phase_angle.h).
void setPower(float pct);
float power();

// Diagnóstico / segurança
uint32_t lastZeroCrossMs();
uint32_t zeroCrossCount();
void setZeroCrossOffsetUs(int32_t us);  // compensa o atraso do detector do módulo

}  // namespace dimmer
