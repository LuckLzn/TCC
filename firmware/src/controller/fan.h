// Motor CC do soprador acionado por ponte H (IN1 = PWM, IN2 = 0 -> um sentido).
// Com L298N: jumper em ENA e PWM em IN1, ou tire o jumper e ligue o PWM em ENA
// (nesse caso ajuste kFanIn1 para o pino ligado a ENA e mantenha IN1/IN2 fixos).
#pragma once
#include <Arduino.h>

namespace fan {

void begin(uint8_t in1, uint8_t in2);
void setDuty(float pct);  // 0..100 %
float duty();

}  // namespace fan
