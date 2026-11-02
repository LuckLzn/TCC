// Motor CC do soprador acionado por driver TIL111 + IRLZ44N
#pragma once
#include <Arduino.h>

namespace fan {

void begin(uint8_t in1);
void setDuty(float pct);  // 0..100 %
float duty();

}  // namespace fan
