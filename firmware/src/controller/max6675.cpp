#include "max6675.h"

void Max6675::begin() {
  pinMode(cs_, OUTPUT);
  pinMode(sck_, OUTPUT);
  pinMode(so_, INPUT);
  digitalWrite(cs_, HIGH);
  digitalWrite(sck_, LOW);
}

bool Max6675::read(float& temp_c, bool& open_circuit) {
  uint16_t v = 0;
  digitalWrite(cs_, LOW);
  delayMicroseconds(10);
  for (int i = 15; i >= 0; --i) {
    digitalWrite(sck_, LOW);
    delayMicroseconds(5);
    if (digitalRead(so_)) v |= (1u << i);
    digitalWrite(sck_, HIGH);
    delayMicroseconds(5);
  }
  digitalWrite(sck_, LOW);
  digitalWrite(cs_, HIGH);  // inicia nova conversão

  open_circuit = (v & 0x0004) != 0;
  // D15 é sempre 0 e D1 (ID) é sempre 0 num MAX6675 saudável.
  if (open_circuit || (v & 0x8002) != 0) return false;
  temp_c = static_cast<float>(v >> 3) * 0.25f;
  return true;
}
