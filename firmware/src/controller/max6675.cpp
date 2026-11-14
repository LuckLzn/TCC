#include "max6675.h"

namespace {
constexpr float kMaxStepC = 15.0f;        // salto máximo plausível entre leituras (Ts = 1 s)
constexpr uint8_t kMaxConsecRejects = 2;  // na 3ª consecutiva o valor é aceito (mudança real)
constexpr uint8_t kOpenConfirm = 2;       // D2 em 2 leituras seguidas = termopar aberto
}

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

  raw_ = v;

  open_circuit = false;
  if (v & 0x0004) {
    if (open_cnt_ < kOpenConfirm) open_cnt_++;
    open_circuit = open_cnt_ >= kOpenConfirm;
    rejects_++;
    return false;
  }
  open_cnt_ = 0;
  if (v & 0x8002) { rejects_++; return false; }  // bits fixos corrompidos

  const float t = static_cast<float>(v >> 3) * 0.25f;
  if (have_ && fabsf(t - last_c_) > kMaxStepC && spikes_ < kMaxConsecRejects) {
    spikes_++;
    rejects_++;
    return false;  // salto impossível: descarta
  }
  spikes_ = 0;
  have_ = true;
  last_c_ = t;
  temp_c = t;
  return true;

}
