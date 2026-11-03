#include "dimmer.h"

#include <soc/gpio_struct.h>

#include "config.h"

namespace dimmer {

namespace {

hw_timer_t* g_timer = nullptr;
uint8_t g_gate_pin = 0;
uint32_t g_gate_mask = 0;
roaster::PhaseTiming g_timing;

volatile uint32_t g_ticks_since_zc = 0xFFFF;
volatile uint32_t g_fire_tick = 0;  // 0 = TRIAC desligado
volatile uint32_t g_pulse_left = 0;
volatile bool g_fired = true;
volatile uint32_t g_last_zc_ms = 0;
volatile uint32_t g_zc_count = 0;
uint32_t g_min_zc_ticks = 0;
float g_power = 0.0f;

inline void IRAM_ATTR gateHigh() { GPIO.out_w1ts = g_gate_mask; }
inline void IRAM_ATTR gateLow() { GPIO.out_w1tc = g_gate_mask; }

void IRAM_ATTR onZeroCross() {
  // Ignora repiques do detector dentro do mesmo semiciclo.
  if (g_ticks_since_zc < g_min_zc_ticks) return;
  g_ticks_since_zc = 0;
  g_fired = false;
  g_pulse_left = 0;
  gateLow();
  g_last_zc_ms = millis();
  g_zc_count = g_zc_count + 1;
}

void IRAM_ATTR onTick() {
  const uint32_t t = g_ticks_since_zc + 1;
  g_ticks_since_zc = t;
  if (g_pulse_left) {
    if (--g_pulse_left == 0) gateLow();
    return;
  }
  const uint32_t fire = g_fire_tick;
  if (!g_fired && fire && t >= fire) {
    gateHigh();
    g_fired = true;
    g_pulse_left = cfg::kGatePulseUs / cfg::kDimmerTickUs;
  }
}

}  // namespace

void begin(uint8_t zc_pin, uint8_t gate_pin, float mains_hz) {
  g_gate_pin = gate_pin;
  g_gate_mask = 1u << gate_pin;  // gate precisa estar em GPIO < 32
  pinMode(gate_pin, OUTPUT);
  digitalWrite(gate_pin, LOW);

  g_timing.half_period_us = 1e6f / (2.0f * mains_hz);
  g_min_zc_ticks = static_cast<uint32_t>(0.6f * g_timing.half_period_us / cfg::kDimmerTickUs);

  pinMode(zc_pin, INPUT);
  attachInterrupt(digitalPinToInterrupt(zc_pin), onZeroCross, RISING);

  g_timer = timerBegin(1, 80, true);  // 80 MHz / 80 = 1 MHz
  timerAttachInterrupt(g_timer, onTick, true);
  timerAlarmWrite(g_timer, cfg::kDimmerTickUs, true);
  timerAlarmEnable(g_timer);
}

void setPower(float pct) {
  if (pct < 0.0f) pct = 0.0f;
  
  // O truque de ouro: o limite operacional seguro do timer é 99%
  // Isso evita o cálculo de delay = 0 e o "ponto cego" da interrupção.
  if (pct > 99.0f) pct = 99.0f; 
  
  g_power = pct;
  const uint32_t delay_us = roaster::firingDelayUs(pct, g_timing);
  
  g_fire_tick = delay_us ? (delay_us + cfg::kDimmerTickUs - 1) / cfg::kDimmerTickUs : 0;
}

float power() { return g_power; }
uint32_t lastZeroCrossMs() { return g_last_zc_ms; }
uint32_t zeroCrossCount() { return g_zc_count; }
void setZeroCrossOffsetUs(int32_t us) {
  g_timing.zc_offset_us = us;
  setPower(g_power);
}

}  // namespace dimmer
