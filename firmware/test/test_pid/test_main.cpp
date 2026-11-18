#include <unity.h>

#include "pid.h"

using namespace roaster;

void setUp() {}
void tearDown() {}

static PidConfig cfg(float kp, float ki, float kd) {
  PidConfig c;
  c.gains = {kp, ki, kd};
  return c;
}

void test_proportional_only() {
  Pid pid(cfg(2.0f, 0.0f, 0.0f));
  pid.reset(100.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 20.0f, pid.update(110.0f, 100.0f));
}

void test_output_is_clamped() {
  Pid pid(cfg(10.0f, 0.0f, 0.0f));
  pid.reset(0.0f);
  TEST_ASSERT_EQUAL_FLOAT(100.0f, pid.update(50.0f, 0.0f));
  TEST_ASSERT_TRUE(pid.saturated());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(0.0f, 50.0f));
}

void test_integral_accumulates_ki_ts_e() {
  Pid pid(cfg(0.0f, 0.5f, 0.0f));
  pid.reset(0.0f);
  pid.update(2.0f, 0.0f);  // I = 0.5*1*2 = 1
  pid.update(2.0f, 0.0f);  // I = 2
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, pid.integral());
}

void test_anti_windup_stops_integration_when_saturated() {
  Pid pid(cfg(1.0f, 1.0f, 0.0f));
  pid.reset(0.0f);
  for (int i = 0; i < 100; ++i) pid.update(200.0f, 0.0f);  // erro enorme e persistente
  // Sem anti-windup o integral seria 20000. Com clamping ele para de crescer
  // assim que P + I passa do limite.
  TEST_ASSERT_TRUE(pid.integral() <= 100.0f);
  // Quando o erro inverte, a saída sai da saturação quase imediatamente.
  const float u = pid.update(0.0f, 10.0f);
  TEST_ASSERT_TRUE(u < 100.0f);
}

void test_derivative_on_measurement_has_no_setpoint_kick() {
  Pid pid(cfg(0.0f, 0.0f, 5.0f));
  pid.reset(100.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(100.0f, 100.0f));
  // Degrau no SP não gera derivada...
  TEST_ASSERT_EQUAL_FLOAT(0.0f, pid.update(150.0f, 100.0f));
  // ...mas a subida da medição gera ação negativa: -Kd * dPV/dt = -5 * 2 = -10 (saturada em 0).
  PidConfig c = cfg(0.0f, 0.0f, 5.0f);
  c.out_min = -100.0f;
  Pid pid2(c);
  pid2.reset(100.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -10.0f, pid2.update(100.0f, 102.0f));
}

void test_feedforward_is_added() {
  Pid pid(cfg(1.0f, 0.0f, 0.0f));
  pid.reset(100.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 45.0f, pid.update(105.0f, 100.0f, 40.0f));
}

void test_fopdt_feedforward() {
  FopdtModel m;
  m.k = 2.0f;
  m.tau = 60.0f;
  m.t_amb = 25.0f;
  // (125 - 25 + 60*0.1) / 2 = 53
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 53.0f, fopdtFeedforward(m, 125.0f, 0.1f));
  m.k = 0.0f;
  TEST_ASSERT_EQUAL_FLOAT(0.0f, fopdtFeedforward(m, 125.0f, 0.1f));
}

void test_integral_band_freezes_integral_far_from_setpoint() {
  Pid pid(cfg(0.0f, 0.5f, 0.0f));
  pid.reset(0.0f);
  pid.setIntegralBand(8.0f);
  pid.update(20.0f, 0.0f);  // |e| = 20 > 8: congela
  pid.update(-20.0f, 0.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, pid.integral());
  pid.update(8.0f, 0.0f);   // |e| = 8: integra (I = 4)
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.0f, pid.integral());
  pid.update(30.0f, 0.0f);  // fora da banda: mantém, não zera
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 4.0f, pid.integral());
  pid.setIntegralBand(0.0f);  // sem banda: volta a integrar sempre
  pid.update(30.0f, 0.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 19.0f, pid.integral());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_proportional_only);
  RUN_TEST(test_output_is_clamped);
  RUN_TEST(test_integral_accumulates_ki_ts_e);
  RUN_TEST(test_anti_windup_stops_integration_when_saturated);
  RUN_TEST(test_derivative_on_measurement_has_no_setpoint_kick);
  RUN_TEST(test_feedforward_is_added);
  RUN_TEST(test_fopdt_feedforward);
  RUN_TEST(test_integral_band_freezes_integral_far_from_setpoint);
  return UNITY_END();
}
