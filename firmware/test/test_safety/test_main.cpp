#include <unity.h>

#include "safety.h"

using namespace roaster;

void setUp() {}
void tearDown() {}

static SafetyInputs ok(uint32_t now) {
  SafetyInputs in;
  in.now_ms = now;
  in.bt_c = 150.0f;
  in.last_tc_ok_ms = now;
  in.last_zc_ms = now;
  in.heater_pct = 50.0f;
  in.fan_pct = 85.0f;
  return in;
}

void test_normal_operation_has_no_fault() {
  SafetyMonitor m;
  TEST_ASSERT_TRUE(m.check(ok(1000)) == Fault::None);
}

void test_overtemp_latches_until_cooled_and_reset() {
  SafetyMonitor m;
  SafetyInputs in = ok(1000);
  in.bt_c = 251.0f;
  TEST_ASSERT_TRUE(m.check(in) == Fault::OverTemp);
  in.bt_c = 240.0f;  // ainda dentro da margem de 20 °C
  TEST_ASSERT_TRUE(m.check(in) == Fault::OverTemp);  // travada
  TEST_ASSERT_FALSE(m.clear(in));
  in.bt_c = 200.0f;
  TEST_ASSERT_TRUE(m.clear(in));
  TEST_ASSERT_TRUE(m.active() == Fault::None);
}

void test_thermocouple_open_and_stale() {
  SafetyMonitor m;
  SafetyInputs in = ok(5000);
  in.tc_open = true;
  TEST_ASSERT_TRUE(m.check(in) == Fault::TcOpen);

  SafetyMonitor m2;
  in = ok(10000);
  in.last_tc_ok_ms = 6000;  // 4 s sem leitura válida
  TEST_ASSERT_TRUE(m2.check(in) == Fault::TcStale);
}

void test_zero_cross_only_matters_when_heating() {
  SafetyMonitor m;
  SafetyInputs in = ok(10000);
  in.last_zc_ms = 0;
  in.heater_pct = 0.0f;
  TEST_ASSERT_TRUE(m.check(in) == Fault::None);
  in.heater_pct = 30.0f;
  TEST_ASSERT_TRUE(m.check(in) == Fault::NoZeroCross);
}

void test_heater_with_fan_off_trips_after_grace() {
  SafetyMonitor m;
  SafetyInputs in = ok(1000);
  in.fan_pct = 0.0f;
  TEST_ASSERT_TRUE(m.check(in) == Fault::None);  // dentro da tolerância de partida
  in = ok(3500);
  in.fan_pct = 0.0f;
  TEST_ASSERT_TRUE(m.check(in) == Fault::None);
  in = ok(4500);
  in.fan_pct = 0.0f;
  TEST_ASSERT_TRUE(m.check(in) == Fault::FanLow);
}

void test_fault_names() {
  TEST_ASSERT_EQUAL_STRING("OVERTEMP", faultName(Fault::OverTemp));
  TEST_ASSERT_EQUAL_STRING("NONE", faultName(Fault::None));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_normal_operation_has_no_fault);
  RUN_TEST(test_overtemp_latches_until_cooled_and_reset);
  RUN_TEST(test_thermocouple_open_and_stale);
  RUN_TEST(test_zero_cross_only_matters_when_heating);
  RUN_TEST(test_heater_with_fan_off_trips_after_grace);
  RUN_TEST(test_fault_names);
  return UNITY_END();
}
