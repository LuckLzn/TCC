#include <unity.h>

#include "default_profiles.h"
#include "profile.h"
#include "ror.h"

using namespace roaster;

void setUp() {}
void tearDown() {}

void test_ror_of_linear_ramp() {
  RorEstimator ror(30);
  for (int t = 0; t < 60; ++t) ror.add(static_cast<float>(t), 100.0f + t * (10.0f / 60.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, ror.rorPerMin());
}

void test_ror_constant_and_not_enough_samples() {
  RorEstimator ror(30);
  ror.add(0, 150.0f);
  TEST_ASSERT_FALSE(ror.valid());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, ror.rorPerMin());
  for (int t = 1; t < 40; ++t) ror.add(static_cast<float>(t), 150.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, ror.rorPerMin());
}

void test_ror_window_forgets_old_samples() {
  RorEstimator ror(10);
  for (int t = 0; t < 30; ++t) ror.add(static_cast<float>(t), 100.0f + t);  // 60 °C/min
  for (int t = 30; t < 40; ++t) ror.add(static_cast<float>(t), 130.0f);    // plano
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, ror.rorPerMin());
}

void test_profile_interpolation_and_slope() {
  Profile p;
  p.points[0] = {0.0f, 100.0f};
  p.points[1] = {100.0f, 200.0f};
  p.points[2] = {200.0f, 200.0f};
  p.n_points = 3;
  TEST_ASSERT_EQUAL_FLOAT(100.0f, p.setpoint(-5.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 150.0f, p.setpoint(50.0f));
  TEST_ASSERT_EQUAL_FLOAT(200.0f, p.setpoint(500.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, p.setpointSlope(50.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, p.setpointSlope(150.0f));
  TEST_ASSERT_TRUE(p.valid());
  p.points[2].t_s = 50.0f;  // tempo não crescente
  TEST_ASSERT_FALSE(p.valid());
}

void test_development_time_for_dtr() {
  // FC aos 480 s com DTR 20 % -> 120 s de desenvolvimento (120 / 600 = 0,20)
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 120.0f, developmentTimeForDtr(480.0f, 0.20f));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, developmentTimeForDtr(480.0f, 0.0f));
}

void test_generated_profiles_are_valid() {
  Profile p;
  TEST_ASSERT_TRUE(profileByName("htst", p));
  TEST_ASSERT_TRUE(p.valid());
  TEST_ASSERT_TRUE(profileByName("MTMT", p));
  TEST_ASSERT_TRUE(p.valid());
  TEST_ASSERT_TRUE(profileByName("Ltlt", p));
  TEST_ASSERT_TRUE(p.valid());
  TEST_ASSERT_FALSE(profileByName("xyz", p));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_ror_of_linear_ramp);
  RUN_TEST(test_ror_constant_and_not_enough_samples);
  RUN_TEST(test_ror_window_forgets_old_samples);
  RUN_TEST(test_profile_interpolation_and_slope);
  RUN_TEST(test_development_time_for_dtr);
  RUN_TEST(test_generated_profiles_are_valid);
  return UNITY_END();
}
