#include <unity.h>

#include <cmath>

#include "color.h"
#include "phase_angle.h"

using namespace roaster;

void setUp() {}
void tearDown() {}

static const float kPi = 3.14159265f;

void test_power_fraction_endpoints() {
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, powerFractionFromAlpha(0.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, powerFractionFromAlpha(kPi / 2.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, powerFractionFromAlpha(kPi));
}

void test_alpha_inverse_roundtrip() {
  for (float p = 0.05f; p < 1.0f; p += 0.05f)
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, p, powerFractionFromAlpha(alphaFromPowerFraction(p)));
}

void test_firing_delay_monotonic_and_limits() {
  PhaseTiming tm;
  TEST_ASSERT_EQUAL_UINT32(0, firingDelayUs(0.0f, tm));
  TEST_ASSERT_EQUAL_UINT32(tm.min_delay_us, firingDelayUs(100.0f, tm));
  // 50 % de potência -> alpha = pi/2 -> meio semiciclo.
  TEST_ASSERT_UINT32_WITHIN(5, 4167, firingDelayUs(50.0f, tm));
  uint32_t prev = 0;
  for (int p = 99; p >= 5; --p) {
    const uint32_t d = firingDelayUs(static_cast<float>(p), tm);
    TEST_ASSERT_TRUE(d >= prev);
    prev = d;
  }
  TEST_ASSERT_TRUE(prev < tm.half_period_us - tm.margin_us);
}

void test_hsv_primary_colors() {
  Hsv h = rgbToHsv(255, 0, 0);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, h.h);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, h.s);
  h = rgbToHsv(0, 255, 0);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 120.0f, h.h);
  h = rgbToHsv(0, 0, 255);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 240.0f, h.h);
  h = rgbToHsv(128, 128, 128);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, h.s);
}

void test_coffee_hue_decreases_while_roasting() {
  // Verde-cru -> amarelo -> marrom claro -> marrom escuro: o matiz cai.
  const float green = rgbToHsv(150, 160, 110).h;
  const float yellow = rgbToHsv(200, 170, 90).h;
  const float brown = rgbToHsv(140, 90, 50).h;
  const float dark = rgbToHsv(70, 40, 25).h;
  TEST_ASSERT_TRUE(green > yellow);
  TEST_ASSERT_TRUE(yellow > brown);
  TEST_ASSERT_TRUE(brown > dark);
}

void test_lab_reference_points() {
  Lab w = rgbToLab(255, 255, 255);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 100.0f, w.l);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, w.a);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, w.b);
  Lab k = rgbToLab(0, 0, 0);
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, k.l);
  Lab r = rgbToLab(255, 0, 0);  // referência: L*=53.24 a*=80.09 b*=67.20
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 53.24f, r.l);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 80.09f, r.a);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 67.20f, r.b);
}

void test_rgb565_decode() {
  uint8_t r, g, b;
  rgb565ToRgb888(0xF8, 0x00, r, g, b);
  TEST_ASSERT_EQUAL_UINT8(255, r);
  TEST_ASSERT_EQUAL_UINT8(0, g);
  rgb565ToRgb888(0x07, 0xE0, r, g, b);
  TEST_ASSERT_EQUAL_UINT8(255, g);
  rgb565ToRgb888(0x00, 0x1F, r, g, b);
  TEST_ASSERT_EQUAL_UINT8(255, b);
}

void test_roi_accumulator_rejects_glare_and_shadow() {
  RoiAccumulator acc;
  acc.add(100, 80, 60);
  acc.add(255, 255, 255);  // reflexo
  acc.add(3, 3, 3);        // sombra
  acc.add(120, 100, 80);
  float r, g, b;
  TEST_ASSERT_TRUE(acc.mean(r, g, b));
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 110.0f, r);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, acc.validFraction());
}

// Janela de 1 s: com >= 4 quadros, o mais claro (reflexo no vidro) e o mais escuro
// (sombra de um grão) saem da média.
void test_color_window_trimmed_mean() {
  ColorWindow w;
  float r, g, b, vf;
  TEST_ASSERT_FALSE(w.result(r, g, b, vf));  // janela vazia: cam_ok = 0
  w.add(100, 80, 60, 0.9f);
  w.add(240, 235, 230, 0.4f);  // reflexo especular
  w.add(110, 90, 70, 0.9f);
  w.add(20, 15, 10, 0.5f);     // sombra transitória
  w.add(120, 100, 80, 0.9f);
  TEST_ASSERT_EQUAL_UINT32(5, w.frames());
  TEST_ASSERT_TRUE(w.result(r, g, b, vf));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 110.0f, r);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 90.0f, g);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 70.0f, b);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.9f, vf);

  // Menos de 4 quadros: média simples, sem aparar.
  w.reset();
  w.add(100, 80, 60, 1.0f);
  w.add(130, 110, 90, 0.5f);
  w.add(160, 140, 120, 0.6f);
  TEST_ASSERT_TRUE(w.result(r, g, b, vf));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 130.0f, r);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.7f, vf);

  // L* empatado: os quadros descartados são distintos e a média continua correta.
  w.reset();
  for (int i = 0; i < 4; ++i) w.add(90, 70, 50, 1.0f);
  TEST_ASSERT_TRUE(w.result(r, g, b, vf));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 90.0f, r);
}

// A média é feita em RGB: matizes 356° e 4° resultam em ~0°, não em 180°.
void test_color_window_hue_wraparound() {
  ColorWindow w;
  w.add(200, 50, 60, 1.0f);
  w.add(200, 60, 50, 1.0f);
  float r, g, b, vf;
  TEST_ASSERT_TRUE(w.result(r, g, b, vf));
  const float h = rgbToHsv(r, g, b).h;
  TEST_ASSERT_TRUE(h < 1.0f || h > 359.0f);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_power_fraction_endpoints);
  RUN_TEST(test_alpha_inverse_roundtrip);
  RUN_TEST(test_firing_delay_monotonic_and_limits);
  RUN_TEST(test_hsv_primary_colors);
  RUN_TEST(test_coffee_hue_decreases_while_roasting);
  RUN_TEST(test_lab_reference_points);
  RUN_TEST(test_rgb565_decode);
  RUN_TEST(test_roi_accumulator_rejects_glare_and_shadow);
  RUN_TEST(test_color_window_trimmed_mean);
  RUN_TEST(test_color_window_hue_wraparound);
  return UNITY_END();
}
