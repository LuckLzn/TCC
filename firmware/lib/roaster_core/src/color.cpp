#include "color.h"

#include <cmath>

namespace roaster {

Hsv rgbToHsv(float r, float g, float b) {
  r /= 255.0f;
  g /= 255.0f;
  b /= 255.0f;
  const float mx = fmaxf(r, fmaxf(g, b));
  const float mn = fminf(r, fminf(g, b));
  const float d = mx - mn;
  Hsv out{0.0f, 0.0f, mx};
  if (mx > 0.0f) out.s = d / mx;
  if (d > 0.0f) {
    float h;
    if (mx == r)
      h = fmodf((g - b) / d, 6.0f);
    else if (mx == g)
      h = (b - r) / d + 2.0f;
    else
      h = (r - g) / d + 4.0f;
    h *= 60.0f;
    if (h < 0.0f) h += 360.0f;
    out.h = h;
  }
  return out;
}

static float srgbToLinear(float c) {
  c /= 255.0f;
  return c <= 0.04045f ? c / 12.92f : powf((c + 0.055f) / 1.055f, 2.4f);
}

static float labF(float t) {
  const float d = 6.0f / 29.0f;
  return t > d * d * d ? cbrtf(t) : t / (3.0f * d * d) + 4.0f / 29.0f;
}

Lab rgbToLab(float r, float g, float b) {
  const float rl = srgbToLinear(r), gl = srgbToLinear(g), bl = srgbToLinear(b);
  const float x = 0.4124564f * rl + 0.3575761f * gl + 0.1804375f * bl;
  const float y = 0.2126729f * rl + 0.7151522f * gl + 0.0721750f * bl;
  const float z = 0.0193339f * rl + 0.1191920f * gl + 0.9503041f * bl;
  const float fx = labF(x / 0.95047f), fy = labF(y / 1.0f), fz = labF(z / 1.08883f);
  return Lab{116.0f * fy - 16.0f, 500.0f * (fx - fy), 200.0f * (fy - fz)};
}

void RoiAccumulator::add(uint8_t r, uint8_t g, uint8_t b) {
  total_++;
  const uint8_t mx = r > g ? (r > b ? r : b) : (g > b ? g : b);
  if (mx < dark_ || mx > glare_) return;
  sr_ += r;
  sg_ += g;
  sb_ += b;
  used_++;
}

bool RoiAccumulator::mean(float& r, float& g, float& b) const {
  if (!used_) return false;
  r = static_cast<float>(sr_) / used_;
  g = static_cast<float>(sg_) / used_;
  b = static_cast<float>(sb_) / used_;
  return true;
}

}  // namespace roaster
