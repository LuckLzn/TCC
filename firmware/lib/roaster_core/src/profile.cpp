#include "profile.h"

namespace roaster {

float Profile::setpoint(float t) const {
  if (n_points == 0) return 0.0f;
  if (t <= points[0].t_s) return points[0].bt_c;
  for (size_t i = 1; i < n_points; ++i) {
    if (t <= points[i].t_s) {
      const ProfilePoint& a = points[i - 1];
      const ProfilePoint& b = points[i];
      const float span = b.t_s - a.t_s;
      if (span <= 0.0f) return b.bt_c;
      return a.bt_c + (b.bt_c - a.bt_c) * (t - a.t_s) / span;
    }
  }
  return points[n_points - 1].bt_c;
}

float Profile::setpointSlope(float t) const {
  if (n_points < 2 || t < points[0].t_s) return 0.0f;
  for (size_t i = 1; i < n_points; ++i) {
    if (t < points[i].t_s) {
      const float span = points[i].t_s - points[i - 1].t_s;
      return span > 0.0f ? (points[i].bt_c - points[i - 1].bt_c) / span : 0.0f;
    }
  }
  return 0.0f;
}

float Profile::turningPointTime() const {
  size_t imin = 0;
  for (size_t i = 1; i < n_points; ++i)
    if (points[i].bt_c < points[imin].bt_c) imin = i;
  return n_points ? points[imin].t_s : 0.0f;
}

bool Profile::valid() const {
  if (n_points < 2 || n_points > kMaxPoints) return false;
  for (size_t i = 1; i < n_points; ++i)
    if (points[i].t_s <= points[i - 1].t_s) return false;
  return dtr_target > 0.0f && dtr_target < 0.5f && drop_max_bt_c > fc_arm_temp_c &&
         drop_l_star >= 0.0f && drop_l_star < 100.0f && drop_color_hold_s >= 0.0f;
}

float developmentTimeForDtr(float t_fc_s, float dtr) {
  if (dtr <= 0.0f || dtr >= 1.0f || t_fc_s <= 0.0f) return 0.0f;
  return dtr * t_fc_s / (1.0f - dtr);
}

}  // namespace roaster
