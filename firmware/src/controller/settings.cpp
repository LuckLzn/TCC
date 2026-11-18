#include "settings.h"

#include <Preferences.h>

namespace settings {

namespace {
constexpr const char* kNs = "roaster";
constexpr uint32_t kVersion = 2;
}  // namespace

void load(Settings& s) {
  Preferences p;
  if (!p.begin(kNs, true)) return;
  if (p.getUInt("ver", 0) != kVersion) {
    p.end();
    return;  // nada salvo (ou formato antigo): mantém os padrões
  }
  s.gains.kp = p.getFloat("kp", s.gains.kp);
  s.gains.ki = p.getFloat("ki", s.gains.ki);
  s.gains.kd = p.getFloat("kd", s.gains.kd);
  s.model.k = p.getFloat("mk", s.model.k);
  s.model.tau = p.getFloat("mtau", s.model.tau);
  s.model.theta = p.getFloat("mth", s.model.theta);
  s.model.t_amb = p.getFloat("mamb", s.model.t_amb);
  // "pk" (um K só, versões anteriores) vale para o MTMT, em que foi medido.
  if (p.isKey("pk")) s.preheat_k[1] = p.getFloat("pk", s.preheat_k[1]);
  const char* pk_keys[3] = {"pkH", "pkM", "pkL"};
  for (int i = 0; i < 3; ++i)
    if (p.isKey(pk_keys[i])) s.preheat_k[i] = p.getFloat(pk_keys[i], s.preheat_k[i]);
  s.crack_threshold = p.getFloat("cthr", s.crack_threshold);
  s.crack_band_over_low = p.getFloat("cbol", s.crack_band_over_low);
  s.zc_offset_us = p.getInt("zcoff", s.zc_offset_us);
  p.getString("prof", s.profile, sizeof(s.profile));
  s.artisan_mode = p.getBool("artisan", s.artisan_mode);
  p.end();
}

bool save(const Settings& s) {
  Preferences p;
  if (!p.begin(kNs, false)) return false;
  p.putUInt("ver", kVersion);
  p.putFloat("kp", s.gains.kp);
  p.putFloat("ki", s.gains.ki);
  p.putFloat("kd", s.gains.kd);
  p.putFloat("mk", s.model.k);
  p.putFloat("mtau", s.model.tau);
  p.putFloat("mth", s.model.theta);
  p.putFloat("mamb", s.model.t_amb);
  p.putFloat("pkH", s.preheat_k[0]);
  p.putFloat("pkM", s.preheat_k[1]);
  p.putFloat("pkL", s.preheat_k[2]);
  p.remove("pk");
  p.putFloat("cthr", s.crack_threshold);
  p.putFloat("cbol", s.crack_band_over_low);
  p.putInt("zcoff", s.zc_offset_us);
  p.putString("prof", s.profile);
  p.putBool("artisan", s.artisan_mode);
  p.end();
  return true;
}

}  // namespace settings
