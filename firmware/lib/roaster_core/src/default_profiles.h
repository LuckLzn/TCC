// ARQUIVO GERADO por tools/gen_profiles.py a partir de profiles/*.json.
// Não edite à mão: altere o JSON e rode o script novamente.
#pragma once
#include "profile.h"

namespace roaster {

inline Profile makeProfile(const char* name, const ProfilePoint* pts, size_t n) {
  Profile p;
  p.name = name;
  p.n_points = n > Profile::kMaxPoints ? Profile::kMaxPoints : n;
  for (size_t i = 0; i < p.n_points; ++i) p.points[i] = pts[i];
  return p;
}

// Alta temperatura, curto tempo (Debona, 2021: 180 °C, 6 min 30 s), cor alvo CLARA. Curva parte da carga (180 °C), turning point 127 °C aos 60 s; FC esperado ~332 s / 199 °C. O grão chega ao FC (~198 °C) já perto da cor clara (L* ~29-30), então a cor é aceita com DTR >= 4 % e a BT sobe só 6 °C/min após o FC; dispara com L* <= 29 para terminar perto de L* 28 (o L* cai ~0,1/s no HTST e a confirmação leva ~10 s); DTR 25 % é só teto.
inline Profile profile_htst() {
  static const ProfilePoint pts[] = {{0.000f, 180.000f}, {20.000f, 156.000f}, {40.000f, 136.000f}, {60.000f, 127.000f}, {85.000f, 135.000f}, {130.000f, 152.000f}, {210.000f, 174.000f}, {280.000f, 189.000f}, {332.000f, 199.000f}, {362.000f, 205.000f}};
  Profile p = makeProfile("HTST", pts, 10);
  p.charge_temp_c = 180.000f;
  p.fan_roast_pct = 90.000f;
  p.fan_cool_pct = 100.000f;
  p.dry_end_temp_c = 155.000f;
  p.fc_arm_temp_c = 185.000f;
  p.fc_fallback_temp_c = 199.000f;
  p.dev_ror_c_per_min = 6.000f;
  p.dtr_target = 0.250f;
  p.drop_l_star = 29.000f;
  p.drop_hue_deg = 0.000f;
  p.drop_color_hold_s = 5.000f;
  p.drop_max_bt_c = 215.000f;
  p.drop_color_decay = 1.000f;
  p.color_min_dtr = 0.040f;
  return p;
}

// Média temperatura, médio tempo (Debona, 2021: 140 °C, 8 min), cor alvo MÉDIA. Curva parte da carga (155 °C), turning point 110 °C aos 75 s; FC esperado ~394 s / 197 °C. Corta com L* <= 25 (≈ 210 °C, DTR ~18 % na torra de 17/11/2026); DTR 26 % é só teto.
inline Profile profile_mtmt() {
  static const ProfilePoint pts[] = {{0.000f, 155.000f}, {20.000f, 136.000f}, {45.000f, 118.000f}, {75.000f, 110.000f}, {105.000f, 118.000f}, {150.000f, 134.000f}, {240.000f, 162.000f}, {330.000f, 184.000f}, {394.000f, 197.000f}, {424.000f, 202.000f}};
  Profile p = makeProfile("MTMT", pts, 10);
  p.charge_temp_c = 155.000f;
  p.fan_roast_pct = 85.000f;
  p.fan_cool_pct = 100.000f;
  p.dry_end_temp_c = 158.000f;
  p.fc_arm_temp_c = 185.000f;
  p.fc_fallback_temp_c = 199.000f;
  p.dev_ror_c_per_min = 9.200f;
  p.dtr_target = 0.260f;
  p.drop_l_star = 25.000f;
  p.drop_hue_deg = 0.000f;
  p.drop_color_hold_s = 5.000f;
  p.drop_max_bt_c = 218.000f;
  p.drop_color_decay = 1.000f;
  p.color_min_dtr = 0.100f;
  return p;
}

// Baixa temperatura, longo tempo (Debona, 2021: 120 °C, 10 min), cor alvo ESCURA. Curva parte da carga (140 °C), turning point 105 °C aos 85 s; FC esperado ~468 s / 196 °C. Corta com L* <= 22 (≈ 214 °C, DTR ~30 % projetado); DTR 40 % é só teto.
inline Profile profile_ltlt() {
  static const ProfilePoint pts[] = {{0.000f, 140.000f}, {25.000f, 123.000f}, {55.000f, 109.000f}, {85.000f, 105.000f}, {120.000f, 113.000f}, {180.000f, 132.000f}, {270.000f, 157.000f}, {370.000f, 180.000f}, {468.000f, 196.000f}, {513.000f, 202.000f}};
  Profile p = makeProfile("LTLT", pts, 10);
  p.charge_temp_c = 140.000f;
  p.fan_roast_pct = 80.000f;
  p.fan_cool_pct = 100.000f;
  p.dry_end_temp_c = 160.000f;
  p.fc_arm_temp_c = 185.000f;
  p.fc_fallback_temp_c = 197.000f;
  p.dev_ror_c_per_min = 6.200f;
  p.dtr_target = 0.400f;
  p.drop_l_star = 22.000f;
  p.drop_hue_deg = 0.000f;
  p.drop_color_hold_s = 5.000f;
  p.drop_max_bt_c = 222.000f;
  p.drop_color_decay = 1.000f;
  p.color_min_dtr = 0.100f;
  return p;
}

// Busca por nome (sem diferenciar maiúsculas). Retorna false se não existir.
inline bool profileByName(const char* name, Profile& out) {
  auto eq = [](const char* a, const char* b) {
    for (; *a && *b; ++a, ++b)
      if ((*a | 0x20) != (*b | 0x20)) return false;
    return *a == *b;
  };
  if (eq(name, "HTST")) { out = profile_htst(); return true; }
  if (eq(name, "MTMT")) { out = profile_mtmt(); return true; }
  if (eq(name, "LTLT")) { out = profile_ltlt(); return true; }
  return false;
}

}  // namespace roaster
