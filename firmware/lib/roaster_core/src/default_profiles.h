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

// Alta temperatura, curto tempo. Valores iniciais: conferir com Debona (2021) e ajustar após a Fase 1.
inline Profile profile_htst() {
  static const ProfilePoint pts[] = {{0.000f, 110.000f}, {60.000f, 135.000f}, {180.000f, 165.000f}, {300.000f, 192.000f}, {360.000f, 202.000f}, {420.000f, 210.000f}};
  Profile p = makeProfile("HTST", pts, 6);
  p.charge_temp_c = 170.000f;
  p.fan_roast_pct = 85.000f;
  p.fan_cool_pct = 100.000f;
  p.dry_end_temp_c = 160.000f;
  p.fc_arm_temp_c = 190.000f;
  p.fc_fallback_temp_c = 212.000f;
  p.dev_ror_c_per_min = 8.000f;
  p.dtr_target = 0.160f;
  p.drop_l_star = 0.000f;
  p.drop_hue_deg = 0.000f;
  p.drop_color_hold_s = 5.000f;
  p.drop_max_bt_c = 222.000f;
  p.drop_color_decay = 1.000f;
  return p;
}

// Média temperatura, médio tempo (perfil de equilíbrio para cafés especiais). Valores iniciais: conferir com Debona (2021).
inline Profile profile_mtmt() {
  static const ProfilePoint pts[] = {{0.000f, 110.000f}, {120.000f, 135.000f}, {300.000f, 162.000f}, {480.000f, 192.000f}, {540.000f, 201.000f}, {600.000f, 208.000f}};
  Profile p = makeProfile("MTMT", pts, 6);
  p.charge_temp_c = 155.000f;
  p.fan_roast_pct = 85.000f;
  p.fan_cool_pct = 100.000f;
  p.dry_end_temp_c = 160.000f;
  p.fc_arm_temp_c = 190.000f;
  p.fc_fallback_temp_c = 212.000f;
  p.dev_ror_c_per_min = 6.000f;
  p.dtr_target = 0.200f;
  p.drop_l_star = 52.500f;
  p.drop_hue_deg = 0.000f;
  p.drop_color_hold_s = 5.000f;
  p.drop_max_bt_c = 222.000f;
  p.drop_color_decay = 1.000f;
  return p;
}

// Baixa temperatura, longo tempo. Valores iniciais: conferir com Debona (2021).
inline Profile profile_ltlt() {
  static const ProfilePoint pts[] = {{0.000f, 85.000f}, {180.000f, 125.000f}, {420.000f, 155.000f}, {660.000f, 182.000f}, {780.000f, 196.000f}, {840.000f, 202.000f}, {900.000f, 206.000f}};
  Profile p = makeProfile("LTLT", pts, 7);
  p.charge_temp_c = 140.000f;
  p.fan_roast_pct = 85.000f;
  p.fan_cool_pct = 100.000f;
  p.dry_end_temp_c = 160.000f;
  p.fc_arm_temp_c = 190.000f;
  p.fc_fallback_temp_c = 212.000f;
  p.dev_ror_c_per_min = 4.000f;
  p.dtr_target = 0.220f;
  p.drop_l_star = 0.000f;
  p.drop_hue_deg = 0.000f;
  p.drop_color_hold_s = 5.000f;
  p.drop_max_bt_c = 220.000f;
  p.drop_color_decay = 1.000f;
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
