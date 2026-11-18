#include <unity.h>

#include <cmath>

#include "default_profiles.h"
#include "fsm.h"

using namespace roaster;

void setUp() {}
void tearDown() {}

struct Harness {
  RoastFsm fsm;
  FsmInputs in;
  FsmOutputs out;
  float t = 0.0f;

  explicit Harness(const FsmConfig& cfg = FsmConfig()) : fsm(cfg) {
    fsm.setProfile(profile_mtmt());
    in.bt_c = 25.0f;
  }
  FsmOutputs tick() {
    in.t_s = t;
    out = fsm.step(in);
    in = FsmInputs{0.0f, in.bt_c, in.pops_in_window, in.color_valid, in.hue_deg, in.fault, in.l_star};
    t += 1.0f;
    return out;
  }
};

void test_idle_does_nothing() {
  Harness h;
  FsmOutputs o = h.tick();
  TEST_ASSERT_TRUE(o.state == State::Idle);
  TEST_ASSERT_TRUE(o.heater == HeaterMode::Off);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, o.fan_pct);
}

void test_full_roast_with_acoustic_first_crack() {
  Harness h;
  h.in.cmd_start = true;
  FsmOutputs o = h.tick();
  TEST_ASSERT_TRUE(o.state == State::Preheat);
  TEST_ASSERT_TRUE(o.event == RoastEvent::Start);
  TEST_ASSERT_EQUAL_FLOAT(155.0f, o.sp_c);
  TEST_ASSERT_FALSE(o.preheat_ready);
  h.in.bt_c = 154.0f;  // dentro da banda (±1,5 °C), mas só fica pronto após 60 s estável
  TEST_ASSERT_FALSE(h.tick().preheat_ready);
  for (int i = 0; i < 59; ++i) h.tick();
  TEST_ASSERT_TRUE(h.tick().preheat_ready);
  h.in.bt_c = 158.0f;  // saiu da banda: recomeça a contagem
  TEST_ASSERT_FALSE(h.tick().preheat_ready);
  h.in.bt_c = 155.0f;
  TEST_ASSERT_FALSE(h.tick().preheat_ready);

  h.in.cmd_charge = true;
  h.in.bt_c = 80.0f;
  o = h.tick();
  TEST_ASSERT_TRUE(o.state == State::Drying);
  TEST_ASSERT_TRUE(o.event == RoastEvent::Charge);
  TEST_ASSERT_EQUAL_FLOAT(80.0f, o.sp_c);  // SP parte da BT na carga, sem degrau
  const float t_charge = h.t - 1.0f;

  for (int i = 0; i < 100; ++i) h.tick();
  h.in.bt_c = 161.0f;
  TEST_ASSERT_TRUE(h.tick().event == RoastEvent::DryEnd);
  TEST_ASSERT_TRUE(h.fsm.state() == State::Maillard);

  // Estalos abaixo da temperatura de armar são ignorados (falso positivo).
  h.in.pops_in_window = 5;
  h.in.bt_c = 182.0f;
  o = h.tick();
  TEST_ASSERT_TRUE(o.state == State::Maillard);
  TEST_ASSERT_FALSE(o.crack_armed);

  // Avança até t_roast = 380 s (antes do fim da curva) e sobe a BT acima de
  // fc_arm_temp_c (185 °C): FC homologado.
  while (h.t - t_charge < 380.0f) {
    h.in.pops_in_window = 0;
    h.tick();
  }
  h.in.bt_c = 192.0f;
  h.in.pops_in_window = 1;
  o = h.tick();
  TEST_ASSERT_TRUE(o.crack_armed);
  TEST_ASSERT_TRUE(o.state == State::Maillard);  // 1 < fc_min_pops (2)
  h.in.pops_in_window = 2;
  o = h.tick();
  TEST_ASSERT_TRUE(o.event == RoastEvent::FirstCrack);
  TEST_ASSERT_TRUE(o.state == State::Development);
  const float fc = o.fc_time_s;
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 382.0f, fc);
  TEST_ASSERT_EQUAL_FLOAT(192.0f, o.sp_c);  // SP re-ancorado na BT do FC

  // Após 60 s o SP subiu dev_ror (°C/min do perfil).
  const Profile mt = profile_mtmt();
  h.in.pops_in_window = 0;
  for (int i = 0; i < 59; ++i) h.tick();
  o = h.tick();
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 192.0f + mt.dev_ror_c_per_min, o.sp_c);

  // Corte pelo DTR: t_dev = DTR * fc / (1 - DTR)
  const float t_dev = mt.dtr_target * fc / (1.0f - mt.dtr_target);
  while (h.fsm.state() == State::Development) o = h.tick();
  TEST_ASSERT_TRUE(o.event == RoastEvent::Drop);
  TEST_ASSERT_TRUE(o.drop_reason == DropReason::Dtr);
  TEST_ASSERT_TRUE(o.heater == HeaterMode::Off);
  TEST_ASSERT_EQUAL_FLOAT(100.0f, o.fan_pct);
  TEST_ASSERT_FLOAT_WITHIN(1.01f, t_dev, o.dev_time_s);
  TEST_ASSERT_FLOAT_WITHIN(0.005f, mt.dtr_target, o.dtr);

  h.in.bt_c = 49.0f;
  o = h.tick();
  TEST_ASSERT_TRUE(o.state == State::Done);
  TEST_ASSERT_TRUE(o.event == RoastEvent::CoolEnd);
  TEST_ASSERT_FLOAT_WITHIN(0.005f, mt.dtr_target, o.dtr);  // tempos do lote ficam congelados
}

void test_fallback_first_crack_by_temperature() {
  Harness h;
  h.in.cmd_start = true;
  h.tick();
  h.in.cmd_charge = true;
  h.tick();
  const float t_charge = h.t - 1.0f;
  h.in.bt_c = 170.0f;
  // Acima do fim da secagem, mas antes do vale da curva: ainda não é DRY_END.
  h.tick();
  TEST_ASSERT_TRUE(h.fsm.state() == State::Drying);
  while (h.t - t_charge < profile_mtmt().turningPointTime()) h.tick();
  h.tick();
  TEST_ASSERT_TRUE(h.fsm.state() == State::Maillard);
  h.in.bt_c = 212.5f;
  FsmOutputs o = h.tick();
  TEST_ASSERT_TRUE(o.event == RoastEvent::FirstCrackFallback);
  TEST_ASSERT_TRUE(o.state == State::Development);

  // Fallback também no fim da curva, mesmo sem atingir a temperatura limite.
  Harness h2;
  h2.in.cmd_start = true;
  h2.tick();
  h2.in.cmd_charge = true;
  h2.tick();
  h2.in.bt_c = profile_mtmt().fc_fallback_temp_c - 3.0f;
  while (h2.fsm.state() != State::Development && h2.t < 1000.0f) o = h2.tick();
  TEST_ASSERT_TRUE(o.event == RoastEvent::FirstCrackFallback);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, profile_mtmt().endTime(), o.fc_time_s);
}

void test_drop_by_color_and_max_temp() {
  Harness h;
  Profile p = profile_mtmt();
  p.drop_l_star = 0.0f;  // L* desativado: o matiz vira o critério (fallback)
  p.drop_hue_deg = 20.0f;
  h.fsm.setProfile(p);
  h.in.cmd_start = true;
  h.tick();
  h.in.cmd_charge = true;
  h.tick();
  h.in.bt_c = 185.0f;
  for (int i = 0; i < 400; ++i) h.tick();  // -> Maillard, FC só aos ~400 s
  h.in.bt_c = 200.0f;
  h.in.pops_in_window = 4;
  h.tick();  // -> Development
  TEST_ASSERT_TRUE(h.fsm.state() == State::Development);
  h.in.pops_in_window = 0;
  h.in.color_valid = true;
  h.in.hue_deg = 19.0f;
  FsmOutputs o = h.tick();
  TEST_ASSERT_TRUE(o.state == State::Development);  // precisa de drop_color_hold_s no alvo
  // Cor no alvo desde o FC: o corte só sai quando o DTR atinge color_min_dtr (10 %).
  int ticks = 1;
  while (h.fsm.state() == State::Development && ticks < 200) {
    o = h.tick();
    ticks++;
  }
  TEST_ASSERT_TRUE(o.drop_reason == DropReason::Color);
  TEST_ASSERT_TRUE(o.dtr >= 0.10f && o.dtr < 0.105f);

  Harness h2;
  h2.in.cmd_start = true;
  h2.tick();
  h2.in.cmd_charge = true;
  h2.tick();
  h2.in.bt_c = 185.0f;
  for (int i = 0; i < 400; ++i) h2.tick();
  h2.in.bt_c = 200.0f;
  h2.in.pops_in_window = 4;
  h2.tick();
  h2.in.bt_c = 223.0f;
  o = h2.tick();
  TEST_ASSERT_TRUE(o.drop_reason == DropReason::MaxTemp);
}

// Corte pelo L* (critério principal do MTMT): a câmera precisa entregar l_star.
void test_drop_by_l_star_with_decay() {
  Harness h;
  Profile lp = profile_mtmt();
  lp.drop_l_star = 52.5f;  // alvo de L* explícito (os perfis saem com o corte por cor desligado)
  h.fsm.setProfile(lp);
  h.in.cmd_start = true;
  h.tick();
  h.in.cmd_charge = true;
  h.tick();
  h.in.bt_c = 185.0f;
  for (int i = 0; i < 400; ++i) h.tick();
  h.in.bt_c = 200.0f;
  h.in.pops_in_window = 4;
  h.tick();
  TEST_ASSERT_TRUE(h.fsm.state() == State::Development);
  h.in.pops_in_window = 0;
  h.in.color_valid = true;
  h.in.hue_deg = 5.0f;   // matiz é ignorado quando drop_l_star > 0
  h.in.l_star = 60.0f;   // acima do alvo (52,5): não corta
  for (int i = 0; i < 10; ++i) TEST_ASSERT_TRUE(h.tick().state == State::Development);
  while (h.tick().dtr < 0.10f) TEST_ASSERT_TRUE(h.fsm.state() == State::Development);
  // 3 s no alvo, 1 s fora (decai 1 s), depois no alvo até completar 5 s.
  h.in.l_star = 52.0f;
  for (int i = 0; i < 3; ++i) h.tick();
  h.in.l_star = 54.0f;
  FsmOutputs o = h.tick();
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f, o.color_hold_s);
  TEST_ASSERT_EQUAL(0, o.color_hits);  // o decaimento preserva o tempo, não a sequência
  h.in.l_star = 52.0f;
  int ticks = 0;
  while (h.fsm.state() == State::Development && ticks < 20) {
    o = h.tick();
    ticks++;
  }
  TEST_ASSERT_TRUE(o.drop_reason == DropReason::Color);
  TEST_ASSERT_EQUAL(3, ticks);
  // Sem l_star (0 = câmera não enviou), o L* nunca é considerado no alvo.
}

// Leva o harness até a DEVELOPMENT por FC acústico aos ~400 s de torra.
static void toDevelopment(Harness& h) {
  h.in.cmd_start = true;
  h.tick();
  h.in.cmd_charge = true;
  h.tick();
  h.in.bt_c = 185.0f;
  for (int i = 0; i < 400; ++i) h.tick();
  h.in.bt_c = 200.0f;
  h.in.pops_in_window = 4;
  h.tick();
  h.in.pops_in_window = 0;
  TEST_ASSERT_TRUE(h.fsm.state() == State::Development);
}

static Profile hueOnlyProfile() {
  Profile p = profile_mtmt();
  p.drop_l_star = 0.0f;
  p.drop_hue_deg = 20.0f;
  p.drop_color_hold_s = 0.0f;  // isola a confirmação por amostras consecutivas
  p.drop_color_decay = 0.0f;
  p.color_min_dtr = -1.0f;     // usa FsmConfig::color_min_dtr (testado abaixo)
  return p;
}

// Matiz no alvo precisa de 3 amostras seguidas; uma fora, câmera inválida ou uma
// linha $CAM repetida (color_fresh = false) não completam a sequência.
void test_color_requires_consecutive_samples() {
  Harness h;
  h.fsm.setProfile(hueOnlyProfile());
  toDevelopment(h);
  h.in.color_valid = true;
  h.in.hue_deg = 30.0f;
  while (h.tick().dtr < 0.12f) TEST_ASSERT_TRUE(h.fsm.state() == State::Development);

  auto sample = [&h](float hue, bool valid = true, bool fresh = true) {
    h.in.hue_deg = hue;
    h.in.color_valid = valid;
    h.in.color_fresh = fresh;
    return h.tick();
  };
  sample(19.0f);
  FsmOutputs o = sample(19.0f);
  TEST_ASSERT_TRUE(o.state == State::Development);
  TEST_ASSERT_EQUAL(2, o.color_hits);
  o = sample(25.0f);  // quadro acima do limiar: zera a contagem
  TEST_ASSERT_EQUAL(0, o.color_hits);
  sample(19.0f);
  sample(19.0f);
  o = sample(19.0f, false);  // câmera inválida: zera
  TEST_ASSERT_TRUE(o.state == State::Development);
  TEST_ASSERT_EQUAL(0, o.color_hits);
  sample(19.0f);
  sample(19.0f);
  o = sample(25.0f, true, false);  // cor repetida (frame_nok): pausa, não zera
  TEST_ASSERT_TRUE(o.state == State::Development);
  TEST_ASSERT_EQUAL(2, o.color_hits);
  o = sample(19.0f, true, false);  // nem conta como 3ª amostra
  TEST_ASSERT_TRUE(o.state == State::Development);
  TEST_ASSERT_EQUAL(2, o.color_hits);
  o = sample(19.0f);
  TEST_ASSERT_TRUE(o.state == State::Cooling);
  TEST_ASSERT_TRUE(o.event == RoastEvent::Drop);
  TEST_ASSERT_TRUE(o.drop_reason == DropReason::Color);
}

// Janelas sem quadro válido (cor repetida) pausam o tempo acumulado no alvo: 2 s no
// alvo + 3 s repetidos + 3 s no alvo cortam só ao completar 5 s de leituras novas.
void test_color_hold_paused_on_repeated_reading() {
  Harness h;
  Profile p = profile_mtmt();  // hold 5 s, decaimento 1
  p.drop_l_star = 52.5f;
  h.fsm.setProfile(p);
  toDevelopment(h);
  h.in.color_valid = true;
  h.in.l_star = 60.0f;
  while (h.tick().dtr < 0.12f) TEST_ASSERT_TRUE(h.fsm.state() == State::Development);
  h.in.l_star = 52.0f;
  h.tick();
  FsmOutputs o = h.tick();
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f, o.color_hold_s);
  for (int i = 0; i < 3; ++i) {
    h.in.l_star = 52.0f;
    h.in.color_fresh = false;
    o = h.tick();
    TEST_ASSERT_TRUE(o.state == State::Development);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f, o.color_hold_s);
  }
  int ticks = 0;
  while (h.fsm.state() == State::Development && ticks < 10) {
    h.in.l_star = 52.0f;
    o = h.tick();
    ticks++;
  }
  TEST_ASSERT_TRUE(o.drop_reason == DropReason::Color);
  TEST_ASSERT_EQUAL(3, ticks);
}

// Reproduz o ensaio de 15/11/2026: cor no alvo logo após o FC não corta antes de
// DTR >= 10 %; com color_min_dtr = 0 o corte sairia na 3ª amostra.
void test_color_min_dtr_lock() {
  Harness h;
  h.fsm.setProfile(hueOnlyProfile());
  toDevelopment(h);
  h.in.color_valid = true;
  h.in.hue_deg = 10.0f;
  FsmOutputs o;
  for (int i = 0; i < 5; ++i) {
    o = h.tick();
    TEST_ASSERT_TRUE(o.state == State::Development);  // 5 s após o FC (DTR ~1 %)
  }
  TEST_ASSERT_TRUE(o.dtr < 0.02f);
  int ticks = 0;
  while (h.fsm.state() == State::Development && ticks < 200) {
    o = h.tick();
    if (o.state == State::Development) TEST_ASSERT_TRUE(o.dtr < 0.10f);
    ticks++;
  }
  TEST_ASSERT_TRUE(o.drop_reason == DropReason::Color);
  TEST_ASSERT_TRUE(o.dtr >= 0.10f && o.dtr < 0.105f);

  FsmConfig cfg;
  cfg.color_min_dtr = 0.0f;  // parâmetro configurável
  Harness h2(cfg);
  h2.fsm.setProfile(hueOnlyProfile());
  toDevelopment(h2);
  h2.in.color_valid = true;
  h2.in.hue_deg = 10.0f;
  h2.tick();
  TEST_ASSERT_TRUE(h2.tick().state == State::Development);
  o = h2.tick();
  TEST_ASSERT_TRUE(o.drop_reason == DropReason::Color);
  TEST_ASSERT_TRUE(o.dtr < 0.01f);

  // O perfil sobrepõe o padrão da FSM (HTST clara: 4 %).
  Harness h3;
  Profile p3 = hueOnlyProfile();
  p3.color_min_dtr = 0.04f;
  h3.fsm.setProfile(p3);
  toDevelopment(h3);
  h3.in.color_valid = true;
  h3.in.hue_deg = 10.0f;
  ticks = 0;
  while (h3.fsm.state() == State::Development && ticks < 200) {
    o = h3.tick();
    ticks++;
  }
  TEST_ASSERT_TRUE(o.drop_reason == DropReason::Color);
  TEST_ASSERT_TRUE(o.dtr >= 0.04f && o.dtr < 0.045f);
  TEST_ASSERT_EQUAL_FLOAT(0.04f, profile_htst().color_min_dtr);
  TEST_ASSERT_TRUE(profile_mtmt().color_min_dtr >= 0.10f && profile_ltlt().color_min_dtr >= 0.10f);
}

// Carga: o SP parte da BT medida (sem degrau) e converge para a curva com
// charge_tau_s. A leitura oscilando depois da carga (torra de 17/11/2026: 151,75 ->
// 155,75 -> 136,75 °C) não mexe no SP: não há detecção de turning point.
void test_charge_blend_starts_at_bt_and_converges() {
  Harness h;
  h.in.cmd_start = true;
  h.tick();
  h.in.bt_c = 155.25f;
  h.in.cmd_charge = true;
  FsmOutputs o = h.tick();
  const float t_charge = h.t - 1.0f;
  const Profile mt = profile_mtmt();
  const float off = 155.25f - mt.setpoint(0.0f);
  const float tau = FsmConfig().charge_tau_s;
  TEST_ASSERT_TRUE(o.event == RoastEvent::Charge);
  TEST_ASSERT_TRUE(o.heater == HeaterMode::Pid);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 155.25f, o.sp_c);  // sem degrau no erro
  // Feedforward só com a inclinação da curva (a queda da leitura não corta a resistência).
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, mt.setpointSlope(0.0f), o.sp_slope_c_per_s);
  const float log_bt[] = {155.25f, 154.25f, 153.5f, 152.5f, 151.75f, 152.25f, 153.25f,
                          155.5f,  155.75f, 154.0f, 150.0f, 146.5f,  141.5f,  136.75f};
  float prev_sp = o.sp_c, sp_min = o.sp_c, t_min = 0.0f, sp60 = 0.0f;
  int i = 0;
  while (h.t - t_charge < 8.0f * tau + 2.0f) {
    h.in.bt_c = log_bt[i < 13 ? i : 13];
    ++i;
    o = h.tick();
    const float t = o.roast_time_s;
    // após 8·tau o resto (< 0,04 % do offset) é cortado
    TEST_ASSERT_FLOAT_WITHIN(0.05f, mt.setpoint(t) + off * expf(-t / tau), o.sp_c);
    TEST_ASSERT_TRUE(fabsf(o.sp_c - prev_sp) < 2.0f);  // nunca salta
    if (o.sp_c < sp_min) {
      sp_min = o.sp_c;
      t_min = t;
    }
    if (fabsf(t - 60.0f) < 0.5f) sp60 = o.sp_c;
    prev_sp = o.sp_c;
  }
  // Cai e depois sobe com a curva (MTMT, tau = 45 s: mínimo ~135 °C perto de 60 s).
  TEST_ASSERT_TRUE(t_min > 20.0f && t_min < 120.0f);
  TEST_ASSERT_TRUE(sp_min < 155.25f - 15.0f);
  TEST_ASSERT_TRUE(o.sp_c > sp60);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, mt.setpoint(o.roast_time_s), o.sp_c);  // já é a curva
}

// BT abaixo da curva na carga: o SP parte dela e sobe até a curva, sem tranco.
void test_charge_blend_from_below_curve() {
  Harness h;
  h.in.cmd_start = true;
  h.tick();
  h.in.bt_c = 80.0f;
  h.in.cmd_charge = true;
  FsmOutputs o = h.tick();
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 80.0f, o.sp_c);
  for (int i = 0; i < 30; ++i) o = h.tick();
  const Profile mt = profile_mtmt();
  const float t = o.roast_time_s;
  const float tau = FsmConfig().charge_tau_s;
  TEST_ASSERT_FLOAT_WITHIN(0.01f, mt.setpoint(t) + (80.0f - mt.setpoint(0.0f)) * expf(-t / tau),
                           o.sp_c);
  TEST_ASSERT_TRUE(o.sp_c < mt.setpoint(t));
}

void test_fault_from_any_state_and_reset() {
  Harness h;
  h.in.cmd_start = true;
  h.tick();
  h.in.fault = Fault::TcOpen;
  FsmOutputs o = h.tick();
  TEST_ASSERT_TRUE(o.state == State::Fault);
  TEST_ASSERT_TRUE(o.event == RoastEvent::Fault);
  TEST_ASSERT_TRUE(o.heater == HeaterMode::Off);
  TEST_ASSERT_EQUAL_FLOAT(100.0f, o.fan_pct);
  h.in.cmd_reset = true;  // falha ainda presente
  TEST_ASSERT_TRUE(h.tick().state == State::Fault);
  h.in.fault = Fault::None;
  h.in.cmd_reset = true;
  TEST_ASSERT_TRUE(h.tick().state == State::Idle);
}

void test_step_test_manual_and_abort() {
  Harness h;
  h.in.cmd_step = true;
  h.in.cmd_pct = 60.0f;
  FsmOutputs o = h.tick();
  TEST_ASSERT_TRUE(o.state == State::StepTest);
  TEST_ASSERT_TRUE(o.heater == HeaterMode::OpenLoop);
  TEST_ASSERT_EQUAL_FLOAT(60.0f, o.open_loop_pct);
  TEST_ASSERT_TRUE(o.fan_pct > 0.0f);
  h.in.cmd_abort = true;
  o = h.tick();
  TEST_ASSERT_TRUE(o.state == State::Cooling);
  TEST_ASSERT_TRUE(o.heater == HeaterMode::Off);

  Harness m;
  m.in.cmd_manual = true;
  m.in.cmd_pct = 30.0f;
  TEST_ASSERT_TRUE(m.tick().state == State::Manual);
  m.in.cmd_manual = true;
  m.in.cmd_pct = 45.0f;
  TEST_ASSERT_EQUAL_FLOAT(45.0f, m.tick().open_loop_pct);
}

void test_invalid_profile_does_not_start() {
  Harness h;
  h.fsm.setProfile(Profile());
  h.in.cmd_start = true;
  TEST_ASSERT_TRUE(h.tick().state == State::Idle);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_idle_does_nothing);
  RUN_TEST(test_full_roast_with_acoustic_first_crack);
  RUN_TEST(test_fallback_first_crack_by_temperature);
  RUN_TEST(test_drop_by_color_and_max_temp);
  RUN_TEST(test_drop_by_l_star_with_decay);
  RUN_TEST(test_color_requires_consecutive_samples);
  RUN_TEST(test_color_min_dtr_lock);
  RUN_TEST(test_color_hold_paused_on_repeated_reading);
  RUN_TEST(test_charge_blend_starts_at_bt_and_converges);
  RUN_TEST(test_charge_blend_from_below_curve);
  RUN_TEST(test_fault_from_any_state_and_reset);
  RUN_TEST(test_step_test_manual_and_abort);
  RUN_TEST(test_invalid_profile_does_not_start);
  return UNITY_END();
}
