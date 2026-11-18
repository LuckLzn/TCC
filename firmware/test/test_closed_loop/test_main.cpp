// Simulação em malha fechada (software-in-the-loop): planta FOPDT + PID com
// feedforward + FSM + estalos sintéticos. Reproduz no PC o mesmo laço que roda
// na ControlTask do ESP32 e verifica os critérios da Fase 4 (seção 3.5.4).
#include <unity.h>

#include <cmath>
#include <cstdio>
#include <deque>

#include "crack_detector.h"
#include "default_profiles.h"
#include "fsm.h"
#include "pid.h"

using namespace roaster;

void setUp() {}
void tearDown() {}

// Planta: tau * dT/dt = K * u(t - theta) + T_amb - T  (Euler, passo de 1 s)
struct FopdtPlant {
  float k, tau, theta, t_amb, temp;
  std::deque<float> delay;
  FopdtPlant(float k_, float tau_, float theta_, float t_amb_)
      : k(k_), tau(tau_), theta(theta_), t_amb(t_amb_), temp(t_amb_),
        delay(static_cast<size_t>(theta_), 0.0f) {}
  float sink = 0.0f;  // calor absorvido pelos grãos frios [°C equivalentes de K*u]
  float step(float u) {
    delay.push_back(u);
    const float u_eff = delay.front();
    delay.pop_front();
    temp += (k * u_eff + t_amb - temp - sink) / tau;
    return temp;
  }
};

struct RunResult {
  bool done = false;
  bool fc_acoustic = false;
  float mean_abs_err = 0.0f;
  float max_abs_err = 0.0f;
  float iae = 0.0f;
  float dtr = 0.0f;
  float fc_time = -1.0f;
  int events = 0;
  float u_charge = 0.0f;     // potência no instante da carga
  float u_min_30s = 1e9f;    // menor potência nos primeiros 30 s após a carga
  float bt_min = 1e9f;       // vale da BT após a carga (turning point)
  float t_bt_min = 0.0f;
  float sp_jump_max = 0.0f;  // maior variação do SP entre dois ciclos da torra
  DropReason drop = DropReason::None;
};

// Carga: a BT parte do ar quente e cai pelo calor absorvido pelos grãos (bean_sink,
// decai em 30 s), como nas torras de 16 e 17/11/2026 — a leitura nunca salta.
// bean_sink = 0 reproduz o modelo antigo (leitura derrubada para 80 °C num passo).
static RunResult runRoast(const Profile& profile, float plant_k, float plant_tau, float plant_theta,
                          bool cracks_audible = true, float bean_sink = 90.0f) {
  // Modelo "identificado" (usado pelo feedforward e pela sintonia).
  FopdtModel model;
  model.k = 2.6f;
  model.tau = 90.0f;
  model.theta = 8.0f;
  model.t_amb = 25.0f;

  // Sintonia SIMC (Skogestad) com tau_c = theta: Kc = tau / (K (tau_c + theta)), Ti = min(tau, 4(tau_c+theta))
  const float tau_c = model.theta;
  const float kc = model.tau / (model.k * (tau_c + model.theta));
  const float ti = fminf(model.tau, 4.0f * (tau_c + model.theta));
  PidConfig pc;
  pc.gains = {kc, kc / ti, 0.0f};
  Pid pid(pc);

  FopdtPlant plant(plant_k, plant_tau, plant_theta, 25.0f);
  RoastFsm fsm;
  fsm.setProfile(profile);
  PopWindow pops;

  RunResult r;
  HeaterMode prev_mode = HeaterMode::Off;
  float sp_prev = 0.0f;
  float u = 0.0f;
  int err_n = 0;
  float next_pop = -1.0f;

  for (int t = 0; t < 3600; ++t) {
    const float bt = plant.temp;
    FsmInputs in;
    in.t_s = static_cast<float>(t);
    in.bt_c = bt;
    in.pops_in_window = pops.countSince(static_cast<uint32_t>(t) * 1000u,
                                       static_cast<uint32_t>(fsm.config().fc_window_s * 1000.0f));
    in.cmd_start = (t == 0);
    // Operador carrega os grãos quando a câmara está pré-aquecida.
    if (fsm.state() == State::Preheat && bt >= profile.charge_temp_c - 3.0f) in.cmd_charge = true;

    const FsmOutputs o = fsm.step(in);
    if (o.event != RoastEvent::None) r.events++;
    if (o.event == RoastEvent::Drop) r.drop = o.drop_reason;
    if (o.event == RoastEvent::Charge) {
      r.u_charge = u;
      if (bean_sink <= 0.0f) plant.temp = 80.0f;  // grãos frios derrubam a leitura
    }
    plant.sink = (bean_sink > 0.0f && o.roast_time_s > 0.0f && o.state == State::Drying)
                     ? bean_sink * expf(-o.roast_time_s / 30.0f)
                     : 0.0f;
    if (o.event == RoastEvent::FirstCrack) r.fc_acoustic = true;

    if (o.heater == HeaterMode::Pid) {
      if (prev_mode != HeaterMode::Pid) pid.reset(bt);
      const float ff = fopdtFeedforward(model, o.sp_c, o.sp_slope_c_per_s);
      u = pid.update(o.sp_c, bt, ff);
    } else if (o.heater == HeaterMode::OpenLoop) {
      u = o.open_loop_pct;
    } else {
      u = 0.0f;
    }
    prev_mode = o.heater;
    if (o.state == State::Drying && o.roast_time_s <= 30.0f && u < r.u_min_30s) r.u_min_30s = u;
    if (o.state == State::Drying && bt < r.bt_min) {
      r.bt_min = bt;
      r.t_bt_min = o.roast_time_s;
    }
    if ((o.state == State::Drying || o.state == State::Maillard) && o.event != RoastEvent::Charge &&
        fabsf(o.sp_c - sp_prev) > r.sp_jump_max)
      r.sp_jump_max = fabsf(o.sp_c - sp_prev);
    sp_prev = o.sp_c;

    // Critério de rastreamento: fase de torra, após o transitório da carga (60 s).
    const bool tracking = (o.state == State::Drying || o.state == State::Maillard ||
                           o.state == State::Development) && o.roast_time_s >= 60.0f;
    if (tracking) {
      const float e = fabsf(o.sp_c - bt);
      r.iae += e;  // eq. (7), Ts = 1 s
      r.mean_abs_err += e;
      r.max_abs_err = fmaxf(r.max_abs_err, e);
      err_n++;
    }

    // Estalos sintéticos: começam quando a BT passa de 190 °C (FC ouvido a 190-198 °C nas
    // torras de 16 e 17/11/2026, antes do fallback de 195 °C), um a cada 2 s.
    if (cracks_audible && o.state == State::Maillard && bt >= 190.0f) {
      if (next_pop < 0.0f) next_pop = static_cast<float>(t);
      if (static_cast<float>(t) >= next_pop) {
        pops.add(static_cast<uint32_t>(t) * 1000u);
        next_pop += 2.0f;
      }
    }

    if (o.state == State::Done) {
      r.done = true;
      r.dtr = o.dtr;
      r.fc_time = o.fc_time_s;
      break;
    }
    plant.step(u);
  }
  if (err_n) r.mean_abs_err /= static_cast<float>(err_n);
  return r;
}

static void report(const char* name, const RunResult& r) {
  printf("[%s] done=%d fcAcoustic=%d fc=%.0fs DTR=%.3f IAE=%.0f °C·s mean|e|=%.2f max|e|=%.2f\n",
         name, r.done, r.fc_acoustic, r.fc_time, r.dtr, r.iae, r.mean_abs_err, r.max_abs_err);
}

static void checkNominal(const Profile& p) {
  const RunResult r = runRoast(p, 2.6f, 90.0f, 8.0f);
  report(p.name, r);
  TEST_ASSERT_TRUE(r.done);
  TEST_ASSERT_TRUE(r.fc_acoustic);
  TEST_ASSERT_EQUAL(6, r.events);  // START, CHARGE, DRY_END, FC, DROP, COOL_END
  TEST_ASSERT_TRUE(r.mean_abs_err <= 1.5f);  // RNF-01
  // Sem câmera na simulação o corte por cor não atua: termina no teto de DTR ou, se a BT
  // chegar antes ao limite do perfil (LTLT com FC sintético a 200 °C), pela BT máxima.
  if (r.drop == DropReason::Dtr) {
    TEST_ASSERT_FLOAT_WITHIN(0.01f, p.dtr_target, r.dtr);
  } else {
    TEST_ASSERT_TRUE(r.drop == DropReason::MaxTemp);
    TEST_ASSERT_TRUE(r.dtr < p.dtr_target);
  }
}

void test_htst_nominal() { checkNominal(profile_htst()); }
void test_mtmt_nominal() { checkNominal(profile_mtmt()); }
void test_ltlt_nominal() { checkNominal(profile_ltlt()); }

void test_robust_to_model_mismatch() {
  // Planta real 15 % mais "fraca", 20 % mais lenta e com mais atraso que o modelo.
  const RunResult r = runRoast(profile_mtmt(), 2.2f, 110.0f, 10.0f);
  report("MTMT mismatch", r);
  TEST_ASSERT_TRUE(r.done);
  TEST_ASSERT_TRUE(r.mean_abs_err <= 3.0f);
}

// Carga como nas torras de 16 e 17/11/2026 (a BT lê o ar quente e cai com os grãos
// frios): a BT acompanha o vale da curva do MTMT (110 °C aos 75 s) e o SP não salta.
void test_charge_transient_follows_turning_point() {
  const RunResult r = runRoast(profile_mtmt(), 2.6f, 90.0f, 8.0f, true, 90.0f);
  report("MTMT carga real", r);
  printf("    vale da BT = %.1f C aos %.0f s | potencia minima nos 30 s = %.1f %% | "
         "maior passo do SP = %.2f C\n",
         r.bt_min, r.t_bt_min, r.u_min_30s, r.sp_jump_max);
  const Profile mt = profile_mtmt();
  TEST_ASSERT_TRUE(r.done);
  TEST_ASSERT_FLOAT_WITHIN(5.0f, mt.setpoint(mt.turningPointTime()), r.bt_min);
  TEST_ASSERT_FLOAT_WITHIN(25.0f, mt.turningPointTime(), r.t_bt_min);
  TEST_ASSERT_TRUE(r.sp_jump_max < 2.0f);  // SP sem degrau
  TEST_ASSERT_TRUE(r.mean_abs_err <= 1.5f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, profile_mtmt().dtr_target, r.dtr);
}

void test_fallback_when_crack_is_not_heard() {
  const RunResult r = runRoast(profile_mtmt(), 2.6f, 90.0f, 8.0f, false);
  report("MTMT sem audio", r);
  TEST_ASSERT_TRUE(r.done);
  TEST_ASSERT_FALSE(r.fc_acoustic);
  TEST_ASSERT_TRUE(r.fc_time > 0.0f);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_htst_nominal);
  RUN_TEST(test_mtmt_nominal);
  RUN_TEST(test_ltlt_nominal);
  RUN_TEST(test_robust_to_model_mismatch);
  RUN_TEST(test_fallback_when_crack_is_not_heard);
  RUN_TEST(test_charge_transient_follows_turning_point);
  return UNITY_END();
}
