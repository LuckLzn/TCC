// Firmware do controlador do torrador (ESP32 DevKit v1).
//
// Tarefas FreeRTOS (RNF-04):
//   Core 1  ControlTask (prio 5, 1 Hz): MAX6675 -> RoR -> segurança -> FSM -> PID -> dimmer/soprador
//   Core 1  CommTask    (prio 2): USB serial (Artisan TC4 ou LOG CSV) e comandos
//   Core 0  AudioTask   (prio 4): I2S-ADC (~87 kHz, blocos de 512) -> Hann -> FFT -> detector de estalos
//   Core 0  CamRxTask   (prio 3): recebe HSV/LAB da placa da câmera pela UART2
//
// Comunicação entre tarefas: filas (comandos, estalos) e um mutex para o estado
// compartilhado. Só a CommTask escreve na USB serial.
#include <Arduino.h>
#include <esp_task_wdt.h>

#ifndef CAM_ESPNOW
#define CAM_ESPNOW 1  // 1 = também recebe a linha $CAM por ESP-NOW
#endif
#if CAM_ESPNOW
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#endif

#include "audio.h"
#include "cam_link.h"
#include "commands.h"
#include "config.h"
#include "crack_detector.h"
#include "default_profiles.h"
#include "dimmer.h"
#include "fan.h"
#include "fsm.h"
#include "max6675.h"
#include "pid.h"
#include "ror.h"
#include "safety.h"
#include "settings.h"
#include "temp_filter.h"


using namespace roaster;

namespace {

// ---------------------------------------------------------------------------
// Estado compartilhado
// ---------------------------------------------------------------------------
struct Telemetry {
  uint32_t seq = 0;
  uint32_t t_ms = 0;
  State state = State::Idle;
  float bt = 0, sp = 0, ror = 0, heater = 0, fan = 0;
  bool tc_ok = false;
  bool cam_ok = false;
  CamSample cam;              // última leitura válida (mantida nas janelas vazias)
  CamSample cam_raw;          // última linha $CAM recebida (n_ok, n_tot, frac_valida)
  uint32_t cam_link_ms = 0;   // idade da última linha $CAM (enlace UART)
  uint32_t cam_bad = 0;       // linhas $CAM corrompidas (checksum/formato), acumulado
  uint32_t cam_rst = 0;       // reinícios da câmera detectados (relógio dela voltou), acumulado
  uint8_t pops = 0;
  bool armed = false;
  float snr = 0;
  RoastEvent event = RoastEvent::None;
  DropReason drop = DropReason::None;
  float roast_s = 0, dev_s = 0, dtr = 0, fc_s = -1;
  Fault fault = Fault::None;
  bool preheat_ready = false;
};

SemaphoreHandle_t g_mtx;
Telemetry g_tel;
Settings g_settings;
CamSample g_cam;          // última leitura válida (n_ok > 0 e frac_valida >= mínimo)
CamSample g_cam_raw;      // última linha $CAM recebida, válida ou não
uint32_t g_cam_rx_ms = 0;     // última linha $CAM íntegra (enlace vivo)
uint32_t g_cam_good_ms = 0;   // última leitura válida
uint32_t g_cam_lines = 0, g_cam_bad = 0;
uint32_t g_cam_resets = 0;  // millis() da câmera voltou para trás: ela reiniciou
uint32_t g_cam_new_uart = 0, g_cam_new_now = 0;  // linhas aceitas 1ª vez por cada caminho
bool g_now_ok = false;
struct NowLine { char s[160]; };
QueueHandle_t g_now_q;  // linhas $CAM do ESP-NOW: callback do Wi-Fi -> camRxTask

char g_cam_boot[64] = "";   // última linha "# cam boot ..." (motivo do reinício)
char g_cam_info[120] = "";  // última linha "#..." enviada pela câmera (resposta a INFO)

QueueHandle_t g_cmd_q;  // Command: CommTask/botão -> ControlTask
QueueHandle_t g_pop_q;  // uint32_t (millis do estalo): AudioTask -> ControlTask

volatile bool g_audio_active = false;
volatile bool g_audio_ok = false;
volatile float g_audio_snr = 0.0f;
float g_audio_snr_peak = 0.0f;  // pico da relação da banda desde a última linha D (protegido por g_mtx)
volatile float g_audio_fs = 0.0f;
volatile bool g_crack_cfg_dirty = true;

struct Lock {
  Lock() { xSemaphoreTake(g_mtx, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(g_mtx); }
};

Max6675 g_tc(pins::kTcSck, pins::kTcCs, pins::kTcSo);
static TempFilter g_temp_filter;

// ---------------------------------------------------------------------------
// ControlTask — Core 1, 1 Hz
// ---------------------------------------------------------------------------
void controlTask(void*) {
  esp_task_wdt_add(nullptr);

  RoastFsm fsm;
  PidConfig pid_cfg;
  pid_cfg.out_max = dimmer::kMaxPowerPct;  // o PID "sabe" o teto real do dimmer (anti-windup correto)
  Pid pid(pid_cfg);
  RorEstimator ror(30);

  // Um único limiar de soprador para o intertravamento e para o monitor de segurança,
  // e TC_STALE com folga maior que a janela de rejeição do TempFilter
  // (accept_after rejeições seguidas a 1 Hz + 1 ciclo de margem).
  SafetyConfig safety_cfg;
  safety_cfg.min_fan_for_heat_pct = cfg::kMinSafeFanPct;
  safety_cfg.tc_stale_ms =
      (TempFilterConfig().accept_after + 1u) * cfg::kControlPeriodMs + cfg::kControlPeriodMs / 2;
  SafetyMonitor safety(safety_cfg);
  PopWindow pops;

  Profile profile;
  {
    Lock l;
    if (!profileByName(g_settings.profile, profile)) profile = profile_mtmt();
  }
  fsm.setProfile(profile);

  float bt = 0.0f;
  bool tc_open = false, tc_ok = false;
  uint32_t last_tc_ok_ms = millis();
  float fan_override = -1.0f;  // <0: soprador automático (definido pelo perfil/FSM)
  HeaterMode prev_mode = HeaterMode::Off;
  bool crack_armed = false;
  uint32_t fan_on_since_ms = 0;
  uint32_t last_cam_ms = 0;  // carimbo da última linha $CAM entregue à FSM
  float u_pid_last = 0.0f;   // última saída do PID (aprendizado do ganho do pré-aquecimento)
  float sp_last = 0.0f, bt_last = 0.0f;

  TickType_t last_wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(cfg::kControlPeriodMs));
    esp_task_wdt_reset();
    const uint32_t now = millis();
    const float t = now / 1000.0f;

    // 1) Termopar
    float raw_temp = bt;
    const bool driver_ok = g_tc.read(raw_temp, tc_open);

    float filtered_temp = bt;
    tc_ok = g_temp_filter.push(raw_temp, driver_ok, filtered_temp);
    if (tc_ok) {
      bt = filtered_temp;
      last_tc_ok_ms = now;
      ror.add(t, bt);
    }

    // 2) Comandos
    FsmInputs in;
    in.t_s = t;
    in.bt_c = bt;
    Command c;
    while (xQueueReceive(g_cmd_q, &c, 0) == pdTRUE) {
      switch (c.type) {
        case CmdType::Start: {
          // START só tem efeito em IDLE/DONE: não troca o perfil nem zera o RoR no meio da torra.
          if (fsm.state() != State::Idle && fsm.state() != State::Done) break;
          Profile p;
          if (c.text[0] && profileByName(c.text, p)) {
            profile = p;
            fsm.setProfile(profile);
            Lock l;
            strncpy(g_settings.profile, profile.name, sizeof(g_settings.profile) - 1);
          }
          in.cmd_start = true;
          ror.reset();
          fan_override = -1.0f;
          break;
        }
        case CmdType::Charge: in.cmd_charge = true; break;
        case CmdType::Drop: in.cmd_drop = true; break;
        case CmdType::Abort: in.cmd_abort = true; break;
        case CmdType::Reset:
          in.cmd_reset = true;
          fan_override = -1.0f;
          break;
        case CmdType::Step:
          in.cmd_step = true;
          in.cmd_pct = c.args[0];
          break;
        case CmdType::Manual:
        case CmdType::Ot1:  // Artisan: controle manual da resistência
          in.cmd_manual = true;
          in.cmd_pct = c.args[0];
          break;
        case CmdType::Fan:
        case CmdType::Ot2:
          fan_override = c.nargs ? c.args[0] : -1.0f;
          break;
        case CmdType::Gains: {
          Lock l;
          if (c.nargs >= 3) g_settings.gains = {c.args[0], c.args[1], c.args[2]};
          break;
        }
        case CmdType::Model: {
          Lock l;
          if (c.nargs >= 1) g_settings.model.k = c.args[0];
          if (c.nargs >= 2) g_settings.model.tau = c.args[1];
          if (c.nargs >= 3) g_settings.model.theta = c.args[2];
          if (c.nargs >= 4) g_settings.model.t_amb = c.args[3];
          break;
        }
        case CmdType::Crack: {
          Lock l;
          if (c.nargs >= 1) g_settings.crack_threshold = c.args[0];
          if (c.nargs >= 2) g_settings.crack_band_over_low = c.args[1];
          g_crack_cfg_dirty = true;
          break;
        }
        case CmdType::ZcOffset: {
          Lock l;
          g_settings.zc_offset_us = static_cast<int32_t>(c.args[0]);
          dimmer::setZeroCrossOffsetUs(g_settings.zc_offset_us);
          break;
        }
        case CmdType::Save: {
          Settings copy;
          {
            Lock l;
            copy = g_settings;
          }
          settings::save(copy);
          break;
        }
        default: break;
      }
    }
    PidGains gains;
    FopdtModel model;
    float preheat_k;
    const int pk_idx = preheatIndex(profile.name);
    {
      Lock l;
      gains = g_settings.gains;
      model = g_settings.model;
      preheat_k = g_settings.preheat_k[pk_idx];
    }
    pid.setGains(gains);

    // 3) Estalos detectados pelo microfone
    uint32_t pop_ms;
    while (xQueueReceive(g_pop_q, &pop_ms, 0) == pdTRUE) {
      if (crack_armed) {
        pops.add(pop_ms);
      }
    }

    if (!crack_armed) {
      pops.reset();  // descarta ruídos antes de armar (Maillard >= 190 °C)
      in.pops_in_window = 0;
    } else {
      in.pops_in_window = pops.countSince(now, static_cast<uint32_t>(fsm.config().fc_window_s * 1000.0f)); // janela para confirmar FC
    }

    // 4) Cor
    CamSample cam, cam_raw;
    uint32_t cam_rx, cam_good;
    {
      Lock l;
      cam = g_cam;
      cam_raw = g_cam_raw;
      cam_rx = g_cam_rx_ms;
      cam_good = g_cam_good_ms;
    }
    // cam_ok indica falha real (sem leitura válida há kCamStaleMs), não um quadro ruim.
    const bool cam_ok = cam_good != 0 && now - cam_good < cfg::kCamStaleMs;
    const uint32_t cam_link_ms = cam_rx != 0 ? now - cam_rx : UINT32_MAX;
    in.color_valid = cam_ok;
    in.hue_deg = cam.h;
    in.l_star = cam.l;  // critério principal de corte por cor (drop_l_star)
    // Só leitura nova conta para o critério de cor: janela vazia da câmera (mantém a
    // cor anterior) e a mesma janela lida em 2 ciclos (relógios de 1 Hz independentes)
    // pausam o integrador da FSM.
    in.color_fresh = cam.cam_ms != last_cam_ms;
    last_cam_ms = cam.cam_ms;

    // 5) Segurança com os atuadores atuais, depois FSM
    SafetyInputs si;
    si.now_ms = now;
    si.bt_c = bt;
    si.tc_open = tc_open;
    si.last_tc_ok_ms = last_tc_ok_ms;
    si.heater_pct = dimmer::power();
    si.last_zc_ms = dimmer::lastZeroCrossMs();
    si.fan_pct = fan::duty();
    Fault fault = safety.check(si);
    if (in.cmd_reset && fault != Fault::None && safety.clear(si)) fault = Fault::None;
    in.fault = fault;

    const FsmOutputs o = fsm.step(in);
    crack_armed = o.crack_armed;
    if (o.event == RoastEvent::Charge) pops.reset();

    // 6) Lei de controle
    if (o.event == RoastEvent::Charge) {
      // Reaprende o ganho da câmara vazia se o pré-aquecimento estava assentado.
      if (u_pid_last > 5.0f && u_pid_last < 95.0f && fabsf(sp_last - bt_last) <= 1.5f) {
        const float k_new = (bt_last - model.t_amb) / u_pid_last;
        if (k_new > 0.5f && k_new < 6.0f) {
          preheat_k = 0.5f * preheat_k + 0.5f * k_new;
          Lock l;
          g_settings.preheat_k[pk_idx] = preheat_k;  // só do perfil em uso; SAVE grava na NVS
        }
      }
    }
    float u = 0.0f;
    if (o.heater == HeaterMode::Pid) {
      // PREHEAT -> DRYING não reinicia o PID: a integral do pré-aquecimento segue.
      if (prev_mode != HeaterMode::Pid) pid.reset(bt);
      FopdtModel m = model;
      if (o.state == State::Preheat && preheat_k > 0.0f) m.k = preheat_k;  // câmara vazia
      pid.setIntegralBand(o.state == State::Preheat ? cfg::kPreheatIntegralBandC : 0.0f);
      u = pid.update(o.sp_c, bt, fopdtFeedforward(m, o.sp_c, o.sp_slope_c_per_s));
      u_pid_last = u;
    } else if (o.heater == HeaterMode::OpenLoop) {
      u = o.open_loop_pct;
    }
    prev_mode = o.heater;
    sp_last = o.sp_c;
    bt_last = bt;

    float fan_pct = o.fan_pct;
    const bool forced_fan = o.state == State::Cooling || o.state == State::Fault;
    if (fan_override >= 0.0f && !forced_fan) fan_pct = fan_override;

    // Intertravamento instantâneo (0 ms) + 2 s de pré-ventilação antes de energizar a resistência
    bool interlocked = false;
    if (fan_pct < cfg::kMinSafeFanPct) {
      fan_on_since_ms = 0;
      interlocked = true;
    } else {
      if (fan_on_since_ms == 0) fan_on_since_ms = now;
      if (now - fan_on_since_ms < cfg::kFanSpinUpMs) interlocked = true;
    }
    if (interlocked) {
      u = 0.0f;
      // A saída real é 0: sem isso o integrador continuaria acumulando (windup).
      if (o.heater == HeaterMode::Pid) pid.reset(bt);
    }

    // 7) Segurança com os valores que serão aplicados (soprador x resistência)
    si.heater_pct = u;
    si.fan_pct = fan_pct;
    fault = safety.check(si);
    if (fault != Fault::None) {
      u = 0.0f;
      fan_pct = 100.0f;
    }
    dimmer::setPower(u);
    fan::setDuty(fan_pct);

    // 8) Áudio só roda durante a torra (piso de ruído adapta ao soprador)
    g_audio_active = o.state == State::Drying || o.state == State::Maillard ||
                     o.state == State::Development;
    digitalWrite(pins::kLed, fault != Fault::None ? (now / 250) % 2 : (u > 0.5f));

    // 9) Telemetria
    {
      Lock l;
      g_tel.seq++;
      g_tel.t_ms = now;
      g_tel.state = o.state;
      g_tel.bt = bt;
      g_tel.sp = o.heater == HeaterMode::Pid ? o.sp_c : 0.0f;
      g_tel.ror = ror.rorPerMin();
      g_tel.heater = u;
      g_tel.fan = fan_pct;
      g_tel.tc_ok = tc_ok;
      g_tel.cam_ok = cam_ok;
      g_tel.cam = cam;
      g_tel.cam_raw = cam_raw;
      g_tel.cam_link_ms = cam_link_ms;
      g_tel.cam_bad = g_cam_bad;
      g_tel.cam_rst = g_cam_resets;
      g_tel.pops = static_cast<uint8_t>(in.pops_in_window);
      g_tel.armed = o.crack_armed;
      g_tel.snr = g_audio_snr_peak;  // pico do último ~1 s, comparável a crack_threshold
      g_audio_snr_peak = 0.0f;
      g_tel.event = o.event;
      g_tel.drop = o.drop_reason;
      g_tel.roast_s = o.roast_time_s;
      g_tel.dev_s = o.dev_time_s;
      g_tel.dtr = o.dtr;
      g_tel.fc_s = o.fc_time_s;
      g_tel.fault = fault;
      g_tel.preheat_ready = o.preheat_ready;
    }
  }
}

// ---------------------------------------------------------------------------
// AudioTask — Core 0
// ---------------------------------------------------------------------------
void audioTask(void*) {
  static float block[cfg::kAudioBlock];
  static CrackDetector detector;
  g_audio_ok = audio::begin(cfg::kAudioFs);
  if (!g_audio_ok) vTaskDelete(nullptr);

  bool was_active = false;
  uint32_t samples = 0, t0 = millis();
  for (;;) {
    if (!audio::readBlock(block, cfg::kAudioBlock)) continue;
    samples += cfg::kAudioBlock;
    const uint32_t now = millis();

    if (now - t0 >= 2000) {
      g_audio_fs = samples * 1000.0f / (now - t0);
      samples = 0;
      t0 = now;

      // Sincroniza fs_hz do detector com a taxa real medida (apenas fora da detecção ativa)
      if (!g_audio_active &&
          g_audio_fs > 8000.0f && g_audio_fs < 100000.0f &&
          std::fabs(g_audio_fs - detector.config().fs_hz) > 0.03f * g_audio_fs) {
        CrackDetectorConfig c = detector.config();
        c.fs_hz = g_audio_fs;
        c.n = cfg::kAudioBlock;
        detector.configure(c);
      }
    }

    if (g_crack_cfg_dirty) {
      CrackDetectorConfig c = detector.config();
      c.fs_hz = (g_audio_fs > 8000.0f && g_audio_fs < 100000.0f) ? g_audio_fs : cfg::kAudioFs;
      c.n = cfg::kAudioBlock;
      {
        Lock l;
        c.threshold = g_settings.crack_threshold;
        c.band_over_low = g_settings.crack_band_over_low;
      }
      detector.configure(c);
      g_crack_cfg_dirty = false;
    }

    const bool active = g_audio_active;
    if (active && !was_active) {
      detector.reset();
      xQueueReset(g_pop_q);  // garante fila limpa ao iniciar a detecção
      Lock l;
      g_audio_snr_peak = 0.0f;  // não herda pico da torra anterior
    }
    was_active = active;
    if (!active) continue;

    if (detector.process(block)) xQueueSend(g_pop_q, &now, 0);
    g_audio_snr = detector.snr();

    // Máximo dos 2 quadros sobrepostos deste bloco; consumePeakSnr() rearma o pico interno.
    const float pk = detector.consumePeakSnr();
    {
      Lock l;
      if (pk > g_audio_snr_peak) g_audio_snr_peak = pk;
    }
  }
}
// ---------------------------------------------------------------------------
// CamRxTask — Core 0
// ---------------------------------------------------------------------------
constexpr uint8_t kEspNowChannel = 1;  // o mesmo da câmera

// A mesma linha chega pela UART e pelo ESP-NOW: a segunda cópia (mesmo cam_ms) é
// descartada, e os contadores dizem qual caminho entregou primeiro.
void ingestCamLine(const char* line, size_t n, bool via_now) {
  CamSample s;
  if (parseCamLine(line, s)) {
    Lock l;
    if (g_cam_lines > 0 && s.cam_ms <= g_cam_raw.cam_ms && g_cam_raw.cam_ms - s.cam_ms < 2000u)
      return;  // cópia de uma janela já recebida
    const uint32_t t = millis();
    if (g_cam_lines > 0 && s.cam_ms + 2000u < g_cam_raw.cam_ms) g_cam_resets++;
    g_cam_raw = s;
    g_cam_rx_ms = t;
    if (s.fresh(cfg::kCamMinValidFrac)) {  // janela vazia (frame_nok) mantém a anterior
      g_cam = s;
      g_cam_good_ms = t;
    }
    g_cam_lines++;
    if (via_now) g_cam_new_now++; else g_cam_new_uart++;
  } else if (!via_now && n > 0 && line[0] == '$') {
    Lock l;
    g_cam_bad++;
  } else if (!via_now && n > 0 && line[0] == '#') {
    Lock l;
    if (!strncmp(line, "# cam boot", 10))
      strncpy(g_cam_boot, line, sizeof(g_cam_boot) - 1);
    else
      strncpy(g_cam_info, line, sizeof(g_cam_info) - 1);
  }
}

#if CAM_ESPNOW
void onEspNowRecv(const uint8_t*, const uint8_t* data, int len) {
  if (len <= 0 || len >= static_cast<int>(sizeof(NowLine::s))) return;
  NowLine m;
  memcpy(m.s, data, len);
  m.s[len] = '\0';
  xQueueSend(g_now_q, &m, 0);  // callback do Wi-Fi: só enfileira
}

bool espNowBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_ps(WIFI_PS_NONE);  // sem modem sleep: não perde pacote
  esp_wifi_set_channel(kEspNowChannel, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) return false;
  return esp_now_register_recv_cb(onEspNowRecv) == ESP_OK;
}
#endif

void camRxTask(void*) {
  Serial2.begin(cfg::kCamBaud, SERIAL_8N1, pins::kCamRx, pins::kCamTx);

  static char line[160];
  #if CAM_ESPNOW
    static NowLine m;
  #endif
  size_t n = 0;
  for (;;) {
    while (Serial2.available()) {
      const char ch = static_cast<char>(Serial2.read());
      if (ch == '\n') {
        line[n] = '\0';
        ingestCamLine(line, n, false);
        n = 0;
      } else if (n < sizeof(line) - 1) {
        line[n++] = ch;
      } else {
        n = 0;  // linha longa demais: descarta
      }
    }
#if CAM_ESPNOW
    while (xQueueReceive(g_now_q, &m, 0) == pdTRUE) ingestCamLine(m.s, strlen(m.s), true);
#endif
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ---------------------------------------------------------------------------
// CommTask — Core 1 (USB serial)
// ---------------------------------------------------------------------------
void printHeader() {
  Serial.println(
      "H,t_ms,state,bt,sp,ror,heater,fan,hue,sat,val,L,a,b,cam_ok,pops,armed,snr,event,drop,"
      "roast_s,dev_s,dtr,fc_s,fault,cam_n,cam_ntot,cam_vf,cam_link_ms,cam_bad,cam_rst");
}

void printLogLine(const Telemetry& t) {
  Serial.printf(
      "D,%lu,%s,%.2f,%.2f,%.2f,%.1f,%.1f,%.2f,%.4f,%.4f,%.2f,%.2f,%.2f,%d,%u,%d,%.2f,%s,%s,%.1f,"
      "%.1f,%.4f,%.1f,%s,%u,%u,%.3f,%ld,%lu,%lu\n",
      static_cast<unsigned long>(t.t_ms), stateName(t.state), t.bt, t.sp, t.ror, t.heater, t.fan,
      t.cam.h, t.cam.s, t.cam.v, t.cam.l, t.cam.a, t.cam.b, t.cam_ok ? 1 : 0, t.pops,
      t.armed ? 1 : 0, t.snr, eventName(t.event), dropReasonName(t.drop), t.roast_s, t.dev_s, t.dtr,
      t.fc_s, faultName(t.fault), static_cast<unsigned>(t.cam_raw.frames),
      static_cast<unsigned>(t.cam_raw.frames_total), t.cam_raw.valid_frac,
      t.cam_link_ms == UINT32_MAX ? -1L : static_cast<long>(t.cam_link_ms),
      static_cast<unsigned long>(t.cam_bad), static_cast<unsigned long>(t.cam_rst));
}

void printStatus() {
  Settings s;
  Telemetry t;
  uint32_t lines, bad, new_uart, new_now;
  char info[sizeof(g_cam_info)];
  char boot[sizeof(g_cam_boot)];
  uint32_t resets;
  {
    Lock l;
    s = g_settings;
    t = g_tel;
    lines = g_cam_lines;
    bad = g_cam_bad;
    resets = g_cam_resets;
    new_uart = g_cam_new_uart;
    new_now = g_cam_new_now;
    memcpy(info, g_cam_info, sizeof(info));
    memcpy(boot, g_cam_boot, sizeof(boot));
  }
  Serial.printf("# estado=%s perfil=%s BT=%.2f SP=%.2f pot=%.1f%% fan=%.1f%% falha=%s pronto=%d\n",
                stateName(t.state), s.profile, t.bt, t.sp, t.heater, t.fan, faultName(t.fault),
                t.preheat_ready);
  Serial.printf(
      "# PID kp=%.4f ki=%.5f kd=%.4f | modelo K=%.3f tau=%.1f theta=%.1f Tamb=%.1f | "
      "K pre-aquec. H/M/L=%.3f/%.3f/%.3f\n",
      s.gains.kp, s.gains.ki, s.gains.kd, s.model.k, s.model.tau, s.model.theta, s.model.t_amb,
      s.preheat_k[0], s.preheat_k[1], s.preheat_k[2]);
  Serial.printf("# crack thr=%.2f b/l=%.2f | audio ok=%d fs_medida=%.0f Hz | ZC n=%lu off=%ld us\n",
                s.crack_threshold, s.crack_band_over_low, g_audio_ok, g_audio_fs,
                static_cast<unsigned long>(dimmer::zeroCrossCount()),
                static_cast<long>(s.zc_offset_us));
  Serial.printf(
      "# camera ok=%d linhas=%lu erros=%lu H=%.1f L=%.1f | ultima janela n_ok=%u n_tot=%u vf=%.2f "
      "ha %ld ms | modo=%s\n",
      t.cam_ok, static_cast<unsigned long>(lines), static_cast<unsigned long>(bad), t.cam.h, t.cam.l,
      static_cast<unsigned>(t.cam_raw.frames), static_cast<unsigned>(t.cam_raw.frames_total),
      t.cam_raw.valid_frac, t.cam_link_ms == UINT32_MAX ? -1L : static_cast<long>(t.cam_link_ms),
      s.artisan_mode ? "ARTISAN" : "LOG");
  Serial.printf("# camera reinicios=%lu %s\n", static_cast<unsigned long>(resets),
                boot[0] ? boot : "");
  Serial.printf("# camera enlaces: espnow=%s | janelas novas pela UART=%lu, so pelo ESP-NOW=%lu\n",
              g_now_ok ? "ok" : "off", static_cast<unsigned long>(new_uart),
              static_cast<unsigned long>(new_now));
  if (info[0]) Serial.println(info);
}

void printHelp() {
  Serial.println(
      "# Comandos: START;<HTST|MTMT|LTLT>  CHARGE  DROP  ABORT  RESET  STEP;<pct>  MANUAL;<pct>\n"
      "#           FAN;<pct> (FAN sem valor = automático)  GAINS;kp;ki;kd  MODEL;K;tau;theta;Tamb\n"
      "#           CRACK;thr;band_over_low  ZCOFF;<us>  SAVE  STATUS  MODE;<LOG|ARTISAN>\n"
      "#           CAM:<cmd> repassa para a câmera (LOCK, EXP;aec;agc, ROI;x;y;w;h, LED;pct, SAVE, INFO)\n"
      "# Artisan (TC4): READ CHAN UNITS FILT OT1 OT2");
}

void handleLine(const char* line) {
  if (strncasecmp(line, "CAM:", 4) == 0) {
    Serial2.print(line + 4);
    Serial2.print('\n');
    return;
  }
  Command c;
  if (!parseCommand(line, c)) {
    bool artisan;
    {
      Lock l;
      artisan = g_settings.artisan_mode;
    }
    if (!artisan && c.type == CmdType::Unknown) Serial.println("# comando desconhecido (HELP)");
    return;
  }
  switch (c.type) {
    case CmdType::Read: {
      Telemetry t;
      float amb;
      {
        Lock l;
        t = g_tel;
        amb = g_settings.model.t_amb;
      }
      // CHAN;1200 no Artisan: ET = canal 1 (SP), BT = canal 2 (BT).
      // Canais extras 3 e 4: potência da resistência [%] e matiz [°].
      const float ch[4] = {t.sp, t.bt, t.heater, t.cam.h};
      char buf[64];
      if (formatTc4Read(amb, ch, 4, buf, sizeof(buf))) Serial.print(buf);
      break;
    }
    case CmdType::Chan: Serial.printf("# Active channels set to %s\n", c.text); break;
    case CmdType::Units: Serial.println("# Units changed to C"); break;
    case CmdType::Filt: Serial.println("# Filter set"); break;
    case CmdType::Mode: {
      const bool artisan = strncmp(c.text, "ART", 3) == 0;
      {
        Lock l;
        g_settings.artisan_mode = artisan;
      }
      if (!artisan) printHeader();
      break;
    }
    case CmdType::Status: printStatus(); break;
    case CmdType::Help: printHelp(); break;
    default:
      if (c.type == CmdType::Start && c.text[0]) {
        Profile probe;
        if (!profileByName(c.text, probe)) {
          Serial.printf("# perfil desconhecido: %s (use HTST, MTMT ou LTLT)\n", c.text);
          break;
        }
      }
      if (xQueueSend(g_cmd_q, &c, pdMS_TO_TICKS(100)) != pdTRUE) Serial.println("# fila cheia");
      if (c.type == CmdType::Start) printHeader();
      break;
  }
}

void commTask(void*) {
  char line[96];
  size_t n = 0;
  uint32_t last_seq = 0;
  for (;;) {
    while (Serial.available()) {
      const char ch = static_cast<char>(Serial.read());
      if (ch == '\n' || ch == '\r') {
        if (n) {
          line[n] = '\0';
          handleLine(line);
          n = 0;
        }
      } else if (n < sizeof(line) - 1) {
        line[n++] = ch;
      }
    }

    Telemetry t;
    bool artisan;
    {
      Lock l;
      t = g_tel;
      artisan = g_settings.artisan_mode;
    }
    if (t.seq != last_seq) {
      last_seq = t.seq;
      if (!artisan) printLogLine(t);
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ---------------------------------------------------------------------------
// Botão BOOT: toque curto avança a torra; pressionado > 2 s aborta.
// ---------------------------------------------------------------------------
void pollButton() {
  static bool was_down = false;
  static uint32_t down_ms = 0;
  const bool down = digitalRead(pins::kButton) == LOW;
  const uint32_t now = millis();
  if (down && !was_down) down_ms = now;
  if (!down && was_down && now - down_ms > 30) {
    Command c;
    if (now - down_ms > 2000) {
      c.type = CmdType::Abort;
    } else {
      State s;
      {
        Lock l;
        s = g_tel.state;
      }
      switch (s) {
        case State::Idle: c.type = CmdType::Start; break;
        case State::Preheat: c.type = CmdType::Charge; break;
        case State::Drying:
        case State::Maillard:
        case State::Development: c.type = CmdType::Drop; break;
        case State::Done:
        case State::Fault: c.type = CmdType::Reset; break;
        default: c.type = CmdType::Abort; break;
      }
    }
    xQueueSend(g_cmd_q, &c, 0);
  }
  was_down = down;
}

}  // namespace

void setup() {
  // Atuadores desligados antes de qualquer outra coisa.
  pinMode(pins::kTriacGate, OUTPUT);
  digitalWrite(pins::kTriacGate, LOW);
  pinMode(pins::kLed, OUTPUT);
  pinMode(pins::kButton, INPUT_PULLUP);

  Serial.begin(cfg::kSerialBaud);
  g_mtx = xSemaphoreCreateMutex();
  g_cmd_q = xQueueCreate(16, sizeof(Command));
  g_pop_q = xQueueCreate(32, sizeof(uint32_t));
  g_now_q = xQueueCreate(8, sizeof(NowLine));

  #if CAM_ESPNOW
    g_now_ok = espNowBegin();
  #endif
  settings::load(g_settings);

  g_tc.begin();
  fan::begin(pins::kFanCmd);
  dimmer::begin(pins::kZeroCross, pins::kTriacGate, cfg::kMainsHz);
  dimmer::setZeroCrossOffsetUs(g_settings.zc_offset_us);

  esp_task_wdt_init(cfg::kWatchdogS, true);  // travou a malha de controle -> reinicia (TRIAC desliga)

  xTaskCreatePinnedToCore(controlTask, "control", 6144, nullptr, 5, nullptr, cfg::kCoreControl);
  xTaskCreatePinnedToCore(commTask, "comm", 4096, nullptr, 2, nullptr, cfg::kCoreControl);
  xTaskCreatePinnedToCore(audioTask, "audio", 4096, nullptr, 4, nullptr, cfg::kCoreDsp);
  xTaskCreatePinnedToCore(camRxTask, "camrx", 6144, nullptr, 3, nullptr, cfg::kCoreDsp);

  if (!g_settings.artisan_mode) {
    Serial.println("# Torrador multissensorial - controlador pronto. HELP para comandos.");
    printHeader();
  }
}

void loop() {
  pollButton();
  vTaskDelay(pdMS_TO_TICKS(20));
}
