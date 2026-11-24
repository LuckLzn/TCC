// Firmware da placa da câmera (ESP32-S + sensor OV3660, compatível com OV2640).
//
// Captura quadros QVGA em RGB565 continuamente e calcula a cor média dos grãos
// numa região de interesse (ROI), descartando pixels de reflexo e sombra. As médias
// RGB dos quadros válidos são agregadas numa janela fixa de 1000 ms (ColorWindow:
// média aparada sem o quadro mais claro e o mais escuro quando há >= 4 quadros).
// Ao fechar a janela, converte uma única vez para HSV e CIELAB e envia ao
// controlador pela UART0 (GPIO1 TX / GPIO3 RX), a 1 Hz como a ControlTask:
//   $CAM,<ms>,<H>,<S>,<V>,<L>,<a>,<b>,<frac_valida>,<n_ok>,<n_tot>*HH
// Janela sem quadro válido (n_ok = 0, "frame_nok") repete a cor da última janela válida
// com frac_valida = 0: o controlador mantém a leitura anterior e não a conta como nova.
//
// Todos os parâmetros do sensor ficam numa tabela (g_params): a mesma tabela
// alimenta os comandos da UART, a interface web, a gravação na NVS e o status.
// Para ajustar um parâmetro novo basta acrescentar uma linha nela.
//
// Balanço de branco, exposição e ganho automáticos devem ficar DESLIGADOS durante
// a torra: se a câmera se reajustar sozinha, a cor medida "anda" junto com o
// escurecimento do grão e a métrica perde o sentido. Ajuste ao vivo pela
// interface web, deixe aec=0, agc=0, awb=0 e salve.
//
// Comandos aceitos pela mesma UART (terminados em '\n'), que o controlador
// repassa quando recebe "CAM:<comando>" na USB:
//   LOCK            automático por 3 s, depois trava exposição/ganho/branco
//   EXP;<aec>;<agc> exposição (0..1200) e ganho (0..30) manuais fixos
//   ROI;x;y;w;h     região de interesse em frações do quadro (0..1)
//   LED;<pct>       brilho do LED de iluminação
//   SET;<chave>;<n> qualquer parâmetro da tabela (ex.: SET;WB_MODE;3)
//   SAVE            grava ROI e todos os parâmetros na NVS
//   INFO            imprime a configuração (linha começando com '#')
//
// Compile com -DCAM_WIFI_DEBUG=1 para criar a rede "torrador-cam" (senha
// "torrador123"). Abra http://192.168.4.1/ : vídeo ao vivo, ROI arrastável,
// histograma, valores medidos e controles de todos os parâmetros.
// A NVS agora usa o namespace "camtune": valores salvos pela versão anterior
// ("cam") são ignorados, salve de novo uma vez.
#include <Arduino.h>
#include <Preferences.h>
#include <esp_camera.h>
#include <esp_system.h>
#include <freertos/semphr.h>

#include "cam_link.h"
#include "camera_pins.h"
#include "color.h"

#ifndef CAM_WIFI_DEBUG
#define CAM_WIFI_DEBUG 0
#endif

#if CAM_WIFI_DEBUG
#include <WiFi.h>
#include <esp_http_server.h>
#include <img_converters.h>

#include "cam_tuner_ui.h"
#endif

#ifndef CAM_ESPNOW
#define CAM_ESPNOW 1  // 1 = envia a linha $CAM também por ESP-NOW
#endif

#if CAM_ESPNOW
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#endif

using namespace roaster;

namespace {

constexpr uint32_t kWindowMs = 1000;  // uma leitura consolidada por ciclo da ControlTask
constexpr uint32_t kUartBaud = 57600;  // igual a cfg::kCamBaud do controlador
// Quadro só entra na janela com esta fração de pixels úteis na ROI
// (mesmo limiar de cfg::kCamMinValidFrac no controlador).
constexpr float kMinFrameValidFrac = 0.2f;
constexpr uint8_t kLedChannel = 7;  // LEDC 0 é usado pelo XCLK da câmera

struct Roi {
  float x, y, w, h;
};
Roi g_roi = {0.30f, 0.30f, 0.40f, 0.40f};

sensor_t* g_sensor = nullptr;
uint16_t g_pid = 0;

// O quadro da câmera só pode ser usado por uma tarefa por vez: a medição (loop)
// e o vídeo/foto da web (tarefas do servidor HTTP) se revezam por este mutex.
SemaphoreHandle_t g_cam_mutex = nullptr;

struct CamLock {
  bool ok;
  explicit CamLock(uint32_t ms = 500)
      : ok(xSemaphoreTake(g_cam_mutex, pdMS_TO_TICKS(ms)) == pdTRUE) {}
  ~CamLock() {
    if (ok) xSemaphoreGive(g_cam_mutex);
  }
};

// ---------------------------------------------------------------- parâmetros

// Chama o setter do sensor se ele existir neste modelo (senão devolve -1).
#define SENS(fn) \
  [](int v) -> int { return (g_sensor && g_sensor->fn) ? g_sensor->fn(g_sensor, v) : -1; }

int applyGainCeiling(int v) {
  if (!g_sensor || !g_sensor->set_gainceiling) return -1;
  return g_sensor->set_gainceiling(g_sensor, static_cast<gainceiling_t>(v));
}

int applyLed(int pct) {
  ledcWrite(kLedChannel, static_cast<uint32_t>(pct * 255 / 100));
  return 0;
}

struct Param {
  const char* key;  // nome na UART, na web e na NVS (até 15 caracteres)
  int lo, hi, def;
  int (*apply)(int);
  int val;
};

// A ordem importa na inicialização: automáticos primeiro, valores manuais depois.
Param g_params[] = {
    {"awb", 0, 1, 1, SENS(set_whitebal)},
    {"awb_gain", 0, 1, 1, SENS(set_awb_gain)},
    {"wb_mode", 0, 4, 0, SENS(set_wb_mode)},  // 0 auto, 1 sol, 2 nublado, 3 escritório, 4 lâmpada
    {"aec", 0, 1, 1, SENS(set_exposure_ctrl)},
    {"aec2", 0, 1, 0, SENS(set_aec2)},
    {"ae_level", -2, 2, 0, SENS(set_ae_level)},
    {"agc", 0, 1, 1, SENS(set_gain_ctrl)},
    {"gainceiling", 0, 6, 0, applyGainCeiling},
    {"aec_value", 0, 1200, 300, SENS(set_aec_value)},
    {"agc_gain", 0, 30, 0, SENS(set_agc_gain)},
    {"brightness", -2, 2, 0, SENS(set_brightness)},
    {"contrast", -2, 2, 0, SENS(set_contrast)},
    {"saturation", -2, 2, 0, SENS(set_saturation)},
    {"lenc", 0, 1, 1, SENS(set_lenc)},
    {"bpc", 0, 1, 0, SENS(set_bpc)},
    {"wpc", 0, 1, 1, SENS(set_wpc)},
    {"raw_gma", 0, 1, 1, SENS(set_raw_gma)},
    {"led", 0, 100, 30, applyLed},
};

Param* findParam(const char* key) {
  for (auto& q : g_params)
    if (!strcasecmp(q.key, key)) return &q;
  return nullptr;
}

bool setParam(const char* key, int v) {
  Param* q = findParam(key);
  if (!q) return false;
  q->val = constrain(v, q->lo, q->hi);
  q->apply(q->val);
  return true;
}

int paramVal(const char* key) {
  const Param* q = findParam(key);
  return q ? q->val : 0;
}

void applyAll() {
  for (auto& q : g_params) q.apply(q.val);
}

bool setRoi(float x, float y, float w, float h) {
  if (x < 0 || y < 0 || w <= 0 || h <= 0 || x + w > 1.001f || y + h > 1.001f) return false;
  g_roi = {x, y, w, h};
  return true;
}

void loadConfig() {
  for (auto& q : g_params) q.val = q.def;
  Preferences p;
  if (!p.begin("camtune", true)) return;
  for (auto& q : g_params) q.val = constrain(p.getInt(q.key, q.def), q.lo, q.hi);
  g_roi.x = p.getFloat("rx", g_roi.x);
  g_roi.y = p.getFloat("ry", g_roi.y);
  g_roi.w = p.getFloat("rw", g_roi.w);
  g_roi.h = p.getFloat("rh", g_roi.h);
  p.end();
}

void saveConfig() {
  Preferences p;
  if (!p.begin("camtune", false)) return;
  for (const auto& q : g_params) p.putInt(q.key, q.val);
  p.putFloat("rx", g_roi.x);
  p.putFloat("ry", g_roi.y);
  p.putFloat("rw", g_roi.w);
  p.putFloat("rh", g_roi.h);
  p.end();
}

// ------------------------------------------------------------------- câmera

const char* sensorName() {
  return g_pid == OV3660_PID ? "OV3660" : (g_pid == OV2640_PID ? "OV2640" : "?");
}

bool initCamera() {
  camera_config_t c = {};
  c.pin_pwdn = CAM_PIN_PWDN;
  c.pin_reset = CAM_PIN_RESET;
  c.pin_xclk = CAM_PIN_XCLK;
  c.pin_sccb_sda = CAM_PIN_SIOD;
  c.pin_sccb_scl = CAM_PIN_SIOC;
  c.pin_d7 = CAM_PIN_D7;
  c.pin_d6 = CAM_PIN_D6;
  c.pin_d5 = CAM_PIN_D5;
  c.pin_d4 = CAM_PIN_D4;
  c.pin_d3 = CAM_PIN_D3;
  c.pin_d2 = CAM_PIN_D2;
  c.pin_d1 = CAM_PIN_D1;
  c.pin_d0 = CAM_PIN_D0;
  c.pin_vsync = CAM_PIN_VSYNC;
  c.pin_href = CAM_PIN_HREF;
  c.pin_pclk = CAM_PIN_PCLK;
  c.xclk_freq_hz = 20000000;
  c.ledc_timer = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_RGB565;
  c.frame_size = FRAMESIZE_QVGA;  // 320 x 240
  c.jpeg_quality = 12;
  c.fb_count = psramFound() ? 2 : 1;  // 2 quadros deixam o vídeo da web mais fluido
  c.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;  // sempre o quadro mais recente
  c.sccb_i2c_port = 0;
  if (esp_camera_init(&c) != ESP_OK) return false;

  g_sensor = esp_camera_sensor_get();
  if (!g_sensor) return false;
  g_pid = g_sensor->id.PID;
  // O OV3660 do AI-Thinker costuma sair de cabeça para baixo.
  if (g_pid == OV3660_PID) g_sensor->set_vflip(g_sensor, 1);
  return true;
}

// Deixa os automáticos convergirem por 3 s e então os desliga: o sensor mantém
// os últimos valores de exposição, ganho e balanço de branco. A tabela passa a
// refletir o sensor travado (awb=aec=agc=0). O sensor não informa quais valores
// o automático escolheu; para repetir a exposição depois, use o ajuste manual.
void autoThenLock() {
  g_sensor->set_whitebal(g_sensor, 1);
  g_sensor->set_awb_gain(g_sensor, 1);
  g_sensor->set_exposure_ctrl(g_sensor, 1);
  g_sensor->set_gain_ctrl(g_sensor, 1);
  const uint32_t t0 = millis();
  while (millis() - t0 < 3000) {
    {
      CamLock lock;
      if (lock.ok) {
        camera_fb_t* fb = esp_camera_fb_get();
        if (fb) esp_camera_fb_return(fb);
      }
    }
    delay(50);
  }
  setParam("awb", 0);
  setParam("aec", 0);
  setParam("agc", 0);
}

// ------------------------------------------------------------------- medição

void roiPixels(const camera_fb_t* fb, size_t& x0, size_t& y0, size_t& x1, size_t& y1) {
  x0 = static_cast<size_t>(g_roi.x * fb->width);
  y0 = static_cast<size_t>(g_roi.y * fb->height);
  x1 = static_cast<size_t>((g_roi.x + g_roi.w) * fb->width);
  y1 = static_cast<size_t>((g_roi.y + g_roi.h) * fb->height);
  if (x1 > fb->width) x1 = fb->width;
  if (y1 > fb->height) y1 = fb->height;
  if (x0 >= x1) x0 = x1 ? x1 - 1 : 0;
  if (y0 >= y1) y0 = y1 ? y1 - 1 : 0;
}

// Diagnóstico da última medição (mostrado na interface web).
struct RoiStats {
  uint16_t hist[32];  // histograma de luminância da ROI em 32 faixas
  float hi_pct;       // % de pixels estourados (maior canal >= 250)
  float lo_pct;       // % de pixels pretos (maior canal <= 5)
  uint8_t r, g, b;    // cor média válida, para o quadrado de amostra
};
RoiStats g_stats = {};
CamSample g_last;  // última janela com quadro válido (cor repetida nas janelas vazias)
ColorWindow g_window;
uint32_t g_win_start_ms = 0;
uint16_t g_win_captured = 0;  // quadros capturados na janela (válidos ou não)

// Mede um quadro: cor média válida da ROI (0..255) e fração de pixels úteis.
// Devolve false se não houve quadro ou se a ROI ficou toda estourada/escura.
bool measureFrame(float& r, float& g, float& b, float& valid_frac) {
  RoiStats st = {};
  RoiAccumulator acc;
  {
    CamLock lock;
    if (!lock.ok) return false;
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) return false;
    if (fb->format != PIXFORMAT_RGB565) {
      esp_camera_fb_return(fb);
      return false;
    }
    if (g_win_captured < 0xFFFF) ++g_win_captured;
    size_t x0, y0, x1, y1;
    roiPixels(fb, x0, y0, x1, y1);
    uint32_t n = 0, hi = 0, lo = 0;
    for (size_t y = y0; y < y1; y += 2) {
      const uint8_t* row = fb->buf + y * fb->width * 2;
      for (size_t x = x0; x < x1; x += 2) {
        uint8_t r, g, b;
        rgb565ToRgb888(row[2 * x], row[2 * x + 1], r, g, b);
        acc.add(r, g, b);
        st.hist[(77 * r + 150 * g + 29 * b) >> 11]++;  // luminância 0..255 -> faixa 0..31
        uint8_t mx = r > g ? r : g;
        if (b > mx) mx = b;
        if (mx >= 250)
          ++hi;
        else if (mx <= 5)
          ++lo;
        ++n;
      }
    }
    esp_camera_fb_return(fb);
    if (n) {
      st.hi_pct = 100.0f * hi / n;
      st.lo_pct = 100.0f * lo / n;
    }
  }

  valid_frac = acc.validFraction();
  const bool ok = acc.mean(r, g, b);  // falha se o quadro estiver todo estourado/escuro
  if (ok) {
    // Supõe média em 0..255 (mesma escala de rgb565ToRgb888).
    st.r = static_cast<uint8_t>(constrain(r, 0.0f, 255.0f));
    st.g = static_cast<uint8_t>(constrain(g, 0.0f, 255.0f));
    st.b = static_cast<uint8_t>(constrain(b, 0.0f, 255.0f));
  }
  g_stats = st;
  return ok;
}

// ------------------------------------------ envio redundante (UART + ESP-NOW)
constexpr uint8_t kEspNowChannel = 1;     // o mesmo do controlador e do AP do webview
constexpr uint32_t kResendDelayMs = 300;  // repete a linha depois deste tempo (0 = desliga)
char g_last_line[160];
size_t g_last_len = 0;
uint32_t g_resend_at_ms = 0;

#if CAM_ESPNOW
const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool g_espnow_ok = false;

void espNowBegin() {
#if !CAM_WIFI_DEBUG
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
#endif
  WiFi.setTxPower(WIFI_POWER_8_5dBm);  // bancada: menos pico de corrente e EMI
  esp_wifi_set_channel(kEspNowChannel, WIFI_SECOND_CHAN_NONE);
  if (esp_now_init() != ESP_OK) return;
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, kBroadcast, 6);
  peer.channel = 0;  // canal atual
  peer.encrypt = false;
  peer.ifidx = CAM_WIFI_DEBUG ? WIFI_IF_AP : WIFI_IF_STA;
  g_espnow_ok = esp_now_add_peer(&peer) == ESP_OK;
}
#endif

void sendLine(const char* line, size_t len) {
  Serial.write(reinterpret_cast<const uint8_t*>(line), len);
#if CAM_ESPNOW
  if (g_espnow_ok) esp_now_send(kBroadcast, reinterpret_cast<const uint8_t*>(line), len);
#endif
}

// Fecha a janela de 1 s: HSV/LAB calculados uma única vez a partir da média
// (aparada) dos quadros válidos, envia a linha $CAM e zera os acumuladores.
// Janela vazia repete a última cor válida com n_ok = 0 e frac_valida = 0.
void publishWindow(uint32_t now) {
  CamSample s = g_last;
  s.cam_ms = now;
  float r, g, b, vf;
  if (g_window.result(r, g, b, vf)) {
    const Hsv hsv = rgbToHsv(r, g, b);
    const Lab lab = rgbToLab(r, g, b);
    s.h = hsv.h;
    s.s = hsv.s;
    s.v = hsv.v;
    s.l = lab.l;
    s.a = lab.a;
    s.b = lab.b;
    s.valid_frac = vf;
    s.frames = static_cast<uint16_t>(g_window.frames() > 0xFFFF ? 0xFFFF : g_window.frames());
    g_last = s;  // só janela com quadro válido atualiza a leitura mantida
  } else {
    s.valid_frac = 0.0f;
    s.frames = 0;
  }
  s.frames_total = g_win_captured;
  g_window.reset();
  g_win_captured = 0;
  char buf[160];
  const size_t len = formatCamLine(s, buf, sizeof(buf));
  if (len) {
    sendLine(buf, len);
    memcpy(g_last_line, buf, len + 1);
    g_last_len = len;
    g_resend_at_ms = millis() + kResendDelayMs;
  }
}

// -------------------------------------------------------------------- UART

void printInfo() {
  Serial.printf("# cam sensor=%s roi=%.2f,%.2f,%.2f,%.2f", sensorName(), g_roi.x, g_roi.y,
                g_roi.w, g_roi.h);
  for (const auto& q : g_params) Serial.printf(" %s=%d", q.key, q.val);
  Serial.println();
}

void handleCommand(char* line) {
  for (char* p = line; *p; ++p) *p = static_cast<char>(toupper(static_cast<unsigned char>(*p)));
  char* args = strchr(line, ';');
  if (args) *args++ = '\0';

  if (!strcmp(line, "SET")) {
    char* save = nullptr;
    char* key = args ? strtok_r(args, ";", &save) : nullptr;
    char* num = key ? strtok_r(nullptr, ";", &save) : nullptr;
    if (!key || !num || !setParam(key, atoi(num))) return;
    printInfo();
    return;
  }

  float v[4] = {0, 0, 0, 0};
  int n = 0;
  if (args) {
    char* save = nullptr;
    for (char* tok = strtok_r(args, ";", &save); tok && n < 4; tok = strtok_r(nullptr, ";", &save))
      v[n++] = strtof(tok, nullptr);
  }

  if (!strcmp(line, "LOCK")) {
    autoThenLock();
  } else if (!strcmp(line, "EXP") && n >= 2) {
    setParam("aec", 0);
    setParam("agc", 0);
    setParam("aec_value", static_cast<int>(v[0]));
    setParam("agc_gain", static_cast<int>(v[1]));
  } else if (!strcmp(line, "ROI") && n >= 4) {
    setRoi(v[0], v[1], v[2], v[3]);
  } else if (!strcmp(line, "LED") && n >= 1) {
    setParam("led", static_cast<int>(v[0]));
  } else if (!strcmp(line, "SAVE")) {
    saveConfig();
  } else if (!strcmp(line, "INFO")) {
    printInfo();
    return;
  } else {
    return;
  }
  printInfo();
}

void pollSerial() {
  static char line[64];
  static size_t n = 0;
  while (Serial.available()) {
    const char ch = static_cast<char>(Serial.read());
    if (ch == '\n' || ch == '\r') {
      if (n) {
        line[n] = '\0';
        handleCommand(line);
        n = 0;
      }
    } else if (n < sizeof(line) - 1) {
      line[n++] = ch;
    }
  }
}

// --------------------------------------------------- ajuste ao vivo pela web

#if CAM_WIFI_DEBUG

httpd_handle_t g_httpd = nullptr;         // porta 80: página e comandos
httpd_handle_t g_stream_httpd = nullptr;  // porta 81: só o vídeo

// O servidor HTTP atende uma requisição por vez; como o vídeo nunca termina, ele
// precisa de um servidor próprio para não bloquear a página e os controles.

bool grabJpeg(uint8_t** jpg, size_t* len, int quality) {
  CamLock lock(1000);
  if (!lock.ok) return false;
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return false;
  const bool ok = frame2jpg(fb, quality, jpg, len);
  esp_camera_fb_return(fb);
  return ok;
}

bool queryArg(httpd_req_t* req, const char* key, char* out, size_t cap) {
  char q[96];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) return false;
  return httpd_query_key_value(q, key, out, cap) == ESP_OK;
}

esp_err_t okReply(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, "ok", 2);
}

esp_err_t badReply(httpd_req_t* req) {
  return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "pedido invalido");
}

esp_err_t indexHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  return httpd_resp_send(req, kTunerHtml, HTTPD_RESP_USE_STRLEN);
}

esp_err_t statusHandler(httpd_req_t* req) {
  static char buf[1536];
  int n = 0;
#define ADD(...) n += snprintf(buf + n, sizeof(buf) - n, __VA_ARGS__)
  ADD("{\"sensor\":\"%s\",\"roi\":[%.3f,%.3f,%.3f,%.3f]", sensorName(), g_roi.x, g_roi.y, g_roi.w,
      g_roi.h);
  for (const auto& q : g_params) ADD(",\"%s\":%d", q.key, q.val);
  const CamSample s = g_last;
  const RoiStats st = g_stats;
  ADD(",\"ms\":%lu,\"h\":%.3f,\"s\":%.3f,\"v\":%.3f,\"L\":%.3f,\"a\":%.3f,\"b\":%.3f,\"valid\":%.3f",
      static_cast<unsigned long>(s.cam_ms), s.h, s.s, s.v, s.l, s.a, s.b, s.valid_frac);
  ADD(",\"hi\":%.2f,\"lo\":%.2f,\"rgb\":[%u,%u,%u],\"hist\":[", st.hi_pct, st.lo_pct, st.r, st.g,
      st.b);
  for (int i = 0; i < 32; ++i) ADD(i ? ",%u" : "%u", static_cast<unsigned>(st.hist[i]));
  ADD("]}");
#undef ADD
  httpd_resp_set_type(req, "application/json");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  return httpd_resp_send(req, buf, n);
}

esp_err_t setHandler(httpd_req_t* req) {
  char k[24], v[16];
  if (!queryArg(req, "k", k, sizeof(k)) || !queryArg(req, "v", v, sizeof(v)) ||
      !setParam(k, atoi(v)))
    return badReply(req);
  return okReply(req);
}

esp_err_t roiHandler(httpd_req_t* req) {
  char a[4][12];
  const char* names[4] = {"x", "y", "w", "h"};
  for (int i = 0; i < 4; ++i)
    if (!queryArg(req, names[i], a[i], sizeof(a[i]))) return badReply(req);
  if (!setRoi(atof(a[0]), atof(a[1]), atof(a[2]), atof(a[3]))) return badReply(req);
  return okReply(req);
}

esp_err_t cmdHandler(httpd_req_t* req) {
  char c[12];
  if (!queryArg(req, "c", c, sizeof(c))) return badReply(req);
  if (!strcmp(c, "lock"))
    autoThenLock();
  else if (!strcmp(c, "save"))
    saveConfig();
  else
    return badReply(req);
  return okReply(req);
}

// Foto em JPEG qualidade alta, sem desenhos (para documentar no TCC).
esp_err_t snapHandler(httpd_req_t* req) {
  uint8_t* jpg = nullptr;
  size_t len = 0;
  if (!grabJpeg(&jpg, &len, 90))
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "sem quadro");
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=captura.jpg");
  const esp_err_t r = httpd_resp_send(req, reinterpret_cast<const char*>(jpg), len);
  free(jpg);
  return r;
}

// Vídeo MJPEG sem desenhos: a ROI é desenhada pelo navegador, então o que se vê
// é exatamente o que a medição usa.
esp_err_t streamHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
  httpd_resp_set_hdr(req, "Cache-Control", "no-store");
  char head[96];
  for (;;) {
    uint8_t* jpg = nullptr;
    size_t len = 0;
    if (!grabJpeg(&jpg, &len, 70)) {
      delay(50);
      continue;
    }
    const int hl = snprintf(head, sizeof(head),
                            "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                            static_cast<unsigned>(len));
    esp_err_t r = httpd_resp_send_chunk(req, head, hl);
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, reinterpret_cast<const char*>(jpg), len);
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, "\r\n", 2);
    free(jpg);
    if (r != ESP_OK) return r;  // o navegador fechou a conexão
    delay(40);                  // cede o mutex para a medição e limita a ~10 fps
  }
}

void startTunerServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.stack_size = 8192;
  cfg.max_uri_handlers = 10;
  httpd_uri_t pages[] = {
      {"/", HTTP_GET, indexHandler, nullptr},   {"/status", HTTP_GET, statusHandler, nullptr},
      {"/set", HTTP_GET, setHandler, nullptr},  {"/roi", HTTP_GET, roiHandler, nullptr},
      {"/cmd", HTTP_GET, cmdHandler, nullptr},  {"/snap", HTTP_GET, snapHandler, nullptr},
  };
  if (httpd_start(&g_httpd, &cfg) == ESP_OK)
    for (auto& u : pages) httpd_register_uri_handler(g_httpd, &u);

  cfg.server_port = 81;
  cfg.ctrl_port += 1;
  httpd_uri_t stream = {"/stream", HTTP_GET, streamHandler, nullptr};
  if (httpd_start(&g_stream_httpd, &cfg) == ESP_OK)
    httpd_register_uri_handler(g_stream_httpd, &stream);
}
#endif

}  // namespace

static const char* resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_SW: return "SW";
    case ESP_RST_EXT: return "EXT";
    default: return "OUTRO";
  }
}

void setup() {
  Serial.begin(kUartBaud);
  // O controlador guarda esta linha e mostra no STATUS: BROWNOUT indica queda da
  // alimentação de 5 V (ex.: partida do soprador), não problema de configuração.
  const esp_reset_reason_t rr = esp_reset_reason();
  Serial.printf("# cam boot reset=%s (%d)\n", resetReasonName(rr), static_cast<int>(rr));
  g_cam_mutex = xSemaphoreCreateMutex();
  loadConfig();

  ledcSetup(kLedChannel, 5000, 8);
  ledcAttachPin(CAM_PIN_FLASH_LED, kLedChannel);
  applyLed(paramVal("led"));

  if (!initCamera()) {
    for (;;) {
      Serial.println("# ERRO: camera nao inicializou (cabo flat / alimentacao 5 V)");
      delay(2000);
    }
  }
  applyAll();
  // Configuração salva com aec=1 mantém o comportamento antigo: automático por 3 s e trava.
  if (paramVal("aec")) autoThenLock();

#if CAM_WIFI_DEBUG
  WiFi.softAP("torrador-cam", "torrador123", kEspNowChannel);
  startTunerServer();
#endif
#if CAM_ESPNOW
  espNowBegin();
#endif
  printInfo();
  g_window.reset();
  g_win_captured = 0;
  g_win_start_ms = millis();
}

void loop() {
  pollSerial();
  const uint32_t now = millis();
  if (now - g_win_start_ms >= kWindowMs) {
    publishWindow(now);
    g_win_start_ms += kWindowMs;  // cadência fixa de 1 Hz, sem acumular atraso
    // Bloqueio longo (ex.: LOCK leva 3 s): ressincroniza em vez de disparar janelas vazias.
    if (now - g_win_start_ms >= kWindowMs) g_win_start_ms = now;
  }
  if (kResendDelayMs && g_last_len && static_cast<int32_t>(millis() - g_resend_at_ms) >= 0) {
    sendLine(g_last_line, g_last_len);
    g_last_len = 0;  // uma repetição por linha
  }
  float r, g, b, vf;
  if (measureFrame(r, g, b, vf) && vf >= kMinFrameValidFrac) g_window.add(r, g, b, vf);
  delay(1);  // cede a CPU (servidor web / idle task) entre quadros
}
