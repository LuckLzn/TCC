// Firmware da placa da câmera (ESP32-S + sensor OV3660, compatível com OV2640).
//
// A cada 500 ms: captura um quadro QVGA em RGB565, calcula a cor média dos grãos
// numa região de interesse (ROI) descartando reflexos e sombras, converte para
// HSV e CIELAB e envia ao controlador pela UART0 (GPIO1 TX / GPIO3 RX):
//   $CAM,<ms>,<H>,<S>,<V>,<L>,<a>,<b>,<frac_valida>*HH
//
// Balanço de branco, exposição e ganho automáticos são DESLIGADOS após o ajuste
// inicial: se a câmera se reajustar sozinha durante a torra, a cor medida "anda"
// junto com o escurecimento do grão e a métrica perde o sentido.
//
// Comandos aceitos pela mesma UART (terminados em '\n'), que o controlador
// repassa quando recebe "CAM:<comando>" na USB:
//   LOCK            ajuste automático por 3 s e congela exposição/ganho/branco
//   EXP;<aec>;<agc> exposição (0..1200) e ganho (0..30) manuais fixos
//   ROI;x;y;w;h     região de interesse em frações do quadro (0..1)
//   LED;<pct>       brilho do LED de iluminação
//   SAVE            grava ROI/EXP/LED na NVS
//   INFO            imprime a configuração (linha começando com '#')
//
// Compile com -DCAM_WIFI_DEBUG=1 para criar a rede "torrador-cam" (senha
// "torrador123") com http://192.168.4.1/ mostrando o quadro com a ROI desenhada.
#include <Arduino.h>
#include <Preferences.h>
#include <esp_camera.h>

#include "cam_link.h"
#include "camera_pins.h"
#include "color.h"

#ifndef CAM_WIFI_DEBUG
#define CAM_WIFI_DEBUG 0
#endif

#if CAM_WIFI_DEBUG
#include <WebServer.h>
#include <WiFi.h>
#include <img_converters.h>
#endif

using namespace roaster;

namespace {

constexpr uint32_t kPeriodMs = 500;
constexpr uint8_t kLedChannel = 7;  // LEDC 0 é usado pelo XCLK da câmera

struct CamConfig {
  float roi_x = 0.30f, roi_y = 0.30f, roi_w = 0.40f, roi_h = 0.40f;
  bool manual_exposure = false;
  int aec = 300;
  int agc = 0;
  int led_pct = 30;
};

CamConfig g_cfg;
sensor_t* g_sensor = nullptr;
uint16_t g_pid = 0;

#if CAM_WIFI_DEBUG
WebServer g_server(80);
#endif

void setLed(int pct) {
  pct = constrain(pct, 0, 100);
  g_cfg.led_pct = pct;
  ledcWrite(kLedChannel, static_cast<uint32_t>(pct * 255 / 100));
}

void loadConfig() {
  Preferences p;
  if (!p.begin("cam", true)) return;
  g_cfg.roi_x = p.getFloat("rx", g_cfg.roi_x);
  g_cfg.roi_y = p.getFloat("ry", g_cfg.roi_y);
  g_cfg.roi_w = p.getFloat("rw", g_cfg.roi_w);
  g_cfg.roi_h = p.getFloat("rh", g_cfg.roi_h);
  g_cfg.manual_exposure = p.getBool("man", g_cfg.manual_exposure);
  g_cfg.aec = p.getInt("aec", g_cfg.aec);
  g_cfg.agc = p.getInt("agc", g_cfg.agc);
  g_cfg.led_pct = p.getInt("led", g_cfg.led_pct);
  p.end();
}

void saveConfig() {
  Preferences p;
  if (!p.begin("cam", false)) return;
  p.putFloat("rx", g_cfg.roi_x);
  p.putFloat("ry", g_cfg.roi_y);
  p.putFloat("rw", g_cfg.roi_w);
  p.putFloat("rh", g_cfg.roi_h);
  p.putBool("man", g_cfg.manual_exposure);
  p.putInt("aec", g_cfg.aec);
  p.putInt("agc", g_cfg.agc);
  p.putInt("led", g_cfg.led_pct);
  p.end();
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
  c.fb_count = 1;
  c.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;  // sempre o quadro mais recente
  c.sccb_i2c_port = 0;
  if (esp_camera_init(&c) != ESP_OK) return false;

  g_sensor = esp_camera_sensor_get();
  if (!g_sensor) return false;
  g_pid = g_sensor->id.PID;
  if (g_pid == OV3660_PID) {
    // O OV3660 do AI-Thinker costuma sair de cabeça para baixo e com cores "lavadas".
    g_sensor->set_vflip(g_sensor, 1);
    g_sensor->set_brightness(g_sensor, 0);
    g_sensor->set_saturation(g_sensor, 0);
  }
  return true;
}

void applyManualExposure() {
  g_sensor->set_whitebal(g_sensor, 0);
  g_sensor->set_awb_gain(g_sensor, 0);
  g_sensor->set_exposure_ctrl(g_sensor, 0);
  g_sensor->set_aec2(g_sensor, 0);
  g_sensor->set_aec_value(g_sensor, g_cfg.aec);
  g_sensor->set_gain_ctrl(g_sensor, 0);
  g_sensor->set_agc_gain(g_sensor, g_cfg.agc);
}

// Deixa os automáticos convergirem por 3 s e então os desliga: o sensor mantém
// os últimos valores de exposição, ganho e balanço de branco.
void autoThenLock() {
  g_sensor->set_whitebal(g_sensor, 1);
  g_sensor->set_awb_gain(g_sensor, 1);
  g_sensor->set_exposure_ctrl(g_sensor, 1);
  g_sensor->set_gain_ctrl(g_sensor, 1);
  const uint32_t t0 = millis();
  while (millis() - t0 < 3000) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) esp_camera_fb_return(fb);
    delay(50);
  }
  g_sensor->set_whitebal(g_sensor, 0);
  g_sensor->set_exposure_ctrl(g_sensor, 0);
  g_sensor->set_gain_ctrl(g_sensor, 0);
}

void roiPixels(const camera_fb_t* fb, size_t& x0, size_t& y0, size_t& x1, size_t& y1) {
  x0 = static_cast<size_t>(g_cfg.roi_x * fb->width);
  y0 = static_cast<size_t>(g_cfg.roi_y * fb->height);
  x1 = static_cast<size_t>((g_cfg.roi_x + g_cfg.roi_w) * fb->width);
  y1 = static_cast<size_t>((g_cfg.roi_y + g_cfg.roi_h) * fb->height);
  if (x1 > fb->width) x1 = fb->width;
  if (y1 > fb->height) y1 = fb->height;
  if (x0 >= x1) x0 = x1 ? x1 - 1 : 0;
  if (y0 >= y1) y0 = y1 ? y1 - 1 : 0;
}

bool measure(CamSample& out) {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) return false;
  if (fb->format != PIXFORMAT_RGB565) {
    esp_camera_fb_return(fb);
    return false;
  }
  size_t x0, y0, x1, y1;
  roiPixels(fb, x0, y0, x1, y1);
  RoiAccumulator acc;
  for (size_t y = y0; y < y1; y += 2) {
    const uint8_t* row = fb->buf + y * fb->width * 2;
    for (size_t x = x0; x < x1; x += 2) {
      uint8_t r, g, b;
      rgb565ToRgb888(row[2 * x], row[2 * x + 1], r, g, b);
      acc.add(r, g, b);
    }
  }
  esp_camera_fb_return(fb);

  float r, g, b;
  out = CamSample();
  out.cam_ms = millis();
  out.valid_frac = acc.validFraction();
  if (!acc.mean(r, g, b)) return true;  // quadro todo estourado/escuro: valid_frac = 0
  const Hsv hsv = rgbToHsv(r, g, b);
  const Lab lab = rgbToLab(r, g, b);
  out.h = hsv.h;
  out.s = hsv.s;
  out.v = hsv.v;
  out.l = lab.l;
  out.a = lab.a;
  out.b = lab.b;
  return true;
}

void printInfo() {
  Serial.printf("# cam sensor=%s roi=%.2f,%.2f,%.2f,%.2f exp=%s aec=%d agc=%d led=%d%%\n",
                g_pid == OV3660_PID ? "OV3660" : (g_pid == OV2640_PID ? "OV2640" : "?"),
                g_cfg.roi_x, g_cfg.roi_y, g_cfg.roi_w, g_cfg.roi_h,
                g_cfg.manual_exposure ? "manual" : "auto-lock", g_cfg.aec, g_cfg.agc,
                g_cfg.led_pct);
}

void handleCommand(char* line) {
  for (char* p = line; *p; ++p) *p = static_cast<char>(toupper(static_cast<unsigned char>(*p)));
  float v[4] = {0, 0, 0, 0};
  int n = 0;
  char* args = strchr(line, ';');
  if (args) {
    *args++ = '\0';
    char* save = nullptr;
    for (char* tok = strtok_r(args, ";", &save); tok && n < 4; tok = strtok_r(nullptr, ";", &save))
      v[n++] = strtof(tok, nullptr);
  }
  if (!strcmp(line, "LOCK")) {
    g_cfg.manual_exposure = false;
    autoThenLock();
  } else if (!strcmp(line, "EXP") && n >= 2) {
    g_cfg.manual_exposure = true;
    g_cfg.aec = constrain(static_cast<int>(v[0]), 0, 1200);
    g_cfg.agc = constrain(static_cast<int>(v[1]), 0, 30);
    applyManualExposure();
  } else if (!strcmp(line, "ROI") && n >= 4) {
    if (v[0] >= 0 && v[1] >= 0 && v[2] > 0 && v[3] > 0 && v[0] + v[2] <= 1 && v[1] + v[3] <= 1) {
      g_cfg.roi_x = v[0];
      g_cfg.roi_y = v[1];
      g_cfg.roi_w = v[2];
      g_cfg.roi_h = v[3];
    }
  } else if (!strcmp(line, "LED") && n >= 1) {
    setLed(static_cast<int>(v[0]));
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

#if CAM_WIFI_DEBUG
// Quadro atual em JPEG com a ROI desenhada em verde (para posicionar a câmera).
void handleSnapshot() {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    g_server.send(503, "text/plain", "sem quadro");
    return;
  }
  size_t x0, y0, x1, y1;
  roiPixels(fb, x0, y0, x1, y1);
  auto px = [&](size_t x, size_t y) {
    uint8_t* p = fb->buf + (y * fb->width + x) * 2;
    p[0] = 0x07;  // verde puro em RGB565 (0x07E0), byte alto primeiro
    p[1] = 0xE0;
  };
  for (size_t x = x0; x < x1; ++x) {
    px(x, y0);
    px(x, y1 - 1);
  }
  for (size_t y = y0; y < y1; ++y) {
    px(x0, y);
    px(x1 - 1, y);
  }
  uint8_t* jpg = nullptr;
  size_t len = 0;
  const bool ok = frame2jpg(fb, 80, &jpg, &len);
  esp_camera_fb_return(fb);
  if (!ok) {
    g_server.send(500, "text/plain", "falha JPEG");
    return;
  }
  g_server.setContentLength(len);
  g_server.send(200, "image/jpeg", "");
  g_server.sendContent(reinterpret_cast<const char*>(jpg), len);
  free(jpg);
}
#endif

}  // namespace

void setup() {
  Serial.begin(115200);
  loadConfig();

  ledcSetup(kLedChannel, 5000, 8);
  ledcAttachPin(CAM_PIN_FLASH_LED, kLedChannel);
  setLed(g_cfg.led_pct);

  if (!initCamera()) {
    for (;;) {
      Serial.println("# ERRO: camera nao inicializou (cabo flat / alimentacao 5 V)");
      delay(2000);
    }
  }
  if (g_cfg.manual_exposure)
    applyManualExposure();
  else
    autoThenLock();

#if CAM_WIFI_DEBUG
  WiFi.softAP("torrador-cam", "torrador123");
  g_server.on("/", handleSnapshot);
  g_server.begin();
#endif
  printInfo();
}

void loop() {
  static uint32_t last = 0;
  pollSerial();
#if CAM_WIFI_DEBUG
  g_server.handleClient();
#endif
  const uint32_t now = millis();
  if (now - last < kPeriodMs) {
    delay(5);
    return;
  }
  last = now;
  CamSample s;
  if (measure(s)) {
    char buf[160];
    if (formatCamLine(s, buf, sizeof(buf))) Serial.print(buf);
  }
}
