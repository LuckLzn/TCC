// Detecção acústica do primeiro crack (RF-04).
//
// Os quadros de N amostras são analisados com 50 % de sobreposição (a janela de
// Hann zera as bordas; sem sobreposição um estalo na fronteira entre dois blocos
// se perderia). Cada quadro passa por: remoção do nível DC -> janela de Hann ->
// FFT -> energia na banda de 2 a 5 kHz. Um estalo é reconhecido quando:
//   1) a energia da banda supera `threshold` vezes o piso de ruído adaptativo
//      (média móvel exponencial da energia da banda nos blocos sem estalo); e
//   2) o aumento relativo na banda supera `band_over_low` vezes o aumento
//      relativo na faixa grave (40 a 1500 Hz). Uma batida de grão na parede ou
//      um tranco do motor eleva sobretudo os graves; o estalo eleva os agudos.
// Um período refratário evita contar o mesmo estalo duas vezes.
//
// A homologação do evento "first crack" (>= FsmConfig::fc_min_pops [2] estalos em
// fc_window_s [20 s], com o detector armado) usa PopWindow + RoastFsm.
// No firmware, main.cpp configura n = cfg::kAudioBlock (512) e fs = taxa medida.
#pragma once
#include <cstddef>
#include <cstdint>

namespace roaster {

struct CrackDetectorConfig {
  float fs_hz = 86823.0f;       // taxa real medida no I2S-ADC do ESP32
  size_t n = 1024;              // padrão da classe; o firmware usa 512 (~170 Hz/bin a 86,8 kHz)
  float band_lo_hz = 2000.0f;
  float band_hi_hz = 5000.0f;
  float threshold = 3.35f;       // energia da banda / piso de ruído da banda
  float band_over_low = 1.70f;   // (banda/piso) / (graves/piso dos graves)
  float low_lo_hz = 40.0f;
  float low_hi_hz = 1500.0f;
  float noise_alpha = 0.05f;    // velocidade de adaptação do piso de ruído
  float refractory_s = 0.45f;
  size_t warmup_frames = 128;   // ~755 ms a 86,8 kHz para estabilizar piso inicial
};

class CrackDetector {
 public:
  static constexpr size_t kMaxN = 1024;

  explicit CrackDetector(const CrackDetectorConfig& cfg = CrackDetectorConfig());
  void configure(const CrackDetectorConfig& cfg);
  const CrackDetectorConfig& config() const { return cfg_; }
  void reset();

  // Processa um bloco de cfg.n amostras NOVAS (qualquer escala), consecutivo ao
  // anterior. Retorna true se houve estalo no bloco.
  bool process(const float* samples);

  float bandEnergy() const { return band_energy_; }
  float noiseFloor() const { return noise_floor_; }
  float lowEnergy() const { return low_energy_; }
  float snr() const { return noise_floor_ > 0.0f ? band_energy_ / noise_floor_ : 0.0f; }
  float peakSnr() const { return peak_snr_; }
  float consumePeakSnr() {
    const float v = peak_snr_;
    peak_snr_ = snr();
    return v;
  }
  float lowSnr() const { return low_floor_ > 0.0f ? low_energy_ / low_floor_ : 0.0f; }
  uint32_t pops() const { return pops_; }

 private:
  CrackDetectorConfig cfg_;
  bool analyzeFrame(const float* frame);

  float window_[kMaxN];
  float frame_[kMaxN];
  float tail_[kMaxN / 2];
  bool has_tail_ = false;
  float re_[kMaxN];
  float im_[kMaxN];
  float noise_floor_ = 0.0f;
  float band_energy_ = 0.0f;
  float low_floor_ = 0.0f;
  float low_energy_ = 0.0f;
  float peak_snr_ = 0.0f;
  size_t frames_ = 0;
  size_t refractory_left_ = 0;
  uint32_t pops_ = 0;
};

// Janela deslizante de estalos: conta quantos ocorreram nos últimos window_ms.
class PopWindow {
 public:
  static constexpr size_t kCapacity = 32;
  void reset() { count_ = 0; head_ = 0; }
  void add(uint32_t t_ms);
  size_t countSince(uint32_t now_ms, uint32_t window_ms) const;

 private:
  uint32_t t_[kCapacity] = {};
  size_t head_ = 0;
  size_t count_ = 0;
};

}  // namespace roaster