// Conversões de cor usadas pela visão computacional (RF-05, seção 2.10.2).
#pragma once
#include <cstdint>

namespace roaster {

struct Hsv {
  float h;  // matiz [0, 360)
  float s;  // saturação [0, 1]
  float v;  // valor/brilho [0, 1]
};

struct Lab {
  float l;  // [0, 100]
  float a;
  float b;
};

// r, g, b em [0, 255] (aceita médias fracionárias).
Hsv rgbToHsv(float r, float g, float b);
// sRGB (D65) -> CIE L*a*b*.
Lab rgbToLab(float r, float g, float b);

// Pixel RGB565 como entregue pelo esp32-camera (byte alto primeiro) -> RGB 8 bits.
inline void rgb565ToRgb888(uint8_t hi, uint8_t lo, uint8_t& r, uint8_t& g, uint8_t& b) {
  const uint16_t px = static_cast<uint16_t>((hi << 8) | lo);
  r = static_cast<uint8_t>(((px >> 11) & 0x1F) * 255 / 31);
  g = static_cast<uint8_t>(((px >> 5) & 0x3F) * 255 / 63);
  b = static_cast<uint8_t>((px & 0x1F) * 255 / 31);
}

// Acumulador da média de cor numa região de interesse, descartando pixels
// estourados (reflexo no vidro) e muito escuros (sombra/fundo).
class RoiAccumulator {
 public:
  RoiAccumulator(uint8_t dark_limit = 15, uint8_t glare_limit = 245)
      : dark_(dark_limit), glare_(glare_limit) {}
  void reset() { sr_ = sg_ = sb_ = 0; used_ = total_ = 0; }
  void add(uint8_t r, uint8_t g, uint8_t b);
  bool mean(float& r, float& g, float& b) const;
  float validFraction() const { return total_ ? static_cast<float>(used_) / total_ : 0.0f; }

 private:
  uint8_t dark_, glare_;
  uint64_t sr_ = 0, sg_ = 0, sb_ = 0;
  uint32_t used_ = 0, total_ = 0;
};

// Agregação temporal dos quadros da câmera numa janela fixa (1 s, uma leitura por
// ciclo da malha de controle). Soma as médias RGB da ROI de cada quadro válido —
// nunca o matiz, que é circular (359° e 1° dariam 180°). Com kTrimMinFrames ou
// mais quadros, descarta o de maior e o de menor L* (reflexo especular no vidro,
// sombra transitória dos grãos girando) antes da média. HSV/LAB são calculados uma
// única vez, a partir da média consolidada da janela.
class ColorWindow {
 public:
  static constexpr uint32_t kTrimMinFrames = 4;

  void reset();
  // r, g, b: média da ROI no quadro [0, 255]; valid_frac: fração de pixels úteis.
  void add(float r, float g, float b, float valid_frac);
  uint32_t frames() const { return n_; }
  // Média (aparada se n >= kTrimMinFrames). false se não houve quadro na janela.
  bool result(float& r, float& g, float& b, float& valid_frac) const;

 private:
  struct Frame {
    float r, g, b, vf, l;
  };
  float sr_ = 0, sg_ = 0, sb_ = 0, svf_ = 0;
  uint32_t n_ = 0;
  Frame lo_ = {}, hi_ = {};  // quadros de menor e maior L* da janela
};

}  // namespace roaster
