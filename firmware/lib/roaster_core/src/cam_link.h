// Enlace serial câmera (ESP32-S + OV3660) -> controlador (ESP32 DevKit).
// Formato de linha no estilo NMEA, com checksum XOR dos caracteres entre '$' e '*':
//   $CAM,<ms>,<H>,<S>,<V>,<L>,<a>,<b>,<frac_valida>,<n_ok>,<n_tot>*HH\n
// Uma linha por janela de 1 s. n_ok = quadros válidos usados na média; n_tot = quadros
// capturados. Com n_ok = 0 (frame_nok) a cor é a da última janela válida, repetida, e
// frac_valida = 0: o enlace está vivo, mas não há leitura nova.
// O formato antigo, sem n_ok/n_tot, ainda é aceito (lido como 1 quadro).
// Linhas que não começam com '$' (logs de boot da câmera) são ignoradas.
#pragma once
#include <cstddef>
#include <cstdint>

namespace roaster {

struct CamSample {
  uint32_t cam_ms = 0;
  float h = 0, s = 0, v = 0;
  float l = 0, a = 0, b = 0;
  float valid_frac = 0;
  uint16_t frames = 1;        // n_ok: quadros válidos na janela (0 = cor repetida)
  uint16_t frames_total = 1;  // n_tot: quadros capturados na janela

  // Leitura nova de cor (não repetida e com pixels úteis suficientes).
  bool fresh(float min_valid_frac) const { return frames > 0 && valid_frac >= min_valid_frac; }
};

// Escreve a linha (com '\n') em buf. Retorna o tamanho ou 0 se não couber.
size_t formatCamLine(const CamSample& s, char* buf, size_t len);

// Interpreta uma linha (com ou sem '\r\n'). Retorna false se inválida.
bool parseCamLine(const char* line, CamSample& out);

uint8_t nmeaChecksum(const char* begin, const char* end);

}  // namespace roaster
