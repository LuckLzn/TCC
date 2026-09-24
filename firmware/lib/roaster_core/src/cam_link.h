// Enlace serial câmera (ESP32-S + OV3660) -> controlador (ESP32 DevKit).
// Formato de linha no estilo NMEA, com checksum XOR dos caracteres entre '$' e '*':
//   $CAM,<ms>,<H>,<S>,<V>,<L>,<a>,<b>,<frac_valida>*HH\n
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
};

// Escreve a linha (com '\n') em buf. Retorna o tamanho ou 0 se não couber.
size_t formatCamLine(const CamSample& s, char* buf, size_t len);

// Interpreta uma linha (com ou sem '\r\n'). Retorna false se inválida.
bool parseCamLine(const char* line, CamSample& out);

uint8_t nmeaChecksum(const char* begin, const char* end);

}  // namespace roaster
