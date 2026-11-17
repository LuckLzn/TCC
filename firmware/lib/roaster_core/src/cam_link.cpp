#include "cam_link.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace roaster {

uint8_t nmeaChecksum(const char* begin, const char* end) {
  uint8_t c = 0;
  for (const char* p = begin; p < end; ++p) c ^= static_cast<uint8_t>(*p);
  return c;
}

size_t formatCamLine(const CamSample& s, char* buf, size_t len) {
  char body[128];
  const int n = snprintf(body, sizeof(body), "CAM,%lu,%.2f,%.4f,%.4f,%.2f,%.2f,%.2f,%.3f,%u,%u",
                         static_cast<unsigned long>(s.cam_ms), s.h, s.s, s.v, s.l, s.a, s.b,
                         s.valid_frac, static_cast<unsigned>(s.frames),
                         static_cast<unsigned>(s.frames_total));
  if (n <= 0 || static_cast<size_t>(n) >= sizeof(body)) return 0;
  const uint8_t ck = nmeaChecksum(body, body + n);
  const int m = snprintf(buf, len, "$%s*%02X\n", body, ck);
  if (m <= 0 || static_cast<size_t>(m) >= len) return 0;
  return static_cast<size_t>(m);
}

bool parseCamLine(const char* line, CamSample& out) {
  if (!line || line[0] != '$') return false;
  const char* star = strchr(line, '*');
  if (!star || star - line < 5) return false;
  if (strncmp(line + 1, "CAM,", 4) != 0) return false;

  char hex[3] = {star[1], star[1] ? star[2] : '\0', '\0'};
  char* endp = nullptr;
  const long ck = strtol(hex, &endp, 16);
  if (endp != hex + 2) return false;
  if (static_cast<uint8_t>(ck) != nmeaChecksum(line + 1, star)) return false;

  char body[128];
  const size_t blen = static_cast<size_t>(star - (line + 5));
  if (blen >= sizeof(body)) return false;
  memcpy(body, line + 5, blen);
  body[blen] = '\0';

  unsigned long ms = 0;
  CamSample s;
  unsigned n_ok = 1, n_tot = 1;
  int consumed = 0;
  int got = sscanf(body, "%lu,%f,%f,%f,%f,%f,%f,%f,%u,%u%n", &ms, &s.h, &s.s, &s.v, &s.l, &s.a,
                   &s.b, &s.valid_frac, &n_ok, &n_tot, &consumed);
  if (got != 10 || static_cast<size_t>(consumed) != blen) {
    // Formato antigo (8 campos): cada linha é um quadro.
    n_ok = n_tot = 1;
    consumed = 0;
    got = sscanf(body, "%lu,%f,%f,%f,%f,%f,%f,%f%n", &ms, &s.h, &s.s, &s.v, &s.l, &s.a, &s.b,
                 &s.valid_frac, &consumed);
    if (got != 8 || static_cast<size_t>(consumed) != blen) return false;
  }
  if (n_ok > 0xFFFF || n_tot > 0xFFFF) return false;
  s.cam_ms = static_cast<uint32_t>(ms);
  s.frames = static_cast<uint16_t>(n_ok);
  s.frames_total = static_cast<uint16_t>(n_tot);
  out = s;
  return true;
}

}  // namespace roaster
