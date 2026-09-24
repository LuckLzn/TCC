#include "commands.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace roaster {

namespace {

struct Entry {
  const char* name;
  CmdType type;
};

const Entry kTable[] = {
    {"READ", CmdType::Read},     {"CHAN", CmdType::Chan},     {"UNITS", CmdType::Units},
    {"FILT", CmdType::Filt},     {"OT1", CmdType::Ot1},       {"OT2", CmdType::Ot2},
    {"MODE", CmdType::Mode},     {"START", CmdType::Start},   {"CHARGE", CmdType::Charge},
    {"DROP", CmdType::Drop},     {"ABORT", CmdType::Abort},   {"RESET", CmdType::Reset},
    {"STEP", CmdType::Step},     {"MANUAL", CmdType::Manual}, {"FAN", CmdType::Fan},
    {"GAINS", CmdType::Gains},   {"MODEL", CmdType::Model},   {"CRACK", CmdType::Crack},   {"ZCOFF", CmdType::ZcOffset},
    {"SAVE", CmdType::Save},     {"STATUS", CmdType::Status}, {"HELP", CmdType::Help},
};

}  // namespace

bool parseCommand(const char* line, Command& out) {
  out = Command();
  if (!line) return false;

  char buf[96];
  size_t n = 0;
  while (*line == ' ' || *line == '\t') line++;
  for (; line[n] && line[n] != '\r' && line[n] != '\n' && n < sizeof(buf) - 1; ++n)
    buf[n] = static_cast<char>(toupper(static_cast<unsigned char>(line[n])));
  buf[n] = '\0';
  while (n > 0 && buf[n - 1] == ' ') buf[--n] = '\0';
  if (n == 0) return false;

  char* save = buf;
  char* name = buf;
  char* sep = strpbrk(buf, "; ");
  if (sep) {
    *sep = '\0';
    save = sep + 1;
  } else {
    save = nullptr;
  }

  out.type = CmdType::Unknown;
  for (const Entry& e : kTable)
    if (strcmp(name, e.name) == 0) out.type = e.type;

  bool first = true;
  while (save && *save && out.nargs < Command::kMaxArgs) {
    char* next = strpbrk(save, ";, ");
    if (next) *next = '\0';
    if (*save) {
      if (first) {
        strncpy(out.text, save, sizeof(out.text) - 1);
        first = false;
      }
      char* e = nullptr;
      const float v = strtof(save, &e);
      out.args[out.nargs++] = (e != save) ? v : 0.0f;
    }
    save = next ? next + 1 : nullptr;
  }
  return out.type != CmdType::Unknown;
}

size_t formatTc4Read(float ambient, const float* ch, size_t n, char* buf, size_t len) {
  int w = snprintf(buf, len, "%.1f", ambient);
  if (w < 0 || static_cast<size_t>(w) >= len) return 0;
  size_t pos = static_cast<size_t>(w);
  for (size_t i = 0; i < n; ++i) {
    w = snprintf(buf + pos, len - pos, ",%.1f", ch[i]);
    if (w < 0 || pos + static_cast<size_t>(w) >= len) return 0;
    pos += static_cast<size_t>(w);
  }
  if (pos + 1 >= len) return 0;
  buf[pos++] = '\n';
  buf[pos] = '\0';
  return pos;
}

}  // namespace roaster
