#include <unity.h>

#include <cstring>

#include "cam_link.h"
#include "commands.h"

using namespace roaster;

void setUp() {}
void tearDown() {}

void test_cam_line_roundtrip() {
  CamSample s;
  s.cam_ms = 123456789;
  s.h = 34.5f;
  s.s = 0.5123f;
  s.v = 0.4011f;
  s.l = 45.1f;
  s.a = 8.2f;
  s.b = -3.3f;
  s.valid_frac = 0.87f;
  char buf[160];
  const size_t n = formatCamLine(s, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  TEST_ASSERT_EQUAL_CHAR('$', buf[0]);
  TEST_ASSERT_EQUAL_CHAR('\n', buf[n - 1]);
  CamSample p;
  TEST_ASSERT_TRUE(parseCamLine(buf, p));
  TEST_ASSERT_EQUAL_UINT32(123456789u, p.cam_ms);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 34.5f, p.h);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -3.3f, p.b);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.87f, p.valid_frac);
}

void test_cam_line_rejects_corruption() {
  CamSample s;
  char buf[160];
  formatCamLine(s, buf, sizeof(buf));
  CamSample p;
  char bad[160];
  strcpy(bad, buf);
  bad[6] = bad[6] == '1' ? '2' : '1';  // altera um dígito sem corrigir o checksum
  TEST_ASSERT_FALSE(parseCamLine(bad, p));
  TEST_ASSERT_FALSE(parseCamLine("ets Jun  8 2016 00:22:57", p));  // log de boot
  TEST_ASSERT_FALSE(parseCamLine("$CAM,1,2*00", p));
  TEST_ASSERT_FALSE(parseCamLine(nullptr, p));
}

void test_tc4_commands_from_artisan() {
  Command c;
  TEST_ASSERT_TRUE(parseCommand("READ\n", c));
  TEST_ASSERT_TRUE(c.type == CmdType::Read);
  TEST_ASSERT_TRUE(parseCommand("CHAN;1200\r\n", c));
  TEST_ASSERT_TRUE(c.type == CmdType::Chan);
  TEST_ASSERT_EQUAL_STRING("1200", c.text);
  TEST_ASSERT_TRUE(parseCommand("OT1;55", c));
  TEST_ASSERT_TRUE(c.type == CmdType::Ot1);
  TEST_ASSERT_EQUAL_FLOAT(55.0f, c.args[0]);
  TEST_ASSERT_TRUE(parseCommand("UNITS;C", c));
  TEST_ASSERT_EQUAL_STRING("C", c.text);
  TEST_ASSERT_TRUE(parseCommand("FILT;70;70;70;70", c));
  TEST_ASSERT_EQUAL(4, c.nargs);
}

void test_roaster_commands() {
  Command c;
  TEST_ASSERT_TRUE(parseCommand("start;mtmt", c));
  TEST_ASSERT_TRUE(c.type == CmdType::Start);
  TEST_ASSERT_EQUAL_STRING("MTMT", c.text);
  TEST_ASSERT_TRUE(parseCommand("GAINS;2.1;0.034;0", c));
  TEST_ASSERT_TRUE(c.type == CmdType::Gains);
  TEST_ASSERT_EQUAL(3, c.nargs);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.034f, c.args[1]);
  TEST_ASSERT_TRUE(parseCommand("  step 60 ", c));
  TEST_ASSERT_TRUE(c.type == CmdType::Step);
  TEST_ASSERT_EQUAL_FLOAT(60.0f, c.args[0]);
  TEST_ASSERT_FALSE(parseCommand("BANANA;1", c));
  TEST_ASSERT_TRUE(c.type == CmdType::Unknown);
  TEST_ASSERT_FALSE(parseCommand("", c));
}

void test_tc4_read_reply() {
  const float ch[4] = {180.0f, 175.26f, 60.0f, 32.5f};
  char buf[64];
  TEST_ASSERT_TRUE(formatTc4Read(25.0f, ch, 4, buf, sizeof(buf)) > 0);
  TEST_ASSERT_EQUAL_STRING("25.0,180.0,175.3,60.0,32.5\n", buf);
  char small[8];
  TEST_ASSERT_EQUAL(0, formatTc4Read(25.0f, ch, 4, small, sizeof(small)));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_cam_line_roundtrip);
  RUN_TEST(test_cam_line_rejects_corruption);
  RUN_TEST(test_tc4_commands_from_artisan);
  RUN_TEST(test_roaster_commands);
  RUN_TEST(test_tc4_read_reply);
  return UNITY_END();
}
