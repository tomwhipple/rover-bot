// Host test for rover_core. Plain asserts; built with sanitizers by mk/firmware.mk.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "../rover/rover_core.h"

using namespace rover;

#define CHECK(c) do { if (!(c)) { std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); std::abort(); } } while (0)

static int g_checks = 0;
#define EXPECT(c) do { g_checks++; CHECK(c); } while (0)

static std::string wrap(const std::string &payload) {
  unsigned x = 0;
  for (char c : payload) x ^= (unsigned char)c;
  char hh[8];
  std::snprintf(hh, sizeof hh, "%02X", x);
  return "$" + payload + "*" + hh + "\n";
}

struct Line {
  std::string payload;
  std::vector<std::string> f;
};

static std::vector<std::string> split(const std::string &s) {
  std::vector<std::string> out;
  size_t i = 0;
  while (i <= s.size()) {
    size_t j = s.find(' ', i);
    if (j == std::string::npos) j = s.size();
    out.push_back(s.substr(i, j - i));
    i = j + 1;
  }
  return out;
}

struct Rig {
  Core c;
  uint32_t now = 1000;
  uint16_t mv = 12000, cm = 999;
  uint16_t rail = 0;  // the 5 V rail as the sketch would report it: 0 = not measured
  // Whether the rail's level is to be judged on each tick (Inputs::rail_trusted). True by default so
  // the rail tests below raise the flag; the uncalibrated-board tests set it false.
  bool trusted = true;
  uint32_t loop_us = 0;
  Outputs out{0, 0, 0};
  std::vector<Line> lines;
  std::string partial;

  // calibrated picks the hello's rail_cal digit (the Core's construction argument); it is separate
  // from trusted, which is what each tick judges the rail on.
  Rig(bool calibrated = false, const ResetInfo *reset = nullptr) : c(calibrated, reset) { g_last = this; drain(); }

  void send(const std::string &payload) { raw(wrap(payload)); }
  void raw(const std::string &s) { for (char ch : s) c.rx((uint8_t)ch); }
  void step(uint32_t dt = 1) {
    now += dt;
    out = c.tick(Inputs{now, mv, rail, trusted, cm, loop_us});
    drain();
  }
  void run(uint32_t ms) { for (uint32_t i = 0; i < ms; i++) step(1); }
  void drain() {
    int b;
    while ((b = c.tx_pop()) >= 0) {
      if (b == '\n') { parse(partial); partial.clear(); }
      else partial += (char)b;
    }
  }
  static void parse(const std::string &l) {
    CHECK(l.size() >= 5 && l[0] == '$' && l[l.size() - 3] == '*');
    unsigned x = 0;
    for (size_t i = 1; i < l.size() - 3; i++) x ^= (unsigned char)l[i];
    char hh[8];
    std::snprintf(hh, sizeof hh, "%02X", x);
    CHECK(l.substr(l.size() - 2) == hh);
    // The hello is the longest line, 133 bytes with the rail limits and rail_cal, 171 with every
    // reset field at its longest; every other line is under 100.
    CHECK(l.size() < (l[1] == 'H' ? 180u : 100u));
    Line ln;
    ln.payload = l.substr(1, l.size() - 4);
    ln.f = split(ln.payload);
    g_last->lines.push_back(ln);
  }
  static Rig *g_last;

  std::vector<Line> take(char kind) {
    std::vector<Line> r;
    std::vector<Line> keep;
    for (auto &l : lines) (l.f[0][0] == kind ? r : keep).push_back(l);
    lines = keep;
    return r;
  }
  Line lastT() {
    auto t = take('T');
    CHECK(!t.empty());
    return t.back();
  }
};
Rig *Rig::g_last = nullptr;

static long num(const Line &l, size_t i) { return std::strtol(l.f[i].c_str(), nullptr, 10); }

// The flags of the T line stamped ms.
static long flags_at(const std::vector<Line> &t, long ms) {
  for (const Line &l : t)
    if (num(l, 1) == ms) return num(l, 7);
  CHECK(ms < 0);  // only reached when no T line carries that time
  return -1;
}

static bool rail_flag_in(const std::vector<Line> &t) {
  for (const Line &l : t)
    if (num(l, 7) & F_RAIL) return true;
  return false;
}

// The flags of the latest T line once 360 ms have passed, past RAIL_HOLD_MS.
static long flags_settled(Rig &r) {
  r.run(300);
  r.take('T');
  r.run(60);
  return num(r.lastT(), 7);
}

static void test_hello_and_state_line() {
  Rig r;
  auto h = r.take('H');
  EXPECT(h.size() == 1);
  EXPECT(h[0].payload == "H rover 2.3.0 pwm_max=150 slow_cm=80 creep_cm=10 creep_pwm=60 min_mv=10500 timeout_ms=300 rail_min=4750 rail_max=5250 rail_cal=0");
  r.send("?");
  r.drain();
  h = r.take('H');
  EXPECT(h.size() == 1 && h[0].payload.find("H rover 2.3.0") == 0);

  r.mv = 11800;
  r.cm = 123;
  r.loop_us = 777;
  r.send("P 33");
  r.send("V 100 -50 42");
  r.step();
  r.loop_us = 300;
  r.run(60);
  auto t = r.take('T');
  EXPECT(t.size() >= 2);
  const Line &a = t[0];
  EXPECT(a.f.size() == 11);
  EXPECT(num(a, 1) == 1001);        // first tick reports at once
  EXPECT(num(a, 2) == 11800);
  EXPECT(num(a, 3) == 123);
  EXPECT(num(a, 4) == 100);
  EXPECT(num(a, 5) == -50);
  EXPECT(num(a, 6) == 0);           // the pan has only begun to move towards 33
  EXPECT(num(a, 7) == F_MOVING);
  EXPECT(num(a, 8) == 777);
  EXPECT(num(a, 9) == 42);
  EXPECT(num(a, 10) == 0);          // the rail, eleventh: 0, none is measured in this rig
  EXPECT(num(t[1], 8) == 300);      // max since the previous T
  EXPECT(num(t[1], 1) == 1051);
}

static void test_cadence() {
  Rig r;
  for (int i = 0; i < 1000; i++) r.step(7);  // loop slower than 1 ms
  auto t = r.take('T');
  EXPECT(t.size() >= 1000 * 7 / 50 - 2);
  for (size_t i = 1; i < t.size(); i++) {
    long d = num(t[i], 1) - num(t[i - 1], 1);
    EXPECT(d >= 44 && d <= 56);  // quantised to the loop period, no drift
  }
  // 1 ms ticks: exactly 50 ms apart.
  Rig q;
  q.run(500);
  auto u = q.take('T');
  EXPECT(u.size() == 10);
  for (size_t i = 1; i < u.size(); i++) EXPECT(num(u[i], 1) - num(u[i - 1], 1) == 50);
}

static void test_checksum() {
  Rig r;
  r.take('H');
  r.send("V 100 100 1");
  r.step();
  EXPECT(r.out.left == 100 && r.out.right == 100);
  r.send("S");
  r.step();
  EXPECT(r.out.left == 0);
  // bad checksum: ignored, flag until the next T
  r.run(60);
  r.take('T');
  r.raw("$V 100 100 2*00\n");
  r.raw("$V 100 100 3\n");
  r.raw("garbage\n");
  r.step();
  EXPECT(r.out.left == 0 && r.out.right == 0);
  EXPECT(r.c.bad_lines() == 3);
  r.run(110);
  auto t = r.take('T');
  EXPECT(!t.empty());
  EXPECT(num(t[0], 7) & F_BAD_LINE);
  EXPECT(!(num(t.back(), 7) & F_BAD_LINE));
  EXPECT(r.take('E').empty());
  // lower-case hex is accepted
  std::string w = wrap("V 20 20 9");
  for (auto &ch : w) if (ch >= 'A' && ch <= 'F') ch = static_cast<char>(ch - 'A' + 'a');
  r.raw(w);
  r.step();
  EXPECT(r.out.left == 20);
  // a line cut off by a new '$' is bad, the new one works
  r.raw("$V 1");
  r.send("V 30 30 10");
  r.step();
  EXPECT(r.out.left == 30);
  EXPECT(r.c.bad_lines() == 4);
  // overlong line
  r.raw("$V 100 100 1111111111111111111111111111111111111111111111111*00\n");
  EXPECT(r.c.bad_lines() == 5);
}

static void test_clamp_and_directions() {
  Rig r;
  r.send("V 255 -255 1");
  r.step();
  EXPECT(r.out.left == 150 && r.out.right == -150);
  r.send("V -200 -149 2");
  r.step();
  EXPECT(r.out.left == -150 && r.out.right == -149);
  r.send("V 256 0 3");
  r.step();
  auto e = r.take('E');
  EXPECT(e.size() == 1 && e[0].f[1] == "2");
  EXPECT(r.out.left == -150);  // refused command leaves the previous one
}

static void test_timeout_and_refresh() {
  Rig r;
  r.send("V 80 80 5");
  r.step();
  uint32_t t0 = r.now;
  r.take('T');
  while (r.now < t0 + 299) r.step();
  EXPECT(r.out.left == 80);
  r.step();  // t0 + 300
  EXPECT(r.out.left == 0 && r.out.right == 0);
  r.run(60);
  auto t = r.take('T');
  EXPECT(num(t.back(), 7) == F_CMD_TIMEOUT);
  EXPECT(num(t.back(), 9) == 5);
  // refresh every 100 ms keeps it moving
  r.send("V 80 80 6");
  for (int i = 0; i < 20; i++) {
    r.run(100);
    EXPECT(r.out.left == 80);
    r.send("V 80 80 " + std::to_string(7 + i));
  }
  r.run(60);
  EXPECT(num(r.lastT(), 7) == F_MOVING);
  // timeout of an already-stopped command is not a CMD_TIMEOUT
  Rig q;
  q.send("V 0 0 1");
  q.run(400);
  EXPECT(!(num(q.lastT(), 7) & F_CMD_TIMEOUT));
}

static void test_creep_below_creep_cm() {
  Rig r;
  r.cm = 9;
  r.send("V 100 100 1");
  r.step();
  EXPECT(r.out.left == 60 && r.out.right == 60);
  EXPECT(r.take('E').empty());  // nothing is refused for range
  r.run(100);
  EXPECT(r.take('E').empty());
  auto t = r.take('T');
  EXPECT(num(t.back(), 7) == (F_MOVING | F_SLOWED));
  // the cap holds at any range below CREEP_CM, a blinded sensor (0) included
  r.cm = 1;
  r.step();
  EXPECT(r.out.left == 60 && r.out.right == 60);
  r.cm = 0;
  r.step();
  EXPECT(r.out.left == 60 && r.out.right == 60);
  // CREEP_CM exactly is the same cap
  r.cm = 10;
  r.step();
  EXPECT(r.out.left == 60 && r.out.right == 60);
  // reverse and pivots are allowed and not capped
  r.cm = 0;
  r.send("V -100 -100 2");
  r.step();
  EXPECT(r.out.left == -100 && r.out.right == -100);
  r.send("V -100 100 3");
  r.step();
  EXPECT(r.out.left == -100 && r.out.right == 100);
  r.send("V 100 -100 4");
  r.step();
  EXPECT(r.out.left == 100 && r.out.right == -100);
  r.run(60);
  EXPECT(num(r.lastT(), 7) == F_MOVING);
  // forward with a slight turn keeps the ratio
  r.send("V 100 -50 5");
  r.step();
  EXPECT(r.out.left == 60 && r.out.right == -30);
  // a command already slower than CREEP_PWM is untouched
  r.send("V 40 40 6");
  r.step();
  EXPECT(r.out.left == 40 && r.out.right == 40);
  r.run(60);
  EXPECT(num(r.lastT(), 7) == F_MOVING);
}

static void test_cap_far_and_no_echo() {
  Rig r;
  r.send("V 150 150 1");
  r.cm = 80;
  r.step();
  EXPECT(r.out.left == 150 && r.out.right == 150);
  r.run(60);
  EXPECT(num(r.lastT(), 7) == F_MOVING);
  r.cm = 999;
  r.step();
  EXPECT(r.out.left == 150);
  r.run(60);
  EXPECT(num(r.lastT(), 7) == F_MOVING);
}

static void test_cap_between() {
  Rig r;
  r.send("V 150 150 1");
  struct Row { uint16_t cm; int cap; };
  const Row rows[] = {{10, 60}, {11, 61}, {20, 72}, {30, 85}, {40, 98}, {50, 111}, {60, 124}, {70, 137}, {79, 148}};
  for (const Row &w : rows) {
    r.cm = w.cm;
    r.step();
    EXPECT(r.out.left == w.cap && r.out.right == w.cap);
  }
  r.run(60);
  EXPECT(num(r.lastT(), 7) == (F_MOVING | F_SLOWED));
  // both wheels scale by the same factor; the turn ratio is kept (truncated toward zero)
  r.send("V 100 50 2");
  r.cm = 30;  // cap 85: 100 -> 85, 50 -> 42
  r.step();
  EXPECT(r.out.left == 85 && r.out.right == 42);
  r.send("V 100 -50 3");
  r.cm = 10;  // cap 60: 100 -> 60, -50 -> -30
  r.step();
  EXPECT(r.out.left == 60 && r.out.right == -30);
  r.send("V -50 100 4");
  r.step();
  EXPECT(r.out.left == -30 && r.out.right == 60);
  // under the cap: untouched, and not flagged
  r.send("V 50 40 5");
  r.step();
  EXPECT(r.out.left == 50 && r.out.right == 40);
  r.run(60);
  EXPECT(num(r.lastT(), 7) == F_MOVING);
  // reverse and pivots are not capped at any range
  r.cm = 21;
  r.send("V -150 -150 6");
  r.step();
  EXPECT(r.out.left == -150 && r.out.right == -150);
  r.send("V 150 -150 7");
  r.step();
  EXPECT(r.out.left == 150 && r.out.right == -150);
  r.send("V -150 150 8");
  r.step();
  EXPECT(r.out.left == -150 && r.out.right == 150);
  r.run(60);
  EXPECT(!(num(r.lastT(), 7) & F_SLOWED));
}

static void test_v_takes_three_fields() {
  Rig r;
  r.take('E');
  r.send("V 10 10 1");
  r.step();
  EXPECT(r.take('E').empty());
  for (const char *bad : {"V 10 10 4 0", "V 10 10 4 1", "V 10 10 4 ", "V 10 10 4 x", "V 10 10 4 1 1"}) {
    r.send(bad);
    r.step();
    auto e = r.take('E');
    EXPECT(e.size() == 1 && e[0].f[1] == "2");
  }
  // a rejected V leaves the previous command alone
  r.step();
  EXPECT(r.out.left == 10 && r.out.right == 10);
}

static void test_drive_into_range() {
  Rig r;
  r.cm = 200;
  r.send("V 120 120 1");
  r.step();
  EXPECT(r.out.left == 120);
  r.take('T');
  r.cm = 5;
  r.step();
  EXPECT(r.out.left == 60 && r.out.right == 60);
  r.run(60);
  EXPECT(num(r.lastT(), 7) == (F_MOVING | F_SLOWED));
  // obstacle gone while the command is still fresh: full speed again
  r.cm = 300;
  r.send("V 120 120 2");
  r.step();
  EXPECT(r.out.left == 120);
}

static void test_low_pack() {
  Rig r;
  r.mv = 10499;
  r.send("V 100 100 1");
  r.step();
  EXPECT(r.out.left == 0 && r.out.right == 0);
  auto e = r.take('E');
  EXPECT(e.size() == 1 && e[0].f[1] == "4");
  r.run(60);
  EXPECT(num(r.lastT(), 7) & F_LOW_PACK);
  r.mv = 10500;
  r.send("V 100 100 2");
  r.step();
  EXPECT(r.out.left == 100);
  r.run(60);
  EXPECT(!(num(r.lastT(), 7) & F_LOW_PACK));
  // low pack mid-drive stops it
  r.mv = 10000;
  r.step();
  EXPECT(r.out.left == 0);
}

static void test_pan_and_stop() {
  const int L = rover::PAN_EDGE_LEFT, R = rover::PAN_EDGE_RIGHT, MS = rover::PAN_MS_PER_DEG;
  CHECK(L > 45 && L <= 90 && R < -45 && R >= -90);
  Rig r;
  EXPECT(r.out.pan == 0);
  // A commanded angle is approached at one degree per PAN_MS_PER_DEG, never in one step.
  r.send("P 40");
  r.step();
  EXPECT(r.out.pan == 0);
  for (int deg = 1; deg <= 40; deg++) {
    int before{r.out.pan};
    r.run(MS);
    EXPECT(r.out.pan - before == 1);
  }
  r.run(100);
  EXPECT(r.out.pan == 40 && num(r.lastT(), 6) == 40);
  // One slow loop pass still moves no further than the elapsed time allows.
  r.send("P -40");
  r.step();
  r.step(10 * MS);
  EXPECT(r.out.pan == 30);
  r.run(80 * MS);
  EXPECT(r.out.pan == -40 && num(r.lastT(), 6) == -40);
  // The pan stops at its edges, whatever is asked for.
  const char *past_left[] = {"P 90", "P 91", "P 500", "P 4294967295"};
  for (const char *cmd : past_left) {
    r.send("P 0");
    r.run(200 * MS);
    r.send(cmd);
    r.run(200 * MS);
    EXPECT(r.out.pan == L && num(r.lastT(), 6) == L);
  }
  const char *past_right[] = {"P -90", "P -91", "P -500"};
  for (const char *cmd : past_right) {
    r.send("P 0");
    r.run(200 * MS);
    r.send(cmd);
    r.run(200 * MS);
    EXPECT(r.out.pan == R && num(r.lastT(), 6) == R);
  }
  // A new target mid-move turns the pan round from where it is.
  r.send("P 0");
  r.step();
  r.run(20 * MS);
  EXPECT(r.out.pan == R + 20);
  r.send("P -90");
  r.run(5 * MS);
  EXPECT(r.out.pan == R + 15);
  r.send("P 45");
  r.run(130 * MS);
  EXPECT(r.out.pan == 45);
  // S stops the pan where it is; it does not go on to its target.
  r.send("P -45");
  r.step();
  r.run(10 * MS);
  EXPECT(r.out.pan == 35);
  r.send("S");
  r.run(100 * MS);
  EXPECT(r.out.pan == 35 && num(r.lastT(), 6) == 35);
  r.send("P 45");
  r.step();
  r.run(10 * MS);
  EXPECT(r.out.pan == 45);
  EXPECT(r.take('E').empty());
  r.send("V 100 100 1");
  r.step();
  EXPECT(r.out.left == 100);
  r.send("S");
  r.step();
  EXPECT(r.out.left == 0 && r.out.right == 0 && r.out.pan == 45);
  r.run(60);
  EXPECT(num(r.lastT(), 7) == 0);
  // S in the same loop as a pending V wins
  r.send("V 100 100 2");
  r.send("S");
  r.step();
  EXPECT(r.out.left == 0);
}

static void test_malformed() {
  Rig r;
  r.take('H');
  const char *bad[] = {"X", "", "V", "V 1 2", "V 1 2 3 4", "V a b c", "V 1 2 -3", "P", "P x",
                       "S 1", "? x", "V  1 2 3", "V 1 2 3 ", "v 1 2 3"};
  size_t n = 0;
  for (const char *p : bad) {
    r.send(p);
    r.step();
    n++;
    auto e = r.take('E');
    EXPECT(e.size() == 1);
    EXPECT(e[0].f[1] == "1" || e[0].f[1] == "2");
  }
  EXPECT(n == sizeof bad / sizeof *bad);
  EXPECT(r.out.left == 0);
  EXPECT(r.c.bad_lines() == 0);
  EXPECT(r.take('H').empty());
}

static void test_tx_full() {
  Rig r;
  // Never drain: queue far more than the ring holds.
  for (int i = 0; i < 40; i++) {
    r.send("?");
    r.send("X");
    r.now += 50;
    r.out = r.c.tick(Inputs{r.now, r.mv, r.rail, r.trusted, r.cm, 0});
  }
  EXPECT(r.c.tx_dropped() > 0);
  EXPECT(r.c.tx_pending() <= Core::TX_SIZE);
  r.drain();
  EXPECT(!r.lines.empty());   // every drained line parsed with a valid checksum
  EXPECT(r.partial.empty());
  // after draining, new lines flow again
  r.send("?");
  r.drain();
  EXPECT(!r.take('H').empty());
}

static void test_seq_wrap_and_time_wrap() {
  Rig r;
  r.now = 0xFFFFFF00u;
  r.send("V 50 50 4294967295");
  r.step();
  uint32_t t0 = r.now;
  while ((uint32_t)(r.now - t0) < 299) r.step();
  EXPECT(r.out.left == 50);
  r.step();
  EXPECT(r.out.left == 0);
  EXPECT(num(r.lastT(), 9) == 4294967295L);
  r.send("V 50 50 4294967296");
  r.drain();
  EXPECT(r.take('E').size() == 1);
}

static void test_rail_field_and_hello() {
  // The next free bit, and the limits and the hold of 2026-12-07.
  EXPECT(F_RAIL == 64 && F_RAIL == 2 * F_SLOWED);
  EXPECT(RAIL_MIN_MV == 4750 && RAIL_MAX_MV == 5250 && RAIL_HOLD_MS == 200);
  Rig r;
  auto h = r.take('H');
  EXPECT(h.size() == 1 && h[0].f.size() == 12);
  EXPECT(h[0].f[9] == "rail_min=" + std::to_string(RAIL_MIN_MV));
  EXPECT(h[0].f[10] == "rail_max=" + std::to_string(RAIL_MAX_MV));
  EXPECT(h[0].f[11] == "rail_cal=0");  // this rig's core is built uncalibrated

  // The eleventh field is the rail as given, after seq. It is 0 while none is measured, and a rail of
  // 0 never raises the flag.
  r.now = 999;  // the ticks fall on 1000, 1001, ...: T lines at 1000, 1050, ...
  r.run(601);
  auto t = r.take('T');
  EXPECT(t.size() == 13);  // 1000 to 1600
  EXPECT(t[0].payload == "T 1000 12000 999 0 0 0 0 0 0 0");
  for (const Line &l : t) EXPECT(l.f.size() == 11 && l.f[10] == "0" && !(num(l, 7) & F_RAIL));
  r.rail = 4987;
  r.run(100);
  t = r.take('T');
  EXPECT(t.size() == 2 && t[0].payload == "T 1650 12000 999 0 0 0 0 0 0 4987");
  EXPECT(!rail_flag_in(t));
  r.rail = 65535;
  r.run(50);
  t = r.take('T');
  EXPECT(t.size() == 1 && t[0].f[10] == "65535");
}

static void test_rail_flag_hold() {
  // Raised once the rail has read outside the limits for RAIL_HOLD_MS: not 199 ticks after the last
  // good one, at 200.
  Rig c;
  c.now = 998;  // T lines at 999, 1049, ...: one at 1050 + 199
  c.run(52);    // ticks 999 to 1050, the rail 0
  c.rail = 4749;
  c.run(199);   // ticks 1051 to 1249
  auto t = c.take('T');
  EXPECT(t.size() == 6 && flags_at(t, 1249) == 0);
  // A run cut off before the hold counts for nothing: the next one starts afresh.
  c.rail = 0;
  c.run(100);   // ticks 1250 to 1349
  c.rail = 4749;
  c.run(199);   // ticks 1350 to 1548: 199 after the last good one
  t = c.take('T');
  EXPECT(t.size() == 5 && !rail_flag_in(t));
  c.run(1);     // the 200th: 1549
  t = c.take('T');
  EXPECT(t.size() == 1 && flags_at(t, 1549) == F_RAIL);
  Rig b;
  b.now = 999;  // T lines at 1000, 1050, ...: one at 1050 + 200
  b.run(51);    // ticks 1000 to 1050, the rail 0
  b.rail = 5251;
  b.run(200);   // to 1250
  t = b.take('T');
  EXPECT(t.size() == 6 && flags_at(t, 1200) == 0);
  EXPECT(flags_at(t, 1250) == F_RAIL);

  // Cleared once it has read inside again for as long: not 199 ticks after the last bad one, at 200.
  Rig e;
  e.now = 998;  // T lines at 999, 1049, ...: one at 1250 + 199
  e.rail = 4700;  // outside from the first tick: raised at 1199
  e.run(252);    // ticks 999 to 1250
  t = e.take('T');
  EXPECT(t.size() == 6 && flags_at(t, 1149) == 0 && flags_at(t, 1199) == F_RAIL);
  e.rail = 5000;
  e.run(249);    // ticks 1251 to 1499
  t = e.take('T');
  EXPECT(t.size() == 5 && flags_at(t, 1449) == F_RAIL);
  EXPECT(flags_at(t, 1499) == 0);
  Rig d;
  d.now = 999;  // T lines at 1000, 1050, ...: one at 1250 + 200
  d.rail = 4700;
  d.run(251);    // ticks 1000 to 1250
  t = d.take('T');
  EXPECT(t.size() == 6 && flags_at(t, 1200) == F_RAIL);
  d.rail = 5000;
  d.run(200);    // ticks 1251 to 1450
  t = d.take('T');
  EXPECT(t.size() == 4 && flags_at(t, 1400) == F_RAIL);
  EXPECT(flags_at(t, 1450) == 0);

  // The hold survives the wrap of millis(): outside from the first tick, raised 200 ticks on.
  Rig w;
  w.now = 0xFFFFFFEFu;  // ticks from 0xFFFFFFF0
  w.rail = 4700;
  w.run(201);
  t = w.take('T');
  EXPECT(t.size() == 5 && t[0].f[1] == "4294967280");  // then 0x22, 0x54, 0x86 and 0xB8, across the wrap
  EXPECT(flags_at(t, 0x22) == 0 && flags_at(t, 0x54) == 0 && flags_at(t, 0x86) == 0);
  EXPECT(flags_at(t, 0xB8) == F_RAIL);  // 0xFFFFFFF0 + 200
}

static void test_rail_flag_report_only() {
  // The limits are inclusive; one millivolt beyond either end is outside. (A rig is used up before
  // the next is made: the lines of them all arrive at the one made last.)
  Rig r;
  r.rail = RAIL_MIN_MV;
  EXPECT(flags_settled(r) == 0);
  r.rail = RAIL_MAX_MV;
  EXPECT(flags_settled(r) == 0);
  r.rail = RAIL_MIN_MV - 1;
  EXPECT(flags_settled(r) == F_RAIL);
  // A rail of 0 is not outside the limits: with the flag up it clears, after the hold and not before.
  r.rail = 0;
  r.run(150);
  EXPECT(num(r.lastT(), 7) == F_RAIL);
  EXPECT(flags_settled(r) == 0);
  Rig q;
  q.rail = RAIL_MAX_MV + 1;
  EXPECT(flags_settled(q) == F_RAIL);

  // A dip shorter than the hold does not raise the flag, one sample least of all, and a recovery
  // shorter than it does not clear it.
  Rig s;
  for (int i = 0; i < 3; i++) {  // 150 ms out, 150 ms in, three times over
    s.rail = 4600;
    s.run(150);
    s.rail = 5000;
    s.run(150);
  }
  EXPECT(!rail_flag_in(s.take('T')));
  s.rail = 4000;
  s.step();
  s.rail = 5000;
  s.run(600);
  EXPECT(!rail_flag_in(s.take('T')));
  s.rail = 4600;
  EXPECT(flags_settled(s) == F_RAIL);
  for (int i = 0; i < 2; i++) {  // 150 ms in, 150 ms out, twice: ends with the rail out
    s.rail = 5000;
    s.run(150);
    s.rail = 4600;
    s.run(150);
  }
  s.rail = 5000;
  s.run(150);  // 150 ms into the third recovery: still up
  auto t = s.take('T');
  EXPECT(!t.empty());
  for (const Line &l : t) EXPECT(num(l, 7) & F_RAIL);  // up through two short recoveries and into a third
  EXPECT(flags_settled(s) == 0);  // the third recovery runs on past the hold

  // A report only. With the flag up a command drives as ever, and nothing is sent about it; the
  // pack's low-voltage rule still refuses, and still alone.
  Rig d;
  d.rail = 4000;
  EXPECT(flags_settled(d) == F_RAIL);
  d.send("V 100 -80 7");
  d.step();
  EXPECT(d.out.left == 100 && d.out.right == -80);
  d.send("P 30");
  d.run(100);
  EXPECT(d.out.left == 100 && d.out.right == -80);
  EXPECT(d.take('E').empty());
  EXPECT(num(d.lastT(), 7) == (F_MOVING | F_RAIL));
  d.mv = 10499;
  d.step();
  EXPECT(d.out.left == 0 && d.out.right == 0);
  auto e = d.take('E');
  EXPECT(e.size() == 1 && e[0].f[1] == "4");
  d.mv = 12000;
  d.send("V 100 100 8");
  d.step();
  EXPECT(d.out.left == 100 && d.out.right == 100);
  d.run(60);  // inside the command's window, so it is not the timeout that reads in the flags
  EXPECT(num(d.lastT(), 7) == (F_MOVING | F_RAIL));
  EXPECT(d.take('E').empty());
}

static void test_rail_untrusted() {
  // An untrusted rail — BANDGAP_MV unset, the reading off by as much as 10 % — is reported but judged
  // on nothing: a rail far outside the limits never raises F_RAIL, however long it stays there, and
  // the eleventh field carries the measured rail whether trusted or not.
  Rig r;
  r.trusted = false;
  r.rail = 3000;  // far below RAIL_MIN_MV
  r.run(3000);
  auto t = r.take('T');
  EXPECT(!t.empty());
  for (const Line &l : t) {
    EXPECT(!(num(l, 7) & F_RAIL));
    EXPECT(num(l, 10) == 3000);
  }
  // Far above the upper limit too. (Each rig is used up before the next is made.)
  Rig q;
  q.trusted = false;
  q.rail = 9000;  // far above RAIL_MAX_MV
  q.run(1000);
  auto u = q.take('T');
  EXPECT(!u.empty());
  for (const Line &l : u) {
    EXPECT(!(num(l, 7) & F_RAIL));
    EXPECT(num(l, 10) == 9000);
  }
  // The contrast: trusted, the same far-out rail does raise the flag.
  Rig s;
  s.rail = 3000;
  EXPECT(flags_settled(s) == F_RAIL);
}

static void test_rail_flag_clears_when_untrusted() {
  // A flag raised while the rail is trusted clears after the hold once the rail becomes untrusted,
  // and stays clear.
  Rig r;
  r.rail = 4000;  // trusted, outside
  r.run(400);     // raised after the hold
  EXPECT(rail_flag_in(r.take('T')));
  r.trusted = false;
  r.run(400);  // past the hold from the switch: cleared
  auto t = r.take('T');
  EXPECT(!t.empty());
  EXPECT(!(num(t.back(), 7) & F_RAIL));
  r.run(200);  // and it stays clear
  EXPECT(!(num(r.lastT(), 7) & F_RAIL));
}

static void test_rail_cal_hello() {
  // The hello's rail_cal digit: 1 where the core is built calibrated. test_hello_and_state_line
  // carries the rail_cal=0 text in full; this is the other one.
  Rig r(true);
  auto h = r.take('H');
  EXPECT(h.size() == 1);
  EXPECT(h[0].payload == "H rover 2.3.0 pwm_max=150 slow_cm=80 creep_cm=10 creep_pwm=60 min_mv=10500 timeout_ms=300 rail_min=4750 rail_max=5250 rail_cal=1");
  EXPECT(h[0].f.size() == 12 && h[0].f[11] == "rail_cal=1");
}

static std::string hello_of(const ResetInfo &ri) {
  Rig r(true, &ri);
  auto h = r.take('H');
  CHECK(h.size() == 1);
  return h[0].payload;
}

static void test_reset_cause() {
  const std::string head = "H rover 2.3.0 pwm_max=150 slow_cm=80 creep_cm=10 creep_pwm=60 min_mv=10500 timeout_ms=300 rail_min=4750 rail_max=5250 rail_cal=1";
  // Each source, from MCUSR itself.
  EXPECT(hello_of({RST_PORF, 0}) == head + " reset=PWR mcusr=01 r2=00");
  EXPECT(hello_of({RST_EXTRF, 0}) == head + " reset=EXT mcusr=02 r2=00");
  EXPECT(hello_of({RST_BORF, 0}) == head + " reset=BOR mcusr=04 r2=00");
  EXPECT(hello_of({RST_WDRF, 0}) == head + " reset=WDT mcusr=08 r2=00");
  // Optiboot 5 and later: MCUSR was cleared, r2 carries it.
  EXPECT(hello_of({0, RST_EXTRF}) == head + " reset=EXT mcusr=00 r2=02");
  EXPECT(hello_of({0, RST_BORF}) == head + " reset=BOR mcusr=00 r2=04");
  // Optiboot 4.x: nothing to read. r2 is not a flag byte either: it is not believed.
  EXPECT(hello_of({0, 0}) == head + " reset=none mcusr=00 r2=00");
  EXPECT(hello_of({0, 0xA5}) == head + " reset=none mcusr=00 r2=A5");
  EXPECT(hello_of({0, 0x12}) == head + " reset=none mcusr=00 r2=12");
  // Several flags at once keep every name; MCUSR wins over r2; stray high bits in MCUSR are ignored.
  EXPECT(hello_of({RST_PORF | RST_EXTRF, 0}) == head + " reset=PWR+EXT mcusr=03 r2=00");
  EXPECT(hello_of({0x0F, 0}) == head + " reset=PWR+EXT+BOR+WDT mcusr=0F r2=00");
  EXPECT(hello_of({RST_BORF, RST_EXTRF}) == head + " reset=BOR mcusr=04 r2=02");
  EXPECT(hello_of({0xF2, 0}) == head + " reset=EXT mcusr=F2 r2=00");
  EXPECT(reset_flags({0, 0}) == 0 && reset_flags({RST_WDRF, 0}) == RST_WDRF);
  // The longest hello fits the line buffer with the version string's room to spare.
  EXPECT(hello_of({0x0F, 0x0F}).size() + 5 <= 180);

  // No ResetInfo (the host default, the twin): no reset fields, no F_BOOT.
  Rig plain(true);
  EXPECT(plain.take('H')[0].payload == head);
  plain.run(100);
  EXPECT(!(num(plain.lastT(), 7) & F_BOOT));

  // With one: F_BOOT is on the T lines for BOOT_FLAG_MS from the first tick, then off, and a
  // clock that starts partway through the 32-bit range does not matter.
  for (uint32_t start : {1000u, 0xFFFFFE00u}) {
    Rig r(true, &(const ResetInfo &)ResetInfo{RST_EXTRF, 0});
    r.take('H');
    r.now = start;
    r.run(BOOT_FLAG_MS + 200);
    auto t = r.take('T');
    EXPECT(!t.empty());
    long on = 0, off = 0;
    for (const Line &l : t) {
      const uint32_t age = (uint32_t)(strtoul(l.f[1].c_str(), nullptr, 10) - (start + 1));
      const bool booting = (num(l, 7) & F_BOOT) != 0;
      EXPECT(booting == (age < (uint32_t)BOOT_FLAG_MS));
      (booting ? on : off)++;
    }
    EXPECT(on >= BOOT_FLAG_MS / T_PERIOD_MS - 1 && off >= 3);
  }
  EXPECT(F_BOOT == 2 * F_RAIL && F_BOOT == 128);
  // A hello asked for later still says how this boot began.
  Rig q(true, &(const ResetInfo &)ResetInfo{RST_WDRF, 0});
  q.take('H');
  q.run(5000);
  q.send("?");
  q.drain();
  auto h = q.take('H');
  EXPECT(h.size() == 1 && h[0].f.size() == 15 && h[0].f[12] == "reset=WDT");
}

int main() {
  test_hello_and_state_line();
  test_reset_cause();
  test_cadence();
  test_checksum();
  test_clamp_and_directions();
  test_timeout_and_refresh();
  test_creep_below_creep_cm();
  test_cap_far_and_no_echo();
  test_cap_between();
  test_v_takes_three_fields();
  test_drive_into_range();
  test_low_pack();
  test_pan_and_stop();
  test_malformed();
  test_tx_full();
  test_seq_wrap_and_time_wrap();
  test_rail_field_and_hello();
  test_rail_flag_hold();
  test_rail_flag_report_only();
  test_rail_untrusted();
  test_rail_flag_clears_when_untrusted();
  test_rail_cal_hello();
  std::printf("rover_core: 22 tests, %d checks passed\n", g_checks);
  return 0;
}
