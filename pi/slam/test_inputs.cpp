// Host test of what the front end knows about the body (pi/slam/state_decode.hpp, body_inputs.hpp) and
// of the library around it (slam_lib.hpp, with a fake image tracker): State and Intent read from
// protobuf bytes, the gyro integrated between frame times (gaps and restarts left out), the head's pan
// interpolated and lagged, a result complete only when the State after it is in, and the same results
// whether the IMU and State arrive in boot-clock order or ahead of the frames. No OpenCV; under ASan
// and UBSan.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "slam_lib.hpp"

namespace {

using namespace rover::slam;

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.9g, want %.9g)\n", what, got, want);
    ++failures;
  }
}
void near(double got, double want, double tol, const char* what) { check(std::fabs(got - want) <= tol, what, got, want); }

constexpr std::int64_t ms = 1000000;

// ---- protobuf encoding, for the tests ----

void varint(std::string* s, std::uint64_t v) {
  while (v >= 0x80) {
    s->push_back(static_cast<char>((v & 0x7f) | 0x80));
    v >>= 7;
  }
  s->push_back(static_cast<char>(v));
}
void tag(std::string* s, unsigned field, unsigned wire) { varint(s, (static_cast<std::uint64_t>(field) << 3) | wire); }
void put_bytes(std::string* s, unsigned field, const std::string& b) {
  tag(s, field, 2);
  varint(s, b.size());
  s->append(b);
}
void put_f32(std::string* s, unsigned field, float f) {
  tag(s, field, 5);
  std::uint32_t u;
  std::memcpy(&u, &f, 4);
  for (int k = 0; k < 4; ++k) s->push_back(static_cast<char>((u >> (8 * k)) & 0xff));
}
std::string actuator(const char* name, float commanded, float applied) {
  std::string a;
  put_bytes(&a, 1, name);
  if (commanded != 0) put_f32(&a, 2, commanded);  // proto3 leaves a zero out
  if (applied != 0) put_f32(&a, 3, applied);
  return a;
}
std::string sensor(const char* name, float value, bool valid) {
  std::string a;
  put_bytes(&a, 1, name);
  put_f32(&a, 2, value);
  tag(&a, 3, 0);
  varint(&a, valid ? 1 : 0);
  return a;
}
// A State as roverd publishes it: a header, the mode, the three actuators, the sensors, the pack.
std::string state_bytes(float pan, float left, float right, float range_cm, bool range_valid, float pack) {
  std::string header;
  tag(&header, 1, 0);
  varint(&header, 123456789);
  std::string s;
  put_bytes(&s, 1, header);
  put_bytes(&s, 2, "IDLE");
  put_bytes(&s, 3, actuator("left_wheel", left, left));
  put_bytes(&s, 3, actuator("right_wheel", right, right));
  put_bytes(&s, 3, actuator("pan", pan, pan));
  put_bytes(&s, 4, sensor("range", range_cm, range_valid));
  put_bytes(&s, 4, sensor("pack", pack, true));
  put_f32(&s, 5, pack);
  tag(&s, 11, 0);  // at_home
  varint(&s, 1);
  return s;
}
std::string channel(const char* key, float v) {
  std::string e;
  put_bytes(&e, 1, key);
  put_f32(&e, 2, v);
  return e;
}
std::string intent_bytes(float linear, float angular, float pan) {
  std::string s;
  put_bytes(&s, 2, "agent-1");
  put_bytes(&s, 3, channel("linear", linear));
  put_bytes(&s, 3, channel("angular", angular));
  put_bytes(&s, 3, channel("pan", pan));
  return s;
}
const unsigned char* u8(const std::string& s) { return reinterpret_cast<const unsigned char*>(s.data()); }

void test_decode() {
  BusState st;
  const std::string a = state_bytes(-47.0f, 45.0f, -45.0f, 89.0f, true, 12.2f);
  check(decode_state(u8(a), a.size(), &st), "a State decodes");
  check(st.have_pan && st.pan_applied_deg == -47.0f && st.pan_commanded_deg == -47.0f, "the pan angle");
  check(st.have_wheels && st.left_applied == 45.0f && st.right_applied == -45.0f, "the wheels' applied PWM, signed");
  check(st.have_range && st.range_cm == 89.0f, "the range");
  near(static_cast<double>(st.pack_v), 12.2, 1e-5, "the pack voltage");

  const std::string idle = state_bytes(0.0f, 0.0f, 0.0f, 88.0f, false, 12.0f);
  check(decode_state(u8(idle), idle.size(), &st) && st.have_pan && st.pan_applied_deg == 0.0f && st.have_wheels, "a State of zeros (fields left out by proto3) decodes");
  check(!st.have_range, "a range marked invalid is not a range");

  {  // roverd's evidence for the start-up check (rover-bot#46): Header.source_time_ns (1), synced (2), seq (3) and State.last_intent_seq (10)
    std::string header, s;
    tag(&header, 1, 0);
    varint(&header, 1765400000123456789ULL);
    tag(&header, 2, 0);
    varint(&header, 1);
    tag(&header, 3, 0);
    varint(&header, 987654);
    put_bytes(&s, 1, header);
    tag(&s, 10, 0);
    varint(&s, 4242);
    BusState e;
    check(decode_state(u8(s), s.size(), &e) && e.have_header && e.synced && e.seq == 987654 && e.source_time_ns == 1765400000123456789LL && e.last_intent_seq == 4242,
          "State's header (time, synced, seq) and last_intent_seq decode");
    check(e.adapter_instance == 0 && e.motion_commands == 0, "an older roverd's State: no instance, no count of commands");
    tag(&s, 12, 0);  // State.adapter_instance, any 64 bits (rover-bot#164)
    varint(&s, 0xfedcba9876543210ULL);
    tag(&s, 13, 0);  // State.motion_commands
    varint(&s, 300);
    check(decode_state(u8(s), s.size(), &e) && e.adapter_instance == 0xfedcba9876543210ULL && e.motion_commands == 300 && e.last_intent_seq == 4242,
          "State's adapter_instance and motion_commands decode");
    const std::string none;
    BusState f;
    check(decode_state(u8(none), none.size(), &f) && !f.have_header && !f.synced && f.seq == 0 && f.last_intent_seq == 0, "no header: nothing claimed");
  }

  check(!decode_state(u8(a), a.size() - 3, &st), "a truncated State is refused");
  std::string junk(40, '\xff');
  check(!decode_state(u8(junk), junk.size(), &st), "bytes that are no message are refused");
  check(decode_state(nullptr, 0, &st) && !st.have_pan, "an empty message is a State with nothing in it");

  // Unknown fields are skipped, of every wire type.
  std::string extra = a;
  tag(&extra, 40, 0);
  varint(&extra, 300);
  tag(&extra, 41, 1);
  extra.append(8, 'x');
  put_bytes(&extra, 42, "hello");
  put_f32(&extra, 43, 1.0f);
  check(decode_state(u8(extra), extra.size(), &st) && st.pan_applied_deg == -47.0f, "unknown fields are skipped");

  BusIntent in;
  const std::string i = intent_bytes(0.3f, -0.25f, 60.0f);
  check(decode_intent(u8(i), i.size(), &in), "an Intent decodes");
  check(in.have_linear && in.linear == 0.3f && in.have_angular && in.angular == -0.25f && in.have_pan && in.pan_deg == 60.0f, "its channels");
  check(!decode_intent(u8(i), i.size() - 2, &in), "a truncated Intent is refused");
}

// ---- the gyro ----

void fill_gyro(GyroIntegrator* g, std::int64_t from, std::int64_t to, std::int64_t step, double rate) {
  for (std::int64_t t = from; t <= to; t += step) g->add_sample(t, rate);
}

void test_gyro() {
  {
    GyroIntegrator g;
    fill_gyro(&g, 0, 2000 * ms, 10 * ms, 0.2);
    const GyroResult r = g.integrate(500 * ms, 566666667);
    check(r.valid, "a frame interval inside steady data is valid");
    near(r.angle_rad, 0.2 * 0.066666667, 1e-9, "the angle is rate x time");
    near(static_cast<double>(r.covered_ns), static_cast<double>(r.span_ns), 1.0, "and all of it is covered");
  }
  {
    GyroIntegrator g;
    g.configure(-1.0, 50 * ms);
    fill_gyro(&g, 0, 1000 * ms, 10 * ms, 0.2);
    near(g.integrate(100 * ms, 200 * ms).angle_rad, -0.02, 1e-9, "the sign flips the turn");
  }
  {
    // A rate that rises linearly: the trapezoid is exact.
    GyroIntegrator g;
    for (std::int64_t t = 0; t <= 1000 * ms; t += 10 * ms) g.add_sample(t, static_cast<double>(t) * 1e-9);
    near(g.integrate(500 * ms, 600 * ms).angle_rad, (0.36 - 0.25) / 2.0, 1e-9, "a rising rate integrates exactly");
    near(g.integrate(503 * ms, 600 * ms).angle_rad, (0.6 * 0.6 - 0.503 * 0.503) / 2.0, 1e-9, "from between two samples too (linear interpolation)");
    // At the end of the interval the last sample's rate is held (a later sample is not used), which
    // costs the half-sample-step error of a rising rate: 0.5 * 7 ms * 7 ms * 1 rad/s^2.
    near(g.integrate(503 * ms, 597 * ms).angle_rad, (0.597 * 0.597 - 0.503 * 0.503) / 2.0, 3e-5, "and to between two samples, holding the last rate");
  }
  {
    // The IMU stops for 310 ms (the real recording's restart).
    GyroIntegrator g;
    fill_gyro(&g, 0, 990 * ms, 10 * ms, 0.2);
    fill_gyro(&g, 1300 * ms, 2000 * ms, 10 * ms, 0.2);
    check(g.integrate(900 * ms, 966666667).valid, "before the gap: valid");
    const GyroResult in = g.integrate(1000 * ms, 1066666667);
    check(!in.valid && in.covered_ns == 0, "inside the gap: no gyro, nothing integrated", static_cast<double>(in.covered_ns), 0);
    check(in.angle_rad == 0.0, "and no angle");
    const GyroResult across = g.integrate(1250 * ms, 1316666667);
    check(!across.valid, "an interval that ends just after the gap: no gyro");
    near(static_cast<double>(across.covered_ns), 16666667.0, 1.0, "with only the data after the gap counted");
    check(g.integrate(1400 * ms, 1466666667).valid, "after the gap: valid again");
    // The rate is held after the last sample for at most the gap threshold.
    check(g.integrate(960 * ms, 1020 * ms).valid, "a hold of 30 ms after the last sample is allowed");
    check(!g.integrate(960 * ms, 1100 * ms).valid, "a hold of 110 ms is not");
  }
  {
    // A restart noticed inside a stretch of otherwise dense samples.
    GyroIntegrator g;
    fill_gyro(&g, 0, 2000 * ms, 10 * ms, 0.2);
    g.add_restart(1005 * ms);
    const GyroResult r = g.integrate(980 * ms, 1020 * ms);
    check(!r.valid, "an interval over a restart is not valid");
    near(static_cast<double>(r.covered_ns), 30.0 * static_cast<double>(ms), 1.0, "the stretch with the restart in it is left out");
    check(g.integrate(1100 * ms, 1166666667).valid, "later intervals are unaffected");
    check(g.integrate(900 * ms, 1000 * ms).valid, "and earlier ones");
  }
  {
    // Only samples at or before the end of the interval count: later ones change nothing.
    GyroIntegrator a, b;
    fill_gyro(&a, 0, 1000 * ms, 10 * ms, 0.3);
    fill_gyro(&b, 0, 1000 * ms, 10 * ms, 0.3);
    fill_gyro(&b, 1010 * ms, 1100 * ms, 10 * ms, 9.9);
    const GyroResult ra = a.integrate(500 * ms, 566666667), rb = b.integrate(500 * ms, 566666667);
    check(ra.angle_rad == rb.angle_rad && ra.covered_ns == rb.covered_ns, "samples after the interval's end are not used");
    const GyroResult la = a.integrate(940 * ms, 1000 * ms), lb = b.integrate(940 * ms, 1000 * ms);
    check(la.angle_rad == lb.angle_rad, "also at the very end of the data");
  }
  {
    GyroIntegrator g(16);  // a ring that wraps
    fill_gyro(&g, 0, 1000 * ms, 10 * ms, 0.2);
    check(g.samples() == 16, "the ring holds its capacity", static_cast<double>(g.samples()), 16);
    check(g.integrate(900 * ms, 960 * ms).valid, "recent data are still there after wrapping");
    check(!g.integrate(100 * ms, 160 * ms).valid, "old data are gone");
    g.add_sample(500 * ms, 1.0);
    check(g.refused() == 1, "a sample whose time went back is refused and counted", static_cast<double>(g.refused()), 1);
    check(!g.integrate(5, 5).valid && !g.integrate(10, 5).valid, "an empty or reversed interval is not valid");
  }
}

// The three axes as a running integral (rotation_source.hpp): the rotation between two times, with the gaps and restarts left out.
void test_gyro3() {
  const auto fill = [](GyroTrack3* g, std::int64_t from, std::int64_t to, std::int64_t step, double wx, double wy, double wz) {
    for (std::int64_t t = from; t <= to; t += step) g->add_sample(t, wx, wy, wz);
  };
  double w[3] = {0, 0, 0};
  {
    GyroTrack3 g;
    fill(&g, 0, 1000 * ms, 10 * ms, 0.5, -0.25, 1.0);
    check(g.rotation_between(100 * ms, 600 * ms, w), "a rotation across a steady stretch is known");
    near(w[0], 0.25, 1e-9, "x: 0.5 rad/s for 0.5 s");
    near(w[1], -0.125, 1e-9, "y: -0.25 rad/s for 0.5 s");
    near(w[2], 0.5, 1e-9, "z: 1 rad/s for 0.5 s");
    check(g.rotation_between(103 * ms, 607 * ms, w), "and between times that are not samples'");
    near(w[2], 1.0 * 0.504, 1e-9, "interpolated between the samples around each time");
    check(!g.rotation_between(900 * ms, 1100 * ms, w), "a time after the newest sample is not known yet");
    check(!g.rotation_between(-10 * ms, 100 * ms, w), "nor one before the first");
    check(g.covers(1000 * ms) && !g.covers(1001 * ms), "covers: a sample at or after the time");
    check(g.alive(1200 * ms) && !g.alive(1400 * ms), "alive: a sample within 0.3 s");
  }
  {
    GyroTrack3 g;
    g.configure(50 * ms);
    fill(&g, 0, 200 * ms, 10 * ms, 0.0, 0.0, 1.0);
    fill(&g, 400 * ms, 600 * ms, 10 * ms, 0.0, 0.0, 1.0);  // a gap of 200 ms
    check(!g.rotation_between(150 * ms, 450 * ms, w), "a question across a gap has no answer");
    check(!g.rotation_between(250 * ms, 300 * ms, w), "nor one inside it");
    check(g.rotation_between(450 * ms, 550 * ms, w), "but one after it does");
    near(w[2], 0.1, 1e-9, "z: 0.1 rad over 100 ms");
    g.add_restart(650 * ms);
    fill(&g, 660 * ms, 700 * ms, 10 * ms, 0.0, 0.0, 1.0);
    check(!g.rotation_between(600 * ms, 680 * ms, w), "a restart between two samples cuts the stretch");
    check(g.rotation_between(660 * ms, 700 * ms, w), "and the stretch after it is fine");
  }
  {
    GyroTrack3 g(16);  // a ring that wraps keeps the newest
    fill(&g, 0, 500 * ms, 10 * ms, 0.0, 0.0, 1.0);
    check(g.rotation_between(400 * ms, 500 * ms, w), "after the ring wrapped the recent times are known");
    check(!g.rotation_between(100 * ms, 200 * ms, w), "and the ones it dropped are not");
    g.add_sample(490 * ms, 0, 0, 0);  // a time that went back is refused and changes nothing
    check(g.rotation_between(400 * ms, 500 * ms, w), "a sample whose time went back changes nothing");
    near(w[2], 0.1, 1e-9, "z still 0.1 rad over 100 ms");
  }
}

// ---- the bus history ----

void test_history() {
  BusHistory h;
  BusState s;
  for (int k = 0; k <= 20; ++k) {
    s.have_pan = true;
    s.pan_applied_deg = static_cast<float>(100.0 * k * 0.05);  // 100 deg/s
    s.have_wheels = true;
    s.left_applied = static_cast<float>(k);
    h.add_state(static_cast<std::int64_t>(k) * 50 * ms, s);
  }
  double d = 0;
  check(h.pan_at(120 * ms, &d), "pan between two States");
  near(d, 12.0, 1e-4, "is interpolated linearly");
  check(h.pan_at(100 * ms, &d) && std::fabs(d - 10.0) < 1e-4, "and exact at a State");
  check(!h.pan_at(-10 * ms, &d), "before the first State there is none");
  check(h.pan_at(1000 * ms, &d) && std::fabs(d - 100.0) < 1e-4, "at the last State's time");
  check(h.pan_at(1100 * ms, &d) && std::fabs(d - 100.0) < 1e-4, "after the last it is held for a while");
  check(!h.pan_at(1300 * ms, &d), "but not for long");
  check(!h.state_after(1000 * ms) && h.state_after(950 * ms), "whether a State is after a time");
  BusState got;
  std::int64_t age = 0;
  check(h.state_at(123 * ms, &got, &age) && got.left_applied == 2.0f && age == 23 * ms, "the State at a time, and its age");
  BusIntent in;
  check(!h.intent_at(500 * ms, &in, &age), "no Intent yet");
  BusIntent i1;
  i1.have_linear = true;
  i1.linear = 0.3f;
  h.add_intent(200 * ms, i1);
  check(h.intent_at(500 * ms, &in, &age) && in.linear == 0.3f && age == 300 * ms, "the newest Intent before a time");

  // States with no pan are skipped.
  BusHistory h2;
  BusState a, b, c;
  a.have_pan = c.have_pan = true;
  a.pan_applied_deg = 0;
  c.pan_applied_deg = 20;
  h2.add_state(0, a);
  h2.add_state(50 * ms, b);  // no pan in it
  h2.add_state(100 * ms, c);
  check(h2.pan_at(50 * ms, &d) && std::fabs(d - 10.0) < 1e-4, "a State without a pan is stepped over");
}

// ---- the library ----

// An image tracker that says what it is told: frame k turns by turns[k] (rad).
class FakeTracker : public ImageTracker {
 public:
  std::vector<double> turns;
  void track(const FrameIn& f, TrackerOut* out) override {
    *out = TrackerOut();
    out->have_prev = f.index > 0;
    out->far_valid = f.index > 0 && f.index < turns.size();
    out->far_turn_rad = out->far_valid ? turns[f.index] : 0.0;
    out->kept_total = 50;
    out->ns_total = 1000000;
  }
};

struct Collect : ResultSink {
  std::vector<FrameResult> r;
  void on_result(const FrameResult& x) override { r.push_back(x); }
};

enum class Order { kBoot, kInputsAhead };

struct Scene {
  std::int64_t t0 = 1000000000LL;
  int frames = 45;
  std::int64_t frame_dt = 66666667;
  double pan_rate = 30.0;       // deg/s
  double gyro_amp = 0.2;        // rad/s
};

double gyro_rate(const Scene& sc, std::int64_t t) {
  return sc.gyro_amp * std::sin(2.0 * 3.14159265358979 * static_cast<double>(t - sc.t0) * 1e-9 * 0.5);
}

// Runs a scene through a Core and returns the results. The IMU samples every 10 ms, the State every 50
// ms (pan ramping at pan_rate, wheels at 45 with a command in force), the frames every frame_dt; the
// fake camera's turn is the head's pan change plus the gyro's integral, so the two agree.
std::vector<FrameResult> run(const Scene& sc, const CoreConfig& cfg, Order order, double* corr, bool with_gap, double cam_sign = 0.0) {
  if (cam_sign == 0.0) cam_sign = cfg.gyro_sign;  // the world the configured sign is right for
  FakeTracker tr;
  // The camera's body turn for frame k: the true integral of the gyro rate between its time and the
  // previous one (the rate is a sine; integrate it exactly) plus the pan.
  tr.turns.assign(static_cast<std::size_t>(sc.frames), 0.0);
  const double w = 2.0 * 3.14159265358979 * 0.5;
  for (int k = 1; k < sc.frames; ++k) {
    const double ta = static_cast<double>(k - 1) * static_cast<double>(sc.frame_dt) * 1e-9, tb = static_cast<double>(k) * static_cast<double>(sc.frame_dt) * 1e-9;
    const double body = sc.gyro_amp / w * (std::cos(w * ta) - std::cos(w * tb));
    tr.turns[static_cast<std::size_t>(k)] = body * cam_sign + deg_to_rad(sc.pan_rate) * (tb - ta) * cfg.pan_sign;
  }
  Collect sink;
  Core core(cfg, &tr, &sink);

  struct Item {
    std::int64_t order_t;  // the time it is fed at
    int kind;              // 0 imu, 1 state, 2 intent, 3 frame, 4 restart
    std::int64_t t;
    int k;
  };
  std::vector<Item> items;
  const std::int64_t end = sc.t0 + sc.frames * sc.frame_dt + 200 * ms;
  for (std::int64_t t = sc.t0; t <= end; t += 10 * ms) {
    if (with_gap && t > sc.t0 + 1000 * ms && t < sc.t0 + 1300 * ms) continue;  // the IMU is silent for 300 ms
    items.push_back({t, 0, t, 0});
  }
  for (std::int64_t t = sc.t0; t <= end; t += 50 * ms) items.push_back({t, 1, t, 0});
  items.push_back({sc.t0 + 20 * ms, 2, sc.t0 + 20 * ms, 0});
  if (with_gap) items.push_back({sc.t0 + 1300 * ms, 4, sc.t0 + 1300 * ms, 0});
  for (int k = 0; k < sc.frames; ++k) {
    const std::int64_t t = sc.t0 + k * sc.frame_dt;
    items.push_back({order == Order::kBoot ? t : t + 120 * ms, 3, t, k});  // ahead: the frame is fed 120 ms late
  }
  // A stable sort by the time each is fed.
  for (std::size_t i = 1; i < items.size(); ++i) {
    Item x = items[i];
    std::size_t j = i;
    while (j > 0 && (items[j - 1].order_t > x.order_t || (items[j - 1].order_t == x.order_t && items[j - 1].kind > x.kind))) {
      items[j] = items[j - 1];
      --j;
    }
    items[j] = x;
  }

  std::vector<unsigned char> grey(16, 0);
  for (const Item& it : items) {
    switch (it.kind) {
      case 0: {
        ImuIn m;
        m.t_ns = it.t;
        m.report_id = 0x02;
        m.count = 3;
        m.v[2] = static_cast<float>(gyro_rate(sc, it.t));
        core.on_imu(m);
        break;
      }
      case 1: {
        const std::string s = state_bytes(static_cast<float>(sc.pan_rate * static_cast<double>(it.t - sc.t0) * 1e-9), 45.0f, -45.0f, 120.0f, true, 12.0f);
        BusIn b;
        b.t_ns = it.t;
        b.kind = kEvState;
        b.bytes = u8(s);
        b.len = s.size();
        core.on_bus(b);
        break;
      }
      case 2: {
        const std::string s = intent_bytes(0.3f, 0.0f, 0.0f);
        BusIn b;
        b.t_ns = it.t;
        b.kind = kEvIntent;
        b.bytes = u8(s);
        b.len = s.size();
        core.on_bus(b);
        break;
      }
      case 3: {
        FrameIn f;
        f.t_ns = it.t;
        f.index = static_cast<std::uint64_t>(it.k);
        f.grey = grey.data();
        f.width = 4;
        f.height = 4;
        core.on_frame(f);
        break;
      }
      default: {
        ImuRestartIn r;
        r.t_ns = it.t;
        r.cause = 2;
        core.on_imu_restart(r);
        break;
      }
    }
  }
  core.flush();
  if (corr != nullptr) *corr = core.report().gyro_vs_camera.corr();
  check(core.report().fe.results == static_cast<std::uint64_t>(sc.frames), "every frame gets a result", static_cast<double>(core.report().fe.results), sc.frames);
  return sink.r;
}

bool same(const FrameResult& a, const FrameResult& b) {
  return a.t_ns == b.t_ns && a.gyro_valid == b.gyro_valid && a.gyro_turn_rad == b.gyro_turn_rad && a.pan_valid == b.pan_valid && a.pan_deg == b.pan_deg &&
         a.pan_change_rad == b.pan_change_rad && a.cam_minus_head_rad == b.cam_minus_head_rad && a.drive_pwm == b.drive_pwm &&
         a.command_valid == b.command_valid && a.cmd_linear == b.cmd_linear && a.range_cm == b.range_cm;
}

void test_core() {
  const Scene sc;
  CoreConfig cfg;
  double corr_boot = 0, corr_ahead = 0;
  const std::vector<FrameResult> a = run(sc, cfg, Order::kBoot, &corr_boot, false);
  const std::vector<FrameResult> b = run(sc, cfg, Order::kInputsAhead, &corr_ahead, false);
  check(a.size() == 45 && b.size() == 45, "a result per frame", static_cast<double>(a.size()), 45);
  bool all_same = a.size() == b.size();
  for (std::size_t i = 0; all_same && i < a.size(); ++i) all_same = same(a[i], b[i]);
  check(all_same, "the results are the same whether the inputs arrive in boot order or ahead of the frames");
  check(corr_boot == corr_ahead, "and so is the correlation");

  // The numbers.
  const FrameResult& r = a[20];
  check(r.cam.have_prev && r.prev_t_ns == a[19].t_ns, "a result knows the frame before it");
  check(r.gyro_valid && r.gyro_covered > 0.999, "the gyro covered the interval", r.gyro_covered, 1);
  const double w = 2.0 * 3.14159265358979 * 0.5;
  const double ta = 19.0 * 0.066666667, tb = 20.0 * 0.066666667;
  near(r.gyro_turn_rad, sc.gyro_amp / w * (std::cos(w * ta) - std::cos(w * tb)), 2e-4, "the gyro turn is the integral of the rate (trapezoid on 10 ms samples)");
  check(r.pan_valid, "the pan is known");
  near(r.pan_deg, sc.pan_rate * tb, 1e-3, "the pan angle at the frame time");
  near(rad_to_deg(r.pan_change_rad), sc.pan_rate * 0.066666667, 1e-3, "and its change since the frame before");
  check(r.body_turn_valid, "the body's turn is known");
  near(r.cam_minus_head_rad, r.gyro_turn_rad, 3e-4, "camera turn less the head's is the gyro's turn");
  near(r.drive_pwm, 45.0, 1e-9, "the wheels' applied PWM");
  check(r.range_valid && r.range_cm == 120.0, "the range");
  check(a[5].command_valid && std::fabs(a[5].cmd_linear - 0.3) < 1e-6, "the command in force");
  check(!a[20].command_valid, "a command older than half a second is not in force");
  check(!r.floor_calibrated, "the floor numbers are marked uncalibrated by default");
  check(corr_boot > 0.99, "the gyro correlates with the camera's turn: sign right", corr_boot, 1);

  // A wrong gyro sign shows as a negative correlation, a right one after the flip as a positive one.
  CoreConfig flip = cfg;
  flip.gyro_sign = -1.0;
  double corr_flip = 0;
  run(sc, flip, Order::kBoot, &corr_flip, false);
  check(corr_flip > 0.99, "a configured sign of -1 against a camera that says so correlates +1", corr_flip, 1);
  // A camera whose body turn is the gyro's reversed, with the library left at +1: the correlation is -1,
  // which is how a recording says the sign needs flipping.
  double corr_wrong = 0;
  run(sc, cfg, Order::kBoot, &corr_wrong, false, -1.0);
  check(corr_wrong < -0.99, "a gyro of the wrong sign correlates -1", corr_wrong, -1);

  // The camera's lag against State: the image at t shows the pan State gave at t - lag.
  CoreConfig lag = cfg;
  lag.pan_lag_ns = 40 * ms;
  const std::vector<FrameResult> c = run(sc, lag, Order::kBoot, nullptr, false);
  near(c[20].pan_deg, sc.pan_rate * (tb - 0.040), 1e-3, "a pan lag of 40 ms pairs the image with the pan State gave 40 ms earlier");
  near(rad_to_deg(c[20].pan_change_rad), sc.pan_rate * 0.066666667, 1e-3, "the change is the same on a steady ramp");

  // The pan sign.
  CoreConfig ps = cfg;
  ps.pan_sign = -1.0;
  const std::vector<FrameResult> d = run(sc, ps, Order::kBoot, nullptr, false);
  near(d[20].pan_change_rad, -a[20].pan_change_rad, 1e-12, "a pan sign of -1 flips the head's turn");

  // An IMU gap and a restart: the frames in it have no gyro, the ones around it do.
  Scene gap = sc;
  const std::vector<FrameResult> g = run(gap, cfg, Order::kBoot, nullptr, true);
  int none = 0, first_none = -1, last_none = -1;
  for (std::size_t i = 1; i < g.size(); ++i) {
    if (!g[i].gyro_valid) {
      ++none;
      if (first_none < 0) first_none = static_cast<int>(i);
      last_none = static_cast<int>(i);
    }
  }
  check(none >= 4 && none <= 6, "a 300 ms IMU silence takes the gyro from four to six frames", none, 5);
  check(first_none >= 14 && last_none <= 20, "at the right place", first_none, 15);
  check(g[5].gyro_valid && g[30].gyro_valid, "and not from the frames around it");
  check(g[first_none].gyro_turn_rad == 0.0 || g[first_none].gyro_covered < 0.9, "a frame without gyro says how little was covered");
  bool body_ok = true;
  for (std::size_t i = 1; i < g.size(); ++i) body_ok = body_ok && (g[i].body_turn_valid == g[i].pan_valid);
  check(body_ok, "the pan and the camera still give the body's turn in the gap");
}

void test_wait_and_flush() {
  FakeTracker tr;
  tr.turns.assign(4, 0.001);
  Collect sink;
  CoreConfig cfg;
  Core core(cfg, &tr, &sink);
  std::vector<unsigned char> grey(4, 0);
  FrameIn f;
  f.grey = grey.data();
  f.width = f.height = 2;
  f.t_ns = 1000 * ms;
  f.index = 0;
  core.on_frame(f);
  check(sink.r.empty(), "without a State after it, a result waits");
  ImuIn m;
  m.report_id = 0x02;
  m.count = 3;
  m.t_ns = 1050 * ms;
  core.on_imu(m);
  check(sink.r.empty(), "an input at the frame's time does not end the wait");
  m.t_ns = 1061 * ms;
  core.on_imu(m);
  check(sink.r.size() == 1 && sink.r[0].t_ns == 1000 * ms, "an input 60 ms past the first frame gives its result", static_cast<double>(sink.r.size()), 1);
  f.t_ns = 1066 * ms;
  f.index = 1;
  core.on_frame(f);
  check(sink.r.size() == 1, "the next frame's result waits in its turn", static_cast<double>(sink.r.size()), 1);
  const std::string s = state_bytes(1.0f, 0.0f, 0.0f, 100.0f, true, 12.0f);
  BusIn b;
  b.t_ns = 1100 * ms;
  b.kind = kEvState;
  b.bytes = u8(s);
  b.len = s.size();
  core.on_bus(b);
  check(sink.r.size() == 2, "a State after the second frame gives its result", static_cast<double>(sink.r.size()), 2);
  f.t_ns = 1133 * ms;
  f.index = 2;
  core.on_frame(f);
  core.flush();
  check(sink.r.size() == 3, "flush gives the rest", static_cast<double>(sink.r.size()), 3);
  check(core.report().bus_undecoded == 0, "nothing was undecodable");

  BusIn bad;
  bad.t_ns = 1200 * ms;
  bad.kind = kEvState;
  const unsigned char junk[3] = {0xff, 0xff, 0xff};
  bad.bytes = junk;
  bad.len = 3;
  core.on_bus(bad);
  check(core.report().bus_undecoded == 1, "a State that does not parse is counted", static_cast<double>(core.report().bus_undecoded), 1);

  // Without a tracker the library only counts, as it did.
  Core plain;
  plain.on_frame(f);
  plain.on_imu(m);
  plain.on_imu_restart(ImuRestartIn());
  plain.flush();
  check(plain.report().frames.count == 1 && plain.report().imu_restarts == 1 && plain.report().fe.results == 0, "no tracker: the inputs are counted and nothing more");
}

// rover-bot#240 gap 6: the removed sonar's range in State is a sensor only when the range sensor is the sonar. With use_state_range off neither the filter's input
// (the frame result's range) nor the map's tap sees it.
struct RangeTap : StateTap {
  int states = 0, with_range = 0;
  void on_state(std::int64_t, const BusState& s) override {
    ++states;
    if (s.have_range) ++with_range;
  }
};

void test_the_states_range_can_be_ignored() {
  for (int pass = 0; pass < 2; ++pass) {
    const bool use = pass == 0;
    FakeTracker tr;
    tr.turns.assign(4, 0.001);
    Collect sink;
    CoreConfig cfg;
    cfg.use_state_range = use;
    Core core(cfg, &tr, &sink);
    RangeTap tap;
    core.set_state_tap(&tap);
    std::vector<unsigned char> grey(4, 0);
    FrameIn f;
    f.grey = grey.data();
    f.width = f.height = 2;
    for (int i = 0; i < 3; ++i) {
      f.t_ns = (1000 + 66 * i) * ms;
      f.index = static_cast<std::uint64_t>(i);
      core.on_frame(f);
      const std::string s = state_bytes(1.0f, 0.0f, 0.0f, 100.0f, true, 12.0f);
      BusIn b;
      b.t_ns = (1000 + 66 * i + 20) * ms;
      b.kind = kEvState;
      b.bytes = u8(s);
      b.len = s.size();
      core.on_bus(b);
    }
    core.flush();
    check(tap.states == 3 && tap.with_range == (use ? 3 : 0), use ? "the sonar's range reaches the map's tap" : "slam_range_sensor none or tof: the map's tap sees no range",
          static_cast<double>(tap.with_range), use ? 3 : 0);
    bool any = false;
    for (const FrameResult& r : sink.r) any = any || r.range_valid;  // (the first frame precedes the first State)
    check(use ? any : !any, use ? "and the frame results carry it" : "and no frame result carries it (the filter fuses nothing)");
  }
}

void test_correlation() {
  Correlation c;
  for (int i = 0; i < 20; ++i) c.add(i * 0.1, 2.0 * i * 0.1 + 1.0);
  near(c.corr(), 1.0, 1e-12, "a line has correlation 1");
  near(c.slope(), 2.0, 1e-12, "and its slope");
  Correlation n;
  for (int i = 0; i < 20; ++i) n.add(i * 0.1, -3.0 * i * 0.1);
  near(n.corr(), -1.0, 1e-12, "a falling line, -1");
  near(n.slope(), -3.0, 1e-12, "slope -3");
  Correlation e;
  check(e.corr() == 0.0 && e.slope() == 0.0, "nothing gives zero");
}

}  // namespace

int main() {
  test_decode();
  test_gyro();
  test_gyro3();
  test_history();
  test_core();
  test_wait_and_flush();
  test_the_states_range_can_be_ignored();
  test_correlation();
  if (failures != 0) {
    std::fprintf(stderr, "test_inputs: %d failures\n", failures);
    return 1;
  }
  std::puts("test_inputs: ok");
  return 0;
}
