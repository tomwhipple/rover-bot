// Host test of the driven path on its way to the bus (pi/slam/trail_feed.hpp, trail_wire.hpp; rover-bot#163). No protobuf, zenoh or OpenCV.
//
//   test_trail_wire           the checks below; exit 0 when they pass
//   test_trail_wire --emit    one line per MapTrail, for sim/tests/test_map_command_wire.py (which builds the same message with robo-control's
//                             generated class from the values on the line and compares the bytes, which must be the library's):
//                               tr <map_id hex|-> <revision> <spacing hex float> <first_stamp> <last_stamp> <clock> <seq> <time_ns> <synced>
//                                  <x_mm,..> <y_mm,..> <flags,..> <hex of the message>
//
// Checked here: what the feed copies (millimetres, flags, the times of the first and last point, the revision), that a refresh happens at
// most once a period and only for a changed trail, that a second thread offering poses while another takes snapshots never sees a torn one,
// what the publisher pushes (when, how often, never nothing) and answers (the whole trail at once, also what was not yet pushed), the
// stamps on both clocks, and that the largest message fits kMaxTrailBytes.
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "trail_wire.hpp"

namespace {

using namespace rover::slam;
namespace tw = rover::slam::trail_wire;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.9g, want %.9g)\n", what, got, want);
    ++failures;
  }
}
void check_eq(long long got, long long want, const char* what) { check(got == want, what, static_cast<double>(got), static_cast<double>(want)); }

std::string hex(const unsigned char* b, std::size_t n) {
  static const char* d = "0123456789abcdef";
  std::string s;
  for (std::size_t i = 0; i < n; ++i) {
    s += d[b[i] >> 4];
    s += d[b[i] & 15];
  }
  return s;
}

constexpr std::int64_t kSec = 1000000000LL;
constexpr std::int64_t kMs = 1000000LL;

// 20 poses along x at 1/16 m, a hand drive from the 9th to the 13th, a correction before the 16th. All kept (1/16 m is over the 0.05 m spacing).
void drive_line(TrailFeed* f, std::int64_t t0_ns) {
  for (int i = 0; i < 20; ++i) {
    if (i == 15) f->break_segment();
    f->add(-0.5 + 0.0625 * i, 0.25 - 0.125 * (i % 2), 0.0, t0_ns + i * 100 * kMs, i >= 8 && i <= 12);
  }
}

void test_feed() {
  TrailFeed f;
  TrailSnapshot s;
  std::uint64_t seq = 0;
  check(!f.take(&s, &seq), "nothing to take before the first refresh");
  drive_line(&f, 2 * kSec);
  check(!f.take(&s, &seq), "nothing is taken before a refresh: add() alone publishes nothing");
  check(f.refresh(10 * kSec), "the first refresh copies");
  check(f.take(&s, &seq) && seq == 1, "the snapshot is taken");
  check_eq(s.n, 20, "all twenty poses kept");
  check_eq(s.x_mm[0], -500, "the first point's x in mm");
  check_eq(s.y_mm[0], 250, "its y");
  check_eq(s.x_mm[19], 688, "the last point's x: -500 + 19 * 62.5, rounded");
  check_eq(s.y_mm[1], 125, "y alternates 250 and 125");
  check_eq(s.flags[0], 1, "the first point starts a segment");
  check_eq(s.flags[7], 0, "a hand-free point");
  check_eq(s.flags[8], 2, "the first by-hand point (no segment start)");
  check_eq(s.flags[12], 2, "the last by-hand point");
  check_eq(s.flags[13], 0, "back to the controller");
  check_eq(s.flags[14], 0, "before the correction");
  check_eq(s.flags[15], 1, "the point after break_segment() starts a segment");
  check_eq(s.first_ms, 2000, "the first point's boot time in ms");
  check_eq(s.last_ms, 3900, "the last point's");
  check(s.spacing_m == 0.05f, "the spacing now");
  check(!f.take(&s, &seq, seq), "the same snapshot is not taken twice when asked not to");
  check(!f.refresh(10 * kSec + kSec / 2), "nothing changed: no refresh");
  f.add(1.0, 0.25, 0.0, 12 * kSec, false);
  check(!f.refresh(10 * kSec + kSec / 2), "a changed trail waits for the period (1 s)");
  check(f.refresh(11 * kSec + 1), "and is copied after it");
  check(f.take(&s, &seq) && seq == 2 && s.n == 21, "the second snapshot has the new point");
  f.clear();
  check(f.refresh(13 * kSec), "a cleared trail is a change");
  check(f.take(&s, &seq) && s.n == 0, "an empty snapshot");
  // a pose far off the map is cut to what 32 bits hold, never wrapped
  check_eq(TrailFeed::to_mm(3.0e9f), 2000000000, "to_mm clips");
  check_eq(TrailFeed::to_mm(-0.0004f), 0, "to_mm rounds");
  check_eq(TrailFeed::to_mm(-0.0006f), -1, "to_mm rounds negative");
}

// The mapper's thread offers poses and refreshes; the bus thread takes snapshots as fast as it can: every snapshot is whole.
void test_threads() {
  TrailFeed f(0);  // refresh at every change
  std::atomic<bool> stop{false};
  std::thread producer([&] {
    std::int64_t t = 0;
    for (int i = 0; i < 400000 && !stop.load(); ++i) {
      t += 20 * kMs;
      f.add(0.07 * i, 0.0, 0.0, t, (i / 500) % 2 == 1);  // 7 cm steps are all kept; the trail fills, thins and goes on
      f.refresh(t);
    }
    stop.store(true);
  });
  std::uint64_t seen = 0, taken = 0, torn = 0;
  TrailSnapshot s;
  while (!stop.load() || taken == 0) {
    std::uint64_t seq = 0;
    if (!f.take(&s, &seq, seen)) continue;
    seen = seq;
    ++taken;
    bool ok = s.n >= 1 && s.n <= kTrailCapacity && (s.flags[0] & 1) != 0;  // the oldest point always starts a segment
    // x only ever grows along the trail (the poses go one way)
    for (std::uint32_t i = 1; ok && i < s.n; ++i) ok = s.x_mm[i] > s.x_mm[i - 1];
    if (!ok) ++torn;
  }
  producer.join();
  check(taken > 10, "the consumer took many snapshots while the producer ran", static_cast<double>(taken), 10);
  check_eq(static_cast<long long>(torn), 0, "no torn snapshot");
}

struct Sent {
  std::vector<std::string> msgs;
};

void test_publisher() {
  TrailFeed f(0);
  tw::TrailPublisher p("room-1", 10 * kSec);
  Sent sent, answered;
  auto put = [&](const unsigned char* d, std::size_t n) {
    sent.msgs.push_back(hex(d, n));
    return true;
  };
  auto reply = [&](const unsigned char* d, std::size_t n) {
    answered.msgs.push_back(hex(d, n));
    return true;
  };
  check(!p.poll(f, put, true, 100 * kSec, 1765000000LL * kSec), "nothing to say with no snapshot");
  check(!p.answer(f, reply, true, 100 * kSec, 1765000000LL * kSec), "nothing to answer with no snapshot");
  drive_line(&f, 98 * kSec);
  f.refresh(99 * kSec);
  check(p.poll(f, put, true, 100 * kSec, 1765000000LL * kSec), "the first trail goes out at once");
  check(!p.poll(f, put, true, 101 * kSec, 1765000001LL * kSec), "and is not sent again while it has not changed");
  f.add(1.0, 0.25, 0.0, 101 * kSec, false);
  f.refresh(101 * kSec);
  check(!p.poll(f, put, true, 105 * kSec, 1765000005LL * kSec), "a change waits for 10 s since the last push");
  check(p.answer(f, reply, true, 105 * kSec, 1765000005LL * kSec), "a query is answered at once with the newest, pushed or not");
  check(p.poll(f, put, true, 110 * kSec, 1765000010LL * kSec), "the change goes out when the period has passed");
  check(!p.poll(f, put, true, 125 * kSec, 1765000025LL * kSec), "and then nothing until the next change");
  check_eq(static_cast<long long>(sent.msgs.size()), 2, "two pushes");
  check_eq(static_cast<long long>(answered.msgs.size()), 1, "one answer");
  check(answered.msgs[0].size() > sent.msgs[0].size(), "the answer has the extra point the first push did not", 0, 0);
  check_eq(static_cast<long long>(p.stats().published), 2, "published counted");
  check_eq(static_cast<long long>(p.stats().answered), 1, "answered counted");
  // a refused put is not retried at once, and is counted
  TrailFeed g(0);
  tw::TrailPublisher q("room-1", 10 * kSec);
  drive_line(&g, 0);
  g.refresh(1 * kSec);
  int calls = 0;
  auto refuse = [&](const unsigned char*, std::size_t) {
    ++calls;
    return false;
  };
  check(!q.poll(g, refuse, true, 2 * kSec, 3 * kSec), "a refused put is false");
  check(!q.poll(g, refuse, true, 3 * kSec, 4 * kSec) && calls == 1, "and is not tried again at once");
  check_eq(static_cast<long long>(q.stats().put_failures), 1, "counted");
  // an empty trail says nothing
  TrailFeed e(0);
  tw::TrailPublisher z("room-1");
  e.add(0, 0, 0, 0, false);
  e.clear();
  e.refresh(kSec);
  check(!z.poll(e, put, true, 20 * kSec, 20 * kSec) && !z.answer(e, reply, true, 20 * kSec, 20 * kSec), "an empty trail is neither pushed nor answered");
}

void test_stamps() {
  // 1 000 ms after boot, now is 5 s after boot: the point is 4 s old
  check_eq(static_cast<long long>(tw::stamp_of(1000, 5 * kSec, 1765000000LL * kSec)), 1765000000LL * kSec - 4 * kSec, "age 4 s on the wall clock");
  check_eq(static_cast<long long>(tw::stamp_of(1000, 5 * kSec, 5 * kSec)), 1 * kSec, "age 4 s on the boot clock");
  // the 32-bit millisecond count wraps after 49.7 days: a point made 100 ms before the wrap, seen 100 ms after it
  const std::int64_t boot_after = (4294967296LL + 100) * kMs;
  check_eq(static_cast<long long>(tw::stamp_of(4294967196U, boot_after, boot_after)), 4294967196LL * kMs, "age across the wrap");
  check_eq(static_cast<long long>(tw::stamp_of(1000, 5 * kSec, 2 * kSec)), 0, "an age longer than the clock gives 0, never a wrapped number");
}

// 2048 points of the biggest numbers: fits, and does not fit a buffer that is too small (0, never half a message).
void test_size() {
  static std::int32_t x[kTrailCapacity], y[kTrailCapacity];
  static std::uint32_t fl[kTrailCapacity];
  for (std::size_t i = 0; i < kTrailCapacity; ++i) {
    x[i] = (i % 2 == 0) ? -2000000000 : 2000000000;
    y[i] = (i % 2 == 0) ? 2000000000 : -2000000000;
    fl[i] = 3;
  }
  tw::TrailOut t;
  const std::string big(200, 'm');
  t.map_id = big.c_str();
  t.revision = 0xFFFFFFFFFFULL;
  t.spacing_m = 0.4f;
  t.x_mm = x;
  t.y_mm = y;
  t.flags = fl;
  t.n = kTrailCapacity;
  t.first_stamp_ns = 1765000000123456789ULL;
  t.last_stamp_ns = 1765000099123456789ULL;
  explore_wire::Stamp st;
  st.seq = 0xFFFFFFFFFFULL;
  st.source_time_ns = 1765000099123456789ULL;
  st.synced = true;
  static unsigned char buf[tw::kMaxTrailBytes];
  const std::size_t n = tw::encode_map_trail(t, st, buf, sizeof buf);
  check(n > 0 && n <= tw::kMaxTrailBytes, "the largest trail fits kMaxTrailBytes", static_cast<double>(n), tw::kMaxTrailBytes);
  check(n > 20000, "and is about 22 KB", static_cast<double>(n), 22000);
  check_eq(static_cast<long long>(tw::encode_map_trail(t, st, buf, n - 1)), 0, "a buffer one byte short gives 0");
  t.n = 0;
  check_eq(static_cast<long long>(tw::encode_map_trail(t, st, buf, sizeof buf)), 0, "no points gives 0");
}

std::string join_i(const std::vector<std::int64_t>& v) {
  if (v.empty()) return "-";
  std::string s;
  for (std::size_t i = 0; i < v.size(); ++i) s += (i ? "," : "") + std::to_string(v[i]);
  return s;
}

void emit_row(const char* map_id, const TrailSnapshot& s, std::uint64_t first, std::uint64_t last, std::uint32_t clock, std::uint64_t seq, std::uint64_t time_ns,
              bool synced, std::uint64_t revision) {
  tw::TrailOut t;
  t.map_id = map_id;
  t.revision = revision;
  t.spacing_m = s.spacing_m;
  t.x_mm = s.x_mm.data();
  t.y_mm = s.y_mm.data();
  t.flags = s.flags.data();
  t.n = s.n;
  t.first_stamp_ns = first;
  t.last_stamp_ns = last;
  t.stamp_clock = clock;
  explore_wire::Stamp st;
  st.seq = seq;
  st.source_time_ns = time_ns;
  st.synced = synced;
  static unsigned char buf[tw::kMaxTrailBytes];
  const std::size_t n = tw::encode_map_trail(t, st, buf, sizeof buf);
  std::vector<std::int64_t> xs, ys, fs;
  for (std::uint32_t i = 0; i < s.n; ++i) {
    xs.push_back(s.x_mm[i]);
    ys.push_back(s.y_mm[i]);
    fs.push_back(s.flags[i]);
  }
  const std::string id = std::strlen(map_id) == 0 ? "-" : hex(reinterpret_cast<const unsigned char*>(map_id), std::strlen(map_id));
  std::printf("tr %s %llu %a %llu %llu %u %llu %llu %d %s %s %s %s\n", id.c_str(), static_cast<unsigned long long>(revision), static_cast<double>(s.spacing_m),
              static_cast<unsigned long long>(first), static_cast<unsigned long long>(last), clock, static_cast<unsigned long long>(seq),
              static_cast<unsigned long long>(time_ns), synced ? 1 : 0, join_i(xs).c_str(), join_i(ys).c_str(), join_i(fs).c_str(), hex(buf, n).c_str());
}

// What the publisher really sends (its own stamps, header and clock), captured from put(), and a hand-made one with negative numbers.
void emit() {
  {  // synced: UTC, through the publisher
    TrailFeed f(0);
    drive_line(&f, 2 * kSec);
    f.refresh(5 * kSec);
    tw::TrailPublisher p("room-1");
    TrailSnapshot s;
    std::uint64_t seq = 0;
    f.take(&s, &seq);
    std::string sent;
    p.poll(f, [&](const unsigned char* d, std::size_t n) { sent = hex(d, n); return true; }, true, 5 * kSec, 1765000000123456789LL);
    const std::uint64_t first = 1765000000123456789ULL - 3 * kSec, last = 1765000000123456789ULL - 1100 * kMs;  // 5000 - 2000 ms, 5000 - 3900 ms
    emit_row("room-1", s, first, last, tw::kClockUtc, 1, 1765000000123456789ULL, true, s.revision);
    // the publisher's own bytes are the ones that row has
    unsigned char buf[tw::kMaxTrailBytes];
    tw::TrailOut t;
    t.map_id = "room-1";
    t.revision = s.revision;
    t.spacing_m = s.spacing_m;
    t.x_mm = s.x_mm.data();
    t.y_mm = s.y_mm.data();
    t.flags = s.flags.data();
    t.n = s.n;
    t.first_stamp_ns = first;
    t.last_stamp_ns = last;
    explore_wire::Stamp st;
    st.seq = 1;
    st.source_time_ns = 1765000000123456789ULL;
    st.synced = true;
    const std::size_t n = tw::encode_map_trail(t, st, buf, sizeof buf);
    check(sent == hex(buf, n), "the publisher's bytes are encode_map_trail's, with the stamps worked out here");
  }
  {  // not synced: the boot clock, two segments, negative coordinates, a point of 0 0
    TrailFeed f(0);
    f.add(0.0, 0.0, 0.0, 1 * kSec, false);
    f.add(-1.0625, -0.5, 0.0, 2 * kSec, false);
    f.break_segment();
    f.add(3.0, -4.0, 1.0, 3 * kSec, true);
    f.add(3.0625, -4.0, 1.0, 4 * kSec, true);
    f.refresh(5 * kSec);
    TrailSnapshot s;
    std::uint64_t seq = 0;
    f.take(&s, &seq);
    emit_row("", s, 1 * kSec, 4 * kSec, tw::kClockBoot, 2, 7 * kSec, false, s.revision);
  }
  {  // one point only, and a map id at its limit
    TrailFeed f(0);
    f.add(0.5, 0.5, 0.0, 9 * kMs, false);
    f.refresh(kSec);
    TrailSnapshot s;
    std::uint64_t seq = 0;
    f.take(&s, &seq);
    const std::string id(64, 'q');
    emit_row(id.c_str(), s, 1, 1, tw::kClockUtc, 300000, 1765000000999999999ULL, true, 4294967295ULL);
  }
  {  // a full trail (2048 points, far apart), to its limit
    static TrailFeed f(0);
    for (std::size_t i = 0; i < kTrailCapacity; ++i) f.add(0.3 * static_cast<double>(i) - 300.0, -0.3 * static_cast<double>(i), 0.0, static_cast<std::int64_t>(i) * 100 * kMs, i % 7 == 3);
    f.refresh(1000 * kSec);
    static TrailSnapshot s;
    std::uint64_t seq = 0;
    f.take(&s, &seq);
    check_eq(s.n, static_cast<long long>(kTrailCapacity), "the full trail has 2048 points");
    emit_row("room-1", s, 1765000000000000000ULL, 1765000204700000000ULL, tw::kClockUtc, 9, 1765000204800000000ULL, true, s.revision);
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 1 && !std::strcmp(argv[1], "--emit")) {
    emit();
    return failures == 0 ? 0 : 1;
  }
  test_feed();
  test_threads();
  test_publisher();
  test_stamps();
  test_size();
  if (failures != 0) {
    std::fprintf(stderr, "test_trail_wire: %d checks failed\n", failures);
    return 1;
  }
  std::puts("test_trail_wire: ok");
  return 0;
}
