// Host test of the pose message's encoder (pi/slam/pb_encode.hpp, pose_encode.hpp) and of the publisher that
// feeds it (pose_publisher.hpp). No protobuf, zenoh or OpenCV in the build.
//
//   test_pose_encode            the checks below; exit 0 when they pass
//   test_pose_encode --emit     one line per case on stdout for sim/tests/test_pose_wire.py: the inputs (hex
//                               floats, exact) and the bytes the encoder made, which that test decodes with
//                               robo-control's generated Python PoseEstimate and compares, byte for byte,
//                               with what the library serialises for the same message
//
// Checked here: nothing in the encode or the publisher's drain allocates; the largest message fits
// kMaxPoseBytes; a buffer that is too small gives 0 and never a partial message; a sub-message over 127
// bytes gets a two-byte length; the publisher sends only the newest of what has queued, counts the
// rest, numbers its messages from 1, and puts the frame's time on the UTC clock.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string>
#include <vector>

#include "pose_encode.hpp"
#include "pose_publisher.hpp"
#include "start_rule.hpp"
#include "state_decode.hpp"

namespace {
std::size_t g_allocations = 0;
}  // namespace

void* operator new(std::size_t n) {
  ++g_allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void* operator new[](std::size_t n) {
  ++g_allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.9g, want %.9g)\n", what, got, want);
    ++failures;
  }
}

// A deterministic generator, so the cases are the same on every run.
struct Lcg {
  std::uint64_t s;
  std::uint64_t next() {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return s >> 11;
  }
  double uniform(double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(next() & 0xFFFFFFFFFFULL) / 1099511627775.0); }
};

struct Case {
  OdomOut odom;
  PoseStamp stamp;
  std::string map_id;
};

OdomOut zero_odom() { return OdomOut(); }

// The numbers of one case in the order test_pose_wire.py reads them.
void emit(const Case& c) {
  unsigned char buf[kMaxPoseBytes];
  PoseStamp st = c.stamp;
  st.map_id = c.map_id.c_str();
  const std::size_t n = encode_pose(c.odom, st, buf, sizeof buf);
  const OdomOut& o = c.odom;
  std::printf("%llu %d %llu %llu %s %llu", static_cast<unsigned long long>(st.source_time_ns), st.synced ? 1 : 0,
              static_cast<unsigned long long>(st.seq), static_cast<unsigned long long>(st.stamp_ns),
              c.map_id.empty() ? "-" : c.map_id.c_str(), static_cast<unsigned long long>(st.map_revision));
  std::printf(" %a %a %a %a %a %a %a %a", o.x, o.y, o.heading, o.v, o.w, o.gain_l, o.gain_r, o.deadband);
  for (int k = 0; k < 9; ++k) std::printf(" %a", o.pose_cov[k]);
  std::printf(" %u %u %d ", o.flags, o.used, o.driven ? 1 : 0);
  for (std::size_t k = 0; k < n; ++k) std::printf("%02x", buf[k]);
  std::printf("\n");
}

std::vector<Case> cases() {
  std::vector<Case> out;
  {  // nothing set: only the header, the (empty) poses, the covariance and the map entries
    Case c;
    c.odom = zero_odom();
    c.stamp.source_time_ns = 1;
    out.push_back(c);
  }
  {  // a typical frame
    Case c;
    c.odom = zero_odom();
    c.odom.valid = true;
    c.odom.x = 1.234567891;
    c.odom.y = -0.0456789;
    c.odom.heading = -2.7182818;
    c.odom.v = 0.1234;
    c.odom.w = -0.3333;
    c.odom.gain_l = 0.0712;
    c.odom.gain_r = 0.0668;
    c.odom.deadband = 0.81;
    const double cov[9] = {1e-4, 2e-6, -3e-7, 2e-6, 4e-4, 5e-7, -3e-7, 5e-7, 9e-5};
    for (int k = 0; k < 9; ++k) c.odom.pose_cov[k] = cov[k];
    c.odom.used = kMeasFloorFwd | kMeasFloorTurn | kMeasFarTurn;
    c.odom.driven = true;
    c.stamp = {1796000000123456789ULL, true, 42, 1796000000100000000ULL, "", 0, FrameOrigin(), false};
    out.push_back(c);
  }
  {  // every flag, every source, the largest map id, a big revision and sequence
    Case c;
    c.odom = zero_odom();
    c.odom.valid = true;
    c.odom.x = 123456.789;
    c.odom.y = -98765.4321;
    c.odom.heading = 3.14159265358979;
    c.odom.v = -0.5;
    c.odom.w = 1.5;
    c.odom.gain_l = 0.2;
    c.odom.gain_r = 0.005;
    c.odom.deadband = 1.3;
    for (int k = 0; k < 9; ++k) c.odom.pose_cov[k] = (k % 2 ? -1 : 1) * 1e3 * (k + 1);
    c.odom.flags = kFlagStuck | kFlagSlip | kFlagVisionLost | kFlagLost;
    c.odom.used = kMeasFloorFwd | kMeasFloorLeft | kMeasFloorTurn | kMeasFarTurn | kMeasGyro | kMeasSonar | kMeasNoMotion | kMeasReacquired;
    c.odom.driven = true;
    c.map_id = std::string(kMaxMapIdBytes, 'm');
    c.stamp = {18446744073709551615ULL, true, 18446744073709551615ULL, 1796000000100000000ULL, "", 18446744073709551615ULL, FrameOrigin(), false};
    out.push_back(c);
  }
  {  // the flags one at a time, with the sources that go with them
    const std::uint32_t flags[] = {kFlagStuck, kFlagSlip, kFlagVisionLost, kFlagLost, kFlagStuck | kFlagSlip, kFlagSlip | kFlagLost};
    for (const std::uint32_t f : flags) {
      Case c;
      c.odom = zero_odom();
      c.odom.valid = true;
      c.odom.x = 0.5;
      c.odom.flags = f;
      c.odom.used = kMeasNoMotion;
      c.odom.driven = (f & kFlagStuck) != 0;
      c.stamp = {1796000000000000000ULL, false, 7, 1796000000000000000ULL - 66000000ULL, "room-1", 3, FrameOrigin(), false};
      c.map_id = "room-1";
      out.push_back(c);
    }
  }
  Lcg r{12345};
  for (int i = 0; i < 300; ++i) {  // random frames
    Case c;
    c.odom = zero_odom();
    c.odom.valid = true;
    const double scale = std::pow(10.0, r.uniform(-4, 3));
    c.odom.x = r.uniform(-1, 1) * scale;
    c.odom.y = r.uniform(-1, 1) * scale;
    c.odom.heading = r.uniform(-3.1415926, 3.1415926);
    c.odom.v = r.uniform(-0.4, 0.4);
    c.odom.w = r.uniform(-2, 2);
    c.odom.gain_l = r.uniform(0.005, 0.2);
    c.odom.gain_r = r.uniform(0.005, 0.2);
    c.odom.deadband = (r.next() % 8 == 0) ? 0.0 : r.uniform(0, 1.3);
    for (int k = 0; k < 9; ++k) c.odom.pose_cov[k] = (r.next() % 5 == 0) ? 0.0 : r.uniform(-1, 1) * std::pow(10.0, r.uniform(-9, 0));
    c.odom.flags = static_cast<std::uint32_t>(r.next() & 15);
    c.odom.used = static_cast<std::uint32_t>(r.next() & 255);
    c.odom.driven = (r.next() & 1) != 0;
    c.stamp.source_time_ns = 1796000000000000000ULL + r.next() % 1000000000000ULL;
    c.stamp.synced = (r.next() & 1) != 0;
    c.stamp.seq = r.next() % 100000;
    c.stamp.stamp_ns = c.stamp.source_time_ns - r.next() % 200000000ULL;
    c.stamp.map_revision = (r.next() & 3) == 0 ? r.next() : 0;
    if ((r.next() & 3) == 0) c.map_id = "map-" + std::to_string(r.next() % 1000);
    out.push_back(c);
  }
  return out;
}

// ---- the checks ----

void test_sizes_and_allocation() {
  Case big = cases()[2];  // every flag and source, the longest map id, the largest numbers
  big.stamp.map_id = big.map_id.c_str();
  unsigned char buf[kMaxPoseBytes];
  const std::size_t before = g_allocations;
  const std::size_t n = encode_pose(big.odom, big.stamp, buf, sizeof buf);
  check(g_allocations == before, "encode_pose allocated", static_cast<double>(g_allocations - before), 0);
  check(n > 0 && n <= kMaxPoseBytes, "the largest message fits kMaxPoseBytes", static_cast<double>(n), static_cast<double>(kMaxPoseBytes));
  std::printf("pose message: largest %zu bytes of %zu\n", n, kMaxPoseBytes);

  // too small a buffer: 0, whatever the size, never a partial message
  for (std::size_t cap = 0; cap < n; ++cap) {
    unsigned char small[kMaxPoseBytes];
    if (encode_pose(big.odom, big.stamp, small, cap) != 0) {
      check(false, "a buffer one byte short of the message gave a message", static_cast<double>(cap), static_cast<double>(n));
      break;
    }
  }
  check(encode_pose(big.odom, big.stamp, buf, n) == n, "a buffer of exactly the message's size", 0, 0);
}

// A sub-message over 127 bytes gets a length of two bytes, and the body behind it is moved, not lost.
void test_long_submessage() {
  unsigned char buf[400];
  pb_out::Writer w(buf, sizeof buf);
  const std::size_t m = w.begin(3);
  for (int k = 0; k < 40; ++k) w.float_always(1, static_cast<float>(k + 1));  // 40 x 5 = 200 bytes
  w.end(m);
  check(!w.overflow(), "long sub-message overflowed", 0, 0);
  check(w.size() == 1 + 2 + 200, "long sub-message size", static_cast<double>(w.size()), 203);
  check(buf[0] == 0x1a && buf[1] == (200 | 0x80) && buf[2] == 1, "long sub-message length bytes", buf[1], 200 | 0x80);
  check(buf[3] == 0x0d, "long sub-message body starts after the length", buf[3], 0x0d);
  float last;
  std::memcpy(&last, buf + 3 + 199 - 3, 4);
  check(last == 40.0f, "long sub-message body intact", static_cast<double>(last), 40);
  // and one that does not fit once its length has grown
  unsigned char tight[203];
  pb_out::Writer v(tight, 202);
  const std::size_t mm = v.begin(3);
  for (int k = 0; k < 40; ++k) v.float_always(1, 1.0f);
  v.end(mm);
  check(v.overflow() && v.size() == 0, "an over-long sub-message in a tight buffer is refused", 0, 0);
}

// What the publisher put, as the test reads it back with the decoder's own Reader.
struct Put {
  int count = 0;
  std::uint64_t source_time = 0, seq = 0, stamp = 0;
  float x = 0;
  float cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};  // the covariance as published (map frame)
  bool ok = true;
};

Put read_put(const unsigned char* d, std::size_t n) {
  Put p;
  p.count = 1;
  pb_detail::Reader top{d, d + n};
  std::uint32_t f = 0, w = 0;
  while (top.p < top.end) {
    if (!top.tag(&f, &w)) break;
    if (f == 1 && w == 2) {
      const unsigned char* h = nullptr;
      std::size_t hn = 0;
      top.bytes(&h, &hn);
      pb_detail::Reader r{h, h + hn};
      std::uint32_t g = 0, gw = 0;
      while (r.p < r.end && r.tag(&g, &gw)) {
        std::uint64_t v = 0;
        if (gw == 0 && r.varint(&v)) {
          if (g == 1) p.source_time = v;
          if (g == 3) p.seq = v;
        } else if (!r.skip(gw)) {
          break;
        }
      }
    } else if (f == 4 && w == 0) {
      top.varint(&p.stamp);
    } else if (f == 6 && w == 2) {
      const unsigned char* h = nullptr;
      std::size_t hn = 0;
      top.bytes(&h, &hn);
      pb_detail::Reader r{h, h + hn};
      std::uint32_t g = 0, gw = 0;
      while (r.p < r.end && r.tag(&g, &gw)) {
        if (g == 1 && gw == 5) r.fixed32(&p.x);
        else if (!r.skip(gw)) break;
      }
    } else if (f == pose_wire::kPoseCovariance && w == 2) {  // packed floats
      const unsigned char* h = nullptr;
      std::size_t hn = 0;
      top.bytes(&h, &hn);
      pb_detail::Reader r{h, h + hn};
      for (int k = 0; k < 9 && r.p < r.end; ++k) r.fixed32(&p.cov[k]);
    } else if (!top.skip(w)) {
      break;
    }
  }
  return p;
}

void test_publisher() {
  PosePublisher pub("");
  std::vector<FrameResult> queue;
  std::size_t next = 0;
  const auto pop = [&](FrameResult* r) {
    if (next >= queue.size()) return false;
    *r = queue[next++];
    return true;
  };
  std::vector<Put> puts;
  bool accept = true;
  const auto put = [&](const unsigned char* d, std::size_t n) {
    puts.push_back(read_put(d, n));
    return accept;
  };
  const auto result = [](double x, bool valid, std::int64_t t_ns) {
    FrameResult r;
    r.t_ns = t_ns;
    r.odom.valid = valid;
    r.odom.t_ns = t_ns;
    r.odom.x = x;
    return r;
  };
  puts.reserve(8);  // the test's own allocation, before the count

  check(!pub.drain(pop, put, true), "an empty queue publishes nothing", 0, 0);

  // three results waiting (one invalid): the newest valid one is published, the older valid one is skipped
  const std::int64_t frame_t = boot_ns() - 100000000;  // 100 ms ago
  queue = {result(1.0, true, frame_t - 66000000), result(9.0, false, frame_t - 33000000), result(2.0, true, frame_t)};
  next = 0;
  const std::size_t before = g_allocations;
  const bool sent = pub.drain(pop, put, true);
  check(g_allocations == before, "the publisher's drain allocated", static_cast<double>(g_allocations - before), 0);
  check(sent && puts.size() == 1, "one pose published", static_cast<double>(puts.size()), 1);
  if (!puts.empty()) {
    check(puts[0].x == 2.0f, "the newest result is the one published", puts[0].x, 2.0);
    check(puts[0].seq == 1, "the first message is numbered 1", static_cast<double>(puts[0].seq), 1);
    const double age_ms = static_cast<double>(puts[0].source_time - puts[0].stamp) / 1e6;
    check(age_ms > 100.0 && age_ms < 110.0, "stamp_ns is the frame's time on the UTC clock, the Header's time later", age_ms, 100.0);
  }
  check(pub.stats().skipped == 1 && pub.stats().invalid == 1, "one skipped, one invalid", static_cast<double>(pub.stats().skipped), 1);

  // a refused put counts, and the next message carries the next number
  queue = {result(3.0, true, boot_ns())};
  next = 0;
  accept = false;
  check(!pub.drain(pop, put, false), "a refused put is not a publication", 0, 0);
  accept = true;
  queue = {result(4.0, true, boot_ns())};
  next = 0;
  check(pub.drain(pop, put, false), "published after a refusal", 0, 0);
  check(puts.size() == 3 && puts[2].seq == 3, "numbers go up by one for each message made", puts.size() == 3 ? static_cast<double>(puts[2].seq) : -1, 3);
  check(pub.stats().published == 2 && pub.stats().put_failures == 1, "published 2, one put failure", static_cast<double>(pub.stats().published), 2);
  std::printf("pose publisher: encode mean %.2f us (max %.2f), put (a no-op here) mean %.2f us\n",
              static_cast<double>(pub.stats().encode_ns_sum) / 3 / 1e3, static_cast<double>(pub.stats().encode_ns_max) / 1e3,
              static_cast<double>(pub.stats().put_ns_sum) / 3 / 1e3);
}

// A run that goes on with a saved map: map_pose is the filter's pose carried by the origin, odom_pose is not, the covariance is
// rotated with the pose, and the flag says nothing has checked the claim.
void test_origin() {
  FrameOrigin o;
  o.on = true;
  o.x = 2.0;
  o.y = -1.0;
  o.heading = 3.14159265358979323846 / 2;  // the filter's x axis is the map's y axis
  double x = 1.0, y = 0.0, h = 0.25;
  double cov[9] = {0.04, 0, 0, 0, 0.01, 0, 0, 0, 0.002};
  o.apply(&x, &y, &h, cov);
  check(std::fabs(x - 2.0) < 1e-9 && std::fabs(y - 0.0) < 1e-9 && std::fabs(h - (0.25 + 3.14159265358979323846 / 2)) < 1e-9, "a pose is carried by the origin", x, 2.0);
  check(std::fabs(cov[0] - 0.01) < 1e-12 && std::fabs(cov[4] - 0.04) < 1e-12 && std::fabs(cov[8] - 0.002) < 1e-12, "and its covariance is rotated", cov[0], 0.01);
  double h2 = 3.0, x2 = 0, y2 = 0;
  o.apply(&x2, &y2, &h2, nullptr);
  check(h2 > -3.15 && h2 <= 3.1416, "a heading stays in (-pi, pi]", h2, 0);
  FrameOrigin off;
  double a = 5, b = 6, c = 7;
  off.apply(&a, &b, &c, nullptr);
  check(a == 5 && b == 6 && c == 7, "no origin, no change");

  Case k = cases()[1];
  unsigned char plain[kMaxPoseBytes], carried[kMaxPoseBytes];
  PoseStamp st = k.stamp;
  const std::size_t n0 = encode_pose(k.odom, st, plain, sizeof plain);
  st.origin = o;
  st.unverified = true;
  const std::size_t n1 = encode_pose(k.odom, st, carried, sizeof carried);
  const std::string s1(reinterpret_cast<const char*>(carried), n1), s0(reinterpret_cast<const char*>(plain), n0);
  check(n1 > n0 && s1.find("MAP_UNVERIFIED") != std::string::npos && s0.find("MAP_UNVERIFIED") == std::string::npos, "the flag is there only with --continue-map");
  check(n1 <= kMaxPoseBytes, "it fits the buffer");
}

// A start that carries an sd (rover-bot#164: a join's carried pose, here sd 0.22 m and 2.9 deg at heading 80 deg in the joined map) publishes it:
// the start places the rover (start_rule.hpp place_start), the frame is exact and goes to the bus thread through the SharedFrame, and the sd is
// the filter's start covariance (OdomConfig::start_sd_*). Before, the sd was in the FrameOrigin, the SharedFrame did not carry it, and the pose
// went out with the filter's own sd alone (0.005 to 0.02 m on the twin, 2026-12-21).
void test_carried_start_sd_is_published() {
  StartWord w;
  w.carried = true;
  w.x = 0.72;
  w.y = 0.50;
  w.heading = 80.0 * 3.14159265358979323846 / 180.0;
  w.sd_m = 0.22;
  w.sd_rad = 2.9 * 3.14159265358979323846 / 180.0;
  const StartPlace sp = place_start(w, LastPose{true, 3.0, -1.0, 0.4, 0.5, 0.2}, StartPlan());
  check(sp.x == w.x && sp.y == w.y && sp.heading == w.heading && sp.sd_pos_m == w.sd_m && sp.sd_heading_rad == w.sd_rad, "the join's pose and sd, not the saved one");
  FrameOrigin o;
  o.on = true;
  o.x = sp.x;
  o.y = sp.y;
  o.heading = sp.heading;
  OdomConfig c;
  c.start_sd_pos_m = sp.sd_pos_m;
  c.start_sd_heading_rad = sp.sd_heading_rad;
  OdometryFilter f(c);
  OdomIn in;
  in.t_ns = boot_ns();
  FrameResult r;
  r.t_ns = in.t_ns;
  f.step(in, &r.odom);
  SharedFrame shared;
  shared.store(o, 0);
  PosePublisher pub("join-map");
  pub.set_origin(o, false);
  pub.set_shared_frame(&shared);
  bool have = true;
  const auto pop = [&](FrameResult* out) {
    if (!have) return false;
    *out = r;
    have = false;
    return true;
  };
  Put got;
  const auto put = [&](const unsigned char* d, std::size_t n) {
    got = read_put(d, n);
    return true;
  };
  check(pub.drain(pop, put, true) && got.count == 1, "the pose is published");
  const double sx = std::sqrt(static_cast<double>(got.cov[0])), sy = std::sqrt(static_cast<double>(got.cov[4])), sh = std::sqrt(static_cast<double>(got.cov[8]));
  std::printf("carried start: published sd x %.4f y %.4f m, heading %.2f deg (carried 0.22 m, 2.9 deg)\n", sx, sy, sh * 180.0 / 3.14159265358979323846);
  check(std::fabs(sx - 0.22) < 1e-4 && std::fabs(sy - 0.22) < 1e-4, "the published position sd is the carried one", sx, 0.22);
  check(std::fabs(sh - w.sd_rad) < 1e-4, "and the heading's", sh, w.sd_rad);
  double mx = 0, my = 0, mh = 0, cov[9] = {0.04, 0, 0, 0, 0.04, 0, 0, 0, 0.01};
  o.apply(&mx, &my, &mh, cov);
  check(std::fabs(cov[0] - 0.04) < 1e-12 && std::fabs(cov[4] - 0.04) < 1e-12 && std::fabs(cov[8] - 0.01) < 1e-12, "the frame adds nothing of its own (no sd counted twice)");
}

// The tilt watch's flag (tilt_watch.hpp): a TILTED body is a flag of the pose, the state stays TRACKING (the pose is fine), and a pose with every flag fits.
void test_tilted_flag() {
  Case k = cases()[1];
  unsigned char plain[kMaxPoseBytes], tilted[kMaxPoseBytes], all[kMaxPoseBytes];
  k.odom.flags = 0;
  const std::size_t n0 = encode_pose(k.odom, k.stamp, plain, sizeof plain);
  k.odom.flags = kFlagTilted;
  const std::size_t n1 = encode_pose(k.odom, k.stamp, tilted, sizeof tilted);
  const std::string s0(reinterpret_cast<const char*>(plain), n0), s1(reinterpret_cast<const char*>(tilted), n1);
  check(s1.find("TILTED") != std::string::npos && s0.find("TILTED") == std::string::npos, "TILTED is in the flags only when the body is");
  check(pose_state_of(kFlagTilted) == pose_wire::kStateTracking, "a tilted body alone leaves the state TRACKING");
  check(pose_state_of(kFlagTilted | kFlagStuck) == pose_wire::kStateStuck, "and does not hide STUCK");
  k.odom.flags = kFlagStuck | kFlagSlip | kFlagVisionLost | kFlagLost | kFlagUncertain | kFlagTilted;
  k.stamp.unverified = true;
  k.stamp.corrected = true;
  const std::size_t n2 = encode_pose(k.odom, k.stamp, all, sizeof all);
  check(n2 > 0 && n2 <= kMaxPoseBytes, "with every flag it still fits", static_cast<double>(n2), static_cast<double>(kMaxPoseBytes));
}

// Time per encode, for the record (the Pi's number is measured by roverslam itself on the Pi).
void time_encode() {
  const Case c = cases()[1];
  unsigned char buf[kMaxPoseBytes];
  const int n = 200000;
  const std::int64_t t0 = boot_ns();
  std::size_t sink = 0;
  for (int i = 0; i < n; ++i) {
    PoseStamp st = c.stamp;
    st.seq = static_cast<std::uint64_t>(i);
    sink += encode_pose(c.odom, st, buf, sizeof buf);
  }
  const double us = static_cast<double>(boot_ns() - t0) / 1e3 / n;
  std::printf("encode_pose: %.3f us each over %d (%zu bytes each)\n", us, n, sink / static_cast<std::size_t>(n));
}

}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::strcmp(argv[1], "--emit") == 0) {
    for (const Case& c : cases()) emit(c);
    return 0;
  }
  if (argc != 1) {
    std::fputs("usage: test_pose_encode [--emit]\n", stderr);
    return 2;
  }
  test_sizes_and_allocation();
  test_long_submessage();
  test_publisher();
  test_origin();
  test_carried_start_sd_is_published();
  test_tilted_flag();
  time_encode();
  if (failures != 0) {
    std::fprintf(stderr, "test_pose_encode: %d failure(s)\n", failures);
    return 1;
  }
  std::puts("test_pose_encode: ok");
  return 0;
}
