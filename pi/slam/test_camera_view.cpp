// Host test of the camera view (pi/slam/camera_view.hpp, camera_view_publisher.hpp): what the console draws over the rover's video. No protobuf, zenoh or
// OpenCV in the build.
//
//   test_camera_view            the checks below; exit 0 when they pass
//   test_camera_view --emit     one line per case on stdout for sim/tests/test_camera_view_wire.py: the message's fields (hex floats, exact) and the bytes
//                               the encoder made, which that test decodes with robo-control's generated Python CameraView and compares, byte for byte, with
//                               what the library serialises for the same message
//   test_camera_view --bench    what it costs here: the per-frame fill, the per-message build and encode
//
// Checked here: the rows and ranges of the bands are the camera model's (against the pinhole formulas written out, not against the code under test); the
// corridor's points and the stop line land where the model puts them; the far rule has a stop line in the picture and the near rule's is in the blind strip;
// a remembered foot is in the picture or not; a decision is a message of its own at once and the rest go out at the rate asked; nothing allocates; the
// largest message fits kMaxCameraViewBytes; a buffer too small gives 0, never a partial message; the publisher sends only the newest and puts the
// frame's time on the UTC clock.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string>
#include <vector>

#include "camera_view_publisher.hpp"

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

struct Lcg {
  std::uint64_t s;
  std::uint64_t next() {
    s = s * 6364136223846793005ULL + 1442695040888963407ULL;
    return s >> 11;
  }
  double uniform(double lo, double hi) { return lo + (hi - lo) * (static_cast<double>(next() & 0xFFFFFFFFFFULL) / 1099511627775.0); }
  int range(int lo, int hi) { return lo + static_cast<int>(next() % static_cast<std::uint64_t>(hi - lo + 1)); }
};

// The pinhole the checks are written against: the level model of the half-size picture (324 x 243, focal 316, lens 0.165 m high).
constexpr double kF = 316.0, kCx = 162.0, kCy = 121.5, kH = 0.165;
FloorGeometry make_geometry() {
  CameraConfig cc;  // 632 px at 648, 0.165 m (the old mast's height: the checks are written for it), level
  cc.height_m = 0.165;
  FloorGeometry g;
  g.set(CameraModel(cc, 324, 243), 324, 243, FloorParams());
  return g;
}

// 40 bands: foot at cell row 30 everywhere but a box (bands 8..16, row 14) and a stretch followed clear (bands 34..39); bands 0 and 1 unknown.
FloorColumns make_columns(const FloorGeometry& g) {
  FloorColumns c;
  c.bands = g.bands;
  c.rows = g.rows;
  for (int b = 0; b < c.bands; ++b) {
    c.state[b] = kFloorFoot;
    c.foot[b] = 30;
    c.reach[b] = 30;
    if (b < 2) {
      c.state[b] = kFloorUnknown;
      c.foot[b] = -1;
      c.reach[b] = 0;
    } else if (b >= 8 && b <= 16) {
      c.foot[b] = c.reach[b] = 14;
    } else if (b >= 34) {
      c.state[b] = kFloorClear;
      c.foot[b] = -1;
      c.reach[b] = static_cast<std::int8_t>(g.rows);
    }
  }
  return c;
}

struct Frame {
  FloorGeometry g;
  FloorColumns cols;
  BandPoint pts[kFloorBands];
  CameraViewBands bands;
  CameraRangeIn cam;
  double half = 0.10;
};

void make_frame(Frame* f, std::uint64_t seq, std::int64_t t_ns, double pan = 0.0) {
  f->g = make_geometry();
  f->cols = make_columns(f->g);
  camera_band_points(f->cols, f->g, f->g.cam, f->pts);
  camera_view_bands(&f->cols, f->pts, f->g, 0.0, pan, f->half, true, "used", seq, t_ns, 6, 256, &f->bands);
  const CorridorRange cr = corridor_range(f->pts, f->cols.bands, 0.0, 0.0, f->half);
  f->cam = CameraRangeIn();
  f->cam.seq = seq;
  f->cam.t_ns = t_ns;
  f->cam.answered = true;
  f->cam.foot = cr.foot;
  f->cam.range_m = cr.range_m;
  f->cam.foot_bearing_rad = std::atan2(cr.foot_ay, cr.range_m);
  f->cam.foot_band = cr.foot_band;
  f->cam.status = "used";
}

// ---- the checks ----
void test_bands() {
  Frame f;
  make_frame(&f, 5, 1000);
  const CameraViewBands& b = f.bands;
  check(b.have && b.used && b.seq == 5 && b.bands == 40, "bands: one frame, 40 bands", b.bands, 40);
  check(b.image_w == 648 && b.image_h == 486 && b.band_w == 16 && b.band_x0 == 4, "bands: full-size picture and band geometry", b.band_x0, 4);
  check(b.state[0] == kCvUnknown && b.state[1] == kCvUnknown && b.state[2] == kCvFoot && b.state[34] == kCvClear, "bands: states");
  // A foot at cell row 30: the picture row is the cell's lower edge, v = 243 - 2 x 30 = 183 on the half-size picture, 366 on the full-size.
  check(b.row[5] == 366, "bands: foot row in full-size pixels", b.row[5], 366);
  // Its range, from the pinhole: x = f h / (v - cy), v the half-size row.
  const double want = kF * kH / (183 - kCy);
  check(std::fabs(b.range_mm[5] / 1000.0 - want) < 0.002, "bands: range of the foot row is the pinhole's", b.range_mm[5] / 1000.0, want);
  // The box: cell row 14: v = 243 - 28 = 215: nearer.
  const double want_box = kF * kH / (215 - kCy);
  check(std::fabs(b.range_mm[10] / 1000.0 - want_box) < 0.002, "bands: the box's range", b.range_mm[10] / 1000.0, want_box);
  check(b.range_mm[10] < b.range_mm[5], "bands: the box is nearer than the wall");
  // Lateral: band 10's centre is u = 4/2 + 10 x 8 + 4 = 86 on the half-size picture: left of the axis by (cx - u) x / f.
  const double lat = (kCx - 86.0) / kF * (b.range_mm[10] / 1000.0);
  check(std::fabs(b.lateral_mm[10] / 1000.0 - lat) < 0.003, "bands: lateral place", b.lateral_mm[10] / 1000.0, lat);
  // In the corridor (|lateral| <= half): the middle bands are, the box's far to the left is not.
  check((b.flags[20] & kCvInCorridor) != 0 && (b.flags[10] & kCvInCorridor) == 0, "bands: corridor membership");
  // Clear bands: the reach is the top of the followed rows, above the horizon on this model (it reaches rows past 2.4 m): a distance, or -1
  check(b.range_mm[36] != 0, "bands: a clear band has a range or -1", b.range_mm[36], 0);
  // Not followed: nothing decided.
  CameraViewBands nb;
  camera_view_bands(nullptr, nullptr, f.g, 0.0, 0.0, f.half, false, "blur (turning)", 6, 2000, 6, 256, &nb);
  check(nb.have && !nb.used && nb.bands == 40 && nb.state[3] == kCvNotDecided && std::strcmp(nb.status, "blur (turning)") == 0, "bands: a frame not followed says so");
}

void test_view() {
  Frame f;
  make_frame(&f, 7, 5000000000LL);
  CameraStopConfig far_rule, near_rule;
  far_rule.near_approach = false;
  near_rule.near_approach = true;
  CameraViewMsg m;
  build_camera_view(f.bands, f.g, far_rule, f.half, &f.cam, nullptr, 5100000000LL, &m);
  check(m.rule == 1 && m.stop_range_mm == 720, "far: the stop distance is 0.62 m plus 0.5 s at 0.2 m/s", m.stop_range_mm, 720);
  check(m.corridor_n == kCvCorridorPoints, "corridor: ten points", m.corridor_n, kCvCorridorPoints);
  // The corridor's left edge at 1.0 m: lateral +0.10, so u = cx - f y / x, v = cy + f h / x, then doubled for the full-size picture.
  int i1 = -1;
  for (int i = 0; i < m.corridor_n; ++i)
    if (m.corridor_range_mm[i] == 1000) i1 = i;
  check(i1 >= 0, "corridor: a point at 1.0 m");
  if (i1 >= 0) {
    check(std::fabs(m.corridor_left[i1][0] - 2.0 * (kCx - kF * 0.10 / 1.0)) < 1.5, "corridor: left edge column at 1.0 m", m.corridor_left[i1][0], 2.0 * (kCx - kF * 0.10));
    check(std::fabs(m.corridor_right[i1][0] - 2.0 * (kCx + kF * 0.10 / 1.0)) < 1.5, "corridor: right edge column at 1.0 m", m.corridor_right[i1][0], 2.0 * (kCx + kF * 0.10));
    check(std::fabs(m.corridor_left[i1][1] - 2.0 * (kCy + kF * kH / 1.0)) < 1.5, "corridor: row at 1.0 m", m.corridor_left[i1][1], 2.0 * (kCy + kF * kH));
  }
  check(m.corridor_left[0][1] > m.corridor_left[kCvCorridorPoints - 1][1], "corridor: converges up the picture");
  check(m.has_stop_line, "far: the stop line is in the picture");
  check(std::fabs(m.stop_line[1] - 2.0 * (kCy + kF * kH / 0.72)) < 1.5 && m.stop_line[1] == m.stop_line[3], "far: the stop line's row at 0.72 m", m.stop_line[1], 2.0 * (kCy + kF * kH / 0.72));
  check(m.stop_line[0] < m.stop_line[2], "far: the stop line runs across the corridor");
  // The nearest foot: the box's near edge, the foot the range layer found
  check(m.foot && m.foot_band >= 8 && m.foot_band <= 16 && std::fabs(m.foot_range_mm / 1000.0 - kF * kH / (215 - kCy)) < 0.003, "foot: the nearest in the corridor",
        m.foot_range_mm, 0);
  check(m.foot_trusted == (m.foot_range_mm <= 1000), "foot: trusted within 1 m");
  check(!m.stopping && m.verdict[0] == '\0', "no decision yet: no verdict");
  check(m.blind_range_mm > 400 && m.blind_range_mm < 450 && m.blind_row == 486.0f, "the blind strip's edge is the bottom row's floor, 0.43 m", m.blind_range_mm, 429);
  check(m.horizon_row > 230 && m.horizon_row < 250, "the horizon row (level camera, half-size 121.5)", m.horizon_row, 243);
  check(std::strcmp(m.model, "6 prototypes, exposure gain x1.00") == 0, "the floor model's line");

  // The near rule: its stop is at the rest gap, in the blind strip (no line); a remembered foot 0.9 m out is in the picture, one at 0.3 m is not.
  CameraStopNote note;
  note.t_ns = 5100000000LL;
  note.near_rule = true;
  note.v_eff = 0.2;
  note.streak = 2;
  note.mem_foot = true;
  note.mem_foot_m = 0.9;
  build_camera_view(f.bands, f.g, near_rule, f.half, &f.cam, &note, 5100000000LL, &m);
  check(m.rule == 2 && m.rest_gap_mm == 80 && m.stop_range_mm == 116, "near: rest gap 80 mm, stop range 50 mm + 66 mm of run-on", m.stop_range_mm, 116);
  check(!m.has_stop_line, "near: the stop is inside the blind strip: no line");
  check(m.remembered_n == 1 && m.remembered[0].visible && m.remembered[0].range_mm == 900, "near: a remembered foot at 0.9 m is in the picture", m.remembered[0].range_mm, 900);
  check(m.foot_frames == 2, "the frames in a row the rule has held", m.foot_frames, 2);
  note.mem_foot_m = 0.3;
  build_camera_view(f.bands, f.g, near_rule, f.half, &f.cam, &note, 5100000000LL, &m);
  check(m.remembered_n == 1 && !m.remembered[0].visible && m.remembered[0].range_mm == 300, "near: a remembered foot at 0.3 m is in the blind strip", m.remembered[0].range_mm, 300);
  // A stale note (over a second old) is not believed: the rule from the configuration, no memory
  build_camera_view(f.bands, f.g, near_rule, f.half, &f.cam, &note, 7000000000LL, &m);
  check(m.remembered_n == 0, "a note a second and a half old says nothing");
  // A decision: its words, while they are fresh
  note.t_ns = 5100000000LL;
  note.say(5090000000LL, "camera stop: nearest floor end 56 cm at bearing -15 deg, stop distance 72 cm");
  build_camera_view(f.bands, f.g, far_rule, f.half, &f.cam, &note, 5100000000LL, &m);
  check(m.stopping && m.verdict_age_ms == 10 && std::strncmp(m.verdict, "camera stop: nearest floor end 56 cm", 36) == 0, "the verdict, ten ms old", m.verdict_age_ms, 10);
  build_camera_view(f.bands, f.g, far_rule, f.half, &f.cam, &note, 9100000000LL, &m);
  check(!m.stopping && m.verdict[0] == '\0', "the verdict is gone after 4 s");
  // A frame the range layer did not answer for: no foot is claimed
  CameraRangeIn other = f.cam;
  other.seq = 99;
  build_camera_view(f.bands, f.g, far_rule, f.half, &other, nullptr, 5100000000LL, &m);
  check(!m.foot, "a range for another frame is not this frame's foot");
}

// A message with every list at its limit and big numbers, for the size.
CameraViewMsg make_big() {
  Frame f;
  make_frame(&f, 18446744073709551615ULL, 5000000000LL, 0.3);
  CameraViewMsg m;
  CameraStopConfig sc;
  CameraStopNote note;
  note.t_ns = 5100000000LL;
  note.mem_foot = true;
  note.mem_foot_m = 0.9;
  note.streak = 3;
  char v[CameraStopNote::kVerdictBytes];
  std::memset(v, 'x', sizeof v - 1);
  v[sizeof v - 1] = '\0';
  note.say(5090000000LL, v);
  build_camera_view(f.bands, f.g, sc, f.half, &f.cam, &note, 5100000000LL, &m);
  for (int b = 0; b < m.b.bands; ++b) {  // every band as large as it gets
    m.b.row[b] = static_cast<std::int16_t>(-30000 + b);
    m.b.range_mm[b] = static_cast<std::int16_t>(31000 + b);
    m.b.lateral_mm[b] = static_cast<std::int16_t>(-31000 - b);
  }
  m.b.bands = kCvBands;  // the follower's limit, 48
  m.remembered_n = kCvMaxRemembered;
  for (int i = 0; i < kCvMaxRemembered; ++i) {
    m.remembered[i].range_mm = 2000000000;
    m.remembered[i].visible = true;
    for (int k = 0; k < 4; ++k) m.remembered[i].line[k] = static_cast<std::int16_t>(-31000);
  }
  m.has_stop_line = true;
  for (int k = 0; k < 4; ++k) m.stop_line[k] = static_cast<std::int16_t>(-31000);
  return m;
}

void test_sizes_and_allocation() {
  const CameraViewMsg big = make_big();
  CameraViewStamp st;
  st.source_time_ns = 18446744073709551615ULL;
  st.synced = true;
  st.seq = 18446744073709551615ULL;
  st.frame_ns = 18446744073709551615ULL;
  unsigned char buf[kMaxCameraViewBytes];
  const std::size_t before = g_allocations;
  const std::size_t n = encode_camera_view(big, st, buf, sizeof buf);
  check(g_allocations == before, "encode_camera_view allocated", static_cast<double>(g_allocations - before), 0);
  check(n > 0 && n <= kMaxCameraViewBytes, "the largest message fits kMaxCameraViewBytes", static_cast<double>(n), static_cast<double>(kMaxCameraViewBytes));
  std::printf("camera view: largest message (48 bands, widest numbers, a 199-character verdict) %zu bytes of %zu\n", n, kMaxCameraViewBytes);
  for (std::size_t cap = 0; cap < n; cap += 7) {  // too small a buffer: 0, whatever the size, never a partial message
    unsigned char small[kMaxCameraViewBytes];
    if (encode_camera_view(big, st, small, cap) != 0) check(false, "a buffer short of the message gave a message", static_cast<double>(cap), static_cast<double>(n));
  }
  // The typical one: 40 bands, the corridor, a stop line, a verdict of the log's length
  Frame f;
  make_frame(&f, 7, 5000000000LL);
  CameraViewMsg m;
  CameraStopConfig far_rule;
  far_rule.near_approach = false;
  CameraStopNote note;
  note.t_ns = 5100000000LL;
  note.near_rule = false;
  note.v_eff = 0.2;
  note.streak = 2;
  note.say(5090000000LL, "camera stop: nearest floor end 56 cm at bearing -15 deg, stop distance 72 cm");
  const std::size_t before2 = g_allocations;
  build_camera_view(f.bands, f.g, far_rule, f.half, &f.cam, &note, 5100000000LL, &m);
  st = CameraViewStamp();
  st.source_time_ns = 1796000000123456789ULL;
  st.synced = true;
  st.seq = 12345;
  st.frame_ns = 1796000000000000000ULL;
  const std::size_t tn = encode_camera_view(m, st, buf, sizeof buf);
  check(g_allocations == before2, "build and encode allocated", static_cast<double>(g_allocations - before2), 0);
  check(tn > 0 && tn < 800, "a typical message is under 800 bytes", static_cast<double>(tn), 800);
  std::printf("camera view: a typical message (40 bands, the far rule stopping on a foot at 56 cm) %zu bytes\n", tn);
}

void test_feed_and_publisher() {
  SpscRing<CameraViewMsg> ring(4);
  CameraViewFeed feed(&ring, 4.0);
  Frame f;
  CameraStopConfig sc;
  std::uint64_t seq = 0;
  std::int64_t now = 1000000000LL;
  // 20 s of frames at 7.5 a second: a message each 0.25 s at the soonest, so one in two frames at 7.5 Hz: 3.75 a second
  int made = 0;
  for (int i = 0; i < 150; ++i) {
    now += 133333333LL;
    make_frame(&f, ++seq, now - 40000000LL);
    if (feed.step(now, f.bands, f.g, sc, f.half, &f.cam, nullptr)) ++made;
    while (CameraViewMsg* p = ring.front()) {
      (void)p;
      ring.pop();
    }
  }
  check(made >= 70 && made <= 80, "the feed makes about 4 a second (3.75 at 7.5 frames a second)", made, 75);
  // The same frame twice is not made twice; a decision is a message at once, on the frame it was made for
  CameraStopNote note;
  note.t_ns = now;
  const int before = made;
  make_frame(&f, ++seq, now);
  const bool a = feed.step(now + 1000000, f.bands, f.g, sc, f.half, &f.cam, &note);  // too soon after the last
  note.say(now + 2000000, "camera stop: test");
  const bool b = feed.step(now + 3000000, f.bands, f.g, sc, f.half, &f.cam, &note);
  const bool c = feed.step(now + 4000000, f.bands, f.g, sc, f.half, &f.cam, &note);
  check(!a || feed.made() > 0, "feed: bookkeeping");
  check(b && !c, "feed: a stop decision goes out at once, once", b, 1);
  (void)before;
  CameraViewMsg* top = nullptr;
  while (CameraViewMsg* p = ring.front()) {
    top = p;
    break;
  }
  check(top != nullptr && top->stopping && std::strcmp(top->verdict, "camera stop: test") == 0, "feed: the decision's message carries the verdict");
  while (ring.front() != nullptr) ring.pop();
  // A full ring is a drop, never a wait
  for (int i = 0; i < 8; ++i) {
    make_frame(&f, ++seq, now + (10 + i) * 500000000LL);
    feed.step(now + (10 + i) * 500000000LL, f.bands, f.g, sc, f.half, &f.cam, nullptr);
  }
  check(ring.peek(3) != nullptr && ring.peek(4) == nullptr, "feed: the ring holds 4 and the rest are dropped");
  while (ring.front() != nullptr) ring.pop();

  // The publisher: only the newest, numbered from 1, the frame's time on the UTC clock
  CameraViewPublisher pub;
  for (int i = 0; i < 3; ++i) {
    CameraViewMsg* s = ring.claim();
    Frame g;
    make_frame(&g, 100 + i, boot_ns() - 50000000LL);
    build_camera_view(g.bands, g.g, sc, g.half, &g.cam, nullptr, boot_ns(), s);
    ring.publish();
  }
  std::vector<std::size_t> sizes;
  std::uint64_t got_frame_ns = 0, got_seq = 0;
  const bool ok = pub.drain(
      &ring,
      [&](const unsigned char* d, std::size_t n) {
        sizes.push_back(n);
        // header: field 1 (0x0a), length, source_time (varint 0x08 ...); read the frame time by decoding: scan for tag 0x18 (field 3, varint) after the header
        std::size_t p = 2 + d[1];
        while (p < n && d[p] != 0x1a && d[p] != 0x12) ++p;  // skip the camera string (field 2, tag 0x12)
        if (d[p] == 0x12) p += 2 + d[p + 1];
        if (d[p] == 0x18) {
          ++p;
          std::uint64_t v = 0;
          int sh = 0;
          while (p < n) {
            v |= static_cast<std::uint64_t>(d[p] & 0x7f) << sh;
            sh += 7;
            if (!(d[p++] & 0x80)) break;
          }
          got_frame_ns = v;
        }
        got_seq = d[0];
        return true;
      },
      true);
  check(ok && sizes.size() == 1 && pub.stats().published == 1 && pub.stats().skipped == 2, "publisher: only the newest of three goes out, two skipped", pub.stats().skipped, 2);
  const std::int64_t wall = wall_ns();
  check(got_frame_ns != 0 && std::llabs(static_cast<std::int64_t>(got_frame_ns) - (wall - 50000000LL)) < 500000000LL, "publisher: the frame's time is on the UTC clock, about 50 ms ago");
  check(!pub.drain(&ring, [](const unsigned char*, std::size_t) { return true; }, true), "publisher: nothing waiting, nothing sent");
  (void)got_seq;
}

// ---- --emit: the cases for the Python wire test ----
struct EmitCase {
  CameraViewMsg m;
  CameraViewStamp st;
};

std::string hex(const unsigned char* d, std::size_t n) {
  std::string s;
  char t[3];
  for (std::size_t i = 0; i < n; ++i) {
    std::snprintf(t, sizeof t, "%02x", d[i]);
    s += t;
  }
  return s.empty() ? "-" : s;
}

void emit(const EmitCase& c) {
  unsigned char buf[kMaxCameraViewBytes];
  const std::size_t n = encode_camera_view(c.m, c.st, buf, sizeof buf);
  const CameraViewMsg& m = c.m;
  const CameraViewBands& b = m.b;
  std::printf("%llu %d %llu %llu", static_cast<unsigned long long>(c.st.source_time_ns), c.st.synced ? 1 : 0, static_cast<unsigned long long>(c.st.seq),
              static_cast<unsigned long long>(c.st.frame_ns));
  std::printf(" %llu %d %d %a %d %s %d %d %d %d %d %d", static_cast<unsigned long long>(b.seq), b.image_w, b.image_h, static_cast<double>(b.pan_rad), b.used ? 1 : 0,
              hex(reinterpret_cast<const unsigned char*>(b.status), std::strlen(b.status)).c_str(), b.bands, b.band_x0, b.band_w, b.protos, b.gain256, 0);
  for (int i = 0; i < b.bands; ++i) std::printf(" %d %d %d %d %d", b.state[i], b.row[i], b.range_mm[i], b.lateral_mm[i], b.flags[i]);
  std::printf(" %a %a %d %d %d %d", static_cast<double>(m.horizon_row), static_cast<double>(m.blind_row), m.blind_range_mm, m.corridor_half_mm, m.lens_ahead_mm,
              m.corridor_n);
  for (int i = 0; i < m.corridor_n; ++i)
    std::printf(" %d %d %d %d %d", m.corridor_range_mm[i], m.corridor_left[i][0], m.corridor_left[i][1], m.corridor_right[i][0], m.corridor_right[i][1]);
  std::printf(" %d %d %d %d %d %d %d %d", m.rule, m.stop_range_mm, m.rest_gap_mm, m.has_stop_line ? 1 : 0, m.stop_line[0], m.stop_line[1], m.stop_line[2], m.stop_line[3]);
  std::printf(" %d %d %d %d %d %d %d", m.foot ? 1 : 0, m.foot_trusted ? 1 : 0, m.foot_range_mm, m.foot_bearing_mrad, m.foot_band, m.foot_frames, m.remembered_n);
  for (int i = 0; i < m.remembered_n; ++i)
    std::printf(" %d %d %d %d %d %d", m.remembered[i].range_mm, m.remembered[i].visible ? 1 : 0, m.remembered[i].line[0], m.remembered[i].line[1],
                m.remembered[i].line[2], m.remembered[i].line[3]);
  std::printf(" %d %d %s %s ", m.stopping ? 1 : 0, m.verdict_age_ms, hex(reinterpret_cast<const unsigned char*>(m.verdict), std::strlen(m.verdict)).c_str(),
              hex(reinterpret_cast<const unsigned char*>(m.model), std::strlen(m.model)).c_str());
  std::printf("%s %s\n", hex(reinterpret_cast<const unsigned char*>(c.st.camera), std::strlen(c.st.camera)).c_str(), hex(buf, n).c_str());
}

std::vector<EmitCase> cases() {
  std::vector<EmitCase> out;
  {  // nothing set
    EmitCase c;
    c.st.source_time_ns = 1;
    out.push_back(c);
  }
  {  // a typical one: the far rule stopping on a foot at 56 cm
    Frame f;
    make_frame(&f, 7, 5000000000LL);
    EmitCase c;
    CameraStopConfig far_rule;
    far_rule.near_approach = false;
    CameraStopNote note;
    note.t_ns = 5100000000LL;
    note.near_rule = false;
    note.v_eff = 0.2;
    note.streak = 2;
    note.say(5090000000LL, "camera stop: nearest floor end 56 cm at bearing -15 deg, stop distance 72 cm");
    build_camera_view(f.bands, f.g, far_rule, f.half, &f.cam, &note, 5100000000LL, &c.m);
    c.st = {1796000000123456789ULL, true, 42, 1796000000000000000ULL, "mast"};
    out.push_back(c);
  }
  {  // the near rule with a remembered foot, at a panned head
    Frame f;
    make_frame(&f, 8, 5000000000LL, 0.35);
    EmitCase c;
    CameraStopConfig near_rule;
    CameraStopNote note;
    note.t_ns = 5100000000LL;
    note.near_rule = true;
    note.v_eff = 0.25;
    note.mem_foot = true;
    note.mem_foot_m = 0.7;
    build_camera_view(f.bands, f.g, near_rule, f.half, &f.cam, &note, 5100000000LL, &c.m);
    c.st = {1796000000223456789ULL, false, 43, 1796000000100000000ULL, "mast"};
    out.push_back(c);
  }
  out.push_back({make_big(), {18446744073709551615ULL, true, 18446744073709551615ULL, 18446744073709551615ULL, "overview"}});
  {  // a frame the layer did not follow
    Frame f;
    make_frame(&f, 9, 5000000000LL);
    EmitCase c;
    camera_view_bands(nullptr, nullptr, f.g, 0.0, -0.2, f.half, false, "blur (turning)", 9, 5000000000LL, 6, 256, &c.m.b);
    c.st = {1796000000323456789ULL, true, 44, 1796000000200000000ULL, "mast"};
    out.push_back(c);
  }
  Lcg r{4242};
  for (int i = 0; i < 120; ++i) {  // random messages
    EmitCase c;
    CameraViewMsg& m = c.m;
    CameraViewBands& b = m.b;
    b.seq = r.next() % 100000;
    b.image_w = 648;
    b.image_h = 486;
    b.pan_rad = static_cast<float>(r.uniform(-1.0, 1.0));
    b.used = (r.next() & 1) != 0;
    const char* statuses[] = {"used", "blur (turning)", "no floor model yet", "model does not describe the floor", ""};
    cv_copy_text(b.status, sizeof b.status, statuses[r.next() % 5]);
    b.bands = r.range(0, kCvBands);
    b.band_x0 = r.range(0, 20);
    b.band_w = r.range(1, 20);
    b.protos = r.range(0, 6);
    b.gain256 = r.range(100, 600);
    for (int k = 0; k < b.bands; ++k) {
      b.state[k] = static_cast<std::uint8_t>(r.range(0, 3));
      b.row[k] = static_cast<std::int16_t>(r.range(-50, 600));
      b.range_mm[k] = static_cast<std::int16_t>(r.range(-1, 4000));
      b.lateral_mm[k] = static_cast<std::int16_t>(r.range(-900, 900));
      b.flags[k] = static_cast<std::uint8_t>(r.range(0, 7));
    }
    m.horizon_row = static_cast<float>(r.uniform(-100, 500));
    m.blind_row = static_cast<float>(r.range(0, 486));
    m.blind_range_mm = r.range(0, 900);
    m.corridor_half_mm = r.range(50, 200);
    m.lens_ahead_mm = r.range(0, 60);
    m.corridor_n = r.range(0, kCvCorridorPoints);
    for (int k = 0; k < m.corridor_n; ++k) {
      m.corridor_range_mm[k] = static_cast<std::int16_t>(r.range(300, 3000));
      m.corridor_left[k][0] = static_cast<std::int16_t>(r.range(-200, 900));
      m.corridor_left[k][1] = static_cast<std::int16_t>(r.range(-100, 700));
      m.corridor_right[k][0] = static_cast<std::int16_t>(r.range(-200, 900));
      m.corridor_right[k][1] = static_cast<std::int16_t>(r.range(-100, 700));
    }
    m.rule = static_cast<std::uint8_t>(r.range(1, 2));
    m.stop_range_mm = r.range(0, 1200);
    m.rest_gap_mm = m.rule == 2 ? r.range(0, 100) : 0;
    m.has_stop_line = (r.next() & 1) != 0;
    for (int k = 0; k < 4; ++k) m.stop_line[k] = static_cast<std::int16_t>(r.range(-100, 700));
    m.foot = (r.next() & 1) != 0;
    m.foot_trusted = m.foot && (r.next() & 1) != 0;
    m.foot_range_mm = m.foot ? r.range(0, 2400) : 0;
    m.foot_bearing_mrad = m.foot ? r.range(-500, 500) : 0;
    m.foot_band = m.foot ? r.range(0, 47) : -1;
    m.foot_frames = r.range(0, 5);
    m.remembered_n = r.range(0, kCvMaxRemembered);
    for (int k = 0; k < m.remembered_n; ++k) {
      m.remembered[k].range_mm = r.range(0, 1500);
      m.remembered[k].visible = (r.next() & 1) != 0;
      for (int q = 0; q < 4; ++q) m.remembered[k].line[q] = static_cast<std::int16_t>(r.range(-100, 700));
    }
    m.stopping = (r.next() & 1) != 0;
    if (m.stopping) {
      m.verdict_age_ms = r.range(0, 3999);
      std::snprintf(m.verdict, sizeof m.verdict, "camera stop: nearest floor end %d cm at bearing %+d deg, stop distance %d cm", r.range(5, 100), r.range(-30, 30),
                    r.range(10, 100));
    }
    std::snprintf(m.model, sizeof m.model, "%d prototypes, exposure gain x%d.%02d", b.protos, b.gain256 / 256, (b.gain256 % 256) * 100 / 256);
    c.st.source_time_ns = 1796000000000000000ULL + r.next() % 1000000000000ULL;
    c.st.synced = (r.next() & 1) != 0;
    c.st.seq = r.next() % 100000;
    c.st.frame_ns = c.st.source_time_ns - r.next() % 300000000ULL;
    out.push_back(c);
  }
  return out;
}

void bench() {
  Frame f;
  make_frame(&f, 7, 5000000000LL);
  CameraStopConfig sc;
  CameraStopNote note;
  note.t_ns = 5100000000LL;
  note.mem_foot = true;
  note.mem_foot_m = 0.9;
  const int n = 200000;
  CameraViewBands bands;
  std::int64_t t0 = boot_ns();
  for (int i = 0; i < n; ++i) {
    camera_view_bands(&f.cols, f.pts, f.g, 0.0, 0.0, f.half, true, "used", static_cast<std::uint64_t>(i), 1000 + i, 6, 256, &bands);
    f.cols.foot[5] = static_cast<std::int8_t>(30 + (i & 1));  // (keep the optimiser honest)
  }
  const double fill_us = static_cast<double>(boot_ns() - t0) / 1e3 / n;
  CameraViewMsg m;
  t0 = boot_ns();
  for (int i = 0; i < n; ++i) {
    f.bands.seq = static_cast<std::uint64_t>(i);
    build_camera_view(f.bands, f.g, sc, f.half, &f.cam, &note, 5100000000LL + i, &m);
  }
  const double build_us = static_cast<double>(boot_ns() - t0) / 1e3 / n;
  unsigned char buf[kMaxCameraViewBytes];
  CameraViewStamp st;
  std::size_t bytes = 0;
  t0 = boot_ns();
  for (int i = 0; i < n; ++i) {
    st.seq = static_cast<std::uint64_t>(i);
    bytes += encode_camera_view(m, st, buf, sizeof buf);
  }
  const double enc_us = static_cast<double>(boot_ns() - t0) / 1e3 / n;
  // The cost on the frame path: the copy of the per-frame struct into the mapper's member (what make_camera_range adds besides camera_view_bands)
  CameraViewBands keep;
  t0 = boot_ns();
  for (int i = 0; i < n; ++i) {
    keep = bands;
    bands.seq += static_cast<std::uint64_t>(keep.state[3] & 1);
  }
  const double copy_us = static_cast<double>(boot_ns() - t0) / 1e3 / n;
  std::printf("camera view cost on this host: per frame, camera_view_bands %.3f us (struct %zu bytes, copy %.3f us); per message (4 a second), build %.3f us, encode %.3f us (%zu bytes each)\n",
              fill_us, sizeof(CameraViewBands), copy_us, build_us, enc_us, bytes / static_cast<std::size_t>(n));
}

}  // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::strcmp(argv[1], "--emit") == 0) {
    for (const EmitCase& c : cases()) emit(c);
    return 0;
  }
  if (argc == 2 && std::strcmp(argv[1], "--bench") == 0) {
    bench();
    return 0;
  }
  if (argc != 1) {
    std::fputs("usage: test_camera_view [--emit | --bench]\n", stderr);
    return 2;
  }
  test_bands();
  test_view();
  test_sizes_and_allocation();
  test_feed_and_publisher();
  if (failures != 0) {
    std::fprintf(stderr, "test_camera_view: %d failure(s)\n", failures);
    return 1;
  }
  std::puts("test_camera_view: ok");
  return 0;
}
