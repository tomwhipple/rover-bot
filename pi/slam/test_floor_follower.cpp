// The camera's floor: the follower's loops against their scalar references, what the follower decides on made-up scenes, the
// fusion's rules, and the same on frames of the committed real clip (pi/slam/testdata/real-straight).
//   * floor_features and floor_follow (the loops written to vectorise) give the reference's cells and columns exactly (the
//     arithmetic is integer), on noise, on a scene, and on real frames;
//   * a scene with a lighting gradient, noise, and a box standing on the floor: the bands over the box end at its foot, the
//     others are not stopped by the gradient;
//   * a band the model cannot describe, and a model-less follower, say "unknown", never "clear";
//   * the loops allocate nothing;
//   * the fusion: the camera never lowers a held sonar cell, free carves a weak one, a foot only adds.
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <string>
#include <vector>

#include "floor_feed.hpp"
#include "floor_layer.hpp"
#include "floor_replay.hpp"
#include "replay.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

#ifndef ROVERSLAM_TESTDATA_DIR
#error "ROVERSLAM_TESTDATA_DIR"
#endif

// Allocation count (this program only): the loops under test must not touch the heap.
static std::size_t g_allocs = 0;
void* operator new(std::size_t n) {
  ++g_allocs;
  void* p = std::malloc(n);
  if (p == nullptr) throw std::bad_alloc();
  return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.6g, want %.6g)\n", what, got, want);
    ++failures;
  }
}

constexpr int kW = 324, kH = 243;

struct Rng {
  std::uint32_t s;
  explicit Rng(std::uint32_t seed) : s(seed) {}
  int next(int n) {
    s = s * 1664525u + 1013904223u;
    return static_cast<int>((s >> 8) % static_cast<std::uint32_t>(n));
  }
};

bool same(const FloorFeatures& a, const FloorFeatures& b, const FloorGeometry& g) {
  for (int r = 0; r < g.rows; ++r)
    for (int c = 0; c < g.bands; ++c)
      if (a.y[r][c] != b.y[r][c] || a.cu[r][c] != b.cu[r][c] || a.cv[r][c] != b.cv[r][c] || a.t[r][c] != b.t[r][c]) return false;
  return a.grey_u == b.grey_u && a.grey_v == b.grey_v;
}

bool same(const FloorColumns& a, const FloorColumns& b) {
  if (a.bands != b.bands || a.n_foot != b.n_foot || a.n_clear != b.n_clear || a.n_unknown != b.n_unknown || a.near_match != b.near_match ||
      a.n_soft != b.n_soft)
    return false;
  for (int c = 0; c < a.bands; ++c)
    if (a.state[c] != b.state[c] || a.foot[c] != b.foot[c] || a.reach[c] != b.reach[c] || a.soft[c] != b.soft[c]) return false;
  return true;
}

// A floor of carpet-like noise with a slow lighting gradient (brighter away from the camera), and a box standing on it.
std::vector<unsigned char> scene(std::uint32_t seed, bool box) {
  std::vector<unsigned char> im(static_cast<std::size_t>(kW) * kH * 3);
  Rng rng(seed);
  for (int y = 0; y < kH; ++y)
    for (int x = 0; x < kW; ++x) {
      const int lift = (kH - y) / 4;  // 0 at the bottom, 60 at the top: a gradient the follower must follow
      int r = 110 + lift / 2 + rng.next(13) - 6, g = 100 + lift / 2 + rng.next(13) - 6, b = 80 + lift / 2 + rng.next(13) - 6;
      if (box && x >= 104 && x < 144 && y >= 150 && y < 200) {  // the box: another colour, its foot at row 200
        r = 50 + rng.next(9);
        g = 70 + rng.next(9);
        b = 160 + rng.next(9);
      }
      unsigned char* p = &im[(static_cast<std::size_t>(y) * kW + static_cast<std::size_t>(x)) * 3];
      p[0] = static_cast<unsigned char>(r);
      p[1] = static_cast<unsigned char>(g);
      p[2] = static_cast<unsigned char>(b);
    }
  return im;
}

class Grab : public FrameTap {
 public:
  void on_frame(std::int64_t, const unsigned char* jpeg, std::size_t n, const unsigned char*, int, int) override {
    if (seen++ % 40 == 5 && jpegs.size() < 6) jpegs.emplace_back(jpeg, jpeg + n);
  }
  int seen = 0;
  std::vector<std::vector<unsigned char>> jpegs;
};

void loops_and_scene() {
  CameraConfig cc;  // the lab's: 0.165 m, level
  const CameraModel cam(cc, kW, kH);
  FloorParams prm;
  FloorGeometry g;
  check(g.set(cam, kW, kH, prm), "the geometry fits a half-size image");
  {  // 2026-12-10, the hallway and the sunlit bedroom: the prototypes of 20261210-214519 (y 223, cu -28, cv -5, t 11) against what the bedroom's carpet read
    // under auto white balance: a shadowed patch (y 225, cu 0, cv -16: chroma 28 off) is the model's floor; chroma 40 off, a white wall of the same
    // brightness, and a sunlit patch four times as bright (y 930, the brightness no rule here accepts) are not.
    FloorProto q;
    q.y = 223;
    q.cu = -28;
    q.cv = -5;
    q.t = 11;
    q.w = 100;
    check(floor_in_proto(prm, q, 225, 0, -16, 19), "a shadowed patch with the chroma 28 off is in the model");
    check(!floor_in_proto(prm, q, 225, 12, -16, 19), "a patch with the chroma 40 off is not");
    check(!floor_in_proto(prm, q, 930, 0, -8, 19), "a sunlit patch four times as bright is not (brightness is not loosened)");
  }
  auto feat = std::make_unique<FloorFeatures>(), ref = std::make_unique<FloorFeatures>();
  auto fast = std::make_unique<FloorColumns>(), slow = std::make_unique<FloorColumns>();

  // Noise: the loops agree.
  for (std::uint32_t seed = 1; seed <= 3; ++seed) {
    std::vector<unsigned char> im(static_cast<std::size_t>(kW) * kH * 3);
    Rng rng(seed);
    for (auto& v : im) v = static_cast<unsigned char>(rng.next(256));
    floor_features(im.data(), g, feat.get());
    floor_features_reference(im.data(), g, ref.get());
    check(same(*feat, *ref, g), "features: the fast loop gives the reference's cells on noise");
  }

  // The scene with a box.
  const std::vector<unsigned char> im = scene(7, true);
  const std::size_t a0 = g_allocs;
  floor_features(im.data(), g, feat.get());
  const std::size_t a1 = g_allocs;
  floor_features_reference(im.data(), g, ref.get());
  check(same(*feat, *ref, g), "features: the fast loop gives the reference's cells on the scene");
  check(a1 == a0, "floor_features allocates nothing", static_cast<double>(a1 - a0), 0);

  FloorModel model;
  std::uint8_t mask[kFloorBands];
  for (int b = 0; b < g.bands; ++b) mask[b] = 1;
  // An empty model says nothing: every band unknown.
  floor_follow(*feat, model, prm, fast.get());
  check(fast->n_unknown == g.bands && fast->n_clear == 0 && fast->n_foot == 0, "no model: every band is unknown, none is free", fast->n_unknown, g.bands);
  // Learn the nearest rows of the bands left of the box (the floor just ahead), as a sonar certificate would.
  for (int b = 0; b < g.bands; ++b) mask[b] = (g.x0 + b * g.band_w + g.band_w <= 96) ? 1 : 0;
  check(model.learn(*feat, prm, mask, 0, prm.patch_rows, true) > 0, "the model learns from the floor just ahead");
  const std::size_t b0 = g_allocs;
  floor_follow(*feat, model, prm, fast.get());
  check(g_allocs == b0, "floor_follow allocates nothing", static_cast<double>(g_allocs - b0), 0);
  floor_follow_reference(*feat, model, prm, slow.get());
  check(same(*fast, *slow), "follow: the fast loop gives the reference's columns on the scene");

  // Over the box: a foot near its base (row 200 of 243: cell row 21 from the bottom). Elsewhere the gradient does not stop the floor.
  int over_box = 0, foot_ok = 0, other = 0, other_clear_or_far = 0;
  for (int b = 0; b < g.bands; ++b) {
    const int x0 = g.x0 + b * g.band_w, x1 = x0 + g.band_w;
    if (x0 >= 108 && x1 <= 140) {
      ++over_box;
      if (fast->state[b] == kFloorFoot && fast->foot[b] >= 19 && fast->foot[b] <= 23) ++foot_ok;
    } else if (x1 <= 96 || x0 >= 152) {
      ++other;
      if (fast->state[b] == kFloorClear || (fast->state[b] == kFloorFoot && fast->foot[b] >= 36)) ++other_clear_or_far;
    }
  }
  check(over_box >= 3 && foot_ok == over_box, "the bands over the box end at its foot", foot_ok, over_box);
  check(other >= 10 && other_clear_or_far * 10 >= other * 9, "the lighting gradient does not stop the floor (9 bands in 10)", other_clear_or_far, other);
  // The box's nearest rows are not "free" however it is learned: the foot is nearer than any band left clear beside it.
  check(fast->near_match * 4 >= g.bands * 3, "the model describes the nearest rows", fast->near_match, g.bands);

  // Model v2: the fast loop gives the reference's columns, on this scene and on the same scene with the white balance moved (every pixel's red up, blue
  // down: the chroma shifts about 25); allocation-free; and v2 holds the shifted floor where v1 loses it, while the box stays a foot.
  FloorParams p2 = prm;
  p2.model = 2;
  floor_follow(*feat, model, p2, fast.get());
  floor_follow_reference(*feat, model, p2, slow.get());
  check(same(*fast, *slow), "v2 follow: the fast loop gives the reference's columns on the scene");
  std::vector<unsigned char> warm = im;
  for (std::size_t i = 0; i + 2 < warm.size(); i += 3) {
    warm[i] = static_cast<unsigned char>(std::min(255, warm[i] + 26));
    warm[i + 2] = static_cast<unsigned char>(std::max(0, warm[i + 2] - 20));
  }
  auto feat2 = std::make_unique<FloorFeatures>();
  floor_features(warm.data(), g, feat2.get());
  auto f1 = std::make_unique<FloorColumns>(), f2 = std::make_unique<FloorColumns>(), f2r = std::make_unique<FloorColumns>();
  const std::size_t c0 = g_allocs;
  floor_follow(*feat2, model, prm, f1.get());
  floor_follow(*feat2, model, p2, f2.get());
  check(g_allocs == c0, "v2 floor_follow allocates nothing", static_cast<double>(g_allocs - c0), 0);
  floor_follow_reference(*feat2, model, p2, f2r.get());
  check(same(*f2, *f2r), "v2 follow: the fast loop gives the reference's columns after a white balance shift");
  int far1 = 0, far2 = 0, box2 = 0;
  for (int b = 0; b < g.bands; ++b) {
    const int x0 = g.x0 + b * g.band_w, x1 = x0 + g.band_w;
    if (!(x1 <= 96 || x0 >= 152)) {
      if (x0 >= 108 && x1 <= 140 && f2->state[b] == kFloorFoot && f2->foot[b] >= 19 && f2->foot[b] <= 23) ++box2;
      continue;
    }
    if (f1->state[b] == kFloorClear || (f1->state[b] == kFloorFoot && f1->foot[b] >= 36)) ++far1;
    if (f2->state[b] == kFloorClear || (f2->state[b] == kFloorFoot && f2->foot[b] >= 36)) ++far2;
  }
  check(far2 >= far1, "v2 holds at least as much floor as v1 under a white balance shift", far2, far1);
  check(box2 >= 3, "v2 still ends the bands over the box at its foot", box2, 3);
}

void real_frames(GreyDecoder* dec) {
  Grab grab;
  ReplayOptions opt;
  opt.decoder = dec;
  opt.threads = 2;
  opt.frame_tap = &grab;
  VectorSink sink;
  const ReplayResult r = replay_recording(std::string(ROVERSLAM_TESTDATA_DIR) + "/real-straight", opt, &sink);
  check(r.ok && grab.jpegs.size() >= 3, "the real clip gives frames", static_cast<double>(grab.jpegs.size()), 3);
  if (grab.jpegs.empty()) return;
  CameraConfig cc;
  FloorParams prm;
  FloorGeometry g;
  std::vector<unsigned char> rgb(static_cast<std::size_t>(kFloorMaxW) * 300 * 3);
  auto feat = std::make_unique<FloorFeatures>(), ref = std::make_unique<FloorFeatures>();
  auto fast = std::make_unique<FloorColumns>(), slow = std::make_unique<FloorColumns>();
  FloorModel model;
  int followed = 0;
  for (const auto& j : grab.jpegs) {
    int w = 0, h = 0;
    if (!dec->decode_half_rgb(j.data(), j.size(), rgb.data(), rgb.size(), &w, &h)) {
      check(false, "a real frame decodes in colour at half size");
      continue;
    }
    const CameraModel cam(cc, w, h);
    if (!g.set(cam, w, h, prm)) {
      check(false, "the geometry fits the real frames");
      continue;
    }
    floor_features(rgb.data(), g, feat.get());
    floor_features_reference(rgb.data(), g, ref.get());
    check(same(*feat, *ref, g), "features: the fast loop gives the reference's cells on a real frame");
    std::uint8_t mask[kFloorBands];
    for (int b = 0; b < g.bands; ++b) mask[b] = 1;
    model.learn(*feat, prm, mask, 0, prm.patch_rows, true);
    floor_follow(*feat, model, prm, fast.get());
    floor_follow_reference(*feat, model, prm, slow.get());
    check(same(*fast, *slow), "follow: the fast loop gives the reference's columns on a real frame");
    FloorParams p2 = prm;
    p2.model = 2;
    floor_follow(*feat, model, p2, fast.get());
    floor_follow_reference(*feat, model, p2, slow.get());
    check(same(*fast, *slow), "v2 follow: the fast loop gives the reference's columns on a real frame");
    if (fast->n_foot + fast->n_clear > 0) ++followed;
  }
  check(followed >= 3, "the follower decides on real frames", followed, 3);
}

void fusion() {
  check(floor_fuse(30, -24, 24) == 30, "the camera never lowers a held sonar cell");
  check(floor_fuse(24, -4, 24) == 24, "the camera never lowers a sonar cell at the hold");
  check(floor_fuse(10, -4, 24) == 6, "the camera's free carves a weak sonar mark", floor_fuse(10, -4, 24), 6);
  check(floor_fuse(0, 3, 24) == 3, "a camera foot adds", floor_fuse(0, 3, 24), 3);
  check(floor_fuse(30, 3, 24) == 33, "a camera foot adds to a held sonar cell", floor_fuse(30, 3, 24), 33);
  check(floor_fuse(-20, -24, 24) == -44, "free adds to free");
  check(floor_fuse(120, 12, 24) == 127 && floor_fuse(-120, -24, 24) == -127, "the fused value stays in the int8 range");

  FloorConfig fc;
  FloorLayer layer(fc);
  // Weights fall with distance: full to about 0.7 m, then the cell over the distance error.
  const double w05 = layer.weight_at(0.5), w10 = layer.weight_at(1.0), w20 = layer.weight_at(2.0);
  check(w05 > 0.99, "full weight at 0.5 m", w05, 1);
  check(w10 < w05 && w20 < w10 && w20 < 0.2, "the weight falls with distance (2 m: under 0.2)", w20, 0.2);
  FloorConfig old_fc;
  old_fc.lens_height_m = 0.165;  // the old mast
  FloorLayer old_layer(old_fc);
  check(old_layer.sigma(1.0) > 0.10 && old_layer.sigma(1.0) < 0.12, "1 degree of tilt is about 11 cm at 1 m (the old mast's 0.165 m)", old_layer.sigma(1.0), 0.11);
  check(layer.sigma(1.0) > 0.145 && layer.sigma(1.0) < 0.155, "... and 14.9 cm at the new head's 0.119 m", layer.sigma(1.0), 0.149);
}

// The follower's geometry for a camera on a tilted pan axis: a level mount gives the level model's distances at every pan, the real mount's change
// with the pan and from one side of the image to the other (the roll), and the level model's geometry is untouched by set_pan.
void mounted_geometry() {
  CameraConfig lv;
  lv.height_m = 0.15;
  lv.tilt_deg = 3.0;
  FloorParams prm;
  FloorGeometry glv;
  check(glv.set(CameraModel(lv, kW, kH), kW, kH, prm), "the level geometry");
  const FloorGeometry glv0 = glv;
  glv.set_pan(0.7);
  bool same_level = true;
  for (int r = 0; r < glv.rows; ++r) same_level = same_level && glv.d_near[r] == glv0.d_near[r] && glv.d_far[r] == glv0.d_far[r] && glv.band_near(3, r) == glv.d_near[r];
  check(same_level, "the level model's distances do not move with set_pan");

  CameraConfig mc;
  mc.mounted = true;
  mc.mount.mount_pitch = deg_to_rad(3.0);
  mc.mount.pivot_height_m = 0.15;
  FloorGeometry gm;
  check(gm.set(CameraModel(mc, kW, kH), kW, kH, prm), "the level-mount geometry");
  check(gm.rows == glv.rows, "the same rows", gm.rows, glv.rows);
  for (double pan : {-0.9, 0.0, 0.6}) {
    gm.set_pan(pan);
    bool eq = true;
    for (int r = 0; r < gm.rows; ++r) eq = eq && std::fabs(gm.d_near[r] - glv0.d_near[r]) < 1e-9 && std::fabs(gm.band_near(5, r) - glv0.d_near[r]) < 1e-9;
    check(eq, "a level mount has the level model's distances at every pan");
  }

  mc.mount.axis_pitch = deg_to_rad(-2.04);
  mc.mount.axis_roll = deg_to_rad(-0.15);
  mc.mount.mount_pitch = deg_to_rad(-2.66);
  mc.mount.mount_roll = deg_to_rad(2.34);
  mc.mount.gain = 1.016;
  FloorGeometry gr;
  check(gr.set(CameraModel(mc, kW, kH), kW, kH, prm), "the real mount's geometry");
  gr.set_pan(0.0);
  const int row = gr.rows / 3;
  const double d0 = gr.d_near[row];
  const double left0 = gr.band_near(1, row), right0 = gr.band_near(gr.bands - 2, row);
  check(std::fabs(left0 - right0) > 0.01 * d0, "a rolled camera sees the floor at different distances on its left and right", left0 - right0, 0.01 * d0);
  gr.set_pan(0.78);  // 45 degrees
  check(std::fabs(gr.d_near[row] - d0) > 0.02 * d0, "and at another pan the same row is a different distance", gr.d_near[row] - d0, 0.02 * d0);
}

}  // namespace

int main() {
  mounted_geometry();
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder dec;
  if (!dec.ok()) {
    std::fputs("test_floor_follower: turbojpeg unusable\n", stderr);
    return 1;
  }
#else
  LibjpegDecoder dec;
#endif
  loops_and_scene();
  fusion();
  real_frames(&dec);
  if (failures != 0) {
    std::fprintf(stderr, "test_floor_follower: %d failures\n", failures);
    return 1;
  }
  std::puts("test_floor_follower: ok");
  return 0;
}
