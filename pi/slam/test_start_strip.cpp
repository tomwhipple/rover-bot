// Host test of the start's blind strip (floor_layer.hpp FloorConfig::declare_strip and strip_seen; rover-bot#149, docs/2026-12-27-thin-posts.md).
// Synthetic floor cells (no camera picture): a carpet, and upright square posts taller than the lens drawn into the bands their silhouette covers, from the lens's
// true place. The rover stands at the start, sweeps its head 45 degrees each side and turns on the spot, as an exploring run does before its first leg;
// in the first-leg case it then drives on, while the strip rule is still on.
//
//   a post in the strip   seen by the camera, its foot never in the picture. As it was, its cell is made free (the fault this setting is for, kept here so that
//                         a change of the default is a decision); with strip_seen it is not free: on the old mast and on the new head, at several places
//   open carpet           strip_seen leaves the rover its floor: every cell the old rule makes free round it but the ones no head angle looks at
//   no turn               a rover that has only swept its head has a free way ahead
//   the first leg         driving 0.14 m, a post 0.30 m from the start is never free (strip_near_m is round the start, not the rover), and on open
//                         carpet the way along the leg stays free
//   the default           off; slam_start_strip is "declare", and takes "seen"
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "../rover_conf.hpp"
#include "floor_layer.hpp"

namespace {

using namespace rover::slam;
using rover::TileGrid;

int failures = 0;
void check(bool ok, const std::string& what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what.c_str(), got, want);
    ++failures;
  }
}

constexpr int kFree = -8, kOccupied = 8;  // the planner's (grid_planner.hpp PlanParams)

struct Post {
  double x = 0, y = 0;  // its middle, the map's frame
};
constexpr double kPostHalf = 0.02;

struct Head {
  const char* name;
  double lens_h_m, pitch_deg, lens_ahead_m;
};
constexpr Head kOldMast = {"old mast", 0.165, -4.7, 0.050};
constexpr Head kNewHead = {"new head", 0.119, 0.0, 0.027};

FloorConfig config(const Head& h, bool seen) {
  FloorConfig c;
  c.enabled = true;
  c.camera.mounted = true;
  c.camera.mount.pivot_height_m = h.lens_h_m;
  c.camera.mount.mount_pitch = deg_to_rad(h.pitch_deg);
  c.camera.mount.lens_ahead_m = h.lens_ahead_m;
  c.lens_height_m = h.lens_h_m;
  c.sonar_certifies = false;  // main.cpp's settings with no range sensor
  c.start_frames = 3;
  c.far_confirm_m = 0.75;
  c.declare_strip = true;
  c.strip_seen = seen;
  return c;
}

// The rover, starting at the map's origin.
class Start {
 public:
  Start(const Head& h, bool seen, std::vector<Post> posts) : head_(h), layer_(config(h, seen)), posts_(std::move(posts)) {
    check(layer_.set_image(324, 243), "the layer's geometry");
  }

  void look(double heading_deg, double pan_deg, double x = 0.0, double y = 0.0) {  // x, y: the axle's place
    const FloorGeometry& g = layer_.geometry();
    const double hd = deg_to_rad(heading_deg), a = hd + deg_to_rad(pan_deg);
    const double lx = x + 0.08 * std::cos(hd) + head_.lens_ahead_m * std::cos(a), ly = y + 0.08 * std::sin(hd) + head_.lens_ahead_m * std::sin(a);
    bool post[kFloorBands] = {};
    int first_row[kFloorBands] = {};  // the nearest row the post is in: above it all is post (it is taller than the lens)
    for (const Post& p : posts_) {
      double u0 = 1e9, u1 = -1e9, near = 1e9;
      for (int k = 0; k < 4; ++k) {
        const double dx = p.x + ((k & 1) != 0 ? kPostHalf : -kPostHalf) - lx, dy = p.y + ((k & 2) != 0 ? kPostHalf : -kPostHalf) - ly;
        const double ahead = dx * std::cos(a) + dy * std::sin(a), left = -dx * std::sin(a) + dy * std::cos(a);
        near = std::min(near, ahead);
        const double u = g.cam.cx() - g.cam.focal() * left / std::max(ahead, 1e-3);
        u0 = std::min(u0, u);
        u1 = std::max(u1, u);
      }
      if (near < 0.02) continue;  // beside or behind the lens
      int row = 0;
      while (row < g.rows && g.d_far[row] <= near) ++row;
      for (int b = 0; b < g.bands; ++b) {
        const double b0 = g.x0 + b * g.band_w, covered = std::min(u1, b0 + g.band_w) - std::max(u0, b0);
        if (covered < 0.4 * g.band_w) continue;  // (a band less covered than that is still floor to the follower)
        first_row[b] = post[b] ? std::min(first_row[b], row) : row;
        post[b] = true;
      }
    }
    FloorFeatures f;
    f.rows = g.rows;
    f.bands = g.bands;
    for (int r = 0; r < g.rows; ++r)
      for (int b = 0; b < g.bands; ++b) {
        const bool wood = post[b] && r >= first_row[b];
        f.y[r][b] = static_cast<std::int16_t>(wood ? 210 : 450 + (r + b) % 3);
        f.cu[r][b] = static_cast<std::int16_t>(wood ? -60 : -20);
        f.cv[r][b] = static_cast<std::int16_t>(wood ? 50 : 12);
        f.t[r][b] = 8;
      }
    FloorContext c;
    c.have_pose = true;
    c.x = x;
    c.y = y;
    c.heading = hd;
    c.pan_rad = deg_to_rad(pan_deg);
    layer_.process(f, c, &sonar_, &fused_, [](int, int) {});
  }
  void sweep(double heading_deg) {
    for (int p = -45; p <= 45; p += 3) look(heading_deg, p);
  }
  void turn_round() {  // open carpet ahead first (the model is declared from it), then all round
    for (int h = 0; h < 360; h += 15) sweep(h);
  }

  int at(double x, double y) const { return fused_.get(TileGrid::cell_of(static_cast<float>(x), 0.05f), TileGrid::cell_of(static_cast<float>(y), 0.05f)); }

  // Cells within r of the rover at or under lo, and at or over hi.
  int count(double r, bool occupied) const {
    int n = 0;
    for (int iy = -40; iy < 40; ++iy)
      for (int ix = -40; ix < 40; ++ix)
        if (std::hypot((ix + 0.5) * 0.05, (iy + 0.5) * 0.05) <= r) n += occupied ? fused_.get(ix, iy) >= kOccupied : fused_.get(ix, iy) <= kFree;
    return n;
  }

 private:
  Head head_;
  FloorLayer layer_;
  std::vector<Post> posts_;
  TileGrid sonar_{0.05f, 64}, fused_{0.05f, 64};
};

void a_post_in_the_strip(const Head& h, double r_m) {
  for (const double brg : {100.0, 150.0, 195.0, 250.0}) {
    const Post p = {r_m * std::cos(deg_to_rad(brg)), r_m * std::sin(deg_to_rad(brg))};
    char w[120];
    std::snprintf(w, sizeof w, "%s, a post %.2f m from the start at %.0f deg: ", h.name, r_m, brg);
    Start was(h, false, {p}), now(h, true, {p});
    was.turn_round();
    now.turn_round();
    check(was.at(p.x, p.y) <= kFree, std::string(w) + "as it was, its cell is called free", was.at(p.x, p.y), kFree);
    check(now.at(p.x, p.y) > kFree, std::string(w) + "strip_seen leaves it not free", now.at(p.x, p.y), 0);
  }
}

void open_carpet(const Head& h) {
  Start was(h, false, {}), now(h, true, {});
  was.turn_round();
  now.turn_round();
  const int a = was.count(0.6, false), b = now.count(0.6, false);
  check(a > 300 && b >= a * 95 / 100, std::string(h.name) + ", open carpet, turned round: the floor within 0.6 m stays free", b, a);
  check(now.count(1.2, true) == 0, std::string(h.name) + ", open carpet: nothing is occupied", now.count(1.2, true), 0);
}

void no_turn(const Head& h) {
  Start now(h, true, {});
  now.sweep(0);
  int shut = 0;
  for (double x = 0.15; x < 0.70; x += 0.025)
    for (double y = -0.083; y <= 0.0831; y += 0.0415) shut += now.at(x, y) > kFree ? 1 : 0;
  check(shut == 0, std::string(h.name) + ", swept and not turned: the way ahead, as wide as the body, is free", shut, 0);
}

// The first leg, 0.14 m in steps of 0.01 m with the head ahead: the strip rule is on under 0.15 m driven.
constexpr int kLegSteps = 14;
void leg_step(Start& s, double heading_deg, int i) {
  const double d = 0.01 * i, a = deg_to_rad(heading_deg);
  s.look(heading_deg, 0, d * std::cos(a), d * std::sin(a));
}

void a_post_on_the_first_leg(const Head& h, double heading_deg) {
  const Post p = {0.30 * std::cos(deg_to_rad(25.0)), 0.30 * std::sin(deg_to_rad(25.0))};
  char w[120];
  std::snprintf(w, sizeof w, "%s, a post 0.30 m from the start at 25 deg, a leg to %.0f deg: ", h.name, heading_deg);
  Start now(h, true, {p});
  now.turn_round();
  int worst = now.at(p.x, p.y);
  check(worst > kFree, std::string(w) + "not free before the leg", worst, 0);
  for (int i = 1; i <= kLegSteps; ++i) {
    leg_step(now, heading_deg, i);
    worst = std::min(worst, now.at(p.x, p.y));
  }
  check(worst > kFree, std::string(w) + "never free on the way", worst, 0);
}

void open_carpet_on_the_first_leg(const Head& h, double heading_deg) {
  Start now(h, true, {});
  now.turn_round();
  for (int i = 1; i <= kLegSteps; ++i) leg_step(now, heading_deg, i);
  const double c = std::cos(deg_to_rad(heading_deg)), s = std::sin(deg_to_rad(heading_deg));
  int shut = 0;
  for (double a = 0.15; a < 0.70; a += 0.025)
    for (double l = -0.083; l <= 0.0831; l += 0.0415) shut += now.at(a * c - l * s, a * s + l * c) > kFree ? 1 : 0;
  check(shut == 0, std::string(h.name) + ", open carpet, a leg to " + std::to_string(static_cast<int>(heading_deg)) + " deg: the way along it is free", shut, 0);
}

void the_setting() {
  check(!FloorConfig().strip_seen, "strip_seen is off by default");
  const std::string path = "/tmp/rover-start-strip-" + std::to_string(static_cast<long>(::getpid())) + ".conf";
  ::setenv("ROVER_CONF", path.c_str(), 1);
  const auto value = [&](const char* line) {
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (f == nullptr) return std::string("no file");
    std::fputs(line, f);
    std::fclose(f);
    return rover_conf::read("test_start_strip").at("slam_start_strip");
  };
  check(value("") == "declare", "slam_start_strip is \"declare\" by default");
  check(value("slam_start_strip = seen\n") == "seen", "slam_start_strip takes \"seen\"");
  std::remove(path.c_str());
}

}  // namespace

int main() {
  a_post_in_the_strip(kOldMast, 0.35);
  a_post_in_the_strip(kOldMast, 0.45);
  a_post_in_the_strip(kOldMast, 0.60);
  a_post_in_the_strip(kNewHead, 0.30);
  a_post_in_the_strip(kNewHead, 0.35);
  open_carpet(kOldMast);
  open_carpet(kNewHead);
  no_turn(kOldMast);
  no_turn(kNewHead);
  for (const Head& h : {kOldMast, kNewHead})
    for (const double heading : {45.0, 6.0}) {
      a_post_on_the_first_leg(h, heading);
      open_carpet_on_the_first_leg(h, heading);
    }
  the_setting();
  if (failures != 0) {
    std::fprintf(stderr, "test_start_strip: %d failures\n", failures);
    return 1;
  }
  std::puts("test_start_strip: ok");
  return 0;
}
