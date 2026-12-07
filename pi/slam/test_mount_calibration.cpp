// Host test of the mount calibration (pi/slam/mount_calibration.hpp): synthetic stations in a room with a known camera pitch
// and roll on the pan head, pixels with noise and wrong matches; the estimate must land near the truth, with an honest spread,
// and a match made with the right mount must keep the matches a wrong mount loses.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "match_geometry.hpp"
#include "mount_calibration.hpp"
#include "station_match.hpp"

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

constexpr double kPi = 3.14159265358979323846;
double rad(double d) { return d * kPi / 180.0; }

struct Rnd {
  std::uint64_t s = 0x2545F4914F6CDD1Dull;
  double u() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<double>(s >> 11) / 9007199254740992.0;
  }
  double n() {
    const double a = std::max(u(), 1e-12), b = u();
    return std::sqrt(-2 * std::log(a)) * std::cos(2 * kPi * b);
  }
};

// The inverse of ray_from_pixel: a direction in the head's frame (x ahead, y left, z up) at a pan, to a pixel.
bool pixel_of(const geom::CameraIntrinsics& k, double vx, double vy, double vz, double pan, double* u, double* v) {
  const double cp = std::cos(pan), sp = std::sin(pan);
  const double fwd = vx * cp + vy * sp, left = -vx * sp + vy * cp, down = -vz;
  const double ct = std::cos(k.tilt_rad), st = std::sin(k.tilt_rad);
  const double s = fwd * ct + down * st;
  if (s < 0.2) return false;
  const double yr = (down - s * st) / (s * ct), xr = -left / s;
  const double cr = std::cos(k.roll_rad), sr = std::sin(k.roll_rad);
  const double xn = xr * cr + yr * sr, yn = -xr * sr + yr * cr;
  *u = k.cx + k.f * xn;
  *v = k.cy + k.f * yn;
  return *u >= 0 && *u < 2 * k.cx && *v >= 0 && *v < 2 * k.cy;
}

struct Station {
  double x = 0, y = 0, h = 0;
};

// Matches between two stations with 5 pans each, of points on the four walls of a 5 x 4 m room (heights -0.2 .. 1.2 m
// about the camera), pixel noise 0.6 px, 30 % wrong ones.
std::vector<PixelMatch> make_pair(const Station& A, const Station& B, const geom::CameraIntrinsics& truth, Rnd* r, int n_points) {
  std::vector<PixelMatch> out;
  for (int i = 0; i < n_points; ++i) {
    double px, py;
    const int wall = static_cast<int>(r->u() * 4);
    const double t = r->u();
    if (wall == 0) { px = -2.5 + 5 * t; py = -2.0; }
    else if (wall == 1) { px = 2.5; py = -2.0 + 4 * t; }
    else if (wall == 2) { px = -2.5 + 5 * t; py = 2.0; }
    else { px = -2.5; py = -2.0 + 4 * t; }
    const double pz = -0.2 + 1.4 * r->u();
    double ua = 0, va = 0, ub = 0, vb = 0, pana = 0, panb = 0;
    bool seen_a = false, seen_b = false;
    for (int k = 0; k < 5 && !(seen_a && seen_b); ++k) {  // the pan at which each station sees it
      const double pan = rad(-40 + 20 * k);
      if (!seen_a) {
        const double cx = A.x + std::cos(A.h) * 0.08, cy = A.y + std::sin(A.h) * 0.08;
        const double dx = px - cx, dy = py - cy;
        const double bx = std::cos(-A.h) * dx - std::sin(-A.h) * dy, by = std::sin(-A.h) * dx + std::cos(-A.h) * dy;
        const double d = std::sqrt(bx * bx + by * by + pz * pz);
        if (pixel_of(truth, bx / d, by / d, pz / d, pan, &ua, &va)) {
          seen_a = true;
          pana = pan;
        }
      }
      if (!seen_b) {
        const double cx = B.x + std::cos(B.h) * 0.08, cy = B.y + std::sin(B.h) * 0.08;
        const double dx = px - cx, dy = py - cy;
        const double bx = std::cos(-B.h) * dx - std::sin(-B.h) * dy, by = std::sin(-B.h) * dx + std::cos(-B.h) * dy;
        const double d = std::sqrt(bx * bx + by * by + pz * pz);
        if (pixel_of(truth, bx / d, by / d, pz / d, pan, &ub, &vb)) {
          seen_b = true;
          panb = pan;
        }
      }
    }
    if (!seen_a || !seen_b) continue;
    PixelMatch m;
    m.ua = static_cast<float>(ua + 0.6 * r->n());
    m.va = static_cast<float>(va + 0.6 * r->n());
    m.ub = static_cast<float>(ub + 0.6 * r->n());
    m.vb = static_cast<float>(vb + 0.6 * r->n());
    m.pan_a = pana;
    m.pan_b = panb;
    if (r->u() < 0.3) {  // a wrong match
      m.ub = static_cast<float>(648 * r->u());
      m.vb = static_cast<float>(486 * r->u());
    }
    out.push_back(m);
  }
  return out;
}

void test_estimate() {
  Rnd r;
  StationMatchParams p;
  geom::CameraIntrinsics truth = p.cam;
  truth.tilt_rad = rad(3.0);
  truth.roll_rad = rad(1.5);
  // the stations of a short tour of the room
  const Station st[5] = {{-1.0, -0.5, 0.2}, {-0.2, -0.6, 0.9}, {0.6, 0.0, 1.9}, {0.4, 0.8, -2.4}, {-0.5, 0.6, -1.2}};
  std::vector<std::vector<PixelMatch>> pairs;
  for (int i = 0; i < 4; ++i)
    for (int j = i + 1; j < 4; ++j) pairs.push_back(make_pair(st[i], st[j], truth, &r, 250));
  std::size_t total = 0;
  for (const auto& q : pairs) total += q.size();
  MountGrid g;
  g.pitch_lo_deg = -2;
  g.pitch_hi_deg = 6;
  g.roll_lo_deg = -2;
  g.roll_hi_deg = 4;
  g.pitch_step_deg = 1.0;
  g.roll_step_deg = 1.0;
  g.bootstrap = 30;
  g.iterations = 200;
  const MountEstimate e = estimate_mount(pairs, p, g);
  std::printf("mount calibration on synthetic pairs (%zu matches in %d pairs): pitch %.1f (sd %.1f), roll %.1f (sd %.1f); truth 3.0, 1.5; score %d vs %d at (0, 0)\n", total,
              e.pairs, e.pitch_deg, e.pitch_sd_deg, e.roll_deg, e.roll_sd_deg, e.score_best, e.score_zero);
  check(e.ok, "estimate ok");
  check(std::fabs(e.pitch_deg - 3.0) <= 1.5, "pitch within 1.5 degrees", e.pitch_deg, 3.0);
  check(std::fabs(e.roll_deg - 1.5) <= 1.5, "roll within 1.5 degrees", e.roll_deg, 1.5);
  check(e.score_best > e.score_zero, "the true mount explains more than (0, 0)", e.score_best, e.score_zero);
  // a pair matched with the right mount keeps more inliers than with none
  std::vector<geom::RayMatch> ray_true, ray_zero;
  rays_for_mount(pairs[0], p, rad(3.0), rad(1.5), &ray_true);
  rays_for_mount(pairs[0], p, 0, 0, &ray_zero);
  const geom::TwoViewParams tv;
  check(geom::best_inliers(ray_true, tv) > geom::best_inliers(ray_zero, tv), "a pair has more inliers with the right mount than with none");
}

}  // namespace

int main() {
  test_estimate();
  if (failures == 0) std::puts("test_mount_calibration: all passed");
  return failures == 0 ? 0 : 1;
}
