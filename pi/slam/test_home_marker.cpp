// The home marker detector (home_marker.hpp): a yellow outline triangle with its centre line, on carpet, through this camera.
//   * SYNTHETIC frames: a triangle of the owner's size drawn on a textured floor through the camera model at several ranges, bearings, pans,
//     rotations and two white balances: found, the place within kPlaceTol of the truth, the point's direction within kPointTolDeg of the
//     truth where the centre line is in view, the sigma not a fib;
//   * what is NOT home, drawn the same way: bare carpet, a filled yellow square, a single yellow line, a cushion above the floor, a triangle
//     beyond the range, a triangle of the wrong size: not found;
//   * the detector allocates nothing per frame;
//   * REAL clips cut from the recordings of 2026-12-10 (pi/slam/testdata/real-home-marker-*, each with its odom.csv): the triangle seen on
//     the carpet from 0.8 to 1.3 m is found, in the same place in the map frame frame after frame, with its point where the pose says
//     south; the lab's other yellows (tape on a cardboard box, a tan wooden board, the cushion on the chair) are in view and are not found.
// The real clips cannot say how far the detected place is from the truth (the triangle's true place in the pose's frame is what the pose's drift
// hides); that is the synthetic frames' job. They say the detector finds the real thing, repeatably, and that the point is south.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <new>
#include <string>
#include <vector>

#include "home_marker_replay.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

#ifndef ROVERSLAM_TESTDATA_DIR
#error "ROVERSLAM_TESTDATA_DIR"
#endif

// Allocation count (this program only): detect() must not touch the heap.
static std::size_t g_allocs = 0;
__attribute__((noinline)) void* operator new(std::size_t n) {
  ++g_allocs;
  void* p = std::malloc(n);
  if (p == nullptr) throw std::bad_alloc();
  return p;
}
__attribute__((noinline)) void operator delete(void* p) noexcept { std::free(p); }
__attribute__((noinline)) void operator delete(void* p, std::size_t) noexcept { std::free(p); }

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
// The stated tolerances. Place: the detected centre against the drawn one, metres, by the range from the pivot (the camera's floor view
// loses a pixel's worth of metres with the square of the range). Point direction: degrees.
double place_tol(double range) { return range <= 1.0 ? 0.03 : 0.06; }
constexpr double kPointTolDeg = 8.0;

struct Rgb {
  int r, g, b;
};

struct Scene {
  enum Kind { kTriangle, kFilledTriangle, kFilledSquare, kLine, kCushion, kNone } kind = kTriangle;
  double cx = 0, cy = 0;     // the drawn thing's centre, rover frame
  double th = 0;             // direction of the point corner from the centre, rover frame (a line: its direction)
  double side_outer = 0.30;  // the tape triangle's outer side
  double tape_w = 0.02;
  Rgb carpet{205, 210, 200}, tape{208, 212, 55};
  double gain = 1.0;         // exposure
  std::uint32_t seed = 1;
};

std::uint32_t hash2(int x, int y, std::uint32_t s) {
  std::uint32_t h = static_cast<std::uint32_t>(x) * 73856093u ^ static_cast<std::uint32_t>(y) * 19349663u ^ s * 83492791u;
  h ^= h >> 13;
  h *= 0x5bd1e995u;
  h ^= h >> 15;
  return h;
}

double seg_d(double px, double py, double ax, double ay, double bx, double by) {
  const double dx = bx - ax, dy = by - ay;
  const double l2 = dx * dx + dy * dy;
  double t = l2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0.0;
  t = t < 0 ? 0 : (t > 1 ? 1 : t);
  return std::hypot(px - (ax + t * dx), py - (ay + t * dy));
}

// Draws the scene through the camera at this pan (State's, after the pan sign), RGB, kW x kH.
void render(const CameraModel& cam, double pan_rad, const Scene& sc, std::vector<unsigned char>* out) {
  out->assign(static_cast<std::size_t>(kW) * kH * 3, 0);
  const CameraModel::Pose pose = cam.pose_at(pan_rad);
  const double a = cam.config().mount.gain * pan_rad, ca = std::cos(a), sa = std::sin(a);
  const double pivot = HomeMarkerParams().pivot_ahead_m;
  // The triangle's centre-line corners and the centre line.
  const double ls = sc.side_outer - std::sqrt(3.0) * sc.tape_w;
  const double r = ls / std::sqrt(3.0);
  double vx[3], vy[3];
  for (int k = 0; k < 3; ++k) {
    vx[k] = sc.cx + r * std::cos(sc.th + k * 2.0 * kPi / 3.0);
    vy[k] = sc.cy + r * std::sin(sc.th + k * 2.0 * kPi / 3.0);
  }
  const double mx = 0.5 * (vx[1] + vx[2]), my = 0.5 * (vy[1] + vy[2]);
  const double horizon = cam.horizon_row();
  for (int y = 0; y < kH; ++y) {
    for (int x = 0; x < kW; ++x) {
      int tape_n = 0;
      bool floor_any = false;
      for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
          const double u = x + (i + 0.5) / 3.0, v = y + (j + 0.5) / 3.0;
          double hx = 0, hy = 0;
          if (!cam.pixel_to_floor(pose, u, v, &hx, &hy, 60.0)) continue;
          floor_any = true;
          const double bx = pivot + ca * hx - sa * hy, by = sa * hx + ca * hy;
          bool on = false;
          switch (sc.kind) {
            case Scene::kTriangle: {
              double d = seg_d(bx, by, vx[0], vy[0], vx[1], vy[1]);
              d = std::min(d, seg_d(bx, by, vx[1], vy[1], vx[2], vy[2]));
              d = std::min(d, seg_d(bx, by, vx[2], vy[2], vx[0], vy[0]));
              d = std::min(d, seg_d(bx, by, vx[0], vy[0], mx, my));
              on = d <= 0.5 * sc.tape_w;
              break;
            }
            case Scene::kFilledTriangle: {  // inside the outer triangle: three half-planes
              const double ro = sc.side_outer / std::sqrt(3.0);  // barycentric, with the outer corners
              double ox[3], oy[3];
              for (int k = 0; k < 3; ++k) {
                ox[k] = sc.cx + ro * std::cos(sc.th + k * 2.0 * kPi / 3.0);
                oy[k] = sc.cy + ro * std::sin(sc.th + k * 2.0 * kPi / 3.0);
              }
              const double d = (oy[1] - oy[2]) * (ox[0] - ox[2]) + (ox[2] - ox[1]) * (oy[0] - oy[2]);
              const double l0 = ((oy[1] - oy[2]) * (bx - ox[2]) + (ox[2] - ox[1]) * (by - oy[2])) / d;
              const double l1 = ((oy[2] - oy[0]) * (bx - ox[2]) + (ox[0] - ox[2]) * (by - oy[2])) / d;
              on = l0 >= 0 && l1 >= 0 && l0 + l1 <= 1;
              break;
            }
            case Scene::kFilledSquare: {
              const double dx = bx - sc.cx, dy = by - sc.cy;
              const double lx = std::cos(sc.th) * dx + std::sin(sc.th) * dy, ly = -std::sin(sc.th) * dx + std::cos(sc.th) * dy;
              on = std::fabs(lx) <= 0.5 * 0.30 && std::fabs(ly) <= 0.5 * 0.30;
              break;
            }
            case Scene::kLine: {
              const double ex = 0.30 * std::cos(sc.th), ey = 0.30 * std::sin(sc.th);
              on = seg_d(bx, by, sc.cx - ex, sc.cy - ey, sc.cx + ex, sc.cy + ey) <= 0.5 * sc.tape_w;
              break;
            }
            default: break;
          }
          if (on) ++tape_n;
        }
      }
      const double f = tape_n / 9.0;
      const int noise = static_cast<int>(hash2(x, y, sc.seed) % 9) - 4;
      const double shade = (1.0 - 0.10 * y / kH) * sc.gain;
      double R, G, B;
      if (!floor_any && y < horizon + 2) {  // above the horizon: a pale wall, with a cushion's golden yellow in front of it when asked
        R = 222 * sc.gain + noise;
        G = 224 * sc.gain + noise;
        B = 230 * sc.gain + noise;
        if (sc.kind == Scene::kCushion && y > 40 && y < 130 && x > 60 && x < 250) {
          R = 215 * sc.gain;
          G = 170 * sc.gain;
          B = 20 * sc.gain;
        }
      } else {
        R = (sc.carpet.r + noise) * shade * (1 - f) + sc.tape.r * sc.gain * f;
        G = (sc.carpet.g + noise) * shade * (1 - f) + sc.tape.g * sc.gain * f;
        B = (sc.carpet.b + noise) * shade * (1 - f) + sc.tape.b * sc.gain * f;
      }
      unsigned char* p = &(*out)[(static_cast<std::size_t>(y) * kW + static_cast<std::size_t>(x)) * 3];
      p[0] = static_cast<unsigned char>(std::max(0.0, std::min(255.0, R)));
      p[1] = static_cast<unsigned char>(std::max(0.0, std::min(255.0, G)));
      p[2] = static_cast<unsigned char>(std::max(0.0, std::min(255.0, B)));
    }
  }
}

// The scene's centre from a place in the head's frame: range and bearing from the pivot (bearing left positive).
void place_at(double pan_rad, double cam_gain, double range, double bearing, double* cx, double* cy) {
  const double a = cam_gain * pan_rad;
  const double hx = range * std::cos(bearing), hy = range * std::sin(bearing);
  *cx = HomeMarkerParams().pivot_ahead_m + std::cos(a) * hx - std::sin(a) * hy;
  *cy = std::sin(a) * hx + std::cos(a) * hy;
}

void synthetic(bool report) {
  const CoreConfig core = home_core_config();
  const CameraModel cam(core.camera, kW, kH);
  auto det = std::make_unique<HomeMarkerDetector>();
  std::vector<unsigned char> img;
  int n = 0, n_found = 0, n_point = 0, n_point_ok = 0, n_sigma_ok = 0;
  int n_rw[4][2] = {}, found_rw[4][2] = {}, point_rw[4][2] = {};
  double worst_place = 0, sum_place = 0, worst_dir = 0;
  double worst_by_range[4] = {0, 0, 0, 0};
  const double ranges[4] = {0.8, 0.95, 1.1, 1.25};
  const double bearings[3] = {-15.0, 0.0, 15.0};
  const double pans[3] = {0.0, 30.0, -30.0};
  const double turns[4] = {0.0, 90.0, 200.0, -60.0};
  for (int wb = 0; wb < 2; ++wb) {
    for (int ri = 0; ri < 4; ++ri) {
      for (int bi = 0; bi < 3; ++bi) {
        for (int pi_ = 0; pi_ < 3; ++pi_) {
          for (int ti = 0; ti < 4; ++ti) {
            // Two white balances (the camera's automatic one moves the carpet's cast), and a dim exposure on the second.
            Scene sc;
            if (wb == 1) {
              sc.carpet = Rgb{214, 204, 176};
              sc.tape = Rgb{226, 200, 58};
              sc.gain = 0.7;
            }
            sc.seed = static_cast<std::uint32_t>(1 + n);
            const double pan = deg_to_rad(pans[pi_]);
            place_at(pan, cam.config().mount.gain, ranges[ri], deg_to_rad(bearings[bi]), &sc.cx, &sc.cy);
            sc.th = deg_to_rad(turns[ti]);
            render(cam, pan, sc, &img);
            HomeMarkerResult r;
            det->detect(img.data(), kW, kH, cam, pan, &r);
            ++n;
            ++n_rw[ri][wb];
            if (!r.found) {
              if (report) std::printf("not found: wb %d range %.2f bearing %.0f pan %.0f turn %.0f: %s\n", wb, ranges[ri], bearings[bi], pans[pi_], turns[ti], r.reason);
              continue;
            }
            ++n_found;
            ++found_rw[ri][wb];
            const double err = std::hypot(r.fwd_m - sc.cx, r.left_m - sc.cy);
            sum_place += err;
            worst_place = std::max(worst_place, err);
            worst_by_range[ri] = std::max(worst_by_range[ri], err);
            if (err <= r.sigma_m) ++n_sigma_ok;
            if (err > place_tol(ranges[ri]) && report)
              std::printf("place error %.3f: wb %d range %.2f bearing %.0f pan %.0f turn %.0f\n", err, wb, ranges[ri], bearings[bi], pans[pi_], turns[ti]);
            if (r.point_known) {
              ++n_point;
              ++point_rw[ri][wb];
              const double e = std::fabs(rad_to_deg(wrap_pi(r.point_dir_rad - sc.th)));
              worst_dir = std::max(worst_dir, e);
              if (e <= kPointTolDeg) ++n_point_ok;
            } else if (report) {
              std::printf("point not read: wb %d range %.2f bearing %.0f pan %.0f turn %.0f (centre-line points %d %d %d)\n", wb, ranges[ri], bearings[bi],
                          pans[pi_], turns[ti], r.line_pts[0], r.line_pts[1], r.line_pts[2]);
            }
            if (ranges[ri] <= 1.1) {
              const double c120 = std::fabs(rad_to_deg(std::remainder(r.corner_dir_rad - sc.th, 2.0 * kPi / 3.0)));
              check(c120 <= kPointTolDeg, "the corner direction is the drawn one, modulo 120 degrees", c120, kPointTolDeg);
              check(r.side_m > 0.26 && r.side_m < 0.34, "the fitted side is the drawn 0.30 m, to 4 cm", r.side_m, 0.30);
            }
          }
        }
      }
    }
  }
  if (report)
    std::printf("synthetic: %d scenes, found %d, place error mean %.4f worst %.4f (by range 0.8/0.95/1.1/1.25: %.3f %.3f %.3f %.3f), point read %d (within %.0f deg %d, worst %.1f), error within sigma %d\n",
                n, n_found, sum_place / std::max(1, n_found), worst_place, worst_by_range[0], worst_by_range[1], worst_by_range[2], worst_by_range[3], n_point,
                kPointTolDeg, n_point_ok, worst_dir, n_sigma_ok);
  // What is required, by range and white balance (wb 0: the bright cool-white frame, wb 1: a warm, dim one). Found: everywhere to 1.1 m, and at
  // 1.25 m in the bright frame (the dim one's tape is too weak there: not found is the right answer). Point: at 0.8 and 0.95 m always, at 1.1 m in
  // the bright frame; the centre line is a strip 2 pixels thick beyond that, and then the detector says it cannot tell.
  for (int ri = 0; ri < 4; ++ri)
    for (int wb = 0; wb < 2; ++wb) {
      if (ri < 3) check(found_rw[ri][wb] == n_rw[ri][wb], "the triangle is found in every synthetic scene of this range and exposure", found_rw[ri][wb], n_rw[ri][wb]);
      else check(found_rw[ri][wb] * 4 >= n_rw[ri][wb] * 3, "at 1.25 m the triangle is found in at least 3 scenes in 4", found_rw[ri][wb], n_rw[ri][wb]);
      if (ri < 2) check(point_rw[ri][wb] == n_rw[ri][wb], "its point is read in every synthetic scene of this range and exposure", point_rw[ri][wb], n_rw[ri][wb]);
    }
  for (int ri = 0; ri < 4; ++ri) check(worst_by_range[ri] <= place_tol(ranges[ri]), "synthetic place error within the stated tolerance at each range", worst_by_range[ri], place_tol(ranges[ri]));
  check(n_point_ok == n_point, "every point direction read is within the stated tolerance", n_point_ok, n_point);
  check(n_sigma_ok * 100 >= n_found * 90, "the stated sigma holds the true error in at least 90 % of the scenes", n_sigma_ok, n_found);
}

// The range closed per metre driven toward the triangle, from where all of it is in the picture to where its near side has left it by the bottom edge
// (docs/2026-12-27-find-scale.md): the slope of the find's distance on the drawn one over a straight 1 cm by 1 cm approach. drawn: the drawn triangle's side
// over the detector's nominal one (1.13: the twin's lab worlds until 2026-12-27, the tape's centre lines 0.30 m long; since then 1.00, test_worlds.py). prior: HomeMarkerParams::scale_prior_m.
struct Closing {
  double whole = 0, cut = 0;  // over the finds with the whole triangle in view; over those with 3 cm or more of it below the picture
  double last_scale = 0;      // the fitted size at the last find
  int n_whole = 0, n_cut = 0;
};
Closing closing(double turn_deg, double drawn, double prior) {
  const CoreConfig core = home_core_config();
  const CameraModel cam(core.camera, kW, kH);
  HomeMarkerParams hp;
  hp.scale_prior_m = prior;
  const auto det = std::make_unique<HomeMarkerDetector>(hp);
  double floor0 = 0, y0 = 0;  // the nearest floor in the picture, from the pivot
  cam.pixel_to_floor(cam.pose_at(0.0), 0.5 * kW, kH, &floor0, &y0, 10.0);
  struct Fit {
    double n = 0, x = 0, y = 0, xx = 0, xy = 0;
    void add(double a, double b) { ++n, x += a, y += b, xx += a * a, xy += a * b; }
    double slope() const { return (n * xy - x * y) / (n * xx - x * x); }
  } whole, cut;
  Closing c;
  std::vector<unsigned char> img;
  for (int i = 0; i <= 45; ++i) {
    Scene sc;
    sc.seed = static_cast<std::uint32_t>(900 + i);
    sc.th = deg_to_rad(turn_deg);
    const double nominal = 0.30 - std::sqrt(3.0) * sc.tape_w;  // of the tape's centre lines
    sc.side_outer = nominal * drawn + std::sqrt(3.0) * sc.tape_w;
    sc.cx = HomeMarkerParams().pivot_ahead_m + 1.0 - 0.01 * i;
    double near = 1e9;
    for (int k = 0; k < 3; ++k) near = std::min(near, sc.cx - HomeMarkerParams().pivot_ahead_m + nominal * drawn / std::sqrt(3.0) * std::cos(sc.th + k * 2.0 * kPi / 3.0));
    render(cam, 0.0, sc, &img);
    HomeMarkerResult r;
    if (!det->detect(img.data(), kW, kH, cam, 0.0, &r)) continue;
    c.last_scale = r.scale;
    if (near - 0.01 > floor0) whole.add(sc.cx, r.fwd_m);
    if (near < floor0 - 0.03) cut.add(sc.cx, r.fwd_m);
  }
  c.whole = whole.slope();
  c.cut = cut.slope();
  c.n_whole = static_cast<int>(whole.n);
  c.n_cut = static_cast<int>(cut.n);
  return c;
}

void near_edge(bool report) {
  for (double drawn : {1.0, 1.13})
    for (double turn : {0.0, 60.0, 20.0})  // 0: the point away and the base near; 60: a corner near and a side away
      for (double prior : {0.0, 0.01}) {
        const Closing c = closing(turn, drawn, prior);
        if (report)
          std::printf("closing: drawn x%.2f turn %2.0f prior %.2f: whole %.3f (%d finds), cut %.3f (%d finds), last size x%.2f\n", drawn, turn, prior, c.whole, c.n_whole, c.cut,
                      c.n_cut, c.last_scale);
        check(c.n_whole >= 20 && c.n_cut >= 6, "the approach has finds before and after the picture's edge cuts the triangle", c.n_cut, 6);
        check(std::fabs(c.whole - 1.0) <= 0.02, "with the whole triangle in view the finds close a metre a metre", c.whole, 1.0);
        // KNOWN LIMIT, stated: a triangle drawn 13 % too big (the twin's until 2026-12-27) with its base near closes little more than half once cut, and the prior mends that.
        if (drawn > 1.0 && turn == 0.0) {
          if (prior > 0) check(std::fabs(c.cut - 1.0) <= 0.05, "a triangle 13 % too big, base cut off, with the size prior: a metre a metre", c.cut, 1.0);
          else check(c.cut < 0.75, "a triangle 13 % too big, base cut off, no prior: the finds close short (the known limit)", c.cut, 0.75);
        }
        if (drawn == 1.0 && prior > 0) check(std::fabs(c.cut - 1.0) <= 0.08, "the real triangle's size, cut, with the size prior: within 8 %", c.cut, 1.0);
      }
  check(HomeMarkerParams().scale_prior_m == 0, "the size prior is off by default");
}

// The triangle cut by the picture's bottom edge, at every turn (docs/2026-12-29-centre-line.md): the fit may settle on a smaller one, and the real
// centre strip then runs across a wrong line of it. The point read must be the drawn one or not read at all; the rule that sees to it (point_min_cover) is run
// off as well, to say that these scenes do hold misreads.
struct CutReads {
  int found = 0, right = 0, wrong = 0;
};
void cut_reads(bool report, CutReads* on, CutReads* off) {
  const CoreConfig core = home_core_config();
  const CameraModel cam(core.camera, kW, kH);
  HomeMarkerParams hp;
  const auto det_on = std::make_unique<HomeMarkerDetector>(hp);
  hp.point_min_cover = 0;
  const auto det_off = std::make_unique<HomeMarkerDetector>(hp);
  std::vector<unsigned char> img;
  for (int ri = 0; ri < 5; ++ri)
    for (int bi = -1; bi <= 1; ++bi)
      for (int ti = 0; ti < 36; ++ti) {
        Scene sc;
        sc.seed = static_cast<std::uint32_t>(5000 + ri * 200 + ti * 4 + bi);
        place_at(0.0, cam.config().mount.gain, 0.54 + 0.03 * ri, deg_to_rad(12.0 * bi), &sc.cx, &sc.cy);
        sc.th = deg_to_rad(10.0 * ti);
        render(cam, 0.0, sc, &img);
        for (int k = 0; k < 2; ++k) {
          CutReads* c = k == 0 ? on : off;
          HomeMarkerResult r;
          if (!(k == 0 ? det_on : det_off)->detect(img.data(), kW, kH, cam, 0.0, &r)) continue;
          ++c->found;
          if (!r.point_known) continue;
          if (std::fabs(rad_to_deg(wrap_pi(r.point_dir_rad - sc.th))) <= 30.0) {
            ++c->right;
          } else {
            ++c->wrong;
            if (report) std::printf("cut, misread (%s): range %.2f bearing %d turn %d\n", k == 0 ? "shipped" : "cover not asked", 0.54 + 0.03 * ri, 12 * bi, 10 * ti);
          }
        }
      }
}

void cut_centre_line(bool report) {
  CutReads on, off;
  cut_reads(report, &on, &off);
  if (report) std::printf("cut by the bottom edge: found %d, point read right %d wrong %d; line's cover not asked: right %d wrong %d\n", on.found, on.right, on.wrong, off.right, off.wrong);
  check(off.wrong > 0, "the cut scenes hold misreads when the centre line's cover is not asked", off.wrong, 1);
  check(on.wrong == 0, "a cut triangle's point is read right or not at all", on.wrong, 0);
  check(on.found == off.found, "the cover rule leaves the finds as they are", on.found, off.found);
  check(on.right * 100 >= off.right * 95, "and at most 5 % of the right reads are lost to it", on.right, off.right);
}

void negatives() {
  const CoreConfig core = home_core_config();
  const CameraModel cam(core.camera, kW, kH);
  auto det = std::make_unique<HomeMarkerDetector>();
  std::vector<unsigned char> img;
  HomeMarkerResult r;
  const double pan = deg_to_rad(10.0);
  Scene sc;
  place_at(pan, cam.config().mount.gain, 0.95, 0.0, &sc.cx, &sc.cy);

  Scene none = sc;
  none.kind = Scene::kNone;
  render(cam, pan, none, &img);
  det->detect(img.data(), kW, kH, cam, pan, &r);
  check(!r.found, "bare carpet: not found");

  Scene sq = sc;
  sq.kind = Scene::kFilledSquare;
  render(cam, pan, sq, &img);
  det->detect(img.data(), kW, kH, cam, pan, &r);
  check(!r.found, "a filled yellow square (30 cm): not found");

  Scene ft = sc;
  ft.kind = Scene::kFilledTriangle;
  render(cam, pan, ft, &img);
  det->detect(img.data(), kW, kH, cam, pan, &r);
  // KNOWN LIMIT: a filled triangle of this size IS accepted (the outline model fits its edge, and its inside is not told from the centre line
  // at this resolution). The lab has none; the test states the limit rather than hiding it, and the record says so.
  check(r.found, "a filled yellow triangle of the same size is (known limit) accepted, with its point unreadable or not");

  for (double turn : {0.0, 70.0}) {
    Scene ln = sc;
    ln.kind = Scene::kLine;
    ln.th = deg_to_rad(turn);
    render(cam, pan, ln, &img);
    det->detect(img.data(), kW, kH, cam, pan, &r);
    check(!r.found, "a single yellow line (60 cm): not found");
  }

  Scene cu = sc;
  cu.kind = Scene::kCushion;
  render(cam, pan, cu, &img);
  det->detect(img.data(), kW, kH, cam, pan, &r);
  check(!r.found, "a golden cushion above the floor: not found");

  Scene far = sc;
  place_at(pan, cam.config().mount.gain, 1.9, 0.0, &far.cx, &far.cy);
  render(cam, pan, far, &img);
  det->detect(img.data(), kW, kH, cam, pan, &r);
  check(!r.found, "the triangle at 1.9 m (past the range it is read at): not found");

  Scene small = sc;
  small.side_outer = 0.14;
  render(cam, pan, small, &img);
  det->detect(img.data(), kW, kH, cam, pan, &r);
  check(!r.found, "a triangle with 14 cm sides: not found");

  Scene big = sc;
  big.side_outer = 0.60;
  place_at(pan, cam.config().mount.gain, 1.2, 0.0, &big.cx, &big.cy);
  render(cam, pan, big, &img);
  det->detect(img.data(), kW, kH, cam, pan, &r);
  check(!r.found, "a triangle with 60 cm sides: not found");

  // The same triangle in a dark exposure the colour test cannot see: nothing found, and no false place.
  Scene dark = sc;
  dark.gain = 0.2;
  render(cam, pan, dark, &img);
  det->detect(img.data(), kW, kH, cam, pan, &r);
  check(!r.found, "a triangle in a nearly black frame: not found (not guessed)");
}

void allocation() {
  const CoreConfig core = home_core_config();
  const CameraModel cam(core.camera, kW, kH);
  auto det = std::make_unique<HomeMarkerDetector>();
  std::vector<unsigned char> img;
  Scene sc;
  const double pan = deg_to_rad(-20.0);
  place_at(pan, cam.config().mount.gain, 0.95, deg_to_rad(5.0), &sc.cx, &sc.cy);
  sc.th = deg_to_rad(120.0);
  render(cam, pan, sc, &img);
  HomeMarkerResult r;
  det->detect(img.data(), kW, kH, cam, pan, &r);  // (warm-up)
  const std::size_t before = g_allocs;
  for (int i = 0; i < 5; ++i) det->detect(img.data(), kW, kH, cam, pan, &r);
  check(r.found, "the allocation scene has the triangle in it");
  check(g_allocs == before, "detect() allocates nothing", static_cast<double>(g_allocs - before), 0);
}

// ---- the real clips ----
struct ClipStats {
  int frames = 0, found = 0, point = 0, yellow_frames = 0, mask_frames = 0;
  double mx_mean = 0, my_mean = 0, mx_sd = 0, my_sd = 0, range_min = 1e9, range_max = 0, d_min = 1e9, d_max = 0, point_err_max = 0;
};

ClipStats run_clip(GreyDecoder* dec, const char* name) {
  ClipStats st;
  HomeRunOptions opt;
  std::vector<double> mx, my;
  const CoreConfig core = home_core_config();
  const HomeRunSummary sum = home_marker_run(std::string(ROVERSLAM_TESTDATA_DIR) + "/" + name, dec, core, opt, [&](const HomeFrame& f) {
    ++st.frames;
    // Yellow in view, by a test of its own (not the detector's): saturated yellow pixels anywhere in the half-size picture.
    int yellow = 0;
    for (int y = 0; y < f.h; ++y)
      for (int x = 0; x < f.w; ++x) {
        const unsigned char* p = f.rgb + (static_cast<std::size_t>(y) * static_cast<std::size_t>(f.w) + static_cast<std::size_t>(x)) * 3;
        if (p[0] > 150 && p[1] > 110 && p[2] < 70 && p[0] - p[2] > 110) ++yellow;
      }
    if (yellow >= 400) ++st.yellow_frames;
    if (f.res.mask_px >= 100) ++st.mask_frames;  // the detector's own colour test passed 100 pixels or more in the floor rows
    if (!f.res.found) return;
    ++st.found;
    if (f.res.point_known) {
      ++st.point;
      st.point_err_max = std::max(st.point_err_max, std::fabs(rad_to_deg(wrap_pi(f.res.point_dir_rad - f.pred_point_dir))));
    }
    const double th = f.pose.heading;
    mx.push_back(f.pose.x + f.res.fwd_m * std::cos(th) - f.res.left_m * std::sin(th));
    my.push_back(f.pose.y + f.res.fwd_m * std::sin(th) + f.res.left_m * std::cos(th));
    st.range_min = std::min(st.range_min, f.res.range_m);
    st.range_max = std::max(st.range_max, f.res.range_m);
    const double d = std::hypot(f.res.fwd_m - f.pred_fwd, f.res.left_m - f.pred_left);
    st.d_min = std::min(st.d_min, d);
    st.d_max = std::max(st.d_max, d);
  });
  check(sum.ok && sum.frames == 30 && sum.with_pose == 30, (std::string("the clip ") + name + " reads, 30 frames, every one with a pose").c_str(), static_cast<double>(sum.frames), 30);
  const auto mean_sd = [](const std::vector<double>& v, double* m, double* s) {
    *m = 0;
    *s = 0;
    if (v.empty()) return;
    for (double x : v) *m += x;
    *m /= static_cast<double>(v.size());
    for (double x : v) *s += (x - *m) * (x - *m);
    *s = std::sqrt(*s / static_cast<double>(v.size()));
  };
  mean_sd(mx, &st.mx_mean, &st.mx_sd);
  mean_sd(my, &st.my_mean, &st.my_sd);
  return st;
}

// A clip with the triangle in view: found in at least min_found frames; the place the same frame after frame in the map frame (sd under
// max_sd); at the place the whole run's finds put it (the map frame of the pose, which has drifted: the pose's own prediction of the origin is
// d_lo to d_hi away, the drift at home that docs/2026-12-09-home-marker.md reports); the point, where read, within 15 degrees of the pose's south.
void positive(GreyDecoder* dec, const char* name, int min_found, int min_point, double mx, double my, double tol, double max_sd, double d_lo, double d_hi,
              double r_lo, double r_hi) {
  const ClipStats s = run_clip(dec, name);
  std::printf("%s: found %d of %d, point read %d, map place (%.3f, %.3f) sd (%.3f, %.3f), range %.2f to %.2f m, pose's origin %.2f to %.2f m away\n", name, s.found,
              s.frames, s.point, s.mx_mean, s.my_mean, s.mx_sd, s.my_sd, s.range_min, s.range_max, s.d_min, s.d_max);
  const std::string w = name;
  check(s.found >= min_found, (w + ": the triangle is found in enough frames").c_str(), s.found, min_found);
  check(s.point >= min_point, (w + ": the point is read in enough frames").c_str(), s.point, min_point);
  if (s.found == 0) return;
  check(std::hypot(s.mx_mean - mx, s.my_mean - my) <= tol, (w + ": the place in the map frame is where the whole run's finds put it").c_str(),
        std::hypot(s.mx_mean - mx, s.my_mean - my), tol);
  check(s.mx_sd <= max_sd && s.my_sd <= max_sd, (w + ": the place does not move frame to frame").c_str(), std::max(s.mx_sd, s.my_sd), max_sd);
  check(s.range_min >= r_lo && s.range_max <= r_hi, (w + ": the range it was found at").c_str(), s.range_max, r_hi);
  check(s.d_min >= d_lo && s.d_max <= d_hi, (w + ": the pose's origin is as far from the triangle as the drift of that run").c_str(), s.d_max, d_hi);
  check(s.point_err_max <= 15.0, (w + ": the point is where the pose says south, to 15 degrees").c_str(), s.point_err_max, 15.0);
}

// A clip with yellow in view that is not home: nothing found.
void negative(GreyDecoder* dec, const char* name, int min_yellow_frames, int min_mask_frames) {
  const ClipStats s = run_clip(dec, name);
  std::printf("%s: found %d of %d, frames with saturated yellow in view %d, with 100 or more tape-coloured floor-row pixels %d\n", name, s.found, s.frames,
              s.yellow_frames, s.mask_frames);
  const std::string w = name;
  check(s.yellow_frames >= min_yellow_frames, (w + ": yellow is in view").c_str(), s.yellow_frames, min_yellow_frames);
  check(s.mask_frames >= min_mask_frames, (w + ": tape-coloured pixels are in the floor rows").c_str(), s.mask_frames, min_mask_frames);
  check(s.found == 0, (w + ": nothing is found").c_str(), s.found, 0);
}

void real(GreyDecoder* dec) {
  // near: run 3 (002726), 249.3 to 251.3 s, the triangle at 0.9 m with the cushion's chair behind it.
  positive(dec, "real-home-marker-near", 9, 8, -0.90, 0.59, 0.05, 0.03, 0.9, 1.3, 0.85, 0.95);
  // far: run 2 (001645), 252.6 to 254.6 s, at 1.0 to 1.3 m (the centre line is hard to see there).
  positive(dec, "real-home-marker-far", 25, 8, -0.44, -0.08, 0.25, 0.20, 0.2, 0.8, 1.0, 1.31);
  // run4: run 4 (003452), 34.0 to 36.0 s, the triangle at 0.8 m, the pose 1.3 m off.
  positive(dec, "real-home-marker-run4", 17, 17, -0.94, 0.86, 0.05, 0.03, 1.1, 1.5, 0.75, 0.85);
  // Not home: tape on a cardboard box and a board on the carpet (run 3), a tan wooden board (run 4), the chair's cushion (run 3).
  negative(dec, "real-home-marker-none-box", 20, 10);
  negative(dec, "real-home-marker-none-wood", 0, 20);
  negative(dec, "real-home-marker-none-cushion", 20, 0);
}

}  // namespace

int main(int argc, char** argv) {
  const bool report = argc > 1 && std::string(argv[1]) == "--report";
  synthetic(report);
  negatives();
  near_edge(report);
  cut_centre_line(report);
  allocation();
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder tj;
  GreyDecoder* dec = tj.ok() ? static_cast<GreyDecoder*>(&tj) : nullptr;
#elif defined(ROVERSLAM_HAVE_LIBJPEG)
  LibjpegDecoder lj;
  GreyDecoder* dec = &lj;
#else
  GreyDecoder* dec = nullptr;
#endif
  if (dec == nullptr) {
    std::fputs("test_home_marker: no JPEG decoder in this build\n", stderr);
    return 1;
  }
  real(dec);
  if (failures == 0) std::puts("test_home_marker: ok");
  return failures == 0 ? 0 : 1;
}
