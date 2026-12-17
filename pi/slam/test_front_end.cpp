// Test of the camera front end (pi/slam/front_end.hpp) on synthetic image pairs with a known answer:
//   * a textured image shifted sideways by a known number of pixels: the far-field turn is the turn that
//     shift stands for through the focal length, to 0.03 deg, either way round;
//   * a floor rendered through the camera model from a procedural texture, the rover then moved by a
//     known forward, sideways and turn: the fit gives them back (3 mm, 3 mm, 0.1 deg), with the far
//     field above the horizon held still (its turn near zero);
//   * the same frame twice: no motion seen, and a fit of nothing; a blank frame and unrelated frames: no
//     motion is NOT claimed; the points per band; a size change; the same results from two trackers and
//     from every OpenCV thread count.
// Built against the reviewed OpenCV 5.1.0 by pi/slam/CMakeLists.txt; run by `make slam-cv-test`.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "front_end.hpp"
#include "slam_lib.hpp"

namespace {

using namespace rover::slam;

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.6g, want %.6g)\n", what, got, want);
    ++failures;
  }
}
void near(double got, double want, double tol, const char* what) { check(std::fabs(got - want) <= tol, what, got, want); }

constexpr int kW = 324, kH = 243;

// Smooth random texture in image space.
cv::Mat noise_image(int w, int h, std::uint64_t seed) {
  cv::RNG rng(seed);
  cv::Mat n(h, w, CV_8UC1);
  rng.fill(n, cv::RNG::UNIFORM, 0, 256);
  cv::Mat f;
  cv::GaussianBlur(n, f, cv::Size(0, 0), 1.6);
  cv::Mat out;
  f.convertTo(out, CV_8UC1, 6.0, -6.0 * 128 + 128);  // stretch the blurred noise's narrow spread to the range
  return out;
}

// Value noise: a hash on the integer lattice, smooth in between.
double hash01(int x, int y, unsigned seed) {
  unsigned h = static_cast<unsigned>(x) * 374761393u + static_cast<unsigned>(y) * 668265263u + seed * 2246822519u;
  h = (h ^ (h >> 13)) * 1274126177u;
  h ^= h >> 16;
  return static_cast<double>(h & 0xffffffu) / 16777215.0;
}
double lattice(double x, double y, double cell, unsigned seed) {
  const double fx = x / cell, fy = y / cell;
  const int ix = static_cast<int>(std::floor(fx)), iy = static_cast<int>(std::floor(fy));
  double tx = fx - ix, ty = fy - iy;
  tx = tx * tx * (3 - 2 * tx);
  ty = ty * ty * (3 - 2 * ty);
  const double a = hash01(ix, iy, seed), b = hash01(ix + 1, iy, seed), c = hash01(ix, iy + 1, seed), d = hash01(ix + 1, iy + 1, seed);
  return (a * (1 - tx) + b * tx) * (1 - ty) + (c * (1 - tx) + d * tx) * ty;
}
// The floor's texture in metres: three scales, none finer than 8 cm (a pixel is 4 cm of floor at 2 m).
double floor_texture(double x, double y) {
  const double v = 0.5 * lattice(x, y, 0.08, 1) + 0.3 * lattice(x, y, 0.16, 2) + 0.2 * lattice(x, y, 0.32, 3);
  return 30.0 + 195.0 * v;
}

struct Motion {
  double fwd = 0, left = 0, turn_deg = 0;
};

// The picture of a floor (and a still far field above it) after the camera has moved by m from where the
// floor is textured as floor_texture says: pixel a of this picture is the floor point a in the camera's
// frame now, which the frame before saw at R(psi) a + t (rigid_fit.hpp).
cv::Mat render(const CameraModel& cam, const Motion& m, const cv::Mat& far_field) {
  cv::Mat img(kH, kW, CV_8UC1);
  const double psi = deg_to_rad(m.turn_deg), c = std::cos(psi), s = std::sin(psi);
  const double hr = cam.horizon_row();
  for (int v = 0; v < kH; ++v) {
    for (int u = 0; u < kW; ++u) {
      double x, y;
      if (v > hr + 2 && cam.pixel_to_floor(u, v, &x, &y, 30.0)) {
        const double wx = c * x - s * y + m.fwd, wy = s * x + c * y + m.left;
        img.at<std::uint8_t>(v, u) = static_cast<std::uint8_t>(floor_texture(wx, wy));
      } else {
        img.at<std::uint8_t>(v, u) = far_field.at<std::uint8_t>(v, u);
      }
    }
  }
  return img;
}

FrameIn frame_of(const cv::Mat& m, std::int64_t t, std::uint64_t index) {
  FrameIn f;
  f.t_ns = t;
  f.index = index;
  f.grey = m.data;
  f.width = m.cols;
  f.height = m.rows;
  return f;
}

// The synthetic scenes are laid out for a camera 0.28 m up (the first placeholder); the rover's own default
// (0.165 m, measured by hand) puts the floor lower in the picture, which these scenes do not model.
CameraConfig default_camera() {
  CameraConfig c;
  c.height_m = 0.28;
  return c;
}

void test_far_turn() {
  const CameraModel cam(default_camera(), kW, kH);
  const cv::Mat canvas = noise_image(kW + 20, kH, 5);
  for (double shift : {3.0, -3.0, 6.0, 1.5}) {
    // The image content moves right by `shift` px: the camera turned left.
    cv::Mat a = canvas(cv::Rect(10, 0, kW, kH)).clone(), b;
    cv::Mat M = cv::Mat::eye(2, 3, CV_64F);
    M.at<double>(0, 2) = shift;
    cv::warpAffine(a, b, M, a.size(), cv::INTER_CUBIC, cv::BORDER_REFLECT_101);
    CvTracker tr(default_camera());
    TrackerOut o1, o2;
    tr.track(frame_of(a, 0, 0), &o1);
    tr.track(frame_of(b, 66666667, 1), &o2);
    check(!o1.have_prev, "the first frame has no frame before");
    check(o2.have_prev, "the second has");
    check(o2.far_valid, "the far-field turn is found");
    check(o2.far.kept >= 20 && o2.floor.kept >= 20, "with points in both bands", o2.far.kept, 20);
    // The same shift is a smaller turn the further from the axis it is (a bearing is an arctangent): the
    // answer is the median over the columns the points sit in, 10 to 314.
    std::vector<float> per_column;
    for (int u = 10; u <= 314; ++u) per_column.push_back(static_cast<float>(cam.turn_from_shift(u, u + shift)));
    const double want = rad_to_deg(static_cast<double>(median_inplace(per_column.data(), static_cast<int>(per_column.size()))));
    near(rad_to_deg(o2.far_turn_rad), want, 0.03, "the far-field turn is the shift through the focal length");
    near(want, rad_to_deg(cam.turn_from_shift(cam.cx(), cam.cx() + shift)), 0.07 * std::fabs(want), "(and within 7 % of the shift at the axis, to say how much the arctangent matters)");
    check(o2.far_spread_rad < deg_to_rad(0.1), "with little spread", rad_to_deg(o2.far_spread_rad), 0.1);
    check(!o2.no_motion, "a shifted image is not 'no motion'");
    check(o2.median_shift_px > 0.5 * std::fabs(shift), "the median shift says so", o2.median_shift_px, shift);
  }
}

void test_floor_motion() {
  const CameraModel cam(default_camera(), kW, kH);
  const cv::Mat far_field = noise_image(kW, kH, 11);
  struct Case {
    Motion m;
    const char* name;
  };
  const Case cases[] = {{{0.030, 0.000, 0.0}, "straight ahead 3 cm"},
                        {{0.030, 0.010, 1.0}, "3 cm ahead, 1 cm left, 1 deg left"},
                        {{0.020, -0.008, -1.5}, "2 cm ahead, 8 mm right, 1.5 deg right"},
                        {{0.000, 0.000, 2.0}, "a pure turn of 2 deg"},
                        {{-0.025, 0.000, 0.0}, "backwards 2.5 cm"}};
  for (const Case& c : cases) {
    const cv::Mat a = render(cam, Motion(), far_field);
    const cv::Mat b = render(cam, c.m, far_field);
    CvTracker tr(default_camera());
    TrackerOut o1, o2;
    tr.track(frame_of(a, 0, 0), &o1);
    tr.track(frame_of(b, 66666667, 1), &o2);
    std::printf("  %-40s floor kept %3d of %3d, inliers %3d, fwd %+.2f mm, left %+.2f mm, turn %+.3f deg, rms %.2f px; far turn %+.4f deg\n", c.name,
                o2.floor.kept, o2.floor.points, o2.floor_inliers, o2.floor_fwd_m * 1000, o2.floor_left_m * 1000, rad_to_deg(o2.floor_turn_rad),
                o2.floor_rms_px, rad_to_deg(o2.far_turn_rad));
    check(o2.floor_valid, c.name);
    check(o2.floor.kept >= 20, "enough floor points kept", o2.floor.kept, 20);
    check(o2.floor_inliers >= o2.floor_pairs / 2, "most are inliers", o2.floor_inliers, o2.floor_pairs / 2.0);
    // The fit answers in the earlier frame's axes: where the rover moved to. Motion c.m moves the world
    // point a to R a + t in the frame before, which is the rover's displacement t and turn psi.
    near(o2.floor_fwd_m, c.m.fwd, 0.003, "forward within 3 mm");
    near(o2.floor_left_m, c.m.left, 0.003, "sideways within 3 mm");
    near(rad_to_deg(o2.floor_turn_rad), c.m.turn_deg, 0.1, "turn within 0.1 deg");
    check(o2.floor_quality > 0.5, "a good quality", o2.floor_quality, 0.5);
    check(o2.far_valid && std::fabs(rad_to_deg(o2.far_turn_rad)) < 0.02, "the still far field gives no turn", rad_to_deg(o2.far_turn_rad), 0);
    check(!o2.no_motion, "a moving floor is not 'no motion'");
  }
}

// A gyro that has turned the head's pitch at a steady rate: the pitch (content moving down) of `px` pixels over one frame interval.
class SteadyPitch : public RotationSource {
 public:
  SteadyPitch(double px, double focal_px) : rate_(px / focal_px / 0.066666667) {}
  bool rotation_between(std::int64_t t0, std::int64_t t1, double out[3]) const override {
    out[0] = rate_ * static_cast<double>(t1 - t0) * 1e-9;
    out[1] = out[2] = 0;
    return true;
  }
  bool covers(std::int64_t) const override { return true; }
  bool alive(std::int64_t) const override { return true; }

 private:
  double rate_;
};

// The head pitches 3 pixels between two frames while the rover moves 20 mm: the fit without the gyro reads the pitch as forward motion
// (the floor moves down the picture as the rover advances: 3 px is 40 to 90 mm of floor in the band), with the gyro's pitch taken out it
// reads the 20 mm; and a gyro that disagrees with the far field (a spike the picture does not show) is not believed.
void test_pitch_taken_out() {
  CameraConfig cc = default_camera();
  const CameraModel cam(cc, kW, kH);
  const cv::Mat far_field = noise_image(kW, kH, 21);
  const cv::Mat a = render(cam, Motion(), far_field);
  Motion m;
  m.fwd = 0.02;
  const cv::Mat moved = render(cam, m, far_field);
  const double pitch_px = 3.0;
  cv::Mat down, M = cv::Mat::eye(2, 3, CV_64F);
  M.at<double>(1, 2) = pitch_px;  // the content moves down
  cv::warpAffine(moved, down, M, moved.size(), cv::INTER_CUBIC, cv::BORDER_REFLECT_101);

  CvTracker plain(cc);
  TrackerOut op;
  plain.track(frame_of(a, 0, 0), &op);
  plain.track(frame_of(down, 66666667, 1), &op);
  check(!op.fit_pending, "without a gyro the fit is made at once");
  const double err_plain = std::fabs(op.floor_fwd_m - 0.02);

  const SteadyPitch gyro(pitch_px, cam.focal());
  CvTracker withg(cc);
  withg.set_rotation(&gyro);
  TrackerOut o1, o2;
  withg.track(frame_of(a, 0, 0), &o1);
  withg.track(frame_of(down, 66666667, 1), &o2);
  check(o2.fit_pending && !o2.floor_valid && o2.fit_ahead_ns > 0, "with a gyro the fit waits for it");
  withg.finish_fit(&o2);
  check(!o2.fit_pending && o2.floor_valid && o2.rot_source == 1, "and is made, with the gyro's rotation", o2.rot_source, 1);
  near(o2.rot_pitch_rad * cam.focal(), pitch_px, 0.2, "the pitch taken out is the gyro's");
  std::printf("  pitch of 3 px with 20 mm ahead: fit without the gyro %+.1f mm, with it %+.1f mm\n", 1000 * op.floor_fwd_m, 1000 * o2.floor_fwd_m);
  check(err_plain > 0.03, "the pitch alone throws the fit by over 30 mm", err_plain, 0.03);
  near(o2.floor_fwd_m, 0.02, 0.006, "with the gyro's rotation taken out the fit reads the 20 mm (6 mm)");

  // The gyro says 9 px of pitch and the picture 3: the far field wins, and its own shift is what is taken out.
  const SteadyPitch spike(9.0, cam.focal());
  CvTracker bad(cc);
  bad.set_rotation(&spike);
  TrackerOut b1, b2;
  bad.track(frame_of(a, 0, 0), &b1);
  bad.track(frame_of(down, 66666667, 1), &b2);
  bad.finish_fit(&b2);
  check(b2.rot_source == 2, "a gyro the far field contradicts is not believed", b2.rot_source, 2);
  near(b2.floor_fwd_m, 0.02, 0.008, "and the fit uses the far field's pitch instead (8 mm)");
}

// The mounted camera (CameraConfig::mounted, slam_cam_mount = pan) takes the gyro's pitch and roll out too, turned into the camera's frame at
// the head's pan (rover-bot#39, docs/2026-12-09-measured-camera-adopted.md). The IMU is on the body: with the head straight a body pitch is
// the camera's pitch, with the head turned 90 degrees to the left it is the camera's roll about its own axis (the image's right side, the
// body's front, goes up), and the camera's pitch is then none of it. A level mount at pan 0 takes out what the level camera does.
void test_mounted_rotation() {
  CameraConfig lc = default_camera();
  const CameraModel cam(lc, kW, kH);
  CameraConfig mc = lc;
  mc.mounted = true;
  mc.mount = PanMount();
  mc.mount.axis_pitch = mc.mount.axis_roll = mc.mount.mount_pitch = mc.mount.mount_roll = 0;
  mc.mount.gain = 1.0;
  mc.mount.lens_ahead_m = 0;
  mc.mount.pivot_height_m = lc.height_m;
  const cv::Mat far_field = noise_image(kW, kH, 21);
  const cv::Mat a = render(cam, Motion(), far_field);
  Motion m;
  m.fwd = 0.02;
  const cv::Mat moved = render(cam, m, far_field);
  const double pitch_px = 3.0;
  cv::Mat down, M = cv::Mat::eye(2, 3, CV_64F);
  M.at<double>(1, 2) = pitch_px;
  cv::warpAffine(moved, down, M, moved.size(), cv::INTER_CUBIC, cv::BORDER_REFLECT_101);
  const SteadyPitch gyro(pitch_px, cam.focal());

  auto run = [&](const CameraConfig& c, const cv::Mat& second, double pan_rad, TrackerOut* o2) {
    CvTracker t(c);
    t.set_rotation(&gyro);
    TrackerOut o1;
    FrameIn f0 = frame_of(a, 0, 0), f1 = frame_of(second, 66666667, 1);
    f0.pan_valid = f1.pan_valid = true;
    f0.pan_rad = f1.pan_rad = pan_rad;
    t.track(f0, &o1);
    t.track(f1, o2);
    t.finish_fit(o2);
  };
  TrackerOut lv, mt;
  run(lc, down, 0.0, &lv);
  run(mc, down, 0.0, &mt);
  check(mt.mounted && mt.rot_source == 1 && lv.rot_source == 1, "both cameras take the gyro's rotation", mt.rot_source, 1);
  near(mt.rot_pitch_rad * cam.focal(), pitch_px, 0.2, "mounted, head straight: the body's pitch is the camera's");
  near(mt.rot_roll_rad, 0.0, 1e-9, "and no roll");
  near(mt.rot_pitch_rad * cam.focal(), lv.rot_pitch_rad * cam.focal(), 0.02,
       "a level mount at pan 0 takes out what the level camera does (0.02 px: the mean over its points, which the mounted band picks with its own corner threshold)");
  check(mt.floor_valid, "the mounted fit is made", mt.floor_valid, 1);
  near(mt.floor_fwd_m, 0.02, 0.006, "and reads the 20 mm with the pitch taken out (6 mm)");

  // The head turned 90 degrees left; the picture has no pitch in it (the far field agrees with a camera pitch of none), the gyro the body's 3 px.
  TrackerOut side;
  run(mc, moved, kPi / 2, &side);
  check(side.rot_source == 1, "head turned: the gyro is believed (its camera pitch is none, as the far field says)", side.rot_source, 1);
  near(side.rot_pitch_rad, 0.0, 1e-6, "head turned 90 degrees: none of the body's pitch is the camera's pitch");
  near(side.rot_roll_rad * cam.focal(), -pitch_px, 0.2, "it is the camera's roll, the image's right side up");
  std::printf("  mounted: head straight pitch %.2f px, fwd %+.1f mm; head left 90: pitch %.3f px, roll %+.2f px\n", mt.rot_pitch_rad * cam.focal(),
              1000 * mt.floor_fwd_m, side.rot_pitch_rad * cam.focal(), side.rot_roll_rad * cam.focal());
}

void test_still_and_blank() {
  const CameraModel cam(default_camera(), kW, kH);
  const cv::Mat far_field = noise_image(kW, kH, 21);
  const cv::Mat a = render(cam, Motion(), far_field);
  CvTracker tr(default_camera());
  TrackerOut o;
  tr.track(frame_of(a, 0, 0), &o);
  tr.track(frame_of(a, 66666667, 1), &o);
  check(o.no_motion, "the same frame twice is 'no motion'");
  check(o.kept_total >= 40, "on many points", o.kept_total, 40);
  check(o.median_shift_px < 0.01, "the median shift is nothing", o.median_shift_px, 0);
  check(o.floor_valid && std::fabs(o.floor_fwd_m) < 0.0005 && std::fabs(o.floor_left_m) < 0.0005 && std::fabs(rad_to_deg(o.floor_turn_rad)) < 0.02,
        "and the fit is zero");
  check(o.far_valid && std::fabs(rad_to_deg(o.far_turn_rad)) < 0.01, "and so is the far-field turn");

  // A blank frame has no corners: nothing is claimed.
  const cv::Mat blank(kH, kW, CV_8UC1, cv::Scalar(120));
  CvTracker tb(default_camera());
  TrackerOut ob;
  tb.track(frame_of(blank, 0, 0), &ob);
  tb.track(frame_of(blank, 66666667, 1), &ob);
  check(ob.kept_total == 0 && !ob.no_motion, "a blank wall is not 'no motion': there is nothing to see move");
  check(!ob.far_valid && !ob.floor_valid, "and no turn or fit");
  check(ob.far.fresh == 0 && ob.floor.fresh == 0, "no corners are made up");

  // Two unrelated frames: tracks do not survive the way back, and what survives is not still.
  const cv::Mat n1 = noise_image(kW, kH, 31), n2 = noise_image(kW, kH, 32);
  CvTracker tu(default_camera());
  TrackerOut ou;
  tu.track(frame_of(n1, 0, 0), &ou);
  tu.track(frame_of(n2, 66666667, 1), &ou);
  check(!ou.no_motion, "unrelated frames are not 'no motion'");
  check(ou.far.kept + ou.floor.kept < (ou.far.points + ou.floor.points) / 2, "most tracks fail the way back", ou.far.kept + ou.floor.kept, (ou.far.points + ou.floor.points) / 2.0);
}

void test_bands_and_grid() {
  const cv::Mat canvas = noise_image(kW, kH, 41);
  CvTracker tr(default_camera());
  TrackerOut o;
  tr.track(frame_of(canvas, 0, 0), &o);
  const CameraModel& m = tr.model();
  const FrontEndParams& p = tr.params();
  check(o.far.fresh >= 40 && o.floor.fresh >= 40, "a textured frame fills both bands", o.far.fresh, 40);
  check(o.far.fresh + o.floor.fresh == tr.points(), "and the points are the fresh corners", o.far.fresh + o.floor.fresh, tr.points());
  check(tr.points() <= tr.capacity(), "within the capacity", tr.points(), tr.capacity());
  near(m.horizon_row(), 121.5, 1e-9, "the horizon of the default camera");
  // The next frame is the same: the points are kept, and few new ones are needed.
  tr.track(frame_of(canvas, 66666667, 1), &o);
  check(o.far.kept + o.floor.kept >= o.far.points + o.floor.points - 2, "the same frame keeps its points", o.far.kept + o.floor.kept, o.far.points + o.floor.points);
  check(o.far.fresh + o.floor.fresh <= 3, "and needs almost no new corners", o.far.fresh + o.floor.fresh, 3);
  (void)p;
}

void test_size_change() {
  const cv::Mat a = noise_image(kW, kH, 51), b = noise_image(160, 120, 52);
  CvTracker tr(default_camera());
  TrackerOut o;
  tr.track(frame_of(a, 0, 0), &o);
  tr.track(frame_of(a, 66666667, 1), &o);
  check(o.have_prev && tr.reinits() == 0, "same size, no reinit");
  tr.track(frame_of(b, 133333334, 2), &o);
  check(tr.reinits() == 1, "a frame of another size starts the tracker over", static_cast<double>(tr.reinits()), 1);
  check(!o.have_prev, "with no frame before");
  tr.track(frame_of(b, 200000001, 3), &o);
  check(o.have_prev && o.far.kept + o.floor.kept > 0, "and tracks the new size", o.far.kept + o.floor.kept, 1);
  TrackerOut z;
  FrameIn none;
  tr.track(none, &z);
  check(!z.have_prev && z.kept_total == 0, "a frame with no image is ignored");
}

struct Run {
  std::vector<TrackerOut> out;
};

Run run_pairs(int threads) {
  cv::setNumThreads(threads);
  const CameraModel cam(default_camera(), kW, kH);
  const cv::Mat far_field = noise_image(kW, kH, 61);
  CvTracker tr(default_camera());
  Run r;
  Motion m;
  for (int k = 0; k < 6; ++k) {
    m.fwd = 0.012 * k;
    m.turn_deg = 0.4 * k;
    const cv::Mat img = render(cam, m, far_field);
    TrackerOut o;
    tr.track(frame_of(img, 66666667LL * k, static_cast<std::uint64_t>(k)), &o);
    r.out.push_back(o);
  }
  return r;
}

bool same_out(const TrackerOut& a, const TrackerOut& b) {
  return a.far.kept == b.far.kept && a.floor.kept == b.floor.kept && a.far.fresh == b.far.fresh && a.floor.fresh == b.floor.fresh &&
         a.far_turn_rad == b.far_turn_rad && a.floor_fwd_m == b.floor_fwd_m && a.floor_left_m == b.floor_left_m &&
         a.floor_turn_rad == b.floor_turn_rad && a.floor_inliers == b.floor_inliers && a.median_shift_px == b.median_shift_px &&
         a.no_motion == b.no_motion;
}

void test_determinism() {
  const Run base = run_pairs(2);
  const Run again = run_pairs(2);
  bool same = base.out.size() == again.out.size();
  for (std::size_t i = 0; same && i < base.out.size(); ++i) same = same_out(base.out[i], again.out[i]);
  check(same, "two runs give the same numbers exactly");
  for (int threads : {0, 1, 4}) {
    const Run r = run_pairs(threads);
    bool s = r.out.size() == base.out.size();
    for (std::size_t i = 0; s && i < r.out.size(); ++i) s = same_out(base.out[i], r.out[i]);
    check(s, threads == 0 ? "0 OpenCV threads give the same numbers exactly" : threads == 1 ? "1 thread gives the same numbers exactly" : "4 threads give the same numbers exactly");
  }
  cv::setNumThreads(2);
}

// ---- The distance the floor fit reads, summed over a drive, at the lens's real height (rover-bot#226, "why the new head's fit reads short") ----
// A textured floor plane is rendered by a ray cast written here (not the camera model's own functions: a fault in those would otherwise
// cancel), for a lens at `h` m, pitched `pitch_deg` down, f = 632 px at 648 x 486 (316 px here), the drive `step` m a frame, and (optionally)
// a head that nods (the content moving down and up), which the gyro reports and the far field shows.
struct Drive {
  double h = 0.119, pitch_deg = 0, step = 0.01;
  double pitch_amp_px = 0;  // the head nods: the content moves down by amp x sin(2 pi k / period) pixels
  int period = 20;
  int frames = 30;
  // A carpet the camera barely resolves (contrast: the texture's deviation from its mean times this) and what the twin adds to its pictures:
  // a pattern fixed on every frame (grey levels, smoothed [1 2 1] / 4 along each axis) and a noise fresh on each.
  double contrast = 1.0, fixed_std = 0, noise_std = 0;
  double nod_px(int k) const { return pitch_amp_px * std::sin(2.0 * kPi * k / period); }
};

// The gyro of that nod: the rotation between two times is the change of the nod's angle (about the IMU's x, content down positive).
class Nod : public RotationSource {
 public:
  Nod(const Drive& d, double focal_px) : d_(d), f_(focal_px) {}
  bool rotation_between(std::int64_t t0, std::int64_t t1, double out[3]) const override {
    out[0] = (at(t1) - at(t0)) / f_;
    out[1] = out[2] = 0;
    return true;
  }
  bool covers(std::int64_t) const override { return true; }
  bool alive(std::int64_t) const override { return true; }

 private:
  double at(std::int64_t t) const { return d_.pitch_amp_px * std::sin(2.0 * kPi * (static_cast<double>(t) / 66666667.0) / d_.period); }
  Drive d_;
  double f_;
};

struct Reading {
  double fit_m = 0, truth_m = 0;  // over the frames whose floor fit was valid
  int valid = 0, frames = 0;
  int far_pitch = 0;  // frames whose pairs were turned back by the far field's pitch (rot_source 2)
  double sum_ratio() const { return truth_m > 0 ? fit_m / truth_m : 0; }
};

// The texture a carpet could have: the existing three scales (8 cm to 32 cm) plus a finer 2.5 cm one at lower contrast.
double carpet(double x, double y) { return floor_texture(x, y) * 0.85 + 30.0 * lattice(x, y, 0.025, 4); }

// The twin's fixed pattern (sim/rover_twin.py Encoder): normal noise of `std` grey levels smoothed [1 2 1] / 4 along each axis, rescaled to `std`.
cv::Mat fixed_pattern(double std_levels, std::uint64_t seed) {
  cv::RNG rng(seed);
  cv::Mat p(kH, kW, CV_32F);
  rng.fill(p, cv::RNG::NORMAL, 0.0, std_levels);
  cv::Mat kern(1, 3, CV_32F);
  kern.at<float>(0, 0) = 0.25f;
  kern.at<float>(0, 1) = 0.5f;
  kern.at<float>(0, 2) = 0.25f;
  cv::sepFilter2D(p, p, CV_32F, kern, kern, cv::Point(-1, -1), 0, cv::BORDER_REFLECT_101);
  cv::Scalar m, s;
  cv::meanStdDev(p, m, s);
  p *= std_levels / s[0];
  return p;
}

cv::Mat render_ray(const Drive& d, int k, const cv::Mat& far_field, const cv::Mat& pattern, cv::RNG& noise) {
  const double f = 316.0, cx = 0.5 * kW, cy = 0.5 * kH;
  const double pitch = deg_to_rad(d.pitch_deg) - d.nod_px(k) / f;  // down positive; the content moves down as the head pitches up
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  cv::Mat img(kH, kW, CV_8UC1);
  cv::Mat far_k;
  cv::Mat M = cv::Mat::eye(2, 3, CV_64F);
  M.at<double>(1, 2) = d.nod_px(k);
  cv::warpAffine(far_field, far_k, M, far_field.size(), cv::INTER_CUBIC, cv::BORDER_REFLECT_101);
  for (int v = 0; v < kH; ++v) {
    for (int u = 0; u < kW; ++u) {
      const double xn = (u - cx) / f, yn = (v - cy) / f;
      const double wx = cp - sp * yn, wz = -sp - cp * yn;  // the ray (x ahead, z up) of the pixel, the camera pitched `pitch` down
      if (wz < -0.004) {
        const double s = d.h / -wz;
        // The camera is `k * step` further on: the floor point it sees at (x, y) is the texture's at (x + k step, y).
        const double c = carpet(s * wx + k * d.step, s * -xn);
        img.at<std::uint8_t>(v, u) = static_cast<std::uint8_t>(std::min(255.0, std::max(0.0, 110.0 + d.contrast * (c - 110.0))));
      } else {
        img.at<std::uint8_t>(v, u) = far_k.at<std::uint8_t>(v, u);
      }
    }
  }
  if (!pattern.empty() || d.noise_std > 0) {
    cv::Mat fl;
    img.convertTo(fl, CV_32F);
    if (!pattern.empty()) fl += pattern;
    if (d.noise_std > 0) {
      cv::Mat n(kH, kW, CV_32F);
      noise.fill(n, cv::RNG::NORMAL, 0.0, d.noise_std);
      fl += n;
    }
    fl.convertTo(img, CV_8U);
  }
  return img;
}

Reading read_drive(const CameraConfig& cc, const Drive& d, bool with_gyro) {
  const cv::Mat far_field = noise_image(kW, kH, 31);
  const Nod gyro(d, 316.0);
  CvTracker tr(cc);
  if (with_gyro) tr.set_rotation(&gyro);
  Reading r;
  const cv::Mat pattern = d.fixed_std > 0 ? fixed_pattern(d.fixed_std, 1234) : cv::Mat();
  cv::RNG noise(99);
  for (int k = 0; k < d.frames; ++k) {
    const cv::Mat img = render_ray(d, k, far_field, pattern, noise);
    TrackerOut o;
    tr.track(frame_of(img, static_cast<std::int64_t>(k) * 66666667, static_cast<std::uint64_t>(k)), &o);
    if (with_gyro) tr.finish_fit(&o);
    if (k == 0) continue;
    ++r.frames;
    if (o.floor_valid) {
      ++r.valid;
      r.fit_m += o.floor_fwd_m;
      r.truth_m += d.step;
    }
  }
  return r;
}

CameraConfig pan_config(double height, double lens_ahead, double mount_pitch_deg_down) {
  CameraConfig c;
  c.height_m = height;
  c.tilt_deg = mount_pitch_deg_down;
  c.mounted = true;
  c.mount = PanMount();
  c.mount.axis_pitch = c.mount.axis_roll = c.mount.mount_roll = 0;
  c.mount.mount_pitch = deg_to_rad(mount_pitch_deg_down);
  c.mount.gain = 1.0;
  c.mount.lens_ahead_m = lens_ahead;
  c.mount.pivot_height_m = height;
  return c;
}

CameraConfig level_config(double height, double tilt_deg_down) {
  CameraConfig c;
  c.height_m = height;
  c.tilt_deg = tilt_deg_down;
  return c;
}

void test_distance_at_the_lens_height() {
  struct Row {
    const char* name;
    CameraConfig cc;
    Drive d;
    bool gyro;
  };
  Drive nh;  // the new head: 119 mm, level
  Drive nh_pitch = nh;
  nh_pitch.pitch_amp_px = 3.0;  // a nod of 0.54 degrees, up to 0.94 px between two frames
  Drive om;  // the old mast: 165 mm, 4.7 degrees up
  om.h = 0.165;
  om.pitch_deg = -4.7;
  const Row rows[] = {
      {"new head, pan, zero angles", pan_config(0.119, 0.027, 0), nh, false},
      {"new head, level model", level_config(0.119, 0), nh, false},
      {"new head, pan, with the gyro, no pitch", pan_config(0.119, 0.027, 0), nh, true},
      {"new head, pan, head pitching 0.6 px a frame, gyro", pan_config(0.119, 0.027, 0), nh_pitch, true},
      {"new head, level model, same pitch, gyro", level_config(0.119, 0), nh_pitch, true},
      {"old mast, pan, 4.7 up, lens 50 ahead", pan_config(0.165, 0.050, -4.7), om, false},
      {"old mast, level model, 4.7 up", level_config(0.165, -4.7), om, false},
  };
  for (const Row& r : rows) {
    const Reading g = read_drive(r.cc, r.d, r.gyro);
    std::printf("  %-52s fit / truth %.3f over %d of %d frames\n", r.name, g.sum_ratio(), g.valid, g.frames);
    check(g.valid >= g.frames * 8 / 10, "the floor fit is made on most frames", g.valid, g.frames);
    // The code reads the distance a floor of known texture gives it, at the new head's 119 mm as at the old mast's 165 mm, by the pan model
    // as by the level one, with the head nodding (the gyro's pitch taken out): 0.94 to 0.97 here, never the 0.3 the twin's picture gave.
    check(g.sum_ratio() > 0.90 && g.sum_ratio() < 1.05, r.name, g.sum_ratio(), 1.0);
  }
}

// What pulled the twin's new-head fit to 0.18 of the travel was in the picture, not in the code: a pattern that is the same on every frame
// (sim/rover_twin.py --image-fixed 2.3) on a floor the lens sees at a grazing angle with little texture of its own. The front end tracks the
// pattern's corners as points that do not move. The same faint floor without the pattern is read right.
void test_fixed_pattern_pulls_the_fit_down() {
  for (double contrast : {0.10, 0.05}) {
    for (double fixed : {0.0, 0.5, 2.3}) {
      Drive d;
      d.contrast = contrast;
      d.noise_std = 3.0;
      d.fixed_std = fixed;
      const Reading g = read_drive(pan_config(0.119, 0.027, 0), d, false);
      std::printf("  faint floor (contrast %.2f), noise 3, fixed pattern %.1f levels: fit / truth %.3f over %d of %d frames\n", contrast, fixed, g.sum_ratio(), g.valid, g.frames);
      if (fixed == 0.0) check(g.sum_ratio() > 0.8 && g.sum_ratio() < 1.05, "a faint floor without the pattern is read right", g.sum_ratio(), 1.0);
      if (fixed == 2.3) check(g.sum_ratio() < 0.3, "the twin's fixed pattern pulls the same floor's reading to a fraction of the travel", g.sum_ratio(), 0.3);
    }
  }
}

// rover-bot#226 (docs/2026-12-14-new-head-benchmarks.md, "2026-12-17"): with no gyro (or one the picture contradicts) the far field's vertical shift
// is the head's pitch, and the floor pairs are turned back by it. The far points are all above the horizon, so driving ahead moves them up, away
// from the travel's vanishing point, as much more as they are nearer: on the twin's walls the median read 0.008 degrees of "pitch" per mm driven
// and the fit over-read the travel by 0.19 to 0.26 (new head) and 0.38 to 0.46 (old mast). A gyro that says nothing, a textured wall ahead of
// the rover instead of a far field at infinity, and the head nodding or not.
class NoGyro : public RotationSource {
 public:
  bool rotation_between(std::int64_t, std::int64_t, double*) const override { return false; }
  bool covers(std::int64_t) const override { return true; }
  bool alive(std::int64_t) const override { return false; }
};

// The floor of render_ray up to a wall across the travel wall_m ahead of the lens at the start, textured on its face (y across, z up).
cv::Mat render_wall(const Drive& d, int k, double wall_m) {
  const double f = 316.0, cx = 0.5 * kW, cy = 0.5 * kH;
  const double pitch = deg_to_rad(d.pitch_deg) - d.nod_px(k) / f;
  const double cp = std::cos(pitch), sp = std::sin(pitch);
  const double wall = wall_m - k * d.step;
  cv::Mat img(kH, kW, CV_8UC1);
  for (int v = 0; v < kH; ++v) {
    for (int u = 0; u < kW; ++u) {
      const double xn = (u - cx) / f, yn = (v - cy) / f;
      const double wx = cp - sp * yn, wz = -sp - cp * yn;
      double c = 110.0;
      if (wz < -0.004 && d.h / -wz * wx < wall) {
        const double s = d.h / -wz;
        c = carpet(s * wx + k * d.step, s * -xn);
      } else if (wx > 1e-3) {
        const double s = wall / wx;
        c = carpet(s * -xn + 7.0, d.h + s * wz + 3.0);  // the wall's own texture (the carpet's recipe elsewhere on it)
      }
      img.at<std::uint8_t>(v, u) = static_cast<std::uint8_t>(std::min(255.0, std::max(0.0, c)));
    }
  }
  return img;
}

Reading read_wall_drive(const CameraConfig& cc, const Drive& d, double wall_m, bool derotate, bool parallax) {
  FrontEndParams prm;
  prm.derotate = derotate;
  prm.far_pitch_parallax = parallax;
  const NoGyro none;
  CvTracker tr(cc, prm);
  tr.set_rotation(&none);
  Reading r;
  for (int k = 0; k < d.frames; ++k) {
    const cv::Mat img = render_wall(d, k, wall_m);
    TrackerOut o;
    tr.track(frame_of(img, static_cast<std::int64_t>(k) * 66666667, static_cast<std::uint64_t>(k)), &o);
    tr.finish_fit(&o);
    if (k == 0) continue;
    ++r.frames;
    if (o.rot_source == 2) ++r.far_pitch;
    if (o.floor_valid) {
      ++r.valid;
      r.fit_m += o.floor_fwd_m;
      r.truth_m += d.step;
    }
  }
  return r;
}

void test_far_pitch_without_the_travel() {
  Drive nh;
  Drive om;
  om.h = 0.165;
  om.pitch_deg = -4.7;
  struct Cam {
    const char* name;
    CameraConfig cc;
    Drive d;
  };
  const Cam cams[] = {{"new head", pan_config(0.114, 0.027, 0), nh}, {"old mast", pan_config(0.165, 0.050, -4.7), om}};
  for (const Cam& c : cams) {
    const double wall = 1.6;  // 1.6 m ahead at the start, 1.3 m at the end: beyond both floor bands
    const Reading plain = read_wall_drive(c.cc, c.d, wall, false, false);
    const Reading median = read_wall_drive(c.cc, c.d, wall, true, false);
    const Reading fitted = read_wall_drive(c.cc, c.d, wall, true, true);
    Drive nod = c.d;
    nod.pitch_amp_px = 3.0;
    const Reading nod_plain = read_wall_drive(c.cc, nod, wall, false, true);
    const Reading nod_median = read_wall_drive(c.cc, nod, wall, true, false);
    const Reading nod_fitted = read_wall_drive(c.cc, nod, wall, true, true);
    std::printf("  %s, no gyro, a wall %.1f m ahead: fit / truth: not turned back %.3f, by the far field's median %.3f, by its pitch without the travel %.3f;"
                " nodding 3 px: %.3f, %.3f, %.3f\n", c.name, wall, plain.sum_ratio(), median.sum_ratio(), fitted.sum_ratio(), nod_plain.sum_ratio(),
                nod_median.sum_ratio(), nod_fitted.sum_ratio());
    check(fitted.valid >= fitted.frames * 8 / 10 && nod_fitted.valid >= nod_fitted.frames * 8 / 10, "the floor fit is made on most frames", fitted.valid, fitted.frames);
    check(fitted.far_pitch >= fitted.frames * 8 / 10 && median.far_pitch >= median.frames * 8 / 10, "the far field gives the pitch on most frames", fitted.far_pitch, fitted.frames);
    check(median.sum_ratio() > plain.sum_ratio() + 0.08, "the travel's parallax taken for a pitch over-reads the travel", median.sum_ratio(), plain.sum_ratio() + 0.08);
    near(fitted.sum_ratio(), plain.sum_ratio(), 0.03, "the far field's pitch without the travel reads as the fit not turned back (3 points)");
    check(nod_fitted.sum_ratio() > 0.90 && nod_fitted.sum_ratio() < 1.05, "and with the head nodding it takes the nod out and reads the travel", nod_fitted.sum_ratio(), 1.0);
    check(nod_median.sum_ratio() > nod_fitted.sum_ratio() + 0.08, "where the median over-reads it", nod_median.sum_ratio(), nod_fitted.sum_ratio() + 0.08);
  }
}

}  // namespace

int main() {
  cv::setNumThreads(2);
  test_far_pitch_without_the_travel();
  test_distance_at_the_lens_height();
  test_fixed_pattern_pulls_the_fit_down();
  test_far_turn();
  test_floor_motion();
  test_pitch_taken_out();
  test_mounted_rotation();
  test_still_and_blank();
  test_bands_and_grid();
  test_size_change();
  test_determinism();
  if (failures != 0) {
    std::fprintf(stderr, "test_front_end: %d failures\n", failures);
    return 1;
  }
  std::puts("test_front_end: ok");
  return 0;
}
