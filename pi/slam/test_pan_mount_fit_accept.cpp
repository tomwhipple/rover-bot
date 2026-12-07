// Acceptance test of pi/slam/pan_mount_fit.hpp, written from the specification alone: an independent reference for
// the residuals (the rotation matrices typed out from their definitions), an independent check that the solution is
// a stationary point of the cost (gradient by central differences with another step), the sigmas against an
// independently built J^T J and against the scatter of the estimates over hundreds of noise seeds, random truths,
// bad starts, near-degenerate sweeps, heading wrap, refusals that leave the output alone, and a check that the fit
// never loops and never returns non-finite values. Plain main, no framework.
#include <cfloat>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "pan_mount.hpp"
#include "pan_mount_fit.hpp"

namespace {

using rover::slam::MountFit;
using rover::slam::MountSample;
using rover::slam::PanMount;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    if (failures < 100000) std::fprintf(stderr, "FAIL: %s (got %.12g, want %.12g)\n", what, got, want);
    ++failures;
  }
}
void near(double got, double want, double tol, const char* what) { check(std::fabs(got - want) <= tol, what, got, want); }

const double kPiRef = 3.14159265358979323846;
double rad(double d) { return d * kPiRef / 180.0; }
double wrap_ref(double x) {
  while (x > kPiRef) x -= 2 * kPiRef;
  while (x < -kPiRef) x += 2 * kPiRef;
  return x;
}

// ---- the reference: rotations typed from their definitions ---------------------------------------------------------
struct RM {
  double a[3][3];
};
RM mul(const RM& x, const RM& y) {
  RM r;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r.a[i][j] = x.a[i][0] * y.a[0][j] + x.a[i][1] * y.a[1][j] + x.a[i][2] * y.a[2][j];
  return r;
}
RM Rx(double t) {
  const double c = std::cos(t), s = std::sin(t);
  return RM{{{1, 0, 0}, {0, c, -s}, {0, s, c}}};
}
RM Ry(double t) {
  const double c = std::cos(t), s = std::sin(t);
  return RM{{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}};
}
RM Rz(double t) {
  const double c = std::cos(t), s = std::sin(t);
  return RM{{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}};
}
struct Att {
  double pitch, roll, heading;
};
Att ref_att(const double p[5], double pan) {
  RM r = Ry(p[0]);
  r = mul(r, Rx(p[1]));
  r = mul(r, Rz(p[4] * pan));
  r = mul(r, Ry(p[2]));
  r = mul(r, Rx(p[3]));
  Att a;
  a.pitch = -std::asin(std::fmax(-1.0, std::fmin(1.0, r.a[2][0])));
  a.heading = std::atan2(r.a[1][0], r.a[0][0]);
  a.roll = std::atan2(r.a[2][1], r.a[2][2]);
  return a;
}
// the residual vector over all samples, in order
std::size_t ref_resid(const MountSample* s, std::size_t n, const double p[5], double* r) {
  std::size_t m = 0;
  for (std::size_t i = 0; i < n; ++i) {
    const Att a = ref_att(p, s[i].pan);
    r[m++] = a.pitch - s[i].pitch_down;
    r[m++] = a.roll - s[i].roll;
    if (s[i].has_heading) r[m++] = wrap_ref(a.heading - s[i].heading);
  }
  return m;
}
double ref_cost(const MountSample* s, std::size_t n, const double p[5]) {
  static double r[3000];
  const std::size_t m = ref_resid(s, n, p, r);
  double c = 0;
  for (std::size_t i = 0; i < m; ++i) c += r[i] * r[i];
  return c;
}

struct Rnd {
  std::uint64_t s;
  explicit Rnd(std::uint64_t seed) : s(seed * 2654435761ULL + 88172645463325252ULL) {}
  double u01() {
    s ^= s >> 12;
    s ^= s << 25;
    s ^= s >> 27;
    const std::uint64_t r = s * 2685821657736338717ULL;
    return (static_cast<double>(r >> 11) + 0.5) / 9007199254740992.0;
  }
  double range(double lo, double hi) { return lo + (hi - lo) * u01(); }
  double gauss() { return std::sqrt(-2.0 * std::log(u01())) * std::cos(2.0 * kPiRef * u01()); }
};

const double kTruth[5] = {rad(-1.8), rad(0.2), rad(-2.9), rad(2.0), 1.016};

// n samples with pans evenly from lo to hi (radians), noise sd in radians
std::size_t make_samples(MountSample* out, std::size_t n, const double p[5], double lo, double hi, double noise,
                         bool heading, Rnd* r) {
  for (std::size_t i = 0; i < n; ++i) {
    MountSample s;
    s.pan = n == 1 ? lo : lo + (hi - lo) * static_cast<double>(i) / static_cast<double>(n - 1);
    const Att a = ref_att(p, s.pan);
    s.pitch_down = a.pitch + (noise > 0 ? noise * r->gauss() : 0.0);
    s.roll = a.roll + (noise > 0 ? noise * r->gauss() : 0.0);
    s.heading = wrap_ref(a.heading + (noise > 0 ? noise * r->gauss() : 0.0));
    s.has_heading = heading;
    out[i] = s;
  }
  return n;
}

void sentinel(MountFit* f) {
  *f = MountFit();
  f->mount.axis_pitch = 777;
  f->mount.gain = 888;
  f->rms_rad = 999;
  f->iterations = -5;
  f->sigma[2] = 555;
  f->gain_fitted = true;
}
bool untouched(const MountFit& f) {
  return f.mount.axis_pitch == 777 && f.mount.gain == 888 && f.rms_rad == 999 && f.iterations == -5 && f.sigma[2] == 555 &&
         f.gain_fitted;
}
bool fit_finite(const MountFit& f) {
  const double* v[] = {&f.mount.axis_pitch, &f.mount.axis_roll, &f.mount.mount_pitch, &f.mount.mount_roll, &f.mount.gain,
                       &f.rms_rad, &f.sigma[0], &f.sigma[1], &f.sigma[2], &f.sigma[3], &f.sigma[4]};
  for (const double* x : v)
    if (!std::isfinite(*x)) return false;
  return f.sigma[0] >= 0 && f.sigma[1] >= 0 && f.sigma[2] >= 0 && f.sigma[3] >= 0 && f.sigma[4] >= 0 && f.rms_rad >= 0;
}
void params_of(const MountFit& f, double p[5]) {
  p[0] = f.mount.axis_pitch;
  p[1] = f.mount.axis_roll;
  p[2] = f.mount.mount_pitch;
  p[3] = f.mount.mount_roll;
  p[4] = f.mount.gain;
}

// ---- independent derived quantities --------------------------------------------------------------------------------
// gradient of the cost by central differences with step h (over the k fitted parameters)
void ref_grad(const MountSample* s, std::size_t n, const double p[5], int k, double h, double g[5]) {
  for (int j = 0; j < 5; ++j) g[j] = 0;
  for (int j = 0; j < k; ++j) {
    double a[5], b[5];
    for (int q = 0; q < 5; ++q) a[q] = b[q] = p[q];
    a[j] += h;
    b[j] -= h;
    g[j] = (ref_cost(s, n, a) - ref_cost(s, n, b)) / (2 * h);
  }
}
double norm5(const double g[5]) {
  double s = 0;
  for (int i = 0; i < 5; ++i) s += g[i] * g[i];
  return std::sqrt(s);
}
// sigma by an independently built J^T J (step 1e-5, built column by column over the residual vector) and a plain
// Gauss-Jordan inverse
bool ref_sigma(const MountSample* s, std::size_t n, const double p[5], int k, double out[5]) {
  static double r0[3000], rp[3000], rm[3000];
  static double J[5][3000];
  const std::size_t m = ref_resid(s, n, p, r0);
  for (int j = 0; j < k; ++j) {
    double a[5], b[5];
    for (int q = 0; q < 5; ++q) a[q] = b[q] = p[q];
    a[j] += 1e-5;
    b[j] -= 1e-5;
    ref_resid(s, n, a, rp);
    ref_resid(s, n, b, rm);
    for (std::size_t i = 0; i < m; ++i) J[j][i] = (rp[i] - rm[i]) / 2e-5;
  }
  double N[5][10];
  for (int a = 0; a < k; ++a)
    for (int b = 0; b < k; ++b) {
      double acc = 0;
      for (std::size_t i = 0; i < m; ++i) acc += J[a][i] * J[b][i];
      N[a][b] = acc;
      N[a][k + b] = a == b ? 1.0 : 0.0;
    }
  for (int c = 0; c < k; ++c) {
    int piv = c;
    for (int r = c + 1; r < k; ++r)
      if (std::fabs(N[r][c]) > std::fabs(N[piv][c])) piv = r;
    if (std::fabs(N[piv][c]) < 1e-14) return false;
    for (int q = 0; q < 2 * k; ++q) {
      const double t = N[c][q];
      N[c][q] = N[piv][q];
      N[piv][q] = t;
    }
    const double d = N[c][c];
    for (int q = 0; q < 2 * k; ++q) N[c][q] /= d;
    for (int r = 0; r < k; ++r) {
      if (r == c) continue;
      const double f = N[r][c];
      for (int q = 0; q < 2 * k; ++q) N[r][q] -= f * N[c][q];
    }
  }
  double cost = 0;
  for (std::size_t i = 0; i < m; ++i) cost += r0[i] * r0[i];
  const double s2 = cost / static_cast<double>(m - static_cast<std::size_t>(k));
  for (int i = 0; i < 5; ++i) out[i] = 0;
  for (int i = 0; i < k; ++i) out[i] = std::sqrt(s2 * N[i][k + i]);
  return true;
}

// ---- tests --------------------------------------------------------------------------------------------------------
void test_exact() {
  Rnd r(1);
  static MountSample s[40];
  const std::size_t n = make_samples(s, 25, kTruth, rad(-60), rad(60), 0, true, &r);
  PanMount start;
  MountFit f;
  check(rover::slam::fit_pan_mount(s, n, start, &f), "exact fit with headings");
  double p[5];
  params_of(f, p);
  for (int i = 0; i < 5; ++i) near(p[i], kTruth[i], 1e-7, "exact value");
  check(f.rms_rad < 1e-9 && f.gain_fitted && f.iterations >= 1 && f.iterations <= 50, "exact: rms, gain_fitted, iterations");
  check(fit_finite(f), "exact: finite");

  for (std::size_t i = 0; i < n; ++i) s[i].has_heading = false;
  PanMount st2;
  st2.gain = kTruth[4];
  check(rover::slam::fit_pan_mount(s, n, st2, &f), "exact fit without headings");
  params_of(f, p);
  for (int i = 0; i < 4; ++i) near(p[i], kTruth[i], 1e-6, "no-heading value");
  check(!f.gain_fitted && f.sigma[4] == 0 && f.mount.gain == kTruth[4], "no heading: gain fixed, sigma 0");
  // lens and height are copied from the start
  PanMount st3;
  st3.gain = kTruth[4];
  st3.lens_ahead_m = 0.0777;
  st3.pivot_height_m = 0.1234;
  check(rover::slam::fit_pan_mount(s, n, st3, &f), "fit with lens and height");
  check(f.mount.lens_ahead_m == 0.0777 && f.mount.pivot_height_m == 0.1234, "lens and height copied from the start");
}

void test_stationary_and_sigma_noisy() {
  int bad_stat = 0, n = 0;
  double worst_sig = 0;
  for (int seed = 1; seed <= 60; ++seed) {
    Rnd r(1000 + static_cast<std::uint64_t>(seed));
    static MountSample s[200];
    const bool heading = seed % 3 != 0;
    const std::size_t m = make_samples(s, 200, kTruth, rad(-60), rad(60), rad(0.2), heading, &r);
    PanMount start;
    if (!heading) start.gain = kTruth[4];
    MountFit f;
    check(rover::slam::fit_pan_mount(s, m, start, &f), "noisy fit");
    if (!fit_finite(f)) {
      check(false, "noisy fit finite");
      continue;
    }
    ++n;
    const int k = heading ? 5 : 4;
    double p[5];
    params_of(f, p);
    // stationary: the gradient at the solution is tiny against the gradient a 0.01 rad step away
    double g0[5], g1[5], q[5];
    ref_grad(s, m, p, k, 1e-5, g0);
    for (int i = 0; i < 5; ++i) q[i] = p[i] + (i < k ? 0.01 : 0);
    ref_grad(s, m, q, k, 1e-5, g1);
    if (norm5(g0) > 1e-4 * norm5(g1)) {
      ++bad_stat;
      std::fprintf(stderr, "seed %d: |g| at the solution %.3g vs %.3g away\n", seed, norm5(g0), norm5(g1));
    }
    // the cost at the solution is not beaten by small perturbations
    const double c0 = ref_cost(s, m, p);
    for (int i = 0; i < k; ++i)
      for (int sgn = -1; sgn <= 1; sgn += 2) {
        for (int j = 0; j < 5; ++j) q[j] = p[j];
        q[i] += sgn * 1e-4;
        check(ref_cost(s, m, q) >= c0 * (1 - 1e-12), "the solution is a local minimum of the cost");
      }
    // rms
    std::size_t mm = heading ? 3 * m : 2 * m;
    near(f.rms_rad, std::sqrt(c0 / static_cast<double>(mm)), 1e-9 * f.rms_rad + 1e-15, "rms is sqrt(cost/m)");
    // sigma against the independent J^T J
    double rs[5];
    check(ref_sigma(s, m, p, k, rs), "reference sigma");
    for (int i = 0; i < k; ++i) {
      const double rel = std::fabs(f.sigma[i] - rs[i]) / rs[i];
      worst_sig = std::fmax(worst_sig, rel);
      check(rel < 1e-3, "sigma matches an independent J^T J", f.sigma[i], rs[i]);
    }
    if (!heading) check(f.sigma[4] == 0, "fixed gain: sigma 0");
    // and the noise level is what was put in
    check(f.rms_rad > rad(0.15) && f.rms_rad < rad(0.25), "rms near the noise", f.rms_rad, rad(0.2));
  }
  std::printf("noisy: %d fits, %d non-stationary, worst sigma difference to the independent J^T J %.2g\n", n, bad_stat, worst_sig);
  check(bad_stat == 0, "solutions are stationary points", bad_stat, 0);
}

// The sigmas against the scatter of the estimates over many noise seeds
void test_sigma_scatter() {
  const int seeds = 400;
  static double est[400][5];
  double mean_sig[5] = {0, 0, 0, 0, 0};
  int within1 = 0, within2 = 0, total = 0;
  static MountSample s[60];
  for (int sd = 0; sd < seeds; ++sd) {
    Rnd r(50000 + static_cast<std::uint64_t>(sd));
    const std::size_t m = make_samples(s, 60, kTruth, rad(-50), rad(50), rad(0.3), true, &r);
    PanMount start;
    MountFit f;
    check(rover::slam::fit_pan_mount(s, m, start, &f), "scatter: fit");
    double p[5];
    params_of(f, p);
    for (int i = 0; i < 5; ++i) {
      est[sd][i] = p[i];
      mean_sig[i] += f.sigma[i] / seeds;
      const double z = std::fabs(p[i] - kTruth[i]) / f.sigma[i];
      ++total;
      if (z <= 1) ++within1;
      if (z <= 2) ++within2;
    }
  }
  for (int i = 0; i < 5; ++i) {
    double mu = 0, var = 0;
    for (int sd = 0; sd < seeds; ++sd) mu += est[sd][i] / seeds;
    for (int sd = 0; sd < seeds; ++sd) var += (est[sd][i] - mu) * (est[sd][i] - mu) / (seeds - 1);
    const double sdv = std::sqrt(var);
    std::printf("scatter param %d: empirical sd %.4g, mean reported sigma %.4g (ratio %.3f), bias %.2g\n", i, sdv, mean_sig[i],
                mean_sig[i] / sdv, mu - kTruth[i]);
    check(mean_sig[i] / sdv > 0.85 && mean_sig[i] / sdv < 1.18, "reported sigma matches the scatter of the estimates", mean_sig[i] / sdv, 1);
    check(std::fabs(mu - kTruth[i]) < 0.2 * sdv, "no bias", mu - kTruth[i], 0);
  }
  const double f1 = static_cast<double>(within1) / total, f2 = static_cast<double>(within2) / total;
  std::printf("scatter: %.3f within 1 sigma, %.3f within 2 sigma\n", f1, f2);
  check(f1 > 0.62 && f1 < 0.74, "about 68 % within one sigma", f1, 0.68);
  check(f2 > 0.92 && f2 < 0.98, "about 95 % within two sigma", f2, 0.95);
}

void test_random_truths() {
  Rnd r(424242);
  int bad = 0;
  double worst = 0;
  for (int it = 0; it < 1000; ++it) {
    double t[5];
    for (int i = 0; i < 4; ++i) t[i] = r.range(-0.15, 0.15);
    t[4] = r.range(0.95, 1.05);
    static MountSample s[15];
    // 15 pans spanning at least 1.5 rad, random positions
    const double lo = r.range(-1.2, -0.75), hi = lo + r.range(1.5, 2.2);
    for (int i = 0; i < 15; ++i) {
      MountSample q;
      q.pan = i == 0 ? lo : (i == 14 ? hi : r.range(lo, hi));
      const Att a = ref_att(t, q.pan);
      q.pitch_down = a.pitch;
      q.roll = a.roll;
      q.heading = a.heading;
      q.has_heading = true;
      s[i] = q;
    }
    PanMount start;
    MountFit f;
    if (!rover::slam::fit_pan_mount(s, 15, start, &f)) {
      ++bad;
      continue;
    }
    double p[5];
    params_of(f, p);
    double e = 0;
    for (int i = 0; i < 5; ++i) e = std::fmax(e, std::fabs(p[i] - t[i]));
    worst = std::fmax(worst, e);
    if (e > 1e-6) ++bad;
  }
  std::printf("random truths: %d bad of 1000, worst error %.3g\n", bad, worst);
  check(bad == 0, "1000 random truths recovered to 1e-6 from a zero start", bad, 0);
}

// Wide starts on exact data: a result is either false or a point where the cost is stationary; never non-finite;
// moderate starts always find the truth.
void test_bad_starts() {
  Rnd r(99);
  static MountSample s[30];
  make_samples(s, 30, kTruth, rad(-60), rad(60), 0, true, &r);
  int ok_wide = 0, false_wide = 0, local_min = 0, nonconv_wrongly = 0;
  for (int it = 0; it < 600; ++it) {
    const double spread = it < 300 ? 0.3 : 2.0;
    PanMount st;
    st.axis_pitch = r.range(-spread, spread);
    st.axis_roll = r.range(-spread, spread);
    st.mount_pitch = r.range(-spread, spread);
    st.mount_roll = r.range(-spread, spread);
    st.gain = r.range(1.0 - spread * 0.15, 1.0 + spread * 0.15);
    MountFit f;
    sentinel(&f);
    const bool ok = rover::slam::fit_pan_mount(s, 30, st, &f);
    if (!ok) {
      check(untouched(f), "bad start: refusal leaves the output untouched");
      if (it < 300) ++nonconv_wrongly;
      ++false_wide;
      continue;
    }
    check(fit_finite(f), "bad start: finite result");
    check(f.iterations >= 1 && f.iterations <= 50, "bad start: iterations within 50", f.iterations, 50);
    double p[5];
    params_of(f, p);
    if (f.rms_rad < 1e-8) {
      ++ok_wide;
      // equal cost 0 means the same attitudes at the sampled pans
      if (it < 300) {
        for (int i = 0; i < 5; ++i) near(p[i], kTruth[i], 1e-6, "moderate start finds the truth");
      }
    } else {
      ++local_min;
      // a reported success must be a stationary point
      double g0[5], g1[5], q[5];
      ref_grad(s, 30, p, 5, 1e-5, g0);
      for (int i = 0; i < 5; ++i) q[i] = p[i] + 0.01;
      ref_grad(s, 30, q, 5, 1e-5, g1);
      check(norm5(g0) <= 1e-3 * norm5(g1), "a returned fit that is not the truth must at least be stationary", norm5(g0), norm5(g1));
      if (it < 300) check(false, "a moderate start ended in a local minimum", f.rms_rad, 0);
    }
  }
  std::printf("bad starts: %d reached zero cost, %d refused, %d local minima (of 600; first 300 within 0.3 rad, rest within 2 rad)\n",
              ok_wide, false_wide, local_min);
  check(nonconv_wrongly == 0, "moderate starts are never refused", nonconv_wrongly, 0);
}

void test_degenerate_sweeps() {
  Rnd r(7);
  int refused = 0, accepted = 0;
  for (int it = 0; it < 400; ++it) {
    const double span = r.range(0.29, 0.45);
    const std::size_t n = 4 + static_cast<std::size_t>(r.u01() * 20);
    static MountSample s[40];
    const double centre = r.range(-1.5, 1.5);
    make_samples(s, n, kTruth, centre - span / 2, centre + span / 2, it % 2 ? rad(0.2) : 0.0, it % 3 != 0, &r);
    PanMount start;
    MountFit f;
    sentinel(&f);
    const bool ok = rover::slam::fit_pan_mount(s, n, start, &f);
    if (span < 0.3) {
      check(!ok && untouched(f), "span under 0.3 refused");
      continue;
    }
    if (!ok) {
      ++refused;
      check(untouched(f), "degenerate: refusal leaves the output untouched");
    } else {
      ++accepted;
      check(fit_finite(f), "degenerate: finite result and sigmas");
      check(f.iterations >= 1 && f.iterations <= 50, "degenerate: iterations within 50", f.iterations, 50);
    }
  }
  // two distinct pans only, many samples
  {
    static MountSample s[20];
    for (int i = 0; i < 20; ++i) {
      s[i].pan = i % 2 ? 0.2 : -0.2;
      const Att a = ref_att(kTruth, s[i].pan);
      s[i].pitch_down = a.pitch;
      s[i].roll = a.roll;
      s[i].has_heading = false;
    }
    PanMount start;
    MountFit f;
    sentinel(&f);
    const bool ok = rover::slam::fit_pan_mount(s, 20, start, &f);
    if (ok) check(fit_finite(f), "two pans only: finite");
    else check(untouched(f), "two pans only: untouched on refusal");
  }
  // all samples identical in pitch/roll at a spread of pans (a constant: the axis terms cannot be separated)
  {
    static MountSample s[10];
    for (int i = 0; i < 10; ++i) {
      s[i].pan = -1.0 + 0.2 * i;
      s[i].pitch_down = 0.05;
      s[i].roll = 0.02;
      s[i].has_heading = false;
    }
    PanMount start;
    MountFit f;
    sentinel(&f);
    const bool ok = rover::slam::fit_pan_mount(s, 10, start, &f);
    if (ok) check(fit_finite(f), "constant attitudes: finite");
    else check(untouched(f), "constant attitudes: untouched on refusal");
  }
  std::printf("degenerate sweeps: %d refused, %d accepted\n", refused, accepted);
}

void test_refusals() {
  Rnd r(5);
  static MountSample s[30];
  make_samples(s, 30, kTruth, rad(-60), rad(60), 0, true, &r);
  PanMount start;
  MountFit f;
  sentinel(&f);
  check(!rover::slam::fit_pan_mount(s, 3, start, &f) && untouched(f), "3 samples");
  check(!rover::slam::fit_pan_mount(nullptr, 0, start, &f) && untouched(f), "n == 0, null pointer");
  check(!rover::slam::fit_pan_mount(nullptr, 5, start, &f) && untouched(f), "null pointer with n > 0");
  check(!rover::slam::fit_pan_mount(s, 0, start, &f) && untouched(f), "n == 0");
  {
    static MountSample q[10];
    for (int i = 0; i < 10; ++i) q[i] = s[0];
    check(!rover::slam::fit_pan_mount(q, 10, start, &f) && untouched(f), "all pans equal");
    for (int i = 0; i < 10; ++i) q[i].pan = s[0].pan + 0.2999 * i / 9.0;
    check(!rover::slam::fit_pan_mount(q, 10, start, &f) && untouched(f), "pans spanning 0.2999 rad");
    for (int i = 0; i < 10; ++i) q[i].pan = s[0].pan + 0.2 * i / 9.0;
    check(!rover::slam::fit_pan_mount(q, 10, start, &f) && untouched(f), "pans spanning 0.2 rad");
  }
  {
    MountSample q[30];
    for (int i = 0; i < 30; ++i) q[i] = s[i];
    q[7].pitch_down = std::nan("");
    check(!rover::slam::fit_pan_mount(q, 30, start, &f) && untouched(f), "NaN pitch");
    q[7] = s[7];
    q[7].roll = HUGE_VAL;
    check(!rover::slam::fit_pan_mount(q, 30, start, &f) && untouched(f), "infinite roll");
    q[7] = s[7];
    q[7].pan = std::nan("");
    check(!rover::slam::fit_pan_mount(q, 30, start, &f) && untouched(f), "NaN pan");
    q[7] = s[7];
    q[7].heading = std::nan("");
    check(!rover::slam::fit_pan_mount(q, 30, start, &f) && untouched(f), "NaN heading used");
    q[7].has_heading = false;  // the heading is not used: a NaN there is not an input
    MountFit g;
    check(rover::slam::fit_pan_mount(q, 30, start, &g), "NaN in an unused heading is not an input");
  }
  {
    PanMount bad = start;
    bad.axis_roll = HUGE_VAL;
    check(!rover::slam::fit_pan_mount(s, 30, bad, &f) && untouched(f), "infinite start");
    bad = start;
    bad.gain = std::nan("");
    check(!rover::slam::fit_pan_mount(s, 30, bad, &f) && untouched(f), "NaN start gain");
    bad = start;
    bad.mount_pitch = -HUGE_VAL;
    check(!rover::slam::fit_pan_mount(s, 30, bad, &f) && untouched(f), "-inf start");
  }
  // a null out must be a refusal, not a crash
#ifndef ACC_SKIP_NULL_OUT  // (the model's header stores through it: found by the first run, then skipped to see the rest)
  check(!rover::slam::fit_pan_mount(s, 30, start, nullptr), "null out");
#endif
  // exactly 4 samples with a wide span is enough
  {
    MountFit g;
    sentinel(&g);
    const bool ok = rover::slam::fit_pan_mount(s, 4, start, &g);
    if (ok) check(fit_finite(g), "4 samples: finite");
    else check(untouched(g), "4 samples: untouched on refusal");
  }
  // the gain's rule: fewer than 3 samples with a heading, or headings over a span under 0.2 rad: fixed gain
  {
    static MountSample q[30];
    for (int i = 0; i < 30; ++i) {
      q[i] = s[i];
      q[i].has_heading = false;
    }
    q[0].has_heading = true;
    q[29].has_heading = true;
    PanMount st2;
    st2.gain = 1.016;
    MountFit g;
    check(rover::slam::fit_pan_mount(q, 30, st2, &g), "two headings: fit");
    check(!g.gain_fitted && g.sigma[4] == 0 && g.mount.gain == 1.016, "two headings: gain fixed");
    q[15].has_heading = true;
    check(rover::slam::fit_pan_mount(q, 30, st2, &g), "three headings: fit");
    check(g.gain_fitted, "three headings over a wide span: gain fitted");
    // three headings within 0.19 rad
    for (int i = 0; i < 30; ++i) q[i].has_heading = false;
    q[14].has_heading = q[15].has_heading = q[16].has_heading = true;
    check(rover::slam::fit_pan_mount(q, 30, st2, &g), "three close headings: fit");
    check(!g.gain_fitted && g.mount.gain == 1.016, "headings spanning under 0.2 rad: gain fixed");
    // and exactly the threshold side
    for (int i = 0; i < 30; ++i) q[i] = s[i], q[i].has_heading = false;
    q[0].pan = -0.3;
    q[1].pan = -0.1005;
    q[2].pan = -0.0995;  // three headings, span 0.2005
    for (int i = 0; i < 3; ++i) {
      const Att a = ref_att(kTruth, q[i].pan);
      q[i].pitch_down = a.pitch;
      q[i].roll = a.roll;
      q[i].heading = a.heading;
      q[i].has_heading = true;
    }
    check(rover::slam::fit_pan_mount(q, 30, st2, &g), "headings spanning 0.2005: fit");
    check(g.gain_fitted, "headings spanning 0.2005: gain fitted");
  }
}

void test_heading_wrap() {
  Rnd r(3);
  // pans near +-3.0 rad; the measured headings stored wrapped into -pi..pi (gain 1.016: 3.05 rad -> still < pi, and
  // at 3.1 rad the camera turned 3.15 > pi: the stored heading wraps to -3.13)
  static MountSample s[40];
  for (int i = 0; i < 40; ++i) {
    s[i].pan = i < 20 ? 2.5 + 0.03 * i : -2.5 - 0.03 * (i - 20);
    if (i == 5) s[i].pan = 3.1;
    if (i == 25) s[i].pan = -3.1;
    const Att a = ref_att(kTruth, s[i].pan);
    s[i].pitch_down = a.pitch;
    s[i].roll = a.roll;
    s[i].heading = wrap_ref(a.heading);
    s[i].has_heading = true;
  }
  PanMount start;
  MountFit f;
  check(rover::slam::fit_pan_mount(s, 40, start, &f), "wrap: fit");
  double p[5];
  params_of(f, p);
  for (int i = 0; i < 5; ++i) near(p[i], kTruth[i], 1e-6, "wrap: value");
  // headings that are given unwrapped by whole turns are the same measurement
  for (int i = 0; i < 40; ++i) s[i].heading += (i % 5 - 2) * 2 * kPiRef;
  MountFit g;
  check(rover::slam::fit_pan_mount(s, 40, start, &g), "unwrapped headings: fit");
  params_of(g, p);
  for (int i = 0; i < 5; ++i) near(p[i], kTruth[i], 1e-6, "unwrapped headings: value");
  // a heading exactly at +-pi in the data
  for (int i = 0; i < 40; ++i) s[i].heading = wrap_ref(ref_att(kTruth, s[i].pan).heading);
  s[5].heading = -kPiRef;  // the same direction as +pi
  const Att a5 = ref_att(kTruth, s[5].pan);
  (void)a5;
  MountFit h;
  check(rover::slam::fit_pan_mount(s, 40, start, &h), "heading at the wrap: fit");
  check(h.rms_rad < 0.5, "heading at the wrap: no residual of a whole turn");
  (void)r;

  // A sample whose predicted heading sits within a hair of +-pi: the central difference of its heading residual
  // (steps of 1e-6) straddles the wrap, and must not turn into a slope of a whole turn. With zero axis angles the
  // camera's heading is exactly gain * pan, so pan = (pi - 5e-7) / gain puts it 5e-7 below pi.
  {
    const double t2[5] = {0.0, 0.0, -0.05, 0.03, 1.016};
    MountSample w[12];
    for (int i = 0; i < 12; ++i) {
      w[i].pan = -2.9 + 0.5 * i;
      w[i].has_heading = true;
    }
    w[11].pan = (kPiRef - 5e-7) / 1.016;
    w[5].pan = -(kPiRef - 5e-7) / 1.016;
    for (int i = 0; i < 12; ++i) {
      const Att a = ref_att(t2, w[i].pan);
      w[i].pitch_down = a.pitch;
      w[i].roll = a.roll;
      w[i].heading = wrap_ref(a.heading);
    }
    PanMount st;
    st.mount_pitch = -0.04;  // near the truth: the Jacobian at the wrap is what matters
    st.mount_roll = 0.02;
    st.gain = 1.01;
    MountFit g2;
    const bool ok = rover::slam::fit_pan_mount(w, 12, st, &g2);
    check(ok, "heading within 1e-6 of pi: fit");
    if (ok) {
      double q[5];
      params_of(g2, q);
      for (int i = 0; i < 5; ++i) near(q[i], t2[i], 1e-6, "heading within 1e-6 of pi: value");
    }
  }
}

// Wild but finite samples: the fit must end (false untouched, or a finite stationary result), never loop.
void test_garbage() {
  Rnd r(11);
  int ok = 0, refused = 0;
  for (int it = 0; it < 300; ++it) {
    static MountSample s[20];
    const double scale = it % 4 == 0 ? 1e300 : (it % 4 == 1 ? 1e6 : (it % 4 == 2 ? 3.0 : 1e-300));
    for (int i = 0; i < 20; ++i) {
      s[i].pan = r.range(-3, 3) * (it % 7 == 0 ? 1e150 : 1.0);
      s[i].pitch_down = r.range(-1, 1) * scale;
      s[i].roll = r.range(-1, 1) * scale;
      s[i].heading = r.range(-1, 1) * scale;
      s[i].has_heading = i % 2 == 0;
    }
    PanMount start;
    start.axis_pitch = r.range(-3, 3);
    MountFit f;
    sentinel(&f);
    if (rover::slam::fit_pan_mount(s, 20, start, &f)) {
      ++ok;
      check(fit_finite(f), "garbage: finite result");
      check(f.iterations >= 1 && f.iterations <= 50, "garbage: iterations within 50", f.iterations, 50);
    } else {
      ++refused;
      check(untouched(f), "garbage: refusal leaves the output untouched");
    }
  }
  // extreme but finite pans
  {
    static MountSample s[10];
    for (int i = 0; i < 10; ++i) {
      s[i].pan = (i - 5) * 1e308 / 5;
      s[i].pitch_down = 0.01;
      s[i].roll = 0.01;
      s[i].has_heading = true;
    }
    PanMount start;
    MountFit f;
    sentinel(&f);
    if (rover::slam::fit_pan_mount(s, 10, start, &f)) check(fit_finite(f), "huge pans: finite result");
    else check(untouched(f), "huge pans: untouched on refusal");
  }
  std::printf("garbage: %d returned, %d refused\n", ok, refused);
}

}  // namespace

int main() {
  test_exact();
  test_stationary_and_sigma_noisy();
  test_sigma_scatter();
  test_random_truths();
  test_bad_starts();
  test_degenerate_sweeps();
  test_refusals();
  test_heading_wrap();
  test_garbage();
  if (failures) {
    std::fprintf(stderr, "test_pan_mount_fit_accept: %d FAILED\n", failures);
    return 1;
  }
  std::printf("test_pan_mount_fit_accept: ok\n");
  return 0;
}
