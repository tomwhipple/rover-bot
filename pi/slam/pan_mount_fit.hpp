// pi/slam/pan_mount_fit.hpp: recovers pan_mount.hpp's five numbers — axis_pitch, axis_roll,
// mount_pitch, mount_roll and gain — from a calibration's measured camera attitudes. The calibration
// commands a number of pan angles and measures the camera's pitch and roll (from a calibration board),
// sometimes its heading too. This fits the mount from a start value by damped Gauss-Newton
// (Levenberg-Marquardt) on the residuals camera_attitude() gives: pitch_down and roll per sample, and the
// wrapped heading difference when the sample has one. The gain is fitted only when at least 3 samples
// have a heading and their pans span at least 0.2 rad; otherwise it stays at the start's gain. No
// allocation (the samples are read in place), no exceptions, only <cmath> and <cstddef> beside
// pan_mount.hpp; everything inline. Tested on its own (test_pan_mount_fit_accept.cpp). Written by the
// local model qwen4, reviewed and corrected before it landed (docs/2026-12-07-pan-mount.md).
//
// Refusals (false, out untouched): out or (with n > 0) samples null; fewer than 4 samples; the pans span
// less than 0.3 rad; any pan, pitch or roll, any heading that is used (has_heading), or any start value not
// finite; a singular normal matrix (a pivot below 1e-12, even with damping); a non-finite or negative
// variance at the solution; or a fit that does not converge within 50 iterations.
//
// A true return means the iteration reached a stationary point, not that the model fits: from a start far
// from the truth it can stop in a local minimum. Read rms_rad (the residual at the solution) before trusting
// the five numbers.
#ifndef ROVER_SLAM_PAN_MOUNT_FIT_HPP
#define ROVER_SLAM_PAN_MOUNT_FIT_HPP

#include <cmath>
#include <cstddef>

#include "pan_mount.hpp"

namespace rover {
namespace slam {

struct MountSample {
  double pan = 0;           // the commanded pan, radians
  double pitch_down = 0;    // measured, radians
  double roll = 0;          // measured, radians
  double heading = 0;       // measured, radians; used only when has_heading
  bool has_heading = false;
};

struct MountFit {
  PanMount mount;                    // the fitted values; lens_ahead_m and pivot_height_m copied
                                     // from the start value
  double rms_rad = 0;                // root mean square of all residuals at the solution
  double sigma[5] = {0, 0, 0, 0, 0}; // one sigma of axis_pitch, axis_roll, mount_pitch, mount_roll,
                                     // gain (0 for a fixed gain)
  int iterations = 0;
  bool gain_fitted = false;
};

// x wrapped into -pi..pi.
inline double fit_wrap(double x) {
  const double kPiLocal = 3.14159265358979323846;
  const double kTwoPi = 2.0 * kPiLocal;
  x = std::fmod(x, kTwoPi);
  if (x > kPiLocal) x -= kTwoPi;
  if (x < -kPiLocal) x += kTwoPi;
  return x;
}

// The residuals of one sample at p = (axis_pitch, axis_roll, mount_pitch, mount_roll, gain): the
// pitch and roll, and the wrapped heading when the sample has one. Returns the count (2 or 3) written
// into r.
inline std::size_t fit_row_residuals(const MountSample& s, const double* p, double* r) {
  PanMount pm;
  pm.axis_pitch = p[0];
  pm.axis_roll = p[1];
  pm.mount_pitch = p[2];
  pm.mount_roll = p[3];
  pm.gain = p[4];
  const CameraAttitude a = camera_attitude(pm, s.pan);
  r[0] = a.pitch_down - s.pitch_down;
  r[1] = a.roll - s.roll;
  if (s.has_heading) {
    r[2] = fit_wrap(a.heading - s.heading);
    return 3;
  }
  return 2;
}

// The sum of the squared residuals of all samples at p.
inline double fit_cost(const MountSample* samples, std::size_t n, const double* p) {
  double c = 0;
  double r[3];
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t m = fit_row_residuals(samples[i], p, r);
    for (std::size_t row = 0; row < m; ++row) c += r[row] * r[row];
  }
  return c;
}

// J^T J and J^T r at p, with J the Jacobian of the residuals by central differences (step 1e-6 on
// each of the k parameters). Plain arrays on the stack; the samples are read in place.
inline void fit_normal_equations(const MountSample* samples, std::size_t n, const double* p, int k,
                                 double JtJ[5][5], double Jtr[5]) {
  for (int i = 0; i < 5; ++i) {
    Jtr[i] = 0;
    for (int j = 0; j < 5; ++j) JtJ[i][j] = 0;
  }
  const double h = 1e-6;
  for (std::size_t i = 0; i < n; ++i) {
    const MountSample& s = samples[i];
    double r0[3];
    const std::size_t m = fit_row_residuals(s, p, r0);
    double jac[5][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
    for (int j = 0; j < k; ++j) {
      double pp[5], pn[5];
      for (int q = 0; q < 5; ++q) {
        pp[q] = p[q];
        pn[q] = p[q];
      }
      pp[j] += h;
      pn[j] -= h;
      double rp[3], rm[3];
      fit_row_residuals(s, pp, rp);
      fit_row_residuals(s, pn, rm);
      for (std::size_t row = 0; row < m; ++row) {
        double d = rp[row] - rm[row];
        // A heading residual that wraps between the two evaluations is a jump of a whole turn, not a slope.
        if (row == 2) d = fit_wrap(d);
        jac[j][row] = d / (2.0 * h);
      }
    }
    for (int j = 0; j < k; ++j) {
      for (std::size_t row = 0; row < m; ++row) {
        Jtr[j] += jac[j][row] * r0[row];
        for (int l = 0; l < k; ++l) JtJ[j][l] += jac[j][row] * jac[l][row];
      }
    }
  }
}

// Solves A x = b (k x k) by Gaussian elimination with partial pivoting; dp gets x. False when a
// pivot is below 1e-12 (the matrix is singular) or not a number.
inline bool fit_solve(double A[5][5], double b[5], int k, double dp[5]) {
  for (int c = 0; c < k; ++c) {
    int piv = c;
    double best = std::fabs(A[c][c]);
    for (int r = c + 1; r < k; ++r) {
      if (std::fabs(A[r][c]) > best) {
        best = std::fabs(A[r][c]);
        piv = r;
      }
    }
    if (!(best >= 1e-12)) return false;  // also false for a NaN
    if (piv != c) {
      for (int q = 0; q < k; ++q) {
        const double t = A[c][q];
        A[c][q] = A[piv][q];
        A[piv][q] = t;
      }
      const double t = b[c];
      b[c] = b[piv];
      b[piv] = t;
    }
    for (int r = c + 1; r < k; ++r) {
      const double f = A[r][c] / A[c][c];
      if (f == 0) continue;
      for (int q = c; q < k; ++q) A[r][q] -= f * A[c][q];
      b[r] -= f * b[c];
    }
  }
  for (int r = k - 1; r >= 0; --r) {
    double s = b[r];
    for (int q = r + 1; q < k; ++q) s -= A[r][q] * dp[q];
    dp[r] = s / A[r][r];
  }
  return true;
}

// The inverse of A (k x k) by Gauss-Jordan elimination with partial pivoting; inv gets it. False
// when a pivot is below 1e-12 or not a number.
inline bool fit_invert(const double A[5][5], double inv[5][5], int k) {
  double M[5][10];
  for (int i = 0; i < k; ++i) {
    for (int j = 0; j < k; ++j) M[i][j] = A[i][j];
    for (int j = 0; j < k; ++j) M[i][k + j] = i == j ? 1.0 : 0.0;
  }
  for (int c = 0; c < k; ++c) {
    int piv = c;
    double best = std::fabs(M[c][c]);
    for (int r = c + 1; r < k; ++r) {
      if (std::fabs(M[r][c]) > best) {
        best = std::fabs(M[r][c]);
        piv = r;
      }
    }
    if (!(best >= 1e-12)) return false;
    if (piv != c) {
      for (int q = 0; q < 2 * k; ++q) {
        const double t = M[c][q];
        M[c][q] = M[piv][q];
        M[piv][q] = t;
      }
    }
    const double d = M[c][c];
    for (int q = c; q < 2 * k; ++q) M[c][q] /= d;
    for (int r = 0; r < k; ++r) {
      if (r == c) continue;
      const double f = M[r][c];
      if (f == 0) continue;
      for (int q = c; q < 2 * k; ++q) M[r][q] -= f * M[c][q];
    }
  }
  for (int i = 0; i < k; ++i)
    for (int j = 0; j < k; ++j) inv[i][j] = M[i][k + j];
  return true;
}

// Fits the mount from `start` by damped Gauss-Newton. False (out untouched) in the cases listed at the top
// of this file. The gain is fitted only when at least 3 samples have a heading and their pans span at least
// 0.2 rad.
inline bool fit_pan_mount(const MountSample* samples, std::size_t n, const PanMount& start,
                          MountFit* out) {
  if (out == nullptr || samples == nullptr || n < 4) return false;
  for (std::size_t i = 0; i < n; ++i) {
    const MountSample& s = samples[i];
    if (!std::isfinite(s.pan) || !std::isfinite(s.pitch_down) || !std::isfinite(s.roll)) return false;
    if (s.has_heading && !std::isfinite(s.heading)) return false;
  }
  if (!std::isfinite(start.axis_pitch) || !std::isfinite(start.axis_roll) ||
      !std::isfinite(start.mount_pitch) || !std::isfinite(start.mount_roll) ||
      !std::isfinite(start.gain) || !std::isfinite(start.lens_ahead_m) ||
      !std::isfinite(start.pivot_height_m))
    return false;

  double lo = samples[0].pan, hi = lo;
  std::size_t n_head = 0;
  double hlo = 0, hhi = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (samples[i].pan < lo) lo = samples[i].pan;
    if (samples[i].pan > hi) hi = samples[i].pan;
    if (samples[i].has_heading) {
      if (n_head == 0) {
        hlo = hhi = samples[i].pan;
      } else {
        if (samples[i].pan < hlo) hlo = samples[i].pan;
        if (samples[i].pan > hhi) hhi = samples[i].pan;
      }
      ++n_head;
    }
  }
  if (!(hi - lo >= 0.3)) return false;  // also false when the span overflows

  const bool fit_gain = n_head >= 3 && hhi - hlo >= 0.2;
  const int k = fit_gain ? 5 : 4;

  double p[5] = {start.axis_pitch, start.axis_roll, start.mount_pitch, start.mount_roll, start.gain};
  double cost = fit_cost(samples, n, p);

  double JtJ[5][5], Jtr[5];
  double lambda = 1e-3;
  bool have_j = false;
  bool converged = false;
  int iters = 0;
  while (iters < 50) {
    if (!have_j) {
      fit_normal_equations(samples, n, p, k, JtJ, Jtr);
      have_j = true;
    }
    ++iters;
    double A[5][5], rhs[5], dp[5] = {0, 0, 0, 0, 0};
    for (int i = 0; i < k; ++i) {
      for (int j = 0; j < k; ++j) A[i][j] = JtJ[i][j];
      A[i][i] += lambda * JtJ[i][i];
      rhs[i] = -Jtr[i];
    }
    if (!fit_solve(A, rhs, k, dp)) return false;
    double cand[5];
    for (int q = 0; q < 5; ++q) cand[q] = p[q] + dp[q];
    const double new_cost = fit_cost(samples, n, cand);
    if (new_cost < cost) {
      bool small = true;
      for (int q = 0; q < k; ++q)
        if (!(std::fabs(dp[q]) < 1e-10)) small = false;
      const bool rel_drop = (cost - new_cost) < 1e-16 * cost;
      for (int q = 0; q < 5; ++q) p[q] = cand[q];
      cost = new_cost;
      lambda /= 3.0;
      have_j = false;  // the step moved: the next iteration rebuilds J
      if (small || rel_drop) {
        converged = true;
        break;
      }
    } else {
      lambda *= 5.0;  // J stays: try again without recomputing it
      // A step that does not improve at all is a cost drop of zero: the cost has reached the
      // floating-point floor at the minimum, which is a drop below 1e-16 relative: converged.
      if (new_cost == cost) {
        converged = true;
        break;
      }
    }
  }
  if (!converged) return false;

  // At the solution: the normal matrix again (the last accepted step moved p), its inverse, and the
  // sigmas from cost / (m - k).
  fit_normal_equations(samples, n, p, k, JtJ, Jtr);
  double inv[5][5];
  if (!fit_invert(JtJ, inv, k)) return false;
  std::size_t m = 0;
  for (std::size_t i = 0; i < n; ++i) m += samples[i].has_heading ? 3 : 2;

  MountFit fit;
  fit.mount.axis_pitch = p[0];
  fit.mount.axis_roll = p[1];
  fit.mount.mount_pitch = p[2];
  fit.mount.mount_roll = p[3];
  fit.mount.gain = p[4];
  fit.mount.lens_ahead_m = start.lens_ahead_m;
  fit.mount.pivot_height_m = start.pivot_height_m;
  fit.rms_rad = std::sqrt(cost / static_cast<double>(m));
  const double s2 = m > static_cast<std::size_t>(k) ? cost / static_cast<double>(m - static_cast<std::size_t>(k)) : 0.0;
  for (int i = 0; i < k; ++i) {
    const double var = s2 * inv[i][i];
    if (!(var >= 0) || !std::isfinite(var)) return false;  // J^T J not positive definite: no honest sigma
    fit.sigma[i] = std::sqrt(var);
  }
  if (!std::isfinite(fit.rms_rad)) return false;
  for (int q = 0; q < 5; ++q)
    if (!std::isfinite(p[q])) return false;
  fit.iterations = iters;
  fit.gain_fitted = fit_gain;
  *out = fit;
  return true;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_PAN_MOUNT_FIT_HPP
