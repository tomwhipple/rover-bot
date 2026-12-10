// pi/slam/pose_graph.hpp: the station graph and its correction (docs/slam.md, "Staying right: correction").
// Plain C++; no new dependency: the normal equations are solved by an envelope Cholesky written here (the graph is a
// chain with a few loop edges, so the envelope is narrow; a few hundred stations at most). Eigen is in the cross-build,
// but only as OpenCV's dependency, and a 3 x 3 block solver needs none of it. Runs at stations, on rs-map: the arrays are
// allocated per solve (a graph of N stations takes 9 N^2 doubles; 400 stations 11 MB) and freed after.
//
// NODES are stations: (x, y, heading) in the map frame. EDGES:
//   odometry   the relative pose of consecutive stations in the first one's frame, with the filter's covariance of the leg
//              (station_graph.hpp builds it from the stations' absolute covariances: their growth, with a floor)
//   match      what a keyframe match constrains (station_match.hpp, match_geometry.hpp):
//                heading   wrap(theta_j - theta_i - delta) / sd_delta
//                direction (when the match claims one) the direction of the camera's move from i's camera to j's, in i's frame,
//                          against alpha: wrap(atan2(t) - alpha) / sd_alpha, with t = R_i^T (p_j - p_i) + (R(theta_j - theta_i) - I) h
//                          and h the camera's place on the body (head_ahead, 0). Length is not constrained: it comes from the
//                          odometry edges and, round a loop, from the directions together.
//   prior      node 0 is held where it is (the map's frame is the first station's; a correction moves what came after).
// ROBUST. A match edge's weight is a Cauchy kernel of its whitened residual's norm s: w = 1 / (1 + (s / c)^2), c = cauchy_c
// (default 2: a match 2 sd off counts half, 6 sd off a tenth), re-evaluated every iteration (IRLS inside a Levenberg-Marquardt
// loop whose accepted steps lower the robust cost). One wrong match therefore cannot bend a map that the odometry and the
// other matches hold: the odometry edges alone fix the shape to within their own covariance and the wrong edge's residual
// is large, so its weight goes to a few percent. After the solve an edge with weight under reject_weight is reported rejected.
#ifndef ROVER_SLAM_POSE_GRAPH_HPP
#define ROVER_SLAM_POSE_GRAPH_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace rover {
namespace slam {
namespace graph {

constexpr double kPi = 3.14159265358979323846;
inline double wrap(double a) {
  while (a > kPi) a -= 2 * kPi;
  while (a <= -kPi) a += 2 * kPi;
  return a;
}

struct Node {
  double x = 0, y = 0, h = 0;
  std::uint32_t id = 0;  // the station's id
};

struct Edge {
  enum Kind : std::uint8_t { kOdometry = 0, kMatch = 1 };
  Kind kind = kOdometry;
  int i = 0, j = 0;
  // odometry: z = (dx, dy, dtheta) in i's frame; info = inverse covariance, row-major 3 x 3
  double z[3] = {0, 0, 0};
  double info[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  // match
  double delta = 0, sd_delta = 0.05;
  bool has_dir = false;
  double alpha = 0, sd_alpha = 0.2;
  // near: the match says the two cameras are within near_sd (per axis, 1 sd) of each other (a heading-only match: no parallax, so no baseline to
  // speak of; the gate in corrector.hpp decides when that may be believed). 0 = no such statement.
  double near_sd = 0;
  // after a solve
  double weight = 1.0;        // the kernel's weight at the solution (1 for odometry)
  double chi = 0;             // the whitened residual norm at the solution
  bool rejected = false;
  bool active = true;         // false: left out of the solve (rejected in an earlier round)
  std::uint32_t tag = 0;      // the caller's own number for the edge (the station pair)
};

// An ABSOLUTE statement about one station in the map frame (the home marker's sighting: "this station is where the triangle puts it"). Not robust:
// a sighting has been through its own gate (home_fix.hpp), and a wrong match that disagrees with it is the one that goes (the match edges' kernel).
struct Prior {
  int node = 0;
  double x = 0, y = 0, h = 0;
  double sd_m = 0.1;
  bool has_h = false;       // the heading is part of the statement (the sighting read the triangle's point)
  double sd_h = 0.05;       // rad
  std::uint32_t tag = 0;
};

struct SolveOptions {
  double head_ahead_m = 0.08;
  double cauchy_c = 2.0;
  double reject_weight = 0.30;
  int max_iter = 30;
  double prior_sd = 1e-4;
  double tol = 1e-7;
};

struct SolveStats {
  bool ok = false;
  int iterations = 0;
  double cost_before = 0, cost_after = 0;
  int rejected = 0;
  double max_move_m = 0, max_turn_rad = 0;
  std::int64_t ns = 0;
};

inline void inv3(const double* a, double* o) {
  const double det = a[0] * (a[4] * a[8] - a[5] * a[7]) - a[1] * (a[3] * a[8] - a[5] * a[6]) + a[2] * (a[3] * a[7] - a[4] * a[6]);
  const double d = std::fabs(det) > 1e-300 ? 1.0 / det : 0.0;
  o[0] = (a[4] * a[8] - a[5] * a[7]) * d;
  o[1] = (a[2] * a[7] - a[1] * a[8]) * d;
  o[2] = (a[1] * a[5] - a[2] * a[4]) * d;
  o[3] = (a[5] * a[6] - a[3] * a[8]) * d;
  o[4] = (a[0] * a[8] - a[2] * a[6]) * d;
  o[5] = (a[2] * a[3] - a[0] * a[5]) * d;
  o[6] = (a[3] * a[7] - a[4] * a[6]) * d;
  o[7] = (a[1] * a[6] - a[0] * a[7]) * d;
  o[8] = (a[0] * a[4] - a[1] * a[3]) * d;
}

class PoseGraph {
 public:
  int add_node(double x, double y, double h, std::uint32_t id = 0) {
    Node n;
    n.x = x;
    n.y = y;
    n.h = h;
    n.id = id;
    nodes_.push_back(n);
    return static_cast<int>(nodes_.size()) - 1;
  }

  // cov: the leg's covariance in i's frame (x, y, heading), row-major 3 x 3.
  int add_odometry(int i, int j, double dx, double dy, double dh, const double* cov) {
    Edge e;
    e.kind = Edge::kOdometry;
    e.i = i;
    e.j = j;
    e.z[0] = dx;
    e.z[1] = dy;
    e.z[2] = dh;
    inv3(cov, e.info);
    edges_.push_back(e);
    return static_cast<int>(edges_.size()) - 1;
  }

  int add_match(int i, int j, double delta, double sd_delta, bool has_dir, double alpha, double sd_alpha, std::uint32_t tag = 0, double near_sd = 0) {
    Edge e;
    e.kind = Edge::kMatch;
    e.i = i;
    e.j = j;
    e.delta = delta;
    e.sd_delta = sd_delta;
    e.has_dir = has_dir;
    e.alpha = alpha;
    e.sd_alpha = sd_alpha;
    e.near_sd = near_sd;
    e.tag = tag;
    edges_.push_back(e);
    return static_cast<int>(edges_.size()) - 1;
  }

  void remove_edge(int k) { edges_.erase(edges_.begin() + k); }

  int add_prior(const Prior& p) {
    priors_.push_back(p);
    return static_cast<int>(priors_.size()) - 1;
  }
  const std::vector<Prior>& priors() const { return priors_; }
  // The prior's whitened residual norm at the nodes as they are (what the report says about how well the graph keeps to the statement).
  double prior_chi(int k) const {
    const Prior& p = priors_[static_cast<std::size_t>(k)];
    const Node& n = nodes_[static_cast<std::size_t>(p.node)];
    double s2 = ((n.x - p.x) * (n.x - p.x) + (n.y - p.y) * (n.y - p.y)) / (p.sd_m * p.sd_m);
    if (p.has_h) s2 += wrap(n.h - p.h) * wrap(n.h - p.h) / (p.sd_h * p.sd_h);
    return std::sqrt(s2);
  }

  std::vector<Node>& nodes() { return nodes_; }
  const std::vector<Node>& nodes() const { return nodes_; }
  std::vector<Edge>& edges() { return edges_; }
  const std::vector<Edge>& edges() const { return edges_; }

  // Whitened residuals of one edge into r (3 for odometry, 1 or 2 for a match); returns how many.
  int residual(const Edge& e, const std::vector<Node>& x, const SolveOptions& o, double* r) const {
    const Node& a = x[static_cast<std::size_t>(e.i)];
    const Node& b = x[static_cast<std::size_t>(e.j)];
    const double c = std::cos(a.h), s = std::sin(a.h);
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double lx = c * dx + s * dy, ly = -s * dx + c * dy;  // R_i^T (p_j - p_i)
    if (e.kind == Edge::kOdometry) {
      const double ex = lx - e.z[0], ey = ly - e.z[1], eh = wrap(b.h - a.h - e.z[2]);
      // r = L^T e with info = L L^T (Cholesky of the 3 x 3)
      const double* I = e.info;
      const double l00 = std::sqrt(std::max(I[0], 1e-18));
      const double l10 = I[3] / l00, l20 = I[6] / l00;
      const double l11 = std::sqrt(std::max(I[4] - l10 * l10, 1e-18));
      const double l21 = (I[7] - l20 * l10) / l11;
      const double l22 = std::sqrt(std::max(I[8] - l20 * l20 - l21 * l21, 1e-18));
      r[0] = l00 * ex + l10 * ey + l20 * eh;
      r[1] = l11 * ey + l21 * eh;
      r[2] = l22 * eh;
      return 3;
    }
    int n = 0;
    r[n++] = wrap(b.h - a.h - e.delta) / e.sd_delta;
    if (e.has_dir) {
      const double dh = b.h - a.h;
      const double tx = lx + (std::cos(dh) - 1.0) * o.head_ahead_m, ty = ly + std::sin(dh) * o.head_ahead_m;
      if (std::hypot(tx, ty) > 0.05) r[n++] = wrap(std::atan2(ty, tx) - e.alpha) / e.sd_alpha;
      else r[n++] = 0.0;
    }
    if (e.near_sd > 0 && n == 1) {  // (never with a direction: the callers' residual arrays hold three) the cameras, not the axles: the heading change moves the camera about the axle
      const double dh = b.h - a.h;
      r[n++] = (lx + (std::cos(dh) - 1.0) * o.head_ahead_m) / e.near_sd;
      r[n++] = (ly + std::sin(dh) * o.head_ahead_m) / e.near_sd;
    }
    return n;
  }

  // Solves in place. Returns the statistics; nodes() hold the corrected poses.
  // Rounds: a robust solve; the match edges whose weight ended under reject_weight are switched off and the graph is solved
  // again from where it started, up to three times (the kernel's tail is heavy: a wrong edge keeps a few percent of its
  // pull in the first round, which is more than it should have). An edge rejected in a round stays rejected.
  SolveStats solve(const SolveOptions& o = SolveOptions()) {
    const std::vector<Node> start = nodes_;
    for (Edge& e : edges_) e.active = true;
    SolveStats total;
    for (int round = 0; round < 3; ++round) {
      nodes_ = start;
      SolveStats s = solve_once(o);
      if (round == 0) total.cost_before = s.cost_before;
      total.ok = s.ok;
      total.iterations += s.iterations;
      total.cost_after = s.cost_after;
      total.max_move_m = s.max_move_m;
      total.max_turn_rad = s.max_turn_rad;
      bool any = false;
      for (Edge& e : edges_)
        if (e.kind == Edge::kMatch && e.active && e.rejected) {
          e.active = false;
          any = true;
        }
      if (!any) break;
    }
    int rej = 0;
    for (const Edge& e : edges_)
      if (e.kind == Edge::kMatch && !e.active) ++rej;
    total.rejected = rej;
    // report the final weights of the edges left in; rejected ones keep the weight that rejected them
    for (Edge& e : edges_)
      if (!e.active) e.rejected = true;
    return total;
  }

 private:
  SolveStats solve_once(const SolveOptions& o) {
    SolveStats st;
    const int N = static_cast<int>(nodes_.size());
    if (N == 0) return st;
    const std::size_t n3 = 3 * static_cast<std::size_t>(N);
    std::vector<Node> x0 = nodes_;
    // the envelope: the first column that can be non zero in each row
    std::vector<std::size_t> first(n3);
    for (std::size_t r = 0; r < n3; ++r) first[r] = r;
    for (const Edge& e : edges_) {
      if (!e.active) continue;
      const std::size_t lo3 = 3 * static_cast<std::size_t>(std::min(e.i, e.j)), hi3 = 3 * static_cast<std::size_t>(std::max(e.i, e.j));
      for (std::size_t k = 0; k < 3; ++k) first[hi3 + k] = std::min(first[hi3 + k], lo3);
    }
    std::vector<double> H(n3 * n3), g(n3), d(n3);
    const Node anchor = nodes_[0];

    auto robust_cost = [&](const std::vector<Node>& x, std::vector<double>* weights) {
      double cost = 0;
      double r[3];
      for (std::size_t k = 0; k < edges_.size(); ++k) {
        const Edge& e = edges_[k];
        if (!e.active) continue;
        const int m = residual(e, x, o, r);
        double s2 = 0;
        for (int q = 0; q < m; ++q) s2 += r[q] * r[q];
        if (e.kind == Edge::kOdometry) {
          cost += 0.5 * s2;
          if (weights != nullptr) (*weights)[k] = 1.0;
        } else {
          const double c2 = o.cauchy_c * o.cauchy_c;
          cost += 0.5 * c2 * std::log(1.0 + s2 / c2);
          if (weights != nullptr) (*weights)[k] = 1.0 / (1.0 + s2 / c2);
        }
      }
      const double pw = 1.0 / (o.prior_sd * o.prior_sd);
      cost += 0.5 * pw * ((x[0].x - anchor.x) * (x[0].x - anchor.x) + (x[0].y - anchor.y) * (x[0].y - anchor.y) + wrap(x[0].h - anchor.h) * wrap(x[0].h - anchor.h));
      for (const Prior& p : priors_) {
        const Node& n = x[static_cast<std::size_t>(p.node)];
        cost += 0.5 * ((n.x - p.x) * (n.x - p.x) + (n.y - p.y) * (n.y - p.y)) / (p.sd_m * p.sd_m);
        if (p.has_h) cost += 0.5 * wrap(n.h - p.h) * wrap(n.h - p.h) / (p.sd_h * p.sd_h);
      }
      return cost;
    };

    std::vector<double> w(edges_.size(), 1.0);
    double cost = robust_cost(nodes_, &w);
    st.cost_before = cost;
    double lambda = 1e-3;
    for (int it = 0; it < o.max_iter; ++it) {
      st.iterations = it + 1;
      std::fill(H.begin(), H.end(), 0.0);
      std::fill(g.begin(), g.end(), 0.0);
      for (std::size_t k = 0; k < edges_.size(); ++k) {
        const Edge& e = edges_[k];
        if (!e.active) continue;
        double r0[3];
        const int m = residual(e, nodes_, o, r0);
        // numeric Jacobian wrt the six variables (i's x y h, j's x y h)
        double J[3][6];
        const double eps = 1e-6;
        for (int v = 0; v < 6; ++v) {
          std::vector<Node>& xs = nodes_;
          Node& nd = xs[static_cast<std::size_t>(v < 3 ? e.i : e.j)];
          double* p = (v % 3 == 0) ? &nd.x : (v % 3 == 1) ? &nd.y : &nd.h;
          const double keep = *p;
          double rp[3], rm[3];
          *p = keep + eps;
          residual(e, xs, o, rp);
          *p = keep - eps;
          residual(e, xs, o, rm);
          *p = keep;
          for (int q = 0; q < m; ++q) J[q][v] = (rp[q] - rm[q]) / (2 * eps);
        }
        const double wk = w[k];
        const int idx[6] = {3 * e.i, 3 * e.i + 1, 3 * e.i + 2, 3 * e.j, 3 * e.j + 1, 3 * e.j + 2};
        for (int q = 0; q < m; ++q) {
          for (int a = 0; a < 6; ++a) {
            g[static_cast<std::size_t>(idx[a])] += wk * J[q][a] * r0[q];
            for (int b = 0; b < 6; ++b) H[static_cast<std::size_t>(idx[a]) * n3 + static_cast<std::size_t>(idx[b])] += wk * J[q][a] * J[q][b];
          }
        }
      }
      {  // the prior on node 0
        const double pw = 1.0 / (o.prior_sd * o.prior_sd);
        const double ex = nodes_[0].x - anchor.x, ey = nodes_[0].y - anchor.y, eh = wrap(nodes_[0].h - anchor.h);
        H[0] += pw;
        H[n3 + 1] += pw;
        H[2 * n3 + 2] += pw;
        g[0] += pw * ex;
        g[1] += pw * ey;
        g[2] += pw * eh;
      }
      for (const Prior& p : priors_) {  // the home marker's statements: absolute, a diagonal block each
        const std::size_t b = 3 * static_cast<std::size_t>(p.node);
        const Node& n = nodes_[static_cast<std::size_t>(p.node)];
        const double wp = 1.0 / (p.sd_m * p.sd_m);
        H[b * n3 + b] += wp;
        H[(b + 1) * n3 + b + 1] += wp;
        g[b] += wp * (n.x - p.x);
        g[b + 1] += wp * (n.y - p.y);
        if (p.has_h) {
          const double wh = 1.0 / (p.sd_h * p.sd_h);
          H[(b + 2) * n3 + b + 2] += wh;
          g[b + 2] += wh * wrap(n.h - p.h);
        }
      }
      bool improved = false;
      for (int tries = 0; tries < 12; ++tries) {
        std::vector<double> A = H;
        for (std::size_t r = 0; r < n3; ++r) A[r * n3 + r] += lambda * (H[r * n3 + r] + 1e-9);
        for (std::size_t r = 0; r < n3; ++r) d[r] = -g[r];
        if (!envelope_solve(&A, n3, first, &d)) {
          lambda *= 10;
          continue;
        }
        std::vector<Node> trial = nodes_;
        double step = 0;
        for (std::size_t n = 0; n < trial.size(); ++n) {
          const std::size_t b = 3 * n;
          trial[n].x += d[b];
          trial[n].y += d[b + 1];
          trial[n].h = wrap(trial[n].h + d[b + 2]);
          step = std::max(step, std::max(std::fabs(d[b]), std::max(std::fabs(d[b + 1]), std::fabs(d[b + 2]))));
        }
        std::vector<double> wt(edges_.size(), 1.0);
        const double c2 = robust_cost(trial, &wt);
        if (c2 <= cost) {
          nodes_ = trial;
          cost = c2;
          w = wt;
          lambda = std::max(lambda * 0.3, 1e-9);
          improved = true;
          if (step < o.tol) it = o.max_iter;  // converged
          break;
        }
        lambda *= 10;
      }
      if (!improved) break;
    }
    st.cost_after = cost;
    double r[3];
    for (std::size_t k = 0; k < edges_.size(); ++k) {
      Edge& e = edges_[k];
      if (!e.active) continue;  // rejected in an earlier round: it keeps the weight that rejected it
      const int m = residual(e, nodes_, o, r);
      double s2 = 0;
      for (int q = 0; q < m; ++q) s2 += r[q] * r[q];
      e.chi = std::sqrt(s2);
      e.weight = e.kind == Edge::kOdometry ? 1.0 : 1.0 / (1.0 + s2 / (o.cauchy_c * o.cauchy_c));
      e.rejected = e.kind == Edge::kMatch && e.weight < o.reject_weight;
      if (e.rejected) ++st.rejected;
    }
    for (int n = 0; n < N; ++n) {
      const Node& a = x0[static_cast<std::size_t>(n)];
      const Node& b = nodes_[static_cast<std::size_t>(n)];
      st.max_move_m = std::max(st.max_move_m, std::hypot(b.x - a.x, b.y - a.y));
      st.max_turn_rad = std::max(st.max_turn_rad, std::fabs(wrap(b.h - a.h)));
    }
    st.ok = std::isfinite(cost);
    return st;
  }

 private:
  // Solves A d = b in place for a symmetric positive definite A whose row r is zero left of first[r] (the envelope).
  // A is overwritten by its Cholesky factor (lower triangle); returns false when not positive definite.
  static bool envelope_solve(std::vector<double>* Av, std::size_t n, const std::vector<std::size_t>& first, std::vector<double>* b) {
    std::vector<double>& A = *Av;
    for (std::size_t i = 0; i < n; ++i) {
      for (std::size_t j = first[i]; j <= i; ++j) {
        double sum = A[i * n + j];
        const std::size_t k0 = std::max(first[i], first[j]);
        for (std::size_t k = k0; k < j; ++k) sum -= A[i * n + k] * A[j * n + k];
        if (i == j) {
          if (!(sum > 1e-14)) return false;
          A[i * n + i] = std::sqrt(sum);
        } else {
          A[i * n + j] = sum / A[j * n + j];
        }
      }
    }
    std::vector<double>& x = *b;
    for (std::size_t i = 0; i < n; ++i) {  // L y = b
      double s = x[i];
      for (std::size_t k = first[i]; k < i; ++k) s -= A[i * n + k] * x[k];
      x[i] = s / A[i * n + i];
    }
    for (std::size_t ii = n; ii-- > 0;) {  // L^T x = y
      x[ii] /= A[ii * n + ii];
      for (std::size_t k = first[ii]; k < ii; ++k) x[k] -= A[ii * n + k] * x[ii];
    }
    return true;
  }

  std::vector<Node> nodes_;
  std::vector<Edge> edges_;
  std::vector<Prior> priors_;
};

}  // namespace graph
}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_POSE_GRAPH_HPP
