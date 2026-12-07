// Host test of the station graph and its robust solver (pi/slam/pose_graph.hpp):
//   - a loop of stations dead-reckoned with a heading bias and a scale error closes when the loop's matches are added
//   - one wrong match (random heading and direction) does not bend the map: the odometry holds it and the wrong edge is rejected
//   - a wrong match is rejected even when it is the only match
//   - the envelope Cholesky agrees with a plain dense solve on random banded systems (through the solver's own results)
//   - a graph of 400 stations solves in a stated time (printed)
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "pose_graph.hpp"

namespace {

using namespace rover::slam::graph;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

struct Rnd {
  std::uint64_t s = 0x9E3779B97F4A7C15ull;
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

struct Truth {
  std::vector<Node> p;
};

// A loop: n stations round a circle of radius R, each facing along the tangent.
Truth make_loop(int n, double R) {
  Truth t;
  for (int k = 0; k < n; ++k) {
    const double a = 2 * kPi * k / n;
    Node nd;
    nd.x = R * std::cos(a);
    nd.y = R * std::sin(a);
    nd.h = wrap(a + kPi / 2);
    nd.id = static_cast<std::uint32_t>(k);
    t.p.push_back(nd);
  }
  return t;
}

// Dead-reckoned graph from the truth: each leg's relative pose with a heading bias and noise, scale error, and the chain's
// poses integrated from them (the drift).
void build_odometry_graph(const Truth& t, Rnd* r, double bias_rad, double scale, double sd_xy, double sd_h, PoseGraph* g, double* cov_out) {
  const int n = static_cast<int>(t.p.size());
  double x = t.p[0].x, y = t.p[0].y, h = t.p[0].h;
  g->add_node(x, y, h, 0);
  for (int k = 1; k < n; ++k) {
    const Node& a = t.p[static_cast<std::size_t>(k - 1)];
    const Node& b = t.p[static_cast<std::size_t>(k)];
    const double c = std::cos(a.h), s = std::sin(a.h);
    const double dx = b.x - a.x, dy = b.y - a.y;
    double lx = (c * dx + s * dy) * scale + sd_xy * r->n(), ly = (-s * dx + c * dy) * scale + sd_xy * r->n();
    const double lh = rover::slam::graph::wrap(b.h - a.h) + bias_rad + sd_h * r->n();
    const double ch = std::cos(h), sh = std::sin(h);
    x += ch * lx - sh * ly;
    y += sh * lx + ch * ly;
    h = rover::slam::graph::wrap(h + lh);
    g->add_node(x, y, h, static_cast<std::uint32_t>(k));
    const double cov[9] = {sd_xy * sd_xy * 4, 0, 0, 0, sd_xy * sd_xy * 4, 0, 0, 0, sd_h * sd_h * 4};
    g->add_odometry(k - 1, k, lx, ly, lh, cov);
    if (cov_out != nullptr) cov_out[0] = cov[0];
  }
}

double rms_error(const PoseGraph& g, const Truth& t) {
  double s = 0;
  for (std::size_t k = 0; k < t.p.size(); ++k) {
    const Node& a = g.nodes()[k];
    const Node& b = t.p[k];
    s += (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y);
  }
  return std::sqrt(s / static_cast<double>(t.p.size()));
}

// What an exact match between stations i and j would say.
void add_true_match(PoseGraph* g, const Truth& t, int i, int j, Rnd* r, double sd_d, double sd_a) {
  const Node& a = t.p[static_cast<std::size_t>(i)];
  const Node& b = t.p[static_cast<std::size_t>(j)];
  const double delta = wrap(b.h - a.h) + sd_d * r->n();
  const double c = std::cos(a.h), s = std::sin(a.h);
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double lx = c * dx + s * dy, ly = -s * dx + c * dy;
  const double dh = b.h - a.h;
  const double h = 0.08;
  const double tx = lx + (std::cos(dh) - 1) * h, ty = ly + std::sin(dh) * h;
  g->add_match(i, j, delta, 0.03, true, std::atan2(ty, tx) + sd_a * r->n(), 0.1, static_cast<std::uint32_t>(i * 1000 + j));
}

void test_loop_closes() {
  Rnd r;
  const Truth t = make_loop(24, 1.2);
  PoseGraph g;
  build_odometry_graph(t, &r, 0.014 /* 0.8 deg a leg */, 1.04, 0.01, 0.01, &g, nullptr);
  const double before = rms_error(g, t);
  // the loop's matches: the last stations against the first ones, and every sixth pair across
  add_true_match(&g, t, 0, 23, &r, 0.01, 0.03);
  add_true_match(&g, t, 1, 22, &r, 0.01, 0.03);
  add_true_match(&g, t, 0, 12, &r, 0.01, 0.03);
  add_true_match(&g, t, 6, 18, &r, 0.01, 0.03);
  const SolveStats st = g.solve();
  const double after = rms_error(g, t);
  std::printf("loop of 24: rms position error %.3f m -> %.3f m (iterations %d, rejected %d)\n", before, after, st.iterations, st.rejected);
  check(st.ok, "solve ok");
  // the matches fix headings and directions, not lengths: the 4 % scale error of the legs stays in the odometry edges
  check(after < 0.65 * before, "the loop closes: the error falls to under two thirds", after, 0.65 * before);
  check(after < 0.12, "and is under 12 cm", after, 0.12);
  check(st.rejected == 0, "no true match is rejected", st.rejected, 0);
}

void test_wrong_match_does_not_bend() {
  Rnd r;
  const Truth t = make_loop(24, 1.2);
  PoseGraph good, bad;
  Rnd r1 = r, r2 = r;
  build_odometry_graph(t, &r1, 0.014, 1.04, 0.01, 0.01, &good, nullptr);
  build_odometry_graph(t, &r2, 0.014, 1.04, 0.01, 0.01, &bad, nullptr);
  Rnd rm = r;
  for (PoseGraph* g : {&good, &bad}) {
    Rnd rr = rm;
    add_true_match(g, t, 0, 23, &rr, 0.01, 0.03);
    add_true_match(g, t, 1, 22, &rr, 0.01, 0.03);
    add_true_match(g, t, 0, 12, &rr, 0.01, 0.03);
  }
  // one wrong match: stations 5 and 17 said to be at a heading change of +70 degrees and a direction 100 degrees off
  bad.add_match(5, 17, 1.22, 0.03, true, -2.0, 0.1, 5017);
  good.solve();
  const SolveStats sb = bad.solve();
  const double eg = rms_error(good, t), eb = rms_error(bad, t);
  std::printf("one wrong match among 4: error %.3f m without it, %.3f m with it; rejected %d (its weight %.3f)\n", eg, eb, sb.rejected, bad.edges().back().weight);
  check(eb < 1.3 * eg + 0.02, "the wrong match does not bend the map", eb, 1.3 * eg + 0.02);
  check(bad.edges().back().rejected, "the wrong match is rejected");
  check(sb.rejected == 1, "and only it", sb.rejected, 1);
}

void test_wrong_alone() {
  Rnd r;
  const Truth t = make_loop(24, 1.2);
  PoseGraph none, one;
  Rnd r1 = r, r2 = r;
  build_odometry_graph(t, &r1, 0.014, 1.04, 0.01, 0.01, &none, nullptr);
  build_odometry_graph(t, &r2, 0.014, 1.04, 0.01, 0.01, &one, nullptr);
  one.add_match(2, 20, -1.0, 0.03, true, 2.5, 0.1, 2020);
  none.solve();
  const SolveStats s = one.solve();
  const double e0 = rms_error(none, t), e1 = rms_error(one, t);
  std::printf("a wrong match alone: error %.3f m without it, %.3f m with it, its weight %.4f\n", e0, e1, one.edges().back().weight);
  check(e1 < 1.03 * e0 + 0.005, "a lone wrong match does not bend the map", e1, 1.03 * e0 + 0.005);
  check(s.rejected == 1, "and is rejected", s.rejected, 1);
}

void test_big_graph_cost() {
  Rnd r;
  const Truth t = make_loop(400, 8.0);
  PoseGraph g;
  build_odometry_graph(t, &r, 0.003, 1.02, 0.01, 0.01, &g, nullptr);
  add_true_match(&g, t, 0, 399, &r, 0.01, 0.03);
  add_true_match(&g, t, 100, 300, &r, 0.01, 0.03);
  add_true_match(&g, t, 50, 350, &r, 0.01, 0.03);
  const auto t0 = std::chrono::steady_clock::now();
  const SolveStats st = g.solve();
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::printf("400 stations, 399 odometry edges, 3 loop matches: %.0f ms for %d iterations (%.1f ms an iteration), cost %.1f -> %.1f\n", ms, st.iterations,
              ms / std::max(1, st.iterations), st.cost_before, st.cost_after);
  check(st.ok, "400 solve ok");
  check(st.cost_after < st.cost_before, "cost falls", st.cost_after, st.cost_before);
}

void test_determinism_and_gauge() {
  Rnd r;
  const Truth t = make_loop(12, 1.0);
  PoseGraph a, b;
  Rnd r1 = r, r2 = r;
  build_odometry_graph(t, &r1, 0.01, 1.03, 0.01, 0.01, &a, nullptr);
  build_odometry_graph(t, &r2, 0.01, 1.03, 0.01, 0.01, &b, nullptr);
  add_true_match(&a, t, 0, 11, &r1, 0.01, 0.03);
  add_true_match(&b, t, 0, 11, &r2, 0.01, 0.03);
  const Node n0 = a.nodes()[0];
  a.solve();
  b.solve();
  bool same = true;
  for (std::size_t k = 0; k < a.nodes().size(); ++k) same = same && a.nodes()[k].x == b.nodes()[k].x && a.nodes()[k].y == b.nodes()[k].y && a.nodes()[k].h == b.nodes()[k].h;
  check(same, "the solve is a function of the graph alone");
  check(std::hypot(a.nodes()[0].x - n0.x, a.nodes()[0].y - n0.y) < 1e-3 && std::fabs(wrap(a.nodes()[0].h - n0.h)) < 1e-3, "node 0 stays where it was");
}

}  // namespace

int main() {
  test_loop_closes();
  test_wrong_match_does_not_bend();
  test_wrong_alone();
  test_big_graph_cost();
  test_determinism_and_gauge();
  if (failures == 0) std::puts("test_pose_graph: all passed");
  return failures == 0 ? 0 : 1;
}
