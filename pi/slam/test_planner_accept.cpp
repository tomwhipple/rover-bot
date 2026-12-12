// Acceptance test of the explorer's planner (pi/slam/grid_planner.hpp), written from the rules in its header alone
// and sharing no code with it: a brute-force reference (a dense array, distances by scanning every occupied cell,
// path costs by relaxing every cell until nothing changes, a frontier search by flood fill with a std::set) against the
// planner on cases made by hand and on thousands of random grids, over rectangles that straddle tile edges and
// start places inside the clearance of a wall. Built with the repo's flags under ASan and UBSan.
//
// Per case it checks: the status; the frontier list (with the looked-at wedges taken out); the path cost to every cell
// of the rectangle; the goal cell, its total cost and its frontier's size; the path (starts at the rover, ends at the
// goal, each step allowed, its costs add up to the goal's); the leg (the furthest path cell within the stated length that
// a straight line over driven-through cells reaches); and that plan() and leg() allocate nothing.
//
// The off-limits rectangles (set_off_limits, off_limits.hpp) are cases made by hand: a fence across the way is gone round with no path cell
// inside the grown rectangle, a goal inside one is refused, a start inside one leaves by the shortest way and keeps out, and with no
// rectangle the plan is the same as without the feature. The random cases also run once more, on the same worlds, with the feature on
// and an empty list, against the same reference (which knows nothing of rectangles).
#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <new>
#include <random>
#include <set>
#include <utility>
#include <vector>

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

#include "grid_planner.hpp"

namespace {

using rover::TileGrid;
using namespace rover::slam;

int failures = 0;
long long checks = 0;

void check(bool ok, const char* what, long long a = 0, long long b = 0) {
  ++checks;
  if (!ok) {
    if (failures < 40) std::fprintf(stderr, "FAIL: %s (%lld vs %lld)\n", what, a, b);
    ++failures;
  }
}

const double kCell = static_cast<double>(0.05f);  // the grid's cell as the planner holds it (a float)

struct World {
  std::map<std::pair<int, int>, int> v;
  int get(int x, int y) const {
    auto it = v.find({x, y});
    return it == v.end() ? 0 : it->second;
  }
};

void put(TileGrid& g, World& w, int x, int y, int val) {
  g.add(x, y, val - w.get(x, y));
  if (val == 0) w.v.erase({x, y}); else w.v[{x, y}] = val;
}

// ---- the reference ----

struct Ref {
  CellRect r;
  int w = 0, h = 0;
  PlanParams p;
  std::vector<int> cls;  // 0 free, 1 occupied, 2 unknown, 3 uncertain
  std::vector<int> d2;   // squared distance in cells to the nearest occupied cell of the rectangle, capped
  std::vector<char> nearu;
  std::vector<long long> cost;
  int cap = 0, hard2 = 0, soft2 = 0, body2 = 0;
  int start = 0;

  int idx(int x, int y) const { return (y - r.min_cy) * w + (x - r.min_cx); }
  bool in(int x, int y) const { return x >= r.min_cx && x <= r.max_cx && y >= r.min_cy && y <= r.max_cy; }
  static int lim2(double r_m) {
    const double rc = r_m / kCell;
    return static_cast<int>(std::ceil(rc * rc)) - 1;
  }
  bool passable(int c) const { return cls[c] == 0 && d2[c] > hard2 && !nearu[c]; }
  bool escape(int c) const { return cls[c] == 0 && d2[c] > body2; }
  bool allowed(int a, int b, int dx, int dy) const {
    if (cls[b] == 1) return false;
    if (!(passable(b) || (escape(b) && d2[b] > d2[a]))) return false;
    if (dx != 0 && dy != 0 && (cls[a + dx] == 1 || cls[a + dy * w] == 1)) return false;
    return true;
  }

  void build(const World& wd, CellRect rect, double sx, double sy, const PlanParams& pp, const std::vector<NoGo>& nogo) {
    r = rect;
    p = pp;
    w = static_cast<int>(r.width());
    h = static_cast<int>(r.height());
    cls.assign(static_cast<std::size_t>(w * h), 0);
    for (int y = r.min_cy; y <= r.max_cy; ++y) {
      for (int x = r.min_cx; x <= r.max_cx; ++x) {
        const int v = wd.get(x, y);
        int c;
        if (v >= p.occupied_min) c = 1;
        else if (v <= p.free_max) c = 0;
        else if (std::abs(v) < p.known_min) c = 2;
        else c = 3;
        if (c != 1) {
          const double dx = (x + 0.5) * kCell - sx, dy = (y + 0.5) * kCell - sy;
          if (dx * dx + dy * dy <= p.self_free_m * p.self_free_m) c = 0;
        }
        cls[static_cast<std::size_t>(idx(x, y))] = c;
      }
    }
    for (const NoGo& g : nogo) {
      for (int y = r.min_cy; y <= r.max_cy; ++y) {
        for (int x = r.min_cx; x <= r.max_cx; ++x) {
          const double px = (x + 0.5) * kCell, py = (y + 0.5) * kCell;
          const double ax = g.ax, ay = g.ay, bx = g.bx, by = g.by;
          const double dx = bx - ax, dy = by - ay;
          const double l2 = dx * dx + dy * dy;
          double t = l2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / l2 : 0;
          t = std::max(0.0, std::min(1.0, t));
          const double ex = px - (ax + t * dx), ey = py - (ay + t * dy);
          if (ex * ex + ey * ey <= static_cast<double>(g.r) * g.r) cls[static_cast<std::size_t>(idx(x, y))] = 1;
        }
      }
    }
    hard2 = lim2(p.body_radius_m + p.margin_m);
    soft2 = lim2(p.body_radius_m + p.margin_m + p.soft_extra_m);
    body2 = lim2(p.body_radius_m);
    cap = soft2 + 1;
    d2.assign(static_cast<std::size_t>(w * h), cap);
    std::vector<std::pair<int, int>> occ;
    for (int y = r.min_cy; y <= r.max_cy; ++y)
      for (int x = r.min_cx; x <= r.max_cx; ++x)
        if (cls[static_cast<std::size_t>(idx(x, y))] == 1) occ.push_back({x, y});
    for (int y = r.min_cy; y <= r.max_cy; ++y) {
      for (int x = r.min_cx; x <= r.max_cx; ++x) {
        int best = cap;
        for (const auto& o : occ) {
          const int d = (o.first - x) * (o.first - x) + (o.second - y) * (o.second - y);
          if (d <= soft2 && d < best) best = d;
        }
        d2[static_cast<std::size_t>(idx(x, y))] = best;
      }
    }
    const int un2 = lim2(p.unknown_near_m);
    nearu.assign(static_cast<std::size_t>(w * h), 0);
    const int ur = static_cast<int>(std::ceil(std::sqrt(static_cast<double>(std::max(un2, 0))))) + 1;
    for (int y = r.min_cy; y <= r.max_cy; ++y) {
      for (int x = r.min_cx; x <= r.max_cx; ++x) {
        bool near = false;
        for (int dy = -ur; dy <= ur && !near; ++dy)
          for (int dx = -ur; dx <= ur; ++dx) {
            if (dx * dx + dy * dy > un2) continue;
            if (!in(x + dx, y + dy) || cls[static_cast<std::size_t>(idx(x + dx, y + dy))] == 2) {
              near = true;
              break;
            }
          }
        nearu[static_cast<std::size_t>(idx(x, y))] = near;
      }
    }
    // path costs: relax every cell until nothing changes
    const long long kInf = LLONG_MAX / 4;
    cost.assign(static_cast<std::size_t>(w * h), kInf);
    start = idx(TileGrid::cell_of(static_cast<float>(sx), 0.05f), TileGrid::cell_of(static_cast<float>(sy), 0.05f));
    cost[static_cast<std::size_t>(start)] = 0;
    for (bool changed = true; changed;) {
      changed = false;
      for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
          const int a = y * w + x;
          if (cost[static_cast<std::size_t>(a)] >= kInf) continue;
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              if (!dx && !dy) continue;
              const int bx = x + dx, by = y + dy;
              if (bx < 0 || bx >= w || by < 0 || by >= h) continue;
              const int b = by * w + bx;
              if (!allowed(a, b, dx, dy)) continue;
              long long step = (dx && dy) ? 14 : 10;
              if (d2[static_cast<std::size_t>(b)] <= soft2) step += p.soft_penalty;
              if (cost[static_cast<std::size_t>(a)] + step < cost[static_cast<std::size_t>(b)]) {
                cost[static_cast<std::size_t>(b)] = cost[static_cast<std::size_t>(a)] + step;
                changed = true;
              }
            }
          }
        }
      }
    }
  }

  // The straight line a -> b over cells (Bresenham), passable all along (the start cell is left, not checked).
  bool chord(int a, int b) const {
    int x = a % w, y = a / w;
    const int x1 = b % w, y1 = b / w;
    int prev = d2[static_cast<std::size_t>(a)];
    const int dx = std::abs(x1 - x), dy = std::abs(y1 - y);
    const int sx = x < x1 ? 1 : -1, sy = y < y1 ? 1 : -1;
    int err = dx - dy;
    while (!(x == x1 && y == y1)) {
      const int e2 = 2 * err;
      int nx = x, ny = y;
      if (e2 >= -dy) {
        err -= dy;
        nx += sx;
      }
      if (e2 <= dx) {
        err += dx;
        ny += sy;
      }
      if (nx != x && ny != y && (cls[static_cast<std::size_t>(y * w + nx)] == 1 || cls[static_cast<std::size_t>(ny * w + x)] == 1)) return false;
      const int c = ny * w + nx;
      if (!(passable(c) || (escape(c) && d2[static_cast<std::size_t>(c)] >= prev))) return false;
      prev = d2[static_cast<std::size_t>(c)];
      x = nx;
      y = ny;
    }
    return true;
  }
};

bool in_wedge(const Wedge& wd, double px, double py) {
  const double dx = px - wd.x, dy = py - wd.y;
  if (dx * dx + dy * dy > static_cast<double>(wd.r) * wd.r) return false;
  if (wd.half_angle >= 3.14159265358979) return true;
  if (dx == 0 && dy == 0) return true;
  double d = std::atan2(dy, dx) - static_cast<double>(wd.heading);
  while (d > M_PI) d -= 2 * M_PI;
  while (d < -M_PI) d += 2 * M_PI;
  return std::fabs(d) <= static_cast<double>(wd.half_angle);
}

// The frontiers from the definition: free cells with a 4-neighbour that is unknown, minus the wedges, 8-connected,
// of at least min_cells; the nearest cell to the centroid exactly.
std::vector<Frontier> ref_frontiers(const World& wd, CellRect r, const PlanParams& p, const std::vector<Wedge>& looked) {
  auto is_free = [&](int x, int y) { return wd.get(x, y) <= p.frontier_free_max; };
  auto is_unknown = [&](int x, int y) { return std::abs(wd.get(x, y)) < p.known_min; };
  std::set<std::pair<int, int>> fc;
  for (int y = r.min_cy; y <= r.max_cy; ++y) {
    for (int x = r.min_cx; x <= r.max_cx; ++x) {
      if (!is_free(x, y)) continue;
      if (!(is_unknown(x - 1, y) || is_unknown(x + 1, y) || is_unknown(x, y - 1) || is_unknown(x, y + 1))) continue;
      bool skip = false;
      for (const Wedge& w : looked) skip = skip || in_wedge(w, (x + 0.5) * kCell, (y + 0.5) * kCell);
      if (!skip) fc.insert({x, y});
    }
  }
  std::set<std::pair<int, int>> seen;
  std::vector<Frontier> out;
  for (const auto& s : fc) {
    if (seen.count(s)) continue;
    std::vector<std::pair<int, int>> comp, stack{s};
    seen.insert(s);
    while (!stack.empty()) {
      auto c = stack.back();
      stack.pop_back();
      comp.push_back(c);
      for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx) {
          std::pair<int, int> n{c.first + dx, c.second + dy};
          if ((dx || dy) && fc.count(n) && !seen.count(n)) {
            seen.insert(n);
            stack.push_back(n);
          }
        }
    }
    if (static_cast<int>(comp.size()) < p.min_frontier_cells) continue;
    Frontier f;
    f.cells = static_cast<int>(comp.size());
    f.min_cx = f.min_cy = INT_MAX;
    f.max_cx = f.max_cy = INT_MIN;
    long long sx = 0, sy = 0;
    for (auto& c : comp) {
      sx += c.first;
      sy += c.second;
      f.min_cx = std::min(f.min_cx, c.first);
      f.max_cx = std::max(f.max_cx, c.first);
      f.min_cy = std::min(f.min_cy, c.second);
      f.max_cy = std::max(f.max_cy, c.second);
    }
    const long long n = static_cast<long long>(comp.size());
    bool have = false;
    long long best = 0;
    for (auto& c : comp) {
      const long long dx = n * c.first - sx, dy = n * c.second - sy;
      const long long d = dx * dx + dy * dy;
      if (!have || d < best || (d == best && (c.second < f.near_cy || (c.second == f.near_cy && c.first < f.near_cx)))) {
        have = true;
        best = d;
        f.near_cx = c.first;
        f.near_cy = c.second;
      }
    }
    out.push_back(f);
  }
  return out;
}

bool frontier_less(const Frontier& a, const Frontier& b) {
  return std::tie(a.cells, a.min_cy, a.min_cx, a.max_cy, a.max_cx, a.near_cy, a.near_cx) <
         std::tie(b.cells, b.min_cy, b.min_cx, b.max_cy, b.max_cx, b.near_cy, b.near_cx);
}

bool frontier_eq(const Frontier& a, const Frontier& b) {
  return a.cells == b.cells && a.min_cx == b.min_cx && a.max_cx == b.max_cx && a.min_cy == b.min_cy && a.max_cy == b.max_cy &&
         a.near_cx == b.near_cx && a.near_cy == b.near_cy;
}

struct Case {
  World world;
  TileGrid* grid = nullptr;
  CellRect rect;
  double sx = 0, sy = 0;
  PlanParams p = [] {
    PlanParams q;
    q.start_unknown_m = 0;  // (the reference reads the rules without the patch a rover on unknown floor stands on: its own test is in test_explorer.cpp)
    return q;
  }();
  std::vector<NoGo> nogo;
  std::vector<Wedge> looked;
  double leg_max = 1.0;
};

// Runs one case against the planner and the reference; `expect_status` < 0 leaves the status to the reference.
void run_case(GridPlanner& pl, const Case& c, const char* tag) {
  Ref ref;
  ref.build(c.world, c.rect, c.sx, c.sy, c.p, c.nogo);
  const std::size_t before = g_allocations;
  const GridPlanner::Status st = pl.plan(*c.grid, c.rect, c.sx, c.sy, c.p, c.nogo.data(), c.nogo.size(), c.looked.data(), c.looked.size());
  const std::size_t after_plan = g_allocations;
  check(after_plan == before, "plan() allocates nothing", static_cast<long long>(after_plan - before), 0);
  // the frontiers
  std::vector<Frontier> want = ref_frontiers(c.world, c.rect, c.p, c.looked);
  std::vector<Frontier> got(pl.finder().begin(), pl.finder().end());
  std::sort(want.begin(), want.end(), frontier_less);
  std::sort(got.begin(), got.end(), frontier_less);
  bool same = want.size() == got.size();
  for (std::size_t i = 0; same && i < want.size(); ++i) same = frontier_eq(want[i], got[i]);
  check(same, tag, static_cast<long long>(got.size()), static_cast<long long>(want.size()));
  check(pl.frontiers() == static_cast<int>(want.size()), "frontier count", pl.frontiers(), static_cast<long long>(want.size()));
  // costs, every cell
  const long long kInf = LLONG_MAX / 4;
  bool costs_ok = true;
  for (int y = c.rect.min_cy; y <= c.rect.max_cy && costs_ok; ++y) {
    for (int x = c.rect.min_cx; x <= c.rect.max_cx; ++x) {
      const long long rc = ref.cost[static_cast<std::size_t>(ref.idx(x, y))];
      const std::int32_t pc = pl.cost_at(x, y);
      if ((rc >= kInf) != (pc == GridPlanner::kInf) || (rc < kInf && rc != pc)) {
        check(false, "path cost of a cell", pc, rc);
        costs_ok = false;
        break;
      }
    }
  }
  check(costs_ok, "path costs");
  // the goal
  const double approach_c = c.p.approach_max_m / kCell;
  long long best_total = -1;
  int best_cells = 0, best_cell = -1;
  int unreachable = 0;
  for (const Frontier& f : want) {
    bool any = false;
    for (int y = c.rect.min_cy; y <= c.rect.max_cy; ++y) {
      for (int x = c.rect.min_cx; x <= c.rect.max_cx; ++x) {
        const int ci = ref.idx(x, y);
        if (ref.cost[static_cast<std::size_t>(ci)] >= kInf) continue;
        const double dx = x - f.near_cx, dy = y - f.near_cy;
        const double dist = std::sqrt(dx * dx + dy * dy);
        if (dist > approach_c) continue;
        any = true;
        const long long total = ref.cost[static_cast<std::size_t>(ci)] + static_cast<long long>(c.p.approach_weight) * std::llround(dist * 10.0) / 10;
        if (best_total < 0 || total < best_total || (total == best_total && (f.cells > best_cells || (f.cells == best_cells && ci < best_cell)))) {
          best_total = total;
          best_cells = f.cells;
          best_cell = ci;
        }
      }
    }
    if (!any) ++unreachable;
  }
  const GridPlanner::Status want_status = best_total < 0 ? (want.empty() ? GridPlanner::kNoFrontier : GridPlanner::kNoReachable) : GridPlanner::kOk;
  check(st == want_status, "status", st, want_status);
  check(pl.frontiers_unreachable() == unreachable, "unreachable frontiers", pl.frontiers_unreachable(), unreachable);
  if (st != GridPlanner::kOk || want_status != GridPlanner::kOk) return;
  check(pl.goal_total() == best_total, "goal total", pl.goal_total(), best_total);
  check(pl.goal_cy() == c.rect.min_cy + best_cell / ref.w && pl.goal_cx() == c.rect.min_cx + best_cell % ref.w, "goal cell", pl.goal_cx(), c.rect.min_cx + best_cell % ref.w);
  check(pl.goal_frontier().cells == best_cells, "goal frontier size", pl.goal_frontier().cells, best_cells);
  // the path
  const std::size_t n = pl.path_size();
  check(n >= 1, "a path");
  long long sum = 0;
  bool path_ok = n >= 1;
  for (std::size_t k = 0; k < n && path_ok; ++k) {
    int x, y;
    pl.path_cell(k, &x, &y);
    const int ci = ref.idx(x, y);
    if (k == 0) {
      path_ok = ci == ref.start;
    } else {
      int px, py;
      pl.path_cell(k - 1, &px, &py);
      const int dx = x - px, dy = y - py;
      path_ok = std::abs(dx) <= 1 && std::abs(dy) <= 1 && (dx || dy) && ref.allowed(ref.idx(px, py), ci, dx, dy);
      sum += ((dx && dy) ? 14 : 10) + (ref.d2[static_cast<std::size_t>(ci)] <= ref.soft2 ? c.p.soft_penalty : 0);
    }
  }
  check(path_ok, "the path's steps are allowed and start at the rover");
  check(sum == pl.goal_cost(), "the path's costs add up to the goal's", sum, pl.goal_cost());
  if (path_ok && n >= 1) {
    int x, y;
    pl.path_cell(n - 1, &x, &y);
    check(ref.idx(x, y) == best_cell, "the path ends at the goal");
  }
  // the leg
  Leg leg;
  const std::size_t b0 = g_allocations;
  const bool has_leg = pl.leg(c.sx, c.sy, c.leg_max, &leg);
  check(g_allocations == b0, "leg() allocates nothing");
  check(has_leg == (n >= 2), "a leg when the path has a step", has_leg, n >= 2);
  if (has_leg && n >= 2) {
    std::size_t best = 1;
    for (std::size_t k = 1; k < n; ++k) {
      int x, y;
      pl.path_cell(k, &x, &y);
      const double len = std::hypot((x + 0.5) * kCell - c.sx, (y + 0.5) * kCell - c.sy);
      int x0, y0;
      pl.path_cell(0, &x0, &y0);
      if (k > 1 && len > c.leg_max) break;
      if (k > 1 && !ref.chord(ref.idx(x0, y0), ref.idx(x, y))) break;
      best = k;
    }
    int x, y;
    pl.path_cell(best, &x, &y);
    check(std::fabs(leg.x - (x + 0.5) * kCell) < 1e-9 && std::fabs(leg.y - (y + 0.5) * kCell) < 1e-9, "the leg's end", leg.x, (x + 0.5) * kCell);
    check(leg.last == (best + 1 == n), "the leg's last flag");
    check(std::fabs(leg.length - std::hypot(leg.x - c.sx, leg.y - c.sy)) < 1e-9, "the leg's length");
    check(std::fabs(leg.heading - std::atan2(leg.y - c.sy, leg.x - c.sx)) < 1e-9, "the leg's heading");
  }
}

// ---- random cases ----

struct Rng {
  std::mt19937_64 g;
  int uni(int lo, int hi) { return std::uniform_int_distribution<int>(lo, hi)(g); }
  double real(double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(g); }
  bool chance(double p) { return real(0, 1) < p; }
};

void paint(TileGrid& g, World& w, CellRect r, Rng& rng) {
  // free rooms
  for (int k = 0; k < rng.uni(1, 4); ++k) {
    const int x0 = rng.uni(r.min_cx - 2, r.max_cx), x1 = x0 + rng.uni(2, 25);
    const int y0 = rng.uni(r.min_cy - 2, r.max_cy), y1 = y0 + rng.uni(2, 25);
    for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x) put(g, w, x, y, -rng.uni(8, 50));
  }
  // walls and blobs
  for (int k = 0; k < rng.uni(0, 6); ++k) {
    const int x0 = rng.uni(r.min_cx, r.max_cx), y0 = rng.uni(r.min_cy, r.max_cy);
    const int lx = rng.uni(0, 12), ly = rng.uni(0, 12);
    for (int y = y0; y <= y0 + ly; ++y)
      for (int x = x0; x <= x0 + lx; ++x) put(g, w, x, y, rng.uni(8, 50));
  }
  // noise: stray cells of every kind (uncertain, unknown, occupied)
  for (int k = 0; k < rng.uni(0, 25); ++k) put(g, w, rng.uni(r.min_cx, r.max_cx), rng.uni(r.min_cy, r.max_cy), rng.uni(-30, 30));
}

void random_cases(int n, std::uint64_t seed, const OffLimits* off_limits = nullptr) {
  Rng rng{std::mt19937_64(seed)};
  GridPlanner pl(48, 48, 4096, 4096);
  pl.set_off_limits(off_limits);  // none by default: the planner without the off-limits feature
  for (int i = 0; i < n; ++i) {
    Case c;
    TileGrid grid(0.05f, 64);
    c.grid = &grid;
    const int ox = rng.chance(0.5) ? rng.uni(-70, 70) : rng.uni(-5, 5), oy = rng.chance(0.5) ? rng.uni(-70, 70) : rng.uni(-5, 5);
    c.rect.min_cx = ox;
    c.rect.min_cy = oy;
    c.rect.max_cx = ox + rng.uni(14, 47);
    c.rect.max_cy = oy + rng.uni(14, 47);
    paint(grid, c.world, c.rect, rng);
    c.p.body_radius_m = rng.chance(0.6) ? 0.10 : rng.real(0.05, 0.14);
    c.p.margin_m = rng.chance(0.6) ? 0.08 : rng.real(0.0, 0.12);
    c.p.off_margin_m = c.p.margin_m;  // (the reference reads one margin for the cells and the fences; the planner has two since rover-bot#123's close approach)
    c.p.soft_extra_m = rng.chance(0.6) ? 0.10 : rng.real(0.0, 0.2);
    c.p.unknown_near_m = rng.chance(0.6) ? 0.10 : rng.real(0.0, 0.2);
    c.p.approach_max_m = rng.chance(0.6) ? 0.60 : rng.real(0.1, 1.0);
    c.p.approach_weight = rng.chance(0.6) ? 14 : rng.uni(0, 40);
    c.p.min_frontier_cells = rng.chance(0.6) ? 4 : rng.uni(1, 8);
    c.p.self_free_m = rng.chance(0.6) ? 0.15 : rng.real(0.0, 0.3);
    if (rng.chance(0.3)) {
      c.p.free_max = -rng.uni(2, 12);
      c.p.known_min = rng.uni(2, 12);
      c.p.frontier_free_max = -rng.uni(2, 20);
    }
    // the rover: usually on a free cell, sometimes anywhere in the rectangle
    for (int tries = 0; tries < 60; ++tries) {
      const int cx = rng.uni(c.rect.min_cx, c.rect.max_cx), cy = rng.uni(c.rect.min_cy, c.rect.max_cy);
      c.sx = (cx + rng.real(0.05, 0.95)) * 0.05;
      c.sy = (cy + rng.real(0.05, 0.95)) * 0.05;
      if (c.world.get(cx, cy) <= -8 || tries > 40) break;
    }
    for (int k = 0; k < rng.uni(0, 3); ++k) {
      NoGo g;
      g.ax = static_cast<float>(rng.real(c.rect.min_cx * 0.05, c.rect.max_cx * 0.05));
      g.ay = static_cast<float>(rng.real(c.rect.min_cy * 0.05, c.rect.max_cy * 0.05));
      g.bx = static_cast<float>(g.ax + rng.real(-0.6, 0.6));
      g.by = static_cast<float>(g.ay + rng.real(-0.6, 0.6));
      g.r = static_cast<float>(rng.real(0.02, 0.15));
      c.nogo.push_back(g);
    }
    for (int k = 0; k < rng.uni(0, 3); ++k) {
      Wedge w;
      w.x = static_cast<float>(rng.real(c.rect.min_cx * 0.05, c.rect.max_cx * 0.05));
      w.y = static_cast<float>(rng.real(c.rect.min_cy * 0.05, c.rect.max_cy * 0.05));
      w.r = static_cast<float>(rng.real(0.1, 1.5));
      w.heading = static_cast<float>(rng.real(-3.14, 3.14));
      w.half_angle = rng.chance(0.2) ? 3.2f : static_cast<float>(rng.real(0.2, 3.0));
      c.looked.push_back(w);
    }
    c.leg_max = rng.chance(0.5) ? 1.0 : rng.real(0.1, 2.0);
    run_case(pl, c, "random: the frontier list");
  }
}

// ---- cases made by hand ----

void room(TileGrid& g, World& w, int x0, int y0, int x1, int y1, int v) {
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) put(g, w, x, y, v);
}

void hand_cases() {
  GridPlanner pl(80, 80, 4096, 4096);
  const PlanParams p;
  CellRect r;
  r.min_cx = -10;
  r.min_cy = -10;
  r.max_cx = 60;
  r.max_cy = 40;
  {  // a free room with unknown to the east: a frontier, a path to it, the leg points east
    TileGrid g(0.05f, 64);
    World w;
    room(g, w, -10, -10, 40, 40, -30);
    const GridPlanner::Status st = pl.plan(g, r, 0.025, 0.025, p, nullptr, 0, nullptr, 0);
    check(st == GridPlanner::kOk, "open room: a plan", st, 0);
    Leg leg;
    check(pl.leg(0.025, 0.025, 1.0, &leg), "open room: a leg");
    check(leg.length <= 1.0 + 1e-9 && leg.length > 0.5, "open room: the leg is about as long as asked", static_cast<long long>(leg.length * 100), 100);
  }
  {  // the candidates of a plan (rover-bot#148): every frontier with a way, the goal switchable to any of them, the leg then toward it
    TileGrid g(0.05f, 64);
    World w;
    room(g, w, -10, -10, 40, 20, -30);  // a room walled all round, with a doorway to unknown floor in the east wall and one in the north wall
    room(g, w, -12, -12, -11, 22, 30);
    room(g, w, -12, -12, 42, -11, 30);
    room(g, w, 41, -12, 42, 22, 30);
    room(g, w, -12, 21, 42, 22, 30);
    room(g, w, 41, 0, 42, 3, 0);    // the doorways: unknown cells in the wall
    room(g, w, 10, 21, 13, 22, 0);
    const GridPlanner::Status st = pl.plan(g, r, 0.025, 0.025, p, nullptr, 0, nullptr, 0);
    check(st == GridPlanner::kOk && pl.frontiers() >= 2, "candidates: a room open to the east and the north has two or more frontiers", pl.frontiers(), 2);
    int reachable = 0;
    for (int k = 0; k < pl.frontiers(); ++k) {
      GridPlanner::Candidate c;
      check(pl.candidate(k, &c), "candidates: each index reads");
      if (!c.reachable) continue;
      ++reachable;
      check(c.cells > 0 && c.path_m > 0.0 && c.cost > 0.0, "candidates: a reachable one has a size, a way and a cost", static_cast<long long>(c.path_m * 100));
      check(pl.nearest_candidate(c.x_m, c.y_m, 0.05) >= 0, "candidates: found again by place");
      check(pl.select(k) && pl.goal_index() == k, "candidates: select(k) makes it the goal", pl.goal_index(), k);
      Leg leg;
      check(pl.leg(0.025, 0.025, 1.0, &leg) && leg.length > 0.1, "candidates: and there is a leg toward it");
      // the leg points at the side the frontier is on: east (heading near 0) or north (near +90 degrees)
      const bool east = c.x_m > 1.9;  // the doorway in the east wall is at x = 2.1 m, the one in the north wall at y = 1.05 m
      const bool toward = east ? std::fabs(leg.heading) < 1.0 : leg.heading > 0.5;
      check(toward, "candidates: the leg heads toward the frontier's side", static_cast<long long>(leg.heading * 100), 0);
    }
    check(reachable >= 2, "candidates: two or more are reachable", reachable, 2);
    GridPlanner::Candidate none;
    check(!pl.candidate(pl.frontiers(), &none) && !pl.candidate(-1, &none), "candidates: an index out of range is refused");
    check(!pl.select(pl.frontiers()) && !pl.select(-1), "candidates: selecting one out of range changes nothing");
  }
  {  // fully unknown: no frontier at all
    TileGrid g(0.05f, 64);
    const GridPlanner::Status st = pl.plan(g, r, 0.025, 0.025, p, nullptr, 0, nullptr, 0);
    check(st == GridPlanner::kNoFrontier, "unknown everywhere: no frontier", st, GridPlanner::kNoFrontier);
  }
  {  // a wall with no gap between the rover and the only frontier: frontiers, none reachable
    TileGrid g(0.05f, 64);
    World w;
    room(g, w, -10, -10, 20, 40, -30);
    room(g, w, 21, -10, 24, 40, 30);        // the wall, over the whole height
    room(g, w, 25, -10, 40, 40, -30);       // floor the rover cannot get to (frontier at its east edge)
    const GridPlanner::Status st = pl.plan(g, r, 0.025, 0.025, p, nullptr, 0, nullptr, 0);
    check(st == GridPlanner::kOk && pl.goal_cx() < 21, "a wall between: the goal is on the rover's side", pl.goal_cx(), 21);
    check(pl.cost_at(30, 15) == GridPlanner::kInf, "a wall between: the far side is not reachable");
  }
  {  // a gap of 10 cells (0.5 m) in the wall: passable; a gap of 5 cells (0.25 m, under the body plus margin on both sides): not
    for (const int gap : {10, 5}) {
      TileGrid g(0.05f, 64);
      World w;
      room(g, w, -10, -10, 20, 40, -30);
      room(g, w, 21, -10, 24, 40, 30);
      room(g, w, 21, 10, 24, 10 + gap - 1, -30);
      room(g, w, 25, -10, 40, 40, -30);
      pl.plan(g, r, 0.025, 0.525, p, nullptr, 0, nullptr, 0);
      check((pl.cost_at(30, 12) != GridPlanner::kInf) == (gap == 10), "a gap in the wall: wide enough or not", pl.cost_at(30, 12), gap);
    }
  }
  {  // the close approach's clearance (rover-bot#123, docs/2026-12-09-close-approach.md): the body's half-width 0.083 m (the owner's tape measure) plus
     // 0.017 m, 0.100 m, two cells. Wall cells whose centres are 4 or more cells (0.20 m) apart leave a cell that is 2 cells from both: passable; 3 cells
     // (0.15 m): not. (The cell grid cannot tell 4 cells from 5: the middle cell is 2 cells from a wall in both; see the table below.)
    PlanParams q;
    q.body_radius_m = 0.083;
    q.margin_m = 0.017;
    q.unknown_near_m = 0.083;
    for (const int sep : {3, 4, 5, 6}) {
      TileGrid g(0.05f, 64);
      World w;
      room(g, w, -10, -10, 20, 40, -30);
      room(g, w, 21, -10, 24, 40, 30);
      room(g, w, 21, 10 + 1, 24, 10 + sep - 1, -30);  // the gap's free cells: sep - 1 of them between the wall cells at 10 and 10 + sep
      room(g, w, 21, 10, 24, 10, 30);
      room(g, w, 21, 10 + sep, 24, 40, 30);
      room(g, w, 25, -10, 40, 40, -30);
      pl.plan(g, r, 0.025, 0.525 + 0.025 * sep, q, nullptr, 0, nullptr, 0);
      check((pl.cost_at(30, 10 + sep / 2) != GridPlanner::kInf) == (sep >= 4), "a gap of wall cells sep apart, for a body 0.083 + 0.017: 4 cells yes, 3 no", sep, 4);
    }
    // The map draws a wall in the cell that holds its surface, so the cell's centre is up to 2.5 cm to either side of it: a gap of true width w is drawn
    // between wall cells that are w +- 5 cm apart (centre to centre). The share of the gap's positions (1 cm steps over a cell) that are driven:
    const double widths[] = {0.15, 0.165, 0.20, 0.225, 0.25, 0.275, 0.30, 0.35};
    for (const double wd : widths) {
      int pass = 0, n = 0;
      for (int ph = 0; ph < 5; ++ph) {
        TileGrid g(0.05f, 64);
        World w;
        const double a = 0.501 + 0.01 * ph;  // the left wall's surface (the gap's lower edge), y
        const double b = a + wd;               // the right wall's
        const int cl = TileGrid::cell_of(static_cast<float>(a), 0.05f), cr = TileGrid::cell_of(static_cast<float>(b), 0.05f);
        room(g, w, -10, -10, 20, 40, -30);
        room(g, w, 21, -10, 24, 40, 30);
        room(g, w, 21, cl + 1, 24, cr - 1, -30);
        room(g, w, 21, cl, 24, cl, 30);
        room(g, w, 21, cr, 24, cr, 30);
        room(g, w, 25, -10, 40, 40, -30);
        pl.plan(g, r, 0.025, 0.5 * (a + b), q, nullptr, 0, nullptr, 0);
        ++n;
        if (pl.cost_at(30, (cl + cr) / 2) != GridPlanner::kInf) ++pass;
        if (wd <= 0.151) check(pass == 0, "a gap narrower than the body (0.150 m against 0.165) is never driven", pass, 0);
        if (wd >= 0.199) check(pass == n, "a gap of 0.20 m (body and 3.5 cm) or more is always driven, whatever its place on the grid", pass, n);
      }
      std::printf("  gap of %.3f m (body 0.165): driven at %d of %d positions across a cell\n", wd, pass, n);
    }
  }
  {  // a no-go capsule across the only way
    TileGrid g(0.05f, 64);
    World w;
    room(g, w, -10, -10, 20, 40, -30);
    room(g, w, 21, -10, 24, 40, 30);
    room(g, w, 21, 10, 24, 30, -30);
    room(g, w, 25, -10, 40, 40, -30);
    NoGo n;
    n.ax = n.bx = 0.5f;
    n.ay = -0.6f;
    n.by = 2.1f;
    n.r = 0.1f;
    pl.plan(g, r, 0.025, 0.525, p, nullptr, 0, nullptr, 0);
    check(pl.cost_at(30, 15) != GridPlanner::kInf, "the way through the wall", pl.cost_at(30, 15), 0);
    pl.plan(g, r, 0.025, 0.525, p, &n, 1, nullptr, 0);
    check(pl.cost_at(30, 15) == GridPlanner::kInf, "a no-go across the way blocks it", pl.cost_at(30, 15), 0);
  }
  {  // the rectangle: too large, outside, empty
    TileGrid g(0.05f, 64);
    GridPlanner small(10, 10, 16, 64);
    check(small.plan(g, r, 0.025, 0.025, p, nullptr, 0, nullptr, 0) == GridPlanner::kTooLarge, "a rectangle over the size built for");
    CellRect e;
    check(pl.plan(g, e, 0.0, 0.0, p, nullptr, 0, nullptr, 0) == GridPlanner::kStartOutside, "an empty rectangle");
    check(pl.plan(g, r, 100.0, 100.0, p, nullptr, 0, nullptr, 0) == GridPlanner::kStartOutside, "a rover outside the rectangle");
  }
  {  // a frontier inside a looked-at wedge is not a frontier; one outside it is
    TileGrid g(0.05f, 64);
    World w;
    room(g, w, -10, -10, 40, 40, -30);
    Wedge all;
    all.x = 0.0f;
    all.y = 0.0f;
    all.r = 10.0f;
    all.half_angle = 3.2f;
    check(pl.plan(g, r, 0.025, 0.025, p, nullptr, 0, &all, 1) == GridPlanner::kNoFrontier, "a wedge over every frontier leaves none");
    Wedge none = all;
    none.r = 0.1f;
    check(pl.plan(g, r, 0.025, 0.025, p, nullptr, 0, &none, 1) == GridPlanner::kOk, "a wedge over nothing leaves them");
  }
  {  // started inside the clearance of a wall: it can leave
    TileGrid g(0.05f, 64);
    World w;
    room(g, w, -10, -10, 40, 40, -30);
    room(g, w, -10, 0, 40, 0, 30);          // a wall along y = 0.0 .. 0.05
    // the rover is 0.12 m above the wall: inside body + margin, outside the body
    check(pl.plan(g, r, 0.5, 0.17, p, nullptr, 0, nullptr, 0) == GridPlanner::kOk, "inside the clearance: a plan");
    Leg leg;
    check(pl.leg(0.5, 0.17, 1.0, &leg), "inside the clearance: a leg");
    check(leg.y > 0.17 || leg.x != 0.5, "inside the clearance: the leg does not go into the wall", static_cast<long long>(leg.y * 100), 17);
  }
}

// ---- off-limits rectangles (set_off_limits): the operator's, fenced before the run ----

// The distance from a point to a rectangle.
double rect_dist(double x, double y, double x0, double y0, double x1, double y1) {
  const double dx = std::max(std::max(x0 - x, 0.0), x - x1), dy = std::max(std::max(y0 - y, 0.0), y - y1);
  return std::sqrt(dx * dx + dy * dy);
}

// A path's cells as (cy + 2000) * 10000 + (cx + 2000), and back (the cells are within +-2000 here).
int path_cx(int c) { return c % 10000 - 2000; }
int path_cy(int c) { return c / 10000 - 2000; }

void off_limits_cases() {
  GridPlanner pl(80, 80, 4096, 4096);
  const PlanParams p;
  const double clear = p.body_radius_m + p.margin_m;  // the planner's clearance: what the rectangles are grown by
  CellRect r;
  r.min_cx = -10;
  r.min_cy = -25;
  r.max_cx = 60;
  r.max_cy = 40;
  // A corridor: free from x -0.5 to 2.0 m and 2.5 m wide (y -1.25 to 1.25 m), walled west, above and below, unknown to the east: one
  // frontier, straight ahead of the rover at (0.025, 0.025), the column x = 2.0 m. A doorway in the top wall, x 0.4 to 0.85 m, makes
  // a second one at the rectangle's top edge.
  const auto corridor = [](TileGrid& g, World& w, bool doorway) {
    room(g, w, -10, -25, 40, 25, -30);
    room(g, w, -11, -26, -11, 40, 30);
    room(g, w, -10, 26, 60, 40, 30);
    room(g, w, -10, -26, 60, -26, 30);
    if (doorway) room(g, w, 8, 26, 16, 40, -30);
  };
  // What a plan holds, to compare one with another.
  struct Plan {
    GridPlanner::Status status = GridPlanner::kOk;
    int gx = 0, gy = 0, cells = 0, unreachable = 0, frontiers = 0;
    std::int32_t cost = 0;
    std::vector<int> path;            // the path's cells, from the rover
    std::vector<std::int32_t> costs;  // the cost of every cell of the rectangle
    Leg leg;
    bool has_leg = false;
  };
  const auto snap = [&](TileGrid& g, double sx, double sy, Plan* out) {
    out->status = pl.plan(g, r, sx, sy, p, nullptr, 0, nullptr, 0);
    out->frontiers = pl.frontiers();
    out->unreachable = pl.frontiers_unreachable();
    if (out->status != GridPlanner::kOk) return;
    out->gx = pl.goal_cx();
    out->gy = pl.goal_cy();
    out->cells = pl.goal_frontier().cells;
    out->cost = pl.goal_cost();
    out->path.clear();
    for (std::size_t k = 0; k < pl.path_size(); ++k) {
      int x, y;
      pl.path_cell(k, &x, &y);
      out->path.push_back((y + 2000) * 10000 + x + 2000);
    }
    out->costs.clear();
    for (int y = r.min_cy; y <= r.max_cy; ++y)
      for (int x = r.min_cx; x <= r.max_cx; ++x) out->costs.push_back(pl.cost_at(x, y));
    out->has_leg = pl.leg(sx, sy, 1.0, &out->leg);
  };
  const auto same = [](const Plan& a, const Plan& b) {
    return a.status == b.status && a.gx == b.gx && a.gy == b.gy && a.cells == b.cells && a.unreachable == b.unreachable &&
           a.frontiers == b.frontiers && a.cost == b.cost && a.path == b.path && a.costs == b.costs && a.has_leg == b.has_leg &&
           (!a.has_leg || (a.leg.x == b.leg.x && a.leg.y == b.leg.y && a.leg.last == b.leg.last));
  };
  // Whether the centre of a cell is within `margin` of a rectangle (the rectangle grown by that margin).
  const auto in_zone = [](const OffLimits& off, int x, int y, double margin) { return off.near((x + 0.5) * kCell, (y + 0.5) * kCell, margin); };
  const auto cell_of_path = [](int c, int* x, int* y) {
    *x = path_cx(c);
    *y = path_cy(c);
  };

  OffLimits none;                          // the feature on, no rectangle
  OffLimits fence;                         // across the corridor's middle: the shortest path to the frontier crosses it
  fence.add(0.6, -0.5, 1.0, 0.5);
  OffLimits far_away;                      // one inside the top wall: no cell the rover could drive on is in its clearance
  far_away.add(0.0, 1.5, 0.3, 1.8);
  OffLimits east_fenced;                   // the frontier's own cells, with all they could be looked at from
  east_fenced.add(1.6, -1.0, 2.2, 1.0);
  OffLimits doorway_fenced = east_fenced;  // ... and the doorway stopped up short of its frontier
  doorway_fenced.add(0.35, 1.3, 0.85, 1.7);
  OffLimits spot;                          // the one the rover stands on
  spot.add(-0.2, -0.3, 0.4, 0.3);
  {  // without the feature; with it and no rectangle; with one far from the way: the same plan, cell for cell
    TileGrid g(0.05f, 64);
    World w;
    corridor(g, w, false);
    Plan plain, empty, far;
    pl.set_off_limits(nullptr);
    snap(g, 0.025, 0.025, &plain);
    check(plain.status == GridPlanner::kOk && plain.gx == 39 && plain.gy == 0 && plain.has_leg, "off limits: the plain plan goes straight to the frontier",
          plain.gx, 39);
    pl.set_off_limits(&none);
    snap(g, 0.025, 0.025, &empty);
    check(same(plain, empty), "off limits: with no rectangle the plan is the same as without the feature");
    pl.set_off_limits(&far_away);
    snap(g, 0.025, 0.025, &far);
    check(same(plain, far), "off limits: a rectangle that covers no drivable cell changes nothing");
    // and that path crosses the fence
    int crossed = 0;
    for (int c : plain.path) {
      int x, y;
      cell_of_path(c, &x, &y);
      if (rect_dist((x + 0.5) * kCell, (y + 0.5) * kCell, 0.6, -0.5, 1.0, 0.5) == 0.0) ++crossed;
    }
    check(crossed == 8, "off limits: the shortest path crosses the fence", crossed, 8);
  }
  {  // a fence across the way: the path goes round it, and no path cell lies inside the grown rectangle
    TileGrid g(0.05f, 64);
    World w;
    corridor(g, w, false);
    Plan plain, round;
    pl.set_off_limits(nullptr);
    snap(g, 0.025, 0.025, &plain);
    pl.set_off_limits(&fence);
    snap(g, 0.025, 0.025, &round);
    check(round.status == GridPlanner::kOk, "off limits: a fence across the way: a plan", round.status, GridPlanner::kOk);
    if (round.status != GridPlanner::kOk) return;
    check(round.cells == plain.cells && round.gy >= -2 && round.gy <= 2, "off limits: the same frontier, from the same place", round.gy, plain.gy);
    check(round.cost > plain.cost + 50, "off limits: going round costs more than the straight way", round.cost, plain.cost);
    bool outside = true, passes_in_front = false;
    int lowest_in_front = 1000;
    for (int c : round.path) {
      int x, y;
      cell_of_path(c, &x, &y);
      if (in_zone(fence, x, y, clear)) outside = false;
      if (x >= 12 && x <= 19) {  // in front of the fence: the path passes above it, clearance and all
        passes_in_front = true;
        lowest_in_front = std::min(lowest_in_front, y);
      }
    }
    check(outside, "off limits: no path cell lies inside the grown rectangle");
    check(passes_in_front && lowest_in_front >= 14, "off limits: the path goes round the fence", lowest_in_front, 14);
    check(!pl.passable_at(15, 0) && pl.cost_at(15, 0) == GridPlanner::kInf, "off limits: a cell inside is not reachable", pl.cost_at(15, 0), 0);
    check(!pl.passable_at(15, 13) && !pl.passable_at(15, -10) && pl.passable_at(15, 14), "off limits: the clearance is the planner's, 0.18 m");
    check(round.has_leg && !fence.segment_near(0.025, 0.025, round.leg.x, round.leg.y, clear - 0.05),
          "off limits: the first leg's line keeps clear of the fence");
    pl.set_off_limits(&none);
    Plan back;
    snap(g, 0.025, 0.025, &back);
    check(same(plain, back), "off limits: the list taken away, the plain plan again");
  }
  {  // a goal inside the grown rectangle is not reachable
    TileGrid g(0.05f, 64);
    World w;
    corridor(g, w, true);
    Plan open, fenced, both;
    pl.set_off_limits(nullptr);
    snap(g, 0.025, 0.025, &open);
    check(open.status == GridPlanner::kOk && open.gy == 0 && open.frontiers == 2 && open.unreachable == 0, "off limits: two frontiers, the nearer one chosen",
          open.frontiers, 2);
    // the frontier and every cell to look at it from are inside: it counts as unreachable, and the other frontier is chosen
    pl.set_off_limits(&east_fenced);
    snap(g, 0.025, 0.025, &fenced);
    check(fenced.status == GridPlanner::kOk && fenced.gy >= 26 && fenced.cells == 9 && fenced.frontiers == 2 && fenced.unreachable == 1,
          "off limits: a frontier fenced in is not gone for, the other one is", fenced.unreachable, 1);
    bool outside = fenced.status == GridPlanner::kOk;
    for (int c : fenced.path) {
      int x, y;
      cell_of_path(c, &x, &y);
      if (in_zone(east_fenced, x, y, clear)) outside = false;
    }
    check(outside, "off limits: the path to the other frontier keeps out of the grown rectangle");
    // the doorway's frontier is outside the grown rectangle, but every cell its path could come by is inside: refused too
    pl.set_off_limits(&doorway_fenced);
    snap(g, 0.025, 0.025, &both);
    check(both.status == GridPlanner::kNoReachable && both.frontiers == 2 && both.unreachable == 2, "off limits: a goal inside the grown rectangle is refused",
          both.status, GridPlanner::kNoReachable);
    // and the corridor's one frontier alone, fenced in: nothing to go for
    TileGrid g2(0.05f, 64);
    World w2;
    corridor(g2, w2, false);
    Plan only;
    pl.set_off_limits(&east_fenced);
    snap(g2, 0.025, 0.025, &only);
    check(only.status == GridPlanner::kNoReachable && only.frontiers == 1 && only.unreachable == 1, "off limits: the only frontier, fenced in: nothing to go for",
          only.status, GridPlanner::kNoReachable);
  }
  {  // a frontier that curves past a fence: its cell nearest its middle is inside the clearance, its middle is not. It is still
     // gone for, from a cell outside the clearance (dropping it would end a run with a frontier left to see)
    TileGrid g(0.05f, 64);
    World w;
    corridor(g, w, false);
    room(g, w, 20, -10, 30, 10, 0);  // a block of floor not seen yet, in the middle of the corridor: a ring of frontier cells about it
    OffLimits west_side;
    west_side.add(0.85, -0.3, 1.05, 0.3);  // over the ring's west side
    pl.set_off_limits(&west_side);
    Plan ring;
    snap(g, 0.025, 0.025, &ring);
    // the ring has 64 cells; the cell nearest its middle, (19, 0), is in the fence and its middle, (25, 0), is clear of it
    check(ring.status == GridPlanner::kOk && ring.cells == 64 && ring.unreachable == 0 && ring.frontiers == 2,
          "off limits: a frontier curving past a fence is still gone for", ring.cells, 64);
    bool outside = ring.status == GridPlanner::kOk;
    for (int c : ring.path) {
      int x, y;
      cell_of_path(c, &x, &y);
      if (in_zone(west_side, x, y, clear)) outside = false;
    }
    check(outside, "off limits: ... from a cell outside the clearance, by a path that keeps out of it");
  }
  {  // started on a fenced spot: it leaves by the shortest way, and from then on no path cell is inside the clearance again
    TileGrid g(0.05f, 64);
    World w;
    corridor(g, w, false);
    pl.set_off_limits(&spot);
    Plan out;
    snap(g, 0.025, 0.025, &out);
    check(out.status == GridPlanner::kOk && in_zone(spot, 0, 0, 0.0), "off limits: a start inside a rectangle: a plan", out.status, GridPlanner::kOk);
    if (out.status != GridPlanner::kOk) return;
    std::size_t k0 = 0;  // the first path cell outside the grown rectangle
    while (k0 < out.path.size()) {
      int x, y;
      cell_of_path(out.path[k0], &x, &y);
      if (!in_zone(spot, x, y, clear)) break;
      ++k0;
    }
    check(k0 >= 2 && k0 <= 10, "off limits: it leaves by the shortest way (the first cell outside comes within ten steps)", static_cast<long long>(k0), 10);
    bool stayed_out = k0 < out.path.size();
    for (std::size_t k = k0; stayed_out && k < out.path.size(); ++k) {
      int x, y;
      cell_of_path(out.path[k], &x, &y);
      if (in_zone(spot, x, y, clear)) stayed_out = false;
    }
    check(stayed_out, "off limits: once out, the path keeps out of the grown rectangle");
    check(out.gx == 39 && out.gy == 0, "off limits: and goes on to the frontier", out.gy, 0);
    check(out.has_leg && !spot.near(out.leg.x, out.leg.y, clear), "off limits: the first leg ends outside the clearance");
  }
  {  // started in the clearance of a fence, beside it: out of the clearance the same way, and never back in
    TileGrid g(0.05f, 64);
    World w;
    corridor(g, w, false);
    pl.set_off_limits(&fence);
    Plan out;
    snap(g, 0.8, -0.6, &out);  // 0.1 m below the fence's south edge
    check(out.status == GridPlanner::kOk, "off limits: a start in the clearance: a plan", out.status, GridPlanner::kOk);
    if (out.status != GridPlanner::kOk) return;
    std::size_t k0 = 0;
    while (k0 < out.path.size()) {
      int x, y;
      cell_of_path(out.path[k0], &x, &y);
      if (!in_zone(fence, x, y, clear)) break;
      ++k0;
    }
    bool stayed_out = k0 >= 1 && k0 <= 12 && k0 < out.path.size();
    for (std::size_t k = k0; stayed_out && k < out.path.size(); ++k) {
      int x, y;
      cell_of_path(out.path[k], &x, &y);
      if (in_zone(fence, x, y, clear)) stayed_out = false;
    }
    check(stayed_out, "off limits: out of the clearance within twelve steps, and never back in", static_cast<long long>(k0), 12);
  }
}

}  // namespace

int main(int argc, char** argv) {
  const int n = argc > 1 ? std::atoi(argv[1]) : 1500;
  const std::uint64_t seed = argc > 2 ? static_cast<std::uint64_t>(std::strtoull(argv[2], nullptr, 10)) : 20261206ULL;
  hand_cases();
  off_limits_cases();
  random_cases(n, seed);
  {  // the same worlds again with the off-limits feature on and no rectangle: against the same reference, which knows nothing of it
    OffLimits none;
    random_cases(n / 5, seed, &none);
  }
  std::printf("test_planner_accept: %lld checks, %d random cases, %d failures\n", checks, n, failures);
  return failures == 0 ? 0 : 1;
}
