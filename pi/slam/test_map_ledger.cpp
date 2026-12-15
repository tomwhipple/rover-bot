// Host test of the re-anchor (map_ledger.hpp, Mapper::reanchor, LiveCorrector::close_epoch / reanchor; rover-bot#45). Held to:
//   * with nothing moved the ledger gives the grids back bit for bit (the epochs' differences telescope, clamps and all);
//   * an epoch tied to one station follows it: a whole-cell move moves every cell by exactly that, a turn about the station leaves no holes;
//   * an epoch between two stations is blended along the leg: cells at the first follow it, at the second (and beyond: its sweep) the second;
//   * a continued map's tiles (the base) never move; overlapping epochs sum and clamp; a full ledger, or a grid with no room, refuses and changes nothing;
//   * a mapper's sonar sweep drawn at a pose and re-anchored by a whole-cell move is the sweep drawn at the moved pose, cell for cell;
//   * end to end through the corrector: a mark drawn at a drifted station ends where the graph's correction puts that station.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "live_correction.hpp"
#include "map_ledger.hpp"
#include "mapper.hpp"

namespace {

using namespace rover::slam;
using rover::TileGrid;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.6g, want %.6g)\n", what, got, want);
    ++failures;
  }
}
constexpr double kPi = 3.14159265358979323846;
constexpr float kCell = 0.05f;

bool same(const TileGrid& a, const TileGrid& b) {
  bool ok = a.tiles() == b.tiles();
  a.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    for (int k = 0; k < TileGrid::kTileSide * TileGrid::kTileSide; ++k)
      if (b.get(tx * TileGrid::kTileSide + k % TileGrid::kTileSide, ty * TileGrid::kTileSide + k / TileGrid::kTileSide) != cells[k]) ok = false;
  });
  return ok;
}
void copy(const TileGrid& from, TileGrid* to) {
  from.for_each_tile([&](int tx, int ty, const std::int8_t* cells) { std::memcpy(to->tile_cells(tx, ty), cells, TileGrid::kTileCells); });
}
// The cell holding a point (m).
int cell(double v) { return TileGrid::cell_of(static_cast<float>(v), kCell); }
void put(TileGrid* g, double x, double y, int v) { g->add(cell(x), cell(y), v); }
int at(const TileGrid& g, double x, double y) { return g.get(cell(x), cell(y)); }

EpochTag one_end(int node, double x, double y, double h) {
  EpochTag t;
  t.node[1] = node;
  t.at[1][0] = x;
  t.at[1][1] = y;
  t.at[1][2] = h;
  return t;
}

// Moves: epoch e's ends move by what the test says (indexed by the end's node); everything else stays.
struct Moves {
  std::vector<RigidMove> by_node;
  bool operator()(const EpochTag& t, RigidMove* a, RigidMove* b) const {
    for (int e = 0; e < 2; ++e)
      if (t.node[e] >= 0 && static_cast<std::size_t>(t.node[e]) < by_node.size()) *(e == 0 ? a : b) = by_node[static_cast<std::size_t>(t.node[e])];
    return true;
  }
};

void test_identity() {
  TileGrid g(kCell, 16);
  const TileGrid* cg[1] = {&g};
  TileGrid* mg[1] = {&g};
  const int lo[1] = {-50}, hi[1] = {100};
  for (int i = 0; i < 40; ++i) put(&g, 0.1 * i, 0.05 * i, 30);  // the base: a continued map's cells
  MapLedger lg(cg, 1, 1u << 20);
  check(lg.close(cg, EpochTag()), "identity: the base closes");
  for (int e = 0; e < 4; ++e) {  // four epochs that overlap and clamp
    for (int i = 0; i < 60; ++i) {
      const int v = ((i * 7 + e * 13) % 41) - 20;
      g.add(cell(0.07 * i - 1.0), cell(0.03 * i + 0.2 * e), v * 4);
      const std::int8_t c = g.get(cell(0.07 * i - 1.0), cell(0.03 * i + 0.2 * e));
      const int cl = std::max(-50, std::min(100, static_cast<int>(c)));
      g.add(cell(0.07 * i - 1.0), cell(0.03 * i + 0.2 * e), cl - c);
    }
    check(lg.close(cg, one_end(e, 0.5 * e, 0, 0)), "identity: an epoch closes");
  }
  TileGrid before(kCell, 16);
  copy(g, &before);
  check(lg.redraw(mg, lo, hi, [](const EpochTag&, RigidMove*, RigidMove*) { return false; }), "identity: the redraw runs");
  check(same(g, before), "identity: nothing moved gives the grid back bit for bit");
  check(lg.stats().cells_written == 0, "identity: no cell rewritten", static_cast<double>(lg.stats().cells_written), 0);
  Moves zero;
  zero.by_node.assign(4, RigidMove());
  check(lg.redraw(mg, lo, hi, zero), "identity: zero moves run");
  check(same(g, before), "identity: zero moves give the grid back bit for bit");
}

void test_one_end_moves() {
  TileGrid g(kCell, 16);
  const TileGrid* cg[1] = {&g};
  TileGrid* mg[1] = {&g};
  const int lo[1] = {-50}, hi[1] = {100};
  MapLedger lg(cg, 1, 1u << 20);
  lg.close(cg, EpochTag());  // empty base
  put(&g, 2.0, 0.0, 77);     // a stationary thing seen before station 0: the base would not have it, epoch 0 does
  put(&g, 2.0, 0.05, -20);
  lg.close(cg, one_end(0, 1.0, 0.0, 0.0));
  // Station 0 moved by (+0.25, -0.10): five and two cells.
  Moves mv;
  mv.by_node.push_back(RigidMove{0.25, -0.10, 0});
  check(lg.redraw(mg, lo, hi, mv), "translation: the redraw runs");
  check(at(g, 2.25, -0.10) == 77, "translation: the mark moved by five and two cells", at(g, 2.25, -0.10), 77);
  check(at(g, 2.25, -0.05) == -20, "translation: its neighbour too", at(g, 2.25, -0.05), -20);
  check(at(g, 2.0, 0.0) == 0, "translation: nothing left where it was", at(g, 2.0, 0.0), 0);
  // Moved back (the ledger keeps the drawing, not the last redraw): the grid is as drawn again.
  mv.by_node[0] = RigidMove();
  lg.redraw(mg, lo, hi, mv);
  check(at(g, 2.0, 0.0) == 77 && at(g, 2.25, -0.10) == 0, "translation: moved back from the drawing, not from the last redraw");

  // A turn of 7 degrees about the station: a 20 x 20 block keeps its cells, no holes inside.
  TileGrid h(kCell, 16);
  const TileGrid* ch[1] = {&h};
  TileGrid* mh[1] = {&h};
  MapLedger lh(ch, 1, 1u << 20);
  lh.close(ch, EpochTag());
  for (int i = 0; i < 20; ++i)
    for (int j = 0; j < 20; ++j) h.add(40 + i, 10 + j, -10);
  lh.close(ch, one_end(0, 2.5, 1.0, 0.3));
  const double now[3] = {2.5, 1.0, 0.3 + 7.0 * kPi / 180.0};
  Moves turn;
  turn.by_node.push_back(MapLedger::end_move(lh.tag(1), 1, now));
  check(lh.redraw(mh, lo, hi, turn), "turn: the redraw runs");
  int n = 0, holes = 0;
  const double c7 = std::cos(7.0 * kPi / 180.0), s7 = std::sin(7.0 * kPi / 180.0);
  for (int cy = 0; cy < 64; ++cy)
    for (int cx = 20; cx < 100; ++cx) {
      if (h.get(cx, cy) == -10) ++n;
      // inside the turned block (1.5 cells in from its edge)?
      const double px = (cx + 0.5) * 0.05 - 2.5, py = (cy + 0.5) * 0.05 - 1.0;
      const double ux = c7 * px + s7 * py + 2.5, uy = -s7 * px + c7 * py + 1.0;  // back where it was drawn
      if (ux > 2.0 + 0.075 && ux < 3.0 - 0.075 && uy > 0.5 + 0.075 && uy < 1.5 - 0.075 && h.get(cx, cy) != -10) ++holes;
    }
  check(std::abs(n - 400) <= 20, "turn: the block keeps its cells (within 5 %)", n, 400);
  check(holes == 0, "turn: no holes inside the turned block", holes, 0);
  check(std::fabs(turn.by_node[0].h - 7.0 * kPi / 180.0) < 1e-9, "turn: end_move turns by the station's turn", turn.by_node[0].h, 7.0 * kPi / 180.0);
  const double sx = std::cos(turn.by_node[0].h) * 2.5 - std::sin(turn.by_node[0].h) * 1.0 + turn.by_node[0].x;
  const double sy = std::sin(turn.by_node[0].h) * 2.5 + std::cos(turn.by_node[0].h) * 1.0 + turn.by_node[0].y;
  check(std::hypot(sx - 2.5, sy - 1.0) < 1e-9, "turn: about the station (the station's place stays)", std::hypot(sx - 2.5, sy - 1.0), 0);
}

void test_blend() {
  TileGrid g(kCell, 16);
  const TileGrid* cg[1] = {&g};
  TileGrid* mg[1] = {&g};
  const int lo[1] = {-50}, hi[1] = {100};
  MapLedger lg(cg, 1, 1u << 20);
  lg.close(cg, EpochTag());
  for (const double x : {0.025, 1.025, 2.025, 2.525}) put(&g, x, 0.525, 40);
  EpochTag t;  // the leg from station 0 at (0, 0.5) to station 1 at (2, 0.5)
  t.node[0] = 0;
  t.node[1] = 1;
  t.at[0][0] = 0.0;
  t.at[0][1] = 0.5;
  t.at[1][0] = 2.0;
  t.at[1][1] = 0.5;
  lg.close(cg, t);
  Moves mv;
  mv.by_node = {RigidMove(), RigidMove{0, 0.5, 0}};  // the second station moved 0.5 m sideways (ten cells)
  check(lg.redraw(mg, lo, hi, mv), "blend: the redraw runs");
  check(at(g, 0.025, 0.525) == 40, "blend: at the first station the cell stays", at(g, 0.025, 0.525), 40);
  check(at(g, 1.025, 0.775) == 40, "blend: half way it moves half (five cells)", at(g, 1.025, 0.775), 40);
  check(at(g, 2.025, 1.025) == 40, "blend: at the second station it follows it (ten cells)", at(g, 2.025, 1.025), 40);
  check(at(g, 2.525, 1.025) == 40, "blend: beyond it (its sweep) too", at(g, 2.525, 1.025), 40);
  check(at(g, 2.025, 0.525) == 0 && at(g, 1.025, 0.525) == 0, "blend: nothing left where the moved ones were");
}

void test_base_clamp_refusals() {
  TileGrid g(kCell, 2);
  const TileGrid* cg[1] = {&g};
  TileGrid* mg[1] = {&g};
  const int lo[1] = {-50}, hi[1] = {100};
  put(&g, 0.5, 0.5, 60);  // the continued map's
  MapLedger lg(cg, 1, 1u << 20);
  lg.close(cg, EpochTag());
  put(&g, 1.0, 1.0, 80);
  lg.close(cg, one_end(0, 0, 0, 0));
  put(&g, 1.0, 1.0, 80);  // 160, clamped by the "mapper" to 100: the epoch's difference is +20
  g.add(cell(1.0), cell(1.0), 100 - g.get(cell(1.0), cell(1.0)));
  lg.close(cg, one_end(1, 1, 1, 0));
  Moves mv;
  mv.by_node = {RigidMove{0.5, 0, 0}, RigidMove()};
  check(lg.redraw(mg, lo, hi, mv), "overlap: the redraw runs");
  check(at(g, 0.5, 0.5) == 60, "base: a continued map's cell never moves", at(g, 0.5, 0.5), 60);
  check(at(g, 1.5, 1.0) == 80, "overlap: the first epoch's +80 moved with its station", at(g, 1.5, 1.0), 80);
  check(at(g, 1.0, 1.0) == 20, "overlap: the second's +20 stayed", at(g, 1.0, 1.0), 20);
  mv.by_node = {RigidMove(), RigidMove()};
  lg.redraw(mg, lo, hi, mv);
  check(at(g, 1.0, 1.0) == 100, "overlap: together again they sum to the clamp", at(g, 1.0, 1.0), 100);

  // No room: the two epochs moved into two more tiles of a grid of two.
  TileGrid before(kCell, 2);
  copy(g, &before);
  mv.by_node = {RigidMove{10.0, 0, 0}, RigidMove{20.0, 0, 0}};
  check(!lg.redraw(mg, lo, hi, mv), "no room: refused");
  check(same(g, before), "no room: the grid is as it was");
  check(lg.stats().redraws_refused == 1, "no room: counted", static_cast<double>(lg.stats().redraws_refused), 1);

  // Full: a ledger of 3 cells takes the base (1) and refuses an epoch of 3 more.
  TileGrid f(kCell, 4);
  const TileGrid* cf[1] = {&f};
  TileGrid* mf[1] = {&f};
  put(&f, 0, 0, 5);
  MapLedger small(cf, 1, 3);
  check(small.close(cf, EpochTag()), "full: the base fits");
  put(&f, 1, 0, 5);
  put(&f, 2, 0, 5);
  put(&f, 3, 0, 5);
  check(!small.close(cf, one_end(0, 0, 0, 0)), "full: an epoch past the bound is refused");
  check(small.overflowed() && small.epochs() == 0 && small.stats().entries == 0, "full: the ledger stops and gives its memory back");
  TileGrid fb(kCell, 4);
  copy(f, &fb);
  check(!small.redraw(mf, lo, hi, Moves()), "full: a redraw is refused");
  check(same(f, fb), "full: the grid is as it was");
  check(small.stats().bytes == 0, "full: no bytes held after the stop");

  // The cap holds real memory: an epoch of 5 cells (capacity trimmed to 5, not push_back's growth) fits a cap of 6 (base 1 + 5) and not a cap of 5.
  for (int cap = 5; cap <= 6; ++cap) {
    TileGrid h(kCell, 4);
    const TileGrid* ch[1] = {&h};
    put(&h, 0, 0, 5);
    MapLedger l(ch, 1, static_cast<std::size_t>(cap));
    check(l.close(ch, EpochTag()), "bytes: the base fits");
    for (int i = 1; i <= 5; ++i) put(&h, i % 4, i / 4, 5);
    const bool ok = l.close(ch, one_end(0, 0, 0, 0));
    check(ok == (cap == 6), "bytes: the cap trips on the cells' capacity, at the exact bound", ok ? 1 : 0, cap == 6 ? 1 : 0);
    if (ok) {
      check(l.stats().entries == 6, "bytes: entries are the capacity, trimmed to the cells", static_cast<double>(l.stats().entries), 6);
      check(l.stats().bytes >= l.stats().entries * 4 && l.stats().bytes < l.stats().entries * 4 + 4 * 64 * 2,
            "bytes: the memory is the capacity plus a record per tile", static_cast<double>(l.stats().bytes), 0);
    }
  }
}

// A mapper's own sweep (the sonar, a wall 1.2 m ahead) at a pose, then re-anchored by whole cells, against the same sweep drawn at the moved pose.
MapConfig plain() {
  MapConfig c;
  c.head_ahead_m = 0;
  c.sonar_ahead_m = 0;
  c.axis_offset_deg = 0;
  c.pan_lag_ns = 0;
  c.surface_layers = false;
  return c;
}
void sweep(Mapper* m, std::int64_t* t, double x, double y, double h) {
  const std::int64_t end = *t + 4000000000LL;
  std::int64_t ns = *t, np = *t;
  while (ns < end || np < end) {
    if (ns <= np && ns < end) {
      const double f = static_cast<double>(ns - *t) / 4e9, pan = -60.0 + 120.0 * f;
      const double a = pan * kPi / 180.0;
      double best = 1e9;
      for (int k = -30; k <= 30; ++k) {
        const double c = std::cos(a + k * kPi / 180.0);
        if (c > 1e-6) best = std::min(best, 1.2 / c);
      }
      m->on_state(ns, true, pan, true, best > 3.7 ? 373.0 : std::round(best * 100.0));
      ns += 50000000;
    } else {
      PoseIn p;
      p.t_ns = np;
      p.valid = true;
      p.x = x;
      p.y = y;
      p.heading = h;
      p.var_x = p.var_y = p.var_h = 1e-8;
      m->on_pose(p);
      np += 66000000;
    }
  }
  *t = end + 1000000000LL;
  PoseIn p;
  p.t_ns = *t;
  p.valid = true;
  p.x = x;
  p.y = y;
  p.heading = h;
  m->on_pose(p);
}

void test_mapper_sweep() {
  MapConfig c = plain();
  c.ledger_max_entries = 1u << 20;
  Mapper live(c);
  MapConfig c0 = plain();
  Mapper ref(c0);
  std::int64_t t1 = 1000000000LL, t2 = 1000000000LL;
  check(live.ledger_on(), "mapper: the ledger is on with ledger_max_entries");
  sweep(&live, &t1, 0.0, 0.0, 0.0);
  live.finish();
  check(live.ledger_close(one_end(0, 0, 0, 0)), "mapper: the epoch closes");
  sweep(&ref, &t2, 0.30, -0.15, 0.0);  // the corrected pose: six and three cells over
  ref.finish();
  Moves mv;
  mv.by_node.push_back(RigidMove{0.30, -0.15, 0});
  const std::uint64_t rev = live.grid().revision();
  check(live.reanchor(mv), "mapper: the re-anchor runs");
  check(live.grid().revision() > rev && live.redraws() == 1, "mapper: one new revision, counted as a redraw");
  int occ = 0;
  ref.grid().for_each_tile([&](int, int, const std::int8_t* cells) {
    for (std::size_t k = 0; k < TileGrid::kTileCells; ++k) occ += cells[k] >= 24 ? 1 : 0;
  });
  check(occ >= 3, "mapper: the reference sweep marks the wall", occ, 3);
  bool eq = true;
  ref.grid().for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    for (int k = 0; k < TileGrid::kTileSide * TileGrid::kTileSide; ++k)
      if (live.grid().get(tx * TileGrid::kTileSide + k % TileGrid::kTileSide, ty * TileGrid::kTileSide + k / TileGrid::kTileSide) != cells[k]) eq = false;
  });
  live.grid().for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    for (int k = 0; k < TileGrid::kTileSide * TileGrid::kTileSide; ++k)
      if (ref.grid().get(tx * TileGrid::kTileSide + k % TileGrid::kTileSide, ty * TileGrid::kTileSide + k / TileGrid::kTileSide) != cells[k]) eq = false;
  });
  check(eq, "mapper: the re-anchored sweep is the sweep drawn at the corrected pose, cell for cell");
  Mapper off(plain());
  check(!off.ledger_on() && !off.ledger_close(EpochTag()) && !off.reanchor(mv), "mapper: no ledger without ledger_max_entries; the re-anchor refuses");
}

// End to end through the corrector: a drifting square tour, a matcher that knows the truth (test_live_shadow.cpp's), a mark drawn ahead of each station
// at the pose the map frame had then. After the last station the marks of the stations the loop closure moved are re-anchored to the graph's poses.
std::vector<Pose2> tour() {
  return {{0, 0, 0}, {1.5, 0, 0}, {3, 0, kPi / 2}, {3, 1.5, kPi / 2}, {3, 3, kPi}, {1.5, 3, kPi}, {0, 3, -kPi / 2}, {0, 1.5, -kPi / 2}, {0.04, 0.06, 3 * kPi / 180}};
}

void test_corrector_end_to_end() {
  const std::vector<Pose2> truth = tour();
  LiveCorrectionConfig cfg;
  cfg.apply = true;
  cfg.reanchor = true;
  cfg.redraw = false;
  cfg.corr.screen = false;
  MapConfig mc = plain();
  mc.ledger_max_entries = 1u << 20;
  Mapper m(mc);
  LiveCorrector lc(cfg, mc);
  lc.set_matcher([&](const StationRec& a, const StationRec& b, bool, double, double, double) {
    PairMatch pm;
    const int i = static_cast<int>(a.id), j = static_cast<int>(b.id);
    const Pose2& ta = truth[static_cast<std::size_t>(i)];
    const Pose2& tb = truth[static_cast<std::size_t>(j)];
    if (std::abs(i - j) < 2 || std::hypot(ta.x - tb.x, ta.y - tb.y) > 1.2) return pm;
    const Pose2 rel = between(ta, tb);
    pm.ok = true;
    pm.tv.ok = true;
    pm.tv.delta = rel.h;
    pm.tv.sd_delta = 1.0 * kPi / 180.0;
    pm.tv.translation = true;
    pm.tv.alpha = std::atan2(rel.y + std::sin(rel.h) * 0.08, rel.x + (std::cos(rel.h) - 1.0) * 0.08);
    pm.tv.sd_alpha = 2.0 * kPi / 180.0;
    return pm;
  });
  // The odometry: each leg's truth with a heading error of 2 degrees a leg (it drifts).
  Pose2 odom{0, 0, 0};
  std::vector<Pose2> odoms;
  int reanchors = 0;
  TileGrid* g = nullptr;
  (void)g;
  for (std::size_t k = 0; k < truth.size(); ++k) {
    if (k > 0) {
      Pose2 leg = between(truth[k - 1], truth[k]);
      leg.h += 2.0 * kPi / 180.0;
      odom = compose(odom, leg);
    }
    odoms.push_back(odom);
    // The mark: 0.6 m ahead of the station, drawn where the map frame had it (C o odometry).
    const Pose2 mp = compose(lc.correction(), odom);
    const Pose2 mark = compose(mp, Pose2{0.6, 0, 0});
    const_cast<TileGrid&>(m.grid()).add(cell(mark.x), cell(mark.y), 50 + static_cast<int>(k));
    Station st;
    st.id = static_cast<std::uint32_t>(k);
    st.x = odom.x;
    st.y = odom.y;
    st.heading = odom.h;
    st.t_end_ns = static_cast<std::int64_t>(k + 1) * 10000000000LL;
    for (int c = 0; c < 9; ++c) st.cov[c] = 0;
    st.cov[0] = st.cov[4] = 0.0004 * static_cast<double>(k + 1);
    st.cov[8] = 0.0012 * static_cast<double>(k + 1);
    check(lc.close_epoch(&m, st, nullptr), "end to end: the epoch closes before the station");
    const LiveCorrector::Result r = lc.add_station(st, {});
    if (r.redraw && lc.reanchor(&m)) ++reanchors;
  }
  check(reanchors >= 1, "end to end: the loop closure re-anchored the map", reanchors, 1);
  check(lc.stats().reanchor_max_move_m > 0.1, "end to end: it moved a station by more than two cells (the test is not empty)", lc.stats().reanchor_max_move_m, 0.1);
  check(lc.stats().reanchors == static_cast<std::uint64_t>(reanchors), "end to end: counted", static_cast<double>(lc.stats().reanchors), reanchors);
  // Every mark is now 0.6 m ahead of its station's graph pose (to within a cell and a half: resampling and the blend along the leg).
  int found = 0;
  double worst = 0;
  for (std::size_t k = 0; k < truth.size(); ++k) {
    const Pose2 gp = lc.corrector().map_pose_of(static_cast<int>(k));
    const Pose2 want = compose(gp, Pose2{0.6, 0, 0});
    double best = 1e9;
    m.grid().for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
      for (int i = 0; i < TileGrid::kTileSide * TileGrid::kTileSide; ++i) {
        if (cells[i] != 50 + static_cast<int>(k)) continue;
        const double x = (tx * TileGrid::kTileSide + i % TileGrid::kTileSide + 0.5) * 0.05, y = (ty * TileGrid::kTileSide + i / TileGrid::kTileSide + 0.5) * 0.05;
        best = std::min(best, std::hypot(x - want.x, y - want.y));
      }
    });
    if (best < 1e8) ++found;
    worst = std::max(worst, best);
  }
  check(found == static_cast<int>(truth.size()), "end to end: every station's mark is on the map", found, static_cast<double>(truth.size()));
  check(worst <= 0.075, "end to end: every mark is where the graph has its station (within 1.5 cells)", worst, 0.075);
  // And the graph has the last station near the truth (the correction was worth making).
  const Pose2 last = lc.corrector().map_pose_of(static_cast<int>(truth.size() - 1));
  const Pose2 raw = odoms.back();
  check(std::hypot(last.x - truth.back().x, last.y - truth.back().y) < std::hypot(raw.x - truth.back().x, raw.y - truth.back().y),
        "end to end: the graph's last station is nearer the truth than the odometry's");
}

}  // namespace

int main() {
  test_identity();
  test_one_end_moves();
  test_blend();
  test_base_clamp_refusals();
  test_mapper_sweep();
  test_corrector_end_to_end();
  if (failures != 0) {
    std::fprintf(stderr, "test_map_ledger: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("test_map_ledger: ok\n");
  return 0;
}
