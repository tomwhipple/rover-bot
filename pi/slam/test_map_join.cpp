// Host test of joining two saved maps (pi/slam/map_join.hpp, rover-bot#164). Synthetic maps written through map_dir.hpp: a room's walls drawn
// from each map's stations at their SAVED poses (map B's odometry drifts: 0.4 degrees of turn and 2 % of length a leg), and a stand-in
// matcher that knows the true poses (the matcher's own tests are test_station_match and test_match_real). Checks:
//   split    one tour split in two, B in a frame turned 25 degrees and moved (1.3, -0.7) m: T found from the matches alone, the join's B stations
//            nearer the truth than T o saved, the walls of the joined grid on the true walls, every station and keyframe in the new map with
//            unique ids, B's stuck mark and off-limits rectangle carried to their true places, and A and B byte for byte as they were;
//   wrong    the same with one confident wrong match: refused, "contradict", nothing written;
//   thin     only B's first station matches: refused as too thin;
//   home     both maps begun on the home marker, no match at all: joined on the home alone;
//   home-bad both say home but B's frame is really turned: the matches contradict the home, refused;
//   handover B begun where A ended (A's saved last pose), checked by A's last station against B's first; and a wrong hand-over refused;
//   b-home   only B has home: the joined map is in B's frame, its home is B's.
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "map_join.hpp"

namespace {

using namespace rover::slam;
using rover::TileGrid;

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
  std::uint64_t s = 0x9E3779B97F4A7C15ull;
  double u() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return static_cast<double>(s >> 11) / 9007199254740992.0;
  }
  double n() {
    const double a = std::max(u(), 1e-12), b = u();
    return std::sqrt(-2 * std::log(a)) * std::cos(6.283185307179586 * b);
  }
};

std::string temp_root() {
  const char* base = std::getenv("TMPDIR");
  if (base == nullptr || *base == '\0') base = "/tmp";
  std::string t = std::string(base) + "/rover-mapjoin-XXXXXX";
  std::vector<char> buf(t.begin(), t.end());
  buf.push_back('\0');
  if (mkdtemp(buf.data()) == nullptr) std::exit(1);
  return buf.data();
}

// Every regular file under dir (recursively) with its CRC-32: what "untouched" is checked against.
void snapshot(const std::string& dir, std::map<std::string, std::uint32_t>* out) {
  DIR* d = ::opendir(dir.c_str());
  if (d == nullptr) return;
  std::vector<std::string> names;
  while (const dirent* e = ::readdir(d)) {
    const std::string n = e->d_name;
    if (n != "." && n != "..") names.push_back(n);
  }
  ::closedir(d);
  for (const std::string& n : names) {
    const std::string p = dir + "/" + n;
    struct stat st;
    if (::stat(p.c_str(), &st) != 0) continue;
    if (S_ISDIR(st.st_mode)) {
      snapshot(p, out);
    } else {
      std::vector<unsigned char> b;
      map_dir_detail::read_whole(p, &b);
      (*out)[p] = rover::slam::crc32(b.data(), b.size());
    }
  }
}

void remove_tree(const std::string& dir) {
  DIR* d = ::opendir(dir.c_str());
  if (d == nullptr) return;
  std::vector<std::string> names;
  while (const dirent* e = ::readdir(d)) {
    const std::string n = e->d_name;
    if (n != "." && n != "..") names.push_back(n);
  }
  ::closedir(d);
  for (const std::string& n : names) {
    const std::string p = dir + "/" + n;
    struct stat st;
    if (::lstat(p.c_str(), &st) == 0 && S_ISDIR(st.st_mode)) remove_tree(p);
    else ::unlink(p.c_str());
  }
  ::rmdir(dir.c_str());
}

// ---- the world: a room, two tours ----
constexpr double kX0 = -0.6, kX1 = 4.2, kY0 = -0.6, kY1 = 1.8;  // the room's walls
constexpr double kCell = 0.05;

std::vector<Pose2> tour_a() {
  return {{0, 0, 0},           {0.6, 0, 0},         {1.2, 0, 0},       {1.8, 0, 0},       {2.4, 0, kPi / 2}, {2.4, 0.6, kPi / 2},
          {2.4, 1.2, kPi},     {1.8, 1.2, kPi},     {1.2, 1.2, kPi},   {0.6, 1.2, kPi},   {0, 1.2, -kPi / 2}, {0, 0.6, -kPi / 2}};
}
std::vector<Pose2> tour_b() {
  return {{1.78, 0.04, 0.03}, {2.40, 0.03, 1.55}, {2.42, 0.62, 1.60}, {3.0, 0.6, 0},   {3.6, 0.6, kPi / 2},
          {3.6, 1.2, kPi},    {3.0, 1.2, kPi},    {2.43, 1.18, 3.12}, {1.82, 1.22, 3.16}, {1.2, 1.25, 3.10}};
}

// The saved poses of a tour whose odometry drifts (turn bias and length scale a leg), in a frame `frame` (saved = frame^-1 o odometry).
std::vector<Pose2> saved_of(const std::vector<Pose2>& truth, const Pose2& frame, double bias_deg, double scale) {
  std::vector<Pose2> out;
  Pose2 odo = truth.front();
  for (std::size_t k = 0; k < truth.size(); ++k) {
    if (k > 0) {
      Pose2 leg = between(truth[k - 1], truth[k]);
      leg.x *= scale;
      leg.y *= scale;
      leg.h = geom::wrap(leg.h + rad(bias_deg));
      odo = compose(odo, leg);
    }
    out.push_back(compose(inverse(frame), odo));
  }
  return out;
}

struct MapSpec {
  std::string id;
  std::vector<Pose2> truth, saved;
  std::uint32_t first_id = 0;
  bool home = false;
  bool last_pose = false;
  Pose2 last;
  std::int64_t saved_ns = 1000;
  bool off_limits = false;       // a rectangle at the world's (3.2..3.5, 0.9..1.1), drawn as the station nearest it saw it
  bool stuck = false;            // a stuck mark at the world's (3.9, 0.3)
};

// A world point as the map draws it: seen from the station nearest it (truth), placed by that station's saved pose.
Pose2 drawn(const MapSpec& m, double wx, double wy, bool* near) {
  std::size_t best = 0;
  for (std::size_t k = 1; k < m.truth.size(); ++k)
    if (std::hypot(m.truth[k].x - wx, m.truth[k].y - wy) < std::hypot(m.truth[best].x - wx, m.truth[best].y - wy)) best = k;
  *near = std::hypot(m.truth[best].x - wx, m.truth[best].y - wy) <= 1.6;
  return compose(m.saved[best], between(m.truth[best], Pose2{wx, wy, 0}));
}

using Cells = std::map<std::pair<int, int>, std::array<std::int8_t, TileGrid::kTileCells>>;
void set_cell(Cells* c, double x, double y, std::int8_t v) {
  const int cx = static_cast<int>(std::floor(x / kCell)), cy = static_cast<int>(std::floor(y / kCell));
  auto& t = (*c)[{TileGrid::tile_of(cx), TileGrid::tile_of(cy)}];
  t[static_cast<std::size_t>(TileGrid::in_tile(cy)) * 64 + static_cast<std::size_t>(TileGrid::in_tile(cx))] = v;
}

FeatureSet features(std::uint32_t seed) {
  FeatureSet f;
  f.width = 648;
  f.height = 486;
  for (std::uint32_t i = 0; i < 20; ++i) {
    KeyPointRec k;
    k.x = static_cast<float>(i * 7 + seed % 13);
    k.y = static_cast<float>(i * 5);
    k.size = 31;
    k.response = 0.01f * static_cast<float>(i);
    f.points.push_back(k);
  }
  f.descriptors.resize(20 * kDescriptorBytes);
  for (std::size_t i = 0; i < f.descriptors.size(); ++i) f.descriptors[i] = static_cast<unsigned char>(i * 13 + seed);
  return f;
}

bool write_map(const std::string& root, const MapSpec& m) {
  MapDir md(root, m.id);
  std::uint64_t seq = 0;
  if (!md.open(&seq)) return false;
  RevisionInfo info;
  info.seq = seq;
  info.map_revision = 1;
  info.saved_wall_ns = m.saved_ns;
  info.clean = true;
  info.boot_id = "boot-" + m.id;
  info.cell_m = static_cast<float>(kCell);
  info.has_home = true;
  info.home_marker = m.home;
  info.have_last_pose = m.last_pose;
  info.last_x = m.last.x;
  info.last_y = m.last.y;
  info.last_heading = m.last.h;
  for (std::size_t k = 0; k < m.saved.size(); ++k) {
    Station s;
    s.id = m.first_id + static_cast<std::uint32_t>(k);
    s.t_stop_ns = 1000000000LL * static_cast<std::int64_t>(k + 1);
    s.t_end_ns = s.t_stop_ns + 3000000000LL;
    s.x = m.saved[k].x;
    s.y = m.saved[k].y;
    s.heading = m.saved[k].h;
    const double cov[9] = {0.0009, 0, 0, 0, 0.0009, 0, 0, 0, 0.0004};
    for (int c = 0; c < 9; ++c) s.cov[c] = cov[c];
    s.n_keyframes = 1;
    s.keyframe_ids[0] = 1000 + s.id;
    StationRow row;
    row.id = s.id;
    row.x = s.x;
    row.y = s.y;
    row.heading = s.heading;
    for (int c = 0; c < 9; ++c) row.cov[c] = cov[c];
    row.t_stop_boot_ns = s.t_stop_ns;
    row.stamp_wall_ns = m.saved_ns - 100 + static_cast<std::int64_t>(k);
    row.keyframe_ids.push_back(s.keyframe_ids[0]);
    row.has_odom = true;
    row.odom_x = s.x;
    row.odom_y = s.y;
    row.odom_h = s.heading;
    const double leg[9] = {0.0004, 0, 0, 0, 0.0004, 0, 0, 0, 0.0003};
    for (int c = 0; c < 9; ++c) row.leg_cov[c] = leg[c];
    KeyframeRow kf;
    kf.id = s.keyframe_ids[0];
    kf.station_id = s.id;
    kf.x = s.x;
    kf.y = s.y;
    kf.heading = s.heading;
    std::vector<unsigned char> jpeg(200 + k);
    for (std::size_t i = 0; i < jpeg.size(); ++i) jpeg[i] = static_cast<unsigned char>(i * 3 + k);
    if (!md.write_keyframe(&kf, 77, jpeg.data(), jpeg.size(), features(kf.id))) return false;
    if (!md.write_station(s, row.stamp_wall_ns)) return false;
    info.keyframes.push_back(kf);
    info.stations.push_back(row);
  }
  // the walls (log-odds 60) and the free floor (-20) within 1.6 m of a station, drawn at the saved poses
  Cells occ, stuck;
  for (int ix = 0; kX0 + 0.3 + 0.02 * ix < kX1 - 0.2; ++ix)
    for (int iy = 0; kY0 + 0.3 + 0.02 * iy < kY1 - 0.2; ++iy) {
      const double x = kX0 + 0.3 + 0.02 * ix, y = kY0 + 0.3 + 0.02 * iy;
      bool near = false;
      const Pose2 p = drawn(m, x, y, &near);
      if (near) set_cell(&occ, p.x, p.y, -20);
    }
  for (int it = 0; it <= 500; ++it) {
    const double t = it / 500.0;
    const double wx[4] = {kX0 + t * (kX1 - kX0), kX0 + t * (kX1 - kX0), kX0, kX1};
    const double wy[4] = {kY0, kY1, kY0 + t * (kY1 - kY0), kY0 + t * (kY1 - kY0)};
    for (int w = 0; w < 4; ++w) {
      bool near = false;
      const Pose2 p = drawn(m, wx[w], wy[w], &near);
      if (near) set_cell(&occ, p.x, p.y, 60);
    }
  }
  if (m.stuck) {
    bool near = false;
    const Pose2 p = drawn(m, 3.9, 0.3, &near);
    set_cell(&stuck, p.x, p.y, 100);
  }
  if (m.off_limits) {
    OffLimits ol;
    bool near = false;
    const Pose2 a = drawn(m, 3.35, 1.0, &near);
    ol.add(a.x - 0.15, a.y - 0.10, a.x + 0.15, a.y + 0.10);  // (a small turn of the frame is not a turn of the rectangle here: it is axis-aligned in the map)
    info.has_off_limits = true;
    info.off_limits_text = ol.to_text();
  }
  std::vector<MapStore::TileRef> to, tk;
  for (const auto& kv : occ) to.push_back({kv.first.first, kv.first.second, 1, kv.second.data()});
  for (const auto& kv : stuck) tk.push_back({kv.first.first, kv.first.second, 1, kv.second.data()});
  return md.commit(&info, to.data(), to.size(), nullptr, &tk, 0, 1);
}

// The stand-in matcher: the true geometry of two stations (A's ids from 0, B's from 100), with noise. Cameras within 0.25 m and headings within
// 25 degrees: a heading-only match (one place); within 1.5 m and 40 degrees: a match with a direction; else none. `wrong`: (a, b) pairs it claims
// as one place whatever the truth.
struct Truth {
  std::vector<Pose2> a, b;
  std::set<std::pair<std::uint32_t, std::uint32_t>> wrong;
  std::set<std::uint32_t> only_b;  // non-empty: only these B stations ever match
  bool none = false;
  Rnd r;
  PairMatch operator()(const StationRec& sa, const StationRec& sb) {
    PairMatch pm;
    if (none || (!only_b.empty() && only_b.count(sb.id) == 0)) {
      pm.why = "no match";
      return pm;
    }
    const Pose2& ta = a[sa.id];
    const Pose2& tb = b[sb.id - 100];
    const Pose2 rel = between(ta, tb);
    const double hh = 0.08;
    const double tx = rel.x + (std::cos(rel.h) - 1.0) * hh, ty = rel.y + std::sin(rel.h) * hh;
    const double d = std::hypot(tx, ty);
    pm.tv.sd_delta = rad(1.0);
    pm.tv.sd_alpha = rad(3.0);
    pm.tv.n_inliers = 150;
    if (wrong.count({sa.id, sb.id}) != 0) {
      pm.ok = pm.tv.ok = true;
      pm.tv.heading_only = true;
      pm.tv.delta = geom::wrap(rel.h + rad(25));
      return pm;
    }
    if (std::fabs(rel.h) > rad(40) || d > 1.5) {
      pm.why = "no match";
      return pm;
    }
    pm.ok = pm.tv.ok = true;
    pm.tv.delta = geom::wrap(rel.h + rad(0.5) * r.n());
    if (d < 0.25 && std::fabs(rel.h) < rad(25)) {
      pm.tv.heading_only = true;
    } else {
      pm.tv.translation = true;
      pm.tv.alpha = geom::wrap(std::atan2(ty, tx) + rad(1.0) * r.n());
    }
    return pm;
  }
};

JoinConfig test_config() {
  JoinConfig cfg;
  cfg.corr.screen = false;  // (the stand-in needs no screen: every A station is a candidate)
  cfg.corr.match.max_candidates = 100;
  return cfg;
}

struct Pair {
  std::string root;
  MapSpec a, b;
  Truth truth;
};

Pair make_pair_maps(const Pose2& frame_b, double bias_deg, double scale) {
  Pair p;
  p.root = temp_root();
  p.a.id = "map-a";
  p.a.truth = tour_a();
  p.a.saved = p.a.truth;
  p.a.saved_ns = 1000;
  p.b.id = "map-b";
  p.b.truth = tour_b();
  p.b.saved = saved_of(p.b.truth, frame_b, bias_deg, scale);
  p.b.first_id = 100;
  p.b.saved_ns = 2000;
  p.truth.a = p.a.truth;
  p.truth.b = p.b.truth;
  return p;
}

bool open_both(const Pair& p, const JoinConfig& cfg, JoinSide* A, JoinSide* B) {
  std::string why;
  const bool ok = open_join_side(p.root, p.a.id, cfg, A, &why) && open_join_side(p.root, p.b.id, cfg, B, &why);
  check(ok, why.c_str());
  return ok;
}

Corrector::MatchFn matcher(Truth* t) {
  return [t](const StationRec& a, const StationRec& b, bool, double, double, double) { return (*t)(a, b); };
}

// The share of the joined grid's wall cells (log-odds over 30) within `tol` of a true wall, and how many there are.
double wall_share(const TileGrid& g, const Pose2& world_to_map, double tol, int* n) {
  int good = 0;
  *n = 0;
  const Pose2 back = inverse(world_to_map);
  g.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    for (int j = 0; j < 64; ++j)
      for (int i = 0; i < 64; ++i) {
        if (cells[j * 64 + i] <= 30) continue;
        const Pose2 w = compose(back, Pose2{(tx * 64 + i + 0.5) * kCell, (ty * 64 + j + 0.5) * kCell, 0});
        const double d = std::min(std::min(std::fabs(w.x - kX0), std::fabs(w.x - kX1)), std::min(std::fabs(w.y - kY0), std::fabs(w.y - kY1)));
        ++*n;
        if (d <= tol) ++good;
      }
  });
  return *n > 0 ? static_cast<double>(good) / *n : 0.0;
}

// directions: the stand-in's directions are used too (they are true here; the default leaves them out, as real ones are not trusted)
// The same share for B's cells pasted by one rigid T (and A's as they are): what the re-drawing is measured against.
double pasted_share(const TileGrid& a, const TileGrid& b, const Pose2& t, double tol) {
  int good = 0, n = 0;
  for (int side = 0; side < 2; ++side) {
    const TileGrid& g = side == 0 ? a : b;
    const Pose2 f = side == 0 ? Pose2{} : t;
    g.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
      for (int j = 0; j < 64; ++j)
        for (int i = 0; i < 64; ++i) {
          if (cells[j * 64 + i] <= 30) continue;
          const Pose2 w = compose(f, Pose2{(tx * 64 + i + 0.5) * kCell, (ty * 64 + j + 0.5) * kCell, 0});
          const double d = std::min(std::min(std::fabs(w.x - kX0), std::fabs(w.x - kX1)), std::min(std::fabs(w.y - kY0), std::fabs(w.y - kY1)));
          ++n;
          if (d <= tol) ++good;
        }
    });
  }
  return n > 0 ? static_cast<double>(good) / n : 0.0;
}

void split(bool directions) {
  const Pose2 frame_b{1.3, -0.7, rad(25)};  // B's frame in A's (the truth's): T
  Pair p = make_pair_maps(frame_b, 0.4, 1.02);
  p.b.off_limits = true;
  p.b.stuck = true;
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "split: the two maps are written");
  std::map<std::string, std::uint32_t> before, after;
  snapshot(p.root + "/map-a", &before);
  snapshot(p.root + "/map-b", &before);
  JoinConfig cfg = test_config();
  cfg.use_directions = directions;
  std::printf("split, %s:\n", directions ? "with the directions" : "headings and places only");
  const double tol_b = directions ? 0.03 : 0.04, tol_wall = directions ? 0.97 : 0.95;
  JoinSide A, B;
  if (!open_both(p, cfg, &A, &B)) return;
  const JoinTransform T = estimate_join(A, B, cfg, matcher(&p.truth));
  check(T.ok, ("split: joined on the matches: " + T.why).c_str());
  const double terr = std::hypot(T.t.x - frame_b.x, T.t.y - frame_b.y), herr = std::fabs(geom::wrap(T.t.h - frame_b.h)) * 180 / kPi;
  std::printf("split: %d pairs tried, %d accepted, %d agree from %d stations, %d contradict; T off by %.3f m, %.2f deg (sd %.3f m, %.2f deg)\n", T.tried, T.accepted,
              T.support, T.support_stations, T.contradicting, terr, herr, std::sqrt(std::max(T.cov[0], T.cov[4])), std::sqrt(T.cov[8]) * 180 / kPi);
  // (B's odometry drifts by 3.6 degrees over its tour: the best rigid T is a compromise, and the graph takes the rest out)
  check(terr < 0.10, "split: T's place within 10 cm of B's first frame", terr, 0.10);
  check(herr < 3.0, "split: T's heading within 3 degrees", herr, 3.0);
  check(T.contradicting == 0 && T.support >= 10, "split: every match agrees", T.support, 10);
  const JoinResult R = join_maps(A, B, T, cfg, p.root, "map-ab", "joined", 3000);
  check(R.ok, ("split: the join is written: " + R.why).c_str());
  LoadedMap J;
  std::string why;
  check(load_map(p.root, "map-ab", 1024, &J, &why), ("split: the joined map loads: " + why).c_str());
  if (!J.grid) return;
  check(J.info.stations.size() == 22 && J.info.keyframes.size() == 22, "split: 22 stations and 22 keyframes", static_cast<double>(J.info.stations.size()), 22);
  std::set<std::uint32_t> sid, kid;
  for (const StationRow& r : J.info.stations) sid.insert(r.id);
  for (const KeyframeRow& r : J.info.keyframes) kid.insert(r.id);
  check(sid.size() == 22 && kid.size() == 22, "split: the ids are unique");
  check(J.info.has_home && !J.info.home_marker && !J.info.clean, "split: no home, not clean");
  check(saved_map_name(p.root, "map-ab") == "joined", "split: the name");
  // B's stations: the join against the rigid T o saved
  double e_join = 0, e_rigid = 0, e_a = 0;
  for (std::size_t k = 0; k < 10; ++k) {
    const StationRow& r = J.info.stations[12 + k];
    e_join += std::hypot(r.x - p.b.truth[k].x, r.y - p.b.truth[k].y) / 10;
    const Pose2 rigid = compose(T.t, p.b.saved[k]);
    e_rigid += std::hypot(rigid.x - p.b.truth[k].x, rigid.y - p.b.truth[k].y) / 10;
  }
  for (std::size_t k = 0; k < 12; ++k) e_a = std::max(e_a, std::hypot(J.info.stations[k].x - p.a.truth[k].x, J.info.stations[k].y - p.a.truth[k].y));
  std::printf("split: B's stations off the truth by %.3f m on average joined, %.3f m by T alone; A's moved at most %.3f m; %d inter-map edges, %d rejected, %d iterations\n",
              e_join, e_rigid, e_a, R.inter_edges, R.inter_rejected, R.iterations);
  check(e_join < tol_b, "split: B's joined stations near the truth on average", e_join, tol_b);
  check(e_join < e_rigid, "split: the graph brings B nearer than T alone", e_join, e_rigid);
  check(e_a < 0.03, "split: A's stations stay within 3 cm", e_a, 0.03);
  int n = 0;
  const double share = wall_share(*J.grid, Pose2{}, 0.075, &n);
  const double pasted = pasted_share(*A.map.grid, *B.map.grid, T.t, 0.075);
  std::printf("split: %d wall cells in the joined grid, %.1f %% within 7.5 cm of a true wall (B pasted by T alone: %.1f %%)\n", n, 100 * share, 100 * pasted);
  check(share > pasted - 0.005, "split: the re-drawn grid's walls are no further from the truth than B pasted by T", share, pasted);
  check(share > tol_wall && n > 300, "split: the joined walls lie on the true walls", share, tol_wall);
  // the walls B saw alone (x > 3.2): present
  int right = 0;
  J.grid->for_each_tile([&](int tx, int, const std::int8_t* cells) {
    for (int i = 0; i < 64 * 64; ++i)
      if (cells[i] > 30 && (tx * 64 + i % 64 + 0.5) * kCell > 3.9) ++right;
  });
  check(right > 20, "split: B's own wall is in the joined grid", right, 20);
  // the stuck mark and the off-limits rectangle at their true places
  check(J.stuck && J.stuck->get(static_cast<int>(std::floor(3.9 / kCell)), static_cast<int>(std::floor(0.3 / kCell))) > 0 ? true : false,
        "split: B's stuck mark at the world's (3.9, 0.3)");
  OffLimits ol;
  check(J.info.has_off_limits && ol.from_text(J.info.off_limits_text) && ol.size() == 1, "split: one off-limits rectangle");
  if (ol.size() == 1) {
    const OffRect& r = ol.at(0);
    const double mx = 0.5 * (r.x0 + r.x1), my = 0.5 * (r.y0 + r.y1);
    check(std::hypot(mx - 3.35, my - 1.0) < 0.05, "split: the rectangle's centre at the world's (3.35, 1.0)", std::hypot(mx - 3.35, my - 1.0), 0.05);
  }
  snapshot(p.root + "/map-a", &after);
  snapshot(p.root + "/map-b", &after);
  check(before == after && !before.empty(), "split: A and B are untouched", static_cast<double>(after.size()), static_cast<double>(before.size()));
  // a second join to the same id is refused: a join writes a new map
  const JoinResult R2 = join_maps(A, B, T, cfg, p.root, "map-ab", "", 4000);
  check(!R2.ok && R2.why.find("exists") != std::string::npos, "split: an existing map is never written over");
  remove_tree(p.root);
}

void wrong_match() {
  const Pose2 frame_b{1.3, -0.7, rad(25)};
  Pair p = make_pair_maps(frame_b, 0.0, 1.0);
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "wrong: the maps are written");
  p.truth.wrong.insert({1, 106});  // A's (0.6, 0) and B's (3.0, 1.2): 2.7 m apart, claimed as one place
  const JoinConfig cfg = test_config();
  JoinSide A, B;
  if (!open_both(p, cfg, &A, &B)) return;
  const JoinTransform T = estimate_join(A, B, cfg, matcher(&p.truth));
  std::printf("wrong: %s\n", T.ok ? "joined" : T.why.c_str());
  check(!T.ok && T.why.find("contradict") != std::string::npos && T.contradicting == 1, "wrong: one contradicting match refuses the join", T.contradicting, 1);
  const JoinResult R = join_maps(A, B, T, cfg, p.root, "map-ab", "", 3000);
  struct stat st;
  check(!R.ok && ::stat((p.root + "/map-ab").c_str(), &st) != 0, "wrong: nothing is written");
  remove_tree(p.root);
}

void too_thin() {
  Pair p = make_pair_maps(Pose2{1.3, -0.7, rad(25)}, 0.0, 1.0);
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "thin: the maps are written");
  p.truth.only_b = {100};
  const JoinConfig cfg = test_config();
  JoinSide A, B;
  if (!open_both(p, cfg, &A, &B)) return;
  const JoinTransform T = estimate_join(A, B, cfg, matcher(&p.truth));
  std::printf("thin: %s\n", T.ok ? "joined" : T.why.c_str());
  check(!T.ok && T.why.find("too little") != std::string::npos && T.why.find("too thin") != std::string::npos, "thin: one station of B is too thin");
  remove_tree(p.root);
}

void home() {
  Pair p = make_pair_maps(Pose2{}, 0.0, 1.0);  // both maps' frames are the triangle's
  p.a.home = p.b.home = true;
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "home: the maps are written");
  p.truth.none = true;
  const JoinConfig cfg = test_config();
  JoinSide A, B;
  if (!open_both(p, cfg, &A, &B)) return;
  const JoinTransform T = estimate_join(A, B, cfg, matcher(&p.truth));
  check(T.ok && T.home && T.accepted == 0, ("home: joined on the home alone: " + T.why).c_str());
  const JoinResult R = join_maps(A, B, T, cfg, p.root, "map-ab", "", 3000);
  check(R.ok && R.home && !R.frame_is_b && R.inter_edges == 1, ("home: the join is written: " + R.why).c_str());
  LoadedMap J;
  std::string why;
  check(load_map(p.root, "map-ab", 1024, &J, &why) && J.info.home_marker, "home: the joined map's origin is the home marker");
  double e = 0;
  for (std::size_t k = 0; k < 10 && J.info.stations.size() == 22; ++k)
    e = std::max(e, std::hypot(J.info.stations[12 + k].x - p.b.truth[k].x, J.info.stations[12 + k].y - p.b.truth[k].y));
  check(e < 0.01, "home: B's stations where they were", e, 0.01);
  remove_tree(p.root);
}

void home_contradicted() {
  Pair p = make_pair_maps(Pose2{0.5, 0.2, rad(10)}, 0.0, 1.0);  // B's frame is NOT the triangle's, whatever its manifest says
  p.a.home = p.b.home = true;
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "home-bad: the maps are written");
  const JoinConfig cfg = test_config();
  JoinSide A, B;
  if (!open_both(p, cfg, &A, &B)) return;
  const JoinTransform T = estimate_join(A, B, cfg, matcher(&p.truth));
  std::printf("home-bad: %s\n", T.ok ? "joined" : T.why.c_str());
  check(!T.ok && T.why.find("disagree") != std::string::npos, "home-bad: the matches contradict the home: refused");
  remove_tree(p.root);
}

void handover() {
  for (int bad = 0; bad < 2; ++bad) {
    Pair p = make_pair_maps(Pose2{}, 0.0, 1.0);
    // B begun where A ended: A's last pose is B's first station's true pose; B's frame starts there
    const Pose2 start = p.b.truth.front();
    p.b.saved = saved_of(p.b.truth, start, 0.0, 1.0);
    p.a.last_pose = true;
    p.a.last = bad ? compose(start, Pose2{0.5, 0.3, rad(15)}) : start;  // a wrong word: 0.58 m and 15 degrees off
    p.a.truth.push_back(start);  // A's last station: where B begins
    p.a.saved.push_back(start);
    p.truth.a = p.a.truth;
    p.truth.none = false;
    p.truth.only_b = {100};  // only B's first station matches anything (the check)
    check(write_map(p.root, p.a) && write_map(p.root, p.b), "handover: the maps are written");
    JoinConfig cfg = test_config();
    cfg.handover = true;
    cfg.use_matches = false;
    JoinSide A, B;
    if (!open_both(p, cfg, &A, &B)) return;
    const JoinTransform T = estimate_join(A, B, cfg, matcher(&p.truth));
    std::printf("handover%s: %s\n", bad ? " (wrong)" : "", T.ok ? "joined" : T.why.c_str());
    if (!bad) {
      check(T.ok && T.handover_checked, ("handover: joined and checked: " + T.why).c_str());
      const JoinResult R = join_maps(A, B, T, cfg, p.root, "map-ab", "", 3000);
      check(R.ok, ("handover: written: " + R.why).c_str());
      LoadedMap J;
      std::string why;
      double e = 1;
      if (load_map(p.root, "map-ab", 1024, &J, &why) && J.info.stations.size() == 23) {
        e = 0;
        for (std::size_t k = 0; k < 10; ++k) e = std::max(e, std::hypot(J.info.stations[13 + k].x - p.b.truth[k].x, J.info.stations[13 + k].y - p.b.truth[k].y));
      }
      check(e < 0.02, "handover: B's stations where they are", e, 0.02);
    } else {
      check(!T.ok && T.why.find("contradicted") != std::string::npos, "handover: a wrong hand-over is refused");
    }
    remove_tree(p.root);
  }
}

void b_home() {
  const Pose2 frame_b{1.3, -0.7, rad(25)};
  Pair p = make_pair_maps(frame_b, 0.0, 1.0);
  p.b.home = true;
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "b-home: the maps are written");
  const JoinConfig cfg = test_config();
  JoinSide A, B;
  if (!open_both(p, cfg, &A, &B)) return;
  const JoinTransform T = estimate_join(A, B, cfg, matcher(&p.truth));
  check(T.ok && !T.home, ("b-home: joined on the matches: " + T.why).c_str());
  const JoinResult R = join_maps(A, B, T, cfg, p.root, "map-ab", "", 3000);
  check(R.ok && R.home && R.frame_is_b, ("b-home: in B's frame: " + R.why).c_str());
  LoadedMap J;
  std::string why;
  check(load_map(p.root, "map-ab", 1024, &J, &why) && J.info.home_marker, "b-home: the joined map's origin is B's home");
  double eb = 1, ea = 1;
  if (J.info.stations.size() == 22) {
    eb = ea = 0;
    for (std::size_t k = 0; k < 10; ++k) eb = std::max(eb, std::hypot(J.info.stations[12 + k].x - p.b.saved[k].x, J.info.stations[12 + k].y - p.b.saved[k].y));
    for (std::size_t k = 0; k < 12; ++k) {
      const Pose2 w = compose(inverse(frame_b), p.a.truth[k]);
      ea = std::max(ea, std::hypot(J.info.stations[k].x - w.x, J.info.stations[k].y - w.y));
    }
  }
  check(eb < 0.03 && ea < 0.05, "b-home: B's stations at their own poses, A's in B's frame", std::max(eb, ea), 0.05);
  int n = 0;
  const double share = J.grid ? wall_share(*J.grid, inverse(frame_b), 0.075, &n) : 0;
  check(share > 0.97, "b-home: the walls on the true walls, in B's frame", share, 0.97);
  remove_tree(p.root);
}

}  // namespace

int main() {
  split(true);
  split(false);
  wrong_match();
  too_thin();
  home();
  home_contradicted();
  handover();
  b_home();
  if (failures != 0) {
    std::fprintf(stderr, "test_map_join: %d failure(s)\n", failures);
    return 1;
  }
  std::puts("test_map_join: all passed");
  return 0;
}
