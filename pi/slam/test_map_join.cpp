// Host test of joining two saved maps (pi/slam/map_join.hpp, rover-bot#164). Synthetic maps written through map_dir.hpp: a room's walls drawn
// from each map's stations at their SAVED poses (map B's odometry drifts: 0.4 degrees of turn and 2 % of length a leg), and a stand-in
// matcher that knows the true poses (the matcher's own tests are test_station_match and test_match_real). Checks:
//   split    one tour split in two, B in a frame turned 25 degrees and moved (1.3, -0.7) m: T found from the matches alone, the join's B stations
//            nearer the truth than T o saved, the walls of the joined grid on the true walls, every station and keyframe in the new map with
//            unique ids, B's stuck mark and off-limits rectangle carried to their true places, and A and B byte for byte as they were;
//   wrong    the same with one confident wrong match: pairwise, the one outlier, left out, and the rest join; rigid (PR #215's test), refused;
//   rival    six wrong matches that agree among themselves against the true ones of three stations: refused as ambiguous;
//   tie      no anchor, two one-place claims of one B station 2.2 m apart and nothing else to tell them apart: refused as ambiguous;
//   drifting B's odometry drifts 1.5 degrees and 4 % a leg: rigid refuses, pairwise joins and the graph bends B onto the truth;
//   thin     only B's first station matches: refused as too thin;
//   home     both maps begun on the home marker, no match at all: joined on the home alone;
//   home-bad both say home but B's frame is really turned: the matches contradict the home (the solved home edge), refused;
//   handover B begun where A ended (A's saved last pose), checked by A's last station against B's first; and a wrong hand-over refused;
//   b-home   only B has home: the joined map is in B's frame, its home is B's;
//   align    an operator's alignment (JoinConfig align): where the evidence places B alone, the same join to the last bit with a good or a rough one,
//            and refused with a wrong one (1.5 m, or 30 degrees); too thin alone, joined with a rough one, B nearer the truth than the operator put
//            it, and refused with a wrong one, with one match, or with headings alone; a tie, decided by it, or refused when both sets stand with
//            it, or when the sets are thin too; no match: refused, or used on its word when told to; with the home and with a hand-over: checked
//            against them; a refusal that is not its to lift stands; after the solve B must still lie where it says;
//   mounts   each map is matched through the mount it was made with (its manifest's, else the old mast's before 2026-12-14, else the settings'):
//            every station carries its map's camera; two maps of different mounts are written as one, each station with its own map's mount
//            (A's the map's, B's an other mount), opened again each through its own camera, and joined again with a third map keeping them;
//            the joined map says the mount; the join's placement gate keeps its own heading test.
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "join_service.hpp"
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

// Whether s is whole UTF-8 (no character split; what robo-control's protobuf asks of a string field).
bool utf8_ok(const std::string& s) {
  for (std::size_t i = 0; i < s.size();) {
    const unsigned char c = static_cast<unsigned char>(s[i]);
    const std::size_t n = c < 0x80 ? 1 : (c >> 5) == 6 ? 2 : (c >> 4) == 14 ? 3 : (c >> 3) == 30 ? 4 : 0;
    if (n == 0 || i + n > s.size()) return false;
    for (std::size_t k = 1; k < n; ++k)
      if ((static_cast<unsigned char>(s[i + k]) & 0xc0) != 0x80) return false;
    i += n;
  }
  return true;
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
  MountLines mount;              // the manifest's mount lines (none: a map saved before they were written)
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
  info.mount = m.mount;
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
  double wrong_turn_deg = 25;      // a wrong pair's heading: the true one plus this
  std::set<std::uint32_t> only_b;  // non-empty: only these B stations ever match (the wrong pairs aside)
  bool none = false;
  Rnd r;
  PairMatch operator()(const StationRec& sa, const StationRec& sb) {
    PairMatch pm;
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
      pm.tv.delta = geom::wrap(rel.h + rad(wrong_turn_deg));
      return pm;
    }
    if (none || (!only_b.empty() && only_b.count(sb.id) == 0)) {
      pm.why = "no match";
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
  JoinConfig cfg = test_config();
  JoinSide A, B;
  if (!open_both(p, cfg, &A, &B)) return;
  // pairwise (the default): the wrong match agrees with none of the others, so it is left out and the rest join
  const JoinTransform T = estimate_join(A, B, cfg, matcher(&p.truth));
  std::printf("wrong: %s; %d agree, %d outliers\n", T.ok ? "joined" : T.why.c_str(), T.support, T.contradicting);
  bool wrong_out = false;
  for (const JoinMatch& m : T.matches)
    if (m.a_id == 1 && m.b_id == 106) wrong_out = !m.agrees;
  check(T.ok && T.contradicting == 1 && wrong_out, "wrong: the one wrong match is the one outlier, and the rest join", T.contradicting, 1);
  const JoinResult R = join_maps(A, B, T, cfg, p.root, "map-ab", "", 3000);
  LoadedMap J;
  std::string why;
  double e = 1;
  if (R.ok && load_map(p.root, "map-ab", 1024, &J, &why) && J.info.stations.size() == 22) {
    e = 0;
    for (std::size_t k = 0; k < 10; ++k) e = std::max(e, std::hypot(J.info.stations[12 + k].x - p.b.truth[k].x, J.info.stations[12 + k].y - p.b.truth[k].y));
  }
  check(e < 0.05, "wrong: B's stations within 5 cm of the truth without the wrong match", e, 0.05);
  // rigid (PR #215's test): any match that contradicts the one transform refuses the join, and nothing is written
  cfg.pairwise = false;
  const JoinTransform Tr = estimate_join(A, B, cfg, matcher(&p.truth));
  std::printf("wrong, rigid: %s\n", Tr.ok ? "joined" : Tr.why.c_str());
  check(!Tr.ok && Tr.why.find("contradict") != std::string::npos && Tr.contradicting == 1, "wrong, rigid: one contradicting match refuses the join", Tr.contradicting, 1);
  const JoinResult Rr = join_maps(A, B, Tr, cfg, p.root, "map-ab2", "", 3000);
  struct stat st;
  check(!Rr.ok && ::stat((p.root + "/map-ab2").c_str(), &st) != 0, "wrong, rigid: nothing is written");
  remove_tree(p.root);
}

// A rival: six wrong one-place matches that all say B lies 1.2 m along x from where it is (each pairs a B station with the A station 1.2 m to its
// -x, the true heading), against the true matches of B's first three stations only. Neither set is clearly the larger: refused as ambiguous.
void rival() {
  const Pose2 frame_b{1.3, -0.7, rad(25)};
  Pair p = make_pair_maps(frame_b, 0.0, 1.0);
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "rival: the maps are written");
  p.truth.only_b = {100, 101, 102};
  p.truth.wrong_turn_deg = 0;
  for (const std::pair<std::uint32_t, std::uint32_t>& w : {std::make_pair(5u, 104u), std::make_pair(6u, 105u), std::make_pair(7u, 106u), std::make_pair(8u, 107u),
                                                          std::make_pair(9u, 108u), std::make_pair(10u, 109u)})
    p.truth.wrong.insert(w);
  const JoinConfig cfg = test_config();
  JoinSide A, B;
  if (!open_both(p, cfg, &A, &B)) return;
  const JoinTransform T = estimate_join(A, B, cfg, matcher(&p.truth));
  std::printf("rival: %s\n", T.ok ? "joined" : T.why.c_str());
  check(!T.ok && T.why.find("ambiguous") != std::string::npos, "rival: two sets that each agree within themselves: refused as ambiguous");
  remove_tree(p.root);
}

// A tie with no anchor (the twin's B begun elsewhere, docs/2026-12-14-join-twin.md): B's station 107 matches A's 6 as one place (true) and A's
// 1, 2.2 m away, as one place too (wrong, at the true heading); B's 107 and 103 also match A's 3, 7 and 8 by heading. Each place claim agrees
// with every heading claim, so the two sets are as large and each holds one claim of its own: nothing decides, refused as ambiguous. Without the
// wrong match the same evidence joins.
void tie() {
  const Pose2 frame_b{1.3, -0.7, rad(25)};
  Pair p = make_pair_maps(frame_b, 0.0, 1.0);
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "tie: the maps are written");
  p.truth.only_b = {103, 107};
  p.truth.wrong_turn_deg = 0;
  const JoinConfig cfg = test_config();
  JoinSide A, B;
  if (!open_both(p, cfg, &A, &B)) return;
  const JoinTransform T0 = estimate_join(A, B, cfg, matcher(&p.truth));
  std::printf("tie, the true matches alone: %s; %d agree from %d stations of B\n", T0.ok ? "joined" : T0.why.c_str(), T0.support, T0.support_stations);
  check(T0.ok && T0.contradicting == 0, ("tie: the true matches alone join: " + T0.why).c_str(), T0.contradicting, 0);
  p.truth.wrong.insert({1u, 107u});
  const JoinTransform T = estimate_join(A, B, cfg, matcher(&p.truth));
  std::printf("tie: %s; rival %d of its own against %d\n", T.ok ? "joined" : T.why.c_str(), T.second, T.second_against);
  check(!T.ok && T.why.find("ambiguous") != std::string::npos && T.second == 1 && T.second_against == 1,
        "tie: two one-place claims of one B station, 2.2 m apart, nothing else to decide: refused as ambiguous", T.second, 1);
  remove_tree(p.root);
}

// B's odometry drifts hard (1.5 degrees of turn and 4 % of length a leg: 13.5 degrees over its tour): no one rigid transform fits all of B, so the
// rigid test refuses; judged pairwise, within the drift the legs allow, every match agrees and the graph bends B onto the truth.
void drifting() {
  const Pose2 frame_b{1.3, -0.7, rad(25)};
  Pair p = make_pair_maps(frame_b, 1.5, 1.04);
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "drifting: the maps are written");
  JoinConfig cfg = test_config();
  cfg.drift_rad_leg = rad(1.5);  // (the drift model: this map's)
  cfg.drift_m_per_m = 0.05;
  JoinSide A, B;
  if (!open_both(p, cfg, &A, &B)) return;
  const JoinTransform T = estimate_join(A, B, cfg, matcher(&p.truth));
  std::printf("drifting: %s; %d agree, %d outliers\n", T.ok ? "joined" : T.why.c_str(), T.support, T.contradicting);
  check(T.ok && T.contradicting == 0, ("drifting: every match agrees pairwise: " + T.why).c_str(), T.contradicting, 0);
  const JoinResult R = join_maps(A, B, T, cfg, p.root, "map-ab", "", 3000);
  LoadedMap J;
  std::string why;
  double e_join = 1, e_rigid = 0;
  if (R.ok && load_map(p.root, "map-ab", 1024, &J, &why) && J.info.stations.size() == 22) {
    e_join = 0;
    for (std::size_t k = 0; k < 10; ++k) {
      e_join += std::hypot(J.info.stations[12 + k].x - p.b.truth[k].x, J.info.stations[12 + k].y - p.b.truth[k].y) / 10;
      const Pose2 rigid = compose(T.t, p.b.saved[k]);
      e_rigid += std::hypot(rigid.x - p.b.truth[k].x, rigid.y - p.b.truth[k].y) / 10;
    }
  }
  int n = 0;
  const double share = J.grid ? wall_share(*J.grid, Pose2{}, 0.075, &n) : 0;
  const double pasted = pasted_share(*A.map.grid, *B.map.grid, T.t, 0.075);
  std::printf("drifting: B's stations %.3f m from the truth joined, %.3f m by T alone; walls %.1f %% within 7.5 cm (pasted %.1f %%); the joined-measure: %.1f %% of B's"
              " walls within 7.5 cm of A's (pasted %.1f %%)\n",
              e_join, e_rigid, 100 * share, 100 * pasted, 100 * R.wall_near_075, 100 * R.pasted_near_075);
  check(e_join < 0.06 && e_join < 0.5 * e_rigid, "drifting: the graph brings B's stations near the truth", e_join, 0.06);
  check(share > 0.80 && share > pasted + 0.05, "drifting: the joined walls nearer the true walls than B pasted", share, 0.80);
  check(R.wall_near_075 > R.pasted_near_075, "drifting: B's walls lie nearer A's joined than pasted", R.wall_near_075, R.pasted_near_075);
  cfg.pairwise = false;
  const JoinTransform Tr = estimate_join(A, B, cfg, matcher(&p.truth));
  std::printf("drifting, rigid: %s\n", Tr.ok ? "joined" : Tr.why.c_str());
  check(!Tr.ok && Tr.contradicting > 0, "drifting, rigid: one transform for a drifting map is refused", Tr.contradicting, 1);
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
  // (pairwise, the home may agree with each match alone at 3 sd; the solve weighs it against all of them: a dry run, nothing written)
  const JoinResult R = T.ok ? join_maps(A, B, T, cfg, "", "", "", 3000) : JoinResult{};
  const std::string why = T.ok ? R.why : T.why;
  std::printf("home-bad: %s\n", T.ok && R.ok ? "joined" : why.c_str());
  check(!(T.ok && R.ok) && why.find("disagree") != std::string::npos, "home-bad: the matches contradict the home: refused");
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

// ---- an operator's alignment ----

// The config with the alignment `t`.
JoinConfig aligned(JoinConfig cfg, const Pose2& t) {
  cfg.align = true;
  cfg.align_t = t;
  return cfg;
}
// The truth `t` as a hand would miss it: the maps lined up (dx, dy) m and deg degrees off at the point (px, py) of B's frame.
Pose2 missed(const Pose2& t, double dx, double dy, double degrees, double px = 0, double py = 0) {
  const Pose2 at = compose(t, Pose2{px, py, 0});
  const Pose2 turned{0, 0, geom::wrap(t.h + rad(degrees))};
  const Pose2 arm = compose(turned, Pose2{px, py, 0});
  return {at.x + dx - arm.x, at.y + dy - arm.y, turned.h};
}
bool says(const std::string& why, const char* what) { return why.find(what) != std::string::npos; }
// How far B's stations lie from the truth (A's frame) when T places the saved ones: the largest.
double off_truth(const Pair& p, const Pose2& t) {
  double e = 0;
  for (std::size_t k = 0; k < p.b.saved.size(); ++k) {
    const Pose2 q = compose(t, p.b.saved[k]);
    e = std::max(e, std::hypot(q.x - p.b.truth[k].x, q.y - p.b.truth[k].y));
  }
  return e;
}
bool same_transform(const JoinTransform& a, const JoinTransform& b) {
  bool same = a.t.x == b.t.x && a.t.y == b.t.y && a.t.h == b.t.h && a.support == b.support && a.contradicting == b.contradicting && a.matches.size() == b.matches.size();
  for (int k = 0; k < 9; ++k) same = same && a.cov[k] == b.cov[k];
  for (std::size_t k = 0; same && k < a.matches.size(); ++k) same = a.matches[k].agrees == b.matches[k].agrees;
  return same;
}

const Pose2 kFrameB{1.3, -0.7, rad(25)};
// The middle of where the two tours overlap, B's frame: where an operator lines them up.
Pose2 overlap() { return compose(inverse(kFrameB), Pose2{2.1, 0.8, 0}); }

// One estimate of a fresh pair of maps (the stand-in matcher's noise starts over, so two runs see the same matches).
struct AlignCase {
  Pair p;
  JoinConfig cfg = test_config();
  JoinSide A, B;
  bool open = false;
  explicit AlignCase(const Pose2& frame_b = kFrameB, double bias = 0.0, double scale = 1.0, bool home = false) : p(make_pair_maps(frame_b, bias, scale)) {
    p.a.home = p.b.home = home;
    check(write_map(p.root, p.a) && write_map(p.root, p.b), "align: the maps are written");
    open = open_both(p, cfg, &A, &B);
  }
  AlignCase(const AlignCase&) = delete;
  AlignCase& operator=(const AlignCase&) = delete;
  ~AlignCase() { remove_tree(p.root); }
  JoinTransform run(const JoinConfig& c) const {
    Truth t = p.truth;
    return estimate_join(A, B, c, matcher(&t));
  }
  JoinTransform with(const Pose2& t) const { return run(aligned(cfg, t)); }
};

void align_strong() {  // the evidence places B alone: the alignment never changes the join, it agrees or refuses it
  const AlignCase c(kFrameB, 0.4, 1.02);
  if (!c.open) return;
  const JoinTransform T0 = c.run(c.cfg);
  check(T0.ok && !T0.align && T0.sources.back().kind == "matches", "align: without one the join is as it was, and says nothing of one");
  const JoinResult R0 = join_maps(c.A, c.B, T0, c.cfg, "", "", "", 3000);
  const Pose2 o = overlap();
  const struct {
    const char* what;
    Pose2 t;
  } good[] = {{"exact", kFrameB}, {"rough", missed(kFrameB, 0.35, -0.3, 8, o.x, o.y)}, {"rough at B's origin", missed(kFrameB, -0.3, 0.3, -8)}};
  for (const auto& g : good) {
    const JoinTransform T = c.with(g.t);
    check(T.ok && T.align && !T.align_decided && same_transform(T, T0), (std::string("align, ") + g.what + ": the same transform and matches as without it: " + T.why).c_str());
    const JoinResult R = join_maps(c.A, c.B, T, aligned(c.cfg, g.t), "", "", "", 3000);
    check(R.ok && R.origin_b_x == R0.origin_b_x && R.origin_b_y == R0.origin_b_y && R.origin_b_h == R0.origin_b_h && R.inter_edges == R0.inter_edges &&
              R.cost_after == R0.cost_after,
          (std::string("align, ") + g.what + ": the same solve, to the last bit: " + R.why).c_str());
  }
  std::printf("align, strong evidence: %s\n", c.with(good[1].t).sources.back().note.c_str());
  const Pose2 wrong[] = {missed(kFrameB, 1.5, 0, 0, o.x, o.y), missed(kFrameB, 0, -1.1, 0, o.x, o.y), missed(kFrameB, 0, 0, 30, o.x, o.y), missed(kFrameB, 0, 0, 180, o.x, o.y)};
  for (const Pose2& w : wrong) {
    const JoinTransform T = c.with(w);
    check(!T.ok && T.found && says(T.why, "the operator's alignment is contradicted") && says(T.why, "chi-square") && T.t.x == T0.t.x && T.t.h == T0.t.h,
          ("align, wrong: refused with the numbers, and where the evidence puts B: " + T.why).c_str());
    check(!join_maps(c.A, c.B, T, aligned(c.cfg, w), "", "", "", 3000).ok, "align, wrong: nothing to join");
  }
  std::printf("align, wrong: %s\n", c.with(wrong[0]).why.c_str());
  {  // the rigid test: the same check, and no refusal of its own lifted
    JoinConfig rc = c.cfg;
    rc.pairwise = false;
    const JoinTransform Tr = c.run(rc), Tg = c.run(aligned(rc, kFrameB)), Tw = c.run(aligned(rc, wrong[0]));
    check(Tr.ok && Tg.ok && same_transform(Tr, Tg) && !Tw.ok && says(Tw.why, "alignment is contradicted"), "align, rigid: checked as pairwise");
  }
  {  // after the solve: the transform passed, but B does not lie where the operator's alignment says
    JoinTransform T = c.with(kFrameB);
    const JoinResult R = join_maps(c.A, c.B, T, aligned(c.cfg, wrong[0]), "", "", "", 3000);
    check(!R.ok && says(R.why, "evidence contradicts the operator's alignment: after the solve"), ("align: after the solve: " + R.why).c_str());
  }
}

void align_thin() {  // only B's first station matches (too_thin): a few matches and the operator's word are enough
  AlignCase c;
  if (!c.open) return;
  c.p.truth.only_b = {100};
  const JoinTransform T0 = c.run(c.cfg);
  check(!T0.ok && T0.refusal == JoinTransform::Refusal::kThin, "align, thin: refused without it");
  const Pose2 rough = missed(kFrameB, 0.3, 0.3, 8);
  const JoinTransform T = c.with(rough);
  std::printf("align, thin: %s; B's stations at most %.3f m from the truth (the operator's word alone: %.3f m)\n", T.ok ? T.sources.back().note.c_str() : T.why.c_str(),
              off_truth(c.p, T.t), off_truth(c.p, rough));
  check(T.ok && T.align_decided && T.support == 3 && T.contradicting == 0, ("align, thin: joined: " + T.why).c_str(), T.support, 3);
  check(off_truth(c.p, T.t) < 0.12 && off_truth(c.p, rough) > 0.4, "align, thin: the matches place B, not the operator's hand", off_truth(c.p, T.t), 0.12);
  const JoinResult R = join_maps(c.A, c.B, T, aligned(c.cfg, rough), c.p.root, "map-ab", "", 3000);
  check(R.ok && R.inter_edges == 3, ("align, thin: written, the matches its only edges between the maps: " + R.why).c_str(), R.inter_edges, 3);
  // the operator's error does not reach the answer: another rough one, the same join
  check(same_transform(T, c.with(missed(kFrameB, -0.4, 0.1, -9))), "align, thin: another rough one gives the same transform");
  for (const Pose2& w : {missed(kFrameB, 1.5, 0, 0), missed(kFrameB, 0, 0, 40)}) {
    const JoinTransform Tw = c.with(w);
    check(!Tw.ok && !Tw.align_decided && says(Tw.why, "contradicted"), ("align, thin, wrong: refused: " + Tw.why).c_str());
  }
  {  // every match may stand with it, the place at its limit and the headings at theirs, but not both at once
    const JoinTransform Tb = c.with(missed(kFrameB, 0.85, 0, 14, c.p.b.saved[0].x, c.p.b.saved[0].y));
    check(!Tb.ok && says(Tb.why, "the matches nearest it put B"), ("align, thin, off in place and heading: refused: " + Tb.why).c_str(), Tb.align_chi2, c.cfg.agree_chi2);
  }
  {  // the matches that agree must still place B as closely as any join asks
    JoinConfig strict = aligned(c.cfg, rough);
    strict.max_sd_m = 0.1;
    const JoinTransform Ts = c.run(strict);
    check(!Ts.ok && says(Ts.why, "too uncertain"), ("align, thin, a tighter limit: refused: " + Ts.why).c_str());
  }
  // the headings stand with it and the one place does not (1.5 m): "contradicted" says where the matches put B
  std::printf("align, thin, wrong: %s\n", c.with(missed(kFrameB, 1.5, 0, 0)).why.c_str());
  JoinConfig word = aligned(c.cfg, missed(kFrameB, 1.5, 0, 0));
  word.align_unchecked_ok = true;
  check(!c.run(word).ok, "align, thin, wrong: --align-unchecked does not pass over a contradiction");
}

void align_too_few() {
  {  // headings alone: three matches from two stations, no one place: nothing checks where the operator put B
    AlignCase c;
    if (!c.open) return;
    c.p.truth.only_b = {103, 104};
    const JoinTransform T0 = c.run(c.cfg), T = c.with(kFrameB);
    check(T0.accepted == 3 && !T0.ok, "align, headings: three matches", T0.accepted, 3);
    check(!T.ok && says(T.why, "NOT checked enough") && says(T.why, "0 of them one place"), ("align, headings alone: refused: " + T.why).c_str());
    JoinConfig word = aligned(c.cfg, kFrameB);
    word.align_unchecked_ok = true;
    const JoinTransform Tu = c.run(word);
    check(Tu.ok && Tu.align_unchecked && Tu.t.x == kFrameB.x, "align, headings alone: used on the operator's word when told to");
    word.align_t = missed(kFrameB, 0, 0, 40);
    const JoinTransform Th = c.run(word);
    check(!Th.ok && says(Th.why, "contradicted") && says(Th.why, "whose headings put B up to"), ("align, headings alone, turned: the word is contradicted: " + Th.why).c_str());
  }
  {  // one match, then two, each one place and true
    AlignCase c;
    if (!c.open) return;
    c.p.truth.none = true;
    c.p.truth.wrong_turn_deg = 0;
    c.p.truth.wrong = {{6u, 107u}};
    const Pose2 rough = missed(kFrameB, 0.3, 0.2, 6, overlap().x, overlap().y);
    const JoinTransform T1 = c.with(rough);
    check(!T1.ok && says(T1.why, "1 matches agree with it"), ("align, one match: refused: " + T1.why).c_str());
    {  // it and another that contradicts it: the operator's word is not free of a contradiction, so it is not used unchecked either
      c.p.truth.wrong.insert({1u, 107u});
      JoinConfig word = aligned(c.cfg, rough);
      word.align_unchecked_ok = true;
      const JoinTransform Tw = c.run(word);
      check(Tw.accepted == 2 && !Tw.ok && says(Tw.why, "1 matches agree with it"), ("align, one match and one against: refused unchecked too: " + Tw.why).c_str());
      c.p.truth.wrong.erase({1u, 107u});
    }
    c.p.truth.wrong.insert({7u, 108u});
    check(!c.run(c.cfg).ok, "align, two matches: too thin without it");
    const JoinTransform T2 = c.with(rough);
    check(T2.ok && T2.align_decided && T2.support == 2 && off_truth(c.p, T2.t) < 0.25, ("align, two matches, one place each: joined: " + T2.why).c_str(), off_truth(c.p, T2.t), 0.25);
    // two others that agree between themselves and put B 2.2 m off: as many, and neither pair would be enough alone
    c.p.truth.wrong.insert({1u, 107u});
    c.p.truth.wrong.insert({0u, 108u});
    const JoinTransform T3 = c.with(rough);
    check(T3.accepted == 4 && !T3.ok && says(T3.why, "rival as large"), ("align, two against two: refused: " + T3.why).c_str());
  }
  {  // no match at all
    AlignCase c;
    if (!c.open) return;
    c.p.truth.none = true;
    const Pose2 rough = missed(kFrameB, 0.2, 0.1, 4);
    const JoinTransform T = c.with(rough);
    std::printf("align, no match: %s\n", T.why.c_str());
    check(!T.ok && says(T.why, "NOT checked: no match"), ("align, no match: refused: " + T.why).c_str());
    JoinConfig word = aligned(c.cfg, rough);
    word.align_unchecked_ok = true;
    const JoinTransform Tu = c.run(word);
    const JoinResult R = join_maps(c.A, c.B, Tu, word, c.p.root, "map-ab", "", 3000);
    check(Tu.ok && Tu.align_unchecked && R.ok && R.inter_edges == 1 && std::hypot(R.origin_b_x - rough.x, R.origin_b_y - rough.y) < 0.01,
          ("align, no match, on the operator's word: B where the operator put it: " + Tu.why + R.why).c_str(), std::hypot(R.origin_b_x - rough.x, R.origin_b_y - rough.y), 0.01);
  }
}

void align_tie() {  // tie(): two one-place claims of B's station 107, one true: the operator says which
  AlignCase c;
  if (!c.open) return;
  c.p.truth.only_b = {103, 107};
  c.p.truth.wrong_turn_deg = 0;
  c.p.truth.wrong.insert({1u, 107u});
  const Pose2 b107 = c.p.b.saved[7];
  const JoinTransform T0 = c.run(c.cfg);
  check(!T0.ok && T0.refusal == JoinTransform::Refusal::kTie, "align, tie: refused without it");
  const JoinTransform T = c.with(missed(kFrameB, 0.4, -0.2, 7, b107.x, b107.y));
  std::printf("align, tie: %s\n", T.ok ? T.sources.back().note.c_str() : T.why.c_str());
  bool true_in = false, wrong_out = false;
  for (const JoinMatch& m : T.matches) {
    if (m.a_id == 6 && m.b_id == 107) true_in = m.agrees;
    if (m.a_id == 1 && m.b_id == 107) wrong_out = !m.agrees;
  }
  check(T.ok && T.align_decided && true_in && wrong_out && off_truth(c.p, T.t) < 0.2, ("align, tie: the set it agrees with: " + T.why).c_str(), off_truth(c.p, T.t), 0.2);
  {  // the same tie among scattered wrong matches, each alone: the alignment chooses the set, and over half of the matches are still outside it
    AlignCase m;
    if (!m.open) return;
    m.p.truth.only_b = {103, 107};
    m.p.truth.wrong_turn_deg = 0;
    m.p.truth.wrong = {{1u, 107u}, {0u, 105u}, {10u, 101u}, {4u, 109u}, {11u, 102u}, {11u, 104u}};
    const JoinTransform Tn = m.run(m.cfg), Tm = m.with(kFrameB);
    check(Tn.refusal == JoinTransform::Refusal::kTie && Tn.contradicting > Tn.support, ("align, tie among outliers: refused without it as a tie: " + Tn.why).c_str(),
          Tn.contradicting, Tn.support);
    check(!Tm.ok && says(Tm.why, "outside the set that stands with the operator's alignment"), ("align, tie among outliers: refused: " + Tm.why).c_str());
  }
  // between the two (1.02 m from each): neither stands with it
  const JoinTransform Tm = c.with(missed(kFrameB, -0.835, -0.59, 0, b107.x, b107.y));
  check(!Tm.ok && says(Tm.why, "contradicted"), ("align, tie, between them: refused: " + Tm.why).c_str());
  {  // the wrong claim only 1.2 m from the true one, the operator between them: both stand with it, so it decides nothing
    AlignCase n;
    if (!n.open) return;
    n.p.truth.only_b = {103, 107};
    n.p.truth.wrong_turn_deg = 0;
    n.p.truth.wrong.insert({8u, 107u});
    check(!n.run(n.cfg).ok, "align, near tie: refused without it");
    const JoinTransform Tn = n.with(missed(kFrameB, -0.62, 0, 0, b107.x, b107.y));
    check(!Tn.ok && says(Tn.why, "place B more closely"), ("align, near tie: refused: " + Tn.why).c_str());
    const JoinTransform Tc = n.with(missed(kFrameB, 0.2, 0, 3, b107.x, b107.y));
    check(Tc.ok && off_truth(n.p, Tc.t) < 0.2, ("align, near tie, placed more closely: joined: " + Tc.why).c_str(), off_truth(n.p, Tc.t), 0.2);
  }
}

void align_anchors() {
  {  // both begun on the home marker, no match: the home places B, the alignment is checked against it
    AlignCase c(Pose2{}, 0.0, 1.0, true);
    if (!c.open) return;
    c.p.truth.none = true;
    const JoinTransform T0 = c.run(c.cfg), T = c.with(Pose2{0.3, -0.2, rad(6)}), Tw = c.with(Pose2{1.2, 0, 0});
    check(T0.ok && T.ok && same_transform(T0, T) && !T.align_decided, ("align, home: the home places B: " + T.why).c_str());
    check(!Tw.ok && Tw.found && says(Tw.why, "contradicted"), ("align, home: a wrong one is refused: " + Tw.why).c_str());
    const JoinResult R = join_maps(c.A, c.B, T, aligned(c.cfg, Pose2{0.3, -0.2, rad(6)}), "", "", "", 3000);
    check(R.ok && std::hypot(R.origin_b_x, R.origin_b_y) < 1e-6, "align, home: B's origin stays on A's");
    // ... and with the matches
    c.p.truth.none = false;
    check(same_transform(c.run(c.cfg), c.with(Pose2{0.3, -0.2, rad(6)})) && !c.with(Pose2{0, 1.5, 0}).ok, "align, home and matches: the same, and a wrong one refused");
  }
  {  // the home contradicted by the matches: an alignment that sides with the matches does not lift it
    AlignCase c(Pose2{0.5, 0.2, rad(10)}, 0.0, 1.0, true);
    if (!c.open) return;
    const JoinConfig cfg = aligned(c.cfg, Pose2{0.5, 0.2, rad(10)});
    const JoinTransform T = c.run(cfg);
    const JoinResult R = T.ok ? join_maps(c.A, c.B, T, cfg, "", "", "", 3000) : JoinResult{};
    check(!(T.ok && R.ok) && says(T.ok ? R.why : T.why, "disagree"), "align, home-bad: still refused");
  }
  {  // a strong rival (rival()): the alignment does not choose between two sets that many matches hold
    AlignCase c;
    if (!c.open) return;
    c.p.truth.only_b = {100, 101, 102};
    c.p.truth.wrong_turn_deg = 0;
    for (std::uint32_t k = 5; k <= 10; ++k) c.p.truth.wrong.insert({k, 99 + k});
    const JoinTransform T0 = c.run(c.cfg), T = c.with(kFrameB);
    check(!T.ok && T.why == T0.why && says(T.why, "ambiguous"), ("align, strong rival: refused as without it: " + T.why).c_str());
  }
  for (int wrong = 0; wrong < 2; ++wrong) {  // a checked hand-over places B: the alignment agrees with it, or refuses
    Pair p = make_pair_maps(Pose2{}, 0.0, 1.0);
    const Pose2 start = p.b.truth.front();
    p.b.saved = saved_of(p.b.truth, start, 0.0, 1.0);
    p.a.last_pose = true;
    p.a.last = start;
    p.a.truth.push_back(start);
    p.a.saved.push_back(start);
    p.truth.a = p.a.truth;
    p.truth.only_b = {100};
    check(write_map(p.root, p.a) && write_map(p.root, p.b), "align, hand-over: the maps are written");
    JoinConfig cfg = test_config();
    cfg.handover = true;
    cfg.use_matches = false;
    JoinSide A, B;
    if (!open_both(p, cfg, &A, &B)) return;
    Truth again = p.truth;
    const JoinTransform T0 = estimate_join(A, B, cfg, matcher(&again));
    const JoinTransform T = estimate_join(A, B, aligned(cfg, missed(start, wrong ? 1.4 : 0.3, 0, 5)), matcher(&p.truth));
    if (wrong == 0) check(T.ok && T.handover_checked && !T.align_decided && same_transform(T0, T), ("align, hand-over: it places B: " + T.why).c_str());
    else check(!T.ok && says(T.why, "alignment is contradicted"), ("align, hand-over: a wrong alignment is refused: " + T.why).c_str());
    remove_tree(p.root);
  }
}

// A stand-in for the finder (map_find.hpp): each station of B in `at` is found where it truly stood, moved by its entry, with the score and the lead.
struct Places {
  struct At {
    double dx = 0, dy = 0, turn_deg = 0, score = 60, lead = 20;
  };
  std::vector<Pose2> truth;  // B's, A's frame
  std::map<std::uint32_t, At> at;
  int calls = 0;
  std::atomic<bool>* stop = nullptr;  // set at the first call
  FindResult operator()(const std::vector<StationRec>& on, const StationRec& b) {
    ++calls;
    if (stop != nullptr) stop->store(true);
    FindResult r;
    const auto it = at.find(b.id);
    if (it == at.end()) return r;
    const Pose2& t = truth[b.id - 100];
    r.pose = {t.x + it->second.dx, t.y + it->second.dy, geom::wrap(t.h + rad(it->second.turn_deg))};
    r.score = it->second.score;
    r.rival_score = r.score - it->second.lead;
    FindWitness w;
    for (std::size_t k = 1; k < on.size(); ++k)
      if (std::hypot(on[k].x - r.pose.x, on[k].y - r.pose.y) < std::hypot(on[static_cast<std::size_t>(w.index)].x - r.pose.x, on[static_cast<std::size_t>(w.index)].y - r.pose.y))
        w.index = static_cast<int>(k);
    r.witnesses.push_back(w);
    return r;
  }
};

void align_search() {  // the matches leave the alignment open: B's stations looked up one by one on the whole of A
  using At = Places::At;
  AlignCase c;
  if (!c.open) return;
  c.p.truth.none = true;
  const Pose2 o = overlap(), hand = missed(kFrameB, 0.3, 0.2, 6, o.x, o.y);
  const auto run = [&](std::map<std::uint32_t, At> at, const Pose2& t, JoinConfig cfg, int* calls) {
    Places f;
    f.truth = c.p.b.truth;
    f.at = std::move(at);
    cfg = aligned(cfg, t);
    cfg.finder = [&f](const std::vector<StationRec>& on, const StationRec& b) { return f(on, b); };
    const JoinTransform T = c.run(cfg);
    if (calls != nullptr) *calls = f.calls;
    return T;
  };
  const auto look = [&](std::map<std::uint32_t, At> at) { return run(std::move(at), hand, c.cfg, nullptr); };
  const std::map<std::uint32_t, At> four = {{101, {0.05, 0, 2}}, {102, {0, -0.05, -2}}, {107, {-0.05, 0, 1}}, {108, {0, 0.05, -1}}};
  {
    const JoinTransform T = look(four);
    std::printf("align, search: %s\n", T.ok ? T.sources.back().note.c_str() : T.why.c_str());
    check(T.ok && T.align_decided && T.searched == 10 && T.places_found == 4 && T.places_used == 4 && T.support == 4 && T.support_stations == 4 && T.contradicting == 0,
          ("align, search: four places join the maps: " + T.why).c_str(), T.places_used, 4);
    check(off_truth(c.p, T.t) < 0.12 && off_truth(c.p, hand) > 0.3, "align, search: the places put B, not the operator's hand", off_truth(c.p, T.t), 0.12);
    const JoinResult R = join_maps(c.A, c.B, T, aligned(c.cfg, hand), "", "", "", 3000);
    check(R.ok && R.inter_edges == 4 && R.gate_checked == 4 && R.gate_refused == 0 && std::hypot(R.origin_b_x - kFrameB.x, R.origin_b_y - kFrameB.y) < 0.12,
          ("align, search: solved with the places as its edges: " + R.why).c_str(), std::hypot(R.origin_b_x - kFrameB.x, R.origin_b_y - kFrameB.y), 0.12);
    check(same_transform(T, run(four, missed(kFrameB, -0.3, 0.1, -7, o.x, o.y), c.cfg, nullptr)), "align, search: another rough hand, the same transform");
    for (const Pose2& w : {missed(kFrameB, 1.5, 0, 0, o.x, o.y), missed(kFrameB, 0, 0, 40, o.x, o.y)}) {
      const JoinTransform Tw = run(four, w, c.cfg, nullptr);
      check(!Tw.ok && !Tw.align_decided && says(Tw.why, "0 agree with each other and the operator"), ("align, search, a wrong hand: refused: " + Tw.why).c_str());
    }
    // each station may stand with the hand, its place at its limit and its heading at its, but not both at once
    const JoinTransform Tb = run({{101, {}}, {102, {}}, {107, {}}}, missed(kFrameB, 0.75, 0, 15, o.x, o.y), c.cfg, nullptr);
    check(!Tb.ok && says(Tb.why, "together they put B"), ("align, search, off in place and heading: refused: " + Tb.why).c_str());
  }
  {  // stations found 0.6 m and more from any of A's: the edge carries where they stood, not "at one place with A's"
    const JoinTransform T = look({{103, {}}, {104, {}}, {106, {}}});
    const JoinResult R = join_maps(c.A, c.B, T, aligned(c.cfg, hand), "", "", "", 3000);
    check(T.ok && R.ok && std::hypot(R.origin_b_x - kFrameB.x, R.origin_b_y - kFrameB.y) < 0.02 && std::fabs(geom::wrap(R.origin_b_h - kFrameB.h)) < rad(1),
          ("align, search, found between A's stations: B where it truly lies: " + T.why + R.why).c_str(), std::hypot(R.origin_b_x - kFrameB.x, R.origin_b_y - kFrameB.y), 0.02);
  }
  {  // too few, too weak, at one place, too uncertain
    const JoinTransform T2 = look({{101, {}}, {107, {}}});
    check(!T2.ok && says(T2.why, "NOT checked: no match") && says(T2.why, "2 agree with each other and the operator (needs 3)"), ("align, search, two places: refused: " + T2.why).c_str());
    const JoinTransform Ts = look({{101, {}}, {107, {}}, {108, {0, 0, 0, 39, 20}}});
    const JoinTransform Tl = look({{101, {}}, {107, {}}, {108, {0, 0, 0, 60, 4}}});
    check(!Ts.ok && Ts.places_found == 2 && !Tl.ok && Tl.places_found == 2, "align, search: a low score or a small lead does not count", Ts.places_found + Tl.places_found, 4);
    JoinConfig near = c.cfg;
    near.search_spread_m = 5.0;
    const JoinTransform Tn = run(four, hand, near, nullptr);
    check(!Tn.ok && says(Tn.why, "at one place"), ("align, search, all at one place: refused: " + Tn.why).c_str());
    JoinConfig strict = c.cfg;
    strict.max_sd_m = 0.05;
    const JoinTransform Tu = run(four, hand, strict, nullptr);
    check(!Tu.ok && says(Tu.why, "closely enough"), ("align, search, too uncertain: refused: " + Tu.why).c_str());
  }
  {  // stations that do not agree with the rest are left out: 0.6 m off, or turned
    std::map<std::uint32_t, At> at = four;
    at[103] = {0.6, 0, 0};
    at[104] = {0, 0, 14};
    const JoinTransform T = look(at);
    check(T.ok && T.places_found == 6 && T.places_used == 4 && T.contradicting == 2 && off_truth(c.p, T.t) < 0.12, ("align, search: two that disagree are left out: " + T.why).c_str(),
          T.places_used, 4);
  }
  {  // a wall's repeated texture: two stations shifted together by 0.8 m, which the hand allows too
    std::map<std::uint32_t, At> at = four;
    at[103] = at[104] = {0.8, 0, 0};
    const JoinTransform T = run(at, missed(kFrameB, 0.3, 0, 0, o.x, o.y), c.cfg, nullptr);
    check(!T.ok && says(T.why, "ambiguous") && says(T.why, "2 of its own"), ("align, search, two shifted together: refused: " + T.why).c_str());
  }
  {  // places elsewhere, which the hand contradicts: as many do not stop the join, more do
    std::map<std::uint32_t, At> at = four;
    at.erase(108);
    for (const std::uint32_t k : {103u, 104u, 105u}) at[k] = {2.5, 0, 0};
    const JoinTransform T = look(at);
    check(T.ok && T.places_used == 3 && off_truth(c.p, T.t) < 0.12, ("align, search, as many elsewhere: the operator decides: " + T.why).c_str(), T.places_used, 3);
    at[106] = {2.5, 0, 0};
    const JoinTransform Tm = look(at);
    check(!Tm.ok && says(Tm.why, "ambiguous") && says(Tm.why, "4 of its own"), ("align, search, more elsewhere: refused: " + Tm.why).c_str());
  }
  {  // the matcher's pairs with the places: the headings that agree stay, one that contradicts is left out, too many refuse the join
    c.p.truth.none = false;
    c.p.truth.only_b = {103, 104};
    const JoinTransform T = look(four);
    check(T.ok && T.places_used == 4 && T.support == 7 && T.support_stations == 6, ("align, search: the matcher's headings join too: " + T.why).c_str(), T.support, 7);
    c.p.truth.only_b.clear();
    c.p.truth.none = true;
    c.p.truth.wrong_turn_deg = 0;
    c.p.truth.wrong = {{8u, 107u}};  // (1.2 m from where it stood)
    const Pose2 between_them = missed(kFrameB, -0.4, 0, 0, o.x, o.y);
    const JoinTransform Tw = run(four, between_them, c.cfg, nullptr);
    check(Tw.ok && Tw.accepted == 1 && Tw.support == 4 && Tw.contradicting == 1 && off_truth(c.p, Tw.t) < 0.12, ("align, search: a pair that contradicts the places is left out: " + Tw.why).c_str(),
          Tw.support, 4);
    JoinConfig none = c.cfg;
    none.max_outlier_share = 0.1;
    const JoinTransform To = run(four, between_them, none, nullptr);
    check(!To.ok && says(To.why, "contradict the 4"), ("align, search: too many pairs against the places: refused: " + To.why).c_str());
    c.p.truth.wrong.clear();
  }
  {  // only as the last resort: not without an alignment, where the matches decide or contradict it, or when told not to
    int calls = 0;
    JoinConfig off = c.cfg;
    off.align_search = false;
    const JoinTransform To = run(four, hand, off, &calls);
    check(!To.ok && calls == 0 && To.why == c.run(aligned(off, hand)).why, "align, search: switched off, refused as before", calls, 0);
    c.p.truth.none = false;
    const JoinTransform T = run(four, hand, c.cfg, &calls);
    check(T.ok && !T.align_decided && calls == 0, "align, search: not looked up when the matches place B", calls, 0);
    c.p.truth.only_b = {100};
    const JoinTransform Td = run(four, missed(kFrameB, 0.3, 0.3, 8), c.cfg, &calls);
    check(Td.ok && calls == 0, "align, search: not looked up when the matches and the alignment are enough", calls, 0);
    const JoinTransform Tc = run({{101, {1.5, 0, 0}}, {102, {1.5, 0, 0}}, {107, {1.5, 0, 0}}}, missed(kFrameB, 1.5, 0, 0), c.cfg, &calls);
    check(!Tc.ok && calls == 0 && says(Tc.why, "contradicted"), ("align, search: not looked up when the matches contradict it: " + Tc.why).c_str(), calls, 0);
    Places f;
    JoinConfig plain = c.cfg;
    plain.finder = [&f](const std::vector<StationRec>& on, const StationRec& b) { return f(on, b); };
    check(!c.run(plain).ok && f.calls == 0, "align, search: not looked up without an alignment", f.calls, 0);
    c.p.truth.only_b.clear();
    c.p.truth.none = true;
    std::atomic<bool> stop{false};
    f.truth = c.p.b.truth;
    f.at = four;
    f.stop = &stop;
    plain = aligned(plain, hand);
    plain.cancel = &stop;
    check(!c.run(plain).ok && f.calls == 1, "align, search: a stop cuts it short", f.calls, 1);
  }
}

// A rest record (rest_check.hpp's two files) for the newest revision of a map write_map wrote, at `pose`, with a made-up frame of n bytes and
// roverd's word as a station keeper writes it.
bool write_rest_for(const std::string& root, const std::string& id, const Pose2& pose, std::size_t n, std::vector<unsigned char>* frame) {
  LoadedMap m;
  std::string err;
  if (!load_map(root, id, 1024, &m, &err)) return false;
  frame->resize(n);
  for (std::size_t i = 0; i < n; ++i) (*frame)[i] = static_cast<unsigned char>(i * 7 + 3);
  RestRecord r;
  r.valid = true;
  r.revision = m.info.seq;
  r.pan_left_deg = 4.5;
  r.x = pose.x;
  r.y = pose.y;
  r.heading = pose.h;
  r.var_x = 0.0004;
  r.var_y = 0.0009;
  r.var_h = 0.0001;
  r.saved_wall_ns = 77;
  r.boot_id = "boot-x";
  r.have_roverd = r.roverd_synced = true;
  r.roverd_seq = 1234;
  r.roverd_intent_seq = 9;
  r.roverd_source_ns = 55;
  r.roverd_hz = 50;
  r.roverd_instance = 42;
  r.roverd_motion_commands = 17;
  r.how = "settle";
  r.have_jpeg = true;
  r.jpeg_size = n;
  r.jpeg_crc = crc32(frame->data(), n);
  const std::string t = r.to_text(), dir = root + "/" + id;
  return map_dir_detail::atomic_write(dir + "/rest.jpg", frame->data(), n, &err) && map_dir_detail::atomic_write(dir + "/rest.txt", t.data(), t.size(), &err);
}

}  // namespace

// The rover's pose and rest record carried through a join (rover-bot#164, docs/2026-12-21-continue-from-join.md). A join's output used to have no rest
// record, so a load of it had no view to check, and the next start found nothing to go on with. Now:
//   a join (B saved later) writes the newer map's rest record for its revision, the pose carried as the last pose is, roverd's word and the frame as
//   they were, the transform's covariance added; a start's load_rest_record reads it;
//   JOIN_AND_CONTINUE's join (JoinAsk carry) takes B's last pose and rest record even when A was saved later, and says the carried pose and its sd,
//   also in a dry run; A being the map being built (live_id) is refused; a B without a rest record still joins, with the pose and no record.
void service_carry() {
  namespace mw = map_wire;
  Pair p = make_pair_maps(Pose2{}, 0.0, 1.0);  // both begun on the triangle: B's frame is A's
  p.a.home = p.b.home = true;
  p.a.last_pose = p.b.last_pose = true;
  p.a.last = Pose2{p.a.saved[3].x + 0.1, p.a.saved[3].y, p.a.saved[3].h};
  p.b.last = Pose2{p.b.saved[6].x + 0.05, p.b.saved[6].y - 0.04, geom::wrap(p.b.saved[6].h + rad(10))};
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "carry: the maps are written");
  std::string err;
  check(map_dir_detail::atomic_write(p.root + "/map-a/name", "lab", 3, &err) && map_dir_detail::atomic_write(p.root + "/map-b/name", "hall", 4, &err), "carry: named");
  std::vector<unsigned char> frame_a, frame_b;
  check(write_rest_for(p.root, "map-a", p.a.last, 300, &frame_a) && write_rest_for(p.root, "map-b", p.b.last, 420, &frame_b), "carry: the rest records are written");
  const JoinConfig cfg = test_config();
  // a plain join, B saved later: the joined map's last pose and rest record are B's
  JoinAsk ask;
  ask.a = "lab";
  ask.b = "hall";
  ask.name = "plain";
  JoinVerdict v = run_join(p.root, ask, cfg, 3000, matcher(&p.truth));
  check(v.joined && v.rest_carried && !v.has_carried, ("carry: a plain join carries B's rest record, and no pose is asked for: " + v.text).c_str());
  LoadedMap J;
  check(load_map(p.root, v.result_id, 1024, &J, &err) && J.info.have_last_pose, "carry: the joined map loads with a last pose");
  check(J.info.have_last_sd && J.info.last_sd_m >= 0.03 - 1e-9 && J.info.last_sd_m >= v.t_sd_m && J.info.last_sd_rad >= v.t_sd_heading - 1e-9,
        "carry: with an sd: B's own and the transform's", J.info.last_sd_m, v.t_sd_m);
  RestRecord rec;
  std::vector<unsigned char> jpeg;
  std::string why;
  check(load_rest_record(p.root + "/" + v.result_id, J.info.seq, &rec, &jpeg, &why), ("carry: a start reads the joined map's rest record: " + why).c_str());
  check(jpeg == frame_b && rec.pan_left_deg == 4.5 && rec.how == "settle" && rec.boot_id == "boot-x", "carry: the frame, its pan and how, B's");
  check(rec.names_roverd() && rec.roverd_instance == 42 && rec.roverd_motion_commands == 17 && rec.roverd_seq == 1234, "carry: roverd's word as B's rest record had it");
  check(std::hypot(rec.x - J.info.last_x, rec.y - J.info.last_y) < 1e-4 && std::fabs(geom::wrap(rec.heading - J.info.last_heading)) < 1e-5,
        "carry: the record's pose is the joined map's last pose (one carry)", std::hypot(rec.x - J.info.last_x, rec.y - J.info.last_y));
  check(std::hypot(rec.x - p.b.last.x, rec.y - p.b.last.y) < 0.08 && std::fabs(geom::wrap(rec.heading - p.b.last.h)) < rad(2),
        "carry: B's frame is A's here, so the carried pose is about B's own", std::hypot(rec.x - p.b.last.x, rec.y - p.b.last.y));
  check(rec.var_x > 0.0004 && rec.var_y > 0.0009 && rec.var_h > 0.0001, "carry: the transform's covariance is added", rec.var_x, 0.0004);
  // JOIN_AND_CONTINUE's join with A saved later: still B's pose and record (B is the map the rover is on)
  {
    MapSpec a2 = p.a;
    a2.saved_ns = 5000;
    check(write_map(p.root, a2), "carry: A saved again, later than B");
  }
  check(write_rest_for(p.root, "map-a", p.a.last, 300, &frame_a), "carry: A's rest record for its new revision");
  JoinAsk cont = ask;
  cont.name = "";
  cont.carry = true;
  cont.live_id = "map-b";
  cont.dry_run = true;
  v = run_join(p.root, cont, cfg, 6000, matcher(&p.truth));
  check(v.joined && v.has_carried && v.result_id.empty() && !v.rest_carried, ("carry: a dry run says the carried pose and writes nothing: " + v.text).c_str());
  check(std::hypot(v.carried_x - p.b.last.x, v.carried_y - p.b.last.y) < 0.08 && std::fabs(geom::wrap(v.carried_h - p.b.last.h)) < rad(2),
        "carry: B's last pose, not A's newer one", std::hypot(v.carried_x - p.b.last.x, v.carried_y - p.b.last.y));
  check(v.carried_sd_m >= kCarrySdFloorM && v.carried_sd_h >= kCarrySdFloorRad && v.carried_sd_m >= v.t_sd_m && v.carried_sd_m >= 0.03 - 1e-9,
        "carry: its sd, at least the floor and the transform's", v.carried_sd_m, v.t_sd_m);
  check(v.carried_sd_m >= std::sqrt(0.0009) - 1e-9 && v.carried_sd_h >= std::sqrt(0.0001) - 1e-9, "carry: ... and B's own (its rest record's larger axis)", v.carried_sd_m, 0.03);
  check(v.carried_own, "carry: B's rest record gave its own sd");
  check(v.text.find("the rover would be at (") != std::string::npos, ("carry: the words say where: " + v.text).c_str());
  cont.dry_run = false;
  v = run_join(p.root, cont, cfg, 6000, matcher(&p.truth));
  check(v.joined && v.has_carried && v.rest_carried && v.result_name == "join-lab-hall", ("carry: JOIN_AND_CONTINUE's join: " + v.text).c_str());
  LoadedMap K;
  check(load_map(p.root, v.result_id, 1024, &K, &err) && K.info.have_last_pose, "carry: it loads");
  check(std::hypot(K.info.last_x - v.carried_x, K.info.last_y - v.carried_y) < 1e-4 && std::fabs(geom::wrap(K.info.last_heading - v.carried_h)) < 1e-5,
        "carry: the joined map's last pose is the carried one");
  check(load_rest_record(p.root + "/" + v.result_id, K.info.seq, &rec, &jpeg, &why) && jpeg == frame_b, ("carry: ... and its rest record B's frame: " + why).c_str());
  // B saved again after the save the continue asked for: refused (the pose at that save is the one the rover stood at)
  {
    LoadedMap B;
    check(load_map(p.root, "map-b", 1024, &B, &err), "carry: B loads");
    JoinAsk again = cont;
    again.name = "again";
    again.b_seq = B.info.seq + 1;
    v = run_join(p.root, again, cfg, 6500, matcher(&p.truth));
    check(!v.joined && v.text.find("saved again") != std::string::npos, ("carry: B's revision is not the one asked for: " + v.text).c_str());
    again.b_seq = B.info.seq;
    again.dry_run = true;
    v = run_join(p.root, again, cfg, 6500, matcher(&p.truth));
    check(v.joined && v.has_carried, ("carry: ... and it is: " + v.text).c_str());
  }
  // A is the map being built: refused before anything is read
  JoinAsk self = cont;
  self.a = "hall";
  self.b = "lab";
  self.name = "x";
  v = run_join(p.root, self, cfg, 7000, matcher(&p.truth));
  check(!v.joined && v.refusal == mw::kRefBadName && v.text.find("is the map being built") != std::string::npos, ("carry: A being the map being built: " + v.text).c_str());
  // B without a rest record: joined, the pose carried, no record (the next start's load has no view to check: the join's word is what it has)
  check(std::remove((p.root + "/map-b/rest.txt").c_str()) == 0, "carry: B's rest record removed");
  cont.name = "no-rest";
  v = run_join(p.root, cont, cfg, 8000, matcher(&p.truth));
  check(v.joined && v.has_carried && !v.rest_carried && !v.carried_own && v.carried_sd_m >= kCarrySdFloorM, ("carry: B without a rest record: " + v.text).c_str());
  check(!load_rest_record(p.root + "/" + v.result_id, 1, &rec, &jpeg, &why), "carry: ... and the joined map has none");
  remove_tree(p.root);
}

// The join asked for over the bus (join_service.hpp run_join, MapCommand JOIN_MAPS, rover-bot#164): by the maps' names, a dry run writes nothing,
// a join writes a new named map that a load finds by that name (A and B untouched), a second gets a fresh id, a missing name and evidence that
// disagrees are refused with the right MapRefusal and slam-join's words.
void service() {
  namespace mw = map_wire;
  Pair p = make_pair_maps(Pose2{}, 0.0, 1.0);  // both maps begun on the triangle
  p.a.home = p.b.home = true;
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "service: the maps are written");
  std::string err;
  check(map_dir_detail::atomic_write(p.root + "/map-a/name", "lab", 3, &err) && map_dir_detail::atomic_write(p.root + "/map-b/name", "lab later", 9, &err),
        "service: the maps are named");
  std::map<std::string, std::uint32_t> before, after;
  snapshot(p.root, &before);
  const JoinConfig cfg = test_config();
  JoinAsk ask;
  ask.a = "lab";
  ask.b = "lab later";
  ask.dry_run = true;
  JoinVerdict v = run_join(p.root, ask, cfg, 3000, matcher(&p.truth));
  check(v.joined && v.refusal == mw::kRefNone && v.has_transform && v.home_used && v.result_id.empty(), ("service: a dry run would join: " + v.text).c_str());
  check(v.result_name == "join-lab-lab later" && v.stations_a == 12 && v.stations_b == 10 && v.matches_used > 0, "service: its name, stations and matches");
  check(std::fabs(v.t_x) < 0.05 && std::fabs(v.t_y) < 0.05 && std::fabs(v.t_heading) < rad(2), "service: B's transform is the identity (the home)", std::hypot(v.t_x, v.t_y));
  check(v.text.find("would join 'lab' + 'lab later'") == 0 && v.text.find("dry run") != std::string::npos, ("service: the words: " + v.text).c_str());
  check(v.has_solved_origin && std::hypot(v.b_origin_x, v.b_origin_y) < 0.1 && std::fabs(v.b_origin_h) < rad(3),
        "service: a dry run says where the solve put B's origin (near the home's, here)", std::hypot(v.b_origin_x, v.b_origin_y));
  snapshot(p.root, &after);
  check(after == before && list_maps(p.root).size() == 2, "service: a dry run writes nothing");
  ask.dry_run = false;
  ask.name = "both";
  {  // a join cancelled before it starts (roverslam stopping): nothing saved, nothing left in the staging directory
    std::atomic<bool> stop{true};
    JoinAsk c = ask;
    c.cancel = &stop;
    v = run_join(p.root, c, cfg, 3000, matcher(&p.truth));
    check(!v.joined && v.refusal == mw::kRefNone && v.text.find("cancelled") == 0, ("service: cancelled at once: " + v.text).c_str());
    // ... and in the matching: the flag set by the third match the matcher is asked for
    stop = false;
    int calls = 0;
    Corrector::MatchFn inner = matcher(&p.truth);
    Corrector::MatchFn m = [&](const StationRec& a, const StationRec& b, bool o, double d, double dx, double dy) {
      if (++calls == 3) stop = true;
      return inner(a, b, o, d, dx, dy);
    };
    v = run_join(p.root, c, cfg, 3000, m);
    check(!v.joined && v.text.find("cancelled") == 0 && calls == 3, ("service: cancelled in the matching: " + v.text).c_str(), calls, 3);
    after.clear();
    snapshot(p.root, &after);
    check(after == before && list_maps(p.root).size() == 2 && !map_dir_detail::is_dir(p.root + "/" + kJoinStaging), "service: a cancelled join writes nothing");
  }
  // a join killed while it wrote left its half map in the staging directory: the next join removes it, without following a link out of it
  check(::mkdir((p.root + "/" + kJoinStaging).c_str(), 0755) == 0 && ::mkdir((p.root + "/" + kJoinStaging + "/join-x").c_str(), 0755) == 0 &&
            map_dir_detail::atomic_write(p.root + "/" + kJoinStaging + "/join-x/half", "x", 1, &err) &&
            ::symlink((p.root + "/map-a").c_str(), (p.root + "/" + kJoinStaging + "/join-x/link").c_str()) == 0,
        "service: a killed join's leftovers");
  const std::vector<MapSummary> start_before = continuable_maps(p.root);
  v = run_join(p.root, ask, cfg, 3000, matcher(&p.truth));
  check(v.joined && v.result_id == "join-map-a--map-b" && v.result_name == "both", ("service: joined: " + v.text).c_str());
  check(saved_map_id(p.root, "both") == v.result_id && named_maps(p.root).front().first == "both", "service: a load finds it by its name, newest first");
  check(!map_dir_detail::is_dir(p.root + "/" + kJoinStaging), "service: the staging directory is gone (the leftovers with it)");
  after.clear();
  snapshot(p.root, &after);
  for (const auto& f : before) check(after.count(f.first) == 1 && after[f.first] == f.second, ("service: A and B untouched: " + f.first).c_str());
  {  // the start rule: the join is the newest saved map by its stamp, but not one the next boot continues (the rover was never on it)
    const std::vector<MapSummary> all = list_maps(p.root), start = continuable_maps(p.root);
    check(all.size() == 3 && all.front().id == v.result_id && all.front().join_only, "service: listed newest, as a join's output");
    check(start.size() == 2 && start_before.size() == 2 && start.front().id == start_before.front().id && start.front().id == "map-b",
          "service: the start rule's choice is unchanged by a join without load");
  }
  LoadedMap J;
  check(load_map(p.root, v.result_id, 1024, &J, &err) && J.info.stations.size() == 22 && J.info.home_marker, "service: the joined map loads, 12 + 10 stations, home");
  const std::string joined_id = v.result_id;
  // the same name again: refused (a load by it would take the newer, the other hidden from the list), nothing written
  v = run_join(p.root, ask, cfg, 4000, matcher(&p.truth));
  check(!v.joined && v.refusal == mw::kRefBadName && v.text.find("already") != std::string::npos && list_maps(p.root).size() == 3,
        ("service: a name already saved: " + v.text).c_str());
  ask.name = "both again";
  v = run_join(p.root, ask, cfg, 4000, matcher(&p.truth));
  check(v.joined && v.result_id == "join-map-a--map-b-2", ("service: a second join gets a fresh id: " + v.result_id).c_str());
  {  // a load of the join, then its first saving: a map like any other, the one the next boot continues
    MapDir md(p.root, joined_id);
    std::uint64_t seq = 0;
    RevisionInfo ri = J.info;
    check(md.open(&seq) && seq > J.info.seq, "service: the loaded join saves again");
    ri.seq = seq;
    ri.saved_wall_ns = 9000;
    ri.clean = true;
    check(md.commit(&ri, nullptr, 0), ("service: its next revision: " + md.error()).c_str());
    const std::vector<MapSummary> start = continuable_maps(p.root);
    check(!start.empty() && start.front().id == joined_id && !start.front().join_only, "service: saved after a load, the join is the map the start rule continues");
  }
  ask.b = "attic";
  v = run_join(p.root, ask, cfg, 5000, matcher(&p.truth));
  check(!v.joined && v.refusal == mw::kRefNoSuchMap && v.text == "no saved map called 'attic'", ("service: a missing name: " + v.text).c_str());
  {  // names cut for the words never inside a UTF-8 character (robo-control's protobuf refuses a split one, and the whole status with it)
    const std::string a = std::string(39, 'a') + "\xc3\xa9" + "x", b = std::string(79, 'b') + "\xe2\x82\xac";
    check(map_dir_detail::atomic_write(p.root + "/map-a/name", a.data(), a.size(), &err) && map_dir_detail::atomic_write(p.root + "/map-b/name", b.data(), b.size(), &err),
          "service-utf8: the maps renamed");
    JoinAsk u;
    u.a = a;
    u.b = std::string(79, 'z') + "\xc3\xa9";
    v = run_join(p.root, u, cfg, 6000, matcher(&p.truth));
    check(v.refusal == mw::kRefNoSuchMap && utf8_ok(v.text) && v.text == "no saved map called '" + std::string(79, 'z') + "'", ("service-utf8: " + v.text).c_str());
    u.b = b;
    u.dry_run = true;
    v = run_join(p.root, u, cfg, 6000, matcher(&p.truth));
    check(v.joined && utf8_ok(v.text) && utf8_ok(v.result_name) && v.text.find("'" + std::string(39, 'a') + "' + '") != std::string::npos,
          ("service-utf8: the words: " + v.text).c_str());
    check(utf8_ok(utf8_cut(b, 80)) && utf8_cut(b, 80).size() == 79 && utf8_cut(b, 82).size() == 82 && utf8_cut(a, 40) == std::string(39, 'a') &&
              utf8_cut("ab", 5) == "ab" && utf8_cut("\xc3\xa9", 1).empty(),
          "service-utf8: utf8_cut");
  }
  remove_tree(p.root);

  // evidence that disagrees (both say home, B's frame is 0.5 m and 10 deg off): JOIN_REFUSED with slam-join's words, nothing written
  Pair q = make_pair_maps(Pose2{0.5, 0.2, rad(10)}, 0.0, 1.0);
  q.a.home = q.b.home = true;
  check(write_map(q.root, q.a) && write_map(q.root, q.b), "service-bad: the maps are written");
  check(map_dir_detail::atomic_write(q.root + "/map-a/name", "lab", 3, &err) && map_dir_detail::atomic_write(q.root + "/map-b/name", "hall", 4, &err),
        "service-bad: the maps are named");
  JoinAsk bad;
  bad.a = "lab";
  bad.b = "hall";
  v = run_join(q.root, bad, cfg, 3000, matcher(&q.truth));
  check(!v.joined && v.refusal == mw::kRefJoinRefused && v.text.find("disagree") != std::string::npos && list_maps(q.root).size() == 2,
        ("service-bad: refused, with the numbers: " + v.text).c_str());
  remove_tree(q.root);
}

// The same join with an operator's alignment in the ask (MapCommand 13 to 16): what the verdict says was used, whether it decided, and how far B's
// origin ended from it; refused as JOIN_REFUSED, with where the evidence puts B; an ask without one is answered as before.
void service_align() {
  namespace mw = map_wire;
  Pair p = make_pair_maps(Pose2{1.3, -0.7, rad(25)}, 0.0, 1.0);
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "service-align: the maps are written");
  std::string err;
  check(map_dir_detail::atomic_write(p.root + "/map-a/name", "lab", 3, &err) && map_dir_detail::atomic_write(p.root + "/map-b/name", "hall", 4, &err),
        "service-align: the maps are named");
  p.truth.only_b = {100};  // too thin alone
  const JoinConfig cfg = test_config();
  JoinAsk ask;
  ask.a = "lab";
  ask.b = "hall";
  ask.dry_run = true;
  Truth t = p.truth;
  const JoinVerdict plain = run_join(p.root, ask, cfg, 3000, matcher(&t));
  check(!plain.joined && plain.refusal == mw::kRefJoinRefused && says(plain.text, "too little evidence") && !plain.align && !plain.has_align_off && !says(plain.text, "operator"),
        ("service-align: without one, refused as before: " + plain.text).c_str());
  ask.align = true;
  ask.align_x = 1.6;
  ask.align_y = -1.1;
  ask.align_h = rad(33 - 360);  // (wrapped: 33 degrees)
  t = p.truth;
  JoinVerdict v = run_join(p.root, ask, cfg, 3000, matcher(&t));
  check(v.joined && v.align && v.align_decided && v.text.rfind("look at the walls (the matches alone were refused): would join", 0) == 0 && v.matches_used == 3 && v.align_x == 1.6 && v.align_y == -1.1 && std::fabs(v.align_h - rad(33)) < 1e-9,
        ("service-align: joined, and says what it used: " + v.text).c_str());
  check(v.has_align_off && v.has_solved_origin && std::fabs(v.align_off_m - std::hypot(v.b_origin_x - 1.6, v.b_origin_y + 1.1)) < 1e-9 && v.align_off_m > 0.4 &&
            v.align_off_m < 0.6 && v.align_off_h < rad(-6) && v.align_off_h > rad(-10),
        "service-align: how far B's origin ended from it", v.align_off_m, 0.5);
  check(says(v.text, "would join 'lab' + 'hall'") && says(v.text, "the operator's alignment decided") && v.text.size() <= mw::kMaxReplyText, ("service-align: the words: " + v.text).c_str());
  {  // no match at all, and the look-up finds four places: the reply begins with what the join stands on
    JoinConfig look = cfg;
    Places f;
    f.truth = p.b.truth;
    f.at = {{101, {0.05, 0, 2}}, {102, {0, -0.05, -2}}, {107, {-0.05, 0, 1}}, {108, {0, 0.05, -1}}};
    look.finder = [&f](const std::vector<StationRec>& on, const StationRec& b) { return f(on, b); };
    t = p.truth;
    t.none = true;
    JoinAsk near = ask;
    near.align_x = 1.4;
    near.align_y = -0.8;
    near.align_h = rad(27);
    const JoinVerdict w = run_join(p.root, near, look, 3000, matcher(&t));
    check(w.joined && w.align_decided && w.text.rfind("look at the walls (the matches alone were refused; 4 of those used are places the look-up found): would join", 0) == 0,
          ("service-align: a join on looked-up places says so first: " + w.text).c_str());
  }
  ask.align_x = 3.0;
  t = p.truth;
  v = run_join(p.root, ask, cfg, 3000, matcher(&t));
  check(!v.joined && v.refusal == mw::kRefJoinRefused && v.align && !v.align_decided && !v.has_transform && says(v.text, "contradicted"),
        ("service-align: a wrong one refused: " + v.text).c_str());
  p.truth.only_b.clear();  // enough evidence: refused still, and the verdict carries where the evidence puts B
  t = p.truth;
  v = run_join(p.root, ask, cfg, 3000, matcher(&t));
  check(!v.joined && v.refusal == mw::kRefJoinRefused && v.has_transform && std::fabs(v.t_x - 1.3) < 0.05 && v.has_align_off && v.align_off_m > 1.5 && !v.has_solved_origin,
        ("service-align: refused, with where the evidence puts B: " + v.text).c_str(), v.align_off_m, 1.7);
  check(v.text.size() < mw::kMaxReplyText && list_maps(p.root).size() == 2, "service-align: the whole reason fits the reply, nothing written", static_cast<double>(v.text.size()),
        mw::kMaxReplyText);
  remove_tree(p.root);
}

void mounts() {
  // The rule for a manifest with no mount lines.
  const MountLines settings = []() {
    MountLines m = old_mast_lines();
    for (auto& kv : m)
      if (kv.first == "slam_cam_height_mm" || kv.first == "slam_mount_height_mm") kv.second = "119";
    return m;
  }();
  std::string src;
  check(saved_map_mount(MountLines(), 1000, settings, &src) == old_mast_lines() && src.find("old mast") == 0, "mounts: no lines, saved before the head: the old mast");
  check(saved_map_mount(MountLines(), kNewHeadFromWallNs + 1, settings, &src) == settings && src.find("settings") != std::string::npos,
        "mounts: no lines, saved after: the settings'");
  check(saved_map_mount(settings, 1000, old_mast_lines(), &src) == settings && src == "own", "mounts: its own lines win");
  check(!same_camera_mount(old_mast_lines(), settings), "mounts: the heights differ");
  MountLines tof_moved = old_mast_lines();
  for (auto& kv : tof_moved)
    if (kv.first == "slam_tof_left_mm") kv.second = "21";
  check(same_camera_mount(old_mast_lines(), tof_moved), "mounts: the time-of-flight sensor's place is not the camera's");

  // The join: the matcher's settings come from the hook, for the maps' mount.
  Pair p = make_pair_maps(Pose2{}, 0.0, 1.0);
  p.a.home = p.b.home = true;
  p.b.mount = settings;  // B says the new head; A says nothing and is of before the head: the old mast
  check(write_map(p.root, p.a) && write_map(p.root, p.b), "mounts: the maps are written");
  p.truth.none = true;
  JoinConfig cfg = test_config();
  std::vector<MountLines> asked;
  cfg.settings_mount = settings;
  cfg.corr_for_mount = [&asked, base = cfg.corr](const MountLines& m) {
    asked.push_back(m);
    CorrectorConfig c = base;
    c.match.cam.f = same_camera_mount(m, old_mast_lines()) ? 165.0 : 119.0;  // a mark of which mount
    c.match.cam.tilt_rad = same_camera_mount(m, old_mast_lines()) ? 0.165 : 0.119;  // ... and the one a station's own camera carries
    return c;
  };
  JoinSide A, B;
  if (!open_both(p, cfg, &A, &B)) return;
  check(A.mount == old_mast_lines() && B.mount == settings && B.mount_source == "own", "mounts: each side's mount");
  JoinConfig jc;
  std::string why;
  check(A.recs.front().own_camera && B.recs.front().own_camera, "mounts: every station carries its own map's camera");
  // (the hook's matcher settings differ only in their mark; the cameras the stations carry are each map's)
  check(join_config_for(A, B, cfg, &jc, &why) && jc.corr.match.cam.f == 165.0, "mounts: different mounts: the settings are A's", jc.corr.match.cam.f, 165.0);
  {
    // Matched, solved and written as one map: the joined map's own mount is A's (the old mast), B's stations keep the new head (an other mount).
    const JoinTransform T0 = estimate_join(A, B, jc, matcher(&p.truth));
    check(T0.ok, ("mounts: different mounts are matched and placed: " + T0.why).c_str());
    const JoinResult D = join_maps(A, B, T0, jc, "", "map-ab", "", 3000);
    check(D.ok, ("mounts: different mounts: a dry run joins: " + D.why).c_str());
    const JoinResult W = join_maps(A, B, T0, jc, p.root, "map-mixed", "", 3000);
    check(W.ok, ("mounts: different mounts written as one: " + W.why).c_str());
    LoadedMap M;
    check(load_map(p.root, "map-mixed", 1024, &M, &why), ("mounts: the mixed map loads: " + why).c_str());
    std::size_t old_n = 0, new_n = 0, wrong = 0;
    const std::size_t na = A.size();
    for (std::size_t k = 0; k < M.info.stations.size(); ++k) {
      const MountLines& m = station_mount_lines(M.info, M.info.stations[k], M.info.mount);
      const bool from_b = k >= na;  // (A's stations first, B's after: join_maps)
      if (same_mount_lines(m, old_mast_lines())) ++old_n;
      if (same_mount_lines(m, settings)) ++new_n;
      if (!same_mount_lines(m, from_b ? settings : old_mast_lines())) ++wrong;
    }
    check(M.info.mount == old_mast_lines() && M.info.other_mounts.size() == 1, "mounts: the mixed map's own mount is A's, with one other");
    check(old_n == A.size() && new_n == B.size() && wrong == 0, "mounts: every station of the mixed map says its own map's mount", static_cast<double>(wrong), 0);
    // Opened again (as the next join, or slam-join, does): every station through its own camera.
    JoinSide X;
    check(open_join_side(p.root, "map-mixed", cfg, &X, &why), ("mounts: the mixed map opens: " + why).c_str());
    std::size_t bad = 0;
    for (std::size_t k = 0; k < X.recs.size(); ++k)
      if (!X.recs[k].own_camera || X.recs[k].camera.tilt_rad != (k >= na ? 0.119 : 0.165)) ++bad;
    check(X.recs.size() == A.size() + B.size() && bad == 0 && X.mounts_seen == 2, "mounts: opened again, each station carries its own camera", static_cast<double>(bad), 0);
    {  // A bad station_mount line (a mount the manifest has not): the map still opens at this revision, that station kept with no keyframes
      char rev[32];
      std::snprintf(rev, sizeof rev, "/rev-%09llu/manifest", static_cast<unsigned long long>(M.info.seq));
      const std::string path = p.root + "/map-mixed" + rev;
      std::vector<unsigned char> mb;
      map_dir_detail::read_whole(path, &mb);
      std::string text(mb.begin(), mb.end());
      const std::size_t at = text.find("station_mount ");
      const std::size_t eol = at == std::string::npos ? at : text.find('\n', at);
      if (at != std::string::npos && eol != std::string::npos) {
        const std::string line = text.substr(at, eol - at);
        const std::string sid = line.substr(14, line.find(' ', 14) - 14);
        std::string body = text.substr(0, text.rfind("crc32 "));
        body.replace(at, eol - at, "station_mount " + sid + " 7");
        char crc[32];
        std::snprintf(crc, sizeof crc, "crc32 %08x\n", static_cast<unsigned>(rover::slam::crc32(body.data(), body.size())));
        body += crc;
        std::string err;
        check(map_dir_detail::atomic_write(path, body.data(), body.size(), &err), "mounts: the manifest made bad");
        JoinSide Y;
        check(open_join_side(p.root, "map-mixed", cfg, &Y, &why) && Y.map.info.seq == M.info.seq && Y.unknown_mount == 1 &&
                  Y.map.info.mount_note.find("does not have") != std::string::npos,
              ("mounts: a bad station_mount line: the same revision opens, one station of no known mount: " + why).c_str());
        std::size_t no_kf = 0;
        for (const StationRec& r : Y.recs) no_kf += r.kf.empty() ? 1 : 0;
        check(no_kf == 1, "mounts: that station is left out of matching (no keyframes)", static_cast<double>(no_kf), 1);
        // and back as it was, for the join below
        check(map_dir_detail::atomic_write(path, text.data(), text.size(), &err), "mounts: the manifest put back");
      } else {
        check(false, "mounts: the mixed map has a station_mount line");
      }
    }
    // Joined again with a map of the old mast (on the home): the new head's stations keep it in the next map too.
    MapSpec c = p.a;
    c.id = "map-c";
    c.first_id = 500;
    c.saved_ns = 3000;
    check(write_map(p.root, c), "mounts: a third map, of the old mast");
    JoinSide C;
    check(open_join_side(p.root, "map-c", cfg, &C, &why), ("mounts: the third map opens: " + why).c_str());
    JoinConfig jc2;
    check(join_config_for(X, C, cfg, &jc2, &why), "mounts: the settings for the second join");
    const Corrector::MatchFn none = [](const StationRec&, const StationRec&, bool, double, double, double) {
      PairMatch pm;
      pm.why = "no match";
      return pm;
    };
    const JoinTransform T2 = estimate_join(X, C, jc2, none);
    check(T2.ok, ("mounts: the mixed map and the third joined on the home: " + T2.why).c_str());
    const JoinResult R2 = join_maps(X, C, T2, jc2, p.root, "map-mixed-c", "", 4000);
    check(R2.ok, ("mounts: the second join is written: " + R2.why).c_str());
    LoadedMap N;
    check(load_map(p.root, "map-mixed-c", 1024, &N, &why), ("mounts: the second join loads: " + why).c_str());
    std::size_t kept = 0;
    bad = 0;
    for (std::size_t k = 0; k < N.info.stations.size(); ++k) {
      const MountLines& m = station_mount_lines(N.info, N.info.stations[k], N.info.mount);
      const bool head = k >= na && k < na + B.size();  // (X's stations first: A's, then B's; C's after)
      if (head && same_mount_lines(m, settings)) ++kept;
      if (!same_mount_lines(m, head ? settings : old_mast_lines())) ++bad;
    }
    check(N.info.stations.size() == X.size() + C.size() && kept == B.size() && bad == 0, "mounts: across a second join every station keeps its mount",
          static_cast<double>(bad), 0);
  }
  // Both of the old mast: joined through it, and the joined map says it.
  p.b.mount = old_mast_lines();
  check(write_map(p.root, p.b), "mounts: B again, of the old mast");
  if (!open_both(p, cfg, &A, &B)) return;
  check(join_config_for(A, B, cfg, &jc, &why) && jc.corr.match.cam.f == 165.0, "mounts: the matcher through the old mast", jc.corr.match.cam.f, 165.0);
  const JoinTransform T = estimate_join(A, B, jc, matcher(&p.truth));
  check(T.ok, ("mounts: joined on the home: " + T.why).c_str());
  const JoinResult R = join_maps(A, B, T, jc, p.root, "map-ab", "", 3000);
  check(R.ok, ("mounts: the join is written: " + R.why).c_str());
  LoadedMap J;
  check(load_map(p.root, "map-ab", 1024, &J, &why) && J.info.mount == old_mast_lines(), "mounts: the joined map's manifest says the old mast");
  remove_tree(p.root);

  // The placement gate against the joined estimate: 6 degrees off with a match of 2 degrees sd passes the join's (8, 3 sd), not the corrector's
  // within-map test (4.5, 2 sd).
  geom::TwoView tv;
  tv.ok = true;
  tv.delta = rad(6.0);
  tv.sd_delta = rad(2.0);
  tv.translation = false;
  const JoinConfig gc = test_config();
  check(odometry_disagrees(tv, join_gate_params(gc), 0.0, 0.0, 0.0, 0.0, 0.0)[0] == '\0', "mounts: the join's gate keeps a 6 degree match");
  check(odometry_disagrees(tv, gc.corr.match, 0.0, 0.0, 0.0, 0.0, 0.0)[0] == 'h', "mounts: the within-map gate would refuse it");
  tv.delta = rad(9.5);
  check(odometry_disagrees(tv, join_gate_params(gc), 0.0, 0.0, 0.0, 0.0, 0.0)[0] == 'h', "mounts: the join's gate refuses 9.5 degrees at 2 sd");
  // The place: the join's own floor is 0.4 m, the within-map gate's 0.2 (docs/2026-12-23-place-floor.md).
  tv.delta = 0.0;
  tv.translation = true;
  tv.alpha = 0.0;
  check(odometry_disagrees(tv, join_gate_params(gc), 0.0, 1.0, 0.3, 0.0, 0.0)[0] == '\0', "mounts: the join's gate allows 0.3 m off the claimed direction");
  check(odometry_disagrees(tv, gc.corr.match, 0.0, 1.0, 0.3, 0.0, 0.0)[0] == 'd', "mounts: the within-map gate would refuse it for the place");
  check(odometry_disagrees(tv, join_gate_params(gc), 0.0, 1.0, 0.5, 0.0, 0.0)[0] == 'd', "mounts: the join's gate refuses 0.5 m off");
}

int main() {
  service();
  service_carry();
  mounts();
  split(true);
  split(false);
  wrong_match();
  rival();
  tie();
  drifting();
  too_thin();
  home();
  home_contradicted();
  handover();
  b_home();
  align_strong();
  align_thin();
  align_too_few();
  align_tie();
  align_anchors();
  align_search();
  service_align();
  if (failures != 0) {
    std::fprintf(stderr, "test_map_join: %d failure(s)\n", failures);
    return 1;
  }
  std::puts("test_map_join: all passed");
  return 0;
}
