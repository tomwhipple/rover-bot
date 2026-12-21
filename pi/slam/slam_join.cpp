// slam-join: two saved maps joined into a new one (pi/slam/map_join.hpp, rover-bot#164). Runs on the lab server against copies of the
// rover's maps (make pull-maps); it reads the two maps and writes only the new one. The matcher is roverslam's (the settings of the profile,
// or of --conf FILE, with each map's own camera mount: recording_mount.hpp saved_map_mount; ROVER_MOUNT=conf keeps the settings'), the keyframes'
// features are read from the maps' .rvkf files: no picture is decoded. Two maps of different mounts are matched each through its own, and
// written as one with each station's mount kept (map_dir.hpp StationRow mount_id).
//
//   slam-join [--conf FILE] [--handover] [--handover-unchecked] [--no-home] [--no-matches] [--matches-csv FILE] [--rigid [--max-contradicting N]]
//             [--align X Y DEG [--align-unchecked] [--align-no-search]] [--pairs-csv FILE] [--align-list FILE]  (the last two: studies, sim/join_guided.py)
//             [--drift-deg-leg D] [--drift-m-leg M] [--drift-frac F] [--place-sd M] [--b-from N] [--directions] (--dry-run | --out ROOT [--id ID] [--name NAME]) MAP_A_DIR MAP_B_DIR
//
// Exit 0: joined (or, with --dry-run, would join: solved and measured, nothing written); 3: refused (the reason on stdout, with the numbers); 1: an error; 2: usage.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "corrector_setup.hpp"
#include "guided_match.hpp"
#include "join_request.hpp"
#include "map_join.hpp"
#include "map_service.hpp"
#include "slam_config.hpp"

namespace {

using namespace rover::slam;

void usage(std::FILE* f) {
  std::fputs(
      "usage: slam-join [--conf FILE] [--handover] [--handover-unchecked] [--no-home] [--no-matches] [--matches-csv FILE] [--rigid [--max-contradicting N]]\n"
      "                 [--align X Y DEG [--align-unchecked] [--align-no-search]]\n"
      "                 [--drift-deg-leg D] [--drift-m-leg M] [--drift-frac F] [--place-sd M] [--b-from N] [--directions] [--pairs-csv FILE] [--align-list FILE]\n"
      "                 (--dry-run | --out ROOT [--id ID] [--name NAME]) MAP_A_DIR MAP_B_DIR\n"
      "  joins saved map B into saved map A's frame (B's into A's when only B was begun on the home marker) and writes a NEW map\n"
      "  ROOT/ID (default ID: join-<A>--<B>); A and B are only read. The transform comes from the home marker (both maps begun on it),\n"
      "  --handover (B was begun where A ended: A's last pose, checked by matching A's last station with B's first) and the matcher\n"
      "  on B's stations against A's; a join on evidence that disagrees or is too thin is refused, with the numbers (exit 3).\n"
      "  --align X Y DEG: an operator's alignment, about where B lies in A (B's origin at X, Y m in A's frame, turned DEG), as the transform printed\n"
      "  here; by hand, to decimetres and several degrees. The matches refine it and must agree with it, else the join is refused; it decides only a\n"
      "  tie, or a set too thin alone, and never moves a join the evidence makes without it. With no match it is refused, unless --align-unchecked.\n"
      "  Where they leave it open, B's stations are looked up one by one on the whole of A (map_find.hpp), and 3 or more places that agree with each\n"
      "  other and with the alignment join the maps too; --align-no-search leaves that out.\n"
      "  The matches are judged against each other (pairwise, within the drift each map's legs allow between their stations; the home is one more\n"
      "  claim): the largest set that agrees goes into one graph with both maps and is solved; refused when the home is outside that set, a second\n"
      "  set rivals it, over half the matches are outside it, or the matcher's placement gate refuses over half of it against the joined estimate.\n"
      "  --drift-deg-leg D: a map's heading drift a leg (default 0.6); --drift-m-leg M and --drift-frac F: its position drift a leg, M plus F of the\n"
      "  leg's length (default 0.02 and 0.03); --place-sd M: a one-place match's cameras apart, per axis (default 0.15).\n"
      "  --b-from N: match only B's stations from the N-th on (a study: B as if begun elsewhere, with --no-home).\n"
      "  --pairs-csv FILE: (a study) what the matcher makes of every pair of stations, tried by the join or not; with --align, of those it puts close\n"
      "  together, also guided by it (guided_match.hpp). Nothing is joined.\n"
      "  --align-list FILE: (a study) a dry run with each alignment of FILE (a line each: X Y DEG), without the look-up and with it, a line of numbers each.\n"
      "  --rigid: one rigid transform for all the matches (PR #215's test);\n"
      "  --max-contradicting N lets N accepted matches disagree with it (default 0: none; for studies of the matcher).\n"
      "  --directions: a match with parallax also says the direction between the cameras (not trusted on real pictures; default: its heading only).\n",
      f);
}

// "<root>/<id>" -> root, id (a trailing '/' allowed).
bool split_dir(std::string p, std::string* root, std::string* id) {
  while (p.size() > 1 && p.back() == '/') p.pop_back();
  const std::size_t s = p.find_last_of('/');
  *root = s == std::string::npos ? "." : (s == 0 ? "/" : p.substr(0, s));
  *id = s == std::string::npos ? p : p.substr(s + 1);
  return valid_map_id(*id);
}

// A whole argument as a number (not finite, or with anything after it: false).
bool number(const char* s, double* out) {
  char* end = nullptr;
  *out = std::strtod(s, &end);
  return end != s && *end == '\0' && std::isfinite(*out);
}

const char* kind_of(const JoinMatch& m) { return m.found ? "found" : m.place ? "place" : (m.dir ? "direction" : "heading"); }

// (a study, --pairs-csv) What the matcher makes of EVERY pair of stations, not only of those the screen gives the join: the screen's score and the
// rank of A's station among B's candidates (the join tries the best max_candidates that reach screen_min), then the match without an estimate, as the
// join makes it. The second motion is the one that makes a pair ambiguous. With --align, only the pairs whose cameras it puts within kNearM, each
// matched again three ways: the alignment as the matcher's estimate (g_*; the placement gate off, so it shows what the estimate does to the geometry
// alone), and guided_match.hpp's turn (t_*) and window (w_*).
bool write_pairs(const JoinSide& A, const JoinSide& B, const JoinConfig& cfg, const std::string& path) {
  std::FILE* f = std::fopen(path.c_str(), "w");
  if (f == nullptr) return false;
  std::fputs("a_station,b_station,screen,rank,tried,raw,twins,unique,leverage,inliers,cells,az_deg,ok,why,kind,delta_deg,sd_delta_deg,alpha_deg,rot_fraction,"
             "second_inliers,second_delta_deg,th_deg,ax,ay,bx,by", f);
  std::fputs(cfg.align ? ",g_ok,g_why,g_kind,g_inliers,g_th_deg,t_ok,t_why,t_kind,t_inliers,t_th_deg,w_ok,w_why,w_kind,w_inliers,w_th_deg\n" : "\n", f);
  constexpr double kNearM = 0.8;  // the cameras of one place (0.35 m), and the alignment's and the maps' own error
  MatchScratch scratch;
  const double hh = cfg.corr.solve.head_ahead_m, d = 180.0 / geom::kPi;
  StationMatchParams guided = cfg.corr.match;
  guided.odo_gate = false;
  const auto kind = [](const geom::TwoView& t) { return t.heading_only || t.rotation_only || !t.translation ? "place" : "heading"; };
  for (std::size_t b = static_cast<std::size_t>(std::max(cfg.b_from, 0)); b < B.size(); ++b) {
    std::vector<int> score(A.size()), order(A.size()), rank(A.size());
    for (std::size_t a = 0; a < A.size(); ++a) {
      score[a] = screen_score(A.recs[a], B.recs[b], cfg.corr.match, &scratch);
      order[a] = static_cast<int>(a);
    }
    std::stable_sort(order.begin(), order.end(), [&](int x, int y) { return score[static_cast<std::size_t>(x)] > score[static_cast<std::size_t>(y)]; });
    for (std::size_t k = 0; k < order.size(); ++k) rank[static_cast<std::size_t>(order[k])] = static_cast<int>(k);
    for (std::size_t a = 0; a < A.size(); ++a) {
      const Pose2 pa = A.pose(a), pb = B.pose(b), put = compose(cfg.align_t, pb);
      double ax = 0, ay = 0, bx = 0, by = 0, px = 0, py = 0;
      join_detail::camera_of(pa, hh, &ax, &ay);
      join_detail::camera_of(pb, hh, &bx, &by);
      join_detail::camera_of(put, hh, &px, &py);
      if (cfg.align && std::hypot(px - ax, py - ay) > kNearM) continue;
      const PairMatch m = match_pair(A.recs[a], B.recs[b], cfg.corr.match, &scratch, false, 0, 0, 0);
      const bool tried = score[a] >= cfg.corr.match.screen_min && rank[a] < cfg.corr.match.max_candidates;
      std::fprintf(f, "%u,%u,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.1f,%d,%s,%s,%.3f,%.3f,%.3f,%.3f,%d,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f", A.recs[a].id, B.recs[b].id, score[a], rank[a],
                   tried ? 1 : 0, m.raw_matches, m.twin_dropped, m.unique_matches, m.tv.n_leverage, m.tv.n_inliers, m.inlier_cells, m.tv.az_span_deg, m.ok ? 1 : 0, m.why,
                   kind(m.tv), m.tv.delta * d, m.tv.sd_delta * d, m.tv.alpha * d, m.tv.rot_fraction, m.tv.second_inliers, m.tv.second_delta * d,
                   geom::wrap(pa.h + m.tv.delta - pb.h) * d, ax, ay, bx, by);
      if (cfg.align) {
        const Pose2 rel = between(pa, put);
        const PairMatch g[3] = {match_pair(A.recs[a], B.recs[b], guided, &scratch, true, rel.h, rel.x, rel.y),
                                match_turned(A.recs[a], B.recs[b], cfg.corr.match, GuideParams(), &scratch, rel.h, false),
                                match_turned(A.recs[a], B.recs[b], cfg.corr.match, GuideParams(), &scratch, rel.h, true)};
        for (const PairMatch& q : g)
          std::fprintf(f, ",%d,%s,%s,%d,%.3f", q.ok ? 1 : 0, q.why, kind(q.tv), q.tv.n_inliers, geom::wrap(pa.h + q.tv.delta - pb.h) * d);
      }
      std::fputc('\n', f);
    }
  }
  return std::fclose(f) == 0;
}

// (a study, --align-list) The join as a dry run with each alignment of FILE (a line each: X Y DEG), without the look-up of B's stations on A and with
// it: one line of numbers each. Every pair is matched and every station looked up once for all of them.
bool try_aligns(const JoinSide& A, const JoinSide& B, JoinConfig cfg, const std::string& path) {
  std::FILE* f = std::fopen(path.c_str(), "r");
  if (f == nullptr) return false;
  MatchScratch scratch;
  std::map<std::pair<std::uint32_t, std::uint32_t>, PairMatch> pairs;
  std::map<std::uint32_t, FindResult> places;
  const StationMatchParams mp = cfg.corr.match;
  const Corrector::MatchFn match = [&](const StationRec& a, const StationRec& b, bool, double, double, double) {
    const std::pair<std::uint32_t, std::uint32_t> key(a.id, b.id);
    auto it = pairs.find(key);
    if (it == pairs.end()) it = pairs.emplace(key, match_pair(a, b, mp, &scratch, false, 0, 0, 0)).first;
    return it->second;
  };
  const FindConfig fc = join_detail::search_config(cfg);
  cfg.finder = [&](const std::vector<StationRec>& on, const StationRec& b) {
    auto it = places.find(b.id);
    if (it == places.end()) it = places.emplace(b.id, find_on_map(on, {b}, fc)).first;
    return it->second;
  };
  double x = 0, y = 0, h = 0;
  for (int k = 0; std::fscanf(f, "%lf %lf %lf", &x, &y, &h) == 3; ++k)
    for (int search = 0; search < 2; ++search) {
      cfg.align = true;
      cfg.align_t = Pose2{x, y, geom::wrap(h * geom::kPi / 180.0)};
      cfg.align_search = search == 1;
      const JoinTransform T = estimate_join(A, B, cfg, match);
      const JoinResult R = join_maps(A, B, T, cfg, std::string(), "study", "", 0);
      std::printf("try %d %d %d %.4f %.4f %.3f %d %d %d %.4f %.4f %.3f %.4f %.4f %s\n", k, search, R.ok ? 1 : 0, R.origin_b_x, R.origin_b_y, R.origin_b_h * 180.0 / geom::kPi,
                  T.align_decided ? 1 : 0, T.places_used, T.support, T.t.x, T.t.y, T.t.h * 180.0 / geom::kPi, T.align_px, T.align_py, R.ok ? "-" : R.why.c_str());
    }
  std::fclose(f);
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  std::string conf_path, out_root, out_id, name, csv, pairs_csv, align_list;
  bool dry = false;
  JoinConfig cfg;
  std::string dirs[2];
  int nd = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const bool more = i + 1 < argc;
    if (a == "--help" || a == "-h") {
      usage(stdout);
      return 0;
    } else if (a == "--conf" && more) {
      conf_path = argv[++i];
    } else if (a == "--out" && more) {
      out_root = argv[++i];
    } else if (a == "--id" && more) {
      out_id = argv[++i];
    } else if (a == "--name" && more) {
      name = argv[++i];
    } else if (a == "--matches-csv" && more) {
      csv = argv[++i];
    } else if (a == "--pairs-csv" && more) {
      pairs_csv = argv[++i];
    } else if (a == "--align-list" && more) {
      align_list = argv[++i];
    } else if (a == "--max-contradicting" && more) {
      cfg.max_contradicting = std::atoi(argv[++i]);
    } else if (a == "--rigid") {
      cfg.pairwise = false;
    } else if (a == "--place-sd" && more) {
      cfg.place_sd_m = std::atof(argv[++i]);
    } else if (a == "--drift-deg-leg" && more) {
      cfg.drift_rad_leg = std::atof(argv[++i]) * geom::kPi / 180.0;
    } else if (a == "--drift-m-leg" && more) {
      cfg.drift_floor_m = std::atof(argv[++i]);
    } else if (a == "--drift-frac" && more) {
      cfg.drift_m_per_m = std::atof(argv[++i]);
    } else if (a == "--b-from" && more) {
      cfg.b_from = std::atoi(argv[++i]);
    } else if (a == "--directions") {
      cfg.use_directions = true;
    } else if (a == "--dry-run") {
      dry = true;
    } else if (a == "--handover") {
      cfg.handover = true;
    } else if (a == "--handover-unchecked") {
      cfg.handover = cfg.handover_unchecked_ok = true;
    } else if (a == "--align" && i + 3 < argc) {
      double v[3] = {0, 0, 0};
      for (double& x : v)
        if (!number(argv[++i], &x)) {
          std::fprintf(stderr, "slam-join: --align: '%s' is not a number (X Y in metres, then degrees)\n", argv[i]);
          return 2;
        }
      const double h = v[2] * geom::kPi / 180.0;
      if (const char* bad = align_problem(v[0], v[1], h)) {
        std::fprintf(stderr, "slam-join: --align: %s\n", bad);
        return 2;
      }
      cfg.align = true;
      cfg.align_t = Pose2{v[0], v[1], geom::wrap(h)};
    } else if (a == "--align-no-search") {
      cfg.align_search = false;
    } else if (a == "--align-unchecked") {
      cfg.align_unchecked_ok = true;
    } else if (a == "--no-home") {
      cfg.use_home = false;
    } else if (a == "--no-matches") {
      cfg.use_matches = false;
    } else if (!a.empty() && a[0] != '-' && nd < 2) {
      dirs[nd++] = a;
    } else {
      usage(stderr);
      return 2;
    }
  }
  if (nd != 2 || (!dry && out_root.empty() && pairs_csv.empty() && align_list.empty())) {
    usage(stderr);
    return 2;
  }
  if (!conf_path.empty()) setenv("ROVER_CONF", conf_path.c_str(), 1);
  const rover_conf::Conf conf = conf_path.empty() ? rover_conf::defaults() : rover_conf::read("slam-join");
  const CoreConfig core = core_config_from(conf);
  const MapConfig mapc = map_config_from(core);
  const int pan_tau_ms = std::stoi(conf.at("slam_pan_tau_ms"));
  corrector_config_from(core, mapc, pan_tau_ms, &cfg.corr);
  cfg.clamp_lo = mapc.clamp_lo;
  cfg.clamp_hi = mapc.clamp_hi;
  // Each map is matched through the mount it was made with (recording_mount.hpp saved_map_mount), as the replay tools read a recording with its
  // own; ROVER_MOUNT=conf keeps the settings' for any map (to try a map on another mount on purpose).
  const char* mount_env = std::getenv("ROVER_MOUNT");
  if (mount_env == nullptr || std::string(mount_env) != "conf") {
    cfg.corr_for_mount = corrector_for_mount(conf, cfg.corr, pan_tau_ms);
    cfg.settings_mount = mount_lines(conf);
  }

  std::string root[2], id[2];
  for (int k = 0; k < 2; ++k)
    if (!split_dir(dirs[k], &root[k], &id[k])) {
      std::fprintf(stderr, "slam-join: %s is not a map directory (<root>/<map id>)\n", dirs[k].c_str());
      return 2;
    }
  if (out_id.empty()) out_id = "join-" + id[0] + "--" + id[1];
  JoinSide A, B;
  std::string why;
  if (!open_join_side(root[0], id[0], cfg, &A, &why) || !open_join_side(root[1], id[1], cfg, &B, &why)) {
    std::fprintf(stderr, "slam-join: %s\n", why.c_str());
    return 1;
  }
  const auto describe = [](const char* tag, const JoinSide& s) {
    std::size_t kf = 0;
    for (const StationRec& r : s.recs) kf += r.kf.size();
    std::size_t other = 0;  // stations taken with another mount than the map's own (map_dir.hpp StationRow mount_id)
    for (const StationRow& r : s.map.info.stations) other += r.mount_id != 0 ? 1 : 0;
    std::printf("%s %s: revision %llu, %zu stations, %zu keyframes, %u tiles, %s%s; mount: %s", tag, s.id.c_str(), static_cast<unsigned long long>(s.map.info.seq), s.size(),
                kf, static_cast<unsigned>(s.map.info.tile_count), s.home() ? "begun on the home marker" : "no home",
                s.map.revisions_refused > 0 ? " (newer revisions refused)" : "", s.mount_source.empty() ? "the settings' (ROVER_MOUNT=conf)" : s.mount_source.c_str());
    if (other > 0) std::printf(" (%zu stations of %zu other mounts)", other, s.map.info.other_mounts.size());
    if (s.hinted > 0) std::printf(" (%zu stations after the head change taken as of the settings' head)", s.hinted);
    std::printf("\n");
    if (!s.map.info.mount_note.empty()) std::printf("  warning: its camera mounts: %s\n", s.map.info.mount_note.c_str());
  };
  describe("A", A);
  describe("B", B);
  {
    JoinConfig own;
    if (!join_config_for(A, B, cfg, &own, &why)) {
      std::printf("REFUSED: %s\n", why.c_str());
      return 3;
    }
    cfg = own;
  }
  if (!align_list.empty()) {
    if (try_aligns(A, B, cfg, align_list)) return 0;
    std::fprintf(stderr, "slam-join: cannot read %s\n", align_list.c_str());
    return 1;
  }
  if (!pairs_csv.empty()) {
    if (write_pairs(A, B, cfg, pairs_csv)) return 0;
    std::fprintf(stderr, "slam-join: cannot write %s\n", pairs_csv.c_str());
    return 1;
  }
  const auto t0 = std::chrono::steady_clock::now();
  const JoinTransform T = estimate_join(A, B, cfg);
  const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  for (const JoinSource& s : T.sources) std::printf("  %-9s %s%s\n", s.kind.c_str(), s.usable || s.kind == "operator" ? "" : "(not used) ", s.note.c_str());
  std::printf("  matching: %d pairs screened, %d matched, %.1f s\n", T.screened, T.tried, secs);
  if (!csv.empty()) {
    std::FILE* f = std::fopen(csv.c_str(), "w");
    if (f == nullptr) {
      std::fprintf(stderr, "slam-join: cannot write %s\n", csv.c_str());
      return 1;
    }
    std::fputs("a_station,b_station,kind,delta_deg,sd_delta_deg,alpha_deg,sd_alpha_deg,inliers,agrees,head_dev_deg,place_dev_m,dir_dev_deg,th_deg,ax,ay,bx,by\n", f);
    for (const JoinMatch& m : T.matches)
      std::fprintf(f, "%u,%u,%s,%.3f,%.3f,%.3f,%.3f,%d,%d,%.3f,%.4f,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f\n", m.a_id, m.b_id, kind_of(m), m.delta * 180 / geom::kPi, m.sd_delta * 180 / geom::kPi,
                   m.alpha * 180 / geom::kPi, m.sd_alpha * 180 / geom::kPi, m.inliers, m.agrees ? 1 : 0, m.head_dev_deg, m.place_dev_m, m.dir_dev_deg, m.th * 180 / geom::kPi, m.ax, m.ay, m.bx, m.by);
    std::fclose(f);
  }
  if (!T.ok) {
    std::printf("REFUSED: %s\n", T.why.c_str());
    return 3;
  }
  std::printf("transform B -> A: (%.3f, %.3f) m, %.2f deg; sd %.3f m, %.2f deg\n", T.t.x, T.t.y, T.t.h * 180 / geom::kPi, std::sqrt(std::max(T.cov[0], T.cov[4])),
              std::sqrt(T.cov[8]) * 180 / geom::kPi);
  const std::int64_t now =
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
  const JoinResult R = join_maps(A, B, T, cfg, dry ? std::string() : out_root, out_id, name, now);  // (a dry run: solved and measured, not written)
  if (!R.ok) {
    std::printf("REFUSED: %s\n", R.why.c_str());
    return 3;
  }
  if (dry)
    std::printf("would join (dry run, nothing written): %zu + %zu stations, %zu tiles; %s\n", R.stations_a, R.stations_b, R.tiles,
                R.home ? (R.frame_is_b ? "home: B's origin (the map is in B's frame)" : "home: A's origin") : "no home");
  else
    std::printf("joined: %s/%s: %zu + %zu stations, %zu keyframes, %zu tiles (surface %zu, stuck %zu), %zu off-limits; %s\n", out_root.c_str(), out_id.c_str(), R.stations_a,
                R.stations_b, R.keyframes, R.tiles, R.surface_tiles, R.stuck_tiles, R.off_limits,
                R.home ? (R.frame_is_b ? "home: B's origin (the map is in B's frame)" : "home: A's origin") : "no home");
  std::printf("graph: %d inter-map edges (%d rejected), %d iterations, cost %.1f -> %.1f; the solve moved A's stations up to %.3f m, B's up to %.3f m from T o saved;"
              " %llu cells seen in both\n",
              R.inter_edges, R.inter_rejected, R.iterations, R.cost_before, R.cost_after, R.max_move_a_m, R.max_move_b_m,
              static_cast<unsigned long long>(R.cells_both));
  const double occ = static_cast<double>(R.occ_agree + R.occ_conflict);
  if (R.gate_checked > 0)
    std::printf("the matcher's placement gate against the first solve: %d of %d inter-map matches refused (left out of the second solve); the direction"
                " (not used) of %d more misses the estimate's place by over 0.4 m\n",
                R.gate_refused, R.gate_checked, R.gate_direction_only);
  std::printf("B's origin in A's origin's frame after the join: (%.3f, %.3f) m, %.2f deg (%.3f m from A's)", R.origin_b_x, R.origin_b_y, R.origin_b_h * 180 / geom::kPi,
              std::hypot(R.origin_b_x, R.origin_b_y));
  if (T.home) std::printf("; the home edge's chi-square %.1f", R.home_chi2);
  std::printf("\n");
  if (R.has_last)  // (the newer map's last pose and rest record, carried: docs/2026-12-21-continue-from-join.md)
    std::printf("last pose (%s's, carried): (%.3f, %.3f) m, %.1f deg; rest record: %s\n", R.last_from_b ? "B" : "A", R.last.x, R.last.y, R.last.h * 180 / geom::kPi,
                R.rest_carried ? "carried" : dry ? (R.has_last_var ? "would be carried" : ("none: " + R.rest_why).c_str()) : ("none: " + R.rest_why).c_str());
  if (T.align)
    std::printf("the operator's alignment %s: B's origin ended %.3f m and %.2f deg from it; where the maps overlap %.3f m and %.2f deg (chi-square %.1f)\n",
                T.align_unchecked ? "placed B, NOT checked" : T.align_decided ? "decided" : "agreed",
                std::hypot(R.origin_b_x - cfg.align_t.x, R.origin_b_y - cfg.align_t.y), geom::wrap(R.origin_b_h - cfg.align_t.h) * 180 / geom::kPi, R.align_dev_m,
                R.align_dev_rad * 180 / geom::kPi, R.align_chi2);
  std::printf("walls (cells of log-odds 8 or more): A %llu, B %llu; of B's, within 7.5 cm of one of A's: %.1f %%, within 10 cm: %.1f %% (B pasted by T alone: %.1f %%, %.1f %%;"
              " the joined B shifted 0.25 m: %.1f %% within 10 cm)\n",
              static_cast<unsigned long long>(R.walls_a), static_cast<unsigned long long>(R.walls_b), 100 * R.wall_near_075, 100 * R.wall_near_10, 100 * R.pasted_near_075,
              100 * R.pasted_near_10, 100 * R.shifted_near_10);
  std::printf("overlap: of the cells one map has occupied and the other has seen, %llu occupied in both, %llu free in the other (%.1f %% conflict)\n",
              static_cast<unsigned long long>(R.occ_agree), static_cast<unsigned long long>(R.occ_conflict), occ > 0 ? 100.0 * static_cast<double>(R.occ_conflict) / occ : 0.0);
  return 0;
}
