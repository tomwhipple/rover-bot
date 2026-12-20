// slam-join: two saved maps joined into a new one (pi/slam/map_join.hpp, rover-bot#164). Runs on the lab server against copies of the
// rover's maps (make pull-maps); it reads the two maps and writes only the new one. The matcher is roverslam's (the settings of the profile,
// or of --conf FILE, with each map's own camera mount: recording_mount.hpp saved_map_mount; ROVER_MOUNT=conf keeps the settings'), the keyframes'
// features are read from the maps' .rvkf files: no picture is decoded. Two maps of different mounts are matched each through its own, and
// written as one with each station's mount kept (map_dir.hpp StationRow mount_id).
//
//   slam-join [--conf FILE] [--handover] [--handover-unchecked] [--no-home] [--no-matches] [--matches-csv FILE] [--rigid [--max-contradicting N]]
//             [--align X Y DEG [--align-unchecked]]
//             [--drift-deg-leg D] [--drift-m-leg M] [--drift-frac F] [--place-sd M] [--b-from N] [--directions] (--dry-run | --out ROOT [--id ID] [--name NAME]) MAP_A_DIR MAP_B_DIR
//
// Exit 0: joined (or, with --dry-run, would join: solved and measured, nothing written); 3: refused (the reason on stdout, with the numbers); 1: an error; 2: usage.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "corrector_setup.hpp"
#include "join_request.hpp"
#include "map_join.hpp"
#include "map_service.hpp"
#include "slam_config.hpp"

namespace {

using namespace rover::slam;

void usage(std::FILE* f) {
  std::fputs(
      "usage: slam-join [--conf FILE] [--handover] [--handover-unchecked] [--no-home] [--no-matches] [--matches-csv FILE] [--rigid [--max-contradicting N]]\n"
      "                 [--align X Y DEG [--align-unchecked]]\n"
      "                 [--drift-deg-leg D] [--drift-m-leg M] [--drift-frac F] [--place-sd M] [--b-from N] [--directions]\n"
      "                 (--dry-run | --out ROOT [--id ID] [--name NAME]) MAP_A_DIR MAP_B_DIR\n"
      "  joins saved map B into saved map A's frame (B's into A's when only B was begun on the home marker) and writes a NEW map\n"
      "  ROOT/ID (default ID: join-<A>--<B>); A and B are only read. The transform comes from the home marker (both maps begun on it),\n"
      "  --handover (B was begun where A ended: A's last pose, checked by matching A's last station with B's first) and the matcher\n"
      "  on B's stations against A's; a join on evidence that disagrees or is too thin is refused, with the numbers (exit 3).\n"
      "  --align X Y DEG: an operator's alignment, about where B lies in A (B's origin at X, Y m in A's frame, turned DEG), as the transform printed\n"
      "  here; by hand, to decimetres and several degrees. The matches refine it and must agree with it, else the join is refused; it decides only a\n"
      "  tie, or a set too thin alone, and never moves a join the evidence makes without it. With no match it is refused, unless --align-unchecked.\n"
      "  The matches are judged against each other (pairwise, within the drift each map's legs allow between their stations; the home is one more\n"
      "  claim): the largest set that agrees goes into one graph with both maps and is solved; refused when the home is outside that set, a second\n"
      "  set rivals it, over half the matches are outside it, or the matcher's placement gate refuses over half of it against the joined estimate.\n"
      "  --drift-deg-leg D: a map's heading drift a leg (default 0.6); --drift-m-leg M and --drift-frac F: its position drift a leg, M plus F of the\n"
      "  leg's length (default 0.02 and 0.03); --place-sd M: a one-place match's cameras apart, per axis (default 0.15).\n"
      "  --b-from N: match only B's stations from the N-th on (a study: B as if begun elsewhere, with --no-home).\n"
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

const char* kind_of(const JoinMatch& m) { return m.place ? "place" : (m.dir ? "direction" : "heading"); }

}  // namespace

int main(int argc, char** argv) {
  std::string conf_path, out_root, out_id, name, csv;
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
  if (nd != 2 || (!dry && out_root.empty())) {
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
