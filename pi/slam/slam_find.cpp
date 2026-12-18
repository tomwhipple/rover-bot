// slam-find: where on a saved map was a sweep taken (pi/slam/map_find.hpp, rover-bot#45, docs/2026-12-18-find-on-map.md)? Runs on the lab
// server against copies of the rover's maps (make pull-maps) and only reads them: no picture is decoded (the keyframes' saved features).
//
//   slam-find [--conf FILE] (--station ID | --all) [--sweeps N] [--skip-s S] [--set KEY=VALUE]... [--csv FILE] MAP_DIR [FROM_MAP_DIR]
//
// The sweep is station ID of FROM_MAP (default: of MAP itself, and then the stations made within S seconds of it, 120 by default, are left out of the
// map with it); --all tries each station in turn. --sweeps N gives the N - 1 stations before it too, at their saved places from it (the odometry's).
// Each map is read through its own camera mount, as slam-join reads it (ROVER_MOUNT=conf: the settings').
// Exit 0: every sweep was tried (found or not); 1: an error; 2: usage.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "corrector_setup.hpp"
#include "map_find.hpp"
#include "map_join.hpp"
#include "map_service.hpp"
#include "slam_config.hpp"

namespace {

using namespace rover::slam;

void usage(std::FILE* f) {
  std::fputs(
      "usage: slam-find [--conf FILE] (--station ID | --all) [--sweeps N] [--skip-s S] [--set KEY=VALUE]... [--csv FILE] MAP_DIR [FROM_MAP_DIR]\n"
      "  finds on the saved map MAP where station ID of FROM_MAP (default: of MAP) was taken, from its keyframes alone: the verdict, the pose and its sd,\n"
      "  the stations that agree and the runner-up. With one map, the stations made within S seconds of the sweep (default 120) are left out with it.\n"
      "  --sweeps N: with the N - 1 stations before it, at their saved places from it (stations with fewer before them are not tried).\n"
      "  --set: a number of FindConfig (candidates, ratio, min_matches, inlier_rad, slack_head_deg, slack_m, worth_soft, cam_height_m, far_point_m, rival_m,\n"
      "  rival_deg, agree_worth, min_agree, spread_m, min_places, min_score, min_lead). --csv: a line per sweep. The maps are only read.\n",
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

bool set_number(const std::string& kv, FindConfig* c) {
  const std::size_t e = kv.find('=');
  if (e == std::string::npos) return false;
  const std::string k = kv.substr(0, e);
  const double v = std::atof(kv.c_str() + e + 1);
  struct Real {
    const char* name;
    double FindConfig::*field;
  };
  struct Whole {
    const char* name;
    int FindConfig::*field;
  };
  static const Real kReal[] = {{"ratio", &FindConfig::ratio},
                               {"inlier_rad", &FindConfig::inlier_rad},
                               {"slack_head_deg", &FindConfig::slack_head_deg},
                               {"slack_m", &FindConfig::slack_m},
                               {"worth_soft", &FindConfig::worth_soft},
                               {"cam_height_m", &FindConfig::cam_height_m},
                               {"far_point_m", &FindConfig::far_point_m},
                               {"rival_m", &FindConfig::rival_m},
                               {"rival_deg", &FindConfig::rival_deg},
                               {"agree_worth", &FindConfig::agree_worth},
                               {"spread_m", &FindConfig::spread_m},
                               {"min_score", &FindConfig::min_score},
                               {"min_lead", &FindConfig::min_lead}};
  static const Whole kWhole[] = {{"candidates", &FindConfig::candidates}, {"min_matches", &FindConfig::min_matches}, {"min_agree", &FindConfig::min_agree},
                                 {"min_places", &FindConfig::min_places}};
  for (const Real& q : kReal)
    if (k == q.name) {
      c->*(q.field) = v;
      return true;
    }
  for (const Whole& q : kWhole)
    if (k == q.name) {
      c->*(q.field) = static_cast<int>(v);
      return true;
    }
  return false;
}

double deg(double r) { return r * 180.0 / geom::kPi; }

}  // namespace

int main(int argc, char** argv) {
  std::string conf_path, csv, dirs[2];
  std::vector<std::string> sets;
  int nd = 0, station = -1, n_sweeps = 1;
  bool all = false;
  double skip_s = 120;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const bool more = i + 1 < argc;
    if (a == "--help" || a == "-h") {
      usage(stdout);
      return 0;
    } else if (a == "--conf" && more) {
      conf_path = argv[++i];
    } else if (a == "--station" && more) {
      station = std::atoi(argv[++i]);
    } else if (a == "--all") {
      all = true;
    } else if (a == "--sweeps" && more) {
      n_sweeps = std::atoi(argv[++i]);
    } else if (a == "--skip-s" && more) {
      skip_s = std::atof(argv[++i]);
    } else if (a == "--set" && more) {
      sets.push_back(argv[++i]);
    } else if (a == "--csv" && more) {
      csv = argv[++i];
    } else if (!a.empty() && a[0] != '-' && nd < 2) {
      dirs[nd++] = a;
    } else {
      usage(stderr);
      return 2;
    }
  }
  if (nd == 0 || (station >= 0) == all || n_sweeps < 1) {
    usage(stderr);
    return 2;
  }
  if (!conf_path.empty()) setenv("ROVER_CONF", conf_path.c_str(), 1);
  const rover_conf::Conf conf = conf_path.empty() ? rover_conf::defaults() : rover_conf::read("slam-find");
  const CoreConfig core = core_config_from(conf);
  const MapConfig mapc = map_config_from(core);
  const int pan_tau_ms = std::stoi(conf.at("slam_pan_tau_ms"));
  JoinConfig jc;
  corrector_config_from(core, mapc, pan_tau_ms, &jc.corr);
  const char* mount_env = std::getenv("ROVER_MOUNT");
  if (mount_env == nullptr || std::string(mount_env) != "conf") {
    jc.corr_for_mount = corrector_for_mount(conf, jc.corr, pan_tau_ms);
    jc.settings_mount = mount_lines(conf);
  }
  FindConfig cfg;
  cfg.match = jc.corr.match;
  cfg.head_ahead_m = jc.corr.solve.head_ahead_m;
  cfg.cam_height_m = core.camera.mounted ? core.camera.mount.pivot_height_m : core.camera.height_m;
  for (const std::string& s : sets)
    if (!set_number(s, &cfg)) {
      std::fprintf(stderr, "slam-find: --set %s: not a number of FindConfig\n", s.c_str());
      return 2;
    }

  JoinSide M, F;
  const bool own = nd == 1;
  for (int k = 0; k < nd; ++k) {
    std::string root, id, why;
    if (!split_dir(dirs[k], &root, &id)) {
      std::fprintf(stderr, "slam-find: %s is not a map directory (<root>/<map id>)\n", dirs[k].c_str());
      return 2;
    }
    if (!open_join_side(root, id, jc, k == 0 ? &M : &F, &why)) {
      std::fprintf(stderr, "slam-find: %s\n", why.c_str());
      return 1;
    }
  }
  const JoinSide& from = own ? M : F;
  std::FILE* f = nullptr;
  if (!csv.empty()) {
    f = std::fopen(csv.c_str(), "w");
    if (f == nullptr) {
      std::fprintf(stderr, "slam-find: cannot write %s\n", csv.c_str());
      return 1;
    }
    std::fputs("station,found,x,y,heading_rad,sd_m,sd_rad,score,rival_score,rival_x,rival_y,rival_heading_rad,agree,spread_m,screened,matched,ms,witnesses,why\n", f);
  }
  int tried = 0, found = 0;
  bool seen = false;
  for (std::size_t k = 0; k < from.size(); ++k) {
    if (!all && from.recs[k].id != static_cast<std::uint32_t>(station)) continue;
    seen = true;
    const std::size_t first = k + 1 >= static_cast<std::size_t>(n_sweeps) ? k + 1 - static_cast<std::size_t>(n_sweeps) : from.size();
    if (first > k) {
      if (!all) std::printf("station %u has fewer than %d stations before it\n", from.recs[k].id, n_sweeps - 1);
      continue;
    }
    const std::vector<StationRec> sweeps(from.recs.begin() + static_cast<long>(first), from.recs.begin() + static_cast<long>(k) + 1);
    std::vector<char> skip(M.size(), 0);
    int skipped = 0;
    for (std::size_t a = 0; own && a < M.size(); ++a) {
      for (std::size_t q = first; q <= k && !skip[a]; ++q) {
        const double dt = 1e-9 * static_cast<double>(M.map.info.stations[a].stamp_wall_ns - M.map.info.stations[q].stamp_wall_ns);
        skip[a] = a == q || std::fabs(dt) <= skip_s ? 1 : 0;
      }
      skipped += skip[a];
    }
    const auto t0 = std::chrono::steady_clock::now();
    const FindResult r = find_on_map(M.recs, sweeps, cfg, skip);
    const double ms = 1e3 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    ++tried;
    found += r.found ? 1 : 0;
    std::printf("station %u of %s (%d sweeps) on %s (%d stations, %d left out): %s%s\n", from.recs[k].id, from.id.c_str(), n_sweeps, M.id.c_str(),
                static_cast<int>(M.size()) - skipped, skipped, r.found ? "FOUND" : "not found: ", r.why.c_str());
    std::printf("  pose (%.2f, %.2f) m, %.1f deg; sd %.2f m, %.1f deg; score %.1f, %d stations agree, %.2f m apart, at %d places; %.0f ms\n", r.pose.x, r.pose.y,
                deg(r.pose.h), r.sd_m, deg(r.sd_rad), r.score, r.agree, r.spread_m, r.places, ms);
    std::printf("  runner-up (%.2f, %.2f) m, %.1f deg, score %.1f\n  agreeing:", r.rival.x, r.rival.y, deg(r.rival.h), r.rival_score);
    std::string wit;
    for (const FindWitness& w : r.witnesses) {
      char b[96];
      std::snprintf(b, sizeof b, "%u:%.1f:%.0f/%.0f:%.2f", w.id, w.worth, w.inliers, w.matches, w.dist_m);
      wit += (wit.empty() ? "" : " ") + std::string(b);
      if (w.worth >= cfg.agree_worth) std::printf(" %u (%.0f of %.0f matches, %.2f m)", w.id, w.inliers, w.matches, w.dist_m);
    }
    std::printf("\n");
    if (f != nullptr)
      std::fprintf(f, "%u,%d,%.4f,%.4f,%.5f,%.4f,%.5f,%.2f,%.2f,%.4f,%.4f,%.5f,%d,%.3f,%d,%d,%.1f,%s,%s\n", from.recs[k].id, r.found ? 1 : 0, r.pose.x, r.pose.y, r.pose.h, r.sd_m,
                   r.sd_rad, r.score, r.rival_score, r.rival.x, r.rival.y, r.rival.h, r.agree, r.spread_m, r.screened, r.matched, ms, wit.c_str(), r.why.c_str());
  }
  if (f != nullptr) std::fclose(f);
  if (!seen) {
    std::fprintf(stderr, "slam-find: %s has no station %d\n", from.id.c_str(), station);
    return 1;
  }
  if (all) std::printf("%d of %d found\n", found, tried);
  return 0;
}
