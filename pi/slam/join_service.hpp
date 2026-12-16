// pi/slam/join_service.hpp: a join of two saved maps asked for over the bus (MapCommand JOIN_MAPS, rover-bot#164), done in the maps'
// directory with map_join.hpp as `make slam-join` does it: A and B are only read, the result is a NEW map (named, so a load can use it),
// or with a dry run nothing is written. Runs on the explore service's worker thread (explore_service.hpp): it reads and writes files and
// touches nothing of the mapper's. Seconds on the lab server, about five times that on the rover's Pi 4.
#ifndef ROVER_SLAM_JOIN_SERVICE_HPP
#define ROVER_SLAM_JOIN_SERVICE_HPP

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>

#include "join_request.hpp"
#include "map_command_wire.hpp"
#include "map_dir.hpp"
#include "map_join.hpp"

namespace rover {
namespace slam {

// The id of the saved map called `name` (the newest of that name, as a load takes it), or "".
inline std::string saved_map_id(const std::string& root, const std::string& name) {
  for (const auto& m : named_maps(root))
    if (m.first == name) return m.second;
  return "";
}

// A fresh map id for the join of the maps `ida` and `idb` under `root`: "join-<A>--<B>" (slam-join's), cut to the id's 64 characters,
// with "-2" to "-99" when that exists already. "" when none is free.
inline std::string join_map_id(const std::string& root, const std::string& ida, const std::string& idb) {
  const std::string base = ("join-" + ida + "--" + idb).substr(0, 60);
  for (int k = 1; k < 100; ++k) {
    const std::string id = k == 1 ? base : base + "-" + std::to_string(k);
    if (valid_map_id(id) && !map_dir_detail::is_dir(root + "/" + id)) return id;
  }
  return "";
}

// The join itself. `now_wall_ns`: the new revision's time. `match`: the matcher (null: the corrector's, as slam-join; a test's stand-in). A map that
// cannot be read is a refusal with why.
inline JoinVerdict run_join(const std::string& root, const JoinAsk& ask, const JoinConfig& cfg0, std::int64_t now_wall_ns, Corrector::MatchFn match = nullptr) {
  const auto t0 = std::chrono::steady_clock::now();
  JoinVerdict v;
  v.result_name = ask.name.empty() ? join_default_name(ask.a, ask.b) : ask.name;
  const auto done = [&](std::uint32_t refusal, const std::string& text) {
    v.refusal = refusal;
    v.text = text;
    v.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return v;
  };
  const std::string ida = saved_map_id(root, ask.a), idb = saved_map_id(root, ask.b);
  if (ida.empty()) return done(map_wire::kRefNoSuchMap, "no saved map called '" + ask.a.substr(0, 80) + "'");
  if (idb.empty()) return done(map_wire::kRefNoSuchMap, "no saved map called '" + ask.b.substr(0, 80) + "'");
  if (ida == idb) return done(map_wire::kRefBadName, "'" + ask.a.substr(0, 80) + "' and '" + ask.b.substr(0, 80) + "' are the same saved map (" + ida + ")");
  JoinSide A, B;
  std::string why;
  if (!open_join_side(root, ida, cfg0, &A, &why) || !open_join_side(root, idb, cfg0, &B, &why)) return done(map_wire::kRefNone, "cannot read: " + why);
  JoinConfig cfg;  // the matcher through the maps' own mount (map_join.hpp join_config_for)
  if (!join_config_for(A, B, cfg0, &cfg, &why)) return done(map_wire::kRefJoinRefused, why);
  v.stations_a = A.size();
  v.stations_b = B.size();
  const JoinTransform T = estimate_join(A, B, cfg, std::move(match));
  v.matches_used = T.support;
  v.matches_left_out = T.contradicting;
  v.home_used = T.home && (!cfg.pairwise || T.home_in_set || T.support == 0);
  if (!T.ok) {
    v.home_used = false;
    v.stations_a = v.stations_b = 0;
    return done(map_wire::kRefJoinRefused, T.why);
  }
  v.has_transform = true;
  v.t_x = T.t.x;
  v.t_y = T.t.y;
  v.t_heading = T.t.h;
  v.t_sd_m = std::sqrt(std::max(T.cov[0], T.cov[4]));
  v.t_sd_heading = std::sqrt(std::max(T.cov[8], 0.0));
  std::string out_root, out_id;
  if (!ask.dry_run) {
    out_id = join_map_id(root, ida, idb);
    if (out_id.empty()) return done(map_wire::kRefNone, "no free map id for the join of " + ida + " and " + idb);
    out_root = root;
  }
  const JoinResult R = join_maps(A, B, T, cfg, out_root, out_id, v.result_name, now_wall_ns);
  v.frame_is_b = R.frame_is_b;
  if (!R.ok) {
    v.stations_a = v.stations_b = 0;
    const bool evidence = R.why.find("evidence") != std::string::npos || R.why.find("gate") != std::string::npos || R.why.find("rejected") != std::string::npos;
    return done(evidence ? map_wire::kRefJoinRefused : map_wire::kRefNone, R.why);
  }
  v.joined = true;
  if (!ask.dry_run) v.result_id = out_id;
  v.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  const std::string where = ask.dry_run ? std::string(" (dry run: nothing saved)") : " (" + out_id + ")";
  char b[map_wire::kMaxReplyText + 1];
  std::snprintf(b, sizeof b, "%s '%.40s' + '%.40s' as '%.64s'%s: %zu + %zu stations; B in A's frame (%.3f, %.3f) m, %.2f deg; %d matches used, %d left out; home %s; %.1f s",
                ask.dry_run ? "would join" : "joined", ask.a.c_str(), ask.b.c_str(), v.result_name.c_str(), where.c_str(), v.stations_a, v.stations_b, v.t_x, v.t_y,
                v.t_heading * 180.0 / geom::kPi, v.matches_used, v.matches_left_out, v.home_used ? "used" : "not used", v.seconds);
  v.text = b;
  return v;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_JOIN_SERVICE_HPP
