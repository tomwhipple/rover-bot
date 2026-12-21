// pi/slam/join_service.hpp: a join of two saved maps asked for over the bus (MapCommand JOIN_MAPS, rover-bot#164), done in the maps'
// directory with map_join.hpp as `make slam-join` does it: A and B are only read, the result is a NEW map (named, so a load can use it),
// or with a dry run nothing is written. Runs on the explore service's worker thread (explore_service.hpp): it reads and writes files and
// touches nothing of the mapper's. Seconds on the lab server, about five times that on the rover's Pi 4.
//
// The new map is built under <maps>/.join-staging/ and renamed into place when it is whole: a join cut short (cancelled at a stop, or the
// process killed) leaves no half map among the saved ones, and what it left in the staging directory is removed before the next join and at
// roverslam's start (remove_join_staging).
#ifndef ROVER_SLAM_JOIN_SERVICE_HPP
#define ROVER_SLAM_JOIN_SERVICE_HPP

#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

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
#include "utf8_cut.hpp"

namespace rover {
namespace slam {

// The directory under the maps' root a join builds its new map in (a dot: never a map id, list_maps passes it by).
constexpr const char* kJoinStaging = ".join-staging";

namespace join_service_detail {
// Removes `path` and all under it, never following a link (a link is removed, not what it names). True when it is gone.
inline bool remove_all(const std::string& path) {
  struct stat st;
  if (::lstat(path.c_str(), &st) != 0) return true;
  if (!S_ISDIR(st.st_mode)) return ::unlink(path.c_str()) == 0;
  if (DIR* d = ::opendir(path.c_str())) {
    while (const dirent* e = ::readdir(d)) {
      const std::string n = e->d_name;
      if (n == "." || n == "..") continue;
      remove_all(path + "/" + n);
    }
    ::closedir(d);
  }
  return ::rmdir(path.c_str()) == 0;
}
}  // namespace join_service_detail

// Removes what a join cut short left in <root>/.join-staging (that directory alone, nothing else under root). True when there is none left.
inline bool remove_join_staging(const std::string& root) {
  if (root.empty()) return false;
  return join_service_detail::remove_all(root + "/" + kJoinStaging);
}

// The id of the saved map called `name` (the newest of that name, as a load takes it), or "".
inline std::string saved_map_id(const std::string& root, const std::string& name) {
  for (const auto& m : named_maps(root))
    if (m.first == name) return m.second;
  return "";
}

// The names of a join checked against the saved maps (quick: reads the names, not the maps): A and B saved, and the joined map's name not one a
// saved map has already (a load by that name would take the newer, and the other would be hidden from the list). False with *why and the
// MapRefusal in *refusal.
inline bool join_names_ok(const std::string& root, const JoinAsk& ask, std::string* why, std::uint32_t* refusal) {
  for (const std::string* n : {&ask.a, &ask.b}) {
    if (saved_map_id(root, *n).empty()) {
      *refusal = map_wire::kRefNoSuchMap;
      *why = "no saved map called '" + utf8_cut(*n, 80) + "'";
      return false;
    }
  }
  if (!ask.live_id.empty() && saved_map_id(root, ask.a) == ask.live_id) {  // (JOIN_AND_CONTINUE: B is the map being built, saved as ask.b)
    *refusal = map_wire::kRefBadName;
    *why = "'" + utf8_cut(ask.a, 80) + "' is the map being built: A must be another saved map";
    return false;
  }
  const std::string name = ask.name.empty() ? join_default_name(ask.a, ask.b) : ask.name;
  if (!saved_map_id(root, name).empty()) {
    *refusal = map_wire::kRefBadName;
    *why = "a saved map is called '" + utf8_cut(name, 80) + "' already: ask for another name";
    return false;
  }
  return true;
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
// cannot be read is a refusal with why. ask.cancel set: ends early, "cancelled", nothing saved.
inline JoinVerdict run_join(const std::string& root, const JoinAsk& ask, const JoinConfig& cfg0, std::int64_t now_wall_ns, Corrector::MatchFn match = nullptr) {
  const auto t0 = std::chrono::steady_clock::now();
  JoinVerdict v;
  v.result_name = ask.name.empty() ? join_default_name(ask.a, ask.b) : ask.name;
  const auto done = [&](std::uint32_t refusal, const std::string& text) {
    v.refusal = refusal;
    v.text = utf8_cut(text, map_wire::kMaxReplyText);
    v.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return v;
  };
  {
    std::string why;
    std::uint32_t refusal = map_wire::kRefNone;
    if (!join_names_ok(root, ask, &why, &refusal)) return done(refusal, why);
  }
  const std::string ida = saved_map_id(root, ask.a), idb = saved_map_id(root, ask.b);
  if (ida == idb) return done(map_wire::kRefBadName, "'" + utf8_cut(ask.a, 80) + "' and '" + utf8_cut(ask.b, 80) + "' are the same saved map (" + ida + ")");
  JoinConfig base = cfg0;
  base.cancel = ask.cancel;
  base.last_from_b = ask.carry;
  if (ask.align) {  // an operator's alignment: the join checks it, and reports what it used (map_join.hpp align_check)
    base.align = v.align = true;
    base.align_t = Pose2{ask.align_x, ask.align_y, geom::wrap(ask.align_h)};
    v.align_x = base.align_t.x;
    v.align_y = base.align_t.y;
    v.align_h = base.align_t.h;
  }
  const auto align_off = [&](double x, double y, double h) {  // B's origin there, from where the operator put it
    if (!v.align) return;
    v.has_align_off = true;
    v.align_off_m = std::hypot(x - v.align_x, y - v.align_y);
    v.align_off_h = geom::wrap(h - v.align_h);
  };
  JoinSide A, B;
  std::string why;
  if (!open_join_side(root, ida, base, &A, &why) || !open_join_side(root, idb, base, &B, &why)) return done(map_wire::kRefNone, "cannot read: " + why);
  if (ask.b_seq != 0 && B.map.info.seq != ask.b_seq)  // (JOIN_AND_CONTINUE: the pose carried is the one of the save that was asked)
    return done(map_wire::kRefNone, "'" + utf8_cut(ask.b, 80) + "' was saved again while the join began (revision " + std::to_string(B.map.info.seq) + ", not " +
                                        std::to_string(ask.b_seq) + "): its pose is not the one asked for; ask again with the rover standing still");
  JoinConfig cfg;  // the matcher through the maps' own mount (map_join.hpp join_config_for)
  if (!join_config_for(A, B, base, &cfg, &why)) return done(map_wire::kRefJoinRefused, why);
  cfg.cancel = ask.cancel;
  const auto cancelled = [&]() { return done(map_wire::kRefNone, "cancelled: roverslam is stopping (nothing saved)"); };
  v.stations_a = A.size();
  v.stations_b = B.size();
  const JoinTransform T = estimate_join(A, B, cfg, std::move(match));
  if (cfg.cancelled()) return cancelled();
  v.matches_used = T.support;
  v.matches_left_out = T.contradicting;
  v.home_used = T.home && (!cfg.pairwise || T.home_in_set || T.support == 0);
  if (T.ok || T.found) {  // (found: the evidence places B, and contradicts the operator's alignment: where it puts B is what the operator needs)
    v.has_transform = true;
    v.t_x = T.t.x;
    v.t_y = T.t.y;
    v.t_heading = T.t.h;
    v.t_sd_m = std::sqrt(std::max(T.cov[0], T.cov[4]));
    v.t_sd_heading = std::sqrt(std::max(T.cov[8], 0.0));
    align_off(T.t.x, T.t.y, T.t.h);
  }
  if (!T.ok) {
    v.home_used = false;
    v.stations_a = v.stations_b = 0;
    return done(map_wire::kRefJoinRefused, T.why);
  }
  std::string stage, out_id;
  if (!ask.dry_run) {
    out_id = join_map_id(root, ida, idb);
    if (out_id.empty()) return done(map_wire::kRefNone, "no free map id for the join of " + ida + " and " + idb);
    stage = root + "/" + kJoinStaging;
    if (!remove_join_staging(root)) return done(map_wire::kRefNone, "cannot clear " + stage + " (left by a join cut short)");
  }
  const JoinResult R = join_maps(A, B, T, cfg, stage, out_id, v.result_name, now_wall_ns);
  v.frame_is_b = R.frame_is_b;
  if (!R.ok) {
    if (!stage.empty()) remove_join_staging(root);
    if (cfg.cancelled()) return cancelled();
    v.stations_a = v.stations_b = 0;
    const bool evidence = R.why.find("evidence") != std::string::npos || R.why.find("gate") != std::string::npos || R.why.find("rejected") != std::string::npos;
    return done(evidence ? map_wire::kRefJoinRefused : map_wire::kRefNone, R.why);
  }
  if (!ask.dry_run) {  // whole: into place (one rename, the same file system), then the staging directory goes
    const std::string from = stage + "/" + out_id, to = root + "/" + out_id;
    if (map_dir_detail::is_dir(to) || std::rename(from.c_str(), to.c_str()) != 0) {
      remove_join_staging(root);
      return done(map_wire::kRefNone, "the joined map could not be moved into place as " + out_id);
    }
    remove_join_staging(root);
  }
  v.joined = true;
  v.align_decided = T.align_decided;  // (only of a join that was made: one refused later, by the solve or the saving, decided nothing)
  v.has_solved_origin = v.stations_a > 0 && v.stations_b > 0;  // (join_maps solved the graph whole, a dry run too, and placed B's first station)
  v.b_origin_x = R.origin_b_x;
  v.b_origin_y = R.origin_b_y;
  v.b_origin_h = R.origin_b_h;
  if (v.has_solved_origin) align_off(R.origin_b_x, R.origin_b_y, R.origin_b_h);
  v.rest_carried = R.rest_carried;
  if (ask.carry && R.has_last && R.last_from_b) {  // the rover's pose at B's save, in the joined frame, and what it is worth
    v.has_carried = true;
    v.carried_x = R.last.x;
    v.carried_y = R.last.y;
    v.carried_h = R.last.h;
    const double own_m = R.has_last_var ? std::sqrt(std::max({R.last_var[0], R.last_var[1], 0.0})) : 0.0;
    const double own_h = R.has_last_var ? std::sqrt(std::max(R.last_var[2], 0.0)) : 0.0;
    v.carried_own = R.has_last_var;
    v.carried_sd_m = std::max(kCarrySdFloorM, std::sqrt(v.t_sd_m * v.t_sd_m + own_m * own_m + std::pow(R.last_lever_m * v.t_sd_heading, 2)));
    v.carried_sd_h = std::max(kCarrySdFloorRad, std::hypot(v.t_sd_heading, own_h));
  }
  if (!ask.dry_run) v.result_id = out_id;
  v.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  const std::string where = ask.dry_run ? std::string(" (dry run: nothing saved)") : " (" + out_id + ")";
  char b[1024];  // (the names cut to fit 400 together; cut again at a character below)
  std::snprintf(b, sizeof b, "%s '%s' + '%s' as '%s'%s: %zu + %zu stations; B in A's frame (%.3f, %.3f) m, %.2f deg; %d matches used, %d left out; home %s; %.1f s",
                ask.dry_run ? "would join" : "joined", utf8_cut(ask.a, 40).c_str(), utf8_cut(ask.b, 40).c_str(), utf8_cut(v.result_name, 64).c_str(), where.c_str(),
                v.stations_a, v.stations_b, v.t_x, v.t_y, v.t_heading * 180.0 / geom::kPi, v.matches_used, v.matches_left_out, v.home_used ? "used" : "not used",
                v.seconds);
  std::string text = b;
  if (v.align) {
    std::snprintf(b, sizeof b, "; the operator's alignment %s, B's origin ended %.2f m and %.1f deg from it", v.align_decided ? "decided" : "agreed", v.align_off_m,
                  v.align_off_h * 180.0 / geom::kPi);
    text += b;
    if (v.align_decided) {  // first in the reply, which is cut at its end: the operator's look is the last guard of such a join
      std::snprintf(b, sizeof b, "look at the walls (the matches alone were refused%s): ",
                    T.places_used > 0 ? ("; " + std::to_string(T.places_used) + " of those used are places the look-up found").c_str() : "");
      text = b + text;
    }
  }
  if (v.has_carried) {
    std::snprintf(b, sizeof b, "; the rover %s (%.2f, %.2f) m, %.0f deg in it, sd %.2f m and %.1f deg", ask.dry_run ? "would be at" : "is at", v.carried_x, v.carried_y,
                  v.carried_h * 180.0 / geom::kPi, v.carried_sd_m, v.carried_sd_h * 180.0 / geom::kPi);
    text += b;
  }
  v.text = utf8_cut(text, map_wire::kMaxReplyText);
  return v;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_JOIN_SERVICE_HPP
