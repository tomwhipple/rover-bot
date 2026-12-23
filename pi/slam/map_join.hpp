// pi/slam/map_join.hpp: joining two saved maps into one (rover-bot#164, docs/slam.md "Joining two maps"). Offline: the lab server's
// slam-join (slam_join.cpp) reads two map directories (map_dir.hpp) and writes a third; the two it read are never written. Host code: it
// allocates and does I/O, and never runs on rs-core.
//
// 1. THE TRANSFORM (estimate_join). T takes map B's frame to map A's (A's pose = T o B's pose), from the evidence there is, each piece with
//    its own uncertainty:
//      home       both maps were begun on the home marker (manifest "home 1"): both origins are the triangle, T is the identity, as good as
//                 two hand placements (home_sd_m, home_sd_rad each);
//      hand-over  the operator's word that B was begun where A ended (the restart case): T is A's saved last pose (B's frame starts at the
//                 identity), checked by matching A's last station against B's first; a check that disagrees refuses the join, one that
//                 finds no match leaves the hand-over unused unless handover_unchecked_ok;
//      matches    the corrector's matcher (Corrector::MatchFn: station_match.hpp match_pair by default) on B's stations against the A stations
//                 that look alike (screen_score, the best max_candidates); every accepted match says what T's heading is (its delta), and a
//                 heading-only (or rotation-only) match that the two cameras stood at one place (within place_sd_m); a match with parallax
//                 says the direction from one camera to the other (a line) only with use_directions (not trusted on real pictures).
//    PAIRWISE (the default): the matches are judged against each other within the drift each map's legs allow between their stations (a
//    map's saved poses are its odometry's: one rigid T for a whole map does not exist), the home as one more claim; the largest set that
//    agrees is the evidence (JoinConfig pairwise). The anchors (home, hand-over) place B; the set's rigid fit only when there is none.
//    Refused, with the numbers: the home outside the set, a rival set, over max_outlier_share outside it, and (join_maps) the matcher's
//    placement gate against the first solve or the solved home edge.
//    RIGID (pairwise false, PR #215): every single place match and every pair of matches is a hypothesis, the one most matches agree with wins,
//    refitted on them; the others CONTRADICT it. Refused: any accepted match that contradicts the transform chosen (more than max_contradicting).
//    Both: a source that contradicts another (their T's further apart than agree_chi2 allows), matches that agree but are too few (min_support,
//    from min_support_stations stations of B) or leave the place unfixed, a transform whose sd is over max_sd_m / max_sd_rad, no evidence at all.
//    AN OPERATOR'S ALIGNMENT (JoinConfig align; source "operator"): the operator's word for T, by hand to decimetres and several degrees. It is
//    judged last, against what the evidence above says without it (align_check), and never has a weight in T or in the graph: the matches carry
//    the precision. So a join the evidence makes alone is either the same join with it or refused, never another one:
//      the evidence places B alone   the alignment only agrees or refuses the join (B's place where the maps overlap, agree_chi2);
//      the matches tie, no anchor    it chooses the set it agrees with, when the other contradicts it;
//      the matches are too thin      align_min_support that agree are enough, one of them one place (a heading alone says nothing of the place);
//      any other refusal             stands (a strong rival, the home outside the set, over half outside);
//      no match                      refused, unless align_unchecked_ok;
//      still open after that         (too thin, or a tie it allows both ways of) each station of B is looked up on the whole of A by the finder, which
//                                    is told nothing of the alignment; search_min_stations places that agree with each other and with it are
//                                    enough (search_check, docs/2026-12-20-join-guided.md).
//    After the solve B must still lie where the operator put it, within the same limit (join_maps).
//
// 2. THE JOIN (join_maps). One graph: A's stations, B's (started at T o their pose), each map's own legs (as the keeper restores them: the
//    saved poses; the saved legs' covariances, pairwise at least the drift model, so the solve bends each map as its legs allow) and its own kept match edges, and the INTER-MAP edges: the home's (A's first station to B's
//    first, a full relative pose), the hand-over's (A's last to B's first) and every agreeing match (a match edge as the corrector makes it:
//    heading, "near" for a place match, the direction with use_directions). Solved once (pose_graph.hpp: robust, A's first station held).
//    THE GRID IS RE-DRAWN, NOT PASTED: every cell of each map moves with the stations it was drawn from. A cell of the joined map takes, from
//    each source map, the cell its nearest warp_nearest stations (by their joined place) map it back to: each station's correction
//    D = joined o saved^-1, blended by 1 / (d^2 + warp_soft_m^2). So a map that the graph bends is bent cell by cell, not moved as one rigid
//    piece (3 degrees across a room is 15 cm at 3 m). The two maps' log-odds then add, clamped as the mapper clamps ([-50, 100]). The stations'
//    sonar sweeps are not drawn again: the saved cells already hold them, and the camera's cells (most of a map with no range sensor) are kept
//    nowhere else. The surface layer is the mean where both have it, the stuck layer the larger mark; off-limits rectangles move with the
//    station nearest them (their bounding box, so a turned rectangle grows); one home: A's origin when A has home, else B's when B has (the
//    joined map is then written in B's frame), else none. Station and keyframe objects are written again in the joined map's frame (B's ids
//    after A's), the JPEGs copied byte for byte. The joined map is a NEW map (its own id, revision 1, not clean, no boot id): a start never
//    takes its pose as verified by itself. Its last pose and rest record are those of the map saved later (B's with last_from_b, "continue from
//    here"), carried by that map's nearest station, so a load's view check compares the rover with that map's last frame
//    (docs/2026-12-21-continue-from-join.md).
#ifndef ROVER_SLAM_MAP_JOIN_HPP
#define ROVER_SLAM_MAP_JOIN_HPP

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "corrector.hpp"
#include "map_dir.hpp"
#include "map_find.hpp"
#include "off_limits.hpp"
#include "recording_mount.hpp"
#include "rest_check.hpp"
#include "station_mount.hpp"

namespace rover {
namespace slam {

struct JoinConfig {  // NOLINT(clang-analyzer-optin.performance.Padding): one per join, its fields grouped by what they are for
  CorrectorConfig corr;  // the matcher's settings (corrector_setup.hpp), the solve's, sigma_inflate and min_baseline_m
  bool use_home = true;
  // Each map's origin on the triangle: as well as the corrector believes a home sighting at best (CorrectorConfig anchor_min_sd_m, anchor_min_sd_rad).
  double home_sd_m = 0.05, home_sd_rad = 0.035;
  bool handover = false;                          // the operator's word: B was begun where A ended
  bool handover_unchecked_ok = false;             // ... used even when A's last station and B's first do not match
  double handover_sd_m = 0.05, handover_sd_rad = 0.035;
  // The operator's alignment (the comment at the top): A's pose = align_t o B's pose, as T. Its sd is a hand placement's of one drawn map over
  // another, per axis where the two overlap and in heading: alone, 0.94 m or 19 degrees pass agree_chi2.
  bool align = false;
  Pose2 align_t;
  double align_sd_m = 0.25, align_sd_rad = 0.0873;
  int align_min_support = 2;        // the matches that must agree with it when the evidence is too thin alone, at least one of them one place
  bool align_unchecked_ok = false;  // ... used even when no match checks it (slam-join --align-unchecked; never over the bus)
  // When the matches and the alignment together are still too thin, or leave a tie: each of B's stations is looked up on the whole of A (map_find.hpp,
  // which is told nothing of the alignment), and the places found that agree with each other and with the alignment may join the maps (search_check).
  // The numbers: docs/2026-12-20-join-guided.md (set on the 12 twin pairs of section 2 there, then held out on 45 others).
  bool align_search = true;
  double search_min_score = 40.0, search_min_lead = 5.0;  // a place counts from this score, and this far over the runner-up's (map_find.hpp's units)
  double search_spread_m = 0.3;                           // two of the places that agree are at least this far apart
  double search_agree_m = 0.45, search_agree_rad = 0.21;  // two places agree when B, laid by one, has the other's station this near
  double search_sd_rad = 0.0524;                          // a found heading's sd (3 degrees; its place's is place_sd_m)
  FindConfig find;                                        // the finder's own (the matcher's settings, the head and the lens's height from corr)
  std::function<FindResult(const std::vector<StationRec>&, const StationRec&)> finder;  // null: find_on_map (the tests give their own)
  int search_min_stations = 3;                            // the places that must agree, each of another station of B
  bool use_matches = true;
  // A match with parallax claims a direction from one camera to the other; on real pictures that direction is not trusted (corrector.hpp FixGateConfig:
  // "a match with parallax carries a direction, no place"; 18 of 34 real direction claims between two lab maps of 2026-12-10 were 25 to 172 degrees
  // off the transform the rest agreed on, docs/2026-12-14-join-maps.md). false: such a match says T's heading only.
  bool use_directions = false;
  double place_sd_m = 0.15;   // a heading-only match: the cameras within this per axis (corrector.hpp FixGateConfig near_sd_m)
  int min_support = 3;        // agreeing matches the transform needs
  int min_support_stations = 2;  // ... from this many stations of B
  int max_contradicting = 0;  // (rigid) accepted matches that disagree with the transform: more refuses the join
  // PAIRWISE (the default; false: the one rigid transform of PR #215, kept for comparison). Matches are judged against each other, each pair
  // within the drift each map's own legs allow between their stations (drift_*), not against one transform for a whole map; the home is one
  // more such statement (A's origin and B's at one place, one heading). The largest set that agrees pairwise is kept, the rest are outliers.
  // Refused: the home outside that set, a rival set (one that agrees within itself and holds a claim outside the first) with claims of its
  // own at least max(min_support, ambiguous_share x the first set's claims the rival has not), or with no anchor (home, hand-over) at least as many as
  // those: ambiguous; outliers over max_outlier_share of the accepted, and after the solve, the matcher's own
  // placement gate (#45, station_match.hpp odometry_disagrees, at its floors) against the joined estimate.
  bool pairwise = true;
  // A map's own drift a leg (its saved poses are the odometry's): position sd drift_floor_m + drift_m_per_m of the leg's length, heading
  // drift_rad_leg + drift_rad_per_rad of its turn. The real lab maps of 12-09 to 12-11: two matches' headings of T differ by a median 3.1 deg at
  // 2 legs apart and 5.8 deg at over 30 (docs/2026-12-14-join-maps.md section 6), so the corrector's own leg model (0.05 rad a leg, 10 % of the
  // turn: for the twin's filter) is far too loose for the real rover's heading.
  double drift_floor_m = 0.02, drift_m_per_m = 0.03, drift_rad_leg = 0.0105, drift_rad_per_rad = 0.0;
  double max_outlier_share = 0.5;
  double ambiguous_share = 0.5;
  long clique_budget = 2000000;  // the largest-set search's steps (it reports when it stopped short)
  double gate_k = 3.0;        // a match agrees in heading and direction within this many sd
  // The matcher's placement gate against the joined estimate (join_maps, after the first solve): its heading test is the first form of #45's
  // (station_match.hpp odometry_disagrees: the larger of the floor and k sd of the match), not the within-map one the corrector's settings carry
  // (4.5 degrees, 2 sd and the filter's leg sd x 2.5: docs/2026-12-15-remaining-accepts.md). Across two maps there is no filter's leg, and the joined
  // estimate's heading between the two stations carries both maps' drift: on the real lab pairs the set's matches lie a median 2.0, p90 5.1 and up
  // to 10.9 degrees from it (231 matches of 6 joined pairs), on the twin the right ones up to 10.4 to 13.2 degrees from the truth and the wrong ones
  // left out all over 8.5 (docs/2026-12-14-join-maps.md section 8).
  double gate_head_floor_deg = 8.0, gate_head_k = 3.0;
  double gate_place_floor_m = 0.4;  // ... and of its place test (the joined estimate is not as good as a run's own)
  // The matcher looks through the mount each map was made with (recording_mount.hpp saved_map_mount): the keyframes' features are pixels, made
  // rays through the mount, and the sweep's head offset is the mount's (rover-bot#164: the old mast's maps read through the new head's settings
  // lost up to 37 % of their accepted matches). corr_for_mount gives the settings for a mount; settings_mount is the settings' own (a map saved
  // with none after the head change). Null: corr for any map (the tests' maps say no mount).
  std::function<CorrectorConfig(const MountLines&)> corr_for_mount;
  MountLines settings_mount;
  double place_chi2 = 11.8;   // ... and in place within this chi-square (2 dof, 99.7 %)
  double agree_chi2 = 14.2;   // two sources of T agree within this chi-square (3 dof, 99.7 %)
  double max_sd_m = 0.30, max_sd_rad = 0.10;  // a transform less certain than this is too thin
  int clamp_lo = -50, clamp_hi = 100;          // the mapper's clamp (mapper.hpp MapConfig)
  // The walls' agreement after a join (JoinResult walls_*): cells of log-odds at least this (the planner's occupied_min; the real camera-only
  // maps of 12-09 to 12-11 have no cell over 30, test_map_join's wall count).
  int wall_min = 8;
  int b_from = 0;  // (a study) only B's stations from this index on are matched: B as if begun later, its first views and the place it began left out
  double warp_soft_m = 0.5;
  int warp_nearest = 3;
  std::size_t max_tiles = 1024;                // per layer of a map read
  // The joined map's last pose and rest record are B's, not the newer map's (JOIN_AND_CONTINUE: B is the map the rover is on, saved just before;
  // docs/2026-12-21-continue-from-join.md).
  bool last_from_b = false;
  // Set by another thread to cut a join short (roverslam stopping, rover-bot#164: a join takes up to a minute and more on the Pi, systemd
  // gives a stop 30 s): the matching, the grid's re-drawing and the copying look at it and end with why "cancelled". Null: never.
  const std::atomic<bool>* cancel = nullptr;
  bool cancelled() const { return cancel != nullptr && cancel->load(std::memory_order_relaxed); }
};

// One saved map as the join reads it: the newest revision that checks out, and each station as the matcher sees it.
struct JoinSide {
  std::string root, id;
  LoadedMap map;
  MountLines mount;          // the mount its keyframes were taken with (JoinConfig corr_for_mount; empty when that is null)
  std::string mount_source;  // recording_mount.hpp saved_map_mount: own, old mast, or the settings'
  std::vector<StationRec> recs;  // manifest order; pose the map frame's (as saved)
  // Each station's mount (manifest order; map_dir.hpp StationRow mount_id): the map's (`mount`) or another it keeps. Without corr_for_mount the
  // manifest's lines as they are (empty: none said). A joined map keeps it with each station.
  std::vector<MountLines> rec_mount;
  int mounts_seen = 0;             // the distinct cameras its stations are matched through
  std::size_t hinted = 0;          // stations the new-head hint gave the settings' head (station_mount.hpp)
  std::size_t unknown_mount = 0;   // stations of no known mount (map_dir.hpp kMountUnknown): kept, never matched
  bool home() const { return map.info.has_home && map.info.home_marker; }
  std::size_t size() const { return map.info.stations.size(); }
  Pose2 pose(std::size_t k) const {
    const StationRow& r = map.info.stations[k];
    return {r.x, r.y, r.heading};
  }
};

// Reads a map and its stations' keyframe features (as LiveCorrector::restore does). False with why.
inline bool open_join_side(const std::string& root, const std::string& id, const JoinConfig& cfg, JoinSide* out, std::string* why) {
  out->root = root;
  out->id = id;
  if (!load_map(root, id, cfg.max_tiles, &out->map, why)) {
    *why = "map " + id + ": " + *why;
    return false;
  }
  const std::string dir = root + "/" + id;
  const RevisionInfo& info = out->map.info;
  out->mount.clear();
  out->mount_source.clear();
  if (cfg.corr_for_mount) out->mount = saved_map_mount(info.mount, info.saved_wall_ns, cfg.settings_mount, &out->mount_source);
  // Each station's mount (station_mount.hpp station_mounts: its own lines, the new-head hint for an old-mast map that says none, none for a mount
  // the manifest cannot tell) and the matcher's settings for each (a station of the settings' physical head through the settings, calibration
  // and all: station_mount.hpp matching_mount).
  out->rec_mount = cfg.corr_for_mount ? station_mounts(info, out->mount, cfg.settings_mount, &out->hinted) : station_mounts(info, info.mount, MountLines(), nullptr);
  std::map<std::map<std::string, std::string>, CorrectorConfig> corr_of;
  out->recs.clear();
  out->unknown_mount = 0;
  for (std::size_t k = 0; k < info.stations.size(); ++k) {
    const StationRow& row = info.stations[k];
    const bool unknown = row.mount_id == kMountUnknown;  // (kept in the map, never matched: no keyframes)
    if (unknown) ++out->unknown_mount;
    const MountLines& ml = cfg.corr_for_mount && !unknown ? matching_mount(out->rec_mount[k], cfg.settings_mount) : MountLines();
    const std::map<std::string, std::string> key(ml.begin(), ml.end());
    auto ci = corr_of.find(key);
    if (ci == corr_of.end()) ci = corr_of.emplace(key, cfg.corr_for_mount && !unknown ? cfg.corr_for_mount(ml) : cfg.corr).first;
    const CorrectorConfig& corr = ci->second;  // the sweep's head offset is the mount's
    StationRec rec;
    rec.id = row.id;
    rec.x = row.x;
    rec.y = row.y;
    rec.heading = row.heading;
    for (int c = 0; c < 9; ++c) rec.cov[c] = out->map.stations[k]->cov[c];
    for (const std::uint32_t kid : row.keyframe_ids) {
      if (unknown) break;
      KeyframeRow kr;
      std::int64_t t_boot = 0;
      FeatureSet fs;
      if (!read_keyframe_object(map_dir_detail::object_path(dir, "kf", kid, "rvkf"), &kr, &t_boot, &fs)) {
        *why = "map " + id + ": keyframe " + std::to_string(kid) + " cannot be read";
        return false;
      }
      KeyframeFeat kf;
      kf.pan_rad = kr.pan_deg * geom::kPi / 180.0;
      kf.att_valid = kr.att_valid;
      kf.att_pitch_rad = kr.att_pitch_rad;
      kf.att_roll_rad = kr.att_roll_rad;
      kf.width = fs.width;
      kf.height = fs.height;
      kf.pts = std::move(fs.points);
      kf.desc = std::move(fs.descriptors);
      rec.kf.push_back(std::move(kf));
    }
    rec.sweep.build(*out->map.stations[k], corr.match.sweep);
    rec.finish(corr.match.screen_features);
    if (cfg.corr_for_mount && !unknown) {  // its keyframes' rays through its own camera (station_match.hpp StationRec own_camera), whatever the other map's
      rec.own_camera = true;
      rec.camera.mounted = corr.match.mounted;
      rec.camera.mount = corr.match.mount;
      rec.camera.tilt_rad = corr.match.cam.tilt_rad;
      rec.camera.roll_rad = corr.match.cam.roll_rad;
    }
    out->recs.push_back(std::move(rec));
  }
  out->mounts_seen = static_cast<int>(corr_of.size());
  return true;
}

// The matcher's placement gate as the join applies it against the joined estimate: the corrector's, with the heading test's first form
// (JoinConfig gate_head_floor_deg, gate_head_k) and its own place floor (gate_place_floor_m; the leg's sd is not used: there is no filter's leg between two maps).
inline StationMatchParams join_gate_params(const JoinConfig& cfg) {
  StationMatchParams p = cfg.corr.match;
  p.odo_head_floor_deg = cfg.gate_head_floor_deg;
  p.odo_head_k = cfg.gate_head_k;
  p.odo_head_leg_gain = 1.0;
  p.odo_place_floor_m = cfg.gate_place_floor_m;
  return p;
}

// The settings to join A and B with (after open_join_side): A's mount's. Each station's keyframes are matched through its own map's camera
// (open_join_side sets StationRec own_camera), so two maps of different mounts are matched each through its own: the old mast's maps (to
// 2026-12-12) against the new head's (rover-bot#164). The head's offset (the sweep's, the solve's) is the pan axis's place, 80 mm on both.
// Always true; *why is for a refusal the settings could give.
inline bool join_config_for(const JoinSide& A, const JoinSide& B, const JoinConfig& cfg, JoinConfig* out, std::string* why) {
  (void)B;
  (void)why;
  *out = cfg;
  if (cfg.corr_for_mount) out->corr = cfg.corr_for_mount(matching_mount(A.mount, cfg.settings_mount));
  return true;
}

inline Pose2 inverse(const Pose2& p) { return between(p, Pose2{}); }

// An accepted match between a station of A and one of B, and what the transform chosen makes of it.
struct JoinMatch {
  int a = 0, b = 0;  // station indices (manifest order)
  std::uint32_t a_id = 0, b_id = 0;
  double delta = 0, sd_delta = 0;  // heading of b minus heading of a (sd inflated by sigma_inflate)
  bool place = false;              // heading-only or rotation-only: the cameras at one place
  bool dir = false;                // a direction from a's camera to b's is claimed
  bool translation = false;        // the matcher claimed a direction (whether or not the join uses it)
  double raw_sd_delta = 0, raw_sd_alpha = 0;  // the matcher's own sd (for its placement gate)
  double alpha = 0, sd_alpha = 0;  // in a's frame (sd inflated)
  int inliers = 0;
  // the geometry: the heading of T this match says, the cameras (a's in A's frame, b's in B's), the direction's angle in A's frame
  double th = 0, ax = 0, ay = 0, bx = 0, by = 0, phi = 0;
  // against the transform chosen
  bool agrees = false;
  double head_dev_deg = 0, place_dev_m = 0, dir_dev_deg = 0;
  // not a pair the matcher accepted but B's station looked up on the whole of A (search_check): where it stood (A's frame), as a place (ax, ay is its
  // own camera there, not a's); a: the station of A that says most for it
  bool found = false;
  Pose2 at;
};

// One source of the transform.
struct JoinSource {
  std::string kind;  // "home", "hand-over", "matches", "operator"
  bool usable = false;  // (the operator's: only when it is used unchecked; else it is a check, with no weight)
  Pose2 t;
  double cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  std::string note;  // what it says, in words
};

struct JoinTransform {
  bool ok = false;
  std::string why;  // the refusal, with the numbers
  Pose2 t;
  double cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  std::vector<JoinSource> sources;
  std::vector<JoinMatch> matches;  // every accepted match
  int screened = 0, tried = 0, accepted = 0, support = 0, contradicting = 0, support_stations = 0;
  // pairwise: the rival (a set that agrees within itself and holds a claim outside the first set): its claims that are not in the first set, and
  // the first set's claims that are not in it; whether the home is in the first set,
  // whether the search finished
  int second = 0, second_against = 0, consistent_pairs = 0, all_pairs = 0;
  bool home_in_set = false, clique_exact = true;
  bool home = false, handover = false, handover_checked = false;
  int handover_match = -1;  // the hand-over check's match in `matches` (-1: none)
  // The operator's alignment (JoinConfig align). `refusal`: which refusal the evidence alone came to (the alignment can lift kThin and kTie).
  enum class Refusal { kOther, kThin, kTie };
  Refusal refusal = Refusal::kOther;
  bool align = false;            // there is one
  bool align_decided = false;    // the evidence alone was too thin or tied, and the alignment decided
  bool align_unchecked = false;  // nothing checked it and it places B (align_unchecked_ok)
  bool align_open = false;       // refused with it for want of evidence, or for a tie it leaves: nothing contradicts it (search_check may go on)
  int searched = 0, places_found = 0, places_used = 0;  // search_check: B's stations looked up on A, the places that count, those the join stands on
  bool found = false;            // refused because the alignment contradicts T: `t` and `cov` are still what the evidence alone says
  double align_px = 0, align_py = 0;  // where the two are compared, B's frame: the middle of the agreeing one-place matches, else B's origin
  double align_dev_m = 0, align_dev_rad = 0, align_chi2 = 0;  // T against the alignment there
};

namespace join_detail {

// A number or a few into text: every argument goes as a double (the formats here are all %f's).
template <typename... Args>
std::string fmt(const char* f, Args... args) {
  char buf[256];
  // (cppcheck checks the pack's size of one call against the format of another; each call here gives as many numbers as its format has %f's)
  // cppcheck-suppress wrongPrintfScanfArgNum
  std::snprintf(buf, sizeof buf, f, static_cast<double>(args)...);
  return buf;
}

inline double deg(double r) { return r * 180.0 / geom::kPi; }

// The covariance of a pose turned by th (its x, y block and the cross terms).
inline void rotate_cov(const double* in, double th, double* out) {
  const double c = std::cos(th), s = std::sin(th);
  const double R[3][3] = {{c, -s, 0}, {s, c, 0}, {0, 0, 1}};
  double t[3][3];
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      t[i][j] = 0;
      for (int k = 0; k < 3; ++k) t[i][j] += R[i][k] * in[k * 3 + j];
    }
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double v = 0;
      for (int k = 0; k < 3; ++k) v += t[i][k] * R[j][k];
      out[i * 3 + j] = v;
    }
}

// The camera's place on the body (head_ahead along the heading).
inline void camera_of(const Pose2& p, double hh, double* x, double* y) {
  *x = p.x + std::cos(p.h) * hh;
  *y = p.y + std::sin(p.h) * hh;
}

// T fitted to a set of matches: the heading their weighted circular mean, the place the least-squares point of their place and line rows.
struct Fit {
  bool ok = false;     // the heading and the place are both fixed
  Pose2 t;
  double cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  double min_info = 0;  // the place's information along its weakest direction, 1/m^2
};

inline Fit fit(const std::vector<JoinMatch>& m, const std::vector<int>& set, const JoinConfig& cfg) {
  Fit f;
  if (set.empty()) return f;
  double ss = 0, sc = 0, sw = 0;
  for (const int k : set) {
    const JoinMatch& j = m[static_cast<std::size_t>(k)];
    const double w = 1.0 / (j.sd_delta * j.sd_delta);
    ss += w * std::sin(j.th);
    sc += w * std::cos(j.th);
    sw += w;
  }
  const double h = std::atan2(ss, sc), var_h = 1.0 / sw;
  const double c = std::cos(h), s = std::sin(h);
  const double ps2 = cfg.place_sd_m * cfg.place_sd_m;
  double tx = 0, ty = 0;
  bool have_xy = false;
  double N[3] = {0, 0, 0}, J[2] = {0, 0};  // N = [n00 n01; n01 n11]
  for (int it = 0; it < 4; ++it) {
    N[0] = N[1] = N[2] = 0;
    double r0 = 0, r1 = 0, s0 = 0, s1 = 0;
    for (const int k : set) {
      const JoinMatch& j = m[static_cast<std::size_t>(k)];
      const double rbx = c * j.bx - s * j.by, rby = s * j.bx + c * j.by;  // R(h) b
      const double dbx = -s * j.bx - c * j.by, dby = c * j.bx - s * j.by;  // dR(h)/dh b
      double W[3] = {0, 0, 0};
      if (j.place) {
        W[0] = W[2] = 1.0 / ps2;
      } else if (j.dir) {
        const double nx = -std::sin(j.phi), ny = std::cos(j.phi);
        double len = 1.0;
        if (have_xy) len = std::max(std::hypot(tx + rbx - j.ax, ty + rby - j.ay), cfg.corr.min_baseline_m);
        const double w = 1.0 / (len * len * j.sd_alpha * j.sd_alpha);
        W[0] = w * nx * nx;
        W[1] = w * nx * ny;
        W[2] = w * ny * ny;
      } else {
        continue;
      }
      // rows: W (t + R b - a) = 0
      const double ex = j.ax - rbx, ey = j.ay - rby;
      N[0] += W[0];
      N[1] += W[1];
      N[2] += W[2];
      r0 += W[0] * ex + W[1] * ey;
      r1 += W[1] * ex + W[2] * ey;
      s0 -= W[0] * dbx + W[1] * dby;  // d(rhs)/dh
      s1 -= W[1] * dbx + W[2] * dby;
    }
    const double det = N[0] * N[2] - N[1] * N[1];
    const double tr = N[0] + N[2];
    f.min_info = 0.5 * (tr - std::sqrt(std::max(tr * tr - 4.0 * det, 0.0)));
    if (!(det > 1e-12) || !(f.min_info > 0)) return f;
    tx = (N[2] * r0 - N[1] * r1) / det;
    ty = (N[0] * r1 - N[1] * r0) / det;
    J[0] = (N[2] * s0 - N[1] * s1) / det;
    J[1] = (N[0] * s1 - N[1] * s0) / det;
    have_xy = true;
  }
  const double det = N[0] * N[2] - N[1] * N[1];
  f.t = {tx, ty, h};
  f.cov[0] = N[2] / det + J[0] * J[0] * var_h;
  f.cov[1] = f.cov[3] = -N[1] / det + J[0] * J[1] * var_h;
  f.cov[4] = N[0] / det + J[1] * J[1] * var_h;
  f.cov[2] = f.cov[6] = J[0] * var_h;
  f.cov[5] = f.cov[7] = J[1] * var_h;
  f.cov[8] = var_h;
  f.ok = true;
  return f;
}

// Whether a match agrees with T (whose own covariance widens the gates), and its deviations (filled into j).
inline bool agrees(JoinMatch* j, const Pose2& t, const double* tcov, const JoinConfig& cfg) {
  const double vt_xy = 0.5 * (tcov[0] + tcov[4]), vt_h = tcov[8];
  const double dh = geom::wrap(j->th - t.h);
  j->head_dev_deg = deg(dh);
  bool ok = std::fabs(dh) <= cfg.gate_k * std::sqrt(j->sd_delta * j->sd_delta + vt_h);
  const double c = std::cos(t.h), s = std::sin(t.h);
  const double px = t.x + c * j->bx - s * j->by - j->ax, py = t.y + s * j->bx + c * j->by - j->ay;  // b's camera from a's, A's frame
  const double dist = std::hypot(px, py);
  const double bvar = vt_h * (j->bx * j->bx + j->by * j->by);  // T's heading moves b's camera too
  j->place_dev_m = dist;
  j->dir_dev_deg = 0;
  if (j->place) {
    ok = ok && dist * dist / (cfg.place_sd_m * cfg.place_sd_m + vt_xy + bvar) <= cfg.place_chi2;
  } else if (j->dir && dist >= cfg.corr.min_baseline_m) {
    const double da = geom::wrap(std::atan2(py, px) - j->phi);
    j->dir_dev_deg = deg(da);
    ok = ok && std::fabs(da) <= cfg.gate_k * std::sqrt(j->sd_alpha * j->sd_alpha + (vt_xy + bvar) / (dist * dist));
  }
  j->agrees = ok;
  return ok;
}

// The chi-square of the difference of two transforms (3 dof) with their covariances added.
inline double chi2_between(const Pose2& a, const double* ca, const Pose2& b, const double* cb, double* dm, double* dd) {
  double S[9], Si[9];
  for (int k = 0; k < 9; ++k) S[k] = ca[k] + cb[k];
  graph::inv3(S, Si);
  const double d[3] = {a.x - b.x, a.y - b.y, geom::wrap(a.h - b.h)};
  double q = 0;
  for (int i = 0; i < 3; ++i)
    for (int k = 0; k < 3; ++k) q += d[i] * Si[i * 3 + k] * d[k];
  *dm = std::hypot(d[0], d[1]);
  *dd = deg(d[2]);
  return q;
}

inline std::string pose_text(const Pose2& t, const double* cov) {
  const double sdm = std::sqrt(std::max(0.0, std::max(cov[0], cov[4])));
  return fmt("(%.3f, %.3f) m, %.2f deg, sd %.3f m", t.x, t.y, deg(t.h), sdm) + fmt(" %.2f deg", deg(std::sqrt(std::max(cov[8], 0.0))));
}

// The noise of map M's leg k-1 -> k as the join models it (in the leg's own frame, station k-1's): the saved leg covariance when the manifest
// has one, at least the drift model (JoinConfig drift_*) and the corrector's floors. The join graph's own edges and the pairwise test use it alike.
inline void leg_noise(const JoinSide& M, std::size_t k, const JoinConfig& cfg, double* cov) {
  const StationRow& row = M.map.info.stations[k];
  for (int c = 0; c < 9; ++c) cov[c] = row.has_odom ? row.leg_cov[c] : 0.0;
  const Pose2 leg = between(M.pose(k - 1), M.pose(k));
  const double len = std::hypot(leg.x, leg.y);
  const double fm = std::max(cfg.drift_floor_m, cfg.corr.odo_sd_floor_m);
  const double vm = fm * fm + cfg.drift_m_per_m * cfg.drift_m_per_m * len * len;
  const double fh = std::max(cfg.drift_rad_leg, cfg.corr.odo_sd_floor_rad);
  const double vh = fh * fh + cfg.drift_rad_per_rad * cfg.drift_rad_per_rad * leg.h * leg.h;
  cov[0] = std::max(cov[0], vm);
  cov[4] = std::max(cov[4], vm);
  cov[8] = std::max(cov[8], vh);
}

// Per station of a map, the legs' noise (station 0: none), rotated into the map's axes, and the legs' moves in the map's axes: what chain_cov walks.
struct Chain {
  std::vector<std::array<double, 9>> q;  // q[k]: leg k-1 -> k's noise, the map's axes
  std::vector<std::array<double, 2>> d;  // d[k]: the leg's move, the map's axes
};

inline Chain make_chain(const JoinSide& M, const JoinConfig& cfg) {
  Chain c;
  c.q.assign(M.size(), std::array<double, 9>{});
  c.d.assign(M.size(), std::array<double, 2>{});
  for (std::size_t k = 1; k < M.size(); ++k) {
    double n[9];
    leg_noise(M, k, cfg, n);
    rotate_cov(n, M.pose(k - 1).h, c.q[k].data());
    c.d[k] = {M.pose(k).x - M.pose(k - 1).x, M.pose(k).y - M.pose(k - 1).y};
  }
  return c;
}

// The covariance of station j's pose relative to station i's along the map's own legs (the drift the map may have between them), the map's axes.
inline void chain_cov(const Chain& c, int i, int j, double* S) {
  for (int k = 0; k < 9; ++k) S[k] = 0;
  if (i > j) std::swap(i, j);
  for (int k = i + 1; k <= j; ++k) {
    const double dx = c.d[static_cast<std::size_t>(k)][0], dy = c.d[static_cast<std::size_t>(k)][1];
    // the earlier uncertainty carried through the leg: F = [1 0 -dy; 0 1 dx; 0 0 1]
    const double F[9] = {1, 0, -dy, 0, 1, dx, 0, 0, 1};
    double t[9], u[9];
    for (int r = 0; r < 3; ++r)
      for (int q = 0; q < 3; ++q) {
        t[r * 3 + q] = 0;
        for (int m = 0; m < 3; ++m) t[r * 3 + q] += F[r * 3 + m] * S[m * 3 + q];
      }
    for (int r = 0; r < 3; ++r)
      for (int q = 0; q < 3; ++q) {
        u[r * 3 + q] = 0;
        for (int m = 0; m < 3; ++m) u[r * 3 + q] += t[r * 3 + m] * F[q * 3 + m];
      }
    for (int m = 0; m < 9; ++m) S[m] = u[m] + c.q[static_cast<std::size_t>(k)][static_cast<std::size_t>(m)];
  }
}

// One statement about T for the pairwise test: an accepted match, or the home (A's origin and B's at one place and heading).
struct Claim {
  int match = -1;  // index in JoinTransform::matches; -1: the home
  int a = 0, b = 0;
  double th = 0, var_th = 0;  // the heading of T it says
  bool place = false;         // ... and that the cameras stood at one place
  double var_place = 0;       // per axis
  double ax = 0, ay = 0, bx = 0, by = 0;
};

// The claim of an accepted match (its index k in JoinTransform::matches).
inline Claim match_claim(const JoinMatch& j, std::size_t k, const JoinConfig& cfg) {
  Claim c;
  c.match = static_cast<int>(k);
  c.a = j.a;
  c.b = j.b;
  c.th = j.th;
  c.var_th = j.sd_delta * j.sd_delta;
  c.place = j.place;
  c.var_place = cfg.place_sd_m * cfg.place_sd_m;
  c.ax = j.ax;
  c.ay = j.ay;
  c.bx = j.bx;
  c.by = j.by;
  return c;
}

// Where T puts B against where the operator did, at the point (px, py) of B's frame: there and not at B's origin, because the operator lines the
// maps up where they overlap, and a heading a few degrees off moves a far origin by decimetres.
struct AlignGap {
  double m = 0, rad = 0, chi2 = 0;
};

inline AlignGap align_gap(const Pose2& t, const double* cov, double px, double py, const JoinConfig& cfg) {
  const Pose2 p{px, py, 0}, at = compose(t, p), op = compose(cfg.align_t, p);
  // T's covariance carried to the point: F = [1 0 -(s px + c py); 0 1 (c px - s py); 0 0 1]
  const double c = std::cos(t.h), s = std::sin(t.h);
  const double F[9] = {1, 0, -(s * px + c * py), 0, 1, c * px - s * py, 0, 0, 1};
  double S[9], Si[9];
  for (int i = 0; i < 3; ++i)
    for (int k = 0; k < 3; ++k) {
      double v = 0;
      for (int m = 0; m < 3; ++m)
        for (int n = 0; n < 3; ++n) v += F[i * 3 + m] * cov[m * 3 + n] * F[k * 3 + n];
      S[i * 3 + k] = v;
    }
  S[0] += cfg.align_sd_m * cfg.align_sd_m;
  S[4] += cfg.align_sd_m * cfg.align_sd_m;
  S[8] += cfg.align_sd_rad * cfg.align_sd_rad;
  graph::inv3(S, Si);
  const double d[3] = {at.x - op.x, at.y - op.y, geom::wrap(t.h - cfg.align_t.h)};
  AlignGap g;
  g.m = std::hypot(d[0], d[1]);
  g.rad = d[2];
  for (int i = 0; i < 3; ++i)
    for (int k = 0; k < 3; ++k) g.chi2 += d[i] * Si[i * 3 + k] * d[k];
  return g;
}

inline std::string gap_text(const AlignGap& g, const JoinConfig& cfg) {
  return fmt("%.2f m and %.1f deg from where the operator put it (chi-square %.1f, the limit %.1f)", g.m, deg(g.rad), g.chi2, cfg.agree_chi2);
}

// Whether one match may stand with the operator's alignment: its heading within the operator's sd, its own and `var_drift` (the heading the maps'
// legs may have drifted between the overlap the operator saw and the match's stations); a one-place match's cameras within place_chi2.
inline bool align_allows(const JoinMatch& j, double var_drift, const JoinConfig& cfg) {
  const Pose2& t = cfg.align_t;
  if (std::fabs(geom::wrap(j.th - t.h)) > cfg.gate_k * std::sqrt(j.sd_delta * j.sd_delta + cfg.align_sd_rad * cfg.align_sd_rad + var_drift)) return false;
  if (!j.place) return true;
  const Pose2 b = compose(t, Pose2{j.bx, j.by, 0});
  const double dx = b.x - j.ax, dy = b.y - j.ay;
  return (dx * dx + dy * dy) / (cfg.place_sd_m * cfg.place_sd_m + cfg.align_sd_m * cfg.align_sd_m) <= cfg.place_chi2;
}

// Whether two claims agree: their headings of T within the matches' sd and each map's drift between their stations, and (both places) A's vector
// between them against B's turned by T's heading, within the places' sd, the drift and the heading's uncertainty. The chi-square (heading's
// alone, or the place's) into *q.
inline bool claims_agree(const Claim& p, const Claim& r, const Chain& ca, const Chain& cb, const JoinConfig& cfg, double* q) {
  double SA[9], SB[9];
  chain_cov(ca, p.a, r.a, SA);
  chain_cov(cb, p.b, r.b, SB);
  const double dh = geom::wrap(p.th - r.th);
  const double vh = p.var_th + r.var_th + SA[8] + SB[8];
  *q = dh * dh / vh;
  if (std::fabs(dh) > cfg.gate_k * std::sqrt(vh)) return false;
  if (!p.place || !r.place) return true;
  const double wp = 1.0 / p.var_th, wr = 1.0 / r.var_th;
  const double th = geom::wrap(r.th + wp / (wp + wr) * dh), vth = 1.0 / (wp + wr);
  const double c = std::cos(th), s = std::sin(th);
  const double bdx = r.bx - p.bx, bdy = r.by - p.by;
  const double dbx = c * bdx - s * bdy, dby = s * bdx + c * bdy;
  const double ex = (r.ax - p.ax) - dbx, ey = (r.ay - p.ay) - dby;
  double SBr[9];
  rotate_cov(SB, th, SBr);
  const double pv = p.var_place + r.var_place;
  const double C0 = SA[0] + SBr[0] + pv + vth * dby * dby, C1 = SA[1] + SBr[1] - vth * dbx * dby, C3 = SA[4] + SBr[4] + pv + vth * dbx * dbx;
  const double det = C0 * C3 - C1 * C1;
  if (!(det > 0)) return false;
  *q = (C3 * ex * ex - 2 * C1 * ex * ey + C0 * ey * ey) / det;
  return *q <= cfg.place_chi2;
}

// The largest set of nodes that agree pairwise (a maximum clique: branch and bound with a greedy colouring's bound, Tomita's MCQ), within
// `budget` steps (*exact false when it stopped short: the best found). `allowed`: the nodes it may use.
class CliqueSearch {
 public:
  CliqueSearch(const std::vector<std::vector<char>>& adj, long budget) : adj_(adj), budget_(budget) {}
  std::vector<int> run(const std::vector<int>& allowed, bool* exact) {
    best_.clear();
    cur_.clear();
    steps_ = 0;
    expand(allowed);
    *exact = steps_ <= budget_;
    return best_;
  }

 private:
  void expand(const std::vector<int>& P) {
    if (++steps_ > budget_) return;
    // greedy colouring in P's order: the vertices sorted by colour, each with its colour (a bound on the clique among it and those before it)
    std::vector<std::vector<int>> classes;
    for (const int v : P) {
      std::size_t k = 0;
      for (; k < classes.size(); ++k) {
        bool clash = false;
        for (const int u : classes[k])
          if (adj_[static_cast<std::size_t>(v)][static_cast<std::size_t>(u)]) {
            clash = true;
            break;
          }
        if (!clash) break;
      }
      if (k == classes.size()) classes.emplace_back();
      classes[k].push_back(v);
    }
    std::vector<int> order, colour;
    for (std::size_t k = 0; k < classes.size(); ++k)
      for (const int v : classes[k]) {
        order.push_back(v);
        colour.push_back(static_cast<int>(k) + 1);
      }
    for (std::size_t i = order.size(); i-- > 0;) {
      if (cur_.size() + static_cast<std::size_t>(colour[i]) <= best_.size()) return;
      const int v = order[i];
      cur_.push_back(v);
      std::vector<int> next;
      for (std::size_t k = 0; k < i; ++k)
        if (adj_[static_cast<std::size_t>(v)][static_cast<std::size_t>(order[k])]) next.push_back(order[k]);
      if (next.empty()) {
        if (cur_.size() > best_.size()) best_ = cur_;
      } else {
        expand(next);
      }
      cur_.pop_back();
      if (steps_ > budget_) return;
    }
  }
  const std::vector<std::vector<char>>& adj_;
  long budget_;
  long steps_ = 0;
  std::vector<int> best_, cur_;
};

// The transform from the evidence alone (estimate_join without the operator's alignment).
inline JoinTransform estimate_evidence(const JoinSide& A, const JoinSide& B, const JoinConfig& cfg, Corrector::MatchFn match) {
  JoinTransform out;
  MatchScratch scratch;
  if (!match) {
    match = [&cfg, &scratch](const StationRec& a, const StationRec& b, bool has_odo, double d, double dx, double dy) {
      return match_pair(a, b, cfg.corr.match, &scratch, has_odo, d, dx, dy);
    };
  }
  const double hh = cfg.corr.solve.head_ahead_m;
  const auto make_match = [&](int a, int b, const PairMatch& pm) {
    JoinMatch j;
    j.a = a;
    j.b = b;
    j.a_id = A.recs[static_cast<std::size_t>(a)].id;
    j.b_id = B.recs[static_cast<std::size_t>(b)].id;
    j.delta = pm.tv.delta;
    j.sd_delta = std::max(pm.tv.sd_delta, 1e-4) * cfg.corr.sigma_inflate;
    j.place = pm.tv.heading_only || pm.tv.rotation_only || !pm.tv.translation;
    j.dir = !j.place && cfg.use_directions;
    j.translation = pm.tv.translation;
    j.raw_sd_delta = pm.tv.sd_delta;
    j.raw_sd_alpha = pm.tv.sd_alpha;
    j.alpha = pm.tv.alpha;
    j.sd_alpha = std::max(pm.tv.sd_alpha, 1e-4) * cfg.corr.sigma_inflate;
    j.inliers = pm.tv.n_inliers;
    const Pose2 pa = A.pose(static_cast<std::size_t>(a)), pb = B.pose(static_cast<std::size_t>(b));
    j.th = geom::wrap(pa.h + j.delta - pb.h);
    camera_of(pa, hh, &j.ax, &j.ay);
    camera_of(pb, hh, &j.bx, &j.by);
    j.phi = geom::wrap(pa.h + j.alpha);
    return j;
  };

  // ---- the sources that need no matching ----
  if (cfg.use_home && A.home() && B.home()) {
    JoinSource s;
    s.kind = "home";
    s.usable = true;
    s.cov[0] = s.cov[4] = 2.0 * cfg.home_sd_m * cfg.home_sd_m;
    s.cov[8] = 2.0 * cfg.home_sd_rad * cfg.home_sd_rad;
    s.note = "both maps were begun on the home marker: T " + pose_text(s.t, s.cov);
    out.home = true;
    out.sources.push_back(s);
  }
  if (cfg.handover) {
    JoinSource s;
    s.kind = "hand-over";
    out.handover = true;
    if (!A.map.info.have_last_pose) {
      s.note = "A's revision has no last pose: no hand-over";
    } else {
      s.t = {A.map.info.last_x, A.map.info.last_y, A.map.info.last_heading};
      s.cov[0] = s.cov[4] = cfg.handover_sd_m * cfg.handover_sd_m;
      s.cov[8] = cfg.handover_sd_rad * cfg.handover_sd_rad;
      s.usable = true;
      s.note = "B was begun where A ended: T " + pose_text(s.t, s.cov);
      if (A.size() > 0 && B.size() > 0) {  // the check: A's last station against B's first
        // Matched without the hand-over as the estimate (has_odo false): the matcher's own placement gate (#45) would otherwise refuse a pair
        // the hand-over gets wrong, and a wrong hand-over would read "not checked" rather than "contradicted" with the numbers.
        const int a = static_cast<int>(A.size()) - 1;
        const PairMatch pm = match(A.recs.back(), B.recs.front(), false, 0, 0, 0);
        ++out.tried;
        if (pm.ok) {
          JoinMatch j = make_match(a, 0, pm);
          const bool ok = agrees(&j, s.t, s.cov, cfg);
          out.matches.push_back(j);
          out.handover_match = static_cast<int>(out.matches.size()) - 1;
          if (!ok) {
            out.why = "the hand-over is contradicted: A's last station and B's first match " +
                      fmt("%.1f deg and %.2f m from where the hand-over puts them", j.head_dev_deg, j.place_dev_m) +
                      (j.dir ? fmt(" (direction %.1f deg off)", j.dir_dev_deg) : std::string());
            s.note += "; " + out.why;
            out.sources.push_back(s);
            return out;
          }
          out.handover_checked = true;
          s.note += fmt("; checked: A's last station and B's first match within %.1f deg and %.2f m", j.head_dev_deg, j.place_dev_m);
        } else {
          s.note += std::string("; NOT checked: A's last station and B's first do not match (") + pm.why + ")";
          if (!cfg.handover_unchecked_ok) {
            s.usable = false;
            s.note += ", so it is not used";
          }
        }
      } else if (!cfg.handover_unchecked_ok) {
        s.usable = false;
        s.note += "; NOT checked (a map has no station), so it is not used";
      }
    }
    out.sources.push_back(s);
  }

  // ---- the matches: B's stations against the A stations that look alike ----
  if (cfg.use_matches && A.size() > 0 && B.size() > 0) {
    for (std::size_t b = static_cast<std::size_t>(std::max(cfg.b_from, 0)); b < B.size(); ++b) {
      if (cfg.cancelled()) {
        out.why = "cancelled";
        return out;
      }
      struct Cand {
        int a, score;
      };
      std::vector<Cand> cands;
      for (std::size_t a = 0; a < A.size(); ++a) {
        if (out.handover_match >= 0 && a + 1 == A.size() && b == 0) continue;  // (the hand-over's check, done)
        const int sc = cfg.corr.screen ? screen_score(A.recs[a], B.recs[b], cfg.corr.match, &scratch) : cfg.corr.match.screen_min;
        ++out.screened;
        if (sc >= cfg.corr.match.screen_min) cands.push_back({static_cast<int>(a), sc});
      }
      std::sort(cands.begin(), cands.end(), [](const Cand& x, const Cand& y) { return x.score > y.score; });
      if (static_cast<int>(cands.size()) > cfg.corr.match.max_candidates) cands.resize(static_cast<std::size_t>(cfg.corr.match.max_candidates));
      for (const Cand& c : cands) {
        if (cfg.cancelled()) break;  // (the station's loop above returns)
        const PairMatch pm = match(A.recs[static_cast<std::size_t>(c.a)], B.recs[b], false, 0, 0, 0);
        ++out.tried;
        if (pm.ok) out.matches.push_back(make_match(c.a, static_cast<int>(b), pm));
      }
    }
  }
  out.accepted = static_cast<int>(out.matches.size());

  // the consensus: every place match alone and every pair of matches is a hypothesis; the one most matches agree with, refitted on them. A match
  // agrees with a hypothesis within its own sd (the hypothesis's own uncertainty does not widen the gates: a hypothesis that fixes little would
  // otherwise gather every match).
  JoinSource ms;
  const double kExact[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  ms.kind = "matches";
  if (cfg.pairwise) {
    // ---- pairwise: the largest set of claims (the matches, the home) that agree with each other within each map's drift ----
    const std::size_t n = out.matches.size();
    const Chain ca = make_chain(A, cfg), cb = make_chain(B, cfg);
    std::vector<Claim> claims;
    for (std::size_t k = 0; k < n; ++k) {
      if (static_cast<int>(k) == out.handover_match) continue;  // (judged with the hand-over)
      claims.push_back(match_claim(out.matches[k], k, cfg));
    }
    const int n_match_claims = static_cast<int>(claims.size());
    int home_node = -1;
    if (out.home && A.size() > 0 && B.size() > 0) {  // A's origin and B's: one place, one heading (the chain from each map's first station)
      Claim h;
      h.var_th = 2.0 * cfg.home_sd_rad * cfg.home_sd_rad;
      h.place = true;
      h.var_place = 2.0 * cfg.home_sd_m * cfg.home_sd_m;
      home_node = static_cast<int>(claims.size());
      claims.push_back(h);
    }
    const std::size_t m = claims.size();
    std::vector<std::vector<char>> adj(m, std::vector<char>(m, 0));
    for (std::size_t p = 0; p < m; ++p)
      for (std::size_t r = p + 1; r < m; ++r) {
        double q = 0;
        const bool ok = claims_agree(claims[p], claims[r], ca, cb, cfg, &q);
        adj[p][r] = adj[r][p] = ok ? 1 : 0;
        ++out.all_pairs;
        out.consistent_pairs += ok ? 1 : 0;
      }
    CliqueSearch search(adj, cfg.clique_budget);
    std::vector<int> all(m);
    for (std::size_t k = 0; k < m; ++k) all[k] = static_cast<int>(k);
    bool exact = true;
    std::vector<int> best = search.run(all, &exact);
    out.clique_exact = exact;
    if (home_node >= 0 && std::find(best.begin(), best.end(), home_node) == best.end()) {  // as large a set with the home in it wins a tie
      std::vector<int> with{home_node};
      for (std::size_t k = 0; k < m; ++k)
        if (adj[static_cast<std::size_t>(home_node)][k]) with.push_back(static_cast<int>(k));
      bool ex2 = true;
      const std::vector<int> hb = search.run(with, &ex2);
      out.clique_exact = out.clique_exact && ex2;
      if (hb.size() >= best.size()) best = hb;
    }
    out.home_in_set = home_node >= 0 && std::find(best.begin(), best.end(), home_node) != best.end();
    {  // the rival: for each claim outside the set, the largest set that agrees with it in it; the one with the most claims the set has not
       // (out.second) against the set's claims it has not (out.second_against). Heading-only matches agree with most places, so the rival
       // shares them: what decides is the claims each has alone.
      std::vector<char> in(m, 0);
      for (const int k : best) in[static_cast<std::size_t>(k)] = 1;
      for (std::size_t o = 0; o < m; ++o) {
        if (in[o]) continue;
        std::vector<int> nb;
        for (std::size_t k = 0; k < m; ++k)
          if (adj[o][k]) nb.push_back(static_cast<int>(k));
        bool ex3 = true;
        std::vector<int> r = search.run(nb, &ex3);
        out.clique_exact = out.clique_exact && ex3;
        r.push_back(static_cast<int>(o));
        int own = 0, shared = 0;
        for (const int k : r) (in[static_cast<std::size_t>(k)] ? shared : own) += 1;
        const int against = static_cast<int>(best.size()) - shared;
        if (own > out.second || (own == out.second && against < out.second_against)) {
          out.second = own;
          out.second_against = against;
        }
      }
    }
    std::vector<int> set;  // the matches (indices in out.matches) in the set
    for (const int k : best)
      if (k != home_node) set.push_back(claims[static_cast<std::size_t>(k)].match);
    std::sort(set.begin(), set.end());
    const Fit f = fit(out.matches, set, cfg);  // the rigid fit of the set: where B starts when there is no home (and what the report shows)
    for (std::size_t k = 0; k < n; ++k) {
      if (static_cast<int>(k) == out.handover_match) continue;
      JoinMatch& j = out.matches[k];
      if (f.ok) agrees(&j, f.t, kExact, cfg);  // (the deviations from the rigid fit, for the report)
      j.agrees = std::binary_search(set.begin(), set.end(), static_cast<int>(k));
    }
    int places = 0;
    std::vector<int> bs;
    for (const int k : set) {
      places += out.matches[static_cast<std::size_t>(k)].place ? 1 : 0;
      bs.push_back(out.matches[static_cast<std::size_t>(k)].b);
    }
    std::sort(bs.begin(), bs.end());
    out.support = static_cast<int>(set.size());
    out.support_stations = static_cast<int>(std::unique(bs.begin(), bs.end()) - bs.begin());
    out.contradicting = n_match_claims - out.support;
    ms.note = fmt("%.0f pairs tried, %.0f accepted; pairwise within each map's drift: %.0f of %.0f pairs of claims agree; the largest set that agrees: %.0f matches",
                  out.tried, out.accepted, out.consistent_pairs, out.all_pairs, out.support) +
              fmt(" (%.0f of them one place) from %.0f stations of B", places, out.support_stations) +
              (home_node >= 0 ? (out.home_in_set ? std::string(" and the home") : std::string(", NOT the home")) : std::string()) +
              fmt("; %.0f outliers; the rival set: %.0f claims of its own against the set's %.0f", out.contradicting, out.second, out.second_against) +
              (out.clique_exact ? std::string() : std::string(" (search stopped short)"));
    if (f.ok) {
      ms.t = f.t;
      for (int k = 0; k < 9; ++k) ms.cov[k] = f.cov[k];
      const double sdm = std::sqrt(std::max(f.cov[0], f.cov[4])), sdh = std::sqrt(f.cov[8]);
      ms.usable = out.support >= cfg.min_support && out.support_stations >= cfg.min_support_stations && sdm <= cfg.max_sd_m && sdh <= cfg.max_sd_rad;
      ms.note += "; the set's rigid fit T " + pose_text(f.t, f.cov);
    } else {
      ms.note += "; the set does not fix the place";
    }
    if (!ms.usable)
      ms.note += fmt("; too thin alone (needs %.0f agreeing from %.0f stations that fix the place, sd within %.2f m and %.1f deg)", cfg.min_support, cfg.min_support_stations,
                     cfg.max_sd_m, deg(cfg.max_sd_rad));
    if (cfg.use_matches) out.sources.push_back(ms);
  } else {
    const std::size_t n = out.matches.size();
    std::vector<int> best;  // the matches that agree with `f`, always the pair of them
    Fit f;
    double best_cost = 0;
    const auto support_of = [&](const Fit& h, double* cost) {
      std::vector<int> sup;
      *cost = 0;
      for (std::size_t k = 0; k < n; ++k) {
        JoinMatch j = out.matches[k];
        if (agrees(&j, h.t, kExact, cfg)) {
          sup.push_back(static_cast<int>(k));
          *cost += j.place_dev_m + std::fabs(j.head_dev_deg) / 10.0;
        }
      }
      return sup;
    };
    const auto try_set = [&](const std::vector<int>& set) {
      const Fit h = fit(out.matches, set, cfg);
      if (!h.ok || h.min_info < 1.0) return;  // the place not fixed to a metre
      double cost = 0;
      const std::vector<int> sup = support_of(h, &cost);
      if (sup.size() > best.size() || (sup.size() == best.size() && !sup.empty() && cost < best_cost)) {
        best = sup;
        best_cost = cost;
        f = h;
      }
    };
    for (std::size_t k = 0; k < n; ++k) {
      if (out.matches[k].place) try_set({static_cast<int>(k)});
      for (std::size_t l = k + 1; l < n; ++l) try_set({static_cast<int>(k), static_cast<int>(l)});
    }
    for (int round = 0; round < 4 && !best.empty(); ++round) {  // refit on the support while that keeps or grows it
      const Fit h = fit(out.matches, best, cfg);
      if (!h.ok) break;
      double cost = 0;
      const std::vector<int> sup = support_of(h, &cost);
      if (sup.size() < best.size()) break;
      const bool same = sup == best;
      best = sup;
      f = h;
      if (same) break;
    }
    if (!best.empty() && f.ok) {
      int places = 0;
      for (std::size_t k = 0; k < n; ++k) agrees(&out.matches[k], f.t, kExact, cfg);
      for (const int k : best) places += out.matches[static_cast<std::size_t>(k)].place ? 1 : 0;
      std::vector<int> bs;
      for (const int k : best) bs.push_back(out.matches[static_cast<std::size_t>(k)].b);
      std::sort(bs.begin(), bs.end());
      out.support = static_cast<int>(best.size());
      out.support_stations = static_cast<int>(std::unique(bs.begin(), bs.end()) - bs.begin());
      out.contradicting = static_cast<int>(n) - out.support;
      ms.t = f.t;
      for (int k = 0; k < 9; ++k) ms.cov[k] = f.cov[k];
      const double sdm = std::sqrt(std::max(f.cov[0], f.cov[4])), sdh = std::sqrt(f.cov[8]);
      ms.usable = out.support >= cfg.min_support && out.support_stations >= cfg.min_support_stations && sdm <= cfg.max_sd_m && sdh <= cfg.max_sd_rad;
      ms.note = fmt("%.0f pairs tried, %.0f accepted, %.0f agree (%.0f of them one place, the rest ", out.tried, out.accepted, out.support, places) +
                (cfg.use_directions ? "a direction or a heading)" : "a heading only)") +
                fmt(" (from %.0f stations of B), %.0f contradict: T ", out.support_stations, out.contradicting) + pose_text(f.t, f.cov);
      if (!ms.usable)
        ms.note += fmt("; too thin (needs %.0f agreeing from %.0f stations, sd within %.2f m and %.1f deg)", cfg.min_support, cfg.min_support_stations, cfg.max_sd_m,
                       deg(cfg.max_sd_rad));
    } else {
      out.contradicting = 0;
      ms.note = fmt("%.0f pairs tried, %.0f accepted; no transform: ", out.tried, out.accepted) +
                (n == 0 ? std::string("no match") : std::string("the matches do not fix the place"));
    }
    if (cfg.use_matches) out.sources.push_back(ms);
  }

  // ---- refusals: contradicting matches, sources that disagree, too little ----
  std::vector<const JoinSource*> use;
  for (const JoinSource& s : out.sources)
    if (s.usable) use.push_back(&s);
  if (cfg.pairwise) {
    const int claims = out.support + out.contradicting;
    if (out.home && out.support > 0 && !out.home_in_set) {
      out.why = fmt("the evidence disagrees: the home is outside the largest set of matches that agree (%.0f of %.0f, from %.0f stations of B)", out.support, claims,
                    out.support_stations);
      return out;
    }
    bool anchor = false;  // the home or the hand-over places B; else the matches alone do
    for (const JoinSource* s : use) anchor = anchor || s->kind != "matches";
    const int ambiguous = std::max(cfg.min_support, static_cast<int>(std::ceil(cfg.ambiguous_share * out.second_against)));
    if (out.support > 0 && out.second >= ambiguous) {
      out.why = fmt("the matches are ambiguous: a rival set that agrees within itself has %.0f claims the largest set (%.0f matches) has not, against %.0f of the largest"
                    " set's it has not (the limit %.0f)",
                    out.second, out.support, out.second_against, ambiguous - 1);
      return out;
    }
    // With no anchor the matches alone place B, so a rival with as many claims of its own as the set has that the rival has not is as well
    // supported, and nothing decides between them. The twin (docs/2026-12-14-join-twin.md): B begun elsewhere, a set of 3 placed by one wrong
    // one-place match (the cameras truly 1.9 m apart) against a rival placed by the right one, 1 claim each: joined with B 2.0 m wrong.
    if (!anchor && out.support > 0 && out.second > 0 && out.second >= out.second_against) {
      out.why = fmt("the matches are ambiguous: with no home or hand-over to place B, a rival set that agrees within itself has %.0f claims the largest set"
                    " (%.0f matches) has not, as many as the largest set's %.0f it has not",
                    out.second, out.support, out.second_against);
      out.refusal = JoinTransform::Refusal::kTie;
      return out;
    }
    if (claims > 0 && out.contradicting > cfg.max_outlier_share * claims) {
      out.why = fmt("the matches disagree: %.0f of %.0f accepted matches are outside the largest set that agrees (%.0f; the limit %.0f %% outside)", out.contradicting, claims,
                    out.support, 100.0 * cfg.max_outlier_share);
      return out;
    }
    // A map that drifts has no one rigid transform: the anchors (home, hand-over) place B, the matches' rigid fit only when there is none; the
    // graph then carries the drift.
    if (anchor) use.erase(std::remove_if(use.begin(), use.end(), [](const JoinSource* s) { return s->kind == "matches"; }), use.end());
  } else if (out.support > 0 && out.contradicting > cfg.max_contradicting) {
    out.why = fmt("the matches disagree: %.0f of %.0f accepted matches contradict the transform the other %.0f agree on", out.contradicting, out.accepted, out.support);
    return out;
  }
  for (const JoinSource* s : use) {  // (rigid) every accepted match against every source that is not the matches' own
    if (cfg.pairwise || s->kind == "matches") continue;
    int against = 0;
    for (const JoinMatch& m0 : out.matches) {
      JoinMatch j = m0;
      if (!agrees(&j, s->t, s->cov, cfg)) ++against;
    }
    if (against > cfg.max_contradicting) {
      out.why = fmt("the evidence disagrees: %.0f of %.0f accepted matches contradict ", against, out.accepted) + s->kind + " (T " + pose_text(s->t, s->cov) + ")";
      return out;
    }
  }
  for (std::size_t p = 0; p < use.size(); ++p)
    for (std::size_t q = p + 1; q < use.size(); ++q) {
      double dm = 0, dd = 0;
      const double c2 = chi2_between(use[p]->t, use[p]->cov, use[q]->t, use[q]->cov, &dm, &dd);
      if (c2 > cfg.agree_chi2) {
        out.why = "the evidence disagrees: " + use[p]->kind + " and " + use[q]->kind + fmt(" are %.3f m and %.2f deg apart (chi-square %.1f, the limit %.1f)", dm, dd, c2, cfg.agree_chi2);
        return out;
      }
    }
  if (use.empty()) {
    out.why = "too little evidence: ";
    out.refusal = JoinTransform::Refusal::kThin;
    std::string parts;
    if (!out.home) parts += std::string(A.home() || B.home() ? "only one map was begun on the home marker" : "neither map was begun on the home marker");
    for (const JoinSource& s : out.sources) parts += (parts.empty() ? "" : "; ") + s.kind + ": " + s.note;
    out.why += parts;
    return out;
  }
  // ---- the transform: the sources' information added ----
  double I[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0}, v[3] = {0, 0, 0};
  const double h0 = use.front()->t.h;
  for (const JoinSource* s : use) {
    double C[9], Ci[9];
    for (int k = 0; k < 9; ++k) C[k] = s->cov[k];
    for (std::size_t k = 0; k < 9; k += 4) C[k] = std::max(C[k], 1e-12);
    graph::inv3(C, Ci);
    const double t[3] = {s->t.x, s->t.y, geom::wrap(s->t.h - h0)};
    for (int k = 0; k < 9; ++k) I[k] += Ci[k];
    for (int i = 0; i < 3; ++i)
      for (int k = 0; k < 3; ++k) v[i] += Ci[i * 3 + k] * t[k];
  }
  graph::inv3(I, out.cov);
  double t[3] = {0, 0, 0};
  for (int i = 0; i < 3; ++i)
    for (int k = 0; k < 3; ++k) t[i] += out.cov[i * 3 + k] * v[k];
  out.t = {t[0], t[1], geom::wrap(t[2] + h0)};
  const double sdm = std::sqrt(std::max(out.cov[0], out.cov[4])), sdh = std::sqrt(out.cov[8]);
  if (sdm > cfg.max_sd_m || sdh > cfg.max_sd_rad) {
    out.why = fmt("too uncertain: T has sd %.3f m and %.2f deg (the limits %.2f m and %.1f deg)", sdm, deg(sdh), cfg.max_sd_m, deg(cfg.max_sd_rad));
    return out;
  }
  if (!cfg.pairwise)
    for (JoinMatch& j : out.matches) agrees(&j, out.t, out.cov, cfg);
  out.ok = true;
  return out;
}

// The middle of the agreeing one-place matches in B's frame (false, and B's origin, when there is none): where the operator's alignment is judged.
inline bool overlap_middle(const std::vector<JoinMatch>& matches, double* px, double* py) {
  double x = 0, y = 0;
  int n = 0;
  for (const JoinMatch& j : matches) {
    if (!j.agrees || !j.place) continue;
    x += j.bx;
    y += j.by;
    ++n;
  }
  *px = n > 0 ? x / n : 0.0;
  *py = n > 0 ? y / n : 0.0;
  return n > 0;
}

// The operator's alignment against the evidence's answer in *out (the comment at the top): it agrees, refuses, or decides a tie or a set too thin.
inline void align_check(const JoinSide& A, const JoinSide& B, const JoinConfig& cfg, JoinTransform* out) {
  using Refusal = JoinTransform::Refusal;
  out->align = true;
  JoinSource s;
  s.kind = "operator";
  s.t = cfg.align_t;
  s.cov[0] = s.cov[4] = cfg.align_sd_m * cfg.align_sd_m;
  s.cov[8] = cfg.align_sd_rad * cfg.align_sd_rad;
  s.note = "the operator puts B at T " + pose_text(s.t, s.cov);
  const auto judge = [&]() {  // out->t where the maps overlap
    overlap_middle(out->matches, &out->align_px, &out->align_py);
    const AlignGap g = align_gap(out->t, out->cov, out->align_px, out->align_py, cfg);
    out->align_dev_m = g.m;
    out->align_dev_rad = g.rad;
    out->align_chi2 = g.chi2;
    return g;
  };
  const auto refuse = [&](const std::string& why) {
    out->ok = false;
    out->why = why;
    s.note += "; " + why;
    out->sources.push_back(s);
  };
  const auto refuse_open = [&](const std::string& why) {  // nothing contradicts it: more evidence could still decide (search_check)
    out->align_open = true;
    refuse(why);
  };
  if (out->ok) {  // the evidence places B alone: the alignment agrees, or refuses the join
    const AlignGap g = judge();
    if (g.chi2 > cfg.agree_chi2) {
      out->found = true;
      return refuse("the operator's alignment is contradicted: the evidence puts B at " + pose_text(out->t, out->cov) + ", " + gap_text(g, cfg));
    }
    s.note += "; agreed: the evidence puts B " + gap_text(g, cfg);
    out->sources.push_back(s);
    return;
  }
  if (!cfg.pairwise || out->refusal == Refusal::kOther) {  // not for the alignment to lift
    s.note += "; it does not lift the refusal";
    out->sources.push_back(s);
    return;
  }
  // ---- too thin, or a tie with no anchor: the largest set among the matches that may stand with the alignment ----
  const std::size_t n = out->matches.size();
  const Chain ca = make_chain(A, cfg), cb = make_chain(B, cfg);
  double var_drift = 0;
  for (const std::array<double, 9>& q : ca.q) var_drift += q[8];
  for (const std::array<double, 9>& q : cb.q) var_drift += q[8];
  std::vector<Claim> claims;
  std::vector<int> allowed;
  std::vector<char> may(n, 0);
  for (std::size_t k = 0; k < n; ++k) {
    claims.push_back(match_claim(out->matches[k], k, cfg));
    may[k] = align_allows(out->matches[k], var_drift, cfg) ? 1 : 0;
    if (may[k]) allowed.push_back(static_cast<int>(k));
  }
  const auto unchecked = [&](const std::string& why) {  // nothing contradicts it, nothing checks it enough
    if (!cfg.align_unchecked_ok || allowed.size() != n) return refuse_open(why);
    s.usable = true;
    s.note += "; NOT checked, used on the operator's word";
    out->sources.push_back(s);
    out->t = s.t;
    for (int k = 0; k < 9; ++k) out->cov[k] = s.cov[k];
    out->align_decided = out->align_unchecked = out->ok = true;
    out->why.clear();
  };
  if (n == 0) return unchecked("too little evidence: the operator's alignment is NOT checked: no match between the two maps (" + fmt("%.0f pairs tried)", out->tried));
  std::vector<std::vector<char>> adj(n, std::vector<char>(n, 0));
  for (std::size_t p = 0; p < n; ++p)
    for (std::size_t r = p + 1; r < n; ++r) {
      double q = 0;
      adj[p][r] = adj[r][p] = claims_agree(claims[p], claims[r], ca, cb, cfg, &q) ? 1 : 0;
    }
  CliqueSearch search(adj, cfg.clique_budget);
  const auto largest = [&](const std::vector<int>& among) {
    bool exact = true;
    std::vector<int> r = search.run(among, &exact);
    out->clique_exact = out->clique_exact && exact;
    return r;
  };
  std::vector<int> set = largest(allowed);
  if (static_cast<int>(set.size()) < out->support) {  // the matches agree best on something else
    std::vector<int> other;
    for (std::size_t k = 0; k < n; ++k)
      if (out->matches[k].agrees) other.push_back(static_cast<int>(k));
    std::string where;
    const Fit f = fit(out->matches, other, cfg);
    if (f.ok) {
      double px = 0, py = 0;
      overlap_middle(out->matches, &px, &py);
      where = ", which puts B " + gap_text(align_gap(f.t, f.cov, px, py, cfg), cfg);
    } else {
      double worst = 0;
      for (const int k : other) {
        const double d = geom::wrap(out->matches[static_cast<std::size_t>(k)].th - s.t.h);
        if (std::fabs(d) > std::fabs(worst)) worst = d;
      }
      where = fmt(", whose headings put B up to %.1f deg from where the operator put it", deg(worst));
    }
    return refuse(fmt("the operator's alignment is contradicted: %.0f of %.0f accepted matches may stand with it, the largest set that agrees has %.0f", set.size(), n,
                      out->support) +
                  where);
  }
  // The rivals of that set: any as strong as the evidence's own rule refuses; one as large that the alignment allows too (it does not decide); one
  // as large that it contradicts (it decides, if the set would be enough without it).
  std::vector<char> in(n, 0);
  for (const int k : set) in[static_cast<std::size_t>(k)] = 1;
  bool tie = false;
  for (std::size_t o = 0; o < n; ++o) {
    if (in[o]) continue;
    for (int only_allowed = 0; only_allowed < (may[o] ? 2 : 1); ++only_allowed) {
      std::vector<int> nb;
      for (std::size_t k = 0; k < n; ++k)
        if (adj[o][k] && (only_allowed == 0 || may[k])) nb.push_back(static_cast<int>(k));
      std::vector<int> r = largest(nb);
      r.push_back(static_cast<int>(o));
      int shared = 0;
      for (const int k : r) shared += in[static_cast<std::size_t>(k)];
      const int own = static_cast<int>(r.size()) - shared, against = static_cast<int>(set.size()) - shared;
      if (own >= std::max(cfg.min_support, static_cast<int>(std::ceil(cfg.ambiguous_share * against))))
        return refuse(fmt("the matches are ambiguous: a rival set has %.0f claims the set that stands with the operator's alignment (%.0f matches) has not, against %.0f of"
                          " that set's it has not",
                          own, set.size(), against));
      if (own < against) continue;
      tie = true;
      if (only_allowed == 1)
        return refuse_open(fmt("the matches are ambiguous: two sets of %.0f matches stand with the operator's alignment and not with each other (%.0f claims of its own each):"
                          " place B more closely",
                          set.size(), own));
    }
  }
  int places = 0;
  std::vector<int> bs;
  for (const int k : set) {
    places += out->matches[static_cast<std::size_t>(k)].place ? 1 : 0;
    bs.push_back(out->matches[static_cast<std::size_t>(k)].b);
  }
  std::sort(bs.begin(), bs.end());
  const int support = static_cast<int>(set.size()), stations = static_cast<int>(std::unique(bs.begin(), bs.end()) - bs.begin()), outside = static_cast<int>(n) - support;
  if (outside > cfg.max_outlier_share * static_cast<double>(n))
    return refuse(fmt("the matches disagree: %.0f of %.0f accepted matches are outside the set that stands with the operator's alignment (the limit %.0f %%)", outside, n,
                      100.0 * cfg.max_outlier_share));
  const Fit f = fit(out->matches, set, cfg);
  if (support < cfg.align_min_support || places == 0 || !f.ok)
    return unchecked(fmt("too little evidence: the operator's alignment is NOT checked enough: %.0f matches agree with it, %.0f of them one place (needs %.0f, one of them"
                         " one place: a heading alone does not say where B lies)",
                         support, places, cfg.align_min_support));
  if (std::sqrt(std::max(f.cov[0], f.cov[4])) > cfg.max_sd_m || std::sqrt(f.cov[8]) > cfg.max_sd_rad)
    return refuse("too uncertain: the matches that agree with the operator's alignment put B at " + pose_text(f.t, f.cov) +
                  fmt(" (the limits %.2f m and %.1f deg)", cfg.max_sd_m, deg(cfg.max_sd_rad)));
  if (tie && (support < cfg.min_support || stations < cfg.min_support_stations))
    return refuse_open(fmt("too little evidence: the %.0f matches from %.0f stations of B that agree with the operator's alignment have a rival as large (to choose between two sets"
                      " it needs %.0f from %.0f)",
                      support, stations, cfg.min_support, cfg.min_support_stations));
  for (std::size_t k = 0; k < n; ++k) {
    const double exact[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    agrees(&out->matches[k], f.t, exact, cfg);  // (the deviations from the set's fit, for the report)
    out->matches[k].agrees = in[k] != 0;
  }
  out->t = f.t;
  for (int k = 0; k < 9; ++k) out->cov[k] = f.cov[k];
  const AlignGap g = judge();
  if (g.chi2 > cfg.agree_chi2)
    return refuse("the operator's alignment is contradicted: the matches nearest it put B at " + pose_text(f.t, f.cov) + ", " + gap_text(g, cfg));
  out->support = support;
  out->support_stations = stations;
  out->contradicting = outside;
  s.note += fmt("; it decides (%.0f matches agree with it, %.0f of them one place, from %.0f stations of B; ", support, places, stations) +
            (tie ? "the rival set contradicts it" : "too thin without it") + "): they put B at " + pose_text(f.t, f.cov) + ", " + gap_text(g, cfg);
  out->sources.push_back(s);
  out->align_decided = out->ok = true;
  out->why.clear();
}

// Whether two of B's stations were found on A at places that agree: B laid on A by one puts the other's station where it was found (by the nearer of
// the two ways round), and their headings of T agree. Flat limits, not the drift model's: what a wrong place along a repeated texture has to miss.
inline bool places_agree(const JoinMatch& p, const JoinMatch& r, const JoinConfig& cfg) {
  if (std::fabs(geom::wrap(p.th - r.th)) > cfg.search_agree_rad) return false;
  const auto miss = [](const JoinMatch& by, const JoinMatch& of) {
    const double c = std::cos(by.th), s = std::sin(by.th), dx = of.bx - by.bx, dy = of.by - by.by;
    return std::hypot(by.ax + c * dx - s * dy - of.ax, by.ay + s * dx + c * dy - of.ay);
  };
  return std::min(miss(p, r), miss(r, p)) <= cfg.search_agree_m;
}

// The finder's settings for a join: the matcher's, the head's and the lens's height of the corrector's.
inline FindConfig search_config(const JoinConfig& cfg) {
  FindConfig fc = cfg.find;
  fc.match = cfg.corr.match;
  fc.head_ahead_m = cfg.corr.solve.head_ahead_m;
  if (cfg.corr.match.mounted) fc.cam_height_m = cfg.corr.match.mount.pivot_height_m;
  return fc;
}

// The last resort of a join with an alignment that the matches leave open (align_check's align_open): where each of B's stations was taken on A, each
// looked up on its own over the WHOLE of A (map_find.hpp: the matches of all the pairs, also those the matcher refuses, vote for one pose). The
// alignment is not told to the finder, so a place that agrees with it is evidence for it. B is placed by the largest set of places that agree with
// each other and may stand with the alignment; refused, as before, when that has too few stations or they were all found at one place, when a rival
// the alignment allows too has half as many places of its own (a wall's repeated texture shifts a run of stations together), when a rival anywhere
// is larger, or when over half of everything (the matcher's pairs too) is outside it.
inline void search_check(const JoinSide& A, const JoinSide& B, const JoinConfig& cfg, JoinTransform* out) {
  const FindConfig fc = search_config(cfg);
  std::vector<JoinMatch> places;
  for (std::size_t b = static_cast<std::size_t>(std::max(cfg.b_from, 0)); b < B.size(); ++b) {
    if (cfg.cancelled()) return;  // (refused as it was; the caller looks at the flag)
    const FindResult r = cfg.finder ? cfg.finder(A.recs, B.recs[b]) : find_on_map(A.recs, {B.recs[b]}, fc);
    ++out->searched;
    if (r.witnesses.empty() || r.score < cfg.search_min_score || r.score - r.rival_score < cfg.search_min_lead) continue;
    const Pose2 pb = B.pose(b);
    JoinMatch j;
    j.found = j.place = true;
    j.at = r.pose;
    j.a = r.witnesses.front().index;
    j.b = static_cast<int>(b);
    j.a_id = A.recs[static_cast<std::size_t>(j.a)].id;
    j.b_id = B.recs[b].id;
    j.delta = geom::wrap(r.pose.h - A.pose(static_cast<std::size_t>(j.a)).h);
    j.raw_sd_delta = j.sd_delta = cfg.search_sd_rad;
    j.raw_sd_alpha = j.sd_alpha = 1.0;
    j.inliers = static_cast<int>(r.witnesses.front().inliers);
    j.th = geom::wrap(r.pose.h - pb.h);
    camera_of(r.pose, fc.head_ahead_m, &j.ax, &j.ay);
    camera_of(pb, fc.head_ahead_m, &j.bx, &j.by);
    places.push_back(j);
  }
  const std::size_t n = places.size();
  out->places_found = static_cast<int>(n);
  const auto refuse = [&](const std::string& why) {
    const std::string more = fmt("; looked up on the whole of A, %.0f of %.0f stations of B have a place: ", n, out->searched) + why;
    out->why += more;
    out->sources.back().note += more;
  };
  std::vector<std::vector<char>> adj(n, std::vector<char>(n, 0));
  std::vector<int> all, allowed;
  std::vector<char> may(n, 0), in(n, 0);
  for (std::size_t p = 0; p < n; ++p) {
    for (std::size_t r = p + 1; r < n; ++r) adj[p][r] = adj[r][p] = places_agree(places[p], places[r], cfg) ? 1 : 0;
    may[p] = align_allows(places[p], 0.0, cfg) ? 1 : 0;
    all.push_back(static_cast<int>(p));
    if (may[p]) allowed.push_back(static_cast<int>(p));
  }
  CliqueSearch search(adj, cfg.clique_budget);
  const auto largest = [&](const std::vector<int>& among) {
    bool exact = true;
    std::vector<int> r = search.run(among, &exact);
    out->clique_exact = out->clique_exact && exact;
    return r;
  };
  const std::vector<int> set = largest(allowed);
  double spread = 0;
  for (const int p : set)
    for (const int r : set)
      spread = std::max(spread, std::hypot(places[static_cast<std::size_t>(p)].ax - places[static_cast<std::size_t>(r)].ax,
                                           places[static_cast<std::size_t>(p)].ay - places[static_cast<std::size_t>(r)].ay));
  if (static_cast<int>(set.size()) < cfg.search_min_stations)
    return refuse(fmt("%.0f agree with each other and the operator (needs %.0f)", set.size(), cfg.search_min_stations));
  if (spread < cfg.search_spread_m) return refuse(fmt("the %.0f that agree with the operator were all taken at one place", set.size()));
  for (const int k : set) in[static_cast<std::size_t>(k)] = 1;
  for (std::size_t o = 0; o < n; ++o) {
    if (in[o]) continue;
    for (int only_allowed = 0; only_allowed < (may[o] ? 2 : 1); ++only_allowed) {
      std::vector<int> nb;
      for (const int k : only_allowed == 1 ? allowed : all)
        if (adj[o][static_cast<std::size_t>(k)]) nb.push_back(k);
      std::vector<int> r = largest(nb);
      r.push_back(static_cast<int>(o));
      int shared = 0;
      for (const int k : r) shared += in[static_cast<std::size_t>(k)];
      const int own = static_cast<int>(r.size()) - shared, against = static_cast<int>(set.size()) - shared;
      if (only_allowed == 1 ? own >= std::max(2, static_cast<int>(std::ceil(cfg.ambiguous_share * against))) : own > against)
        return refuse(fmt("ambiguous: %.0f agree with each other and the operator, and a rival set has %.0f of its own against %.0f", set.size(), own, against));
    }
  }
  // The matcher's pairs that agree with every one of these places stay in the join (the largest set of them that agree with each other), the rest are
  // outside.
  const Chain ca = make_chain(A, cfg), cb = make_chain(B, cfg);
  const std::size_t m = out->matches.size();
  std::vector<Claim> claims;
  std::vector<std::vector<char>> madj(m, std::vector<char>(m, 0));
  std::vector<int> stay;
  for (std::size_t k = 0; k < m; ++k) {
    claims.push_back(match_claim(out->matches[k], k, cfg));
    double q = 0;
    bool ok = true;
    for (const int p : set) {
      // (claims_agree walks A's chain from the claim's station; the place is the found one, off it by at most a few decimetres)
      ok = ok && claims_agree(claims[k], match_claim(places[static_cast<std::size_t>(p)], 0, cfg), ca, cb, cfg, &q);
    }
    if (ok) stay.push_back(static_cast<int>(k));
    for (std::size_t l = 0; l < k; ++l) madj[k][l] = madj[l][k] = claims_agree(claims[k], claims[l], ca, cb, cfg, &q) ? 1 : 0;
  }
  CliqueSearch msearch(madj, cfg.clique_budget);
  bool exact = true;
  const std::vector<int> kept = msearch.run(stay, &exact);
  out->clique_exact = out->clique_exact && exact;
  const int support = static_cast<int>(set.size() + kept.size()), total = static_cast<int>(n + m);
  if (static_cast<double>(m - kept.size()) > cfg.max_outlier_share * static_cast<double>(m + set.size()))
    return refuse(fmt("%.0f of the matcher's %.0f pairs contradict the %.0f that agree with the operator", m - kept.size(), m, set.size()));
  const Fit f = fit(places, set, cfg);
  if (!f.ok || std::sqrt(std::max(f.cov[0], f.cov[4])) > cfg.max_sd_m || std::sqrt(f.cov[8]) > cfg.max_sd_rad)
    return refuse(fmt("the %.0f that agree with the operator do not place B closely enough", set.size()));
  std::vector<JoinMatch> matches = out->matches;
  for (std::size_t k = 0; k < m; ++k) matches[k].agrees = std::find(kept.begin(), kept.end(), static_cast<int>(k)) != kept.end();
  for (std::size_t k = 0; k < n; ++k) {
    matches.push_back(places[k]);
    matches.back().agrees = in[k] != 0;
  }
  for (JoinMatch& j : matches) {  // (the deviations from the set's fit, for the report)
    const double none[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    const bool in_set = j.agrees;
    agrees(&j, f.t, none, cfg);
    j.agrees = in_set;
  }
  double px = 0, py = 0;
  overlap_middle(matches, &px, &py);
  const AlignGap g = align_gap(f.t, f.cov, px, py, cfg);
  if (g.chi2 > cfg.agree_chi2) return refuse("together they put B " + gap_text(g, cfg));
  std::vector<int> bs;
  for (const JoinMatch& j : matches)
    if (j.agrees) bs.push_back(j.b);
  std::sort(bs.begin(), bs.end());
  out->matches = std::move(matches);
  out->t = f.t;
  for (int k = 0; k < 9; ++k) out->cov[k] = f.cov[k];
  out->align_px = px;
  out->align_py = py;
  out->align_dev_m = g.m;
  out->align_dev_rad = g.rad;
  out->align_chi2 = g.chi2;
  out->support = support;
  out->support_stations = static_cast<int>(std::unique(bs.begin(), bs.end()) - bs.begin());
  out->contradicting = total - support;
  out->places_used = static_cast<int>(set.size());
  out->sources.back().note += fmt("; looked up on the whole of A, %.0f of %.0f stations of B have a place, and %.0f agree with each other and the operator (%.0f of the"
                                  " matcher's pairs with them): they put B at ",
                                  n, out->searched, set.size(), kept.size()) +
                              pose_text(f.t, f.cov) + ", " + gap_text(g, cfg);
  out->align_decided = out->ok = true;
  out->align_open = false;
  out->why.clear();
}

}  // namespace join_detail

// Step 1: the transform from B's frame to A's, or the refusal and why. `match`: the matcher (Corrector::MatchFn's signature; null: match_pair with
// cfg.corr.match), called as match(A's station, B's station, has_odo, odo_delta, odo_dx, odo_dy).
inline JoinTransform estimate_join(const JoinSide& A, const JoinSide& B, const JoinConfig& cfg, Corrector::MatchFn match = nullptr) {
  JoinTransform out = join_detail::estimate_evidence(A, B, cfg, std::move(match));
  if (cfg.align && !cfg.cancelled()) join_detail::align_check(A, B, cfg, &out);
  if (cfg.align_search && out.align_open && !cfg.cancelled()) join_detail::search_check(A, B, cfg, &out);
  return out;
}

// What the join did.
struct JoinResult {  // NOLINT(clang-analyzer-optin.performance.Padding): one per join, its fields grouped by what they say
  bool ok = false;
  std::string why;
  std::string out_id;
  std::size_t stations_a = 0, stations_b = 0, keyframes = 0, tiles = 0, surface_tiles = 0, stuck_tiles = 0, off_limits = 0;
  int inter_edges = 0, inter_rejected = 0, iterations = 0;
  double cost_before = 0, cost_after = 0;
  double max_move_a_m = 0, max_move_b_m = 0;  // how far the solve moved A's stations from where they were saved, and B's from T o saved
  bool home = false, frame_is_b = false;      // the joined map's home, and whether it is in B's frame (B had home, A had not)
  std::uint64_t cells_both = 0;               // cells both maps had something in
  // Of the cells where one map is occupied (log-odds at least 8, the planner's occupied_min): how many the other also has occupied, and how many it
  // has free (at most -8). A measure of how well the two maps lie on each other (a wall of one on the free floor of the other is a conflict).
  std::uint64_t occ_agree = 0, occ_conflict = 0;
  // pairwise: the inter-map matches the matcher's placement gate checked against the first solve, and refused (left out of the second)
  int gate_checked = 0, gate_refused = 0;
  int gate_direction_only = 0;  // ... and those whose heading passes and whose (unused) direction misses the estimate's place by over 0.4 m
  double origin_b_x = 0, origin_b_y = 0, origin_b_h = 0;  // B's origin in A's origin's frame after the solve
  double home_chi2 = 0;                                  // the home edge's chi-square after the solve (both begun on home)
  double align_dev_m = 0, align_dev_rad = 0, align_chi2 = 0;  // B after the solve against the operator's alignment, where the maps overlap (JoinTransform align_px, align_py)
  // The walls (cells of at least JoinConfig wall_min) of each map as re-drawn into the joined frame: how many, and the share of B's that
  // lie within 7.5 cm and 10 cm of one of A's; the same for B pasted by T alone (A as saved); and for the joined B shifted 0.25 m four ways (the
  // share by chance at a wrong alignment: what says whether the measure can see an alignment at all).
  std::uint64_t walls_a = 0, walls_b = 0;
  double wall_near_075 = 0, wall_near_10 = 0, pasted_near_075 = 0, pasted_near_10 = 0, shifted_near_10 = 0;
  // The joined map's last pose (where the rover was at the newer map's save, or B's with JoinConfig last_from_b) in the joined frame, carried by the
  // correction of that map's station nearest it; also with a dry run. The same map's rest record (rest_check.hpp), when it has one for the revision
  // read: its pose's covariance (has_last_var), and, written, the joined map's rest record for its revision with the pose carried the same way and
  // the transform's covariance added (rest_carried; rest_why says why not). The frame is the same picture: the view check of the next start
  // compares it as it would have for that map.
  bool has_last = false, last_from_b = false;
  Pose2 last;
  double last_lever_m = 0;  // how far the last pose is from its own map's origin: a heading error of the transform moves it by this much a radian
  std::uint64_t last_seq = 0;  // the revision of that map the join read
  bool has_last_var = false;
  double last_var[3] = {0, 0, 0};
  bool rest_carried = false;
  std::string rest_why;
};

namespace join_detail {

struct Warp {  // one map's cells into the joined map's frame
  std::vector<Pose2> joined;   // the stations' joined poses, the joined map's frame
  std::vector<Pose2> back;     // per station: saved o joined^-1 (the joined frame to the map's own)
  Pose2 whole_back;            // with no station: the one transform back
  const TileGrid* layer[3] = {nullptr, nullptr, nullptr};

  // The map's own place of a point of the joined frame: the nearest stations' corrections, blended.
  void to_source(double qx, double qy, int nearest, double soft2, double* px, double* py) const {
    if (joined.empty()) {
      const double c = std::cos(whole_back.h), s = std::sin(whole_back.h);
      *px = whole_back.x + c * qx - s * qy;
      *py = whole_back.y + s * qx + c * qy;
      return;
    }
    int idx[8];
    double d2[8];
    int got = 0;
    const int want = std::min(std::max(nearest, 1), 8);
    for (std::size_t k = 0; k < joined.size(); ++k) {
      const double dx = joined[k].x - qx, dy = joined[k].y - qy, e = dx * dx + dy * dy;
      if (got < want) {
        idx[got] = static_cast<int>(k);
        d2[got] = e;
        ++got;
      } else {
        int worst = 0;
        for (int i = 1; i < got; ++i)
          if (d2[i] > d2[worst]) worst = i;
        if (e >= d2[worst]) continue;
        idx[worst] = static_cast<int>(k);
        d2[worst] = e;
      }
    }
    double sx = 0, sy = 0, sw = 0;
    for (int i = 0; i < got; ++i) {
      const Pose2& b = back[static_cast<std::size_t>(idx[i])];
      const double c = std::cos(b.h), s = std::sin(b.h), w = 1.0 / (d2[i] + soft2);
      sx += w * (b.x + c * qx - s * qy);
      sy += w * (b.y + s * qx + c * qy);
      sw += w;
    }
    *px = sx / sw;
    *py = sy / sw;
  }
};

using Tile = std::array<std::int8_t, TileGrid::kTileCells>;
using Tiles = std::map<std::pair<int, int>, Tile>;

inline void put(Tiles* t, int cx, int cy, std::int8_t v) {
  Tile& tile = (*t)[{TileGrid::tile_of(cx), TileGrid::tile_of(cy)}];  // (a new tile is all zero: unknown)
  tile[static_cast<std::size_t>(TileGrid::in_tile(cy)) * TileGrid::kTileSide + static_cast<std::size_t>(TileGrid::in_tile(cx))] = v;
}

inline std::vector<MapStore::TileRef> refs(const Tiles& t) {
  std::vector<MapStore::TileRef> out;
  for (const auto& kv : t) out.push_back(MapStore::TileRef{kv.first.first, kv.first.second, 1, kv.second.data()});
  return out;
}

// The share of the points (shifted by dx, dy) with a cell of `ref` (its centre) within tol.
inline double near_share(const std::set<std::pair<int, int>>& ref, const std::vector<std::array<double, 2>>& pts, double cell, double tol, double dx, double dy) {
  if (pts.empty()) return 0;
  const int r = static_cast<int>(std::ceil(tol / cell)) + 1;
  std::size_t good = 0;
  for (const std::array<double, 2>& p : pts) {
    const double x = p[0] + dx, y = p[1] + dy;
    const int cx = static_cast<int>(std::floor(x / cell)), cy = static_cast<int>(std::floor(y / cell));
    bool hit = false;
    for (int j = -r; j <= r && !hit; ++j)
      for (int i = -r; i <= r && !hit; ++i)
        if (ref.count({cx + i, cy + j}) != 0 && std::hypot((cx + i + 0.5) * cell - x, (cy + j + 0.5) * cell - y) <= tol) hit = true;
    good += hit ? 1 : 0;
  }
  return static_cast<double>(good) / static_cast<double>(pts.size());
}

inline bool copy_file_bytes(const std::string& from, std::vector<unsigned char>* bytes) { return map_dir_detail::read_whole(from, bytes, std::size_t{64} << 20); }

}  // namespace join_detail

// Step 2: A and B joined by T into a new map <out_root>/<out_id> (which must not exist). `name`: the saved map's name ("" none). `now_wall_ns`:
// the revision's time. A and B are only read. out_root "": a dry run (nothing written; every check and measure made).
inline JoinResult join_maps(const JoinSide& A, const JoinSide& B, const JoinTransform& T, const JoinConfig& cfg, const std::string& out_root, const std::string& out_id,
                            const std::string& name, std::int64_t now_wall_ns) {
  using namespace join_detail;
  JoinResult res;
  res.out_id = out_id;
  if (!T.ok) {
    res.why = "no transform: " + T.why;
    return res;
  }
  const bool dry = out_root.empty();  // everything but the writing: the solve, the gate, the home's check, the grid re-drawn and measured
  // (Two maps of different mounts are written as one: each station keeps its own mount, map_dir.hpp StationRow mount_id.)
  if (!dry && !valid_map_id(out_id)) {
    res.why = "not a usable map id: " + out_id;
    return res;
  }
  if (!dry && map_dir_detail::is_dir(out_root + "/" + out_id)) {
    res.why = out_root + "/" + out_id + " exists already: a join writes a new map";
    return res;
  }
  if (std::fabs(static_cast<double>(A.map.info.cell_m) - static_cast<double>(B.map.info.cell_m)) > 1e-6) {
    res.why = fmt("the maps' cells differ (%.3f m and %.3f m)", static_cast<double>(A.map.info.cell_m), static_cast<double>(B.map.info.cell_m));
    return res;
  }
  const std::size_t na = A.size(), nb = B.size();
  res.stations_a = na;
  res.stations_b = nb;

  // ---- the graph: both maps' stations, their own edges, the inter-map edges; solved once (pairwise: again without the matches the matcher's
  //      own placement gate refuses against the first solve's estimate) ----
  graph::PoseGraph g;
  std::vector<Pose2> placed;  // where each node started: A's saved, T o B's saved
  for (std::size_t k = 0; k < na; ++k) placed.push_back(A.pose(k));
  for (std::size_t k = 0; k < nb; ++k) placed.push_back(compose(T.t, B.pose(k)));
  struct Inter {
    int edge;
    int a, b;  // node indices
    bool match;
    const JoinMatch* m;
  };
  std::vector<Inter> inter;
  std::vector<char> gated(T.matches.size(), 0);
  std::vector<Pose2> joined = placed;
  int home_edge = -1;
  for (int pass = 0; pass < 2; ++pass) {
    g = graph::PoseGraph();
    inter.clear();
    home_edge = -1;
    for (std::size_t k = 0; k < placed.size(); ++k)
      g.add_node(placed[k].x, placed[k].y, placed[k].h, k < na ? A.map.info.stations[k].id : B.map.info.stations[k - na].id);
    const auto own_edges = [&](const JoinSide& M, int base) {
      for (std::size_t k = 1; k < M.size(); ++k) {
        const StationRow& row = M.map.info.stations[k];
        double cov[9] = {0.0004, 0, 0, 0, 0.0004, 0, 0, 0, 0.000025};  // (corrector.hpp restore_station's, for a manifest with no leg)
        if (cfg.pairwise) {
          leg_noise(M, k, cfg, cov);  // the drift the pairwise test allowed: the graph may bend each map as much
        } else {
          if (row.has_odom)
            for (int c = 0; c < 9; ++c) cov[c] = row.leg_cov[c];
          cov[0] = std::max(cov[0], cfg.corr.odo_sd_floor_m * cfg.corr.odo_sd_floor_m);
          cov[4] = std::max(cov[4], cfg.corr.odo_sd_floor_m * cfg.corr.odo_sd_floor_m);
          cov[8] = std::max(cov[8], cfg.corr.odo_sd_floor_rad * cfg.corr.odo_sd_floor_rad);
        }
        const Pose2 leg = between(M.pose(k - 1), M.pose(k));
        g.add_odometry(base + static_cast<int>(k) - 1, base + static_cast<int>(k), leg.x, leg.y, leg.h, cov);
      }
      for (const MatchRow& m : M.map.info.matches) {
        if (m.rejected || m.i >= M.size() || m.j >= M.size()) continue;
        g.add_match(base + static_cast<int>(m.i), base + static_cast<int>(m.j), m.delta, m.sd_delta, m.has_dir, m.alpha, m.sd_alpha, m.tag);
      }
    };
    own_edges(A, 0);
    own_edges(B, static_cast<int>(na));
    const auto pose_edge = [&](int a, int b, const JoinSource& s, double extra_m, double extra_rad) {  // a full relative pose from the source's T
      const Pose2 pa = A.pose(static_cast<std::size_t>(a)), pb = compose(s.t, B.pose(static_cast<std::size_t>(b)));
      const Pose2 z = between(pa, pb);
      const double* ca = A.map.stations[static_cast<std::size_t>(a)]->cov;
      const double* cb = B.map.stations[static_cast<std::size_t>(b)]->cov;
      double cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
      const Pose2 bb = B.pose(static_cast<std::size_t>(b));
      const double r2 = bb.x * bb.x + bb.y * bb.y;  // T's heading moves b by its distance from B's origin
      const double vxy = 0.5 * (s.cov[0] + s.cov[4]) + extra_m * extra_m + std::max(ca[0], ca[4]) + std::max(cb[0], cb[4]) + s.cov[8] * r2;
      cov[0] = cov[4] = vxy;
      cov[8] = s.cov[8] + extra_rad * extra_rad + ca[8] + cb[8];
      inter.push_back({g.add_odometry(a, static_cast<int>(na) + b, z.x, z.y, z.h, cov), a, static_cast<int>(na) + b, false, nullptr});
    };
    if (na > 0 && nb > 0) {
      for (const JoinSource& s : T.sources) {
        if (!s.usable) continue;
        if (s.kind == "home") {
          pose_edge(0, 0, s, 0, 0);
          home_edge = inter.back().edge;
        }
        if (s.kind == "hand-over") {
          const Pose2 last{A.map.info.last_x, A.map.info.last_y, A.map.info.last_heading};
          const Pose2 leg = between(A.pose(na - 1), last);
          pose_edge(static_cast<int>(na) - 1, 0, s, cfg.corr.odo_m_per_m * std::hypot(leg.x, leg.y),
                    std::hypot(cfg.corr.odo_rad_per_leg, cfg.corr.odo_rad_per_rad * leg.h));
        }
        if (s.kind == "operator") {  // (used unchecked: else it has no weight) between B's first station and the station of A nearest it
          const Pose2 b0 = compose(s.t, B.pose(0));
          std::size_t best = 0;
          for (std::size_t k = 1; k < na; ++k)
            if (std::hypot(A.pose(k).x - b0.x, A.pose(k).y - b0.y) < std::hypot(A.pose(best).x - b0.x, A.pose(best).y - b0.y)) best = k;
          pose_edge(static_cast<int>(best), 0, s, 0, 0);
        }
      }
      for (std::size_t k = 0; k < T.matches.size(); ++k) {
        const JoinMatch& m = T.matches[k];
        if (!m.agrees || gated[k]) continue;
        const int nbj = static_cast<int>(na) + m.b;
        if (m.found) {  // where B's station stood from a's: a place, not only a heading
          const Pose2 z = between(A.pose(static_cast<std::size_t>(m.a)), m.at);
          const double v = cfg.place_sd_m * cfg.place_sd_m, cov[9] = {v, 0, 0, 0, v, 0, 0, 0, m.sd_delta * m.sd_delta};
          inter.push_back({g.add_odometry(m.a, nbj, z.x, z.y, z.h, cov), m.a, nbj, true, &m});
          continue;
        }
        const Pose2 pa = placed[static_cast<std::size_t>(m.a)], pb = placed[static_cast<std::size_t>(nbj)];
        const bool dir = m.dir && std::hypot(pa.x - pb.x, pa.y - pb.y) >= cfg.corr.min_baseline_m;
        const int e = g.add_match(m.a, nbj, m.delta, m.sd_delta, dir, m.alpha, m.sd_alpha, m.a_id << 16 | (m.b_id & 0xffffu), m.place ? cfg.place_sd_m : 0.0);
        inter.push_back({e, m.a, nbj, true, &m});
      }
    }
    res.inter_edges = static_cast<int>(inter.size());
    res.inter_rejected = 0;
    joined = placed;
    if (!placed.empty() && g.edges().size() > 0) {
      const graph::SolveStats st = g.solve(cfg.corr.solve);
      res.iterations = st.iterations;
      res.cost_before = st.cost_before;
      res.cost_after = st.cost_after;
      if (!st.ok) {
        res.why = "the joined graph did not solve";
        return res;
      }
      res.max_move_a_m = res.max_move_b_m = 0;
      for (std::size_t k = 0; k < placed.size(); ++k) {
        const graph::Node& n = g.nodes()[k];
        joined[k] = {n.x, n.y, n.h};
        const double mv = std::hypot(n.x - placed[k].x, n.y - placed[k].y);
        (k < na ? res.max_move_a_m : res.max_move_b_m) = std::max(k < na ? res.max_move_a_m : res.max_move_b_m, mv);
      }
      int match_edges = 0;
      for (const Inter& e : inter) {
        if (!e.match) continue;
        ++match_edges;
        if (g.edges()[static_cast<std::size_t>(e.edge)].rejected) ++res.inter_rejected;
      }
      if (match_edges > 0 && res.inter_rejected == match_edges && res.inter_edges == match_edges) {
        res.why = fmt("the joined graph rejected every one of the %.0f inter-map match edges", match_edges);
        return res;
      }
    }
    if (!cfg.pairwise || pass == 1) break;
    // The matcher's own placement gate (#45, station_match.hpp odometry_disagrees) now that there is an estimate: each inter-map match against
    // where the solve put its two stations, at the gate's floors (8 deg; 0.4 m off the claimed direction's ray). It gates the claims the join
    // uses: the heading, and the direction only with use_directions. (The direction part on its own is counted, not used: the joined estimate's
    // places far from the one-place matches are not good to 0.4 m, and the join does not use the direction.)
    const StationMatchParams gate = join_gate_params(cfg);
    int set = 0;
    for (const Inter& e : inter) {
      if (!e.match) continue;
      ++set;
      const JoinMatch& m = *e.m;
      const Pose2 rel = between(joined[static_cast<std::size_t>(e.a)], joined[static_cast<std::size_t>(e.b)]);
      geom::TwoView tv;
      tv.ok = true;
      tv.delta = m.delta;
      tv.sd_delta = m.raw_sd_delta;
      tv.translation = m.translation;
      tv.alpha = m.alpha;
      tv.sd_alpha = m.raw_sd_alpha;
      const double c = std::cos(rel.h), s = std::sin(rel.h), h = cfg.corr.match.sweep.head_ahead_m;
      const char* w = odometry_disagrees(tv, gate, rel.h, rel.x + (c - 1.0) * h, rel.y + s * h, 0.0, 0.0);
      const bool by_heading = w[0] == 'h';
      if (w[0] != '\0' && !by_heading) ++res.gate_direction_only;
      if (by_heading || (w[0] != '\0' && m.dir)) {
        gated[static_cast<std::size_t>(&m - T.matches.data())] = 1;
        ++res.gate_refused;
      }
    }
    res.gate_checked = set;
    if (res.gate_refused == 0) break;
    if (res.gate_refused > cfg.max_outlier_share * set) {
      res.why = fmt("the matcher's placement gate refuses %.0f of the %.0f inter-map matches against the joined estimate", res.gate_refused, set);
      return res;
    }
  }
  // The home against the rest after the solve: one claim against one match passes the pairwise test more easily than against all of them (a home
  // 0.5 m wrong is within 3.4 sd of one one-place match), so the solved home edge's chi-square must be within agree_chi2 too.
  if (home_edge >= 0) {
    const double c = g.edges()[static_cast<std::size_t>(home_edge)].chi;
    res.home_chi2 = c * c;
    if (cfg.pairwise && res.home_chi2 > cfg.agree_chi2) {
      res.why = fmt("the evidence disagrees: after the solve the home edge's chi-square is %.1f (the limit %.1f): the matches pull B's origin away from A's", res.home_chi2,
                    cfg.agree_chi2);
      return res;
    }
  }
  // The operator's alignment after the solve: the graph bends B, so where it lies in the overlap (its station nearest there) must still be where the
  // operator put it.
  if (T.align && na > 0 && nb > 0) {
    std::size_t best = 0;
    for (std::size_t k = 1; k < nb; ++k)
      if (std::hypot(B.pose(k).x - T.align_px, B.pose(k).y - T.align_py) < std::hypot(B.pose(best).x - T.align_px, B.pose(best).y - T.align_py)) best = k;
    const AlignGap gap = align_gap(compose(joined[na + best], inverse(B.pose(best))), T.cov, T.align_px, T.align_py, cfg);
    res.align_dev_m = gap.m;
    res.align_dev_rad = gap.rad;
    res.align_chi2 = gap.chi2;
    if (gap.chi2 > cfg.agree_chi2) {
      res.why = "the evidence contradicts the operator's alignment: after the solve B lies " + gap_text(gap, cfg);
      return res;
    }
  }
  // where B's origin landed against A's (the home's statement when both were begun on it; a check of the join when the home was left out)
  if (na > 0 && nb > 0) {
    const Pose2 oa = compose(joined[0], inverse(A.pose(0))), ob = compose(joined[na], inverse(B.pose(0)));
    const Pose2 d = between(oa, ob);
    res.origin_b_x = d.x;
    res.origin_b_y = d.y;
    res.origin_b_h = d.h;
  }

  // ---- the joined map's frame: A's, or B's when only B was begun on the home marker ----
  Pose2 G;  // joined (A's frame) -> the output frame
  res.home = A.home() || B.home();
  if (!A.home() && B.home()) {
    res.frame_is_b = true;
    // B's origin in the joined frame: through the station of B nearest it (its correction), or T alone
    Pose2 origin = T.t;
    if (nb > 0) {
      std::size_t best = 0;
      for (std::size_t k = 1; k < nb; ++k)
        if (std::hypot(B.pose(k).x, B.pose(k).y) < std::hypot(B.pose(best).x, B.pose(best).y)) best = k;
      origin = compose(joined[na + best], inverse(B.pose(best)));
    }
    G = inverse(origin);
  }
  std::vector<Pose2> out_pose(joined.size());
  for (std::size_t k = 0; k < joined.size(); ++k) out_pose[k] = compose(G, joined[k]);
  const Pose2 frame_a = G, frame_b = compose(G, T.t);  // each map's own frame into the output's (the objects' measured poses)

  // ---- the warps and the grid re-drawn ----
  Warp wa, wb;
  for (std::size_t k = 0; k < na; ++k) {
    wa.joined.push_back(out_pose[k]);
    wa.back.push_back(compose(A.pose(k), inverse(out_pose[k])));
  }
  for (std::size_t k = 0; k < nb; ++k) {
    wb.joined.push_back(out_pose[na + k]);
    wb.back.push_back(compose(B.pose(k), inverse(out_pose[na + k])));
  }
  wa.whole_back = inverse(frame_a);
  wb.whole_back = inverse(frame_b);
  wa.layer[0] = A.map.grid.get();
  wa.layer[1] = A.map.surface.get();
  wa.layer[2] = A.map.stuck.get();
  wb.layer[0] = B.map.grid.get();
  wb.layer[1] = B.map.surface.get();
  wb.layer[2] = B.map.stuck.get();
  const double cell = static_cast<double>(A.map.info.cell_m);
  // the region: every source tile's corners carried forward (by the inverse of the nearest back-warp: the station's own correction)
  double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
  const auto forward = [&](const JoinSide& M, const Warp& w, const Pose2& whole, double sx, double sy) {
    Pose2 f = whole;
    if (M.size() > 0) {
      std::size_t best = 0;
      double bd = 1e300;
      for (std::size_t k = 0; k < M.size(); ++k) {
        const double d = std::hypot(M.pose(k).x - sx, M.pose(k).y - sy);
        if (d < bd) {
          bd = d;
          best = k;
        }
      }
      f = inverse(w.back[best]);
    }
    const Pose2 q = compose(f, Pose2{sx, sy, 0});
    x0 = std::min(x0, q.x);
    y0 = std::min(y0, q.y);
    x1 = std::max(x1, q.x);
    y1 = std::max(y1, q.y);
  };
  for (int side = 0; side < 2; ++side) {
    const JoinSide& M = side == 0 ? A : B;
    const Warp& w = side == 0 ? wa : wb;
    for (int l = 0; l < 3; ++l) {
      if (w.layer[l] == nullptr) continue;
      w.layer[l]->for_each_tile([&](int tx, int ty, const std::int8_t*) {
        const double ex = static_cast<double>(tx) * TileGrid::kTileSide * cell, ey = static_cast<double>(ty) * TileGrid::kTileSide * cell;
        const double span = TileGrid::kTileSide * cell;
        for (int cx = 0; cx < 2; ++cx)
          for (int cy = 0; cy < 2; ++cy) forward(M, w, side == 0 ? frame_a : frame_b, ex + cx * span, ey + cy * span);
      });
    }
  }
  Tiles occ, surf, stuck;
  std::set<std::pair<int, int>> wall_a;     // A's walls re-drawn (cells of the joined frame)
  std::vector<std::array<double, 2>> wall_b;  // B's (the cells' centres)
  if (x0 <= x1) {
    const int cx0 = TileGrid::cell_of(static_cast<float>(x0), A.map.info.cell_m) - 10, cx1 = TileGrid::cell_of(static_cast<float>(x1), A.map.info.cell_m) + 10;
    const int cy0 = TileGrid::cell_of(static_cast<float>(y0), A.map.info.cell_m) - 10, cy1 = TileGrid::cell_of(static_cast<float>(y1), A.map.info.cell_m) + 10;
    if (static_cast<double>(cx1 - cx0) * static_cast<double>(cy1 - cy0) > 4e7) {
      res.why = fmt("the joined map would be %.0f by %.0f cells: too large", cx1 - cx0, cy1 - cy0);
      return res;
    }
    const double soft2 = cfg.warp_soft_m * cfg.warp_soft_m;
    for (int cy = cy0; cy <= cy1; ++cy) {
      if (cfg.cancelled()) {
        res.why = "cancelled";
        return res;
      }
      for (int cx = cx0; cx <= cx1; ++cx) {
        const double qx = (cx + 0.5) * cell, qy = (cy + 0.5) * cell;
        int v[2][3] = {{0, 0, 0}, {0, 0, 0}};
        for (int side = 0; side < 2; ++side) {
          const Warp& w = side == 0 ? wa : wb;
          if (w.layer[0] == nullptr && w.layer[1] == nullptr && w.layer[2] == nullptr) continue;
          double px = 0, py = 0;
          w.to_source(qx, qy, cfg.warp_nearest, soft2, &px, &py);
          const int sx = static_cast<int>(std::floor(px / cell)), sy = static_cast<int>(std::floor(py / cell));
          for (int l = 0; l < 3; ++l)
            if (w.layer[l] != nullptr) v[side][l] = w.layer[l]->get(sx, sy) + 0;  // (arithmetic promotes the signed byte; a plain int = int8_t trips bugprone-signed-char-misuse)
        }
        if (v[0][0] != 0 && v[1][0] != 0) ++res.cells_both;
        if (v[0][0] >= cfg.wall_min) wall_a.insert({cx, cy});
        if (v[1][0] >= cfg.wall_min) wall_b.push_back({(cx + 0.5) * cell, (cy + 0.5) * cell});
        if (v[0][0] >= 8 || v[1][0] >= 8) {
          if (v[0][0] >= 8 && v[1][0] >= 8) ++res.occ_agree;
          else if (v[0][0] <= -8 || v[1][0] <= -8) ++res.occ_conflict;
        }
        const int o = std::min(cfg.clamp_hi, std::max(cfg.clamp_lo, v[0][0] + v[1][0]));
        if (o != 0) put(&occ, cx, cy, static_cast<std::int8_t>(o));
        const int sa = v[0][1], sb = v[1][1];
        const int so = sa != 0 && sb != 0 ? static_cast<int>(std::lround(0.5 * (sa + sb))) : (sa != 0 ? sa : sb);
        if (so != 0) put(&surf, cx, cy, static_cast<std::int8_t>(so));
        const int ko = std::max(v[0][2], v[1][2]);
        if (ko != 0) put(&stuck, cx, cy, static_cast<std::int8_t>(ko));
      }
    }
  }
  {  // the walls' agreement (JoinResult walls_*)
    res.walls_a = wall_a.size();
    res.walls_b = wall_b.size();
    res.wall_near_075 = near_share(wall_a, wall_b, cell, 0.075, 0, 0);
    res.wall_near_10 = near_share(wall_a, wall_b, cell, 0.10, 0, 0);
    const double sh = 0.25;
    res.shifted_near_10 = 0.25 * (near_share(wall_a, wall_b, cell, 0.10, sh, 0) + near_share(wall_a, wall_b, cell, 0.10, -sh, 0) +
                                  near_share(wall_a, wall_b, cell, 0.10, 0, sh) + near_share(wall_a, wall_b, cell, 0.10, 0, -sh));
    std::set<std::pair<int, int>> pa;  // pasted: A as saved, B by T alone
    std::vector<std::array<double, 2>> pb;
    const auto walls_of = [&](const TileGrid* gr, const std::function<void(int, int)>& fn) {
      if (gr == nullptr) return;
      gr->for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
        for (int j = 0; j < TileGrid::kTileSide; ++j)
          for (int i = 0; i < TileGrid::kTileSide; ++i)
            if (cells[j * TileGrid::kTileSide + i] >= cfg.wall_min) fn(tx * TileGrid::kTileSide + i, ty * TileGrid::kTileSide + j);
      });
    };
    walls_of(A.map.grid.get(), [&](int cx, int cy) { pa.insert({cx, cy}); });
    walls_of(B.map.grid.get(), [&](int cx, int cy) {
      const Pose2 q = compose(T.t, Pose2{(cx + 0.5) * cell, (cy + 0.5) * cell, 0});
      pb.push_back({q.x, q.y});
    });
    res.pasted_near_075 = near_share(pa, pb, cell, 0.075, 0, 0);
    res.pasted_near_10 = near_share(pa, pb, cell, 0.10, 0, 0);
  }
  res.tiles = occ.size();
  res.surface_tiles = surf.size();
  res.stuck_tiles = stuck.size();

  // ---- the off-limits rectangles: each moved with the station nearest it, its bounding box ----
  OffLimits off;
  bool any_off = false;
  for (int side = 0; side < 2; ++side) {
    const JoinSide& M = side == 0 ? A : B;
    const Warp& w = side == 0 ? wa : wb;
    if (!M.map.info.has_off_limits) continue;
    any_off = true;
    OffLimits src;
    if (!src.from_text(M.map.info.off_limits_text)) continue;
    for (std::size_t i = 0; i < src.size(); ++i) {
      const OffRect& r = src.at(i);
      const double mx = 0.5 * (r.x0 + r.x1), my = 0.5 * (r.y0 + r.y1);
      Pose2 f = side == 0 ? frame_a : frame_b;
      if (M.size() > 0) {
        std::size_t best = 0;
        for (std::size_t k = 1; k < M.size(); ++k)
          if (std::hypot(M.pose(k).x - mx, M.pose(k).y - my) < std::hypot(M.pose(best).x - mx, M.pose(best).y - my)) best = k;
        f = inverse(w.back[best]);
      }
      double bx0 = 1e300, by0 = 1e300, bx1 = -1e300, by1 = -1e300;
      for (int c = 0; c < 4; ++c) {
        const Pose2 q = compose(f, Pose2{c & 1 ? r.x1 : r.x0, c & 2 ? r.y1 : r.y0, 0});
        bx0 = std::min(bx0, q.x);
        by0 = std::min(by0, q.y);
        bx1 = std::max(bx1, q.x);
        by1 = std::max(by1, q.y);
      }
      if (off.add(bx0, by0, bx1, by1) != 0) ++res.off_limits;
    }
  }

  // ---- the last pose: the newer map's (B's with last_from_b), carried by its nearest station; that map's rest record beside it ----
  const bool last_b = cfg.last_from_b || B.map.info.saved_wall_ns >= A.map.info.saved_wall_ns;
  const JoinSide& LM = last_b ? B : A;
  const auto carry = [&](const Pose2& p) {
    const Warp& w = last_b ? wb : wa;
    Pose2 f = last_b ? frame_b : frame_a;
    if (LM.size() > 0) {
      std::size_t best = 0;
      for (std::size_t k = 1; k < LM.size(); ++k)
        if (std::hypot(LM.pose(k).x - p.x, LM.pose(k).y - p.y) < std::hypot(LM.pose(best).x - p.x, LM.pose(best).y - p.y)) best = k;
      f = inverse(w.back[best]);
    }
    return compose(f, p);
  };
  if (LM.map.info.have_last_pose) {
    res.has_last = true;
    res.last_from_b = last_b;
    res.last = carry(Pose2{LM.map.info.last_x, LM.map.info.last_y, LM.map.info.last_heading});
    res.last_lever_m = std::hypot(LM.map.info.last_x, LM.map.info.last_y);
  }
  res.last_seq = LM.map.info.seq;
  RestRecord rest;
  std::vector<unsigned char> rest_jpeg;
  const bool have_rest = !LM.root.empty() && load_rest_record(LM.root + "/" + LM.id, LM.map.info.seq, &rest, &rest_jpeg, &res.rest_why);
  if (have_rest) {
    res.has_last_var = true;
    res.last_var[0] = rest.var_x;
    res.last_var[1] = rest.var_y;
    res.last_var[2] = rest.var_h;
  }

  if (dry) {
    res.ok = true;
    return res;
  }
  // ---- the objects and the revision ----
  MapDir md(out_root, out_id);
  std::uint64_t seq = 0;
  if (!md.open(&seq)) {
    res.why = md.error();
    return res;
  }
  RevisionInfo info;
  info.seq = seq;
  info.map_revision = 1;
  info.saved_wall_ns = now_wall_ns;
  info.clean = false;
  info.cell_m = A.map.info.cell_m;
  info.has_home = true;
  info.home_marker = res.home;
  // The joined map's own mount is A's (without corr_for_mount: A's manifest's lines as they are); every station keeps the one it was taken with
  // (B's of another mount, and either map's other mounts, are the joined map's other mounts: map_dir.hpp mount_id_for).
  info.mount = cfg.corr_for_mount ? A.mount : A.map.info.mount;
  std::uint32_t st_off = 0, kf_off = 0;
  for (const StationRow& r : A.map.info.stations) st_off = std::max(st_off, r.id + 1);
  for (const KeyframeRow& r : A.map.info.keyframes) kf_off = std::max(kf_off, r.id + 1);
  for (int side = 0; side < 2; ++side) {
    const JoinSide& M = side == 0 ? A : B;
    const std::size_t base = side == 0 ? 0 : na;
    const std::uint32_t sid_off = side == 0 ? 0 : st_off, kid_off = side == 0 ? 0 : kf_off;
    const Pose2 frame = side == 0 ? frame_a : frame_b;
    const std::string src = M.root + "/" + M.id;
    std::map<std::uint32_t, const KeyframeRow*> kfrows;
    for (const KeyframeRow& r : M.map.info.keyframes) kfrows[r.id] = &r;
    for (std::size_t k = 0; k < M.size(); ++k) {
      const StationRow& row = M.map.info.stations[k];
      const Pose2 corr = compose(out_pose[base + k], inverse(M.pose(k)));  // the station's correction, its own frame to the output's
      std::unique_ptr<Station> st(new Station(*M.map.stations[k]));
      const Pose2 measured = compose(frame, Pose2{st->x, st->y, st->heading});
      double c[9];
      rotate_cov(st->cov, frame.h, c);
      st->x = measured.x;
      st->y = measured.y;
      st->heading = measured.h;
      for (int i = 0; i < 9; ++i) st->cov[i] = c[i];
      st->id = row.id + sid_off;
      for (std::uint32_t i = 0; i < st->n_keyframes; ++i) st->keyframe_ids[i] += kid_off;
      std::int64_t stamp = row.stamp_wall_ns;
      {
        Station tmp;
        std::int64_t s2 = 0;
        if (read_station_object(map_dir_detail::object_path(src, "st", row.id, "rvst"), &tmp, &s2)) stamp = s2;
      }
      if (!md.write_station(*st, stamp)) {
        res.why = md.error();
        return res;
      }
      StationRow out = row;
      out.id = st->id;
      // (a station of no known mount stays so: kMountUnknown, written back as it is)
      out.mount_id = row.mount_id == kMountUnknown ? kMountUnknown : k < M.rec_mount.size() ? mount_id_for(&info, M.rec_mount[k]) : 0;
      out.x = out_pose[base + k].x;
      out.y = out_pose[base + k].y;
      out.heading = out_pose[base + k].h;
      rotate_cov(row.cov, corr.h, out.cov);
      for (std::uint32_t& kid : out.keyframe_ids) kid += kid_off;
      out.has_odom = true;
      out.odom_x = out.x;
      out.odom_y = out.y;
      out.odom_h = out.heading;
      if (side == 1 && k == 0 && na > 0) {  // the leg a restore makes from A's last station to B's first: the join's own uncertainty
        const Pose2 leg = between(out_pose[na - 1], out_pose[na]);
        for (double& v : out.leg_cov) v = 0;
        out.leg_cov[0] = out.leg_cov[4] = 0.5 * (T.cov[0] + T.cov[4]) + T.cov[8] * (leg.x * leg.x + leg.y * leg.y);
        out.leg_cov[8] = T.cov[8];
      }
      info.stations.push_back(out);
      for (const std::uint32_t kid : row.keyframe_ids) {
        if (cfg.cancelled()) {  // (what is written so far is the caller's to remove: join_service.hpp builds under a hidden directory)
          res.why = "cancelled";
          return res;
        }
        const auto it = kfrows.find(kid);
        if (it == kfrows.end()) {
          res.why = "map " + M.id + ": station " + std::to_string(row.id) + " names keyframe " + std::to_string(kid) + ", which its manifest does not list";
          return res;
        }
        KeyframeRow kr = *it->second;
        KeyframeRow obj;
        std::int64_t t_boot = 0;
        FeatureSet fs;
        std::vector<unsigned char> jpeg;
        if (!read_keyframe_object(map_dir_detail::object_path(src, "kf", kid, "rvkf"), &obj, &t_boot, &fs) ||
            !copy_file_bytes(map_dir_detail::object_path(src, "kf", kid, "jpg"), &jpeg)) {
          res.why = "map " + M.id + ": keyframe " + std::to_string(kid) + " cannot be read";
          return res;
        }
        const Pose2 kp = compose(corr, Pose2{kr.x, kr.y, kr.heading});
        kr.id = kid + kid_off;
        kr.station_id = st->id;
        kr.x = kp.x;
        kr.y = kp.y;
        kr.heading = kp.h;
        if (!md.write_keyframe(&kr, t_boot, jpeg.data(), jpeg.size(), fs)) {
          res.why = md.error();
          return res;
        }
        info.keyframes.push_back(kr);
        ++res.keyframes;
      }
    }
    for (const MatchRow& m : M.map.info.matches) {
      MatchRow o = m;
      o.i += static_cast<std::uint32_t>(base);
      o.j += static_cast<std::uint32_t>(base);
      info.matches.push_back(o);
    }
  }
  for (const Inter& e : inter) {  // the inter-map match edges, kept like the corrector's own
    if (!e.match) continue;
    const graph::Edge& ge = g.edges()[static_cast<std::size_t>(e.edge)];
    MatchRow o;
    o.i = static_cast<std::uint32_t>(e.a);
    o.j = static_cast<std::uint32_t>(e.b);
    o.tag = ge.tag;
    o.delta = ge.delta;
    o.sd_delta = ge.sd_delta;
    o.has_dir = ge.has_dir;
    o.alpha = ge.alpha;
    o.sd_alpha = ge.sd_alpha;
    o.rejected = ge.rejected;
    info.matches.push_back(o);
  }
  // the last pose (above: the newer map's, or B's with last_from_b, carried by its nearest station); the floors are the newer map's
  {
    const bool b_newer = B.map.info.saved_wall_ns >= A.map.info.saved_wall_ns;
    const JoinSide& M = b_newer ? B : A;
    if (res.has_last) {
      info.have_last_pose = true;
      info.last_x = res.last.x;
      info.last_y = res.last.y;
      info.last_heading = res.last.h;
      // Its sd: what its own map says of it (the manifest's, else the rest record's), and, carried out of B, the transform's at that distance.
      const RevisionInfo& li = (res.last_from_b ? B : A).map.info;
      double vp = li.have_last_sd ? li.last_sd_m * li.last_sd_m : res.has_last_var ? std::max({res.last_var[0], res.last_var[1], 0.0}) : 0.0;
      double vh = li.have_last_sd ? li.last_sd_rad * li.last_sd_rad : res.has_last_var ? std::max(res.last_var[2], 0.0) : 0.0;
      if (res.last_from_b) {
        const double tvh = std::max(T.cov[8], 0.0);
        vp += std::max({T.cov[0], T.cov[4], 0.0}) + res.last_lever_m * res.last_lever_m * tvh;
        vh += tvh;
      }
      info.have_last_sd = true;
      info.last_sd_m = std::sqrt(vp);
      info.last_sd_rad = std::sqrt(vh);
    }
    const RevisionInfo& n = M.map.info;
    const RevisionInfo& o = (b_newer ? A : B).map.info;
    if (n.has_floors || o.has_floors) {
      info.has_floors = true;
      for (int k = 0; k < 4; ++k) info.floors[k] = n.has_floors ? n.floors[k] : o.floors[k];
    }
  }
  if (any_off) {
    info.has_off_limits = true;
    info.off_limits_text = off.to_text();
  }
  const bool b_newer = B.map.info.saved_wall_ns >= A.map.info.saved_wall_ns;
  const std::vector<unsigned char>& fm = !(b_newer ? B : A).map.floor_model.empty() ? (b_newer ? B : A).map.floor_model : (b_newer ? A : B).map.floor_model;
  const std::vector<MapStore::TileRef> to = refs(occ), ts = refs(surf), tk = refs(stuck);
  if (!md.commit(&info, to.data(), to.size(), &ts, &tk, 1, 1, &fm)) {
    res.why = md.error();
    return res;
  }
  // The rest record of the last pose's map, for the joined revision: the same frame and pan, roverd's word as it was, the pose carried as the last
  // pose is and the transform's covariance added. Without it a load of the join has no view to check, and an unverified pose writes no rest record
  // of its own, so the next start found nothing to go on with (rover-bot#164, the twin 2026-12-16). Best effort: the join stands without it.
  if (have_rest) {
    RestRecord r = rest;
    const Pose2 q = carry(Pose2{rest.x, rest.y, rest.heading});
    r.revision = info.seq;
    r.x = q.x;
    r.y = q.y;
    r.heading = q.h;
    const double lever2 = (rest.x * rest.x + rest.y * rest.y) * std::max(T.cov[8], 0.0);  // (the transform's heading error, at the pose's distance)
    r.var_x += std::max(T.cov[0], 0.0) + lever2;
    r.var_y += std::max(T.cov[4], 0.0) + lever2;
    r.var_h += std::max(T.cov[8], 0.0);
    const std::string dir = out_root + "/" + out_id, t = r.to_text();
    std::string err;
    if (map_dir_detail::atomic_write(dir + "/rest.jpg", rest_jpeg.data(), rest_jpeg.size(), &err) && map_dir_detail::atomic_write(dir + "/rest.txt", t.data(), t.size(), &err)) {
      res.rest_carried = true;
    } else {
      res.rest_why = "the rest record was not written: " + err;
      std::remove((dir + "/rest.txt").c_str());  // (a frame without its record is never read; a record must not name a frame it lacks)
    }
  }
  if (!name.empty()) {
    std::string err;
    if (!map_dir_detail::atomic_write(out_root + "/" + out_id + "/name", name.data(), name.size(), &err)) {
      res.why = "joined, but the name was not written: " + err;
      return res;
    }
  }
  {  // a join's output: the start rule passes it by until something goes on with it (map_dir.hpp kJoinedMarker)
    const std::string s = std::to_string(info.seq);
    std::string err;
    if (!map_dir_detail::atomic_write(out_root + "/" + out_id + "/" + kJoinedMarker, s.data(), s.size(), &err)) {
      res.why = "joined, but the join's marker was not written: " + err;
      return res;
    }
  }
  res.ok = true;
  return res;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_JOIN_HPP
