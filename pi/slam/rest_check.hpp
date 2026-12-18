// pi/slam/rest_check.hpp: has the rover been moved since the map was saved? (rover-bot#46, docs/2026-12-10-continue-map.md)
//
// At a clean shutdown (and at a save, when the rover stands) the mapper keeps a REST RECORD beside the map: the newest camera frame, the
// head's pan, the pose and its covariance, and what roverd had said (its State's sequence, its last relayed intent, the boot id). At the next
// start the first frame at rest is compared with the saved one, and the map is continued, verified, only when the two views agree.
//
// THE COMPARISON. ORB corners of the two frames are matched (the station matcher's mutual nearest neighbour with the ratio test), each match
// becomes a pair of rays (match_geometry.hpp's ray_from_pixel, with each frame's own pan), and a match says how far the scene seems to have
// turned: (d azimuth, d elevation) of its two rays. A rover that did not move shows every match at the same small shift, the head's pan
// error (the head is a hobby servo and the pan is State's applied angle, not a measurement). A rover that was turned shows a large shift. A
// rover that was carried sideways or forward shows the scene's points at different shifts, nearer points more (parallax), so no consensus
// holds. The CONSENSUS is the displacement that most matches agree with (within tol_deg): it needs enough matches, a share of all of them
// (a person walking through part of the view takes only his own corners away), and its size is the rotation bound.
//
//   translation: a point at depth d seen from a rover moved sideways by t shifts by about atan(t / d); with tol 1.0 deg the consensus
//   of a scene that is mostly 2 to 4 m away does not form past a few centimetres, so the bound on t is "a few cm at 3 m", not a number
//   given to the check: it follows from tol_deg and the scene. docs/2026-12-10-continue-map.md has the measured cases.
//
// WHICH BOUND. Evidence from roverd that it kept running since the save and gave the board no command (same boot, State's adapter_instance and
// motion_commands unchanged; from an older roverd: State's sequence advanced as the clock says it must, last_intent_seq unchanged) means the motors
// were not driven, only a hand could have moved the rover: the normal bound. When that evidence is missing (roverd or the Pi restarted, or a command
// was relayed) the frame alone decides, with the TIGHT bound: a smaller shift, a tighter agreement and a larger share of the matches.
//
// No OpenCV in here (the features come from a KeyframeDescriber), no I/O but the record's text, no allocation in the decision.
#ifndef ROVER_SLAM_REST_CHECK_HPP
#define ROVER_SLAM_REST_CHECK_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <sstream>
#include <utility>
#include <string>
#include <vector>

#include "crc32.hpp"
#include "keyframe.hpp"
#include "match_geometry.hpp"
#include "roverd_witness.hpp"
#include "station_match.hpp"

namespace rover {
namespace slam {

enum class Continuity { kNone, kContinuous };  // roverd's evidence that it ran on, relayed nothing and the Pi did not reboot

struct RestRecord {
  bool valid = false;
  std::uint64_t revision = 0;   // the map revision (manifest seq) it belongs to
  double pan_left_deg = 0;      // the frame's pan, positive to the left
  double x = 0, y = 0, heading = 0;  // the map-frame pose at the frame
  double var_x = 0, var_y = 0, var_h = 0;
  std::int64_t saved_wall_ns = 0;
  std::string boot_id;
  bool have_roverd = false, roverd_synced = false;
  std::uint64_t roverd_seq = 0, roverd_intent_seq = 0;
  std::int64_t roverd_source_ns = 0;
  double roverd_hz = 0;
  std::uint64_t roverd_instance = 0, roverd_motion_commands = 0;  // State's adapter_instance and motion_commands; 0: not said (an older roverd or record)
  std::string how;              // "shutdown", "save" or "settle" (the rover came to rest after it moved: station_keeper.hpp)
  // The frame's size and CRC-32 (rover-bot#198): rest.jpg and rest.txt are two files, each replaced whole (atomic_write), so a cut between the
  // two leaves one new and one old; the record names the frame it was written with and a load refuses a frame that is not that one. A record
  // written before has none, and its frame is taken as it is.
  bool have_jpeg = false;
  std::uint64_t jpeg_size = 0;
  std::uint32_t jpeg_crc = 0;

  // Whether it holds roverd's own word on restarts and commands (both numbers): then those two decide, not the State count and the clock.
  bool names_roverd() const { return have_roverd && roverd_instance != 0 && roverd_motion_commands != 0; }

  std::string to_text() const {
    char b[1024];
    int n = std::snprintf(b, sizeof b,
                          "rest 1\nrevision %llu\npan %.4f\npose %.5f %.5f %.6f\nvar %.6g %.6g %.6g\nwall_ns %lld\nboot_id %s\nroverd %d %d %llu %llu %lld %.4f\nhow %s\n",
                          static_cast<unsigned long long>(revision), pan_left_deg, x, y, heading, var_x, var_y, var_h, static_cast<long long>(saved_wall_ns),
                          boot_id.empty() ? "-" : boot_id.c_str(), have_roverd ? 1 : 0, roverd_synced ? 1 : 0, static_cast<unsigned long long>(roverd_seq),
                          static_cast<unsigned long long>(roverd_intent_seq), static_cast<long long>(roverd_source_ns), roverd_hz, how.empty() ? "-" : how.c_str());
    if (names_roverd() && n > 0 && static_cast<std::size_t>(n) < sizeof b)  // (a line of its own: an older roverslam skips it)
      n += std::snprintf(b + n, sizeof b - static_cast<std::size_t>(n), "roverd_run %llu %llu\n", static_cast<unsigned long long>(roverd_instance),
                         static_cast<unsigned long long>(roverd_motion_commands));
    if (have_jpeg && n > 0 && static_cast<std::size_t>(n) < sizeof b)
      std::snprintf(b + n, sizeof b - static_cast<std::size_t>(n), "jpeg %llu %08x\n", static_cast<unsigned long long>(jpeg_size), static_cast<unsigned>(jpeg_crc));
    return b;
  }

  static bool from_text(const std::string& text, RestRecord* out) {
    std::istringstream in(text);
    std::string key;
    RestRecord r;
    bool first = true, have_rev = false, have_pan = false;
    while (in >> key) {
      if (first) {
        int ver = 0;
        if (key != "rest" || !(in >> ver) || ver != 1) return false;
        first = false;
      } else if (key == "revision") {
        unsigned long long v = 0;
        if (!(in >> v)) return false;
        r.revision = v;
        have_rev = true;
      } else if (key == "pan") {
        if (!(in >> r.pan_left_deg)) return false;
        have_pan = true;
      } else if (key == "pose") {
        if (!(in >> r.x >> r.y >> r.heading)) return false;
      } else if (key == "var") {
        if (!(in >> r.var_x >> r.var_y >> r.var_h)) return false;
      } else if (key == "wall_ns") {
        long long v = 0;
        if (!(in >> v)) return false;
        r.saved_wall_ns = v;
      } else if (key == "boot_id") {
        if (!(in >> r.boot_id)) return false;
        if (r.boot_id == "-") r.boot_id.clear();
      } else if (key == "roverd") {
        int h = 0, s = 0;
        unsigned long long a = 0, b = 0;
        long long t = 0;
        if (!(in >> h >> s >> a >> b >> t >> r.roverd_hz)) return false;
        r.have_roverd = h != 0;
        r.roverd_synced = s != 0;
        r.roverd_seq = a;
        r.roverd_intent_seq = b;
        r.roverd_source_ns = t;
      } else if (key == "roverd_run") {
        unsigned long long a = 0, b = 0;
        if (!(in >> a >> b)) return false;
        r.roverd_instance = a;
        r.roverd_motion_commands = b;
      } else if (key == "how") {
        if (!(in >> r.how)) return false;
        if (r.how == "-") r.how.clear();
      } else if (key == "jpeg") {
        unsigned long long sz = 0;
        std::string hex;
        if (!(in >> sz >> hex) || hex.empty() || hex.size() > 8) return false;
        char* end = nullptr;
        const unsigned long c = std::strtoul(hex.c_str(), &end, 16);
        if (end == nullptr || *end != '\0') return false;
        r.have_jpeg = true;
        r.jpeg_size = sz;
        r.jpeg_crc = static_cast<std::uint32_t>(c);
      } else {
        std::string skip;
        std::getline(in, skip);
      }
    }
    if (first || !have_rev || !have_pan || !std::isfinite(r.pan_left_deg)) return false;
    r.valid = true;
    *out = r;
    return true;
  }
};

// How far roverd's State count may be from the one the clock expects, `states` States after the save (judge_continuity).
inline double continuity_tolerance(double states) { return std::max(0.04 * states, 60.0); }

// roverd's evidence: did it run on since the save and give the board no command? `now` is the witness at the start; kNone whenever any part is
// missing. When the save has roverd's instance and its count of commands, the two decide: the same instance is the same run of roverd, so nothing
// that could have moved the wheels got through exactly when its count is the same, whoever sent it and however long ago the save was. No clock
// and no rate is needed. A State now without them is another roverd (an older one), so a restart. A save without them (an older roverd or an older
// record) is judged by what an older roverd says: no State yet, the clocks not synchronised, another boot, another last_intent_seq, or a sequence
// that does not fit the time that passed (a restarted roverd counts from 1, so it is behind where a roverd that ran on would be by its uptime at
// the restart) are each no evidence.
inline Continuity judge_continuity(const RestRecord& saved, const std::string& boot_id_now, const RoverdWitness& now, std::string* why) {
  const auto no = [&](const char* w) {
    if (why != nullptr) *why = w;
    return Continuity::kNone;
  };
  if (saved.names_roverd()) {
    if (!now.have) return no("no State has come yet");
    if (saved.boot_id.empty() || boot_id_now.empty() || saved.boot_id != boot_id_now) return no("the Pi was rebooted since the save");
    if (now.instance != saved.roverd_instance) return no("roverd restarted since the save (it is another instance)");
    if (now.motion_commands != saved.roverd_motion_commands) return no("roverd relayed commands since the save");
    return Continuity::kContinuous;
  }
  if (!saved.have_roverd || !saved.roverd_synced) return no("the save has no roverd evidence");
  if (!now.have || !now.synced) return no("roverd's clock is not synchronised, or no State has come yet");
  if (saved.boot_id.empty() || boot_id_now.empty() || saved.boot_id != boot_id_now) return no("the Pi was rebooted since the save");
  if (now.intent_seq != saved.roverd_intent_seq) return no("roverd relayed commands since the save");
  if (now.seq < saved.roverd_seq) return no("roverd restarted since the save (its State count went back)");
  const double dt = static_cast<double>(now.source_ns - saved.roverd_source_ns) / 1e9;
  if (dt < 0) return no("the clock went back since the save");
  const double hz = saved.roverd_hz > 0 ? saved.roverd_hz : now.hz;
  if (hz <= 0) return no("State's rate is not known");
  const double expect = static_cast<double>(saved.roverd_seq) + hz * dt;
  const double got = static_cast<double>(now.seq);
  if (std::fabs(got - expect) > continuity_tolerance(expect - static_cast<double>(saved.roverd_seq)))
    return no("roverd's State count does not fit the time since the save (roverd restarted)");
  return Continuity::kContinuous;
}

// Whether the evidence above can tell a roverd restarted since the save at all (the no-motion rule's guard, rover-bot#164). With roverd's instance
// in the save it always can. Without it only the State count can: a roverd that restarted counts from 1 again, so its count falls short of the
// expected one by the saved count (roverd's uptime at the save, in States) plus what it missed while down; a restart soon after a save of a roverd that had run only briefly, checked hours later, can fall inside the
// tolerance (4 % of the States since the save), and a restart resets last_intent_seq to 0 as well, so a drive before it leaves no trace. So the
// rule asks for a saved count beyond twice the tolerance: once for the tolerance, once for the restarted roverd's own rate error over that time.
// Then a restarted roverd's count is always outside it. E.g. at 10 Hz a check 8 h after the save needs roverd up about 39 min at the save.
// The view check does not need this (its frame decides).
inline bool continuity_excludes_restart(const RestRecord& saved, const RoverdWitness& now, std::string* why) {
  if (saved.names_roverd()) return true;
  const double hz = saved.roverd_hz > 0 ? saved.roverd_hz : now.hz;
  const double dt = static_cast<double>(now.source_ns - saved.roverd_source_ns) / 1e9;
  if (hz <= 0 || dt < 0) {
    if (why != nullptr) *why = "State's rate or the time since the save is not known";
    return false;
  }
  const double tol = continuity_tolerance(hz * dt);
  if (static_cast<double>(saved.roverd_seq) > 2.0 * tol) return true;
  if (why != nullptr) {
    char b[240];
    std::snprintf(b, sizeof b, "roverd had sent only %llu States at the save, not over %.0f (twice the count's tolerance %.0f s after it): a roverd restart since cannot be told from its count",
                  static_cast<unsigned long long>(saved.roverd_seq), 2.0 * tol, dt);
    *why = b;
  }
  return false;
}

// The rest record in a map's directory (rest.txt and rest.jpg, station_keeper.hpp write_rest), when it belongs to `revision`: the revision that
// was loaded. False with *why when there is none, it is for another revision, or a file cannot be read.
inline bool load_rest_record(const std::string& map_dir, std::uint64_t revision, RestRecord* rec, std::vector<unsigned char>* jpeg, std::string* why) {
  std::ifstream t(map_dir + "/rest.txt");
  if (!t) {
    *why = "the map has no rest record (it was saved before the check existed, or the rover was not standing still)";
    return false;
  }
  std::stringstream ss;
  ss << t.rdbuf();
  RestRecord r;
  if (!RestRecord::from_text(ss.str(), &r)) {
    *why = "the rest record cannot be read";
    return false;
  }
  if (r.revision != revision) {
    *why = "the rest record is for revision " + std::to_string(r.revision) + ", not the saved revision " + std::to_string(revision) + " (the map was saved again while the rover moved)";
    return false;
  }
  std::ifstream j(map_dir + "/rest.jpg", std::ios::binary);
  std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(j)), std::istreambuf_iterator<char>());
  if (bytes.empty()) {
    *why = "the rest record's frame is missing";
    return false;
  }
  if (r.have_jpeg && (bytes.size() != r.jpeg_size || crc32(bytes.data(), bytes.size()) != r.jpeg_crc)) {
    *why = "the rest record's frame is not the one its record names (a save of the two was cut between them)";
    return false;
  }
  *rec = r;
  *jpeg = std::move(bytes);
  return true;
}

struct RestCheckParams {
  geom::CameraIntrinsics cam;  // for a frame of cam_width pixels across
  int cam_width = 648;
  DescMatchParams desc;
  int min_matches = 25;
  // The bounds; the first set holds with roverd's evidence, the second without it.
  double tol_deg = 1.0;        // a match agrees with the consensus within this (of azimuth and elevation together)
  double max_shift_deg = 1.5;  // the consensus's own size: the rotation since the save
  double min_share = 0.40;     // of all the matches
  int min_inliers = 20;
  double tight_tol_deg = 0.7;
  double tight_shift_deg = 0.8;
  double tight_share = 0.50;
  int tight_inliers = 30;
  double max_pan_diff_deg = 20.0;  // the views must overlap: the pan now against the saved one
  // The no-motion rule (view_has_nothing_to_check): this many matches agreeing on a shift past max_shift_deg are a turn, blank view or not.
  int still_turn_inliers = 8;
};

struct RestMeasure {
  int n_a = 0, n_b = 0;       // features in the saved frame and the new one
  int matches = 0;            // mutual, ratio-tested
  int inliers = 0;            // agreeing with the consensus
  double share = 0;           // inliers / matches
  double az_deg = 0, el_deg = 0, shift_deg = 0;  // the consensus: how far the scene turned (new minus saved)
  double spread_deg = 0;      // rms of the inliers about the consensus
  double pan_diff_deg = 0;
};

namespace rest_detail {
inline double wrap(double a) { return std::remainder(a, 2.0 * 3.14159265358979323846); }
}  // namespace rest_detail

// The measurement alone. `a` is the saved frame's features (pan_a_deg to the left), `b` the new one's.
inline RestMeasure measure_rest(const FeatureSet& a, double pan_a_deg, const FeatureSet& b, double pan_b_deg, const RestCheckParams& p, double tol_deg) {
  RestMeasure m;
  m.n_a = static_cast<int>(a.points.size());
  m.n_b = static_cast<int>(b.points.size());
  m.pan_diff_deg = pan_b_deg - pan_a_deg;
  if (m.n_a < 8 || m.n_b < 8) return m;
  MatchScratch sc;
  std::vector<DescMatch> dm;
  match_descriptors(a.descriptors.data(), m.n_a, b.descriptors.data(), m.n_b, p.desc, &sc, &dm);
  m.matches = static_cast<int>(dm.size());
  if (dm.empty()) return m;
  const double kPiLocal = 3.14159265358979323846;
  const auto cam_for = [&](const FeatureSet& f) {
    geom::CameraIntrinsics k = p.cam;
    const double s = static_cast<double>(f.width > 0 ? f.width : p.cam_width) / static_cast<double>(p.cam_width);
    k.f = p.cam.f * s;
    k.cx = 0.5 * static_cast<double>(f.width > 0 ? f.width : p.cam_width);
    k.cy = 0.5 * static_cast<double>(f.height > 0 ? f.height : 486);
    return k;
  };
  const geom::CameraIntrinsics ka = cam_for(a), kb = cam_for(b);
  std::vector<double> dx(dm.size()), dy(dm.size());
  for (std::size_t i = 0; i < dm.size(); ++i) {
    const KeyPointRec& pa = a.points[static_cast<std::size_t>(dm[i].q)];
    const KeyPointRec& pb = b.points[static_cast<std::size_t>(dm[i].t)];
    const geom::Ray ra = geom::ray_from_pixel(ka, pa.x, pa.y, pan_a_deg * kPiLocal / 180.0);
    const geom::Ray rb = geom::ray_from_pixel(kb, pb.x, pb.y, pan_b_deg * kPiLocal / 180.0);
    dx[i] = rest_detail::wrap(std::atan2(rb.y, rb.x) - std::atan2(ra.y, ra.x)) * 180.0 / kPiLocal;
    dy[i] = (std::asin(std::max(-1.0, std::min(1.0, rb.z))) - std::asin(std::max(-1.0, std::min(1.0, ra.z)))) * 180.0 / kPiLocal;
  }
  // The consensus: the displacement with the most matches within tol (each match tried as the centre), then its members' mean.
  const double tol2 = tol_deg * tol_deg;
  int best = -1, best_n = 0;
  for (std::size_t i = 0; i < dm.size(); ++i) {
    int n = 0;
    for (std::size_t j = 0; j < dm.size(); ++j) {
      const double ex = dx[j] - dx[i], ey = dy[j] - dy[i];
      if (ex * ex + ey * ey <= tol2) ++n;
    }
    if (n > best_n) {
      best_n = n;
      best = static_cast<int>(i);
    }
  }
  double cx = dx[static_cast<std::size_t>(best)], cy = dy[static_cast<std::size_t>(best)];
  for (int iter = 0; iter < 2; ++iter) {
    double sx = 0, sy = 0;
    int n = 0;
    for (std::size_t j = 0; j < dm.size(); ++j) {
      const double ex = dx[j] - cx, ey = dy[j] - cy;
      if (ex * ex + ey * ey <= tol2) {
        sx += dx[j];
        sy += dy[j];
        ++n;
      }
    }
    if (n == 0) break;
    cx = sx / n;
    cy = sy / n;
  }
  double ss = 0;
  int n = 0;
  for (std::size_t j = 0; j < dm.size(); ++j) {
    const double ex = dx[j] - cx, ey = dy[j] - cy;
    if (ex * ex + ey * ey <= tol2) {
      ss += ex * ex + ey * ey;
      ++n;
    }
  }
  m.inliers = n;
  m.share = static_cast<double>(n) / static_cast<double>(m.matches);
  m.az_deg = cx;
  m.el_deg = cy;
  m.shift_deg = std::hypot(cx, cy);
  m.spread_deg = n > 0 ? std::sqrt(ss / n) : 0;
  return m;
}

struct RestVerdict {
  bool agree = false;
  bool tight = false;  // the tight bound was the one applied
  RestMeasure m;
  std::string why;     // the numbers in words, for the log either way
};

// The decision. `continuous`: roverd's evidence that the motors were not driven (judge_continuity), which allows the normal bound.
inline RestVerdict judge_rest(const FeatureSet& saved, double saved_pan_deg, const FeatureSet& now, double now_pan_deg, bool continuous, const RestCheckParams& p) {
  RestVerdict v;
  v.tight = !continuous;
  const double tol = continuous ? p.tol_deg : p.tight_tol_deg;
  const double max_shift = continuous ? p.max_shift_deg : p.tight_shift_deg;
  const double min_share = continuous ? p.min_share : p.tight_share;
  const int min_in = continuous ? p.min_inliers : p.tight_inliers;
  v.m = measure_rest(saved, saved_pan_deg, now, now_pan_deg, p, tol);
  char b[400];
  const RestMeasure& m = v.m;
  std::snprintf(b, sizeof b, "%s bound: %d matches of %d/%d features, %d agree (%.0f %%), the view moved %.2f deg (az %+.2f, el %+.2f, spread %.2f), pan %+.1f deg against %+.1f saved",
                continuous ? "normal" : "tight", m.matches, m.n_a, m.n_b, m.inliers, 100 * m.share, m.shift_deg, m.az_deg, m.el_deg, m.spread_deg, now_pan_deg, saved_pan_deg);
  v.why = b;
  if (std::fabs(m.pan_diff_deg) > p.max_pan_diff_deg) {
    v.why += "; the head is too far from the saved pan to compare";
    return v;
  }
  if (m.matches < p.min_matches) {
    v.why += "; too few matches (need " + std::to_string(p.min_matches) + ")";
    return v;
  }
  if (m.inliers < min_in) {
    v.why += "; too few agree (need " + std::to_string(min_in) + ")";
    return v;
  }
  if (m.share < min_share) {
    v.why += "; the agreeing share is under " + std::to_string(static_cast<int>(100 * min_share)) + " %";
    return v;
  }
  if (m.shift_deg > max_shift) {
    v.why += "; the view moved more than " + std::to_string(max_shift).substr(0, 4) + " deg";
    return v;
  }
  v.agree = true;
  return v;
}

// THE NO-MOTION RULE (rover-bot#164): a view with nothing to check. A rover that stands facing a blank wall gives the check no corners, and a
// start there could only begin a new map, although nothing moved it. When BOTH frames have fewer features than the check needs matches (the
// saved one as blank as the new one: a saved view with corners that are gone now is a change, not a blank wall) and the few matches there are
// show no turn, the check cannot be made, and the start may take the saved pose on roverd's evidence alone: Continuity::kContinuous over the
// whole time since the save (the same Pi boot, the same run of roverd, no command relayed). That is a roverslam-only restart (a load,
// a new map's exit 75, a deploy of roverslam alone). A power cut, a Pi reboot or a roverd restart breaks it, and then no motion is not trusted.
// What it cannot rule out is a hand that carried the rover while everything ran (there is no tilt or lift sensor: the IMU is off, rover-bot#240).
// The caller (station_keeper.hpp rest_step) applies it only when every attempt of the check was such a view, and only with evidence
// that can tell a roverd restart (continuity_excludes_restart).
inline bool view_has_nothing_to_check(const RestMeasure& m, const RestCheckParams& p) {
  if (std::fabs(m.pan_diff_deg) > p.max_pan_diff_deg) return false;  // (not the saved view's direction: nothing is said about it)
  if (m.n_a >= p.min_matches || m.n_b >= p.min_matches) return false;
  return m.inliers < p.still_turn_inliers || m.shift_deg <= p.max_shift_deg;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_REST_CHECK_HPP
