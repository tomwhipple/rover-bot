// pi/slam/map_command_wire.hpp: the console's requests to the mapper and the mapper's status, by hand like explore_wire.hpp
// (robo-control's schemas/robo_v1.proto MapCommand and MapStatus, docs/interfaces.md section 10; rover-bot#46): no protobuf
// library, no allocation, fixed buffers.
//
//   read      MapCommand on robot/<id>/map/command   (explore with limits, stop exploring, new map, save under a name, set the
//                                                     off-limits rectangles, load a saved map by name)
//   written   MapStatus  on robot/<id>/map/status    (idle, exploring or ended and why, what it does, the answer to the newest request,
//                                                     the off-limits rectangles in force, the names of the saved maps)
//
// The enum numbers below are the schema's. The writer's bytes are the ones the library's own serialiser makes and the reader
// reads what the library writes: test_map_command_wire.cpp --emit/--decode, held to robo-control's Python classes by
// sim/tests/test_map_command_wire.py (which needs the robo-control that has these messages: ROBO_CONTROL_DIR).
#ifndef ROVER_SLAM_MAP_COMMAND_WIRE_HPP
#define ROVER_SLAM_MAP_COMMAND_WIRE_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "explore_wire.hpp"

namespace rover {
namespace slam {
namespace map_wire {

// MapCommandKind
constexpr std::uint32_t kCmdExplore = 1, kCmdStopExploring = 2, kCmdNewMap = 3, kCmdSaveMap = 4, kCmdSetOffLimits = 5, kCmdLoadMap = 6,
                        kCmdGoHome = 7,  // go home (rover-bot#149): the limits' time limit and speed cap apply, the box does not
                        kCmdConfirmPose = 8,  // the operator says the rover is where the map says (rover-bot#46): ends a continued map's "unverified"
                        kCmdJoinMaps = 9,     // two saved maps joined into a new saved one, or a dry run (rover-bot#164, map_join.hpp)
                        kCmdJoinAndContinue = 10;  // "continue map A from here": this map saved, joined to A, gone on with, the pose carried (rover-bot#164)
// ExploreState
constexpr std::uint32_t kStateIdle = 1, kStateExploring = 2, kStateEnded = 3;
// ExploreActivity
constexpr std::uint32_t kActNone = 1, kActStarting = 2, kActPlanning = 3, kActTurning = 4, kActDriving = 5, kActSweeping = 6,
                        kActBackingOff = 7, kActFinishing = 8;
// ExploreEnd
constexpr std::uint32_t kEndNone = 1, kEndDone = 2, kEndStoppedByRequest = 3, kEndStoppedByPerson = 4, kEndBlocked = 5, kEndPoseLost = 6,
                        kEndTimeLimit = 7, kEndDistanceLimit = 8, kEndRefused = 9, kEndRobotUnfit = 10, kEndShutdown = 11, kEndOther = 12;
// MapRefusal
constexpr std::uint32_t kRefNone = 0, kRefControlHeld = 1, kRefStopLatched = 2, kRefPoseLost = 3, kRefMapUnverified = 4, kRefRobotUnfit = 5,
                        kRefAlreadyExploring = 6, kRefBadLimits = 7, kRefBadName = 8, kRefNoMapStore = 9, kRefNotSupported = 10,
                        kRefBusy = 11, kRefControlNotGranted = 12, kRefBadOffLimits = 13, kRefNoSuchMap = 14,
                        kRefJoinRefused = 15,  // a join's evidence is too thin or disagrees (rover-bot#164): reply_text has the numbers
                        kRefBadAlignment = 16,  // a join's alignment by the operator is not finite or out of range
                        kRefNotContinued = 17;  // a continue's join held (the joined map is saved, a dry run's would be) but was not gone on with: reply_text says why

constexpr std::size_t kMaxNameChars = 64;  // a map's name: 1 to 64 characters (the console's rule; the service counts UTF-8 characters)
constexpr std::size_t kMaxName = 256;      // ... and so many bytes at most (4 per character)
constexpr std::size_t kMaxMapId = 64;
constexpr std::size_t kMaxText = 120;      // end_text (and the service's own words for a reply)
constexpr std::size_t kMaxReplyText = 400; // reply_text: a join's refusal carries slam-join's numbers (rover-bot#164)
constexpr std::size_t kMaxRequester = 48;
constexpr std::size_t kMaxHomePhase = 16;  // "approach", "search", "final", "parked"
constexpr std::size_t kMaxRects = 64;      // off-limits rectangles in a command and in the status (OffLimits::kMax)
constexpr std::size_t kMaxSavedMaps = 16;  // names in MapStatus.saved_maps
// The largest MapStatus (every string at its limit, 64 rectangles, 16 names of 256 bytes): test_map_command_wire checks it fits.
constexpr std::size_t kMaxSensors = 4;         // entries in MapStatus.sensors (gyro, time-of-flight, camera, one spare)
constexpr std::size_t kMaxSensorReason = 64;   // SensorStatus.reason
// (the director's five fields, rover-bot#148, are up to 230 bytes of it; go home's three 28; the home map's seven 31; the sensors, robo-control#205,
// 4 x 76 + 2; the join's report, rover-bot#164, three names of 256 and 25 numbers: under 950; reply_text 400 instead of 120: 280 more)
constexpr std::size_t kMaxStatusBytes = 8400;

// MapRect: a rectangle in the map frame, metres (the schema says min <= max; the service checks it).
struct RectIn {
  float min_x = 0, min_y = 0, max_x = 0, max_y = 0;
};

struct LimitsIn {
  bool has_box = false;
  float box_min_x = 0, box_min_y = 0, box_max_x = 0, box_max_y = 0;
  float time_limit_s = 0;   // 0: the robot's default
  float speed_cap_mps = 0;  // 0: no cap
  std::uint32_t director = 0;  // ExploreDirector: 0 unspecified (the service's setting), 1 on-board, 2 external (rover-bot#148)
};

struct CommandIn {
  std::uint64_t request_id = 0;
  std::uint32_t kind = 0;
  LimitsIn limits;
  char name[kMaxName + 1] = {0};
  bool name_cut = false;  // longer than kMaxName: the service refuses it
  bool at_home = false;   // MAP_COMMAND_LOAD_MAP (MapCommand 8): the operator says the rover is on the home marker (rover-bot#46)
  // MAP_COMMAND_JOIN_MAPS (MapCommand 9 to 12, rover-bot#164): the two saved maps by name (cut and flagged as `name` is), a dry run, load the result.
  char join_a[kMaxName + 1] = {0};
  char join_b[kMaxName + 1] = {0};
  bool join_a_cut = false, join_b_cut = false;
  bool dry_run = false;
  bool load_joined = false;
  // ... and an operator's alignment (MapCommand 13 to 16): where B lies in A, as MapJoinReport's transform; as sent (the service checks the numbers)
  bool has_align = false;
  float align_x_m = 0, align_y_m = 0, align_heading_rad = 0;
  char requester[kMaxRequester + 1] = {0};
  // MAP_COMMAND_SET_OFF_LIMITS: the rectangles, in the order sent; the first kMaxRects are kept and `rects_over` says there were more
  // (the service refuses that).
  RectIn rects[kMaxRects];
  std::size_t n_rects = 0;
  bool rects_over = false;
};

inline bool decode_rect(const unsigned char* data, std::size_t len, RectIn* out) {
  using namespace pb_detail;
  RectIn q;
  Reader r{data, data + len};
  std::uint32_t f = 0, w = 0;
  while (r.p < r.end) {
    if (!r.tag(&f, &w)) return false;
    if (f >= 1 && f <= 4 && w == 5) {
      float v = 0;
      if (!r.fixed32(&v)) return false;
      float* dst[] = {&q.min_x, &q.min_y, &q.max_x, &q.max_y};
      *dst[f - 1] = v;
    } else if (!r.skip(w)) {
      return false;
    }
  }
  *out = q;
  return true;
}

inline bool decode_limits(const unsigned char* data, std::size_t len, LimitsIn* out) {
  using namespace pb_detail;
  LimitsIn l;
  Reader r{data, data + len};
  std::uint32_t f = 0, w = 0;
  while (r.p < r.end) {
    if (!r.tag(&f, &w)) return false;
    if (f == 1 && w == 0) {
      std::uint64_t v = 0;
      if (!r.varint(&v)) return false;
      l.has_box = v != 0;
    } else if (f == 8 && w == 0) {
      std::uint64_t v = 0;
      if (!r.varint(&v)) return false;
      l.director = static_cast<std::uint32_t>(v);
    } else if (f >= 2 && f <= 7 && w == 5) {
      float v = 0;
      if (!r.fixed32(&v)) return false;
      float* dst[] = {&l.box_min_x, &l.box_min_y, &l.box_max_x, &l.box_max_y, &l.time_limit_s, &l.speed_cap_mps};
      *dst[f - 2] = v;
    } else if (!r.skip(w)) {
      return false;
    }
  }
  *out = l;
  return true;
}

// Strict: a message that does not parse is refused, never half read.
inline bool decode_map_command(const unsigned char* data, std::size_t len, CommandIn* out) {
  using namespace pb_detail;
  CommandIn c;
  Reader r{data, data + len};
  std::uint32_t f = 0, w = 0;
  while (r.p < r.end) {
    if (!r.tag(&f, &w)) return false;
    if ((f == 2 || f == 5 || f == 6 || f == 7 || f == 9 || f == 10) && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!r.bytes(&d, &n)) return false;
      if (f == 2) {
        explore_wire::copy_string(d, n, c.requester, sizeof c.requester, nullptr);
      } else if (f == 6) {
        explore_wire::copy_string(d, n, c.name, sizeof c.name, &c.name_cut);
      } else if (f == 9) {
        explore_wire::copy_string(d, n, c.join_a, sizeof c.join_a, &c.join_a_cut);
      } else if (f == 10) {
        explore_wire::copy_string(d, n, c.join_b, sizeof c.join_b, &c.join_b_cut);
      } else if (f == 7) {  // one MapRect of off_limits (each one must parse, also those past the limit)
        RectIn q;
        if (!decode_rect(d, n, &q)) return false;
        if (c.n_rects < kMaxRects) c.rects[c.n_rects++] = q;
        else c.rects_over = true;
      } else if (!decode_limits(d, n, &c.limits)) {
        return false;
      }
    } else if (f >= 14 && f <= 16 && w == 5) {
      float v = 0;
      if (!r.fixed32(&v)) return false;
      float* dst[] = {&c.align_x_m, &c.align_y_m, &c.align_heading_rad};
      *dst[f - 14] = v;
    } else if ((f == 3 || f == 4 || f == 8 || f == 11 || f == 12 || f == 13) && w == 0) {
      std::uint64_t v = 0;
      if (!r.varint(&v)) return false;
      if (f == 3) c.request_id = v;
      else if (f == 8) c.at_home = v != 0;
      else if (f == 11) c.dry_run = v != 0;
      else if (f == 12) c.load_joined = v != 0;
      else if (f == 13) c.has_align = v != 0;
      else c.kind = static_cast<std::uint32_t>(v);
    } else if (!r.skip(w)) {
      return false;
    }
  }
  *out = c;
  return true;
}

// What the mapper says (the service's current status), for the writer below.
struct StatusOut {  // NOLINT(clang-analyzer-optin.performance.Padding): one per service, written field by field; its order follows the schema's
  char map_id[kMaxMapId + 1] = {0};
  char map_name[kMaxName + 1] = {0};
  std::uint64_t saved_revision = 0;
  std::uint32_t state = kStateIdle, activity = kActNone, end_reason = kEndNone;
  char end_text[kMaxText + 1] = {0};
  std::uint32_t refusal = kRefNone;
  bool frontiers_known = false;
  std::uint32_t frontiers_left = 0;
  float explore_time_s = 0, path_m = 0;
  bool has_box = false;
  float box_min_x = 0, box_min_y = 0, box_max_x = 0, box_max_y = 0, time_limit_s = 0, speed_cap_mps = 0;
  std::uint64_t reply_to = 0;
  std::uint32_t reply_kind = 0;
  bool reply_accepted = false;
  std::uint32_t reply_refusal = kRefNone;
  char reply_text[kMaxReplyText + 1] = {0};
  RectIn off_limits[kMaxRects];  // the rectangles in force (all of them, always written)
  std::size_t n_off = 0;
  char saved_maps[kMaxSavedMaps][kMaxName + 1] = {};  // names a LOAD_MAP can use, newest saved first (MapActions::saved_map_names)
  std::size_t n_saved = 0;
  // The explore director (rover-bot#148): who chooses in the run on (ExploreDirector, written in the limits and as field 22: never 0 once a run
  // has been described), and the newest choice of the run (ChoiceSource, the words, the decision it was for, the candidate taken).
  std::uint32_t director = 0;
  std::uint32_t last_choice_source = 0;
  char last_choice_reason[kMaxChoiceReason + 1] = {0};
  std::uint64_t last_choice_decision_id = 0;
  std::uint32_t last_choice_candidate_id = 0;
  // Going home (rover-bot#149, MapStatus 27 to 29): the phase ("approach", "search", "final" while it goes, "parked" after a run that
  // parked, "" otherwise), how far from the triangle's centre the rover believes it stopped, and whether the marker was seen and agreed on.
  char home_phase[kMaxHomePhase + 1] = {0};
  float home_park_error_m = 0;
  bool home_seen = false;
  // A continued map whose pose nobody has checked yet (MapStatus 30, rover-bot#46): a start is refused until the check, a home fix or the
  // operator's CONFIRM_POSE ends it. The console offers "confirm position" only while this is set.
  bool map_unverified = false;
  // The home marker on the map (MapStatus 31 to 37, rover-bot#163 and robo-control#148): the map began on the marker (its manifest says "home 1"),
  // the fixes applied to it, how long ago the last was and how far it moved the pose, and the staging pose of a go-home run while it heads there.
  bool home_map = false;
  std::uint32_t home_fixes = 0;
  float home_fix_age_s = 0, home_fix_shift_m = 0;
  float home_stage_x_m = 0, home_stage_y_m = 0;
  bool home_stage_valid = false;
  // The mapper's own judgment of each sensor (MapStatus 38 and 39, robo-control#205): SensorKind and SensorState values, the reason in words, and
  // whether the run on goes ahead without the gyro. An entry per sensor the mapper judges (none: a mapper with no presence to ask says nothing).
  struct SensorOut {
    std::uint32_t kind = 0, state = 0;
    char reason[kMaxSensorReason + 1] = {0};
  };
  SensorOut sensors[kMaxSensors];
  std::size_t n_sensors = 0;
  bool no_gyro_run = false;
  // The newest join asked for (MapStatus 40, a MapJoinReport; rover-bot#164): written once request_id is set. While `running` the answer
  // (reply_to) has not come; after, the verdict: B's transform into A's frame (A's pose = T o B's), the matches in and out of the set
  // that agrees, whether the home was used, the stations, the seconds.
  struct JoinOut {
    std::uint64_t request_id = 0;
    bool running = false, dry_run = false;
    char map_a[kMaxName + 1] = {0};
    char map_b[kMaxName + 1] = {0};
    bool joined = false;
    char result_name[kMaxName + 1] = {0};
    bool has_transform = false;
    float t_x_m = 0, t_y_m = 0, t_heading_rad = 0, t_sd_m = 0, t_sd_heading_rad = 0;
    std::uint32_t matches_used = 0, matches_left_out = 0;
    bool home_used = false, frame_is_b = false;
    std::uint32_t stations_a = 0, stations_b = 0;
    float seconds = 0;
    // MapJoinReport 21 to 24 (the console's preview): B's origin in A's frame after the joined graph's solve; written only when there is one.
    bool has_solved_origin = false;
    float b_origin_x_m = 0, b_origin_y_m = 0, b_origin_heading_rad = 0;
    // MapJoinReport 25 to 32: the operator's alignment as taken, whether it decided, and how far B's origin ended from it.
    bool has_align = false;
    float align_x_m = 0, align_y_m = 0, align_heading_rad = 0;
    bool align_decided = false, has_align_off = false;
    float align_off_m = 0, align_off_heading_rad = 0;
    // MapJoinReport 33 to 40 (JOIN_AND_CONTINUE): the rover's pose at B's save in the joined map's frame, as the next start takes it, and whether
    // the mapper goes on with the joined map.
    bool continue_here = false, has_carried_pose = false;
    float carried_x_m = 0, carried_y_m = 0, carried_heading_rad = 0, carried_sd_m = 0, carried_sd_heading_rad = 0;
    bool continued = false;
  } join;
};
constexpr std::uint32_t kSensorGyro = 1, kSensorTof = 2, kSensorCamera = 3;
constexpr std::uint32_t kSensorUnknown = 0, kSensorNotConfigured = 1, kSensorPresent = 2, kSensorAbsent = 3, kSensorFailed = 4;

inline void set_text(char* dst, std::size_t cap_without_nul, const char* src) {
  const std::size_t n = utf8_fit(src, std::strlen(src), cap_without_nul);  // (never inside a character: robo-control's protobuf refuses a split one)
  std::memcpy(dst, src, n);
  dst[n] = '\0';
}

// robot/<id>/map/status. Returns the size, 0 when it does not fit. Strings are cut at their limits, never inside a UTF-8 character
// (utf8_cut.hpp: a map's name may hold any character, and a split one makes robo-control refuse the whole status).
inline std::size_t encode_map_status(const StatusOut& s, const explore_wire::Stamp& st, unsigned char* buf, std::size_t cap) {
  pb_out::Writer w(buf, cap);
  explore_wire::write_header(&w, st);
  w.string_field(2, s.map_id, explore_wire::clip(s.map_id, kMaxMapId));
  w.string_field(3, s.map_name, explore_wire::clip(s.map_name, kMaxName));
  w.varint_field(4, s.saved_revision);
  w.varint_field(5, s.state);
  w.varint_field(6, s.activity);
  w.varint_field(7, s.end_reason);
  w.string_field(8, s.end_text, explore_wire::clip(s.end_text, kMaxText));
  w.varint_field(9, s.refusal);
  w.bool_field(10, s.frontiers_known);
  w.varint_field(11, s.frontiers_left);
  w.float_field(12, s.explore_time_s);
  w.float_field(13, s.path_m);
  const std::size_t m = w.begin(14);  // always written: the limits in force
  w.bool_field(1, s.has_box);
  w.float_field(2, s.box_min_x);
  w.float_field(3, s.box_min_y);
  w.float_field(4, s.box_max_x);
  w.float_field(5, s.box_max_y);
  w.float_field(6, s.time_limit_s);
  w.float_field(7, s.speed_cap_mps);
  w.varint_field(8, s.director);
  w.end(m);
  w.varint_field(15, s.reply_to);
  w.varint_field(16, s.reply_kind);
  w.bool_field(17, s.reply_accepted);
  w.varint_field(18, s.reply_refusal);
  w.string_field(19, s.reply_text, explore_wire::clip(s.reply_text, kMaxReplyText));
  for (std::size_t i = 0; i < s.n_off && i < kMaxRects; ++i) {
    const std::size_t r = w.begin(20);
    w.float_field(1, s.off_limits[i].min_x);
    w.float_field(2, s.off_limits[i].min_y);
    w.float_field(3, s.off_limits[i].max_x);
    w.float_field(4, s.off_limits[i].max_y);
    w.end(r);
  }
  for (std::size_t i = 0; i < s.n_saved && i < kMaxSavedMaps; ++i)
    w.string_always(21, s.saved_maps[i], explore_wire::clip(s.saved_maps[i], kMaxName));
  w.varint_field(22, s.director);
  w.varint_field(23, s.last_choice_source);
  w.string_field(24, s.last_choice_reason, explore_wire::clip(s.last_choice_reason, kMaxChoiceReason));
  w.varint_field(25, s.last_choice_decision_id);
  w.varint_field(26, s.last_choice_candidate_id);
  w.string_field(27, s.home_phase, explore_wire::clip(s.home_phase, kMaxHomePhase));
  w.float_field(28, s.home_park_error_m);
  w.bool_field(29, s.home_seen);
  w.bool_field(30, s.map_unverified);
  w.bool_field(31, s.home_map);
  w.varint_field(32, s.home_fixes);
  w.float_field(33, s.home_fix_age_s);
  w.float_field(34, s.home_fix_shift_m);
  w.float_field(35, s.home_stage_x_m);
  w.float_field(36, s.home_stage_y_m);
  w.bool_field(37, s.home_stage_valid);
  for (std::size_t i = 0; i < s.n_sensors && i < kMaxSensors; ++i) {
    const std::size_t sm = w.begin(38);
    w.varint_field(1, s.sensors[i].kind);
    w.varint_field(2, s.sensors[i].state);
    w.string_field(3, s.sensors[i].reason, explore_wire::clip(s.sensors[i].reason, kMaxSensorReason));
    w.end(sm);
  }
  w.bool_field(39, s.no_gyro_run);
  if (s.join.request_id != 0) {
    const StatusOut::JoinOut& j = s.join;
    const std::size_t jm = w.begin(40);
    w.varint_field(1, j.request_id);
    w.bool_field(2, j.running);
    w.bool_field(3, j.dry_run);
    w.string_field(4, j.map_a, explore_wire::clip(j.map_a, kMaxName));
    w.string_field(5, j.map_b, explore_wire::clip(j.map_b, kMaxName));
    w.bool_field(6, j.joined);
    w.string_field(7, j.result_name, explore_wire::clip(j.result_name, kMaxName));
    w.bool_field(8, j.has_transform);
    w.float_field(9, j.t_x_m);
    w.float_field(10, j.t_y_m);
    w.float_field(11, j.t_heading_rad);
    w.float_field(12, j.t_sd_m);
    w.float_field(13, j.t_sd_heading_rad);
    w.varint_field(14, j.matches_used);
    w.varint_field(15, j.matches_left_out);
    w.bool_field(16, j.home_used);
    w.bool_field(17, j.frame_is_b);
    w.varint_field(18, j.stations_a);
    w.varint_field(19, j.stations_b);
    w.float_field(20, j.seconds);
    w.bool_field(21, j.has_solved_origin);
    w.float_field(22, j.b_origin_x_m);
    w.float_field(23, j.b_origin_y_m);
    w.float_field(24, j.b_origin_heading_rad);
    w.bool_field(25, j.has_align);
    w.float_field(26, j.align_x_m);
    w.float_field(27, j.align_y_m);
    w.float_field(28, j.align_heading_rad);
    w.bool_field(29, j.align_decided);
    w.bool_field(30, j.has_align_off);
    w.float_field(31, j.align_off_m);
    w.float_field(32, j.align_off_heading_rad);
    w.bool_field(33, j.continue_here);
    w.bool_field(34, j.has_carried_pose);
    w.float_field(35, j.carried_x_m);
    w.float_field(36, j.carried_y_m);
    w.float_field(37, j.carried_heading_rad);
    w.float_field(38, j.carried_sd_m);
    w.float_field(39, j.carried_sd_heading_rad);
    w.bool_field(40, j.continued);
    w.end(jm);
  }
  return w.size();
}

}  // namespace map_wire
}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MAP_COMMAND_WIRE_HPP
