// pi/slam/explorer.hpp: the rover explores a room by itself (docs/slam.md "Exploring", rover-bot#46, first slice):
// it takes control of the robot as an agent like any other controller, looks at the map, picks the nearest
// frontier it can reach (grid_planner.hpp), drives a leg on the odometry filter's pose, stops and sweeps the head,
// and does it again until there is nothing left to see or a limit ends the run; then HOME and RELEASE.
//
// PLAIN LOGIC. No bus, no thread and no clock in here: the owner feeds it what arrives (on_pose, on_state,
// on_control_state, on_event, each with its boot-clock arrival time), calls tick(now, grid) as often as it likes
// (the service does every 5 ms; an Intent goes out at most every 50 ms), and the Explorer says what it wants sent
// through an ExploreSink. The tests (test_explorer.cpp) drive it with a kinematic stand-in for the rover and with
// scripted control messages; explore_service.hpp puts it on roverslam's map thread, where the grid is.
//
// CONTROL (docs/interfaces.md section 2; robo-control's runner.py rules, which the Python wander keeps too):
//   * never takes control unless it is free: a holder, or a latched Stop, ends the run before it starts
//   * one ACTION_TAKE, once; not granted within take_wait_s (3) ends the run (it never asks twice)
//   * an Intent every 50 ms for as long as it holds control (the heartbeat; the lease lapses after 3 s)
//   * a ControlState whose holder is not this controller, a latched Stop, or an Event STOP ends the run AT ONCE: no
//     Intent is sent after it was seen (a robot that is not ours drops them anyway), no RELEASE (the holder is not
//     us), nothing is retaken
//   * a run that ends by itself (done, a limit, the pose lost, the robot unfit) zeroes motion with the head
//     centred, sends HOME (up to home_wait_s for HOMED), then RELEASE
//
// THE RULES THAT KEEP IT SAFE, each with its number in ExploreConfig (docs/2026-12-06-explorer-twin.md lists them):
//   sonar stop        forward driving stops when the range straight ahead (head within 12 deg of centre) is under
//                     stop_cm (32) on two Intents in a row; under slow_cm (55) the speed is the creep
//   creep             the speed is creep_mps (0.06) when the cells ahead on the line (0.15 to 0.45 m) are not known free, while
//                     SLIP is set, and for the last 0.25 m of a leg; every command is held at or above min_pwm (60, the
//                     firmware's own creep PWM and above the carpet's stall) per wheel when driving
//   STUCK             stop, back off for backoff_s (1.2) at backoff_level (0.40) holding the heading it began with (the same
//                     damped loop as a leg, the trim with the sign that is right for reverse, docs/2026-12-07-unequal-wheels.md
//                     "Reversing"; the back-off's time counts only the time the wheels are driven), mark a no-go capsule
//                     across the path (stuck_mark_half_m 0.5 each side, 0.14 m ahead) that the planner treats as occupied for
//                     the rest of the run, sweep, plan again; more than max_stucks (8) ends the run
//   map changed       every 0.2 s a leg's remaining path (the body's width, up to 1.2 m ahead) is checked against the
//                     map as it now is: an occupied cell or a no-go in it abandons the leg (stop, sweep, plan)
//   LOST, VISION_LOST stop and sweep; with a wall under 80 cm ahead it first backs off (1.2 s, twice at most: a
//                     camera facing a blank wall has nothing to track); still lost after the sweep: the head sweeps
//                     again, lost_resweeps (2) times, looking for texture; LOST not cleared lost_wait_s (16) after the
//                     first sweep ends the run; VISION_LOST alone not cleared vision_wait_s (3) after it ends the run,
//                     unless --explore-blind N (max_blind_legs, default 0): then it goes on, on the wheels and at the
//                     creep, for N legs, then ends. Exploring, a sweep can clear VISION_LOST where the next leg loses it again (standing
//                     still clears it, whether or not there is floor to track): from the lost_leg_giveup-th (3) such stop within
//                     lost_leg_place_m (0.20) of the first, the stopped leg's frontier is given up, and no leg from there goes within
//                     lost_leg_heading_deg (30) of its heading. Forgotten once the rover is lost_leg_forget_m (0.5) away; with
//                     nothing else to go for from there the run ends "no leg could be driven: the camera loses the floor ...".
//                     The first two stops' headings are refused too from then on, and tried once more before that end.
//                     From the first stop on, until the rover is lost_leg_place_m away, each sweep is asked whether the camera could measure the next
//                     leg (still_view.hpp): none sets off where under a quarter of the frames could. With only such legs left it
//                     turns still_step_deg (20) and sweeps again, still_steps (6) times at one place, then ends the same way
//   pose or State     no pose for 0.4 s or no State for 0.5 s zeroes motion; 5 s of it ends the run
//   limits            max_run_s (600) of run time and max_path_m (40) of path ends the run; the area is a box (box_*, in
//                     the map frame, origin where the rover started): nothing outside it is planned
//   off limits        the rectangles a person fenced (ExploreConfig::off_limits: --off-limits, slam_off_limits or the continued map's;
//                     off_limits.hpp; the console's SET_OFF_LIMITS during the run: set_off_limits): the planner keeps its clearance
//                     from them (grid_planner.hpp), a frontier in it is not gone for, and a leg whose body's width meets one is
//                     abandoned (a new list: at once). A rover that starts inside one does not refuse to move: it leaves by the
//                     shortest way out, says so once, and keeps out from then on
//   breakaway         every level the explorer asks for goes through the breakaway controller (breakaway.hpp), per kind of
//                     move (forward, reverse, pivot left, pivot right): the level is raised while it is asked for and the
//                     rover is not seen to move, never above the kind's cap (forward and reverse max_pwm / 150 = 0.73,
//                     pivots pivot_cap_level 0.55: the camera loses track above about that), and the level that broke
//                     the rover free is remembered and started from next time (floors(), set_floors(): saved with the map).
//                     "Moving" is the odometry filter's speed over move_v_mps (0.03) for a forward or reverse drive, its
//                     turn rate over move_w_rps (0.07) the right way for a pivot, on move_frames (2) pose frames in a row,
//                     and the filter not saying STUCK. A leg ends the way a STUCK leg did (stop, back off, mark, sweep, plan)
//                     when the controller says blocked (at its cap and still for blocked_s), or the filter says STUCK
//                     with the level at the cap, or STUCK for stuck_backstop_s whatever the level; a pivot that is blocked
//                     ends the same way (the mark is across the heading it could not turn to).
//   hit               (rover-bot#46, docs/2026-12-07-sonar-no-echo.md) moving over hit_fast_mps on three pose frames, then still for
//                     hit_still_s (1.2) with the wheels driven and no SLIP: the leg ends as a STUCK one does (a wall the sonar never
//                     heard). The range stop adds stop_lead_s (0.4) of travel to stop_cm and slow_cm; no valid range for blind_s
//                     (0.8) with the head centred is the creep. Nothing here penalises floor under furniture: clearance is not judged.
//   aborted legs      6 legs in a row that did not reach their end (range stop, map changed, stalled) end the run
#ifndef ROVER_SLAM_EXPLORER_HPP
#define ROVER_SLAM_EXPLORER_HPP

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>

#include "../vision/grid.hpp"
#include "breakaway.hpp"
#include "camera_stop.hpp"
#include "explore_box.hpp"
#include "explore_director.hpp"
#include "seam_probe.hpp"
#include "start_creep.hpp"
#include "explore_wire.hpp"
#include "frame_result.hpp"
#include "grid_planner.hpp"
#include "gyro_watch.hpp"
#include "home_sighting.hpp"
#include "odometry.hpp"
#include "retrace.hpp"
#include "still_view.hpp"
#include "tof_probe.hpp"
#include "tof_stop.hpp"
#include "trail_feed.hpp"
#include "view_gain.hpp"

namespace rover {
namespace slam {

// The operator's text for the off-limits rectangles (roverslam's --off-limits and slam_off_limits): rectangles in the map
// frame, each "x0,y0,x1,y1" in metres, separated by ";", for example "1.2,-0.5,2.0,0.4;-0.3,0.8,0.5,1.5". Read the way
// --explore-box is: strtod for each number, and what follows a number is its separator or the end (white space, which strtod
// skips, is allowed before a number and nowhere else). Empty is none, and the text may end with one ";". The corners go in
// either order and each side is at least 0.02 m: what OffLimits::add() makes of them (it swaps the corners into order).
// True and `out` holds the list (empty for an empty text). False, `out` is as it was, and `why` (when given) says which
// rectangle is wrong and how. At most OffLimits::kMax rectangles. Allocates nothing.
inline bool parse_off_limits(const char* text, OffLimits* out, char* why = nullptr, std::size_t why_cap = 0) {
  const int saved_errno = errno;
  OffLimits list;
  int n = 0;  // the rectangle being read, from 1
  const auto fault = [&](const char* what) {
    if (why != nullptr && why_cap > 0) std::snprintf(why, why_cap, "rectangle %d: %s", n, what);
    errno = saved_errno;
    return false;
  };
  for (const char* p = text; *p != '\0';) {
    ++n;
    double v[4];
    char* end = nullptr;
    for (int k = 0; k < 4; ++k) {
      errno = 0;
      v[k] = std::strtod(p, &end);
      if (end == p || errno == ERANGE || !std::isfinite(v[k])) {
        // what should have been the number, to its separator (the first 24 characters of it)
        const std::size_t len = std::strcspn(p, ",;");
        if (why != nullptr && why_cap > 0)
          std::snprintf(why, why_cap, "rectangle %d: \"%.*s%s\" is not a finite number", n,
                        static_cast<int>(std::min<std::size_t>(len, 24)), p, len > 24 ? "..." : "");
        errno = saved_errno;
        return false;
      }
      // after the first three numbers a comma; after the fourth a semicolon or the end
      if (*end != (k < 3 ? ',' : ';') && !(k == 3 && *end == '\0'))
        return fault("four numbers x0,y0,x1,y1 were expected, separated by commas, the rectangles by semicolons");
      p = end + 1;
    }
    if (list.size() >= OffLimits::kMax) return fault("more rectangles than the rover keeps (at most 64)");
    if (list.add(v[0], v[1], v[2], v[3]) == 0)
      return fault("not a rectangle the rover keeps: each side at least 0.02 m, each coordinate within 1000 m");
    if (*end == '\0' || end[1] == '\0') break;  // the last rectangle, or a trailing ";"
  }
  *out = list;
  errno = saved_errno;
  return true;
}

// What the pose message of one frame says that the explorer needs.
struct ExplorePose {
  std::int64_t t_ns = 0;
  bool valid = false;
  double x = 0, y = 0, heading = 0;
  double v = 0, w = 0;
  double gain_l = 0, gain_r = 0, deadband = 0;
  std::uint32_t flags = 0;
  bool gyro_valid = true;  // this frame's interval had gyro data (false: the hub was away; the filter turned on the camera and the motors)
  double sd_m = 0;         // the filter's own position sd at this frame (the larger of x and y): what going home says of a park by the estimate alone
  // The tilt watch (tilt_watch.hpp): `flags` carries kFlagTilted while the body is over the limit; `tilt_trips` counts the times it was set (a new one
  // is a new event, whatever the flag does after), and the trip's numbers are those of the last one.
  std::uint64_t tilt_trips = 0;
  double tilt_deg = 0, tilt_pitch_down_deg = 0, tilt_roll_right_deg = 0;
  // What the camera could measure on this frame, standing or not (the filter asks it nothing at rest): a turn from the far field (the front end's
  // min_far_points, 8, kept), a motion from a floor fit the filter would take; with the head at pan_deg (left positive) after turning pan_change_deg since the
  // frame before. view_known false: not said.
  bool view_known = false, far_turn = false, floor_fit = false;
  double pan_deg = 0, pan_change_deg = 0;
};

// `pan_sign`: CoreConfig's (slam_pan_sign). FrameResult::pan_deg is State's own angle, its pan_change_rad has the sign in it.
inline ExplorePose explore_pose_from(const FrameResult& r, double pan_sign) {
  ExplorePose p;
  p.t_ns = r.t_ns;
  p.valid = r.odom.valid;
  p.x = r.odom.x;
  p.y = r.odom.y;
  p.heading = r.odom.heading;
  p.v = r.odom.v;
  p.w = r.odom.w;
  p.gain_l = r.odom.gain_l;
  p.gain_r = r.odom.gain_r;
  p.deadband = r.odom.deadband;
  p.flags = r.odom.flags;
  p.gyro_valid = r.gyro_valid || r.prev_t_ns == 0;  // the first frame has no interval: not an absence
  p.sd_m = std::sqrt(std::max(std::max(r.odom.pose_cov[0], r.odom.pose_cov[4]), 0.0));
  p.tilt_trips = r.tilt.trips;
  p.tilt_deg = r.tilt.trip_deg;
  p.tilt_pitch_down_deg = r.tilt.trip_pitch_down_deg;
  p.tilt_roll_right_deg = r.tilt.trip_roll_right_deg;
  p.view_known = r.cam.have_prev && r.pan_valid;
  p.far_turn = r.cam.far_valid;
  static const OdomConfig gate;  // (the floor fit's own gate in the filter; nothing sets it per rover)
  p.floor_fit = r.cam.floor_valid && r.cam.floor_inliers >= gate.floor_min_inliers && r.cam.floor_quality >= gate.floor_min_quality;
  p.pan_deg = pan_sign * r.pan_deg;
  p.pan_change_deg = r.pan_change_rad * 180.0 / kPi;
  return p;
}

// What the Explorer asks to have sent.
class ExploreSink {
 public:
  virtual ~ExploreSink() = default;
  virtual void take() = 0;
  virtual void release() = 0;
  virtual void home() = 0;
  virtual void intent(double linear, double angular, double pan_deg) = 0;
  virtual void log(const char* /*line*/) {}
  // A leg ended STUCK or blocked at this pose (the map's frame): the body's front is at `heading` (a blocked pivot: the heading it
  // could not turn to). The owner of the map's stuck layer (mapper.hpp) marks the strip ahead; `pivot` says it was a pivot.
  virtual void stuck_mark(double /*x*/, double /*y*/, double /*heading*/, bool /*pivot*/) {}
  // The explore director (rover-bot#148, explore_director.hpp): the offer of a decision whose run has an external director (the owner
  // publishes it), and what became of every decision, whoever made it (the owner keeps the trace, the status and the totals).
  virtual void offer(const ExploreOffer& /*o*/) {}
  virtual void decided(const ChoiceRecord& /*r*/) {}
};

// THE MATCH LOOK (rover-bot#45 Next 2, docs/2026-12-21-station-overlap.md): a second sweep at a station, aimed at an earlier station's view. The station
// matcher accepts no pair whose keyframes look over 15 degrees apart (the real home-map runs: 0 of 427; the twin's plain-carpet tables: 0 of 242 at
// 0.3 to 1.5 m), and a station faces the leg that brought it, so two stations near each other often look different ways. After a station's own full
// sweep, when an earlier station (not one of the last skip_recent) stands within min_m to max_m by the estimate and the two stations' keyframes look
// further apart than overlap_deg, the rover turns in place to that station's heading and sweeps again: a second station at the same place (station.hpp
// rule 5: a turn of 30 degrees or more in place is a new place) whose keyframes look where the earlier one's did, which the corrector then matches as
// any other. Never after a look (no chains), and `gap` ordinary stations between two looks; the turn is at least min_turn_deg. Off by default
// (slam_explore_match_look); nothing else in the run changes with it off.
struct MatchLookConfig {
  bool enabled = false;
  double min_m = 0.0, max_m = 0.8;  // the earlier station's distance by the estimate (the twin's pairs over 0.8 m with overlapping views are rarely accepted)
  double overlap_deg = 15.0;        // two keyframes this close in direction count as looking at the same thing (docs/2026-12-10-landmark-matching-real.md)
  double kf_margin_deg = 10.0;      // a station's keyframes lie this far inside its sweep's ends (keyframe.hpp KeyframeRule::edge_margin_deg)
  double min_turn_deg = 35.0;       // a look turns at least this (station.hpp's new_station_rad, 30, with a margin)
  int skip_recent = 2;              // the stations just before this one are not looked back at: the short legs between them already tie them
  int gap = 2;                      // after a look, this many ordinary stations before the next (2: at most one look in three stations; a look stands 7 to 14 s)
};

// A station as the match look knows it: where it stood (the map frame), the way it faced, the half-width of its sweep (degrees) and whether it was a look.
struct LookPlace {
  double x = 0, y = 0, heading = 0;
  double half_deg = 0;
  bool look = false;
};

// The half-width of the directions a station's keyframes look in, about its heading (degrees): its sweep less the keyframe margin at each end; a sweep
// narrower than 40 degrees gets one keyframe at its middle (keyframe.hpp choose_keyframes).
inline double look_kf_half_deg(double sweep_half_deg, double margin_deg) {
  const double k = sweep_half_deg - margin_deg;
  return 2.0 * k < 20.0 ? 0.0 : k;
}

// The smallest difference (degrees) between a keyframe direction of station a and one of station b.
inline double look_view_gap_deg(const LookPlace& a, const LookPlace& b, double margin_deg) {
  double d = std::fabs(std::remainder(a.heading - b.heading, 2.0 * 3.14159265358979323846)) * 180.0 / 3.14159265358979323846;
  d -= look_kf_half_deg(a.half_deg, margin_deg) + look_kf_half_deg(b.half_deg, margin_deg);
  return d > 0 ? d : 0.0;
}

// The earlier station the station `cur` (the newest of places[0..n), at index n - 1) should look back at, or -1: the nearest within min_m to max_m that
// is not among the skip_recent before it and whose keyframes look over overlap_deg away from the current station's, the turn to its heading at least
// min_turn_deg. Looks themselves may be looked back at; whether a look is due at all (gap, no chains) is the caller's.
inline int choose_match_look(const LookPlace* places, std::size_t n, const MatchLookConfig& c) {
  if (!c.enabled || n < 2) return -1;
  const LookPlace& cur = places[n - 1];
  const std::size_t skip = static_cast<std::size_t>(c.skip_recent > 0 ? c.skip_recent : 0);
  int best = -1;
  double bd = 1e18;
  for (std::size_t k = 0; k + 1 + skip < n; ++k) {
    const LookPlace& p = places[k];
    const double d = std::hypot(p.x - cur.x, p.y - cur.y);
    if (d < c.min_m || d > c.max_m || d >= bd) continue;
    if (look_view_gap_deg(cur, p, c.kf_margin_deg) <= c.overlap_deg) continue;
    const double turn = std::fabs(std::remainder(p.heading - cur.heading, 2.0 * 3.14159265358979323846)) * 180.0 / 3.14159265358979323846;
    if (turn < c.min_turn_deg) continue;
    best = static_cast<int>(k);
    bd = d;
  }
  return best;
}

// What a run is for (rover-bot#149, docs/2026-12-10-go-home.md): kExplore as it always was; kGoto drives to a pose of the map over cells known free
// and stops (no exploring to find a way: "no known way"); kHome is kGoto's legs under the three phases of going home.
enum class ExploreMode : std::uint8_t { kExplore, kGoto, kHome };

struct ExploreConfig {  // NOLINT(clang-analyzer-optin.performance.Padding): grouped by meaning, one per run
  // Who it is on the bus.
  char controller_id[32] = "roverslam-explore";
  char label[32] = "explorer";

  // The run's limits.
  double max_run_s = 600;
  double max_path_m = 40;
  double box_x0 = -3, box_y0 = -3, box_x1 = 3, box_y1 = 3;  // metres in the map frame
  // has_box: the run is bounded by the box above. False (rover-bot#193): no box, the planner and the frontier search cover the whole map
  // (the grid's extent, read again at each plan so that it grows with the map); the box_* are not read then. A bare Explorer (the
  // standalone --explore, the host tests) keeps its box; the ExploreService sets it for each run.
  bool has_box = true;
  // The service only: a default box is configured (--explore-box, slam_explore_box). With none asked, such a run gets it, widened to hold
  // the robot and the known map, each with box_margin_m (explore_box.hpp). Not configured (the default): a run with no box asked has none.
  bool default_box = false;
  double box_margin_m = 3.0;
  // The rectangles the rover must not drive over (off_limits.hpp; --off-limits, slam_off_limits): the planner, the frontiers it
  // goes for and every leg keep the planner's clearance (PlanParams: body_radius_m + margin_m) from them. Empty: none.
  OffLimits off_limits;

  // The creeping probe (seam_probe.hpp, docs/2026-12-14-probe-trigger.md): a leg stopped by a wide floor end the floor model calls "unknown, floor-like"
  // goes on at the creep for seam_probe.len_m, watching for contact; moved freely, the floor under it is learnt by the camera layer's driving-over rule.
  // Off by default: it assumes no drop can be reached.
  // With tof_range the sensor's half of the trigger is asked too (tof_probe.hpp): nothing standing in the probe's reach, by the leg's frames and the
  // newest one; tof_band is where the lowest row looks at the floor (main.cpp sets it from the sensor's mount).
  SeamProbeParams seam_probe;
  TofFloorBand tof_band;

  // The creeping first leg (start_creep.hpp, docs/2026-12-28-creep-first-leg.md): when an exploring run on a new map has looked at every frontier from near
  // the start and given them up, a short slow leg over the floor `seen` left unknown. Off by default. Needs the close approach (camera.near_approach) and
  // the tilt and push stops acting (tilt_mode kStop): without them none is begun.
  StartCreepParams start_creep;

  // Legs and speeds.
  double leg_max_m = 1.0;
  double cruise_mps = 0.15;
  double creep_mps = 0.06;
  double creep_end_m = 0.25;  // the last stretch of a leg is at the creep
  double min_pwm = 60;
  double max_pwm = 110;
  double track_m = 0.18;
  double pwm_max_firmware = 150;  // linear 1.0 is this PWM (roverd's mix)
  double pack_default_v = 11.0;
  double drop_v = 2.6;

  // Pivots.
  double pivot_level = 0.45;
  double pivot_min_level = 0.40;
  double pivot_cap_level = 0.55;
  double turn_tol_deg = 6;
  double pivot_settle_s = 0.35;
  int pivot_tries = 5;
  double face_min_deg = 25;  // at a leg's end it faces its frontier when the bearing is further off than this

  // Holding the heading on a leg.
  double kp_heading = 1.5;     // 1/s
  double max_turn_rate = 0.5;  // rad/s
  double k_cross = 1.0;        // rad per metre of cross-track error
  double max_cross_rad = 0.26;
  double repivot_deg = 30;     // a heading error this large stops the leg and turns again
  // The heading loop is damped on the turn rate and trimmed for unequal wheels (docs/2026-12-07-unequal-wheels.md): omega = kp * error -
  // kd * turn rate, and an angular level of trim * (the linear level) is added for the weaker wheel. The back-off holds the heading
  // it began with with these same gains and the same trim, with the linear level signed (the trim's sign is then right for reverse;
  // backoff(), the record's "Reversing"). The trim starts at steer_trim0 (the real rover on carpet, 2026-12-07: the right wheel needed
  // 0.05 at a linear level of 0.6), is learned from what the heading loop has to
  // add (an integral with time constant steer_trim_ti_s, held within +-steer_trim_max, only on a leg at cruise with the pose good), and
  // is kept from leg to leg. The filter's per-side gains are NOT used to steer: on the real rover their ratio ranged from 0.17 to 1.02 between
  // runs on the same carpet; only their mean (kept within gain_ref_ratio of gain_ref) turns a speed into a level. This trim is the only
  // one on the explorer's wheels: its Intents carry own_trim = 1 (explore_wire.hpp), so roverd relays them without its drive_trim, which
  // is for the controllers that drive open loop (rover-bot#29, docs/2026-12-09-drive-trim.md).
  double kd_heading = 0.4;       // omega per rad/s of turn rate; the loop's gain and phase margin are in the dated record
  double steer_trim0 = 0.08;     // angular level per unit of linear level, positive turns left (the right wheel is the weak one)
  double steer_trim_max = 0.25;
  double steer_trim_ti_s = 2.5;
  double gain_ref = 0.07;        // m/s per volt when the filter has not learned a gain
  double gain_ref_ratio = 1.5;   // the mean gain is kept within gain_ref / this and gain_ref * this (the loop's margins, sim/loop_margins.py)
  // A pivot is cut when the angle still to go is what the rover will coast: its turn rate times coast_tau_s, which is learned from the
  // coast after each pivot (the angle it went on turning after the cut over the rate at the cut), within [coast_tau_min_s, coast_tau_max_s].
  double coast_tau0_s = 0.18;
  double coast_tau_min_s = 0.05, coast_tau_max_s = 0.30;
  double coast_learn = 0.5;

  // Safety.
  double stop_cm = 32;
  double slow_cm = 55;
  // The range stop and the slow-down grow with the speed (docs/2026-12-07-sonar-no-echo.md): the rover goes on for about stop_lead_s after the
  // reading that should stop it (the sonar's 50 to 100 ms between readings, two readings in a row, the Intent period, the coast), so the
  // range at which it stops is stop_cm + speed * stop_lead_s, and the one at which it slows slow_cm + speed * stop_lead_s. Measured on the
  // first explorer leg (x-leg1): 0.2 to 0.3 m/s at the level the breakaway ladder gave (not the 0.15 asked), and a thin wooden frame read
  // 45 cm, then 26 cm, after 95 to 373 cm: the stop came at 26 cm of a 32 cm rule. 0 turns the growth off. (Two readings in a row still
  // stop it: the real sonar gives a lone near reading now and then, 23 cm in 381 on a leg at 1.4 m.)
  double stop_lead_s = 0.4;
  // Hitting what the sonar did not see (a wall that gave no echo, a leg, a low frame): a leg that was moving (the filter's speed over
  // hit_fast_mps, then reads still) and is still for hit_still_s with the wheels driven (and the level not lowered meanwhile: a creep) has hit
  // something. It ends as a STUCK leg does (stop, back off, mark, sweep) without waiting for the breakaway ladder to reach its cap and then
  // for the blocked time (about 3 s of pushing at a level rising to 0.73): that ladder is for a start from rest on carpet. 0 turns it off.
  double hit_fast_mps = 0.07;  // (three pose frames in a row over this: the filter's speed is noisy, 0.01 to 0.39 on a steady 0.2 m/s in x-leg1)
  double hit_recent_s = 1.0;
  double hit_still_s = 1.2;
  // No echo straight ahead (the firmware's 999 is "no range" on the bus: a wall under a desk, a soft or slanting surface) for blind_s while the
  // head is centred: the sonar cannot vouch for the way ahead, and the leg goes at the creep. 0 turns it off.
  double blind_s = 0.8;
  // No range sensor (slam_range_sensor = none, rover-bot#123): the camera's range straight ahead (on_camera_range) is the stop, the slow-down
  // and the "cannot vouch" rule, with camera_stop.hpp's numbers; the sonar's reading is not looked at. Off: everything above as it was.
  bool camera_range = false;
  CameraStopConfig camera;
  // A time-of-flight sensor beside the camera (slam_range_sensor = tof, rover-bot#143, tof_stop.hpp): needs camera_range too (the camera stays the
  // floor sensor and its rules stay in force; tof_stop.hpp says how the two combine). The sensor's nearest obstacle in the body's corridor (on_tof_range)
  // is the stop and the slow-down for what it sees, at tof.stop_m plus the run-on, and a camera foot it corroborates is not stopped at the camera's
  // distance. Off: nothing here is looked at.
  bool tof_range = false;
  TofStopConfig tof;
  double camera_evidence_wait_s = 10;  // no frontier and no camera frame has answered yet: wait this long, then end "no camera evidence"
  // The camera's rate (rover-bot#123, docs/2026-12-08-camera-explore-rate.md). Camera mode only; off here so that nothing else moves.
  //   fwd_look: after a leg that was driven to its end with the camera vouching for the way, the station is a FORWARD LOOK (settle, the head
  //     centred, the camera's frames at rest, plan) instead of a sweep of the head: up to fwd_max_in_row of them in a row, then a sweep.
  //     A sweep is 7.2 s of standing for a leg of 0.3 m; a forward look is 1.1 s. No safety rule is touched: the stop, the speed and the
  //     0.30 m of unvouched travel are the legs' own.
  //   retry_passes: "explored" with frontiers that were looked at and given up: once, forget the give-ups and try them again (the map
  //     has changed since); then the end says what it is (see uncertified_end).
  //   camera_stops_abort: a camera stop counts toward "no leg could be driven" (max_aborted_legs in a row), as every back-off does. On in the
  //     camera mode of roverslam too: counting them off kept the rover driving on after each stop, to 2 cm of a wall on the twin.
  bool camera_stops_abort = true;
  //   fast_start_stops / start_stop_m (docs/2026-12-09-camera-stops-real.md): 22 of 31 camera stops of the first real camera-only runs came
  //     within 1.1 s of a leg's start, 0.00 to 0.12 m in: a leg planned toward floor whose end the camera had already seen inside the stop
  //     distance. The back-off (1.2 s) and the sweep that followed (8 s) went to a place the rover had swept 10 s before, a third of the
  //     runs' time. A stop with less than start_stop_m travelled is marked as before but it does not back off (it is no nearer) and its
  //     station is a quick one (settle, post, plan: no sweep of the head). Off here.
  //   second_looks: "no leg could be driven" (max_aborted_legs in a row) is the verdict of the second round: the first time, the camera's stops
  //     are forgotten (the capsules they marked, the frontiers given up), the head sweeps from here, and six more are needed to end.
  bool fast_start_stops = false;
  double start_stop_m = 0.12;
  int second_looks = 0;
  //   mark_contra_frames (rover-bot#159, camera mode): a mark the camera made (a camera stop's capsule, a leg's refusal mark, a carried face) is
  //     lifted by the frames that contradict it: this many in a row, the head centred, each one with the picture's bottom row floor and the
  //     floor followed clear past the mark's far edge (by mark_contra_margin_m, within trust_m of the lens), the mark's middle ahead of the
  //     lens in the body's corridor (contra_of). A frame that looks at the mark and does not follow the floor through it (no floor in the
  //     picture, a bound on the bottom row, a foot short of it) starts the count again. The mark is the floor model's reading from one place; a later frame that follows the floor through it
  //     is a newer one. Only the plan is changed by it: the leg that then drives there is stopped by the camera as every leg is. A STUCK, a
  //     push stop, the sonar's and the time-of-flight sensor's marks are never lifted by the camera. 0: a mark lasts until the second look.
  //   carry_faces (rover-bot#159): a no-floor stop's face (the capsule it marked) is remembered for the next runs of this map (faces(),
  //     seed_faces(); the service keeps them while it runs, with the floor model that refused the picture): an exploring run starts with them
  //     as marks, so it does not plan the same leg into them again. The second look forgets them for its run only; a contradicting frame (or
  //     a probe that crossed it) forgets them for good. A go-home or go-to run keeps them without planning round them.
  int mark_contra_frames = 3;
  double mark_contra_margin_m = 0.10;
  bool carry_faces = true;
  //   object_giveup / object_r_m (close approach only, docs/2026-12-09-close-approach.md): the object_giveup-th camera stop at the same object (feet
  //     within object_r_m of each other) gives up the frontier the leg was for. 0 turns it off.
  int object_giveup = 2;
  double object_r_m = 0.35;
  //   roll_legs: a leg with less than roll_start_m left, while the camera vouches, plans again from where the rover is (every roll_every_s at
  //     most); a first leg that goes on within roll_max_deg of the heading and is at least roll_min_m long is the same leg, carried on: no
  //     station, no pivot, no settle between 0.3 m legs. A leg driven on a map that grows ahead of the rover is as long as the camera has seen.
  //   look_giveup / look_sweep_half_deg: a frontier looked at from the same place is given up at the look_giveup-th look (3 as it was); the
  //     sweep of a look at a frontier the rover has faced is look_sweep_half_deg each side (0: the station's own). The second look at the same
  //     place sees what the first saw: the baseline's 18 looks of seed 3 included 6 give-ups, each three sweeps of 12 s.
  int look_giveup = 3;
  double look_sweep_half_deg = 0;
  bool roll_legs = false;
  double roll_start_m = 0.15, roll_every_s = 0.3, roll_min_m = 0.15, roll_max_deg = 12;
  bool fwd_look = false;
  int fwd_max_in_row = 3;
  int retry_passes = 0;
  double pan_centred_deg = 12;
  double unknown_ahead_near_m = 0.15, unknown_ahead_far_m = 0.45;
  double backoff_s = 1.2;
  double backoff_level = 0.40;
  int max_stucks = 8;
  double first_leg_m = 0;                // > 0 (twin tests only, --explore-first-leg): the first leg is this long, at first_leg_heading_rad (the map's frame)
  double first_leg_heading_rad = 0;
  double stuck_mark_ahead_m = 0.14, stuck_mark_half_m = 0.5, stuck_mark_r_m = 0.05;
  double lost_wait_s = 16;               // lost this long after the first sweep (and lost_resweeps more) ends the run
  int lost_resweeps = 2;                 // still lost after a sweep: sweep the head again this many times (more of the room in view) before giving up
  int lost_backoffs = 2;                // lost with a wall under lost_backoff_range_cm ahead: back off (backoff_s) this many times first
  double lost_backoff_range_cm = 80;
  double vision_wait_s = 3;              // VISION_LOST (not LOST) still set this long after the sweep: go on, on the wheels, at the creep
  // THE REVISIT RULE (docs/2026-12-08-pose-corrections.md): with the pose UNCERTAIN (not LOST) the next leg goes, instead of to a new frontier,
  // to the nearest place that was swept before (revisit_min_m to revisit_max_m away, a clear straight way), and the sweep there is the look at known
  // keyframes that can correct the pose. When the pose is not UNCERTAIN any more the run goes on to the frontiers. At most revisit_tries such trips
  // for one UNCERTAIN episode, then the run goes on as it did. 0 = off (the default: only a roverslam that applies pose fixes turns it on).
  int revisit_tries = 0;
  double revisit_min_m = 0.5, revisit_max_m = 2.5;
  // THE MATCH LOOK (MatchLookConfig above): after a station's sweep, turn to an earlier near station's heading and sweep again, so that the two
  // stations' keyframes overlap. Off by default (slam_explore_match_look = 1 turns it on).
  MatchLookConfig match_look;
  int max_blind_legs = 0;               // ... for this many legs, then the run ends. 0 (default): never drive on the wheels alone, the
                                         // run ends when the camera does not recover; an option (--explore-blind N) for the twin's blank wall
  // THE SAME LEG LOST AGAIN (rover-bot#332, docs/2026-12-31-lost-leg-loop.md), exploring only; the rule is in the table at the top. The stops are counted by
  // place alone: the pose shifts a few centimetres at each and the headings vary (nine stops of the real rover's crept 0.15 m, to legs all round).
  int lost_leg_giveup = 3;               // 0: never
  double lost_leg_place_m = 0.20, lost_leg_heading_deg = 30, lost_leg_forget_m = 0.5;
  // STILL IS NOT TRACKING (still_view.hpp; docs/2026-12-31-lost-leg-loop.md), exploring only. After a VISION_LOST stop no leg sets off that the sweep's frames
  // say the camera could not measure. With nothing else to go for the rover turns still_step_deg and sweeps again, still_steps times at one place, then the
  // run ends with the reason above.
  StillViewConfig still_view;            // min_share 0: never
  double still_step_deg = 20;
  int still_steps = 6;                   // (120 degrees round; from the 34 such stops on record 56 was the most it took)
  double corridor_check_s = 0.2, corridor_len_m = 1.2;
  double pose_stale_s = 0.4, pose_dead_s = 5, state_stale_s = 0.5, unfit_end_s = 5;
  int max_aborted_legs = 6;
  double no_progress_s = 4;  // a leg that has gone under 5 cm in this long (and is not STUCK) is abandoned

  // GO TO A MAP POSE, AND GO HOME (rover-bot#149; docs/2026-12-10-go-home.md). The legs, the stop rules, the stuck and hit handling and the limits are
  // the explorer's own; the goal is a pose of the map (kGoto) or the home marker (kHome: the map's origin, the triangle's centroid, its point along +x).
  ExploreMode mode = ExploreMode::kExplore;
  double goto_x = 0, goto_y = 0;       // kGoto: the goal's place (m, the map's frame) ...
  double goto_heading = 0;             // ... and the heading to end at (rad), used only when goto_heading_set
  bool goto_heading_set = false;
  double goto_tol_m = 0.10;            // arrived: the pose is this near the goal
  double goto_heading_tol_deg = 6;     // ... and, with a heading, within this of it (a pivot when it is not)
  double goto_near_m = 0.30;           // the goal need not be a free cell itself: the reachable cell within this of it with the cheapest way is taken
  // kHome. The marker is where the map says it is (home_x, home_y: the origin) until a sighting (the home fixer's agreeing finds) says otherwise.
  double home_x = 0, home_y = 0, home_heading = 0;  // the triangle's centroid, and the direction of its point (map +x)
  // The distances below that say "old mast" are its values, which are these structs' literals; roverslam sets each from the mount (MountGeometry in
  // mount_geometry.hpp: the detector's window is 0.50 to 1.30 m from the pivot on the old mast, 0.26 to 1.08 m on the new head; rover-bot#226).
  double home_stage_m = 0.85;          // APPROACH: the staging pose is this far in front of the triangle's point side's opposite, facing the point (old mast; new head 0.62)
  double home_stage_min_m = 0.75, home_stage_max_m = 0.90;  // (its bounds, the stage less 0.10 and plus 0.05; the detector's window reaches 1.1 m for the point on the old mast; docs/2026-12-10-go-home.md)
  double home_stage_tol_m = 0.15;      // the staging pose is reached within this
  double home_near_m = 2.0;            // within this of the marker's expected place the rover stands once and looks, before it goes on to the staging pose
  double home_stand_s = 0.8;           // a sighting is stood on this long before the final leg: a home fix needs the rover still 0.5 s, and moves the pose
  int home_search_pivots = 7;          // SEARCH: after the first look, up to this many pivots of the body (home_search_step_deg each) ...
  double home_search_step_deg = 45;    // (the camera sees 54 degrees across: 8 looks of 45 degrees cover the circle with an overlap)
  double home_glimpse_near_m = 0;      // a glimpse farther than this: drive to home_stage_m from it, then stare (0: stare where the rover stands; the new head's mount sets it)
  int home_glimpse_max = 4;           // a glimpse of the triangle (one find) while driving or pivoting stops the rover to look at it, this many times a run
  double home_stare_s = 2.5;          // ... each look standing still, the head ahead, this long (four agreeing finds within 1.5 s at three frames a second)
  double home_search_s = 90;           // ... and at most this long in all; then the marker "was not seen" and the rover parks by its estimate
  double home_sight_age_s = 6;         // FINAL: a sighting this old is still in hand
  double home_max_spread_m = 0.20;     // ... if its finds scatter by no more than this (a cluster that wide is not a triangle's centroid)
  // The tape is in the picture all the way from the staging pose (the old mast's detector finds it from 1.3 m, the floor strip is 0.55 to 0.62 m ahead of the lens), and
  // the floor model does not describe tape: "no floor in the picture" for 3 frames in a row at the staging pose, 0.75 m from the marker, 2026-12-11 (twin
  // batch, seeds 1 and 2: both ended "a camera stop on the last leg" 0 and 0.17 m into it). The no-floor stop is off on the whole final leg, which is
  // never longer than the staging distance plus its tolerance.
  double home_nofloor_exempt_m = 1.10;
  // And any leg of a go-home run that starts, or is, within this of the map's origin by the pose (the detector's far end: 1.3 m on the old mast, 1.08 on the new head): the tape is in the
  // picture, so "no floor" is not "blocked ahead" (twin, 2026-12-11: a rover that stood 0.4 m from the triangle after exploring had every leg to the staging pose
  // stopped 0.00 m into it, "no leg could be driven", 0.9 m from home in 2 of 6 camera-only runs). 0: off.
  double home_nofloor_near_m = 1.30;
  double home_near_cert_m = 0.80;      // ... and the length of such a leg taken as clear (no frame certifies the floor under the tape)
  double home_blind_m = 0.60;         // the last stretch of the final leg is on odometry alone: the camera cannot see the floor nearer than its strip (0.55 to 0.6 m on the old mast, 0.30 on the new head)
  double home_heading_tol_deg = 4;     // the park pivot turns the rover to the point's direction when it is off by more than this
  // The way home is the path the rover drove, backwards (retrace.hpp, docs/2026-12-12-go-home-retrace.md; the trail the explorer is given with set_trail()):
  // the staging pose is a point of it, the approach follows it, and a leg that follows it inside the driven corridor is floor the rover has driven over:
  // "no floor in the picture" and a bottom-row bound do not stop it (a foot the camera measures, the push stop, the tilt stop and the stuck handling do).
  // Off, or with no trail: the planner over the map's free cells, as before.
  bool home_retrace = true;
  double home_retrace_corridor_m = 0.10;  // a place within this of the driven path is on it: the body's half width
  double home_retrace_join_m = 0.60;      // the rover is on the path when the nearest point of it is within this
  // The staging point of the driven path is one this far from the marker, nearest the staging distance: from a point nearer than the first the detector's
  // window has the triangle's near edge outside it, from one farther than the second the point's far end (old mast 0.62 and 1.30, the detector's 0.50 to
  // 1.30 m; the new head 0.38 and 1.08: roverslam sets both from the mount).
  double home_retrace_min_m = 0.62, home_retrace_max_m = 1.30;
  // The one predicate for "this leg can be driven on this map" (corridor_blocked with leg_rules; the leg maker and the abandon check both ask it): the rover's
  // own footprint at the start is the body radius plus this, and in a go-home run the triangle's own cells are those within home_tri_m of the marker.
  double leg_foot_extra_m = 0.05;
  double home_tri_m = 0.35;
  double home_already_m = 0.15;  // a go-home run that begins with the pose this near the origin (the marker under the body) is already home; 0: off
  bool leg_one_predicate = true;  // false: the behaviour before rover-bot#149's loop fix (the abandon check's rules apart from the leg maker's; for the host tests that show the loop)
  int home_retrace_blocks = 2;          // contact stops (or legs that could not be driven) at one place before the planner takes over from there
  // The twin's stand-in for a floor the floor model cannot describe (slam_twin_nofloor_beyond_mm; the twin's profile only, 0 = off, never set on the rover): in a
  // go-home run every camera frame taken farther than this from the map's origin is answered "model does not describe the floor".
  double twin_nofloor_beyond_m = 0;
  // A camera foot on the final leg that is the triangle's tape, not an obstacle (home maps, final leg only, never a blanket exemption): one whose place
  // is within this of the triangle's centroid (the tape reaches 0.17 m from it; the rest is the foot's and the sighting's error); and a foot on the
  // picture's bottom row only when the tape could be that close to the lens (see foot_is_marker). 0: off.
  double home_foot_exempt_m = 0.25;
  // The triangle's place for that exemption is the last agreed sighting's, in the pose's frame: the one the final leg began with, because the finds of a driving
  // rover are blurred and make no new one. A pose that goes on while the body is held carries every foot of the tape away from it: past home_foot_exempt_m the tape is a foot, remembered, and the camera stops the leg short of the marker, inside the blind
  // strip, where no search sees it (rover-bot#149, docs/2026-12-25-held-legs-no-range.md: 14 of the twin's 30 held final legs). On: on the final leg the place
  // is where the latest find put the triangle (single finds, blurred too) as well, as long as that is within home_foot_exempt_m of the leg's line. false: the
  // sighting's place only. On since docs/2026-12-25-held-legs-batch.md: the camera stopped 14 of 21 held legs with it off and 0 of 21 with it on.
  bool home_foot_follow = true;
  double home_final_max_m = 1.05;      // a sighting farther than this from the rover (a glimpse at 1.4 m): once, to the staging pose first, so that the final leg's
                                       // odometry (10 to 40 % short on the twin's flat floor) is over the staging distance and not 1.4 (old mast: 1.05 of a window to 1.3)
  int home_final_tries = 2;           // final legs that may end short of the marker before the run says it cannot get onto it
  // A home fix that moves the map's frame while the final leg is still turning to its heading, or in its first centimetres, ends it: the rover looks again, sets
  // the leg up again, and that was counted as a second try of which nothing had been driven ("the last leg to it could not be driven" with the marker in view:
  // the twin's push batch of 2026-12-25, far-B 03 and 10, rover-bot#149). A final leg the frame's change ends before the pose has moved home_final_driven_m
  // from where the leg began gives its try back, at most home_final_back_max times in a go-home run (a stream of fixes must not go on for ever). A leg
  // ended by anything else is counted, a fix after it or not.
  double home_final_driven_m = 0.05;
  int home_final_back_max = 3;
  // A temporary wheel hold on the final leg (a draggy gearmotor, a carpet edge) fires the push stop, whose own mark ahead of the body then refuses the second
  // try ("the map changed under the leg" after 0.1 s) unless it lies within home_tri_m of the marker: of the twin's 12 pilot attempts with the new head, 8 had a
  // push stop on the final leg and 4 of them ended "no way onto the home marker" 0.5 to 1.0 m from home (rover-bot#149). On: the first push stop on a final leg of
  // a go-home run stops, backs off and counts (stall_stops, max_stucks) as ever but leaves no mark, so the second try is driven; a second one marks. The mark is
  // only held back: it is made after all when the back-off is not known to have freed the rover (pinned, cut short, or the run ends in it). false: every push stop marks.
  // On since docs/2026-12-25-final-leg-push-stop.md: with it off 32 of 32 attempts gave up after such a stop, with it on 1 of 20.
  bool home_push_again = true;
  // The pose's own scale, learned from the home fixes of the run (docs/2026-12-11-park-error.md): between two fixes the rover drove E by the pose, and the second fix
  // moved the pose along that stretch by A: the stretch was E + A. The ratio over the run (true / by the pose) is what the final leg is driven by: its length is
  // d / scale. On the twin it was 1.1 to 1.9 (a 0.47 m park error from a 1.17 m final leg); on the real rover the carpet reads 22 % long by the floor scale.
  // A stretch counts when it is at least home_scale_min_m long, roughly straight (the path no more than 1.6 times the net) and the fix moved the pose mostly
  // along it (across at most 0.04 + a quarter of E). 0: off (scale 1).
  // The final leg also follows the marker's own range while its finds go on (final_servo): its end is the latest range, and the range closed over the pose's
  // travel (at least home_servo_min_m of it) is the leg's scale. home_servo off: the leg is as long as the first sighting said, by the run's scale.
  bool home_servo = true;
  double home_servo_min_m = 0.15;
  // A stall is not a scale (rover-bot#149, docs/2026-12-21-final-leg-stall.md). Over each home_servo_min_m of the pose's travel on the final leg the marker's
  // range must close by at least home_servo_stall_share of that travel (half the least believable scale, home_scale_lo; the other half is the glimpses'
  // scatter). When it does not, the pose went on while the body did not (the twin, 2026-12-20: 0.32 m of pose in 4.4 s with the wheels still): that is a
  // stall on the final leg, counted (home_leg_stalls) and named in the log; the leg's scale goes back to the last one measured over travel that passed
  // this check (the one it began with, until a stretch passes) and is measured again from that find, and the leg's end still follows the latest range. A
  // scale under home_scale_lo is then never learnt (it was clamped to home_scale_lo, and the twin's leg grew from 0.77 to 1.47 m). 0: off (no stall check;
  // a ratio under home_scale_lo is clamped to it). Either way, the final leg driven again after a turn keeps the length the servo last set.
  double home_servo_stall_share = 0.3;
  // A hold that moves the pose only a little (0.16 to 0.24 m of it) can fall across two of the stall check's blocks, each filled out by real closing travel on
  // one side of the hold, so neither fails and the stall is not counted (rover-bot#149, docs/2026-12-24-fallback-and-gains-batches.md: the twin's B legs 12#1
  // and 14#2 learnt a scale over the held travel and parked 0.36 m past the triangle). On: the check slides. At every find it looks at the stretch back to the
  // latest earlier find at least home_servo_min_m of the pose's travel behind (history since the leg began or the last stall), with the same test and the
  // same consequences. Needs home_servo_stall_share above 0. false: the blocks. On since docs/2026-12-25-held-legs-batch.md, which also has what it does not cure:
  // the scale measured again after a stall can read low (x0.6 to 0.75), and the leg then ends 0.2 to 0.4 m past the marker, with either check.
  bool home_stall_sliding = true;
  // After a stall the scale is measured again, and over only home_servo_min_m of the pose's travel, just as the wheels let go, it often reads x0.60 to 0.75 while
  // the blind part that follows is driven at about the truth (x0.98): the leg ends 0.2 to 0.4 m past the marker (rover-bot#149,
  // docs/2026-12-25-held-legs-batch.md). Rebuilt over the recorded finds of the twin's batch of 2026-12-25: 14 of 58 held legs past by over 0.15 m, 4 when 0.25 m
  // of travel is asked for after a stall; a free leg counts no stall and does not change. Over 0: once a stall has been counted on this final leg, the scale is
  // learnt only over at least this much of the pose's travel since the measure began (home_servo_min_m if that is larger), and the held scale stays until then.
  // Before any stall on the leg nothing changes. 0: off, home_servo_min_m after a stall too.
  // Off: at 0.25 the twin's low scales went (5 of 38 held attempts to 0 of 38), but a scale learnt low as the hold begins is then never corrected, and the host
  // test's short holds end farther off (docs/2026-12-25-stall-relearn.md).
  double home_stall_relearn_m = 0;
  // The scale held at a stall can itself be low: the finds made as the hold begins, before the stall check fails, read some of the held travel (x0.99, then
  // x0.91, then x0.85, each stretch still passing the check), and with home_stall_relearn_m that low scale is then never corrected (rover-bot#149,
  // docs/2026-12-25-stall-relearn.md). Over 0: when a stall is counted, the leg's scale goes back to the one in force at the pose's travel where the
  // stretch that failed began, less home_servo_min_m (one stall window further back: a scale learnt at a find is over the travel up to it), or the leg's first
  // scale if none was learnt that early, but never below the one held (a hold only lowers a scale; going lower lost a true x1.5 learnt before a late false
  // stall); then, as home_stall_relearn_m, a scale is learnt again only over at least this much travel (home_servo_min_m or home_stall_relearn_m if larger).
  // Before any stall on the leg nothing changes. 0: off (the scale goes back to good_scale_, the last one that passed).
  // On at 0.25 since 2026-12-26: on a twin batch with a forced hold, held legs ending over 0.15 m past 5 of 43 against 11 of 42 with it off, over 0.15 m off
  // either way 12 against 20 (docs/2026-12-26-stall-scale-restore.md). On that twin the scale gone back to was always the leg's first, x1.00.
  double home_stall_restore_m = 0.25;
  // A park the pose puts farther than this from where the final leg would have ended on the marker (the leg's start plus the finds' vector to the marker
  // over the leg's scale: a leg the finds say is d long is d / scale by the pose) is not reported "parked on the marker": the end text says by how much and
  // the park error includes it (home_park_off_m). Over 42 final legs of test_go_home_twin (2026-12-20) the gap was at most 0.05 m on every leg that ran freely;
  // 0.15 m is the twin's parking bar. 0: off.
  double home_park_off_m = 0.15;
  // The check above can only see what the finds showed. Over the blind part it compares the pose with itself, so a body held there is reported "parked on the
  // marker" (docs/2026-12-25-held-legs-no-range.md: 0.38 and 0.33 m short; the finds ended in the hold). On (over 0): "parked on the marker" is said only when the
  // finds showed the range close by at least this since the drive began, or since the last stall on the leg; else the end text says the range was not seen
  // to close, and the park error includes the last range. 0: off.
  double home_park_closed_m = 0;
  double home_scale_min_m = 0.12;
  double home_scale_lo = 0.6, home_scale_hi = 2.2;
  double home_odo_err = 0.04;         // the odometry's error as a share of the distance driven blind (the recordings drifted 0.13 to 1.6 m in 50 m: 0.3 to 3 %)
  // slam_explore_return_home: an exploring run that ends in order (time limit, explored, give-up: never a stuck or lost end, a Stop or a lost control)
  // goes home before it reports its end, in up to return_home_s more seconds (and return_home_path_m more of path).
  bool return_home = false;
  double return_home_s = 180;
  double return_home_path_m = 12;

  // WHERE NEXT, AND WHO SAYS (rover-bot#148, robo-control#122; docs/slam.md "Exploring", docs/2026-12-09-explore-director-rover.md).
  // Each time a plan has a frontier to go for, the choice among the frontiers the planner can reach is made here:
  //   director    kDirectorOnboard (default; also unspecified): the rover's own rule, nothing published. kDirectorExternal: with two or more
  //               reachable frontiers the explorer publishes them (ExploreOffer) and STANDS (phase kChoose, wheels zero, the Intent heartbeat
  //               going) for at most director_wait_s (the first decision of a run: director_first_wait_s, the model may be cold) for a
  //               choice; a valid one (an offered, reachable id) is taken at once, anything else (nothing, late, 0, an id not offered or
  //               not reachable, another decision's or map's) is the own rule's pick and says which. With one reachable frontier it
  //               does not ask. The rover still plans the way and keeps every safety rule: the choice is among frontiers it accepted.
  //   offer_max   candidates in an offer: the nearest by way and the largest, the own pick among them (12)
  //   match_r_m   a frontier within this of one seen at an earlier decision of the run is the same (it keeps its id as the map grows)
  //   rank_gain   the own rule ranks by cost minus rank_gain_weight (m per m2) times the unseen floor a look from where it would stand
  //               would show (view_gain.hpp: gain_range_m, the camera's certifying range, within gain_half_deg of the bearing to the
  //               frontier), instead of the nearest alone. Off (default): the nearest.
  std::uint32_t director = kDirectorOnboard;
  double director_wait_s = 8;
  double director_first_wait_s = 12;
  int offer_max = 12;
  double match_r_m = 0.5;
  bool rank_gain = false;
  double rank_gain_weight = 1.5;
  double gain_range_m = 0.75;
  double gain_half_deg = 35;

  // The gyro the real hub delivers: it is away for about half of the time the wheels are driven, in gaps of 0.3 s to 6.5 s, and not at rest
  // (docs/2026-12-07-explorer-gyro-dropouts.md). While it is away the filter turns on the camera and the motor model alone.
  bool gyro_hold = true;                 // stop the wheels while the gyro is away, and drive on when it is back (the head, sweeps and settling go on)
  int gyro_resume_frames = 2;            // pose frames in a row with the gyro back before it drives on
  double gyro_wait_s = 9;                // the gyro away this long at rest (the hub's longest gap was 6.5 s) ends the run
  double gyro_window_s = 40;             // the share of the wanted driving the gyro was away is taken over about this long (a decaying sum)
  double gyro_min_driven_s = 20;         // ... judged once this much driving was wanted (8 s ended a twin run on a first burst and a 6 s gap) ...
  double gyro_max_away = 0.85;           // ... and over this share ends the run: the hub is too far gone for this to be exploring (0: no limit)

  // Stations.
  double settle_s = 0.6;
  double sweep_half_deg = 70;
  double sweep_rate_dps = 55;
  double sweep_hold_s = 0.3;
  double post_sweep_s = 0.5;  // for the mapper to take the last readings before the plan
  double look_r_m = 0.8;     // a station's sweep settles frontier cells within this ...
  double look_beam_deg = 15;  // ... and within the sweep's half-angle plus this (the sonar's beam)

  // Taking and giving up control.
  double ready_wait_s = 15;
  double take_wait_s = 3;
  double home_wait_s = 4;
  double intent_period_s = 0.05;

  // Breakaway (breakaway.hpp): the level is raised while a move is asked for and not seen. The caps are the kinds' own (forward and
  // reverse: max_pwm over the firmware's, pivots: pivot_cap_level); `ba` carries the timing (wait 0.40 s, then 0.05 every 0.20 s,
  // blocked after 1.0 s at the cap) and its own caps are overwritten from these.
  BreakawayParams ba;
  double move_v_mps = 0.03;      // "moving" forward or back: the filter's speed over this, half the creep (0.06) and under the fits' 0.04
  double move_w_rps = 0.07;      // "moving" in a pivot: the filter's turn rate over this (4 deg/s: the old stall check's 3 deg in 0.8 s)
  int move_frames = 2;           // pose frames in a row (about 0.13 s at 15 a second): one noisy frame neither starts nor stops a count
  double stuck_backstop_s = 4.0; // the filter's STUCK this long ends a leg whatever the level (it cannot be at the cap and unseen forever)

  // THE TILT BACKSTOP AND THE PUSH STOP (rover-bot#123, docs/2026-12-11-tilt-stop.md; slam_tilt_stop = off | watch | stop). What the camera cannot see
  // (a low edge a wheel climbs, a thin leg the body levers up on) leaves the body tilted (tilt_watch.hpp: over 6 degrees for 0.2 s, by the accelerometer
  // and the game rotation vector both). In `kStop` a trip in a turn or a drive stops it at once and is handled like a STUCK: back off, mark the cell
  // ahead as found by contact (the no-go capsule and the map's stuck layer), sweep, plan; it is counted as tilt_stops and named in the log. If the body is
  // still tilted when the back-off ends it waits tilt_settle_s for the unit to clear, backs off once more, harder (tilt_retries times at
  // tilt_retry_level for tilt_retry_s), and then ends the run ("tilted: not recovering": a person is needed). The PUSH STOP is the same handling for a
  // leg that is commanded forward at a level of stall_level or more and has not made stall_mark_m of new ground for stall_wait_s (over the whole of the
  // 2026-12-09 to 12-11 recordings the highest level at which a leg broke away was 0.55 and no start went 0.8 s without 2 cm over 0.60 but a real stall).
  // `kWatch`: the trips are counted and logged, nothing is done. `kOff`: not even that.
  enum class TiltMode : std::uint8_t { kOff, kWatch, kStop };
  TiltMode tilt_mode = TiltMode::kOff;  // off here: a run's settings turn it on (main.cpp: slam_tilt_stop; the twin and the tests' own)
  double tilt_settle_s = 1.0;
  int tilt_retries = 1;
  double tilt_retry_level = 0.65;
  double tilt_retry_s = 1.5;
  // The level is a PWM share, so the same level gives less torque as the pack sags: the push stop's level is stall_level at stall_ref_v and scales by
  // stall_ref_v over the pack voltage (clamped to stall_pack_min_v .. stall_pack_max_v): 0.595 at 12.5 V, 0.661 at 11.25 V (a start that breaks away
  // at 0.55 on 12.5 V needs about 0.61 there). A pack reading the explorer has not had yet counts as the lowest.
  double stall_level = 0.60;
  double stall_ref_v = 12.4;
  double stall_pack_min_v = 11.0, stall_pack_max_v = 12.6;
  double stall_wait_s = 0.8;
  double stall_mark_m = 0.02;

  // WHAT AFTER A CONTACT STOP'S BACK-OFF THAT DID NOT FREE THE ROVER (rover-bot#123, docs/2026-12-11-contact-backoff.md). A contact stop (the push stop,
  // the tilt stop) backs off; the back-off is measured over its own time: the rover is freed if the pose moved contact_moved_m or more, or the gyro
  // turned it contact_turned_deg or more. Not freed: ONE stronger back-off (contact_strong_level for contact_strong_s: the tilt retry's own, under the
  // reverse cap that the breakaway ladder works to), then ONE turned back-off (a reverse at contact_turn_level with a bias contact_turn_bias on one
  // wheel, the right gearmotor's side first since it is the draggy one, then the other side, contact_turn_s each); not freed by that either:
  // the run ends "pinned: back-off did not free the rover". 0.03 m is under the 10th percentile of the 182 back-offs of the 2026-12-10/11 recordings
  // (median 0.072; the pinned one 0.007). contact_escalate = false gives the single back-off back.
  bool contact_escalate = true;
  double contact_moved_m = 0.03;
  double contact_turned_deg = 10.0;
  double contact_strong_level = 0.65;
  double contact_strong_s = 1.5;
  double contact_turn_level = 0.55;
  double contact_turn_bias = 0.12;
  double contact_turn_s = 0.9;

  PlanParams plan;
};

struct ExploreStats {
  std::uint64_t plans = 0, legs = 0, legs_done = 0, stations = 0, stucks = 0, range_stops = 0, map_abandons = 0,
                lost_stops = 0, pivot_stalls = 0, no_progress = 0, intents = 0, creep_ticks = 0, frame_changes = 0, frame_replans = 0;
  std::uint64_t off_limits_sets = 0;      // new off-limits lists the console set during the run (set_off_limits)
  std::uint64_t off_limits_abandons = 0;  // ... after which the leg being turned to or driven met one and was abandoned
  std::uint64_t revisit_trips = 0;    // trips to an earlier place because the pose was UNCERTAIN (the revisit rule)
  std::uint64_t revisit_arrivals = 0; // ... that arrived and swept
  std::uint64_t revisit_cleared = 0;  // ... after which the pose was no longer UNCERTAIN
  std::uint64_t match_looks = 0;      // second sweeps turned to an earlier station's heading (ExploreConfig::match_look)
  std::uint64_t uncertain_ticks = 0; // ticks of a run that went on with the pose UNCERTAIN (past the soft sd limit, short of LOST): the soft state
  std::uint64_t gyro_holds = 0;       // times the wheels were held for the gyro (gyro_gate)
  double gyro_hold_s = 0;             // ... and the seconds spent holding them
  std::uint64_t hit_legs = 0;        // legs ended by the hit rule (moving, then still with the wheels driven)
  std::uint64_t blind_creep_ticks = 0;  // drive ticks at the creep because the sonar had no echo ahead (camera mode: no frame vouched)
  std::uint64_t range_stops_camera = 0;  // the share of range_stops that came from the camera (range_stops is the total)
  std::uint64_t probes = 0, probes_crossed = 0, probes_contact = 0;  // creeping probes begun, moved freely the whole way, ended by contact (or the ladder's cap)
  std::uint64_t probes_tof_refused = 0, probes_tof_halted = 0;  // probes the sensor did not allow (tof_probe.hpp), and ended by it while creeping
  std::uint64_t start_creeps = 0, start_creeps_done = 0, start_creeps_contact = 0;  // creeping first legs begun, driven to their end, ended by contact (push, tilt, stuck, hit)
  std::uint64_t seam_legs = 0;          // legs ended at a seam, the end of certified floor (slam_floor_seam = cross; not an obstacle: no capsule, no give-up)
  std::uint64_t camera_blind_legs = 0;  // legs ended because the camera had not vouched for the way for camera.blind_travel_m
  std::uint64_t camera_frames_used = 0;  // camera frames the explorer was given that the follower followed (status "used")
  std::uint64_t range_stops_tof = 0;     // the share of range_stops that came from the time-of-flight sensor (an obstacle or a drop)
  std::uint64_t tof_drop_stops = 0;      // ... of them, for a drop (the floor ends)
  std::uint64_t tof_frames_used = 0;     // sensor frames the explorer was given that the mapper placed
  std::uint64_t tof_frames_old_at_judge = 0;  // frames the leg's stop judged that were older than tof.fresh_s by their own time (judged by their hand-over: rover-bot#240)
  std::uint64_t tof_corroborated = 0;    // camera frames whose foot stop or slow-down the sensor's return took over
  std::uint64_t tof_slow_ticks = 0;      // drive ticks at the creep because the sensor saw an obstacle inside the slow-down distance
  std::uint64_t blocked_legs = 0;    // drive legs given up because the controller said blocked, or STUCK at the cap (a share of `stucks`)
  std::uint64_t legs_rolled = 0;     // legs carried on from where the rover was at their end, with no station (ExploreConfig::roll_legs)
  std::uint64_t fwd_stations = 0;   // stations that were a forward look (no sweep of the head): camera mode, ExploreConfig::fwd_look
  std::uint64_t giveups = 0;         // frontiers given up: looked at three times (camera mode), or stopped on twice on the way to it
  std::uint64_t retry_passes = 0;    // times the given-up frontiers were forgotten and tried again
  std::uint64_t uncertified_ends = 0;  // runs that ended with open floor the camera could not certify (not "explored")
  std::uint64_t camera_stops_not_aborted = 0;  // camera stops that did not count toward "no leg could be driven"
  std::uint64_t camera_nofloor_stops = 0;  // stops for frames with no floor in them (camera.nofloor_frames in a row): "blocked ahead"
  std::uint64_t tilt_trips = 0;      // times the tilt watch tripped while the explorer ran (whatever it was doing, and in watch mode)
  std::uint64_t tilt_stops = 0;      // legs and pivots ended by a trip (ExploreConfig::tilt_mode = kStop): handled like a STUCK, counted apart
  std::uint64_t tilt_retries = 0;    // second, harder back-offs after the first left the body tilted
  std::uint64_t contact_strong = 0;  // stronger back-offs after a contact stop's first back-off moved the rover less than contact_moved_m
  std::uint64_t contact_turned = 0;  // turned back-offs after the stronger one did not free it either
  std::uint64_t contact_pinned = 0;  // runs ended "pinned: back-off did not free the rover"
  std::uint64_t stall_stops = 0;     // legs ended by the push stop: commanded at stall_level or more and no new ground for stall_wait_s
  std::uint64_t camera_start_stops = 0;  // camera stops with under start_stop_m travelled: no back-off, a quick station (ExploreConfig::fast_start_stops)
  std::uint64_t quick_stations = 0;      // ... the stations they made (settle, post, plan: the head did not sweep)
  std::uint64_t lost_giveups = 0;        // frontiers given up because VISION_LOST kept stopping the legs from one place (ExploreConfig::lost_leg_giveup)
  std::uint64_t still_refusals = 0;      // ... and because the sweep after such a stop had nothing to track on the way: no leg set off (ExploreConfig::still_view)
  std::uint64_t still_looks = 0;         // short turns to sweep from another heading, with nothing else to go for (ExploreConfig::still_steps)
  std::uint64_t object_giveups = 0;     // frontiers given up because the camera had stopped legs at the same object before (ExploreConfig::object_giveup)
  std::uint64_t second_looks = 0;        // times "no leg could be driven" was put off for a second round (ExploreConfig::second_looks)
  std::uint64_t marks_lifted = 0;        // camera marks lifted by frames that followed the floor through them (ExploreConfig::mark_contra_frames)
  std::uint64_t faces_marked = 0;        // no-floor faces remembered for the next runs (ExploreConfig::carry_faces)
  std::uint64_t faces_carried = 0;       // ... and those this run started with
  int frontiers_left = 0;           // at the end of a run that ended for want of certified floor: the frontiers there were
  std::uint64_t breakaways = 0;       // drives in which the level was raised and the rover then moved (a floor was learned)
  std::int64_t plan_ns_sum = 0, plan_ns_max = 0;
  double path_m = 0;
  // Decisions (rover-bot#148): each time a plan chose a frontier to go for. `choice_by[ChoiceSource]` counts them by who chose (index
  // kChoiceOnboard ... kChoiceNoneHeard); `asked` those whose offer went out; `waited` the seconds the rover stood waiting for a director.
  std::uint64_t decisions = 0, decisions_asked = 0, choice_by[6] = {0, 0, 0, 0, 0, 0};
  std::uint64_t director_differed = 0;  // choices of the director's that were not the own rule's pick
  double wait_sum_s = 0, wait_max_s = 0;
  // Going to a pose and going home (rover-bot#149): the run.txt's home_* counters beside the home service's
  std::uint64_t goto_plans = 0, goto_legs = 0, goto_no_way = 0;       // plans to a goal, the legs they made, the plans that found no way
  std::uint64_t goto_blind_legs = 0;   // legs driven on the wheels because VISION_LOST stopped the same leg three times at one place
  std::uint64_t home_glimpse_approaches = 0;  // glimpses farther than home_glimpse_near_m that the rover drove nearer to before it stared
  std::uint64_t home_glimpses = 0, home_glimpses_acted = 0;  // single finds of the triangle told to a go-home run; the ones it stopped to look at
  std::uint64_t home_runs = 0, home_approach_legs = 0, home_near_looks = 0, home_search_steps = 0, home_search_pivots = 0, home_sightings = 0,
                home_sightings_dropped = 0, home_replans_after_fix = 0, home_final_legs = 0, home_feet_exempt = 0, home_stage_fallbacks = 0,
                home_not_seen = 0, home_parked = 0, home_park_pivots = 0, home_scale_stretches = 0, home_servo_updates = 0;
  std::uint64_t home_final_given_back = 0;  // final legs a change of the map's frame ended before they were driven, whose try was given back
  std::uint64_t home_leg_stalls = 0;   // stretches of a final leg where the marker's range did not close as the pose travelled (home_servo_stall_share)
  // The retrace (retrace.hpp): legs driven along the driven path; plans made on it (the run's first, and a rejoin); runs that gave it up for the planner;
  // the staging pose was a point of the driven path (1) or a ring place (0); bottom-row bounds not taken for a foot on such a leg; no-floor stops not made.
  std::uint64_t home_retrace_legs = 0, home_retrace_plans = 0, home_retrace_fallbacks = 0, home_retrace_bounds_ignored = 0, home_retrace_nofloor_frames = 0;
  bool home_stage_on_path = false;
  std::uint64_t leg_refused = 0;           // legs the planner offered that the map's own check refuses (never driven: shortened, or a way round asked for)
  std::uint64_t leg_refusal_marks = 0;     // places marked where a leg was refused or abandoned by that check
  std::uint64_t goto_same_leg_guards = 0; // the same leg begun three times from one place without moving: given up (act_on_plan)
  std::uint64_t twin_nofloor_frames = 0;  // camera frames answered as the model's rejection by the twin's stand-in (twin_nofloor_beyond_m)
  double home_retrace_path_m = 0;      // the path the retrace planned, from the rover to the staging pose
  double home_leg_scale = 1.0;         // the final leg's pose scale (the marker's range closed over the pose's travel; the run's scale before the finds say)
  double home_scale = 1.0;            // true / by the pose, over the home fixes of the run (explorer.hpp home_scale_min_m)
  double home_approach_s = 0, home_search_total_s = 0, home_final_s = 0;  // seconds in each phase
  double home_stage_bearing_deg = 0;   // the staging pose's bearing round the marker, from the side opposite the point (180: in front of the point, looking back at it)
  double home_park_err_m = 0;          // the park error it estimated
  double home_park_off_m = 0;          // at a park on the marker: how far the pose was from where the final leg would have ended on it (ExploreConfig::home_park_off_m)
  bool home_seen = false;              // the marker was seen and agreed on during this run's homing
};

class Explorer {  // NOLINT(clang-analyzer-optin.performance.Padding)
 public:
  enum class Phase : std::uint8_t {
    kWaiting, kTaking, kSettle, kSweep, kPost, kPlan, kTurn, kDrive, kBackoff, kFinish, kEnded,
    kChoose  // standing, the offer out, waiting for the director's choice (ExploreConfig::director)
  };

  Explorer(const ExploreConfig& cfg, ExploreSink* sink)
      : cfg_(cfg), sink_(sink), coast_tau_(cfg.coast_tau0_s), trim_(cfg.steer_trim0), gyro_(cfg.gyro_window_s) {
    const double cell = 0.05;
    // (no box: room for the longest side the planner is ever given, kExploreBoxMaxSide_m; a map longer than that is planned in a window)
    const double side_m = cfg_.has_box ? std::max(cfg_.box_x1 - cfg_.box_x0, cfg_.box_y1 - cfg_.box_y0) : kExploreBoxMaxSide_m;
    max_cells_ = static_cast<std::size_t>(std::ceil(side_m / cell)) + 4;
    planner_.reset(new GridPlanner(max_cells_, max_cells_, 32, 4096));
    if (cfg_.home_retrace) retrace_.reset(new Retrace<kTrailCapacity>());  // (allocates: once a run)
    view_.reset(new ViewGainEstimator(static_cast<float>(cell), 1.5f));  // the unseen floor a look from a frontier's place would show (decide())
    planner_->set_off_limits(&cfg_.off_limits);  // the operator's rectangles (cfg_ outlives the planner); none: an empty list
    cfg_.plan.patch_x = cfg_.home_x;  // the home triangle is the one patch of unknown floor a rover is put down on (PlanParams::start_unknown_m)
    cfg_.plan.patch_y = cfg_.home_y;
    BreakawayParams bp = cfg_.ba;
    bp.cap[static_cast<int>(MoveKind::kForward)] = bp.cap[static_cast<int>(MoveKind::kReverse)] =
        static_cast<float>(cfg_.max_pwm / cfg_.pwm_max_firmware);
    bp.cap[static_cast<int>(MoveKind::kPivotLeft)] = bp.cap[static_cast<int>(MoveKind::kPivotRight)] = static_cast<float>(cfg_.pivot_cap_level);
    ba_ = Breakaway(bp);
    cap_fwd_ = static_cast<double>(bp.cap[0]);
    // The owner's limit (rest at most 0.10 m from the object): roverslam refuses such a setting before it gets here (main.cpp, rover_conf.hpp);
    // an Explorer given one anyway holds the limit and says so (camera_config_ok()).
    if (!rest_gap_valid(cfg_.camera.rest_gap_m)) {
      camera_config_ok_ = false;
      cfg_.camera.rest_gap_m = std::min(std::max(cfg_.camera.rest_gap_m, 0.0), kMaxRestGapM);
    }
    limit_s_ = cfg_.max_run_s;
    path_limit_m_ = cfg_.max_path_m;
    goto_on_ = cfg_.mode != ExploreMode::kExplore;
    if (cfg_.mode == ExploreMode::kHome) start_home(0);
    goal_x_ = cfg_.goto_x;
    goal_y_ = cfg_.goto_y;
  }
  // False when the camera's rest gap given was over kMaxRestGapM (0.10 m) or negative: it was held at the limit.
  bool camera_config_ok() const { return camera_config_ok_; }

  // The floors the breakaway controller has learned (forward, reverse, pivot left, pivot right), for saving with the map, and
  // the ones a run starts from (restored from the map, or from the last saved ones).
  void floors(float out[kMoveKinds]) const {
    for (std::size_t k = 0; k < kMoveKinds; ++k) out[k] = ba_.floor_of(static_cast<MoveKind>(k));
  }
  void set_floors(const float in[kMoveKinds]) {
    for (std::size_t k = 0; k < kMoveKinds; ++k) ba_.set_floor(static_cast<MoveKind>(k), in[k]);
  }
  // The map's surface and stuck layers (mapper.hpp), read by the planner as a soft cost (grid_planner.hpp). Null: no cost.
  void set_layers(const TileGrid* surface, const TileGrid* stuck) { planner_->set_layers(surface, stuck); }
  // The mapper's driven path (trail.hpp), read on the thread that ticks (rs-map's: the trail's writer too). Null: no trail, Go home plans over the map.
  void set_trail(const Trail<kTrailCapacity>* trail) { trail_ = trail; }
  // The off-limits rectangles the console set while the run is on (MapCommand SET_OFF_LIMITS, explore_service.hpp), on the thread that
  // ticks: in force from now. The planner reads the list at its next plan (it holds a pointer to cfg_'s), the corridor check at its
  // next look. A leg being turned to or driven whose rest comes within the body's radius of a rectangle is abandoned at once (stop,
  // sweep, plan), as one the map changed under is (a rover that is that near one already: the next plan is the planner's way out).
  void set_off_limits(std::int64_t now, const OffLimits& list) {
    cfg_.off_limits = list;
    inside_noted_ = false;
    ++stats_.off_limits_sets;
    const bool on_leg = phase_ == Phase::kDrive || (phase_ == Phase::kTurn && after_ == After::kDrive);
    if (!on_leg || !cfg_.off_limits.segment_near(pose_.x, pose_.y, leg_.x, leg_.y, cfg_.plan.body_radius_m)) return;
    ++stats_.off_limits_abandons;
    note("explore: the off-limits rectangles changed and the leg meets one: abandoned");
    abandon_leg(now);
  }

  void set_clock(ClockFn c) { clock_ = c; }

  // ---- inputs, each with the time it arrived (the boot clock) ----
  void on_pose(std::int64_t now, const ExplorePose& p) {
    if (p.valid && have_pose_ && pose_.valid) {
      const double d = std::hypot(p.x - pose_.x, p.y - pose_.y);
      if (d < 0.5) stats_.path_m += d;
    }
    // "Moving", per kind of move, counted in frames: the filter's own speed and turn rate against the thresholds, the filter not
    // saying STUCK (it zeroes v and w while it does; the flag is what says the camera, the gyro and the sonar agree on rest).
    const bool ok = p.valid && !(p.flags & kFlagStuck);
    const bool seen[kMoveKinds] = {ok && p.v > cfg_.move_v_mps, ok && p.v < -cfg_.move_v_mps, ok && p.w > cfg_.move_w_rps,
                                   ok && p.w < -cfg_.move_w_rps};
    for (std::size_t k = 0; k < kMoveKinds; ++k) mv_frames_[k] = seen[k] ? mv_frames_[k] + 1 : 0;
    fast_run_ = (p.valid && p.v > cfg_.hit_fast_mps) ? fast_run_ + 1 : 0;
    if (fast_run_ >= 3) fast_t_ = now;  // three frames in a row: moving, not one noisy frame of the filter's speed
    if (!(p.valid && std::fabs(p.v) < cfg_.move_v_mps)) still_t_ = 0;
    else if (still_t_ == 0) still_t_ = now;
    track_gyro(p);
    if (!tilt_init_) {  // trips before this run began are not this run's
      tilt_init_ = true;
      tilt_seen_ = p.tilt_trips;
    }
    if (home_ && p.valid) note_pose_scale(p);
    if (still_only_ && !moving_phase() && p.view_known) swept_.add(cfg_.still_view, p.pan_deg, p.pan_change_deg, p.far_turn, p.floor_fit);
    pose_ = p;
    pose_rx_ = now;
    have_pose_ = true;
  }
  // The map's frame moved under the rover (a correction: live_correction.hpp; the poses from now on are in the corrected frame). A turn
  // or a leg in flight was planned in the old one: it is given up and planned again from where the rover is, in the new frame.
  // The pose's scale from the home fixes (home_scale_min_m): the path since the last fix, and at a fix (the next pose is in the new frame, the rover stood) how far
  // along the stretch the fix moved it.
  void note_pose_scale(const ExplorePose& p) {
    if (have_pose_ && pose_.valid && !fix_wait_) {
      const double d = std::hypot(p.x - pose_.x, p.y - pose_.y);
      if (d < 0.5) scale_path_ += d;
    }
    if (!fix_wait_) return;
    fix_wait_ = false;
    const double mx = p.x - fix_old_x_, my = p.y - fix_old_y_;
    if (scale_ref_set_ && cfg_.home_scale_min_m > 0) {
      const double ex = fix_old_x_ - scale_ref_x_, ey = fix_old_y_ - scale_ref_y_;
      const double e = std::hypot(ex, ey);
      if (e >= cfg_.home_scale_min_m && scale_path_ <= 1.6 * e + 0.1) {
        const double along = (mx * ex + my * ey) / e;
        const double across = (-mx * ey + my * ex) / e;
        const double t = e + along;
        if (std::fabs(across) <= 0.04 + 0.25 * e && t > 0.4 * e && t < 3.0 * e) {
          scale_est_ += e;
          scale_true_ += t;
          stats_.home_scale = clampd(scale_true_ / scale_est_, cfg_.home_scale_lo, cfg_.home_scale_hi);
          ++stats_.home_scale_stretches;
          note("explore: home: the pose's scale: a stretch of %.2f m by the pose was %.2f m by the fix; over the run the pose reads x%.2f", e, t, stats_.home_scale);
        }
      }
    }
    scale_ref_x_ = p.x;
    scale_ref_y_ = p.y;
    scale_ref_set_ = true;
    scale_path_ = 0;
  }
  void on_frame_change(std::int64_t now) {
    if (home_) {
      fix_wait_ = true;
      fix_old_x_ = pose_.x;
      fix_old_y_ = pose_.y;
    }
    ++stats_.frame_changes;
    have_glimpse_ = false;  // (its place is in the old frame)
    glimpse_leg_ = false;
    if (have_sight_) {  // the sighting is in the old frame (a home fix moved the pose, or a correction did): the finds that follow make a new one
      have_sight_ = false;
      sight_seen_t_ = 0;
      if (home_) ++stats_.home_sightings_dropped;
    }
    if (home_ && hp_ == HomePhase::kSearch) {  // a home fix taken while it stood and looked: the staging pose is planned again in the new frame
      ++stats_.home_replans_after_fix;
      near_search_ = false;
      hp_ = HomePhase::kApproach;
      note("explore: the map frame moved (a home fix): the staging pose is planned again");
    }
    if (rt_state_ == RtState::kActive) {  // the plan is in the old frame (the trail is not moved by a correction): planned again from the pose
      rt_state_ = RtState::kNone;
      rt_leg_open_ = false;
    }
    // The final leg still under way (turning to it or driving it: after a stop of any other kind the phase is another) and hardly driven: its try is given
    // back (home_final_driven_m). The pose and the leg's start are both still in the old frame here.
    if (final_leg_ && (phase_ == Phase::kTurn || phase_ == Phase::kDrive) && after_ == After::kDrive && final_back_ < cfg_.home_final_back_max) {
      const double driven = std::hypot(pose_.x - final_sx_, pose_.y - final_sy_);
      if (driven < cfg_.home_final_driven_m) {
        --final_tries_;
        ++final_back_;
        ++stats_.home_final_given_back;
        note("explore: home: the map frame moved with %.2f m of the final leg driven: its try is given back (%.0f of %.0f)", driven,
             static_cast<double>(final_back_), static_cast<double>(cfg_.home_final_back_max));
      }
    }
    final_leg_ = false;
    retrace_leg_ = false;
    creep_leg_ = false;
    park_check_ = false;  // (the final leg's start and the marker it aimed at are in the old frame)
    if (phase_ == Phase::kTurn || phase_ == Phase::kDrive) {
      ++stats_.frame_replans;
      if (still_turn_) return begin_station(now, false);  // (still_step's: the sweep from before it says nothing of where it stands now)
      phase_ = Phase::kPlan;
      t_phase_ = now;
      have_target_ = false;
      set_cmd(0, 0, 0);
    }
  }
  void on_state(std::int64_t now, const BusState& s, const explore_wire::StateStatusIn& st) {
    have_state_ = true;
    state_rx_ = now;
    // With the camera as the range sensor the sonar's number is not looked at at all (the firmware reports 999 for good).
    have_range_ = !cfg_.camera_range && s.have_range && s.range_cm < 390;
    range_cm_ = s.range_cm;
    if (s.have_pan) pan_applied_ = s.pan_applied_deg;
    if (!cfg_.camera_range && s.have_range && std::fabs(pan_applied_) <= cfg_.pan_centred_deg) echo_t_ = now;  // any valid range, a far one too: only "no range" (the firmware's 999) is blind
    if (s.pack_v > 5) pack_v_ = s.pack_v;
    status_ = st;
  }
  // What the camera says straight ahead, for a frame the camera layer dealt with (the owner calls it when `in.seq` changed; mapper.hpp
  // camera_range()). Only looked at with cfg.camera_range. A frame that the follower followed ("used") and that answered (a foot, or clear
  // bands) vouches for the way ahead, as a sonar echo does; any other (blur while turning, no floor model, nothing in the corridor) does not.
  void on_camera_range(std::int64_t now, const CameraRangeIn& in_real) {
    if (!cfg_.camera_range) return;
    // THE TWIN'S STAND-IN for a floor the model cannot describe (rover-bot#149; slam_twin_nofloor_beyond_mm, never set on the rover): in a go-home run a frame taken
    // farther than that from the map's origin is answered as the model's rejection ("model does not describe the floor", nothing seen), as the real corner's were.
    CameraRangeIn forced;
    const bool force = cfg_.twin_nofloor_beyond_m > 0 && home_ && have_pose_ &&
                       std::hypot(pose_.x - cfg_.home_x, pose_.y - cfg_.home_y) > cfg_.twin_nofloor_beyond_m;
    if (force) {
      forced.seq = in_real.seq;
      forced.t_ns = in_real.t_ns;
      forced.pan_rad = in_real.pan_rad;
      forced.status = "model does not describe the floor";
      forced.answered = false;
      ++stats_.twin_nofloor_frames;
    }
    const CameraRangeIn& in = force ? forced : in_real;
    cam_ = in;
    cam_.status = "";  // (the pointer is not kept: `used` is)
    cam_used_ = in.status != nullptr && std::strcmp(in.status, "used") == 0;
    // A sharp frame (not blur, a pose, a model) whose model does not describe the floor under the camera: no floor in the picture (docs/2026-12-09-close-approach.md).
    cam_nofloor_ = in.status != nullptr && std::strcmp(in.status, "model does not describe the floor") == 0;
    // A mark the camera made does not outlive the frames that contradict it (rover-bot#159).
    if (cfg_.mark_contra_frames > 0 && have_pose_ && (n_nogo_ > 0 || n_faces_ > 0) && std::fabs(in.pan_rad) <= cfg_.pan_centred_deg * kPi / 180.0)
      contradict_marks(in);
    cam_rx_ = now;
    have_cam_ = true;
    if (cam_used_ && in.seam) seam_t_ = now;  // (seam_ahead(): the certified floor ends at a seam, docs/2026-12-10-floor-seam.md)
    if (cam_used_) ++stats_.camera_frames_used;
    if (cfg_.seam_probe.enabled && cam_used_ && in.foot) {  // the last `frames` frames with a foot in the corridor decide whether its stop is worth a probe
      const bool q = seam_probe_qualifies(cfg_.seam_probe, in);
      probe_q_run_ = q ? (probe_q_run_ > 0 && since(now, probe_q_t_) <= cfg_.seam_probe.qual_age_s ? probe_q_run_ + 1 : 1) : 0;
      probe_q_ = probe_q_run_ >= cfg_.seam_probe.frames;
      probe_q_t_ = now;
      probe_q_frame_ns_ = in.t_ns;
      probe_q_bands_ = in.bands_foot;
      probe_q_range_ = in.range_m;
    }
    if (cam_used_ && in.answered) cam_answered_ever_ = true;
    // It vouches for the way when the camera saw far enough for a stop at the speed the rover really drives (camera_stop.hpp vouches()).
    cam_vouch_last_ = cam_used_ && vouches(cfg_.camera, in, effective_speed(cfg_.camera, pose_.v));
    if (cam_vouch_last_) cam_vouch_pending_ = true;
  }
  // What the time-of-flight sensor says in the body's corridor, for a frame the mapper dealt with (mapper.hpp tof_range(); the owner calls it when
  // `in.seq` changed). Only looked at with cfg.tof_range.
  void on_tof_range(std::int64_t now, const TofRangeIn& in) {
    if (!cfg_.tof_range) return;
    if (have_tof_ && in.seq > tof_.seq && in.t_ns > tof_.t_ns) {  // the frames' period, smoothed (the stop's run-on follows it: tof_stop.hpp)
      const double p = static_cast<double>(in.t_ns - tof_.t_ns) * 1e-9 / static_cast<double>(in.seq - tof_.seq);
      if (p > 0.01 && p < 1.0) tof_period_s_ += 0.1 * (p - tof_period_s_);
    }
    tof_ = in;
    tof_.status = "";  // (the pointer is not kept)
    tof_rx_ = now;
    have_tof_ = true;
    if (in.answered) ++stats_.tof_frames_used;
  }
  // What the home marker's finds agree on (home_sighting.hpp): the newest one is kept, in the map frame it was made in. Only a go-home run looks at
  // it. A change of the map's frame (on_frame_change) drops it: its place is in the old one, and new finds make a new one.
  void on_home_sighting(std::int64_t now, const HomeSighting& s) {
    if (!s.valid) return;
    sight_ = s;
    sight_folded_ = s.point_known ? fold_point(&sight_.point_dir) : false;
    sight_rx_ = now;
    have_sight_ = true;
    if (home_) ++stats_.home_sightings;
  }

  // A GLIMPSE (home_fix.hpp): one find of the triangle, sharp or not, where that one frame put it. Going home, a glimpse while the rover is driving to
  // the staging pose or turning in a search stops it and turns it to face the triangle, standing, to look (the agreement rule of the sightings needs
  // sharp finds, which a moving rover does not make). Used a few times a run, with a pause between.
  void on_home_glimpse(std::int64_t now, const HomeSighting& s) {
    if (!home_ || !s.valid) return;
    glimpse_ = s;
    glimpse_rx_ = now;
    have_glimpse_ = true;
    ++stats_.home_glimpses;
    if (final_leg_ && phase_ == Phase::kDrive && s.fwd_m > 0 && cfg_.home_servo) final_servo(now, s);
    if (cfg_.home_foot_follow && final_leg_ && phase_ == Phase::kDrive && s.fwd_m > 0) {
      const double across = -std::sin(leg_.heading) * (s.x - final_sx_) + std::cos(leg_.heading) * (s.y - final_sy_);
      if (std::fabs(across) <= cfg_.home_foot_exempt_m) {
        have_follow_ = true;
        follow_x_ = s.x;
        follow_y_ = s.y;
      }
    }
  }
  // The final leg's visible part (the finds go on while it drives, blurred, down to about 0.65 m from the axle): the marker's range from each is the true
  // distance to go, whatever the pose says it travelled. The leg's end follows the latest range, and the ratio of the range closed to the pose's travel
  // since the leg began is the pose's scale for the blind part that follows (docs/2026-12-11-park-error.md).
  // Travel of the pose over which the range did not close is a stall, not a scale (home_servo_stall_share, docs/2026-12-21-final-leg-stall.md): it is left
  // out of the scale, which goes back to the last one measured over travel that passed the check (good_scale_: the leg's first, until a stretch passes)
  // and is measured again from the find that showed it.
  void final_servo(std::int64_t now, const HomeSighting& g) {
    const double r = std::hypot(g.fwd_m, g.left_m);
    const double lag = clampd(static_cast<double>(now - g.t_ns) / 1e9, 0.0, 0.5);
    const double a = std::hypot(pose_.x - leg_sx_, pose_.y - leg_sy_) - std::max(pose_.v, 0.0) * lag;  // the pose's travel at the frame
    if (a < 0.0 || r > 1.6) return;
    const bool guard = cfg_.home_servo_stall_share > 0;
    servo_r_ = r;
    bool stalled = false;
    const bool sliding = guard && cfg_.home_stall_sliding;
    // sliding: the latest find at least home_servo_min_m of travel behind this one (-1: none yet)
    int back = -1;
    if (sliding) {
      back = stall_hist_n_ - 1;
      while (back >= 0 && a - stall_hist_[static_cast<std::size_t>(back)].first < cfg_.home_servo_min_m) --back;
    }
    const bool checked = sliding ? back >= 0 : guard && a - stall_a_ >= cfg_.home_servo_min_m;
    if (checked) {  // a stretch of the pose's travel since the last one (sliding: since the find that far behind): did the range close with it?
      const double from_a = sliding ? stall_hist_[static_cast<std::size_t>(back)].first : stall_a_;
      const double from_r = sliding ? stall_hist_[static_cast<std::size_t>(back)].second : stall_r_;
      const double da = a - from_a, dr = from_r - r;
      if (dr < cfg_.home_servo_stall_share * da) {
        stalled = true;
        ++stats_.home_leg_stalls;
        if (cfg_.home_stall_restore_m > 0) {  // back to the scale from before the hold touched it
          good_scale_ = std::max(good_scale_, scale_at(from_a - cfg_.home_servo_min_m));  // (a hold only lowers a scale: never below the held one)
          note("explore: home: final leg: the marker's range closed %.2f m over %.2f m of the pose's travel: a stall, not a scale (scale back to x%.2f, "
               "from before it)", dr, da, good_scale_);
        } else {
          note("explore: home: final leg: the marker's range closed %.2f m over %.2f m of the pose's travel: a stall, not a scale (the leg's scale held at x%.2f, "
               "measured again from here)", dr, da, good_scale_);
        }
        if (std::fabs(final_scale_ - good_scale_) > 1e-9) {
          ++stats_.home_servo_updates;
          scale_change(a, good_scale_);
        }
        final_scale_ = good_scale_;
        servo_a0_ = a;
        servo_r0_ = r;
        servo_slide_ = true;
      }
      stall_a_ = a;
      stall_r_ = r;
    }
    if (sliding) {  // the finds before the one used can no longer be needed (a stall: none of them); this find joins the history
      std::size_t keep = 0;
      if (checked && !stalled) keep = static_cast<std::size_t>(back);
      if (stalled) {
        stall_hist_n_ = 0;
      } else if (keep > 0) {
        for (std::size_t i = keep; i < static_cast<std::size_t>(stall_hist_n_); ++i) stall_hist_[i - keep] = stall_hist_[i];
        stall_hist_n_ -= static_cast<int>(keep);
      }
      if (stall_hist_n_ >= static_cast<int>(stall_hist_.size())) {  // full: the oldest goes
        for (std::size_t i = 1; i < stall_hist_.size(); ++i) stall_hist_[i - 1] = stall_hist_[i];
        --stall_hist_n_;
      }
      stall_hist_[static_cast<std::size_t>(stall_hist_n_++)] = {a, r};
    }
    // After a stall the scale is measured from where the range begins to close again: while it closes by less than home_servo_stall_share of the pose's
    // travel since the find the measure begins at, that find moves on to this one. (Measured from the stall's find, the rest of the stall, the body still
    // held, went into the next scale: the twin's held run of 2026-12-21 learnt x0.66 over 0.16 m of which 0.05 m was the stall's, and ended 0.33 m past.)
    if (guard && !stalled && servo_slide_) {
      if (servo_r0_ - r < cfg_.home_servo_stall_share * (a - servo_a0_)) {
        servo_a0_ = a;
        servo_r0_ = r;
      } else {
        servo_slide_ = false;
      }
    }
    const double sa = a - servo_a0_;  // the pose's travel the scale is measured over (since the leg began, or since the last stall)
    double learn_m = cfg_.home_servo_min_m;  // ... and how much of it a scale needs: more once this leg has had a stall (home_stall_relearn_m)
    if (stats_.home_leg_stalls > stalls0_) learn_m = std::max({learn_m, cfg_.home_stall_relearn_m, cfg_.home_stall_restore_m});
    if (!stalled && sa >= learn_m && servo_r0_ - r > 0.5 * cfg_.home_servo_min_m) {
      const double raw = (servo_r0_ - r) / sa;
      // (with the guard, a ratio under the least believable scale is the range not closing as the pose says: not learnt; without it, clamped as before)
      if (!guard || raw >= cfg_.home_scale_lo) {
        const double sc = clampd(raw, cfg_.home_scale_lo, cfg_.home_scale_hi);
        if (std::fabs(sc - final_scale_) > 0.02) {
          final_scale_ = sc;
          ++stats_.home_servo_updates;
          scale_change(a, sc);
        }
      }
    }
    // A stretch that passed: the scale now is measured over travel that every check passed, so a later stall goes back to it, not to the leg's first
    // (a stall late on the leg, after the finds had learnt the scale, would leave the blind part and the park's check on the run's scale).
    if (checked && !stalled) good_scale_ = final_scale_;
    const double len = a + r / final_scale_;
    if (len > 0.1) {
      if (std::fabs(len - leg_len_) > 0.005) {
        leg_len_ = len;
        mem_.clear_s = leg_len_ + cfg_.camera.body_front_m + 0.4;
      }
      servo_len_ = leg_len_;  // kept for the rest of the leg (a turn again mid-leg begins the drive again with it, not the first sighting's length)
    }
    stats_.home_leg_scale = final_scale_;
  }

  // home_stall_restore_m: the leg's scale changes, at the pose's travel where each was made (the first: the leg's own scale, at 0). Full: the oldest change
  // goes and the next becomes the first (a leg changes its scale a few times; 32 is far more than any has needed).
  void scale_change(double a, double sc) {
    if (scale_hist_n_ >= static_cast<int>(scale_hist_.size())) {
      for (std::size_t i = 1; i < scale_hist_.size(); ++i) scale_hist_[i - 1] = scale_hist_[i];
      --scale_hist_n_;
    }
    scale_hist_[static_cast<std::size_t>(scale_hist_n_++)] = {a, sc};
  }
  // ... the scale in force at the pose's travel x (the leg's first before any change)
  double scale_at(double x) const {
    double sc = scale_hist_n_ > 0 ? scale_hist_[0].second : final_scale_;
    for (int i = 0; i < scale_hist_n_; ++i) {
      if (scale_hist_[static_cast<std::size_t>(i)].first <= x) sc = scale_hist_[static_cast<std::size_t>(i)].second;
    }
    return sc;
  }

  void on_control_state(std::int64_t now, const explore_wire::ControlStateIn& cs) {
    have_cs_ = true;
    cs_ = cs;
    cs_rx_ = now;
    cs_new_ = true;
  }
  void on_event(std::int64_t, const explore_wire::EventIn& e) {
    if (std::strcmp(e.code, "STOP") == 0) stop_event_ = true;
    else if (std::strcmp(e.code, "HOMED") == 0) homed_event_ = true;
    else if (std::strcmp(e.code, "HOME_TIMEOUT") == 0 || std::strcmp(e.code, "HOME_DENIED") == 0) home_failed_ = true;
  }
  // A director's ExploreChoice, with the time it arrived (rover-bot#148). It counts only while the rover stands waiting (phase kChoose),
  // for the decision on offer, for this map (`map_ok`) and no later than the wait: the first valid one wins, a second is ignored. Any
  // choice at all, whatever it was for, shows that a director is there ("late" and "none heard" differ by it). The explorer acts on it at
  // its next tick.
  void on_choice(std::int64_t now, const ChoiceIn& in) {
    director_heard_ = true;
    if (phase_ != Phase::kChoose || choice_state_ != ChoiceState::kNone || in.decision_id != offer_.decision_id || !in.map_ok) return;
    if (since(now, t_phase_) > wait_cur_s_) return;  // after its time: the tick takes the own pick, as "late"
    choice_in_ = in;
    if (in.end) {
      choice_state_ = ChoiceState::kEnd;
      return;
    }
    if (in.candidate_id == 0) return;  // no opinion: the wait goes on, then the own pick
    choice_cand_ = -1;
    for (int i = 0; i < n_cands_; ++i)
      if (cands_[i].offered && cands_[i].reach && cands_[i].id == in.candidate_id) choice_cand_ = i;
    choice_state_ = choice_cand_ >= 0 ? ChoiceState::kValid : ChoiceState::kInvalid;
  }
  // What became of the newest decision (decision_id 0: none yet), for the trace and the status.
  const ChoiceRecord& last_choice() const { return last_choice_; }
  bool choosing() const { return phase_ == Phase::kChoose; }

  // ---- the gyro the hub delivers (2026-12-07, docs/2026-12-07-explorer-gyro-dropouts.md) ----
  // The share of the driving it wanted, over about the last gyro_window_s, in which the gyro was away (gyro_watch.hpp), and whether it is
  // holding the wheels for the gyro now.
  double gyro_away_share() const { return gyro_.away_share(); }
  bool gyro_holding() const { return gyro_held_; }
  // The gyro was seen earlier in this service's lifetime (the explore service carries that from run to run, rover-bot#240): a run that begins while it is
  // away holds the wheels and ends after gyro_wait_s, as one that lost it mid-run does. Without it a gyro that never answered is a no-gyro run.
  void mark_gyro_seen() { gyro_.mark_seen(); }
  const ExploreConfig& config() const { return cfg_; }  // what this run was given (after the service's choices: the sensor settings it took, rover-bot#240)
  bool gyro_ever_seen() const { return gyro_.ever_ok(); }  // the gyro hold and the gyro limit act only once it was

  // ---- what it is doing ----
  Phase phase() const { return phase_; }
  bool ended() const { return phase_ == Phase::kEnded; }
  bool finishing() const { return phase_ == Phase::kFinish; }
  bool holding() const { return holding_; }
  bool active() const { return phase_ != Phase::kWaiting && phase_ != Phase::kEnded; }
  const char* reason() const { return reason_; }
  bool explored() const { return explored_; }  // ended because nothing reachable was left to see
  // Going home. The phase's name for the status: "approach", "search", "final" while it goes, "parked" once it has parked, "" when it is not going home.
  const char* home_phase_name() const {
    if (!home_) return "";
    switch (hp_) {
      case HomePhase::kApproach: return "approach";
      case HomePhase::kSearch: return "search";
      case HomePhase::kFinal: case HomePhase::kBlindPark: return "final";
      case HomePhase::kParked: return "parked";
      default: return "";
    }
  }
  // The staging pose the approach is heading for (map frame), while it is: for the status text and, once the schema has them, the map.
  bool home_stage(double* x, double* y) const {
    if (!home_ || !stage_valid_ || (hp_ != HomePhase::kApproach && hp_ != HomePhase::kSearch)) return false;
    *x = stage_x_;
    *y = stage_y_;
    return true;
  }
  // Where it is heading, in words: "to a spot 0.85 m south-east of home" (the map's +x is the way the marker's point faces, south, +y is east: the owner's
  // way of starting a map on the triangle, docs/2026-12-09-home-marker.md); empty when there is no staging pose.
  void home_goal_text(char* out, std::size_t n) const {
    double sx = 0, sy = 0;
    out[0] = '\0';
    if (!home_stage(&sx, &sy)) return;
    const double dx = sx - cfg_.home_x, dy = sy - cfg_.home_y;
    const double north = -dx, east = dy;
    static const char* const kNames[8] = {"north", "north-east", "east", "south-east", "south", "south-west", "west", "north-west"};
    const double ang = std::atan2(east, north) * 180.0 / kPi;  // from north, clockwise
    const int k = static_cast<int>(std::lround(ang / 45.0) + 8) % 8;
    std::snprintf(out, n, "to a spot %.2f m %s of home", std::hypot(dx, dy), kNames[k]);
  }
  bool arrived() const { return arrived_; }  // a go-to run that got there
  bool went_home() const { return stats_.home_runs > 0; }  // the run went home (a go-home run, or an exploring one after its orderly end)
  bool going_home() const { return home_ && hp_ != HomePhase::kParked && phase_ != Phase::kEnded; }
  bool home_parked() const { return home_ && hp_ == HomePhase::kParked; }
  bool home_seen() const { return stats_.home_seen; }              // the marker was seen and agreed on
  double home_park_error_m() const { return stats_.home_park_err_m; }  // how far from the triangle's centre it believes it stopped
  // The pose the next leg of a go-home is for (the staging pose in the approach, the marker in the final), and where the marker is taken to be.
  double home_goal_x() const { return goal_x_; }
  double home_goal_y() const { return goal_y_; }
  double home_place_x() const { return marker_x(); }
  double home_place_y() const { return marker_y(); }
  const ExploreStats& stats() const { return stats_; }
  // The frontiers the last plan found (0 before the first plan: stats().plans says whether there was one).
  int frontiers() const { return planner_ ? planner_->frontiers() : 0; }
  double elapsed_s(std::int64_t now) const { return started_ ? static_cast<double>(now - t_start_) / 1e9 : 0; }
  std::size_t nogo_count() const { return n_nogo_; }
  const NoGo& nogo(std::size_t k) const { return nogo_[k]; }
  // The no-floor faces of this map (ExploreConfig::carry_faces, rover-bot#159): what this run knows of them now, for the next run (copied into
  // `out`, at most `max`, oldest first; the count is returned).
  std::size_t faces(NoGo* out, std::size_t max) const {
    const std::size_t n = std::min(max, n_faces_);
    for (std::size_t k = 0; k < n; ++k) out[k] = faces_[n_faces_ - n + k];
    return n;
  }
  std::size_t face_count() const { return n_faces_; }
  // Before the run starts: the faces the runs before it left. An exploring run plans round them (as marks of its own camera stops); a go-home or go-to
  // run only keeps them (a stale face must not cost the way home). Off with camera_range or carry_faces off.
  void seed_faces(const NoGo* f, std::size_t n) {
    if (!cfg_.camera_range || !cfg_.carry_faces) return;
    for (std::size_t k = 0; k < n; ++k) {
      const std::uint32_t id = add_face(f[k]);
      if (cfg_.mode == ExploreMode::kExplore) push_nogo(f[k], true, true, id);
    }
    stats_.faces_carried += n;
  }
  // The frontier the last plan goes for: the cell of it nearest its middle, in metres (until the leg is abandoned; for the tests).
  bool have_target() const { return have_target_; }
  // Legs in a row that could not be driven (max_aborted_legs), and whether the newest station place is a match look's (for the tests).
  int aborted_in_row() const { return aborted_in_row_; }
  bool last_place_look() const { return n_seen_ > 0 && seen_[n_seen_ - 1].look; }
  double target_x() const { return target_x_; }
  double target_y() const { return target_y_; }
  static const char* phase_name(Phase p) {
    static const char* const n[] = {"waiting", "taking", "settle", "sweep", "post", "plan", "turn", "drive", "backoff", "finish", "ended", "choose"};
    return n[static_cast<int>(p)];
  }
  // The last command it computed (what the next Intent carries).
  double cmd_linear() const { return out_lin_; }  // what the next Intent carries: the level asked, with the breakaway controller's raise
  double cmd_angular() const { return out_ang_; }
  double cmd_pan() const { return cmd_pan_; }
  // The leg being driven (for the tests and the trace).
  const Leg& leg() const { return leg_; }
  const ExplorePose& last_pose() const { return pose_; }
  double range_cm() const { return have_range_ ? range_cm_ : 0.0; }
  // What the camera said at the last frame it was given, and the last stop's reading, for the trace and the log (docs/2026-12-09-camera-stops-real.md):
  // the nearest foot ahead in the corridor (cm from the lens; 0: none, or no camera range), its bearing, whether the frame vouched for the way,
  // the stop distance in force at the speed it drives (cm), and how many frames in a row were nearer than it.
  double cam_foot_cm() const { return cfg_.camera_range && have_cam_ && cam_used_ && cam_.foot ? cam_.range_m * 100.0 : 0.0; }
  double cam_bearing_deg() const { return cfg_.camera_range && have_cam_ && cam_used_ && cam_.foot ? cam_.foot_bearing_rad * 180.0 / kPi : 0.0; }
  bool cam_vouching() const { return cfg_.camera_range && have_cam_ && cam_vouch_last_; }
  double cam_stop_cm() const { return cfg_.camera_range ? 100.0 * stop_range_m(cfg_.camera, effective_speed(cfg_.camera, pose_.v)) : 0.0; }
  int cam_stop_frames() const { return stop_count_; }
  std::uint64_t stop_n() const { return stop_n_; }              // stops so far (range stops: the sonar's and the camera's)
  const char* stop_by() const { return stop_by_; }              // the last one's sensor: "camera", "sonar" or "" (none yet)
  double stop_range_cm() const { return 100.0 * stop_cam_m_; }  // what it read (cm)
  double stop_bearing_deg() const { return stop_bearing_deg_; }
  double stop_need_cm() const { return 100.0 * stop_need_m_; }  // the stop distance it was under
  double stop_along_m() const { return stop_along_m_; }         // how far into the leg it was
  std::int64_t stop_frame_ns() const { return stop_frame_ns_; } // the camera frame (its sensor time, boot clock) that made it; 0 for the sonar
  const CameraStopNote& camera_note() const { return camera_note_; }  // what the rule is acting on, for the console's overlay (camera_view.hpp)
  // The heading it wants (rad, the map's frame): the pivot's target while it turns, else the leg's line; and the leg's length (m). For the trace.
  double wanted_heading() const { return phase_ == Phase::kTurn ? turn_target_ : leg_hdg_; }
  double leg_length_m() const { return leg_len_; }
  double pivot_floor(bool left) const { return static_cast<double>(ba_.floor_of(left ? MoveKind::kPivotLeft : MoveKind::kPivotRight)); }
  bool blocked_now() const { return ba_.blocked(); }

  // Stops it from outside (a signal): the same as a limit.
  void request_end(std::int64_t now, const char* why) {
    if (phase_ == Phase::kEnded || phase_ == Phase::kFinish) return;
    if (phase_ == Phase::kWaiting) {
      end_now(why);
      return;
    }
    begin_finish(now, why);
  }

  void tick(std::int64_t now, const TileGrid& grid) {
    if (phase_ == Phase::kEnded) return;
    if (!started_) {
      started_ = true;
      t_start_ = now;
    }
    // ---- control first: a robot that is not ours is not driven ----
    if (holding_ && phase_ != Phase::kEnded) {
      if (stop_event_) return end_now("stopped: a Stop was latched");
      if (cs_new_) {
        cs_new_ = false;
        if (std::strcmp(cs_.holder_id, cfg_.controller_id) != 0) {
          char b[96];
          std::snprintf(b, sizeof b, "control lost: %s", cs_.holder_id[0] ? cs_.holder_id : "released by someone else");
          return end_now(b);
        }
        if (cs_.stopped) return end_now("stopped: a Stop is latched");
      }
    }
    cs_new_ = false;

    switch (phase_) {
      case Phase::kWaiting: wait_ready(now); break;
      case Phase::kTaking: taking(now); break;
      case Phase::kFinish: finishing_tick(now); break;
      default: active_tick(now, grid); break;
    }
    if (holding_ && (phase_ == Phase::kTurn || phase_ == Phase::kDrive || phase_ == Phase::kBackoff || phase_ == Phase::kSettle ||
                     phase_ == Phase::kSweep || phase_ == Phase::kPost || phase_ == Phase::kPlan || phase_ == Phase::kChoose)) {
      if (gyro_gate(now) || gyro_limit(now)) set_cmd(0, 0, cmd_pan_);
    }
    shape(now);
    emit(now);
  }

 private:
  static double wrap(double a) {
    while (a > kPi) a -= 2 * kPi;
    while (a <= -kPi) a += 2 * kPi;
    return a;
  }
  static double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
  double since(std::int64_t now, std::int64_t t) const { return static_cast<double>(now - t) / 1e9; }
  // How old the time-of-flight sensor's newest range is: from the frame's own time (TofRangeIn::t_ns, the end of its read; the twin's sensor time),
  // not from when the mapper handed it over, which is later by the wait for the frame's pose (rover-bot#240 gap 10). A frame with no time, or one
  // stamped after `now` (a clock that disagrees), is as old as its hand-over. Used where a frame vouches for the way (certify, clear, probe, taking over the
  // camera's foot); the leg's stop goes by the hand-over, so that a late frame can still stop the rover.
  double tof_age_s(std::int64_t now) const { return tof_.t_ns > 0 && tof_.t_ns <= now ? since(now, tof_.t_ns) : since(now, tof_rx_); }

  void note(const char* fmt, double a = 0, double b = 0, double c = 0) {
    char buf[200];
    // cppcheck-suppress wrongPrintfScanfArgNum
    std::snprintf(buf, sizeof buf, fmt, a, b, c);  // NOLINT(clang-diagnostic-format-nonliteral)
    sink_->log(buf);
  }

  // A line of the log made from any arguments (note() takes three numbers).
  void say(const char* fmt, ...) __attribute__((format(printf, 2, 3))) {
    char buf[400];
    std::va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    sink_->log(buf);
  }

  void set_cmd(double lin, double ang, double pan) {
    cmd_lin_ = lin;
    cmd_ang_ = ang;
    cmd_pan_ = pan;
  }
  void zero() { set_cmd(0, 0, cmd_pan_); }

  // The level asked (cmd_lin_, cmd_ang_) through the breakaway controller, once per tick, off the camera's path, with no allocation:
  // what goes out is out_lin_ and out_ang_. A drive's level goes up by what the controller adds, on both wheels; a pivot's and a
  // reverse's level is replaced by the controller's. Nothing asked (or not driving) ends the controller's drive.
  void shape(std::int64_t now) {
    const double dt = ba_last_ != 0 ? since(now, ba_last_) : 0.0;
    ba_last_ = now;
    MoveKind kind = MoveKind::kForward;
    double asked = 0.0;
    if (holding_ && phase_ == Phase::kDrive && cmd_lin_ > 0) {
      kind = MoveKind::kForward;
      asked = cmd_lin_;
    } else if (holding_ && phase_ == Phase::kBackoff && cmd_lin_ < 0) {
      kind = MoveKind::kReverse;
      asked = -cmd_lin_;
    } else if (holding_ && phase_ == Phase::kTurn && cmd_lin_ == 0 && cmd_ang_ != 0) {
      kind = cmd_ang_ > 0 ? MoveKind::kPivotLeft : MoveKind::kPivotRight;
      asked = std::fabs(cmd_ang_);
    }
    if (!(asked > 0.0)) {
      ba_.tick(kind, 0.0f, false, static_cast<float>(dt));
      out_lin_ = cmd_lin_;
      out_ang_ = cmd_ang_;
      at_cap_ = false;
      boosted_ = false;
      return;
    }
    const bool moving = mv_frames_[static_cast<std::size_t>(kind)] >= cfg_.move_frames;
    const double applied = static_cast<double>(ba_.tick(kind, static_cast<float>(asked), moving, static_cast<float>(dt)));
    const double cap = static_cast<double>(ba_cap(kind));
    at_cap_ = applied >= cap - 1e-4;
    if (applied > asked + 1e-4 && !moving) boosted_ = true;
    if (moving && boosted_) {
      boosted_ = false;
      ++stats_.breakaways;
      note("explore: broke away at level %.2f (asked %.2f)", applied, asked);
    }
    switch (kind) {
      case MoveKind::kForward: out_lin_ = cmd_lin_ + (applied - asked); out_ang_ = cmd_ang_; break;
      case MoveKind::kReverse: out_lin_ = -applied; out_ang_ = cmd_ang_; break;
      case MoveKind::kPivotLeft: out_lin_ = 0; out_ang_ = applied; break;
      case MoveKind::kPivotRight: out_lin_ = 0; out_ang_ = -applied; break;
    }
  }
  float ba_cap(MoveKind k) const {
    return (k == MoveKind::kPivotLeft || k == MoveKind::kPivotRight) ? static_cast<float>(cfg_.pivot_cap_level) : static_cast<float>(cap_fwd_);
  }

  // The Intent stream: every intent_period_s while we hold control (or are asking to), nothing otherwise.
  void emit(std::int64_t now) {
    if (!holding_ || phase_ == Phase::kEnded) return;
    if (last_intent_ != 0 && since(now, last_intent_) < cfg_.intent_period_s - 0.004) return;
    last_intent_ = now;
    ++stats_.intents;
    sink_->intent(out_lin_, out_ang_, cmd_pan_);
  }

  void end_now(const char* why) {
    lay_held_push_mark();
    set_cmd(0, 0, 0);
    out_lin_ = out_ang_ = 0;
    holding_ = false;
    phase_ = Phase::kEnded;
    std::snprintf(reason_, sizeof reason_, "%s", why);
    char b[380];
    std::snprintf(b, sizeof b, "explore: ended: %s", reason_);
    sink_->log(b);
  }

  void begin_finish(std::int64_t now, const char* why) {
    lay_held_push_mark();
    if (!holding_) return end_now(why);
    std::snprintf(reason_, sizeof reason_, "%s", why);
    char b[380];
    std::snprintf(b, sizeof b, "explore: finishing: %s", reason_);
    sink_->log(b);
    set_cmd(0, 0, 0);
    phase_ = Phase::kFinish;
    t_phase_ = now;
    fin_step_ = 0;
  }

  // Zero for 0.3 s with the head centred, HOME (wait for HOMED), RELEASE.
  void finishing_tick(std::int64_t now) {
    set_cmd(0, 0, 0);
    if (fin_step_ == 0) {
      if (since(now, t_phase_) >= 0.3) {
        homed_event_ = home_failed_ = false;
        sink_->home();
        fin_step_ = 1;
        t_phase_ = now;
      }
    } else if (fin_step_ == 1) {
      if (homed_event_ || status_.at_home || home_failed_ || since(now, t_phase_) >= cfg_.home_wait_s) {
        sink_->release();
        fin_step_ = 2;
        t_phase_ = now;
        holding_ = false;
        // The reason stays as the first thing that ended the run.
        char b[380];
        std::snprintf(b, sizeof b, "explore: ended: %s", reason_);
        sink_->log(b);
        phase_ = Phase::kEnded;
      }
    }
  }

  // ---- waiting for the robot, then taking control ----
  bool state_fresh(std::int64_t now) const { return have_state_ && since(now, state_rx_) <= cfg_.state_stale_s; }
  bool pose_fresh(std::int64_t now) const { return have_pose_ && pose_.valid && since(now, pose_rx_) <= cfg_.pose_stale_s; }
  bool robot_fit() const { return !status_.no_link && !status_.low_pack && status_.mode_drivable(); }

  void wait_ready(std::int64_t now) {
    // Held under the explorer's own id: the run before this one released control and the ControlState that says so has not come yet. It is waited
    // for (nothing is taken until nobody holds it); any other holder ends the run.
    const bool own = have_cs_ && std::strcmp(cs_.holder_id, cfg_.controller_id) == 0;
    if (have_cs_) {
      if (own ? !cs_.stopped && elapsed_s(now) > cfg_.ready_wait_s : cs_.holder_id[0] != '\0') {
        char b[96];
        std::snprintf(b, sizeof b, "control is held by %s: it is never taken from a holder", cs_.holder_id);
        return end_now(b);
      }
      if (cs_.stopped) return end_now("a Stop is latched: it is not cleared by an explorer");
    }
    if (own) return;
    if (have_cs_ && state_fresh(now) && robot_fit() && pose_fresh(now) && !(pose_.flags & kFlagLost)) {
      stop_event_ = false;
      sink_->take();
      phase_ = Phase::kTaking;
      t_phase_ = now;
      note("explore: take control sent");
      return;
    }
    if (elapsed_s(now) > cfg_.ready_wait_s) {
      end_now(!have_cs_ ? "no ControlState from the robot" : !state_fresh(now) ? "no State from the robot"
              : !robot_fit() ? "the robot is not fit to drive" : "no pose from the filter");
    }
  }

  void taking(std::int64_t now) {
    if (cs_.holder_id[0] != '\0' && have_cs_ && cs_rx_ >= t_phase_) {
      if (std::strcmp(cs_.holder_id, cfg_.controller_id) == 0 && !cs_.stopped) {
        holding_ = true;
        note("explore: control granted");
        last_intent_ = 0;
        begin_station(now, false);
        return;
      }
      char b[96];
      std::snprintf(b, sizeof b, "control not granted: held by %s", cs_.holder_id);
      return end_now(b);
    }
    if (since(now, t_phase_) > cfg_.take_wait_s) end_now("control not granted within the time allowed");
  }

  // ---- the active phases ----
  bool moving_phase() const { return phase_ == Phase::kTurn || phase_ == Phase::kDrive || phase_ == Phase::kBackoff; }

  void active_tick(std::int64_t now, const TileGrid& grid) {
    // The robot must be fit and heard from.
    if (!state_fresh(now) || !robot_fit()) {
      if (unfit_since_ == 0) unfit_since_ = now;
      zero();
      if (since(now, unfit_since_) > cfg_.unfit_end_s) begin_finish(now, "the robot is not fit to drive");
      return;
    }
    unfit_since_ = 0;
    // Limits.
    if (elapsed_s(now) > limit_s_) return end_or_home(now, "time limit");
    if (stats_.path_m > path_limit_m_) return end_or_home(now, "distance limit");
    // The pose, for everything that moves.
    if (moving_phase() && !pose_fresh(now)) {
      zero();
      if (!have_pose_ || since(now, pose_rx_) > cfg_.pose_dead_s) begin_finish(now, "no pose from the filter");
      return;
    }
    if (!(pose_.flags & kFlagVisionLost)) {
      blind_ = false;
      blind_legs_ = 0;
    }
    // UNCERTAIN is not LOST: the filter's position or heading sd is past the soft limit and short of the hard one. The run goes on (a station's sweep
    // and the legs are drawn smeared by that sd); LOST, the hard limit, is what stops it, as it always did.
    if ((pose_.flags & kFlagUncertain) && !(pose_.flags & kFlagLost)) {
      ++stats_.uncertain_ticks;
      if (!uncertain_noted_) {
        uncertain_noted_ = true;
        note("explore: the pose is UNCERTAIN (its sd is past the soft limit): going on, the map is drawn smeared");
      }
    }
    if (home_ && have_glimpse_ && (hp_ == HomePhase::kApproach || hp_ == HomePhase::kSearch) && (phase_ == Phase::kTurn || phase_ == Phase::kDrive) &&
        since(now, glimpse_rx_) < 1.0 && stats_.home_glimpses_acted < static_cast<std::uint64_t>(cfg_.home_glimpse_max) &&
        (glimpse_acted_t_ == 0 || since(now, glimpse_acted_t_) > 6.0) && std::hypot(glimpse_.x - pose_.x, glimpse_.y - pose_.y) <= 2.2) {
      have_glimpse_ = false;
      glimpse_acted_t_ = now;
      ++stats_.home_glimpses_acted;
      final_leg_ = false;
      retrace_leg_ = false;
      rt_leg_open_ = false;
      set_hp(now, HomePhase::kSearch);
      search_t0_ = now;
      search_step_ = 0;
      sight_seen_t_ = 0;
      const double bearing = std::atan2(glimpse_.y - pose_.y, glimpse_.x - pose_.x);
      const double dg = std::hypot(glimpse_.x - pose_.x, glimpse_.y - pose_.y);
      note("explore: home: a glimpse of the triangle %.2f m away, bearing %.0f deg: stopping to look at it", dg, bearing * 180.0 / kPi);
      set_cmd(0, 0, 0);
      // Seen from the far end of the detector's window the triangle is a few rows tall and its finds come too seldom for four to agree in a stare (the new head,
      // twin 2026-12-15: about one find a second at 0.9 to 1.1 m, the stare wants 2.7): the glimpse says where it is, so the rover drives to the staging distance
      // from it first (one straight leg, the tape in the picture so its floor is taken as clear) and stares from there. Off (0) where a stare from the glimpse's own
      // place has always sufficed (the old mast).
      if (cfg_.home_glimpse_near_m > 0 && dg > cfg_.home_glimpse_near_m && dg - cfg_.home_stage_m >= 0.10) {
        Leg leg;
        leg.heading = bearing;
        leg.length = (dg - cfg_.home_stage_m) / stats_.home_scale;
        leg.x = pose_.x + std::cos(bearing) * leg.length;
        leg.y = pose_.y + std::sin(bearing) * leg.length;
        leg.last = false;
        leg_ = leg;
        leg_sx_ = pose_.x;
        leg_sy_ = pose_.y;
        have_target_ = false;
        look_station_ = false;
        glimpse_leg_ = true;
        ++stats_.legs;
        ++stats_.home_glimpse_approaches;
        note("explore: home: the glimpse is beyond %.2f m: first %.2f m nearer to it, then the stare", cfg_.home_glimpse_near_m, dg - cfg_.home_stage_m);
        begin_turn(now, bearing, After::kDrive);
        return;
      }
      begin_turn(now, bearing, After::kStation);
      return;
    }
    if (moving_phase() && home_ && final_leg_ && !backing_from_lost_ && !(pose_.flags & kFlagLost) && (pose_.flags & kFlagVisionLost) && !blind_) {
      // The final leg of Go home: the triangle has been seen, the staging pose is behind the rover and no more than home_final_max_m (1.05 m) is left. A camera that
      // finds no floor to track on it (the new head's lens at 114 mm: floor fits in 178 of 3590 frames of a twin Go home, 2026-12-14, and the final leg of
      // seed 1 was stopped by it at once) did not make the way unsafe; stopping to sweep there ends the leg short, spends one of the
      // two tries and loses the sighting. The leg goes on at the creep on the wheels, as a go-to does after its third stop, for as long as the camera is lost.
      blind_ = true;
      ++stats_.goto_blind_legs;
      note("explore: home: VISION_LOST on the final leg: going on at the creep on the wheels");
    }
    if (moving_phase() && !backing_from_lost_ && !(pose_.flags & kFlagLost) && (pose_.flags & kFlagVisionLost) && !blind_ && goto_on_) {
      // Going to a place, the same leg is planned again after each stop and sweep, and the camera that tracks again while the rover stands loses the floor as
      // soon as it drives: the twin's batch of 2026-12-10 had one leg stopped five times at one place, without a step. Exploring can give the frontier up
      // (note_lost_leg); a go-to has one goal. The third stop at one place goes on at the creep on the wheels (as a VISION_LOST that does not clear does), the way is
      // known free floor and the wheels say how far they have gone.
      if (lost_goto_n_ > 0 && std::hypot(pose_.x - lost_goto_x_, pose_.y - lost_goto_y_) < 0.20) ++lost_goto_n_;
      else lost_goto_n_ = 1;
      lost_goto_x_ = pose_.x;
      lost_goto_y_ = pose_.y;
      if (lost_goto_n_ >= 3) {
        lost_goto_n_ = 0;
        blind_ = true;
        ++stats_.goto_blind_legs;
        note("explore: goto: VISION_LOST again and again at one place: going on at the creep on the wheels");
      }
    }
    if (moving_phase() && !backing_from_lost_ &&
        ((pose_.flags & kFlagLost) || ((pose_.flags & kFlagVisionLost) && !blind_))) {
      ++stats_.lost_stops;
      sink_->log((pose_.flags & kFlagLost) ? "explore: LOST: stop and sweep" : "explore: VISION_LOST: stop and sweep");
      if (still_turn_) still_only_ = true;  // (lost on still_step's short turn: no leg, so none is counted)
      else if (!(pose_.flags & kFlagLost) && !goto_on_ && phase_ != Phase::kBackoff) note_lost_leg(wanted_heading());
      else still_asked();  // (a stop that is not noted, away from the last one that was: its sweep is not asked)
      begin_station(now, true);
      return;
    }
    tilt_check(now);  // the IMU says the body has left level (tilt_watch.hpp): in a turn or a drive it is a contact, handled like a STUCK

    switch (phase_) {
      case Phase::kSettle: settle(now); break;
      case Phase::kSweep: sweep(now); break;
      case Phase::kPost: post(now); break;
      case Phase::kPlan: plan(now, grid); break;
      case Phase::kChoose: choose(now, grid); break;
      case Phase::kTurn: turn(now); break;
      case Phase::kDrive: drive(now, grid); break;
      case Phase::kBackoff: backoff(now); break;
      default: break;
    }
  }

  // ---- the same leg lost again (ExploreConfig::lost_leg_giveup) ----
  bool at_lost_place() const {
    return cfg_.lost_leg_giveup > 0 && lost_leg_n_ >= cfg_.lost_leg_giveup && std::hypot(pose_.x - lost_leg_x_, pose_.y - lost_leg_y_) <= cfg_.lost_leg_place_m;
  }
  // Only standing still has cleared VISION_LOST, and the sweep says the camera could not measure a leg from here to `heading` (still_view.hpp).
  bool untracked(double heading) const { return still_only_ && swept_.refuses(cfg_.still_view, wrap(heading - pose_.heading) * 180.0 / kPi); }
  // A leg from here to `heading` would be one that the camera lost here already, or would lose.
  bool lost_refuses(double heading) const {
    if (untracked(heading)) return true;
    if (!at_lost_place()) return false;
    for (std::size_t k = 0; k < n_lost_hdg_; ++k)
      if (std::fabs(wrap(heading - lost_hdg_[k])) * 180.0 / kPi <= cfg_.lost_leg_heading_deg) return true;
    return false;
  }
  // VISION_LOST has just stopped a turn or a drive to `heading`. Counted from the first stop's place, not the newest's, so that a drift does not chain.
  void note_lost_leg(double heading) {
    if (cfg_.lost_leg_giveup <= 0) return;
    if (lost_leg_n_ == 0 || std::hypot(pose_.x - lost_leg_x_, pose_.y - lost_leg_y_) > cfg_.lost_leg_place_m) {
      lost_leg_n_ = 0;
      n_lost_hdg_ = n_early_hdg_ = 0;
      still_steps_ = 0;
      lost_leg_x_ = pose_.x;
      lost_leg_y_ = pose_.y;
    }
    still_only_ = true;
    // The headings of the stops before the giveup-th are kept too, first in the list: nothing is refused for them until then, and they get one more try
    // when nothing else is left (lost_end).
    if (n_lost_hdg_ < kMaxLostHdg) lost_hdg_[n_lost_hdg_++] = heading;
    if (++lost_leg_n_ < cfg_.lost_leg_giveup) {
      n_early_hdg_ = n_lost_hdg_;
      return;
    }
    note("explore: VISION_LOST has stopped %.0f legs at this place: no more from here to about heading %.0f deg", static_cast<double>(lost_leg_n_),
         heading * 180.0 / kPi);
    if (have_target_) give_up_lost();
  }
  // The target's frontier is given up until the rover is elsewhere (forget_lost).
  void give_up_lost() {
    if (n_ex_ >= kMaxExhausted) {
      std::memmove(exhausted_, exhausted_ + 1, (kMaxExhausted - 1) * sizeof(Wedge));
      --n_ex_;
    }
    Wedge w;
    w.x = static_cast<float>(target_x_);
    w.y = static_cast<float>(target_y_);
    w.r = static_cast<float>(cfg_.look_r_m);
    w.by_lost = true;
    exhausted_[n_ex_++] = w;
    ++stats_.giveups;
    ++stats_.lost_giveups;
    note("explore: giving up the frontier at (%.2f, %.2f) until the rover is somewhere else", target_x_, target_y_);
    have_target_ = false;
  }
  // The frontiers given up for VISION_LOST are offered again. True when there were any.
  bool offer_lost_again() {
    const std::size_t n = n_ex_;
    n_ex_ = static_cast<std::size_t>(std::remove_if(exhausted_, exhausted_ + n_ex_, [](const Wedge& w) { return w.by_lost; }) - exhausted_);
    return n_ex_ != n;
  }
  void forget_lost() {
    lost_leg_n_ = 0;
    n_lost_hdg_ = n_early_hdg_ = 0;
    still_only_ = false;
    still_steps_ = 0;
    if (offer_lost_again()) note("explore: away from where the camera kept losing the floor: the frontiers given up there are offered again");
  }
  // An outside director is not asked about frontiers whose leg would be refused after its choice (each answer takes seconds): they are given up first.
  // True when there were any (planned again on the next tick).
  bool drop_refused(const TileGrid& grid) {
    if (!still_only_ && !at_lost_place()) return false;
    const int own = planner_->goal_index();
    bool any = false;
    for (int k = 0; k < planner_->frontiers(); ++k) {
      Leg leg;
      if (!planner_->select(k) || !refused_goal(grid, &leg)) continue;
      const Frontier& f = planner_->goal_frontier();
      target_x_ = (f.near_cx + 0.5) * grid.cell_m();
      target_y_ = (f.near_cy + 0.5) * grid.cell_m();
      give_up_lost();
      any = true;
    }
    planner_->select(own);
    return any;
  }
  // A move that VISION_LOST did not stop has ended. That it was tracked says nothing of the next one the other way (a look at a frontier, then a leg into
  // what the camera had just lost), so the sweeps are asked until the rover is away from the stop's place.
  void still_asked() {
    if (std::hypot(pose_.x - lost_leg_x_, pose_.y - lost_leg_y_) > cfg_.lost_leg_place_m) still_only_ = false;
  }
  // The leg (or the turn to face it) to the planner's goal is one that lost_refuses.
  bool refused_goal(const TileGrid& grid, Leg* leg) {
    const bool have_leg = planner_->leg(pose_.x, pose_.y, cfg_.leg_max_m, leg) && leg->length >= 0.08;
    const Frontier& f = planner_->goal_frontier();
    return refused_way(have_leg, leg->heading, std::atan2((f.near_cy + 0.5) * grid.cell_m() - pose_.y, (f.near_cx + 0.5) * grid.cell_m() - pose_.x));
  }
  bool refused_way(bool have_leg, double leg_heading, double bearing) {
    const double to = have_leg ? leg_heading : bearing;
    const bool turns = std::fabs(wrap(to - pose_.heading)) * 180.0 / kPi > cfg_.face_min_deg;
    if ((!have_leg && !turns) || !lost_refuses(to)) return false;
    if (untracked(to)) {
      still_dir_ = wrap(to - pose_.heading) >= 0 ? 1 : -1;
      ++stats_.still_refusals;
      const StillView::Share s = swept_.share(cfg_.still_view, wrap(to - pose_.heading) * 180.0 / kPi);
      note("explore: the camera has nothing to track on the way to heading %.0f deg (%.0f of %.0f frames of the sweep could measure it): not setting off there",
           to * 180.0 / kPi, s.ok, s.n);
    }
    return true;
  }
  // A leg was refused on this station's sweep because there was nothing to track: turn a little and sweep again, still_steps times at one place. The first
  // turn is towards that leg, and the rest go on round the same way whatever has come into view since, so that they add up and do not go to and fro.
  bool still_step(std::int64_t now) {
    if (!still_only_ || still_dir_ == 0 || still_steps_ >= cfg_.still_steps) return false;
    if (still_steps_ == 0) step_dir_ = still_dir_;
    ++still_steps_;
    ++stats_.still_looks;
    note("explore: nothing to track where the frontiers are: turning %.0f deg and sweeping again (%.0f of %.0f)", step_dir_ * cfg_.still_step_deg,
         static_cast<double>(still_steps_), static_cast<double>(cfg_.still_steps));
    have_target_ = false;
    look_station_ = false;
    begin_turn(now, pose_.heading + step_dir_ * cfg_.still_step_deg * kPi / 180.0, After::kStation);
    still_only_ = still_turn_ = true;  // (a turn this short proves nothing: the next sweep is asked as this one was)
    return true;
  }
  // The plan has nothing to go for. True when that is because of the frontiers given up for VISION_LOST: offered again when the rover stands elsewhere now
  // (planned again on the next tick), or after a short turn to sweep from another heading, or for a second try of the first stops' headings; else the
  // run ends and says so. Each of these happens a bounded number of times at one place.
  bool lost_end(std::int64_t now, const TileGrid& grid, const CellRect& rect) {
    const bool unseen = still_only_ && still_dir_ != 0;  // (a leg was refused on this station's sweep)
    const bool here = at_lost_place() || unseen;
    if (!offer_lost_again()) return false;
    if (!here) {  // (the count stays: stops at the place it stands at now may have begun)
      note("explore: nothing else is left: the frontiers given up where the camera kept losing the floor are offered again from here");
      return true;
    }
    if (planner_->plan(grid, rect, pose_.x, pose_.y, cfg_.plan, nogo_, n_nogo_, exhausted_, n_ex_) != GridPlanner::kOk) return false;
    if (still_step(now)) return true;
    if (n_early_hdg_ > 0 && at_lost_place()) {
      std::memmove(lost_hdg_, lost_hdg_ + n_early_hdg_, (n_lost_hdg_ - n_early_hdg_) * sizeof lost_hdg_[0]);
      n_lost_hdg_ -= n_early_hdg_;
      n_early_hdg_ = 0;
      note("explore: nothing else is left here: the headings of the first stops are tried once more");
      return true;
    }
    stats_.frontiers_left = planner_->frontiers();
    char b[160];
    std::snprintf(b, sizeof b, "no leg could be driven: the camera loses the floor %s (%d legs, %d frontiers left)",
                  unseen ? "here and found nothing to track towards any frontier" : "each time one sets off from here", lost_leg_n_, planner_->frontiers());
    end_or_home(now, b);
    return true;
  }

  // ---- stations: stop, settle, sweep the head, give the mapper a moment ----
  // A station with no sweep after a stop that had not moved (ExploreConfig::fast_start_stops): settle, post, plan.
  void begin_quick_station(std::int64_t now) {
    still_asked();
    creep_leg_ = false;
    fwd_station_ = true;
    quick_stop_ = true;
    lost_mode_ = false;
    lost_since_ = 0;
    phase_ = Phase::kSettle;
    t_phase_ = now;
    set_cmd(0, 0, 0);
    ++stats_.quick_stations;
  }

  void begin_station(std::int64_t now, bool lost) {
    lay_held_push_mark();  // (a back-off that freed the rover has dropped it: one still held here was cut short, or did not)
    fwd_station_ = false;
    quick_stop_ = false;
    creep_leg_ = false;
    if (!lost && !still_turn_) still_asked();
    still_turn_ = false;
    swept_.clear();  // (this station's sweep is what counts)
    still_dir_ = 0;
    if (!lost) {
      have_station_ = true;
      station_t_ = now;
      station_x_ = pose_.x;
      station_y_ = pose_.y;
    }
    phase_ = Phase::kSettle;
    t_phase_ = now;
    lost_mode_ = lost;
    lost_since_ = 0;
    set_cmd(0, 0, 0);
    ++stats_.stations;
    const bool was_look = look_turn_;
    look_turn_ = false;
    look_ok_ = false;
    ++stations_since_look_;
    if (was_look) stations_since_look_ = 0;
    if (!lost && n_seen_ < kMaxSeen) {  // a place swept: where keyframes were taken, for the revisit rule and the match look
      SeenPlace sp;
      sp.x = pose_.x;
      sp.y = pose_.y;
      sp.heading = pose_.heading;
      sp.half_deg = staring() ? 0.0 : sweep_half();
      sp.look = was_look;
      seen_[n_seen_++] = sp;
      look_ok_ = !was_look;
    }
    if (revisiting_ && std::hypot(pose_.x - revisit_x_, pose_.y - revisit_y_) < 0.3) {
      ++stats_.revisit_arrivals;
      revisit_arrived_ = true;
    }
  }

  // The revisit rule: true when it sent a leg.
  bool try_revisit(std::int64_t now, const TileGrid& grid) {
    const bool uncertain = (pose_.flags & kFlagUncertain) && !(pose_.flags & kFlagLost);
    if (!uncertain) {
      if (revisit_tries_used_ > 0 && revisit_arrived_) ++stats_.revisit_cleared;  // went there, looked, and the pose is whole again
      revisit_tries_used_ = 0;
      revisiting_ = false;
      revisit_arrived_ = false;
      return false;
    }
    if (cfg_.revisit_tries <= 0 || revisit_tries_used_ > cfg_.revisit_tries) return false;
    if (revisit_arrived_) {  // swept there and still UNCERTAIN: that was a try
      revisit_arrived_ = false;
      revisiting_ = false;
      if (revisit_tries_used_ >= cfg_.revisit_tries) {
        revisit_tries_used_ = cfg_.revisit_tries + 1;  // spent: the run goes on as before for this episode
        return false;
      }
    }
    int best = -1;
    double bd = 1e9;
    for (std::size_t k = 0; k < n_seen_; ++k) {
      const double d = std::hypot(seen_[k].x - pose_.x, seen_[k].y - pose_.y);
      if (d < cfg_.revisit_min_m && !revisiting_) continue;
      if (d > cfg_.revisit_max_m || d >= bd) continue;
      if (corridor_blocked(grid, pose_.x, pose_.y, std::atan2(seen_[k].y - pose_.y, seen_[k].x - pose_.x), d)) continue;
      best = static_cast<int>(k);
      bd = d;
    }
    if (best < 0) return false;
    if (lost_refuses(std::atan2(seen_[best].y - pose_.y, seen_[best].x - pose_.x))) {  // the camera loses the way back too: on to the frontiers
      revisiting_ = false;
      return false;
    }
    if (!revisiting_) {
      revisiting_ = true;
      ++revisit_tries_used_;
      ++stats_.revisit_trips;
      note("explore: the pose is UNCERTAIN: going back %.1f m to a place already swept, to look at what the map knows (trip %.0f of %.0f)", bd,
           static_cast<double>(revisit_tries_used_), static_cast<double>(cfg_.revisit_tries));
    }
    const double hdg = std::atan2(seen_[best].y - pose_.y, seen_[best].x - pose_.x);
    revisit_x_ = seen_[best].x;
    revisit_y_ = seen_[best].y;
    Leg leg;
    leg.heading = hdg;
    leg.length = std::min(bd, cfg_.leg_max_m);
    leg.x = pose_.x + std::cos(hdg) * leg.length;
    leg.y = pose_.y + std::sin(hdg) * leg.length;
    leg.last = bd <= cfg_.leg_max_m;
    cur_rec_ = -1;  // (a trip to a place already swept: no frontier's leg)
    leg_ = leg;
    leg_sx_ = pose_.x;
    leg_sy_ = pose_.y;
    have_target_ = false;
    ++stats_.legs;
    begin_turn(now, leg.heading, After::kDrive);
    return true;
  }

  void settle(std::int64_t now) {
    set_cmd(0, 0, 0);
    const bool still = std::fabs(pose_.v) < 0.02 && std::fabs(pose_.w) < 0.05;
    if (since(now, t_phase_) >= cfg_.settle_s && (still || since(now, t_phase_) > 1.5)) {
      phase_ = fwd_station_ ? Phase::kPost : Phase::kSweep;
      t_phase_ = now;
    }
  }

  // The head's half-sweep: a station made to look at a frontier that is straight ahead (the rover has just turned to face it) needs only a
  // narrow one (ExploreConfig::look_sweep_half_deg; 0: the same as any station's).
  double sweep_half() const {
    return look_station_ && cfg_.look_sweep_half_deg > 0 ? std::min(cfg_.look_sweep_half_deg, cfg_.sweep_half_deg) : cfg_.sweep_half_deg;
  }

  // Searching for the home marker, a station STARES (the head ahead, still, home_stare_s) instead of sweeping: the home fix wants four agreeing finds
  // within 1.5 s from sharp frames, and a sweep passes the triangle in a few tenths of a second, at three frames a second: a sweep does not give them
  // (the twin's batch of 2026-12-10: 20 finds in one run, 0 sightings). A station of VISION_LOST recovery still sweeps.
  bool staring() const { return home_ && hp_ == HomePhase::kSearch && !lost_mode_; }

  double sweep_duration() const {
    if (staring()) return cfg_.home_stare_s;
    return (sweep_half() * 4.0) / cfg_.sweep_rate_dps + cfg_.sweep_hold_s;
  }
  // The pan angle t seconds into a sweep: centre to one side, across to the other, back to the centre.
  double sweep_pan(double t) const {
    if (staring()) return 0;
    const double h = sweep_half(), r = cfg_.sweep_rate_dps;
    const double t1 = h / r, t2 = t1 + 2 * h / r, t3 = t2 + h / r;
    if (t <= 0) return 0;
    if (t < t1) return -r * t;
    if (t < t2) return -h + r * (t - t1);
    if (t < t3) return h - r * (t - t2);
    return 0;
  }

  void sweep(std::int64_t now) {
    const double t = since(now, t_phase_);
    set_cmd(0, 0, sweep_pan(t));
    if (t >= sweep_duration()) {
      phase_ = Phase::kPost;
      t_phase_ = now;
      set_cmd(0, 0, 0);
    }
  }

  void post(std::int64_t now) {
    set_cmd(0, 0, 0);
    if (since(now, t_phase_) < cfg_.post_sweep_s) return;
    if (lost_mode_ && (pose_.flags & (kFlagLost | kFlagVisionLost))) {
      // The camera that has nothing to see (a blank wall a hand away) tracks again from a little further back.
      if (lost_backoffs_ < cfg_.lost_backoffs && have_range_ && range_cm_ < cfg_.lost_backoff_range_cm) {
        ++lost_backoffs_;
        note("explore: lost with a wall %.0f cm ahead: backing off", range_cm_);
        backing_from_lost_ = true;
        phase_ = Phase::kBackoff;
        t_phase_ = now;
        set_cmd(0, 0, 0);
        return;
      }
      if (lost_since_ == 0) lost_since_ = now;
      const bool vision_only = !(pose_.flags & kFlagLost);
      // Look around for texture: the head sweeps again, from here, before the run gives up (the camera may see more of
      // the room, or a skirting line, from another angle).
      if (lost_resweeps_ < cfg_.lost_resweeps && since(now, lost_since_) <= cfg_.lost_wait_s) {
        ++lost_resweeps_;
        note("explore: still lost: sweeping the head again (%.0f of %.0f)", static_cast<double>(lost_resweeps_),
             static_cast<double>(cfg_.lost_resweeps));
        phase_ = Phase::kSweep;
        t_phase_ = now;
        return;
      }
      if (vision_only && since(now, lost_since_) > cfg_.vision_wait_s && blind_legs_ < cfg_.max_blind_legs) {
        // The camera has nothing to track but the wheels still say where it is: a few legs on them, at the creep.
        blind_ = true;
        note("explore: VISION_LOST has not cleared: going on at the creep on the wheels (leg %.0f)", static_cast<double>(blind_legs_ + 1));
        lost_mode_ = false;
      } else if (since(now, lost_since_) > cfg_.lost_wait_s ||
                 (vision_only && blind_legs_ >= cfg_.max_blind_legs && since(now, lost_since_) > cfg_.vision_wait_s)) {
        begin_finish(now, "the pose is lost");
        return;
      } else {
        return;
      }
    }
    lost_backoffs_ = 0;
    lost_resweeps_ = 0;
    if (fwd_station_ && quick_stop_) {  // after a start stop: not a look either, and not counted as one
      fwd_station_ = false;
      quick_stop_ = false;
      phase_ = Phase::kPlan;
      t_phase_ = now;
      return;
    }
    if (fwd_station_) {  // a forward look: the head did not sweep, so nothing is "looked at" (no wedge is given up), and the plan goes on
      fwd_station_ = false;
      ++fwd_in_row_;
      ++stats_.fwd_stations;
      phase_ = Phase::kPlan;
      t_phase_ = now;
      return;
    }
    fwd_in_row_ = 0;
    // What this station looked at is done.
    {
      // The sector the sweep covered: frontier cells still in it are what the sonar could not settle from here.
      Wedge w;
      w.x = static_cast<float>(pose_.x);
      w.y = static_cast<float>(pose_.y);
      w.r = static_cast<float>(cfg_.look_r_m);
      w.heading = static_cast<float>(pose_.heading);
      w.half_angle = static_cast<float>((sweep_half() + cfg_.look_beam_deg) * kPi / 180.0);
      if (n_ex_ >= kMaxExhausted) {  // full: the oldest goes (not within the time limit at these sizes)
        std::memmove(exhausted_, exhausted_ + 1, (kMaxExhausted - 1) * sizeof(Wedge));
        --n_ex_;
      }
      exhausted_[n_ex_++] = w;
      have_target_ = false;
      look_station_ = false;
    }
    look_due_ = look_ok_ && cfg_.match_look.enabled;  // a full sweep of a station entered in seen_ (never a look's own): the plan may look back first
    look_ok_ = false;
    phase_ = Phase::kPlan;
    t_phase_ = now;
  }

  // The match look (ExploreConfig::match_look): after a station's full sweep, turn to an earlier near station's heading and sweep again. True when it
  // began the turn. Not while lost, blind, going to a pose or home, or searching for the marker.
  bool try_match_look(std::int64_t now) {
    if (!look_due_) return false;
    look_due_ = false;
    const MatchLookConfig& c = cfg_.match_look;
    if (!c.enabled || blind_ || lost_mode_ || still_only_ || goto_on_ || home_ || n_seen_ < 2) return false;
    if (stations_since_look_ < c.gap) return false;
    if (pose_.flags & (kFlagLost | kFlagVisionLost)) return false;
    const int k = choose_match_look(seen_, n_seen_, c);
    if (k < 0) return false;
    const SeenPlace& p = seen_[static_cast<std::size_t>(k)];
    const SeenPlace& cur = seen_[n_seen_ - 1];
    if (std::hypot(pose_.x - cur.x, pose_.y - cur.y) > 0.08) return false;  // (the station's place: the rover has not moved since its sweep)
    ++stats_.match_looks;
    note("explore: match look: turning %.0f deg to the heading of station place %.0f (%.2f m away), to sweep where it looked",
         wrap(p.heading - pose_.heading) * 180.0 / kPi, static_cast<double>(k), std::hypot(p.x - pose_.x, p.y - pose_.y));
    look_turn_ = true;
    look_station_ = false;  // the station's own full sweep, not a look at a frontier's narrow one
    begin_turn(now, p.heading, After::kStation);
    return true;
  }

  // Counted per pose frame: how many in a row had the gyro.
  void track_gyro(const ExplorePose& p) { gyro_good_frames_ = p.gyro_valid ? gyro_good_frames_ + 1 : 0; }

  // The gyro gate, once per tick after the phase has said what it wants: a drive, pivot or back-off asked for while the gyro is away is not
  // sent (zero instead) until the gyro has been back for gyro_resume_frames pose frames. The hub's gaps come with motor power, and a gap in
  // progress ends by itself at rest, so stopping loses nothing but time; what is not done is moving on the camera and the motor model alone
  // (a pivot of 10 % error in the twin's gyro-less runs: docs/2026-12-06-rest-lock.md). The head's sweeps and the settling go on. Timers that
  // mean "this long of moving" (the phase's, the no-progress check, the corridor check) are held back by the time spent waiting.
  // Returns true when the run ended here.
  bool gyro_gate(std::int64_t now) {
    const double dt = gyro_t_ != 0 ? std::min(since(now, gyro_t_), 0.25) : 0.0;
    gyro_t_ = now;
    const bool wants = holding_ && moving_phase() && (cmd_lin_ != 0.0 || cmd_ang_ != 0.0);
    gyro_.update(dt, wants, pose_.gyro_valid);
    if (!cfg_.gyro_hold || !gyro_.ever_ok()) return false;  // no gyro at all (no IMU): nothing to wait for; the filter runs without one
    if (gyro_held_ && gyro_good_frames_ >= cfg_.gyro_resume_frames) {
      gyro_held_ = false;
      if (gyro_held_s_ > 1.5) note("explore: the gyro is back after %.1f s: driving on", gyro_held_s_);
      gyro_held_s_ = 0;
    }
    if (wants && !gyro_held_ && !pose_.gyro_valid) {
      gyro_held_ = true;
      gyro_held_s_ = 0;
      ++stats_.gyro_holds;
    }
    if (!gyro_held_ || !wants) return false;
    gyro_held_s_ += dt;
    stats_.gyro_hold_s += dt;
    t_phase_ += static_cast<std::int64_t>(dt * 1e9);
    drive_ref_t_ += static_cast<std::int64_t>(dt * 1e9);
    corridor_t_ += static_cast<std::int64_t>(dt * 1e9);
    cmd_lin_ = cmd_ang_ = 0;
    if (gyro_held_s_ > cfg_.gyro_wait_s) {
      char b[120];
      std::snprintf(b, sizeof b, "the gyro did not come back within %.0f s", cfg_.gyro_wait_s);
      begin_finish(now, b);
      return true;
    }
    return false;
  }
  // The run's own limit: the gyro away over gyro_max_away of the wanted driving, once gyro_min_driven_s of it was wanted.
  bool gyro_limit(std::int64_t now) {
    if (cfg_.gyro_max_away <= 0) return false;
    const double share = gyro_.away_share_if(cfg_.gyro_min_driven_s);
    if (share <= cfg_.gyro_max_away) return false;
    char b[140];
    std::snprintf(b, sizeof b, "the gyro was away %.0f %% of the last %.0f s of driving: not exploring on this pose", 100 * share,
                  cfg_.gyro_window_s);
    begin_finish(now, b);
    return true;
  }

  // ---- planning ----
  void plan(std::int64_t now, const TileGrid& grid) {
    set_cmd(0, 0, 0);
    if (!pose_fresh(now)) {
      if (since(now, t_phase_) > cfg_.pose_dead_s) begin_finish(now, "no pose from the filter");
      return;
    }
    if (blind_ && blind_legs_ >= cfg_.max_blind_legs) return begin_finish(now, "the pose is lost (the camera did not recover)");
    if (goto_on_) return plan_goto(now, grid);
    if (lost_leg_n_ > 0 && std::hypot(pose_.x - lost_leg_x_, pose_.y - lost_leg_y_) > cfg_.lost_leg_forget_m) forget_lost();
    if (std::hypot(pose_.x, pose_.y) > cfg_.start_creep.near_start_m) left_start_ = true;
    if (try_match_look(now)) return;
    look_turn_ = false;  // (a look's turn that ended without its station: the next station is no look)
    const CellRect rect = run_rect(grid);
    const std::int64_t t0 = clock_ != nullptr ? clock_() : 0;
    const GridPlanner::Status st = planner_->plan(grid, rect, pose_.x, pose_.y, cfg_.plan, nogo_, n_nogo_, exhausted_, n_ex_);
    if (clock_ != nullptr) {
      const std::int64_t dt = clock_() - t0;
      stats_.plan_ns_sum += dt;
      if (dt > stats_.plan_ns_max) stats_.plan_ns_max = dt;
    }
    ++stats_.plans;
    if (st == GridPlanner::kNoFrontier || st == GridPlanner::kNoReachable) {
      // With the camera as the only sensor an empty map is not an explored room: nothing has been seen yet. Wait (planning again each
      // tick) for the camera to answer once, then end with a reason of its own.
      if (cfg_.camera_range && !cam_answered_ever_) {
        if (since(now, t_phase_) > cfg_.camera_evidence_wait_s) return begin_finish(now, "no camera evidence: nothing seen (no frame answered)");
        return;
      }
      if (try_start_creep(now, grid)) return;
      if (cfg_.camera_range && n_ex_ > 0) {
        // Frontiers that were looked at and given up are not "explored": the camera could not certify the floor beyond them. Once the
        // give-ups are forgotten and tried again (the map has changed since); and if there are still frontiers that only the give-ups hide,
        // the run ends with a reason of its own, which says that there is open floor left that it could not certify.
        if (passes_ < cfg_.retry_passes) {
          ++passes_;
          ++stats_.retry_passes;
          n_ex_ = 0;
          range_in_row_ = looks_in_row_ = 0;
          note("explore: nothing left but frontiers the camera could not settle: trying them again (pass %.0f of %.0f)", static_cast<double>(passes_),
               static_cast<double>(cfg_.retry_passes));
          return;
        }
        if (lost_end(now, grid, rect)) return;
        const GridPlanner::Status again = planner_->plan(grid, rect, pose_.x, pose_.y, cfg_.plan, nogo_, n_nogo_, exhausted_, 0);
        if (again == GridPlanner::kOk) {
          ++stats_.uncertified_ends;
          stats_.frontiers_left = planner_->frontiers();
          char u[140];
          std::snprintf(u, sizeof u, "open floor the camera could not certify: %d frontiers looked at and given up", planner_->frontiers());
          return end_or_home(now, u);
        }
      }
      if (!cfg_.camera_range && lost_end(now, grid, rect)) return;
      // Frontiers that exist but that no way leads to (the stops' no-go marks, the clearance) are open floor too: the camera has not
      // certified a way to them, and a room is not "explored" with them in it.
      if (cfg_.camera_range && st == GridPlanner::kNoReachable && planner_->frontiers() > 0) {
        ++stats_.uncertified_ends;
        stats_.frontiers_left = planner_->frontiers();
        char u[140];
        std::snprintf(u, sizeof u, "open floor the camera could not certify: %d frontiers, none with a way to them (stops, clearance)",
                      planner_->frontiers());
        return end_or_home(now, u);
      }
      explored_ = true;
      char b[120];
      std::snprintf(b, sizeof b, "explored: %s (%d frontiers, %d unreachable)",
                    st == GridPlanner::kNoFrontier ? "no frontier left" : "no reachable frontier left", planner_->frontiers(),
                    planner_->frontiers_unreachable());
      return end_or_home(now, b);
    }
    if (st != GridPlanner::kOk) {
      char b[96];
      std::snprintf(b, sizeof b, "the planner cannot plan (status %d: the rover is outside the box?)", static_cast<int>(st));
      return begin_finish(now, b);
    }
    // Inside an off-limits rectangle (the operator fenced the spot the rover stands on): the planner's way out is planned like any
    // path; it is said once, and from then on nothing goes back in.
    if (!inside_noted_ && cfg_.off_limits.near(pose_.x, pose_.y, 0.0)) {
      inside_noted_ = true;
      note("explore: the rover stands inside an off-limits rectangle: leaving by the shortest way out, and keeping out from then on");
    }
    if (try_revisit(now, grid)) return;
    if (cfg_.director == kDirectorExternal && drop_refused(grid)) return;
    if (!decide(now, grid)) return;  // standing for a director's choice (kChoose): choose() goes on from there
    go(now, grid);
  }

  // The creeping first leg (start_creep.hpp): the plan just made has no leg to offer (looking from here is used up: every frontier given up, or none
  // with a way to it). True when a creep was begun (or a short turn, still_step, where one was refused only for want of anything to track): it is an ordinary leg from here on, turned to and driven by the same code with every stop on, but for
  // drive()'s `creep_leg_` lines (the speed, the contact rule, the look before the wheels turn, and the end at uncertified floor, which is what it is for).
  // Bounded by max_creeps a run, whatever becomes of each, and by near_start_m from the new map's start, the map's (0, 0): once a plan of this run was made
  // farther off than that there is none, also when the rover comes back.
  bool try_start_creep(std::int64_t now, const TileGrid& grid) {
    const StartCreepParams& p = cfg_.start_creep;
    if (!p.enabled || !cfg_.camera_range || !cfg_.camera.near_approach || cfg_.tilt_mode != ExploreConfig::TiltMode::kStop) return false;
    if (goto_on_ || home_ || blind_ || (pose_.flags & kFlagLost)) return false;
    if (n_ex_ == 0 && planner_->frontiers() == 0) return false;  // no frontier at all: explored, not shut in
    if (n_creeps_ >= kMaxCreeps || n_creeps_ >= static_cast<std::size_t>(std::max(p.max_creeps, 0))) return false;
    if (left_start_) return false;
    int unseen_dir = 0;  // the side of the nearest way that nothing is against but that there is nothing to track on it
    const auto refused = [&](double h, double len) {
      if (corridor_blocked(grid, pose_.x, pose_.y, h, len, true)) return true;
      if (!lost_refuses(h)) return false;
      if (unseen_dir == 0 && untracked(h)) unseen_dir = wrap(h - pose_.heading) >= 0 ? 1 : -1;
      return true;
    };
    StartCreepWay w;
    if (!start_creep_way(grid, pose_.x, pose_.y, pose_.heading, p, cfg_.plan.body_radius_m + cfg_.plan.margin_m, cfg_.camera.body_front_m, cfg_.plan.occupied_min,
                         cfg_.plan.free_max, creeps_, n_creeps_, refused, &w)) {
      if (unseen_dir != 0) {  // (no frontier was given up for it, so lost_end would not turn)
        still_dir_ = unseen_dir;
        if (still_step(now)) return true;
      }
      note("explore: creep: no leg from the start and no way to creep either (something known on it, or too little known floor beyond it)");
      return false;
    }
    creeps_[n_creeps_].x = pose_.x;
    creeps_[n_creeps_].y = pose_.y;
    creeps_[n_creeps_].heading = w.heading;
    ++n_creeps_;
    ++stats_.start_creeps;
    creep_leg_ = true;
    have_target_ = false;
    look_station_ = false;
    looks_in_row_ = 0;
    leg_ = Leg();
    leg_.heading = w.heading;
    leg_.length = p.len_m;
    leg_.x = pose_.x + std::cos(w.heading) * p.len_m;
    leg_.y = pose_.y + std::sin(w.heading) * p.len_m;
    leg_sx_ = pose_.x;
    leg_sy_ = pose_.y;
    ++stats_.legs;
    cur_rec_ = -1;  // (it is for no frontier: a stop on it is no stop on the way to one)
    say("explore: creep %zu of at most %d: no leg from the start: %.2f m at %.0f cm/s to heading %.0f deg (known floor beyond it %.2f m, unknown on the way %.2f m)",
        n_creeps_, p.max_creeps, p.len_m, p.mps * 100.0, w.heading * 180.0 / kPi, w.beyond_m, w.unknown_m);
    begin_turn(now, w.heading, After::kDrive);
    return true;
  }

  // The plan's goal is the frontier that was chosen (decide(), or the rule's own): the target, the leg, or a look from here.
  void go(std::int64_t now, const TileGrid& grid) {
    const double cell = grid.cell_m();
    // The frontier this plan is for: looked at from where the path ends.
    const Frontier& f = planner_->goal_frontier();
    target_x_ = (f.near_cx + 0.5) * cell;
    target_y_ = (f.near_cy + 0.5) * cell;
    have_target_ = true;

    Leg leg;
    bool have_leg;
    if (cfg_.first_leg_m > 0 && !first_leg_done_) {
      // TWIN TESTS (--explore-first-leg): the first leg is the one asked for, whatever the planner chose; it is driven, and ends STUCK or
      // blocked, by the same code as any other leg, so a test gets the stuck mark of the real path without depending on the planner's luck.
      first_leg_done_ = true;
      leg.heading = cfg_.first_leg_heading_rad;
      leg.length = cfg_.first_leg_m;
      leg.x = pose_.x + std::cos(leg.heading) * leg.length;
      leg.y = pose_.y + std::sin(leg.heading) * leg.length;
      have_leg = true;
    } else {
      have_leg = planner_->leg(pose_.x, pose_.y, cfg_.leg_max_m, &leg) && leg.length >= 0.08;
    }
    {  // to a heading the camera lost here before (another frontier the same way), or would lose: not tried, planned again without this one
      if (refused_way(have_leg, leg.heading, std::atan2(target_y_ - pose_.y, target_x_ - pose_.x))) return give_up_lost();
    }
    if (have_leg) {
      look_station_ = false;
      looks_in_row_ = 0;
      leg_ = leg;
      leg_sx_ = pose_.x;
      leg_sy_ = pose_.y;
      note("explore: leg %.2f m to heading %.0f deg", leg.length, leg.heading * 180.0 / kPi);
      ++stats_.legs;
      count_try();
      if (blind_) ++blind_legs_;
      begin_turn(now, leg.heading, After::kDrive);
      return;
    }
    // Already where the frontier is looked at from: face it and sweep.
    // With the camera as the only sensor the sweep may not settle the frontier (the camera confirms floor to 0.75 m only, and a view that
    // is not nearer does not make a cell free): the third time in a row at the same place the frontier is given up, as a repeated stop is.
    if (cfg_.camera_range && ++looks_in_row_ >= cfg_.look_giveup && have_target_ && n_ex_ < kMaxExhausted) {
      Wedge w;
      w.x = static_cast<float>(target_x_);
      w.y = static_cast<float>(target_y_);
      w.r = static_cast<float>(cfg_.look_r_m);
      w.heading = 0;
      w.half_angle = static_cast<float>(kPi);
      exhausted_[n_ex_++] = w;
      looks_in_row_ = 0;
      ++stats_.giveups;
      note("explore: the camera could not settle the frontier after three looks: giving it up");
      have_target_ = false;
      return;
    }
    leg_.last = true;
    leg_.length = 0;
    look_station_ = cfg_.camera_range;
    const double bearing = std::atan2(target_y_ - pose_.y, target_x_ - pose_.x);
    note("explore: looking at the frontier from here, bearing %.0f deg, %.2f m away (look %.0f)", bearing * 180.0 / kPi,
         std::hypot(target_x_ - pose_.x, target_y_ - pose_.y), static_cast<double>(looks_in_row_));
    if (std::fabs(wrap(bearing - pose_.heading)) * 180.0 / kPi > cfg_.face_min_deg) {
      begin_turn(now, bearing, After::kStation);
    } else {
      begin_station(now, false);
    }
  }

  // ---- go to a map pose, and go home (rover-bot#149, docs/2026-12-10-go-home.md) ----
  enum class HomePhase : std::uint8_t { kApproach, kSearch, kFinal, kBlindPark, kParked };
  enum class Step : std::uint8_t { kArrived, kLeg, kNoWay, kStuck };

  double marker_x() const { return have_sight_ ? sight_.x : cfg_.home_x; }
  double marker_y() const { return have_sight_ ? sight_.y : cfg_.home_y; }
  double marker_dir() const { return (have_sight_ && sight_.point_known) ? sight_.point_dir : cfg_.home_heading; }
  // The triangle's outline looks the same from each corner, so a wrongly picked centre line reads the point exactly a third of a turn off, with finds that
  // agree (docs/2026-12-28-park-a-third-off.md). The map's heading says which third: a read over 60 degrees from home's is turned by thirds until it is not.
  bool fold_point(double* dir) const {
    const double third = 2.0 * kPi / 3.0, n = std::round(wrap(*dir - cfg_.home_heading) / third);
    if (n == 0) return false;
    *dir = wrap(*dir - n * third);
    return true;
  }
  bool sight_ok(std::int64_t now) const {
    return have_sight_ && since(now, sight_rx_) <= cfg_.home_sight_age_s && sight_.spread_m <= cfg_.home_max_spread_m;
  }

  void set_hp(std::int64_t now, HomePhase p) {
    const double dt = hp_t_ != 0 ? since(now, hp_t_) : 0.0;
    switch (hp_) {
      case HomePhase::kApproach: stats_.home_approach_s += dt; break;
      case HomePhase::kSearch: stats_.home_search_total_s += dt; break;
      case HomePhase::kFinal: case HomePhase::kBlindPark: stats_.home_final_s += dt; break;
      default: break;
    }
    hp_ = p;
    hp_t_ = now;
  }

  // Going home begins (from the start of a go-home run, or from the end of an exploring run that ended in order).
  void start_home(std::int64_t now) {
    home_ = true;
    goto_on_ = true;
    hp_ = HomePhase::kApproach;
    hp_t_ = now;
    home_t0_ = now;
    near_looked_ = false;
    near_search_ = false;
    stage_bad_ = 0;
    stage_valid_ = false;
    stage_last_i_ = -1;
    stage_fail_ = 0;
    stage_stops_seen_ = stats_.range_stops;
    search_step_ = 0;
    final_tries_ = final_back_ = 0;
    final_demoted_ = false;
    push_again_used_ = push_mark_held_ = false;
    park_pivoted_ = false;
    park_tries_ = 0;
    scale_ref_set_ = false;
    fix_wait_ = false;
    scale_path_ = scale_est_ = scale_true_ = 0;
    stats_.home_scale = 1.0;
    home_not_seen_ = false;
    already_home_ = false;
    refused_text_[0] = '\0';
    final_leg_ = false;
    park_check_ = false;
    servo_len_ = 0;
    retrace_leg_ = false;
    rt_state_ = RtState::kNone;
    rt_i_ = 0;
    rt_leg_open_ = false;
    rt_blocks_ = rt_blocks_total_ = rt_replans_ = 0;
    rt_fell_back_ = false;
    ++stats_.home_runs;
  }

  // An exploring run's orderly end (time limit, distance limit, explored, open floor it could not certify, no leg could be driven): with
  // return_home the rover goes home first; the reason is then the exploring run's own, with what became of the homing after it.
  void end_or_home(std::int64_t now, const char* why) {
    if (cfg_.return_home && !home_ && holding_ && cfg_.mode == ExploreMode::kExplore) {
      std::snprintf(explore_reason_, sizeof explore_reason_, "%s", why);
      limit_s_ = elapsed_s(now) + cfg_.return_home_s;
      path_limit_m_ = stats_.path_m + cfg_.return_home_path_m;
      start_home(now);
      char b[200];
      std::snprintf(b, sizeof b, "explore: %s: going home before the run ends", why);
      sink_->log(b);
      begin_station(now, false);
      return;
    }
    begin_finish(now, why);
  }

  CellRect goto_rect(const TileGrid& grid) const { return run_rect(grid); }

  // The cells the planner and the frontier search cover (rover-bot#193): the run's box when it has one; with none, the whole map: the grid's
  // extent (its tiles, which hold every cell the map knows; a frontier's unknown neighbour outside them still counts as unknown) with a metre
  // around the rover, read again at each plan so that it grows as the map does. Nothing known lies outside it, so no frontier is cut off; a
  // map longer than kExploreBoxMaxSide_m on an axis (the planner's room) is covered by a window of that length that holds the rover.
  CellRect run_rect(const TileGrid& grid) const {
    BoxRect b{cfg_.box_x0, cfg_.box_y0, cfg_.box_x1, cfg_.box_y1};
    if (!cfg_.has_box) b = default_explore_box({pose_.x, pose_.y, pose_.x, pose_.y}, pose_.x, pose_.y, 1.0, &grid);
    CellRect rect;
    rect.min_cx = TileGrid::cell_of(static_cast<float>(b.x0), grid.cell_m());
    rect.min_cy = TileGrid::cell_of(static_cast<float>(b.y0), grid.cell_m());
    rect.max_cx = TileGrid::cell_of(static_cast<float>(b.x1), grid.cell_m()) - 1;
    rect.max_cy = TileGrid::cell_of(static_cast<float>(b.y1), grid.cell_m()) - 1;
    return rect;
  }

  // Plans to (gx, gy) through cells known free (no exploring); true with the path's end in (ex, ey).
  bool plan_place(const TileGrid& grid, double gx, double gy, double near_m, double* ex, double* ey) {
    bool exact = false;
    plan_grid_ = &grid;  // (act_on_plan asks the map's check of the leg the plan offers, and plans again: the grid is this tick's)
    plan_near_m_ = near_m;
    const GridPlanner::Status st =
        planner_->plan_to(grid, goto_rect(grid), pose_.x, pose_.y, cfg_.plan, nogo_, n_nogo_, gx, gy, near_m, &exact, ex, ey);
    ++stats_.goto_plans;
    return st == GridPlanner::kOk;
  }

  // The plan just made (plan_place) is driven: arrived, or the first leg started (turn, then drive), or the path has no leg.
  Step act_on_plan(std::int64_t now, double gx, double gy, double ex, double ey, double tol) {
    if (std::hypot(pose_.x - gx, pose_.y - gy) <= tol || std::hypot(pose_.x - ex, pose_.y - ey) <= 0.08) return Step::kArrived;
    Leg leg;
    // A first leg under kMergeLegM (the path bends at once) is merged with the next steps of the path (GridPlanner::leg), and driven as a short creep
    // (down to kCreepLegM) when the map refuses the merged leg: a leg under 0.08 m used to end the leg as "the path has no leg to drive" (2026-12-12).
    constexpr double kMergeLegM = 0.12, kCreepLegM = 0.03;
    bool creep_leg = false;
    bool have_leg = planner_->leg(pose_.x, pose_.y, cfg_.leg_max_m, &leg, cfg_.leg_one_predicate ? kMergeLegM : 0.0);
    // A leg the map's own check would abandon at once is never offered (2026-12-12 afternoon: the planner offered the same leg ten times, the check refused it
    // ten times). The leg is shortened along the path while that helps; else the place it is refused at is marked and the planner is asked again, so that the
    // way it finds is a way round; and when it has none the run ends saying so (finish_no_way), not begins the leg again.
    for (int attempt = 0; cfg_.leg_one_predicate && have_leg && leg.length >= 0.08 && plan_grid_ != nullptr; ++attempt) {
      double bx = 0, by = 0;
      if (!leg_refused(*plan_grid_, pose_.x, pose_.y, leg.heading, leg.length, false, 1.0, &bx, &by)) break;
      ++stats_.leg_refused;
      bool shortened = false;
      for (double cap = leg.length - 0.05; cap >= 0.08 && !shortened; cap -= 0.05) {
        Leg c;
        if (!planner_->leg(pose_.x, pose_.y, cap, &c) || c.length < 0.08) break;
        if (c.length < leg.length - 1e-6 && !leg_refused(*plan_grid_, pose_.x, pose_.y, c.heading, c.length, false, 1.0, nullptr, nullptr)) {
          say("explore: goto: the map refuses the leg of %.2f m to heading %.0f deg at (%.2f, %.2f): a leg of %.2f m instead", leg.length, leg.heading * 180.0 / kPi, bx, by,
               c.length);
          leg = c;
          shortened = true;
        }
      }
      if (shortened) break;
      {  // the plain chord (not merged), if it is a short creep the map allows: driven, not counted as a leg that cannot be
        Leg c;
        if (planner_->leg(pose_.x, pose_.y, cfg_.leg_max_m, &c) && c.length >= kCreepLegM && c.length < leg.length - 1e-6 &&
            !leg_refused(*plan_grid_, pose_.x, pose_.y, c.heading, c.length, false, 1.0, nullptr, nullptr)) {
          leg = c;
          creep_leg = true;
          break;
        }
      }
      mark_refused(bx, by);
      double ex2 = 0, ey2 = 0;
      if (attempt >= 3 || !plan_place(*plan_grid_, gx, gy, plan_near_m_, &ex2, &ey2)) {
        std::snprintf(refused_text_, sizeof refused_text_, "the leg of %.2f m to heading %.0f deg is refused by the map at (%.2f, %.2f) and the planner has no way round",
                      leg.length, leg.heading * 180.0 / kPi, bx, by);
        say("explore: goto: %s", refused_text_);
        ++stats_.goto_no_way;
        return Step::kNoWay;
      }
      say("explore: goto: the map refuses the leg of %.2f m to heading %.0f deg at (%.2f, %.2f): asking the planner for a way round", leg.length, leg.heading * 180.0 / kPi, bx,
           by);
      ex = ex2;
      ey = ey2;
      have_leg = planner_->leg(pose_.x, pose_.y, cfg_.leg_max_m, &leg, kMergeLegM);
    }
    refused_text_[0] = '\0';
    if (!have_leg || leg.length < (creep_leg ? kCreepLegM : 0.08)) {
      // A path whose first leg is a few centimetres is no leg to drive. Within a quarter of a metre of where the path ends, that is as near as the
      // planner can put the rover to the goal: arrived (the staging pose, and the goal of a go-to, are not metre-exact things). Farther, the path is no good.
      const double to_end = std::hypot(pose_.x - ex, pose_.y - ey);
      note("explore: goto: the path has no leg to drive from here (first leg %.2f m, 0 = none; its end %.2f m away, the goal %.2f m)", have_leg ? static_cast<double>(leg.length) : 0.0,
           to_end, std::hypot(pose_.x - gx, pose_.y - gy));
      if (to_end <= 0.25) return Step::kArrived;
      return Step::kStuck;
    }
    // The same leg begun again and again from the same place, the pose not having moved (2026-12-12, run 2: "goto leg 0.66 m to heading 131 deg" four times
    // running with no stop line between, then a no-floor stop, then the four again): whatever ends such a leg silently (a leg the planner re-makes after a
    // quick station, a frame change in a turn), the rover is not going anywhere by it. The third in a row is a leg that cannot be driven: for a go-home run the
    // staging place of the ring is given up, and the leg is abandoned (which counts toward the run's verdict) instead of being begun for ever.
    if (goto_leg_n_ > 0 && std::hypot(pose_.x - goto_leg_x_, pose_.y - goto_leg_y_) < 0.04 && std::fabs(wrap(leg.heading - goto_leg_h_)) < 3.0 * kPi / 180.0) ++goto_leg_n_;
    else goto_leg_n_ = 1;
    goto_leg_x_ = pose_.x;
    goto_leg_y_ = pose_.y;
    goto_leg_h_ = leg.heading;
    if (goto_leg_n_ >= 3) {
      goto_leg_n_ = 0;
      ++stats_.goto_same_leg_guards;
      note("explore: goto: the same leg (%.2f m to heading %.0f deg) begun three times from one place without moving: given up", leg.length, leg.heading * 180.0 / kPi);
      if (home_ && hp_ == HomePhase::kApproach && stage_last_i_ >= 0) {
        stage_bad_ |= 1u << stage_last_i_;
        stage_fail_ = 0;
        ++stats_.home_stage_fallbacks;
      }
      return Step::kStuck;
    }
    final_leg_ = false;
    retrace_leg_ = false;
    leg_ = leg;
    leg_.last = false;
    leg_sx_ = pose_.x;
    leg_sy_ = pose_.y;
    have_target_ = false;
    look_station_ = false;
    ++stats_.legs;
    ++stats_.goto_legs;
    if (hp_ == HomePhase::kApproach && home_) ++stats_.home_approach_legs;
    note("explore: goto leg %.2f m to heading %.0f deg", leg.length, leg.heading * 180.0 / kPi);
    begin_turn(now, leg.heading, After::kDrive);
    return Step::kLeg;
  }

  Step step_to(std::int64_t now, const TileGrid& grid, double gx, double gy, double near_m, double tol) {
    double ex = 0, ey = 0;
    if (!plan_place(grid, gx, gy, near_m, &ex, &ey)) {
      ++stats_.goto_no_way;
      return Step::kNoWay;
    }
    return act_on_plan(now, gx, gy, ex, ey, tol);
  }

  void plan_goto(std::int64_t now, const TileGrid& grid) {
    set_cmd(0, 0, 0);
    if (!pose_fresh(now)) {
      if (since(now, t_phase_) > cfg_.pose_dead_s) begin_finish(now, "no pose from the filter");
      return;
    }
    if (!home_) {  // plain go-to
      const Step s = step_to(now, grid, goal_x_, goal_y_, cfg_.goto_near_m, cfg_.goto_tol_m);
      if (s == Step::kNoWay) {
        if (refused_text_[0] == '\0') return begin_finish(now, "no known way to the goal");
        char b[300];
        std::snprintf(b, sizeof b, "no way to the goal on the map from here: %s", refused_text_);
        return begin_finish(now, b);
      }
      if (s == Step::kStuck) return abandon_leg(now);
      if (s == Step::kArrived) {
        if (cfg_.goto_heading_set && std::fabs(wrap(cfg_.goto_heading - pose_.heading)) * 180.0 / kPi > cfg_.goto_heading_tol_deg && !park_pivoted_) {
          park_pivoted_ = true;
          return begin_turn(now, cfg_.goto_heading, After::kPark);
        }
        return parked(now);
      }
      return;
    }
    switch (hp_) {
      case HomePhase::kApproach: return home_approach(now, grid);
      case HomePhase::kSearch: return home_search(now);
      case HomePhase::kFinal: return home_final(now);
      case HomePhase::kBlindPark: return home_blind_park(now, grid);
      case HomePhase::kParked: return begin_finish(now, "parked");
    }
  }

  // A close range reading the map explains: an occupied cell within 0.15 m (the map's and the reading's own error) of where the reading says the
  // obstacle is, straight ahead of the body's front.
  bool range_explained(const TileGrid& grid, double range_m) const {
    const double d = range_m + cfg_.camera.body_front_m;
    const double px = pose_.x + d * std::cos(pose_.heading), py = pose_.y + d * std::sin(pose_.heading);
    const double cell = grid.cell_m();
    const int r = static_cast<int>(std::ceil(0.15 / cell));
    const int c0x = TileGrid::cell_of(static_cast<float>(px), grid.cell_m()), c0y = TileGrid::cell_of(static_cast<float>(py), grid.cell_m());
    for (int iy = -r; iy <= r; ++iy)
      for (int ix = -r; ix <= r; ++ix)
        if (std::hypot(ix * cell, iy * cell) <= 0.15 && grid.get(c0x + ix, c0y + iy) >= cfg_.plan.occupied_min) return true;
    return false;
  }

  // A place from which the marker can be seen: no cell of the map between them is occupied (the line is sampled twice a cell).
  bool stage_sees_marker(const TileGrid& grid, double cx, double cy, double mx, double my) const {
    const double cell = grid.cell_m();
    const double len = std::hypot(mx - cx, my - cy);
    // (not the last quarter metre: a mark made near the marker, by a stop in an earlier pass, would otherwise blind every place on the ring at once)
    const double seen_len = std::max(0.0, len - 0.25);
    const int n = std::max(1, static_cast<int>(seen_len / (cell * 0.5)));
    for (int k = 0; k <= n; ++k) {
      const double f = seen_len / len * static_cast<double>(k) / n;
      const double x = cx + (mx - cx) * f, y = cy + (my - cy) * f;
      if (grid.get(TileGrid::cell_of(static_cast<float>(x), grid.cell_m()), TileGrid::cell_of(static_cast<float>(y), grid.cell_m())) >= cfg_.plan.occupied_min) return false;
    }
    return true;
  }

  // At the staging pose: face the marker and look.
  void arrive_at_stage(std::int64_t now, double mx, double my) {
    rt_leg_open_ = false;
    set_hp(now, HomePhase::kSearch);
    search_t0_ = now;
    search_step_ = 0;
    sight_seen_t_ = 0;
    const double bearing = std::atan2(my - pose_.y, mx - pose_.x);
    note("explore: home: at the staging pose, %.2f m from the marker: search", std::hypot(mx - pose_.x, my - pose_.y));
    if (std::fabs(wrap(bearing - pose_.heading)) * 180.0 / kPi > 8.0) return begin_turn(now, bearing, After::kStation);
    return begin_station(now, false);
  }

  // Every counter a stop adds to (a camera or range stop, a stuck, a tilt, a push, a hit, a leg the map changed under, one that made no progress).
  std::uint64_t stop_sum() const {
    return stats_.range_stops + stats_.stucks + stats_.tilt_stops + stats_.stall_stops + stats_.hit_legs + stats_.map_abandons + stats_.no_progress +
           stats_.camera_blind_legs;
  }

  // The retrace gives up for the planner from here on (this run): said in the log, and in the end text.
  void retrace_give_up(const char* why) {
    rt_state_ = RtState::kOff;
    rt_leg_open_ = false;
    rt_fell_back_ = true;
    rt_fb_x_ = pose_.x;
    rt_fb_y_ = pose_.y;
    ++stats_.home_retrace_fallbacks;
    char b[260];
    std::snprintf(b, sizeof b, "explore: home: the driven path is no way home from here (%s): the planner over the map takes over from (%.2f, %.2f)", why, pose_.x, pose_.y);
    sink_->log(b);
  }

  // The staging pose and the way to it over the driven path (retrace.hpp): planned once (and again after a frame change or a rejoin), then a leg a call
  // to the next waypoint. kLeg: a leg begun; kArrived: at the staging pose; kNoWay: not possible (the log says why), the ring takes over.
  Step retrace_step(std::int64_t now, const TileGrid& grid) {
    const double mx = marker_x(), my = marker_y();
    // What became of the last leg: stopped short of its end by something, twice at one place, and the planner takes over from there.
    if (rt_leg_open_) {
      rt_leg_open_ = false;
      // (a leg that ended where it began counts as stopped whatever the counters say: the silent ends of a leg are blocks too)
      if ((stop_sum() != rt_stops_ || std::hypot(pose_.x - rt_leg_sx_, pose_.y - rt_leg_sy_) < 0.05) && std::hypot(pose_.x - rt_leg_x_, pose_.y - rt_leg_y_) > 0.15) {
        ++rt_blocks_total_;
        if (rt_blocks_ > 0 && std::hypot(pose_.x - rt_block_x_, pose_.y - rt_block_y_) <= 0.30) ++rt_blocks_;
        else rt_blocks_ = 1;
        rt_block_x_ = pose_.x;
        rt_block_y_ = pose_.y;
        note("explore: home: the retrace leg was stopped short, %.0f at this place (%.0f in all)", static_cast<double>(rt_blocks_), static_cast<double>(rt_blocks_total_));
        if (rt_blocks_ >= cfg_.home_retrace_blocks || rt_blocks_total_ >= 2 * cfg_.home_retrace_blocks) {
          retrace_give_up("blocked");
          return Step::kNoWay;
        }
      } else if (rt_blocks_ > 0 && std::hypot(pose_.x - rt_block_x_, pose_.y - rt_block_y_) > 0.30) {
        rt_blocks_ = 0;  // the rover is past the place it was stopped at
      }
    }
    if (rt_state_ == RtState::kNone) {
      if (rt_replans_ > 3) {
        retrace_give_up("it was planned again too often");
        return Step::kNoWay;
      }
      ++rt_replans_;
      RetraceParams rp;
      rp.corridor_m = cfg_.home_retrace_corridor_m;
      rp.join_m = cfg_.home_retrace_join_m;
      rp.leg_max_m = cfg_.leg_max_m;
      rp.stage_m = cfg_.home_stage_m;
      rp.stage_min_m = cfg_.home_retrace_min_m;
      rp.stage_max_m = cfg_.home_retrace_max_m;
      const auto sees = [&](double x, double y) { return stage_sees_marker(grid, x, y, mx, my); };
      retrace_->load(*trail_);
      const RetraceStatus st = retrace_->plan(pose_.x, pose_.y, mx, my, rp, sees, nullptr, nullptr, 0);
      ++stats_.home_retrace_plans;
      if (st != RetraceStatus::kOk) {
        rt_state_ = RtState::kOff;
        stats_.home_stage_on_path = false;
        if (st == RetraceStatus::kNoStage)
          note("explore: home: no point of the driven path in range: a ring place");
        else if (st == RetraceStatus::kNotOnPath)
          note("explore: home: the rover is %.2f m from the driven path (it is not on it): a ring place", retrace_->start_gap_m());
        else if (st == RetraceStatus::kNoTrail)
          note("explore: home: there is no driven path to follow: a ring place");
        else
          note("explore: home: the driven path is too long to plan: a ring place");
        return Step::kNoWay;
      }
      rt_state_ = RtState::kActive;
      rt_i_ = 0;
      stats_.home_stage_on_path = true;
      stats_.home_retrace_path_m = retrace_->path_m();
      stage_x_ = retrace_->stage_x();
      stage_y_ = retrace_->stage_y();
      stage_valid_ = true;
      stage_last_i_ = -1;
      stats_.home_stage_bearing_deg = wrap(std::atan2(my - stage_y_, mx - stage_x_) - marker_dir()) * 180.0 / kPi;
      note("explore: home: staging pose on the driven path, %.2f m from the marker, %.1f m of path to it in %.0f legs", retrace_->stage_dist_m(), retrace_->path_m(),
           static_cast<double>(retrace_->waypoints()));
    }
    goal_x_ = stage_x_;
    goal_y_ = stage_y_;
    if (std::hypot(pose_.x - stage_x_, pose_.y - stage_y_) <= cfg_.home_stage_tol_m) return Step::kArrived;
    const std::size_t nw = retrace_->waypoints();
    while (rt_i_ + 1 < nw && std::hypot(pose_.x - retrace_->wx(rt_i_), pose_.y - retrace_->wy(rt_i_)) <= 0.12) ++rt_i_;
    // Off the path (a leg ended away from it): joined again from the nearest point, or the planner.
    if (retrace_->gap_to_path(pose_.x, pose_.y) > cfg_.home_retrace_join_m) {
      note("explore: home: the rover is off the driven path: joining it again");
      rt_state_ = RtState::kNone;
      return retrace_step(now, grid);
    }
    const double tx = retrace_->wx(rt_i_), ty = retrace_->wy(rt_i_);
    Leg leg;
    leg.length = std::hypot(tx - pose_.x, ty - pose_.y);
    if (leg.length < 0.08) {  // a waypoint under the rover's nose: the next one (the index only rises, so this ends)
      if (rt_i_ + 1 < nw) {
        ++rt_i_;
        return retrace_step(now, grid);
      }
      return std::hypot(pose_.x - stage_x_, pose_.y - stage_y_) <= 0.25 ? Step::kArrived : Step::kNoWay;
    }
    leg.heading = std::atan2(ty - pose_.y, tx - pose_.x);
    leg.x = tx;
    leg.y = ty;
    leg.last = false;
    {  // the map's own check of the leg (the one the drive abandons it by): a leg it would refuse is not begun, and the planner takes over
      double bx = 0, by = 0;
      if (cfg_.leg_one_predicate && leg_refused(grid, pose_.x, pose_.y, leg.heading, leg.length, false, 1.0, &bx, &by)) {
        ++stats_.leg_refused;
        char why[120];
        std::snprintf(why, sizeof why, "the map refuses the leg of %.2f m at (%.2f, %.2f)", leg.length, bx, by);
        mark_refused(bx, by);
        retrace_give_up(why);
        return Step::kNoWay;
      }
    }
    // Inside the driven corridor (a little more than the path's own: the pose is not the trail's to the centimetre): floor the rover has driven over.
    const bool in_corridor = retrace_->in_corridor(pose_.x, pose_.y, tx, ty, cfg_.home_retrace_corridor_m + 0.05);
    final_leg_ = false;
    retrace_leg_ = in_corridor;
    leg_ = leg;
    leg_sx_ = pose_.x;
    leg_sy_ = pose_.y;
    have_target_ = false;
    look_station_ = false;
    rt_leg_open_ = true;
    rt_leg_x_ = tx;
    rt_leg_y_ = ty;
    rt_leg_sx_ = pose_.x;
    rt_leg_sy_ = pose_.y;
    rt_stops_ = stop_sum();
    ++stats_.legs;
    ++stats_.goto_legs;
    ++stats_.home_approach_legs;
    ++stats_.home_retrace_legs;
    char lb[200];
    std::snprintf(lb, sizeof lb, "explore: home: retrace leg %.2f m to heading %.0f deg along the driven path (%s)", leg.length, leg.heading * 180.0 / kPi,
                  in_corridor ? "inside its corridor: floor driven over" : "not inside its corridor: ordinary rules");
    sink_->log(lb);
    begin_turn(now, leg.heading, After::kDrive);
    return Step::kLeg;
  }

  // APPROACH: to a staging pose `home_stage_m` from the triangle (see the ring below), from which the triangle is in the camera's view; the last pivot
  // and the final leg work from whichever side that is.
  void home_approach(std::int64_t now, const TileGrid& grid) {
    const double mx = marker_x(), my = marker_y(), dir = marker_dir();
    // Standing on the marker (the pose within home_already_m of the origin, no sighting of it elsewhere; it cannot be seen from there, the camera is blind
    // nearer than see_near_m): home. 2026-12-12: a Go home sent so drove 0.8 m out to a staging pose and back. At most it turns to the parked heading.
    if (!near_looked_ && stats_.home_approach_legs == 0 && !have_sight_ && cfg_.home_already_m > 0 &&
        std::hypot(pose_.x - cfg_.home_x, pose_.y - cfg_.home_y) <= cfg_.home_already_m) {
      already_home_ = true;
      home_not_seen_ = true;
      note("explore: home: already home: the pose is %.2f m from the map's origin, the marker under the body", std::hypot(pose_.x - cfg_.home_x, pose_.y - cfg_.home_y));
      return finish_park(now);
    }
    if (!near_looked_ && std::hypot(pose_.x - mx, pose_.y - my) <= cfg_.home_near_m) {
      // Within a couple of metres of where the marker should be: stand and look HERE, all round (the head's sweep, then the body in steps), before
      // any leg is driven: the pose may have drifted by a metre, so the triangle may be anywhere about, and the camera sees the floor only where it
      // looks (a leg driven blind of the marker would only carry the rover from one unseen place to another). A marker seen from here is gone for
      // directly (final); one not seen leaves either "on it" (nearer than the camera sees) or "elsewhere" (the staging pose, below).
      near_looked_ = true;
      near_search_ = true;
      ++stats_.home_near_looks;
      set_hp(now, HomePhase::kSearch);
      search_t0_ = now;
      search_step_ = 0;
      sight_seen_t_ = 0;
      note("explore: home: within %.1f m of the marker's place: standing to look all round", cfg_.home_near_m);
      return begin_station(now, false);
    }
    // The way home is the path the rover drove (retrace.hpp): a staging pose on it, and the approach along it. Not possible, or blocked: the ring below.
    if (cfg_.home_retrace && retrace_ != nullptr && trail_ != nullptr && rt_state_ != RtState::kOff) {
      const Step s = retrace_step(now, grid);
      if (s == Step::kLeg) return;
      if (s == Step::kArrived) return arrive_at_stage(now, mx, my);
    }
    // The staging pose is chosen from the MAP, every bearing round the marker equal (24 of them, 15 deg apart): a place on the ring `home_stage_m` from
    // the marker with a free line of sight to it (no occupied cell between), that the planner can reach through known free floor; the nearest to the rover
    // by the straight line wins (the shortest drive), and the one chosen before is kept while it stays good (no dithering between two equals). The bearing
    // is reported as the angle round from the side opposite the point (0: dead ahead of the point, 180: in front of it, looking back at it).
    constexpr int kRing = 24;
    // A staging pose whose legs keep being stopped by something the rover sees (a range stop each time, the same pose chosen again) is given up for this
    // run, and the next one on the ring is tried: the twin's batch of 2026-12-10 ended "no leg could be driven" after six stops at one wall.
    if (stats_.range_stops != stage_stops_seen_) {
      stage_stops_seen_ = stats_.range_stops;
      if (stage_last_i_ >= 0 && ++stage_fail_ >= 2) {
        stage_bad_ |= 1u << stage_last_i_;
        stage_fail_ = 0;
        note("explore: home: the legs to the staging pose %.0f deg round are stopped again and again: trying another", static_cast<double>(stage_last_i_) * 360.0 / kRing);
        ++stats_.home_stage_fallbacks;
      }
    }
    // The ring's places in the order to try: the kept one, then by straight distance from the rover.
    int order[kRing];
    double cxs[kRing], cys[kRing];
    int n_ord = 0;
    for (int i = 0; i < kRing; ++i) {
      if ((stage_bad_ >> i) & 1u) continue;
      const double a = dir + i * 2.0 * kPi / kRing;
      cxs[i] = mx - cfg_.home_stage_m * std::cos(a);
      cys[i] = my - cfg_.home_stage_m * std::sin(a);
      if (!stage_sees_marker(grid, cxs[i], cys[i], mx, my)) continue;
      order[n_ord++] = i;
    }
    const auto dist_to = [&](int i) { return i == stage_last_i_ ? -1.0 : std::hypot(cxs[i] - pose_.x, cys[i] - pose_.y); };
    for (int a = 1; a < n_ord; ++a) {  // (insertion sort: 24 at most)
      const int v = order[a];
      int b = a - 1;
      while (b >= 0 && dist_to(order[b]) > dist_to(v)) {
        order[b + 1] = order[b];
        --b;
      }
      order[b + 1] = v;
    }
    for (int k = 0; k < n_ord; ++k) {
      const int i = order[k];
      const double cx = cxs[i], cy = cys[i];
      double ex = 0, ey = 0;
      if (!plan_place(grid, cx, cy, cfg_.home_stage_tol_m, &ex, &ey)) continue;
      if (std::hypot(ex - cx, ey - cy) > cfg_.home_stage_tol_m + 0.03) continue;
      if (i != stage_last_i_) {
        stage_fail_ = 0;
        int d0 = i * 360 / kRing;
        if (d0 > 180) d0 -= 360;
        note("explore: home: staging pose chosen: bearing %.0f deg round the marker (from the side opposite its point), %.2f m from it", d0, cfg_.home_stage_m);
      }
      stage_last_i_ = i;
      int deg = i * 360 / kRing;
      if (deg > 180) deg -= 360;
      stats_.home_stage_bearing_deg = deg;
      stage_x_ = cx;
      stage_y_ = cy;
      stage_valid_ = true;
      goal_x_ = cx;
      goal_y_ = cy;
      const Step s = act_on_plan(now, cx, cy, ex, ey, cfg_.home_stage_tol_m);
      if (s == Step::kLeg) return;
      if (s == Step::kStuck) return abandon_leg(now);
      if (s == Step::kNoWay) continue;  // (the map refuses every leg there and the planner has no way round: the next place on the ring)
      return arrive_at_stage(now, mx, my);  // arrived
    }
    // No staging pose can be reached. Standing within a short way of the origin (the pose's own error, and the camera's blind strip) after a look all round
    // that saw nothing, the rover is as near home as it can tell: it parks by the estimate and says so. Farther off, there is no known way.
    const double dh = std::hypot(cfg_.home_x - pose_.x, cfg_.home_y - pose_.y);
    if (near_looked_ && dh <= cfg_.camera.see_near_m + 0.30) {
      ++stats_.home_not_seen;
      home_not_seen_ = true;
      set_hp(now, HomePhase::kBlindPark);
      note("explore: home: no staging pose can be reached and the origin is %.2f m away by the pose: parking by the pose estimate", dh);
      return;
    }
    ++stats_.goto_no_way;
    finish_no_way(now);
  }

  // "no known way home", and when the driven path was tried first and given up, where.
  void finish_no_way(std::int64_t now) {
    char b[300];
    if (refused_text_[0] != '\0') std::snprintf(b, sizeof b, "no way to the marker on the map from here: %s", refused_text_);
    else if (rt_fell_back_) std::snprintf(b, sizeof b, "no known way home (the driven path was blocked at (%.1f, %.1f), the planner found none)", rt_fb_x_, rt_fb_y_);
    else std::snprintf(b, sizeof b, "no known way home");
    begin_finish(now, b);
  }

  // SEARCH: standing, the head has swept; the triangle's finds agree (a sighting) or the body pivots a step and the head sweeps again; bounded.
  void home_search(std::int64_t now) {
    if (sight_ok(now)) {
      if (sight_seen_t_ == 0) sight_seen_t_ = now;
      if (since(now, sight_seen_t_) < cfg_.home_stand_s) return;  // stand a moment: a home fix needs the rover still 0.5 s, and moves the pose
      stats_.home_seen = true;
      near_search_ = false;
      set_hp(now, HomePhase::kFinal);
      note("explore: home: the marker is seen %.2f m away (%.0f finds, spread %.0f cm)", std::hypot(sight_.x - pose_.x, sight_.y - pose_.y),
           static_cast<double>(sight_.n), sight_.spread_m * 100.0);
      return home_final(now);
    }
    sight_seen_t_ = 0;
    if (since(now, search_t0_) > cfg_.home_search_s || search_step_ >= cfg_.home_search_pivots) {
      if (near_search_) {  // all round from here, nothing: on it (the camera is blind nearer than see_near_m) or somewhere the staging pose will look from
        near_search_ = false;
        const double d = std::hypot(cfg_.home_x - pose_.x, cfg_.home_y - pose_.y);
        // Nothing all round: the triangle is nearer than the camera sees (the pose says it may be: the estimate's sd is a third of a metre after a few
        // minutes) or farther than it reads. Either way the place to look from is the staging pose, a metre from where the pose puts it, with the whole
        // triangle in the picture: a park by the estimate alone is the last resort (no staging pose is reachable, home_approach).
        set_hp(now, HomePhase::kApproach);
        note("explore: home: nothing seen from here, %.2f m from the origin by the pose: on to the staging pose", d);
        return;
      }
      ++stats_.home_not_seen;
      home_not_seen_ = true;
      set_hp(now, HomePhase::kBlindPark);
      note("explore: home: the marker was not seen in %.0f steps: parking at the map's origin by the pose estimate", static_cast<double>(search_step_));
      return;
    }
    ++search_step_;
    ++stats_.home_search_pivots;
    ++stats_.home_search_steps;
    note("explore: home: search, pivot step %.0f of %.0f", static_cast<double>(search_step_), static_cast<double>(cfg_.home_search_pivots));
    begin_turn(now, pose_.heading + cfg_.home_search_step_deg * kPi / 180.0, After::kStation);
  }

  // FINAL: one straight leg from here to the triangle's centroid (the leg's last 0.6 m on odometry alone), then the park.
  void home_final(std::int64_t now) {
    if (!sight_ok(now)) {  // the frame moved or the finds are old: look again, standing (the next agreeing finds come in a second; a pivot here would
      // turn away from the marker and use up a search step: 2 of 12 camera-only twin runs came to "not seen" this way after a fix at the leg's start)
      set_hp(now, HomePhase::kSearch);
      sight_seen_t_ = 0;
      search_t0_ = now;
      return begin_station(now, false);
    }
    const double mx = sight_.x, my = sight_.y;
    const double d = std::hypot(mx - pose_.x, my - pose_.y);
    if (d > 1.7) {  // not near enough for a straight leg to be the right thing: the staging pose is planned again
      set_hp(now, HomePhase::kApproach);
      return;
    }
    if (d <= 0.04) {
      park_check_ = false;  // no leg: the pose is on the finds' place
      return finish_park(now);
    }
    if (d > cfg_.home_final_max_m && !final_demoted_ && stats_.home_final_legs == 0) {
      final_demoted_ = true;
      note("explore: home: the marker is %.2f m away: first to the staging pose, so that the last leg is short", d);
      set_hp(now, HomePhase::kApproach);
      return;
    }
    if (final_tries_ >= cfg_.home_final_tries) {
      return begin_finish(now, "no way onto the home marker: the last leg to it could not be driven");
    }
    if (final_tries_ > 0 && stats_.range_stops > final_stops_) {  // the last try was stopped by something it saw: a second try would only creep nearer to it
      return begin_finish(now, "no way onto the home marker: something is in the way (a camera stop on the last leg)");
    }
    final_stops_ = stats_.range_stops;
    ++final_tries_;
    ++stats_.home_final_legs;
    Leg leg;
    leg.heading = std::atan2(my - pose_.y, mx - pose_.x);
    // The distance to go is the camera's (the marker is where its finds put it); the pose reads the rover's travel at home_scale_ of the truth, so the leg is
    // that much shorter by the pose (1 until two fixes have measured it).
    const double sc = stats_.home_scale;
    final_scale_ = sc;
    good_scale_ = sc;
    servo_r0_ = d;
    servo_a0_ = 0;
    stall_a_ = 0;
    stall_r_ = d;
    stall_hist_[0] = {0.0, d};
    stall_hist_n_ = 1;
    scale_hist_[0] = {0.0, sc};
    scale_hist_n_ = 1;
    servo_len_ = 0;
    servo_slide_ = false;
    stalls0_ = stats_.home_leg_stalls;
    park_check_ = true;
    final_sx_ = pose_.x;
    final_sy_ = pose_.y;
    final_mx_ = mx;
    final_my_ = my;
    have_follow_ = false;
    follow_noted_ = false;
    servo_r_ = d;
    leg.length = d / sc;
    leg.x = pose_.x + std::cos(leg.heading) * leg.length;
    leg.y = pose_.y + std::sin(leg.heading) * leg.length;
    leg.last = false;
    leg_ = leg;
    leg_sx_ = pose_.x;
    leg_sy_ = pose_.y;
    have_target_ = false;
    look_station_ = false;
    final_leg_ = true;
    retrace_leg_ = false;
    rt_leg_open_ = false;
    final_blind_m_ = std::min(d, cfg_.home_blind_m);
    ++stats_.legs;
    note("explore: home: final leg %.2f m to the marker (by the pose %.2f m, scale x%.2f)", d, leg.length, sc);
    begin_turn(now, leg.heading, After::kDrive);
  }

  // Not seen: to the map's origin over known floor, then park there.
  void home_blind_park(std::int64_t now, const TileGrid& grid) {
    goal_x_ = cfg_.home_x;
    goal_y_ = cfg_.home_y;
    // Within a quarter of a metre of the origin by the estimate, whose own sd is that or more by now, the legs left are shorter than the estimate is good
    // for (and next to a wall they are the ones the close approach refuses): parked.
    if (std::hypot(cfg_.home_x - pose_.x, cfg_.home_y - pose_.y) <= 0.25) return finish_park(now);
    const Step s = step_to(now, grid, cfg_.home_x, cfg_.home_y, cfg_.goto_near_m, cfg_.goto_tol_m);
    if (s == Step::kNoWay) return finish_no_way(now);
    if (s == Step::kStuck) return abandon_leg(now);
    if (s == Step::kArrived) finish_park(now);
  }

  void goto_leg_done(std::int64_t now) {
    if (final_leg_) {
      final_leg_ = false;
      return finish_park(now);
    }
    if (glimpse_leg_) {  // nearer to a glimpse: a stare, not the quick station of a leg that went to a place
      glimpse_leg_ = false;
      return begin_station(now, false);
    }
    begin_quick_station(now);
  }

  // On the marker (by the odometry over its last metres) or at the origin: the point's direction, when it was read, else the map's +x.
  void finish_park(std::int64_t now) {
    set_cmd(0, 0, 0);
    // Not seen, or seen with the point not read: the triangle lies along the map's x axis by the owner's setting of it, so the map's heading is home's.
    const bool point_read = !home_not_seen_ && have_sight_ && sight_.point_known;
    const bool want = home_not_seen_ || have_sight_;
    const double target = point_read ? sight_.point_dir : cfg_.home_heading;
    note("explore: home: park: heading %.0f deg, to turn to %.0f deg (1: the point as read, 0: the map's +x: %.0f)", pose_.heading * 180.0 / kPi, target * 180.0 / kPi,
         point_read ? 1.0 : 0.0);
    if (point_read && sight_folded_) note("explore: home: park: the point was read a third of a turn off the map's heading: the nearest third is taken");
    // (a pivot cut short, by a lost view of the floor and its sweep, leaves the heading off: up to three tries)
    if (want && park_tries_ < 3 && std::fabs(wrap(target - pose_.heading)) * 180.0 / kPi > cfg_.home_heading_tol_deg) {
      ++park_tries_;
      ++stats_.home_park_pivots;
      return begin_turn(now, target, After::kPark);
    }
    parked(now);
  }

  // At a park after a final leg: the pose's distance from where the leg would have ended on the marker (ExploreConfig::home_park_off_m); 0 without a leg.
  double park_off() const {
    if (!park_check_ || final_scale_ <= 0) return 0;
    const double ex = final_sx_ + (final_mx_ - final_sx_) / final_scale_, ey = final_sy_ + (final_my_ - final_sy_) / final_scale_;
    return std::hypot(pose_.x - ex, pose_.y - ey);
  }

  // The range the finds showed closing on the final leg since its drive began, or since its last stall (ExploreConfig::home_park_closed_m).
  double range_closed() const { return servo_r0_ - servo_r_; }

  // The run's end: arrived (go to a pose), or parked (going home), with the park's error estimate.
  void parked(std::int64_t now) {
    char text[220];
    if (!home_) {
      arrived_ = true;
      std::snprintf(text, sizeof text, "arrived at (%.2f, %.2f), %.0f cm from it", goal_x_, goal_y_, 100.0 * std::hypot(pose_.x - goal_x_, pose_.y - goal_y_));
      return begin_finish(now, text);
    }
    double err;
    if (already_home_) {
      err = std::max(pose_.sd_m, 0.02);
      std::snprintf(text, sizeof text, "home: already home: %.2f m from the map's origin by the pose, the marker under the body (sd %.2f m)",
                    std::hypot(pose_.x - cfg_.home_x, pose_.y - cfg_.home_y), err);
    } else if (home_not_seen_) {
      err = std::max(pose_.sd_m, 0.02);
      std::snprintf(text, sizeof text, "home: the marker was not seen: parked at the map's origin by the pose estimate (sd %.2f m)", err);
    } else {
      const double sg = std::hypot(sight_.sigma_m, sight_.spread_m);
      err = std::hypot(sg, 0.02 + cfg_.home_odo_err * final_blind_m_);
      // Where the pose would be had the final leg ended on the marker: its start plus the finds' vector to the marker over the leg's scale (the pose reads
      // the travel 1 / scale of the truth). A pose far from there went on while the body did not, or the leg's end came from a wrong scale: not "on the marker".
      const double off = park_off();
      stats_.home_park_off_m = off;
      if (cfg_.home_park_off_m > 0 && off > cfg_.home_park_off_m) {
        err = std::hypot(err, off);
        std::snprintf(text, sizeof text,
                      "home: parked, but the pose is %.2f m from where it would be on the marker (leg scale x%.2f, %.0f stalls on the final leg): NOT known to be on it, "
                      "error %.2f m",
                      off, final_scale_, static_cast<double>(stats_.home_leg_stalls - stalls0_), err);
      } else if (cfg_.home_park_closed_m > 0 && cfg_.home_servo && park_check_ && range_closed() < cfg_.home_park_closed_m) {
        err = std::hypot(err, servo_r_);
        std::snprintf(text, sizeof text,
                      "home: parked, but the marker's range was not seen to close on the final leg (%.2f m, last %.2f m, %.0f stalls): NOT known to be on it, "
                      "error %.2f m",
                      range_closed(), servo_r_, static_cast<double>(stats_.home_leg_stalls - stalls0_), err);
      } else {
        std::snprintf(text, sizeof text, "home: parked on the marker, error %.2f m (finds %.0f, spread %.0f cm)", err, static_cast<double>(sight_.n),
                      sight_.spread_m * 100.0);
      }
    }
    if (home_ && rt_fell_back_) {
      const std::size_t used = std::strlen(text);
      std::snprintf(text + used, sizeof text - used, "; the driven path was blocked at (%.1f, %.1f), the planner took over", rt_fb_x_, rt_fb_y_);
    }
    stats_.home_park_err_m = err;
    ++stats_.home_parked;
    set_hp(now, HomePhase::kParked);
    char b[400];
    if (explore_reason_[0] != '\0') std::snprintf(b, sizeof b, "%s; %s", explore_reason_, text);
    else std::snprintf(b, sizeof b, "%s", text);
    begin_finish(now, b);
  }

  // A camera foot that is the home marker's tape: its place (from the lens, along the bearing the frame gave) is within home_foot_exempt_m of
  // the triangle's place.
  // A foot on the picture's bottom row (at or inside the blind strip) has no place, only a bound: it can be the tape when the triangle's near edge
  // could be that close (the lens within the blind strip plus the triangle's reach and the sighting's error of the centroid); an obstacle that is
  // nearer than that to the lens, with the triangle farther, is a foot (a final leg from the staging pose cannot tell the two apart: docs/2026-12-10-go-home.md).
  // A go-home run within home_nofloor_near_m of the map's origin by the pose: the tape is in the picture whatever the leg is.
  bool near_marker() const {
    return home_ && cfg_.home_nofloor_near_m > 0 && std::hypot(cfg_.home_x - pose_.x, cfg_.home_y - pose_.y) < cfg_.home_nofloor_near_m;
  }
  bool foot_is_marker(const CameraRangeIn& in) {
    if (foot_is_marker_at(in, marker_x(), marker_y())) return true;
    if (!final_leg_ || !have_follow_ || !foot_is_marker_at(in, follow_x_, follow_y_)) return false;
    if (!follow_noted_) {
      follow_noted_ = true;
      note("explore: home: final leg: the tape's foot is %.2f m from the marker's place at the leg's start by the pose, and at the latest find's: not an obstacle",
           std::hypot(follow_x_ - marker_x(), follow_y_ - marker_y()));
    }
    return true;
  }
  bool foot_is_marker_at(const CameraRangeIn& in, double mx, double my) const {
    if (cfg_.home_foot_exempt_m <= 0) return false;
    const double lx = pose_.x + std::cos(pose_.heading) * cfg_.camera.lens_ahead_m, ly = pose_.y + std::sin(pose_.heading) * cfg_.camera.lens_ahead_m;
    if (in.at_bottom) return std::hypot(mx - lx, my - ly) <= cfg_.camera.see_near_m + cfg_.home_foot_exempt_m - 0.03;
    const double h = pose_.heading + in.foot_bearing_rad;
    const double fx = lx + std::cos(h) * in.range_m, fy = ly + std::sin(h) * in.range_m;
    return std::hypot(fx - mx, fy - my) <= cfg_.home_foot_exempt_m;
  }

  // ---- where next, and who says (ExploreConfig::director, explore_director.hpp) ----
  enum class ChoiceState : std::uint8_t { kNone, kValid, kInvalid, kEnd };
  struct FrontRec {  // a frontier as the run has seen it: where, its id, and what has become of the legs driven at it
    float x = 0, y = 0;
    std::uint32_t id = 0, tries = 0, stops = 0;
    std::uint64_t last_seen = 0;  // the decision that last saw it
  };
  struct Cand {  // a frontier of this decision's plan
    int k = 0;                 // the planner's index of it
    int rec = 0;               // its place in fr_
    std::uint32_t id = 0;
    bool reach = false, offered = false;
    double path_m = 0, cost_m = 0, gain = 0, size_m = 0, x = 0, y = 0;
  };
  static constexpr std::size_t kMaxFront = 256, kMaxCands = 32;

  // The frontiers of the plan just made, each with its id: a frontier near one seen at an earlier decision (match_r_m) keeps that one's
  // id; a new one gets the next, and an id is never used twice. Gains are looked at only when something ranks or offers by them.
  void build_cands(const TileGrid& grid) {
    n_cands_ = 0;
    own_ = -1;
    bool claimed[kMaxFront] = {};
    const int nf = std::min(planner_->frontiers(), static_cast<int>(kMaxCands));
    const double cell = grid.cell_m();
    const bool want_gain = cfg_.rank_gain || cfg_.director == kDirectorExternal;
    const double half = cfg_.gain_half_deg * kPi / 180.0;
    for (int k = 0; k < nf; ++k) {
      GridPlanner::Candidate pc;
      if (!planner_->candidate(k, &pc)) continue;
      int rec = -1;
      double bd = cfg_.match_r_m;
      for (std::size_t r = 0; r < n_fr_; ++r) {
        if (claimed[r]) continue;
        const double d = std::hypot(static_cast<double>(fr_[r].x) - pc.x_m, static_cast<double>(fr_[r].y) - pc.y_m);
        if (d <= bd) {
          bd = d;
          rec = static_cast<int>(r);
        }
      }
      if (rec < 0) {  // new: a free place in the table, or the one unseen longest (its id goes with it; ids are not reused)
        if (n_fr_ < kMaxFront) {
          rec = static_cast<int>(n_fr_++);
        } else {
          std::uint64_t oldest = ~std::uint64_t{0};
          for (std::size_t r = 0; r < n_fr_; ++r)
            if (!claimed[r] && static_cast<int>(r) != cur_rec_ && fr_[r].last_seen < oldest) {
              oldest = fr_[r].last_seen;
              rec = static_cast<int>(r);
            }
          if (rec < 0) continue;
        }
        fr_[rec] = FrontRec();
        fr_[rec].id = next_fid_++;
      }
      claimed[rec] = true;
      fr_[rec].x = static_cast<float>(pc.x_m);
      fr_[rec].y = static_cast<float>(pc.y_m);
      fr_[rec].last_seen = decision_n_;
      Cand& c = cands_[n_cands_++];
      c = Cand();
      c.k = k;
      c.rec = rec;
      c.id = fr_[rec].id;
      c.reach = pc.reachable;
      c.path_m = pc.path_m;
      c.cost_m = pc.cost * cell;
      c.size_m = pc.cells * cell;
      c.x = pc.x_m;
      c.y = pc.y_m;
      if (want_gain && c.reach) {
        ViewGain g;
        if (view_->estimate(grid, static_cast<float>(pc.stand_x), static_cast<float>(pc.stand_y), static_cast<float>(pc.look_heading),
                            static_cast<float>(half), static_cast<float>(cfg_.gain_range_m), &g))
          c.gain = g.unknown_m2;
      }
    }
    // The own rule's pick: the planner's (the nearest), or the best cost less the weighted gain.
    double best = 0;
    for (int i = 0; i < n_cands_; ++i) {
      if (!cands_[i].reach) continue;
      if (!cfg_.rank_gain) {
        if (cands_[i].k == planner_->goal_index()) own_ = i;
        continue;
      }
      const double score = cands_[i].cost_m - cfg_.rank_gain_weight * cands_[i].gain;
      if (own_ < 0 || score < best) {
        best = score;
        own_ = i;
      }
    }
    if (own_ < 0)
      for (int i = 0; i < n_cands_ && own_ < 0; ++i)
        if (cands_[i].reach) own_ = i;
  }

  // The candidates an offer carries: at most offer_max of them, the nearest by way (two thirds), then the largest edges of the rest, the own
  // pick always among them; the ones with no way to them only for the record, if there is room. In id order, as the director's brief does.
  void build_offer() {
    const int cap = std::max(1, std::min(cfg_.offer_max, static_cast<int>(kMaxOfferCandidates)));
    for (int i = 0; i < n_cands_; ++i) cands_[i].offered = false;
    int taken = 0;
    const auto pick = [&](int i) {
      if (!cands_[i].offered && taken < cap) {
        cands_[i].offered = true;
        ++taken;
      }
    };
    if (own_ >= 0) pick(own_);  // (an offer for information may have none: no frontier it can reach)
    for (int round = 0; round < 3; ++round) {  // 0: the nearest by way (two thirds of the room), 1: the largest, 2: those with no way
      const int limit = round == 0 ? std::max(1, cap - cap / 3) : cap;
      while (taken < limit) {
        int best = -1;
        for (int i = 0; i < n_cands_; ++i) {
          if (cands_[i].offered || cands_[i].reach != (round < 2)) continue;
          const bool better = best < 0 || (round == 0 ? cands_[i].path_m < cands_[best].path_m : cands_[i].size_m > cands_[best].size_m);
          if (better) best = i;
        }
        if (best < 0) break;
        pick(best);
      }
    }
    offer_ = ExploreOffer();
    offer_.decision_id = offer_n_;  // (rising from 1 over the offers; a decision not asked has no number)
    offer_.wait_s = static_cast<float>(wait_cur_s_);
    offer_.x_m = static_cast<float>(pose_.x);
    offer_.y_m = static_cast<float>(pose_.y);
    offer_.yaw_rad = static_cast<float>(pose_.heading);
    offer_.explore_time_s = static_cast<float>(offer_t_run_);
    offer_.path_m = static_cast<float>(stats_.path_m);
    for (int i = 0; i < n_cands_ && offer_.n < kMaxOfferCandidates; ++i) {
      if (!cands_[i].offered) continue;
      OfferCandidate& o = offer_.c[offer_.n++];
      o.id = cands_[i].id;
      o.x_m = static_cast<float>(cands_[i].x);
      o.y_m = static_cast<float>(cands_[i].y);
      o.size_m = static_cast<float>(cands_[i].size_m);
      o.path_m = cands_[i].reach ? static_cast<float>(cands_[i].path_m) : 0.0f;
      o.reachable = cands_[i].reach;
      o.tries = fr_[cands_[i].rec].tries;
      o.stops = fr_[cands_[i].rec].stops;
      o.own_choice = i == own_;
      o.unknown_m2 = static_cast<float>(cands_[i].gain);
    }
  }

  // A run with the rover's own rule publishes the same offer, for information (robo-control#124: the console draws the frontiers with their
  // numbers): wait_s 0, for_information set, nothing stands and no choice is wanted; decision_id counts every decision of the run, from 1.
  // The own pick is marked (it is the one taken); with no gain estimate unknown_m2 is 0. Never in an external run (its decisions have ids of
  // their own, the asked ones).
  void offer_for_information(std::int64_t now) {
    wait_cur_s_ = 0;
    offer_t_run_ = elapsed_s(now);
    build_offer();
    offer_.decision_id = decision_n_;
    offer_.for_information = true;
    sink_->offer(offer_);
  }

  // Makes the decision: the choice is among the frontiers this plan found. True when the plan goes on at once (the own rule's pick, or
  // the only one it can reach); false when an offer went out and the rover stands (kChoose).
  bool decide(std::int64_t now, const TileGrid& grid) {
    ++decision_n_;
    build_cands(grid);
    int n_reach = 0;
    for (int i = 0; i < n_cands_; ++i) n_reach += cands_[i].reach ? 1 : 0;
    pinned_ = cfg_.director == kDirectorExternal || cfg_.rank_gain;
    if (cfg_.director != kDirectorExternal) offer_for_information(now);
    if (own_ < 0) {  // (a plan with a goal has one; the rule goes on as it was)
      cur_rec_ = -1;
      return true;
    }
    if (cfg_.director != kDirectorExternal || n_reach < 2) {
      char why[kMaxChoiceReason + 1] = "";
      if (cfg_.director == kDirectorExternal)
        std::snprintf(why, sizeof why, "the only frontier it can reach: not asked");
      else if (cfg_.rank_gain)
        std::snprintf(why, sizeof why, "ranked by the unseen floor a look shows: about %.2f m2, a way of %.1f m", cands_[own_].gain, cands_[own_].path_m);
      take(own_, kChoiceOnboard, why, false, 0.0, nullptr);
      return true;
    }
    wait_cur_s_ = stats_.decisions_asked == 0 ? cfg_.director_first_wait_s : cfg_.director_wait_s;
    offer_t_run_ = elapsed_s(now);
    ++offer_n_;
    build_offer();
    choice_state_ = ChoiceState::kNone;
    choice_cand_ = -1;
    sink_->offer(offer_);
    phase_ = Phase::kChoose;
    t_phase_ = now;
    set_cmd(0, 0, 0);
    note("explore: decision %.0f: %.0f frontiers offered to the director: standing up to %.0f s for its choice",
         static_cast<double>(offer_n_), static_cast<double>(offer_.n), wait_cur_s_);
    return false;
  }

  // The rover stands, the offer out: the director's choice (on_choice), or the wait's end, makes the decision.
  void choose(std::int64_t now, const TileGrid& grid) {
    set_cmd(0, 0, 0);
    const double waited = since(now, t_phase_);
    char why[kMaxChoiceReason + 1];
    switch (choice_state_) {
      case ChoiceState::kEnd: {
        ChoiceRecord r;
        r.decision_id = offer_n_;
        r.source = kChoiceDirector;
        r.asked = true;
        r.n_offered = static_cast<std::uint32_t>(offer_.n);
        r.own_id = cands_[own_].id;
        r.waited_s = waited;
        r.took_s = choice_in_.took_s;
        copy_text(r.reason, kMaxChoiceReason, choice_in_.reason);
        copy_text(r.director, kMaxDirectorName, choice_in_.director);
        record(r);
        explored_ = true;  // END_DONE, as the contract says; the end text says the director ended it
        std::snprintf(why, sizeof why, "explored: the director ended the run: %.150s", choice_in_.reason);
        return begin_finish(now, why);
      }
      case ChoiceState::kValid:
        take(choice_cand_, kChoiceDirector, choice_in_.reason, true, waited, &choice_in_);
        break;
      case ChoiceState::kInvalid:
        std::snprintf(why, sizeof why, "the director named #%u, which was not offered and reachable", choice_in_.candidate_id);
        take(own_, kChoiceInvalid, why, true, waited, &choice_in_);
        break;
      case ChoiceState::kNone:
        if (waited < wait_cur_s_) return;
        std::snprintf(why, sizeof why, director_heard_ ? "no choice came within %.0f s" : "no director heard: no choice came within %.0f s", wait_cur_s_);
        take(own_, director_heard_ ? kChoiceLate : kChoiceNoneHeard, why, true, waited, nullptr);
        break;
    }
    // (the decision is recorded once: from here the phase is the plan's, which go() leaves for the leg, the look or the next plan)
    phase_ = Phase::kPlan;
    t_phase_ = now;
    choice_state_ = ChoiceState::kNone;
    if (!pose_fresh(now)) return;  // (the wait was long: plan again once there is a pose; the decision stands recorded)
    go(now, grid);
  }

  // The decision is taken: candidate i is the goal (the planner's, unless another is chosen), and it is recorded.
  void take(int i, std::uint32_t source, const char* reason, bool asked, double waited, const ChoiceIn* in) {
    if (cands_[i].k != planner_->goal_index() && !planner_->select(cands_[i].k)) {
      i = own_;  // (no way to it after all: the rule's own goal stands)
      source = kChoiceInvalid;
      reason = "the way to the chosen frontier could not be built";
    }
    cur_rec_ = cands_[i].rec;
    ChoiceRecord r;
    r.decision_id = asked ? offer_n_ : 0;
    r.candidate_id = cands_[i].id;
    r.source = source;
    r.asked = asked;
    for (int j = 0; j < n_cands_; ++j) {
      r.n_offered += asked ? (cands_[j].offered ? 1u : 0u) : 1u;
      r.n_reachable += cands_[j].reach ? 1u : 0u;
    }
    r.own_id = cands_[own_].id;
    r.waited_s = waited;
    copy_text(r.reason, kMaxChoiceReason, reason);
    if (in != nullptr) {
      r.took_s = in->took_s;
      copy_text(r.director, kMaxDirectorName, in->director);
    }
    record(r);
    if (cfg_.director == kDirectorExternal || cfg_.rank_gain) {
      char b[200];
      std::snprintf(b, sizeof b, "explore: decision %llu: %s chose #%u (the rule's own pick: #%u), stood %.1f s", static_cast<unsigned long long>(r.decision_id),
                    choice_source_name(source), r.candidate_id, r.own_id, waited);
      sink_->log(b);
    }
  }

  void record(const ChoiceRecord& r) {
    last_choice_ = r;
    ++stats_.decisions;
    if (r.asked) ++stats_.decisions_asked;
    if (r.source < 6) ++stats_.choice_by[r.source];
    if (r.source == kChoiceDirector && r.candidate_id != r.own_id) ++stats_.director_differed;
    stats_.wait_sum_s += r.waited_s;
    if (r.waited_s > stats_.wait_max_s) stats_.wait_max_s = r.waited_s;
    sink_->decided(last_choice_);
  }

  // A leg is driven at the frontier chosen; a stop short of it (STUCK, hit, blocked, the camera's or the sonar's range stop) counts once a leg.
  void count_try() {
    if (cur_rec_ < 0) return;
    ++fr_[cur_rec_].tries;
    leg_stop_counted_ = false;
  }
  void count_stop() {
    if (cur_rec_ < 0 || leg_stop_counted_) return;
    ++fr_[cur_rec_].stops;
    leg_stop_counted_ = true;
  }

  // ---- pivots ----
  enum class After : std::uint8_t { kDrive, kStation, kPark };

  void begin_turn(std::int64_t now, double heading, After after) {
    phase_ = Phase::kTurn;
    t_phase_ = now;
    turn_target_ = wrap(heading);
    still_turn_ = false;
    swept_.clear();  // (it was seen from the heading the rover now leaves: a plan with no station before it, after a frame change, asks nothing)
    still_dir_ = 0;
    after_ = after;
    turn_step_ = 0;
    turn_tries_ = 0;
    set_cmd(0, 0, 0);
  }

  void turn(std::int64_t now) {
    // The heading is carried forward at the turn rate from the pose's arrival to now: poses come 15 a second and a pivot turns 7 degrees
    // between two of them, so the cut would otherwise land on the frame boundary, up to a frame's turn too late.
    const double age = std::min(since(now, pose_rx_), 0.2);
    const double heading = wrap(pose_.heading + pose_.w * age);
    const double err = wrap(turn_target_ - heading);
    const double tol = cfg_.turn_tol_deg * kPi / 180.0;
    if (turn_step_ == 1) {  // settling after a pivot
      set_cmd(0, 0, 0);
      if (since(now, t_settle_) < cfg_.pivot_settle_s) return;
      learn_coast();
      if (std::fabs(err) <= 1.3 * tol) return turned(now);
      if (++turn_tries_ > cfg_.pivot_tries) {
        ++stats_.pivot_stalls;
        if (still_turn_) return begin_station(now, false);  // (still_step's: no leg to abandon; what it turned is what there is to sweep from)
        if (look_turn_) {  // a match look's turn: no leg was asked for, so none is abandoned (aborted_in_row_), and the station that follows is no look
          look_turn_ = false;
          look_station_ = false;
          have_target_ = false;
          note("explore: the match look's turn did not reach its heading: no look, a station here");
          begin_station(now, false);
          look_ok_ = false;  // (nor does that station start another look at once: the turn just failed from here)
          return;
        }
        note("explore: the turn did not reach its heading: leg abandoned");
        return abandon_leg(now);
      }
      turn_step_ = 0;
    }
    const double coast = std::max(0.7 * tol, std::fabs(pose_.w) * coast_tau_);
    if (std::fabs(err) <= coast) {
      turn_step_ = 1;
      t_settle_ = now;
      cut_pending_ = std::fabs(pose_.w) > 0.3;  // a pivot that was cut while turning teaches the coast; one cut at rest does not
      cut_heading_ = heading;
      cut_rate_ = pose_.w;
      set_cmd(0, 0, 0);
      return;
    }
    // The level asked; shape() raises it while the rover is not seen to turn (the floor learned for this direction is the base), up to
    // the cap. At the cap and still for blocked_s it cannot turn here: back off, and mark the way it wanted to face.
    double level = std::fabs(err) > 20.0 * kPi / 180.0 ? cfg_.pivot_level : cfg_.pivot_min_level;
    level = std::min(level, cfg_.pivot_cap_level);
    if (ba_.blocked()) {
      ++stats_.pivot_stalls;
      ++stats_.blocked_legs;
      note("explore: pivot blocked at the cap: backing off and marking the way it could not turn to");
      return give_up_here(now, turn_target_, true);
    }
    set_cmd(0, err > 0 ? level : -level, 0);
  }

  // The coast of the pivot just cut: the angle it went on turning, in the direction it was turning, over its rate at the cut. Weighted into
  // coast_tau_ and kept within its limits, so that one odd pivot (a bump, a stale pose) cannot move the cut far.
  void learn_coast() {
    if (!cut_pending_) return;
    cut_pending_ = false;
    const double dir = cut_rate_ > 0 ? 1.0 : -1.0;
    const double went = dir * wrap(pose_.heading - cut_heading_);
    if (went < 0) return;
    const double obs = went / std::fabs(cut_rate_);
    coast_tau_ = clampd(coast_tau_ + cfg_.coast_learn * (obs - coast_tau_), cfg_.coast_tau_min_s, cfg_.coast_tau_max_s);
  }

  // A leg ended STUCK or blocked: stop, back off, mark a no-go across `heading` (and the map's stuck layer), then sweep and plan again.
  // The creeping probe (seam_probe.hpp). It begins where a camera stop would have been, when the floor end that stopped the leg qualifies (wide, soft, held
  // over the last frames), the place has not been probed, nothing remembered or marked lies on the way and the run's budget is not spent: the leg
  // becomes one of probe.len_m more at the probe's speed with the camera's stops off. The stop is then not made, so nothing is marked and no object is counted.
  bool begin_probe(std::int64_t now, const TileGrid& grid, double along, bool nofloor = false) {
    const SeamProbeParams& p = cfg_.seam_probe;
    if (probe_active_ || !probe_q_ || since(now, probe_q_t_) > p.qual_age_s) return false;
    if (stats_.probes >= static_cast<std::uint64_t>(p.max_probes) || n_probed_ >= kMaxProbes) return false;
    for (std::size_t k = 0; k < n_probed_; ++k)
      if (std::hypot(static_cast<double>(probed_[k].x) - pose_.x, static_cast<double>(probed_[k].y) - pose_.y) <= p.place_r_m) return false;  // one probe a place
    // With the sensor and a measured foot remembered (rover-bot#123 Next 1b): the body's front goes len_m past the remembered foot. The last frame's
    // range is not where the foot is on the real camera (a foot in the blind strip reads 0.55 m, which made the probe about 0.82 m). Its own seam
    // (the foot's place, within the foot's error and a cell) is what the probe is there to test, so the map's marks of it do not refuse it
    // (probe_own_seam()); contact and the sensor do. Without the sensor the probe is as it was.
    probe_seam_ = cfg_.tof_range && mem_.foot && !mem_.foot_bound;
    probe_seam_s_ = mem_.foot_s;
    const double probe_d = probe_seam_ ? std::max(0.0, mem_.foot_gap(along + cfg_.camera.body_front_m)) + p.len_m
                                       : std::max(0.0, probe_q_range_ - cfg_.camera.lens_ahead_m) + p.len_m;  // the leg goes on this far (below)
    double skip0 = 0, skip1 = -1;
    probe_own_seam(along, &skip0, &skip1);
    if (corridor_blocked(grid, pose_.x, pose_.y, leg_hdg_, probe_d + 0.05, false, nullptr, nullptr, skip0, skip1)) return false;  // a remembered foot, a marked capsule, an occupied cell or an off-limits area ahead
    if (probe_seam_ && corridor_blocked(grid, pose_.x, pose_.y, leg_hdg_, probe_d + 0.05))
      say("explore: probe: the map marks the seam it is to probe (%.2f m ahead): not a refusal of the probe", probe_seam_s_ - along);
    if (cfg_.tof_range) {
      // The sensor's half (tof_probe.hpp): nothing standing in the probe's reach, by this leg's frames and the newest one.
      const double front_s = along + cfg_.camera.body_front_m;
      const double l2f = cfg_.camera.lens_ahead_m - cfg_.camera.body_front_m;
      const double foot_g = mem_.foot ? mem_.foot_s : front_s + std::max(0.0, probe_q_range_ - l2f);
      const double need_from = std::max(front_s, foot_g - kProbeFootErrM);
      const double reach_g = along + probe_d + cfg_.camera.body_front_m + cfg_.tof.rest_gap_m;
      const double sensor_g = along + cfg_.tof.sensor_ahead_m;
      const bool fresh = have_tof_ && tof_usable(cfg_.tof, tof_, tof_age_s(now));
      const TofProbeVerdict v = tof_probe_check(tof_sight_, fresh, tof_, sensor_g, need_from, reach_g, cfg_.tof_band);
      if (v != TofProbeVerdict::kClear) {
        ++stats_.probes_tof_refused;
        say("explore: probe not begun, the time-of-flight sensor: %s (standing at %.0f cm, swept %.0f to %.0f cm, certified %.0f cm, needed %.0f to %.0f cm, from the sensor)",
             tof_probe_verdict_name(v), tof_sight_.standing_g < 1e8 ? (tof_sight_.standing_g - sensor_g) * 100.0 : -1.0,
             tof_sight_.swept_to > tof_sight_.swept_from ? (tof_sight_.swept_from - sensor_g) * 100.0 : -1.0,
             tof_sight_.swept_to > tof_sight_.swept_from ? (tof_sight_.swept_to - sensor_g) * 100.0 : -1.0, fresh ? tof_.clear_to_m * 100.0 : -1.0,
             (need_from - sensor_g) * 100.0, (reach_g - sensor_g) * 100.0);
        return false;
      }
      probe_reach_g_ = reach_g;
    }
    probed_[n_probed_].x = static_cast<float>(pose_.x);
    probed_[n_probed_].y = static_cast<float>(pose_.y);
    ++n_probed_;
    ++stats_.probes;
    probe_active_ = true;
    probe_moved_ = false;
    probe_along0_ = probe_prog_ = along;
    probe_prog_t_ = now;
    // to the line (the foot's range is from the lens) and p.len_m past it
    leg_len_ = along + probe_d;
    mem_.reset();
    nofloor_streak_ = 0;
    stop_by_ = "probe";
    char lb[420];
    char seam[96] = "";
    if (probe_seam_)
      std::snprintf(seam, sizeof seam, " (%.0f cm past the remembered foot, %.0f cm ahead of the front%s)", p.len_m * 100.0,
                    (probe_seam_s_ - along - cfg_.camera.body_front_m) * 100.0, nofloor ? ", at a no-floor stop" : "");
    // cppcheck-suppress wrongPrintfScanfArgNum
    std::snprintf(lb, sizeof lb,
                  "explore: probe %.0f: a floor end that is wide (%d bands in the corridor, none clear) and \"unknown, floor-like\" on every one, %d frames in a row; frame %.3f s; "
                  "creeping %.0f cm%s at %.0f cm/s from (%.2f, %.2f) heading %.0f deg",
                  static_cast<double>(stats_.probes), probe_q_bands_, probe_q_run_, static_cast<double>(probe_q_frame_ns_) / 1e9, probe_d * 100.0, seam, p.mps * 100.0,
                  pose_.x, pose_.y, pose_.heading * 180.0 / kPi);
    sink_->log(lb);
    return true;
  }

  // The probe is over: moved freely the whole way (the no-go capsules the camera's stops left on this line are cleared: the floor was not an obstacle)
  // or ended by contact (give_up_here marks it and backs off; the place stays in probed_, so it is not probed again).
  void probe_ended(bool free, double along) {
    probe_active_ = false;
    if (!free) {
      ++stats_.probes_contact;
      return;
    }
    ++stats_.probes_crossed;
    const double ux = std::cos(leg_hdg_), uy = std::sin(leg_hdg_);
    const double x0 = leg_sx_ + ux * probe_along0_, y0 = leg_sy_ + uy * probe_along0_;
    std::size_t keep = 0, cleared = 0;
    for (std::size_t k = 0; k < n_nogo_; ++k) {
      const NoGo& g = nogo_[k];
      const double mx = 0.5 * (static_cast<double>(g.ax) + g.bx), my = 0.5 * (static_cast<double>(g.ay) + g.by);
      const double s = (mx - x0) * ux + (my - y0) * uy, lat = -(mx - x0) * uy + (my - y0) * ux;
      if (nogo_range_[k] && s > -0.2 && s < cfg_.seam_probe.len_m + 0.6 && std::fabs(lat) < 0.4) {
        ++cleared;
        if (nogo_face_[k] != 0) drop_face(nogo_face_[k]);  // driven over: the face is gone for good
        continue;
      }
      move_nogo(keep++, k);
    }
    n_nogo_ = keep;
    // cppcheck-suppress wrongPrintfScanfArgNum
    note("explore: probe: moved freely %.0f cm over the refused floor end: crossed, the floor under it is learnt by driving over it (%.0f no-go marks cleared)",
         (along - probe_along0_) * 100.0, static_cast<double>(cleared));
  }

  // `tilt`: the stop is the tilt watch's or the push stop's (counted by the caller, in tilt_stops or stall_stops, and in the run's cap on stucks with the STUCK ones).
  void give_up_here(std::int64_t now, double heading, bool pivot, bool contact = false) {
    if (probe_active_) probe_ended(false, 0);
    if (creep_leg_) {
      creep_leg_ = false;
      ++stats_.start_creeps_contact;
      note("explore: creep: ended by contact: marked, and not tried that way again");
    }
    hold_until_ = 0;
    range_backoff_ = false;
    look_station_ = false;
    if (!contact) ++stats_.stucks;
    count_stop();
    if (push_mark_held_) {  // home_push_again: no mark for now; its place is kept (lay_held_push_mark)
      held_x_ = pose_.x;
      held_y_ = pose_.y;
      held_h_ = heading;
      have_target_ = false;
    } else {
      mark_stuck(pose_.x, pose_.y, heading);
      sink_->stuck_mark(pose_.x, pose_.y, heading, pivot);
    }
    if (stats_.stucks + stats_.tilt_stops + stats_.stall_stops > static_cast<std::uint64_t>(cfg_.max_stucks)) return begin_finish(now, "stuck too often");
    phase_ = Phase::kBackoff;
    t_phase_ = now;
    bo_level_ = bo_len_s_ = 0;  // (0: the configured back-off)
    contact_ = contact;
    bo_stage_ = 0;
    bo_mark_pending_ = true;
    tilt_tries_ = 0;
    tilt_wait_t_ = 0;
    set_cmd(0, 0, 0);
  }

  // The push stop's level now: stall_level at stall_ref_v, scaled by stall_ref_v over the pack voltage (clamped), since the same level is less torque on a sagging pack.
  double stall_level_now() const {
    const double v = std::min(std::max(pack_v_, cfg_.stall_pack_min_v), cfg_.stall_pack_max_v);
    return cfg_.stall_level * cfg_.stall_ref_v / v;
  }

  // The tilt watch's trip, seen on a pose (active_tick). Counted and logged whatever the explorer is doing; in kStop mode a turn or a drive is stopped and
  // handled as a contact (give_up_here): back off, mark the cell ahead, sweep, plan again.
  void tilt_check(std::int64_t now) {
    if (cfg_.tilt_mode == ExploreConfig::TiltMode::kOff || !have_pose_) return;
    if (pose_.tilt_trips <= tilt_seen_) return;
    tilt_seen_ = pose_.tilt_trips;
    ++stats_.tilt_trips;
    const bool acting = cfg_.tilt_mode == ExploreConfig::TiltMode::kStop && (phase_ == Phase::kDrive || phase_ == Phase::kTurn);
    char b[360];
    if (acting) {
      std::snprintf(b, sizeof b,
                    "explore: tilted: the body left level by %.1f deg (pitch %+.1f nose down, roll %+.1f right side down): climbing onto or levered by "
                    "something: stopping, backing off and marking the way ahead (tilt stop %llu)",
                    pose_.tilt_deg, pose_.tilt_pitch_down_deg, pose_.tilt_roll_right_deg, static_cast<unsigned long long>(stats_.tilt_stops) + 1);
    } else {
      std::snprintf(b, sizeof b,
                    "explore: tilted: the body left level by %.1f deg (pitch %+.1f nose down, roll %+.1f right side down): climbing onto or levered by "
                    "something%s",
                    pose_.tilt_deg, pose_.tilt_pitch_down_deg, pose_.tilt_roll_right_deg,
                    cfg_.tilt_mode == ExploreConfig::TiltMode::kWatch ? " (watch only: no action)" : " (not driving: noted)");
    }
    sink_->log(b);
    if (!acting) return;
    ++stats_.tilt_stops;
    stop_by_ = "tilt";
    const bool pivot = phase_ == Phase::kTurn;
    give_up_here(now, pose_.heading, pivot, true);
    tilt_pending_ = phase_ == Phase::kBackoff;  // (not when the run ended on the cap)
  }

  void turned(std::int64_t now) {
    set_cmd(0, 0, 0);
    switch (after_) {
      case After::kDrive: begin_drive(now); break;
      case After::kStation: begin_station(now, false); break;
      case After::kPark: parked(now); break;
    }
  }

  // ---- driving a leg ----
  void begin_drive(std::int64_t now) {
    probe_active_ = false;
    probe_q_ = false;  // a frame from an earlier leg says nothing of this one's stop
    phase_ = Phase::kDrive;
    t_phase_ = now;
    drive_t0_ = now;
    stall_mark_t_ = 0;
    stall_noted_ = false;
    fast_t_ = 0;
    fast_run_ = 0;
    still_t_ = 0;
    last_drive_lin_ = 0;
    echo_t_ = now;  // the sonar's last echo ahead: a leg starts with the benefit of the doubt, blind_s of no echo ahead then makes it creep
    trim_t_ = now;
    drive_ref_t_ = now;
    drive_ref_prog_ = 0;
    corridor_t_ = now;
    stop_count_ = 0;
    cam_vouch_pending_ = false;
    vouch_along_ = 0;
    mem_.reset();
    along_hist_.clear();
    tof_sight_.reset();
    hold_until_ = 0;
    nofloor_streak_ = 0;
    nofloor_stop_ = false;
    creep_seen_ = 0;
    creep_looked_ = false;
    leg_hdg_ = std::atan2(leg_.y - leg_sy_, leg_.x - leg_sx_);
    leg_len_ = std::hypot(leg_.x - leg_sx_, leg_.y - leg_sy_);
    if (final_leg_ && servo_len_ > 0) leg_len_ = servo_len_;  // the final leg driven again after a turn: its end as the marker's range last set it (final_servo)
    if (final_leg_ || (retrace_leg_ && home_)) {
      // The final leg of going home: the detector saw the triangle on the floor rows the camera cannot see (nearer than 0.55 m it is blind), and that
      // is the floor's certificate up to the triangle and a little past it: the last home_blind_m is driven on odometry alone.
      // A retrace leg (inside the corridor of the path the rover drove) is certified the same way: floor it has driven over is floor, whatever the floor
      // model says of it now (a foot the camera measures, the push and tilt stops, the stuck handling and a range sensor still stop it).
      mem_.have_clear = true;
      mem_.clear_s = leg_len_ + cfg_.camera.body_front_m + 0.4;
    } else if (home_ && cfg_.home_nofloor_near_m > 0 && std::hypot(cfg_.home_x - leg_sx_, cfg_.home_y - leg_sy_) < cfg_.home_nofloor_near_m) {
      // The same near the triangle on any leg of a go-home run: the tape fills the picture, no frame certifies the floor, and the first metre of the leg is
      // taken as clear (a foot the camera sees, the stuck and hit handling and a range sensor still stop it).
      mem_.have_clear = true;
      mem_.clear_s = std::min(leg_len_, cfg_.home_near_cert_m) + cfg_.camera.body_front_m + 0.4;
    }
    set_cmd(0, 0, 0);
  }

  // The speed asked for, as a command: each wheel's speed over its gain, plus the deadband, as volts, as PWM, held
  // inside [min_pwm, max_pwm], then mixed back into linear and angular the way roverd mixes them.
  // The speed asked for (v, omega) as a command: the mean PWM of the two wheels from v over the mean of the filter's gains plus its
  // deadband, held inside [min_pwm, max_pwm]; the difference between them, half of it each side, from omega over the same gain; and the
  // trim for the weak wheel on top, in proportion to the level. The filter's two gains are not used one against the other (see
  // ExploreConfig::steer_trim0); `learn` lets the heading loop's own effort move the trim (see drive()).
  void drive_command(std::int64_t now, double v, double omega, bool learn) {
    const double volts_per_pwm = (std::max(pack_v_, 6.0) - cfg_.drop_v) / 255.0;
    const double gm = steer_gain();
    const double db = pose_.deadband > 0 ? pose_.deadband : 1.7;
    const double pwm_mean = clampd((std::max(v, 0.0) / gm + db) / volts_per_pwm, cfg_.min_pwm, cfg_.max_pwm);
    const double lin = pwm_mean / cfg_.pwm_max_firmware;
    const double ang_loop = rate_level(omega);
    const double dt = std::min(trim_t_ != 0 ? since(now, trim_t_) : 0.0, 0.1);
    trim_t_ = now;
    if (lin < last_drive_lin_ - 0.03) fast_t_ = 0;  // the level fell (the creep): a rover that stops now was slowed, not stopped by something (the hit rule)
    last_drive_lin_ = lin;
    if (learn && lin > 0.05) trim_ = clampd(trim_ + (ang_loop / lin) * dt / cfg_.steer_trim_ti_s, -cfg_.steer_trim_max, cfg_.steer_trim_max);
    set_cmd(lin, ang_loop + trim_ * lin, 0);
  }

  // The mean of the filter's two gains, clamped (ExploreConfig::steer_trim0): what both the leg's drive_command and the back-off's
  // heading hold turn a speed or a turn rate into a level with.
  double steer_gain() const {
    double gm = cfg_.gain_ref;
    if (pose_.gain_l > 0.005 && pose_.gain_r > 0.005) gm = 0.5 * (pose_.gain_l + pose_.gain_r);
    return clampd(gm, cfg_.gain_ref / cfg_.gain_ref_ratio, cfg_.gain_ref * cfg_.gain_ref_ratio);
  }

  // The angular level a turn rate (rad/s, positive turns left) asks for, over the mean gain: the same conversion the heading loop's
  // omega goes through in drive_command (roverd's mix turns omega into the wheels' difference, left = linear - angular,
  // right = linear + angular).
  double rate_level(double omega) const {
    const double volts_per_pwm = (std::max(pack_v_, 6.0) - cfg_.drop_v) / 255.0;
    return (omega * cfg_.track_m / 2 / (steer_gain() * volts_per_pwm)) / cfg_.pwm_max_firmware;
  }

  // ---- the marks (no-go capsules) and the faces ----
  // A mark: `range` a stop's (the second look forgets it), `cam` the camera's (a frame can lift it), `face` the no-floor face it is (0: none).
  void push_nogo(const NoGo& g, bool range, bool cam, std::uint32_t face) {
    if (n_nogo_ >= kMaxNoGo) return;
    nogo_range_[n_nogo_] = range;
    nogo_cam_[n_nogo_] = cam;
    nogo_contra_[n_nogo_] = 0;
    nogo_face_[n_nogo_] = face;
    nogo_[n_nogo_++] = g;
  }
  void move_nogo(std::size_t to, std::size_t from) {
    nogo_[to] = nogo_[from];
    nogo_range_[to] = nogo_range_[from];
    nogo_cam_[to] = nogo_cam_[from];
    nogo_contra_[to] = nogo_contra_[from];
    nogo_face_[to] = nogo_face_[from];
  }
  // A face to remember (the oldest goes when there is no room); its id.
  std::uint32_t add_face(const NoGo& g) {
    if (n_faces_ >= kMaxFaces) {
      for (std::size_t k = 0; k < n_nogo_; ++k)  // (the oldest face's mark, if the run has it, is a plain camera mark from now on)
        if (nogo_face_[k] == face_id_[0]) nogo_face_[k] = 0;
      for (std::size_t k = 1; k < n_faces_; ++k) {
        faces_[k - 1] = faces_[k];
        face_id_[k - 1] = face_id_[k];
        face_contra_[k - 1] = face_contra_[k];
      }
      --n_faces_;
    }
    faces_[n_faces_] = g;
    face_id_[n_faces_] = next_face_++;
    face_contra_[n_faces_] = 0;
    return face_id_[n_faces_++];
  }
  void drop_face(std::uint32_t id) {
    std::size_t keep = 0;
    for (std::size_t k = 0; k < n_faces_; ++k) {
      if (face_id_[k] == id) continue;
      faces_[keep] = faces_[k];
      face_id_[keep] = face_id_[k];
      face_contra_[keep] = face_contra_[k];
      ++keep;
    }
    n_faces_ = keep;
  }
  // What a frame says of a mark (rover-bot#159, ExploreConfig::mark_contra_frames), from the pose now (a followed frame is a sharp one: the body was
  // not turning): -1 the mark is not in this frame's view (beside the corridor, behind the lens, beyond trust_m, or the frame says nothing);
  // 0 the frame looks at it and does not follow the floor through it (no floor in the picture, a bound on the bottom row, a foot short of it);
  // 1 the picture's bottom row is floor and the floor is followed clear past the mark's far edge. A mark inside the blind strip (a no-floor stop's,
  // 0.30 m from the lens) is judged by the bottom row as every leg's start is: a leg drives into its blind strip on a frame whose bottom row is
  // floor, and a frame whose bottom row is not floor is a bound (camera_stop.hpp).
  int contra_of(const NoGo& g, const CameraRangeIn& in) const {
    const double ux = std::cos(pose_.heading), uy = std::sin(pose_.heading);
    auto along = [&](double x, double y) { return (x - pose_.x) * ux + (y - pose_.y) * uy - cfg_.camera.lens_ahead_m; };
    const double mx = 0.5 * (static_cast<double>(g.ax) + g.bx), my = 0.5 * (static_cast<double>(g.ay) + g.by);
    const double lat = -(mx - pose_.x) * uy + (my - pose_.y) * ux;
    if (std::fabs(lat) > cfg_.plan.body_radius_m + cfg_.plan.margin_m || along(mx, my) <= 0) return -1;
    const double far = std::max(along(g.ax, g.ay), along(g.bx, g.by)) + g.r;
    if (far + cfg_.mark_contra_margin_m > cfg_.camera.trust_m) return -1;
    if (cam_nofloor_) return 0;
    if (!cam_used_ || !in.answered) return -1;
    if (in.foot && in.at_bottom) return 0;
    const double reach = in.foot ? in.range_m : in.clear_to_m;
    return far + cfg_.mark_contra_margin_m <= reach ? 1 : 0;
  }
  // A frame, the head centred: the camera's marks and the faces it contradicts mark_contra_frames times in a row are lifted.
  void contradict_marks(const CameraRangeIn& in) {
    const int need = cfg_.mark_contra_frames;
    std::uint32_t lifted_faces[kMaxFaces];
    std::size_t n_lifted_faces = 0;
    std::size_t lifted = 0;
    for (std::size_t k = 0; k < n_faces_;) {
      const int c = contra_of(faces_[k], in);
      if (c == 0) face_contra_[k] = 0;
      if (c == 1 && ++face_contra_[k] >= need) {
        lifted_faces[n_lifted_faces++] = face_id_[k];
        drop_face(face_id_[k]);
        ++lifted;
        continue;
      }
      ++k;
    }
    std::size_t keep = 0;
    for (std::size_t k = 0; k < n_nogo_; ++k) {
      bool lift = false;
      if (nogo_face_[k] != 0) {
        for (std::size_t j = 0; j < n_lifted_faces; ++j) lift = lift || nogo_face_[k] == lifted_faces[j];
      } else if (nogo_cam_[k]) {
        const int c = contra_of(nogo_[k], in);
        if (c == 0) nogo_contra_[k] = 0;
        if (c == 1 && ++nogo_contra_[k] >= need) {
          lift = true;
          ++lifted;
        }
      }
      if (lift) continue;
      move_nogo(keep++, k);
    }
    n_nogo_ = keep;
    if (lifted == 0) return;
    stats_.marks_lifted += lifted;
    note("explore: %.0f marks lifted: %.0f frames in a row from here followed the floor clear past them (the floor model's newer reading)",
         static_cast<double>(lifted), static_cast<double>(need));
  }

  // Whether a point is inside a no-go capsule (not_cam: one that is not the camera's).
  bool in_nogo(double x, double y, bool not_cam = false) const {
    for (std::size_t k = 0; k < n_nogo_; ++k) {
      if (not_cam && nogo_cam_[k]) continue;
      const NoGo& g = nogo_[k];
      const double dx = static_cast<double>(g.bx) - g.ax, dy = static_cast<double>(g.by) - g.ay;
      const double l2 = dx * dx + dy * dy;
      const double px = x - g.ax, py = y - g.ay;
      double t = l2 > 0 ? (px * dx + py * dy) / l2 : 0;
      t = clampd(t, 0, 1);
      const double ex = px - t * dx, ey = py - t * dy;
      if (ex * ex + ey * ey <= static_cast<double>(g.r) * g.r) return true;
    }
    return false;
  }

  // The map under the rest of the leg: an occupied cell or a no-go within the body's width, up to corridor_len_m; and an off-limits
  // rectangle there too (the planner keeps a leg's cells the clearance from one: this is for a rover that has drifted toward it). A
  // rover whose body is in a rectangle is on its way out (grid_planner.hpp "a way out"): that leg is not abandoned for being there.
  //
  // leg_rules (rover-bot#149, 2026-12-12): the rules of a LEG, the one predicate both the leg maker (offer_leg_ok) and the abandon check use. Not looked at:
  // the rover's own footprint at the start (the planner lets a rover that stands near an occupied cell or a stop's mark leave it: those cells are not
  // an obstacle to the leg that leaves), and in a go-home run the triangle's own cells (within home_tri_m of the marker). The first blocking sample's
  // centre-line point is returned in (*bx, *by).
  //
  // skip_s0..skip_s1 (m from the start, along hdg; empty by default): a probe's own seam (probe_own_seam()). There only an off-limits area and the marks
  // that are not the camera's (a contact's, the sensor's) count; the grid's cells and the camera's marks there are the floor end being probed.
  bool corridor_blocked(const TileGrid& grid, double from_x, double from_y, double hdg, double len, bool leg_rules = false, double* bx = nullptr,
                        double* by = nullptr, double skip_s0 = 0, double skip_s1 = -1) const {
    const double step = 0.025;
    const double ux = std::cos(hdg), uy = std::sin(hdg);
    const double lat[3] = {-cfg_.plan.body_radius_m, 0.0, cfg_.plan.body_radius_m};
    const bool leaving = cfg_.off_limits.near(from_x, from_y, cfg_.plan.body_radius_m);
    const int n_steps = static_cast<int>(len / step);
    const double foot = cfg_.plan.body_radius_m + cfg_.leg_foot_extra_m;
    const bool tri = leg_rules && home_;
    const double tmx = marker_x(), tmy = marker_y();
    for (int k = 0; k <= n_steps; ++k) {
      const double s = k * step;
      for (const double off : lat) {
        const double x = from_x + ux * s - uy * off, y = from_y + uy * s + ux * off;
        if (leg_rules && std::hypot(x - from_x, y - from_y) <= foot) continue;
        if (tri && std::hypot(x - tmx, y - tmy) <= cfg_.home_tri_m) continue;
        const int cx = TileGrid::cell_of(static_cast<float>(x), grid.cell_m()), cy = TileGrid::cell_of(static_cast<float>(y), grid.cell_m());
        const bool seam = s >= skip_s0 && s <= skip_s1;
        if ((!seam && grid.get(cx, cy) >= cfg_.plan.occupied_min) || in_nogo(x, y, seam) || (!leaving && cfg_.off_limits.near(x, y, 0.0))) {
          if (probe_active_ && leg_rules) {  // (a probe abandoned by the map: what refused it, for the record)
            char db[300];
            const bool cam_mark = in_nogo(x, y) && !in_nogo(x, y, true);
            std::snprintf(db, sizeof db,
                          "explore: probe: the map refuses its way %.2f m ahead, %+.2f m to the side, at (%.2f, %.2f): cell %d%s%s%s (its own seam %.2f to %.2f m ahead)", s,
                          off, x, y, grid.get(cx, cy), cam_mark ? ", a camera mark" : "", in_nogo(x, y, true) ? ", a contact's or the sensor's mark" : "",
                          cfg_.off_limits.near(x, y, 0.0) ? ", off limits" : "", skip_s0, skip_s1);
            sink_->log(db);
          }
          if (bx != nullptr) *bx = from_x + ux * s;
          if (by != nullptr) *by = from_y + uy * s;
          return true;
        }
      }
    }
    return false;
  }

  // The length of the leg's line that is looked at: the rest of the leg and 5 cm, up to corridor_len_m; a final leg's last 0.35 m is not (the
  // triangle's own cells are not an obstacle).
  double leg_check_len(double remaining, bool final_leg, double final_scale) const {
    double len = std::min(remaining + 0.05, cfg_.corridor_len_m);
    if (final_leg) len = std::min(len, remaining - 0.35 / final_scale);
    return len;
  }

  // Whether the map refuses a leg of `length` from (x, y) to `hdg` (the abandon check's predicate, asked of a leg before it is offered).
  bool leg_refused(const TileGrid& grid, double x, double y, double hdg, double length, bool final_leg, double final_scale, double* bx, double* by,
                   double skip_s0 = 0, double skip_s1 = -1) const {
    const double len = leg_check_len(length, final_leg, final_scale);
    return len > 0 && corridor_blocked(grid, x, y, hdg, len, cfg_.leg_one_predicate, bx, by, skip_s0, skip_s1);
  }

  // The probe's own seam (rover-bot#123): the remembered foot it was begun for, within the foot's error and a cell either side, as a stretch from the
  // axle at `along` (for corridor_blocked's skip_s0..skip_s1). Empty unless the probe was begun with the sensor and a measured foot (begin_probe).
  void probe_own_seam(double along, double* s0, double* s1) const {
    if (!probe_seam_) return;
    *s0 = probe_seam_s_ - kProbeSeamHalfM - along;
    *s1 = probe_seam_s_ + kProbeSeamHalfM - along;
  }

  // A mark where a leg was refused (a small capsule on the line): the planner is asked again and keeps its way from the place; what was refused is
  // not offered again over an unchanged map. Forgotten with the stops' marks (a second look).
  void mark_refused(double x, double y) {
    for (std::size_t k = 0; k < n_nogo_; ++k)
      if (nogo_range_[k] && std::hypot(static_cast<double>(nogo_[k].ax) - x, static_cast<double>(nogo_[k].ay) - y) < 0.03 && nogo_[k].ax == nogo_[k].bx && nogo_[k].ay == nogo_[k].by) return;
    if (n_nogo_ >= kMaxNoGo) return;
    NoGo g;
    g.ax = g.bx = static_cast<float>(x);
    g.ay = g.by = static_cast<float>(y);
    g.r = static_cast<float>(cfg_.stuck_mark_r_m);
    push_nogo(g, true, cfg_.camera_range, 0);
    ++stats_.leg_refusal_marks;
  }

  // Cells ahead on the line, from near to far, that are not known free.
  bool unknown_ahead(const TileGrid& grid) const {
    const int n_steps = static_cast<int>((cfg_.unknown_ahead_far_m - cfg_.unknown_ahead_near_m) / 0.05 + 1e-6);
    for (int k = 0; k <= n_steps; ++k) {
      const double s = cfg_.unknown_ahead_near_m + k * 0.05;
      const double x = pose_.x + std::cos(pose_.heading) * s, y = pose_.y + std::sin(pose_.heading) * s;
      const int cx = TileGrid::cell_of(static_cast<float>(x), grid.cell_m()), cy = TileGrid::cell_of(static_cast<float>(y), grid.cell_m());
      if (grid.get(cx, cy) > cfg_.plan.free_max) return true;
    }
    return false;
  }

  void drive(std::int64_t now, const TileGrid& grid) {
    // STUCK or blocked: back off, mark, sweep. STUCK (the filter: wheels driven, nothing moves) is not the end of the leg while the
    // breakaway controller still has room to raise the level: on carpet the rover is "stuck" at the level that does not move it, and
    // the next step of the ladder does. It is when the level is at its cap (STUCK and at the cap, or the controller's blocked: at the
    // cap and still for blocked_s), or when STUCK has held for stuck_backstop_s whatever the level.
    if (pose_.flags & kFlagStuck) {
      if (stuck_since_ == 0) stuck_since_ = now;
    } else {
      stuck_since_ = 0;
    }
    const bool stuck = (pose_.flags & kFlagStuck) != 0;
    if (ba_.blocked() || (stuck && at_cap_) || (stuck && since(now, stuck_since_) >= cfg_.stuck_backstop_s)) {
      if (ba_.blocked() || at_cap_) ++stats_.blocked_legs;
      if (ba_.blocked()) note("explore: STUCK (blocked at the level cap): backing off and marking the way ahead (stuck %.0f)", static_cast<double>(stats_.stucks + 1));
      else note("explore: STUCK: backing off and marking the way ahead (stuck %.0f)", static_cast<double>(stats_.stucks + 1));
      stuck_since_ = 0;
      return give_up_here(now, pose_.heading, false);
    }
    const double ux = std::cos(leg_hdg_), uy = std::sin(leg_hdg_);
    const double px = pose_.x - leg_sx_, py = pose_.y - leg_sy_;
    const double along = px * ux + py * uy;
    const double cross = ux * py - uy * px;  // left of the line is positive
    const double remaining = leg_len_ - along;
    const double remaining_true = final_leg_ ? remaining * final_scale_ : remaining;  // (the final leg's length is by the pose: home_scale_min_m)

    // The creeping probe: moved freely the whole way (the floor under it is learnt by the camera layer as it drives over it), or contact.
    if (probe_active_) {
      if (remaining <= 0.03) {
        probe_ended(true, along);
        return leg_done(now);
      }
      crawl_progress(now, along);
      if (cfg_.tof_range) {
        // The sensor keeps looking (tof_probe.hpp): a standing return nearer than the reach that is left, or no fresh frame, ends the probe as its stop.
        const bool fresh = have_tof_ && tof_usable(cfg_.tof, tof_, tof_age_s(now));
        if (tof_probe_halts(fresh, tof_, along + cfg_.tof.sensor_ahead_m, probe_reach_g_)) {
          probe_active_ = false;
          ++stats_.probes_tof_halted;
          ++stats_.range_stops;
          ++stats_.range_stops_tof;
          const bool seen = fresh && tof_.answered && tof_.obstacle;
          if (seen) note("explore: probe: the time-of-flight sensor sees something standing at %.0f cm: stopped, backing off and marking it", tof_.range_m * 100.0);
          else note("explore: probe: no fresh time-of-flight frame: stopped, backing off and marking it");
          range_backoff_ = true;
          range_from_tof_ = seen;
          mark_range(0.0);
          range_from_tof_ = false;
          tof_count_ = 0;
          phase_ = Phase::kBackoff;
          t_phase_ = now;
          hold_until_ = cfg_.camera.near_approach ? now + static_cast<std::int64_t>(cfg_.camera.hold_s * 1e9) : 0;
          set_cmd(0, 0, 0);
          return;
        }
      }
      if (crawl_contact(now, cfg_.seam_probe.still_s)) {
        note("explore: probe: it moved %.0f cm and then stood still for %.1f s with the wheels driven: contact, backing off and marking it",
             (probe_prog_ - probe_along0_) * 100.0, cfg_.seam_probe.still_s);
        return give_up_here(now, pose_.heading, false);  // (ends the probe)
      }
    }
    // The creeping first leg has the probe's contact rule as well as every stop below (which the probe switches off, and it does not).
    if (creep_leg_ && creep_looked_) {
      crawl_progress(now, along);
      if (crawl_contact(now, cfg_.start_creep.still_s)) {
        note("explore: creep: it moved %.0f cm and then stood still for %.1f s with the wheels driven: contact, backing off and marking it",
             (probe_prog_ - probe_along0_) * 100.0, cfg_.start_creep.still_s);
        return give_up_here(now, pose_.heading, false);
      }
    }

    // Arrived.
    if (remaining <= 0.03) return leg_done(now);

    // The push stop: the leg is commanded at stall_level or more (the breakaway ladder has raised it that far) and has made no stall_mark_m of new
    // ground for stall_wait_s. On these floors a start has broken away by 0.55 at the highest; what is still not moving at 0.60 is against something,
    // and the ladder's next steps (to 0.80) are what drove the rover up and over on 2026-12-11. A contact like a hit or a tilt stop.
    if (cfg_.tilt_mode != ExploreConfig::TiltMode::kOff && !probe_active_) {
      if (stall_mark_t_ == 0 || !(cmd_lin_ > 0) || std::hypot(pose_.x - stall_mark_x_, pose_.y - stall_mark_y_) >= cfg_.stall_mark_m) {
        stall_mark_x_ = pose_.x;
        stall_mark_y_ = pose_.y;
        stall_mark_t_ = now;
      } else if (out_lin_ >= stall_level_now() - 1e-9 && since(now, stall_mark_t_) >= cfg_.stall_wait_s) {
        if (cfg_.tilt_mode == ExploreConfig::TiltMode::kStop) {
          ++stats_.stall_stops;
          stop_by_ = "stall";
          // home_push_again: the first push stop on a final leg of this go-home run holds its mark back, so that the second try can be driven.
          push_mark_held_ = cfg_.home_push_again && home_ && final_leg_ && !push_again_used_;
          if (push_mark_held_) push_again_used_ = true;
          char b[260];
          std::snprintf(b, sizeof b,
                        "explore: pushing: commanded at level %.2f and no %.0f cm of new ground for %.1f s: against something the camera did not see: stopping, backing off and "
                        "%s (push stop %.0f)",
                        out_lin_, cfg_.stall_mark_m * 100.0, since(now, stall_mark_t_),
                        push_mark_held_ ? "not marking it yet (final leg)" : "marking the way ahead", static_cast<double>(stats_.stall_stops));
          sink_->log(b);
          stall_mark_t_ = 0;
          return give_up_here(now, pose_.heading, false, true);
        }
        if (!stall_noted_) {
          stall_noted_ = true;
          note("explore: pushing: commanded at level %.2f and no new ground for %.1f s (watch only: no action)", out_lin_, since(now, stall_mark_t_));
        }
      }
    }

    // Hit something the sonar did not see: it was moving, and the wheels are driven and it is not.
    if (cfg_.hit_still_s > 0 && fast_t_ != 0 && still_t_ != 0 && still_t_ - fast_t_ <= static_cast<std::int64_t>(cfg_.hit_recent_s * 1e9) &&
        since(now, still_t_) >= cfg_.hit_still_s && cmd_lin_ > 0 && !(pose_.flags & kFlagSlip)) {
      ++stats_.hit_legs;
      note("explore: moving, then still with the wheels driven: hit something: backing off and marking the way ahead");
      return give_up_here(now, pose_.heading, false);
    }

    // Pointing the wrong way: turn again.
    if (std::fabs(wrap(leg_hdg_ - pose_.heading)) > cfg_.repivot_deg * kPi / 180.0) {
      note("explore: heading error over %.0f deg: turning again", cfg_.repivot_deg);
      begin_turn(now, leg_hdg_, After::kDrive);
      return;
    }

    // The map changed under the leg.
    if (since(now, corridor_t_) >= cfg_.corridor_check_s) {
      corridor_t_ = now;
      // (the triangle's own cells are not an obstacle: the last 0.35 m of a final leg is not looked at, nor the cells of the triangle in a go-home run)
      // (a probe is not abandoned for the marks of the seam it is creeping over: probe_own_seam())
      double bx = 0, by = 0, skip0 = 0, skip1 = -1;
      if (probe_active_) probe_own_seam(along, &skip0, &skip1);
      // (a creep goes where the map knew nothing, so what it learns under way is looked for as far as the body's front will go, not the axle)
      const double check_m = creep_leg_ ? remaining + cfg_.camera.body_front_m : remaining;
      if (leg_refused(grid, pose_.x, pose_.y, leg_hdg_, check_m, final_leg_, final_scale_, &bx, &by, skip0, skip1)) {
        ++stats_.map_abandons;
        if (!final_leg_ && cfg_.leg_one_predicate) mark_refused(bx, by);  // what the leg maker is asked next is not the same leg again
        note("explore: the map changed under the leg: abandoned (the map refuses it at (%.2f, %.2f), %.2f m along)", bx, by, std::hypot(bx - pose_.x, by - pose_.y));
        return abandon_leg(now);
      }
    }

    // Sonar stop (head centred and a reading).
    const bool centred = std::fabs(pan_applied_) <= cfg_.pan_centred_deg;
    const bool have_range = centred && have_range_ && state_fresh(now);
    const double lead_cm = 100.0 * cfg_.stop_lead_s * std::max(pose_.v, 0.0);
    const double stop_cm = cfg_.stop_cm + lead_cm;
    // The camera as the range sensor: the same stop, on two different frames in a row (not two ticks of the same frame), and its way of
    // saying "cannot vouch for the way ahead" (see the speed below).
    bool cam_trusted = false;
    if (probe_active_) {
      // Creeping over a refused floor end: the camera's stops are not asked (the probe's own rules above are: contact, the ladder's cap, 0.4 m).
    } else if (cfg_.camera_range) {
      if (cam_vouch_pending_) {
        cam_vouch_pending_ = false;
        echo_t_ = now;
        vouch_along_ = along;
      }
      cam_trusted = centred && have_cam_ && since(now, cam_rx_) <= cfg_.camera.fresh_s && cam_used_ && foot_trusted(cfg_.camera, cam_);
      const bool near = cfg_.camera.near_approach;
      const double front_s = along + cfg_.camera.body_front_m;
      const double l2f = cfg_.camera.lens_ahead_m - cfg_.camera.body_front_m;  // the lens ahead of the front
      const double v_eff = effective_speed(cfg_.camera, pose_.v);
      along_hist_.push(now, along);
      if (cfg_.tof_range && cfg_.seam_probe.enabled && have_tof_ && tof_.seq != tof_sight_seq_) {  // the probe's look at the way (tof_probe.hpp): each frame once
        tof_sight_seq_ = tof_.seq;
        if (tof_usable(cfg_.tof, tof_, tof_age_s(now))) {
          const std::int64_t tage = now - tof_.t_ns;
          const double a_t = (tof_.t_ns > 0 && tage >= 0 && tage < 1000000000) ? along_hist_.at(tof_.t_ns) : along;
          tof_sight_.add(tof_, a_t + cfg_.tof.sensor_ahead_m, cfg_.tof_band);
        }
      }
      double stop_rng = cam_.range_m;  // the nearest foot, from the lens, that the stop is for
      bool cam_stop = false;
      bool by_nofloor = false;  // the stop is the no-floor rule's (not a remembered foot's): the words of the log say which
      const bool tof_has_it = cfg_.tof_range && tof_takes_over_foot(now);
      if (have_cam_ && cam_.seq != cam_judged_seq_) {  // each frame is counted once
        cam_judged_seq_ = cam_.seq;
        if (tof_has_it && cam_used_ && foot_trusted(cfg_.camera, cam_)) ++stats_.tof_corroborated;
        const bool usable = centred && since(now, cam_rx_) <= cfg_.camera.fresh_s && cam_used_;
        if (near) {
          // The frame goes into the leg's memory where the body was when the frame was taken (the odometry's progress at the frame's time).
          if (centred && since(now, cam_rx_) <= cfg_.camera.fresh_s) {
            if (cam_nofloor_) ++nofloor_streak_;
            else if (cam_used_) nofloor_streak_ = 0;
          }
          if (usable) {
            const std::int64_t age_ns = now - cam_.t_ns;
            const double a_f = (cam_.t_ns > 0 && age_ns >= 0 && age_ns < 1000000000) ? along_hist_.at(cam_.t_ns) : along;
            CameraRangeIn cin = cam_;
            if ((final_leg_ || near_marker()) && cin.foot && foot_is_marker(cin)) {
              // The tape of the triangle going home is for is not an obstacle: the floor is followed clear up to it, and no foot is made of it.
              ++stats_.home_feet_exempt;
              cin.foot = false;
              cin.at_bottom = false;
              cin.bands_clear = std::max(cin.bands_clear, 1);
              cin.clear_to_m = cin.range_m;
            } else if (retrace_leg_ && home_ && rt_blocks_ == 0 && cin.foot && cin.at_bottom) {
              // On the driven path a bottom-row bound ("something at or inside the blind strip") is the floor model's rejection of floor the rover has driven
              // over, not a foot: a place the camera measures (not the bottom row) still is one. Not after a leg was stopped short at this place: what stopped
              // it is in the blind strip now, and the bound is believed (the leg that follows is stopped by it, and the planner takes over).
              ++stats_.home_retrace_bounds_ignored;
              cin.foot = false;
              cin.at_bottom = false;
              cin.bands_clear = std::max(cin.bands_clear, 1);
              cin.clear_to_m = cin.range_m;
            } else if (creep_leg_ && cin.foot && cin.at_bottom) {
              // Something at or inside the blind strip, in the corridor of a creep onto that strip: a stop when it holds for bound_frames, also with clear
              // bands beside it (an ordinary leg goes on by those: a post is narrower than the corridor).
              cin.bands_clear = 0;
              cin.clear_to_m = 0;
            }
            if (creep_leg_ && cin.answered && cam_.t_ns >= drive_t0_) creep_seen_ = cin.foot && cin.at_bottom ? 0 : creep_seen_ + 1;
            mem_.observe(cfg_.camera, cin, a_f + cfg_.camera.body_front_m);
          } else {
            mem_.streak = 0;
          }
        } else if (usable && foot_trusted(cfg_.camera, cam_) && cam_.range_m < stop_range_m(cfg_.camera, v_eff) && !tof_has_it) {
          ++stop_count_;
        } else {
          stop_count_ = 0;
        }
      }
      if (near) {
        stop_count_ = mem_.streak;
        if (centred && mem_.foot && !tof_has_it) {  // a foot the sensor sees too is the sensor's stop (tof_stop.hpp), at the same rest gap
          const double gap = mem_.foot_gap(front_s);
          if (gap <= near_trigger_m(cfg_.camera, v_eff)) {
            cam_stop = true;
            stop_rng = gap - l2f;  // from the lens (the lens is l2f ahead of the front)
          }
        }
        // No floor in the picture, frame after frame: something fills it (two bins at 0.4 m, 2026-12-10). Blocked ahead, whatever was certified.
        if (!cam_stop && centred && nofloor_streak_ >= cfg_.camera.nofloor_frames && retrace_leg_ && home_) {
          // (floor the rover has driven over: the model that cannot describe the picture does not say the way is blocked)
          ++stats_.home_retrace_nofloor_frames;
          nofloor_streak_ = 0;
        }
        if (!cam_stop && centred && nofloor_streak_ >= cfg_.camera.nofloor_frames && !(final_leg_ && remaining_true < cfg_.home_nofloor_exempt_m) &&
            !near_marker()) {
          cam_stop = true;
          by_nofloor = true;
          stop_rng = cfg_.camera.nofloor_mark_m;
        }
        nofloor_stop_ = cam_stop && nofloor_streak_ >= cfg_.camera.nofloor_frames && !mem_.foot;
      } else {
        cam_stop = stop_count_ >= 2;
      }
      camera_note_.update(now, cfg_.camera, mem_, front_s, v_eff, near ? mem_.streak : stop_count_);
      // A no-floor stop is offered the probe too when the sensor is there to vouch and the leg remembers a measured foot (rover-bot#123 Next 1c): the
      // picture's bottom row reaches a seam before the close approach does (0.8 m before it on the twin), and the trigger held up to the stop.
      const bool offer = !by_nofloor || (cfg_.tof_range && mem_.foot && !mem_.foot_bound && probe_q_);
      if (cam_stop && cfg_.seam_probe.enabled && offer && begin_probe(now, grid, along, by_nofloor)) return;  // a floor end worth a creeping probe: not a stop
      if (cam_stop) {
        ++stats_.range_stops;
        ++stats_.range_stops_camera;
        // What stopped it, for the trace and the log (docs/2026-12-09-camera-stops-real.md).
        stop_by_ = "camera";
        if (nofloor_stop_) {
          ++stats_.camera_nofloor_stops;
          note("explore: %.0f frames in a row with no floor in the picture: something close, blocked ahead (marked %.0f cm from the lens)",
               static_cast<double>(nofloor_streak_), stop_rng * 100.0);
        }
        stop_cam_m_ = stop_rng;
        stop_bearing_deg_ = cam_.foot_bearing_rad * 180.0 / kPi;
        stop_need_m_ = stop_range_m(cfg_.camera, v_eff);
        stop_along_m_ = along;
        stop_v_ = pose_.v;
        stop_frame_ns_ = cam_.t_ns;
        stop_frames_ = stop_count_;
        ++stop_n_;
        const bool start_stop = cfg_.fast_start_stops && along < cfg_.start_stop_m && have_station_ && since(now, station_t_) < 60.0 &&
                                std::hypot(pose_.x - station_x_, pose_.y - station_y_) < 0.3;
        {
          char lb[300];
          const char* tail = start_stop ? ": it had not moved, no back-off, no sweep" : ": backing off and marking it";
          const double frame_s_abs = static_cast<double>(cam_.t_ns) / 1e9;
          const double trig_cm = near_trigger_m(cfg_.camera, v_eff) * 100.0;
          // Which rule fired, and the numbers that decided it (2026-12-10: every stop of the hallway run said "nearest floor end 30 cm at bearing +0
          // deg, 0 frames in a row": the no-floor rule's mark, in the words of the foot rule).
          if (by_nofloor) {
            // cppcheck-suppress wrongPrintfScanfArgNum
            std::snprintf(lb, sizeof lb,
                          "explore: camera stop: no floor in the picture: the floor model did not describe %d frames in a row (frame %.3f s, none of them a foot), "
                          "blocked ahead, marked %.0f cm from the lens; %.2f m into the leg at %.2f m/s%s",
                          nofloor_streak_, frame_s_abs, stop_rng * 100.0, along, pose_.v, tail);
            sink_->log(lb);
            std::snprintf(lb, sizeof lb, "camera stop: no floor in the picture (%d frames in a row), marked %.0f cm from the lens", nofloor_streak_,
                          stop_rng * 100.0);
          } else if (near && mem_.foot && mem_.foot_bound) {
            // cppcheck-suppress wrongPrintfScanfArgNum
            std::snprintf(lb, sizeof lb,
                          "explore: camera stop: something at or inside the blind strip: the picture's bottom row was not floor for %d frames in a row (frame %.3f s), "
                          "a bound that put it at the body's front (gap %.0f cm, trigger %.0f cm); %.2f m into the leg at %.2f m/s%s",
                          mem_.streak, frame_s_abs, mem_.foot_gap(front_s) * 100.0, trig_cm, along, pose_.v, tail);
            sink_->log(lb);
            std::snprintf(lb, sizeof lb, "camera stop: something in the blind strip (bottom row of the picture, %d frames in a row)", mem_.streak);
          } else {
            // cppcheck-suppress wrongPrintfScanfArgNum
            std::snprintf(lb, sizeof lb,
                          "explore: camera stop: nearest floor end %.0f cm at bearing %+.0f deg, stop distance %.0f cm, %d frames in a row (frame %.3f s), "
                          "%.2f m into the leg at %.2f m/s%s",
                          stop_rng * 100.0, stop_bearing_deg_, stop_need_m_ * 100.0, stop_count_, frame_s_abs, along, pose_.v, tail);
            sink_->log(lb);
            // cppcheck-suppress wrongPrintfScanfArgNum
            std::snprintf(lb, sizeof lb, "camera stop: nearest floor end %.0f cm at bearing %+.0f deg, stop distance %.0f cm", stop_rng * 100.0,
                          stop_bearing_deg_, stop_need_m_ * 100.0);
          }
          camera_note_.say(now, lb);  // the same words, shorter, for the console's overlay
        }
        mark_range(stop_rng, by_nofloor);
        set_cmd(0, 0, 0);
        if (start_stop) {
          // The rover is where it swept a few seconds ago and has not moved: nothing to back away from and nothing new to look at. Count it as
          // a leg that could not be driven (as a back-off would), then plan again from here after a quick station.
          ++stats_.camera_start_stops;
          range_backoff_ = false;
          if (cfg_.camera_stops_abort && ++aborted_in_row_ >= cfg_.max_aborted_legs) return blocked_verdict(now);
          if (!cfg_.camera_stops_abort) ++stats_.camera_stops_not_aborted;
          begin_quick_station(now);
          return;
        }
        range_backoff_ = true;
        phase_ = Phase::kBackoff;
        t_phase_ = now;
        // The close approach rests the rover where its wheels' run-on takes it (runon_s is for a plain stop): a reverse command at once would cut
        // that short and leave it farther from the object than the rest gap. Hold still camera.hold_s, then back off.
        hold_until_ = cfg_.camera.near_approach ? now + static_cast<std::int64_t>(cfg_.camera.hold_s * 1e9) : 0;
        return;
      }
      if (near) {
        // Never onto floor no frame has certified clear: the front may go to the certified point less the rest gap and the run-on; before any
        // frame of this leg has certified anything, none: it stands still up to certify_wait_s and then ends (no grace, no creep, no wheels-alone leg).
        // The sensor certifies too (docs/2026-12-09-tof-slam-side.md): the corridor's columns that saw the floor where it should be, or the
        // obstacle's face, up to its range, from where the body's front was when the frame was made. It reaches beyond the camera's trust_m.
        if (cfg_.tof_range && have_tof_ && !tof_.drop && tof_usable(cfg_.tof, tof_, tof_age_s(now))) {
          const double to = tof_.obstacle ? tof_.range_m : tof_.clear_to_m;
          if (to > 0) {
            const std::int64_t tage = now - tof_.t_ns;
            const double a_t = (tof_.t_ns > 0 && tage >= 0 && tage < 1000000000) ? along_hist_.at(tof_.t_ns) : along;
            const double cs = a_t + cfg_.camera.body_front_m + (cfg_.tof.sensor_ahead_m - cfg_.tof.body_front_m) + to;
            if (!mem_.have_clear || cs > mem_.clear_s) {
              mem_.have_clear = true;
              mem_.clear_s = cs;
            }
          }
        }
        if (creep_leg_ && !creep_looked_) {
          // Before the wheels turn: start_creep.frames frames of this leg in a row that answered with nothing on the picture's bottom row (what does stand
          // there is the stop above, at the third such frame).
          if (creep_seen_ < cfg_.start_creep.frames) {
            if (since(now, drive_t0_) >= cfg_.start_creep.wait_s) {
              ++stats_.camera_blind_legs;
              note("explore: creep: the camera did not answer for the way in %.1f s: leg abandoned", cfg_.start_creep.wait_s);
              return abandon_leg(now);
            }
            set_cmd(0, 0, 0);
            return;
          }
          creep_looked_ = true;
          drive_ref_t_ = probe_prog_t_ = now;
          drive_ref_prog_ = probe_along0_ = probe_prog_ = along;
          probe_moved_ = false;
        }
        const double left = mem_.clear_left(front_s);
        // (a remembered foot is the stop rule's: the floor up to it was what the frames that saw it followed)
        if (!creep_leg_ && !mem_.foot && !mem_.have_clear && since(now, drive_t0_) < cfg_.camera.certify_wait_s) {
          set_cmd(0, 0, 0);  // nothing certified yet: stand until a frame does (no creep, no grace)
          return;
        }
        // (a creep goes start_creep.len_m onto floor no frame has certified: that is what it is for)
        const bool blind_end = !creep_leg_ && !mem_.foot && (!mem_.have_clear || left <= near_trigger_m(cfg_.camera, v_eff));
        if (blind_end && seam_t_ != 0 && since(now, seam_t_) < 1.5) {
          // The certified floor ends at a seam (floor of another kind beyond): the rover rests here. Not an obstacle: no capsule, no
          // object count, no abandoned leg (the frontier is not given up).
          ++stats_.seam_legs;
          note("explore: seam: the end of certified floor, %.0f cm left; the floor beyond is of another kind (not an obstacle)", left * 100.0);
          // Until the crossing leg (the next change) the rover cannot go on from here: the third leg in a row that ends at a seam is a leg that
          // could not be driven (so a run is never stuck re-planning the same one).
          if (++seam_in_row_ >= 3) {
            seam_in_row_ = 0;
            note("explore: three legs in a row ended at the seam: leg abandoned");
            return abandon_leg(now);
          }
          return leg_done(now);
        }
        if (blind_end) {
          ++stats_.camera_blind_legs;
          note("explore: no frame has certified the floor ahead of the body (%.0f cm left): leg abandoned", left * 100.0);
          return abandon_leg(now);
        }
      } else if (along - vouch_along_ > cfg_.camera.blind_travel_m) {
        ++stats_.camera_blind_legs;
        note("explore: the camera could not vouch for the way ahead for %.0f cm: leg abandoned", cfg_.camera.blind_travel_m * 100.0);
        return abandon_leg(now);
      }
    } else if (have_range && range_cm_ < stop_cm && !(final_leg_ && remaining_true < cfg_.home_blind_m && range_explained(grid, range_cm_ / 100.0))) {
      // (not on the last blind metres of the final leg when the map explains the reading: a known wall or mark behind the marker is where the rover is
      // going, as near as the marker is to it. A reading the map does not explain, a dog on the marker, stops it as ever.)
      if (++stop_count_ >= 2) {
        ++stats_.range_stops;
        stop_by_ = "sonar";
        stop_cam_m_ = range_cm_ / 100.0;
        stop_bearing_deg_ = 0;
        stop_need_m_ = stop_cm / 100.0;
        stop_along_m_ = along;
        stop_v_ = pose_.v;
        stop_frame_ns_ = 0;
        stop_frames_ = stop_count_;
        ++stop_n_;
        note("explore: range %.0f cm: stopped, backing off and marking it", range_cm_);
        mark_range(0.0);
        phase_ = Phase::kBackoff;
        t_phase_ = now;
        set_cmd(0, 0, 0);
        return;
      }
    } else {
      stop_count_ = 0;
    }

    // The time-of-flight sensor (tof_stop.hpp): an obstacle or a drop in the corridor nearer than its stop distance, on two frames in a row.
    // Any head angle: the corridor is in the body's frame (the pan is added to each column's bearing).
    if (cfg_.tof_range && have_tof_) {
      if (tof_.seq != tof_judged_seq_) {  // each frame is counted once
        tof_judged_seq_ = tof_.seq;
        // The STOP ages a frame from its hand-over, not its read (rover-bot#240 review of gap 10): the mapper holds each frame 100 to 250 ms for its pose, and a
        // core running behind would make every frame older than fresh_s by its own time, so the rover would no longer stop for what the sensor sees. An old frame
        // may still stop it (the cautious outcome); what an old frame may not do is certify or clear the way (tof_age_s, above). Counted when it happens.
        if (tof_age_s(now) > cfg_.tof.fresh_s) ++stats_.tof_frames_old_at_judge;
        if (since(now, tof_rx_) <= cfg_.tof.fresh_s && tof_says_stop(cfg_.tof, tof_, effective_speed(cfg_.camera, pose_.v), tof_period_s_)) ++tof_count_;
        else tof_count_ = 0;
      }
      if (tof_count_ >= cfg_.tof.stop_frames) {
        ++stats_.range_stops;
        ++stats_.range_stops_tof;
        if (tof_.drop) ++stats_.tof_drop_stops;
        if (tof_.drop) note("explore: time-of-flight drop at %.0f cm: stopped, backing off and marking it", tof_.range_m * 100.0);
        else note("explore: time-of-flight range %.0f cm: stopped, backing off and marking it", tof_.range_m * 100.0);
        range_backoff_ = true;
        range_from_tof_ = true;
        mark_range(0.0);
        range_from_tof_ = false;
        tof_count_ = 0;
        phase_ = Phase::kBackoff;
        t_phase_ = now;
        hold_until_ = cfg_.camera.near_approach ? now + static_cast<std::int64_t>(cfg_.camera.hold_s * 1e9) : 0;  // rest where the run-on takes it
        set_cmd(0, 0, 0);
        return;
      }
    }

    // A leg that is about to end and whose way goes on straight is carried on from where the rover is, without a station (camera mode,
    // ExploreConfig::roll_legs): the floor ahead was confirmed while it drove (the camera confirms the band 0.55 to 0.75 m from the lens),
    // so the planner now sees farther than it did at the leg's start. The stop, the speed and the 0.30 m rule are those of any leg.
    if (cfg_.camera_range && cfg_.roll_legs && !goto_on_ && !creep_leg_ && remaining < cfg_.roll_start_m && since(now, roll_t_) >= cfg_.roll_every_s && !blind_ &&
        cam_trusted_or_clear(now)) {
      roll_t_ = now;
      if (try_roll(now, grid, along)) return;
    }

    // No progress. (Not in a probe: the breakaway ladder takes its time to find the level that moves the rover, and its own cap ends it.)
    if (!probe_active_ && since(now, drive_ref_t_) >= cfg_.no_progress_s) {
      if (along - drive_ref_prog_ < 0.05) {
        ++stats_.no_progress;
        note("explore: no progress: leg abandoned");
        return abandon_leg(now);
      }
      drive_ref_t_ = now;
      drive_ref_prog_ = along;
    }

    // Speed.
    double v = cfg_.camera_range ? speed_cap(cfg_.camera, cfg_.cruise_mps) : cfg_.cruise_mps;
    bool creep = false;
    if (cfg_.camera_range) {
      const double slow_at = slow_range_m(cfg_.camera, effective_speed(cfg_.camera, pose_.v));
      if (cfg_.camera.near_approach) {
        // the remembered foot, from the lens now (it is in the blind strip once the camera cannot see it any more)
        if (mem_.foot && mem_.foot_gap(along + cfg_.camera.body_front_m) - (cfg_.camera.lens_ahead_m - cfg_.camera.body_front_m) < slow_at) creep = true;
      } else if (cam_trusted && cam_.range_m < slow_at) {
        creep = true;
      }
    } else if (have_range && range_cm_ < cfg_.slow_cm + lead_cm) {
      creep = true;
    }
    // (the sonar's no-echo creep; with the camera as the sensor echo_t_ is the last frame that vouched for the way, camera.blind_s)
    const double blind_s = cfg_.camera_range ? cfg_.camera.blind_s : cfg_.blind_s;
    if (blind_s > 0 && centred && since(now, echo_t_) >= blind_s) {
      creep = true;
      ++stats_.blind_creep_ticks;
    }
    if (unknown_ahead(grid)) creep = true;
    if (pose_.flags & kFlagSlip) creep = true;
    if (blind_) creep = true;
    if (remaining < cfg_.creep_end_m) creep = true;
    if (probe_active_ || creep_leg_) creep = true;
    if (retrace_leg_ && home_ && (nofloor_streak_ > 0 || cam_nofloor_)) creep = true;  // the picture is not described: the way is vouched for by the trail alone
    if (creep) {
      v = probe_active_ ? cfg_.seam_probe.mps : (creep_leg_ ? cfg_.start_creep.mps : cfg_.creep_mps);
      ++stats_.creep_ticks;
    }
    // Heading hold: toward the line, by the pose.
    const double aim = leg_hdg_ - clampd(cfg_.k_cross * cross, -cfg_.max_cross_rad, cfg_.max_cross_rad);
    const double herr = wrap(aim - pose_.heading);
    const double omega = clampd(cfg_.kp_heading * herr - cfg_.kd_heading * pose_.w, -cfg_.max_turn_rate, cfg_.max_turn_rate);
    // The trim learns from a leg at cruise, past its start and its end, with the heading near the line and the gyro there.
    const bool learn = !creep && pose_.gyro_valid && since(now, drive_t0_) > 0.8 && std::fabs(herr) < 20.0 * kPi / 180.0;
    drive_command(now, v, omega, learn);
  }

  // The contact watch of the creeping legs (the probe and the creeping first leg): progress in 1 cm steps, and contact when motion that began has not
  // advanced for still_s with the wheels driven.
  void crawl_progress(std::int64_t now, double along) {
    if (along <= probe_prog_ + 0.01) return;
    probe_prog_ = along;
    probe_prog_t_ = now;
    if (along - probe_along0_ >= 0.02) probe_moved_ = true;
  }
  bool crawl_contact(std::int64_t now, double still_s) const { return probe_moved_ && cmd_lin_ > 0 && since(now, probe_prog_t_) >= still_s; }

  // The camera said something fresh and usable about the way ahead: a frame that vouches (a trusted foot beyond the stop distance, or clear).
  bool cam_trusted_or_clear(std::int64_t now) const {
    return have_cam_ && cam_used_ && cam_.answered && since(now, cam_rx_) <= cfg_.camera.fresh_s &&
           vouches(cfg_.camera, cam_, effective_speed(cfg_.camera, pose_.v)) &&
           !(cam_.foot && cam_.range_m < slow_range_m(cfg_.camera, effective_speed(cfg_.camera, pose_.v)));
  }

  // Plan again from here; when the new first leg goes on within roll_max_deg of the heading held, and is longer than what is left, take it on
  // as the same leg (its origin moves to here). True when it did.
  bool try_roll(std::int64_t now, const TileGrid& grid, double along) {
    const CellRect rect = run_rect(grid);
    if (planner_->plan(grid, rect, pose_.x, pose_.y, cfg_.plan, nogo_, n_nogo_, exhausted_, n_ex_) != GridPlanner::kOk) return false;
    if (pinned_ && cur_rec_ >= 0) {  // a frontier was chosen (by the director, or by view gain): the leg carried on is for that one, or none
      const int k = planner_->nearest_candidate(fr_[cur_rec_].x, fr_[cur_rec_].y, cfg_.match_r_m);
      if (k < 0 || !planner_->select(k)) return false;
    }
    Leg nl;
    if (!planner_->leg(pose_.x, pose_.y, cfg_.leg_max_m, &nl) || nl.length < cfg_.roll_min_m) return false;
    if (std::fabs(wrap(nl.heading - leg_hdg_)) > cfg_.roll_max_deg * kPi / 180.0) return false;
    const Frontier& f = planner_->goal_frontier();
    const double cell = grid.cell_m();
    target_x_ = (f.near_cx + 0.5) * cell;
    target_y_ = (f.near_cy + 0.5) * cell;
    have_target_ = true;
    ++stats_.legs_rolled;
    note("explore: leg carried on %.2f m to heading %.0f deg", nl.length, nl.heading * 180.0 / kPi);
    vouch_along_ -= along;  // the origin moves to here: the distance since a frame last vouched stays what it was
    mem_.shift(along);      // ... and what the camera certified keeps its place in the world
    tof_sight_.shift(along);  // ... and what the sensor looked at
    along_hist_.clear();
    leg_ = nl;
    leg_sx_ = pose_.x;
    leg_sy_ = pose_.y;
    leg_hdg_ = nl.heading;
    leg_len_ = nl.length;
    drive_ref_t_ = now;
    drive_ref_prog_ = 0;
    return true;
  }

  void leg_done(std::int64_t now) {
    ++stats_.legs_done;
    aborted_in_row_ = 0;
    looks_done_ = 0;
    range_in_row_ = 0;
    set_cmd(0, 0, 0);
    if (goto_on_) return goto_leg_done(now);
    if (creep_leg_) {
      // It stands somewhere else now: a full sweep from here, and the frontiers given up from the old place are looked at again.
      ++stats_.start_creeps_done;
      n_ex_ = 0;
      looks_in_row_ = 0;
      note("explore: creep: driven to its end, nothing met: looking again from (%.2f, %.2f)", pose_.x, pose_.y);
      return begin_station(now, false);
    }
    if (leg_.last && have_target_) {
      const double bearing = std::atan2(target_y_ - pose_.y, target_x_ - pose_.x);
      if (std::fabs(wrap(bearing - pose_.heading)) * 180.0 / kPi > cfg_.face_min_deg) {
        begin_turn(now, bearing, After::kStation);
        return;
      }
    }
    begin_station(now, false);
    // A leg driven to its end with the camera vouching for the way: look forward from here, do not sweep (ExploreConfig::fwd_look).
    if (cfg_.camera_range && cfg_.fwd_look && fwd_in_row_ < cfg_.fwd_max_in_row && !blind_ && have_cam_ && cam_used_ && cam_.answered &&
        since(now, cam_rx_) <= cfg_.camera.fresh_s && vouches(cfg_.camera, cam_, effective_speed(cfg_.camera, pose_.v)))
      fwd_station_ = true;
  }

  void abandon_leg(std::int64_t now) {
    look_station_ = false;
    have_target_ = false;  // not looked at: it may be asked for again
    if (++aborted_in_row_ >= cfg_.max_aborted_legs) return blocked_verdict(now);
    begin_station(now, false);
  }

  // max_aborted_legs legs in a row that could not be driven. With the camera as the range sensor the first verdict is a second look
  // (ExploreConfig::second_looks): the stops' capsules and the given-up frontiers are forgotten, the head sweeps from here, and the same number
  // again are needed to end the run. A camera stop is a reading, not a fact (docs/2026-12-09-camera-stops-real.md: 3 of 31 stops on open carpet
  // were the carpet's own gradient, 7 more a frame with no floor model), and the verdict on a room is not made on one round of them.
  void blocked_verdict(std::int64_t now) {
    if (cfg_.camera_range && looks_done_ < cfg_.second_looks) {
      ++looks_done_;
      ++stats_.second_looks;
      note("explore: %.0f legs in a row could not be driven: forgetting the stops and the given-up frontiers, and looking again from here (second look %.0f of %.0f)",
           static_cast<double>(cfg_.max_aborted_legs), static_cast<double>(looks_done_), static_cast<double>(cfg_.second_looks));
      aborted_in_row_ = 0;
      range_in_row_ = 0;
      std::size_t keep = 0;
      for (std::size_t k = 0; k < n_nogo_; ++k) {
        if (nogo_range_[k]) continue;  // (a face is forgotten for this run only: faces_ keeps it)
        move_nogo(keep++, k);
      }
      n_nogo_ = keep;
      n_ex_ = 0;
      n_objs_ = 0;
      have_target_ = false;
      look_station_ = false;
      begin_station(now, false);
      return;
    }
    end_or_home(now, "no leg could be driven");
  }

  // The mark a push stop held back (home_push_again), made after all from where that stop was: nothing to do when none is held.
  void lay_held_push_mark() {
    if (!push_mark_held_) return;
    push_mark_held_ = false;
    note("explore: pushing: the back-off is not known to have freed the rover: marking the way ahead after all");
    mark_stuck(held_x_, held_y_, held_h_);
    sink_->stuck_mark(held_x_, held_y_, held_h_, false);
  }

  void mark_stuck(double x, double y, double heading) {
    const double ux = std::cos(heading), uy = std::sin(heading);
    const double cx = x + ux * cfg_.stuck_mark_ahead_m, cy = y + uy * cfg_.stuck_mark_ahead_m;
    NoGo g;
    g.ax = static_cast<float>(cx - uy * cfg_.stuck_mark_half_m);
    g.ay = static_cast<float>(cy + ux * cfg_.stuck_mark_half_m);
    g.bx = static_cast<float>(cx + uy * cfg_.stuck_mark_half_m);
    g.by = static_cast<float>(cy - ux * cfg_.stuck_mark_half_m);
    g.r = static_cast<float>(cfg_.stuck_mark_r_m);
    push_nogo(g, false, false, 0);  // (found by contact: the camera never lifts it)
    have_target_ = false;
  }

  // What the sonar stopped at: a capsule across the line, at the reading (the sonar is 0.135 m ahead of the axle).
  // With the camera as the sensor the range is the foot's from the lens, and the lens is 0.13 m ahead of the axle.
  void mark_range(double cam_range_m, bool face = false) {
    count_stop();
    const double ux = std::cos(pose_.heading), uy = std::sin(pose_.heading);
    const double d = range_from_tof_ ? tof_.range_m + cfg_.tof.sensor_ahead_m + 0.04
                     : cfg_.camera_range ? cam_range_m + cfg_.camera.lens_ahead_m + 0.04 : range_cm_ / 100.0 + 0.135 + 0.04;
    const double cx = pose_.x + ux * d, cy = pose_.y + uy * d;
    NoGo g;
    // The capsule is as wide as the corridor that stopped the rover (the body and its margin) in the close approach, not 0.30 m: the floor
    // beside the object is what the next leg is to certify, and a rover that fits past it is to go there.
    const double hw = cfg_.camera_range && cfg_.camera.near_approach ? cfg_.plan.body_radius_m + cfg_.plan.margin_m - cfg_.stuck_mark_r_m : 0.15;
    g.ax = static_cast<float>(cx - uy * hw);
    g.ay = static_cast<float>(cy + ux * hw);
    g.bx = static_cast<float>(cx + uy * hw);
    g.by = static_cast<float>(cy - ux * hw);
    g.r = static_cast<float>(cfg_.stuck_mark_r_m);
    // The camera's reading (not the time-of-flight sensor's, not the sonar's) can be lifted by a later frame; a no-floor stop's face is remembered
    // for the next runs of the map (rover-bot#159).
    const bool by_cam = cfg_.camera_range && !range_from_tof_;
    const std::uint32_t id = face && by_cam && cfg_.carry_faces && n_nogo_ < kMaxNoGo ? add_face(g) : 0;
    if (id != 0) ++stats_.faces_marked;
    push_nogo(g, true, by_cam, id);
    // The sonar stops a leg that the map says is clear (a table's leg is a few cells, a wall less than the sonar's stop
    // distance away): the same frontier again, from a few centimetres off the same place, stops again. The second time in a
    // row, the frontier it was for is given up (looked at: the planner goes to another one).
    // The close approach also keeps count PER OBJECT: the two recorded real runs of 2026-12-09 went back to the same chair leg, box or tub up to eight
    // times, with legs that were not in a row (a leg done between two stops resets range_in_row_). A camera stop is where the rover stood and saw the
    // object's foot (the stop is at the rest gap now: the floor beside it is what the sweep from there certifies); the object_giveup-th stop at the
    // same place, within object_r_m, gives up the frontier that sent the rover to it (the frontier near it is looked at from here, and was not
    // there to be found).
    bool object_again = false;
    if (cfg_.camera_range && cfg_.camera.near_approach && cfg_.object_giveup > 0) {
      const double fx = pose_.x + ux * (cam_range_m + cfg_.camera.lens_ahead_m), fy = pose_.y + uy * (cam_range_m + cfg_.camera.lens_ahead_m);
      std::size_t k = 0;
      for (; k < n_objs_; ++k)
        if (std::hypot(objs_[k].x - fx, objs_[k].y - fy) <= cfg_.object_r_m) break;
      if (k == n_objs_ && n_objs_ < kMaxObjs) {
        objs_[n_objs_].x = static_cast<float>(fx);
        objs_[n_objs_].y = static_cast<float>(fy);
        objs_[n_objs_].n = 0;
        ++n_objs_;
      }
      if (k < n_objs_ && ++objs_[k].n >= cfg_.object_giveup) {
        object_again = true;
        ++stats_.object_giveups;
      }
    }
    if ((++range_in_row_ >= 2 || object_again) && have_target_ && n_ex_ < kMaxExhausted) {
      Wedge w;
      w.x = static_cast<float>(target_x_);
      w.y = static_cast<float>(target_y_);
      w.r = static_cast<float>(cfg_.look_r_m);
      w.heading = 0;
      w.half_angle = static_cast<float>(kPi);
      exhausted_[n_ex_++] = w;
      ++stats_.giveups;
      note(cfg_.camera_range ? "explore: stopped by the camera again on the way to the same frontier: giving that frontier up"
                             : "explore: stopped by the sonar again on the way to the same frontier: giving that frontier up");
    }
    have_target_ = false;
  }

  // The back-off holds the heading the rover had when it began, with the same kind of loop as a leg's: proportional on the
  // heading error, damped on the gyro's turn rate, clamped to max_turn_rate (the forward gains; the rig has not shown they need
  // to differ in reverse). The trim for the weak wheel is applied with the sign that is right for reverse, and is not learned
  // here (the back-off is too short to learn from). Why that sign: roverd's mix is left = linear - angular, right = linear +
  // angular (roverd/src/protocol.cpp), so a positive angular raises the right wheel's PWM. Going forward at equal levels the
  // left wheel's greater thrust turns the rover right, and the trim is positive: it raises the right wheel's PWM and turns
  // left against it. Going backward both wheels are driven at the same negative level and the same greater left thrust turns
  // the rover LEFT (the fitted plant of test_wheels.hpp and the 2026-12-07 pulses agree: every reverse pulse turns left), so
  // the correction must push RIGHT: the right wheel's PWM must go further down, which a negative angular does. With the linear
  // level signed, trim * linear is negative in reverse and positive forward, and the one formula holds both ways.
  void backoff(std::int64_t now) {
    if (hold_until_ != 0) {
      if (now < hold_until_) {
        set_cmd(0, 0, 0);
        return;
      }
      hold_until_ = 0;
      t_phase_ = now;  // the back-off proper starts here
    }
    // The heading held is the one at the back-off's first tick; a fresh back-off carries a fresh t_phase_ (set by whoever
    // began it), so the capture re-arms by itself. While the gyro is away the wheels are held and t_phase_ is pushed on with
    // the clock (gyro_gate): the rover is at rest then, and the heading is re-read at the tick the hold ends, which is the
    // one the back-off goes on from.
    if (bo_t_ != t_phase_) {
      bo_t_ = t_phase_;
      bo_hdg_ = wrap(pose_.heading);
      if (bo_mark_pending_) {  // where this back-off began: what it moved is measured from here
        bo_mark_pending_ = false;
        bo_x0_ = pose_.x;
        bo_y0_ = pose_.y;
        bo_h0_ = pose_.heading;
      }
    }
    const double herr = wrap(bo_hdg_ - pose_.heading);
    const double omega = clampd(cfg_.kp_heading * herr - cfg_.kd_heading * pose_.w, -cfg_.max_turn_rate, cfg_.max_turn_rate);
    // The level of the back-off: backoff_level, or the harder one of a second try after a tilt (bo_level_, bo_len_s_, set by give_up_here / tilt_retry).
    if (tilt_wait_t_ != 0) {  // the first back-off of a tilt stop is over: the body is given tilt_settle_s to come back to level (the unit clears after 0.5 s under 3 degrees)
      set_cmd(0, 0, 0);
      if (!(pose_.flags & kFlagTilted)) {
        note("explore: tilted: back near level after the back-off (%.0f)", static_cast<double>(tilt_tries_));
        tilt_wait_t_ = 0;
        tilt_pending_ = false;
      } else if (since(now, tilt_wait_t_) >= cfg_.tilt_settle_s) {
        tilt_wait_t_ = 0;
        if (tilt_tries_ < cfg_.tilt_retries) {
          ++tilt_tries_;
          ++stats_.tilt_retries;
          bo_level_ = cfg_.tilt_retry_level;
          bo_len_s_ = cfg_.tilt_retry_s;
          t_phase_ = now;
          bo_t_ = 0;
          note("explore: tilted: still tilted after the back-off: backing off once more, harder (level %.2f)", bo_level_);
        } else {
          tilt_pending_ = false;
          return begin_finish(now, "tilted: the body is still tilted after backing off twice: it is on something it cannot leave, a person is needed");
        }
      }
      if (tilt_wait_t_ != 0) return;
      if (!tilt_pending_) return backoff_over(now);
    }
    const double level = bo_level_ > 0 ? bo_level_ : cfg_.backoff_level;
    double len_s = bo_len_s_ > 0 ? bo_len_s_ : cfg_.backoff_s;
    if (bo_stage_ == 2) {
      // The turned back-off: no heading hold; a bias on one wheel for contact_turn_s, then on the other (the right wheel, the draggy one, gets the extra first:
      // the mix is left = linear - angular, right = linear + angular, so a negative angular drives the right wheel harder in reverse).
      len_s = 2.0 * cfg_.contact_turn_s;
      const double side = since(now, t_phase_) < cfg_.contact_turn_s ? -1.0 : 1.0;
      set_cmd(-level, side * cfg_.contact_turn_bias + trim_ * (-level), 0);
    } else {
      set_cmd(-level, rate_level(omega) + trim_ * (-level), 0);
    }
    if (since(now, t_phase_) >= len_s) {
      set_cmd(0, 0, 0);
      if (tilt_pending_ && (pose_.flags & kFlagTilted)) {  // (a retry that is over: wait again for the unit to clear)
        tilt_wait_t_ = now;
        return;
      }
      tilt_pending_ = false;
      return backoff_over(now);
    }
  }

  // A back-off is over. After a contact stop it is measured (cfg_.contact_*): the pose over its own time and the gyro's turn. Not freed: the stronger one,
  // then the turned one, then the run ends. Freed (or not a contact stop): after_backoff().
  void backoff_over(std::int64_t now) {
    const double moved = std::hypot(pose_.x - bo_x0_, pose_.y - bo_y0_);
    const double turned = std::fabs(wrap(pose_.heading - bo_h0_)) * 180.0 / kPi;
    const bool freed = moved >= cfg_.contact_moved_m || turned >= cfg_.contact_turned_deg;
    if (freed) push_mark_held_ = false;  // (home_push_again: the mark held back is dropped)
    if (!contact_ || !cfg_.contact_escalate) return after_backoff(now);  // (without the escalation a mark still held is made in begin_station)
    if (freed) {
      if (bo_stage_ > 0) {
        char f[200];
        std::snprintf(f, sizeof f, "explore: contact: the %s back-off freed the rover (moved %.1f cm, turned %.1f deg)", bo_stage_ == 1 ? "stronger" : "turned", moved * 100.0, turned);
        sink_->log(f);
      }
      return after_backoff(now);
    }
    char b[300];
    if (bo_stage_ >= 2) {
      ++stats_.contact_pinned;
      return begin_finish(now, "pinned: back-off did not free the rover (a stronger and a turned back-off did not move it either): a person is needed");
    }
    ++bo_stage_;
    if (bo_stage_ == 1) {
      ++stats_.contact_strong;
      bo_level_ = cfg_.contact_strong_level;
      bo_len_s_ = cfg_.contact_strong_s;
    } else {
      ++stats_.contact_turned;
      bo_level_ = cfg_.contact_turn_level;
      bo_len_s_ = 2.0 * cfg_.contact_turn_s;
    }
    std::snprintf(b, sizeof b, "explore: contact: the back-off moved the rover %.1f cm and turned it %.1f deg (under %.0f cm and %.0f deg): still pinned: %s", moved * 100.0,
                  turned, cfg_.contact_moved_m * 100.0, cfg_.contact_turned_deg,
                  bo_stage_ == 1 ? "backing off once more, harder" : "backing off once more, swinging the tail each way");
    sink_->log(b);
    t_phase_ = now;
    bo_t_ = 0;
    bo_mark_pending_ = true;
  }

  // The back-off is over (and, after a tilt, the body is back near level): the old tail of backoff().
  void after_backoff(std::int64_t now) {
    bo_level_ = bo_len_s_ = 0;
    contact_ = false;
    bo_stage_ = 0;
    tilt_tries_ = 0;
    tilt_wait_t_ = 0;
    tilt_pending_ = false;
    {
      if (backing_from_lost_) {  // not a leg that failed: look again from here
        backing_from_lost_ = false;
        return begin_station(now, true);
      }
      // A camera stop is the camera doing its work (a wall is where it is, and the frontier near it is given up on the second one), not a
      // leg that could not be driven: it does not count toward "no leg could be driven" (the baseline's seed 3 ended so, 5 of its 6 on camera stops).
      if (range_backoff_ && cfg_.camera_range && !cfg_.camera_stops_abort) {
        ++stats_.camera_stops_not_aborted;
      } else {
        ++aborted_in_row_;
        if (aborted_in_row_ >= cfg_.max_aborted_legs) return blocked_verdict(now);
      }
      range_backoff_ = false;
      begin_station(now, false);
    }
  }

  static constexpr std::size_t kMaxNoGo = 64, kMaxExhausted = 128;

  ExploreConfig cfg_;
  ExploreSink* sink_;
  ClockFn clock_ = nullptr;
  std::unique_ptr<GridPlanner> planner_;
  std::size_t max_cells_ = 0;

  // inputs
  ExplorePose pose_;
  bool have_pose_ = false;
  std::int64_t pose_rx_ = 0;
  bool have_state_ = false;
  std::int64_t state_rx_ = 0;
  bool have_range_ = false;
  double range_cm_ = 0;
  double pan_applied_ = 0;
  double pack_v_ = 11.0;
  explore_wire::StateStatusIn status_;
  bool have_cs_ = false, cs_new_ = false;
  explore_wire::ControlStateIn cs_;
  std::int64_t cs_rx_ = 0;
  bool stop_event_ = false, homed_event_ = false, home_failed_ = false;

  // run
  Phase phase_ = Phase::kWaiting;
  bool started_ = false, holding_ = false, explored_ = false;
  std::int64_t t_start_ = 0, t_phase_ = 0, last_intent_ = 0, unfit_since_ = 0, lost_since_ = 0;
  char reason_[340] = "";
  int fin_step_ = 0;
  bool lost_mode_ = false;
  bool blind_ = false;
  int blind_legs_ = 0;
  int lost_goto_n_ = 0;
  double lost_goto_x_ = 0, lost_goto_y_ = 0;
  static constexpr std::size_t kMaxLostHdg = 12;  // (each covers lost_leg_heading_deg either side: twelve are the whole turn at 30)
  int lost_leg_n_ = 0;                            // exploring: legs VISION_LOST has stopped within lost_leg_place_m of the first one's place ...
  double lost_leg_x_ = 0, lost_leg_y_ = 0;        // ... which was here ...
  double lost_hdg_[kMaxLostHdg] = {};             // ... and the headings no leg goes to from there any more
  std::size_t n_lost_hdg_ = 0, n_early_hdg_ = 0;  // (the first n_early_hdg_ are the stops' before the giveup-th)
  bool still_only_ = false;   // exploring: VISION_LOST stopped a leg at this place, and only standing still has cleared it ...
  StillView swept_;           // ... and what this station's frames say of the next one
  int still_steps_ = 0, step_dir_ = 1;            // still_step's short turns at this place, and which way they go (1 left, -1 right)
  int still_dir_ = 0;                             // the side of the leg refused last on this station's sweep (0: none)
  bool still_turn_ = false;                       // one is under way
  bool first_leg_done_ = false;
  int lost_backoffs_ = 0;
  int lost_resweeps_ = 0;
  bool backing_from_lost_ = false;
  bool uncertain_noted_ = false;
  using SeenPlace = LookPlace;  // (the revisit rule reads x and y; the match look all of it)
  static constexpr std::size_t kMaxSeen = 128;
  SeenPlace seen_[kMaxSeen] = {};
  std::size_t n_seen_ = 0;
  // The match look (ExploreConfig::match_look): the station being made is a look (begin_station marks its place, post does not make a look due after it);
  // a look is due after the full sweep of a station that was entered in seen_; stations since the last look.
  bool look_turn_ = false, look_ok_ = false, look_due_ = false;
  int stations_since_look_ = 1 << 20;
  bool revisiting_ = false, revisit_arrived_ = false;
  double revisit_x_ = 0, revisit_y_ = 0;
  int revisit_tries_used_ = 0;
  double cmd_lin_ = 0, cmd_ang_ = 0, cmd_pan_ = 0;
  ExploreStats stats_;

  // where next, and who says (decide(), choose())
  std::unique_ptr<ViewGainEstimator> view_;
  FrontRec fr_[kMaxFront];
  std::size_t n_fr_ = 0;
  std::uint32_t next_fid_ = 1;
  Cand cands_[kMaxCands];
  int n_cands_ = 0, own_ = -1;
  std::uint64_t decision_n_ = 0, offer_n_ = 0;
  ExploreOffer offer_;
  double wait_cur_s_ = 0, offer_t_run_ = 0;
  ChoiceState choice_state_ = ChoiceState::kNone;
  ChoiceIn choice_in_;
  int choice_cand_ = -1;
  bool director_heard_ = false;  // a choice of any kind has arrived in this run
  bool pinned_ = false;          // the frontier chosen is kept when the plan is made again on the way (try_roll)
  int cur_rec_ = -1;             // fr_ of the frontier the leg in hand is for
  bool leg_stop_counted_ = false;
  ChoiceRecord last_choice_;

  // the plan
  NoGo nogo_[kMaxNoGo];
  std::size_t n_nogo_ = 0;
  Wedge exhausted_[kMaxExhausted];
  std::size_t n_ex_ = 0;
  bool inside_noted_ = false;  // said once that the rover stood inside an off-limits rectangle
  bool have_target_ = false;
  double target_x_ = 0, target_y_ = 0;
  Leg leg_;
  double leg_sx_ = 0, leg_sy_ = 0, leg_hdg_ = 0, leg_len_ = 0;
  int aborted_in_row_ = 0;
  int range_in_row_ = 0;  // sonar stops since a leg was last driven to its end
  bool look_station_ = false;    // the station in progress is for looking at a frontier the rover has faced (a narrow sweep)
  std::int64_t roll_t_ = 0;     // when a rolling plan was last tried
  bool range_backoff_ = false;  // the back-off in progress follows a camera stop (not a STUCK or a hit)
  bool fwd_station_ = false;     // the station in progress is a forward look (no sweep)
  int fwd_in_row_ = 0;           // forward looks since the head last swept
  int passes_ = 0;               // retry passes made (ExploreConfig::retry_passes)
  bool quick_stop_ = false;      // the station in progress follows a start stop: no sweep, no forward-look bookkeeping
  int looks_done_ = 0;           // second looks made (ExploreConfig::second_looks)
  bool nogo_range_[kMaxNoGo] = {};  // nogo_[k] was marked by a camera or sonar stop (not by STUCK): a second look forgets those
  bool nogo_cam_[kMaxNoGo] = {};    // ... by the camera (a camera stop, a refusal in the camera mode, a carried face): a frame can lift it (rover-bot#159)
  int nogo_contra_[kMaxNoGo] = {};  // ... contradicting frames in a row so far
  std::uint32_t nogo_face_[kMaxNoGo] = {};  // ... the face it is (faces_; 0: none): it is lifted with the face
  // The no-floor faces of this map (ExploreConfig::carry_faces): this run's and those it was started with, oldest first.
  static constexpr std::size_t kMaxFaces = 32;
  NoGo faces_[kMaxFaces];
  std::uint32_t face_id_[kMaxFaces] = {};
  int face_contra_[kMaxFaces] = {};
  std::size_t n_faces_ = 0;
  std::uint32_t next_face_ = 1;
  std::int64_t station_t_ = 0;   // when the last full station began (settle), and where: a start stop is quick only when it is a recent one
  double station_x_ = 0, station_y_ = 0;
  bool have_station_ = false;
  // The last stop's reading (the trace and the log: docs/2026-12-09-camera-stops-real.md): which sensor, what it said, the stop distance in force.
  const char* stop_by_ = "";
  // the tilt backstop and the push stop
  std::uint64_t tilt_seen_ = 0;       // the watch's trips already dealt with
  bool tilt_init_ = false;
  bool tilt_pending_ = false;         // a tilt stop's back-off is in progress and the body may still be tilted
  int tilt_tries_ = 0;                // the harder back-offs made after this stop
  std::int64_t tilt_wait_t_ = 0;      // when the first back-off ended with the body still tilted (0: not waiting)
  double bo_level_ = 0, bo_len_s_ = 0;  // this back-off's own level and length (0: the configured)
  bool contact_ = false;                // the back-off in progress follows a contact stop (push or tilt): it is measured (backoff_over)
  int bo_stage_ = 0;                    // 0 the first back-off, 1 the stronger, 2 the turned
  bool bo_mark_pending_ = false;        // the next back-off tick records where it began
  double bo_x0_ = 0, bo_y0_ = 0, bo_h0_ = 0;
  double stall_mark_x_ = 0, stall_mark_y_ = 0;  // the push stop: where the rover was when it last made stall_mark_m of new ground
  std::int64_t stall_mark_t_ = 0;               // ... and when (0: the leg has not begun)
  bool stall_noted_ = false;
  double stop_cam_m_ = 0, stop_bearing_deg_ = 0, stop_need_m_ = 0, stop_along_m_ = 0, stop_v_ = 0;
  std::int64_t stop_frame_ns_ = 0;
  int stop_frames_ = 0;
  std::uint64_t stop_n_ = 0;
  CameraStopNote camera_note_;     // for the camera view (camera_view.hpp): the rule's numbers and the words of its last stop
  int looks_in_row_ = 0;  // camera mode: "looking at the frontier from here" since a leg was last planned

  // turning
  double turn_target_ = 0;
  std::int64_t t_settle_ = 0;
  int turn_step_ = 0, turn_tries_ = 0;
  After after_ = After::kDrive;
  double coast_tau_;               // seconds: the angle a pivot goes on turning after the cut, over its turn rate at the cut (learned)
  bool cut_pending_ = false;       // a pivot was cut and its coast has not been read yet
  double cut_heading_ = 0, cut_rate_ = 0;

  // steering
  double trim_;                    // angular level per unit of linear level for the weak wheel (learned, kept from leg to leg)
  std::int64_t trim_t_ = 0;        // the last time the trim was updated
  std::int64_t drive_t0_ = 0;      // when the drive of this leg began
  std::int64_t bo_t_ = 0;          // the back-off's t_phase_ the heading held was captured at (a fresh back-off: a fresh t_phase_)
  double bo_hdg_ = 0;              // the heading the back-off holds (the one at its first tick, or at the gyro hold's end)
  std::int64_t fast_t_ = 0;       // the last pose frame of this leg at a speed over hit_fast_mps, the third in a row or later (0: none yet)
  int fast_run_ = 0;
  std::int64_t still_t_ = 0;       // since when the pose frames say the speed is under move_v_mps (0: they do not)
  double last_drive_lin_ = 0;      // the linear level of the last drive command (before the breakaway's raise)
  std::int64_t echo_t_ = 0;        // the last State with an echo ahead (head centred); with the camera as the sensor, the last frame that vouched
  // the camera as the range sensor (cfg_.camera_range)
  CameraRangeIn cam_;              // the last frame it was given (its status text is not kept: cam_used_)
  bool cam_used_ = false, have_cam_ = false, cam_vouch_pending_ = false, cam_answered_ever_ = false, cam_vouch_last_ = false;
  bool cam_nofloor_ = false;       // the last frame: sharp, but its model does not describe the floor (no floor in the picture)
  int nofloor_streak_ = 0;         // such frames in a row on this leg (a frame the follower followed, or one that is blurred, does not count either way: only "used" resets)
  bool nofloor_stop_ = false;      // the stop being made is for them
  std::int64_t cam_rx_ = 0;
  int seam_in_row_ = 0;
  // The creeping probe.
  bool probe_q_ = false;                 // the last `frames` frames with a foot in the corridor: seam_probe_qualifies() on each
  int probe_q_run_ = 0;                  // how many frames with a foot in the corridor in a row have qualified, none more than qual_age_s after the one before
                                         // (it carries into a new leg: the frames at the station facing the leg count; probe_q_ itself waits for a frame of this leg)
  std::int64_t probe_q_t_ = 0, probe_q_frame_ns_ = 0;
  int probe_q_bands_ = 0;
  double probe_q_range_ = 0;
  bool probe_active_ = false, probe_moved_ = false;
  double probe_along0_ = 0, probe_prog_ = 0;  // along the leg where it began; the furthest along it has been (1 cm steps)
  std::int64_t probe_prog_t_ = 0;
  struct ProbePlace {
    float x = 0, y = 0;
  };
  // The creeping first leg (try_start_creep; its contact watch is the probe's: probe_moved_, probe_prog_).
  static constexpr std::size_t kMaxCreeps = 8;
  StartCreepTry creeps_[kMaxCreeps];  // every one begun in this run: where, and which way
  std::size_t n_creeps_ = 0;
  bool left_start_ = false;    // a plan of this run was made farther than near_start_m from the map's start
  bool creep_leg_ = false;     // the leg being turned to or driven is one
  bool creep_looked_ = false;  // ... and the camera has answered for its way: the wheels may turn
  int creep_seen_ = 0;         // ... the frames in a row that did, none with something on the picture's bottom row
  static constexpr std::size_t kMaxProbes = 32;
  ProbePlace probed_[kMaxProbes];
  std::size_t n_probed_ = 0;
  std::int64_t seam_t_ = 0; // when a used frame last said the corridor ends at a seam (0: never)
  std::uint64_t cam_judged_seq_ = 0;  // the frame whose range was last counted toward a stop
  // the time-of-flight sensor (cfg_.tof_range)
  TofRangeIn tof_;
  bool have_tof_ = false, range_from_tof_ = false;
  double tof_period_s_ = 0.067;  // the frames' period as seen (starts at 15 Hz)
  std::int64_t tof_rx_ = 0;
  std::uint64_t tof_judged_seq_ = 0;
  int tof_count_ = 0;
  TofProbeSight tof_sight_;          // what the leg's frames saw of the way, for the probe (tof_probe.hpp)
  std::uint64_t tof_sight_seq_ = 0;
  double probe_reach_g_ = 0;         // the probe's reach (its end's front plus the rest gap), along the leg
  static constexpr double kProbeFootErrM = 0.10;  // the camera's foot error inside 1 m: the sensor's sweep must start this far short of it
  static constexpr double kProbeSeamHalfM = 0.15;  // the probe's own seam: the remembered foot, its error and a cell (0.05 m) either side
  bool probe_seam_ = false;  // the probe was begun with the sensor and a measured foot remembered: its length is from the foot, its own seam is skipped
  double probe_seam_s_ = 0;  // ... the foot, along the leg (the front's s at which the body would touch it)

  // The sensor sees the camera's foot as an obstacle of its own (tof_stop.hpp "who certifies what"): the camera's stop is then the sensor's.
  bool tof_takes_over_foot(std::int64_t now) const {
    return cfg_.tof_range && have_tof_ && tof_age_s(now) <= cfg_.tof.fresh_s && tof_corroborates(cfg_.tof, tof_, cam_.range_m);
  }
  double vouch_along_ = 0;         // the leg's progress (m) when a frame last vouched for the way
  bool camera_config_ok_ = true;
  struct ObjStop {
    float x = 0, y = 0;
    int n = 0;
  };
  static constexpr std::size_t kMaxObjs = 32;
  ObjStop objs_[kMaxObjs];  // the objects (feet) the camera stopped legs at, and how many times (ExploreConfig::object_giveup)
  std::size_t n_objs_ = 0;
  std::int64_t hold_until_ = 0;    // a camera stop of the close approach holds still until then, before the back-off
  ApproachMemory mem_;           // the close approach: what the camera certified on this leg, and the nearest foot (camera_stop.hpp)
  AlongHistory along_hist_;        // the leg's progress over the last second, to place a frame where the body was when it was taken

  // driving
  std::int64_t drive_ref_t_ = 0, corridor_t_ = 0, stuck_since_ = 0;
  double drive_ref_prog_ = 0;
  int stop_count_ = 0;

  // the breakaway controller (shape()), and what feeds it
  Breakaway ba_;
  double cap_fwd_ = 0.73;
  int mv_frames_[kMoveKinds] = {0, 0, 0, 0};  // consecutive pose frames seen moving, per kind
  std::int64_t ba_last_ = 0;
  double out_lin_ = 0, out_ang_ = 0;           // what goes out: the level asked with the controller's raise
  std::int64_t gyro_t_ = 0;
  GyroWatch gyro_;
  int gyro_good_frames_ = 0;
  bool gyro_held_ = false;
  double gyro_held_s_ = 0;
  bool at_cap_ = false, boosted_ = false;

  // go to a pose, go home
  std::uint32_t stage_bad_ = 0;
  double stage_x_ = 0, stage_y_ = 0;
  bool stage_valid_ = false;
  int park_tries_ = 0;
  // the pose's scale from the home fixes (note_pose_scale)
  double final_scale_ = 1.0, servo_r0_ = 0;  // the final leg: the pose's scale it is driven by, and the marker's range when it began
  // ... the scale a stall goes back to (the one it began with, then the last measured over travel the stall check passed), the pose's travel at which
  // the scale's measure began (0, or the last stall), the travel and range of the last stretch looked at for a stall (home_servo_stall_share), and the leg's length as the servo last set it (0: not yet)
  double good_scale_ = 1.0, servo_a0_ = 0, stall_a_ = 0, stall_r_ = 0, servo_len_ = 0;
  std::array<std::pair<double, double>, 32> stall_hist_{};  // home_stall_sliding: the (travel, range) of the finds the stall check can still look back to
  int stall_hist_n_ = 0;
  std::array<std::pair<double, double>, 32> scale_hist_{};  // home_stall_restore_m: (travel, scale) of the leg's scale changes (scale_change)
  int scale_hist_n_ = 0;
  bool servo_slide_ = false;  // after a stall: the scale's measure begins at the latest find until the range closes again (final_servo)
  // ... where it began and the marker it aimed at (the park's check: home_park_off_m), and the stalls counted before it
  double final_sx_ = 0, final_sy_ = 0, final_mx_ = 0, final_my_ = 0;
  double servo_r_ = 0;  // ... the range of its latest find (home_park_closed_m)
  bool have_follow_ = false, follow_noted_ = false;  // ... and where that find put the triangle (home_foot_follow)
  double follow_x_ = 0, follow_y_ = 0;
  std::uint64_t stalls0_ = 0;
  bool park_check_ = false;
  bool scale_ref_set_ = false, fix_wait_ = false;
  double scale_ref_x_ = 0, scale_ref_y_ = 0, fix_old_x_ = 0, fix_old_y_ = 0, scale_path_ = 0, scale_est_ = 0, scale_true_ = 0;
  int stage_last_i_ = -1, stage_fail_ = 0;
  std::uint64_t stage_stops_seen_ = 0;
  bool already_home_ = false;               // the run began with the rover on the marker by the pose (home_already_m): nothing driven (home_approach)
  bool glimpse_leg_ = false;  // the leg in progress carries the rover nearer to a glimpse of the triangle, to stare at it from there (home_glimpse_near_m)
  bool goto_on_ = false, home_ = false, final_leg_ = false, near_looked_ = false, near_search_ = false, home_not_seen_ = false, park_pivoted_ = false, arrived_ = false;
  bool have_sight_ = false, sight_folded_ = false;  // (folded: fold_point turned the newest one's point by a third)
  HomePhase hp_ = HomePhase::kApproach;
  HomeSighting sight_, glimpse_;
  bool have_glimpse_ = false;
  std::int64_t glimpse_rx_ = 0, glimpse_acted_t_ = 0;
  std::int64_t sight_rx_ = 0, sight_seen_t_ = 0, hp_t_ = 0, home_t0_ = 0, search_t0_ = 0;
  int search_step_ = 0, final_tries_ = 0, final_back_ = 0;  // final_back_: the tries given back in this go-home run (home_final_back_max)
  bool final_demoted_ = false;
  std::uint64_t final_stops_ = 0;  // the range stops there were when the last final leg began
  // home_push_again: the one push stop of this go-home run that may hold its mark back has been had; a mark is held back now, and where it would be.
  bool push_again_used_ = false, push_mark_held_ = false;
  double held_x_ = 0, held_y_ = 0, held_h_ = 0;
  double limit_s_ = 600, path_limit_m_ = 40, goal_x_ = 0, goal_y_ = 0, final_blind_m_ = 0;
  char explore_reason_[160] = "";
  // the retrace (retrace_step): the plan over the driven path, where it has got to, and what became of its legs
  enum class RtState : std::uint8_t { kNone, kActive, kOff };
  std::unique_ptr<Retrace<kTrailCapacity>> retrace_;
  const Trail<kTrailCapacity>* trail_ = nullptr;
  const TileGrid* plan_grid_ = nullptr;     // the grid of the last plan_place (valid within the tick that planned)
  double plan_near_m_ = 0;
  char refused_text_[200] = "";             // why the last plan had no leg the map allows (finish_no_way says it); empty: it had
  int goto_leg_n_ = 0;                     // goto legs begun in a row from one place at one heading (act_on_plan's guard)
  double goto_leg_x_ = 0, goto_leg_y_ = 0, goto_leg_h_ = 0;
  double rt_leg_sx_ = 0, rt_leg_sy_ = 0;    // where the open retrace leg began
  RtState rt_state_ = RtState::kNone;
  std::size_t rt_i_ = 0;                    // the waypoint the next leg goes to
  bool retrace_leg_ = false;                // the leg being driven follows the driven path inside its corridor (begin_drive: the floor is certified)
  bool rt_leg_open_ = false;                // a retrace leg was begun and its end not yet judged
  double rt_leg_x_ = 0, rt_leg_y_ = 0;      // ... its end
  std::uint64_t rt_stops_ = 0;              // the stop counters' sum when it began
  int rt_blocks_ = 0, rt_blocks_total_ = 0; // legs that were stopped at (rt_block_x_, rt_block_y_): in a row at one place, and in all
  double rt_block_x_ = 0, rt_block_y_ = 0;
  int rt_replans_ = 0;
  bool rt_fell_back_ = false;               // the planner took over from where the retrace was blocked (the end text says so)
  double rt_fb_x_ = 0, rt_fb_y_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_EXPLORER_HPP
