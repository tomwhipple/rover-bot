// pi/slam/breakaway.hpp: enough power to start moving. On carpet the rover does not move at a low drive level; this
// controller raises the level while a move is asked for and the rover is not moving, remembers per kind of move the
// level at which it broke away, and starts there next time. Header-only, no allocation, no exceptions, no undefined
// behaviour on any input (NaN and infinities included).
//
// A drive is a run of consecutive ticks of the same kind with something asked for; a tick that asks for nothing (or a
// different kind) ends it. Only the floors outlive a drive: the timers, the raise and the blocked flag are the drive's
// own. The floor is learned once per drive, at its first moving tick.
//
// Where the rules leave room, the reading is the one that is safest for the robot (never more power than the rules
// clearly allow, never stuck without saying so):
//  * The floor a drive works with is the one it started with. The floor learned (or relaxed) in a drive, or set by
//    set_floor() during it, takes effect from the next drive, so the level applied never jumps under the rover. The
//    base is max(asked, that floor) on every tick, so a rise in `asked` mid-drive is never ignored (the level is
//    never below `asked`) and a fall in it does not take the floor away.
//  * A base above the cap is brought down to the cap. At or above the cap (1e-5 of it) `asked` passes through and
//    nothing is added; blocked() still counts there.
//  * blocked() means "still and at the limit now, for blocked_s": a still tick that is not at the limit (what is asked
//    for fell, so there is room to raise again) restarts the count and clears the flag, besides motion and the end of
//    the drive. A flag that stayed up while the level was still being raised would hide a rover that is not stuck.
//  * The raise earned at the last moving tick is kept when the motion is lost again (the drive resumes from the level
//    it had, no second learning), but it is never above the room that is left to the cap, so a later, higher `asked`
//    cannot take the level over the cap.
//  * "Still for less than wait_s in total" at the first moving tick is the stillness of the drive up to that tick:
//    everything before its first motion, this tick's own dt (it is a moving tick) not included.
//  * A NaN or infinite `asked`, like one <= 0, asks for nothing; so does a MoveKind that is none of the four. An
//    unknown kind reads as floor 0 and set_floor() ignores it.
//  * Floors are always within 0..cap; set_floor() with NaN sets 0. The parameters are brought to usable values when
//    the controller is made (a non-finite or negative value takes its default; step_s and blocked_s are at least
//    1 ms), so that the arithmetic below cannot divide by zero.
//  * The timers are doubles: a float sum of 0.02 s ticks drifts by more than the 1e-5 tolerance within the few
//    seconds a full ladder of raises takes, and one raise more or fewer than the rule says would follow.
#ifndef ROVER_SLAM_BREAKAWAY_HPP
#define ROVER_SLAM_BREAKAWAY_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace rover {
namespace slam {

enum class MoveKind : std::uint8_t { kForward = 0, kReverse = 1, kPivotLeft = 2, kPivotRight = 3 };
constexpr std::size_t kMoveKinds = 4;

struct BreakawayParams {
  float wait_s = 0.40f;     // still for this long at a level before the first raise
  float step_s = 0.20f;     // then one more raise every step_s
  float step = 0.05f;       // size of a raise
  float cap[kMoveKinds] = {0.80f, 0.80f, 0.55f, 0.55f};  // raises never take the level above this
  float learn = 0.5f;       // weight of a new breakaway level in the remembered floor
  float relax = 0.02f;      // the floor sinks by this after a start that moved at once at the floor
  float blocked_s = 1.0f;   // at the limit and still for this long: blocked
};

class Breakaway {
 public:
  explicit Breakaway(const BreakawayParams& p = BreakawayParams()) : p_(sane(p)) {}

  // One control tick. asked: the level the caller wants, a magnitude 0..1. moving: whether the rover is seen to move
  // in this kind of move. dt_s: time since the last tick. Returns the level to apply (a magnitude).
  float tick(MoveKind kind, float asked, bool moving, float dt_s) {
    // A tick that asks for nothing ends the drive: <= 0, NaN (`!(x > 0)` is true for one), infinite, unknown kind.
    const std::size_t k = static_cast<std::size_t>(kind);
    if (!(asked > 0.0f) || !std::isfinite(asked) || k >= kMoveKinds) {
      end_drive();
      return 0.0f;
    }
    // A different kind is a new drive: its own timers and its own raise from here on.
    if (!active_ || k != kind_) start_drive(k);
    const float cap = p_.cap[k];

    // 1. A dt that is not a time counts as none; a very long gap counts as half a second, not as a whole raise.
    double dt = 0.0;
    if (std::isfinite(dt_s) && dt_s > 0.0f) dt = dt_s < kMaxDt_s ? static_cast<double>(dt_s) : kMaxDt_s;

    // 2. The base is what is asked for, or the floor the drive started with where that is higher, never above the
    // cap. At or above the cap there is nothing to raise into and the level is passed through as it stands.
    const bool over = asked >= cap - kTol;
    float base = asked > start_floor_ ? asked : start_floor_;
    float room = 0.0f;
    if (!over) {
      if (base > cap) base = cap;
      room = cap - base;
    }

    // 3. Still: this tick's dt counts as stillness. The raise is what the stillness has earned on top of the one kept
    // from the last moving tick, never above the room to the cap. On a moving tick it is what the stillness had
    // earned when the rover moved (this tick's dt is not in it).
    if (!moving) t_still_ += dt;
    float boost = over ? 0.0f : raise_of(t_still_, room);

    if (moving) {
      // 4. The first moving tick of a drive is where the floor learns what it took to break away.
      if (!learned_) {
        learned_ = true;
        if (boost > kTol) {
          const float level = base + boost;
          const float old = floor_[k];
          floor_[k] = clamp_floor(old < kTol ? level : old + p_.learn * (level - old), cap);
        } else if (floor_[k] > asked + kTol && t_still_ < p_.wait_s - kTol) {
          // It moved at once at the floor: that floor was a little too high, let it sink.
          floor_[k] = clamp_floor(floor_[k] - p_.relax, cap);
        }
      }
      boost_ = boost;  // the raise is kept: a loss of motion resumes from here, not from zero
      t_still_ = 0.0;
      t_limit_ = 0.0;
      blocked_ = false;
    } else if (boost >= room - kTol) {
      // 5. At the limit and still: count the time, and say so once it is long enough.
      t_limit_ += dt;
      if (t_limit_ >= p_.blocked_s - kTol) blocked_ = true;
    } else {
      // Still, and no longer at the limit (what is asked for fell, so there is room again): not blocked.
      t_limit_ = 0.0;
      blocked_ = false;
    }

    // 6. What to apply.
    return over ? asked : base + boost;
  }

  // At the limit, still, for blocked_s; cleared by motion, by asked == 0 and by a new kind.
  bool blocked() const { return blocked_; }

  // The remembered floor, 0 when there is none yet (and for a kind that does not exist).
  float floor_of(MoveKind kind) const {
    const std::size_t k = static_cast<std::size_t>(kind);
    return k < kMoveKinds ? floor_[k] : 0.0f;
  }

  // Restore a saved floor (clamped to 0..cap of that kind, NaN reads 0). Takes effect from the next drive.
  void set_floor(MoveKind kind, float level) {
    const std::size_t k = static_cast<std::size_t>(kind);
    if (k < kMoveKinds) floor_[k] = clamp_floor(level, p_.cap[k]);
  }

  // Forget floors and state.
  void reset() {
    for (std::size_t k = 0; k < kMoveKinds; ++k) floor_[k] = 0.0f;
    end_drive();
  }

 private:
  // Where two levels are compared as equal (a step of 0.05 in a float does not decide a case), and the longest
  // dt that counts as a time.
  static constexpr float kTol = 1e-5f;
  static constexpr double kMaxDt_s = 0.5;

  static float clamp_floor(float level, float cap) {
    if (!(level > 0.0f)) return 0.0f;  // also NaN
    return level > cap ? cap : level;
  }

  static float or_default(float v, float lo, float def) { return (std::isfinite(v) && v >= lo) ? v : def; }

  static BreakawayParams sane(BreakawayParams p) {
    const BreakawayParams d;
    p.wait_s = or_default(p.wait_s, 0.0f, d.wait_s);
    p.step_s = or_default(p.step_s, 0.001f, d.step_s);
    p.step = or_default(p.step, 0.0f, d.step);
    for (std::size_t k = 0; k < kMoveKinds; ++k) p.cap[k] = or_default(p.cap[k], 0.0f, d.cap[k]);
    p.learn = or_default(p.learn, 0.0f, d.learn);
    if (p.learn > 1.0f) p.learn = 1.0f;
    p.relax = or_default(p.relax, 0.0f, d.relax);
    p.blocked_s = or_default(p.blocked_s, 0.001f, d.blocked_s);
    return p;
  }

  void start_drive(std::size_t k) {
    end_drive();
    active_ = true;
    kind_ = k;
    start_floor_ = floor_[k];
  }

  void end_drive() {
    active_ = false;
    learned_ = false;
    start_floor_ = 0.0f;
    t_still_ = 0.0;
    boost_ = 0.0f;
    t_limit_ = 0.0;
    blocked_ = false;
  }

  // How much the stillness has earned: nothing before wait_s, then one step every step_s, on top of the raise kept
  // from the last moving tick and never above the room to the cap.
  float raise_of(double still, float room) const {
    double n = 0.0;
    if (still >= static_cast<double>(p_.wait_s) - kTol) {
      // A sum of ticks lands a hair either side of a boundary: within the tolerance it counts as on it.
      const double past = still - static_cast<double>(p_.wait_s) + kTol;
      n = 1.0 + std::floor(past / static_cast<double>(p_.step_s));
    }
    // n can be huge after a long stillness; the double product is clamped before it goes back to a float.
    const double earned = static_cast<double>(boost_) + n * static_cast<double>(p_.step);
    const double roomd = static_cast<double>(room);
    const double b = earned < roomd ? earned : roomd;
    return b > 0.0 ? static_cast<float>(b) : 0.0f;
  }

  BreakawayParams p_;
  float floor_[kMoveKinds] = {0.0f, 0.0f, 0.0f, 0.0f};

  // The drive in hand; the floors are the only thing that outlives it.
  std::size_t kind_ = 0;
  bool active_ = false;       // a drive is running
  bool learned_ = false;      // the floor has had its say in this drive already
  float start_floor_ = 0.0f;  // the floor of this kind when the drive began
  double t_still_ = 0.0;      // still for this long since the last motion (or the start of the drive)
  float boost_ = 0.0f;        // the raise kept from the last moving tick
  double t_limit_ = 0.0;      // still at the limit for this long
  bool blocked_ = false;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_BREAKAWAY_HPP
