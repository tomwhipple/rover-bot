// pi/slam/trail.hpp: the rover's driven path, thinned and bounded (a "trail"). The mapper knows the pose
// about 15 times a second; the console draws the path, and a console opened mid-run has no history, so the
// rover keeps its own. This container decides which poses to keep and no more: no input, no output, no
// allocation (one std::array of N points), no exceptions, no locks. add() is O(1) while the trail is not
// full; thinning when it is full is O(N) and in place.
//
// WHAT IS KEPT. The first pose, every pose at least spacing_m from the last kept point or turned at least
// spacing_rad from it (wrapped into (-pi, pi]), every pose whose by-hand flag differs from the last kept
// point's (so the place where the driver changed is exact), and the pose after break_segment(). A step
// greater than jump_m is a corrected estimate, not a move: it is kept and starts a new segment. A pose
// with any non-finite number is refused and changes nothing at all.
//
// WHAT HAPPENS WHEN FULL. While spacing_m is below 8 times the constructor's spacing_m, every second
// removable point is removed (the oldest, the newest, every segment start and every by-hand change is
// kept and does not count in the alternation) and both spacings double. Then, if more than 3 * N / 4
// points remain, the oldest go until N / 2 remain, and the point that is now the oldest starts a segment.
// The order of the remaining points never changes. revision() goes up by one every time the kept points
// change in any way (a kept pose, thinning in the same call is part of it, clear()), and by no other call.
#ifndef ROVER_SLAM_TRAIL_HPP
#define ROVER_SLAM_TRAIL_HPP

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace rover {
namespace slam {

struct TrailPoint {
  float x_m = 0, y_m = 0, heading_rad = 0;  // map frame
  std::uint32_t t_ms = 0;                   // as given by the caller
  std::uint8_t flags = 0;                   // kTrailSegmentStart | kTrailByHand
};

constexpr std::uint8_t kTrailSegmentStart = 1;  // the line is NOT drawn from the previous point to this one
constexpr std::uint8_t kTrailByHand = 2;        // a person was driving when this point was taken

// N is the capacity. It must be even and at least 8 (the thinning removes every second point, and the
// oldest-points rule halves the trail down to N / 2).
template <std::size_t N>
class Trail {
  static_assert(N % 2 == 0 && N >= 8, "Trail's N must be even and at least 8");

 public:
  explicit Trail(float spacing_m = 0.05f, float spacing_rad = 0.0872665f /* 5 degrees */,
                 float jump_m = 0.25f)
      : spacing0_m_(spacing_m),
        spacing0_rad_(spacing_rad),
        spacing_m_(spacing_m),
        spacing_rad_(spacing_rad),
        jump_m_(jump_m) {}

  // Adds one offered pose. Returns true when it was kept. A pose with a non-finite x_m, y_m or
  // heading_rad is refused: nothing changes, not even the remembered last offered pose. The trail
  // remembers the last offered pose (kept or not); the step is the distance from it to the new one.
  // The pose is kept when any of these holds, and the first that holds decides its flags:
  //   a. the trail is empty, or break_segment() was called since the last kept point: kept with
  //      kTrailSegmentStart;
  //   b. the step is greater than jump_m (the estimate was corrected): kept with kTrailSegmentStart;
  //   c. by_hand differs from the last kept point's: kept, no segment start;
  //   d. the distance from the last kept point is at least spacing_m(), or the wrapped heading
  //      difference from it is at least spacing_rad(): kept.
  // Every kept point carries kTrailByHand exactly when by_hand is true. When the trail is full, make_room()
  // runs first (thinning, then the oldest-points rule).
  bool add(float x_m, float y_m, float heading_rad, std::uint32_t t_ms, bool by_hand) {
    if (!std::isfinite(x_m) || !std::isfinite(y_m) || !std::isfinite(heading_rad)) return false;

    const float step_m =
        have_offered_ ? dist(last_offered_.x_m, last_offered_.y_m, x_m, y_m) : 0.0f;
    const std::uint8_t kept_flags = by_hand ? static_cast<std::uint8_t>(kTrailByHand) : static_cast<std::uint8_t>(0);

    bool keep = false;
    bool segment = false;
    if (size_ == 0 || break_pending_ || step_m > jump_m_) {  // a. (empty, or after break_segment()) and b. (a step over jump_m): both start a segment
      keep = true;
      segment = true;
    } else {
      const TrailPoint& last = pts_[size_ - 1];  // the last kept point
      if (by_hand != ((last.flags & kTrailByHand) != 0)) {  // c.
        keep = true;
      } else {  // d.
        const float d_m = dist(last.x_m, last.y_m, x_m, y_m);
        const float d_rad = std::fabs(wrap_pi(heading_rad - last.heading_rad));
        keep = d_m >= spacing_m_ || d_rad >= spacing_rad_;
      }
    }

    // The pose becomes the last offered pose whether it is kept or not. A refused pose (above) changes
    // nothing at all, not even this.
    last_offered_.x_m = x_m;
    last_offered_.y_m = y_m;
    last_offered_.heading_rad = heading_rad;
    last_offered_.t_ms = t_ms;
    have_offered_ = true;

    if (!keep) return false;

    if (size_ == N) make_room();

    TrailPoint p;
    p.x_m = x_m;
    p.y_m = y_m;
    p.heading_rad = heading_rad;
    p.t_ms = t_ms;
    p.flags = static_cast<std::uint8_t>(kept_flags | (segment ? kTrailSegmentStart : 0));
    pts_[size_++] = p;

    break_pending_ = false;
    ++revision_;
    return true;
  }

  // The next pose given to add() is kept and starts a new segment. Called twice before an add, it still
  // breaks once. Called on an empty trail it changes nothing visible (the first pose starts a segment
  // anyway).
  void break_segment() { break_pending_ = true; }

  // Empties the trail. The spacings go back to the constructor's values; revision goes UP by one (never
  // back to 0).
  void clear() {
    size_ = 0;
    spacing_m_ = spacing0_m_;
    spacing_rad_ = spacing0_rad_;
    break_pending_ = false;
    have_offered_ = false;
    ++revision_;
  }

  std::size_t size() const { return size_; }

  // 0 = oldest. The order of the kept points never changes.
  const TrailPoint& operator[](std::size_t i) const { return pts_[i]; }

  // The current spacings. They grow: every thinning doubles both.
  float spacing_m() const { return spacing_m_; }
  float spacing_rad() const { return spacing_rad_; }

  // Goes up by one every time the kept points change in any way (a kept pose, thinning in the same call
  // is part of it, clear()), and by no other call. break_segment() alone does not change it.
  std::uint32_t revision() const { return revision_; }

  // The sum of the straight distances between consecutive kept points, skipping every step INTO a point
  // with kTrailSegmentStart (the line is not drawn there, so it is not counted).
  float path_length_m() const {
    float total = 0.0f;
    for (std::size_t i = 1; i < size_; ++i) {
      if ((pts_[i].flags & kTrailSegmentStart) != 0) continue;
      total += dist(pts_[i - 1].x_m, pts_[i - 1].y_m, pts_[i].x_m, pts_[i].y_m);
    }
    return total;
  }

 private:
  static float dist(float x0, float y0, float x1, float y1) {
    const float dx = x1 - x0, dy = y1 - y0;
    return std::sqrt(dx * dx + dy * dy);
  }

  // The heading difference wrapped into (-pi, pi]: a difference of exactly pi stays pi.
  static float wrap_pi(float a) {
    const float two_pi = 6.2831855f;  // 2 pi, as a float (not kPi/kTwoPi: camera_model.hpp has a global kPi, and -Wshadow is an error)
    const float pi = 3.1415927f;      // pi, as a float
    float w = std::fmod(a, two_pi);
    if (w > pi) w -= two_pi;
    if (w <= -pi) w += two_pi;
    return w;
  }

  // Makes room for one more point when the trail is full.
  //   Thinning, only while spacing_m() is less than 8 times the constructor's spacing_m: walk the points
  //   from oldest to newest and remove every second REMOVABLE point (the first removable is kept, the
  //   second removed, the third kept, and so on). A point is NOT removable (always kept, and it does not
  //   count in the alternation) when it is the oldest, the newest, has kTrailSegmentStart, or its by-hand
  //   flag differs from the by-hand flag of the point just before it in the trail as it was before
  //   thinning. Then both spacings double.
  //   After that (and also when no thinning was done because the spacing limit is reached): if size() is
  //   still greater than 3 * N / 4, remove the OLDEST points until size() == N / 2, and set
  //   kTrailSegmentStart on the point that is now the oldest.
  // The order of the remaining points never changes.
  void make_room() {
    if (spacing_m_ < 8.0f * spacing0_m_) {
      std::size_t write = 0;
      int drop_next = 0;  // 1 when the next removable point is removed, else kept
      bool prev_by_hand = false;
      for (std::size_t i = 0; i < size_; ++i) {
        const TrailPoint& p = pts_[i];
        const bool by_hand = (p.flags & kTrailByHand) != 0;
        const bool removable = i != 0 && i != size_ - 1 &&
                               (p.flags & kTrailSegmentStart) == 0 && by_hand == prev_by_hand;
        prev_by_hand = by_hand;
        if (!removable) {
          pts_[write++] = p;
          continue;
        }
        if (drop_next == 0) {
          pts_[write++] = p;
          drop_next = 1;
        } else {
          drop_next = 0;
        }
      }
      size_ = write;
      spacing_m_ *= 2.0f;
      spacing_rad_ *= 2.0f;
    }
    if (size_ > 3 * N / 4) {
      const std::size_t drop = size_ - N / 2;
      for (std::size_t i = drop; i < size_; ++i) pts_[i - drop] = pts_[i];
      size_ -= drop;
      pts_[0].flags |= kTrailSegmentStart;
    }
  }

  const float spacing0_m_;    // the constructor's spacing_m: the thinning limit is 8 times it
  const float spacing0_rad_;  // the constructor's spacing_rad
  float spacing_m_;           // the current spacing_m (it grows, see make_room)
  float spacing_rad_;         // the current spacing_rad
  float jump_m_;              // a step greater than this is a corrected estimate, not a move
  std::array<TrailPoint, N> pts_;
  std::size_t size_ = 0;
  TrailPoint last_offered_;  // the last OFFERED pose (kept or not)
  bool have_offered_ = false;
  bool break_pending_ = false;  // break_segment() was called since the last kept point
  std::uint32_t revision_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TRAIL_HPP