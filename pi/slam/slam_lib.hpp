// pi/slam/slam_lib.hpp: roverslam's library. It has no bus, camera, clock or file in it: its inputs are
// frames, IMU samples and bus messages, each with its time in ns on the boot clock, and its outputs
// are structs. The service feeds it live data, the replay tool feeds it a recording, and the
// tests feed it what they build: the same code in all three.
//
// What it does with them (rover-bot#42, the front end of the odometry):
//   * every input is checked: per input, how many, the first and last time, the largest gap between
//     consecutive times, and how many times went backwards (Report);
//   * every frame goes to the image tracker (front_end.hpp when OpenCV is built in): corners on a
//     grid, pyramidal Lucas-Kanade with a forward-backward check, the far-field turn and the floor
//     motion;
//   * the gyro is integrated between frame times, the head's pan is interpolated from State to the
//     frame times, and each frame's FrameResult is given to the sink once the State after it (which
//     the interpolation needs) has arrived, or after a short wait (CoreConfig::result_wait_ns).
// A result depends only on the inputs by their times, not on the order they were delivered in
// (body_inputs.hpp), so the replay's answer is the live program's for the same data. Allocates
// nothing after the constructor (the tracker's own allocations are its own business, see
// front_end.hpp); no input is retained past the call.
#ifndef ROVER_SLAM_SLAM_LIB_HPP
#define ROVER_SLAM_SLAM_LIB_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "attitude.hpp"
#include "body_inputs.hpp"
#include "gyro_despike.hpp"
#include "fix_slot.hpp"
#include "frame_result.hpp"
#include "imu_witness.hpp"
#include "messages.hpp"
#include "state_decode.hpp"
#include "tilt_watch.hpp"

namespace rover {
namespace slam {

// ---- inputs ----

struct FrameIn {
  std::int64_t t_ns = 0;            // the exposure start, boot clock
  std::uint64_t index = 0;          // the stream's own count of frames
  const unsigned char* grey = nullptr;  // width x height, one byte a pixel, rows packed
  int width = 0;
  int height = 0;
  // The head's pan at the frame, for a tracker that uses the camera's attitude as a function of the pan (CameraConfig::mounted):
  // radians, positive to the left, after the pan sign and the pan lag, interpolated from the State messages that had arrived when
  // the frame did (Core::on_frame fills it; the tracker runs at the frame's arrival, before the State after it, so the last State
  // is held, for at most 150 ms, when there is none). Only the attitude's small dependence on the pan is taken from it: the
  // odometry takes the pan itself from the finished result, with the State after.
  bool pan_valid = false;
  double pan_rad = 0;
};

struct ImuIn {
  std::int64_t t_ns = 0;      // the sample's time, boot clock
  std::uint8_t report_id = 0; // 0x01 accelerometer, 0x02 gyroscope, 0x08 game rotation vector
  std::uint8_t accuracy = 0;
  std::uint8_t sequence = 0;
  std::uint8_t count = 0;
  float v[4] = {0, 0, 0, 0};  // SI units; the quaternion is i, j, k, real
};

// The IMU hub restarted: the reports stop for a while and the heading reference is lost.
struct ImuRestartIn {
  std::int64_t t_ns = 0;
  std::uint8_t cause = 0;  // 1 the reader started over, 2 the hub restarted by itself
};

// A bus message (robo_v1.proto, serialised) as it arrived.
struct BusIn {
  std::int64_t t_ns = 0;      // when it arrived, boot clock
  std::uint16_t kind = 0;     // an EventKind
  const unsigned char* bytes = nullptr;
  std::size_t len = 0;
};

// Whoever wants every State that parses, as it arrives (the mapper wants each sample's range and pan, not
// the ones nearest the frames). Called from on_bus, in the order the bus messages were given.
class StateTap {
 public:
  virtual ~StateTap() = default;
  virtual void on_state(std::int64_t t_ns, const BusState& s) = 0;
};

// ---- outputs ----

// What one input looked like: its count and its times.
struct StreamCheck {
  std::uint64_t count = 0;
  std::int64_t first_ns = 0;
  std::int64_t last_ns = 0;
  std::int64_t max_gap_ns = 0;   // the largest step forward between consecutive times
  std::int64_t min_gap_ns = 0;   // the smallest, over the steps that went forward
  std::uint64_t backwards = 0;   // times earlier than the one before
  std::uint64_t repeats = 0;     // times equal to the one before

  void note(std::int64_t t_ns) {
    if (count == 0) {
      first_ns = t_ns;
    } else {
      const std::int64_t gap = t_ns - last_ns;
      if (gap < 0) {
        ++backwards;
      } else if (gap == 0) {
        ++repeats;
      } else {
        if (gap > max_gap_ns) max_gap_ns = gap;
        if (min_gap_ns == 0 || gap < min_gap_ns) min_gap_ns = gap;
      }
    }
    ++count;
    if (count == 1 || t_ns > last_ns) last_ns = t_ns;  // the latest time seen, so one backwards step is counted once
  }
};

// Running sums for the correlation of two series and the slope of the second on the first.
struct Correlation {
  std::uint64_t n = 0;
  double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
  void add(double x, double y) {
    ++n;
    sx += x;
    sy += y;
    sxx += x * x;
    syy += y * y;
    sxy += x * y;
  }
  double corr() const {
    if (n < 3) return 0;
    const double dn = static_cast<double>(n);
    const double cov = sxy - sx * sy / dn, vx = sxx - sx * sx / dn, vy = syy - sy * sy / dn;
    return vx > 0 && vy > 0 ? cov / std::sqrt(vx * vy) : 0.0;
  }
  // y = slope x + c through the origin-free least squares.
  double slope() const {
    if (n < 3) return 0;
    const double dn = static_cast<double>(n);
    const double vx = sxx - sx * sx / dn;
    return vx > 0 ? (sxy - sx * sy / dn) / vx : 0.0;
  }
};

constexpr int kImuStreams = 4;  // accelerometer, gyroscope, game rotation vector, any other

// What the front end did over a run, in sums, for the exit statistics.
struct FrontEndStats {
  std::uint64_t frames = 0;           // frames the tracker saw
  std::uint64_t tracked_frames = 0;   // of them, with a frame before to track from
  std::int64_t ns_total_sum = 0, ns_total_max = 0;  // the tracker, per frame
  std::int64_t ns_pyramid_sum = 0, ns_corners_sum = 0, ns_lk_forward_sum = 0, ns_lk_back_sum = 0, ns_fits_sum = 0;
  std::uint64_t no_motion_frames = 0;
  std::uint64_t floor_fit_frames = 0;
  std::uint64_t far_turn_frames = 0;
  std::uint64_t results = 0;          // FrameResults given out
  std::uint64_t gyro_valid_frames = 0;
  std::uint64_t gyro_gap_frames = 0;  // frames whose interval had too little gyro data
  std::uint64_t pan_valid_frames = 0;
  std::int64_t core_frame_ns_sum = 0, core_frame_ns_max = 0;  // the whole on_frame call, when the caller times it
  // The odometry filter (odometry.hpp): its step per frame, timed when the library has a clock.
  std::uint64_t odom_steps = 0;
  std::int64_t ns_odom_sum = 0, ns_odom_max = 0;
  std::uint64_t odom_meas_used[8] = {0, 0, 0, 0, 0, 0, 0, 0};   // per measurement (OdomMeasurement bit order)
  std::uint64_t odom_meas_gated[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  std::uint64_t odom_stuck_events = 0, odom_slip_events = 0, odom_vision_lost_events = 0;
  std::uint64_t odom_gap_frames[3] = {0, 0, 0};  // gyro-gap frames with the body moving, by the heading's witness: camera far field, gyro's last rate, motor model
  std::uint64_t odom_stuck_frames = 0, odom_slip_frames = 0;
  std::uint64_t odom_resets = 0;
};

struct Report {
  StreamCheck frames;
  StreamCheck imu[kImuStreams];
  StreamCheck bus;
  std::uint64_t frame_size_changes = 0;  // a frame whose size differs from the one before
  std::uint64_t imu_restarts = 0;
  std::uint64_t bus_undecoded = 0;       // State or Intent messages that did not parse
  std::uint64_t gyro_refused = 0;        // gyro samples whose time went backwards
  std::uint64_t gyro_spikes = 0;         // gyro samples dropped for a jump no body makes (a flipped bit on the bus; gyro_despike.hpp)
  FrontEndStats fe;
  // The camera's turn against the gyro's, over the frames that have both (body turn = far-field turn
  // less the head's): corr() near +1 says the gyro sign is right, near -1 that it is flipped.
  Correlation gyro_vs_camera;
  // The head's pan change against the camera's far-field turn, over the frames where the head moved
  // by more than half a degree: the pan sign, and the focal length's scale error through slope().
  Correlation pan_vs_camera;
};

inline int imu_stream_index(std::uint8_t report_id) {
  switch (report_id) {
    case 0x01: return 0;
    case 0x02: return 1;
    case 0x08: return 2;
    default: return 3;
  }
}

class Core {
 public:
  // Without a tracker the library only checks its inputs, as before.
  Core() : Core(CoreConfig(), nullptr, nullptr) {}

  Core(const CoreConfig& cfg, ImageTracker* tracker, ResultSink* sink)
      : cfg_(cfg), tracker_(tracker), sink_(sink), odom_(cfg.odom) {
    gyro_.configure(cfg.gyro_sign, cfg.gyro_gap_ns);
    despike_on_ = cfg.gyro_despike;
    ImuWitnessConfig w;
    w.gap_ns = cfg.gyro_gap_ns;
    witness_.configure(w);
    gyro3_.configure(cfg.gyro_gap_ns);
    if (tracker_ != nullptr) tracker_->set_rotation(&gyro3_);
  }

  // A clock for timing the odometry step (the library has none of its own); without one it is not timed.
  void set_clock(ClockFn clock) { clock_ = clock; }

  // Every State that parses goes to the tap too (not owned; may be null).
  void set_state_tap(StateTap* tap) { state_tap_ = tap; }

  // Every accelerometer sample goes to the attitude track too (not owned; may be null): the keyframes' pitch and roll.
  void set_attitude(AttitudeTrack* track) { attitude_ = track; }

  // The pose fixes of the station worker (fix_slot.hpp), applied to the filter's covariance before the frame's step (not owned; may be null).
  void set_fix_slot(FixSlot* slot) { fix_slot_ = slot; }

  void on_frame(const FrameIn& f) {
    if (r_.frames.count > 0 && (f.width != width_ || f.height != height_)) ++r_.frame_size_changes;
    width_ = f.width;
    height_ = f.height;
    r_.frames.note(f.t_ns);
    if (tracker_ == nullptr || f.grey == nullptr) return;
    if (pending_n_ == kMaxPending) finalize(0);  // never reached while inputs keep coming; a bound on the queue
    Pending& p = pending_[pending_n_];
    p.r = FrameResult();
    p.r.t_ns = f.t_ns;
    p.r.index = f.index;
    p.r.prev_t_ns = have_prev_frame_ ? prev_frame_ns_ : 0;
    FrameIn fi = f;
    double pan_deg = 0;
    if (cfg_.camera.mounted && bus_.pan_at(f.t_ns - cfg_.pan_lag_ns, &pan_deg)) {
      fi.pan_valid = true;
      fi.pan_rad = cfg_.pan_sign * deg_to_rad(pan_deg);
    }
    tracker_->track(fi, &p.r.cam);
    ++pending_n_;
    prev_frame_ns_ = f.t_ns;
    have_prev_frame_ = true;
    advance(f.t_ns);
  }

  void on_imu(const ImuIn& s) {
    if (s.report_id == kTruthReport) {  // the twin's true pose (sim sensors): x, y, yaw in v[0..2]
      if (cfg_.sim_true_pose) {
        TruthPt& p = truth_[truth_head_ % kTruthRing];
        p.t_ns = s.t_ns;
        p.x = s.v[0];
        p.y = s.v[1];
        p.yaw = s.v[2];
        ++truth_head_;
      }
      return;
    }
    r_.imu[imu_stream_index(s.report_id)].note(s.t_ns);
    if (s.report_id == 0x01 && attitude_ != nullptr) {
      attitude_->add_accel(s.t_ns, static_cast<double>(s.v[0]), static_cast<double>(s.v[1]), static_cast<double>(s.v[2]));
    }
    if (cfg_.tilt_on) {  // the tilt watch (tilt_watch.hpp): the accelerometer, the game rotation vector and (below, before the despike) the gyro
      if (s.report_id == 0x01) tilt_.add_accel(s.t_ns, static_cast<double>(s.v[0]), static_cast<double>(s.v[1]), static_cast<double>(s.v[2]));
      else if (s.report_id == 0x08) tilt_.add_grv(s.t_ns, static_cast<double>(s.v[0]), static_cast<double>(s.v[1]), static_cast<double>(s.v[2]), static_cast<double>(s.v[3]));
      else if (s.report_id == 0x02) tilt_.add_gyro(s.t_ns, static_cast<double>(s.v[0]), static_cast<double>(s.v[1]), static_cast<double>(s.v[2]));
    }
    if (s.report_id == 0x02) {
      if (despike_on_ && !despike_.accept(s.t_ns, static_cast<double>(s.v[0]), static_cast<double>(s.v[1]), static_cast<double>(s.v[2]))) {
        ++r_.gyro_spikes;  // a flipped bit that stayed inside the sensor's range: integrated, 18 degrees of heading from one sample
        advance(s.t_ns);
        return;
      }
      const std::uint64_t before = gyro_.refused();
      gyro_.add_sample(s.t_ns, static_cast<double>(s.v[2]));  // the IMU's up axis is +Z
      r_.gyro_refused += gyro_.refused() - before;
      witness_.add_gyro(s.t_ns, static_cast<double>(s.v[0]), static_cast<double>(s.v[1]), static_cast<double>(s.v[2]));  // the rest witness reads all three axes
      gyro3_.add_sample(s.t_ns, static_cast<double>(s.v[0]), static_cast<double>(s.v[1]), static_cast<double>(s.v[2]));
    }
    advance(s.t_ns);
  }

  void on_imu_restart(const ImuRestartIn& e) {
    ++r_.imu_restarts;
    gyro_.add_restart(e.t_ns);
    despike_.restart();
    witness_.add_restart(e.t_ns);
    gyro3_.add_restart(e.t_ns);
    advance(e.t_ns);
  }

  void on_bus(const BusIn& m) {
    r_.bus.note(m.t_ns);
    if (m.kind == kEvState) {
      BusState s;
      if (decode_state(m.bytes, m.len, &s)) {
        // The removed sonar's range is not a sensor of this run (slam_range_sensor none or tof): one place, so that neither the filter nor the map's tap sees it.
        if (!cfg_.use_state_range) s.have_range = false;
        bus_.add_state(m.t_ns, s);
        if (state_tap_ != nullptr) state_tap_->on_state(m.t_ns, s);
      } else {
        ++r_.bus_undecoded;
      }
    } else if (m.kind == kEvIntent) {
      BusIntent in;
      if (decode_intent(m.bytes, m.len, &in)) {
        bus_.add_intent(m.t_ns, in);
        if (cfg_.tilt_on && in.have_linear) tilt_.on_command(m.t_ns, static_cast<double>(in.linear));  // a forward command after a gap begins a leg: its level is the reference
      } else {
        ++r_.bus_undecoded;
      }
    }
    advance(m.t_ns);
  }

  // The input has ended: gives out every result still waiting.
  void flush() {
    while (pending_n_ > 0) finalize(0);
  }

  // The caller's measure of one whole on_frame call, for the statistics.
  void note_frame_cost(std::int64_t ns) {
    r_.fe.core_frame_ns_sum += ns;
    if (ns > r_.fe.core_frame_ns_max) r_.fe.core_frame_ns_max = ns;
  }

  const Report& report() const { return r_; }
  const CoreConfig& config() const { return cfg_; }
  const TiltWatch& tilt() const { return tilt_; }

 private:
  static constexpr std::size_t kMaxPending = 8;
  struct Pending {
    FrameResult r;
  };

  // A result is ready when the State after the pan's query time is in (the interpolation's far end),
  // or when the inputs have moved on past it by the wait.
  void advance(std::int64_t t_ns) {
    if (t_ns > latest_ns_) latest_ns_ = t_ns;
    // The State after the earliest time a result looks up: the pan's, t - pan_lag, and the wheels'.
    const std::int64_t lag = std::min(cfg_.pan_lag_ns, static_cast<std::int64_t>(cfg_.odom.wheel_lag_ns));
    while (pending_n_ > 0) {
      const std::int64_t need = pending_[0].r.t_ns - lag;
      // A floor fit that waits for the gyro (the rows are exposed after the frame's stamp) is complete when the gyro has a sample
      // past the time it needs, or the gyro is not reporting, or the inputs have moved on by the wait.
      const FrameResult& head = pending_[0].r;
      const bool gyro_ready = !head.cam.fit_pending || gyro3_.covers(head.t_ns + head.cam.fit_ahead_ns) || !gyro3_.alive(head.t_ns) ||
                              latest_ns_ >= head.t_ns + cfg_.result_wait_ns;
      if (gyro_ready && (bus_.state_after(need) || latest_ns_ >= need + cfg_.result_wait_ns)) {
        finalize(0);
      } else {
        break;
      }
    }
  }

  void finalize(std::size_t k) {
    FrameResult r = pending_[k].r;
    for (std::size_t i = k + 1; i < pending_n_; ++i) pending_[i - 1] = pending_[i];
    --pending_n_;
    if (r.cam.fit_pending && tracker_ != nullptr) tracker_->finish_fit(&r.cam);
    const TrackerOut& c = r.cam;
    r.floor_calibrated = cfg_.camera.calibrated;

    FrontEndStats& fe = r_.fe;
    ++fe.frames;
    if (c.have_prev) ++fe.tracked_frames;
    fe.ns_total_sum += c.ns_total;
    if (c.ns_total > fe.ns_total_max) fe.ns_total_max = c.ns_total;
    fe.ns_pyramid_sum += c.ns_pyramid;
    fe.ns_corners_sum += c.ns_corners;
    fe.ns_lk_forward_sum += c.ns_lk_forward;
    fe.ns_lk_back_sum += c.ns_lk_back;
    fe.ns_fits_sum += c.ns_fits;
    if (c.no_motion) ++fe.no_motion_frames;
    if (c.floor_valid) ++fe.floor_fit_frames;
    if (c.far_valid) ++fe.far_turn_frames;

    if (r.prev_t_ns != 0) {
      const GyroResult g = gyro_.integrate(r.prev_t_ns, r.t_ns);
      r.gyro_valid = g.valid;
      r.gyro_turn_rad = g.angle_rad;
      r.gyro_covered = g.span_ns > 0 ? static_cast<double>(g.covered_ns) / static_cast<double>(g.span_ns) : 0.0;
      if (g.valid) ++fe.gyro_valid_frames;
      else ++fe.gyro_gap_frames;

      double p0 = 0, p1 = 0;
      if (bus_.pan_at(r.prev_t_ns - cfg_.pan_lag_ns, &p0) && bus_.pan_at(r.t_ns - cfg_.pan_lag_ns, &p1)) {
        r.pan_valid = true;
        r.pan_deg = p1;
        r.pan_change_rad = cfg_.pan_sign * deg_to_rad(p1 - p0);
        ++fe.pan_valid_frames;
        if (c.far_valid) {
          r.body_turn_valid = true;
          r.cam_minus_head_rad = c.far_turn_rad - (cfg_.camera.mounted ? cfg_.camera.mount.gain : 1.0) * r.pan_change_rad;
          if (std::fabs(r.pan_change_rad) > deg_to_rad(0.5)) r_.pan_vs_camera.add(r.pan_change_rad, c.far_turn_rad);
          if (r.gyro_valid) r_.gyro_vs_camera.add(r.gyro_turn_rad, r.cam_minus_head_rad);
        }
      }
    }

    BusState st;
    std::int64_t age = 0;
    if (bus_.state_at(r.t_ns, &st, &age)) {
      r.state_valid = st.have_wheels;
      r.drive_pwm = std::fmax(std::fabs(static_cast<double>(st.left_applied)), std::fabs(static_cast<double>(st.right_applied)));
      r.state_age_ms = static_cast<double>(age) / 1e6;
      r.range_valid = st.have_range;
      r.range_cm = static_cast<double>(st.range_cm);
    }
    BusIntent in;
    if (bus_.intent_at(r.t_ns, &in, &age) && age <= 500000000) {
      r.command_valid = true;
      r.cmd_linear = static_cast<double>(in.linear);
      r.cmd_angular = static_cast<double>(in.angular);
    }
    run_odometry(&r);
    if (cfg_.tilt_on) {  // what the tilt watch says as of the newest IMU sample taken in (the frame's own time is a camera frame older at most)
      TiltOut& t = r.tilt;
      t.on = tilt_.ready(latest_ns_);
      t.tilted = tilt_.tilted();
      t.trips = tilt_.trips();
      t.now_deg = tilt_.departure_deg();
      t.peak_deg = tilt_.peak_deg();
      const TiltTrip& tr = tilt_.last_trip();
      t.trip_t_ns = tr.t_ns;
      t.trip_deg = tr.tilt_deg;
      t.trip_pitch_down_deg = tr.pitch_down_deg;
      t.trip_roll_right_deg = tr.roll_right_deg;
      if (t.tilted) r.odom.flags |= kFlagTilted;
    }
    ++fe.results;
    if (sink_ != nullptr) {
      if (r.odom.events != 0) sink_->on_odom_event(r, r.odom.events);
      sink_->on_result(r);
    }
  }

  // The odometry filter's step for one finished frame result.
  void run_odometry(FrameResult* rp) {
    FrameResult& r = *rp;
    const TrackerOut& c = r.cam;
    OdomIn in;
    in.t_ns = r.t_ns;
    const bool have_interval = r.prev_t_ns != 0 && r.t_ns > r.prev_t_ns;
    if (have_interval) {
      in.dt_s = static_cast<double>(r.t_ns - r.prev_t_ns) * 1e-9;
      const std::int64_t lag = static_cast<std::int64_t>(cfg_.odom.wheel_lag_ns);
      bool known = false;
      in.n_segs = bus_.wheel_segments(r.prev_t_ns - lag, r.t_ns - lag, in.segs, kMaxWheelSegs, &known, cfg_.pack_default_v);
      in.wheels_known = known;
    }
    in.have_prev = c.have_prev;
    in.no_motion = c.no_motion;
    in.floor_valid = c.floor_valid;
    in.floor_fwd_m = c.floor_fwd_m;
    in.floor_left_m = c.floor_left_m;
    in.floor_turn_rad = c.floor_turn_rad;
    in.floor_inliers = c.floor_inliers;
    in.floor_quality = c.floor_quality;
    in.floor_rms_px = c.floor_rms_px;
    in.floor_calibrated = cfg_.camera.calibrated;
    in.far_valid = c.far_valid;
    in.far_turn_rad = c.far_turn_rad;
    in.pan_valid = r.pan_valid;
    in.pan_change_rad = r.pan_change_rad;
    in.pan_rad = r.pan_valid ? cfg_.pan_sign * deg_to_rad(r.pan_deg) - 0.5 * r.pan_change_rad : 0.0;
    if (cfg_.camera.mounted) {  // the head's own turn is the pan times the mount's gain (the camera turns 1.016 degrees per degree of State's pan)
      in.pan_change_rad *= cfg_.camera.mount.gain;
      in.pan_rad *= cfg_.camera.mount.gain;
    }
    in.gyro_valid = r.gyro_valid;
    in.gyro_turn_rad = r.gyro_turn_rad;
    in.imu_valid = cfg_.odom.imu_rest_rms > 0 && witness_.rms_at(r.t_ns, &in.imu_rms);
    in.range_valid = r.range_valid && prev_range_valid_;
    in.range_m = r.range_cm * 0.01;
    in.range_prev_m = prev_range_cm_ * 0.01;
    prev_range_valid_ = r.range_valid;
    prev_range_cm_ = r.range_cm;

    if (fix_slot_ != nullptr && fix_slot_->pending()) {  // one load a frame; the rest only when a station's fix came
      PoseFix pf;
      if (fix_slot_->take(&pf)) fix_slot_->done(odom_.apply_fix(pf));
    }
    const std::int64_t t0 = clock_ != nullptr ? clock_() : 0;
    odom_.step(in, &r.odom);
    if (cfg_.sim_true_pose) apply_truth(&r);
    FrontEndStats& fe = r_.fe;
    if (clock_ != nullptr) {
      const std::int64_t dt = clock_() - t0;
      fe.ns_odom_sum += dt;
      if (dt > fe.ns_odom_max) fe.ns_odom_max = dt;
    }
    ++fe.odom_steps;
    for (int k = 0; k < 8; ++k) {
      if (r.odom.used & (1u << k)) ++fe.odom_meas_used[k];
      if (r.odom.gated & (1u << k)) ++fe.odom_meas_gated[k];
    }
    if (r.odom.events & kEventStuckBegin) ++fe.odom_stuck_events;
    if (r.odom.events & kEventSlipBegin) ++fe.odom_slip_events;
    if (r.odom.events & kEventVisionLost) ++fe.odom_vision_lost_events;
    if (r.odom.gap_source >= 1 && r.odom.gap_source <= 3) ++fe.odom_gap_frames[r.odom.gap_source - 1];
    if (r.odom.flags & kFlagStuck) ++fe.odom_stuck_frames;
    if (r.odom.flags & kFlagSlip) ++fe.odom_slip_frames;
    fe.odom_resets = odom_.resets();
  }

  // The true pose at a frame's time, linearly between the two truth samples around it (the latest when the frame is
  // newer than all of them by under 0.1 s); the filter's own pose is kept when there is none.
  void apply_truth(FrameResult* r) {
    if (truth_head_ == 0 || !r->odom.valid) return;
    const std::size_t n = truth_head_ < kTruthRing ? truth_head_ : kTruthRing;
    const TruthPt* prev = nullptr;
    const TruthPt* next = nullptr;
    for (std::size_t k = 0; k < n; ++k) {  // oldest to newest
      const TruthPt& p = truth_[(truth_head_ - n + k) % kTruthRing];
      if (p.t_ns <= r->t_ns) prev = &p;
      else {
        next = &p;
        break;
      }
    }
    double x, y, yaw;
    if (prev != nullptr && next != nullptr && next->t_ns > prev->t_ns) {
      const double a = static_cast<double>(r->t_ns - prev->t_ns) / static_cast<double>(next->t_ns - prev->t_ns);
      x = prev->x + a * (next->x - prev->x);
      y = prev->y + a * (next->y - prev->y);
      yaw = prev->yaw + a * (next->yaw - prev->yaw);
    } else if (prev != nullptr && r->t_ns - prev->t_ns < 100000000) {
      x = prev->x;
      y = prev->y;
      yaw = prev->yaw;
    } else if (next != nullptr && next->t_ns - r->t_ns < 100000000) {
      x = next->x;
      y = next->y;
      yaw = next->yaw;
    } else {
      return;
    }
    constexpr double kTwoPi = 6.283185307179586;
    yaw = std::fmod(yaw, kTwoPi);
    if (yaw > 3.141592653589793) yaw -= kTwoPi;
    if (yaw <= -3.141592653589793) yaw += kTwoPi;
    r->odom.x = x;
    r->odom.y = y;
    r->odom.heading = yaw;
  }

  static constexpr std::uint8_t kTruthReport = 0xF0;
  struct TruthPt {
    std::int64_t t_ns = 0;
    double x = 0, y = 0, yaw = 0;
  };
  static constexpr std::size_t kTruthRing = 256;
  TruthPt truth_[kTruthRing];
  std::size_t truth_head_ = 0;

  Report r_;
  CoreConfig cfg_;
  ImageTracker* tracker_;
  ResultSink* sink_;
  GyroIntegrator gyro_;
  GyroDespike despike_;
  bool despike_on_ = true;
  ImuWitness witness_;
  GyroTrack3 gyro3_;  // the three axes, for a tracker that takes the head's pitch and roll out of its floor fit (rotation_source.hpp)
  BusHistory bus_;
  OdometryFilter odom_;
  ClockFn clock_ = nullptr;
  StateTap* state_tap_ = nullptr;
  AttitudeTrack* attitude_ = nullptr;
  TiltWatch tilt_;
  FixSlot* fix_slot_ = nullptr;
  bool prev_range_valid_ = false;
  double prev_range_cm_ = 0;
  Pending pending_[kMaxPending];
  std::size_t pending_n_ = 0;
  std::int64_t latest_ns_ = 0;
  std::int64_t prev_frame_ns_ = 0;
  bool have_prev_frame_ = false;
  int width_ = 0;
  int height_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SLAM_LIB_HPP
