// pi/slam/replay.hpp: runs the library over a recording the way roverslam feeds it live: each frame
// decoded to the same half-size grey, each IMU sample, restart and bus message as the library takes
// them, all in boot-clock order (RecordingReader merges them). Used by `slam-replay` and the tests.
//
// Deterministic: the library has no clock or randomness of its own (the front end's RANSAC is seeded
// by the frame count), OpenCV's results do not depend on its thread count, and the output is written
// with fixed formats. Two runs give byte-identical files; with a clock (timing = true) the stage
// times are added, and then they are not.
#ifndef ROVER_SLAM_REPLAY_HPP
#define ROVER_SLAM_REPLAY_HPP

#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "../vision/recording.hpp"
#include "boot_clock.hpp"
#include "frame_source.hpp"
#include "front_end.hpp"
#include "messages.hpp"
#include "odom_csv.hpp"
#include "slam_config.hpp"
#include "slam_lib.hpp"
#include "tof_record.hpp"

namespace rover {
namespace slam {

// Told of each frame as it is read: the camera's JPEG as recorded and the half-size grey made of it.
class FrameTap {
 public:
  virtual ~FrameTap() = default;
  virtual void on_frame(std::int64_t t_ns, const unsigned char* jpeg, std::size_t n, const unsigned char* grey, int w, int h) = 0;
};

constexpr std::int64_t kCutNoticeNs = 180000000;  // the gyro was silent 0.17 to 0.18 s before the reader noticed (docs/2026-12-09-heading-across-gyro-gaps.md)

struct ReplayOptions {
  TofTap* tof_tap = nullptr;        // not owned
  FrameTap* frame_tap = nullptr;    // the keyframe probe (keyframe_probe.hpp); not owned
  CoreConfig core;
  FrontEndParams front;
  int threads = 2;                  // OpenCV's thread count (cv::setNumThreads)
  bool timing = false;              // read the clock for the stage times (makes the output differ run to run)
  GreyDecoder* decoder = nullptr;   // required
  double from_s = 0, to_s = 0;      // replay only this part of the recording, seconds from its first item (0 = to the end)
  bool drop_imu = false;            // the IMU's samples and restarts never reach the library: a run in the declared no-gyro mode (#240)
  // Holes cut into the recording's IMU (rover-bot#226): its samples from .first to before .second (boot ns, in order) never reach the library, which is told
  // of a restart kCutNoticeNs into each, as the reader tells of the hub's. With a gyro that was there, the replay without the cuts is the truth.
  std::vector<std::pair<std::int64_t, std::int64_t>> gyro_cuts;
  StateTap* state_tap = nullptr;    // gets every State that parses (the mapper's feed); not owned
  AttitudeTrack* attitude = nullptr; // gets every accelerometer sample (the keyframes' pitch and roll); not owned
};

struct ReplayResult {
  bool ok = false;
  std::string error;
  Report report;
  std::uint64_t frames_read = 0, decode_failures = 0;
  std::uint64_t imu_read = 0, bus_read = 0, truncated = 0;
  std::uint64_t imu_cut = 0;  // samples left out by ReplayOptions::gyro_cuts
  std::int64_t first_ns = 0, last_ns = 0;
  int width = 0, height = 0;
};

inline void csv_header(std::FILE* f, bool timing) {
  std::fputs(
      "t_ns,index,dt_ms,have_prev,far_pts,far_tracked,far_kept,far_fresh,floor_pts,floor_tracked,floor_kept,floor_fresh,"
      "kept_total,median_shift_px,no_motion,far_valid,far_turn_deg,far_spread_deg,floor_valid,floor_fwd_mm,floor_left_mm,"
      "floor_turn_deg,floor_pairs,floor_inliers,floor_quality,floor_rms_px,gyro_valid,gyro_covered,gyro_turn_deg,pan_valid,"
      "pan_deg,pan_change_deg,body_turn_valid,cam_minus_head_deg,state_valid,drive_pwm,range_valid,range_cm,command_valid,"
      "cmd_linear,cmd_angular,floor_calibrated,rot_source,rot_pitch_deg,rot_roll_deg",
      f);
  if (timing) std::fputs(",us_total,us_pyramid,us_corners,us_lk_forward,us_lk_back,us_fits", f);
  std::fputc('\n', f);
}

inline void csv_row(std::FILE* f, const FrameResult& r, bool timing) {
  const TrackerOut& c = r.cam;
  const double d = 180.0 / kPi;
  const double dt_ms = r.prev_t_ns != 0 ? static_cast<double>(r.t_ns - r.prev_t_ns) / 1e6 : 0.0;
  std::fprintf(f,
               "%lld,%llu,%.3f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.4f,%d,%d,%.4f,%.4f,%d,%.3f,%.3f,%.4f,%d,%d,%.3f,%.3f,%d,%.3f,%.4f,"
               "%d,%.3f,%.4f,%d,%.4f,%d,%.1f,%d,%.0f,%d,%.3f,%.3f,%d,%d,%.4f,%.4f",
               static_cast<long long>(r.t_ns), static_cast<unsigned long long>(r.index), dt_ms, c.have_prev ? 1 : 0,
               c.far.points, c.far.tracked, c.far.kept, c.far.fresh, c.floor.points, c.floor.tracked, c.floor.kept,
               c.floor.fresh, c.kept_total, c.median_shift_px, c.no_motion ? 1 : 0, c.far_valid ? 1 : 0, c.far_turn_rad * d,
               c.far_spread_rad * d, c.floor_valid ? 1 : 0, c.floor_fwd_m * 1000.0, c.floor_left_m * 1000.0,
               c.floor_turn_rad * d, c.floor_pairs, c.floor_inliers, c.floor_quality, c.floor_rms_px, r.gyro_valid ? 1 : 0,
               r.gyro_covered, r.gyro_turn_rad * d, r.pan_valid ? 1 : 0, r.pan_deg, r.pan_change_rad * d,
               r.body_turn_valid ? 1 : 0, r.cam_minus_head_rad * d, r.state_valid ? 1 : 0, r.drive_pwm, r.range_valid ? 1 : 0,
               r.range_cm, r.command_valid ? 1 : 0, r.cmd_linear, r.cmd_angular, r.floor_calibrated ? 1 : 0, c.rot_source,
               c.rot_pitch_rad * d, c.rot_roll_rad * d);
  if (timing) {
    std::fprintf(f, ",%.0f,%.0f,%.0f,%.0f,%.0f,%.0f", static_cast<double>(c.ns_total) / 1e3, static_cast<double>(c.ns_pyramid) / 1e3,
                 static_cast<double>(c.ns_corners) / 1e3, static_cast<double>(c.ns_lk_forward) / 1e3,
                 static_cast<double>(c.ns_lk_back) / 1e3, static_cast<double>(c.ns_fits) / 1e3);
  }
  std::fputc('\n', f);
}

// Writes each result as a CSV row.
class CsvSink : public ResultSink {
 public:
  CsvSink(std::FILE* f, bool timing) : f_(f), timing_(timing) { csv_header(f_, timing_); }
  void on_result(const FrameResult& r) override { csv_row(f_, r, timing_); }

 private:
  std::FILE* f_;
  bool timing_;
};

// Writes each result's odometry as a CSV row (odom_csv.hpp).
class OdomCsvSink : public ResultSink {
 public:
  explicit OdomCsvSink(std::FILE* f) : f_(f) { odom_csv_header(f_); }
  void on_result(const FrameResult& r) override { odom_csv_row(f_, r); }

 private:
  std::FILE* f_;
};

// Writes the odometry's stall window (OdomConfig::gain_stall_share) as a CSV row a frame: whether it held the gains, whether the frame could have taught
// them but for it, the window's frames, and the motor model's and the measurements' travel over them (docs/2026-12-22-stall-window-real.md).
class StallCsvSink : public ResultSink {
 public:
  explicit StallCsvSink(std::FILE* f) : f_(f) { std::fputs("t_ns,index,hold,open,n,model_mm,meas_mm\n", f_); }
  void on_result(const FrameResult& r) override {
    const OdomOut& o = r.odom;
    std::fprintf(f_, "%lld,%llu,%d,%d,%d,%.2f,%.2f\n", static_cast<long long>(r.t_ns), static_cast<unsigned long long>(r.index), o.gain_stall ? 1 : 0,
                 o.gain_open ? 1 : 0, o.stall_n, o.stall_model_m * 1000.0, o.stall_meas_m * 1000.0);
  }

 private:
  std::FILE* f_;
};

// Keeps the results.
class VectorSink : public ResultSink {
 public:
  void on_result(const FrameResult& r) override { results.push_back(r); }
  std::vector<FrameResult> results;
};

// Passes each result to two sinks (either may be null).
class TeeSink : public ResultSink {
 public:
  TeeSink(ResultSink* a, ResultSink* b) : a_(a), b_(b) {}
  void on_result(const FrameResult& r) override {
    if (a_ != nullptr) a_->on_result(r);
    if (b_ != nullptr) b_->on_result(r);
  }
  void on_odom_event(const FrameResult& r, std::uint32_t events) override {
    if (a_ != nullptr) a_->on_odom_event(r, events);
    if (b_ != nullptr) b_->on_odom_event(r, events);
  }

 private:
  ResultSink* a_;
  ResultSink* b_;
};

// Replays the recording in dir through a library with a fresh front end. Results go to sink.
inline ReplayResult replay_recording(const std::string& dir, const ReplayOptions& opt, ResultSink* sink) {
  ReplayResult res;
  if (opt.decoder == nullptr) {
    res.error = "no JPEG decoder";
    return res;
  }
  RecordingReader rd;
  if (!rd.open(dir, res.error)) return res;
  cv::setNumThreads(opt.threads);

  std::vector<unsigned char> grey(kMaxGrey);
  FrontEndParams front = opt.front;
  if (opt.core.twin_profile) front.derotate = false;  // the twin's gyro has no head pitch and no rolling shutter
  CvTracker tracker(opt.core.camera, front);
  if (opt.timing) tracker.set_clock(&boot_ns);
  Core core(opt.core, &tracker, sink);
  if (opt.timing) core.set_clock(&boot_ns);
  core.set_state_tap(opt.state_tap);
  core.set_attitude(opt.attitude);

  Item it;
  bool first = true;
  std::int64_t t_first = 0;
  std::uint64_t index = 0;
  std::size_t cut = 0;  // the gyro cut that comes next or is open, and whether the library was told of its restart
  bool cut_told = false;
  while (rd.next(it)) {
    if (first) {
      t_first = it.boot_ns;
      first = false;
    }
    if (opt.from_s > 0 && it.boot_ns < t_first + static_cast<std::int64_t>(opt.from_s * 1e9)) continue;
    if (opt.to_s > 0 && it.boot_ns > t_first + static_cast<std::int64_t>(opt.to_s * 1e9)) break;
    if (res.first_ns == 0) res.first_ns = it.boot_ns;
    res.last_ns = it.boot_ns;
    if (it.is_frame) {
      ++res.frames_read;
      int w = 0, h = 0;
      if (!opt.decoder->decode_half_grey(it.data, it.size, grey.data(), grey.size(), &w, &h)) {
        ++res.decode_failures;
        continue;
      }
      if (opt.frame_tap != nullptr) opt.frame_tap->on_frame(it.boot_ns, it.data, it.size, grey.data(), w, h);
      FrameIn in;
      in.t_ns = it.boot_ns;
      in.index = index++;
      in.grey = grey.data();
      in.width = w;
      in.height = h;
      res.width = w;
      res.height = h;
      const std::int64_t t0 = opt.timing ? boot_ns() : 0;
      core.on_frame(in);
      if (opt.timing) core.note_frame_cost(boot_ns() - t0);
      continue;
    }
    switch (it.kind) {
      case kEvState:
      case kEvIntent:
      case kEvBusEvent:
      case kEvControl: {
        BusIn in;
        in.t_ns = it.boot_ns;
        in.kind = it.kind;
        in.bytes = it.data;
        in.len = it.size;
        ++res.bus_read;
        core.on_bus(in);
        break;
      }
      case kEvImu: {
        if (opt.drop_imu) break;
        while (cut < opt.gyro_cuts.size() && it.boot_ns >= opt.gyro_cuts[cut].second) {
          ++cut;
          cut_told = false;
        }
        if (cut < opt.gyro_cuts.size() && it.boot_ns >= opt.gyro_cuts[cut].first) {
          if (!cut_told && it.boot_ns >= opt.gyro_cuts[cut].first + kCutNoticeNs) {
            ImuRestartIn in;
            in.t_ns = it.boot_ns;
            in.cause = 2;
            core.on_imu_restart(in);
            cut_told = true;
          }
          ++res.imu_cut;
          break;
        }
        ImuMsg m;
        if (!decode_imu(it.boot_ns, it.data, it.size, &m)) break;
        ImuIn in;
        in.t_ns = m.t_ns;
        in.report_id = m.report_id;
        in.accuracy = m.accuracy;
        in.sequence = m.sequence;
        in.count = m.count;
        for (int k = 0; k < 4; ++k) in.v[k] = m.v[k];
        ++res.imu_read;
        core.on_imu(in);
        break;
      }
      case kEvTof: {
        TofFrame tf;
        if (opt.tof_tap != nullptr && decode_tof(it.boot_ns, it.data, it.size, &tf)) opt.tof_tap->on_tof(tf);
        break;
      }
      case kEvImuRestart: {
        ImuRestartIn in;
        in.t_ns = it.boot_ns;
        in.cause = it.size >= 1 ? it.data[0] : 0;
        if (opt.drop_imu) break;
        if (in.cause != 3) core.on_imu_restart(in);  // cause 3: a Set Feature sent again, not a restart
        break;
      }
      default: break;  // stream notes
    }
  }
  core.flush();
  res.report = core.report();
  res.truncated = rd.truncated();
  res.ok = true;
  return res;
}

// The odometry filter's lines of the summary: what it used and refused, the flags, and its cost.
inline void print_odom_summary(std::FILE* f, const FrontEndStats& fe, bool timing) {
  if (fe.odom_steps == 0) return;
  static const char* const kNames[7] = {"floor fwd", "floor sideways", "floor turn", "far turn", "gyro", "sonar", "no motion"};
  std::fprintf(f, "odometry         %llu frames; measurements used/refused:", static_cast<unsigned long long>(fe.odom_steps));
  for (int k = 0; k < 7; ++k)
    std::fprintf(f, " %s %llu/%llu", kNames[k], static_cast<unsigned long long>(fe.odom_meas_used[k]),
                 static_cast<unsigned long long>(fe.odom_meas_gated[k]));
  std::fprintf(f, "; %llu let in with raised noise\n", static_cast<unsigned long long>(fe.odom_meas_used[7]));
  std::fprintf(f, "odometry flags   STUCK %llu events (%llu frames), SLIP %llu (%llu frames), VISION_LOST %llu, filter resets %llu; gyro-gap frames moving: heading by camera %llu, by the gyro's last rate %llu, by the model %llu\n",
               static_cast<unsigned long long>(fe.odom_stuck_events), static_cast<unsigned long long>(fe.odom_stuck_frames),
               static_cast<unsigned long long>(fe.odom_slip_events), static_cast<unsigned long long>(fe.odom_slip_frames),
               static_cast<unsigned long long>(fe.odom_vision_lost_events), static_cast<unsigned long long>(fe.odom_resets),
               static_cast<unsigned long long>(fe.odom_gap_frames[0]), static_cast<unsigned long long>(fe.odom_gap_frames[1]),
               static_cast<unsigned long long>(fe.odom_gap_frames[2]));
  if (timing) {
    std::fprintf(f, "odometry cost    %.2f us a frame (mean), %.2f us (max)\n",
                 static_cast<double>(fe.ns_odom_sum) / static_cast<double>(fe.odom_steps) / 1e3,
                 static_cast<double>(fe.ns_odom_max) / 1e3);
  }
}

// The summary of a run as text lines: what was read, what the front end found, and the correlations.
// Nothing in it depends on the clock unless the run was timed.
inline void print_replay_summary(std::FILE* f, const std::string& dir, const ReplayOptions& opt, const ReplayResult& r) {
  const Report& p = r.report;
  const FrontEndStats& fe = p.fe;
  const auto per = [](std::uint64_t a, std::uint64_t b) { return b > 0 ? 100.0 * static_cast<double>(a) / static_cast<double>(b) : 0.0; };
  std::fprintf(f, "recording        %s\n", dir.c_str());
  std::fprintf(f, "geometry         %s\n", geometry_text(opt.core.camera).c_str());
  std::fprintf(f, "settings         gyro_sign %.0f, pan_sign %.0f, gyro_gap %.0f ms, pan_lag %.1f ms, cv_threads %d\n", opt.core.gyro_sign,
               opt.core.pan_sign, static_cast<double>(opt.core.gyro_gap_ns) / 1e6, static_cast<double>(opt.core.pan_lag_ns) / 1e6,
               opt.threads);
  std::fprintf(f, "front end        corner_min_eig %.1f, fb %.2f px, still %.2f px, ransac %.2f px, min_kept %d, floor cells %d x %d, far cells %d x %d\n",
               opt.front.corner_min_eig, opt.front.fb_px, opt.front.still_px, opt.front.ransac_tol_px, opt.front.min_kept,
               opt.front.floor_cell_w, opt.front.floor_cell_h, opt.front.far_cell_w, opt.front.far_cell_h);
  std::fprintf(f, "span             %.3f s, image %d x %d\n", static_cast<double>(r.last_ns - r.first_ns) / 1e9, r.width, r.height);
  std::fprintf(f, "frames           %llu read, %llu decode failures, %llu with a frame before\n",
               static_cast<unsigned long long>(r.frames_read), static_cast<unsigned long long>(r.decode_failures),
               static_cast<unsigned long long>(fe.tracked_frames));
  std::fprintf(f, "imu              %llu samples, %llu restarts, %llu gyro samples refused (time went back), %llu dropped as spikes (a jump no body makes)\n",
               static_cast<unsigned long long>(r.imu_read), static_cast<unsigned long long>(p.imu_restarts),
               static_cast<unsigned long long>(p.gyro_refused), static_cast<unsigned long long>(p.gyro_spikes));
  std::fprintf(f, "bus              %llu messages, %llu that did not parse\n", static_cast<unsigned long long>(r.bus_read),
               static_cast<unsigned long long>(p.bus_undecoded));
  std::fprintf(f, "results          %llu\n", static_cast<unsigned long long>(fe.results));
  std::fprintf(f, "no motion seen   %llu frames (%.1f %% of the frames with a frame before)\n",
               static_cast<unsigned long long>(fe.no_motion_frames), per(fe.no_motion_frames, fe.tracked_frames));
  std::fprintf(f, "far turn         %llu frames\n", static_cast<unsigned long long>(fe.far_turn_frames));
  std::fprintf(f, "floor fit        %llu frames\n", static_cast<unsigned long long>(fe.floor_fit_frames));
  std::fprintf(f, "gyro             %llu frames with gyro, %llu without (gap or restart)\n",
               static_cast<unsigned long long>(fe.gyro_valid_frames), static_cast<unsigned long long>(fe.gyro_gap_frames));
  std::fprintf(f, "pan              %llu frames with a pan angle\n", static_cast<unsigned long long>(fe.pan_valid_frames));
  std::fprintf(f, "gyro vs camera   n %llu, correlation %.4f, slope %.4f (camera turn less the head's, on gyro)\n",
               static_cast<unsigned long long>(p.gyro_vs_camera.n), p.gyro_vs_camera.corr(), p.gyro_vs_camera.slope());
  std::fprintf(f, "pan vs camera    n %llu, correlation %.4f, slope %.4f (far-field turn on the head's pan change)\n",
               static_cast<unsigned long long>(p.pan_vs_camera.n), p.pan_vs_camera.corr(), p.pan_vs_camera.slope());
  print_odom_summary(f, fe, opt.timing);
  if (opt.timing && fe.frames > 0) {
    const double n = static_cast<double>(fe.frames);
    std::fprintf(f, "cost per frame   front end mean %.2f ms, max %.2f ms; pyramid %.2f, corners %.2f, lk forward %.2f, lk back %.2f, fits %.2f (mean ms)\n",
                 static_cast<double>(fe.ns_total_sum) / n / 1e6, static_cast<double>(fe.ns_total_max) / 1e6,
                 static_cast<double>(fe.ns_pyramid_sum) / n / 1e6, static_cast<double>(fe.ns_corners_sum) / n / 1e6,
                 static_cast<double>(fe.ns_lk_forward_sum) / n / 1e6, static_cast<double>(fe.ns_lk_back_sum) / n / 1e6,
                 static_cast<double>(fe.ns_fits_sum) / n / 1e6);
    std::fprintf(f, "(timed run: these lines differ from run to run)\n");
  }
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_REPLAY_HPP
