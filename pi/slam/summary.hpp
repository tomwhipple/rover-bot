// pi/slam/summary.hpp: a run's Summary as "key=value" lines, for meta.txt and for the text printed on
// exit, so that the two say the same.
#ifndef ROVER_SLAM_SUMMARY_HPP
#define ROVER_SLAM_SUMMARY_HPP

#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "slam_app.hpp"

namespace rover {
namespace slam {

using KeyValues = std::vector<std::pair<std::string, std::string>>;

namespace summary_detail {

inline std::string num(std::uint64_t v) { return std::to_string(v); }
inline std::string num(std::int64_t v) { return std::to_string(v); }
inline std::string dec(double v, int digits = 3) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.*f", digits, v);
  return buf;
}
inline std::string ms(std::int64_t ns) { return dec(static_cast<double>(ns) / 1e6, 2); }

}  // namespace summary_detail

// duration_s: the run, from the first thread's start to the last one's end. bytes: what the recording
// holds (0 when nothing was recorded).
inline KeyValues summary_pairs(const Summary& s, double duration_s, std::uint64_t bytes) {
  using namespace summary_detail;
  KeyValues kv;
  const auto add = [&](const char* k, const std::string& v) { kv.emplace_back(k, v); };
  add("duration_s", dec(duration_s));
  add("frames_received", num(s.frames_received));
  add("frames_per_s", dec(duration_s > 0 ? static_cast<double>(s.frames_received) / duration_s : 0, 2));
  add("frames_without_sensor_time", num(s.frames_without_sensor_time));
  add("frames_repeated", num(s.frames_repeated));  // the last frame again: not recorded, not used (rover-bot#240 gap 7)
  add("frames_stale", num(s.frames_stale));        // too old on arrival: not recorded, not used
  // A frame without a sensor time cannot be judged stale (rovercam leaves the stamp out when it is not believable, e.g. over 2 s old): it passed as live.
  add("camera_state", (s.camera_words[0] != '\0' ? std::string(s.camera_words) : std::string("camera off")) +
                          (s.frames_without_sensor_time > 0 ? "; " + num(s.frames_without_sensor_time) + " frames without a sensor time passed unjudged"
                                                             : std::string()));
  add("frames_written", num(s.rec_frames_written));
  add("frames_dropped_recorder_queue", num(s.frames_dropped_recorder));
  add("frames_dropped_core_queue", num(s.frames_dropped_core));
  add("frames_decoded", num(s.frames_decoded));
  add("decode_failures", num(s.decode_failures));
  add("decode_mean_ms", ms(s.frames_decoded > 0 ? s.decode_total_ns / static_cast<std::int64_t>(s.frames_decoded) : 0));
  add("decode_max_ms", ms(s.decode_max_ns));
  add("queue_high_water_recorder_frames", num(s.rec_frames_high_water));
  add("queue_high_water_core_frames", num(s.core_frames_high_water));
  add("stream_connects", num(s.stream_connects));
  add("stream_disconnects", num(s.stream_disconnects));
  add("stream_failed_connects", num(s.stream_failed_connects));
  add("stream_refused", num(s.stream_refused));
  add("stream_stalls", num(s.stream_stalls));
  add("stream_parts_dropped", num(s.stream_parts_dropped));
  add("stream_bytes", num(s.stream_bytes));
  // "yes" only when reports arrived: a device node that opened and said nothing is not an IMU that is there (rover-bot#240).
  // A gyro that answered and then went quiet is not "yes" either: its bus hung (the IMU thread was left behind at the stop), or it was silent at the end.
  if (s.imu_present && s.imu_reports > 0 && s.imu_left_behind)
    add("imu", "FAILED: its bus hung (the IMU thread did not end at the stop and was left behind) after " + num(s.imu_reports) + " reports: NO GYRO at the end");
  else if (s.imu_present && s.imu_reports > 0 && s.imu_silent_at_stop_s >= 0)
    add("imu", "FAILED: no report in the last " + dec(s.imu_silent_at_stop_s, 1) + " s before the stop, " + num(s.imu_reports) + " reports before: NO GYRO at the end");
  else if (s.imu_present && s.imu_reports > 0) add("imu", "yes: answering, " + num(s.imu_reports) + " reports");
  else if (s.imu_present) add("imu", "absent: no report in " + dec(duration_s, 0) + " s (the device opened, nothing answered): NO GYRO");
  else if (s.imu_reports > 0) add("imu", "no (a simulated gyro)");
  else add("imu", "no: NO GYRO");
  add("bus_threads_abandoned", num(s.bus_threads_abandoned));
  add("tof_state", s.tof_expected ? std::string(s.tof_words) : std::string("off"));  // "on" only once a ranging frame arrived (rover-bot#240 gap 4)
  if (s.imu_present) {
    add("imu_samples", num(s.imu_samples));
    add("imu_samples_written", num(s.rec_imu_written));
    add("imu_dropped_recorder_queue", num(s.imu_dropped_recorder));
    add("imu_dropped_core_queue", num(s.imu_dropped_core));
    add("queue_high_water_recorder_imu", num(s.rec_imu_high_water));
    // Every restart there was, as slam-info counts them in the recording (each makes one restart
    // event): the reader starting the hub over, and the hub restarting by itself.
    add("imu_restarts", num(s.imu_stats.restarts + s.imu_stats.unsolicited_resets));
    add("imu_restarts_by_reader", num(s.imu_stats.restarts));
    add("imu_unsolicited_resets", num(s.imu_stats.unsolicited_resets));
    add("imu_attempts", num(s.imu_stats.attempts));
    add("imu_re_enables", num(s.imu_stats.re_enables));
    add("imu_bad_feature_responses", num(s.imu_stats.bad_feature_responses));
    add("imu_write_retries", num(s.imu_stats.write_retries));
    add("imu_resets_held_back", num(s.imu_stats.deferred_resets));
    add("imu_restart_events_written", num(s.rec_imu_restarts_written));
    add("imu_read_errors", num(s.imu_stats.read_errors));
    add("imu_bad_packets", num(s.imu_stats.bad_packets));
    add("imu_implausible", num(s.imu_stats.implausible));
    const struct {
      const char* name;
      std::uint8_t id;
    } reports[] = {{"game_rv", bno08x::kReportGameRotationVector},
                   {"gyro", bno08x::kReportGyroscope},
                   {"accel", bno08x::kReportAccelerometer}};
    for (const auto& r : reports) {
      const bno08x::ReportStats& rs = s.imu_stats.report[r.id];
      const std::string p = std::string("imu_") + r.name + "_";
      kv.emplace_back(p + "count", num(rs.count));
      kv.emplace_back(p + "lost", num(rs.lost));
      kv.emplace_back(p + "hub_interval_us", num(static_cast<std::uint64_t>(rs.interval_us)));
      kv.emplace_back(p + "max_gap_ms", ms(rs.max_sample_gap_ns));
    }
  }
  add("bus_messages", num(s.bus_received));
  add("bus_messages_written", num(s.rec_bus_written));
  add("bus_oversize", num(s.bus_oversize));
  add("bus_dropped_recorder_queue", num(s.bus_dropped_recorder));
  add("queue_high_water_recorder_bus", num(s.rec_bus_high_water));
  add("recording", s.recording ? "yes" : "no");
  add("recorder_failed", s.rec_failed ? "yes" : "no");
  add("recorder_lost_after_failure", num(s.rec_lost_to_failure));
  add("recorder_max_write_ms", ms(s.rec_max_write_ns));
  add("recorder_slow_writes", num(s.rec_slow_writes));
  add("stream_notes_written", num(s.rec_notes_written));
  add("bytes_written", num(bytes));
  add("bytes_per_min", dec(duration_s > 0 ? static_cast<double>(bytes) / duration_s * 60.0 : 0, 0));
  add("core_frames_taken", num(s.core_frames_taken));
  add("core_frame_latency_mean_ms",
      ms(s.core_frames_taken > 0 ? s.core_frame_latency_sum_ns / static_cast<std::int64_t>(s.core_frames_taken) : 0));
  add("core_frame_latency_max_ms", ms(s.core_frame_latency_max_ns));
  add("core_frame_max_gap_ms", ms(s.core.frames.max_gap_ns));
  add("core_frame_times_backwards", num(s.core.frames.backwards));
  add("core_frame_size_changes", num(s.core.frame_size_changes));
  add("core_imu_times_backwards",
      num(s.core.imu[0].backwards + s.core.imu[1].backwards + s.core.imu[2].backwards + s.core.imu[3].backwards));
  add("core_bus_max_gap_ms", ms(s.core.bus.max_gap_ns));
  add("core_bus_times_backwards", num(s.core.bus.backwards));
  // The front end (rover-bot#42): its cost per frame against the budget of 14 ms on two OpenCV threads.
  const FrontEndStats& fe = s.core.fe;
  const std::int64_t n = static_cast<std::int64_t>(fe.frames > 0 ? fe.frames : 1);
  add("frontend", fe.frames > 0 ? "on" : "off");
  if (fe.frames > 0) {
    add("frontend_frames", num(fe.frames));
    add("frontend_frames_with_previous", num(fe.tracked_frames));
    add("frontend_cost_mean_ms", ms(fe.ns_total_sum / n));
    add("frontend_cost_max_ms", ms(fe.ns_total_max));
    add("frontend_pyramid_mean_ms", ms(fe.ns_pyramid_sum / n));
    add("frontend_corners_mean_ms", ms(fe.ns_corners_sum / n));
    add("frontend_lk_forward_mean_ms", ms(fe.ns_lk_forward_sum / n));
    add("frontend_lk_back_mean_ms", ms(fe.ns_lk_back_sum / n));
    add("frontend_fits_mean_ms", ms(fe.ns_fits_sum / n));
    add("core_frame_cost_mean_ms", ms(fe.core_frame_ns_sum / n));
    add("core_frame_cost_max_ms", ms(fe.core_frame_ns_max));
    add("frontend_no_motion_frames", num(fe.no_motion_frames));
    add("frontend_floor_fit_frames", num(fe.floor_fit_frames));
    add("frontend_far_turn_frames", num(fe.far_turn_frames));
    add("frontend_results", num(fe.results));
    add("frontend_gyro_valid_frames", num(fe.gyro_valid_frames));
    add("frontend_gyro_gap_frames", num(fe.gyro_gap_frames));
    add("gyro_spikes_dropped", num(s.core.gyro_spikes));
    add("frontend_gyro_vs_camera_n", num(static_cast<std::uint64_t>(s.core.gyro_vs_camera.n)));
    add("frontend_gyro_vs_camera_corr", dec(s.core.gyro_vs_camera.corr(), 4));
    add("frontend_cv_threads", num(static_cast<std::int64_t>(s.frontend_threads)));
  }
  // The odometry filter (odometry.hpp): its cost per frame, the measurements it used and refused, the flags.
  if (fe.odom_steps > 0) {
    const double m = static_cast<double>(fe.odom_steps);
    add("odom_steps", num(fe.odom_steps));
    add("odom_cost_mean_us", dec(static_cast<double>(fe.ns_odom_sum) / m / 1e3, 2));
    add("odom_cost_max_us", dec(static_cast<double>(fe.ns_odom_max) / 1e3, 2));
    static const char* const kNames[8] = {"floor_fwd", "floor_left", "floor_turn", "far_turn", "gyro", "sonar", "no_motion", "reacquired"};
    for (int k = 0; k < 8; ++k) {
      add((std::string("odom_used_") + kNames[k]).c_str(), num(fe.odom_meas_used[k]));
      if (k < 7) add((std::string("odom_gated_") + kNames[k]).c_str(), num(fe.odom_meas_gated[k]));
    }
    add("odom_stuck_events", num(fe.odom_stuck_events));
    add("odom_stuck_frames", num(fe.odom_stuck_frames));
    add("odom_slip_events", num(fe.odom_slip_events));
    add("odom_slip_frames", num(fe.odom_slip_frames));
    add("odom_vision_lost_events", num(fe.odom_vision_lost_events));
    add("odom_resets", num(fe.odom_resets));
    add("odom_gap_frames_camera", num(fe.odom_gap_frames[0]));
    add("odom_gap_frames_gyro_rate", num(fe.odom_gap_frames[1]));
    add("odom_gap_frames_model", num(fe.odom_gap_frames[2]));
  }
  // The pose message on the bus (pose_publisher.hpp): what the bus thread did with the filter's results.
  add("pose_published_on_bus", s.pose_on ? "yes" : "no");
  if (s.pose_on) {
    const PoseStats& p = s.pose;
    const std::int64_t np = static_cast<std::int64_t>(p.published > 0 ? p.published : 1);
    add("pose_published", num(p.published));
    add("pose_per_s", dec(duration_s > 0 ? static_cast<double>(p.published) / duration_s : 0, 2));
    add("pose_skipped", num(p.skipped));
    add("pose_invalid", num(p.invalid));
    add("pose_dropped_queue", num(s.pose_dropped_queue));
    add("pose_encode_failures", num(p.encode_failures));
    add("pose_put_failures", num(p.put_failures));
    add("pose_encode_mean_us", dec(static_cast<double>(p.encode_ns_sum) / static_cast<double>(np) / 1e3, 2));
    add("pose_encode_max_us", dec(static_cast<double>(p.encode_ns_max) / 1e3, 2));
    add("pose_put_mean_us", dec(static_cast<double>(p.put_ns_sum) / static_cast<double>(np) / 1e3, 2));
    add("pose_put_max_us", dec(static_cast<double>(p.put_ns_max) / 1e3, 2));
    add("pose_frame_to_bus_mean_ms", ms(p.lag_ns_sum / np));
    add("pose_frame_to_bus_max_ms", ms(p.lag_ns_max));
  }
  // The sonar map (map_service.hpp, map_publisher.hpp): the mapper's counts, rs-map's, and what the bus thread sent.
  add("map_on", s.map_on ? "yes" : "no");
  if (s.map_on) {
    const MapStats& m = s.mapper;
    const MapWorkerStats& w = s.map_worker;
    add("map_events", num(w.events));
    add("map_events_dropped", num(s.map_events_dropped));
    add("map_states", num(m.states));
    add("map_readings", num(m.readings));
    add("map_used", num(m.used));
    add("map_skipped_lost", num(m.skip_lost));
    add("map_skipped_uncertain", num(m.skip_uncertain));
    add("map_tiles", num(s.map_tiles));
    add("map_revision", num(s.map_revision));
    add("map_cells_changed", num(m.cells_changed));
    add("map_batches", num(w.batches));
    add("map_batch_tiles", num(w.batch_tiles));
    add("map_batches_deferred", num(w.deferred));
    add("map_tile_drops", num(w.tile_drops));
    const std::int64_t nu = static_cast<std::int64_t>(m.timed > 0 ? m.timed : 1);
    const std::int64_t nb = static_cast<std::int64_t>(w.batches > 0 ? w.batches : 1);
    add("map_update_mean_us", dec(static_cast<double>(m.ns_sum) / static_cast<double>(nu) / 1e3, 2));
    add("map_update_max_us", dec(static_cast<double>(m.ns_max) / 1e3, 2));
    add("map_step_max_us", dec(static_cast<double>(w.step_ns_max) / 1e3, 2));
    add("map_batch_mean_us", dec(static_cast<double>(w.publish_ns_sum) / static_cast<double>(nb) / 1e3, 2));
    add("map_batch_max_us", dec(static_cast<double>(w.publish_ns_max) / 1e3, 2));
  }
  add("map_published_on_bus", s.map_published ? "yes" : "no");
  if (s.map_published) {
    const MapPubStats& p = s.map_pub;
    const std::int64_t nm = static_cast<std::int64_t>(p.messages > 0 ? p.messages : 1);
    const std::int64_t na = static_cast<std::int64_t>(p.batches > 0 ? p.batches : 1);
    add("map_msgs", num(p.messages));
    add("map_msg_bytes", num(p.bytes));
    add("map_msg_largest", num(static_cast<std::uint64_t>(p.largest_message)));
    add("map_sets_first_full", num(p.first_full));
    add("map_sets_redraw_full", num(p.redraw_full));
    add("map_sets_incremental", num(p.incremental));
    add("map_sets_timed_full", num(p.timed_full));
    add("map_requests", num(p.requests));
    add("map_answers", num(p.answers));
    add("map_requests_refused", num(p.refused_bad + p.refused_map + p.refused_layers + p.refused_throttled));
    add("map_tiles_sent", num(p.tiles_sent));
    add("map_encode_failures", num(p.encode_failures));
    add("map_put_failures", num(p.put_failures));
    add("map_mirror_refused", num(p.tiles_refused));
    add("map_apply_mean_us", dec(static_cast<double>(p.apply_ns_sum) / static_cast<double>(na) / 1e3, 2));
    add("map_apply_max_us", dec(static_cast<double>(p.apply_ns_max) / 1e3, 2));
    add("map_encode_mean_us", dec(static_cast<double>(p.encode_ns_sum) / static_cast<double>(nm) / 1e3, 2));
    add("map_encode_max_us", dec(static_cast<double>(p.encode_ns_max) / 1e3, 2));
    add("map_put_mean_us", dec(static_cast<double>(p.put_ns_sum) / static_cast<double>(nm) / 1e3, 2));
    add("map_put_max_us", dec(static_cast<double>(p.put_ns_max) / 1e3, 2));
  }
  return kv;
}

inline void print_summary(std::FILE* out, const KeyValues& kv) {
  for (const auto& p : kv) std::fprintf(out, "  %s = %s\n", p.first.c_str(), p.second.c_str());
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SUMMARY_HPP
