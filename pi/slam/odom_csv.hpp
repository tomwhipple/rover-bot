// pi/slam/odom_csv.hpp: the odometry filter's outputs as CSV, one row a frame (`slam-replay --odom FILE`,
// `roverslam --record DIR` writes DIR/odom.csv). Fixed formats: the same input gives the same bytes.
//
// Columns (angles in degrees, positive to the left; lengths in millimetres unless the name says m):
//   t_ns          the frame's time, boot clock          index   the stream's frame count
//   dt_ms         since the frame before (0 for the first)
//   x_mm, y_mm, heading_deg   the pose in the odometry frame (starts at 0, 0, 0; x ahead, y left)
//   sd_x_mm, sd_y_mm, sd_heading_deg   its standard deviations (from the covariance's diagonal)
//   cov_xy_mm2    the x-y covariance, mm^2
//   v_mps, w_dps  forward speed, turning speed (deg/s)       sd_v_mps, sd_w_dps  their standard deviations
//   gain_l, gain_r   the motor model's gains, m/s per volt   deadband_v   its deadband, V
//   sd_gain_l, sd_gain_r   the gains' standard deviations    bias_dps   the gyro's yaw bias, deg/s
//   model_v_mps   the motor model's target speed over the frame (gains from before the frame's updates)
//   pred_v_mps    the speed the model expected (with the lag) before any measurement
//   meas_v_mps    the floor fit's forward motion over dt, when there was one (else 0)
//   slip_ratio    meas_v / pred_v while both are over 5 cm/s (else 0)
//   stuck_s       how long the STUCK conditions have held, s
//   flags         bit 0 STUCK, 1 SLIP, 2 VISION_LOST, 3 LOST     events   the bits of OdomEvent that changed on this frame
//   used, gated   the measurements applied / offered and refused, as bits: 1 floor forward, 2 floor
//                 sideways check, 4 floor turn, 8 far-field turn, 16 gyro, 32 sonar, 64 no motion,
//                 128 (used only) one was let in with raised noise after repeated refusals
//   driven        1 when the wheels are driven above the model's deadband
//   imu_rms      the gyro's 1.5 to 6 Hz band rms over the half second to the frame, rad/s (0 when the window was not whole)
//   imu_quiet_s   how long that has been under imu_rest_rms with the wheels driven     imu_stuck  1 when the IMU's witness raised and holds STUCK
//   ds_v_mps, ds_q   the drive's own camera speed and its quality, 0 to 1 (drive_scale.hpp; both 0 when slam_drive_scale is off or the drive has none);
//                 a frame on which it was applied has bit 256 in `used`, one on which the filter's gate refused it in `gated`
#ifndef ROVER_SLAM_ODOM_CSV_HPP
#define ROVER_SLAM_ODOM_CSV_HPP

#include <cmath>
#include <cstdio>

#include "camera_model.hpp"
#include "frame_result.hpp"

namespace rover {
namespace slam {

// The header line, with its line end (published as rec/table/odom's columns, rec_publish.hpp).
constexpr const char kOdomCsvHeader[] =
      "t_ns,index,dt_ms,x_mm,y_mm,heading_deg,sd_x_mm,sd_y_mm,sd_heading_deg,cov_xy_mm2,v_mps,w_dps,sd_v_mps,sd_w_dps,"
      "gain_l,gain_r,deadband_v,sd_gain_l,sd_gain_r,bias_dps,model_v_mps,pred_v_mps,meas_v_mps,slip_ratio,stuck_s,"
      "flags,events,used,gated,driven,imu_rms,imu_quiet_s,imu_stuck,gap_src,ds_v_mps,ds_q\n";

inline void odom_csv_header(std::FILE* f) { std::fputs(kOdomCsvHeader, f); }

// A row is at most this long (36 numbers; the widest are a few dozen characters).
constexpr std::size_t kOdomCsvRowMax = 1024;

// The row, with its line end, into buf (cap kOdomCsvRowMax); returns its length (cut to cap - 1 when it would not fit, never in practice).
inline std::size_t odom_csv_format(char* buf, std::size_t cap, const FrameResult& r) {
  const OdomOut& o = r.odom;
  const double d = 180.0 / kPi;
  const double dt_ms = r.prev_t_ns != 0 ? static_cast<double>(r.t_ns - r.prev_t_ns) / 1e6 : 0.0;
  const int n = std::snprintf(buf, cap, "%lld,%llu,%.3f,%.3f,%.3f,%.4f,%.3f,%.3f,%.4f,%.3f,%.5f,%.4f,%.5f,%.4f,%.5f,%.5f,%.4f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.3f,%.3f,%u,%u,%u,%u,%d,%.5f,%.2f,%d,%d,%.4f,%.3f\n",
               static_cast<long long>(r.t_ns), static_cast<unsigned long long>(r.index), dt_ms, o.x * 1000.0, o.y * 1000.0,
               o.heading * d, std::sqrt(o.pose_cov[0]) * 1000.0, std::sqrt(o.pose_cov[4]) * 1000.0,
               std::sqrt(o.pose_cov[8]) * d, o.pose_cov[1] * 1e6, o.v, o.w * d, o.sigma_v, o.sigma_w * d, o.gain_l, o.gain_r,
               o.deadband, o.sigma_gain_l, o.sigma_gain_r, o.gyro_bias * d, o.model_v, o.pred_v, o.meas_v, o.slip_ratio,
               o.stuck_s, o.flags, o.events, o.used, o.gated, o.driven ? 1 : 0, o.imu_rms, o.imu_quiet_s, o.imu_stuck ? 1 : 0, o.gap_source,
               o.ds_speed, o.ds_quality);
  if (n < 0) return 0;
  return static_cast<std::size_t>(n) < cap ? static_cast<std::size_t>(n) : cap - 1;
}

inline void odom_csv_row(std::FILE* f, const FrameResult& r) {
  char buf[kOdomCsvRowMax];
  const std::size_t n = odom_csv_format(buf, sizeof buf, r);
  std::fwrite(buf, 1, n, f);
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_ODOM_CSV_HPP
