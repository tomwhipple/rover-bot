// pi/slam/pose_encode.hpp: the filter's estimate as robo-control's PoseEstimate (schemas/robo_v1.proto,
// docs/interfaces.md section 9), serialised without a protobuf library: `encode_pose` writes one message
// into a caller's buffer and allocates nothing.
//
//   header        source_time_ns (UTC, when this message was made), synced, seq
//   map_id        empty until a map exists (the mapper, rover-bot#44, sets it); map_revision 0
//   stamp_ns      the frame's exposure start, on UTC (stamp_clock = TIME_BASE_UTC): the boot-clock time of the
//                 frame plus the offset between the two clocks read together at publication
//   map_pose      the filter's pose; odom_pose the same (nothing corrects against a map yet): x forward, y
//                 left, yaw counter-clockwise, metres and radians, from where the filter started
//   covariance    the 3 x 3 of (x, y, yaw), row-major, float
//   forward_mps, turn_radps      the filter's speeds
//   surface_gains gain_left, gain_right (m/s per volt), deadband_v
//   state         the worst flag: LOST, else STUCK, else SLIPPING, else TRACKING
//   flags         "STUCK", "SLIP", "VISION_LOST", "LOST", "UNCERTAIN", "TILTED" (the IMU says the body has left level: tilt_watch.hpp; the state
//                 stays TRACKING: the pose is fine, the body is not), "MAP_UNVERIFIED", "MAP_CORRECTED"
//   sources       what contributed this frame: "camera" (a floor, far-field or no-motion measurement was used),
//                 "imu" (the gyro), "sonar", "wheels" (the wheels were driven: the motor model moved the pose)
//
// Fixed buffer: kMaxPoseBytes holds the largest message this writes (every flag and source, a 64-byte map id);
// the host test checks it.
#ifndef ROVER_SLAM_POSE_ENCODE_HPP
#define ROVER_SLAM_POSE_ENCODE_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "frame_origin.hpp"
#include "odometry.hpp"
#include "pb_encode.hpp"

namespace rover {
namespace slam {

// Field numbers of robo_v1.proto's Header, Pose2D and PoseEstimate.
namespace pose_wire {
constexpr std::uint32_t kHdrSourceTime = 1, kHdrSynced = 2, kHdrSeq = 3;
constexpr std::uint32_t kPoseHeader = 1, kPoseMapId = 2, kPoseMapRevision = 3, kPoseStamp = 4, kPoseStampClock = 5,
                        kPoseMapPose = 6, kPoseOdomPose = 7, kPoseCovariance = 8, kPoseForward = 9, kPoseTurn = 10,
                        kPoseGains = 11, kPoseState = 12, kPoseFlags = 13, kPoseSources = 14;
constexpr std::uint32_t kTimeBaseUtc = 1;
// PoseState
constexpr std::uint32_t kStateTracking = 1, kStateSlipping = 2, kStateStuck = 3, kStateLost = 4;
}  // namespace pose_wire

constexpr std::size_t kMaxMapIdBytes = 64;
constexpr std::size_t kMaxPoseBytes = 512;

// What the caller adds to the filter's output.
struct PoseStamp {
  std::uint64_t source_time_ns = 0;  // UTC now
  bool synced = false;               // whether that clock is known to be synchronised
  std::uint64_t seq = 0;             // per publisher, per topic, from 1
  std::uint64_t stamp_ns = 0;        // UTC of the frame's exposure start
  const char* map_id = "";           // at most kMaxMapIdBytes
  std::uint64_t map_revision = 0;
  // A run that goes on with a saved map (--continue-map): map_pose is the filter's pose carried into the map's frame
  // (frame_origin.hpp), odom_pose stays the filter's own, and the flag MAP_UNVERIFIED says that nothing has checked
  // the rover is where the saved map was left.
  FrameOrigin origin;
  bool unverified = false;
  // The map was corrected a moment ago (live_correction.hpp): map_pose may have jumped. Flag "MAP_CORRECTED", for a few seconds
  // (the schema's map_pose says it can jump; this says when).
  bool corrected = false;
};

// PoseState: the worst of the flags.
inline std::uint32_t pose_state_of(std::uint32_t flags) {
  if (flags & kFlagLost) return pose_wire::kStateLost;
  if (flags & kFlagStuck) return pose_wire::kStateStuck;
  if (flags & kFlagSlip) return pose_wire::kStateSlipping;
  return pose_wire::kStateTracking;
}

constexpr std::uint32_t kCameraMeasurements = kMeasFloorFwd | kMeasFloorLeft | kMeasFloorTurn | kMeasFarTurn | kMeasNoMotion;

// Writes the PoseEstimate for `o` into buf (cap bytes); returns its size, or 0 when it does not fit.
inline std::size_t encode_pose(const OdomOut& o, const PoseStamp& st, unsigned char* buf, std::size_t cap) {
  using namespace pose_wire;
  pb_out::Writer w(buf, cap);

  std::size_t m = w.begin(kPoseHeader);
  w.varint_field(kHdrSourceTime, st.source_time_ns);
  w.bool_field(kHdrSynced, st.synced);
  w.varint_field(kHdrSeq, st.seq);
  w.end(m);

  std::size_t id_len = std::strlen(st.map_id);
  if (id_len > kMaxMapIdBytes) id_len = kMaxMapIdBytes;
  w.string_field(kPoseMapId, st.map_id, id_len);
  w.varint_field(kPoseMapRevision, st.map_revision);
  w.varint_field(kPoseStamp, st.stamp_ns);
  w.varint_field(kPoseStampClock, kTimeBaseUtc);

  double mx = o.x, my = o.y, mh = o.heading, mcov[9];
  for (int k = 0; k < 9; ++k) mcov[k] = o.pose_cov[k];
  st.origin.apply(&mx, &my, &mh, mcov);  // unchanged without an origin
  const float x = static_cast<float>(o.x), y = static_cast<float>(o.y), yaw = static_cast<float>(o.heading);
  const float map_xyz[3] = {static_cast<float>(mx), static_cast<float>(my), static_cast<float>(mh)};
  const float odom_xyz[3] = {x, y, yaw};
  for (const std::uint32_t field : {kPoseMapPose, kPoseOdomPose}) {  // the same unless a saved map's frame was given
    const float* v = field == kPoseMapPose ? map_xyz : odom_xyz;
    m = w.begin(field);
    w.float_field(1, v[0]);
    w.float_field(2, v[1]);
    w.float_field(3, v[2]);
    w.end(m);
  }

  float cov[9];
  for (int k = 0; k < 9; ++k) cov[k] = static_cast<float>(mcov[k]);
  w.packed_floats(kPoseCovariance, cov, 9);
  w.float_field(kPoseForward, static_cast<float>(o.v));
  w.float_field(kPoseTurn, static_cast<float>(o.w));

  // map<string, float>: entries in key order, as the library's deterministic serialiser writes them
  const struct {
    const char* key;
    float value;
  } gains[] = {{"deadband_v", static_cast<float>(o.deadband)},
               {"gain_left", static_cast<float>(o.gain_l)},
               {"gain_right", static_cast<float>(o.gain_r)}};
  for (const auto& g : gains) {
    m = w.begin(kPoseGains);
    w.string_always(1, g.key, std::strlen(g.key));
    w.float_always(2, g.value);
    w.end(m);
  }

  w.varint_field(kPoseState, pose_state_of(o.flags));
  const struct {
    std::uint32_t bit;
    const char* name;
  } flag_names[] = {{kFlagStuck, "STUCK"}, {kFlagSlip, "SLIP"}, {kFlagVisionLost, "VISION_LOST"}, {kFlagLost, "LOST"},
                {kFlagUncertain, "UNCERTAIN"}, {kFlagTilted, "TILTED"}};
  for (const auto& f : flag_names) {
    if (o.flags & f.bit) w.string_always(kPoseFlags, f.name, std::strlen(f.name));
  }
  if (st.unverified) w.string_always(kPoseFlags, "MAP_UNVERIFIED", 14);
  if (st.corrected) w.string_always(kPoseFlags, "MAP_CORRECTED", 13);
  if (o.used & kCameraMeasurements) w.string_always(kPoseSources, "camera", 6);
  if (o.used & kMeasGyro) w.string_always(kPoseSources, "imu", 3);
  if (o.used & kMeasSonar) w.string_always(kPoseSources, "sonar", 5);
  if (o.driven) w.string_always(kPoseSources, "wheels", 6);
  return w.size();
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_POSE_ENCODE_HPP
