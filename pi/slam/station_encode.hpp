// pi/slam/station_encode.hpp: the station graph and the keyframes as robo-control's MapStations and Keyframe
// (schemas/robo_v1.proto, docs/interfaces.md section 9), serialised with the hand-written writer of pb_encode.hpp:
// no protobuf library, a caller's buffer. sim/tests/test_station_wire.py holds the bytes to the library's own
// serialisation (test_station_publish --emit).
//
// MapStations carries the WHOLE graph every time (the schema: a station is never sent alone), as `parts` when it
// would pass the schema's 32 KiB: kStationsPerPart stations and the edges that end in them per part. Until matching
// exists the edges are the chain of consecutive stations ("odometry", `relative` = the later in the earlier's frame,
// sigma_m from the covariance).
#ifndef ROVER_SLAM_STATION_ENCODE_HPP
#define ROVER_SLAM_STATION_ENCODE_HPP

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "map_encode.hpp"
#include "pb_encode.hpp"
#include "pose_encode.hpp"

namespace rover {
namespace slam {

namespace station_wire {
// Station
constexpr std::uint32_t kStId = 1, kStPose = 2, kStStamp = 3, kStKeyframes = 4;
// StationEdge
constexpr std::uint32_t kEdFrom = 1, kEdTo = 2, kEdKind = 3, kEdRelative = 4, kEdSigma = 5;
// MapStations
constexpr std::uint32_t kMsHeader = 1, kMsMapId = 2, kMsRevision = 3, kMsStations = 4, kMsEdges = 5, kMsPart = 6, kMsParts = 7, kMsClock = 8;
// Keyframe
constexpr std::uint32_t kKfHeader = 1, kKfMapId = 2, kKfId = 3, kKfStation = 4, kKfPose = 5, kKfPan = 6, kKfCapture = 7, kKfClock = 8, kKfCamera = 9,
                        kKfUrl = 10, kKfRevision = 11;
// CameraModel
constexpr std::uint32_t kCmName = 1, kCmWidth = 2, kCmHeight = 3, kCmFx = 4, kCmFy = 5, kCmCx = 6, kCmCy = 7, kCmDistModel = 8, kCmDist = 9,
                        kCmMountX = 10, kCmMountH = 11, kCmMountPitch = 12;
}  // namespace station_wire

constexpr std::size_t kStationsPerPart = 150;       // 150 stations with 8 keyframes each and an edge each: under 12 KB
constexpr std::size_t kMaxStationKeyframeIds = 8;
constexpr std::size_t kMaxStationsBytes = std::size_t{32} * 1024;
constexpr std::size_t kMaxKeyframeBytes = 1024;
constexpr std::size_t kMaxUrlBytes = 160;

// One station as the graph has it.
struct StationMsg {
  std::uint32_t id = 0;
  float x = 0, y = 0, yaw = 0;
  std::uint64_t stamp_ns = 0;  // UTC, when the rover stopped there
  std::uint32_t n_keyframes = 0;
  std::uint32_t keyframe_ids[kMaxStationKeyframeIds] = {};
  float var_x = 0, var_y = 0;  // for the edges' sigma
  // The odometry's own leg from the station before this one, as measured (corrections move the poses, not the measurement). Without it
  // the edge is made from the two poses, as it was before corrections existed.
  bool has_odo = false;
  float odo_x = 0, odo_y = 0, odo_yaw = 0, odo_sigma = 0;
};

// A match edge: `to` as the keyframe match placed it in the frame of `from`. The matcher gives the heading change always and the
// direction of the move when the parallax allows; the position here is the corrected graph's own, so sigma_m is wide where the match
// does not fix a position (heading only: 1 m) and 0.3 m where it gives a direction.
struct MatchEdgeMsg {
  std::uint32_t from = 0, to = 0;
  float x = 0, y = 0, yaw = 0, sigma = 1.0f;
};

struct StationsStamp {
  std::uint64_t source_time_ns = 0;
  bool synced = false;
  std::uint64_t seq = 0;
  const char* map_id = "";
  std::uint64_t revision = 0;
  std::uint32_t part = 1, parts = 1;
};

inline void encode_pose2d(pb_out::Writer* w, std::uint32_t field, float x, float y, float yaw) {
  const std::size_t m = w->begin(field);
  w->float_field(1, x);
  w->float_field(2, y);
  w->float_field(3, yaw);
  w->end(m);
}

// The edge from a to b: b in a's frame.
struct EdgeValue {
  float x = 0, y = 0, yaw = 0, sigma = 0;
};
inline EdgeValue odometry_edge(const StationMsg& a, const StationMsg& b) {
  const double dx = static_cast<double>(b.x) - static_cast<double>(a.x), dy = static_cast<double>(b.y) - static_cast<double>(a.y);
  const double c = std::cos(static_cast<double>(a.yaw)), s = std::sin(static_cast<double>(a.yaw));
  EdgeValue e;
  e.x = static_cast<float>(c * dx + s * dy);
  e.y = static_cast<float>(-s * dx + c * dy);
  double dyaw = static_cast<double>(b.yaw) - static_cast<double>(a.yaw);
  while (dyaw > 3.14159265358979323846) dyaw -= 2 * 3.14159265358979323846;
  while (dyaw <= -3.14159265358979323846) dyaw += 2 * 3.14159265358979323846;
  e.yaw = static_cast<float>(dyaw);
  // the filter's covariance grows with the path: the edge's own uncertainty is what the later station has more than the earlier (at least 1 cm)
  const double grow = static_cast<double>(b.var_x) + static_cast<double>(b.var_y) - static_cast<double>(a.var_x) - static_cast<double>(a.var_y);
  e.sigma = static_cast<float>(std::sqrt(grow > 0.0001 ? grow : 0.0001));
  return e;
}

// One part of the graph: stations [first, first + n) of `all`, and the edges that end in them (the chain edge from the
// station before). Returns the bytes, or 0 when they do not fit.
inline std::size_t encode_map_stations(const StationsStamp& st, const StationMsg* all, std::size_t first, std::size_t n, unsigned char* buf,
                                       std::size_t cap, const MatchEdgeMsg* matches = nullptr, std::size_t n_matches = 0) {
  using namespace station_wire;
  pb_out::Writer w(buf, cap);
  std::size_t m = w.begin(kMsHeader);
  w.varint_field(map_wire::kHdrSourceTime, st.source_time_ns);
  w.bool_field(map_wire::kHdrSynced, st.synced);
  w.varint_field(map_wire::kHdrSeq, st.seq);
  w.end(m);
  std::size_t id_len = std::strlen(st.map_id);
  if (id_len > kMaxMapIdBytes) id_len = kMaxMapIdBytes;
  w.string_field(kMsMapId, st.map_id, id_len);
  w.varint_field(kMsRevision, st.revision);
  for (std::size_t i = first; i < first + n; ++i) {
    const StationMsg& s = all[i];
    m = w.begin(kMsStations);
    w.varint_field(kStId, s.id);
    encode_pose2d(&w, kStPose, s.x, s.y, s.yaw);
    w.varint_field(kStStamp, s.stamp_ns);
    if (s.n_keyframes > 0) {
      const std::size_t pm = w.begin(kStKeyframes);
      for (std::uint32_t k = 0; k < s.n_keyframes && k < kMaxStationKeyframeIds; ++k) w.varint(s.keyframe_ids[k]);
      w.end(pm);
    }
    w.end(m);
  }
  for (std::size_t i = first; i < first + n; ++i) {
    if (i == 0) continue;
    const StationMsg& a = all[i - 1];
    const StationMsg& b = all[i];
    EdgeValue e = odometry_edge(a, b);
    if (b.has_odo) {
      e.x = b.odo_x;
      e.y = b.odo_y;
      e.yaw = b.odo_yaw;
      e.sigma = b.odo_sigma;
    }
    m = w.begin(kMsEdges);
    w.varint_field(kEdFrom, a.id);
    w.varint_field(kEdTo, b.id);
    w.string_field(kEdKind, "odometry", 8);
    encode_pose2d(&w, kEdRelative, e.x, e.y, e.yaw);
    w.float_field(kEdSigma, e.sigma);
    w.end(m);
  }
  for (std::size_t k = 0; k < n_matches; ++k) {  // the matches that end in this part's stations
    const MatchEdgeMsg& me = matches[k];
    bool here = false;
    for (std::size_t i = first; i < first + n && !here; ++i) here = all[i].id == me.to;
    if (!here) continue;
    m = w.begin(kMsEdges);
    w.varint_field(kEdFrom, me.from);
    w.varint_field(kEdTo, me.to);
    w.string_field(kEdKind, "match", 5);
    encode_pose2d(&w, kEdRelative, me.x, me.y, me.yaw);
    w.float_field(kEdSigma, me.sigma);
    w.end(m);
  }
  w.varint_field(kMsPart, st.part);
  w.varint_field(kMsParts, st.parts);
  w.varint_field(kMsClock, map_wire::kTimeBaseUtc);
  return w.size();
}

// The camera, as Keyframe.camera says it.
struct CameraMsg {
  const char* name = "mast";
  std::uint32_t width = 648, height = 486;
  float fx = 632, fy = 632, cx = 324, cy = 243;
  float mount_x_m = 0, mount_height_m = 0.119f, mount_pitch_rad = 0;
};

struct KeyframeMsg {
  std::uint64_t source_time_ns = 0;
  bool synced = false;
  std::uint64_t seq = 0;
  const char* map_id = "";
  std::uint32_t id = 0, station_id = 0;
  float x = 0, y = 0, yaw = 0;   // the robot in the map frame at the exposure
  float pan_rad = 0;             // counter-clockwise, 0 = ahead
  std::uint64_t capture_ns = 0;  // UTC, the exposure start
  bool have_camera = true;       // false: the camera is not known, and the message carries none
  CameraMsg camera;
  const char* url = "";
  std::uint64_t map_revision = 0;
};

inline std::size_t encode_keyframe(const KeyframeMsg& k, unsigned char* buf, std::size_t cap) {
  using namespace station_wire;
  pb_out::Writer w(buf, cap);
  std::size_t m = w.begin(kKfHeader);
  w.varint_field(map_wire::kHdrSourceTime, k.source_time_ns);
  w.bool_field(map_wire::kHdrSynced, k.synced);
  w.varint_field(map_wire::kHdrSeq, k.seq);
  w.end(m);
  std::size_t id_len = std::strlen(k.map_id);
  if (id_len > kMaxMapIdBytes) id_len = kMaxMapIdBytes;
  w.string_field(kKfMapId, k.map_id, id_len);
  w.varint_field(kKfId, k.id);
  w.varint_field(kKfStation, k.station_id);
  encode_pose2d(&w, kKfPose, k.x, k.y, k.yaw);
  w.float_field(kKfPan, k.pan_rad);
  w.varint_field(kKfCapture, k.capture_ns);
  w.varint_field(kKfClock, map_wire::kTimeBaseUtc);
  if (k.have_camera) {
    m = w.begin(kKfCamera);
    w.string_field(kCmName, k.camera.name, std::strlen(k.camera.name));
    w.varint_field(kCmWidth, k.camera.width);
    w.varint_field(kCmHeight, k.camera.height);
    w.float_field(kCmFx, k.camera.fx);
    w.float_field(kCmFy, k.camera.fy);
    w.float_field(kCmCx, k.camera.cx);
    w.float_field(kCmCy, k.camera.cy);
    w.float_field(kCmMountX, k.camera.mount_x_m);
    w.float_field(kCmMountH, k.camera.mount_height_m);
    w.float_field(kCmMountPitch, k.camera.mount_pitch_rad);
    w.end(m);
  }
  std::size_t url_len = std::strlen(k.url);
  if (url_len > kMaxUrlBytes) url_len = kMaxUrlBytes;
  w.string_field(kKfUrl, k.url, url_len);
  w.varint_field(kKfRevision, k.map_revision);
  return w.size();
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_STATION_ENCODE_HPP
