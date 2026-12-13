// pi/slam/messages.hpp: what roverslam's stages pass each other, and how the recorder writes it.
//
// Every time is nanoseconds on the boot clock (CLOCK_BOOTTIME), the clock the camera's sensor time
// (X-Sensor-Boot-Ns), the IMU reader and the bus arrivals are all stamped on.
//
// THE RECORDING (pi/vision/recording.hpp holds the container). Frames are in frames.bin/frames.idx:
// the JPEG exactly as the camera sent it, sensor_boot_ns = the sensor's exposure start (when the
// stream carried none, the boot time the frame was received at), arrival_ns = the boot time the last
// byte of the frame was received at (so arrival - sensor is the camera and socket latency).
// Everything else is an event in events.bin; the event's boot_ns is given per kind below, the payload
// is little-endian and fixed:
//
//   kEvState, kEvIntent, kEvBusEvent, kEvControl  boot_ns = when the message arrived on the bus.
//        payload = the protobuf message exactly as zenoh delivered it (robo_v1.proto: State,
//        Intent, Event, ControlState), so its own header (source_time_ns, seq, synced) is kept.
//   kEvImu      boot_ns = the sample's time (packet time - base + delay: sample_time_ns), 20 bytes:
//        u8 report_id (0x08 game rotation vector, 0x02 gyroscope, 0x01 accelerometer), u8 accuracy,
//        u8 sequence, u8 count (values used), i16 raw[4] (the hub's integers: Q14 for the
//        quaternion i j k real, Q9 rad/s, Q8 m/s^2), i64 packet_ns (when the packet was read).
//   kEvImuRestart  boot_ns = when the reader noticed, 16 bytes: u8 cause (1 the reader gave up on
//        the hub and started over, 2 the hub restarted by itself), 3 zero bytes, u32 restarts,
//        u32 unsolicited_resets, u32 attempts (the reader's counters at that moment). Cause 3: the
//        reader sent a Set Feature again (a report did not answer or deliver: rover-bot#43), not a
//        restart; bytes 1 and 2 are then the u16 count of such re-enables so far (saturating).
//   kEvStream   boot_ns = when it happened, 8 bytes: u8 code (1 connected, 2 disconnected, 3 the
//        server refused, 4 parts dropped as malformed since the last event), 3 zero bytes, u32
//        value (the number of the connection, or the count for code 4).
//
// The wall clock is not recorded per message: meta.txt has started_boot_ns and started_wall_ns, the
// pair taken together at the start.
#ifndef ROVER_SLAM_MESSAGES_HPP
#define ROVER_SLAM_MESSAGES_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace rover {
namespace slam {

enum EventKind : std::uint16_t {
  kEvState = 1,
  kEvIntent = 2,
  kEvBusEvent = 3,
  kEvControl = 4,
  kEvMapCommand = 5,  // the console's MapCommand (map/command): for the explore service only, never recorded
  kEvMapChoice = 6,   // the explore director's ExploreChoice (map/choice): for the explore service only, never recorded (rover-bot#148)
  kEvImu = 16,
  kEvImuRestart = 17,
  kEvStream = 18,
  kEvTof = 19,  // a time-of-flight depth frame (tof_frame.hpp, rover-bot#143): boot_ns = the frame's, payload as tof_record.hpp
};

// Sizes. A frame of the camera's 648 x 486 is some 40 KB; a slot holds up to half a megabyte (a bigger
// part is dropped and counted). The grey image is the half-size decode: up to 400 x 300.
constexpr std::size_t kMaxJpeg = std::size_t{512} << 10;
constexpr std::size_t kMaxGrey = std::size_t{400} * 300;
constexpr std::size_t kMaxBusPayload = 1024;

constexpr std::size_t kImuPayload = 20;
constexpr std::size_t kImuRestartPayload = 16;
constexpr std::size_t kStreamPayload = 8;

// ---- slots (plain data, default-initialised so that a big ring costs nothing until used) ----

// A camera frame as received, for the recorder.
struct JpegSlot {
  std::int64_t sensor_boot_ns;  // the sensor time, or the arrival time when the stream gave none (no_sensor_time)
  std::int64_t arrival_ns;
  std::uint64_t seq;            // the camera server's X-Frame-Seq (0: the stream gave none), in its X-Stream-Id camera_stream
  std::uint64_t camera_stream;
  bool no_sensor_time;
  std::uint32_t size;
  unsigned char data[kMaxJpeg];
};

// A frame decoded to grey, for the core.
struct GreySlot {
  std::int64_t t_ns;  // the sensor time, or the arrival time when the stream gave none
  std::uint64_t index;
  std::int32_t width;
  std::int32_t height;
  unsigned char data[kMaxGrey];
};

// One IMU report, or the reader's restart.
struct ImuMsg {
  std::int64_t t_ns;       // a sample: its time; a restart: when it was noticed
  std::int64_t packet_ns;  // a sample: when its packet was read
  std::uint8_t kind;       // 0 a sample, 1 or 2 a restart (the cause, see kEvImuRestart)
  std::uint8_t report_id;
  std::uint8_t accuracy;
  std::uint8_t sequence;
  std::uint8_t count;
  std::int16_t raw[4];
  float v[4];              // SI values (rad/s, m/s^2, unit quaternion), from raw
  std::uint32_t restarts, unsolicited, attempts;  // a restart's counters
  std::uint32_t re_enables;                       // kind 3: the Set Features sent again so far
};

// A bus message, or a note about the stream.
struct BusMsg {
  std::int64_t t_ns;
  std::uint16_t kind;  // an EventKind
  std::uint16_t len;
  unsigned char data[kMaxBusPayload];
};

// A small event from the frame thread (a stream note), for the recorder.
struct NoteMsg {
  std::int64_t t_ns;
  std::uint16_t kind;
  std::uint16_t len;
  unsigned char data[kStreamPayload];
};

// ---- the recorder's payloads ----

namespace wire {

inline void put16(unsigned char* p, std::uint16_t v) {
  p[0] = static_cast<unsigned char>(v & 0xffu);
  p[1] = static_cast<unsigned char>((v >> 8) & 0xffu);
}
inline void put32(unsigned char* p, std::uint32_t v) {
  for (int k = 0; k < 4; ++k) p[k] = static_cast<unsigned char>((v >> (8 * k)) & 0xffu);
}
inline void put64(unsigned char* p, std::uint64_t v) {
  for (int k = 0; k < 8; ++k) p[k] = static_cast<unsigned char>((v >> (8 * k)) & 0xffu);
}
inline std::uint16_t get16(const unsigned char* p) {
  return static_cast<std::uint16_t>(static_cast<unsigned>(p[0]) | (static_cast<unsigned>(p[1]) << 8));
}
inline std::uint32_t get32(const unsigned char* p) {
  std::uint32_t v = 0;
  for (int k = 0; k < 4; ++k) v |= static_cast<std::uint32_t>(p[k]) << (8 * k);
  return v;
}
inline std::uint64_t get64(const unsigned char* p) {
  std::uint64_t v = 0;
  for (int k = 0; k < 8; ++k) v |= static_cast<std::uint64_t>(p[k]) << (8 * k);
  return v;
}

}  // namespace wire

// The event kind and payload a message is recorded as. Returns the payload length (0 for a message
// with nothing to record).
inline std::size_t encode_imu(const ImuMsg& m, std::uint16_t* kind, unsigned char* out) {
  std::memset(out, 0, kImuPayload);
  if (m.kind == 0) {
    *kind = kEvImu;
    out[0] = m.report_id;
    out[1] = m.accuracy;
    out[2] = m.sequence;
    out[3] = m.count;
    for (std::size_t k = 0; k < 4; ++k) wire::put16(out + 4 + 2 * k, static_cast<std::uint16_t>(m.raw[k]));
    wire::put64(out + 12, static_cast<std::uint64_t>(m.packet_ns));
    return kImuPayload;
  }
  *kind = kEvImuRestart;
  out[0] = m.kind;
  if (m.kind == 3) wire::put16(out + 1, static_cast<std::uint16_t>(m.re_enables > 0xFFFFu ? 0xFFFFu : m.re_enables));
  wire::put32(out + 4, m.restarts);
  wire::put32(out + 8, m.unsolicited);
  wire::put32(out + 12, m.attempts);
  return kImuRestartPayload;
}

// The Q point of an IMU report's integers: the value is raw / q.
inline double imu_q(std::uint8_t report_id) {
  switch (report_id) {
    case 0x02: return 512.0;    // gyroscope, rad/s
    case 0x08:                  // game rotation vector
    case 0x05: return 16384.0;  // rotation vector
    default: return 256.0;      // accelerometer, gravity, linear acceleration
  }
}

// A recorded kEvImu payload back into a message (t_ns is the event's boot_ns). False when the payload
// is not the right size.
inline bool decode_imu(std::int64_t t_ns, const unsigned char* p, std::size_t n, ImuMsg* m) {
  if (n != kImuPayload) return false;
  *m = ImuMsg{};
  m->t_ns = t_ns;
  m->kind = 0;
  m->report_id = p[0];
  m->accuracy = p[1];
  m->sequence = p[2];
  m->count = p[3];
  const double q = imu_q(p[0]);
  for (std::size_t k = 0; k < 4; ++k) {
    m->raw[k] = static_cast<std::int16_t>(wire::get16(p + 4 + 2 * k));
    m->v[k] = k < static_cast<std::size_t>(m->count) ? static_cast<float>(m->raw[k] / q) : 0.0f;
  }
  m->packet_ns = static_cast<std::int64_t>(wire::get64(p + 12));
  return true;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_MESSAGES_HPP
