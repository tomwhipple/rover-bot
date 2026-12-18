// pi/slam/state_decode.hpp: what the odometry takes from the bus messages roverslam records, read
// straight out of the protobuf wire format (robo_v1.proto) without a protobuf library: State (the
// head's pan angle, the wheels' applied PWM, the sonar range, the pack) and Intent (the commanded
// linear and angular levels). Bounds-checked, allocation-free, and strict about what it does not
// understand: a message that does not parse is refused, not half-read.
//
//   State:   3 Actuator { 1 name, 2 commanded f32, 3 applied f32, 4 measured f32, 5 has_measured,
//                         6 active }  repeated;  4 Sensor { 1 name, 2 value f32, 3 valid }  repeated;
//            5 pack_v f32
//   Intent:  3 map<string, float> channels  (entries: 1 key, 2 value f32)
// The pan angle used is the actuator "pan"'s `applied` (degrees): the firmware's own estimate as it
// ramps, not a measurement (docs/slam.md).
#ifndef ROVER_SLAM_STATE_DECODE_HPP
#define ROVER_SLAM_STATE_DECODE_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace rover {
namespace slam {

struct BusState {
  bool have_pan = false;
  float pan_applied_deg = 0;
  float pan_commanded_deg = 0;
  bool have_wheels = false;
  float left_applied = 0;   // the PWM the firmware applied, signed
  float right_applied = 0;
  bool have_range = false;
  float range_cm = 0;
  float pack_v = 0;
  // The header and the last relayed intent: roverd's evidence that it ran on (rest_check.hpp judge_continuity).
  bool have_header = false;
  bool synced = false;
  std::uint64_t seq = 0;            // Header.seq: per publisher and topic, from 1 when roverd starts
  std::int64_t source_time_ns = 0;  // Header.source_time_ns, UTC
  std::uint64_t last_intent_seq = 0;
  std::uint64_t adapter_instance = 0;  // this run of roverd; 0: an older roverd, which does not say
  std::uint64_t motion_commands = 0;   // its count, from 1, of the commands it gave the board; 0: it does not say
};

struct BusIntent {
  bool have_linear = false, have_angular = false, have_pan = false;
  float linear = 0, angular = 0, pan_deg = 0;
};

namespace pb_detail {

struct Reader {
  const unsigned char* p;
  const unsigned char* end;

  bool varint(std::uint64_t* v) {
    std::uint64_t r = 0;
    for (int shift = 0; shift < 70 && p < end; shift += 7) {
      const unsigned char b = *p++;
      r |= static_cast<std::uint64_t>(b & 0x7f) << shift;
      if ((b & 0x80) == 0) {
        *v = r;
        return true;
      }
    }
    return false;
  }
  bool fixed32(float* f) {
    if (end - p < 4) return false;
    std::uint32_t u = 0;
    for (int k = 0; k < 4; ++k) u |= static_cast<std::uint32_t>(p[k]) << (8 * k);
    std::memcpy(f, &u, 4);
    p += 4;
    return true;
  }
  // The next field's number and wire type.
  bool tag(std::uint32_t* field, std::uint32_t* wire) {
    std::uint64_t t = 0;
    if (!varint(&t)) return false;
    *field = static_cast<std::uint32_t>(t >> 3);
    *wire = static_cast<std::uint32_t>(t & 7);
    return *field != 0;
  }
  bool bytes(const unsigned char** data, std::size_t* len) {
    std::uint64_t n = 0;
    if (!varint(&n) || n > static_cast<std::uint64_t>(end - p)) return false;
    *data = p;
    *len = static_cast<std::size_t>(n);
    p += n;
    return true;
  }
  // Skips a field's value.
  bool skip(std::uint32_t wire) {
    std::uint64_t v = 0;
    const unsigned char* d = nullptr;
    std::size_t n = 0;
    switch (wire) {
      case 0: return varint(&v);
      case 1:
        if (end - p < 8) return false;
        p += 8;
        return true;
      case 2: return bytes(&d, &n);
      case 5:
        if (end - p < 4) return false;
        p += 4;
        return true;
      default: return false;
    }
  }
};

inline bool name_is(const unsigned char* d, std::size_t n, const char* s) { return std::strlen(s) == n && std::memcmp(d, s, n) == 0; }

}  // namespace pb_detail

// False when the bytes are not a State. Fields it does not know are skipped.
inline bool decode_state(const unsigned char* data, std::size_t len, BusState* out) {
  using namespace pb_detail;
  BusState st;
  Reader top{data, data + len};
  std::uint32_t f = 0, w = 0;
  while (top.p < top.end) {
    if (!top.tag(&f, &w)) return false;
    if ((f == 3 || f == 4) && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!top.bytes(&d, &n)) return false;
      Reader r{d, d + n};
      const unsigned char* name = nullptr;
      std::size_t name_len = 0;
      float a = 0, b = 0;  // actuator: commanded, applied; sensor: value
      bool valid = false;
      std::uint32_t g = 0, gw = 0;
      while (r.p < r.end) {
        if (!r.tag(&g, &gw)) return false;
        if (g == 1 && gw == 2) {
          if (!r.bytes(&name, &name_len)) return false;
        } else if ((f == 3 || f == 4) && g == 2 && gw == 5) {  // an actuator's commanded, a sensor's value
          if (!r.fixed32(&a)) return false;
        } else if (f == 3 && g == 3 && gw == 5) {
          if (!r.fixed32(&b)) return false;
        } else if (f == 4 && g == 3 && gw == 0) {
          std::uint64_t v = 0;
          if (!r.varint(&v)) return false;
          valid = v != 0;
        } else if (!r.skip(gw)) {
          return false;
        }
      }
      if (name == nullptr) continue;
      if (f == 3) {
        if (name_is(name, name_len, "pan")) {
          st.have_pan = true;
          st.pan_commanded_deg = a;
          st.pan_applied_deg = b;
        } else if (name_is(name, name_len, "left_wheel")) {
          st.left_applied = b;
          st.have_wheels = true;
        } else if (name_is(name, name_len, "right_wheel")) {
          st.right_applied = b;
          st.have_wheels = true;
        }
      } else if (name_is(name, name_len, "range") && valid) {
        st.have_range = true;
        st.range_cm = a;
      }
    } else if (f == 5 && w == 5) {
      if (!top.fixed32(&st.pack_v)) return false;
    } else if (f == 1 && w == 2) {  // Header { 1 source_time_ns, 2 synced, 3 seq }
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!top.bytes(&d, &n)) return false;
      Reader r{d, d + n};
      std::uint32_t g = 0, gw = 0;
      while (r.p < r.end) {
        if (!r.tag(&g, &gw)) return false;
        std::uint64_t v = 0;
        if (gw == 0 && (g == 1 || g == 2 || g == 3)) {
          if (!r.varint(&v)) return false;
          if (g == 1) st.source_time_ns = static_cast<std::int64_t>(v);
          else if (g == 2) st.synced = v != 0;
          else st.seq = v;
          st.have_header = true;
        } else if (!r.skip(gw)) {
          return false;
        }
      }
    } else if (f == 10 && w == 0) {
      if (!top.varint(&st.last_intent_seq)) return false;
    } else if (f == 12 && w == 0) {
      if (!top.varint(&st.adapter_instance)) return false;
    } else if (f == 13 && w == 0) {
      if (!top.varint(&st.motion_commands)) return false;
    } else if (!top.skip(w)) {
      return false;
    }
  }
  *out = st;
  return true;
}

inline bool decode_intent(const unsigned char* data, std::size_t len, BusIntent* out) {
  using namespace pb_detail;
  BusIntent in;
  Reader top{data, data + len};
  std::uint32_t f = 0, w = 0;
  while (top.p < top.end) {
    if (!top.tag(&f, &w)) return false;
    if (f == 3 && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!top.bytes(&d, &n)) return false;
      Reader r{d, d + n};
      const unsigned char* key = nullptr;
      std::size_t key_len = 0;
      float v = 0;
      std::uint32_t g = 0, gw = 0;
      while (r.p < r.end) {
        if (!r.tag(&g, &gw)) return false;
        if (g == 1 && gw == 2) {
          if (!r.bytes(&key, &key_len)) return false;
        } else if (g == 2 && gw == 5) {
          if (!r.fixed32(&v)) return false;
        } else if (!r.skip(gw)) {
          return false;
        }
      }
      if (key == nullptr) continue;
      if (name_is(key, key_len, "linear")) {
        in.linear = v;
        in.have_linear = true;
      } else if (name_is(key, key_len, "angular")) {
        in.angular = v;
        in.have_angular = true;
      } else if (name_is(key, key_len, "pan")) {
        in.pan_deg = v;
        in.have_pan = true;
      }
    } else if (!top.skip(w)) {
      return false;
    }
  }
  *out = in;
  return true;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_STATE_DECODE_HPP
