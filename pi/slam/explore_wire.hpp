// pi/slam/explore_wire.hpp: the control messages the explorer sends and reads (robo-control's
// schemas/robo_v1.proto, docs/interfaces.md section 2), by hand like pose_encode.hpp and state_decode.hpp: no
// protobuf library, no allocation, fixed buffers.
//
//   written   ControlRequest (take, release), Intent (linear, angular, pan, and own_trim = 1 for roverd), Home, Stop
//   read      ControlState (who holds control, whether a Stop is latched), Event (the code), State's status
//             (mode, flags, at_home: what decides whether the robot is fit to drive)
//
// The writers' bytes are the ones the library's own serialiser makes (test_explore_wire.cpp --emit, held to
// robo-control's Python classes by sim/tests/test_explore_wire.py); the readers are strict as state_decode.hpp's
// are: a message that does not parse is refused, never half read.
#ifndef ROVER_SLAM_EXPLORE_WIRE_HPP
#define ROVER_SLAM_EXPLORE_WIRE_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "explore_director.hpp"
#include "pb_encode.hpp"
#include "state_decode.hpp"
#include "utf8_cut.hpp"

namespace rover {
namespace slam {
namespace explore_wire {

// robo_v1.proto: Role and ControlRequest.Action.
constexpr std::uint32_t kRoleAgent = 2;
constexpr std::uint32_t kActionTake = 1, kActionRelease = 2;

constexpr std::size_t kMaxControllerId = 32;
constexpr std::size_t kMaxLabel = 32;
constexpr std::size_t kMaxReason = 64;
// The largest message any writer here makes (the label and ids are cut to the limits above).
constexpr std::size_t kMaxOutBytes = 192;

// What goes in every Header: the caller's UTC clock, whether it is synchronised, and the per-topic sequence.
struct Stamp {
  std::uint64_t source_time_ns = 0;
  bool synced = false;
  std::uint64_t seq = 0;
};

inline std::size_t clip(const char* s, std::size_t max) { return utf8_fit(s, std::strlen(s), max); }  // (never inside a character)

inline void write_header(pb_out::Writer* w, const Stamp& st) {
  const std::size_t m = w->begin(1);
  w->varint_field(1, st.source_time_ns);
  w->bool_field(2, st.synced);
  w->varint_field(3, st.seq);
  w->end(m);
}

// robot/<id>/control/request. Returns the size, 0 when it does not fit.
inline std::size_t encode_control_request(const char* controller_id, std::uint32_t action, const char* label,
                                          const Stamp& st, unsigned char* buf, std::size_t cap) {
  pb_out::Writer w(buf, cap);
  write_header(&w, st);
  w.string_field(2, controller_id, clip(controller_id, kMaxControllerId));
  w.varint_field(3, kRoleAgent);
  w.varint_field(4, action);
  w.string_field(5, label, clip(label, kMaxLabel));
  return w.size();
}

// robot/<id>/cmd/intent with the three channels of the rover's description, and roverd's own_trim = 1: the explorer
// steers the unequal wheels with its own learned trim (explorer.hpp, steer_trim0), so roverd must not add its
// drive_trim on top (rover-bot#29; roverd's protocol.hpp, OWN_TRIM_CHANNEL). The map's entries go in key order
// (angular, linear, own_trim, pan), as the library's deterministic serialiser writes them; a zero value is written.
inline std::size_t encode_intent(const char* controller_id, float linear, float angular, float pan_deg,
                                 const Stamp& st, unsigned char* buf, std::size_t cap) {
  pb_out::Writer w(buf, cap);
  write_header(&w, st);
  w.string_field(2, controller_id, clip(controller_id, kMaxControllerId));
  const struct {
    const char* key;
    float value;
  } ch[] = {{"angular", angular}, {"linear", linear}, {"own_trim", 1.0f}, {"pan", pan_deg}};
  for (const auto& c : ch) {
    const std::size_t m = w.begin(3);
    w.string_always(1, c.key, std::strlen(c.key));
    w.float_always(2, c.value);
    w.end(m);
  }
  return w.size();
}

// robot/<id>/cmd/home.
inline std::size_t encode_home(const char* controller_id, const Stamp& st, unsigned char* buf, std::size_t cap) {
  pb_out::Writer w(buf, cap);
  write_header(&w, st);
  w.string_field(2, controller_id, clip(controller_id, kMaxControllerId));
  return w.size();
}

// robot/<id>/cmd/stop.
inline std::size_t encode_stop(const char* sender_id, const char* reason, const Stamp& st, unsigned char* buf,
                               std::size_t cap) {
  pb_out::Writer w(buf, cap);
  write_header(&w, st);
  w.string_field(2, sender_id, clip(sender_id, kMaxControllerId));
  w.string_field(3, reason, clip(reason, kMaxReason));
  return w.size();
}

// ---- the explore director's messages (rover-bot#148; robo_v1.proto ExploreCandidates and ExploreChoice) ----

// The limits in force, as ExploreCandidates carries them (ExploreLimits).
struct LimitsOut {
  bool has_box = false;
  float box_min_x = 0, box_min_y = 0, box_max_x = 0, box_max_y = 0, time_limit_s = 0, speed_cap_mps = 0;
  std::uint32_t director = 0;  // ExploreDirector
};

inline void write_limits(pb_out::Writer* w, std::uint32_t field, const LimitsOut& l) {
  const std::size_t m = w->begin(field);
  w->bool_field(1, l.has_box);
  w->float_field(2, l.box_min_x);
  w->float_field(3, l.box_min_y);
  w->float_field(4, l.box_max_x);
  w->float_field(5, l.box_max_y);
  w->float_field(6, l.time_limit_s);
  w->float_field(7, l.speed_cap_mps);
  w->varint_field(8, l.director);
  w->end(m);
}

constexpr std::size_t kMaxCandidatesBytes = 1600;  // 24 candidates, every field set, a long map id: test_explore_wire checks it fits

// robot/<id>/map/candidates. Returns the size, 0 when it does not fit.
inline std::size_t encode_candidates(const char* map_id, const ExploreOffer& o, const LimitsOut& limits, const Stamp& st, unsigned char* buf,
                                     std::size_t cap) {
  pb_out::Writer w(buf, cap);
  write_header(&w, st);
  w.string_field(2, map_id, clip(map_id, 64));
  w.varint_field(3, o.decision_id);
  w.float_field(4, o.wait_s);
  const std::size_t p = w.begin(5);  // the pose of the rover, map frame (Pose2D)
  w.float_field(1, o.x_m);
  w.float_field(2, o.y_m);
  w.float_field(3, o.yaw_rad);
  w.end(p);
  w.float_field(6, o.explore_time_s);
  w.float_field(7, o.path_m);
  write_limits(&w, 8, limits);
  for (std::size_t i = 0; i < o.n && i < kMaxOfferCandidates; ++i) {
    const OfferCandidate& c = o.c[i];
    const std::size_t m = w.begin(9);
    w.varint_field(1, c.id);
    w.float_field(2, c.x_m);
    w.float_field(3, c.y_m);
    w.float_field(4, c.size_m);
    w.float_field(5, c.path_m);
    w.bool_field(6, c.reachable);
    w.varint_field(7, c.tries);
    w.varint_field(8, c.stops);
    w.bool_field(9, c.own_choice);
    w.float_field(10, c.unknown_m2);
    w.end(m);
  }
  w.bool_field(10, o.for_information);
  return w.size();
}

// ---- readers ----

inline bool copy_string(const unsigned char* d, std::size_t n, char* out, std::size_t cap, bool* cut);

// robot/<id>/map/choice. Strict: a message that does not parse is refused. `map_id` (when given) gets the choice's map id ("" when it has none).
inline bool decode_choice(const unsigned char* data, std::size_t len, ChoiceIn* out, char* map_id = nullptr, std::size_t map_cap = 0) {
  using namespace pb_detail;
  ChoiceIn c;
  c.map_ok = true;
  if (map_id != nullptr && map_cap > 0) map_id[0] = '\0';
  Reader r{data, data + len};
  std::uint32_t f = 0, w = 0;
  while (r.p < r.end) {
    if (!r.tag(&f, &w)) return false;
    if ((f == 2 || f == 6 || f == 8) && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!r.bytes(&d, &n)) return false;
      if (f == 2) copy_string(d, n, c.director, sizeof c.director, nullptr);
      else if (f == 6) copy_string(d, n, c.reason, sizeof c.reason, nullptr);
      else if (map_id != nullptr && map_cap > 0) copy_string(d, n, map_id, map_cap, nullptr);
    } else if ((f == 3 || f == 4 || f == 5) && w == 0) {
      std::uint64_t v = 0;
      if (!r.varint(&v)) return false;
      if (f == 3) c.decision_id = v;
      else if (f == 4) c.candidate_id = static_cast<std::uint32_t>(v);
      else c.end = v != 0;
    } else if (f == 7 && w == 5) {
      if (!r.fixed32(&c.took_s)) return false;
    } else if (!r.skip(w)) {
      return false;
    }
  }
  *out = c;
  return true;
}

struct ControlStateIn {
  char holder_id[kMaxControllerId + 1] = {0};  // empty = free (cut at kMaxControllerId: longer ids differ from ours anyway)
  std::uint32_t holder_role = 0;
  bool holder_id_cut = false;
  bool stopped = false;
};

inline bool copy_string(const unsigned char* d, std::size_t n, char* out, std::size_t cap, bool* cut) {
  std::size_t k = n < cap - 1 ? n : cap - 1;
  while (k < n && k > 0 && (d[k] & 0xC0) == 0x80) --k;  // a cut text ends before a UTF-8 character, never inside one
  std::memcpy(out, d, k);
  out[k] = '\0';
  if (cut != nullptr) *cut = n > k;
  return true;
}

inline bool decode_control_state(const unsigned char* data, std::size_t len, ControlStateIn* out) {
  using namespace pb_detail;
  ControlStateIn cs;
  Reader r{data, data + len};
  std::uint32_t f = 0, w = 0;
  while (r.p < r.end) {
    if (!r.tag(&f, &w)) return false;
    if (f == 2 && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!r.bytes(&d, &n)) return false;
      copy_string(d, n, cs.holder_id, sizeof cs.holder_id, &cs.holder_id_cut);
    } else if (f == 3 && w == 0) {
      std::uint64_t v = 0;
      if (!r.varint(&v)) return false;
      cs.holder_role = static_cast<std::uint32_t>(v);
    } else if (f == 6 && w == 0) {
      std::uint64_t v = 0;
      if (!r.varint(&v)) return false;
      cs.stopped = v != 0;
    } else if (!r.skip(w)) {
      return false;
    }
  }
  *out = cs;
  return true;
}

struct EventIn {
  char code[32] = {0};
  std::uint32_t severity = 0;
};

inline bool decode_event(const unsigned char* data, std::size_t len, EventIn* out) {
  using namespace pb_detail;
  EventIn e;
  Reader r{data, data + len};
  std::uint32_t f = 0, w = 0;
  while (r.p < r.end) {
    if (!r.tag(&f, &w)) return false;
    if (f == 3 && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!r.bytes(&d, &n)) return false;
      copy_string(d, n, e.code, sizeof e.code, nullptr);
    } else if (f == 2 && w == 0) {
      std::uint64_t v = 0;
      if (!r.varint(&v)) return false;
      e.severity = static_cast<std::uint32_t>(v);
    } else if (!r.skip(w)) {
      return false;
    }
  }
  *out = e;
  return true;
}

// What State says about whether the robot may be driven: mode, the limit flags, at_home, the pack.
struct StateStatusIn {
  char mode[16] = {0};
  bool no_link = false, low_pack = false, slowed = false, cmd_timeout = false;
  bool at_home = false;
  float pack_v = 0;
  float link_age_ms = 0;
  bool mode_drivable() const { return std::strcmp(mode, "IDLE") == 0 || std::strcmp(mode, "MOVING") == 0; }
};

inline bool decode_state_status(const unsigned char* data, std::size_t len, StateStatusIn* out) {
  using namespace pb_detail;
  StateStatusIn s;
  Reader r{data, data + len};
  std::uint32_t f = 0, w = 0;
  while (r.p < r.end) {
    if (!r.tag(&f, &w)) return false;
    if ((f == 2 || f == 6) && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!r.bytes(&d, &n)) return false;
      if (f == 2) {
        copy_string(d, n, s.mode, sizeof s.mode, nullptr);
        if (name_is(d, n, "NO_LINK")) s.no_link = true;
      } else if (name_is(d, n, "NO_LINK")) {
        s.no_link = true;
      } else if (name_is(d, n, "LOW_PACK")) {
        s.low_pack = true;
      } else if (name_is(d, n, "SLOWED")) {
        s.slowed = true;
      } else if (name_is(d, n, "CMD_TIMEOUT")) {
        s.cmd_timeout = true;
      }
    } else if (f == 5 && w == 5) {
      if (!r.fixed32(&s.pack_v)) return false;
    } else if (f == 9 && w == 5) {
      if (!r.fixed32(&s.link_age_ms)) return false;
    } else if (f == 11 && w == 0) {
      std::uint64_t v = 0;
      if (!r.varint(&v)) return false;
      s.at_home = v != 0;
    } else if (!r.skip(w)) {
      return false;
    }
  }
  *out = s;
  return true;
}

}  // namespace explore_wire
}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_EXPLORE_WIRE_HPP
