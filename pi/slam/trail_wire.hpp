// pi/slam/trail_wire.hpp: MapTrail (robo-control's schemas/robo_v1.proto, docs/interfaces.md) by hand, as map_command_wire.hpp does MapStatus:
// no protobuf library, no allocation, a caller's buffer. The bytes are the library's own deterministic ones: test_trail_wire --emit, held to
// robo-control's Python class by sim/tests/test_map_command_wire.py. And the bus thread's publisher of it (TrailPublisher), which follows the
// map tiles' pattern: pushed when the trail changed (at most once in 10 s), and the whole trail on a query at once.
//
//   robot/<id>/map/trail   MapTrail: header, map_id, revision, spacing_m, x_mm and y_mm (packed sint32), flags (packed uint32: bit 0 segment
//                          start, bit 1 by hand), first_stamp_ns, last_stamp_ns (the first and last point's time) and stamp_clock.
#ifndef ROVER_SLAM_TRAIL_WIRE_HPP
#define ROVER_SLAM_TRAIL_WIRE_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <utility>

#include "explore_wire.hpp"
#include "map_command_wire.hpp"
#include "pb_encode.hpp"
#include "trail_feed.hpp"

namespace rover {
namespace slam {
namespace trail_wire {

constexpr std::uint32_t kClockUtc = 1, kClockBoot = 2;  // TimeBase
// The largest MapTrail: 2048 points of two 5-byte coordinates and a 1-byte flag, the map id at its limit, the stamps and the header.
constexpr std::size_t kMaxTrailBytes = 24576;

struct TrailOut {
  const char* map_id = "";
  std::uint64_t revision = 0;
  float spacing_m = 0;
  const std::int32_t* x_mm = nullptr;
  const std::int32_t* y_mm = nullptr;
  const std::uint32_t* flags = nullptr;
  std::size_t n = 0;
  std::uint64_t first_stamp_ns = 0, last_stamp_ns = 0;
  std::uint32_t stamp_clock = kClockUtc;
};

// Returns the size, 0 when it does not fit (or there is nothing to say: no points).
inline std::size_t encode_map_trail(const TrailOut& t, const explore_wire::Stamp& st, unsigned char* buf, std::size_t cap) {
  if (t.n == 0) return 0;
  pb_out::Writer w(buf, cap);
  explore_wire::write_header(&w, st);
  w.string_field(2, t.map_id, explore_wire::clip(t.map_id, map_wire::kMaxMapId));
  w.varint_field(3, t.revision);
  w.float_field(4, t.spacing_m);
  w.packed_sint32(5, t.x_mm, t.n);
  w.packed_sint32(6, t.y_mm, t.n);
  w.packed_uint32(7, t.flags, t.n);
  w.varint_field(8, t.first_stamp_ns);
  w.varint_field(9, t.last_stamp_ns);
  w.varint_field(10, t.stamp_clock);
  return w.size();
}

// When a point made at boot time `t_ms` (32-bit milliseconds, wrapping) was, on the clock the message uses now.
inline std::uint64_t stamp_of(std::uint32_t t_ms, std::int64_t boot_now_ns, std::int64_t clock_now_ns) {
  const std::uint32_t now_ms = static_cast<std::uint32_t>(boot_now_ns / 1000000);
  const std::uint64_t age_ns = static_cast<std::uint64_t>(static_cast<std::uint32_t>(now_ms - t_ms)) * 1000000ULL;
  const std::uint64_t now = clock_now_ns > 0 ? static_cast<std::uint64_t>(clock_now_ns) : 0;
  return age_ns > now ? 0 : now - age_ns;
}

// The bus thread's: what to say and when. One per roverslam; `put` and `reply` are the bus's (bus_source.hpp).
class TrailPublisher {
 public:
  explicit TrailPublisher(std::string map_id, std::int64_t period_ns = 10000000000LL) : map_id_(std::move(map_id)), period_ns_(period_ns) {}

  struct Stats {
    std::uint64_t published = 0, answered = 0, put_failures = 0, encode_failures = 0, bytes_max = 0;
  };
  const Stats& stats() const { return stats_; }

  // Pushes the trail when it has changed since the last push and the period has passed. True when one went out.
  template <class Put>
  bool poll(const TrailFeed& feed, Put&& put, bool synced, std::int64_t boot_now_ns, std::int64_t wall_now_ns) {
    if (have_pushed_ && boot_now_ns - last_push_ns_ < period_ns_) return false;
    std::uint64_t seq = 0;
    if (!feed.take(&snap_, &seq, pushed_seq_)) return false;
    if (have_pushed_ && snap_.revision == pushed_revision_) {
      pushed_seq_ = seq;
      return false;
    }
    if (snap_.n == 0) return false;
    const std::size_t n = make(synced, boot_now_ns, wall_now_ns);
    if (n == 0) return false;
    const bool ok = put(buf_, n);
    have_pushed_ = true;  // (a refused put is tried again after the period, not at once)
    last_push_ns_ = boot_now_ns;
    pushed_seq_ = seq;
    pushed_revision_ = snap_.revision;
    if (!ok) {
      ++stats_.put_failures;
      return false;
    }
    ++stats_.published;
    return true;
  }

  // The answer to a query: the newest snapshot, whole, whether or not it was pushed. False when there are no points yet.
  template <class Reply>
  bool answer(const TrailFeed& feed, Reply&& reply, bool synced, std::int64_t boot_now_ns, std::int64_t wall_now_ns) {
    std::uint64_t seq = 0;
    if (!feed.take(&snap_, &seq, 0) || snap_.n == 0) return false;
    const std::size_t n = make(synced, boot_now_ns, wall_now_ns);
    if (n == 0) return false;
    if (!reply(buf_, n)) return false;
    ++stats_.answered;
    return true;
  }

 private:
  std::size_t make(bool synced, std::int64_t boot_now_ns, std::int64_t wall_now_ns) {
    TrailOut t;
    t.map_id = map_id_.c_str();
    t.revision = snap_.revision;
    t.spacing_m = snap_.spacing_m;
    t.x_mm = snap_.x_mm.data();
    t.y_mm = snap_.y_mm.data();
    t.flags = snap_.flags.data();
    t.n = snap_.n;
    const std::int64_t base = synced ? wall_now_ns : boot_now_ns;
    t.first_stamp_ns = stamp_of(snap_.first_ms, boot_now_ns, base);
    t.last_stamp_ns = stamp_of(snap_.last_ms, boot_now_ns, base);
    t.stamp_clock = synced ? kClockUtc : kClockBoot;
    explore_wire::Stamp st;
    st.source_time_ns = static_cast<std::uint64_t>(wall_now_ns);
    st.synced = synced;
    st.seq = ++seq_;
    const std::size_t n = encode_map_trail(t, st, buf_, sizeof buf_);
    if (n == 0) {
      ++stats_.encode_failures;
      return 0;
    }
    if (n > stats_.bytes_max) stats_.bytes_max = n;
    return n;
  }

  std::string map_id_;
  std::int64_t period_ns_;
  std::int64_t last_push_ns_ = 0;
  std::uint64_t pushed_seq_ = 0, seq_ = 0;
  std::uint32_t pushed_revision_ = 0;
  bool have_pushed_ = false;
  TrailSnapshot snap_;
  unsigned char buf_[kMaxTrailBytes] = {};
  Stats stats_;
};

}  // namespace trail_wire
}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TRAIL_WIRE_HPP
