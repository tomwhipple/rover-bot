// pi/slam/rec_ring.hpp: roverslam's ring (rover-bot#163, robo-control docs/interfaces.md section 15, docs/recording.md "The ring
// on the robot"): every message it publishes on a ringed topic (the rec/ keys, pose, map/*) is numbered here (Header.stream, the
// process's start in microseconds UTC; Header.seq from 1 per topic) and kept, serialised as sent, for 180 s in a buffer allocated
// once (16 MiB). The oldest message goes first, when it is older than 180 s or when the buffer (or the index) is full.
//
//   rec/status   what the ring holds of each topic (RecordStatus), every second, from the publishing thread (rs-recpub)
//   rec/replay   a Zenoh query (RecordRequest -> RecordReply): the wanted messages the ring holds, from max(from_seq, oldest),
//                at most 256 KiB of them (`more` then), answered on a thread of its own (rs-replay), one query at a time, paced
//                to 2 MB/s (Pacer). Answering only reads the ring.
//
// The rules are robo-control's robo/record.py and robo/testing/record_fake.py (FakeRecord), which the lab's logger
// (robo/logger/catchup.py) is tested against: a stream the ring does not know is answered with known_stream false and nothing
// else; a range older than the ring is answered with what it holds from its oldest (the logger marks the rest "out of the ring");
// newest_seq is the newest published, whether the ring still holds it or not.
//
// A run's record begins pre_ns (the run recorder's pre-roll, 4 s) before its start: at RUN_START (rec/run) each topic's
// run_first_seq is the first message held from then, so the pre-roll is the head of this ring; a topic first published during the
// run starts there. RUN_END clears them.
//
// Thread-safe: publish() from the bus thread and the record's thread, answer() from the replay thread, status() from any. The
// lock is held for one copy into the ring (or, answering, out of it: at most 256 KiB).
#ifndef ROVER_SLAM_REC_RING_HPP
#define ROVER_SLAM_REC_RING_HPP

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "pb_encode.hpp"

namespace rover {
namespace slam {
namespace rec {

constexpr std::int64_t kRingNs = 180000000000LL;          // robo/record.py RING_S
constexpr std::size_t kRingBytes = std::size_t{16} << 20;  // RING_BYTES
constexpr std::size_t kRingEntries = 32768;                // the index: 180 s at 180 messages a second (the rover's ~70)
constexpr std::size_t kReplyMaxBytes = std::size_t{256} * 1024;        // REPLY_MAX_BYTES: the messages of one reply together
constexpr double kReplayBytesPerS = 2000000.0;             // REPLAY_BYTES_PER_S
constexpr int kMaxRingTopics = 32;
// A reply's encoding: the messages, a tag and length each (at most 4 bytes on a message of at least 10: 40 %), the rest.
constexpr std::size_t kReplyBufBytes = kReplyMaxBytes + kReplyMaxBytes / 2 + 4096;

// ---- the wire format, as far as the ring needs it ----
namespace wire {

inline bool varint(const unsigned char* d, std::size_t n, std::size_t* i, std::uint64_t* v) {
  std::uint64_t out = 0;
  for (int shift = 0; *i < n && shift < 64; shift += 7) {
    const unsigned char b = d[(*i)++];
    out |= static_cast<std::uint64_t>(b & 0x7fu) << shift;
    if ((b & 0x80u) == 0) {
      *v = out;
      return true;
    }
  }
  return false;
}

// One top-level field: its number, wire type, where its tag starts, where its value starts and ends, and a varint's value.
struct Field {
  std::uint32_t num = 0, type = 0;
  std::size_t at = 0, value = 0, end = 0;
  std::uint64_t v = 0;
};

// The field at *i (then past it); false at the end or at a malformed one.
inline bool next(const unsigned char* d, std::size_t n, std::size_t* i, Field* f) {
  if (*i >= n) return false;
  f->at = *i;
  std::uint64_t tag = 0;
  if (!varint(d, n, i, &tag)) return false;
  f->num = static_cast<std::uint32_t>(tag >> 3);
  f->type = static_cast<std::uint32_t>(tag & 7u);
  f->value = *i;
  f->v = 0;
  switch (f->type) {
    case 0:
      if (!varint(d, n, i, &f->v)) return false;
      break;
    case 1:
      *i += 8;
      break;
    case 5:
      *i += 4;
      break;
    case 2: {
      std::uint64_t len = 0;
      if (!varint(d, n, i, &len) || len > n - *i) return false;
      f->value = *i;
      *i += static_cast<std::size_t>(len);
      break;
    }
    default: return false;
  }
  if (*i > n) return false;
  f->end = *i;
  return true;
}

// Header (field 1) of a serialised message: its source time, seq and stream (0 for what it lacks).
struct HeaderInfo {
  bool found = false;
  std::uint64_t source_time_ns = 0, seq = 0, stream = 0;
};

inline HeaderInfo header_of(const unsigned char* d, std::size_t n) {
  HeaderInfo h;
  std::size_t i = 0;
  Field f;
  while (next(d, n, &i, &f)) {
    if (f.num != 1 || f.type != 2) continue;
    h.found = true;
    std::size_t j = f.value;
    Field g;
    while (next(d, f.end, &j, &g)) {
      if (g.type != 0) continue;
      if (g.num == 1) h.source_time_ns = g.v;
      else if (g.num == 3) h.seq = g.v;
      else if (g.num == 5) h.stream = g.v;
    }
    return h;
  }
  return h;
}

// `in` with its Header's seq (field 3) and stream (field 5) set, into out: the Header's other fields and the rest of the message
// as they were, in field order (a message with no Header gets one first). The size written; 0 when out is too small or `in` does
// not parse.
inline std::size_t stamp(const unsigned char* in, std::size_t n, std::uint64_t seq, std::uint64_t stream, unsigned char* out,
                         std::size_t cap) {
  std::size_t i = 0;
  Field f;
  bool found = false;
  while (i < n) {
    if (!next(in, n, &i, &f)) return 0;
    if (f.num == 1 && f.type == 2) {
      found = true;
      break;
    }
  }
  unsigned char hb[96];
  pb_out::Writer h(hb, sizeof hb);
  bool seq_done = false, stream_done = false;
  if (found) {
    std::size_t j = f.value;
    Field g;
    while (j < f.end) {
      if (!next(in, f.end, &j, &g)) return 0;
      if (g.num == 3 || g.num == 5) continue;
      if (!seq_done && g.num > 3) {
        h.varint_field(3, seq);
        seq_done = true;
      }
      if (!stream_done && g.num > 5) {
        h.varint_field(5, stream);
        stream_done = true;
      }
      h.raw(reinterpret_cast<const char*>(in + g.at), g.end - g.at);
    }
  }
  if (!seq_done) h.varint_field(3, seq);
  if (!stream_done) h.varint_field(5, stream);
  if (h.overflow()) return 0;
  pb_out::Writer w(out, cap);
  const std::size_t before = found ? f.at : 0, after = found ? f.end : 0;
  w.raw(reinterpret_cast<const char*>(in), before);
  w.message_header(1, h.size());
  w.raw(reinterpret_cast<const char*>(hb), h.size());
  w.raw(reinterpret_cast<const char*>(in + after), n - after);
  return w.overflow() ? 0 : w.size();
}

// A RecordRequest (fields 2 topic, 3 stream, 4 from_seq, 5 to_seq, 6 requester).
struct Request {
  std::string topic, requester;
  std::uint64_t stream = 0, from_seq = 0, to_seq = 0;
};

inline bool parse_request(const unsigned char* d, std::size_t n, Request* r) {
  *r = Request();
  std::size_t i = 0;
  Field f;
  while (i < n) {
    if (!next(d, n, &i, &f)) return false;
    if (f.type == 2 && f.num == 2) r->topic.assign(reinterpret_cast<const char*>(d + f.value), f.end - f.value);
    else if (f.type == 2 && f.num == 6) r->requester.assign(reinterpret_cast<const char*>(d + f.value), f.end - f.value);
    else if (f.type == 0 && f.num == 3) r->stream = f.v;
    else if (f.type == 0 && f.num == 4) r->from_seq = f.v;
    else if (f.type == 0 && f.num == 5) r->to_seq = f.v;
  }
  return true;
}

}  // namespace wire

// At most `rate` bytes a second (record_fake.py Pacer): a reply waits until the ones before it would have been sent at that rate.
class Pacer {
 public:
  explicit Pacer(double rate = kReplayBytesPerS) : rate_(rate) {}
  // The seconds to wait at `now` (seconds, any clock) before sending nbytes.
  double wait_s(double now, std::size_t nbytes) {
    const double start = std::max(now, free_);
    free_ = start + static_cast<double>(nbytes) / rate_;
    return start - now;
  }

 private:
  double rate_;
  double free_ = 0;
};

struct RingStats {
  std::uint64_t kept = 0, dropped_old = 0, dropped_full = 0, not_kept = 0;  // dropped_old: aged out; _full: for room; not_kept: too big
  std::uint64_t replies = 0, reply_bytes = 0, unknown_topic = 0;
  std::size_t bytes = 0, entries = 0, peak_bytes = 0, peak_entries = 0;
};

class Ring {
 public:
  explicit Ring(std::uint64_t stream, std::size_t capacity = kRingBytes, std::int64_t max_age_ns = kRingNs,
                std::size_t max_entries = kRingEntries)
      : stream_(stream), cap_(capacity), max_age_ns_(max_age_ns), buf_(new unsigned char[capacity]), data_(buf_.get()), index_(max_entries) {}

  std::uint64_t stream() const { return stream_; }
  std::size_t capacity() const { return cap_; }

  // The topic's number in this ring (registered on its first use); -1 when the ring has no room for another topic.
  int topic_id(const std::string& name) {
    std::lock_guard<std::mutex> g(mu_);
    for (int t = 0; t < n_topics_; ++t)
      if (topics_[t].name == name) return t;
    if (n_topics_ >= kMaxRingTopics) return -1;
    topics_[n_topics_].name = name;
    if (name == "rec/run") run_topic_ = n_topics_;
    return n_topics_++;
  }

  // Numbers the message `in` on topic (the next seq, this ring's stream), writes it to out and keeps a copy, published at t_ns (UTC).
  // The size written; 0 when it could not be numbered (out too small, `in` does not parse): then nothing is kept and no seq is used.
  // A message is numbered and kept before it is put, so one the bus does not take is a gap the ring fills.
  std::size_t publish(int topic, const unsigned char* in, std::size_t n, std::uint64_t t_ns, unsigned char* out, std::size_t cap) {
    std::lock_guard<std::mutex> g(mu_);
    if (topic < 0 || topic >= n_topics_) return 0;
    Topic& tp = topics_[topic];
    const std::size_t m = wire::stamp(in, n, tp.seq + 1, stream_, out, cap);
    if (m == 0) return 0;
    const std::uint64_t seq = ++tp.seq;
    if (topic == run_topic_) run_phase(out, m, t_ns);
    keep(topic, seq, t_ns, out, m);
    if (!run_id_.empty() && tp.run_first == 0) tp.run_first = seq;  // a topic's first message in the run
    return m;
  }

  // The reply to one request (RecordReply, encoded into out, at least kReplyBufBytes): the wanted messages the ring holds, from
  // max(from_seq, oldest), up to to_seq (0: the newest published), at most kReplyMaxBytes of them, `more` when cut there.
  // `header` is the reply's Header, already encoded (its body). Returns the size; *messages_bytes: what the messages carry.
  std::size_t answer(const wire::Request& req, const unsigned char* header, std::size_t header_n, unsigned char* out, std::size_t cap,
                     std::size_t* messages_bytes = nullptr) {
    pb_out::Writer w(out, cap);
    if (header_n > 0) {
      w.message_header(1, header_n);
      w.raw(reinterpret_cast<const char*>(header), header_n);
    }
    w.string_field(2, req.topic.data(), req.topic.size());
    w.varint_field(3, req.stream);
    std::size_t size = 0;
    std::lock_guard<std::mutex> g(mu_);
    const int t = find(req.topic);
    if (t < 0) ++stats_unknown_topic_;
    const bool known = stream_ != 0 && req.stream == stream_;
    if (known) {
      w.bool_field(4, true);
      const std::uint64_t oldest = t >= 0 ? oldest_of(t) : 0;
      const std::uint64_t newest = t >= 0 ? topics_[t].seq : 0;
      w.varint_field(5, oldest);
      w.varint_field(6, newest);
      const std::uint64_t lo = std::max<std::uint64_t>(req.from_seq, 1);
      const std::uint64_t hi = req.to_seq != 0 ? req.to_seq : newest;
      bool more = false;
      if (t >= 0 && oldest != 0 && hi >= lo) {
        for (std::size_t k = 0; k < count_; ++k) {
          const Entry& e = index_[(head_ + k) % index_.size()];
          if (e.topic != t || e.seq < lo) continue;
          if (e.seq > hi) break;  // (a topic's seq rises through the ring)
          if (size + e.len > kReplyMaxBytes || w.size() + e.len + 16 > cap) {  // (the second: an out smaller than kReplyBufBytes)
            more = true;
            break;
          }
          w.bytes_field(7, data_ + e.off, e.len);
          size += e.len;
        }
      }
      w.bool_field(8, more);
    }
    if (messages_bytes != nullptr) *messages_bytes = size;
    return w.overflow() ? 0 : w.size();
  }

  // A reply has gone out (rec/status `replies`).
  void count_reply(std::size_t bytes) {
    std::lock_guard<std::mutex> g(mu_);
    ++stats_.replies;
    stats_.reply_bytes += bytes;
  }

  // RecordStatus, encoded into out (its Header: source_time_ns and synced; publish() numbers it): every topic published so far, by
  // name, with the newest published, the oldest held and its time, and the run's first message. The size; 0 when out is too small.
  std::size_t status(std::uint64_t wall, bool synced, std::int64_t boot, unsigned char* out, std::size_t cap) {
    std::lock_guard<std::mutex> g(mu_);
    pb_out::Writer w(out, cap);
    unsigned char hb[32];
    pb_out::Writer h(hb, sizeof hb);
    h.varint_field(1, wall);
    h.bool_field(2, synced);
    w.message_header(1, h.size());
    w.raw(reinterpret_cast<const char*>(hb), h.size());
    w.int64_field(2, boot);
    w.string_field(3, run_id_.data(), run_id_.size());
    int order[kMaxRingTopics];
    int n = 0;
    for (int t = 0; t < n_topics_; ++t)
      if (topics_[t].seq > 0) order[n++] = t;
    std::sort(order, order + n, [this](int a, int b) { return topics_[a].name < topics_[b].name; });
    for (int k = 0; k < n; ++k) {
      const Topic& tp = topics_[order[k]];
      const std::size_t mark = w.begin(4);
      w.string_field(1, tp.name.data(), tp.name.size());
      w.varint_field(2, tp.seq);
      std::uint64_t oldest_ns = 0;
      const std::uint64_t oldest = oldest_of(order[k], &oldest_ns);
      w.varint_field(3, oldest);
      w.varint_field(4, oldest_ns);
      w.varint_field(5, tp.run_first);
      w.end(mark);
    }
    w.varint_field(5, bytes_);
    w.varint_field(6, cap_);
    w.float_field(7, static_cast<float>(seconds_locked()));
    w.varint_field(8, stats_.replies);
    return w.overflow() ? 0 : w.size();
  }

  RingStats stats() const {
    std::lock_guard<std::mutex> g(mu_);
    RingStats s = stats_;
    s.bytes = bytes_;
    s.entries = count_;
    s.unknown_topic = stats_unknown_topic_;
    return s;
  }
  double seconds() const {
    std::lock_guard<std::mutex> g(mu_);
    return seconds_locked();
  }
  std::string run_id() const {
    std::lock_guard<std::mutex> g(mu_);
    return run_id_;
  }

 private:
  struct Entry {
    std::size_t off = 0, len = 0;
    std::uint64_t seq = 0, t_ns = 0;
    int topic = -1;
  };
  struct Topic {
    std::string name;
    std::uint64_t seq = 0, run_first = 0;
    std::size_t held = 0;  // messages of it in the ring
  };

  int find(const std::string& name) const {
    for (int t = 0; t < n_topics_; ++t)
      if (topics_[t].name == name) return t;
    return -1;
  }

  // The oldest seq held of topic t (0 for none) and its time.
  std::uint64_t oldest_of(int t, std::uint64_t* t_ns = nullptr) const {
    if (topics_[t].held == 0) return 0;
    for (std::size_t k = 0; k < count_; ++k) {
      const Entry& e = index_[(head_ + k) % index_.size()];
      if (e.topic == t) {
        if (t_ns != nullptr) *t_ns = e.t_ns;
        return e.seq;
      }
    }
    return 0;
  }

  double seconds_locked() const {
    if (count_ == 0) return 0.0;
    const Entry& a = index_[head_];
    return static_cast<double>(newest_ns_ - a.t_ns) / 1e9;
  }

  void drop_oldest() {
    const Entry& e = index_[head_];
    bytes_ -= e.len;
    --topics_[e.topic].held;
    head_ = (head_ + 1) % index_.size();
    if (--count_ == 0) {
      head_ = 0;
      tail_off_ = 0;
    }
  }

  // Where a message of n bytes goes: after the newest, or at the start when it does not fit before the end.
  std::size_t place(std::size_t n) const { return tail_off_ + n <= cap_ ? tail_off_ : 0; }

  // Does [p, p+n) overlap what the ring holds?
  bool overlaps(std::size_t p, std::size_t n) const {
    if (count_ == 0) return false;
    const std::size_t s = index_[head_].off, e = tail_off_;
    if (s < e) return p < e && p + n > s;          // held: [s, e)
    return p < e || p + n > s;                     // held: [s, cap) and [0, e)
  }

  void keep(int topic, std::uint64_t seq, std::uint64_t t_ns, const unsigned char* d, std::size_t n) {
    if (t_ns > newest_ns_) newest_ns_ = t_ns;
    const std::uint64_t floor = newest_ns_ > static_cast<std::uint64_t>(max_age_ns_) ? newest_ns_ - static_cast<std::uint64_t>(max_age_ns_) : 0;
    while (count_ > 0 && index_[head_].t_ns < floor) {
      drop_oldest();
      ++stats_.dropped_old;
    }
    if (n > cap_ || n > kReplyMaxBytes) {  // (a reply could never carry it: the logger marks it as a hole, not a stalled catch-up)
      ++stats_.not_kept;
      return;
    }
    while (count_ > 0 && (count_ == index_.size() || overlaps(place(n), n))) {
      drop_oldest();
      ++stats_.dropped_full;
    }
    const std::size_t p = place(n);
    std::memcpy(data_ + p, d, n);
    Entry& e = index_[(head_ + count_) % index_.size()];
    e.off = p;
    e.len = n;
    e.seq = seq;
    e.t_ns = t_ns;
    e.topic = topic;
    ++count_;
    tail_off_ = p + n;
    bytes_ += n;
    ++topics_[topic].held;
    ++stats_.kept;
    stats_.peak_bytes = std::max(stats_.peak_bytes, bytes_);
    stats_.peak_entries = std::max(stats_.peak_entries, count_);
  }

  // A RunRecord is about to be kept: RUN_START opens the run (each topic's first message from start - pre_ns), RUN_END closes it.
  void run_phase(const unsigned char* d, std::size_t n, std::uint64_t t_ns) {
    std::size_t i = 0;
    wire::Field f;
    std::uint64_t phase = 0, start_utc = 0, pre = 0;
    std::string id;
    while (wire::next(d, n, &i, &f)) {
      if (f.num == 2 && f.type == 0) phase = f.v;
      else if (f.num == 3 && f.type == 2) id.assign(reinterpret_cast<const char*>(d + f.value), f.end - f.value);
      else if (f.num == 8 && f.type == 0) start_utc = f.v;
      else if (f.num == 9 && f.type == 0) pre = f.v;
    }
    for (int t = 0; t < n_topics_; ++t) topics_[t].run_first = 0;
    run_id_.clear();
    if (phase != 1) return;  // RUN_END (or none): no run on
    run_id_ = id.empty() ? std::string("run") : id;
    const std::uint64_t from = (start_utc != 0 ? start_utc : t_ns) - std::min(pre, start_utc != 0 ? start_utc : t_ns);
    for (std::size_t k = 0; k < count_; ++k) {
      const Entry& e = index_[(head_ + k) % index_.size()];
      if (e.t_ns >= from && topics_[e.topic].run_first == 0) topics_[e.topic].run_first = e.seq;
    }
  }

  const std::uint64_t stream_;
  const std::size_t cap_;
  const std::int64_t max_age_ns_;
  mutable std::mutex mu_;
  std::unique_ptr<unsigned char[]> buf_;  // allocated once (its pages are touched as the ring fills)
  unsigned char* const data_;             // buf_'s bytes
  std::vector<Entry> index_;              // a circle of count_ entries from head_, oldest first
  std::size_t head_ = 0, count_ = 0, tail_off_ = 0, bytes_ = 0;
  std::uint64_t newest_ns_ = 0;
  Topic topics_[kMaxRingTopics];
  int n_topics_ = 0, run_topic_ = -1;
  std::string run_id_;
  RingStats stats_;
  std::uint64_t stats_unknown_topic_ = 0;
};

}  // namespace rec
}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_REC_RING_HPP
