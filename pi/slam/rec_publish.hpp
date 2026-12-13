// pi/slam/rec_publish.hpp: roverslam publishes the record of what it took in and wrote, beside the files it writes
// (rover-bot#163, robo-control docs/recording.md "A run's record from the robot", docs/interfaces.md section 15):
//
//   rec/events          the events.bin records, unchanged and in the recorder's order, a batch every 100 ms (RecordEvents)
//   rec/frames          one row per frame the recorder took: the camera's X-Frame-Seq, exposure and arrival times, size, CRC32
//                       and the pan the fusion used at the exposure, a batch every second (FrameIndex)
//   rec/table/<name>    odom, explore-trace, explore-decisions, home, home-fixes, corrections: CSV rows exactly as the files
//                       hold them, with the header line as `columns` in every message, a batch every second (RecordRows)
//   rec/run             RUN_START and RUN_END with the lines of run.txt and meta.txt (RunRecord)
//
// Every message has Header.stream (the process's start, microseconds UTC) and Header.seq (from 1, per topic).
//
// The producers (the recorder thread, the main thread's results, the explorer, the home marker, the corrector, the run
// recorder) hand items to RecordPublisher's queue and go on: a lock held for one memcpy into a buffer allocated once, never
// a wait on the bus. A full queue drops the item and counts it (before it is numbered: no ring has it). One thread of its own
// (rs-recpub, main.cpp) takes the queue, batches, encodes (pb_encode.hpp) and puts; what it puts goes through the ring
// (rec_ring.hpp), which keeps it for rec/replay whether the bus takes it or not.
//
// The tables written with fprintf go through tee_open(): the file is written as before, and each line the stream writes
// is also handed here (the first one is the header). The odometry's rows are formatted once (odom_csv.hpp) and handed
// here always, in a run or not; the other tables exist only in a run. A row carries its run's id (the run directory's
// name, RunRecord.run_id); "" outside a run.
//
// FrameIndex.flags: bit 0, the stream gave no sensor time for the frame (the arrival time stands in); bit 1 (the
// rover's), the fusion had no pan for the frame by the time its row went out (pan_mrad 0): the core skipped it, or
// it runs without the camera's pan.
#ifndef ROVER_SLAM_REC_PUBLISH_HPP
#define ROVER_SLAM_REC_PUBLISH_HPP

#include <sys/types.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "crc32.hpp"
#include "pb_encode.hpp"

namespace rover {
namespace slam {
namespace rec {

enum TableId : int { kOdom = 0, kExploreTrace, kExploreDecisions, kHome, kHomeFixes, kCorrections, kTables };

inline const char* table_name(int t) {
  static const char* const names[kTables] = {"odom", "explore-trace", "explore-decisions", "home", "home-fixes", "corrections"};
  return t >= 0 && t < kTables ? names[t] : "";
}

// What a put is for: rec/events, rec/frames, rec/run, or rec/table/<table_name(topic - kTopicTable)>.
enum TopicId : int { kTopicEvents = 0, kTopicFrames, kTopicRun, kTopicTable, kTopics = kTopicTable + kTables };

inline std::string topic_name(int topic) {
  if (topic == kTopicEvents) return "rec/events";
  if (topic == kTopicFrames) return "rec/frames";
  if (topic == kTopicRun) return "rec/run";
  return std::string("rec/table/") + table_name(topic - kTopicTable);
}

constexpr const char* kEventsFormat = "rover-events-1";
constexpr std::int64_t kEventsPeriodNs = 100000000;   // rec/events: a batch every 100 ms
constexpr std::int64_t kRowsPeriodNs = 1000000000;    // rec/frames and the tables: every second
constexpr std::size_t kBatchBytes = 16384;            // a batch is closed at 16 KiB (interfaces.md section 15)
constexpr std::size_t kMaxMessage = 40960;            // the encoder's buffer: a batch and its header, with room
constexpr std::int64_t kPanWaitNs = 1000000000;       // a frame's row waits this long for the fusion's pan at the most

// A run's start or end (RunRecord), as the run recorder knows it.
struct RunInfo {
  int phase = 1;  // 1 RUN_START, 2 RUN_END
  std::string run_id, kind, map_id;
  std::uint64_t request_id = 0;
  std::int64_t start_boot_ns = 0;
  std::uint64_t start_utc_ns = 0;
  std::int64_t pre_ns = 0, end_boot_ns = 0, tail_ns = 0;
  std::uint32_t end_reason = 0;  // ExploreEnd
  std::string end_text;
  std::vector<std::pair<std::string, std::string>> run, meta;
};

struct Stats {
  std::uint64_t items = 0, dropped = 0, dropped_bytes = 0;  // into the queue, and not, because it was full
  std::uint64_t messages[kTopics] = {}, bytes[kTopics] = {};
  std::uint64_t put_failures = 0, encode_failures = 0;
  std::uint64_t frames_no_pan = 0;
};

class RecordPublisher {
 public:
  // queue_bytes: each of the two halves of the queue (allocated here, once). stream: Header.stream of every message.
  explicit RecordPublisher(std::uint64_t stream, std::size_t queue_bytes = std::size_t{1} << 20)
      : stream_(stream), cap_(queue_bytes) {
    front_.reserve(cap_);
    back_.reserve(cap_);
    enc_.resize(kMaxMessage);
    events_.reserve(kBatchBytes + 4096);
  }

  std::uint64_t stream() const { return stream_; }

  // ---- the producers: any thread ----
  // One events.bin record (recording.hpp: int64 boot_ns, u16 kind, u16 0, u32 len, the payload).
  void event(std::uint16_t kind, std::int64_t t_ns, const void* payload, std::uint32_t len) {
    unsigned char rec[16];
    put64(rec, static_cast<std::uint64_t>(t_ns));
    rec[8] = static_cast<unsigned char>(kind & 0xffu);
    rec[9] = static_cast<unsigned char>(kind >> 8);
    rec[10] = rec[11] = 0;
    put32(rec + 12, len);
    push(kItemEvent, 0, rec, sizeof rec, payload, len);
  }

  // One frame the recorder took; the CRC is computed here, on the caller's thread.
  void frame(std::uint64_t seq, std::uint64_t camera_stream, std::int64_t sensor_ns, std::int64_t arrival_ns, const unsigned char* jpeg,
             std::uint32_t size, bool no_sensor_time) {
    FrameItem f;
    f.seq = seq;
    f.camera_stream = camera_stream;
    f.sensor_ns = sensor_ns;
    f.arrival_ns = arrival_ns;
    f.size = size;
    f.crc = crc32(jpeg, size);
    f.flags = no_sensor_time ? 1u : 0u;
    push(kItemFrame, 0, &f, sizeof f, nullptr, 0);
  }

  // The pan the fusion used for the frame of sensor time t_ns (FrameResult: the core's), radians, left positive.
  void pan(std::int64_t t_ns, double pan_rad) {
    PanItem p;
    p.t_ns = t_ns;
    p.pan_rad = pan_rad;
    push(kItemPan, 0, &p, sizeof p, nullptr, 0);
  }

  // A table's header line and its rows, each with or without its line end (it is not published).
  void columns(int table, const char* text, std::size_t n) { push(kItemColumns, static_cast<std::uint8_t>(table), nullptr, 0, text, strip(text, n)); }
  void row(int table, const char* text, std::size_t n, const std::string& run_id) {
    unsigned char head[64];
    const std::size_t idn = std::min<std::size_t>(run_id.size(), sizeof head - 1);
    head[0] = static_cast<unsigned char>(idn);
    std::copy(run_id.begin(), run_id.begin() + static_cast<std::ptrdiff_t>(idn), head + 1);  // (a length and bytes, no terminator)
    push(kItemRow, static_cast<std::uint8_t>(table), head, idn + 1, text, strip(text, n));
  }

  // A run's start or end. Encoded here (rare, never on a hot thread); every open batch is closed before it goes out.
  void run(const RunInfo& r) {
    std::vector<unsigned char> body(65536);
    pb_out::Writer w(body.data(), body.size());
    w.varint_field(2, static_cast<std::uint64_t>(r.phase));
    w.string_field(3, r.run_id.data(), r.run_id.size());
    w.string_field(4, r.kind.data(), r.kind.size());
    w.string_field(5, r.map_id.data(), r.map_id.size());
    w.varint_field(6, r.request_id);
    w.int64_field(7, r.start_boot_ns);
    w.varint_field(8, r.start_utc_ns);
    w.int64_field(9, r.pre_ns);
    w.int64_field(10, r.end_boot_ns);
    w.int64_field(11, r.tail_ns);
    w.varint_field(12, r.end_reason);
    w.string_field(13, r.end_text.data(), r.end_text.size());
    for (int f = 14; f <= 15; ++f)
      for (const auto& kv : f == 14 ? r.run : r.meta) {
        const std::size_t m = w.begin(static_cast<std::uint32_t>(f));
        w.string_field(1, kv.first.data(), kv.first.size());
        w.string_field(2, kv.second.data(), kv.second.size());
        w.end(m);
      }
    if (w.overflow()) {
      std::lock_guard<std::mutex> g(mu_);
      ++stats_.encode_failures;
      return;
    }
    push(kItemRun, 0, nullptr, 0, body.data(), static_cast<std::uint32_t>(w.size()));
  }

  // ---- the publishing thread ----
  // Takes what the producers queued, closes the batches that are due (all of them with `flush_all`) and puts them:
  // put(topic, bytes, n) -> bool (TopicId). `wall` is UTC now, for Header.source_time_ns.
  template <class Put>
  void pump(Put&& put, std::int64_t now, std::uint64_t wall, bool synced, bool flush_all = false) {
    now_ = now;
    wall_ = wall;
    synced_ = synced;
    {
      std::lock_guard<std::mutex> g(mu_);
      front_.swap(back_);
    }
    std::size_t at = 0;
    while (at + 8 <= back_.size()) {
      const unsigned char* h = &back_[at];
      const std::uint32_t len = get32(h);
      take(put, h[4], h[5], h + 8, len);
      at += 8 + len;
    }
    back_.clear();
    release_frames(put, flush_all);
    if (events_n_ > 0 && (flush_all || now - events_at_ >= kEventsPeriodNs)) close_events(put);
    if (frames_.n() > 0 && (flush_all || now - frames_at_ >= kRowsPeriodNs)) close_frames(put);
    for (int t = 0; t < kTables; ++t)
      if (!tables_[t].rows.empty() && (flush_all || now - tables_[t].at >= kRowsPeriodNs)) close_table(put, t);
  }

  Stats stats() const {
    std::lock_guard<std::mutex> g(mu_);
    Stats s = stats_;
    for (int k = 0; k < kTopics; ++k) {
      s.messages[k] = messages_[k];
      s.bytes[k] = bytes_[k];
    }
    s.put_failures = put_failures_;
    s.frames_no_pan = frames_no_pan_;
    s.encode_failures += encode_failures_;
    return s;
  }

 private:
  enum : std::uint8_t { kItemEvent = 1, kItemFrame, kItemPan, kItemColumns, kItemRow, kItemRun };
  struct FrameItem {
    std::uint64_t seq = 0, camera_stream = 0;
    std::int64_t sensor_ns = 0, arrival_ns = 0;
    std::uint32_t size = 0, crc = 0, flags = 0;
  };
  struct PanItem {
    std::int64_t t_ns = 0;
    double pan_rad = 0;
  };
  struct PendingFrame {
    FrameItem f;
    std::int64_t queued = 0;
    bool have_pan = false;
    double pan_rad = 0;
  };
  struct FrameBatch {
    std::uint64_t camera_stream = 0;
    std::vector<std::uint64_t> seq, sensor, arrival;
    std::vector<std::uint32_t> size, crc, flags;
    std::vector<std::int32_t> pan;
    std::size_t n() const { return seq.size(); }
    void clear() {
      seq.clear();
      sensor.clear();
      arrival.clear();
      size.clear();
      crc.clear();
      flags.clear();
      pan.clear();
    }
  };
  struct TableBatch {
    std::string columns, run_id;
    std::vector<std::string> rows;
    std::size_t bytes = 0;
    std::int64_t at = 0;
  };

  static std::uint32_t strip(const char* s, std::size_t n) {
    while (n > 0 && (s[n - 1] == '\n' || s[n - 1] == '\r')) --n;
    return static_cast<std::uint32_t>(n);
  }
  static void put32(unsigned char* p, std::uint32_t v) {
    for (int k = 0; k < 4; ++k) p[k] = static_cast<unsigned char>(v >> (8 * k));
  }
  static void put64(unsigned char* p, std::uint64_t v) {
    for (int k = 0; k < 8; ++k) p[k] = static_cast<unsigned char>(v >> (8 * k));
  }
  static std::uint32_t get32(const unsigned char* p) {
    return static_cast<std::uint32_t>(p[0]) | static_cast<std::uint32_t>(p[1]) << 8 | static_cast<std::uint32_t>(p[2]) << 16 |
           static_cast<std::uint32_t>(p[3]) << 24;
  }
  static std::int64_t get64(const unsigned char* p) {
    std::uint64_t v = 0;
    for (int k = 0; k < 8; ++k) v |= static_cast<std::uint64_t>(p[k]) << (8 * k);
    return static_cast<std::int64_t>(v);
  }

  // One item: an 8-byte head (length, type, sub) and its two parts, or nothing and a drop when it does not fit.
  void push(std::uint8_t type, std::uint8_t sub, const void* a, std::size_t na, const void* b, std::size_t nb) {
    const std::size_t len = na + nb;
    std::lock_guard<std::mutex> g(mu_);
    if (front_.size() + 8 + len > cap_) {
      ++stats_.dropped;
      stats_.dropped_bytes += len;
      return;
    }
    unsigned char h[8] = {0, 0, 0, 0, type, sub, 0, 0};
    put32(h, static_cast<std::uint32_t>(len));
    front_.insert(front_.end(), h, h + 8);
    if (na > 0) front_.insert(front_.end(), static_cast<const unsigned char*>(a), static_cast<const unsigned char*>(a) + na);
    if (nb > 0) front_.insert(front_.end(), static_cast<const unsigned char*>(b), static_cast<const unsigned char*>(b) + nb);
    ++stats_.items;
  }

  template <class Put>
  void take(Put& put, std::uint8_t type, std::uint8_t sub, const unsigned char* p, std::uint32_t len) {
    switch (type) {
      case kItemEvent: {
        if (events_n_ > 0 && events_.size() + len > kBatchBytes) close_events(put);
        const std::int64_t t = get64(p);
        if (events_n_ == 0) {
          events_at_ = now_;
          events_first_ = t;
        }
        events_.insert(events_.end(), p, p + len);
        events_last_ = t;
        ++events_n_;
        break;
      }
      case kItemFrame: {
        PendingFrame pf;
        std::memcpy(&pf.f, p, sizeof pf.f);
        pf.queued = now_;
        for (const PanItem& q : pans_)
          if (q.t_ns == pf.f.sensor_ns) {
            pf.have_pan = true;
            pf.pan_rad = q.pan_rad;
          }
        pending_.push_back(pf);
        break;
      }
      case kItemPan: {
        PanItem q;
        std::memcpy(&q, p, sizeof q);
        bool used = false;
        for (PendingFrame& pf : pending_)
          if (!pf.have_pan && pf.f.sensor_ns == q.t_ns) {
            pf.have_pan = true;
            pf.pan_rad = q.pan_rad;
            used = true;
          }
        if (!used) {  // the fusion was ahead of the recorder: kept for the row to come
          pans_.push_back(q);
          if (pans_.size() > 64) pans_.pop_front();
        }
        break;
      }
      case kItemColumns: {
        if (sub >= kTables) break;
        TableBatch& b = tables_[sub];
        if (b.columns.size() != len || std::memcmp(b.columns.data(), p, len) != 0) {
          if (!b.rows.empty()) close_table(put, sub);
          b.columns.assign(reinterpret_cast<const char*>(p), len);
        }
        break;
      }
      case kItemRow: {
        if (sub >= kTables || len < 1) break;
        TableBatch& b = tables_[sub];
        const std::size_t idn = p[0];
        if (1 + idn > len) break;
        const char* id = reinterpret_cast<const char*>(p + 1);
        const char* text = id + idn;
        const std::size_t tn = len - 1 - idn;
        if (!b.rows.empty() && (b.run_id.size() != idn || std::memcmp(b.run_id.data(), id, idn) != 0 || b.bytes + tn > kBatchBytes))
          close_table(put, sub);
        if (b.rows.empty()) {
          b.at = now_;
          b.run_id.assign(id, idn);
        }
        b.rows.emplace_back(text, tn);
        b.bytes += tn + 2;
        break;
      }
      case kItemRun: {  // the open batches go first (a frame's row still waiting for its pan is in none yet: it keeps waiting)
        release_frames(put, false);
        if (events_n_ > 0) close_events(put);
        if (frames_.n() > 0) close_frames(put);
        for (int t = 0; t < kTables; ++t)
          if (!tables_[t].rows.empty()) close_table(put, t);
        pb_out::Writer w(enc_.data(), enc_.size());
        header(w, kTopicRun);
        w.raw(reinterpret_cast<const char*>(p), len);
        send(put, kTopicRun, w);
        break;
      }
      default: break;
    }
  }

  // The rows whose pan has come, or that waited long enough, in order, into the frames' batch.
  template <class Put>
  void release_frames(Put& put, bool all) {
    while (!pending_.empty()) {
      const PendingFrame& pf = pending_.front();
      if (!pf.have_pan && !all && now_ - pf.queued < kPanWaitNs) break;
      if (frames_.n() > 0 && (frames_.camera_stream != pf.f.camera_stream || frames_.n() * 48 > kBatchBytes)) close_frames(put);
      if (frames_.n() == 0) {
        frames_at_ = now_;
        frames_.camera_stream = pf.f.camera_stream;
      }
      frames_.seq.push_back(pf.f.seq);
      frames_.sensor.push_back(static_cast<std::uint64_t>(pf.f.sensor_ns));
      frames_.arrival.push_back(static_cast<std::uint64_t>(pf.f.arrival_ns));
      frames_.size.push_back(pf.f.size);
      frames_.crc.push_back(pf.f.crc);
      std::uint32_t flags = pf.f.flags;
      if (!pf.have_pan) {
        flags |= 2u;
        ++frames_no_pan_;
      }
      frames_.flags.push_back(flags);
      frames_.pan.push_back(pf.have_pan ? static_cast<std::int32_t>(std::lround(pf.pan_rad * 1000.0)) : 0);
      pending_.pop_front();
    }
  }

  void header(pb_out::Writer& w, int topic) {
    unsigned char hb[64];
    pb_out::Writer h(hb, sizeof hb);
    h.varint_field(1, wall_);
    h.bool_field(2, synced_);
    h.varint_field(3, seq_[topic] + 1);
    h.varint_field(5, stream_);
    w.message_header(1, h.size());
    w.raw(reinterpret_cast<const char*>(hb), h.size());
  }

  template <class Put>
  void send(Put& put, int topic, const pb_out::Writer& w) {
    if (w.overflow()) {
      ++encode_failures_;
      return;
    }
    ++seq_[topic];  // a message made is a number used, whether the bus took it or not: a gap the ring will fill
    if (!put(topic, enc_.data(), w.size())) {
      ++put_failures_;
      return;
    }
    ++messages_[topic];
    bytes_[topic] += w.size();
  }

  template <class Put>
  void close_events(Put& put) {
    pb_out::Writer w(enc_.data(), enc_.size());
    header(w, kTopicEvents);
    w.string_field(2, kEventsFormat, std::strlen(kEventsFormat));
    w.varint_field(3, events_n_);
    w.bytes_field(4, events_.data(), events_.size());
    w.int64_field(5, events_first_);
    w.int64_field(6, events_last_);
    send(put, kTopicEvents, w);
    events_.clear();
    events_n_ = 0;
  }

  template <class Put>
  void close_frames(Put& put) {
    pb_out::Writer w(enc_.data(), enc_.size());
    header(w, kTopicFrames);
    w.string_field(2, "mast", 4);
    w.varint_field(3, frames_.camera_stream);
    const std::size_t n = frames_.n();
    w.packed_varint64(4, frames_.seq.data(), n);
    w.packed_varint64(5, frames_.sensor.data(), n);
    w.packed_varint64(6, frames_.arrival.data(), n);
    w.packed_uint32(7, frames_.size.data(), n);
    w.packed_fixed32(8, frames_.crc.data(), n);
    w.packed_sint32(9, frames_.pan.data(), n);
    w.packed_uint32(10, frames_.flags.data(), n);
    send(put, kTopicFrames, w);
    frames_.clear();
  }

  template <class Put>
  void close_table(Put& put, int t) {
    TableBatch& b = tables_[t];
    pb_out::Writer w(enc_.data(), enc_.size());
    header(w, kTopicTable + t);
    const char* name = table_name(t);
    w.string_field(2, name, std::strlen(name));
    w.string_field(3, b.columns.data(), b.columns.size());
    for (const std::string& r : b.rows) w.string_always(4, r.data(), r.size());
    w.string_field(5, b.run_id.data(), b.run_id.size());
    send(put, kTopicTable + t, w);
    b.rows.clear();
    b.bytes = 0;
  }

  const std::uint64_t stream_;
  const std::size_t cap_;
  mutable std::mutex mu_;
  std::vector<unsigned char> front_, back_;  // the producers fill front_; the publisher swaps and reads back_
  Stats stats_;                              // (under mu_: items and drops)

  // the publishing thread's own
  std::int64_t now_ = 0;
  std::uint64_t wall_ = 0;
  bool synced_ = false;
  std::vector<unsigned char> enc_;
  std::uint64_t seq_[kTopics] = {};
  std::uint64_t messages_[kTopics] = {}, bytes_[kTopics] = {};
  std::uint64_t put_failures_ = 0, encode_failures_ = 0, frames_no_pan_ = 0;
  std::vector<unsigned char> events_;
  std::uint64_t events_n_ = 0;
  std::int64_t events_at_ = 0, events_first_ = 0, events_last_ = 0;
  std::deque<PendingFrame> pending_;
  std::deque<PanItem> pans_;
  FrameBatch frames_;
  std::int64_t frames_at_ = 0;
  TableBatch tables_[kTables];
};

// ---- the process's publisher, for the producers that are not handed one ----
inline std::atomic<RecordPublisher*>& tap_slot() {
  static std::atomic<RecordPublisher*> p{nullptr};
  return p;
}
inline RecordPublisher* tap() { return tap_slot().load(std::memory_order_acquire); }
inline void set_tap(RecordPublisher* p) { tap_slot().store(p, std::memory_order_release); }

// ---- a table's file that is also published ----
namespace tee_detail {
struct Cookie {
  std::FILE* real = nullptr;
  int table = 0;
  std::string run_id, line;
  bool header_seen = false;
};
inline ssize_t write(void* c, const char* buf, std::size_t n) {
  Cookie* k = static_cast<Cookie*>(c);
  const std::size_t w = std::fwrite(buf, 1, n, k->real);
  std::fflush(k->real);  // the table's stream decides when its bytes reach the file, as it did with the file itself
  RecordPublisher* p = tap();
  for (std::size_t i = 0; i < w; ++i) {
    if (buf[i] != '\n') {
      k->line.push_back(buf[i]);
      continue;
    }
    if (p != nullptr) {
      if (!k->header_seen) p->columns(k->table, k->line.data(), k->line.size());
      else p->row(k->table, k->line.data(), k->line.size(), k->run_id);
    }
    k->header_seen = true;
    k->line.clear();
  }
  if (w < n) return w > 0 ? static_cast<ssize_t>(w) : -1;
  return static_cast<ssize_t>(n);
}
inline int close(void* c) {
  Cookie* k = static_cast<Cookie*>(c);
  const int r = std::fclose(k->real);
  delete k;
  return r;
}
}  // namespace tee_detail

// fopen(path, "w") for one of the tables, whose lines are also published (as `table`, tagged `run_id`) while a publisher
// is set; with none, the plain file.
inline std::FILE* tee_open(const std::string& path, int table, const std::string& run_id) {
  std::FILE* real = std::fopen(path.c_str(), "w");
  if (real == nullptr || tap() == nullptr) return real;
  tee_detail::Cookie* k = new tee_detail::Cookie;
  k->real = real;
  k->table = table;
  k->run_id = run_id;
  cookie_io_functions_t io;
  std::memset(&io, 0, sizeof io);
  io.write = tee_detail::write;
  io.close = tee_detail::close;
  std::FILE* f = fopencookie(k, "w", io);
  if (f == nullptr) {
    delete k;
    return real;
  }
  return f;
}

// The run directory's name, which is its run's id ("" for "").
inline std::string run_id_of(const std::string& dir) {
  const std::size_t s = dir.rfind('/');
  return s == std::string::npos ? dir : dir.substr(s + 1);
}

}  // namespace rec
}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_REC_PUBLISH_HPP
