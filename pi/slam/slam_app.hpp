// pi/slam/slam_app.hpp: roverslam's threads and queues. main.cpp makes the real parts (the camera's
// socket, the BNO085 on I2C, the zenoh bus, the recording on disk); the tests make fakes of the same
// shape and run this same code.
//
//   frame thread    rs-frame  FrameSource: socket -> MjpegReader -> (JPEG copy) -> recorder queue
//                                                               \-> decode to grey -> core queue
//   IMU thread      rs-imu    Bno08x<ImuBus>::step() on a timer -> core and recorder queues
//   bus thread      (main.cpp) the zenoh session; its callbacks call BusIngest::on_message
//   core thread     rs-core   the library (slam_lib.hpp): frames, IMU, bus messages
//   recorder thread rs-rec    the queues -> the recording (recorder.hpp)
//
// Every queue is a single-producer SpscRing of fixed capacity: when it is full the producer drops
// and counts, never waits. The recorder and the core each have a queue of their own from each
// producer, so a slow disk cannot hold up the core, nor a slow core the recording.
//
// Shutdown is in two steps: stop() ends the producers (frame, IMU), then tells the core and the
// recorder, which drain what is queued and end.
#ifndef ROVER_SLAM_SLAM_APP_HPP
#define ROVER_SLAM_SLAM_APP_HPP

#include <pthread.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "../imu/bno08x.hpp"
#include "boot_clock.hpp"
#include "frame_source.hpp"
#include "messages.hpp"
#include "pose_publisher.hpp"
#include "recorder.hpp"
#include "slam_lib.hpp"
#include "spsc_ring.hpp"

namespace rover {
namespace slam {

// Queue capacities (items), and what they hold at the rates the rover runs:
//   frames to the recorder 128   = 8.5 s of camera at 15/s (a disk stall of that length is ridden out)
//   frames to the core       8   = half a second (the core falls behind, it does not buffer)
//   IMU to the recorder   4096   = 13 s of the three reports at 100 Hz
//   IMU to the core       1024   = 3 s
//   bus to the recorder    512, to the core 256
//   notes                   64
struct Capacities {
  std::size_t rec_frames = 128;
  std::size_t core_frames = 8;
  std::size_t rec_imu = 4096;
  std::size_t core_imu = 1024;
  std::size_t rec_bus = 512;
  std::size_t core_bus = 256;
  std::size_t rec_notes = 64;
  std::size_t odom_rows = 256;  // the filter's frame results to the main thread (odom.csv): 17 s at 15 Hz; a full queue drops
  std::size_t pose_rows = 64;   // and to the bus thread (the pose message): 4 s at 15 Hz; a full queue drops
};

inline void name_thread(const char* name) { pthread_setname_np(pthread_self(), name); }

// rs-core's results to the main thread (odom.csv) and to the bus thread (the pose message), each through a
// queue of its own: never blocks (a full queue drops the result and counts it).
class ResultRing : public ResultSink {
 public:
  ResultRing(SpscRing<FrameResult>* rows, SpscRing<FrameResult>* pose) : rows_(rows), pose_(pose) {}
  void on_result(const FrameResult& r) override {
    push(rows_, r);
    push(pose_, r);
  }

 private:
  static void push(SpscRing<FrameResult>* ring, const FrameResult& r) {
    if (FrameResult* slot = ring->claim()) {
      *slot = r;
      ring->publish();
    }
  }
  SpscRing<FrameResult>* rows_;
  SpscRing<FrameResult>* pose_;
};

// The bus thread's way in: a message's kind (EventKind), its arrival time and bytes. The zenoh
// callbacks may run on several threads at once; the lock serialises them for the two copies into the
// queues (held for no I/O), which keeps each queue single-producer.
class BusIngest {
 public:
  BusIngest(SpscRing<BusMsg>* rec, SpscRing<BusMsg>* core) : rec_(rec), core_(core) {}

  void on_message(std::uint16_t kind, std::int64_t t_ns, const unsigned char* data, std::size_t len) {
    std::lock_guard<std::mutex> lock(mu_);
    ++received_;
    if (len > kMaxBusPayload) {
      ++oversize_;
      if (rec_ != nullptr) rec_->count_drop();
      if (core_ != nullptr) core_->count_drop();
      return;
    }
    push(rec_, kind, t_ns, data, len);
    push(core_, kind, t_ns, data, len);
  }

  std::uint64_t received() const {
    std::lock_guard<std::mutex> lock(mu_);
    return received_;
  }
  std::uint64_t oversize() const {
    std::lock_guard<std::mutex> lock(mu_);
    return oversize_;
  }

 private:
  static void push(SpscRing<BusMsg>* ring, std::uint16_t kind, std::int64_t t_ns, const unsigned char* data,
                   std::size_t len) {
    if (ring == nullptr) return;
    BusMsg* m = ring->claim();
    if (m == nullptr) return;
    m->t_ns = t_ns;
    m->kind = kind;
    m->len = static_cast<std::uint16_t>(len);
    if (len > 0) std::memcpy(m->data, data, len);
    ring->publish();
  }

  mutable std::mutex mu_;
  SpscRing<BusMsg>* rec_;
  SpscRing<BusMsg>* core_;
  std::uint64_t received_ = 0;
  std::uint64_t oversize_ = 0;
};

// Everything the run counted, gathered after it ended (or while it runs, from the atomics).
struct Summary {
  // frames
  std::uint64_t frames_received = 0;
  std::uint64_t frames_without_sensor_time = 0;
  std::uint64_t frames_dropped_recorder = 0;  // the recorder's queue was full
  std::uint64_t frames_dropped_core = 0;      // the core's queue was full (not decoded)
  std::uint64_t frames_decoded = 0;
  std::uint64_t decode_failures = 0;
  std::int64_t decode_total_ns = 0;
  std::int64_t decode_max_ns = 0;
  std::uint64_t rec_frames_high_water = 0;
  std::uint64_t core_frames_high_water = 0;
  std::uint64_t stream_connects = 0, stream_disconnects = 0, stream_failed_connects = 0, stream_refused = 0,
                stream_stalls = 0, stream_parts_dropped = 0, stream_bytes = 0;
  // IMU
  bool imu_present = false;
  std::uint64_t imu_samples = 0;             // delivered by the reader
  std::uint64_t imu_dropped_recorder = 0;
  std::uint64_t imu_dropped_core = 0;
  std::uint64_t rec_imu_high_water = 0;
  bno08x::Stats imu_stats;
  // bus
  std::uint64_t bus_received = 0;
  std::uint64_t bus_oversize = 0;
  std::uint64_t bus_dropped_recorder = 0;
  std::uint64_t bus_dropped_core = 0;
  std::uint64_t rec_bus_high_water = 0;
  // recorder
  bool recording = false;
  std::uint64_t rec_frames_written = 0, rec_imu_written = 0, rec_imu_restarts_written = 0, rec_bus_written = 0,
                rec_notes_written = 0, rec_lost_to_failure = 0, rec_slow_writes = 0;
  std::int64_t rec_max_write_ns = 0;
  bool rec_failed = false;
  // core
  Report core;
  std::int64_t core_frame_latency_max_ns = 0;  // from the sensor time to the core taking the frame
  std::int64_t core_frame_latency_sum_ns = 0;
  std::uint64_t core_frames_taken = 0;
  int frontend_threads = 0;  // OpenCV's thread count, set by the caller that chose it
  // the pose message (pose_publisher.hpp), set by the caller that runs the publisher on the bus thread
  bool pose_on = false;
  PoseStats pose;
  std::uint64_t pose_dropped_queue = 0;  // results rs-core could not hand over: the queue was full
};

struct Parts {
  StreamUrl url;
  FrameSourceOptions source;
  GreyDecoder* decoder = nullptr;   // null: frames are recorded but not decoded
  bno08x::Config imu;
  bool imu_keep_on = false;         // leave the reports on at the end (default: turn them off)
  Capacities cap;
  CoreConfig core;                  // the library's settings (camera geometry, gyro and pan signs)
  ImageTracker* tracker = nullptr;  // the front end (front_end.hpp), or null: the library only checks its inputs
};

// Writer: RecordingWriter-like (recorder.hpp), or null (nothing is recorded). ImuBus: LinuxI2c-like
// plus sleep_until(boot_ns), or null (no IMU).
template <class Writer, class ImuBus>
class Slam {  // NOLINT(clang-analyzer-optin.performance.Padding)
 public:
  Slam(const Parts& parts, Writer* writer, ImuBus* imu_bus)
      : parts_(parts),
        writer_(writer),
        imu_bus_(imu_bus),
        rec_frames_(parts.cap.rec_frames),
        core_frames_(parts.cap.core_frames),
        rec_imu_(parts.cap.rec_imu),
        core_imu_(parts.cap.core_imu),
        rec_bus_(parts.cap.rec_bus),
        core_bus_(parts.cap.core_bus),
        rec_notes_(parts.cap.rec_notes),
        odom_rows_(parts.cap.odom_rows),
        pose_rows_(parts.cap.pose_rows),
        ingest_(writer != nullptr ? &rec_bus_ : nullptr, &core_bus_),
        source_(parts.url, stop_, parts.source) {}

  Slam(const Slam&) = delete;
  Slam& operator=(const Slam&) = delete;
  ~Slam() { stop(); }

  BusIngest& ingest() { return ingest_; }

  // The oldest frame result rs-core has made that the caller has not taken, or false. For the thread that
  // writes odom.csv (one consumer): the core never waits for it, a full queue counts a drop.
  bool pop_result(FrameResult* out) {
    FrameResult* r = odom_rows_.front();
    if (r == nullptr) return false;
    *out = *r;
    odom_rows_.pop();
    return true;
  }
  std::uint64_t results_dropped() const { return odom_rows_.dropped(); }
  // The same for the bus thread's pose message (one consumer: that thread).
  bool pop_pose(FrameResult* out) {
    FrameResult* r = pose_rows_.front();
    if (r == nullptr) return false;
    *out = *r;
    pose_rows_.pop();
    return true;
  }
  std::uint64_t poses_dropped() const { return pose_rows_.dropped(); }
  const std::atomic<bool>& stop_flag() const { return stop_; }
  const FrameSourceStats& source_stats() const { return source_.stats(); }
  const RecorderStats& recorder_stats() const { return rec_stats_; }

  // Starts the threads.
  void start() {
    if (started_) return;
    started_ = true;
    if (writer_ != nullptr) recorder_thread_ = std::thread([this] { recorder_main(); });
    core_thread_ = std::thread([this] { core_main(); });
    if (imu_bus_ != nullptr) imu_thread_ = std::thread([this] { imu_main(); });
    frame_thread_ = std::thread([this] { frame_main(); });
  }

  // Ends the producers, then the core and the recorder once they have drained. Safe to call twice.
  void stop() {
    if (!started_ || stopped_) return;
    stopped_ = true;
    stop_.store(true, std::memory_order_release);
    if (frame_thread_.joinable()) frame_thread_.join();
    if (imu_thread_.joinable()) imu_thread_.join();
    producers_done_.store(true, std::memory_order_release);
    if (core_thread_.joinable()) core_thread_.join();
    if (recorder_thread_.joinable()) recorder_thread_.join();
  }

  void request_stop() { stop_.store(true, std::memory_order_release); }

  // The counts so far (final after stop()).
  Summary summary() const {
    Summary s;
    const FrameSourceStats& f = source_.stats();
    s.frames_received = frames_received_.load(std::memory_order_relaxed);
    s.frames_without_sensor_time = no_sensor_time_.load(std::memory_order_relaxed);
    s.frames_dropped_recorder = writer_ != nullptr ? rec_frames_.dropped() : 0;
    s.frames_dropped_core = core_frames_.dropped();
    s.frames_decoded = decoded_.load(std::memory_order_relaxed);
    s.decode_failures = decode_failures_.load(std::memory_order_relaxed);
    s.decode_total_ns = decode_total_ns_.load(std::memory_order_relaxed);
    s.decode_max_ns = decode_max_ns_.load(std::memory_order_relaxed);
    s.rec_frames_high_water = rec_frames_.high_water();
    s.core_frames_high_water = core_frames_.high_water();
    s.stream_connects = f.connects.load();
    s.stream_disconnects = f.disconnects.load();
    s.stream_failed_connects = f.failed_connects.load();
    s.stream_refused = f.refused.load();
    s.stream_stalls = f.stalls.load();
    s.stream_parts_dropped = f.parts_dropped.load();
    s.stream_bytes = f.bytes.load();
    s.imu_present = imu_bus_ != nullptr;
    s.imu_samples = imu_samples_.load(std::memory_order_relaxed);
    s.imu_dropped_recorder = writer_ != nullptr ? rec_imu_.dropped() : 0;
    s.imu_dropped_core = core_imu_.dropped();
    s.rec_imu_high_water = rec_imu_.high_water();
    if (stopped_) s.imu_stats = imu_stats_;
    s.bus_received = ingest_.received();
    s.bus_oversize = ingest_.oversize();
    s.bus_dropped_recorder = writer_ != nullptr ? rec_bus_.dropped() : 0;
    s.bus_dropped_core = core_bus_.dropped();
    s.rec_bus_high_water = rec_bus_.high_water();
    s.recording = writer_ != nullptr;
    s.rec_frames_written = rec_stats_.frames_written.load();
    s.rec_imu_written = rec_stats_.imu_written.load();
    s.rec_imu_restarts_written = rec_stats_.imu_restarts_written.load();
    s.rec_bus_written = rec_stats_.bus_written.load();
    s.rec_notes_written = rec_stats_.notes_written.load();
    s.rec_lost_to_failure = rec_stats_.lost_to_write_failure.load();
    s.rec_slow_writes = rec_stats_.slow_writes.load();
    s.rec_max_write_ns = rec_stats_.max_write_ns.load();
    s.rec_failed = rec_stats_.failed.load();
    if (stopped_) {
      s.core = core_report_;
      s.core_frame_latency_max_ns = core_latency_max_;
      s.core_frame_latency_sum_ns = core_latency_sum_;
      s.core_frames_taken = core_frames_taken_;
    }
    return s;
  }

 private:
  // ---- frame thread ----
  void frame_main() {
    name_thread("rs-frame");
    const bool rec = writer_ != nullptr;
    source_.run(
        [&](const MjpegFrame& f, std::int64_t arrival_ns) {
          frames_received_.fetch_add(1, std::memory_order_relaxed);
          const bool have_sensor = f.sensor_boot_ns >= 0;
          if (!have_sensor) no_sensor_time_.fetch_add(1, std::memory_order_relaxed);
          const std::int64_t t = have_sensor ? f.sensor_boot_ns : arrival_ns;
          if (rec) {
            if (f.size > kMaxJpeg) {
              rec_frames_.count_drop();
            } else if (JpegSlot* s = rec_frames_.claim()) {
              s->sensor_boot_ns = t;
              s->arrival_ns = arrival_ns;
              s->size = static_cast<std::uint32_t>(f.size);
              std::memcpy(s->data, f.jpeg, f.size);  // the one copy: the bytes are the socket buffer's
              rec_frames_.publish();
            }
          }
          if (parts_.decoder != nullptr) {
            if (GreySlot* g = core_frames_.claim()) {
              const std::int64_t t0 = boot_ns();
              int w = 0, h = 0;
              if (parts_.decoder->decode_half_grey(f.jpeg, f.size, g->data, kMaxGrey, &w, &h)) {
                const std::int64_t dt = boot_ns() - t0;
                decoded_.fetch_add(1, std::memory_order_relaxed);
                decode_total_ns_.fetch_add(dt, std::memory_order_relaxed);
                if (dt > decode_max_ns_.load(std::memory_order_relaxed)) decode_max_ns_.store(dt, std::memory_order_relaxed);
                g->t_ns = t;
                g->index = f.index;
                g->width = w;
                g->height = h;
                core_frames_.publish();
              } else {
                decode_failures_.fetch_add(1, std::memory_order_relaxed);
              }
            }
          }
        },
        [&](FrameSource::Note code, std::uint32_t value, std::int64_t t_ns) {
          if (!rec) return;
          if (NoteMsg* n = rec_notes_.claim()) {
            n->t_ns = t_ns;
            n->kind = kEvStream;
            n->len = kStreamPayload;
            std::memset(n->data, 0, sizeof n->data);
            n->data[0] = code;
            wire::put32(n->data + 4, value);
            rec_notes_.publish();
          }
        });
  }

  // ---- IMU thread ----
  void imu_main() {
    name_thread("rs-imu");
    bno08x::Bno08x<ImuBus> drv(*imu_bus_, parts_.imu);
    std::uint64_t seen_restarts = 0, seen_unsolicited = 0;
    const bool rec = writer_ != nullptr;
    const auto push = [&](const ImuMsg& m) {
      if (rec) {
        if (ImuMsg* s = rec_imu_.claim()) {
          *s = m;
          rec_imu_.publish();
        }
      }
      if (ImuMsg* s = core_imu_.claim()) {
        *s = m;
        core_imu_.publish();
      }
    };
    const auto on_event = [&](const bno08x::Event& e, std::int64_t packet_ns) {
      if (e.kind != bno08x::EventKind::kSample) return;
      const bno08x::Sample& s = e.sample;
      ImuMsg m{};
      m.t_ns = bno08x::sample_time_ns(packet_ns, s);
      m.packet_ns = packet_ns;
      m.kind = 0;
      m.report_id = s.report_id;
      m.accuracy = s.accuracy;
      m.sequence = s.sequence;
      m.count = s.count;
      for (int k = 0; k < 4; ++k) {
        m.raw[k] = s.raw[k];
        m.v[k] = static_cast<float>(s.v[k]);
      }
      imu_samples_.fetch_add(1, std::memory_order_relaxed);
      push(m);
    };
    while (!stop_.load(std::memory_order_relaxed)) {
      const std::int64_t next = drv.step(on_event);
      const bno08x::Stats& st = drv.stats();
      const auto restart = [&](std::uint8_t cause) {
        ImuMsg m{};
        m.t_ns = boot_ns();
        m.kind = cause;
        m.restarts = static_cast<std::uint32_t>(st.restarts);
        m.unsolicited = static_cast<std::uint32_t>(st.unsolicited_resets);
        m.attempts = static_cast<std::uint32_t>(st.attempts);
        push(m);
      };
      if (st.restarts != seen_restarts) {
        seen_restarts = st.restarts;
        restart(1);
      }
      if (st.unsolicited_resets != seen_unsolicited) {
        seen_unsolicited = st.unsolicited_resets;
        restart(2);
      }
      // Never asleep for long: a stop request is seen within 50 ms.
      const std::int64_t now = boot_ns();
      imu_bus_->sleep_until(next < now + 50000000 ? next : now + 50000000);
    }
    imu_stats_ = drv.stats();
    if (!parts_.imu_keep_on) drv.shutdown();
  }

  // ---- core thread ----
  void core_main() {
    name_thread("rs-core");
    ResultRing results(&odom_rows_, &pose_rows_);
    Core core(parts_.core, parts_.tracker, &results);
    core.set_clock(&boot_ns);  // the filter's cost per frame
    for (;;) {
      const bool done = producers_done_.load(std::memory_order_acquire);
      bool any = false;
      // The IMU and the bus first: a frame's result wants the gyro and the State up to its time, and
      // those are ahead of the frame by its decode and queue. (The library answers by time, so the
      // order only decides how soon a result is complete.)
      while (ImuMsg* m = core_imu_.front()) {
        any = true;
        if (m->kind == 0) {
          ImuIn in;
          in.t_ns = m->t_ns;
          in.report_id = m->report_id;
          in.accuracy = m->accuracy;
          in.sequence = m->sequence;
          in.count = m->count;
          for (int k = 0; k < 4; ++k) in.v[k] = m->v[k];
          core.on_imu(in);
        } else {
          ImuRestartIn in;
          in.t_ns = m->t_ns;
          in.cause = m->kind;
          core.on_imu_restart(in);
        }
        core_imu_.pop();
      }
      while (BusMsg* m = core_bus_.front()) {
        any = true;
        BusIn in;
        in.t_ns = m->t_ns;
        in.kind = m->kind;
        in.bytes = m->data;
        in.len = m->len;
        core.on_bus(in);
        core_bus_.pop();
      }
      if (GreySlot* g = core_frames_.front()) {
        any = true;
        const std::int64_t now = boot_ns();
        const std::int64_t lat = now - g->t_ns;
        core_latency_sum_ += lat;
        if (lat > core_latency_max_) core_latency_max_ = lat;
        ++core_frames_taken_;
        FrameIn in;
        in.t_ns = g->t_ns;
        in.index = g->index;
        in.grey = g->data;
        in.width = g->width;
        in.height = g->height;
        core.on_frame(in);
        core.note_frame_cost(boot_ns() - now);
        core_frames_.pop();  // one frame, then the inputs again: a long frame must not leave the IMU queue unread
      }
      if (done && !any) break;
      if (!any) sleep_for_ns(1000000);
    }
    core.flush();
    core_report_ = core.report();
  }

  // ---- recorder thread ----
  void recorder_main() {
    name_thread("rs-rec");
    RecorderQueues q;
    q.frames = &rec_frames_;
    q.notes = &rec_notes_;
    q.imu = &rec_imu_;
    q.bus = &rec_bus_;
    Recorder<Writer> rec(*writer_, q, producers_done_, rec_stats_);
    rec.run();
  }

  Parts parts_;
  Writer* writer_;
  ImuBus* imu_bus_;

  SpscRing<JpegSlot> rec_frames_;
  SpscRing<GreySlot> core_frames_;
  SpscRing<ImuMsg> rec_imu_;
  SpscRing<ImuMsg> core_imu_;
  SpscRing<BusMsg> rec_bus_;
  SpscRing<BusMsg> core_bus_;
  SpscRing<NoteMsg> rec_notes_;
  SpscRing<FrameResult> odom_rows_;
  SpscRing<FrameResult> pose_rows_;
  BusIngest ingest_;

  std::atomic<bool> stop_{false};
  std::atomic<bool> producers_done_{false};
  FrameSource source_;
  RecorderStats rec_stats_;

  std::atomic<std::uint64_t> frames_received_{0}, no_sensor_time_{0}, decoded_{0}, decode_failures_{0},
      imu_samples_{0};
  std::atomic<std::int64_t> decode_total_ns_{0}, decode_max_ns_{0};

  // Written by one thread, read after it was joined.
  bno08x::Stats imu_stats_;
  Report core_report_;
  std::int64_t core_latency_max_ = 0, core_latency_sum_ = 0;
  std::uint64_t core_frames_taken_ = 0;

  bool started_ = false;
  bool stopped_ = false;
  std::thread frame_thread_, imu_thread_, core_thread_, recorder_thread_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SLAM_APP_HPP
