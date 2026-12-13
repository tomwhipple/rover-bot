// pi/slam/recorder.hpp: the recorder thread's body. It drains the queues the producers fill (frames as
// the camera sent them, stream notes, IMU reports, bus messages) into a recording (pi/vision/
// recording.hpp), and never makes a producer wait: if the disk is slow the queues fill, and the
// producers drop and count (SpscRing::claim), not the recorder.
//
// Writer is RecordingWriter, or anything with its frame(), event(), flush() and error() (the tests'
// slow disk). Writes go through the writer's own large buffers (1 MiB for the frames), flushed at
// least once a second so that a power cut loses at most a second.
//
// The recorder takes no lock and allocates nothing while it runs. When the writer fails (disk full,
// disk gone) it keeps draining so that the producers are never blocked, counts what it could not
// write, and says so in failed()/error().
#ifndef ROVER_SLAM_RECORDER_HPP
#define ROVER_SLAM_RECORDER_HPP

#include <atomic>
#include <cstdint>
#include <string>

#include "boot_clock.hpp"
#include "messages.hpp"
#include "rec_publish.hpp"
#include "spsc_ring.hpp"

namespace rover {
namespace slam {

// The queues into the recorder.
struct RecorderQueues {
  SpscRing<JpegSlot>* frames = nullptr;
  SpscRing<NoteMsg>* notes = nullptr;
  SpscRing<ImuMsg>* imu = nullptr;
  SpscRing<BusMsg>* bus = nullptr;
  SpscRing<BusMsg>* tof = nullptr;  // time-of-flight frames (tof_record.hpp), a producer of their own
};

// What the recorder wrote; read from any thread.
struct RecorderStats {
  std::atomic<std::uint64_t> frames_written{0};
  std::atomic<std::uint64_t> imu_written{0};          // samples
  std::atomic<std::uint64_t> imu_restarts_written{0};
  std::atomic<std::uint64_t> bus_written{0};
  std::atomic<std::uint64_t> notes_written{0};
  std::atomic<std::uint64_t> lost_to_write_failure{0};  // items drained after the writer failed
  std::atomic<std::uint64_t> slow_writes{0};           // calls to the writer that took over 100 ms
  std::atomic<std::int64_t> max_write_ns{0};           // the longest call to the writer
  std::atomic<bool> failed{false};
};

template <class Writer>
class Recorder {
 public:
  Recorder(Writer& writer, const RecorderQueues& q, const std::atomic<bool>& producers_done,
           RecorderStats& stats)
      : w_(writer), q_(q), done_(producers_done), st_(stats) {}

  // The thread body: returns once the producers are done and every queue is empty.
  void run() {
    std::int64_t last_flush = boot_ns();
    for (;;) {
      // Read the flag before draining: whatever was published before the producers finished is
      // seen by the drain that follows.
      const bool done = done_.load(std::memory_order_acquire);
      const bool any = drain();
      const std::int64_t now = boot_ns();
      if (now - last_flush >= kFlushNs) {
        timed([&] { return w_.flush(); });
        last_flush = boot_ns();
      }
      if (done && !any) break;
      if (!any) sleep_for_ns(kIdleNs);
    }
    timed([&] { return w_.flush(); });
  }

  const std::string& error() const { return w_.error(); }

 private:
  static constexpr std::int64_t kFlushNs = 1000000000;
  static constexpr std::int64_t kIdleNs = 5000000;
  static constexpr std::int64_t kSlowNs = 100000000;

  // Runs one call on the writer, timing it. False when it failed.
  template <class F>
  bool timed(F&& call) {
    if (st_.failed.load(std::memory_order_relaxed)) return false;
    const std::int64_t t0 = boot_ns();
    const bool ok = call();
    const std::int64_t dt = boot_ns() - t0;
    if (dt > st_.max_write_ns.load(std::memory_order_relaxed)) st_.max_write_ns.store(dt, std::memory_order_relaxed);
    if (dt > kSlowNs) st_.slow_writes.fetch_add(1, std::memory_order_relaxed);
    if (!ok) st_.failed.store(true, std::memory_order_release);
    return ok;
  }

  void lost() { st_.lost_to_write_failure.fetch_add(1, std::memory_order_relaxed); }

  // One pass over every queue; true when it found anything.
  // Everything that goes to the writer also goes to the process's record publisher when there is one (rec_publish.hpp), in
  // the same order, before the write: what the bus carries does not depend on the disk.
  bool drain() {
    bool any = false;
    rec::RecordPublisher* pub = rec::tap();
    if (q_.frames != nullptr) {
      while (JpegSlot* s = q_.frames->front()) {
        any = true;
        if (pub != nullptr) pub->frame(s->seq, s->camera_stream, s->sensor_boot_ns, s->arrival_ns, s->data, s->size, s->no_sensor_time);
        if (timed([&] { return w_.frame(s->data, s->size, s->sensor_boot_ns, s->arrival_ns); })) {
          st_.frames_written.fetch_add(1, std::memory_order_relaxed);
        } else {
          lost();
        }
        q_.frames->pop();
      }
    }
    if (q_.notes != nullptr) {
      while (NoteMsg* n = q_.notes->front()) {
        any = true;
        if (pub != nullptr) pub->event(n->kind, n->t_ns, n->data, n->len);
        if (timed([&] { return w_.event(n->kind, n->t_ns, n->data, n->len); })) {
          st_.notes_written.fetch_add(1, std::memory_order_relaxed);
        } else {
          lost();
        }
        q_.notes->pop();
      }
    }
    if (q_.imu != nullptr) {
      while (ImuMsg* m = q_.imu->front()) {
        any = true;
        std::uint16_t kind = 0;
        unsigned char payload[kImuPayload];
        const std::size_t len = encode_imu(*m, &kind, payload);
        if (pub != nullptr) pub->event(kind, m->t_ns, payload, static_cast<std::uint32_t>(len));
        if (timed([&] { return w_.event(kind, m->t_ns, payload, static_cast<std::uint32_t>(len)); })) {
          (m->kind == 0 ? st_.imu_written : st_.imu_restarts_written).fetch_add(1, std::memory_order_relaxed);
        } else {
          lost();
        }
        q_.imu->pop();
      }
    }
    if (q_.bus != nullptr) {
      while (BusMsg* m = q_.bus->front()) {
        any = true;
        if (pub != nullptr) pub->event(m->kind, m->t_ns, m->data, m->len);
        if (timed([&] { return w_.event(m->kind, m->t_ns, m->data, m->len); })) {
          st_.bus_written.fetch_add(1, std::memory_order_relaxed);
        } else {
          lost();
        }
        q_.bus->pop();
      }
    }
    if (q_.tof != nullptr) {
      while (BusMsg* m = q_.tof->front()) {
        any = true;
        if (pub != nullptr) pub->event(m->kind, m->t_ns, m->data, m->len);
        if (timed([&] { return w_.event(m->kind, m->t_ns, m->data, m->len); })) {
          st_.bus_written.fetch_add(1, std::memory_order_relaxed);
        } else {
          lost();
        }
        q_.tof->pop();
      }
    }
    return any;
  }

  Writer& w_;
  RecorderQueues q_;
  const std::atomic<bool>& done_;
  RecorderStats& st_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_RECORDER_HPP
