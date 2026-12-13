// pi/frame_ring.hpp: rovercam's ring of the last frames it took (rover-bot#163, robo-control's
// docs/interfaces.md §6 "Frame numbers and catching up").
//
// Each frame the camera gives is numbered (seq, from 1, for as long as rovercam runs) and kept in the ring
// until the ring is full: then the oldest frames go first. The ring is full at `max_frames` frames (180 s
// at the stream's rate) or when the frames' bytes would pass `max_bytes` (96 MiB), whichever comes first.
// The slot table is allocated once, when the ring is made, and never grows; the frames' bytes are the
// buffers the camera thread filled, shared by refcount with every reader sending them, never copied per
// reader. A frame a reader is still sending when it leaves the ring stays alive until that send ends: at
// most one frame a reader beyond the ring.
//
// Readers take frames in two ways:
//   wait_newest(): the newest frame newer than the one it had (a console: frames skipped when slow);
//   wait_from():   the frame with a given seq, in order, out of the ring and then live (the recorder).
// Both hold the ring's lock only to copy a pointer and three times; the camera's push() takes it only to
// put a pointer in a slot. A reader that does not read (a Wi-Fi stall) blocks nobody: the ring moves on
// without it, and when it asks again for a seq that has left, it gets the oldest frame held, so the jump
// in seq is its hole.
#ifndef ROVER_FRAME_RING_HPP
#define ROVER_FRAME_RING_HPP

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace frame_ring {

// What a frame costs the heap beyond its JPEG bytes (the shared buffer's control block, the string, the
// allocator's headers), counted against max_bytes so the cap bounds the heap the ring holds.
constexpr std::size_t kFrameOverhead = 128;

struct Frame {
  std::shared_ptr<const std::string> jpeg;
  int64_t rx_ns = 0;        // when it arrived in rovercam (wall clock)
  int64_t capture_ns = -1;  // when it was captured (wall clock), -1 if not known
  int64_t sensor_ns = -1;   // when it was captured (boot clock), -1 if not believable
  uint64_t seq = 0;         // X-Frame-Seq: 1 for the first frame
};

// Where a reader that asked for ?from=<from>&stream=<stream> starts.
enum class FromStatus {
  kAsked,          // at `from`: in the ring, or the next frame
  kOlderThanRing,  // `from` has left the ring: at the oldest frame held; [from, first - 1] is a hole
  kOtherStream,    // `stream` is not this server's (rovercam restarted): at the oldest frame of this one
  kFuture,         // `from` is past the next frame: at the next frame (no frame has that seq yet)
};

inline const char* from_status_name(FromStatus s) {
  switch (s) {
    case FromStatus::kAsked: return "asked";
    case FromStatus::kOlderThanRing: return "older-than-ring";
    case FromStatus::kOtherStream: return "other-stream";
    case FromStatus::kFuture: return "future";
  }
  return "?";
}

struct Start {
  uint64_t first = 0;  // the first seq the reader is sent
  FromStatus status = FromStatus::kAsked;
};

// The first seq for a reader asking from `from` in `asked_stream` (has_stream false: it named none, and
// means this one), when this server's stream is `stream`, its oldest frame held is `oldest` and its next
// frame will be `next` (oldest == next while the ring is empty).
inline Start resolve_from(uint64_t stream, bool has_stream, uint64_t asked_stream, uint64_t from, uint64_t oldest,
                          uint64_t next) {
  if (has_stream && asked_stream != stream) return {oldest, FromStatus::kOtherStream};
  if (from < oldest) return {oldest, FromStatus::kOlderThanRing};
  if (from > next) return {next, FromStatus::kFuture};
  return {from, FromStatus::kAsked};
}

class Ring {
 public:
  // max_frames: at least 1 (the newest frame is always held, for the newest-only readers).
  Ring(std::size_t max_frames, std::size_t max_bytes)
      : slots_(max_frames < 1 ? 1 : max_frames), max_bytes_(max_bytes) {}

  Ring(const Ring&) = delete;
  Ring& operator=(const Ring&) = delete;

  // Adds the camera's next frame and returns its seq. Drops the oldest frames first until the new one
  // fits: by count, and by bytes. A frame bigger than max_bytes alone is still kept, alone (rovercam's
  // cap is set above its largest frame, so this does not happen there).
  uint64_t push(std::shared_ptr<const std::string> jpeg, int64_t rx_ns, int64_t capture_ns, int64_t sensor_ns) {
    const std::size_t cost = cost_of(jpeg);
    std::unique_lock<std::mutex> lock(mu_);
    while (count_ > 0 && (count_ == slots_.size() || bytes_ + cost > max_bytes_)) {
      Frame& old = slots_[head_];
      bytes_ -= cost_of(old.jpeg);
      old = Frame{};  // its bytes are freed here, or when the last reader sending it lets go
      head_ = (head_ + 1) % slots_.size();
      count_--;
      oldest_++;
    }
    Frame& f = slots_[(head_ + count_) % slots_.size()];
    f.jpeg = std::move(jpeg);
    f.rx_ns = rx_ns;
    f.capture_ns = capture_ns;
    f.sensor_ns = sensor_ns;
    f.seq = oldest_ + count_;
    count_++;
    bytes_ += cost;
    const uint64_t seq = f.seq;
    lock.unlock();
    cv_.notify_all();
    return seq;
  }

  // The newest frame, once there is one with a seq above `seen` (0: none seen yet). False if none comes
  // within `wait`.
  bool wait_newest(uint64_t seen, Frame& out, std::chrono::milliseconds wait) const {
    std::unique_lock<std::mutex> lock(mu_);
    if (!cv_.wait_for(lock, wait, [&] { return count_ > 0 && oldest_ + count_ - 1 > seen; })) return false;
    out = slots_[(head_ + count_ - 1) % slots_.size()];
    return true;
  }

  // The frame `want`, once it is taken (now, or within `wait`), or the oldest frame held if `want` has
  // left the ring: out.seq says which. False if the camera gives no frame with that seq within `wait`.
  bool wait_from(uint64_t want, Frame& out, std::chrono::milliseconds wait) const {
    std::unique_lock<std::mutex> lock(mu_);
    if (!cv_.wait_for(lock, wait, [&] { return count_ > 0 && oldest_ + count_ > want; })) return false;
    const uint64_t seq = want < oldest_ ? oldest_ : want;
    out = slots_[(head_ + static_cast<std::size_t>(seq - oldest_)) % slots_.size()];
    return true;
  }

  // The oldest seq held and the seq the next frame will have (equal while the ring is empty).
  void bounds(uint64_t& oldest, uint64_t& next) const {
    std::lock_guard<std::mutex> lock(mu_);
    oldest = oldest_;
    next = oldest_ + count_;
  }

  std::size_t frames() const {
    std::lock_guard<std::mutex> lock(mu_);
    return count_;
  }
  // The bytes counted against max_bytes: the JPEGs and kFrameOverhead a frame.
  std::size_t bytes() const {
    std::lock_guard<std::mutex> lock(mu_);
    return bytes_;
  }
  std::size_t max_frames() const { return slots_.size(); }
  std::size_t max_bytes() const { return max_bytes_; }

 private:
  static std::size_t cost_of(const std::shared_ptr<const std::string>& jpeg) {
    return (jpeg ? jpeg->size() : 0) + kFrameOverhead;
  }

  mutable std::mutex mu_;
  mutable std::condition_variable cv_;
  std::vector<Frame> slots_;  // allocated once; slots_[head_] is the oldest frame, seq oldest_
  const std::size_t max_bytes_;
  std::size_t head_ = 0;
  std::size_t count_ = 0;
  std::size_t bytes_ = 0;
  uint64_t oldest_ = 1;
};

}  // namespace frame_ring

#endif  // ROVER_FRAME_RING_HPP
