// pi/slam/spsc_ring.hpp: a fixed-capacity queue between exactly one producer thread and one consumer
// thread, for roverslam's stages. The slots are allocated once, in the constructor; the producer
// fills a slot in place (claim, then publish) and the consumer reads it in place (front, then pop),
// so nothing is copied twice and nothing allocates. A producer never waits: when the queue is full
// claim() returns nullptr and counts a drop, and the caller drops the item.
//
// The only synchronisation is two atomic indices (acquire on the side that reads the other's index,
// release on the side that publishes), each on a cache line of its own. No lock, no syscall.
#ifndef ROVER_SLAM_SPSC_RING_HPP
#define ROVER_SLAM_SPSC_RING_HPP

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>

namespace rover {
namespace slam {

// Slot must be default-constructible. Slots are default-initialised (new Slot[n]): a Slot with a big
// plain array and no member initialisers is not touched until it is first filled, so the pages of a
// large ring are not resident until used.
// The padding the analyser reports is deliberate: each index has a cache line of its own (alignas), so
// the two threads do not share one.
template <class Slot>
class SpscRing {  // NOLINT(clang-analyzer-optin.performance.Padding)
 public:
  explicit SpscRing(std::size_t capacity)
      : cap_(capacity == 0 ? 1 : capacity), slots_(new Slot[cap_]) {}

  SpscRing(const SpscRing&) = delete;
  SpscRing& operator=(const SpscRing&) = delete;

  // ---- producer thread only ----

  // The slot to fill, or nullptr when the queue is full (a drop, counted). The slot is the producer's
  // until publish(); claiming again without publishing returns the same slot.
  Slot* claim() {
    const std::uint64_t t = tail_.load(std::memory_order_relaxed);
    const std::uint64_t h = head_.load(std::memory_order_acquire);
    const std::uint64_t used = t - h;
    if (used >= cap_) {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      return nullptr;
    }
    if (used + 1 > high_water_.load(std::memory_order_relaxed)) {
      high_water_.store(used + 1, std::memory_order_relaxed);
    }
    return &slots_[static_cast<std::size_t>(t % cap_)];
  }

  // Makes the claimed slot visible to the consumer.
  void publish() {
    tail_.store(tail_.load(std::memory_order_relaxed) + 1, std::memory_order_release);
    pushed_.fetch_add(1, std::memory_order_relaxed);
  }

  // Counts a drop the producer decided on itself (an item that does not fit a slot).
  void count_drop() { dropped_.fetch_add(1, std::memory_order_relaxed); }

  // ---- consumer thread only ----

  // The oldest published slot, or nullptr when empty. It stays the consumer's until pop().
  Slot* front() {
    const std::uint64_t h = head_.load(std::memory_order_relaxed);
    if (h == tail_.load(std::memory_order_acquire)) return nullptr;
    return &slots_[static_cast<std::size_t>(h % cap_)];
  }

  // The i-th published slot from the front (0 = front()), or nullptr when fewer than i + 1 are published. For a
  // consumer that takes items only once a group of them is complete.
  Slot* peek(std::size_t i) {
    const std::uint64_t h = head_.load(std::memory_order_relaxed);
    if (h + i >= tail_.load(std::memory_order_acquire)) return nullptr;
    return &slots_[static_cast<std::size_t>((h + i) % cap_)];
  }

  void pop() { head_.store(head_.load(std::memory_order_relaxed) + 1, std::memory_order_release); }

  // ---- any thread ----

  std::size_t capacity() const { return cap_; }
  // Items published, items dropped because the queue was full (or by count_drop), and the most items
  // the queue ever held at once.
  std::uint64_t pushed() const { return pushed_.load(std::memory_order_relaxed); }
  std::uint64_t dropped() const { return dropped_.load(std::memory_order_relaxed); }
  std::uint64_t high_water() const { return high_water_.load(std::memory_order_relaxed); }

  // Items waiting now (exact only from the consumer's or the producer's own thread).
  std::size_t size() const {
    return static_cast<std::size_t>(tail_.load(std::memory_order_acquire) -
                                    head_.load(std::memory_order_acquire));
  }

 private:
  const std::size_t cap_;
  std::unique_ptr<Slot[]> slots_;
  alignas(64) std::atomic<std::uint64_t> head_{0};  // next slot to read; written by the consumer
  alignas(64) std::atomic<std::uint64_t> tail_{0};  // next slot to fill; written by the producer
  alignas(64) std::atomic<std::uint64_t> pushed_{0};
  std::atomic<std::uint64_t> dropped_{0};
  std::atomic<std::uint64_t> high_water_{0};
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SPSC_RING_HPP
