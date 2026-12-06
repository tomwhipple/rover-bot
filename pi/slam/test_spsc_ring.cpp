// Host test of roverslam's queue (pi/slam/spsc_ring.hpp): capacity, order, drop counting, wrap-around,
// no allocation after construction, and a producer and a consumer on two threads (the checks are on the
// data, which a missing release/acquire would tear).
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <thread>

#include "spsc_ring.hpp"

namespace {
std::size_t g_allocations = 0;
}  // namespace

void* operator new(std::size_t n) {
  ++g_allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void* operator new[](std::size_t n) {
  ++g_allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace {

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    ++failures;
  }
}
void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }

// A slot with a payload that depends on its number, so a torn or stale read shows.
struct Slot {
  std::uint64_t n;
  std::uint64_t pad[7];
};

void fill(Slot* s, std::uint64_t n) {
  s->n = n;
  for (int k = 0; k < 7; ++k) s->pad[k] = n * 31 + static_cast<std::uint64_t>(k);
}

bool whole(const Slot* s) {
  for (int k = 0; k < 7; ++k)
    if (s->pad[k] != s->n * 31 + static_cast<std::uint64_t>(k)) return false;
  return true;
}

void capacity_test() {
  rover::slam::SpscRing<Slot> q(4);
  check_eq(static_cast<long long>(q.capacity()), 4, "capacity");
  check(q.front() == nullptr, "empty at first");
  for (std::uint64_t i = 0; i < 4; ++i) {
    Slot* s = q.claim();
    check(s != nullptr, "claims up to the capacity");
    if (s == nullptr) return;
    fill(s, i);
    q.publish();
  }
  check(q.claim() == nullptr, "a full queue refuses");
  check(q.claim() == nullptr, "and refuses again");
  check_eq(static_cast<long long>(q.dropped()), 2, "two drops counted");
  check_eq(static_cast<long long>(q.pushed()), 4, "four pushed");
  check_eq(static_cast<long long>(q.high_water()), 4, "high water is the capacity");
  check_eq(static_cast<long long>(q.size()), 4, "size");
  for (std::uint64_t i = 0; i < 4; ++i) {
    Slot* s = q.front();
    check(s != nullptr && s->n == i && whole(s), "first in, first out");
    q.pop();
  }
  check(q.front() == nullptr, "empty again");
  // After popping, claiming works again, and a claim that is not published is the same slot next time.
  Slot* a = q.claim();
  Slot* b = q.claim();
  check(a != nullptr && a == b, "an unpublished claim is claimed again");
  q.count_drop();
  check_eq(static_cast<long long>(q.dropped()), 3, "count_drop adds one");
}

void wrap_test() {
  rover::slam::SpscRing<Slot> q(3);
  std::uint64_t next_in = 0, next_out = 0;
  for (int round = 0; round < 1000; ++round) {
    const int burst = 1 + round % 3;
    for (int k = 0; k < burst; ++k) {
      Slot* s = q.claim();
      if (s == nullptr) break;
      fill(s, next_in++);
      q.publish();
    }
    while (Slot* s = q.front()) {
      check(s->n == next_out && whole(s), "wrap-around keeps the order");
      ++next_out;
      q.pop();
    }
  }
  check_eq(static_cast<long long>(next_out), static_cast<long long>(next_in), "everything pushed came out");
}

void allocation_test() {
  rover::slam::SpscRing<Slot> q(8);
  const std::size_t before = g_allocations;
  for (std::uint64_t i = 0; i < 100000; ++i) {
    if (Slot* s = q.claim()) {
      fill(s, i);
      q.publish();
    }
    if (q.front() != nullptr && i % 2 == 0) q.pop();
  }
  check_eq(static_cast<long long>(g_allocations), static_cast<long long>(before), "no allocation while queueing");
}

// A producer that never waits and a consumer that is slower: nothing is lost without being counted,
// nothing arrives twice or out of order, and every slot is whole.
void two_threads_test() {
  rover::slam::SpscRing<Slot> q(16);
  const std::uint64_t kTotal = 300000;
  std::atomic<bool> done{false};
  std::uint64_t got = 0, last = 0;
  bool first = true, ordered = true, intact = true;
  std::thread consumer([&] {
    for (;;) {
      const bool finished = done.load(std::memory_order_acquire);
      bool any = false;
      while (Slot* s = q.front()) {
        any = true;
        if (!whole(s)) intact = false;
        if (!first && s->n <= last) ordered = false;
        first = false;
        last = s->n;
        ++got;
        q.pop();
        if (got % 64 == 0) std::this_thread::yield();  // slower than the producer
      }
      if (finished && !any) break;
    }
  });
  std::uint64_t pushed = 0;
  for (std::uint64_t i = 0; i < kTotal; ++i) {
    if (Slot* s = q.claim()) {
      fill(s, i);
      q.publish();
      ++pushed;
    }
  }
  done.store(true, std::memory_order_release);
  consumer.join();
  check(intact, "every slot read whole");
  check(ordered, "every slot read in order, none twice");
  check_eq(static_cast<long long>(got), static_cast<long long>(pushed), "the consumer got everything the producer published");
  check_eq(static_cast<long long>(pushed) + static_cast<long long>(q.dropped()), static_cast<long long>(kTotal),
           "published plus dropped is everything offered");
  check_eq(static_cast<long long>(q.pushed()), static_cast<long long>(pushed), "pushed() agrees");
  check(q.high_water() <= 16 && q.high_water() >= 1, "high water within the capacity");
  std::printf("  two threads: %llu of %llu delivered, %llu dropped, high water %llu\n", static_cast<unsigned long long>(got),
              static_cast<unsigned long long>(kTotal), static_cast<unsigned long long>(q.dropped()),
              static_cast<unsigned long long>(q.high_water()));
}

}  // namespace

int main() {
  capacity_test();
  wrap_test();
  allocation_test();
  two_threads_test();
  if (failures != 0) {
    std::fprintf(stderr, "pi/slam/spsc_ring: %d failed\n", failures);
    return 1;
  }
  std::printf("pi/slam/spsc_ring: ok\n");
  return 0;
}
