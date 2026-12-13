// Host test of frame_ring.hpp, rovercam's ring of the last frames: where a ?from= reader starts, the ring
// wrapping by count and by bytes, the hand-over from the ring to live frames with no gap and no repeat
// while the camera keeps publishing, a slow reader (it blocks nobody, and jumps), and the newest-only
// reader. Synthetic frames: each "JPEG" is its seq as text, padded.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "frame_ring.hpp"

namespace {

using frame_ring::FromStatus;
using frame_ring::Ring;
using std::chrono::milliseconds;

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    failures++;
  }
}

void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }

// A frame of `size` bytes whose first bytes say its seq.
std::shared_ptr<const std::string> jpeg_for(uint64_t seq, size_t size = 32) {
  std::string s = std::to_string(seq) + ";";
  s.resize(size < s.size() ? s.size() : size, 'x');
  return std::make_shared<const std::string>(std::move(s));
}

uint64_t seq_in(const frame_ring::Frame& f) { return std::stoull(*f.jpeg); }

void resolve_tests() {
  using frame_ring::resolve_from;
  // This stream is 7; the ring holds 10..19, the next frame is 20.
  auto r = resolve_from(7, true, 7, 12, 10, 20);
  check(r.first == 12 && r.status == FromStatus::kAsked, "in the ring: from the frame asked");
  r = resolve_from(7, false, 0, 12, 10, 20);
  check(r.first == 12 && r.status == FromStatus::kAsked, "no stream named: this one");
  r = resolve_from(7, true, 7, 20, 10, 20);
  check(r.first == 20 && r.status == FromStatus::kAsked, "the next frame: asked (live from there)");
  r = resolve_from(7, true, 7, 3, 10, 20);
  check(r.first == 10 && r.status == FromStatus::kOlderThanRing, "older than the ring: from the oldest held");
  r = resolve_from(7, true, 7, 0, 10, 20);
  check(r.first == 10 && r.status == FromStatus::kOlderThanRing, "from 0: from the oldest held");
  r = resolve_from(7, true, 7, 500, 10, 20);
  check(r.first == 20 && r.status == FromStatus::kFuture, "in the future: from the next frame");
  r = resolve_from(7, true, 6, 12, 10, 20);
  check(r.first == 10 && r.status == FromStatus::kOtherStream, "another stream: from this one's oldest");
  r = resolve_from(7, true, 6, 500, 10, 20);
  check(r.first == 10 && r.status == FromStatus::kOtherStream, "another stream, a seq past this one's: its oldest");
  // An empty ring (the camera has given nothing yet): everything starts at the next frame.
  r = resolve_from(7, true, 7, 1, 1, 1);
  check(r.first == 1 && r.status == FromStatus::kAsked, "empty ring, from 1");
  r = resolve_from(7, true, 7, 9, 1, 1);
  check(r.first == 1 && r.status == FromStatus::kFuture, "empty ring, from 9");
  check(std::string(frame_ring::from_status_name(FromStatus::kOlderThanRing)) == "older-than-ring", "status names");
}

// The ring wraps by count: the oldest frames go first, seqs keep counting, every frame held is the one
// its seq says.
void wrap_tests() {
  Ring ring(5, size_t{1} << 20);
  uint64_t oldest = 0, next = 0;
  ring.bounds(oldest, next);
  check(oldest == 1 && next == 1, "empty: oldest 1, next 1");
  for (uint64_t s = 1; s <= 23; s++) check_eq(static_cast<long long>(ring.push(jpeg_for(s), 0, -1, -1)), static_cast<long long>(s), "push returns the seq");
  ring.bounds(oldest, next);
  check_eq(static_cast<long long>(oldest), 19, "wrapped: oldest");
  check_eq(static_cast<long long>(next), 24, "wrapped: next");
  check_eq(static_cast<long long>(ring.frames()), 5, "wrapped: five frames");
  frame_ring::Frame f;
  for (uint64_t s = 19; s <= 23; s++) {
    check(ring.wait_from(s, f, milliseconds(0)), "a held frame is there at once");
    check_eq(static_cast<long long>(f.seq), static_cast<long long>(s), "held frame's seq");
    check_eq(static_cast<long long>(seq_in(f)), static_cast<long long>(s), "held frame's bytes");
  }
  check(ring.wait_from(3, f, milliseconds(0)) && f.seq == 19, "a seq that left: the oldest held");
  check(!ring.wait_from(24, f, milliseconds(20)), "the next frame: not there until pushed");
  check(ring.wait_newest(0, f, milliseconds(0)) && f.seq == 23, "newest");
  check(!ring.wait_newest(23, f, milliseconds(20)), "nothing newer than the newest");
  // A one-frame ring still serves the newest frame.
  Ring one(0, size_t{1} << 20);
  check_eq(static_cast<long long>(one.max_frames()), 1, "at least one slot");
  one.push(jpeg_for(1), 0, -1, -1);
  one.push(jpeg_for(2), 0, -1, -1);
  check(one.wait_newest(1, f, milliseconds(0)) && seq_in(f) == 2, "one slot: the newest");
}

// The byte cap: the frames held never pass it, the oldest go first, and a frame that alone passes it is
// held alone.
void cap_tests() {
  const size_t frame = 1000, cap = 10 * (frame + frame_ring::kFrameOverhead) + 50;
  Ring ring(1000, cap);
  for (uint64_t s = 1; s <= 200; s++) {
    ring.push(jpeg_for(s, frame + (s % 3) * 100), 0, -1, -1);
    check(ring.bytes() <= cap, "bytes within the cap after every push", static_cast<long long>(ring.bytes()), static_cast<long long>(cap));
  }
  uint64_t oldest = 0, next = 0;
  ring.bounds(oldest, next);
  check(ring.frames() >= 8 && ring.frames() <= 10, "the cap, not the count, bounds it", static_cast<long long>(ring.frames()));
  check_eq(static_cast<long long>(next - oldest), static_cast<long long>(ring.frames()), "held frames are consecutive");
  frame_ring::Frame f;
  check(ring.wait_from(oldest, f, milliseconds(0)) && seq_in(f) == oldest, "the oldest held is the right one");
  // A frame over the cap: everything else goes, it is held alone.
  ring.push(jpeg_for(201, cap + 1), 0, -1, -1);
  check_eq(static_cast<long long>(ring.frames()), 1, "a frame over the cap is held alone");
  ring.push(jpeg_for(202, frame), 0, -1, -1);
  check_eq(static_cast<long long>(ring.frames()), 1, "and the next one replaces it");
  check(ring.bytes() <= cap, "back within the cap");
  // The cap at rovercam's size, with frames of the design's average (20 KB): 180 s at 15 fps fits under 96 MiB.
  Ring rover(size_t{180} * 15, size_t{96} << 20);
  for (uint64_t s = 1; s <= 3000; s++) rover.push(jpeg_for(s, 20000), 0, -1, -1);
  check_eq(static_cast<long long>(rover.frames()), 2700, "the rover's ring: 180 s of 20 KB frames by count");
  check(rover.bytes() < (size_t{60} << 20), "the rover's ring: about 54 MB", static_cast<long long>(rover.bytes()));
  // 31 KB frames (the largest seen) still fit by count; 40 KB ones meet the byte cap first.
  for (uint64_t s = 3001; s <= 6000; s++) rover.push(jpeg_for(s, 40000), 0, -1, -1);
  check(rover.bytes() <= (size_t{96} << 20), "the rover's ring: within 96 MiB");
  check(rover.frames() < 2700, "40 KB frames: the byte cap bounds it", static_cast<long long>(rover.frames()));
}

// Readers from several places in the ring take every frame in order, out of the ring and then live,
// while the camera keeps publishing: no gap, no repeat at the hand-over.
void handover_tests() {
  const uint64_t total = 4000;
  Ring ring(1500, size_t{64} << 20);
  std::atomic<uint64_t> published{0};
  for (uint64_t s = 1; s <= 1000; s++) published = ring.push(jpeg_for(s), static_cast<int64_t>(s), -1, -1);
  std::thread camera([&] {
    for (uint64_t s = 1001; s <= total; s++) {
      published = ring.push(jpeg_for(s), static_cast<int64_t>(s), -1, -1);
      if (s % 7 == 0) std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  });
  const uint64_t starts[] = {1, 400, 999, 1000, 1001, 1002};  // in the ring, the newest, the next, ahead
  std::vector<std::thread> readers;
  std::vector<int> bad(sizeof starts / sizeof starts[0], 0);
  std::vector<uint64_t> last(bad.size(), 0);
  for (size_t r = 0; r < bad.size(); r++) {
    readers.emplace_back([&, r] {
      frame_ring::Frame f;
      for (uint64_t want = starts[r]; want <= total; want = f.seq + 1) {
        if (!ring.wait_from(want, f, milliseconds(5000))) { bad[r]++; break; }
        if (f.seq != want || seq_in(f) != want || f.rx_ns != static_cast<int64_t>(want)) bad[r]++;
        last[r] = f.seq;
      }
    });
  }
  camera.join();
  for (auto& t : readers) t.join();
  for (size_t r = 0; r < bad.size(); r++) {
    check_eq(bad[r], 0, "a reader from the ring: every frame, in order, no gap, no repeat");
    check_eq(static_cast<long long>(last[r]), static_cast<long long>(total), "a reader from the ring reaches the last frame");
  }
}

// A slow reader: one that holds a frame and does not read blocks neither the camera nor other readers;
// the frame it holds stays whole after leaving the ring; when it asks again it jumps to the oldest frame
// held, and goes on in order from there.
void slow_reader_tests() {
  Ring ring(16, size_t{1} << 20);
  for (uint64_t s = 1; s <= 10; s++) ring.push(jpeg_for(s, 4000), 0, -1, -1);
  frame_ring::Frame held;
  check(ring.wait_from(2, held, milliseconds(0)) && held.seq == 2, "slow reader: takes frame 2");
  std::atomic<bool> camera_done{false};
  std::thread camera([&] {
    for (uint64_t s = 11; s <= 500; s++) ring.push(jpeg_for(s, 4000), 0, -1, -1);
    camera_done = true;
  });
  // Another reader reads newest-only meanwhile, unhindered.
  std::thread viewer([&] {
    frame_ring::Frame f;
    uint64_t had = 0;
    while (had < 500 && ring.wait_newest(had, f, milliseconds(5000))) {
      check(f.seq > had, "viewer: frames only go forward");
      had = f.seq;
    }
    check_eq(static_cast<long long>(had), 500, "viewer: reaches the newest");
  });
  camera.join();
  viewer.join();
  check(camera_done, "the camera published every frame while a reader held one");
  check_eq(static_cast<long long>(seq_in(held)), 2, "the held frame is whole after leaving the ring");
  frame_ring::Frame f;
  check(ring.wait_from(3, f, milliseconds(0)), "slow reader: asks for the next");
  check_eq(static_cast<long long>(f.seq), 485, "slow reader: jumps to the oldest held (its hole is 3..484)");
  check_eq(static_cast<long long>(seq_in(f)), 485, "slow reader: and it is that frame");
  for (uint64_t want = f.seq + 1; want <= 500; want++) {
    check(ring.wait_from(want, f, milliseconds(0)) && f.seq == want, "slow reader: in order after the jump");
  }
}

// The newest-only reader is unchanged: the newest frame each time, skipping what it was too slow for,
// never one twice, and the first one after it connected.
void newest_tests() {
  Ring ring(100, size_t{1} << 20);
  frame_ring::Frame f;
  check(!ring.wait_newest(0, f, milliseconds(10)), "no frame yet: none");
  ring.push(jpeg_for(1), 0, -1, -1);
  ring.push(jpeg_for(2), 0, -1, -1);
  ring.push(jpeg_for(3), 0, -1, -1);
  check(ring.wait_newest(0, f, milliseconds(0)) && f.seq == 3, "newest, skipping 1 and 2");
  check(!ring.wait_newest(3, f, milliseconds(10)), "not the same frame twice");
  std::thread camera([&] {
    std::this_thread::sleep_for(milliseconds(20));
    ring.push(jpeg_for(4), 11, 22, 33);
  });
  check(ring.wait_newest(3, f, milliseconds(5000)) && f.seq == 4, "waits for the next");
  check(f.rx_ns == 11 && f.capture_ns == 22 && f.sensor_ns == 33, "with its times");
  camera.join();
}

}  // namespace

int main() {
  resolve_tests();
  wrap_tests();
  cap_tests();
  handover_tests();
  slow_reader_tests();
  newest_tests();
  if (failures) {
    fprintf(stderr, "test_frame_ring: %d failure(s)\n", failures);
    return 1;
  }
  printf("test_frame_ring: ok\n");
  return 0;
}
