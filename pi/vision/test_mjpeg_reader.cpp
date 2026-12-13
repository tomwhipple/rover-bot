// Host test of the MJPEG reader (pi/vision/mjpeg_reader.hpp): rovercam's stream (rovercam.cpp, serve())
// rebuilt in memory and read back in every piece size, with the time headers checked exactly and the
// malformed parts dropped.
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <new>
#include <random>
#include <string>

#include "mjpeg_reader.hpp"

namespace {

std::size_t g_allocations = 0;
}  // namespace

// Counting replacements for the global allocation functions: the reader must not allocate per frame.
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

// The socket's receive buffer: every chunk is copied into this one buffer, which is overwritten with
// 0xEE after each feed() call. The frames are bigger than it, so a body always spans several calls.
const std::size_t kSocketBuffer = 4096;

// A frame big enough that its body cannot fit in one socket chunk.
const std::size_t kBigFrame = 20000;

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    failures++;
  }
}

void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }

// rovercam's response head (rovercam.cpp: serve()).
std::string head() {
  return "HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n"
         "Cache-Control: no-cache\r\n\r\n";
}

// One part, byte for byte: --frame, the headers, a blank line, the JPEG, the trailing CRLF.
void part(std::string& out, const std::string& jpeg, const std::string& headers) {
  out += "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ";
  out += std::to_string(jpeg.size());
  out += "\r\n";
  out += headers;
  out += "\r\n";
  out += jpeg;
  out += "\r\n";
}

// The headers between Content-Length and the blank line, then the JPEG.
void raw_part(std::string& out, const std::string& headers, const std::string& jpeg) {
  out += "--frame\r\n";
  out += headers;
  out += "\r\n";
  out += jpeg;
  out += "\r\n";
}

std::string jpeg_of(int which) {
  std::string j;
  for (int k = 0; k < 32; ++k)
    j += static_cast<char>(static_cast<unsigned char>(which * 37 + k * 11 + 1));
  return j;
}

// What the reader handed back, in delivery order. Each frame's bytes are copied out in the callback
// into a buffer of this capture's own, so a frame's jpeg may point into memory that is gone by the
// time the test compares. The buffer is allocated here, in the constructor, not while feeding.
struct Capture {
  rover::MjpegFrame frames[16];
  static constexpr std::size_t kFrameBytes = 65536;
  unsigned char* bytes = new unsigned char[16 * kFrameBytes];
  int n = 0;
  bool ok = true;

  ~Capture() { delete[] bytes; }

  void operator()(const rover::MjpegFrame& f) {
    if (n < 16) {
      frames[n] = f;
      if (f.size <= kFrameBytes) std::memcpy(bytes + n * kFrameBytes, f.jpeg, f.size);
    }
    ++n;
  }
};

void feed_all(rover::MjpegReader& r, const std::string& s, Capture& cap) {
  cap.ok = r.feed(reinterpret_cast<const unsigned char*>(s.data()), s.size(), cap) && cap.ok;
}

void feed_one_byte(rover::MjpegReader& r, const std::string& s, Capture& cap) {
  for (std::size_t i = 0; i < s.size(); ++i)
    cap.ok = r.feed(reinterpret_cast<const unsigned char*>(s.data()) + i, 1, cap) && cap.ok;
}

void feed_chunks(rover::MjpegReader& r, const std::string& s, Capture& cap, std::uint64_t seed) {
  std::mt19937 rng(seed);
  std::size_t i = 0;
  while (i < s.size()) {
    std::size_t n = 1 + rng() % 37;
    if (i + n > s.size()) n = s.size() - i;
    cap.ok = r.feed(reinterpret_cast<const unsigned char*>(s.data()) + i, n, cap) && cap.ok;
    i += n;
  }
}

// Feeds the stream the way a socket does: every chunk is copied into one small scratch buffer, feed()
// is called on it, and the scratch is then overwritten with 0xEE. Chunk sizes are pseudo-random from a
// fixed seed; chunk_max == 1 feeds one byte at a time.
void feed_socket(rover::MjpegReader& r, const std::string& s, Capture& cap, std::uint64_t seed,
                 std::size_t chunk_max) {
  unsigned char scratch[kSocketBuffer];
  std::mt19937 rng(seed);
  std::size_t i = 0;
  while (i < s.size()) {
    std::size_t n = 1 + rng() % chunk_max;
    if (n > sizeof(scratch)) n = sizeof(scratch);
    if (i + n > s.size()) n = s.size() - i;
    std::memcpy(scratch, s.data() + i, n);
    cap.ok = r.feed(scratch, n, cap) && cap.ok;
    std::memset(scratch, 0xEE, sizeof(scratch));
    i += n;
  }
}

void check_same(const Capture& a, const Capture& b, const char* what) {
  check_eq(a.n, b.n, what);
  for (int k = 0; k < a.n && k < 16; ++k) {
    const rover::MjpegFrame& x = a.frames[k];
    const rover::MjpegFrame& y = b.frames[k];
    check_eq(static_cast<long long>(x.size), static_cast<long long>(y.size), what);
    check_eq(x.arrival_ns, y.arrival_ns, what);
    check_eq(x.capture_wall_ns, y.capture_wall_ns, what);
    check_eq(x.sensor_boot_ns, y.sensor_boot_ns, what);
    check_eq(static_cast<long long>(x.index), static_cast<long long>(y.index), what);
    check(x.size <= Capture::kFrameBytes &&
          std::memcmp(a.bytes + k * Capture::kFrameBytes, b.bytes + k * Capture::kFrameBytes, x.size) ==
              0,
          what);
  }
}

// Three frames with different header sets: the bytes, the sizes, the times and the indexes.
void three_frames_test() {
  const std::string j0 = jpeg_of(0), j1 = jpeg_of(1), j2 = jpeg_of(2);
  std::string s = head();
  part(s, j0, "X-Timestamp: 1764400000.000123\r\nX-Timestamp-Ns: 1764400000123456789\r\n"
              "X-Sensor-Boot-Ns: 123456789\r\nX-Frame-Seq: 4711\r\nX-Stream-Id: 1765600000123456\r\n");
  part(s, j1, "X-Timestamp: 1764400001.500000\r\n");
  part(s, j2, "X-Timestamp: 1764400002.250000\r\nX-Timestamp-Ns: 1764400002250000000\r\n");

  rover::MjpegReader r;
  Capture cap;
  feed_all(r, s, cap);
  check(cap.ok, "three frames: feed returns true");
  check_eq(cap.n, 3, "three frames delivered");
  check_eq(r.dropped(), 0, "three frames: nothing dropped");
  if (cap.n >= 1) {
    check(std::memcmp(cap.frames[0].jpeg, j0.data(), j0.size()) == 0, "frame 0's bytes");
    check_eq(static_cast<long long>(cap.frames[0].size), static_cast<long long>(j0.size()), "frame 0's size");
    check_eq(cap.frames[0].arrival_ns, 1764400000000123000LL, "frame 0's arrival");
    check_eq(cap.frames[0].capture_wall_ns, 1764400000123456789LL, "frame 0's capture");
    check_eq(cap.frames[0].sensor_boot_ns, 123456789LL, "frame 0's sensor");
    check_eq(cap.frames[0].index, 0, "frame 0's index");
    check_eq(static_cast<long long>(cap.frames[0].seq), 4711, "frame 0's X-Frame-Seq");
    check_eq(static_cast<long long>(cap.frames[0].stream_id), 1765600000123456LL, "frame 0's X-Stream-Id");
  }
  if (cap.n >= 2) {
    check(std::memcmp(cap.frames[1].jpeg, j1.data(), j1.size()) == 0, "frame 1's bytes");
    check_eq(cap.frames[1].arrival_ns, 1764400001500000000LL, "frame 1's arrival");
    check_eq(cap.frames[1].capture_wall_ns, -1, "frame 1: no capture header");
    check_eq(cap.frames[1].sensor_boot_ns, -1, "frame 1: no sensor header");
    check_eq(cap.frames[1].index, 1, "frame 1's index");
    check_eq(static_cast<long long>(cap.frames[1].seq), 0, "frame 1: no X-Frame-Seq, 0");
    check_eq(static_cast<long long>(cap.frames[1].stream_id), 0, "frame 1: no X-Stream-Id, 0");
  }
  if (cap.n >= 3) {
    check(std::memcmp(cap.frames[2].jpeg, j2.data(), j2.size()) == 0, "frame 2's bytes");
    check_eq(cap.frames[2].arrival_ns, 1764400002250000000LL, "frame 2's arrival");
    check_eq(cap.frames[2].capture_wall_ns, 1764400002250000000LL, "frame 2's capture");
    check_eq(cap.frames[2].sensor_boot_ns, -1, "frame 2: no sensor header");
    check_eq(cap.frames[2].index, 2, "frame 2's index");
  }
}

// The same stream, fed whole, one byte at a time, and in pseudo-random chunks: the same frames.
void piece_test() {
  const std::string j0 = jpeg_of(0), j1 = jpeg_of(1), j2 = jpeg_of(2);
  std::string s = head();
  part(s, j0, "X-Timestamp: 1764400000.000123\r\nX-Timestamp-Ns: 1764400000123456789\r\n");
  part(s, j1, "X-Timestamp: 1764400001.500000\r\n");
  part(s, j2, "X-Timestamp: 1764400002.250000\r\nX-Sensor-Boot-Ns: 99\r\n");

  rover::MjpegReader whole, one, chunks;
  Capture a, b, c;
  feed_all(whole, s, a);
  feed_one_byte(one, s, b);
  feed_chunks(chunks, s, c, 12345);
  check_same(a, b, "one byte at a time");
  check_same(a, c, "pseudo-random chunks");
}

// Frames bigger than the socket's buffer, fed the way a socket delivers them: every chunk is copied
// into one small buffer that is overwritten before the next call, so a body always spans calls and a
// frame must come back from the reader's own buffer. The frames must still match the stream fed whole.
void socket_test() {
  std::mt19937 rng(99);
  std::string s = head();
  for (int k = 0; k < 3; ++k) {
    std::string j(kBigFrame, 0);
    for (std::size_t b = 0; b < kBigFrame; ++b) j[b] = static_cast<char>(rng() & 0xFF);
    part(s, j, "X-Timestamp: 1764400000.000123\r\n");
  }

  rover::MjpegReader whole, random_chunks, one_byte;
  Capture a, b, c;
  feed_all(whole, s, a);
  feed_socket(random_chunks, s, b, 4242, kSocketBuffer);
  feed_socket(one_byte, s, c, 4242, 1);
  check_same(a, b, "socket chunks: random sizes");
  check_same(a, c, "socket chunks: one byte at a time");
}

// X-Timestamp onto integer ns, exactly, with no floating point.
void timestamp_test() {
  std::string s = head();
  part(s, jpeg_of(0), "X-Timestamp: 1764400000.000123\r\n");
  rover::MjpegReader r;
  Capture cap;
  feed_all(r, s, cap);
  check_eq(cap.n, 1, "timestamp: one frame");
  if (cap.n >= 1) check_eq(cap.frames[0].arrival_ns, 1764400000000123000LL, "X-Timestamp to ns");
}

// Header names in other cases, and an unknown header in between: all parsed, nothing dropped.
void header_case_test() {
  const std::string j = jpeg_of(0);
  std::string s = head();
  raw_part(s, "Content-Type: image/jpeg\r\ncontent-length: 32\r\nx-timestamp: 1764400000.000123\r\n"
              "X-Timestamp-Ns: 42\r\nX-SENSOR-BOOT-NS: 7\r\nX-Unknown-Thing: whatever\r\n",
           j);
  rover::MjpegReader r;
  Capture cap;
  feed_all(r, s, cap);
  check(cap.ok, "header cases: feed returns true");
  check_eq(cap.n, 1, "header cases: one frame");
  check_eq(r.dropped(), 0, "header cases: nothing dropped");
  if (cap.n >= 1) {
    check_eq(static_cast<long long>(cap.frames[0].size), static_cast<long long>(j.size()), "lower-case length");
    check_eq(cap.frames[0].arrival_ns, 1764400000000123000LL, "lower-case x-timestamp");
    check_eq(cap.frames[0].capture_wall_ns, 42, "mixed-case x-timestamp-ns");
    check_eq(cap.frames[0].sensor_boot_ns, 7, "upper-case x-sensor-boot-ns");
  }
}

// A part with no Content-Length, one over the cap, and garbage between parts: each dropped and counted,
// and the good frames around them still delivered.
void drop_test() {
  const std::string j0 = jpeg_of(0), j1 = jpeg_of(1), j2 = jpeg_of(2);
  std::string s = head();
  part(s, j0, "X-Timestamp: 1764400000.000123\r\n");
  s += "--frame\r\nContent-Type: image/jpeg\r\n\r\nno length here\r\n";  // no Content-Length
  s += "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: 2097152\r\n\r\n";  // over the 1 MiB cap
  part(s, j1, "X-Timestamp: 1764400001.000000\r\n");
  s += "GARBAGE";  // bytes between parts that are not a boundary
  part(s, j2, "X-Timestamp: 1764400002.000000\r\n");

  rover::MjpegReader r;
  Capture cap;
  feed_all(r, s, cap);
  check_eq(cap.n, 3, "drops: the good frames are still delivered");
  check_eq(r.dropped(), 3, "drops: three parts dropped");
  if (cap.n >= 1) {
    check(std::memcmp(cap.frames[0].jpeg, j0.data(), j0.size()) == 0, "drops: frame 0 intact");
    check_eq(cap.frames[0].index, 0, "drops: frame 0's index");
  }
  if (cap.n >= 2) {
    check(std::memcmp(cap.frames[1].jpeg, j1.data(), j1.size()) == 0, "drops: frame 1 intact");
    check_eq(cap.frames[1].index, 1, "drops: frame 1's index");
  }
  if (cap.n >= 3) {
    check(std::memcmp(cap.frames[2].jpeg, j2.data(), j2.size()) == 0, "drops: frame 2 intact");
    check_eq(cap.frames[2].index, 2, "drops: frame 2's index");
  }
}

// feed() reports a drop in the call that hit it, and keeps working after.
void drop_return_test() {
  const std::string j0 = jpeg_of(0), j2 = jpeg_of(2);
  std::string good0 = head();
  part(good0, j0, "X-Timestamp: 1764400000.000000\r\n");
  const std::string bad = "--frame\r\nContent-Type: image/jpeg\r\n\r\nno length\r\n";
  std::string good2;
  part(good2, j2, "X-Timestamp: 1764400002.000000\r\n");

  rover::MjpegReader r;
  Capture cap;
  check(r.feed(reinterpret_cast<const unsigned char*>(good0.data()), good0.size(), cap),
        "drop return: a clean call is true");
  check(!r.feed(reinterpret_cast<const unsigned char*>(bad.data()), bad.size(), cap),
        "drop return: the dropping call is false");
  check(r.feed(reinterpret_cast<const unsigned char*>(good2.data()), good2.size(), cap),
        "drop return: it keeps working");
  check_eq(cap.n, 2, "drop return: the frames around the drop");
  check_eq(r.dropped(), 1, "drop return: one drop");
}

// JPEG bytes that contain --frame\r\n: the length decides, so the whole part comes out intact.
void embedded_boundary_test() {
  const std::string body = "AB--frame\r\nCD";
  std::string s = head();
  part(s, body, "X-Timestamp: 1764400000.000123\r\n");
  part(s, jpeg_of(1), "X-Timestamp: 1764400001.000000\r\n");

  rover::MjpegReader r;
  Capture cap;
  feed_all(r, s, cap);
  check_eq(cap.n, 2, "embedded boundary: two frames");
  check_eq(r.dropped(), 0, "embedded boundary: nothing dropped");
  if (cap.n >= 1) {
    check_eq(static_cast<long long>(cap.frames[0].size), static_cast<long long>(body.size()),
             "embedded boundary: the size is the length");
    check(std::memcmp(cap.frames[0].jpeg, body.data(), body.size()) == 0, "embedded boundary: the bytes");
  }
}

// No allocation while feeding: the count is taken after construction (the reader's buffer is allocated
// there, before the count starts) and must not move over 100 frames, fed whole and one byte at a time
// so that every body spans several calls.
void allocation_test() {
  std::string s = head();
  for (int k = 0; k < 100; ++k) part(s, jpeg_of(k % 4), "X-Timestamp: 1764400000.000123\r\n");

  rover::MjpegReader whole, spanning;
  Capture a, b;
  const std::size_t before = g_allocations;
  feed_all(whole, s, a);
  check_eq(a.n, 100, "allocations: all frames delivered");
  check_eq(g_allocations, before, "no allocation while feeding whole");
  feed_one_byte(spanning, s, b);
  check_eq(b.n, 100, "allocations: all frames delivered, spanning calls");
  check_eq(g_allocations, before, "no allocation while feeding in spanning chunks");
}

// reset(): a new connection starts at an HTTP head again, whatever state the old one was cut in (here
// in the middle of a body), with the frame index and the drop count carried on and no allocation.
void reset_test() {
  std::string s = head();
  for (int k = 0; k < 3; ++k) part(s, jpeg_of(k), "X-Sensor-Boot-Ns: " + std::to_string(1000 + k) + "\r\n");
  rover::MjpegReader r;
  Capture a, b;
  const std::string cut = s.substr(0, s.size() - 20);  // the third frame is cut short
  const std::size_t before = g_allocations;
  feed_all(r, cut, a);
  check_eq(a.n, 2, "reset: two whole frames before the cut");
  r.reset();
  feed_all(r, s, b);
  check_eq(g_allocations, before, "reset allocates nothing");
  check_eq(b.n, 3, "reset: the new connection's frames are read");
  check_eq(static_cast<long long>(b.frames[0].index), 2, "reset: the index goes on");
  check_eq(b.frames[2].sensor_boot_ns, 1002, "reset: the sensor time of the last frame");
  check(std::memcmp(b.bytes, jpeg_of(0).data(), 32) == 0, "reset: the first frame's bytes");
}

}  // namespace

int main() {
  reset_test();
  three_frames_test();
  piece_test();
  socket_test();
  timestamp_test();
  header_case_test();
  drop_test();
  drop_return_test();
  embedded_boundary_test();
  allocation_test();
  if (failures) {
    fprintf(stderr, "pi/vision/mjpeg_reader: %d failed\n", failures);
    return 1;
  }
  printf("pi/vision/mjpeg_reader: ok\n");
  return 0;
}