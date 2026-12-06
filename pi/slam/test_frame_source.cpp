// Host test of the frame source (pi/slam/frame_source.hpp) against a fake rovercam: a server thread on
// a local port that serves rovercam's multipart stream (rovercam.cpp, serve()) in awkward pieces, cuts
// the first connection in the middle of a frame, refuses the second with a 503, lets the third go
// silent, and serves the fourth to the end. The frames that come out must be byte for byte the ones
// sent, with their sensor times, in order, across the reconnects; and nothing on the client's thread
// allocates while a connection delivers frames.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "frame_source.hpp"

namespace {
thread_local std::size_t t_allocations = 0;
}  // namespace

void* operator new(std::size_t n) {
  ++t_allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void* operator new[](std::size_t n) {
  ++t_allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace {

using rover::slam::FrameSource;
using rover::slam::FrameSourceOptions;
using rover::slam::StreamUrl;

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    ++failures;
  }
}
void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }

// The frame k of the fake camera: a size that grows from tiny to bigger than the receive buffer, and
// bytes that depend on k.
std::string jpeg_of(int k) {
  static const std::size_t sizes[] = {120, 4000, 33000, 70000, 900, 65536, 65537, 20000, 1, 48000,
                                      300, 5000, 90000, 777, 12345};
  const std::size_t n = sizes[k % 15];
  std::string s(n, '\0');
  for (std::size_t i = 0; i < n; ++i) s[i] = static_cast<char>((i * 131 + static_cast<std::size_t>(k) * 17 + 5) & 0xff);
  return s;
}

std::int64_t sensor_time_of(int k) { return 5000000000LL + 66666667LL * k; }

std::string part_of(int k) {
  const std::string j = jpeg_of(k);
  std::string p = "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + std::to_string(j.size()) + "\r\n";
  p += "X-Timestamp: 1764400000." + std::to_string(100000 + k) + "\r\n";
  p += "X-Sensor-Boot-Ns: " + std::to_string(sensor_time_of(k)) + "\r\n\r\n";
  p += j;
  p += "\r\n";
  return p;
}

const char* kHead200 = "HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\nCache-Control: no-cache\r\n\r\n";

// The fake camera.
class Server {
 public:
  Server() {
    fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    int on = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
    sockaddr_in a;
    std::memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = 0;
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0 || ::listen(fd_, 4) != 0) {
      std::perror("fake server");
      std::exit(1);
    }
    socklen_t len = sizeof a;
    getsockname(fd_, reinterpret_cast<sockaddr*>(&a), &len);
    port_ = ntohs(a.sin_port);
    thread_ = std::thread([this] { loop(); });
  }
  ~Server() {
    quit_.store(true);
    ::shutdown(fd_, SHUT_RDWR);
    ::close(fd_);
    thread_.join();
  }
  int port() const { return port_; }
  int connections() const { return connections_.load(); }

 private:
  static bool send_all(int fd, const char* p, std::size_t n) {
    while (n > 0) {
      const ssize_t w = ::send(fd, p, n, MSG_NOSIGNAL);
      if (w <= 0) return false;
      p += w;
      n -= static_cast<std::size_t>(w);
    }
    return true;
  }

  // Sends s in pieces of 1 to max_piece bytes, with a short pause now and then so that they arrive
  // as separate reads.
  static bool send_pieces(int fd, const std::string& s, std::mt19937& rng, std::size_t max_piece) {
    std::size_t i = 0;
    while (i < s.size()) {
      std::size_t n = 1 + rng() % max_piece;
      if (i + n > s.size()) n = s.size() - i;
      if (!send_all(fd, s.data() + i, n)) return false;
      i += n;
      if (rng() % 8 == 0) usleep(100);
    }
    return true;
  }

  void loop() {
    std::mt19937 rng(7);
    for (;;) {
      const int c = ::accept(fd_, nullptr, nullptr);
      if (c < 0 || quit_.load()) {
        if (c >= 0) ::close(c);
        return;
      }
      int on = 1;
      setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &on, sizeof on);
      char req[512];
      const ssize_t r = ::recv(c, req, sizeof req - 1, 0);
      if (r > 0) {
        req[r] = '\0';
        if (std::strncmp(req, "GET /mast.mjpg HTTP/1.0\r\n", 25) != 0) {
          send_all(c, "HTTP/1.0 404 Not Found\r\n\r\n", 26);
          ::close(c);
          ++connections_;
          continue;
        }
        const int n = connections_.load();
        if (n == 0) {
          // Frames 0 to 3 whole, then half of frame 4, then the connection drops.
          send_pieces(c, kHead200, rng, 20);
          for (int k = 0; k < 4; ++k) send_pieces(c, part_of(k), rng, k % 2 ? 37 : 3000);
          const std::string p = part_of(4);
          send_pieces(c, p.substr(0, p.size() / 2), rng, 500);
        } else if (n == 1) {
          send_all(c, "HTTP/1.0 503 Service Unavailable\r\nContent-Length: 0\r\n\r\n", 54);
        } else if (n == 2) {
          // Frames 5 to 9, then silence with the connection open.
          send_pieces(c, kHead200, rng, 1000);
          for (int k = 5; k < 10; ++k) send_pieces(c, part_of(k), rng, 5000);
          wait_for_close(c);
        } else {
          // Frames 10 to 14, whole in single writes where they fit, then open until the client leaves.
          send_all(c, kHead200, std::strlen(kHead200));
          for (int k = 10; k < 15; ++k) {
            const std::string p = part_of(k);
            send_all(c, p.data(), p.size());
            usleep(2000);
          }
          wait_for_close(c);
        }
      }
      ::close(c);
      ++connections_;
    }
  }

  // Blocks until the client closes its end (or the server is told to quit).
  void wait_for_close(int c) {
    char b[64];
    while (!quit_.load()) {
      const ssize_t r = ::recv(c, b, sizeof b, 0);
      if (r <= 0) return;
    }
  }

  int fd_ = -1;
  int port_ = 0;
  std::atomic<bool> quit_{false};
  std::atomic<int> connections_{0};
  std::thread thread_;
};

struct Got {
  std::int64_t sensor_ns;
  std::int64_t arrival_ns;
  std::uint64_t index;
  std::size_t size;
  std::size_t offset;
  int connection;
  std::size_t allocations;
};

struct Collector {
  static constexpr int kMax = 64;
  static constexpr std::size_t kBytes = std::size_t{2} << 20;
  Got got[kMax];
  unsigned char* bytes = new unsigned char[kBytes];
  std::atomic<int> n{0};
  std::size_t used = 0;
  int connection = 0;
  std::uint8_t notes[64] = {};
  std::uint32_t note_values[64] = {};
  std::atomic<int> n_notes{0};
  ~Collector() { delete[] bytes; }
};

void frame_source_test() {
  Server server;
  StreamUrl url;
  std::string err;
  check(rover::slam::parse_stream_url("http://127.0.0.1:" + std::to_string(server.port()) + "/mast.mjpg", &url, &err),
        "the test URL parses");
  FrameSourceOptions opt;
  opt.stall_ns = 400000000;
  opt.backoff_min_ns = 10000000;
  opt.backoff_max_ns = 40000000;
  opt.poll_ns = 50000000;
  std::atomic<bool> stop{false};
  FrameSource src(url, stop, opt);
  Collector c;
  std::thread t([&] {
    src.run(
        [&](const rover::MjpegFrame& f, std::int64_t arrival) {
          const int i = c.n.load();
          if (i >= Collector::kMax || c.used + f.size > Collector::kBytes) return;
          std::memcpy(c.bytes + c.used, f.jpeg, f.size);
          c.got[i] = Got{f.sensor_boot_ns, arrival, f.index, f.size, c.used, c.connection, t_allocations};
          c.used += f.size;
          c.n.store(i + 1);
        },
        [&](FrameSource::Note code, std::uint32_t value, std::int64_t) {
          const int i = c.n_notes.load();
          if (i < 64) {
            c.notes[i] = code;
            c.note_values[i] = value;
            c.n_notes.store(i + 1);
          }
          if (code == FrameSource::kConnected) c.connection = static_cast<int>(value);
        });
  });
  const std::int64_t deadline = rover::slam::boot_ns() + 20000000000LL;
  while (c.n.load() < 14 && rover::slam::boot_ns() < deadline) usleep(2000);
  stop.store(true);
  t.join();

  // 0..3 from the first connection (4 was cut), 5..9 from the third, 10..14 from the fourth.
  const int expect[] = {0, 1, 2, 3, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14};
  check_eq(c.n.load(), 14, "frames delivered across a cut, a refusal, a stall");
  for (int i = 0; i < c.n.load() && i < 14; ++i) {
    const int k = expect[i];
    const Got& g = c.got[i];
    const std::string want = jpeg_of(k);
    check(g.size == want.size() && std::memcmp(c.bytes + g.offset, want.data(), want.size()) == 0, "a frame's bytes are exact", static_cast<long long>(g.size),
          static_cast<long long>(want.size()));
    check_eq(g.sensor_ns, sensor_time_of(k), "a frame's sensor time");
    check(g.arrival_ns > 0 && (i == 0 || g.arrival_ns >= c.got[i - 1].arrival_ns), "arrival times do not go back");
    check_eq(static_cast<long long>(g.index), i, "the frame index goes on across connections");
  }
  // Within one connection, no allocation between one frame and the next on the client's thread.
  for (int i = 1; i < c.n.load() && i < 14; ++i) {
    if (c.got[i].connection == c.got[i - 1].connection) check_eq(static_cast<long long>(c.got[i].allocations), static_cast<long long>(c.got[i - 1].allocations),
                                                                  "no allocation between frames of one connection");
  }
  const rover::slam::FrameSourceStats& s = src.stats();
  check_eq(static_cast<long long>(s.frames.load()), 14, "stats: frames");
  check_eq(static_cast<long long>(s.connects.load()), 3, "stats: connections that served frames");
  check_eq(static_cast<long long>(s.refused.load()), 1, "stats: refused");
  check(s.stalls.load() >= 1, "stats: the silent connection was dropped as a stall");
  check(s.disconnects.load() >= 2, "stats: connections that ended");
  check(s.parts_dropped.load() <= 2, "stats: no malformed parts beyond the cut one", static_cast<long long>(s.parts_dropped.load()), 0);
  check(server.connections() >= 3, "the server saw the reconnects");
  // The notes, in order: connected 1, disconnected 1, refused 2, connected 3, disconnected 3, connected 4, ...
  bool order = c.n_notes.load() >= 6;
  if (order) {
    order = c.notes[0] == FrameSource::kConnected && c.note_values[0] == 1 && c.notes[1] == FrameSource::kDisconnected &&
            c.note_values[1] == 1 && c.notes[2] == FrameSource::kRefused && c.note_values[2] == 2;
  }
  check(order, "the notes: connected, disconnected, refused, in order");
}

// A connection that never opens is retried with a backoff and stops promptly when asked.
void no_server_test() {
  StreamUrl url;
  std::string err;
  check(rover::slam::parse_stream_url("http://127.0.0.1:1/mast.mjpg", &url, &err), "URL");
  FrameSourceOptions opt;
  opt.backoff_min_ns = 5000000;
  opt.backoff_max_ns = 20000000;
  std::atomic<bool> stop{false};
  FrameSource src(url, stop, opt);
  std::thread t([&] {
    src.run([](const rover::MjpegFrame&, std::int64_t) {}, [](FrameSource::Note, std::uint32_t, std::int64_t) {});
  });
  usleep(300000);
  const std::int64_t t0 = rover::slam::boot_ns();
  stop.store(true);
  t.join();
  const std::int64_t took = rover::slam::boot_ns() - t0;
  check(src.stats().failed_connects.load() >= 3, "refused connections are retried", static_cast<long long>(src.stats().failed_connects.load()), 3);
  check(took < 500000000, "a stop request ends the retry loop promptly", took, 500000000);
  check_eq(static_cast<long long>(src.stats().frames.load()), 0, "no frames from nowhere");
}

void url_test() {
  StreamUrl u;
  std::string err;
  check(rover::slam::parse_stream_url("http://127.0.0.1:8080/mast.mjpg", &u, &err) && u.host == "127.0.0.1" && u.port == "8080" &&
            u.path == "/mast.mjpg",
        "URL with a port and a path");
  check(rover::slam::parse_stream_url("http://rover.local/x", &u, &err) && u.host == "rover.local" && u.port == "80" && u.path == "/x",
        "URL without a port");
  check(rover::slam::parse_stream_url("http://host", &u, &err) && u.path == "/", "URL without a path");
  check(rover::slam::parse_stream_url("http://[::1]:9/a", &u, &err) && u.host == "::1" && u.port == "9", "URL with an IPv6 address");
  check(!rover::slam::parse_stream_url("https://host/", &u, &err), "https is refused");
  check(!rover::slam::parse_stream_url("http://host:80x/", &u, &err), "a bad port is refused");
  check(!rover::slam::parse_stream_url("http:///x", &u, &err), "no host is refused");
  check(!rover::slam::parse_stream_url("http://host/a b", &u, &err), "a space in the path is refused");
}

}  // namespace

int main() {
  url_test();
  no_server_test();
  frame_source_test();
  if (failures != 0) {
    std::fprintf(stderr, "pi/slam/frame_source: %d failed\n", failures);
    return 1;
  }
  std::printf("pi/slam/frame_source: ok\n");
  return 0;
}
