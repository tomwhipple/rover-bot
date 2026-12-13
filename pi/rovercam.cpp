// rovercam: the rover's live camera, as MJPEG over HTTP for the robo-control console.
//
//   GET /snap.jpg     the next frame, one JPEG
//   GET <any other>   multipart/x-mixed-replace stream, one part per frame: the newest frame each time, a
//                     reader slower than the camera skipping frames (the console)
//   GET <any other>?from=<seq>&stream=<id>
//                     every frame from <seq> on, in order: out of the ring of the last stream_ring_s
//                     (180 s) of frames, then live (the lab's recorder catching up after a gap). The
//                     response's head says where it starts and why:
//                       X-Stream-Id    this server's stream
//                       X-Ring-Oldest  the oldest frame held when it began
//                       X-First-Seq    the first frame it sends
//                       X-From-Status  asked: from <seq>, in the ring or the next frame;
//                                      older-than-ring: <seq> has left the ring, so from the oldest frame
//                                        held ([seq, X-First-Seq - 1] is a hole);
//                                      other-stream: <id> is not this stream (rovercam restarted), so from
//                                        the oldest frame of this one;
//                                      future: <seq> is past the next frame, so from the next frame.
//                     A reader more than the ring behind jumps to the oldest frame held: the jump in
//                     X-Frame-Seq is its hole. stream= may be left out (this stream). A from or stream
//                     that is not a decimal number is 400.
//
// Each frame (a snap's response, a stream's part) carries
//   X-Frame-Seq: its number, from 1 for rovercam's first frame (a camera restart keeps counting),
//   X-Stream-Id: rovercam's start in microseconds (UTC), the same on every frame until it restarts,
//   X-Timestamp: the time the frame arrived here, in seconds (UTC), and
//   X-Timestamp-Ns: the time it was captured (the start of its exposure), in ns (UTC), when known:
//     the sensor's timestamp mapped onto the wall clock, the clock roverd stamps telemetry with. A
//     frame whose capture time is not known has no X-Timestamp-Ns, never a guess.
//   X-Sensor-Boot-Ns: the sensor's timestamp itself, in ns on the boot clock (CLOCK_BOOTTIME), when
//     believable on that clock alone (not after the frame's arrival, not over kMaxAgeNs before it,
//     and later than the previous frame's): the stamp the on-board fusion uses, which needs no wall
//     clock, so it is sent even when X-Timestamp-Ns is not. A frame with no metadata record, or
//     stream_capture_times = 0, has neither.
//
// It runs the stock rpicam-vid and splits its MJPEG output into frames, so it holds the camera for
// as long as it runs. The capture times come from rpicam-vid's per-frame metadata (--metadata, on a
// pipe), paired with the frames by count (capture_stamps.hpp); an rpicam-vid without --metadata, or
// stream_capture_times = 0, gives frames without them. The ring (frame_ring.hpp) is allocated when
// rovercam starts and holds at most stream_ring_mib (96 MiB); no reader ever blocks the camera or another
// reader. Settings: rover_conf.hpp.
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/timex.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <memory>
#include <string>
#include <thread>

#include "capture_stamps.hpp"
#include "frame_ring.hpp"
#include "rover_conf.hpp"

namespace {

// The ring of the last frames (frame_ring.hpp), made in main() once the settings are read, and the stream's
// id: rovercam's start in microseconds (UTC), so a restarted rovercam is a new stream.
frame_ring::Ring* ring = nullptr;
uint64_t stream_id = 0;

int64_t clock_ns(clockid_t id) {
  timespec ts{};
  clock_gettime(id, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1'000'000'000 + ts.tv_nsec;
}

// The clock libcamera's SensorTimestamp counts on. macOS (where the tests also run) has no
// CLOCK_BOOTTIME; its stand-in camera counts on CLOCK_MONOTONIC there.
#ifdef CLOCK_BOOTTIME
constexpr clockid_t kSensorClock = CLOCK_BOOTTIME;
#else
constexpr clockid_t kSensorClock = CLOCK_MONOTONIC;
#endif

// Both clocks at one instant: the wall clock read between two reads of the sensor's clock.
capture_stamps::ClockPair clocks_now() {
  const int64_t b0 = clock_ns(kSensorClock);
  const int64_t wall = clock_ns(CLOCK_REALTIME);
  const int64_t b1 = clock_ns(kSensorClock);
  return {b0 + (b1 - b0) / 2, wall};
}

// The clocks rovercam reads, and the wall clock's state: the sensor's clock and CLOCK_REALTIME for the
// mapping, adjtimex() for whether the wall clock is synchronised (TIME_ERROR, or the status carrying
// STA_UNSYNC). ROVERCAM_CLOCK_SYNCED overrides the check for the host test, whose machine's clock
// state is not its business: 0 = not synchronised, anything else = synchronised.
class RealClock : public capture_stamps::Clock {
 public:
  capture_stamps::ClockPair read_pair() const override { return clocks_now(); }
  bool synchronised() const override {
    if (const char* v = getenv("ROVERCAM_CLOCK_SYNCED")) return strcmp(v, "0") != 0;
    struct timex buf{};
    return adjtimex(&buf) != TIME_ERROR && (buf.status & STA_UNSYNC) == 0;
  }
};

const RealClock clock;
capture_stamps::Mapper mapper(clock);
capture_stamps::SensorTime sensor_times;

// The frame goes into the ring in a buffer of its own size: one copy a frame, shared by every reader;
// the camera thread's buffer keeps its capacity for the next frame.
void publish(const std::string& frame, int64_t rx_ns, int64_t capture_ns, int64_t sensor_ns) {
  ring->push(std::make_shared<const std::string>(frame), rx_ns, capture_ns, sensor_ns);
}

// The metadata pipe of one rpicam-vid run: what it has written so far, paired with the frames.
struct Metadata {
  int fd = -1;  // read end, non-blocking; -1 once it ended (or with no metadata at all)
  capture_stamps::Pairer pairer;

  // Reads what is there, waiting up to `wait_ms` for the next frame's record.
  void read_for_next_frame(int wait_ms) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(wait_ms);
    char buf[4096];
    while (fd >= 0) {
      ssize_t n;
      while ((n = read(fd, buf, sizeof buf)) > 0) pairer.feed(buf, static_cast<size_t>(n));
      if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
        close(fd);  // rpicam-vid closed it: no more records this run
        fd = -1;
        break;
      }
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
          deadline - std::chrono::steady_clock::now()).count();
      if (pairer.ready() || left <= 0) break;
      pollfd pfd{fd, POLLIN, 0};
      poll(&pfd, 1, static_cast<int>(left));
    }
  }
};

// The camera's command line; with a metadata pipe, rpicam-vid writes the frames' records to its write
// end, inherited as `meta_fd`.
std::string camera_cmd(rover_conf::Conf& c, int meta_fd) {
  // --mode keeps the sensor's whole field of view (2x2 binned) whatever size is streamed.
  std::string cmd = "exec rpicam-vid -n -t 0 --codec mjpeg --mode 1296:972 --flush -o -"
                    " --width " + c["stream_width"] + " --height " + c["stream_height"] +
                    " --framerate " + c["stream_fps"] + " --rotation " + c["camera_rotation"];
  if (meta_fd >= 0) cmd += " --metadata /dev/fd/" + std::to_string(meta_fd) + " --metadata-format txt";
  return cmd + " 2>/dev/null";
}

// Whether this rpicam-vid can write per-frame metadata (rpicam-apps' --metadata-format).
bool camera_has_metadata() {
  FILE* p = popen("if command -v timeout >/dev/null; then exec timeout 10 rpicam-vid --help; "
                  "else exec rpicam-vid --help; fi 2>&1", "r");
  if (!p) return false;
  std::string help;
  char buf[4096];
  size_t n;
  while ((n = fread(buf, 1, sizeof buf, p)) > 0) help.append(buf, n);
  pclose(p);
  return help.find("--metadata-format") != std::string::npos;
}

// Runs the camera for ever, restarting it when it ends (the camera busy, or unplugged).
void camera_loop(rover_conf::Conf conf, bool stamps) {
  // How long a finished frame waits for its metadata record (which rpicam-vid writes just after
  // the frame): at most half a frame period, so a camera whose records stop never falls behind.
  const int wait_ms = std::min(100, 500 / std::max(1, std::stoi(conf["stream_fps"])));
  for (;;) {
    Metadata meta;
    int pipefd[2] = {-1, -1};
    if (stamps) {
      // The read end stays here (close-on-exec); the write end is inherited by rpicam-vid. This thread
      // is the only one that starts programs, so no other inherits it.
      if (pipe(pipefd) != 0) {
        perror("rovercam: pipe");
        pipefd[0] = pipefd[1] = -1;
      } else {
        fcntl(pipefd[0], F_SETFD, FD_CLOEXEC);
        fcntl(pipefd[0], F_SETFL, fcntl(pipefd[0], F_GETFL) | O_NONBLOCK);
        meta.fd = pipefd[0];
      }
    }
    FILE* p = popen(camera_cmd(conf, pipefd[1]).c_str(), "r");
    if (pipefd[1] >= 0) close(pipefd[1]);
    if (!p) {
      perror("rovercam: popen");
    } else {
      // A JPEG runs from FF D8 to FF D9; inside one, FF is always followed by a stuffed 00.
      std::string frame;
      bool in_frame = false;
      int prev = -1, c;
      unsigned long frames = 0, stamped = 0, sensed = 0;
      while ((c = fgetc(p)) != EOF) {
        if (!in_frame) {
          if (prev == 0xFF && c == 0xD8) {
            frame.assign("\xFF\xD8", 2);
            in_frame = true;
          }
        } else {
          frame.push_back((char)c);
          if (prev == 0xFF && c == 0xD9) {
            const capture_stamps::ClockPair arrived = clock.read_pair();
            int64_t capture = -1, sensor = -1;
            if (stamps) {
              meta.read_for_next_frame(wait_ms);
              const int64_t stamp = meta.pairer.take();
              // The sensor stamp is believable on the boot clock alone, whatever the wall clock does.
              sensor = sensor_times.believable(stamp, arrived.boot_ns);
              capture = mapper.capture_wall_ns(stamp, arrived);
              if (capture >= 0) {
                stamped++;
              } else if (frames == stamped) {
                fprintf(stderr, "rovercam: frame %lu has no capture time (no metadata record, the clock "
                                "not synchronised, or one not plausible); it and any others go out "
                                "without X-Timestamp-Ns\n", frames);
              }
            }
            if (sensor >= 0) sensed++;
            publish(frame, arrived.wall_ns, capture, sensor);
            frame.clear();
            in_frame = false;
            frames++;
          } else if (frame.size() > size_t{8} * 1024 * 1024) {
            in_frame = false;  // not a JPEG stream after all
          }
        }
        prev = c;
      }
      pclose(p);
      fprintf(stderr, "rovercam: the camera stopped after %lu frames (%lu with capture times, %lu with "
                    "sensor times); starting it again\n",
              frames, stamped, sensed);
    }
    if (meta.fd >= 0) close(meta.fd);
    std::this_thread::sleep_for(std::chrono::seconds(2));
  }
}

bool send_all(int fd, const char* data, size_t n) {
  while (n) {
    ssize_t w = send(fd, data, n, 0);
    if (w <= 0) return false;
    data += w;
    n -= (size_t)w;
  }
  return true;
}

bool send_all(int fd, const std::string& s) { return send_all(fd, s.data(), s.size()); }

// How long a reader waits for the camera's next frame before its response ends.
constexpr std::chrono::seconds kFrameWait{5};

// A frame's headers, each line ending in CRLF: its number in the stream, then its times.
std::string frame_headers(const frame_ring::Frame& f) {
  char buf[96];
  snprintf(buf, sizeof buf, "X-Timestamp: %lld.%06lld\r\n", static_cast<long long>(f.rx_ns / 1'000'000'000),
           static_cast<long long>(f.rx_ns % 1'000'000'000 / 1000));
  std::string h = "X-Frame-Seq: " + std::to_string(f.seq) + "\r\nX-Stream-Id: " + std::to_string(stream_id) + "\r\n";
  h += buf;
  if (f.capture_ns >= 0) h += "X-Timestamp-Ns: " + std::to_string(f.capture_ns) + "\r\n";
  if (f.sensor_ns >= 0) h += "X-Sensor-Boot-Ns: " + std::to_string(f.sensor_ns) + "\r\n";
  return h;
}

// One multipart part: the boundary, the frame's headers and its JPEG. False once the reader is gone (or
// took nothing for SO_SNDTIMEO).
bool send_part(int fd, const frame_ring::Frame& f) {
  char head[96];
  snprintf(head, sizeof head, "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n", f.jpeg->size());
  return send_all(fd, head + frame_headers(f) + "\r\n") && send_all(fd, *f.jpeg) && send_all(fd, "\r\n");
}

// The request's query: from=<seq> and stream=<id>, each a decimal number. False when one of them is not.
struct Query {
  bool has_from = false, has_stream = false;
  uint64_t from = 0, stream = 0;
};

bool parse_number(const std::string& s, uint64_t& out) {
  if (s.empty() || s.size() > 20 || s.find_first_not_of("0123456789") != std::string::npos) return false;
  errno = 0;
  out = strtoull(s.c_str(), nullptr, 10);
  return errno == 0;
}

bool parse_query(const std::string& req, Query& q) {
  const size_t end = req.find_first_of(" \r\n", 4);  // the request line is "GET <target> HTTP/1.x"
  const std::string target = req.substr(4, end == std::string::npos ? std::string::npos : end - 4);
  const size_t mark = target.find('?');
  if (mark == std::string::npos) return true;
  const std::string query = target.substr(mark + 1);
  for (size_t at = 0; at <= query.size();) {
    size_t amp = query.find('&', at);
    if (amp == std::string::npos) amp = query.size();
    const std::string item = query.substr(at, amp - at);
    const size_t eq = item.find('=');
    const std::string name = item.substr(0, eq), value = eq == std::string::npos ? "" : item.substr(eq + 1);
    if (name == "from") {
      q.has_from = parse_number(value, q.from);
      if (!q.has_from) return false;
    }
    if (name == "stream") {
      q.has_stream = parse_number(value, q.stream);
      if (!q.has_stream) return false;
    }
    at = amp + 1;
  }
  return true;
}

void serve(int fd) {
  // A reader that takes nothing for 10 s (a Wi-Fi stall) is closed; one reading ?from= reconnects from
  // the frame after its last.
  timeval tv = {10, 0};
  setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
  setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  std::string req;
  char buf[1024];
  while (req.find("\r\n\r\n") == std::string::npos && req.size() < 8192) {
    ssize_t n = recv(fd, buf, sizeof buf, 0);
    if (n <= 0) break;
    req.append(buf, (size_t)n);
  }
  const bool snap = req.compare(0, 14, "GET /snap.jpg ") == 0 || req.compare(0, 14, "GET /snap.jpg?") == 0;
  Query q;
  frame_ring::Frame f;
  uint64_t oldest = 0, next = 0;
  ring->bounds(oldest, next);
  const uint64_t seen = next - 1;  // the newest frame when the request came (0: none yet)
  char head[256];
  if (req.compare(0, 4, "GET ") != 0 || (!snap && !parse_query(req, q))) {
    send_all(fd, "HTTP/1.0 400 Bad Request\r\nContent-Length: 0\r\n\r\n");
  } else if (snap) {
    if (ring->wait_newest(seen, f, kFrameWait)) {
      snprintf(head, sizeof head, "HTTP/1.0 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: %zu\r\n",
               f.jpeg->size());
      send_all(fd, head + frame_headers(f) + "Cache-Control: no-cache\r\n\r\n") && send_all(fd, *f.jpeg);
    } else {
      send_all(fd, "HTTP/1.0 503 Service Unavailable\r\nContent-Length: 0\r\n\r\n");
    }
  } else if (!q.has_from) {
    // A viewer slower than the camera gets the newest frame each time, not a growing queue.
    if (send_all(fd, "HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n"
                     "Cache-Control: no-cache\r\n\r\n")) {
      for (uint64_t had = seen; ring->wait_newest(had, f, kFrameWait) && send_part(fd, f);) had = f.seq;
    }
  } else {
    // Every frame from the one asked for, in order: out of the ring, then live. The response's head says
    // where it starts and why (frame_ring::resolve_from); a reader that falls more than the ring behind
    // jumps to the oldest frame held, and the jump in X-Frame-Seq is its hole.
    const frame_ring::Start start = frame_ring::resolve_from(stream_id, q.has_stream, q.stream, q.from, oldest, next);
    snprintf(head, sizeof head,
             "HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\nCache-Control: no-cache\r\n"
             "X-Stream-Id: %llu\r\nX-Ring-Oldest: %llu\r\nX-First-Seq: %llu\r\nX-From-Status: %s\r\n\r\n",
             static_cast<unsigned long long>(stream_id), static_cast<unsigned long long>(oldest),
             static_cast<unsigned long long>(start.first), frame_ring::from_status_name(start.status));
    if (send_all(fd, head)) {
      for (uint64_t want = start.first; ring->wait_from(want, f, kFrameWait) && send_part(fd, f);) want = f.seq + 1;
    }
  }
  close(fd);
}

}  // namespace

int main(int argc, char**) {
  if (argc != 1) {
    fprintf(stderr, "usage: rovercam    (settings in /etc/rover.conf)\n");
    return 2;
  }
  rover_conf::Conf c = rover_conf::read("rovercam");
  signal(SIGPIPE, SIG_IGN);

  // Sockets close on exec: rpicam-vid must not hold a viewer's connection open.
  int srv = socket(AF_INET6, SOCK_STREAM, 0);
  if (srv >= 0) fcntl(srv, F_SETFD, FD_CLOEXEC);
  int on = 1, off = 0;
  setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
  setsockopt(srv, IPPROTO_IPV6, IPV6_V6ONLY, &off, sizeof off);
  sockaddr_in6 addr{};
  addr.sin6_family = AF_INET6;
  addr.sin6_addr = in6addr_any;
  addr.sin6_port = htons((uint16_t)std::stoi(c["stream_port"]));
  if (srv < 0 || bind(srv, (sockaddr*)&addr, sizeof addr) != 0 || listen(srv, 8) != 0) {
    perror("rovercam: listen");
    return 1;
  }

  // The ring, allocated once: stream_ring_s seconds at stream_fps, at most stream_ring_mib.
  const size_t ring_frames = static_cast<size_t>(std::stoi(c["stream_ring_s"])) *
                             static_cast<size_t>(std::max(1, std::stoi(c["stream_fps"])));
  const size_t ring_mib = static_cast<size_t>(std::stoi(c["stream_ring_mib"]));
  static frame_ring::Ring the_ring(ring_frames, ring_mib << 20);
  ring = &the_ring;
  stream_id = static_cast<uint64_t>(clock_ns(CLOCK_REALTIME) / 1000);

  const bool stamps = c["stream_capture_times"] == "1" && camera_has_metadata();
  fprintf(stderr, "rovercam: port %s, %sx%s at %s fps, capture times %s; stream %llu, ring %zu frames (%s s), at most %zu MiB\n",
          c["stream_port"].c_str(), c["stream_width"].c_str(), c["stream_height"].c_str(), c["stream_fps"].c_str(),
          stamps ? "from the camera's metadata"
                 : c["stream_capture_times"] == "1" ? "off (this rpicam-vid has no --metadata-format)"
                                                    : "off (stream_capture_times = 0)",
          static_cast<unsigned long long>(stream_id), ring_frames, c["stream_ring_s"].c_str(), ring_mib);
  std::thread(camera_loop, c, stamps).detach();
  for (;;) {
    int fd = accept(srv, nullptr, nullptr);
    if (fd < 0) continue;
    fcntl(fd, F_SETFD, FD_CLOEXEC);
    std::thread(serve, fd).detach();
  }
}
