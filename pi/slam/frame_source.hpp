// pi/slam/frame_source.hpp: the frames in. A blocking loop on a plain POSIX socket reads rovercam's
// MJPEG stream (HTTP/1.0 GET, no curl) and feeds it, in whatever pieces recv() returns, to
// MjpegReader (pi/vision/mjpeg_reader.hpp), which hands each frame's JPEG back out of the buffer the
// bytes arrived in when the whole body came in one read. A lost connection, a refusal and a stall
// are retried with a backoff that doubles from 100 ms to 2 s; the loop returns only when asked to.
//
// Per frame this does one recv() and one clock read, and no allocation: the receive buffer and the
// reader's buffer are allocated in the constructor. A connection costs getaddrinfo and a socket
// (and allocates, once per connection, not per frame).
//
// GreyDecoder is the JPEG side's interface: the libturbojpeg implementation is in tj_decoder.cpp
// (compiled where turbojpeg.h exists), and the tests use fakes.
#ifndef ROVER_SLAM_FRAME_SOURCE_HPP
#define ROVER_SLAM_FRAME_SOURCE_HPP

#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>

#include <netdb.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/types.h>
#include <unistd.h>

#include "../vision/mjpeg_reader.hpp"
#include "boot_clock.hpp"

namespace rover {
namespace slam {

// A JPEG to a half-size grey image, into a buffer the caller owns. Nothing here allocates per call
// (the implementation's own working memory excepted: see tj_decoder.cpp).
class GreyDecoder {
 public:
  virtual ~GreyDecoder() = default;
  // Decodes jpeg (n bytes) at half size, grey, into out (cap bytes, rows packed). On success sets
  // width and height and returns true; false for a corrupt JPEG or an image that does not fit cap.
  virtual bool decode_half_grey(const unsigned char* jpeg, std::size_t n, unsigned char* out,
                                std::size_t cap, int* width, int* height) = 0;
  // The same at full size, for the keyframes' corner features (at stations only, never per frame). A decoder
  // that cannot says false (the default).
  virtual bool decode_full_grey(const unsigned char* /*jpeg*/, std::size_t /*n*/, unsigned char* /*out*/,
                                std::size_t /*cap*/, int* /*width*/, int* /*height*/) {
    return false;
  }
  // The same at half size in colour: RGB, three bytes a pixel, rows packed (the camera's floor, floor_follower.hpp:
  // a few times a second, not per frame). A decoder that cannot says false (the default).
  virtual bool decode_half_rgb(const unsigned char* /*jpeg*/, std::size_t /*n*/, unsigned char* /*out*/,
                               std::size_t /*cap*/, int* /*width*/, int* /*height*/) {
    return false;
  }
};

// "http://host[:port]/path". Only http. false (with err) for anything else.
struct StreamUrl {
  std::string host;
  std::string port = "80";
  std::string path = "/";
};

inline bool parse_stream_url(const std::string& url, StreamUrl* out, std::string* err) {
  const std::string scheme = "http://";
  if (url.compare(0, scheme.size(), scheme) != 0) {
    *err = "the stream URL must start with http://";
    return false;
  }
  const std::size_t slash = url.find('/', scheme.size());
  const std::string hostport =
      url.substr(scheme.size(), slash == std::string::npos ? std::string::npos : slash - scheme.size());
  StreamUrl u;
  u.path = slash == std::string::npos ? "/" : url.substr(slash);
  std::size_t colon = std::string::npos;
  if (!hostport.empty() && hostport[0] == '[') {  // [::1]:8080
    const std::size_t close = hostport.find(']');
    if (close == std::string::npos) {
      *err = "the stream URL has an unclosed [";
      return false;
    }
    u.host = hostport.substr(1, close - 1);
    if (close + 1 < hostport.size()) {
      if (hostport[close + 1] != ':') {
        *err = "the stream URL has text after the ]";
        return false;
      }
      colon = close + 1;
    }
  } else {
    colon = hostport.rfind(':');
    u.host = hostport.substr(0, colon);
  }
  if (colon != std::string::npos) u.port = hostport.substr(colon + 1);
  if (u.host.empty() || u.port.empty() || u.port.find_first_not_of("0123456789") != std::string::npos ||
      u.port.size() > 5) {
    *err = "the stream URL has no host or a bad port";
    return false;
  }
  if (u.path.find_first_of("\r\n ") != std::string::npos) {
    *err = "the stream URL's path has a space or a line break";
    return false;
  }
  *out = u;
  return true;
}

// What the source did; read from any thread.
struct FrameSourceStats {
  std::atomic<std::uint64_t> connects{0};      // connections that got a 200 response
  std::atomic<std::uint64_t> disconnects{0};   // established connections that ended
  std::atomic<std::uint64_t> failed_connects{0};
  std::atomic<std::uint64_t> refused{0};       // a response that was not 200
  std::atomic<std::uint64_t> stalls{0};        // connections dropped for silence
  std::atomic<std::uint64_t> frames{0};
  std::atomic<std::uint64_t> parts_dropped{0}; // malformed parts, as MjpegReader counts them
  std::atomic<std::uint64_t> bytes{0};
};

struct FrameSourceOptions {
  std::size_t max_frame_bytes = std::size_t{512} << 10;
  std::int64_t stall_ns = 3000000000;          // no byte for this long: reconnect
  std::int64_t connect_timeout_ns = 2000000000;
  std::int64_t backoff_min_ns = 100000000;
  std::int64_t backoff_max_ns = 2000000000;
  std::int64_t poll_ns = 200000000;            // how often a quiet recv() looks at the stop flag
};

class FrameSource {
 public:
  // Notes passed to on_note: what happened on the connection.
  enum Note : std::uint8_t { kConnected = 1, kDisconnected = 2, kRefused = 3, kPartsDropped = 4 };

  FrameSource(const StreamUrl& url, const std::atomic<bool>& stop, const FrameSourceOptions& opt = {})
      : url_(url), stop_(stop), opt_(opt), reader_(opt.max_frame_bytes), buf_(new unsigned char[kRecv]) {}

  FrameSource(const FrameSource&) = delete;
  FrameSource& operator=(const FrameSource&) = delete;

  const FrameSourceStats& stats() const { return stats_; }

  // Reads the stream until stop is set. on_frame(const MjpegFrame&, std::int64_t arrival_ns) is called
  // once per frame, with the frame's bytes valid only during the call; arrival_ns is the boot-clock
  // time the recv() that completed the frame returned. on_note(Note, std::uint32_t value,
  // std::int64_t t_ns) says what the connection did.
  template <class OnFrame, class OnNote>
  void run(OnFrame&& on_frame, OnNote&& on_note) {
    std::int64_t backoff = opt_.backoff_min_ns;
    std::uint32_t connection = 0;
    while (!stop_.load(std::memory_order_relaxed)) {
      const int fd = connect_once();
      bool got_frame = false;
      if (fd >= 0) {
        got_frame = read_stream(fd, ++connection, on_frame, on_note);
        ::close(fd);
      } else {
        stats_.failed_connects.fetch_add(1, std::memory_order_relaxed);
      }
      if (stop_.load(std::memory_order_relaxed)) break;
      backoff = got_frame ? opt_.backoff_min_ns : (backoff * 2 > opt_.backoff_max_ns ? opt_.backoff_max_ns : backoff * 2);
      // Sleeps in short slices so that a stop request is not kept waiting.
      const std::int64_t until = boot_ns() + backoff;
      while (!stop_.load(std::memory_order_relaxed) && boot_ns() < until) {
        const std::int64_t left = until - boot_ns();
        sleep_for_ns(left < 20000000 ? left : 20000000);
      }
    }
  }

 private:
  static constexpr std::size_t kRecv = std::size_t{64} << 10;

  static void set_timeout(int fd, int opt, std::int64_t ns) {
    timeval tv;
    tv.tv_sec = static_cast<time_t>(ns / 1000000000);
    tv.tv_usec = static_cast<suseconds_t>(ns % 1000000000 / 1000);
    setsockopt(fd, SOL_SOCKET, opt, &tv, sizeof tv);
  }

  // A connected socket with the request sent, or -1.
  int connect_once() {
    addrinfo hints;
    std::memset(&hints, 0, sizeof hints);
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    addrinfo* list = nullptr;
    if (getaddrinfo(url_.host.c_str(), url_.port.c_str(), &hints, &list) != 0) return -1;
    int fd = -1;
    for (addrinfo* a = list; a != nullptr && fd < 0 && !stop_.load(std::memory_order_relaxed); a = a->ai_next) {
      const int s = ::socket(a->ai_family, a->ai_socktype | SOCK_CLOEXEC, a->ai_protocol);
      if (s < 0) continue;
      set_timeout(s, SO_SNDTIMEO, opt_.connect_timeout_ns);  // bounds connect() too
      if (::connect(s, a->ai_addr, a->ai_addrlen) == 0) {
        fd = s;
      } else {
        ::close(s);
      }
    }
    freeaddrinfo(list);
    if (fd < 0) return -1;
    set_timeout(fd, SO_RCVTIMEO, opt_.poll_ns);
    const std::string req = "GET " + url_.path + " HTTP/1.0\r\nHost: " + url_.host + "\r\nAccept: */*\r\n\r\n";
    std::size_t sent = 0;
    while (sent < req.size()) {
      const ssize_t n = ::send(fd, req.data() + sent, req.size() - sent, MSG_NOSIGNAL);
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) {
        ::close(fd);
        return -1;
      }
      sent += static_cast<std::size_t>(n);
    }
    return fd;
  }

  // Reads one connection to its end. True when it delivered at least one frame.
  template <class OnFrame, class OnNote>
  bool read_stream(int fd, std::uint32_t connection, OnFrame& on_frame, OnNote& on_note) {
    reader_.reset();
    unsigned char first[12];
    std::size_t nfirst = 0;
    bool established = false;
    bool got_frame = false;
    std::int64_t last_data = boot_ns();
    std::uint64_t dropped_seen = reader_.dropped();
    while (!stop_.load(std::memory_order_relaxed)) {
      const ssize_t n = ::recv(fd, buf_.get(), kRecv, 0);
      const std::int64_t now = boot_ns();
      if (n < 0) {
        if (errno == EINTR) continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
          if (now - last_data < opt_.stall_ns) continue;
          stats_.stalls.fetch_add(1, std::memory_order_relaxed);
        }
        break;
      }
      if (n == 0) break;
      last_data = now;
      stats_.bytes.fetch_add(static_cast<std::uint64_t>(n), std::memory_order_relaxed);
      const unsigned char* p = buf_.get();
      const std::size_t len = static_cast<std::size_t>(n);
      if (!established) {
        // The status line, once twelve bytes of it are here: "HTTP/1.x 200".
        const std::size_t take = len < sizeof first - nfirst ? len : sizeof first - nfirst;
        std::memcpy(first + nfirst, p, take);
        nfirst += take;
        if (nfirst == sizeof first) {
          if (std::memcmp(first, "HTTP/1.", 7) != 0 || std::memcmp(first + 8, " 200", 4) != 0) {
            stats_.refused.fetch_add(1, std::memory_order_relaxed);
            on_note(kRefused, connection, now);
            return false;
          }
          established = true;
          stats_.connects.fetch_add(1, std::memory_order_relaxed);
          on_note(kConnected, connection, now);
        }
      }
      reader_.feed(p, len, [&](const MjpegFrame& f) {
        got_frame = true;
        stats_.frames.fetch_add(1, std::memory_order_relaxed);
        on_frame(f, now);
      });
      const std::uint64_t dropped = reader_.dropped();
      if (dropped != dropped_seen) {
        stats_.parts_dropped.fetch_add(dropped - dropped_seen, std::memory_order_relaxed);
        on_note(kPartsDropped, static_cast<std::uint32_t>(dropped - dropped_seen), now);
        dropped_seen = dropped;
      }
    }
    if (established) {
      stats_.disconnects.fetch_add(1, std::memory_order_relaxed);
      on_note(kDisconnected, connection, boot_ns());
    }
    return got_frame;
  }

  StreamUrl url_;
  const std::atomic<bool>& stop_;
  FrameSourceOptions opt_;
  MjpegReader reader_;
  std::unique_ptr<unsigned char[]> buf_;
  FrameSourceStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FRAME_SOURCE_HPP
