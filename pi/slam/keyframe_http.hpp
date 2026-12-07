// pi/slam/keyframe_http.hpp: the keyframes' JPEGs over HTTP, from roverslam itself, for the lab server's labeller
// (robo-control docs/labeller.md: Keyframe.image_url is an http URL that returns the full-size JPEG). A deliberately tiny
// server on a thread of its own (rs-http), never on rs-core or rs-map:
//
//   * ONE request: GET /keyframes/<digits>.jpg (HTTP/1.0 or 1.1). Everything else is refused: another method 405, another
//     path 404, a request that is not a request line 400 -- and a refused request reads nothing from the disk. The id is
//     digits only (1 to 9 of them), turned into a number, and the file is objects/kf-<id as 6 digits>.jpg of the map's
//     directory, opened O_NOFOLLOW: no path the client wrote ever reaches the file system, so there is no directory
//     listing, no ".." and no other file to ask for.
//   * BOUNDED: one connection is served at a time (a listen backlog of 8: further clients wait in the kernel's
//     queue, and the kernel drops what does not fit); the request must arrive whole in 1 s and be at most 2 KiB; the
//     answer must be sent in 5 s; no keep-alive (Connection: close). A slow or stuck client costs this thread
//     at most 6 s and nothing else.
//   * READ-ONLY: it opens files for reading and writes nothing; its only state is its counters.
//
// The JPEG is the camera's bytes, as keyframe_store wrote them (no re-encode).
#ifndef ROVER_SLAM_KEYFRAME_HTTP_HPP
#define ROVER_SLAM_KEYFRAME_HTTP_HPP

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>

#include "boot_clock.hpp"

namespace rover {
namespace slam {

constexpr int kDefaultKeyframePort = 8081;  // the schema's own example (robo_v1.proto, Keyframe.image_url)

struct HttpStats {
  std::atomic<std::uint64_t> served{0}, not_found{0}, bad_request{0}, method_refused{0}, timeouts{0}, bytes{0}, send_failures{0};
};

// What a request line asks for.
enum class HttpRoute { kKeyframe, kBadRequest, kMethod, kNotFound };

// Reads the request's first line ("GET /keyframes/12.jpg HTTP/1.1"): the route, and the keyframe's id for kKeyframe.
inline HttpRoute route_request(const char* req, std::size_t n, std::uint32_t* id) {
  std::size_t eol = 0;
  while (eol < n && req[eol] != '\r' && req[eol] != '\n') ++eol;
  if (eol == n) return HttpRoute::kBadRequest;
  const std::string line(req, eol);
  const std::size_t s1 = line.find(' ');
  if (s1 == std::string::npos || s1 == 0) return HttpRoute::kBadRequest;
  const std::size_t s2 = line.find(' ', s1 + 1);
  if (s2 == std::string::npos) return HttpRoute::kBadRequest;
  const std::string method = line.substr(0, s1), target = line.substr(s1 + 1, s2 - s1 - 1), version = line.substr(s2 + 1);
  if (version != "HTTP/1.0" && version != "HTTP/1.1") return HttpRoute::kBadRequest;
  if (target.empty() || target[0] != '/') return HttpRoute::kBadRequest;
  if (method != "GET") return HttpRoute::kMethod;
  static const char kPrefix[] = "/keyframes/";
  static const char kSuffix[] = ".jpg";
  const std::size_t pl = sizeof kPrefix - 1, sl = sizeof kSuffix - 1;
  if (target.size() <= pl + sl || target.compare(0, pl, kPrefix) != 0 || target.compare(target.size() - sl, sl, kSuffix) != 0) return HttpRoute::kNotFound;
  const std::string digits = target.substr(pl, target.size() - pl - sl);
  if (digits.empty() || digits.size() > 9) return HttpRoute::kNotFound;
  std::uint32_t v = 0;
  for (const char c : digits) {
    if (c < '0' || c > '9') return HttpRoute::kNotFound;
    v = v * 10 + static_cast<std::uint32_t>(c - '0');
  }
  *id = v;
  return HttpRoute::kKeyframe;
}

class KeyframeHttp {
 public:
  // `dir` is the map's directory (the one with objects/ in it); `port` 0 takes one from the system.
  KeyframeHttp(std::string dir, int port) : dir_(std::move(dir)), port_(port) {}
  KeyframeHttp(const KeyframeHttp&) = delete;
  KeyframeHttp& operator=(const KeyframeHttp&) = delete;
  ~KeyframeHttp() { stop(); }

  bool start(std::string* err) {
    fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd_ < 0) {
      *err = std::string("socket: ") + std::strerror(errno);
      return false;
    }
    const int one = 1;
    ::setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in a;
    std::memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(static_cast<std::uint16_t>(port_));
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0 || ::listen(fd_, 8) != 0) {
      *err = "port " + std::to_string(port_) + ": " + std::strerror(errno);
      ::close(fd_);
      fd_ = -1;
      return false;
    }
    socklen_t len = sizeof a;
    if (::getsockname(fd_, reinterpret_cast<sockaddr*>(&a), &len) == 0) port_ = ntohs(a.sin_port);
    thread_ = std::thread([this] { run(); });
    return true;
  }

  void stop() {
    stop_.store(true);
    if (thread_.joinable()) thread_.join();
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  int port() const { return port_; }
  const HttpStats& stats() const { return stats_; }

 private:
  static std::int64_t now_ms() { return boot_ns() / 1000000; }

  void run() {
    pthread_setname_np(pthread_self(), "rs-http");
    while (!stop_.load()) {
      pollfd p{fd_, POLLIN, 0};
      if (::poll(&p, 1, 100) <= 0) continue;
      const int c = ::accept4(fd_, nullptr, nullptr, SOCK_CLOEXEC);
      if (c < 0) continue;
      serve(c);
      ::close(c);
    }
  }

  // True when n bytes were all sent before the deadline.
  bool send_all(int c, const void* data, std::size_t n, std::int64_t deadline_ms) {
    const char* p = static_cast<const char*>(data);
    while (n > 0) {
      const std::int64_t left = deadline_ms - now_ms();
      if (left <= 0) return false;
      pollfd w{c, POLLOUT, 0};
      if (::poll(&w, 1, static_cast<int>(left)) <= 0) return false;
      const ssize_t k = ::send(c, p, n, MSG_NOSIGNAL);
      if (k < 0) {
        if (errno == EINTR || errno == EAGAIN) continue;
        return false;
      }
      p += k;
      n -= static_cast<std::size_t>(k);
    }
    return true;
  }

  void reply(int c, int code, const char* text, std::int64_t deadline_ms) {
    char b[256];
    const int n = std::snprintf(b, sizeof b, "HTTP/1.1 %d %s\r\nContent-Type: text/plain\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n%s", code, text,
                                std::strlen(text), text);
    send_all(c, b, static_cast<std::size_t>(n), deadline_ms);
  }

  void serve(int c) {
    // the request: whole in 1 s, at most 2 KiB
    char req[2048];
    std::size_t have = 0;
    const std::int64_t read_deadline = now_ms() + 1000;
    bool complete = false;
    while (have < sizeof req) {
      if (have >= 4 && ::memmem(req, have, "\r\n\r\n", 4) != nullptr) {
        complete = true;
        break;
      }
      const std::int64_t left = read_deadline - now_ms();
      if (left <= 0) break;
      pollfd r{c, POLLIN, 0};
      if (::poll(&r, 1, static_cast<int>(left)) <= 0) break;
      const ssize_t k = ::recv(c, req + have, sizeof req - have, 0);
      if (k <= 0) break;
      have += static_cast<std::size_t>(k);
    }
    const std::int64_t send_deadline = now_ms() + 5000;
    if (!complete) {
      if (have == 0) {
        stats_.timeouts.fetch_add(1);
      } else {
        stats_.bad_request.fetch_add(1);
        reply(c, 400, "bad request", send_deadline);
      }
      return;
    }
    std::uint32_t id = 0;
    switch (route_request(req, have, &id)) {
      case HttpRoute::kBadRequest:
        stats_.bad_request.fetch_add(1);
        reply(c, 400, "bad request", send_deadline);
        return;
      case HttpRoute::kMethod:
        stats_.method_refused.fetch_add(1);
        reply(c, 405, "GET only", send_deadline);
        return;
      case HttpRoute::kNotFound:
        stats_.not_found.fetch_add(1);
        reply(c, 404, "not found", send_deadline);
        return;
      case HttpRoute::kKeyframe:
        break;
    }
    char path[512];
    std::snprintf(path, sizeof path, "%s/objects/kf-%06u.jpg", dir_.c_str(), static_cast<unsigned>(id));
    const int f = ::open(path, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    struct stat st;
    if (f < 0 || ::fstat(f, &st) != 0 || !S_ISREG(st.st_mode)) {
      if (f >= 0) ::close(f);
      stats_.not_found.fetch_add(1);
      reply(c, 404, "not found", send_deadline);
      return;
    }
    char head[256];
    const int hn = std::snprintf(head, sizeof head,
                                 "HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: %lld\r\nCache-Control: public, max-age=31536000, immutable\r\nConnection: close\r\n\r\n",
                                 static_cast<long long>(st.st_size));
    bool ok = send_all(c, head, static_cast<std::size_t>(hn), send_deadline);
    unsigned char buf[16384];
    std::uint64_t sent = 0;
    while (ok) {
      const ssize_t k = ::read(f, buf, sizeof buf);
      if (k < 0 && errno == EINTR) continue;
      if (k <= 0) break;
      ok = send_all(c, buf, static_cast<std::size_t>(k), send_deadline);
      if (ok) sent += static_cast<std::uint64_t>(k);
    }
    ::close(f);
    stats_.bytes.fetch_add(sent);
    if (ok && sent == static_cast<std::uint64_t>(st.st_size)) {
      stats_.served.fetch_add(1);
    } else {
      stats_.send_failures.fetch_add(1);
    }
  }

  std::string dir_;
  int port_;
  int fd_ = -1;
  std::atomic<bool> stop_{false};
  std::thread thread_;
  HttpStats stats_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_KEYFRAME_HTTP_HPP
