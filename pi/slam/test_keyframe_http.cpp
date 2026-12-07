// Host test of the keyframes' HTTP endpoint (pi/slam/keyframe_http.hpp), over loopback: a keyframe comes back byte for
// byte; everything else is refused (other paths, ".." and encoded dots, other methods, directories, a symbolic link,
// garbage, an over-long request line); a client that says nothing or stops reading does not hold the server longer than
// its deadlines; ten clients at once are all served; the routing function on its own.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "keyframe_http.hpp"

namespace {

using namespace rover::slam;

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

int connect_to(int port) {
  const int s = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in a;
  std::memset(&a, 0, sizeof a);
  a.sin_family = AF_INET;
  a.sin_port = htons(static_cast<std::uint16_t>(port));
  inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
  if (::connect(s, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0) {
    ::close(s);
    return -1;
  }
  return s;
}

// Sends `req` (it may be empty: send nothing) and reads until the server closes.
std::string ask(int port, const std::string& req, int read_timeout_s = 10) {
  const int s = connect_to(port);
  if (s < 0) return "CONNECT FAILED";
  timeval tv{read_timeout_s, 0};
  ::setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
  if (!req.empty()) ::send(s, req.data(), req.size(), MSG_NOSIGNAL);
  std::string out;
  char buf[8192];
  for (;;) {
    const ssize_t n = ::recv(s, buf, sizeof buf, 0);
    if (n <= 0) break;
    out.append(buf, static_cast<std::size_t>(n));
  }
  ::close(s);
  return out;
}

std::string get(const std::string& path) { return "GET " + path + " HTTP/1.1\r\nHost: x\r\n\r\n"; }

int status_of(const std::string& r) { return r.compare(0, 9, "HTTP/1.1 ") == 0 ? std::atoi(r.c_str() + 9) : -1; }

std::string body_of(const std::string& r) {
  const std::size_t p = r.find("\r\n\r\n");
  return p == std::string::npos ? std::string() : r.substr(p + 4);
}

std::string make_dir() {
  const char* base = std::getenv("TMPDIR");
  std::string t = std::string(base != nullptr && *base != '\0' ? base : "/tmp") + "/rover-http-XXXXXX";
  std::vector<char> b(t.begin(), t.end());
  b.push_back('\0');
  if (mkdtemp(b.data()) == nullptr) std::exit(1);
  return b.data();
}

void write_file(const std::string& path, const std::string& data) {
  std::FILE* f = std::fopen(path.c_str(), "wb");
  std::fwrite(data.data(), 1, data.size(), f);
  std::fclose(f);
}

void route_test() {
  std::uint32_t id = 0;
  const auto r = [&](const char* line) { return route_request(line, std::strlen(line), &id); };
  check(r("GET /keyframes/12.jpg HTTP/1.1\r\n") == HttpRoute::kKeyframe && id == 12, "a keyframe", id, 12);
  check(r("GET /keyframes/000007.jpg HTTP/1.0\r\n") == HttpRoute::kKeyframe && id == 7, "leading zeros", id, 7);
  check(r("GET /keyframes/12.jpg HTTP/1.1\n") == HttpRoute::kKeyframe, "a bare newline ends the line");
  check(r("GET /keyframes/../x.jpg HTTP/1.1\r\n") == HttpRoute::kNotFound, "dots are not digits");
  check(r("GET /keyframes/1/2.jpg HTTP/1.1\r\n") == HttpRoute::kNotFound, "a slash is not a digit");
  check(r("GET /keyframes/%31.jpg HTTP/1.1\r\n") == HttpRoute::kNotFound, "an encoded digit is refused");
  check(r("GET /keyframes/1234567890.jpg HTTP/1.1\r\n") == HttpRoute::kNotFound, "ten digits are too many");
  check(r("GET /keyframes/.jpg HTTP/1.1\r\n") == HttpRoute::kNotFound, "no digits");
  check(r("GET /keyframes/ HTTP/1.1\r\n") == HttpRoute::kNotFound, "the directory");
  check(r("GET / HTTP/1.1\r\n") == HttpRoute::kNotFound, "the root");
  check(r("GET /keyframes/1.jpg?x=1 HTTP/1.1\r\n") == HttpRoute::kNotFound, "a query string");
  check(r("POST /keyframes/1.jpg HTTP/1.1\r\n") == HttpRoute::kMethod, "POST");
  check(r("HEAD /keyframes/1.jpg HTTP/1.1\r\n") == HttpRoute::kMethod, "HEAD");
  check(r("DELETE /keyframes/1.jpg HTTP/1.1\r\n") == HttpRoute::kMethod, "DELETE");
  check(r("GET /keyframes/1.jpg HTTP/2\r\n") == HttpRoute::kBadRequest, "another version");
  check(r("GET /keyframes/1.jpg\r\n") == HttpRoute::kBadRequest, "no version");
  check(r("garbage\r\n") == HttpRoute::kBadRequest, "garbage");
  check(r("GET keyframes/1.jpg HTTP/1.1\r\n") == HttpRoute::kBadRequest, "a target that is not a path");
}

}  // namespace

int main() {
  route_test();
  const std::string dir = make_dir();
  ::mkdir((dir + "/objects").c_str(), 0755);
  std::string jpeg(40000, '\0');
  for (std::size_t i = 0; i < jpeg.size(); ++i) jpeg[i] = static_cast<char>((i * 131 + 7) & 0xff);
  write_file(dir + "/objects/kf-000012.jpg", jpeg);
  write_file(dir + "/objects/kf-000013.rvkf", "metadata that must not be served");
  write_file(dir + "/secret", "not a keyframe");
  if (::symlink((dir + "/secret").c_str(), (dir + "/objects/kf-000014.jpg").c_str()) != 0) return 1;
  ::mkdir((dir + "/objects/kf-000015.jpg").c_str(), 0755);

  KeyframeHttp http(dir, 0);
  std::string err;
  if (!http.start(&err)) {
    std::fprintf(stderr, "cannot start: %s\n", err.c_str());
    return 1;
  }
  const int port = http.port();
  check(port > 0, "a port was chosen", port, 1);

  std::string r = ask(port, get("/keyframes/12.jpg"));
  check(status_of(r) == 200 && body_of(r) == jpeg, "a keyframe comes back byte for byte", static_cast<double>(body_of(r).size()), static_cast<double>(jpeg.size()));
  check(r.find("Content-Type: image/jpeg") != std::string::npos && r.find("Content-Length: 40000") != std::string::npos, "its type and length");
  check(status_of(ask(port, get("/keyframes/99.jpg"))) == 404, "a keyframe that is not there is 404");
  check(status_of(ask(port, get("/keyframes/13.jpg"))) == 404, "the metadata file is not served");
  check(status_of(ask(port, get("/keyframes/14.jpg"))) == 404, "a symbolic link is not followed");
  check(status_of(ask(port, get("/keyframes/15.jpg"))) == 404, "a directory is not served");
  check(status_of(ask(port, get("/objects/kf-000012.jpg"))) == 404, "the file's own path is not a route");
  check(status_of(ask(port, get("/keyframes/../secret"))) == 404, "..");
  check(status_of(ask(port, get("/keyframes/%2e%2e/secret.jpg"))) == 404, "encoded ..");
  check(status_of(ask(port, get("/"))) == 404 && status_of(ask(port, get("/keyframes/"))) == 404, "no listing");
  check(status_of(ask(port, "POST /keyframes/12.jpg HTTP/1.1\r\nContent-Length: 0\r\n\r\n")) == 405, "POST is 405");
  check(status_of(ask(port, "HEAD /keyframes/12.jpg HTTP/1.1\r\n\r\n")) == 405, "HEAD is 405");
  check(status_of(ask(port, "this is not http\r\n\r\n")) == 400, "garbage is 400");
  check(status_of(ask(port, std::string(5000, 'A'))) == 400 || ask(port, std::string(5000, 'A')).empty(), "an over-long request is refused");

  // a client that sends nothing: dropped after about a second, and the next client is served at once
  const auto t0 = std::chrono::steady_clock::now();
  std::thread silent([&] { ask(port, "", 20); });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const std::string behind = ask(port, get("/keyframes/12.jpg"), 10);
  const double waited = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  silent.join();
  check(status_of(behind) == 200 && waited < 3.0, "a silent client holds the server for about a second only", waited, 1.1);

  // a client that asks and never reads: the answer is 40 KB, which fits the socket's buffers: it is served and let go
  {
    const int s = connect_to(port);
    const std::string q = get("/keyframes/12.jpg");
    ::send(s, q.data(), q.size(), MSG_NOSIGNAL);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    check(status_of(ask(port, get("/keyframes/12.jpg"))) == 200, "a client that does not read does not stop the next");
    ::close(s);
  }

  // ten at once
  std::atomic<int> good{0};
  std::vector<std::thread> ts;
  for (int i = 0; i < 10; ++i)
    ts.emplace_back([&] {
      if (body_of(ask(port, get("/keyframes/12.jpg"))) == jpeg) ++good;
    });
  for (std::thread& t : ts) t.join();
  check(good == 10, "ten clients at once are all served", good, 10);
  check(http.stats().served.load() >= 13, "served counted", static_cast<double>(http.stats().served.load()), 13);
  http.stop();

  // cleanup of the files this test made (single named files)
  ::unlink((dir + "/objects/kf-000012.jpg").c_str());
  ::unlink((dir + "/objects/kf-000013.rvkf").c_str());
  ::unlink((dir + "/objects/kf-000014.jpg").c_str());
  ::rmdir((dir + "/objects/kf-000015.jpg").c_str());
  ::unlink((dir + "/secret").c_str());
  ::rmdir((dir + "/objects").c_str());
  ::rmdir(dir.c_str());
  if (failures != 0) {
    std::fprintf(stderr, "test_keyframe_http: %d failed\n", failures);
    return 1;
  }
  std::puts("test_keyframe_http: ok");
  return 0;
}
