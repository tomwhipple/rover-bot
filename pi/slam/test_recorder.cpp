// Host test of roverslam end to end (pi/slam/slam_app.hpp, recorder.hpp): the real threads and queues
// and the real recorder, fed by fakes of the three sources:
//   * a fake rovercam on a local port (a multipart stream at a steady rate, each frame's sensor time
//     being the boot clock when it was sent),
//   * a fake BNO085 (a bus that answers the driver's bring-up and then streams the three reports in
//     real time, and can restart itself the way the real one does),
//   * a fake State feed (two threads calling BusIngest::on_message, as zenoh's callbacks do).
// What was fed is compared exactly with what RecordingReader reads back; then a recorder whose disk
// takes 100 ms per frame (frames must be dropped and counted, the frame thread must not wait), one
// whose disk fails (the producers must go on), and `slam-info` over the recording.
#include <sys/stat.h>
#include <unistd.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "imu_probe.hpp"
#include "recording_info.hpp"
#include "sim_imu_bus.hpp"
#include "slam_app.hpp"
#include "summary.hpp"

namespace {

using namespace rover::slam;

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    ++failures;
  }
}
void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }

bool kv_has(const KeyValues& kv, const char* key, const char* prefix) {
  for (const auto& p : kv)
    if (p.first == key) return p.second.compare(0, std::strlen(prefix), prefix) == 0;
  return false;
}

// ---------------------------------------------------------------------------------------------
// The fake camera

std::string jpeg_of(std::uint64_t k) {
  const std::size_t n = 500 + static_cast<std::size_t>(k * 37 % 3000);
  std::string s(n, '\0');
  for (std::size_t i = 0; i < n; ++i) s[i] = static_cast<char>((i * 131 + k * 17 + 5) & 0xff);
  return s;
}

class FakeCamera {
 public:
  // `faulty` (rover-bot#240 gap 7): the frames carry rovercam's X-Frame-Seq and X-Stream-Id; the first kStaleFirst are stamped 2 s before they are
  // sent (a pipeline that lags), and after them every kRepeatEvery-th part is the frame before it again, number, sensor time and bytes.
  static constexpr int kStaleFirst = 10, kRepeatEvery = 7;
  explicit FakeCamera(int period_us, bool faulty = false) : period_us_(period_us), faulty_(faulty) {
    fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    int on = 1;
    setsockopt(fd_, SOL_SOCKET, SO_REUSEADDR, &on, sizeof on);
    sockaddr_in a;
    std::memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::bind(fd_, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0 || ::listen(fd_, 2) != 0) {
      std::perror("fake camera");
      std::exit(1);
    }
    socklen_t len = sizeof a;
    getsockname(fd_, reinterpret_cast<sockaddr*>(&a), &len);
    port_ = ntohs(a.sin_port);
    thread_ = std::thread([this] { serve(); });
  }
  ~FakeCamera() {
    quit_.store(true);
    ::shutdown(fd_, SHUT_RDWR);
    ::close(fd_);
    thread_.join();
  }
  std::string url() const { return "http://127.0.0.1:" + std::to_string(port_) + "/mast.mjpg"; }
  // The sensor times of the frames sent so far (frame k has bytes jpeg_of(k)); with `faulty`, of the live ones only (neither stale nor repeated).
  std::vector<std::int64_t> sent() {
    std::lock_guard<std::mutex> l(mu_);
    return sent_;
  }
  int stale_sent() {
    std::lock_guard<std::mutex> l(mu_);
    return stale_sent_;
  }
  int repeats_sent() {
    std::lock_guard<std::mutex> l(mu_);
    return repeats_sent_;
  }
  // The live frames' indices (k of jpeg_of(k)), as sent() (with `faulty`).
  std::vector<std::uint64_t> live_k() {
    std::lock_guard<std::mutex> l(mu_);
    return live_k_;
  }

 private:
  void serve() {
    const int c = ::accept(fd_, nullptr, nullptr);
    if (c < 0) return;
    char req[512];
    if (::recv(c, req, sizeof req, 0) <= 0) {
      ::close(c);
      return;
    }
    const char* head = "HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
    ::send(c, head, std::strlen(head), MSG_NOSIGNAL);
    std::uint64_t frame = 0;  // the frame being sent (k of jpeg_of), which a repeat sends again
    std::int64_t t = 0;
    for (std::uint64_t part = 0; !quit_.load(); ++part) {
      const bool repeat = faulty_ && part > static_cast<std::uint64_t>(kStaleFirst) && part % kRepeatEvery == 0;
      const bool stale = faulty_ && part < static_cast<std::uint64_t>(kStaleFirst);
      if (!repeat) {
        frame = part;
        t = stale ? boot_ns() - 2000000000 : boot_ns();
      }
      const std::string j = jpeg_of(frame);
      std::string p = "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + std::to_string(j.size()) + "\r\n";
      if (faulty_) p += "X-Frame-Seq: " + std::to_string(frame + 1) + "\r\nX-Stream-Id: 1765600000123456\r\n";
      p += "X-Sensor-Boot-Ns: " + std::to_string(t) + "\r\n\r\n" + j + "\r\n";
      {
        std::lock_guard<std::mutex> l(mu_);
        if (repeat) {
          ++repeats_sent_;
        } else if (stale) {
          ++stale_sent_;
        } else {
          sent_.push_back(t);
          live_k_.push_back(frame);
        }
      }
      std::size_t off = 0;
      while (off < p.size()) {
        const ssize_t w = ::send(c, p.data() + off, p.size() - off, MSG_NOSIGNAL);
        if (w <= 0) {
          ::close(c);
          return;
        }
        off += static_cast<std::size_t>(w);
      }
      usleep(static_cast<useconds_t>(period_us_));
    }
    ::close(c);
  }

  int period_us_;
  bool faulty_;
  int fd_ = -1;
  int port_ = 0;
  std::atomic<bool> quit_{false};
  std::mutex mu_;
  std::vector<std::int64_t> sent_;
  std::vector<std::uint64_t> live_k_;
  int stale_sent_ = 0, repeats_sent_ = 0;
  std::thread thread_;
};

// ---------------------------------------------------------------------------------------------
// The fake decoder: grey of a fixed size, and the time of each call (the frame thread's own clock).

class FakeDecoder : public GreyDecoder {
 public:
  bool decode_half_grey(const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap, int* w,
                        int* h) override {
    if (n == 0 || cap < std::size_t{324} * 243) return false;
    out[0] = jpeg[0];
    *w = 324;
    *h = 243;
    const std::int64_t t = boot_ns();
    if (calls_ == 0) first_ = t;
    if (calls_ > 0 && t - last_ > max_gap_) max_gap_ = t - last_;
    last_ = t;
    ++calls_;
    return true;
  }
  std::int64_t max_gap_ns() const { return max_gap_; }
  std::int64_t mean_gap_ns() const { return calls_ > 1 ? (last_ - first_) / static_cast<std::int64_t>(calls_ - 1) : 0; }
  std::uint64_t calls() const { return calls_; }

 private:
  std::int64_t first_ = 0, last_ = 0, max_gap_ = 0;
  std::uint64_t calls_ = 0;
};

// ---------------------------------------------------------------------------------------------
// The fake BNO085, in real time

class FakeImuBus {
 public:
  std::int64_t now_ns() { return boot_ns(); }
  void sleep_until(std::int64_t t) { sleep_until_boot(t); }
  void inject_restart() { restart_.store(true); }
  int set_features_seen() const { return set_features_.load(); }

  rover::bno08x::ReadResult read_packet(std::uint8_t* buf, std::size_t cap) {
    generate();
    rover::bno08x::ReadResult r;
    r.time_ns = boot_ns();
    if (head_ == tail_) {
      r.status = rover::bno08x::IoStatus::kNone;
      return r;
    }
    const Slot& s = q_[head_ % kQueue];
    if (s.len > cap) {
      r.status = rover::bno08x::IoStatus::kOversize;
      r.length = s.len;
      return r;
    }
    std::memcpy(buf, s.b, s.len);
    r.status = rover::bno08x::IoStatus::kOk;
    r.length = s.len;
    ++head_;
    return r;
  }

  bool write_packet(const std::uint8_t* pkt, std::size_t len) {
    rover::bno08x::Header h;
    rover::bno08x::parse_header(pkt, len, &h);
    const std::uint8_t first = len > 4 ? pkt[4] : 0;
    if (h.channel == rover::bno08x::kChannelExecutable && first == 0x01) {
      reboot();
    } else if (h.channel == rover::bno08x::kChannelControl && first == rover::bno08x::kReportProductIdRequest) {
      static const std::uint8_t a[20] = {0x14, 0x80, 0x02, 0x03, 0xf8, 0x02, 0x03, 0x02, 0xb4, 0xa6,
                                         0x98, 0x00, 0x06, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00};
      push(a, sizeof a);
    } else if (h.channel == rover::bno08x::kChannelControl && first == rover::bno08x::kReportSetFeature) {
      const std::uint8_t id = pkt[5];
      const std::uint32_t interval = rover::bno08x::get_u32(pkt + 9);
      set_features_.fetch_add(1);
      std::uint8_t p[21] = {0x15, 0x80, 0x02, 0x07, rover::bno08x::kReportGetFeatureResponse, id, 0, 0, 0};
      rover::bno08x::put_u32(p + 9, interval);
      push(p, sizeof p);
      enabled_[id] = interval != 0;
      interval_us_[id] = interval;
      next_ns_[id] = boot_ns() + static_cast<std::int64_t>(interval) * 1000;
    }
    return true;
  }

 private:
  static constexpr std::size_t kQueue = 64;
  struct Slot {
    std::uint8_t b[320];
    std::size_t len;
  };

  void push(const std::uint8_t* p, std::size_t len) {
    if (head_ + kQueue == tail_) ++head_;
    Slot& s = q_[tail_ % kQueue];
    s.len = len;
    std::memcpy(s.b, p, len);
    ++tail_;
  }

  // The hub restarts by itself: its reports are off and it says so (the advertisement, then "reset
  // complete" on the executable channel).
  void reboot() {
    head_ = tail_ = 0;
    for (bool& e : enabled_) e = false;
    static const std::uint8_t adv[24] = {0x18, 0x81, 0x00, 0x01, 0x00, 0x01, 0x04, 0x00, 0x00, 0x00, 0x00, 0x80,
                                         0x06, 0x31, 0x2e, 0x30, 0x2e, 0x30, 0x00, 0x02, 0x02, 0x00, 0x01, 0x03};
    static const std::uint8_t rc[5] = {0x05, 0x80, 0x01, 0x01, 0x01};
    push(adv, sizeof adv);
    push(rc, sizeof rc);
  }

  void generate() {
    if (restart_.exchange(false)) reboot();
    const std::int64_t now = boot_ns();
    std::uint8_t p[320];
    std::size_t n = 4;
    p[2] = rover::bno08x::kChannelSensor;
    p[3] = 0;
    p[n++] = rover::bno08x::kReportTimebase;
    rover::bno08x::put_u32(p + n, 30);
    n += 4;
    bool any = false;
    for (std::uint8_t id = 0; id < 0x30; ++id) {
      if (!enabled_[id]) continue;
      while (next_ns_[id] <= now && n + 14 < sizeof p) {
        const std::uint8_t seq = seq_[id]++;
        p[n++] = id;
        p[n++] = seq;
        p[n++] = 3;  // accuracy high
        p[n++] = 0;  // delay
        // The game rotation vector (0, 0, 0, 1); the gyroscope at rest; the accelerometer's gravity.
        std::uint16_t v[4] = {0, 0, 0, 0};
        std::size_t values = 3;
        if (id == rover::bno08x::kReportGameRotationVector) {
          v[3] = 16384;
          values = 4;
        } else if (id == rover::bno08x::kReportAccelerometer) {
          v[2] = 2511;
        }
        for (std::size_t k = 0; k < values; ++k) {
          rover::bno08x::put_u16(p + n, v[k]);
          n += 2;
        }
        next_ns_[id] += static_cast<std::int64_t>(interval_us_[id]) * 1000;
        any = true;
      }
    }
    if (!any) return;
    p[0] = static_cast<std::uint8_t>(n & 0xff);
    p[1] = static_cast<std::uint8_t>(((n >> 8) & 0x7f) | 0x80);
    push(p, n);
  }

  std::atomic<bool> restart_{false};
  std::atomic<int> set_features_{0};
  Slot q_[kQueue] = {};
  std::size_t head_ = 0, tail_ = 0;
  bool enabled_[0x30] = {};
  std::int64_t next_ns_[0x30] = {};
  std::uint32_t interval_us_[0x30] = {};
  std::uint8_t seq_[0x30] = {};
};

// ---------------------------------------------------------------------------------------------
// The disks

// A recording writer whose frame() takes `slow_ns` (a disk that cannot keep up), or fails after
// `fail_after` frames.
class FaultyWriter {
 public:
  FaultyWriter(std::int64_t slow_ns, std::uint64_t fail_after) : slow_ns_(slow_ns), fail_after_(fail_after) {}
  bool open(const std::string& dir, std::string& err) { return w_.open(dir, err); }
  bool meta(const std::string& k, const std::string& v) { return w_.meta(k, v); }
  bool frame(const unsigned char* jpeg, std::size_t size, std::int64_t sensor, std::int64_t arrival) {
    if (slow_ns_ > 0) sleep_for_ns(slow_ns_);
    if (fail_after_ != 0 && frames_ >= fail_after_) {
      err_ = "the disk is full (fake)";
      return false;
    }
    ++frames_;
    return w_.frame(jpeg, size, sensor, arrival);
  }
  bool event(std::uint16_t kind, std::int64_t t, const void* p, std::uint32_t len) { return w_.event(kind, t, p, len); }
  bool flush() { return w_.flush(); }
  void close() { w_.close(); }
  std::uint64_t bytes_written() const { return w_.bytes_written(); }
  const std::string& error() const { return err_.empty() ? w_.error() : err_; }

 private:
  rover::RecordingWriter w_;
  std::int64_t slow_ns_;
  std::uint64_t fail_after_;
  std::uint64_t frames_ = 0;
  std::string err_;
};

// ---------------------------------------------------------------------------------------------
// The recording's place

std::string make_temp_dir() {
  ::mkdir("build", 0777);
  ::mkdir("build/test", 0777);
  char tmpl[] = "build/test/slam-rec.XXXXXX";
  const char* d = ::mkdtemp(tmpl);
  if (d == nullptr) {
    std::perror("mkdtemp");
    std::exit(1);
  }
  return d;
}

void remove_recording(const std::string& parent) {
  for (const char* f : {"frames.bin", "frames.idx", "events.bin", "meta.txt"}) ::unlink((parent + "/rec/" + f).c_str());
  ::rmdir((parent + "/rec").c_str());
  ::rmdir(parent.c_str());
}

// ---------------------------------------------------------------------------------------------
// The feeds

struct StateFeed {
  std::mutex mu;
  std::vector<std::pair<std::int64_t, std::string>> state, intent;
};

// Two threads, as zenoh's callbacks are: State every 10 ms, an Intent every 40 ms.
void feed_bus(BusIngest* ingest, StateFeed* feed, const std::atomic<bool>* quit) {
  std::thread a([=] {
    for (int k = 0; !quit->load(); ++k) {
      std::string p = "state:" + std::to_string(k);
      p.append(static_cast<std::size_t>(k % 200), static_cast<char>(k));
      const std::int64_t t = boot_ns();
      {
        std::lock_guard<std::mutex> l(feed->mu);
        feed->state.emplace_back(t, p);
      }
      ingest->on_message(kEvState, t, reinterpret_cast<const unsigned char*>(p.data()), p.size());
      usleep(10000);
    }
  });
  std::thread b([=] {
    for (int k = 0; !quit->load(); ++k) {
      const std::string p = "intent:" + std::to_string(k);
      const std::int64_t t = boot_ns();
      {
        std::lock_guard<std::mutex> l(feed->mu);
        feed->intent.emplace_back(t, p);
      }
      ingest->on_message(kEvIntent, t, reinterpret_cast<const unsigned char*>(p.data()), p.size());
      usleep(40000);
    }
  });
  a.join();
  b.join();
}

// ---------------------------------------------------------------------------------------------
// The tests

void end_to_end_test() {
  std::printf("end to end\n");
  FakeCamera camera(15000);
  FakeDecoder decoder;
  FakeImuBus imu;
  const std::string parent = make_temp_dir();
  const std::string dir = parent + "/rec";
  rover::RecordingWriter writer;
  std::string err;
  const bool opened = writer.open(dir, err);
  if (!opened) std::fprintf(stderr, "open: %s\n", err.c_str());
  check(opened, "the recording opens");

  Parts parts;
  check(parse_stream_url(camera.url(), &parts.url, &err), "the fake camera's URL");
  parts.decoder = &decoder;
  Slam<rover::RecordingWriter, FakeImuBus> slam(parts, &writer, &imu);
  StateFeed feed;
  std::atomic<bool> quit{false};
  std::thread feeder(feed_bus, &slam.ingest(), &feed, &quit);

  const std::int64_t t0 = boot_ns();
  slam.start();
  while (boot_ns() - t0 < 600000000) usleep(5000);
  imu.inject_restart();  // the hub restarts by itself
  while (boot_ns() - t0 < 1800000000) usleep(5000);
  quit.store(true);
  feeder.join();
  slam.stop();
  const Summary s = slam.summary();
  const double secs = static_cast<double>(boot_ns() - t0) / 1e9;
  KeyValues kv = summary_pairs(s, secs, writer.bytes_written());
  for (const auto& p : kv) writer.meta(p.first, p.second);
  writer.close();

  const std::vector<std::int64_t> sent = camera.sent();
  std::printf("  camera sent %zu frames; received %llu, written %llu; imu %llu samples; %llu restarts; state %zu, intents %zu\n",
              sent.size(), static_cast<unsigned long long>(s.frames_received), static_cast<unsigned long long>(s.rec_frames_written),
              static_cast<unsigned long long>(s.imu_samples), static_cast<unsigned long long>(s.imu_stats.unsolicited_resets), feed.state.size(),
              feed.intent.size());

  // Counts.
  check(s.frames_received >= 80, "frames arrived", static_cast<long long>(s.frames_received), 80);
  check(s.frames_received <= sent.size(), "no frame from nowhere");
  check(sent.size() - s.frames_received <= 2, "every frame sent was received, but those in flight at the stop",
        static_cast<long long>(s.frames_received), static_cast<long long>(sent.size()));
  check_eq(static_cast<long long>(s.rec_frames_written), static_cast<long long>(s.frames_received), "every frame received was written");
  check_eq(static_cast<long long>(s.frames_dropped_recorder), 0, "none dropped by the recorder's queue");
  check_eq(static_cast<long long>(s.frames_dropped_core), 0, "none dropped by the core's queue");
  check_eq(static_cast<long long>(s.frames_decoded), static_cast<long long>(s.frames_received), "every frame decoded");
  check_eq(static_cast<long long>(s.core_frames_taken), static_cast<long long>(s.frames_received), "every frame reached the core");
  check_eq(static_cast<long long>(s.core.frames.count), static_cast<long long>(s.frames_received), "the library counted every frame");
  check_eq(static_cast<long long>(s.core.frames.backwards), 0, "frame times never went back");
  check_eq(static_cast<long long>(s.stream_connects), 1, "one connection");
  check(!s.rec_failed, "the recorder did not fail");
  check_eq(static_cast<long long>(s.bus_received), static_cast<long long>(feed.state.size()) + static_cast<long long>(feed.intent.size()),
           "every bus message was ingested");
  check_eq(static_cast<long long>(s.bus_dropped_recorder), 0, "none dropped on the bus");
  check_eq(static_cast<long long>(s.rec_bus_written), static_cast<long long>(s.bus_received), "every bus message written");
  check_eq(static_cast<long long>(s.core.bus.count), static_cast<long long>(s.bus_received), "the library counted every bus message");
  check_eq(static_cast<long long>(s.imu_dropped_recorder), 0, "none dropped on the IMU");
  check_eq(static_cast<long long>(s.rec_imu_written), static_cast<long long>(s.imu_samples), "every IMU sample written");
  check(s.imu_samples > 300u, "IMU samples arrived", static_cast<long long>(s.imu_samples), 300);
  check(slam.imu_presence().ever_seen() && s.imu_reports == s.imu_samples, "each sample made the IMU 'present'");
  check(kv_has(summary_pairs(s, 1.0, 0), "imu", "yes: answering"), "and the summary says the IMU answered");
  check_eq(static_cast<long long>(s.imu_stats.unsolicited_resets), 1, "the driver saw the hub restart once");
  check_eq(static_cast<long long>(s.rec_imu_restarts_written), 1, "and a restart event was written");
  check_eq(static_cast<long long>(s.core.imu_restarts), 1, "and the library was told");
  check(imu.set_features_seen() >= 6, "the driver set the three reports twice", imu.set_features_seen(), 6);

  // Read back.
  rover::RecordingReader rd;
  check(rd.open(dir, err), "the recording reads back");
  check_eq(static_cast<long long>(rd.truncated()), 0, "nothing truncated");
  check(rd.meta("format") == "1" && rd.meta("frames_received") == std::to_string(s.frames_received), "meta holds the counts");
  rover::Item it;
  std::size_t nframes = 0, nstate = 0, nintent = 0, nimu = 0, nrestart = 0;
  std::int64_t last_t = -1;
  bool ordered = true, frames_exact = true, state_exact = true, intent_exact = true, imu_ok = true;
  std::uint8_t last_seq[0x30] = {};
  bool have_seq[0x30] = {};
  bool saw_restart = false;
  std::uint64_t imu_gaps_in_sequence = 0;
  std::int64_t restart_t = 0;
  while (rd.next(it)) {
    if (it.boot_ns < last_t) ordered = false;
    last_t = it.boot_ns;
    if (it.is_frame) {
      if (nframes < sent.size()) {
        const std::string want = jpeg_of(nframes);
        frames_exact = frames_exact && it.size == want.size() && std::memcmp(it.data, want.data(), it.size) == 0 &&
                       it.boot_ns == sent[nframes] && it.arrival_ns >= it.boot_ns;
      } else {
        frames_exact = false;
      }
      ++nframes;
      continue;
    }
    if (it.kind == kEvState) {
      if (nstate < feed.state.size()) {
        const auto& w = feed.state[nstate];
        state_exact = state_exact && it.boot_ns == w.first && it.size == w.second.size() && std::memcmp(it.data, w.second.data(), it.size) == 0;
      } else {
        state_exact = false;
      }
      ++nstate;
    } else if (it.kind == kEvIntent) {
      if (nintent < feed.intent.size()) {
        const auto& w = feed.intent[nintent];
        intent_exact = intent_exact && it.boot_ns == w.first && it.size == w.second.size() && std::memcmp(it.data, w.second.data(), it.size) == 0;
      } else {
        intent_exact = false;
      }
      ++nintent;
    } else if (it.kind == kEvImu) {
      ImuMsg m;
      if (!decode_imu(it.boot_ns, it.data, it.size, &m)) {
        imu_ok = false;
        continue;
      }
      ++nimu;
      const bool grv = m.report_id == rover::bno08x::kReportGameRotationVector;
      const bool accel = m.report_id == rover::bno08x::kReportAccelerometer;
      const bool gyro = m.report_id == rover::bno08x::kReportGyroscope;
      imu_ok = imu_ok && (grv || accel || gyro) && m.accuracy == 3 && m.packet_ns >= m.t_ns;
      if (grv) imu_ok = imu_ok && m.count == 4 && m.raw[0] == 0 && m.raw[1] == 0 && m.raw[2] == 0 && m.raw[3] == 16384 && m.v[3] == 1.0f;
      if (accel) imu_ok = imu_ok && m.count == 3 && m.raw[0] == 0 && m.raw[1] == 0 && m.raw[2] == 2511;
      if (gyro) imu_ok = imu_ok && m.count == 3 && m.raw[0] == 0 && m.raw[1] == 0 && m.raw[2] == 0;
      if (have_seq[m.report_id]) {
        const std::uint8_t jump = static_cast<std::uint8_t>(m.sequence - static_cast<std::uint8_t>(last_seq[m.report_id] + 1));
        if (jump != 0 && !saw_restart) ++imu_gaps_in_sequence;
      }
      have_seq[m.report_id] = true;
      last_seq[m.report_id] = m.sequence;
    } else if (it.kind == kEvImuRestart) {
      ++nrestart;
      saw_restart = true;
      restart_t = it.boot_ns;
      imu_ok = imu_ok && it.size == kImuRestartPayload && it.data[0] == 2 && rover::slam::wire::get32(it.data + 8) == 1;
    }
  }
  check(ordered, "items read back in boot-clock order");
  check_eq(static_cast<long long>(nframes), static_cast<long long>(s.rec_frames_written), "frames read back");
  check(frames_exact, "every frame is exactly what the camera sent, with its sensor time");
  check_eq(static_cast<long long>(nstate), static_cast<long long>(feed.state.size()), "State messages read back");
  check(state_exact, "every State message is exactly what was fed, with its arrival time");
  check_eq(static_cast<long long>(nintent), static_cast<long long>(feed.intent.size()), "commands read back");
  check(intent_exact, "every command is exactly what was fed");
  check_eq(static_cast<long long>(nimu), static_cast<long long>(s.rec_imu_written), "IMU samples read back");
  check(imu_ok, "every IMU sample is the fake's, with a restart event in order");
  check_eq(static_cast<long long>(nrestart), 1, "one restart event read back");
  check_eq(static_cast<long long>(imu_gaps_in_sequence), 0, "no IMU sequence gap before the restart");
  check(restart_t > t0 + 500000000 && restart_t < t0 + 1500000000, "the restart event is where it happened");

  // slam-info over the same recording.
  RecordingInfo info;
  check(analyze_recording(dir, &info, &err), "slam-info reads the recording");
  check_eq(static_cast<long long>(info.frames.count), static_cast<long long>(s.rec_frames_written), "slam-info: frames");
  check(info.frames.rate_hz() > 40 && info.frames.rate_hz() < 90, "slam-info: the frame rate is the camera's", static_cast<long long>(info.frames.rate_hz()), 66);
  check(info.frames.max_gap_ns > 0 && info.frames.max_gap_ns < 300000000, "slam-info: the largest frame gap is small");
  check_eq(static_cast<long long>(info.state.count), static_cast<long long>(feed.state.size()), "slam-info: State messages");
  check_eq(static_cast<long long>(info.intent.count), static_cast<long long>(feed.intent.size()), "slam-info: commands");
  check_eq(static_cast<long long>(info.imu_restart_events), 1, "slam-info: IMU restarts");
  check_eq(static_cast<long long>(info.imu_unsolicited_restarts), 1, "slam-info: of which the hub's own");
  // The recording's meta.txt and slam-info count the same restarts (they once said 0 and 1 for a hub
  // that restarted by itself: meta.txt counted only the reader's own restarts).
  check(rd.meta("imu_restarts") == std::to_string(info.imu_restart_events), "meta.txt and slam-info agree on the IMU restarts");
  check(rd.meta("imu_restarts_by_reader") == "0" && rd.meta("imu_unsolicited_resets") == "1",
        "and meta.txt says how many the reader made and how many the hub made itself");
  for (int k = 0; k < kInfoImuReports; ++k) {
    check(info.imu[k].t.count > 100, "slam-info: samples of each report", static_cast<long long>(info.imu[k].t.count), 100);
    check(info.imu[k].t.rate_hz() > 80 && info.imu[k].t.rate_hz() <= 101, "slam-info: each report near 100 Hz", static_cast<long long>(info.imu[k].t.rate_hz()), 100);
    // The gap of the restart: the hub is silent while it comes back, so the largest gap is over one interval.
    check(info.imu[k].t.max_gap_ns > 12000000, "slam-info: the restart shows as a gap", info.imu[k].t.max_gap_ns, 12000000);
  }
  check(info.file_bytes > 0 && info.truncated == 0, "slam-info: sizes");
  std::FILE* out = std::tmpfile();
  print_info(out, info);
  std::fseek(out, 0, SEEK_SET);
  char text[8192] = {};
  const std::size_t got = std::fread(text, 1, sizeof text - 1, out);
  std::fclose(out);
  text[got] = '\0';
  check(std::strstr(text, "frames") != nullptr && std::strstr(text, "gyro") != nullptr && std::strstr(text, "restarts 1") != nullptr &&
            std::strstr(text, "MB a minute") != nullptr,
        "slam-info prints the frames, the IMU, the restarts and the size per minute");
  std::fputs(text, stdout);
  remove_recording(parent);
}

// rover-bot#240 gap 7: frames that are not live are not used. A camera whose first frames are 2 s old on arrival (stale) and which sends every
// 7th frame twice (repeated): neither reaches the recorder or the core, each is counted, the recording holds exactly the live frames in order,
// and the camera is "on" with the counts in the summary and the meta.
void camera_gate_test() {
  std::printf("camera: stale and repeated frames\n");
  FakeCamera camera(15000, true);
  FakeDecoder decoder;
  const std::string parent = make_temp_dir();
  const std::string dir = parent + "/rec";
  rover::RecordingWriter writer;
  std::string err;
  check(writer.open(dir, err), "camera gate: the recording opens");
  Parts parts;
  check(parse_stream_url(camera.url(), &parts.url, &err), "camera gate: the fake camera's URL");
  parts.decoder = &decoder;
  Slam<rover::RecordingWriter, FakeImuBus> slam(parts, &writer, nullptr);
  const std::int64_t t0 = boot_ns();
  slam.start();
  while (boot_ns() - t0 < 1200000000) usleep(5000);
  slam.stop();
  const Summary s = slam.summary();
  KeyValues kv = summary_pairs(s, static_cast<double>(boot_ns() - t0) / 1e9, writer.bytes_written());
  for (const auto& p : kv) writer.meta(p.first, p.second);
  writer.close();

  const std::vector<std::int64_t> sent = camera.sent();
  const std::vector<std::uint64_t> live_k = camera.live_k();
  const long long stale = camera.stale_sent(), repeats = camera.repeats_sent();
  std::printf("  camera sent %zu live, %lld stale, %lld repeated; received %llu, stale %llu, repeated %llu, written %llu; %s\n", sent.size(), stale, repeats,
              static_cast<unsigned long long>(s.frames_received), static_cast<unsigned long long>(s.frames_stale),
              static_cast<unsigned long long>(s.frames_repeated), static_cast<unsigned long long>(s.rec_frames_written), s.camera_words);
  check(sent.size() >= 40, "camera gate: live frames came", static_cast<long long>(sent.size()), 40);
  check_eq(static_cast<long long>(s.frames_stale), FakeCamera::kStaleFirst, "camera gate: every stale frame was found stale");
  check(static_cast<long long>(s.frames_repeated) <= repeats && static_cast<long long>(s.frames_repeated) >= repeats - 1 && repeats >= 5,
        "camera gate: every repeat was found (but one in flight at the stop)", static_cast<long long>(s.frames_repeated), repeats);
  check_eq(static_cast<long long>(s.rec_frames_written), static_cast<long long>(s.frames_received - s.frames_stale - s.frames_repeated),
           "camera gate: only the live frames were recorded");
  check_eq(static_cast<long long>(s.core_frames_taken), static_cast<long long>(s.rec_frames_written), "camera gate: and only they reached the core");
  check_eq(static_cast<long long>(s.core.frames.backwards), 0, "camera gate: the core's frame times never went back");
  check(slam.camera_presence().live() == s.rec_frames_written && slam.camera_presence().stale() == static_cast<std::uint64_t>(FakeCamera::kStaleFirst),
        "camera gate: the presence counted them");
  check(std::strstr(s.camera_words, "camera on (") != nullptr && std::strstr(s.camera_words, "10 stale") != nullptr,
        "camera gate: the camera is on at the end, with the stale count");

  rover::RecordingReader rd;
  check(rd.open(dir, err), "camera gate: the recording reads back");
  check(rd.meta("frames_stale") == "10" && rd.meta("frames_repeated") == std::to_string(s.frames_repeated) &&
            rd.meta("camera_state").compare(0, 10, "camera on ") == 0,
        "camera gate: the meta says how many were stale and repeated, and the camera's state");
  rover::Item it;
  std::size_t n = 0;
  bool exact = true;
  while (rd.next(it)) {
    if (!it.is_frame) continue;
    if (n < sent.size()) {
      const std::string want = jpeg_of(live_k[n]);
      exact = exact && it.size == want.size() && std::memcmp(it.data, want.data(), it.size) == 0 && it.boot_ns == sent[n];
    } else {
      exact = false;
    }
    ++n;
  }
  check_eq(static_cast<long long>(n), static_cast<long long>(s.rec_frames_written), "camera gate: frames read back");
  check(exact, "camera gate: they are the live frames, in order, each once, with its sensor time");
  remove_recording(parent);
}

// A disk that takes 100 ms for a frame while the camera sends one every 20 ms: the recorder's queue
// (8 slots here) fills, frames are dropped and counted, and the frame thread never waits for the disk.
void slow_disk_test() {
  std::printf("slow disk\n");
  FakeCamera camera(20000);
  FakeDecoder decoder;
  FakeImuBus imu;
  const std::string parent = make_temp_dir();
  const std::string dir = parent + "/rec";
  FaultyWriter writer(100000000, 0);
  std::string err;
  const bool opened = writer.open(dir, err);
  if (!opened) std::fprintf(stderr, "open: %s\n", err.c_str());
  check(opened, "the recording opens");
  Parts parts;
  check(parse_stream_url(camera.url(), &parts.url, &err), "URL");
  parts.decoder = &decoder;
  parts.cap.rec_frames = 8;
  Slam<FaultyWriter, FakeImuBus> slam(parts, &writer, &imu);
  const std::int64_t t0 = boot_ns();
  slam.start();
  while (boot_ns() - t0 < 2500000000LL) usleep(5000);
  slam.stop();
  const Summary s = slam.summary();
  writer.close();
  std::printf("  received %llu, written %llu, dropped %llu, queue high water %llu, longest wait between frames %.1f ms, max write %.0f ms\n",
              static_cast<unsigned long long>(s.frames_received), static_cast<unsigned long long>(s.rec_frames_written),
              static_cast<unsigned long long>(s.frames_dropped_recorder), static_cast<unsigned long long>(s.rec_frames_high_water),
              static_cast<double>(decoder.max_gap_ns()) / 1e6, static_cast<double>(s.rec_max_write_ns) / 1e6);
  check(s.frames_received > 80, "the camera's frames kept arriving", static_cast<long long>(s.frames_received), 80);
  check(s.frames_dropped_recorder > 40, "frames were dropped by the full queue", static_cast<long long>(s.frames_dropped_recorder), 40);
  check_eq(static_cast<long long>(s.rec_frames_written) + static_cast<long long>(s.frames_dropped_recorder),
           static_cast<long long>(s.frames_received),
           "every frame was either written or counted as dropped");
  check_eq(static_cast<long long>(s.rec_frames_high_water), 8, "the queue was full");
  check(s.rec_frames_written >= 5 && s.rec_frames_written < s.frames_received / 2, "the disk wrote what it could", static_cast<long long>(s.rec_frames_written), 5);
  // The frame thread is never held up by the disk: its decode calls come at the camera's period
  // (20 ms), not the disk's (100 ms): a thread that waited for each write would average 100 ms.
  check(decoder.mean_gap_ns() < 45000000, "the frame thread never waited for the disk", decoder.mean_gap_ns(), 45000000);
  check(decoder.max_gap_ns() < 500000000, "and was never stuck", decoder.max_gap_ns(), 500000000);
  check_eq(static_cast<long long>(s.frames_decoded), static_cast<long long>(s.frames_received), "every frame decoded, the core unaffected");
  check_eq(static_cast<long long>(s.core_frames_taken), static_cast<long long>(s.frames_received), "every frame reached the core");
  check(s.rec_max_write_ns >= 90000000, "the recorder did see the slow disk", s.rec_max_write_ns, 90000000);
  check(s.rec_slow_writes > 0, "slow writes counted");
  // And what was written is a clean subsequence of what was sent, in order.
  rover::RecordingReader rd;
  check(rd.open(dir, err), "the recording reads back");
  const std::vector<std::int64_t> sent = camera.sent();
  rover::Item it;
  std::size_t n = 0, pos = 0;
  bool subsequence = true;
  while (rd.next(it)) {
    if (!it.is_frame) continue;
    ++n;
    while (pos < sent.size() && sent[pos] != it.boot_ns) ++pos;
    if (pos == sent.size()) {
      subsequence = false;
      break;
    }
    const std::string want = jpeg_of(pos);
    subsequence = subsequence && it.size == want.size() && std::memcmp(it.data, want.data(), it.size) == 0;
  }
  check(subsequence, "the frames written are exactly frames the camera sent, in order");
  check_eq(static_cast<long long>(n), static_cast<long long>(s.rec_frames_written), "frames read back");
  remove_recording(parent);
}

// A disk that fails after 10 frames: the recording is declared failed, nothing waits, the producers go on.
void failing_disk_test() {
  std::printf("failing disk\n");
  FakeCamera camera(10000);
  FakeDecoder decoder;
  FakeImuBus imu;
  const std::string parent = make_temp_dir();
  FaultyWriter writer(0, 10);
  std::string err;
  check(writer.open(parent + "/rec", err), "the recording opens");
  Parts parts;
  check(parse_stream_url(camera.url(), &parts.url, &err), "URL");
  parts.decoder = &decoder;
  Slam<FaultyWriter, FakeImuBus> slam(parts, &writer, &imu);
  const std::int64_t t0 = boot_ns();
  slam.start();
  while (boot_ns() - t0 < 1200000000) usleep(5000);
  slam.stop();
  const Summary s = slam.summary();
  writer.close();
  check(s.rec_failed, "the recorder reports the failure");
  check_eq(static_cast<long long>(s.rec_frames_written), 10, "the frames written before the failure");
  check(s.rec_lost_to_failure > 20, "what came after is counted as lost", static_cast<long long>(s.rec_lost_to_failure), 20);
  check(s.frames_received > 60, "the camera was still read", static_cast<long long>(s.frames_received), 60);
  check_eq(static_cast<long long>(s.frames_dropped_recorder), 0, "the recorder kept draining, so the queue never overflowed");
  check(writer.error().find("disk is full") != std::string::npos, "the error says why");
  remove_recording(parent);
}

// ---------------------------------------------------------------------------------------------
// The time-of-flight sensor's reader thread (tof_read_loop.hpp, rover-bot#228): a fake source on the real clock

class FakeTofSource final : public TofSource {
 public:
  explicit FakeTofSource(bool hang_in_start) : hang_(hang_in_start) {}
  std::int64_t now_ns() override { return boot_ns(); }
  void sleep_until(std::int64_t t_ns) override { sleep_until_boot(t_ns); }
  std::int64_t step(const std::function<void(const TofFrame&)>& on_frame) override {
    if (hang_) {  // a start that would take seconds (the firmware upload): it ends only when the bus refuses, at the cancel
      while (cancel_ == nullptr || !cancel_->load()) usleep(1000);
      ++cancelled_steps_;
      return boot_ns();
    }
    const std::int64_t now = boot_ns();
    if (next_ == 0) next_ = now;
    if (now >= next_) {
      TofFrame f;
      f.boot_ns = static_cast<std::uint64_t>(now);
      for (std::size_t i = 0; i < 64; ++i) {
        f.range_mm[i] = static_cast<std::uint16_t>(1000 + sent_ + i);
        f.valid[i] = 1;
        f.status[i] = 5;
      }
      sent_times_.push_back(now);
      ++sent_;
      on_frame(f);
      next_ += 20000000;  // 50 Hz
    }
    return next_;
  }
  TofReaderCounts counts() const override {
    TofReaderCounts c;
    c.running = !hang_;
    c.attempts = 1;
    c.frames = sent_;
    return c;
  }
  void set_cancel(const std::atomic<bool>* flag) override { cancel_ = flag; }
  bool shutdown() override {
    ++shutdowns_;
    return true;
  }
  std::string describe() const override { return "a fake sensor"; }

  const std::vector<std::int64_t>& sent_times() const { return sent_times_; }
  int shutdowns() const { return shutdowns_; }
  int cancelled_steps() const { return cancelled_steps_; }

 private:
  bool hang_;
  const std::atomic<bool>* cancel_ = nullptr;
  std::int64_t next_ = 0;
  std::uint64_t sent_ = 0;
  std::vector<std::int64_t> sent_times_;
  int shutdowns_ = 0;
  int cancelled_steps_ = 0;
};

// The reader's frames reach the recorder (and so the record on the bus, which the console reads) with no time-of-flight map: push_tof
// records first, whatever the map does with the frame. Each frame read back is the one sent, at its time; the map took none.
// `flip_cols`: the mount's orientation (slam_tof_flip_cols, rover-bot#240): the frame the sensor gave is mirrored left to right where it enters, so the
// event in the recording (which the console and the map read) is the scene's.
void tof_reader_test(bool flip_cols = false) {
  std::printf("time-of-flight reader, no time-of-flight map%s\n", flip_cols ? ", columns flipped" : "");
  FakeCamera camera(20000);
  FakeDecoder decoder;
  const std::string parent = make_temp_dir();
  const std::string dir = parent + "/rec";
  rover::RecordingWriter writer;
  std::string err;
  check(writer.open(dir, err), "the recording opens");
  Parts parts;
  check(parse_stream_url(camera.url(), &parts.url, &err), "URL");
  parts.decoder = &decoder;
  parts.tof_flip_cols = flip_cols;
  FakeTofSource src(false);
  std::vector<std::string> log;
  TofLoopConfig lc;
  lc.start_delay_ns = 100000000;
  TofReadLoop loop(&src, lc, [&log](const std::string& l) { log.push_back(l); });
  Slam<rover::RecordingWriter, FakeImuBus> slam(parts, &writer, nullptr);
  slam.set_tof_reader(&loop);
  const std::int64_t t0 = boot_ns();
  slam.start();
  while (boot_ns() - t0 < 1000000000) usleep(5000);
  slam.stop();
  writer.close();
  const std::vector<std::int64_t>& sent = src.sent_times();
  check(sent.size() >= 30, "the reader ran on its thread at the source's rate", static_cast<long long>(sent.size()), 45);
  check(sent.empty() || sent[0] >= t0 + 100000000, "the first start waited the start delay");
  check_eq(static_cast<long long>(loop.delivered()), static_cast<long long>(sent.size()), "every frame went to push_tof");
  check_eq(static_cast<long long>(slam.tof_frames()), static_cast<long long>(sent.size()), "push_tof counted every frame");
  check_eq(static_cast<long long>(slam.tof_frames_dropped()), 0, "no map queue, nothing dropped there");
  check_eq(static_cast<long long>(slam.tof_frames_dropped_recorder()), 0, "none dropped on the way to the recorder");
  check(slam.map_worker() == nullptr, "no map");
  check_eq(src.shutdowns(), 1, "at the stop the reader stopped the sensor's ranging");
  check(slam.tof_presence().expected() && slam.tof_presence().frames() == sent.size(), "the sensor's presence counted every ranging frame");
  check(std::strstr(slam.summary().tof_words, "ToF on (") != nullptr, "and says 'on' only now that frames arrived");
  check(!log.empty() && log.front().find("reading a fake sensor") != std::string::npos, "the log names the sensor");
  check(!log.empty() && log.back().find("frames ") != std::string::npos, "the log ends with the counts");

  rover::RecordingReader rd;
  check(rd.open(dir, err), "the recording reads back");
  rover::Item it;
  std::size_t n = 0;
  bool exact = true;
  while (rd.next(it)) {
    if (it.is_frame || it.kind != kEvTof) continue;
    TofFrame f;
    const bool ok = decode_tof(it.boot_ns, it.data, it.size, &f);
    // sent: zone i (row i / 8, column i % 8) = 1000 + n + i. Flipped columns: the zone read at column c is the one sent at column 7 - c.
    const std::size_t at0 = flip_cols ? 7 : 0, at7 = flip_cols ? 0 : 7, at56 = flip_cols ? 63 : 56, at63 = flip_cols ? 56 : 63;
    exact = exact && ok && n < sent.size() && it.boot_ns == sent[n] && f.side == 8 && f.range_mm[0] == 1000 + n + at0 && f.range_mm[7] == 1000 + n + at7 &&
            f.range_mm[56] == 1000 + n + at56 && f.range_mm[63] == 1000 + n + at63 && f.valid[5] == 1;
    ++n;
  }
  check_eq(static_cast<long long>(n), static_cast<long long>(sent.size()), "a kEvTof event per frame read back");
  check(exact, "each event is the frame sent, at its time");
  remove_recording(parent);
}

// A reader inside a start that would take seconds (the sensor's firmware upload) does not hold roverslam's stop: the bus refuses at the
// stop flag, the step returns, and the stop ends in well under a second. The sensor never ranged, so no stop command is sent.
void tof_reader_stop_test() {
  std::printf("time-of-flight reader, stopped inside a start\n");
  FakeCamera camera(20000);
  FakeDecoder decoder;
  Parts parts;
  std::string err;
  check(parse_stream_url(camera.url(), &parts.url, &err), "URL");
  parts.decoder = &decoder;
  FakeTofSource src(true);
  TofLoopConfig lc;
  lc.start_delay_ns = 0;
  TofReadLoop loop(&src, lc, nullptr);
  Slam<rover::RecordingWriter, FakeImuBus> slam(parts, nullptr, nullptr);
  slam.set_tof_reader(&loop);
  slam.start();
  usleep(300000);
  const std::int64_t t_stop = boot_ns();
  slam.stop();
  const std::int64_t took = boot_ns() - t_stop;
  check(took < 500000000, "the stop does not wait for the start", took / 1000000, 500);
  check_eq(src.cancelled_steps(), 1, "the start ended at the cancel");
  check_eq(src.shutdowns(), 0, "a sensor that never ranged is sent no stop");
  check_eq(static_cast<long long>(slam.tof_frames()), 0, "no frame");
  check(slam.tof_presence().expected() && slam.tof_presence().state(boot_ns(), 1000000000) == TofPresence::State::kAbsent,
        "a reader that never gave a frame: the sensor is ABSENT (the node opened and the start never ranged), not on");
  check(std::strstr(slam.summary().tof_words, "ToF absent: no ranging frame yet (starts 1") != nullptr, "and the summary says so, with the starts");
}

// ---------------------------------------------------------------------------------------------
// A bus that hangs (rover-bot#240): the IMU's bus call and the time-of-flight reader's step block for ever, as an I2C transaction on a bus whose
// line is held low does in the kernel (out of reach of the stop flag). stop() must still return, inside the join deadline, with the map's and the
// recording's work done, and say so; the thread is left behind, and the object it returns into is leaked on purpose (never destroyed).

class HangingImuBus {
 public:
  std::int64_t now_ns() { return boot_ns(); }
  void sleep_until(std::int64_t t) { sleep_until_boot(t); }
  rover::bno08x::ReadResult read_packet(std::uint8_t*, std::size_t) {
    entered_.store(true);
    std::unique_lock<std::mutex> lk(mu_);
    cv_.wait(lk, [this] { return released_; });  // the kernel does not return
    rover::bno08x::ReadResult r;
    r.time_ns = boot_ns();
    r.status = rover::bno08x::IoStatus::kNone;
    return r;
  }
  bool write_packet(const std::uint8_t*, std::size_t) { return true; }
  bool entered() const { return entered_.load(); }
  void release() {
    std::lock_guard<std::mutex> lk(mu_);
    released_ = true;
    cv_.notify_all();
  }

 private:
  std::atomic<bool> entered_{false};
  std::mutex mu_;
  std::condition_variable cv_;
  bool released_ = false;
};

class StuckTofSource final : public TofSource {
 public:
  std::int64_t now_ns() override { return boot_ns(); }
  void sleep_until(std::int64_t t_ns) override { sleep_until_boot(t_ns); }
  std::int64_t step(const std::function<void(const TofFrame&)>&) override {
    entered_.store(true);
    std::unique_lock<std::mutex> lk(mu_);
    cv_.wait(lk, [this] { return released_; });  // ignores the cancel flag: it is inside the kernel
    return boot_ns();
  }
  TofReaderCounts counts() const override { return TofReaderCounts(); }
  void set_cancel(const std::atomic<bool>*) override {}
  bool shutdown() override { return true; }
  std::string describe() const override { return "a stuck sensor"; }
  bool entered() const { return entered_.load(); }
  void release() {
    std::lock_guard<std::mutex> lk(mu_);
    released_ = true;
    cv_.notify_all();
  }

 private:
  std::atomic<bool> entered_{false};
  std::mutex mu_;
  std::condition_variable cv_;
  bool released_ = false;
};

void* volatile g_leaked_on_purpose = nullptr;  // (volatile: the store stays, so the object is reachable at exit and not a leak to the sanitizer)
void* volatile g_probe_bus = nullptr;

void hung_bus_stop_test() {
  std::printf("a hung I2C bus does not hang the stop\n");
  FakeCamera camera(15000);
  FakeDecoder decoder;
  HangingImuBus imu;
  StuckTofSource src;
  TofLoopConfig lc;
  lc.start_delay_ns = 0;
  TofReadLoop loop(&src, lc, nullptr);
  const std::string parent = make_temp_dir();
  const std::string dir = parent + "/rec";
  rover::RecordingWriter writer;
  std::string err;
  check(writer.open(dir, err), "the recording opens");
  Parts parts;
  check(parse_stream_url(camera.url(), &parts.url, &err), "URL");
  parts.decoder = &decoder;
  parts.bus_join_ns = 400000000;  // (the service's default is 4 s)
  // Never destroyed: the stuck threads return into it when the "kernel" lets go.
  auto* slam = new Slam<rover::RecordingWriter, HangingImuBus>(parts, &writer, &imu);
  g_leaked_on_purpose = slam;
  slam->set_tof_reader(&loop);
  slam->start();
  const std::int64_t t0 = boot_ns();
  while ((!imu.entered() || !src.entered()) && boot_ns() - t0 < 3000000000) usleep(2000);
  check(imu.entered() && src.entered(), "both bus threads are inside their blocked calls");
  while (boot_ns() - t0 < 700000000) usleep(5000);  // some frames
  const std::int64_t t_stop = boot_ns();
  slam->stop();
  const std::int64_t took = boot_ns() - t_stop;
  check(took < 1500000000, "stop() returns within the join deadline (0.4 s) and a little more, though both bus calls never return", took / 1000000, 1500);
  check(took >= 350000000, "... and it did wait the deadline for them first", took / 1000000, 400);
  check_eq(slam->abandoned_threads(), 2, "both bus threads were left behind, and counted");
  const Summary s = slam->summary();
  check_eq(static_cast<long long>(s.bus_threads_abandoned), 2, "the summary says so");
  check(s.frames_received >= 20, "frames were received", static_cast<long long>(s.frames_received), 20);
  check_eq(static_cast<long long>(s.rec_frames_written), static_cast<long long>(s.frames_received), "every frame received was written before the close");
  KeyValues kv = summary_pairs(s, 1.0, writer.bytes_written());
  for (const auto& p : kv) writer.meta(p.first, p.second);
  writer.close();  // (the recording is closed properly)
  rover::RecordingReader rd;
  check(rd.open(dir, err), "the recording reads back");
  check_eq(static_cast<long long>(rd.truncated()), 0, "nothing truncated");
  check(rd.meta("bus_threads_abandoned") == "2", "meta.txt says two bus threads were left behind");
  check(rd.meta("imu").compare(0, 6, "absent") == 0, "and the IMU, which never answered, is not 'yes'");
  rover::Item it;
  std::size_t nframes = 0;
  while (rd.next(it))
    if (it.is_frame) ++nframes;
  check_eq(static_cast<long long>(nframes), static_cast<long long>(s.rec_frames_written), "every written frame reads back");
  imu.release();  // the kernel lets go: the threads return into the (leaked, still valid) object and end
  src.release();
  usleep(150000);
  remove_recording(parent);
}

class SilentImuBus {
 public:
  std::int64_t now_ns() { return boot_ns(); }
  void sleep_until(std::int64_t t) { sleep_until_boot(t); }
  rover::bno08x::ReadResult read_packet(std::uint8_t*, std::size_t) {
    rover::bno08x::ReadResult r;
    r.time_ns = boot_ns();
    r.status = rover::bno08x::IoStatus::kNone;  // the device node is there; nothing comes back
    return r;
  }
  bool write_packet(const std::uint8_t*, std::size_t) { return true; }
};

// A bus whose clock line is held low: every transaction comes back, failed, after 0.6 s (0.8 s on the rover).
class HeldImuBus {
 public:
  std::int64_t now_ns() { return boot_ns(); }
  void sleep_until(std::int64_t t) { sleep_until_boot(t); }
  rover::bno08x::ReadResult read_packet(std::uint8_t*, std::size_t) {
    usleep(600000);
    rover::bno08x::ReadResult r;
    r.time_ns = boot_ns();
    r.status = rover::bno08x::IoStatus::kError;
    return r;
  }
  bool write_packet(const std::uint8_t*, std::size_t) {
    usleep(600000);
    return false;
  }
};

// "Present" is the device ANSWERING (imu_probe.hpp): a bus that answers, one that is silent, one that never returns (the helper is left behind).
void imu_probe_test() {
  std::printf("the IMU probe: answered, silent, hung\n");
  rover::bno08x::Config cfg;
  cfg.game_rotation_us = cfg.gyro_us = cfg.accel_us = 10000;
  cfg.poll_ns = 10000000;
  {
    FakeImuBus bus;
    check(probe_imu(&bus, cfg, 1500000000, 3000000000) == ProbeResult::kAnswered, "a hub that reports is answering");
  }
  {
    SilentImuBus bus;
    const std::int64_t t0 = boot_ns();
    check(probe_imu(&bus, cfg, 300000000, 3000000000) == ProbeResult::kSilent, "a device that opens and says nothing is silent");
    check(boot_ns() - t0 < 1500000000, "and the probe took about its listening time", (boot_ns() - t0) / 1000000, 300);
  }
  {
    HeldImuBus bus;
    check(probe_imu(&bus, cfg, 1000000000, 10000000000) == ProbeResult::kHung, "a bus that takes 0.6 s to fail each transaction is hung, before the deadline");
  }
  {
    auto* bus = new HangingImuBus;  // (leaked: the helper is still inside it)
    g_probe_bus = bus;
    const std::int64_t t0 = boot_ns();
    check(probe_imu(bus, cfg, 300000000, 600000000) == ProbeResult::kHung, "a bus whose call never returns is hung, at the deadline");
    const std::int64_t took = boot_ns() - t0;
    check(took >= 550000000 && took < 2000000000, "and the start was held no longer than the deadline", took / 1000000, 600);
    bus->release();
    usleep(400000);
  }
}

void* volatile g_sim_bus = nullptr;
void* volatile g_sim_bus_hung = nullptr;

// The twin's hanging IMU bus (roverslam --sim-imu-hang, sim_imu_bus.hpp): a simulated hub on the boot clock that answers before its hang time, and a
// bus whose every call blocks from then on. And what the summary says of an IMU whose bus hung during the run, or that was silent at the stop.
void sim_imu_bus_test() {
  std::printf("the twin's hanging IMU bus; the summary of an IMU that went quiet\n");
  rover::bno08x::Config cfg;
  cfg.game_rotation_us = cfg.gyro_us = cfg.accel_us = 10000;
  cfg.poll_ns = 4000000;
  {
    auto* bus = new SimImuBus;  // (leaked: a helper may be inside it if the probe did not answer in time)
    g_sim_bus = bus;
    check(probe_imu(bus, cfg, 1500000000, 2500000000) == ProbeResult::kAnswered, "with no hang time set the simulated hub answers the probe");
    check(bus->blocked() == 0, "and nothing blocked");
    bus->hang_at(boot_ns() + 3000000000);
    check(probe_imu(bus, cfg, 1500000000, 2500000000) == ProbeResult::kAnswered, "and before the time that is set");
  }
  {
    auto* bus = new SimImuBus;  // (leaked on purpose: the probe's helper is blocked inside it for ever)
    bus->hang_at(boot_ns());
    g_sim_bus_hung = bus;
    const std::int64_t t0 = boot_ns();
    check(probe_imu(bus, cfg, 300000000, 600000000) == ProbeResult::kHung, "after it, the bus hangs: the probe is kHung at its deadline");
    const std::int64_t took = boot_ns() - t0;
    check(took >= 550000000 && took < 2000000000, "and the start was held no longer than the deadline", took / 1000000, 600);
    check(bus->blocked() == 1, "one call is blocked", bus->blocked(), 1);
  }
  {
    Summary s;
    s.imu_present = true;
    s.imu_reports = 500;
    check(kv_has(summary_pairs(s, 10.0, 0), "imu", "yes: answering"), "reports until the stop: answering");
    s.imu_silent_at_stop_s = 4.2;
    check(kv_has(summary_pairs(s, 10.0, 0), "imu", "FAILED: no report in the last 4.2 s before the stop"), "silent at the stop: FAILED, how long");
    s.imu_left_behind = true;
    check(kv_has(summary_pairs(s, 10.0, 0), "imu", "FAILED: its bus hung"), "its thread left behind at the stop: FAILED, the bus hung");
  }
}

// The explorer's pose carries the head's angle positive to the left, whatever slam_pan_sign is (still_view.hpp asks for a side).
void explorer_pan_sign_test() {
  for (const double sign : {1.0, -1.0}) {
    SpscRing<FrameResult> rows(4), pose(4);
    SpscRing<ExplorePoseMsg> explore(4);
    ResultRing ring(&rows, &pose, sign, nullptr, &explore);
    FrameResult r;
    r.pan_deg = 30;
    ring.on_result(r);
    const ExplorePoseMsg* m = explore.front();
    check(m != nullptr && m->pose.pan_deg == sign * 30, "the explorer's pose: the head's angle has the pan sign");
    check(rows.front() != nullptr && rows.front()->pan_deg == 30, "... and odom.csv keeps State's own");
  }
}

}  // namespace

int main() {
  explorer_pan_sign_test();
  imu_probe_test();
  sim_imu_bus_test();
  hung_bus_stop_test();
  end_to_end_test();
  camera_gate_test();
  slow_disk_test();
  failing_disk_test();
  tof_reader_test();
  tof_reader_test(true);
  tof_reader_stop_test();
  if (failures != 0) {
    std::fprintf(stderr, "pi/slam/recorder: %d failed\n", failures);
    return 1;
  }
  std::printf("pi/slam/recorder: ok\n");
  return 0;
}
