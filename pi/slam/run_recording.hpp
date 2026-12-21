// pi/slam/run_recording.hpp: one recording for each exploring run, made by the service itself (rover-bot#46).
//
// Three pieces, header-only, standard library and POSIX only:
//
//   PreRoll       the last few seconds of frames and events, in memory, in a ring allocated once. While no run is on, the recorder
//                 thread puts everything it is handed here (one memcpy), so that a run's recording can begin with what came just
//                 before the command.
//   RunWriter     the Writer of recorder.hpp (frame, event, flush, error) that is either closed (the items go to the PreRoll), or
//                 writing one recording: a run's, opened by begin_run() and closed a few seconds after end_run() (a closing
//                 deadline: the recorder notices it at its next item), or the whole process's (open_whole(), what `--record DIR`
//                 does). A run's recording that cannot be opened or fails half way never fails the process: it is counted, said on
//                 stderr and in error(), and the run goes on unrecorded. The whole-process recording fails as it always did (the
//                 recorder says failed, roverslam ends with 4).
//   RunRecorder   the explore service's observer (explore_service.hpp RunObserver): at a run's start it keeps the directory under
//                 the budget (the oldest runs this recorder made are removed), makes <dir>/<UTC stamp>/ with its marker file, run.txt
//                 (the MapCommand's limits, the map's directory) and the explorer's trace, opens the RunWriter on it; at the end it
//                 completes run.txt with the end reason and tells the writer to close. It also writes the odometry rows (odom.csv)
//                 of the run's seconds, from the thread that has them.
//
// A recording directory made here holds exactly what `--record` makes (frames.bin, frames.idx, events.bin, meta.txt, odom.csv: the
// replay tools read it) and three files of its own: .rover-run (the marker: only a directory holding it is ever removed), run.txt
// and explore-trace.csv. Nothing here follows a symbolic link when it measures or removes a directory.
#ifndef ROVER_SLAM_RUN_RECORDING_HPP
#define ROVER_SLAM_RUN_RECORDING_HPP

#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "boot_clock.hpp"
#include "frame_result.hpp"
#include "odom_csv.hpp"
#include "rec_publish.hpp"
#include "run_observer.hpp"
#include "../vision/recording.hpp"

namespace rover {
namespace slam {

using RunMeta = std::vector<std::pair<std::string, std::string>>;

// ------------------------------------------------------------------------------------------------------------------
// The pre-roll: a byte ring of records, newest last. Oldest records go when the ring is full or when they are older than the window.
class PreRoll {
 public:
  PreRoll(std::size_t bytes, std::size_t records, std::int64_t window_ns) : buf_(bytes), recs_(records), window_ns_(window_ns) {}

  void add_frame(const unsigned char* data, std::size_t n, std::int64_t sensor_ns, std::int64_t arrival_ns) {
    add(0, 0, sensor_ns, arrival_ns, data, n);
  }
  void add_event(std::uint16_t kind, std::int64_t t_ns, const void* payload, std::size_t n) { add(1, kind, t_ns, 0, payload, n); }

  std::size_t count() const { return count_; }
  std::size_t bytes() const { return used_; }
  std::uint64_t dropped() const { return dropped_; }  // too big for the ring

  void clear() {
    head_ = count_ = used_ = 0;
    wpos_ = 0;
  }

  // Oldest first. frame(data, n, sensor_ns, arrival_ns) and event(kind, t_ns, data, n); false from either stops it.
  template <class FrameFn, class EventFn>
  bool replay(FrameFn&& frame, EventFn&& event) {
    for (std::size_t i = 0; i < count_; ++i) {
      const Rec& r = recs_[(head_ + i) % recs_.size()];
      const unsigned char* p = &buf_[r.off];
      if (r.off + r.size > buf_.size()) {  // wrapped: made contiguous in the scratch
        scratch_.resize(r.size);
        const std::size_t first = buf_.size() - r.off;
        std::memcpy(scratch_.data(), &buf_[r.off], first);
        std::memcpy(scratch_.data() + first, &buf_[0], r.size - first);
        p = scratch_.data();
      }
      if (!(r.type == 0 ? frame(p, r.size, r.a, r.b) : event(r.kind, r.a, p, r.size))) return false;
    }
    return true;
  }

 private:
  struct Rec {
    std::int64_t a = 0, b = 0;  // frame: sensor, arrival; event: time, 0
    std::size_t off = 0, size = 0;
    std::uint16_t kind = 0;
    std::uint8_t type = 0;
  };

  void pop() {
    used_ -= recs_[head_].size;
    head_ = (head_ + 1) % recs_.size();
    --count_;
  }

  void add(std::uint8_t type, std::uint16_t kind, std::int64_t a, std::int64_t b, const void* data, std::size_t n) {
    if (n > buf_.size() || recs_.empty() || (n > 0 && data == nullptr)) {
      ++dropped_;
      return;
    }
    while (count_ > 0 && a - recs_[head_].a > window_ns_) pop();
    while (count_ > 0 && (count_ == recs_.size() || used_ + n > buf_.size())) pop();
    if (count_ == 0) {
      used_ = 0;
      wpos_ = 0;  // empty: start at the front, so a record seldom wraps
    }
    Rec& r = recs_[(head_ + count_) % recs_.size()];
    r.type = type;
    r.kind = kind;
    r.a = a;
    r.b = b;
    r.size = n;
    r.off = wpos_;
    const unsigned char* src = static_cast<const unsigned char*>(data);
    const std::size_t first = std::min(n, buf_.size() - wpos_);
    if (first > 0) std::memcpy(&buf_[wpos_], src, first);
    if (n > first) std::memcpy(&buf_[0], src + first, n - first);
    wpos_ = (wpos_ + n) % buf_.size();
    used_ += n;
    ++count_;
  }

  std::vector<unsigned char> buf_;
  std::vector<Rec> recs_;
  std::int64_t window_ns_;
  std::size_t head_ = 0, count_ = 0, used_ = 0, wpos_ = 0;
  std::uint64_t dropped_ = 0;
  std::vector<unsigned char> scratch_;
};

// ------------------------------------------------------------------------------------------------------------------
class RunWriter {
 public:
  // The pre-roll: 4 s of what the camera and the IMU make is about 2.5 MB (a frame is 40 KB, 15 a second, plus about 450 events
  // of 20 to 70 bytes a second); 6 MiB and 4096 records hold it with room. Allocated here, once.
  explicit RunWriter(std::size_t pre_bytes = std::size_t{6} << 20, std::size_t pre_records = 4096, std::int64_t pre_ns = 4000000000)
      : tape_(pre_bytes, pre_records, pre_ns), pre_ns_(pre_ns) {}

  // ---- the Writer of recorder.hpp (the recorder thread) ----
  bool frame(const unsigned char* data, std::size_t size, std::int64_t sensor_ns, std::int64_t arrival_ns) {
    service();
    if (!active_) {
      tape_.add_frame(data, size, sensor_ns, arrival_ns);
      return true;
    }
    if (!w_.frame(data, size, sensor_ns, arrival_ns)) return failed_write();
    ++frames_;
    return true;
  }

  bool event(std::uint16_t kind, std::int64_t t_ns, const void* payload, std::uint32_t len) {
    service();
    if (!active_) {
      tape_.add_event(kind, t_ns, payload, len);
      return true;
    }
    if (!w_.event(kind, t_ns, payload, len)) return failed_write();
    ++events_;
    return true;
  }

  bool flush() {
    service();
    if (!active_) return true;
    return w_.flush() ? true : failed_write();
  }

  const std::string& error() const { return whole_ ? w_.error() : err_; }

  // ---- the whole process's recording (--record DIR): before the threads start ----
  bool open_whole(const std::string& dir, std::string& err) {
    if (!w_.open(dir, err)) return false;
    whole_ = active_ = true;
    return true;
  }
  bool meta(const std::string& key, const std::string& value) { return w_.meta(key, value); }
  bool flush_now() { return w_.flush(); }
  bool whole() const { return whole_; }
  std::uint64_t bytes_written() const { return w_.bytes_written(); }
  // Closes whatever is open, at once. After the recorder thread has ended (or before it starts).
  void close() {
    service();  // (a run's end that came after the recorder's last item)
    if (active_) {
      if (whole_) {
        w_.close();
        active_ = false;
      } else {
        close_run();
      }
    }
  }

  // ---- one run's recording (any thread): the directory is made, `meta` goes in first ----
  void begin_run(const std::string& dir, RunMeta meta) {
    std::lock_guard<std::mutex> g(mu_);
    Req r;
    r.open = true;
    r.dir = dir;
    r.meta = std::move(meta);
    reqs_.push_back(std::move(r));
    pending_.store(true, std::memory_order_release);
  }
  // The run ended: its recording closes `tail_ns` after now, with `meta` (how it ended) at its end.
  void end_run(RunMeta meta, std::int64_t tail_ns) {
    std::lock_guard<std::mutex> g(mu_);
    Req r;
    r.meta = std::move(meta);
    r.close_at = boot_ns() + tail_ns;
    reqs_.push_back(std::move(r));
    pending_.store(true, std::memory_order_release);
  }

  // What happened to the runs' recordings (read from any thread).
  std::uint64_t runs_opened() const { return opened_.load(); }
  std::uint64_t open_failures() const { return open_failures_.load(); }
  std::uint64_t write_failures() const { return write_failures_.load(); }
  bool recording_run() const { return active_flag_.load(); }
  std::string last_error() const {
    std::lock_guard<std::mutex> g(mu_);
    return last_error_;
  }
  std::size_t preroll_records() const { return tape_.count(); }

 private:
  struct Req {
    bool open = false;
    std::string dir;
    RunMeta meta;
    std::int64_t close_at = 0;
  };

  void service() {
    if (pending_.load(std::memory_order_acquire)) {
      std::vector<Req> todo;
      {
        std::lock_guard<std::mutex> g(mu_);
        todo.swap(reqs_);
        pending_.store(false, std::memory_order_relaxed);
      }
      for (Req& r : todo) {
        if (whole_) {
          continue;  // the whole process is being recorded (--record): a run has no recording of its own
        } else if (r.open) {
          if (active_) close_run();  // a new run begins while the last one's tail is still on: that one ends now
          open_run(r);
        } else if (active_ && !whole_) {
          close_at_ = r.close_at;
          close_meta_ = std::move(r.meta);
        }
      }
    }
    if (active_ && !whole_ && close_at_ != 0 && boot_ns() >= close_at_) close_run();
  }

  void report(const std::string& text) {
    {
      std::lock_guard<std::mutex> g(mu_);
      last_error_ = text;
    }
    err_ = text;
    std::fprintf(stderr, "roverslam: %s\n", text.c_str());
  }

  void open_run(Req& r) {
    std::string err;
    if (!w_.open(r.dir, err)) {
      ++open_failures_;
      report("this run is NOT recorded: " + err);
      return;
    }
    bool ok = true;
    const std::int64_t t_open = boot_ns();
    for (const auto& kv : r.meta) ok = ok && w_.meta(kv.first, kv.second);
    ok = ok && w_.meta("started_boot_ns", std::to_string(t_open)) && w_.meta("started_wall_ns", std::to_string(wall_ns()));
    ok = ok && w_.meta("preroll_window_ms", std::to_string(pre_ns_ / 1000000));
    frames_ = events_ = pre_frames_ = pre_events_ = 0;
    ok = ok && tape_.replay(
                   [&](const unsigned char* d, std::size_t n, std::int64_t s, std::int64_t a) {
                     ++pre_frames_;
                     return w_.frame(d, n, s, a);
                   },
                   [&](std::uint16_t k, std::int64_t t, const unsigned char* d, std::size_t n) {
                     ++pre_events_;
                     return w_.event(k, t, d, static_cast<std::uint32_t>(n));
                   });
    tape_.clear();
    if (!ok || !w_.flush()) {
      ++open_failures_;
      report("this run is NOT recorded: " + w_.error());
      w_.close();
      return;
    }
    frames_ += pre_frames_;
    events_ += pre_events_;
    active_ = true;
    active_flag_.store(true);
    close_at_ = 0;
    close_meta_.clear();
    t_open_ = t_open;
    dir_ = r.dir;
    ++opened_;
  }

  void close_run() {
    if (!active_) return;
    const std::int64_t t = boot_ns();
    for (const auto& kv : close_meta_) w_.meta(kv.first, kv.second);
    w_.meta("stopped_boot_ns", std::to_string(t));
    char b[32];
    std::snprintf(b, sizeof b, "%.3f", static_cast<double>(t - t_open_) / 1e9);
    w_.meta("duration_s", b);
    w_.meta("frames_written", std::to_string(frames_));
    w_.meta("events_written", std::to_string(events_));
    w_.meta("preroll_frames", std::to_string(pre_frames_));
    w_.meta("preroll_events", std::to_string(pre_events_));
    w_.meta("recorder_failed", write_failed_ ? "yes" : "no");
    w_.close();
    active_ = false;
    write_failed_ = false;
    active_flag_.store(false);
    close_at_ = 0;
    close_meta_.clear();
    tape_.clear();
  }

  // A write of a run's recording failed (disk full, gone): that run's recording is closed as far as it got and the run goes on
  // unrecorded; the whole process's recording fails as it did.
  bool failed_write() {
    if (whole_) return false;
    ++write_failures_;
    write_failed_ = true;
    report("this run's recording stopped: " + w_.error());
    close_run();
    return true;
  }

  RecordingWriter w_;
  PreRoll tape_;
  std::int64_t pre_ns_;
  bool active_ = false, whole_ = false, write_failed_ = false;
  std::int64_t close_at_ = 0, t_open_ = 0;
  RunMeta close_meta_;
  std::uint64_t frames_ = 0, events_ = 0, pre_frames_ = 0, pre_events_ = 0;
  std::string err_, dir_;
  std::atomic<bool> pending_{false}, active_flag_{false};
  std::atomic<std::uint64_t> opened_{0}, open_failures_{0}, write_failures_{0};
  mutable std::mutex mu_;
  std::vector<Req> reqs_;
  std::string last_error_;
};

// ------------------------------------------------------------------------------------------------------------------
namespace run_dirs {

constexpr const char* kMarker = ".rover-run";

// The files a run's directory holds. Only these (and the marker) are removed with it; anything else makes the removal stop.
inline bool known_file(const char* n) {
  for (const char* k : {".rover-run", "frames.bin", "frames.idx", "events.bin", "meta.txt", "odom.csv", "run.txt", "run.txt.tmp", "explore-trace.csv",
                         "explore-decisions.csv", "home.csv", "home-fixes.csv"})
    if (std::strcmp(n, k) == 0) return true;
  return false;
}

// "20261207-143015", or with "-2", "-3"... for a second run in the same second: the names this recorder gives.
inline bool is_run_name(const char* n) {
  std::size_t i = 0;
  for (; i < 8; ++i)
    if (n[i] < '0' || n[i] > '9') return false;
  if (n[i++] != '-') return false;
  for (std::size_t k = 0; k < 6; ++k, ++i)
    if (n[i] < '0' || n[i] > '9') return false;
  if (n[i] == '\0') return true;
  if (n[i] != '-' || n[i + 1] == '\0') return false;
  for (++i; n[i] != '\0'; ++i)
    if (n[i] < '0' || n[i] > '9') return false;
  return true;
}

inline std::string stamp_utc(std::time_t t) {
  std::tm tm;
  gmtime_r(&t, &tm);
  char b[32];
  std::strftime(b, sizeof b, "%Y%m%d-%H%M%S", &tm);
  return b;
}

// Opens a directory without following a link at its end.
inline int open_dir_nofollow(const std::string& path, bool follow_last = false) {
  return ::open(path.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | (follow_last ? 0 : O_NOFOLLOW));
}

struct Run {
  std::string name;
  std::uint64_t bytes = 0;
};

// Every run directory this recorder made in `base` (a real directory with a marker that is a real file), oldest first, with its size
// (the regular files directly inside it). `base` itself may be a link (the owner chose it); nothing inside it is followed.
inline std::vector<Run> list(const std::string& base) {
  std::vector<Run> out;
  const int bfd = open_dir_nofollow(base, true);
  if (bfd < 0) return out;
  DIR* d = fdopendir(bfd);
  if (d == nullptr) {
    ::close(bfd);
    return out;
  }
  while (const dirent* e = readdir(d)) {
    if (!is_run_name(e->d_name)) continue;
    struct stat st;
    if (fstatat(bfd, e->d_name, &st, AT_SYMLINK_NOFOLLOW) != 0 || !S_ISDIR(st.st_mode)) continue;
    const int rfd = ::openat(bfd, e->d_name, O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
    if (rfd < 0) continue;
    struct stat ms;
    Run r;
    r.name = e->d_name;
    bool ours = fstatat(rfd, kMarker, &ms, AT_SYMLINK_NOFOLLOW) == 0 && S_ISREG(ms.st_mode);
    if (ours) {
      DIR* rd = fdopendir(rfd);
      if (rd == nullptr) {
        ::close(rfd);
        continue;
      }
      while (const dirent* f = readdir(rd)) {
        struct stat fs;
        if (fstatat(dirfd(rd), f->d_name, &fs, AT_SYMLINK_NOFOLLOW) == 0 && S_ISREG(fs.st_mode)) r.bytes += static_cast<std::uint64_t>(fs.st_size);
      }
      closedir(rd);
      out.push_back(r);
    } else {
      ::close(rfd);
    }
  }
  closedir(d);
  std::sort(out.begin(), out.end(), [](const Run& a, const Run& b) { return a.name < b.name; });
  return out;
}

// Removes one run directory of `base` (the marker is checked again, nothing is followed). False when anything stopped it.
inline bool remove_run(const std::string& base, const std::string& name, std::string* why) {
  const int bfd = open_dir_nofollow(base, true);
  if (bfd < 0) {
    *why = "cannot open " + base;
    return false;
  }
  bool ok = false;
  const int rfd = ::openat(bfd, name.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
  if (rfd < 0) {
    *why = name + " is not a directory";
  } else {
    struct stat ms;
    if (fstatat(rfd, kMarker, &ms, AT_SYMLINK_NOFOLLOW) != 0 || !S_ISREG(ms.st_mode)) {
      *why = name + " has no marker";
      ::close(rfd);
    } else {
      DIR* rd = fdopendir(rfd);
      std::vector<std::string> names;
      bool all_known = true;
      while (rd != nullptr) {
        const dirent* f = readdir(rd);
        if (f == nullptr) break;
        if (std::strcmp(f->d_name, ".") == 0 || std::strcmp(f->d_name, "..") == 0) continue;
        if (!known_file(f->d_name)) all_known = false;
        names.emplace_back(f->d_name);
      }
      if (rd == nullptr) {
        *why = "cannot read " + name;
        ::close(rfd);
      } else if (!all_known) {
        *why = name + " holds files this recorder did not make";
        closedir(rd);
      } else {
        // the marker goes last, so that a removal that stops half way leaves a directory that is still ours
        std::sort(names.begin(), names.end(), [](const std::string& a, const std::string& b) { return (a == kMarker) < (b == kMarker); });
        ok = true;
        for (const std::string& n : names) {
          if (unlinkat(dirfd(rd), n.c_str(), 0) != 0 && errno != ENOENT) {
            *why = "cannot remove " + name + "/" + n + ": " + std::strerror(errno);
            ok = false;
            break;
          }
        }
        closedir(rd);
        if (ok && unlinkat(bfd, name.c_str(), AT_REMOVEDIR) != 0) {
          *why = "cannot remove " + name + ": " + std::strerror(errno);
          ok = false;
        }
      }
    }
  }
  ::close(bfd);
  return ok;
}

// Removes the oldest run directories until the total is at most `keep_bytes` (never `protect`). Returns how many went.
inline int prune(const std::string& base, std::uint64_t keep_bytes, const std::string& protect, std::string* log) {
  std::vector<Run> runs = list(base);
  std::uint64_t total = 0;
  for (const Run& r : runs) total += r.bytes;
  int removed = 0;
  for (const Run& r : runs) {
    if (total <= keep_bytes) break;
    if (r.name == protect) continue;
    std::string why;
    if (remove_run(base, r.name, &why)) {
      total -= r.bytes;
      ++removed;
      if (log != nullptr) *log += (log->empty() ? "" : "; ") + std::string("removed ") + r.name;
    } else if (log != nullptr) {
      *log += (log->empty() ? "" : "; ") + std::string("kept ") + r.name + ": " + why;
    }
  }
  return removed;
}

// Makes <base>/<stamp>/ with its marker. The name is returned in *dir ("" and *err when it cannot be made).
inline bool make_run_dir(const std::string& base, std::time_t now, std::string* dir, std::string* err) {
  if (!recording_detail::make_dirs(base, *err)) return false;
  const std::string stamp = stamp_utc(now);
  for (int n = 1; n < 100; ++n) {
    const std::string name = n == 1 ? stamp : stamp + "-" + std::to_string(n);
    const std::string path = base + "/" + name;
    if (::mkdir(path.c_str(), 0755) != 0) {
      if (errno == EEXIST) continue;
      *err = "cannot create " + path + ": " + std::strerror(errno);
      return false;
    }
    const int fd = ::open((path + "/" + kMarker).c_str(), O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0644);
    if (fd < 0) {
      *err = "cannot create " + path + "/" + kMarker + ": " + std::strerror(errno);
      ::rmdir(path.c_str());
      return false;
    }
    static const char text[] = "a recording made by roverslam for one exploring run; the directory may be removed to keep the budget\n";
    const ssize_t w = ::write(fd, text, sizeof text - 1);
    ::close(fd);
    if (w < 0) {
      *err = "cannot write " + path + "/" + kMarker;
      ::unlink((path + "/" + kMarker).c_str());
      ::rmdir(path.c_str());
      return false;
    }
    *dir = path;
    return true;
  }
  *err = "no free name for a run directory in " + base;
  return false;
}

// Writes `lines` (key=value) to <dir>/run.txt by writing run.txt.tmp and renaming it over.
inline bool write_run_file(const std::string& dir, const RunMeta& lines) {
  const std::string tmp = dir + "/run.txt.tmp";
  std::FILE* f = std::fopen(tmp.c_str(), "w");
  if (f == nullptr) return false;
  bool ok = true;
  for (const auto& kv : lines) ok = std::fprintf(f, "%s=%s\n", kv.first.c_str(), kv.second.c_str()) > 0 && ok;
  ok = std::fclose(f) == 0 && ok;
  return ok && std::rename(tmp.c_str(), (dir + "/run.txt").c_str()) == 0;
}

}  // namespace run_dirs

// ------------------------------------------------------------------------------------------------------------------
struct RunRecorderConfig {
  std::string dir;                                  // slam_record_dir
  std::uint64_t keep_bytes = 4000ull << 20;         // slam_record_keep_mb
  std::string map_id, map_dir;                      // the map the runs belong to (map_dir: where it is kept; "" none)
  RunMeta base_meta;                                // the recording's meta lines that do not change from run to run
  std::int64_t tail_ns = 4000000000;                // the recording ends this long after the run does
  std::int64_t pre_ns = 4000000000;                 // and begins this long before it (RunWriter's pre-roll)
};

class RunRecorder : public RunObserver {
 public:
  RunRecorder(RunWriter& writer, const RunRecorderConfig& cfg) : w_(writer), cfg_(cfg) {}
  ~RunRecorder() override { finish(); }
  // Another keeper of files and counters for each run (the home marker), told when a run's recording begins and ends. Before the first run.
  void set_extras(RunExtras* x) { extras_ = x; }

  std::string run_begin(const RunBegin& b, std::string* note) override {
    begin_ = b;
    std::string log, dir, err;
    run_dirs::prune(cfg_.dir, cfg_.keep_bytes, "", &log);
    if (!log.empty()) std::fprintf(stderr, "roverslam: run recordings over the budget: %s\n", log.c_str());
    if (!run_dirs::make_run_dir(cfg_.dir, std::time(nullptr), &dir, &err)) {
      std::fprintf(stderr, "roverslam: this run is NOT recorded: %s\n", err.c_str());
      *note = "NOT recorded: " + err;
      std::lock_guard<std::mutex> g(mu_);
      odom_dir_.clear();
      return "";
    }
    run_dir_ = dir;
    lines_.clear();
    const auto put = [&](const char* k, const std::string& v) { lines_.emplace_back(k, v); };
    const auto num = [](double v) {
      char t[40];
      std::snprintf(t, sizeof t, "%g", v);
      return std::string(t);
    };
    put("recording", dir.substr(dir.rfind('/') + 1));
    put("started_by", b.hand ? "hand drive (no run)" : b.by_command ? "MapCommand" : "roverslam --explore");
    if (b.by_command) {
      put("request_id", std::to_string(b.request_id));
      put("requester", b.requester);
      put("asked_has_box", b.has_box_asked ? "1" : "0");
      put("asked_box", num(b.box_asked[0]) + " " + num(b.box_asked[1]) + " " + num(b.box_asked[2]) + " " + num(b.box_asked[3]));
      put("asked_time_limit_s", num(b.time_asked_s));
      put("asked_speed_cap_mps", num(b.speed_asked_mps));
    }
    put("box", b.has_box ? num(b.box[0]) + " " + num(b.box[1]) + " " + num(b.box[2]) + " " + num(b.box[3]) : std::string("none"));
    put("time_limit_s", num(b.time_limit_s));
    put("cruise_mps", num(b.cruise_mps));
    put("creep_mps", num(b.creep_mps));
    put("range_sensor", b.range_sensor);
    if (!b.gyro.empty()) put("gyro", b.gyro);
    if (!b.tof.empty()) put("tof", b.tof);
    put("map_id", cfg_.map_id);
    put("map_dir", cfg_.map_dir);
    put("map_dir_name", cfg_.map_dir.empty() ? "" : cfg_.map_id);
    put("started_boot_ns", std::to_string(b.boot_ns));
    put("started_wall_ns", std::to_string(wall_ns()));
    put("state", "running");
    if (extras_ != nullptr)
      for (const auto& kv : extras_->extras_begin(dir)) lines_.emplace_back(kv.first, kv.second);
    run_dirs::write_run_file(dir, lines_);
    RunMeta meta = cfg_.base_meta;
    for (const auto& kv : lines_) meta.emplace_back("run_" + kv.first, kv.second);
    if (rec::RecordPublisher* pub = rec::tap()) {  // rec/run RUN_START: run.txt's lines and the recording's meta lines (rec_publish.hpp)
      rec::RunInfo ri;
      ri.phase = 1;
      ri.run_id = rec::run_id_of(dir);
      ri.kind = b.hand ? "hand" : "explore";
      ri.map_id = cfg_.map_id;
      ri.request_id = b.request_id;
      ri.start_boot_ns = b.boot_ns;
      ri.start_utc_ns = static_cast<std::uint64_t>(wall_ns() - (boot_ns() - b.boot_ns));
      ri.pre_ns = cfg_.pre_ns;
      ri.tail_ns = cfg_.tail_ns;
      ri.run = lines_;
      ri.meta = meta;
      ri.meta.emplace_back("preroll_window_ms", std::to_string(cfg_.pre_ns / 1000000));
      run_info_ = ri;
      pub->run(ri);
    }
    w_.begin_run(dir, std::move(meta));
    {
      std::lock_guard<std::mutex> g(mu_);
      odom_dir_ = dir;
      odom_end_ns_ = 0;
      ++odom_gen_;
    }
    return dir;
  }

  void run_end(const RunEnd& e) override {
    if (run_dir_.empty()) return;
    const auto num = [](double v) {
      char t[40];
      std::snprintf(t, sizeof t, "%.3f", v);
      return std::string(t);
    };
    RunMeta closing;
    const auto put = [&](const char* k, const std::string& v) {
      closing.emplace_back(k, v);
      for (auto& kv : lines_)
        if (kv.first == k) {
          kv.second = v;
          return;
        }
      lines_.emplace_back(k, v);
    };
    put("end_reason", e.end_name);
    put("end_text", e.text);
    put("run_seconds", num(e.elapsed_s));
    put("path_m", num(e.path_m));
    put("legs", std::to_string(e.legs));
    put("legs_done", std::to_string(e.legs_done));
    put("stations", std::to_string(e.stations));
    put("stucks", std::to_string(e.stucks));
    put("range_stops", std::to_string(e.range_stops));
    put("range_sensor", e.range_sensor);
    put("range_stops_camera", std::to_string(e.range_stops_camera));
    put("camera_blind_legs", std::to_string(e.camera_blind_legs));
    put("camera_nofloor_stops", std::to_string(e.camera_nofloor_stops));
    put("marks_lifted", std::to_string(e.marks_lifted));
    put("faces_marked", std::to_string(e.faces_marked));
    put("faces_carried", std::to_string(e.faces_carried));
    put("tilt_trips", std::to_string(e.tilt_trips));
    put("tilt_stops", std::to_string(e.tilt_stops));
    put("tilt_retries", std::to_string(e.tilt_retries));
    put("stall_stops", std::to_string(e.stall_stops));
    put("contact_strong", std::to_string(e.contact_strong));
    put("contact_turned", std::to_string(e.contact_turned));
    put("contact_pinned", std::to_string(e.contact_pinned));
    // where next, and who said (rover-bot#148)
    put("director", e.director);
    put("rank", e.rank);
    put("decisions", std::to_string(e.decisions));
    put("decisions_asked", std::to_string(e.decisions_asked));
    put("choices_onboard", std::to_string(e.choice_by[1]));
    put("choices_director", std::to_string(e.choice_by[2]));
    put("choices_late", std::to_string(e.choice_by[3]));
    put("choices_invalid", std::to_string(e.choice_by[4]));
    put("choices_none_heard", std::to_string(e.choice_by[5]));
    put("director_differed", std::to_string(e.director_differed));
    put("wait_total_s", num(e.wait_sum_s));
    put("wait_mean_s", num(e.decisions_asked > 0 ? e.wait_sum_s / static_cast<double>(e.decisions_asked) : 0.0));
    put("wait_max_s", num(e.wait_max_s));
    put("stopped_boot_ns", std::to_string(e.boot_ns));
    if (e.went_home || e.goto_plans > 0) {  // going to a place or home (rover-bot#149): what the run did, and how far from the triangle it believes it parked
      const auto n = [](std::uint64_t v) { return std::to_string(v); };
      put("home_run_mode", e.mode);
      put("home_run_went_home", e.went_home ? "1" : "0");
      put("home_run_parked", e.home_parked ? "1" : "0");
      put("home_run_marker_seen", e.home_seen ? "1" : "0");
      put("home_run_park_error_m", num(e.home_park_err_m));
      put("home_run_approach_s", num(e.home_approach_s));
      put("home_run_search_s", num(e.home_search_s));
      put("home_run_final_s", num(e.home_final_s));
      put("home_run_goto_plans", n(e.goto_plans));
      put("home_run_goto_legs", n(e.goto_legs));
      put("home_run_goto_no_way", n(e.goto_no_way));
      put("home_run_approach_legs", n(e.home_approach_legs));
      put("home_run_near_looks", n(e.home_near_looks));
      put("home_run_stage_fallbacks", n(e.home_stage_fallbacks));
      put("home_run_stage_bearing_deg", num(e.home_stage_bearing_deg));
      put("home_run_search_pivots", n(e.home_search_pivots));
      put("home_run_sightings", n(e.home_sightings));
      put("home_run_sightings_dropped", n(e.home_sightings_dropped));
      put("home_run_replans_after_fix", n(e.home_replans_after_fix));
      put("home_run_final_legs", n(e.home_final_legs));
      put("home_run_feet_exempt", n(e.home_feet_exempt));
      put("home_run_not_seen", n(e.home_not_seen));
      put("home_run_park_pivots", n(e.home_park_pivots));
      put("home_run_scale_stretches", n(e.home_scale_stretches));
      put("home_run_servo_updates", n(e.home_servo_updates));
      put("home_run_scale", num(e.home_scale));
      put("home_run_leg_scale", num(e.home_leg_scale));
      put("home_run_leg_stalls", n(e.home_leg_stalls));
      put("home_run_park_off_m", num(e.home_park_off_m));
      put("home_run_retrace_legs", n(e.home_retrace_legs));
      put("home_run_retrace_fallbacks", n(e.home_retrace_fallbacks));
      put("home_run_retrace_bounds_ignored", n(e.home_retrace_bounds_ignored));
      put("home_run_retrace_nofloor_frames", n(e.home_retrace_nofloor_frames));
      put("home_run_stage_on_path", n(e.home_stage_on_path ? 1 : 0));
      put("home_run_retrace_path_m", num(e.home_retrace_path_m));
    }
    if (extras_ != nullptr)
      for (const auto& kv : extras_->extras_end()) put(kv.first.c_str(), kv.second);
    put("state", "ended");
    run_dirs::write_run_file(run_dir_, lines_);
    RunMeta meta;
    for (const auto& kv : closing) meta.emplace_back("run_" + kv.first, kv.second);
    if (rec::RecordPublisher* pub = rec::tap()) {  // rec/run RUN_END: all of run.txt, and the closing meta lines
      rec::RunInfo ri = run_info_;
      ri.phase = 2;
      ri.end_boot_ns = e.boot_ns;
      ri.end_reason = e.end;
      ri.end_text = e.text;
      ri.run = lines_;
      ri.meta = meta;
      pub->run(ri);
    }
    w_.end_run(std::move(meta), cfg_.tail_ns);
    {
      std::lock_guard<std::mutex> g(mu_);
      odom_end_ns_ = e.boot_ns + cfg_.tail_ns;
    }
    run_dir_.clear();
  }

  // The filter's row for a frame (the main thread): into the run's odom.csv while its recording is on.
  void odom_row(const FrameResult& r) {
    char buf[kOdomCsvRowMax];
    const std::size_t n = odom_csv_format(buf, sizeof buf, r);
    odom_text(r.t_ns, buf, n);
  }
  // The same with the row formatted (odom_csv_format): returns the run's id when the row went into a run's odom.csv, else "".
  std::string odom_text(std::int64_t t_ns, const char* text, std::size_t n) {
    std::string dir;
    std::int64_t end_ns;
    std::uint64_t gen;
    {
      std::lock_guard<std::mutex> g(mu_);
      dir = odom_dir_;
      end_ns = odom_end_ns_;
      gen = odom_gen_;
    }
    if (gen != file_gen_ || (end_ns != 0 && t_ns > end_ns)) {
      if (odom_ != nullptr) {
        std::fclose(odom_);
        odom_ = nullptr;
      }
      if (gen == file_gen_ || dir.empty()) return "";  // (the run's tail is over: nothing more of it)
      file_gen_ = gen;
      odom_run_ = rec::run_id_of(dir);
      odom_ = std::fopen((dir + "/odom.csv").c_str(), "w");
      if (odom_ == nullptr) {
        std::fprintf(stderr, "roverslam: cannot write %s/odom.csv: %s\n", dir.c_str(), std::strerror(errno));
        return "";
      }
      odom_csv_header(odom_);
    }
    if (odom_ == nullptr) return "";
    std::fwrite(text, 1, n, odom_);
    return odom_run_;
  }

  void finish() {
    if (odom_ != nullptr) {
      std::fclose(odom_);
      odom_ = nullptr;
    }
  }

 private:
  RunWriter& w_;
  RunRecorderConfig cfg_;
  RunExtras* extras_ = nullptr;
  RunBegin begin_;
  std::string run_dir_;
  RunMeta lines_;
  std::mutex mu_;
  std::string odom_dir_;
  std::int64_t odom_end_ns_ = 0;
  std::uint64_t odom_gen_ = 0, file_gen_ = 0;
  std::FILE* odom_ = nullptr;
  std::string odom_run_;
  rec::RunInfo run_info_;  // the run's RUN_START, the base of its RUN_END
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_RUN_RECORDING_HPP
