// Host test of one recording for each exploring run (pi/slam/run_recording.hpp): the pre-roll ring, the writer that is closed
// between runs, the run directories and their budget, and the observer that makes them. No camera, no bus.
//   test_run_recording            the checks
//   test_run_recording --bench    what the recording costs on this machine (CPU for frames of the camera's size, bytes a minute)
#include <ftw.h>
#include <sys/stat.h>
#include <unistd.h>

#include <chrono>
#include <thread>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <string>
#include <vector>

#include "run_recording.hpp"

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

int rm_cb(const char* path, const struct stat*, int, struct FTW*) { return ::remove(path); }

// A scratch directory under build/test, removed (not following links) when it goes out of scope.
struct Scratch {
  std::string dir;
  Scratch() {
    ::mkdir("build", 0777);
    ::mkdir("build/test", 0777);
    std::vector<char> b(64);
    std::snprintf(b.data(), b.size(), "build/test/runrec.XXXXXX");
    if (mkdtemp(b.data()) == nullptr) {
      std::fprintf(stderr, "mkdtemp failed\n");
      std::exit(1);
    }
    dir = b.data();
  }
  ~Scratch() { nftw(dir.c_str(), rm_cb, 16, FTW_DEPTH | FTW_PHYS); }
  std::string path(const std::string& n) const { return dir + "/" + n; }
};

bool exists(const std::string& p) {
  struct stat st;
  return ::lstat(p.c_str(), &st) == 0;
}

void write_file(const std::string& p, const std::string& text) {
  std::FILE* f = std::fopen(p.c_str(), "w");
  if (f == nullptr) std::exit(1);
  std::fwrite(text.data(), 1, text.size(), f);
  std::fclose(f);
}

std::string jpeg(std::uint64_t k, std::size_t n = 600) {
  std::string s(n, '\0');
  for (std::size_t i = 0; i < n; ++i) s[i] = static_cast<char>((k * 31 + i) & 0xff);
  return s;
}

struct Counts {
  int frames = 0, events = 0, truncated = 0;
  std::int64_t first = 0, last = 0;
  std::string error;
};

Counts read_back(const std::string& dir, rover::RecordingReader* keep = nullptr) {
  rover::RecordingReader local;
  rover::RecordingReader& rd = keep != nullptr ? *keep : local;
  Counts c;
  if (!rd.open(dir, c.error)) return c;
  rover::Item it;
  while (rd.next(it)) {
    (it.is_frame ? c.frames : c.events)++;
    if (c.frames + c.events == 1) c.first = it.boot_ns;
    c.last = it.boot_ns;
  }
  c.truncated = static_cast<int>(rd.truncated());
  return c;
}

// ------------------------------------------------------------------------------------------------------------------
void test_preroll() {
  PreRoll t(4096, 16, 1000);  // 4 KiB, 16 records, a window of 1000 ns
  std::deque<std::pair<std::int64_t, std::string>> want;  // what a reference keeps
  std::uint64_t seed = 7;
  std::int64_t now = 0;
  for (int i = 0; i < 400; ++i) {
    seed = seed * 6364136223846793005ull + 1442695040888963407ull;
    const std::size_t n = 1 + (seed >> 33) % 700;
    now += 1 + (seed >> 20) % 90;
    const std::string s = jpeg(static_cast<std::uint64_t>(i), n);
    if (i % 3 == 0) t.add_event(static_cast<std::uint16_t>(16), now, s.data(), s.size());
    else t.add_frame(reinterpret_cast<const unsigned char*>(s.data()), s.size(), now, now + 5);
    // the reference: evict by the window, then by count and bytes
    while (!want.empty() && now - want.front().first > 1000) want.pop_front();
    std::size_t bytes = 0;
    for (const auto& w : want) bytes += w.second.size();
    while (!want.empty() && (want.size() == 16 || bytes + n > 4096)) {
      bytes -= want.front().second.size();
      want.pop_front();
    }
    want.emplace_back(now, s);
    std::size_t k = 0;
    bool same = t.count() == want.size();
    t.replay(
        [&](const unsigned char* d, std::size_t sz, std::int64_t a, std::int64_t b) {
          same = same && k < want.size() && want[k].first == a && b == a + 5 && want[k].second == std::string(reinterpret_cast<const char*>(d), sz);
          ++k;
          return true;
        },
        [&](std::uint16_t kind, std::int64_t a, const unsigned char* d, std::size_t sz) {
          same = same && k < want.size() && kind == 16 && want[k].first == a && want[k].second == std::string(reinterpret_cast<const char*>(d), sz);
          ++k;
          return true;
        });
    if (!same) {
      check(false, "the pre-roll ring holds what the reference holds (after record #)", i, 0);
      break;
    }
  }
  PreRoll tiny(100, 4, 1000);
  const std::string big(101, 'x');
  tiny.add_event(1, 0, big.data(), big.size());
  check_eq(static_cast<long long>(tiny.dropped()), 1, "a record bigger than the ring is dropped and counted");
}

// ------------------------------------------------------------------------------------------------------------------
void test_writer_runs() {
  Scratch s;
  RunWriter w(1 << 20, 512, 500000000);  // a pre-roll of half a second
  const std::int64_t t0 = boot_ns();
  const auto feed = [&](int frames, int ms_per_frame, std::int64_t* t) {
    for (int i = 0; i < frames; ++i) {
      const std::string j = jpeg(static_cast<std::uint64_t>(*t));
      check(w.frame(reinterpret_cast<const unsigned char*>(j.data()), j.size(), *t, *t + 1000), "frame() is true while idle or recording");
      const unsigned char imu[20] = {2};
      check(w.event(16, *t + 500, imu, sizeof imu), "event() is true");
      *t += static_cast<std::int64_t>(ms_per_frame) * 1000000;
    }
  };
  std::int64_t t = t0;
  feed(40, 50, &t);                       // 2 s idle: nothing is recorded, the pre-roll holds the last half second
  check(w.preroll_records() > 0 && w.preroll_records() <= 24, "idle items wait in the pre-roll", static_cast<long long>(w.preroll_records()), 20);
  check_eq(static_cast<long long>(w.runs_opened()), 0, "no recording yet");

  const std::string d1 = s.path("20261207-100000");
  ::mkdir(d1.c_str(), 0777);
  const std::int64_t t_begin = t;
  w.begin_run(d1, {{"run_requester", "test"}, {"imu_status", "on"}});
  feed(20, 50, &t);                       // the run: 1 s
  check_eq(static_cast<long long>(w.runs_opened()), 1, "a run's recording was opened");
  w.end_run({{"run_end_reason", "done"}}, 100000000);  // closes 100 ms later
  const std::int64_t end = boot_ns();
  while (boot_ns() - end < 300000000) {   // the tail: the items go on arriving, as the camera's do
    feed(1, 20, &t);
    ::usleep(20000);
  }
  check(!w.recording_run(), "the recording closed after the tail");
  rover::RecordingReader rd;
  const Counts c1 = read_back(d1, &rd);
  check(c1.error.empty() && c1.truncated == 0, "the run's recording reads back whole", c1.truncated, 0);
  check(c1.frames >= 20 + 5 && c1.frames < 20 + 5 + 12, "it holds the run's frames, the pre-roll's and a tail's", c1.frames, 25);
  check(c1.frames - c1.events <= 1 && c1.events - c1.frames <= 1, "a frame and an event were fed together, and are recorded together (the pre-roll starts with either)");
  check(rd.meta("run_requester") == "test" && rd.meta("run_end_reason") == "done" && rd.meta("imu_status") == "on", "meta: the run's lines and its end");
  check(!rd.meta("started_boot_ns").empty() && !rd.meta("started_wall_ns").empty() && !rd.meta("stopped_boot_ns").empty(), "meta: the clocks pair");
  check(rd.meta("frames_written") == std::to_string(c1.frames) && rd.meta("recorder_failed") == "no", "meta: the counts agree with the files");
  check(std::atoi(rd.meta("preroll_frames").c_str()) >= 1, "meta: some of the frames came from before the start");
  check(c1.first < t_begin, "the recording starts before the command (the pre-roll)");

  // Idle again: nothing reaches any recording; the next run is a recording of its own.
  feed(40, 50, &t);
  const Counts again = read_back(d1);
  check_eq(again.frames, c1.frames, "idle time records nothing in the run before");
  const std::string d2 = s.path("20261207-100100");
  ::mkdir(d2.c_str(), 0777);
  w.begin_run(d2, {});
  feed(10, 50, &t);
  w.close();                              // the service ends while a run is on: closed at once, whatever came
  check_eq(static_cast<long long>(w.runs_opened()), 2, "a second recording");
  const Counts c2 = read_back(d2, &rd);
  check(c2.error.empty() && c2.frames >= 10 && c2.frames < 25, "the second run's frames", c2.frames, 10);
  check(rd.meta("stopped_boot_ns").size() > 0 && rd.meta("recorder_failed") == "no", "its meta is closed");

  // A recording that cannot be opened: counted, said, and the writer goes on taking items.
  write_file(s.path("afile"), "x");
  w.begin_run(s.path("afile/under"), {});    // a file where a directory should be
  feed(5, 20, &t);
  check_eq(static_cast<long long>(w.open_failures()), 1, "an unopenable recording is counted");
  check(w.last_error().find("NOT recorded") != std::string::npos, "and said");
  check(!w.recording_run(), "and nothing is open");
  check(w.frame(reinterpret_cast<const unsigned char*>("x"), 1, t, t), "the recorder never fails the process for it");
  const std::string d3 = s.path("20261207-100200");
  ::mkdir(d3.c_str(), 0777);
  w.begin_run(d3, {});
  feed(5, 20, &t);
  check_eq(static_cast<long long>(w.runs_opened()), 3, "the next run is recorded as usual");
  w.close();
}

void test_whole_process_keeps_failing_as_before() {
  Scratch s;
  RunWriter w;
  std::string err;
  check(w.open_whole(s.path("rec"), err), "--record opens");
  const std::string j = jpeg(1);
  check(w.frame(reinterpret_cast<const unsigned char*>(j.data()), j.size(), 5, 6), "a frame is written");
  check(w.flush(), "flushed");
  w.begin_run(s.path("ignored"), {});       // a run's request changes nothing of a whole-process recording
  check(w.frame(reinterpret_cast<const unsigned char*>(j.data()), j.size(), 7, 8), "still writing to the whole recording");
  w.close();
  check_eq(read_back(s.path("rec")).frames, 2, "both frames are in the whole recording");
  check(!exists(s.path("ignored")), "no run directory was made by the writer");
}

// ------------------------------------------------------------------------------------------------------------------
std::string make_run(const std::string& base, const std::string& name, std::size_t bytes, bool marker = true) {
  const std::string d = base + "/" + name;
  ::mkdir(d.c_str(), 0777);
  if (marker) write_file(d + "/.rover-run", "x\n");
  write_file(d + "/frames.bin", std::string(bytes, 'f'));
  write_file(d + "/meta.txt", "format=1\n");
  return d;
}

void test_budget() {
  Scratch s;
  const std::string base = s.path("rec");
  ::mkdir(base.c_str(), 0777);
  make_run(base, "20261201-100000", 4000);
  make_run(base, "20261202-100000", 4000);
  make_run(base, "20261203-100000", 4000);
  make_run(base, "20261130-100000", 50000, false);                   // not made by this recorder: no marker
  ::mkdir(s.path("precious").c_str(), 0777);
  write_file(s.path("precious/keep.txt"), "do not touch");
  write_file(s.path("precious/.rover-run"), "x");
  check(::symlink("../precious", (base + "/20261128-100000").c_str()) == 0, "(setup: a link to a directory with a marker)");
  const std::string with_link = make_run(base, "20261129-100000", 3000);
  check(::symlink("../../precious/keep.txt", (with_link + "/events.bin").c_str()) == 0, "(setup: a link inside a run directory)");
  write_file(base + "/notes.txt", std::string(20000, 'n'));
  write_file(base + "/20261201-100000.tar", "x");                      // not a directory name of ours

  std::vector<run_dirs::Run> runs = run_dirs::list(base);
  check_eq(static_cast<long long>(runs.size()), 4, "four directories are this recorder's (marker, real directory, a run's name)");
  check(runs.size() == 4 && runs[0].name == "20261129-100000" && runs[3].name == "20261203-100000", "oldest first");
  const std::uint64_t total = runs.size() == 4 ? runs[0].bytes + runs[1].bytes + runs[2].bytes + runs[3].bytes : 0;
  check(total > 15000 && total < 15000 + 4 * 100, "sizes: the regular files inside, not what a link points at", static_cast<long long>(total), 15000);

  std::string log;
  check_eq(run_dirs::prune(base, 1ull << 30, "", &log), 0, "under the budget: nothing is removed");
  check_eq(run_dirs::prune(base, 8200, "", &log), 2, "over the budget: the two oldest go");   // 3000 + 3 x 4000 -> 8000
  check(!exists(with_link) && !exists(base + "/20261201-100000") && exists(base + "/20261202-100000") && exists(base + "/20261203-100000"),
        "the oldest were removed, the newest stay");
  check(exists(s.path("precious/keep.txt")), "a link inside a removed directory was removed, not followed");
  check(exists(base + "/20261130-100000/frames.bin"), "a directory without the marker is never removed");
  check(exists(base + "/20261128-100000") && exists(s.path("precious/.rover-run")), "a link to a directory is never followed or removed");
  check(exists(base + "/notes.txt") && exists(base + "/20261201-100000.tar"), "other files are left");
  log.clear();
  check_eq(run_dirs::prune(base, 0, "20261203-100000", &log), 1, "everything but the protected directory goes when the budget is 0");
  check(exists(base + "/20261203-100000"), "the protected directory stays");

  // a marked directory with something in it that this recorder never makes is left alone
  const std::string odd = make_run(base, "20261204-100000", 100);
  write_file(odd + "/mine.txt", "x");
  check_eq(run_dirs::prune(base, 0, "", &log), 1, "(the protected one goes now)");
  check(exists(odd) && log.find("did not make") != std::string::npos, "a directory holding other files is kept, with the reason");
  check_eq(run_dirs::prune(s.path("nowhere"), 0, "", &log), 0, "a missing directory is nothing to prune");
}

// ------------------------------------------------------------------------------------------------------------------
void test_observer() {
  Scratch s;
  RunWriter w(1 << 20, 512, 500000000);
  RunRecorderConfig cfg;
  cfg.dir = s.path("rec");
  cfg.keep_bytes = 6000;
  cfg.map_id = "map-20261207-100000";
  cfg.map_dir = "/var/lib/rover/maps/map-20261207-100000";
  cfg.base_meta = {{"roverslam", "t"}};
  cfg.tail_ns = 50000000;
  RunRecorder rec(w, cfg);
  RunBegin b;
  b.boot_ns = boot_ns();
  b.by_command = true;
  b.request_id = 42;
  b.requester = "tom@mira maprun";
  b.has_box_asked = true;
  b.box_asked[0] = -1, b.box_asked[1] = -1, b.box_asked[2] = 2, b.box_asked[3] = 2;
  b.time_asked_s = 120;
  b.speed_asked_mps = 0.1f;
  b.box[2] = 2, b.box[3] = 2, b.time_limit_s = 120, b.cruise_mps = 0.1, b.creep_mps = 0.06;
  std::string note;
  const std::string dir = rec.run_begin(b, &note);
  check(!dir.empty() && note.empty(), "a run's directory is made");
  check(exists(dir + "/.rover-run") && exists(dir + "/run.txt"), "with its marker and run.txt");
  const std::string name = dir.substr(dir.rfind('/') + 1);
  check(run_dirs::is_run_name(name.c_str()) && name.size() == 15, "named by the UTC stamp", static_cast<long long>(name.size()), 15);
  const std::string j = jpeg(1);
  for (int i = 0; i < 20; ++i) {
    w.frame(reinterpret_cast<const unsigned char*>(j.data()), j.size(), boot_ns(), boot_ns());
    ::usleep(5000);
  }
  RunEnd e;
  e.boot_ns = boot_ns();
  e.end = 3;
  e.end_name = "stopped_by_request";
  e.text = "stopped by request";
  e.elapsed_s = 12.5;
  e.path_m = 3.25;
  e.legs = 4;
  rec.run_end(e);
  const std::int64_t t_end = boot_ns();
  while (boot_ns() - t_end < 150000000) {
    w.frame(reinterpret_cast<const unsigned char*>(j.data()), j.size(), boot_ns(), boot_ns());
    ::usleep(5000);
  }
  check(!w.recording_run(), "the recording closed after the tail");
  rover::RecordingReader rd;
  const Counts c = read_back(dir, &rd);
  check(c.error.empty() && c.frames >= 20, "the recording is there and replays", c.frames, 20);
  check(rd.meta("run_asked_box") == "-1 -1 2 2" && rd.meta("run_asked_time_limit_s") == "120" && rd.meta("run_request_id") == "42", "meta has the command's limits");
  check(rd.meta("run_map_id") == "map-20261207-100000" && rd.meta("run_map_dir_name") == "map-20261207-100000", "meta names the map");
  check(rd.meta("run_end_reason") == "stopped_by_request" && rd.meta("roverslam") == "t", "meta has the end reason and the base lines");
  std::vector<unsigned char> txt;
  std::uint64_t sz = 0;
  std::string err;
  rover::recording_detail::slurp(dir + "/run.txt", txt, sz, err);
  const std::string run_txt(txt.begin(), txt.end());
  check(run_txt.find("end_reason=stopped_by_request") != std::string::npos && run_txt.find("state=ended") != std::string::npos &&
            run_txt.find("asked_speed_cap_mps=0.1") != std::string::npos && run_txt.find("map_dir_name=map-20261207-100000") != std::string::npos,
        "run.txt holds the limits, the map and the end");

  // odom.csv: rows while the recording is on
  FrameResult r;
  r.t_ns = boot_ns();
  rec.odom_row(r);
  rec.finish();
  check(exists(dir + "/odom.csv"), "odom.csv is in the run's directory");

  // the budget at the next start: the run above is over 6000 bytes of frames, so it goes
  check(c.frames * 600 > 6000, "(the first run is over the budget)");
  RunBegin b2 = b;
  std::this_thread::sleep_for(std::chrono::milliseconds(1100));  // (a new stamp: two runs in one second would share a name)
  const std::string dir2 = rec.run_begin(b2, &note);
  check(!dir2.empty() && !exists(dir), "the oldest run was removed before the next one opened");
  w.close();

  // a directory that cannot be made: no recording, the words for the answer, no throw
  if (::geteuid() != 0) {
    const std::string locked = s.path("locked");
    ::mkdir(locked.c_str(), 0555);
    RunRecorderConfig bad = cfg;
    bad.dir = locked + "/rec";
    RunRecorder rec2(w, bad);
    note.clear();
    check(rec2.run_begin(b, &note).empty() && note.find("NOT recorded") != std::string::npos, "an unwritable directory: not recorded, and says so");
    ::chmod(locked.c_str(), 0755);
  }
}

// ------------------------------------------------------------------------------------------------------------------
// What it costs: the recorder thread's CPU for the camera's frames (648 x 486, about 40 KB, 15 a second) and the IMU's reports (300 a
// second, 20 bytes), idle (the pre-roll) and recording (the files), and the bytes a minute it writes.
void bench() {
  Scratch s;
  RunWriter w;
  const std::string j = jpeg(1, 40000);
  const unsigned char imu[20] = {2};
  const auto cpu = [] {
    timespec ts;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) / 1e9;
  };
  const auto second = [&](std::int64_t* t) {  // one second of input
    for (int f = 0; f < 15; ++f) {
      w.frame(reinterpret_cast<const unsigned char*>(j.data()), j.size(), *t, *t);
      for (int k = 0; k < 20; ++k) w.event(16, *t, imu, sizeof imu);
      *t += 66666667;
    }
  };
  std::int64_t t = boot_ns();
  double c0 = cpu();
  for (int i = 0; i < 200; ++i) second(&t);
  const double idle = (cpu() - c0) / 200;
  const std::string d = s.path("20261207-100000");
  ::mkdir(d.c_str(), 0777);
  w.begin_run(d, {});
  second(&t);
  c0 = cpu();
  for (int i = 0; i < 60; ++i) second(&t);
  w.flush();
  const double rec = (cpu() - c0) / 60;
  w.close();
  std::uint64_t bytes = 0;
  for (const char* n : {"frames.bin", "frames.idx", "events.bin", "meta.txt"}) {
    struct stat st;
    if (::stat((d + "/" + n).c_str(), &st) == 0) bytes += static_cast<std::uint64_t>(st.st_size);
  }
  std::printf("idle (pre-roll): %.2f ms of CPU for each second of input (%.2f %% of a core)\n", idle * 1e3, idle * 100);
  std::printf("recording:       %.2f ms of CPU for each second of input (%.2f %% of a core, page cache writes; fsync is not asked for)\n", rec * 1e3, rec * 100);
  std::printf("bytes:           %.1f MB a minute for 15 x 40 KB frames and 300 x 36 B events a second\n", static_cast<double>(bytes) / 61.0 * 60.0 / 1e6);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 1 && std::strcmp(argv[1], "--bench") == 0) {
    bench();
    return 0;
  }
  test_preroll();
  test_writer_runs();
  test_whole_process_keeps_failing_as_before();
  test_budget();
  test_observer();
  if (failures != 0) {
    std::fprintf(stderr, "%d check(s) failed\n", failures);
    return 1;
  }
  std::puts("run recording: ok");
  return 0;
}
