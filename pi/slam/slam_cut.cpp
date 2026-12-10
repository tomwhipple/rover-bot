// slam-cut: copies a part of a roverslam recording into a new one: the frames, IMU samples, restarts
// and bus messages whose boot-clock times fall in a window. For test data (pi/slam/testdata) and for
// looking at one event of a long recording.
//
//   slam-cut DIR START END OUTDIR [--preroll S]
//
// START and END are seconds from the recording's first item. Frames are copied from START; the other
// items from START - preroll (default 0.5 s), so that the first frame's gyro interval and State
// interpolation have their data. OUTDIR must not hold a recording.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>

#include "../vision/recording.hpp"

int main(int argc, char** argv) {
  if (argc < 5) {
    std::fputs("usage: slam-cut DIR START END OUTDIR [--preroll S]   (seconds from the first item)\n", stderr);
    return 2;
  }
  char* end = nullptr;
  const double start = std::strtod(argv[2], &end);
  if (end == argv[2] || *end != '\0' || start < 0) return 2;
  const double stop = std::strtod(argv[3], &end);
  if (end == argv[3] || *end != '\0' || stop <= start) return 2;
  double preroll = 0.5;
  if (argc >= 7 && std::strcmp(argv[5], "--preroll") == 0) preroll = std::strtod(argv[6], nullptr);

  rover::RecordingReader rd;
  std::string err;
  if (!rd.open(argv[1], err)) {
    std::fprintf(stderr, "slam-cut: %s\n", err.c_str());
    return 1;
  }
  rover::RecordingWriter wr;
  if (!wr.open(argv[4], err)) {
    std::fprintf(stderr, "slam-cut: %s\n", err.c_str());
    return 1;
  }
  wr.meta("roverslam", rd.meta("roverslam"));
  wr.meta("cut_from", argv[1]);
  wr.meta("cut_start_s", argv[2]);
  wr.meta("cut_end_s", argv[3]);
  for (const char* k : {"host", "imu_status", "robot_id", "stream_url"}) {
    const std::string v = rd.meta(k);
    if (!v.empty()) wr.meta(k, v);
  }

  rover::Item it;
  bool first = true;
  std::int64_t t0 = 0;
  std::uint64_t frames = 0, events = 0;
  std::int64_t first_frame_ns = 0, last_frame_ns = 0;
  while (rd.next(it)) {
    if (first) {
      t0 = it.boot_ns;
      first = false;
    }
    const double t = static_cast<double>(it.boot_ns - t0) / 1e9;
    if (t > stop) break;
    if (it.is_frame) {
      if (t < start) continue;
      wr.frame(it.data, it.size, it.boot_ns, it.arrival_ns);
      if (frames == 0) first_frame_ns = it.boot_ns;
      last_frame_ns = it.boot_ns;
      ++frames;
    } else {
      if (t < start - preroll) continue;
      wr.event(it.kind, it.boot_ns, it.data, static_cast<std::uint32_t>(it.size));
      ++events;
    }
  }
  wr.meta("frames_in_cut", std::to_string(frames));
  wr.meta("events_in_cut", std::to_string(events));
  wr.close();
  // A recording of an exploring run has the filter's pose for every frame in odom.csv (first column t_ns, the frame's boot time): the rows of the
  // copied frames go with the cut (the home marker's tests read them: pi/slam/home_marker_replay.hpp).
  if (frames > 0) {
    std::ifstream in(std::string(argv[1]) + "/odom.csv");
    if (in) {
      std::ofstream out(std::string(argv[4]) + "/odom.csv");
      std::string line;
      std::uint64_t rows = 0;
      if (std::getline(in, line)) out << line << '\n';
      while (std::getline(in, line)) {
        const long long t = std::strtoll(line.c_str(), nullptr, 10);
        if (t >= first_frame_ns && t <= last_frame_ns) {
          out << line << '\n';
          ++rows;
        }
      }
      std::printf("slam-cut: %llu odom.csv rows\n", static_cast<unsigned long long>(rows));
    }
  }
  std::printf("slam-cut: %llu frames, %llu events to %s\n", static_cast<unsigned long long>(frames), static_cast<unsigned long long>(events),
              argv[4]);
  return 0;
}
