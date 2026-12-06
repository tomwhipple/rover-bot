// slam-replay: runs roverslam's library over a recording, the way roverslam feeds it live, and writes
// what it says about every frame (docs/slam.md "Building it without the rover", rover-bot#38). It
// reads; it never writes into the recording.
//
//   slam-replay DIR [--csv FILE] [--summary FILE] [--conf FILE] [--threads N] [--time]
//                   [--from S] [--to S] [--decoder tj|libjpeg]
//
// The JPEG decode is libturbojpeg's where turbojpeg.h was there to build with (the Pi's cross-build),
// and libjpeg's own API (jpeglib.h, the same libjpeg-turbo code) where only that exists (the lab
// server): the same half-size grey image either way. Two runs give byte-identical files; --time adds
// the stage times, which are the machine's and differ from run to run.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "replay.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

namespace {

const char* const kUsage =
    "usage: slam-replay DIR [--csv FILE] [--odom FILE] [--summary FILE] [--conf FILE] [--threads N] [--time]\n"
    "                       [--from S] [--to S] [--decoder tj|libjpeg]\n"
    "Runs the roverslam library over the recording DIR and writes, for every frame, what the front end\n"
    "found (--csv; '-' is stdout), what the odometry filter made of it (--odom; columns in\n"
    "pi/slam/odom_csv.hpp) and a summary (--summary, default stdout).\n"
    "  --conf FILE     settings in the format of /etc/rover.conf (default: ROVER_CONF, else /etc/rover.conf)\n"
    "  --threads N     OpenCV's threads (default slam_cv_threads, 2); the results do not depend on it\n"
    "  --time          add the stage times (microseconds) to the CSV and the cost to the summary\n"
    "  --from S --to S replay only this part, seconds from the recording's first item\n"
    "  --set KEY=VALUE a setting of /etc/rover.conf for this run (e.g. slam_pan_lag_ms=40, slam_gyro_sign=-1); may repeat\n"
    "  --param K=V     a front-end parameter (FrontEndParams in front_end.hpp: corner_min_eig, fb_px, still_px,\n"
    "                  ransac_tol_px, min_kept, floor_gap_px, far_gap_px, the cell sizes, lk_levels, lk_window); may repeat\n"
    "  --decoder NAME  tj (libturbojpeg) or libjpeg, whichever this build has (default: tj, else libjpeg)\n";

bool to_double(const char* s, double* out) {
  char* end = nullptr;
  *out = std::strtod(s, &end);
  return end != s && *end == '\0' && *out >= 0;
}

// "name=value" for one of the front end's parameters (rover::slam::FrontEndParams); false when the name
// or the value is not one.
bool set_param(rover::slam::FrontEndParams* p, const std::string& kv) {
  const std::size_t eq = kv.find('=');
  if (eq == std::string::npos) return false;
  const std::string k = kv.substr(0, eq);
  double d = 0;
  if (!to_double(kv.c_str() + eq + 1, &d)) return false;
  const int i = static_cast<int>(d);
  if (k == "corner_min_eig") p->corner_min_eig = d;
  else if (k == "fb_px") p->fb_px = d;
  else if (k == "still_px") p->still_px = d;
  else if (k == "ransac_tol_px") p->ransac_tol_px = d;
  else if (k == "floor_max_range_m") p->floor_max_range_m = d;
  else if (k == "min_kept") p->min_kept = i;
  else if (k == "floor_gap_px") p->floor_gap_px = i;
  else if (k == "far_gap_px") p->far_gap_px = i;
  else if (k == "floor_cell_w") p->floor_cell_w = i;
  else if (k == "floor_cell_h") p->floor_cell_h = i;
  else if (k == "far_cell_w") p->far_cell_w = i;
  else if (k == "far_cell_h") p->far_cell_h = i;
  else if (k == "lk_levels") p->lk_levels = i;
  else if (k == "lk_window") p->lk_window = i;
  else return false;
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  using namespace rover::slam;
  if (argc < 2 || std::strcmp(argv[1], "--help") == 0 || std::strcmp(argv[1], "-h") == 0) {
    std::fputs(kUsage, argc < 2 ? stderr : stdout);
    return argc < 2 ? 2 : 0;
  }
  std::string dir = argv[1], csv, odom_csv, summary, conf_path, decoder_name;
  bool timing = false;
  rover::slam::FrontEndParams front;
  std::vector<std::pair<std::string, std::string>> overrides;
  int threads = -1;
  double from_s = 0, to_s = 0;
  for (int i = 2; i < argc; ++i) {
    const std::string_view a = argv[i];
    const auto val = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
    const char* v = nullptr;
    if (a == "--time") {
      timing = true;
    } else if (a == "--csv" || a == "--odom" || a == "--summary" || a == "--conf" || a == "--decoder") {
      v = val();
      if (v == nullptr || *v == '\0') {
        std::fputs(kUsage, stderr);
        return 2;
      }
      (a == "--csv" ? csv : a == "--odom" ? odom_csv : a == "--summary" ? summary : a == "--conf" ? conf_path : decoder_name) = v;
    } else if (a == "--set") {
      v = val();
      const std::string kv = v != nullptr ? v : "";
      const std::size_t eq = kv.find('=');
      if (eq == std::string::npos || eq == 0) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      overrides.emplace_back(kv.substr(0, eq), kv.substr(eq + 1));
    } else if (a == "--param") {
      v = val();
      if (v == nullptr || !set_param(&front, v)) {
        std::fputs(kUsage, stderr);
        return 2;
      }
    } else if (a == "--threads" || a == "--from" || a == "--to") {
      v = val();
      double d = 0;
      if (v == nullptr || !to_double(v, &d) || (a == "--threads" && d > 4)) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      if (a == "--threads") threads = static_cast<int>(d);
      else if (a == "--from") from_s = d;
      else to_s = d;
    } else {
      std::fputs(kUsage, stderr);
      return 2;
    }
  }
  if (!conf_path.empty()) setenv("ROVER_CONF", conf_path.c_str(), 1);
  rover_conf::Conf conf = rover_conf::read("slam-replay");
  for (const auto& kv : overrides) {
    if (conf.count(kv.first) == 0) {
      std::fprintf(stderr, "slam-replay: --set: unknown setting %s\n", kv.first.c_str());
      return 2;
    }
    conf[kv.first] = kv.second;  // not range-checked: a tool for trying values (the file is checked when read)
  }

  ReplayOptions opt;
  opt.core = core_config_from(conf);
  opt.front = front;
  opt.threads = threads >= 0 ? threads : std::stoi(conf.at("slam_cv_threads"));
  opt.timing = timing;
  opt.from_s = from_s;
  opt.to_s = to_s;

#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder tj;
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
  LibjpegDecoder lj;
#endif
  GreyDecoder* dec = nullptr;
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  if (decoder_name.empty() || decoder_name == "tj") dec = tj.ok() ? &tj : nullptr;
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
  if (dec == nullptr && (decoder_name.empty() || decoder_name == "libjpeg")) dec = &lj;
#endif
  if (dec == nullptr) {
    std::fprintf(stderr, "slam-replay: no JPEG decoder%s in this build\n", decoder_name.empty() ? "" : (" '" + decoder_name + "'").c_str());
    return 1;
  }
  opt.decoder = dec;

  std::FILE* csv_file = nullptr;
  if (!csv.empty()) {
    csv_file = csv == "-" ? stdout : std::fopen(csv.c_str(), "w");
    if (csv_file == nullptr) {
      std::perror(csv.c_str());
      return 1;
    }
  }
  std::unique_ptr<CsvSink> csv_sink;  // its constructor writes the header
  if (csv_file != nullptr) csv_sink = std::make_unique<CsvSink>(csv_file, timing);
  std::FILE* odom_file = nullptr;
  if (!odom_csv.empty()) {
    odom_file = odom_csv == "-" ? stdout : std::fopen(odom_csv.c_str(), "w");
    if (odom_file == nullptr) {
      std::perror(odom_csv.c_str());
      return 1;
    }
  }
  std::unique_ptr<OdomCsvSink> odom_sink;
  if (odom_file != nullptr) odom_sink = std::make_unique<OdomCsvSink>(odom_file);
  TeeSink tee(csv_sink.get(), odom_sink.get());

  const ReplayResult r = replay_recording(dir, opt, &tee);
  if (csv_file != nullptr && csv_file != stdout) std::fclose(csv_file);
  if (odom_file != nullptr && odom_file != stdout) std::fclose(odom_file);
  if (!r.ok) {
    std::fprintf(stderr, "slam-replay: %s\n", r.error.c_str());
    return 1;
  }
  std::FILE* out = stdout;
  if (!summary.empty()) {
    out = std::fopen(summary.c_str(), "w");
    if (out == nullptr) {
      std::perror(summary.c_str());
      return 1;
    }
  }
  print_replay_summary(out, dir, opt, r);
  if (out != stdout) std::fclose(out);
  return 0;
}
