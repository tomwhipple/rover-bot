// slam-rest-check: the rest check (rest_check.hpp) over recordings and JPEG files, for choosing and for the record
// docs/2026-12-10-continue-map.md. It reads recordings and never writes into them.
//
//   slam-rest-check scan DIR [--step S]            one line each S seconds (default 1): time, the head's pan, the pose, the speed
//   slam-rest-check cut DIR T_S OUT.jpg            the frame nearest T_S seconds into the recording, as a JPEG file; prints its pan and pose
//   slam-rest-check cmp A.jpg PAN_A B.jpg PAN_B [normal|tight] [--time]
//                                                  the check on two files (pans to the left, degrees); prints the numbers and the verdict
//
// A frame's pan is State's applied pan at t - slam_pan_lag, times the pan sign (positive to the left), as roverslam's keyframes have it.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "home_marker_replay.hpp"
#include "orb_describer.hpp"
#include "rest_check.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

namespace {

using namespace rover::slam;

constexpr std::size_t kMaxFullGrey = static_cast<std::size_t>(1280) * 960;

bool read_file(const std::string& path, std::vector<unsigned char>* out) {
  std::ifstream f(path, std::ios::binary);
  if (!f) return false;
  out->assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
  return !out->empty();
}

struct Pans {
  std::vector<std::pair<std::int64_t, double>> v;
  bool at(std::int64_t t, double* deg) const {
    if (v.empty()) return false;
    auto it = std::upper_bound(v.begin(), v.end(), std::make_pair(t, 1e300));
    if (it == v.begin()) return false;
    const auto a = *(it - 1);
    if (it == v.end()) {
      if (t - a.first > 150000000) return false;
      *deg = a.second;
      return true;
    }
    const double span = static_cast<double>(it->first - a.first);
    const double f = span > 0 ? static_cast<double>(t - a.first) / span : 0.0;
    *deg = a.second + (it->second - a.second) * f;
    return true;
  }
};

bool load_pans(const std::string& dir, Pans* p, std::int64_t* t_first, std::string* err) {
  rover::RecordingReader rd;
  if (!rd.open(dir, *err)) return false;
  rover::Item it;
  bool first = true;
  while (rd.next(it)) {
    if (first) {
      *t_first = it.boot_ns;
      first = false;
    }
    if (it.is_frame || it.kind != kEvState) continue;
    BusState s;
    if (decode_state(it.data, it.size, &s) && s.have_pan) p->v.emplace_back(it.boot_ns, static_cast<double>(s.pan_applied_deg));
  }
  return true;
}

GreyDecoder* make_decoder() {
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  static TjDecoder d;
  return d.ok() ? static_cast<GreyDecoder*>(&d) : nullptr;
#elif defined(ROVERSLAM_HAVE_LIBJPEG)
  static LibjpegDecoder d;
  return &d;
#else
  return nullptr;
#endif
}

int cmd_scan(int argc, char** argv) {
  if (argc < 3) return 64;
  const std::string dir = argv[2];
  double step = 1.0;
  for (int i = 3; i + 1 < argc; ++i)
    if (std::strcmp(argv[i], "--step") == 0) step = std::atof(argv[i + 1]);
  const CoreConfig core = home_core_config();
  Pans pans;
  std::int64_t t0 = 0;
  std::string err;
  if (!load_pans(dir, &pans, &t0, &err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 1;
  }
  std::map<std::int64_t, OdomPose> poses;
  load_odom_poses(dir + "/odom.csv", &poses);
  rover::RecordingReader rd;
  rd.open(dir, err);
  rover::Item it;
  double next = 0;
  while (rd.next(it)) {
    if (!it.is_frame) continue;
    const double t = static_cast<double>(it.boot_ns - t0) / 1e9;
    if (t < next) continue;
    next = t + step;
    double pan = 0;
    const bool hp = pans.at(it.boot_ns - core.pan_lag_ns, &pan);
    const auto pi = poses.find(it.boot_ns);
    if (pi == poses.end()) std::printf("t %.1f pan %s%.1f pose -\n", t, hp ? "" : "?", core.pan_sign * pan);
    else std::printf("t %.1f pan %s%.1f x %.3f y %.3f h %.1f\n", t, hp ? "" : "?", core.pan_sign * pan, pi->second.x, pi->second.y, pi->second.heading * 180 / kPi);
  }
  return 0;
}

int cmd_cut(int argc, char** argv) {
  if (argc < 5) return 64;
  const std::string dir = argv[2];
  const double want = std::atof(argv[3]);
  const CoreConfig core = home_core_config();
  Pans pans;
  std::int64_t t0 = 0;
  std::string err;
  if (!load_pans(dir, &pans, &t0, &err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 1;
  }
  std::map<std::int64_t, OdomPose> poses;
  load_odom_poses(dir + "/odom.csv", &poses);
  rover::RecordingReader rd;
  rd.open(dir, err);
  rover::Item it;
  std::int64_t best_t = 0;
  double best_d = 1e18;
  std::vector<unsigned char> best;
  while (rd.next(it)) {
    if (!it.is_frame) continue;
    const double d = std::fabs(static_cast<double>(it.boot_ns - t0) / 1e9 - want);
    if (d < best_d) {
      best_d = d;
      best_t = it.boot_ns;
      best.assign(it.data, it.data + it.size);
    }
  }
  if (best.empty()) return 1;
  std::FILE* f = std::fopen(argv[4], "wb");
  if (f == nullptr) return 1;
  std::fwrite(best.data(), 1, best.size(), f);
  std::fclose(f);
  double pan = 0;
  const bool hp = pans.at(best_t - core.pan_lag_ns, &pan);
  std::printf("%s: t %.2f s, %zu bytes, pan %s%.2f deg", argv[4], static_cast<double>(best_t - t0) / 1e9, best.size(), hp ? "" : "?", core.pan_sign * pan);
  const auto pi = poses.find(best_t);
  if (pi != poses.end()) std::printf(", pose x %.3f y %.3f heading %.1f deg", pi->second.x, pi->second.y, pi->second.heading * 180 / kPi);
  std::printf("\n");
  return 0;
}

bool features_of(GreyDecoder* dec, KeyframeDescriber* orb, const std::string& path, FeatureSet* fs, double* ms) {
  std::vector<unsigned char> jpeg;
  if (!read_file(path, &jpeg)) return false;
  std::vector<unsigned char> grey(kMaxFullGrey);
  int w = 0, h = 0;
  if (!dec->decode_full_grey(jpeg.data(), jpeg.size(), grey.data(), grey.size(), &w, &h)) return false;
  const auto t0 = std::chrono::steady_clock::now();
  const bool ok = orb->describe(grey.data(), w, h, fs);
  *ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return ok;
}

int cmd_cmp(int argc, char** argv) {
  if (argc < 6) return 64;
  GreyDecoder* dec = make_decoder();
  if (dec == nullptr) return 1;
  const std::unique_ptr<KeyframeDescriber> orb = make_orb_describer(500);
  FeatureSet a, b;
  double ma = 0, mb = 0;
  if (!features_of(dec, orb.get(), argv[2], &a, &ma) || !features_of(dec, orb.get(), argv[4], &b, &mb)) {
    std::fputs("cannot read or describe a frame\n", stderr);
    return 1;
  }
  RestCheckParams p;
  const CoreConfig core = home_core_config();
  p.cam.f = core.camera.focal_px_full;
  p.cam.tilt_rad = core.camera.tilt_deg * kPi / 180.0;
  p.cam.roll_rad = core.camera.roll_deg * kPi / 180.0;
  p.cam_width = core.camera.full_width;
  const bool tight = argc > 6 && std::strcmp(argv[6], "tight") == 0;
  const auto t0 = std::chrono::steady_clock::now();
  const RestVerdict v = judge_rest(a, std::atof(argv[3]), b, std::atof(argv[5]), !tight, p);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::printf("%s | %s | orb %.0f+%.0f ms, match %.0f ms\n", v.agree ? "AGREE" : "DIFFER", v.why.c_str(), ma, mb, ms);
  return v.agree ? 0 : 3;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fputs("usage: slam-rest-check scan DIR [--step S] | cut DIR T_S OUT.jpg | cmp A.jpg PAN_A B.jpg PAN_B [normal|tight]\n", stderr);
    return 64;
  }
  if (std::strcmp(argv[1], "scan") == 0) return cmd_scan(argc, argv);
  if (std::strcmp(argv[1], "cut") == 0) return cmd_cut(argc, argv);
  if (std::strcmp(argv[1], "cmp") == 0) return cmd_cmp(argc, argv);
  return 64;
}
