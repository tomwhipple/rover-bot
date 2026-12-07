// A small tool around pi/slam/pan_mount_fit.hpp: fits the head's mount from a text file of measured camera
// attitudes (rover-bot#39). Not part of the build; compile it by hand:
//
//   g++ -std=c++17 -O2 -Wall -Wextra -I pi/slam -o /tmp/pan_mount_fit_cli tools/pan_mount_fit_cli.cpp
//   /tmp/pan_mount_fit_cli samples.csv [--gain G] [--min-inliers N] [--max-pan DEG] [--rec PREFIX] [--weights]
//
// Input lines (tools/pan_mount_samples.py, tools/pan_mount_vertical_samples.py): `recording pan_deg pitch_down_deg
// roll_deg heading_deg|nan weight`. --gain fixes the gain at G (headings are then ignored); without it a sample with a
// heading takes part in the fit (and then the gain is fitted too when the rule of the header allows). --min-inliers
// drops lines whose weight (the vertical-line inliers or frame count) is smaller; --max-pan drops pans beyond +-DEG;
// --rec keeps the recordings whose name starts with PREFIX. --weights repeats a sample round(weight / 10) times
// (at least once), a crude weighting. Prints the fit in degrees and the residual of every sample.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "pan_mount_fit.hpp"

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: pan_mount_fit_cli samples.csv [--gain G] [--min-inliers N] [--max-pan DEG] [--rec PREFIX] [--weights]\n");
    return 2;
  }
  double gain = 0;
  bool fixed_gain = false, weights = false;
  int min_w = 0;
  double max_pan = 1e9;
  std::string rec_prefix;
  for (int i = 2; i < argc; ++i) {
    if (!std::strcmp(argv[i], "--gain") && i + 1 < argc) {
      gain = std::atof(argv[++i]);
      fixed_gain = true;
    } else if (!std::strcmp(argv[i], "--min-inliers") && i + 1 < argc) {
      min_w = std::atoi(argv[++i]);
    } else if (!std::strcmp(argv[i], "--max-pan") && i + 1 < argc) {
      max_pan = std::atof(argv[++i]);
    } else if (!std::strcmp(argv[i], "--rec") && i + 1 < argc) {
      rec_prefix = argv[++i];
    } else if (!std::strcmp(argv[i], "--weights")) {
      weights = true;
    }
  }
  std::FILE* f = std::fopen(argv[1], "r");
  if (f == nullptr) {
    std::perror(argv[1]);
    return 2;
  }
  const double d2r = 3.14159265358979323846 / 180.0;
  std::vector<rover::slam::MountSample> s;
  std::vector<std::string> names;
  char name[128], hd[64];
  double pan, pitch, roll;
  int w;
  while (std::fscanf(f, "%127s %lf %lf %lf %63s %d", name, &pan, &pitch, &roll, hd, &w) == 6) {
    if (w < min_w || std::fabs(pan) > max_pan || std::strncmp(name, rec_prefix.c_str(), rec_prefix.size()) != 0) continue;
    rover::slam::MountSample m;
    m.pan = pan * d2r;
    m.pitch_down = pitch * d2r;
    m.roll = roll * d2r;
    m.has_heading = !fixed_gain && std::strcmp(hd, "nan") != 0;
    m.heading = m.has_heading ? std::atof(hd) * d2r : 0.0;
    const int reps = weights ? (w / 10 > 1 ? w / 10 : 1) : 1;
    for (int r = 0; r < reps; ++r) {
      s.push_back(m);
      names.push_back(name);
    }
  }
  std::fclose(f);
  rover::slam::PanMount start;
  if (fixed_gain) start.gain = gain;
  rover::slam::MountFit fit;
  if (!rover::slam::fit_pan_mount(s.data(), s.size(), start, &fit)) {
    std::printf("fit refused (%zu samples)\n", s.size());
    return 1;
  }
  const double r2d = 1.0 / d2r;
  std::printf("%zu samples, %d iterations, rms %.3f deg, gain %s\n", s.size(), fit.iterations, fit.rms_rad * r2d,
              fit.gain_fitted ? "fitted" : "fixed");
  std::printf("axis_pitch %+.2f +- %.2f  axis_roll %+.2f +- %.2f  mount_pitch %+.2f +- %.2f  mount_roll %+.2f +- %.2f  gain %.4f +- %.4f (deg)\n",
              fit.mount.axis_pitch * r2d, fit.sigma[0] * r2d, fit.mount.axis_roll * r2d, fit.sigma[1] * r2d,
              fit.mount.mount_pitch * r2d, fit.sigma[2] * r2d, fit.mount.mount_roll * r2d, fit.sigma[3] * r2d,
              fit.mount.gain, fit.sigma[4]);
  const rover::slam::CameraAttitude a0 = rover::slam::camera_attitude(fit.mount, 0.0);
  const rover::slam::CameraAttitude a45 = rover::slam::camera_attitude(fit.mount, 45.0 * d2r);
  const rover::slam::CameraAttitude am30 = rover::slam::camera_attitude(fit.mount, -30.0 * d2r);
  std::printf("attitude: pan -30 pitch %+.2f roll %+.2f | pan 0 pitch %+.2f roll %+.2f | pan +45 pitch %+.2f roll %+.2f\n",
              am30.pitch_down * r2d, am30.roll * r2d, a0.pitch_down * r2d, a0.roll * r2d, a45.pitch_down * r2d, a45.roll * r2d);
  for (std::size_t i = 0; i < s.size(); ++i) {
    const rover::slam::CameraAttitude a = rover::slam::camera_attitude(fit.mount, s[i].pan);
    std::printf("  %-20s pan %+6.1f  pitch %+5.2f (res %+5.2f)  roll %+5.2f (res %+5.2f)", names[i].c_str(), s[i].pan * r2d,
                s[i].pitch_down * r2d, (a.pitch_down - s[i].pitch_down) * r2d, s[i].roll * r2d, (a.roll - s[i].roll) * r2d);
    if (s[i].has_heading) std::printf("  heading %+6.2f (res %+5.2f)", s[i].heading * r2d, rover::slam::fit_wrap(a.heading - s[i].heading) * r2d);
    std::printf("\n");
  }
  return 0;
}
