// slam-info: what a roverslam recording holds. Runs on the lab server (or anywhere) against a copy of
// a recording (make slam-fetch); it reads, it never writes.
//
//   slam-info DIR...
#include <cstdio>
#include <cstring>
#include <string>

#include "recording_info.hpp"

int main(int argc, char** argv) {
  if (argc < 2 || std::strcmp(argv[1], "--help") == 0 || std::strcmp(argv[1], "-h") == 0) {
    std::fputs("usage: slam-info DIR...    what each roverslam recording holds: duration, frames, IMU, State, size\n",
               argc < 2 ? stderr : stdout);
    return argc < 2 ? 2 : 0;
  }
  int rc = 0;
  for (int i = 1; i < argc; ++i) {
    rover::slam::RecordingInfo info;
    std::string err;
    if (!rover::slam::analyze_recording(argv[i], &info, &err)) {
      std::fprintf(stderr, "slam-info: %s\n", err.c_str());
      rc = 1;
      continue;
    }
    rover::slam::print_info(stdout, info);
  }
  return rc;
}
