// slam-pitch: the body's pitch from the IMU over recordings, in bins of time (docs/2026-12-12-drive-scale.md). Plain C++, no OpenCV.
//
//   slam-pitch [--bin-ms N] DIR [DIR ...]      one line per bin: dir, boot time of the bin (s), pitch down from the accelerometer (deg), from the game rotation
//                                              vector (deg), roll right from the accelerometer (deg), the accelerometer's samples in the bin
//
// pitch down: positive when the nose is lower than the tail (attitude.hpp's convention): -atan2(ax, hypot(ay, az)) of the accelerometer; for the
// quaternion the same from its up row (2(xz - wy), 2(yz + wx), 1 - 2(x^2 + y^2)), which is gravity in the body frame. The mean of the bin, no gate:
// a bin is the reader's to judge (the driven frames' own times are in odom.csv).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "../vision/recording.hpp"
#include "slam_lib.hpp"

namespace {
constexpr double kDeg = 180.0 / 3.14159265358979323846;

struct Bin {
  double pa = 0, ra = 0, pg = 0;
  int na = 0, ng = 0;
};
}  // namespace

int main(int argc, char** argv) {
  double bin_ms = 250.0;
  int first = 1;
  if (argc > 2 && std::strcmp(argv[1], "--bin-ms") == 0) {
    bin_ms = std::atof(argv[2]);
    first = 3;
  }
  if (first >= argc || bin_ms <= 0) {
    std::fputs("usage: slam-pitch [--bin-ms N] DIR [DIR ...]\n", stderr);
    return 2;
  }
  int bad = 0;
  for (int a = first; a < argc; ++a) {
    rover::RecordingReader rd;
    std::string err;
    if (!rd.open(argv[a], err)) {
      std::fprintf(stderr, "slam-pitch: %s: %s\n", argv[a], err.c_str());
      ++bad;
      continue;
    }
    rover::Item it;
    const std::int64_t bin_ns = static_cast<std::int64_t>(bin_ms * 1e6);
    std::int64_t cur = -1;
    Bin b;
    auto flush = [&]() {
      if (cur >= 0 && b.na > 0)
        std::printf("%s %.3f %.3f %.3f %.3f %d\n", argv[a], static_cast<double>(cur * bin_ns + bin_ns / 2) / 1e9, b.pa / b.na,
                    b.ng > 0 ? b.pg / b.ng : 0.0, b.ra / b.na, b.na);
      b = Bin();
    };
    while (rd.next(it)) {
      if (it.is_frame || it.kind != rover::slam::kEvImu) continue;
      rover::slam::ImuMsg m;
      if (!rover::slam::decode_imu(it.boot_ns, it.data, it.size, &m) || m.kind != 0) continue;
      if (m.report_id != 0x01 && m.report_id != 0x08) continue;
      const std::int64_t k = m.t_ns / bin_ns;
      if (k != cur) {
        flush();
        cur = k;
      }
      if (m.report_id == 0x01) {
        const double ax = m.v[0], ay = m.v[1], az = m.v[2];
        b.pa += -std::atan2(ax, std::hypot(ay, az)) * kDeg;
        b.ra += std::atan2(ay, az) * kDeg;
        ++b.na;
      } else {
        const double x = m.v[0], y = m.v[1], z = m.v[2], w = m.v[3];
        const double ux = 2.0 * (x * z - w * y), uy = 2.0 * (y * z + w * x), uz = 1.0 - 2.0 * (x * x + y * y);
        b.pg += -std::atan2(ux, std::hypot(uy, uz)) * kDeg;
        ++b.ng;
      }
    }
    flush();
  }
  return bad == 0 ? 0 : 1;
}
