// slam-floor-diag: what the camera sees of the floor while the rover moves (rover-bot#42,
// docs/2026-12-07-floor-tracking-carpet.md). Reads a recording and, for every frame, writes one CSV row of
// measurements that separate the candidate causes of a weak floor fit: the picture's sharpness in the
// bands of the floor (motion blur), its brightness (exposure), the shift of each band against the frame before
// by phase correlation (what the picture did, whatever the corner tracker found), and the gyro's three axes
// integrated over the same interval (what the body did). It can also write frames as PGM files.
//
//   slam-floor-diag DIR OUT.csv [--dump N,M,...] [--dumpdir DIR]
//
// Plain diagnostics: nothing here is used by roverslam. Reads the recording; never writes into it.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "../vision/cv.hpp"
#include "../vision/recording.hpp"
#include "frame_source.hpp"
#include "messages.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

namespace {

struct Gyro {
  std::int64_t t;
  double w[3];
};

// Integral of the gyro axes over [a, b] (rad), the samples held until the next one.
void integrate(const std::vector<Gyro>& g, std::int64_t a, std::int64_t b, double out[3]) {
  out[0] = out[1] = out[2] = 0;
  if (g.size() < 2) return;
  for (std::size_t i = 0; i + 1 < g.size(); ++i) {
    const std::int64_t t0 = std::max(g[i].t, a), t1 = std::min(g[i + 1].t, b);
    if (t1 <= t0) continue;
    const double dt = static_cast<double>(t1 - t0) / 1e9;
    for (int k = 0; k < 3; ++k) out[k] += g[i].w[k] * dt;
  }
}

// Mean absolute Scharr gradient (grey levels per pixel) in rows [y0, y1) of the image, columns 10..w-10.
void gradient(const cv::Mat& img, int y0, int y1, double* gx, double* gy) {
  cv::Mat roi = img(cv::Range(y0, y1), cv::Range(10, img.cols - 10));
  cv::Mat dx, dy;
  cv::Scharr(roi, dx, CV_32F, 1, 0, 1.0 / 32.0);
  cv::Scharr(roi, dy, CV_32F, 0, 1, 1.0 / 32.0);
  *gx = cv::mean(cv::abs(dx))[0];
  *gy = cv::mean(cv::abs(dy))[0];
}

// The shift of band rows [y0, y1) of cur against prev (pixels; positive: cur's content is further right / down).
void shift_of(const cv::Mat& prev, const cv::Mat& cur, int y0, int y1, double* dx, double* dy, double* resp) {
  cv::Mat a, b;
  prev(cv::Range(y0, y1), cv::Range(10, prev.cols - 10)).convertTo(a, CV_32F);
  cur(cv::Range(y0, y1), cv::Range(10, cur.cols - 10)).convertTo(b, CV_32F);
  cv::Mat win;
  cv::createHanningWindow(win, a.size(), CV_32F);
  const cv::Point2d s = cv::phaseCorrelate(a, b, win, resp);
  *dx = s.x;
  *dy = s.y;
}

bool write_pgm(const std::string& path, const cv::Mat& m) {
  std::FILE* f = std::fopen(path.c_str(), "wb");
  if (f == nullptr) return false;
  std::fprintf(f, "P5\n%d %d\n255\n", m.cols, m.rows);
  for (int y = 0; y < m.rows; ++y) std::fwrite(m.ptr(y), 1, static_cast<std::size_t>(m.cols), f);
  std::fclose(f);
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  using namespace rover;
  using namespace rover::slam;
  if (argc < 3) {
    std::fputs("usage: slam-floor-diag DIR OUT.csv [--dump N,M,...] [--dumpdir DIR]\n", stderr);
    return 2;
  }
  std::vector<int> dump;
  std::string dumpdir = ".";
  for (int i = 3; i < argc; ++i) {
    if (std::strcmp(argv[i], "--dump") == 0 && i + 1 < argc) {
      for (char* p = std::strtok(argv[++i], ","); p != nullptr; p = std::strtok(nullptr, ",")) dump.push_back(std::atoi(p));
    } else if (std::strcmp(argv[i], "--dumpdir") == 0 && i + 1 < argc) {
      dumpdir = argv[++i];
    }
  }
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder tj;
  GreyDecoder* dec = &tj;
#else
  LibjpegDecoder lj;
  GreyDecoder* dec = &lj;
#endif
  cv::setNumThreads(2);

  std::vector<Gyro> gyro;
  {
    RecordingReader rd;
    std::string err;
    if (!rd.open(argv[1], err)) {
      std::fprintf(stderr, "slam-floor-diag: %s\n", err.c_str());
      return 1;
    }
    Item it;
    while (rd.next(it)) {
      if (it.is_frame || it.kind != kEvImu) continue;
      ImuMsg m;
      if (!decode_imu(it.boot_ns, it.data, it.size, &m) || m.kind != 0 || m.report_id != 0x02) continue;
      gyro.push_back(Gyro{m.t_ns, {static_cast<double>(m.v[0]), static_cast<double>(m.v[1]), static_cast<double>(m.v[2])}});
    }
  }

  RecordingReader rd;
  std::string err;
  if (!rd.open(argv[1], err)) return 1;
  std::FILE* out = std::fopen(argv[2], "w");
  if (out == nullptr) return 1;
  std::fputs("index,t_ns,dt_ms,mean,sd,full_gx,full_gy,nearA_gx,nearA_gy,nearB_gx,nearB_gy,nearC_gx,nearC_gy,gx_w,gy_w,gz_w,"
             "far_dx,far_dy,far_r,A_dx,A_dy,A_r,B_dx,B_dy,B_r,C_dx,C_dy,C_r,gyro_x_deg,gyro_y_deg,gyro_z_deg",
             out);
  // The gyro's x and z integrals over the frame's interval moved by an offset (ms): the camera's clock against the gyro's, and the
  // rolling shutter (each row is exposed a little later than the one above it).
  for (int o = -40; o <= 80; o += 10) std::fprintf(out, ",gx_o%d", o);
  for (int o = -40; o <= 80; o += 10) std::fprintf(out, ",gz_o%d", o);
  std::fputc('\n', out);
  std::vector<unsigned char> grey(kMaxGrey), full(std::size_t{648} * 486 + 64);
  cv::Mat prev;
  std::int64_t prev_t = 0;
  std::uint64_t index = 0;
  Item it;
  while (rd.next(it)) {
    if (!it.is_frame) continue;
    int w = 0, h = 0;
    if (!dec->decode_half_grey(it.data, it.size, grey.data(), grey.size(), &w, &h)) continue;
    cv::Mat cur(h, w, CV_8UC1);
    std::memcpy(cur.data, grey.data(), static_cast<std::size_t>(w) * static_cast<std::size_t>(h));
    int fw = 0, fh = 0;
    double fgx = 0, fgy = 0;
    if (dec->decode_full_grey(it.data, it.size, full.data(), full.size(), &fw, &fh)) {
      cv::Mat f(fh, fw, CV_8UC1, full.data());
      gradient(f, 2 * 166, 2 * 233, &fgx, &fgy);
    }
    cv::Scalar mean, sd;
    cv::meanStdDev(cur(cv::Range(166, 233), cv::Range(10, w - 10)), mean, sd);
    double ag[6];
    gradient(cur, 166, 190, &ag[0], &ag[1]);
    gradient(cur, 190, 212, &ag[2], &ag[3]);
    gradient(cur, 212, 233, &ag[4], &ag[5]);
    std::fprintf(out, "%llu,%lld,%.3f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f", static_cast<unsigned long long>(index),
                 static_cast<long long>(it.boot_ns), prev.empty() ? 0.0 : static_cast<double>(it.boot_ns - prev_t) / 1e6, mean[0], sd[0],
                 fgx, fgy, ag[0], ag[1], ag[2], ag[3], ag[4], ag[5]);
    std::fprintf(out, ",0,0,0");  // (reserved)
    double sh[12] = {0};
    double gi[3] = {0, 0, 0};
    if (!prev.empty()) {
      shift_of(prev, cur, 8, 109, &sh[0], &sh[1], &sh[2]);
      shift_of(prev, cur, 166, 190, &sh[3], &sh[4], &sh[5]);
      shift_of(prev, cur, 190, 212, &sh[6], &sh[7], &sh[8]);
      shift_of(prev, cur, 212, 233, &sh[9], &sh[10], &sh[11]);
      integrate(gyro, prev_t, it.boot_ns, gi);
    }
    for (double v : sh) std::fprintf(out, ",%.4f", v);
    std::fprintf(out, ",%.4f,%.4f,%.4f", gi[0] * 180 / M_PI, gi[1] * 180 / M_PI, gi[2] * 180 / M_PI);
    for (int axis = 0; axis < 3; axis += 2) {
      for (int o = -40; o <= 80; o += 10) {
        double go[3] = {0, 0, 0};
        if (!prev.empty()) integrate(gyro, prev_t + o * 1000000LL, it.boot_ns + o * 1000000LL, go);
        std::fprintf(out, ",%.4f", go[axis] * 180 / M_PI);
      }
    }
    std::fputc('\n', out);
    if (std::find(dump.begin(), dump.end(), static_cast<int>(index)) != dump.end()) {
      write_pgm(dumpdir + "/half-" + std::to_string(index) + ".pgm", cur);
      if (fw > 0) write_pgm(dumpdir + "/full-" + std::to_string(index) + ".pgm", cv::Mat(fh, fw, CV_8UC1, full.data()));
    }
    prev = cur.clone();
    prev_t = it.boot_ns;
    ++index;
  }
  std::fclose(out);
  return 0;
}
