// Test of the libturbojpeg decode (pi/slam/tj_decoder.cpp). It needs the real library, which the lab
// server has no header for, so `make cross-build` compiles it and it is RUN ON THE PI:
//
//   test_tj_decoder [FRAME.jpg ...]
//
// It makes JPEGs with libturbojpeg's compressor (a 648 x 486 test picture, an odd-sized one, a grey one),
// decodes them at half size and compares with the picture; checks that garbage, a truncated file, an
// empty one and a buffer that is too small fail without a crash; times 500 decodes; and checks that
// the heap in use does not grow over 2000 decodes. Each file named on the command line (a real frame
// from the camera) is decoded and timed too. Exit 0 and "ok" when everything held.
#include <malloc.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iterator>
#include <vector>

#include <turbojpeg.h>

#include "messages.hpp"
#include "tj_decoder.hpp"

namespace {

int failures = 0;

void check(bool ok, const char* what) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++failures;
  }
}

double now_s() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) / 1e9;
}

// A smooth colour picture with some texture: what a JPEG codes well, so the error is small.
std::vector<unsigned char> picture(int w, int h) {
  std::vector<unsigned char> rgb(static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 3);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      unsigned char* p = &rgb[(static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)) * 3];
      p[0] = static_cast<unsigned char>(x * 255 / w);
      p[1] = static_cast<unsigned char>(y * 255 / h);
      p[2] = static_cast<unsigned char>(128 + 60 * std::sin(x / 17.0) * std::cos(y / 23.0));
    }
  }
  return rgb;
}

// Luma of a 2 x 2 block of the picture, as the decoder's scaled DCT approximates it.
double luma_block(const std::vector<unsigned char>& rgb, int w, int h, int bx, int by) {
  double sum = 0;
  int n = 0;
  for (int dy = 0; dy < 2; ++dy) {
    for (int dx = 0; dx < 2; ++dx) {
      const int x = bx * 2 + dx, y = by * 2 + dy;
      if (x >= w || y >= h) continue;
      const unsigned char* p = &rgb[(static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)) * 3];
      sum += 0.299 * p[0] + 0.587 * p[1] + 0.114 * p[2];
      ++n;
    }
  }
  return sum / n;
}

std::vector<unsigned char> compress(const std::vector<unsigned char>& pix, int w, int h, int pixel_format, int subsamp) {
  tjhandle c = tjInitCompress();
  unsigned char* buf = nullptr;
  unsigned long size = 0;
  const int rc = tjCompress2(c, pix.data(), w, 0, h, pixel_format, &buf, &size, subsamp, 85, TJFLAG_FASTDCT);
  std::vector<unsigned char> out;
  if (rc == 0) out.assign(buf, buf + size);
  tjFree(buf);
  tjDestroy(c);
  return out;
}

void decode_picture_test(int w, int h) {
  std::printf("a %d x %d picture\n", w, h);
  const std::vector<unsigned char> rgb = picture(w, h);
  const std::vector<unsigned char> jpeg = compress(rgb, w, h, TJPF_RGB, TJSAMP_420);
  check(!jpeg.empty(), "the test picture compresses");
  rover::slam::TjDecoder dec;
  check(dec.ok(), "the decoder starts");
  std::vector<unsigned char> out(rover::slam::kMaxGrey);
  int ow = 0, oh = 0;
  const bool ok = dec.decode_half_grey(jpeg.data(), jpeg.size(), out.data(), out.size(), &ow, &oh);
  check(ok, "the picture decodes");
  if (!ok) return;
  check(ow == (w + 1) / 2 && oh == (h + 1) / 2, "the decoded size is half, rounded up");
  double err = 0;
  int n = 0;
  for (int y = 0; y < oh; ++y) {
    for (int x = 0; x < ow; ++x) {
      err += std::fabs(static_cast<double>(out[static_cast<std::size_t>(y) * static_cast<std::size_t>(ow) + static_cast<std::size_t>(x)]) -
                       luma_block(rgb, w, h, x, y));
      ++n;
    }
  }
  const double mean = err / n;
  std::printf("  mean absolute error against the picture's luma: %.2f levels\n", mean);
  check(mean < 6.0, "the half-size grey matches the picture's luma");
}

void grey_jpeg_test() {
  std::printf("a grey JPEG\n");
  std::vector<unsigned char> pix(648 * 486);
  for (std::size_t i = 0; i < pix.size(); ++i) pix[i] = static_cast<unsigned char>((i % 648) * 255 / 648);
  const std::vector<unsigned char> jpeg = compress(pix, 648, 486, TJPF_GRAY, TJSAMP_GRAY);
  rover::slam::TjDecoder dec;
  std::vector<unsigned char> out(rover::slam::kMaxGrey);
  int ow = 0, oh = 0;
  check(dec.decode_half_grey(jpeg.data(), jpeg.size(), out.data(), out.size(), &ow, &oh), "a grey JPEG decodes");
  check(ow == 324 && oh == 243, "a grey JPEG's decoded size");
}

void failure_test() {
  std::printf("bad input\n");
  rover::slam::TjDecoder dec;
  std::vector<unsigned char> out(rover::slam::kMaxGrey);
  int ow = 0, oh = 0;
  const std::vector<unsigned char> rgb = picture(648, 486);
  const std::vector<unsigned char> jpeg = compress(rgb, 648, 486, TJPF_RGB, TJSAMP_420);
  check(!dec.decode_half_grey(jpeg.data(), 0, out.data(), out.size(), &ow, &oh), "an empty input fails");
  unsigned char junk[200];
  for (std::size_t i = 0; i < sizeof junk; ++i) junk[i] = static_cast<unsigned char>(i * 7 + 3);
  check(!dec.decode_half_grey(junk, sizeof junk, out.data(), out.size(), &ow, &oh), "garbage fails");
  std::vector<unsigned char> head(jpeg.begin(), jpeg.begin() + 100);
  check(!dec.decode_half_grey(head.data(), head.size(), out.data(), out.size(), &ow, &oh), "a JPEG cut after its header fails");
  // Cut in the middle of the data: libjpeg-turbo may decode what is there and warn; either result is
  // fine, a crash is not.
  std::vector<unsigned char> half(jpeg.begin(), jpeg.begin() + static_cast<std::ptrdiff_t>(jpeg.size() / 2));
  (void)dec.decode_half_grey(half.data(), half.size(), out.data(), out.size(), &ow, &oh);
  check(!dec.decode_half_grey(jpeg.data(), jpeg.size(), out.data(), 1000, &ow, &oh), "a buffer that is too small fails");
  check(dec.decode_half_grey(jpeg.data(), jpeg.size(), out.data(), out.size(), &ow, &oh), "the decoder works again after failures");
}

void time_and_heap_test(const char* what, const std::vector<unsigned char>& jpeg) {
  rover::slam::TjDecoder dec;
  std::vector<unsigned char> out(rover::slam::kMaxGrey);
  int ow = 0, oh = 0;
  for (int i = 0; i < 50; ++i) dec.decode_half_grey(jpeg.data(), jpeg.size(), out.data(), out.size(), &ow, &oh);  // warm
  const int iters = 500;
  double worst = 0;
  const double t0 = now_s();
  for (int i = 0; i < iters; ++i) {
    const double a = now_s();
    check(dec.decode_half_grey(jpeg.data(), jpeg.size(), out.data(), out.size(), &ow, &oh), "a timed decode");
    const double d = now_s() - a;
    if (d > worst) worst = d;
  }
  const double mean = (now_s() - t0) / iters;
  std::printf("%s: %zu bytes -> %d x %d grey: %.3f ms mean, %.3f ms worst of %d\n", what, jpeg.size(), ow, oh, mean * 1e3,
              worst * 1e3, iters);

  const struct mallinfo2 before = mallinfo2();
  for (int i = 0; i < 2000; ++i) dec.decode_half_grey(jpeg.data(), jpeg.size(), out.data(), out.size(), &ow, &oh);
  const struct mallinfo2 after = mallinfo2();
  std::printf("  heap in use before/after 2000 decodes: %zu / %zu bytes; arena %zu / %zu\n", before.uordblks, after.uordblks,
              before.arena, after.arena);
  check(after.uordblks <= before.uordblks + 4096, "the heap in use does not grow over 2000 decodes");
  check(after.arena <= before.arena + 262144, "the heap arena does not grow over 2000 decodes");
}

}  // namespace

int main(int argc, char** argv) {
  decode_picture_test(648, 486);
  decode_picture_test(647, 485);
  grey_jpeg_test();
  failure_test();
  const std::vector<unsigned char> rgb = picture(648, 486);
  time_and_heap_test("test picture", compress(rgb, 648, 486, TJPF_RGB, TJSAMP_420));
  for (int i = 1; i < argc; ++i) {
    std::ifstream f(argv[i], std::ios::binary);
    std::vector<unsigned char> jpeg((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (jpeg.empty()) {
      std::fprintf(stderr, "FAIL: cannot read %s\n", argv[i]);
      ++failures;
      continue;
    }
    time_and_heap_test(argv[i], jpeg);
  }
  if (failures != 0) {
    std::fprintf(stderr, "pi/slam/tj_decoder: %d failed\n", failures);
    return 1;
  }
  std::printf("pi/slam/tj_decoder: ok\n");
  return 0;
}
