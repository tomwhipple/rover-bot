// What the front end allocates per frame once warm (pi/slam/front_end.hpp). The C library's allocation
// functions are replaced by counting ones (glibc's own underneath), so everything counts: this code's,
// OpenCV's and the C++ library's. The tracker is warmed on 12 frames, then 40 more are timed through.
//
// The front end's own code allocates nothing per frame (its buffers are made in its constructor); what
// the count holds is what is inside OpenCV: calcOpticalFlowPyrLK builds a std::vector of the pyramids'
// headers on each of its two calls a frame, plus small buffers of its own. The test holds that to the
// count measured on 2026-12-06 and to a small number of bytes, so that a change that adds a
// per-frame buffer of ours (a vector that is resized, a cv::Mat made per frame) shows.
//
//   ALLOC_TRACE=1 test_front_end_alloc   prints where each counted allocation of the last frame came from
//                                        (backtrace_symbols_fd; build with -g and run under addr2line)
//
// Not built with the sanitizers (they take over malloc). glibc only (__libc_malloc and its kin).
#include <execinfo.h>
#include <malloc.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

extern "C" {
void* __libc_malloc(std::size_t);
void* __libc_calloc(std::size_t, std::size_t);
void* __libc_realloc(void*, std::size_t);
void* __libc_memalign(std::size_t, std::size_t);
}

namespace {
std::atomic<bool> g_on{false};
std::atomic<long> g_count{0};
std::atomic<long> g_bytes{0};
bool g_trace = false;

// The sizes of the first 4096 allocations of a frame, for the histogram of ALLOC_HIST=1.
std::atomic<std::size_t> g_sizes[4096];

void note(std::size_t n) {
  if (!g_on.load(std::memory_order_relaxed)) return;
  const long i = g_count.fetch_add(1, std::memory_order_relaxed);
  if (i >= 0 && i < 4096) g_sizes[i].store(n, std::memory_order_relaxed);
  g_bytes.fetch_add(static_cast<long>(n), std::memory_order_relaxed);
  if (g_trace) {
    void* frames[12];
    g_on.store(false);
    const int k = backtrace(frames, 12);
    std::fprintf(stderr, "alloc %zu bytes\n", n);
    backtrace_symbols_fd(frames, k, 2);
    g_on.store(true);
  }
}
}  // namespace

extern "C" {
void* malloc(std::size_t n) {
  note(n);
  return __libc_malloc(n);
}
void* calloc(std::size_t a, std::size_t b) {
  note(a * b);
  return __libc_calloc(a, b);
}
void* realloc(void* p, std::size_t n) {
  note(n);
  return __libc_realloc(p, n);
}
void* memalign(std::size_t al, std::size_t n) {
  note(n);
  return __libc_memalign(al, n);
}
void* aligned_alloc(std::size_t al, std::size_t n) {
  note(n);
  return __libc_memalign(al, n);
}
int posix_memalign(void** out, std::size_t al, std::size_t n) noexcept {
  note(n);
  void* p = __libc_memalign(al, n);
  if (p == nullptr) return ENOMEM;
  *out = p;
  return 0;
}
}

#include "front_end.hpp"

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.6g, want %.6g)\n", what, got, want);
    ++failures;
  }
}

constexpr int kW = 324, kH = 243;

// A textured floor image moved by `k` steps: a smooth noise shifted down by a pixel a frame (so every
// frame has motion to track, and the tracker keeps topping up its points).
cv::Mat make_frame(const cv::Mat& canvas, int k) {
  cv::Mat out;
  cv::Mat M = cv::Mat::eye(2, 3, CV_64F);
  M.at<double>(1, 2) = 0.6 * k;
  M.at<double>(0, 2) = 0.3 * k;
  cv::warpAffine(canvas, out, M, canvas.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT_101);
  return out;
}

}  // namespace

int main() {
  g_trace = std::getenv("ALLOC_TRACE") != nullptr;
  cv::setNumThreads(2);
  cv::RNG rng(7);
  cv::Mat n(kH, kW, CV_8UC1);
  rng.fill(n, cv::RNG::UNIFORM, 0, 256);
  cv::Mat canvas;
  cv::GaussianBlur(n, canvas, cv::Size(0, 0), 1.6);
  canvas.convertTo(canvas, CV_8UC1, 6.0, -6.0 * 128 + 128);

  constexpr int kWarm = 12, kRun = 40;
  std::vector<cv::Mat> frames;
  for (int k = 0; k < kWarm + kRun; ++k) frames.push_back(make_frame(canvas, k));

  CvTracker tracker{CameraConfig()};
  TrackerOut out;
  const auto feed = [&](int k) {
    FrameIn f;
    f.t_ns = 66666667LL * k;
    f.index = static_cast<std::uint64_t>(k);
    f.grey = frames[static_cast<std::size_t>(k)].data;
    f.width = kW;
    f.height = kH;
    tracker.track(f, &out);
  };
  for (int k = 0; k < kWarm; ++k) feed(k);

  long worst = 0;
  long total = 0, total_bytes = 0;
  int tracked = 0;
  for (int k = kWarm; k < kWarm + kRun; ++k) {
    g_count.store(0);
    g_bytes.store(0);
    if (g_trace && k == kWarm + kRun - 1) std::fputs("--- the last frame:\n", stderr);
    g_on.store(true);
    feed(k);
    g_on.store(false);
    const long c = g_count.load();
    if (std::getenv("ALLOC_HIST") != nullptr && k == kWarm + kRun - 1) {
      // sizes of the last frame, most frequent first
      std::vector<std::pair<std::size_t, int>> h;
      for (long i = 0; i < c && i < 4096; ++i) {
        const std::size_t s = g_sizes[i].load();
        bool found = false;
        for (auto& e : h) {
          if (e.first == s) {
            ++e.second;
            found = true;
            break;
          }
        }
        if (!found) h.emplace_back(s, 1);
      }
      std::sort(h.begin(), h.end(), [](const auto& a, const auto& b) { return a.second * a.first > b.second * b.first; });
      for (std::size_t i = 0; i < h.size() && i < 14; ++i) std::printf("  %5d x %8zu bytes\n", h[i].second, h[i].first);
    }
    total += c;
    total_bytes += g_bytes.load();
    if (c > worst) worst = c;
    if (out.have_prev && out.far.kept + out.floor.kept > 20) ++tracked;
  }
  const double mean = static_cast<double>(total) / kRun;
  std::printf("front end allocations per frame once warm: mean %.1f, worst %ld, %.0f bytes a frame (%d of %d frames tracked 20 or more points)\n", mean,
              worst, static_cast<double>(total_bytes) / kRun, tracked, kRun);
  check(tracked == kRun, "the frames tracked", tracked, kRun);
  // Measured 2026-12-06 (OpenCV 5.1.0): the front end's own code allocates nothing. What is counted is
  // inside OpenCV: LKTrackerInvoker makes one 2646-byte buffer per point on each of the two LK calls a
  // frame (its window is larger than the AutoBuffer's stack part), about 2 x points of them, plus about
  // 45 small ones (pyramid vectors, parallel_for_ bookkeeping). The bounds are that, with a little
  // room, so a buffer of ours made per frame shows.
  const long points = out.far.points + out.floor.points;
  const long bound = 2 * points + 60;
  std::printf("  bound %ld allocations (2 x %ld points + 60), %ld bytes\n", bound, points, bound * 2700);
  check(worst <= bound, "allocations in the worst frame", static_cast<double>(worst), static_cast<double>(bound));
  check(total_bytes / kRun <= bound * 2700, "bytes allocated per frame", static_cast<double>(total_bytes) / kRun, static_cast<double>(bound * 2700));
  if (failures != 0) {
    std::fprintf(stderr, "test_front_end_alloc: %d failures\n", failures);
    return 1;
  }
  std::puts("test_front_end_alloc: ok");
  return 0;
}
