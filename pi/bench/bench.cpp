// Tracking-pipeline micro-benchmark for the reviewed OpenCV 5.1.0 (rover-bot#37), through cv.hpp.
// Ported from the OpenCV 4.10 benchmark behind docs/2026-12-04-slam-measurements.md; the same
// measurements and the same output: name, threads, median ms, p90 ms, note (tab separated), at 1, 2
// and 4 threads. Built by pi/vision/CMakeLists.txt (`make bench` here; `make pi-bench` runs the cross-built binary on the Pi).
//
//   bench A B [iterations=200]   A and B are two frames: JPEG (decoded with libturbojpeg, where it is
//                                built in) or binary PGM (P5; the JPEG rows are then skipped and
//                                half size comes from cv::resize INTER_AREA, which `make
//                                bench-frames` converts for where there is no turbojpeg.h)
#include "cv.hpp"
#ifdef ROVER_HAVE_TURBOJPEG
#include <turbojpeg.h>
#endif
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iterator>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

using Clock = std::chrono::steady_clock;
using Bytes = std::vector<unsigned char>;

static void die(const std::string& m) { fprintf(stderr, "error: %s\n", m.c_str()); exit(1); }

static Bytes readFile(const char* p) {
    std::ifstream f(p, std::ios::binary);
    if (!f) die(std::string("cannot open ") + p);
    Bytes b((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (b.empty()) die(std::string("empty file ") + p);
    return b;
}

// Small timing helper: warm-up 10 discarded runs, then `iters` timed runs.
struct Bench {
    int iters;
    void run(const char* name, int threads, const std::function<void()>& fn,
             const std::function<std::string()>& extra = nullptr) {
        for (int i = 0; i < 10; i++) fn();
        std::vector<double> t;
        for (int i = 0; i < iters; i++) {
            auto a = Clock::now();
            fn();
            auto b = Clock::now();
            t.push_back(std::chrono::duration<double, std::milli>(b - a).count());
        }
        std::sort(t.begin(), t.end());
        double med = t[t.size() / 2];
        double p90 = t[std::min(t.size() - 1, (size_t)(t.size() * 90 / 100))];
        printf("%s\t%d\t%.3f\t%.3f\t%s\n", name, threads, med, p90, extra ? extra().c_str() : "");
        fflush(stdout);
    }
};

// A frame as read from disk: JPEG bytes, or a decoded grey image from a PGM file.
struct Frame {
    Bytes jpeg;
    cv::Mat grey;
    bool isJpeg() const { return !jpeg.empty(); }
};

static Frame readFrame(const char* path) {
    Bytes b = readFile(path);
    Frame f;
    if (b.size() > 2 && b[0] == 0xFF && b[1] == 0xD8) {
#ifdef ROVER_HAVE_TURBOJPEG
        f.jpeg = std::move(b);
        return f;
#else
        die(std::string(path) + " is a JPEG and this build has no libturbojpeg: give PGM frames (make bench-frames)");
#endif
    }
    // Binary PGM: "P5", width, height, maxval 255, one whitespace byte, then the pixels.
    std::string head(b.begin(), b.begin() + (std::ptrdiff_t)std::min<size_t>(b.size(), 64));
    std::istringstream is(head);
    std::string magic;
    int w = 0, h = 0, mx = 0;
    is >> magic >> w >> h >> mx;
    if (magic != "P5" || w <= 0 || h <= 0 || mx != 255) die(std::string(path) + " is neither a JPEG nor an 8-bit binary PGM");
    is.get();
    const size_t off = (size_t)is.tellg();
    if (b.size() < off + (size_t)w * (size_t)h) die(std::string(path) + " is truncated");
    f.grey.create(h, w, CV_8UC1);
    std::copy(b.begin() + (std::ptrdiff_t)off, b.begin() + (std::ptrdiff_t)(off + (size_t)w * (size_t)h), f.grey.data);
    return f;
}

#ifdef ROVER_HAVE_TURBOJPEG
// TurboJPEG decode to grey; scale denominator 1 or 2. dst is (re)allocated if needed.
static void jpegGray(tjhandle h, const Bytes& jpg, int denom, cv::Mat& dst) {
    int w, ht, ss, cs;
    if (tjDecompressHeader3(h, jpg.data(), (unsigned long)jpg.size(), &w, &ht, &ss, &cs) != 0)
        die(std::string("tjDecompressHeader3: ") + tjGetErrorStr());
    tjscalingfactor sf = {1, denom};
    int ow = TJSCALED(w, sf), oh = TJSCALED(ht, sf);
    dst.create(oh, ow, CV_8UC1);
    if (tjDecompress2(h, jpg.data(), (unsigned long)jpg.size(), dst.data, ow, (int)dst.step, oh,
                      TJPF_GRAY, TJFLAG_FASTDCT) != 0)
        die(std::string("tjDecompress2: ") + tjGetErrorStr());
}
using Decoder = tjhandle;
#else
using Decoder = int;
#endif

// The frame as grey at 1/denom size: decoded by libturbojpeg (in the decoder), or, for a PGM, resized.
static void grayOf(Decoder h, const Frame& f, int denom, cv::Mat& dst) {
#ifdef ROVER_HAVE_TURBOJPEG
    if (f.isJpeg()) { jpegGray(h, f.jpeg, denom, dst); return; }
#else
    (void)h;
#endif
    if (denom == 1) f.grey.copyTo(dst);
    else cv::resize(f.grey, dst, cv::Size(), 1.0 / denom, 1.0 / denom, cv::INTER_AREA);
}

// Synthetic occupancy-grid update: saturating add of an int8 pattern over a 64x64 tile.
__attribute__((noinline)) static void gridTile(int8_t* g, int stride, const int8_t* d) {
    for (int r = 0; r < 64; r++) {
        int8_t* gr = g + (size_t)r * stride;
        const int8_t* dr = d + r * 64;
        for (int c = 0; c < 64; c++) {
            int v = gr[c] + dr[c];
            gr[c] = (int8_t)(v > 127 ? 127 : (v < -127 ? -127 : v));
        }
    }
}

static void gftt(const cv::Mat& img, std::vector<cv::Point2f>& pts, int maxC, int minDist) {
    cv::goodFeaturesToTrack(img, pts, maxC, 0.01, minDist);
}

static int countGood(const std::vector<uchar>& st) {
    int n = 0;
    for (uchar s : st) n += s ? 1 : 0;
    return n;
}

static void readStatus(double& wall, long& rssKb) {
    (void)wall;
    rssKb = -1;
    std::ifstream f("/proc/self/status");
    std::string line;
    while (std::getline(f, line))
        if (line.compare(0, 6, "VmHWM:") == 0) rssKb = atol(line.c_str() + 6);
}

int main(int argc, char** argv) {
    if (argc < 3) { fprintf(stderr, "usage: %s A.(jpg|pgm) B.(jpg|pgm) [iterations=200]\n", argv[0]); return 1; }
    int iters = argc > 3 ? atoi(argv[3]) : 200;
    if (iters < 1) die("iterations must be >= 1");
    auto wall0 = Clock::now();

    printf("# OpenCV %s\n", CV_VERSION);
    printf("# cpus=%d threads=%d\n", cv::getNumberOfCPUs(), cv::getNumThreads());
#if defined(__ARM_NEON) && defined(CV_CPU_NEON)
    printf("# NEON hw support=%d\n", (int)cv::checkHardwareSupport(CV_CPU_NEON));
#endif
    {
        std::istringstream is(cv::getBuildInformation());
        std::string line;
        const char* keys[] = {"CPU/HW features", "Baseline", "Dispatched", "requested", "Parallel framework",
                              "NEON", "TBB", "OpenMP", "pthreads", "Version control", "C++ flags (Release)"};
        while (std::getline(is, line))
            for (const char* k : keys)
                if (line.find(k) != std::string::npos) { printf("# %s\n", line.c_str()); break; }
    }

    Frame ja = readFrame(argv[1]), jb = readFrame(argv[2]);
    if (ja.isJpeg() != jb.isJpeg()) die("give two JPEGs or two PGMs");
    const bool jpeg = ja.isJpeg();
#ifdef ROVER_HAVE_TURBOJPEG
    Decoder tj = tjInitDecompress();
    if (!tj) die("tjInitDecompress failed");
#else
    Decoder tj = 0;
#endif
    printf("# frames: %s\n", jpeg ? "JPEG, decoded by libturbojpeg" : "PGM; no JPEG rows, half size by resize INTER_AREA");
    printf("# columns: name\tthreads\tmedian ms\tp90 ms\tnote\n");

    cv::Mat fullA, fullB, halfA, halfB;
    grayOf(tj, ja, 1, fullA); grayOf(tj, jb, 1, fullB);
    grayOf(tj, ja, 2, halfA); grayOf(tj, jb, 2, halfB);
    printf("# full %dx%d half %dx%d\n", fullA.cols, fullA.rows, halfA.cols, halfA.rows);

    // Precomputed inputs
    const cv::Size win(21, 21);
    std::vector<cv::Mat> pAh, pBh, pAf, pBf;
    cv::buildOpticalFlowPyramid(halfA, pAh, win, 3); cv::buildOpticalFlowPyramid(halfB, pBh, win, 3);
    cv::buildOpticalFlowPyramid(fullA, pAf, win, 3); cv::buildOpticalFlowPyramid(fullB, pBf, win, 3);
    std::vector<cv::Point2f> ptsH, ptsF;
    gftt(halfA, ptsH, 150, 8); gftt(fullA, ptsF, 300, 10);
    if (ptsH.size() < 3 || ptsF.size() < 3) die("too few features found in frame A");
    cv::Ptr<cv::ORB> orb = cv::ORB::create(500);
    std::vector<cv::KeyPoint> kA, kB; cv::Mat dA, dB;
    orb->detectAndCompute(fullA, cv::noArray(), kA, dA);
    orb->detectAndCompute(fullB, cv::noArray(), kB, dB);
    if (dA.empty() || dB.empty()) die("no ORB descriptors");

    // Grid data
    std::vector<int8_t> grid(512 * 512, 0), pat(4096);
    cv::RNG rng(42);
    for (auto& v : pat) v = (int8_t)rng.uniform(-12, 13);

    std::string ex;
    cv::Mat tmp;
    std::vector<cv::Mat> pyr;
    std::vector<cv::Point2f> pts, nxt, back;
    std::vector<uchar> st, st2;
    std::vector<float> err;
    std::vector<cv::KeyPoint> kp;
    cv::Mat desc;
    Bench B{iters};
    auto exs = [&]() { return ex; };

    for (int T : {1, 2, 4}) {
        cv::setNumThreads(T);
#ifdef ROVER_HAVE_TURBOJPEG
        if (jpeg) {
            B.run("jpeg_gray_full", T, [&] { jpegGray(tj, ja.jpeg, 1, tmp); });
            B.run("jpeg_gray_half", T, [&] { jpegGray(tj, ja.jpeg, 2, tmp); });
        }
#endif
        B.run("resize_half_area", T, [&] { cv::resize(fullA, tmp, cv::Size(), 0.5, 0.5, cv::INTER_AREA); });
        B.run("pyramid_half", T, [&] { cv::buildOpticalFlowPyramid(halfB, pyr, win, 3); });
        B.run("pyramid_full", T, [&] { cv::buildOpticalFlowPyramid(fullB, pyr, win, 3); });
        B.run("gftt_half_150", T, [&] { gftt(halfA, pts, 150, 8); ex = "n=" + std::to_string(pts.size()); }, exs);
        B.run("gftt_full_300", T, [&] { gftt(fullA, pts, 300, 10); ex = "n=" + std::to_string(pts.size()); }, exs);
        B.run("fast_half", T, [&] { cv::FAST(halfA, kp, 20, true); ex = "kp=" + std::to_string(kp.size()); }, exs);
        B.run("lk_half_150", T, [&] {
            cv::calcOpticalFlowPyrLK(pAh, pBh, ptsH, nxt, st, err, win, 3);
            ex = "good=" + std::to_string(countGood(st)) + "/" + std::to_string(ptsH.size()); }, exs);
        B.run("lk_full_300", T, [&] {
            cv::calcOpticalFlowPyrLK(pAf, pBf, ptsF, nxt, st, err, win, 3);
            ex = "good=" + std::to_string(countGood(st)) + "/" + std::to_string(ptsF.size()); }, exs);
        B.run("lk_half_150_fb", T, [&] {
            cv::calcOpticalFlowPyrLK(pAh, pBh, ptsH, nxt, st, err, win, 3);
            cv::calcOpticalFlowPyrLK(pBh, pAh, nxt, back, st2, err, win, 3);
            int n = 0;
            for (size_t i = 0; i < ptsH.size(); i++)
                if (st[i] && st2[i] && cv::norm(ptsH[i] - back[i]) < 1.0) n++;
            ex = "fb_good=" + std::to_string(n); }, exs);

        // forward-tracked pairs for RANSAC (prepared outside timing)
        cv::calcOpticalFlowPyrLK(pAh, pBh, ptsH, nxt, st, err, win, 3);
        std::vector<cv::Point2f> src, dst;
        for (size_t i = 0; i < ptsH.size(); i++)
            if (st[i]) { src.push_back(ptsH[i]); dst.push_back(nxt[i]); }
        if (src.size() < 3) die("too few tracked points for RANSAC");
        cv::Mat M;
        B.run("affine_ransac_150", T, [&] {
            M = cv::estimateAffinePartial2D(src, dst, cv::noArray(), cv::RANSAC, 1.0);
            ex = "pairs=" + std::to_string(src.size()); }, exs);

        B.run("orb_half_500", T, [&] { orb->detectAndCompute(halfA, cv::noArray(), kp, desc); ex = "kp=" + std::to_string(kp.size()); }, exs);
        B.run("orb_full_500", T, [&] { orb->detectAndCompute(fullA, cv::noArray(), kp, desc); ex = "kp=" + std::to_string(kp.size()); }, exs);
        cv::BFMatcher bf(cv::NORM_HAMMING);
        std::vector<std::vector<cv::DMatch>> knn;
        B.run("bf_match_500", T, [&] { knn.clear(); bf.knnMatch(dA, dB, knn, 2); ex = "queries=" + std::to_string(knn.size()); }, exs);

        B.run("grid_cone_update", T, [&] {
            for (int t = 0; t < 16; t++)
                gridTile(&grid[(size_t)(t / 8) * 64 * 512 + (t % 8) * 64], 512, pat.data());
            long s = 0; for (int i = 0; i < 512; i += 64) s += grid[(size_t)i * 512 + i];
            ex = "chk=" + std::to_string(s); }, exs);

        cv::Mat cur;
        std::vector<cv::Mat> pCur;
        B.run("frame_total_half", T, [&] {
            grayOf(tj, jb, 2, cur);
            cv::buildOpticalFlowPyramid(cur, pCur, win, 3);
            cv::calcOpticalFlowPyrLK(pAh, pCur, ptsH, nxt, st, err, win, 3);
            cv::calcOpticalFlowPyrLK(pCur, pAh, nxt, back, st2, err, win, 3);
            std::vector<cv::Point2f> s2, d2;
            for (size_t i = 0; i < ptsH.size(); i++)
                if (st[i] && st2[i] && cv::norm(ptsH[i] - back[i]) < 1.0) { s2.push_back(ptsH[i]); d2.push_back(nxt[i]); }
            cv::Mat Mf;
            if (s2.size() >= 3) Mf = cv::estimateAffinePartial2D(s2, d2, cv::noArray(), cv::RANSAC, 1.0);
            gftt(cur, pts, 150, 8);
            ex = "fb_good=" + std::to_string(s2.size()) + " refill=" + std::to_string(pts.size()); }, exs);
    }

#ifdef ROVER_HAVE_TURBOJPEG
    tjDestroy(tj);
#endif
    double wall = std::chrono::duration<double>(Clock::now() - wall0).count();
    long rss; readStatus(wall, rss);
    printf("# total wall time %.2f s\n", wall);
    printf("# peak RSS (VmHWM) %ld kB\n", rss);
    return 0;
}
