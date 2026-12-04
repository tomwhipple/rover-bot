// Numerical self-test of the reviewed OpenCV 5.1.0 build (rover-bot#37), through cv.hpp. Run by
// `make opencv-test` (and the pre-push gate when the mira build is present). Tolerances, not bit
// equality: mira and the Pi differ in SIMD width and in FMA contraction (review condition 11).
#include "cv.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

static int failures = 0;

static void check(bool ok, const std::string& what, double got = 0, double limit = 0) {
    std::printf("%s: %s (got %.6g, limit %.6g)\n", ok ? "ok  " : "FAIL", what.c_str(), got, limit);
    if (!ok) failures++;
}

// A textured 8-bit image: smoothed noise, so corners and gradients exist at every scale.
static cv::Mat texture(int rows, int cols, uint64 seed) {
    cv::Mat f(rows, cols, CV_32F);
    cv::RNG rng(seed);
    rng.fill(f, cv::RNG::UNIFORM, 0.0, 255.0);
    cv::GaussianBlur(f, f, cv::Size(0, 0), 2.0);
    cv::normalize(f, f, 0, 255, cv::NORM_MINMAX);
    cv::Mat u;
    f.convertTo(u, CV_8U);
    return u;
}

static void test_build() {
    const std::string info = cv::getBuildInformation();
    check(std::string(CV_VERSION).rfind("5.1", 0) == 0, "version is 5.1.x: " CV_VERSION);
    check(info.find("Parallel framework:            pthreads") != std::string::npos, "parallel framework is pthreads");
    check(info.find("Intel IPP:                   NO") != std::string::npos || info.find("IPP") == std::string::npos, "no IPP");
    cv::setNumThreads(2);
    check(cv::getNumThreads() >= 1 && cv::getNumThreads() <= 2, "setNumThreads(2) holds", cv::getNumThreads(), 2);
}

// Lucas-Kanade: a known sub-pixel shift is recovered to 0.1 px (median over the tracked points).
static void test_lk() {
    cv::Mat a = texture(240, 320, 1);
    const double dx = 1.3, dy = -0.7;
    const cv::Matx23d M(1, 0, dx, 0, 1, dy);   // (5.1 dropped the Mat_ comma initializer)
    cv::Mat b;
    cv::warpAffine(a, b, M, a.size(), cv::INTER_LINEAR, cv::BORDER_REFLECT);
    std::vector<cv::Point2f> p0, p1;
    cv::goodFeaturesToTrack(a(cv::Rect(40, 40, 240, 160)), p0, 100, 0.01, 8);
    for (auto& p : p0) p += cv::Point2f(40, 40);
    std::vector<uchar> st;
    std::vector<float> err;
    cv::calcOpticalFlowPyrLK(a, b, p0, p1, st, err, cv::Size(21, 21), 3);
    std::vector<double> ex, ey;
    for (size_t i = 0; i < p0.size(); i++)
        if (st[i]) { ex.push_back(p1[i].x - p0[i].x - dx); ey.push_back(p1[i].y - p0[i].y - dy); }
    check(ex.size() >= 50, "LK tracks at least 50 of the corners", (double)ex.size(), 50);
    auto med = [](std::vector<double> v) { std::sort(v.begin(), v.end()); return v[v.size() / 2]; };
    check(std::fabs(med(ex)) < 0.1, "LK x shift within 0.1 px", std::fabs(med(ex)), 0.1);
    check(std::fabs(med(ey)) < 0.1, "LK y shift within 0.1 px", std::fabs(med(ey)), 0.1);
}

// estimateAffinePartial2D with classic RANSAC: rotation and translation of a similarity, with
// outliers, recovered.
static void test_affine() {
    const double ang = 7.5 * CV_PI / 180, s = 1.0, tx = 12.5, ty = -4.25;
    cv::RNG rng(7);
    std::vector<cv::Point2f> src, dst;
    for (int i = 0; i < 150; i++) {
        cv::Point2f p((float)rng.uniform(0.0, 640.0), (float)rng.uniform(0.0, 480.0));
        cv::Point2f q((float)(s * std::cos(ang) * p.x - s * std::sin(ang) * p.y + tx),
                      (float)(s * std::sin(ang) * p.x + s * std::cos(ang) * p.y + ty));
        if (i % 5 == 0) q += cv::Point2f((float)rng.uniform(-80.0, 80.0), (float)rng.uniform(-80.0, 80.0));  // outlier
        src.push_back(p); dst.push_back(q);
    }
    cv::Mat inl;
    cv::Mat M = cv::estimateAffinePartial2D(src, dst, inl, cv::RANSAC, 1.0);
    check(!M.empty(), "estimateAffinePartial2D returns a matrix");
    if (M.empty()) return;
    const double a = std::atan2(M.at<double>(1, 0), M.at<double>(0, 0));
    check(std::fabs(a - ang) < 1e-3, "affine rotation within 1e-3 rad", std::fabs(a - ang), 1e-3);
    check(std::fabs(M.at<double>(0, 2) - tx) < 0.05, "affine tx within 0.05 px", std::fabs(M.at<double>(0, 2) - tx), 0.05);
    check(std::fabs(M.at<double>(1, 2) - ty) < 0.05, "affine ty within 0.05 px", std::fabs(M.at<double>(1, 2) - ty), 0.05);
    check(cv::countNonZero(inl) >= 120, "affine keeps the 120 inliers", cv::countNonZero(inl), 120);
}

// findHomography (RANSAC) and solvePnP by name: a known pose is recovered.
static void test_geometry() {
    const cv::Matx33d H0(1.02, 0.03, 5, -0.02, 0.99, -3, 1e-5, 2e-5, 1);
    std::vector<cv::Point2f> a, b;
    cv::RNG rng(11);
    for (int i = 0; i < 80; i++) a.emplace_back((float)rng.uniform(0.0, 600.0), (float)rng.uniform(0.0, 400.0));
    cv::perspectiveTransform(a, b, H0);
    cv::Mat H = cv::findHomography(a, b, cv::RANSAC, 1.0);
    check(!H.empty(), "findHomography returns a matrix");
    if (!H.empty()) {
        H /= H.at<double>(2, 2);
        check(cv::norm(H, H0, cv::NORM_INF) < 1e-3, "homography within 1e-3", cv::norm(H, H0, cv::NORM_INF), 1e-3);
    }

    const cv::Matx33d K(600, 0, 320, 0, 600, 240, 0, 0, 1);
    std::vector<cv::Point3f> obj;
    for (int i = 0; i < 12; i++) obj.emplace_back((float)(i % 4) * 0.1f, (float)(i / 4) * 0.1f, 0.02f * (float)(i % 3));
    const cv::Vec3d rvec(0.1, -0.2, 0.05), tvec(0.05, -0.02, 1.2);
    std::vector<cv::Point2f> img;
    cv::projectPoints(obj, rvec, tvec, K, cv::noArray(), img);
    cv::Mat r2, t2;
    bool ok = cv::solvePnP(obj, img, K, cv::noArray(), r2, t2, false, cv::SOLVEPNP_ITERATIVE);
    check(ok, "solvePnP(SOLVEPNP_ITERATIVE) succeeds");
    if (ok) {
        check(cv::norm(r2, rvec) < 1e-4, "PnP rotation within 1e-4", cv::norm(r2, rvec), 1e-4);
        check(cv::norm(t2, tvec) < 1e-4, "PnP translation within 1e-4", cv::norm(t2, tvec), 1e-4);
    }
    std::vector<cv::Point2f> und;
    cv::undistortPoints(img, und, K, cv::noArray());
    check(!und.empty() && std::fabs(und[0].x - (img[0].x - 320) / 600) < 1e-5, "undistortPoints without distortion", 0, 1e-5);
}

// ORB with BFMatcher(NORM_HAMMING): an image matches itself; shifted, most keypoints find their pair.
static void test_orb() {
    cv::Mat a = texture(240, 320, 3);
    cv::Ptr<cv::ORB> orb = cv::ORB::create(500);
    std::vector<cv::KeyPoint> ka;
    cv::Mat da;
    orb->detectAndCompute(a, cv::noArray(), ka, da);
    check(ka.size() >= 100 && !da.empty(), "ORB finds at least 100 keypoints", (double)ka.size(), 100);
    if (da.empty()) return;
    cv::BFMatcher bf(cv::NORM_HAMMING, true);
    std::vector<cv::DMatch> m;
    bf.match(da, da, m);
    int same = 0;
    for (auto& d : m) same += (d.queryIdx == d.trainIdx && d.distance == 0) ? 1 : 0;
    check(same >= (int)(0.99 * (double)ka.size()), "ORB matches the image with itself", same, 0.99 * (double)ka.size());

    const cv::Matx23d M(1, 0, 9, 0, 1, -5);
    cv::Mat b;
    cv::warpAffine(a, b, M, a.size());
    std::vector<cv::KeyPoint> kb;
    cv::Mat db;
    orb->detectAndCompute(b, cv::noArray(), kb, db);
    std::vector<cv::DMatch> mb;
    bf.match(da, db, mb);
    int good = 0;
    for (auto& d : mb) {
        cv::Point2f p = ka[(size_t)d.queryIdx].pt + cv::Point2f(9, -5), q = kb[(size_t)d.trainIdx].pt;
        if (cv::norm(p - q) < 2.0) good++;
    }
    check(good >= 50, "ORB pairs survive a 9,-5 px shift", good, 50);
}

int main() {
    test_build();
    test_lk();
    test_affine();
    test_geometry();
    test_orb();
    if (failures) { std::printf("cv_selftest: %d FAILED\n", failures); return 1; }
    std::printf("cv_selftest: ok\n");
    return 0;
}
