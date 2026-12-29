// slam-home-marker: the home marker detector (home_marker.hpp) over a recording that began with the rover standing on the triangle,
// with the table the record docs/2026-12-09-home-marker.md is made of. It reads; it never writes into the recording.
//
//   slam-home-marker DIR [--table FILE] [--overlay DIR [--overlay-every N] [--overlay-max N] [--overlay-all]]
//                        [--every N] [--from S] [--to S] [--side M] [--scale-prior M] [--conf FILE] [--decoder tj|libjpeg]
//
// For every frame it takes the pose (DIR/odom.csv), the head's pan (the States in events.bin) and computes where the map origin should be in
// the rover's frame, then runs the detector and writes a row: time, the pan, the origin's predicted place (forward, left, range), whether it
// should be in view (0.6 to 2.5 m, inside the picture), the detected place and the difference (detected minus predicted), the point's
// direction if it was read, the fit's size, area, coverage and confidence, and the detector's time. The summary (stdout) counts
// the frames, the ones with the origin in view, the detections, and the spread of the difference: on a run that began on the triangle,
// that spread is the pose estimate's error at home.
// Overlays: JPEGs (two times the half-size image) of the detections and, with --overlay-all, of the frames where the origin should be in
// view and nothing was found. Green: tape-coloured pixels; red: the fitted outline; yellow cross: the detected centre; magenta: the point's
// corner; blue circle: where the pose says the origin is.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "home_marker_replay.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include <csetjmp>
#include <cstdio>
#include <jpeglib.h>

#include "jpeg_decoder.hpp"
#endif

namespace {

using namespace rover::slam;

const char* const kUsage =
    "usage: slam-home-marker DIR [--table FILE] [--overlay DIR [--overlay-every N] [--overlay-max N] [--overlay-all]]\n"
    "                        [--every N] [--from S] [--to S] [--side M] [--scale-prior M] [--conf FILE] [--decoder tj|libjpeg]\n";

struct Image {
  int w = 0, h = 0;
  std::vector<unsigned char> px;  // RGB
  void set(int x, int y, int r, int g, int b) {
    if (x < 0 || y < 0 || x >= w || y >= h) return;
    unsigned char* p = &px[(static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)) * 3];
    p[0] = static_cast<unsigned char>(r);
    p[1] = static_cast<unsigned char>(g);
    p[2] = static_cast<unsigned char>(b);
  }
  void line(double x0, double y0, double x1, double y1, int r, int g, int b) {
    const int n = std::max(1, static_cast<int>(std::ceil(std::max(std::fabs(x1 - x0), std::fabs(y1 - y0)))));
    for (int i = 0; i <= n; ++i) {
      const double f = static_cast<double>(i) / n;
      const int x = static_cast<int>(std::lround(x0 + f * (x1 - x0))), y = static_cast<int>(std::lround(y0 + f * (y1 - y0)));
      set(x, y, r, g, b);
      set(x + 1, y, r, g, b);
    }
  }
  void circle(double cx, double cy, double rad, int r, int g, int b) {
    for (int i = 0; i < 48; ++i) {
      const double a = 2 * kPi * i / 48;
      set(static_cast<int>(std::lround(cx + rad * std::cos(a))), static_cast<int>(std::lround(cy + rad * std::sin(a))), r, g, b);
    }
  }
};

#if defined(ROVERSLAM_HAVE_LIBJPEG)
bool write_jpeg(const std::string& path, const Image& im) {
  std::FILE* f = std::fopen(path.c_str(), "wb");
  if (f == nullptr) return false;
  jpeg_compress_struct c;
  jpeg_error_mgr err;
  c.err = jpeg_std_error(&err);
  jpeg_create_compress(&c);
  jpeg_stdio_dest(&c, f);
  c.image_width = static_cast<JDIMENSION>(im.w);
  c.image_height = static_cast<JDIMENSION>(im.h);
  c.input_components = 3;
  c.in_color_space = JCS_RGB;
  jpeg_set_defaults(&c);
  jpeg_set_quality(&c, 85, TRUE);
  jpeg_start_compress(&c, TRUE);
  while (c.next_scanline < c.image_height) {
    JSAMPROW row = const_cast<unsigned char*>(&im.px[static_cast<std::size_t>(c.next_scanline) * static_cast<std::size_t>(im.w) * 3]);
    jpeg_write_scanlines(&c, &row, 1);
  }
  jpeg_finish_compress(&c);
  jpeg_destroy_compress(&c);
  std::fclose(f);
  return true;
}
#else
bool write_jpeg(const std::string&, const Image&) { return false; }
#endif

// The rover-frame point to the half-size image pixel.
bool rover_to_pixel(const CameraModel& cam, double pan_rad, double pivot_ahead, double fwd, double left, double* u, double* v) {
  const double a = cam.mounted() ? cam.config().mount.gain * pan_rad : pan_rad;
  const double dx = fwd - pivot_ahead, dy = left;
  const double hx = std::cos(a) * dx + std::sin(a) * dy, hy = -std::sin(a) * dx + std::cos(a) * dy;
  return cam.mounted() ? cam.floor_to_pixel(cam.pose_at(pan_rad), hx, hy, u, v) : cam.floor_to_pixel(hx, hy, u, v);
}

struct Stats {
  std::vector<double> d_fwd, d_left, d_norm, dir_err, scale, range;
};

double pct(std::vector<double> v, double p) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  const double k = p * static_cast<double>(v.size() - 1);
  const std::size_t i = static_cast<std::size_t>(k);
  const double f = k - static_cast<double>(i);
  return i + 1 < v.size() ? v[i] * (1 - f) + v[i + 1] * f : v[i];
}
double mean_of(const std::vector<double>& v) {
  double s = 0;
  for (double x : v) s += x;
  return v.empty() ? 0 : s / static_cast<double>(v.size());
}
double sd_of(const std::vector<double>& v) {
  if (v.size() < 2) return 0;
  const double m = mean_of(v);
  double s = 0;
  for (double x : v) s += (x - m) * (x - m);
  return std::sqrt(s / static_cast<double>(v.size() - 1));
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fputs(kUsage, stderr);
    return 2;
  }
  std::string dir = argv[1], table, overlay, conf_path, decoder_name;
  int overlay_every = 1, overlay_max = 80;
  bool overlay_all = false;
  std::set<std::uint64_t> overlay_frames;
  HomeRunOptions opt;
  for (int i = 2; i < argc; ++i) {
    const std::string a = argv[i];
    const auto val = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
    const char* v = nullptr;
    if (a == "--overlay-all") {
      overlay_all = true;
    } else if (a == "--frame") {  // an overlay of this frame (by its number in the recording), found or not; may repeat
      v = val();
      if (v == nullptr) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      overlay_frames.insert(static_cast<std::uint64_t>(std::strtoull(v, nullptr, 10)));
    } else if (a == "--table" || a == "--overlay" || a == "--conf" || a == "--decoder") {
      v = val();
      if (v == nullptr) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      (a == "--table" ? table : a == "--overlay" ? overlay : a == "--conf" ? conf_path : decoder_name) = v;
    } else if (a == "--every" || a == "--overlay-every" || a == "--overlay-max" || a == "--from" || a == "--to" || a == "--side" || a == "--scale-prior") {
      v = val();
      char* end = nullptr;
      const double d = v != nullptr ? std::strtod(v, &end) : 0;
      if (v == nullptr || end == v || d < 0) {
        std::fputs(kUsage, stderr);
        return 2;
      }
      if (a == "--every") opt.every = std::max(1, static_cast<int>(d));
      else if (a == "--overlay-every") overlay_every = std::max(1, static_cast<int>(d));
      else if (a == "--overlay-max") overlay_max = static_cast<int>(d);
      else if (a == "--from") opt.from_s = d;
      else if (a == "--to") opt.to_s = d;
      else if (a == "--side") opt.params.side_m = d;
      else opt.params.scale_prior_m = d;
    } else {
      std::fputs(kUsage, stderr);
      return 2;
    }
  }
  if (!conf_path.empty()) setenv("ROVER_CONF", conf_path.c_str(), 1);
  rover_conf::Conf conf = conf_path.empty() ? rover_conf::defaults() : rover_conf::read("slam-home-marker");
  std::fprintf(stderr, "slam-home-marker: mount: %s\n", rover::slam::apply_recording_mount(&conf, dir).c_str());  // the recording's own (an old one: the old mast's)
  const CoreConfig core = core_config_from(conf);
  rover::slam::follow_mount(rover::slam::MountGeometry::from(core.camera, std::stoi(conf.at("stream_width")) / 2, std::stoi(conf.at("stream_height")) / 2),
                            &opt.params);  // the detector's range limits for this recording's mount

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
    std::fputs("slam-home-marker: no JPEG decoder in this build\n", stderr);
    return 1;
  }
  std::FILE* tf = nullptr;
  if (!table.empty()) {
    tf = table == "-" ? stdout : std::fopen(table.c_str(), "w");
    if (tf == nullptr) {
      std::perror(table.c_str());
      return 1;
    }
    std::fputs(
        "t_s,index,pan_deg,pred_fwd_m,pred_left_m,pred_range_m,pred_in_view,found,reason,det_fwd_m,det_left_m,det_range_m,det_map_x_m,det_map_y_m,d_fwd_m,d_left_m,d_m,"
        "sigma_m,point_known,point_dir_deg,pred_point_dir_deg,point_err_deg,scale,side_m,area_px,mask_px,coverage,inlier,rms_mm,confidence,us,"
        "corner_dir_deg,line0,line1,line2,vis0,vis1,vis2,match0,match1,match2\n",
        tf);
  }

  std::uint64_t n_frames = 0, n_view = 0, n_found = 0, n_found_view = 0, n_found_far = 0, n_point = 0, n_point_view = 0;
  double us_sum = 0, us_max = 0, us_found_sum = 0;
  std::uint64_t n_us_found = 0;
  Stats st_view;
  std::map<std::string, std::uint64_t> reasons_view, reasons_all;
  std::vector<std::string> far_hits;
  int written = 0;
  if (!overlay.empty() && std::system((std::string("mkdir -p '") + overlay + "'").c_str()) != 0) {
    std::fputs("slam-home-marker: cannot make the overlay directory\n", stderr);
    return 1;
  }
  std::uint64_t overlay_seen = 0;

  const HomeRunSummary sum = home_marker_run(dir, dec, core, opt, [&](const HomeFrame& f) {
    ++n_frames;
    const HomeMarkerResult& r = f.res;
    const double t_s = static_cast<double>(f.t_ns - 0) / 1e9;
    us_sum += f.us;
    us_max = std::max(us_max, f.us);
    ++reasons_all[r.reason];
    if (f.pred_in_view) {
      ++n_view;
      ++reasons_view[r.reason];
    }
    double d_fwd = 0, d_left = 0, d = 0, point_err = 0;
    if (r.found) {
      ++n_found;
      us_found_sum += f.us;
      ++n_us_found;
      d_fwd = r.fwd_m - f.pred_fwd;
      d_left = r.left_m - f.pred_left;
      d = std::hypot(d_fwd, d_left);
      if (r.point_known) {
        ++n_point;
        point_err = rad_to_deg(wrap_pi(r.point_dir_rad - f.pred_point_dir));
      }
      if (f.have_pose) {
        // "In view" means the pose says the origin should be there: a detection with the pose far from the origin is a find of the
        // marker the pose cannot account for (drift beyond a metre) or a false alarm: listed apart.
        if (d <= 1.0) {
          ++n_found_view;
          st_view.d_fwd.push_back(d_fwd);
          st_view.d_left.push_back(d_left);
          st_view.d_norm.push_back(d);
          st_view.scale.push_back(r.scale);
          st_view.range.push_back(r.range_m);
          if (r.point_known) {
            ++n_point_view;
            st_view.dir_err.push_back(point_err);
          }
        } else {
          ++n_found_far;
          char b[200];
          std::snprintf(b, sizeof b, "  frame %llu t %.1f s: found %.2f fwd %.2f left (pose says %.2f, %.2f): off by %.2f m",
                        static_cast<unsigned long long>(f.index), t_s, r.fwd_m, r.left_m, f.pred_fwd, f.pred_left, d);
          if (far_hits.size() < 60) far_hits.emplace_back(b);
        }
      }
    }
    if (tf != nullptr) {
      std::fprintf(tf, "%.3f,%llu,%.2f,%.3f,%.3f,%.3f,%d,%d,%s,", t_s, static_cast<unsigned long long>(f.index), f.pan_deg, f.pred_fwd, f.pred_left,
                   f.pred_range, f.pred_in_view ? 1 : 0, r.found ? 1 : 0, r.reason);
      if (r.found) {
        // the detected centre in the map frame (the pose's): where the pose says the triangle is
        const double mxm = f.pose.x + r.fwd_m * std::cos(f.pose.heading) - r.left_m * std::sin(f.pose.heading);
        const double mym = f.pose.y + r.fwd_m * std::sin(f.pose.heading) + r.left_m * std::cos(f.pose.heading);
        std::fprintf(tf, "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.1f,%.1f,%.1f,%.3f,%.3f,%d,%d,%.3f,%.3f,%.1f,%.3f,%.0f,%.2f,%d,%d,%d,%d,%d,%d,%d,%d,%d\n", r.fwd_m, r.left_m,
                     r.range_m, mxm, mym, d_fwd, d_left, d, r.sigma_m, r.point_known ? 1 : 0, rad_to_deg(r.point_dir_rad), rad_to_deg(f.pred_point_dir),
                     point_err, r.scale, r.side_m, r.area_px, r.mask_px, r.coverage, r.inlier, r.rms_m * 1000.0, r.confidence, f.us, rad_to_deg(r.corner_dir_rad), r.line_pts[0], r.line_pts[1], r.line_pts[2],
                     r.line_vis[0], r.line_vis[1], r.line_vis[2], r.line_match[0], r.line_match[1], r.line_match[2]);
      } else {
        std::fprintf(tf, ",,,,,,,,,,,,,,,,%d,,,,,%.0f,,,,,,,,,,\n", r.mask_px, f.us);
      }
    }
    const bool asked = overlay_frames.count(f.index) != 0;
    if (!overlay.empty() && written < overlay_max && (asked || (overlay_frames.empty() && (r.found || (overlay_all && f.pred_in_view))))) {
      if (!asked && (overlay_seen++ % static_cast<std::uint64_t>(overlay_every)) != 0) return;
      Image im;
      im.w = f.w * 2;
      im.h = f.h * 2;
      im.px.resize(static_cast<std::size_t>(im.w) * static_cast<std::size_t>(im.h) * 3);
      for (int y = 0; y < im.h; ++y)
        for (int x = 0; x < im.w; ++x) {
          const unsigned char* s = f.rgb + (static_cast<std::size_t>(y / 2) * static_cast<std::size_t>(f.w) + static_cast<std::size_t>(x / 2)) * 3;
          im.set(x, y, s[0], s[1], s[2]);
        }
      const CameraModel cam(core.camera, f.w, f.h);
      const double pan_rad = core.pan_sign * deg_to_rad(f.pan_deg);
      const double piv = opt.params.pivot_ahead_m;
      double u = 0, v = 0;
      if (f.pred_in_view || f.have_pose) {
        if (rover_to_pixel(cam, pan_rad, piv, f.pred_fwd, f.pred_left, &u, &v)) {
          im.circle(2 * u, 2 * v, 9, 40, 120, 255);
          im.circle(2 * u, 2 * v, 10, 40, 120, 255);
        }
      }
      if (r.found) {
        // The fitted outline: corners from a fresh run of the detector's own geometry (the same params): rebuild from the result.
        const double side = r.side_m - std::sqrt(3.0) * opt.params.tape_w_m;
        const double rr = side / std::sqrt(3.0);
        double cu[3], cv[3];
        bool okc = true;
        for (int k = 0; k < 3; ++k) {
          const double a = r.corner_dir_rad + k * 2.0 * kPi / 3.0;
          okc = okc && rover_to_pixel(cam, pan_rad, piv, r.fwd_m + rr * std::cos(a), r.left_m + rr * std::sin(a), &cu[k], &cv[k]);
        }
        if (okc)
          for (int k = 0; k < 3; ++k) im.line(2 * cu[k], 2 * cv[k], 2 * cu[(k + 1) % 3], 2 * cv[(k + 1) % 3], 255, 40, 40);
        if (rover_to_pixel(cam, pan_rad, piv, r.fwd_m, r.left_m, &u, &v)) {
          im.line(2 * u - 8, 2 * v, 2 * u + 8, 2 * v, 255, 255, 0);
          im.line(2 * u, 2 * v - 8, 2 * u, 2 * v + 8, 255, 255, 0);
        }
        if (r.point_known && rover_to_pixel(cam, pan_rad, piv, r.fwd_m + rr * std::cos(r.point_dir_rad), r.left_m + rr * std::sin(r.point_dir_rad), &u, &v))
          im.circle(2 * u, 2 * v, 7, 255, 0, 255);
      }
      char name[160];
      std::snprintf(name, sizeof name, "/%06llu_%s.jpg", static_cast<unsigned long long>(f.index), r.found ? "found" : "miss");
      if (write_jpeg(overlay + name, im)) ++written;
    }
  });
  if (tf != nullptr && tf != stdout) std::fclose(tf);
  if (!sum.ok) {
    std::fprintf(stderr, "slam-home-marker: %s\n", sum.error.c_str());
    return 1;
  }
  std::printf("recording        %s\n", dir.c_str());
  std::printf("frames           %llu read (every %d), %llu run, %llu with a pose, %llu decode failures\n", static_cast<unsigned long long>(sum.frames), opt.every,
              static_cast<unsigned long long>(sum.run), static_cast<unsigned long long>(sum.with_pose), static_cast<unsigned long long>(sum.decode_failures));
  std::printf("marker           side %.2f m (outer), tape %.3f m, range %.2f to %.2f m\n", opt.params.side_m, opt.params.tape_w_m, opt.params.min_range_m,
              opt.params.max_range_m);
  std::printf("origin in view   %llu frames (the pose puts the origin in the picture at 0.6 to 2.5 m)\n", static_cast<unsigned long long>(n_view));
  std::printf("found            %llu frames in all; %llu within 1 m of where the pose says the origin is, %llu farther off\n",
              static_cast<unsigned long long>(n_found), static_cast<unsigned long long>(n_found_view), static_cast<unsigned long long>(n_found_far));
  std::printf("point read       %llu of the found frames (%llu of those near the origin)\n", static_cast<unsigned long long>(n_point),
              static_cast<unsigned long long>(n_point_view));
  if (!st_view.d_norm.empty()) {
    const Stats& s = st_view;
    std::printf("detected minus predicted (the pose's error at home), found frames within 1 m, n %zu:\n", s.d_norm.size());
    std::printf("  forward  mean %+.3f sd %.3f  p10 %+.3f median %+.3f p90 %+.3f m\n", mean_of(s.d_fwd), sd_of(s.d_fwd), pct(s.d_fwd, 0.1), pct(s.d_fwd, 0.5),
                pct(s.d_fwd, 0.9));
    std::printf("  left     mean %+.3f sd %.3f  p10 %+.3f median %+.3f p90 %+.3f m\n", mean_of(s.d_left), sd_of(s.d_left), pct(s.d_left, 0.1), pct(s.d_left, 0.5),
                pct(s.d_left, 0.9));
    std::printf("  distance median %.3f p90 %.3f max %.3f m\n", pct(s.d_norm, 0.5), pct(s.d_norm, 0.9), pct(s.d_norm, 1.0));
    std::printf("  fitted size (scale of the nominal) mean %.3f sd %.3f; range of the finds %.2f to %.2f m\n", mean_of(s.scale), sd_of(s.scale), pct(s.range, 0),
                pct(s.range, 1));
    if (!s.dir_err.empty())
      std::printf("  point direction minus the pose's south (heading error), n %zu: mean %+.1f sd %.1f deg, median %+.1f\n", s.dir_err.size(), mean_of(s.dir_err),
                  sd_of(s.dir_err), pct(s.dir_err, 0.5));
  }
  std::printf("detector time    %.2f ms a frame (mean), %.2f ms (max); %.2f ms a found frame\n", us_sum / static_cast<double>(std::max<std::uint64_t>(1, n_frames)) / 1e3, us_max / 1e3,
              us_found_sum / static_cast<double>(std::max<std::uint64_t>(1, n_us_found)) / 1e3);
  std::printf("not found, why, over the frames with the origin in view:\n");
  for (const auto& kv : reasons_view)
    if (std::strcmp(kv.first.c_str(), "found") != 0) std::printf("  %-26s %llu\n", kv.first.c_str(), static_cast<unsigned long long>(kv.second));
  std::printf("all frames, by outcome:\n");
  for (const auto& kv : reasons_all) std::printf("  %-26s %llu\n", kv.first.c_str(), static_cast<unsigned long long>(kv.second));
  if (!far_hits.empty()) {
    std::printf("found more than 1 m from where the pose says the origin is:\n");
    for (const auto& s : far_hits) std::printf("%s\n", s.c_str());
  }
  if (!overlay.empty()) std::printf("overlays         %d written to %s\n", written, overlay.c_str());
  return 0;
}
