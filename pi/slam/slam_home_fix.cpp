// slam-home-fix: the home fix (home_fix.hpp) over recordings of one map, fix off and fix on, with the tables docs/2026-12-09-home-fix.md is made of.
// It reads; it never writes into a recording.
//
//   slam-home-fix DIR [DIR ...] [--rate HZ] [--finds-off FILE] [--finds-on FILE] [--fixes FILE] [--conf FILE] [--decoder tj|libjpeg]
//                 [--min-finds N] [--window S] [--max-speed M/S] [--max-turn DPS] [--cap M] [--gate-base M] [--gate-sigma K] [--gate-per-m M]
//                 [--point-finds K] [--agree-k K]
//
// The recordings are one map's runs in order (the filter ran across them: the last pose of a run is the first of the next); one shift is carried
// over. For each, the detector runs at --rate (default 3 a second), then the fixer is simulated twice on the same finds: OFF (shadow: judged and
// counted, never applied: the map frame stays the filter's) and ON. The table per run says the finds, the fixes applied and refused, the size of
// each applied correction, the triangle's apparent place in the map frame before and after, and the next-sighting check (the finds that were not
// part of a fix and came 3 s or more after one: where do they put the triangle, which is at (0, 0)).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "home_fix_replay.hpp"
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
    "usage: slam-home-fix DIR [DIR ...] [--rate HZ] [--finds-off FILE] [--finds-on FILE] [--fixes FILE] [--conf FILE] [--decoder tj|libjpeg]\n"
    "                     [--min-finds N] [--window S] [--max-speed M/S] [--max-turn DPS] [--cap M] [--gate-base M] [--gate-sigma K]\n"
    "                     [--gate-per-m M] [--point-finds K] [--agree-k K]\n";

double deg(double r) { return r * 180.0 / kPi; }

void put_finds(std::FILE* f, int run, std::int64_t t0, const std::vector<HomeFindRow>& rows) {
  for (const HomeFindRow& r : rows) {
    std::fprintf(f, "%d,%.3f,%.4f,%.4f,%.3f,%.3f,", run, static_cast<double>(r.t_ns - t0) * 1e-9, r.fwd_m, r.left_m, r.range_m, r.sigma_m);
    if (r.point_known) std::fprintf(f, "%.2f,", deg(r.point_rad));
    else std::fputs(",", f);
    std::fprintf(f, "%.4f,%.4f,%.3f,%.4f,%.4f,%.4f,%.3f,%.1f,%d,%u,%d,%s\n", r.pose_x, r.pose_y, deg(r.pose_h), r.tri_x, r.tri_y, r.implied_err_m, r.speed_mps,
                 deg(r.turn_rad_s), r.sharp ? 1 : 0, r.fix_id, r.applied ? 1 : 0, r.note);
  }
}
// ---- the check against the picture (--overlay): the frame with where the raw pose and the corrected pose each say the map's origin is ----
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
  void circle(double cx, double cy, double rad, int r, int g, int b) {
    for (int i = 0; i < 96; ++i) {
      const double a = 2 * kPi * i / 96;
      const int x = static_cast<int>(std::lround(cx + rad * std::cos(a))), y = static_cast<int>(std::lround(cy + rad * std::sin(a)));
      set(x, y, r, g, b);
      set(x + 1, y, r, g, b);
      set(x, y + 1, r, g, b);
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
  jpeg_set_quality(&c, 88, TRUE);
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

bool rover_to_pixel(const CameraModel& cam, double pan_rad, double fwd, double left, double* u, double* v) {
  const double a = cam.mounted() ? cam.config().mount.gain * pan_rad : pan_rad;
  const double dx = fwd - HomeMarkerParams().pivot_ahead_m, dy = left;
  const double hx = std::cos(a) * dx + std::sin(a) * dy, hy = -std::sin(a) * dx + std::cos(a) * dy;
  return cam.mounted() ? cam.floor_to_pixel(cam.pose_at(pan_rad), hx, hy, u, v) : cam.floor_to_pixel(hx, hy, u, v);
}

const char* const kFindsHeader = "run,t_s,fwd_m,left_m,range_m,sigma_m,point_deg,pose_x,pose_y,pose_h_deg,tri_x,tri_y,implied_err_m,speed_mps,turn_dps,sharp,fix_id,applied,note\n";

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fputs(kUsage, stderr);
    return 2;
  }
  std::vector<std::string> dirs;
  std::string finds_off, finds_on, fixes_path, conf_path, decoder_name, overlay_dir, at_list;
  double rate = 3.0;
  HomeFixConfig cfg;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto val = [&](double* d) {
      if (i + 1 >= argc) return false;
      *d = std::atof(argv[++i]);
      return true;
    };
    double d = 0;
    if (a == "--rate") {
      if (!val(&rate)) return 2;
    } else if (a == "--min-finds") {
      if (!val(&d)) return 2;
      cfg.min_finds = static_cast<int>(d);
    } else if (a == "--window") {
      if (!val(&cfg.window_s)) return 2;
    } else if (a == "--max-speed") {
      if (!val(&cfg.max_speed_mps)) return 2;
    } else if (a == "--max-turn") {
      if (!val(&d)) return 2;
      cfg.max_turn_rad_s = d * kPi / 180.0;
    } else if (a == "--cap") {
      if (!val(&cfg.gate_cap_m)) return 2;
    } else if (a == "--guard-base") {
      if (!val(&cfg.guard_base_m)) return 2;
    } else if (a == "--guard-per-m") {
      if (!val(&cfg.guard_per_m)) return 2;
    } else if (a == "--gate-base") {
      if (!val(&cfg.gate_base_m)) return 2;
    } else if (a == "--gate-sigma") {
      if (!val(&cfg.gate_sigma_k)) return 2;
    } else if (a == "--gate-per-m") {
      if (!val(&cfg.gate_per_m)) return 2;
    } else if (a == "--point-finds") {
      if (!val(&d)) return 2;
      cfg.min_point_finds = static_cast<int>(d);
    } else if (a == "--agree-k") {
      if (!val(&cfg.agree_k)) return 2;
    } else if (a == "--finds-off" || a == "--finds-on" || a == "--fixes" || a == "--conf" || a == "--decoder" || a == "--overlay" || a == "--at") {
      if (i + 1 >= argc) return 2;
      const char* v = argv[++i];
      (a == "--finds-off" ? finds_off : a == "--finds-on" ? finds_on : a == "--fixes" ? fixes_path : a == "--conf" ? conf_path : a == "--overlay" ? overlay_dir : a == "--at" ? at_list : decoder_name) = v;
    } else if (!a.empty() && a[0] != '-') {
      dirs.push_back(a);
    } else {
      std::fputs(kUsage, stderr);
      return 2;
    }
  }
  if (dirs.empty()) {
    std::fputs(kUsage, stderr);
    return 2;
  }
  if (!conf_path.empty()) setenv("ROVER_CONF", conf_path.c_str(), 1);
  rover_conf::Conf conf = conf_path.empty() ? rover_conf::defaults() : rover_conf::read("slam-home-fix");
  std::fprintf(stderr, "slam-home-fix: mount: %s\n", rover::slam::apply_recording_mount(&conf, dirs[0]).c_str());  // the first recording's own (an old one: the old mast's)
  const CoreConfig core = core_config_from(conf);
  HomeMarkerParams marker_params;  // the detector's range limits for this recording's mount
  rover::slam::follow_mount(rover::slam::MountGeometry::from(core.camera, std::stoi(conf.at("stream_width")) / 2, std::stoi(conf.at("stream_height")) / 2),
                            &marker_params);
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
    std::fputs("slam-home-fix: no JPEG decoder in this build\n", stderr);
    return 1;
  }

  // COLLECT
  std::vector<std::vector<HomeObs>> runs(dirs.size());
  std::vector<std::int64_t> t0(dirs.size(), 0);
  for (std::size_t k = 0; k < dirs.size(); ++k) {
    const HomeCollectSummary s = home_collect(dirs[k], dec, core, rate, marker_params, &runs[k]);
    if (!s.ok) {
      std::fprintf(stderr, "slam-home-fix: %s: %s\n", dirs[k].c_str(), s.error.c_str());
      return 1;
    }
    t0[k] = runs[k].empty() ? 0 : runs[k].front().t_ns;
    std::printf("run %zu %s: %llu frames with a pose, detector %llu times at %.1f a second, %llu finds; detector %.2f ms a run (mean), %.2f ms (max), %.2f ms a find\n", k + 1,
                dirs[k].c_str(), static_cast<unsigned long long>(s.with_pose), static_cast<unsigned long long>(s.detector_runs), rate,
                static_cast<unsigned long long>(s.found), s.detector_runs ? s.detect_us_sum / static_cast<double>(s.detector_runs) * 1e-3 : 0.0, s.detect_us_max * 1e-3,
                s.found ? s.detect_found_us_sum / static_cast<double>(s.found) * 1e-3 : 0.0);
    if (k > 0 && !runs[k].empty() && !runs[k - 1].empty()) {
      const HomeObs& a = runs[k - 1].back();
      const HomeObs& b = runs[k].front();
      std::printf("   (carried over: the last pose of run %zu is (%.3f, %.3f), the first of this run (%.3f, %.3f), %.1f s later)\n", k, a.x, a.y, b.x, b.y,
                  static_cast<double>(b.t_ns - a.t_ns) * 1e-9);
    }
  }

  // SIMULATE: off (shadow), then on.
  std::vector<HomeSimResult> off(dirs.size()), on(dirs.size());
  for (int mode = 0; mode < 2; ++mode) {
    HomeFixConfig c = cfg;
    c.act = mode == 1;
    HomeShift carry;
    double carry_var = 0;
    for (std::size_t k = 0; k < dirs.size(); ++k) home_simulate(runs[k], c, &carry, &carry_var, mode == 0 ? &off[k] : &on[k]);
  }

  std::FILE* fo = finds_off.empty() ? nullptr : std::fopen(finds_off.c_str(), "w");
  std::FILE* fn = finds_on.empty() ? nullptr : std::fopen(finds_on.c_str(), "w");
  std::FILE* fx = fixes_path.empty() ? nullptr : std::fopen(fixes_path.c_str(), "w");
  if (fo) std::fputs(kFindsHeader, fo);
  if (fn) std::fputs(kFindsHeader, fn);
  if (fx) std::fputs("run,id,t_s,t_applied_s,err_m,gate_m,dx_m,dy_m,dturn_deg,sigma_m,sd_pos_m,d_since_m,n_finds,n_point,heading,applied\n", fx);

  std::printf("\nconfig: N=%d T=%.2f s, sharp: speed <= %.3f m/s and turn <= %.1f deg/s, agree %.1f sigma + %.0f mm, K=%d within %.1f deg, gate min(%.2f, %.2f + %.1f sd + %.2f d_since)\n",
              cfg.min_finds, cfg.window_s, cfg.max_speed_mps, deg(cfg.max_turn_rad_s), cfg.agree_k, cfg.agree_floor_m * 1000, cfg.min_point_finds, deg(cfg.point_agree_rad),
              cfg.gate_cap_m, cfg.gate_base_m, cfg.gate_sigma_k, cfg.gate_per_m);
  std::printf("\n%-4s %-6s %6s %6s %6s | %5s %5s %5s %5s %5s %5s | %s\n", "run", "mode", "finds", "sharp", "inFix", "appl", "repl", "refG", "refD", "hdgOK", "hdgNo",
              "applied corrections (m, with turn deg)");
  for (std::size_t k = 0; k < dirs.size(); ++k) {
    for (int mode = 0; mode < 2; ++mode) {
      const HomeSimResult& r = mode == 0 ? off[k] : on[k];
      int sharp = 0, in_fix = 0;
      for (const HomeFindRow& f : r.finds) {
        if (f.sharp) ++sharp;
        if (f.fix_id != 0) ++in_fix;
      }
      std::printf("%-4zu %-6s %6llu %6d %6d | %5llu %5llu %5llu %5llu %5llu %5llu |", k + 1, mode == 0 ? "off" : "on", static_cast<unsigned long long>(r.stats.finds), sharp, in_fix,
                  static_cast<unsigned long long>(mode == 0 ? r.stats.fixes_shadow : r.stats.fixes_applied), static_cast<unsigned long long>(r.stats.fixes_replaced),
                  static_cast<unsigned long long>(r.stats.refused_gate), static_cast<unsigned long long>(r.stats.refused_disagree),
                  static_cast<unsigned long long>(r.stats.heading_applied), static_cast<unsigned long long>(r.stats.heading_refused));
      if (mode == 1)
        for (const HomeFixRow& f : r.fixes)
          if (f.applied) std::printf(" %.2f%s", f.err_m, f.heading ? ("/" + std::to_string(static_cast<int>(std::lround(deg(f.dturn)))) + "deg").c_str() : "");
      std::printf("\n");
      if (mode == 0 && fo) put_finds(fo, static_cast<int>(k + 1), t0[k], r.finds);
      if (mode == 1 && fn) put_finds(fn, static_cast<int>(k + 1), t0[k], r.finds);
      if (mode == 1 && fx)
        for (const HomeFixRow& f : r.fixes)
          std::fprintf(fx, "%zu,%u,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f,%.4f,%.2f,%d,%d,%d,%d\n", k + 1, f.id, static_cast<double>(f.t_ns - t0[k]) * 1e-9,
                       f.applied ? static_cast<double>(f.t_applied_ns - t0[k]) * 1e-9 : 0.0, f.err_m, f.gate_m, f.dx, f.dy, deg(f.dturn), f.sigma_m, f.sd_pos, f.d_since,
                       f.n_finds, f.n_point, f.heading ? 1 : 0, f.applied ? 1 : 0);
    }
  }

  // The triangle's apparent place in the map frame, before (off) and after (on): sharp finds, per run, all of them and those after the run's first applied fix.
  std::printf("\ntriangle's apparent place in the map frame (it should be 0, 0), sharp finds:\n");
  std::printf("%-4s %-8s %5s %-22s %-22s %s\n", "run", "mode", "n", "mean (x, y) m", "|place| mean / median / max m", "after the run's first applied fix: n, mean |place|, median");
  for (std::size_t k = 0; k < dirs.size(); ++k) {
    std::int64_t first_fix = 0;
    for (const HomeFixRow& f : on[k].fixes)
      if (f.applied && (first_fix == 0 || f.t_applied_ns < first_fix)) first_fix = f.t_applied_ns;
    for (int mode = 0; mode < 2; ++mode) {
      const HomeSimResult& r = mode == 0 ? off[k] : on[k];
      std::vector<double> all, after;
      double sx = 0, sy = 0;
      for (const HomeFindRow& f : r.finds) {
        if (!f.sharp) continue;
        const double e = std::hypot(f.tri_x, f.tri_y);
        all.push_back(e);
        sx += f.tri_x;
        sy += f.tri_y;
        if (first_fix != 0 && f.t_ns >= first_fix) after.push_back(e);
      }
      const auto med = [](std::vector<double> v) {
        if (v.empty()) return 0.0;
        std::sort(v.begin(), v.end());
        return v[v.size() / 2];
      };
      const auto mean = [](const std::vector<double>& v) {
        double s = 0;
        for (double x : v) s += x;
        return v.empty() ? 0.0 : s / static_cast<double>(v.size());
      };
      const double n = static_cast<double>(all.size());
      std::printf("%-4zu %-8s %5zu (%+.3f, %+.3f)         %.3f / %.3f / %.3f          %zu, %.3f, %.3f\n", k + 1, mode == 0 ? "before" : "after", all.size(),
                  n > 0 ? sx / n : 0.0, n > 0 ? sy / n : 0.0, mean(all), med(all), all.empty() ? 0.0 : *std::max_element(all.begin(), all.end()), after.size(), mean(after), med(after));
    }
  }

  // The next sighting: finds that are not part of a fix, 3 s or more after an applied fix of the same run (and the same finds without the fix).
  std::printf("\nnext sighting (finds in no fix, sharp, 3 s or more after an applied fix of the run): |place| in the map frame, fix off -> fix on\n");
  for (std::size_t k = 0; k < dirs.size(); ++k) {
    std::map<std::int64_t, double> before;
    for (const HomeFindRow& f : off[k].finds)
      if (f.sharp) before[f.t_ns] = std::hypot(f.tri_x, f.tri_y);
    std::vector<std::int64_t> applied_t;
    for (const HomeFixRow& f : on[k].fixes)
      if (f.applied) applied_t.push_back(f.t_applied_ns);
    std::vector<double> b, a;
    std::vector<double> gap;
    for (const HomeFindRow& f : on[k].finds) {
      if (!f.sharp || f.fix_id != 0) continue;
      std::int64_t last = 0;
      for (const std::int64_t t : applied_t)
        if (t <= f.t_ns && t > last) last = t;
      if (last == 0 || f.t_ns - last < 3000000000LL) continue;
      const auto it = before.find(f.t_ns);
      if (it == before.end()) continue;
      b.push_back(it->second);
      a.push_back(std::hypot(f.tri_x, f.tri_y));
      gap.push_back(static_cast<double>(f.t_ns - last) * 1e-9);
    }
    const auto mean = [](const std::vector<double>& v) {
      double s = 0;
      for (double x : v) s += x;
      return v.empty() ? 0.0 : s / static_cast<double>(v.size());
    };
    const auto pct = [](std::vector<double> v, double p) {
      if (v.empty()) return 0.0;
      std::sort(v.begin(), v.end());
      return v[static_cast<std::size_t>(p * static_cast<double>(v.size() - 1))];
    };
    std::printf("run %zu: n %zu, after fix %.3f m mean (median %.3f, p90 %.3f, max %.3f); the same finds without it %.3f m mean (median %.3f); seconds after the fix: median %.0f, max %.0f\n",
                k + 1, a.size(), mean(a), pct(a, 0.5), pct(a, 0.9), pct(a, 1.0), mean(b), pct(b, 0.5), pct(gap, 0.5), pct(gap, 1.0));
  }
  // The check against the picture: for each "run:seconds" of --at, the detector-run frame nearest that time, with the map origin's place as the raw pose says it
  // (blue) and as the corrected pose (fix on) says it (magenta). The triangle is the yellow shape in the picture: the circle that sits on it is the one that is right.
  if (!overlay_dir.empty() && !at_list.empty()) {
    if (std::system((std::string("mkdir -p '") + overlay_dir + "'").c_str()) != 0) return 1;
    std::printf("\nthe picture check (blue: the raw pose's place of the map origin, magenta: with the fixes so far):\n");
    std::size_t p = 0;
    while (p < at_list.size()) {
      std::size_t e = at_list.find(',', p);
      if (e == std::string::npos) e = at_list.size();
      const std::string item = at_list.substr(p, e - p);
      p = e + 1;
      const std::size_t colon = item.find(':');
      if (colon == std::string::npos) continue;
      const std::size_t k = static_cast<std::size_t>(std::atoi(item.substr(0, colon).c_str())) - 1;
      const double want_s = std::atof(item.substr(colon + 1).c_str());
      if (k >= runs.size() || runs[k].empty()) continue;
      std::size_t best = runs[k].size();
      double best_d = 1e18;
      for (std::size_t i = 0; i < runs[k].size(); ++i) {
        if (!runs[k][i].detected_run) continue;
        const double d = std::fabs(static_cast<double>(runs[k][i].t_ns - t0[k]) * 1e-9 - want_s);
        if (d < best_d) {
          best_d = d;
          best = i;
        }
      }
      if (best == runs[k].size()) continue;
      const HomeObs& o = runs[k][best];
      rover::RecordingReader rd;
      std::string err;
      if (!rd.open(dirs[k], err)) continue;
      rover::Item it;
      bool got = false;
      std::vector<unsigned char> rgb(static_cast<std::size_t>(kHomeMaxW) * kHomeMaxH * 3);
      int w = 0, h = 0;
      while (rd.next(it)) {
        if (it.is_frame && it.boot_ns == o.t_ns) {
          got = dec->decode_half_rgb(it.data, it.size, rgb.data(), rgb.size(), &w, &h);
          break;
        }
      }
      if (!got) continue;
      Image im;
      im.w = w * 2;
      im.h = h * 2;
      im.px.resize(static_cast<std::size_t>(im.w) * static_cast<std::size_t>(im.h) * 3);
      for (int y = 0; y < im.h; ++y)
        for (int x = 0; x < im.w; ++x) {
          const unsigned char* s = &rgb[(static_cast<std::size_t>(y / 2) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x / 2)) * 3];
          im.set(x, y, s[0], s[1], s[2]);
        }
      const CameraModel cam(core.camera, w, h);
      const double pan_rad = core.pan_sign * deg_to_rad(o.pan_deg);
      for (int which = 0; which < 2; ++which) {
        OdomPose op;
        op.x = o.x;
        op.y = o.y;
        op.heading = o.h;
        if (which == 1) on[k].shift_at[best].apply(&op.x, &op.y, &op.heading);
        double fwd = 0, left = 0, u = 0, v = 0;
        origin_in_rover(op, &fwd, &left);
        const bool ok = rover_to_pixel(cam, pan_rad, fwd, left, &u, &v);
        std::printf("  run %zu t %.1f s: %s pose (%.2f, %.2f, %.0f deg) puts the origin %.2f m ahead, %.2f left of the rover%s", k + 1, want_s, which == 0 ? "raw" : "fixed", op.x, op.y,
                    deg(op.heading), fwd, left, ok ? "" : " (out of the picture)");
        if (ok) std::printf(", pixel (%.0f, %.0f) of %dx%d", u, v, w, h);
        std::printf("\n");
        if (ok) im.circle(u * 2, v * 2, 24, which == 0 ? 40 : 255, which == 0 ? 80 : 0, which == 0 ? 255 : 255);
      }
      char name[200];
      std::snprintf(name, sizeof name, "%s/run%zu-t%04.0f.jpg", overlay_dir.c_str(), k + 1, want_s);
      if (!write_jpeg(name, im)) std::fprintf(stderr, "slam-home-fix: could not write %s\n", name);
    }
  }
  if (fo) std::fclose(fo);
  if (fn) std::fclose(fn);
  if (fx) std::fclose(fx);
  return 0;
}
