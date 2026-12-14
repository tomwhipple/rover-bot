// slam-live: the service's own map side over recordings (rover-bot#45). The classes roverslam runs on its rs-map thread, wired as Slam's constructor
// and prepare_keep() wire them (slam_app.hpp), with the shipped settings: MapWorker (the mapper, the station detector), the Keeper (keyframes, the
// saved map), the LiveCorrector (off, shadow or on), the HomeService (the home marker's fix as MapObserver), the FloorFeed, and the same rings and
// MapEventTap between them. What is not run is the producer side: the frames and States come from the recording, and the poses are the live
// filter's own (odom.csv), as in slam-landmarks. One thread (rs-core, the frame thread and rs-map are one loop here), so what it times is exactly what
// rs-map would spend.
//
//   slam-live DIR [DIR ...] --conf FILE [--corrections off|shadow|on] [--home fix|off] [--out DIR]
//
// Per run it writes OUT/runN/corrections.csv and run.txt (the extras' lines, as the service's RunRecorder would), and prints one line of counters and a
// digest of what the service publishes: the frame (SharedFrame: what the pose publisher reads), the stations' poses, the fixes posted to the filter,
// the grid. A shadow run must give the digest of an off run: shadow changes nothing.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "boot_clock.hpp"
#include "corrector_setup.hpp"
#include "floor_feed.hpp"
#include "home_service.hpp"
#include "live_correction.hpp"
#include "map_service.hpp"
#include "odom_replay.hpp"
#include "orb_describer.hpp"
#include "../vision/recording.hpp"
#include "../rover_conf.hpp"
#include "shared_frame.hpp"
#include "slam_lib.hpp"
#include "spsc_ring.hpp"
#include "state_decode.hpp"
#include "station_keeper.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

namespace {

using namespace rover::slam;

struct Fnv {
  std::uint64_t h = 1469598103934665603ull;
  void bytes(const void* p, std::size_t n) {
    const unsigned char* c = static_cast<const unsigned char*>(p);
    for (std::size_t i = 0; i < n; ++i) {
      h ^= c[i];
      h *= 1099511628211ull;
    }
  }
  template <class T>
  void add(const T& v) {
    bytes(&v, sizeof v);
  }
};

#if defined(ROVERSLAM_HAVE_TURBOJPEG)
using Dec = TjDecoder;
#else
using Dec = LibjpegDecoder;
#endif

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> dirs;
  std::string conf_path, out_dir = "build/live", mode = "shadow", home_mode = "fix";
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto val = [&]() -> const char* { return i + 1 < argc ? argv[++i] : ""; };
    if (a == "--conf") conf_path = val();
    else if (a == "--corrections") mode = val();
    else if (a == "--home") home_mode = val();
    else if (a == "--out") out_dir = val();
    else if (!a.empty() && a[0] != '-') dirs.push_back(a);
    else {
      std::fputs("usage: slam-live DIR [DIR ...] --conf FILE [--corrections off|shadow|on] [--home fix|off] [--out DIR]\n", stderr);
      return 2;
    }
  }
  if (dirs.empty() || (mode != "off" && mode != "shadow" && mode != "on") || (home_mode != "fix" && home_mode != "off")) {
    std::fputs("slam-live: the recordings of one map in order; --corrections off|shadow|on; --home fix|off\n", stderr);
    return 2;
  }
  if (!conf_path.empty()) setenv("ROVER_CONF", conf_path.c_str(), 1);
  rover_conf::Conf conf = conf_path.empty() ? rover_conf::defaults() : rover_conf::read("slam-live");
  if (!dirs.empty()) std::fprintf(stderr, "slam-live: mount: %s\n", rover::slam::apply_recording_mount(&conf, dirs[0]).c_str());  // the first run's own (an old one: the old mast's)
  const CoreConfig core = core_config_from(conf);
  const int pan_tau_ms = std::stoi(conf.at("slam_pan_tau_ms"));

  // ---- the settings, as main.cpp makes them for the real rover (slam_range_sensor auto = none: the camera is the range sensor) ----
  MapConfig mapc = map_config_from(core);
  mapc.floor.enabled = true;
  {
    FloorConfig& fc = mapc.floor;
    fc.sonar_certifies = false;
    fc.start_frames = 3;
    fc.follower.expose_pct = 45;
    fc.period_s = 0.1;
    fc.far_confirm_m = 0.75;
    fc.declare_strip = true;
    fc.corridor_half_m = (std::stoi(conf.at("slam_body_half_mm")) + std::stoi(conf.at("slam_body_margin_mm"))) / 1000.0;
  }
  StationConfig sc;
  sc.pan_sign = core.pan_sign;
  sc.no_range = true;
  sc.sweep_span_deg = 80.0;
  HomeServiceConfig hc;
  hc.camera = core.camera;
  hc.pan_sign = core.pan_sign;
  hc.pan_lag_ns = mapc.pan_lag_ns;
  hc.rate_hz = static_cast<double>(std::stoi(conf.at("slam_home_rate_decihz"))) / 10.0;
  hc.fix.act = true;
  hc.fix.min_finds = std::stoi(conf.at("slam_home_finds"));
  hc.fix.window_s = static_cast<double>(std::stoi(conf.at("slam_home_window_ms"))) / 1000.0;
  hc.fix.min_point_finds = std::stoi(conf.at("slam_home_point_finds"));
  hc.fix.gate_cap_m = static_cast<double>(std::stoi(conf.at("slam_home_gate_cap_mm"))) / 1000.0;
  hc.fix.guard_base_m = static_cast<double>(std::stoi(conf.at("slam_home_guard_base_mm"))) / 1000.0;
  hc.fix.guard_per_m = static_cast<double>(std::stoi(conf.at("slam_home_guard_per_m_mm"))) / 1000.0;
  hc.fix.max_speed_mps = static_cast<double>(std::stoi(conf.at("slam_home_max_speed_mmps"))) / 1000.0;
  hc.fix.max_turn_rad_s = static_cast<double>(std::stoi(conf.at("slam_home_max_turn_dps"))) * kPi / 180.0;

  Dec dec_frame, dec_floor, dec_keep;
  std::unique_ptr<KeyframeDescriber> describer = make_orb_describer(500);

  KeeperConfig kc;
  kc.root = out_dir + "/maps";
  kc.map_id = "live";
  kc.boot_id = "slam-live";
  kc.cell_m = mapc.cell_m;
  kc.rule.pan_lag_ns = mapc.pan_lag_ns;
  kc.rule.pan_tau_ns = static_cast<std::int64_t>(pan_tau_ms) * 1000000LL;
  LiveCorrectionConfig lcc;
  lcc.enabled = mode != "off";
  lcc.redraw = false;  // no range sensor: the redraw is of the sonar's arcs (main.cpp)
  lcc.apply = mode == "on";
  corrector_config_from(core, mapc, pan_tau_ms, &lcc.corr);

  // ---- the wiring of Slam's constructor ----
  FixSlot fix_slot;
  SharedFrame shared_frame;
  MapWorker mw(mapc, 2048, 1000000000);
  SpscRing<FloorJpegSlot> floor_ring(8);
  FloorFeed floor_feed(mw.mapper_for_feed(), &dec_floor, mapc.floor.period_s);
  std::unique_ptr<HomeService> home;
  if (home_mode == "fix") {
    home.reset(new HomeService(hc, &fix_slot));
    floor_feed.set_home(home.get());
    mw.set_observer(home.get());
  }
  SpscRing<KeyFrameSlot> keep_frames(64);
  SpscRing<KeepMsg> keep_msgs(256);
  Keeper keeper(kc, &dec_keep, describer.get(), &keep_frames, &keep_msgs);
  if (lcc.enabled) keeper.set_live(std::unique_ptr<LiveCorrector>(new LiveCorrector(lcc, mapc)));
  keeper.set_fix_slot(&fix_slot);
  keeper.set_frame_shift(mw.frame_shift());
  mw.set_clock(&boot_ns);
  floor_feed.set_clock(&boot_ns);
  if (home) home->set_clock(&boot_ns);
  mw.set_origin(FrameOrigin());
  shared_frame.store(FrameOrigin(), 0);
  mw.set_frame_sink([](void* c, const FrameOrigin& f, std::int64_t t) { static_cast<SharedFrame*>(c)->store(f, t); }, &shared_frame);
  std::string err;
  std::string mk = "mkdir -p '" + out_dir + "/maps'";
  if (std::system(mk.c_str()) != 0) return 1;
  if (!keeper.start(nullptr, &err)) {
    std::fprintf(stderr, "slam-live: %s\n", err.c_str());
    return 1;
  }
  mw.enable_stations(sc, keeper.next_station_id(), false, 0, 0, 0, &keeper);
  MapEventTap tap(&mw.events());
  LiveExtras live_extras(&keeper);
  ExtrasList extras;
  extras.add(home.get());
  if (lcc.enabled) extras.add(&live_extras);

  Fnv digest_frame, digest_fix;
  std::uint64_t frame_changes = 0, pumps = 0;
  std::int64_t last_frame_seq = -1;
  FrameOrigin last_frame;
  std::uint64_t fixes_seen = 0;
  std::int64_t worst_pump_ns = 0;
  const auto pump = [&](std::int64_t now) {
    keeper.drain_frames();
    floor_feed.drain(&floor_ring);
    mw.step(now, false);
    while (KeepMsg* m = keep_msgs.front()) {  // the bus thread's job: take the announcements
      (void)m;
      keep_msgs.pop();
    }
    std::int64_t cb = 0;
    const FrameOrigin f = shared_frame.load(&cb);
    if (f.on != last_frame.on || f.x != last_frame.x || f.y != last_frame.y || f.heading != last_frame.heading) {
      ++frame_changes;
      digest_frame.add(f.on);
      digest_frame.add(f.x);
      digest_frame.add(f.y);
      digest_frame.add(f.heading);
      last_frame = f;
    }
    (void)last_frame_seq;
    ++pumps;
  };

  std::uint64_t index = 0, frames = 0;
  std::vector<unsigned char> grey(kMaxGrey);
  for (std::size_t r = 0; r < dirs.size(); ++r) {
    std::map<std::int64_t, OdomOut> odom;
    if (!load_odom_csv(dirs[r] + "/odom.csv", &odom)) {
      std::fprintf(stderr, "slam-live: %s: no usable odom.csv\n", dirs[r].c_str());
      return 1;
    }
    rover::RecordingReader rd;
    if (!rd.open(dirs[r], err)) {
      std::fprintf(stderr, "slam-live: %s: %s\n", dirs[r].c_str(), err.c_str());
      return 1;
    }
    const std::string run_dir = out_dir + "/run" + std::to_string(r + 1);
    if (std::system(("mkdir -p '" + run_dir + "'").c_str()) != 0) return 1;
    const auto begin_kv = extras.extras_begin(run_dir);
    const std::uint64_t st0 = keeper.stats().stations;
    rover::Item it;
    while (rd.next(it)) {
      if (it.is_frame) {
        ++frames;
        int w = 0, h = 0;
        if (!dec_frame.decode_half_grey(it.data, it.size, grey.data(), grey.size(), &w, &h)) continue;
        if (it.size <= kMaxKeyJpeg) {
          if (KeyFrameSlot* k = keep_frames.claim()) {
            k->sensor_boot_ns = it.boot_ns;
            k->arrival_ns = it.boot_ns;
            k->index = index;
            k->sharpness = frame_sharpness(grey.data(), w, h);
            k->size = static_cast<std::uint32_t>(it.size);
            std::memcpy(k->data, it.data, it.size);
            keep_frames.publish();
          }
        }
        const bool want_floor = floor_feed.due(it.boot_ns);
        const bool want_home = home && home->due(it.boot_ns, floor_ring.size() >= 2);
        if ((want_floor || want_home) && it.size <= kMaxKeyJpeg) {
          if (FloorJpegSlot* fs = floor_ring.claim()) {
            fs->t_ns = it.boot_ns;
            fs->flags = static_cast<std::uint8_t>((want_floor ? kFrameForFloor : 0) | (want_home ? kFrameForHome : 0));
            fs->size = static_cast<std::uint32_t>(it.size);
            std::memcpy(fs->data, it.data, it.size);
            floor_ring.publish();
          }
        }
        const auto p = odom.find(it.boot_ns);
        if (p != odom.end()) {
          FrameResult fr;
          fr.t_ns = it.boot_ns;
          fr.index = index++;
          fr.odom = p->second;
          tap.on_result(fr);
        }
        const std::int64_t t0 = boot_ns();
        pump(it.boot_ns);
        worst_pump_ns = std::max(worst_pump_ns, boot_ns() - t0);
      } else if (it.kind == kEvState) {
        BusState s;
        if (decode_state(it.data, it.size, &s)) tap.on_state(it.boot_ns, s);
      }
      // the filter's side (rs-core takes it before the next frame): the fixes that were posted for it
      PoseFix pf;
      while (fix_slot.take(&pf)) {
        ++fixes_seen;
        digest_fix.add(it.boot_ns);
        digest_fix.add(pf.n);
        for (int k = 0; k < pf.n; ++k) digest_fix.bytes(&pf.rows[k], sizeof pf.rows[k]);
        digest_fix.bytes(pf.cov_then, sizeof pf.cov_then);
        digest_fix.add(pf.station);
      }
    }
    pump(0);
    const auto end_kv = extras.extras_end();
    if (std::FILE* f = std::fopen((run_dir + "/run.txt").c_str(), "w")) {
      for (const auto& kv : begin_kv) std::fprintf(f, "%s=%s\n", kv.first.c_str(), kv.second.c_str());
      for (const auto& kv : end_kv) std::fprintf(f, "%s=%s\n", kv.first.c_str(), kv.second.c_str());
      std::fclose(f);
    }
    std::printf("run %zu: %llu stations", r + 1, static_cast<unsigned long long>(keeper.stats().stations - st0));
    for (const auto& kv : end_kv)
      if (kv.first.rfind("corr_", 0) == 0 || kv.first.rfind("home_fixes", 0) == 0 || kv.first == "home_fix_applied") std::printf("  %s=%s", kv.first.c_str(), kv.second.c_str());
    std::printf("\n");
  }
  mw.finish(boot_ns(), false);

  // ---- the digest of what the service publishes ----
  Fnv st_digest;
  for (const StationRow& s : keeper.station_rows()) {
    st_digest.add(s.id);
    st_digest.add(s.x);
    st_digest.add(s.y);
    st_digest.add(s.heading);
  }
  Fnv grid;
  mw.mapper().grid().for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
    grid.add(tx);
    grid.add(ty);
    grid.bytes(cells, rover::TileGrid::kTileCells);
  });
  const KeeperStats& ks = keeper.stats();
  const double mean_ms = ks.stations != 0 ? static_cast<double>(ks.station_ns_sum) / 1e6 / static_cast<double>(ks.stations) : 0;
  std::printf("mode %s, home %s: %llu frames, %llu stations (keyframes %llu); station work mean %.1f ms, worst %.1f ms; the worst pump (all of rs-map's work for one frame) %.1f ms\n",
              mode.c_str(), home_mode.c_str(), static_cast<unsigned long long>(frames), static_cast<unsigned long long>(ks.stations), static_cast<unsigned long long>(ks.keyframes), mean_ms,
              static_cast<double>(ks.station_ns_max) / 1e6, static_cast<double>(worst_pump_ns) / 1e6);
  std::printf("map events dropped %llu, keeper frame ring dropped %llu (high water %llu of 64), floor ring dropped %llu; frame shifts applied by the worker %llu, anchors handed to the graph %llu, fixes posted to the filter %llu\n",
              static_cast<unsigned long long>(mw.events().dropped()), static_cast<unsigned long long>(keep_frames.dropped()), static_cast<unsigned long long>(keep_frames.high_water()),
              static_cast<unsigned long long>(floor_ring.dropped()), static_cast<unsigned long long>(mw.shifts()), static_cast<unsigned long long>(mw.anchors()),
              static_cast<unsigned long long>(fix_slot.counts().posted));
  std::printf("digest published frame %016llx (%llu changes), stations %016llx, fixes to the filter %016llx, grid %016llx\n", static_cast<unsigned long long>(digest_frame.h),
              static_cast<unsigned long long>(frame_changes), static_cast<unsigned long long>(st_digest.h), static_cast<unsigned long long>(digest_fix.h),
              static_cast<unsigned long long>(grid.h));
  return 0;
}
