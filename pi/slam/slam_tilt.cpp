// slam-tilt: runs the mapper's Core (the IMU and bus-Intent paths only: no frames) over recordings and says every time the tilt watch (tilt_watch.hpp)
// tripped and cleared, in the recording's own seconds from its first item.
//
//   slam-tilt DIR [DIR ...]         one line per trip, per clear, and a summary line per recording
//
// Plain C++ (no OpenCV): the IMU samples and the Intents are what the watch reads, and they go in by the Core's own on_imu / on_bus, the calls the live app
// and slam-replay make. See docs/2026-12-11-tilt-stop.md.
#include <cstdio>
#include <string>

#include "../vision/recording.hpp"
#include "slam_lib.hpp"

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fputs("usage: slam-tilt DIR [DIR ...]\n", stderr);
    return 2;
  }
  // slam-tilt --pack DIR...: instead of the trips, the pack voltage of each State (boot seconds, volts), for the push stop's level against the battery.
  const bool pack_mode = std::string(argv[1]) == "--pack";
  int bad = 0;
  for (int a = pack_mode ? 2 : 1; a < argc; ++a) {
    rover::RecordingReader rd;
    std::string err;
    if (!rd.open(argv[a], err)) {
      std::fprintf(stderr, "slam-tilt: %s: %s\n", argv[a], err.c_str());
      ++bad;
      continue;
    }
    rover::slam::Core core;
    rover::Item it;
    std::int64_t t0 = 0, last = 0;
    bool first = true, was = false;
    std::uint64_t seen = 0;
    double max_dev = 0;
    while (rd.next(it)) {
      if (first) {
        t0 = it.boot_ns;
        first = false;
      }
      last = it.boot_ns;
      if (it.is_frame) continue;
      if (pack_mode) {
        rover::slam::BusState st;
        if (it.kind == rover::slam::kEvState && rover::slam::decode_state(it.data, it.size, &st) && st.pack_v > 5)
          std::printf("%s %.3f %.3f\n", argv[a], static_cast<double>(it.boot_ns) / 1e9, static_cast<double>(st.pack_v));
        continue;
      }
      if (it.kind == rover::slam::kEvImu) {
        rover::slam::ImuMsg m;
        if (!rover::slam::decode_imu(it.boot_ns, it.data, it.size, &m) || m.kind != 0) continue;
        rover::slam::ImuIn s;
        s.t_ns = m.t_ns;
        s.report_id = m.report_id;
        s.accuracy = m.accuracy;
        s.sequence = m.sequence;
        s.count = m.count;
        for (int k = 0; k < 4; ++k) s.v[k] = m.v[k];
        core.on_imu(s);
      } else if (it.kind == rover::slam::kEvIntent) {
        rover::slam::BusIn b;
        b.t_ns = it.boot_ns;
        b.kind = it.kind;
        b.bytes = it.data;
        b.len = it.size;
        core.on_bus(b);
      } else {
        continue;
      }
      const rover::slam::TiltWatch& w = core.tilt();
      if (w.departure_deg() > max_dev) max_dev = w.departure_deg();
      if (w.trips() > seen) {
        seen = w.trips();
        const rover::slam::TiltTrip& t = w.last_trip();
        std::printf("%s trip %llu at %.3f s: %.1f deg (pitch down %+.1f, roll right %+.1f)\n", argv[a], static_cast<unsigned long long>(seen),
                    static_cast<double>(t.t_ns - t0) / 1e9, t.tilt_deg, t.pitch_down_deg, t.roll_right_deg);
      }
      if (was && !w.tilted()) std::printf("%s clear at %.3f s\n", argv[a], static_cast<double>(it.boot_ns - t0) / 1e9);
      was = w.tilted();
    }
    std::printf("%s: %llu trips, run %.1f s, largest departure %.1f deg\n", argv[a], static_cast<unsigned long long>(seen), static_cast<double>(last - t0) / 1e9,
                max_dev);
  }
  return bad == 0 ? 0 : 1;
}
