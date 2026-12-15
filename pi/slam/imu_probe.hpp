// pi/slam/imu_probe.hpp: does the IMU ANSWER, asked once before roverslam starts (rover-bot#240, docs/2026-12-15-sensor-presence.md).
//
// "Present" is a report that arrived, not a device node that opened. The probe brings the sensor up with the same driver the IMU thread uses
// (bno08x.hpp: reset, product id, the reports switched on) and listens for a valid report for `listen_ns`. It runs on a HELPER THREAD with a
// hard deadline (sensor_presence.hpp BoundedCall), because the bring-up's first bus transaction can block in the kernel for ever on a bus whose
// line is held low: then the answer is kHung ("absent: bus not answering"), the helper is left behind, and the caller must never use that bus
// object again nor destroy it (main leaks it).
//
// The probe leaves the sensor's reports switched off (the driver's shutdown); the IMU thread's own start-up brings them back.
#ifndef ROVER_SLAM_IMU_PROBE_HPP
#define ROVER_SLAM_IMU_PROBE_HPP

#include <cstdint>

#include "../imu/bno08x.hpp"
#include "boot_clock.hpp"
#include "sensor_presence.hpp"

namespace rover {
namespace slam {

enum class ProbeResult { kAnswered, kSilent, kHung };

// `Bus`: what bno08x::Bno08x takes, plus sleep_until(boot_ns) (slam_app.hpp's ImuBus). The bus object must outlive the helper thread, which may be
// left behind: pass a bus that is leaked when the result is kHung.
template <class Bus>
ProbeResult probe_imu(Bus* bus, const bno08x::Config& cfg, std::int64_t listen_ns, std::int64_t hard_ns) {
  bool answered = false;
  const bool finished = BoundedCall<bool>::run(
      [bus, cfg, listen_ns]() -> bool {
        bno08x::Bno08x<Bus> drv(*bus, cfg);
        bool got = false;
        const auto on_event = [&got](const bno08x::Event& e, std::int64_t) {
          if (e.kind == bno08x::EventKind::kSample) got = true;
        };
        const std::int64_t end = boot_ns() + listen_ns;
        while (!got && boot_ns() < end) {
          const std::int64_t next = drv.step(on_event);
          const std::int64_t now = boot_ns();
          bus->sleep_until(next < now + 20000000 ? next : now + 20000000);
        }
        drv.shutdown();
        return got;
      },
      hard_ns, &answered);
  if (!finished) return ProbeResult::kHung;
  return answered ? ProbeResult::kAnswered : ProbeResult::kSilent;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_IMU_PROBE_HPP
