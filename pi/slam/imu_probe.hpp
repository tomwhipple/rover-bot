// pi/slam/imu_probe.hpp: does the IMU ANSWER, asked once before roverslam starts (rover-bot#240, docs/2026-12-15-sensor-presence.md).
//
// "Present" is a report that arrived, not a device node that opened. The probe brings the sensor up with the same driver the IMU thread uses
// (bno08x.hpp: reset, product id, the reports switched on) and listens for a valid report for `listen_ns`. It runs on a HELPER THREAD with a
// hard deadline (sensor_presence.hpp BoundedCall), so that a bus transaction that does not come back cannot hold the start: then the answer is
// kHung ("absent: bus not answering"), the helper is left behind, and the caller must never use that bus object again nor destroy it (main leaks it).
// A bus whose clock is held low does come back, 0.8 s a transaction (bno08x.hpp kBusHeldNs), busy-waiting in the kernel all the while: a sensor that
// gave nothing and on whose bus one step of the driver took kHeldStepNs is kHung too, or the retries would burn a core for the whole service.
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

constexpr std::int64_t kHeldStepNs = 500000000;  // a step of the driver on a working bus takes a few milliseconds, on a held one 0.8 s or more

// `Bus`: what bno08x::Bno08x takes, plus sleep_until(boot_ns) (slam_app.hpp's ImuBus). The bus object must outlive the helper thread, which may be
// left behind: pass a bus that is leaked when the result is kHung.
template <class Bus>
ProbeResult probe_imu(Bus* bus, const bno08x::Config& cfg, std::int64_t listen_ns, std::int64_t hard_ns) {
  ProbeResult result = ProbeResult::kHung;
  const bool finished = BoundedCall<ProbeResult>::run(
      [bus, cfg, listen_ns]() -> ProbeResult {
        bno08x::Bno08x<Bus> drv(*bus, cfg);
        bool got = false, held = false;
        const auto on_event = [&got](const bno08x::Event& e, std::int64_t) {
          if (e.kind == bno08x::EventKind::kSample) got = true;
        };
        const std::int64_t end = boot_ns() + listen_ns;
        while (!got && boot_ns() < end) {
          const std::int64_t t0 = boot_ns();
          const std::int64_t next = drv.step(on_event);
          const std::int64_t now = boot_ns();
          held = held || now - t0 >= kHeldStepNs;
          bus->sleep_until(next < now + 20000000 ? next : now + 20000000);
        }
        if (held && !got) return ProbeResult::kHung;
        drv.shutdown();
        return got ? ProbeResult::kAnswered : ProbeResult::kSilent;
      },
      hard_ns, &result);
  return finished ? result : ProbeResult::kHung;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_IMU_PROBE_HPP
