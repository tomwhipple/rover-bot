// pi/slam/sim_imu_bus.hpp: TWIN ONLY. The IMU's bus for `roverslam --sim-imu-hang S` (rover-bot#240 gap 1, proved end to end): a simulated BNO085
// (pi/imu/sim_hub.hpp's SimHub, on the boot clock) that answers like the real hub until the time hang_at() sets (main: S seconds after the first run began, not after the
// process did, whose start takes longer on a loaded machine), and from then on every call on the bus blocks for ever, as a read on an I2C bus whose clock line is held low did on the bench (2026-12-14: minutes, not killable).
//
// It is a Bus for bno08x::Bno08x and for probe_imu (read_packet, write_packet, now_ns, sleep_until on the boot clock). One caller at a time, as with
// LinuxI2c: the start's probe, then the IMU thread. A call that blocks never returns: like a bus object whose call hung, this one must never be
// destroyed while it can be inside such a call (main leaks it, as it leaks a real hung bus).
//
// What it cannot simulate: a thread stuck here sleeps (interruptible), where one stuck in the kernel's i2c driver is in uninterruptible sleep and
// holds the process's exit until the kernel lets go (docs/2026-12-15-sensor-presence.md says why nothing the service owes waits for that).
#ifndef ROVER_SLAM_SIM_IMU_BUS_HPP
#define ROVER_SLAM_SIM_IMU_BUS_HPP

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <thread>

#include "../imu/bno08x.hpp"
#include "../imu/sim_hub.hpp"
#include "boot_clock.hpp"

namespace rover {
namespace slam {

class SimImuBus {
 public:
  SimImuBus() : hub_() {}  // (hub_(): value-initialised, its queues zeroed)
  SimImuBus(const SimImuBus&) = delete;
  SimImuBus& operator=(const SimImuBus&) = delete;

  bno08x::ReadResult read_packet(std::uint8_t* buf, std::size_t cap) {
    enter();
    return hub_.read_packet(buf, cap);
  }
  bool write_packet(const std::uint8_t* pkt, std::size_t len) {
    enter();
    return hub_.write_packet(pkt, len);
  }
  std::int64_t now_ns() {
    sync();
    return hub_.now;
  }
  void sleep_until(std::int64_t t_ns) { sleep_until_boot(t_ns); }

  // The boot-clock time from which every call blocks (any thread; never, until it is set).
  void hang_at(std::int64_t t_ns) { hang_at_ns_.store(t_ns); }
  // Calls that are blocked now (each one for ever).
  int blocked() const { return blocked_.load(); }

 private:
  // The hub's own clock follows the boot clock (it also moves on by each transfer's time, so it is never behind it).
  void sync() {
    const std::int64_t t = boot_ns();
    if (t > hub_.now) hub_.now = t;
  }
  void enter() {
    if (boot_ns() >= hang_at_ns_.load()) {
      blocked_.fetch_add(1);
      for (;;) std::this_thread::sleep_for(std::chrono::hours(1));  // the line is held low: the call never returns
    }
    sync();
  }

  std::atomic<std::int64_t> hang_at_ns_{std::numeric_limits<std::int64_t>::max()};
  bno08x::sim::SimHub hub_;
  std::atomic<int> blocked_{0};
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_SIM_IMU_BUS_HPP
