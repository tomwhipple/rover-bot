// pi/tof/vl53l8cx_port.hpp: the platform layer ST's Ultra Lite Driver asks its integrator for, over a
// Transport (pi/tof/tof_transport.hpp). The functions themselves are in pi/tof/vl53l8cx_port.cpp (they
// are C symbols the driver's object file calls, so they cannot live in a header).
//
// What ST's driver wants from the platform [doc: vl53l8cx's platform.h]: read and write a byte and a run
// of bytes at a 16-bit register, swap a buffer's 32-bit words between the sensor's byte order and the
// host's, and wait. Everything else is the driver's.
//
// What this layer adds, and why:
//   * CHUNKING. The driver issues a read of a whole frame (452 bytes here) and a write of the whole
//     firmware (three of 0x8000, 0x8000 and 0x5000 bytes) in single calls. Each call is cut into
//     transactions of at most Transport::max_transfer() bytes, the register address counting up
//     between them [doc: the address autoincrements], so a transaction on the shared software bus is a
//     few milliseconds long and the IMU's polls get in between.
//   * A DEADLINE for a whole attempt. The driver loops on a status register with a 2 s timeout and a
//     10 ms wait per turn; a dead sensor would keep it for seconds at each of a dozen places. The
//     first bus error or the deadline ABORTS the attempt: every later call fails at once without
//     touching the bus or sleeping, and the driver returns within a few microseconds.
//   * THE COUNTS the reader reports: bus errors and timeouts as they happened, bytes of firmware sent
//     (the progress), and the time the attempt took.
//   * WaitMs sleeps (ST's example spins on a tick counter, which would burn a core for the hundreds of
//     milliseconds the start-up waits in total).
//
// The driver's configuration structure is the FIRST member of Port, and the driver hands every platform
// function a pointer to the platform member at the start of that structure: so the function gets its
// Port back with a cast, no global and no second sensor problem.
#ifndef ROVER_TOF_VL53L8CX_PORT_HPP
#define ROVER_TOF_VL53L8CX_PORT_HPP

#include <cstddef>
#include <cstdint>

#include "tof_transport.hpp"
#include "uld_config.h"

extern "C" {
#include <vl53l8cx_api.h>   // ST's header: pi/tof/vendor is on the include path (-I; -isystem for clang-tidy)
}

namespace rover {
namespace tof {

// The firmware image ST's driver uploads: three pages of the sensor's memory [doc: vl53l8cx_init]. The
// total is what the progress is a fraction of.
constexpr std::size_t kFirmwareBytes = 0x8000 + 0x8000 + 0x5000;

struct PortCounters {
  std::uint64_t bus_errors = 0;     // transactions the bus refused or broke (not timeouts)
  std::uint64_t timeouts = 0;       // attempts that ran past their deadline, and transactions that timed out
  std::uint64_t firmware_bytes = 0; // sent in the attempt in progress or the last one
  std::uint64_t bad_frames = 0;     // frames (and over-long reads) refused before the driver parsed them
  int last_errno = 0;
};

// True when a frame's block headers are ones the driver can parse without writing past its arrays (the
// review's condition 5); see vl53l8cx_port.cpp. Pure; the tests call it.
bool frame_blocks_ok(const std::uint8_t* frame, std::size_t n);

struct Port {
  VL53L8CX_Configuration dev{};   // MUST be first: the platform functions find the Port from it

  Transport* tr = nullptr;
  std::int64_t deadline_ns = 0;  // 0: none
  bool aborted = false;
  std::uint8_t page = 0;         // the last value written to the page register 0x7FFF
  PortCounters counters;
  // Called after each chunk of the firmware, from inside vl53l8cx_init: (bytes sent, total).
  void (*progress)(void* ctx, std::size_t sent, std::size_t total) = nullptr;
  void* progress_ctx = nullptr;

  // Arms the port for one call or attempt: clears the abort, sets the deadline (a boot-clock time).
  void rearm(std::int64_t deadline) {
    aborted = false;
    deadline_ns = deadline;
  }
  // Begins a start-up attempt: as rearm, and the firmware count starts again.
  void begin(std::int64_t deadline) {
    rearm(deadline);
    counters.firmware_bytes = 0;
    page = 0;
  }
  void end() { deadline_ns = 0; }
};

static_assert(offsetof(Port, dev) == 0, "the platform functions cast the driver's platform to a Port");

}  // namespace tof
}  // namespace rover

#endif  // ROVER_TOF_VL53L8CX_PORT_HPP
