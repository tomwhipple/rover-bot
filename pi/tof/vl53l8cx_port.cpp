// pi/tof/vl53l8cx_port.cpp: ST's platform functions for the VL53L8CX Ultra Lite Driver, over a Transport.
// See pi/tof/vl53l8cx_port.hpp for what each does and why. The rules it follows are the review's
// (~/code/claude-runs/reviews/rover-bot-143-vl53l8cx-uld.review.md, conditions 5 and 6): a function
// returns exactly 0 or 255; it never writes into the buffer a write was given; transfers are cut below
// the kernel's limit; a frame read is walked before the driver parses it, and a frame whose headers are
// not what this build can hold is zeroed and refused.
#include "vl53l8cx_port.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>

namespace {

using rover::tof::Port;

constexpr std::uint8_t kFail = 255;   // VL53L8CX_STATUS_ERROR
constexpr std::uint16_t kPageRegister = 0x7FFF;
// The firmware goes to registers 0.. of pages 9, 10 and 11 [doc: vl53l8cx_init]
constexpr std::uint8_t kFirstFirmwarePage = 0x09;
constexpr std::uint8_t kLastFirmwarePage = 0x0B;

Port* port_of(VL53L8CX_Platform* p) { return reinterpret_cast<Port*>(p); }

// The attempt is over for good: nothing more is sent, nothing sleeps.
bool alive(Port* p) {
  if (p->aborted) return false;
  if (p->deadline_ns != 0 && p->tr->now_ns() >= p->deadline_ns) {
    p->aborted = true;
    ++p->counters.timeouts;
    p->counters.last_errno = ETIMEDOUT;
    return false;
  }
  return true;
}

void failed(Port* p, int err) {
  p->aborted = true;
  p->counters.last_errno = err;
  if (err == ETIMEDOUT) {
    ++p->counters.timeouts;
  } else {
    ++p->counters.bus_errors;
  }
}

bool is_firmware_write(const Port* p, std::uint16_t reg, std::size_t n) {
  return p->page >= kFirstFirmwarePage && p->page <= kLastFirmwarePage && reg < 0x8000 && n >= 16;
}

std::uint8_t write_run(Port* p, std::uint16_t reg, const std::uint8_t* data, std::size_t n) {
  const std::size_t chunk = std::max<std::size_t>(1, p->tr->max_transfer());
  const bool firmware = is_firmware_write(p, reg, n);
  if (n == 0) return 0;
  std::size_t done = 0;
  do {
    if (!alive(p)) return kFail;
    const std::size_t len = std::min(chunk, n - done);
    const int e = p->tr->write(static_cast<std::uint16_t>(reg + done), data + done, len);
    if (e != 0) {
      failed(p, e);
      return kFail;
    }
    done += len;
    if (firmware) {
      p->counters.firmware_bytes += len;
      if (p->progress != nullptr) p->progress(p->progress_ctx, p->counters.firmware_bytes, rover::tof::kFirmwareBytes);
    }
  } while (done < n);
  return 0;
}

std::uint8_t read_run(Port* p, std::uint16_t reg, std::uint8_t* data, std::size_t n) {
  const std::size_t chunk = std::max<std::size_t>(1, p->tr->max_transfer());
  if (n == 0) return 0;
  std::size_t done = 0;
  do {
    if (!alive(p)) return kFail;
    const std::size_t len = std::min(chunk, n - done);
    const int e = p->tr->read(static_cast<std::uint16_t>(reg + done), data + done, len);
    if (e != 0) {
      failed(p, e);
      return kFail;
    }
    done += len;
  } while (done < n);
  return 0;
}

}  // namespace

namespace rover {
namespace tof {

// Walks a frame as the driver will (vl53l8cx_get_ranging_data): from byte 16, a 32-bit big-endian header
// (type in bits 0..3, size in 4..15, idx in 16..31) and a payload of type*size bytes (type 2 to 12) or size
// bytes, then the next header. The driver copies a payload only for the indices below, into arrays of the
// capacities below; an index it does not know it skips. The frame's last words (the footer) are walked as
// headers too, with whatever size they happen to give: a payload that runs past the end is harmless for an
// index nobody copies, and this refuses it only for the five that are. Returns false for a frame the driver
// must not parse.
bool frame_blocks_ok(const std::uint8_t* b, std::size_t n) {
  if (n < 20) return false;
  std::size_t i = 16;
  while (i + 4 <= n) {
    const std::uint32_t h = (static_cast<std::uint32_t>(b[i]) << 24) | (static_cast<std::uint32_t>(b[i + 1]) << 16) |
                            (static_cast<std::uint32_t>(b[i + 2]) << 8) | b[i + 3];
    const std::uint32_t type = h & 0xF;
    const std::uint32_t size = (h >> 4) & 0xFFF;
    const std::uint32_t idx = h >> 16;
    const std::uint32_t msize = (type > 1 && type < 13) ? type * size : size;
    std::uint32_t capacity = 0xFFFFFFFFu;   // an index the driver does not copy: no limit
    switch (idx) {
      case VL53L8CX_METADATA_IDX: capacity = 12; break;
      case VL53L8CX_NB_TARGET_DETECTED_IDX:
      case VL53L8CX_TARGET_STATUS_IDX: capacity = 64; break;
      case VL53L8CX_RANGE_SIGMA_MM_IDX:
      case VL53L8CX_DISTANCE_IDX: capacity = 128; break;
      default: break;
    }
    if (capacity != 0xFFFFFFFFu) {
      if (msize > capacity || i + 4 + msize > n) return false;
      // the driver reads the silicon temperature at payload byte 8
      if (idx == VL53L8CX_METADATA_IDX && msize < 9) return false;
    }
    i += 4 + static_cast<std::size_t>(msize);
  }
  return true;
}

}  // namespace tof
}  // namespace rover

extern "C" {

uint8_t VL53L8CX_RdByte(VL53L8CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_value) {
  return read_run(port_of(p_platform), RegisterAdress, p_value, 1);
}

uint8_t VL53L8CX_WrByte(VL53L8CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t value) {
  Port* p = port_of(p_platform);
  const std::uint8_t rc = write_run(p, RegisterAdress, &value, 1);
  if (rc == 0 && RegisterAdress == kPageRegister) p->page = value;
  return rc;
}

uint8_t VL53L8CX_RdMulti(VL53L8CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_values, uint32_t size) {
  Port* p = port_of(p_platform);
  // Nothing longer than the driver's own buffer is read into it (the review's condition 5).
  if (size > VL53L8CX_TEMPORARY_BUFFER_SIZE) {
    ++p->counters.bad_frames;
    return kFail;
  }
  const std::uint8_t rc = read_run(p, RegisterAdress, p_values, size);
  // A read of register 0 of more than the 4-byte data-ready word is a frame (only get_ranging_data does it).
  if (rc == 0 && RegisterAdress == 0 && size > 4 && !rover::tof::frame_blocks_ok(p_values, size)) {
    std::memset(p_values, 0, size);
    ++p->counters.bad_frames;
    return kFail;
  }
  return rc;
}

uint8_t VL53L8CX_WrMulti(VL53L8CX_Platform* p_platform, uint16_t RegisterAdress, uint8_t* p_values, uint32_t size) {
  return write_run(port_of(p_platform), RegisterAdress, p_values, size);
}

// The buffer's 32-bit words between the sensor's big-endian order and the host's: one byte-reverse per
// word. The loop is the form the compiler turns into REV32 on the vector registers (four words an
// instruction at -O2 on AArch64).
void VL53L8CX_SwapBuffer(uint8_t* buffer, uint16_t size) {
  for (std::size_t i = 0; i + 4 <= size; i += 4) {
    std::uint32_t w;
    std::memcpy(&w, buffer + i, 4);
    w = __builtin_bswap32(w);
    std::memcpy(buffer + i, &w, 4);
  }
}

uint8_t VL53L8CX_WaitMs(VL53L8CX_Platform* p_platform, uint32_t TimeMs) {
  Port* p = port_of(p_platform);
  if (!alive(p)) return kFail;
  p->tr->sleep_ms(TimeMs);
  return 0;
}

}  // extern "C"
