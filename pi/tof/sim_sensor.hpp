// pi/tof/sim_sensor.hpp: a simulated VL53L8CX for the host tests (pi/tof/test_vl53l8cx.cpp), in the style of
// pi/imu/sim_hub.hpp. It is a Transport, so the reader, the platform layer and ST's Ultra Lite Driver run
// on it unchanged. Time is VIRTUAL: sleep_ms and every transaction advance a clock, so a start that
// takes five seconds of bus time on the rover takes microseconds here, and the frame rate is exact.
//
// WHAT IT IS. A model made from ST's driver source (pi/tof/vendor/vl53l8cx_api.c): it answers the
// register reads the driver polls for and the data-ready word, keeps the driver's DCI parameter blocks
// (resolution, frequency, ranging mode, output list...), checks that the whole firmware arrived, and
// serves frames in the layout the driver parses. WHAT IT IS NOT. It is not the sensor: nothing here
// has been compared with a real VL53L8CX, and a sequence the driver does not use is not modelled. It
// proves the reader, the platform layer and the driver agree with each other, and that the reader
// survives the faults below; the first bench run is the test of the model.
//
// Faults: fail_next(n) (the next n transactions return EIO), fail_frame_reads(n), unplug(), power_cycle()
// (the sensor forgets its firmware and stops ranging), corrupt_frames(n) (footer id wrong), skip_frames(n)
// (the sensor ran on while the host was not looking), mangle_frames(n) (a block header with a size the
// driver must never be given), stall() (the data-ready word never changes), wrong_device().
#ifndef ROVER_TOF_SIM_SENSOR_HPP
#define ROVER_TOF_SIM_SENSOR_HPP

#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <vector>

#include "vl53l8cx_port.hpp"

namespace rover {
namespace tof {

// One zone as the sensor reports it, in the SENSOR's zone order (zone 0 first: the top right of the scene).
struct SimZone {
  std::uint8_t targets = 1;       // number of targets detected
  std::uint8_t status = 5;
  int distance_mm = 1000;
  int sigma_mm = 8;
};

class SimSensor final : public Transport {
 public:
  using Scene = std::function<void(std::uint64_t frame, int side, SimZone* zones)>;

  SimSensor() {
    scene_ = [](std::uint64_t, int side, SimZone* z) {
      for (int i = 0; i < side * side; ++i) z[i] = SimZone{};
      z[0].targets = 0;
      z[0].status = 255;
      z[0].distance_mm = 0;
    };
    regs_.fill(0);
  }

  // ---- Transport
  std::size_t max_transfer() const override { return max_transfer_; }
  void sleep_ms(std::uint32_t ms) override { t_ns_ += static_cast<std::int64_t>(ms) * 1000000; }
  std::int64_t now_ns() override { return t_ns_; }

  int write(std::uint16_t reg, const std::uint8_t* p, std::size_t n) override {
    ++log_writes_;
    longest_ = n > longest_ ? n : longest_;
    if (int e = begin_txn(wire_bits_write(n), false); e != 0) return e;
    on_write(reg, p, n);
    return 0;
  }

  int read(std::uint16_t reg, std::uint8_t* p, std::size_t n) override {
    ++log_reads_;
    longest_ = n > longest_ ? n : longest_;
    // A frame read fails in its middle (the second chunk), as a bus error would break a long transfer.
    const bool mid_frame = ranging_ && reg > 0 && reg < data_read_size_ && n > 4 && frame_reads_to_fail_ > 0;
    if (int e = begin_txn(wire_bits_read(n), mid_frame); e != 0) return e;
    on_read(reg, p, n);
    return 0;
  }

  // ---- the scene and the clock
  void set_scene(Scene s) { scene_ = std::move(s); }
  // The stream count of frame f (1 the first). The default is the driver's description; the real sensor does otherwise
  // (vl53l8cx.hpp, FRAMES LOST).
  void set_count_rule(std::uint8_t (*rule)(std::uint64_t f)) { count_ = rule; }
  void set_max_transfer(std::size_t n) { max_transfer_ = n; }
  void advance_to(std::int64_t t) {
    if (t > t_ns_) t_ns_ = t;
  }

  // ---- faults
  void fail_next(int n) { fail_next_ = n; }
  void fail_frame_reads(int n) { frame_reads_to_fail_ = n; }
  void unplug(bool gone) { unplugged_ = gone; }
  void power_cycle() { forget(); }
  void corrupt_frames(int n) { corrupt_frames_ = n; }
  void mangle_frames(int n) { mangle_frames_ = n; }
  void skip_frames(std::uint64_t n) { frame_offset_ += n; }
  void stall(bool on) { stalled_ = on; }
  void wrong_device(bool on) { wrong_device_ = on; }

  // ---- what happened
  bool ranging() const { return ranging_; }
  std::uint64_t reboots() const { return reboots_; }
  std::uint64_t firmware_bytes_received() const { return fw_total_; }
  bool firmware_complete() const { return fw_ok_; }
  std::uint64_t transactions_total() const { return log_reads_ + log_writes_; }
  std::uint32_t data_read_size() const { return data_read_size_; }
  int resolution() const { return resolution_; }
  int frequency_hz() const { return frequency_; }
  bool continuous() const { return continuous_; }
  int target_order() const { return target_order_; }
  std::uint64_t stopped_sessions() const { return stops_; }
  std::size_t longest_transaction() const { return longest_; }

 private:
  static constexpr std::uint16_t kUiStatus = 0x2C00;
  static constexpr std::uint16_t kUiStart = 0x2C04;
  static constexpr std::uint16_t kUiEnd = 0x3000;   // one past the last command byte
  static constexpr std::uint32_t kChecksum = 0x0C0B6C9E;

  int begin_txn(std::uint64_t bits, bool failing_frame) {
    t_ns_ += static_cast<std::int64_t>(bits) * bit_ns_;
    if (unplugged_) {
      ++counters_.failed;
      return ENXIO;
    }
    if (fail_next_ > 0) {
      --fail_next_;
      ++counters_.failed;
      return EIO;
    }
    if (failing_frame) {
      --frame_reads_to_fail_;
      ++counters_.failed;
      return EIO;
    }
    ++counters_.transactions;
    counters_.wire_bits += bits;
    return 0;
  }

  static std::uint32_t swap32(std::uint32_t v) { return __builtin_bswap32(v); }
  static void swap_words(std::vector<std::uint8_t>* v) {
    for (std::size_t i = 0; i + 4 <= v->size(); i += 4) {
      std::uint32_t w;
      std::memcpy(&w, v->data() + i, 4);
      w = swap32(w);
      std::memcpy(v->data() + i, &w, 4);
    }
  }

  void forget() {
    ranging_ = false;
    booted_ = false;
    fw_ok_ = false;
    fw_page_bytes_.fill(0);
    go2_ = 0x01;
    data_read_size_ = 0;
    regs_.fill(0);
    dci_.clear();
    ui_resp_.clear();
    ++reboots_;
  }

  // The driver's DCI parameter blocks, by index, as the driver sees them (after its byte swap).
  std::vector<std::uint8_t>& dci(std::uint32_t index, std::size_t size) {
    auto it = dci_.find(index);
    if (it == dci_.end()) {
      it = dci_.emplace(index, std::vector<std::uint8_t>(size, 0)).first;
      if (index == 0x5450) {   // the zone configuration: 4x4 after the driver's default configuration
        (*&it->second)[0] = 4;
        (*&it->second)[1] = 4;
      }
    }
    if (it->second.size() < size) it->second.resize(size, 0);
    return it->second;
  }

  void on_write(std::uint16_t reg, const std::uint8_t* p, std::size_t n) {
    if (reg == 0x7FFF && n == 1) {
      page_ = p[0];
      return;
    }
    // The firmware: pages 9, 10 and 11, from register 0.
    if (page_ >= 9 && page_ <= 11 && n >= 16) {
      fw_page_bytes_[page_ - 9] += n;
      fw_total_ += n;
      fw_ok_ = fw_page_bytes_[0] == 0x8000 && fw_page_bytes_[1] == 0x8000 && fw_page_bytes_[2] == 0x5000;
      return;
    }
    // The command area: a DCI write, a DCI read request, the start command, or a block of data (offset,
    // crosstalk, default configuration, the NVM request) that only needs the status to say "done".
    if (static_cast<std::uint32_t>(reg) + n == kUiEnd && reg >= kUiStatus) {
      on_command(reg, p, n);
      return;
    }
    if (n == 1) {
      const std::uint8_t v = p[0];
      if (reg == 0x0A && v == 0x01) {   // the end of the driver's software reboot sequence
        const std::uint64_t fw = fw_total_;
        forget();
        fw_total_ = fw;   // the count of bytes ever received stays for the tests
        return;
      }
      if (reg == 0x06 && v == 0x01) regs_[0x21] = 0x04;   // "enable FW access": the answer the driver waits for
      if (reg == 0x0B && v == 0x01) {                     // "reset MCU and boot"
        booted_ = fw_ok_;
        go2_ = fw_ok_ ? 0x80 : 0x01;
        regs_[0x07] = 0x85;
      }
      if (reg == 0x15 && v == 0x16) {                     // "provoke MCU stop"
        if (ranging_) ++stops_;
        ranging_ = false;
      }
      regs_[reg] = v;
      return;
    }
    if (static_cast<std::size_t>(reg) + n <= regs_.size()) std::memcpy(&regs_[reg], p, n);
  }

  void on_command(std::uint16_t reg, const std::uint8_t* p, std::size_t n) {
    if (n == 4 && reg == 0x2FFC) {   // the start-ranging command
      if (data_read_size_ != 0 && booted_) {
        ranging_ = true;
        t_start_ns_ = t_ns_;
        frame_offset_ = 0;
      }
      return;
    }
    if (n == 12 && reg == 0x2FF4) {   // a DCI read request: index, size
      const std::uint32_t index = (static_cast<std::uint32_t>(p[0]) << 8) | p[1];
      const std::size_t size = (static_cast<std::size_t>(p[2]) << 4) | (p[3] >> 4);
      build_dci_response(index, size);
      return;
    }
    // A DCI write: header (index, size), the data swapped, a footer {0 0 0 0x0F 5 1 size+8}.
    if (n >= 16 && p[n - 5] == 0x0F && p[n - 4] == 0x05 && p[n - 3] == 0x01) {
      const std::uint32_t index = (static_cast<std::uint32_t>(p[0]) << 8) | p[1];
      const std::size_t size = (static_cast<std::size_t>(p[2]) << 4) | (p[3] >> 4);
      if (size + 12 == n) {
        std::vector<std::uint8_t> v(p + 4, p + 4 + size);
        swap_words(&v);
        dci_[index] = v;
        on_dci_written(index, v);
        return;
      }
    }
    if (n == 40 && reg == 0x2FD8) {   // the NVM request: 492 bytes of calibration answer it
      ui_resp_.assign(492, 0);
      return;
    }
  }

  void on_dci_written(std::uint32_t index, const std::vector<std::uint8_t>& v) {
    if (index == 0xD968 && v.size() >= 4) {   // output config: the frame size the driver expects
      std::memcpy(&data_read_size_, v.data(), 4);
    }
    if (index == 0x5450 && v.size() >= 2) resolution_ = v[0] * v[1];
    if (index == 0x5458 && v.size() >= 2) frequency_ = v[1];
    if (index == 0xAD30 && v.size() >= 2) continuous_ = v[1] == 0x1;
    if (index == 0xAE64 && !v.empty()) target_order_ = v[0];
  }

  void build_dci_response(std::uint32_t index, std::size_t size) {
    std::vector<std::uint8_t> v = dci(index, size);
    v.resize(size, 0);
    if (index == 0x5440 && size >= 10) {   // the driver compares the frame size it computed with this one
      const std::uint16_t s = static_cast<std::uint16_t>(data_read_size_);
      std::memcpy(&v[8], &s, 2);
    }
    swap_words(&v);
    ui_resp_.assign(4, 0);
    ui_resp_.insert(ui_resp_.end(), v.begin(), v.end());
    ui_resp_.insert(ui_resp_.end(), 8, 0);
  }

  std::uint64_t latest_frame() const {
    if (!ranging_ || frequency_ <= 0 || stalled_) return 0;
    const std::int64_t period = 1000000000 / frequency_;
    return static_cast<std::uint64_t>((t_ns_ - t_start_ns_) / period) + frame_offset_;
  }

  void on_read(std::uint16_t reg, std::uint8_t* p, std::size_t n) {
    // The device id, for vl53l8cx_is_alive: page 0, registers 0 and 1 (page 2 holds the ranging data).
    if (n == 1 && page_ == 0 && (reg == 0 || reg == 1)) {
      p[0] = wrong_device_ ? 0x00 : (reg == 0 ? 0xF0 : 0x0C);
      return;
    }
    if (ranging_ && reg == 0 && n == 4) {   // the data-ready word
      const std::uint64_t f = latest_frame();
      if (f == 0) {
        std::memset(p, 0, 4);
        p[0] = 0xFF;   // no frame yet
        return;
      }
      p[0] = count_(f);
      p[1] = 0x05;
      p[2] = 0x05;
      p[3] = 0x10;
      return;
    }
    if (ranging_ && reg < data_read_size_ && (reg != 0 || n > 4)) {   // a frame, in chunks from register 0
      if (reg == 0) freeze_frame();
      for (std::size_t i = 0; i < n; ++i) {
        const std::size_t at = static_cast<std::size_t>(reg) + i;
        p[i] = at < frame_.size() ? frame_[at] : 0;
      }
      return;
    }
    if (reg == 0x06 && n == 1) {
      p[0] = go2_;
      return;
    }
    if (reg == kUiStatus && n == 4) {   // done for every command the driver waits on (byte 0 = 2, byte 1 = 3)
      const std::uint8_t s[4] = {0x02, 0x03, 0x00, 0x00};
      std::memcpy(p, s, 4);
      return;
    }
    if (reg == 0x2FFC && n == 4) {
      const std::uint32_t v = (fw_ok_ && !ranging_) ? kChecksum : 0;
      const std::uint8_t b[4] = {static_cast<std::uint8_t>(v >> 24), static_cast<std::uint8_t>(v >> 16),
                                 static_cast<std::uint8_t>(v >> 8), static_cast<std::uint8_t>(v)};
      std::memcpy(p, b, 4);
      return;
    }
    if (reg >= kUiStart && reg < 0x2FF4) {   // the response to the last request
      for (std::size_t i = 0; i < n; ++i) {
        const std::size_t at = static_cast<std::size_t>(reg - kUiStart) + i;
        p[i] = at < ui_resp_.size() ? ui_resp_[at] : 0;
      }
      return;
    }
    for (std::size_t i = 0; i < n; ++i) {
      const std::size_t at = static_cast<std::size_t>(reg) + i;
      p[i] = at < regs_.size() ? regs_[at] : 0;
    }
  }

  // The frame the host reads, built when its first chunk is asked for: the latest the sensor made.
  void freeze_frame() {
    const std::uint64_t f = latest_frame();
    const int side = resolution_ == 16 ? 4 : 8;
    const int zones = side * side;
    std::array<SimZone, 64> z{};
    scene_(f, side, z.data());
    const std::size_t size = data_read_size_;
    std::vector<std::uint8_t> nat(size, 0);   // the layout the driver parses AFTER its byte swap
    const auto put32 = [&](std::size_t at, std::uint32_t v) {
      if (at + 4 <= nat.size()) std::memcpy(&nat[at], &v, 4);
    };
    const std::uint16_t id = static_cast<std::uint16_t>(0x1000 + (f & 0x0FFF));
    nat[8] = static_cast<std::uint8_t>(id >> 8);
    nat[9] = static_cast<std::uint8_t>(id & 0xFF);
    std::size_t i = 16;
    const auto block = [&](std::uint32_t bh, std::uint32_t payload) {
      std::uint32_t h = bh;
      if ((h & 0xF) >= 1 && (h & 0xF) < 13) h = (h & ~0xFFF0u) | (static_cast<std::uint32_t>(zones) << 4);
      put32(i, h);
      const std::size_t at = i + 4;
      i = at + payload;
      return at;
    };
    std::size_t at = block(VL53L8CX_METADATA_BH, 12);
    if (at + 12 <= nat.size()) nat[at + 8] = 31;   // silicon temperature, in degrees
    block(VL53L8CX_COMMONDATA_BH, 4);
    at = block(VL53L8CX_NB_TARGET_DETECTED_BH, static_cast<std::uint32_t>(zones));
    for (int k = 0; k < zones; ++k) nat[at + static_cast<std::size_t>(k)] = z[static_cast<std::size_t>(k)].targets;
    at = block(VL53L8CX_RANGE_SIGMA_MM_BH, static_cast<std::uint32_t>(2 * zones));
    for (int k = 0; k < zones; ++k) {
      const std::uint16_t v = static_cast<std::uint16_t>(z[static_cast<std::size_t>(k)].sigma_mm * 128);
      std::memcpy(&nat[at + 2 * static_cast<std::size_t>(k)], &v, 2);
    }
    at = block(VL53L8CX_DISTANCE_BH, static_cast<std::uint32_t>(2 * zones));
    for (int k = 0; k < zones; ++k) {
      const std::int16_t v = static_cast<std::int16_t>(z[static_cast<std::size_t>(k)].distance_mm * 4);
      std::memcpy(&nat[at + 2 * static_cast<std::size_t>(k)], &v, 2);
    }
    at = block(VL53L8CX_TARGET_STATUS_BH, static_cast<std::uint32_t>(zones));
    for (int k = 0; k < zones; ++k) nat[at + static_cast<std::size_t>(k)] = z[static_cast<std::size_t>(k)].status;
    // The footer repeats the header id (the driver compares them), unless this frame is to be corrupt.
    std::uint16_t foot = id;
    if (corrupt_frames_ > 0) {
      --corrupt_frames_;
      foot = static_cast<std::uint16_t>(id ^ 0x5A5A);
    }
    if (size >= 4) {
      nat[size - 4] = static_cast<std::uint8_t>(foot >> 8);
      nat[size - 3] = static_cast<std::uint8_t>(foot & 0xFF);
    }
    if (mangle_frames_ > 0) {   // a block header that claims 12 * 4095 bytes of distances
      --mangle_frames_;
      put32(16 + 16 + 8 + 4 + zones + 4 + 2 * zones, (VL53L8CX_DISTANCE_BH & ~0xFFFFu) | (0xFFFu << 4) | 12u);
    }
    frame_ = nat;
    swap_words(&frame_);
    // The first four bytes are the data-ready word on the wire: the stream count, then 5, 5, 0x10.
    if (frame_.size() >= 4) {
      frame_[0] = count_(f);
      frame_[1] = 0x05;
      frame_[2] = 0x05;
      frame_[3] = 0x10;
    }
  }

  std::int64_t t_ns_ = 1000000000;
  std::int64_t t_start_ns_ = 0;
  static constexpr std::int64_t bit_ns_ = 6700;   // about 150 kbit/s: the IMU's software bus, inferred from the IMU's numbers (docs/2026-12-09-tof-pi-side.md), not measured
  std::size_t max_transfer_ = 128;
  std::size_t longest_ = 0;
  Scene scene_;
  std::uint8_t (*count_)(std::uint64_t f) = [](std::uint64_t f) { return static_cast<std::uint8_t>((f - 1) % 255); };
  std::array<std::uint8_t, 65536> regs_;
  std::map<std::uint32_t, std::vector<std::uint8_t>> dci_;
  std::vector<std::uint8_t> ui_resp_;
  std::vector<std::uint8_t> frame_;
  std::array<std::uint64_t, 3> fw_page_bytes_{};
  std::uint64_t fw_total_ = 0;
  std::uint8_t page_ = 0;
  std::uint8_t go2_ = 0x01;
  bool fw_ok_ = false;
  bool booted_ = false;
  bool ranging_ = false;
  bool stalled_ = false;
  bool unplugged_ = false;
  bool wrong_device_ = false;
  bool continuous_ = false;
  int target_order_ = 2;
  int resolution_ = 16;
  int frequency_ = 1;
  std::uint32_t data_read_size_ = 0;
  std::uint64_t frame_offset_ = 0;
  std::uint64_t reboots_ = 0;
  std::uint64_t stops_ = 0;
  std::uint64_t log_reads_ = 0;
  std::uint64_t log_writes_ = 0;
  int fail_next_ = 0;
  int frame_reads_to_fail_ = 0;
  int corrupt_frames_ = 0;
  int mangle_frames_ = 0;
};

}  // namespace tof
}  // namespace rover

#endif  // ROVER_TOF_SIM_SENSOR_HPP
