// Host test of the VL53L8CX reader (pi/tof/vl53l8cx.hpp) with ST's Ultra Lite Driver and the platform
// layer, on the simulated sensor (pi/tof/sim_sensor.hpp; virtual time, so a start that takes seconds on
// the rover takes microseconds here): the start-up with its firmware upload and progress, a frame decoded
// into the shared TofFrame (the zone order, the valid statuses, 4x4), a bus error in the middle of a frame,
// a corrupt frame, a frame whose headers the platform layer refuses, frames the sensor made that the host
// missed, a sensor that goes away (unplugged, power-cycled, silent) and comes back, the wrong device at
// the address, and the transaction sizes and the wire bits a frame costs.
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "sim_sensor.hpp"
#include "tof_report.hpp"
#include "tof_source.hpp"
#include "vl53l8cx.hpp"

namespace {

using namespace rover::tof;

constexpr std::int64_t kMs = 1000000;
constexpr std::int64_t kS = 1000000000;

int failures = 0;

template <class A = int, class B = int>
void check(bool ok, const char* what, A got = 0, B want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, static_cast<long long>(got), static_cast<long long>(want));
    failures++;
  }
}

template <class A, class B>
void check_eq(A got, B want, const char* what) {
  check(static_cast<long long>(got) == static_cast<long long>(want), what, got, want);
}

// Runs the reader on the simulated clock for `seconds`, collecting the frames.
struct Run {
  std::vector<Frame> frames;
  std::vector<std::int64_t> frame_times;
};

Run run_for(Vl53l8cx& rd, SimSensor& sim, double seconds) {
  Run r;
  const std::int64_t end = sim.now_ns() + static_cast<std::int64_t>(seconds * 1e9);
  while (sim.now_ns() < end) {
    const std::int64_t next = rd.step([&](const Frame& f) {
      r.frames.push_back(f);
      r.frame_times.push_back(sim.now_ns());
    });
    sim.advance_to(next);
  }
  return r;
}

struct ProgressLog {
  std::size_t calls = 0;
  std::size_t last = 0;
  std::size_t total = 0;
  bool monotonic = true;
};

void on_progress(void* ctx, std::size_t sent, std::size_t total) {
  auto* p = static_cast<ProgressLog*>(ctx);
  if (sent < p->last) p->monotonic = false;
  p->last = sent;
  p->total = total;
  ++p->calls;
}

// ---------------------------------------------------------------------------------------------

void test_start_and_frames() {
  SimSensor sim;
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  ProgressLog log;
  rd.set_progress(on_progress, &log);
  const Run r = run_for(rd, sim, 15.0);

  check(rd.state() == State::kRunning, "start: the reader is running");
  check_eq(rd.stats().attempts, 1, "start: one attempt");
  check_eq(sim.firmware_bytes_received(), kFirmwareBytes, "start: the whole firmware went to the sensor");
  check(sim.firmware_complete(), "start: the sensor holds all three firmware pages");
  check_eq(log.last, kFirmwareBytes, "start: the progress ended at the total");
  check_eq(log.total, kFirmwareBytes, "start: the progress total");
  check(log.monotonic && log.calls > 100, "start: the progress rose in many steps", log.calls, 100);
  check_eq(sim.resolution(), 64, "start: 8x8");
  check_eq(sim.frequency_hz(), 10, "start: 10 Hz");
  check(sim.continuous(), "start: continuous ranging");
  check_eq(sim.target_order(), 1, "start: closest target first");
  check_eq(sim.data_read_size(), 452, "start: the frame is 452 bytes");
  check(rd.stats().last_start_ns > 3 * kS && rd.stats().last_start_ns < 15 * kS,
        "start: the firmware takes seconds of bus time at 150 kbit/s", rd.stats().last_start_ns / kMs, 5000);
  // 15 s run minus the start: about 10 frames a second afterwards
  const double running_s = 15.0 - static_cast<double>(rd.stats().last_start_ns) / 1e9;
  const double want = running_s > 0 ? running_s * 10 : 0;
  check(static_cast<double>(r.frames.size()) >= want - 3 && static_cast<double>(r.frames.size()) <= want + 3,
        "frames arrive at the ranging frequency", r.frames.size(), static_cast<long long>(want));
  check_eq(rd.stats().frames, r.frames.size(), "frames counted");
  check_eq(rd.stats().frames_lost, 0, "no frame lost");
  check(rd.stats().frames_missed == 0 && rd.stats().count_steps_other == 0 && rd.stats().count_steps_one == rd.stats().frames - 1,
        "no frame missed by the clock, the count +1 each time", rd.stats().count_steps_other, 0);
  check_eq(rd.stats().bus_errors, 0, "no bus error");
  check_eq(rd.stats().restarts, 0, "no restart");
  check_eq(rd.stats().rejected + rd.stats().corrupted, 0, "no frame refused");
  check_eq(rd.stats().silicon_temp_degc, 31, "the silicon temperature is read");
  // frames are spaced by the period
  bool spaced = r.frames.size() > 5;
  for (std::size_t i = 1; i < r.frame_times.size(); ++i) {
    const std::int64_t gap = r.frame_times[i] - r.frame_times[i - 1];
    if (gap < 90 * kMs || gap > 110 * kMs) spaced = false;
  }
  check(spaced, "frames are 100 ms apart, within the poll");
  // the stamp is the boot clock at the end of the read
  check(r.frames.size() > 50, "start: frames came", r.frames.size(), 50);
  check(!r.frames.empty() && r.frames[0].boot_ns == static_cast<std::uint64_t>(r.frame_times[0]), "boot_ns is the time at the end of the read");
}

void test_frame_decoded() {
  SimSensor sim;
  // Each zone says its own number: distance 100 + zone, sigma 1 + zone % 7, status 5 for even zones,
  // 9 for zones divisible by 3, 6 for zone 5, 255 with no target for zone 1, 13 for zone 7.
  sim.set_scene([](std::uint64_t, int side, SimZone* z) {
    for (int i = 0; i < side * side; ++i) {
      z[i].targets = 1;
      z[i].distance_mm = 100 + i;
      z[i].sigma_mm = 1 + i % 7;
      z[i].status = (i % 2 == 0) ? 5 : (i % 3 == 0 ? 9 : 10);
    }
    z[1].targets = 0;
    z[1].status = 255;
    z[1].distance_mm = 0;
    z[5].status = 6;
    z[7].status = 13;
  });
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  const Run r = run_for(rd, sim, 9.0);
  check(!r.frames.empty(), "decode: a frame came");
  if (r.frames.empty()) return;
  const Frame& f = r.frames.back();
  check_eq(f.side, 8, "decode: side 8");
  // zone z of the sensor is scene row z / 8, column 7 - z % 8 (the lens turns the picture round)
  for (int z = 0; z < 64; ++z) {
    const int row = z / 8, col = 7 - z % 8, i = row * 8 + col;
    const std::uint8_t status = (z % 2 == 0) ? 5 : (z % 3 == 0 ? 9 : 10);
    if (z == 1) {
      check_eq(f.range_mm[static_cast<std::size_t>(i)], 0, "decode: no target gives range 0");
      check_eq(f.status[static_cast<std::size_t>(i)], 255, "decode: no target gives status 255");
      check_eq(f.valid[static_cast<std::size_t>(i)], 0, "decode: no target is not valid");
      continue;
    }
    const std::uint8_t want_status = z == 5 ? 6 : (z == 7 ? 13 : status);
    check_eq(f.range_mm[static_cast<std::size_t>(i)], 100 + z, "decode: the range of the zone lands in its place");
    check_eq(f.sigma_mm[static_cast<std::size_t>(i)], 1 + z % 7, "decode: the sigma follows the range");
    check_eq(f.status[static_cast<std::size_t>(i)], want_status, "decode: the status is the sensor's");
    const int want_valid = (want_status == 5 || want_status == 9) ? 1 : 0;
    check_eq(f.valid[static_cast<std::size_t>(i)], want_valid, "decode: valid is status 5 or 9");
  }
  // zone 0 is the top RIGHT of the scene: row 0, column 7
  check_eq(f.range_mm[7], 100, "decode: zone 0 is the top right");
  check_eq(f.range_mm[0], 107, "decode: zone 7 is the top left");
  check_eq(f.range_mm[56], 163, "decode: zone 63 is the bottom left");
}

void test_flips() {
  Frame a, b;
  VL53L8CX_ResultsData r{};
  for (int z = 0; z < 64; ++z) {
    r.nb_target_detected[z] = 1;
    r.distance_mm[z] = static_cast<std::int16_t>(200 + z);
    r.target_status[z] = 5;
    r.range_sigma_mm[z] = 3;
  }
  decode_results(r, 8, false, false, 1, &a);
  decode_results(r, 8, true, true, 1, &b);
  check_eq(a.range_mm[0], 207, "flips: unflipped, zone 7 at the top left");
  check_eq(b.range_mm[63], 207, "flips: both flipped, zone 7 at the bottom right");
  decode_results(r, 8, true, false, 1, &b);
  check_eq(b.range_mm[56], 207, "flips: rows flipped, zone 7 at the bottom left");
  decode_results(r, 4, false, false, 1, &b);
  check_eq(b.side, 4, "flips: 4x4 frame side");
  check_eq(b.range_mm[3], 200, "flips: 4x4 zone 0 is the top right");
  check_eq(b.range_mm[0], 203, "flips: 4x4 zone 3 is the top left");
  check_eq(b.range_mm[15], 212, "flips: 4x4 zone 12 is the bottom right");
  // a range over 65535 mm and a negative one cannot become garbage
  r.distance_mm[0] = -5;
  decode_results(r, 8, false, false, 1, &b);
  check_eq(b.range_mm[7], 0, "flips: a negative distance is no target");
}

void test_4x4() {
  SimSensor sim;
  sim.set_scene([](std::uint64_t, int side, SimZone* z) {
    for (int i = 0; i < side * side; ++i) {
      z[i] = SimZone{};
      z[i].distance_mm = 300 + 10 * i;
    }
  });
  Config cfg;
  cfg.side = 4;
  cfg.hz = 30;
  Vl53l8cx rd(sim, cfg);
  const Run r = run_for(rd, sim, 9.0);
  check_eq(sim.resolution(), 16, "4x4: the sensor is set to 4x4");
  check_eq(sim.data_read_size(), 164, "4x4: the frame is 164 bytes");
  check_eq(sim.frequency_hz(), 30, "4x4: 30 Hz");
  check(r.frames.size() > 30, "4x4: frames come", r.frames.size(), 30);
  if (r.frames.empty()) return;
  check_eq(r.frames[0].side, 4, "4x4: side");
  check_eq(r.frames[0].range_mm[3], 300, "4x4: zone 0 is the top right");
  check_eq(r.frames[0].range_mm[8], 410, "4x4: zone 11 is row 2, column 0 (410 mm)");
}

void test_bus_error_mid_frame() {
  SimSensor sim;
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 7.0);   // the start, then a few frames
  const std::uint64_t frames0 = rd.stats().frames;
  check(frames0 >= 5, "bus error: frames before", frames0, 5);
  sim.fail_frame_reads(1);
  const Run r = run_for(rd, sim, 3.0);
  check_eq(rd.stats().bus_errors, 1, "bus error: counted once");
  check_eq(rd.stats().restarts, 0, "bus error: one failed read does not restart the sensor");
  check_eq(rd.stats().attempts, 1, "bus error: no second start");
  check(rd.state() == State::kRunning, "bus error: still running");
  check(r.frames.size() >= 25, "bus error: frames go on at the rate", r.frames.size(), 28);
  check_eq(rd.stats().frames_lost, 1, "bus error: the frame that broke is counted lost");
  check_eq(rd.stats().frames_missed, 1, "bus error: and missed by the clock");
  check_eq(rd.stats().last_errno, EIO, "bus error: the errno is kept");
}

void test_bus_errors_in_a_row_restart() {
  SimSensor sim;
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 7.0);
  sim.fail_next(1000);   // every transaction fails
  run_for(rd, sim, 1.0);
  check(rd.stats().restarts >= 1, "dead bus: the reader gives up the session", rd.stats().restarts, 1);
  check(rd.state() == State::kBackoff || rd.state() == State::kStart, "dead bus: backing off");
  sim.fail_next(0);
  const std::uint64_t frames0 = rd.stats().frames;
  run_for(rd, sim, 20.0);
  check(rd.state() == State::kRunning, "dead bus: running again once the bus is back");
  check(rd.stats().frames > frames0 + 50, "dead bus: frames resumed", rd.stats().frames - frames0, 50);
  check(sim.reboots() >= 2, "dead bus: the sensor was started over (its firmware sent again)", sim.reboots(), 2);
}

void test_corrupt_frame() {
  SimSensor sim;
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 7.0);
  sim.corrupt_frames(2);
  const Run r = run_for(rd, sim, 3.0);
  check_eq(rd.stats().corrupted, 2, "corrupt: two frames refused by the header and footer check");
  check_eq(rd.stats().restarts, 0, "corrupt: no restart");
  check_eq(rd.stats().frames_lost, 0, "corrupt: the stream count shows no gap");
  check(r.frames.size() >= 25, "corrupt: the rest arrive", r.frames.size(), 28);
}

// rover-bot#240 gap 9: a sensor that goes on sending frames, every one corrupted, is as useless as a silent one: before, each corrupted
// frame held off the stall clock and the reader never started it over. Now the stall clock runs from the last good frame.
void test_only_corrupt_frames_restart() {
  SimSensor sim;
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 7.0);
  check(rd.state() == State::kRunning, "only corrupt: running first");
  const std::uint64_t timeouts0 = rd.stats().timeouts;
  sim.corrupt_frames(1000000);
  run_for(rd, sim, 1.5);
  check(rd.stats().corrupted >= 8, "only corrupt: the frames came and were dropped", rd.stats().corrupted, 10);
  check_eq(rd.stats().restarts, 1, "only corrupt: started over within the stall time (1 s at 10 Hz)");
  check_eq(rd.stats().bad_frame_restarts, 1, "only corrupt: counted as a restart for bad frames");
  check_eq(rd.stats().timeouts, timeouts0, "only corrupt: not counted as a silence");
  run_for(rd, sim, 20.0);
  check(rd.stats().bad_frame_restarts >= 2, "only corrupt: and again after each start while every frame is bad", rd.stats().bad_frame_restarts, 2);
  sim.corrupt_frames(0);
  const std::uint64_t frames0 = rd.stats().frames;
  run_for(rd, sim, 20.0);
  check(rd.state() == State::kRunning, "only corrupt: running again once the frames are good");
  check(rd.stats().frames > frames0 + 50, "only corrupt: good frames resumed", rd.stats().frames - frames0, 50);
  // One good frame between bad ones holds the sensor: a corrupted frame now and then is no reason to start over.
  const std::uint64_t restarts0 = rd.stats().restarts;
  for (int k = 0; k < 20; ++k) {
    sim.corrupt_frames(1);
    run_for(rd, sim, 0.2);
  }
  check(rd.stats().corrupted > 0 && rd.stats().restarts == restarts0, "every other frame corrupted: no restart", rd.stats().restarts, restarts0);
  // One bad frame, then nothing at all: a silence, not a sensor sending bad frames.
  run_for(rd, sim, 2.0);
  const std::uint64_t bad_restarts0 = rd.stats().bad_frame_restarts, timeouts1 = rd.stats().timeouts, corrupted1 = rd.stats().corrupted;
  sim.corrupt_frames(1);
  for (int k = 0; k < 40 && rd.stats().corrupted == corrupted1; ++k) run_for(rd, sim, 0.01);
  check(rd.stats().corrupted == corrupted1 + 1, "one bad frame then silence: the bad frame came");
  sim.stall(true);
  run_for(rd, sim, 1.5);
  check(rd.stats().restarts > restarts0, "one bad frame then silence: started over", rd.stats().restarts, restarts0 + 1);
  check(rd.stats().bad_frame_restarts == bad_restarts0, "one bad frame then silence: not counted as a bad-frame restart", rd.stats().bad_frame_restarts, bad_restarts0);
  check(rd.stats().timeouts > timeouts1, "one bad frame then silence: counted as a silence (a timeout)", rd.stats().timeouts, timeouts1 + 1);
  sim.stall(false);
}

void test_mangled_frame_refused() {
  SimSensor sim;
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 7.0);
  sim.mangle_frames(1);
  const std::uint64_t before = rd.stats().frames;
  const Run r = run_for(rd, sim, 2.0);
  check_eq(rd.stats().rejected, 1, "mangled: the platform layer refused the frame");
  check_eq(rd.stats().restarts, 0, "mangled: no restart");
  check(r.frames.size() >= 17, "mangled: the next frames arrive", r.frames.size(), 19);
  check_eq(rd.stats().frames - before, r.frames.size(), "mangled: only whole frames are counted");
  check_eq(rd.stats().frames_lost, 1, "mangled: the refused frame is a lost one");
  for (const Frame& f : r.frames) {
    for (std::size_t i = 0; i < 64; ++i) {
      if (f.range_mm[i] > 4000) {
        check(false, "mangled: no garbage range reached a frame");
        return;
      }
    }
  }
}

void test_frame_blocks_ok_unit() {
  // A legal 8x8 frame as the simulated sensor makes it, byte-swapped to the wire.
  SimSensor sim;
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 7.0);
  // The reader has already checked every frame; here the function on hand-made buffers.
  std::vector<std::uint8_t> f(452, 0);
  const auto put = [&](std::size_t at, std::uint32_t v) {
    f[at] = static_cast<std::uint8_t>(v >> 24);
    f[at + 1] = static_cast<std::uint8_t>(v >> 16);
    f[at + 2] = static_cast<std::uint8_t>(v >> 8);
    f[at + 3] = static_cast<std::uint8_t>(v);
  };
  // type 1, size 64, idx nb_target
  put(16, (static_cast<std::uint32_t>(VL53L8CX_NB_TARGET_DETECTED_IDX) << 16) | (64u << 4) | 1u);
  check(frame_blocks_ok(f.data(), f.size()), "blocks: a plain frame is fine");
  put(16, (static_cast<std::uint32_t>(VL53L8CX_NB_TARGET_DETECTED_IDX) << 16) | (65u << 4) | 1u);
  check(!frame_blocks_ok(f.data(), f.size()), "blocks: 65 target counts do not fit the array of 64");
  put(16, (static_cast<std::uint32_t>(VL53L8CX_DISTANCE_IDX) << 16) | (0xFFFu << 4) | 12u);
  check(!frame_blocks_ok(f.data(), f.size()), "blocks: a distance block of 12 * 4095 bytes is refused");
  put(16, (static_cast<std::uint32_t>(VL53L8CX_DISTANCE_IDX) << 16) | (64u << 4) | 2u);
  check(frame_blocks_ok(f.data(), f.size()), "blocks: 64 distances of 2 bytes fit");
  put(16, (static_cast<std::uint32_t>(VL53L8CX_DISTANCE_IDX) << 16) | (230u << 4) | 2u);
  check(!frame_blocks_ok(f.data(), f.size()), "blocks: a block that runs past the end of the frame is refused");
  put(16, (0x1234u << 16) | (0xFFFu << 4) | 12u);
  check(frame_blocks_ok(f.data(), f.size()), "blocks: an index the driver does not copy is skipped, however long it says");
  put(16, (static_cast<std::uint32_t>(VL53L8CX_METADATA_IDX) << 16) | (4u << 4) | 0u);
  check(!frame_blocks_ok(f.data(), f.size()), "blocks: a metadata block too short for the temperature is refused");
  check(!frame_blocks_ok(f.data(), 8), "blocks: a frame too short to hold a header is refused");
}

void test_skipped_frames() {
  SimSensor sim;
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 7.0);
  sim.skip_frames(3);
  run_for(rd, sim, 1.0);
  // The latest frame jumped by three: the frames strictly between the last one read and the next are lost
  // (two or three, by whether the one the host had not yet read was already made).
  check(rd.stats().frames_lost >= 2 && rd.stats().frames_lost <= 3, "skipped: the frames the sensor made and the host never saw", rd.stats().frames_lost, 3);
  check_eq(rd.stats().restarts, 0, "skipped: no restart");
}

std::string printed(void (*f)(std::FILE*, const Stats&, double, int), const Stats& s, double run_s, int hz) {
  std::FILE* t = std::tmpfile();
  if (t == nullptr) return "no temporary file";
  f(t, s, run_s, hz);
  if (std::fseek(t, 0, SEEK_SET) != 0) return "seek failed";
  std::string out;
  int c = 0;
  while ((c = std::fgetc(t)) != EOF) out.push_back(static_cast<char>(c));
  std::fclose(t);
  return out;
}

// The bench's `lost 1919` (rover-bot#143): a clean run of 302 frames whose stream count does not go up by one. The rule here (+7) is
// NOT the real sensor's, which is not known; it shows what any such rule does: frames_lost climbs with every frame though none is lost, the same
// number at 5 and at 10 Hz because it depends on the frames alone, and the clock's count stays 0.
void test_stream_count_is_not_a_loss() {
  std::uint64_t lost[2] = {0, 0};
  for (int k = 0; k < 2; ++k) {
    SimSensor sim;
    sim.set_count_rule([](std::uint64_t f) { return static_cast<std::uint8_t>((7 * f) % 255); });
    Config cfg;
    cfg.hz = k == 0 ? 5 : 10;
    Vl53l8cx rd(sim, cfg);
    while (rd.stats().frames < 302) sim.advance_to(rd.step([](const Frame&) {}));
    const Stats& s = rd.stats();
    lost[k] = s.frames_lost;
    check(s.bus_errors == 0 && s.restarts == 0 && s.max_frame_gap_ns < 3 * rd.period_ns() / 2, "stream count: a clean run");
    check_eq(s.frames_missed, 0, "stream count: nothing missed by the clock");
    check(s.count_steps_one == 0 && s.count_steps_other == 301, "stream count: every step is recorded as another one", s.count_steps_other, 301);
    check(s.count_step[0].frame == 2 && s.count_step[0].from == 7 && s.count_step[0].to == 14, "stream count: the first step kept");
    if (k == 1) {
      const double run_s = static_cast<double>(s.last_frame_ns - s.first_frame_ns) / 1e9;
      const std::string text = printed(print_frames, s, run_s, cfg.hz);
      check(text.find("missed by the clock 0,") != std::string::npos && text.find("anything else 301: frame 2 7>14, frame 3 14>21") != std::string::npos &&
                text.find("lost 1") == std::string::npos,
            "stream count: the printed lines");
      std::fputs(text.c_str(), stdout);
      check(print_pass_row(stdout, s, run_s, cfg.hz), "stream count: within the pass table");
    }
  }
  check(lost[0] == 6 * 301 && lost[1] == lost[0], "stream count: the old number, the same at both rates", lost[1], 6 * 301);
}

// Frames that did not come: the sensor holds still for a while, then goes on.
void test_missed_by_the_clock() {
  SimSensor sim;
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 8.0);
  sim.stall(true);
  run_for(rd, sim, 0.45);
  sim.stall(false);
  run_for(rd, sim, 1.0);
  check(rd.stats().frames_missed >= 3 && rd.stats().frames_missed <= 5, "missed: the frames of the silence", rd.stats().frames_missed, 4);
  check_eq(rd.stats().restarts, 0, "missed: no restart");
}

void test_pass_row() {
  Stats s;
  s.frames = 4500;
  const auto ok = [&](double run_s) {
    std::FILE* t = std::tmpfile();
    if (t == nullptr) return false;
    const bool v = print_pass_row(t, s, run_s, 5);
    std::fclose(t);
    return v;
  };
  check(ok(900.0), "pass row: the asked rate");
  check(!ok(930.0), "pass row: 4.84 Hz of 5 is outside");
  s.bus_errors = 1;
  check(!ok(900.0), "pass row: a bus error is outside");
  s.bus_errors = 0;
  s.corrupted = 1;
  check(!ok(900.0), "pass row: a corrupted frame is outside");
  check(!print_pass_row(stderr, Stats{}, 0.0, 5), "pass row: a sensor that never ranged is outside");
}

// tof_dump --yield-ms 1: the reader over SharedBus still makes its rate.
void test_yield_keeps_the_rate() {
  SimSensor sim;
  SharedBus shared(sim, 128, 1);
  Config cfg;
  cfg.hz = 5;
  Vl53l8cx rd(shared, cfg);
  while (rd.stats().frames < 100) sim.advance_to(rd.step([](const Frame&) {}));
  const double run_s = static_cast<double>(rd.stats().last_frame_ns - rd.stats().first_frame_ns) / 1e9;
  check(print_pass_row(stdout, rd.stats(), run_s, cfg.hz), "yield: the asked rate, no error");
}

void test_unplugged_then_plugged() {
  SimSensor sim;
  sim.unplug(true);
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 12.0);
  check(rd.stats().attempts >= 4, "unplugged: the reader keeps trying", rd.stats().attempts, 4);
  check(rd.stats().attempts <= 8, "unplugged: and backs off between tries", rd.stats().attempts, 8);
  check_eq(rd.stats().frames, 0, "unplugged: no frame");
  check_eq(rd.stats().failed_attempts, rd.stats().attempts, "unplugged: every attempt failed");
  check(rd.stats().bus_errors >= 4, "unplugged: each attempt is a bus error", rd.stats().bus_errors, 4);
  // One transaction an attempt: the abort is at the first error, no seconds of polling a dead address.
  check(sim.transactions_total() <= rd.stats().attempts + 2, "unplugged: one transaction an attempt, then it gives up", sim.transactions_total(), rd.stats().attempts);
  check_eq(rd.stats().last_errno, ENXIO, "unplugged: ENXIO");
  check(rd.state() == State::kBackoff || rd.state() == State::kStart, "unplugged: waiting");
  sim.unplug(false);
  run_for(rd, sim, 20.0);
  check(rd.state() == State::kRunning, "plugged in: it starts");
  check(rd.stats().frames > 50, "plugged in: frames come", rd.stats().frames, 50);
}

void test_wrong_device() {
  SimSensor sim;
  sim.wrong_device(true);
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 3.0);
  check(rd.stats().wrong_device >= 1, "wrong device: counted", rd.stats().wrong_device, 1);
  check_eq(sim.firmware_bytes_received(), 0, "wrong device: no firmware is sent to it");
  check_eq(rd.stats().frames, 0, "wrong device: no frame");
}

void test_power_cycle_and_silence() {
  SimSensor sim;
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 7.0);
  check(rd.state() == State::kRunning, "power cycle: running first");
  sim.power_cycle();   // the sensor forgets everything and answers with zeros
  run_for(rd, sim, 1.5);
  check(rd.stats().restarts >= 1, "power cycle: a silent sensor is given up on", rd.stats().restarts, 1);
  check(rd.stats().timeouts >= 1, "power cycle: counted as a timeout", rd.stats().timeouts, 1);
  const std::uint64_t frames0 = rd.stats().frames;
  run_for(rd, sim, 20.0);
  check(rd.state() == State::kRunning, "power cycle: started over by itself");
  check(rd.stats().frames > frames0 + 50, "power cycle: frames resumed", rd.stats().frames - frames0, 50);
  check_eq(rd.stats().attempts, 2, "power cycle: exactly one new start");
  // the sensor that stays silent while ranging
  sim.stall(true);
  run_for(rd, sim, 2.0);
  check(rd.stats().restarts >= 2, "silence: no frame for a second starts it over", rd.stats().restarts, 2);
  sim.stall(false);
  run_for(rd, sim, 20.0);
  check(rd.state() == State::kRunning, "silence: and it runs again");
}

void test_short_firmware_is_refused() {
  // A sensor whose upload broke half way never reports the checksum: the driver says no, the reader
  // counts a failed attempt, nothing is read as a frame.
  SimSensor sim;
  sim.fail_next(0);
  Config cfg;
  cfg.start_timeout_ns = 1 * kS;   // far less than the upload takes
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 3.0);
  check(rd.stats().failed_attempts >= 1, "deadline: a start that cannot finish in time fails", rd.stats().failed_attempts, 1);
  check(rd.stats().timeouts >= 1, "deadline: counted as a timeout", rd.stats().timeouts, 1);
  check(rd.port_counters().firmware_bytes < kFirmwareBytes, "deadline: the upload stopped short", rd.port_counters().firmware_bytes, kFirmwareBytes);
  check_eq(rd.stats().frames, 0, "deadline: no frame");
}

void test_chunking() {
  {
    SimSensor sim;
    Config cfg;
    Vl53l8cx rd(sim, cfg);
    run_for(rd, sim, 9.0);
    check(sim.longest_transaction() <= 128, "chunks: no transaction longer than 128 bytes", sim.longest_transaction(), 128);
    check(sim.longest_transaction() == 128, "chunks: and the firmware and the frame use the full 128", sim.longest_transaction(), 128);
  }
  {
    SimSensor sim;
    sim.set_max_transfer(1024);
    Config cfg;
    Vl53l8cx rd(sim, cfg);
    run_for(rd, sim, 9.0);
    check(sim.longest_transaction() > 128 && sim.longest_transaction() <= 1024, "chunks: 1024 is honoured", sim.longest_transaction(), 1024);
    check(rd.stats().frames > 0, "chunks: frames come with 1024-byte transactions");
  }
}

void test_cost_per_frame() {
  SimSensor sim;
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 7.0);   // started
  const BusCounters c0 = sim.counters();
  const std::uint64_t f0 = rd.stats().frames;
  const std::uint64_t p0 = rd.stats().polls;
  run_for(rd, sim, 10.0);
  const BusCounters c1 = sim.counters();
  const double frames = static_cast<double>(rd.stats().frames - f0);
  const double bits = static_cast<double>(c1.wire_bits - c0.wire_bits) / frames;
  const double txns = static_cast<double>(c1.transactions - c0.transactions) / frames;
  const double polls = static_cast<double>(rd.stats().polls - p0) / frames;
  std::printf("test_vl53l8cx: cost per 8x8 frame at 10 Hz: %.0f wire bits, %.1f transactions, %.1f polls (%.1f kbit/s)\n", bits, txns, polls,
              bits * 10 / 1000);
  check(frames > 90, "cost: frames in 10 s", frames, 100);
  check(bits > 4200 && bits < 6500, "cost: about 4.2 kbit for the frame and the polls around it", bits, 5000);
  check(polls < 20, "cost: fewer than 20 polls a frame (the early fraction)", polls, 12);
}

void test_config_variants() {
  SimSensor sim;
  Config cfg;
  cfg.continuous = false;
  cfg.integration_ms = 10;
  cfg.sharpener_percent = 20;
  cfg.target_order = 2;
  cfg.hz = 15;
  Vl53l8cx rd(sim, cfg);
  const Run r = run_for(rd, sim, 10.0);
  check(!sim.continuous(), "config: autonomous ranging");
  check_eq(sim.target_order(), 2, "config: strongest first");
  check_eq(sim.frequency_hz(), 15, "config: 15 Hz");
  check(r.frames.size() > 20, "config: frames come", r.frames.size(), 20);
}

void test_shutdown() {
  SimSensor sim;
  Config cfg;
  Vl53l8cx rd(sim, cfg);
  run_for(rd, sim, 9.0);
  check(rd.shutdown(), "shutdown: the sensor accepted the stop");
  check(rd.state() == State::kStopped, "shutdown: stopped");
  check(!sim.ranging(), "shutdown: the sensor stopped ranging");
  check_eq(sim.stopped_sessions(), 1, "shutdown: one stop");
}

}  // namespace

int main() {
  test_flips();
  test_frame_blocks_ok_unit();
  test_start_and_frames();
  test_frame_decoded();
  test_4x4();
  test_bus_error_mid_frame();
  test_bus_errors_in_a_row_restart();
  test_corrupt_frame();
  test_only_corrupt_frames_restart();
  test_mangled_frame_refused();
  test_skipped_frames();
  test_stream_count_is_not_a_loss();
  test_missed_by_the_clock();
  test_pass_row();
  test_yield_keeps_the_rate();
  test_unplugged_then_plugged();
  test_wrong_device();
  test_power_cycle_and_silence();
  test_short_firmware_is_refused();
  test_chunking();
  test_cost_per_frame();
  test_config_variants();
  test_shutdown();
  if (failures != 0) {
    std::fprintf(stderr, "test_vl53l8cx: %d failures\n", failures);
    return 1;
  }
  std::puts("test_vl53l8cx: ok");
  return 0;
}
