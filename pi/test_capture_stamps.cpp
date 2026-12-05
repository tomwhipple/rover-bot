// Host test of capture_stamps.hpp: rpicam-vid's txt metadata parsed in any pieces, records paired with
// frames by count, sensor times mapped onto the wall clock and the implausible ones refused.
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>

#include "capture_stamps.hpp"

namespace {

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    failures++;
  }
}

void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }

// Records as rpicam-vid writes them: other controls around SensorTimestamp, a blank line after each.
std::string record(long long ts) {
  return "ExposureTime=9965\nSensorTimestamp=" + std::to_string(ts) +
         "\nColourGains=[ 1.8, 1.6 ]\nFrameDuration=66666\n\n";
}

void parser_tests() {
  using capture_stamps::MetadataParser;
  const std::string two = record(1000) + record(2000);

  // Whole, and one byte at a time: the same records.
  for (size_t piece : {two.size(), size_t{1}, size_t{7}}) {
    MetadataParser p;
    std::deque<int64_t> out;
    for (size_t i = 0; i < two.size(); i += piece) p.feed(two.data() + i, std::min(piece, two.size() - i), out);
    check_eq(static_cast<long long>(out.size()), 2, "two records, in pieces");
    if (out.size() == 2) {
      check_eq(out[0], 1000, "first record's time");
      check_eq(out[1], 2000, "second record's time");
    }
  }

  // A record without SensorTimestamp, or with a value that is not a count, still counts as a record.
  {
    MetadataParser p;
    std::deque<int64_t> out;
    const std::string s = "ExposureTime=1\n\nSensorTimestamp=12x\n\nSensorTimestamp=-5\n\r\n" + record(7);
    p.feed(s.data(), s.size(), out);
    check_eq(static_cast<long long>(out.size()), 4, "records without a usable time still count");
    if (out.size() == 4) {
      check_eq(out[0], -1, "no SensorTimestamp");
      check_eq(out[1], -1, "SensorTimestamp not a number");
      check_eq(out[2], -1, "negative SensorTimestamp");
      check_eq(out[3], 7, "CRLF lines");
    }
  }

  // Extra blank lines between records are not records; a record not yet ended is not out.
  {
    MetadataParser p;
    std::deque<int64_t> out;
    const std::string s = "\n\n" + record(5) + "\n\nSensorTimestamp=6\n";
    p.feed(s.data(), s.size(), out);
    check_eq(static_cast<long long>(out.size()), 1, "blank lines and an unfinished record");
    p.feed("\n", 1, out);
    check_eq(static_cast<long long>(out.size()), 2, "the record ends with its blank line");
  }
}

void pairer_tests() {
  using capture_stamps::Pairer;
  // In step: each frame finds its record.
  {
    Pairer p;
    check(!p.ready(), "nothing fed: not ready");
    const std::string r = record(100) + record(200);
    p.feed(r.data(), r.size());
    check(p.ready(), "record 0 is there");
    check_eq(p.take(), 100, "frame 0 gets record 0");
    check_eq(p.take(), 200, "frame 1 gets record 1");
    check_eq(p.take(), -1, "frame 2: no record yet");
  }
  // Records late by a frame: frames taken without theirs leave those records to be skipped, so
  // later frames still get their own.
  {
    Pairer p;
    check_eq(p.take(), -1, "frame 0, its record not there");
    check_eq(p.take(), -1, "frame 1, its record not there");
    std::string r = record(100);
    p.feed(r.data(), r.size());
    check(!p.ready(), "record 0 arrived for a frame already gone: frame 2 not ready");
    check_eq(p.take(), -1, "frame 2, its record not there");
    r = record(200) + record(300) + record(400);
    p.feed(r.data(), r.size());
    check(p.ready(), "frame 3's record is there");
    check_eq(p.take(), 400, "frame 3 gets record 3, not a late one");
  }
  // Records ahead of the frames wait for them.
  {
    Pairer p;
    const std::string r = record(1) + record(2) + record(3);
    p.feed(r.data(), r.size());
    check_eq(p.take(), 1, "ahead: frame 0");
    check_eq(p.take(), 2, "ahead: frame 1");
    check_eq(p.take(), 3, "ahead: frame 2");
    check(!p.ready(), "ahead: all taken");
  }
}

// A clock the test drives: the machine's own clocks and clock state stay out of it.
struct FakeClock : capture_stamps::Clock {
  int64_t boot = 100'000'000'000;  // 100 s after boot
  int64_t wall = 1'764'400'000'000'000'000;  // 2025-11-29, UTC ns
  bool synced = true;

  capture_stamps::ClockPair read_pair() const override { return {boot, wall}; }
  bool synchronised() const override { return synced; }
};

void sync_tests() {
  using capture_stamps::Mapper;
  FakeClock clock;
  Mapper mapper(clock);
  const int64_t boot = clock.boot;
  // Not synchronised: no capture time, however plausible the frame's stamp.
  clock.synced = false;
  check_eq(mapper.capture_wall_ns(boot - 30'000'000, {boot, clock.wall}), -1, "unsynchronised: no capture time");
  // The state is asked about at most once a second: the same boot time is still unsynchronised.
  check_eq(mapper.capture_wall_ns(boot - 30'000'000, {boot, clock.wall}), -1, "unsynchronised: not re-asked yet");
  // Synchronised again: the next re-check, a second of boot time on, maps the frame.
  clock.synced = true;
  clock.boot += 1'000'000'000;
  clock.wall += 1'000'000'000;
  check_eq(mapper.capture_wall_ns(clock.boot - 30'000'000, {clock.boot, clock.wall}), clock.wall - 30'000'000,
           "synchronised: capture times appear");
}

// The wall clock steps by `step` ns; the boot clock runs on normally. The offset is re-measured within a
// second, so the frames after the step are mapped on the new wall clock.
void step_test(int64_t step, const char* after) {
  using capture_stamps::Mapper;
  using capture_stamps::kMaxAgeNs;
  FakeClock clock;
  Mapper mapper(clock);
  const int64_t boot0 = clock.boot;
  check_eq(mapper.capture_wall_ns(boot0 - 30'000'000, {boot0, clock.wall}), clock.wall - 30'000'000,
           "before the step");
  clock.wall += step;
  clock.boot += 1'000'000'000;
  clock.wall += 1'000'000'000;
  const int64_t boot1 = clock.boot;
  const int64_t wall1 = clock.wall;
  check_eq(mapper.capture_wall_ns(boot1 - 30'000'000, {boot1, wall1}), wall1 - 30'000'000, after);
  // The step is not an age: the next frames are still mapped, on the new wall clock.
  check_eq(mapper.capture_wall_ns(boot1 + 1'000'000'000 - 30'000'000, {boot1 + 1'000'000'000, wall1 + 1'000'000'000}),
           wall1 + 1'000'000'000 - 30'000'000, "after the step: still mapped");
  // The age rule is intact on the other side of the step: an actually old stamp is still refused.
  check_eq(mapper.capture_wall_ns(boot1 - kMaxAgeNs - 1, {boot1, wall1}), -1, "after the step: old stamps refused");
}

void mapping_tests() {
  using capture_stamps::capture_wall_ns;
  using capture_stamps::ClockPair;
  using capture_stamps::kMaxAgeNs;
  const int64_t wall = 1'764'400'000'000'000'000;  // 2025-11-29, UTC ns
  const ClockPair arrived{50'000'000'000, wall};     // 50 s after boot
  // 40 ms before the arrival on the boot clock is 40 ms before it on the wall clock.
  check_eq(capture_wall_ns(49'960'000'000, arrived, -1), wall - 40'000'000, "mapped onto the wall clock");
  check_eq(capture_wall_ns(50'000'000'000, arrived, -1), wall, "captured as it arrived");
  check_eq(capture_wall_ns(-1, arrived, -1), -1, "no sensor time");
  check_eq(capture_wall_ns(50'000'000'001, arrived, -1), -1, "after its arrival");
  check_eq(capture_wall_ns(50'000'000'000 - kMaxAgeNs, arrived, -1), wall - kMaxAgeNs, "as old as believed");
  check_eq(capture_wall_ns(50'000'000'000 - kMaxAgeNs - 1, arrived, -1), -1, "older than believed");
  check_eq(capture_wall_ns(49'960'000'000, arrived, wall - 40'000'000), -1, "not after the previous frame");
  check_eq(capture_wall_ns(49'960'000'000, arrived, wall - 40'000'001), wall - 40'000'000, "after the previous frame");
}

// The sensor stamps believed on the boot clock alone: a plausible one, and the implausible ones
// refused. The wall clock is not consulted: unsynchronised, or stepped by an hour, the same frames
// are believed (the Mapper's answer is -1 or re-based; the sensor rule does not ask it).
void sensor_wall_tests(bool synced, int64_t step, const char* what) {
  using capture_stamps::Mapper;
  using capture_stamps::SensorTime;
  FakeClock clock;
  clock.synced = synced;
  clock.wall += step;
  Mapper mapper(clock);
  SensorTime st;
  const int64_t boot = clock.boot;
  const int64_t stamp = boot - 30'000'000;
  check_eq(mapper.capture_wall_ns(stamp, {boot, clock.wall}), synced ? clock.wall - 30'000'000 : -1,
           "the wall clock's answer");
  check_eq(st.believable(stamp, boot), stamp, what);
}

void sensor_tests() {
  using capture_stamps::SensorTime;
  using capture_stamps::kMaxAgeNs;
  // A plausible stamp: 40 ms before the arrival, and later than the previous frame's.
  {
    SensorTime st;
    check_eq(st.believable(49'960'000'000, 50'000'000'000), 49'960'000'000, "a plausible stamp");
    check_eq(st.believable(49'970'000'000, 50'010'000'000), 49'970'000'000, "a later stamp");
  }
  // Refused: no stamp, one after the arrival, one too old, one not later than the previous.
  {
    SensorTime st;
    check_eq(st.believable(-1, 50'000'000'000), -1, "no sensor time");
    check_eq(st.believable(50'000'000'001, 50'000'000'000), -1, "after its arrival");
    check_eq(st.believable(50'000'000'000 - kMaxAgeNs, 50'000'000'000), 50'000'000'000 - kMaxAgeNs,
             "as old as believed");
    check_eq(st.believable(50'000'000'000 - kMaxAgeNs - 1, 50'000'000'000), -1, "older than believed");
    check_eq(st.believable(49'960'000'000, 50'000'000'000), 49'960'000'000, "the first frame");
    check_eq(st.believable(49'960'000'000, 50'010'000'000), -1, "not later than the previous");
    check_eq(st.believable(49'960'000'001, 50'010'000'000), 49'960'000'001, "later than the previous");
  }
  sensor_wall_tests(false, 0, "unsynchronised: the sensor stamp stands");
  sensor_wall_tests(true, 3'600'000'000'000LL, "stepped by an hour: the sensor stamp stands");
}

}  // namespace

int main() {
  parser_tests();
  pairer_tests();
  mapping_tests();
  sensor_tests();
  sync_tests();
  step_test(3'600'000'000'000LL, "after a forward step: on the new wall clock");
  step_test(-3'600'000'000'000LL, "after a backward step: on the new wall clock");
  if (failures) {
    fprintf(stderr, "pi/capture_stamps: %d failed\n", failures);
    return 1;
  }
  printf("pi/capture_stamps: ok\n");
  return 0;
}
