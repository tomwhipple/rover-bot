// Host test of which range sensor roverslam runs with (rover_conf.hpp range_sensor_is_none, rover-bot#123): the default follows the profile, an explicit
// setting or flag always wins. The real rover has had no sonar since 2026-12-07 and `make deploy` never overwrites its /etc/rover.conf, so with the key
// absent it must run as "none" without anyone editing a file there; the twin and simulated sensors keep the sonar so that every twin test is as it was.
#include <cstdio>
#include <string>

#include "../rover_conf.hpp"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++failures;
  }
}

bool none(const std::string& setting, const std::string& flag, bool twin, bool sim) { return rover_conf::range_sensor_is_none(setting, flag, twin, sim, nullptr); }

}  // namespace

int main() {
  // The shipped default is "auto" (a rover whose settings file has no such key).
  const rover_conf::Conf d = rover_conf::defaults();
  check(d.at("slam_range_sensor") == "auto", "the built-in default is auto");
  const std::string absent = d.at("slam_range_sensor");

  // real / twin x key present / absent
  check(none(absent, "", false, false), "real profile, key absent: none");
  check(!none(absent, "", true, false), "twin profile, key absent: sonar");
  check(!none("sonar", "", false, false), "real profile, key = sonar: sonar (an explicit key wins)");
  check(none("none", "", true, false), "twin profile, key = none: none (an explicit key wins)");
  check(!none("sonar", "", true, false), "twin profile, key = sonar: sonar");
  check(none("none", "", false, false), "real profile, key = none: none");
  // the rehearsals run the real profile on simulated sensors, whose sonar is simulated
  check(!none(absent, "", false, true), "real profile on simulated sensors, key absent: sonar");
  check(none(absent, "none", false, true), "real profile on simulated sensors, --range-sensor none: none");
  // the flag beats the key and the profile
  check(none("sonar", "none", false, false), "--range-sensor none beats key = sonar");
  check(!none("none", "sonar", false, false), "--range-sensor sonar beats key = none");
  check(!none(absent, "sonar", false, false), "--range-sensor sonar beats the real profile's default");
  check(none(absent, "none", true, false), "--range-sensor none beats the twin's default");
  // "auto" written in the file is the same as absent
  check(none("auto", "", false, false) && !none("auto", "", true, false), "key = auto follows the profile");

  // the reason the start-up line gives
  std::string why;
  rover_conf::range_sensor_is_none(absent, "", false, false, &why);
  check(why.find("real rover") != std::string::npos && why.find("2026-12-07") != std::string::npos, "the real rover's reason names the burned sonar");
  rover_conf::range_sensor_is_none(absent, "", true, false, &why);
  check(why.find("twin") != std::string::npos, "the twin's reason says twin");
  rover_conf::range_sensor_is_none("sonar", "", false, false, &why);
  check(why == "slam_range_sensor", "an explicit key says so");
  rover_conf::range_sensor_is_none("sonar", "none", false, false, &why);
  check(why == "--range-sensor", "a flag says so");

  if (failures != 0) {
    std::fprintf(stderr, "test_range_sensor: %d failures\n", failures);
    return 1;
  }
  std::puts("test_range_sensor: ok");
  return 0;
}
