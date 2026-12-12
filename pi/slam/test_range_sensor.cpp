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

  // The default explore box (rover-bot#193): none, unless the setting gives one
  {
    double b[4] = {9, 9, 9, 9};
    check(d.at("slam_explore_box") == "none", "the built-in default explore box is none");
    check(rover_conf::explore_box_setting("none", b) == 1 && b[0] == 9, "none: no box, nothing written");
    check(rover_conf::explore_box_setting("-3,-3,3,3", b) == 2 && b[0] == -3 && b[3] == 3, "a box: read");
    check(rover_conf::explore_box_setting("-1.5,0,4,2.5", b) == 2 && b[0] == -1.5 && b[2] == 4, "a box with decimals: read");
    check(rover_conf::explore_box_setting("", b) == 0, "empty: not a setting");
    check(rover_conf::explore_box_setting("1,2,3", b) == 0, "three numbers: refused");
    check(rover_conf::explore_box_setting("0,0,0.5,3", b) == 0, "a side under 1 m: refused");
    check(rover_conf::explore_box_setting("0,0,12,3", b) == 0, "a side over 10 m: refused");
    check(rover_conf::explore_box_setting("0,0,3,3,4", b) == 0, "five numbers: refused");
    check(rover_conf::explore_box_setting("0,0,x,3", b) == 0, "not a number: refused");
    check(rover_conf::explore_box_setting("None", b) == 0, "only the lower-case word");
    check(rover_conf::is_text_key("slam_explore_box"), "a text setting");
  }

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

  // Which maps have a home (rover-bot#149): the real rover's by default, never the twin's; an explicit key or flag wins.
  {
    std::string hw;
    check(d.at("slam_home_marker") == "auto", "slam_home_marker is auto by default");
    check(rover_conf::home_marker_mode("auto", "", false, false, &hw) == "fix", "real rover, auto: fix");
    check(rover_conf::home_marker_mode("auto", "", true, false, &hw) == "off", "twin profile, auto: off");
    check(rover_conf::home_marker_mode("auto", "", false, true, &hw) == "off", "simulated sensors, auto: off");
    check(rover_conf::home_marker_mode("watch", "", false, false, &hw) == "watch" && hw == "slam_home_marker", "an explicit watch");
    check(rover_conf::home_marker_mode("fix", "", true, false, &hw) == "fix", "an explicit fix wins on the twin");
    check(rover_conf::home_marker_mode("fix", "watch", false, false, &hw) == "watch" && hw == "--home-marker", "the flag wins over the key");
    check(rover_conf::home_marker_mode("off", "", false, false, &hw) == "off", "off is off");
    check(d.at("slam_corrections") == "auto", "slam_corrections is auto by default");
    check(rover_conf::corrections_mode("auto", "", false, false, &hw) == "shadow", "real rover, auto: shadow");
    check(rover_conf::corrections_mode("auto", "", true, false, &hw) == "off", "twin profile, auto: off");
    check(rover_conf::corrections_mode("auto", "", false, true, &hw) == "off", "simulated sensors, auto: off");
    check(rover_conf::corrections_mode("on", "", true, false, &hw) == "on", "an explicit on wins on the twin");
    check(rover_conf::corrections_mode("shadow", "off", false, false, &hw) == "off", "the flag wins over the key");
  }

  if (failures != 0) {
    std::fprintf(stderr, "test_range_sensor: %d failures\n", failures);
    return 1;
  }
  std::puts("test_range_sensor: ok");
  return 0;
}
