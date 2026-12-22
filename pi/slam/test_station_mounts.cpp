// Host test of each saved station's camera mount (rover-bot#164 Next 7): a map can hold stations of two mounts (an old map continued on the
// new head; a join of an old-mast map and a new-head map), so a station says its mount (map_dir.hpp StationRow mount_id, the manifest's
// "station_mount" and "other_mount" lines), the keeper writes it (station_keeper.hpp) and the live corrector matches each saved station through
// its own camera (live_correction.hpp restore). The join's side is test_map_join "mounts". Checks:
//   round trip     a manifest with the map's mount, an other mount and stations of each is written and read back as it was
//   bad lines      a station naming a mount the manifest has not, a station the manifest does not list, an other mount of id 0: the manifest
//                  still loads with a note, and a station whose mount cannot be told is kMountUnknown (written back as it is)
//   old format     a manifest with no per-station lines: every station is the map's (mount 0), as before
//   older reader   the lines an older roverslam does not know are whole lines of their own (it skips them): the rest is as before
//   continue       an old-mast map (no mount lines, saved before the head) continued on the new head: the map's own mount is the old mast,
//                  the old stations keep it, the new ones say the new head (one other mount); continued again on the old mast, then on the
//                  new head: no new mount is added and every station keeps its own
//   new map        a new map's stations say the map's own mount (no other mount, no station_mount lines)
//   corrector      a saved map's stations of the run's own mount are matched through the settings (as before), the others each through their
//                  own camera; with no hook (corr_for_mount null), all through the settings, as before
//   calibration    the new head calibrated (pitch, roll, gain, a ruler's height): no other mount, every station through the settings; a second
//                  restore counts its own; a run with no station adds no mount
//   hint           an old-mast map that says no station's mount, the settings on the new head: its stations stamped after 2026-12-14 are the new
//                  head's (and only then), and the keeper writes it
//   loaded cameras the camera a loaded map's keyframes are answered with on the bus (loaded_keyframes.hpp): each station's own head's
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "live_correction.hpp"
#include "loaded_keyframes.hpp"
#include "recording_mount.hpp"
#include "station_keeper.hpp"

namespace {

using namespace rover::slam;

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

std::string temp_root() {
  const char* t = std::getenv("TMPDIR");
  std::string tmpl = std::string(t != nullptr && *t != '\0' ? t : "/tmp") + "/test_station_mounts.XXXXXX";
  std::vector<char> b(tmpl.begin(), tmpl.end());
  b.push_back('\0');
  const char* d = ::mkdtemp(b.data());
  return d != nullptr ? std::string(d) : std::string();
}

void remove_tree(const std::string& dir) {
  DIR* d = ::opendir(dir.c_str());
  if (d == nullptr) return;
  std::vector<std::string> names;
  while (const dirent* e = ::readdir(d)) {
    const std::string n = e->d_name;
    if (n != "." && n != "..") names.push_back(n);
  }
  ::closedir(d);
  for (const std::string& n : names) {
    const std::string p = dir + "/" + n;
    struct stat st;
    if (::lstat(p.c_str(), &st) == 0 && S_ISDIR(st.st_mode)) remove_tree(p);
    else ::unlink(p.c_str());
  }
  ::rmdir(dir.c_str());
}

MountLines new_head() {
  MountLines m = old_mast_lines();
  for (auto& kv : m)
    if (kv.first == "slam_cam_height_mm" || kv.first == "slam_mount_height_mm") kv.second = "119";
  return m;
}

RevisionInfo base_info() {
  RevisionInfo r;
  r.seq = 3;
  r.map_revision = 7;
  r.saved_wall_ns = kNewHeadFromWallNs + 5;
  r.map_id = "map-mixed";
  for (std::uint32_t k = 0; k < 3; ++k) {
    StationRow s;
    s.id = 10 + k;
    s.x = 0.5 * k;
    s.stamp_wall_ns = 1000 + k;
    r.stations.push_back(s);
  }
  return r;
}

bool parse(const std::string& text, RevisionInfo* out, std::string* why) {
  return parse_manifest(std::vector<unsigned char>(text.begin(), text.end()), out, why);
}

// The manifest's text with its CRC line made again for `body` (everything up to and with "end\n").
std::string sealed(const std::string& body) {
  char line[32];
  std::snprintf(line, sizeof line, "crc32 %08x\n", static_cast<unsigned>(crc32(body.data(), body.size())));
  return body + line;
}

std::string body_of(const std::string& text) { return text.substr(0, text.rfind("crc32 ")); }

void round_trip() {
  RevisionInfo r = base_info();
  r.mount = old_mast_lines();
  const std::uint32_t id = mount_id_for(&r, new_head());
  check(id == 1 && r.other_mounts.size() == 1, "round trip: the new head is other mount 1", id, 1);
  check(mount_id_for(&r, new_head()) == 1 && mount_id_for(&r, old_mast_lines()) == 0 && r.other_mounts.size() == 1,
        "round trip: the same lines again are the same ids (nothing added)");
  r.stations[1].mount_id = id;
  r.stations[2].mount_id = id;
  const std::string text = MapDir::manifest_text(r);
  check(text.find("other_mount 1 slam_cam_height_mm 119\n") != std::string::npos, "round trip: the other mount's lines");
  check(text.find("station_mount 11 1\n") != std::string::npos && text.find("station_mount 12 1\n") != std::string::npos &&
            text.find("station_mount 10 ") == std::string::npos,
        "round trip: a station_mount line for each station not of the map's own mount, none for the others");
  RevisionInfo back;
  std::string why;
  check(parse(text, &back, &why), ("round trip: it parses: " + why).c_str());
  check(back.mount == old_mast_lines() && back.other_mounts.size() == 1 && back.other_mounts[1] == new_head(), "round trip: the mounts come back");
  check(back.stations.size() == 3 && back.stations[0].mount_id == 0 && back.stations[1].mount_id == 1 && back.stations[2].mount_id == 1,
        "round trip: each station's mount comes back");
  check(MapDir::manifest_text(back) == text, "round trip: written again, the same text");
  check(station_mount_lines(back, back.stations[0], back.mount) == old_mast_lines() && station_mount_lines(back, back.stations[2], back.mount) == new_head(),
        "round trip: each station's lines");

  // bad lines: the manifest still loads (a refusal would fall back to an older revision, or leave a joined map of one revision unloadable), says
  // so in mount_note, and a station whose mount it cannot tell is kMountUnknown (left out of matching); the other stations are as they were
  {
    std::string b = body_of(text);
    std::string bad = b;
    bad.replace(bad.find("station_mount 12 1"), 18, "station_mount 12 2");
    check(parse(sealed(bad), &back, &why) && back.mount_note.find("mount the manifest does not have") != std::string::npos && back.stations[2].mount_id == kMountUnknown &&
              back.stations[1].mount_id == 1 && back.stations[0].mount_id == 0,
          "bad lines: a station naming a mount not there: loaded, that station of no known mount");
    check(station_mount_lines(back, back.stations[2], back.mount).empty(), "bad lines: no lines for it");
    check(MapDir::manifest_text(back).find("station_mount 12 4294967295\n") != std::string::npos, "bad lines: written back as of no known mount");
    bad = b;
    bad.replace(bad.find("station_mount 12 1"), 18, "station_mount 99 1");
    check(parse(sealed(bad), &back, &why) && back.mount_note.find("does not list") != std::string::npos && back.stations[2].mount_id == 0 && back.stations[1].mount_id == 1,
          "bad lines: a station_mount of a station not listed: skipped");
    bad = b;
    bad.replace(bad.find("station_mount 12 1"), 18, "station_mount 12 x");
    check(parse(sealed(bad), &back, &why) && back.stations[2].mount_id == kMountUnknown && !back.mount_note.empty(), "bad lines: a station_mount with no mount id");
    bad = b;
    std::size_t p;
    while ((p = bad.find("other_mount 1 ")) != std::string::npos) bad.replace(p, 14, "other_mount 0 ");
    check(parse(sealed(bad), &back, &why) && back.other_mounts.empty() && back.stations[1].mount_id == kMountUnknown && back.stations[2].mount_id == kMountUnknown &&
              back.stations[0].mount_id == 0 && back.mount_note.find("other_mount line is wrong") != std::string::npos,
          "bad lines: an other mount with id 0: skipped, its stations of no known mount");
  }

  // older reader: the new lines are whole lines with keys of their own; without them the manifest reads as a one-mount map, every station the map's
  {
    std::string b = body_of(text), old;
    std::size_t p = 0;
    while (p < b.size()) {
      std::size_t e = b.find('\n', p);
      if (e == std::string::npos) e = b.size();
      const std::string line = b.substr(p, e - p);
      if (line.compare(0, 12, "other_mount ") != 0 && line.compare(0, 14, "station_mount ") != 0) old += line + "\n";
      p = e + 1;
    }
    RevisionInfo o;
    check(parse(sealed(old), &o, &why) && o.mount == old_mast_lines() && o.other_mounts.empty() && o.stations.size() == 3,
          "older reader: what it knows of the manifest is the one-mount map it was");
    for (const StationRow& s : o.stations) check(s.mount_id == 0, "older reader: every station the map's mount");
    // (the key an older reader parses for the map's mount, "mount", never begins one of the new lines)
    check(text.find("\nmount 1 ") == std::string::npos, "older reader: no new line reads as a map mount line");
  }
}

void old_format() {
  RevisionInfo r = base_info();  // no mount lines at all (a map saved before #258)
  const std::string text = MapDir::manifest_text(r);
  check(text.find("station_mount") == std::string::npos && text.find("other_mount") == std::string::npos, "old format: a one-mount map writes no new line");
  RevisionInfo back;
  std::string why;
  check(parse(text, &back, &why) && back.other_mounts.empty(), ("old format: it parses: " + why).c_str());
  for (const StationRow& s : back.stations) check(s.mount_id == 0, "old format: every station the map's");
  // the map's mount as before: by its save time when it says none
  RevisionInfo early = back;
  early.saved_wall_ns = 1000;
  const MountLines m = saved_map_mount(early.mount, early.saved_wall_ns, new_head(), nullptr);
  check(station_mount_lines(early, early.stations[2], m) == old_mast_lines(), "old format: saved before the head, every station the old mast's");
  const MountLines m2 = saved_map_mount(back.mount, back.saved_wall_ns, new_head(), nullptr);
  check(station_mount_lines(back, back.stations[2], m2) == new_head(), "old format: saved after, every station the settings'");
}

// A map of two stations with no mount lines, saved before the head (as the lab's maps of 12-06 to 12-12), written directly.
bool write_old_map(const std::string& root, const std::string& id) {
  MapDir md(root, id);
  std::uint64_t seq = 0;
  if (!md.open(&seq)) return false;
  RevisionInfo info;
  info.seq = seq;
  info.map_revision = 1;
  info.saved_wall_ns = 1765000000LL * 1000000000LL;  // 2025-12-06: before the head
  info.clean = true;
  info.cell_m = 0.05f;
  for (std::uint32_t k = 0; k < 2; ++k) {
    Station s;
    s.id = k;
    s.t_stop_ns = 1000000000LL * (k + 1);
    s.t_end_ns = s.t_stop_ns + 3000000000LL;
    s.x = 0.5 * k;
    s.cov[0] = s.cov[4] = 0.01;
    s.cov[8] = 0.001;
    StationRow row;
    row.id = s.id;
    row.x = s.x;
    for (int c = 0; c < 9; ++c) row.cov[c] = s.cov[c];
    row.t_stop_boot_ns = s.t_stop_ns;
    row.stamp_wall_ns = info.saved_wall_ns - 100 + k;
    if (!md.write_station(s, row.stamp_wall_ns)) return false;
    info.stations.push_back(row);
  }
  return md.commit(&info, nullptr, 0);
}

// One run of the keeper with `mount` as the settings': start (continuing `lm`, or a new map), `n` stations, a save.
bool keeper_run(const std::string& root, const std::string& id, const MountLines& mount, const LoadedMap* lm, int n) {
  SpscRing<KeyFrameSlot> frames{4};
  SpscRing<KeepMsg> out{256};
  KeeperConfig kc;
  kc.root = root;
  kc.map_id = id;
  kc.boot_id = "boot-1";
  Keeper k(kc, nullptr, nullptr, &frames, &out);
  k.set_mount(mount);
  std::string err;
  if (!k.start(lm, &err)) {
    std::fprintf(stderr, "keeper start: %s\n", err.c_str());
    return false;
  }
  Mapper mapper{MapConfig()};
  PoseIn pose;
  pose.valid = true;
  for (int i = 0; i < n; ++i) {
    Station st;
    st.id = k.next_station_id();
    st.t_stop_ns = boot_ns() - 60000000000LL + 10000000000LL * i;  // (stamped about now: after the head change)
    st.t_end_ns = st.t_stop_ns + 3000000000LL;
    st.x = 1.0 + 0.5 * i;
    st.cov[0] = st.cov[4] = 0.01;
    st.cov[8] = 0.001;
    pose.t_ns = st.t_end_ns;
    k.on_station(st, mapper, pose, true);
  }
  return k.on_save(mapper, pose, true, "mounts-test", &err);
}

void continue_on_another_mount() {
  const std::string root = temp_root();
  std::string why;
  check(write_old_map(root, "map-old"), "continue: an old-mast map with no mount lines");
  LoadedMap lm;
  check(load_map(root, "map-old", 64, &lm, &why), ("continue: it loads: " + why).c_str());
  check(keeper_run(root, "map-old", new_head(), &lm, 2), "continue: on the new head, two stations, saved");
  LoadedMap l2;
  check(load_map(root, "map-old", 64, &l2, &why), ("continue: the revision loads: " + why).c_str());
  check(l2.info.stations.size() == 4, "continue: four stations", static_cast<double>(l2.info.stations.size()), 4);
  check(l2.info.mount == old_mast_lines(), "continue: the map's own mount is the one it was made with (the old mast, by its save time)");
  check(l2.info.other_mounts.size() == 1 && l2.info.other_mounts.begin()->second == new_head(), "continue: the new head is its other mount");
  if (l2.info.stations.size() == 4)
    check(l2.info.stations[0].mount_id == 0 && l2.info.stations[1].mount_id == 0 && l2.info.stations[2].mount_id == 1 && l2.info.stations[3].mount_id == 1,
          "continue: the old stations the old mast's, the new the new head's");

  // on the old mast again: its stations the map's own; then on the new head: the same other mount, no third
  check(keeper_run(root, "map-old", old_mast_lines(), &l2, 1), "continue: again on the old mast");
  LoadedMap l3;
  check(load_map(root, "map-old", 64, &l3, &why) && l3.info.stations.size() == 5, "continue: five stations");
  check(keeper_run(root, "map-old", new_head(), &l3, 1), "continue: again on the new head");
  LoadedMap l4;
  check(load_map(root, "map-old", 64, &l4, &why) && l4.info.stations.size() == 6, "continue: six stations");
  check(l4.info.mount == old_mast_lines() && l4.info.other_mounts.size() == 1, "continue: still one other mount");
  if (l4.info.stations.size() == 6) {
    const std::uint32_t want[6] = {0, 0, 1, 1, 0, 1};
    for (int k = 0; k < 6; ++k) check(l4.info.stations[static_cast<std::size_t>(k)].mount_id == want[k], "continue: every station keeps its own mount", l4.info.stations[static_cast<std::size_t>(k)].mount_id, want[k]);
  }

  // a new map: the settings' mount is its own, nothing else
  check(keeper_run(root, "map-new", new_head(), nullptr, 2), "new map: two stations, saved");
  LoadedMap ln;
  check(load_map(root, "map-new", 64, &ln, &why) && ln.info.mount == new_head() && ln.info.other_mounts.empty(), "new map: its own mount, no other");
  for (const StationRow& s : ln.info.stations) check(s.mount_id == 0, "new map: every station the map's");

  // the corrector on the continued map, the run on the new head: the old mast's stations through their own camera, the new head's through
  // the settings (as before); the hook marks the camera it gives by its pivot height
  {
    LiveCorrectionConfig lc;
    lc.enabled = true;
    lc.corr.screen = false;
    lc.corr.match.mount.pivot_height_m = 0.119;  // the settings' (the new head)
    lc.mount = new_head();
    int asked = 0;
    lc.corr_for_mount = [&asked, base = lc.corr](const MountLines& m) {
      ++asked;
      CorrectorConfig c = base;
      c.match.mounted = true;
      c.match.mount.pivot_height_m = same_camera_mount(m, old_mast_lines()) ? 0.165 : 0.119;
      c.match.cam.tilt_rad = 0.01;
      return c;
    };
    LiveCorrector live(lc, MapConfig());
    check(live.restore(l4, root + "/map-old"), "corrector: the continued map's graph is restored");
    check(live.size() == 6 && live.stats().own_camera_stations == 3, "corrector: three stations through their own camera",
          static_cast<double>(live.stats().own_camera_stations), 3);
    check(asked == 1, "corrector: the hook asked once for the one other mount", asked, 1);
    if (live.size() == 6) {
      const std::uint32_t want[6] = {0, 0, 1, 1, 0, 1};
      for (int k = 0; k < 6; ++k) {
        const StationRec& r = live.corrector().rec(k);
        StationMatchParams tmp;
        const StationMatchParams& p = station_params(live.config().corr.match, r, &tmp);
        if (want[k] == 0) {
          check(r.own_camera && r.camera.mounted && r.camera.mount.pivot_height_m == 0.165 && p.mount.pivot_height_m == 0.165 && p.cam.tilt_rad == 0.01,
                "corrector: an old-mast station is matched through the old mast's camera", r.camera.mount.pivot_height_m, 0.165);
        } else {
          check(!r.own_camera && &p == &live.config().corr.match && p.mount.pivot_height_m == 0.119, "corrector: a new-head station through the settings");
        }
      }
    }
    // a run on the old mast: the other way round
    LiveCorrectionConfig lo = lc;
    lo.mount = old_mast_lines();
    LiveCorrector live2(lo, MapConfig());
    check(live2.restore(l4, root + "/map-old") && live2.stats().own_camera_stations == 3, "corrector: on the old mast, the new head's three through their own");
    if (live2.size() == 6)
      check(!live2.corrector().rec(0).own_camera && live2.corrector().rec(2).own_camera && live2.corrector().rec(2).camera.mount.pivot_height_m == 0.119,
            "corrector: on the old mast, a new-head station through the new head's camera");
    // no hook: every station through the settings, as before
    LiveCorrectionConfig ln2 = lc;
    ln2.corr_for_mount = nullptr;
    LiveCorrector live3(ln2, MapConfig());
    check(live3.restore(l4, root + "/map-old") && live3.stats().own_camera_stations == 0, "corrector: no hook: none through its own");
    // the old map as it was saved (no lines, before the head), the run on the new head: both its stations through the old mast's camera
    LiveCorrector live4(lc, MapConfig());
    check(live4.restore(lm, root + "/map-old") && live4.stats().own_camera_stations == 2 && live4.corrector().rec(1).camera.mount.pivot_height_m == 0.165,
          "corrector: an old map with no lines: its stations through the old mast's camera");
  }
  remove_tree(root);
}

// The new head calibrated (its pitch, roll and gain): not a new mount, and its saved stations matched through the settings as they now stand.
MountLines calibrated() {
  MountLines m = new_head();
  for (auto& kv : m) {
    if (kv.first == "slam_mount_pitch_decideg") kv.second = "-31";
    if (kv.first == "slam_mount_axis_roll_decideg") kv.second = "5";
    if (kv.first == "slam_mount_gain_permille") kv.second = "1010";
    if (kv.first == "slam_cam_height_mm") kv.second = "111";  // (a ruler's correction of the design height: the same head)
  }
  return m;
}

LiveCorrectionConfig hook_config(const MountLines& run, int* asked) {
  LiveCorrectionConfig lc;
  lc.enabled = true;
  lc.corr.screen = false;
  lc.corr.match.mount.pivot_height_m = same_physical_head(run, old_mast_lines()) ? 0.165 : 0.119;
  lc.mount = run;
  lc.corr_for_mount = [asked, base = lc.corr](const MountLines& m) {
    ++*asked;
    CorrectorConfig c = base;
    c.match.mounted = true;
    c.match.mount.pivot_height_m = same_physical_head(m, old_mast_lines()) ? 0.165 : 0.119;
    return c;
  };
  return lc;
}

void calibration_change() {
  const std::string root = temp_root();
  std::string why;
  check(same_physical_head(new_head(), calibrated()) && !same_physical_head(new_head(), old_mast_lines()), "calibration: the same head; the old mast another");
  check(keeper_run(root, "map-cal", new_head(), nullptr, 2), "calibration: a new-head map, two stations");
  LoadedMap l1;
  check(load_map(root, "map-cal", 64, &l1, &why), "calibration: it loads");
  check(keeper_run(root, "map-cal", calibrated(), &l1, 2), "calibration: continued with the head calibrated");
  LoadedMap l2;
  check(load_map(root, "map-cal", 64, &l2, &why) && l2.info.stations.size() == 4, "calibration: four stations");
  check(l2.info.other_mounts.empty(), "calibration: no other mount added", static_cast<double>(l2.info.other_mounts.size()), 0);
  for (const StationRow& s : l2.info.stations) check(s.mount_id == 0, "calibration: every station the map's own mount");
  // the corrector on the calibrated head: every station through the settings (as before this change), none through the saved design values
  int asked = 0;
  LiveCorrector live(hook_config(calibrated(), &asked), MapConfig());
  check(live.restore(l2, root + "/map-cal") && live.stats().own_camera_stations == 0 && asked == 0, "calibration: no station through its own camera");
  for (std::size_t k = 0; k < live.size(); ++k) check(!live.corrector().rec(static_cast<int>(k)).own_camera, "calibration: matched through the settings");
  // a restore again counts its own (the count does not add up across restores)
  check(keeper_run(root, "map-cal", old_mast_lines(), &l2, 1), "calibration: one station on the old mast");
  LoadedMap l3;
  check(load_map(root, "map-cal", 64, &l3, &why) && l3.info.other_mounts.size() == 1, "calibration: the old mast is an other mount");
  LiveCorrector twice(hook_config(new_head(), &asked), MapConfig());
  check(twice.restore(l3, root + "/map-cal") && twice.stats().own_camera_stations == 1, "restore: one through its own camera");
  LiveCorrector again(hook_config(new_head(), &asked), MapConfig());
  check(again.restore(l3, root + "/map-cal"), "restore: again");
  check(again.restore(l3, root + "/map-cal") && again.stats().own_camera_stations == 1, "restore: a second restore counts its own, not the sum",
        static_cast<double>(again.stats().own_camera_stations), 1);
  // a run that makes no station adds no mount
  check(keeper_run(root, "map-cal", old_mast_lines(), &l1, 0), "no stations: a run on the old mast saved");
  LoadedMap l4;
  check(load_map(root, "map-cal", 64, &l4, &why) && l4.info.other_mounts.empty(), "no stations: no other mount added");
  remove_tree(root);
}

// An old-mast map continued on the new head by a roverslam that wrote no per-station lines (before this change, or an older build saving a mixed
// map again): the stations stamped after the head change are taken as of the settings' head (the new-head hint), and the keeper writes it.
void new_head_hint() {
  RevisionInfo r = base_info();
  r.mount = old_mast_lines();
  r.stations[0].stamp_wall_ns = kNewHeadFromWallNs - 1000;
  r.stations[1].stamp_wall_ns = kNewHeadFromWallNs + 1000;
  r.stations[2].stamp_wall_ns = kNewHeadFromWallNs + 2000;
  std::size_t hinted = 0;
  std::vector<MountLines> m = station_mounts(r, r.mount, new_head(), &hinted);
  check(hinted == 2 && m[0] == old_mast_lines() && m[1] == new_head() && m[2] == new_head(), "hint: the two stations after the head change are the new head's",
        static_cast<double>(hinted), 2);
  m = station_mounts(r, r.mount, old_mast_lines(), &hinted);
  check(hinted == 0 && m[2] == old_mast_lines(), "hint: none when the settings are the old mast");
  m = station_mounts(r, r.mount, MountLines(), &hinted);
  check(hinted == 0, "hint: none with no settings");
  RevisionInfo said = r;
  said.stations[0].mount_id = mount_id_for(&said, old_mast_lines());
  said.stations[1].mount_id = mount_id_for(&said, new_head());
  m = station_mounts(said, said.mount, new_head(), &hinted);
  check(hinted == 0 && m[1] == new_head() && m[2] == old_mast_lines(), "hint: none for a map that says its stations' mounts");
  RevisionInfo head = r;
  head.mount = new_head();
  m = station_mounts(head, head.mount, calibrated(), &hinted);
  check(hinted == 0, "hint: none for a map whose own mount is the new head");

  // the keeper writes it: the old-mast map (its own lines) with a station after the change, continued on the new head
  const std::string root = temp_root();
  std::string why;
  check(keeper_run(root, "map-h", old_mast_lines(), nullptr, 2), "hint: an old-mast map of two stations (stamped now, after the change)");
  LoadedMap l1;
  check(load_map(root, "map-h", 64, &l1, &why) && l1.info.other_mounts.empty(), "hint: it says no station's mount");
  check(keeper_run(root, "map-h", new_head(), &l1, 1), "hint: continued on the new head");
  LoadedMap l2;
  check(load_map(root, "map-h", 64, &l2, &why) && l2.info.stations.size() == 3 && l2.info.other_mounts.size() == 1, "hint: written as an other mount");
  if (l2.info.stations.size() == 3)
    for (const StationRow& s : l2.info.stations) check(s.mount_id == 1, "hint: every station after the change the new head's");
  remove_tree(root);
}

// The camera each keyframe of a loaded map is answered with (loaded_keyframes.hpp): the settings' for a station of the settings' head (calibrated
// or not), its own head's for another, none for a mount the map does not tell.
void loaded_cameras() {
  rover_conf::Conf conf = rover_conf::defaults();
  apply_mount_lines(&conf, calibrated());
  RevisionInfo r = base_info();
  r.mount = old_mast_lines();
  r.stations[1].mount_id = mount_id_for(&r, new_head());
  r.stations[2].mount_id = kMountUnknown;
  for (std::uint32_t k = 0; k < 4; ++k) {
    KeyframeRow kf;
    kf.id = 100 + k;
    kf.station_id = k < 3 ? 10 + k : 0xFFFFFFFFu;  // (the last: a single view)
    kf.pan_deg = 90;
    kf.x = k;
    kf.capture_wall_ns = 5000 + k;
    r.keyframes.push_back(kf);
  }
  LoadedKeyframes l = loaded_keyframes(r, conf);
  check(l.keyframes.size() == 4 && l.cameras.size() == 1, "loaded: every keyframe, and one other camera", static_cast<double>(l.cameras.size()), 1);
  if (l.keyframes.size() == 4 && l.cameras.size() == 1) {
    check(l.keyframes[0].camera == 1 && std::fabs(l.cameras[0].mount_height_m - 0.165f) < 1e-6 && std::fabs(l.cameras[0].mount_x_m - 0.130f) < 1e-6,
          "loaded: the old mast's station says the old mast's camera", l.cameras[0].mount_height_m, 0.165);
    check(l.keyframes[1].camera == 0, "loaded: the settings' head, calibrated since: the settings' camera", l.keyframes[1].camera, 0);
    check(l.keyframes[2].camera == kNoCamera, "loaded: a mount the map does not tell: no camera", l.keyframes[2].camera, kNoCamera);
    check(l.keyframes[3].camera == kNoCamera, "loaded: a single view on a map of more heads than one: no camera", l.keyframes[3].camera, kNoCamera);
    check(l.keyframes[1].id == 101 && l.keyframes[1].station_id == 11 && l.keyframes[1].x == 1 && l.keyframes[1].capture_wall_ns == 5001 &&
              std::fabs(l.keyframes[1].pan_rad - 1.5707964f) < 1e-6, "loaded: the row's own numbers");
  }
  r.stations[1].mount_id = r.stations[2].mount_id = 0;
  r.other_mounts.clear();
  r.mount.clear();
  r.saved_wall_ns = kNewHeadFromWallNs - 5;  // (a map saved before the head, with no mount lines: the old mast's)
  l = loaded_keyframes(r, conf);
  check(l.cameras.size() == 1 && l.keyframes[2].camera == 1 && l.keyframes[3].camera == 1, "loaded: an old map of one head: the old mast's camera, the single view's too");
  r.mount = new_head();
  l = loaded_keyframes(r, conf);
  check(l.cameras.empty() && l.keyframes[0].camera == 0 && l.keyframes[3].camera == 0, "loaded: a map of the settings' head: the run's camera");
  const CameraMsg own = camera_msg(conf, core_config_from(conf));
  check(own.width == 648 && own.height == 486 && own.cx == 324 && own.cy == 243 && own.fx > 0, "the run's camera from the settings");
}

}  // namespace

int main() {
  round_trip();
  old_format();
  continue_on_another_mount();
  calibration_change();
  new_head_hint();
  loaded_cameras();
  if (failures != 0) {
    std::fprintf(stderr, "test_station_mounts: %d failure(s)\n", failures);
    return 1;
  }
  std::puts("test_station_mounts: ok");
  return 0;
}
