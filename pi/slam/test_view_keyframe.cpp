// Host test of mapping while a person drives (rover-bot#46, pi/slam/view_keyframe.hpp, hand_drive.hpp, Keeper::on_view):
//   * the keyframe rule on scripted drives: rest makes none; a slow drive makes one every 0.5 m (never two within 2 s); a drive too fast for a sharp
//     frame makes none until the rover slows or stops; a stop of a second where the view is new makes one and a stop where it is not makes none;
//     a turn and a head pan of 30 degrees each make one; a wide sweep makes none (it is a station's); nothing while a run is on, and nothing in the
//     grace after one; a station is the reference for the next view;
//   * the same rule on the real poses of a recording (odom.csv and the pan in events.bin) of ~/rover-data/recordings, when there is one: the rate bound
//     and the spacing hold on a real drive (skipped, said so, when the recording is not on this machine);
//   * the episode (hand_drive.hpp): begins on motion, says so in a note, begins and ends the recorder's recording through the observer, ends on idle and
//     when a run begins;
//   * the keeper keeps a view as it keeps a station's keyframe (the JPEG as it came, announced with the sentinel station id), commits on the pause;
//   * a station begun right after a view takes its sharpest pan-0 frame even when the view has kept it (rover-bot#327);
//   * the cost of the rule per pose and per State, measured here (`--bench` prints it).
#include <ftw.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "hand_drive.hpp"
#include "map_dir.hpp"
#include "station_keeper.hpp"
#include "view_keyframe.hpp"

namespace {

using namespace rover::slam;

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

constexpr std::int64_t kS = 1000000000;
constexpr double kDeg = 3.14159265358979323846 / 180.0;

ViewConfig cfg() {
  ViewConfig c;
  c.enabled = true;
  c.grace_s = 0.5;
  return c;
}

// A scripted drive: poses at 15 Hz and States at 20 Hz, from a function of time.
struct Drive {
  double x = 0, y = 0, h = 0, pan = 0;  // the state now
  double v = 0, w = 0, pan_rate = 0;    // what moves it
  std::int64_t t = 10 * kS;
  ViewKeyframer* k;
  std::vector<ViewRequest> got;
  std::int64_t next_pose = 0, next_state = 0;
  explicit Drive(ViewKeyframer* kk) : k(kk) {
    next_pose = next_state = t;
  }
  void run(double seconds) {
    const std::int64_t end = t + static_cast<std::int64_t>(seconds * 1e9);
    while (t < end) {
      if (t >= next_state) {
        k->on_state(t, true, pan);
        next_state += 50000000;
      }
      if (t >= next_pose) {
        PoseIn p;
        p.t_ns = t;
        p.valid = true;
        p.x = x;
        p.y = y;
        p.heading = h;
        p.v = v;
        p.w = w;
        p.driven = v != 0 || w != 0;
        k->on_pose(p);
        if (const ViewRequest* r = k->pending()) {
          got.push_back(*r);
          k->clear_pending();
        }
        next_pose += 66666667;
      }
      const double dt = 0.005;
      x += v * std::cos(h) * dt;
      y += v * std::sin(h) * dt;
      h += w * dt;
      pan += pan_rate * dt;
      t += 5000000;
    }
  }
  void stop() { v = w = pan_rate = 0; }
};

void rest_makes_none() {
  ViewKeyframer k(cfg());
  Drive d(&k);
  d.run(30);
  check(d.got.empty(), "a rover at rest makes no view keyframe", static_cast<double>(d.got.size()), 0);
}

void slow_drive_every_half_metre() {
  ViewKeyframer k(cfg());
  Drive d(&k);
  d.run(1);
  d.v = 0.08;  // under the sharp limit, 0.5 m takes 6.25 s
  d.run(26);   // 2.08 m
  d.stop();
  check(d.got.size() >= 3 && d.got.size() <= 5, "a slow drive of 2 m makes a keyframe about every 0.5 m", static_cast<double>(d.got.size()), 4);
  for (std::size_t i = 1; i < d.got.size(); ++i) {
    check(d.got[i].t_ns - d.got[i - 1].t_ns >= 2 * kS, "two keyframes are at least 2 s apart");
    const double dist = std::hypot(d.got[i].x - d.got[i - 1].x, d.got[i].y - d.got[i - 1].y);
    check(dist >= 0.45 && dist <= 0.6, "a keyframe every 0.5 m of travel", dist, 0.5);
  }
  check(d.got.empty() || std::strcmp(d.got[0].why, "moving") == 0, "the reason is moving");
}

void fast_drive_waits_for_a_sharp_frame() {
  ViewKeyframer k(cfg());
  Drive d(&k);
  d.run(1);
  d.v = 0.2;  // over the speed a frame is sharp at: the rule waits
  d.run(5);   // 1 m
  check(d.got.empty(), "a drive too fast for a sharp frame makes no keyframe", static_cast<double>(d.got.size()), 0);
  check(k.stats().blurred_waits > 0, "and counts the waits");
  d.stop();
  d.run(0.5);  // at rest at once: the first sharp frame
  check(d.got.size() == 1, "the first sharp frame after the drive makes it", static_cast<double>(d.got.size()), 1);
  d.run(5);
  check(d.got.size() == 1, "and a rest after that makes no other", static_cast<double>(d.got.size()), 1);
}

void a_stop_needs_a_new_view() {
  ViewKeyframer k(cfg());
  Drive d(&k);
  d.run(1);
  d.v = 0.08;
  d.run(2.5);  // 0.2 m: past the stop rule's 0.15 m, under the drive rule's 0.5 m
  d.stop();
  d.run(0.6);
  check(d.got.empty(), "a stop of under a second makes none", static_cast<double>(d.got.size()), 0);
  d.run(1.0);
  check(d.got.size() == 1 && std::strcmp(d.got[0].why, "stopped") == 0, "a stop of a second where the view is new makes one", static_cast<double>(d.got.size()), 1);
  d.run(20);
  check(d.got.size() == 1, "waiting there makes no other", static_cast<double>(d.got.size()), 1);
  d.v = 0.08;
  d.run(1.0);  // 8 cm: the view is not new
  d.stop();
  d.run(3);
  check(d.got.size() == 1, "a stop 8 cm on is not a new view", static_cast<double>(d.got.size()), 1);
}

void turn_and_pan() {
  ViewKeyframer k(cfg());
  Drive d(&k);
  d.run(1);
  d.w = 15 * kDeg;  // 15 deg/s: under the turn limit (20)
  d.run(3);         // 45 degrees
  d.stop();
  d.run(1.5);
  check(d.got.size() == 1 && std::strcmp(d.got[0].why, "turned") == 0, "a turn of 30 degrees makes one", static_cast<double>(d.got.size()), 1);
  // the person pans the head 40 degrees and lets it rest
  d.pan_rate = 15;
  d.run(2.7);
  d.stop();
  d.run(2.5);
  check(d.got.size() == 2, "a head panned 30 degrees and held makes one", static_cast<double>(d.got.size()), 2);
  if (d.got.size() == 2) check(std::fabs(d.got[1].pan_deg - 30.0) < 4.0, "its pan is the pan at its frame (30 degrees on, the rule's threshold)", d.got[1].pan_deg, 30.0);
  d.run(10);
  check(d.got.size() == 2, "the head held there makes no other", static_cast<double>(d.got.size()), 2);
}

void a_sweep_is_a_stations() {
  ViewKeyframer k(cfg());
  Drive d(&k);
  d.run(1.5);
  // +-70 degrees at 62.5 deg/s, as the explorer's and the person's wide sweep: the pan is never sharp while it moves, and the span holds the rule back
  d.pan_rate = -62.5;
  d.run(70.0 / 62.5);
  d.pan_rate = 62.5;
  d.run(140.0 / 62.5);
  d.pan_rate = -62.5;
  d.run(70.0 / 62.5);
  d.stop();
  d.run(3);
  check(d.got.empty(), "a wide sweep at a stop makes no view keyframe (the station detector's)", static_cast<double>(d.got.size()), 0);
}

void runs_and_the_grace() {
  ViewKeyframer k(cfg());
  Drive d(&k);
  d.run(1);
  k.set_free(false);
  d.v = 0.08;
  d.run(20);
  check(d.got.empty(), "no view keyframe while a run is on", static_cast<double>(d.got.size()), 0);
  k.set_free(true);
  d.run(0.4);  // the grace (0.5 s here)
  check(d.got.empty(), "nor in the grace after a run");
  d.stop();
  d.run(3);
  check(d.got.empty(), "the pose where the run left off is the reference: no view of a place the run kept", static_cast<double>(d.got.size()), 0);
}

void a_station_is_the_reference() {
  ViewKeyframer k(cfg());
  Drive d(&k);
  d.run(1);
  d.v = 0.08;
  d.run(5);  // 0.4 m
  PoseIn p;
  p.t_ns = d.t;
  p.valid = true;
  p.x = d.x;
  p.y = d.y;
  p.heading = d.h;
  k.note_station(p);
  d.run(3);  // another 0.24 m: 0.24 from the station, over 0.5 m from the start
  check(d.got.empty(), "a station is where the next view is measured from", static_cast<double>(d.got.size()), 0);
  check(k.stations_seen() == 1, "and is counted");
}

void idle_after_views() {
  ViewKeyframer k(cfg());
  Drive d(&k);
  d.run(1);
  d.v = 0.08;
  d.run(8);
  d.stop();
  check(!k.take_idle(), "no pause yet");
  d.run(6);
  check(k.take_idle(), "a pause after views says so, once");
  check(!k.take_idle(), "once");
}

void gap_bound_on_a_zigzag() {
  ViewConfig c = cfg();
  c.d_m = 0.1;
  c.a_rad = 5 * kDeg;
  ViewKeyframer k(c);
  Drive d(&k);
  d.run(1);
  for (int i = 0; i < 20; ++i) {
    d.v = 0.08;
    d.w = (i % 2 ? 1 : -1) * 10 * kDeg;
    d.run(1.0);
  }
  check(d.got.size() >= 5, "a zigzag makes keyframes", static_cast<double>(d.got.size()), 5);
  for (std::size_t i = 1; i < d.got.size(); ++i) check(d.got[i].t_ns - d.got[i - 1].t_ns >= 2 * kS, "never two within the gap");
}

// A fake recorder that counts what the observer is told.
struct Rec : RunObserver {
  int begins = 0, ends = 0, hand_begins = 0;
  std::string last_text, last_name;
  std::string run_begin(const RunBegin& b, std::string*) override {
    ++begins;
    if (b.hand) ++hand_begins;
    return "/tmp/fake-run";
  }
  void run_end(const RunEnd& e) override {
    ++ends;
    last_text = e.text;
    last_name = e.end_name;
  }
};

void the_episode() {
  Rec rec;
  HandDriveConfig hc;
  hc.idle_s = 5;
  HandDrive h(hc);
  h.set_inner(&rec);
  HandDriveIn in;
  in.now_ns = 100 * kS;
  in.free = true;
  h.step(in);
  check(!h.active() && h.note()[0] == '\0', "at rest: no episode, no note");
  in.last_motion_ns = in.now_ns;
  h.step(in);
  check(h.active() && rec.hand_begins == 1, "motion with no run begins an episode and the recording", h.active(), 1);
  check(std::strstr(h.note(), "mapping (driven by hand)") != nullptr, "the note says so");
  in.kept = 3;
  in.tiles = 31;
  in.path_m = 2.7;
  in.now_ns += kS;
  in.last_motion_ns = in.now_ns;
  h.step(in);
  check(std::strstr(h.note(), "3 keyframes, 31 tiles, 2.7 m") != nullptr, "the note carries the counts");
  in.now_ns += 4 * kS;
  h.step(in);
  check(h.active(), "still going 4 s after the last motion");
  in.now_ns += 2 * kS;
  h.step(in);
  check(!h.active() && rec.ends == 1 && rec.last_name == "hand_drive" && h.note()[0] == '\0', "idle ends it, and the recording", rec.ends, 1);
  // a run begins in the middle of an episode
  in.now_ns += kS;
  in.last_motion_ns = in.now_ns;
  h.step(in);
  check(h.active() && rec.hand_begins == 2, "a second episode");
  RunBegin rb;
  rb.boot_ns = in.now_ns;
  std::string note;
  h.run_begin(rb, &note);
  check(!h.active() && rec.ends == 2 && rec.begins == 3, "a run's begin ends the episode first, then passes on", rec.ends, 2);
  // not while a run is on
  in.free = false;
  in.now_ns += kS;
  in.last_motion_ns = in.now_ns;
  h.step(in);
  check(!h.active(), "no episode while a run is on");
}

// ---- the keeper ----
struct NoDecoder : GreyDecoder {
  bool decode_half_grey(const unsigned char*, std::size_t, unsigned char*, std::size_t, int*, int*) override { return false; }
};
struct NoDescriber : KeyframeDescriber {
  bool describe(const unsigned char*, int, int, FeatureSet*) override { return false; }
};

int rm_cb(const char* p, const struct stat*, int, struct FTW*) { return ::remove(p); }

void the_keeper() {
  const char* tmp = std::getenv("TMPDIR");
  const std::string t = std::string(tmp != nullptr ? tmp : "/tmp") + "/rover-view-XXXXXX";
  std::vector<char> b(t.begin(), t.end());
  b.push_back('\0');
  if (mkdtemp(b.data()) == nullptr) {
    check(false, "mkdtemp");
    return;
  }
  const std::string root = b.data();
  {
    NoDecoder dec;
    NoDescriber desc;
    SpscRing<KeyFrameSlot> frames(4);
    SpscRing<KeepMsg> out(16);
    KeeperConfig kc;
    kc.root = root;
    kc.map_id = "map-view-test";
    Keeper keeper(kc, &dec, &desc, &frames, &out);
    std::string err;
    check(keeper.start(nullptr, &err), "the keeper opens its directory");
    // two frames: one at 5.0 s, one at 5.1 s
    for (int i = 0; i < 2; ++i) {
      KeyFrameSlot* s = frames.claim();
      s->sensor_boot_ns = 5 * kS + i * 100000000LL;
      s->arrival_ns = s->sensor_boot_ns;
      s->index = static_cast<std::uint64_t>(i);
      s->sharpness = 10;
      s->size = 64;
      for (int k = 0; k < 64; ++k) s->data[k] = static_cast<unsigned char>(i * 100 + k);
      frames.publish();
    }
    Mapper mapper{MapConfig()};
    PoseIn last;
    ViewRequest v;
    v.t_ns = 5 * kS + 90000000LL;
    v.x = 1.25;
    v.y = -0.5;
    v.heading = 0.3;
    v.pan_deg = 20;
    v.why = "moving";
    keeper.on_view(v, mapper, last, false);
    check(keeper.stats().views == 1, "the keeper keeps a view", static_cast<double>(keeper.stats().views), 1);
    const KeepMsg* m = out.front();
    check(m != nullptr && m->kind == KeepMsg::kKeyframe, "and announces it as a keyframe");
    if (m != nullptr) {
      check(m->kf_station == kViewStation, "with the sentinel station id", m->kf_station, kViewStation);
      check(std::fabs(static_cast<double>(m->x) - 1.25) < 1e-6 && std::fabs(static_cast<double>(m->pan_rad) - 20 * kDeg) < 1e-5, "its pose and pan are the request's");
    }
    // the JPEG on disk is the second frame's bytes (the nearer to the request), as the camera sent it
    char path[512];
    std::snprintf(path, sizeof path, "%s/map-view-test/objects/kf-%06u.jpg", root.c_str(), 0u);
    std::FILE* f = std::fopen(path, "rb");
    check(f != nullptr, "the JPEG is in the objects directory");
    if (f != nullptr) {
      unsigned char buf[64];
      const std::size_t n = std::fread(buf, 1, sizeof buf, f);
      std::fclose(f);
      check(n == 64 && buf[0] == 100 && buf[63] == 163, "and is the nearer frame's bytes, unchanged", buf[0], 100);
    }
    check(keeper.stats().view_commits == 1, "the first view commits the map", static_cast<double>(keeper.stats().view_commits), 1);
    keeper.on_view(v, mapper, last, false);  // (the same frame again: a second keyframe, 10 s have not passed: no new commit)
    check(keeper.stats().views == 2 && keeper.stats().view_commits == 1, "a second view within 10 s does not commit", static_cast<double>(keeper.stats().view_commits), 1);
    keeper.on_view_idle(mapper, last, false);
    check(keeper.stats().view_commits == 2, "the pause commits what is not committed", static_cast<double>(keeper.stats().view_commits), 2);
    keeper.on_view_idle(mapper, last, false);
    check(keeper.stats().view_commits == 2, "and only once");
    // no frame near the request: counted, nothing kept
    v.t_ns = 50 * kS;
    keeper.on_view(v, mapper, last, false);
    check(keeper.stats().views == 2 && keeper.stats().views_no_frame == 1, "no frame in the history: none kept, counted", static_cast<double>(keeper.stats().views_no_frame), 1);
    // the saved map lists the views and loads
    LoadedMap lm;
    std::string why;
    const bool ok = load_map(root, "map-view-test", 64, &lm, &why);
    check(ok, "the committed map loads with the view keyframes in it", ok, 1);
    if (ok) check(lm.info.keyframes.size() == 2 && lm.info.keyframes[0].station_id == kViewStation, "its manifest lists the views", static_cast<double>(lm.info.keyframes.size()), 2);
  }
  nftw(root.c_str(), rm_cb, 16, FTW_DEPTH | FTW_PHYS);
}

// ---- a view, then a station right after it (rover-bot#327) ----
struct FlatDecoder : NoDecoder {
  bool decode_full_grey(const unsigned char*, std::size_t, unsigned char* out, std::size_t cap, int* w, int* h) override {
    if (cap < 64) return false;
    std::memset(out, 128, 64);
    *w = *h = 8;
    return true;
  }
};
struct NoCorners : KeyframeDescriber {
  bool describe(const unsigned char*, int width, int height, FeatureSet* out) override {
    out->width = width;
    out->height = height;
    return true;
  }
};

// A view keyframe at a stop, then a station begun there: its pan-0 keyframe is the sharpest frame at pan 0, also when a view has
// kept that frame already. The two keyframes then have one boot_ns (and one picture), one of them a view's and one a station's.
void a_station_after_a_view_takes_its_sharpest_frame() {
  const char* tmp = std::getenv("TMPDIR");
  const std::string t = std::string(tmp != nullptr ? tmp : "/tmp") + "/rover-view-station-XXXXXX";
  std::vector<char> b(t.begin(), t.end());
  b.push_back('\0');
  if (mkdtemp(b.data()) == nullptr) {
    check(false, "mkdtemp");
    return;
  }
  const std::string root = b.data();
  {
    FlatDecoder dec;
    NoCorners desc;
    SpscRing<KeyFrameSlot> frames(8);
    SpscRing<KeepMsg> out(16);
    KeeperConfig kc;
    kc.root = root;
    kc.map_id = "map-view-station";
    Keeper keeper(kc, &dec, &desc, &frames, &out);
    std::string err;
    check(keeper.start(nullptr, &err), "the keeper opens its directory");
    const auto frame = [&](std::int64_t at, float sharpness) {
      KeyFrameSlot* s = frames.claim();
      s->sensor_boot_ns = s->arrival_ns = at;
      s->index = static_cast<std::uint64_t>(at / 1000000);
      s->sharpness = sharpness;
      s->size = 64;
      std::memset(s->data, static_cast<int>(sharpness), 64);
      frames.publish();
    };
    frame(5 * kS, 20);  // the rover stands, the head ahead: the sharpest frame
    Mapper mapper{MapConfig()};
    PoseIn last;
    ViewRequest v;
    v.t_ns = 5 * kS;
    v.why = "stopped";
    keeper.on_view(v, mapper, last, false);
    check(keeper.stats().views == 1, "the view keeps the frame", static_cast<double>(keeper.stats().views), 1);

    // the station's sweep starts 0.1 s on: ahead, out to +70, across to -70, back ahead; then a blurrier frame at pan 0
    Station st;
    st.t_stop_ns = 5 * kS - kS / 2;
    const auto sample = [&](int pan) {
      st.sweep[st.n_sweep].t_ns = 5 * kS + kS / 10 + static_cast<std::int64_t>(st.n_sweep) * (kS / 10);
      st.sweep[st.n_sweep].pan_deg = static_cast<float>(pan);
      ++st.n_sweep;
    };
    for (int p = 0; p <= 70; p += 7) sample(p);
    for (int p = 63; p >= -70; p -= 7) sample(p);
    for (int p = -63; p <= 0; p += 7) sample(p);
    st.pan_min_deg = -70;
    st.pan_max_deg = 70;
    st.t_end_ns = st.sweep[st.n_sweep - 1].t_ns;
    frame(st.t_end_ns, 10);
    keeper.on_station(st, mapper, last, false);
    check(keeper.stats().keyframes == 1, "the station has its pan-0 keyframe", static_cast<double>(keeper.stats().keyframes), 1);

    KeyframeRow view, station;
    std::int64_t view_ns = 0, station_ns = 0;
    FeatureSet fv, fs;
    const std::string objects = root + "/map-view-station/objects/";
    const bool read = read_keyframe_object(objects + "kf-000000.rvkf", &view, &view_ns, &fv) && read_keyframe_object(objects + "kf-000001.rvkf", &station, &station_ns, &fs);
    check(read, "both keyframes are on disk");
    if (read) {
      check(view.station_id == kViewStation && station.station_id == st.id, "one is the view's, one the station's", station.station_id, st.id);
      check(std::fabs(station.pan_deg) < 1e-6, "the station's is at pan 0", station.pan_deg, 0);
      check(station_ns == view_ns && view_ns == 5 * kS, "the station takes the sharpest frame, which the view has too, not the blurrier one",
            static_cast<double>(station_ns), static_cast<double>(view_ns));
    }
  }
  nftw(root.c_str(), rm_cb, 16, FTW_DEPTH | FTW_PHYS);
}

// ---- the real poses of a recording ----
// odom.csv's columns by name; the pan from events.bin is not needed for the rate and spacing bounds (the pan is held at 0 here).
bool read_odom(const std::string& path, std::vector<PoseIn>* out) {
  std::FILE* f = std::fopen(path.c_str(), "r");
  if (f == nullptr) return false;
  char line[2048];
  if (std::fgets(line, sizeof line, f) == nullptr) {
    std::fclose(f);
    return false;
  }
  while (std::fgets(line, sizeof line, f) != nullptr) {
    long long t = 0;
    double v[40];
    int n = 0;
    char* p = line;
    t = std::strtoll(p, &p, 10);
    while (*p == ',' && n < 40) v[n++] = std::strtod(p + 1, &p);
    if (n < 33) continue;
    PoseIn q;
    q.t_ns = t;
    q.valid = true;
    q.x = v[2] / 1000.0;      // x_mm is column 3: after t_ns, index, dt_ms
    q.y = v[3] / 1000.0;
    q.heading = v[4] * kDeg;
    q.v = v[9];
    q.w = v[10] * kDeg;
    q.flags = static_cast<std::uint32_t>(v[24]);
    q.driven = v[28] != 0;
    out->push_back(q);
  }
  std::fclose(f);
  return !out->empty();
}

void real_poses(const char* dir) {
  std::vector<PoseIn> poses;
  if (!read_odom(std::string(dir) + "/odom.csv", &poses)) {
    std::printf("view keyframe: no recording at %s: the real-pose check is skipped\n", dir);
    return;
  }
  ViewConfig c = ViewConfig();
  c.enabled = true;
  ViewKeyframer k(c);
  std::size_t views = 0;
  std::int64_t prev = -1;
  for (const PoseIn& p : poses) {
    k.on_state(p.t_ns, true, 0.0);
    k.on_pose(p);
    if (const ViewRequest* r = k.pending()) {
      ++views;
      if (prev >= 0) check(r->t_ns - prev >= 2 * kS, "real drive: never two views within 2 s");
      prev = r->t_ns;
      k.clear_pending();
    }
  }
  const double span = static_cast<double>(poses.back().t_ns - poses.front().t_ns) * 1e-9;
  std::printf("view keyframe: real poses of %s: %zu poses over %.0f s, path %.1f m, %zu view keyframes (moving %llu, turned %llu, stopped %llu, blurred waits %llu)\n", dir,
              poses.size(), span, k.path_m(), views, static_cast<unsigned long long>(k.stats().moving), static_cast<unsigned long long>(k.stats().turned),
              static_cast<unsigned long long>(k.stats().stopped), static_cast<unsigned long long>(k.stats().blurred_waits));
  check(static_cast<double>(views) <= span / 2.0 + 1, "real drive: at most one view every 2 s", static_cast<double>(views), span / 2.0);
}

void bench() {
  ViewKeyframer k(cfg());
  PoseIn p;
  p.valid = true;
  p.v = 0.05;
  const int n = 2000000;
  std::int64_t sink = 0;
  const auto t0 = std::chrono::steady_clock::now();
  for (int i = 0; i < n; ++i) {
    p.t_ns = 20 * kS + static_cast<std::int64_t>(i) * 15000000;
    p.x = 1e-5 * i;
    k.on_state(p.t_ns, true, std::sin(i * 0.001) * 20);
    k.on_pose(p);
    if (k.pending() != nullptr) {
      ++sink;
      k.clear_pending();
    }
  }
  const auto t1 = std::chrono::steady_clock::now();
  std::printf("view keyframe: cost %.0f ns per (State + pose) on this host (%lld views of %d)\n",
              static_cast<double>(std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count()) / n, static_cast<long long>(sink), n);
}

}  // namespace

int main(int argc, char** argv) {
  rest_makes_none();
  slow_drive_every_half_metre();
  fast_drive_waits_for_a_sharp_frame();
  a_stop_needs_a_new_view();
  turn_and_pan();
  a_sweep_is_a_stations();
  runs_and_the_grace();
  a_station_is_the_reference();
  idle_after_views();
  gap_bound_on_a_zigzag();
  the_episode();
  the_keeper();
  a_station_after_a_view_takes_its_sharpest_frame();
  const char* home = std::getenv("HOME");
  const char* rec = std::getenv("ROVER_REAL_RECORDING");
  const std::string dir = rec != nullptr ? rec : std::string(home != nullptr ? home : "") + "/rover-data/recordings/20261210-190244";
  real_poses(dir.c_str());
  for (int i = 1; i < argc; ++i)
    if (std::strcmp(argv[i], "--bench") == 0) bench();
  if (failures == 0) std::printf("view keyframe: ok\n");
  return failures == 0 ? 0 : 1;
}
