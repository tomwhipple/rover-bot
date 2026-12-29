// Host test of a map that survives a power cut (rover-bot#198; start_rule.hpp, station_keeper.hpp's saves, home_fix.hpp's start window, the
// rest record's frame check in rest_check.hpp). No OpenCV: the corner features are a fake describer's (a fixed scene of 80 corners whose
// descriptors are unique, seen turned by 40 pixels when the frame says the rover was turned), so the verdicts are the real rule's on known input.
//
//   the plan            each row of start_rule.hpp's table, and the words of a new map (which check could not be made)
//   the saves           a revision every 30 s while moving with a changed map; nothing more while a run is on; the settle save (a revision
//                       and its rest record) once the rover has stood 3 s after a move; nothing of an unverified pose
//   power cut, verified      the next start (no clean shutdown, the Pi rebooted: the tight bound) continues, after_cut, when the view agrees
//   power cut, not verified  the same with the rover turned: the views differ, and the start ends the map for a new one (new_on_differ)
//   home marker         a view that differs waits for the home window; a fix of the window (the marker found, its point read) ends it as
//                       measured; the fixer's start window places the rover whatever the saved pose was, where the normal gate refuses it
//   torn writes         a cut between the rest record's two files leaves no record (not a wrong one); a cut in mid-revision leaves the
//                       previous revision whole, and its rest record still checks; a revision committed without its rest record is a new
//                       map that says why (or the home check, on a home map)
#include <ftw.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "home_fix.hpp"
#include "rest_check.hpp"
#include "start_rule.hpp"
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

bool has(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }

constexpr std::int64_t kS = 1000000000LL;
constexpr std::int64_t kMs = 1000000LL;

std::string temp_root() {
  const char* base = std::getenv("TMPDIR");
  if (base == nullptr || *base == '\0') base = "/tmp";
  std::string t = std::string(base) + "/rover-powercut-XXXXXX";
  std::vector<char> buf(t.begin(), t.end());
  buf.push_back('\0');
  if (mkdtemp(buf.data()) == nullptr) std::exit(1);
  return buf.data();
}

int rm_cb(const char* p, const struct stat*, int, struct FTW*) { return ::remove(p); }
void rm_tree(const std::string& root) { nftw(root.c_str(), rm_cb, 16, FTW_DEPTH | FTW_PHYS); }

bool write_file(const std::string& path, const std::string& bytes) {
  std::FILE* f = std::fopen(path.c_str(), "wb");
  if (f == nullptr) return false;
  const bool ok = std::fwrite(bytes.data(), 1, bytes.size(), f) == bytes.size();
  return std::fclose(f) == 0 && ok;
}

// ---- the plan (start_rule.hpp) ----
void the_plan() {
  StartFacts f;
  f.map_id = "map-a";
  f.clean = true;
  f.have_rest = true;
  StartPlan p = plan_verified_start(f);
  check(p.go_on && p.rest_check && !p.home_check && !p.after_cut && p.sd_pos_m == 0 && p.sd_heading_rad == 0, "clean, with a rest record: the view check, as before");
  f.have_rest = false;
  f.rest_why = "the map has no rest record";
  p = plan_verified_start(f);
  check(!p.go_on && p.why_new == "map map-a cannot be checked against the rover's view: the map has no rest record", "clean, no record, no marker: a new map, in the words of before");
  f.clean = false;
  f.have_rest = true;
  p = plan_verified_start(f);
  check(p.go_on && p.rest_check && !p.home_check && p.after_cut, "not closed cleanly, with a rest record for its newest revision: the view check");
  check(p.sd_pos_m == kCutSdPosM && p.sd_heading_rad == kCutSdHeadingRad, "... with the saved pose's sd raised", p.sd_pos_m, kCutSdPosM);
  f.have_rest = false;
  f.rest_why = "the rest record is for revision 3, not the saved revision 4";
  p = plan_verified_start(f);
  check(!p.go_on && has(p.why_new, "was not closed cleanly") && has(p.why_new, "revision 3, not the saved revision 4") && has(p.why_new, "not begun on the home marker"),
        "not closed cleanly, nothing to check with: a new map that says which checks could not be made");
  f.home_map = true;
  p = plan_verified_start(f);
  check(!p.go_on && has(p.why_new, "home marker's fix is off"), "a home map with the fix off: the same, and says the fix is off");
  f.home_fix_on = true;
  p = plan_verified_start(f);
  check(p.go_on && !p.rest_check && p.home_check && p.after_cut && has(p.checks, "home marker"), "a home map, no record: continued while the marker may place it");
  f.have_rest = true;
  p = plan_verified_start(f);
  check(p.go_on && p.rest_check && p.home_check, "a home map with a record: both checks");
  f.clean = true;
  p = plan_verified_start(f);
  check(p.go_on && p.rest_check && p.home_check && !p.after_cut && p.sd_pos_m == 0, "a clean home map: both, the pose's sd as saved");
}

// ---- where a continued map's start places the rover, and the sd the filter starts with (start_rule.hpp place_start) ----
void the_start_place() {
  StartPlan clean;
  StartWord none;
  const LastPose last{true, 1.5, -0.5, 0.3, 0.0, 0.0};  // (a manifest from before the sd was saved)
  StartPlace p = place_start(none, last, clean);
  check(p.x == 1.5 && p.y == -0.5 && p.heading == 0.3 && p.sd_pos_m == 0 && p.sd_heading_rad == 0, "a clean start: the saved pose, no start sd");
  StartFacts f;
  f.map_id = "map-a";
  f.have_rest = true;  // (not clean)
  const StartPlan cut = plan_verified_start(f);
  p = place_start(none, last, cut);
  check(p.x == 1.5 && p.sd_pos_m == kCutSdPosM && p.sd_heading_rad == kCutSdHeadingRad, "after a power cut: the saved pose, the cut's sd for the filter", p.sd_pos_m, kCutSdPosM);
  p = place_start(none, LastPose(), clean);
  check(p.x == 0 && p.y == 0 && p.heading == 0, "no saved pose: the origin");
  // The sd the instance before ended with is the start's (it was 0.01 m whatever that was: rover-bot#42), after a power cut under the cut's.
  const LastPose drifted{true, 1.5, -0.5, 0.3, 0.51, 0.1};
  p = place_start(none, drifted, clean);
  check(p.x == 1.5 && p.sd_pos_m == 0.51 && p.sd_heading_rad == 0.1, "a clean start: the saved pose with its saved sd", p.sd_pos_m, 0.51);
  p = place_start(none, drifted, cut);
  check(p.sd_pos_m == std::hypot(0.51, kCutSdPosM) && p.sd_heading_rad == std::hypot(0.1, kCutSdHeadingRad), "after a power cut: both", p.sd_pos_m, 0.52);
  StartWord home;
  home.at_home = true;
  p = place_start(home, drifted, clean);
  check(p.sd_pos_m == kAtHomeSdPosM && p.sd_heading_rad == kAtHomeSdHeadingRad, "load --at-home: the operator's word replaces the saved sd", p.sd_pos_m, kAtHomeSdPosM);
  p = place_start(home, last, cut);
  check(p.x == 0 && p.y == 0 && p.heading == 0 && p.sd_pos_m == kAtHomeSdPosM && p.sd_heading_rad == kAtHomeSdHeadingRad, "load --at-home: the origin, a hand placement's sd");
  StartWord join;
  join.carried = true;
  join.x = 0.72;
  join.y = 0.5;
  join.heading = 1.4;
  join.sd_m = 0.28;
  join.sd_rad = 0.05;
  p = place_start(join, last, clean);
  check(p.x == 0.72 && p.y == 0.5 && p.heading == 1.4 && p.sd_pos_m == 0.28 && p.sd_heading_rad == 0.05, "a join's carried pose: its place and its sd", p.sd_pos_m, 0.28);
  // the shutdown stats' map_start: a carried start is verified from the start (it was labelled "continued (MAP_UNVERIFIED)" before)
  check(map_start_label(false, none, false) == "new", "a new map");
  check(map_start_label(true, join, false) == "continued, pose verified by the join", "a join's carried start", 0, 0);
  check(map_start_label(true, home, false) == "continued, pose verified by the operator (on the home marker)", "an at-home start");
  check(map_start_label(true, none, true) == "continued (MAP_UNVERIFIED)", "a continued map nothing checked");
  check(map_start_label(true, none, false) == "continued, pose verified after the start", "a continued map the view check (or a home fix, or the operator) verified");
}

// ---- a keeper with fake frames ----
struct FakeDecoder : GreyDecoder {
  bool decode_half_grey(const unsigned char*, std::size_t, unsigned char*, std::size_t, int*, int*) override { return false; }
  bool decode_full_grey(const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap, int* w, int* h) override {
    if (n == 0 || cap < 648u * 486u) return false;
    out[0] = jpeg[0];
    *w = 648;
    *h = 486;
    return true;
  }
};
// The lab as the camera sees it: 80 corners with unique descriptors. A frame whose first byte is 1 was taken with the rover turned: every corner
// 40 pixels across (about 3.6 degrees at the camera's focal length): the consensus forms, and it is past the tight bound's 0.8 degree.
struct FakeDescriber : KeyframeDescriber {
  bool describe(const unsigned char* grey, int w, int h, FeatureSet* out) override {
    std::mt19937 rng(7);
    out->points.clear();
    out->descriptors.clear();
    out->width = w;
    out->height = h;
    if (grey[0] == 2) return true;  // a blank wall: no corner at all (the ORB describer's answer for such a frame)
    const float dx = grey[0] == 1 ? 40.0f : 0.0f;
    for (int i = 0; i < 80; ++i) {
      KeyPointRec k;
      k.x = 60.0f + static_cast<float>(i % 10) * 50.0f + dx;
      k.y = 60.0f + static_cast<float>(i / 10) * 45.0f;
      out->points.push_back(k);
      for (std::size_t b = 0; b < kDescriptorBytes; ++b) out->descriptors.push_back(static_cast<unsigned char>(rng() & 0xff));
    }
    return true;
  }
};

// roverd as the bus shows it (rover-bot#164, the no-motion rule): its State count and clock run on whether roverslam runs or not; `w` is a
// roverslam's witness of it, a new one for each start of roverslam (explore_service.hpp keeps it).
struct FakeRoverd {
  RoverdWitness w;
  std::uint64_t seq = 0, intents = 7;
  std::uint64_t instance = 0, commands = 0;  // State's adapter_instance and motion_commands (0: a roverd from before they were)
  bool synced = true;
  std::int64_t utc = 1800000000LL * 1000000000LL;
  void state(std::int64_t t_ns) {  // one State, 100 ms after the last; it comes at `t_ns` on the boot clock
    utc += 100000000LL;
    ++seq;
    w.on_state(t_ns, true, synced, seq, utc, intents, instance, commands);
  }
  void relay(std::uint64_t n) {  // n Intents relayed, a line to the board each
    intents += n;
    if (instance != 0) commands += n;
  }
  void stop_line() {  // an S for a Release, a Stop or the deadman: only the count of commands shows it
    if (instance != 0) ++commands;
  }
  void run_for(std::int64_t ns) {  // roverd runs on while roverslam is down: no witness sees it
    for (std::int64_t k = 0; k < ns; k += 100000000LL) {
      utc += 100000000LL;
      ++seq;
    }
  }
};

struct Rig {
  FakeDecoder dec;
  FakeDescriber desc;
  FakeRoverd* roverd = nullptr;  // set: a State of it every 100 ms, and the keeper reads its witness
  SpscRing<KeyFrameSlot> frames{8};
  SpscRing<KeepMsg> out{256};
  Mapper mapper{MapConfig()};
  std::unique_ptr<Keeper> keeper;
  std::int64_t t = 0;              // the clock of the poses, the States and on_idle
  unsigned char scene = 0;         // what the camera sees (0: the lab as saved, 1: the lab turned)
  bool camera = true;              // false: no frame comes, and so no pose; the States go on
  std::int64_t last_frame = -kS, last_state = -kS;
  PoseIn pose;

  Rig(const std::string& root, const std::string& id, const std::string& boot_id) {
    KeeperConfig kc;
    kc.root = root;
    kc.map_id = id;
    kc.boot_id = boot_id;
    keeper.reset(new Keeper(kc, &dec, &desc, &frames, &out));
    pose.valid = true;
  }
  void attach(FakeRoverd* rd) {  // a new roverslam's witness of roverd
    roverd = rd;
    rd->w = RoverdWitness();
    keeper->set_roverd(&rd->w);
  }
  // The clock runs on to `to`: a State (pan 0) every 100 ms, a frame every 200 ms, and the keeper's pass every 100 ms (`idle`).
  void run_to(std::int64_t to, bool moving, bool idle = true) {
    while (t < to) {
      t += 100 * kMs;
      if (t - last_state >= 100 * kMs) {
        mapper.on_state(t, true, 0.0, false, 0.0);
        if (roverd != nullptr) roverd->state(t);
        last_state = t;
      }
      if (!camera) {  // (the last pose stands: rs-core makes one for each frame)
        if (idle) keeper->on_idle(mapper, pose, true, t);
        continue;
      }
      if (t - last_frame >= 200 * kMs) {
        KeyFrameSlot* s = frames.claim();
        if (s != nullptr) {
          s->sensor_boot_ns = t;
          s->arrival_ns = t;
          s->index = static_cast<std::uint64_t>(t / kMs);
          s->sharpness = 10;
          s->size = 200;
          for (std::uint32_t k = 0; k < s->size; ++k) s->data[k] = static_cast<unsigned char>(k == 0 ? scene : (k + static_cast<std::uint32_t>(t / kMs)) & 0xff);
          frames.publish();
        }
        last_frame = t;
        keeper->drain_frames();
      }
      pose.t_ns = t;
      pose.driven = moving;
      pose.v = moving ? 0.1 : 0.0;
      if (moving) pose.x += 0.01;
      if (idle) keeper->on_idle(mapper, pose, true, t);
    }
  }
  // A view keyframe (Keeper::on_view): the map gains something to keep.
  void view() {
    ViewRequest v;
    v.t_ns = last_frame;
    v.x = pose.x;
    v.y = pose.y;
    v.heading = pose.heading;
    v.why = "moving";
    keeper->on_view(v, mapper, pose, true);
  }
};

// The saves, then a power cut (no on_finish): what the next start finds.
void the_saves(const std::string& root) {
  Rig r(root, "map-cut", "boot-1");
  std::string err;
  check(r.keeper->start(nullptr, &err), "the keeper opens its directory");
  r.pose.cov[0] = 0.09, r.pose.cov[4] = 0.16, r.pose.cov[8] = 0.01;  // sd 0.3 and 0.4 m, 0.1 rad
  bool busy = false;
  r.keeper->set_busy([&busy]() { return busy; });
  r.run_to(2 * kS, true);
  r.view();  // (the first view commits: revision 1)
  check(r.keeper->stats().saves == 1, "the first view commits the map", static_cast<double>(r.keeper->stats().saves), 1);
  r.run_to(4 * kS, true);
  r.view();  // (within 10 s of the first: not committed, the map is changed)
  check(r.keeper->stats().saves == 1, "a second view within 10 s does not commit");
  r.run_to(31 * kS, true);
  check(r.keeper->stats().drive_commits == 0, "no interval commit before 30 s of driving", static_cast<double>(r.keeper->stats().drive_commits), 0);
  r.run_to(33 * kS, true);
  check(r.keeper->stats().drive_commits == 1, "a changed map is committed 30 s after the last commit while the rover moves", static_cast<double>(r.keeper->stats().drive_commits), 1);
  r.run_to(40 * kS, true);
  check(r.keeper->stats().drive_commits == 1, "an unchanged map is not committed again");
  // a run is on: the interval waits for a stop, and its stops are not its end
  busy = true;
  r.run_to(45 * kS, true);
  r.view();  // (the map changes again)
  r.run_to(70 * kS, true);
  check(r.keeper->stats().drive_commits == 1, "in a run, no commit in mid-leg", static_cast<double>(r.keeper->stats().drive_commits), 1);
  r.run_to(70 * kS + 200 * kMs, false);
  check(r.keeper->stats().drive_commits == 2, "... it is made at the run's next stop", static_cast<double>(r.keeper->stats().drive_commits), 2);
  r.run_to(80 * kS, false);
  check(r.keeper->stats().settle_saves == 0, "no settle save while a run is on", static_cast<double>(r.keeper->stats().settle_saves), 0);
  busy = false;
  r.run_to(82 * kS, false);
  check(r.keeper->stats().settle_saves == 1 && r.keeper->stats().rest_records == 1, "the run over and the rover standing 3 s: a revision and its rest record",
        static_cast<double>(r.keeper->stats().rest_records), 1);
  r.run_to(90 * kS, false);
  check(r.keeper->stats().settle_saves == 1 && r.keeper->stats().rest_records == 1, "once: no more while it stands");
  // a revision committed while it stands (a station from a stop, a view at the pause: the twin's tour ends with a sweep) has no record: settled again
  r.view();
  r.keeper->on_view_idle(r.mapper, r.pose, true);
  const std::uint64_t saves = r.keeper->stats().saves;
  r.run_to(91 * kS, false);
  check(r.keeper->stats().settle_saves == 2 && r.keeper->stats().rest_records == 2 && r.keeper->stats().saves == saves + 1,
        "a revision without a rest record while standing: settled again at once", static_cast<double>(r.keeper->stats().settle_saves), 2);
  r.run_to(100 * kS, false);
  check(r.keeper->stats().settle_saves == 2, "and only once", static_cast<double>(r.keeper->stats().settle_saves), 2);
  // ... and the rover is switched off: no on_finish
  r.keeper.reset();
  LoadedMap lm;
  std::string why;
  check(load_map(root, "map-cut", 64, &lm, &why), "the map loads after the cut");
  check(!lm.info.clean, "its newest revision is not a clean one");
  check(lm.info.have_last_sd && std::fabs(lm.info.last_sd_m - 0.4) < 1e-9 && std::fabs(lm.info.last_sd_rad - 0.1) < 1e-9,
        "it says how well its last pose was known: the filter's sd (the larger axis, the heading)", lm.info.last_sd_m, 0.4);
  RestRecord rec;
  std::vector<unsigned char> jpeg;
  why.clear();
  const bool rest_ok = load_rest_record(root + "/map-cut", lm.info.seq, &rec, &jpeg, &why);
  check(rest_ok, "the settle save's rest record belongs to the newest revision");
  if (!rest_ok) std::fprintf(stderr, "  (%s)\n", why.c_str());
  check(rec.how == "settle" && rec.have_jpeg && rec.jpeg_size == jpeg.size(), "it says so, and names its frame");
  check(std::fabs(rec.x - lm.info.last_x) < 1e-9 && std::fabs(rec.y - lm.info.last_y) < 1e-9, "the revision's last pose is the record's (the pose the start takes)", rec.x, lm.info.last_x);
  StartFacts f;
  f.map_id = "map-cut";
  f.clean = lm.info.clean;
  f.have_rest = rest_ok;
  const StartPlan p = plan_verified_start(f);
  check(p.go_on && p.rest_check && p.after_cut, "the next start's plan: the view check, after a cut");
}

// The second boot: the start rule's check on the keeper, armed as main.cpp arms it.
// `id`, `boot_id`, `rd`: the map, the Pi's boot this start runs in, and roverd (null: no State is seen); by default the Pi rebooted after the cut.
RestOutcome second_boot(const std::string& root, unsigned char scene, std::int64_t home_window_ns, bool* measured_flag = nullptr, int* attempts_out = nullptr,
                        const char* id = "map-cut", const char* boot_id = "boot-2", FakeRoverd* rd = nullptr) {
  LoadedMap lm;
  std::string why;
  RestOutcome o;
  if (!load_map(root, id, 64, &lm, &why)) return o;
  RestRecord rec;
  std::vector<unsigned char> jpeg;
  if (!load_rest_record(root + "/" + id, lm.info.seq, &rec, &jpeg, &why)) return o;
  StartFacts f;
  f.map_id = id;
  f.clean = lm.info.clean;
  f.have_rest = true;
  const StartPlan p = plan_verified_start(f);
  Rig r(root, id, boot_id);
  r.scene = scene;
  if (rd != nullptr) r.attach(rd);
  std::string err;
  r.keeper->start(&lm, &err);
  RestArm a;
  a.armed = true;
  a.have_ref = p.rest_check;
  a.rec = rec;
  a.jpeg = jpeg;
  a.new_on_differ = true;
  a.how = "start";
  a.after_cut = p.after_cut;
  a.home_window_ns = home_window_ns;
  r.keeper->arm_rest_check(a);
  bool trusted = false;
  r.keeper->set_pose_trusted([&trusted]() { return trusted; });
  int passes = 0;
  while (!r.keeper->take_rest_outcome(&o) && passes < 400) {
    r.run_to(r.t + 100 * kMs, false);
    ++passes;
    if (measured_flag != nullptr && r.t >= 5 * kS) trusted = true;  // the home marker's fix is applied 5 s in
  }
  if (attempts_out != nullptr) *attempts_out = passes;
  r.keeper->abandon_final_save();
  return o;
}

void the_second_boot(const std::string& root) {
  int passes = 0;
  RestOutcome o = second_boot(root, 0, 0, nullptr, &passes);
  check(o.kind == RestOutcome::kAgree, "power cut, rover where it stood: the view agrees", o.kind, RestOutcome::kAgree);
  check(o.after_cut && has(o.text, "tight bound"), "after a cut, and on the tight bound (the Pi rebooted)");
  o = second_boot(root, 1, 0);
  check(o.kind == RestOutcome::kDiffer && o.new_on_differ && o.after_cut, "power cut, rover turned while off: the views differ, and the start drops the map", o.kind, RestOutcome::kDiffer);
  check(has(o.text, "moved more than"), "and says by what rule");
  // the home window: a differing view waits for it
  o = second_boot(root, 1, 8 * kS, nullptr, &passes);
  check(o.kind == RestOutcome::kDiffer && passes >= 80, "with the home window, the differing view's verdict waits for its end (8 s)", passes, 80);
  bool measured = true;
  o = second_boot(root, 1, 8 * kS, &measured, &passes);
  check(o.kind == RestOutcome::kMeasured && passes < 80, "a fix of the home window ends the check as measured", o.kind, RestOutcome::kMeasured);
}

// ---- the no-motion rule (rover-bot#164; rest_check.hpp view_has_nothing_to_check) ----
// A map saved with the rover standing (a settle save and its rest record, roverd's evidence in it), then roverslam ends without a clean
// shutdown (a kill, exit 75): roverd and the Pi run on.
void save_standing(const std::string& root, const char* id, unsigned char scene, FakeRoverd* rd) {
  Rig r(root, id, "boot-1");
  r.scene = scene;
  r.attach(rd);
  std::string err;
  check(r.keeper->start(nullptr, &err), "the keeper opens its directory");
  r.run_to(2 * kS, true);
  r.view();
  r.run_to(8 * kS, false);
  check(r.keeper->stats().rest_records == 1, "the rover settles: a revision and its rest record", static_cast<double>(r.keeper->stats().rest_records), 1);
  r.keeper.reset();
}

void the_no_motion_rule(const std::string& root) {
  FakeRoverd rd;
  rd.run_for(60 * kS);  // roverd up a minute before this roverslam's run: its count at the save is past twice the tolerance (120 States)
  save_standing(root, "map-blank", 2, &rd);  // facing a blank wall
  RestRecord rec;
  std::vector<unsigned char> jpeg;
  std::string why;
  LoadedMap lm;
  check(load_map(root, "map-blank", 64, &lm, &why) && load_rest_record(root + "/map-blank", lm.info.seq, &rec, &jpeg, &why), "the blank wall's map and rest record load");
  check(rec.have_roverd && rec.roverd_synced && rec.boot_id == "boot-1", "the record holds roverd's evidence and the boot");
  rd.run_for(5 * kS);  // roverslam is down 5 s (a deploy of roverslam alone)

  // a roverslam-only restart, still facing the wall: the view has nothing to check, roverd ran on and relayed nothing
  FakeRoverd same = rd;
  RestOutcome o = second_boot(root, 2, 0, nullptr, nullptr, "map-blank", "boot-1", &same);
  check(o.kind == RestOutcome::kStill, "roverslam restarted facing the blank wall, roverd ran on: the map goes on by the no-motion rule", o.kind, RestOutcome::kStill);
  check(has(o.text, "the no-motion rule") && has(o.text, "roverd ran on since the save") && has(o.text, "0 matches of 0/0 features"), "and the words say which rule, and why the view could not decide");
  check(o.new_on_differ, "(armed as a start that drops the map when the views differ)");

  // the Pi rebooted (a power cut): roverd's evidence is gone, no motion is not trusted
  FakeRoverd reboot = rd;
  o = second_boot(root, 2, 0, nullptr, nullptr, "map-blank", "boot-2", &reboot);
  check(o.kind == RestOutcome::kDiffer && o.new_on_differ, "after a reboot, the same blank wall is a new map, as before", o.kind, RestOutcome::kDiffer);
  check(has(o.text, "the Pi was rebooted") && has(o.text, "no motion is not trusted"), "and says why the rule was not used");

  // roverd restarted (same Pi boot): its State count began again
  FakeRoverd restarted = rd;
  restarted.seq = 0;
  o = second_boot(root, 2, 0, nullptr, nullptr, "map-blank", "boot-1", &restarted);
  check(o.kind == RestOutcome::kDiffer && has(o.text, "roverd restarted"), "after a roverd restart: a new map", o.kind, RestOutcome::kDiffer);

  // roverd's count does not fit the clock since the save (5000 States more than 5 s allow): not continuous either
  FakeRoverd skipped = rd;
  skipped.seq += 5000;
  o = second_boot(root, 2, 0, nullptr, nullptr, "map-blank", "boot-1", &skipped);
  check(o.kind == RestOutcome::kDiffer, "a State count that does not fit the time since the save: a new map", o.kind, RestOutcome::kDiffer);

  // motion since the save: roverd relayed a command (the wheels may have been driven)
  FakeRoverd driven = rd;
  driven.intents += 3;
  o = second_boot(root, 2, 0, nullptr, nullptr, "map-blank", "boot-1", &driven);
  check(o.kind == RestOutcome::kDiffer && has(o.text, "relayed commands"), "a command relayed since the save: a new map", o.kind, RestOutcome::kDiffer);

  // the same roverslam-only restart 8 h later: roverd's count at the save (about 680) is under twice the tolerance by then (0.04 x 288 000
  // States, doubled): a restart of roverd could not be told, so the rule is refused
  FakeRoverd late = rd;
  late.run_for(8 * 3600 * kS);
  o = second_boot(root, 2, 0, nullptr, nullptr, "map-blank", "boot-1", &late);
  check(o.kind == RestOutcome::kDiffer && has(o.text, "cannot be told from its count") && has(o.text, "no motion is not trusted"),
        "roverd ran on, but a short uptime at the save checked 8 h later: the rule is refused", o.kind, RestOutcome::kDiffer);

  // no State at all (roverd is down): nothing vouches
  o = second_boot(root, 2, 0, nullptr, nullptr, "map-blank", "boot-1", nullptr);
  check(o.kind == RestOutcome::kDiffer, "no State from roverd: a new map", o.kind, RestOutcome::kDiffer);

  // the saved view was blank but now the camera sees corners: the view changed, the rule is not for it
  FakeRoverd seen = rd;
  o = second_boot(root, 0, 0, nullptr, nullptr, "map-blank", "boot-1", &seen);
  check(o.kind == RestOutcome::kDiffer && !has(o.text, "no-motion"), "a blank saved view and a view with corners now: the views differ", o.kind, RestOutcome::kDiffer);

  // the review's case: roverd up a short while at the save, a console drive and a roverd restart soon after (its count and last_intent_seq back
  // to 0, so the drive leaves no trace), and roverslam started 8 h later facing a blank wall. The count alone fits (about 80 short of the
  // expected 288 000, inside the 4 % tolerance: judge_continuity says continuous), so only the guard refuses it.
  {
    FakeRoverd fresh;  // roverd just started
    fresh.intents = 0;
    save_standing(root, "map-short", 2, &fresh);
    check(load_map(root, "map-short", 64, &lm, &why) && load_rest_record(root + "/map-short", lm.info.seq, &rec, &jpeg, &why) && rec.roverd_seq < 120,
          "the save holds roverd's short count", static_cast<double>(rec.roverd_seq), 120);
    fresh.run_for(120 * kS);  // the console drives (intents relayed) ...
    fresh.intents = 0;        // ... and roverd restarts: its count and last_intent_seq from 0
    fresh.seq = 0;
    fresh.run_for(8 * 3600 * kS);
    FakeRoverd w = fresh;
    w.w = RoverdWitness();
    for (int k = 0; k < 30; ++k) w.state(k * 100 * kMs);
    std::string cwhy;
    check(judge_continuity(rec, "boot-1", w.w, &cwhy) == Continuity::kContinuous, "(the count test alone does not see that restart)");
    o = second_boot(root, 2, 0, nullptr, nullptr, "map-short", "boot-1", &fresh);
    check(o.kind == RestOutcome::kDiffer && has(o.text, "cannot be told from its count"),
          "roverd restarted soon after a short-uptime save, checked hours later: a new map", o.kind, RestOutcome::kDiffer);
  }

  // features present: the check as it was
  FakeRoverd rd2;
  save_standing(root, "map-lab", 0, &rd2);
  rd2.run_for(5 * kS);
  FakeRoverd lab = rd2;
  o = second_boot(root, 0, 0, nullptr, nullptr, "map-lab", "boot-1", &lab);
  check(o.kind == RestOutcome::kAgree && has(o.text, "normal bound") && !has(o.text, "no-motion"), "corners, roverd ran on: the view check agrees on the normal bound, as before",
        o.kind, RestOutcome::kAgree);
  lab = rd2;
  o = second_boot(root, 1, 0, nullptr, nullptr, "map-lab", "boot-1", &lab);
  check(o.kind == RestOutcome::kDiffer && has(o.text, "moved more than") && !has(o.text, "no-motion"), "corners, the rover turned, roverd ran on: the views differ, as before",
        o.kind, RestOutcome::kDiffer);
  lab = rd2;
  o = second_boot(root, 2, 0, nullptr, nullptr, "map-lab", "boot-1", &lab);
  check(o.kind == RestOutcome::kDiffer, "corners saved, a blank view now (covered, the lights off, or carried to a wall), roverd ran on: a new map, as before", o.kind,
        RestOutcome::kDiffer);

  // the pure rule
  RestCheckParams p;
  RestMeasure m;
  check(view_has_nothing_to_check(m, p), "0 and 0 features: nothing to check");
  m.n_a = 24;
  m.n_b = 10;
  check(view_has_nothing_to_check(m, p), "both under the matches the check needs: nothing to check");
  m.n_a = 25;
  check(!view_has_nothing_to_check(m, p), "a saved view with enough corners: the check decides");
  m.n_a = 20;
  m.matches = 10;
  m.inliers = 8;
  m.shift_deg = 3.0;
  check(!view_has_nothing_to_check(m, p), "few corners, but 8 of them agree on a 3 degree turn: that is evidence, not nothing");
  m.shift_deg = 0.5;
  check(view_has_nothing_to_check(m, p), "few corners agreeing on no turn: nothing to check");
  m.pan_diff_deg = 25;
  check(!view_has_nothing_to_check(m, p), "the head away from the saved pan: not the saved view");
}

// The same rule on roverd's own word: State's adapter_instance and motion_commands (rover-bot#164). the_no_motion_rule() above is a roverd that
// does not send them.
void the_no_motion_rule_by_instance(const std::string& root) {
  const auto start = [&root](FakeRoverd rd, const char* boot = "boot-1", const char* id = "map-inst") {
    return second_boot(root, 2, 0, nullptr, nullptr, id, boot, &rd);
  };
  FakeRoverd rd;  // roverd started with this roverslam: seconds of uptime at the save
  rd.instance = 0xfedcba9876543210ULL;
  rd.commands = 41;
  save_standing(root, "map-inst", 2, &rd);  // facing a blank wall
  RestRecord rec;
  std::vector<unsigned char> jpeg;
  std::string why;
  LoadedMap lm;
  check(load_map(root, "map-inst", 64, &lm, &why) && load_rest_record(root + "/map-inst", lm.info.seq, &rec, &jpeg, &why) && rec.names_roverd() &&
            rec.roverd_instance == 0xfedcba9876543210ULL && rec.roverd_motion_commands == 41,
        "the save holds roverd's instance and its count of commands");
  rd.run_for(5 * kS);

  RestOutcome o = start(rd);
  check(o.kind == RestOutcome::kStill && has(o.text, "the no-motion rule"), "an undisturbed wait, roverd up a few seconds at the save: the map goes on", o.kind, RestOutcome::kStill);
  FakeRoverd late = rd;
  late.run_for(8 * 3600 * kS);
  o = start(late);
  check(o.kind == RestOutcome::kStill, "... and after 8 h (the State count alone refuses this one)", o.kind, RestOutcome::kStill);
  late.synced = false;
  late.seq += 5000;
  o = start(late);
  check(o.kind == RestOutcome::kStill, "... and no clock or State count is asked", o.kind, RestOutcome::kStill);

  // roverd restarted between the save and the start, everything else as if it had not: the State count as the clock expects, the same sender's
  // number, the same count of commands
  FakeRoverd restarted = rd;
  restarted.instance = 77;
  o = start(restarted);
  check(o.kind == RestOutcome::kDiffer && has(o.text, "roverd restarted") && has(o.text, "no motion is not trusted"), "a roverd restart alone: a new map", o.kind, RestOutcome::kDiffer);

  // a second sender, whose own number ends on the first one's
  FakeRoverd second = rd;
  second.commands += 1;
  o = start(second);
  check(o.kind == RestOutcome::kDiffer && has(o.text, "relayed commands"), "a second sender's command, the same last_intent_seq: a new map", o.kind, RestOutcome::kDiffer);

  o = start(rd, "boot-2");
  check(o.kind == RestOutcome::kDiffer && has(o.text, "the Pi was rebooted"), "a reboot: a new map", o.kind, RestOutcome::kDiffer);

  // roverd replaced by an older one, which does not say: it did restart
  FakeRoverd older = rd;
  older.instance = older.commands = 0;
  o = start(older);
  check(o.kind == RestOutcome::kDiffer && has(o.text, "roverd restarted"), "an older roverd now: a new map", o.kind, RestOutcome::kDiffer);

  // a record without the two (an older roverslam's), roverd now sends them: the older rule, its guard too
  FakeRoverd quiet;
  save_standing(root, "map-older", 2, &quiet);
  check(load_map(root, "map-older", 64, &lm, &why) && load_rest_record(root + "/map-older", lm.info.seq, &rec, &jpeg, &why) && !rec.names_roverd(), "an older record names no instance");
  quiet.run_for(5 * kS);
  quiet.instance = 99;
  quiet.commands = 1;
  o = start(quiet, "boot-1", "map-older");
  check(o.kind == RestOutcome::kDiffer && has(o.text, "cannot be told from its count"), "an older record, roverd up too briefly for its count: refused as before", o.kind,
        RestOutcome::kDiffer);
}

// A clean shutdown with the rover standing, and what the record vouches for (the review of rover-bot#269): `end` is what happens between the rover's
// settling and on_finish. The next start, 5 s later in the same boot, sees `scene_then`.
RestOutcome shut_down(const std::string& root, const char* id, bool named, unsigned char scene, unsigned char scene_then, const std::function<void(Rig*, FakeRoverd*)>& end,
                      RestRecord* rec) {
  FakeRoverd rd;
  if (named) {
    rd.instance = 5;
    rd.commands = 41;
  }
  rd.run_for(600 * kS);  // (an older roverd's count at the save is past the uptime guard)
  double x = 0;
  {
    Rig r(root, id, "boot-1");
    r.scene = scene;
    r.attach(&rd);
    std::string err;
    check(r.keeper->start(nullptr, &err), "the keeper opens its directory");
    r.run_to(2 * kS, true);
    r.view();
    r.run_to(8 * kS, false);
    end(&r, &rd);
    r.keeper->on_finish(r.mapper, r.pose, true);
    x = r.pose.x;
  }
  LoadedMap lm;
  std::vector<unsigned char> jpeg;
  std::string why;
  check(load_map(root, id, 64, &lm, &why) && lm.info.clean && load_rest_record(root + "/" + id, lm.info.seq, rec, &jpeg, &why) && rec->how == "shutdown" &&
            std::fabs(rec->x - x) < 1e-4,
        "the clean shutdown leaves a rest record of the last pose");
  rd.run_for(5 * kS);
  return second_boot(root, scene_then, 0, nullptr, nullptr, id, "boot-1", &rd);
}

void the_record_vouches_for_its_own_time(const std::string& root) {
  for (const bool named : {true, false}) {  // roverd's instance and count; then an older roverd's State count and intent number
    const std::string tag = named ? "-n" : "-o";
    const char* const whose = named ? "(roverd's two numbers)" : "(an older roverd)";
    const auto say = [whose](const std::string& what) { return what + " " + whose; };
    RestRecord rec;
    RestOutcome o = shut_down(root, ("shut-rest" + tag).c_str(), named, 2, 2, [](Rig*, FakeRoverd*) {}, &rec);
    check(rec.have_roverd && o.kind == RestOutcome::kStill, say("a shutdown at rest, which sends no line: the map goes on").c_str(), o.kind, RestOutcome::kStill);

    // The camera stops before a blank wall, somebody drives the rover (an Intent a State, then the release's stop), and roverslam is stopped. The
    // pose and the frame are from before the drive.
    for (const int s : {1, 3, 9, 11}) {
      const auto drive = [s](Rig* r, FakeRoverd* rd) {
        r->camera = false;
        for (int k = 0; k < 10 * s; ++k) {
          rd->relay(2);
          r->run_to(r->t + 100 * kMs, false);
        }
        rd->stop_line();
        r->run_to(r->t + 100 * kMs, false);
      };
      o = shut_down(root, ("shut-blind" + std::to_string(s) + tag).c_str(), named, 2, 2, drive, &rec);
      check(!rec.have_roverd && o.kind == RestOutcome::kDiffer && has(o.text, "the save has no roverd evidence") && has(o.text, "no motion is not trusted"),
            say("a drive of " + std::to_string(s) + " s the camera did not see: a new map").c_str(), o.kind, RestOutcome::kDiffer);
    }
    // ... with corners, the old pose and the old frame still belong together: the view decides, on the tight bound
    const auto short_drive = [](Rig* r, FakeRoverd* rd) {
      r->camera = false;
      rd->relay(20);
      r->run_to(r->t + kS, false);
    };
    o = shut_down(root, ("shut-turned" + tag).c_str(), named, 0, 1, short_drive, &rec);
    check(o.kind == RestOutcome::kDiffer && has(o.text, "tight bound"), say("corners, driven unseen and turned: the views differ").c_str(), o.kind, RestOutcome::kDiffer);
    o = shut_down(root, ("shut-same" + tag).c_str(), named, 0, 0, short_drive, &rec);
    check(o.kind == RestOutcome::kAgree && has(o.text, "tight bound"), say("corners, a command unseen but the same view: the view check agrees").c_str(), o.kind, RestOutcome::kAgree);
    // The camera stops and nothing is sent: still the same place, however old the frame
    o = shut_down(root, ("shut-dark" + tag).c_str(), named, 2, 2, [](Rig* r, FakeRoverd*) {
      r->camera = false;
      r->run_to(r->t + 5 * kS, false);
    }, &rec);
    check(rec.have_roverd && o.kind == RestOutcome::kStill, say("no frame for 5 s and no command: the map goes on").c_str(), o.kind, RestOutcome::kStill);
    // roverd restarted after the last frame: whatever it relayed before is gone
    o = shut_down(root, ("shut-restart" + tag).c_str(), named, 2, 2, [named](Rig* r, FakeRoverd* rd) {
      r->camera = false;
      rd->seq = 0;
      rd->instance = named ? 6 : 0;
      r->run_to(r->t + kS, false);
    }, &rec);
    check(!rec.have_roverd && o.kind == RestOutcome::kDiffer, say("roverd restarted after the last frame: a new map").c_str(), o.kind, RestOutcome::kDiffer);
  }

  // A shutdown that ends a run: HOME (an S and a P), then the RELEASE's S, counted after the frames before it. Slam::stop() keeps the camera going
  // for half a second more, so the record is of a frame after the last line.
  RestRecord rec;
  const auto end_run = [](Rig* r, FakeRoverd* rd) {
    rd->commands += 2;
    r->run_to(r->t + kS, false);
    rd->stop_line();
  };
  RestOutcome o = shut_down(root, "shut-run", true, 2, 2, [&end_run](Rig* r, FakeRoverd* rd) {
    end_run(r, rd);
    r->run_to(r->t + 500 * kMs, false);
  }, &rec);
  check(rec.roverd_motion_commands == 44 && o.kind == RestOutcome::kStill, "a run ended by the shutdown, its stop lines counted, frames after them: the map goes on", o.kind, RestOutcome::kStill);
  o = shut_down(root, "shut-run-cut", true, 2, 2, [&end_run](Rig* r, FakeRoverd* rd) {
    end_run(r, rd);
    r->camera = false;
    r->run_to(r->t + 100 * kMs, false);
  }, &rec);
  check(!rec.have_roverd && o.kind == RestOutcome::kDiffer, "... no frame after the last of them: not vouched for", o.kind, RestOutcome::kDiffer);
}

// The torn writes.
void the_torn_writes(const std::string& root) {
  LoadedMap lm;
  std::string why;
  check(load_map(root, "map-cut", 64, &lm, &why), "the map loads");
  const std::string dir = root + "/map-cut";
  RestRecord rec;
  std::vector<unsigned char> jpeg;
  check(load_rest_record(dir, lm.info.seq, &rec, &jpeg, &why), "the record loads before the cut");
  const std::string good_jpeg(jpeg.begin(), jpeg.end());
  // a cut after the frame was replaced and before the record was: a frame the record does not name
  check(good_jpeg.size() > 5, "the saved frame has bytes", static_cast<double>(good_jpeg.size()), 200);
  std::string other = good_jpeg + "x";  // (a frame of another size, and other bytes)
  other.back() = static_cast<char>(other.size() & 0x7f);
  check(write_file(dir + "/rest.jpg", other), "a new frame written");
  why.clear();
  check(!load_rest_record(dir, lm.info.seq, &rec, &jpeg, &why) && has(why, "not the one its record names"), "a frame the record does not name: no record, and why");
  // a record written before the frame was named (rest_check.hpp's older records) is taken as it is
  RestRecord old = rec;
  old.have_jpeg = false;
  check(write_file(dir + "/rest.txt", old.to_text()), "an older record written");
  why.clear();
  check(load_rest_record(dir, lm.info.seq, &rec, &jpeg, &why) && !rec.have_jpeg, "an older record without the frame's name still loads");
  RestRecord named = old;
  named.have_jpeg = true;
  named.jpeg_size = good_jpeg.size();
  named.jpeg_crc = crc32(good_jpeg.data(), good_jpeg.size());
  check(write_file(dir + "/rest.jpg", good_jpeg) && write_file(dir + "/rest.txt", named.to_text()), "the whole record put back");
  // a cut in mid-revision: rev-N+1.tmp with half a manifest. The previous revision is the one loaded, whole, and its record still checks.
  const std::string tmp = dir + "/" + map_dir_detail::rev_name(lm.info.seq + 1) + ".tmp";
  check(::mkdir(tmp.c_str(), 0755) == 0 && write_file(tmp + "/manifest", "map 1\nid map-cut\nseq "), "a revision cut in mid-write");
  LoadedMap lm2;
  check(load_map(root, "map-cut", 64, &lm2, &why) && lm2.info.seq == lm.info.seq, "the load takes the previous revision, whole", static_cast<double>(lm2.info.seq), static_cast<double>(lm.info.seq));
  check(load_rest_record(dir, lm2.info.seq, &rec, &jpeg, &why), "and its rest record still checks");
  // a revision committed after the record (a cut before its own record was written): nothing to compare with
  {
    Rig r(root, "map-cut", "boot-3");
    std::string err;
    r.keeper->start(&lm2, &err);  // (opening the directory removes the leftover)
    r.run_to(1 * kS, true, false);
    r.view();  // a committed revision, no rest record for it
  }
  struct stat sb;
  check(::stat(tmp.c_str(), &sb) != 0, "the leftover of the cut write was removed at the next open");
  LoadedMap lm3;
  check(load_map(root, "map-cut", 64, &lm3, &why) && lm3.info.seq == lm.info.seq + 1, "the newer revision loads", static_cast<double>(lm3.info.seq), static_cast<double>(lm.info.seq + 1));
  why.clear();
  StartFacts f;
  f.map_id = "map-cut";
  f.clean = lm3.info.clean;
  f.have_rest = load_rest_record(dir, lm3.info.seq, &rec, &jpeg, &why);
  f.rest_why = why;
  StartPlan p = plan_verified_start(f);
  check(!f.have_rest && !p.go_on && has(p.why_new, "not closed cleanly") && has(p.why_new, "rest record is for revision"), "no record for the newest revision: a new map, saying why");
  f.home_map = true;
  f.home_fix_on = true;
  p = plan_verified_start(f);
  check(p.go_on && p.home_check && !p.rest_check, "on a home map: the home marker alone may place it");
}

// ---- the home fixer's start window ----
HomePoseIn standing(std::int64_t t, double x, double y, double h) {
  HomePoseIn p;
  p.t_ns = t;
  p.x = x;
  p.y = y;
  p.h = h;
  p.var_x = p.var_y = kCutSdPosM * kCutSdPosM;
  p.var_h = kCutSdHeadingRad * kCutSdHeadingRad;
  return p;
}
// The triangle 0.9 m ahead, its point straight ahead: the rover truly stands at (-0.9, 0) facing +x. The saved pose says (2, 1) at 1 rad.
HomeMarkerResult ahead() {
  HomeMarkerResult r;
  r.found = true;
  r.fwd_m = 0.9;
  r.left_m = 0;
  r.range_m = 0.9;
  r.sigma_m = 0.03;
  r.point_known = true;
  r.point_dir_rad = 0;
  return r;
}

bool cluster(HomeFixer* fx, std::int64_t* t, HomeShift* sh, HomeFixRow* row) {
  for (int i = 0; i < 6; ++i) {
    *t += 200 * kMs;
    const HomePoseIn p = standing(*t, 2.0, 1.0, 1.0);
    fx->on_pose(p);
    fx->on_find(p, ahead());
  }
  for (int i = 0; i < 6; ++i) {
    *t += 100 * kMs;
    fx->on_pose(standing(*t, 2.0, 1.0, 1.0));
  }
  return fx->poll(standing(*t, 2.0, 1.0, 1.0), sh, row);
}

void the_home_window() {
  HomeFixConfig cfg;
  {
    HomeFixer fx(cfg);
    std::int64_t t = kS;
    HomeShift sh;
    HomeFixRow row;
    check(!cluster(&fx, &t, &sh, &row), "without the start window, a fix 3 m and 57 degrees from the saved pose is refused (the gate)");
  }
  {
    HomeFixer fx(cfg);
    fx.open_start(kHomeStartWindowS);
    std::int64_t t = kS;
    HomeShift sh;
    HomeFixRow row;
    check(cluster(&fx, &t, &sh, &row) && row.start, "in the start window the marker places the rover");
    double x = 2.0, y = 1.0, h = 1.0;
    sh.apply(&x, &y, &h);
    check(std::fabs(x + 0.9) < 0.01 && std::fabs(y) < 0.01 && std::fabs(h) < 0.01, "where the triangle says: 0.9 m before it, facing its point", x, -0.9);
    fx.on_applied();
    check(fx.start_fix_applied() && !fx.start_open(), "the window's fix is applied, and the window closes");
    check(fx.stats().start_no_point == 0, "every cluster of it read the point");
  }
  {
    HomeFixer fx(cfg);
    fx.open_start(5.0);
    std::int64_t t = kS;
    fx.on_pose(standing(t, 2.0, 1.0, 1.0));
    t += 6 * kS;
    HomeShift sh;
    HomeFixRow row;
    check(!cluster(&fx, &t, &sh, &row) && !fx.start_open(), "after the window the gate holds again");
  }
  {
    HomeFixer fx(cfg);
    fx.open_start(kHomeStartWindowS);
    std::int64_t t = kS;
    HomeShift sh;
    HomeFixRow row;
    bool got = false;
    for (int i = 0; i < 6; ++i) {
      t += 200 * kMs;
      const HomePoseIn p = standing(t, 2.0, 1.0, 1.0);
      fx.on_pose(p);
      HomeMarkerResult r = ahead();
      r.point_known = false;
      fx.on_find(p, r);
    }
    for (int i = 0; i < 6; ++i) {
      t += 100 * kMs;
      fx.on_pose(standing(t, 2.0, 1.0, 1.0));
    }
    got = fx.poll(standing(t, 2.0, 1.0, 1.0), &sh, &row);
    check(!got, "a cluster that does not read the point is not a start placement (the gate holds)");
    check(fx.stats().start_no_point > 0 && fx.start_open(), "it is counted (the log says it), and the window stays open for one that does", static_cast<double>(fx.stats().start_no_point), 1);
  }
}

// ---- nothing drawn at the provisional pose while the start's check runs (map_service.hpp hold_drawing) ----
void push_range_and_pose(MapWorker* w, std::int64_t t) {
  if (MapEvent* e = w->events().claim()) {
    e->t_ns = t;
    e->is_pose = false;
    e->have_pan = true;
    e->pan_deg = 0;
    e->have_range = true;
    e->range_cm = 150;
    w->events().publish();
  }
  if (MapEvent* e = w->events().claim()) {
    e->t_ns = t + 10 * kMs;
    e->is_pose = true;
    e->pose = PoseIn();
    e->pose.t_ns = e->t_ns;
    e->pose.valid = true;
    e->pose.var_x = e->pose.var_y = e->pose.var_h = 1e-6;
    w->events().publish();
  }
}

void the_held_drawing() {
  MapConfig cfg;
  MapWorker w(cfg, 4096, 1000000000);
  w.hold_drawing(true);
  std::int64_t t = kS;
  for (int k = 0; k < 60; ++k, t += 66 * kMs) push_range_and_pose(&w, t);
  w.step(t, false);
  check(w.mapper().grid().tiles() == 0 && w.mapper().stats().skip_lost > 0, "while held, the readings are dropped as at a LOST pose",
        static_cast<double>(w.mapper().grid().tiles()), 0);
  w.hold_drawing(false);
  for (int k = 0; k < 60; ++k, t += 66 * kMs) push_range_and_pose(&w, t);
  w.step(t, false);
  check(w.mapper().grid().tiles() > 0, "released, they are drawn", static_cast<double>(w.mapper().grid().tiles()), 1);
}

}  // namespace

int main() {
  the_plan();
  the_start_place();
  the_held_drawing();
  const std::string root = temp_root();
  the_saves(root);
  the_second_boot(root);
  the_torn_writes(root);
  the_no_motion_rule(root);
  the_no_motion_rule_by_instance(root);
  the_record_vouches_for_its_own_time(root);
  rm_tree(root);
  the_home_window();
  if (failures != 0) {
    std::fprintf(stderr, "test_power_cut: %d failure(s)\n", failures);
    return 1;
  }
  std::puts("test_power_cut: ok");
  return 0;
}
