// Host test of the explore service (pi/slam/explore_service.hpp): idle until the console asks, what it refuses and why, a run through the
// control rules (a person's TAKE ends it and it does not resume, a stop request ends it and releases), save and new map, --explore
// starting at once, and the status it publishes. Scripted bus messages and simulated time; no zenoh, protobuf or OpenCV.
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "explore_service.hpp"

namespace {

using namespace rover;
using namespace rover::slam;
namespace mw = rover::slam::map_wire;

int failures = 0;
void check(bool ok, const char* what) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++failures;
  }
}

struct FakeActions : MapActions {
  bool store_ok = true;
  int saves = 0, new_maps = 0;
  std::string last_name;
  std::uint64_t rev = 0;
  bool save(const char* name, std::string* why) override {
    if (!store_ok) {
      *why = "the save failed: disk full";
      return false;
    }
    ++saves;
    last_name = name;
    names.insert(names.begin(), name);
    ++rev;
    return true;
  }
  bool new_map(std::string*) override {
    ++new_maps;
    return true;
  }
  std::uint64_t saved_revision() const override { return rev; }
  std::uint64_t saved_seq() const override { return 40 + static_cast<std::uint64_t>(saves); }
  const char* map_name() const override { return last_name.c_str(); }
  std::vector<std::string> names = {"hall", "kitchen"};  // the saved maps' names, newest first
  int loads = 0;
  std::string loaded;
  std::vector<std::string> saved_map_names() const override { return names; }
  std::string at_home;  // who said the rover was on the home marker, with the last load ("" = nobody)
  bool load_map(const char* name, const char* at_home_by, std::string* why, bool* no_such) override {
    *no_such = false;
    for (const std::string& n : names)
      if (n == name) {
        ++loads;
        loaded = name;
        at_home = at_home_by;
        return true;
      }
    *no_such = true;
    *why = std::string("no saved map called '") + name + "'";
    return false;
  }
  int carried_loads = 0;  // load_map_carried (JOIN_AND_CONTINUE): the map and the pose the next start would take
  std::string carried_name;
  CarriedPose carried;
  bool carried_load_fails = false;  // the load marker cannot be written
  bool load_map_carried(const char* name, const CarriedPose& p, std::string* why, bool* no_such) override {
    *no_such = false;
    if (carried_load_fails) {
      *why = "the marker could not be written";
      return false;
    }
    for (const std::string& n : names)
      if (n == name) {
        ++carried_loads;
        carried_name = name;
        carried = p;
        return true;
      }
    *no_such = true;
    *why = std::string("no saved map called '") + name + "'";
    return false;
  }
  int declared = 0, declared_home = 0;  // declare_pose calls (a person's word about the pose), and those with at_home
  bool map_at_home = true;              // this map's origin is the home marker
  std::string declared_by;
  bool declare_pose(bool at_home, const char* who, std::string* why) override {
    if (at_home && !map_at_home) {
      *why = "this map's origin is not the home marker: 'at home' cannot be used on it";
      return false;
    }
    ++declared;
    if (at_home) ++declared_home;
    declared_by = who;
    return true;
  }
  int off_sets = 0;
  OffLimits off;
  void set_off_limits(const OffLimits& l) override {
    ++off_sets;
    off = l;
  }
  // joins (rover-bot#164): checked against `names`; the worker waits for `join_go` (so a test sees the join running), then gives `verdict`
  int join_checks = 0;
  std::atomic<int> joins{0};
  std::atomic<bool> join_go{true};
  std::atomic<bool> join_on_main{false};  // the join ran on the thread that steps the service (it must not)
  std::thread::id main_id = std::this_thread::get_id();
  JoinAsk last_ask;
  JoinVerdict verdict;
  bool join_check(const JoinAsk& ask, std::string* why, std::uint32_t* refusal) override {
    ++join_checks;
    for (const std::string* n : {&ask.a, &ask.b}) {
      bool found = false;
      for (const std::string& s : names) found = found || s == *n;
      if (!found) {
        *refusal = mw::kRefNoSuchMap;
        *why = "no saved map called '" + *n + "'";
        return false;
      }
    }
    return true;
  }
  int join_throws = 0;  // 1: the join throws a std::runtime_error, 2: something that is not a std::exception
  bool join_waits_for_cancel = false;  // the join runs until the service's cancel (as map_join.hpp's loops look at it)
  JoinVerdict join(const JoinAsk& ask) override {
    if (std::this_thread::get_id() == main_id) join_on_main = true;
    if (join_waits_for_cancel) {
      for (int k = 0; k < 5000 && !(ask.cancel != nullptr && ask.cancel->load()); ++k) std::this_thread::sleep_for(std::chrono::milliseconds(1));
      JoinVerdict v;
      v.text = ask.cancel != nullptr && ask.cancel->load() ? "cancelled" : "not cancelled";
      last_ask = ask;
      ++joins;
      return v;
    }
    while (!join_go.load()) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    if (join_throws == 1) throw std::runtime_error("out of tiles \xc3\xa9");
    if (join_throws == 2) throw 7;
    last_ask = ask;
    JoinVerdict v = verdict;
    v.result_name = ask.name.empty() ? join_default_name(ask.a, ask.b) : ask.name;
    if (v.joined && !ask.dry_run) names.insert(names.begin(), v.result_name);  // (as the maps' directory would list it)
    ++joins;
    return v;
  }
};

struct Counts {
  int take = 0, release = 0, intent = 0, home = 0, status = 0;
};

struct Rig {
  ExploreParts parts;
  std::unique_ptr<ExploreService> svc;
  TileGrid grid{0.05f, 64};
  FakeActions actions;
  std::int64_t now = 10000000000LL;
  std::uint64_t next_id = 100;
  Counts n;
  int n_cand = 0;                          // offers (ExploreCandidates) that went out
  std::vector<unsigned char> last_cand;    // the newest
  const char* holder = "";
  bool stopped = false, state_on = true, pose_on = true;
  std::uint32_t pose_flags = 0;
  double px = 0, py = 0, pose_v = 0;

  explicit Rig(bool start_now = false, bool unverified = false, bool store = true, bool home_map = false) {
    parts.home_map = home_map;
    parts.enabled = true;
    parts.start_now = start_now;
    parts.map_unverified = unverified;
    parts.have_store = store;
    parts.map_id = "map-test";
    parts.config.ready_wait_s = 2;
    svc.reset(new ExploreService(parts));
    svc->set_actions(&actions);
  }

  // A default box configured (rover-bot#193): call before anything is sent to the service.
  void with_default_box(bool on) {
    parts.config.default_box = on;
    svc.reset(new ExploreService(parts));
    svc->set_actions(&actions);
  }

  void put(std::uint16_t kind, const unsigned char* d, std::size_t len) {
    BusMsg* m = svc->bus_in().claim();
    check(m != nullptr, "the ring has room");
    m->t_ns = now;
    m->kind = kind;
    m->len = static_cast<std::uint16_t>(len);
    std::memcpy(m->data, d, len);
    svc->bus_in().publish();
  }
  void put_control_state() {
    unsigned char b[64];
    pb_out::Writer w(b, sizeof b);
    w.string_field(2, holder, std::strlen(holder));
    w.varint_field(3, holder[0] ? 2 : 0);
    w.bool_field(6, stopped);
    put(kEvControl, b, w.size());
  }
  std::uint64_t state_seq = 0, intents_relayed = 0;  // State's header.seq and last_intent_seq
  float wheel_pwm = 0;   // the wheels' applied PWM in State (both)
  bool gyro_ok = true;   // the pose frames say the gyro is there
  void put_state() {
    unsigned char b[128];
    pb_out::Writer w(b, sizeof b);
    {  // the header roverd's evidence is read from (rest_check.hpp): its own count of States, the clock synchronised, and the commands it relayed
      const std::size_t h = w.begin(1);
      w.varint_field(1, 1765400000000000000ULL + state_seq * 20000000ULL);
      w.bool_field(2, true);
      w.varint_field(3, ++state_seq);
      w.end(h);
      w.varint_field(10, intents_relayed);
      w.varint_field(12, 0xfedcba9876543210ULL);
      w.varint_field(13, 1 + intents_relayed);
    }
    w.string_field(2, "IDLE", 4);
    if (wheel_pwm != 0) {
      for (const char* name : {"left_wheel", "right_wheel"}) {
        const std::size_t m = w.begin(3);
        w.string_field(1, name, std::strlen(name));
        w.float_field(3, wheel_pwm);
        w.end(m);
      }
    }
    put(kEvState, b, w.size());
  }
  void put_pose() {
    ExplorePoseMsg* p = svc->pose_in().claim();
    p->rx_ns = now;
    p->pose = ExplorePose();
    p->pose.valid = true;
    p->pose.x = px;
    p->pose.y = py;
    p->pose.v = pose_v;
    p->pose.flags = pose_flags;
    p->pose.gyro_valid = gyro_ok;
    svc->pose_in().publish();
  }
  void command(std::uint32_t kind, const char* name = "", const mw::LimitsIn* l = nullptr, std::uint64_t id = 0, bool at_home = false, const char* who = "") {
    unsigned char b[512];
    pb_out::Writer w(b, sizeof b);
    if (who[0] != '\0') w.string_field(2, who, std::strlen(who));
    w.varint_field(3, id != 0 ? id : ++next_id);
    w.varint_field(4, kind);
    if (at_home) w.bool_field(8, true);
    if (l != nullptr) {
      const std::size_t m = w.begin(5);
      w.bool_field(1, l->has_box);
      w.float_field(2, l->box_min_x);
      w.float_field(3, l->box_min_y);
      w.float_field(4, l->box_max_x);
      w.float_field(5, l->box_max_y);
      w.float_field(6, l->time_limit_s);
      w.float_field(7, l->speed_cap_mps);
      w.varint_field(8, l->director);
      w.end(m);
    }
    w.string_field(6, name, std::strlen(name));
    put(kEvMapCommand, b, w.size());
  }
  // MAP_COMMAND_JOIN_MAPS (rover-bot#164): MapCommand 9 to 12, the name in 6.
  // `align`: x, y (m) and heading (rad) of an operator's alignment (14 to 16); `flag`: whether has_align (13) goes with them.
  void join(const char* a, const char* b, const char* name = "", bool dry = false, bool load = false, std::uint64_t id = 0, const float* align = nullptr, bool flag = true) {
    unsigned char m[1024];
    pb_out::Writer w(m, sizeof m);
    w.string_field(2, "tom@mac console", 15);
    w.varint_field(3, id != 0 ? id : ++next_id);
    w.varint_field(4, mw::kCmdJoinMaps);
    w.string_field(6, name, std::strlen(name));
    w.string_field(9, a, std::strlen(a));
    w.string_field(10, b, std::strlen(b));
    if (dry) w.bool_field(11, true);
    if (load) w.bool_field(12, true);
    if (align != nullptr) {
      if (flag) w.bool_field(13, true);
      for (std::uint32_t k = 0; k < 3; ++k) w.float_field(14 + k, align[k]);
    }
    put(kEvMapCommand, m, w.size());
  }
  // MAP_COMMAND_JOIN_AND_CONTINUE (rover-bot#164): A in 9, the name B is saved under in 10 (may be empty), the joined map's name in 6.
  void join_continue(const char* a, const char* here = "", const char* name = "", bool dry = false, std::uint64_t id = 0) {
    unsigned char m[1024];
    pb_out::Writer w(m, sizeof m);
    w.string_field(2, "tom@mac console", 15);
    w.varint_field(3, id != 0 ? id : ++next_id);
    w.varint_field(4, mw::kCmdJoinAndContinue);
    w.string_field(6, name, std::strlen(name));
    w.string_field(9, a, std::strlen(a));
    w.string_field(10, here, std::strlen(here));
    if (dry) w.bool_field(11, true);
    put(kEvMapCommand, m, w.size());
  }
  // Steps until the join's answer is in (the worker is a real thread), at most `s` seconds of steps.
  bool until_joined(double s = 5) {
    for (int i = 0; i < static_cast<int>(s / 0.02); ++i) {
      run(0.02);
      if (!svc->joining()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return false;
  }
  // MAP_COMMAND_SET_OFF_LIMITS with these rectangles (min_x, min_y, max_x, max_y each).
  void set_off_limits(const std::vector<mw::RectIn>& rs) {
    std::vector<unsigned char> b(64 + 24 * rs.size());
    pb_out::Writer w(b.data(), b.size());
    w.varint_field(3, ++next_id);
    w.varint_field(4, mw::kCmdSetOffLimits);
    for (const mw::RectIn& q : rs) {
      const std::size_t m = w.begin(7);
      w.float_field(1, q.min_x);
      w.float_field(2, q.min_y);
      w.float_field(3, q.max_x);
      w.float_field(4, q.max_y);
      w.end(m);
    }
    check(w.size() > 0 && w.size() <= sizeof(BusMsg::data), "the command fits a bus message");
    put(kEvMapCommand, b.data(), w.size());
  }
  void drain() {
    while (ExploreOut* o = svc->out().front()) {
      if (o->kind == kOutTake) ++n.take;
      else if (o->kind == kOutRelease) ++n.release;
      else if (o->kind == kOutIntent) ++n.intent;
      else if (o->kind == kOutHome) ++n.home;
      else if (o->kind == kOutStatus) ++n.status;
      else if (o->kind == kOutCandidates) {
        ++n_cand;
        last_cand.assign(o->data, o->data + o->len);
      }
      svc->out().pop();
    }
  }
  // Steps of 20 ms for `s` seconds; the bus's State and the filter's pose come every step (as the rover's do), ControlState when `cs` is set.
  void run(double s, bool cs = false) {
    const int steps = static_cast<int>(s / 0.02);
    for (int i = 0; i < steps; ++i) {
      now += 20000000;
      if (state_on) put_state();
      if (pose_on) put_pose();
      if (cs && i == 0) put_control_state();
      svc->step(now, grid);
      drain();
    }
  }
  const mw::StatusOut& st() const { return svc->status(); }
  void grant() {  // roverd's answer to the Take: the explorer holds control
    holder = parts.config.controller_id;
    run(0.1, true);
  }
};

// a free robot: ControlState known and free, State and pose flowing
void ready(Rig& r) {
  r.run(0.2, true);
}

void test_idle_and_heartbeat() {
  Rig r;
  r.run(0.1);
  check(r.st().state == mw::kStateIdle && r.st().activity == mw::kActNone && r.svc->quiescent(), "idle at the start");
  check(r.n.status == 1, "one status at the start");
  r.run(4.2);
  check(r.n.status >= 3 && r.n.status <= 4, "a status each 2 s while idle");
  check(r.n.take == 0 && r.n.intent == 0, "idle: nothing sent to the robot");
  check(std::strcmp(r.st().map_id, "map-test") == 0, "the map id is in it");
}

// rover-bot#198: how the start went with the saved map is MapStatus.end_text while the mapper is idle, until a run or a refusal says something else;
// a hand drive's note shows over it and gives it back.
void test_the_start_note() {
  Rig r;
  r.svc->set_start_note("continuing map map-test after a power cut, pose verified (test)");
  r.run(0.1);
  check(r.st().state == mw::kStateIdle && std::strcmp(r.st().end_text, "continuing map map-test after a power cut, pose verified (test)") == 0, "the start's line is the idle status's text");
  r.svc->set_note("mapping (driven by hand): test");
  r.run(2.1);
  check(std::strstr(r.st().end_text, "driven by hand") != nullptr, "a hand drive's note shows over it");
  r.svc->set_start_note("NEW map: the check said so (test)");  // (the check's verdict while the note shows)
  r.svc->set_note("");
  r.run(2.1);
  check(std::strcmp(r.st().end_text, "NEW map: the check said so (test)") == 0, "and gives back the newest start line");
  r.command(mw::kCmdExplore);  // (no ControlState: refused)
  r.run(0.1);
  r.svc->set_start_note("continuing map map-test, pose verified (late)");
  r.run(2.1);
  check(std::strstr(r.st().end_text, "late") == nullptr && r.st().end_reason == mw::kEndRefused, "after a refusal the start's line no longer replaces the status's words");
}

void test_refusals() {
  {
    Rig r;
    r.run(0.1);
    r.command(mw::kCmdExplore);
    r.run(0.1);
    check(r.st().reply_accepted == false && r.st().reply_refusal == mw::kRefRobotUnfit, "no ControlState yet: refused as unfit");
    check(r.st().state == mw::kStateEnded && r.st().end_reason == mw::kEndRefused && r.st().refusal == mw::kRefRobotUnfit, "status says refused");
    check(r.n.take == 0, "refused: no Take");
  }
  {
    Rig r;
    r.holder = "pad";
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefControlHeld && std::strstr(r.st().reply_text, "pad") != nullptr, "a holder: refused, naming it");
    check(r.st().end_reason == mw::kEndRefused && r.n.take == 0 && r.svc->quiescent(), "refused: no run, no Take");
  }
  {
    Rig r;
    r.stopped = true;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefStopLatched, "a latched Stop: refused");
  }
  {
    Rig r;
    r.pose_flags = kFlagLost;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefPoseLost && r.st().refusal == mw::kRefPoseLost, "a LOST pose: refused");
  }
  {  // the gyro away over the limit's share of the driving seen: refused, with the share; at rest the gyro's absence counts for nothing
    Rig r;
    r.gyro_ok = false;
    ready(r);  // away, but the wheels are not driven: nothing to judge by
    r.command(mw::kCmdExplore);
    r.run(0.1);
    check(r.st().reply_accepted && r.st().state == mw::kStateExploring, "the gyro away at rest: not a refusal");
    Rig d;
    d.gyro_ok = true;
    d.run(1, true);  // the gyro is there at rest (a hub that was never there is not "away": no refusal)
    d.wheel_pwm = 70;
    d.gyro_ok = false;
    d.run(45, true);  // 45 s of driving with the gyro away (a person's drive before the start)
    d.wheel_pwm = 0;
    d.run(1, true);
    d.command(mw::kCmdExplore);
    d.run(0.1);
    check(!d.st().reply_accepted && d.st().reply_refusal == mw::kRefRobotUnfit && d.st().refusal == mw::kRefRobotUnfit, "the gyro away all of 45 s of driving: refused");
    check(std::strstr(d.st().reply_text, "gyro was away 100 %") != nullptr && std::strstr(d.st().end_text, "gyro") != nullptr,
          "with the share in the answer and in the status line");
    Rig h;  // half of it away: not refused
    h.wheel_pwm = 70;
    for (int k = 0; k < 24; ++k) {
      h.gyro_ok = (k % 2) == 0;
      h.run(0.5, k == 0);
    }
    h.wheel_pwm = 0;
    h.gyro_ok = true;
    h.run(1, true);
    h.command(mw::kCmdExplore);
    h.run(0.1);
    check(h.st().reply_accepted, "the gyro away half of the driving: started");
    Rig f;  // a little driving only (4 s): too little to judge by
    f.run(1, true);
    f.wheel_pwm = 70;
    f.gyro_ok = false;
    f.run(12, true);
    f.wheel_pwm = 0;
    f.run(1, true);
    f.command(mw::kCmdExplore);
    f.run(0.1);
    check(f.st().reply_accepted, "under 20 s of driving seen: not judged (a first burst and a 6 s gap are not a verdict)");
  }
  {
    Rig r(false, true);
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefMapUnverified, "an unverified map: refused");
    r.run(0.2);
    check(r.svc->map_unverified() && r.svc->map_unverified_any(), "still unverified: nothing else clears it");
    check(r.st().map_unverified, "the status says the map is unverified (the console offers 'confirm position')");
    // the operator's word (CONFIRM_POSE), e.g. after a person drove the rover by hand: the filter's pose now is the one vouched for
    r.command(mw::kCmdConfirmPose);
    r.run(0.1);
    check(r.st().reply_accepted && r.st().reply_kind == mw::kCmdConfirmPose, "confirm pose: accepted");
    check(!r.svc->map_unverified() && !r.svc->map_unverified_any(), "confirm pose: the map is verified");
    check(!r.st().map_unverified, "... and the status says so");
    const RoverdWitness& wit = r.svc->roverd_witness();
    check(wit.have && wit.synced && wit.seq > 0 && wit.intent_seq == 0, "the service keeps roverd's evidence from State: its count and no command relayed");
    const std::int64_t before = r.now;
    check(wit.unchanged_since(before), "... the same until now");
    r.intents_relayed = 3;
    r.run(0.2);
    check(r.svc->roverd_witness().intent_seq == 3, "... and sees a relayed command");
    check(!wit.unchanged_since(before) && wit.unchanged_since(r.now), "... and when: on the clock the States come on");
    check(wit.instance == 0xfedcba9876543210ULL && wit.motion_commands == 4, "... and keeps roverd's instance and its count of commands");
    r.command(mw::kCmdExplore);
    r.run(0.1);
    check(r.st().reply_accepted, "after the operator's word: Explore starts");
  }
  {  // a home fix applied on the continued map: the pose is measured
    Rig r(false, true);
    ready(r);
    r.svc->on_pose_measured("the home marker's fix was applied");
    check(!r.svc->map_unverified() && !r.svc->map_unverified_any(), "a home fix: the map is verified");
    r.run(0.1);
    check(!r.st().map_unverified, "a home fix (or the start-up check agreeing): the status says verified");
    check(!r.svc->restart_requested(), "no restart is asked for by that");
    {
      Rig q2(false, true);
      q2.run(0.1);
      q2.svc->request_restart();
      check(q2.svc->restart_requested(), "the mapper can ask for its own restart (a start whose check failed)");
    }
    r.command(mw::kCmdExplore);
    r.run(0.1);
    check(r.st().reply_accepted, "after a home fix: Explore starts");
    Rig q(false, false);
    ready(q);
    q.command(mw::kCmdConfirmPose);
    q.run(0.1);
    check(q.st().reply_accepted && std::strstr(q.st().reply_text, "already verified") != nullptr, "confirm pose on a verified map: nothing to do");
  }
  {  // a LOST pose is found again by the operator's word, with the rover still (rover-bot#46)
    Rig r(false, false);
    r.pose_flags = kFlagLost;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefPoseLost && std::strstr(r.st().reply_text, "confirm position") != nullptr, "a lost pose: Explore refused, the text says how to go on");
    r.command(mw::kCmdConfirmPose, "", nullptr, 0, false, "tom");
    r.run(0.1);
    check(r.st().reply_accepted && r.actions.declared == 1 && r.actions.declared_home == 0 && r.actions.declared_by == "tom", "confirm pose on a lost pose: the filter is told (once, by whom), not at home");
    r.pose_flags = 0;  // (the filter's flag clears with the fix: the next pose frame says so)
    r.run(0.2);
    r.command(mw::kCmdExplore);
    r.run(0.1);
    check(r.st().reply_accepted, "after the lost pose is cleared: Explore starts");
    Rig w(false, false);  // the rover moving: refused, nothing declared
    w.pose_flags = kFlagLost;
    ready(w);
    w.pose_v = 0.1;
    w.run(0.2, true);
    w.command(mw::kCmdConfirmPose);
    w.run(0.1);
    check(!w.st().reply_accepted && w.actions.declared == 0 && std::strstr(w.st().reply_text, "moving") != nullptr, "a moving rover: the word is refused, nothing declared");
    Rig h(false, true);  // at home: on a home-marker map, for a map that is unverified and one that is lost
    h.pose_flags = kFlagLost;
    ready(h);
    h.command(mw::kCmdConfirmPose, "", nullptr, 0, true, "tom");
    h.run(0.1);
    check(h.st().reply_accepted && h.actions.declared_home == 1 && !h.svc->map_unverified(), "confirm pose at home: declared at home, the map verified");
    Rig v(false, false);  // at home on a verified, not lost map: the frame is still moved (the rover is on the marker)
    ready(v);
    v.command(mw::kCmdConfirmPose, "", nullptr, 0, true);
    v.run(0.1);
    check(v.st().reply_accepted && v.actions.declared_home == 1, "at home on a verified map: the pose is set to the origin all the same");
    Rig o(false, true);  // a map whose origin is not the marker
    o.actions.map_at_home = false;
    ready(o);
    o.command(mw::kCmdConfirmPose, "", nullptr, 0, true);
    o.run(0.1);
    check(!o.st().reply_accepted && o.svc->map_unverified() && std::strstr(o.st().reply_text, "not the home marker") != nullptr, "at home on a map that is not a marker map: refused, still unverified");
    Rig u(false, true);  // unverified and not lost, not at home: no declaration (the pose stays as the filter has it)
    ready(u);
    u.command(mw::kCmdConfirmPose);
    u.run(0.1);
    check(u.st().reply_accepted && u.actions.declared == 0, "unverified but not lost: the word clears the refusal and the filter is not touched");
    Rig b(true, false);  // not while a run is on
    b.pose_flags = kFlagLost;
    ready(b);
    b.run(0.5);
    b.command(mw::kCmdConfirmPose, "", nullptr, 0, true);
    b.run(0.1);
    check(!b.st().reply_accepted && b.actions.declared == 0, "a word during a run: refused");
  }
  {  // not while a run is on
    Rig r(true, true);
    ready(r);
    r.run(0.5);
    r.command(mw::kCmdConfirmPose);
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBusy && r.svc->map_unverified(), "confirm pose while a run is on: refused, still unverified");
  }
  {
    Rig r;
    ready(r);
    mw::LimitsIn l;
    l.has_box = true;
    l.box_min_x = 0;
    l.box_min_y = 0;
    l.box_max_x = 0.2f;
    l.box_max_y = 0.2f;
    r.command(mw::kCmdExplore, "", &l);
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefBadLimits, "a box that is too small: refused");
    l.box_max_x = l.box_max_y = 3;
    l.box_min_x = l.box_min_y = 1;  // the robot is at 0, 0: outside
    r.command(mw::kCmdExplore, "", &l);
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefBadLimits &&
              std::strcmp(r.st().reply_text, "the robot is at (0.0, 0.0), outside the explore box (1 1 3 3): clear the box or give one that contains it") == 0,
          "a box without the robot: refused, saying where the robot is, the box and what to do");
    check(std::strcmp(r.st().end_text, r.st().reply_text) == 0, "the status carries the same text");
    mw::LimitsIn s;
    s.speed_cap_mps = 2.0f;
    r.command(mw::kCmdExplore, "", &s);
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefBadLimits, "a speed cap that is too high: refused");
    check(r.n.take == 0, "none of these took control");
  }
  {
    Rig r;
    r.state_on = false;
    r.run(0.1, true);
    r.command(mw::kCmdExplore);
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefRobotUnfit, "no State: refused as unfit");
  }
}

// rover-bot#148: with no box asked a run starts wherever the robot stands, in a box that holds it.
void test_default_box() {
  {  // rover-bot#193: no box asked and no default configured: no box, in the status and in the run
    Rig r;
    r.px = 7.7;
    r.py = -1.0;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.3);
    check(r.st().reply_accepted && r.st().state == mw::kStateExploring, "no box asked, none configured, the robot 7.7 m out: accepted");
    check(!r.st().has_box && r.st().box_min_x == 0 && r.st().box_max_x == 0, "the status says no box (has_box false)");
  }
  {  // a start with no box and a hall of 20 m (the old default box ended at 3 m, widened to 23 m): the planner's rectangle covers it all, growing
    Rig r;
    for (int c = 0; c < 400; ++c) r.grid.add(c, 10, -20);
    r.px = 1;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.3);
    check(r.st().reply_accepted && !r.st().has_box, "a long map, no box: accepted, has_box false");
  }
  {  // no box asked, a default configured: the old rule, has_box true
    Rig r;
    r.with_default_box(true);
    r.px = 7.7;
    r.py = -1.0;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.3);
    check(r.st().reply_accepted && r.st().has_box && r.st().box_max_x == 10.7f, "a configured default is widened as before and in force");
  }
  {  // a box asked for is kept as asked whether or not a default is configured, and its refusal stands
    for (int cfgd = 0; cfgd < 2; ++cfgd) {
      Rig r;
      r.with_default_box(cfgd == 1);
      ready(r);
      mw::LimitsIn l;
      l.has_box = true;
      l.box_min_x = -1;
      l.box_min_y = -1;
      l.box_max_x = 2;
      l.box_max_y = 2;
      r.command(mw::kCmdExplore, "", &l);
      r.run(0.3);
      check(r.st().reply_accepted && r.st().has_box && r.st().box_min_x == -1 && r.st().box_max_x == 2 && r.st().box_max_y == 2, "an asked box is kept exactly");
    }
  }
  {  // go home: no box when none is configured
    Rig r;
    r.px = 7.7;
    ready(r);
    r.command(mw::kCmdGoHome);
    r.run(0.3);
    check(r.st().reply_refusal != mw::kRefBadLimits, "go home with no box is not refused for one");
  }
  {  // the robot far down a hall (7.7 m from the origin): accepted, the box in force holds it, the origin's default box too
    Rig r;
    r.with_default_box(true);
    r.px = 7.7;
    r.py = -1.0;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.3);
    check(r.st().reply_accepted && r.st().state == mw::kStateExploring, "no box, the robot 7.7 m out: accepted");
    check(r.st().has_box && r.st().box_min_x == -3 && r.st().box_max_x == 10.7f && r.st().box_min_y == -4 && r.st().box_max_y == 3,
          "the box in force is the default widened by 3 m around the robot");
  }
  {  // a known map far from the origin widens it too (tiles: 64 cells of 5 cm = 3.2 m)
    Rig r;
    r.with_default_box(true);
    for (int c = 0; c < 400; ++c) r.grid.add(c, 10, -20);  // a hall from x = 0 to 20 m, y = 0.5 m
    r.px = 1;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.3);
    check(r.st().reply_accepted && r.st().box_max_x >= 23.0f && r.st().box_min_x == -3, "the known map's extent widens the box");
  }
  {  // the robot far past the 40 m cap: still holds it, never longer than 40 m
    Rig r;
    r.with_default_box(true);
    r.px = 60;
    r.py = 0;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.3);
    check(r.st().reply_accepted && r.st().box_max_x - r.st().box_min_x <= 40.0001f && r.st().box_min_x <= 57 && r.st().box_max_x >= 63, "capped at 40 m, the robot inside");
  }
  {  // go home asks for no box either
    Rig r;
    r.px = 7.7;
    ready(r);
    r.command(mw::kCmdGoHome);
    r.run(0.3);
    check(r.st().reply_refusal != mw::kRefBadLimits, "go home from 7.7 m is not refused for a box");
  }
  {  // the pure rule
    const BoxRect base;  // -3 -3 3 3
    BoxRect b = default_explore_box(base, 0, 0, 3, nullptr);
    check(b.x0 == -3 && b.y0 == -3 && b.x1 == 3 && b.y1 == 3, "at home, no map: the default, unchanged");
    b = default_explore_box(base, -10, 8, 3, nullptr);
    check(b.x0 == -13 && b.x1 == 3 && b.y0 == -3 && b.y1 == 11, "robot off to the south-west: union with its margin");
    b = default_explore_box(base, 100, 0, 3, nullptr);
    check(b.x1 - b.x0 == 40 && b.x0 <= 97 && b.x1 >= 103 && b.y0 == -3 && b.y1 == 3, "a start 100 m out: a 40 m window with the robot and its margin");
    check(b.contains(100, 0), "... holding the robot");
    b = default_explore_box(base, 0, 0, 5, nullptr);
    check(b.x0 == -5 && b.x1 == 5, "a larger margin widens the default");
  }
  {  // the refusal text fits the wire's 120 bytes at its longest
    char t[mw::kMaxText + 1];
    box_refusal_text(t, sizeof t, -12.34, -10.56, BoxRect{-12.5, -10.25, 12.5, 10.75});
    check(std::strlen(t) < mw::kMaxText && std::strstr(t, "contains it") != nullptr, "the longest refusal text is whole");
  }
}

void test_run_and_a_persons_take() {
  Rig r;
  ready(r);
  mw::LimitsIn l;
  l.has_box = true;
  l.box_min_x = -2;
  l.box_min_y = -2;
  l.box_max_x = 2;
  l.box_max_y = 2;
  l.time_limit_s = 90;
  l.speed_cap_mps = 0.1f;
  r.command(mw::kCmdExplore, "", &l);
  r.run(0.3);
  check(r.st().reply_accepted && r.st().state == mw::kStateExploring, "accepted: exploring");
  check(!r.svc->quiescent() && r.n.take == 1, "it asked for control once");
  check(r.st().time_limit_s == 90 && r.st().speed_cap_mps == 0.1f && r.st().has_box && r.st().box_max_x == 2, "the limits in force");
  r.command(mw::kCmdExplore);
  r.run(0.1);
  check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefAlreadyExploring && r.st().state == mw::kStateExploring,
        "a second start while exploring is refused and the run goes on");
  r.grant();
  r.run(0.5);
  check(r.svc->holding() && r.n.intent > 5, "granted: Intents go out");
  const int takes = r.n.take;
  // a person takes control
  r.holder = "pad";
  r.run(0.1, true);
  const int intents = r.n.intent;
  r.run(1.0);
  check(r.st().state == mw::kStateEnded && r.st().end_reason == mw::kEndStoppedByPerson, "a person's TAKE ends the run");
  check(std::strstr(r.st().end_text, "pad") != nullptr, "and says who");
  check(r.n.intent == intents && r.n.release == 0 && r.n.home == 0, "no Intent, RELEASE or HOME after it saw the new holder");
  r.holder = "";
  r.run(0.2, true);  // the person lets go
  r.run(5.0);
  check(r.n.take == takes && r.st().state == mw::kStateEnded && r.svc->quiescent(), "it does not resume by itself");
  check(r.svc->ended() && !r.svc->holding(), "ended, not holding");
}

void test_stop_request_releases() {
  Rig r;
  ready(r);
  r.command(mw::kCmdExplore);
  r.run(0.2);
  r.grant();
  r.run(0.5);
  check(r.svc->holding(), "holding");
  r.command(mw::kCmdStopExploring);
  r.run(0.1);
  check(r.st().reply_accepted && r.st().reply_kind == mw::kCmdStopExploring, "the stop is accepted");
  check(r.st().activity == mw::kActFinishing, "finishing: zero, HOME, RELEASE");
  r.run(10.0, false);
  check(r.st().state == mw::kStateEnded && r.st().end_reason == mw::kEndStoppedByRequest, "ended by the request");
  check(r.n.release == 1 && r.n.home >= 1, "HOME and RELEASE were sent");
  r.command(mw::kCmdStopExploring);
  r.run(0.1);
  check(!r.st().reply_accepted && std::strcmp(r.st().reply_text, "not exploring") == 0, "stop when not exploring: not accepted");
}

// A start sent right after a run ended, before the ControlState that says the run released control (2026-12-22: GO_HOME was refused as "held by
// roverslam-explore"): it is accepted, and control is taken only once nobody holds it.
void test_a_start_before_our_own_release_is_heard() {
  for (const std::uint32_t kind : {mw::kCmdExplore, mw::kCmdGoHome}) {
    Rig r(false, false, true, true);
    r.holder = r.parts.config.controller_id;
    ready(r);
    r.command(kind);
    r.run(0.5);
    check(r.st().reply_accepted && r.st().state != mw::kStateEnded && r.n.take == 0, "our own lease not yet released: accepted, nothing taken while it is held");
    r.holder = "";
    r.run(0.1, true);
    check(r.n.take == 1 && r.st().state != mw::kStateEnded, "released: control is taken");
  }
  {  // someone else takes it first: never taken from them
    Rig r;
    r.holder = r.parts.config.controller_id;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.2);
    r.holder = "pad";
    r.run(0.2, true);
    check(r.st().state == mw::kStateEnded && r.st().refusal == mw::kRefControlHeld && std::strstr(r.st().end_text, "pad") != nullptr && r.n.take == 0,
          "a person took control meanwhile: refused, no Take");
  }
  {  // it is never released: the run gives up after ready_wait_s
    Rig r;
    r.holder = r.parts.config.controller_id;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(r.parts.config.ready_wait_s + 0.5);
    check(r.st().state == mw::kStateEnded && r.st().refusal == mw::kRefControlHeld && r.n.take == 0, "never released: refused after ready_wait_s, no Take");
  }
  {  // a Stop latched over our own lease
    Rig r;
    r.holder = r.parts.config.controller_id;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.2);
    r.stopped = true;
    r.run(0.2, true);
    check(r.st().state == mw::kStateEnded && r.n.take == 0, "a Stop meanwhile ends it, no Take");
  }
}

void test_a_holder_appearing_during_the_take() {
  Rig r;
  ready(r);
  r.command(mw::kCmdExplore);
  r.run(0.1);
  r.holder = "pad";  // someone took control between the check and the Take
  r.run(0.2, true);
  r.run(0.2);
  check(r.st().state == mw::kStateEnded && r.st().end_reason == mw::kEndRefused && r.st().refusal == mw::kRefControlHeld,
        "control not granted: held by a person: refused");
}

void test_save_and_new_map() {
  Rig r;
  ready(r);
  r.command(mw::kCmdSaveMap, "kitchen");
  r.run(0.1);
  check(r.st().reply_accepted && r.actions.saves == 1 && r.actions.last_name == "kitchen", "a save goes to the keeper");
  check(std::strcmp(r.st().map_name, "kitchen") == 0 && r.st().saved_revision == 1, "the status has the name and revision");
  r.command(mw::kCmdSaveMap, "   ");
  r.run(0.1);
  check(r.st().reply_refusal == mw::kRefBadName && r.actions.saves == 1, "a blank name is refused");
  r.command(mw::kCmdSaveMap, "bad\tname");
  r.run(0.1);
  check(r.st().reply_refusal == mw::kRefBadName, "a control character is refused");
  const std::string long_name(65, 'a');
  r.command(mw::kCmdSaveMap, long_name.c_str());
  r.run(0.1);
  check(r.st().reply_refusal == mw::kRefBadName, "65 characters are refused");
  r.command(mw::kCmdSaveMap, "\xc3\xa4\xc3\xa4");  // two characters, four bytes
  r.run(0.1);
  check(r.st().reply_accepted, "a name counts characters, not bytes");
  r.actions.store_ok = false;
  r.command(mw::kCmdSaveMap, "again");
  r.run(0.1);
  check(!r.st().reply_accepted && std::strstr(r.st().reply_text, "disk full") != nullptr, "a failed save says why");
  r.command(mw::kCmdNewMap);
  r.run(0.1);
  check(r.st().reply_accepted && r.actions.new_maps == 1 && r.svc->restart_requested(), "a new map: the marker is written and a restart asked for");
  r.command(mw::kCmdExplore);
  r.run(0.1);
  check(r.st().reply_refusal == mw::kRefBusy, "no run starts while roverslam is restarting");
  Rig s(false, false, false);
  ready(s);
  s.command(mw::kCmdSaveMap, "x");
  s.run(0.1);
  check(s.st().reply_refusal == mw::kRefNoMapStore, "no maps directory: save refused as such");
  s.command(mw::kCmdNewMap);
  s.run(0.1);
  check(s.st().reply_refusal == mw::kRefNoMapStore && !s.svc->restart_requested(), "no maps directory: new map refused as such");
  // a new map while exploring: busy
  Rig e;
  ready(e);
  e.command(mw::kCmdExplore);
  e.run(0.2);
  e.command(mw::kCmdNewMap);
  e.run(0.1);
  check(e.st().reply_refusal == mw::kRefBusy && e.actions.new_maps == 0, "new map while exploring: busy");
  e.command(mw::kCmdSaveMap, "while driving");
  e.run(0.1);
  check(e.st().reply_accepted && e.actions.saves == 1, "a save while exploring is fine");
}

void test_a_request_acts_once() {
  Rig r;
  ready(r);
  r.command(mw::kCmdSaveMap, "once", nullptr, 777);
  r.command(mw::kCmdSaveMap, "once", nullptr, 777);
  r.run(0.2);
  check(r.actions.saves == 1, "the same request id is acted on once");
}

void test_start_now() {
  Rig r(true);
  r.run(0.1);
  check(r.st().state == mw::kStateExploring && !r.svc->quiescent(), "--explore: a run begins with the service");
  check(r.st().reply_to == 0, "and nobody asked: no reply");
  r.run(0.2, true);
  r.grant();
  check(r.n.take == 1, "it asked for control");
  // shutdown while it holds control
  r.run(0.5);
  r.svc->request_end();
  r.run(10.0);
  check(r.svc->quiescent() && r.st().end_reason == mw::kEndShutdown && r.n.release == 1, "shutdown: HOME and RELEASE, then quiet");
  Rig i;  // an idle service has nothing to wait for at shutdown
  i.run(0.1);
  i.svc->request_end();
  i.run(0.1);
  check(i.svc->quiescent() && !i.svc->ended(), "an idle service is quiescent at shutdown and no run ended");
}

// What the run's recording is told (run_observer.hpp): a start by command, with the limits it asked for and those in force, and the end with
// its reason; a refused start tells nobody; a note from the observer is in the answer; a run that is not recorded still runs.
struct FakeObserver : RunObserver {
  int begins = 0, ends = 0;
  RunBegin b;
  RunEnd e;
  std::string note, dir;
  std::string run_begin(const RunBegin& rb, std::string* n) override {
    ++begins;
    b = rb;
    *n = note;
    return dir;
  }
  void run_end(const RunEnd& re) override {
    ++ends;
    e = re;
  }
};

void test_the_observer_is_told() {
  Rig r;
  FakeObserver obs;
  r.svc->set_run_observer(&obs);
  ready(r);
  r.holder = "pad";
  r.run(0.1, true);
  r.command(mw::kCmdExplore);
  r.run(0.1);
  check(obs.begins == 0 && !r.st().reply_accepted, "a refused start is not a run: the observer is not told");
  r.holder = "";
  r.run(0.1, true);
  mw::LimitsIn l;
  l.has_box = true;
  l.box_min_x = -2;
  l.box_min_y = -1;
  l.box_max_x = 2;
  l.box_max_y = 3;
  l.time_limit_s = 90;
  l.speed_cap_mps = 0.1f;
  obs.note = "NOT recorded: cannot create /x: Permission denied";
  r.command(mw::kCmdExplore, "", &l, 777);
  r.run(0.3);
  check(obs.begins == 1 && obs.b.by_command && obs.b.request_id == 777, "told of a run's start by command, with its id");
  check(obs.b.has_box_asked && obs.b.box_asked[0] == -2 && obs.b.box_asked[3] == 3 && obs.b.time_asked_s == 90 && obs.b.speed_asked_mps == 0.1f,
        "what the command asked for");
  check(obs.b.box[0] == -2 && obs.b.box[2] == 2 && obs.b.time_limit_s == 90 && obs.b.cruise_mps <= 0.1 + 1e-6, "what is in force");
  check(r.st().reply_accepted && std::strstr(r.st().reply_text, "NOT recorded") != nullptr && r.st().state == mw::kStateExploring,
        "a run that is not recorded goes on, and the answer says so");
  check(obs.ends == 0, "not ended yet");
  r.grant();
  r.run(0.5);
  r.command(mw::kCmdStopExploring);
  r.run(10.0);
  check(obs.ends == 1 && obs.e.end == mw::kEndStoppedByRequest && obs.e.end_name == "stopped_by_request" && obs.e.elapsed_s > 0.5,
        "told of the end, with its reason");
  // a run with a directory gets its own trace there (a directory of this test's own, under $TMPDIR, which pi-test gives each test)
  const char* base = std::getenv("TMPDIR");
  std::string tmpl = std::string(base != nullptr && *base != '\0' ? base : "/tmp") + "/explore-service.XXXXXX";
  check(mkdtemp(tmpl.data()) != nullptr, "a scratch directory for the run's trace");
  const std::string trace = tmpl + "/explore-trace.csv";
  Rig t;
  FakeObserver o2;
  o2.dir = tmpl;
  t.svc->set_run_observer(&o2);
  ready(t);
  t.command(mw::kCmdExplore);
  t.run(0.3);
  check(std::strcmp(t.st().reply_text, "exploring") == 0, "no note: the plain answer");
  t.grant();
  t.run(1.0);
  t.command(mw::kCmdStopExploring);
  t.run(10.0);
  std::FILE* f = std::fopen(trace.c_str(), "r");
  check(f != nullptr, "the run's trace is in the directory the observer gave");
  if (f != nullptr) {
    char line[256] = {0};
    check(std::fgets(line, sizeof line, f) != nullptr && std::strncmp(line, "t_s,phase,x,y", 13) == 0, "with its header");
    int rows = 0;
    while (std::fgets(line, sizeof line, f) != nullptr) ++rows;
    check(rows > 3, "and rows");
    std::fclose(f);
    std::remove(trace.c_str());
  }
  std::remove((tmpl + "/explore-decisions.csv").c_str());
  rmdir(tmpl.c_str());
}

// rover-bot#240 gap 5: a run configured for the time-of-flight sensor (slam_range_sensor = tof: a 30 degree sweep, a 0.65 m look, the sensor's stop) takes the
// sensor's settings only while its frames arrive; with none it takes the camera's sweep, look and stop, is labelled "camera", and the answer says so.
void test_the_tof_settings_need_frames() {
  const auto rig = [](bool with_fallback) {
    std::unique_ptr<Rig> r(new Rig());
    r->parts.config.tof_range = true;
    r->parts.config.camera_range = true;
    r->parts.config.sweep_half_deg = 30;  // the sensor's
    r->parts.config.look_r_m = 0.65;
    r->parts.tof_fallback.have = with_fallback;
    r->parts.tof_fallback.sweep_half_deg = 45;  // the camera's
    r->parts.tof_fallback.look_r_m = 0.4;
    r->svc.reset(new ExploreService(r->parts));
    r->svc->set_actions(&r->actions);
    return r;
  };
  {  // frames arriving: the sensor's settings, labelled "tof", the plain answer
    auto r = rig(true);
    TofPresence tp;
    FakeObserver obs;
    tp.set_expected(true);
    r->svc->set_tof_presence(&tp);
    r->svc->set_run_observer(&obs);
    ready(*r);
    tp.note_frame(r->now);
    r->command(mw::kCmdExplore);
    r->run(0.1);
    check(r->st().reply_accepted && std::strcmp(r->st().reply_text, "exploring") == 0, "frames arriving: the plain answer");
    check(obs.b.range_sensor == std::string("tof") && r->svc->explorer()->config().tof_range && r->svc->explorer()->config().sweep_half_deg == 30 &&
              r->svc->explorer()->config().look_r_m == 0.65,
          "the run is the sensor's: tof, its 30 degree sweep and 0.65 m look");
    check(obs.b.tof.find("ToF on") == 0, "and the recording says the sensor is on");
  }
  {  // the reader is on and has given nothing: the camera's settings, said so
    auto r = rig(true);
    TofPresence tp;
    FakeObserver obs;
    tp.set_expected(true);
    tp.set_reader(false, 4, 4, 0, 5);
    r->svc->set_tof_presence(&tp);
    r->svc->set_run_observer(&obs);
    ready(*r);
    r->command(mw::kCmdExplore);
    r->run(0.1);
    check(r->st().reply_accepted && std::strstr(r->st().reply_text, "ToF absent: no ranging frame yet (starts 4, failed 4") != nullptr &&
              std::strstr(r->st().reply_text, "camera's rules") != nullptr,
          "no frame: the answer says the sensor is absent and the camera's rules are in force");
    const ExploreConfig& c = r->svc->explorer()->config();
    check(!c.tof_range && c.camera_range && c.sweep_half_deg == 45 && c.look_r_m == 0.4, "the run has the camera's sweep, look and stop");
    check(obs.b.range_sensor == std::string("camera") && obs.b.tof.find("ToF absent") == 0, "labelled camera, with the sensor's state in the recording");
  }
  {  // frames that stopped: failed, the same
    auto r = rig(true);
    TofPresence tp;
    tp.set_expected(true);
    tp.note_frame(r->now - 5000000000LL);
    r->svc->set_tof_presence(&tp);
    ready(*r);
    r->command(mw::kCmdExplore);
    r->run(0.1);
    check(std::strstr(r->st().reply_text, "ToF FAILED: no frame for") != nullptr && !r->svc->explorer()->config().tof_range, "frames that stopped: failed, and the camera's rules");
  }
  {  // no reader at all (slam_tof_read off): the same, "ToF off"
    auto r = rig(true);
    TofPresence tp;
    r->svc->set_tof_presence(&tp);
    ready(*r);
    r->command(mw::kCmdExplore);
    r->run(0.1);
    check(std::strstr(r->st().reply_text, "ToF off") != nullptr && !r->svc->explorer()->config().tof_range, "no reader: 'ToF off' and the camera's rules");
  }
}

// robo-control#205: the mapper's judgment of each sensor is in every status, idle too, and a no-gyro run is marked for as long as it runs.
void test_the_status_carries_each_sensors_state() {
  const auto find = [](const mw::StatusOut& s, std::uint32_t kind) -> const mw::StatusOut::SensorOut* {
    for (std::size_t i = 0; i < s.n_sensors; ++i)
      if (s.sensors[i].kind == kind) return &s.sensors[i];
    return nullptr;
  };
  {  // no presence set anywhere: nothing is said (the console reads "unknown")
    Rig r;
    r.svc.reset(new ExploreService(r.parts));
    r.svc->set_actions(&r.actions);
    ready(r);
    check(r.st().n_sensors == 0 && !r.st().no_gyro_run, "no presence to ask: no sensor is judged, no no-gyro run");
  }
  std::unique_ptr<Rig> r(new Rig());
  r->parts.gyro.expected = true;
  r->parts.gyro.window_ns = 1500000000;
  r->svc.reset(new ExploreService(r->parts));
  r->svc->set_actions(&r->actions);
  r->gyro_ok = false;
  ImuPresence imu;
  TofPresence tp;
  tp.set_expected(true);
  tp.set_reader(false, 3, 3, 0, 5);
  r->svc->set_imu_presence(&imu);
  r->svc->set_tof_presence(&tp);
  ready(*r);
  const mw::StatusOut::SensorOut* g = find(r->st(), mw::kSensorGyro);
  const mw::StatusOut::SensorOut* t = find(r->st(), mw::kSensorTof);
  check(g != nullptr && g->state == mw::kSensorAbsent && std::strcmp(g->reason, "no report in 1.5 s") == 0, "idle: the IMU is configured and silent: gyro absent, with the reason");
  check(t != nullptr && t->state == mw::kSensorAbsent && std::strstr(t->reason, "no ranging frame yet") != nullptr, "idle: the sensor never ranged: time-of-flight absent");
  check(!r->st().no_gyro_run, "idle: no run, no no-gyro mark");
  r->command(mw::kCmdExplore);
  r->run(0.3);
  check(r->st().state == mw::kStateExploring && r->st().no_gyro_run, "a run on a silent IMU is marked no-gyro while it runs");
  imu.note(r->now);  // the IMU comes back mid-run: the gyro is judged present, the run stays what it began as
  tp.note_frame(r->now);
  r->run(0.1);
  g = find(r->st(), mw::kSensorGyro);
  t = find(r->st(), mw::kSensorTof);
  check(g != nullptr && g->state == mw::kSensorPresent && t != nullptr && t->state == mw::kSensorPresent, "reports and frames arriving: both present");
  check(r->st().no_gyro_run, "and the run that began without the gyro is still marked");
  r->run(4.0);  // the frames stop: failed
  t = find(r->st(), mw::kSensorTof);
  check(t != nullptr && t->state == mw::kSensorFailed && std::strstr(t->reason, "no frame for") != nullptr, "frames that stopped: time-of-flight failed");
  {  // not configured: reported as such
    std::unique_ptr<Rig> q(new Rig());
    q->parts.gyro.expected = false;
    q->svc.reset(new ExploreService(q->parts));
    q->svc->set_actions(&q->actions);
    ImuPresence none;
    TofPresence off;
    q->svc->set_imu_presence(&none);
    q->svc->set_tof_presence(&off);
    ready(*q);
    const mw::StatusOut::SensorOut* a = find(q->st(), mw::kSensorGyro);
    const mw::StatusOut::SensorOut* b = find(q->st(), mw::kSensorTof);
    check(a != nullptr && a->state == mw::kSensorNotConfigured && b != nullptr && b->state == mw::kSensorNotConfigured, "no IMU and no reader configured: both not configured");
  }
  {  // the camera (rover-bot#240 gap 7, robo-control#205 Next 2): absent before its first frame, present with live frames, failed when what comes is stale
    std::unique_ptr<Rig> q(new Rig());
    q->svc.reset(new ExploreService(q->parts));
    q->svc->set_actions(&q->actions);
    CameraPresence cam;
    cam.set_expected(true);
    q->svc->set_camera_presence(&cam);
    ready(*q);
    const mw::StatusOut::SensorOut* c = find(q->st(), mw::kSensorCamera);
    check(c != nullptr && c->state == mw::kSensorAbsent && std::strcmp(c->reason, "no frame yet") == 0, "camera: no frame yet: absent");
    check(find(q->st(), mw::kSensorGyro) == nullptr && find(q->st(), mw::kSensorTof) == nullptr, "camera: the sensors nobody judges are left out");
    cam.note_live(q->now, q->now);
    q->run(0.1);
    c = find(q->st(), mw::kSensorCamera);
    check(c != nullptr && c->state == mw::kSensorPresent && c->reason[0] == '\0', "camera: a live frame: present");
    for (int k = 0; k < 30; ++k) {  // frames keep coming, each 2 s old (a status goes out on the change, the reason with the next one)
      cam.note_stale(q->now, 2000000000LL);
      q->run(0.1);
    }
    c = find(q->st(), mw::kSensorCamera);
    check(c != nullptr && c->state == mw::kSensorFailed && std::strstr(c->reason, "frames stale: 2.0 s old") != nullptr, "camera: only stale frames: failed, and why");
    cam.note_live(q->now, q->now);
    q->run(0.1);
    c = find(q->st(), mw::kSensorCamera);
    check(c != nullptr && c->state == mw::kSensorPresent, "camera: live again: present");
  }
}

// rover-bot#240: "present" is a report that arrived. With the IMU configured and silent, a run goes ahead in a declared no-gyro mode (the answer, the
// observer's recording line), or is refused with slam_require_imu; a gyro seen in the service's lifetime and away now is today's behaviour (carried).
void test_the_gyro_presence() {
  const auto rig = [](bool require) {
    std::unique_ptr<Rig> r(new Rig());
    r->parts.gyro.expected = true;
    r->parts.gyro.require = require;
    r->parts.gyro.window_ns = 1500000000;
    r->svc.reset(new ExploreService(r->parts));
    r->svc->set_actions(&r->actions);
    r->gyro_ok = false;  // (the filter has no gyro frames: the IMU is silent)
    return r;
  };
  {  // silent and never seen, not required: the run goes ahead, declared
    auto r = rig(false);
    ImuPresence pres;
    FakeObserver obs;
    r->svc->set_imu_presence(&pres);
    r->svc->set_run_observer(&obs);
    ready(*r);
    r->command(mw::kCmdExplore);
    r->run(0.3);
    check(r->st().reply_accepted && r->st().state == mw::kStateExploring, "a silent IMU, slam_require_imu off: the run goes ahead");
    check(std::strstr(r->st().reply_text, "NO GYRO: imu absent: no report in 1.5 s") != nullptr, "and the answer says: imu absent, no report in 1.5 s");
    check(std::strstr(r->st().reply_text, "tilt stop") != nullptr, "and which protections are off");
    check(obs.begins == 1 && obs.b.gyro.find("imu absent: no report in 1.5 s") != std::string::npos && obs.b.gyro.find("gyro heading hold") != std::string::npos,
          "the recording's run line says so, with the table");
    check(r->svc->explorer() != nullptr && !r->svc->explorer()->gyro_ever_seen(), "the explorer's gyro hold and limit stay off (never seen)");
  }
  {  // required: refused, with the reason, and no run
    auto r = rig(true);
    ImuPresence pres;
    FakeObserver obs;
    r->svc->set_imu_presence(&pres);
    r->svc->set_run_observer(&obs);
    ready(*r);
    r->command(mw::kCmdExplore);
    r->run(0.2);
    check(!r->st().reply_accepted && r->st().reply_refusal == mw::kRefRobotUnfit && std::strstr(r->st().reply_text, "slam_require_imu") != nullptr,
          "slam_require_imu on, IMU silent: refused as unfit, naming the setting");
    check(r->st().end_reason == mw::kEndRefused && obs.begins == 0 && r->svc->quiescent(), "no run, no recording");
  }
  {  // answering: a plain answer, "gyro on" in the recording
    auto r = rig(true);
    ImuPresence pres;
    FakeObserver obs;
    r->svc->set_imu_presence(&pres);
    r->svc->set_run_observer(&obs);
    ready(*r);
    pres.note(r->now - 200000000);
    r->command(mw::kCmdExplore);
    r->run(0.1);
    check(r->st().reply_accepted && std::strcmp(r->st().reply_text, "exploring") == 0, "an IMU that answered 0.2 s ago: the plain answer, even with slam_require_imu on");
    check(obs.b.gyro == "gyro on", "and the recording says 'gyro on'");
  }
  {  // seen, then away: today's behaviour, carried to the run
    auto r = rig(false);
    ImuPresence pres;
    r->svc->set_imu_presence(&pres);
    pres.note(r->now - 30000000000LL);
    ready(*r);
    r->command(mw::kCmdExplore);
    r->run(0.2);
    check(r->st().reply_accepted && std::strstr(r->st().reply_text, "gyro AWAY") != nullptr, "an IMU seen 30 s ago and silent now: the answer says it is away");
    check(r->svc->explorer() != nullptr && r->svc->explorer()->gyro_ever_seen(), "and the run knows it was seen: the hold and the 9 s end apply");
  }
  {  // no IMU configured, no simulated gyro: declared as well
    std::unique_ptr<Rig> r(new Rig());
    r->parts.gyro.expected = false;
    r->svc.reset(new ExploreService(r->parts));
    r->svc->set_actions(&r->actions);
    ImuPresence pres;
    r->svc->set_imu_presence(&pres);
    ready(*r);
    r->command(mw::kCmdExplore);
    r->run(0.2);
    check(r->st().reply_accepted && std::strstr(r->st().reply_text, "NO GYRO: no IMU configured") != nullptr, "no IMU configured: a declared no-gyro run");
  }
}

}  // namespace

void test_off_limits() {
  {  // the configured list is the one in force at the start, and the status says it
    Rig r;
    r.parts.config.off_limits.add(1, 1, 1.5, 2);
    r.svc.reset(new ExploreService(r.parts));
    r.svc->set_actions(&r.actions);
    r.run(0.1);
    check(r.st().n_off == 1 && r.st().off_limits[0].min_x == 1.0f && r.st().off_limits[0].max_y == 2.0f, "the configured list in the status");
  }
  Rig r;
  r.run(0.1);
  check(r.st().n_off == 0, "none configured: none in the status");
  const int st0 = r.n.status;
  r.set_off_limits({{1.0f, -0.5f, 2.0f, 0.5f}, {-1.30004f, 0.2f, -1.0f, 0.6f}});
  r.run(0.1);
  check(r.st().reply_accepted && r.st().reply_kind == mw::kCmdSetOffLimits && !std::strcmp(r.st().reply_text, "2 off-limits rectangles in force"),
        "a set of two: accepted");
  check(r.st().n_off == 2 && r.st().off_limits[1].min_x == -1.3f && r.st().off_limits[0].max_x == 2.0f, "the status holds them (rounded to 0.1 mm)");
  check(r.actions.off_sets == 1 && r.actions.off.size() == 2, "the map's keeping is told");
  check(r.n.status > st0, "a status at once");
  const auto refused = [&](const std::vector<mw::RectIn>& rs, const char* text) {
    r.set_off_limits(rs);
    r.run(0.1);
    char b[600];
    std::snprintf(b, sizeof b, "refused with '%s' (got '%s')", text, r.st().reply_text);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBadOffLimits && !std::strcmp(r.st().reply_text, text), b);
    check(r.st().n_off == 2 && r.actions.off_sets == 1, "a refused set changes nothing");
  };
  refused({{0, 0, 1, 1}, {0, 0, 0.01f, 1}}, "rectangle 2: a side is shorter than 0.02 m");
  refused({{0, 0, 1, 1}, {0, 0, 1, 1}, {0, 0, 0.0199f, 1}}, "rectangle 3: a side is shorter than 0.02 m");
  refused({{std::nanf(""), 0, 1, 1}}, "rectangle 1: a coordinate is not a finite number");
  refused({{0, 0, 1, INFINITY}}, "rectangle 1: a coordinate is not a finite number");
  refused({{0, 0, 1000.5f, 1}}, "rectangle 1: a coordinate is farther than 1000 m");
  refused({{2, 0, 1, 1}}, "rectangle 1: a minimum is above its maximum");
  std::vector<mw::RectIn> many(65, mw::RectIn{0, 0, 1, 1});
  refused(many, "more than 64 rectangles");
  many.resize(64);
  r.set_off_limits(many);
  r.run(0.1);
  check(r.st().reply_accepted && r.st().n_off == 64 && r.actions.off.size() == 64, "64 rectangles: accepted");
  r.set_off_limits({{0, 0, 0.02f, 0.02f}});
  r.run(0.1);
  check(r.st().reply_accepted && r.st().n_off == 1, "a side of exactly 0.02 m: accepted");
  r.set_off_limits({});
  r.run(0.1);
  check(r.st().reply_accepted && !std::strcmp(r.st().reply_text, "no off-limits rectangles") && r.st().n_off == 0 && r.actions.off.size() == 0,
        "the empty list: none");

  // during a run: the explorer takes the list at once (its own thread is the service's)
  Rig x;
  ready(x);
  x.command(mw::kCmdExplore);
  x.run(0.2);
  x.grant();
  x.run(1.0);
  check(x.st().state == mw::kStateExploring, "a run is on");
  x.set_off_limits({{2.0f, 2.0f, 2.5f, 2.5f}});
  x.run(0.1);
  check(x.st().reply_accepted && std::strstr(x.st().reply_text, "for this run too") != nullptr && x.st().n_off == 1, "accepted during a run");
  check(x.svc->explorer() != nullptr && x.svc->explorer()->stats().off_limits_sets == 1, "the run's explorer has it");
  check(x.st().state == mw::kStateExploring, "the run goes on");
}

void test_load_map() {
  {
    Rig r;
    r.run(0.1);
    check(r.st().n_saved == 2 && !std::strcmp(r.st().saved_maps[0], "hall") && !std::strcmp(r.st().saved_maps[1], "kitchen"),
          "the saved maps' names in the status, newest first");
    r.command(mw::kCmdSaveMap, "porch");
    r.run(0.1);
    check(r.st().reply_accepted && r.st().n_saved == 3 && !std::strcmp(r.st().saved_maps[0], "porch"), "a save puts its name first");
    r.command(mw::kCmdLoadMap, "");
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBadName, "no name: refused");
    r.command(mw::kCmdLoadMap, "attic");
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefNoSuchMap && !std::strcmp(r.st().reply_text, "no saved map called 'attic'"),
          "a name no saved map has: refused, naming it");
    check(!r.svc->restart_requested() && r.actions.loads == 0, "... and nothing happens");
    r.command(mw::kCmdLoadMap, "kitchen");
    r.run(0.1);
    check(r.st().reply_accepted && r.st().reply_kind == mw::kCmdLoadMap && std::strstr(r.st().reply_text, "loading 'kitchen'") != nullptr,
          "a saved map's name: accepted");
    check(r.svc->restart_requested() && r.actions.loaded == "kitchen", "roverslam restarts for it");
    r.command(mw::kCmdLoadMap, "hall");
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBusy && r.actions.loads == 1, "a second load while restarting: busy");
    check(r.actions.at_home.empty(), "a plain load carries no word about the home marker");
  }
  {  // load --at-home: the operator's word that the rover is on the marker travels to the next start, with who said it
    Rig r;
    r.run(0.1);
    r.command(mw::kCmdLoadMap, "kitchen", nullptr, 0, true, "tom@desk console");
    r.run(0.1);
    check(r.st().reply_accepted && std::strstr(r.st().reply_text, "at home") != nullptr, "load at home: accepted, and says so");
    check(r.actions.loaded == "kitchen" && r.actions.at_home == "tom@desk console" && r.svc->restart_requested(), "... the requester is handed on, roverslam restarts");
  }
  {  // at home with no name on the command: still logged as someone
    Rig r;
    r.run(0.1);
    r.command(mw::kCmdLoadMap, "hall", nullptr, 0, true);
    r.run(0.1);
    check(r.st().reply_accepted && r.actions.at_home == "(unnamed requester)", "load at home without a requester: logged as unnamed");
  }
  {  // refused while a run is on, as any load
    Rig r;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.2);
    r.command(mw::kCmdLoadMap, "hall", nullptr, 0, true, "tom");
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBusy && r.actions.loads == 0, "load at home during a run: refused");
  }
  {
    Rig r(false, false, false);  // no maps' directory
    r.run(0.1);
    check(r.st().n_saved == 0, "no store: no saved maps listed");
    r.command(mw::kCmdLoadMap, "kitchen");
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefNoMapStore, "no store: refused");
  }
  {
    Rig r;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.2);
    r.command(mw::kCmdLoadMap, "kitchen");
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBusy && !std::strcmp(r.st().reply_text, "stop exploring first"),
          "a load during a run: busy");
    check(!r.svc->restart_requested() && r.actions.loads == 0, "... and nothing happens");
  }
}

// ---- the explore director (rover-bot#148): the offer goes out on kOutCandidates, a choice comes in as kEvMapChoice, the status says what happened ----

// A square room 2 m wide round the origin with a doorway in the middle of each side: unknown floor beyond each (four frontiers).
void four_doorways(TileGrid* g) {
  const double cell = 0.05;
  for (int cy = -26; cy <= 26; ++cy) {
    for (int cx = -26; cx <= 26; ++cx) {
      const double x = (cx + 0.5) * cell, y = (cy + 0.5) * cell;
      const double ax = std::fabs(x), ay = std::fabs(y);
      if (ax < 1.0 && ay < 1.0) {
        g->add(cx, cy, -30);
      } else if (ax < 1.12 && ay < 1.12 && !(ax < 0.3 && ay < 1.12) && !(ay < 0.3 && ax < 1.12)) {
        g->add(cx, cy, 30);
      } else if (ax < 1.12 && ay < 1.12) {  // a doorway cell: free, and the unknown floor beyond it
        g->add(cx, cy, -30);
      }
    }
  }
}

struct CandidateOffer {
  std::uint64_t decision = 0;
  std::vector<std::uint32_t> ids;
  bool info = false;  // for_information
  bool ok = false;
};

CandidateOffer read_offer(const std::vector<unsigned char>& b) {
  using namespace pb_detail;
  CandidateOffer o;
  Reader r{b.data(), b.data() + b.size()};
  std::uint32_t f = 0, w = 0;
  while (r.p < r.end) {
    if (!r.tag(&f, &w)) return o;
    if (f == 3 && w == 0) {
      std::uint64_t v = 0;
      if (!r.varint(&v)) return o;
      o.decision = v;
    } else if (f == 10 && w == 0) {
      std::uint64_t v = 0;
      if (!r.varint(&v)) return o;
      o.info = v != 0;
    } else if (f == 9 && w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!r.bytes(&d, &n)) return o;
      Reader q{d, d + n};
      std::uint32_t qf = 0, qw = 0;
      while (q.p < q.end) {
        if (!q.tag(&qf, &qw)) return o;
        if (qf == 1 && qw == 0) {
          std::uint64_t v = 0;
          if (!q.varint(&v)) return o;
          o.ids.push_back(static_cast<std::uint32_t>(v));
        } else if (!q.skip(qw)) {
          return o;
        }
      }
    } else if (!r.skip(w)) {
      return o;
    }
  }
  o.ok = true;
  return o;
}

void test_the_director() {
  for (int mode = 0; mode < 3; ++mode) {  // 0: a valid choice, 1: nothing in time, 2: an id never offered
    Rig r;
    four_doorways(&r.grid);
    ready(r);
    mw::LimitsIn l;
    l.has_box = true;
    l.box_min_x = -3;
    l.box_min_y = -3;
    l.box_max_x = 3;
    l.box_max_y = 3;
    l.time_limit_s = 120;
    l.director = kDirectorExternal;
    r.command(mw::kCmdExplore, "", &l);
    r.run(0.3);
    check(r.st().reply_accepted && r.st().state == mw::kStateExploring, "director: the run is accepted");
    check(r.st().director == kDirectorExternal, "director: the status says external");
    r.grant();
    CandidateOffer offer;
    for (int i = 0; i < 4000 && !offer.ok; ++i) {  // up to 80 s: the settle, the sweep, then the offer
      r.run(0.02);
      if (r.n_cand > 0) offer = read_offer(r.last_cand);
    }
    check(offer.ok && offer.decision == 1 && offer.ids.size() >= 2, "director: an offer went out, decision 1, with two or more candidates");
    check(r.svc->holding(), "director: the rover still holds control while it waits");
    if (!offer.ok || offer.ids.empty()) continue;
    const int intents = r.n.intent;
    r.run(1.0);
    check(r.n.intent >= intents + 10, "director: the Intent heartbeat goes on while it stands (at least 10 a second)");
    check(r.st().last_choice_decision_id == 0, "director: no decision yet");
    unsigned char b[200];
    pb_out::Writer w(b, sizeof b);
    w.varint_field(3, 1);
    w.varint_field(4, mode == 2 ? 9999 : offer.ids.back());
    w.string_field(6, "the far doorway", 15);
    w.string_field(2, "test-director", 13);
    if (mode != 1) r.put(kEvMapChoice, b, w.size());
    r.run(mode == 1 ? 14.0 : 1.0);
    if (mode == 0) {
      check(r.st().last_choice_source == kChoiceDirector && r.st().last_choice_decision_id == 1 && r.st().last_choice_candidate_id == offer.ids.back(),
            "director: the status says the director chose, which, and for which decision");
      check(std::strcmp(r.st().last_choice_reason, "the far doorway") == 0, "director: and its words");
    } else if (mode == 1) {
      check(r.st().last_choice_source == kChoiceNoneHeard && r.st().last_choice_decision_id == 1, "director: no choice in time: none heard");
      check(std::strstr(r.st().last_choice_reason, "12 s") != nullptr, "director: the status says how long it waited");
    } else {
      check(r.st().last_choice_source == kChoiceInvalid, "director: an id never offered: invalid");
    }
  }
  {  // on-board: the same offer goes out for information (robo-control#124), nothing waits
    Rig r;
    four_doorways(&r.grid);
    ready(r);
    mw::LimitsIn l;
    l.has_box = true;
    l.box_min_x = -3;
    l.box_min_y = -3;
    l.box_max_x = 3;
    l.box_max_y = 3;
    l.time_limit_s = 60;
    l.director = kDirectorOnboard;
    r.command(mw::kCmdExplore, "", &l);
    r.run(0.3);
    r.grant();
    r.run(40.0);
    check(r.n_cand > 0 && r.st().director == kDirectorOnboard, "on-board: offers go out for information, the status says on-board");
    const CandidateOffer info = read_offer(r.last_cand);
    check(info.ok && info.info && info.decision >= 1 && !info.ids.empty(), "on-board: the offer is marked for information, decision >= 1, with candidates");
    check(r.st().last_choice_source == kChoiceOnboard, "on-board: every choice is still the rule's own");
  }
}

// GO_HOME (rover-bot#149): the same refusals as EXPLORE, the command's box ignored and its limits applied, a run of "going home", and on a map that
// holds no floor to drive over the end is "no known way home" (END_BLOCKED) with the status's home fields empty.
void test_go_home() {
  {
    Rig r;
    ready(r);
    mw::LimitsIn l;
    l.has_box = true;
    l.box_min_x = -9;
    l.box_min_y = -9;
    l.box_max_x = 9;
    l.box_max_y = 9;
    l.time_limit_s = 120;
    l.speed_cap_mps = 0.1f;
    r.command(mw::kCmdGoHome, "", &l);
    r.run(0.3);
    check(r.st().reply_accepted && r.st().reply_kind == mw::kCmdGoHome && std::strncmp(r.st().reply_text, "going home", 10) == 0, "go home: accepted, 'going home'");
    check(r.st().state == mw::kStateExploring && r.st().time_limit_s == 120 && r.st().speed_cap_mps == 0.1f, "go home: a run, with the command's time limit and speed cap");
    check(r.st().box_max_x != 9, "go home: the command's box is ignored");
    r.command(mw::kCmdGoHome);
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefAlreadyExploring, "go home while a run is on is refused");
    r.grant();
    r.run(110.0);  // the look all round: 8 stares of 2.5 s and the pivots between
    // The rover stands on the origin of an empty map: the marker is under the body, so it is home (rover-bot#149, 2026-12-12: a Go home sent so drove out and
    // back): "already home", nothing driven, no sighting ("no known way home" for a rover farther off: test_explorer_home).
    check(r.st().state == mw::kStateEnded, "go home on an empty map: ended");
    check(std::strstr(r.st().end_text, "already home") != nullptr, "go home: says it is already home");
    check(!r.st().home_seen, "go home: no sighting");
    check(r.n.release == 1 && r.svc->quiescent(), "go home: control released");
  }
  {  // a holder: refused as an explore is
    Rig r;
    r.holder = "pad";
    r.run(0.2, true);
    r.command(mw::kCmdGoHome);
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefControlHeld, "go home with control held: refused");
  }
}

// MapStatus 31 to 37 (rover-bot#163): whether the map began on the marker, the fixes applied to it (count, age, shift) and no staging pose without a go-home run.
void test_the_home_map() {
  {
    Rig r;  // a map begun elsewhere
    r.run(0.3);
    check(!r.st().home_map && r.st().home_fixes == 0 && r.st().home_fix_age_s == 0 && r.st().home_fix_shift_m == 0, "a map not begun at home: no home map, no fixes");
    check(!r.st().home_stage_valid && r.st().home_stage_x_m == 0 && r.st().home_stage_y_m == 0, "no staging pose");
  }
  {
    Rig r(false, false, true, true);  // begun on the marker
    r.run(0.3);
    check(r.st().home_map, "a map begun at home says so from the first status");
    check(r.st().home_fixes == 0 && r.st().home_fix_age_s == 0, "no fix yet: count 0, age 0");
    const int before = r.n.status;
    r.svc->on_home_fix(2, r.now - 12000000000LL, 0.1875);  // what HomeService hands over when a fix was applied: the count, when, and the pose's move
    r.run(2.5);
    check(r.n.status > before, "a fix is a change: a status goes out at once");
    check(r.st().home_fixes == 2 && r.st().home_fix_shift_m == 0.1875f, "the count and the shift");
    check(r.st().home_fix_age_s >= 14.0f && r.st().home_fix_age_s <= 15.0f, "the age counts from when it was applied (12 s then, 2.5 s of the rig since)");
    r.run(60.0);
    check(r.st().home_fix_age_s >= 74.0f && r.st().home_fix_age_s <= 76.0f && r.st().home_fixes == 2, "and goes on counting");
    check(r.st().home_map && !r.st().home_stage_valid, "still a home map; no staging pose with no go-home run");
  }
}

// JOIN_MAPS (rover-bot#164): refused at once when it cannot be done, computed on a worker thread while the service goes on stepping (the status
// says it runs, other map commands that would restart or drive wait), answered when done with the verdict in MapStatus.join and the reply.
void test_join_maps();

// JOIN_AND_CONTINUE ("continue map A from here", rover-bot#164, docs/2026-12-21-continue-from-join.md): refused at once while a run is on, with
// the pose LOST or unverified, while the rover moves, without a store, for a missing A and for A being the map being built, each before B is saved;
// else B is saved (under join_b, the map's name, or its id), joined on the worker with JoinAsk carry, and on the verdict the next start's marker
// carries the pose and roverslam restarts. A dry run saves B and loads nothing; a move or a lost pose during the join, a join with no pose to carry
// and a refused join do not go on, and the answer is not accepted.
void test_join_and_continue() {
  const auto carried_verdict = [](Rig& r) {
    JoinVerdict& v = r.actions.verdict;
    v = JoinVerdict();
    v.joined = true;
    v.has_transform = true;
    v.t_sd_m = 0.05;
    v.t_sd_heading = 0.035;
    v.home_used = true;
    v.text = "joined";
    v.has_carried = true;
    v.carried_x = 1.25;
    v.carried_y = -0.5;
    v.carried_h = 0.3;
    v.carried_sd_m = 0.06;
    v.carried_sd_h = 0.04;
    v.carried_own = true;
    v.result_id = "join-hall-1";
  };
  {  // refused at once, nothing saved, no join
    Rig u(false, true);
    ready(u);
    u.join_continue("hall");
    u.run(0.1);
    check(!u.st().reply_accepted && u.st().reply_refusal == mw::kRefMapUnverified && u.st().reply_kind == mw::kCmdJoinAndContinue, "continue: an unverified pose is refused");
    Rig r;
    ready(r);
    r.pose_flags = kFlagLost;
    r.run(0.1);
    r.join_continue("hall");
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefPoseLost, "continue: a LOST pose is refused");
    r.pose_flags = kFlagUncertain;
    r.run(0.1);
    r.join_continue("hall");
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefPoseLost && std::strstr(r.st().reply_text, "UNCERTAIN") != nullptr, "continue: an UNCERTAIN pose is refused");
    r.pose_flags = 0;
    r.pose_v = 0.2;
    r.run(0.1);
    r.join_continue("hall");
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefBusy && std::strstr(r.st().reply_text, "moving") != nullptr, "continue: the rover moving is refused");
    r.pose_v = 0;
    r.run(0.1);
    r.join_continue("attic");
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefNoSuchMap && std::strstr(r.st().reply_text, "attic") != nullptr, "continue: a missing A is refused");
    r.join_continue("hall", "hall");
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefBadName && std::strstr(r.st().reply_text, "map being built") != nullptr, "continue: A the name B would be saved under");
    r.join_continue("hall", "corner", "corner");
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefBadName && std::strstr(r.st().reply_text, "joined map's name") != nullptr, "continue: the joined map named as B");
    r.join_continue("");
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefBadName && !std::strcmp(r.st().reply_text, "A: the name is empty"), "continue: no A");
    r.command(mw::kCmdExplore);
    r.run(0.3);
    r.join_continue("hall");
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefBusy && std::strstr(r.st().reply_text, "run") != nullptr, "continue: a run on is refused");
    check(r.actions.saves == 0 && r.actions.joins == 0 && u.actions.saves == 0 && r.st().join.request_id == 0, "continue: none of them saved B or started a join");
    Rig n(false, false, false);
    ready(n);
    n.join_continue("hall");
    n.run(0.1);
    check(n.st().reply_refusal == mw::kRefNoMapStore && n.actions.saves == 0, "continue: no maps' directory");
  }
  {  // continued: B (never named) saved under its id, joined with carry, the marker's pose the verdict's, roverslam restarts
    Rig r;
    r.px = 0.8;
    r.py = 0.1;
    ready(r);
    carried_verdict(r);
    r.actions.join_go = false;
    r.join_continue("hall", "", "", false, 700);
    r.run(0.1);
    check(r.actions.saves == 1 && r.actions.last_name == "map-test" && r.svc->joining(), "continue: B saved under its id, the join running");
    const mw::StatusOut::JoinOut& j = r.st().join;
    check(j.running && j.continue_here && !std::strcmp(j.map_a, "hall") && !std::strcmp(j.map_b, "map-test") && !std::strcmp(j.result_name, "join-hall-map-test"),
          "continue: the report says so from the start, B by the name it was saved under");
    r.actions.join_go = true;
    check(r.until_joined(), "continue: the join ends");
    const JoinAsk& a = r.actions.last_ask;
    check(a.carry && a.load && !a.dry_run && a.a == "hall" && a.b == "map-test" && a.live_id == "map-test", "continue: the join was asked to carry B's pose");
    check(a.b_seq == 41, "continue: the join is told B's revision just saved (it refuses another)");
    check(r.st().reply_to == 700 && r.st().reply_kind == mw::kCmdJoinAndContinue && r.st().reply_accepted && std::strstr(r.st().reply_text, "continuing it from here") != nullptr,
          ("continue: accepted: " + std::string(r.st().reply_text)).c_str());
    check(j.continued && j.has_carried_pose && j.carried_x_m == 1.25f && j.carried_y_m == -0.5f && j.carried_heading_rad == 0.3f && j.carried_sd_m == 0.06f &&
              j.carried_sd_heading_rad == 0.04f,
          "continue: the report has the carried pose and says it goes on");
    check(r.actions.carried_loads == 1 && r.actions.carried_name == "join-hall-map-test" && r.actions.carried.id == "join-hall-1" && r.actions.carried.x == 1.25 &&
              r.actions.carried.sd_h == 0.04 &&
              r.actions.carried.by.find("tom@mac console") == 0 && r.actions.carried.by.find("'hall' and 'map-test'") != std::string::npos,
          ("continue: the marker carries the pose, and who and which join: " + r.actions.carried.by).c_str());
    check(r.svc->restart_requested() && r.actions.loads == 0, "continue: roverslam restarts (a carried load, not a plain one)");
  }
  {  // a named B, and a dry run: saved, joined, nothing loaded, no restart; the report says where the rover would be
    Rig r;
    ready(r);
    carried_verdict(r);
    r.join_continue("hall", "corner", "", true);
    r.run(0.1);
    check(r.until_joined(), "continue, dry: the join ends");
    check(r.actions.saves == 1 && r.actions.last_name == "corner" && r.actions.last_ask.dry_run && !r.actions.last_ask.load, "continue, dry: B saved as asked, a dry join");
    check(r.st().reply_accepted && r.st().join.has_carried_pose && !r.st().join.continued && r.actions.carried_loads == 0 && !r.svc->restart_requested(),
          "continue, dry: accepted, the pose said, nothing loaded");
  }
  {  // the rover moved while the join ran: not continued, the joined map stays saved
    Rig r;
    ready(r);
    carried_verdict(r);
    r.actions.join_go = false;
    r.join_continue("hall");
    r.run(0.1);
    r.px = 0.2;
    r.run(0.1);
    r.actions.join_go = true;
    check(r.until_joined(), "continue, moved: the join ends");
    check(!r.st().reply_accepted && std::strstr(r.st().reply_text, "moved 0.20 m") != nullptr && !r.st().join.continued && r.st().join.joined,
          ("continue, moved: not continued: " + std::string(r.st().reply_text)).c_str());
    check(r.actions.carried_loads == 0 && !r.svc->restart_requested() && !std::strcmp(r.st().saved_maps[0], "join-hall-map-test"), "continue, moved: nothing loaded, the join listed");
    check(r.st().reply_refusal == mw::kRefNotContinued, "continue, moved: NOT_CONTINUED, not NONE");
  }
  // the other ways a join that held is not gone on with once it is done: the same code, the reason in the text, the joined map reported and listed
  for (const char* way : {"no fresh pose", "the mapper is busy", "the marker could not be written"}) {
    Rig r;
    ready(r);
    carried_verdict(r);
    r.actions.join_go = false;
    r.join_continue("hall");
    r.run(0.1);
    if (!std::strcmp(way, "no fresh pose")) {
      r.pose_on = false;
      r.run(r.parts.config.pose_stale_s + 0.2);
    } else if (!std::strcmp(way, "the mapper is busy")) {
      r.svc->request_end();
    } else {
      r.actions.carried_load_fails = true;
    }
    r.actions.join_go = true;
    check(r.until_joined() && !r.st().reply_accepted && r.st().reply_refusal == mw::kRefNotContinued && std::strstr(r.st().reply_text, way) != nullptr,
          (std::string("continue, ") + way + ": NOT_CONTINUED: " + r.st().reply_text).c_str());
    check(r.st().join.joined && !r.st().join.continued && !std::strcmp(r.st().saved_maps[0], "join-hall-map-test") && !r.svc->restart_requested(),
          (std::string("continue, ") + way + ": the joined map is reported saved, no restart").c_str());
  }
  {  // the pose lost while the join ran
    Rig r;
    ready(r);
    carried_verdict(r);
    r.actions.join_go = false;
    r.join_continue("hall");
    r.run(0.1);
    r.pose_flags = kFlagLost;
    r.run(0.1);
    r.actions.join_go = true;
    check(r.until_joined() && !r.st().reply_accepted && r.st().reply_refusal == mw::kRefNotContinued && std::strstr(r.st().reply_text, "pose was lost") != nullptr &&
              r.st().join.joined && r.actions.carried_loads == 0,
          "continue: a pose lost during the join: NOT_CONTINUED (POSE_LOST is the refusal before anything is saved)");
  }
  {  // a join with no pose to carry, and a refused join
    Rig r;
    ready(r);
    carried_verdict(r);
    r.actions.verdict.has_carried = false;
    r.join_continue("hall");
    r.run(0.1);
    check(r.until_joined() && !r.st().reply_accepted && std::strstr(r.st().reply_text, "no pose") != nullptr && r.actions.carried_loads == 0, "continue: no pose to carry");
    check(r.st().reply_refusal == mw::kRefNotContinued && r.st().join.joined, "continue: no pose to carry: NOT_CONTINUED, the joined map saved");
    r.join_continue("hall", "", "dry", true);
    r.run(0.1);
    check(r.until_joined() && !r.st().reply_accepted && r.st().reply_refusal == mw::kRefNotContinued && r.st().join.dry_run && r.st().join.joined,
          "continue, dry: a join that would hold and would not be gone on with: NOT_CONTINUED too");
    carried_verdict(r);
    r.actions.verdict.carried_own = false;
    r.join_continue("hall", "", "own");
    r.run(0.1);
    check(r.until_joined() && !r.st().reply_accepted && r.st().reply_refusal == mw::kRefNotContinued && std::strstr(r.st().reply_text, "no rest record") != nullptr && r.actions.carried_loads == 0,
          ("continue: B's own sd unknown: " + std::string(r.st().reply_text)).c_str());
    carried_verdict(r);
    r.actions.verdict.carried_sd_m = 0.8;
    r.join_continue("hall", "", "wide");
    r.run(0.1);
    check(r.until_joined() && !r.st().reply_accepted && r.st().reply_refusal == mw::kRefNotContinued && std::strstr(r.st().reply_text, "too large") != nullptr && r.actions.carried_loads == 0,
          ("continue: a carried sd too wide: " + std::string(r.st().reply_text)).c_str());
    carried_verdict(r);
    r.actions.verdict.joined = false;
    r.actions.verdict.has_carried = false;
    r.actions.verdict.refusal = mw::kRefJoinRefused;
    r.actions.verdict.text = "too thin: 2 matches";
    r.join_continue("hall", "", "other");
    r.run(0.1);
    check(r.until_joined() && !r.st().reply_accepted && r.st().reply_refusal == mw::kRefJoinRefused && !std::strcmp(r.st().reply_text, "too thin: 2 matches") &&
              r.st().join.continue_here && !r.st().join.continued,
          ("continue: a refused join: " + std::string(r.st().reply_text)).c_str());
  }
}

void test_join_maps() {
  const auto joined_verdict = [](Rig& r) {
    JoinVerdict& v = r.actions.verdict;
    v.joined = true;
    v.has_transform = true;
    v.t_x = 0.12;
    v.t_y = -0.04;
    v.t_heading = 0.05;
    v.t_sd_m = 0.07;
    v.t_sd_heading = 0.0496;
    v.matches_used = 56;
    v.matches_left_out = 7;
    v.home_used = true;
    v.stations_a = 132;
    v.stations_b = 74;
    v.seconds = 11.5;
    v.text = "would join";
    v.has_solved_origin = true;
    v.b_origin_x = -0.003;
    v.b_origin_y = 0.033;
    v.b_origin_h = -0.0089;
  };
  {  // a dry run: running on the worker, then the verdict; nothing saved, nothing loaded
    Rig r;
    ready(r);
    joined_verdict(r);
    r.actions.join_go = false;
    const int st0 = r.n.status;
    r.join("hall", "kitchen", "", true, false, 500);
    r.run(0.1);
    check(r.svc->joining() && r.st().join.request_id == 500 && r.st().join.running && r.st().join.dry_run, "a join runs on the worker: the status says so");
    check(r.n.status > st0, "... at once");
    check(!std::strcmp(r.st().join.map_a, "hall") && !std::strcmp(r.st().join.map_b, "kitchen") && !std::strcmp(r.st().join.result_name, "join-hall-kitchen"),
          "the names, and the default name of the result");
    check(r.st().reply_to != 500, "no answer while it runs");
    r.command(mw::kCmdExplore);
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBusy && r.svc->quiescent(), "a start while a join runs: busy");
    r.join("hall", "kitchen", "", true);
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBusy && std::strstr(r.st().reply_text, "another join") != nullptr, "a second join: busy");
    r.command(mw::kCmdNewMap);
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBusy && r.actions.new_maps == 0, "a new map while a join runs: busy");
    r.command(mw::kCmdLoadMap, "hall");
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBusy && r.actions.loads == 0, "a load while a join runs: busy");
    r.command(mw::kCmdSaveMap, "porch");
    r.run(0.1);
    check(r.st().reply_accepted && r.actions.saves == 1, "a save goes on meanwhile");
    r.actions.join_go = true;
    check(r.until_joined(), "the join ends");
    check(r.st().reply_to == 500 && r.st().reply_kind == mw::kCmdJoinMaps && r.st().reply_accepted && r.st().reply_refusal == mw::kRefNone, "then the answer");
    const mw::StatusOut::JoinOut& j = r.st().join;
    check(!j.running && j.joined && j.has_transform && j.t_x_m == 0.12f && j.t_y_m == -0.04f && j.t_heading_rad == 0.05f && j.matches_used == 56 &&
              j.matches_left_out == 7 && j.home_used && j.stations_a == 132 && j.stations_b == 74 && j.seconds == 11.5f,
          "the report carries B's transform and the evidence");
    check(j.has_solved_origin && j.b_origin_x_m == -0.003f && j.b_origin_y_m == 0.033f && j.b_origin_heading_rad == -0.0089f,
          "... and B's origin after the solve (the console's preview)");
    check(!r.actions.join_on_main && r.actions.joins == 1, "the join ran on the worker, once");
    check(r.actions.last_ask.dry_run && !r.actions.last_ask.load && r.actions.last_ask.who == "tom@mac console", "the ask: dry, from the requester");
    check(r.actions.loads == 0 && !r.svc->restart_requested() && r.st().n_saved == 3, "a dry run saves and loads nothing");
  }
  {  // a saved join that loads: listed, then loaded (roverslam restarts for it)
    Rig r;
    ready(r);
    joined_verdict(r);
    r.join("hall", "kitchen", "both", false, true);
    check(r.until_joined(), "the join ends");
    check(r.st().reply_accepted && std::strstr(r.st().reply_text, "loading it") != nullptr, "joined, and loading it");
    check(r.st().n_saved == 3 && !std::strcmp(r.st().saved_maps[0], "both"), "the joined map is listed first");
    check(r.actions.loaded == "both" && r.svc->restart_requested() && r.actions.at_home.empty(), "loaded as a load does, unverified");
  }
  {  // an operator's alignment (MapCommand 13 to 16): handed to the join, in the report from the start, what became of it in the verdict
    Rig r;
    ready(r);
    joined_verdict(r);
    r.actions.verdict.align = r.actions.verdict.align_decided = r.actions.verdict.has_align_off = true;
    r.actions.verdict.align_off_m = 0.31;
    r.actions.verdict.align_off_h = -0.07;
    r.actions.join_go = false;
    const float at[3] = {1.25f, -0.5f, 6.0f};
    r.join("hall", "kitchen", "", true, false, 0, at);
    r.run(0.1);
    const mw::StatusOut::JoinOut& j = r.st().join;
    check(j.running && j.has_align && j.align_x_m == 1.25f && j.align_y_m == -0.5f && std::fabs(j.align_heading_rad - (6.0f - 6.2831853f)) < 1e-5f && !j.has_align_off,
          "the running report says the alignment, its heading within half a turn");
    r.actions.join_go = true;
    check(r.until_joined(), "the join ends");
    const JoinAsk& a = r.actions.last_ask;
    check(a.align && a.align_x == 1.25 && a.align_y == -0.5 && std::fabs(a.align_h - (6.0 - 6.28318531)) < 1e-5, "the join is asked with it");
    check(j.has_align && j.align_x_m == 1.25f && j.align_decided && j.has_align_off && j.align_off_m == 0.31f && j.align_off_heading_rad == -0.07f,
          "the verdict says whether it decided and how far B ended from it");
    // none sent, or the numbers without the flag: no alignment, and nothing of the last one left in the report
    r.actions.verdict.align = r.actions.verdict.align_decided = r.actions.verdict.has_align_off = false;
    for (const float* p : {static_cast<const float*>(nullptr), at}) {
      r.join("hall", "kitchen", "", true, false, 0, p, false);
      check(r.until_joined() && r.st().reply_accepted && !r.actions.last_ask.align && r.actions.last_ask.align_x == 0 && !j.has_align && j.align_x_m == 0 && !j.has_align_off,
            "no alignment without the flag");
    }
    const int before = r.actions.joins;
    const float nan = std::nanf("");
    const float bad[][3] = {{nan, 0, 0}, {0, nan, 0}, {0, 0, nan}, {HUGE_VALF, 0, 0}, {100.5f, 0, 0}, {0, -101.0f, 0}, {0, 0, 6.5f}, {0, 0, -360.0f}};
    for (const float* p : bad) {
      r.join("hall", "kitchen", "", true, false, 0, p);
      r.run(0.1);
      check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBadAlignment && std::strstr(r.st().reply_text, "the alignment is not usable") != nullptr,
            "an alignment that is not finite or out of range is refused at once");
    }
    check(r.actions.joins == before && !r.svc->joining(), "... without a join");
    const float edge[3] = {100.0f, -100.0f, -3.14159265f};
    r.join("hall", "kitchen", "", true, false, 0, edge);
    check(r.until_joined() && r.st().reply_accepted && r.actions.last_ask.align, "the range's ends are usable");
  }
  {  // a dry run never loads, even when asked to
    Rig r;
    ready(r);
    joined_verdict(r);
    r.join("hall", "kitchen", "", true, true);
    check(r.until_joined() && r.st().reply_accepted && r.actions.loads == 0 && !r.actions.last_ask.load, "dry with load: not loaded");
  }
  {  // the evidence refuses: JOIN_REFUSED, slam-join's whole text in the reply
    Rig r;
    ready(r);
    r.actions.verdict.refusal = mw::kRefJoinRefused;
    r.actions.verdict.text =
        "the matches are ambiguous: a rival set that agrees within itself has 6 claims the largest set (34 matches) has not, against 8 of the largest set's it "
        "has not (the limit 3); and more words to pass the 120 characters of an end text";
    r.actions.verdict.matches_used = 34;
    r.actions.verdict.matches_left_out = 37;
    r.join("hall", "kitchen");
    check(r.until_joined(), "the join ends");
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefJoinRefused && r.actions.verdict.text == r.st().reply_text, "refused, with the whole text");
    check(!r.st().join.joined && !r.st().join.running && r.st().join.matches_used == 34 && r.st().n_saved == 2, "the report says refused; nothing listed");
  }
  {  // refused at once, without a worker
    Rig r;
    ready(r);
    r.join("hall", "attic");
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefNoSuchMap && std::strstr(r.st().reply_text, "attic") != nullptr && !r.svc->joining(),
          "a name no saved map has");
    r.join("hall", "hall");
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefBadName && std::strstr(r.st().reply_text, "same map") != nullptr, "A and B the same");
    r.join("", "hall");
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefBadName && !std::strcmp(r.st().reply_text, "A: the name is empty"), "no A");
    const std::string long_name(70, 'x');
    r.join("hall", "kitchen", long_name.c_str());
    r.run(0.1);
    check(r.st().reply_refusal == mw::kRefBadName && std::strstr(r.st().reply_text, "the name:") != nullptr, "a result name over 64 characters");
    check(r.actions.joins == 0 && r.st().join.request_id == 0, "none of them started a join or a report");
    Rig n(false, false, false);
    ready(n);
    n.join("hall", "kitchen");
    n.run(0.1);
    check(n.st().reply_refusal == mw::kRefNoMapStore, "no maps' directory");
  }
  {  // a run on (exploring or going home): refused
    Rig r;
    ready(r);
    r.command(mw::kCmdExplore);
    r.run(0.3);
    check(r.st().state == mw::kStateExploring, "exploring");
    r.join("hall", "kitchen", "", true);
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBusy && std::strstr(r.st().reply_text, "run") != nullptr && r.actions.join_checks == 0,
          "a join while a run is on: busy");
  }
  {  // the end waits for a join under way (its worker uses the app's actions, which go after the service's stop)
    Rig r;
    ready(r);
    joined_verdict(r);
    r.actions.join_go = false;
    r.join("hall", "kitchen");
    r.run(0.1);
    std::thread go([&r]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      r.actions.join_go = true;
    });
    r.svc->wait_join();
    check(r.actions.joins == 1, "wait_join returns once the join is done");
    go.join();
  }
  {  // a stop cuts a join short: stop_join sets the join's cancel and waits (systemd gives a stop 30 s; a join on the Pi takes longer)
    Rig r;
    ready(r);
    joined_verdict(r);
    r.actions.join_waits_for_cancel = true;
    r.join("hall", "kitchen");
    r.run(0.1);
    check(r.svc->joining(), "a long join runs");
    const auto t0 = std::chrono::steady_clock::now();
    r.svc->stop_join();
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    check(r.actions.joins == 1 && r.actions.last_ask.cancel != nullptr && took < 2.0, "stop_join cancels the join under way and returns at once");
    r.run(0.1);
    check(!r.svc->joining() && !r.st().reply_accepted && !std::strcmp(r.st().reply_text, "cancelled"), "the cancelled join is answered");
    r.join("hall", "kitchen");
    r.run(0.1);
    check(!r.st().reply_accepted && r.st().reply_refusal == mw::kRefBusy && r.actions.joins == 1, "no join starts after the stop");
  }
  {  // the app's stop (slam_app.hpp stop): cancel_join and request_end, then the passes go on while join_under_way(); the pass that ends it has
     // published the answer, so the bus puts "cancelled" before it closes (rover-bot#164: before, a stop during the matching sent none)
    Rig r;
    ready(r);
    joined_verdict(r);
    r.actions.join_waits_for_cancel = true;
    r.join("hall", "kitchen", "", false, false, 910);
    r.run(0.1);
    check(r.svc->joining() && r.svc->join_under_way(), "a long join runs, and says so to any thread");
    r.svc->cancel_join();
    r.svc->request_end();
    bool published_answer = false;
    for (int i = 0; i < 250 && r.svc->join_under_way(); ++i) {  // (the stop's loop: 20 ms steps, within its 8 s)
      const int before = r.n.status;
      r.run(0.02);
      if (!r.svc->join_under_way()) published_answer = r.n.status > before;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    check(!r.svc->join_under_way() && !r.svc->joining(), "the cancelled join ends while the passes go on");
    check(published_answer, "the pass that ends it put the answer on the out ring");
    check(r.st().reply_to == 910 && !r.st().reply_accepted && !std::strcmp(r.st().reply_text, "cancelled") && !r.st().join.running,
          "the answer: cancelled, to the join's request");
  }
  for (int kind = 1; kind <= 2; ++kind) {  // a join that throws is refused with what it said, and the mapper goes on (no std::terminate)
    Rig r;
    ready(r);
    joined_verdict(r);
    r.actions.join_throws = kind;
    r.join("hall", "kitchen", "", false, false, 700 + static_cast<std::uint64_t>(kind));
    check(r.until_joined(), "the throwing join ends");
    check(!r.st().reply_accepted && r.st().reply_to == 700 + static_cast<std::uint64_t>(kind) && !r.st().join.joined && !r.st().join.running,
          "a join that throws: refused, the report says done");
    check(std::strstr(r.st().reply_text, kind == 1 ? "the join failed: out of tiles" : "unknown error") != nullptr, r.st().reply_text);
    r.command(mw::kCmdExplore);
    r.run(0.3);
    check(r.st().state == mw::kStateExploring, "and the service goes on: it explores");
  }
}

int main() {
  test_join_maps();
  test_join_and_continue();
  test_the_tof_settings_need_frames();
  test_the_gyro_presence();
  test_the_status_carries_each_sensors_state();
  test_the_home_map();
  test_go_home();
  test_the_director();
  test_the_observer_is_told();
  test_idle_and_heartbeat();
  test_the_start_note();
  test_refusals();
  test_default_box();
  test_run_and_a_persons_take();
  test_stop_request_releases();
  test_a_start_before_our_own_release_is_heard();
  test_a_holder_appearing_during_the_take();
  test_save_and_new_map();
  test_a_request_acts_once();
  test_start_now();
  test_off_limits();
  test_load_map();
  if (failures == 0) std::printf("test_explore_service: ok\n");
  return failures == 0 ? 0 : 1;
}
