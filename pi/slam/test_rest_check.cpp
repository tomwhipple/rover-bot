// test_rest_check: the start-up check of where the rover is (rest_check.hpp, rover-bot#46) on real frames and on the record's text.
//
// The frames are real ones from the rover (pi/slam/testdata/rest-check, cut from the 2026-12-10 recordings): a1 and a2 are one place twice, b0
// and b2 another; m1 to m2 and t1 to t2 are two places a drive apart. The changes of light and of the view are made on the grey image here: a
// gain and an offset (exposure), a box of flat grey over part of the view (a person walking through it).
//
// The numbers of docs/2026-12-10-continue-map.md come from the same code (slam-rest-check cmp).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "home_marker_replay.hpp"
#include "orb_describer.hpp"
#include "rest_check.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

#ifndef ROVERSLAM_TESTDATA_DIR
#error "ROVERSLAM_TESTDATA_DIR is not set"
#endif

namespace {

using namespace rover::slam;

int g_fail = 0;
void check(bool ok, const char* what, const std::string& detail = "") {
  if (!ok) {
    ++g_fail;
    std::fprintf(stderr, "FAIL: %s %s\n", what, detail.c_str());
  }
}

GreyDecoder* make_decoder() {
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  static TjDecoder d;
  return d.ok() ? static_cast<GreyDecoder*>(&d) : nullptr;
#elif defined(ROVERSLAM_HAVE_LIBJPEG)
  static LibjpegDecoder d;
  return &d;
#else
  return nullptr;
#endif
}

struct Grey {
  std::vector<unsigned char> px;
  int w = 0, h = 0;
};

bool read_file(const std::string& path, std::vector<unsigned char>* out) {
  std::ifstream f(path, std::ios::binary);
  if (!f) return false;
  out->assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
  return !out->empty();
}

bool load_grey(const char* name, Grey* g) {
  std::vector<unsigned char> jpeg;
  if (!read_file(std::string(ROVERSLAM_TESTDATA_DIR) + "/rest-check/" + name, &jpeg)) return false;
  g->px.assign(static_cast<std::size_t>(1280) * 960, 0);
  GreyDecoder* dec = make_decoder();
  if (dec == nullptr) return false;
  if (!dec->decode_full_grey(jpeg.data(), jpeg.size(), g->px.data(), g->px.size(), &g->w, &g->h)) return false;
  g->px.resize(static_cast<std::size_t>(g->w) * static_cast<std::size_t>(g->h));
  return true;
}

FeatureSet features(const Grey& g) {
  static const std::unique_ptr<KeyframeDescriber> orb = make_orb_describer(500);
  FeatureSet fs;
  if (!orb->describe(g.px.data(), g.w, g.h, &fs)) std::fprintf(stderr, "describe failed\n");
  return fs;
}

RestCheckParams params() {
  RestCheckParams p;
  const CoreConfig core = home_core_config();
  p.cam.f = core.camera.focal_px_full;
  p.cam.tilt_rad = core.camera.tilt_deg * 3.14159265358979323846 / 180.0;
  p.cam.roll_rad = core.camera.roll_deg * 3.14159265358979323846 / 180.0;
  p.cam_width = core.camera.full_width;
  return p;
}

RestVerdict verdict(const Grey& a, const Grey& b, bool continuous, double pan_b = 0.0) {
  return judge_rest(features(a), 0.0, features(b), pan_b, continuous, params());
}

Grey gain(const Grey& g, double k, double offset) {
  Grey o = g;
  for (unsigned char& v : o.px) v = static_cast<unsigned char>(std::clamp(k * v + offset, 0.0, 255.0));
  return o;
}

// A box of flat grey, a fraction of the width and of the height, over the middle of the picture (x0 = the left edge as a fraction).
Grey block(const Grey& g, double x0, double wfrac, double hfrac) {
  Grey o = g;
  const int xa = static_cast<int>(x0 * g.w), xb = std::min(g.w, xa + static_cast<int>(wfrac * g.w));
  const int ya = static_cast<int>((1.0 - hfrac) * g.h * 0.5), yb = g.h - ya;
  for (int y = ya; y < yb; ++y)
    for (int x = xa; x < xb; ++x) o.px[static_cast<std::size_t>(y) * static_cast<std::size_t>(g.w) + static_cast<std::size_t>(x)] = 96;
  return o;
}

void test_real_frames() {
  Grey a1, a2, b0, b2, m1, m2, t1, t2;
  check(load_grey("a1.jpg", &a1) && load_grey("a2.jpg", &a2) && load_grey("b0.jpg", &b0) && load_grey("b2.jpg", &b2) && load_grey("m1.jpg", &m1) &&
            load_grey("m2.jpg", &m2) && load_grey("t1.jpg", &t1) && load_grey("t2.jpg", &t2),
        "the test frames load");
  for (const bool cont : {true, false}) {
    const char* rule = cont ? "normal bound" : "tight bound";
    RestVerdict v = verdict(a1, a2, cont);
    check(v.agree && v.m.shift_deg < 0.3 && v.m.share > 0.9, "same place (a): the views agree", v.why);
    v = verdict(b0, b2, cont);
    check(v.agree && v.m.shift_deg < 0.3 && v.m.share > 0.9, "same place (b): the views agree", v.why);
    v = verdict(m1, m2, cont);
    check(!v.agree, "a place a drive away (m): the views differ", std::string(rule) + ": " + v.why);
    v = verdict(t1, t2, cont);
    check(!v.agree, "a place a drive away (t): the views differ", std::string(rule) + ": " + v.why);
    v = verdict(a1, b0, cont);
    check(!v.agree, "two different places: differ", std::string(rule) + ": " + v.why);
  }
  std::printf("same place (a): %s\n", verdict(a1, a2, true).why.c_str());
  std::printf("same place (b): %s\n", verdict(b0, b2, true).why.c_str());
  std::printf("moved (m):      %s\n", verdict(m1, m2, true).why.c_str());
  std::printf("moved (t):      %s\n", verdict(t1, t2, true).why.c_str());

  // exposure: the light changed between the save and the start (a lamp off, a cloud over the window)
  for (const bool cont : {true, false}) {
    RestVerdict v = verdict(b0, gain(b2, 0.55, 0), cont);
    check(v.agree, "exposure down to 55 %: still the same place", v.why);
    v = verdict(b0, gain(b2, 1.5, -20), cont);
    check(v.agree, "exposure up by 50 %: still the same place", v.why);
    v = verdict(a1, gain(a2, 0.6, 10), cont);
    check(v.agree, "exposure (a): still the same place", v.why);
  }
  std::printf("exposure x0.55: %s\n", verdict(b0, gain(b2, 0.55, 0), true).why.c_str());
  std::printf("exposure x1.5:  %s\n", verdict(b0, gain(b2, 1.5, -20), true).why.c_str());

  // a person in the view: a quarter of the width, most of the height
  for (const bool cont : {true, false}) {
    RestVerdict v = verdict(b0, block(b2, 0.40, 0.25, 0.8), cont);
    check(v.agree, "a person across a quarter of the view: still the same place", v.why);
    v = verdict(a1, block(a2, 0.35, 0.25, 0.8), cont);
    check(v.agree, "a person across a quarter of the view (a): still the same place", v.why);
  }
  std::printf("blocked 25 %%:   %s\n", verdict(b0, block(b2, 0.40, 0.25, 0.8), true).why.c_str());
  // most of the view hidden: nothing to go on, so no agreement (a new map follows, never a guess)
  check(!verdict(b0, block(b2, 0.05, 0.9, 0.95), true).agree, "the view almost all hidden: no agreement");
  check(!verdict(b0, block(b2, 0.05, 0.9, 0.95), false).agree, "the view almost all hidden (tight): no agreement");
  std::printf("blocked 90 %%:   %s\n", verdict(b0, block(b2, 0.05, 0.9, 0.95), true).why.c_str());

  // the head not where it was: the same picture claimed at another pan is a view that moved
  check(!verdict(b0, b2, true, 4.0).agree, "the same picture at a pan 4 deg off: the views differ");
  check(!verdict(b0, b2, true, 25.0).agree, "a pan 25 deg off: too far to compare");
  // and a small pan error (the pan sensor's noise, 0.4 deg) does not make a place a different one
  check(verdict(b0, b2, true, 0.4).agree, "a pan 0.4 deg off: still the same place");
}

void test_tight_bound_is_tighter() {
  const RestCheckParams p = params();
  check(p.tight_tol_deg <= p.tol_deg && p.tight_shift_deg < p.max_shift_deg && p.tight_share >= p.min_share && p.tight_inliers >= p.min_inliers,
        "the tight bound is at least as strict as the normal one in every term");
}

void test_record() {
  RestRecord r;
  r.valid = true;
  r.revision = 12;
  r.pan_left_deg = -7.25;
  r.x = 0.72;
  r.y = 1.89;
  r.heading = -0.38;
  r.var_x = 0.01;
  r.var_y = 0.02;
  r.var_h = 0.003;
  r.saved_wall_ns = 1765400000000000000LL;
  r.boot_id = "3f2a-boot";
  r.have_roverd = r.roverd_synced = true;
  r.roverd_seq = 5000;
  r.roverd_intent_seq = 41;
  r.roverd_source_ns = 1765400000000000000LL;
  r.roverd_hz = 50.0;
  r.how = "shutdown";
  RestRecord q;
  check(RestRecord::from_text(r.to_text(), &q), "the record's text reads back");
  check(q.revision == 12 && std::fabs(q.pan_left_deg + 7.25) < 1e-6 && std::fabs(q.x - 0.72) < 1e-6 && std::fabs(q.heading + 0.38) < 1e-5 && q.boot_id == "3f2a-boot" &&
            q.have_roverd && q.roverd_seq == 5000 && q.roverd_intent_seq == 41 && q.how == "shutdown",
        "... with what was written");
  RestRecord bad;
  check(!RestRecord::from_text("", &bad) && !RestRecord::from_text("rest 2\nrevision 1\npan 0\n", &bad) && !RestRecord::from_text("rest 1\nrevision 1\n", &bad) &&
            !RestRecord::from_text("rest 1\nrevision 1\npan nan\n", &bad),
        "an empty, a newer or a half-written record is refused");

  // roverd's evidence: ran on, relayed nothing, the Pi did not reboot
  RoverdWitness w;
  const std::int64_t t0 = r.roverd_source_ns;
  w.have = w.synced = true;
  w.hz = 50.0;
  w.seq = 5000 + 50 * 120;  // two minutes later at 50 Hz
  w.intent_seq = 41;
  w.source_ns = t0 + 120LL * 1000000000LL;
  std::string why;
  check(judge_continuity(r, "3f2a-boot", w, &why) == Continuity::kContinuous, "roverd ran on, nothing relayed: continuous", why);
  RoverdWitness w2 = w;
  w2.intent_seq = 42;
  check(judge_continuity(r, "3f2a-boot", w2, &why) == Continuity::kNone && why.find("relayed") != std::string::npos, "a command was relayed: not continuous", why);
  check(judge_continuity(r, "another-boot", w, &why) == Continuity::kNone && why.find("rebooted") != std::string::npos, "another boot: not continuous", why);
  w2 = w;
  w2.seq = 300;  // a roverd that restarted counts from 1
  check(judge_continuity(r, "3f2a-boot", w2, &why) == Continuity::kNone && why.find("restarted") != std::string::npos, "roverd restarted: not continuous", why);
  w2 = w;
  w2.synced = false;
  check(judge_continuity(r, "3f2a-boot", w2, &why) == Continuity::kNone, "the clock not synchronised: not continuous", why);
  RoverdWitness none;
  check(judge_continuity(r, "3f2a-boot", none, &why) == Continuity::kNone, "no State yet: not continuous", why);
  RestRecord r2 = r;
  r2.have_roverd = false;
  check(judge_continuity(r2, "3f2a-boot", w, &why) == Continuity::kNone, "no evidence saved: not continuous", why);

  // roverd's instance and its count of commands (rover-bot#164): a line of their own, and the two decide alone
  check(!q.names_roverd() && r.to_text().find("roverd_run") == std::string::npos, "a roverd that does not say leaves no line");
  RestRecord one = r;
  one.roverd_instance = 5;  // (half of it is none of it)
  check(!one.names_roverd(), "an instance without a count is not roverd's word");
  RestRecord named = r;
  named.roverd_instance = 0xffffffffffffffffULL;
  named.roverd_motion_commands = 3;
  named.have_jpeg = true;
  named.jpeg_size = 9;
  check(RestRecord::from_text(named.to_text(), &q) && q.names_roverd() && q.roverd_instance == 0xffffffffffffffffULL && q.roverd_motion_commands == 3 && q.have_jpeg && q.how == "shutdown",
        "they read back, and what follows them too");
  check(!RestRecord::from_text("rest 1\nrevision 1\npan 0\nroverd_run 5\n", &bad), "a half-written line is refused");
  RoverdWitness n = none;
  n.have = true;
  n.instance = named.roverd_instance;
  n.motion_commands = 3;
  check(judge_continuity(named, "3f2a-boot", n, &why) == Continuity::kContinuous && continuity_excludes_restart(named, n, &why), "the same instance and count: continuous, with no clock or rate", why);
  n.motion_commands = 4;
  check(judge_continuity(named, "3f2a-boot", n, &why) == Continuity::kNone && why.find("relayed") != std::string::npos, "one command more: not continuous", why);
  n.motion_commands = 3;
  n.instance = 5;
  check(judge_continuity(named, "3f2a-boot", n, &why) == Continuity::kNone && why.find("restarted") != std::string::npos, "another instance: not continuous", why);
  check(judge_continuity(named, "3f2a-boot", none, &why) == Continuity::kNone, "no State yet: not continuous", why);

  // the witness's rate and a restart within one run of roverslam
  RoverdWitness x;
  check(!x.unchanged_since(1000), "no State yet: it vouches for no time");
  for (int i = 0; i < 300; ++i) x.on_state(10 + i, true, true, 100 + i, 1000000000LL + i * 20000000LL, 7, 11, 2);
  check(x.have && std::fabs(x.hz - 50.0) < 0.5 && x.intent_seq == 7 && x.instance == 11 && x.motion_commands == 2, "the witness measures State's rate");
  check(x.unchanged_since(10) && !x.unchanged_since(9), "the same all along: it vouches from the first State on, not before");
  x.on_state(400, true, true, 3, 9000000000LL, 7, 11, 2);
  check(x.seq == 3 && x.hz == 0, "a sequence that goes back starts the rate again");
  check(x.unchanged_since(400) && !x.unchanged_since(399), "... and what it vouches for");
  for (int i = 0; i < 300; ++i) x.on_state(401 + i, true, true, 4 + i, 9020000000LL + i * 20000000LL, 7, 11, 2);
  x.on_state(800, true, true, 400, 16000000000LL, 7, 12, 1);
  check(x.hz == 0 && x.instance == 12 && x.motion_commands == 1, "so does another instance");
  check(x.unchanged_since(800) && !x.unchanged_since(799), "... here too");
  x.on_state(900, true, true, 401, 16020000000LL, 7, 12, 2);
  check(x.unchanged_since(900) && !x.unchanged_since(899), "a command counted: nothing from before it is vouched for");
  x.on_state(1000, true, true, 402, 16040000000LL, 8, 12, 2);
  check(x.unchanged_since(1000) && !x.unchanged_since(999), "another Intent's number (an older roverd's only word): the same");
}

void test_record_files() {
  char tmpl[] = "/tmp/rest-check-test-XXXXXX";
  const char* d = mkdtemp(tmpl);
  check(d != nullptr, "a temporary directory");
  if (d == nullptr) return;
  const std::string dir = d;
  RestRecord r;
  r.valid = true;
  r.revision = 4;
  r.pan_left_deg = 1.5;
  r.boot_id = "b";
  std::vector<unsigned char> jpeg;
  check(read_file(std::string(ROVERSLAM_TESTDATA_DIR) + "/rest-check/b0.jpg", &jpeg), "a frame");
  {
    std::ofstream t(dir + "/rest.txt");
    t << r.to_text();
    std::ofstream j(dir + "/rest.jpg", std::ios::binary);
    j.write(reinterpret_cast<const char*>(jpeg.data()), static_cast<std::streamsize>(jpeg.size()));
  }
  RestRecord got;
  std::vector<unsigned char> gj;
  std::string why;
  check(load_rest_record(dir, 4, &got, &gj, &why) && gj.size() == jpeg.size() && got.revision == 4, "the record of the loaded revision loads", why);
  check(!load_rest_record(dir, 5, &got, &gj, &why) && why.find("revision") != std::string::npos, "a record of another revision is refused, saying so", why);
  check(!load_rest_record(dir + "/nowhere", 4, &got, &gj, &why) && why.find("no rest record") != std::string::npos, "no record: refused, saying so", why);
  std::remove((dir + "/rest.txt").c_str());
  std::remove((dir + "/rest.jpg").c_str());
  std::remove(d);
}

}  // namespace

int main() {
  if (make_decoder() == nullptr) {
    std::printf("test_rest_check: SKIPPED: no JPEG decoder in this build\n");
    return 0;
  }
  test_real_frames();
  test_tight_bound_is_tighter();
  test_record();
  test_record_files();
  if (g_fail != 0) {
    std::printf("test_rest_check: %d FAILED\n", g_fail);
    return 1;
  }
  std::printf("test_rest_check: ok\n");
  return 0;
}
