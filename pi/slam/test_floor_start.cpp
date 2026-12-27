// Host test of the start's learning patch (floor_start.hpp and floor_layer.hpp FloorConfig::start_floor_only; rover-bot#149, docs/2026-12-27-start-patch.md).
// Synthetic floor cells (no camera picture): a carpet under a lamp (bright on one side, dark on the other), and things of other colours drawn into its bands.
//
//   a leg in the patch     as it was, its colour is learned and the same leg is later followed past (the fault this setting is for, kept here so that a change of the
//                          default is a decision); with start_floor_only its foot is found, and the carpet beside it is followed as before
//   the edge bands         half leg and half carpet: not learned either (a prototype of them holds the leg)
//   what is not a thing    a tape (floor beyond it), a dark half of the carpet, a wide other surface: learned as before
//   a mottled floor        most cells in no surface: the leg is learned as before rather than the floor lost
//   mostly a thing         the limit: what has most of the patch is the floor
//   a continued map        the saved model's three start frames leave the leg out too, and keep what the map had learned
//   open carpet            the model is byte for byte the one it was, on and off
//   the default            off; slam_start_learn is "patch", and takes "floor"
#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>

#include "../rover_conf.hpp"
#include "floor_layer.hpp"

namespace {

using namespace rover::slam;
using rover::TileGrid;

int failures = 0;
void check(bool ok, const std::string& what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what.c_str(), got, want);
    ++failures;
  }
}

struct Colour {
  int y, cu, cv, t;
};
constexpr Colour kWood = {205, -80, 56, 2}, kEdge = {330, -52, 30, 60}, kWhite = {908, -5, 0, 0}, kTape = {600, -100, 18, 8}, kTile = {700, 4, 0, 2};

// The carpet: brighter to the right by 2 a band, and a little darker with distance.
FloorFeatures carpet(const FloorGeometry& g) {
  FloorFeatures f;
  f.rows = g.rows;
  f.bands = g.bands;
  for (int r = 0; r < g.rows; ++r)
    for (int b = 0; b < g.bands; ++b) {
      f.y[r][b] = static_cast<std::int16_t>(430 + 2 * b - r + (r + b) % 3);
      f.cu[r][b] = static_cast<std::int16_t>(-27 + (r + b) % 2);
      f.cv[r][b] = 11;
      f.t[r][b] = static_cast<std::int16_t>(b % 3);
    }
  f.grey_u = -27;
  f.grey_v = 11;
  return f;
}
void paint(FloorFeatures* f, const Colour& c, int b0, int b1, int r0, int r1) {
  for (int r = r0; r < r1 && r < f->rows; ++r)
    for (int b = b0; b < b1; ++b) {
      f->y[r][b] = static_cast<std::int16_t>(c.y + (r + b) % 3);
      f->cu[r][b] = static_cast<std::int16_t>(c.cu);
      f->cv[r][b] = static_cast<std::int16_t>(c.cv);
      f->t[r][b] = static_cast<std::int16_t>(c.t);
    }
}
// A leg `wide` bands wide from band b0, its foot at row r0, with a half covered band on each side; it is taller than the picture.
void leg(FloorFeatures* f, const Colour& c, int b0, int wide, int r0) {
  paint(f, kEdge, b0 - 1, b0, r0, f->rows);
  paint(f, c, b0, b0 + wide, r0, f->rows);
  paint(f, kEdge, b0 + wide, b0 + wide + 1, r0, f->rows);
}

class Layer {
 public:
  explicit Layer(bool floor_only) : layer_(new FloorLayer(config(floor_only))) { check(layer_->set_image(324, 243), "the layer's geometry"); }
  static FloorConfig config(bool floor_only) {
    FloorConfig c;
    c.enabled = true;
    c.camera.mounted = true;
    c.camera.mount.pivot_height_m = 0.119;
    c.camera.mount.lens_ahead_m = 0.027;
    c.sonar_certifies = false;  // main.cpp's settings with no range sensor
    c.start_frames = 3;
    c.follower.expose_pct = 45;
    c.far_confirm_m = 0.75;
    c.declare_strip = true;
    c.start_floor_only = floor_only;
    return c;
  }
  FloorLayer& operator*() { return *layer_; }
  FloorLayer* operator->() { return layer_.get(); }
  void look(const FloorFeatures& f) {
    FloorContext c;
    c.have_pose = true;
    layer_->process(f, c, &sonar_, &fused_, [](int, int) {});
  }
  bool model_is(const FloorModel& m) const {
    std::uint8_t a[FloorModel::kStateBytes], b[FloorModel::kStateBytes];
    return layer_->model().to_bytes(a, sizeof a) == m.to_bytes(b, sizeof b) && std::memcmp(a, b, sizeof a) == 0;
  }

 private:
  std::unique_ptr<FloorLayer> layer_;
  TileGrid sonar_{0.05f, 64}, fused_{0.05f, 64};
};

void a_leg_in_the_patch(const char* name, const Colour& c, int wide, int row) {
  Layer was(false), now(true);
  FloorFeatures start = carpet(was->geometry());
  leg(&start, c, 12, wide, row);
  was.look(start);
  now.look(start);
  const std::string w = std::string(name) + ", " + std::to_string(wide) + " bands from row " + std::to_string(row) + ": ";
  check(now->start_patch().bands >= wide + 2 && now->start_patch().bands <= wide + 4, w + "the leg's bands and a band each side are left out", now->start_patch().bands, wide + 2);
  // later: the leg elsewhere, its foot in view
  FloorFeatures later = carpet(was->geometry());
  leg(&later, c, 25, 3, 10);
  was.look(later);
  now.look(later);
  const FloorColumns &a = was->last_columns(), &b = now->last_columns();
  check(a.state[26] == kFloorClear, w + "as it was, the same leg is followed past", a.foot[26], -1);
  check(b.state[26] == kFloorFoot && b.foot[26] == 10, w + "with start_floor_only its foot is found", b.foot[26], 10);
  int clear = 0;
  for (int k = 0; k < b.bands; ++k) clear += b.state[k] == kFloorClear ? 1 : 0;
  check(clear == b.bands - 5, w + "the carpet beside it is followed to the limit", clear, b.bands - 5);
}

// Learned with the setting on exactly as with it off.
void learned_as_before(const char* what, const FloorFeatures& f) {
  Layer was(false), now(true);
  was.look(f);
  now.look(f);
  check(now->start_patch().cells == 0, std::string(what) + ": nothing is left out", now->start_patch().cells, 0);
  check(now.model_is(was->model()) && !was->model().empty(), std::string(what) + ": the model is byte for byte the one it was");
}

void not_a_thing() {
  Layer l(false);
  const FloorGeometry& g = l->geometry();
  learned_as_before("open carpet", carpet(g));
  FloorFeatures f = carpet(g);
  paint(&f, kTape, 0, g.bands, 5, 8);
  learned_as_before("a tape across the patch", f);
  f = carpet(g);
  for (int r = 0; r < g.rows; ++r)
    for (int b = 0; b < 15; ++b) f.y[r][b] = static_cast<std::int16_t>(f.y[r][b] * 6 / 10);
  learned_as_before("a shadow over a third of it", f);
  f = carpet(g);
  paint(&f, kTile, 0, g.bands, 9, g.rows);
  learned_as_before("another floor (or a wall) across the picture", f);
  // each cell of the right two thirds a colour of its own, more of them than there are prototypes: the clear strip of carpet is the largest surface, but not the floor
  f = carpet(g);
  for (int r = 0; r < g.rows; ++r)
    for (int b = 14; b < g.bands; ++b) {
      const int k = (r * 7 + b * 3) % 29;
      f.y[r][b] = static_cast<std::int16_t>(80 + 30 * k);
      f.cu[r][b] = static_cast<std::int16_t>(-120 + 40 * (k % 7));
      f.cv[r][b] = static_cast<std::int16_t>(-100 + 40 * (k % 6));
    }
  leg(&f, kWood, 4, 2, 0);
  learned_as_before("a mottled picture with a leg in it", f);
}

// The limit: when the thing has most of the patch it is taken for the floor, as its colour always was learned, and the strip of floor beside it for the thing.
void mostly_a_thing() {
  Layer now(true);
  FloorFeatures f = carpet(now->geometry());
  paint(&f, kWood, 0, 32, 0, f.rows);
  now.look(f);
  check(now->start_patch().skip[0][36] == 1 && now->start_patch().skip[0][10] == 0, "a thing over four fifths of the patch is taken for the floor (known limit)");
}

void a_continued_map() {
  Layer first(true), now(true);
  first.look(carpet(first->geometry()));
  now->load_model(first->model());
  FloorFeatures f = carpet(now->geometry());
  leg(&f, kWood, 12, 4, 0);
  for (int k = 0; k < 5; ++k) now.look(f);
  check(now->start_used() == 3 && now->stats().start_things == 3, "a continued map: the leg is left out of all three start frames", static_cast<double>(now->stats().start_things), 3);
  bool wood = false;
  for (int k = 0; k < now->model().size(); ++k) wood = wood || floor_in_proto(now->config().follower, now->model().proto(k), kWood.y, kWood.cu, kWood.cv, kWood.t);
  check(!wood && now->model().size() >= first->model().size(), "a continued map: its model is kept and does not hold the leg", now->model().size(), first->model().size());
}

void the_setting() {
  check(!FloorConfig().start_floor_only, "start_floor_only is off by default");
  const std::string path = "/tmp/rover-start-learn-" + std::to_string(static_cast<long>(::getpid())) + ".conf";
  ::setenv("ROVER_CONF", path.c_str(), 1);
  const auto value = [&](const char* line) {
    std::FILE* f = std::fopen(path.c_str(), "w");
    if (f == nullptr) return std::string("no file");
    std::fputs(line, f);
    std::fclose(f);
    return rover_conf::read("test_floor_start").at("slam_start_learn");
  };
  check(value("") == "patch", "slam_start_learn is \"patch\" by default");
  check(value("slam_start_learn = floor\n") == "floor", "slam_start_learn takes \"floor\"");
  std::remove(path.c_str());
}

}  // namespace

int main() {
  a_leg_in_the_patch("wood", kWood, 2, 0);
  a_leg_in_the_patch("wood", kWood, 8, 0);
  a_leg_in_the_patch("wood", kWood, 3, 7);
  a_leg_in_the_patch("white", kWhite, 3, 0);
  not_a_thing();
  mostly_a_thing();
  a_continued_map();
  the_setting();
  if (failures != 0) {
    std::fprintf(stderr, "test_floor_start: %d failures\n", failures);
    return 1;
  }
  std::puts("test_floor_start: ok");
  return 0;
}
