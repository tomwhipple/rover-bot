// Host test of the camera's floor model kept with the map (rover-bot#123; floor_model_store.hpp, map_dir.hpp's floor.rvfm, the keeper's commit,
// FloorLayer::load_model). Synthetic floor cells only (no camera picture): a carpet is a block of cells of one colour, brightness and grain.
//
//   round trip            a model learnt from two carpets, committed by the keeper with the map, loaded back: the same prototypes, chosen by the start
//   torn / mismatched     a floor.rvfm cut short, one of the right size with other bytes, one missing, one of a newer version: the revision still
//                         loads, the model is refused, the default is used, and the line says why
//   old map               a revision saved with no model (before models were kept): the default, saying so
//   new map               no map: the default, and the layer declares the model from the first frames as before
//   continue              the saved model is in the layer before the first frame (it follows a carpet it learnt in an earlier run at once), and the
//                         start's first frames add the floor it stands on
//   carried               a run with no camera floor keeps the continued map's model in its revisions; a run whose model is empty saves none
//   cost                  the model's size, and the commit's time with and without it (printed, not asserted)
#include <ftw.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "floor_model_store.hpp"
#include "station_keeper.hpp"

namespace {

using namespace rover::slam;
using rover::TileGrid;

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

bool has(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }

std::string temp_root() {
  const char* base = std::getenv("TMPDIR");
  if (base == nullptr || *base == '\0') base = "/tmp";
  std::string t = std::string(base) + "/rover-floormodel-XXXXXX";
  std::vector<char> buf(t.begin(), t.end());
  buf.push_back('\0');
  if (mkdtemp(buf.data()) == nullptr) std::exit(1);
  return buf.data();
}

int rm_cb(const char* p, const struct stat*, int, struct FTW*) { return ::remove(p); }
void rm_tree(const std::string& root) { nftw(root.c_str(), rm_cb, 16, FTW_DEPTH | FTW_PHYS); }

bool write_file(const std::string& path, const std::vector<unsigned char>& bytes) {
  std::FILE* f = std::fopen(path.c_str(), "wb");
  if (f == nullptr) return false;
  const bool ok = std::fwrite(bytes.data(), 1, bytes.size(), f) == bytes.size();
  return std::fclose(f) == 0 && ok;
}

// A carpet: (y, cu, cv, t) in the follower's units.
struct Carpet {
  int y, cu, cv, t;
};
constexpr Carpet kLab = {420, 12, -8, 18};      // the lab's pale carpet
constexpr Carpet kHall = {230, -30, 40, 30};    // the hallway's darker one, far outside the lab's limits

// Cells: rows x bands, the bands [b0, b1) of `a` and the rest of `b`.
void fill(FloorFeatures* f, int rows, int bands, const Carpet& a, const Carpet& b, int split) {
  f->rows = rows;
  f->bands = bands;
  for (int r = 0; r < rows; ++r)
    for (int k = 0; k < bands; ++k) {
      const Carpet& c = k < split ? a : b;
      f->y[r][k] = static_cast<std::int16_t>(c.y + (r + k) % 3 - 1);  // (a little texture of values, inside the learning limits)
      f->cu[r][k] = static_cast<std::int16_t>(c.cu);
      f->cv[r][k] = static_cast<std::int16_t>(c.cv);
      f->t[r][k] = static_cast<std::int16_t>(c.t);
    }
  f->grey_u = 3;
  f->grey_v = -2;
}

// A model that has learnt both carpets (the lab's from the start, the hallway's by being driven over).
FloorModel learnt_model() {
  FloorFeatures f;
  fill(&f, 16, 40, kLab, kHall, 20);
  FloorModel m;
  m.learn(f, FloorParams(), nullptr, 0, 16, true);
  return m;
}

bool same_model(const FloorModel& a, const FloorModel& b) {
  if (a.size() != b.size()) return false;
  for (int i = 0; i < a.size(); ++i) {
    const FloorProto &p = a.proto(i), &q = b.proto(i);
    if (p.y != q.y || p.cu != q.cu || p.cv != q.cv || p.t != q.t || p.gu != q.gu || p.gv != q.gv || p.w != q.w) return false;
  }
  return true;
}

// A keeper with no camera: it commits on a console save (on_save), which is all this needs.
struct NoDecoder : GreyDecoder {
  bool decode_half_grey(const unsigned char*, std::size_t, unsigned char*, std::size_t, int*, int*) override { return false; }
  bool decode_full_grey(const unsigned char*, std::size_t, unsigned char*, std::size_t, int*, int*) override { return false; }
};
struct NoDescriber : KeyframeDescriber {
  bool describe(const unsigned char*, int, int, FeatureSet*) override { return false; }
};

MapConfig floor_config(bool floor_on) {
  MapConfig c;
  c.floor.enabled = floor_on;
  c.floor.sonar_certifies = false;
  c.floor.start_frames = 3;
  return c;
}

// One run of the keeper on `mapper`: start (with `lm`, or a new map), one save. True when it saved.
bool keeper_run(const std::string& root, const std::string& id, const Mapper& mapper, const LoadedMap* lm, std::string* err) {
  NoDecoder dec;
  NoDescriber desc;
  SpscRing<KeyFrameSlot> frames{4};
  SpscRing<KeepMsg> out{64};
  KeeperConfig kc;
  kc.root = root;
  kc.map_id = id;
  kc.boot_id = "boot-1";
  Keeper k(kc, &dec, &desc, &frames, &out);
  if (!k.start(lm, err)) return false;
  PoseIn pose;
  pose.valid = true;
  return k.on_save(mapper, pose, true, "floor-model-test", err);
}

std::string newest_rev_dir(const std::string& root, const std::string& id, const LoadedMap& lm) {
  return root + "/" + id + "/" + map_dir_detail::rev_name(lm.info.seq);
}

// ---- round trip, and the start that continues it ----
void the_round_trip(const std::string& root) {
  const FloorModel learnt = learnt_model();
  check(learnt.size() == 2, "the synthetic model has learnt both carpets", learnt.size(), 2);
  const std::vector<unsigned char> bytes = floor_model_bytes(learnt);
  check(bytes.size() == FloorModel::kStateBytes && bytes.size() == 104, "the model is 104 bytes", static_cast<double>(bytes.size()), 104);
  check(floor_model_bytes(FloorModel()).empty(), "an empty model has no bytes (a revision then names none)");

  Mapper mapper(floor_config(true));
  check(mapper.load_floor_model(learnt), "the mapper with a camera floor takes a model");
  std::string err;
  check(keeper_run(root, "map-fm", mapper, nullptr, &err), "the keeper saves the map");
  if (!err.empty()) std::fprintf(stderr, "  (%s)\n", err.c_str());
  LoadedMap lm;
  std::string why;
  check(load_map(root, "map-fm", 64, &lm, &why), "the map loads");
  check(lm.info.has_floor_model && lm.info.floor_model_bytes == 104, "its manifest names the floor model", lm.info.floor_model_bytes, 104);
  check(lm.floor_model == bytes && lm.floor_model_note.empty(), "the model's bytes come back as saved");
  struct stat sb;
  check(::stat((newest_rev_dir(root, "map-fm", lm) + "/" + kFloorModelFile).c_str(), &sb) == 0 && sb.st_size == 104, "floor.rvfm is in the revision");
  check(::stat((newest_rev_dir(root, "map-fm", lm) + "/" + kFloorModelFile + ".tmp").c_str(), &sb) != 0, "and no temporary file is left");

  const FloorModelChoice c = choose_floor_model(&lm);
  check(c.saved && !c.refused && same_model(c.model, learnt), "the start that continues the map takes the saved model, prototype for prototype");
  check(has(c.line, "the map's") && has(c.line, "2 prototypes") && has(c.brief, "the map's"), "and says so");
  if (!has(c.line, "the map's")) std::fprintf(stderr, "  (%s)\n", c.line.c_str());

  // The continued run: the layer has the model before the first frame, follows the hallway's carpet at once, and the start's frames add to it.
  FloorConfig fc = floor_config(true).floor;
  fc.cell_m = 0.05;
  FloorLayer layer(fc);
  check(layer.set_image(324, 243), "the layer's geometry");
  layer.load_model(c.model);
  check(layer.model_loaded() && layer.model().size() == 2, "the layer holds the saved model before any frame", layer.model().size(), 2);
  TileGrid sonar(0.05f, 64), fused(0.05f, 64);
  FloorContext ctx;
  ctx.have_pose = true;
  FloorFeatures f;
  // the start on the lab's carpet (its three declared frames refresh the lab's prototype), then the hallway's carpet: held by the saved model
  // (the new map's test below: a model declared on the lab's carpet alone does not hold it)
  fill(&f, layer.geometry().rows, layer.geometry().bands, kLab, kLab, 0);
  for (int i = 0; i < 3; ++i) layer.process(f, ctx, &sonar, &fused, [](int, int) {});
  check(layer.model().size() == 2 && layer.stats().learned_start == 3, "the start's frames on the lab's carpet refresh the saved model", layer.model().size(), 2);
  fill(&f, layer.geometry().rows, layer.geometry().bands, kHall, kHall, 0);
  layer.process(f, ctx, &sonar, &fused, [](int, int) {});
  check(std::string(layer.last_status()) == "used", "a continued map follows the hallway's carpet it learnt in an earlier run");
  if (std::string(layer.last_status()) != "used") std::fprintf(stderr, "  (status: %s)\n", layer.last_status());
  // a third carpet under the rover at the start (the bedroom's): declared, and added to what was saved
  FloorLayer layer2(fc);
  check(layer2.set_image(324, 243), "the layer's geometry");
  layer2.load_model(c.model);
  const Carpet bedroom = {600, 50, 20, 10};
  fill(&f, layer2.geometry().rows, layer2.geometry().bands, bedroom, bedroom, 0);
  layer2.process(f, ctx, &sonar, &fused, [](int, int) {});
  check(layer2.model().size() == 3 && layer2.stats().learned_start == 1, "the start's frames still declare the floor it stands on, beside the saved model",
        layer2.model().size(), 3);
}

// ---- new map: the default ----
void the_new_map() {
  const FloorModelChoice c = choose_floor_model(nullptr);
  check(!c.saved && !c.refused && c.model.empty() && has(c.line, "the default") && has(c.line, "a new map"), "a new map: the default model");
  FloorConfig fc = floor_config(true).floor;
  fc.cell_m = 0.05;
  FloorLayer layer(fc);
  check(layer.set_image(324, 243), "the layer's geometry");
  check(layer.model().empty() && !layer.model_loaded(), "a new map's layer starts empty");
  TileGrid sonar(0.05f, 64), fused(0.05f, 64);
  FloorContext ctx;
  ctx.have_pose = true;
  FloorFeatures f;
  fill(&f, layer.geometry().rows, layer.geometry().bands, kLab, kLab, 0);
  for (int i = 0; i < 5; ++i) layer.process(f, ctx, &sonar, &fused, [](int, int) {});
  check(layer.model().size() == 1 && layer.stats().learned_start == 1, "and declares the model from its first frame, as before", layer.model().size(), 1);
  check(std::string(layer.last_status()) == "used", "then follows the carpet it declared");
  // the hallway is not in a model declared on the lab's carpet: no floor in the picture
  fill(&f, layer.geometry().rows, layer.geometry().bands, kHall, kHall, 0);
  layer.process(f, ctx, &sonar, &fused, [](int, int) {});
  check(std::string(layer.last_status()) != "used", "a new map's model does not hold the hallway's carpet (what the saved model fixes)");
  // a mapper with no camera floor takes no model
  Mapper no_floor(floor_config(false));
  check(!no_floor.load_floor_model(learnt_model()), "a mapper with no camera floor takes no model");
}

// ---- old maps, torn and mismatched files ----
void the_refusals(const std::string& root) {
  // an old map: a revision saved with no model (as every revision before this change)
  {
    Mapper mapper(floor_config(false));
    std::string err;
    check(keeper_run(root, "map-old", mapper, nullptr, &err), "an old-style map is saved (no camera floor: no model)");
    LoadedMap lm;
    std::string why;
    check(load_map(root, "map-old", 64, &lm, &why) && !lm.info.has_floor_model && lm.floor_model.empty(), "it loads, with no model");
    const FloorModelChoice c = choose_floor_model(&lm);
    check(!c.saved && !c.refused && has(c.line, "the default") && has(c.line, "has no saved floor model"), "the default, saying the map has none");
    std::vector<unsigned char> mb;
    check(map_dir_detail::read_whole(newest_rev_dir(root, "map-old", lm) + "/manifest", &mb) &&
              std::string(mb.begin(), mb.end()).find("floor_model") == std::string::npos,
          "its manifest has no floor_model line (as before)");
  }
  // a camera floor whose model is still empty (nothing learnt yet, or the saved one refused): no model saved
  {
    Mapper mapper(floor_config(true));
    std::string err;
    check(keeper_run(root, "map-empty", mapper, nullptr, &err), "a map saved with an empty model");
    LoadedMap lm;
    std::string why;
    check(load_map(root, "map-empty", 64, &lm, &why) && !lm.info.has_floor_model, "names no model");
  }
  const std::string id = "map-fm";
  LoadedMap good;
  std::string why;
  check(load_map(root, id, 64, &good, &why) && !good.floor_model.empty(), "the saved map with its model");
  const std::string file = newest_rev_dir(root, id, good) + "/" + kFloorModelFile;
  const std::vector<unsigned char> bytes = good.floor_model;
  // torn: the file cut short
  check(write_file(file, std::vector<unsigned char>(bytes.begin(), bytes.begin() + 50)), "floor.rvfm cut short");
  LoadedMap lm;
  check(load_map(root, id, 64, &lm, &why) && lm.info.seq == good.info.seq && lm.revisions_refused == 0, "the revision still loads (the model is advisory)");
  check(lm.floor_model.empty() && has(lm.floor_model_note, "torn"), "the torn model is refused, and why");
  FloorModelChoice c = choose_floor_model(&lm);
  check(!c.saved && c.refused && c.model.empty() && has(c.line, "REFUSED") && has(c.line, "torn"), "the start uses the default and says the saved one was refused");
  if (!has(c.line, "torn")) std::fprintf(stderr, "  (%s)\n", c.line.c_str());
  // mismatched: the right size, other bytes (another model, or a flipped bit)
  std::vector<unsigned char> other = bytes;
  other[20] ^= 0x10;
  check(write_file(file, other), "floor.rvfm with other bytes");
  check(load_map(root, id, 64, &lm, &why) && lm.floor_model.empty() && has(lm.floor_model_note, "CRC-32"), "a model that is not the one named is refused");
  c = choose_floor_model(&lm);
  check(!c.saved && c.refused && has(c.line, "CRC-32"), "the default, and why");
  // missing
  check(::unlink(file.c_str()) == 0, "floor.rvfm removed");
  check(load_map(root, id, 64, &lm, &why) && lm.floor_model.empty() && has(lm.floor_model_note, "no readable"), "a missing model file is refused");
  check(write_file(file, bytes), "floor.rvfm put back");
  check(load_map(root, id, 64, &lm, &why) && lm.floor_model == bytes, "and the model loads again");
  // a newer version of the model's bytes, named rightly by its manifest: the revision loads, the model is not one this build reads
  {
    MapDir md(root, "map-newer");
    std::uint64_t seq = 0;
    check(md.open(&seq), "a map directory");
    RevisionInfo info;
    info.seq = seq;
    std::vector<unsigned char> newer = bytes;
    newer[0] = static_cast<unsigned char>((FloorModel::kStateVersion + 1) & 0xff);
    check(md.commit(&info, nullptr, 0, nullptr, nullptr, 0, 0, &newer), "committed with a newer model");
    LoadedMap ln;
    check(load_map(root, "map-newer", 64, &ln, &why) && ln.floor_model == newer, "its bytes load (size and CRC as named)");
    c = choose_floor_model(&ln);
    check(!c.saved && c.refused && has(c.line, "another version"), "the start refuses a model it cannot read, and uses the default");
  }
  // a wrong floor_model line makes the manifest wrong (like any line)
  RevisionInfo r;
  r.map_id = "x";
  r.seq = 1;
  r.has_floor_model = true;
  r.floor_model_bytes = 104;
  r.floor_model_crc = 0xdeadbeef;
  const std::string text = MapDir::manifest_text(r);
  check(has(text, "floor_model 104 deadbeef\n"), "the manifest's line", 0, 0);
  RevisionInfo back;
  check(parse_manifest(std::vector<unsigned char>(text.begin(), text.end()), &back, &why) && back.has_floor_model && back.floor_model_bytes == 104 &&
            back.floor_model_crc == 0xdeadbeefu,
        "and it parses back");
}

// ---- a run with no camera floor keeps the continued map's model; a run with one saves its own ----
void the_carried_model(const std::string& root) {
  LoadedMap lm;
  std::string why;
  check(load_map(root, "map-fm", 64, &lm, &why) && !lm.floor_model.empty(), "the map with its model");
  const std::vector<unsigned char> saved = lm.floor_model;
  {
    Mapper mapper(floor_config(false));
    std::string err;
    check(keeper_run(root, "map-fm", mapper, &lm, &err), "a run with no camera floor continues it and saves");
  }
  LoadedMap l2;
  check(load_map(root, "map-fm", 64, &l2, &why) && l2.info.seq == lm.info.seq + 1 && l2.floor_model == saved, "its revision keeps the map's model");
  {
    Mapper mapper(floor_config(true));
    FloorModel m;
    const FloorModelChoice c = choose_floor_model(&l2);
    check(c.saved, "the model is chosen");
    m = c.model;
    FloorFeatures f;
    fill(&f, 16, 40, {600, 50, 20, 10}, {600, 50, 20, 10}, 0);
    m.learn(f, FloorParams(), nullptr, 0, 16, true);  // (the run learns a third carpet)
    mapper.load_floor_model(m);
    std::string err;
    check(keeper_run(root, "map-fm", mapper, &l2, &err), "a run with a camera floor that learnt more saves");
    LoadedMap l3;
    check(load_map(root, "map-fm", 64, &l3, &why) && l3.floor_model == floor_model_bytes(m) && l3.floor_model != saved, "its revision has the model as it now stands");
    const FloorModelChoice c3 = choose_floor_model(&l3);
    check(c3.saved && c3.model.size() == 3, "three prototypes come back", c3.model.size(), 3);
  }
}

// ---- the cost on a revision: size and the commit's time with and without the model (printed) ----
void the_cost(const std::string& root) {
  TileGrid g(0.05f, 64);
  for (int i = 0; i < 40; ++i) g.add(i * 13 % 600 - 300, i * 7 % 400 - 200, i % 20 - 10);  // a few tiles of a small map
  std::vector<MapStore::TileRef> refs;
  g.for_each_tile([&](int tx, int ty, const std::int8_t* cells) { refs.push_back(MapStore::TileRef{tx, ty, g.tile_revision(tx, ty), cells}); });
  const std::vector<unsigned char> bytes = floor_model_bytes(learnt_model());
  double ms[2] = {0, 0};
  constexpr int kN = 20;
  for (int with = 0; with < 2; ++with) {
    MapDir md(root, with ? "cost-with" : "cost-without");
    std::uint64_t seq = 0;
    md.open(&seq);
    std::vector<double> t;
    for (int i = 0; i < kN; ++i) {
      RevisionInfo info;
      info.seq = seq++;
      info.map_revision = g.revision();
      const auto t0 = std::chrono::steady_clock::now();
      const bool ok = md.commit(&info, refs.data(), refs.size(), nullptr, nullptr, 0, 0, with ? &bytes : nullptr);
      t.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
      check(ok, "a cost commit");
    }
    std::sort(t.begin(), t.end());
    ms[with] = t[t.size() / 2];
  }
  std::printf("test_floor_model_store: the model is %zu bytes; a revision of %zu tiles commits in %.2f ms with it, %.2f ms without (median of %d, %s)\n", bytes.size(),
              refs.size(), ms[1], ms[0], kN, root.c_str());
}

}  // namespace

int main() {
  const std::string root = temp_root();
  the_new_map();
  the_round_trip(root);
  the_refusals(root);
  the_carried_model(root);
  the_cost(root);
  rm_tree(root);
  if (failures != 0) {
    std::fprintf(stderr, "test_floor_model_store: %d failure(s)\n", failures);
    return 1;
  }
  std::puts("test_floor_model_store: ok");
  return 0;
}
