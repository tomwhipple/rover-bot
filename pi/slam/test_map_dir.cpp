// Host test of the saved map's directory (pi/slam/map_dir.hpp): a round trip of tiles, stations, keyframes; the
// newest revision that checks out is the one loaded (a damaged tile file, a missing keyframe, a cut manifest each
// fall back one revision); leftovers of a save that did not finish are ignored and removed; old revisions are
// pruned; and a writer killed with SIGKILL at random moments, again and again, always leaves a map whose newest
// loadable revision is a whole one that a writer's own record of what it committed agrees with.
#include <signal.h>
#include <sys/wait.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "map_dir.hpp"
#include "off_limits.hpp"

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

std::string temp_root() {
  const char* base = std::getenv("TMPDIR");
  if (base == nullptr || *base == '\0') base = "/tmp";
  std::string t = std::string(base) + "/rover-mapdir-XXXXXX";
  std::vector<char> buf(t.begin(), t.end());
  buf.push_back('\0');
  if (mkdtemp(buf.data()) == nullptr) std::exit(1);
  return buf.data();
}

// Removes a map directory this test made (the files it knows, flat directories, objects).
void remove_map(const std::string& root, const std::string& id) {
  const std::string dir = root + "/" + id;
  for (const std::uint64_t seq : map_dir_detail::list_revisions(dir)) map_dir_detail::remove_flat_dir(dir + "/" + map_dir_detail::rev_name(seq));
  if (DIR* d = ::opendir(dir.c_str())) {
    std::vector<std::string> names;
    while (const dirent* e = ::readdir(d)) {
      const std::string n = e->d_name;
      if (n != "." && n != "..") names.push_back(n);
    }
    ::closedir(d);
    for (const std::string& n : names) {
      if (n == "objects" || (n.size() > 4 && n.compare(0, 4, "rev-") == 0)) map_dir_detail::remove_flat_dir(dir + "/" + n);
      else ::unlink((dir + "/" + n).c_str());
    }
  }
  ::rmdir(dir.c_str());
  ::rmdir(root.c_str());
}

Station make_station(std::uint32_t id) {
  Station s;
  s.id = id;
  s.t_stop_ns = 1000 + id;
  s.t_end_ns = 2000 + id;
  s.x = 0.5 * id;
  s.y = -0.25 * id;
  s.heading = 0.1 * id;
  for (int k = 0; k < 9; ++k) s.cov[k] = 0.001 * (k + 1);
  s.pan_min_deg = -70;
  s.pan_max_deg = 70;
  s.n_sweep = 100 + id;
  for (std::uint32_t k = 0; k < s.n_sweep; ++k) {
    s.sweep[k].t_ns = 1000 + static_cast<std::int64_t>(k) * 50000000;
    s.sweep[k].pan_deg = static_cast<float>(-70.0 + 1.4 * k);
    s.sweep[k].range_cm = k % 7 == 0 ? -1.0f : 150.0f + static_cast<float>(k);
  }
  s.n_keyframes = 2;
  s.keyframe_ids[0] = id * 10;
  s.keyframe_ids[1] = id * 10 + 1;
  return s;
}

FeatureSet make_features(std::uint32_t seed) {
  FeatureSet f;
  f.width = 648;
  f.height = 486;
  for (std::uint32_t i = 0; i < 40; ++i) {
    KeyPointRec k;
    k.x = static_cast<float>(i * 3 + seed);
    k.y = static_cast<float>(i * 2);
    k.size = 31;
    k.angle = static_cast<float>(i);
    k.response = 0.01f * static_cast<float>(i);
    k.octave = static_cast<std::int32_t>(i % 4);
    f.points.push_back(k);
  }
  f.descriptors.resize(40 * kDescriptorBytes);
  for (std::size_t i = 0; i < f.descriptors.size(); ++i) f.descriptors[i] = static_cast<unsigned char>(i * 7 + seed);
  return f;
}

std::vector<unsigned char> fake_jpeg(std::uint32_t id) {
  std::vector<unsigned char> j(300 + id * 3);
  for (std::size_t i = 0; i < j.size(); ++i) j[i] = static_cast<unsigned char>((i * 31 + id) & 0xff);
  j[0] = 0xff;
  j[1] = 0xd8;
  return j;
}

// Adds station `id` (two keyframes) to the map and returns the revision info to commit.
void add_station(MapDir* md, RevisionInfo* info, std::uint32_t id) {
  Station s = make_station(id);
  StationRow row;
  row.id = id;
  row.x = s.x;
  row.y = s.y;
  row.heading = s.heading;
  for (int k = 0; k < 9; ++k) row.cov[k] = s.cov[k];
  row.t_stop_boot_ns = s.t_stop_ns;
  row.stamp_wall_ns = 5000000000LL + id;
  for (std::uint32_t k = 0; k < 2; ++k) {
    KeyframeRow kf;
    kf.id = id * 10 + k;
    kf.station_id = id;
    kf.pan_deg = -30.0 + 60.0 * k;
    kf.x = s.x;
    kf.y = s.y;
    kf.heading = s.heading;
    kf.capture_wall_ns = 5000000000LL + static_cast<std::int64_t>(id) * 100 + k;
    kf.att_valid = k == 1;  // the second keyframe of each station has an attitude: 3.44 degrees nose down, 0.7 right side down
    if (kf.att_valid) {
      kf.att_pitch_rad = 0.0600;
      kf.att_roll_rad = -0.01234567;
    }
    const std::vector<unsigned char> j = fake_jpeg(kf.id);
    if (!md->write_keyframe(&kf, 123 + k, j.data(), j.size(), make_features(kf.id))) check(false, md->error().c_str());
    info->keyframes.push_back(kf);
    row.keyframe_ids.push_back(kf.id);
  }
  if (!md->write_station(s, row.stamp_wall_ns)) check(false, md->error().c_str());
  info->stations.push_back(row);
}

// A grid whose tile contents say which save made them.
void fill_grid(TileGrid* g, std::uint32_t n) {
  for (std::uint32_t t = 0; t < n; ++t) {
    std::int8_t* c = g->tile_cells(static_cast<int>(t) - 1, static_cast<int>(t % 2));
    g->begin_revision();
    for (std::size_t i = 0; i < TileGrid::kTileCells; ++i) c[i] = static_cast<std::int8_t>((i + static_cast<std::size_t>(t) * 13 + n) % 100);
    g->mark_changed(static_cast<int>(t) - 1, static_cast<int>(t % 2));
  }
}

bool commit(MapDir* md, RevisionInfo* info, const TileGrid& g, std::uint64_t seq, bool clean) {
  info->seq = seq;
  info->map_revision = g.revision();
  info->saved_wall_ns = 7000000000LL + static_cast<std::int64_t>(seq);
  info->clean = clean;
  info->have_last_pose = true;
  info->last_x = 1.5;
  info->last_y = -2.5;
  info->last_heading = 0.75;
  info->have_last_sd = true;
  info->last_sd_m = 0.51;
  info->last_sd_rad = 0.125;
  info->boot_id = "boot-abc";
  info->cell_m = g.cell_m();
  std::vector<MapStore::TileRef> refs;
  g.for_each_tile([&](int tx, int ty, const std::int8_t* cells) { refs.push_back(MapStore::TileRef{tx, ty, g.tile_revision(tx, ty), cells}); });
  return md->commit(info, refs.data(), refs.size());
}

void round_trip_and_fallbacks() {
  const std::string root = temp_root();
  MapDir md(root, "map-test");
  std::uint64_t next = 0;
  check(md.open(&next) && next == 1, "open on a new map says revision 1", static_cast<double>(next), 1);
  TileGrid g(0.05f, 64);
  RevisionInfo info;
  for (std::uint32_t id = 0; id < 3; ++id) {
    fill_grid(&g, id + 1);
    add_station(&md, &info, id);
    check(commit(&md, &info, g, next++, id == 2), md.error().c_str());
  }
  LoadedMap lm;
  std::string why;
  check(load_map(root, "map-test", 64, &lm, &why), why.c_str());
  check(lm.info.seq == 3 && lm.info.clean && lm.info.stations.size() == 3 && lm.info.keyframes.size() == 6, "the newest revision loads whole",
        static_cast<double>(lm.info.seq), 3);
  check(lm.grid && lm.grid->tiles() == g.tiles() && lm.grid->revision() == g.revision(), "its tiles and revision");
  bool same = lm.grid != nullptr;
  if (same) g.for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
      for (int j = 0; j < 64; ++j)
        for (int i = 0; i < 64; ++i)
          if (lm.grid->get(tx * 64 + i, ty * 64 + j) != cells[j * 64 + i]) same = false;
      if (lm.grid->tile_revision(tx, ty) != g.tile_revision(tx, ty)) same = false;
    });
  check(same, "every cell and tile revision comes back");
  check(lm.info.have_last_pose && lm.info.last_x == 1.5 && lm.info.last_y == -2.5 && lm.info.last_heading == 0.75 && lm.info.boot_id == "boot-abc", "last pose and boot id");
  check(lm.info.have_last_sd && lm.info.last_sd_m == 0.51 && lm.info.last_sd_rad == 0.125, "the last pose's sd", lm.info.last_sd_m, 0.51);
  check(lm.stations.size() == 3 && lm.stations[2]->n_sweep == 102 && lm.stations[2]->sweep[5].pan_deg == static_cast<float>(-70.0 + 1.4 * 5) &&
            lm.stations[2]->keyframe_ids[1] == 21 && std::fabs(lm.stations[1]->cov[4] - 0.005) < 1e-12,
        "the station objects come back with their sweeps");
  check(lm.info.stations[1].x == 0.5 && lm.info.stations[1].keyframe_ids.size() == 2 && std::fabs(lm.info.stations[1].cov[8] - 0.009) < 1e-12, "the graph rows");
  {
    int with = 0, without = 0;
    bool right = true;
    for (const KeyframeRow& k : lm.info.keyframes) {
      if (k.att_valid) {
        ++with;
        right = right && std::fabs(k.att_pitch_rad - 0.0600) < 1e-9 && std::fabs(k.att_roll_rad + 0.01234567) < 1e-9;
      } else {
        ++without;
        right = right && k.att_pitch_rad == 0 && k.att_roll_rad == 0;
      }
    }
    check(with > 0 && with == without && right, "the keyframes' attitudes (valid or not) come back in the manifest");
  }
  // a keyframe's features read back
  KeyframeRow kr;
  std::int64_t tb = 0;
  FeatureSet fs;
  check(read_keyframe_object(map_dir_detail::object_path(root + "/map-test", "kf", 21, "rvkf"), &kr, &tb, &fs) && kr.id == 21 && tb == 124 && fs.points.size() == 40 &&
            fs.descriptors == make_features(21).descriptors && fs.points[7].x == make_features(21).points[7].x,
        "a keyframe's features read back");
  std::vector<unsigned char> jb;
  check(map_dir_detail::read_whole(md.keyframe_jpeg_path(21), &jb) && jb == fake_jpeg(21) && crc32(jb.data(), jb.size()) == lm.info.keyframes[5].jpeg_crc,
        "its JPEG is the bytes given");
  auto maps = list_maps(root);
  check(maps.size() == 1 && maps[0].id == "map-test" && maps[0].seq == 3, "list_maps finds it");

  // damage the newest: one tile byte
  const std::string r3 = root + "/map-test/" + map_dir_detail::rev_name(3);
  {
    std::vector<unsigned char> b;
    map_dir_detail::read_whole(r3 + "/tiles.rvmap", &b);
    b[100] ^= 0x40;
    FILE* f = std::fopen((r3 + "/tiles.rvmap").c_str(), "wb");
    std::fwrite(b.data(), 1, b.size(), f);
    std::fclose(f);
  }
  LoadedMap l2;
  check(load_map(root, "map-test", 64, &l2, &why) && l2.info.seq == 2 && l2.revisions_refused == 1 && l2.info.stations.size() == 2,
        "a damaged tile falls back to the revision before", static_cast<double>(l2.info.seq), 2);
  // delete a keyframe JPEG that revision 2 names: falls back to 1
  ::unlink(md.keyframe_jpeg_path(11).c_str());
  LoadedMap l3;
  check(load_map(root, "map-test", 64, &l3, &why) && l3.info.seq == 1 && l3.revisions_refused == 2, "a missing keyframe falls back again", static_cast<double>(l3.info.seq), 1);
  // a cut manifest in revision 1: nothing loads
  {
    std::vector<unsigned char> b;
    const std::string m1 = root + "/map-test/" + map_dir_detail::rev_name(1) + "/manifest";
    map_dir_detail::read_whole(m1, &b);
    FILE* f = std::fopen(m1.c_str(), "wb");
    std::fwrite(b.data(), 1, b.size() / 2, f);
    std::fclose(f);
  }
  LoadedMap l4;
  check(!load_map(root, "map-test", 64, &l4, &why) && !why.empty(), "with every revision damaged nothing loads, and it says why");
  remove_map(root, "map-test");
}

void leftovers_and_pruning() {
  const std::string root = temp_root();
  MapDir md(root, "map-prune");
  std::uint64_t next = 0;
  md.open(&next);
  TileGrid g(0.05f, 64);
  RevisionInfo info;
  for (std::uint32_t i = 0; i < 8; ++i) {
    fill_grid(&g, 1 + i % 3);
    if (i < 3) add_station(&md, &info, i);
    check(commit(&md, &info, g, next++, false), md.error().c_str());
  }
  check(map_dir_detail::list_revisions(root + "/map-prune").size() == static_cast<std::size_t>(kKeepRevisions), "only the newest revisions are kept",
        static_cast<double>(map_dir_detail::list_revisions(root + "/map-prune").size()), kKeepRevisions);
  // leftovers: a rev-N.tmp, an object .tmp
  ::mkdir((root + "/map-prune/rev-000000009.tmp").c_str(), 0755);
  FILE* f = std::fopen((root + "/map-prune/rev-000000009.tmp/tiles.rvmap").c_str(), "wb");
  std::fputs("half", f);
  std::fclose(f);
  f = std::fopen((root + "/map-prune/objects/st-000099.rvst.tmp").c_str(), "wb");
  std::fputs("half", f);
  std::fclose(f);
  MapDir again(root, "map-prune");
  std::uint64_t n2 = 0;
  check(again.open(&n2) && n2 == 9, "a reopened map goes on from the newest revision", static_cast<double>(n2), 9);
  struct stat st;
  check(::stat((root + "/map-prune/rev-000000009.tmp").c_str(), &st) != 0 && ::stat((root + "/map-prune/objects/st-000099.rvst.tmp").c_str(), &st) != 0,
        "the leftovers of a save that did not finish are removed");
  LoadedMap lm;
  std::string why;
  check(load_map(root, "map-prune", 64, &lm, &why) && lm.info.seq == 8, "the newest loads");
  check(!valid_map_id("../etc") && !valid_map_id("a/b") && !valid_map_id("") && !valid_map_id(".hidden") && valid_map_id("map-20261206-134501"), "map ids are directory-safe");
  remove_map(root, "map-prune");
}

// A child saves as fast as it can, each save a revision of a growing map, and writes the number it has committed
// to a file after each commit (plain, no sync: the parent's kill leaves the file, the kernel is not taken down).
// The parent kills it at a random moment. The map must load, at a revision no older than the last the child
// recorded as committed, and it must be whole.
int child_main(const std::string& root, const std::string& progress) {
  MapDir md(root, "map-kill");
  std::uint64_t next = 0;
  if (!md.open(&next)) return 3;
  TileGrid g(0.05f, 64);
  RevisionInfo info;
  std::uint32_t station = 0;
  for (;;) {
    fill_grid(&g, 1 + static_cast<std::uint32_t>(next) % 6);
    if (next % 2 == 1) add_station(&md, &info, station++);
    const std::uint64_t seq = next;
    if (!commit(&md, &info, g, next++, false)) return 4;
    FILE* f = std::fopen(progress.c_str(), "w");
    if (f != nullptr) {
      std::fprintf(f, "%llu %u\n", static_cast<unsigned long long>(seq), static_cast<unsigned>(info.stations.size()));
      std::fclose(f);
    }
  }
}

// The last revision the child recorded as committed (and its station count): false while there is no complete record.
bool progress_read(const std::string& path, unsigned long long* said, unsigned* stations) {
  FILE* f = std::fopen(path.c_str(), "r");
  if (f == nullptr) return false;
  const bool ok = std::fscanf(f, "%llu %u", said, stations) == 2;
  std::fclose(f);
  return ok;
}

void kill_test(int rounds) {
  const std::string root = temp_root();
  const std::string progress = root + "-progress";
  unsigned seed = 12345;
  long long last_said = -1;  // what the child had recorded when the last round ended
  int loaded_ok = 0;
  std::uint64_t min_seq = ~0ull, max_seq = 0;
  for (int r = 0; r < rounds; ++r) {
    const pid_t pid = ::fork();
    if (pid == 0) _exit(child_main(root, progress));
    seed = seed * 1103515245u + 12345u;
    // The kill comes at a random moment after the child has done something new, not after a fixed time: how long the
    // child's start and its first fsync'd commit take depends on the host (over a second on a busy one, rover-bot#77),
    // and a kill that comes before any commit tests nothing. Every fifth round is killed at once instead, in the middle
    // of the child's start or its first commit; the wait is bounded by 30 s (a child that never commits fails below).
    const bool at_once = r % 5 == 4;
    if (!at_once) {
      const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(30);
      unsigned long long now_said = 0;
      unsigned now_stations = 0;
      while (std::chrono::steady_clock::now() < give_up && !(progress_read(progress, &now_said, &now_stations) && static_cast<long long>(now_said) > last_said)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
    }
    std::this_thread::sleep_for(std::chrono::microseconds((seed >> 8) % 60000));
    ::kill(pid, SIGKILL);
    int status = 0;
    ::waitpid(pid, &status, 0);
    check(WIFSIGNALED(status), "the writer was killed, not finished", status, 0);
    // what the child said it had committed
    unsigned long long said = 0;
    unsigned said_stations = 0;
    if (!progress_read(progress, &said, &said_stations)) said = 0;
    else last_said = static_cast<long long>(said);
    LoadedMap lm;
    std::string why;
    if (!load_map(root, "map-kill", 64, &lm, &why)) {
      check(said == 0, "a map that committed something loads after a kill", static_cast<double>(said), 0);
      continue;
    }
    ++loaded_ok;
    check(lm.info.seq >= said, "the loaded revision is at least the last one the writer recorded", static_cast<double>(lm.info.seq), static_cast<double>(said));
    // whole: tiles, stations and keyframes all of this revision (load_map checked each; here the numbers agree)
    check(lm.grid->revision() == lm.info.map_revision && lm.grid->tiles() == lm.info.tile_count, "tiles agree with the manifest");
    check(lm.stations.size() == lm.info.stations.size() && lm.info.keyframes.size() == 2 * lm.info.stations.size(), "stations and keyframes agree");
    check(lm.info.stations.size() == (lm.info.seq) / 2 || lm.info.stations.size() == (lm.info.seq + 1) / 2 || lm.info.stations.size() <= lm.info.seq,
          "the graph is the writer's at that revision");
    // the tiles are the writer's save number `seq`: content says which
    bool mine = true;
    lm.grid->for_each_tile([&](int tx, int ty, const std::int8_t* cells) {
      const std::uint32_t n = 1 + static_cast<std::uint32_t>(lm.info.seq) % 6;
      for (std::uint32_t t = 0; t < n; ++t) {
        if (tx == static_cast<int>(t) - 1 && ty == static_cast<int>(t % 2)) {
          for (std::size_t i = 0; i < TileGrid::kTileCells; ++i)
            if (cells[i] != static_cast<std::int8_t>((i + static_cast<std::size_t>(t) * 13 + n) % 100)) mine = false;
        }
      }
    });
    // (the grid in the writer is cumulative across saves, so only tiles written by the latest fill are checked above)
    check(mine || lm.info.seq <= 1, "the tiles are the ones of one save, none of another");
    min_seq = std::min<std::uint64_t>(min_seq, lm.info.seq);
    max_seq = std::max<std::uint64_t>(max_seq, lm.info.seq);
    // a later child continues from here (the map is kept between rounds)
  }
  std::printf("  kill test: %d rounds, %d loaded, revisions reached %llu..%llu\n", rounds, loaded_ok, static_cast<unsigned long long>(min_seq == ~0ull ? 0 : min_seq),
              static_cast<unsigned long long>(max_seq));
  check(loaded_ok >= rounds / 2, "most rounds had committed something", loaded_ok, rounds);
  ::unlink(progress.c_str());
  remove_map(root, "map-kill");
}

// The breakaway floors and the surface and stuck layers in a revision: they come back; a manifest without them loads as before; a layer file that
// is damaged leaves that layer empty and the revision usable; a new map's floors come from the newest saved map that has any.
void floors_and_layers() {
  const std::string root = temp_root();
  {
    MapDir md(root, "map-old");  // saved before the floors existed
    std::uint64_t next = 0;
    md.open(&next);
    TileGrid g(0.05f, 64);
    RevisionInfo info;
    fill_grid(&g, 2);
    check(commit(&md, &info, g, next, true), md.error().c_str());
    LoadedMap lm;
    std::string why;
    check(load_map(root, "map-old", 64, &lm, &why) && !lm.info.has_floors && !lm.surface && !lm.stuck && !lm.info.has_off_limits,
          "a map with no floors, no layers and no off-limits list loads as before");
    float f[4];
    check(!last_saved_floors(root, f), "and no saved map has floors yet");
  }
  MapDir md(root, "map-new");
  std::uint64_t next = 0;
  md.open(&next);
  TileGrid g(0.05f, 64), surf(0.05f, 64), stuck(0.05f, 64);
  fill_grid(&g, 2);
  for (int i = 0; i < 30; ++i) {
    surf.add(i - 5, 3, 40 + i);
    stuck.add(2 * i, 9, 20);
  }
  std::vector<MapStore::TileRef> sr, kr;
  surf.for_each_tile([&](int tx, int ty, const std::int8_t* c) { sr.push_back(MapStore::TileRef{tx, ty, surf.tile_revision(tx, ty), c}); });
  stuck.for_each_tile([&](int tx, int ty, const std::int8_t* c) { kr.push_back(MapStore::TileRef{tx, ty, stuck.tile_revision(tx, ty), c}); });
  RevisionInfo info;
  info.seq = next;
  info.map_revision = g.revision();
  info.saved_wall_ns = 9000000000LL;
  info.clean = true;
  info.cell_m = 0.05f;
  info.has_floors = true;
  info.floors[0] = 0.5f;
  info.floors[1] = 0.45f;
  info.floors[2] = 0.55f;
  info.floors[3] = 0.4f;
  OffLimits off;
  off.add(1.25, -0.5, 2, 0.75);
  off.add(-3, -3, -2.98, -1);
  off.remove(1);
  off.add(0.1, 0.1, 0.2, 0.2);
  info.has_off_limits = true;
  info.off_limits_text = off.to_text();
  std::vector<MapStore::TileRef> refs;
  g.for_each_tile([&](int tx, int ty, const std::int8_t* c) { refs.push_back(MapStore::TileRef{tx, ty, g.tile_revision(tx, ty), c}); });
  check(md.commit(&info, refs.data(), refs.size(), &sr, &kr, surf.revision(), stuck.revision()), md.error().c_str());
  LoadedMap lm;
  std::string why;
  check(load_map(root, "map-new", 64, &lm, &why), why.c_str());
  check(lm.info.has_floors && lm.info.floors[0] == 0.5f && lm.info.floors[1] == 0.45f && lm.info.floors[2] == 0.55f && lm.info.floors[3] == 0.4f, "the floors come back");
  check(lm.info.surface_tiles == sr.size() && lm.info.stuck_tiles == kr.size() && lm.surface && lm.stuck, "the layers load, with their tile counts");
  {  // the off-limits list comes back as it was (ids and all), and an empty one is a list too
    OffLimits back;
    check(lm.info.has_off_limits && lm.info.off_limits_text == off.to_text() && back.from_text(lm.info.off_limits_text) && back.size() == 2 &&
              back.at(0).id == 2 && back.at(1).id == 3,
          "the off-limits list comes back");
    RevisionInfo e = info;
    e.off_limits_text = OffLimits().to_text();
    const std::string et = MapDir::manifest_text(e);
    std::vector<unsigned char> eb(et.begin(), et.end());
    RevisionInfo ep;
    check(parse_manifest(eb, &ep, &why) && ep.has_off_limits && ep.off_limits_text == "offlimits 1\n", "an empty off-limits list is kept as one");
    {  // the home-marker line: it comes back, and a manifest without it means a map with no home
      RevisionInfo h = info;
      h.has_home = true;
      h.home_marker = true;
      const std::string ht = MapDir::manifest_text(h);
      std::vector<unsigned char> hb(ht.begin(), ht.end());
      RevisionInfo hp;
      check(parse_manifest(hb, &hp, &why) && hp.has_home && hp.home_marker, "a map whose origin is the home marker says so");
      h.home_marker = false;
      const std::string nt = MapDir::manifest_text(h);
      std::vector<unsigned char> nb(nt.begin(), nt.end());
      check(parse_manifest(nb, &hp, &why) && hp.has_home && !hp.home_marker, "a map that is not at home says so");
      RevisionInfo old = info;
      old.has_home = false;
      const std::string ot2 = MapDir::manifest_text(old);
      std::vector<unsigned char> ob2(ot2.begin(), ot2.end());
      RevisionInfo op;
      check(parse_manifest(ob2, &op, &why) && !op.home_marker, "a manifest without the line is a map with no home");
      old.have_last_pose = true;
      old.have_last_sd = false;
      const std::string st = MapDir::manifest_text(old);
      const std::vector<unsigned char> sb(st.begin(), st.end());
      check(parse_manifest(sb, &op, &why) && op.have_last_pose && !op.have_last_sd && op.last_sd_m == 0 && op.last_sd_rad == 0, "a manifest without the last pose's sd says none");
      old.have_last_sd = true;
      old.last_sd_m = -1;
      const std::string wt = MapDir::manifest_text(old);
      const std::vector<unsigned char> wb(wt.begin(), wt.end());
      check(parse_manifest(wb, &op, &why) && op.have_last_pose && !op.have_last_sd, "... and one that makes no sense is not taken");
    }
    const std::string orphan = "rovermap 1\nmap_id m\nseq 1\noffrect 1 0.0000 0.0000 1.0000 1.0000\nend\n";
    char crc[32];
    std::snprintf(crc, sizeof crc, "crc32 %08x\n", static_cast<unsigned>(crc32(orphan.data(), orphan.size())));
    const std::string ot = orphan + crc;
    std::vector<unsigned char> ob(ot.begin(), ot.end());
    check(!parse_manifest(ob, &ep, &why), "an offrect line without its offlimits line is refused");
  }
  bool same = lm.surface && lm.stuck;
  for (int i = 0; same && i < 30; ++i) same = lm.surface->get(i - 5, 3) == 40 + i && lm.stuck->get(2 * i, 9) == 20;
  check(same, "and every layer cell is what was saved");
  float f[4];
  std::string from;
  check(last_saved_floors(root, f, &from) && from == "map-new" && f[0] == 0.5f && f[3] == 0.4f, "a new map's floors are the newest saved map's");
  // a damaged layer file: the revision still loads, that layer is empty, the note says so
  const std::string stuck_path = root + "/map-new/" + map_dir_detail::rev_name(info.seq) + "/stuck.rvmap";
  if (std::FILE* fp = std::fopen(stuck_path.c_str(), "r+b")) {
    std::fseek(fp, 30, SEEK_SET);
    std::fputc(0x5a, fp);
    std::fputc(0xa5, fp);
    std::fclose(fp);
  }
  LoadedMap lm2;
  check(load_map(root, "map-new", 64, &lm2, &why) && lm2.info.seq == info.seq && lm2.surface && !lm2.stuck && lm2.note.find("stuck") != std::string::npos,
        "a damaged layer file leaves that layer empty and the revision usable", 0, 0);
  // a manifest line with floors out of range reads as none
  RevisionInfo bad = info;
  bad.floors[0] = 7.0f;
  bad.floors[1] = -1.0f;
  const std::string text = MapDir::manifest_text(bad);
  std::vector<unsigned char> bytes(text.begin(), text.end());
  RevisionInfo parsed;
  check(parse_manifest(bytes, &parsed, &why) && parsed.floors[0] == 0.0f && parsed.floors[1] == 0.0f && parsed.floors[2] == 0.55f, "floors out of 0..1 read as none");
  remove_map(root, "map-old");
  remove_map(root, "map-new");
}

// The names a LOAD_MAP can use (named_maps): newest saved first, a map never named left out, of two with one name only the newer.
void names_for_loading() {
  const std::string root = temp_root();
  const auto make = [&](const char* id, std::int64_t wall, const char* name) {
    MapDir md(root, id);
    std::uint64_t next = 0;
    md.open(&next);
    TileGrid g(0.05f, 64);
    fill_grid(&g, 1);
    RevisionInfo info;
    info.seq = next;
    info.map_revision = g.revision();
    info.saved_wall_ns = wall;
    info.cell_m = 0.05f;
    std::vector<MapStore::TileRef> refs;
    g.for_each_tile([&](int tx, int ty, const std::int8_t* c) { refs.push_back(MapStore::TileRef{tx, ty, g.tile_revision(tx, ty), c}); });
    check(md.commit(&info, refs.data(), refs.size()), md.error().c_str());
    if (name != nullptr) {
      std::string err;
      check(map_dir_detail::atomic_write(md.path() + "/name", name, std::strlen(name), &err), err.c_str());
    }
  };
  make("map-a", 1000, "kitchen");
  make("map-b", 3000, "hall way");
  make("map-c", 2000, nullptr);
  make("map-d", 4000, "kitchen");
  const auto got = named_maps(root);
  check(got.size() == 2 && got[0].first == "kitchen" && got[0].second == "map-d" && got[1].first == "hall way" && got[1].second == "map-b",
        "named maps: newest first, unnamed left out, a name once (the newer map)", static_cast<double>(got.size()), 2);
  check(named_maps(root, 1).size() == 1, "named maps: at most as many as asked");
  check(saved_map_name(root, "map-c").empty() && saved_map_name(root, "map-b") == "hall way", "a map's name, or none");
  check(named_maps(root + "/nowhere").empty(), "no maps' directory: none");
  for (const char* id : {"map-a", "map-b", "map-c", "map-d"}) {
    std::remove((root + "/" + id + "/name").c_str());
    remove_map(root, id);
  }
}

}  // namespace

// The load marker's second line (parse_start_load, rover-bot#46 and #164): none, the operator's at-home word, a join's carried pose read back as written,
// and a carried line that is not usable is a plain load (an older roverslam takes any line it does not know as one). A carried pose holds only in the
// boot it was written in and for kCarriedMaxAgeS after (carried_fresh).
void start_load_marker() {
  StartLoad s = parse_start_load("map-1\n");
  check(s.id == "map-1" && !s.at_home && !s.carried && !s.carried_bad, "start-load: an id alone is a plain load");
  s = parse_start_load("map-1\r\nat-home tom@mac console\n");
  check(s.id == "map-1" && s.at_home && !s.carried && s.by == "tom@mac console", "start-load: at-home and who");
  const std::string boot = "0b6c2a4e-1f0d-4c55-9a3e-6f1b2c3d4e5f";
  const std::int64_t t0 = 5000000000000LL;
  const std::string t = start_load_carried_text("join-a--b", 1.23456, -0.5, 3.0, 0.0625, 0.0175, boot, t0, "tom@mac console, the join of 'lab' and 'hall'\nx");
  s = parse_start_load(t);
  check(s.id == "join-a--b" && s.carried && !s.at_home && !s.carried_bad, ("start-load: a carried pose is read back: " + t).c_str());
  check(std::fabs(s.x - 1.23456) < 1e-4 && s.y == -0.5 && std::fabs(s.heading - 3.0) < 1e-6 && s.sd_m == 0.0625 && std::fabs(s.sd_rad - 0.0175) < 1e-6,
        "start-load: its numbers", s.x, 1.23456);
  check(s.boot_id == boot && s.boot_ns == t0, "start-load: its boot and boot clock");
  check(s.by == "tom@mac console, the join of 'lab' and 'hall' x", ("start-load: who, on one line: " + s.by).c_str());
  std::string why;
  check(carried_fresh(s, boot, t0 + 8000000000LL, &why), ("start-load: fresh 8 s later in the same boot: " + why).c_str());
  check(!carried_fresh(s, "another-boot", t0 + 8000000000LL, &why) && why.find("another boot") != std::string::npos, ("start-load: another boot: " + why).c_str());
  check(!carried_fresh(s, "", t0 + 8000000000LL, &why), "start-load: no boot id to compare: not fresh");
  check(!carried_fresh(s, boot, t0 + 121000000000LL, &why) && why.find("old") != std::string::npos, ("start-load: too old: " + why).c_str());
  check(!carried_fresh(s, boot, t0 - 1000000000LL, &why), "start-load: written after the start (a clock that went back): not fresh");
  s = parse_start_load(start_load_carried_text("m", 1, 2, 0.5, 0.05, 0.02, "", 7, ""));
  check(s.carried && s.boot_id == "-" && s.by == "(unnamed requester)" && !carried_fresh(s, "-x", 7, &why), "start-load: no boot id is written as '-', no who");
  s = parse_start_load("map-1\ncarried 1 2 0.5 0.05 0.02 b 9\n");
  check(s.carried && s.by == "(unnamed requester)" && s.boot_id == "b" && s.boot_ns == 9, "start-load: carried without a who");
  for (const char* bad : {"map-1\ncarried 1 2 0.5 0.05\n", "map-1\ncarried 1 2 0.5 0.05 0.02 x\n", "map-1\ncarried 1 2 0.5 0.05 0.02 b -3 x\n",
                          "map-1\ncarried nan 2 0.5 0.05 0.02 b 9 x\n", "map-1\ncarried 1 2 0.5 0 0.02 b 9 x\n", "map-1\ncarried 2000 2 0.5 0.05 0.02 b 9 x\n",
                          "map-1\ncarried 1 2 0.5 0.05 -1 b 9 x\n", "map-1\ncarried 1 2 9 0.05 0.02 b 9 x\n"}) {
    s = parse_start_load(bad);
    check(s.id == "map-1" && !s.carried && s.carried_bad && !s.at_home, (std::string("start-load: not usable, a plain load: ") + bad).c_str());
  }
}

int main() {
  start_load_marker();
  names_for_loading();
  floors_and_layers();
  round_trip_and_fallbacks();
  leftovers_and_pruning();
  kill_test(40);
  if (failures != 0) {
    std::fprintf(stderr, "test_map_dir: %d failed\n", failures);
    return 1;
  }
  std::puts("test_map_dir: ok");
  return 0;
}
