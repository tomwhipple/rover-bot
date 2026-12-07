// The live map is the replay's map: roverslam's mapper stage (map_service.hpp: events from rs-core, a thread of its
// own, batches to the bus thread) fed from a recording the way rs-core feeds it, against `slam-replay --map`
// (MapFeed straight into a Mapper) on the same recording.
//
// pi/slam/testdata/twin/map_a and map_b are cuts of the twin's mapping tours (see test_mapper_twin.cpp). For
// each, this runs the library over the clip twice:
//   reference  MapFeed -> Mapper, on this thread, as slam-replay --map does;
//   live       MapEventTap -> the event ring -> MapWorker on a thread (rs-map) -> the tile ring -> MapPublisher
//              on another thread (rs-bus) -> messages, rebuilt by a consumer.
// Held to: the two grids are identical (the same tiles, every cell, every tile's revision, the map's revision, the
// mapper's counts); no event or tile was dropped on the way; the messages the bus thread put, taken in order by a
// consumer that follows the schema's revision rules, give the same grid cell for cell, with no gap, and none is
// over 32 KiB; a consumer that asks at the end gets the whole map too. The worker publishes every 20 ms here, so
// the clip makes many batches.
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "map_feed.hpp"
#include "map_publisher.hpp"
#include "map_service.hpp"
#include "replay.hpp"
#include "test_map_decode.hpp"
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
#include "tj_decoder.hpp"
#endif
#if defined(ROVERSLAM_HAVE_LIBJPEG)
#include "jpeg_decoder.hpp"
#endif

#ifndef ROVERSLAM_TESTDATA_DIR
#error "ROVERSLAM_TESTDATA_DIR"
#endif

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.6g, want %.6g)\n", what, got, want);
    ++failures;
  }
}

const std::string& data_dir() {
  static const std::string d = [] {
    const char* env = std::getenv("ROVERSLAM_TESTDATA");
    return std::string(env != nullptr ? env : ROVERSLAM_TESTDATA_DIR);
  }();
  return d;
}

// What rs-core's ResultRing does for the map: each result goes to the event tap.
class TapSink : public ResultSink {
 public:
  explicit TapSink(MapEventTap* t) : tap_(t) {}
  void on_result(const FrameResult& r) override { tap_->on_result(r); }

 private:
  MapEventTap* tap_;
};

struct GridCopy {
  std::map<std::pair<int, int>, std::pair<std::uint64_t, std::vector<std::int8_t>>> tiles;
  std::uint64_t revision = 0;
};

GridCopy copy_of(const Mapper& m) {
  GridCopy g;
  g.revision = m.grid().revision();
  m.grid().for_each_changed_since(0, [&](int tx, int ty, const std::int8_t* cells) {
    g.tiles[{tx, ty}] = {m.grid().tile_revision(tx, ty), std::vector<std::int8_t>(cells, cells + rover::TileGrid::kTileCells)};
  });
  return g;
}

}  // namespace

int main() {
#if defined(ROVERSLAM_HAVE_TURBOJPEG)
  TjDecoder dec;
  if (!dec.ok()) {
    std::fputs("test_map_live: turbojpeg unusable\n", stderr);
    return 1;
  }
#else
  LibjpegDecoder dec;
#endif
  for (const char* clip : {"map_a", "map_b"}) {
    const std::string dir = data_dir() + "/twin/" + clip;
    ReplayOptions opt;
    opt.decoder = &dec;
    opt.threads = 2;
    opt.core.camera.height_m = 0.267;
    opt.core.camera.calibrated = true;
    const MapConfig cfg = map_config_from(opt.core);

    // reference
    Mapper ref(cfg);
    {
      MapFeed feed(&ref);
      ReplayOptions o = opt;
      o.state_tap = &feed;
      const ReplayResult r = replay_recording(dir, o, &feed);
      ref.finish();
      if (!r.ok) {
        std::fprintf(stderr, "FAIL: replay of %s: %s\n", dir.c_str(), r.error.c_str());
        ++failures;
        continue;
      }
    }
    const GridCopy want = copy_of(ref);

    // live: rs-map and rs-bus on threads of their own while the replay (rs-core's part) produces
    MapWorker worker(cfg, 1 << 16, 20000000);
    worker.set_clock(&boot_ns);
    MapPublisher pub("map-live", cfg.max_tiles, 3600000000000LL);
    MapConsumer cons;
    std::atomic<bool> core_done{false}, map_done{false};
    std::thread map_thread([&] {
      for (;;) {
        const bool done = core_done.load(std::memory_order_acquire);
        const bool any = worker.step(boot_ns(), true);
        if (done && !any) break;
        if (!any) sleep_for_ns(1000000);
      }
      worker.finish(boot_ns(), true);
      map_done.store(true, std::memory_order_release);
    });
    std::thread bus_thread([&] {
      const auto put = [&](const unsigned char* d, std::size_t n) {
        cons.on_message(d, n);
        return true;
      };
      for (;;) {
        const bool stopping = map_done.load(std::memory_order_acquire);
        pub.poll(worker.tiles(), put, true, boot_ns(), wall_ns());
        if (stopping) break;
        sleep_for_ns(1000000);
      }
    });
    MapEventTap tap(&worker.events());
    TapSink sink(&tap);
    ReplayOptions o2 = opt;
    o2.state_tap = &tap;
    const ReplayResult r2 = replay_recording(dir, o2, &sink);
    core_done.store(true, std::memory_order_release);
    map_thread.join();
    bus_thread.join();
    check(r2.ok, "the live replay ran");

    const GridCopy got = copy_of(worker.mapper());
    check(worker.events().dropped() == 0, "no event dropped on the way to the mapper", static_cast<double>(worker.events().dropped()), 0);
    check(worker.stats().tile_drops == 0 && pub.stats().tiles_refused == 0 && pub.stats().put_failures == 0 && pub.stats().encode_failures == 0,
          "no tile dropped, none refused, no message lost");
    check(got.revision == want.revision, "the map's revision is the replay's", static_cast<double>(got.revision), static_cast<double>(want.revision));
    check(got.tiles.size() == want.tiles.size(), "the same tiles", static_cast<double>(got.tiles.size()), static_cast<double>(want.tiles.size()));
    std::size_t bad_cells = 0, bad_revs = 0;
    for (const auto& kv : want.tiles) {
      const auto it = got.tiles.find(kv.first);
      if (it == got.tiles.end()) {
        ++bad_cells;
        continue;
      }
      if (it->second.first != kv.second.first) ++bad_revs;
      for (std::size_t i = 0; i < kv.second.second.size(); ++i)
        if (it->second.second[i] != kv.second.second[i]) ++bad_cells;
    }
    check(bad_cells == 0, "every cell is the replay's", static_cast<double>(bad_cells), 0);
    check(bad_revs == 0, "every tile's revision is the replay's", static_cast<double>(bad_revs), 0);
    const MapStats &a = ref.stats(), &b = worker.mapper().stats();
    check(a.used == b.used && a.readings == b.readings && a.hits == b.hits && a.cells_changed == b.cells_changed && a.runs_two_edges == b.runs_two_edges &&
              a.skip_uncertain == b.skip_uncertain,
          "the mapper's counts are the replay's", static_cast<double>(b.used), static_cast<double>(a.used));

    // what the bus thread said
    check(cons.problems.empty(), "every message decodes, is within 32 KiB, its parts agree");
    check(!cons.got.empty() && cons.got[0].full && cons.got[0].base_revision == 0, "the first message is the full map");
    check(!cons.needs_full, "the consumer saw no gap");
    // (a reading that changes no tile moves the map's revision without a message: the consumer is at the last message's)
    std::uint64_t newest_tile = 0;
    for (const auto& kv : want.tiles) newest_tile = std::max(newest_tile, kv.second.first);
    check(cons.revision == pub.revision() && cons.revision >= newest_tile && cons.revision <= want.revision,
          "the consumer is at the revision of the last message, which holds the newest tile", static_cast<double>(cons.revision),
          static_cast<double>(newest_tile));
    check(cons.map_id == "map-live", "the id");
    std::size_t miss = 0;
    for (const auto& kv : want.tiles) {
      const auto it = cons.tiles.find(kv.first);
      if (it == cons.tiles.end() || it->second != kv.second.second) ++miss;
    }
    check(miss == 0 && cons.tiles.size() == want.tiles.size(), "the consumer's tiles are the grid's, cell for cell", static_cast<double>(miss), 0);
    MapConsumer asker;
    const MapAnswer ans = pub.answer(nullptr, 0, [&](const unsigned char* d, std::size_t n) { asker.on_message(d, n); return true; }, true, boot_ns(), wall_ns());
    check(ans == MapAnswer::kAnswered && asker.revision == cons.revision && asker.tiles == cons.tiles && asker.problems.empty(), "a late asker gets the same map");
    std::uint64_t parts_over_one = 0;
    for (const DecodedMap& m : cons.got) parts_over_one += m.parts > 1 ? 1 : 0;
    std::printf("%-6s %llu States, %llu used, revision %llu, %zu tiles; %llu batches, %llu messages (%llu in parts), %llu bytes, largest %zu; "
                "update %.2f us mean, batch %.1f us mean\n",
                clip, static_cast<unsigned long long>(b.states), static_cast<unsigned long long>(b.used), static_cast<unsigned long long>(got.revision),
                got.tiles.size(), static_cast<unsigned long long>(worker.stats().batches), static_cast<unsigned long long>(pub.stats().messages),
                static_cast<unsigned long long>(parts_over_one), static_cast<unsigned long long>(pub.stats().bytes), pub.stats().largest_message,
                b.timed > 0 ? static_cast<double>(b.ns_sum) / static_cast<double>(b.timed) / 1e3 : 0.0,
                worker.stats().batches > 0 ? static_cast<double>(worker.stats().publish_ns_sum) / static_cast<double>(worker.stats().batches) / 1e3 : 0.0);
    check(worker.stats().batches >= 2, "the clip made several batches", static_cast<double>(worker.stats().batches), 2);
  }
  if (failures != 0) {
    std::fprintf(stderr, "test_map_live: %d failures\n", failures);
    return 1;
  }
  std::puts("test_map_live: ok");
  return 0;
}
