// Host test of the station graph's and the keyframes' messages (station_encode.hpp, station_publisher.hpp).
//
//   test_station_publish          the publisher's behaviour: what it puts, when, in how many parts, the chain's edges
//   test_station_publish --emit   the cases' inputs and the bytes the encoders made, for sim/tests/test_station_wire.py,
//                                 which builds each case again as a MapStations / Keyframe with robo-control's generated
//                                 Python classes and holds the bytes to what the library serialises
//
// Emit format, one line a case: "S" then the stamp, the stations (and for each the edge that ends in it, as
// the encoder computed it), the part and parts, then "bytes" and the hex of the message; "K" for a keyframe.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "spsc_ring.hpp"
#include "station_publisher.hpp"

namespace {

using namespace rover::slam;

int failures = 0;

void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

StationMsg make_station(std::uint32_t id, float x, float y, float yaw, unsigned nkf = 2) {
  StationMsg s;
  s.id = id;
  s.x = x;
  s.y = y;
  s.yaw = yaw;
  s.stamp_ns = 1796000000000000000ull + id * 1000ull;
  s.n_keyframes = nkf;
  for (unsigned k = 0; k < nkf; ++k) s.keyframe_ids[k] = id * 10 + k;
  s.var_x = 0.01f * static_cast<float>(id + 1);
  s.var_y = 0.02f * static_cast<float>(id + 1);
  return s;
}

std::string hex(const unsigned char* d, std::size_t n) {
  std::string s;
  char b[3];
  for (std::size_t i = 0; i < n; ++i) {
    std::snprintf(b, sizeof b, "%02x", d[i]);
    s += b;
  }
  return s;
}

void emit() {
  std::vector<unsigned char> buf(kMaxStationsBytes);
  unsigned seed = 7;
  const auto rnd = [&]() {
    seed = seed * 1103515245u + 12345u;
    return static_cast<float>((seed >> 8) & 0xffff) / 65536.0f;
  };
  for (int c = 0; c < 40; ++c) {
    const std::size_t n = c == 0 ? 0 : c == 1 ? 1 : c < 6 ? static_cast<std::size_t>(c) : static_cast<std::size_t>(2 + c * 3);
    std::vector<StationMsg> st;
    for (std::size_t i = 0; i < n; ++i) {
      StationMsg s = make_station(static_cast<std::uint32_t>(i * (c % 3 + 1)), (rnd() - 0.5f) * 10, (rnd() - 0.5f) * 10, (rnd() - 0.5f) * 6, c % 4 == 0 ? 0 : (i % 7 == 0 ? 8 : 1 + i % 5));
      if (c == 2) s.id = 0, s.x = 0, s.y = 0, s.yaw = 0, s.stamp_ns = 0, s.n_keyframes = 0;  // all defaults
      st.push_back(s);
    }
    StationsStamp stamp;
    stamp.source_time_ns = 1796000000000000000ull + static_cast<std::uint64_t>(c);
    stamp.synced = c % 2 == 0;
    stamp.seq = static_cast<std::uint64_t>(c) + 1;
    stamp.map_id = c == 3 ? "" : "map-20261206-134501";
    stamp.revision = static_cast<std::uint64_t>(c) * 977;
    const std::size_t parts = st.empty() ? 1 : (st.size() + 3) / 4;  // parts of 4 for the test
    for (std::size_t p = 0; p < parts; ++p) {
      const std::size_t first = p * 4, cnt = st.empty() ? 0 : std::min<std::size_t>(4, st.size() - first);
      stamp.part = static_cast<std::uint32_t>(p + 1);
      stamp.parts = static_cast<std::uint32_t>(parts);
      const std::size_t len = encode_map_stations(stamp, st.data(), first, cnt, buf.data(), buf.size());
      std::printf("S %llu %d %llu %s %llu %u %u %zu", static_cast<unsigned long long>(stamp.source_time_ns), stamp.synced ? 1 : 0,
                  static_cast<unsigned long long>(stamp.seq), *stamp.map_id ? stamp.map_id : "-", static_cast<unsigned long long>(stamp.revision), stamp.part,
                  stamp.parts, cnt);
      for (std::size_t i = first; i < first + cnt; ++i) {
        const StationMsg& s = st[i];
        std::printf(" %u %a %a %a %llu %u", s.id, static_cast<double>(s.x), static_cast<double>(s.y), static_cast<double>(s.yaw),
                    static_cast<unsigned long long>(s.stamp_ns), s.n_keyframes);
        for (unsigned k = 0; k < s.n_keyframes; ++k) std::printf(" %u", s.keyframe_ids[k]);
        if (i == 0) {
          std::printf(" 0");
        } else {
          const EdgeValue e = odometry_edge(st[i - 1], s);
          std::printf(" 1 %u %u %a %a %a %a", st[i - 1].id, s.id, static_cast<double>(e.x), static_cast<double>(e.y), static_cast<double>(e.yaw), static_cast<double>(e.sigma));
        }
      }
      std::printf(" bytes %s\n", hex(buf.data(), len).c_str());
    }
  }
  for (int c = 0; c < 30; ++c) {
    KeyframeMsg k;
    k.source_time_ns = 1796000000000000000ull + static_cast<std::uint64_t>(c);
    k.synced = c % 2 == 1;
    k.seq = static_cast<std::uint64_t>(c) + 1;
    k.map_id = c == 1 ? "" : "map-20261206-134501";
    k.id = static_cast<std::uint32_t>(c * 37);
    k.station_id = static_cast<std::uint32_t>(c / 5);
    k.x = (rnd() - 0.5f) * 8;
    k.y = (rnd() - 0.5f) * 8;
    k.yaw = (rnd() - 0.5f) * 6;
    k.pan_rad = c == 2 ? 0.0f : (rnd() - 0.5f) * 2.4f;
    k.capture_ns = 1796000000000000000ull + static_cast<std::uint64_t>(c) * 99991ull;
    k.camera.mount_x_m = c % 3 == 0 ? 0.13f : 0.0f;
    k.camera.mount_height_m = 0.165f;
    k.camera.mount_pitch_rad = c % 4 == 0 ? 0.0f : 0.05f * static_cast<float>(c % 4);
    if (c == 5) k.camera = CameraMsg();
    std::string url = "http://rover.local:8081/keyframes/" + std::to_string(k.id) + ".jpg";
    k.url = url.c_str();
    k.map_revision = static_cast<std::uint64_t>(c) * 31;
    unsigned char out[kMaxKeyframeBytes];
    const std::size_t len = encode_keyframe(k, out, sizeof out);
    std::printf("K %llu %d %llu %s %u %u %a %a %a %a %llu %s %u %u %a %a %a %a %a %a %a %llu bytes %s\n", static_cast<unsigned long long>(k.source_time_ns),
                k.synced ? 1 : 0, static_cast<unsigned long long>(k.seq), *k.map_id ? k.map_id : "-", k.id, k.station_id, static_cast<double>(k.x),
                static_cast<double>(k.y), static_cast<double>(k.yaw), static_cast<double>(k.pan_rad), static_cast<unsigned long long>(k.capture_ns), k.camera.name,
                k.camera.width, k.camera.height, static_cast<double>(k.camera.fx), static_cast<double>(k.camera.fy), static_cast<double>(k.camera.cx),
                static_cast<double>(k.camera.cy), static_cast<double>(k.camera.mount_x_m), static_cast<double>(k.camera.mount_height_m),
                static_cast<double>(k.camera.mount_pitch_rad), static_cast<unsigned long long>(k.map_revision), hex(out, len).c_str());
    std::printf("U %s\n", url.c_str());
  }
}

struct Puts {
  std::vector<std::vector<unsigned char>> stations, keyframes;
};

void behaviour() {
  SpscRing<KeepMsg> ring(512);
  CameraMsg cam;
  cam.mount_x_m = 0.13f;
  StationPublisher pub("map-test", "http://rover.local:8081", cam);
  Puts puts;
  const auto put_st = [&](const unsigned char* d, std::size_t n) {
    puts.stations.emplace_back(d, d + n);
    return true;
  };
  const auto put_kf = [&](const unsigned char* d, std::size_t n) {
    puts.keyframes.emplace_back(d, d + n);
    return true;
  };
  const std::int64_t s = 1000000000LL;
  pub.poll(ring, put_st, put_kf, true, 0, 5 * s);
  check(puts.stations.empty() && puts.keyframes.empty(), "nothing queued, nothing sent");

  // two keyframes then their station
  for (int k = 0; k < 2; ++k) {
    KeepMsg* m = ring.claim();
    m->kind = KeepMsg::kKeyframe;
    m->map_revision = 9;
    m->kf_id = static_cast<std::uint32_t>(k);
    m->kf_station = 0;
    m->capture_wall_ns = 1796000000000000000ull;
    ring.publish();
  }
  KeepMsg* m = ring.claim();
  m->kind = KeepMsg::kStation;
  m->map_revision = 9;
  m->station = make_station(0, 1, 2, 0.5f, 2);
  ring.publish();
  pub.poll(ring, put_st, put_kf, true, 1 * s, 6 * s);
  check(puts.keyframes.size() == 2 && puts.stations.size() == 1, "two keyframes and a graph", static_cast<double>(puts.keyframes.size()), 2);
  check(std::string(puts.keyframes[0].begin(), puts.keyframes[0].end()).find("http://rover.local:8081/keyframes/0.jpg") != std::string::npos, "the URL is in the keyframe");
  // not again until 30 s, then every 30 s
  pub.poll(ring, put_st, put_kf, true, 20 * s, 25 * s);
  check(puts.stations.size() == 1, "no resend within 30 s");
  pub.poll(ring, put_st, put_kf, true, 32 * s, 37 * s);
  check(puts.stations.size() == 2, "the graph again after 30 s", static_cast<double>(puts.stations.size()), 2);
  pub.poll(ring, put_st, put_kf, true, 64 * s, 69 * s);
  check(puts.stations.size() == 3, "and again", static_cast<double>(puts.stations.size()), 3);

  // 400 stations: parts, each under 32 KiB, every station once, parts n of n
  StationPublisher big("map-big", "http://h:1", cam);
  std::vector<StationMsg> v;
  for (std::uint32_t i = 0; i < 400; ++i) v.push_back(make_station(i, 0.5f * static_cast<float>(i), 0, 0.1f, 8));
  big.load(v, 77);
  Puts bp;
  SpscRing<KeepMsg> r2(8);
  big.poll(r2, [&](const unsigned char* d, std::size_t n) { bp.stations.emplace_back(d, d + n); return true; }, [&](const unsigned char*, std::size_t) { return true; }, true, 0, s);
  check(bp.stations.size() == 3, "400 stations go in 3 parts", static_cast<double>(bp.stations.size()), 3);
  bool small = true;
  for (const auto& b : bp.stations) small = small && b.size() < kMaxStationsBytes;
  check(small, "each part is under 32 KiB");
  check(big.stats().largest < 20000, "a part of 150 stations is under 20 KB", static_cast<double>(big.stats().largest), 20000);

  // the chain edge: a at (0,0,pi/2), b at (1,0,0): b in a's frame is (0,-1), yaw -pi/2
  const StationMsg a = make_station(0, 0, 0, 1.5707964f), b2 = make_station(1, 1, 0, 0);
  const EdgeValue e = odometry_edge(a, b2);
  check(std::fabs(e.x - 0.0f) < 1e-5 && std::fabs(e.y + 1.0f) < 1e-5 && std::fabs(e.yaw + 1.5707964f) < 1e-5, "the edge is b in a's frame", e.y, -1);
  check(e.sigma >= 0.01f, "sigma has a floor of 1 cm", e.sigma, 0.01);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 1 && std::strcmp(argv[1], "--emit") == 0) {
    emit();
    return 0;
  }
  behaviour();
  if (failures != 0) {
    std::fprintf(stderr, "test_station_publish: %d failed\n", failures);
    return 1;
  }
  std::puts("test_station_publish: ok");
  return 0;
}
