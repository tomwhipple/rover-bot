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
#include <utility>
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

// The fields of a Keyframe a check needs, read back from its bytes.
struct Got {
  std::uint32_t id = 0, station = 0;
  float x = 0, y = 0, yaw = 0, height = 0;
  std::uint64_t seq = 0, revision = 0;
  bool camera = false;
  std::string map_id, url;
};

float read_f32(const unsigned char* p) {
  float f = 0;
  std::memcpy(&f, p, sizeof f);
  return f;
}

// The varints and floats of one message, through `field(number, wire type, value, data, size)`.
template <class F>
bool walk(const unsigned char* p, const unsigned char* end, F&& field) {
  const auto varint = [&](std::uint64_t* v) {
    *v = 0;
    for (int shift = 0; p < end && shift < 64; shift += 7) {
      const unsigned char c = *p++;
      *v |= static_cast<std::uint64_t>(c & 0x7f) << shift;
      if ((c & 0x80) == 0) return true;
    }
    return false;
  };
  while (p < end) {
    std::uint64_t tag = 0, v = 0;
    if (!varint(&tag)) return false;
    const unsigned wire = static_cast<unsigned>(tag & 7);
    const unsigned char* d = p;
    if (wire == 0) {
      if (!varint(&v)) return false;
    } else if (wire == 5) {
      if (end - p < 4) return false;
      p += 4;
    } else if (wire == 1) {
      if (end - p < 8) return false;
      p += 8;
    } else if (wire == 2) {
      if (!varint(&v) || static_cast<std::uint64_t>(end - p) < v) return false;
      d = p;
      p += v;
    } else {
      return false;
    }
    field(static_cast<unsigned>(tag >> 3), wire, v, d);
  }
  return true;
}

Got read_keyframe(const std::vector<unsigned char>& b) {
  Got g;
  const bool ok = walk(b.data(), b.data() + b.size(), [&](unsigned f, unsigned, std::uint64_t v, const unsigned char* d) {
    if (f == station_wire::kKfHeader) walk(d, d + v, [&](unsigned hf, unsigned, std::uint64_t hv, const unsigned char*) { if (hf == map_wire::kHdrSeq) g.seq = hv; });
    if (f == station_wire::kKfMapId) g.map_id.assign(reinterpret_cast<const char*>(d), v);
    if (f == station_wire::kKfId) g.id = static_cast<std::uint32_t>(v);
    if (f == station_wire::kKfStation) g.station = static_cast<std::uint32_t>(v);
    if (f == station_wire::kKfRevision) g.revision = v;
    if (f == station_wire::kKfUrl) g.url.assign(reinterpret_cast<const char*>(d), v);
    if (f == station_wire::kKfPose)
      walk(d, d + v, [&](unsigned pf, unsigned, std::uint64_t, const unsigned char* pd) { (pf == 1 ? g.x : pf == 2 ? g.y : g.yaw) = read_f32(pd); });
    if (f == station_wire::kKfCamera) {
      g.camera = true;
      walk(d, d + v, [&](unsigned cf, unsigned, std::uint64_t, const unsigned char* cd) { if (cf == station_wire::kCmMountH) g.height = read_f32(cd); });
    }
  });
  check(ok, "an answered keyframe reads back");
  return g;
}

// A query on map/keyframe: every keyframe of the map, the loaded ones and this run's, each at the pose it has now; and nothing announced for it.
void answers() {
  SpscRing<KeepMsg> ring(64);
  CameraMsg cam, old_cam;
  cam.mount_height_m = 0.119f;
  old_cam.mount_height_m = 0.165f;
  StationPublisher pub("map-joined", "http://rover.local:8081", cam);
  Puts puts;
  const auto put_st = [&](const unsigned char* d, std::size_t n) { puts.stations.emplace_back(d, d + n); return true; };
  const auto put_kf = [&](const unsigned char* d, std::size_t n) { puts.keyframes.emplace_back(d, d + n); return true; };
  std::vector<StationMsg> st;
  std::vector<HeldKeyframe> held;
  for (std::uint32_t i = 0; i < 4; ++i) {
    st.push_back(make_station(i, static_cast<float>(i), 1, 0.25f, 5));
    for (std::uint32_t k = 0; k < 5; ++k) {
      HeldKeyframe h;
      h.id = i * 5 + k;
      h.station_id = i;
      h.x = 50;  // (the pose at the time: the station has been corrected since)
      h.camera = i == 0 ? 1 : i == 1 ? kNoCamera : 0;
      held.push_back(h);
    }
  }
  HeldKeyframe view;  // a single view: no station of the table
  view.id = 20;
  view.station_id = 0xFFFFFFFFu;
  view.x = 7;
  view.y = 8;
  held.push_back(view);
  pub.load(st, 40, held, {old_cam});
  const std::int64_t s = 1000000000LL;
  pub.poll(ring, put_st, put_kf, true, 1 * s, 5 * s);
  check(puts.stations.size() == 1 && puts.keyframes.empty(), "a loaded map: its graph is sent, no keyframe is announced", static_cast<double>(puts.keyframes.size()), 0);

  const auto request = [](const char* map_id, const char* saved) {
    std::vector<unsigned char> b;
    for (const auto& fv : {std::make_pair(2, map_id), std::make_pair(4, saved)}) {
      if (*fv.second == '\0') continue;
      b.push_back(static_cast<unsigned char>(fv.first << 3 | 2));
      b.push_back(static_cast<unsigned char>(std::strlen(fv.second)));
      b.insert(b.end(), fv.second, fv.second + std::strlen(fv.second));
    }
    return b;
  };
  const auto asks = [&](const std::vector<unsigned char>& b) { return pub.asks_for_this_map(b.data(), b.size()); };
  check(asks(request("", "")) && asks(request("map-joined", "")), "asked for the map it is on, by name or not: answered");
  check(!asks(request("map-other", "")) && !asks(request("map-join", "")) && !asks(request("map-joined-2", "")) && !asks(request(std::string(120, 'm').c_str(), "")),
        "asked for another map: not answered (its ids are other pictures)");
  check(!asks(request("", "lab")), "asked for a saved map by name: not answered");
  check(!asks({0xff, 0xff, 0xff}), "not a MapRequest: not answered");

  // the answer, 8 a pass; a correction and a new station come between two passes
  std::vector<std::vector<unsigned char>> out;
  const auto reply = [&](const unsigned char* d, std::size_t n) { out.emplace_back(d, d + n); return true; };
  std::size_t next = 0;
  check(!pub.answer_keyframes(&next, kAnswerKeyframesPerPass, reply, true, 6 * s) && out.size() == kAnswerKeyframesPerPass, "a pass sends 8 and says there is more",
        static_cast<double>(out.size()), static_cast<double>(kAnswerKeyframesPerPass));
  KeepMsg* m = ring.claim();
  m->kind = KeepMsg::kPose;
  m->kf_station = 3;
  m->x = 9;
  m->y = 10;
  m->yaw = 0.5f;
  ring.publish();
  m = ring.claim();
  m->kind = KeepMsg::kCommit;
  m->map_revision = 41;
  ring.publish();
  m = ring.claim();
  *m = KeepMsg();
  m->kind = KeepMsg::kKeyframe;
  m->map_revision = 42;
  m->kf_id = 21;
  m->kf_station = 4;
  ring.publish();
  pub.poll(ring, put_st, put_kf, true, 2 * s, 7 * s);
  while (!pub.answer_keyframes(&next, kAnswerKeyframesPerPass, reply, true, 7 * s)) {
  }
  check(out.size() == 22 && pub.stats().answers == 1 && pub.stats().answered_keyframes == 22, "every keyframe once, the new one too", static_cast<double>(out.size()), 22);
  for (std::size_t i = 0; i < out.size(); ++i) {
    const Got g = read_keyframe(out[i]);
    check(g.id == i && g.map_id == "map-joined" && g.url == "http://rover.local:8081/keyframes/" + std::to_string(i) + ".jpg", "the answer's ids and URLs", g.id, static_cast<double>(i));
    if (g.station < 3) check(g.x == static_cast<float>(g.station) && g.y == 1 && g.yaw == 0.25f, "a station's keyframe is where its station is", g.x, g.station);
    if (g.station == 3) check(g.x == 9 && g.y == 10 && g.yaw == 0.5f, "after a correction, where the station is now", g.x, 9);
    if (i == 20) check(g.x == 7 && g.y == 8, "a single view: its own pose", g.x, 7);
    if (g.station == 0) check(g.camera && g.height == 0.165f, "another head's keyframe says that head's camera", g.height, 0.165);
    if (g.station == 1) check(!g.camera, "a camera not known: none is said");
    if (g.station > 1) check(g.camera && g.height == 0.119f, "the run's own camera", g.height, 0.119);
    check(g.revision == (i < kAnswerKeyframesPerPass ? 40u : 41u), "the revision of the poses", static_cast<double>(g.revision), 41);
  }
  // the announcements are as they were: the new keyframe once, first in its count (an answer makes no gap in it)
  check(puts.keyframes.size() == 1 && read_keyframe(puts.keyframes[0]).seq == 1 && read_keyframe(puts.keyframes[0]).id == 21, "the answer announced nothing and took no number");

  // an asker that has gone ends the answer; a map with no keyframe has an empty one
  next = 0;
  check(pub.answer_keyframes(&next, kAnswerKeyframesPerPass, [](const unsigned char*, std::size_t) { return false; }, true, 8 * s) && next == 1, "a refused reply ends the answer");
  StationPublisher none("map-new", "http://h:1", cam);
  next = 0;
  check(none.answer_keyframes(&next, kAnswerKeyframesPerPass, reply, true, 8 * s) && out.size() == 22, "no keyframes: an empty answer");
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 1 && std::strcmp(argv[1], "--emit") == 0) {
    emit();
    return 0;
  }
  behaviour();
  answers();
  if (failures != 0) {
    std::fprintf(stderr, "test_station_publish: %d failed\n", failures);
    return 1;
  }
  std::puts("test_station_publish: ok");
  return 0;
}
