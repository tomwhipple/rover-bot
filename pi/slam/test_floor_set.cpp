// The floor model against the labelled set built from our own recordings (rover-bot#123, docs/2026-12-11-floor-model.md).
// pi/slam/testdata/floor-set/floor_set.bin: patches of 4 bands x 3 rows of cells (each cell: y, cu, cv, t as the follower saw it after the exposure
// compensation), labelled by what the rover then did (tools/floor_set_build.py pack): kind 0 floor (the body drove over it with no stop), 1 foot (the foot of
// a camera stop, never driven over), 2 no floor (a 30 cm mark stop: pile, tray, door), 3 above the horizon. With the model held at the time (protos),
// as declared at the run's start (declared), and the lab's model at the end of 20261210-213838 for the hallway patches (the "foreign" model).
// A patch is judged at cell level: FLOOR when 9 of its 12 cells are in the model, UNKNOWN (v2 only) when 9 of 12 are in the model or soft.
// This is not the follower's own decision (which follows a column up from the nearest row) but its cell rule, on real cells.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "floor_follower.hpp"

#ifndef ROVERSLAM_TESTDATA_DIR
#error "ROVERSLAM_TESTDATA_DIR"
#endif

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.4g, want %.4g)\n", what, got, want);
    ++failures;
  }
}

struct Model {
  int n = 0;
  std::int16_t q[6][6] = {};
};

struct Patch {
  int kind = 0, surface = 0, light = 0, hand = 0;
  std::int16_t grey[2] = {0, 0};
  Model held, declared;
  std::int16_t cells[4][12] = {};
};

struct Set {
  std::vector<Patch> p;
  Model foreign;
  std::int16_t foreign_grey[2] = {0, 0};
};

bool read_set(const std::string& path, Set* s) {
  std::FILE* f = std::fopen(path.c_str(), "rb");
  if (f == nullptr) return false;
  char head[8];
  std::int32_t n = 0, nf = 0;
  bool ok = std::fread(head, 1, 8, f) == 8 && std::memcmp(head, "FSET1\0\0\0", 8) == 0 && std::fread(&n, 4, 1, f) == 1 && std::fread(&nf, 4, 1, f) == 1;
  if (ok) {
    ok = std::fread(s->foreign.q, sizeof(s->foreign.q), 1, f) == 1 && std::fread(s->foreign_grey, 4, 1, f) == 1;
    s->foreign.n = nf;
  }
  for (int i = 0; ok && i < n; ++i) {
    Patch p;
    std::uint8_t b[4];
    std::int16_t hd[2];
    ok = std::fread(b, 1, 4, f) == 4 && std::fread(p.grey, 4, 1, f) == 1;
    if (!ok) break;
    p.kind = b[0];
    p.surface = b[1];
    p.light = b[2];
    p.hand = b[3];
    ok = std::fread(hd, 4, 1, f) == 1 && std::fread(p.held.q, sizeof(p.held.q), 1, f) == 1;
    p.held.n = hd[0];
    ok = ok && std::fread(hd, 4, 1, f) == 1 && std::fread(p.declared.q, sizeof(p.declared.q), 1, f) == 1;
    p.declared.n = hd[0];
    ok = ok && std::fread(p.cells, sizeof(p.cells), 1, f) == 1;
    if (ok) s->p.push_back(p);
  }
  std::fclose(f);
  return ok;
}

enum Verdict { kNo = 0, kUnknown = 1, kFloor = 2 };

// One patch against a model at the model version `ver`, the picture's grey (gu, gv).
Verdict judge(const Patch& pt, const Model& m, int ver, const FloorParams& prm, int gu, int gv) {
  int in_model = 0, in_soft = 0;
  for (int c = 0; c < 12; ++c) {
    bool in = false, soft = false;
    for (int i = 0; i < m.n; ++i) {
      FloorProto q;
      q.y = m.q[i][0];
      q.cu = m.q[i][1];
      q.cv = m.q[i][2];
      q.t = m.q[i][3];
      q.gu = m.q[i][4];
      q.gv = m.q[i][5];
      const int y = pt.cells[0][c], cu = pt.cells[1][c], cv = pt.cells[2][c], t = pt.cells[3][c];
      if (ver == 1) {
        in = in || floor_in_proto(prm, q, y, cu, cv, t);
      } else {
        const int ou = floor_wb_shift(gu, q.gu, prm.wb_max), ov = floor_wb_shift(gv, q.gv, prm.wb_max);
        in = in || floor_in_proto_v2(prm, q, ou, ov, y, cu, cv, t);
        soft = soft || floor_soft_proto(prm, q, ou, ov, y, cu, cv, t);
      }
    }
    in_model += in ? 1 : 0;
    in_soft += (in || soft) ? 1 : 0;
  }
  if (in_model >= 9) return kFloor;
  return (ver == 2 && in_soft >= 9) ? kUnknown : kNo;
}

struct Tally {
  int n = 0, floor = 0, unknown = 0;
  double fl() const { return n ? 100.0 * floor / n : 0; }
  double fu() const { return n ? 100.0 * (floor + unknown) / n : 0; }
};

}  // namespace

int main() {
  Set s;
  if (!read_set(std::string(ROVERSLAM_TESTDATA_DIR) + "/floor-set/floor_set.bin", &s) || s.p.size() < 1000) {
    std::fprintf(stderr, "FAIL: the committed floor set reads\n");
    return 1;
  }
  FloorParams p1, p2;
  p2.model = 2;
  // [version][model: 0 declared, 1 held][kind 0..3, with 0 split into lab (4), hallway (5), lab white balance shifted (6), lab sunlit (7)]
  Tally t[3][2][8];
  Tally foreign[3][2];  // hallway floor and the no-floor marks under the lab's model: [version][0 floor 1 nofloor]
  for (const Patch& pt : s.p) {
    for (int ver = 1; ver <= 2; ++ver) {
      for (int mdl = 0; mdl < 2; ++mdl) {
        const Model& m = mdl == 0 ? pt.declared : pt.held;
        const Verdict v = judge(pt, m, ver, ver == 1 ? p1 : p2, pt.grey[0], pt.grey[1]);
        auto add = [&](Tally& x) {
          ++x.n;
          x.floor += v == kFloor;
          x.unknown += v == kUnknown;
        };
        add(t[ver][mdl][pt.kind]);
        if (pt.kind == 0) {
          if (pt.surface == 0) add(t[ver][mdl][4]);
          if (pt.surface == 1) add(t[ver][mdl][5]);
          if (pt.surface == 0 && pt.light == 3) add(t[ver][mdl][6]);
          if (pt.surface == 0 && pt.light == 1) add(t[ver][mdl][7]);
        }
      }
      if (pt.surface == 1 && (pt.kind == 0 || pt.kind == 2)) {
        const Verdict v = judge(pt, s.foreign, ver, ver == 1 ? p1 : p2, pt.grey[0], pt.grey[1]);
        Tally& x = foreign[ver][pt.kind == 0 ? 0 : 1];
        ++x.n;
        x.floor += v == kFloor;
        x.unknown += v == kUnknown;
      }
    }
  }
  if (std::getenv("FLOOR_SET_PRINT") != nullptr) {
    const char* nm[8] = {"floor", "foot", "nofloor", "horizon", "floor lab", "floor hallway", "floor lab wb", "floor lab sun"};
    for (int ver = 1; ver <= 2; ++ver)
      for (int mdl = 0; mdl < 2; ++mdl)
        for (int k = 0; k < 8; ++k)
          std::printf("v%d %-8s %-14s n %4d floor %5.1f%% floor-or-unknown %5.1f%%\n", ver, mdl == 0 ? "declared" : "held", nm[k], t[ver][mdl][k].n, t[ver][mdl][k].fl(),
                      t[ver][mdl][k].fu());
    for (int ver = 1; ver <= 2; ++ver)
      for (int k = 0; k < 2; ++k)
        std::printf("v%d foreign %s n %d floor %.1f%% floor-or-unknown %.1f%%\n", ver, k == 0 ? "hallway floor" : "no-floor marks", foreign[ver][k].n, foreign[ver][k].fl(),
                    foreign[ver][k].fu());
  }
  // The set is what it says.
  check(t[1][1][0].n > 400 && t[1][1][1].n > 200 && t[1][1][2].n == 19 && t[1][1][3].n > 100, "the set holds floor, foot, no-floor and horizon patches");
  check(t[1][1][5].n > 100, "the set holds hallway floor", t[1][1][5].n, 100);
  // v1 as it was: no unknown state; foot patches almost never floor; the foreign model refuses the hallway.
  check(t[1][0][4].fl() >= 80.0, "v1, declared: lab floor accepted", t[1][0][4].fl(), 80);
  check(t[1][0][1].fl() <= 4.0, "v1, declared: foot patches are not floor", t[1][0][1].fl(), 4);
  check(t[1][0][2].fl() == 0.0, "v1: the no-floor marks are not floor", t[1][0][2].fl(), 0);
  check(foreign[1][0].fu() <= 5.0, "v1: the hallway floor is refused under the lab's model (the doorway fault)", foreign[1][0].fu(), 5);
  // v2: the white balance shift keeps the floor under auto white balance and the foot and no-floor patches stay out.
  check(t[2][0][4].fl() >= t[1][0][4].fl(), "v2, declared: lab floor accepted at least as often as v1", t[2][0][4].fl(), t[1][0][4].fl());
  check(t[2][0][6].fl() >= 85.0, "v2, declared: floor under a shifted white balance accepted (85 %)", t[2][0][6].fl(), 85);
  check(t[2][1][6].fl() >= 90.0, "v2, held: floor under a shifted white balance accepted (90 %)", t[2][1][6].fl(), 90);
  check(t[2][0][1].fl() <= 6.0, "v2, declared: foot patches are not floor", t[2][0][1].fl(), 6);
  check(t[2][1][1].fl() <= 4.0, "v2, held: foot patches are not floor", t[2][1][1].fl(), 4);
  check(t[2][0][2].fl() == 0.0 && t[2][1][2].fl() == 0.0, "v2: the no-floor marks are never floor", t[2][0][2].fl(), 0);
  check(t[2][0][3].fl() <= t[1][0][3].fl() + 3.0, "v2: horizon patches are floor no more often than v1 (+3 points)", t[2][0][3].fl(), t[1][0][3].fl());
  // The third state: a new carpet is "unknown, floor-like", not an obstacle and not floor.
  check(foreign[2][0].fl() <= 5.0, "v2: the new carpet is not called floor before it is driven over", foreign[2][0].fl(), 5);
  check(foreign[2][0].fu() >= 90.0, "v2: the new carpet reads unknown, floor-like (90 %)", foreign[2][0].fu(), 90);
  check(foreign[2][1].fl() == 0.0, "v2: the no-floor marks are not floor under the lab's model", foreign[2][1].fl(), 0);
  // A model saved and loaded classifies the whole set identically (held, declared and foreign models; both versions of the rule).
  {
    auto roundtrip = [](const Model& m, Model* out) {
      FloorModel fm;
      std::vector<std::uint8_t> buf(FloorModel::kStateBytes);
      // the saved form written by hand from the documented layout (floor_follower.hpp), so the layout is tested too
      std::vector<std::uint8_t> raw(FloorModel::kStateBytes, 0);
      raw[0] = static_cast<std::uint8_t>(FloorModel::kStateVersion);
      raw[1] = 0x4D;  // "FLM" little-endian: bytes version, 'M', 'L', 'F'
      raw[2] = 0x4C;
      raw[3] = 0x46;
      raw[4] = static_cast<std::uint8_t>(m.n);
      for (int i = 0; i < m.n; ++i)
        for (int k = 0; k < 6; ++k) {
          const auto u = static_cast<std::uint16_t>(m.q[i][k]);
          raw[8 + static_cast<std::size_t>(i) * 16 + static_cast<std::size_t>(k) * 2] = static_cast<std::uint8_t>(u & 255);
          raw[9 + static_cast<std::size_t>(i) * 16 + static_cast<std::size_t>(k) * 2] = static_cast<std::uint8_t>(u >> 8);
        }
      check(fm.from_bytes(raw.data(), raw.size()), "a saved model loads");
      check(fm.to_bytes(buf.data(), buf.size()) == buf.size() && buf == raw, "a loaded model saves the same bytes");
      *out = Model();
      out->n = fm.size();
      for (int i = 0; i < fm.size(); ++i) {
        out->q[i][0] = fm.proto(i).y;
        out->q[i][1] = fm.proto(i).cu;
        out->q[i][2] = fm.proto(i).cv;
        out->q[i][3] = fm.proto(i).t;
        out->q[i][4] = fm.proto(i).gu;
        out->q[i][5] = fm.proto(i).gv;
      }
    };
    int differ = 0;
    for (const Patch& pt : s.p) {
      Model a, b;
      roundtrip(pt.held, &a);
      roundtrip(pt.declared, &b);
      for (int ver = 1; ver <= 2; ++ver) {
        const FloorParams& pr = ver == 1 ? p1 : p2;
        differ += judge(pt, a, ver, pr, pt.grey[0], pt.grey[1]) != judge(pt, pt.held, ver, pr, pt.grey[0], pt.grey[1]);
        differ += judge(pt, b, ver, pr, pt.grey[0], pt.grey[1]) != judge(pt, pt.declared, ver, pr, pt.grey[0], pt.grey[1]);
      }
    }
    check(differ == 0, "a saved and loaded model classifies the labelled set identically", differ, 0);
    // Refused: a wrong size, a newer version, too many prototypes; the model is left as it was.
    FloorModel fm;
    std::vector<std::uint8_t> good(FloorModel::kStateBytes, 0);
    good[0] = static_cast<std::uint8_t>(FloorModel::kStateVersion);
    good[1] = 0x4D;
    good[2] = 0x4C;
    good[3] = 0x46;
    good[4] = 2;
    check(fm.from_bytes(good.data(), good.size()) && fm.size() == 2, "a two-prototype model loads");
    std::vector<std::uint8_t> bad = good;
    bad[0] = static_cast<std::uint8_t>(FloorModel::kStateVersion + 1);
    check(!fm.from_bytes(bad.data(), bad.size()) && fm.size() == 2, "a newer version is refused");
    bad = good;
    bad[4] = static_cast<std::uint8_t>(kFloorProtos + 1);
    check(!fm.from_bytes(bad.data(), bad.size()) && fm.size() == 2, "too many prototypes are refused");
    check(!fm.from_bytes(good.data(), good.size() - 1) && fm.size() == 2, "a wrong size is refused");
  }
  if (failures == 0) std::printf("test_floor_set: ok\n");
  return failures == 0 ? 0 : 1;
}
