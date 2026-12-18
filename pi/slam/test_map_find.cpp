// Host test of finding the rover on a saved map (pi/slam/map_find.hpp, rover-bot#45). A synthetic room: points on its walls and on low things in it,
// each with a random descriptor, seen by a level camera from stations of five keyframes (pixels rounded, descriptor bits flipped, a third of the
// points missing from each view). No OpenCV, no files. Checks:
//   found      a sweep between the stations is found within 0.25 m and 4 degrees, and the runner-up is far behind;
//   drift      on a map whose saved poses drift (1 degree and 3 % a leg) the best place is still the right one (refused or not);
//   sweeps     three sweeps with legs between them: the pose given is the last one's;
//   other room a sweep of another room is not found;
//   two alike  a hall with two ends that look the same, the sweep taken in one: refused (ambiguous), whichever end it guesses;
//   one place  stations that all stand at one place do not make a "found", and the reason says so;
//   left out   `skip`: the stations left out are not used;
//   rules      two agreeing stations of three are refused, and each threshold just over what the good find has refuses it, for its own reason;
//   head       the same problem given by the cameras' places and no head offset has the same answer, to 1e-9 m;
//   distance   a ray that goes down cannot meet a point under the floor: the distance it allows ends there;
//   vote       the bins of distance one match votes in: not under the floor, too near, too far or behind the cameras; a degree of slack in heading.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "map_find.hpp"

namespace {

using namespace rover::slam;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %g, want %g)\n", what, got, want);
    ++failures;
  }
}

double rad(double d) { return d * geom::kPi / 180.0; }

struct Rnd {
  std::uint64_t s;
  explicit Rnd(std::uint64_t seed) : s(seed) {}
  std::uint64_t next() {
    s ^= s << 13;
    s ^= s >> 7;
    s ^= s << 17;
    return s;
  }
  double u() { return static_cast<double>(next() >> 11) / 9007199254740992.0; }
};

struct Point {
  double x = 0, y = 0, z = 0;  // z above the floor
  unsigned char desc[32] = {};
};

constexpr double kLens = 0.119, kHead = 0.08;

// Points on the walls of the box, and on low things standing in it.
std::vector<Point> room(double x0, double y0, double x1, double y1, int n, std::uint64_t seed) {
  Rnd r(seed);
  std::vector<Point> out;
  for (int k = 0; k < n; ++k) {
    Point p;
    const double a = r.u(), b = r.u();
    switch (k % 4) {
      case 0: p.x = x0 + a * (x1 - x0), p.y = y0; break;
      case 1: p.x = x0 + a * (x1 - x0), p.y = y1; break;
      case 2: p.x = x0, p.y = y0 + a * (y1 - y0); break;
      default: p.x = x1, p.y = y0 + a * (y1 - y0); break;
    }
    p.z = 1.6 * b;
    for (unsigned char& c : p.desc) c = static_cast<unsigned char>(r.next() >> 24);
    out.push_back(p);
  }
  return out;
}

// What a rover at `at` sees in a sweep of five keyframes; its saved pose is `saved`.
StationRec station(const std::vector<Point>& world, const Pose2& at, const Pose2& saved, std::uint32_t id, const FindConfig& cfg) {
  Rnd r(0x9E3779B97F4A7C15ull + id * 7919ull);
  StationRec s;
  s.id = id;
  s.x = saved.x;
  s.y = saved.y;
  s.heading = saved.h;
  const double cx = at.x + kHead * std::cos(at.h), cy = at.y + kHead * std::sin(at.h);
  for (const double pan : {-40.0, -20.0, 0.0, 20.0, 40.0}) {
    KeyframeFeat k;
    k.pan_rad = rad(pan);
    const double h = at.h + k.pan_rad, c = std::cos(h), sn = std::sin(h);
    for (const Point& p : world) {
      const double dx = p.x - cx, dy = p.y - cy, fwd = c * dx + sn * dy, left = -sn * dx + c * dy;
      if (fwd < 0.15 || r.u() < 0.33) continue;
      const double u = cfg.match.cam.cx - cfg.match.cam.f * left / fwd, v = cfg.match.cam.cy - cfg.match.cam.f * (p.z - kLens) / fwd;
      if (u < 4 || v < 4 || u > 644 || v > 482 || k.pts.size() >= 400) continue;
      KeyPointRec q;
      q.x = static_cast<float>(std::lround(u));
      q.y = static_cast<float>(std::lround(v));
      q.response = static_cast<float>(1.0 + p.desc[0]);
      k.pts.push_back(q);
      unsigned char d[32];
      std::memcpy(d, p.desc, 32);
      for (int f = 0; f < 10; ++f) d[r.next() % 32] ^= static_cast<unsigned char>(1u << (r.next() % 8));
      k.desc.insert(k.desc.end(), d, d + 32);
    }
    s.kf.push_back(std::move(k));
  }
  s.finish(cfg.match.screen_features);
  return s;
}

std::vector<Pose2> tour() {
  return {{0.6, 0.6, 0.3}, {1.2, 0.7, 0.1}, {1.9, 0.6, 0.5}, {2.6, 0.8, 1.2}, {2.7, 1.5, 2.0}, {2.1, 2.0, 2.8}, {1.4, 2.0, -2.9}, {0.8, 1.6, -2.0}, {0.6, 1.1, -1.2}, {1.2, 1.2, 0.6}};
}

// The tour's poses as an odometry that drifts saves them.
std::vector<Pose2> drifted(const std::vector<Pose2>& t, double turn_deg, double scale) {
  std::vector<Pose2> out{t.front()};
  for (std::size_t k = 1; k < t.size(); ++k) {
    Pose2 leg = between(t[k - 1], t[k]);
    leg.x *= scale;
    leg.y *= scale;
    leg.h += rad(turn_deg);
    out.push_back(compose(out.back(), leg));
  }
  return out;
}

std::vector<StationRec> map_of(const std::vector<Point>& world, const std::vector<Pose2>& at, const std::vector<Pose2>& saved, const FindConfig& cfg) {
  std::vector<StationRec> out;
  for (std::size_t k = 0; k < at.size(); ++k) out.push_back(station(world, at[k], saved[k], static_cast<std::uint32_t>(k), cfg));
  return out;
}

double off_m(const Pose2& a, const Pose2& b) { return std::hypot(a.x - b.x, a.y - b.y); }
double off_deg(const Pose2& a, const Pose2& b) { return std::fabs(geom::wrap(a.h - b.h)) * 180.0 / geom::kPi; }

bool says(const FindResult& r, const char* why) { return r.why.find(why) != std::string::npos; }

void test_room(const FindConfig& cfg) {
  const std::vector<Point> world = room(0, 0, 3.4, 2.6, 900, 11);
  const std::vector<Pose2> t = tour();
  const std::vector<StationRec> map = map_of(world, t, t, cfg);
  const Pose2 at{1.6, 1.0, 0.45};
  const StationRec sweep = station(world, at, Pose2{}, 100, cfg);

  const FindResult r = find_on_map(map, {sweep}, cfg);
  check(r.found, ("found: " + r.why).c_str(), r.score, cfg.min_score);
  check(off_m(r.pose, at) < 0.25, "found: the place", off_m(r.pose, at), 0.25);
  check(off_deg(r.pose, at) < 4.0, "found: the heading", off_deg(r.pose, at), 4.0);
  check(r.agree >= cfg.min_agree && r.spread_m >= cfg.spread_m, "found: several stations, apart", r.agree, cfg.min_agree);
  check(r.score - r.rival_score >= cfg.min_lead, "found: the runner-up is far behind", r.score - r.rival_score, cfg.min_lead);
  check(r.sd_m > 0 && r.sd_m < 0.4 && r.sd_rad > 0, "found: an sd", r.sd_m);

  // the sweep's own pose says nothing (it is not known): another one, the same answer
  StationRec moved = sweep;
  moved.x = 7;
  moved.y = -3;
  moved.heading = 2;
  const FindResult m = find_on_map(map, {moved}, cfg);
  check(off_m(m.pose, r.pose) < 1e-9 && m.found == r.found, "the pose given with a lone sweep is not used", off_m(m.pose, r.pose), 0);

  const std::vector<StationRec> bent = map_of(world, t, drifted(t, 1.0, 1.03), cfg);
  const FindResult d = find_on_map(bent, {sweep}, cfg);
  // where the bent map has the place: by the station truly nearest it (2, 0.5 m away)
  const Pose2 want = compose({bent[2].x, bent[2].y, bent[2].heading}, between(t[2], at));
  // (a bent map may leave two places near each other as good: refused is an answer, a wrong place called found is not)
  check(off_m(d.pose, want) < 0.35 && off_deg(d.pose, want) < 8.0, "drift: the place", off_m(d.pose, want), 0.35);

  // three sweeps, their poses in the rover's own frame (turned 50 degrees from the map's): the last one's pose is the answer
  const std::vector<Pose2> legs = {{0.9, 1.0, -0.4}, {1.3, 0.9, 0.2}, at};
  const Pose2 frame{2.0, -1.0, rad(50)};
  std::vector<StationRec> sweeps;
  for (std::size_t k = 0; k < legs.size(); ++k) sweeps.push_back(station(world, legs[k], between(frame, legs[k]), 200 + static_cast<std::uint32_t>(k), cfg));
  const FindResult s = find_on_map(map, sweeps, cfg);
  check(s.found, ("sweeps: " + s.why).c_str(), s.score - s.rival_score, cfg.min_lead);
  check(off_m(s.pose, at) < 0.25 && off_deg(s.pose, at) < 4.0, "sweeps: the last one's pose", off_m(s.pose, at), 0.25);
  check(s.score > r.score, "sweeps: more evidence than one", s.score, r.score);

  // another room of the same size: nothing in it looks like this one
  const std::vector<Point> other = room(0, 0, 3.4, 2.6, 900, 4242);
  const FindResult o = find_on_map(map, {station(other, at, Pose2{}, 300, cfg)}, cfg);
  check(!o.found && !o.why.empty(), "another room is not found", o.score, cfg.min_score);

  // every station but two left out, and only stations at one place left in
  std::vector<char> skip(map.size(), 1);
  skip[1] = skip[2] = 0;
  const FindResult two = find_on_map(map, {sweep}, cfg, skip);
  check(!two.found && two.screened == 2, "left out: two stations are not enough", two.screened, 2);
  std::vector<Pose2> still;
  for (int k = 0; k < 5; ++k) still.push_back({1.2 + 0.01 * k, 0.7, 0.1 + 0.02 * k});
  const FindResult one = find_on_map(map_of(world, still, still, cfg), {sweep}, cfg);
  check(!one.found && one.places == 1, "one place: five stations standing together are one witness", one.spread_m, cfg.spread_m);
  check(says(one, "all stand at one place"), ("one place: says so, not: " + one.why).c_str());

  check(!find_on_map(map, std::vector<StationRec>(), cfg).found, "no sweep is not found");

  // three stations that all see the view, one of them saved 4 m from where it stood: the other two agree, and two are not enough
  std::vector<StationRec> torn = {map[1], map[2], map[9]};
  torn[2].x += 4.0;
  const FindResult pair = find_on_map(torn, {sweep}, cfg);
  check(pair.agree == 2 && !pair.found && says(pair, "too few stations agree"), ("two of three: " + pair.why).c_str(), pair.agree, 2);

  // each threshold just over what the good find has: refused, and for that reason; at what it has: found
  const auto refused = [&](const FindConfig& c, const char* why) {
    const FindResult q = find_on_map(map, {sweep}, c);
    check(!q.found && says(q, why), ("threshold \"" + std::string(why) + "\", got: " + q.why).c_str());
  };
  FindConfig c = cfg;
  c.min_score = r.score + 1;
  refused(c, "too weak");
  c = cfg;
  c.spread_m = r.spread_m + 0.01;
  refused(c, "all stand at one place");
  c = cfg;
  c.min_lead = r.score - r.rival_score + 1;
  refused(c, "ambiguous");
  c = cfg;
  c.min_places = r.places + 1;
  refused(c, "too few places");
  c.min_places = r.places;
  check(r.places >= 3 && find_on_map(map, {sweep}, c).found, "places: as many as there are is enough", r.places, 3);

  // The head ahead of the body's centre: the same stations and sweeps given by their CAMERAS' places (worked out here) with no head offset are the same
  // problem to the last bit, so the pose is the same but for the offset. A map station's, a sweep's and the answer's offset all show.
  c = cfg;
  c.head_ahead_m = 0;
  std::vector<StationRec> map_cam = map, sweeps_cam = sweeps;
  for (std::vector<StationRec>* v : {&map_cam, &sweeps_cam})
    for (StationRec& q : *v) {
      q.x += std::cos(q.heading) * kHead;
      q.y += std::sin(q.heading) * kHead;
    }
  const FindResult lens = find_on_map(map_cam, sweeps_cam, c);
  const Pose2 body{lens.pose.x - std::cos(lens.pose.h) * kHead, lens.pose.y - std::sin(lens.pose.h) * kHead, lens.pose.h};
  check(off_m(s.pose, body) < 1e-9 && off_deg(s.pose, body) < 1e-9, "head: the offset is taken off again, for every station", off_m(s.pose, body), 0);
}

// Two ends of a hall that look the same (the second a copy of the first, 4 m on), the sweep taken in the first.
void test_two_alike(const FindConfig& cfg) {
  std::vector<Point> world = room(0, 0, 3.4, 2.6, 900, 11);
  std::vector<StationRec> map;
  std::vector<Pose2> t = tour();
  for (const Pose2& p : t) map.push_back(station(world, p, p, static_cast<std::uint32_t>(map.size()), cfg));
  for (const Pose2& p : t) map.push_back(station(world, p, {p.x + 4.0, p.y, p.h}, static_cast<std::uint32_t>(map.size()), cfg));
  const FindResult r = find_on_map(map, {station(world, {1.6, 1.0, 0.45}, Pose2{}, 100, cfg)}, cfg);
  check(!r.found, "two alike: refused", r.score - r.rival_score, cfg.min_lead);
  check(r.why.find("ambiguous") != std::string::npos, "two alike: says why");
  check(std::fabs(std::fabs(r.pose.x - r.rival.x) - 4.0) < 0.4, "two alike: the runner-up is the other end", r.rival.x - r.pose.x, 4.0);
}

void test_distance(const FindConfig& cfg) {
  // a ray 0.3 down from a lens at 0.119 m meets the floor at 0.4 m: a point at 2 m a metre moved allows no move much over 0.2 m
  double lo = 0, hi = 3.0;
  find_detail::distance_range(2.0, -0.3, 0.119, cfg, &lo, &hi);
  check(hi > 0.2 && hi < 0.35, "distance: ends at the floor", hi, 0.28);
  // the same ray going up: only the far limit
  lo = 0, hi = 3.0;
  find_detail::distance_range(2.0, 0.3, 0.119, cfg, &lo, &hi);
  check(hi >= 3.0, "distance: nothing above the lens ends it", hi, 3.0);
  // a point 0.2 m a metre moved is 2 cm away at 0.1 m: too near to be seen
  lo = 0, hi = 3.0;
  find_detail::distance_range(0.2, 0.3, 0.119, cfg, &lo, &hi);
  check(lo > 0.4 && lo < 0.6, "distance: not nearer than near_m", lo, 0.5);
}

// A point (from the first camera, z from the lens) as the two cameras see it, the second `dist` away in the direction of alpha step ia, turned by delta
// step id. `sign` -1: the point behind both, on the same two lines.
geom::RayMatch seen(double x, double y, double z, double dist, int ia, int id, double sign = 1) {
  const double al = ia * find_detail::kAlphaStep, de = id * find_detail::kDeltaStep;
  const double qx = x - dist * std::cos(al), qy = y - dist * std::sin(al), na = sign * std::sqrt(x * x + y * y + z * z), nb = sign * std::sqrt(qx * qx + qy * qy + z * z);
  geom::RayMatch m;
  m.a.x = x / na, m.a.y = y / na, m.a.z = z / na;
  m.b.x = (std::cos(de) * qx + std::sin(de) * qy) / nb, m.b.y = (-std::sin(de) * qx + std::cos(de) * qy) / nb, m.b.z = z / nb;
  return m;
}

// What one match votes for at its own true motion, in each bin of distance; and how far the map's slack in heading spreads it.
void test_vote(const FindConfig& cfg) {
  using namespace find_detail;
  constexpr int kA = 6, kD = 10;  // 30 degrees, 10 degrees
  const std::size_t at = static_cast<std::size_t>(kA) * kRow + static_cast<std::size_t>(kD);
  const auto bins = [&](const geom::RayMatch& m) {
    std::vector<std::uint16_t> c[kBins];
    count_motions({m}, kLens, kLens, cfg, c);
    std::string s;
    for (const std::vector<std::uint16_t>& b : c) s += static_cast<char>('0' + b[at]);
    return s;
  };
  const auto same = [](const std::string& got, const char* want, const char* what) { check(got == want, (std::string(what) + ": bins " + got + ", want " + want).c_str()); };
  // a point of the floor 0.63 m off, seen from 0.4 m apart: from 0.75 m apart (bin 4) the same two rays would meet under the floor
  const geom::RayMatch floor = seen(0.6, 0.2, -kLens, 0.4, kA, kD);
  same(bins(floor), "11110000", "vote: not under the floor");
  // a point 0.12 m off, seen from 0.4 m apart: from under 0.3 m apart it would be nearer than near_m
  same(bins(seen(0.1, 0.05, 0.04, 0.4, kA, kD)), "00111111", "vote: not nearer than near_m");
  // a point 2 m off, seen from 0.4 m apart: from 1.6 m apart and more it would be past far_point_m
  same(bins(seen(1.0, 1.6, 0.7, 0.4, kA, kD)), "11111110", "vote: not past far_point_m");
  // 150 moves away in front: a point at the least distance, with no parallax to speak of. Behind: none (nearer ones behind have no distance at all)
  same(bins(seen(120, -60, 60, 1.0, kA, kD)), "10000000", "vote: far in front");
  same(bins(seen(120, -60, 60, 1.0, kA, kD, -1)), "00000000", "vote: not behind the cameras");
  same(bins(seen(1.0, 1.6, 0.7, 0.4, kA, kD, -1)),"00000000", "vote: not behind the cameras, near");

  // with no slack in place, a vote is the counts spread over one step of heading to each side (a map's saved headings are a degree off), no more
  FindConfig c = cfg;
  c.slack_m = 0;
  std::vector<std::uint16_t> raw[kBins];
  count_motions({floor}, kLens, kLens, c, raw);
  Vote v;
  make_vote({floor}, kLens, kLens, c, &v);
  int wrong = 0, wider = 0;
  for (std::size_t a = 0; a < static_cast<std::size_t>(kAlpha); ++a)
    for (int d = 0; d < kDelta; ++d) {
      const auto n = [&](int k) { return raw[2][a * kRow + static_cast<std::size_t>(wrap_index(k, kDelta))]; };
      const std::uint16_t want = std::max(n(d), std::max(n(d - 1), n(d + 1)));
      wrong += v.count[2][a * kRow + static_cast<std::size_t>(d)] != want;
      wider += want > n(d);
    }
  check(wrong == 0 && wider > 0, "vote: a degree of slack in heading", wrong, 0);
}

}  // namespace

int main() {
  FindConfig cfg;
  cfg.cam_height_m = kLens;
  cfg.head_ahead_m = kHead;
  test_distance(cfg);
  test_vote(cfg);
  test_room(cfg);
  test_two_alike(cfg);
  if (failures == 0) std::printf("test_map_find: OK\n");
  return failures == 0 ? 0 : 1;
}
