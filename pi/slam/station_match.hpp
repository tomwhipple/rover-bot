// pi/slam/station_match.hpp: matching a new station against the ones already made (docs/slam.md, "Staying right:
// correction"). Plain C++ (no OpenCV): the keyframes' ORB descriptors are compared by brute-force Hamming distance, the
// matches are turned into rays (match_geometry.hpp), and the sonar sweeps vote as a veto (sweep_check.hpp).
// Everything here runs at stations, on rs-map or a thread of its own; nothing is on the camera's per-frame path.
//
// CANDIDATES. Two kinds: stations NEAR the new one by the current estimate (within near_m plus 3 sd of the estimate's
// position error: the estimate is the graph's) and stations that LOOK ALIKE: a cheap screen over every other station
// compares the strongest `screen_features` descriptors of every keyframe pair (25 pairs of 100 x 100) and keeps the
// stations whose screen finds at least screen_min mutual matches, best `max_candidates` first. Nearness alone would miss
// a loop closed after a long drift; looks alone would let a repeated poster pull in a faraway station: both go through the
// same geometric and sonar checks.
//
// COST. One Hamming distance of 256 bits is four 64-bit XORs and population counts (CNT on the Cortex-A72's NEON, POPCNT
// or its table lookup here); a keyframe pair of 400 x 400 features is 160 000 of them. The tool reports what it measured.
//
// A CANDIDATE PASSES when: the pooled matches of its 25 keyframe pairs give a TwoView that is ok (match_geometry.hpp:
// enough inliers over a wide enough band, a heading change with a small sd, no second motion that fits as well), it agrees with the
// estimate's own placement of the new station within what the leg allows (odometry_disagrees; when there is an estimate) and the sonar
// check does not veto it. Of several candidates for one new station, two that both pass and do not agree with each other (their poses
// for the new station differ by more than agree_m / agree_deg in the odometry frame) refuse each other: that is repeated structure.
#ifndef ROVER_SLAM_STATION_MATCH_HPP
#define ROVER_SLAM_STATION_MATCH_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#endif

#include "keyframe.hpp"
#include "match_geometry.hpp"
#include "pan_mount.hpp"
#include "station.hpp"
#include "sweep_check.hpp"

namespace rover {
namespace slam {

// ---- Hamming distance and the matcher ----

#if defined(__aarch64__) && defined(__ARM_NEON)
// The Cortex-A72's NEON: two 16-byte loads, XOR, per-byte population count (CNT), the two counts added and summed across
// the lanes with a widening add. Four instructions of work for the 256 bits. (Written for the Pi; this machine's test
// holds the portable version below to the byte-wise reference, and the Pi's own run of test_station_match holds this one.)
inline int hamming256(const unsigned char* a, const unsigned char* b) {
  const uint8x16_t x0 = veorq_u8(vld1q_u8(a), vld1q_u8(b));
  const uint8x16_t x1 = veorq_u8(vld1q_u8(a + 16), vld1q_u8(b + 16));
  return static_cast<int>(vaddlvq_u8(vaddq_u8(vcntq_u8(x0), vcntq_u8(x1))));
}
#else
// Four 64-bit XORs and population counts (POPCNT where the build has it: -mpopcnt on x86-64; without it GCC calls a table lookup).
inline int hamming256(const unsigned char* a, const unsigned char* b) {
  std::uint64_t x[4], y[4];
  std::memcpy(x, a, 32);
  std::memcpy(y, b, 32);
  return __builtin_popcountll(x[0] ^ y[0]) + __builtin_popcountll(x[1] ^ y[1]) + __builtin_popcountll(x[2] ^ y[2]) + __builtin_popcountll(x[3] ^ y[3]);
}
#endif

// The same by bytes, the reference the test holds hamming256 to.
inline int hamming256_reference(const unsigned char* a, const unsigned char* b) {
  int n = 0;
  for (int i = 0; i < 32; ++i) {
    unsigned v = static_cast<unsigned>(a[i] ^ b[i]);
    while (v != 0) {
      n += static_cast<int>(v & 1u);
      v >>= 1;
    }
  }
  return n;
}

struct DescMatch {
  int q = 0, t = 0, dist = 0;
};

struct DescMatchParams {
  int max_dist = 64;       // of 256 bits
  double ratio = 0.80;     // best / second best
  bool mutual = true;      // the best of the query is also the best of the target
};

// Brute force: for each query the best two distances over all targets (nq x nt distances, a tight loop of loads, XORs and
// counts that the compiler keeps in registers); then, only for the queries that pass the ratio test, the mutual check
// scans the queries for that target (a few percent of the work). Scratch is the caller's (reused between calls).
struct MatchScratch {
  std::vector<int> unused;
};

inline void match_descriptors(const unsigned char* q, int nq, const unsigned char* t, int nt, const DescMatchParams& p, MatchScratch* /*sc*/,
                              std::vector<DescMatch>* out) {
  out->clear();
  if (nq <= 0 || nt <= 1) return;
  for (int i = 0; i < nq; ++i) {
    const unsigned char* a = q + static_cast<std::size_t>(i) * 32;
    int d1 = 1 << 20, d2 = 1 << 20, i1 = -1;
    for (int j = 0; j < nt; ++j) {
      const int d = hamming256(a, t + static_cast<std::size_t>(j) * 32);
      if (d < d1) {
        d2 = d1;
        d1 = d;
        i1 = j;
      } else if (d < d2) {
        d2 = d;
      }
    }
    if (i1 < 0 || d1 > p.max_dist || static_cast<double>(d1) >= p.ratio * static_cast<double>(d2)) continue;
    if (p.mutual) {  // is this query also the target's nearest?
      const unsigned char* b = t + static_cast<std::size_t>(i1) * 32;
      bool mine = true;
      for (int k = 0; k < nq && mine; ++k)
        if (k != i && hamming256(q + static_cast<std::size_t>(k) * 32, b) < d1) mine = false;
      if (!mine) continue;
    }
    out->push_back({i, i1, d1});
  }
}

// ---- the stations as the matcher sees them ----

struct KeyframeFeat {
  double pan_rad = 0;
  bool att_valid = false;       // the IMU's attitude at the keyframe (attitude.hpp)
  double att_pitch_rad = 0;     // body pitch, positive nose down, in the IMU's level
  double att_roll_rad = 0;      // body roll, positive right side down
  int width = 648, height = 486;
  std::vector<KeyPointRec> pts;
  std::vector<unsigned char> desc;  // pts.size() * 32
  std::vector<int> strongest;       // indices of the strongest `screen_features` points, by response (set by StationRec::finish)
  // Per point: the Hamming distance to the nearest OTHER point of this keyframe that is not at the same place (more than 10 px away),
  // 255 when none (set by StationRec::finish). A point with a near twin in its own picture belongs to a repeated pattern (a tiled wall, a
  // checkerboard, a row of identical posts): a match of it may be to any of the copies (docs/2026-12-07-match-truth.md).
  std::vector<unsigned char> self_dist;
};

// The camera a station's keyframes were taken with, when it is not the matcher's own (StationMatchParams mounted, mount, cam.tilt_rad and
// cam.roll_rad): a saved map made on another mount (map_join.hpp: the old mast's maps against the new head's, rover-bot#164).
struct StationCamera {
  bool mounted = false;
  PanMount mount;
  double tilt_rad = 0, roll_rad = 0;
};

struct StationRec {
  std::uint32_t id = 0;
  double x = 0, y = 0, heading = 0;  // the graph's current estimate
  double cov[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};  // the filter's at the anchor (odometry frame)
  std::vector<KeyframeFeat> kf;
  bool own_camera = false;  // true: its keyframes' rays come from `camera`, not from the matcher's settings
  StationCamera camera;
  SweepSet sweep;

  void finish(int screen_features) {
    for (KeyframeFeat& k : kf) {
      std::vector<int> idx(k.pts.size());
      for (std::size_t i = 0; i < idx.size(); ++i) idx[i] = static_cast<int>(i);
      const std::size_t n = std::min<std::size_t>(idx.size(), static_cast<std::size_t>(std::max(screen_features, 0)));
      std::partial_sort(idx.begin(), idx.begin() + static_cast<long>(n), idx.end(),
                        [&](int a, int b) { return k.pts[static_cast<std::size_t>(a)].response > k.pts[static_cast<std::size_t>(b)].response; });
      idx.resize(n);
      k.strongest = idx;
      const std::size_t np = k.pts.size();
      k.self_dist.assign(np, 255);
      for (std::size_t i = 0; i < np; ++i)
        for (std::size_t j = i + 1; j < np; ++j) {
          if (std::fabs(k.pts[i].x - k.pts[j].x) < 10.0f && std::fabs(k.pts[i].y - k.pts[j].y) < 10.0f) continue;
          const int d = hamming256(&k.desc[i * 32], &k.desc[j * 32]);
          if (d < k.self_dist[i]) k.self_dist[i] = static_cast<unsigned char>(d);
          if (d < k.self_dist[j]) k.self_dist[j] = static_cast<unsigned char>(d);
        }
    }
  }
};

struct StationMatchParams {
  geom::TwoViewParams two_view;
  DescMatchParams desc;
  SweepCheckParams sweep;
  geom::CameraIntrinsics cam;       // for a frame of cam_width pixels across; scaled to each keyframe's own width
  int cam_width = 648;
  int max_pool = 400;               // matches given to the geometry (the strongest by Hamming distance)
  int screen_features = 100;
  int screen_min = 8;               // mutual matches in the screen (summed over the keyframe pairs) to be a candidate by looks
  int max_candidates = 6;
  double near_m = 2.5;              // plus 3 sd of the position estimate
  double agree_m = 0.5, agree_deg = 10.0;
  double prior_sd_delta_rad = 0.17;  // the pose estimate's own opinion of a pair, for the near-planar case: generous (10 deg),
  double prior_sd_alpha_rad = 0.35;  // and 20 deg for the direction (it is 3 sd of a leg of a metre)
  // A match whose point has a twin in its own picture about as similar as the match itself (self_dist <= factor * d + slack) is one of
  // several equally good candidates: dropped (a factor of 0 switches it off).
  double self_twin_factor = 1.5, self_twin_slack = 10.0;
  int min_inlier_cells = 8;       // inliers must sit in at least this many distinct cells of the pictures (a row of corners on one pattern fits any motion along it)
  double length_lo_frac = 0.4, length_hi_frac = 2.0, length_slack_m = 0.4;  // the length scan around odometry's idea
  // The body's attitude from the IMU, times these (0 = leave it out, +1 = as measured, -1 = the other way round: the IMU's
  // axes are not known to be the body's, attitude.hpp). The mount's own (pitch, roll) is then the camera's relative to the
  // IMU's level, and mount_calibration solves exactly that.
  double att_pitch_scale = 0, att_roll_scale = 0;
  // The camera as the real head mounts it (pan_mount.hpp, docs/2026-12-07-measured-camera.md): when `mounted`, a keyframe's rays come from
  // ray_body(pan_pose(mount, pan)) (the tilted axis, the angled camera, the pan gain) and `cam.tilt_rad`, `cam.roll_rad` are not used.
  // Off (the default): the single level model of `cam`.
  bool mounted = false;
  PanMount mount;
  // The pair against the estimate's own placement of b (match_pair's odo_*; only when there is one): a pair whose heading change or direction
  // the estimate cannot have got that wrong is refused (odometry_disagrees). On the twin's truth table (docs/2026-12-14-wrong-accepts.md) the wrong
  // accepts were not noisy right ones: the matches were mostly to repeated texture, which a wrong motion explains as well as the true one would, so
  // the pair's own evidence (inliers, their share, the second motion, the sd) looked like a right pair's. What gave them away is where they put b.
  // The heading's tolerance is the larger of a floor and odo_head_k times the sd of the disagreement: the match's own sd with the leg's (the growth
  // of the filter's heading variance from a to b) times odo_head_leg_gain. The place's is the larger of a floor and odo_k times the leg's position sd.
  // odo_gate false: not checked.
  // The heading's numbers (docs/2026-12-15-remaining-accepts.md): the filter's leg sd is too small; over 5280 station pairs of the twin, 2.5 times it
  // holds the estimate's true heading error within 2 sd in 98 % (resolvable carpet) and 91 % (lab_2026_12_07_home). The wrong accepts left by the
  // first form (floor 8, 3 sd, the leg as claimed) were 5 to 8 degrees off on legs of 0.2 to 0.6 degrees sd, where the estimate is right to 4.
  // The first form is odo_head_floor_deg 8, odo_head_k 3, odo_head_leg_gain 1.
  bool odo_gate = true;
  double odo_head_floor_deg = 4.5;   // no pair is refused for disagreeing by less (a right pair's heading error reached 4.4 degrees)
  double odo_head_k = 2.0;
  double odo_head_leg_gain = 2.5;    // the filter's leg heading sd, scaled to the estimate's true heading error on the twin
  // The place's floor (docs/2026-12-23-place-floor.md): 0.4 m let any direction at all through between stations closer than that. At the run's own floor
  // scale the estimate of legs under 1 m stays within max(0.2 m, 3 sd) of the true direction's ray on the twin, so 0.2 m costs no right pair there.
  double odo_place_floor_m = 0.2;    // how far the estimate's place for b may lie off the claimed direction (its ray from a)
  double odo_k = 3.0;                // the place's
};

// Whether the pair's claim (tv: heading change, and direction when `translation`) disagrees with the estimate's own placement of b in a's frame
// (odo_delta, the camera's move tx, ty) beyond what the leg's uncertainty allows: the reason, or "" when it agrees. leg_var_h, leg_var_p: the variance
// of the leg's heading (rad^2) and position (m^2, the larger axis). The estimate's place for b against the claimed direction: its distance from the
// ray from a along the direction (behind a: its distance from a).
inline const char* odometry_disagrees(const geom::TwoView& tv, const StationMatchParams& p, double odo_delta, double tx, double ty, double leg_var_h,
                                      double leg_var_p) {
  const double dev_h = std::fabs(geom::wrap(tv.delta - odo_delta));
  const double g2 = p.odo_head_leg_gain * p.odo_head_leg_gain;
  const double tol_h =
      std::max(p.odo_head_floor_deg * geom::kPi / 180.0, p.odo_head_k * std::sqrt(tv.sd_delta * tv.sd_delta + g2 * std::max(leg_var_h, 0.0)));
  if (dev_h > tol_h) return "heading disagrees with the estimate's";
  if (tv.translation) {
    const double ux = std::cos(tv.alpha), uy = std::sin(tv.alpha);
    const double along = tx * ux + ty * uy;
    const double off = along >= 0 ? std::fabs(tx * uy - ty * ux) : std::hypot(tx, ty);
    const double tol_p = std::max(p.odo_place_floor_m, p.odo_k * std::sqrt(std::max(leg_var_p, 0.0)));
    if (off > tol_p) return "direction misses the estimate's place";
  }
  return "";
}

// The variance the filter added between stations a and b (heading, and position on its larger axis): the growth of the covariance each was saved
// with, 0 where it shrank (a fix in between).
inline void leg_variance(const StationRec& a, const StationRec& b, double* var_h, double* var_p) {
  *var_h = std::max(0.0, b.cov[8] - a.cov[8]);
  *var_p = std::max(0.0, std::max(b.cov[0], b.cov[4]) - std::max(a.cov[0], a.cov[4]));
}

inline geom::CameraIntrinsics scaled_cam(const StationMatchParams& p, int width, int height) {
  geom::CameraIntrinsics k = p.cam;
  const double s = static_cast<double>(width) / static_cast<double>(p.cam_width);
  k.f *= s;
  k.cx = 0.5 * static_cast<double>(width);
  k.cy = 0.5 * static_cast<double>(height);
  return k;
}

// The camera of one keyframe: the scaled intrinsics with the keyframe's body attitude (when valid and asked for).
inline geom::CameraIntrinsics keyframe_cam(const StationMatchParams& p, const KeyframeFeat& k) {
  geom::CameraIntrinsics c = scaled_cam(p, k.width, k.height);
  if (k.att_valid) {
    c.body_pitch_rad = p.att_pitch_scale * k.att_pitch_rad;
    c.body_roll_rad = p.att_roll_scale * k.att_roll_rad;
  }
  return c;
}

// The ray of pixel (u, v) of keyframe k, in the station's body frame: the level model of the keyframe's camera `c`, or the head's mount.
inline geom::Ray keyframe_ray(const StationMatchParams& p, const geom::CameraIntrinsics& c, const KeyframeFeat& k, double u, double v) {
  if (!p.mounted) return geom::ray_from_pixel(c, u, v, k.pan_rad);
  const Vec3 r = ray_body(pan_pose(p.mount, k.pan_rad), Intrinsics{c.f, c.cx, c.cy}, u, v);
  geom::Ray out;
  out.x = r.x;
  out.y = r.y;
  out.z = r.z;
  return out;
}

// The matcher's settings for station s's keyframes: p itself, or (s.own_camera) a copy in *tmp with s's camera.
inline const StationMatchParams& station_params(const StationMatchParams& p, const StationRec& s, StationMatchParams* tmp) {
  if (!s.own_camera) return p;
  *tmp = p;
  tmp->mounted = s.camera.mounted;
  tmp->mount = s.camera.mount;
  tmp->cam.tilt_rad = s.camera.tilt_rad;
  tmp->cam.roll_rad = s.camera.roll_rad;
  return *tmp;
}

// The cheap screen: mutual matches among the strongest features of every keyframe pair.
inline int screen_score(const StationRec& a, const StationRec& b, const StationMatchParams& p, MatchScratch* sc) {
  int total = 0;
  std::vector<unsigned char> qa, tb;
  std::vector<DescMatch> dm;
  for (const KeyframeFeat& ka : a.kf) {
    qa.resize(ka.strongest.size() * 32);
    for (std::size_t i = 0; i < ka.strongest.size(); ++i) std::memcpy(&qa[i * 32], &ka.desc[static_cast<std::size_t>(ka.strongest[i]) * 32], 32);
    for (const KeyframeFeat& kb : b.kf) {
      tb.resize(kb.strongest.size() * 32);
      for (std::size_t i = 0; i < kb.strongest.size(); ++i) std::memcpy(&tb[i * 32], &kb.desc[static_cast<std::size_t>(kb.strongest[i]) * 32], 32);
      match_descriptors(qa.data(), static_cast<int>(ka.strongest.size()), tb.data(), static_cast<int>(kb.strongest.size()), p.desc, sc, &dm);
      total += static_cast<int>(dm.size());
    }
  }
  return total;
}

// A pooled descriptor match as pixels and pans, before the mount's tilt is applied: what the mount calibration re-aims.
struct PixelMatch {
  float ua = 0, va = 0, ub = 0, vb = 0;
  double pan_a = 0, pan_b = 0;
  double pitch_a = 0, roll_a = 0, pitch_b = 0, roll_b = 0;  // the bodies' attitudes (0 where the IMU gave none)
  int wa = 648, ha = 486, wb = 648, hb = 486;
};

struct PairMatch {
  std::vector<PixelMatch> pix;    // the pooled matches (in the order of `origin`)
  bool ok = false;
  const char* why = "";
  geom::TwoView tv;
  int inlier_cells = 0;           // distinct 81-pixel cells (of the first station's keyframes) holding an inlier
  int twin_dropped = 0;          // matches left out because their point has a twin in its own picture
  int raw_matches = 0;            // descriptor matches pooled over the keyframe pairs
  int unique_matches = 0;         // ... after clusters of matches at one place count once
  SweepVerdict sweep;
  // for pictures and reports: which keyframe pairs the inliers came from
  struct Used {
    int ka = 0, kb = 0, matches = 0, inliers = 0;
  };
  std::vector<Used> used;
  // the matches themselves, pooled, with their origin (kept for drawing)
  struct Origin {
    int ka = 0, kb = 0, ia = 0, ib = 0;
  };
  std::vector<Origin> origin;
};

// The pooled descriptor matches of every keyframe pair of stations a and b, as rays (*out) and as pixels, origins and counts (in *pm), twins and
// duplicates out, the strongest max_pool: what match_pair gives to the geometry, and map_find.hpp to its vote.
inline void pool_matches(const StationRec& a, const StationRec& b, const StationMatchParams& p, MatchScratch* sc, PairMatch* out_pm, std::vector<geom::RayMatch>* out) {
  PairMatch& pm = *out_pm;
  std::vector<geom::RayMatch>& rays = *out;
  rays.clear();
  std::vector<DescMatch> dm;
  std::vector<int> dists;
  StationMatchParams own_a, own_b;  // each station's rays through its own camera (StationRec own_camera)
  const StationMatchParams& cam_a = station_params(p, a, &own_a);
  const StationMatchParams& cam_b = station_params(p, b, &own_b);
  for (std::size_t ia = 0; ia < a.kf.size(); ++ia) {
    const KeyframeFeat& ka = a.kf[ia];
    const geom::CameraIntrinsics cka = keyframe_cam(cam_a, ka);
    for (std::size_t ib = 0; ib < b.kf.size(); ++ib) {
      const KeyframeFeat& kb = b.kf[ib];
      const geom::CameraIntrinsics ckb = keyframe_cam(cam_b, kb);
      match_descriptors(ka.desc.data(), static_cast<int>(ka.pts.size()), kb.desc.data(), static_cast<int>(kb.pts.size()), p.desc, sc, &dm);
      if (dm.empty()) continue;
      const bool twins = p.self_twin_factor > 0 && ka.self_dist.size() == ka.pts.size() && kb.self_dist.size() == kb.pts.size();
      for (const DescMatch& m : dm) {
        if (twins) {
          const double lim = p.self_twin_factor * static_cast<double>(m.dist) + p.self_twin_slack;
          if (static_cast<double>(ka.self_dist[static_cast<std::size_t>(m.q)]) <= lim || static_cast<double>(kb.self_dist[static_cast<std::size_t>(m.t)]) <= lim) {
            ++pm.twin_dropped;
            continue;
          }
        }
        const KeyPointRec& pa = ka.pts[static_cast<std::size_t>(m.q)];
        const KeyPointRec& pb = kb.pts[static_cast<std::size_t>(m.t)];
        geom::RayMatch rm;
        rm.a = keyframe_ray(cam_a, cka, ka, static_cast<double>(pa.x), static_cast<double>(pa.y));
        rm.b = keyframe_ray(cam_b, ckb, kb, static_cast<double>(pb.x), static_cast<double>(pb.y));
        rays.push_back(rm);
        PixelMatch px;
        px.ua = pa.x;
        px.va = pa.y;
        px.ub = pb.x;
        px.vb = pb.y;
        px.pan_a = ka.pan_rad;
        px.pan_b = kb.pan_rad;
        px.pitch_a = cka.body_pitch_rad;
        px.roll_a = cka.body_roll_rad;
        px.pitch_b = ckb.body_pitch_rad;
        px.roll_b = ckb.body_roll_rad;
        px.wa = ka.width;
        px.ha = ka.height;
        px.wb = kb.width;
        px.hb = kb.height;
        pm.pix.push_back(px);
        pm.origin.push_back({static_cast<int>(ia), static_cast<int>(ib), m.q, m.t});
        dists.push_back(m.dist);
      }
    }
  }
  pm.raw_matches = static_cast<int>(rays.size());
  {  // ORB gives several keypoints (scales, orientations) at one place; their matches are one piece of evidence: keep the best of
     // each cluster of matches whose two ends are both within 3 px of one already kept (from the same keyframe pair)
    std::vector<std::size_t> ord(rays.size());
    for (std::size_t i = 0; i < ord.size(); ++i) ord[i] = i;
    std::stable_sort(ord.begin(), ord.end(), [&](std::size_t x, std::size_t y) { return dists[x] < dists[y]; });
    std::vector<std::size_t> keep;
    for (std::size_t i : ord) {
      bool dup = false;
      for (std::size_t k : keep) {
        if (pm.origin[k].ka != pm.origin[i].ka || pm.origin[k].kb != pm.origin[i].kb) continue;
        if (std::fabs(pm.pix[k].ua - pm.pix[i].ua) < 3.0f && std::fabs(pm.pix[k].va - pm.pix[i].va) < 3.0f && std::fabs(pm.pix[k].ub - pm.pix[i].ub) < 3.0f &&
            std::fabs(pm.pix[k].vb - pm.pix[i].vb) < 3.0f) {
          dup = true;
          break;
        }
      }
      if (!dup) keep.push_back(i);
    }
    std::sort(keep.begin(), keep.end());
    std::vector<geom::RayMatch> r2;
    std::vector<PairMatch::Origin> o2;
    std::vector<PixelMatch> x2;
    std::vector<int> d2;
    for (std::size_t i : keep) {
      r2.push_back(rays[i]);
      o2.push_back(pm.origin[i]);
      x2.push_back(pm.pix[i]);
      d2.push_back(dists[i]);
    }
    rays.swap(r2);
    pm.origin.swap(o2);
    pm.pix.swap(x2);
    dists.swap(d2);
  }
  pm.unique_matches = static_cast<int>(rays.size());
  if (rays.size() > static_cast<std::size_t>(p.max_pool)) {  // the strongest by Hamming distance: a same-place pair has a thousand
    std::vector<std::size_t> ord(rays.size());
    for (std::size_t i = 0; i < ord.size(); ++i) ord[i] = i;
    std::stable_sort(ord.begin(), ord.end(), [&](std::size_t x, std::size_t y) { return dists[x] < dists[y]; });
    ord.resize(static_cast<std::size_t>(p.max_pool));
    std::sort(ord.begin(), ord.end());
    std::vector<geom::RayMatch> r2;
    std::vector<PairMatch::Origin> o2;
    std::vector<PixelMatch> x2;
    for (std::size_t i : ord) {
      r2.push_back(rays[i]);
      o2.push_back(pm.origin[i]);
      x2.push_back(pm.pix[i]);
    }
    rays.swap(r2);
    pm.origin.swap(o2);
    pm.pix.swap(x2);
  }
}

// Station b against station a (a is the "first view": delta and alpha say where b is, in a's frame). `odo_*` is the
// estimate's own placement of b in a's frame (for the prior and the length scan); has_odo false: none.
inline PairMatch match_pair(const StationRec& a, const StationRec& b, const StationMatchParams& p, MatchScratch* sc, bool has_odo, double odo_delta,
                            double odo_dx, double odo_dy) {
  PairMatch pm;
  std::vector<geom::RayMatch> rays;
  pool_matches(a, b, p, sc, &pm, &rays);
  for (const PairMatch::Origin& o : pm.origin) {  // the keyframe pairs the pooled matches came from, in order
    if (pm.used.empty() || pm.used.back().ka != o.ka || pm.used.back().kb != o.kb) {
      PairMatch::Used u;
      u.ka = o.ka;
      u.kb = o.kb;
      pm.used.push_back(u);
    }
    ++pm.used.back().matches;
  }
  geom::TwoViewParams tvp = p.two_view;
  if (has_odo) {
    // the camera's move in a's frame from the estimate: station b's origin plus (R(delta) - I) h
    const double c = std::cos(odo_delta), s = std::sin(odo_delta), h = p.sweep.head_ahead_m;
    const double tx = odo_dx + (c - 1.0) * h, ty = odo_dy + s * h;
    tvp.has_prior = true;
    tvp.prior_delta = odo_delta;
    tvp.prior_alpha = std::atan2(ty, tx);
    tvp.prior_sd_delta = p.prior_sd_delta_rad;
    tvp.prior_sd_alpha = p.prior_sd_alpha_rad;
  }
  pm.tv = geom::estimate_two_view(rays, tvp);
  // inlier bookkeeping per keyframe pair (also for a refused pair: the pictures show what it had)
  if (pm.tv.inlier.size() == rays.size()) {
    std::size_t k = 0;
    for (PairMatch::Used& u : pm.used) {
      u.inliers = 0;
      for (int i = 0; i < u.matches; ++i, ++k) u.inliers += pm.tv.inlier[k] ? 1 : 0;
    }
  }
  if (pm.tv.inlier.size() == rays.size()) {  // how widely the inliers sit in the pictures: distinct 81-pixel cells of each keyframe (of A's side)
    std::vector<unsigned> cells;
    for (std::size_t i = 0; i < rays.size(); ++i) {
      if (!pm.tv.inlier[i]) continue;
      const int cx = static_cast<int>(pm.pix[i].ua / 81.0f), cy = static_cast<int>(pm.pix[i].va / 81.0f);
      cells.push_back(static_cast<unsigned>(pm.origin[i].ka) * 4096u + static_cast<unsigned>(cy) * 64u + static_cast<unsigned>(cx));
    }
    std::sort(cells.begin(), cells.end());
    pm.inlier_cells = static_cast<int>(std::unique(cells.begin(), cells.end()) - cells.begin());
  }
  if (!pm.tv.ok) {
    pm.why = pm.tv.why;
    return pm;
  }
  if (pm.inlier_cells < p.min_inlier_cells) {
    pm.why = "inliers in too few places of the pictures";
    return pm;
  }
  if (has_odo && p.odo_gate) {  // where the pair puts b against where the estimate has it
    const double c = std::cos(odo_delta), s = std::sin(odo_delta), h = p.sweep.head_ahead_m;
    double vh = 0, vp = 0;
    leg_variance(a, b, &vh, &vp);
    const char* w = odometry_disagrees(pm.tv, p, odo_delta, odo_dx + (c - 1.0) * h, odo_dy + s * h, vh, vp);
    if (w[0] != '\0') {
      pm.why = w;
      return pm;
    }
  }
  // the sonar's check, at the lengths odometry allows
  double lo = p.sweep.lambda_lo, hi = p.sweep.lambda_hi;
  if (has_odo) {
    const double len = std::hypot(odo_dx, odo_dy);
    lo = std::max(lo, p.length_lo_frac * len - p.length_slack_m);
    hi = p.length_hi_frac * len + p.length_slack_m;
  }
  if (pm.tv.translation) {
    pm.sweep = check_match(a.sweep, b.sweep, pm.tv.delta, pm.tv.alpha, lo, hi, p.sweep);
  } else if (has_odo) {
    // rotation only: the stations are within a few cm: the placement is odometry's own
    pm.sweep = check_pose(a.sweep, b.sweep, pm.tv.delta, odo_dx, odo_dy, p.sweep);
  }
  if (pm.sweep.veto) {
    pm.why = "vetoed by the sonar sweeps";
    return pm;
  }
  pm.ok = true;
  return pm;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_STATION_MATCH_HPP
