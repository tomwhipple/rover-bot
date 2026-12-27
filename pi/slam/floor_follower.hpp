// pi/slam/floor_follower.hpp: the camera's floor. Learns what the floor looks like from the image just ahead of the
// rover and follows it up each column band of the image to where it stops (an obstacle's foot). Plain C++, fixed
// storage, no OpenCV, no allocation, no clock, no pose: an image goes in, a decision per band comes out.
// docs/2026-12-06-floor-follower.md has the method, the numbers and the evidence; the design is docs/slam.md "Camera".
//
// THE IMAGE. The half-size colour frame (324 x 243 RGB, the DCT scaled by 1/2: GreyDecoder::decode_half_rgb). It is cut into
// CELLS of band_w x cell_h pixels (8 x 2), bottom-aligned, so a cell row is a stretch of floor and a band a bearing
// (8 px = 1.45 degrees: 2.5 cm at 1 m, finer than the sonar's 60 degree beam by a factor of forty). Cell rows go up to
// max_range_m (2.4 m by the camera model; farther the floor is less than 10 rows of the image and the tilt's
// uncertainty, 45 cm at 2 m for one degree, is larger than anything the cell grid resolves).
//
// WHAT A CELL IS. Four integers from the 16 pixels of the cell (all cheap, all vectorise: sums of bytes and absolute
// differences of bytes):
//   y   4 x the mean luma (77 R + 150 G + 29 B)/256
//   cu  the blue and cv the red chroma as a share of the brightness: 256 (B - Y) / (Y + 24), 256 (R - Y) / (Y + 24).
//       The share, not the difference: a shadow or a dimmer lamp scales R, G and B together and leaves the share where it
//       was, so it moves y and hardly cu or cv. Colour is what tells a white wall from cream carpet when their
//       brightness is the same, and a grey image cannot.
//   t   4 x the mean absolute horizontal difference of the green channel: texture. One-sided in the test: carpet fine
//       texture is lost to the resolution with distance, so a smoother cell is no evidence against the floor; a rougher
//       one (cables, a leg's two edges inside a band, a box's print) is.
//
// THE MODEL is a library of up to kFloorProtos prototypes (y, cu, cv, t and a weight), learned from CERTIFIED patches:
// cells of the bottom rows that the caller says are floor (the sonar read clear and nothing contradicts it, or the
// rover has driven over the place). A cell is "in the model" when it is within the limits of a prototype. A patch
// the caller certifies by driving may add prototypes (a board on the carpet, once driven over); one certified by sonar
// only refreshes the ones there are, except when the library is empty. An empty library says "unknown" everywhere.
//
// FOLLOWING. Each band is walked upward from the nearest cell row. A cell is FLOOR-LIKE when it is in the model, or when it
// differs little from the REFERENCE (what the last floor-like cells of this band looked like: the reference follows
// them, so a lighting gradient or a slow change of the carpet is followed) and the reference has not drifted farther than
// drift limits from where the band began (so a gradient cannot carry the follower up a wall). The FOOT is the first cell
// row that is not floor-like AND stays so: at least persist_need of the persist_win rows from there up are not floor-like.
// A cable one row thick, a speck or a blink is not a foot. The foot is only decided where the window fits under max_range_m.
// A band is then: UNKNOWN (the model is empty, or the frame is no use), FOOT (the floor was followed up to a row where it
// stopped), or CLEAR (followed to the limit, nothing stopped it).
//
// WHAT THIS DOES NOT DO. It does not know a floor of another material from an obstacle: a board's edge is a foot. The
// evidence it becomes is weak (floor_layer.hpp) and the rover's driving over the board teaches the model the board.
// A cable or a flat sheet of the floor's own colour is invisible to it. A run of the floor's colour up the side of a box
// is followed to the box's top edge (the foot is then the top of the box: too far).
//
// TWO IMPLEMENTATIONS of the loops that matter: floor_features_reference / floor_follow_reference (written for reading,
// band by band) and floor_features / floor_follow (written for the compiler's vectoriser: row by row across the bands,
// integers only, so that the two agree bit for bit, which test_floor_follower checks on real and random input).
#ifndef ROVER_SLAM_FLOOR_FOLLOWER_HPP
#define ROVER_SLAM_FLOOR_FOLLOWER_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "camera_model.hpp"

namespace rover {
namespace slam {

constexpr int kFloorBands = 48;   // up to 384 pixels across at 8 per band
constexpr int kFloorRows = 64;    // cell rows
constexpr int kFloorProtos = 6;
constexpr int kFloorMaxW = 400;   // the widest image (pixels) the fast feature loop's row buffers take

struct FloorParams {
  int band_w = 8, cell_h = 2;
  double max_range_m = 2.4;
  int patch_rows = 16;              // the learning patch: this many cell rows from the nearest (0.43 m to about 0.7 m)
  // Limits, in the feature units (y and t in quarter levels, cu and cv in 1/256 of the brightness).
  // A cell is in the model: |y - proto.y| <= in_y (in_y_dark when darker and the chroma matches: a shadow), |c - proto.c| <= in_c, t - proto.t <= in_t.
  // (in_c 32, was 20: 2026-12-10, the hallway and the sunlit bedroom: one carpet under auto white balance and sun and shade moves the chroma
  // shares by 25 to 31 of 256 against the prototypes learned in the hallway, and the layer called it "no floor in the picture" and the leg stopped.
  // 32 turns two of the five wrong no-floor stops of 20261210-214519 into followed frames and loses no stop that the 9 recordings of 2026-12-09/10 had:
  // docs/2026-12-10-afternoon-faults.md. Brightness is NOT loosened: with y free the laundry pile and a door panel are floor too.)
  int in_y = 48, in_y_dark = 80, in_c = 32, in_t = 24;
  // Gradual change: a cell differs from the band's reference by no more than this.
  int step_y = 20, step_y_dark = 28, step_c = 12, step_t = 24;
  // The reference may not drift farther than this from the band's first row (the prototype it began at).
  // (drift_c 40, was 24: on the real pale carpet the blue share of the floor's colour rises by 25 to 30 of 256 between the cells under the rover
  // and the cells a metre ahead, and the band's first prototype is those near cells: a drift limit of 24 ended the floor at 0.7 to 0.85 m in
  // open carpet, as far as the lens could see. 40 turns the taped approach to the bin from 68 of 114 frames within 15 % to 114 of 114 for 0.7 to
  // 1.0 m, loses no box, bin or wall, and the dangerous misses of the study are the same: docs/2026-12-09-camera-stops-real.md.)
  int drift_y = 100, drift_c = 40, drift_t = 80;
  int persist_win = 4, persist_need = 3;
  int ref_shift = 1;                // the reference moves by (cell - reference) >> ref_shift on a floor-like cell
  // A cell matches when it is within the limits scaled by this (a quarter) for the purpose of LEARNING it into a prototype.
  int learn_y = 28, learn_c = 9, learn_t = 20;
  int min_cluster = 6;              // cells a new prototype needs in one patch
  int weight_max = 160;
  // EXPOSURE COMPENSATION (rover-bot#123; 0 = off, as it always was). The camera's automatic exposure moves the carpet's brightness by
  // 10 to 40 % between one stop and the next (a bright wall in view), far past in_y (12 levels): the model then calls the carpet under the
  // rover "not floor" in half the bands. With expose_pct > 0, a frame whose nearest rows the model does not hold is first tried at a
  // gain: the near patch's cells whose chroma and texture are a prototype's vote for the ratio of their brightness to its, and when
  // expose_share_pct of the patch's cells agree on one ratio within expose_pct of 1, the frame's brightness (and texture) is divided by it.
  // A white wall in the patch has the carpet's hue only roughly and no common ratio: it is not compensated into floor.
  int expose_pct = 0, expose_share_pct = 35;
  // MODEL v2 (rover-bot#123, docs/2026-12-11-floor-model.md; model = 1 is v1 as it always was).
  //  * The WHITE BALANCE shift. Every frame carries the picture's own grey estimate (the median chroma of all its cells: the walls, the furniture and the
  //    floor together, FloorFeatures::grey_u/v) and every prototype the grey estimate of the pictures it was learned from (FloorProto::gu/gv). The
  //    difference is how far the camera's automatic white balance has moved the colours since, taken for every cell of the frame: a cell is in the
  //    model when, with the prototype's shift taken out of its chroma (clamped to +-wb_max), it is within wb_c of the prototype (brightness and texture as
  //    v1), as well as when it is within in_c as it stands. Brightness stays a strong cue (in_y, in_y_dark): the set the limits were measured on has
  //    the laundry pile and the door panel at the carpet's chroma and texture, and every loosening of brightness took them as floor.
  //  * The SOFT state, "unknown, floor-like" (the third state a creep-and-learn probe needs; floor_follower leaves the stops to the foot as it always did):
  //    a cell that is not in the model but whose chroma (shift taken out) is within soft_c of a prototype's, whose texture is not more than soft_t rougher, and
  //    whose brightness is between soft_lo/256 and soft_hi/256 of the prototype's and not clipped (under soft_clip): the colours and the grain of
  //    a floor, in a light or a carpet the model has not seen. A FOOT band whose first soft_rows cells from the foot are all soft is SOFT.
  int model = 1;
  int wb_c = 24, wb_max = 40;
  int soft_c = 48, soft_t = 20, soft_lo = 51, soft_hi = 1280, soft_clip = 900, soft_rows = 3;
};

// The floor's geometry for an image: the cells, their distances on the floor, the bands' bearings. Set once per
// camera configuration; the camera model's height and tilt decide it.
struct FloorGeometry {
  int w = 0, h = 0;
  int band_w = 8, cell_h = 2;
  int bands = 0, rows = 0, x0 = 0;
  double d_near[kFloorRows] = {}, d_far[kFloorRows] = {};  // the floor distance (along the optical axis' projection) at a cell row's lower and upper edge
  double u_centre[kFloorBands] = {};
  CameraModel cam;

  bool set(const CameraModel& c, int width, int height, const FloorParams& p) {
    cam = c;
    w = width;
    h = height;
    band_w = p.band_w;
    cell_h = p.cell_h;
    if (w <= 0 || h <= 0 || w > kFloorMaxW || band_w < 2 || cell_h < 1) return false;
    bands = std::min(kFloorBands, w / band_w);
    x0 = (w - bands * band_w) / 2;
    rows = 0;
    for (int r = 0; r < kFloorRows; ++r) {
      const double v_lo = static_cast<double>(h - cell_h * r), v_hi = static_cast<double>(h - cell_h * (r + 1));
      double xa = 0, ya = 0, xb = 0, yb = 0;
      if (v_hi < 0) break;
      if (!cam.pixel_to_floor(cam.cx(), v_lo, &xa, &ya, 1e6) || !cam.pixel_to_floor(cam.cx(), v_hi, &xb, &yb, 1e6)) break;
      if (xb > p.max_range_m) break;
      d_near[r] = xa;
      d_far[r] = xb;
      rows = r + 1;
    }
    for (int b = 0; b < bands; ++b) u_centre[b] = x0 + b * band_w + 0.5 * band_w;
    return rows >= 8 && bands >= 8;
  }

  // A mounted camera (CameraConfig::mounted) looks a little differently at every pan: its pitch and roll change with the head's angle.
  // The cell rows stay (the features were cut for them); their distances are those of the camera at this pan (radians, left positive,
  // State's after the pan sign). A row the floor is no longer seen in at this pan keeps the distance it had.
  void set_pan(double pan_rad) {
    if (!cam.mounted() || rows == 0) return;
    cam.set_pan(pan_rad);
    for (int r = 0; r < rows; ++r) {
      const double v_lo = static_cast<double>(h - cell_h * r), v_hi = static_cast<double>(h - cell_h * (r + 1));
      double xa = 0, ya = 0, xb = 0, yb = 0;
      if (cam.pixel_to_floor(cam.cx(), v_lo, &xa, &ya, 1e6) && cam.pixel_to_floor(cam.cx(), v_hi, &xb, &yb, 1e6)) {
        d_near[r] = xa;
        d_far[r] = xb;
      }
    }
  }

  // The floor distance of the lower edge of a cell row in a band's own column: a rolled camera sees the floor at a different
  // distance on its left and right (the horizon is tilted by the roll). The level model's is the middle column's, d_near[row].
  double band_near(int band, int row) const {
    if (!cam.mounted()) return d_near[row];
    double x = 0, y = 0;
    if (cam.pixel_to_floor(u_centre[band], static_cast<double>(h - cell_h * row), &x, &y, 1e6)) return x;
    return d_near[row];
  }
};

// The cells of an image.
struct FloorFeatures {
  int rows = 0, bands = 0;
  std::int16_t y[kFloorRows][kFloorBands];
  std::int16_t cu[kFloorRows][kFloorBands];
  std::int16_t cv[kFloorRows][kFloorBands];
  std::int16_t t[kFloorRows][kFloorBands];
  std::int16_t grey_u = 0, grey_v = 0;  // the picture's grey estimate: the median chroma of all its cells (floor_grey)
};

// The picture's grey estimate: the median chroma of the cells (a histogram, 256 bins, no allocation).
inline void floor_grey(FloorFeatures* f) {
  int hu[256] = {}, hv[256] = {};
  int n = 0;
  for (int r = 0; r < f->rows; ++r)
    for (int b = 0; b < f->bands; ++b) {
      ++hu[std::max(-128, std::min(127, static_cast<int>(f->cu[r][b]))) + 128];
      ++hv[std::max(-128, std::min(127, static_cast<int>(f->cv[r][b]))) + 128];
      ++n;
    }
  if (n == 0) {
    f->grey_u = f->grey_v = 0;
    return;
  }
  const int half = (n + 1) / 2;
  int acc = 0, mu = 0, mv = 0;
  for (int i = 0; i < 256; ++i) {
    acc += hu[i];
    if (acc >= half) {
      mu = i - 128;
      break;
    }
  }
  acc = 0;
  for (int i = 0; i < 256; ++i) {
    acc += hv[i];
    if (acc >= half) {
      mv = i - 128;
      break;
    }
  }
  f->grey_u = static_cast<std::int16_t>(mu);
  f->grey_v = static_cast<std::int16_t>(mv);
}

// One cell from the sums of its 16 pixels' red, green, blue and its 14 horizontal green differences.
inline void floor_cell_from_sums(int sr, int sg, int sb, int st, std::int16_t* y, std::int16_t* cu, std::int16_t* cv, std::int16_t* t,
                                 int npix, int ndiff) {
  // y4 = 4 x mean luma: (77 sr + 150 sg + 29 sb) / 256 / npix x 4. npix is 16 for the default cell; the general form divides.
  const int y4 = ((77 * sr + 150 * sg + 29 * sb) * 4 / npix + 128) >> 8;
  const int u4 = sb * 4 / npix - y4;
  const int v4 = sr * 4 / npix - y4;
  *y = static_cast<std::int16_t>(y4);
  *cu = static_cast<std::int16_t>((u4 * 256) / (y4 + 96));
  *cv = static_cast<std::int16_t>((v4 * 256) / (y4 + 96));
  *t = static_cast<std::int16_t>(std::min(1023, (st * 4 + ndiff / 2) / ndiff));
}

// Reference: cell by cell.
inline void floor_features_reference(const unsigned char* rgb, const FloorGeometry& g, FloorFeatures* f) {
  f->rows = g.rows;
  f->bands = g.bands;
  const std::size_t stride = static_cast<std::size_t>(g.w) * 3;
  for (int r = 0; r < g.rows; ++r) {
    const int i0 = g.h - g.cell_h * (r + 1);
    for (int b = 0; b < g.bands; ++b) {
      const int bx = g.x0 + b * g.band_w;
      int sr = 0, sg = 0, sb = 0, st = 0;
      for (int j = 0; j < g.cell_h; ++j) {
        const unsigned char* row = rgb + static_cast<std::size_t>(i0 + j) * stride;
        for (int x = bx; x < bx + g.band_w; ++x) {
          const unsigned char* p = row + 3 * static_cast<std::ptrdiff_t>(x);
          sr += p[0];
          sg += p[1];
          sb += p[2];
          if (x + 1 < bx + g.band_w) st += std::abs(static_cast<int>(p[4]) - static_cast<int>(p[1]));
        }
      }
      floor_cell_from_sums(sr, sg, sb, st, &f->y[r][b], &f->cu[r][b], &f->cv[r][b], &f->t[r][b], g.band_w * g.cell_h, (g.band_w - 1) * g.cell_h);
    }
  }
  floor_grey(f);
}

// Fast: per cell row, the two pixel rows are summed column by column (three channels and the green difference: loops over
// the width that the vectoriser takes whole, with the de-interleaving loads), then the columns are summed band by band.
inline void floor_features(const unsigned char* __restrict rgb, const FloorGeometry& g, FloorFeatures* f) {
  f->rows = g.rows;
  f->bands = g.bands;
  const std::size_t stride = static_cast<std::size_t>(g.w) * 3;
  std::uint16_t cr[kFloorMaxW], cg[kFloorMaxW], cb[kFloorMaxW], ct[kFloorMaxW];
  const int w = g.w;
  for (int r = 0; r < g.rows; ++r) {
    const int i0 = g.h - g.cell_h * (r + 1);
    for (int x = 0; x < w; ++x) {
      cr[x] = 0;
      cg[x] = 0;
      cb[x] = 0;
      ct[x] = 0;
    }
    for (int j = 0; j < g.cell_h; ++j) {
      const unsigned char* __restrict row = rgb + static_cast<std::size_t>(i0 + j) * stride;
      for (int x = 0; x < w; ++x) {
        const unsigned char* p = row + 3 * static_cast<std::ptrdiff_t>(x);
        cr[x] = static_cast<std::uint16_t>(cr[x] + p[0]);
        cg[x] = static_cast<std::uint16_t>(cg[x] + p[1]);
        cb[x] = static_cast<std::uint16_t>(cb[x] + p[2]);
      }
      for (int x = 0; x + 1 < w; ++x) {
        const unsigned char* p = row + 3 * static_cast<std::ptrdiff_t>(x);
        const int a = p[1], c = p[4];
        ct[x] = static_cast<std::uint16_t>(ct[x] + (a > c ? a - c : c - a));
      }
    }
    for (int b = 0; b < g.bands; ++b) {
      const int bx = g.x0 + b * g.band_w;
      int sr = 0, sg = 0, sb = 0, st = 0;
      for (int x = bx; x < bx + g.band_w; ++x) {
        sr += cr[x];
        sg += cg[x];
        sb += cb[x];
      }
      for (int x = bx; x < bx + g.band_w - 1; ++x) st += ct[x];
      floor_cell_from_sums(sr, sg, sb, st, &f->y[r][b], &f->cu[r][b], &f->cv[r][b], &f->t[r][b], g.band_w * g.cell_h, (g.band_w - 1) * g.cell_h);
    }
  }
  floor_grey(f);
}

struct FloorProto {
  std::int16_t y = 0, cu = 0, cv = 0, t = 0;
  int w = 0;
  std::int16_t gu = 0, gv = 0;  // the grey estimate of the pictures it was learned from (model v2's white balance shift)
};

// The cell's distance to a prototype passes the limits? (scalar form, used by the reference, the learning and the tests)
inline bool floor_in_proto(const FloorParams& p, const FloorProto& q, int y, int cu, int cv, int t) {
  const int dc_u = std::abs(cu - q.cu), dc_v = std::abs(cv - q.cv);
  if (dc_u > p.in_c || dc_v > p.in_c) return false;
  if (t - q.t > p.in_t) return false;
  const int dy = y - q.y;
  return dy >= 0 ? dy <= p.in_y : -dy <= p.in_y_dark;
}

// Model v2: how far this frame's white balance is from the one the prototype was learned in, as a chroma shift (clamped).
inline int floor_wb_shift(int grey_now, int grey_proto, int wb_max) { return std::max(-wb_max, std::min(wb_max, grey_now - grey_proto)); }

// Model v2's cell tests with the shift (ou, ov) of the prototype: in the model (as v1, or with the shift taken out of the chroma and the limit wb_c),
// and soft (chroma within soft_c with the shift out, texture soft_t, brightness between soft_lo/256 and soft_hi/256 of the prototype's, not clipped).
inline bool floor_in_proto_v2(const FloorParams& p, const FloorProto& q, int ou, int ov, int y, int cu, int cv, int t) {
  if (floor_in_proto(p, q, y, cu, cv, t)) return true;
  if (std::abs(cu - ou - q.cu) > p.wb_c || std::abs(cv - ov - q.cv) > p.wb_c || t - q.t > p.in_t) return false;
  const int dy = y - q.y;
  return dy >= 0 ? dy <= p.in_y : -dy <= p.in_y_dark;
}
inline bool floor_soft_proto(const FloorParams& p, const FloorProto& q, int ou, int ov, int y, int cu, int cv, int t) {
  return std::abs(cu - ou - q.cu) <= p.soft_c && std::abs(cv - ov - q.cv) <= p.soft_c && t - q.t <= p.soft_t && y * 256 >= q.y * p.soft_lo &&
         y * 256 <= q.y * p.soft_hi && y < p.soft_clip;
}

class FloorModel {
 public:
  void clear() { n_ = 0; }
  int size() const { return n_; }
  const FloorProto& proto(int i) const { return p_[i]; }
  bool empty() const { return n_ == 0; }

  // Learns the cells of rows [r0, r1) in the bands where mask[b] != 0. When allow_new, cells that no prototype holds and that
  // form a cluster of at least min_cluster cells become prototypes. Returns the number of cells taken into prototypes.
  // skip (floor_start.hpp): the cells with skip[r][b] != 0 are left out as if they were not there.
  int learn(const FloorFeatures& f, const FloorParams& prm, const std::uint8_t* mask, int r0, int r1, bool allow_new,
            const std::uint8_t (*skip)[kFloorBands] = nullptr) {
    for (int i = 0; i < n_; ++i) p_[i].w = p_[i].w * 63 / 64;  // slow forgetting: a prototype nobody refreshes fades
    int taken = 0;
    struct Cand { int y, cu, cv, t, n; };
    Cand cand[kFloorProtos];
    int nc = 0;
    for (int r = r0; r < r1 && r < f.rows; ++r) {
      for (int b = 0; b < f.bands; ++b) {
        if (mask != nullptr && mask[b] == 0) continue;
        if (skip != nullptr && skip[r][b] != 0) continue;
        const int y = f.y[r][b], cu = f.cu[r][b], cv = f.cv[r][b], t = f.t[r][b];
        int best = -1, bd = 1 << 30;
        for (int i = 0; i < n_; ++i) {
          if (!fits(prm, p_[i], y, cu, cv, t)) continue;
          const int d = std::abs(y - p_[i].y) + 2 * (std::abs(cu - p_[i].cu) + std::abs(cv - p_[i].cv));
          if (d < bd) {
            bd = d;
            best = i;
          }
        }
        if (best >= 0) {
          update(&p_[best], prm, y, cu, cv, t, f.grey_u, f.grey_v);
          ++taken;
          continue;
        }
        if (!allow_new) continue;
        int bc = -1;
        bd = 1 << 30;
        for (int i = 0; i < nc; ++i) {
          FloorProto q;
          q.y = static_cast<std::int16_t>(cand[i].y / cand[i].n);
          q.cu = static_cast<std::int16_t>(cand[i].cu / cand[i].n);
          q.cv = static_cast<std::int16_t>(cand[i].cv / cand[i].n);
          q.t = static_cast<std::int16_t>(cand[i].t / cand[i].n);
          if (!fits(prm, q, y, cu, cv, t)) continue;
          const int d = std::abs(y - q.y) + 2 * (std::abs(cu - q.cu) + std::abs(cv - q.cv));
          if (d < bd) {
            bd = d;
            bc = i;
          }
        }
        if (bc >= 0) {
          cand[bc].y += y;
          cand[bc].cu += cu;
          cand[bc].cv += cv;
          cand[bc].t += t;
          ++cand[bc].n;
        } else if (nc < kFloorProtos) {
          cand[nc++] = {y, cu, cv, t, 1};
        }
      }
    }
    for (int i = 0; i < nc; ++i) {
      if (cand[i].n < prm.min_cluster) continue;
      FloorProto q;
      q.y = static_cast<std::int16_t>(cand[i].y / cand[i].n);
      q.cu = static_cast<std::int16_t>(cand[i].cu / cand[i].n);
      q.cv = static_cast<std::int16_t>(cand[i].cv / cand[i].n);
      q.t = static_cast<std::int16_t>(cand[i].t / cand[i].n);
      q.w = std::min(cand[i].n, prm.weight_max);
      q.gu = f.grey_u;
      q.gv = f.grey_v;
      int slot = n_;
      if (n_ >= kFloorProtos) {  // full: the weakest one goes
        slot = 0;
        for (int k = 1; k < n_; ++k)
          if (p_[k].w < p_[slot].w) slot = k;
      } else {
        ++n_;
      }
      p_[slot] = q;
      taken += cand[i].n;
    }
    return taken;
  }

  // Saving and loading what the model has learned (kept with each map revision: floor_model_store.hpp). All the state is n_ and the prototypes (y, cu, cv, t,
  // the grey estimate gu, gv they were learned in, the weight w); nothing else is carried between frames. Bytes, little-endian, no padding:
  //   u32 magic+version (0x464C4D00 | kStateVersion: "FLM", then the version)   u32 n   kFloorProtos x { i16 y, cu, cv, t, gu, gv; i32 w }  (unused slots zero)
  // A newer version, a wrong size or an n out of range is refused (from_bytes returns false and leaves the model as it was).
  static constexpr std::uint32_t kStateVersion = 1;
  static constexpr std::size_t kStateBytes = 8 + static_cast<std::size_t>(kFloorProtos) * 16;
  std::size_t to_bytes(std::uint8_t* out, std::size_t cap) const {
    if (cap < kStateBytes) return 0;
    std::size_t o = 0;
    auto u32 = [&](std::uint32_t v) {
      for (int k = 0; k < 4; ++k) out[o++] = static_cast<std::uint8_t>(v >> (8 * k));
    };
    auto i16 = [&](std::int16_t v) {
      const auto u = static_cast<std::uint16_t>(v);
      out[o++] = static_cast<std::uint8_t>(u);
      out[o++] = static_cast<std::uint8_t>(u >> 8);
    };
    u32(0x464C4D00u | kStateVersion);
    u32(static_cast<std::uint32_t>(n_));
    for (int i = 0; i < kFloorProtos; ++i) {
      const FloorProto q = i < n_ ? p_[i] : FloorProto();
      i16(q.y);
      i16(q.cu);
      i16(q.cv);
      i16(q.t);
      i16(q.gu);
      i16(q.gv);
      u32(static_cast<std::uint32_t>(q.w));
    }
    return o;
  }
  bool from_bytes(const std::uint8_t* in, std::size_t n) {
    if (n != kStateBytes) return false;
    std::size_t o = 0;
    auto u32 = [&]() {
      std::uint32_t v = 0;
      for (int k = 0; k < 4; ++k) v |= static_cast<std::uint32_t>(in[o++]) << (8 * k);
      return v;
    };
    auto i16 = [&]() {
      const auto u = static_cast<std::uint16_t>(in[o] | (in[o + 1] << 8));
      o += 2;
      return static_cast<std::int16_t>(u);
    };
    if (u32() != (0x464C4D00u | kStateVersion)) return false;
    const std::uint32_t cnt = u32();
    if (cnt > static_cast<std::uint32_t>(kFloorProtos)) return false;
    FloorProto tmp[kFloorProtos];
    for (int i = 0; i < kFloorProtos; ++i) {
      tmp[i].y = i16();
      tmp[i].cu = i16();
      tmp[i].cv = i16();
      tmp[i].t = i16();
      tmp[i].gu = i16();
      tmp[i].gv = i16();
      tmp[i].w = static_cast<int>(u32());
    }
    for (int i = 0; i < kFloorProtos; ++i) p_[i] = tmp[i];
    n_ = static_cast<int>(cnt);
    return true;
  }

  // A cell is learned into the prototype (the narrow limits; floor_in_proto has the follower's).
  static bool fits(const FloorParams& prm, const FloorProto& q, int y, int cu, int cv, int t) {
    return std::abs(y - q.y) <= prm.learn_y && std::abs(cu - q.cu) <= prm.learn_c && std::abs(cv - q.cv) <= prm.learn_c &&
           t - q.t <= prm.learn_t;
  }

 private:
  static void update(FloorProto* q, const FloorParams& prm, int y, int cu, int cv, int t, int gu, int gv) {
    if (q->w < prm.weight_max) ++q->w;
    const int k = q->w < 8 ? 8 : q->w;  // the average of what it has seen, then a running one
    q->gu = static_cast<std::int16_t>(q->gu + (gu - q->gu) / k);
    q->gv = static_cast<std::int16_t>(q->gv + (gv - q->gv) / k);
    q->y = static_cast<std::int16_t>(q->y + (y - q->y) / k);
    q->cu = static_cast<std::int16_t>(q->cu + (cu - q->cu) / k);
    q->cv = static_cast<std::int16_t>(q->cv + (cv - q->cv) / k);
    q->t = static_cast<std::int16_t>(q->t + (t - q->t) / k);
  }
  FloorProto p_[kFloorProtos];
  int n_ = 0;
};

// What the follower says of each band.
enum FloorBandState : std::uint8_t { kFloorUnknown = 0, kFloorClear = 1, kFloorFoot = 2 };

struct FloorColumns {
  int bands = 0, rows = 0;
  std::uint8_t state[kFloorBands];
  std::int8_t foot[kFloorBands];     // FOOT: the cell row of the first cell that is not floor (>= 0); otherwise -1
  std::int8_t reach[kFloorBands];    // the number of cell rows of floor followed (the cell rows 0 .. reach-1 are floor); CLEAR: up to the last row decided
  // Model v2's third state (FloorParams::soft_c): 1 on a FOOT band whose first cells beyond the foot have the colours and the grain of a floor the model does
  // not hold (a carpet it has not seen, a light it has not met): the floor ended here as far as the model knows, and what lies beyond may be floor. The band
  // stays a FOOT (the stops, the map and the range keep treating it as one); a creep-and-learn probe reads this to tell "unknown, floor-like" from an
  // obstacle's foot. Always 0 for model 1.
  std::uint8_t soft[kFloorBands];
  int n_foot = 0, n_clear = 0, n_unknown = 0, n_soft = 0;
  int model_protos = 0;
  int near_match = 0;                // bands whose nearest cell row is in the model (0 .. bands): how well the model describes what is below
};

// Reference: a band at a time.
inline void floor_follow_reference(const FloorFeatures& f, const FloorModel& m, const FloorParams& p, FloorColumns* out) {
  out->bands = f.bands;
  out->rows = f.rows;
  out->n_foot = out->n_clear = out->n_unknown = out->near_match = out->n_soft = 0;
  out->model_protos = m.size();
  const int win = p.persist_win, need = p.persist_need;
  const bool v2 = p.model >= 2;
  int pu[kFloorProtos] = {}, pv[kFloorProtos] = {};  // model v2: each prototype's white balance shift
  if (v2)
    for (int i = 0; i < m.size(); ++i) {
      pu[i] = floor_wb_shift(f.grey_u, m.proto(i).gu, p.wb_max);
      pv[i] = floor_wb_shift(f.grey_v, m.proto(i).gv, p.wb_max);
    }
  for (int b = 0; b < f.bands; ++b) {
    out->state[b] = kFloorUnknown;
    out->foot[b] = -1;
    out->reach[b] = 0;
    out->soft[b] = 0;
    if (m.empty()) {
      ++out->n_unknown;
      continue;
    }
    bool fl[kFloorRows] = {};
    bool sf[kFloorRows] = {};
    // the prototype the band begins at: the closest to the nearest cell
    int bi = 0, bd = 1 << 30;
    for (int i = 0; i < m.size(); ++i) {
      const FloorProto& q = m.proto(i);
      const int d = std::abs(f.y[0][b] - q.y) + 2 * (std::abs(f.cu[0][b] - q.cu) + std::abs(f.cv[0][b] - q.cv));
      if (d < bd) {
        bd = d;
        bi = i;
      }
    }
    const FloorProto& q0 = m.proto(bi);
    int ry = q0.y, rcu = q0.cu, rcv = q0.cv, rt = q0.t;
    for (int r = 0; r < f.rows; ++r) {
      const int y = f.y[r][b], cu = f.cu[r][b], cv = f.cv[r][b], t = f.t[r][b];
      bool in = false;
      if (v2) {
        for (int i = 0; i < m.size() && !in; ++i) in = floor_in_proto_v2(p, m.proto(i), pu[i], pv[i], y, cu, cv, t);
        if (!in)
          for (int i = 0; i < m.size() && !sf[r]; ++i) sf[r] = floor_soft_proto(p, m.proto(i), pu[i], pv[i], y, cu, cv, t);
      } else {
        for (int i = 0; i < m.size() && !in; ++i) in = floor_in_proto(p, m.proto(i), y, cu, cv, t);
      }
      bool like = in;
      if (!like) {
        const bool chroma_ok = std::abs(cu - rcu) <= p.step_c && std::abs(cv - rcv) <= p.step_c;
        const int dy = y - ry;
        const bool yok = dy >= 0 ? dy <= p.step_y : -dy <= p.step_y_dark;
        const bool step = chroma_ok && yok && t - rt <= p.step_t;
        const bool drift = std::abs(y - q0.y) <= p.drift_y && std::abs(cu - q0.cu) <= p.drift_c && std::abs(cv - q0.cv) <= p.drift_c &&
                           t - q0.t <= p.drift_t;
        like = step && drift;
      }
      fl[r] = like;
      if (like) {
        ry += (y - ry) >> p.ref_shift;
        rcu += (cu - rcu) >> p.ref_shift;
        rcv += (cv - rcv) >> p.ref_shift;
        rt += (t - rt) >> p.ref_shift;
      }
    }
    if (fl[0]) ++out->near_match;
    int foot = -1;
    for (int r = 0; r + win <= f.rows && foot < 0; ++r) {
      if (fl[r]) continue;
      int cnt = 0;
      for (int j = 0; j < win; ++j) cnt += fl[r + j] ? 0 : 1;
      if (cnt >= need) foot = r;
    }
    if (foot >= 0) {
      out->state[b] = kFloorFoot;
      out->foot[b] = static_cast<std::int8_t>(foot);
      out->reach[b] = static_cast<std::int8_t>(foot);
      ++out->n_foot;
      if (v2) {
        int n = 0, ok = 0;
        for (int j = 0; j < p.soft_rows && foot + j < f.rows; ++j) {
          ++n;
          ok += sf[foot + j] ? 1 : 0;
        }
        if (n > 0 && ok == n) {
          out->soft[b] = 1;
          ++out->n_soft;
        }
      }
    } else {
      out->state[b] = kFloorClear;
      out->reach[b] = static_cast<std::int8_t>(f.rows);
      ++out->n_clear;
    }
  }
}

// Fast: row by row across the bands, integers, no branches that depend on the data inside the band loops.
inline void floor_follow(const FloorFeatures& f, const FloorModel& m, const FloorParams& p, FloorColumns* out) {
  out->bands = f.bands;
  out->rows = f.rows;
  out->n_foot = out->n_clear = out->n_unknown = out->near_match = out->n_soft = 0;
  out->model_protos = m.size();
  const int nb = f.bands, nr = f.rows;
  if (m.empty()) {
    for (int b = 0; b < nb; ++b) {
      out->state[b] = kFloorUnknown;
      out->foot[b] = -1;
      out->reach[b] = 0;
      out->soft[b] = 0;
    }
    out->n_unknown = nb;
    return;
  }
  std::int16_t ry[kFloorBands], rcu[kFloorBands], rcv[kFloorBands], rt[kFloorBands];
  std::int16_t qy[kFloorBands], qcu[kFloorBands], qcv[kFloorBands], qt[kFloorBands];
  std::uint8_t fl[kFloorRows][kFloorBands];
  const bool v2 = p.model >= 2;
  std::uint8_t sf[kFloorRows][kFloorBands];  // model v2: the soft cells (only written and read when v2)
  int pu[kFloorProtos] = {}, pv[kFloorProtos] = {};
  if (v2)
    for (int i = 0; i < m.size(); ++i) {
      pu[i] = floor_wb_shift(f.grey_u, m.proto(i).gu, p.wb_max);
      pv[i] = floor_wb_shift(f.grey_v, m.proto(i).gv, p.wb_max);
    }
  // the starting prototype of each band
  for (int b = 0; b < nb; ++b) {
    int bi = 0, bd = 1 << 30;
    for (int i = 0; i < m.size(); ++i) {
      const FloorProto& q = m.proto(i);
      const int d = std::abs(f.y[0][b] - q.y) + 2 * (std::abs(f.cu[0][b] - q.cu) + std::abs(f.cv[0][b] - q.cv));
      if (d < bd) {
        bd = d;
        bi = i;
      }
    }
    const FloorProto& q = m.proto(bi);
    qy[b] = ry[b] = q.y;
    qcu[b] = rcu[b] = q.cu;
    qcv[b] = rcv[b] = q.cv;
    qt[b] = rt[b] = q.t;
  }
  const int in_y = p.in_y, in_yd = p.in_y_dark, in_c = p.in_c, in_t = p.in_t;
  const int st_y = p.step_y, st_yd = p.step_y_dark, st_c = p.step_c, st_t = p.step_t;
  const int dr_y = p.drift_y, dr_c = p.drift_c, dr_t = p.drift_t;
  const int sh = p.ref_shift;
  for (int r = 0; r < nr; ++r) {
    const std::int16_t* __restrict yr = f.y[r];
    const std::int16_t* __restrict cur = f.cu[r];
    const std::int16_t* __restrict cvr = f.cv[r];
    const std::int16_t* __restrict tr = f.t[r];
    std::uint8_t in[kFloorBands];
    for (int b = 0; b < nb; ++b) in[b] = 0;
    for (int i = 0; i < m.size(); ++i) {
      const int py = m.proto(i).y, pcu = m.proto(i).cu, pcv = m.proto(i).cv, pt = m.proto(i).t;
      for (int b = 0; b < nb; ++b) {
        const int dy = yr[b] - py;
        const int ay = dy >= 0 ? dy : -dy;
        const int lim = dy >= 0 ? in_y : in_yd;
        const int du = cur[b] - pcu, dv = cvr[b] - pcv;
        const int ok = (ay <= lim) & ((du >= 0 ? du : -du) <= in_c) & ((dv >= 0 ? dv : -dv) <= in_c) & (tr[b] - pt <= in_t);
        in[b] = static_cast<std::uint8_t>(in[b] | ok);
      }
    }
    if (v2) {
      // The white balance shift taken out of the chroma (wider than v1's limit only in that the shift is gone), and the soft cells.
      std::uint8_t* __restrict sfr = sf[r];
      for (int b = 0; b < nb; ++b) sfr[b] = 0;
      for (int i = 0; i < m.size(); ++i) {
        const int py = m.proto(i).y, pcu = m.proto(i).cu, pcv = m.proto(i).cv, pt = m.proto(i).t;
        const int ou = pu[i], ov = pv[i];
        for (int b = 0; b < nb; ++b) {
          const int dy = yr[b] - py;
          const int ay = dy >= 0 ? dy : -dy;
          const int lim = dy >= 0 ? in_y : in_yd;
          const int du = cur[b] - ou - pcu, dv = cvr[b] - ov - pcv;
          const int adu = du >= 0 ? du : -du, adv = dv >= 0 ? dv : -dv;
          const int tt = tr[b] - pt;
          const int ok = (ay <= lim) & (adu <= p.wb_c) & (adv <= p.wb_c) & (tt <= in_t);
          in[b] = static_cast<std::uint8_t>(in[b] | ok);
          const int y256 = yr[b] * 256;
          const int sft = (adu <= p.soft_c) & (adv <= p.soft_c) & (tt <= p.soft_t) & (y256 >= py * p.soft_lo) & (y256 <= py * p.soft_hi) & (yr[b] < p.soft_clip);
          sfr[b] = static_cast<std::uint8_t>(sfr[b] | sft);
        }
      }
      for (int b = 0; b < nb; ++b) sfr[b] = static_cast<std::uint8_t>(sfr[b] & (in[b] == 0));
    }
    std::uint8_t* __restrict flr = fl[r];
    for (int b = 0; b < nb; ++b) {
      const int y = yr[b], cu = cur[b], cv = cvr[b], t = tr[b];
      const int ddu = cu - rcu[b], ddv = cv - rcv[b];
      const int dy = y - ry[b];
      const int yok = dy >= 0 ? (dy <= st_y) : (-dy <= st_yd);
      const int step = ((ddu >= 0 ? ddu : -ddu) <= st_c) & ((ddv >= 0 ? ddv : -ddv) <= st_c) & yok & (t - rt[b] <= st_t);
      const int d0y = y - qy[b], d0u = cu - qcu[b], d0v = cv - qcv[b];
      const int drift = ((d0y >= 0 ? d0y : -d0y) <= dr_y) & ((d0u >= 0 ? d0u : -d0u) <= dr_c) & ((d0v >= 0 ? d0v : -d0v) <= dr_c) &
                        (t - qt[b] <= dr_t);
      const int like = in[b] | (step & drift);
      flr[b] = static_cast<std::uint8_t>(like);
      const int mv = like != 0;
      ry[b] = static_cast<std::int16_t>(ry[b] + (mv ? ((y - ry[b]) >> sh) : 0));
      rcu[b] = static_cast<std::int16_t>(rcu[b] + (mv ? ((cu - rcu[b]) >> sh) : 0));
      rcv[b] = static_cast<std::int16_t>(rcv[b] + (mv ? ((cv - rcv[b]) >> sh) : 0));
      rt[b] = static_cast<std::int16_t>(rt[b] + (mv ? ((t - rt[b]) >> sh) : 0));
    }
  }
  std::int8_t foot[kFloorBands];
  for (int b = 0; b < nb; ++b) foot[b] = -1;
  const int win = p.persist_win, need = p.persist_need;
  for (int r = 0; r + win <= nr; ++r) {
    for (int b = 0; b < nb; ++b) {
      int cnt = 0;
      for (int j = 0; j < win; ++j) cnt += fl[r + j][b] ? 0 : 1;
      const int hit = (fl[r][b] == 0) & (cnt >= need) & (foot[b] < 0);
      foot[b] = static_cast<std::int8_t>(hit ? r : foot[b]);
    }
  }
  for (int b = 0; b < nb; ++b) {
    if (fl[0][b]) ++out->near_match;
    out->soft[b] = 0;
    if (foot[b] >= 0) {
      out->state[b] = kFloorFoot;
      out->foot[b] = foot[b];
      out->reach[b] = foot[b];
      ++out->n_foot;
      if (v2) {
        int n = 0, ok = 0;
        for (int j = 0; j < p.soft_rows && foot[b] + j < nr; ++j) {
          ++n;
          ok += sf[foot[b] + j][b] ? 1 : 0;
        }
        if (n > 0 && ok == n) {
          out->soft[b] = 1;
          ++out->n_soft;
        }
      }
    } else {
      out->state[b] = kFloorClear;
      out->foot[b] = -1;
      out->reach[b] = static_cast<std::int8_t>(nr);
      ++out->n_clear;
    }
  }
}

// The gain (x256, 256 = none) at which the nearest rows of `f` are the model's floor again, or 256. See FloorParams::expose_pct.
// The vote is a histogram of the cells' brightness ratios to the prototype whose chroma and texture they match, in steps of 4/256;
// no allocation, integer arithmetic.
inline int floor_exposure_gain(const FloorFeatures& f, const FloorModel& m, const FloorParams& p) {
  if (p.expose_pct <= 0 || m.empty()) return 256;
  constexpr int kStep = 4, kLo = 128, kBins = 128;  // ratios 0.5 to 2.0
  int hist[kBins] = {};
  const int rows = std::min(p.patch_rows, f.rows);
  int cells = 0, matched_now = 0;
  for (int r = 0; r < rows; ++r)
    for (int b = 0; b < f.bands; ++b) {
      ++cells;
      for (int i = 0; i < m.size(); ++i) {
        const FloorProto& q = m.proto(i);
        if (q.y < 40) continue;
        if (std::abs(f.cu[r][b] - q.cu) > p.in_c || std::abs(f.cv[r][b] - q.cv) > p.in_c) continue;
        if (floor_in_proto(p, q, f.y[r][b], f.cu[r][b], f.cv[r][b], f.t[r][b])) {
          ++matched_now;
          break;
        }
        const int ratio = f.y[r][b] * 256 / q.y;
        if (ratio >= kLo && ratio < kLo + kBins * kStep) ++hist[(ratio - kLo) / kStep];
        break;
      }
    }
  if (cells == 0 || matched_now * 100 >= 60 * cells) return 256;  // the model holds the floor as it is
  int best = 0, bi = 0;
  for (int i = 0; i < kBins; ++i) {
    const int s = hist[i] + (i > 0 ? hist[i - 1] : 0) + (i + 1 < kBins ? hist[i + 1] : 0);
    if (s > best) {
      best = s;
      bi = i;
    }
  }
  if ((best + matched_now) * 100 < p.expose_share_pct * cells) return 256;
  const int gain = kLo + bi * kStep + kStep / 2;
  const int lim = 256 * p.expose_pct / 100;
  if (gain < 256 - lim || gain > 256 + lim) return 256;
  // Only when the gain makes the model hold clearly more of the patch than it did.
  int matched_g = 0;
  for (int r = 0; r < rows; ++r)
    for (int b = 0; b < f.bands; ++b)
      for (int i = 0; i < m.size(); ++i)
        if (floor_in_proto(p, m.proto(i), f.y[r][b] * 256 / gain, f.cu[r][b], f.cv[r][b], f.t[r][b] * 256 / gain)) {
          ++matched_g;
          break;
        }
  if (matched_g * 100 < 40 * cells || (matched_g - matched_now) * 100 < 15 * cells) return 256;
  return gain;
}

// Divides the frame's brightness and texture by gain/256.
inline void floor_apply_gain(FloorFeatures* f, int gain256) {
  if (gain256 == 256 || gain256 <= 0) return;
  for (int r = 0; r < f->rows; ++r)
    for (int b = 0; b < f->bands; ++b) {
      f->y[r][b] = static_cast<std::int16_t>(f->y[r][b] * 256 / gain256);
      f->t[r][b] = static_cast<std::int16_t>(f->t[r][b] * 256 / gain256);
    }
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FLOOR_FOLLOWER_HPP
