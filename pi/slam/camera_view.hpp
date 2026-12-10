// pi/slam/camera_view.hpp: what the rover believes it sees, for the console to draw over its video (robo-control#125, the proto's CameraView, docs/interfaces.md
// section 14; rover-bot#123). Where the floor ends in each column band, what it treats as a foot, the distances it reads, the body's corridor and the line it
// stops at, as picture pixels and millimetres, so that nobody watching has to guess which pixels "nearest floor end 56 cm at bearing -15 deg" meant.
// Plain C++, fixed storage, no allocation, no clock, no OpenCV, no zenoh.
//
// Three steps, each as cheap as it can be:
//   1. camera_view_bands(): from what the layers computed for the frame (the follower's columns, the range layer's band points), per frame, on rs-map,
//      inside the mapper's make_camera_range: a copy of about 48 x 10 bytes. No second pass over the image.
//   2. build_camera_view(): from those, the camera model at that frame's pan, the stop rule's numbers and the explorer's note (camera_stop.hpp
//      CameraStopNote): the corridor, the stop line and the remembered feet as picture points. Made only for a message that will be sent
//      (about 4 a second and at every stop decision), still on rs-map, in the same pass of its loop as the frame (so the camera model's pan is the frame's).
//   3. encode_camera_view(): on the bus thread, from the struct the ring carried, into a caller's buffer (camera_view_publisher.hpp).
//
// DISTANCES. Millimetres along the floor from the lens, along the body's heading: the number the stop rule and the log use ("nearest floor end 56 cm");
// lens_ahead_of_front_mm says how far the lens is ahead of the body's front. A band's range is its foot's (FOOT) or the reach's (CLEAR: how far the floor was
// followed), -1 for a reach at or above the horizon (past anything the camera places).
#ifndef ROVER_SLAM_CAMERA_VIEW_HPP
#define ROVER_SLAM_CAMERA_VIEW_HPP

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>

#include "camera_range.hpp"
#include "camera_stop.hpp"
#include "floor_follower.hpp"
#include "pb_encode.hpp"

namespace rover {
namespace slam {

constexpr int kCvBands = kFloorBands;
constexpr int kCvCorridorPoints = 10;
constexpr int kCvMaxRemembered = 2;
constexpr std::size_t kCvVerdictBytes = CameraStopNote::kVerdictBytes;
constexpr std::size_t kCvModelBytes = 64;
constexpr std::size_t kCvStatusBytes = 40;
// The ranges (mm) the corridor's edges are given at (the console labels 600, 1000, 1500 and 2000).
constexpr int kCvCorridorMm[kCvCorridorPoints] = {400, 500, 600, 800, 1000, 1250, 1500, 1750, 2000, 2400};

// CameraBandState of the proto.
enum CvBandState : std::uint8_t { kCvNotDecided = 0, kCvUnknown = 1, kCvClear = 2, kCvFoot = 3 };
// band_flags
constexpr std::uint8_t kCvInCorridor = 1, kCvAtBottom = 2, kCvByDrift = 4;

// What one frame's layers said, per band, in picture pixels of the full-size picture. Filled per frame.
struct CameraViewBands {
  std::uint64_t seq = 0;        // CameraRangeIn::seq of the frame
  std::int64_t t_ns = 0;        // the frame's time (boot clock)
  float pan_rad = 0;
  bool have = false;            // the layer had geometry for this frame (otherwise nothing below is valid)
  bool used = false;            // followed, and the model describes the floor: the layers acted on it
  char status[kCvStatusBytes] = {};
  int image_w = 0, image_h = 0;  // the full-size picture
  int bands = 0, band_x0 = 0, band_w = 0;
  float rel_rad = 0;            // the head's direction from the body's heading
  std::uint8_t state[kCvBands] = {};
  std::int16_t row[kCvBands] = {};         // picture row of the foot or the reach
  std::int16_t range_mm[kCvBands] = {};    // along the heading from the lens; -1 past the horizon; 0 none
  std::int16_t lateral_mm[kCvBands] = {};  // to the left of the heading's line through the lens
  std::uint8_t flags[kCvBands] = {};
  int protos = 0;               // the floor model's prototypes
  int gain256 = 256;            // the exposure gain the frame was brought to the model by (256: none)
};

inline void cv_copy_text(char* dst, std::size_t cap, const char* src) {
  std::size_t n = 0;
  while (src != nullptr && src[n] != '\0' && n + 1 < cap) {
    dst[n] = src[n];
    ++n;
  }
  dst[n] = '\0';
}

inline std::int16_t cv_i16(double v) { return static_cast<std::int16_t>(std::lround(std::max(-32000.0, std::min(32000.0, v)))); }

// Per frame. `pts` are camera_band_points() of the frame's columns (or null when it has none); `rel` is the head's direction from the body's heading
// (the mount's gain times the pan); `half_m` the corridor's half width. The picture's scale: the follower works on the half-size image.
inline void camera_view_bands(const FloorColumns* cols, const BandPoint* pts, const FloorGeometry& g, double rel, double pan_rad, double half_m, bool used,
                              const char* status, std::uint64_t seq, std::int64_t t_ns, int protos, int gain256, CameraViewBands* out) {
  out->seq = seq;
  out->t_ns = t_ns;
  out->pan_rad = static_cast<float>(pan_rad);
  out->have = g.w > 0 && g.bands > 0;
  out->used = used;
  cv_copy_text(out->status, sizeof out->status, status);
  out->protos = protos;
  out->gain256 = gain256;
  out->rel_rad = static_cast<float>(rel);
  if (!out->have) {
    out->bands = 0;
    return;
  }
  const int full_w = g.cam.config().full_width;
  const double sc = g.w > 0 ? static_cast<double>(full_w) / static_cast<double>(g.w) : 2.0;
  out->image_w = full_w;
  out->image_h = static_cast<int>(std::lround(static_cast<double>(g.h) * sc));
  out->bands = std::min(g.bands, kCvBands);
  out->band_x0 = static_cast<int>(std::lround(g.x0 * sc));
  out->band_w = static_cast<int>(std::lround(g.band_w * sc));
  const double c = std::cos(rel), s = std::sin(rel);
  for (int b = 0; b < out->bands; ++b) {
    out->state[b] = kCvNotDecided;
    out->row[b] = 0;
    out->range_mm[b] = 0;
    out->lateral_mm[b] = 0;
    out->flags[b] = 0;
    if (cols == nullptr || pts == nullptr || b >= cols->bands) continue;
    if (cols->state[b] == kFloorUnknown) {
      out->state[b] = kCvUnknown;
      continue;
    }
    const BandPoint& p = pts[b];
    const std::int8_t row8 = cols->state[b] == kFloorFoot ? cols->foot[b] : cols->reach[b];
    if (row8 < 0) {
      out->state[b] = kCvUnknown;
      continue;
    }
    out->state[b] = cols->state[b] == kFloorFoot ? kCvFoot : kCvClear;
    out->row[b] = cv_i16((g.h - g.cell_h * static_cast<int>(static_cast<unsigned char>(row8))) * sc);
    if (p.kind == kFloorUnknown) continue;
    if (p.x >= 1e3f) {  // at or above the horizon: not a distance
      out->range_mm[b] = -1;
      continue;
    }
    const double ax = c * p.x - s * p.y, ay = s * p.x + c * p.y;  // the heading's frame, as corridor_range() has it
    out->range_mm[b] = cv_i16(ax * 1000.0);
    out->lateral_mm[b] = cv_i16(ay * 1000.0);
    std::uint8_t f = 0;
    if (std::fabs(ay) <= half_m) f |= kCvInCorridor;
    if (p.at_bottom) f |= kCvAtBottom;
    out->flags[b] = f;
  }
}

struct CameraViewRemembered {
  std::int32_t range_mm = 0;
  bool visible = false;
  std::int16_t line[4] = {};
};

// The message, as the encoder takes it (one ring slot).
struct CameraViewMsg {
  CameraViewBands b;
  float horizon_row = 0, blind_row = 0;
  std::int32_t blind_range_mm = 0;
  std::int32_t corridor_half_mm = 0, lens_ahead_mm = 0;
  int corridor_n = 0;
  std::int16_t corridor_range_mm[kCvCorridorPoints] = {};
  std::int16_t corridor_left[kCvCorridorPoints][2] = {};
  std::int16_t corridor_right[kCvCorridorPoints][2] = {};
  // the stop rule
  std::uint8_t rule = 0;  // 1 far, 2 near
  std::int32_t stop_range_mm = 0, rest_gap_mm = 0;
  bool has_stop_line = false;
  std::int16_t stop_line[4] = {};
  bool foot = false, foot_trusted = false;
  std::int32_t foot_range_mm = 0, foot_bearing_mrad = 0, foot_band = -1, foot_frames = 0;
  int remembered_n = 0;
  CameraViewRemembered remembered[kCvMaxRemembered];
  bool stopping = false;
  std::int32_t verdict_age_ms = 0;
  char verdict[kCvVerdictBytes] = {};
  char model[kCvModelBytes] = {};
  std::uint64_t decision_n = 0;  // the explorer's stop decisions so far when this was made (a change: a decision's message)
};

// The picture point of a place `ax` ahead of the lens along the heading and `ay` to its left. False when it does not land in the picture's rows.
inline bool cv_project(const FloorGeometry& g, double rel, double sc, double ax, double ay, int image_h, std::int16_t out[2], bool* inside) {
  const double c = std::cos(rel), s = std::sin(rel);
  const double hx = c * ax + s * ay, hy = -s * ax + c * ay;  // the head's frame
  double u = 0, v = 0;
  if (!g.cam.floor_to_pixel(hx, hy, &u, &v)) return false;
  out[0] = cv_i16(u * sc);
  out[1] = cv_i16(v * sc);
  if (inside != nullptr) *inside = v * sc >= 0 && v * sc < image_h && u * sc >= -64 && u * sc <= static_cast<double>(g.w) * sc + 64;
  return true;
}

// Makes the message for the frame `bands` describes. `g` is the follower's geometry with the camera at THAT frame's pan (the mapper's, still
// as the frame left it). `cam` is the range layer's answer for the same frame (null: none); `note` the explorer's (null, or older than a second:
// none). `now` is the boot clock. The stop rule's numbers are for the speed the note says, or the slowest sustained speed when there is none.
inline void build_camera_view(const CameraViewBands& bands, const FloorGeometry& g, const CameraStopConfig& sc, double half_m, const CameraRangeIn* cam,
                              const CameraStopNote* note, std::int64_t now, CameraViewMsg* m) {
  m->b = bands;
  const double scale = g.w > 0 ? static_cast<double>(bands.image_w) / static_cast<double>(g.w) : 2.0;
  const int ih = bands.image_h;
  const double rel = bands.rel_rad;
  m->corridor_half_mm = static_cast<std::int32_t>(std::lround(half_m * 1000.0));
  m->lens_ahead_mm = static_cast<std::int32_t>(std::lround((sc.lens_ahead_m - sc.body_front_m) * 1000.0));
  // the horizon (the far floor's row at the middle column) and the blind strip's edge (the bottom row's floor)
  std::int16_t pt[2];
  bool in = false;
  if (cv_project(g, rel, scale, 50.0, 0.0, ih, pt, &in)) m->horizon_row = static_cast<float>(pt[1]);
  else m->horizon_row = static_cast<float>(g.cam.horizon_row() * scale);
  m->blind_row = static_cast<float>(ih);
  {
    double x = 0, y = 0;
    if (g.cam.pixel_to_floor(g.cam.cx(), static_cast<double>(g.h), &x, &y, 1e6)) {
      const double c = std::cos(rel), s = std::sin(rel);
      m->blind_range_mm = static_cast<std::int32_t>(std::lround((c * x - s * y) * 1000.0));
    }
  }
  m->corridor_n = 0;
  for (int i = 0; i < kCvCorridorPoints; ++i) {
    const double r = kCvCorridorMm[i] / 1000.0;
    std::int16_t l[2], rr[2];
    if (!cv_project(g, rel, scale, r, half_m, ih, l, nullptr) || !cv_project(g, rel, scale, r, -half_m, ih, rr, nullptr)) continue;
    const int k = m->corridor_n++;
    m->corridor_range_mm[k] = static_cast<std::int16_t>(kCvCorridorMm[i]);
    m->corridor_left[k][0] = l[0];
    m->corridor_left[k][1] = l[1];
    m->corridor_right[k][0] = rr[0];
    m->corridor_right[k][1] = rr[1];
  }
  // the rule in force, and its distances
  const bool fresh_note = note != nullptr && note->t_ns > 0 && now - note->t_ns <= 1000000000;
  CameraStopConfig c = sc;
  if (fresh_note) c.near_approach = note->near_rule;
  const double v = effective_speed(c, fresh_note ? note->v_eff : 0.0);
  m->rule = c.near_approach ? 2 : 1;
  m->stop_range_mm = static_cast<std::int32_t>(std::lround(stop_range_m(c, v) * 1000.0));
  m->rest_gap_mm = c.near_approach ? static_cast<std::int32_t>(std::lround(c.rest_gap_m * 1000.0)) : 0;
  m->has_stop_line = false;
  if (!c.near_approach || stop_range_m(c, v) > 0.0) {
    std::int16_t a[2], b2[2];
    bool ia = false, ib = false;
    const double r = stop_range_m(c, v);
    if (r > 0 && cv_project(g, rel, scale, r, half_m, ih, a, &ia) && cv_project(g, rel, scale, r, -half_m, ih, b2, &ib) && ia && ib) {
      m->has_stop_line = true;
      m->stop_line[0] = a[0];
      m->stop_line[1] = a[1];
      m->stop_line[2] = b2[0];
      m->stop_line[3] = b2[1];
    }
  }
  // the nearest foot in the corridor, as the rule has it for this frame
  m->foot = false;
  m->foot_trusted = false;
  m->foot_band = -1;
  if (cam != nullptr && cam->seq == bands.seq && cam->answered && cam->foot) {
    m->foot = true;
    m->foot_range_mm = static_cast<std::int32_t>(std::lround(cam->range_m * 1000.0));
    m->foot_bearing_mrad = static_cast<std::int32_t>(std::lround(cam->foot_bearing_rad * 1000.0));
    m->foot_band = cam->foot_band;
    m->foot_trusted = foot_trusted(c, *cam);
    m->foot_frames = fresh_note ? note->streak : 0;
  }
  // the near rule's memory
  m->remembered_n = 0;
  if (fresh_note && note->mem_foot) {
    CameraViewRemembered& r = m->remembered[m->remembered_n++];
    r.range_mm = static_cast<std::int32_t>(std::lround(note->mem_foot_m * 1000.0));
    r.visible = false;
    std::int16_t a[2], b2[2];
    bool ia = false, ib = false;
    if (note->mem_foot_m > 0 && cv_project(g, rel, scale, note->mem_foot_m, half_m, ih, a, &ia) &&
        cv_project(g, rel, scale, note->mem_foot_m, -half_m, ih, b2, &ib) && ia && ib) {
      r.visible = true;
      r.line[0] = a[0];
      r.line[1] = a[1];
      r.line[2] = b2[0];
      r.line[3] = b2[1];
    }
  }
  // the words of the last decision
  m->stopping = false;
  m->verdict[0] = '\0';
  m->verdict_age_ms = 0;
  m->decision_n = 0;
  if (fresh_note || (note != nullptr && note->verdict_n > 0)) {
    m->decision_n = note->verdict_n;
    if (note->verdict_n > 0) {
      const std::int64_t age_ms = std::max<std::int64_t>(0, (now - note->verdict_t_ns) / 1000000);
      if (age_ms < 4000) {
        cv_copy_text(m->verdict, sizeof m->verdict, note->verdict);
        m->verdict_age_ms = static_cast<std::int32_t>(age_ms);
        m->stopping = true;
      }
    }
  }
  // the floor model in one line
  const int gain_pct = static_cast<int>(std::lround(bands.gain256 * 100.0 / 256.0));
  std::snprintf(m->model, sizeof m->model, "%d prototype%s, exposure gain x%d.%02d", bands.protos, bands.protos == 1 ? "" : "s", gain_pct / 100, gain_pct % 100);
}

// ---- the wire: robo_v1.proto's CameraView ----
namespace camera_view_wire {
constexpr std::uint32_t kHdrSourceTime = 1, kHdrSynced = 2, kHdrSeq = 3;
constexpr std::uint32_t kHeader = 1, kCamera = 2, kFrameNs = 3, kFrameClock = 4, kFrameSeq = 5, kImageW = 6, kImageH = 7, kPan = 8, kStatus = 9, kUsed = 10,
                        kHorizon = 11, kBlindRow = 12, kBlindRange = 13, kBandX0 = 14, kBandW = 15, kBands = 16, kBandState = 17, kBandRow = 18,
                        kBandRange = 19, kBandLateral = 20, kBandFlags = 21, kCorridorHalf = 22, kCorridorRange = 23, kCorridorLeft = 24,
                        kCorridorRight = 25, kLensAhead = 26, kStop = 27, kModel = 28, kProtos = 29, kGain = 30;
// CameraStopView
constexpr std::uint32_t kSRule = 1, kSStopRange = 2, kSRestGap = 3, kSStopLine = 4, kSFoot = 5, kSFootRange = 6, kSFootBearing = 7, kSFootBand = 8,
                        kSFootTrusted = 9, kSFootFrames = 10, kSRemembered = 11, kSStopping = 12, kSVerdict = 13, kSVerdictAge = 14;
// CameraRememberedFoot
constexpr std::uint32_t kRRange = 1, kRVisible = 2, kRLine = 3;
constexpr std::uint32_t kTimeBaseUtc = 1;
}  // namespace camera_view_wire

constexpr std::size_t kMaxCameraViewBytes = 2048;

struct CameraViewStamp {
  std::uint64_t source_time_ns = 0;  // UTC now
  bool synced = false;
  std::uint64_t seq = 0;             // per publisher, per topic, from 1
  std::uint64_t frame_ns = 0;        // UTC of the frame's exposure start
  const char* camera = "mast";
};

// Writes the CameraView for `m` into buf (cap bytes); returns its size, or 0 when it does not fit. Allocates nothing.
inline std::size_t encode_camera_view(const CameraViewMsg& m, const CameraViewStamp& st, unsigned char* buf, std::size_t cap) {
  using namespace camera_view_wire;
  pb_out::Writer w(buf, cap);
  const CameraViewBands& b = m.b;
  std::size_t mk = w.begin(kHeader);
  w.varint_field(kHdrSourceTime, st.source_time_ns);
  w.bool_field(kHdrSynced, st.synced);
  w.varint_field(kHdrSeq, st.seq);
  w.end(mk);
  std::size_t cam_len = 0;
  while (st.camera[cam_len] != '\0') ++cam_len;
  w.string_field(kCamera, st.camera, cam_len);
  w.varint_field(kFrameNs, st.frame_ns);
  w.varint_field(kFrameClock, kTimeBaseUtc);
  w.varint_field(kFrameSeq, b.seq);
  w.varint_field(kImageW, static_cast<std::uint64_t>(b.image_w));
  w.varint_field(kImageH, static_cast<std::uint64_t>(b.image_h));
  w.float_field(kPan, b.pan_rad);
  std::size_t sl = 0;
  while (b.status[sl] != '\0') ++sl;
  w.string_field(kStatus, b.status, sl);
  w.bool_field(kUsed, b.used);
  w.float_field(kHorizon, m.horizon_row);
  w.float_field(kBlindRow, m.blind_row);
  w.sint32_field(kBlindRange, m.blind_range_mm);
  w.varint_field(kBandX0, static_cast<std::uint64_t>(b.band_x0));
  w.varint_field(kBandW, static_cast<std::uint64_t>(b.band_w));
  w.varint_field(kBands, static_cast<std::uint64_t>(b.bands));
  const std::size_t nb = static_cast<std::size_t>(b.bands);
  w.bytes_field(kBandState, b.state, nb);
  std::int32_t tmp[kCvBands] = {};
  for (std::size_t i = 0; i < nb; ++i) tmp[i] = b.row[i];
  w.packed_sint32(kBandRow, tmp, nb);
  for (std::size_t i = 0; i < nb; ++i) tmp[i] = b.range_mm[i];
  w.packed_sint32(kBandRange, tmp, nb);
  for (std::size_t i = 0; i < nb; ++i) tmp[i] = b.lateral_mm[i];
  w.packed_sint32(kBandLateral, tmp, nb);
  w.bytes_field(kBandFlags, b.flags, nb);
  w.sint32_field(kCorridorHalf, m.corridor_half_mm);
  const std::size_t nc = static_cast<std::size_t>(m.corridor_n);
  std::int32_t ct[2 * kCvCorridorPoints] = {};
  for (std::size_t i = 0; i < nc; ++i) ct[i] = m.corridor_range_mm[i];
  w.packed_sint32(kCorridorRange, ct, nc);
  for (std::size_t i = 0; i < nc; ++i) {
    ct[2 * i] = m.corridor_left[i][0];
    ct[2 * i + 1] = m.corridor_left[i][1];
  }
  w.packed_sint32(kCorridorLeft, ct, 2 * nc);
  for (std::size_t i = 0; i < nc; ++i) {
    ct[2 * i] = m.corridor_right[i][0];
    ct[2 * i + 1] = m.corridor_right[i][1];
  }
  w.packed_sint32(kCorridorRight, ct, 2 * nc);
  w.sint32_field(kLensAhead, m.lens_ahead_mm);

  mk = w.begin(kStop);
  w.varint_field(kSRule, m.rule);
  w.sint32_field(kSStopRange, m.stop_range_mm);
  w.sint32_field(kSRestGap, m.rest_gap_mm);
  if (m.has_stop_line) {
    std::int32_t sl4[4] = {m.stop_line[0], m.stop_line[1], m.stop_line[2], m.stop_line[3]};
    w.packed_sint32(kSStopLine, sl4, 4);
  }
  w.bool_field(kSFoot, m.foot);
  w.sint32_field(kSFootRange, m.foot_range_mm);
  w.sint32_field(kSFootBearing, m.foot_bearing_mrad);
  w.sint32_field(kSFootBand, m.foot_band);
  w.bool_field(kSFootTrusted, m.foot_trusted);
  w.varint_field(kSFootFrames, static_cast<std::uint64_t>(m.foot_frames));
  for (int i = 0; i < m.remembered_n; ++i) {
    const CameraViewRemembered& r = m.remembered[i];
    const std::size_t rk = w.begin(kSRemembered);
    w.sint32_field(kRRange, r.range_mm);
    w.bool_field(kRVisible, r.visible);
    if (r.visible) {
      std::int32_t l4[4] = {r.line[0], r.line[1], r.line[2], r.line[3]};
      w.packed_sint32(kRLine, l4, 4);
    }
    w.end(rk);
  }
  w.bool_field(kSStopping, m.stopping);
  std::size_t vl = 0;
  while (m.verdict[vl] != '\0') ++vl;
  w.string_field(kSVerdict, m.verdict, vl);
  w.varint_field(kSVerdictAge, static_cast<std::uint64_t>(m.verdict_age_ms));
  w.end(mk);

  std::size_t ml = 0;
  while (m.model[ml] != '\0') ++ml;
  w.string_field(kModel, m.model, ml);
  w.varint_field(kProtos, static_cast<std::uint64_t>(b.protos));
  w.float_field(kGain, static_cast<float>(b.gain256) / 256.0f);
  return w.size();
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_CAMERA_VIEW_HPP
