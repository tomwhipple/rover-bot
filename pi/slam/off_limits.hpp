// pi/slam/off_limits.hpp: the rectangles the rover must not drive over (a rug's fringe, a cable run). A pure
// library: the list of rectangles, the "is this point / this straight path too close to one" questions, the
// map cells a rectangle covers, and the text form the operator's save and load use. No file I/O, no threads,
// no dependence on any other header of the repository; only the C++ standard library and the POSIX locale
// calls (so the text means the same in any locale). Nothing allocates except to_text() and from_text();
// nothing throws.
//
// Where the brief left a choice, the unit refuses, changes nothing, and never calls a place clear when it
// might not be:
//   * The text keeps four decimals, so add() keeps every coordinate rounded to 0.0001 m (a list that add()
//     built must load again from its own text, bit for bit; before this a rectangle 0.0200 m wide could be
//     written as 0.0199 wide and then refused by from_text, losing the whole saved list). Each side is
//     compared with kMinSide_m in whole units of 0.0001 m, so 0.10 to 0.12 is a side of exactly 0.02.
//   * When the next id would not fit in 32 bits, add() returns 0 and changes nothing (ids are never reused,
//     and never wrap to 0). A from_text that loads id 4294967295 uses the last id up.
//   * from_text refuses an id with a leading zero ("007": to_text never writes one), a number field that
//     starts with white space (strtod would skip it), holds a NUL, or that strtod reports as out of range
//     (overflow, or underflow to a guess); "+1", "1e3", ".5" and hex floats are numbers strtod reads whole,
//     so they are accepted. Numbers are read and written in the C locale whatever the process's locale is.
//   * for_each_cell calls nothing for a rectangle with a non-finite coordinate or one beyond kMaxCoord_m (a
//     rectangle the list could not hold), so the cell index never leaves int.
//   * at(i) with i >= size() returns a rectangle with id 0 instead of reading outside the list.
#ifndef ROVER_SLAM_OFF_LIMITS_HPP
#define ROVER_SLAM_OFF_LIMITS_HPP

#include <locale.h>  // newlocale, uselocale, strtod_l (POSIX.1-2008; glibc on the Pi and here)

#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

namespace rover {
namespace slam {

// One forbidden rectangle, axis-aligned in the map frame, metres; always x0 <= x1 and y0 <= y1.
struct OffRect {
  std::uint32_t id = 0;  // 1, 2, 3, ... never reused within one OffLimits object, 0 = none
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
};

// The list of rectangles: at most kMax, held in a fixed array (nothing allocates). A point's distance to a
// rectangle is the clamped dx, dy and their hypotenuse; a segment's is 0 when Liang-Barsky clipping says the
// segment touches the rectangle, and otherwise the smallest of the two endpoints' distances and the four
// corners' distances to the segment.
class OffLimits {
 public:
  static constexpr std::size_t kMax = 64;        // rectangles held at most
  static constexpr double kMinSide_m = 0.02;     // a rectangle's shorter side is at least this
  static constexpr double kMaxCoord_m = 1000.0;  // every coordinate has |value| <= this

  // Adds the rectangle with opposite corners (xa, ya) and (xb, yb), given in any order, each coordinate
  // rounded to 0.0001 m. Returns its id, or 0 and changes nothing when: the list is full; any value is not
  // finite; any |value| > kMaxCoord_m; either side (after the rounding) is shorter than kMinSide_m, a side
  // of exactly 0.02 being accepted; or no id is left (4294967295 was handed out or loaded).
  std::uint32_t add(double xa, double ya, double xb, double yb) {
    if (n_ >= kMax || next_id_ > kLastId) return 0;
    OffRect r;
    if (!make_rect(xa, ya, xb, yb, &r)) return 0;
    r.id = static_cast<std::uint32_t>(next_id_++);
    rects_[n_++] = r;
    ++revision_;
    return r.id;
  }

  // Removes the rectangle with that id; false when no rectangle has it (0 never matches).
  bool remove(std::uint32_t id) {
    if (id == 0) return false;
    for (std::size_t i = 0; i < n_; ++i) {
      if (rects_[i].id == id) {
        erase_at(i);
        return true;
      }
    }
    return false;
  }

  // Removes the rectangle with the HIGHEST id still held; false when the list is empty.
  bool undo() {
    if (n_ == 0) return false;
    std::size_t best = 0;
    for (std::size_t i = 1; i < n_; ++i) {
      if (rects_[i].id > rects_[best].id) best = i;
    }
    erase_at(best);
    return true;
  }

  // Removes all; the ids are still not reused afterwards.
  void clear() {
    if (n_ == 0) return;
    n_ = 0;
    ++revision_;
  }

  std::size_t size() const { return n_; }
  // The i-th rectangle, i < size(), in order of increasing id; a rectangle with id 0 for any other i.
  const OffRect& at(std::size_t i) const {
    static const OffRect none;
    return i < n_ ? rects_[i] : none;
  }
  // 0 at first; +1 for every call that changed the list (a clear() of an empty list, a failed
  // add/remove/undo and a failed from_text do not count; a successful from_text counts once).
  std::uint64_t revision() const { return revision_; }

  // True when the distance from (x, y) to the nearest rectangle is <= margin_m (inside a rectangle the
  // distance is 0). margin_m < 0 or not finite is treated as 0. A non-finite point returns false. An
  // empty list returns false.
  bool near(double x, double y, double margin_m) const {
    if (!std::isfinite(x) || !std::isfinite(y)) return false;
    const double margin = clean_margin(margin_m);
    for (std::size_t i = 0; i < n_; ++i) {
      if (point_rect_dist(x, y, rects_[i]) <= margin) return true;
    }
    return false;
  }

  // True when some point of the straight segment from (xa, ya) to (xb, yb) is within margin_m of some
  // rectangle. Same rule for margin_m. Any non-finite coordinate returns false. A zero-length segment is
  // the point.
  bool segment_near(double xa, double ya, double xb, double yb, double margin_m) const {
    if (!std::isfinite(xa) || !std::isfinite(ya) || !std::isfinite(xb) || !std::isfinite(yb)) return false;
    const double margin = clean_margin(margin_m);
    // A segment may have coordinates up to DBL_MAX: its direction (xb - xa), the squares and the dot products
    // would overflow to infinity, a far corner would look "far" even for a huge margin, and the clipping
    // would run on junk. Beyond 2^200 the whole problem (segment, rectangle, margin) is multiplied by one
    // power of two that brings its largest coordinate to 2^200. That is exact, and distances scale with it.
    const double big = std::fmax(std::fmax(std::fabs(xa), std::fabs(ya)), std::fmax(std::fabs(xb), std::fabs(yb)));
    int shift = 0;
    if (big > 0x1p200) shift = std::ilogb(big) - 200;
    const double m = shift ? std::ldexp(margin, -shift) : margin;
    for (std::size_t i = 0; i < n_; ++i) {
      OffRect r = rects_[i];
      if (shift) {
        r.x0 = std::ldexp(r.x0, -shift);
        r.y0 = std::ldexp(r.y0, -shift);
        r.x1 = std::ldexp(r.x1, -shift);
        r.y1 = std::ldexp(r.y1, -shift);
      }
      const double d = shift ? segment_rect_dist(std::ldexp(xa, -shift), std::ldexp(ya, -shift),
                                                 std::ldexp(xb, -shift), std::ldexp(yb, -shift), r)
                             : segment_rect_dist(xa, ya, xb, yb, r);
      if (d <= m) return true;
    }
    return false;
  }

  // The text form: the first line is exactly "offlimits 1\n", then one line per rectangle in order of
  // increasing id, "<id> <x0> <y0> <x1> <y1>\n" with the four numbers printed by "%.4f" (a decimal point in
  // every locale). An empty list is just the first line.
  std::string to_text() const {
    std::string s = "offlimits 1\n";
    char buf[128];
    const locale_t c = c_locale();
    const locale_t was = c ? uselocale(c) : static_cast<locale_t>(nullptr);
    for (std::size_t i = 0; i < n_; ++i) {
      const int k = std::snprintf(buf, sizeof(buf), "%u %.4f %.4f %.4f %.4f\n", static_cast<unsigned>(rects_[i].id),
                                  rects_[i].x0, rects_[i].y0, rects_[i].x1, rects_[i].y1);
      if (k > 0 && static_cast<std::size_t>(k) < sizeof(buf)) s.append(buf, static_cast<std::size_t>(k));
    }
    if (c) uselocale(was);
    return s;
  }

  // Replaces the list with the text's, all or nothing: on ANY fault returns false and leaves the object
  // exactly as it was (list, next id, revision). Faults: the first line not exactly "offlimits 1\n"; a
  // line that is not exactly five fields separated by single spaces (no leading or trailing spaces, no
  // empty fields); an id that is not a decimal integer 1..4294967295 (digits only, no sign, no leading
  // zero); ids not strictly increasing from line to line; a number that strtod does not consume entirely,
  // that starts with white space, holds a NUL, is out of range, or is not finite; a rectangle that add()
  // would refuse (x0 > x1 or y0 > y1 is also a fault here: the text must already be in order); more than
  // kMax rectangles; a last line without its "\n" (the text must end with "\n"); an empty line anywhere.
  // "\r" is not accepted. After a success the next id handed out by add() is 1 + the larger of (the highest
  // id in the text) and (the highest id this object ever handed out or loaded before); rectangles keep the
  // ids from the text; the coordinates are rounded to 0.0001 m as add() does.
  bool from_text(const std::string& text) {
    static const char kHeader[] = "offlimits 1\n";
    const std::size_t hlen = sizeof(kHeader) - 1;
    if (text.size() < hlen || text.compare(0, hlen, kHeader) != 0) return false;
    OffRect tmp[kMax];
    std::size_t n = 0;
    std::uint64_t high = 0;
    std::size_t pos = hlen;
    while (pos < text.size()) {
      const std::size_t nl = text.find('\n', pos);
      if (nl == std::string::npos) return false;  // a last line without its "\n"
      if (n >= kMax) return false;                // more than kMax rectangles
      OffRect r;
      if (!parse_line(text.substr(pos, nl - pos), &r)) return false;
      pos = nl + 1;
      if (r.id <= high) return false;  // ids strictly increasing from line to line
      high = r.id;
      tmp[n++] = r;
    }
    // Nothing can fail from here on: replace the list.
    for (std::size_t i = 0; i < n; ++i) rects_[i] = tmp[i];
    n_ = n;
    if (high + 1 > next_id_) next_id_ = high + 1;
    ++revision_;
    return true;
  }

  // Calls f(cx, cy) (two ints) once for every cell whose CENTRE lies inside the rectangle (closed: on the
  // edge counts), row by row with cy increasing, cx increasing within a row. Cell (cx, cy) covers
  // [cx*cell_m, (cx+1)*cell_m) in x and the same in y; its centre is ((cx + 0.5) * cell_m,
  // (cy + 0.5) * cell_m). Returns the number of calls. Returns 0 and calls nothing when cell_m is not
  // finite or < 0.001, or when the rectangle has a non-finite coordinate or one beyond kMaxCoord_m. The
  // first cx is ceil(x0 / cell_m - 0.5) and the last is floor(x1 / cell_m - 0.5), likewise for cy, both
  // computed in double. With |coordinate| <= 1000 and cell_m >= 0.001 every index is within +-1000001, so
  // the conversion to int cannot overflow. (A big rectangle on a fine grid is many calls: that is the
  // caller's choice; the count is a size_t.)
  template <typename F>
  static std::size_t for_each_cell(const OffRect& r, double cell_m, F&& f) {
    int cx0 = 0, cx1 = 0, cy0 = 0, cy1 = 0;
    if (!cell_range(r, cell_m, &cx0, &cx1, &cy0, &cy1)) return 0;
    std::size_t n = 0;
    for (int cy = cy0; cy <= cy1; ++cy) {
      for (int cx = cx0; cx <= cx1; ++cx) {
        f(cx, cy);
        ++n;
      }
    }
    return n;
  }

  // The cells for_each_cell visits, as ranges (both ends included): false when it visits none. For a caller that wants only a part
  // of them (the map's off_limits layer, tile by tile) without stepping through the rest.
  static bool cell_range(const OffRect& r, double cell_m, int* cx0, int* cx1, int* cy0, int* cy1) {
    if (!std::isfinite(cell_m) || cell_m < 0.001) return false;
    // Written so that a NaN fails the test.
    if (!(std::fabs(r.x0) <= kMaxCoord_m && std::fabs(r.y0) <= kMaxCoord_m && std::fabs(r.x1) <= kMaxCoord_m &&
          std::fabs(r.y1) <= kMaxCoord_m))
      return false;
    const double fx = std::ceil(r.x0 / cell_m - 0.5), lx = std::floor(r.x1 / cell_m - 0.5);
    const double fy = std::ceil(r.y0 / cell_m - 0.5), ly = std::floor(r.y1 / cell_m - 0.5);
    if (fx > lx || fy > ly) return false;
    *cx0 = static_cast<int>(fx);
    *cx1 = static_cast<int>(lx);
    *cy0 = static_cast<int>(fy);
    *cy1 = static_cast<int>(ly);
    return true;
  }

 private:
  static constexpr std::uint64_t kLastId = 4294967295ULL;
  static constexpr double kUnit_m = 0.0001;  // the text's resolution
  static constexpr long kMinSideUnits = 200;  // kMinSide_m in units of kUnit_m

  // A margin below 0 or not finite counts as 0.
  static double clean_margin(double margin_m) { return (std::isfinite(margin_m) && margin_m >= 0.0) ? margin_m : 0.0; }

  void erase_at(std::size_t i) {
    for (std::size_t j = i; j + 1 < n_; ++j) rects_[j] = rects_[j + 1];
    --n_;
    ++revision_;
  }

  // The rectangle add() and from_text() both keep: the coordinates checked, rounded to the text's grid, put in
  // order. False when add() must refuse it.
  static bool make_rect(double xa, double ya, double xb, double yb, OffRect* r) {
    if (!(std::fabs(xa) <= kMaxCoord_m && std::fabs(ya) <= kMaxCoord_m && std::fabs(xb) <= kMaxCoord_m &&
          std::fabs(yb) <= kMaxCoord_m))  // also false for NaN; infinity is > kMaxCoord_m
      return false;
    // |v| <= 1000: the grid index is at most 1e7, so the conversion is exact and cannot overflow.
    const long ia = std::lround(xa / kUnit_m), ja = std::lround(ya / kUnit_m);
    const long ib = std::lround(xb / kUnit_m), jb = std::lround(yb / kUnit_m);
    const long ix0 = ia < ib ? ia : ib, ix1 = ia < ib ? ib : ia;
    const long iy0 = ja < jb ? ja : jb, iy1 = ja < jb ? jb : ja;
    if (ix1 - ix0 < kMinSideUnits || iy1 - iy0 < kMinSideUnits) return false;
    // An integer over 10000 is the nearest double to the decimal the text prints; 0 stays +0.
    r->x0 = static_cast<double>(ix0) / 10000.0;
    r->y0 = static_cast<double>(iy0) / 10000.0;
    r->x1 = static_cast<double>(ix1) / 10000.0;
    r->y1 = static_cast<double>(iy1) / 10000.0;
    return true;
  }

  // The distance from (x, y) to the rectangle: dx = max(r.x0 - x, 0, x - r.x1), dy likewise, the
  // hypotenuse of the two. For a point 1e200 away dx * dx is infinity while the distance is not: then the
  // hypotenuse is taken by hypot, so a huge margin still reaches it.
  static double point_rect_dist(double x, double y, const OffRect& r) {
    double dx = r.x0 - x;
    if (x - r.x1 > dx) dx = x - r.x1;
    if (dx < 0.0) dx = 0.0;
    double dy = r.y0 - y;
    if (y - r.y1 > dy) dy = y - r.y1;
    if (dy < 0.0) dy = 0.0;
    const double d = std::sqrt(dx * dx + dy * dy);
    return std::isfinite(d) ? d : std::hypot(dx, dy);
  }

  // The distance from the point to the segment: the projection clamped to 0..1, or the distance to A
  // for a zero-length segment.
  static double point_segment_dist(double px, double py, double ax, double ay, double bx, double by) {
    const double dx = bx - ax, dy = by - ay;
    const double len2 = dx * dx + dy * dy;
    if (len2 == 0.0) return std::hypot(px - ax, py - ay);
    double t = ((px - ax) * dx + (py - ay) * dy) / len2;
    if (t < 0.0) t = 0.0;
    if (t > 1.0) t = 1.0;
    return std::hypot(px - (ax + t * dx), py - (ay + t * dy));
  }

  // The distance from the segment to the rectangle: 0 when Liang-Barsky clipping says the segment
  // touches it, otherwise the smallest of the two endpoints' distances and the four corners' distances
  // to the segment. The coordinates are within 2^200 (segment_near scales them), so nothing overflows.
  static double segment_rect_dist(double ax, double ay, double bx, double by, const OffRect& r) {
    const double dx = bx - ax, dy = by - ay;
    const double ps[4] = {-dx, dx, -dy, dy};
    const double qs[4] = {ax - r.x0, r.x1 - ax, ay - r.y0, r.y1 - ay};
    double t0 = 0.0, t1 = 1.0;
    for (int i = 0; i < 4; ++i) {
      const double p = ps[i], q = qs[i];
      if (p == 0.0) {
        if (q < 0.0) return point_min(ax, ay, bx, by, r);
        continue;
      }
      const double t = q / p;
      if (p < 0.0) {
        if (t > t1) return point_min(ax, ay, bx, by, r);
        if (t > t0) t0 = t;
      } else {
        if (t < t0) return point_min(ax, ay, bx, by, r);
        if (t < t1) t1 = t;
      }
    }
    return 0.0;
  }

  // The endpoint and corner distances of a segment that does not touch the rectangle.
  static double point_min(double ax, double ay, double bx, double by, const OffRect& r) {
    double d = point_rect_dist(ax, ay, r);
    const double db = point_rect_dist(bx, by, r);
    if (db < d) d = db;
    const double cx[4] = {r.x0, r.x1, r.x1, r.x0};
    const double cy[4] = {r.y0, r.y0, r.y1, r.y1};
    for (int i = 0; i < 4; ++i) {
      const double dc = point_segment_dist(cx[i], cy[i], ax, ay, bx, by);
      if (dc < d) d = dc;
    }
    return d;
  }

  // The "C" locale, made once (the first call is in to_text or from_text, which may allocate). 0 when the
  // system cannot make it: the callers then fall back on the process's locale.
  static locale_t c_locale() {
    static const locale_t loc = newlocale(LC_ALL_MASK, "C", static_cast<locale_t>(nullptr));
    return loc;
  }

  // One decimal integer field, digits only, 1..4294967295, no leading zero; false on any other text (a
  // sign, a point, letters, empty).
  static bool parse_id(const std::string& s, std::uint32_t* out) {
    if (s.empty() || s[0] == '0') return false;
    std::uint64_t v = 0;
    for (std::size_t i = 0; i < s.size(); ++i) {
      const char c = s[i];
      if (c < '0' || c > '9') return false;
      v = v * 10 + static_cast<std::uint64_t>(c - '0');
      if (v > kLastId) return false;
    }
    *out = static_cast<std::uint32_t>(v);
    return true;
  }

  // One number field: strtod (in the C locale) must consume it entirely, without a range error, and it must
  // be finite. strtod skips leading white space and stops at a NUL, so those are refused by hand. errno is
  // left as the caller had it.
  static bool parse_number(const std::string& s, double* out) {
    if (s.empty() || s.find('\0') != std::string::npos) return false;
    const char first = s[0];
    if (first == ' ' || (first >= '\t' && first <= '\r')) return false;
    const int saved = errno;
    errno = 0;
    const char* c = s.c_str();
    char* end = nullptr;
    const locale_t loc = c_locale();
    const double v = loc ? strtod_l(c, &end, loc) : std::strtod(c, &end);
    const bool range_error = errno == ERANGE;
    errno = saved;
    if (end != c + s.size() || range_error || !std::isfinite(v)) return false;
    *out = v;
    return true;
  }

  // One line of the text: exactly five fields separated by single spaces, no leading or trailing
  // spaces, no empty fields. The rectangle must be one add() would accept, with x0 <= x1 and y0 <= y1
  // already in the text.
  static bool parse_line(const std::string& line, OffRect* r) {
    std::string field[5];
    std::size_t p = 0;
    for (int i = 0; i < 5; ++i) {
      const std::size_t stop = line.find(' ', p);
      if (i < 4 && stop == std::string::npos) return false;  // fewer than five fields
      if (i == 4 && stop != std::string::npos) return false;  // more than five fields
      field[i] = line.substr(p, stop == std::string::npos ? std::string::npos : stop - p);
      if (field[i].empty()) return false;  // an empty line, a leading, trailing or doubled space
      p = stop + 1;
    }
    std::uint32_t id = 0;
    double v[4];
    if (!parse_id(field[0], &id)) return false;
    for (int i = 0; i < 4; ++i) {
      if (!parse_number(field[1 + i], &v[i])) return false;
    }
    if (v[0] > v[2] || v[1] > v[3]) return false;  // the text must already be in order
    if (!make_rect(v[0], v[1], v[2], v[3], r)) return false;
    r->id = id;
    return true;
  }

  OffRect rects_[kMax];
  std::size_t n_ = 0;
  std::uint64_t next_id_ = 1;
  std::uint64_t revision_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_OFF_LIMITS_HPP
