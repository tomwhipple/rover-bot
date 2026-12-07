// pi/slam/places.hpp: the named places on the rover's map ("dock", "kitchen door"), so the rover can be
// sent to one. The list is fixed (kMax places); every place has an id that is never reused within one
// Places object, a position in the map frame, an optional heading and a name that is found without
// regard to ASCII case. The list is saved and loaded as text: the first line is exactly "places 1\n",
// then one "<id> <x> <y> <h> <name>\n" line per place in order of increasing id. A pure library: no
// file I/O, no threads, no dependence on any other header of this repository, and no allocation except
// in to_text() and from_text(). Only the C++ standard library and the POSIX locale calls (so the text means
// the same in any locale).
//
// Where the brief is silent or its literal reading would lose data, this header chooses:
//   * Numbers are written and read in the C locale whatever the process's locale is (a comma locale would
//     print "1,5000" and refuse the decimal point).
//   * The next id is kept in 64 bits: after id 4294967295 is handed out, add() returns 0 and changes nothing
//     (it never wraps to 0 or reuses an id).
//   * at(i) with i >= size() returns an entry with id 0 and nothing else set, never memory outside the list.
//   * x and y are stored as given and printed to 0.0001 m, the heading to 0.00001 rad; a value printed at a
//     limit (999.99996 prints "1000.0000", a heading just under pi prints "3.14159") still loads, so a saved
//     list always loads again.
//   * from_text takes what strtod reads entirely and finitely, as the brief says: "1e3", ".5", "5." and hex
//     floats are accepted, "+1" (not led by a digit, '-' or '.'), "inf", "nan" and a field with a NUL are not.
#ifndef ROVER_SLAM_PLACES_HPP
#define ROVER_SLAM_PLACES_HPP

#include <locale.h>  // newlocale, uselocale, strtod_l (POSIX.1-2008; glibc on the Pi and here)

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

namespace rover {
namespace slam {

struct Place {
  std::uint32_t id = 0;        // 1, 2, 3, ... never reused within one Places object; 0 = none
  double x = 0, y = 0;         // metres, map frame
  double heading = 0;          // radians, always stored in (-pi, pi]
  bool has_heading = false;    // false: any heading will do there (heading is then stored as 0)
  char name[33] = {0};         // 1..32 bytes and a terminating 0
};

class Places {
 public:
  static constexpr std::size_t kMax = 64;
  static constexpr std::size_t kMaxName = 32;
  static constexpr double kMaxCoord_m = 1000.0;

  // A valid name: 1..32 bytes; every byte is printable ASCII 0x21..0x7E or a space 0x20; the first and
  // the last byte are not spaces; no two spaces in a row. A null pointer is not a valid name.
  static bool valid_name(const char* s, std::size_t len) {
    if (s == nullptr || len == 0 || len > kMaxName) return false;
    for (std::size_t i = 0; i < len; ++i) {
      const unsigned char c = static_cast<unsigned char>(s[i]);
      if (c < 0x20 || c > 0x7E) return false;
      if (c == ' ' && (i == 0 || static_cast<unsigned char>(s[i - 1]) == ' ')) return false;
    }
    return static_cast<unsigned char>(s[len - 1]) != ' ';
  }

  // Names are compared without regard to ASCII case ('A'..'Z' equal 'a'..'z'; nothing else is folded).
  static bool same_name(const char* a, std::size_t alen, const char* b, std::size_t blen) {
    if (a == nullptr || b == nullptr || alen != blen) return false;
    for (std::size_t i = 0; i < alen; ++i) {
      unsigned char ca = static_cast<unsigned char>(a[i]);
      unsigned char cb = static_cast<unsigned char>(b[i]);
      if (ca >= 'A' && ca <= 'Z') ca = static_cast<unsigned char>(ca + 32);
      if (cb >= 'A' && cb <= 'Z') cb = static_cast<unsigned char>(cb + 32);
      if (ca != cb) return false;
    }
    return true;
  }

  std::uint32_t add(const char* name, std::size_t len, double x, double y, bool has_heading,
                    double heading_rad) {
    if (n_ >= kMax || next_ > 4294967295ULL) return 0;
    if (!valid_name(name, len)) return 0;
    if (find(name, len) != nullptr) return 0;
    if (!std::isfinite(x) || !std::isfinite(y) || std::fabs(x) > kMaxCoord_m ||
        std::fabs(y) > kMaxCoord_m)
      return 0;
    double h = 0;
    if (has_heading) {
      if (!std::isfinite(heading_rad) || std::fabs(heading_rad) > 1000.0) return 0;
      h = wrap_heading(heading_rad);
    }
    Place p;
    p.id = static_cast<std::uint32_t>(next_);
    p.x = x;
    p.y = y;
    p.heading = h;
    p.has_heading = has_heading;
    std::memcpy(p.name, name, len);
    p.name[len] = '\0';
    places_[n_++] = p;
    next_ = static_cast<std::uint64_t>(p.id) + 1;  // 64 bits: the id after 4294967295 must not wrap
    ++revision_;
    return p.id;
  }

  // Each returns false and changes nothing on an unknown id or on a value add() would refuse.
  // rename() to the place's own name in a different case is allowed (it changes the stored case); to
  // another place's name is refused.
  bool rename(std::uint32_t id, const char* name, std::size_t len) {
    const std::size_t idx = index_of(id);
    if (idx == kNone || !valid_name(name, len)) return false;
    for (std::size_t i = 0; i < n_; ++i) {
      if (i == idx) continue;
      if (same_name(places_[i].name, std::strlen(places_[i].name), name, len)) return false;
    }
    std::memcpy(places_[idx].name, name, len);
    places_[idx].name[len] = '\0';
    ++revision_;
    return true;
  }

  bool move(std::uint32_t id, double x, double y, bool has_heading, double heading_rad) {
    const std::size_t idx = index_of(id);
    if (idx == kNone) return false;
    if (!std::isfinite(x) || !std::isfinite(y) || std::fabs(x) > kMaxCoord_m ||
        std::fabs(y) > kMaxCoord_m)
      return false;
    double h = 0;
    if (has_heading) {
      if (!std::isfinite(heading_rad) || std::fabs(heading_rad) > 1000.0) return false;
      h = wrap_heading(heading_rad);
    }
    Place& p = places_[idx];
    p.x = x;
    p.y = y;
    p.heading = h;
    p.has_heading = has_heading;
    ++revision_;
    return true;
  }

  bool remove(std::uint32_t id) {
    const std::size_t idx = index_of(id);
    if (idx == kNone) return false;
    for (std::size_t i = idx + 1; i < n_; ++i) places_[i - 1] = places_[i];
    --n_;
    ++revision_;
    return true;
  }

  void clear() {  // ids are still not reused afterwards
    if (n_ == 0) return;
    n_ = 0;
    ++revision_;
  }

  // The place nearest to (x, y) by straight distance, no farther than max_m; ties go to the lower id.
  // nullptr when the list is empty, none is within max_m, or x, y or max_m is not finite or max_m < 0.
  const Place* nearest(double x, double y, double max_m) const {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(max_m) || max_m < 0) return nullptr;
    const Place* best = nullptr;
    double best_d = 0;
    for (std::size_t i = 0; i < n_; ++i) {
      const double d = std::hypot(places_[i].x - x, places_[i].y - y);
      if (d <= max_m && (best == nullptr || d < best_d)) {
        best = &places_[i];
        best_d = d;
      }
    }
    return best;  // the array is in order of increasing id, so a strict < keeps the lower id on a tie
  }

  std::uint64_t revision() const { return revision_; }

  // Text form. First line exactly "places 1\n", then one line per place in order of increasing id:
  // "<id> <x> <y> <h> <name>\n"; x and y by "%.4f", <h> "-" or the heading by "%.5f", the name the rest
  // of the line after the single space that follows <h>.
  std::string to_text() const {
    std::string out = "places 1\n";
    char buf[160];
    const locale_t c = c_locale();
    const locale_t was = c ? uselocale(c) : static_cast<locale_t>(nullptr);
    for (std::size_t i = 0; i < n_; ++i) {
      const Place& p = places_[i];
      int k = std::snprintf(buf, sizeof buf, "%u %.4f %.4f ", static_cast<unsigned>(p.id), p.x, p.y);
      if (p.has_heading) {
        k += std::snprintf(buf + k, sizeof buf - static_cast<std::size_t>(k), "%.5f ", p.heading);
      } else {
        k += std::snprintf(buf + k, sizeof buf - static_cast<std::size_t>(k), "- ");
      }
      out.append(buf, static_cast<std::size_t>(k));
      out.append(p.name);
      out += '\n';
    }
    if (c) uselocale(was);
    return out;
  }

  // Replaces the list with the text's, all or nothing: on any fault the object is left exactly as it
  // was (list, next id, revision).
  bool from_text(const std::string& text) {
    if (text.find('\r') != std::string::npos) return false;
    static const char kHead[] = "places 1\n";
    const std::size_t hl = 9;
    if (text.size() < hl || text.compare(0, hl, kHead, hl) != 0) return false;
    Place parsed[kMax];
    std::size_t np = 0;
    std::uint64_t prev_id = 0;
    std::size_t pos = hl;
    while (pos < text.size()) {
      const std::size_t nl = text.find('\n', pos);
      if (nl == std::string::npos) return false;  // a last line without its "\n"
      if (nl == pos) return false;                // an empty line
      if (np >= kMax) return false;               // more than kMax places
      // Split the line into five fields: the first four are not empty and separated by single spaces,
      // the name is the rest of the line after the single space that follows <h>.
      std::size_t f[5], e[5];
      std::size_t q = pos;
      bool ok = true;
      for (int k = 0; k < 4; ++k) {
        f[k] = q;
        std::size_t z = q;
        while (z < nl && text[z] != ' ') ++z;
        if (z == q || z >= nl) { ok = false; break; }  // an empty field, or fewer than five fields
        e[k] = z;
        q = z + 1;
        if (q >= nl || text[q] == ' ') { ok = false; break; }  // nothing after the space, or two spaces
      }
      if (!ok) return false;
      f[4] = q;
      e[4] = nl;
      // Field 1: the id, a decimal integer 1..4294967295: digits only, no sign, no leading zero.
      std::uint64_t id = 0;
      if (e[0] - f[0] > 10U) return false;
      for (std::size_t i = f[0]; i < e[0]; ++i) {
        const char c = text[i];
        if (c < '0' || c > '9') return false;
        id = id * 10 + static_cast<std::uint64_t>(c - '0');
      }
      if (id < 1 || id > 4294967295ULL || text[f[0]] == '0') return false;
      if (id <= prev_id) return false;  // ids strictly increasing from line to line
      // Fields 2 and 3: x and y, numbers add() would accept.
      double v[2];
      for (int k = 1; k <= 2; ++k) {
        if (!parse_number(text, f[k], e[k], &v[k - 1])) return false;
        if (std::fabs(v[k - 1]) > kMaxCoord_m) return false;
      }
      // Field 4: the heading, "-" or a number add() would accept.
      double h = 0;
      bool has_h = true;
      if (e[3] - f[3] == 1 && text[f[3]] == '-') {
        has_h = false;
      } else {
        if (!parse_number(text, f[3], e[3], &h)) return false;
        if (std::fabs(h) > 1000.0) return false;
        h = wrap_heading(h);
      }
      // Field 5: the name, valid and not a repeat of an earlier line's name.
      const std::size_t nb = f[4];
      const std::size_t nlen = e[4] - nb;
      if (!valid_name(text.data() + nb, nlen)) return false;
      for (std::size_t i = 0; i < np; ++i)
        if (same_name(parsed[i].name, std::strlen(parsed[i].name), text.data() + nb, nlen))
          return false;
      Place p;
      p.id = static_cast<std::uint32_t>(id);
      p.x = v[0];
      p.y = v[1];
      p.heading = h;
      p.has_heading = has_h;
      std::memcpy(p.name, text.data() + nb, nlen);
      p.name[nlen] = '\0';
      parsed[np++] = p;
      prev_id = id;
      pos = nl + 1;
    }
    // All good: replace the list. The next id add() hands out is 1 + the larger of the highest id in
    // the text and the highest id this object ever handed out or loaded before.
    const std::uint64_t text_max = np == 0 ? 0 : static_cast<std::uint64_t>(parsed[np - 1].id);
    const std::uint64_t had_max = next_ - 1;
    next_ = (text_max > had_max ? text_max : had_max) + 1;
    for (std::size_t i = 0; i < np; ++i) places_[i] = parsed[i];
    n_ = np;
    ++revision_;
    return true;
  }

  std::size_t size() const { return n_; }
  const Place& at(std::size_t i) const { return (i < n_ && i < kMax) ? places_[i] : none_; }  // kMax: for cppcheck
  const Place* find(const char* name, std::size_t len) const {
    if (!valid_name(name, len)) return nullptr;
    for (std::size_t i = 0; i < n_; ++i)
      if (same_name(places_[i].name, std::strlen(places_[i].name), name, len)) return &places_[i];
    return nullptr;
  }
  const Place* by_id(std::uint32_t id) const {
    for (std::size_t i = 0; i < n_; ++i)
      if (places_[i].id == id) return &places_[i];
    return nullptr;
  }

 private:
  static constexpr std::size_t kNone = static_cast<std::size_t>(-1);
  static constexpr double kPi = 3.14159265358979323846;

  // Wraps a heading into (-pi, pi]: pi stays pi, -pi becomes pi.
  static double wrap_heading(double h) {
    double w = std::remainder(h, 2.0 * kPi);
    if (w <= -kPi) w = kPi;
    return w;
  }

  // The "C" locale, made once (the first call is in to_text or from_text, which may allocate). 0 when the
  // system cannot make it: the callers then fall back on the process's locale.
  static locale_t c_locale() {
    static const locale_t loc = newlocale(LC_ALL_MASK, "C", static_cast<locale_t>(nullptr));
    return loc;
  }

  // A text field that must be a number: it begins with a digit, '-' or '.', strtod consumes it
  // entirely, and the value is finite.
  static bool parse_number(const std::string& s, std::size_t b, std::size_t e, double* out) {
    if (e <= b) return false;
    const char c0 = s[b];
    if (!((c0 >= '0' && c0 <= '9') || c0 == '-' || c0 == '.')) return false;
    const std::string fs = s.substr(b, e - b);
    char* end = nullptr;
    const locale_t loc = c_locale();
    const double v = loc ? strtod_l(fs.c_str(), &end, loc) : std::strtod(fs.c_str(), &end);
    if (end != fs.c_str() + fs.size()) return false;
    if (!std::isfinite(v)) return false;
    *out = v;
    return true;
  }

  std::size_t index_of(std::uint32_t id) const {
    for (std::size_t i = 0; i < n_; ++i)
      if (places_[i].id == id) return i;
    return kNone;
  }

  Place places_[kMax];
  Place none_;  // what at() gives when i >= size()
  std::size_t n_ = 0;
  std::uint64_t next_ = 1;  // the id add() hands out next: 1 + the highest id ever handed out or loaded
  std::uint64_t revision_ = 0;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_PLACES_HPP