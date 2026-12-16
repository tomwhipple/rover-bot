// pi/slam/utf8_cut.hpp: a text cut to a number of bytes without splitting a UTF-8 character (rover-bot#164). A string field cut in the middle
// of a character is not UTF-8, and robo-control's protobuf (upb) refuses the whole message for it: the console would hear nothing from the
// mapper. Map names are the console's and may hold any character; every cut of a text that goes on the bus goes through here.
#ifndef ROVER_SLAM_UTF8_CUT_HPP
#define ROVER_SLAM_UTF8_CUT_HPP

#include <cstddef>
#include <string>

namespace rover {
namespace slam {

// How many of the `len` bytes at `s` to keep for at most `max` bytes: all of them when they fit, else `max` less the start of a character the
// cut would split (its continuation bytes are 10xxxxxx).
inline std::size_t utf8_fit(const char* s, std::size_t len, std::size_t max) {
  if (len <= max) return len;
  std::size_t n = max;
  while (n > 0 && (static_cast<unsigned char>(s[n]) & 0xc0) == 0x80) --n;
  return n;
}

inline std::string utf8_cut(const std::string& s, std::size_t max) { return s.substr(0, utf8_fit(s.data(), s.size(), max)); }

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_UTF8_CUT_HPP
