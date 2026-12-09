// pi/slam/tof_record.hpp: a time-of-flight frame (tof_frame.hpp) as a recorded event (messages.hpp kEvTof), and back. Little-endian, fixed:
//   u8 side, 7 zero bytes, then for the side x side zones in row order: u16 range_mm[n], u16 sigma_mm[n], u8 status[n], u8 valid[n].
// 8 x 8 is 8 + 64 * 6 = 392 bytes (4 x 4: 104), under the bus ring's 1024. The event's boot_ns is the frame's.
#ifndef ROVER_SLAM_TOF_RECORD_HPP
#define ROVER_SLAM_TOF_RECORD_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "messages.hpp"
#include "tof_frame.hpp"

namespace rover {
namespace slam {

// Gets every time-of-flight frame a recording holds (the replay's way in: replay.hpp ReplayOptions::tof_tap): the mapper's feed.
class TofTap {
 public:
  virtual ~TofTap() = default;
  virtual void on_tof(const TofFrame& f) = 0;
};

constexpr std::size_t kTofRecordMax = 8 + TofFrame::kMaxSide * TofFrame::kMaxSide * 6;

inline std::size_t encode_tof(const TofFrame& f, unsigned char* out) {
  const std::size_t n = static_cast<std::size_t>(f.side) * f.side;
  std::memset(out, 0, 8);
  out[0] = f.side;
  unsigned char* p = out + 8;
  for (std::size_t k = 0; k < n; ++k, p += 2) wire::put16(p, f.range_mm[k]);
  for (std::size_t k = 0; k < n; ++k, p += 2) wire::put16(p, f.sigma_mm[k]);
  for (std::size_t k = 0; k < n; ++k) *p++ = f.status[k];
  for (std::size_t k = 0; k < n; ++k) *p++ = f.valid[k];
  return static_cast<std::size_t>(p - out);
}

// False when the payload is not the size its side says.
inline bool decode_tof(std::int64_t t_ns, const unsigned char* in, std::size_t len, TofFrame* f) {
  if (len < 8 || (in[0] != 4 && in[0] != 8)) return false;
  const std::size_t n = static_cast<std::size_t>(in[0]) * in[0];
  if (len != 8 + n * 6) return false;
  *f = TofFrame();
  f->boot_ns = static_cast<std::uint64_t>(t_ns);
  f->side = in[0];
  const unsigned char* p = in + 8;
  for (std::size_t k = 0; k < n; ++k, p += 2) f->range_mm[k] = wire::get16(p);
  for (std::size_t k = 0; k < n; ++k, p += 2) f->sigma_mm[k] = wire::get16(p);
  for (std::size_t k = 0; k < n; ++k) f->status[k] = *p++;
  for (std::size_t k = 0; k < n; ++k) f->valid[k] = *p++;
  return true;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TOF_RECORD_HPP
