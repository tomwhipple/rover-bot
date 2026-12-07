// pi/slam/crc32.hpp: CRC-32, the common one, in one place (the map store's records, the tile files, the saved
// map's other files and the PNG writer all use it): polynomial 0xEDB88320, reflected, initial value and final
// XOR 0xFFFFFFFF; the check value of the ASCII string "123456789" is 0xCBF43926.
//
// crc32(data, n) is the checksum of the n bytes. To checksum a stream in pieces, hand each piece the checksum of
// the ones before it: crc32(b, nb, crc32(a, na)) is the checksum of a then b (that is what the `crc` argument is,
// 0 for the start). The table is built once, on the first call (a function-local static).
#ifndef ROVER_SLAM_CRC32_HPP
#define ROVER_SLAM_CRC32_HPP

#include <cstddef>
#include <cstdint>

namespace rover {
namespace slam {

inline std::uint32_t crc32(const void* data, std::size_t n, std::uint32_t crc = 0) {
  struct Table {
    std::uint32_t v[256];
    Table() {
      for (std::uint32_t i = 0; i < 256; ++i) {
        std::uint32_t c = i;
        for (int k = 0; k < 8; ++k) c = (c & 1u) ? 0xEDB88320u ^ (c >> 1) : (c >> 1);
        v[i] = c;
      }
    }
  };
  static const Table table;
  const unsigned char* p = static_cast<const unsigned char*>(data);
  std::uint32_t c = ~crc;
  for (std::size_t k = 0; k < n; ++k) c = table.v[(c ^ p[k]) & 0xffu] ^ (c >> 8);
  return ~c;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_CRC32_HPP
