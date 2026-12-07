// pi/slam/keyframe_features_io.hpp: a few keyframes' corner features (not their pictures) in one small file, for the regression of the
// matcher on real keyframes (test_match_real.cpp, docs/2026-12-07-match-real.md): per keyframe the group it belongs to (a station),
// its pan, the picture's size and the features: x, y, the response (the screen's order) and the 32-byte descriptor. 44 bytes a feature.
// Plain C++, little-endian floats as the machines here write them, no allocation beyond the vectors.
#ifndef ROVER_SLAM_KEYFRAME_FEATURES_IO_HPP
#define ROVER_SLAM_KEYFRAME_FEATURES_IO_HPP

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

#include "keyframe.hpp"

namespace rover {
namespace slam {

struct StoredKeyframe {
  std::int32_t group = 0;  // the station it belongs to
  float pan_deg = 0;
  std::int32_t width = 648, height = 486;
  std::vector<KeyPointRec> pts;            // x, y and response are kept
  std::vector<unsigned char> desc;         // pts.size() * kDescriptorBytes
};

inline bool write_keyframe_features(const std::string& path, const std::vector<StoredKeyframe>& kfs) {
  std::FILE* f = std::fopen(path.c_str(), "wb");
  if (f == nullptr) return false;
  bool ok = std::fwrite("RKF1", 1, 4, f) == 4;
  const std::uint32_t count = static_cast<std::uint32_t>(kfs.size());
  ok = ok && std::fwrite(&count, 4, 1, f) == 1;
  for (const StoredKeyframe& k : kfs) {
    const std::uint32_t n = static_cast<std::uint32_t>(k.pts.size());
    ok = ok && std::fwrite(&k.group, 4, 1, f) == 1 && std::fwrite(&k.pan_deg, 4, 1, f) == 1 && std::fwrite(&k.width, 4, 1, f) == 1 && std::fwrite(&k.height, 4, 1, f) == 1 &&
         std::fwrite(&n, 4, 1, f) == 1;
    for (const KeyPointRec& p : k.pts) ok = ok && std::fwrite(&p.x, 4, 1, f) == 1 && std::fwrite(&p.y, 4, 1, f) == 1 && std::fwrite(&p.response, 4, 1, f) == 1;
    if (n > 0) ok = ok && std::fwrite(k.desc.data(), 1, static_cast<std::size_t>(n) * kDescriptorBytes, f) == static_cast<std::size_t>(n) * kDescriptorBytes;
  }
  return std::fclose(f) == 0 && ok;
}

// False for a missing or damaged file (nothing is left in out).
inline bool read_keyframe_features(const std::string& path, std::vector<StoredKeyframe>* out) {
  out->clear();
  std::FILE* f = std::fopen(path.c_str(), "rb");
  if (f == nullptr) return false;
  char magic[4] = {0, 0, 0, 0};
  std::uint32_t count = 0;
  bool ok = std::fread(magic, 1, 4, f) == 4 && magic[0] == 'R' && magic[1] == 'K' && magic[2] == 'F' && magic[3] == '1' && std::fread(&count, 4, 1, f) == 1 && count < 1000;
  std::vector<StoredKeyframe> v;
  for (std::uint32_t i = 0; ok && i < count; ++i) {
    StoredKeyframe k;
    std::uint32_t n = 0;
    ok = std::fread(&k.group, 4, 1, f) == 1 && std::fread(&k.pan_deg, 4, 1, f) == 1 && std::fread(&k.width, 4, 1, f) == 1 && std::fread(&k.height, 4, 1, f) == 1 &&
         std::fread(&n, 4, 1, f) == 1 && n <= 100000;
    for (std::uint32_t j = 0; ok && j < n; ++j) {
      KeyPointRec p;
      ok = std::fread(&p.x, 4, 1, f) == 1 && std::fread(&p.y, 4, 1, f) == 1 && std::fread(&p.response, 4, 1, f) == 1;
      k.pts.push_back(p);
    }
    if (ok && n > 0) {
      k.desc.resize(static_cast<std::size_t>(n) * kDescriptorBytes);
      ok = std::fread(k.desc.data(), 1, k.desc.size(), f) == k.desc.size();
    }
    v.push_back(std::move(k));
  }
  std::fclose(f);
  if (ok) *out = std::move(v);
  return ok;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_KEYFRAME_FEATURES_IO_HPP
