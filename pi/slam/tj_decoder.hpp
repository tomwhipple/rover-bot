// pi/slam/tj_decoder.hpp: the JPEG decode with libturbojpeg (its NEON code on the Pi), straight to a
// half-size grey image: the DCT is scaled by 1/2 and only luma is decoded, so a 648 x 486 frame comes
// out as 324 x 243 bytes in 1.2 ms on the Pi (docs/2026-12-04-slam-measurements.md). Compiled where
// turbojpeg.h exists (the cross-build, the Pi); everything else uses the GreyDecoder interface.
//
// The decoder's own code allocates nothing; libjpeg-turbo takes its per-image working memory from
// malloc and gives it back at the end of every call, which glibc serves from its arena without a
// system call once warm. test_tj_decoder (run on the Pi) measures that the arena does not grow.
#ifndef ROVER_SLAM_TJ_DECODER_HPP
#define ROVER_SLAM_TJ_DECODER_HPP

#include "frame_source.hpp"

namespace rover {
namespace slam {

class TjDecoder : public GreyDecoder {
 public:
  TjDecoder();
  ~TjDecoder() override;
  TjDecoder(const TjDecoder&) = delete;
  TjDecoder& operator=(const TjDecoder&) = delete;

  // False if the library could not be initialised.
  bool ok() const { return handle_ != nullptr; }

  bool decode_half_grey(const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap,
                        int* width, int* height) override;
  // Full size, luma only (the keyframes' corner features, at stations).
  bool decode_full_grey(const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap,
                        int* width, int* height) override;

  // Half size, RGB (the camera's floor, a few frames a second).
  bool decode_half_rgb(const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap, int* width,
                       int* height) override;

  // libjpeg-turbo's message for the last failure.
  const char* last_error() const;

 private:
  bool decode(int denom, const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap, int* width,
              int* height, bool rgb = false);
  void* handle_ = nullptr;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_TJ_DECODER_HPP
