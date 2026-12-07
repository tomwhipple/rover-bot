// pi/slam/tj_decoder.cpp: see tj_decoder.hpp.
#include "tj_decoder.hpp"

#include <turbojpeg.h>

namespace rover {
namespace slam {

TjDecoder::TjDecoder() : handle_(tjInitDecompress()) {}

TjDecoder::~TjDecoder() {
  if (handle_ != nullptr) tjDestroy(handle_);
}

const char* TjDecoder::last_error() const { return handle_ != nullptr ? tjGetErrorStr2(handle_) : "tjInitDecompress failed"; }

bool TjDecoder::decode_half_grey(const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap,
                                 int* width, int* height) {
  return decode(2, jpeg, n, out, cap, width, height);
}

bool TjDecoder::decode_full_grey(const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap,
                                 int* width, int* height) {
  return decode(1, jpeg, n, out, cap, width, height);
}

bool TjDecoder::decode_half_rgb(const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap,
                                int* width, int* height) {
  return decode(2, jpeg, n, out, cap, width, height, true);
}

bool TjDecoder::decode(int denom, const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap,
                       int* width, int* height, bool rgb) {
  if (handle_ == nullptr || n == 0) return false;
  int w = 0, h = 0, subsamp = 0, colorspace = 0;
  if (tjDecompressHeader3(handle_, jpeg, static_cast<unsigned long>(n), &w, &h, &subsamp, &colorspace) != 0) {
    return false;
  }
  if (w <= 0 || h <= 0) return false;
  const tjscalingfactor scale = {1, denom};
  const int ow = TJSCALED(w, scale);
  const int oh = TJSCALED(h, scale);
  const std::size_t comps = rgb ? 3 : 1;
  if (static_cast<std::size_t>(ow) * static_cast<std::size_t>(oh) * comps > cap) return false;
  // RGB: the fast integer DCT and the plain chroma upsampling, the same two settings as the host's libjpeg decoder
  // (jpeg_decoder.hpp: JDCT_IFAST, do_fancy_upsampling = FALSE).
  const int flags = rgb ? (TJFLAG_FASTDCT | TJFLAG_FASTUPSAMPLE) : TJFLAG_FASTDCT;
  if (tjDecompress2(handle_, jpeg, static_cast<unsigned long>(n), out, ow, 0, oh, rgb ? TJPF_RGB : TJPF_GRAY, flags) != 0) {
    return false;
  }
  *width = ow;
  *height = oh;
  return true;
}

}  // namespace slam
}  // namespace rover
