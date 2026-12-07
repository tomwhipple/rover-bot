// pi/slam/jpeg_decoder.hpp: the JPEG to half-size grey decode through libjpeg's own API (jpeglib.h),
// for machines that have libjpeg-turbo's library and header but not turbojpeg.h (the lab server): the
// replay tool uses it there. It is the same library and the same two settings as tj_decoder.cpp's
// libturbojpeg call (the DCT scaled by 1/2, luma only, the fast integer DCT), so the grey image is
// the one the Pi's decoder makes; the replay's tests hold the two to the same outputs.
//
// Host-only; the Pi's roverslam uses TjDecoder. Allocates inside libjpeg per image, as TjDecoder's
// library does.
#ifndef ROVER_SLAM_JPEG_DECODER_HPP
#define ROVER_SLAM_JPEG_DECODER_HPP

#include <csetjmp>
#include <cstddef>
#include <cstdio>

#include <jpeglib.h>

#include "frame_source.hpp"

namespace rover {
namespace slam {

class LibjpegDecoder : public GreyDecoder {
 public:
  bool decode_half_grey(const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap, int* width,
                        int* height) override {
    return decode(2, jpeg, n, out, cap, width, height);
  }
  bool decode_full_grey(const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap, int* width,
                        int* height) override {
    return decode(1, jpeg, n, out, cap, width, height);
  }
  bool decode_half_rgb(const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap, int* width,
                       int* height) override {
    return decode(2, jpeg, n, out, cap, width, height, true);
  }

 private:
  bool decode(int denom, const unsigned char* jpeg, std::size_t n, unsigned char* out, std::size_t cap, int* width,
              int* height, bool rgb = false) {
    if (n == 0) return false;
    jpeg_decompress_struct cinfo;
    ErrorMgr err;
    cinfo.err = jpeg_std_error(&err.pub);
    err.pub.error_exit = &LibjpegDecoder::on_error;
    err.pub.output_message = &LibjpegDecoder::on_message;
    if (setjmp(err.jump) != 0) {
      jpeg_destroy_decompress(&cinfo);
      return false;
    }
    jpeg_create_decompress(&cinfo);
    jpeg_mem_src(&cinfo, jpeg, static_cast<unsigned long>(n));
    if (jpeg_read_header(&cinfo, TRUE) != JPEG_HEADER_OK) {
      jpeg_destroy_decompress(&cinfo);
      return false;
    }
    cinfo.out_color_space = rgb ? JCS_RGB : JCS_GRAYSCALE;
    cinfo.scale_num = 1;
    cinfo.scale_denom = static_cast<unsigned int>(denom);
    cinfo.dct_method = JDCT_IFAST;  // TJFLAG_FASTDCT
    if (rgb) cinfo.do_fancy_upsampling = FALSE;  // TJFLAG_FASTUPSAMPLE
    jpeg_start_decompress(&cinfo);
    const std::size_t w = cinfo.output_width, h = cinfo.output_height;
    const std::size_t comps = rgb ? 3 : 1;
    if (cinfo.output_components != static_cast<int>(comps) || w * h * comps > cap || w == 0 || h == 0) {
      jpeg_abort_decompress(&cinfo);
      jpeg_destroy_decompress(&cinfo);
      return false;
    }
    while (cinfo.output_scanline < cinfo.output_height) {
      unsigned char* row = out + static_cast<std::size_t>(cinfo.output_scanline) * w * comps;
      JSAMPROW rows[1] = {row};
      jpeg_read_scanlines(&cinfo, rows, 1);
    }
    jpeg_finish_decompress(&cinfo);
    jpeg_destroy_decompress(&cinfo);
    *width = static_cast<int>(w);
    *height = static_cast<int>(h);
    return true;
  }

 private:
  struct ErrorMgr {
    jpeg_error_mgr pub;
    std::jmp_buf jump;
  };
  static void on_error(j_common_ptr c) { std::longjmp(reinterpret_cast<ErrorMgr*>(c->err)->jump, 1); }
  static void on_message(j_common_ptr) {}
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_JPEG_DECODER_HPP
