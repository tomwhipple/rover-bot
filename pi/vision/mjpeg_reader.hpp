// pi/vision/mjpeg_reader.hpp: reads rovercam's MJPEG stream (rovercam.cpp, serve()) with no allocation
// per frame: feed it bytes in any pieces and it calls back once per part, with the part's JPEG and the
// time headers rovercam sends. A frame's JPEG pointer is valid only during the callback: it points
// into the buffer of the feed() call the part ended in when the whole body arrived in that call, or
// into the reader's own buffer when the body spanned several calls.
#ifndef ROVER_VISION_MJPEG_READER_HPP
#define ROVER_VISION_MJPEG_READER_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>

namespace rover {

// One part of the stream: the JPEG bytes, its size, and the part's time headers. jpeg is valid only
// during the callback: it points into the caller's buffer when the whole body arrived in the feed()
// call that ended the part, or into the reader's own buffer when the body spanned several calls. A
// time field is -1 when its header is absent; index counts the frames delivered, from 0.
struct MjpegFrame {
  const unsigned char* jpeg = nullptr;
  std::size_t size = 0;
  std::int64_t arrival_ns = -1;        // X-Timestamp, as integer ns
  std::int64_t capture_wall_ns = -1;   // X-Timestamp-Ns, or -1 when the header is absent
  std::int64_t sensor_boot_ns = -1;    // X-Sensor-Boot-Ns, or -1 when the header is absent
  std::uint64_t index = 0;
  std::uint64_t seq = 0;               // X-Frame-Seq, the camera server's number for the frame, or 0 when the header is absent
  std::uint64_t stream_id = 0;         // X-Stream-Id, the camera server's instance the seq counts in, or 0 when absent
};

// The stream rovercam serves: an HTTP response head, then one part per frame,
//   --frame\r\n Content-Type: image/jpeg\r\n Content-Length: <N>\r\n [time headers] \r\n <N bytes> \r\n
// Header names are matched case-insensitively and unknown ones are ignored. A part with no
// Content-Length, one over max_frame_bytes, or a header line over 256 bytes is dropped: dropped()
// counts them, and the reader resynchronises at the next --frame\r\n. The reader allocates its buffer
// once, in the constructor, and nothing else is ever allocated.
class MjpegReader {
 public:
  // Allocates the reader's buffer once; feed() never allocates.
  explicit MjpegReader(std::size_t max_frame_bytes = std::size_t{1} << 20)
      : max_frame_bytes_(max_frame_bytes), owned_(new unsigned char[max_frame_bytes_]) {}

  // Consumes any number of bytes, split anywhere. Calls on_frame once per complete part and returns
  // false when this call dropped a part (one with no Content-Length, one over max_frame_bytes, or a
  // header line over 256 bytes), and keeps working after that; true otherwise.
  template <class F>
  bool feed(const unsigned char* data, std::size_t n, F&& on_frame) {
    bool ok = true;
    std::size_t i = 0;
    auto drop = [&]() {
      ++dropped_;
      ok = false;
      state_ = kBoundary;
      boundary_at_ = 0;
      resyncing_ = true;
    };
    while (i < n) {
      switch (state_) {
        case kHead: {
          while (i < n) {
            const unsigned char c = data[i];
            if (c == static_cast<unsigned char>(kHeadEnd[head_at_])) {
              if (++head_at_ == 4) {
                head_at_ = 0;
                ++i;
                state_ = kBoundary;
                boundary_at_ = 0;
                resyncing_ = false;
                break;
              }
            } else {
              head_at_ = (c == '\r') ? 1 : 0;
            }
            ++i;
          }
          break;
        }
        case kBoundary: {
          while (i < n) {
            const unsigned char c = data[i];
            if (c == static_cast<unsigned char>(kBoundaryAt[boundary_at_])) {
              if (++boundary_at_ == kBoundaryLen) {
                boundary_at_ = 0;
                ++i;
                resyncing_ = false;
                state_ = kHeaders;
                line_len_ = 0;
                have_length_ = false;
                length_overflow_ = false;
                have_arrival_ = false;
                arrival_ns_ = -1;
                capture_wall_ns_ = -1;
                sensor_boot_ns_ = -1;
                frame_seq_ = -1;
                stream_id_ = -1;
                break;
              }
            } else {
              boundary_at_ = (c == '-') ? 1 : 0;
              if (!resyncing_) {
                resyncing_ = true;
                ++dropped_;
                ok = false;
              }
            }
            ++i;
          }
          break;
        }
        case kHeaders: {
          while (i < n) {
            const unsigned char c = data[i];
            if (c == '\r') {
              ++i;
              continue;
            }
            if (c == '\n') {
              if (line_len_ == 0) {
                // The blank line ends the headers: a part without a usable Content-Length is dropped.
                if (!have_length_ || length_overflow_) {
                  drop();
                  break;
                }
                ++i;
                body_total_ = content_length_;
                body_left_ = content_length_;
                body_start_ = nullptr;
                state_ = kBody;
                break;
              }
              parse_header_line();
              line_len_ = 0;
              ++i;
              continue;
            }
            if (line_len_ >= kMaxHeaderLine) {
              drop();
              break;
            }
            line_[line_len_++] = c;
            ++i;
          }
          break;
        }
        case kBody: {
          const std::size_t avail = n - i;
          if (body_start_ == nullptr) {
            // The body begins in this call. When it all fits, the frame is handed back zero-copy out
            // of the caller's buffer; otherwise the body spans calls and every byte of it is copied
            // into the reader's own buffer, which outlives the call.
            if (avail >= body_left_) {
              body_start_ = data + i;
              i += body_left_;
              body_left_ = 0;
            } else {
              body_start_ = owned_.get();
              std::memcpy(owned_.get(), data + i, avail);
              body_left_ -= avail;
              i = n;
            }
          } else if (avail >= body_left_) {
            // The rest of a spanning body: copy it in and deliver the frame.
            std::memcpy(&owned_[body_total_ - body_left_], data + i, body_left_);
            i += body_left_;
            body_left_ = 0;
          } else {
            std::memcpy(&owned_[body_total_ - body_left_], data + i, avail);
            body_left_ -= avail;
            i = n;
          }
          if (body_left_ == 0) {
            MjpegFrame f;
            f.jpeg = body_start_;
            f.size = body_total_;
            f.arrival_ns = have_arrival_ ? arrival_ns_ : -1;
            f.capture_wall_ns = capture_wall_ns_;
            f.sensor_boot_ns = sensor_boot_ns_;
            f.seq = frame_seq_ > 0 ? static_cast<std::uint64_t>(frame_seq_) : 0;
            f.stream_id = stream_id_ > 0 ? static_cast<std::uint64_t>(stream_id_) : 0;
            f.index = index_++;
            on_frame(f);
            state_ = kTrailer;
            cr_pending_ = false;
          }
          break;
        }
        case kTrailer: {
          if (cr_pending_) {
            if (data[i] == '\n') ++i;
            cr_pending_ = false;
            state_ = kBoundary;
            boundary_at_ = 0;
            resyncing_ = false;
            break;
          }
          if (i + 1 < n) {
            if (data[i] == '\r' && data[i + 1] == '\n') i += 2;
            state_ = kBoundary;
            boundary_at_ = 0;
            resyncing_ = false;
            break;
          }
          if (i + 1 == n) {
            if (data[i] != '\r') {
              state_ = kBoundary;
              boundary_at_ = 0;
              resyncing_ = false;
              break;
            }
            ++i;
            cr_pending_ = true;
            break;
          }
          break;  // the CRLF may still be split across the next feed()
        }
      }
    }
    return ok;
  }

  // Starts over for a new connection: the next bytes are an HTTP response head again. Keeps the buffer
  // (nothing is allocated) and the counts (dropped() and the frame index go on).
  void reset() {
    state_ = kHead;
    head_at_ = 0;
    boundary_at_ = 0;
    resyncing_ = false;
    line_len_ = 0;
    have_length_ = false;
    length_overflow_ = false;
    body_start_ = nullptr;
    body_total_ = 0;
    body_left_ = 0;
    cr_pending_ = false;
  }

  // Parts dropped so far: the malformed ones, and bytes between parts that are not a boundary.
  std::uint64_t dropped() const { return dropped_; }

 private:
  enum State { kHead, kBoundary, kHeaders, kBody, kTrailer };

  static constexpr char kHeadEnd[] = "\r\n\r\n";
  static constexpr char kBoundaryAt[] = "--frame\r\n";
  static constexpr std::size_t kBoundaryLen = 9;
  static constexpr std::size_t kMaxHeaderLine = 256;

  // One "Name: value" line, already without its CRLF. Unknown names are ignored.
  void parse_header_line() {
    std::size_t colon = line_len_;
    for (std::size_t k = 0; k < line_len_; ++k)
      if (line_[k] == ':') {
        colon = k;
        break;
      }
    if (colon == line_len_) return;  // not a header line

    char name[32];
    std::size_t nl = 0;
    for (std::size_t k = 0; k < colon && nl < 31; ++k) {
      const char c = static_cast<char>(line_[k]);
      name[nl++] = (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
    }
    name[nl] = 0;

    std::size_t v = colon + 1;
    while (v < line_len_ && (line_[v] == ' ' || line_[v] == '\t')) ++v;

    if (std::strcmp(name, "content-length") == 0) {
      if (parse_size(line_ + v, line_len_ - v, content_length_))
        have_length_ = true;
      else
        length_overflow_ = true;
    } else if (std::strcmp(name, "x-timestamp") == 0) {
      if (parse_timestamp(line_ + v, line_len_ - v, arrival_ns_)) have_arrival_ = true;
    } else if (std::strcmp(name, "x-timestamp-ns") == 0) {
      parse_int(line_ + v, line_len_ - v, capture_wall_ns_);
    } else if (std::strcmp(name, "x-sensor-boot-ns") == 0) {
      parse_int(line_ + v, line_len_ - v, sensor_boot_ns_);
    } else if (std::strcmp(name, "x-frame-seq") == 0) {
      parse_int(line_ + v, line_len_ - v, frame_seq_);
    } else if (std::strcmp(name, "x-stream-id") == 0) {
      parse_int(line_ + v, line_len_ - v, stream_id_);
    }
  }

  // A non-negative count; false when the digits overflow, or the value is not a count.
  bool parse_size(const unsigned char* p, std::size_t n, std::size_t& out) const {
    std::size_t v = 0;
    bool any = false;
    for (std::size_t k = 0; k < n; ++k) {
      const unsigned char c = p[k];
      if (c < '0' || c > '9') break;
      any = true;
      if (v > (static_cast<std::size_t>(-1) - static_cast<std::size_t>(c - '0')) / 10) return false;
      v = v * 10 + static_cast<std::size_t>(c - '0');
      if (v > max_frame_bytes_) return false;
    }
    if (!any) return false;
    out = v;
    return true;
  }

  // "<seconds>[.<fraction>]" onto integer ns, exactly: the fraction is scaled to 9 digits, and digits
  // past the nanosecond are dropped.
  bool parse_timestamp(const unsigned char* p, std::size_t n, std::int64_t& out) const {
    std::size_t k = 0;
    bool neg = false;
    if (k < n && (p[k] == '-' || p[k] == '+')) {
      neg = p[k] == '-';
      ++k;
    }
    std::int64_t sec = 0;
    bool any = false;
    while (k < n && p[k] >= '0' && p[k] <= '9') {
      const int d = p[k] - '0';
      if (sec > (INT64_MAX - d) / 10) return false;
      sec = sec * 10 + d;
      ++k;
      any = true;
    }
    if (!any) return false;
    std::int64_t frac = 0;
    std::size_t digits = 0;
    if (k < n && p[k] == '.') {
      ++k;
      while (k < n && p[k] >= '0' && p[k] <= '9' && digits < 9) {
        frac = frac * 10 + (p[k] - '0');
        ++digits;
        ++k;
      }
    }
    while (digits < 9) {
      frac *= 10;
      ++digits;
    }
    if (sec > (INT64_MAX - frac) / 1000000000LL) return false;
    const std::int64_t ns = sec * 1000000000LL + frac;
    out = neg ? -ns : ns;
    return true;
  }

  bool parse_int(const unsigned char* p, std::size_t n, std::int64_t& out) const {
    std::size_t k = 0;
    bool neg = false;
    if (k < n && (p[k] == '-' || p[k] == '+')) {
      neg = p[k] == '-';
      ++k;
    }
    std::int64_t v = 0;
    bool any = false;
    while (k < n && p[k] >= '0' && p[k] <= '9') {
      const int d = p[k] - '0';
      if (v > (INT64_MAX - d) / 10) return false;
      v = v * 10 + d;
      ++k;
      any = true;
    }
    if (!any) return false;
    out = neg ? -v : v;
    return true;
  }

  std::size_t max_frame_bytes_;
  // The reader's own buffer, for a body that spans several feed() calls. Allocated once, in the
  // constructor; nothing else is ever allocated.
  std::unique_ptr<unsigned char[]> owned_;
  State state_ = kHead;
  std::uint64_t dropped_ = 0;
  std::uint64_t index_ = 0;

  std::size_t head_at_ = 0;        // how much of kHeadEnd has been matched
  std::size_t boundary_at_ = 0;    // how much of kBoundaryAt has been matched
  bool resyncing_ = false;         // in kBoundary: a drop already counted for this run of bytes

  unsigned char line_[kMaxHeaderLine] = {};
  std::size_t line_len_ = 0;

  bool have_length_ = false;
  bool length_overflow_ = false;
  std::size_t content_length_ = 0;

  bool have_arrival_ = false;
  std::int64_t arrival_ns_ = -1;
  std::int64_t capture_wall_ns_ = -1;
  std::int64_t sensor_boot_ns_ = -1;
  std::int64_t frame_seq_ = -1;
  std::int64_t stream_id_ = -1;

  const unsigned char* body_start_ = nullptr;
  std::size_t body_total_ = 0;
  std::size_t body_left_ = 0;
  bool cr_pending_ = false;
};

}  // namespace rover

#endif  // ROVER_VISION_MJPEG_READER_HPP