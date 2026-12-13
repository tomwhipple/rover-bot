// pi/slam/pb_encode.hpp: a protobuf writer for what roverslam publishes, the counterpart of the reader in
// state_decode.hpp: no protobuf library, no allocation, a caller's buffer of fixed size. The bytes are the
// ones the library's own serialiser makes for the same message (proto3: a field holding its default is
// left out, fields in field-number order, repeated scalars packed, sub-messages with their length first);
// test_pose_encode.cpp and sim/tests/test_pose_wire.py hold it to that against robo-control's generated
// Python classes.
//
// A write that does not fit sets `overflow()` and nothing after it is written: the caller drops the
// message and counts it, it never publishes half of one.
#ifndef ROVER_SLAM_PB_ENCODE_HPP
#define ROVER_SLAM_PB_ENCODE_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace rover {
namespace slam {
namespace pb_out {

class Writer {
 public:
  Writer(unsigned char* buf, std::size_t cap) : begin_(buf), p_(buf), end_(buf + cap) {}

  bool overflow() const { return overflow_; }
  // The bytes written; 0 after an overflow.
  std::size_t size() const { return overflow_ ? 0 : static_cast<std::size_t>(p_ - begin_); }

  // ---- scalars, proto3 style: a default value is not written ----
  void varint_field(std::uint32_t field, std::uint64_t v) {
    if (v == 0) return;
    tag(field, 0);
    varint(v);
  }
  void bool_field(std::uint32_t field, bool v) {
    if (v) varint_field(field, 1);
  }
  void float_field(std::uint32_t field, float v) {
    if (v == 0.0f) return;  // also -0.0: read back as 0 either way
    tag(field, 5);
    fixed32(v);
  }
  void string_field(std::uint32_t field, const char* s, std::size_t n) {
    if (n == 0) return;
    string_always(field, s, n);
  }
  // An element of a repeated string, or a map key or value: written even when empty.
  void string_always(std::uint32_t field, const char* s, std::size_t n) {
    tag(field, 2);
    varint(n);
    raw(s, n);
  }
  // A packed repeated float: one length-delimited field of n values, n = 0 writes nothing.
  void packed_floats(std::uint32_t field, const float* v, std::size_t n) {
    if (n == 0) return;
    tag(field, 2);
    varint(n * 4);
    for (std::size_t i = 0; i < n; ++i) fixed32(v[i]);
  }
  // sint32 (zigzag): a tile's coordinates, which are negative when the map grows to the left or down.
  void sint32_field(std::uint32_t field, std::int32_t v) {
    if (v == 0) return;
    tag(field, 0);
    varint(static_cast<std::uint32_t>((static_cast<std::uint32_t>(v) << 1) ^ (v < 0 ? 0xFFFFFFFFu : 0u)));  // zigzag: the sign fills the word
  }
  // A packed repeated sint32: one length-delimited field of the zigzag varints (n = 0 writes nothing). Every value is written, zeros too.
  void packed_sint32(std::uint32_t field, const std::int32_t* v, std::size_t n) {
    if (n == 0) return;
    std::size_t body = 0;
    for (std::size_t i = 0; i < n; ++i) body += varint_size(zigzag(v[i]));
    tag(field, 2);
    varint(body);
    for (std::size_t i = 0; i < n; ++i) varint(zigzag(v[i]));
  }
  // A packed repeated uint32: one length-delimited field of the varints (n = 0 writes nothing). Every value is written, zeros too.
  void packed_uint32(std::uint32_t field, const std::uint32_t* v, std::size_t n) {
    if (n == 0) return;
    std::size_t body = 0;
    for (std::size_t i = 0; i < n; ++i) body += varint_size(v[i]);
    tag(field, 2);
    varint(body);
    for (std::size_t i = 0; i < n; ++i) varint(v[i]);
  }
  // A packed repeated uint64 or int64 (an int64 as its two's complement, as the library writes it). Every value is written.
  void packed_varint64(std::uint32_t field, const std::uint64_t* v, std::size_t n) {
    if (n == 0) return;
    std::size_t body = 0;
    for (std::size_t i = 0; i < n; ++i) body += varint_size(v[i]);
    tag(field, 2);
    varint(body);
    for (std::size_t i = 0; i < n; ++i) varint(v[i]);
  }
  // A packed repeated fixed32.
  void packed_fixed32(std::uint32_t field, const std::uint32_t* v, std::size_t n) {
    if (n == 0) return;
    tag(field, 2);
    varint(n * 4);
    for (std::size_t i = 0; i < n; ++i)
      for (int k = 0; k < 4; ++k) put(static_cast<unsigned char>(v[i] >> (8 * k)));
  }
  // An int64 field (a negative value as ten bytes, as the library writes it).
  void int64_field(std::uint32_t field, std::int64_t v) { varint_field(field, static_cast<std::uint64_t>(v)); }
  static std::uint32_t zigzag(std::int32_t v) { return (static_cast<std::uint32_t>(v) << 1) ^ (v < 0 ? 0xFFFFFFFFu : 0u); }
  // A bytes field: its length and the bytes (nothing when n = 0, the proto3 default).
  void bytes_field(std::uint32_t field, const unsigned char* data, std::size_t n) {
    if (n == 0) return;
    tag(field, 2);
    varint(n);
    raw(reinterpret_cast<const char*>(data), n);
  }
  // The tag and length of a sub-message whose body size is known beforehand: no placeholder, no move of the
  // body afterwards (a map tile is 4 KB; begin()/end() would move it to widen the length).
  void message_header(std::uint32_t field, std::size_t body_bytes) {
    tag(field, 2);
    varint(body_bytes);
  }
  // The bytes a varint takes.
  static std::size_t varint_size(std::uint64_t v) {
    std::size_t n = 1;
    while (v >= 0x80) {
      v >>= 7;
      ++n;
    }
    return n;
  }
  // A float that is always written (a map entry's value, whose zero is not left out).
  void float_always(std::uint32_t field, float v) {
    tag(field, 5);
    fixed32(v);
  }

  // ---- sub-messages: begin returns a mark, end(mark) fills in the length ----
  // The length takes one byte until the body is 128 bytes, then as many as it needs: the body is moved.
  std::size_t begin(std::uint32_t field) {
    tag(field, 2);
    const std::size_t mark = static_cast<std::size_t>(p_ - begin_);
    put(0);
    return mark;
  }
  void end(std::size_t mark) {
    if (overflow_) return;
    unsigned char* len_at = begin_ + mark;
    const std::size_t body = static_cast<std::size_t>(p_ - (len_at + 1));
    if (body < 128) {
      *len_at = static_cast<unsigned char>(body);
      return;
    }
    unsigned char tmp[10];
    std::size_t n = 0;
    for (std::uint64_t v = body;;) {
      const unsigned char b = static_cast<unsigned char>(v & 0x7f);
      v >>= 7;
      tmp[n++] = v != 0 ? static_cast<unsigned char>(b | 0x80) : b;
      if (v == 0) break;
    }
    if (static_cast<std::size_t>(end_ - p_) < n - 1) {
      overflow_ = true;
      return;
    }
    std::memmove(len_at + n, len_at + 1, body);
    std::memcpy(len_at, tmp, n);
    p_ += n - 1;
  }

  void tag(std::uint32_t field, std::uint32_t wire) { varint((static_cast<std::uint64_t>(field) << 3) | wire); }
  void varint(std::uint64_t v) {
    while (v >= 0x80) {
      put(static_cast<unsigned char>(v | 0x80));
      v >>= 7;
    }
    put(static_cast<unsigned char>(v));
  }
  void fixed32(float f) {
    std::uint32_t u;
    std::memcpy(&u, &f, 4);
    for (int k = 0; k < 4; ++k) put(static_cast<unsigned char>(u >> (8 * k)));
  }
  void raw(const char* s, std::size_t n) {
    if (overflow_ || static_cast<std::size_t>(end_ - p_) < n) {
      overflow_ = true;
      return;
    }
    if (n > 0) std::memcpy(p_, s, n);
    p_ += n;
  }

 private:
  void put(unsigned char b) {
    if (overflow_ || p_ == end_) {
      overflow_ = true;
      return;
    }
    *p_++ = b;
  }

  unsigned char* begin_;
  unsigned char* p_;
  unsigned char* end_;
  bool overflow_ = false;
};

}  // namespace pb_out
}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_PB_ENCODE_HPP
