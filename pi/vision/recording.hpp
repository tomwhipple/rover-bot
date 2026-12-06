// pi/vision/recording.hpp: an on-board recording that another machine can replay. A recording is a
// directory with four files:
//   frames.bin  the JPEGs, one after another
//   frames.idx  one 32-byte little-endian record per frame:
//               int64 sensor_boot_ns, int64 arrival_ns, uint64 offset (into frames.bin),
//               uint32 size, uint32 flags (0)
//   events.bin  one little-endian record per event: int64 boot_ns, uint16 kind, uint16 reserved (0),
//               uint32 len, then len payload bytes (the payload is opaque)
//   meta.txt    key=value lines, format=1 first, then whatever the caller adds
// RecordingWriter appends to it; RecordingReader walks it back with frames and events merged in
// boot-clock order. Header-only, C++17, standard library and POSIX only.
#ifndef ROVER_VISION_RECORDING_HPP
#define ROVER_VISION_RECORDING_HPP

#include <algorithm>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

namespace rover {

// One frame or event, in boot-clock order. data is valid until the next next() call; for a frame it is
// the JPEG, for an event the payload. kind and arrival_ns are meaningful for a frame and an event
// respectively; the other one is 0.
struct Item {
  bool is_frame = false;
  std::int64_t boot_ns = 0;
  const unsigned char* data = nullptr;
  std::size_t size = 0;
  std::uint16_t kind = 0;
  std::int64_t arrival_ns = 0;
};

namespace recording_detail {

// Little-endian field access, written and read one field at a time: records are never dumped as a
// struct, so padding and endianness cannot leak into the file.
inline void put_u16(unsigned char* p, std::uint16_t v) {
  p[0] = static_cast<unsigned char>(v & 0xffu);
  p[1] = static_cast<unsigned char>((v >> 8) & 0xffu);
}

inline void put_u32(unsigned char* p, std::uint32_t v) {
  for (int k = 0; k < 4; ++k) p[k] = static_cast<unsigned char>((v >> (8 * k)) & 0xffu);
}

inline void put_u64(unsigned char* p, std::uint64_t v) {
  for (int k = 0; k < 8; ++k) p[k] = static_cast<unsigned char>((v >> (8 * k)) & 0xffu);
}

inline void put_i64(unsigned char* p, std::int64_t v) { put_u64(p, static_cast<std::uint64_t>(v)); }

inline std::uint16_t get_u16(const unsigned char* p) {
  return static_cast<std::uint16_t>(static_cast<std::uint16_t>(p[0]) |
                                    (static_cast<std::uint16_t>(p[1]) << 8));
}

inline std::uint32_t get_u32(const unsigned char* p) {
  std::uint32_t v = 0;
  for (int k = 0; k < 4; ++k) v |= static_cast<std::uint32_t>(p[k]) << (8 * k);
  return v;
}

inline std::uint64_t get_u64(const unsigned char* p) {
  std::uint64_t v = 0;
  for (int k = 0; k < 8; ++k) v |= static_cast<std::uint64_t>(p[k]) << (8 * k);
  return v;
}

inline std::int64_t get_i64(const unsigned char* p) { return static_cast<std::int64_t>(get_u64(p)); }

// mkdir -p: every missing component of path is created. Fails with a message when a component exists
// but is not a directory, or cannot be created.
inline bool make_dirs(const std::string& path, std::string& err) {
  if (path.empty()) {
    err = "recording: empty directory path";
    return false;
  }
  std::string cur;
  std::size_t i = 0;
  if (path[0] == '/') {
    cur = "/";
    i = 1;
  }
  while (i < path.size()) {
    const std::size_t slash = path.find('/', i);
    const std::string part =
        path.substr(i, slash == std::string::npos ? std::string::npos : slash - i);
    if (!part.empty()) {
      if (!cur.empty() && cur.back() != '/') cur += '/';  // a relative path stays relative
      cur += part;
      if (::mkdir(cur.c_str(), 0777) != 0 && errno != EEXIST) {
        err = "recording: cannot create " + cur + ": " + std::strerror(errno);
        return false;
      }
      struct stat st;
      if (::stat(cur.c_str(), &st) != 0 || !S_ISDIR(st.st_mode)) {
        err = "recording: " + cur + " is not a directory";
        return false;
      }
    }
    if (slash == std::string::npos) break;
    i = slash + 1;
  }
  return true;
}

// One file's worth of buffering: a buffer allocated once, in open(), and bytes appended to it. Nothing
// here allocates, so frame() and event() stay allocation-free.
struct BufferedWriter {
  int fd = -1;
  std::unique_ptr<unsigned char[]> buf;
  std::size_t cap = 0;
  std::size_t used = 0;
  std::uint64_t total = 0;  // bytes accepted so far

  bool put(const void* data, std::size_t n) {
    if (n > 0 && (fd < 0 || cap == 0)) return false;  // not open: nothing to buffer into
    const unsigned char* p = static_cast<const unsigned char*>(data);
    std::size_t left = n;
    while (left > 0) {
      if (used == cap && !flush()) return false;
      std::size_t space = cap - used;
      if (space > left) space = left;
      std::memcpy(&buf[used], p, space);
      used += space;
      p += space;
      left -= space;
    }
    total += n;
    return true;
  }

  // Pushes the buffered bytes out. Returns false when the write fails.
  bool flush() {
    if (fd < 0 || used == 0) return true;
    std::size_t left = used;
    const unsigned char* p = buf.get();
    while (left > 0) {
      const ssize_t n = ::write(fd, p, left);
      if (n < 0) {
        if (errno == EINTR) continue;
        return false;
      }
      p += n;
      left -= static_cast<std::size_t>(n);
    }
    used = 0;
    return true;
  }

  void reset() {
    buf.reset();
    cap = 0;
    used = 0;
    total = 0;
  }
};

// Reads a whole file into out; size is its length. Fails with a message when it cannot be opened.
inline bool slurp(const std::string& path, std::vector<unsigned char>& out, std::uint64_t& size,
                  std::string& err) {
  const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd < 0) {
    err = "recording: cannot open " + path + ": " + std::strerror(errno);
    return false;
  }
  struct stat st;
  if (::fstat(fd, &st) != 0) {
    err = "recording: cannot stat " + path + ": " + std::strerror(errno);
    ::close(fd);
    return false;
  }
  size = static_cast<std::uint64_t>(st.st_size);
  out.resize(static_cast<std::size_t>(size));
  std::size_t got = 0;
  while (got < out.size()) {
    const ssize_t n = ::read(fd, out.data() + got, out.size() - got);
    if (n < 0) {
      if (errno == EINTR) continue;
      err = "recording: cannot read " + path + ": " + std::strerror(errno);
      ::close(fd);
      return false;
    }
    if (n == 0) break;
    got += static_cast<std::size_t>(n);
  }
  ::close(fd);
  out.resize(got);
  return true;
}

}  // namespace recording_detail

// Appends frames and events to a recording directory. Every file has a buffer allocated in open(), so
// frame() and event() never allocate. A failed write makes the call return false and every later call
// return false.
class RecordingWriter {
 public:
  RecordingWriter() = default;
  ~RecordingWriter() { close(); }

  RecordingWriter(const RecordingWriter&) = delete;
  RecordingWriter& operator=(const RecordingWriter&) = delete;

  // Creates dir (and its parents) when missing and opens the four files. Fails with a message when dir
  // already holds a recording, or when the files cannot be created.
  // Every failure leaves the writer closed: its calls return false and error() says why.
  bool open(const std::string& dir, std::string& err) {
    if (open_files(dir, err)) return true;
    closed_ = true;
    if (err_.empty()) err_ = err;
    return false;
  }

  // One meta line "key=value".
  bool meta(const std::string& key, const std::string& value) {
    if (!ok()) return false;
    std::string line = key;
    line += '=';
    line += value;
    line += '\n';
    if (!meta_.put(line.data(), line.size())) {
      err_ = "recording: cannot write meta";
      failed_ = true;
      return false;
    }
    bytes_total_ += line.size();
    return true;
  }

  // Appends a frame: the JPEG to frames.bin and its 32-byte record to frames.idx.
  bool frame(const unsigned char* jpeg, std::size_t size, std::int64_t sensor_boot_ns,
             std::int64_t arrival_ns) {
    if (!ok()) return false;
    if (size > 0 && jpeg == nullptr) {
      err_ = "recording: null frame";
      failed_ = true;
      return false;
    }
    // The index record holds the size in 32 bits: a larger frame cannot be recorded faithfully.
    if (static_cast<std::uint64_t>(size) > 0xffffffffull) {
      err_ = "recording: frame over 4 GiB";
      failed_ = true;
      return false;
    }
    const std::uint64_t offset = frames_.total;
    if (!frames_.put(jpeg, size)) {
      err_ = "recording: cannot write frames.bin";
      failed_ = true;
      return false;
    }
    unsigned char rec[32];
    recording_detail::put_i64(rec, sensor_boot_ns);
    recording_detail::put_i64(rec + 8, arrival_ns);
    recording_detail::put_u64(rec + 16, offset);
    recording_detail::put_u32(rec + 24, static_cast<std::uint32_t>(size));
    recording_detail::put_u32(rec + 28, 0);
    if (!idx_.put(rec, sizeof(rec))) {
      err_ = "recording: cannot write frames.idx";
      failed_ = true;
      return false;
    }
    bytes_total_ += size + sizeof(rec);
    return true;
  }

  // Appends an event: its record and payload to events.bin. The payload is copied; it is opaque.
  bool event(std::uint16_t kind, std::int64_t boot_ns, const void* payload, std::uint32_t len) {
    if (!ok()) return false;
    if (len > 0 && payload == nullptr) {
      err_ = "recording: null event payload";
      failed_ = true;
      return false;
    }
    unsigned char rec[16];
    recording_detail::put_i64(rec, boot_ns);
    recording_detail::put_u16(rec + 8, kind);
    recording_detail::put_u16(rec + 10, 0);
    recording_detail::put_u32(rec + 12, len);
    if (!events_.put(rec, sizeof(rec)) || !events_.put(payload, len)) {
      err_ = "recording: cannot write events.bin";
      failed_ = true;
      return false;
    }
    bytes_total_ += sizeof(rec) + len;
    return true;
  }

  // Pushes the buffered bytes out.
  bool flush() {
    if (!ok()) return false;
    if (!frames_.flush() || !idx_.flush() || !events_.flush() || !meta_.flush()) {
      err_ = "recording: cannot flush";
      failed_ = true;
      return false;
    }
    return true;
  }

  // Flushes and releases the files; also done by the destructor. Safe to call twice.
  void close() {
    if (frames_.fd >= 0) {
      flush();
      ::close(frames_.fd);
      frames_.fd = -1;
      frames_.reset();
    }
    if (idx_.fd >= 0) {
      ::close(idx_.fd);
      idx_.fd = -1;
      idx_.reset();
    }
    if (events_.fd >= 0) {
      ::close(events_.fd);
      events_.fd = -1;
      events_.reset();
    }
    if (meta_.fd >= 0) {
      ::close(meta_.fd);
      meta_.fd = -1;
      meta_.reset();
    }
    closed_ = true;
  }

  // Bytes written to the recording so far, over all four files. Counts what the recording holds, so it
  // is unchanged by flush() and close().
  std::uint64_t bytes_written() const { return bytes_total_; }

  // The message of the failure that made the writer stop, or "" while none has happened. Reading it
  // allocates nothing; only the failure paths write it.
  const std::string& error() const { return err_; }

 private:
  static constexpr std::size_t kFramesBuffer = std::size_t{1} << 20;
  static constexpr std::size_t kIdxBuffer = std::size_t{64} << 10;
  static constexpr std::size_t kEventsBuffer = std::size_t{1} << 20;
  static constexpr std::size_t kMetaBuffer = std::size_t{4} << 10;

  bool ok() const { return !failed_ && !closed_; }

  // The work of open(): returns false with err filled, leaving the files closed.
  bool open_files(const std::string& dir, std::string& err) {
    if (frames_.fd >= 0) close();  // an open recording is not reusable
    failed_ = false;
    closed_ = false;
    bytes_total_ = 0;
    err_.clear();
    if (!recording_detail::make_dirs(dir, err)) return false;

    // A directory that already holds a recording is not reusable.
    const char* const names[4] = {"frames.bin", "frames.idx", "events.bin", "meta.txt"};
    for (int k = 0; k < 4; ++k) {
      struct stat st;
      if (::stat((dir + "/" + names[k]).c_str(), &st) == 0) {
        err = "recording: " + dir + " already holds a recording";
        return false;
      }
    }

    int fds[4] = {-1, -1, -1, -1};
    for (int k = 0; k < 4; ++k) {
      fds[k] = ::open((dir + "/" + names[k]).c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0666);
      if (fds[k] < 0) {
        err = "recording: cannot create " + std::string(dir + "/" + names[k]) + ": " +
              std::strerror(errno);
        for (int j = 0; j < k; ++j) ::close(fds[j]);
        return false;
      }
    }

    try {
      frames_.fd = fds[0];
      frames_.buf.reset(new unsigned char[kFramesBuffer]);
      frames_.cap = kFramesBuffer;
      idx_.fd = fds[1];
      idx_.buf.reset(new unsigned char[kIdxBuffer]);
      idx_.cap = kIdxBuffer;
      events_.fd = fds[2];
      events_.buf.reset(new unsigned char[kEventsBuffer]);
      events_.cap = kEventsBuffer;
      meta_.fd = fds[3];
      meta_.buf.reset(new unsigned char[kMetaBuffer]);
      meta_.cap = kMetaBuffer;
    } catch (...) {
      frames_.fd = idx_.fd = events_.fd = meta_.fd = -1;
      for (int k = 0; k < 4; ++k) ::close(fds[k]);
      err = "recording: out of memory";
      return false;
    }

    // format=1 comes first, then whatever the caller adds.
    if (!meta_.put("format=1\n", 9) || !flush()) {
      err_ = "recording: cannot write " + dir + "/meta.txt";
      err = err_;
      failed_ = true;
      close();
      return false;
    }
    bytes_total_ += 9;
    return true;
  }

  recording_detail::BufferedWriter frames_;
  recording_detail::BufferedWriter idx_;
  recording_detail::BufferedWriter events_;
  recording_detail::BufferedWriter meta_;
  bool failed_ = false;
  bool closed_ = true;  // until an open() succeeds
  std::string err_;
  std::uint64_t bytes_total_ = 0;
};

// Reads a recording back. Frames and events come out merged in boot-clock order: a frame's time is its
// sensor_boot_ns, and on a tie the event comes first. A final record cut short by a dead writer is
// ignored and counted by truncated(); it is not an error. The reader may allocate.
class RecordingReader {
 public:
  RecordingReader() = default;
  ~RecordingReader() { close(); }

  RecordingReader(const RecordingReader&) = delete;
  RecordingReader& operator=(const RecordingReader&) = delete;

  // Opens dir for reading. Fails with a message when the directory is missing or is not a recording.
  bool open(const std::string& dir, std::string& err) {
    close();
    struct stat st;
    if (::stat(dir.c_str(), &st) != 0 || !S_ISDIR(st.st_mode)) {
      err = "recording: no such directory: " + dir;
      return false;
    }

    std::uint64_t size = 0;
    if (!recording_detail::slurp(dir + "/frames.idx", idx_data_, size, err)) return false;
    if (!recording_detail::slurp(dir + "/events.bin", events_data_, size, err)) return false;

    int fd = ::open((dir + "/frames.bin").c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) {
      err = "recording: cannot open " + dir + "/frames.bin: " + std::strerror(errno);
      return false;
    }
    if (::fstat(fd, &st) != 0) {
      err = "recording: cannot stat " + dir + "/frames.bin: " + std::strerror(errno);
      ::close(fd);
      return false;
    }
    frames_fd_ = fd;
    frames_size_ = static_cast<std::uint64_t>(st.st_size);

    // meta.txt is optional: without it there is simply no meta.
    std::vector<unsigned char> meta_data;
    std::uint64_t meta_size = 0;
    std::string meta_err;  // a missing meta.txt is no error: the caller's err stays untouched
    if (recording_detail::slurp(dir + "/meta.txt", meta_data, meta_size, meta_err)) {
      for (std::size_t k = 0; k < meta_data.size();) {
        std::size_t end = k;
        while (end < meta_data.size() && meta_data[end] != '\n') ++end;
        std::string line(reinterpret_cast<const char*>(meta_data.data() + k), end - k);
        if (!line.empty() && line.back() == '\r') line.pop_back();
        const std::size_t eq = line.find('=');
        if (eq != std::string::npos) meta_.emplace_back(line.substr(0, eq), line.substr(eq + 1));
        k = end + 1;
      }
    }

    // frames.idx: whole 32-byte records, and the frame bytes they point into must all be there.
    const std::size_t nrec = idx_data_.size() / 32;
    if (idx_data_.size() % 32 != 0) ++truncated_;
    pending_.clear();
    for (std::size_t k = 0; k < nrec; ++k) {
      const unsigned char* p = idx_data_.data() + k * 32;
      const std::uint64_t offset = recording_detail::get_u64(p + 16);
      const std::uint32_t fsize = recording_detail::get_u32(p + 24);
      if (offset > frames_size_ || static_cast<std::uint64_t>(fsize) > frames_size_ - offset) {
        // The frame's bytes are cut short: ignore it and everything after it in the file.
        ++truncated_;
        break;
      }
      Pending f;
      f.is_frame = true;
      f.boot_ns = recording_detail::get_i64(p);
      f.arrival_ns = recording_detail::get_i64(p + 8);
      f.offset = offset;
      f.size = fsize;
      pending_.push_back(f);
    }

    // events.bin: whole records, each with its payload.
    std::size_t k = 0;
    while (k < events_data_.size()) {
      if (events_data_.size() - k < 16) {
        ++truncated_;
        break;
      }
      const std::int64_t boot_ns = recording_detail::get_i64(&events_data_[k]);
      const std::uint16_t kind = recording_detail::get_u16(&events_data_[k + 8]);
      const std::uint32_t len = recording_detail::get_u32(&events_data_[k + 12]);
      if (static_cast<std::uint64_t>(len) > events_data_.size() - k - 16) {
        ++truncated_;
        break;
      }
      Pending e;
      e.is_frame = false;
      e.boot_ns = boot_ns;
      e.kind = kind;
      e.event_offset = k + 16;
      e.len = len;
      pending_.push_back(e);
      k += 16 + len;
    }

    // Boot-clock order; on a tie the event comes first.
    std::stable_sort(pending_.begin(), pending_.end(),
                     [](const Pending& a, const Pending& b) {
                       if (a.boot_ns != b.boot_ns) return a.boot_ns < b.boot_ns;
                       return !a.is_frame && b.is_frame;
                     });
    pos_ = 0;
    open_ = true;
    return true;
  }

  // The value of the meta line "key=..." ("" when absent).
  std::string meta(const std::string& key) const {
    for (const auto& kv : meta_)
      if (kv.first == key) return kv.second;
    return "";
  }

  // The next item in boot-clock order, false at the end.
  bool next(Item& out) {
    if (!open_ || pos_ >= pending_.size()) return false;
    const Pending& p = pending_[pos_++];
    if (p.is_frame) {
      frame_buf_.resize(p.size);
      if (!pread_all(frames_fd_, frame_buf_.data(), p.size, p.offset)) return false;
      out.is_frame = true;
      out.boot_ns = p.boot_ns;
      out.arrival_ns = p.arrival_ns;
      out.data = frame_buf_.data();
      out.size = p.size;
      out.kind = 0;
    } else {
      // The events are already in memory; copy the payload out so it outlives the call.
      event_buf_.resize(p.len);
      if (p.len > 0) std::memcpy(event_buf_.data(), events_data_.data() + p.event_offset, p.len);
      out.is_frame = false;
      out.boot_ns = p.boot_ns;
      out.arrival_ns = 0;
      out.data = event_buf_.data();
      out.size = p.len;
      out.kind = p.kind;
    }
    return true;
  }

  // Records cut short by a dead writer, ignored: a partial frames.idx record, a partial events.bin
  // record, or a frame whose bytes are not all in frames.bin.
  std::uint64_t truncated() const { return truncated_; }

 private:
  struct Pending {
    bool is_frame = false;
    std::int64_t boot_ns = 0;
    std::uint16_t kind = 0;
    std::int64_t arrival_ns = 0;
    std::uint64_t offset = 0;       // frames.bin offset, for a frame
    std::uint32_t size = 0;         // frames.bin size, for a frame
    std::uint64_t event_offset = 0; // events.bin offset of the payload
    std::uint32_t len = 0;          // payload size, for an event
  };

  bool pread_all(int fd, unsigned char* out, std::size_t n, std::uint64_t offset) const {
    std::size_t got = 0;
    while (got < n) {
      const ssize_t r = ::pread(fd, out + got, n - got,
                                static_cast<off_t>(offset + got));
      if (r < 0) {
        if (errno == EINTR) continue;
        return false;
      }
      if (r == 0) return false;
      got += static_cast<std::size_t>(r);
    }
    return true;
  }

  void close() {
    if (frames_fd_ >= 0) ::close(frames_fd_);
    frames_fd_ = -1;
    frames_size_ = 0;
    idx_data_.clear();
    events_data_.clear();
    meta_.clear();
    pending_.clear();
    pos_ = 0;
    truncated_ = 0;
    open_ = false;
  }

  int frames_fd_ = -1;
  std::uint64_t frames_size_ = 0;
  std::vector<unsigned char> idx_data_;
  std::vector<unsigned char> events_data_;
  std::vector<Pending> pending_;
  std::size_t pos_ = 0;
  std::uint64_t truncated_ = 0;
  bool open_ = false;
  std::vector<unsigned char> frame_buf_;
  std::vector<unsigned char> event_buf_;
  std::vector<std::pair<std::string, std::string>> meta_;
};

}  // namespace rover

#endif  // ROVER_VISION_RECORDING_HPP