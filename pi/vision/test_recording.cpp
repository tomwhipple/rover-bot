// Host test of the recording format (pi/vision/recording.hpp): a recording written and read back with
// frames and events merged in boot-clock order, the byte layout checked against literals, and a
// recording cut short by a dead writer.
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string>
#include <vector>

#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include "recording.hpp"

namespace {

std::size_t g_allocations = 0;

}  // namespace

// Counting replacements for the global allocation functions: the writer must not allocate per frame or
// per event.
void* operator new(std::size_t n) {
  ++g_allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}

void* operator new[](std::size_t n) {
  ++g_allocations;
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}

void* operator new(std::size_t n, const std::nothrow_t&) noexcept {
  ++g_allocations;
  return std::malloc(n ? n : 1);
}

void* operator new[](std::size_t n, const std::nothrow_t&) noexcept {
  ++g_allocations;
  return std::malloc(n ? n : 1);
}

void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace {

int failures = 0;

void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
    ++failures;
  }
}

void check_eq(long long got, long long want, const char* what) { check(got == want, what, got, want); }

// A fresh directory under $TMPDIR or /tmp, removed by remove_dir() at the end.
std::string temp_dir() {
  const char* base = std::getenv("TMPDIR");
  if (base == nullptr || *base == '\0') base = "/tmp";
  std::string tmpl = std::string(base) + "/rover-rec-XXXXXX";
  std::vector<char> buf(tmpl.begin(), tmpl.end());
  buf.push_back('\0');
  if (mkdtemp(buf.data()) == nullptr) {
    fprintf(stderr, "mkdtemp failed\n");
    std::exit(1);
  }
  return std::string(buf.data());
}

void remove_dir(const std::string& dir) {
  const char* const names[4] = {"frames.bin", "frames.idx", "events.bin", "meta.txt"};
  for (int k = 0; k < 4; ++k) ::unlink((dir + "/" + names[k]).c_str());
  ::rmdir(dir.c_str());
}

// A frame's JPEG: a pattern that depends on the frame, so no two frames look alike.
std::vector<unsigned char> frame_of(int which, std::size_t size) {
  std::vector<unsigned char> v(size);
  for (std::size_t k = 0; k < size; ++k)
    v[k] = static_cast<unsigned char>((which * 131 + k * 17 + 5) & 0xFF);
  return v;
}

// An event's payload: a pattern that depends on the event.
std::vector<unsigned char> payload_of(int which, std::size_t size) {
  std::vector<unsigned char> v(size);
  for (std::size_t k = 0; k < size; ++k)
    v[k] = static_cast<unsigned char>((which * 37 + k * 11 + 1) & 0xFF);
  return v;
}

// Reads a whole file; the file's bytes, or an empty vector when it cannot be opened.
std::vector<unsigned char> read_file(const std::string& path) {
  std::vector<unsigned char> out;
  const int fd = ::open(path.c_str(), O_RDONLY);
  if (fd < 0) return out;
  unsigned char buf[4096];
  ssize_t n;
  while ((n = ::read(fd, buf, sizeof(buf))) > 0) out.insert(out.end(), buf, buf + n);
  ::close(fd);
  return out;
}

// Copies a file, at most len bytes of it.
bool copy_truncated(const std::string& from, const std::string& to, std::uint64_t len) {
  const int in = ::open(from.c_str(), O_RDONLY);
  if (in < 0) return false;
  const int out = ::open(to.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0666);
  if (out < 0) {
    ::close(in);
    return false;
  }
  unsigned char buf[4096];
  std::uint64_t left = len;
  bool ok = true;
  while (left > 0) {
    const std::size_t want = left < sizeof(buf) ? static_cast<std::size_t>(left) : sizeof(buf);
    const ssize_t n = ::read(in, buf, want);
    if (n <= 0) {
      ok = false;
      break;
    }
    ssize_t off = 0;
    while (off < n) {
      const ssize_t w = ::write(out, buf + off, static_cast<std::size_t>(n - off));
      if (w <= 0) {
        ok = false;
        break;
      }
      off += w;
    }
    if (!ok) break;
    left -= static_cast<std::uint64_t>(n);
  }
  ::close(in);
  ::close(out);
  return ok;
}

bool copy_file(const std::string& from, const std::string& to) {
  struct stat st;
  if (::stat(from.c_str(), &st) != 0) return false;
  return copy_truncated(from, to, static_cast<std::uint64_t>(st.st_size));
}

// Copies a recording, truncating one of its files to len bytes.
bool copy_recording(const std::string& from, const std::string& to, const char* file,
                    std::uint64_t len) {
  const char* const names[4] = {"frames.bin", "frames.idx", "events.bin", "meta.txt"};
  for (int k = 0; k < 4; ++k) {
    if (std::strcmp(names[k], file) == 0) {
      if (!copy_truncated(from + "/" + names[k], to + "/" + names[k], len)) return false;
    } else if (!copy_file(from + "/" + names[k], to + "/" + names[k])) {
      return false;
    }
  }
  return true;
}

// What the reader handed back, with the bytes copied out: Item.data is only valid until the next call.
struct Got {
  bool is_frame = false;
  std::int64_t boot_ns = 0;
  std::uint16_t kind = 0;
  std::size_t size = 0;
  std::vector<unsigned char> data;
};

std::vector<Got> read_all(rover::RecordingReader& r) {
  std::vector<Got> out;
  rover::Item it;
  while (r.next(it)) {
    Got g;
    g.is_frame = it.is_frame;
    g.boot_ns = it.boot_ns;
    g.kind = it.kind;
    g.size = it.size;
    if (it.size > 0) g.data.assign(it.data, it.data + it.size);
    out.push_back(g);
  }
  return out;
}

// 100 frames of varying sizes and 300 events, interleaved: per frame i the order is event 3i (its boot
// time ties the frame's, so the event must come first), frame i, event 3i+1, event 3i+2.
void round_trip_test() {
  const int kFrames = 100;
  const int kEvents = 300;

  std::vector<std::vector<unsigned char>> frames(kFrames);
  std::vector<std::size_t> sizes(kFrames);
  for (int i = 0; i < kFrames; ++i) {
    sizes[i] = 100 + static_cast<std::size_t>((i * 7919) % 49901);  // 100 .. 50000
    frames[i] = frame_of(i, sizes[i]);
  }

  struct Event {
    std::int64_t boot_ns = 0;
    std::uint16_t kind = 0;
    std::vector<unsigned char> payload;
  };
  std::vector<Event> events(kEvents);
  for (int i = 0; i < kFrames; ++i) {
    const std::int64_t base = 100000 + static_cast<std::int64_t>(i) * 100;
    events[3 * i].boot_ns = base;
    events[3 * i].kind = static_cast<std::uint16_t>(i % 8);
    events[3 * i].payload = payload_of(3 * i, 8 + static_cast<std::size_t>(i % 40));
    events[3 * i + 1].boot_ns = base + 1;
    events[3 * i + 1].kind = static_cast<std::uint16_t>((i + 3) % 8);
    events[3 * i + 1].payload = payload_of(3 * i + 1, 12 + static_cast<std::size_t>(i % 17));
    events[3 * i + 2].boot_ns = base + 50;
    events[3 * i + 2].kind = static_cast<std::uint16_t>((i + 5) % 8);
    events[3 * i + 2].payload = payload_of(3 * i + 2, 20 + static_cast<std::size_t>(i % 23));
  }

  std::string dir = temp_dir();
  {
    rover::RecordingWriter w;
    std::string err;
    check(w.open(dir, err), "round trip: open");
    check(w.meta("camera", "rovercam"), "round trip: meta camera");
    check(w.meta("rate", "15"), "round trip: meta rate");
    for (int i = 0; i < kFrames; ++i) {
      const std::int64_t base = 100000 + static_cast<std::int64_t>(i) * 100;
      check(w.frame(frames[i].data(), frames[i].size(), base, 200000 + base - 100000),
            "round trip: frame");
      for (int k = 0; k < 3; ++k) {
        const Event& e = events[3 * i + k];
        check(w.event(e.kind, e.boot_ns, e.payload.data(),
                      static_cast<std::uint32_t>(e.payload.size())),
              "round trip: event");
      }
    }
    check(w.flush(), "round trip: flush");
    std::uint64_t want = 9 + 16 + 8;  // format=1\n, camera=rovercam\n, rate=15\n
    for (int i = 0; i < kFrames; ++i) want += sizes[i] + 32;
    for (int k = 0; k < kEvents; ++k) want += events[k].payload.size() + 16;
    check_eq(static_cast<long long>(w.bytes_written()), static_cast<long long>(want),
             "round trip: bytes written");
    w.close();
  }

  {
    rover::RecordingReader r;
    std::string err;
    check(r.open(dir, err), "round trip: reader open");
    check_eq(static_cast<long long>(r.truncated()), 0, "round trip: nothing truncated");
    check(r.meta("camera") == "rovercam", "round trip: meta camera back");
    check(r.meta("rate") == "15", "round trip: meta rate back");
    check(r.meta("format") == "1", "round trip: format=1");
    check(r.meta("absent").empty(), "round trip: an absent key is empty");

    std::size_t n = 0;
    rover::Item it;
    while (r.next(it)) {
      const int i = static_cast<int>(n / 4);  // 4 items per frame: event, frame, event, event
      const int k = static_cast<int>(n % 4);
      const std::int64_t base = 100000 + static_cast<std::int64_t>(i) * 100;
      if (k == 1) {
        check(it.is_frame, "round trip: slot 1 is a frame");
        check_eq(it.boot_ns, base, "round trip: the frame's sensor boot time");
        check_eq(it.arrival_ns, 200000 + base - 100000, "round trip: the frame's arrival");
        check_eq(static_cast<long long>(it.size), static_cast<long long>(sizes[i]),
                 "round trip: the frame's size");
        check(it.size == sizes[i] && std::memcmp(it.data, frames[i].data(), it.size) == 0,
              "round trip: the frame's bytes");
      } else {
        const Event& e = events[3 * i + (k == 0 ? 0 : k - 1)];
        check(!it.is_frame, "round trip: the slot is an event");
        check_eq(it.boot_ns, e.boot_ns, "round trip: the event's boot time");
        check_eq(static_cast<long long>(it.kind), static_cast<long long>(e.kind),
                 "round trip: the event's kind");
        check_eq(static_cast<long long>(it.size), static_cast<long long>(e.payload.size()),
                 "round trip: the event's size");
        check(it.size == e.payload.size() &&
                  std::memcmp(it.data, e.payload.data(), it.size) == 0,
              "round trip: the event's bytes");
      }
      ++n;
    }
    check_eq(static_cast<long long>(n), kFrames * 4, "round trip: every item came back");
  }
  remove_dir(dir);
}

// An empty recording reads as zero items.
void empty_test() {
  std::string dir = temp_dir();
  {
    rover::RecordingWriter w;
    std::string err;
    check(w.open(dir, err), "empty: open");
    w.close();
  }
  {
    rover::RecordingReader r;
    std::string err;
    check(r.open(dir, err), "empty: reader open");
    rover::Item it;
    check(!r.next(it), "empty: no items");
    check_eq(static_cast<long long>(r.truncated()), 0, "empty: nothing truncated");
    check(r.meta("format") == "1", "empty: format=1 is still there");
  }
  remove_dir(dir);
}

// A second writer on a recording fails with a message; a reader on a missing directory fails too.
void open_error_test() {
  std::string dir = temp_dir();
  {
    rover::RecordingWriter w;
    std::string err;
    check(w.open(dir, err), "errors: the first writer opens");
    w.close();
  }
  {
    rover::RecordingWriter again;
    std::string err;
    check(!again.open(dir, err), "errors: a second writer on a recording fails");
    check(!err.empty(), "errors: the writer's failure has a message");
  }
  {
    rover::RecordingReader r;
    std::string err;
    check(!r.open(dir + "/nope", err), "errors: a missing directory fails");
    check(!err.empty(), "errors: the reader's failure has a message");
  }
  remove_dir(dir);
}

// A recording cut short: every complete item before the cut comes back, the cut record is counted.
void truncation_test() {
  const std::vector<unsigned char> f0 = frame_of(0, 100);
  const std::vector<unsigned char> f1 = frame_of(1, 200);
  const std::vector<unsigned char> f2 = frame_of(2, 300);
  const std::vector<unsigned char> e0 = payload_of(0, 20);
  const std::vector<unsigned char> e1 = payload_of(1, 30);

  // The whole recording, in the order the reader must return it.
  struct Want {
    bool is_frame;
    std::int64_t boot_ns;
    std::uint16_t kind;
    std::size_t size;
    const unsigned char* data;
    int frame;  // the frame's index, or -1 for an event
    int event;  // the event's index, or -1 for a frame
  };
  const Want full[] = {
      {true, 1000, 0, f0.size(), f0.data(), 0, -1},
      {false, 1500, 3, e0.size(), e0.data(), -1, 0},
      {true, 3000, 0, f1.size(), f1.data(), 1, -1},
      {false, 3500, 5, e1.size(), e1.data(), -1, 1},
      {true, 5000, 0, f2.size(), f2.data(), 2, -1},
  };

  std::string base = temp_dir();
  {
    rover::RecordingWriter w;
    std::string err;
    check(w.open(base, err), "truncation: open");
    check(w.frame(f0.data(), f0.size(), 1000, 2000), "truncation: frame 0");
    check(w.event(3, 1500, e0.data(), static_cast<std::uint32_t>(e0.size())), "truncation: event 0");
    check(w.frame(f1.data(), f1.size(), 3000, 4000), "truncation: frame 1");
    check(w.event(5, 3500, e1.data(), static_cast<std::uint32_t>(e1.size())), "truncation: event 1");
    check(w.frame(f2.data(), f2.size(), 5000, 6000), "truncation: frame 2");
    w.close();
  }

  // file, cut length, frames still complete, events still complete, truncated records
  struct Cut {
    const char* file;
    std::uint64_t len;
    int frames;
    int events;
    std::uint64_t trunc;
  };
  const Cut cuts[] = {
      {"frames.bin", 600, 3, 2, 0},  // whole
      {"frames.bin", 599, 2, 2, 1},  // inside the last frame's bytes
      {"frames.bin", 450, 2, 2, 1},
      {"frames.bin", 300, 2, 2, 1},  // exactly at the last frame's start
      {"frames.bin", 299, 1, 2, 1},
      {"frames.bin", 100, 1, 2, 1},  // exactly at frame 1's start
      {"frames.bin", 99, 0, 2, 1},
      {"frames.idx", 96, 3, 2, 0},   // whole
      {"frames.idx", 95, 2, 2, 1},   // inside the last record
      {"frames.idx", 64, 2, 2, 0},
      {"frames.idx", 63, 1, 2, 1},
      {"frames.idx", 32, 1, 2, 0},
      {"frames.idx", 31, 0, 2, 1},
      {"frames.idx", 0, 0, 2, 0},
      {"events.bin", 82, 3, 2, 0},   // whole
      {"events.bin", 81, 3, 1, 1},   // inside the last payload
      {"events.bin", 46, 3, 1, 1},   // inside the last record's header
      {"events.bin", 36, 3, 1, 0},   // exactly at the last event's start
      {"events.bin", 35, 3, 0, 1},   // inside the first payload
      {"events.bin", 20, 3, 0, 1},   // inside the first header
      {"events.bin", 0, 3, 0, 0},
  };

  for (const Cut& cut : cuts) {
    std::string dir = temp_dir();
    check(copy_recording(base, dir, cut.file, cut.len), "truncation: copy");
    rover::RecordingReader r;
    std::string err;
    check(r.open(dir, err), "truncation: open");
    check_eq(static_cast<long long>(r.truncated()), static_cast<long long>(cut.trunc),
             "truncation: the truncated count");

    const std::vector<Got> got = read_all(r);
    std::vector<const Want*> want;
    for (const Want& e : full)
      if (e.frame < 0 ? e.event < cut.events : e.frame < cut.frames) want.push_back(&e);
    check_eq(static_cast<long long>(got.size()), static_cast<long long>(want.size()),
             "truncation: the complete items");
    for (std::size_t k = 0; k < got.size() && k < want.size(); ++k) {
      const Want& e = *want[k];
      check(got[k].is_frame == e.is_frame, "truncation: is_frame");
      check_eq(got[k].boot_ns, e.boot_ns, "truncation: boot_ns");
      check_eq(static_cast<long long>(got[k].kind), static_cast<long long>(e.kind),
               "truncation: kind");
      check_eq(static_cast<long long>(got[k].size), static_cast<long long>(e.size),
               "truncation: size");
      check(got[k].size == e.size && std::memcmp(got[k].data.data(), e.data, e.size) == 0,
            "truncation: the bytes");
    }
    remove_dir(dir);
  }
  remove_dir(base);
}

// The bytes on disk for one frame record and one event record, against literals.
void exact_bytes_test() {
  std::string dir = temp_dir();
  {
    rover::RecordingWriter w;
    std::string err;
    check(w.open(dir, err), "bytes: open");
    const unsigned char jpeg[4] = {0xAA, 0xBB, 0xCC, 0xDD};
    check(w.frame(jpeg, sizeof(jpeg), -123456789, 987654321), "bytes: frame");
    const unsigned char payload[3] = {0x01, 0x02, 0x03};
    check(w.event(0x1234, 1234567890123LL, payload, 3), "bytes: event");
    w.close();
  }

  const unsigned char want_idx[32] = {
      0xEB, 0x32, 0xA4, 0xF8, 0xFF, 0xFF, 0xFF, 0xFF,  // sensor_boot_ns = -123456789
      0xB1, 0x68, 0xDE, 0x3A, 0x00, 0x00, 0x00, 0x00,  // arrival_ns = 987654321
      0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  // offset = 0
      0x04, 0x00, 0x00, 0x00,                          // size = 4
      0x00, 0x00, 0x00, 0x00,                          // flags = 0
  };
  const std::vector<unsigned char> idx = read_file(dir + "/frames.idx");
  check_eq(static_cast<long long>(idx.size()), 32, "bytes: frames.idx size");
  check(idx.size() == sizeof(want_idx) && std::memcmp(idx.data(), want_idx, idx.size()) == 0,
        "bytes: the frame record");

  const unsigned char want_event[19] = {
      0xCB, 0x04, 0xFB, 0x71, 0x1F, 0x01, 0x00, 0x00,  // boot_ns = 1234567890123
      0x34, 0x12,                                      // kind = 0x1234
      0x00, 0x00,                                      // reserved = 0
      0x03, 0x00, 0x00, 0x00,                          // len = 3
      0x01, 0x02, 0x03,                                // payload
  };
  const std::vector<unsigned char> events = read_file(dir + "/events.bin");
  check_eq(static_cast<long long>(events.size()), 19, "bytes: events.bin size");
  check(events.size() == sizeof(want_event) &&
            std::memcmp(events.data(), want_event, events.size()) == 0,
        "bytes: the event record");

  remove_dir(dir);
}

// frame() and event() must not allocate: the count is taken after open() and must not move.
void allocation_test() {
  std::string dir = temp_dir();
  rover::RecordingWriter w;
  std::string err;
  check(w.open(dir, err), "alloc: open");

  std::vector<unsigned char> jpeg(4096);
  for (std::size_t k = 0; k < jpeg.size(); ++k)
    jpeg[k] = static_cast<unsigned char>(k * 7 + 3);
  unsigned char payload[64];
  for (std::size_t k = 0; k < sizeof(payload); ++k) payload[k] = static_cast<unsigned char>(k + 1);

  const std::size_t before = g_allocations;
  bool ok = true;
  for (int i = 0; i < 100; ++i) {
    ok = w.frame(jpeg.data(), jpeg.size(), 1000 + i, 2000 + i) && ok;
    ok = w.event(static_cast<std::uint16_t>(i), 3000 + i, payload, sizeof(payload)) && ok;
  }
  check(ok, "alloc: the calls succeed");
  check_eq(static_cast<long long>(g_allocations), static_cast<long long>(before),
           "alloc: no allocation in frame() or event()");
  w.close();
  remove_dir(dir);
}

// The reader leaves the caller's err untouched when open() succeeds, with or without a meta.txt.
void reader_err_test() {
  std::string dir = temp_dir();
  {
    rover::RecordingWriter w;
    std::string err;
    check(w.open(dir, err), "reader err: writer opens");
    w.close();
  }
  {
    rover::RecordingReader r;
    std::string err = "untouched";
    check(r.open(dir, err), "reader err: open with meta.txt");
    check(err == "untouched", "reader err: unchanged on success with meta.txt");
  }
  check(::unlink((dir + "/meta.txt").c_str()) == 0, "reader err: remove meta.txt");
  {
    rover::RecordingReader r;
    std::string err = "untouched";
    check(r.open(dir, err), "reader err: a missing meta.txt is allowed");
    check(err == "untouched", "reader err: unchanged on success without meta.txt");
    check(r.meta("format").empty(), "reader err: no meta without meta.txt");
  }
  remove_dir(dir);
}

// A writer opened again on a second directory counts bytes from 0, and error() is empty after a clean
// open.
void reopen_test() {
  std::string d1 = temp_dir();
  std::string d2 = temp_dir();
  rover::RecordingWriter w;
  std::string err;
  check(w.open(d1, err), "reopen: first open");
  check_eq(static_cast<long long>(w.bytes_written()), 9, "reopen: the first recording starts at 9");
  const std::vector<unsigned char> jpeg = frame_of(1, 100);
  check(w.frame(jpeg.data(), jpeg.size(), 1, 2), "reopen: a frame");
  check_eq(static_cast<long long>(w.bytes_written()), 9 + 100 + 32, "reopen: the first recording's bytes");
  check(w.open(d2, err), "reopen: open on a second directory");
  check_eq(static_cast<long long>(w.bytes_written()), 9, "reopen: bytes_written starts from 9 again");
  check(w.error().empty(), "reopen: no error after a clean open");
  check(w.frame(jpeg.data(), jpeg.size(), 1, 2), "reopen: a frame in the second recording");
  check_eq(static_cast<long long>(w.bytes_written()), 9 + 100 + 32, "reopen: the second recording's bytes");
  w.close();

  rover::RecordingReader r;
  check(r.open(d2, err), "reopen: the second recording reads");
  rover::Item it;
  check(r.next(it) && it.is_frame && it.size == 100, "reopen: its frame is there");
  check(!r.next(it), "reopen: and only that");
  remove_dir(d1);
  remove_dir(d2);
}

// A frame size over 4 GiB is refused, never truncated into the 32-bit field. The size is a lie about
// a small buffer: the refusal comes before any byte is read.
void oversized_frame_test() {
  if (sizeof(std::size_t) < 8) return;
  std::string dir = temp_dir();
  rover::RecordingWriter w;
  std::string err;
  check(w.open(dir, err), "oversized: open");
  unsigned char small[16] = {1, 2, 3};
  const std::uint64_t before = w.bytes_written();
  const std::size_t huge = (std::size_t{1} << 32) + 5;  // would have been recorded as 5
  check(!w.frame(small, huge, 1, 2), "oversized: refused");
  check(!w.error().empty(), "oversized: error() says why");
  check_eq(static_cast<long long>(w.bytes_written()), static_cast<long long>(before),
           "oversized: nothing counted");
  check(!w.frame(small, sizeof(small), 1, 2), "oversized: the writer has failed");
  w.close();
  remove_dir(dir);
}

// Every call on a writer that is not open returns false and returns promptly: after a failed open()
// (a directory that already holds a recording, one that cannot be created) and on a writer never
// opened. alarm() turns a hang into a failed run.
void not_open_calls(rover::RecordingWriter& w, const char* what) {
  const std::string label = what;
  unsigned char b[8] = {1, 2, 3};
  check(!w.frame(b, sizeof(b), 1, 2), (label + ": frame() is refused").c_str());
  check(!w.event(1, 2, b, sizeof(b)), (label + ": event() is refused").c_str());
  check(!w.meta("k", "v"), (label + ": meta() is refused").c_str());
  check(!w.flush(), (label + ": flush() is refused").c_str());
}

void failed_open_test() {
  alarm(10);
  std::string dir = temp_dir();
  {
    rover::RecordingWriter first;
    std::string err;
    check(first.open(dir, err), "failed open: the first writer opens");
    first.close();
  }
  {
    rover::RecordingWriter w;
    std::string err;
    check(!w.open(dir, err), "failed open: a recording is not reusable");
    check(!w.error().empty(), "failed open: error() is set (existing recording)");
    not_open_calls(w, "existing recording");
  }
  {
    // A path under a regular file cannot be created.
    rover::RecordingWriter w;
    std::string err;
    check(!w.open(dir + "/frames.bin/sub", err), "failed open: a path under a file fails");
    check(!w.error().empty(), "failed open: error() is set (cannot create)");
    not_open_calls(w, "uncreatable directory");
  }
  {
    // A failed open after a good one leaves the writer unusable too.
    std::string d2 = temp_dir();
    rover::RecordingWriter w;
    std::string err;
    check(w.open(d2, err), "failed open: a good open");
    check(!w.open(dir, err), "failed open: then a failing one");
    not_open_calls(w, "failed reopen");
    remove_dir(d2);
  }
  {
    rover::RecordingWriter w;  // never opened
    not_open_calls(w, "never opened");
    w.close();
  }
  remove_dir(dir);
  alarm(0);
}

// A relative directory is created where it says, not under the root (make_dirs once turned "a/b" into
// "/a/b"): the test works in a directory of its own and leaves it as it found it.
void relative_path_test() {
  alarm(10);
  const std::string base = temp_dir();
  char cwd[4096];
  if (getcwd(cwd, sizeof cwd) == nullptr || chdir(base.c_str()) != 0) {
    fprintf(stderr, "cannot enter %s\n", base.c_str());
    std::exit(1);
  }
  {
    rover::RecordingWriter w;
    std::string err;
    check(w.open("rel/sub/rec", err), (std::string("relative path: opens: ") + err).c_str());
    check(w.frame(reinterpret_cast<const unsigned char*>("x"), 1, 5, 6), "relative path: a frame");
    w.close();
  }
  struct stat st;
  check(stat("rel/sub/rec/frames.bin", &st) == 0 && st.st_size == 1, "relative path: frames.bin is where it was asked for");
  check(stat("/rel", &st) != 0, "relative path: nothing was made under the root");
  rover::RecordingReader r;
  std::string err;
  check(r.open("rel/sub/rec", err), "relative path: reads back");
  if (chdir(cwd) != 0) std::exit(1);
  remove_dir(base + "/rel/sub/rec");
  ::rmdir((base + "/rel/sub").c_str());
  ::rmdir((base + "/rel").c_str());
  ::rmdir(base.c_str());
  alarm(0);
}

}  // namespace

int main() {
  round_trip_test();
  empty_test();
  open_error_test();
  truncation_test();
  exact_bytes_test();
  allocation_test();
  reader_err_test();
  reopen_test();
  oversized_frame_test();
  failed_open_test();
  relative_path_test();
  if (failures) {
    fprintf(stderr, "pi/vision/recording: %d failed\n", failures);
    return 1;
  }
  printf("pi/vision/recording: ok\n");
  return 0;
}