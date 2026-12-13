// pi/slam/test_rec_publish.cpp: the run's record on the bus (rec_publish.hpp, rover-bot#163) against the files it is written beside.
//
// A synthetic run is recorded the way roverslam records one: frames, IMU reports, bus messages and stream notes through the
// recorder thread (recorder.hpp) into a whole-process recording (RunWriter, frames.bin/frames.idx/events.bin), while the
// publisher's own thread is pumped beside it; the tables are written through tee_open() and the odometry's rows handed over as
// main.cpp does. The published messages, decoded here, must give back:
//   * events.bin byte for byte (rec/events, in order, each batch's count and first/last times right);
//   * frames.idx row for row (rec/frames: times and sizes; the CRC of each frame's bytes in frames.bin; the camera's seq; the pan
//     where the fusion gave one, flag bit 1 where it did not; flag bit 0 where the stream gave no sensor time);
//   * each table line for line, its header as `columns`, the rows tagged with their run;
//   * rec/run's start and end with their lines;
// with Header.stream set and Header.seq 1, 2, 3... on every topic, and every message under 32 KiB. A queue that is full drops
// and counts, and never waits.
//
// `--emit DIR` also writes each published message to DIR/<n>-<topic with / as _>.pb and the recording to DIR/rec/, for
// sim/tests/test_rec_wire.py, which reads them with robo-control's generated classes.
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <thread>
#include <vector>

#include "crc32.hpp"
#include "rec_publish.hpp"
#include "recorder.hpp"
#include "run_recording.hpp"
#include "state_decode.hpp"

using namespace rover::slam;

namespace {

int g_fail = 0;
void check(bool ok, const char* what, long long got = 0, long long want = 0) {
  if (!ok) {
    ++g_fail;
    std::fprintf(stderr, "FAIL: %s (got %lld, want %lld)\n", what, got, want);
  }
}

struct Msg {
  int topic;
  std::vector<unsigned char> bytes;
};

std::string slurp(const std::string& path) {
  std::string out;
  std::FILE* f = std::fopen(path.c_str(), "rb");
  if (f == nullptr) return out;
  char b[65536];
  std::size_t n;
  while ((n = std::fread(b, 1, sizeof b, f)) > 0) out.append(b, n);
  std::fclose(f);
  return out;
}

std::vector<std::string> lines_of(const std::string& text) {
  std::vector<std::string> out;
  std::size_t at = 0;
  while (at < text.size()) {
    const std::size_t e = text.find('\n', at);
    if (e == std::string::npos) break;
    out.push_back(text.substr(at, e - at));
    at = e + 1;
  }
  return out;
}

std::uint64_t rng = 0x9e3779b97f4a7c15ull;
std::uint32_t rnd() {
  rng ^= rng << 13;
  rng ^= rng >> 7;
  rng ^= rng << 17;
  return static_cast<std::uint32_t>(rng >> 11);
}

// ---- a small reader of what was published ----
struct Header {
  std::uint64_t source_time_ns = 0, seq = 0, stream = 0;
};
using pb_detail::Reader;

bool read_header(const unsigned char* d, std::size_t n, Header* h) {
  Reader r{d, d + n};
  std::uint32_t f, w;
  while (r.p < r.end) {
    if (!r.tag(&f, &w)) return false;
    std::uint64_t v = 0;
    if (w != 0) {
      if (!r.skip(w)) return false;
      continue;
    }
    if (!r.varint(&v)) return false;
    if (f == 1) h->source_time_ns = v;
    else if (f == 3) h->seq = v;
    else if (f == 5) h->stream = v;
  }
  return true;
}

// The fields of one message: varints by number, length-delimited ones (each occurrence) by number.
struct Fields {
  Header header;
  std::map<std::uint32_t, std::uint64_t> v;
  std::map<std::uint32_t, std::vector<std::string>> s;
};
bool read_fields(const std::vector<unsigned char>& m, Fields* out) {
  Reader r{m.data(), m.data() + m.size()};
  std::uint32_t f, w;
  while (r.p < r.end) {
    if (!r.tag(&f, &w)) return false;
    if (w == 0) {
      std::uint64_t v = 0;
      if (!r.varint(&v)) return false;
      out->v[f] = v;
    } else if (w == 2) {
      const unsigned char* d = nullptr;
      std::size_t n = 0;
      if (!r.bytes(&d, &n)) return false;
      if (f == 1) {
        if (!read_header(d, n, &out->header)) return false;
      } else {
        out->s[f].emplace_back(reinterpret_cast<const char*>(d), n);
      }
    } else if (!r.skip(w)) {
      return false;
    }
  }
  return true;
}
std::vector<std::uint64_t> packed_varints(const std::string& b) {
  std::vector<std::uint64_t> out;
  Reader r{reinterpret_cast<const unsigned char*>(b.data()), reinterpret_cast<const unsigned char*>(b.data()) + b.size()};
  std::uint64_t v;
  while (r.p < r.end && r.varint(&v)) out.push_back(v);
  return out;
}
std::vector<std::uint32_t> packed_fixed32(const std::string& b) {
  std::vector<std::uint32_t> out;
  for (std::size_t i = 0; i + 4 <= b.size(); i += 4) {
    std::uint32_t u = 0;
    for (int k = 0; k < 4; ++k) u |= static_cast<std::uint32_t>(static_cast<unsigned char>(b[i + k])) << (8 * k);
    out.push_back(u);
  }
  return out;
}
std::int64_t get64(const unsigned char* p) {
  std::uint64_t v = 0;
  for (int k = 0; k < 8; ++k) v |= static_cast<std::uint64_t>(p[k]) << (8 * k);
  return static_cast<std::int64_t>(v);
}

void make_dir(const std::string& d) { ::mkdir(d.c_str(), 0755); }

// ---- the synthetic run, recorded and published ----
void test_run(const std::string& emit) {
  char tmpl[] = "/tmp/test_rec_publish.XXXXXX";
  const char* base = emit.empty() ? ::mkdtemp(tmpl) : emit.c_str();
  check(base != nullptr, "a scratch directory");
  if (base == nullptr) return;
  make_dir(base);
  const std::string rec_dir = std::string(base) + "/rec";

  const std::uint64_t stream = 1765600000123456ull;
  rec::RecordPublisher pub(stream);
  rec::set_tap(&pub);
  pub.columns(rec::kOdom, kOdomCsvHeader, sizeof kOdomCsvHeader - 1);

  RunWriter writer;
  std::string err;
  check(writer.open_whole(rec_dir, err), "the recording opens");

  SpscRing<JpegSlot> frames(64);
  SpscRing<NoteMsg> notes(256);
  SpscRing<ImuMsg> imu(4096);
  SpscRing<BusMsg> bus(1024);
  RecorderQueues q;
  q.frames = &frames;
  q.notes = &notes;
  q.imu = &imu;
  q.bus = &bus;
  std::atomic<bool> done{false};
  RecorderStats rs;
  Recorder<RunWriter> recorder(writer, q, done, rs);
  std::thread rec_thread([&] { recorder.run(); });

  std::vector<Msg> got;
  const auto put = [&](int topic, const unsigned char* d, std::size_t n) {
    got.push_back(Msg{topic, std::vector<unsigned char>(d, d + n)});
    return true;
  };
  std::atomic<bool> pumping{true};
  std::int64_t fake_now = 1000000000;
  std::thread pump_thread([&] {
    while (pumping.load()) {
      pub.pump(put, fake_now, 1765600000000000000ull, true);
      fake_now += 7000000;  // 7 ms a pass: batches close on their periods
      std::this_thread::sleep_for(std::chrono::microseconds(300));
    }
  });

  // The tables: a run's explore-trace through the tee, odom rows as main.cpp hands them.
  const std::string run_id = "20261213-031500";
  std::FILE* trace = rec::tee_open(std::string(base) + "/explore-trace.csv", rec::kExploreTrace, run_id);
  check(trace != nullptr, "the trace opens");
  std::fputs("t_s,phase,x,y\n", trace);
  std::FILE* odom = std::fopen((std::string(base) + "/odom.csv").c_str(), "w");
  odom_csv_header(odom);

  rec::RunInfo start;
  start.phase = 1;
  start.run_id = run_id;
  start.kind = "explore";
  start.map_id = "lab";
  start.request_id = 7;
  start.start_boot_ns = 5000000000;
  start.start_utc_ns = 1765600005000000000ull;
  start.pre_ns = start.tail_ns = 4000000000;
  start.run = {{"recording", run_id}, {"state", "running"}, {"box", "none"}};
  start.meta = {{"format", "1"}, {"run_recording", run_id}};

  // Frames and events in the recorder's queues; the pan for two frames in three, now before and now after the frame.
  std::vector<std::int64_t> pan_t;
  std::vector<double> pan_v;
  std::map<std::int64_t, double> pan_of;
  const int kFrames = 120;
  std::int64_t t = 5000000000;
  int imu_n = 0, bus_n = 0, note_n = 0;
  for (int i = 0; i < kFrames; ++i) {
    if (i == 30) pub.run(start);
    for (int k = 0; k < 22; ++k) {  // about 330 IMU reports a second at 15 frames a second
      ImuMsg m{};
      m.t_ns = t + k * 3000000;
      m.kind = (k == 5 && i == 40) ? 1 : 0;
      m.report_id = static_cast<std::uint8_t>(k % 3 == 0 ? 0x08 : k % 3 == 1 ? 0x02 : 0x01);
      m.sequence = static_cast<std::uint8_t>(k);
      m.raw[0] = static_cast<std::int16_t>(rnd());
      m.v[0] = static_cast<float>(rnd() % 1000) / 1000.0f;
      m.restarts = 3;
      while (imu.size() > 4000) std::this_thread::sleep_for(std::chrono::microseconds(100));
      ImuMsg* s = imu.claim();
      check(s != nullptr, "an IMU slot");
      if (s == nullptr) continue;
      *s = m;
      imu.publish();
      ++imu_n;
    }
    if (i % 3 == 0) {
      BusMsg* b = bus.claim();
      if (b != nullptr) {
        b->t_ns = t + 1000000;
        b->kind = static_cast<std::uint16_t>(1 + (i / 3) % 4);
        b->len = static_cast<std::uint16_t>(20 + rnd() % 120);
        for (int k = 0; k < b->len; ++k) b->data[k] = static_cast<unsigned char>(rnd());
        bus.publish();
        ++bus_n;
      }
    }
    if (i % 25 == 0) {
      NoteMsg* n = notes.claim();
      if (n != nullptr) {
        n->t_ns = t + 2000000;
        n->kind = kEvStream;
        n->len = kStreamPayload;
        std::memset(n->data, 0, sizeof n->data);
        n->data[0] = static_cast<unsigned char>(i % 5);
        notes.publish();
        ++note_n;
      }
    }
    const bool no_sensor = i % 17 == 4;
    const std::int64_t ft = t + 33000000;
    const bool has_pan = i % 3 != 2;
    const double pan = (static_cast<double>(i) - 60.0) * 0.0123;
    if (has_pan && i % 2 == 0) pub.pan(ft, pan);  // the fusion ahead of the recorder
    while (frames.size() > 60) std::this_thread::sleep_for(std::chrono::microseconds(100));
    JpegSlot* f = frames.claim();
    check(f != nullptr, "a frame slot");
    if (f != nullptr) {
      f->sensor_boot_ns = ft;
      f->arrival_ns = ft + 41000000;
      f->seq = 1000 + static_cast<std::uint64_t>(i);
      f->camera_stream = 1765599999000000ull;
      f->no_sensor_time = no_sensor;
      f->size = 15000 + rnd() % 12000;
      for (std::uint32_t k = 0; k < f->size; ++k) f->data[k] = static_cast<unsigned char>(rnd());
      frames.publish();
    }
    if (has_pan) pan_of[ft] = pan;
    if (has_pan && i % 2 == 1) pub.pan(ft, pan);  // the recorder ahead of the fusion
    // the frame's odometry row, the way main.cpp hands it over (tagged with the run from frame 30 to 100)
    FrameResult r;
    r.t_ns = ft;
    r.index = static_cast<std::uint64_t>(i);
    r.odom.x = 0.01 * i;
    r.odom.flags = static_cast<std::uint32_t>(i % 4);
    char row[kOdomCsvRowMax];
    const std::size_t rn = odom_csv_format(row, sizeof row, r);
    std::fwrite(row, 1, rn, odom);
    pub.row(rec::kOdom, row, rn, i >= 30 && i < 100 ? run_id : std::string());
    if (i >= 30 && i < 100 && i % 2 == 0) {
      std::fprintf(trace, "%.3f,%s,%.3f,%.3f\n", static_cast<double>(ft) / 1e9, i % 4 == 0 ? "drive" : "turn", 0.01 * i, -0.02 * i);
      if (i % 6 == 0) std::fflush(trace);
    }
    if (i == 100) {
      std::fclose(trace);
      rec::RunInfo end = start;
      end.phase = 2;
      end.end_boot_ns = ft;
      end.end_reason = 7;
      end.end_text = "time limit";
      end.run.emplace_back("end_reason", "TIME_LIMIT");
      end.run[1].second = "ended";
      end.meta = {{"run_end_reason", "TIME_LIMIT"}};
      pub.run(end);
    }
    t += 66666666;
    if (i % 10 == 0) std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  std::fclose(odom);
  done.store(true);
  rec_thread.join();
  writer.close();
  pumping.store(false);
  pump_thread.join();
  pub.pump(put, fake_now + 5000000000LL, 1765600000000000000ull, true, true);
  rec::set_tap(nullptr);

  const rec::Stats st = pub.stats();
  check(st.dropped == 0, "nothing dropped in the run", static_cast<long long>(st.dropped), 0);
  check(st.put_failures == 0 && st.encode_failures == 0, "every message encoded and put");

  // ---- what was published, decoded ----
  std::uint64_t next_seq[rec::kTopics] = {};
  std::string events;
  std::uint64_t events_count = 0;
  std::vector<std::uint64_t> f_seq, f_sensor, f_arrival, f_size, f_pan, f_flags;
  std::vector<std::uint32_t> f_crc;
  std::map<int, std::vector<std::pair<std::string, std::string>>> rows;  // table -> (run id, row)
  std::map<int, std::string> columns;
  std::vector<Fields> runs;
  int n = 0;
  for (const Msg& m : got) {
    check(m.bytes.size() < 32768, "a message under 32 KiB", static_cast<long long>(m.bytes.size()), 32768);
    Fields fl;
    check(read_fields(m.bytes, &fl), "a message decodes");
    check(fl.header.stream == stream, "Header.stream");
    check(fl.header.seq == next_seq[m.topic] + 1, "Header.seq counts from 1 on each topic", static_cast<long long>(fl.header.seq),
          static_cast<long long>(next_seq[m.topic] + 1));
    next_seq[m.topic] = fl.header.seq;
    check(fl.header.source_time_ns != 0, "Header.source_time_ns");
    if (!emit.empty()) {
      std::string topic = rec::topic_name(m.topic);
      for (char& c : topic)
        if (c == '/') c = '_';
      char name[256];
      std::snprintf(name, sizeof name, "%s/%05d-%s.pb", base, n++, topic.c_str());
      std::FILE* o = std::fopen(name, "wb");
      std::fwrite(m.bytes.data(), 1, m.bytes.size(), o);
      std::fclose(o);
    }
    if (m.topic == rec::kTopicEvents) {
      check(fl.s[2].size() == 1 && fl.s[2][0] == rec::kEventsFormat, "the events' format");
      const std::string& b = fl.s[4].at(0);
      check(b.size() <= rec::kBatchBytes + 64, "an events batch near 16 KiB at the most", static_cast<long long>(b.size()));
      std::uint64_t c = 0;
      std::size_t at = 0;
      std::int64_t first = 0, last = 0;
      while (at + 16 <= b.size()) {
        const unsigned char* p = reinterpret_cast<const unsigned char*>(b.data()) + at;
        const std::int64_t et = get64(p);
        if (c == 0) first = et;
        last = et;
        const std::uint32_t len = static_cast<std::uint32_t>(p[12]) | static_cast<std::uint32_t>(p[13]) << 8 |
                                  static_cast<std::uint32_t>(p[14]) << 16 | static_cast<std::uint32_t>(p[15]) << 24;
        at += 16 + len;
        ++c;
      }
      check(at == b.size(), "the batch holds whole records");
      check(fl.v[3] == c, "RecordEvents.count", static_cast<long long>(fl.v[3]), static_cast<long long>(c));
      check(static_cast<std::int64_t>(fl.v[5]) == first && static_cast<std::int64_t>(fl.v[6]) == last, "first and last boot_ns");
      events += b;
      events_count += c;
    } else if (m.topic == rec::kTopicFrames) {
      check(fl.s[2].at(0) == "mast", "the camera");
      check(fl.v[3] == 1765599999000000ull, "camera_stream");
      for (std::uint64_t v : packed_varints(fl.s[4].at(0))) f_seq.push_back(v);
      for (std::uint64_t v : packed_varints(fl.s[5].at(0))) f_sensor.push_back(v);
      for (std::uint64_t v : packed_varints(fl.s[6].at(0))) f_arrival.push_back(v);
      for (std::uint64_t v : packed_varints(fl.s[7].at(0))) f_size.push_back(v);
      for (std::uint32_t v : packed_fixed32(fl.s[8].at(0))) f_crc.push_back(v);
      const std::vector<std::uint64_t> pans = fl.s.count(9) ? packed_varints(fl.s[9].at(0)) : std::vector<std::uint64_t>();
      for (std::uint64_t v : pans) f_pan.push_back(v);
      for (std::uint64_t v : packed_varints(fl.s[10].at(0))) f_flags.push_back(v);
    } else if (m.topic == rec::kTopicRun) {
      runs.push_back(fl);
    } else {
      const int tb = m.topic - rec::kTopicTable;
      check(fl.s[2].at(0) == rec::table_name(tb), "RecordRows.table");
      check(fl.s.count(3) == 1, "the header line in every message");
      if (fl.s.count(3)) {
        if (columns.count(tb)) check(columns[tb] == fl.s[3][0], "the same header line");
        columns[tb] = fl.s[3][0];
      }
      const std::string rid = fl.s.count(5) ? fl.s[5][0] : std::string();
      for (const std::string& r : fl.s[4]) rows[tb].emplace_back(rid, r);
    }
  }

  // events.bin, byte for byte
  const std::string ev_file = slurp(rec_dir + "/events.bin");
  check(!ev_file.empty(), "events.bin was written");
  check(events.size() == ev_file.size(), "the events' bytes", static_cast<long long>(events.size()), static_cast<long long>(ev_file.size()));
  check(events == ev_file, "rec/events gives events.bin byte for byte");
  check(events_count == static_cast<std::uint64_t>(imu_n + bus_n + note_n), "every event published", static_cast<long long>(events_count),
        imu_n + bus_n + note_n);

  // frames.idx, row for row
  const std::string idx = slurp(rec_dir + "/frames.idx");
  const std::string fbin = slurp(rec_dir + "/frames.bin");
  const std::size_t nf = idx.size() / 32;
  check(nf == static_cast<std::size_t>(kFrames), "frames recorded", static_cast<long long>(nf), kFrames);
  check(f_seq.size() == nf && f_sensor.size() == nf && f_arrival.size() == nf && f_size.size() == nf && f_crc.size() == nf &&
            f_flags.size() == nf && f_pan.size() == nf,
        "a row per frame", static_cast<long long>(f_seq.size()), static_cast<long long>(nf));
  for (std::size_t i = 0; i < nf && i < f_seq.size() && i < f_pan.size(); ++i) {
    const unsigned char* p = reinterpret_cast<const unsigned char*>(idx.data()) + 32 * i;
    const std::int64_t s = get64(p), a = get64(p + 8);
    const std::uint64_t off = static_cast<std::uint64_t>(get64(p + 16));
    const std::uint32_t sz = static_cast<std::uint32_t>(p[24]) | static_cast<std::uint32_t>(p[25]) << 8 | static_cast<std::uint32_t>(p[26]) << 16 |
                             static_cast<std::uint32_t>(p[27]) << 24;
    check(static_cast<std::int64_t>(f_sensor[i]) == s && static_cast<std::int64_t>(f_arrival[i]) == a && f_size[i] == sz, "a frame row's times and size");
    check(f_crc[i] == crc32(fbin.data() + off, sz), "a frame row's CRC is its bytes' in frames.bin");
    check(f_seq[i] == 1000 + i, "a frame row's camera seq", static_cast<long long>(f_seq[i]), static_cast<long long>(1000 + i));
    check(((f_flags[i] & 1u) != 0) == (i % 17 == 4), "flag bit 0: no sensor time");
    const bool has_pan = pan_of.count(s) != 0;
    check(((f_flags[i] & 2u) != 0) == !has_pan, "flag bit 1: no pan from the fusion", static_cast<long long>(f_flags[i]), has_pan ? 0 : 2);
    const std::int32_t mrad = static_cast<std::int32_t>((f_pan[i] >> 1) ^ (~(f_pan[i] & 1) + 1));
    if (has_pan) check(mrad == static_cast<std::int32_t>(std::lround(pan_of[s] * 1000.0)), "the pan at exposure", mrad, std::lround(pan_of[s] * 1000.0));
  }

  // the tables, line for line
  const std::vector<std::string> odom_lines = lines_of(slurp(std::string(base) + "/odom.csv"));
  check(columns[rec::kOdom] == odom_lines.at(0), "odom's header line");
  check(rows[rec::kOdom].size() + 1 == odom_lines.size(), "odom's rows", static_cast<long long>(rows[rec::kOdom].size()),
        static_cast<long long>(odom_lines.size() - 1));
  for (std::size_t i = 0; i < rows[rec::kOdom].size() && i + 1 < odom_lines.size(); ++i) {
    check(rows[rec::kOdom][i].second == odom_lines[i + 1], "an odom row, as in odom.csv");
    check(rows[rec::kOdom][i].first == (i >= 30 && i < 100 ? run_id : std::string()), "an odom row's run");
  }
  const std::vector<std::string> trace_lines = lines_of(slurp(std::string(base) + "/explore-trace.csv"));
  check(columns[rec::kExploreTrace] == trace_lines.at(0), "the trace's header line");
  check(rows[rec::kExploreTrace].size() + 1 == trace_lines.size(), "the trace's rows", static_cast<long long>(rows[rec::kExploreTrace].size()),
        static_cast<long long>(trace_lines.size() - 1));
  for (std::size_t i = 0; i < rows[rec::kExploreTrace].size() && i + 1 < trace_lines.size(); ++i) {
    check(rows[rec::kExploreTrace][i].second == trace_lines[i + 1], "a trace row, as in the file");
    check(rows[rec::kExploreTrace][i].first == run_id, "a trace row's run");
  }

  // rec/run
  check(runs.size() == 2, "a start and an end", static_cast<long long>(runs.size()), 2);
  if (runs.size() == 2) {
    check(runs[0].v[2] == 1 && runs[1].v[2] == 2, "RUN_START, then RUN_END");
    check(runs[0].s[3].at(0) == run_id && runs[1].s[3].at(0) == run_id, "the run's id");
    check(runs[0].s[14].size() == 3 && runs[1].s[14].size() == 4, "run.txt's lines", static_cast<long long>(runs[1].s[14].size()), 4);
    check(runs[1].v[12] == 7 && runs[1].s[13].at(0) == "time limit", "how it ended");
    check(runs[0].v[7] == 5000000000ull && runs[0].v[9] == 4000000000ull, "the start and the pre-roll");
  }
  if (emit.empty()) {
    for (const char* f : {"events.bin", "frames.bin", "frames.idx", "meta.txt"}) ::unlink((rec_dir + "/" + f).c_str());
    ::rmdir(rec_dir.c_str());
    for (const char* f : {"odom.csv", "explore-trace.csv"}) ::unlink((std::string(base) + "/" + f).c_str());
    ::rmdir(base);
  }
  std::printf("test_rec_publish: %zu messages (%zu frames, %llu events, %zu odom rows, %zu trace rows)\n", got.size(), nf,
              static_cast<unsigned long long>(events_count), rows[rec::kOdom].size(), rows[rec::kExploreTrace].size());
}

// A full queue drops and counts; the producer never waits.
void test_full_queue() {
  rec::RecordPublisher pub(1, 4096);
  unsigned char payload[100] = {};
  int pushed = 0;
  for (int i = 0; i < 200; ++i, ++pushed) pub.event(16, i, payload, sizeof payload);
  rec::Stats s = pub.stats();
  check(s.dropped > 0, "a full queue drops", static_cast<long long>(s.dropped), 1);
  check(s.items + s.dropped == static_cast<std::uint64_t>(pushed), "every item queued or counted");
  std::uint64_t records = 0;
  pub.pump(
      [&](int topic, const unsigned char* d, std::size_t n) {
        Fields f;
        read_fields(std::vector<unsigned char>(d, d + n), &f);
        if (topic == rec::kTopicEvents) records += f.v[3];
        return true;
      },
      0, 1, false, true);
  check(records == s.items, "what was queued is published", static_cast<long long>(records), static_cast<long long>(s.items));
  // after the pump, the queue takes items again
  pub.event(16, 1, payload, sizeof payload);
  check(pub.stats().items == s.items + 1, "the queue empties at the pump");
}

// Batches close at 100 ms (events) and 1 s (rows), and at 16 KiB.
void test_periods() {
  rec::RecordPublisher pub(1);
  std::vector<int> topics;
  const auto put = [&](int topic, const unsigned char*, std::size_t) {
    topics.push_back(topic);
    return true;
  };
  unsigned char p[20] = {};
  pub.event(16, 1, p, sizeof p);
  pub.row(rec::kOdom, "1,2\n", 4, "");
  pub.pump(put, 0, 1, true);
  check(topics.empty(), "nothing before its period");
  pub.pump(put, 99000000, 1, true);
  check(topics.empty(), "an events batch waits 100 ms");
  pub.pump(put, 100000000, 1, true);
  check(topics.size() == 1 && topics[0] == rec::kTopicEvents, "an events batch at 100 ms");
  pub.pump(put, 1000000000, 1, true);
  check(topics.size() == 2 && topics[1] == rec::kTopicTable + rec::kOdom, "a table batch at 1 s");
  unsigned char big[1000] = {};
  for (int i = 0; i < 40; ++i) pub.event(16, i, big, sizeof big);
  pub.pump(put, 1000000001, 1, true);
  check(topics.size() == 4, "40 KB of events: two batches closed at 16 KiB", static_cast<long long>(topics.size()), 4);
}

}  // namespace

int main(int argc, char** argv) {
  std::string emit;
  if (argc == 3 && std::strcmp(argv[1], "--emit") == 0) emit = argv[2];
  test_periods();
  test_full_queue();
  test_run(emit);
  if (g_fail != 0) {
    std::fprintf(stderr, "test_rec_publish: %d failures\n", g_fail);
    return 1;
  }
  std::puts("test_rec_publish: ok");
  return 0;
}
