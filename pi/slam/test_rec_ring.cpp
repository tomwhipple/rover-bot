// pi/slam/test_rec_ring.cpp: roverslam's ring (rec_ring.hpp, rover-bot#163) against robo-control's rules (robo/record.py,
// robo/testing/record_fake.py):
//   * numbering: Header.seq from 1 per topic and Header.stream on every message, the Header's other fields and the rest of the
//     message unchanged (a message with no Header gets one);
//   * the ring: bounded by its bytes, its index and its age, the oldest first, each topic's seq contiguous from its oldest held;
//     a message a reply could never carry is not kept;
//   * rec/replay: a range inside the ring, partly older than it (from its oldest), all older (nothing, oldest_seq says so),
//     another stream (known_stream false and nothing else), in the future, open at the top (to_seq 0), an unknown topic;
//     at most 256 KiB of messages a reply, `more` when cut, and the next reply from where it stopped gives the rest;
//   * the pacer: 2 MB/s;
//   * rec/status: each topic by name with its newest, oldest held and its time; a run's first message from its pre-roll.
//   * publishing and answering on two threads at once.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "rec_ring.hpp"

using namespace rover::slam;
using rover::slam::rec::wire::Field;

namespace {

int g_fail = 0;
#define CHECK(c)                                                       \
  do {                                                                 \
    if (!(c)) {                                                        \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
      ++g_fail;                                                        \
    }                                                                  \
  } while (0)

constexpr std::uint64_t kStream = 1765600000000000ull;
constexpr std::uint64_t kT0 = 1765600000000000000ull;

// A message as the encoders make one: Header {source_time_ns, synced, seq (their own)} and a body of n bytes (field 2).
std::vector<unsigned char> message(std::uint64_t t_ns, std::size_t n, unsigned char fill, std::uint64_t own_seq = 0) {
  std::vector<unsigned char> out(n + 64);
  unsigned char hb[40];
  pb_out::Writer h(hb, sizeof hb);
  h.varint_field(1, t_ns);
  h.bool_field(2, true);
  h.varint_field(3, own_seq);
  pb_out::Writer w(out.data(), out.size());
  w.message_header(1, h.size());
  w.raw(reinterpret_cast<const char*>(hb), h.size());
  std::vector<unsigned char> body(n, fill);
  w.bytes_field(2, body.data(), body.size());
  out.resize(w.size());
  return out;
}

struct Reply {
  std::string topic;
  std::uint64_t stream = 0, oldest = 0, newest = 0;
  bool known = false, more = false;
  std::vector<std::vector<unsigned char>> messages;
  bool has_header = false;
};

Reply decode_reply(const unsigned char* d, std::size_t n) {
  Reply r;
  std::size_t i = 0;
  Field f;
  while (rec::wire::next(d, n, &i, &f)) {
    if (f.num == 1 && f.type == 2) r.has_header = true;
    else if (f.num == 2 && f.type == 2) r.topic.assign(reinterpret_cast<const char*>(d + f.value), f.end - f.value);
    else if (f.num == 3) r.stream = f.v;
    else if (f.num == 4) r.known = f.v != 0;
    else if (f.num == 5) r.oldest = f.v;
    else if (f.num == 6) r.newest = f.v;
    else if (f.num == 7 && f.type == 2) r.messages.emplace_back(d + f.value, d + f.end);
    else if (f.num == 8) r.more = f.v != 0;
  }
  CHECK(i == n);
  return r;
}

struct Publisher {
  rec::Ring& ring;
  std::vector<unsigned char> out = std::vector<unsigned char>(65536);
  std::size_t last = 0;
  std::size_t put(int topic, const std::vector<unsigned char>& m, std::uint64_t t_ns) {
    last = ring.publish(topic, m.data(), m.size(), t_ns, out.data(), out.size());
    return last;
  }
};

Reply ask(rec::Ring& ring, const std::string& topic, std::uint64_t stream, std::uint64_t from, std::uint64_t to, std::size_t* carried = nullptr) {
  rec::wire::Request req;
  req.topic = topic;
  req.stream = stream;
  req.from_seq = from;
  req.to_seq = to;
  std::vector<unsigned char> out(rec::kReplyBufBytes);
  unsigned char hb[16];
  pb_out::Writer h(hb, sizeof hb);
  h.varint_field(1, kT0);
  const std::size_t n = ring.answer(req, hb, h.size(), out.data(), out.size(), carried);
  CHECK(n > 0);
  Reply r = decode_reply(out.data(), n);
  CHECK(r.has_header);
  return r;
}

std::vector<std::uint64_t> seqs(const Reply& r) {
  std::vector<std::uint64_t> s;
  for (const auto& m : r.messages) s.push_back(rec::wire::header_of(m.data(), m.size()).seq);
  return s;
}

std::vector<std::uint64_t> range(std::uint64_t a, std::uint64_t b) {
  std::vector<std::uint64_t> s;
  for (std::uint64_t k = a; k <= b; ++k) s.push_back(k);
  return s;
}

void test_stamp() {
  const std::vector<unsigned char> m = message(kT0 + 5, 40, 0xab, 99);
  std::vector<unsigned char> out(256);
  const std::size_t n = rec::wire::stamp(m.data(), m.size(), 7, kStream, out.data(), out.size());
  CHECK(n > 0);
  const rec::wire::HeaderInfo h = rec::wire::header_of(out.data(), n);
  CHECK(h.found && h.seq == 7 && h.stream == kStream && h.source_time_ns == kT0 + 5);
  // The body after the Header is unchanged, byte for byte.
  std::size_t i = 0;
  Field a, b;
  CHECK(rec::wire::next(m.data(), m.size(), &i, &a));
  std::size_t j = 0;
  CHECK(rec::wire::next(out.data(), n, &j, &b));
  CHECK(m.size() - i == n - j && std::memcmp(m.data() + i, out.data() + j, n - j) == 0);
  // The Header's fields in order: 1, 2, 3, 5 (the encoders' own seq replaced, the synced flag kept).
  std::size_t k = b.value;
  Field g;
  std::vector<std::uint32_t> nums;
  while (rec::wire::next(out.data(), b.end, &k, &g)) nums.push_back(g.num);
  CHECK((nums == std::vector<std::uint32_t>{1, 2, 3, 5}));
  // Stamping again gives the same bytes (rec/ messages come numbered already).
  std::vector<unsigned char> again(256);
  const std::size_t n2 = rec::wire::stamp(out.data(), n, 7, kStream, again.data(), again.size());
  CHECK(n2 == n && std::memcmp(again.data(), out.data(), n) == 0);
  // No Header: one is put first.
  const unsigned char bare[] = {0x12, 0x02, 'h', 'i'};
  const std::size_t n3 = rec::wire::stamp(bare, sizeof bare, 1, kStream, out.data(), out.size());
  const rec::wire::HeaderInfo h3 = rec::wire::header_of(out.data(), n3);
  CHECK(h3.found && h3.seq == 1 && h3.stream == kStream);
  CHECK(std::memcmp(out.data() + n3 - sizeof bare, bare, sizeof bare) == 0);
  // Too small an output, or a message that does not parse: 0.
  CHECK(rec::wire::stamp(m.data(), m.size(), 7, kStream, out.data(), 10) == 0);
  const unsigned char bad[] = {0x12, 0x09, 'h'};
  CHECK(rec::wire::stamp(bad, sizeof bad, 1, kStream, out.data(), out.size()) == 0);
}

void test_wrap_and_cap() {
  // A ring of 8 KiB: 300-byte messages on two topics wrap it many times.
  rec::Ring ring(kStream, 8192, rec::kRingNs, 1024);
  Publisher p{ring};
  const int a = ring.topic_id("rec/events"), b = ring.topic_id("pose");
  CHECK(a == 0 && b == 1 && ring.topic_id("rec/events") == 0);
  std::size_t biggest = 0;
  for (int k = 0; k < 500; ++k) {
    const int t = k % 3 == 0 ? b : a;
    CHECK(p.put(t, message(kT0 + static_cast<std::uint64_t>(k) * 1000000, 280 + k % 40, static_cast<unsigned char>(k)), kT0 + static_cast<std::uint64_t>(k) * 1000000) > 0);
    const rec::RingStats s = ring.stats();
    CHECK(s.bytes <= 8192);
    biggest = std::max(biggest, s.bytes);
  }
  const rec::RingStats s = ring.stats();
  CHECK(s.kept == 500 && s.dropped_full > 400 && s.dropped_old == 0);
  CHECK(biggest > 8192 - 2 * 330);  // (what a wrap leaves at the end of the buffer is at most one message)
  // What is held of each topic is contiguous from its oldest to the newest published, each message as it was stamped.
  for (const char* topic : {"rec/events", "pose"}) {
    const Reply r = ask(ring, topic, kStream, 1, 0);
    CHECK(r.known && r.oldest > 1 && !r.more);
    CHECK(seqs(r) == range(r.oldest, r.newest));
    for (const auto& m : r.messages) CHECK(rec::wire::header_of(m.data(), m.size()).stream == kStream);
  }
  CHECK(ask(ring, "rec/events", kStream, 1, 0).newest + ask(ring, "pose", kStream, 1, 0).newest == 500);
  // The index bounds it too: 8 entries of tiny messages.
  rec::Ring small(kStream, 1 << 20, rec::kRingNs, 8);
  Publisher q{small};
  const int t = small.topic_id("pose");
  for (int k = 0; k < 20; ++k) q.put(t, message(kT0 + static_cast<std::uint64_t>(k), 10, 1), kT0 + static_cast<std::uint64_t>(k));
  CHECK(small.stats().entries == 8);
  const Reply r = ask(small, "pose", kStream, 1, 0);
  CHECK(r.oldest == 13 && r.newest == 20 && seqs(r) == range(13, 20));
  // A message a reply could never carry is numbered and published, but not kept.
  rec::Ring big(kStream, 1 << 20);
  Publisher bp{big};
  const int bt = big.topic_id("map/tiles");
  bp.out.resize(std::size_t{300} * 1024);
  CHECK(bp.put(bt, message(kT0, 10, 1), kT0) > 0);
  CHECK(bp.put(bt, message(kT0, std::size_t{260} * 1024, 2), kT0) > 0);
  CHECK(rec::wire::header_of(bp.out.data(), bp.last).seq == 2);
  CHECK(bp.put(bt, message(kT0, 10, 3), kT0) > 0);
  CHECK(big.stats().not_kept == 1);
  const Reply rb = ask(big, "map/tiles", kStream, 1, 3);
  CHECK(seqs(rb) == (std::vector<std::uint64_t>{1, 3}) && !rb.more);
}

void test_age() {
  rec::Ring ring(kStream, 1 << 20, 10000000000LL);  // 10 s
  Publisher p{ring};
  const int t = ring.topic_id("rec/events");
  for (int k = 0; k < 30; ++k) p.put(t, message(0, 50, 1), kT0 + static_cast<std::uint64_t>(k) * 1000000000ull);  // one a second
  const Reply r = ask(ring, "rec/events", kStream, 1, 0);
  CHECK(r.oldest == 20 && r.newest == 30 && seqs(r) == range(20, 30));  // t = 19..29 s: 29 - 10 = 19
  CHECK(ring.stats().dropped_old == 19);
  CHECK(ring.seconds() > 9.99 && ring.seconds() < 10.01);
}

void test_replay_ranges() {
  rec::Ring ring(kStream, std::size_t{64} * 1024);
  Publisher p{ring};
  const int ev = ring.topic_id("rec/events");
  const int po = ring.topic_id("pose");
  for (int k = 0; k < 400; ++k) {
    const std::uint64_t t = kT0 + static_cast<std::uint64_t>(k) * 10000000ull;
    p.put(k % 2 == 0 ? ev : po, message(t, 300, static_cast<unsigned char>(k)), t);
  }
  const Reply all = ask(ring, "rec/events", kStream, 1, 0);
  const std::uint64_t oldest = all.oldest, newest = all.newest;
  CHECK(newest == 200 && oldest > 50 && oldest < 150);
  // Inside the ring: exactly what was asked, as published.
  const Reply in = ask(ring, "rec/events", kStream, oldest + 10, oldest + 20);
  CHECK(in.known && !in.more && in.oldest == oldest && in.newest == newest && in.topic == "rec/events" && in.stream == kStream);
  CHECK(seqs(in) == range(oldest + 10, oldest + 20));
  CHECK(in.messages[0] == all.messages[10]);
  // Partly older than the ring: from its oldest (the logger marks what is below as "out of the ring").
  const Reply part = ask(ring, "rec/events", kStream, 1, oldest + 4);
  CHECK(part.known && part.oldest == oldest && seqs(part) == range(oldest, oldest + 4) && !part.more);
  // All of it older than the ring: nothing, and oldest_seq says why.
  const Reply gone = ask(ring, "rec/events", kStream, 1, oldest - 1);
  CHECK(gone.known && gone.messages.empty() && gone.oldest == oldest && !gone.more);
  // Another stream (the publisher restarted): known_stream false, nothing else.
  const Reply other = ask(ring, "rec/events", kStream - 1, oldest, 0);
  CHECK(!other.known && other.messages.empty() && other.oldest == 0 && other.newest == 0 && other.topic == "rec/events" &&
        other.stream == kStream - 1);
  // In the future: nothing yet, with what the ring holds.
  const Reply future = ask(ring, "rec/events", kStream, newest + 1, newest + 10);
  CHECK(future.known && future.messages.empty() && future.oldest == oldest && future.newest == newest && !future.more);
  // Open at the top, and from 0 (as from 1).
  CHECK(seqs(ask(ring, "pose", kStream, 0, 0)) == range(ask(ring, "pose", kStream, 1, 0).oldest, 200));
  // A range upside down: nothing.
  CHECK(ask(ring, "pose", kStream, 190, 180).messages.empty());
  // A topic never published here: known stream, nothing held, nothing published.
  const Reply none = ask(ring, "map/keyframe", kStream, 1, 0);
  CHECK(none.known && none.oldest == 0 && none.newest == 0 && none.messages.empty());
}

void test_reply_cap() {
  rec::Ring ring(kStream, 4 << 20);
  Publisher p{ring};
  const int t = ring.topic_id("map/tiles");
  for (int k = 0; k < 40; ++k) p.put(t, message(kT0, std::size_t{30} * 1024, static_cast<unsigned char>(k)), kT0 + static_cast<std::uint64_t>(k));
  std::uint64_t from = 1;
  std::vector<std::uint64_t> got;
  int replies = 0;
  for (;;) {
    std::size_t carried = 0;
    const Reply r = ask(ring, "map/tiles", kStream, from, 0, &carried);
    ++replies;
    std::size_t sum = 0;
    for (const auto& m : r.messages) sum += m.size();
    CHECK(sum == carried && sum <= rec::kReplyMaxBytes);
    const std::vector<std::uint64_t> s = seqs(r);
    got.insert(got.end(), s.begin(), s.end());
    if (!r.more) break;
    CHECK(!s.empty());
    if (s.empty()) break;
    CHECK(sum + std::size_t{30} * 1024 + 64 > rec::kReplyMaxBytes);  // cut only when the next would not fit
    from = s.back() + 1;                                               // robo/record.py next_from
  }
  CHECK(got == range(1, 40));
  CHECK(replies == 5);  // 8 of about 30 KiB in each 256 KiB
}

void test_pacer() {
  rec::Pacer pacer;
  double now = 100.0, sent = 0;
  const double start = now;
  for (int k = 0; k < 20; ++k) {
    now += pacer.wait_s(now, rec::kReplyMaxBytes);
    sent += rec::kReplyMaxBytes;
  }
  // 20 replies: the first at once, the last 19 x 256 KiB / 2 MB/s later.
  CHECK(now - start > 19.0 * rec::kReplyMaxBytes / 2e6 - 1e-9 && now - start < 19.0 * rec::kReplyMaxBytes / 2e6 + 1e-9);
  CHECK((sent - rec::kReplyMaxBytes) / (now - start) <= 2e6 + 1);
  // After a pause the pacer owes nothing.
  CHECK(pacer.wait_s(now + 10.0, 1000) == 0.0);
  // Small replies close together wait their share.
  rec::Pacer small;
  CHECK(small.wait_s(0.0, 1000000) == 0.0 && std::abs(small.wait_s(0.1, 1000000) - 0.4) < 1e-9);
}

struct StatusTopic {
  std::string topic;
  std::uint64_t newest = 0, oldest = 0, oldest_ns = 0, run_first = 0;
};
struct Status {
  std::string run_id;
  std::vector<StatusTopic> topics;
  std::uint64_t bytes = 0, capacity = 0, replies = 0, stream = 0, seq = 0;
  std::int64_t boot = 0;
  float seconds = 0;
};

Status decode_status(const unsigned char* d, std::size_t n) {
  Status s;
  const rec::wire::HeaderInfo h = rec::wire::header_of(d, n);
  s.stream = h.stream;
  s.seq = h.seq;
  std::size_t i = 0;
  Field f;
  while (rec::wire::next(d, n, &i, &f)) {
    if (f.num == 2) s.boot = static_cast<std::int64_t>(f.v);
    else if (f.num == 3) s.run_id.assign(reinterpret_cast<const char*>(d + f.value), f.end - f.value);
    else if (f.num == 4) {
      StatusTopic t;
      std::size_t j = f.value;
      Field g;
      while (rec::wire::next(d, f.end, &j, &g)) {
        if (g.num == 1) t.topic.assign(reinterpret_cast<const char*>(d + g.value), g.end - g.value);
        else if (g.num == 2) t.newest = g.v;
        else if (g.num == 3) t.oldest = g.v;
        else if (g.num == 4) t.oldest_ns = g.v;
        else if (g.num == 5) t.run_first = g.v;
      }
      s.topics.push_back(t);
    } else if (f.num == 5) s.bytes = f.v;
    else if (f.num == 6) s.capacity = f.v;
    else if (f.num == 7) std::memcpy(&s.seconds, d + f.value, 4);
    else if (f.num == 8) s.replies = f.v;
  }
  return s;
}

// A RunRecord as rec_publish.hpp makes one: phase, run_id, start_utc_ns, pre_ns.
std::vector<unsigned char> run_record(int phase, const std::string& id, std::uint64_t start_utc, std::int64_t pre_ns) {
  std::vector<unsigned char> out(256);
  pb_out::Writer w(out.data(), out.size());
  w.varint_field(2, static_cast<std::uint64_t>(phase));
  w.string_field(3, id.data(), id.size());
  w.varint_field(8, start_utc);
  w.int64_field(9, pre_ns);
  out.resize(w.size());
  return out;
}

Status status_now(rec::Ring& ring, Publisher& p, int st, std::uint64_t t) {
  std::vector<unsigned char> buf(8192);
  const std::size_t n = ring.status(t, true, 42, buf.data(), buf.size());
  CHECK(n > 0);
  buf.resize(n);
  CHECK(p.put(st, buf, t) > 0);  // numbered and kept like any message
  return decode_status(p.out.data(), p.last);
}

void test_status_and_run() {
  rec::Ring ring(kStream, 1 << 20);
  Publisher p{ring};
  const int po = ring.topic_id("pose"), ev = ring.topic_id("rec/events"), run = ring.topic_id("rec/run"), st = ring.topic_id("rec/status");
  const int tr = ring.topic_id("rec/table/explore-trace");
  const std::uint64_t s = 1000000000ull;
  for (int k = 0; k < 100; ++k) {  // 10 s, a pose and a batch of events every 100 ms
    const std::uint64_t t = kT0 + static_cast<std::uint64_t>(k) * s / 10;
    p.put(po, message(t, 60, 1), t);
    p.put(ev, message(t, 600, 2), t);
  }
  Status a = status_now(ring, p, st, kT0 + 10 * s);
  CHECK(a.stream == kStream && a.seq == 1 && a.run_id.empty() && a.boot == 42);
  CHECK(a.topics.size() == 2 && a.topics[0].topic == "pose" && a.topics[1].topic == "rec/events");  // by name; rec/status not yet published
  CHECK(a.topics[0].newest == 100 && a.topics[0].oldest == 1 && a.topics[0].oldest_ns == kT0 && a.topics[0].run_first == 0);
  CHECK(a.capacity == (1u << 20) && a.bytes == ring.stats().bytes - p.last && a.seconds > 9.8f && a.seconds < 10.1f);
  // A run starts at 10 s with a 4 s pre-roll: each topic's record from 6 s (seq 61), rec/run's from its start, the trace's from its
  // first row.
  CHECK(p.put(run, run_record(1, "20261213-040000", kT0 + 10 * s, 4000000000LL), kT0 + 10 * s + 50000000) > 0);
  CHECK(ring.run_id() == "20261213-040000");
  Status b = status_now(ring, p, st, kT0 + 10 * s + 60000000);
  CHECK(b.run_id == "20261213-040000" && b.seq == 2);
  CHECK(b.topics.size() == 4);
  for (const StatusTopic& t : b.topics) {
    if (t.topic == "pose" || t.topic == "rec/events") CHECK(t.run_first == 61);
    if (t.topic == "rec/run") CHECK(t.run_first == 1 && t.newest == 1);
    if (t.topic == "rec/status") CHECK(t.run_first == 1 && t.newest == 1);  // (the first one was in the pre-roll)
  }
  p.put(tr, message(kT0 + 11 * s, 100, 3), kT0 + 11 * s);
  p.put(tr, message(kT0 + 12 * s, 100, 3), kT0 + 12 * s);
  Status c = status_now(ring, p, st, kT0 + 12 * s);
  CHECK(c.topics.size() == 5 && c.topics[4].topic == "rec/table/explore-trace" && c.topics[4].run_first == 1 && c.topics[4].newest == 2);
  // The run ends: no run on.
  p.put(run, run_record(2, "20261213-040000", kT0 + 10 * s, 4000000000LL), kT0 + 13 * s);
  Status d = status_now(ring, p, st, kT0 + 13 * s);
  CHECK(d.run_id.empty());
  for (const StatusTopic& t : d.topics) CHECK(t.run_first == 0);
  // Replies are counted.
  ring.count_reply(1000);
  CHECK(status_now(ring, p, st, kT0 + 14 * s).replies == 1);
}

void test_threads() {
  // The bus thread and the record's thread publish while the replay thread asks: every reply is a contiguous run of what was published.
  rec::Ring ring(kStream, std::size_t{256} * 1024);
  const int po = ring.topic_id("pose"), ev = ring.topic_id("rec/events");
  std::atomic<bool> stop{false};
  std::atomic<int> bad{0}, asked{0};
  std::thread asker([&] {
    while (!stop.load()) {
      const Reply r = ask(ring, asked.load() % 2 ? "pose" : "rec/events", kStream, 1, 0);
      const std::vector<std::uint64_t> s = seqs(r);
      if (!s.empty() && (s.front() != r.oldest || s != range(s.front(), s.back()))) ++bad;
      ++asked;
    }
  });
  std::thread a([&] {
    Publisher p{ring};
    for (int k = 0; k < 20000; ++k) p.put(po, message(kT0, 100, 1), kT0 + static_cast<std::uint64_t>(k) * 1000);
  });
  std::thread b([&] {
    Publisher p{ring};
    for (int k = 0; k < 5000; ++k) p.put(ev, message(kT0, 1500, 2), kT0 + static_cast<std::uint64_t>(k) * 4000);
  });
  a.join();
  b.join();
  stop.store(true);
  asker.join();
  CHECK(bad.load() == 0 && asked.load() > 0);
  CHECK(ask(ring, "pose", kStream, 1, 0).newest == 20000 && ask(ring, "rec/events", kStream, 1, 0).newest == 5000);
}

}  // namespace

int main() {
  test_stamp();
  test_wrap_and_cap();
  test_age();
  test_replay_ranges();
  test_reply_cap();
  test_pacer();
  test_status_and_run();
  test_threads();
  if (g_fail != 0) {
    std::fprintf(stderr, "test_rec_ring: %d failures\n", g_fail);
    return 1;
  }
  std::puts("test_rec_ring: ok");
  return 0;
}
