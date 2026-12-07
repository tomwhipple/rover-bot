// Host test of the control messages the explorer writes and reads (pi/slam/explore_wire.hpp). No protobuf, zenoh or
// OpenCV in the build.
//
//   test_explore_wire             the checks below; exit 0 when they pass
//   test_explore_wire --emit      one line per case on stdout for sim/tests/test_explore_wire.py:
//                                   req  <controller_id> <action> <label> <seq> <time_ns> <synced> <hex>
//                                   int  <controller_id> <linear> <angular> <pan> <seq> <time_ns> <synced> <hex>
//                                   home <controller_id> <seq> <time_ns> <synced> <hex>
//                                   stop <sender_id> <reason> <seq> <time_ns> <synced> <hex>
//                                 (floats as hex floats, exact; "-" for an empty string); that test decodes the bytes
//                                 with robo-control's generated Python classes and compares them, byte for byte, with
//                                 what the library serialises for the same message
//   test_explore_wire --decode    reads "<kind> <hex>" lines (cs = ControlState, ev = Event, st = State) on stdin and
//                                 prints what the readers made of each, for the same test
//
// Checked here: a buffer that is too small gives 0 and never a partial message; the largest message fits
// kMaxOutBytes; the readers refuse truncated messages, and read what the writers' bytes say.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "explore_wire.hpp"

namespace {

using namespace rover::slam;
namespace ew = rover::slam::explore_wire;

int failures = 0;
void check(bool ok, const char* what, double got = 0, double want = 0) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s (got %.9g, want %.9g)\n", what, got, want);
    ++failures;
  }
}

std::string hex(const unsigned char* b, std::size_t n) {
  static const char* d = "0123456789abcdef";
  std::string s;
  for (std::size_t i = 0; i < n; ++i) {
    s += d[b[i] >> 4];
    s += d[b[i] & 15];
  }
  return s;
}

const char* dash(const char* s) { return *s ? s : "-"; }

void emit() {
  const char* ids[] = {"roverslam-explore", "a", "x-0123456789012345678901234567890123456789"};
  const char* labels[] = {"explorer", "", "a_label_that_is_far_longer_than_the_thirty-two_byte_limit"};
  const char* reasons[] = {"", "operator_pressed_stop", "a_reason_that_is_far_longer_than_the_sixty-four_byte_limit_of_the_field,_much_longer"};
  const std::uint64_t times[] = {0, 1, 1765000000123456789ULL, 127, 128, 16384};
  const std::uint64_t seqs[] = {0, 1, 127, 128, 300000};
  unsigned char buf[ew::kMaxOutBytes];
  std::size_t k = 0;
  for (const char* id : ids) {
    for (const char* label : labels) {
      ew::Stamp st;
      st.source_time_ns = times[k % 6];
      st.synced = (k & 1) != 0;
      st.seq = seqs[k % 5];
      ++k;
      for (const std::uint32_t act : {ew::kActionTake, ew::kActionRelease}) {
        const std::size_t n = ew::encode_control_request(id, act, label, st, buf, sizeof buf);
        std::printf("req %s %u %s %llu %llu %d %s\n", dash(id), act, dash(label), static_cast<unsigned long long>(st.seq),
                    static_cast<unsigned long long>(st.source_time_ns), st.synced ? 1 : 0, hex(buf, n).c_str());
      }
    }
    const float lin[] = {0.0f, 0.5f, -0.4f, 0.123456f, 1.0f, -1.0f};
    const float ang[] = {0.0f, -0.55f, 0.55f, 0.01f, 1.0f, -1.0f};
    const float pan[] = {0.0f, 70.0f, -70.0f, 12.5f, 75.0f, -0.0f};
    for (int j = 0; j < 6; ++j) {
      ew::Stamp st;
      st.source_time_ns = times[j];
      st.synced = (j & 1) != 0;
      st.seq = seqs[j % 5];
      const std::size_t n = ew::encode_intent(id, lin[j], ang[j], pan[j], st, buf, sizeof buf);
      std::printf("int %s %a %a %a %llu %llu %d %s\n", dash(id), static_cast<double>(lin[j]), static_cast<double>(ang[j]),
                  static_cast<double>(pan[j]), static_cast<unsigned long long>(st.seq), static_cast<unsigned long long>(st.source_time_ns),
                  st.synced ? 1 : 0, hex(buf, n).c_str());
    }
    ew::Stamp st;
    st.source_time_ns = 1765000000123456789ULL;
    st.synced = true;
    st.seq = 9;
    std::size_t n = ew::encode_home(id, st, buf, sizeof buf);
    std::printf("home %s %llu %llu 1 %s\n", dash(id), 9ULL, 1765000000123456789ULL, hex(buf, n).c_str());
    for (const char* reason : reasons) {
      n = ew::encode_stop(id, reason, st, buf, sizeof buf);
      std::printf("stop %s %s 9 1765000000123456789 1 %s\n", dash(id), dash(reason), hex(buf, n).c_str());
    }
  }
}

bool unhex(const std::string& s, unsigned char* out, std::size_t* n) {
  if (s.size() % 2) return false;
  *n = s.size() / 2;
  for (std::size_t i = 0; i < *n; ++i) out[i] = static_cast<unsigned char>(std::strtoul(s.substr(2 * i, 2).c_str(), nullptr, 16));
  return true;
}

void decode() {
  char kind[8], h[8192];
  while (std::scanf("%7s %8191s", kind, h) == 2) {
    unsigned char b[4096];
    std::size_t n = 0;
    unhex(h, b, &n);
    if (!std::strcmp(kind, "cs")) {
      ew::ControlStateIn c;
      const bool ok = ew::decode_control_state(b, n, &c);
      std::printf("cs %d %s %u %d\n", ok ? 1 : 0, dash(c.holder_id), c.holder_role, c.stopped ? 1 : 0);
    } else if (!std::strcmp(kind, "ev")) {
      ew::EventIn e;
      const bool ok = ew::decode_event(b, n, &e);
      std::printf("ev %d %s %u\n", ok ? 1 : 0, dash(e.code), e.severity);
    } else {
      ew::StateStatusIn s;
      const bool ok = ew::decode_state_status(b, n, &s);
      std::printf("st %d %s %d %d %d %d %d %a %a\n", ok ? 1 : 0, dash(s.mode), s.no_link, s.low_pack, s.slowed, s.cmd_timeout,
                  s.at_home, static_cast<double>(s.pack_v), static_cast<double>(s.link_age_ms));
    }
  }
}

void checks() {
  unsigned char buf[ew::kMaxOutBytes];
  ew::Stamp st;
  st.source_time_ns = 1765000000123456789ULL;
  st.synced = true;
  st.seq = 300000;
  const char* longid = "x-0123456789012345678901234567890123456789";
  const char* longlabel = "a label that is far longer than the thirty-two byte limit";
  const char* longreason = "a reason that is far longer than the sixty-four byte limit of the field, much longer";
  const std::size_t a = ew::encode_control_request(longid, ew::kActionTake, longlabel, st, buf, sizeof buf);
  const std::size_t b = ew::encode_intent(longid, -1.0f, -1.0f, -75.0f, st, buf, sizeof buf);
  const std::size_t c = ew::encode_stop(longid, longreason, st, buf, sizeof buf);
  check(a > 0 && a <= ew::kMaxOutBytes, "the largest request fits", static_cast<double>(a), ew::kMaxOutBytes);
  check(b > 0 && b <= ew::kMaxOutBytes, "the largest intent fits", static_cast<double>(b), ew::kMaxOutBytes);
  check(c > 0 && c <= ew::kMaxOutBytes, "the largest stop fits", static_cast<double>(c), ew::kMaxOutBytes);
  // a buffer that is too small: 0, never a partial message
  for (std::size_t cap = 0; cap < b; ++cap) {
    check(ew::encode_intent(longid, 0.5f, 0.1f, 0.0f, st, buf, cap) == 0, "a too-small buffer gives 0", static_cast<double>(cap), 0);
    if (failures) break;
  }
  // the readers refuse a truncated message and read a whole one
  const char* id = "someone";
  unsigned char m[64];
  std::size_t n = 0;
  m[n++] = 0x12;  // field 2, string
  m[n++] = static_cast<unsigned char>(std::strlen(id));
  std::memcpy(m + n, id, std::strlen(id));
  n += std::strlen(id);
  m[n++] = 0x18;  // field 3, varint: role
  m[n++] = 0x01;
  m[n++] = 0x30;  // field 6: stopped
  m[n++] = 0x01;
  ew::ControlStateIn cs;
  check(ew::decode_control_state(m, n, &cs), "a ControlState reads");
  check(!std::strcmp(cs.holder_id, id) && cs.holder_role == 1 && cs.stopped, "its fields");
  check(!ew::decode_control_state(m, n - 1, &cs), "a truncated ControlState is refused");
  check(!ew::decode_control_state(m, 4, &cs), "a ControlState cut inside a string is refused");
  ew::EventIn ev;
  check(ew::decode_event(nullptr, 0, &ev) && ev.code[0] == '\0', "an empty Event reads as no code");
  ew::StateStatusIn ss;
  check(!ew::decode_state_status(m, 3, &ss), "a truncated State is refused");
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 1 && !std::strcmp(argv[1], "--emit")) {
    emit();
    return 0;
  }
  if (argc > 1 && !std::strcmp(argv[1], "--decode")) {
    decode();
    return 0;
  }
  checks();
  if (failures == 0) std::printf("test_explore_wire: ok\n");
  return failures == 0 ? 0 : 1;
}
