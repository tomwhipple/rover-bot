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

// ---- the explore director's messages (rover-bot#148) ----

struct OfferCase {
  const char* map_id;
  std::uint64_t decision;
  float wait_s;
  float x, y, yaw, t, path;
  ew::LimitsOut limits;
  std::size_t n;
  int variant;  // how the candidates are filled
  bool info = false;  // for_information
};

ExploreOffer make_offer(const OfferCase& k) {
  ExploreOffer o;
  o.decision_id = k.decision;
  o.wait_s = k.wait_s;
  o.for_information = k.info;
  o.x_m = k.x;
  o.y_m = k.y;
  o.yaw_rad = k.yaw;
  o.explore_time_s = k.t;
  o.path_m = k.path;
  o.n = k.n;
  for (std::size_t i = 0; i < k.n && i < kMaxOfferCandidates; ++i) {
    OfferCandidate& c = o.c[i];
    c.id = k.variant == 2 ? static_cast<std::uint32_t>(300 * (i + 1) + 7) : static_cast<std::uint32_t>(i + 1);
    c.x_m = 0.25f * static_cast<float>(i) - 1.5f;
    c.y_m = k.variant == 0 ? 0.0f : 0.5f * static_cast<float>(i) + 0.125f;
    c.size_m = 0.15f * static_cast<float>(i + 1);
    c.path_m = (i % 5 == 4) ? 0.0f : 0.3f + 0.7f * static_cast<float>(i);
    c.reachable = (i % 5 != 4);
    c.tries = k.variant == 0 ? 0 : static_cast<std::uint32_t>(i % 4);
    c.stops = k.variant == 0 ? 0 : static_cast<std::uint32_t>(i % 3);
    c.own_choice = i == 1 % (k.n ? k.n : 1);
    c.unknown_m2 = k.variant == 3 ? 0.25f * static_cast<float>(i) + 0.05f : 0.0f;
  }
  return o;
}

void emit_director() {
  ew::LimitsOut none;
  ew::LimitsOut ext;
  ext.has_box = true;
  ext.box_min_x = -0.2f;
  ext.box_min_y = -0.2f;
  ext.box_max_x = 3.2f;
  ext.box_max_y = 3.2f;
  ext.time_limit_s = 420.0f;
  ext.speed_cap_mps = 0.15f;
  ext.director = 2;
  ew::LimitsOut onb = ext;
  onb.director = 1;
  const OfferCase cases[] = {
      {"map-20261209-200000", 1, 12.0f, 0.5f, 1.5f, 0.0f, 0.0f, 0.0f, ext, 0, 0},
      {"map-20261209-200000", 2, 8.0f, 1.25f, -0.75f, -1.5707964f, 33.5f, 4.25f, ext, 3, 1},
      {"m", 130, 8.0f, -2.0f, 2.0f, 3.1415927f, 419.9f, 12.5f, onb, 12, 2},
      {"", 128, 12.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, none, 24, 1},
      {"map-20261209-200000", 7, 8.0f, 1.0f, 1.0f, 0.5f, 60.0f, 2.0f, ext, 5, 3},
      {"map-20261209-200000", 9, 0.0f, 0.75f, 0.25f, 0.25f, 45.0f, 3.0f, onb, 7, 1, true},   // for information (an on-board run's offer)
  };
  unsigned char buf[ew::kMaxCandidatesBytes];
  std::uint64_t seq = 1;
  for (const OfferCase& k : cases) {
    const ExploreOffer o = make_offer(k);
    ew::Stamp st;
    st.source_time_ns = 1765000000123456789ULL + seq;
    st.synced = (seq & 1) != 0;
    st.seq = seq * 211;
    ++seq;
    const std::size_t n = ew::encode_candidates(k.map_id, o, k.limits, st, buf, sizeof buf);
    std::printf("cand %s %llu %a %a %a %a %a %a %d %a %a %a %a %a %a %u %llu %llu %d %zu %d %d %s\n", dash(k.map_id), static_cast<unsigned long long>(k.decision),
                static_cast<double>(k.wait_s), static_cast<double>(k.x), static_cast<double>(k.y), static_cast<double>(k.yaw), static_cast<double>(k.t),
                static_cast<double>(k.path), k.limits.has_box ? 1 : 0, static_cast<double>(k.limits.box_min_x), static_cast<double>(k.limits.box_min_y),
                static_cast<double>(k.limits.box_max_x), static_cast<double>(k.limits.box_max_y), static_cast<double>(k.limits.time_limit_s),
                static_cast<double>(k.limits.speed_cap_mps), k.limits.director, static_cast<unsigned long long>(st.seq),
                static_cast<unsigned long long>(st.source_time_ns), st.synced ? 1 : 0, k.n, k.variant, k.info ? 1 : 0, hex(buf, n).c_str());
    for (std::size_t i = 0; i < k.n; ++i) {
      const OfferCandidate& c = o.c[i];
      std::printf("cc %u %a %a %a %a %d %u %u %d %a\n", c.id, static_cast<double>(c.x_m), static_cast<double>(c.y_m), static_cast<double>(c.size_m),
                  static_cast<double>(c.path_m), c.reachable ? 1 : 0, c.tries, c.stops, c.own_choice ? 1 : 0, static_cast<double>(c.unknown_m2));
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
    } else if (!std::strcmp(kind, "ch")) {
      ChoiceIn c;
      char map_id[80];
      const bool ok = ew::decode_choice(b, n, &c, map_id, sizeof map_id);
      std::printf("ch %d %llu %u %d %a %s %s %s\n", ok ? 1 : 0, static_cast<unsigned long long>(c.decision_id), c.candidate_id, c.end ? 1 : 0,
                  static_cast<double>(c.took_s), dash(c.director), dash(c.reason), dash(map_id));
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

  // the director's offer: the largest (24 candidates, every field set, a 64-character map id) fits, a too-small buffer gives 0
  ExploreOffer big;
  big.decision_id = 18446744073709551615ULL;
  big.wait_s = 60.0f;
  big.n = kMaxOfferCandidates;
  for (std::size_t i = 0; i < big.n; ++i) {
    OfferCandidate& c = big.c[i];
    c.id = 4294967295u;
    c.x_m = -123.456f;
    c.y_m = -123.456f;
    c.size_m = 99.9f;
    c.path_m = 99.9f;
    c.reachable = true;
    c.tries = 4294967295u;
    c.stops = 4294967295u;
    c.own_choice = true;
    c.unknown_m2 = 12.5f;
  }
  ew::LimitsOut lim;
  lim.has_box = true;
  lim.box_min_x = lim.box_min_y = -99.5f;
  lim.box_max_x = lim.box_max_y = 99.5f;
  lim.time_limit_s = 3600.0f;
  lim.speed_cap_mps = 0.4f;
  lim.director = 2;
  const std::string mid(64, 'm');
  unsigned char cb[ew::kMaxCandidatesBytes];
  const std::size_t big_n = ew::encode_candidates(mid.c_str(), big, lim, st, cb, sizeof cb);
  check(big_n > 0 && big_n <= ew::kMaxCandidatesBytes, "the largest offer fits", static_cast<double>(big_n), ew::kMaxCandidatesBytes);
  for (std::size_t cap = 0; cap < big_n; cap += 37) {
    unsigned char small[1600];
    check(ew::encode_candidates(mid.c_str(), big, lim, st, small, cap) == 0, "a too-small buffer gives 0 (an offer)", static_cast<double>(cap), 0);
    if (failures) break;
  }

  // ExploreChoice: fields in any order, an unknown field skipped, a truncated message refused
  const unsigned char ch[] = {0x12, 0x02, 'q', '4',               // director
                              0x18, 0x07,                          // decision 7
                              0x20, 0x03,                          // candidate 3
                              0x32, 0x03, 'o', 'k', '.',          // reason
                              0x3d, 0x00, 0x00, 0x80, 0x3f,       // took_s 1.0
                              0x42, 0x02, 'm', '1',               // map_id
                              0x78, 0x05};                         // an unknown varint field 15
  ChoiceIn ci;
  char mp[16];
  check(ew::decode_choice(ch, sizeof ch, &ci, mp, sizeof mp), "a choice reads");
  check(ci.decision_id == 7 && ci.candidate_id == 3 && !ci.end && ci.took_s == 1.0f, "its numbers");
  check(!std::strcmp(ci.director, "q4") && !std::strcmp(ci.reason, "ok.") && !std::strcmp(mp, "m1"), "its words");
  check(!ew::decode_choice(ch, sizeof ch - 1, &ci, mp, sizeof mp), "a truncated choice is refused");
  check(ew::decode_choice(nullptr, 0, &ci, mp, sizeof mp) && ci.decision_id == 0 && mp[0] == '\0', "an empty choice reads as no opinion");
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 1 && !std::strcmp(argv[1], "--emit")) {
    emit();
    return 0;
  }
  if (argc > 1 && !std::strcmp(argv[1], "--emit-director")) {
    emit_director();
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
