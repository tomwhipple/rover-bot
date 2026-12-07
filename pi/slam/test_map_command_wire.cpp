// Host test of the console's map requests and the mapper's status (pi/slam/map_command_wire.hpp). No protobuf, zenoh or OpenCV in the build.
//
//   test_map_command_wire             the checks below; exit 0 when they pass
//   test_map_command_wire --emit      one line per MapStatus for sim/tests/test_map_command_wire.py:
//                                       st <map_id> <map_name> <saved_rev> <state> <activity> <end> <end_text> <refusal> <fk> <fl> <time> <path>
//                                          <has_box> <minx> <miny> <maxx> <maxy> <tl> <cap> <reply_to> <reply_kind> <reply_acc> <reply_ref> <reply_text>
//                                          <seq> <time_ns> <synced> <hex>
//                                     (floats as hex floats, exact; "-" for an empty string); that test decodes the bytes with robo-control's
//                                     generated Python classes and compares them, byte for byte, with what the library serialises
//   test_map_command_wire --decode    reads one hex MapCommand per line on stdin and prints what the reader made of it, for the same test
//
// Checked here: a buffer that is too small gives 0 and never a partial message; the largest status fits kMaxStatusBytes; the reader
// refuses truncated commands, cuts a long name and says so, and skips fields it does not know.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "map_command_wire.hpp"

namespace {

using namespace rover::slam;
namespace mw = rover::slam::map_wire;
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

// A string as hex bytes ("-" when empty): the texts have spaces.
std::string dash(const char* s) {
  const std::string h = hex(reinterpret_cast<const unsigned char*>(s), std::strlen(s));
  return h.empty() ? "-" : h;
}

struct Case {
  mw::StatusOut s;
  ew::Stamp st;
};

std::vector<Case> cases() {
  std::vector<Case> v;
  {  // idle, nothing known
    Case c;
    mw::set_text(c.s.map_id, mw::kMaxMapId, "map-20261207-010203");
    c.st.seq = 1;
    v.push_back(c);
  }
  {  // exploring, driving, with limits
    Case c;
    mw::set_text(c.s.map_id, mw::kMaxMapId, "m");
    c.s.state = mw::kStateExploring;
    c.s.activity = mw::kActDriving;
    c.s.frontiers_known = true;
    c.s.frontiers_left = 7;
    c.s.explore_time_s = 33.5f;
    c.s.path_m = 4.25f;
    c.s.has_box = true;
    c.s.box_min_x = -1.5f;
    c.s.box_min_y = -2.0f;
    c.s.box_max_x = 3.0f;
    c.s.box_max_y = 2.5f;
    c.s.time_limit_s = 120;
    c.s.speed_cap_mps = 0.1f;
    c.s.reply_to = 1765000000123ULL;
    c.s.reply_kind = mw::kCmdExplore;
    c.s.reply_accepted = true;
    mw::set_text(c.s.reply_text, mw::kMaxText, "exploring");
    c.st.seq = 300000;
    c.st.source_time_ns = 1765000000123456789ULL;
    c.st.synced = true;
    v.push_back(c);
  }
  {  // ended, done
    Case c;
    mw::set_text(c.s.map_id, mw::kMaxMapId, "m");
    mw::set_text(c.s.map_name, mw::kMaxName, "kitchen");
    c.s.saved_revision = 12;
    c.s.state = mw::kStateEnded;
    c.s.activity = mw::kActNone;
    c.s.end_reason = mw::kEndDone;
    mw::set_text(c.s.end_text, mw::kMaxText, "explored: no frontier left (0 frontiers, 0 unreachable)");
    c.s.frontiers_known = true;
    c.s.explore_time_s = 301.25f;
    c.s.path_m = 22.5f;
    c.st.seq = 128;
    v.push_back(c);
  }
  {  // a refused start
    Case c;
    mw::set_text(c.s.map_id, mw::kMaxMapId, "m");
    c.s.state = mw::kStateEnded;
    c.s.end_reason = mw::kEndRefused;
    c.s.refusal = mw::kRefControlHeld;
    mw::set_text(c.s.end_text, mw::kMaxText, "control is held by pad");
    c.s.reply_to = 5;
    c.s.reply_kind = mw::kCmdExplore;
    c.s.reply_refusal = mw::kRefControlHeld;
    mw::set_text(c.s.reply_text, mw::kMaxText, "control is held by pad");
    c.st.seq = 127;
    v.push_back(c);
  }
  {  // a save that was answered, an idle status
    Case c;
    mw::set_text(c.s.map_id, mw::kMaxMapId, "m");
    mw::set_text(c.s.map_name, mw::kMaxName, "hall way");
    c.s.saved_revision = 1ULL << 40;
    c.s.reply_to = 16384;
    c.s.reply_kind = mw::kCmdSaveMap;
    c.s.reply_accepted = true;
    mw::set_text(c.s.reply_text, mw::kMaxText, "saved");
    c.st.seq = 2;
    v.push_back(c);
  }
  {  // every string at its limit
    Case c;
    std::string big(200, 'x');
    mw::set_text(c.s.map_id, mw::kMaxMapId, big.c_str());
    mw::set_text(c.s.map_name, mw::kMaxName, big.c_str());
    mw::set_text(c.s.end_text, mw::kMaxText, big.c_str());
    mw::set_text(c.s.reply_text, mw::kMaxText, big.c_str());
    c.s.state = mw::kStateEnded;
    c.s.end_reason = mw::kEndOther;
    c.s.refusal = mw::kRefControlNotGranted;
    c.s.reply_refusal = mw::kRefBusy;
    c.s.frontiers_left = 100000;
    c.st.seq = 16384;
    c.st.source_time_ns = 127;
    v.push_back(c);
  }
  return v;
}

void emit() {
  unsigned char buf[mw::kMaxStatusBytes];
  for (const Case& c : cases()) {
    const mw::StatusOut& s = c.s;
    const std::size_t n = mw::encode_map_status(s, c.st, buf, sizeof buf);
    std::printf("st %s %s %llu %u %u %u %s %u %d %u %a %a %d %a %a %a %a %a %a %llu %u %d %u %s %llu %llu %d %s\n", dash(s.map_id).c_str(), dash(s.map_name).c_str(),
                static_cast<unsigned long long>(s.saved_revision), s.state, s.activity, s.end_reason, dash(s.end_text).c_str(), s.refusal,
                s.frontiers_known ? 1 : 0, s.frontiers_left, static_cast<double>(s.explore_time_s), static_cast<double>(s.path_m),
                s.has_box ? 1 : 0, static_cast<double>(s.box_min_x), static_cast<double>(s.box_min_y), static_cast<double>(s.box_max_x),
                static_cast<double>(s.box_max_y), static_cast<double>(s.time_limit_s), static_cast<double>(s.speed_cap_mps),
                static_cast<unsigned long long>(s.reply_to), s.reply_kind, s.reply_accepted ? 1 : 0, s.reply_refusal, dash(s.reply_text).c_str(),
                static_cast<unsigned long long>(c.st.seq), static_cast<unsigned long long>(c.st.source_time_ns), c.st.synced ? 1 : 0,
                hex(buf, n).c_str());
  }
}

bool unhex(const std::string& s, unsigned char* out, std::size_t* n) {
  if (s.size() % 2) return false;
  *n = s.size() / 2;
  for (std::size_t i = 0; i < *n; ++i) out[i] = static_cast<unsigned char>(std::strtoul(s.substr(2 * i, 2).c_str(), nullptr, 16));
  return true;
}

void decode() {
  char h[8192];
  while (std::scanf("%8191s", h) == 1) {
    unsigned char b[4096];
    std::size_t n = 0;
    unhex(h, b, &n);
    mw::CommandIn c;
    const bool ok = mw::decode_map_command(b, n, &c);
    const std::string name_hex = hex(reinterpret_cast<const unsigned char*>(c.name), std::strlen(c.name));
    const std::string req_hex = hex(reinterpret_cast<const unsigned char*>(c.requester), std::strlen(c.requester));
    std::printf("cmd %d %llu %u %d %a %a %a %a %a %a %s %s %d\n", ok ? 1 : 0, static_cast<unsigned long long>(c.request_id), c.kind,
                c.limits.has_box ? 1 : 0, static_cast<double>(c.limits.box_min_x), static_cast<double>(c.limits.box_min_y),
                static_cast<double>(c.limits.box_max_x), static_cast<double>(c.limits.box_max_y), static_cast<double>(c.limits.time_limit_s),
                static_cast<double>(c.limits.speed_cap_mps), name_hex.empty() ? "-" : name_hex.c_str(),
                req_hex.empty() ? "-" : req_hex.c_str(), c.name_cut ? 1 : 0);
  }
}

void checks() {
  unsigned char buf[mw::kMaxStatusBytes];
  const std::vector<Case> cs = cases();
  const Case& big = cs.back();
  const std::size_t n = mw::encode_map_status(big.s, big.st, buf, sizeof buf);
  check(n > 0 && n <= mw::kMaxStatusBytes, "the largest status fits", static_cast<double>(n), mw::kMaxStatusBytes);
  for (std::size_t cap = 0; cap < n; ++cap) {
    check(mw::encode_map_status(big.s, big.st, buf, cap) == 0, "a too-small buffer gives 0", static_cast<double>(cap), 0);
    if (failures) break;
  }
  // a command: field 2 requester, 3 id (varint), 4 kind, 5 limits {1 has_box, 2 minx float}, 6 name, 99 unknown
  const unsigned char m[] = {0x12, 0x03, 'a', '@', 'b', 0x18, 0x07, 0x20, 0x01, 0x2a, 0x07, 0x08, 0x01, 0x15, 0x00, 0x00, 0xc0, 0x3f,
                             0x32, 0x04, 'h', 'a', 'l', 'l', 0x98, 0x06, 0x05};
  mw::CommandIn c;
  check(mw::decode_map_command(m, sizeof m, &c), "a command reads");
  check(c.request_id == 7 && c.kind == mw::kCmdExplore && c.limits.has_box && c.limits.box_min_x == 1.5f, "its fields");
  check(!std::strcmp(c.name, "hall") && !std::strcmp(c.requester, "a@b") && !c.name_cut, "its strings");
  check(!mw::decode_map_command(m, sizeof m - 1, &c), "a truncated command is refused");
  check(!mw::decode_map_command(m, 4, &c), "a command cut inside a string is refused");
  check(mw::decode_map_command(nullptr, 0, &c) && c.kind == 0, "an empty command reads as no kind");
  // a name over the limit is cut and flagged
  unsigned char longname[320] = {0x32, 0xac, 0x02};  // 300 bytes
  std::memset(longname + 3, 'n', 300);
  check(mw::decode_map_command(longname, 303, &c) && c.name_cut && std::strlen(c.name) == mw::kMaxName, "a long name is cut and flagged");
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
  if (failures == 0) std::printf("test_map_command_wire: ok\n");
  return failures == 0 ? 0 : 1;
}
