// Host test of the console's map requests and the mapper's status (pi/slam/map_command_wire.hpp). No protobuf, zenoh or OpenCV in the build.
//
//   test_map_command_wire             the checks below; exit 0 when they pass
//   test_map_command_wire --emit      one line per MapStatus for sim/tests/test_map_command_wire.py:
//                                       st <map_id> <map_name> <saved_rev> <state> <activity> <end> <end_text> <refusal> <fk> <fl> <time> <path>
//                                          <has_box> <minx> <miny> <maxx> <maxy> <tl> <cap> <reply_to> <reply_kind> <reply_acc> <reply_ref> <reply_text>
//                                          <seq> <time_ns> <synced> <hex>
//                                     (floats as hex floats, exact; "-" for an empty string); that test decodes the bytes with robo-control's
//                                     generated Python classes and compares them, byte for byte, with what the library serialises;
//                                   then one line per MapStatus with off-limits rectangles or saved maps (robo-control#98):
//                                     sx <the same fields as st> <n_off> <rects> <n_saved> <names> <hex>
//                                     (rects: min_x,min_y,max_x,max_y of each, comma-joined hex floats; names: comma-joined hex; "-": none)
//   test_map_command_wire --decode    reads one hex MapCommand per line on stdin and prints what the reader made of it, for the same test
//                                     (after the name: <n_rects> <rects_over> <rects as above>)
//
// Checked here: a buffer that is too small gives 0 and never a partial message; the largest status (64 rectangles, 16 names at their
// limit) fits kMaxStatusBytes; the reader refuses truncated commands and rectangles, cuts a long name and says so, keeps 64 rectangles
// and flags more, and skips fields it does not know.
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

// Statuses with the fields robo-control#98 added: off-limits rectangles and saved maps' names.
std::vector<Case> cases_ext() {
  std::vector<Case> v;
  {  // idle, two rectangles, one with a corner at 0 (not written), two saved maps
    Case c;
    mw::set_text(c.s.map_id, mw::kMaxMapId, "m");
    c.s.n_off = 2;
    c.s.off_limits[0] = {0.0f, -0.5f, 1.25f, 0.3f};
    c.s.off_limits[1] = {-3.0f, 2.0f, -2.98f, 2.5f};
    c.s.n_saved = 2;
    mw::set_text(c.s.saved_maps[0], mw::kMaxName, "kitchen");
    mw::set_text(c.s.saved_maps[1], mw::kMaxName, "k\xc3\xa4" "che \xe2\x98\x83");
    c.s.reply_to = 9;
    c.s.reply_kind = mw::kCmdSetOffLimits;
    c.s.reply_accepted = true;
    mw::set_text(c.s.reply_text, mw::kMaxText, "2 off-limits rectangles in force");
    c.st.seq = 3;
    v.push_back(c);
  }
  {  // a refused set, no rectangles, one saved map
    Case c;
    mw::set_text(c.s.map_id, mw::kMaxMapId, "m");
    c.s.n_saved = 1;
    mw::set_text(c.s.saved_maps[0], mw::kMaxName, "hall");
    c.s.reply_to = 10;
    c.s.reply_kind = mw::kCmdSetOffLimits;
    c.s.reply_refusal = mw::kRefBadOffLimits;
    mw::set_text(c.s.reply_text, mw::kMaxText, "rectangle 3: a side is shorter than 0.02 m");
    c.st.seq = 4;
    v.push_back(c);
  }
  {  // the largest: every string at its limit, 64 rectangles, 16 names of 256 bytes
    Case c = cases().back();
    c.s.n_off = mw::kMaxRects;
    for (std::size_t i = 0; i < mw::kMaxRects; ++i)
      c.s.off_limits[i] = {-999.9f + static_cast<float>(i), -999.5f, 999.25f - static_cast<float>(i), 998.0f + 0.125f * static_cast<float>(i)};
    c.s.n_saved = mw::kMaxSavedMaps;
    std::string big;
    for (int k = 0; k < 64; ++k) big += "\xf0\x9f\x97\xba";  // 64 characters of 4 bytes: the most bytes a name has
    for (std::size_t i = 0; i < mw::kMaxSavedMaps; ++i) {
      big[big.size() - 1] = static_cast<char>(0x80 + i);  // each its own (still a 4-byte character)
      mw::set_text(c.s.saved_maps[i], mw::kMaxName, big.c_str());
    }
    c.st.seq = 5;
    v.push_back(c);
  }
  return v;
}

std::string rects_text(const mw::RectIn* r, std::size_t n) {
  if (n == 0) return "-";
  std::string t;
  char b[64];
  for (std::size_t i = 0; i < n; ++i) {
    const float v[4] = {r[i].min_x, r[i].min_y, r[i].max_x, r[i].max_y};
    for (int k = 0; k < 4; ++k) {
      std::snprintf(b, sizeof b, "%s%a", t.empty() ? "" : ",", static_cast<double>(v[k]));
      t += b;
    }
  }
  return t;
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
  for (const Case& c : cases_ext()) {
    const mw::StatusOut& s = c.s;
    const std::size_t n = mw::encode_map_status(s, c.st, buf, sizeof buf);
    std::string names;
    for (std::size_t i = 0; i < s.n_saved; ++i) names += (i ? "," : "") + dash(s.saved_maps[i]);
    std::printf("sx %s %s %llu %u %u %u %s %u %d %u %a %a %d %a %a %a %a %a %a %llu %u %d %u %s %llu %llu %d %zu %s %zu %s %s\n", dash(s.map_id).c_str(),
                dash(s.map_name).c_str(), static_cast<unsigned long long>(s.saved_revision), s.state, s.activity, s.end_reason, dash(s.end_text).c_str(),
                s.refusal, s.frontiers_known ? 1 : 0, s.frontiers_left, static_cast<double>(s.explore_time_s), static_cast<double>(s.path_m),
                s.has_box ? 1 : 0, static_cast<double>(s.box_min_x), static_cast<double>(s.box_min_y), static_cast<double>(s.box_max_x),
                static_cast<double>(s.box_max_y), static_cast<double>(s.time_limit_s), static_cast<double>(s.speed_cap_mps),
                static_cast<unsigned long long>(s.reply_to), s.reply_kind, s.reply_accepted ? 1 : 0, s.reply_refusal, dash(s.reply_text).c_str(),
                static_cast<unsigned long long>(c.st.seq), static_cast<unsigned long long>(c.st.source_time_ns), c.st.synced ? 1 : 0, s.n_off,
                rects_text(s.off_limits, s.n_off).c_str(), s.n_saved, names.empty() ? "-" : names.c_str(), hex(buf, n).c_str());
  }
}

bool unhex(const std::string& s, unsigned char* out, std::size_t* n) {
  if (s.size() % 2) return false;
  *n = s.size() / 2;
  for (std::size_t i = 0; i < *n; ++i) out[i] = static_cast<unsigned char>(std::strtoul(s.substr(2 * i, 2).c_str(), nullptr, 16));
  return true;
}

void decode() {
  static char h[32768];
  while (std::scanf("%32767s", h) == 1) {
    static unsigned char b[16384];
    std::size_t n = 0;
    unhex(h, b, &n);
    mw::CommandIn c;
    const bool ok = mw::decode_map_command(b, n, &c);
    const std::string name_hex = hex(reinterpret_cast<const unsigned char*>(c.name), std::strlen(c.name));
    const std::string req_hex = hex(reinterpret_cast<const unsigned char*>(c.requester), std::strlen(c.requester));
    std::printf("cmd %d %llu %u %d %a %a %a %a %a %a %s %s %d %zu %d %s\n", ok ? 1 : 0, static_cast<unsigned long long>(c.request_id), c.kind,
                c.limits.has_box ? 1 : 0, static_cast<double>(c.limits.box_min_x), static_cast<double>(c.limits.box_min_y),
                static_cast<double>(c.limits.box_max_x), static_cast<double>(c.limits.box_max_y), static_cast<double>(c.limits.time_limit_s),
                static_cast<double>(c.limits.speed_cap_mps), name_hex.empty() ? "-" : name_hex.c_str(),
                req_hex.empty() ? "-" : req_hex.c_str(), c.name_cut ? 1 : 0, c.n_rects, c.rects_over ? 1 : 0, rects_text(c.rects, c.n_rects).c_str());
  }
}

void checks() {
  unsigned char buf[mw::kMaxStatusBytes];
  {  // texts are cut at a UTF-8 character, never inside one (robo-control's protobuf refuses the whole status for a split character, rover-bot#164)
    char t[8];
    mw::set_text(t, 5, "abcd\xc3\xa9");
    check(!std::strcmp(t, "abcd"), "set_text: a 2-byte character that does not fit is left out whole");
    mw::set_text(t, 6, "abcd\xc3\xa9");
    check(!std::strcmp(t, "abcd\xc3\xa9"), "set_text: one that fits is kept");
    mw::set_text(t, 5, "a\xe2\x82\xac\xe2\x82\xac");
    check(!std::strcmp(t, "a\xe2\x82\xac"), "set_text: a 3-byte one cut after its first byte");
    check(rover::slam::explore_wire::clip("ab\xc3\xa9", 3) == 2 && rover::slam::explore_wire::clip("ab\xc3\xa9", 4) == 4 &&
              rover::slam::explore_wire::clip("abc", 9) == 3,
          "clip: at a character");
    mw::StatusOut s;
    std::string long_text(mw::kMaxReplyText - 1, 'x');
    long_text += "\xc3\xa9";
    mw::set_text(s.reply_text, mw::kMaxReplyText, long_text.c_str());  // (401 bytes: the last character does not fit)
    check(std::strlen(s.reply_text) == mw::kMaxReplyText - 1, "set_text: the reply's last character left out whole");
    const std::size_t n = mw::encode_map_status(s, rover::slam::explore_wire::Stamp{}, buf, sizeof buf);
    bool split = false;
    for (std::size_t i = 0; i + 1 < n; ++i) split = split || (buf[i] == 0xc3 && buf[i + 1] != 0xa9);
    check(n > 0 && !split, "encode_map_status: no split character in the status");
  }
  {  // JOIN_MAPS (9) "lab" + "hall" (MapCommand 9, 10), dry_run (11), load_joined (12), name "both" (6): read; a join without them reads as none
    const unsigned char jm[] = {0x20, 0x09, 0x32, 0x04, 'b', 'o', 't', 'h', 0x4a, 0x03, 'l', 'a', 'b', 0x52, 0x04, 'h', 'a', 'l', 'l', 0x58, 0x01, 0x60, 0x01};
    mw::CommandIn c;
    check(mw::decode_map_command(jm, sizeof jm, &c) && c.kind == mw::kCmdJoinMaps && !std::strcmp(c.join_a, "lab") && !std::strcmp(c.join_b, "hall") &&
              !std::strcmp(c.name, "both") && c.dry_run && c.load_joined && !c.join_a_cut && !c.join_b_cut,
          "a join command is read");
    const unsigned char bare[] = {0x20, 0x09};
    mw::CommandIn d;
    check(mw::decode_map_command(bare, sizeof bare, &d) && d.kind == mw::kCmdJoinMaps && d.join_a[0] == '\0' && !d.dry_run && !d.load_joined, "a bare join reads empty");
    check(!mw::decode_map_command(jm, sizeof jm - 8, &c), "a join cut inside a name is refused");
    // an operator's alignment: has_align (13), x 1.5 (14), y -0.5 (15), heading 0.25 (16); none in a join without it, and cut in a number: refused
    check(!d.has_align && d.align_x_m == 0 && d.align_y_m == 0 && d.align_heading_rad == 0, "a join without an alignment has none");
    const unsigned char ja[] = {0x20, 0x09, 0x68, 0x01, 0x75, 0, 0, 0xc0, 0x3f, 0x7d, 0, 0, 0, 0xbf, 0x85, 0x01, 0, 0, 0x80, 0x3e};
    check(mw::decode_map_command(ja, sizeof ja, &c) && c.has_align && c.align_x_m == 1.5f && c.align_y_m == -0.5f && c.align_heading_rad == 0.25f,
          "an alignment is read");
    check(!mw::decode_map_command(ja, sizeof ja - 2, &c), "an alignment cut inside a number is refused");
    const unsigned char at_zero[] = {0x20, 0x09, 0x68, 0x01};
    check(mw::decode_map_command(at_zero, sizeof at_zero, &c) && c.has_align && c.align_x_m == 0, "an alignment at zero is an alignment");
    // JOIN_AND_CONTINUE (10): A "lab" (9), no B (the map's own name), a dry run (11)
    const unsigned char jc[] = {0x20, 0x0a, 0x4a, 0x03, 'l', 'a', 'b', 0x58, 0x01};
    check(mw::decode_map_command(jc, sizeof jc, &c) && c.kind == mw::kCmdJoinAndContinue && mw::kCmdJoinAndContinue == 10 && !std::strcmp(c.join_a, "lab") &&
              c.join_b[0] == '\0' && c.dry_run && !c.load_joined,
          "a JOIN_AND_CONTINUE command is read");
    mw::StatusOut s;
    ew::Stamp st;
    const std::size_t n0 = mw::encode_map_status(s, st, buf, sizeof buf);
    s.join.request_id = 0;
    s.join.running = true;
    check(mw::encode_map_status(s, st, buf, sizeof buf) == n0, "no join asked: no report written (field 40 absent)");
  }
  {  // LOAD_MAP "hall" with MapCommand.at_home (8): read; without the field: false
    const unsigned char ah[] = {0x12, 0x03, 't', '@', 'c', 0x20, 0x06, 0x32, 0x04, 'h', 'a', 'l', 'l', 0x40, 0x01};
    mw::CommandIn c;
    check(mw::decode_map_command(ah, sizeof ah, &c) && c.kind == mw::kCmdLoadMap && c.at_home && !std::strcmp(c.name, "hall") && !std::strcmp(c.requester, "t@c"),
          "a load with at_home (8) is read");
    const unsigned char plain[] = {0x20, 0x06, 0x32, 0x04, 'h', 'a', 'l', 'l'};
    mw::CommandIn d;
    check(mw::decode_map_command(plain, sizeof plain, &d) && d.kind == mw::kCmdLoadMap && !d.at_home, "a load without it is not at home");
    mw::StatusOut s;
    ew::Stamp st;
    check(mw::encode_map_status(s, st, buf, sizeof buf) > 0, "a status encodes");
    mw::StatusOut u;
    u.map_unverified = true;
    unsigned char b2[mw::kMaxStatusBytes];
    const std::size_t n0 = mw::encode_map_status(s, st, buf, sizeof buf), n1 = mw::encode_map_status(u, st, b2, sizeof b2);
    check(n1 == n0 + 3 && b2[n1 - 3] == 0xf0 && b2[n1 - 2] == 0x01 && b2[n1 - 1] == 0x01, "map_unverified is field 30 (tag f0 01, value 1), written last, only when set",
          static_cast<double>(n1), static_cast<double>(n0 + 3));
  }
  const std::vector<Case> cs = cases_ext();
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

  // SET_OFF_LIMITS: id 9, kind 5, field 7 MapRect {1 min_x 0.5, 3 max_x 1.5, 4 max_y 2, 9 unknown} and an empty MapRect
  const unsigned char r[] = {0x18, 0x09, 0x20, 0x05, 0x3a, 0x11, 0x0d, 0x00, 0x00, 0x00, 0x3f, 0x1d, 0x00, 0x00, 0xc0, 0x3f, 0x25, 0x00, 0x00,
                             0x00, 0x40, 0x48, 0x01, 0x3a, 0x00};
  check(mw::decode_map_command(r, sizeof r, &c), "a SET_OFF_LIMITS reads");
  check(c.kind == mw::kCmdSetOffLimits && c.n_rects == 2 && !c.rects_over, "its rectangles", static_cast<double>(c.n_rects), 2);
  check(c.rects[0].min_x == 0.5f && c.rects[0].min_y == 0.0f && c.rects[0].max_x == 1.5f && c.rects[0].max_y == 2.0f, "the first");
  check(c.rects[1].min_x == 0.0f && c.rects[1].max_y == 0.0f, "the empty one");
  check(!mw::decode_map_command(r, sizeof r - 3, &c), "a command cut inside a rectangle is refused");
  unsigned char bad[sizeof r];
  std::memcpy(bad, r, sizeof r);
  bad[5] = 0x0e;  // the MapRect's length one too short: its last float is cut
  check(!mw::decode_map_command(bad, sizeof bad, &c), "a rectangle that does not parse refuses the command");
  // 64 rectangles are kept; a 65th is flagged (and the command still reads: the service refuses it)
  std::vector<unsigned char> many = {0x20, 0x05};
  for (int i = 0; i < 65; ++i) {
    const unsigned char one[] = {0x3a, 0x05, 0x0d, 0x00, 0x00, 0x80, 0x3f};  // min_x 1
    many.insert(many.end(), one, one + sizeof one);
  }
  check(mw::decode_map_command(many.data(), many.size() - 7, &c) && c.n_rects == 64 && !c.rects_over, "64 rectangles kept");
  check(mw::decode_map_command(many.data(), many.size(), &c) && c.n_rects == 64 && c.rects_over, "a 65th flagged");
}

// The explore director's part of the command and the status (rover-bot#148): reads one hex MapCommand per line, prints its limits' director.
void decode_director() {
  static char h[32768];
  while (std::scanf("%32767s", h) == 1) {
    static unsigned char b[16384];
    std::size_t n = 0;
    unhex(h, b, &n);
    mw::CommandIn c;
    const bool ok = mw::decode_map_command(b, n, &c);
    std::printf("dir %d %u\n", ok ? 1 : 0, c.limits.director);
  }
}

// One line per MapCommand read from stdin (hex): ah <read ok> <kind> <at_home 0|1> <requester>
void decode_at_home() {
  static char h[32768];
  while (std::scanf("%32767s", h) == 1) {
    static unsigned char b[16384];
    std::size_t n = 0;
    unhex(h, b, &n);
    mw::CommandIn c;
    const bool ok = mw::decode_map_command(b, n, &c);
    std::printf("ah %d %u %d %s\n", ok ? 1 : 0, c.kind, c.at_home ? 1 : 0, dash(c.requester).c_str());
  }
}

// MapStatus.map_unverified (30), both ways: su <0|1> <hex of the message>
void emit_unverified() {
  unsigned char buf[mw::kMaxStatusBytes];
  std::uint64_t seq = 1;
  for (const bool u : {false, true}) {
    mw::StatusOut s;
    mw::set_text(s.map_id, mw::kMaxMapId, "map-20261210-120000");
    s.map_unverified = u;
    ew::Stamp st;
    st.seq = seq++;
    st.source_time_ns = 1765000000123456789ULL;
    st.synced = true;
    const std::size_t n = mw::encode_map_status(s, st, buf, sizeof buf);
    std::printf("su %d %s\n", u ? 1 : 0, hex(buf, n).c_str());
  }
}

// One line per status: sd <map id hex> <director> <source> <reason hex> <decision> <candidate> <limits.director written> <hex of the message>
void emit_director() {
  struct K {
    std::uint32_t director, source;
    const char* reason;
    std::uint64_t decision;
    std::uint32_t cand;
  };
  const K ks[] = {{0, 0, "", 0, 0},
                  {1, 1, "no director: the rule's own pick", 0, 4},
                  {2, 2, "the doorway on the left is unseen floor, and near", 7, 3},
                  {2, 3, "no choice came within 8 s", 130, 12},
                  {2, 4, "the director named #99, which was not offered and reachable", 300, 99},
                  {2, 5, "no director heard: no choice came within 12 s", 1, 1}};
  unsigned char buf[mw::kMaxStatusBytes];
  std::uint64_t seq = 1;
  for (const K& k : ks) {
    mw::StatusOut s;
    mw::set_text(s.map_id, mw::kMaxMapId, "map-20261209-200000");
    s.director = k.director;
    s.last_choice_source = k.source;
    mw::set_text(s.last_choice_reason, kMaxChoiceReason, k.reason);
    s.last_choice_decision_id = k.decision;
    s.last_choice_candidate_id = k.cand;
    ew::Stamp st;
    st.seq = seq++;
    st.source_time_ns = 1765000000123456789ULL;
    st.synced = true;
    const std::size_t n = mw::encode_map_status(s, st, buf, sizeof buf);
    std::printf("sd %s %u %u %s %llu %u %s\n", dash(s.map_id).c_str(), k.director, k.source, dash(s.last_choice_reason).c_str(),
                static_cast<unsigned long long>(k.decision), k.cand, hex(buf, n).c_str());
  }
  // the longest reason (200 characters) with the rest of a status at its largest still fits
  mw::StatusOut s;
  std::string big(kMaxChoiceReason + 40, 'r');
  mw::set_text(s.last_choice_reason, kMaxChoiceReason, big.c_str());
  for (std::size_t i = 0; i < mw::kMaxRects; ++i) s.off_limits[i] = {-999.9f, -999.5f, 999.25f, 998.0f};
  s.n_off = mw::kMaxRects;
  for (std::size_t i = 0; i < mw::kMaxSavedMaps; ++i) {
    const std::string nm(mw::kMaxName, 'n');
    mw::set_text(s.saved_maps[i], mw::kMaxName, nm.c_str());
  }
  s.n_saved = mw::kMaxSavedMaps;
  ew::Stamp st;
  st.seq = 300000;
  const std::size_t n = mw::encode_map_status(s, st, buf, sizeof buf);
  check(n > 0 && n <= mw::kMaxStatusBytes, "the largest status, with the director's fields, fits", static_cast<double>(n), mw::kMaxStatusBytes);
}

// Going home (rover-bot#149): one line per status: sg <phase hex> <park error> <seen> <state> <end> <end text hex> <hex of the message>
void emit_home() {
  struct K {
    const char* phase;
    float err;
    bool seen;
    std::uint32_t state, end;
    const char* text;
  };
  const K ks[] = {{"", 0.0f, false, mw::kStateIdle, mw::kEndNone, ""},
                  {"approach", 0.0f, false, mw::kStateExploring, mw::kEndNone, ""},
                  {"search", 0.0f, false, mw::kStateExploring, mw::kEndNone, ""},
                  {"final", 0.0f, true, mw::kStateExploring, mw::kEndNone, ""},
                  {"parked", 0.0625f, true, mw::kStateEnded, mw::kEndDone, "parked at home: the marker was seen, about 6 cm from its centre"},
                  {"parked", 0.4f, false, mw::kStateEnded, mw::kEndDone, "parked at the map's origin by the pose estimate: the home marker was NOT seen"},
                  {"", 0.0f, false, mw::kStateEnded, mw::kEndBlocked, "no known way home"}};
  unsigned char buf[mw::kMaxStatusBytes];
  std::uint64_t seq = 1;
  for (const K& k : ks) {
    mw::StatusOut s;
    mw::set_text(s.map_id, mw::kMaxMapId, "map-20261210-120000");
    mw::set_text(s.home_phase, mw::kMaxHomePhase, k.phase);
    s.home_park_error_m = k.err;
    s.home_seen = k.seen;
    s.state = k.state;
    s.end_reason = k.end;
    mw::set_text(s.end_text, mw::kMaxText, k.text);
    s.reply_kind = mw::kCmdGoHome;
    ew::Stamp st;
    st.seq = seq++;
    st.source_time_ns = 1765000000123456789ULL;
    st.synced = true;
    const std::size_t n = mw::encode_map_status(s, st, buf, sizeof buf);
    std::printf("sg %s %a %d %u %u %s %s\n", dash(s.home_phase).c_str(), static_cast<double>(k.err), k.seen ? 1 : 0, k.state, k.end, dash(s.end_text).c_str(),
                hex(buf, n).c_str());
  }
  // the largest status with the home phase at its limit still fits
  mw::StatusOut s;
  const std::string big(mw::kMaxHomePhase + 20, 'p');
  mw::set_text(s.home_phase, mw::kMaxHomePhase, big.c_str());
  const std::string text(mw::kMaxText + 20, 't');
  mw::set_text(s.end_text, mw::kMaxText, text.c_str());
  for (std::size_t i = 0; i < mw::kMaxRects; ++i) s.off_limits[i] = {-999.9f, -999.5f, 999.25f, 998.0f};
  s.n_off = mw::kMaxRects;
  for (std::size_t i = 0; i < mw::kMaxSavedMaps; ++i) {
    const std::string nm(mw::kMaxName, 'n');
    mw::set_text(s.saved_maps[i], mw::kMaxName, nm.c_str());
  }
  s.n_saved = mw::kMaxSavedMaps;
  s.home_park_error_m = 12345.5f;
  s.home_seen = true;
  ew::Stamp st;
  st.seq = 300000;
  const std::size_t n = mw::encode_map_status(s, st, buf, sizeof buf);
  check(n > 0 && n <= mw::kMaxStatusBytes, "the largest status, with the home fields, fits", static_cast<double>(n), mw::kMaxStatusBytes);
  // a GO_HOME command reads: kind 7, the time limit and the speed cap, the box ignored by the reader's user (it is read like any limits)
  const unsigned char gh[] = {0x18, 0x0b, 0x20, 0x07, 0x2a, 0x0a, 0x35, 0x00, 0x00, 0xf0, 0x42, 0x3d, 0xcd, 0xcc, 0xcc, 0x3d};
  mw::CommandIn c;
  check(mw::decode_map_command(gh, sizeof gh, &c), "a GO_HOME command reads");
  check(c.request_id == 11 && c.kind == mw::kCmdGoHome && c.limits.time_limit_s == 120.0f && c.limits.speed_cap_mps == 0.1f, "its kind and limits");
}

// The home marker on the map (rover-bot#163, MapStatus 31 to 37): one line per status:
//   hm <home_map> <home_fixes> <age hex> <shift hex> <stage_x hex> <stage_y hex> <stage_valid> <phase hex|-> <hex of the message>
void emit_homemap() {
  struct K {
    bool home_map;
    std::uint32_t fixes;
    float age, shift, sx, sy;
    bool valid;
    const char* phase;
  };
  const K ks[] = {{false, 0, 0.0f, 0.0f, 0.0f, 0.0f, false, ""},                     // a map begun elsewhere: nothing on the wire but the defaults
                  {true, 0, 0.0f, 0.0f, 0.0f, 0.0f, false, ""},                      // a home map with no fix yet
                  {true, 1, 3.0f, 0.1875f, 0.0f, 0.0f, false, ""},                   // one fix, 3 s ago, 19 cm
                  {true, 3, 125.0f, 0.0625f, 0.0f, 0.0f, false, ""},                 // three fixes, the last 125 s ago
                  {true, 2, 41.0f, 0.375f, -0.85f, 0.0f, true, "approach"},          // heading for the staging pose, north of the marker
                  {true, 2, 42.0f, 0.375f, 0.5625f, -0.640625f, true, "search"},     // a staging pose off the axes, both signs
                  {true, 70000, 86400.0f, 1.5f, 0.0f, 0.0f, true, "final"},          // large counts; the staging pose at the origin is valid and not written
                  {false, 0, 0.0f, 0.0f, 1.25f, 2.5f, false, ""}};                   // a stale stage that is not valid is still written as it is (the service zeroes it)
  unsigned char buf[mw::kMaxStatusBytes];
  std::uint64_t seq = 1;
  for (const K& k : ks) {
    mw::StatusOut s;
    mw::set_text(s.map_id, mw::kMaxMapId, "map-20261211-090000");
    mw::set_text(s.home_phase, mw::kMaxHomePhase, k.phase);
    s.home_map = k.home_map;
    s.home_fixes = k.fixes;
    s.home_fix_age_s = k.age;
    s.home_fix_shift_m = k.shift;
    s.home_stage_x_m = k.sx;
    s.home_stage_y_m = k.sy;
    s.home_stage_valid = k.valid;
    ew::Stamp st;
    st.seq = seq++;
    st.source_time_ns = 1765000000123456789ULL;
    st.synced = true;
    const std::size_t n = mw::encode_map_status(s, st, buf, sizeof buf);
    std::printf("hm %d %u %a %a %a %a %d %s %s\n", k.home_map ? 1 : 0, k.fixes, static_cast<double>(k.age), static_cast<double>(k.shift),
                static_cast<double>(k.sx), static_cast<double>(k.sy), k.valid ? 1 : 0, dash(k.phase).c_str(), hex(buf, n).c_str());
  }
  // the largest status with the home map's fields at their widest still fits
  mw::StatusOut s;
  const std::string text(mw::kMaxText + 20, 't');
  mw::set_text(s.end_text, mw::kMaxText, text.c_str());
  for (std::size_t i = 0; i < mw::kMaxRects; ++i) s.off_limits[i] = {-999.9f, -999.5f, 999.25f, 998.0f};
  s.n_off = mw::kMaxRects;
  for (std::size_t i = 0; i < mw::kMaxSavedMaps; ++i) {
    const std::string nm(mw::kMaxName, 'n');
    mw::set_text(s.saved_maps[i], mw::kMaxName, nm.c_str());
  }
  s.n_saved = mw::kMaxSavedMaps;
  s.home_map = true;
  s.home_fixes = 0xFFFFFFFFu;
  s.home_fix_age_s = -123456.75f;
  s.home_fix_shift_m = -9876.5f;
  s.home_stage_x_m = -1234.5f;
  s.home_stage_y_m = -5678.5f;
  s.home_stage_valid = true;
  ew::Stamp st;
  st.seq = 300000;
  const std::size_t n = mw::encode_map_status(s, st, buf, sizeof buf);
  check(n > 0 && n <= mw::kMaxStatusBytes, "the largest status, with the home map's fields, fits", static_cast<double>(n), mw::kMaxStatusBytes);
}

// The sensors' state (robo-control#205, MapStatus 38 and 39): one line per status:
//   se <no_gyro_run> <n> <kind:state:reason hex|-,...> <hex of the message>
void emit_sensors() {
  struct K {
    bool no_gyro;
    std::size_t n;
    std::uint32_t kind[2], state[2];
    const char* reason[2];
  };
  const K ks[] = {{false, 0, {0, 0}, {0, 0}, {"", ""}},                                                                      // a mapper that judges none
                  {false, 2, {1, 2}, {2, 2}, {"", ""}},                                                                       // both present
                  {true, 2, {1, 2}, {3, 1}, {"no report in 1.5 s", ""}},                                                      // a no-gyro run, ToF not configured
                  {false, 2, {1, 2}, {4, 3}, {"last report 4.0 s ago", "no ranging frame yet (failed starts 3)"}}};          // failed and absent
  unsigned char buf[mw::kMaxStatusBytes];
  std::uint64_t seq = 1;
  for (const K& k : ks) {
    mw::StatusOut s;
    mw::set_text(s.map_id, mw::kMaxMapId, "map-20261215-090000");
    s.no_gyro_run = k.no_gyro;
    s.n_sensors = k.n;
    std::string desc;
    for (std::size_t i = 0; i < k.n; ++i) {
      s.sensors[i].kind = k.kind[i];
      s.sensors[i].state = k.state[i];
      mw::set_text(s.sensors[i].reason, mw::kMaxSensorReason, k.reason[i]);
      desc += (i ? "," : "") + std::to_string(k.kind[i]) + ":" + std::to_string(k.state[i]) + ":" + (k.reason[i][0] ? hex(reinterpret_cast<const unsigned char*>(k.reason[i]), std::strlen(k.reason[i])) : std::string("-"));
    }
    ew::Stamp st;
    st.seq = seq++;
    st.source_time_ns = 1765000000123456789ULL;
    st.synced = true;
    const std::size_t n = mw::encode_map_status(s, st, buf, sizeof buf);
    std::printf("se %d %zu %s %s\n", k.no_gyro ? 1 : 0, k.n, desc.empty() ? "-" : desc.c_str(), hex(buf, n).c_str());
  }
  // the widest status (every sensor entry full, with the rest at its limits) still fits
  mw::StatusOut s;
  const std::string text(mw::kMaxText + 20, 't');
  mw::set_text(s.end_text, mw::kMaxText, text.c_str());
  for (std::size_t i = 0; i < mw::kMaxRects; ++i) s.off_limits[i] = {-999.9f, -999.5f, 999.25f, 998.0f};
  s.n_off = mw::kMaxRects;
  for (std::size_t i = 0; i < mw::kMaxSavedMaps; ++i) {
    const std::string nm(mw::kMaxName, 'n');
    mw::set_text(s.saved_maps[i], mw::kMaxName, nm.c_str());
  }
  s.n_saved = mw::kMaxSavedMaps;
  const std::string why(mw::kMaxSensorReason + 10, 'r');
  for (std::size_t i = 0; i < mw::kMaxSensors; ++i) {
    s.sensors[i].kind = 3;
    s.sensors[i].state = 4;
    mw::set_text(s.sensors[i].reason, mw::kMaxSensorReason, why.c_str());
  }
  s.n_sensors = mw::kMaxSensors;
  s.no_gyro_run = true;
  ew::Stamp st;
  st.seq = 300000;
  const std::size_t n = mw::encode_map_status(s, st, buf, sizeof buf);
  check(n > 0 && n <= mw::kMaxStatusBytes, "the largest status, with the sensors' entries full, fits", static_cast<double>(n), mw::kMaxStatusBytes);
}

// The join's report (MapStatus 40, rover-bot#164) and a long reply_text (400): one line per status:
//   sj <hex of the message>
// with the values below (the Python side builds the same message and compares the bytes), and the largest status still fits.
void emit_join() {
  unsigned char buf[mw::kMaxStatusBytes];
  const std::string long_reply(mw::kMaxReplyText + 30, 'w');
  for (int k = 0; k < 3; ++k) {
    mw::StatusOut s;
    mw::set_text(s.map_id, mw::kMaxMapId, "map-20261216-010000");
    s.reply_to = 900 + static_cast<std::uint64_t>(k);
    s.reply_kind = mw::kCmdJoinMaps;
    mw::StatusOut::JoinOut& j = s.join;
    j.request_id = 900 + static_cast<std::uint64_t>(k);
    mw::set_text(j.map_a, mw::kMaxName, "lab");
    mw::set_text(j.map_b, mw::kMaxName, "lab later");
    mw::set_text(j.result_name, mw::kMaxName, "join-lab-lab later");
    if (k == 0) {  // running
      j.running = true;
      j.dry_run = true;
    } else if (k == 1) {  // a dry run that would join
      j.dry_run = true;
      j.joined = true;
      j.has_transform = true;
      j.t_x_m = 0.125f;
      j.t_y_m = -0.0625f;
      j.t_heading_rad = 0.05f;
      j.t_sd_m = 0.0707f;
      j.t_sd_heading_rad = 0.0496f;
      j.matches_used = 56;
      j.matches_left_out = 7;
      j.home_used = true;
      j.frame_is_b = true;
      j.stations_a = 132;
      j.stations_b = 74;
      j.seconds = 11.5f;
      s.reply_accepted = true;
      mw::set_text(s.reply_text, mw::kMaxReplyText, "would join");
    } else {  // refused, with a reply longer than the end text's 120 (cut at 400)
      j.matches_used = 34;
      j.matches_left_out = 37;
      j.seconds = 9.75f;
      s.reply_refusal = mw::kRefJoinRefused;
      mw::set_text(s.reply_text, mw::kMaxReplyText, long_reply.c_str());
    }
    ew::Stamp st;
    st.seq = 40 + static_cast<std::uint64_t>(k);
    const std::size_t n = mw::encode_map_status(s, st, buf, sizeof buf);
    std::printf("sj %s\n", hex(buf, n).c_str());
  }
  {  // a dry run with B's origin after the solve (MapJoinReport 21 to 24, the console's preview): a line of its own, "so"
    mw::StatusOut s;
    mw::set_text(s.map_id, mw::kMaxMapId, "map-20261216-010000");
    s.reply_to = 903;
    s.reply_kind = mw::kCmdJoinMaps;
    s.reply_accepted = true;
    mw::StatusOut::JoinOut& j = s.join;
    j.request_id = 903;
    mw::set_text(j.map_a, mw::kMaxName, "lab");
    mw::set_text(j.map_b, mw::kMaxName, "lab later");
    mw::set_text(j.result_name, mw::kMaxName, "join-lab-lab later");
    j.dry_run = j.joined = j.has_transform = j.home_used = true;
    j.matches_used = 8;
    j.matches_left_out = 1;
    j.has_solved_origin = true;
    j.b_origin_x_m = -0.003f;
    j.b_origin_y_m = 0.033f;
    j.b_origin_heading_rad = -0.0089f;
    ew::Stamp st;
    st.seq = 43;
    const std::size_t n = mw::encode_map_status(s, st, buf, sizeof buf);
    std::printf("so %s\n", hex(buf, n).c_str());
    // ... and with an operator's alignment (MapJoinReport 25 to 32): "sa"
    j.has_align = j.align_decided = j.has_align_off = true;
    j.align_x_m = 0.25f;
    j.align_y_m = -0.125f;
    j.align_heading_rad = 0.1f;
    j.align_off_m = 0.3f;
    j.align_off_heading_rad = -0.1089f;
    const std::size_t na = mw::encode_map_status(s, st, buf, sizeof buf);
    std::printf("sa %s\n", hex(buf, na).c_str());
    // ... and a JOIN_AND_CONTINUE that goes on (MapJoinReport 33 to 40, the reply's kind 10): "sc"
    s.reply_kind = mw::kCmdJoinAndContinue;
    j.dry_run = false;
    j.continue_here = j.has_carried_pose = j.continued = true;
    j.carried_x_m = 1.25f;
    j.carried_y_m = -0.5f;
    j.carried_heading_rad = 0.3f;
    j.carried_sd_m = 0.0625f;
    j.carried_sd_heading_rad = 0.04f;
    const std::size_t nc = mw::encode_map_status(s, st, buf, sizeof buf);
    std::printf("sc %s\n", hex(buf, nc).c_str());
    // ... and one whose join held but that is not gone on with (NOT_CONTINUED): "sn"
    s.reply_accepted = false;
    s.reply_refusal = mw::kRefNotContinued;
    j.continued = false;
    const std::size_t nn = mw::encode_map_status(s, st, buf, sizeof buf);
    std::printf("sn %s\n", hex(buf, nn).c_str());
  }
  // the widest status, with a full join report and a reply of 400, still fits
  mw::StatusOut s;
  const std::string text(mw::kMaxText + 20, 't');
  mw::set_text(s.end_text, mw::kMaxText, text.c_str());
  mw::set_text(s.reply_text, mw::kMaxReplyText, long_reply.c_str());
  const std::string choice(rover::slam::kMaxChoiceReason + 5, 'c');
  mw::set_text(s.last_choice_reason, rover::slam::kMaxChoiceReason, choice.c_str());
  for (std::size_t i = 0; i < mw::kMaxRects; ++i) s.off_limits[i] = {-999.9f, -999.5f, 999.25f, 998.0f};
  s.n_off = mw::kMaxRects;
  const std::string nm(mw::kMaxName, 'n');
  for (std::size_t i = 0; i < mw::kMaxSavedMaps; ++i) mw::set_text(s.saved_maps[i], mw::kMaxName, nm.c_str());
  s.n_saved = mw::kMaxSavedMaps;
  const std::string why(mw::kMaxSensorReason + 10, 'r');
  for (std::size_t i = 0; i < mw::kMaxSensors; ++i) {
    s.sensors[i].kind = 3;
    s.sensors[i].state = 4;
    mw::set_text(s.sensors[i].reason, mw::kMaxSensorReason, why.c_str());
  }
  s.n_sensors = mw::kMaxSensors;
  s.join.request_id = ~std::uint64_t{0};
  mw::set_text(s.join.map_a, mw::kMaxName, nm.c_str());
  mw::set_text(s.join.map_b, mw::kMaxName, nm.c_str());
  mw::set_text(s.join.result_name, mw::kMaxName, nm.c_str());
  s.join.running = s.join.dry_run = s.join.joined = s.join.has_transform = s.join.home_used = s.join.frame_is_b = true;
  s.join.t_x_m = s.join.t_y_m = s.join.t_heading_rad = s.join.t_sd_m = s.join.t_sd_heading_rad = s.join.seconds = 1.5f;
  s.join.has_solved_origin = true;
  s.join.b_origin_x_m = s.join.b_origin_y_m = s.join.b_origin_heading_rad = -999.5f;
  s.join.has_align = s.join.align_decided = s.join.has_align_off = true;
  s.join.align_x_m = s.join.align_y_m = s.join.align_heading_rad = s.join.align_off_m = s.join.align_off_heading_rad = -99.5f;
  s.join.matches_used = s.join.matches_left_out = s.join.stations_a = s.join.stations_b = 0xffffffffu;
  s.join.continue_here = s.join.has_carried_pose = s.join.continued = true;
  s.join.carried_x_m = s.join.carried_y_m = s.join.carried_heading_rad = s.join.carried_sd_m = s.join.carried_sd_heading_rad = -999.5f;
  ew::Stamp st;
  st.seq = ~std::uint64_t{0};
  st.source_time_ns = ~std::uint64_t{0} >> 1;
  const std::size_t n = mw::encode_map_status(s, st, buf, sizeof buf);
  check(n > 0 && n <= mw::kMaxStatusBytes, "the largest status, with a full join report and a reply of 400, fits", static_cast<double>(n), mw::kMaxStatusBytes);
}

// One line per MapCommand read from stdin (hex): jn <read ok> <kind> <join_a hex|-> <join_b hex|-> <name hex|-> <dry_run> <load_joined>
// <has_align> <align_x_m> <align_y_m> <align_heading_rad> (hex floats)
void decode_join() {
  static char h[32768];
  while (std::scanf("%32767s", h) == 1) {
    static unsigned char b[16384];
    std::size_t n = 0;
    unhex(h, b, &n);
    mw::CommandIn c;
    const bool ok = mw::decode_map_command(b, n, &c);
    std::printf("jn %d %u %s %s %s %d %d %d %a %a %a\n", ok ? 1 : 0, c.kind, dash(c.join_a).c_str(), dash(c.join_b).c_str(), dash(c.name).c_str(), c.dry_run ? 1 : 0,
                c.load_joined ? 1 : 0, c.has_align ? 1 : 0, static_cast<double>(c.align_x_m), static_cast<double>(c.align_y_m), static_cast<double>(c.align_heading_rad));
  }
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 1 && !std::strcmp(argv[1], "--emit-join")) {
    emit_join();
    return failures == 0 ? 0 : 1;
  }
  if (argc > 1 && !std::strcmp(argv[1], "--decode-join")) {
    decode_join();
    return 0;
  }
  if (argc > 1 && !std::strcmp(argv[1], "--emit-sensors")) {
    emit_sensors();
    return failures == 0 ? 0 : 1;
  }
  if (argc > 1 && !std::strcmp(argv[1], "--emit-homemap")) {
    emit_homemap();
    return failures == 0 ? 0 : 1;
  }
  if (argc > 1 && !std::strcmp(argv[1], "--emit-home")) {
    emit_home();
    return failures == 0 ? 0 : 1;
  }
  if (argc > 1 && !std::strcmp(argv[1], "--emit")) {
    emit();
    return 0;
  }
  if (argc > 1 && !std::strcmp(argv[1], "--emit-director")) {
    emit_director();
    return failures == 0 ? 0 : 1;
  }
  if (argc > 1 && !std::strcmp(argv[1], "--emit-unverified")) {
    emit_unverified();
    return 0;
  }
  if (argc > 1 && !std::strcmp(argv[1], "--decode-at-home")) {
    decode_at_home();
    return 0;
  }
  if (argc > 1 && !std::strcmp(argv[1], "--decode-director")) {
    decode_director();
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
