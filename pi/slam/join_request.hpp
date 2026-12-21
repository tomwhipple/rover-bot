// pi/slam/join_request.hpp: what the explore service asks of a join of two saved maps (MapCommand JOIN_MAPS, rover-bot#164) and what
// it gets back. Plain values only: the service hands a JoinAsk to a worker thread and takes a JoinVerdict from it, and neither side
// needs map_join.hpp to know them (join_service.hpp does the join).
#ifndef ROVER_SLAM_JOIN_REQUEST_HPP
#define ROVER_SLAM_JOIN_REQUEST_HPP

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>

namespace rover {
namespace slam {

struct JoinAsk {
  std::string a, b;       // the saved maps by name (as MapStatus.saved_maps lists them)
  std::string name;       // the joined map's name; empty: "join-<A>-<B>"
  bool dry_run = false;   // compute and report, save nothing
  bool load = false;      // after a saved join, go on with it (as LOAD_MAP)
  // An operator's alignment (MapCommand 13 to 16; map_join.hpp JoinConfig align): about where B lies in A, as the report's transform says it
  // (A's pose = T o B's pose). Checked by align_problem before it gets here.
  bool align = false;
  double align_x = 0, align_y = 0, align_h = 0;  // m, m, rad
  std::string who;        // the requester, for the log
  const std::atomic<bool>* cancel = nullptr;  // set (by the service's stop): the join ends early, "cancelled", nothing saved
  // JOIN_AND_CONTINUE ("continue map A from here", docs/2026-12-21-continue-from-join.md): B is the map being built, saved just before, and the
  // rover stands where B's last pose says. The joined map's last pose (and its rest record) are B's, whichever map was saved later, and the verdict
  // carries that pose (JoinVerdict carried_*). `live_id`: the map being built, which A must not be.
  bool carry = false;
  std::string live_id;
  std::uint64_t b_seq = 0;  // the revision B's save made: the join refuses another (B saved again meanwhile: the rover moved and settled)
};

struct JoinVerdict {  // NOLINT(clang-analyzer-optin.performance.Padding): one per join, its fields in MapJoinReport's order
  bool joined = false;           // the evidence held: saved (or, dry, would be)
  std::uint32_t refusal = 0;     // MapRefusal when not joined (map_command_wire.hpp kRef*)
  std::string text;              // the answer in words: a refusal with slam-join's numbers
  std::string result_name;       // the joined map's name (dry: the one it would have)
  std::string result_id;         // the joined map's id (empty when nothing was written)
  bool has_transform = false;    // T was found (B's frame into A's: A's pose = T o B's pose)
  double t_x = 0, t_y = 0, t_heading = 0, t_sd_m = 0, t_sd_heading = 0;
  int matches_used = 0, matches_left_out = 0;
  bool home_used = false, frame_is_b = false;
  std::size_t stations_a = 0, stations_b = 0;
  double seconds = 0;            // how long it took (wall clock)
  // B's origin in A's frame after the joined graph's solve (map_join.hpp JoinResult origin_b_*), also with a dry run: the transform above is the
  // claim that placed B (with the home, the home's own); this is where the solve put B (MapJoinReport 21 to 24, the console's preview).
  bool has_solved_origin = false;
  double b_origin_x = 0, b_origin_y = 0, b_origin_h = 0;
  // The operator's alignment (MapJoinReport 25 to 32): as the join took it (ask's, the heading wrapped); whether it decided (the evidence alone
  // was too thin or tied) or only agreed with evidence that places B alone; how far B's origin ended from it: after the solve, or (refused once
  // the transform was found) by the transform.
  bool align = false, align_decided = false, has_align_off = false;
  double align_x = 0, align_y = 0, align_h = 0;
  double align_off_m = 0, align_off_h = 0;
  // With JoinAsk carry: B's last pose (the rover's at B's save) in the joined map's frame, carried by the correction of B's station nearest it, and
  // its sd as the next start takes it (MapJoinReport 34 to 39): the join's transform's and the pose's own (B's rest record), at least
  // kCarrySdFloor*. Also with a dry run.
  bool has_carried = false;
  double carried_x = 0, carried_y = 0, carried_h = 0, carried_sd_m = 0, carried_sd_h = 0;
  bool carried_own = false;      // B's rest record gave the pose's own covariance (its save found the rover standing, the head steady)
  bool rest_carried = false;     // the joined map got a rest record (the last pose's map's, its pose carried): the view check of a load
};

// The least sd a carried pose is given (a pose through a join is never better than a hand placement on the marker: load --at-home's 5 cm and 5 deg
// are a person's; these are what a saved station's correction leaves at best).
constexpr double kCarrySdFloorM = 0.03;
constexpr double kCarrySdFloorRad = 1.0 * 3.14159265358979323846 / 180.0;

// What is wrong with an operator's alignment as sent, or nullptr: finite, within 100 m (a saved map is a house at most), within a turn.
inline const char* align_problem(double x, double y, double h) {
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(h)) return "the alignment is not usable: x, y or the heading is not a finite number";
  if (std::fabs(x) > 100.0 || std::fabs(y) > 100.0) return "the alignment is not usable: x and y must be within 100 m";
  if (std::fabs(h) > 6.2832) return "the alignment is not usable: the heading must be within one turn (2 pi radians)";
  return nullptr;
}

// The joined map's name when none is asked for: "join-<A>-<B>", cut to a map name's 64 characters (UTF-8 characters, not bytes; robo-control's
// mapcontrol.join_default_name says the same).
inline std::string join_default_name(const std::string& a, const std::string& b) {
  const std::string full = "join-" + a + "-" + b;
  std::size_t chars = 0, end = 0;
  for (std::size_t i = 0; i < full.size(); ++i) {
    if ((static_cast<unsigned char>(full[i]) & 0xc0) != 0x80) {
      if (chars == 64) break;
      ++chars;
    }
    end = i + 1;
  }
  return full.substr(0, end);
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_JOIN_REQUEST_HPP
