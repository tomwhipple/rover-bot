// pi/slam/join_request.hpp: what the explore service asks of a join of two saved maps (MapCommand JOIN_MAPS, rover-bot#164) and what
// it gets back. Plain values only: the service hands a JoinAsk to a worker thread and takes a JoinVerdict from it, and neither side
// needs map_join.hpp to know them (join_service.hpp does the join).
#ifndef ROVER_SLAM_JOIN_REQUEST_HPP
#define ROVER_SLAM_JOIN_REQUEST_HPP

#include <atomic>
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
  std::string who;        // the requester, for the log
  const std::atomic<bool>* cancel = nullptr;  // set (by the service's stop): the join ends early, "cancelled", nothing saved
};

struct JoinVerdict {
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
};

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
