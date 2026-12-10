// pi/slam/roverd_witness.hpp: what roverd's State said, as roverslam saw it, kept on rs-map (the explore service feeds it, the keeper reads it).
// Its sequence number counts from 1 each time roverd starts and its last_intent_seq counts the commands it relayed, so a later start of
// roverslam can tell, from the two numbers and the clock, whether roverd ran on without a command (rest_check.hpp judge_continuity).
#ifndef ROVER_SLAM_ROVERD_WITNESS_HPP
#define ROVER_SLAM_ROVERD_WITNESS_HPP

#include <cstdint>

namespace rover {
namespace slam {

struct RoverdWitness {
  bool have = false;             // a State with a header was seen
  bool synced = false;           // its header said the source clock was synchronised
  std::uint64_t seq = 0;         // State.header.seq of the newest
  std::uint64_t intent_seq = 0;  // State.last_intent_seq of the newest
  std::int64_t source_ns = 0;    // State.header.source_time_ns of the newest (UTC)
  double hz = 0;                 // State's rate over the run (0 until two seconds were seen)
  std::uint64_t first_seq = 0;
  std::int64_t first_ns = 0;
  void on_state(bool has_header, bool is_synced, std::uint64_t s, std::int64_t src_ns, std::uint64_t intents) {
    if (!has_header) return;
    if (!have || s < seq) {  // (a sequence that went back: roverd restarted while this ran; the rate starts again)
      first_seq = s;
      first_ns = src_ns;
      hz = 0;
    }
    have = true;
    synced = is_synced;
    seq = s;
    source_ns = src_ns;
    intent_seq = intents;
    const double dt = static_cast<double>(src_ns - first_ns) / 1e9;
    if (dt >= 2.0 && s > first_seq) hz = static_cast<double>(s - first_seq) / dt;
  }
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_ROVERD_WITNESS_HPP
