// pi/slam/roverd_witness.hpp: what roverd's State said, as roverslam saw it, kept on rs-map (the explore service feeds it, the keeper reads it).
// State's adapter_instance is a new random number each time roverd starts, and its motion_commands counts the commands roverd gave the board, so
// a later start of roverslam can tell from the two whether roverd ran on without a command (rest_check.hpp judge_continuity). An older roverd
// sends neither (0): then its State count, which is from 1 each time roverd starts, its last_intent_seq (the sender's number of the last Intent
// relayed) and the clock have to do.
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
  std::uint64_t instance = 0;         // State.adapter_instance of the newest (0: roverd does not say)
  std::uint64_t motion_commands = 0;  // State.motion_commands of the newest (0: roverd does not say)
  std::int64_t source_ns = 0;    // State.header.source_time_ns of the newest (UTC)
  double hz = 0;                 // State's rate over the run (0 until two seconds were seen)
  std::uint64_t first_seq = 0;
  std::int64_t first_ns = 0;
  void on_state(bool has_header, bool is_synced, std::uint64_t s, std::int64_t src_ns, std::uint64_t intents, std::uint64_t inst, std::uint64_t commands) {
    if (!has_header) return;
    if (!have || s < seq || inst != instance) {  // (a sequence that went back or another instance: roverd restarted while this ran; the rate starts again)
      first_seq = s;
      first_ns = src_ns;
      hz = 0;
    }
    have = true;
    synced = is_synced;
    seq = s;
    source_ns = src_ns;
    intent_seq = intents;
    instance = inst;
    motion_commands = commands;
    const double dt = static_cast<double>(src_ns - first_ns) / 1e9;
    if (dt >= 2.0 && s > first_seq) hz = static_cast<double>(s - first_seq) / dt;
  }
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_ROVERD_WITNESS_HPP
