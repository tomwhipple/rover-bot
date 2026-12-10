// pi/slam/explore_director.hpp: what the explorer and its owner pass each other when the "where next" choice may come from
// outside (rover-bot#148; robo-control#122, docs/interfaces.md section 11 there, docs/slam.md "Exploring"): plain data, no bus.
//
//   ExploreOffer   what the explorer publishes before a choice (the candidates: every frontier its planner knows, bounded)
//   ChoiceIn       what comes back (a director's ExploreChoice, already decoded; the service says whether it is for this map)
//   ChoiceRecord   what became of one decision: who chose, why, and how long the rover stood waiting (the trace, run.txt, MapStatus)
//
// The numbers of ExploreDirector and ChoiceSource are the schema's.
#ifndef ROVER_SLAM_EXPLORE_DIRECTOR_HPP
#define ROVER_SLAM_EXPLORE_DIRECTOR_HPP

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace rover {
namespace slam {

// ExploreDirector: 0 (unspecified) is the robot's own rule, as 1.
constexpr std::uint32_t kDirectorUnspecified = 0, kDirectorOnboard = 1, kDirectorExternal = 2;

// ChoiceSource
constexpr std::uint32_t kChoiceNone = 0, kChoiceOnboard = 1, kChoiceDirector = 2, kChoiceLate = 3, kChoiceInvalid = 4, kChoiceNoneHeard = 5;

constexpr std::size_t kMaxOfferCandidates = 24;  // the hard limit of the message; ExploreConfig::offer_max (12) is the setting
constexpr std::size_t kMaxChoiceReason = 200;    // ExploreChoice.reason: at most 200 characters (the robot's own words are shorter)
constexpr std::size_t kMaxDirectorName = 64;

inline const char* choice_source_name(std::uint32_t s) {
  switch (s) {
    case kChoiceOnboard: return "onboard";
    case kChoiceDirector: return "director";
    case kChoiceLate: return "late";
    case kChoiceInvalid: return "invalid";
    case kChoiceNoneHeard: return "none_heard";
    default: return "none";
  }
}

struct OfferCandidate {
  std::uint32_t id = 0;       // stable for the same frontier within a run
  float x_m = 0, y_m = 0;     // the middle of the frontier, map frame
  float size_m = 0;           // its length along the edge of the known floor
  float path_m = 0;           // the length of the way the planner found; 0 when it found none
  bool reachable = false;
  std::uint32_t tries = 0;    // legs driven at it in this run
  std::uint32_t stops = 0;    // ... that ended on a stop short of it
  bool own_choice = false;    // the one the robot's own rule would take
  float unknown_m2 = 0;       // unseen floor a look from where it would stand would show (0: not estimated)
};

struct ExploreOffer {
  std::uint64_t decision_id = 0;  // rising from 1 within the run
  bool for_information = false;   // ExploreCandidates.for_information (field 10): an on-board run's offer, wait_s 0, no choice wanted
  float wait_s = 0;
  float x_m = 0, y_m = 0, yaw_rad = 0;  // the rover, map frame
  float explore_time_s = 0, path_m = 0;
  std::size_t n = 0;
  OfferCandidate c[kMaxOfferCandidates];
};

// A director's ExploreChoice as the explorer takes it. `map_ok`: its map_id was the run's (or empty); the service decides.
struct ChoiceIn {
  std::uint64_t decision_id = 0;
  bool map_ok = true;
  std::uint32_t candidate_id = 0;
  bool end = false;
  float took_s = 0;
  char director[kMaxDirectorName + 1] = {0};
  char reason[kMaxChoiceReason + 1] = {0};
};

// One decision, as it was made.
struct ChoiceRecord {
  std::uint64_t decision_id = 0;
  std::uint32_t candidate_id = 0;  // the frontier taken (0: the run was ended by the director, or there was none)
  std::uint32_t source = kChoiceNone;
  bool asked = false;              // an offer went out
  std::uint32_t n_offered = 0;     // candidates in the offer (or known, when it was not asked)
  std::uint32_t n_reachable = 0;
  std::uint32_t own_id = 0;        // the one the robot's own rule would have taken
  double waited_s = 0;             // how long the rover stood waiting for the director
  float took_s = 0;                // the director's own account of its time (ExploreChoice.took_s), when one came
  char reason[kMaxChoiceReason + 1] = {0};
  char director[kMaxDirectorName + 1] = {0};
};

inline void copy_text(char* dst, std::size_t cap_without_nul, const char* src) {
  std::size_t n = std::strlen(src);
  if (n > cap_without_nul) {
    n = cap_without_nul;
    while (n > 0 && (static_cast<unsigned char>(src[n]) & 0xC0) == 0x80) --n;  // not in the middle of a UTF-8 character
  }
  std::memcpy(dst, src, n);
  dst[n] = '\0';
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_EXPLORE_DIRECTOR_HPP
