// pi/slam/floor_model_store.hpp: the camera's learnt floor model kept with the map (rover-bot#123; docs/slam.md, "Keeping the map").
//
// Each revision the keeper commits carries the floor model as it stands (FloorModel::to_bytes: its own magic and version first, 104 bytes for six
// prototypes) in floor.rvfm, named in the manifest by its size and CRC-32 (map_dir.hpp). A start that continues a map (verified after a clean
// shutdown or a power cut, at home, a load by name, --continue-map) takes the model of the revision it loaded; the start's first frames then add
// to it as they always made the model (FloorConfig::start_frames: the floor in front of a rover that was put down), so a continued map starts
// from what it learnt AND the floor it stands on, not from the latter alone. A new map starts from the default: an empty model, declared from
// the first frames. A revision with no model (saved before, or before anything was learnt), a model file that is torn or not the one the
// manifest names, or bytes this build does not read (a newer version) are refused: the default, and the start's log line says which and why.
//
// Pure and allocation-light: main.cpp decides with choose_floor_model and hands the model to the mapper before its thread starts.
#ifndef ROVER_SLAM_FLOOR_MODEL_STORE_HPP
#define ROVER_SLAM_FLOOR_MODEL_STORE_HPP

#include <string>
#include <vector>

#include "floor_follower.hpp"
#include "map_dir.hpp"

namespace rover {
namespace slam {

// The model's bytes for a revision; empty when it has learnt nothing (a revision then names no model).
inline std::vector<unsigned char> floor_model_bytes(const FloorModel& m) {
  std::vector<unsigned char> b;
  if (m.empty()) return b;
  b.resize(FloorModel::kStateBytes);
  b.resize(m.to_bytes(b.data(), b.size()));
  return b;
}

struct FloorModelChoice {
  bool saved = false;   // the map's saved model is used (else the default: empty, declared from the start's first frames)
  bool refused = false; // the revision named a model and it was refused (torn, another model's, a version this build does not read)
  FloorModel model;     // saved: the model
  std::string line;     // the log line's words: which model, and why
  std::string brief;    // for the start's status line: "; floor model: ..."
};

// Which floor model a start uses. `lm` is the map the start continues (null: a new map).
inline FloorModelChoice choose_floor_model(const LoadedMap* lm) {
  FloorModelChoice c;
  if (lm == nullptr) {
    c.line = "floor model: the default (a new map: declared from the first frames)";
    c.brief = "; floor model: the default";
    return c;
  }
  const std::string rev = "map " + lm->info.map_id + " revision " + std::to_string(lm->info.seq);
  if (!lm->info.has_floor_model) {
    c.line = "floor model: the default (" + rev + " has no saved floor model: saved before models were kept, or before one was learnt)";
    c.brief = "; floor model: the default (none saved)";
    return c;
  }
  if (lm->floor_model.empty()) {
    c.refused = true;
    c.line = "floor model: the default; the saved one of " + rev + " is REFUSED: " + lm->floor_model_note;
    c.brief = "; floor model: the default (the saved one was refused)";
    return c;
  }
  FloorModel m;
  if (!m.from_bytes(lm->floor_model.data(), lm->floor_model.size()) || m.empty()) {
    c.refused = true;
    c.line = "floor model: the default; the saved one of " + rev + " is REFUSED: not a floor model this build reads (another version or an empty one)";
    c.brief = "; floor model: the default (the saved one was refused)";
    return c;
  }
  c.saved = true;
  c.model = m;
  c.line = "floor model: the map's, saved with " + rev + " (" + std::to_string(m.size()) + " prototypes); the start's first frames add to it";
  c.brief = "; floor model: the map's (" + std::to_string(m.size()) + " prototypes)";
  return c;
}

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_FLOOR_MODEL_STORE_HPP
