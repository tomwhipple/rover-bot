// pi/slam/bus_source.hpp: the rover's messages from the bus. roverslam is a listener like any other: it
// opens a zenoh session (robo-control's core/include/robo/bus_env.hpp, the bus settings from the
// environment) and subscribes to the robot's State, the commands (Intent), its Events and its
// ControlState; each message goes, with the boot-clock time its callback ran at, to BusIngest, which
// copies it into the core's and the recorder's queues. This is the only roverslam file that includes
// zenoh; everything else is built and tested without it.
//
// The callbacks run on zenoh's own threads and allocate the message's payload string once (zenoh's
// as_string); that is the bus thread's cost, not the frame path's.
//
// It also publishes: put_pose() puts the already-encoded PoseEstimate (pose_encode.hpp) on the robot's
// pose topic, best effort, called only from the bus thread (main.cpp) with bytes encoded into its own buffer.
#ifndef ROVER_SLAM_BUS_SOURCE_HPP
#define ROVER_SLAM_BUS_SOURCE_HPP

#include <cstdlib>
#include <exception>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "robo/bus_env.hpp"
#include "zenoh.hxx"

#include "boot_clock.hpp"
#include "messages.hpp"
#include "slam_app.hpp"

namespace rover {
namespace slam {

class ZenohBus {
 public:
  ZenohBus() = default;
  ZenohBus(const ZenohBus&) = delete;
  ZenohBus& operator=(const ZenohBus&) = delete;
  ~ZenohBus() { close(); }

  // Opens the session and subscribes. roverd, on this machine, listens on tcp/[::]:7447: without
  // ROBO_ZENOH_CONNECT in the environment this connects there. False, with a message, when the
  // session cannot be opened.
  // With `publish_pose` it also declares the publisher of robot/<id>/pose (best effort, dropped on
  // congestion, as robo-control's bus_env.hpp says for that topic).
  bool open(const std::string& robot_id, BusIngest* ingest, const std::string& connect, std::string* err,
            bool publish_pose = false) {
    try {
      if (!connect.empty()) ::setenv("ROBO_ZENOH_CONNECT", connect.c_str(), 0);
      session_.emplace(robo::bus::open_session_from_env());
      if (publish_pose) pose_pub_.emplace(robo::bus::declare_robot_publisher(*session_, robot_id, robo::bus::TOPIC_POSE));
      struct Topic {
        const char* name;
        std::uint16_t kind;
      };
      const Topic topics[] = {{"state", kEvState},
                              {"cmd/intent", kEvIntent},
                              {"event", kEvBusEvent},
                              {"control/state", kEvControl}};
      for (const Topic& t : topics) {
        const std::uint16_t kind = t.kind;
        subs_.push_back(session_->declare_subscriber(
            zenoh::KeyExpr(robo::bus::robot_key(robot_id, t.name)),
            [ingest, kind](zenoh::Sample& sample) {
              const std::int64_t t_ns = boot_ns();
              const std::string bytes = sample.get_payload().as_string();
              ingest->on_message(kind, t_ns, reinterpret_cast<const unsigned char*>(bytes.data()), bytes.size());
            },
            zenoh::closures::none));
      }
      return true;
    } catch (const std::exception& e) {
      *err = e.what();
      close();
      return false;
    }
  }

  // One PoseEstimate (already serialised) on robot/<id>/pose. Call from one thread (the bus thread):
  // zenoh copies the bytes once. False when there is no publisher or zenoh refused it.
  bool put_pose(const unsigned char* data, std::size_t len) {
    if (!pose_pub_) return false;
    zenoh::ZResult err = 0;
    pose_pub_->put(zenoh::Bytes(std::string_view(reinterpret_cast<const char*>(data), len)),
                   zenoh::Publisher::PutOptions::create_default(), &err);
    return err == 0;
  }

  // Undeclares the subscribers (waiting for callbacks in flight) and the publisher, then closes the session.
  void close() {
    subs_.clear();
    pose_pub_.reset();
    session_.reset();
  }

 private:
  std::optional<zenoh::Session> session_;
  std::optional<zenoh::Publisher> pose_pub_;
  std::vector<zenoh::Subscriber<void>> subs_;
};

}  // namespace slam
}  // namespace rover

#endif  // ROVER_SLAM_BUS_SOURCE_HPP
