#pragma once
#include "k4_probe.hh"
#include <gz/msgs/clock.pb.h>
#include <gz/msgs/pose.pb.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <type_traits>

namespace k4 {
template<class Ros, class Gz>
struct BridgeTaps {
  static constexpr bool pose = std::is_same_v<Ros, geometry_msgs::msg::PoseStamped>
                            && std::is_same_v<Gz, gz::msgs::Pose>;
  static constexpr bool clock = std::is_same_v<Ros, rosgraph_msgs::msg::Clock>
                             && std::is_same_v<Gz, gz::msgs::Clock>;
  Writer *entry = nullptr, *publish = nullptr;
  BridgeTaps(std::string_view gz_topic, std::string_view ros_topic) {
    if constexpr (pose || clock) {
      if (gz_topic == ros_topic && gz_topic == (pose ? "/model/robot_4/pose" : "/clock")) {
        entry = bind(gz_topic, Stage::receipt);
        publish = bind(gz_topic, Stage::publication);
      }
    }
  }
  void received(const Gz &msg) const {
    if constexpr (pose) tap(entry, msg.header().stamp().sec(), msg.header().stamp().nsec());
    if constexpr (clock) tap(entry, msg.sim().sec(), msg.sim().nsec());
  }
  void publishing(const Ros &msg) const {
    if constexpr (pose) tap(publish, msg.header.stamp.sec, msg.header.stamp.nanosec);
    if constexpr (clock) tap(publish, msg.clock.sec, msg.clock.nanosec);
  }
};
}
