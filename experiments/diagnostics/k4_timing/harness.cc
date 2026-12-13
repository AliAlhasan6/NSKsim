#include "k4_bridge.hh"
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

using PoseTaps = k4::BridgeTaps<geometry_msgs::msg::PoseStamped, gz::msgs::Pose>;
using ClockTaps = k4::BridgeTaps<rosgraph_msgs::msg::Clock, gz::msgs::Clock>;
using Mono = std::chrono::steady_clock;
constexpr const char *pose_topic = "/model/robot_4/pose";

struct Taps {
  PoseTaps pose{pose_topic, pose_topic};
  ClockTaps clock{"/clock", "/clock"};
  k4::Writer *pose_emit = k4::bind(pose_topic, k4::Stage::emission);
  k4::Writer *clock_emit = k4::bind("/clock", k4::Stage::emission);
};

struct Cost { const char *stream, *stage; long enabled, disabled; };
template<class Action>
long duration(Action action) {
  const auto start = Mono::now();
  action();
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Mono::now()-start).count();
}

int main(int argc, char **argv) {
  if (argc != 3) throw std::invalid_argument("k4_harness bench|overflow TRACE_DIR");
  unsetenv("K4_TRACE_DIR");
  Taps off;
  setenv("K4_TRACE_DIR", argv[2], 1);
  Taps on;
  if (!on.pose.entry || !on.clock.publish || !on.pose_emit || off.clock_emit)
    throw std::runtime_error("incorrect tap selection");
  PoseTaps wrong("/model/robot_0/pose", "/model/robot_0/pose");
  ClockTaps remapped("/clock", "/world/room_74/clock");
  if (wrong.entry || wrong.publish || remapped.entry || remapped.publish ||
      k4::bind("/world/room_74/clock", k4::Stage::emission))
    throw std::runtime_error("wrong topic accepted");
  if (std::string(argv[1]) == "overflow") {
    for (int i=0; i<65539; ++i) k4::tap(on.pose_emit, 0, i);
    return 0;
  }
  if (std::string(argv[1]) != "bench") throw std::invalid_argument("unknown mode");
  gz::msgs::Pose pose;
  gz::msgs::Clock clock;
  geometry_msgs::msg::PoseStamped ros_pose;
  rosgraph_msgs::msg::Clock ros_clock;
  std::vector<Cost> costs;
  costs.reserve(7200);
  const auto start = Mono::now();
  for (int i=0; i<2000; ++i) {
    std::this_thread::sleep_until(start + std::chrono::milliseconds(10*i));
    const auto sec = i/100;
    const auto nsec = (i%100)*10000000;
    auto paired = [&](const char *stream, const char *stage, auto fn) {
      Cost c{stream, stage, 0, 0};
      if (i%2 == 0) c.disabled = duration([&]{fn(off);});
      c.enabled = duration([&]{fn(on);});
      if (i%2 != 0) c.disabled = duration([&]{fn(off);});
      costs.push_back(c);
    };
    clock.mutable_sim()->set_sec(sec);
    clock.mutable_sim()->set_nsec(nsec);
    ros_clock.clock.sec = sec;
    ros_clock.clock.nanosec = nsec;
    paired("clock","E",[&](Taps &t){k4::tap(t.clock_emit, clock.sim().sec(), clock.sim().nsec());});
    paired("clock","B",[&](Taps &t){t.clock.received(clock);});
    paired("clock","P",[&](Taps &t){t.clock.publishing(ros_clock);});
    if (i%5) continue;
    pose.mutable_header()->mutable_stamp()->CopyFrom(clock.sim());
    ros_pose.header.stamp = ros_clock.clock;
    paired("pose","E",[&](Taps &t){k4::tap(t.pose_emit, pose.header().stamp().sec(), pose.header().stamp().nsec());});
    paired("pose","B",[&](Taps &t){t.pose.received(pose);});
    paired("pose","P",[&](Taps &t){t.pose.publishing(ros_pose);});
  }
  std::cout << "stream,stage,enabled_ns,disabled_ns\n";
  for (const auto &c: costs)
    std::cout << c.stream << ',' << c.stage << ',' << c.enabled << ',' << c.disabled << '\n';
}
