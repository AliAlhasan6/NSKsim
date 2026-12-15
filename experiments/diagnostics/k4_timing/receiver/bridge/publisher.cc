#include "../events.hh"
#include <gz/transport/Node.hh>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <chrono>
#include <fstream>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
namespace gt = gz::transport;
struct Sent {
  int64_t key, start, end;
};

template <class T>
void send(gt::Node::Publisher &pub, T &msg, int64_t key, std::vector<Sent> *trace = nullptr) {
  auto *t = msg.mutable_header()->mutable_stamp();
  t->set_sec(key / 1000000000);
  t->set_nsec(key % 1000000000);
  auto e = now();
  if (!pub.Publish(msg))
    std::abort();
  if (trace)
    trace->push_back({key, e, now()});
}

int main(int argc, char **argv) {
  if (argc != 2)
    return 1;
  gt::Node node;
  std::vector<gt::Node::Publisher> pubs;
  for (int i = 0; i < 5; i++) {
    auto name = "/robot_" + std::to_string(i);
    pubs.push_back(node.Advertise<Pose>("/model" + name + "/pose"));
    pubs.push_back(node.Advertise<gz::msgs::Model>(name + "/joint_states"));
    pubs.push_back(node.Advertise<gz::msgs::Odometry>(name + "/odom"));
    pubs.push_back(node.Advertise<gz::msgs::LaserScan>(name + "/scan"));
  }
  pubs.push_back(node.Advertise<gz::msgs::Pose_V>("/tf"));
  auto deadline = now() + 10000000000LL;
  for (auto &pub : pubs)
    while (!pub.HasConnections()) {
      if (now() > deadline)
        return 2;
      std::this_thread::sleep_for(20ms);
    }
  std::this_thread::sleep_for(350ms);
  Pose pose;
  pose.mutable_orientation()->set_w(1);
  gz::msgs::Model joints;
  for (auto name : {"wheel_left_joint", "wheel_right_joint"})
    joints.add_joint()->set_name(name);
  gz::msgs::Odometry odom;
  odom.mutable_pose()->mutable_orientation()->set_w(1);
  gz::msgs::LaserScan scan;
  scan.set_count(360);
  scan.set_vertical_count(1);
  for (int j = 0; j < 360; j++) {
    scan.add_ranges(2.0);
    scan.add_intensities(1);
  }
  gz::msgs::Pose_V tf;
  tf.add_pose()->mutable_orientation()->set_w(1);
  std::vector<Sent> sent;
  sent.reserve(128);
  const auto start = std::chrono::steady_clock::now();
  for (int tick = 0; tick < 500; tick++) {
    std::this_thread::sleep_until(start + 10ms * tick);
    int64_t s = 1000000000LL + tick * 10000000LL;
    for (int i = 0; i < 5; i++) {
      if (tick % 5 == 0) {
        pose.set_name("robot_" + std::to_string(i));
        send(pubs[4 * i], pose, s, i == 4 ? &sent : nullptr);
        if (tick == 300 && i == 4)
          for (int j = 1; j <= 7; j++)
            send(pubs[4 * i], pose, s + j, &sent);
        // This stamp and payload name exist only on robot 0's topic.
        if (tick == 50 && i == 0) {
          pose.set_name("robot_4");
          send(pubs[0], pose, s + 101);
        }
      }
      send(pubs[4 * i + 1], joints, s);
      if (tick % 2 == 0) {
        send(pubs[4 * i + 2], odom, s);
        if (i < 4)
          send(pubs.back(), tf, s);
      }
      if (tick % 20 == 0)
        send(pubs[4 * i + 3], scan, s);
    }
  }
  std::this_thread::sleep_for(250ms);
  std::ofstream out(argv[1]);
  out << "stamp_ns,E,returned\n";
  for (auto v : sent)
    out << v.key << ',' << v.start << ',' << v.end << '\n';
  out.close();
  return !out;
}
