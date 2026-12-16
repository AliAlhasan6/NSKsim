// Fixed 5-tick blocks. The last event of every block is a K4 drain marker.
#include "../../events.hh"
#include <gz/transport/Node.hh>
#include <gz/msgs/laserscan.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <chrono>
#include <fstream>
#include <iostream>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
namespace gt = gz::transport;

template<class T>
int64_t send(gt::Node::Publisher &pub, T &msg, int64_t key) {
  auto *t = msg.mutable_header()->mutable_stamp();
  t->set_sec(key / 1000000000);
  t->set_nsec(key % 1000000000);
  auto e = now();
  if (!pub.Publish(msg)) std::abort();
  return e;
}

int main(int argc, char **argv) {
  if (argc != 4) return 1;
  int blocks = std::stoi(argv[2]), micros = std::stoi(argv[3]);
  if (blocks < 1 || blocks > 27829 || micros < 1000 || micros > 11000) return 2;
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
      if (now() > deadline) return 3;
      std::this_thread::sleep_for(20ms);
    }
  std::this_thread::sleep_for(500ms);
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
  std::ofstream out(argv[1]);
  out << "stamp_ns,E,returned,count\n";
  auto start = std::chrono::steady_clock::now();
  int count = 0;
  for (int tick = 0; tick < blocks*5; ++tick) {
    std::this_thread::sleep_until(start + std::chrono::microseconds(int64_t(tick)*micros));
    const auto s = (tick+1)*10000000LL;
    for (int i = 0; i < 5; ++i) {
      send(pubs[4*i+1], joints, s);
      ++count;
      if (tick%2 == 0) {
        send(pubs[4*i+2], odom, s);
        ++count;
        if (i < 4) {
          send(pubs.back(), tf, s+i);
          ++count;
        }
      }
      if (tick%20 == 0) {
        send(pubs[4*i+3], scan, s);
        ++count;
      }
    }
    if (tick%5 == 4) {
      for (int i = 0; i < 5; ++i) {
        pose.set_name("robot_"+std::to_string(i));
        auto e = send(pubs[4*i], pose, s);
        ++count;
        if (i == 4) out << s << ',' << e << ',' << now() << ',' << count << '\n';
      }
      if ((tick+1)%5000 == 0 || tick+1 == blocks*5) {
        out.flush();
        std::cout << (tick+1)/5 << " blocks " << count << " messages " << now() << std::endl;
        for (auto &p : pubs) if (!p.HasConnections()) return 4;
      }
    }
  }
  out.close();
  std::this_thread::sleep_for(500ms);
  return !out;
}
