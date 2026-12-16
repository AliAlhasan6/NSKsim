// One ordered connection. Register a fixed window before the shutdown challenge.
#include "../../events.hh"
#include <gz/transport/Node.hh>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <thread>

using namespace std::chrono_literals;
int main(int argc, char **argv) {
  if (argc != 3) return 1;
  std::filesystem::path dir(argv[1]);
  const std::string mode(argv[2]);
  gz::transport::Node node;
  auto pub = node.Advertise<Pose>(topic);
  const auto deadline = now()+15000000000LL;
  while (!pub.HasConnections()) {
    if (now()>deadline) return 2;
    std::this_thread::sleep_for(10ms);
  }
  std::this_thread::sleep_for(300ms);
  Pose pose;
  pose.set_name("robot_4");
  pose.mutable_orientation()->set_w(1);
  std::ofstream out(dir/"emissions.csv");
  auto send = [&](int64_t key) {
    auto *s = pose.mutable_header()->mutable_stamp();
    s->set_sec(key/1000000000);
    s->set_nsec(key%1000000000);
    auto e = now();
    if (!pub.Publish(pose)) std::abort();
    out << key << ',' << e << ',' << now() << std::endl;
  };
  for (int i = 1; i <= 64; ++i) {
    send(i*period);
    std::this_thread::sleep_for(3ms);
  }
  if (mode == "flight") send(8888888888LL);
  for (int i = 1; !std::filesystem::exists(dir/"service/boundary"); ++i) {
    if (now()>deadline || i>3000) return 3;
    if (mode != "flight") send(4000000000LL+i*1000000LL);
    std::this_thread::sleep_for(1ms);
  }
  if (mode == "during") {
    while (!std::filesystem::exists(dir/"snapshot.json")) {
      if (now()>deadline) return 5;
      std::this_thread::sleep_for(1ms);
    }
  }
  send(9999999999LL);
  out.close();
  // Keep the connection alive until the bridge acknowledges the marker.
  if (mode != "passive") {
    while (!std::filesystem::exists(dir/"ack")) {
      if (now()>deadline) return 4;
      std::this_thread::sleep_for(1ms);
    }
  }
  return !out;
}
