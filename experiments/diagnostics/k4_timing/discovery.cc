#include <gz/sim/SystemLoader.hh>
#include <iostream>

int main() {
  // Match make_namespaced_burger_sdf. No Server, Configure or simulation.
  gz::sim::SystemLoader loader;
  for (const auto &path : loader.PluginPaths())
    std::cerr << "System plugin path " << path << '\n';
  auto plugin = loader.LoadPlugin(sdf::Plugin(
      "gz-sim-pose-publisher-system", "gz::sim::systems::PosePublisher", ""));
  if (!plugin) return 1;
  // Keep the instance mapped until the parent has verified /proc/PID/maps.
  std::cout << "loaded" << std::endl;
  std::cin.get();
}
