#include "k4_probe.hh"
#include <array>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <vector>
#include <ctime>
#include <unistd.h>

namespace k4 {
namespace fs = std::filesystem;
constexpr int64_t second = 1000000000;
static int64_t now(clockid_t clock) {
  timespec t{};
  if (clock_gettime(clock, &t)) throw std::runtime_error("clock_gettime failed");
  return t.tv_sec * second + t.tv_nsec;
}
struct Sample { int64_t sim, mono; };  // index in this writer is the sequence
struct Calibration { int64_t before, real, after; };

struct Writer {
  std::mutex mutex;
  std::vector<Sample> samples;
  std::array<Calibration, 4096> calibrations{};
  size_t attempted = 0, pairs = 0, calibration_loss = 0;
  int64_t last_calibration = 0;
  fs::path file;
  std::string run, stream, stage;
  FILE *output;
  Writer(fs::path path, size_t capacity, std::string stream_name, std::string boundary)
      : samples(capacity), file(std::move(path)), run(file.parent_path().filename()),
        stream(std::move(stream_name)), stage(std::move(boundary)) {
    if (run.empty() || run.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") != std::string::npos)
      throw std::runtime_error("use a unique alphanumeric run directory (dash and underscore allowed)");
    output = fopen((file.string() + ".partial").c_str(), "wx");
    if (!output || fs::exists(file)) throw std::runtime_error("trace path unavailable: " + file.string());
    calibrate();
  }
  void calibrate() {
    Calibration point{now(CLOCK_MONOTONIC), now(CLOCK_REALTIME), now(CLOCK_MONOTONIC)};
    last_calibration = point.after;
    if (pairs < calibrations.size()) calibrations[pairs++] = point;
    else ++calibration_loss;
  }
  ~Writer() {
    calibrate();
    // Only the orderly shutdown path formats events and writes to disk.
    fprintf(output, "H,%s,%s,%s,%ld\n", run.c_str(), stream.c_str(), stage.c_str(), long(getpid()));
    for (size_t i = 0; i < pairs; ++i) {
      const auto &c = calibrations[i];
      fprintf(output, "C,%ld,%ld,%ld\n", long(c.before), long(c.real), long(c.after));
    }
    const size_t count = std::min(attempted, samples.size());
    for (size_t i = 0; i < count; ++i)
      fprintf(output, "E,%zu,%ld,%ld\n", i, long(samples[i].sim), long(samples[i].mono));
    fprintf(output, "F,%zu,%zu,%zu\n", attempted, attempted-count, calibration_loss);
    const bool ok = !ferror(output);
    if (fclose(output) || !ok || rename((file.string()+".partial").c_str(), file.c_str()))
      fprintf(stderr, "K4 timing trace incomplete: %s\n", file.c_str());
  }
};

Writer *bind(std::string_view topic, Stage stage) {
  const char *dir = getenv("K4_TRACE_DIR");
  if (!dir || !*dir || (topic != "/clock" && topic != "/model/robot_4/pose")) return nullptr;
  const bool clock = topic == "/clock";
  const size_t index = (clock ? 3 : 0) + static_cast<size_t>(stage);
  static std::mutex setup;
  static std::array<std::unique_ptr<Writer>,6> writers;
  const std::lock_guard lock(setup);
  if (!writers[index]) {
    const char *stages[] = {"E","B","P"};
    auto name = std::string(clock ? "clock-" : "pose-") + stages[static_cast<int>(stage)]
              + "-" + std::to_string(getpid()) + ".csv";
    writers[index] = std::make_unique<Writer>(fs::path(dir)/name, clock ? 262144 : 65536,
                                               clock ? "clock" : "pose", stages[static_cast<int>(stage)]);
  }
  return writers[index].get();
}

void append(Writer *writer, int64_t sim) {
  const std::lock_guard lock(writer->mutex);
  const int64_t mono = now(CLOCK_MONOTONIC);
  const size_t i = writer->attempted++;
  if (i < writer->samples.size()) writer->samples[i] = {sim, mono};
  if (mono - writer->last_calibration >= second) writer->calibrate();
}
}
