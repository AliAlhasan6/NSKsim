#pragma once
#include <cstdint>

namespace boundary {
// A callback owns both taps and the exit store. R owns a complete flush.
// One gate in the executable also covers D, other reads and sampler stores.
class Write {
  char kind;
  const int64_t *keys;
  int count;
  bool admitted;
public:
  Write(char kind, const int64_t *keys = nullptr, int count = 1);
  Write(const Write &) = delete;
  ~Write();
  explicit operator bool() const { return admitted; }
};
void after_b(int64_t key);
void after_callbacks_dump();
void close_and_drain();
}
namespace service { void join_sampler(); }
