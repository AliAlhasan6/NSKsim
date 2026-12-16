#pragma once
#include <cstdint>
#include <string>

namespace service {
int bind_topic(const std::string &name);
template<class M>
auto key(const M &m, int) -> decltype(m.header().stamp(), int64_t{}) {
  const auto &s = m.header().stamp();
  return int64_t(s.sec()) * 1000000000 + s.nsec();
}
template<class M> int64_t key(const M &, ...) { return -1; }

struct Callback {
  unsigned slot;
  Callback(int topic, int64_t stamp);
  ~Callback();
};
}
