#pragma once
#include <cstdint>
#include <ctime>
#include <unistd.h>
#include <gz/msgs/pose.pb.h>

using Pose = gz::msgs::Pose;
constexpr char topic[] = "/model/robot_4/pose";
constexpr char other[] = "/fixture/other";
constexpr int64_t period = 50000000;
inline int64_t now(clockid_t clock = CLOCK_MONOTONIC) {
  timespec t{};
  clock_gettime(clock, &t);
  return t.tv_sec * 1000000000LL + t.tv_nsec;
}
inline int64_t stamp(const Pose &p) {
  auto &s = p.header().stamp();
  return s.sec() * 1000000000LL + s.nsec();
}
extern bool inject;
void log_event(char stage, int64_t key, int64_t start, int64_t end = 0, int batch = 0);
void delay(char kind, int64_t key, int milliseconds, bool busy = false);
