#include "events.hh"
#include <gz/transport/Node.hh>
#include <atomic>
#include <cerrno>
#include <fstream>
#include <iostream>
#include <thread>
#include <sched.h>
#include <cstdio>
#include <cstdlib>

bool inject;
namespace {
using namespace std::chrono_literals;
struct Record {
  int64_t key, start, end;
  int tid;
  char stage;
  unsigned char pad[3];
  int batch;
};
Record events[64000]{};
std::atomic<unsigned> count{0};
constexpr int N = 64, load = 45;
std::atomic<bool> done{false};
int pose_count, other_count;
int64_t start_cpu, stop_cpu;
// Only the injection case. Pin two of our own threads together for a known
// runnable competitor. Restore the callback thread's original mask.
void contention(int64_t key) {
  cpu_set_t old, one;
  CPU_ZERO(&one);
  CPU_SET(sched_getcpu(), &one);
  if (sched_getaffinity(0, sizeof(old), &old) || sched_setaffinity(0, sizeof(one), &one))
    std::abort();
  std::atomic<bool> stop{false};
  std::thread rival([&] {
    while (!stop.load(std::memory_order_relaxed)) {
    }
  });
  delay('Q', key, 120, true);
  stop = true;
  rival.join();
  if (sched_setaffinity(0, sizeof(old), &old))
    std::abort();
}
void pose(const Pose &p) {
  const auto t = now();
  const auto s = stamp(p);
  log_event('B', s, t);
  // Exclude warmup. Start the matched CPU interval at the first timed pose.
  if (s > 0 && pose_count++ == 0)
    start_cpu = now(CLOCK_PROCESS_CPUTIME_ID);
}
void competing(const Pose &p) {
  const auto s = stamp(p);
  if (s == 0)
    return;
  if (s == 99999999999LL) {
    stop_cpu = now(CLOCK_PROCESS_CPUTIME_ID);
    done = true;
    return;
  }
  ++other_count;
  // A competing callback occupies the same Gazebo reception thread.
  if (s == 20 * period + load)
    delay('S', s, 165);
  if (inject && s == 26 * period + load)
    contention(s);
  if (s == 40 * period + load)
    delay('W', s, 95, true);
}
void set(Pose &p, int64_t s) {
  p.mutable_header()->mutable_stamp()->set_sec(s / 1000000000);
  p.mutable_header()->mutable_stamp()->set_nsec(s % 1000000000);
}
void until(int64_t t) {
  timespec a{t / 1000000000, t % 1000000000};
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &a, nullptr) == EINTR) {
  }
}
void publish(gz::transport::Node &n) {
  auto pub = n.Advertise<Pose>(topic), traffic = n.Advertise<Pose>(other);
  const auto timeout = now() + 8000000000LL;
  while (!pub.HasConnections() || !traffic.HasConnections()) {
    if (now() > timeout)
      std::exit(2);
    std::this_thread::sleep_for(20ms);
  }
  Pose p;
  p.set_name("robot_4");
  set(p, 0);
  for (int i = 0; i < 6; i++) {
    pub.Publish(p);
    traffic.Publish(p);
    std::this_thread::sleep_for(30ms);
  }
  const int64_t start = now();
  for (int i = 1; i <= N; i++) {
    const auto at = start + (i - 1) * period;
    until(at);
    for (int j = 0; j < (i == 52 ? 6 : 1); j++) {
      auto s = i * period + j;
      set(p, s);
      auto e = now();
      if (!pub.Publish(p))
        std::exit(3);
      log_event('E', s, e, now());
    }
    for (int j = 1; j <= load; j++) {
      until(at + j * period / (load + 1));
      set(p, i * period + j);
      if (!traffic.Publish(p))
        std::exit(4);
    }
  }
  set(p, 99999999999LL);
  traffic.Publish(p);
  std::this_thread::sleep_for(150ms);
}
} // namespace
void log_event(char stage, int64_t key, int64_t start, int64_t end, int batch) {
  thread_local int tid = gettid();
  if (key == 0) {
    // Identify each participating TID during discarded discovery warmup.
    thread_local bool seen = false;
    if (!seen)
      std::fprintf(stderr, "%c %d %ld\n", stage, tid, long(start));
    seen = true;
  }
  auto i = count.fetch_add(1);
  if (i >= std::size(events))
    std::abort();
  events[i] = {key, start, end, tid, stage, {}, batch};
}
void delay(char kind, int64_t key, int ms, bool busy) {
  auto t = now(), cpu = now(CLOCK_THREAD_CPUTIME_ID);
  if (busy) {
    while (now() - t < ms * 1000000LL) {
    }
  } else
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
  log_event(kind, key, t, now(), (now(CLOCK_THREAD_CPUTIME_ID) - cpu) / 1000);
}
int main(int argc, char **argv) {
  if (argc != 3)
    return 7;
  const std::string mode = argv[1];
  inject = mode == "inject";
  const bool sender = mode == "pub";
  const auto cpu = now(CLOCK_PROCESS_CPUTIME_ID);
  {
    gz::transport::Node n;
    if (sender)
      publish(n);
    else {
      if (!n.Subscribe(topic, pose) || !n.Subscribe(other, competing))
        return 8;
      auto limit = now() + 14000000000LL;
      while (!done && now() < limit)
        std::this_thread::sleep_for(5ms);
      if (!done)
        return 9;
    }
  }
  std::cout << getpid() << " " << pose_count << " " << other_count << " "
            << now(CLOCK_PROCESS_CPUTIME_ID) - cpu << " " << stop_cpu - start_cpu << std::endl;
  std::ofstream out(argv[2]);
  out << "stage,stamp_ns,begin_ns,end_ns,tid,batch_or_cpu_us\n";
  for (unsigned i = 0; i < count; i++) {
    const auto &r = events[i];
    out << r.stage << ',' << r.key << ',' << r.start << ',' << r.end << ',' << r.tid << ','
        << r.batch << '\n';
  }
  out.close();
  return !out || (!sender && (pose_count != N + 5 || other_count != N * load));
}
