// Offline factory instrumentation. No code from the controls in the passive library.
#include "service.hh"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <thread>
#include <unistd.h>
#include <vector>
#ifdef CONTROLS
#include <sched.h>
#endif

namespace service {
namespace {
using namespace std::chrono_literals;
int64_t now(clockid_t id = CLOCK_MONOTONIC) {
  timespec t;
  if (clock_gettime(id, &t)) std::abort();
  return t.tv_sec * 1000000000LL + t.tv_nsec;
}
struct Span {
  int64_t stamp, enter, leave, cpu_in, cpu_out;
  int tid, topic;
};
struct Sample {
  int64_t lo, hi;
  unsigned long long cpu, waiting, slices;
  int tid, state;
};
static_assert(sizeof(Span) == 48 && sizeof(Sample) == 48);

#ifdef CONTROLS
struct Intervention {
  int64_t start = 0, end = 0, used = 0;
  int cpu = -1, rivals = 0;
  std::string kind;
  Intervention() : kind(std::getenv("SERVICE_CONTROL")) {}
  void run() {
    if (start) std::abort();
    start = now();
    auto before = now(CLOCK_THREAD_CPUTIME_ID);
    if (kind == "sleep") {
      std::this_thread::sleep_for(150ms);
    } else if (kind == "work") {
      while (now() - start < 150000000) {}
    } else if (kind == "runnable") {
      // Only this fixture thread and its short-lived children share one CPU.
      cpu_set_t old, one, restored;
      CPU_ZERO(&one);
      cpu = sched_getcpu();
      if (cpu < 0) std::abort();
      CPU_SET(cpu, &one);
      if (sched_getaffinity(0, sizeof(old), &old) || sched_setaffinity(0, sizeof(one), &one))
        std::abort();
      std::vector<std::thread> peers;
      rivals = 5;
      const auto deadline = start + 148000000;
      for (int i = 0; i < rivals; ++i)
        peers.emplace_back([deadline] { while (now() < deadline) {} });
      while (now() < deadline) {}
      for (auto &peer : peers) peer.join();
      if (sched_setaffinity(0, sizeof(old), &old) || sched_getaffinity(0, sizeof(restored), &restored)
          || !CPU_EQUAL(&restored, &old)) std::abort();
    } else std::abort();
    used = now(CLOCK_THREAD_CPUTIME_ID) - before;
    end = now();
  }
};
#endif

constexpr unsigned spans = 2000000, samples = 1000000;
struct Trace {
  std::unique_ptr<Span[]> callbacks{new Span[spans]};
  std::unique_ptr<Sample[]> snapshots{new Sample[samples]};
  std::vector<std::string> topics;
  std::atomic<unsigned> count{0}, finished{0};
  std::atomic<int> target{0};
  std::atomic<bool> stop{false};
  unsigned n = 0;
  int sampler_tid = 0;
  int64_t sampler_cpu = 0;
  std::string dir;
#ifdef CONTROLS
  Intervention injection;
#endif
  std::thread worker;
  Trace() : dir(std::string(std::getenv("SERVICE_DIR")) + "/"),
            worker([this]{ sample(); }) {}

  void sample() {
    sampler_tid = gettid();
    while (!target.load() && !stop.load()) std::this_thread::sleep_for(1ms);
    if (stop.load()) return;
    const int tid = target.load();
    const auto task = "/proc/self/task/" + std::to_string(tid);
    int counters = open((task+"/schedstat").c_str(), O_RDONLY | O_CLOEXEC);
    int state = open((task+"/stat").c_str(), O_RDONLY | O_CLOEXEC);
    if (counters < 0 || state < 0) std::abort();
#ifdef FAST_PILOT
    constexpr auto interval = 2ms;
#else
    constexpr auto interval = 10ms;
#endif
    while (!stop.load()) {
      char a[160], b[1024];
      Sample s{};
      s.lo = now();
      auto na = pread(counters, a, sizeof(a)-1, 0);
      auto nb = pread(state, b, sizeof(b)-1, 0);
      s.hi = now();
      if (na < 1 || nb < 1) break;  // task exits during orderly shutdown
      a[na] = b[nb] = 0;
      auto right = std::strrchr(b, ')');
      if (!right || right+2 >= b+nb ||
          std::sscanf(a, "%llu %llu %llu", &s.cpu, &s.waiting, &s.slices) != 3)
        std::abort();
      s.state = right[2];
      s.tid = tid;
      if (n < samples) snapshots[n] = s;
      ++n;
      std::this_thread::sleep_for(interval);
    }
    close(state);
    close(counters);
    sampler_cpu = now(CLOCK_THREAD_CPUTIME_ID);
  }
  template<class T> void dump(const char *file, T *data, unsigned size) {
    FILE *f = fopen((dir+file).c_str(), "wbx");
    if (!f || fwrite(data, sizeof(T), size, f) != size || fclose(f)) std::abort();
  }
  ~Trace() {
    stop = true;
    worker.join();
    const auto total = count.load();
    dump("callbacks.bin", callbacks.get(), std::min(total, spans));
    dump("samples.bin", snapshots.get(), std::min(n, samples));
    FILE *f = fopen((dir+"footer.partial").c_str(), "wx");
    if (!f) std::abort();
    fprintf(f, "pid %d\ncallbacks %u %u %u\nsamples %u %u\nsampler %d %ld\n",
            getpid(), total, finished.load(), total-std::min(total,spans),
            n, n-std::min(n,samples), sampler_tid, long(sampler_cpu));
#ifdef CONTROLS
    auto &x = injection;
    fprintf(f, "control %s %ld %ld %ld %d %d\n", x.kind.c_str(), long(x.start),
            long(x.end), long(x.used), x.cpu, x.rivals);
#endif
    for (const auto &name : topics) fprintf(f, "topic %s\n", name.c_str());
    if (ferror(f) || fclose(f) || rename((dir+"footer.partial").c_str(), (dir+"footer").c_str()))
      std::abort();
  }
};
Trace &trace() {
  static Trace instance;
  return instance;
}
} // namespace

int bind_topic(const std::string &name) {
  auto &t = trace();
  t.topics.push_back(name);
  return t.topics.size()-1;
}

Callback::Callback(int topic, int64_t stamp) {
  const auto enter = now();
  const auto cpu = now(CLOCK_THREAD_CPUTIME_ID);
  thread_local const int tid = gettid();
  auto &t = trace();
  if (!t.target.load()) {
    int empty = 0;
    t.target.compare_exchange_strong(empty, tid);
  }
  slot = t.count.fetch_add(1, std::memory_order_relaxed);
  if (slot < spans) t.callbacks[slot] = {stamp, enter, 0, cpu, 0, tid, topic};
#ifdef CONTROLS
  if (stamp == 3000000000 && t.topics.at(topic) == "/model/robot_0/pose") t.injection.run();
#endif
}

Callback::~Callback() {
  auto &t = trace();
  if (slot < spans) {
    t.callbacks[slot].cpu_out = now(CLOCK_THREAD_CPUTIME_ID);
    t.callbacks[slot].leave = now();
  }
  ++t.finished;
}
} // namespace service
