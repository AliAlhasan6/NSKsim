#include "boundary.hh"
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <mutex>
#include <string>
#include <unistd.h>
#ifdef WITNESS
#include <csignal>
#include <filesystem>
#endif

namespace boundary {
namespace {
int64_t mono() {
  timespec t;
  if (clock_gettime(CLOCK_MONOTONIC, &t)) std::abort();
  return t.tv_sec * 1000000000LL + t.tv_nsec;
}

struct Gate {
  std::mutex mutex;
  std::condition_variable changed;
  bool closed = false;
  unsigned active = 0;
  struct Counts { unsigned in = 0, out = 0; };
  Counts rows[128]{};
#ifdef WITNESS
  const std::string dir = std::string(getenv("BRIDGE_CASE")) + "/";
  FILE *journal = fopen((dir+"journal").c_str(), "wx");
  bool late = false;
  void log(char action, char kind, int64_t key) {
    if (!journal || fprintf(journal, "%ld %d %c %c %ld\n", long(mono()), gettid(),
                            action, kind, long(key)) < 0 || fflush(journal)) std::abort();
  }
#endif
};

// Transport threads can still call the closed gate during static destruction.
Gate &gate() {
  static auto *g = new Gate;
  return *g;
}
}

Write::Write(char stage, const int64_t *stamps, int n)
    : kind(stage), keys(stamps), count(n) {
  auto &g = gate();
  std::lock_guard lock(g.mutex);
  admitted = !g.closed;
  if (admitted) {
    ++g.active;
    g.rows[int(kind)].in += count;
  }
#ifdef WITNESS
  for (int i = 0; i < count; ++i) {
    g.log(admitted ? '+' : 'x', kind, keys ? keys[i] : 0);
    if (!admitted && kind == 'C' && keys[i] == 9999999999LL) {
      g.late = true;
      g.changed.notify_all();
    }
  }
#endif
}

Write::~Write() {
  if (!admitted) return;
  auto &g = gate();
  std::lock_guard lock(g.mutex);
  g.rows[int(kind)].out += count;
#ifdef WITNESS
  for (int i = 0; i < count; ++i) g.log('-', kind, keys ? keys[i] : 0);
#endif
  if (--g.active == 0 && g.closed) g.changed.notify_all();
}

void after_b(int64_t key) {
#ifdef WITNESS
  if (key == 8888888888LL) {
    auto &g = gate();
    std::unique_lock lock(g.mutex);
    g.log('H','C',key);
    if (!g.changed.wait_for(lock, std::chrono::seconds(3), [&]{return g.closed;}))
      std::abort();
    g.log('U','C',key);
  }
#else
  (void)key;
#endif
}

void after_callbacks_dump() {
#ifdef WITNESS
  auto &g = gate();
  if (std::filesystem::exists(g.dir+"interrupt")) raise(SIGSTOP);
  if (std::filesystem::exists(g.dir+"during")) {
    std::unique_lock lock(g.mutex);
    g.log('F','-',0);
    if (!g.changed.wait_for(lock, std::chrono::seconds(2), [&]{return g.late;}))
      std::abort();
    g.log('Z','-',0);
  }
#endif
}

void close_and_drain() {
  auto &g = gate();
  std::unique_lock lock(g.mutex);
  g.closed = true;
  const auto cutoff = mono();
  const auto pending = g.active;
#ifdef WITNESS
  g.log('K','-',pending);
  g.changed.notify_all();
#endif
  g.changed.wait(lock, [&]{return !g.active;});
  const auto drained = mono();
  lock.unlock();
  service::join_sampler();
  const auto joined = mono();
  // No admitted writer remains. Rejected calls never update these counters.
  const auto path = std::string(getenv("SERVICE_DIR")) + "/boundary";
  FILE *f = fopen((path+".partial").c_str(), "wx");
  if (!f) std::abort();
  fprintf(f, "pid %d\ncutoff %ld\npending %u\ndrained %ld\njoined %ld\n",
          getpid(), long(cutoff), pending, long(drained), long(joined));
  for (int kind : {'R','D','O','C','S'})
    fprintf(f, "%c %u %u\n", kind, g.rows[kind].in, g.rows[kind].out);
  if (ferror(f) || fclose(f) || rename((path+".partial").c_str(), path.c_str()))
    std::abort();
#ifdef WITNESS
  if (std::filesystem::exists(g.dir+"during")) return;
  // Keep the node subscribed until the independently published late sentinel
  // actually visits the closed callback gate. Never linked in the passive build.
  lock.lock();
  if (!g.changed.wait_for(lock, std::chrono::seconds(2), [&]{return g.late;}))
    std::abort();
  g.log('Z','-',0);
#endif
}
}
