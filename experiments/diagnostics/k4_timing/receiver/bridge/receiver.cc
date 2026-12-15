// Linked only into the private probe parameter_bridge. One isolated partition,
// one publisher connection, no reconnects. All output is deferred to shutdown.
#include "../events.hh"
#include <zmq.h>
#include <atomic>
#include <chrono>
#include <filesystem>
#include <cstdio>
#include <thread>
#include <string_view>

namespace {
struct Event {
  int64_t key, lo, hi;
  int tid, batch;
  char kind;
};
struct Trace {
  Event rows[2 * 65536 + 8];
  std::atomic<unsigned> used{0}, other{0};
  std::string prefix, k4, k0;
  bool control;
  std::filesystem::path file;
  FILE *out;
  Trace() {
    const char *part = getenv("GZ_PARTITION"), *dir = getenv("K4_TRACE_DIR");
    if (!part || !dir || !*dir)
      std::abort();
    prefix = std::string("@/") + part + "@";
    k4 = prefix + topic;
    k0 = prefix + "/model/robot_0/pose";
    control = getenv("K4_TEST_INJECT") != nullptr;
    file = std::filesystem::path(dir) / ("receiver-" + std::to_string(getpid()) + ".csv");
    out = fopen((file.string() + ".partial").c_str(), "wx");
    if (!out)
      std::abort();
  }
  void add(char stage, int64_t key, int64_t lo, int64_t hi, int batch = 0) {
    thread_local int tid = gettid();
    unsigned i = used.fetch_add(1);
    if (i < std::size(rows))
      rows[i] = {key, lo, hi, tid, batch, stage};
  }
  void hold(char kind, int64_t s, int ms) {
    auto lo = now();
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    add(kind, s, lo, now());
  }
  ~Trace() {
    fprintf(out, "stage,stamp_ns,lo_ns,hi_ns,tid,batch\n");
    const unsigned n = used.load();
    for (unsigned i = 0; i < n && i < std::size(rows); ++i) {
      auto &r = rows[i];
      fprintf(out, "%c,%ld,%ld,%ld,%d,%d\n", r.kind, long(r.key), long(r.lo), long(r.hi), r.tid,
              r.batch);
    }
    fprintf(out, "F,%u,%zu,%u,%d,0\n", n, n > std::size(rows) ? n - std::size(rows) : 0,
            other.load(), getpid());
    if (ferror(out) || fclose(out) || rename((file.string() + ".partial").c_str(), file.c_str()))
      fprintf(stderr, "incomplete receiver trace\n");
  }
} trace;

// Select the full Gazebo topic only on the first frame. Ignore subscription
// commands and other protocols. Read Pose independently at write and receive.
struct Frames {
  void *owner = nullptr;
  int part = 0;
  bool selected = false, hold = false;
  int64_t key = -1;
  int64_t accept(void *pipe, zmq_msg_t *msg, bool receive) {
    std::string_view bytes(static_cast<const char *>(zmq_msg_data(msg)), zmq_msg_size(msg));
    bool more = zmq_msg_more(msg);
    if (!part) {
      if (!more || bytes.substr(0, trace.prefix.size()) != trace.prefix)
        return -1;
      owner = pipe;
      selected = bytes == trace.k4;
      hold = receive && trace.control && bytes == trace.k0;
    }
    if (pipe != owner)
      std::abort();
    ++part;
    if ((selected || hold) && part == 3) {
      Pose pose;
      if (!pose.ParseFromArray(bytes.data(), bytes.size()) || !pose.has_header())
        std::abort();
      key = stamp(pose);
    }
    if (more)
      return -1;
    if (part != 4 || ((selected || hold) && bytes != "gz.msgs.Pose"))
      std::abort();
    part = 0;
    if (selected)
      return key;
    if (receive)
      ++trace.other;
    // Block the reception thread on the preceding robot 0 message.
    if (hold && key == 3000000000LL)
      trace.hold('S', key, 165);
    return -1;
  }
};
struct Batch {
  Frames frames;
  int64_t keys[256];
  int size = 0, seq = 0;
  void *pipe = nullptr;
};
thread_local Batch batch;
} // namespace

extern "C" bool __real__ZN3zmq6pipe_t5writeEPKNS_5msg_tE(void *, zmq_msg_t *);
extern "C" void __real__ZN3zmq6pipe_t5flushEv(void *);
extern "C" bool __wrap__ZN3zmq6pipe_t5writeEPKNS_5msg_tE(void *pipe, zmq_msg_t *m) {
  if (!__real__ZN3zmq6pipe_t5writeEPKNS_5msg_tE(pipe, m))
    return false;
  auto s = batch.frames.accept(pipe, m, false);
  if (s >= 0) {
    if (batch.size == 256 || (batch.size && batch.pipe != pipe))
      std::abort();
    batch.pipe = pipe;
    batch.keys[batch.size++] = s;
  }
  return true;
}
extern "C" void __wrap__ZN3zmq6pipe_t5flushEv(void *pipe) {
  if (!batch.size || batch.pipe != pipe)
    return __real__ZN3zmq6pipe_t5flushEv(pipe);
  if (trace.control && batch.keys[0] == 2000000000LL)
    trace.hold('A', batch.keys[0], 35);
  auto lo = now();
  __real__ZN3zmq6pipe_t5flushEv(pipe);
  auto hi = now();
  ++batch.seq;
  for (int i = 0; i < batch.size; i++)
    trace.add('R', batch.keys[i], lo, hi, batch.seq);
  batch.size = 0;
}
extern "C" int fixture_real_recv(zmq_msg_t *, void *, int);
extern "C" int zmq_msg_recv(zmq_msg_t *msg, void *socket, int flags) {
  thread_local Frames read;
  int rc = fixture_real_recv(msg, socket, flags);
  if (rc >= 0) {
    auto t = now();
    auto key = read.accept(socket, msg, true);
    if (key >= 0)
      trace.add('D', key, t, t);
  }
  return rc;
}
