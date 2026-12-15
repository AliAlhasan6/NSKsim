#include "events.hh"
#include <zmq.h>
#include <string_view>
#include <cstdlib>
#include <cstdio>

namespace {
// One joined publisher pipe. Retain the complete frames until their batch flush.
// Ignore all other topics. Fail closed on a changed multipart format.
struct Frames {
  void *owner = nullptr;
  int part = 0;
  int64_t key = -1;
  int64_t accept(void *pipe, zmq_msg_t *msg) {
    std::string_view data(static_cast<const char *>(zmq_msg_data(msg)), zmq_msg_size(msg));
    if (!part) {
      constexpr size_t n = sizeof(topic) - 1;
      if (!zmq_msg_more(msg) || data.size() < n || data.substr(data.size() - n) != topic)
        return -1;
      owner = pipe;
    }
    if (pipe != owner)
      std::abort();
    bool more = zmq_msg_more(msg);
    if (++part == 3) {
      Pose pose;
      if (!pose.ParseFromArray(data.data(), data.size()) || !pose.has_header())
        std::abort();
      key = stamp(pose);
    }
    if (more)
      return -1;
    if (part != 4 || data != "gz.msgs.Pose") {
      std::fprintf(stderr, "unexpected final frame %d size %zu\n", part, data.size());
      std::abort();
    }
    part = 0;
    return key;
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
  auto s = batch.frames.accept(pipe, m);
  if (s >= 0) {
    if (batch.size == 256 || (batch.size && batch.pipe != pipe))
      std::abort();
    batch.pipe = pipe;
    batch.keys[batch.size++] = s;
  }
  return true;
}
extern "C" void __wrap__ZN3zmq6pipe_t5flushEv(void *pipe) {
  if (!batch.size || pipe != batch.pipe)
    return __real__ZN3zmq6pipe_t5flushEv(pipe);
  if (inject && batch.keys[0] == 10 * period)
    delay('A', batch.keys[0], 35);
  auto lo = now();
  __real__ZN3zmq6pipe_t5flushEv(pipe);
  auto hi = now();
  ++batch.seq;
  for (int i = 0; i < batch.size; ++i)
    log_event('R', batch.keys[i], lo, hi, batch.seq);
  batch.size = 0;
}
extern "C" int fixture_real_recv(zmq_msg_t *, void *, int);
extern "C" int zmq_msg_recv(zmq_msg_t *msg, void *socket, int flags) {
  thread_local Frames read;
  int rc = fixture_real_recv(msg, socket, flags);
  if (rc >= 0) {
    auto t = now();
    auto s = read.accept(socket, msg);
    if (s >= 0) {
      log_event('D', s, t);
      if (inject && s == 32 * period)
        delay('H', s, 22);
    }
  }
  return rc;
}
