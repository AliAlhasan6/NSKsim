#define _GNU_SOURCE
#include <pthread.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

#ifdef NEGATIVE
#define zmq_msg_size omitted
#endif
#define Z(i, name) unsigned name(unsigned x) { return x + i + 1; }
#include "symbols.def"
#undef Z

extern unsigned dispatch(unsigned, unsigned);
static pthread_barrier_t gate;
static int tids[4];
static long entered, quorum, warm, cpu, elapsed;
static unsigned result;

static long ns(clockid_t clock) {
    struct timespec t;
    if (clock_gettime(clock, &t)) abort();
    return t.tv_sec * 1000000000L + t.tv_nsec;
}

static void check(unsigned i) {
    if (dispatch(i, 0) != i + 1) abort();
}

static void *worker(void *arg) {
    unsigned lane = (uintptr_t)arg;
    tids[lane] = gettid();
    int r = pthread_barrier_wait(&gate);
    if (r && r != PTHREAD_BARRIER_SERIAL_THREAD) abort();
    for (unsigned i = 4 + lane; i < 18; i += 4) check(i);
    return NULL;
}

static void shutdown_calls(void) {
    long shutdown = ns(CLOCK_MONOTONIC);
    check(18);
    check(19);
    printf("%d %ld %ld %ld %ld %ld %ld %ld %d %d %d %d %u\n",
           getpid(), entered, quorum, warm, cpu, elapsed, shutdown,
           ns(CLOCK_MONOTONIC), tids[0], tids[1], tids[2], tids[3], result);
}

int main(int argc, char **argv) {
    entered = ns(CLOCK_MONOTONIC);
    if (argc == 2 && argv[1][0] == 'r') {
        execl(argv[0], argv[0], (char *)NULL);
        return 2;
    }
    if (atexit(shutdown_calls)) return 3;
    for (unsigned i = 0; i < 4; ++i) check(i);
    quorum = ns(CLOCK_MONOTONIC);
    if (argc == 2) raise(SIGKILL);

    pthread_t threads[4];
    if (pthread_barrier_init(&gate, NULL, 4)) return 4;
    for (uintptr_t i = 0; i < 4; ++i)
        if (pthread_create(&threads[i], NULL, worker, (void *)i)) return 5;
    for (unsigned i = 0; i < 4; ++i)
        if (pthread_join(threads[i], NULL)) return 6;

    for (unsigned i = 0; i < 100000; ++i) result = dispatch(i % 4, result);
    cpu = ns(CLOCK_PROCESS_CPUTIME_ID);
    warm = ns(CLOCK_MONOTONIC);
    for (unsigned i = 0; i < 8000000; ++i) result = dispatch(i % 4, result);
    elapsed = ns(CLOCK_MONOTONIC) - warm;
    cpu = ns(CLOCK_PROCESS_CPUTIME_ID) - cpu;
    return result != 20250000;
}
