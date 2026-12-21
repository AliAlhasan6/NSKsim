// Linux x86-64 glibc audit ABI. Built for one private directory only.
#define _GNU_SOURCE
#include <fcntl.h>
#include <link.h>
#include <stdatomic.h>
#include <stdint.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

enum { ACTIVATE = 1, OPEN, READY, BIND, CLOSE };
enum { LIMIT = 64, CHANNEL = 3 };
struct event {
    _Atomic unsigned committed;
    unsigned kind, pid, tid, generation, from, to, index;
    uint64_t ns, dev, ino, size, ctime_ns, flags;
    char name[112];
};
struct journal {
    char magic[8], token[16];
    unsigned capacity;
    _Atomic unsigned generations, reserved, lost, fault, active, overlaps;
    unsigned abi;
    struct event events[LIMIT];
};
_Static_assert(ATOMIC_INT_LOCK_FREE == 2 && sizeof(struct event) == 192 &&
               sizeof(struct journal) == 56 + 192 * LIMIT, "journal ABI");

static struct journal *logbook;
static unsigned generation;
static char exe[112];

static void fault(void) { atomic_store(&logbook->fault, 1); }

static uint64_t nanos(struct timespec t) {
    return t.tv_sec * 1000000000ULL + t.tv_nsec;
}

// A slot is never reused. Reservation order need not be completion order.
static unsigned record(unsigned kind, unsigned from, unsigned to, unsigned index,
                       const char *name, const struct stat *identity, unsigned flags) {
    if (atomic_fetch_add(&logbook->active, 1))
        atomic_fetch_add(&logbook->overlaps, 1);
    unsigned n = atomic_fetch_add(&logbook->reserved, 1);
    if (n >= logbook->capacity) {
        atomic_fetch_add(&logbook->lost, 1);
        fault();
        atomic_fetch_sub(&logbook->active, 1);
        return 0;
    }
    struct event *e = &logbook->events[n];
    struct timespec t = {0};
    if (clock_gettime(CLOCK_MONOTONIC, &t)) fault();
    e->ns = nanos(t);
    e->kind = kind;
    e->pid = getpid();
    e->tid = gettid();
    e->generation = generation;
    e->from = from;
    e->to = to;
    e->index = index;
    e->flags = flags;
    if (name) {
        size_t len = strnlen(name, sizeof e->name);
        if (len == sizeof e->name) fault();
        else memcpy(e->name, name, len);
    }
    if (identity) {
        e->dev = identity->st_dev;
        e->ino = identity->st_ino;
        e->size = identity->st_size;
        e->ctime_ns = nanos(identity->st_ctim);
    }
    atomic_store_explicit(&e->committed, n + 1, memory_order_release);
    atomic_fetch_sub(&logbook->active, 1);
    return n + 1;
}

unsigned la_version(unsigned abi) {
    struct stat s;
    if (abi != LAV_CURRENT || fstat(CHANNEL, &s) || s.st_size != sizeof *logbook ||
        fcntl(CHANNEL, F_GET_SEALS) != (F_SEAL_SHRINK | F_SEAL_GROW)) return 0;
    ssize_t len = readlink("/proc/self/exe", exe, sizeof exe - 1);
    if (len <= 0 || len >= (ssize_t)sizeof exe - 1 ||
        (strcmp(exe, ROOT "/toy") && strcmp(exe, ROOT "/negative"))) return 0;
    struct journal *p = mmap(NULL, sizeof *p, PROT_READ | PROT_WRITE, MAP_SHARED, CHANNEL, 0);
    if (p == MAP_FAILED || memcmp(p->magic, "NSKW5C1", 8) ||
        !p->capacity || p->capacity > LIMIT) return 0;
    logbook = p;
    generation = atomic_fetch_add(&p->generations, 1) + 1;
    if (generation != 1) fault();
    p->abi = abi;
    record(ACTIVATE, 0, 0, 0, NULL, NULL, 0);
    return LAV_CURRENT;
}

unsigned la_objopen(struct link_map *map, Lmid_t ns, uintptr_t *cookie) {
    *cookie = 0;
    if (ns != LM_ID_BASE) fault();
    const char *name = map->l_name;
    if (!strcmp(name, "linux-vdso.so.1") || !strcmp(name, "/lib64/ld-linux-x86-64.so.2") ||
        !strcmp(name, "/lib/x86_64-linux-gnu/libc.so.6")) return LA_FLG_BINDTO;
    struct stat s = {0};
    if (!*name) {
        if (stat("/proc/self/exe", &s)) fault();
        name = exe;
    } else if ((strcmp(name, ROOT "/caller.so") && strcmp(name, ROOT "/other.so")) ||
               lstat(name, &s) || !S_ISREG(s.st_mode)) {
        fault();
    }
    *cookie = record(OPEN, 0, 0, 0, name, &s, 0);
    return LA_FLG_BINDTO | (!strcmp(name, ROOT "/caller.so") ? LA_FLG_BINDFROM : 0);
}

void la_preinit(uintptr_t *cookie) {
    record(READY, *cookie, 0, 0, NULL, NULL, 0);
}

uintptr_t la_symbind64(Elf64_Sym *sym, unsigned index, uintptr_t *from, uintptr_t *to,
                       unsigned *flags, const char *name) {
    if (!strncmp(name, "zmq_", 4))
        record(BIND, *from, *to, index, name, NULL, *flags);
    return sym->st_value;
}

unsigned la_objclose(uintptr_t *cookie) {
    if (*cookie) record(CLOSE, *cookie, 0, 0, NULL, NULL, 0);
    return 0;
}
