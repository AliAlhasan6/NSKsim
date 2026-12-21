// Linux x86-64 glibc. Private, one-operation build, no PLT entry/exit hooks.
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

enum { ACTIVATE = 1, OPEN, PREINIT, BIND, CLOSE };
enum { CHANNEL = 3, MAIN = 1, CALLER = 2 };
struct identity { uint64_t dev, ino, size, ctime_ns; };
#include <approved.h>

#ifdef SYNTHETIC
#define MAGIC "W5TOY02"
#define TARGET ROOT "/toy"
#define SOURCE ROOT "/caller.so"
#define SONAME SOURCE
#else
#define MAGIC "W5BRG02"
#define TARGET ROOT "/passive/lib/ros_gz_bridge/parameter_bridge"
#define SOURCE "/opt/ros/jazzy/opt/gz_transport_vendor/lib/libgz-transport13.so.13.6.0"
#define SONAME "/opt/ros/jazzy/opt/gz_transport_vendor/lib/libgz-transport13.so.13"
#define LIMIT 2048
#endif

struct event {
    _Atomic unsigned seq;
    unsigned kind, pid, tid, from, to, index, flags;
    uint64_t ns;
    struct identity id;
    char name[184];
};
struct journal {
    char magic[8], token[16];
    unsigned parent, pid, capacity;
    _Atomic unsigned generation, reserved, lost, fault, active, abi, calls[20], unknown;
    struct event events[LIMIT];
};
_Static_assert(ATOMIC_INT_LOCK_FREE == 2 && sizeof(struct event) == 256 &&
               sizeof(struct journal) == 144 + LIMIT * 256, "journal ABI");
static struct journal *book;

static uint64_t ns(struct timespec t) { return t.tv_sec * 1000000000ULL + t.tv_nsec; }

static struct identity identity(struct stat s) {
    return (struct identity){s.st_dev, s.st_ino, s.st_size, ns(s.st_ctim)};
}

static void fail(void) { atomic_store(&book->fault, 1); }

static void record(unsigned kind, unsigned from, unsigned to, unsigned index,
                   unsigned flags, const char *name, const struct identity *id) {
    atomic_fetch_add(&book->active, 1);
    unsigned n = atomic_load(&book->reserved);
    // Saturate. Even a fault storm cannot wrap and recycle a published slot.
    while (n < LIMIT && !atomic_compare_exchange_weak(&book->reserved, &n, n+1)) {}
    if (n == LIMIT) {
        atomic_fetch_add(&book->lost, 1);
        fail();
    } else {
        struct event *e = &book->events[n];
        struct timespec t = {0};
        if (clock_gettime(CLOCK_MONOTONIC, &t)) fail();
        e->ns = ns(t);
        e->kind = kind;
        e->pid = getpid();
        e->tid = gettid();
        e->from = from;
        e->to = to;
        e->index = index;
        e->flags = flags;
        if (id) e->id = *id;
        if (name) {
            size_t len = strnlen(name, sizeof e->name);
            if (len == sizeof e->name) fail();
            else memcpy(e->name, name, len);
        }
        atomic_store_explicit(&e->seq, n+1, memory_order_release);
    }
    atomic_fetch_sub(&book->active, 1);
}

unsigned la_version(unsigned abi) {
    struct stat s;
    char exe[sizeof TARGET + 1] = {0};
    if (abi != LAV_CURRENT || getuid() != geteuid() || !getuid() ||
        fstat(CHANNEL, &s) || s.st_uid != getuid() || s.st_size != sizeof *book ||
        fcntl(CHANNEL, F_GET_SEALS) != (F_SEAL_SHRINK | F_SEAL_GROW) ||
        readlink("/proc/self/exe", exe, sizeof exe) != sizeof TARGET-1 ||
        strcmp(exe, TARGET) || stat("/proc/self/exe", &s)) return 0;
    struct identity id = identity(s);
    if (memcmp(&id, &target_id, sizeof id)) return 0;
    struct journal *p = mmap(NULL, sizeof *p, PROT_READ | PROT_WRITE, MAP_SHARED, CHANNEL, 0);
    if (p == MAP_FAILED || memcmp(p->magic, MAGIC, 8) || p->capacity != LIMIT ||
        p->pid != (unsigned)getpid() || p->parent != (unsigned)getppid()) return 0;
    unsigned i = 0;
    while (i < sizeof tokens / sizeof tokens[0] && memcmp(tokens[i], p->token, 16)) ++i;
    if (i == sizeof tokens / sizeof tokens[0]) return 0;
    book = p;
    if (atomic_fetch_add(&p->generation, 1)) fail();
    p->abi = abi;
    record(ACTIVATE, 0, 0, 0, 0, NULL, NULL);
    return LAV_CURRENT;
}

unsigned la_objopen(struct link_map *map, Lmid_t namespace, uintptr_t *cookie) {
    *cookie = 0;
    if (namespace != LM_ID_BASE) fail();
    const char *name = map->l_name;
    if (!strcmp(name, "linux-vdso.so.1")) return LA_FLG_BINDTO;
    struct stat s;
    if (stat(*name ? name : "/proc/self/exe", &s) || !S_ISREG(s.st_mode)) {
        fail();
        return LA_FLG_BINDTO;
    }
    struct identity id = identity(s);
    if (!*name) {
        *cookie = MAIN;
        if (memcmp(&id, &target_id, sizeof id)) fail();
        name = TARGET;
    } else if (!strcmp(name, SOURCE) || !strcmp(name, SONAME)) {
        *cookie = CALLER;
        if (memcmp(&id, &source_id, sizeof id)) fail();
    } else {
        // Unrelated DSOs cannot contribute evidence. Keep BINDTO so a
        // definition there is positively observed with an invalid cookie.
        if ((id.dev == source_id.dev && id.ino == source_id.ino) ||
            (id.dev == target_id.dev && id.ino == target_id.ino) ||
            strstr(name, "libgz-transport")) fail();
        return LA_FLG_BINDTO;
    }
    record(OPEN, *cookie, 0, 0, 0, name, &id);
    return LA_FLG_BINDTO | (*cookie == CALLER ? LA_FLG_BINDFROM : 0);
}

void la_preinit(uintptr_t *cookie) {
    record(PREINIT, *cookie, 0, 0, 0, NULL, NULL);
}

uintptr_t la_symbind64(Elf64_Sym *sym, unsigned index, uintptr_t *from, uintptr_t *to,
                       unsigned *flags, const char *name) {
    if (!strncmp(name, "zmq_", 4)) {
        // Independent activity count precedes reservation, including losses.
        static const char *const names[] = {
#define Z(i, symbol) [i] = #symbol,
#include "symbols.def"
#undef Z
        };
        unsigned i = 0;
        while (i < 20 && strcmp(name, names[i])) ++i;
        atomic_fetch_add(i < 20 ? &book->calls[i] : &book->unknown, 1);
        record(BIND, *from, *to, index, *flags, name, NULL);
    }
    return sym->st_value;
}

unsigned la_objclose(uintptr_t *cookie) {
    if (*cookie) record(CLOSE, *cookie, 0, 0, 0, NULL, NULL);
    return 0;
}
