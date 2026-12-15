// rt_loop.cpp — parties dépendantes de la plateforme (Linux : PREEMPT_RT) et boucle d'exécution.
#include "rt_loop.hpp"

#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <time.h>
#endif

namespace acai::rt {

#if defined(__linux__)
int64_t MonotonicClock::now_ns() noexcept {
    timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1'000'000'000LL + ts.tv_nsec;
}
void MonotonicClock::sleep_until_ns(int64_t t_ns) noexcept {
    timespec ts{};
    ts.tv_sec = static_cast<time_t>(t_ns / 1'000'000'000LL);
    ts.tv_nsec = static_cast<long>(t_ns % 1'000'000'000LL);
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {}
}
#else   // hors Linux (poste de développement) : même interface, aucune garantie temps réel
int64_t MonotonicClock::now_ns() noexcept {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
void MonotonicClock::sleep_until_ns(int64_t t_ns) noexcept {
    std::this_thread::sleep_until(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(t_ns)));
}
#endif

Capabilities RtLoop::setup() noexcept {
    Capabilities caps;
#if defined(__linux__)
    if (cfg_.lock_memory) caps.memory_locked = (mlockall(MCL_CURRENT | MCL_FUTURE) == 0);
    if (cfg_.cpu >= 0) {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(cfg_.cpu, &set);
        caps.pinned = (sched_setaffinity(0, sizeof set, &set) == 0);
    }
    if (cfg_.realtime) {
        sched_param sp{};
        sp.sched_priority = cfg_.priority;
        caps.fifo = (sched_setscheduler(0, SCHED_FIFO, &sp) == 0);
    }
    if (FILE* f = std::fopen("/sys/kernel/realtime", "r")) {
        int v = 0;
        if (std::fscanf(f, "%d", &v) == 1) caps.preempt_rt_kernel = (v == 1);
        std::fclose(f);
    }
    {   // pré-faute de la pile : aucun défaut de page à froid dans la boucle
        volatile char stack_touch[64 * 1024];
        std::memset(const_cast<char*>(stack_touch), 0, sizeof stack_touch);
    }
#endif
    return caps;
}

void RtLoop::run(uint64_t cycles) noexcept {
    int64_t next = clk_.now_ns() + cfg_.period_ns;           // premier réveil théorique
    for (uint64_t i = 0; i < cycles; ++i) {
        clk_.sleep_until_ns(next);                           // échéance absolue : pas de dérive cumulée
        const int64_t t_wake = clk_.now_ns();
        stats_.record(t_wake - next);
        cyc_.read(cycle_, t_wake);                           // ROB-05 : lecture -> mise à jour -> écriture
        cyc_.update();
        cyc_.write();
        const int64_t t_end = clk_.now_ns();
        const int64_t work = t_end - t_wake;
        if (work > worst_cycle_) worst_cycle_ = work;
        ++cycle_;
        next += cfg_.period_ns;
        if (t_end > next) {                                  // échéance manquée : comptée, puis resynchronisation
            const int64_t skipped = (t_end - next) / cfg_.period_ns + 1;
            next += skipped * cfg_.period_ns;
            ++misses_;
            skipped_ += static_cast<uint64_t>(skipped);
        }
        a_cycles_.store(cycle_, std::memory_order_relaxed);
        a_misses_.store(misses_, std::memory_order_relaxed);
        a_skipped_.store(skipped_, std::memory_order_relaxed);
        a_max_lat_.store(stats_.max_ns(), std::memory_order_relaxed);
        a_worst_.store(worst_cycle_, std::memory_order_relaxed);
    }
}

}  // namespace acai::rt
