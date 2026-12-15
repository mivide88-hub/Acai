// jitter_bench — mesure de la gigue de réveil d'une boucle à période fixe (ROB-04), à lancer SUR LA CIBLE
// (noyau PREEMPT_RT, cœur isolé, charge cognitive maximale en parallèle, par ex. stress-ng).
// Verdict : gigue maximale <= 10 % de la période. Code de sortie 0 = conforme, 1 = non conforme, 2 = usage.
//   jitter_bench --period-us 1000 --seconds 86400 --cpu 3 --prio 90 [--no-rt] [--busy-us 100]
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "rt_loop.hpp"

using namespace acai::rt;

struct BusyCycle : ICycle {                // charge de calcul factice : occupe le CPU busy_ns par cycle
    int64_t busy_ns = 0;
    MonotonicClock* clk = nullptr;
    volatile uint64_t sink = 0;
    void read(uint64_t, int64_t) noexcept override {}
    void update() noexcept override {
        if (busy_ns <= 0) return;
        const int64_t end = clk->now_ns() + busy_ns;
        while (clk->now_ns() < end) sink = sink + 1;
    }
    void write() noexcept override {}
};

int main(int argc, char** argv) {
    Config cfg;
    double seconds = 10.0;
    int64_t busy_us = 0;
    for (int i = 1; i < argc; ++i) {
        auto arg = [&](const char* name) { return std::strcmp(argv[i], name) == 0 && i + 1 < argc; };
        if (arg("--period-us")) cfg.period_ns = std::atoll(argv[++i]) * 1000;
        else if (arg("--seconds")) seconds = std::atof(argv[++i]);
        else if (arg("--cpu")) cfg.cpu = std::atoi(argv[++i]);
        else if (arg("--prio")) cfg.priority = std::atoi(argv[++i]);
        else if (arg("--busy-us")) busy_us = std::atoll(argv[++i]);
        else if (std::strcmp(argv[i], "--no-rt") == 0) { cfg.realtime = false; cfg.lock_memory = false; }
        else { std::fprintf(stderr, "usage: %s [--period-us N] [--seconds S] [--cpu C] [--prio P] [--busy-us N] [--no-rt]\n", argv[0]); return 2; }
    }
    MonotonicClock clk;
    BusyCycle cyc;
    cyc.clk = &clk;
    cyc.busy_ns = busy_us * 1000;
    RtLoop loop(cfg, clk, cyc);
    const Capabilities caps = loop.setup();
    const uint64_t cycles = static_cast<uint64_t>(seconds * 1e9 / static_cast<double>(cfg.period_ns));
    loop.run(cycles);
    const JitterStats& s = loop.stats();
    const RtLoop::Snapshot snap = loop.snapshot();
    const bool jitter_ok = s.within_percent(10);
    const bool target_ok = caps.fifo && caps.memory_locked && caps.preempt_rt_kernel;
    std::printf("{\"period_us\": %lld, \"cycles\": %llu, \"max_us\": %.1f, \"mean_us\": %.2f, \"p99_us\": %.1f, \"p999_us\": %.1f,\n"
                " \"deadline_misses\": %llu, \"worst_cycle_us\": %.1f, \"budget_10pct_us\": %.1f,\n"
                " \"fifo\": %s, \"memory_locked\": %s, \"pinned\": %s, \"preempt_rt_kernel\": %s,\n"
                " \"jitter_within_10pct\": %s, \"target_configuration_ok\": %s}\n",
                static_cast<long long>(cfg.period_ns / 1000), static_cast<unsigned long long>(s.count()),
                static_cast<double>(s.max_ns()) / 1e3, s.mean_ns() / 1e3, static_cast<double>(s.percentile_ns(0.99)) / 1e3,
                static_cast<double>(s.percentile_ns(0.999)) / 1e3, static_cast<unsigned long long>(snap.deadline_misses),
                static_cast<double>(snap.worst_cycle_ns) / 1e3, static_cast<double>(cfg.period_ns) / 1e4,
                caps.fifo ? "true" : "false", caps.memory_locked ? "true" : "false", caps.pinned ? "true" : "false",
                caps.preempt_rt_kernel ? "true" : "false", jitter_ok ? "true" : "false", target_ok ? "true" : "false");
    if (!target_ok)
        std::fprintf(stderr, "ATTENTION : configuration temps reel incomplete (FIFO/mlockall/PREEMPT_RT) : ce resultat NE VALIDE PAS ROB-04.\n");
    return jitter_ok && target_ok ? 0 : 1;
}
