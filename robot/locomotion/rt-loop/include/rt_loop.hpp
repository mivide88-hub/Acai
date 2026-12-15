// rt_loop.hpp — boucle de contrôle temps réel à période fixe (ROB-04, ROB-05, QUA-01).
// Cycle lecture -> mise à jour -> écriture ; réveil à échéance ABSOLUE (aucune dérive) ; échéances manquées comptées
// et publiées ; aucune allocation, aucune exception, aucun verrou dans la boucle. Les capacités réellement obtenues
// (mémoire verrouillée, SCHED_FIFO, cœur isolé, noyau PREEMPT_RT) sont mesurées et rapportées, jamais supposées.
#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace acai::rt {

struct Config {
    int64_t period_ns = 1'000'000;   // 1 kHz
    int cpu = -1;                    // cœur isolé (isolcpus=...) ; -1 : pas d'épinglage
    int priority = 80;               // priorité SCHED_FIFO
    bool lock_memory = true;         // mlockall(MCL_CURRENT | MCL_FUTURE)
    bool realtime = true;            // demander SCHED_FIFO
};

struct Capabilities {
    bool memory_locked = false;
    bool fifo = false;
    bool pinned = false;
    bool preempt_rt_kernel = false;
};

class IClock {
public:
    virtual ~IClock() = default;
    virtual int64_t now_ns() noexcept = 0;
    virtual void sleep_until_ns(int64_t t_ns) noexcept = 0;   // échéance absolue sur l'horloge monotone
};

// Horloge réelle : CLOCK_MONOTONIC + clock_nanosleep(TIMER_ABSTIME) sous Linux.
class MonotonicClock final : public IClock {
public:
    int64_t now_ns() noexcept override;
    void sleep_until_ns(int64_t t_ns) noexcept override;
};

class ICycle {
public:
    virtual ~ICycle() = default;
    virtual void read(uint64_t cycle, int64_t t_wake_ns) noexcept = 0;
    virtual void update() noexcept = 0;
    virtual void write() noexcept = 0;
};

// Gigue = écart absolu entre l'instant de réveil effectif et l'instant théorique. ROB-04 : le MAXIMUM doit rester
// <= 10 % de la période sur 24 h sous charge cognitive maximale. Histogramme fixe : aucune allocation.
class JitterStats {
public:
    static constexpr std::size_t kBins = 64;   // classes de 2 % de la période ; la dernière regroupe tout le reste
    void configure(int64_t period_ns) noexcept {
        period_ns_ = period_ns > 0 ? period_ns : 1;
        bin_ns_ = period_ns_ / 50 > 0 ? period_ns_ / 50 : 1;
        reset();
    }
    void reset() noexcept { hist_.fill(0); count_ = 0; max_ns_ = 0; sum_ns_ = 0; }
    void record(int64_t latency_ns) noexcept {
        const int64_t a = latency_ns < 0 ? -latency_ns : latency_ns;
        std::size_t bin = static_cast<std::size_t>(a / bin_ns_);
        if (bin >= kBins) bin = kBins - 1;
        ++hist_[bin];
        ++count_;
        sum_ns_ += a;
        if (a > max_ns_) max_ns_ = a;
    }
    uint64_t count() const noexcept { return count_; }
    int64_t max_ns() const noexcept { return max_ns_; }
    int64_t period_ns() const noexcept { return period_ns_; }
    double mean_ns() const noexcept { return count_ ? static_cast<double>(sum_ns_) / static_cast<double>(count_) : 0.0; }
    uint64_t bin_count(std::size_t i) const noexcept { return i < kBins ? hist_[i] : 0; }
    // Borne supérieure du p-ième centile (p dans ]0,1]), à la résolution de l'histogramme.
    int64_t percentile_ns(double p) const noexcept {
        if (count_ == 0) return 0;
        const double target = p * static_cast<double>(count_);
        uint64_t cum = 0;
        for (std::size_t i = 0; i < kBins; ++i) {
            cum += hist_[i];
            if (static_cast<double>(cum) >= target) return static_cast<int64_t>(i + 1) * bin_ns_;
        }
        return max_ns_;
    }
    // Critère ROB-04 en arithmétique entière : max <= percent % de la période.
    bool within_percent(int percent) const noexcept { return max_ns_ * 100 <= period_ns_ * percent; }

private:
    std::array<uint64_t, kBins> hist_{};
    uint64_t count_ = 0;
    int64_t period_ns_ = 1, bin_ns_ = 1, max_ns_ = 0, sum_ns_ = 0;
};

class RtLoop {
public:
    struct Snapshot {              // publication sans verrou (ROB-05), lisible depuis un autre fil
        uint64_t cycles = 0, deadline_misses = 0, skipped_cycles = 0;
        int64_t max_latency_ns = 0, worst_cycle_ns = 0;
    };

    RtLoop(const Config& cfg, IClock& clk, ICycle& cyc) noexcept : cfg_(cfg), clk_(clk), cyc_(cyc) { stats_.configure(cfg.period_ns); }

    Capabilities setup() noexcept;          // verrouillage mémoire, priorité, affinité ; ne bloque ni n'échoue jamais
    void run(uint64_t cycles) noexcept;     // exécute `cycles` cycles
    Snapshot snapshot() const noexcept {
        return {a_cycles_.load(std::memory_order_relaxed), a_misses_.load(std::memory_order_relaxed),
                a_skipped_.load(std::memory_order_relaxed), a_max_lat_.load(std::memory_order_relaxed),
                a_worst_.load(std::memory_order_relaxed)};
    }
    const JitterStats& stats() const noexcept { return stats_; }

private:
    Config cfg_;
    IClock& clk_;
    ICycle& cyc_;
    JitterStats stats_;
    uint64_t cycle_ = 0, misses_ = 0, skipped_ = 0;
    int64_t worst_cycle_ = 0;
    std::atomic<uint64_t> a_cycles_{0}, a_misses_{0}, a_skipped_{0};
    std::atomic<int64_t> a_max_lat_{0}, a_worst_{0};
};

}  // namespace acai::rt
