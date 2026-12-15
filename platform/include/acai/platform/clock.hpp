// Horloges (PLT-01) : une horloge monotone de référence, en nanosecondes, et une horloge simulée pour le rejeu.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>

namespace acai::platform {

using TimeNs = std::int64_t;

class Clock {
 public:
  virtual ~Clock() = default;
  virtual TimeNs now_ns() const noexcept = 0;
};

// Sur Apple Silicon la résolution réelle est plus grossière que 1 ns : la mesurer avec acai_bench.
class MonotonicClock final : public Clock {
 public:
  TimeNs now_ns() const noexcept override {
    const auto since_epoch = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<TimeNs>(std::chrono::duration_cast<std::chrono::nanoseconds>(since_epoch).count());
  }
};

// Horloge simulée : n'avance que sur ordre (scénarios et rejeu déterministes).
class SimClock final : public Clock {
 public:
  explicit SimClock(TimeNs start_ns = 0) noexcept : t_(start_ns) {}
  TimeNs now_ns() const noexcept override { return t_.load(std::memory_order_acquire); }
  void set_ns(TimeNs t) noexcept { t_.store(t, std::memory_order_release); }
  void advance_ns(TimeNs dt) noexcept { t_.fetch_add(dt, std::memory_order_acq_rel); }

 private:
  std::atomic<TimeNs> t_;
};

}  // namespace acai::platform
