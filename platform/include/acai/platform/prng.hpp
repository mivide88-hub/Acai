// PRNG déterministe et portable (SplitMix64). On évite <random> : ses distributions diffèrent entre libstdc++ et libc++
// (donc entre Linux et macOS), ce qui casserait la reproductibilité des scénarios.
#pragma once

#include <cstdint>

namespace acai::platform {

class SplitMix64 {
 public:
  explicit SplitMix64(std::uint64_t seed) noexcept : state_(seed) {}

  std::uint64_t next_u64() noexcept {
    state_ += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = state_;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
  }

  // Entier uniforme dans [lo, hi], bornes incluses (léger biais modulo, sans importance pour du bruit simulé).
  std::int64_t range(std::int64_t lo, std::int64_t hi) noexcept {
    const std::uint64_t span = static_cast<std::uint64_t>(hi) - static_cast<std::uint64_t>(lo) + 1;
    return static_cast<std::int64_t>(static_cast<std::uint64_t>(lo) + next_u64() % span);
  }

 private:
  std::uint64_t state_;
};

}  // namespace acai::platform
