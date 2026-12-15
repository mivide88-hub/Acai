// Automate hiérarchique de modes (EXE-01) : INITIALISATION, REPOS, EXPLORATION, INTERACTION, DÉPLACEMENT, CONSOLIDATION,
// DÉGRADÉ, MISE EN SÉCURITÉ. Familles : démarrage {INITIALISATION} · repos {REPOS} · actif {EXPLORATION, INTERACTION, DÉPLACEMENT}
// · maintenance {CONSOLIDATION} · anormal {DÉGRADÉ, MISE EN SÉCURITÉ}.
// MISE EN SÉCURITÉ est atteignable depuis tout mode. On ne sort de DÉGRADÉ et de MISE EN SÉCURITÉ que par REPOS (point de contrôle).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "acai/executive/types.hpp"

namespace acai::executive {

class ModeManager {
 public:
  using Mode = idl::ExecMode;
  struct Result {
    bool applied = false;
    Mode from = Mode::initialization;
    Mode to = Mode::initialization;
    std::string refusal;  // vide si appliqué ou si on était déjà dans ce mode
  };

  static bool is_active_family(Mode m) { return m == Mode::exploration || m == Mode::interaction || m == Mode::travel; }

  static bool allowed(Mode from, Mode to) {
    if (from == to) return false;
    if (to == Mode::safing) return true;  // depuis tout mode
    switch (from) {
      case Mode::initialization: return to == Mode::rest || to == Mode::degraded;
      case Mode::rest: return is_active_family(to) || to == Mode::consolidation || to == Mode::degraded;
      case Mode::exploration:
      case Mode::interaction:
      case Mode::travel: return is_active_family(to) || to == Mode::rest || to == Mode::degraded;
      case Mode::consolidation: return is_active_family(to) || to == Mode::rest || to == Mode::degraded;  // interruptible (APP-05)
      case Mode::degraded:
      case Mode::safing: return to == Mode::rest;
    }
    return false;
  }

  // Chemin autorisé de `from` vers `to` : direct, ou par REPOS. Vide si impossible ou si déjà dans `to`.
  static std::vector<Mode> route(Mode from, Mode to) {
    if (from == to) return {};
    if (allowed(from, to)) return {to};
    if (allowed(from, Mode::rest) && allowed(Mode::rest, to)) return {Mode::rest, to};
    return {};
  }

  Mode current() const { return mode_; }
  TimeNs since() const { return since_; }
  std::uint64_t transitions() const { return transitions_; }
  std::uint64_t refusals() const { return refusals_; }

  Result request(Mode to, TimeNs now) {
    Result r;
    r.from = mode_;
    r.to = to;
    if (to == mode_) return r;
    if (!allowed(mode_, to)) {
      ++refusals_;
      r.refusal = std::string("transition_not_allowed:") + idl::to_string(mode_) + ">" + idl::to_string(to);
      return r;
    }
    mode_ = to;
    since_ = now;
    ++transitions_;
    r.applied = true;
    return r;
  }

 private:
  Mode mode_ = Mode::initialization;
  TimeNs since_ = 0;
  std::uint64_t transitions_ = 0;
  std::uint64_t refusals_ = 0;
};

}  // namespace acai::executive
