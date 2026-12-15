// Arbitre d'objectifs (EXE-03). Six classes de priorité (1 = sécurité ... 6 = maintenance) ; à l'intérieur d'une classe, des
// utilités ; des contraintes dures qui excluent des buts ; une hystérésis contre les oscillations.
//
//   score = (7 - classe) * 1 000 000 + utilité (0..1000)         entiers : comparaison exacte, rejouable partout
//   - une classe STRICTEMENT plus prioritaire passe devant tout de suite (sécurité, énergie critique, ordre humain) ;
//   - à classe égale, on ne change de but qu'après `min_commit_ms` d'engagement ET si l'utilité dépasse de `switch_margin` ;
//   - un but exclu par une contrainte « qui abandonne » est abandonné, sinon il est suspendu (il reprendra s'il redevient autorisé).
#pragma once

#include <algorithm>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "acai/executive/types.hpp"

namespace acai::executive {

struct Evaluation {
  std::uint64_t chosen_id = 0;    // 0 = aucun but actif
  std::uint64_t previous_id = 0;  // but actif avant l'évaluation
  bool changed = false;           // le but actif a changé
  std::vector<idl::ScoredOption> options;
  std::vector<std::uint64_t> abandoned;  // abandonnés par une contrainte
  std::vector<std::uint64_t> suspended;  // suspendus (contrainte ou remplacement)
  std::vector<std::uint64_t> expired;    // échéance dépassée
  std::vector<std::string> constraint_ids;  // contraintes qui ont exclu au moins un but
};

inline bool is_terminal(idl::GoalStatus s) { return s == idl::GoalStatus::achieved || s == idl::GoalStatus::abandoned; }

struct ArbiterParams {
  std::int64_t min_commit_ms = 3000;
  std::int32_t switch_margin = 150;
  std::size_t max_goals = 64;
};

class GoalArbiter {
 public:
  using Params = ArbiterParams;
  explicit GoalArbiter(Params p = Params{}) : p_(p) {}

  // Valide et enregistre (ou met à jour) un but. Retourne "" si accepté, sinon le motif du refus.
  std::string submit(const idl::GoalProposal& pr, TimeNs now) {
    if (pr.goal_id == 0) return "goal_id_zero";
    if (pr.goal_class == idl::GoalClass::none || static_cast<std::uint8_t>(pr.goal_class) > 6) return "invalid_class";
    if (pr.utility_permille < 0 || pr.utility_permille > 1000) return "utility_out_of_range";
    if (pr.kind.empty() || pr.kind.size() > 32) return "invalid_kind";
    if (pr.proposer.empty() || pr.proposer.size() > 64) return "invalid_proposer";
    // Un module interne ne peut pas se faire passer pour un humain en choisissant la classe (et inversement).
    if ((pr.origin == idl::GoalOrigin::human) != (pr.goal_class == idl::GoalClass::human_request)) return "origin_class_mismatch";
    if (pr.deadline_ns && *pr.deadline_ns <= now) return "deadline_passed";
    const auto it = goals_.find(pr.goal_id);
    if (it != goals_.end()) {
      idl::GoalState& g = it->second;
      if (g.proposer != pr.proposer) return "id_conflict";
      if (is_terminal(g.status)) return "goal_closed";
      g.goal_class = pr.goal_class;
      g.kind = pr.kind;
      g.utility_permille = pr.utility_permille;
      g.target = pr.target;
      g.deadline_ns = pr.deadline_ns;
      g.reason = pr.reason;
      dirty_.insert(g.goal_id);
      return {};
    }
    if (live_count() >= p_.max_goals) return "too_many_goals";
    idl::GoalState g;
    g.goal_id = pr.goal_id;
    g.goal_class = pr.goal_class;
    g.kind = pr.kind;
    g.status = idl::GoalStatus::proposed;
    g.utility_permille = pr.utility_permille;
    g.target = pr.target;
    g.origin = pr.origin;
    g.proposer = pr.proposer;
    g.created_ns = now;
    g.deadline_ns = pr.deadline_ns;
    g.reason = pr.reason;
    goals_.emplace(g.goal_id, g);
    dirty_.insert(g.goal_id);
    return {};
  }

  bool withdraw(std::uint64_t id, const std::string& reason) {
    const auto it = goals_.find(id);
    if (it == goals_.end() || is_terminal(it->second.status)) return false;
    close(it->second, idl::GoalStatus::abandoned, reason);
    return true;
  }
  bool set_status(std::uint64_t id, idl::GoalStatus st, const std::string& reason) {
    const auto it = goals_.find(id);
    if (it == goals_.end()) return false;
    set(it->second, st, reason);
    if (is_terminal(st)) it->second.committed_since_ns.reset();
    return true;
  }
  void stamp_decision(std::uint64_t goal_id, std::uint64_t decision_id) {
    const auto it = goals_.find(goal_id);
    if (it == goals_.end()) return;
    it->second.decision_id = decision_id;
    dirty_.insert(goal_id);
  }

  Evaluation evaluate(const std::vector<Constraint>& constraints, TimeNs now) {
    Evaluation ev;
    idl::GoalState* incumbent = active_mut();
    ev.previous_id = incumbent != nullptr ? incumbent->goal_id : 0;

    for (auto& [id, g] : goals_) {  // 1. échéances
      if (!is_terminal(g.status) && g.deadline_ns && *g.deadline_ns <= now) {
        if (&g == incumbent) incumbent = nullptr;
        close(g, idl::GoalStatus::abandoned, "deadline");
        ev.expired.push_back(id);
      }
    }

    struct Cand {
      idl::GoalState* g;
      const Constraint* by;
      std::int64_t score;
    };
    std::vector<Cand> cands;
    for (auto& [id, g] : goals_) {  // 2. candidats et exclusions
      if (g.status != idl::GoalStatus::proposed && g.status != idl::GoalStatus::active && g.status != idl::GoalStatus::suspended) continue;
      const Constraint* by = nullptr;
      for (const Constraint& c : constraints) {
        if (forbids(c, g)) {
          by = &c;
          break;
        }
      }
      if (by != nullptr) {
        if (std::find(ev.constraint_ids.begin(), ev.constraint_ids.end(), by->id) == ev.constraint_ids.end()) ev.constraint_ids.push_back(by->id);
        if (by->abandons) {
          if (&g == incumbent) incumbent = nullptr;
          close(g, idl::GoalStatus::abandoned, "constraint:" + by->id);
          ev.abandoned.push_back(id);
        } else if (g.status == idl::GoalStatus::active) {
          if (&g == incumbent) incumbent = nullptr;
          set(g, idl::GoalStatus::suspended, "constraint:" + by->id);
          g.committed_since_ns.reset();
          ev.suspended.push_back(id);
        }
      }
      cands.push_back({&g, by, score_of(g)});
    }
    std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) {
      return a.score != b.score ? a.score > b.score : a.g->goal_id < b.g->goal_id;
    });

    const Cand* best = nullptr;  // 3. meilleur but autorisé, puis hystérésis
    for (const Cand& c : cands) {
      if (c.by == nullptr && !is_terminal(c.g->status)) {
        best = &c;
        break;
      }
    }
    idl::GoalState* chosen = best != nullptr ? best->g : nullptr;
    const idl::GoalState* blocked = nullptr;
    if (incumbent != nullptr && best != nullptr && best->g != incumbent) {
      const auto cb = static_cast<std::uint8_t>(best->g->goal_class);
      const auto ci = static_cast<std::uint8_t>(incumbent->goal_class);
      bool take = cb < ci;  // classe plus prioritaire : tout de suite
      if (!take && cb == ci) {
        const bool committed = incumbent->committed_since_ns && (now - *incumbent->committed_since_ns) >= p_.min_commit_ms * kMs;
        const bool margin = best->g->utility_permille >= incumbent->utility_permille + p_.switch_margin;
        take = committed && margin;
      }
      if (!take) {
        chosen = incumbent;
        blocked = best->g;
      }
    }

    if (chosen != incumbent) {  // 4. application
      if (incumbent != nullptr) {
        set(*incumbent, idl::GoalStatus::suspended, "preempted_by:" + std::to_string(chosen != nullptr ? chosen->goal_id : 0));
        incumbent->committed_since_ns.reset();
        ev.suspended.push_back(incumbent->goal_id);
      }
      if (chosen != nullptr) {
        set(*chosen, idl::GoalStatus::active, "chosen");
        chosen->committed_since_ns = now;
      }
    }
    ev.chosen_id = chosen != nullptr ? chosen->goal_id : 0;
    ev.changed = ev.chosen_id != ev.previous_id;

    for (const Cand& c : cands) {  // 5. options et verdicts
      idl::ScoredOption o;
      o.option = c.g->kind;
      o.goal_id = c.g->goal_id;
      o.goal_class = c.g->goal_class;
      o.score = c.score;
      o.chosen = c.g == chosen;
      if (o.chosen) {
        o.verdict = "chosen";
      } else if (c.by != nullptr) {
        o.verdict = "forbidden:" + c.by->id;
      } else if (c.g == blocked) {
        o.verdict = "hysteresis";
      } else if (chosen != nullptr && static_cast<std::uint8_t>(c.g->goal_class) > static_cast<std::uint8_t>(chosen->goal_class)) {
        o.verdict = "lower_class";
      } else {
        o.verdict = "lower_score";
      }
      ev.options.push_back(std::move(o));
    }
    return ev;
  }

  // --- persistance (EXE-07) : les buts non terminés repartent « à revalider » et ne sont plus candidats tant qu'ils ne le sont pas.
  std::vector<idl::GoalState> snapshot() const {
    std::vector<idl::GoalState> out;
    for (const auto& [id, g] : goals_) {
      if (!is_terminal(g.status)) out.push_back(g);
    }
    return out;
  }
  // `saved_at` : instant d'enregistrement sur l'horloge de l'exécution précédente ; `offline_ns` : temps écoulé depuis (fourni par
  // la plateforme, d'après une horloge murale). Âges et échéances sont recalés sur l'horloge courante.
  std::size_t restore(const std::vector<idl::GoalState>& saved, TimeNs saved_at, TimeNs now, TimeNs offline_ns) {
    constexpr TimeNs kMaxOffline = 3'000'000'000'000'000'000;  // ~95 ans : au-delà, la valeur est absurde
    offline_ns = std::clamp<TimeNs>(offline_ns, 0, kMaxOffline);
    std::size_t n = 0;
    for (idl::GoalState g : saved) {
      if (g.goal_id == 0 || is_terminal(g.status) || goals_.count(g.goal_id) != 0 || live_count() >= p_.max_goals) continue;
      g.status = idl::GoalStatus::pending_revalidation;
      g.committed_since_ns.reset();
      g.reason = "restored";
      const TimeNs age = std::clamp<TimeNs>(sat_sub(saved_at, g.created_ns), 0, kMaxOffline) + offline_ns;
      g.created_ns = now - age;
      if (g.deadline_ns) g.deadline_ns = sat_sub(now, sat_sub(offline_ns, sat_sub(*g.deadline_ns, saved_at)));  // now + restant - hors-ligne
      dirty_.insert(g.goal_id);
      goals_.emplace(g.goal_id, std::move(g));
      ++n;
    }
    return n;
  }
  std::vector<std::uint64_t> pending_ids() const {
    std::vector<std::uint64_t> out;
    for (const auto& [id, g] : goals_) {
      if (g.status == idl::GoalStatus::pending_revalidation) out.push_back(id);
    }
    return out;
  }
  bool resolve_pending(std::uint64_t id, bool resume, const std::string& reason) {
    const auto it = goals_.find(id);
    if (it == goals_.end() || it->second.status != idl::GoalStatus::pending_revalidation) return false;
    if (resume) {
      set(it->second, idl::GoalStatus::proposed, reason);
    } else {
      close(it->second, idl::GoalStatus::abandoned, reason);
    }
    return true;
  }

  // --- consultation
  const idl::GoalState* get(std::uint64_t id) const {
    const auto it = goals_.find(id);
    return it == goals_.end() ? nullptr : &it->second;
  }
  const idl::GoalState* active() const {
    for (const auto& [id, g] : goals_) {
      if (g.status == idl::GoalStatus::active) return &g;
    }
    return nullptr;
  }
  const std::map<std::uint64_t, idl::GoalState>& all() const { return goals_; }
  std::size_t live_count() const {
    std::size_t n = 0;
    for (const auto& [id, g] : goals_) n += is_terminal(g.status) ? std::size_t{0} : std::size_t{1};
    return n;
  }
  std::vector<idl::GoalState> take_dirty() {
    std::vector<idl::GoalState> out;
    for (const std::uint64_t id : dirty_) {
      const auto it = goals_.find(id);
      if (it != goals_.end()) out.push_back(it->second);
    }
    dirty_.clear();
    return out;
  }
  // Garde au plus `keep` buts terminés (les plus récents) pour borner la mémoire.
  void prune_terminal(std::size_t keep = 32) {
    std::vector<std::pair<TimeNs, std::uint64_t>> done;
    for (const auto& [id, g] : goals_) {
      if (is_terminal(g.status) && dirty_.count(id) == 0) done.emplace_back(g.created_ns, id);
    }
    if (done.size() <= keep) return;
    std::sort(done.begin(), done.end());
    for (std::size_t i = 0; i + keep < done.size(); ++i) goals_.erase(done[i].second);
  }

 private:
  static TimeNs sat_sub(TimeNs a, TimeNs b) {
    constexpr TimeNs kMin = std::numeric_limits<TimeNs>::min();
    constexpr TimeNs kMax = std::numeric_limits<TimeNs>::max();
    if (b > 0 && a < kMin + b) return kMin;
    if (b < 0 && a > kMax + b) return kMax;
    return a - b;
  }
  static std::int64_t score_of(const idl::GoalState& g) {
    return static_cast<std::int64_t>(7 - static_cast<int>(g.goal_class)) * 1'000'000 + g.utility_permille;
  }
  idl::GoalState* active_mut() {
    for (auto& [id, g] : goals_) {
      if (g.status == idl::GoalStatus::active) return &g;
    }
    return nullptr;
  }
  void set(idl::GoalState& g, idl::GoalStatus st, const std::string& reason) {
    g.status = st;
    g.reason = reason;
    dirty_.insert(g.goal_id);
  }
  void close(idl::GoalState& g, idl::GoalStatus st, const std::string& reason) {
    set(g, st, reason);
    g.committed_since_ns.reset();
  }

  Params p_;
  std::map<std::uint64_t, idl::GoalState> goals_;
  std::set<std::uint64_t> dirty_;
};

}  // namespace acai::executive
