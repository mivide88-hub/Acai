// Registre de décision (EXE-04) : chaque décision de l'exécutif y est conservée avec ses entrées (identifiants de messages),
// les options évaluées et leurs scores, les contraintes actives, le choix et les modules proposants. Interrogeable (par
// identifiant, but, nature, intervalle) et reconstructible depuis le journal d'enregistrement (/executive/decisions).
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/platform/log.hpp"

namespace acai::executive {

class DecisionRegistry {
 public:
  explicit DecisionRegistry(std::size_t capacity = 4096) : capacity_(capacity == 0 ? 1 : capacity) {}

  // Attribue l'identifiant (jamais 0, jamais réutilisé), range l'entrée et évince la plus ancienne au-delà de la capacité.
  std::uint64_t record(idl::Decision d) {
    d.decision_id = next_id_++;
    const std::uint64_t id = d.decision_id;
    items_.emplace(id, std::move(d));
    while (items_.size() > capacity_) {
      items_.erase(items_.begin());
      ++evicted_;
    }
    return id;
  }

  const idl::Decision* get(std::uint64_t id) const {
    const auto it = items_.find(id);
    return it == items_.end() ? nullptr : &it->second;
  }
  const idl::Decision* latest() const { return items_.empty() ? nullptr : &items_.rbegin()->second; }

  // Dernière décision qui concerne ce but (choisi ou écarté-déplacé).
  const idl::Decision* latest_for_goal(std::uint64_t goal_id) const {
    for (auto it = items_.rbegin(); it != items_.rend(); ++it) {
      if (it->second.chosen_goal_id == goal_id || it->second.previous_goal_id == goal_id) return &it->second;
    }
    return nullptr;
  }
  std::vector<const idl::Decision*> between(TimeNs t0, TimeNs t1) const {
    std::vector<const idl::Decision*> out;
    for (const auto& [id, d] : items_) {
      if (d.time_ns >= t0 && d.time_ns <= t1) out.push_back(&d);
    }
    return out;
  }
  std::vector<const idl::Decision*> by_kind(idl::DecisionKind k) const {
    std::vector<const idl::Decision*> out;
    for (const auto& [id, d] : items_) {
      if (d.decision_kind == k) out.push_back(&d);
    }
    return out;
  }
  std::size_t size() const { return items_.size(); }
  std::uint64_t evicted() const { return evicted_; }
  std::uint64_t next_id() const { return next_id_; }

  // Après un redémarrage : relit les décisions d'un journal ACAILOG. Les identifiants d'origine sont conservés et la
  // numérotation continue après le plus grand. Retourne le nombre d'entrées rechargées ; un journal tronqué est lu jusqu'au bout.
  std::size_t load_from_log(const std::string& path) {
    platform::LogReader reader(path);
    if (!reader.ok()) return 0;
    std::size_t n = 0;
    platform::LogRecord rec;
    while (reader.next(rec) == platform::ReadStatus::Ok) {
      if (rec.topic != topics::kDecisions) continue;
      auto d = decode<idl::Decision>(rec.message);
      if (!d || d->decision_id == 0) continue;
      if (d->decision_id >= next_id_) next_id_ = d->decision_id + 1;
      if (items_.emplace(d->decision_id, std::move(*d)).second) ++n;
    }
    while (items_.size() > capacity_) {
      items_.erase(items_.begin());
      ++evicted_;
    }
    return n;
  }

 private:
  std::size_t capacity_;
  std::map<std::uint64_t, idl::Decision> items_;
  std::uint64_t next_id_ = 1;
  std::uint64_t evicted_ = 0;
};

}  // namespace acai::executive
