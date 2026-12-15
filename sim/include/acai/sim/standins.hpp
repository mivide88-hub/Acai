// DOUBLES DE TEST de P1 : modèle du monde, mémoire épisodique, magasin de scénarios.
//
// P1 (modèle du monde et mémoire) n'est pas dans ce dépôt. Ces trois classes ne sont PAS le modèle du monde ni la mémoire de P1 : elles tiennent
// le contrat minimal dont P3 a besoin (une copie du monde, des indices et une couverture pour répondre « je sais / incertain / j'ignore », un
// magasin de scénarios étiquetés) pour que les scénarios SC-6, SC-12 et SC-13 puissent tourner en simulation. Leur intérêt pour la preuve de
// SC-12 : elles passent TOUTES leurs entrées par la barrière de provenance (platform/provenance.hpp), exactement comme un consommateur réel
// doit le faire, et elles comptent leurs refus. Quand P1 arrivera, ses consommateurs devront passer la même barrière (ADR-0012).
#pragma once

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/p3/topics.hpp"
#include "acai/platform/provenance.hpp"
#include "acai/self/knowledge.hpp"
#include "acai/simulation/world_snapshot.hpp"

namespace acai::sim {

using platform::AdmitTarget;
using platform::AdmitVerdict;
using platform::TimeNs;

namespace standin_detail {
inline std::string top_label(const idl::Observation& o) {
  std::string best;
  float p = -1.0F;
  for (const idl::ClassProb& c : o.class_probs) {
    if (c.probability > p) {
      p = c.probability;
      best = c.label;
    }
  }
  return best.empty() ? "unknown" : best;
}
}  // namespace standin_detail

// -------------------------------------------------------------------------------------------------------- modèle du monde (double)

class StandInWorldModel : public simulation::WorldSnapshotSource {
 public:
  StandInWorldModel(platform::Bus& bus, const platform::Clock&) : gate_(AdmitTarget::observed_state), inbox_([this](executive::Inbound& m) { handle(m); }) {
    listen(bus, executive::topics::kObservations);
  }
  // Mode « paranoïaque » des tests : écouter AUSSI un topic qu'on n'aurait pas dû écouter, pour prouver que la barrière tient quand même (verrou 3).
  void listen(platform::Bus& bus, const char* topic) {
    subs_.push_back(bus.subscribe(topic, [this](std::string_view t, const platform::MessagePtr& m) { inbox_.post(executive::Inbound{std::string(t), m}); }));
  }
  void set_robot_pose(double x, double y, double yaw) {
    rx_ = x;
    ry_ = y;
    ryaw_ = yaw;
  }

  simulation::WorldSnapshot snapshot() const override {
    simulation::WorldSnapshot s;
    s.version = version_;
    s.time_ns = last_ns_;
    s.robot_position = {rx_, ry_, 0.0};
    s.robot_yaw_rad = ryaw_;
    for (const auto& [id, e] : ents_) s.entities.push_back(e);  // std::map : déjà trié par track_id
    return s;
  }
  std::size_t entities() const { return ents_.size(); }
  bool has_label(const std::string& l) const {
    return std::any_of(ents_.begin(), ents_.end(), [&](const auto& kv) { return kv.second.label == l; });
  }
  bool has_virtual_id() const {
    return std::any_of(ents_.begin(), ents_.end(), [](const auto& kv) { return simulation::is_virtual_id(kv.first); });
  }
  const platform::ProvenanceGate& gate() const { return gate_; }
  std::uint64_t decode_errors() const { return decode_errors_; }
  std::uint64_t version() const { return version_; }

 private:
  void handle(executive::Inbound& in) {
    const platform::Message& m = *in.msg;
    if (gate_.admit(m, in.topic) != AdmitVerdict::admitted) return;
    const auto o = executive::decode<idl::Observation>(m);
    if (!o) {
      ++decode_errors_;
      return;
    }
    const TimeNs t = m.env.capture_time_ns;
    simulation::SnapEntity& e = ents_[o->track_id];
    const bool fresh = e.track_id == 0;
    if (!fresh && t > e.last_seen_ns) {  // vitesse par différence finie, lissée
      const double dt = static_cast<double>(t - e.last_seen_ns) * 1e-9;
      if (dt > 0.02 && dt < 2.0) {
        const double vx = (o->pose.position_m[0] - e.position[0]) / dt, vy = (o->pose.position_m[1] - e.position[1]) / dt;
        e.velocity = {e.velocity_known ? 0.5 * e.velocity[0] + 0.5 * vx : vx, e.velocity_known ? 0.5 * e.velocity[1] + 0.5 * vy : vy, 0.0};
        e.velocity_known = true;
        e.dynamic = std::sqrt(e.velocity[0] * e.velocity[0] + e.velocity[1] * e.velocity[1]) >= 0.2;
      }
    }
    e.track_id = o->track_id;
    e.label = standin_detail::top_label(*o);
    e.position = o->pose.position_m;
    e.sd_m = std::sqrt(std::max(o->pose.covariance_6x6[0], 0.0));
    e.existence_permille = static_cast<std::int32_t>(std::clamp(o->quality, 0.0F, 1.0F) * 1000.0F);
    e.radius_m = e.label == "person" ? 0.3 : 0.25;
    e.last_seen_ns = std::max(e.last_seen_ns, t);
    last_ns_ = std::max(last_ns_, t);
    ++version_;
  }
  platform::ProvenanceGate gate_;
  std::map<std::uint64_t, simulation::SnapEntity> ents_;
  double rx_ = 0.0, ry_ = 0.0, ryaw_ = 0.0;
  TimeNs last_ns_ = 0;
  std::uint64_t version_ = 0, decode_errors_ = 0;
  executive::Mailbox<executive::Inbound> inbox_;
  std::vector<platform::Subscription> subs_;
};

// -------------------------------------------------------------------------------------------------------- mémoire épisodique (double)

class StandInEpisodicMemory : public self::KnowledgeSource {
 public:
  struct Episode {
    std::uint64_t msg_id = 0, track_id = 0;
    std::string label;
    std::array<double, 3> position{};
    std::int32_t confidence_permille = 0;
    TimeNs t = 0;
  };

  StandInEpisodicMemory(platform::Bus& bus, const platform::Clock&) : gate_(AdmitTarget::episodic_memory), inbox_([this](executive::Inbound& m) { handle(m); }) {
    listen(bus, executive::topics::kObservations);
  }
  void listen(platform::Bus& bus, const char* topic) {
    subs_.push_back(bus.subscribe(topic, [this](std::string_view t, const platform::MessagePtr& m) { inbox_.post(executive::Inbound{std::string(t), m}); }));
  }
  // Le regard du robot : les cellules (1 m) à portée de vue sont « vues » à l'instant t. (P1 le déduira du champ de vision réel.)
  void mark_seen(double x, double y, double radius_m, TimeNs t) {
    for (const auto& c : cells_in(x, y, radius_m)) {
      TimeNs& v = seen_[c];
      v = std::max(v, t);
    }
  }

  std::vector<self::Evidence> evidence(const idl::KnowledgeQuery& q, TimeNs) const override {
    std::vector<self::Evidence> out;
    for (const auto& [tid, ep] : last_) {
      if (q.track_id != 0 && tid != q.track_id) continue;
      if (q.track_id == 0 && !q.label.empty() && ep.label != q.label) continue;
      if (q.track_id == 0 && q.region && q.radius_m > 0.0F) {
        const double dx = ep.position[0] - q.region->x_m, dy = ep.position[1] - q.region->y_m;
        if (std::sqrt(dx * dx + dy * dy) > static_cast<double>(q.radius_m)) continue;
      }
      self::Evidence ev;
      ev.id = ep.msg_id;
      ev.track_id = tid;
      ev.label = ep.label;
      ev.position = ep.position;
      ev.confidence_permille = ep.confidence_permille;
      ev.last_seen_ns = ep.t;
      ev.count = counts_.at(tid);
      out.push_back(std::move(ev));
    }
    return out;
  }
  self::Coverage coverage(const idl::KnowledgeQuery& q, TimeNs now) const override {
    self::Coverage c;
    const TimeNs window = static_cast<TimeNs>(q.window_ms) * 1'000'000;
    std::int64_t total = 0, seen = 0;
    if (q.region && q.radius_m > 0.0F) {
      for (const auto& cell : cells_in(q.region->x_m, q.region->y_m, static_cast<double>(q.radius_m))) {
        ++total;
        const auto it = seen_.find(cell);
        if (it != seen_.end() && now - it->second <= window) {
          ++seen;
          c.last_observed_ns = std::max(c.last_observed_ns, it->second);
        }
      }
    } else {  // tout l'espace connu : les cellules déjà vues un jour
      for (const auto& [cell, t] : seen_) {
        ++total;
        if (now - t <= window) {
          ++seen;
          c.last_observed_ns = std::max(c.last_observed_ns, t);
        }
      }
    }
    c.coverage_permille = total == 0 ? 0 : static_cast<std::int32_t>(seen * 1000 / total);
    return c;
  }

  const platform::ProvenanceGate& gate() const { return gate_; }
  std::size_t episodes() const { return log_.size(); }
  const std::vector<Episode>& log() const { return log_; }
  bool has_label(const std::string& l) const {
    return std::any_of(log_.begin(), log_.end(), [&](const Episode& e) { return e.label == l; });
  }

 private:
  using Cell = std::pair<int, int>;
  static std::vector<Cell> cells_in(double x, double y, double r) {
    std::vector<Cell> out;
    const int x0 = static_cast<int>(std::floor(x - r)), x1 = static_cast<int>(std::floor(x + r));
    const int y0 = static_cast<int>(std::floor(y - r)), y1 = static_cast<int>(std::floor(y + r));
    for (int i = x0; i <= x1; ++i) {
      for (int j = y0; j <= y1; ++j) {
        const double dx = static_cast<double>(i) + 0.5 - x, dy = static_cast<double>(j) + 0.5 - y;
        if (dx * dx + dy * dy <= r * r) out.emplace_back(i, j);
      }
    }
    return out;
  }
  void handle(executive::Inbound& in) {
    const platform::Message& m = *in.msg;
    if (gate_.admit(m, in.topic) != AdmitVerdict::admitted) return;
    const auto o = executive::decode<idl::Observation>(m);
    if (!o) return;
    Episode ep;
    ep.msg_id = m.env.msg_id;
    ep.track_id = o->track_id;
    ep.label = standin_detail::top_label(*o);
    ep.position = o->pose.position_m;
    ep.confidence_permille = static_cast<std::int32_t>(std::clamp(o->quality, 0.0F, 1.0F) * 1000.0F);
    ep.t = m.env.capture_time_ns;
    log_.push_back(ep);
    if (log_.size() > 100'000) log_.erase(log_.begin(), log_.begin() + 50'000);
    last_[ep.track_id] = ep;
    ++counts_[ep.track_id];
    mark_seen(ep.position[0], ep.position[1], 0.5, ep.t);
  }
  platform::ProvenanceGate gate_;
  std::vector<Episode> log_;
  std::map<std::uint64_t, Episode> last_;
  std::map<std::uint64_t, std::uint32_t> counts_;
  std::map<Cell, TimeNs> seen_;
  executive::Mailbox<executive::Inbound> inbox_;
  std::vector<platform::Subscription> subs_;
};

// -------------------------------------------------------------------------------------------------------- magasin de scénarios

class ScenarioStore {
 public:
  ScenarioStore(platform::Bus& bus, const platform::Clock&, std::size_t capacity = 64)
      : capacity_(capacity), gate_(AdmitTarget::scenario_store), inbox_([this](executive::Inbound& m) { handle(m); }) {
    subs_.push_back(bus.subscribe(p3::topics::kSimScenarios, [this](std::string_view t, const platform::MessagePtr& m) { inbox_.post(executive::Inbound{std::string(t), m}); }));
  }
  std::size_t size() const { return scenarios_.size(); }
  const std::vector<idl::ImaginedScenario>& scenarios() const { return scenarios_; }
  const platform::ProvenanceGate& gate() const { return gate_; }

 private:
  void handle(executive::Inbound& in) {
    if (gate_.admit(*in.msg, in.topic) != AdmitVerdict::admitted) return;
    const auto s = executive::decode<idl::ImaginedScenario>(*in.msg);
    if (!s) return;
    if (scenarios_.size() >= capacity_) scenarios_.erase(scenarios_.begin());
    scenarios_.push_back(*s);
  }
  std::size_t capacity_;
  platform::ProvenanceGate gate_;
  std::vector<idl::ImaginedScenario> scenarios_;
  executive::Mailbox<executive::Inbound> inbox_;
  std::vector<platform::Subscription> subs_;
};

}  // namespace acai::sim
