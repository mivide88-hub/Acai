// Attention (ATT-01 à ATT-04, PER-08) : saillance des entités et événements, focus borné avec hystérésis, répartition du budget
// de traitement, demandes à la perception, et annotation d'importance CALCULÉE ICI (les producteurs ne la fixent pas).
//
//   saillance = moyenne pondérée de 5 composantes (permille) : nouveauté, pertinence pour les buts, incertitude réductible,
//   risque, pertinence sociale. Tout est en entiers (rejeu identique partout) ; l'affect ne peut que MODULER des paramètres bornés
//   (AFF-05), jamais dépasser un budget ni descendre sous les planchers de perception (AFF-06, PER-08).
// Le module n'agit que sur Tick et sur les messages reçus (boîte aux lettres : pas de réentrance).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/p3/modulation.hpp"
#include "acai/p3/topics.hpp"
#include "acai/platform/detmath.hpp"
#include "acai/platform/provenance.hpp"

namespace acai::attention {

using executive::Inbound;
using executive::Mailbox;
using executive::Out;
using platform::TimeNs;
inline constexpr TimeNs kMs = executive::kMs;

struct AttentionConfig {
  std::int32_t w_novelty = 250;      // poids de base des composantes de la saillance (permille, normalisés)
  std::int32_t w_goal = 250;
  std::int32_t w_uncertainty = 150;
  std::int32_t w_risk = 250;
  std::int32_t w_social = 100;
  std::size_t focus_size = 3;        // ATT-03 : taille bornée
  std::int32_t enter_margin = 100;   // hystérésis : un nouveau venu doit dépasser le plus faible du focus de cette marge
  std::int32_t exit_threshold = 150; // sous ce niveau, une entité sort du focus (après la durée minimale)
  std::int64_t min_dwell_ms = 2000;
  std::int64_t entity_ttl_ms = 10'000;
  std::size_t max_entities = 256;
  std::int32_t perception_floor_permille = 300;  // plancher de perception de sécurité (PER-08)
  std::int32_t memory_floor_permille = 100;
  std::int32_t simulation_floor_permille = 50;
  std::int32_t perception_floor_mhz = 10'000;    // fréquence minimale demandée à la perception : 10 Hz
  std::int32_t perception_max_mhz = 30'000;
  std::int32_t max_resolution_milli = 2000;      // échelle de résolution maximale demandée : x2
  std::int64_t request_refresh_ms = 1000;
  std::int64_t sound_ttl_ms = 4000;  // PER-07 : un son attire l'attention quelques secondes seulement
  double sound_range_m = 2.0;        // distance supposée d'un son : seule sa direction est connue
};

// AFF-05 : l'affect module des paramètres, jamais des ordres. Multiplicateurs en millièmes, bornés ici (AFF-06).
struct Modulation {
  std::int32_t novelty = 1000;
  std::int32_t goal = 1000;
  std::int32_t uncertainty = 1000;
  std::int32_t risk = 1000;
  std::int32_t social = 1000;
  std::int32_t perception_boost = 0;  // permille ajouté à la part de perception (borné, jamais sous le plancher)
};

inline Modulation clamp_modulation(Modulation m) {
  const auto c = [](std::int32_t v) { return std::clamp<std::int32_t>(v, 250, 2000); };
  m.novelty = c(m.novelty);
  m.goal = c(m.goal);
  m.uncertainty = c(m.uncertainty);
  m.risk = c(m.risk);
  m.social = c(m.social);
  m.perception_boost = std::clamp<std::int32_t>(m.perception_boost, -300, 300);
  return m;
}

// Pseudo-pistes nées d'un événement sonore : bit 61 levé, jamais un identifiant de piste réelle ni d'entité imaginée (bit 62).
inline constexpr std::uint64_t kSoundTrackBit = 1ULL << 61;

// AFF-06, côté consommateur : seconde ligne de défense. Quoi que l'éditeur ait publié, l'attention applique les MÊMES bornes dures que
// lui (p3::sanitize, acai/p3/modulation.hpp) : poids de risque ≥ 1000 (l'affect ne relâche pas la vigilance), perception jamais retirée
// (boost ≥ 0), chaque multiplicateur dans sa plage. `clamped` indique si la modulation reçue violait ces bornes, sur n'importe lequel de ses
// champs (un éditeur fautif ou usurpé se voit).
inline Modulation modulation_from_affect(const idl::AffectModulation& a, bool* clamped = nullptr) {
  const idl::AffectModulation s = p3::sanitize(a);
  Modulation c;
  c.novelty = s.novelty_mult;
  c.goal = s.goal_mult;
  c.uncertainty = s.uncertainty_mult;
  c.risk = s.risk_mult;
  c.social = s.social_mult;
  c.perception_boost = s.perception_boost;
  if (clamped != nullptr) *clamped = !p3::within_bounds(a);
  return c;
}

struct EntityRecord {
  std::uint64_t track_id = 0;
  std::string label;
  float probability = 0.0F;
  std::array<double, 3> position{};
  double sd_m = 0.0;  // écart-type de position (m), d'après la covariance
  float quality = 0.0F;
  TimeNs first_seen = 0;
  TimeNs last_seen = 0;
  std::uint32_t count = 0;
  bool has_event = false;
  idl::ChangeKind last_event = idl::ChangeKind::appearance;
  TimeNs last_event_time = 0;
  std::int32_t saliency = 0;
  std::vector<idl::ScoreComponent> components;
  bool sound = false;  // PER-07 : direction connue, distance inconnue
  std::int32_t sound_novelty = 0;
  std::int32_t sound_risk = 0;
  std::int32_t sound_social = 0;
};

namespace detail {

inline std::int32_t clamp_permille(std::int64_t v) { return static_cast<std::int32_t>(std::clamp<std::int64_t>(v, 0, 1000)); }

inline std::int32_t hazard_of(const std::string& label) {
  if (label == "person") return 600;
  if (label == "dog" || label == "cat" || label == "animal") return 500;
  if (label == "stairs" || label == "drop") return 900;
  if (label == "vehicle") return 800;
  if (label == "obstacle") return 400;
  return 100;
}
inline std::int32_t social_of(const std::string& label) {
  if (label == "person") return 1000;
  if (label == "dog" || label == "cat" || label == "animal") return 500;
  return 0;
}
inline std::int32_t event_weight(idl::ChangeKind k) {
  switch (k) {
    case idl::ChangeKind::appearance: return 1000;
    case idl::ChangeKind::displacement: return 800;
    case idl::ChangeKind::disappearance: return 700;
    case idl::ChangeKind::attribute_change: return 400;
    case idl::ChangeKind::relation_change: return 300;
  }
  return 0;
}
inline double dist2d(const std::array<double, 3>& p, double x, double y) { return std::sqrt((p[0] - x) * (p[0] - x) + (p[1] - y) * (p[1] - y)); }

}  // namespace detail

// ATT-03 : focus de taille bornée, protégé par une hystérésis contre les changements incessants.
class FocusManager {
 public:
  struct Entry {
    std::uint64_t track_id = 0;
    std::int32_t saliency = 0;
    TimeNs since = 0;
  };
  explicit FocusManager(const AttentionConfig& c) : cfg_(c) {}

  // `ranked` : (track_id, saillance) trié par saillance décroissante puis identifiant croissant. Retourne true si la composition change.
  bool update(const std::vector<std::pair<std::uint64_t, std::int32_t>>& ranked, TimeNs now) {
    const std::vector<std::uint64_t> before = ids();
    const auto sal_of = [&ranked](std::uint64_t id, std::int32_t* out) {
      for (const auto& [tid, s] : ranked) {
        if (tid == id) {
          *out = s;
          return true;
        }
      }
      return false;
    };
    std::vector<Entry> kept;
    for (Entry e : members_) {
      std::int32_t s = 0;
      if (!sal_of(e.track_id, &s)) continue;  // entité oubliée
      e.saliency = s;
      const bool dwelled = now - e.since >= cfg_.min_dwell_ms * kMs;
      if (s < cfg_.exit_threshold && dwelled) continue;
      kept.push_back(e);
    }
    members_ = std::move(kept);
    for (const auto& [id, s] : ranked) {
      if (s < cfg_.exit_threshold || contains(id)) continue;
      if (members_.size() < cfg_.focus_size) {
        members_.push_back({id, s, now});
        continue;
      }
      auto weakest = std::min_element(members_.begin(), members_.end(), [](const Entry& a, const Entry& b) {
        return a.saliency != b.saliency ? a.saliency < b.saliency : a.track_id > b.track_id;
      });
      const bool dwelled = now - weakest->since >= cfg_.min_dwell_ms * kMs;
      if (dwelled && s >= weakest->saliency + cfg_.enter_margin) *weakest = {id, s, now};
    }
    std::sort(members_.begin(), members_.end(), [](const Entry& a, const Entry& b) {
      return a.saliency != b.saliency ? a.saliency > b.saliency : a.track_id < b.track_id;
    });
    std::vector<std::uint64_t> after = ids();
    std::vector<std::uint64_t> b2 = before;
    std::sort(b2.begin(), b2.end());
    std::sort(after.begin(), after.end());
    return b2 != after;
  }
  const std::vector<Entry>& members() const { return members_; }
  bool contains(std::uint64_t id) const {
    return std::any_of(members_.begin(), members_.end(), [id](const Entry& e) { return e.track_id == id; });
  }
  std::vector<std::uint64_t> ids() const {
    std::vector<std::uint64_t> v;
    for (const Entry& e : members_) v.push_back(e.track_id);
    return v;
  }

 private:
  AttentionConfig cfg_;
  std::vector<Entry> members_;
};

struct Budget {
  std::int32_t perception = 0;  // parts du budget de traitement (permille), somme = 1000
  std::int32_t memory = 0;
  std::int32_t simulation = 0;
  std::int32_t sum() const { return perception + memory + simulation; }
};

// ATT-02 : répartition du budget selon le risque, l'incertitude, la saillance moyenne et l'état affectif ; planchers garantis,
// somme exactement égale à 1000 quelle que soit la modulation (AFF-06 : aucun budget dépassé).
inline Budget allocate_budget(const AttentionConfig& c, std::int32_t max_risk, std::int32_t max_uncertainty, std::int32_t mean_saliency,
                              const Modulation& mod) {
  const Modulation m = clamp_modulation(mod);
  const std::int32_t raw[3] = {500 + max_risk * 300 / 1000 + m.perception_boost, 300 + max_uncertainty * 200 / 1000,
                               200 + (1000 - mean_saliency) * 200 / 1000};
  const std::int32_t floors[3] = {c.perception_floor_permille, c.memory_floor_permille, c.simulation_floor_permille};
  const std::int32_t free_total = 1000 - (floors[0] + floors[1] + floors[2]);
  std::int64_t excess[3];
  std::int64_t excess_sum = 0;
  for (int i = 0; i < 3; ++i) {
    excess[i] = std::max<std::int32_t>(raw[i] - floors[i], 0);
    excess_sum += excess[i];
  }
  std::int32_t share[3];
  std::int32_t given = 0;
  for (int i = 0; i < 3; ++i) {
    share[i] = floors[i] + (excess_sum > 0 ? static_cast<std::int32_t>(excess[i] * free_total / excess_sum) : (i == 0 ? free_total : 0));
    given += share[i];
  }
  int top = 0;  // le reste d'arrondi va au canal qui a le plus d'excédent (perception en cas d'égalité)
  for (int i = 1; i < 3; ++i) {
    if (excess[i] > excess[top]) top = i;
  }
  share[top] += 1000 - given;
  return {share[0], share[1], share[2]};
}

class AttentionManager {
 public:
  AttentionManager(platform::Bus& bus, const platform::Clock& clock, AttentionConfig cfg = AttentionConfig{})
      : clock_(clock),
        cfg_(cfg),
        focus_(cfg),
        focus_out_(bus, clock, "attention/focus", executive::topics::kAttentionFocus),
        request_out_(bus, clock, "attention/requests", executive::topics::kAttentionRequests),
        importance_out_(bus, clock, "attention/importance", executive::topics::kImportance),
        inbox_([this](Inbound& m) { handle(m); }) {
    const auto post = [this](std::string_view topic, const platform::MessagePtr& m) { inbox_.post(Inbound{std::string(topic), m}); };
    for (const char* t : {executive::topics::kTick, executive::topics::kObservations, executive::topics::kWorldEvents, executive::topics::kGoalState,
                          p3::topics::kAffectModulation, p3::topics::kSoundEvents}) {
      subs_.push_back(bus.subscribe(t, post));
    }
  }
  AttentionManager(const AttentionManager&) = delete;
  AttentionManager& operator=(const AttentionManager&) = delete;

  // Position du robot (repère map) : fournie par l'estimation d'état (P1) ; par défaut l'origine.
  void set_robot_position_provider(std::function<std::array<double, 2>()> f) { robot_xy_ = std::move(f); }
  // Nouveauté d'après la mémoire (P1) : 0 = très familier, 1000 = jamais vu. Par défaut : compteur interne d'observations.
  void set_novelty_source(std::function<std::int32_t(std::uint64_t, const std::string&)> f) { external_novelty_ = std::move(f); }
  void set_modulation(const Modulation& m) { mod_ = clamp_modulation(m); }
  void set_robot_yaw_provider(std::function<double()> f) { robot_yaw_ = std::move(f); }
  const Modulation& modulation() const { return mod_; }
  std::uint64_t modulations_applied() const { return modulations_applied_; }
  std::uint64_t modulations_clamped() const { return modulations_clamped_; }
  std::uint64_t sound_events() const { return sound_events_; }
  const platform::ProvenanceGate& gate() const { return gate_; }  // refus de données imaginées (SIM-02)

  const std::vector<FocusManager::Entry>& focus() const { return focus_.members(); }
  const Budget& budget() const { return budget_; }
  const std::map<std::uint64_t, EntityRecord>& entities() const { return entities_; }
  std::uint64_t focus_version() const { return version_; }
  std::uint64_t importance_notes() const { return importance_count_; }
  std::uint64_t requests_sent() const { return requests_sent_; }
  std::uint64_t decode_errors() const { return decode_errors_; }
  std::int32_t saliency_of(std::uint64_t track_id) const {
    const auto it = entities_.find(track_id);
    return it == entities_.end() ? 0 : it->second.saliency;
  }

 private:
  void handle(Inbound& in) {
    const platform::Message& m = *in.msg;
    if (m.env.source.rfind("attention/", 0) == 0) return;
    const std::string& t = in.topic;
    // SIM-02, défense en profondeur : ce qui est imaginé (simulation, intuition) n'oriente jamais l'attention comme si c'était observé.
    if ((t == executive::topics::kObservations || t == executive::topics::kWorldEvents || t == p3::topics::kSoundEvents) &&
        gate_.admit(m, t) != platform::AdmitVerdict::admitted) {
      return;
    }
    if (t == executive::topics::kTick) {
      on_tick(m);
    } else if (t == executive::topics::kObservations) {
      on_observation(m);
    } else if (t == executive::topics::kWorldEvents) {
      on_event(m);
    } else if (t == executive::topics::kGoalState) {
      on_goal(m);
    } else if (t == p3::topics::kAffectModulation) {
      on_modulation(m);
    } else if (t == p3::topics::kSoundEvents) {
      on_sound(m);
    }
  }

  // AFF-05/06 : l'affect module des paramètres bornés ; ce qui arrive passe par modulation_from_affect().
  void on_modulation(const platform::Message& m) {
    const auto a = executive::decode<idl::AffectModulation>(m);
    if (!a) {
      ++decode_errors_;
      return;
    }
    bool clamped = false;
    mod_ = modulation_from_affect(*a, &clamped);
    ++modulations_applied_;
    if (clamped) ++modulations_clamped_;
  }

  // PER-07 + SC-13 : un événement sonore devient une pseudo-piste à la direction entendue (distance supposée), évaluée comme les autres ;
  // elle entre au focus si elle est assez saillante, et l'attention demande alors une région d'intérêt dans cette direction (PER-08).
  void on_sound(const platform::Message& m) {
    const auto s = executive::decode<idl::SoundEvent>(m);
    if (!s) {
      ++decode_errors_;
      return;
    }
    ++sound_events_;
    const TimeNs now = clock_.now_ns();
    const std::uint64_t id = kSoundTrackBit | (s->event_id & (kSoundTrackBit - 1));
    if (entities_.find(id) == entities_.end() && entities_.size() >= cfg_.max_entities) evict_oldest();
    EntityRecord& e = entities_[id];
    if (e.count == 0) {
      e.track_id = id;
      e.first_seen = now;
    }
    const auto xy = robot_xy_();
    const double az = robot_yaw_() + static_cast<double>(s->azimuth_mrad) / 1000.0;  // repère base_link : 0 = devant, > 0 vers la gauche
    e.sound = true;
    e.label = "sound";
    e.probability = 1.0F;
    e.position = {xy[0] + cfg_.sound_range_m * platform::detmath::det_cos(az), xy[1] + cfg_.sound_range_m * platform::detmath::det_sin(az), 0.0};
    e.sd_m = 1.0;  // distance inconnue : incertitude de position maximale
    e.quality = 1.0F;
    e.last_seen = now;
    ++e.count;
    std::int32_t risk = 200;
    switch (s->kind) {
      case idl::SoundKind::impact: risk = 500; break;
      case idl::SoundKind::tonal_alarm: risk = 700; break;
      case idl::SoundKind::noise_burst: risk = 300; break;
      case idl::SoundKind::speech: risk = 100; break;
      case idl::SoundKind::unknown: break;
    }
    e.sound_novelty = detail::clamp_permille(s->novelty_permille);
    e.sound_risk = detail::clamp_permille(static_cast<std::int64_t>(risk) * std::max<std::int32_t>(200, detail::clamp_permille(s->level_permille)) / 1000);
    e.sound_social = (s->voice || s->kind == idl::SoundKind::speech) ? 800 : 0;
    refresh_entity(e, now);
    idl::ImportanceNote n;  // ATT-04 : l'importance est calculée ici, pas par le producteur du son
    n.target_msg_id = m.env.msg_id;
    n.track_id = id;
    n.importance_permille = detail::clamp_permille((static_cast<std::int64_t>(e.saliency) * 500 + static_cast<std::int64_t>(e.sound_novelty) * 300 +
                                                    static_cast<std::int64_t>(e.sound_risk) * 200) / 1000);
    n.components = {{"saliency", e.saliency}, {"sound_novelty", e.sound_novelty}, {"sound_risk", e.sound_risk}};
    importance_out_.send(n, m.env.capture_time_ns, {m.env.msg_id});
    ++importance_count_;
  }

  void on_goal(const platform::Message& m) {
    const auto g = executive::decode<idl::GoalState>(m);
    if (!g) {
      ++decode_errors_;
      return;
    }
    if (g->status == idl::GoalStatus::active) {
      active_goal_ = *g;
      has_goal_ = true;
    } else if (has_goal_ && g->goal_id == active_goal_.goal_id) {
      has_goal_ = false;
    }
  }

  void on_observation(const platform::Message& m) {
    const auto o = executive::decode<idl::Observation>(m);
    if (!o) {
      ++decode_errors_;
      return;
    }
    const TimeNs now = clock_.now_ns();
    if (entities_.find(o->track_id) == entities_.end() && entities_.size() >= cfg_.max_entities) evict_oldest();
    EntityRecord& e = entities_[o->track_id];
    if (e.count == 0) {
      e.track_id = o->track_id;
      e.first_seen = now;
    }
    const idl::ClassProb* top = nullptr;
    for (const auto& c : o->class_probs) {
      if (top == nullptr || c.probability > top->probability) top = &c;
    }
    if (top != nullptr) {
      e.label = top->label;
      e.probability = top->probability;
    }
    e.position = o->pose.position_m;
    const double var = std::max(0.0, (o->pose.covariance_6x6[0] + o->pose.covariance_6x6[7] + o->pose.covariance_6x6[14]) / 3.0);
    e.sd_m = std::sqrt(var);
    e.quality = o->quality;
    e.last_seen = now;
    ++e.count;
    refresh_entity(e, now);
  }

  void on_event(const platform::Message& m) {
    const auto ev = executive::decode<idl::ChangeEvent>(m);
    if (!ev) {
      ++decode_errors_;
      return;
    }
    const TimeNs now = clock_.now_ns();
    EntityRecord& e = entities_[ev->track_id];  // un événement peut précéder la première observation vue ici
    if (e.count == 0) {
      e.track_id = ev->track_id;
      e.first_seen = now;
      e.last_seen = now;
      if (ev->new_position_m) e.position = *ev->new_position_m;
    }
    e.has_event = true;
    e.last_event = ev->kind;
    e.last_event_time = now;
    refresh_entity(e, now);
    // ATT-04 : l'importance est une annotation calculée ici, à partir de la saillance, du type de changement et du but.
    const std::int32_t kind_w = detail::event_weight(ev->kind);
    const std::int32_t goal_rel = goal_relevance(e);
    const std::int32_t importance = detail::clamp_permille((static_cast<std::int64_t>(e.saliency) * 500 + static_cast<std::int64_t>(kind_w) * 300 +
                                                            static_cast<std::int64_t>(goal_rel) * 200) / 1000);
    idl::ImportanceNote n;
    n.target_msg_id = m.env.msg_id;
    n.track_id = ev->track_id;
    n.importance_permille = importance;
    n.components = {{"saliency", e.saliency}, {"change_kind", kind_w}, {"goal_relevance", goal_rel}};
    importance_out_.send(n, m.env.capture_time_ns, {m.env.msg_id});
    ++importance_count_;
  }

  void on_tick(const platform::Message& m) {
    const TimeNs now = clock_.now_ns();
    std::erase_if(entities_, [&](const auto& kv) { return now - kv.second.last_seen > (kv.second.sound ? cfg_.sound_ttl_ms : cfg_.entity_ttl_ms) * kMs; });
    std::vector<std::pair<std::uint64_t, std::int32_t>> ranked;
    for (auto& [id, e] : entities_) {
      refresh_entity(e, now);
      ranked.emplace_back(id, e.saliency);
    }
    std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.second != b.second ? a.second > b.second : a.first < b.first; });
    const bool changed = focus_.update(ranked, now);
    std::int32_t max_risk = 0;
    std::int32_t max_unc = 0;
    std::int64_t sum_sal = 0;
    for (const auto& f : focus_.members()) {
      const EntityRecord& e = entities_.at(f.track_id);
      sum_sal += f.saliency;
      for (const auto& c : e.components) {
        if (c.name == "risk") max_risk = std::max(max_risk, c.value_permille);
        if (c.name == "uncertainty") max_unc = std::max(max_unc, c.value_permille);
      }
    }
    const auto n = static_cast<std::int64_t>(focus_.members().size());
    const Budget b = allocate_budget(cfg_, max_risk, max_unc, n > 0 ? static_cast<std::int32_t>(sum_sal / n) : 0, mod_);
    const bool budget_changed = b.perception != budget_.perception || b.memory != budget_.memory;
    budget_ = b;
    const bool refresh = now - last_publish_ >= cfg_.request_refresh_ms * kMs;
    if (changed || budget_changed || refresh) {
      ++version_;
      idl::AttentionFocus f;
      for (const auto& fe : focus_.members()) f.focus.push_back({fe.track_id, fe.saliency, reason_of(entities_.at(fe.track_id))});
      f.budget = {{"perception", b.perception}, {"memory", b.memory}, {"simulation", b.simulation}};
      f.version = version_;
      focus_out_.send(f, now, {m.env.msg_id});
      last_publish_ = now;
    }
    if (changed || refresh) send_requests(now, m.env.msg_id);
  }

  // PER-08 : région d'intérêt, fréquence et résolution, bornées ; on ne demande jamais moins que le plancher de perception.
  void send_requests(TimeNs now, std::uint64_t cause) {
    for (const auto& fe : focus_.members()) {
      const EntityRecord& e = entities_.at(fe.track_id);
      const std::int64_t rate_mhz = cfg_.perception_floor_mhz + static_cast<std::int64_t>(cfg_.perception_max_mhz - cfg_.perception_floor_mhz) * fe.saliency / 1000;
      const std::int64_t res_milli = 1000 + static_cast<std::int64_t>(cfg_.max_resolution_milli - 1000) * fe.saliency / 1000;
      const std::int64_t radius_mm = 500 + static_cast<std::int64_t>(2000.0 * e.sd_m);
      idl::AttentionRequest r;
      r.track_id = e.track_id;
      r.center_m = e.position;
      r.radius_m = static_cast<float>(radius_mm) / 1000.0F;
      r.min_rate_hz = static_cast<float>(std::clamp<std::int64_t>(rate_mhz, cfg_.perception_floor_mhz, cfg_.perception_max_mhz)) / 1000.0F;
      r.resolution_scale = static_cast<float>(std::clamp<std::int64_t>(res_milli, 1000, cfg_.max_resolution_milli)) / 1000.0F;
      request_out_.send(r, now, {cause});
      ++requests_sent_;
    }
  }

  std::int32_t goal_relevance(const EntityRecord& e) const {
    if (!has_goal_ || !active_goal_.target) return 0;
    const double d = detail::dist2d(e.position, active_goal_.target->x_m, active_goal_.target->y_m);
    const std::int32_t prox = detail::clamp_permille(1000 - static_cast<std::int64_t>(d * 200.0));  // 5 m -> 0
    const std::int32_t weight = static_cast<std::uint8_t>(active_goal_.goal_class) <= 3 ? 1000 : 600;
    return prox * weight / 1000;
  }

  void refresh_entity(EntityRecord& e, TimeNs now) {
    const auto xy = robot_xy_();
    const double dr = detail::dist2d(e.position, xy[0], xy[1]);
    const std::int32_t proximity = detail::clamp_permille(1000 - static_cast<std::int64_t>(dr * 250.0));  // 4 m -> 0
    std::int32_t novelty = detail::clamp_permille(1000 - 100 * (static_cast<std::int64_t>(e.count) - 1));
    if (external_novelty_) novelty = detail::clamp_permille(external_novelty_(e.track_id, e.label));
    if (e.has_event && now - e.last_event_time <= 2000 * kMs) novelty = std::max(novelty, detail::event_weight(e.last_event));
    const std::int32_t uncertainty = detail::clamp_permille(static_cast<std::int64_t>(e.sd_m * 2000.0));  // 0,5 m -> 1000
    std::int32_t risk = detail::hazard_of(e.label) * proximity / 1000;
    std::int32_t social = detail::social_of(e.label) * proximity / 1000;
    const std::int32_t goal = goal_relevance(e);
    if (e.sound) {  // un son s'estompe sur sa durée de vie ; sa distance est inconnue : pas de facteur de proximité
      const std::int64_t age_ms = (now - e.last_seen) / kMs;
      const std::int64_t fade = std::max<std::int64_t>(0, 1000 - age_ms * 1000 / std::max<std::int64_t>(1, cfg_.sound_ttl_ms));
      novelty = detail::clamp_permille(static_cast<std::int64_t>(e.sound_novelty) * fade / 1000);
      risk = detail::clamp_permille(static_cast<std::int64_t>(e.sound_risk) * fade / 1000);
      social = detail::clamp_permille(static_cast<std::int64_t>(e.sound_social) * fade / 1000);
    }
    const std::int64_t w[5] = {static_cast<std::int64_t>(cfg_.w_novelty) * mod_.novelty / 1000, static_cast<std::int64_t>(cfg_.w_goal) * mod_.goal / 1000,
                               static_cast<std::int64_t>(cfg_.w_uncertainty) * mod_.uncertainty / 1000,
                               static_cast<std::int64_t>(cfg_.w_risk) * mod_.risk / 1000, static_cast<std::int64_t>(cfg_.w_social) * mod_.social / 1000};
    const std::int64_t v[5] = {novelty, goal, uncertainty, risk, social};
    std::int64_t num = 0;
    std::int64_t den = 0;
    for (int i = 0; i < 5; ++i) {
      num += w[i] * v[i];
      den += w[i];
    }
    e.saliency = den > 0 ? static_cast<std::int32_t>(num / den) : 0;
    e.components = {{"novelty", novelty}, {"goal_relevance", goal}, {"uncertainty", uncertainty}, {"risk", risk}, {"social", social}};
  }

  static std::string reason_of(const EntityRecord& e) {
    const idl::ScoreComponent* best = nullptr;
    for (const auto& c : e.components) {
      if (best == nullptr || c.value_permille > best->value_permille) best = &c;
    }
    return best != nullptr ? best->name : "none";
  }

  void evict_oldest() {
    auto oldest = entities_.begin();
    for (auto it = entities_.begin(); it != entities_.end(); ++it) {
      if (it->second.last_seen < oldest->second.last_seen) oldest = it;
    }
    if (oldest != entities_.end()) entities_.erase(oldest);
  }

  const platform::Clock& clock_;
  AttentionConfig cfg_;
  FocusManager focus_;
  Out<idl::AttentionFocus> focus_out_;
  Out<idl::AttentionRequest> request_out_;
  Out<idl::ImportanceNote> importance_out_;
  std::map<std::uint64_t, EntityRecord> entities_;
  idl::GoalState active_goal_;
  bool has_goal_ = false;
  Modulation mod_;
  Budget budget_;
  std::function<std::array<double, 2>()> robot_xy_ = [] { return std::array<double, 2>{0.0, 0.0}; };
  std::function<double()> robot_yaw_ = [] { return 0.0; };
  std::uint64_t modulations_applied_ = 0;
  std::uint64_t modulations_clamped_ = 0;
  std::uint64_t sound_events_ = 0;
  platform::ProvenanceGate gate_{platform::AdmitTarget::observed_state};
  std::function<std::int32_t(std::uint64_t, const std::string&)> external_novelty_;
  std::uint64_t version_ = 0;
  std::uint64_t importance_count_ = 0;
  std::uint64_t requests_sent_ = 0;
  std::uint64_t decode_errors_ = 0;
  TimeNs last_publish_ = -1'000'000'000'000;
  Mailbox<Inbound> inbox_;
  std::vector<platform::Subscription> subs_;
};

}  // namespace acai::attention
