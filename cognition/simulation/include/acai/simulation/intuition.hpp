// Intuition (SIM-06) : un proposeur RAPIDE (motifs appris, prédictions à court terme) dont les sorties sont des HYPOTHÈSES AVEC CONFIANCE,
// soumises à l'arbitre, JAMAIS des commandes.
//
// Deux sources d'hypothèses, toutes deux bon marché (quelques microsecondes par observation) :
//   - motifs      : transitions de cellule observées (« une personne en (3,2) passe ensuite en (4,2) ») ; on propose le motif le plus fréquent
//                   quand il est assez étayé. Confiance = borne basse de Wilson (95 % unilatéral) de sa fréquence, plafonnée à 900 ‰ : une
//                   intuition n'est jamais « certaine » ;
//   - prédictions : le dernier point d'une PredictionSet du modèle temporel ; confiance décroissante avec l'incertitude de position
//                   (heuristique documentée : 1000 / (1 + (sigma / 1 m)^2), plafonnée de même).
//
// Garde-fous (testés) :
//   * sorties = IntuitionHypothesis (topic /intuition/hypotheses, source « intuition/hypotheses », provenance IMAGINÉE : la barrière de
//     provenance les refuse à l'état observé et à la mémoire épisodique) et GoalProposal (topic des propositions : le seul canal vers l'arbitre) ;
//   * aucune autre sortie : pas de commande, pas de demande de sécurité, pas de requête de simulation ;
//   * propositions de buts : classes 4 à 6 seulement (social, exploration, maintenance) ; jamais sécurité, contrainte critique ou demande humaine ;
//     utilité plafonnée à 800 ; origine toujours interne ; échéance courte ;
//   * débit borné : délai de repos par piste, au plus `max_hyps_per_tick` hypothèses et une proposition par tick.
// Les entrées passent la barrière de provenance : seules les observations réelles nourrissent les motifs.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/p3/load_governor.hpp"
#include "acai/p3/topics.hpp"
#include "acai/platform/provenance.hpp"

namespace acai::simulation {

using platform::TimeNs;

struct IntuitionConfig {
  double cell_m = 2.0;
  std::uint32_t min_support = 6;                 // transitions observées avant de proposer un motif
  std::int32_t min_confidence_permille = 600;    // en dessous : rien n'est publié
  std::int32_t max_confidence_permille = 900;    // plafond : jamais « certain »
  std::int32_t goal_min_confidence_permille = 700;
  std::int32_t goal_utility_cap = 800;
  std::int64_t cooldown_ms = 5000;               // par piste
  std::int32_t horizon_ms = 3000;
  std::size_t max_patterns = 4096;
  std::size_t max_tracks = 512;
  std::size_t max_hyps_per_tick = 2;
  bool propose_goals = true;
  std::int32_t budget_millicores = 20;
};

inline std::string validate(const IntuitionConfig& c) {
  if (!(c.cell_m >= 0.25 && c.cell_m <= 20.0)) return "cellule hors [0,25 ; 20] m";
  if (c.min_support < 2) return "support minimal < 2";
  if (c.min_confidence_permille < 0 || c.max_confidence_permille > 1000 || c.min_confidence_permille > c.max_confidence_permille) return "confiances incohérentes";
  if (c.goal_min_confidence_permille < c.min_confidence_permille) return "seuil de but sous le seuil d'hypothèse";
  if (c.goal_utility_cap < 0 || c.goal_utility_cap > 800) return "plafond d'utilité : 0 à 800 (une intuition ne prime jamais)";
  if (c.cooldown_ms < 0 || c.horizon_ms <= 0 || c.max_patterns == 0 || c.max_tracks == 0 || c.max_hyps_per_tick == 0) return "bornes nulles";
  return {};
}

// Borne basse de Wilson (z = 1,645) de k succès sur n essais, en millièmes.
inline std::int32_t wilson_lower_permille(std::uint32_t k, std::uint32_t n) {
  if (n == 0 || k > n) return 0;
  const double z = 1.645, nn = static_cast<double>(n), p = static_cast<double>(k) / nn;
  const double z2 = z * z;
  const double centre = p + z2 / (2.0 * nn);
  const double spread = z * std::sqrt(p * (1.0 - p) / nn + z2 / (4.0 * nn * nn));
  const double lb = (centre - spread) / (1.0 + z2 / nn);
  return static_cast<std::int32_t>(std::clamp(lb * 1000.0, 0.0, 1000.0));
}

class IntuitionEngine {
 public:
  explicit IntuitionEngine(IntuitionConfig cfg = IntuitionConfig{}) : cfg_(std::move(cfg)) {
    const std::string e = validate(cfg_);
    if (!e.empty()) throw std::invalid_argument("IntuitionConfig : " + e);
  }
  const IntuitionConfig& config() const { return cfg_; }
  std::size_t patterns() const { return patterns_.size(); }
  std::size_t tracks() const { return tracks_.size(); }

  // Une observation RÉELLE (le filtre de provenance est en amont) : met à jour la cellule de la piste et, si elle a changé, le motif.
  void observe(std::uint64_t track, const std::string& label, double x, double y, std::uint64_t msg_id, TimeNs t) {
    if (!std::isfinite(x) || !std::isfinite(y)) return;
    const Cell c = cell_of(x, y);
    auto it = tracks_.find(track);
    if (it == tracks_.end()) {
      if (tracks_.size() >= cfg_.max_tracks) evict_track();
      it = tracks_.emplace(track, Track{}).first;
    }
    Track& tr = it->second;
    tr.label = label;
    tr.last_t = t;
    if (tr.has_cell && tr.cell != c) {
      const Key k{label, tr.cell};
      auto pit = patterns_.find(k);
      if (pit == patterns_.end() && patterns_.size() < cfg_.max_patterns) pit = patterns_.emplace(k, Pattern{}).first;
      if (pit != patterns_.end()) {
        Pattern& p = pit->second;
        ++p.total;
        ++p.next[c];
        p.evidence.push_back(msg_id);
        if (p.evidence.size() > 4) p.evidence.erase(p.evidence.begin());
      }
    }
    tr.cell = c;
    tr.has_cell = true;
    tr.last_msg = msg_id;
  }

  // Hypothèse de motif pour la piste, si l'une est assez étayée ET que le délai de repos est passé.
  std::optional<idl::IntuitionHypothesis> motif(std::uint64_t track, TimeNs now, std::uint64_t id) {
    const auto tit = tracks_.find(track);
    if (tit == tracks_.end() || !tit->second.has_cell || cooling(tit->second, now)) return std::nullopt;
    const Track& tr = tit->second;
    const auto pit = patterns_.find(Key{tr.label, tr.cell});
    if (pit == patterns_.end() || pit->second.total < cfg_.min_support) return std::nullopt;
    const Pattern& p = pit->second;
    Cell best{};
    std::uint32_t bc = 0;
    for (const auto& [c, n] : p.next) {
      if (n > bc) {
        bc = n;
        best = c;
      }
    }
    const std::int32_t conf = std::min(wilson_lower_permille(bc, p.total), cfg_.max_confidence_permille);
    if (conf < cfg_.min_confidence_permille) return std::nullopt;
    idl::IntuitionHypothesis h;
    h.hypothesis_id = id;
    h.pattern = tr.label + "@" + cell_name(tr.cell) + " : " + std::to_string(bc) + "/" + std::to_string(p.total) + " transitions identiques";
    h.predicted = tr.label + "@" + cell_name(best);
    h.confidence_permille = conf;
    h.support = p.total;
    h.track_id = track;
    h.horizon_ms = cfg_.horizon_ms;
    h.evidence_ids = p.evidence;
    tracks_.at(track).last_hyp = now;
    tracks_.at(track).has_hyp = true;
    last_target_ = {(static_cast<double>(best.first) + 0.5) * cfg_.cell_m, (static_cast<double>(best.second) + 0.5) * cfg_.cell_m};
    return h;
  }

  // Hypothèse issue d'une prédiction du modèle temporel (le point d'horizon le plus proche de celui de l'intuition).
  std::optional<idl::IntuitionHypothesis> from_prediction(const idl::PredictionSet& ps, TimeNs now, std::uint64_t id, std::uint64_t cause_msg) {
    if (ps.points.empty()) return std::nullopt;
    const idl::PredictionPoint* best = &ps.points.front();
    for (const idl::PredictionPoint& pt : ps.points) {
      if (std::abs(pt.horizon_ms - cfg_.horizon_ms) < std::abs(best->horizon_ms - cfg_.horizon_ms)) best = &pt;
    }
    const double s2 = std::max(best->cov_xx, best->cov_yy);
    if (!std::isfinite(s2) || !std::isfinite(best->position_m[0]) || !std::isfinite(best->position_m[1]) || s2 < 0.0) return std::nullopt;
    auto tit = tracks_.find(ps.track_id);
    if (tit == tracks_.end() || !tit->second.has_cell) return std::nullopt;  // piste jamais observée par l'intuition : on ignore d'où elle part, on se tait
    if (cooling(tit->second, now)) return std::nullopt;
    const std::int32_t conf = std::min(static_cast<std::int32_t>(1000.0 / (1.0 + s2)), cfg_.max_confidence_permille);  // (sigma / 1 m)^2 = variance
    if (conf < cfg_.min_confidence_permille) return std::nullopt;
    const std::string& label = tit->second.label;
    const Cell from = tit->second.cell;
    const Cell to = cell_of(best->position_m[0], best->position_m[1]);
    if (from == to) return std::nullopt;  // l'entité reste dans sa cellule : rien d'informatif à annoncer
    idl::IntuitionHypothesis h;
    h.hypothesis_id = id;
    h.pattern = "prédiction " + ps.model + " de la piste " + std::to_string(ps.track_id);
    h.predicted = label + "@" + cell_name(to);
    h.confidence_permille = conf;
    h.support = 0;
    h.track_id = ps.track_id;
    h.horizon_ms = best->horizon_ms;
    h.evidence_ids = {cause_msg};
    tit->second.last_hyp = now;
    tit->second.has_hyp = true;
    last_target_ = {best->position_m[0], best->position_m[1]};
    return h;
  }
  // Point visé par la dernière hypothèse produite (centre de la cellule prédite) : sert à la proposition de but.
  const std::array<double, 2>& last_target() const { return last_target_; }
  std::string label_of(std::uint64_t track) const {
    const auto it = tracks_.find(track);
    return it == tracks_.end() ? std::string("entity") : it->second.label;
  }

 private:
  using Cell = std::pair<std::int64_t, std::int64_t>;
  using Key = std::pair<std::string, Cell>;
  struct Pattern {
    std::uint32_t total = 0;
    std::map<Cell, std::uint32_t> next;
    std::vector<std::uint64_t> evidence;
  };
  struct Track {
    std::string label;
    Cell cell{};
    bool has_cell = false, has_hyp = false;
    TimeNs last_t = 0, last_hyp = 0;
    std::uint64_t last_msg = 0;
  };
  Cell cell_of(double x, double y) const {
    return {static_cast<std::int64_t>(std::floor(x / cfg_.cell_m)), static_cast<std::int64_t>(std::floor(y / cfg_.cell_m))};
  }
  static std::string cell_name(const Cell& c) { return "(" + std::to_string(c.first) + "," + std::to_string(c.second) + ")"; }
  bool cooling(const Track& t, TimeNs now) const { return t.has_hyp && now - t.last_hyp < cfg_.cooldown_ms * 1'000'000; }
  void evict_track() {
    auto oldest = tracks_.begin();
    for (auto it = tracks_.begin(); it != tracks_.end(); ++it) {
      if (it->second.last_t < oldest->second.last_t) oldest = it;
    }
    if (oldest != tracks_.end()) tracks_.erase(oldest);
  }
  IntuitionConfig cfg_;
  std::map<Key, Pattern> patterns_;
  std::map<std::uint64_t, Track> tracks_;
  std::array<double, 2> last_target_{};
};

// Composant de bus : l'intuition « sur le fil ». Ses SEULES sorties : IntuitionHypothesis, GoalProposal, ResourceReport.
class IntuitionNode {
 public:
  IntuitionNode(platform::Bus& bus, const platform::Clock& clock, IntuitionConfig cfg = IntuitionConfig{})
      : clock_(clock),
        engine_(std::move(cfg)),
        gate_(platform::AdmitTarget::observed_state),
        hyp_out_(bus, clock, p3::topics::kSrcIntuition, p3::topics::kIntuition),
        goal_out_(bus, clock, p3::topics::kSrcIntuitionGoals, executive::topics::kGoalProposals),
        res_out_(bus, clock, "intuition/resources", p3::topics::kResourceReports),
        inbox_([this](executive::Inbound& m) { handle(m); }) {
    const auto post = [this](std::string_view t, const platform::MessagePtr& m) { inbox_.post(executive::Inbound{std::string(t), m}); };
    for (const char* t : {executive::topics::kTick, executive::topics::kObservations, p3::topics::kPredictions, p3::topics::kShedDirective}) {
      subs_.push_back(bus.subscribe(t, post));
    }
  }
  IntuitionNode(const IntuitionNode&) = delete;
  IntuitionNode& operator=(const IntuitionNode&) = delete;

  const IntuitionEngine& engine() const { return engine_; }
  std::uint64_t hypotheses() const { return hyps_; }
  std::uint64_t proposals() const { return props_; }
  std::uint64_t rejected_inputs() const { return gate_.stats().rejected(); }
  std::uint64_t decode_errors() const { return decode_errors_; }
  bool suspended() const { return suspended_; }

 private:
  void handle(executive::Inbound& in) {
    const platform::Message& m = *in.msg;
    if (in.topic == p3::topics::kShedDirective) {  // l'intuition est de la cognition « de confort » : suspendue dès que la fréquence cognitive est réduite
      const auto d = executive::decode<idl::ShedDirective>(m);
      if (d) suspended_ = p3::allowed_of(*d, idl::LoadClass::cognition_core) < 1000;
      return;
    }
    if (in.topic == executive::topics::kTick) {
      on_tick(m);
      return;
    }
    if (gate_.admit(m, in.topic) != platform::AdmitVerdict::admitted) return;  // seules les entrées réelles nourrissent l'intuition
    if (in.topic == executive::topics::kObservations) {
      const auto o = executive::decode<idl::Observation>(m);
      if (!o) {
        ++decode_errors_;
        return;
      }
      std::string label = "unknown";
      float p = -1.0F;
      for (const idl::ClassProb& c : o->class_probs) {
        if (c.probability > p) {
          p = c.probability;
          label = c.label;
        }
      }
      engine_.observe(o->track_id, label, o->pose.position_m[0], o->pose.position_m[1], m.env.msg_id, m.env.capture_time_ns);
      touched_.push_back(o->track_id);
    } else if (in.topic == p3::topics::kPredictions) {
      const auto ps = executive::decode<idl::PredictionSet>(m);
      if (!ps) {
        ++decode_errors_;
        return;
      }
      preds_.push_back({*ps, m.env.msg_id});
      if (preds_.size() > 64) preds_.erase(preds_.begin());
    }
  }

  void on_tick(const platform::Message& m) {
    const TimeNs now = clock_.now_ns();
    std::int64_t units = 0;
    std::size_t emitted = 0;
    bool proposed = false;
    if (!suspended_) {
      std::sort(touched_.begin(), touched_.end());
      touched_.erase(std::unique(touched_.begin(), touched_.end()), touched_.end());
      for (const std::uint64_t tr : touched_) {
        if (emitted >= engine_.config().max_hyps_per_tick) break;
        units += 3;
        if (auto h = engine_.motif(tr, now, ++next_id_)) emitted += publish(*h, now, m.env.msg_id, proposed, tr);
        else --next_id_;
      }
      for (const auto& [ps, mid] : preds_) {
        if (emitted >= engine_.config().max_hyps_per_tick) break;
        units += 4;
        if (auto h = engine_.from_prediction(ps, now, ++next_id_, mid)) emitted += publish(*h, now, mid, proposed, ps.track_id);
        else --next_id_;
      }
    }
    touched_.clear();
    preds_.clear();
    const auto tk = executive::decode<idl::Tick>(m);
    idl::ResourceReport r;
    r.component = "intuition";
    r.cls = idl::LoadClass::cognition_core;
    r.used_millicores = static_cast<std::int32_t>((units + 99) / 100);
    r.budget_millicores = engine_.config().budget_millicores;
    r.backlog_ms = 0;
    r.tick_seq = tk ? tk->sequence : ++seq_;
    res_out_.send(r, now, {m.env.msg_id});
  }

  std::size_t publish(const idl::IntuitionHypothesis& h, TimeNs now, std::uint64_t cause, bool& proposed, std::uint64_t track) {
    hyp_out_.send(h, now, {cause}, 0, idl::Provenance::imagined);  // une hypothèse n'est pas une observation : étiquette « imaginée »
    ++hyps_;
    const IntuitionConfig& c = engine_.config();
    if (c.propose_goals && !proposed && h.confidence_permille >= c.goal_min_confidence_permille) {
      const std::string label = engine_.label_of(track);
      const bool person = label.find("person") != std::string::npos;
      idl::GoalProposal g;
      g.goal_id = (0x1AULL << 32) | (h.hypothesis_id & 0xFFFFFFFFULL);
      g.goal_class = person ? idl::GoalClass::social : idl::GoalClass::exploration;  // 4 ou 5 : jamais sécurité, contrainte critique, demande humaine
      g.kind = "explore";
      g.utility_permille = std::min<std::int32_t>(c.goal_utility_cap, h.confidence_permille * 4 / 5);
      g.origin = idl::GoalOrigin::internal;
      g.proposer = p3::topics::kSrcIntuitionGoals;
      g.target = idl::PlanarPose{engine_.last_target()[0], engine_.last_target()[1], 0.0};
      g.deadline_ns = now + 5'000 * 1'000'000LL;
      g.reason = "intuition:" + h.predicted + ";conf=" + std::to_string(h.confidence_permille) + ";support=" + std::to_string(h.support);
      goal_out_.send(g, now, {cause});
      ++props_;
      proposed = true;
    }
    return 1;
  }

  const platform::Clock& clock_;
  IntuitionEngine engine_;
  platform::ProvenanceGate gate_;
  executive::Out<idl::IntuitionHypothesis> hyp_out_;
  executive::Out<idl::GoalProposal> goal_out_;
  executive::Out<idl::ResourceReport> res_out_;
  std::vector<std::uint64_t> touched_;
  std::vector<std::pair<idl::PredictionSet, std::uint64_t>> preds_;
  std::uint64_t hyps_ = 0, props_ = 0, decode_errors_ = 0, next_id_ = 0, seq_ = 0;
  bool suspended_ = false;
  executive::Mailbox<executive::Inbound> inbox_;
  std::vector<platform::Subscription> subs_;
};

}  // namespace acai::simulation
