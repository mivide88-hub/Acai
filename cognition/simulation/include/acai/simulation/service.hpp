// Service de simulation (SIM-01..04) : reçoit des SimulationRequest, travaille sur une copie du monde, publie des ImaginedScenario.
//
// Garanties, et ce qui les porte :
//   SIM-01  copie isolée   : la copie est prise PAR VALEUR au démarrage de la tâche (WorldSnapshotSource::snapshot()) ; le service n'a aucune
//                            autre prise sur le modèle du monde ; tout identifiant imaginé (bit 62) qui s'y glisserait est écarté et compté.
//   SIM-02  jamais observé : la SEULE voie de sortie d'un scénario est ImaginedOut, qui force la provenance « imaginée » dans l'enveloppe ET dans
//                            la charge ; la source est « imagination/scenarios », préfixe que la passerelle de provenance (platform/provenance.hpp) refuse
//                            à toute mémoire d'observation. (Limite : le bus n'authentifie pas les sources, comme pour ADR-0010.)
//   SIM-03  préemption     : annulation par drapeau atomique lu entre quanta (QuantumRunner) ; ordre de l'ordonnanceur = SimulationCancel ou
//                            ShedDirective ; consommation comptabilisée par requête (SimulationStatus.units_used) et par tick (ResourceReport).
//   SIM-04  hypothèses     : la liste d'hypothèses (supposées, inventées, a priori) accompagne toujours le résultat ; un HypothesisProvider (IA
//                            générative) ne peut qu'ajouter des hypothèses « inventées », de confiance plafonnée à 200 ‰, jamais des faits.
//
// Délestage (PRF-04) : une simulation SPÉCULATIVE relève de la classe « simulation » (2e à être délestée) ; une simulation demandée pour une
// décision en cours relève de la cognition (5e, fréquence divisée par 2). Une requête spéculative reçue alors que la classe est délestée est refusée
// avec l'issue « shed ».
#pragma once

#include <algorithm>
#include <deque>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/p3/load_governor.hpp"
#include "acai/p3/topics.hpp"
#include "acai/simulation/kinds.hpp"

namespace acai::simulation {

using executive::Inbound;
using executive::Mailbox;
using executive::Out;
using platform::TimeNs;

using HypothesisProvider = std::function<std::vector<std::string>(const WorldSnapshot&, const idl::SimulationRequest&)>;

struct SimServiceConfig {
  std::int64_t units_per_tick = 20'000;   // 20 ms de calcul de référence par tick de 100 ms : 200 millicores au plus
  std::int64_t max_budget_units = 5'000'000;
  std::int32_t max_horizon_ms = 60'000;
  std::int32_t step_ms = 20;
  std::int64_t quantum_units = 500;
  std::size_t max_queue = 8;
  std::size_t max_entities = 128;
  std::int32_t status_every_ticks = 5;
  std::int32_t budget_millicores = 300;   // budget déclaré (PRF-03) : valeur initiale à calibrer
  std::size_t max_provider_hypotheses = 8;
};

inline std::string validate(const SimServiceConfig& c) {
  if (c.units_per_tick <= 0 || c.quantum_units <= 0) return "unités par tick et quantum : strictement positifs";
  if (c.max_budget_units <= 0 || c.max_horizon_ms < 20 || c.step_ms < 1 || c.step_ms > c.max_horizon_ms) return "budget, horizon ou pas hors plage";
  if (c.max_queue == 0 || c.max_entities == 0) return "file ou entités nulles";
  if (c.status_every_ticks < 1) return "période de statut invalide";
  // Le budget DÉCLARÉ (PRF-03) couvre au moins la part de tick accordée : sans cela le module dépasserait en régime nominal ce qu'il annonce, et le
  // registre de budgets de la porte G3 (« budgets tenus ») ne pourrait pas être tenu. Un pas indivisible peut dépasser la part de ~2 millicores
  // (193 unités pour 128 entités) : la valeur par défaut (300 pour 200) garde 100 millicores de marge, à reproduire quand on grossit la part.
  if (c.budget_millicores <= 0 || static_cast<std::int64_t>(c.budget_millicores) * 100 < c.units_per_tick)
    return "budget déclaré inférieur à la part de tick accordée (millicores × 100 < unités par tick)";
  return {};
}

struct SimStats {
  std::uint64_t requests = 0, accepted = 0, rejected = 0, completed = 0, preempted = 0, shed = 0, budget_exhausted = 0;
  std::uint64_t scenarios = 0, units_total = 0, queue_overflow = 0, decode_errors = 0, cancel_unknown = 0;
  std::uint64_t virtual_in_snapshot = 0, provider_hypotheses = 0, provider_rejected = 0;
};

// Seule voie de sortie d'un scénario : la provenance « imaginée » est forcée ici, quoi qu'on passe (SIM-01, SIM-02).
class ImaginedOut {
 public:
  ImaginedOut(platform::Bus& bus, const platform::Clock& clock, const char* source, const char* topic) : out_(bus, clock, source, topic) {}
  platform::MessagePtr send(idl::ImaginedScenario s, TimeNs capture_ns, std::vector<std::uint64_t> causes) {
    s.provenance = idl::Provenance::imagined;
    return out_.send(s, capture_ns, std::move(causes), 0, idl::Provenance::imagined, "map");
  }

 private:
  Out<idl::ImaginedScenario> out_;
};

class SimulationService {
 public:
  SimulationService(platform::Bus& bus, const platform::Clock& clock, const WorldSnapshotSource& world, SimServiceConfig cfg = SimServiceConfig{},
                    HypothesisProvider provider = nullptr)
      : clock_(clock),
        world_(world),
        cfg_((check(cfg), std::move(cfg))),
        provider_(std::move(provider)),
        runner_(cfg_.quantum_units),
        scenario_out_(bus, clock, p3::topics::kSrcSimScenarios, p3::topics::kSimScenarios),
        status_out_(bus, clock, p3::topics::kSrcSimStatus, p3::topics::kSimStatus),
        res_out_(bus, clock, "simsvc/resources", p3::topics::kResourceReports),  // pas « imagination/ » : un rapport de charge n'est pas de l'imaginé
        inbox_([this](Inbound& m) { handle(m); }) {
    const auto post = [this](std::string_view topic, const platform::MessagePtr& m) { inbox_.post(Inbound{std::string(topic), m}); };
    for (const char* t : {executive::topics::kTick, p3::topics::kSimRequests, p3::topics::kSimCancel, p3::topics::kShedDirective}) subs_.push_back(bus.subscribe(t, post));
  }
  SimulationService(const SimulationService&) = delete;
  SimulationService& operator=(const SimulationService&) = delete;

  const SimStats& stats() const { return stats_; }
  const SimServiceConfig& config() const { return cfg_; }
  bool running() const { return active_ != nullptr; }
  std::uint64_t active_request() const { return active_ ? active_->req.request_id : 0; }
  std::size_t queued() const { return queue_.size(); }
  const std::string& last_reject_reason() const { return last_reject_; }
  std::int64_t units_last_tick() const { return units_last_tick_; }
  std::int32_t allowed_simulation() const { return allowed_sim_; }

 private:
  struct Pending {
    idl::SimulationRequest req;
    std::vector<ParsedHyp> hyps;
    std::uint64_t msg_id = 0;
  };
  struct Active {
    idl::SimulationRequest req;
    std::uint64_t msg_id = 0;
    SimTask task;
    ResultJob* job = nullptr;  // vue sur task.job
    WorldSnapshot snap_info;   // version et date seulement (la copie de travail est dans le job)
  };

  static void check(const SimServiceConfig& c) {
    const std::string e = validate(c);
    if (!e.empty()) throw std::invalid_argument("SimServiceConfig : " + e);
  }

  void handle(Inbound& in) {
    const platform::Message& m = *in.msg;
    if (in.topic == executive::topics::kTick) {
      on_tick(m);
    } else if (in.topic == p3::topics::kSimRequests) {
      on_request(m);
    } else if (in.topic == p3::topics::kSimCancel) {
      on_cancel(m);
    } else if (in.topic == p3::topics::kShedDirective) {
      const auto d = executive::decode<idl::ShedDirective>(m);
      if (!d) {
        ++stats_.decode_errors;
        return;
      }
      allowed_sim_ = p3::allowed_of(*d, idl::LoadClass::simulation);
      allowed_core_ = p3::allowed_of(*d, idl::LoadClass::cognition_core);
      shed_speculative(m.env.msg_id);  // la préemption n'attend pas le prochain tick : dès l'ordre reçu, plus aucun calcul spéculatif
    }
  }

  // PRF-04 : quand la classe « simulation » est délestée, la tâche spéculative active cède tout de suite (issue « shed », pas de scénario) et les
  // spéculatives en attente sont refusées. Idempotent : appelé à la réception de l'ordre ET à chaque tick (une requête reçue entre-temps).
  void shed_speculative(std::uint64_t cause) {
    if (allowed_sim_ != 0) return;
    if (active_ && active_->req.speculative) finish(idl::SimOutcome::shed);
    for (auto it = queue_.begin(); it != queue_.end();) {
      if (it->req.speculative) {
        ++stats_.shed;
        publish_status(it->req, false, idl::SimOutcome::shed, 0, 0, cause);
        it = queue_.erase(it);
      } else {
        ++it;
      }
    }
  }

  std::string validate_request(const idl::SimulationRequest& r, std::vector<ParsedHyp>& hyps) const {
    if (r.request_id == 0) return "identifiant de requête nul";
    if (static_cast<unsigned>(r.kind) > static_cast<unsigned>(idl::SimKind::social)) return "type de simulation inconnu";
    if (r.horizon_ms < 20 || r.horizon_ms > cfg_.max_horizon_ms) return "horizon hors plage";
    if (r.budget_units < 1000 || r.budget_units > cfg_.max_budget_units) return "budget hors plage";
    if (r.subject_tracks.size() > 64 || r.hypotheses_wanted.size() > 16 || r.reason.size() > 120) return "requête trop volumineuse";
    if (!(r.speed_mps >= 0.0F && r.speed_mps <= 3.0F)) return "vitesse hors plage";
    if (r.target && !(std::isfinite(r.target->x_m) && std::isfinite(r.target->y_m) && std::isfinite(r.target->yaw_rad) && std::abs(r.target->x_m) < 1e4 &&
                      std::abs(r.target->y_m) < 1e4)) {
      return "cible non finie ou hors plage";
    }
    for (const std::string& s : r.hypotheses_wanted) {
      std::string err;
      auto h = parse_hypothesis(s, &err);
      if (!h) return err;
      hyps.push_back(std::move(*h));
    }
    return {};
  }

  void publish_status(const idl::SimulationRequest& r, bool running, idl::SimOutcome o, std::uint64_t steps, std::int64_t used, std::uint64_t cause) {
    idl::SimulationStatus st;
    st.request_id = r.request_id;
    st.kind = r.kind;
    st.running = running;
    st.outcome = o;
    st.steps = steps;
    st.units_used = used;
    st.units_budget = r.budget_units;
    st.speculative = r.speculative;
    st.version = ++status_version_;
    status_out_.send(st, clock_.now_ns(), {cause}, 0, idl::Provenance::imagined);
  }

  void reject(const idl::SimulationRequest& r, const std::string& why, idl::SimOutcome o, std::uint64_t cause) {
    last_reject_ = why;
    if (o == idl::SimOutcome::shed) ++stats_.shed;
    else ++stats_.rejected;
    publish_status(r, false, o, 0, 0, cause);
  }

  void on_request(const platform::Message& m) {
    const auto r = executive::decode<idl::SimulationRequest>(m);
    if (!r) {
      ++stats_.decode_errors;
      return;
    }
    ++stats_.requests;
    Pending p;
    p.req = *r;
    p.msg_id = m.env.msg_id;
    if (const std::string why = validate_request(*r, p.hyps); !why.empty()) {
      reject(*r, why, idl::SimOutcome::rejected, p.msg_id);
      return;
    }
    if ((active_ && active_->req.request_id == r->request_id) ||
        std::any_of(queue_.begin(), queue_.end(), [&](const Pending& q) { return q.req.request_id == r->request_id; })) {
      reject(*r, "identifiant de requête déjà en cours", idl::SimOutcome::rejected, p.msg_id);
      return;
    }
    if (r->speculative && allowed_sim_ == 0) {
      reject(*r, "simulation spéculative délestée (PRF-04)", idl::SimOutcome::shed, p.msg_id);
      return;
    }
    if (queue_.size() >= cfg_.max_queue) {
      ++stats_.queue_overflow;
      reject(*r, "file pleine", idl::SimOutcome::rejected, p.msg_id);
      return;
    }
    ++stats_.accepted;
    auto it = queue_.end();
    if (!r->speculative) {  // les simulations demandées pour une décision passent avant les spéculatives
      it = std::find_if(queue_.begin(), queue_.end(), [](const Pending& q) { return q.req.speculative; });
    }
    queue_.insert(it, std::move(p));
    try_start();
  }

  void on_cancel(const platform::Message& m) {
    const auto c = executive::decode<idl::SimulationCancel>(m);
    if (!c) {
      ++stats_.decode_errors;
      return;
    }
    if (active_ && active_->req.request_id == c->request_id) {
      active_->task.cancel.store(true, std::memory_order_release);
      const QuantumRunner::Pass p = runner_.run(active_->task, 0);  // l'exécuteur observe le drapeau et rend la main tout de suite
      finish(p.outcome == idl::SimOutcome::preempted ? idl::SimOutcome::preempted : p.outcome);
      return;
    }
    for (auto it = queue_.begin(); it != queue_.end(); ++it) {
      if (it->req.request_id == c->request_id) {
        ++stats_.preempted;
        publish_status(it->req, false, idl::SimOutcome::preempted, 0, 0, m.env.msg_id);
        queue_.erase(it);
        return;
      }
    }
    ++stats_.cancel_unknown;
  }

  void try_start() {
    if (active_ || queue_.empty()) return;
    Pending p = std::move(queue_.front());
    queue_.pop_front();
    WorldSnapshot snap = world_.snapshot();  // COPIE par valeur : à partir d'ici, la simulation ne touche plus au monde (SIM-01)
    const std::size_t before = snap.entities.size();
    snap.entities.erase(std::remove_if(snap.entities.begin(), snap.entities.end(), [](const SnapEntity& e) { return is_virtual_id(e.track_id); }),
                        snap.entities.end());
    stats_.virtual_in_snapshot += before - snap.entities.size();

    SimParams sp;
    sp.kind = p.req.kind;
    sp.request_id = p.req.request_id;
    sp.horizon_ms = p.req.horizon_ms;
    sp.step_ms = cfg_.step_ms;
    sp.subjects = p.req.subject_tracks;
    if (p.req.target) {
      sp.has_target = true;
      sp.tx = p.req.target->x_m;
      sp.ty = p.req.target->y_m;
      sp.tyaw = p.req.target->yaw_rad;
    }
    sp.speed_mps = p.req.speed_mps > 0.0F ? static_cast<double>(p.req.speed_mps) : 0.8;
    sp.max_entities = cfg_.max_entities;
    sp.hyps = std::move(p.hyps);
    if (provider_) {  // l'IA générative n'ajoute que des hypothèses « inventées », de confiance plafonnée (SIM-04)
      std::size_t taken = 0;
      for (const std::string& s : provider_(snap, p.req)) {
        auto h = taken < cfg_.max_provider_hypotheses ? parse_hypothesis(s) : std::nullopt;
        if (!h) {
          ++stats_.provider_rejected;
          continue;
        }
        h->origin = idl::HypothesisOrigin::invented;
        h->confidence = std::min<std::int32_t>(h->confidence, 200);
        sp.hyps.push_back(std::move(*h));
        ++taken;
        ++stats_.provider_hypotheses;
      }
    }
    const std::uint64_t snap_version = snap.version;
    const TimeNs snap_time = snap.time_ns;
    auto job = make_job(std::move(snap), std::move(sp));
    if (!job) {  // ne devrait pas arriver (type validé) : on le dit au lieu de planter
      ++stats_.rejected;
      last_reject_ = "type de simulation sans exécutant";
      publish_status(p.req, false, idl::SimOutcome::failed, 0, 0, p.msg_id);
      return;
    }
    active_ = std::make_unique<Active>();
    active_->req = p.req;
    active_->msg_id = p.msg_id;
    active_->snap_info.version = snap_version;
    active_->snap_info.time_ns = snap_time;
    active_->task.budget_units = p.req.budget_units;
    active_->job = job.get();
    active_->task.job = std::move(job);
    publish_status(active_->req, true, idl::SimOutcome::completed, 0, 0, p.msg_id);
  }

  void finish(idl::SimOutcome outcome) {
    Active& a = *active_;
    switch (outcome) {
      case idl::SimOutcome::completed: ++stats_.completed; break;
      case idl::SimOutcome::preempted: ++stats_.preempted; break;
      case idl::SimOutcome::budget_exhausted: ++stats_.budget_exhausted; break;
      case idl::SimOutcome::shed: ++stats_.shed; break;
      default: break;
    }
    publish_status(a.req, false, outcome, a.task.job->steps(), a.task.used_units, a.msg_id);
    if (outcome == idl::SimOutcome::completed) {  // seul un résultat complet est publié : un résultat interrompu n'est pas une conclusion
      const SimResult& r = a.job->result();
      idl::ImaginedScenario sc;
      sc.scenario_id = ++next_scenario_;
      sc.request_id = a.req.request_id;
      sc.kind = a.req.kind;
      sc.label = r.label;
      sc.horizon_ms = a.req.horizon_ms;
      sc.snapshot_version = a.snap_info.version;
      sc.snapshot_time_ns = a.snap_info.time_ns;
      sc.hypotheses = r.hypotheses;
      sc.entities = r.entities;
      sc.events = r.events;
      sc.tracks = r.tracks;
      sc.metrics = r.metrics;
      sc.outcome = outcome;
      sc.steps = a.task.job->steps();
      sc.units_used = a.task.used_units;
      scenario_out_.send(std::move(sc), clock_.now_ns(), {a.msg_id});
      ++stats_.scenarios;
    }
    active_.reset();
  }

  void on_tick(const platform::Message& m) {
    units_last_tick_ = 0;
    shed_speculative(m.env.msg_id);
    try_start();
    if (active_) {
      const std::int32_t share = active_->req.speculative ? allowed_sim_ : allowed_core_;
      const std::int64_t grant = cfg_.units_per_tick * share / 1000;
      const QuantumRunner::Pass p = runner_.run(active_->task, grant);
      units_last_tick_ = p.units;
      stats_.units_total += static_cast<std::uint64_t>(p.units);
      if (p.finished) {
        finish(p.outcome);
      } else if (++ticks_running_ % static_cast<std::uint64_t>(cfg_.status_every_ticks) == 0) {
        publish_status(active_->req, true, idl::SimOutcome::completed, active_->task.job->steps(), active_->task.used_units, m.env.msg_id);
      }
    } else {
      ticks_running_ = 0;
    }
    const auto tk = executive::decode<idl::Tick>(m);
    idl::ResourceReport rr;
    rr.component = "simulation";
    rr.cls = idl::LoadClass::simulation;
    rr.used_millicores = static_cast<std::int32_t>(std::min<std::int64_t>((units_last_tick_ + 99) / 100, INT32_MAX));  // 1 unité = 1 µs ; tick de 100 ms
    rr.budget_millicores = cfg_.budget_millicores;
    rr.backlog_ms = static_cast<std::int32_t>(std::min<std::size_t>(queue_.size() * 100, 1'000'000));
    rr.tick_seq = tk ? tk->sequence : ++fallback_seq_;
    res_out_.send(rr, clock_.now_ns(), {m.env.msg_id});
  }

  const platform::Clock& clock_;
  const WorldSnapshotSource& world_;
  SimServiceConfig cfg_;
  HypothesisProvider provider_;
  QuantumRunner runner_;
  ImaginedOut scenario_out_;
  Out<idl::SimulationStatus> status_out_;
  Out<idl::ResourceReport> res_out_;
  std::deque<Pending> queue_;
  std::unique_ptr<Active> active_;
  SimStats stats_;
  std::string last_reject_;
  std::int32_t allowed_sim_ = 1000, allowed_core_ = 1000;
  std::int64_t units_last_tick_ = 0;
  std::uint64_t next_scenario_ = 0, status_version_ = 0, ticks_running_ = 0, fallback_seq_ = 0;
  Mailbox<Inbound> inbox_;
  std::vector<platform::Subscription> subs_;
};

}  // namespace acai::simulation
