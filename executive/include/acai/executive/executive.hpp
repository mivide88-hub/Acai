// Exécutif (F) : modes, arbitre d'objectifs, règles de routine, planification de tâches, registre de décision, explication.
//
// Principes (PRN-2, EXE-09) : l'exécutif est le SEUL émetteur de commandes (sources « executive/... ») ; tout le reste lui
// PROPOSE des buts (GoalProposal). Il n'agit dans le temps que sur le message Tick et sur les messages qu'il reçoit : rejeu
// déterministe (PLT-10). Les messages sont traités « jusqu'au bout » (boîte aux lettres) : pas de réentrance via le bus synchrone.
// Appels à utiliser depuis un seul thread de traitement ; les accesseurs ne sont pas synchronisés (voir docs/modules/F-executif.md).
#pragma once

#include <algorithm>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "acai/executive/bt.hpp"
#include "acai/executive/decision_registry.hpp"
#include "acai/executive/explain.hpp"
#include "acai/executive/goal_arbiter.hpp"
#include "acai/executive/goal_store.hpp"
#include "acai/executive/mode_manager.hpp"
#include "acai/executive/plan_executor.hpp"
#include "acai/executive/planner.hpp"
#include "acai/executive/rules.hpp"
#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"

namespace acai::executive {

// Arbres par défaut : un par mode (EXE-02). Conditions et actions : voir Executive::make_behaviors().
inline const char* default_trees_text() {
  return R"BT(
; Initialisation : attendre les mesures de base (5 s au plus), puis déclarer la fin.
(tree initialization
  (sequence
    (action wait_sensors :timeout 5000)
    (action finish_init)))
; Repos : exécuter un éventuel but statique, sinon rester immobile.
(tree rest
  (fallback
    (sequence (cond has_active_goal) (cond safety_allows_motion) (action execute_plan))
    (action hold_still)))
(tree exploration
  (sequence (cond safety_allows_motion) (cond vision_ok) (action execute_plan)))
(tree interaction
  (fallback
    (sequence (cond has_active_goal) (action execute_plan))
    (action hold_still)))
(tree travel
  (sequence (cond safety_allows_motion) (action execute_plan)))
(tree consolidation
  (action hold_still))
; Dégradé : seuls les buts autorisés par les contraintes tournent (retour à la recharge, par exemple).
(tree degraded
  (fallback
    (sequence (cond has_active_goal) (cond safety_allows_motion) (action execute_plan))
    (action hold_still)))
(tree safing
  (action hold_still))
)BT";
}

struct ExecOptions {
  std::string goal_store_path;            // vide : pas de persistance des buts (EXE-07)
  DecisionRegistry* registry = nullptr;   // registre fourni (rechargé depuis un journal) ; sinon registre interne
  std::string tree_text;                  // vide : default_trees_text()
  TimeNs offline_ns = 0;                  // temps écoulé depuis l'enregistrement des buts (horloge murale fournie par la plateforme)
};

struct ExecStats {
  std::uint64_t ticks = 0;
  std::uint64_t decode_errors = 0;
  std::uint64_t proposals_rejected = 0;
  std::uint64_t rejections_unrecorded = 0;  // refus non consignés dans le registre (limiteur anti-inondation)
  std::uint64_t stop_orders = 0;
  std::uint64_t safety_stops = 0;
  std::uint64_t mode_refusals = 0;
  std::uint64_t reactions = 0;
};

class Executive {
 public:
  Executive(platform::Bus& bus, const platform::Clock& clock, ExecConfig cfg = ExecConfig{}, ExecOptions opt = ExecOptions{})
      : bus_(bus),
        clock_(clock),
        cfg_(std::move(cfg)),
        own_registry_(cfg_.registry_capacity),
        registry_(opt.registry != nullptr ? opt.registry : &own_registry_),
        arbiter_(ArbiterParams{cfg_.min_commit_ms, cfg_.switch_margin_permille, cfg_.max_goals}),
        planner_(cfg_),
        store_(opt.goal_store_path),
        goal_out_(bus, clock, topics::kSrcGoals, topics::kGoalState),
        decision_out_(bus, clock, topics::kSrcDecisions, topics::kDecisions),
        mode_out_(bus, clock, topics::kSrcModes, topics::kModes),
        hb_out_(bus, clock, topics::kSrcHeartbeat, topics::kHeartbeat),
        health_out_(bus, clock, topics::kSrcHealth, topics::kHealth),
        action_out_(bus, clock, topics::kSrcActions, topics::kActionRequests),
        cancel_out_(bus, clock, topics::kSrcCancel, topics::kActionCancel),
        loco_out_(bus, clock, topics::kSrcLoco, topics::kLocoCommands),
        safety_out_(bus, clock, topics::kSrcSafetyReq, topics::kSafetyRequests),
        plan_(cfg_, action_out_, cancel_out_),
        inbox_([this](Inbound& m) { handle(m); }) {
    const std::string err = validate(cfg_);
    if (!err.empty()) throw std::invalid_argument("ExecConfig invalide : " + err);
    explain_prefix_ = bus_.register_source(topics::kSrcExplain).value_or(0);
    if (explain_prefix_ == 0) throw std::invalid_argument("source d'explication en collision");
    make_behaviors();
    const std::string text = opt.tree_text.empty() ? std::string(default_trees_text()) : opt.tree_text;
    const std::vector<std::string> errors = library_.load(text, behaviors_);
    if (!errors.empty()) {
      std::string all = "arbres de comportement invalides :";
      for (const auto& e : errors) all += "\n  " + e;
      throw std::invalid_argument(all);
    }
    for (const idl::ExecMode m : kAllModes) {
      const bt::Tree* t = library_.tree(idl::to_string(m));
      if (t == nullptr) throw std::invalid_argument(std::string("arbre manquant pour le mode ") + idl::to_string(m));
      trees_[m] = std::make_unique<bt::Instance>(*t, behaviors_);
    }
    if (store_.enabled()) {  // EXE-07 : les buts d'avant le redémarrage reviennent « à revalider »
      const GoalStore::Loaded saved = store_.load();
      restored_ = arbiter_.restore(saved.goals, saved.saved_at, clock_.now_ns(), opt.offline_ns);
    }
    const auto post = [this](std::string_view topic, const platform::MessagePtr& m) { inbox_.post(Inbound{std::string(topic), m}); };
    for (const char* t : {topics::kTick, topics::kBattery, topics::kSafetyStatus, topics::kHumanOrders, topics::kGoalProposals,
                          topics::kActionFeedback, topics::kCommandAcks, topics::kHealth, topics::kObservations}) {
      subs_.push_back(bus_.subscribe(t, post));
    }
    const std::weak_ptr<int> alive = alive_;
    bus_.serve(topics::kExplainService, [this, alive](const platform::MessagePtr& req) -> platform::MessagePtr {
      return alive.lock() ? serve_explain(req) : nullptr;
    });
  }
  Executive(const Executive&) = delete;
  Executive& operator=(const Executive&) = delete;

  // --- consultation (thread de traitement)
  idl::ExecMode mode() const { return modes_.current(); }
  const Facts& facts() const { return facts_; }
  const GoalArbiter& arbiter() const { return arbiter_; }
  const DecisionRegistry& registry() const { return *registry_; }
  const ModeManager& modes() const { return modes_; }
  const PlanExecutor& plan() const { return plan_; }
  const std::vector<Constraint>& constraints() const { return constraints_; }
  const ExecStats& stats() const { return stats_; }
  std::size_t restored_goals() const { return restored_; }
  std::uint64_t last_decision_msg() const { return last_decision_msg_; }
  bool init_done() const { return init_done_; }
  std::size_t inbox_depth() const { return inbox_.depth(); }
  std::uint64_t inbox_dropped() const { return inbox_.dropped(); }
  Explanation why_last() const { return Explainer::why_last(*registry_); }
  Explanation why(std::uint64_t decision_id) const { return Explainer::why_decision(*registry_, decision_id); }
  Explanation what_now() const { return Explainer::what_now(*registry_, modes_.current(), arbiter_.active()); }

 private:
  enum class Trigger : std::uint8_t { fact, proposal, clock };
  static constexpr idl::ExecMode kAllModes[] = {idl::ExecMode::initialization, idl::ExecMode::rest,        idl::ExecMode::exploration,
                                                 idl::ExecMode::interaction,    idl::ExecMode::travel,      idl::ExecMode::consolidation,
                                                 idl::ExecMode::degraded,       idl::ExecMode::safing};
  static constexpr std::uint64_t kHumanGoalBit = 1ULL << 62;  // buts créés par l'exécutif pour un ordre humain
  struct Published {
    std::uint64_t decision_id = 0;
    std::uint64_t msg_id = 0;
  };
  struct ModeChoice {
    idl::ExecMode target;
    std::string code;
    std::string detail;
  };
  struct PendingAck {
    TimeNs sent = 0;
    int retries = 0;
    std::vector<std::uint64_t> causes;
  };

  // ------------------------------------------------------------------ traitement des messages
  void handle(Inbound& in) {
    const platform::Message& m = *in.msg;
    if (m.env.source.rfind(topics::kSrcPrefixExecutive, 0) == 0) return;  // nos propres publications
    facts_.now = clock_.now_ns();
    const std::string& t = in.topic;
    if (t == topics::kTick) {
      on_tick(m);
    } else if (t == topics::kBattery) {
      on_battery(m);
    } else if (t == topics::kSafetyStatus) {
      on_safety(m);
    } else if (t == topics::kHumanOrders) {
      on_order(m);
    } else if (t == topics::kGoalProposals) {
      on_proposal(m);
    } else if (t == topics::kActionFeedback) {
      on_feedback(m);
    } else if (t == topics::kCommandAcks) {
      on_ack(m);
    } else if (t == topics::kHealth) {
      on_health(m);
    } else if (t == topics::kObservations) {
      on_observation(m);
    }
  }

  void on_tick(const platform::Message& m) {
    const TimeNs t0 = clock_.now_ns();
    ++stats_.ticks;
    const std::vector<std::uint64_t> cause{m.env.msg_id};
    expire_facts(t0);
    hb_out_.send(idl::CognitionHeartbeat{++hb_counter_, modes_.current()}, t0, cause);  // SEC-04 : le compteur progresse à chaque tick
    check_pending_acks(t0);
    react(Trigger::clock, cause, t0);
    run_behavior(t0);
    plan_.tick(t0);
    check_plan(t0, cause);
    if (needs_react_) react(Trigger::clock, cause, t0);
    if (stats_.ticks % 10 == 0) publish_health(t0);
    last_cycle_ns_ = std::max<TimeNs>(0, clock_.now_ns() - t0);
    flush_goals(cause);
  }

  void on_battery(const platform::Message& m) {
    const auto b = decode<idl::BatteryState>(m);
    if (!b) {
      ++stats_.decode_errors;
      return;
    }
    const bool battery_was_stale = facts_.battery_stale;
    facts_.battery_known = true;
    facts_.battery_stale = false;
    facts_.battery_last = clock_.now_ns();
    facts_.charge_permille = std::min<std::int32_t>(b->charge_permille, 1000);
    facts_.charging = b->charging;
    facts_.docked = b->docked;
    facts_.temp_c = b->temperature_c;
    facts_.battery_msg = m.env.msg_id;
    facts_.battery_capture = m.env.capture_time_ns;
    update_latches(facts_, cfg_);
    maybe_clear_init_failure();
    if (battery_was_stale) {
      idl::Decision d = base_decision(idl::DecisionKind::routine_rule, "battery_restored", "mesure", {m.env.msg_id});
      publish_decision(std::move(d), m.env.capture_time_ns, {m.env.msg_id});
    }
    react(Trigger::fact, {m.env.msg_id}, m.env.capture_time_ns);
    flush_goals({m.env.msg_id});
  }

  void on_safety(const platform::Message& m) {
    const auto s = decode<idl::SafetyStatus>(m);
    if (!s) {
      ++stats_.decode_errors;
      return;
    }
    const bool was_stopped = facts_.safety >= idl::SafetyState::controlled_stop;
    const bool is_stopped = s->state >= idl::SafetyState::controlled_stop;
    const bool link_was_lost = facts_.safety_stale;
    facts_.safety_stale = false;
    facts_.safety_last = clock_.now_ns();
    facts_.safety_known = true;
    facts_.safety = s->state;
    facts_.safety_msg = m.env.msg_id;
    maybe_clear_init_failure();
    const std::vector<std::uint64_t> cause{m.env.msg_id};
    if (link_was_lost) {
      idl::Decision d = base_decision(idl::DecisionKind::safety_reaction, "safety_link_restored", "liaison", cause);
      publish_decision(std::move(d), m.env.capture_time_ns, cause);
    }
    if (is_stopped && !was_stopped) safety_stop_reaction(cause, m.env.capture_time_ns);
    if (s->state == idl::SafetyState::nominal && vision_tightened_ && facts_.vision_ok) vision_tightened_ = false;
    react(Trigger::fact, cause, m.env.capture_time_ns);
    flush_goals(cause);
  }

  void on_order(const platform::Message& m) {
    const auto o = decode<idl::HumanOrder>(m);
    if (!o) {
      ++stats_.decode_errors;
      return;
    }
    const std::vector<std::uint64_t> cause{m.env.msg_id};
    switch (o->order) {
      case idl::OrderKind::stop: fast_stop(m, *o); return;
      case idl::OrderKind::resume: resume_order(m, *o); return;
      case idl::OrderKind::go_to:
      case idl::OrderKind::come_here:
      case idl::OrderKind::rest:
      case idl::OrderKind::explore: break;
    }
    if (o->order_id == 0 || o->order_id >= kHumanGoalBit) {
      reject_proposal("order", "invalid_order_id", "human", cause);
      return;
    }
    idl::GoalProposal p;
    p.goal_id = kHumanGoalBit | o->order_id;
    p.goal_class = idl::GoalClass::human_request;
    p.origin = idl::GoalOrigin::human;
    p.utility_permille = 1000;
    p.target = o->target;
    p.proposer = "human/" + o->channel.substr(0, 24);
    p.reason = o->utterance.empty() ? "ordre humain" : o->utterance;
    switch (o->order) {
      case idl::OrderKind::go_to: p.kind = "goto"; break;
      case idl::OrderKind::come_here: p.kind = "come_here"; break;
      case idl::OrderKind::rest: p.kind = "rest"; break;
      default: p.kind = "explore"; break;
    }
    if ((p.kind == "goto" || p.kind == "come_here") && !p.target) {
      reject_proposal(p.kind, "no_target", p.proposer, cause);
      return;
    }
    submit_proposal(p, m);
  }

  void on_proposal(const platform::Message& m) {
    const auto p = decode<idl::GoalProposal>(m);
    if (!p) {
      ++stats_.decode_errors;
      return;
    }
    submit_proposal(*p, m);
  }

  void submit_proposal(const idl::GoalProposal& p, const platform::Message& m) {
    const std::vector<std::uint64_t> cause{m.env.msg_id};
    idl::GoalState probe;  // refus anticipé : un but que le verrou en place abandonnerait aussitôt n'entre pas (pas de bruit)
    probe.goal_class = p.goal_class;
    probe.kind = p.kind;
    probe.status = idl::GoalStatus::proposed;
    for (const Constraint& c : constraints_) {
      if (c.abandons && forbids(c, probe)) {
        reject_proposal(p.kind, "constraint:" + c.id, p.proposer, cause);
        return;
      }
    }
    const std::string why = arbiter_.submit(p, clock_.now_ns());
    if (!why.empty()) {
      reject_proposal(p.kind, why, p.proposer, cause);
      return;
    }
    react(Trigger::proposal, cause, m.env.capture_time_ns);
    flush_goals(cause);
  }

  void on_feedback(const platform::Message& m) {
    const auto fb = decode<idl::ActionFeedback>(m);
    if (!fb) {
      ++stats_.decode_errors;
      return;
    }
    const TimeNs now = clock_.now_ns();
    const std::optional<idl::ActionKind> kind = plan_.in_flight_kind();
    const std::uint64_t in_flight = plan_.in_flight();
    plan_.on_feedback(*fb, now);
    if (kind == idl::ActionKind::dock && fb->action_id == in_flight && fb->status == idl::ActionStatus::succeeded) facts_.docked = true;
    const std::vector<std::uint64_t> cause{m.env.msg_id};
    check_plan(now, cause);
    if (needs_react_) react(Trigger::clock, cause, m.env.capture_time_ns);
    flush_goals(cause);
  }

  void on_ack(const platform::Message& m) {
    const auto a = decode<idl::CommandAck>(m);
    if (!a) {
      ++stats_.decode_errors;
      return;
    }
    const auto it = pending_acks_.find(a->command_id);
    if (it == pending_acks_.end()) return;
    const std::vector<std::uint64_t> causes = it->second.causes;
    pending_acks_.erase(it);
    if (!a->accepted) {  // la locomotion refuse l'arrêt : on resserre auprès d'A3, qui reste seul juge
      idl::Decision d = base_decision(idl::DecisionKind::stop_order, "stop_rejected", "stop", {m.env.msg_id});
      d.params = {param("reason", a->reason)};
      publish_decision(std::move(d), m.env.capture_time_ns, {m.env.msg_id});
      request_safety(idl::SafetyRequestKind::tighten, idl::SafetyState::controlled_stop, "arrêt refusé par la locomotion", clock_.now_ns(), {m.env.msg_id});
    }
  }

  void on_health(const platform::Message& m) {
    const auto h = decode<idl::ModuleHealth>(m);
    if (!h) {
      ++stats_.decode_errors;
      return;
    }
    if (h->module_name.rfind("perception", 0) != 0) return;
    const TimeNs now = clock_.now_ns();
    vision_seen_ = true;
    vision_last_ = now;
    set_vision(h->state != idl::HealthState::failed, m.env.msg_id, m.env.capture_time_ns);
  }

  void on_observation(const platform::Message& m) {
    const auto o = decode<idl::Observation>(m);
    if (!o) {
      ++stats_.decode_errors;
      return;
    }
    const idl::ClassProb* top = nullptr;
    for (const auto& c : o->class_probs) {
      if (top == nullptr || c.probability > top->probability) top = &c;
    }
    if (top != nullptr && top->label == "person" && top->probability >= 0.5F && o->quality >= 0.3F) {
      facts_.person_present = true;
      facts_.person_msg = m.env.msg_id;
      person_last_ = clock_.now_ns();
    }
  }

  // ------------------------------------------------------------------ péremption des faits et vision
  void expire_facts(TimeNs now) {
    const TimeNs stale = cfg_.sensor_stale_ms * kMs;
    bool lost = false;
    if (facts_.safety_known && !facts_.safety_stale && now - facts_.safety_last > stale) {  // liaison avec A3 perdue
      facts_.safety_stale = true;
      idl::Decision d = base_decision(idl::DecisionKind::safety_reaction, "safety_link_lost", "dégradé", {facts_.safety_msg});
      d.params = {param("silent_s", std::to_string(cfg_.sensor_stale_ms / 1000))};
      publish_decision(std::move(d), now, {facts_.safety_msg});
      lost = true;
    }
    if (facts_.battery_known && !facts_.battery_stale && now - facts_.battery_last > stale) {  // énergie inconnue
      facts_.battery_stale = true;
      idl::Decision d = base_decision(idl::DecisionKind::routine_rule, "battery_lost", "dégradé", {facts_.battery_msg});
      d.params = {param("silent_s", std::to_string(cfg_.sensor_stale_ms / 1000))};
      publish_decision(std::move(d), now, {facts_.battery_msg});
      lost = true;
    }
    if (lost) react(Trigger::fact, {}, now);
    if (facts_.person_present && now - person_last_ > cfg_.person_ttl_ms * kMs) facts_.person_present = false;
    if (vision_seen_ && facts_.vision_ok && now - vision_last_ > cfg_.sensor_stale_ms * kMs) {  // module muet = en panne (PLT-09)
      set_vision(false, 0, now);
    }
  }

  void set_vision(bool ok, std::uint64_t msg, TimeNs capture) {
    if (ok == facts_.vision_ok) return;
    const TimeNs now = clock_.now_ns();
    facts_.vision_ok = ok;
    facts_.vision_msg = msg;
    std::vector<std::uint64_t> cause;
    if (msg != 0) cause.push_back(msg);
    if (!ok) {  // FIA-01 : vision indisponible -> DÉGRADÉ et RESTREINT, pas d'exploration
      idl::Decision d = base_decision(idl::DecisionKind::routine_rule, "vision_lost", "dégradé", cause);
      publish_decision(std::move(d), capture, cause);
      request_safety(idl::SafetyRequestKind::tighten, idl::SafetyState::restricted, "vision perdue", now, cause);
      vision_tightened_ = true;
    } else if (vision_tightened_) {
      idl::Decision d = base_decision(idl::DecisionKind::routine_rule, "vision_restored", "remontée", cause);
      publish_decision(std::move(d), capture, cause);
      request_safety(idl::SafetyRequestKind::recover, idl::SafetyState::nominal, "vision rétablie", now, cause);
      vision_tightened_ = false;
    }
    react(Trigger::fact, cause, capture);
    flush_goals(cause);
  }

  // ------------------------------------------------------------------ chemins courts : arrêt, sécurité, reprise
  // EXE-08 : l'ordre d'arrêt suit un chemin court qui n'utilise ni planificateur, ni arbre, ni modèle de langage.
  void fast_stop(const platform::Message& m, const idl::HumanOrder& o) {
    const TimeNs now = clock_.now_ns();
    const std::vector<std::uint64_t> cause{m.env.msg_id};
    ++stats_.stop_orders;
    facts_.stop_latched = true;
    facts_.stop_msg = m.env.msg_id;
    plan_.cancel("stop_order", now, cause);
    send_stop_command(now, cause, 0);
    request_safety(idl::SafetyRequestKind::tighten, idl::SafetyState::controlled_stop, "ordre d'arrêt humain", now, cause);
    idl::Decision d = base_decision(idl::DecisionKind::stop_order, "stop_order", "stop", cause);
    d.params = {param("channel", o.channel), param("order_id", std::to_string(o.order_id)), param("utterance", o.utterance)};
    publish_decision(std::move(d), m.env.capture_time_ns, cause);
    react(Trigger::fact, cause, m.env.capture_time_ns);
    flush_goals(cause);
  }

  void safety_stop_reaction(const std::vector<std::uint64_t>& cause, TimeNs capture) {
    const TimeNs now = clock_.now_ns();
    ++stats_.safety_stops;
    plan_.cancel("safety_stop", now, cause);
    if (now - last_stop_sent_ > cfg_.stop_validity_ms * kMs) send_stop_command(now, cause, 0);  // pas de doublon : un arrêt récent tient encore
    idl::Decision d = base_decision(idl::DecisionKind::safety_reaction, "safety_reaction", "stop", cause);
    d.params = {param("state", safety_name_fr(facts_.safety))};
    publish_decision(std::move(d), capture, cause);
  }

  void resume_order(const platform::Message& m, const idl::HumanOrder& o) {
    const TimeNs now = clock_.now_ns();
    const std::vector<std::uint64_t> cause{m.env.msg_id};
    facts_.stop_latched = false;
    request_safety(idl::SafetyRequestKind::recover, idl::SafetyState::nominal, "ordre humain : reprendre", now, cause);
    idl::Decision d = base_decision(idl::DecisionKind::routine_rule, "resume_order", "reprise", cause);
    d.params = {param("channel", o.channel)};
    publish_decision(std::move(d), m.env.capture_time_ns, cause);
    react(Trigger::fact, cause, m.env.capture_time_ns);
    flush_goals(cause);
  }

  void send_stop_command(TimeNs now, const std::vector<std::uint64_t>& cause, int retries) {
    idl::LocomotionCommand c;
    c.command_id = ++cmd_id_;
    c.command = idl::LocoCmdKind::stop;
    c.priority = 255;
    loco_out_.send(c, now, cause, static_cast<std::uint32_t>(cfg_.stop_validity_ms), idl::Provenance::inferred, "base_link");
    pending_acks_[c.command_id] = PendingAck{now, retries, cause};
    last_stop_sent_ = now;
  }

  void send_hold(TimeNs now) {
    idl::LocomotionCommand c;
    c.command_id = ++cmd_id_;
    c.command = idl::LocoCmdKind::hold;
    c.priority = 1;
    loco_out_.send(c, now, {}, static_cast<std::uint32_t>(2 * cfg_.stop_validity_ms), idl::Provenance::inferred, "base_link");
  }

  void request_safety(idl::SafetyRequestKind kind, idl::SafetyState state, const char* reason, TimeNs now, const std::vector<std::uint64_t>& cause) {
    idl::SafetyRequest r;
    r.request = kind;
    r.state = state;
    r.reason = reason;
    safety_out_.send(r, now, cause, 0, idl::Provenance::inferred, "base_link");
  }

  void check_pending_acks(TimeNs now) {
    std::vector<std::uint64_t> expired;
    for (const auto& [id, p] : pending_acks_) {
      if (now - p.sent > cfg_.ack_timeout_ms * kMs) expired.push_back(id);
    }
    for (const std::uint64_t id : expired) {
      const PendingAck p = pending_acks_[id];
      pending_acks_.erase(id);
      idl::Decision d = base_decision(idl::DecisionKind::stop_order, "stop_unacknowledged", "stop", p.causes);
      publish_decision(std::move(d), now, p.causes);
      request_safety(idl::SafetyRequestKind::tighten, idl::SafetyState::controlled_stop, "arrêt non acquitté", now, p.causes);
      if (p.retries == 0) send_stop_command(now, p.causes, 1);
    }
  }

  // ------------------------------------------------------------------ réaction : règles -> contraintes -> arbitrage -> mode
  void react(Trigger trig, std::vector<std::uint64_t> causes, TimeNs capture) {
    needs_react_ = true;
    for (int round = 0; needs_react_ && round < 4; ++round) {
      needs_react_ = false;
      react_once(trig, causes, capture);
    }
  }

  void react_once(Trigger trig, const std::vector<std::uint64_t>& causes, TimeNs capture) {
    const TimeNs now = clock_.now_ns();
    ++stats_.reactions;
    constraints_ = compute_constraints(facts_, cfg_);
    Evaluation ev;
    if (init_done_) {  // pas de but avant la fin de l'initialisation ; arrêt et sécurité restent traités (modes, contraintes)
      apply_rules(now);
      ev = arbiter_.evaluate(constraints_, now);
    }
    const bool goal_effect = ev.changed || !ev.abandoned.empty() || !ev.suspended.empty() || !ev.expired.empty();
    std::vector<std::uint64_t> mode_causes = causes;
    if (goal_effect) {
      const Published p = record_arbitration(ev, trig, causes, capture);
      mode_causes.push_back(p.msg_id);
      if (ev.changed) plan_.cancel("goal_changed", now, {p.msg_id});  // l'ancien plan est annulé tout de suite
    }
    const bool mode_changed = update_mode(mode_causes, capture);
    if (goal_effect || mode_changed) {
      run_behavior(now);  // démarre le nouveau plan dans la même réaction
      check_plan(now, mode_causes);
    }
  }

  void apply_rules(TimeNs now) {
    const RechargeAdvice adv = recharge_advice(facts_, cfg_);
    const idl::GoalState* cur = recharge_goal_id_ != 0 ? arbiter_.get(recharge_goal_id_) : nullptr;
    const bool live = cur != nullptr && !is_terminal(cur->status);
    if (adv.kind != RechargeAdvice::Kind::none) {
      if (!live && now < recharge_retry_after_) return;  // un plan de recharge vient d'échouer : on attend avant de réessayer
      if (!live) recharge_goal_id_ = kInternalGoalBit | ++recharge_seq_;
      idl::GoalProposal p;
      p.goal_id = recharge_goal_id_;
      p.goal_class = adv.goal_class;
      p.kind = "return_to_charger";
      p.utility_permille = adv.utility;
      p.origin = idl::GoalOrigin::internal;
      p.proposer = "executive/rules";
      p.reason = adv.reason;
      (void)arbiter_.submit(p, now);
    } else if (live && cur->status != idl::GoalStatus::active) {
      arbiter_.withdraw(recharge_goal_id_, "no_longer_needed");
    }
  }

  ModeChoice decide_mode() const {
    using M = idl::ExecMode;
    if (facts_.stop_latched) return {M::safing, "stop_order", "un ordre d'arrêt humain est en vigueur"};
    if (facts_.safety >= idl::SafetyState::controlled_stop)
      return {M::safing, "safety_stop", std::string("le superviseur de sécurité est en état ") + safety_name_fr(facts_.safety)};
    if (!init_done_) {
      if (init_failed_) return {M::degraded, "init_failed", "l'initialisation a échoué"};
      return {M::initialization, "initializing", "initialisation"};
    }
    if (facts_.critical_latch) return {M::degraded, "energy_critical", "charge " + fmt_percent(facts_.charge_permille) + " : niveau critique"};
    if (facts_.thermal_latch) return {M::degraded, "thermal", "batterie trop chaude"};
    if (facts_.safety_stale) return {M::degraded, "safety_link_lost", "plus de nouvelles du superviseur de sécurité"};
    if (facts_.battery_stale) return {M::degraded, "battery_lost", "plus de mesure de batterie"};
    if (!facts_.vision_ok) return {M::degraded, "vision_lost", "la vision est indisponible"};
    if (const idl::GoalState* g = arbiter_.active()) {
      const std::string detail = "but actif « " + g->kind + " »";
      if (g->kind == "explore") return {M::exploration, "goal_explore", detail};
      if (g->kind == "interact") return {M::interaction, "goal_interact", detail};
      if (g->kind == "consolidate") return {M::consolidation, "goal_consolidate", detail};
      if (needs_motion(g->kind)) return {M::travel, "goal_" + g->kind, detail};
      return {M::interaction, "goal_" + g->kind, detail};
    }
    if (modes_.current() == M::degraded) return {M::rest, "degraded_cleared", "plus aucune cause de dégradation"};
    if (modes_.current() == M::safing) return {M::rest, "safing_cleared", "arrêt levé et état de sécurité rétabli"};
    if (modes_.current() == M::initialization) return {M::rest, "init_done", "initialisation terminée"};
    return {M::rest, "no_goal", "aucun but actif"};
  }

  bool update_mode(const std::vector<std::uint64_t>& causes, TimeNs capture) {
    const ModeChoice c = decide_mode();
    if (c.target == modes_.current()) return false;
    const std::vector<idl::ExecMode> route = ModeManager::route(modes_.current(), c.target);
    bool changed = false;
    if (route.empty()) {
      ++stats_.mode_refusals;
      if (mode_refusal_key_ != std::make_pair(modes_.current(), c.target)) {  // une seule fois par couple, pas à chaque tick
        mode_refusal_key_ = {modes_.current(), c.target};
        idl::Decision d = base_decision(idl::DecisionKind::mode_change, "mode_refused", idl::to_string(c.target), causes);
        d.params = {param("from", std::to_string(static_cast<int>(modes_.current()))), param("to", std::to_string(static_cast<int>(c.target)))};
        publish_decision(std::move(d), capture, causes);
      }
      return false;
    }
    mode_refusal_key_ = {idl::ExecMode::initialization, idl::ExecMode::initialization};
    const TimeNs now = clock_.now_ns();
    for (const idl::ExecMode step : route) {
      const bool waypoint = step != route.back();
      const idl::ExecMode from = modes_.current();
      const ModeManager::Result r = modes_.request(step, now);
      if (!r.applied) break;
      bt::Ctx ctx{now};
      trees_.at(from)->halt(ctx);  // les actions du mode quitté sont annulées
      idl::Decision d = base_decision(idl::DecisionKind::mode_change, "mode_change", idl::to_string(step), causes);
      d.params = {param("from", std::to_string(static_cast<int>(from))), param("to", std::to_string(static_cast<int>(step))),
                  param("cause_code", waypoint ? "waypoint" : c.code),
                  param("cause_detail", waypoint ? std::string("point de passage obligatoire vers le mode ") + mode_name_fr(c.target) : c.detail)};
      const Published p = publish_decision(std::move(d), capture, causes);
      idl::ModeTransition t;
      t.from_mode = from;
      t.to_mode = step;
      t.cause_code = waypoint ? "waypoint" : c.code;
      t.cause_detail = waypoint ? std::string("point de passage obligatoire vers le mode ") + mode_name_fr(c.target) : c.detail;
      t.decision_id = p.decision_id;
      t.forced = step == idl::ExecMode::safing;
      mode_out_.send(t, capture, {p.msg_id});
      changed = true;
    }
    return changed;
  }

  // ------------------------------------------------------------------ décisions
  idl::Decision base_decision(idl::DecisionKind kind, std::string code, std::string chosen, const std::vector<std::uint64_t>& inputs) const {
    idl::Decision d;
    d.decision_kind = kind;
    d.code = std::move(code);
    d.chosen = std::move(chosen);
    d.input_ids = inputs;
    d.constraints = describe_constraints();
    return d;
  }

  std::vector<idl::ActiveConstraint> describe_constraints() const {
    std::vector<idl::ActiveConstraint> out;
    for (const Constraint& c : constraints_) out.push_back({c.id, c.detail});
    return out;
  }

  Published publish_decision(idl::Decision d, TimeNs capture, const std::vector<std::uint64_t>& causes) {
    d.time_ns = clock_.now_ns();
    d.mode = modes_.current();
    std::vector<std::uint64_t> uniq;
    for (const std::uint64_t id : d.input_ids) {
      if (id != 0 && std::find(uniq.begin(), uniq.end(), id) == uniq.end()) uniq.push_back(id);
    }
    d.input_ids = std::move(uniq);
    const std::uint64_t id = registry_->record(std::move(d));
    const idl::Decision* stored = registry_->get(id);
    const platform::MessagePtr msg = decision_out_.send(*stored, capture, causes, 0, idl::Provenance::inferred);
    last_decision_msg_ = msg->env.msg_id;
    return {id, msg->env.msg_id};
  }

  Published record_arbitration(const Evaluation& ev, Trigger trig, const std::vector<std::uint64_t>& causes, TimeNs capture) {
    std::vector<std::uint64_t> inputs = causes;
    for (const Constraint& c : constraints_) {
      if (std::find(ev.constraint_ids.begin(), ev.constraint_ids.end(), c.id) != ev.constraint_ids.end()) {
        inputs.insert(inputs.end(), c.sources.begin(), c.sources.end());
      }
    }
    const idl::GoalState* chosen = ev.chosen_id != 0 ? arbiter_.get(ev.chosen_id) : nullptr;
    const idl::GoalState* prev = ev.previous_id != 0 ? arbiter_.get(ev.previous_id) : nullptr;
    const auto in = [](const std::vector<std::uint64_t>& v, std::uint64_t id) { return std::find(v.begin(), v.end(), id) != v.end(); };
    bool prev_forbidden = false;
    for (const auto& o : ev.options) {
      if (o.goal_id == ev.previous_id && o.verdict.rfind("forbidden:", 0) == 0) prev_forbidden = true;
    }
    std::string code;
    if (ev.changed) {
      if (ev.previous_id == 0) {
        code = "goal_started";
      } else if (in(ev.expired, ev.previous_id)) {
        code = "goal_expired";
      } else if (ev.chosen_id == 0) {
        code = "goal_stopped_by_constraint";
      } else if (prev_forbidden) {
        code = "goal_preempted_by_constraint";
      } else if (chosen != nullptr && prev != nullptr && chosen->goal_class < prev->goal_class) {
        code = "goal_preempted_by_priority";
      } else {
        code = "goal_switched_utility";
      }
    } else if (!ev.abandoned.empty() || !ev.suspended.empty()) {
      code = "goals_excluded_by_constraint";
    } else {
      code = "goal_expired";
    }
    idl::Decision d = base_decision(trig == Trigger::fact ? idl::DecisionKind::routine_rule : idl::DecisionKind::goal_arbitration, code, "aucun", inputs);
    d.options = ev.options;
    d.chosen_goal_id = ev.chosen_id;
    d.previous_goal_id = ev.previous_id;
    if (code == "goal_expired" && !ev.expired.empty()) {
      const idl::GoalState* x = arbiter_.get(ev.expired.front());
      d.chosen = x != nullptr ? x->kind : "aucun";
      d.chosen_goal_id = ev.expired.front();
    } else if (chosen != nullptr) {
      d.chosen = chosen->kind;
    }
    std::set<std::string> props;
    for (const auto& o : ev.options) {
      if (const idl::GoalState* g = arbiter_.get(o.goal_id)) props.insert(g->proposer);
    }
    d.proposers.assign(props.begin(), props.end());
    d.params = {param("trigger", trig == Trigger::fact ? "fact" : (trig == Trigger::proposal ? "proposal" : "clock")),
                param("margin_permille", std::to_string(cfg_.switch_margin_permille))};
    if (prev != nullptr) {
      d.params.push_back(param("previous_kind", prev->kind));
      d.params.push_back(param("previous_class", std::to_string(static_cast<int>(prev->goal_class))));
    }
    if (chosen != nullptr) d.params.push_back(param("chosen_class", std::to_string(static_cast<int>(chosen->goal_class))));
    if (facts_.battery_known) d.params.push_back(param("charge_permille", std::to_string(facts_.charge_permille)));
    const Published p = publish_decision(std::move(d), capture, causes);
    std::set<std::uint64_t> touched{ev.chosen_id, ev.previous_id};
    touched.insert(ev.abandoned.begin(), ev.abandoned.end());
    touched.insert(ev.suspended.begin(), ev.suspended.end());
    touched.insert(ev.expired.begin(), ev.expired.end());
    for (const std::uint64_t id : touched) {
      if (id != 0) arbiter_.stamp_decision(id, p.decision_id);
    }
    return p;
  }

  // Refus d'une proposition : consigné au registre, mais au plus 10 par seconde (sinon un module bavard évincerait l'utile).
  void reject_proposal(const std::string& kind, const std::string& reason, const std::string& proposer, const std::vector<std::uint64_t>& cause) {
    const TimeNs now = clock_.now_ns();
    ++stats_.proposals_rejected;
    if (now - reject_window_ >= 1000 * kMs) {
      reject_window_ = now;
      reject_count_ = 0;
    }
    if (reject_count_ >= 10) {
      ++stats_.rejections_unrecorded;
      return;
    }
    ++reject_count_;
    idl::Decision d = base_decision(idl::DecisionKind::goal_arbitration, "proposal_rejected", kind, cause);
    d.params = {param("proposer", proposer), param("reason", reason)};
    d.proposers = {proposer};
    publish_decision(std::move(d), now, cause);
  }

  void flush_goals(const std::vector<std::uint64_t>& cause) {
    std::vector<idl::GoalState> dirty = arbiter_.take_dirty();
    if (dirty.empty()) return;
    const TimeNs now = clock_.now_ns();
    // Les buts qui cessent d'être actifs sont publiés AVANT celui qui le devient : un lecteur du flux ne voit jamais deux buts actifs.
    std::stable_partition(dirty.begin(), dirty.end(), [](const idl::GoalState& g) { return g.status != idl::GoalStatus::active; });
    for (const idl::GoalState& g : dirty) goal_out_.send(g, now, cause, 0, idl::Provenance::inferred);
    if (!store_.save(arbiter_.snapshot(), now)) ++store_failures_;
    arbiter_.prune_terminal();
  }

  // ------------------------------------------------------------------ plan et comportements
  void check_plan(TimeNs now, const std::vector<std::uint64_t>& cause) {
    const PlanExecutor::State st = plan_.state();
    if (st != PlanExecutor::State::succeeded && st != PlanExecutor::State::failed) return;
    const idl::GoalState* g = arbiter_.get(plan_.goal_id());
    const bool failed = st == PlanExecutor::State::failed;
    const std::string fcode = plan_.failure_code();
    const std::string fdetail = plan_.failure_detail();
    const std::uint64_t gid = plan_.goal_id();
    plan_.acknowledge();
    if (g == nullptr || g->status != idl::GoalStatus::active) return;
    const std::string kind = g->kind;
    const int gclass = static_cast<int>(g->goal_class);
    arbiter_.set_status(gid, failed ? idl::GoalStatus::abandoned : idl::GoalStatus::achieved, failed ? "plan_failed:" + fcode : "plan_succeeded");
    if (gid == recharge_goal_id_) note_recharge_outcome(!failed, now);
    idl::Decision d = base_decision(idl::DecisionKind::goal_arbitration, failed ? "plan_failed" : "goal_achieved", kind, cause);
    d.chosen_goal_id = gid;
    d.params = {param("chosen_class", std::to_string(gclass))};
    if (failed) {
      d.params.push_back(param("failure_code", fcode));
      d.params.push_back(param("failure_detail", fdetail));
    }
    const Published p = publish_decision(std::move(d), now, cause);
    arbiter_.stamp_decision(gid, p.decision_id);
    needs_react_ = true;
  }

  // Réessai de la recharge : 2 s, puis 4 s, 8 s... au plus 30 s ; remis à zéro après un succès.
  void note_recharge_outcome(bool ok, TimeNs now) {
    if (ok) {
      recharge_failures_ = 0;
      recharge_retry_after_ = 0;
      return;
    }
    recharge_failures_ = std::min(recharge_failures_ + 1, 8);
    recharge_retry_after_ = now + std::min<TimeNs>(2000 * kMs << (recharge_failures_ - 1), 30'000 * kMs);
  }

  void run_behavior(TimeNs now) {
    bt::Ctx ctx{now};
    const bt::Status st = trees_.at(modes_.current())->tick(ctx);
    if (init_done_ && !init_completed_) {  // l'initialisation vient de se terminer : décision, puis revalidation des buts restaurés
      complete_init(now, {});
      revalidate_pending(now, {});
      needs_react_ = true;
    }
    if (modes_.current() == idl::ExecMode::initialization && st == bt::Status::failure && !init_done_ && !init_failed_) {
      init_failed_ = true;  // FIA : sans mesures de base, on ne démarre pas normalement
      idl::Decision d = base_decision(idl::DecisionKind::routine_rule, "init_failed", "dégradé", {});
      d.params = {param("reason", "batterie ou état de sécurité toujours absents après 5 s")};
      publish_decision(std::move(d), now, {});
      needs_react_ = true;
    }
  }

  void complete_init(TimeNs now, const std::vector<std::uint64_t>& cause) {
    init_completed_ = true;
    std::vector<std::uint64_t> inputs = cause;
    inputs.push_back(facts_.battery_msg);
    inputs.push_back(facts_.safety_msg);
    idl::Decision d = base_decision(idl::DecisionKind::routine_rule, "init_done", "repos", inputs);
    publish_decision(std::move(d), now, cause);
  }

  void maybe_clear_init_failure() {
    if (init_failed_ && facts_.battery_known && facts_.safety_known) {
      init_failed_ = false;
      init_done_ = true;
    }
  }

  // EXE-07 : après un redémarrage, un but n'est repris qu'une fois revalidé (échéance, âge d'un ordre humain, faisabilité, verrous).
  void revalidate_pending(TimeNs now, const std::vector<std::uint64_t>& cause) {
    for (const std::uint64_t id : arbiter_.pending_ids()) {
      const idl::GoalState g = *arbiter_.get(id);
      bool resume = true;
      std::string reason = "toujours valide";
      if (g.deadline_ns && *g.deadline_ns <= now) {
        resume = false;
        reason = "échéance dépassée pendant l'arrêt";
      } else if (g.origin == idl::GoalOrigin::human && now - g.created_ns > cfg_.human_goal_ttl_ms * kMs) {
        resume = false;
        reason = "ordre humain trop ancien (plus de " + std::to_string(cfg_.human_goal_ttl_ms / 1000) + " s)";
      } else {
        const PlanResult pr = planner_.plan(g, facts_, modes_.current());
        if (!pr.ok() && pr.error.code != "motion_blocked") {
          resume = false;
          reason = "plus réalisable : " + pr.error.detail;
        } else {
          for (const Constraint& c : compute_constraints(facts_, cfg_)) {
            if (c.abandons && forbids(c, g)) {
              resume = false;
              reason = "interdit par " + c.id;
              break;
            }
          }
        }
      }
      arbiter_.resolve_pending(id, resume, resume ? "revalidated" : "dropped:" + reason);
      idl::Decision d = base_decision(idl::DecisionKind::goal_revalidation, resume ? "goal_resumed" : "goal_dropped", g.kind, cause);
      d.chosen_goal_id = id;
      d.params = {param("reason", reason)};
      const Published p = publish_decision(std::move(d), now, cause);
      arbiter_.stamp_decision(id, p.decision_id);
    }
  }

  void publish_health(TimeNs now) {
    idl::ModuleHealth h;
    h.module_name = "executive";
    h.state = (inbox_.dropped() > 0 || init_failed_) ? idl::HealthState::degraded : idl::HealthState::ok;
    h.cycle_time_ns = static_cast<std::uint64_t>(last_cycle_ns_);
    h.queue_depth = static_cast<std::uint32_t>(inbox_.depth());
    h.dropped_count = inbox_.dropped();
    health_out_.send(h, now, {});
  }

  void make_behaviors() {
    using bt::Status;
    behaviors_.conditions["has_active_goal"] = [this](bt::Ctx&) { return arbiter_.active() != nullptr; };
    behaviors_.conditions["safety_allows_motion"] = [this](bt::Ctx&) {
      return facts_.safety < idl::SafetyState::controlled_stop && !facts_.stop_latched;
    };
    behaviors_.conditions["vision_ok"] = [this](bt::Ctx&) { return facts_.vision_ok; };
    behaviors_.conditions["person_present"] = [this](bt::Ctx&) { return facts_.person_present; };
    behaviors_.conditions["is_docked"] = [this](bt::Ctx&) { return facts_.docked; };

    const auto sensors = [this](bt::Ctx&) { return facts_.battery_known && facts_.safety_known ? Status::success : Status::running; };
    behaviors_.actions["wait_sensors"] = {sensors, sensors, [](bt::Ctx&) {}};
    const auto finish = [this](bt::Ctx&) {
      init_done_ = true;
      return Status::success;
    };
    behaviors_.actions["finish_init"] = {finish, finish, [](bt::Ctx&) {}};
    behaviors_.actions["execute_plan"] = {[this](bt::Ctx& c) { return plan_start(c.now); }, [this](bt::Ctx& c) { return plan_advance(c.now); },
                                          [this](bt::Ctx& c) { plan_.cancel("behavior_halted", c.now, {last_decision_msg_}); }};
    behaviors_.actions["hold_still"] = {[this](bt::Ctx& c) {
                                          send_hold(c.now);
                                          last_hold_ = c.now;
                                          return Status::running;
                                        },
                                        [this](bt::Ctx& c) {
                                          if (c.now - last_hold_ >= 1000 * kMs) {
                                            send_hold(c.now);
                                            last_hold_ = c.now;
                                          }
                                          return Status::running;
                                        },
                                        [](bt::Ctx&) {}};
  }

  bt::Status plan_start(TimeNs now) {
    const idl::GoalState* g = arbiter_.active();
    if (g == nullptr) return bt::Status::failure;
    if (plan_.state() == PlanExecutor::State::running && plan_.goal_id() == g->goal_id) return bt::Status::running;
    const PlanResult pr = planner_.plan(*g, facts_, modes_.current());
    if (!pr.ok()) {
      const std::uint64_t gid = g->goal_id;
      const std::string kind = g->kind;
      arbiter_.set_status(gid, idl::GoalStatus::abandoned, "plan_failed:" + pr.error.code);
      if (gid == recharge_goal_id_) note_recharge_outcome(false, now);
      idl::Decision d = base_decision(idl::DecisionKind::goal_arbitration, "plan_failed", kind, {last_decision_msg_});
      d.chosen_goal_id = gid;
      d.params = {param("failure_code", pr.error.code), param("failure_detail", pr.error.detail)};
      const Published p = publish_decision(std::move(d), now, {last_decision_msg_});
      arbiter_.stamp_decision(gid, p.decision_id);
      needs_react_ = true;
      return bt::Status::failure;
    }
    if (!pr.plan->steps.empty() && pr.plan->steps.front().action == idl::ActionKind::navigate_to) facts_.docked = false;  // on quitte la base
    plan_.start(*pr.plan, now, {last_decision_msg_});
    return plan_advance(now);
  }

  bt::Status plan_advance(TimeNs now) {
    switch (plan_.state()) {
      case PlanExecutor::State::running: return bt::Status::running;
      case PlanExecutor::State::succeeded: needs_react_ = true; return bt::Status::success;
      case PlanExecutor::State::idle: return plan_start(now);  // le plan a été annulé (le but a changé dans le même mode) : on lance le nouveau tout de suite
      default: return bt::Status::failure;
    }
  }

  // ------------------------------------------------------------------ service d'explication (LAN-04)
  platform::MessagePtr serve_explain(const platform::MessagePtr& req) {
    const TimeNs now = clock_.now_ns();
    Explanation ex;
    const auto r = decode<idl::ExplainRequest>(*req);
    if (!r) {
      ex = {false, "Question illisible.", {}};
    } else if (r->question == idl::ExplainKind::why_last) {
      ex = why_last();
    } else if (r->question == idl::ExplainKind::why_decision) {
      ex = why(r->decision_id);
    } else {
      ex = what_now();
    }
    idl::ExplainReply rep;
    rep.known = ex.known;
    rep.text = std::move(ex.text);
    rep.cited_ids = std::move(ex.cited);
    auto m = std::make_shared<platform::Message>();  // la réponse n'est PAS diffusée : le flux rejouable reste inchangé
    m->env.schema = idl::schema_id_of<idl::ExplainReply>();
    m->env.msg_id = (static_cast<std::uint64_t>(explain_prefix_) << 32) | ++explain_counter_;
    m->env.source = topics::kSrcExplain;
    m->env.capture_time_ns = now;
    m->env.publish_time_ns = now;
    m->env.frame_id = "map";
    m->env.cause_ids = {req->env.msg_id};
    m->env.provenance = idl::Provenance::inferred;
    m->env.qos = idl::SchemaTraits<idl::ExplainReply>::qos;
    m->payload = idl::to_bytes(rep);
    return m;
  }

  // ------------------------------------------------------------------ données
  platform::Bus& bus_;
  const platform::Clock& clock_;
  ExecConfig cfg_;
  Facts facts_;
  DecisionRegistry own_registry_;
  DecisionRegistry* registry_;
  GoalArbiter arbiter_;
  ModeManager modes_;
  TaskPlanner planner_;
  GoalStore store_;
  Out<idl::GoalState> goal_out_;
  Out<idl::Decision> decision_out_;
  Out<idl::ModeTransition> mode_out_;
  Out<idl::CognitionHeartbeat> hb_out_;
  Out<idl::ModuleHealth> health_out_;
  Out<idl::ActionRequest> action_out_;
  Out<idl::ActionCancel> cancel_out_;
  Out<idl::LocomotionCommand> loco_out_;
  Out<idl::SafetyRequest> safety_out_;
  PlanExecutor plan_;
  bt::Behaviors behaviors_;
  bt::Library library_;
  std::map<idl::ExecMode, std::unique_ptr<bt::Instance>> trees_;
  std::vector<Constraint> constraints_;
  std::map<std::uint64_t, PendingAck> pending_acks_;
  ExecStats stats_;
  std::shared_ptr<int> alive_ = std::make_shared<int>(0);
  std::uint32_t explain_prefix_ = 0;
  std::uint32_t explain_counter_ = 0;
  std::uint32_t hb_counter_ = 0;
  std::uint64_t cmd_id_ = 0;
  std::uint64_t recharge_goal_id_ = 0;
  std::uint64_t recharge_seq_ = 0;
  int recharge_failures_ = 0;
  TimeNs recharge_retry_after_ = 0;
  std::uint64_t last_decision_msg_ = 0;
  std::size_t restored_ = 0;
  std::uint64_t store_failures_ = 0;
  TimeNs person_last_ = 0;
  TimeNs vision_last_ = 0;
  TimeNs last_hold_ = 0;
  TimeNs last_stop_sent_ = -1'000'000'000'000;
  TimeNs last_cycle_ns_ = 0;
  TimeNs reject_window_ = -1'000'000'000'000;
  int reject_count_ = 0;
  std::pair<idl::ExecMode, idl::ExecMode> mode_refusal_key_{idl::ExecMode::initialization, idl::ExecMode::initialization};
  bool vision_seen_ = false;
  bool vision_tightened_ = false;
  bool init_done_ = false;
  bool init_completed_ = false;
  bool init_failed_ = false;
  bool needs_react_ = false;
  Mailbox<Inbound> inbox_;
  std::vector<platform::Subscription> subs_;  // en dernier : détruits en premier
};

}  // namespace acai::executive
