// Affect, composant de bus (D) : assemble les six étages d'affect_core.hpp.
//
//   - SEUL éditeur des variables affectives (AFF-03) : /affect/state ; aucun autre module n'écrit sur ce topic.
//   - Il n'agit que sur Tick et sur les messages reçus (boîte aux lettres : pas de réentrance, ADR-0009) : rejouable (PLT-10).
//   - Il ne COMMANDE rien (AFF-05, PRN-2) : il publie des modulations de paramètres, des intentions d'expression et des PROPOSITIONS
//     de buts (curiosité, motivations) qui passent par l'arbitre de l'exécutif comme toute autre proposition.
//   - Sources de ses publications : « affect/... » (jamais « executive/ », EXE-09, ADR-0010).
//   - Délestage (PRF-04, étape 5) : sa fréquence baisse quand la charge de cognition est réduite ; il publie son budget (PRF-03).
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "acai/affect/affect_core.hpp"
#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/p3/topics.hpp"
#include "acai/platform/provenance.hpp"

namespace acai::affect {

using executive::Inbound;
using executive::Mailbox;
using executive::Out;

struct AffectSystemConfig {
  AffectConfig affect;
  NeedsConfig needs;
  AppraisalConfig appraisal;
  CuriosityConfig curiosity;
  ExpressionConfig expression;
  bool transparency = false;                  // AFF-09 : mode transparence (par défaut désactivé)
  bool propose_goals = true;                  // curiosité et motivations sous forme de propositions de buts
  std::int64_t publish_period_ms = 1000;      // renouvellement des états même sans changement
  std::int64_t proposal_period_ms = 1000;
  std::int64_t need_pressure_period_ms = 1000;
  std::size_t max_appraisals_per_tick = 8;    // garde-fou de charge : au-delà, les évaluations sont comptées comme perdues
  std::size_t max_targets = 64;
  std::int64_t target_ttl_ms = 10'000;
  std::int32_t surprise_threshold = 400;      // une erreur de prédiction au-delà est évaluée comme un événement
  std::int32_t battery_low_permille = 300;
  std::int32_t resource_budget_millicores = 50;
};

inline std::string validate(const AffectSystemConfig& c) {
  if (auto e = validate(c.affect); !e.empty()) return e;
  if (auto e = validate(c.needs); !e.empty()) return e;
  if (c.publish_period_ms <= 0 || c.proposal_period_ms <= 0 || c.need_pressure_period_ms <= 0) return "périodes non positives";
  if (c.max_appraisals_per_tick == 0 || c.max_targets == 0) return "capacités nulles";
  return {};
}

class AffectSystem {
 public:
  AffectSystem(platform::Bus& bus, const platform::Clock& clock, AffectSystemConfig cfg = AffectSystemConfig{})
      : clock_(clock),
        cfg_(std::move(cfg)),
        dyn_(cfg_.affect),
        needs_(cfg_.needs),
        appraiser_(cfg_.appraisal),
        transparency_(cfg_.transparency),
        appraisal_out_(bus, clock, p3::topics::kSrcAppraisal, p3::topics::kAppraisal),
        state_out_(bus, clock, p3::topics::kSrcAffectState, p3::topics::kAffectState),
        needs_out_(bus, clock, p3::topics::kSrcNeeds, p3::topics::kNeedsState),
        mod_out_(bus, clock, p3::topics::kSrcModulation, p3::topics::kAffectModulation),
        expr_out_(bus, clock, p3::topics::kSrcExpression, p3::topics::kExpression),
        curiosity_out_(bus, clock, p3::topics::kSrcCuriosity, executive::topics::kGoalProposals),
        motivation_out_(bus, clock, p3::topics::kSrcMotivation, executive::topics::kGoalProposals),
        resource_out_(bus, clock, "affect/resources", p3::topics::kResourceReports),
        inbox_([this](Inbound& m) { handle(m); }) {
    const auto post = [this](std::string_view topic, const platform::MessagePtr& m) { inbox_.post(Inbound{std::string(topic), m}); };
    namespace et = executive::topics;
    namespace pt = p3::topics;
    for (const char* t : {et::kTick, et::kWorldEvents, et::kObservations, et::kBattery, et::kSafetyStatus, et::kActionFeedback, et::kGoalState,
                          pt::kSoundEvents, pt::kPredictions, pt::kPredictionErrors, pt::kNeedSamples, pt::kShedDirective}) {
      subs_.push_back(bus.subscribe(t, post));
    }
    explain_prefix_ = bus.register_source(p3::topics::kSrcAffectExplain).value_or(0);
    const std::weak_ptr<int> alive = alive_;
    bus.serve(p3::topics::kAffectExplainService, [this, alive](const platform::MessagePtr& req) -> platform::MessagePtr {
      return alive.lock() ? serve_explain(req) : nullptr;
    });
  }
  AffectSystem(const AffectSystem&) = delete;
  AffectSystem& operator=(const AffectSystem&) = delete;

  // Position du robot (repère map) : fournie par l'estimation d'état (P1) ; par défaut l'origine.
  void set_robot_position_provider(std::function<std::array<double, 2>()> f) { robot_xy_ = std::move(f); }
  void set_transparency(bool on) { transparency_ = on; }

  // --- consultation (thread de traitement)
  std::array<std::int32_t, kVars> values() const { return dyn_.values(); }
  const idl::AffectModulation& modulation() const { return last_mod_; }
  const NeedsModel& needs() const { return needs_; }
  const AffectDynamics& dynamics() const { return dyn_; }
  bool transparency() const { return transparency_; }
  std::uint64_t appraisals() const { return appraisals_; }
  std::uint64_t appraisals_lost() const { return appraisals_lost_; }
  std::uint64_t proposals_sent() const { return proposals_; }
  std::uint64_t decode_errors() const { return decode_errors_; }
  // Entrées lisibles mais absurdes (NaN, infini, position hors du monde plausible) : refusées et comptées, jamais évaluées (AFF-06, PLT-09).
  std::uint64_t invalid_inputs() const { return invalid_inputs_; }
  const platform::ProvenanceGate& gate() const { return gate_; }  // refus de données imaginées (SIM-02)
  std::uint64_t wording_violations() const { return wording_violations_; }
  std::uint64_t skipped_ticks() const { return skipped_; }
  std::uint64_t ticks() const { return tick_seq_; }
  std::int32_t curiosity_bonus_last() const { return last_bonus_; }
  std::int32_t surprise_mean() const { return surprise_ema_; }
  std::size_t inbox_depth() const { return inbox_.depth(); }

 private:
  struct Target {
    std::string label;
    double x = 0.0, y = 0.0;
    std::int32_t uncertainty = 0;
    TimeNs last = 0;
  };

  void handle(Inbound& in) {
    const platform::Message& m = *in.msg;
    if (m.env.source.rfind("affect/", 0) == 0) return;  // jamais sur ses propres sorties
    const std::string& t = in.topic;
    namespace et = executive::topics;
    namespace pt = p3::topics;
    // SIM-02, défense en profondeur : une donnée imaginée (simulation, intuition) n'est jamais évaluée comme un événement réel : sinon
    // une hypothèse « il y a un obstacle » ferait réagir l'affect, donc la prudence, comme si l'obstacle existait.
    if ((t == et::kWorldEvents || t == et::kObservations || t == pt::kSoundEvents || t == pt::kPredictions || t == pt::kPredictionErrors) &&
        gate_.admit(m, t) != platform::AdmitVerdict::admitted) {
      return;
    }
    if (t == et::kTick) on_tick(m);
    else if (t == et::kWorldEvents) on_change(m);
    else if (t == et::kObservations) on_observation(m);
    else if (t == pt::kSoundEvents) on_sound(m);
    else if (t == pt::kPredictions) on_prediction(m);
    else if (t == pt::kPredictionErrors) on_prediction_error(m);
    else if (t == et::kBattery) on_battery(m);
    else if (t == et::kSafetyStatus) on_safety(m);
    else if (t == pt::kNeedSamples) on_need_sample(m);
    else if (t == et::kActionFeedback) on_feedback(m);
    else if (t == et::kGoalState) on_goal(m);
    else if (t == pt::kShedDirective) on_shed(m);
  }

  template <class T>
  std::optional<T> dec(const platform::Message& m) {
    auto v = executive::decode<T>(m);
    if (!v) ++decode_errors_;
    return v;
  }

  AppraisalContext appraisal_ctx() const {
    AppraisalContext c;
    c.robot_xy = robot_xy_();
    c.safety = safety_;
    c.charge_permille = battery_known_ ? charge_ : 1000;
    c.has_goal_target = has_goal_target_;
    c.goal_xy = goal_xy_;
    c.goal_class = goal_class_;
    return c;
  }

  // Étage 1 → 3 : publier l'évaluation et en tirer des impulsions (avec leurs causes).
  void absorb(const idl::AppraisalNote& n, std::uint64_t cause_msg, TimeNs capture_ns) {
    if (appraisals_this_tick_ >= cfg_.max_appraisals_per_tick) {
      ++appraisals_lost_;
      return;
    }
    ++appraisals_this_tick_;
    ++appraisals_;
    appraisal_out_.send(n, capture_ns, {cause_msg});
    const TimeNs now = clock_.now_ns();
    for (const PlannedImpulse& p : impulses_from_appraisal(n)) dyn_.push(p.var, p.amp, p.duration_ms, cause_msg, p.code, now);
  }

  bool refuse(bool plausible) {
    if (!plausible) ++invalid_inputs_;
    return !plausible;
  }

  void on_change(const platform::Message& m) {
    const auto ev = dec<idl::ChangeEvent>(m);
    if (!ev) return;
    if (refuse((!ev->new_position_m || plausible_xyz(*ev->new_position_m)) && (!ev->previous_position_m || plausible_xyz(*ev->previous_position_m)))) return;
    absorb(appraiser_.appraise_change(*ev, m.env.msg_id, appraisal_ctx(), clock_.now_ns()), m.env.msg_id, m.env.capture_time_ns);
  }
  void on_sound(const platform::Message& m) {
    const auto s = dec<idl::SoundEvent>(m);
    if (!s) return;
    absorb(appraiser_.appraise_sound(*s, m.env.msg_id, appraisal_ctx(), clock_.now_ns()), m.env.msg_id, m.env.capture_time_ns);
  }
  void on_prediction(const platform::Message& m) {
    const auto p = dec<idl::PredictionSet>(m);
    if (!p) return;
    for (const auto& pt : p->points) {
      if (refuse(plausible_xyz(pt.position_m))) return;
    }
    appraiser_.on_prediction(*p, clock_.now_ns());
  }
  void on_prediction_error(const platform::Message& m) {
    const auto e = dec<idl::PredictionError>(m);
    if (!e) return;
    if (refuse(plausible_spread(e->predicted_sd_m) && plausible_spread(e->error_m))) return;
    // SIM-05 / AFF-07 : l'erreur observée est réinjectée dans la curiosité (moyenne glissante de la surprise) et dans les états.
    const std::int32_t s = clamp_pm(e->surprise_permille);
    surprise_ema_ = static_cast<std::int32_t>((static_cast<std::int64_t>(surprise_ema_) * 7 + s) / 8);
    if (s >= cfg_.surprise_threshold) absorb(appraiser_.appraise_surprise(*e, m.env.msg_id, appraisal_ctx(), clock_.now_ns()), m.env.msg_id, m.env.capture_time_ns);
  }
  void on_observation(const platform::Message& m) {
    const auto o = dec<idl::Observation>(m);
    if (!o) return;
    if (refuse(plausible_xyz(o->pose.position_m) && plausible_spread(o->pose.covariance_6x6[0]) && plausible_spread(o->pose.covariance_6x6[7]))) return;
    const TimeNs now = clock_.now_ns();
    appraiser_.observe(*o, now);
    if (targets_.find(o->track_id) == targets_.end() && targets_.size() >= cfg_.max_targets) {
      auto oldest = targets_.begin();
      for (auto it = targets_.begin(); it != targets_.end(); ++it) {
        if (it->second.last < oldest->second.last) oldest = it;
      }
      targets_.erase(oldest);
    }
    Target& t = targets_[o->track_id];
    const idl::ClassProb* top = nullptr;
    for (const auto& c : o->class_probs) {
      if (top == nullptr || c.probability > top->probability) top = &c;
    }
    if (top != nullptr) t.label = top->label;
    t.x = o->pose.position_m[0];
    t.y = o->pose.position_m[1];
    const double var = std::max(0.0, (o->pose.covariance_6x6[0] + o->pose.covariance_6x6[7]) / 2.0);
    t.uncertainty = clamp_pm(sat64(std::sqrt(var) * 2000.0));
    t.last = now;
  }
  void on_battery(const platform::Message& m) {
    const auto b = dec<idl::BatteryState>(m);
    if (!b) return;
    const TimeNs now = clock_.now_ns();
    charge_ = std::min<std::int32_t>(b->charge_permille, 1000);  // une charge au-delà de 100 % ne débloque rien de plus
    battery_known_ = true;
    needs_.set_energy(b->charge_permille, now);
    needs_.set_temperature_c(static_cast<double>(b->temperature_c), now);
    refresh_modulation(now, m.env.msg_id);
  }
  void on_safety(const platform::Message& m) {
    const auto s = dec<idl::SafetyStatus>(m);
    if (!s) return;
    safety_ = s->state;
    refresh_modulation(clock_.now_ns(), m.env.msg_id);
  }
  void on_need_sample(const platform::Message& m) {
    const auto s = dec<idl::NeedSample>(m);
    if (!s) return;
    needs_.set_level(s->need, s->level_permille, clock_.now_ns());
    refresh_modulation(clock_.now_ns(), m.env.msg_id);
  }
  void on_feedback(const platform::Message& m) {
    const auto f = dec<idl::ActionFeedback>(m);
    if (!f) return;
    const TimeNs now = clock_.now_ns();
    const std::uint64_t id = m.env.msg_id;
    if (f->status == idl::ActionStatus::failed || f->status == idl::ActionStatus::rejected) {
      last_failure_ns_ = now;
      dyn_.push(idl::AffectVar::frustration, 300, 5000, id, "action:failed", now);
      dyn_.push(idl::AffectVar::confidence, -150, 4000, id, "action:failed", now);
      dyn_.push(idl::AffectVar::valence, -150, 4000, id, "action:failed", now);
    } else if (f->status == idl::ActionStatus::succeeded) {
      dyn_.push(idl::AffectVar::confidence, 150, 4000, id, "action:succeeded", now);
      dyn_.push(idl::AffectVar::valence, 150, 4000, id, "action:succeeded", now);
      dyn_.push(idl::AffectVar::frustration, -200, 4000, id, "action:succeeded", now);
    }
  }
  void on_goal(const platform::Message& m) {
    const auto g = dec<idl::GoalState>(m);
    if (!g) return;
    if (g->status == idl::GoalStatus::active) {
      // Une destination absurde est ignorée (comptée) : le but reste connu mais sans cible, donc sans effet de proximité.
      has_goal_target_ = g->target.has_value() && !refuse(plausible_coord(g->target->x_m) && plausible_coord(g->target->y_m));
      if (has_goal_target_) goal_xy_ = {g->target->x_m, g->target->y_m};
      goal_class_ = static_cast<std::uint8_t>(g->goal_class);
      goal_id_ = g->goal_id;
    } else if (g->goal_id == goal_id_) {
      has_goal_target_ = false;
      goal_id_ = 0;
    }
  }
  void on_shed(const platform::Message& m) {
    const auto d = dec<idl::ShedDirective>(m);
    if (!d) return;
    std::int32_t allowed = 1000;
    for (const auto& a : d->actions) {
      if (a.cls == idl::LoadClass::cognition_core) allowed = std::clamp(a.allowed_permille, 0, 1000);
    }
    divisor_ = allowed >= 1000 ? 1 : (allowed >= 500 ? 2 : 4);  // fréquence de la cognition : 10 Hz, 5 Hz, 2,5 Hz (PRF-04, étape 5)
  }

  void on_tick(const platform::Message& m) {
    const TimeNs now = clock_.now_ns();
    ++tick_seq_;
    pending_dt_ms_ += last_tick_ns_ < 0 ? 100 : std::clamp<std::int64_t>((now - last_tick_ns_) / kMs, 1, 1000);
    last_tick_ns_ = now;
    if (divisor_ > 1 && tick_seq_ % static_cast<std::uint64_t>(divisor_) != 0) {
      ++skipped_;
      report_resources(now, 40);
      return;
    }
    const std::int64_t dt = pending_dt_ms_;
    pending_dt_ms_ = 0;
    needs_.expire(now);
    // besoins → pression durable sur les états (AFF-04) : une fois par période
    if (now - last_pressure_ns_ >= cfg_.need_pressure_period_ms * kMs) {
      last_pressure_ns_ = now;
      for (const idl::NeedStatus& s : needs_.status()) {
        if (s.band == idl::NeedBand::comfortable) continue;
        const std::string code = std::string("need:") + need_name_fr(s.need) + (s.band == idl::NeedBand::critical ? ":critical" : ":low");
        dyn_.push(idl::AffectVar::valence, -static_cast<std::int64_t>(s.urgency_permille) * 3 / 10, 1500, 0, code, now, false);
        dyn_.push(idl::AffectVar::caution, static_cast<std::int64_t>(s.urgency_permille) * 3 / 10, 1500, 0, code, now, false);
      }
    }
    RegContext rc;
    rc.safety = safety_;
    rc.recent_failure = last_failure_ns_ >= 0 && now - last_failure_ns_ <= 1000 * kMs;
    dyn_.step(dt, rc);
    publish(now, m.env.msg_id);
    if (cfg_.propose_goals && now - last_proposal_ns_ >= cfg_.proposal_period_ms * kMs) {
      last_proposal_ns_ = now;
      propose(now, m.env.msg_id);
    }
    report_resources(now, 300 + 20 * static_cast<std::int64_t>(dyn_.impulse_count()) + 10 * static_cast<std::int64_t>(targets_.size()) +
                              80 * static_cast<std::int64_t>(appraisals_this_tick_));
    appraisals_this_tick_ = 0;
  }

  InfluenceContext influence_ctx() const {
    InfluenceContext c;
    c.safety = safety_;
    c.charge_permille = charge_;
    c.battery_known = battery_known_;
    c.battery_low_permille = cfg_.battery_low_permille;
    for (const auto& s : needs_.status()) c.max_urgency = std::max(c.max_urgency, s.urgency_permille);
    return c;
  }

  void publish_modulation(const std::array<std::int32_t, kVars>& vals, TimeNs now, std::uint64_t cause, bool periodic) {
    const idl::AffectModulation mod = modulate(vals, influence_ctx(), cfg_.affect, mod_version_ + 1);
    idl::AffectModulation cmp = mod;
    cmp.version = last_mod_.version;
    if (cmp != last_mod_ || periodic) {
      last_mod_ = mod;
      last_mod_.version = ++mod_version_;
      mod_out_.send(last_mod_, now, {cause});
    }
  }

  // AFF-06 : un contexte qui se resserre (sécurité qui se dégrade, batterie qui baisse, besoin qui devient urgent) est répercuté TOUT DE
  // SUITE, sans attendre le tick suivant. Sous délestage la cognition tourne à 2,5 Hz : une modulation calculée dans l'ancien contexte
  // resterait sinon en vigueur chez les consommateurs jusqu'à 400 ms, donc encore « audacieuse » alors que la sécurité n'est plus nominale.
  // Rien n'est publié tant que le premier tick n'a pas eu lieu (le premier tick publie dans le bon contexte) ni si rien ne change.
  void refresh_modulation(TimeNs now, std::uint64_t cause) {
    if (mod_version_ == 0) return;
    publish_modulation(dyn_.values(), now, cause, false);
  }

  void publish(TimeNs now, std::uint64_t cause) {
    const auto vals = dyn_.values();
    const bool periodic = now - last_publish_ns_ >= cfg_.publish_period_ms * kMs;
    bool changed = false;
    for (std::size_t i = 0; i < kVars; ++i) changed = changed || vals[i] != last_vals_[i];
    if (changed || periodic) {
      idl::AffectState s;
      for (std::size_t i = 0; i < kVars; ++i) s.values.push_back({static_cast<idl::AffectVar>(i), vals[i], cfg_.affect.var[i].baseline});
      s.updated_ns = now;
      const auto& causes = dyn_.causes();
      for (std::size_t i = causes.size() > 8 ? causes.size() - 8 : 0; i < causes.size(); ++i) {
        if (causes[i].cause_msg_id != 0) s.recent_causes.push_back(causes[i].cause_msg_id);
      }
      s.version = ++state_version_;
      state_out_.send(s, now, {cause});
      last_vals_ = vals;
    }
    publish_modulation(vals, now, cause, periodic);
    const idl::NeedsState ns = needs_.snapshot(needs_version_ + 1);
    if (!(ns.needs == last_needs_.needs && ns.motivations == last_needs_.motivations) || periodic) {
      last_needs_ = ns;
      last_needs_.version = ++needs_version_;
      needs_out_.send(last_needs_, now, {cause});
    }
    if (cfg_.expression.enabled) {
      const idl::ExpressionIntent e = express(vals, cfg_.expression);
      const bool tone_changed = e.tone != last_expr_.tone || (e.intensity_permille - last_expr_.intensity_permille) * (e.intensity_permille - last_expr_.intensity_permille) >= 100 * 100;
      if (tone_changed || periodic) {
        last_expr_ = e;
        expr_out_.send(e, now, {cause});
      }
    }
    if (periodic) last_publish_ns_ = now;
  }

  // AFF-07 : la curiosité (valeur d'information attendue) s'ajoute à l'utilité d'un but d'exploration proposé à l'arbitre.
  void propose(TimeNs now, std::uint64_t cause) {
    std::erase_if(targets_, [&](const auto& kv) { return now - kv.second.last > cfg_.target_ttl_ms * kMs; });
    std::int32_t best_eiv = -1;
    std::uint64_t best_id = 0;
    for (const auto& [id, t] : targets_) {
      const std::int32_t social = [&] {
        const auto it = cfg_.appraisal.social.find(t.label);
        return it == cfg_.appraisal.social.end() ? 0 : it->second;
      }();
      const std::int32_t eiv = expected_information_value(t.uncertainty, 300 + social / 2, surprise_ema_, cfg_.curiosity);
      if (eiv > best_eiv) {
        best_eiv = eiv;
        best_id = id;
      }
    }
    last_bonus_ = 0;
    if (best_eiv >= 0 && last_mod_.exploration_permille > 0) {
      last_bonus_ = curiosity_bonus(best_eiv, cfg_.curiosity, safety_, charge_, battery_known_);
      if (last_bonus_ > 0) {
        const Target& t = targets_.at(best_id);
        const std::array<double, 2> r = robot_xy_();
        double dx = r[0] - t.x, dy = r[1] - t.y;
        const double d = std::sqrt(dx * dx + dy * dy);
        idl::PlanarPose pose{r[0], r[1], 0.0};
        if (d > 1.5) {  // distance d'observation : 1,5 m de l'entité, du côté du robot
          pose.x_m = t.x + dx / d * 1.5;
          pose.y_m = t.y + dy / d * 1.5;
        }
        idl::GoalProposal g;
        g.goal_id = (0xAFULL << 32) | 1ULL;
        g.goal_class = idl::GoalClass::exploration;
        g.kind = "explore";
        g.utility_permille = clamp_pm(static_cast<std::int64_t>(cfg_.curiosity.base_utility) + last_bonus_);
        g.target = pose;
        g.origin = idl::GoalOrigin::internal;
        g.proposer = p3::topics::kSrcCuriosity;
        g.deadline_ns = now + 10'000 * kMs;
        g.reason = "curiosity:eiv=" + std::to_string(best_eiv) + ";bonus=" + std::to_string(last_bonus_) + ";cap=" +
                   std::to_string(curiosity_cap(cfg_.curiosity, safety_, charge_, battery_known_)) + ";target=" + std::to_string(best_id);
        curiosity_out_.send(g, now, {cause});
        ++proposals_;
      }
    }
    for (const idl::NeedStatus& s : needs_.status()) {  // motivations : usure, connectivité, maintenance (l'énergie et la température restent à l'exécutif)
      if (ix(s.need) < 2 || s.band == idl::NeedBand::comfortable) continue;
      idl::GoalProposal g;
      g.goal_id = (0xAEULL << 32) | (static_cast<std::uint64_t>(ix(s.need)) + 1);
      g.goal_class = idl::GoalClass::maintenance;
      g.kind = goal_kind_for(s.need);
      g.utility_permille = clamp_pm(300 + s.urgency_permille / 2);
      g.origin = idl::GoalOrigin::internal;
      g.proposer = p3::topics::kSrcMotivation;
      g.deadline_ns = now + 10'000 * kMs;
      g.reason = std::string("need:") + need_name_fr(s.need) + (s.band == idl::NeedBand::critical ? ":critical" : ":low") + ";urgency=" + std::to_string(s.urgency_permille);
      motivation_out_.send(g, now, {cause});
      ++proposals_;
    }
  }

  void report_resources(TimeNs now, std::int64_t cost_units) {
    idl::ResourceReport r;
    r.component = "affect";
    r.cls = idl::LoadClass::cognition_core;
    r.used_millicores = static_cast<std::int32_t>(std::min<std::int64_t>(cost_units / 100, 100'000));  // 100 000 unités par tick = 1000 millicœurs
    r.budget_millicores = cfg_.resource_budget_millicores;
    r.backlog_ms = static_cast<std::int32_t>(inbox_.depth());
    r.tick_seq = tick_seq_;
    resource_out_.send(r, now);
  }

  platform::MessagePtr serve_explain(const platform::MessagePtr& req) {
    const TimeNs now = clock_.now_ns();
    const auto r = executive::decode<idl::AffectExplainRequest>(*req);
    idl::AffectExplainReply rep = explain(transparency_, dyn_.values(), cfg_.affect, dyn_.causes(), needs_.status(), r.has_value() && r->include_needs);
    if (!r) rep.text = "Question illisible. " + rep.text;
    if (has_experiential_claim(rep.text)) {  // garde-fou AFF-09 : ne doit jamais arriver ; si c'est le cas, on le compte et on se tait
      ++wording_violations_;
      rep.text = "Formulation refusée par le garde-fou de transparence fonctionnelle.";
    }
    auto m = std::make_shared<platform::Message>();  // la réponse n'est PAS diffusée : le flux rejouable reste inchangé
    m->env.schema = idl::schema_id_of<idl::AffectExplainReply>();
    m->env.msg_id = (static_cast<std::uint64_t>(explain_prefix_) << 32) | ++explain_counter_;
    m->env.source = p3::topics::kSrcAffectExplain;
    m->env.capture_time_ns = now;
    m->env.publish_time_ns = now;
    m->env.frame_id = "map";
    m->env.provenance = idl::Provenance::inferred;
    m->env.qos = idl::SchemaTraits<idl::AffectExplainReply>::qos;
    m->payload = idl::to_bytes(rep);
    return m;
  }

  const platform::Clock& clock_;
  AffectSystemConfig cfg_;
  AffectDynamics dyn_;
  NeedsModel needs_;
  Appraiser appraiser_;
  bool transparency_ = false;
  Out<idl::AppraisalNote> appraisal_out_;
  Out<idl::AffectState> state_out_;
  Out<idl::NeedsState> needs_out_;
  Out<idl::AffectModulation> mod_out_;
  Out<idl::ExpressionIntent> expr_out_;
  Out<idl::GoalProposal> curiosity_out_;
  Out<idl::GoalProposal> motivation_out_;
  Out<idl::ResourceReport> resource_out_;

  std::function<std::array<double, 2>()> robot_xy_ = [] { return std::array<double, 2>{0.0, 0.0}; };
  idl::SafetyState safety_ = idl::SafetyState::nominal;
  std::int32_t charge_ = 1000;
  bool battery_known_ = false;
  bool has_goal_target_ = false;
  std::array<double, 2> goal_xy_{0.0, 0.0};
  std::uint8_t goal_class_ = 6;
  std::uint64_t goal_id_ = 0;
  std::map<std::uint64_t, Target> targets_;
  std::int32_t surprise_ema_ = 0;
  std::int32_t divisor_ = 1;

  std::uint64_t tick_seq_ = 0, appraisals_ = 0, appraisals_lost_ = 0, proposals_ = 0, decode_errors_ = 0, invalid_inputs_ = 0, wording_violations_ = 0, skipped_ = 0;
  platform::ProvenanceGate gate_{platform::AdmitTarget::observed_state};
  std::size_t appraisals_this_tick_ = 0;
  std::int64_t pending_dt_ms_ = 0;
  TimeNs last_tick_ns_ = -1, last_pressure_ns_ = -1'000'000'000'000, last_proposal_ns_ = -1'000'000'000'000, last_publish_ns_ = -1'000'000'000'000;
  TimeNs last_failure_ns_ = -1;
  std::array<std::int32_t, kVars> last_vals_{{-1, -1, -1, -1, -1, -1, -1}};
  idl::AffectModulation last_mod_;
  idl::NeedsState last_needs_;
  idl::ExpressionIntent last_expr_;
  std::uint64_t state_version_ = 0, mod_version_ = 0, needs_version_ = 0;
  std::int32_t last_bonus_ = 0;
  std::uint32_t explain_prefix_ = 0;
  std::uint32_t explain_counter_ = 0;
  std::shared_ptr<int> alive_ = std::make_shared<int>(0);
  Mailbox<Inbound> inbox_;
  std::vector<platform::Subscription> subs_;
};

}  // namespace acai::affect
