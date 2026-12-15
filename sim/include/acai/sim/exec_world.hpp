// Monde simulé de P2 : batterie, superviseur de sécurité, perception (santé, observations), locomotion, humain ; et un banc
// (ExecRig) qui assemble exécutif + attention + modèle de soi sur un bus mémoire piloté par une horloge simulée.
//
// Règle de rejeu (PLT-10) : aucun composant simulé ne publie DEPUIS un gestionnaire de message. Ils notent ce qu'ils reçoivent et
// répondent dans leur `step()`, appelé par le banc hors du bus : l'ordre des entrées enregistrées est donc exactement celui que
// le rejeu reproduira, et l'exécutif régénère octet pour octet ses propres sorties.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "acai/attention/attention.hpp"
#include "acai/executive/executive.hpp"
#include "acai/platform/bus.hpp"
#include "acai/platform/clock.hpp"
#include "acai/platform/log.hpp"
#include "acai/platform/recorder.hpp"
#include "acai/self/self_model.hpp"

namespace acai::sim {

using platform::TimeNs;
namespace topics = executive::topics;

struct CmdRecord {
  std::string source;
  idl::LocoCmdKind kind = idl::LocoCmdKind::stop;
  bool accepted = false;
  TimeNs time = 0;
};

// Locomotion simulée : accepte des actions annulables (navigation en ligne droite, arrimage, maintien) et des commandes ; refuse
// tout ce qui ne vient pas d'une source « executive/... » (EXE-09). Ne publie que dans step().
class SimLocomotion {
 public:
  SimLocomotion(platform::Bus& bus, const platform::Clock& clock)
      : clock_(clock),
        fb_(bus, clock, "sim/loco_feedback", topics::kActionFeedback),
        ack_(bus, clock, "sim/loco_acks", topics::kCommandAcks) {
    subs_.push_back(bus.subscribe(topics::kActionRequests, [this](std::string_view, const platform::MessagePtr& m) { on_request(*m); }));
    subs_.push_back(bus.subscribe(topics::kActionCancel, [this](std::string_view, const platform::MessagePtr& m) { on_cancel(*m); }));
    subs_.push_back(bus.subscribe(topics::kLocoCommands, [this](std::string_view, const platform::MessagePtr& m) { on_command(*m); }));
  }

  void step(TimeNs now, TimeNs dt_ns) {
    flush_now(now);
    if (!has_active_) return;
    if (power_cut_) {
      finish(idl::ActionStatus::failed, "power_cut");
      flush_now(now);
      return;
    }
    const double dt_s = static_cast<double>(dt_ns) / 1e9;
    if (active_.kind == idl::ActionKind::navigate_to) {
      const double dx = active_.tx - x_;
      const double dy = active_.ty - y_;
      const double dist = std::sqrt(dx * dx + dy * dy);
      const double step_m = std::min<double>(active_.speed, kMaxSpeed) * dt_s;
      if (step_m <= 0.0) {
        finish(idl::ActionStatus::failed, "speed_zero");
      } else if (dist <= step_m) {
        x_ = active_.tx;
        y_ = active_.ty;
        finish(idl::ActionStatus::succeeded, "arrived");
      } else {
        x_ += dx / dist * step_m;
        y_ += dy / dist * step_m;
        if (now >= next_feedback_) {
          next_feedback_ = now + 100'000'000;
          const double total = std::max(active_.total, 1e-9);
          fb_queue_.push_back({active_.id, idl::ActionStatus::running, static_cast<std::uint16_t>(std::clamp(1000.0 * (1.0 - dist / total), 0.0, 1000.0)),
                               static_cast<float>(dist), "navigating"});
        }
      }
    } else if (active_.kind == idl::ActionKind::dock) {
      active_.remaining_ns -= dt_ns;
      if (active_.remaining_ns <= 0) {
        docked_ = true;
        finish(idl::ActionStatus::succeeded, "docked");
      }
    }
    flush_now(now);
  }

  // --- injection de défauts et état observable
  void set_silent(bool v) { silent_ = v; }                 // ne répond plus à rien (pas d'accusé, pas de retour)
  void set_ack_drop(bool v) { ack_drop_ = v; }             // n'accuse plus les commandes
  void fail_next(const std::string& note) { fail_note_ = note; fail_next_ = true; }
  void set_power_cut(bool v) { power_cut_ = v; }
  void set_position(double x, double y) { x_ = x; y_ = y; }
  void set_docked(bool v) { docked_ = v; }
  double x() const { return x_; }
  double y() const { return y_; }
  bool docked() const { return docked_; }
  bool moving() const { return has_active_ && active_.kind == idl::ActionKind::navigate_to; }
  bool has_active() const { return has_active_; }
  std::uint64_t active_id() const { return has_active_ ? active_.id : 0; }
  std::uint64_t unauthorized() const { return unauthorized_; }
  const std::vector<CmdRecord>& commands() const { return commands_; }
  std::uint64_t requests_seen() const { return requests_seen_; }
  std::uint64_t cancels_seen() const { return cancels_seen_; }

 private:
  static constexpr double kMaxSpeed = 1.0;
  struct Active {
    std::uint64_t id = 0;
    idl::ActionKind kind = idl::ActionKind::hold;
    double tx = 0.0;
    double ty = 0.0;
    float speed = 0.0F;
    double total = 0.0;
    TimeNs remaining_ns = 0;
  };

  static bool authorized(const platform::Message& m) { return m.env.source.rfind(topics::kSrcPrefixExecutive, 0) == 0; }
  // Les gestionnaires du bus (déclenchés par nos propres publications) alimentent ces files : on les vide dans une copie locale.
  void flush_now(TimeNs now) {
    for (int guard = 0; guard < 8 && (!fb_queue_.empty() || !ack_queue_.empty()); ++guard) {
      std::vector<idl::ActionFeedback> fbs;
      fbs.swap(fb_queue_);
      std::vector<idl::CommandAck> acks;
      acks.swap(ack_queue_);
      for (const auto& f : fbs) fb_.send(f, now, {}, 0, idl::Provenance::observed);
      for (const auto& a : acks) ack_.send(a, now, {}, 0, idl::Provenance::observed);
    }
  }
  void finish(idl::ActionStatus st, const char* note) {
    fb_queue_.push_back({active_.id, st, st == idl::ActionStatus::succeeded ? std::uint16_t{1000} : std::uint16_t{0}, 0.0F, note});
    has_active_ = false;
  }

  void on_request(const platform::Message& m) {
    const auto r = executive::decode<idl::ActionRequest>(m);
    if (!r) return;
    ++requests_seen_;
    if (!authorized(m)) {
      ++unauthorized_;
      fb_queue_.push_back({r->action_id, idl::ActionStatus::rejected, 0, 0.0F, "unauthorized_source"});
      return;
    }
    if (silent_) return;
    if (power_cut_) {
      fb_queue_.push_back({r->action_id, idl::ActionStatus::rejected, 0, 0.0F, "power_cut"});
      return;
    }
    if (fail_next_) {
      fail_next_ = false;
      fb_queue_.push_back({r->action_id, idl::ActionStatus::accepted, 0, 0.0F, ""});
      fb_queue_.push_back({r->action_id, idl::ActionStatus::failed, 0, 0.0F, fail_note_});
      return;
    }
    if (has_active_) fb_queue_.push_back({active_.id, idl::ActionStatus::canceled, 0, 0.0F, "replaced"});
    has_active_ = false;
    active_ = Active{};
    active_.id = r->action_id;
    active_.kind = r->action;
    fb_queue_.push_back({r->action_id, idl::ActionStatus::accepted, 0, 0.0F, ""});
    switch (r->action) {
      case idl::ActionKind::navigate_to:
        if (!r->target) {
          fb_queue_.push_back({r->action_id, idl::ActionStatus::failed, 0, 0.0F, "no_target"});
          return;
        }
        active_.tx = r->target->x_m;
        active_.ty = r->target->y_m;
        active_.speed = r->max_speed_mps;
        active_.total = std::sqrt((active_.tx - x_) * (active_.tx - x_) + (active_.ty - y_) * (active_.ty - y_));
        docked_ = false;
        has_active_ = true;
        break;
      case idl::ActionKind::dock:
        active_.remaining_ns = 1'000'000'000;
        has_active_ = true;
        break;
      default:
        fb_queue_.push_back({r->action_id, idl::ActionStatus::succeeded, 1000, 0.0F, "done"});
        break;
    }
  }

  void on_cancel(const platform::Message& m) {
    const auto c = executive::decode<idl::ActionCancel>(m);
    if (!c) return;
    ++cancels_seen_;
    if (!authorized(m) || silent_) return;
    if (has_active_ && active_.id == c->action_id) {
      fb_queue_.push_back({active_.id, idl::ActionStatus::canceled, 0, 0.0F, c->reason});
      has_active_ = false;
    }
  }

  void on_command(const platform::Message& m) {
    const auto c = executive::decode<idl::LocomotionCommand>(m);
    if (!c) return;
    const bool ok = authorized(m);
    commands_.push_back({m.env.source, c->command, ok && !silent_, clock_.now_ns()});
    if (silent_ || ack_drop_) return;
    if (!ok) {
      ++unauthorized_;
      ack_queue_.push_back({c->command_id, false, "unauthorized_source"});
      return;
    }
    if (c->command == idl::LocoCmdKind::stop && has_active_) {
      fb_queue_.push_back({active_.id, idl::ActionStatus::canceled, 0, 0.0F, "stop_command"});
      has_active_ = false;
    }
    ack_queue_.push_back({c->command_id, true, ""});
  }

  const platform::Clock& clock_;
  executive::Out<idl::ActionFeedback> fb_;
  executive::Out<idl::CommandAck> ack_;
  std::vector<idl::ActionFeedback> fb_queue_;
  std::vector<idl::CommandAck> ack_queue_;
  Active active_;
  bool has_active_ = false;
  double x_ = 0.0;
  double y_ = 0.0;
  bool docked_ = false;
  bool silent_ = false;
  bool ack_drop_ = false;
  bool fail_next_ = false;
  bool power_cut_ = false;
  std::string fail_note_;
  TimeNs next_feedback_ = 0;
  std::uint64_t unauthorized_ = 0;
  std::uint64_t requests_seen_ = 0;
  std::uint64_t cancels_seen_ = 0;
  std::vector<CmdRecord> commands_;
  std::vector<platform::Subscription> subs_;
};

class SimBattery {
 public:
  SimBattery(platform::Bus& bus, const platform::Clock& clock, const SimLocomotion& loco) : loco_(loco), out_(bus, clock, "sim/battery", topics::kBattery) {}

  void set_charge(std::int32_t permille) { charge_micro_ = static_cast<std::int64_t>(std::clamp(permille, 0, 1000)) * 1'000'000; }
  void set_drain_moving(std::int32_t permille_per_s) { drain_moving_ = permille_per_s; }
  void set_charge_rate(std::int32_t permille_per_s) { charge_rate_ = permille_per_s; }
  void set_temperature(float c) { temp_c_ = c; }
  void set_capture_delay(TimeNs ns) { capture_delay_ = ns; }
  void set_silent(bool v) { silent_ = v; }
  std::int32_t charge() const { return static_cast<std::int32_t>(charge_micro_ / 1'000'000); }

  void step(TimeNs now, TimeNs dt_ns) {
    const bool docked = loco_.docked();
    std::int64_t rate_micro = 0;  // micro-permille par seconde, signé
    if (docked && charge() < 1000) rate_micro = static_cast<std::int64_t>(charge_rate_) * 1'000'000;
    else if (loco_.moving()) rate_micro = -static_cast<std::int64_t>(drain_moving_) * 1'000'000;
    charge_micro_ = std::clamp<std::int64_t>(charge_micro_ + rate_micro * dt_ns / 1'000'000'000, 0, 1'000'000'000);
    if (silent_ || now % period_ != 0) return;
    idl::BatteryState b;
    b.charge_permille = static_cast<std::uint16_t>(charge());
    b.voltage_v = 11.0F + static_cast<float>(charge()) / 250.0F;
    b.current_a = rate_micro > 0 ? -3.0F : (loco_.moving() ? 4.0F : 0.5F);
    b.temperature_c = temp_c_;
    b.charging = docked && charge() < 1000;
    b.docked = docked;
    out_.send(b, now - capture_delay_, {}, 0, idl::Provenance::observed, "base_link");
  }

 private:
  const SimLocomotion& loco_;
  executive::Out<idl::BatteryState> out_;
  std::int64_t charge_micro_ = 1'000'000'000;
  std::int32_t drain_moving_ = 2;
  std::int32_t charge_rate_ = 10;
  float temp_c_ = 30.0F;
  TimeNs capture_delay_ = 20'000'000;
  TimeNs period_ = 100'000'000;
  bool silent_ = false;
};

// Superviseur A3 simulé : ne fait que resserrer sur demande (PRN-2) et remonte d'un cran sur demande, avec un délai.
class SimSafety {
 public:
  SimSafety(platform::Bus& bus, const platform::Clock& clock)
      : out_(bus, clock, "sim/safety", topics::kSafetyStatus) {
    sub_ = bus.subscribe(topics::kSafetyRequests, [this](std::string_view, const platform::MessagePtr& m) {
      if (const auto r = executive::decode<idl::SafetyRequest>(*m)) queue_.push_back({*r, m->env.publish_time_ns});
    });
  }
  void set(idl::SafetyState s, TimeNs now) {
    state_ = s;
    publish(now);
  }
  idl::SafetyState state() const { return state_; }
  void set_auto_recover(bool v) { auto_recover_ = v; }
  void set_silent(bool v) { silent_ = v; }
  std::uint64_t requests_seen() const { return seen_; }
  std::vector<idl::SafetyRequest> requests() const {
    std::vector<idl::SafetyRequest> v;
    for (const auto& r : all_) v.push_back(r);
    return v;
  }

  void step(TimeNs now) {
    std::vector<std::pair<idl::SafetyRequest, TimeNs>> pending;
    pending.swap(queue_);  // publish() peut déclencher de nouvelles demandes : on ne parcourt pas la file vivante
    for (const auto& [r, t] : pending) {
      ++seen_;
      all_.push_back(r);
      if (r.request == idl::SafetyRequestKind::tighten) {
        if (r.state > state_) {
          state_ = r.state;
          publish(now);
        }
      } else if (auto_recover_ && state_ != idl::SafetyState::nominal) {
        recover_at_ = now + 2'000'000'000;
      }
    }
    if (recover_at_ != 0 && now >= recover_at_ && state_ != idl::SafetyState::nominal) {
      state_ = static_cast<idl::SafetyState>(static_cast<std::uint8_t>(state_) - 1);
      recover_at_ = state_ != idl::SafetyState::nominal ? now + 2'000'000'000 : 0;
      publish(now);
    }
    if (!silent_ && now % 100'000'000 == 0 && now != last_pub_) publish(now);
  }

 private:
  void publish(TimeNs now) {
    last_pub_ = now;
    if (silent_) return;
    idl::SafetyStatus s;
    s.state = state_;
    s.estop_proven = true;
    s.power_enabled = state_ != idl::SafetyState::protective_stop;
    out_.send(s, now, {}, 0, idl::Provenance::observed, "base_link");
  }
  executive::Out<idl::SafetyStatus> out_;
  platform::Subscription sub_;
  std::vector<std::pair<idl::SafetyRequest, TimeNs>> queue_;
  std::vector<idl::SafetyRequest> all_;
  idl::SafetyState state_ = idl::SafetyState::nominal;
  bool auto_recover_ = false;
  bool silent_ = false;
  TimeNs recover_at_ = 0;
  TimeNs last_pub_ = -1;
  std::uint64_t seen_ = 0;
};

// Perception simulée : santé du module « perception/camera » et observations scénarisées.
class SimPerception {
 public:
  SimPerception(platform::Bus& bus, const platform::Clock& clock)
      : health_(bus, clock, "sim/perception_health", topics::kHealth),
        obs_(bus, clock, "sim/camera", topics::kObservations),
        events_(bus, clock, "sim/world_events", topics::kWorldEvents) {}

  void fail() { state_ = idl::HealthState::failed; }
  void restore() { state_ = idl::HealthState::ok; }
  void set_silent(bool v) { silent_ = v; }

  void step(TimeNs now) {
    if (silent_ || now % 500'000'000 != 0) return;
    idl::ModuleHealth h;
    h.module_name = "perception/camera";
    h.state = state_;
    h.cycle_time_ns = 33'000'000;
    health_.send(h, now, {}, 0, idl::Provenance::observed);
  }
  // Une observation, suivie de l'événement de changement correspondant (apparition ou déplacement).
  void observe(TimeNs now, std::uint64_t track, const std::string& label, double x, double y, double sd_m, idl::ChangeKind kind, bool with_event = true) {
    idl::Observation o;
    o.track_id = track;
    o.class_probs = {{label, 0.9F}};
    o.pose.position_m = {x, y, 0.0};
    o.pose.orientation_xyzw = {0.0, 0.0, 0.0, 1.0};
    o.pose.covariance_6x6[0] = sd_m * sd_m;
    o.pose.covariance_6x6[7] = sd_m * sd_m;
    o.pose.covariance_6x6[14] = sd_m * sd_m;
    o.source_sensors = {"camera_link"};
    o.quality = 0.9F;
    const platform::MessagePtr om = obs_.send(o, now, {}, 0, idl::Provenance::observed);
    if (with_event) {
      idl::ChangeEvent e;
      e.kind = kind;
      e.track_id = track;
      e.new_position_m = std::array<double, 3>{x, y, 0.0};
      events_.send(e, now, {om->env.msg_id}, 0, idl::Provenance::inferred);
    }
  }

 private:
  executive::Out<idl::ModuleHealth> health_;
  executive::Out<idl::Observation> obs_;
  executive::Out<idl::ChangeEvent> events_;
  idl::HealthState state_ = idl::HealthState::ok;
  bool silent_ = false;
};

struct RigConfig {
  TimeNs step_ns = 10'000'000;   // 10 ms
  TimeNs tick_ns = 100'000'000;  // Tick de l'ordonnanceur : 10 Hz
  std::string log_path;          // enregistrement ACAILOG ; vide : aucun
  bool with_attention = true;
  bool with_self = true;
};

// Collecte de tous les messages du bus pour les tests (le Recorder fait la même chose, vers un fichier).
class Probe {
 public:
  struct Item {
    std::string topic;
    platform::MessagePtr msg;
  };
  explicit Probe(platform::Bus& bus) : sub_(bus.subscribe("*", [this](std::string_view t, const platform::MessagePtr& m) { items_.push_back({std::string(t), m}); })) {}
  const std::vector<Item>& items() const { return items_; }
  template <class T>
  std::vector<T> all(const char* topic) const {
    std::vector<T> out;
    for (const Item& i : items_) {
      if (i.topic == topic) {
        if (auto v = executive::decode<T>(*i.msg)) out.push_back(std::move(*v));
      }
    }
    return out;
  }
  std::vector<platform::MessagePtr> messages(const char* topic) const {
    std::vector<platform::MessagePtr> out;
    for (const Item& i : items_) {
      if (i.topic == topic) out.push_back(i.msg);
    }
    return out;
  }
  std::size_t count(const char* topic) const { return messages(topic).size(); }
  void clear() { items_.clear(); }

 private:
  std::vector<Item> items_;
  platform::Subscription sub_;
};

class ExecRig {
 public:
  explicit ExecRig(RigConfig cfg = RigConfig{}, executive::ExecConfig ecfg = executive::ExecConfig{}, executive::ExecOptions eopt = executive::ExecOptions{})
      : cfg_(cfg),
        log_(cfg_.log_path.empty() ? nullptr : std::make_unique<platform::LogWriter>(cfg_.log_path)),
        recorder_(log_ ? std::make_unique<platform::Recorder>(bus, *log_) : nullptr),
        probe(bus),
        loco(bus, clock),
        battery(bus, clock, loco),
        safety(bus, clock),
        perception(bus, clock),
        exec(bus, clock, std::move(ecfg), std::move(eopt)),
        ticks_(bus, clock, "sched/tick", topics::kTick),
        proposals_(bus, clock, "sim/proposer", topics::kGoalProposals),
        orders_(bus, clock, "sim/human", topics::kHumanOrders) {
    if (cfg_.with_attention) attn_ = std::make_unique<attention::AttentionManager>(bus, clock);
    if (cfg_.with_self) self_ = std::make_unique<self::SelfModel>(bus, clock);
  }

  void step() {
    clock.advance_ns(cfg_.step_ns);
    const TimeNs now = clock.now_ns();
    loco.step(now, cfg_.step_ns);
    battery.step(now, cfg_.step_ns);
    safety.step(now);
    perception.step(now);
    if (now % cfg_.tick_ns == 0) {
      idl::Tick t;
      t.sequence = ++tick_seq_;
      t.period_ns = cfg_.tick_ns;
      platform::PublishMeta meta;
      meta.capture_ns = now;
      ticks_.publish(t, meta);
    }
  }
  void run_for(TimeNs d) {
    const TimeNs end = clock.now_ns() + d;
    while (clock.now_ns() < end) step();
  }
  template <class Pred>
  bool run_until(Pred pred, TimeNs max_d) {
    const TimeNs end = clock.now_ns() + max_d;
    while (clock.now_ns() < end) {
      if (pred()) return true;
      step();
    }
    return pred();
  }

  // --- scénarios : publications d'entrées (hors gestionnaires)
  std::uint64_t propose(std::uint64_t id, idl::GoalClass cls, const std::string& kind, std::int32_t utility, std::optional<idl::PlanarPose> target = std::nullopt,
                        const std::string& proposer = "sim/explorer", idl::GoalOrigin origin = idl::GoalOrigin::internal, std::optional<TimeNs> deadline = std::nullopt) {
    idl::GoalProposal p;
    p.goal_id = id;
    p.goal_class = cls;
    p.kind = kind;
    p.utility_permille = utility;
    p.target = target;
    p.origin = origin;
    p.proposer = proposer;
    p.deadline_ns = deadline;
    platform::PublishMeta meta;
    meta.capture_ns = clock.now_ns();
    return proposals_.publish(p, meta)->env.msg_id;
  }
  std::uint64_t order(idl::OrderKind kind, std::uint64_t order_id, std::optional<idl::PlanarPose> target = std::nullopt, const std::string& channel = "voice",
                      const std::string& utterance = "") {
    idl::HumanOrder o;
    o.order_id = order_id;
    o.order = kind;
    o.target = target;
    o.channel = channel;
    o.utterance = utterance;
    platform::PublishMeta meta;
    meta.capture_ns = clock.now_ns();
    return orders_.publish(o, meta)->env.msg_id;
  }

  attention::AttentionManager& attention() { return *attn_; }
  self::SelfModel& self_model() { return *self_; }
  platform::LogWriter* log() { return log_.get(); }
  bool finish_log() { return log_ == nullptr || (log_->sync() && log_->close()); }

  platform::SimClock clock;
  platform::InMemoryBus bus;

 private:
  RigConfig cfg_;
  std::unique_ptr<platform::LogWriter> log_;
  std::unique_ptr<platform::Recorder> recorder_;

 public:
  Probe probe;
  SimLocomotion loco;
  SimBattery battery;
  SimSafety safety;
  SimPerception perception;
  executive::Executive exec;

 private:
  platform::Publisher<idl::Tick> ticks_;
  platform::Publisher<idl::GoalProposal> proposals_;
  platform::Publisher<idl::HumanOrder> orders_;
  std::unique_ptr<attention::AttentionManager> attn_;
  std::unique_ptr<self::SelfModel> self_;
  std::uint64_t tick_seq_ = 0;
};

// Sources dont les messages sont des SORTIES du système sous test : elles ne sont pas rejouées, le système les régénère.
inline bool is_system_output_source(const std::string& source) {
  return source.rfind("executive/", 0) == 0 || source.rfind("attention/", 0) == 0 || source.rfind("self/", 0) == 0;
}

}  // namespace acai::sim
