// Modèle de soi minimal (SOI-01, SOI-02) : registre des capacités (ce que le robot peut faire, conditions de validité, limites
// actuelles) et état de soi agrégé publié à >= 1 Hz (santé des modules, batterie, mode, but actif, pannes, budgets).
// Un module muet plus de `stale_ms` est tenu pour en panne (PLT-09). Aucune écriture hors de ses propres topics.
#pragma once

#include <algorithm>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"

namespace acai::self {

using executive::Inbound;
using executive::Mailbox;
using executive::Out;
using platform::TimeNs;
inline constexpr TimeNs kMs = executive::kMs;

struct SelfConfig {
  std::int64_t publish_period_ms = 1000;  // SOI-02 : >= 1 Hz
  std::int64_t stale_ms = 3000;
  std::int32_t battery_low_permille = 300;
  executive::SpeedLimits speed;
  bool base_known = true;
};

struct CapabilityInputs {
  idl::ExecMode mode = idl::ExecMode::initialization;
  idl::SafetyState safety = idl::SafetyState::nominal;
  std::int32_t charge_permille = -1;  // -1 : inconnue
  bool vision_ok = true;
  bool locomotion_ok = true;
};

// "0,3 m/s" sans flottant à l'affichage : on arrondit au dixième.
inline std::string fmt_speed(float mps) {
  const auto tenths = static_cast<int>(mps * 10.0F + 0.5F);
  return std::to_string(tenths / 10) + "," + std::to_string(tenths % 10) + " m/s";
}

// SOI-01 : fonction pure des entrées, donc testable et rejouable.
inline std::vector<idl::Capability> compute_capabilities(const SelfConfig& c, const CapabilityInputs& in) {
  std::vector<idl::Capability> out;
  const bool stopped = in.safety >= idl::SafetyState::controlled_stop || in.mode == idl::ExecMode::safing;
  const bool nav = in.locomotion_ok && !stopped;
  const float cap = executive::speed_cap_mps(c.speed, in.safety, in.mode);
  const std::string nav_cond = "locomotion en service, état de sécurité au plus restreint, hors mise en sécurité";
  std::string nav_limits = "vitesse maximale " + fmt_speed(cap);
  if (!in.locomotion_ok) nav_limits = "indisponible : la locomotion est en panne ou muette";
  else if (stopped) nav_limits = "indisponible : mise en sécurité ou arrêt du superviseur";
  out.push_back({"navigate", nav, nav_cond, nav_limits});

  const bool low = in.charge_permille >= 0 && in.charge_permille < c.battery_low_permille;
  const bool explore = nav && in.vision_ok && !low && in.mode != idl::ExecMode::degraded;
  std::string ex_limits = "disponible";
  if (!nav) ex_limits = "indisponible : la navigation l'est";
  else if (!in.vision_ok) ex_limits = "indisponible : la vision est perdue";
  else if (low) ex_limits = "indisponible : charge " + executive::fmt_percent(in.charge_permille) + " sous le seuil bas";
  else if (in.mode == idl::ExecMode::degraded) ex_limits = "indisponible : mode dégradé";
  out.push_back({"explore", explore, "navigation disponible, vision en service, charge au-dessus du seuil bas, hors mode dégradé", ex_limits});

  const bool dock = nav && c.base_known;
  out.push_back({"dock", dock, "navigation disponible et point de recharge défini",
                 dock ? "disponible" : (c.base_known ? "indisponible : la navigation l'est" : "indisponible : point de recharge non défini")});
  out.push_back({"perceive_vision", in.vision_ok, "module de perception en service", in.vision_ok ? "disponible" : "indisponible : module en panne ou muet"});
  out.push_back({"hold", in.safety != idl::SafetyState::protective_stop, "puissance disponible",
                 in.safety != idl::SafetyState::protective_stop ? "disponible" : "indisponible : puissance coupée par le superviseur"});
  return out;
}

class SelfModel {
 public:
  SelfModel(platform::Bus& bus, const platform::Clock& clock, SelfConfig cfg = SelfConfig{})
      : clock_(clock),
        cfg_(cfg),
        state_out_(bus, clock, "self/state", executive::topics::kSelfState),
        cap_out_(bus, clock, "self/capabilities", executive::topics::kCapabilities),
        inbox_([this](Inbound& m) { handle(m); }) {
    const auto post = [this](std::string_view topic, const platform::MessagePtr& m) { inbox_.post(Inbound{std::string(topic), m}); };
    for (const char* t : {executive::topics::kTick, executive::topics::kHealth, executive::topics::kBattery, executive::topics::kSafetyStatus,
                          executive::topics::kModes, executive::topics::kGoalState, executive::topics::kAttentionFocus}) {
      subs_.push_back(bus.subscribe(t, post));
    }
  }
  SelfModel(const SelfModel&) = delete;
  SelfModel& operator=(const SelfModel&) = delete;

  const idl::SelfState& state() const { return last_state_; }
  const std::vector<idl::Capability>& capabilities() const { return last_caps_; }
  // SOI-01 étendu (P3) : un module optionnel (audio, simulation) déclare ses capacités ; recalculées à chaque Tick.
  void add_capability_source(std::function<std::vector<idl::Capability>()> f) { cap_sources_.push_back(std::move(f)); }
  std::uint64_t state_publications() const { return state_count_; }
  std::uint64_t capability_version() const { return cap_version_; }
  std::uint64_t decode_errors() const { return decode_errors_; }

 private:
  struct Rec {
    idl::HealthState state = idl::HealthState::ok;
    std::uint64_t cycle_ns = 0;
    std::uint64_t dropped = 0;
    TimeNs last_seen = 0;
  };

  void handle(Inbound& in) {
    const platform::Message& m = *in.msg;
    if (m.env.source.rfind("self/", 0) == 0) return;
    const std::string& t = in.topic;
    const TimeNs now = clock_.now_ns();
    if (t == executive::topics::kTick) {
      on_tick(m);
    } else if (t == executive::topics::kHealth) {
      if (const auto h = executive::decode<idl::ModuleHealth>(m)) {
        Rec& r = modules_[h->module_name];
        if (r.last_seen == 0 || r.state != h->state) dirty_ = true;
        r = {h->state, h->cycle_time_ns, h->dropped_count, now};
        if (r.last_seen == 0) r.last_seen = 1;  // 0 est réservé à « jamais vu »
      } else {
        ++decode_errors_;
      }
    } else if (t == executive::topics::kBattery) {
      if (const auto b = executive::decode<idl::BatteryState>(m)) {
        charge_ = b->charge_permille;
        charging_ = b->charging;
      } else {
        ++decode_errors_;
      }
    } else if (t == executive::topics::kSafetyStatus) {
      if (const auto s = executive::decode<idl::SafetyStatus>(m)) {
        if (s->state != safety_) dirty_ = true;
        safety_ = s->state;
      } else {
        ++decode_errors_;
      }
    } else if (t == executive::topics::kModes) {
      if (const auto tr = executive::decode<idl::ModeTransition>(m)) {
        mode_ = tr->to_mode;
        dirty_ = true;
      } else {
        ++decode_errors_;
      }
    } else if (t == executive::topics::kGoalState) {
      if (const auto g = executive::decode<idl::GoalState>(m)) {
        if (g->status == idl::GoalStatus::active && active_goal_ != g->goal_id) {
          active_goal_ = g->goal_id;
          dirty_ = true;
        } else if (g->status != idl::GoalStatus::active && active_goal_ == g->goal_id) {
          active_goal_ = 0;
          dirty_ = true;
        }
      } else {
        ++decode_errors_;
      }
    } else if (t == executive::topics::kAttentionFocus) {
      if (const auto f = executive::decode<idl::AttentionFocus>(m)) budget_ = f->budget;
      else ++decode_errors_;
    }
  }

  bool is_stale(const Rec& r, TimeNs now) const { return now - r.last_seen > cfg_.stale_ms * kMs; }

  void on_tick(const platform::Message& m) {
    const TimeNs now = clock_.now_ns();
    CapabilityInputs in;
    in.mode = mode_;
    in.safety = safety_;
    in.charge_permille = charge_;
    for (const auto& [name, r] : modules_) {
      const bool bad = r.state == idl::HealthState::failed || is_stale(r, now);
      if (name.rfind("perception", 0) == 0 && bad) in.vision_ok = false;
      if (name.rfind("locomotion", 0) == 0 && bad) in.locomotion_ok = false;
    }
    std::vector<idl::Capability> caps = compute_capabilities(cfg_, in);
    for (const auto& src : cap_sources_) {  // P3 : capacités ajoutées par des sources optionnelles (aucune par défaut : sorties de P2 inchangées)
      std::vector<idl::Capability> extra = src();
      caps.insert(caps.end(), extra.begin(), extra.end());
    }
    if (caps != last_caps_) {
      last_caps_ = std::move(caps);
      idl::CapabilityState cs;
      cs.capabilities = last_caps_;
      cs.version = ++cap_version_;
      cap_out_.send(cs, now, {m.env.msg_id});
      dirty_ = true;
    }
    idl::SelfState s;
    s.mode = mode_;
    s.safety_state = safety_;
    s.charge_permille = charge_;
    s.charging = charging_;
    s.active_goal_id = active_goal_;
    std::set<std::string> faults;
    for (const auto& [name, r] : modules_) {
      const bool stale = is_stale(r, now);
      const auto age_ms = std::clamp<TimeNs>((now - r.last_seen) / kMs, 0, 0xFFFFFFFF);
      s.modules.push_back({name, stale ? idl::HealthState::failed : r.state, static_cast<std::uint32_t>(age_ms), r.cycle_ns, r.dropped});
      if (r.state == idl::HealthState::failed) faults.insert("module:" + name + ":failed");
      if (stale) faults.insert("module:" + name + ":silent");
    }
    if (safety_ >= idl::SafetyState::controlled_stop) faults.insert(std::string("safety:") + idl::to_string(safety_));
    if (charge_ >= 0 && charge_ < cfg_.battery_low_permille) faults.insert("battery:low");
    if (!in.vision_ok) faults.insert("vision:lost");
    s.faults.assign(faults.begin(), faults.end());
    s.budget = budget_;
    if (s.faults != last_faults_) {
      last_faults_ = s.faults;
      dirty_ = true;
    }
    if (dirty_ || now - last_publish_ >= cfg_.publish_period_ms * kMs) {
      last_state_ = s;
      state_out_.send(s, now, {m.env.msg_id});
      ++state_count_;
      last_publish_ = now;
      dirty_ = false;
    }
  }

  const platform::Clock& clock_;
  SelfConfig cfg_;
  Out<idl::SelfState> state_out_;
  Out<idl::CapabilityState> cap_out_;
  std::map<std::string, Rec> modules_;
  idl::ExecMode mode_ = idl::ExecMode::initialization;
  idl::SafetyState safety_ = idl::SafetyState::nominal;
  std::int32_t charge_ = -1;
  bool charging_ = false;
  std::uint64_t active_goal_ = 0;
  std::vector<idl::BudgetShare> budget_;
  idl::SelfState last_state_;
  std::vector<idl::Capability> last_caps_;
  std::vector<std::string> last_faults_;
  std::uint64_t cap_version_ = 0;
  std::uint64_t state_count_ = 0;
  std::uint64_t decode_errors_ = 0;
  bool dirty_ = false;
  TimeNs last_publish_ = -1'000'000'000'000;
  Mailbox<Inbound> inbox_;
  std::vector<platform::Subscription> subs_;
  std::vector<std::function<std::vector<idl::Capability>()>> cap_sources_;
};

}  // namespace acai::self
