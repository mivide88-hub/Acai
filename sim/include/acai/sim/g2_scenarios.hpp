// Scénarios de validation de la porte G2 (P2), partagés par les tests et par l'outil acai_g2.
#pragma once

#include <chrono>
#include <string>
#include <vector>

#include "acai/sim/exec_world.hpp"
#include "acai/sim/pipeline.hpp"

namespace acai::sim {

template <class T>
struct Seen {
  platform::MessagePtr msg;
  T value;
};

template <class T>
std::vector<Seen<T>> seen(const Probe& p, const char* topic) {
  std::vector<Seen<T>> out;
  for (const auto& it : p.items()) {
    if (it.topic != topic) continue;
    if (auto v = executive::decode<T>(*it.msg)) out.push_back({it.msg, std::move(*v)});
  }
  return out;
}

struct Sc8Result {
  bool init_ok = false;
  bool exploring = false;
  bool decision_found = false;
  TimeNs battery_capture_ns = 0;
  TimeNs battery_publish_ns = 0;
  TimeNs latency_decision_ns = -1;  // capture de la mesure critique -> publication de la décision
  TimeNs latency_cancel_ns = -1;    // ... -> annulation de l'exploration
  TimeNs latency_request_ns = -1;   // ... -> première demande de retour à la base
  double worst_step_wall_ms = 0.0;  // temps réel du pas le plus long autour de la réaction (EXE-05 : ≤ 100 ms, sans IA)
  std::uint64_t decision_id = 0;
  std::uint64_t battery_msg_id = 0;
  std::int32_t battery_charge_permille = -1;  // charge de la première mesure critique (la batterie simulée se décharge déjà un peu)
  std::string explanation;
  std::vector<std::uint64_t> cited;
  bool exploration_abandoned = false;
  bool recharge_started = false;
  bool degraded_entered = false;
  bool docked = false;
  bool back_to_rest = false;
  bool llm_free = true;  // aucune dépendance de langage dans la chaîne : l'exécutif est la seule source de décision
};

// SC-8 : batterie critique en exploration. Chute brutale de la charge (14 %) pendant une exploration, à 10 m de la base.
inline Sc8Result run_sc8(const std::string& log_path) {
  using clk = std::chrono::steady_clock;
  Sc8Result o;
  RigConfig rc;
  rc.log_path = log_path;
  ExecRig r(rc);
  r.loco.set_position(10.0, 0.0);
  r.battery.set_charge(500);
  r.battery.set_drain_moving(2);
  r.run_for(1'000'000'000);
  o.init_ok = r.exec.mode() == idl::ExecMode::rest;
  r.propose(5000, idl::GoalClass::exploration, "explore", 500, idl::PlanarPose{60.0, 0.0, 0.0});
  r.run_for(3'000'000'000);
  o.exploring = r.exec.mode() == idl::ExecMode::exploration && r.loco.moving();

  r.probe.clear();
  r.battery.set_charge(140);  // chute brutale : 14,0 % < seuil critique de 15 %
  for (int i = 0; i < 100; ++i) {
    const auto t0 = clk::now();
    r.step();
    const double ms = std::chrono::duration<double, std::milli>(clk::now() - t0).count();
    o.worst_step_wall_ms = std::max(o.worst_step_wall_ms, ms);
  }
  const auto batts = seen<idl::BatteryState>(r.probe, topics::kBattery);
  for (const auto& b : batts) {
    if (b.value.charge_permille < 150) {
      o.battery_capture_ns = b.msg->env.capture_time_ns;
      o.battery_publish_ns = b.msg->env.publish_time_ns;
      o.battery_msg_id = b.msg->env.msg_id;
      o.battery_charge_permille = b.value.charge_permille;
      break;
    }
  }
  for (const auto& d : seen<idl::Decision>(r.probe, topics::kDecisions)) {
    if (d.value.code == "goal_preempted_by_constraint") {
      o.decision_found = true;
      o.decision_id = d.value.decision_id;
      o.latency_decision_ns = d.msg->env.publish_time_ns - o.battery_capture_ns;
      break;
    }
  }
  for (const auto& c : seen<idl::ActionCancel>(r.probe, topics::kActionCancel)) {
    o.latency_cancel_ns = c.msg->env.publish_time_ns - o.battery_capture_ns;
    break;
  }
  for (const auto& q : seen<idl::ActionRequest>(r.probe, topics::kActionRequests)) {
    if (q.value.action == idl::ActionKind::navigate_to && q.value.target && q.value.target->x_m == 0.0) {
      o.latency_request_ns = q.msg->env.publish_time_ns - o.battery_capture_ns;
      break;
    }
  }
  o.degraded_entered = r.exec.mode() == idl::ExecMode::degraded;
  if (const auto* g = r.exec.arbiter().get(5000)) o.exploration_abandoned = g->status == idl::GoalStatus::abandoned;
  if (const auto* a = r.exec.arbiter().active()) o.recharge_started = a->kind == "return_to_charger" && a->goal_class == idl::GoalClass::critical_constraint;
  if (o.decision_found) {
    const executive::Explanation e = executive::Explainer::why_decision(r.exec.registry(), o.decision_id);
    o.explanation = e.text;
    o.cited = e.cited;
  }
  o.docked = r.run_until([&] { return r.loco.docked(); }, 120'000'000'000);
  o.back_to_rest = r.run_until([&] { return r.exec.mode() == idl::ExecMode::rest; }, 300'000'000'000);
  r.finish_log();
  return o;
}

// Rejeu : on republie dans un système neuf toutes les ENTRÉES du journal (tout ce que n'ont pas produit exécutif, attention et
// modèle de soi) et on compare le journal obtenu, octet pour octet, à l'original (PLT-10).
inline bool replay_check(const std::string& live_log, const std::string& replayed_log, executive::ExecConfig ecfg = executive::ExecConfig{},
                         executive::ExecOptions eopt = executive::ExecOptions{}, std::uint64_t* replayed_count = nullptr) {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  platform::LogWriter w(replayed_log);
  platform::Recorder rec(bus, w);
  executive::Executive ex(bus, clock, std::move(ecfg), std::move(eopt));
  attention::AttentionManager at(bus, clock);
  self::SelfModel sm(bus, clock);
  platform::LogReader rd(live_log);
  platform::LogRecord r;
  std::uint64_t n = 0;
  while (rd.next(r) == platform::ReadStatus::Ok) {
    if (is_system_output_source(r.message.env.source)) continue;
    clock.set_ns(r.message.env.publish_time_ns);
    bus.publish(r.topic, std::make_shared<const platform::Message>(std::move(r.message)));
    ++n;
  }
  if (replayed_count != nullptr) *replayed_count = n;
  const bool closed = w.sync() && w.close();
  return closed && files_identical(live_log, replayed_log);
}

}  // namespace acai::sim
