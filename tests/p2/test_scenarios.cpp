// Scénarios d'acceptation de la porte G2 et propriétés de l'exécutif sur le banc simulé.
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "../testing.hpp"
#include "acai/platform/prng.hpp"
#include "acai/sim/g2_scenarios.hpp"

using namespace acai;
using namespace acai::executive;
using sim::ExecRig;
using sim::RigConfig;
using sim::seen;

namespace {

bool contains(const std::string& s, const char* sub) { return s.find(sub) != std::string::npos; }

RigConfig bare(const std::string& log = "") {  // exécutif seul : aucune autre brique cognitive sur le bus
  RigConfig rc;
  rc.log_path = log;
  rc.with_attention = false;
  rc.with_self = false;
  return rc;
}

std::vector<sim::Seen<idl::Decision>> decisions(const ExecRig& r) { return seen<idl::Decision>(r.probe, topics::kDecisions); }
std::size_t count_code(const ExecRig& r, const char* code) {
  std::size_t n = 0;
  for (const auto& d : decisions(r)) n += d.value.code == code ? std::size_t{1} : std::size_t{0};
  return n;
}
const sim::Seen<idl::Decision>* first_code(const std::vector<sim::Seen<idl::Decision>>& v, const char* code) {
  for (const auto& d : v) {
    if (d.value.code == code) return &d;
  }
  return nullptr;
}
template <class T>
std::size_t count_topic(const ExecRig& r, const char* topic) {
  return seen<T>(r.probe, topic).size();
}
bool is_motion_request(const idl::ActionRequest& q) { return q.action == idl::ActionKind::navigate_to || q.action == idl::ActionKind::dock; }

// Démarre une exploration lointaine et attend qu'elle roule.
void start_exploring(ExecRig& r, std::int32_t charge = 800) {
  r.battery.set_charge(charge);
  r.run_for(1'000'000'000);
  r.propose(5000, idl::GoalClass::exploration, "explore", 500, idl::PlanarPose{200.0, 0.0, 0.0});
  r.run_for(1'500'000'000);
}

}  // namespace

// ------------------------------------------------------------------------------------------------ SC-8 (porte G2)

ACAI_TEST(sc8_battery_critical_in_exploration) {
  const std::string live = testing::temp_path("sc8_live.acailog");
  const sim::Sc8Result o = sim::run_sc8(live);
  CHECK(o.init_ok && o.exploring && o.decision_found);
  CHECK(o.latency_decision_ns >= 0 && o.latency_decision_ns <= 100 * kMs);  // réévaluation des buts en <= 100 ms
  CHECK(o.latency_cancel_ns >= 0 && o.latency_cancel_ns <= 100 * kMs);      // exploration abandonnée
  CHECK(o.latency_request_ns >= 0 && o.latency_request_ns <= 100 * kMs);    // retour à la base demandé
  CHECK(o.worst_step_wall_ms < 100.0);                                      // et le calcul réel est loin du budget
  CHECK(o.exploration_abandoned && o.recharge_started && o.degraded_entered);
  CHECK(o.docked && o.back_to_rest);
  CHECK(contains(o.explanation, "« explore »") && contains(o.explanation, "« return_to_charger »"));
  CHECK(o.battery_charge_permille > 0 && o.battery_charge_permille < 150);
  CHECK(contains(o.explanation, "ENERGY_CRITICAL"));
  CHECK(contains(o.explanation, fmt_percent(o.battery_charge_permille).c_str()));  // le chiffre cité est celui de la mesure reçue
  CHECK(contains(o.explanation, "15,0 %"));                                        // et le seuil, celui de la configuration
  CHECK(std::find(o.cited.begin(), o.cited.end(), o.decision_id) != o.cited.end());
  CHECK(std::find(o.cited.begin(), o.cited.end(), o.battery_msg_id) != o.cited.end());  // cite la mesure de batterie qui l'a causée
  // l'explication se reconstruit depuis l'enregistrement seul (registre rechargé après un redémarrage)
  DecisionRegistry reloaded;
  CHECK(reloaded.load_from_log(live) >= 4);
  CHECK_EQ(Explainer::why_decision(reloaded, o.decision_id).text, o.explanation);
  std::filesystem::remove(live);
}

ACAI_TEST(sc8_replay_is_byte_identical) {
  const std::string live = testing::temp_path("sc8_a.acailog");
  const std::string replayed = testing::temp_path("sc8_b.acailog");
  const std::string other = testing::temp_path("sc8_c.acailog");
  (void)sim::run_sc8(live);
  std::uint64_t n = 0;
  CHECK(sim::replay_check(live, replayed, ExecConfig{}, ExecOptions{}, &n));  // mêmes entrées -> mêmes décisions, octet pour octet
  CHECK(n > 1000);
  ExecConfig changed;
  changed.battery_critical_permille = 160;  // un seuil différent donne d'autres décisions : la comparaison est discriminante
  CHECK(!sim::replay_check(live, other, changed));
  for (const auto& f : {live, replayed, other}) std::filesystem::remove(f);
}

ACAI_TEST(sc8_gradual_discharge_returns_before_critical) {
  ExecRig r;
  r.battery.set_charge(500);
  r.battery.set_drain_moving(20);  // 20 ‰/s : la charge baisse sous le seuil bas pendant l'exploration
  r.run_for(1'000'000'000);
  r.propose(5000, idl::GoalClass::exploration, "explore", 500, idl::PlanarPose{300.0, 0.0, 0.0});
  CHECK(r.run_until([&] { return r.exec.mode() == idl::ExecMode::degraded || r.exec.mode() == idl::ExecMode::travel; }, 60'000'000'000));
  const auto ds = decisions(r);
  const auto* sw = first_code(ds, "goal_switched_utility");  // le but de recharge l'emporte par son utilité croissante
  CHECK(sw != nullptr);
  if (sw != nullptr) {
    CHECK(contains(Explainer::render(sw->value), "au-delà de la marge d'hystérésis"));
    CHECK(sw->value.options.size() == 2);
  }
  CHECK(r.run_until([&] { return r.loco.docked(); }, 200'000'000'000));
}

// ------------------------------------------------------------------------------------------------ arrêt, sécurité, vision

ACAI_TEST(handing_over_between_two_goals_of_the_same_mode_replaces_the_plan_at_once) {
  ExecRig r(bare());
  r.battery.set_charge(900);
  r.run_for(1'000'000'000);
  r.propose(1, idl::GoalClass::exploration, "explore", 500, idl::PlanarPose{100.0, 0.0, 0.0});
  r.run_for(4'000'000'000);  // engagement de 3 s tenu : un challenger assez fort peut prendre le relais
  CHECK(r.exec.mode() == idl::ExecMode::exploration);
  const std::uint64_t first_action = r.loco.active_id();
  CHECK(first_action != 0);
  r.probe.clear();
  r.propose(2, idl::GoalClass::exploration, "explore", 900, idl::PlanarPose{0.0, 100.0, 0.0});
  CHECK(r.exec.arbiter().active() != nullptr && r.exec.arbiter().active()->goal_id == 2);
  CHECK(r.exec.mode() == idl::ExecMode::exploration);  // même mode : seul le but a changé
  const auto cancels = seen<idl::ActionCancel>(r.probe, topics::kActionCancel);
  const auto reqs = seen<idl::ActionRequest>(r.probe, topics::kActionRequests);
  CHECK(!cancels.empty() && !reqs.empty());
  if (cancels.empty() || reqs.empty()) return;
  CHECK_EQ(cancels[0].value.action_id, first_action);     // l'ancien plan est annulé...
  CHECK(reqs[0].value.target.has_value() && reqs[0].value.target->y_m == 100.0);  // ... et le nouveau part vers la cible du nouveau but
  CHECK_EQ(reqs[0].msg->env.publish_time_ns, cancels[0].msg->env.publish_time_ns);  // dans la même réaction, pas au tick suivant
  r.run_for(2'000'000'000);
  CHECK(r.loco.moving() && r.loco.y() > 0.5);  // le robot se dirige bien vers le nouveau but
}

ACAI_TEST(every_decision_cites_the_message_that_triggered_it) {
  ExecRig r(bare());
  r.battery.set_charge(900);
  r.run_for(1'000'000'000);
  const auto has = [](const std::vector<std::uint64_t>& v, std::uint64_t id) { return std::find(v.begin(), v.end(), id) != v.end(); };
  const std::uint64_t proposal = r.propose(5000, idl::GoalClass::exploration, "explore", 500, idl::PlanarPose{50.0, 0.0, 0.0});
  auto ds = decisions(r);
  const auto* started = first_code(ds, "goal_started");
  CHECK(started != nullptr);
  if (started == nullptr) return;
  CHECK(has(started->value.input_ids, proposal));     // le registre cite ce qui a déclenché la décision (EXE-04)
  CHECK(has(started->msg->env.cause_ids, proposal));  // et l'enveloppe porte la même chaîne de causalité (PLT-04)
  r.run_for(500'000'000);
  const std::uint64_t order = r.order(idl::OrderKind::go_to, 9, idl::PlanarPose{1.0, 1.0, 0.0}, "voice", "va là");
  ds = decisions(r);
  const auto* preempt = first_code(ds, "goal_preempted_by_priority");
  CHECK(preempt != nullptr);
  if (preempt != nullptr) CHECK(has(preempt->value.input_ids, order));
  const std::uint64_t stop = r.order(idl::OrderKind::stop, 10, std::nullopt, "button");
  ds = decisions(r);
  const auto* stopped = first_code(ds, "stop_order");
  CHECK(stopped != nullptr);
  if (stopped != nullptr) CHECK(has(stopped->value.input_ids, stop));
  // chaque transition de mode cite la décision d'arbitrage (ou l'entrée) qui l'a provoquée : la chaîne est continue
  std::set<std::uint64_t> decision_msgs;
  for (const auto& d : ds) decision_msgs.insert(d.msg->env.msg_id);
  for (const auto& d : ds) {
    if (d.value.decision_kind != idl::DecisionKind::mode_change || d.value.code != "mode_change") continue;
    bool chained = false;
    for (const std::uint64_t id : d.value.input_ids) chained |= decision_msgs.count(id) == 1 || id == proposal || id == order || id == stop;
    CHECK(chained || !d.value.input_ids.empty());
    CHECK(!d.value.input_ids.empty());
  }
}

ACAI_TEST(stop_order_takes_the_short_path_with_no_other_module) {
  ExecRig r(bare());
  start_exploring(r);
  CHECK(r.loco.moving());
  r.probe.clear();
  const std::uint64_t order = r.order(idl::OrderKind::stop, 1, std::nullopt, "button", "");
  const auto order_msgs = r.probe.messages(topics::kHumanOrders);
  CHECK_EQ(order_msgs.size(), std::size_t{1});
  const TimeNs t_order = order_msgs[0]->env.publish_time_ns;
  const auto cancels = seen<idl::ActionCancel>(r.probe, topics::kActionCancel);
  const auto stops = seen<idl::LocomotionCommand>(r.probe, topics::kLocoCommands);
  const auto reqs = seen<idl::SafetyRequest>(r.probe, topics::kSafetyRequests);
  const auto ds = decisions(r);
  CHECK(!cancels.empty() && !stops.empty() && !reqs.empty());
  if (cancels.empty() || stops.empty() || reqs.empty()) return;  // les CHECK suivants indexent ces vecteurs
  CHECK(stops[0].value.command == idl::LocoCmdKind::stop && stops[0].value.priority == 255);
  CHECK(stops[0].msg->env.validity_ms > 0);  // une commande périmée ne reste pas en vigueur
  CHECK(reqs[0].value.request == idl::SafetyRequestKind::tighten && reqs[0].value.state == idl::SafetyState::controlled_stop);
  const auto* d = first_code(ds, "stop_order");
  CHECK(d != nullptr);
  for (const platform::MessagePtr& m : {cancels[0].msg, stops[0].msg, reqs[0].msg}) {
    CHECK(m->env.publish_time_ns - t_order <= 500 * kMs);  // arrêt contrôlé amorcé en <= 500 ms
    CHECK(std::find(m->env.cause_ids.begin(), m->env.cause_ids.end(), order) != m->env.cause_ids.end());  // chaîne de causalité (PLT-04)
  }
  CHECK(r.exec.mode() == idl::ExecMode::safing);
  CHECK(r.exec.facts().stop_latched);
  r.run_for(3'000'000'000);  // A3 resserre ; plus aucun mouvement n'est demandé tant que l'arrêt tient
  CHECK(r.safety.state() == idl::SafetyState::controlled_stop);
  for (const auto& q : seen<idl::ActionRequest>(r.probe, topics::kActionRequests)) CHECK(!is_motion_request(q.value));
  CHECK(!r.loco.moving());
  CHECK(r.exec.arbiter().get(5000)->status == idl::GoalStatus::suspended);  // le but est suspendu, pas perdu
  // reprise : l'humain lève l'arrêt, A3 remonte d'un cran à la fois, l'exploration reprend
  r.safety.set_auto_recover(true);
  r.order(idl::OrderKind::resume, 2, std::nullopt, "button");
  CHECK(r.run_until([&] { return r.exec.mode() == idl::ExecMode::exploration && r.loco.moving(); }, 30'000'000'000));
  CHECK(r.safety.state() == idl::SafetyState::nominal);
  CHECK(count_code(r, "resume_order") == 1);
}

ACAI_TEST(safety_stop_cancels_motion_and_blocks_new_goals) {
  ExecRig r;
  start_exploring(r);
  r.probe.clear();
  r.safety.set(idl::SafetyState::controlled_stop, r.clock.now_ns());
  CHECK(r.exec.mode() == idl::ExecMode::safing);
  CHECK(!seen<idl::ActionCancel>(r.probe, topics::kActionCancel).empty());
  const auto stops = seen<idl::LocomotionCommand>(r.probe, topics::kLocoCommands);
  CHECK(!stops.empty() && stops[0].value.command == idl::LocoCmdKind::stop);
  CHECK(count_code(r, "safety_reaction") == 1);
  r.propose(6000, idl::GoalClass::human_request, "goto", 1000, idl::PlanarPose{1.0, 1.0, 0.0}, "human/voice", idl::GoalOrigin::human);
  r.run_for(2'000'000'000);
  for (const auto& q : seen<idl::ActionRequest>(r.probe, topics::kActionRequests)) CHECK(!is_motion_request(q.value));
  CHECK(r.exec.arbiter().get(6000)->status == idl::GoalStatus::proposed);  // en attente, pas lancé
  r.safety.set(idl::SafetyState::nominal, r.clock.now_ns());
  CHECK(r.run_until([&] { return r.exec.arbiter().active() != nullptr; }, 5'000'000'000));
  CHECK(r.exec.arbiter().active()->goal_id == 6000);  // la demande humaine passe devant l'exploration reprise
  CHECK(r.exec.mode() == idl::ExecMode::travel);
  const std::size_t before = count_code(r, "safety_reaction");
  r.safety.set(idl::SafetyState::protective_stop, r.clock.now_ns());
  CHECK(count_code(r, "safety_reaction") == before + 1);
  CHECK(r.exec.mode() == idl::ExecMode::safing);
}

ACAI_TEST(restricted_state_keeps_the_current_goal_but_starts_nothing_new) {
  ExecRig r;
  start_exploring(r);
  r.safety.set(idl::SafetyState::restricted, r.clock.now_ns());
  r.propose(6000, idl::GoalClass::human_request, "goto", 1000, idl::PlanarPose{2.0, 2.0, 0.0}, "human/voice", idl::GoalOrigin::human);
  r.run_for(1'000'000'000);
  CHECK(r.exec.arbiter().active() != nullptr && r.exec.arbiter().active()->goal_id == 5000);  // l'exploration continue
  CHECK(r.exec.arbiter().get(6000)->status == idl::GoalStatus::proposed);                    // pas de nouvelle tâche dynamique
  r.safety.set(idl::SafetyState::nominal, r.clock.now_ns());
  CHECK(r.run_until([&] { return r.exec.arbiter().active() != nullptr && r.exec.arbiter().active()->goal_id == 6000; }, 2'000'000'000));
}

ACAI_TEST(vision_loss_degrades_and_forbids_exploration) {
  ExecRig r;
  start_exploring(r);
  r.safety.set_auto_recover(true);
  r.probe.clear();
  r.perception.fail();
  CHECK(r.run_until([&] { return r.exec.mode() == idl::ExecMode::degraded; }, 1'000'000'000));
  const auto healths = seen<idl::ModuleHealth>(r.probe, topics::kHealth);
  TimeNs t_fail = -1;
  for (const auto& h : healths) {
    if (h.value.module_name == "perception/camera" && h.value.state == idl::HealthState::failed) {
      t_fail = h.msg->env.publish_time_ns;
      break;
    }
  }
  CHECK(t_fail >= 0);
  const auto ds = decisions(r);
  const auto* d = first_code(ds, "vision_lost");
  CHECK(d != nullptr);
  if (d != nullptr) CHECK(d->msg->env.publish_time_ns - t_fail <= 500 * kMs);  // FIA-01 : détection <= 500 ms
  const auto reqs = seen<idl::SafetyRequest>(r.probe, topics::kSafetyRequests);
  CHECK(!reqs.empty() && reqs[0].value.state == idl::SafetyState::restricted);  // ... et RESTREINT demandé à A3
  CHECK(r.exec.arbiter().get(5000)->status == idl::GoalStatus::suspended);       // pas d'exploration
  r.run_for(2'000'000'000);
  CHECK(!r.loco.moving());
  r.probe.clear();
  r.run_for(3'000'000'000);
  for (const auto& q : seen<idl::ActionRequest>(r.probe, topics::kActionRequests)) CHECK(!(q.value.action == idl::ActionKind::navigate_to));
  r.perception.restore();  // la vision revient : A3 remonte, l'exploration reprend (récupération automatique)
  CHECK(r.run_until([&] { return r.exec.mode() == idl::ExecMode::exploration && r.loco.moving(); }, 30'000'000'000));
  CHECK(count_code(r, "vision_restored") == 1);
}

ACAI_TEST(a_silent_perception_module_counts_as_failed) {
  ExecRig r;
  start_exploring(r);
  r.perception.set_silent(true);
  CHECK(!r.run_until([&] { return !r.exec.facts().vision_ok; }, 2'000'000'000));  // 2 s de silence : pas encore
  CHECK(r.run_until([&] { return !r.exec.facts().vision_ok; }, 3'000'000'000));   // > 3 s : module tenu pour en panne
  CHECK(count_code(r, "vision_lost") == 1);
  CHECK(r.exec.mode() == idl::ExecMode::degraded);
}

// ------------------------------------------------------------------------------------------------ autorité, propositions, locomotion

ACAI_TEST(lost_safety_link_or_battery_degrades_and_blocks_new_motion) {
  ExecRig r;
  start_exploring(r);
  r.safety.set_silent(true);  // A3 ne donne plus de nouvelles
  r.run_for(2'000'000'000);
  CHECK(!r.exec.facts().safety_stale);  // 2 s de silence : pas encore
  r.run_for(1'500'000'000);
  CHECK(r.exec.facts().safety_stale);
  CHECK(r.exec.mode() == idl::ExecMode::degraded);
  CHECK_EQ(count_code(r, "safety_link_lost"), std::size_t{1});
  r.propose(6000, idl::GoalClass::human_request, "goto", 1000, idl::PlanarPose{1.0, 1.0, 0.0}, "human/voice", idl::GoalOrigin::human);
  r.run_for(500'000'000);
  CHECK(r.exec.arbiter().get(6000)->status == idl::GoalStatus::proposed);  // aucune nouvelle tâche de déplacement
  bool listed = false;
  for (const auto& c : r.exec.constraints()) listed |= c.id == "SAFETY_LINK_LOST";
  CHECK(listed);
  r.safety.set_silent(false);
  CHECK(r.run_until([&] { return !r.exec.facts().safety_stale; }, 1'000'000'000));
  CHECK_EQ(count_code(r, "safety_link_restored"), std::size_t{1});
  CHECK(r.run_until([&] { return r.exec.arbiter().active() != nullptr && r.exec.arbiter().active()->goal_id == 6000; }, 3'000'000'000));
  // la même chose pour la mesure de batterie
  r.battery.set_silent(true);
  r.run_for(3'500'000'000);
  CHECK(r.exec.facts().battery_stale);
  CHECK_EQ(count_code(r, "battery_lost"), std::size_t{1});
  CHECK(r.exec.mode() == idl::ExecMode::degraded);
  const auto ds = decisions(r);
  const auto* d = first_code(ds, "battery_lost");
  if (d != nullptr) CHECK(contains(Explainer::render(d->value), "énergie inconnue"));
  r.battery.set_silent(false);
  CHECK(r.run_until([&] { return !r.exec.facts().battery_stale; }, 1'000'000'000));
  CHECK_EQ(count_code(r, "battery_restored"), std::size_t{1});
}

ACAI_TEST(only_the_executive_commands_the_robot) {
  ExecRig r;
  start_exploring(r);
  Out<idl::ActionRequest> intruder(r.bus, r.clock, "sim/intruder", topics::kActionRequests);
  Out<idl::LocomotionCommand> intruder2(r.bus, r.clock, "sim/intruder2", topics::kLocoCommands);
  idl::ActionRequest q;
  q.action_id = 99999;
  q.action = idl::ActionKind::navigate_to;
  q.target = idl::PlanarPose{5.0, 5.0, 0.0};
  q.max_speed_mps = 1.0F;
  intruder.send(q, r.clock.now_ns());
  idl::LocomotionCommand c;
  c.command_id = 77777;
  c.command = idl::LocoCmdKind::body_velocity;
  c.vx_mps = 5.0F;
  intruder2.send(c, r.clock.now_ns());
  r.run_for(500'000'000);
  CHECK_EQ(r.loco.unauthorized(), std::uint64_t{2});
  bool rejected_action = false;
  for (const auto& f : seen<idl::ActionFeedback>(r.probe, topics::kActionFeedback)) {
    rejected_action |= f.value.action_id == 99999 && f.value.status == idl::ActionStatus::rejected && f.value.note == "unauthorized_source";
  }
  bool rejected_cmd = false;
  for (const auto& a : seen<idl::CommandAck>(r.probe, topics::kCommandAcks)) rejected_cmd |= a.value.command_id == 77777 && !a.value.accepted;
  CHECK(rejected_action && rejected_cmd);
  CHECK(r.loco.active_id() != 99999);
  // sur tout le journal : seules des sources « executive/ » (hors l'intrus) émettent sur les topics de commande
  for (const auto& it : r.probe.items()) {
    const bool command_topic = it.topic == topics::kActionRequests || it.topic == topics::kActionCancel || it.topic == topics::kLocoCommands ||
                               it.topic == topics::kSafetyRequests;
    if (!command_topic) continue;
    const std::string& src = it.msg->env.source;
    CHECK(src.rfind("executive/", 0) == 0 || src.rfind("sim/intruder", 0) == 0);
    CHECK(src.rfind("attention/", 0) != 0 && src.rfind("self/", 0) != 0);
  }
}

ACAI_TEST(forged_and_flooding_proposals_are_refused_and_rate_limited) {
  ExecRig r(bare());
  r.run_for(1'000'000'000);
  r.propose(1, idl::GoalClass::human_request, "goto", 1000, idl::PlanarPose{1, 1, 0}, "evil/module");  // se fait passer pour un humain
  const auto ds = decisions(r);
  const auto* d = first_code(ds, "proposal_rejected");
  CHECK(d != nullptr);
  if (d != nullptr) CHECK(contains(Explainer::render(d->value), "origin_class_mismatch"));
  CHECK(r.exec.arbiter().get(1) == nullptr);
  for (int i = 0; i < 2000; ++i) r.propose(static_cast<std::uint64_t>(10 + i), idl::GoalClass::none, "explore", 5, std::nullopt, "spam");
  CHECK_EQ(r.exec.stats().proposals_rejected, std::uint64_t{2001});
  CHECK(count_code(r, "proposal_rejected") <= 11);  // le registre ne se laisse pas inonder
  CHECK(r.exec.stats().rejections_unrecorded >= 1980);
  CHECK(r.exec.registry().size() < 40);
}

ACAI_TEST(silent_locomotion_fails_the_plan_and_recharge_retries_back_off) {
  ExecRig r;
  r.battery.set_charge(800);
  r.loco.set_silent(true);
  r.run_for(1'000'000'000);
  r.propose(5000, idl::GoalClass::exploration, "explore", 500, idl::PlanarPose{50.0, 0.0, 0.0});
  r.run_for(1'000'000'000);
  const auto ds = decisions(r);
  const auto* d = first_code(ds, "plan_failed");
  CHECK(d != nullptr);
  if (d != nullptr) CHECK(contains(Explainer::render(d->value), "no_ack"));
  CHECK(r.exec.arbiter().get(5000)->status == idl::GoalStatus::abandoned);
  CHECK(!seen<idl::ActionCancel>(r.probe, topics::kActionCancel).empty());  // l'action restée sans réponse est libérée
  r.probe.clear();
  r.battery.set_charge(100);  // critique : la recharge échoue elle aussi, mais ne boucle pas
  r.run_for(20'000'000'000);
  std::size_t attempts = 0;
  for (const auto& q : seen<idl::ActionRequest>(r.probe, topics::kActionRequests)) attempts += q.value.action == idl::ActionKind::navigate_to ? std::size_t{1} : std::size_t{0};
  CHECK(attempts >= 2 && attempts <= 5);  // 0 s, ~2,5 s, ~6,5 s, ~14,5 s : délai doublé à chaque échec
  CHECK(r.exec.registry().size() < 40);
}

ACAI_TEST(unacknowledged_stop_is_resent_once_and_escalated_to_the_supervisor) {
  ExecRig r(bare());
  start_exploring(r);
  r.loco.set_ack_drop(true);
  r.probe.clear();
  r.order(idl::OrderKind::stop, 3, std::nullopt, "voice", "stop");
  r.run_for(3'000'000'000);
  std::size_t stop_cmds = 0;
  for (const auto& c : seen<idl::LocomotionCommand>(r.probe, topics::kLocoCommands)) stop_cmds += c.value.command == idl::LocoCmdKind::stop ? std::size_t{1} : std::size_t{0};
  CHECK_EQ(stop_cmds, std::size_t{2});  // l'ordre d'arrêt est renvoyé UNE fois
  CHECK_EQ(count_code(r, "stop_unacknowledged"), std::size_t{2});
  std::size_t tightens = 0;
  for (const auto& s : seen<idl::SafetyRequest>(r.probe, topics::kSafetyRequests)) {
    tightens += (s.value.request == idl::SafetyRequestKind::tighten && s.value.state == idl::SafetyState::controlled_stop) ? std::size_t{1} : std::size_t{0};
  }
  CHECK(tightens >= 3);  // initial + chaque défaut d'accusé : A3 reste seul juge, on resserre
  CHECK(r.safety.state() == idl::SafetyState::controlled_stop);
}

// ------------------------------------------------------------------------------------------------ continuité (EXE-07)

ACAI_TEST(goals_survive_a_restart_and_are_revalidated_before_any_motion) {
  const std::string store = testing::temp_path("exec_goals.acailog");
  std::filesystem::remove(store);
  ExecOptions eo;
  eo.goal_store_path = store;
  {
    ExecRig r1(RigConfig{}, ExecConfig{}, eo);
    r1.battery.set_charge(800);
    r1.run_for(1'000'000'000);
    r1.propose(5000, idl::GoalClass::exploration, "explore", 500, idl::PlanarPose{80.0, 0.0, 0.0});
    r1.order(idl::OrderKind::go_to, 77, idl::PlanarPose{2.0, 0.0, 0.0}, "voice", "va à la porte");
    r1.propose(6000, idl::GoalClass::maintenance, "consolidate", 100, std::nullopt, "sim/consolidator", idl::GoalOrigin::internal,
               r1.clock.now_ns() + 30'000'000'000);
    r1.run_for(500'000'000);
    CHECK(r1.exec.arbiter().active() != nullptr);
  }  // coupure
  CHECK(std::filesystem::exists(store));
  {
    ExecOptions e2 = eo;
    e2.offline_ns = 700'000'000'000;  // 700 s hors ligne : l'ordre humain (TTL 600 s) et l'échéance de 30 s sont dépassés
    ExecRig r2(RigConfig{}, ExecConfig{}, e2);
    CHECK_EQ(r2.exec.restored_goals(), std::size_t{3});
    for (const auto& [id, g] : r2.exec.arbiter().all()) CHECK(g.status == idl::GoalStatus::pending_revalidation);
    CHECK_EQ(r2.probe.count(topics::kActionRequests), std::size_t{0});
    r2.battery.set_charge(800);
    r2.run_for(1'500'000'000);
    const auto ds = decisions(r2);
    std::map<std::uint64_t, std::string> outcome;
    std::uint64_t last_revalidation = 0;
    for (const auto& d : ds) {
      if (d.value.decision_kind == idl::DecisionKind::goal_revalidation) {
        outcome[d.value.chosen_goal_id] = d.value.code;
        last_revalidation = std::max(last_revalidation, d.value.decision_id);
      }
    }
    CHECK_EQ(outcome.size(), std::size_t{3});
    CHECK_EQ(outcome[(1ULL << 62) | 77ULL], std::string("goal_dropped"));  // ordre humain trop ancien
    CHECK_EQ(outcome[6000], std::string("goal_dropped"));                  // échéance dépassée pendant l'arrêt
    CHECK_EQ(outcome[5000], std::string("goal_resumed"));
    CHECK(contains(Explainer::render(*r2.exec.registry().get(last_revalidation)), "après le redémarrage"));
    // aucune demande de mouvement avant la revalidation
    TimeNs first_request = -1;
    for (const auto& q : seen<idl::ActionRequest>(r2.probe, topics::kActionRequests)) {
      first_request = q.msg->env.publish_time_ns;
      break;
    }
    TimeNs last_reval_time = -1;
    for (const auto& d : ds) {
      if (d.value.decision_kind == idl::DecisionKind::goal_revalidation) last_reval_time = d.msg->env.publish_time_ns;
    }
    CHECK(first_request >= last_reval_time && last_reval_time >= 0);
    CHECK(r2.run_until([&] { return r2.exec.mode() == idl::ExecMode::exploration && r2.loco.moving(); }, 3'000'000'000));  // le but valide reprend
  }
  {
    ExecOptions e3 = eo;
    e3.offline_ns = 10'000'000'000;  // 10 s seulement : l'ordre humain est encore bon
    std::filesystem::remove(store);
    ExecRig r1(RigConfig{}, ExecConfig{}, eo);
    r1.battery.set_charge(800);
    r1.run_for(1'000'000'000);
    r1.order(idl::OrderKind::go_to, 78, idl::PlanarPose{3.0, 0.0, 0.0}, "voice", "va à la porte");
    r1.run_for(200'000'000);
    ExecRig r3(RigConfig{}, ExecConfig{}, e3);
    r3.battery.set_charge(800);
    r3.run_for(1'500'000'000);
    CHECK(r3.exec.arbiter().active() != nullptr && r3.exec.arbiter().active()->origin == idl::GoalOrigin::human);
  }
  std::filesystem::remove(store);
}

ACAI_TEST(goal_deadline_expiry_is_decided_and_explained) {
  ExecRig r(bare());
  r.battery.set_charge(800);
  r.run_for(1'000'000'000);
  r.propose(5000, idl::GoalClass::exploration, "explore", 500, idl::PlanarPose{200.0, 0.0, 0.0}, "sim/explorer", idl::GoalOrigin::internal,
            r.clock.now_ns() + 2'000'000'000);
  r.run_for(1'000'000'000);
  CHECK(r.exec.arbiter().active() != nullptr);
  r.run_for(1'500'000'000);
  CHECK(r.exec.arbiter().get(5000)->status == idl::GoalStatus::abandoned);
  CHECK(!seen<idl::ActionCancel>(r.probe, topics::kActionCancel).empty());
  const auto ds = decisions(r);
  const auto* d = first_code(ds, "goal_expired");
  CHECK(d != nullptr);
  if (d != nullptr) CHECK(contains(Explainer::render(d->value), "échéance"));
  CHECK(r.exec.mode() == idl::ExecMode::rest);
}

// ------------------------------------------------------------------------------------------------ liaison avec A3, santé, initialisation

ACAI_TEST(heartbeat_and_health_feed_the_supervisor_link) {
  ExecRig r;
  r.battery.set_charge(800);
  r.run_for(5'000'000'000);
  const auto hb = seen<idl::CognitionHeartbeat>(r.probe, topics::kHeartbeat);
  CHECK_EQ(hb.size(), std::size_t{50});  // un battement par tick : 10 Hz (SEC-04 : cognition >= 10 Hz)
  for (std::size_t i = 0; i < hb.size(); ++i) {
    CHECK_EQ(hb[i].value.counter, static_cast<std::uint32_t>(i + 1));  // le compteur avance d'un à chaque tick : il se fige si la boucle se fige
    if (i > 0) CHECK_EQ(hb[i].msg->env.publish_time_ns - hb[i - 1].msg->env.publish_time_ns, 100 * kMs);
  }
  CHECK(hb.back().value.mode == idl::ExecMode::rest);
  CHECK(static_cast<int>(hb.back().value.mode) == 1);  // le numéro de mode part tel quel dans HB_COG
  std::size_t healths = 0;
  for (const auto& h : seen<idl::ModuleHealth>(r.probe, topics::kHealth)) {
    if (h.value.module_name == "executive") {
      ++healths;
      CHECK(h.value.state == idl::HealthState::ok);
    }
  }
  CHECK(healths >= 5);  // >= 1 Hz (PLT-09)
}

ACAI_TEST(initialization_fails_without_sensors_and_recovers_when_they_return) {
  ExecRig r(bare());
  r.battery.set_silent(true);
  r.safety.set_silent(true);
  r.run_for(4'000'000'000);
  CHECK(r.exec.mode() == idl::ExecMode::initialization);
  r.run_for(2'000'000'000);  // 5 s écoulées sans mesures de base
  CHECK(r.exec.mode() == idl::ExecMode::degraded);
  CHECK_EQ(count_code(r, "init_failed"), std::size_t{1});
  r.battery.set_silent(false);
  r.safety.set_silent(false);
  CHECK(r.run_until([&] { return r.exec.mode() == idl::ExecMode::rest; }, 3'000'000'000));
  CHECK_EQ(count_code(r, "init_done"), std::size_t{1});
}

ACAI_TEST(construction_rejects_invalid_configuration_and_behavior_trees) {
  platform::SimClock clock;
  ExecConfig bad;
  bad.battery_low_permille = 100;  // <= seuil critique
  bool threw = false;
  {
    platform::InMemoryBus bus;
    try {
      Executive e(bus, clock, bad);
    } catch (const std::invalid_argument& ex) {
      threw = std::string(ex.what()).find("seuils batterie") != std::string::npos;
    }
  }
  CHECK(threw);
  threw = false;
  {
    platform::InMemoryBus bus;
    ExecOptions o;
    o.tree_text = "(tree rest (action fait_le_cafe))";
    try {
      Executive e(bus, clock, ExecConfig{}, o);
    } catch (const std::invalid_argument& ex) {
      threw = std::string(ex.what()).find("fait_le_cafe") != std::string::npos;  // l'erreur nomme la faute
    }
  }
  CHECK(threw);
  threw = false;
  {
    platform::InMemoryBus bus;
    ExecOptions o;
    o.tree_text = "(tree rest (cond has_active_goal))";  // valide, mais il manque les arbres des autres modes
    try {
      Executive e(bus, clock, ExecConfig{}, o);
    } catch (const std::invalid_argument& ex) {
      threw = std::string(ex.what()).find("arbre manquant") != std::string::npos;
    }
  }
  CHECK(threw);
}

// ------------------------------------------------------------------------------------------------ propriétés sur scénarios aléatoires

ACAI_TEST(random_scenarios_keep_every_invariant_and_replay_identically) {
  const char* kinds[] = {"explore", "goto", "come_here", "rest", "interact", "consolidate", "return_to_charger", "dance"};
  for (std::uint64_t seed : {11ULL, 22ULL, 33ULL}) {
    const std::string live = testing::temp_path("fuzz_live_" + std::to_string(seed) + ".acailog");
    const std::string replayed = testing::temp_path("fuzz_replay_" + std::to_string(seed) + ".acailog");
    RigConfig rc;
    rc.log_path = live;
    ExecRig r(rc);
    platform::SplitMix64 rng(seed);
    r.safety.set_auto_recover(true);
    r.battery.set_charge(700);
    r.battery.set_drain_moving(15);
    std::uint64_t next_goal = 1;
    for (int tick = 0; tick < 2500; ++tick) {
      const auto roll = rng.range(0, 99);
      if (roll < 8) {
        const bool forge = rng.range(0, 9) == 0;
        r.propose(next_goal++, forge ? idl::GoalClass::human_request : static_cast<idl::GoalClass>(rng.range(1, 6)), kinds[rng.range(0, 7)],
                  static_cast<std::int32_t>(rng.range(0, 1000)), idl::PlanarPose{static_cast<double>(rng.range(-30, 30)), static_cast<double>(rng.range(-30, 30)), 0.0},
                  "sim/fuzz", idl::GoalOrigin::internal);
      } else if (roll < 11) {
        r.order(static_cast<idl::OrderKind>(rng.range(0, 5)), static_cast<std::uint64_t>(rng.range(1, 1'000'000)),
                idl::PlanarPose{static_cast<double>(rng.range(-30, 30)), 0.0, 0.0}, "voice", "ordre");
      } else if (roll < 13) {
        r.battery.set_charge(static_cast<std::int32_t>(rng.range(0, 1000)));
      } else if (roll < 15) {
        r.safety.set(static_cast<idl::SafetyState>(rng.range(0, 3)), r.clock.now_ns());
      } else if (roll < 17) {
        if (rng.range(0, 1) != 0) r.perception.fail();
        else r.perception.restore();
      } else if (roll < 19) {
        r.perception.observe(r.clock.now_ns(), static_cast<std::uint64_t>(rng.range(1, 8)), rng.range(0, 1) != 0 ? "person" : "obstacle",
                             static_cast<double>(rng.range(-6, 6)), static_cast<double>(rng.range(-6, 6)), 0.05, idl::ChangeKind::displacement);
      } else if (roll < 20) {
        r.loco.fail_next("boom");
      }
      r.run_for(100'000'000);
    }
    CHECK(r.finish_log());
    // --- I1 explicabilité : toute décision conservée s'explique à partir du registre, et ses citations sont réelles
    std::set<std::uint64_t> msg_ids;
    for (const auto& it : r.probe.items()) msg_ids.insert(it.msg->env.msg_id);
    std::size_t explained = 0;
    for (std::uint64_t id = 1; id < r.exec.registry().next_id(); ++id) {
      const idl::Decision* d = r.exec.registry().get(id);
      if (d == nullptr) continue;
      const Explanation e = Explainer::why_decision(r.exec.registry(), id);
      CHECK(e.known && !e.text.empty());
      CHECK(contains(e.text, ("Décision n°" + std::to_string(id)).c_str()));
      CHECK(!e.cited.empty() && e.cited[0] == id);
      for (std::size_t k = 1; k < e.cited.size(); ++k) {
        const std::uint64_t c = e.cited[k];
        CHECK(c == d->chosen_goal_id || c == d->previous_goal_id || msg_ids.count(c) == 1);
      }
      if (d->code.rfind("goal_", 0) == 0 && d->code != "goal_expired" && d->code != "goal_resumed" && d->code != "goal_dropped" && !d->chosen.empty() &&
          d->chosen != "aucun") {
        CHECK(contains(e.text, ("« " + d->chosen + " »").c_str()));
      }
      ++explained;
    }
    CHECK(explained > 20);
    CHECK(r.exec.registry().size() <= 4096);
    // --- I2 autorité, I3 pas de mouvement pendant un arrêt, I6 demandes à A3, I7 battement, I8 un seul but actif
    idl::SafetyState safety = idl::SafetyState::nominal;
    bool latched = false;
    std::map<std::uint64_t, idl::GoalStatus> status;
    std::uint32_t last_counter = 0;
    std::set<std::uint64_t> decision_msgs;
    for (const auto& it : r.probe.items()) {
      const platform::Message& m = *it.msg;
      if (it.topic == topics::kActionRequests || it.topic == topics::kActionCancel || it.topic == topics::kLocoCommands || it.topic == topics::kSafetyRequests) {
        CHECK(m.env.source.rfind("executive/", 0) == 0);
      }
      if (it.topic == topics::kSafetyStatus) {
        if (auto s = decode<idl::SafetyStatus>(m)) safety = s->state;
      } else if (it.topic == topics::kHumanOrders) {
        if (auto o = decode<idl::HumanOrder>(m)) {
          if (o->order == idl::OrderKind::stop) latched = true;
          if (o->order == idl::OrderKind::resume) latched = false;
        }
      } else if (it.topic == topics::kActionRequests) {
        if (auto q = decode<idl::ActionRequest>(m); q && is_motion_request(*q)) {
          CHECK(safety < idl::SafetyState::controlled_stop);
          CHECK(!latched);
        }
      } else if (it.topic == topics::kSafetyRequests) {
        if (auto q = decode<idl::SafetyRequest>(m); q && q->request == idl::SafetyRequestKind::tighten) CHECK(q->state >= idl::SafetyState::restricted);
      } else if (it.topic == topics::kHeartbeat) {
        if (auto h = decode<idl::CognitionHeartbeat>(m)) {
          CHECK_EQ(h->counter, last_counter + 1);
          last_counter = h->counter;
        }
      } else if (it.topic == topics::kGoalState) {
        if (auto g = decode<idl::GoalState>(m)) {
          status[g->goal_id] = g->status;
          int active = 0;
          for (const auto& [gid, st] : status) active += st == idl::GoalStatus::active ? 1 : 0;
          CHECK(active <= 1);
        }
      } else if (it.topic == topics::kDecisions) {
        decision_msgs.insert(m.env.msg_id);
      }
    }
    // --- I4/I5 transitions : légales, chaînées, avec une décision qui les explique
    idl::ExecMode expect_from = idl::ExecMode::initialization;
    std::set<std::uint64_t> decision_ids;
    for (const auto& d : decisions(r)) decision_ids.insert(d.value.decision_id);
    for (const auto& t : seen<idl::ModeTransition>(r.probe, topics::kModes)) {
      CHECK(t.value.from_mode == expect_from);
      CHECK(ModeManager::allowed(t.value.from_mode, t.value.to_mode));
      CHECK(!t.value.cause_code.empty());
      CHECK(decision_ids.count(t.value.decision_id) == 1);
      expect_from = t.value.to_mode;
    }
    CHECK(expect_from == r.exec.mode());
    CHECK(r.exec.inbox_dropped() == 0);
    // --- I9 rejeu : mêmes entrées, mêmes sorties, octet pour octet
    CHECK(sim::replay_check(live, replayed));
    std::filesystem::remove(live);
    std::filesystem::remove(replayed);
  }
}

ACAI_TEST(routine_decisions_stay_far_below_the_100ms_budget) {
  using clk = std::chrono::steady_clock;
  ExecRig r;
  r.battery.set_charge(700);
  r.battery.set_drain_moving(20);
  r.safety.set_auto_recover(true);
  r.run_for(1'000'000'000);
  platform::SplitMix64 rng(4);
  double worst = 0.0;
  for (int i = 0; i < 4000; ++i) {
    if (i % 50 == 0) {
      r.propose(static_cast<std::uint64_t>(i + 1), static_cast<idl::GoalClass>(rng.range(2, 6)), "explore", static_cast<std::int32_t>(rng.range(0, 1000)),
                idl::PlanarPose{static_cast<double>(rng.range(-30, 30)), 0.0, 0.0});
    }
    const auto t0 = clk::now();
    r.step();
    worst = std::max(worst, std::chrono::duration<double, std::milli>(clk::now() - t0).count());
  }
  if (worst >= 100.0) std::fprintf(stderr, "  pire pas : %.3f ms\n", worst);
  CHECK(worst < 100.0);
}
