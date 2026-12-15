// Briques de décision de l'exécutif : registre, arbitre, modes, règles, planificateur, exécuteur de plan, persistance des buts.
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "../testing.hpp"
#include "acai/executive/decision_registry.hpp"
#include "acai/executive/goal_arbiter.hpp"
#include "acai/executive/goal_store.hpp"
#include "acai/executive/mode_manager.hpp"
#include "acai/executive/plan_executor.hpp"
#include "acai/executive/planner.hpp"
#include "acai/executive/rules.hpp"
#include "acai/platform/prng.hpp"
#include "acai/sim/g2_scenarios.hpp"

using namespace acai;
using namespace acai::executive;
using idl::GoalClass;
using idl::GoalStatus;

namespace {

idl::GoalProposal prop(std::uint64_t id, GoalClass c, const char* kind, std::int32_t util, const char* proposer = "p",
                       idl::GoalOrigin origin = idl::GoalOrigin::internal) {
  idl::GoalProposal p;
  p.goal_id = id;
  p.goal_class = c;
  p.kind = kind;
  p.utility_permille = util;
  p.proposer = proposer;
  p.origin = origin;
  return p;
}

const idl::ScoredOption* option(const Evaluation& ev, std::uint64_t id) {
  for (const auto& o : ev.options) {
    if (o.goal_id == id) return &o;
  }
  return nullptr;
}

}  // namespace

// ------------------------------------------------------------------------------------------------ registre

ACAI_TEST(registry_records_queries_and_evicts) {
  DecisionRegistry reg(3);
  CHECK(reg.latest() == nullptr);
  CHECK(reg.get(1) == nullptr);
  for (int i = 1; i <= 5; ++i) {
    idl::Decision d;
    d.decision_kind = i % 2 == 0 ? idl::DecisionKind::mode_change : idl::DecisionKind::goal_arbitration;
    d.time_ns = i * 1000;
    d.chosen_goal_id = static_cast<std::uint64_t>(10 + i);
    d.previous_goal_id = static_cast<std::uint64_t>(10 + i - 1);
    CHECK_EQ(reg.record(d), static_cast<std::uint64_t>(i));  // identifiants consécutifs, jamais réutilisés
  }
  CHECK_EQ(reg.size(), std::size_t{3});
  CHECK_EQ(reg.evicted(), std::uint64_t{2});
  CHECK(reg.get(1) == nullptr && reg.get(2) == nullptr);  // les plus anciens sont évincés
  CHECK(reg.get(3) != nullptr && reg.get(5) != nullptr);
  CHECK_EQ(reg.latest()->decision_id, std::uint64_t{5});
  CHECK_EQ(reg.latest_for_goal(14)->decision_id, std::uint64_t{5});  // 14 est choisi en 4 et précédent en 5 : la plus récente est 5
  CHECK_EQ(reg.latest_for_goal(13)->decision_id, std::uint64_t{4});  // précédent en 4 (la décision 3 l'avait choisi, mais 4 est plus récente)
  CHECK_EQ(reg.latest_for_goal(15)->decision_id, std::uint64_t{5});
  CHECK(reg.latest_for_goal(999) == nullptr);
  CHECK_EQ(reg.between(3000, 4000).size(), std::size_t{2});
  CHECK_EQ(reg.by_kind(idl::DecisionKind::mode_change).size(), std::size_t{1});  // seule la n°4 est restée parmi les 3 dernières
  CHECK_EQ(reg.next_id(), std::uint64_t{6});
}

ACAI_TEST(registry_is_rebuilt_from_the_recording) {
  const std::string path = testing::temp_path("registry.acailog");
  {
    platform::SimClock clock;
    platform::InMemoryBus bus;
    platform::LogWriter w(path);
    platform::Recorder rec(bus, w);
    Out<idl::Decision> out(bus, clock, topics::kSrcDecisions, topics::kDecisions);
    Out<idl::BatteryState> other(bus, clock, "x/other", topics::kBattery);  // bruit : ne doit pas être rechargé
    for (std::uint64_t i = 1; i <= 7; ++i) {
      idl::Decision d;
      d.decision_id = i;
      d.code = "c" + std::to_string(i);
      d.time_ns = static_cast<TimeNs>(i);
      out.send(d, 0);
      other.send(idl::BatteryState{}, 0);
    }
    w.sync();
    w.close();
  }
  DecisionRegistry reg(100);
  CHECK_EQ(reg.load_from_log(path), std::size_t{7});
  CHECK_EQ(reg.next_id(), std::uint64_t{8});  // la numérotation continue après le plus grand
  CHECK(reg.get(4) != nullptr && reg.get(4)->code == "c4");
  CHECK_EQ(reg.load_from_log(path), std::size_t{0});  // idempotent
  CHECK_EQ(reg.load_from_log("/nonexistent/path.acailog"), std::size_t{0});
  std::filesystem::remove(path);
}

// ------------------------------------------------------------------------------------------------ arbitre

ACAI_TEST(arbiter_class_dominates_then_utility) {
  GoalArbiter a;
  CHECK(a.submit(prop(1, GoalClass::exploration, "explore", 500), 0).empty());
  CHECK(a.submit(prop(2, GoalClass::exploration, "explore", 900), 0).empty());
  CHECK(a.submit(prop(3, GoalClass::human_request, "goto", 100, "human/voice", idl::GoalOrigin::human), 0).empty());
  Evaluation ev = a.evaluate({}, 0);
  CHECK_EQ(ev.chosen_id, std::uint64_t{3});  // une classe plus prioritaire passe devant, même avec une utilité faible
  CHECK(ev.changed);
  CHECK_EQ(option(ev, 1)->verdict, std::string("lower_class"));
  CHECK_EQ(option(ev, 3)->verdict, std::string("chosen"));
  CHECK(a.withdraw(3, "done"));
  ev = a.evaluate({}, 10 * kMs);
  CHECK_EQ(ev.chosen_id, std::uint64_t{2});  // à classe égale : la plus grande utilité
  CHECK_EQ(a.get(3)->status, GoalStatus::abandoned);
  CHECK_EQ(a.get(1)->status, GoalStatus::proposed);
}

ACAI_TEST(arbiter_hysteresis_commitment_and_margin) {
  ArbiterParams pr;
  pr.min_commit_ms = 3000;
  pr.switch_margin = 150;
  GoalArbiter a(pr);
  a.submit(prop(1, GoalClass::exploration, "explore", 500), 0);
  CHECK_EQ(a.evaluate({}, 0).chosen_id, std::uint64_t{1});
  a.submit(prop(2, GoalClass::exploration, "explore", 700), 1000 * kMs);  // +200, mais engagement de 1 s seulement
  Evaluation ev = a.evaluate({}, 1000 * kMs);
  CHECK_EQ(ev.chosen_id, std::uint64_t{1});
  CHECK(!ev.changed);
  CHECK_EQ(option(ev, 2)->verdict, std::string("hysteresis"));
  a.submit(prop(2, GoalClass::exploration, "explore", 600), 3500 * kMs);  // engagement tenu, mais +100 < marge
  CHECK_EQ(a.evaluate({}, 3500 * kMs).chosen_id, std::uint64_t{1});
  a.submit(prop(2, GoalClass::exploration, "explore", 700), 3600 * kMs);  // engagement tenu ET +200 >= marge
  ev = a.evaluate({}, 3600 * kMs);
  CHECK_EQ(ev.chosen_id, std::uint64_t{2});
  CHECK(ev.changed);
  CHECK_EQ(a.get(1)->status, GoalStatus::suspended);  // remplacé, pas perdu
  a.submit(prop(3, GoalClass::critical_constraint, "return_to_charger", 10), 3700 * kMs);  // classe supérieure : tout de suite
  CHECK_EQ(a.evaluate({}, 3700 * kMs).chosen_id, std::uint64_t{3});
}

ACAI_TEST(arbiter_does_not_oscillate_under_noisy_utilities) {
  GoalArbiter a;  // 3 s d'engagement, marge 150
  platform::SplitMix64 rng(77);
  std::vector<TimeNs> switches;
  std::uint64_t last = 0;
  for (TimeNs t = 0; t <= 60'000 * kMs; t += 100 * kMs) {
    a.submit(prop(1, GoalClass::exploration, "explore", static_cast<std::int32_t>(600 + rng.range(-150, 150))), t);
    a.submit(prop(2, GoalClass::exploration, "explore", static_cast<std::int32_t>(600 + rng.range(-150, 150))), t);
    const Evaluation ev = a.evaluate({}, t);
    if (ev.chosen_id != last) {
      switches.push_back(t);
      last = ev.chosen_id;
    }
  }
  CHECK(!switches.empty());
  CHECK(switches.size() <= 21);  // au plus un changement par durée d'engagement (3 s sur 60 s) + le démarrage
  for (std::size_t i = 2; i < switches.size(); ++i) CHECK(switches[i] - switches[i - 1] >= 3000 * kMs);
}

ACAI_TEST(arbiter_hard_constraints_abandon_or_suspend) {
  GoalArbiter a;
  a.submit(prop(1, GoalClass::exploration, "explore", 500), 0);
  a.submit(prop(2, GoalClass::human_request, "goto", 900, "human/voice", idl::GoalOrigin::human), 0);
  a.submit(prop(3, GoalClass::maintenance, "consolidate", 100), 0);
  Constraint energy;
  energy.id = "ENERGY_CRITICAL";
  energy.min_class_forbidden = 3;
  energy.motion_only = true;
  energy.abandons = true;
  energy.kinds_exempt = {"return_to_charger"};
  Evaluation ev = a.evaluate({energy}, 0);
  CHECK_EQ(a.get(1)->status, GoalStatus::abandoned);  // cause durable : abandonnés
  CHECK_EQ(a.get(2)->status, GoalStatus::abandoned);
  CHECK_EQ(ev.abandoned.size(), std::size_t{2});
  CHECK_EQ(ev.chosen_id, std::uint64_t{3});  // « consolidate » ne demande aucun déplacement : non concerné
  CHECK_EQ(option(ev, 1)->verdict, std::string("forbidden:ENERGY_CRITICAL"));
  CHECK(a.submit(prop(4, GoalClass::critical_constraint, "return_to_charger", 1000), 0).empty());
  ev = a.evaluate({energy}, 100 * kMs);
  CHECK_EQ(ev.chosen_id, std::uint64_t{4});  // le retour à la recharge est exempté et plus prioritaire
  Constraint stop;
  stop.id = "SAFETY_STOP";
  stop.min_class_forbidden = 1;
  stop.motion_only = true;  // cause temporaire : suspendus, pas abandonnés
  ev = a.evaluate({stop}, 200 * kMs);
  CHECK_EQ(a.get(4)->status, GoalStatus::suspended);
  CHECK(a.get(4)->status != GoalStatus::abandoned);
  CHECK_EQ(ev.chosen_id, std::uint64_t{3});
  ev = a.evaluate({}, 300 * kMs);  // la contrainte disparaît : le but suspendu redevient candidat et reprend
  CHECK_EQ(ev.chosen_id, std::uint64_t{4});
}

ACAI_TEST(arbiter_restricted_state_blocks_only_new_motion_goals) {
  GoalArbiter a;
  a.submit(prop(1, GoalClass::exploration, "explore", 500), 0);
  CHECK_EQ(a.evaluate({}, 0).chosen_id, std::uint64_t{1});
  Constraint restricted;
  restricted.id = "SAFETY_RESTRICTED";
  restricted.min_class_forbidden = 1;
  restricted.motion_only = true;
  restricted.only_new = true;
  a.submit(prop(2, GoalClass::human_request, "goto", 1000, "human/voice", idl::GoalOrigin::human), 10 * kMs);
  const Evaluation ev = a.evaluate({restricted}, 10 * kMs);
  CHECK_EQ(ev.chosen_id, std::uint64_t{1});  // le but en cours continue
  CHECK_EQ(a.get(2)->status, GoalStatus::proposed);  // la nouvelle tâche dynamique n'est pas lancée (SEC-03)
  CHECK_EQ(option(ev, 2)->verdict, std::string("forbidden:SAFETY_RESTRICTED"));
}

ACAI_TEST(arbiter_validates_proposals) {
  ArbiterParams pr;
  pr.max_goals = 3;
  GoalArbiter a(pr);
  const TimeNs now = 1000;
  CHECK_EQ(a.submit(prop(0, GoalClass::exploration, "explore", 1), now), std::string("goal_id_zero"));
  CHECK_EQ(a.submit(prop(1, GoalClass::none, "explore", 1), now), std::string("invalid_class"));
  CHECK_EQ(a.submit(prop(1, static_cast<GoalClass>(9), "explore", 1), now), std::string("invalid_class"));
  CHECK_EQ(a.submit(prop(1, GoalClass::exploration, "explore", -1), now), std::string("utility_out_of_range"));
  CHECK_EQ(a.submit(prop(1, GoalClass::exploration, "explore", 1001), now), std::string("utility_out_of_range"));
  CHECK_EQ(a.submit(prop(1, GoalClass::exploration, "", 5), now), std::string("invalid_kind"));
  CHECK_EQ(a.submit(prop(1, GoalClass::exploration, "explore", 5, ""), now), std::string("invalid_proposer"));
  // un module interne ne peut pas se faire passer pour un humain en choisissant la classe, ni l'inverse
  CHECK_EQ(a.submit(prop(1, GoalClass::human_request, "goto", 5), now), std::string("origin_class_mismatch"));
  CHECK_EQ(a.submit(prop(1, GoalClass::exploration, "explore", 5, "p", idl::GoalOrigin::human), now), std::string("origin_class_mismatch"));
  idl::GoalProposal late = prop(1, GoalClass::exploration, "explore", 5);
  late.deadline_ns = now;
  CHECK_EQ(a.submit(late, now), std::string("deadline_passed"));
  CHECK(a.submit(prop(1, GoalClass::exploration, "explore", 5, "alice"), now).empty());
  CHECK_EQ(a.submit(prop(1, GoalClass::exploration, "explore", 5, "bob"), now), std::string("id_conflict"));  // pas de vol d'identifiant
  CHECK(a.submit(prop(1, GoalClass::exploration, "explore", 9, "alice"), now).empty());                          // mise à jour par son propriétaire
  CHECK_EQ(a.get(1)->utility_permille, 9);
  CHECK(a.submit(prop(2, GoalClass::exploration, "explore", 5), now).empty());
  CHECK(a.submit(prop(3, GoalClass::exploration, "explore", 5), now).empty());
  CHECK_EQ(a.submit(prop(4, GoalClass::exploration, "explore", 5), now), std::string("too_many_goals"));
  a.withdraw(2, "x");
  CHECK(a.submit(prop(4, GoalClass::exploration, "explore", 5), now).empty());  // la place d'un but terminé se libère
  CHECK_EQ(a.submit(prop(2, GoalClass::exploration, "explore", 5), now), std::string("goal_closed"));
}

ACAI_TEST(arbiter_expires_goals_and_prunes_terminal_ones) {
  GoalArbiter a;
  idl::GoalProposal p = prop(1, GoalClass::exploration, "explore", 500);
  p.deadline_ns = 5000 * kMs;
  CHECK(a.submit(p, 0).empty());
  CHECK_EQ(a.evaluate({}, 1000 * kMs).chosen_id, std::uint64_t{1});
  const Evaluation ev = a.evaluate({}, 5000 * kMs);
  CHECK_EQ(ev.expired.size(), std::size_t{1});
  CHECK_EQ(ev.chosen_id, std::uint64_t{0});
  CHECK(ev.changed);
  CHECK_EQ(a.get(1)->reason, std::string("deadline"));
  for (std::uint64_t i = 10; i < 80; ++i) {
    a.submit(prop(i, GoalClass::exploration, "explore", 1), 6000 * kMs);
    a.withdraw(i, "x");
  }
  (void)a.take_dirty();
  a.prune_terminal(8);
  std::size_t terminal = 0;
  for (const auto& [id, g] : a.all()) terminal += is_terminal(g.status) ? std::size_t{1} : std::size_t{0};
  CHECK(terminal <= 8);
}

ACAI_TEST(arbiter_evaluation_is_deterministic) {
  const auto run = [] {
    GoalArbiter a;
    platform::SplitMix64 rng(5);
    std::vector<idl::ScoredOption> all;
    for (int i = 0; i < 200; ++i) {
      const auto id = static_cast<std::uint64_t>(rng.range(1, 6));
      a.submit(prop(id, static_cast<GoalClass>(rng.range(2, 6)), "explore", static_cast<std::int32_t>(rng.range(0, 1000)),
                    "p", idl::GoalOrigin::internal),
               i * 100 * kMs);
      const Evaluation ev = a.evaluate({}, i * 100 * kMs);
      all.insert(all.end(), ev.options.begin(), ev.options.end());
    }
    return all;
  };
  CHECK(run() == run());
}

ACAI_TEST(arbiter_restore_rebases_times_and_requires_revalidation) {
  GoalArbiter a;
  idl::GoalState keep;
  keep.goal_id = 7;
  keep.goal_class = GoalClass::human_request;
  keep.origin = idl::GoalOrigin::human;
  keep.kind = "goto";
  keep.status = GoalStatus::active;
  keep.proposer = "human/voice";
  keep.created_ns = 400'000 * kMs;
  keep.deadline_ns = 1'000'000 * kMs;
  idl::GoalState done = keep;
  done.goal_id = 8;
  done.status = GoalStatus::achieved;
  // sauvegarde à t = 500 s (ancienne horloge) ; redémarrage : horloge neuve à 2 s, 90 s écoulées hors ligne
  CHECK_EQ(a.restore({keep, done}, 500'000 * kMs, 2000 * kMs, 90'000 * kMs), std::size_t{1});  // le but terminé n'est pas restauré
  const idl::GoalState* g = a.get(7);
  CHECK(g != nullptr);
  CHECK_EQ(g->status, GoalStatus::pending_revalidation);
  CHECK_EQ(2000 * kMs - g->created_ns, (100'000 + 90'000) * kMs);   // âge = 100 s à l'enregistrement + 90 s hors ligne
  CHECK_EQ(*g->deadline_ns, 2000 * kMs + (500'000 - 90'000) * kMs);  // restant = 500 s - 90 s hors ligne
  const Evaluation ev = a.evaluate({}, 3000 * kMs);
  CHECK_EQ(ev.chosen_id, std::uint64_t{0});  // pas candidat tant qu'il n'est pas revalidé
  CHECK(a.resolve_pending(7, true, "ok"));
  CHECK_EQ(a.evaluate({}, 4000 * kMs).chosen_id, std::uint64_t{7});
  CHECK(!a.resolve_pending(7, true, "ok"));  // plus en attente
}

// ------------------------------------------------------------------------------------------------ modes

ACAI_TEST(mode_table_is_exactly_the_specified_automaton) {
  using M = idl::ExecMode;
  const std::vector<M> all = {M::initialization, M::rest, M::exploration, M::interaction, M::travel, M::consolidation, M::degraded, M::safing};
  const auto active = [](M m) { return m == M::exploration || m == M::interaction || m == M::travel; };
  for (const M from : all) {
    for (const M to : all) {
      bool expected = false;
      if (from != to) {
        if (to == M::safing) {
          expected = true;  // EXE-01 : MISE EN SÉCURITÉ atteignable depuis tout mode
        } else if (from == M::initialization) {
          expected = to == M::rest || to == M::degraded;
        } else if (from == M::rest) {
          expected = active(to) || to == M::consolidation || to == M::degraded;
        } else if (active(from)) {
          expected = active(to) || to == M::rest || to == M::degraded;
        } else if (from == M::consolidation) {
          expected = active(to) || to == M::rest || to == M::degraded;
        } else {  // dégradé, mise en sécurité : on n'en sort que par REPOS
          expected = to == M::rest;
        }
      }
      if (ModeManager::allowed(from, to) != expected) std::fprintf(stderr, "  table : %d -> %d\n", static_cast<int>(from), static_cast<int>(to));
      CHECK_EQ(ModeManager::allowed(from, to), expected);
    }
  }
  CHECK(ModeManager::route(M::degraded, M::travel) == (std::vector<M>{M::rest, M::travel}));  // point de contrôle par REPOS
  CHECK(ModeManager::route(M::safing, M::exploration) == (std::vector<M>{M::rest, M::exploration}));
  CHECK(ModeManager::route(M::rest, M::travel) == (std::vector<M>{M::travel}));
  CHECK(ModeManager::route(M::travel, M::travel).empty());
  CHECK(ModeManager::route(M::initialization, M::consolidation) == (std::vector<M>{M::rest, M::consolidation}));
}

ACAI_TEST(mode_manager_journals_refusals_and_always_allows_safing) {
  ModeManager m;
  CHECK(m.current() == idl::ExecMode::initialization);
  ModeManager::Result r = m.request(idl::ExecMode::exploration, 10);  // interdit depuis l'initialisation
  CHECK(!r.applied);
  CHECK(!r.refusal.empty());
  CHECK_EQ(m.refusals(), std::uint64_t{1});
  CHECK(m.current() == idl::ExecMode::initialization);
  r = m.request(idl::ExecMode::initialization, 20);  // déjà dans ce mode : ni transition ni refus
  CHECK(!r.applied && r.refusal.empty());
  CHECK_EQ(m.refusals(), std::uint64_t{1});
  CHECK(m.request(idl::ExecMode::rest, 30).applied);
  CHECK_EQ(m.since(), TimeNs{30});
  CHECK(m.request(idl::ExecMode::safing, 40).applied);
  CHECK(!m.request(idl::ExecMode::travel, 50).applied);  // on ne sort de la mise en sécurité que par REPOS
  CHECK(m.request(idl::ExecMode::rest, 60).applied);
  CHECK_EQ(m.transitions(), std::uint64_t{3});
}

// ------------------------------------------------------------------------------------------------ règles

ACAI_TEST(rules_latches_have_hysteresis) {
  const ExecConfig cfg;
  Facts f;
  f.battery_known = true;
  f.charge_permille = 400;
  update_latches(f, cfg);
  CHECK(!f.low_latch && !f.critical_latch);
  f.charge_permille = 299;
  update_latches(f, cfg);
  CHECK(f.low_latch && !f.critical_latch);
  f.charge_permille = 149;
  update_latches(f, cfg);
  CHECK(f.critical_latch);
  f.charge_permille = 600;  // remontée partielle : les verrous tiennent jusqu'au seuil de reprise
  update_latches(f, cfg);
  CHECK(f.critical_latch && f.low_latch);
  f.charge_permille = 900;
  update_latches(f, cfg);
  CHECK(!f.critical_latch && !f.low_latch);
  f.charging = true;  // en charge : un niveau bas ne déclenche rien
  f.charge_permille = 100;
  update_latches(f, cfg);
  CHECK(!f.critical_latch && !f.low_latch);
  f.temp_c = 61.0F;
  update_latches(f, cfg);
  CHECK(f.thermal_latch);
  f.temp_c = 57.0F;
  update_latches(f, cfg);
  CHECK(f.thermal_latch);
  f.temp_c = 54.0F;
  update_latches(f, cfg);
  CHECK(!f.thermal_latch);
}

ACAI_TEST(rules_constraints_follow_the_facts) {
  const ExecConfig cfg;
  Facts f;
  f.battery_known = true;
  f.charge_permille = 800;
  CHECK(compute_constraints(f, cfg).empty());
  f.safety = idl::SafetyState::restricted;
  auto cs = compute_constraints(f, cfg);
  CHECK_EQ(cs.size(), std::size_t{1});
  CHECK_EQ(cs[0].id, std::string("SAFETY_RESTRICTED"));
  CHECK(cs[0].only_new && cs[0].motion_only);
  f.safety = idl::SafetyState::protective_stop;
  f.stop_latched = true;
  f.critical_latch = true;
  f.charge_permille = 140;
  f.vision_ok = false;
  f.low_latch = true;
  f.docked = true;
  cs = compute_constraints(f, cfg);
  std::vector<std::string> ids;
  for (const auto& c : cs) ids.push_back(c.id);
  CHECK((ids == std::vector<std::string>{"STOP_ORDER", "SAFETY_STOP", "ENERGY_CRITICAL", "VISION_LOST", "RECHARGING"}));
  for (const auto& c : cs) {
    if (c.id == "ENERGY_CRITICAL") {
      CHECK(c.abandons);
      CHECK(c.detail.find("14,0 %") != std::string::npos);  // les chiffres de l'explication viennent des faits
      CHECK(c.detail.find("15,0 %") != std::string::npos);
    }
  }
  idl::GoalState g;
  g.goal_class = GoalClass::exploration;
  g.kind = "return_to_charger";
  g.status = GoalStatus::proposed;
  Constraint energy;
  for (const auto& c : cs) {
    if (c.id == "ENERGY_CRITICAL") energy = c;
  }
  CHECK(!forbids(energy, g));  // le retour à la recharge n'est jamais exclu par l'énergie critique
  g.kind = "explore";
  CHECK(forbids(energy, g));
  g.goal_class = GoalClass::safety;  // classe 1 < 3 : hors d'atteinte de la contrainte d'énergie
  CHECK(!forbids(energy, g));
  g.goal_class = GoalClass::exploration;
  g.kind = "consolidate";  // pas de déplacement : non concerné
  CHECK(!forbids(energy, g));
}

ACAI_TEST(rules_recharge_advice_scales_with_the_deficit) {
  const ExecConfig cfg;
  Facts f;
  f.battery_known = true;
  CHECK(recharge_advice(f, cfg).kind == RechargeAdvice::Kind::none);
  f.low_latch = true;
  f.charge_permille = 300;
  auto a = recharge_advice(f, cfg);
  CHECK(a.kind == RechargeAdvice::Kind::low);
  CHECK_EQ(a.utility, 400);
  CHECK(a.goal_class == GoalClass::exploration);
  f.charge_permille = 250;
  CHECK_EQ(recharge_advice(f, cfg).utility, 900);
  f.charge_permille = 200;
  CHECK_EQ(recharge_advice(f, cfg).utility, 1000);  // borné
  f.critical_latch = true;
  a = recharge_advice(f, cfg);
  CHECK(a.kind == RechargeAdvice::Kind::critical && a.goal_class == GoalClass::critical_constraint && a.utility == 1000);
  f.docked = true;  // déjà à la base : rien à conseiller
  CHECK(recharge_advice(f, cfg).kind == RechargeAdvice::Kind::none);
}

// ------------------------------------------------------------------------------------------------ planificateur

ACAI_TEST(planner_methods_and_speed_caps) {
  ExecConfig cfg;
  TaskPlanner pl(cfg);
  Facts f;
  idl::GoalState g;
  g.goal_id = 5;
  g.kind = "explore";
  PlanResult r = pl.plan(g, f, idl::ExecMode::exploration);
  CHECK(!r.ok());
  CHECK_EQ(r.error.code, std::string("no_target"));
  g.target = idl::PlanarPose{3.0, 4.0, 0.0};
  r = pl.plan(g, f, idl::ExecMode::exploration);
  CHECK(r.ok());
  CHECK_EQ(r.plan->steps.size(), std::size_t{1});
  CHECK(r.plan->steps[0].action == idl::ActionKind::navigate_to);
  CHECK(r.plan->steps[0].max_speed_mps == cfg.speed.nominal_mps);
  f.safety = idl::SafetyState::restricted;  // SEC-03 : limites réduites
  CHECK(pl.plan(g, f, idl::ExecMode::exploration).plan->steps[0].max_speed_mps == cfg.speed.restricted_mps);
  f.safety = idl::SafetyState::nominal;
  CHECK(pl.plan(g, f, idl::ExecMode::degraded).plan->steps[0].max_speed_mps == cfg.speed.degraded_mps);
  f.safety = idl::SafetyState::controlled_stop;
  CHECK_EQ(pl.plan(g, f, idl::ExecMode::exploration).error.code, std::string("motion_blocked"));
  g.kind = "interact";  // pas de déplacement : pas bloqué par l'arrêt
  CHECK(pl.plan(g, f, idl::ExecMode::interaction).ok());
  g.kind = "dance";
  CHECK_EQ(pl.plan(g, Facts{}, idl::ExecMode::rest).error.code, std::string("no_method"));
}

ACAI_TEST(planner_return_to_charger_and_rest) {
  ExecConfig cfg;
  cfg.base_pose = {1.0, 2.0, 0.0};
  TaskPlanner pl(cfg);
  idl::GoalState g;
  g.goal_id = 1;
  g.kind = "return_to_charger";
  Facts f;
  PlanResult r = pl.plan(g, f, idl::ExecMode::degraded);
  CHECK(r.ok());
  CHECK_EQ(r.plan->steps.size(), std::size_t{2});
  CHECK(r.plan->steps[0].action == idl::ActionKind::navigate_to && r.plan->steps[0].target->x_m == 1.0);
  CHECK(r.plan->steps[1].action == idl::ActionKind::dock);
  f.docked = true;
  CHECK(pl.plan(g, f, idl::ExecMode::degraded).plan->steps.empty());  // déjà arrimé : plan vide = but satisfait
  cfg.base_known = false;
  TaskPlanner blind(cfg);
  CHECK_EQ(blind.plan(g, Facts{}, idl::ExecMode::degraded).error.code, std::string("no_base"));
  g.kind = "rest";
  r = pl.plan(g, Facts{}, idl::ExecMode::rest);
  CHECK(r.ok() && r.plan->steps.size() == 2 && r.plan->steps[1].action == idl::ActionKind::hold);
}

// ------------------------------------------------------------------------------------------------ exécuteur de plan

namespace {
struct PlanRig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  sim::Probe probe{bus};
  Out<idl::ActionRequest> req{bus, clock, topics::kSrcActions, topics::kActionRequests};
  Out<idl::ActionCancel> canc{bus, clock, topics::kSrcCancel, topics::kActionCancel};
  ExecConfig cfg;
  PlanExecutor pe{cfg, req, canc};
  Plan two_steps() {
    Plan p;
    p.goal_id = 42;
    p.steps.push_back({idl::ActionKind::navigate_to, idl::PlanarPose{1, 0, 0}, 0.5F, "go"});
    p.steps.push_back({idl::ActionKind::dock, idl::PlanarPose{0, 0, 0}, 0.0F, "dock"});
    return p;
  }
  idl::ActionFeedback fb(std::uint64_t id, idl::ActionStatus st, const char* note = "") { return {id, st, 0, 0.0F, note}; }
  std::vector<idl::ActionRequest> requests() const {
    std::vector<idl::ActionRequest> v;
    for (const auto& s : sim::seen<idl::ActionRequest>(probe, topics::kActionRequests)) v.push_back(s.value);
    return v;
  }
  std::vector<idl::ActionCancel> cancels() const {
    std::vector<idl::ActionCancel> v;
    for (const auto& s : sim::seen<idl::ActionCancel>(probe, topics::kActionCancel)) v.push_back(s.value);
    return v;
  }
};
}  // namespace

ACAI_TEST(plan_executor_runs_steps_in_order_and_reports_success) {
  PlanRig r;
  r.pe.start(r.two_steps(), 0, {});
  CHECK(r.pe.state() == PlanExecutor::State::running);
  CHECK_EQ(r.requests().size(), std::size_t{1});  // une seule action à la fois
  const std::uint64_t first = r.requests()[0].action_id;
  r.pe.on_feedback(r.fb(first, idl::ActionStatus::accepted), 10);
  r.pe.on_feedback(r.fb(first + 99, idl::ActionStatus::succeeded), 20);  // identifiant étranger : ignoré
  CHECK_EQ(r.requests().size(), std::size_t{1});
  r.pe.on_feedback(r.fb(first, idl::ActionStatus::succeeded), 30);
  CHECK_EQ(r.requests().size(), std::size_t{2});
  CHECK(r.requests()[1].action == idl::ActionKind::dock);
  r.pe.on_feedback(r.fb(r.requests()[1].action_id, idl::ActionStatus::succeeded), 40);
  CHECK(r.pe.state() == PlanExecutor::State::succeeded);
  r.pe.acknowledge();
  CHECK(r.pe.state() == PlanExecutor::State::idle);
  CHECK(r.cancels().empty());
}

ACAI_TEST(plan_executor_cancels_on_request_and_handles_failures) {
  PlanRig r;
  r.pe.start(r.two_steps(), 0, {});
  const std::uint64_t id = r.requests()[0].action_id;
  r.pe.cancel("goal_changed", 5, {});
  CHECK(r.pe.state() == PlanExecutor::State::idle);
  const auto cancelled = r.cancels();  // copie locale : CHECK_EQ garde des références, pas de temporaire
  CHECK_EQ(cancelled.size(), std::size_t{1});
  CHECK_EQ(cancelled[0].action_id, id);
  CHECK_EQ(cancelled[0].reason, std::string("goal_changed"));
  r.pe.cancel("again", 6, {});
  CHECK_EQ(r.cancels().size(), std::size_t{1});  // rien en vol : pas de second ordre
  r.pe.start(r.two_steps(), 10, {});
  const std::uint64_t id2 = r.requests().back().action_id;
  r.pe.on_feedback(r.fb(id2, idl::ActionStatus::failed, "blocked"), 20);
  CHECK(r.pe.state() == PlanExecutor::State::failed);
  CHECK_EQ(r.pe.failure_code(), std::string("action_failed"));
  CHECK_EQ(r.pe.failure_detail(), std::string("blocked"));
  CHECK_EQ(r.cancels().size(), std::size_t{1});  // la locomotion a déjà échoué : rien à annuler
  r.pe.start(Plan{}, 30, {});                    // plan vide : but déjà satisfait
  CHECK(r.pe.state() == PlanExecutor::State::succeeded);
}

ACAI_TEST(plan_executor_enforces_ack_and_step_timeouts) {
  PlanRig r;
  r.pe.start(r.two_steps(), 0, {});
  r.pe.tick(400 * kMs);
  CHECK(r.pe.state() == PlanExecutor::State::running);
  r.pe.tick(501 * kMs);  // pas d'accusé de la locomotion
  CHECK(r.pe.state() == PlanExecutor::State::failed);
  CHECK_EQ(r.pe.failure_code(), std::string("no_ack"));
  CHECK_EQ(r.cancels().size(), std::size_t{1});  // l'action restée sans réponse est libérée

  PlanRig s;
  s.cfg.nav_timeout_ms = 1000;
  PlanExecutor pe(s.cfg, s.req, s.canc);
  pe.start(s.two_steps(), 0, {});
  pe.on_feedback(s.fb(s.requests()[0].action_id, idl::ActionStatus::running), 100 * kMs);
  pe.tick(900 * kMs);
  CHECK(pe.state() == PlanExecutor::State::running);
  pe.tick(1001 * kMs);
  CHECK(pe.state() == PlanExecutor::State::failed);
  CHECK_EQ(pe.failure_code(), std::string("step_timeout"));
}

// ------------------------------------------------------------------------------------------------ persistance des buts

ACAI_TEST(goal_store_roundtrip_is_atomic_and_tolerates_damage) {
  const std::string path = testing::temp_path("goals.acailog");
  GoalStore disabled("");
  CHECK(!disabled.enabled() && disabled.save({}, 0) && disabled.load().goals.empty());
  GoalStore store(path);
  CHECK(store.load().goals.empty() && store.load().clean);  // fichier absent : liste vide, pas d'erreur
  std::vector<idl::GoalState> goals(3);
  for (std::size_t i = 0; i < goals.size(); ++i) {
    goals[i].goal_id = i + 1;
    goals[i].kind = "explore";
    goals[i].proposer = "p";
    goals[i].status = GoalStatus::active;
    goals[i].created_ns = static_cast<TimeNs>(i);
    goals[i].target = idl::PlanarPose{1.5 * static_cast<double>(i), 2.0, 0.25};
  }
  CHECK(store.save(goals, 7777));
  CHECK(!std::filesystem::exists(path + ".tmp"));  // le fichier temporaire est renommé, pas laissé
  GoalStore::Loaded loaded = store.load();
  CHECK(loaded.clean);
  CHECK(loaded.goals == goals);
  CHECK_EQ(loaded.saved_at, TimeNs{7777});
  goals.pop_back();
  CHECK(store.save(goals, 8888));  // un nouvel instantané remplace l'ancien en entier
  CHECK_EQ(store.load().goals.size(), std::size_t{2});
  const auto bytes = testing::read_file(path);  // troncature au milieu du dernier enregistrement
  testing::write_file(path, bytes.data(), bytes.size() - 9);
  loaded = store.load();
  CHECK(!loaded.clean);
  CHECK_EQ(loaded.goals.size(), std::size_t{1});  // on récupère ce qui est intact
  GoalStore bad("/nonexistent-dir-acai/goals.acailog");
  CHECK(!bad.save(goals, 1));  // échec d'écriture signalé, jamais silencieux
  std::filesystem::remove(path);
}

// ------------------------------------------------------------------------------------------------ boîte aux lettres

#include <atomic>
#include <thread>

ACAI_TEST(mailbox_runs_to_completion_and_never_reenters) {
  int depth = 0;
  int max_depth = 0;
  std::vector<int> seen_order;
  Mailbox<int>* box = nullptr;
  Mailbox<int> mb([&](int& v) {
    ++depth;
    max_depth = std::max(max_depth, depth);
    seen_order.push_back(v);
    if (v < 5) box->post(v + 10);  // un message posté PENDANT le traitement est mis en file, pas traité par récursion
    --depth;
  });
  box = &mb;
  mb.post(1);
  mb.post(2);
  CHECK_EQ(max_depth, 1);
  CHECK((seen_order == std::vector<int>{1, 11, 2, 12}));  // ordre d'arrivée respecté
  CHECK_EQ(mb.depth(), std::size_t{0});
}

ACAI_TEST(mailbox_is_safe_under_concurrent_posters) {
  std::atomic<int> inside{0};
  std::atomic<int> overlaps{0};
  std::atomic<long> handled{0};
  std::vector<int> last(4, -1);
  std::atomic<int> order_violations{0};
  Mailbox<std::pair<int, int>> mb(
      [&](std::pair<int, int>& v) {
        if (inside.fetch_add(1) != 0) overlaps.fetch_add(1);  // jamais deux traitements en même temps
        if (v.second <= last[static_cast<std::size_t>(v.first)]) order_violations.fetch_add(1);  // ordre par producteur conservé
        last[static_cast<std::size_t>(v.first)] = v.second;
        handled.fetch_add(1);
        inside.fetch_sub(1);
      },
      1'000'000);
  std::vector<std::thread> ts;
  for (int p = 0; p < 4; ++p) {
    ts.emplace_back([&mb, p] {
      for (int i = 0; i < 5000; ++i) mb.post({p, i});
    });
  }
  for (auto& t : ts) t.join();
  CHECK_EQ(overlaps.load(), 0);
  CHECK_EQ(order_violations.load(), 0);
  CHECK_EQ(handled.load() + static_cast<long>(mb.dropped()), 20000L);  // rien de perdu en silence
  CHECK_EQ(mb.depth(), std::size_t{0});
  int count = 0;
  Mailbox<int> bounded([&](int&) { ++count; }, 2);
  Mailbox<int>* self = nullptr;
  Mailbox<int> overflow([&](int& v) {
    if (v == 0) {
      for (int i = 1; i <= 5; ++i) self->post(i);  // 5 messages en file pour une capacité de 2 : 3 perdus, comptés
    }
  }, 2);
  self = &overflow;
  overflow.post(0);
  CHECK_EQ(overflow.dropped(), std::uint64_t{3});
  bounded.post(1);
  CHECK_EQ(count, 1);
}
