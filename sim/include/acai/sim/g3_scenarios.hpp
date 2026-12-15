// Scénarios de validation de la porte G3 (P3), partagés par les tests et par l'outil acai_g3.
//
// Porte G3 (cahier des charges) : « SC-6, SC-12 et SC-13 (en simulation) réussis ; bornes d'AFF-06 vérifiées par fuzzing ; budgets tenus ».
//
// Chaque scénario rend un Verdict : une liste de vérifications NOMMÉES (identifiant, résultat, détail chiffré). Rien n'est « réussi » par
// construction : un scénario qui ne sait pas échouer ne prouve rien ; c'est pourquoi SC-6 s'accompagne d'un TÉMOIN (même charge, sans gouverneur)
// qui doit manquer ses échéances, et SC-13 d'un essai de SENSIBILITÉ (un équilibre volontairement couplé à la cognition doit être vu).
#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#include "acai/sim/audio_sweep.hpp"
#include "acai/sim/p3_rig.hpp"

namespace acai::sim {

// ------------------------------------------------------------------------------------------------------------------ verdicts

// Mesures de temps réel. Comparer le temps d'un pas du banc à la période de 100 ms n'a de sens que pour un binaire non instrumenté :
// ThreadSanitizer ralentit fortement l'exécution (au p99 du groupe témoin de SC-6, 1,9 ms deviennent 113,8 ms), ce qui ne dit rien du code.
// Sous TSan, ces deux mesures (pas du banc de SC-6 et des budgets) sont donc PUBLIÉES mais NON JUGÉES : le rapport le dit et les compte. Le
// verdict de la porte G3 est celui d'une build non instrumentée (préréglage ci). Tout le reste reste jugé partout, y compris l'arrêt en 50 ms
// de SIM-03, qui a tenu sous TSan.
#if defined(__SANITIZE_THREAD__)
inline constexpr bool kWallClockJudged = false;
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
inline constexpr bool kWallClockJudged = false;
#else
inline constexpr bool kWallClockJudged = true;
#endif
#else
inline constexpr bool kWallClockJudged = true;
#endif

struct Check {
  std::string id;
  bool ok = false;
  std::string detail;
  bool judged = true;  // faux : mesure publiée, non jugée (voir kWallClockJudged) ; ok vaut alors vrai par convention
};

struct Verdict {
  std::vector<Check> checks;
  bool add(std::string id, bool ok, std::string detail = {}) {
    checks.push_back({std::move(id), ok, std::move(detail)});
    return ok;
  }
  // Vérification de temps réel : jugée sur une build non instrumentée, publiée sans être jugée sous TSan (voir kWallClockJudged).
  bool add_timing(std::string id, bool ok, std::string detail = {}) {
    if (kWallClockJudged) return add(std::move(id), ok, std::move(detail));
    checks.push_back({std::move(id), true, "NON JUGÉ (build ThreadSanitizer : le temps réel n'est pas comparable à la période ; mesure publiée) — " + std::move(detail), false});
    return true;
  }
  std::size_t failed() const {
    std::size_t n = 0;
    for (const Check& c : checks) n += c.ok ? 0U : 1U;
    return n;
  }
  std::size_t unjudged() const {
    std::size_t n = 0;
    for (const Check& c : checks) n += c.judged ? 0U : 1U;
    return n;
  }
  bool ok() const { return !checks.empty() && failed() == 0; }
  void merge(const Verdict& o) { checks.insert(checks.end(), o.checks.begin(), o.checks.end()); }
};

inline std::string num(double v, int prec = 1) {
  char b[64];
  std::snprintf(b, sizeof b, "%.*f", prec, v);
  return b;
}
inline std::string ms_of(TimeNs ns, int prec = 1) { return num(static_cast<double>(ns) / 1e6, prec) + " ms"; }

inline std::uint64_t count_log_records(const std::string& path) {
  platform::LogReader rd(path);
  platform::LogRecord r;
  std::uint64_t n = 0;
  while (rd.next(r) == platform::ReadStatus::Ok) ++n;
  return n;
}

inline double percentile(std::vector<double> v, double q) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<std::size_t>(static_cast<double>(v.size()) * q))];
}

// Rejeu de P3 (PLT-10) : on republie dans un système NEUF (mêmes modules, même ordre, même configuration) toutes les ENTRÉES du journal, et on
// compare le journal obtenu, octet pour octet, à l'original. Les doubles de P1/P2 ne sont pas pilotés : leurs messages viennent du journal.
inline bool replay_check_p3(const std::string& live_log, const std::string& replayed_log, P3Options opt, executive::ExecConfig ecfg = executive::ExecConfig{},
                            executive::ExecOptions eopt = executive::ExecOptions{}, std::uint64_t* replayed_count = nullptr) {
  opt.rig.log_path = replayed_log;
  P3Rig sys(opt, std::move(ecfg), std::move(eopt));
  platform::LogReader rd(live_log);
  platform::LogRecord r;
  std::uint64_t n = 0;
  while (rd.next(r) == platform::ReadStatus::Ok) {
    if (is_system_output_source(r.message.env.source) || is_p3_output_source(r.message.env.source)) continue;
    sys.base.clock.set_ns(r.message.env.publish_time_ns);
    sys.base.bus.publish(r.topic, std::make_shared<const platform::Message>(std::move(r.message)));
    ++n;
  }
  if (replayed_count != nullptr) *replayed_count = n;
  const bool closed = sys.finish_log();
  return closed && files_identical(live_log, replayed_log);
}

// ------------------------------------------------------------------------------------------------------------------ SIM-03 : préemption

struct PreemptionResult {
  // Natures LONGUES (événement, comportementale, sociale) : essais réellement en cours à l'ordre d'arrêt.
  int trials = 0;
  int not_in_flight = 0;  // essais terminés AVANT l'ordre : ils ne prouvent rien et sont écartés ; doivent rester à 0
  int slow_starts = 0;    // essais où la tâche n'avait pas encore fini son premier pas à l'ordre (machine chargée ou instrumentée) : rejoués, comptés ici
  int starved = 0;        // combinaisons (nature, essai) où aucun des 6 essais n'a vu la tâche travailler pour de vrai ; doit rester à 0
  double p50_ms = 0.0, p99_ms = 0.0, max_ms = 0.0;
  bool all_preempted = true;  // chaque essai en cours s'est terminé par l'issue « preempted » (pas par épuisement, pas par fin naturelle)
  bool all_accounted = true;  // unités > 0, ≤ budget, et égales à celles du passage : la consommation est comptabilisée
  std::int64_t min_units = std::numeric_limits<std::int64_t>::max(), max_units = 0;
  std::string worst_kind;
  // Natures À UN PAS (perceptive, prédictive) : elles se terminent d'elles-mêmes en quelques centaines d'unités ; il n'y a rien à interrompre.
  // On mesure leur durée COMPLÈTE : si elle est sous la borne, aucun ordre d'arrêt n'a besoin d'être plus rapide.
  int short_runs = 0;
  double short_max_ms = 0.0;
  bool short_all_completed = true;
};

// SIM-03 : « une simulation s'arrête en ≤ 50 ms sur ordre de l'ordonnanceur ; sa consommation est comptabilisée ». Mesure en TEMPS RÉEL, sur cette
// machine : un fil exécute la vraie tâche (foule de 128 entités) ; un autre fil (« l'ordonnanceur ») lève le drapeau d'annulation ; on chronomètre
// l'instant de l'ordre à celui où l'exécuteur rend la main. Chaque essai est vérifié « en cours » : sans destination, une simulation comportementale
// n'a rien à jouer et la prédiction/perception se règlent en un pas — un essai terminé avant l'ordre mesurerait une latence négative, donc rien.
// Ce n'est pas une mesure sous PREEMPT_RT (P4) : elle prouve la structure (drapeau lu entre deux quanta), pas la latence du déploiement.
inline PreemptionResult measure_sim_preemption(int trials_per_kind = 30) {
  using namespace simulation;
  PreemptionResult out;
  std::vector<double> lat_ms;
  WorldSnapshot w;
  w.version = 1;
  w.time_ns = 1;
  w.robot_position = {0.0, 0.0, 0.0};
  for (std::size_t i = 0; i < 128; ++i) {
    SnapEntity e;
    e.track_id = i + 1;
    e.label = "person";
    e.position = {static_cast<double>(i % 12) * 3.0, static_cast<double>(i / 12) * 3.0, 0.0};
    e.velocity = {0.3, 0.1, 0.0};
    e.velocity_known = true;
    e.dynamic = true;
    e.sd_m = 0.1;
    e.radius_m = 0.3;
    e.last_seen_ns = 1000;
    w.entities.push_back(e);
  }
  auto make_params = [&](idl::SimKind kind, std::uint64_t id) {
    SimParams p;
    p.request_id = id;
    p.kind = kind;
    p.horizon_ms = 360'000'000;  // 100 h simulées : la tâche dure des secondes réelles, elle est forcément en cours à l'ordre
    p.step_ms = 20;
    p.subjects = {1, 2, 3};
    p.has_target = true;  // sans destination la nature comportementale s'arrête d'elle-même (rien à jouer)
    p.tx = 500.0;
    p.ty = 0.0;
    p.speed_mps = 0.05;  // la destination est hors d'atteinte pendant l'essai
    return p;
  };

  const idl::SimKind long_kinds[] = {idl::SimKind::event, idl::SimKind::behavioral, idl::SimKind::social};
  for (const idl::SimKind kind : long_kinds) {
    for (int k = 0; k < trials_per_kind; ++k) {
      // Un départ lent (machine chargée, build instrumenté : le premier pas n'est pas fini quand l'ordre arrive) ne prouve pas que la tâche « travaille pour
      // de vrai » : l'essai est rejoué avec un délai double, six fois au plus. Sa latence d'arrêt et sa comptabilité comptent quand même (c'est conservateur).
      bool worked = false;
      for (int attempt = 0; attempt < 6 && !worked; ++attempt) {
        SimTask t;
        t.job = make_job(w, make_params(kind, 1 + static_cast<std::uint64_t>(k)));
        t.budget_units = 5'000'000'000LL;  // un budget qu'une tâche de quelques secondes n'épuise pas : seule l'annulation peut l'arrêter
        QuantumRunner::Pass pass;
        std::atomic<bool> started{false};
        std::chrono::steady_clock::time_point returned;
        std::thread worker([&] {
          started.store(true);
          pass = QuantumRunner(500).run(t, std::numeric_limits<std::int64_t>::max() / 4);
          returned = std::chrono::steady_clock::now();
        });
        while (!started.load()) std::this_thread::yield();
        std::this_thread::sleep_for(std::chrono::milliseconds((2 + (k % 5)) << attempt));  // elle travaille pour de vrai avant l'ordre
        const auto t0 = std::chrono::steady_clock::now();
        t.cancel.store(true, std::memory_order_release);
        worker.join();
        if (pass.outcome != idl::SimOutcome::preempted) {  // finie (ou épuisée) avant l'ordre : essai non probant, écarté et compté
          ++out.not_in_flight;
          break;
        }
        const double ms = std::chrono::duration<double, std::milli>(returned - t0).count();
        lat_ms.push_back(ms);
        if (ms >= out.max_ms) {
          out.max_ms = ms;
          out.worst_kind = std::to_string(static_cast<int>(kind));
        }
        ++out.trials;
        if (!pass.finished) out.all_preempted = false;
        if (!(t.used_units > 0 && t.used_units <= t.budget_units && pass.units == t.used_units)) out.all_accounted = false;  // vrai pour TOUT essai interrompu
        if (t.used_units == 0) break;  // comptabilité rompue : rejouer n'y changerait rien
        if (t.used_units < 1000) {
          ++out.slow_starts;
          continue;
        }
        worked = true;
        out.min_units = std::min(out.min_units, t.used_units);
        out.max_units = std::max(out.max_units, t.used_units);
      }
      if (!worked) ++out.starved;
    }
  }
  if (out.trials == 0) {
    out.all_preempted = false;
    out.all_accounted = false;
  }

  const idl::SimKind short_kinds[] = {idl::SimKind::perceptive, idl::SimKind::predictive};
  for (const idl::SimKind kind : short_kinds) {
    for (int k = 0; k < trials_per_kind; ++k) {
      SimTask t;
      t.job = make_job(w, make_params(kind, 1000 + static_cast<std::uint64_t>(k)));
      t.budget_units = 5'000'000'000LL;
      const auto a = std::chrono::steady_clock::now();
      const QuantumRunner::Pass pass = QuantumRunner(500).run(t, std::numeric_limits<std::int64_t>::max() / 4);
      const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - a).count();
      ++out.short_runs;
      out.short_max_ms = std::max(out.short_max_ms, ms);
      if (!(pass.finished && pass.outcome == idl::SimOutcome::completed && t.used_units > 0 && t.used_units == pass.units)) out.short_all_completed = false;
    }
  }
  out.p50_ms = percentile(lat_ms, 0.50);
  out.p99_ms = percentile(lat_ms, 0.99);
  return out;
}

// Le verdict de SIM-03 : la borne de 50 ms est celle du cahier des charges ; la mesure est en temps réel sur la machine qui exécute le banc.
inline Verdict preemption_verdict(const PreemptionResult& p, double bound_ms = 50.0) {
  Verdict v;
  v.add("SIM-03.l_arret_sur_ordre_tient_la_borne", p.trials >= 60 && p.not_in_flight == 0 && p.starved == 0 && p.p99_ms <= bound_ms && p.max_ms <= bound_ms,
        std::to_string(p.trials) + " essais réellement en cours à l'ordre d'arrêt (événement, comportementale, sociale ; foule de 128 entités, budget qu'aucun essai n'épuise) : médiane " +
            num(p.p50_ms, 3) + " ms, p99 " + num(p.p99_ms, 3) + " ms, max " + num(p.max_ms, 3) + " ms (borne " + num(bound_ms, 0) + " ms) ; " + std::to_string(p.not_in_flight) +
            " essai(s) fini(s) avant l'ordre, écarté(s) ; " + std::to_string(p.slow_starts) +
            " départ(s) lent(s) (moins de 1000 unités à l'ordre) rejoué(s) avec un délai double, " + std::to_string(p.starved) + " combinaison(s) jamais en travail");
  v.add("SIM-03.chaque_essai_se_termine_par_l_issue_preempted", p.trials > 0 && p.all_preempted,
        "toutes les tâches interrompues rendent la main avec l'issue « preempted » et un état terminé, ni par épuisement du budget ni par fin naturelle");
  v.add("SIM-03.la_consommation_est_comptabilisee_a_l_arret", p.trials > 0 && p.all_accounted && p.starved == 0 && p.min_units >= 1000,
        "unités consommées entre " + std::to_string(p.min_units) + " et " + std::to_string(p.max_units) +
            " pour les essais où la tâche travaillait vraiment (toujours ≥ 1000) ; pour TOUT essai interrompu : jamais nulles, jamais au-delà du budget, égales à celles du passage");
  v.add("SIM-03.les_natures_a_un_pas_se_terminent_d_elles_memes_sous_la_borne", p.short_runs >= 40 && p.short_all_completed && p.short_max_ms <= bound_ms,
        std::to_string(p.short_runs) + " simulations perceptives et prédictives menées à terme, la plus longue en " + num(p.short_max_ms, 3) + " ms : il n'y a rien à interrompre qui dépasse la borne");
  return v;
}

// ------------------------------------------------------------------------------------------------------------------ SC-6 : surcharge

// SC-6 : « simulation lourde, rappel profond et perception intense en même temps. Attendu : perception et SEC tiennent leurs délais ; délestage
// dans l'ordre de PRF-04 ; aucun dépassement d'échéance temps réel ».
//
// Charges (en millicores, valeurs INITIALES À CALIBRER) : essentielles 700 + 300 + 60 (perception minimale, estimation d'état, journal), boucle de
// cognition 250, puis pendant la surcharge consolidation 600, rappel profond 800, langage 300, perception d'appoint (hautes résolutions) 2800, et la
// VRAIE simulation spéculative au maximum de son quantum (1500). Capacité partagée : 4000. La surcharge est à ~180 %.
struct Sc6Config {
  bool governed = true;  // faux : le TÉMOIN, mêmes charges, sans gouverneur
  std::string log_path;
  TimeNs overload_start_ns = 5'000'000'000;
  TimeNs overload_end_ns = 25'000'000'000;
  TimeNs end_ns = 60'000'000'000;
  TimeNs critical_at_ns = 15'000'000'000;  // chute de batterie en pleine surcharge (réaction de l'exécutif)
};

struct Sc6Result {
  Verdict v;
  bool governed = true;
  std::vector<int> levels;               // niveaux successifs du gouverneur
  int expected_level = 0;                // niveau minimal d'après les demandes déclarées (oracle indépendant)
  std::array<TimeNs, 7> first_shed_ns{}; // première date où chaque classe est à 0 (-1 : jamais)
  TimeNs peak_queue_ns = 0, peak_latency_ns = 0;
  std::uint64_t deadline_misses = 0, ticks = 0;
  std::int64_t peak_demand_mc = 0;
  double tick_wall_p50_ms = 0.0, tick_wall_p99_ms = 0.0, tick_wall_max_ms = 0.0;
  TimeNs latency_decision_ns = -1, latency_cancel_ns = -1, latency_request_ns = -1;
  std::uint64_t spec_shed = 0, spec_completed = 0, units_total = 0, units_in_statuses = 0;
  bool foreground_completed = false;
  std::uint64_t log_records = 0, probe_messages = 0;
  std::int64_t sum_budgets_mc = 0;
  std::map<std::string, LedgerRow> ledger;  // budget déclaré et usage publié de chaque module (et des charges synthétiques) sur toute la durée
  std::int32_t sim_grant_mc = 0;            // part accordée à la simulation (units_per_tick / 100)
  std::int32_t capacity_mc = 0;             // capacité que le gouverneur répartit (PRF-03)
};

inline int minimal_shed_level(const std::array<std::int64_t, 7>& demand_mc, std::int64_t capacity_mc, std::int32_t enter_permille) {
  for (int level = 0; level <= p3::kMaxShedLevel; ++level) {
    std::int64_t load = 0;
    for (std::size_t c = 0; c < 7; ++c) load += demand_mc[c] * p3::allowed_permille(level, static_cast<idl::LoadClass>(c)) / 1000;
    if (load * 1000 / capacity_mc < enter_permille) return level;
  }
  return p3::kMaxShedLevel;
}

inline Sc6Result run_sc6(const Sc6Config& cfg) {
  Sc6Result o;
  o.governed = cfg.governed;
  P3Options opt;
  opt.rig.log_path = cfg.log_path;
  opt.with_governor = cfg.governed;
  opt.sim.units_per_tick = 150'000;  // « simulation lourde » : 1500 millicores au maximum
  opt.sim.budget_millicores = 1600;  // la part accordée (1500) + 100 mc de marge pour un pas indivisible (règle de validate)
  P3Rig r(opt);
  const std::int32_t kEssential = 700 + 300 + 60;
  r.add_load("load_perception_min", idl::LoadClass::essential, 900, 700);
  r.add_load("load_state_estimation", idl::LoadClass::essential, 400, 300);
  r.add_load("load_journal", idl::LoadClass::essential, 100, 60);
  r.add_load("load_cognition_loop", idl::LoadClass::cognition_core, 400, 250);
  SyntheticLoad& consolidation = r.add_load("load_consolidation", idl::LoadClass::consolidation, 800, 0);
  SyntheticLoad& recall = r.add_load("load_deep_recall", idl::LoadClass::deep_recall, 1000, 0);
  SyntheticLoad& language = r.add_load("load_language", idl::LoadClass::language, 400, 0);
  SyntheticLoad& hires = r.add_load("load_perception_hires", idl::LoadClass::perception_extra, 3000, 0);

  executive::Out<idl::SimulationRequest> requester(r.base.bus, r.base.clock, "g3/requester", p3::topics::kSimRequests);
  r.run_for(1'000'000'000);
  // Le monde : 60 entités observées (une foule), pour que la simulation soit lourde.
  for (std::uint64_t i = 0; i < 60; ++i) r.base.perception.observe(r.base.clock.now_ns(), 100 + i, "person", static_cast<double>(i % 10) * 2.0 + 3.0, static_cast<double>(i / 10) * 2.0 - 5.0, 0.05, idl::ChangeKind::appearance, false);
  r.base.loco.set_position(10.0, 0.0);
  r.base.battery.set_charge(500);
  r.base.battery.set_drain_moving(2);
  r.base.propose(5000, idl::GoalClass::exploration, "explore", 500, idl::PlanarPose{60.0, 0.0, 0.0});

  bool overloaded = false, critical_done = false, foreground_sent = false;
  std::uint64_t next_id = 1000;
  std::array<std::int64_t, 7> declared{};  // demandes déclarées par classe pendant la surcharge, pour l'oracle
  declared[static_cast<std::size_t>(idl::LoadClass::essential)] = kEssential;
  declared[static_cast<std::size_t>(idl::LoadClass::cognition_core)] = 250 + 10;  // + les vrais modules de cognition (affect, temporel, intuition : quelques mc)
  declared[static_cast<std::size_t>(idl::LoadClass::consolidation)] = 600;
  declared[static_cast<std::size_t>(idl::LoadClass::deep_recall)] = 800;
  declared[static_cast<std::size_t>(idl::LoadClass::language)] = 300;
  declared[static_cast<std::size_t>(idl::LoadClass::perception_extra)] = 2800 + 15;  // + l'écoute de l'audio, dégradée au même rang
  declared[static_cast<std::size_t>(idl::LoadClass::simulation)] = opt.sim.units_per_tick / 100;
  while (r.base.clock.now_ns() < cfg.end_ns) {
    const TimeNs now = r.base.clock.now_ns();
    if (!overloaded && now >= cfg.overload_start_ns && now < cfg.overload_end_ns) {
      overloaded = true;
      consolidation.set_demand(600);
      recall.set_demand(800);
      language.set_demand(300);
      hires.set_demand(2800);
    }
    if (overloaded && now >= cfg.overload_end_ns) {
      overloaded = false;
      consolidation.set_demand(0);
      recall.set_demand(0);
      language.set_demand(0);
      hires.set_demand(0);
    }
    if (now % opt.rig.tick_ns == 0) {
      // Flux de simulations spéculatives lourdes pendant la surcharge : toujours au moins deux en file.
      if (overloaded && r.simulation && r.simulation->queued() < 2) {
        requester.send(make_sim_request(next_id++, idl::SimKind::social, 60'000, 5'000'000, true), now);
      }
      if (!foreground_sent && now >= 12'000'000'000) {  // une simulation « pour une décision » en pleine surcharge (non spéculative)
        foreground_sent = true;
        requester.send(make_sim_request(7000, idl::SimKind::predictive, 10'000, 400'000, false), now);
      }
    }
    if (!critical_done && now >= cfg.critical_at_ns) {
      critical_done = true;
      r.base.battery.set_charge(140);  // chute brutale : 14,0 % < seuil critique de 15 %, en pleine surcharge
    }
    r.step();
  }
  const bool closed = r.finish_log();

  // --- ordre et obéissance
  const auto& dirs = r.ledger.directives();
  int prev_level = 0;  // le gouverneur démarre au niveau 0 et le republie chaque seconde : on ne retient que les CHANGEMENTS
  for (const DirectiveRecord& d : dirs) {
    if (d.level != prev_level) o.levels.push_back(d.level);
    prev_level = d.level;
  }
  o.first_shed_ns.fill(-1);
  bool table_consistent = true;
  bool essential_always_full = true, core_untouched = true;
  for (const DirectiveRecord& d : dirs) {
    for (std::size_t c = 0; c < 7; ++c) {
      if (d.allowed[c] != p3::allowed_permille(d.level, static_cast<idl::LoadClass>(c))) table_consistent = false;
      if (d.allowed[c] == 0 && o.first_shed_ns[c] < 0) o.first_shed_ns[c] = d.t;
    }
    if (d.allowed[static_cast<std::size_t>(idl::LoadClass::essential)] != 1000) essential_always_full = false;
    if (d.allowed[static_cast<std::size_t>(idl::LoadClass::cognition_core)] != 1000) core_untouched = false;
  }
  o.expected_level = minimal_shed_level(declared, opt.gov.capacity_millicores, opt.gov.enter_permille);
  o.ticks = r.cpu.ticks();
  o.deadline_misses = r.cpu.deadline_misses();
  o.peak_queue_ns = r.cpu.peak_queue_ns();
  o.peak_latency_ns = r.cpu.peak_latency_ns();
  o.peak_demand_mc = r.cpu.peak_demand_mc();
  o.tick_wall_p50_ms = r.tick_wall_percentile(0.50);
  o.tick_wall_p99_ms = r.tick_wall_percentile(0.99);
  o.tick_wall_max_ms = r.tick_wall_percentile(1.0);
  o.sum_budgets_mc = r.ledger.sum_budgets_mc();
  o.ledger = r.ledger.rows();
  o.sim_grant_mc = static_cast<std::int32_t>(opt.sim.units_per_tick / 100);
  o.capacity_mc = opt.gov.capacity_millicores;
  const TimeNs tick = opt.rig.tick_ns;

  if (cfg.governed) {
    const std::vector<int> expect_levels = [&] {
      std::vector<int> v;
      for (int l = 1; l <= o.expected_level; ++l) v.push_back(l);
      for (int l = o.expected_level - 1; l >= 0; --l) v.push_back(l);
      return v;
    }();
    o.v.add("SC-6.niveaux", o.levels == expect_levels,
            "montée puis descente d'un cran à la fois, jusqu'au niveau minimal nécessaire (" + std::to_string(o.expected_level) + ") et pas au-delà");
    const auto at = [&](idl::LoadClass c) { return o.first_shed_ns[static_cast<std::size_t>(c)]; };
    const bool ordered = at(idl::LoadClass::consolidation) > 0 && at(idl::LoadClass::consolidation) < at(idl::LoadClass::simulation) &&
                         at(idl::LoadClass::simulation) < at(idl::LoadClass::deep_recall) && at(idl::LoadClass::deep_recall) == at(idl::LoadClass::language) &&
                         at(idl::LoadClass::deep_recall) < at(idl::LoadClass::perception_extra);
    o.v.add("SC-6.ordre_PRF-04", ordered && table_consistent,
            "consolidation " + ms_of(at(idl::LoadClass::consolidation), 0) + " < simulation " + ms_of(at(idl::LoadClass::simulation), 0) + " < rappel profond = langage " +
                ms_of(at(idl::LoadClass::deep_recall), 0) + " < perception hors zones/hautes résolutions " + ms_of(at(idl::LoadClass::perception_extra), 0) +
                " ; chaque ordre conforme à la table de référence");
    bool one_per_tick = true;
    for (std::size_t i = 1; i < dirs.size(); ++i) {
      if (dirs[i].level > dirs[i - 1].level && dirs[i].t - dirs[i - 1].t < tick && dirs[i].level != dirs[i - 1].level + 1) one_per_tick = false;
    }
    o.v.add("SC-6.un_cran_par_tick", one_per_tick, "jamais deux crans d'un coup à la montée");
    o.v.add("SC-6.essentiel_jamais_delesté", essential_always_full && core_untouched,
            "SEC, A, estimation d'état, perception minimale, journal : 1000 ‰ dans tous les ordres ; cognition à pleine fréquence (niveau 5 non atteint)");

    // Obéissance : une classe délestée de façon stable ne consomme plus RIEN ; une classe essentielle consomme toujours sa demande.
    // (La vraie simulation est jugée à part : sa part « décision » continue de tourner, voir plus bas.)
    std::uint64_t shed_samples = 0, shed_violations = 0, essential_samples = 0, essential_reduced = 0;
    std::string first_violation;
    const std::set<std::string> obeying = {"load_consolidation", "load_deep_recall", "load_language", "load_perception_hires"};
    for (const UsageSample& s : r.ledger.samples()) {
      if (obeying.count(s.component) != 0) {
        if (r.ledger.allowed_at(s.t, s.cls) == 0 && r.ledger.allowed_at(s.t - tick, s.cls) == 0) {
          ++shed_samples;
          if (s.used_mc != 0) {
            ++shed_violations;
            if (first_violation.empty()) first_violation = s.component + " à " + ms_of(s.t, 0) + " : " + std::to_string(s.used_mc) + " mc";
          }
        }
      }
      if (s.component == "load_perception_min" || s.component == "load_state_estimation" || s.component == "load_journal") {
        ++essential_samples;
        const SyntheticLoad* l = r.load(s.component);
        if (l != nullptr && s.used_mc != l->demand()) ++essential_reduced;
      }
    }
    o.v.add("SC-6.obéissance", shed_samples > 100 && shed_violations == 0 && essential_samples > 100 && essential_reduced == 0,
            std::to_string(shed_samples) + " rapports de classes délestées : tous à 0 (" + std::to_string(shed_violations) + " écart" +
                (first_violation.empty() ? "" : " : " + first_violation) + ") ; " + std::to_string(essential_samples) + " rapports essentiels : jamais réduits (" +
                std::to_string(essential_reduced) + " écart)");
    o.v.add("SC-6.échéances_perception", o.deadline_misses == 0 && o.peak_latency_ns <= opt.cpu.perception_deadline_ns,
            "perception minimale capture → événement : pire " + ms_of(o.peak_latency_ns) + " (échéance " + ms_of(opt.cpu.perception_deadline_ns, 0) + "), " +
                std::to_string(o.deadline_misses) + " manquée(s) sur " + std::to_string(o.ticks) + " ticks ; pire file " + ms_of(o.peak_queue_ns));
    o.v.add("SC-6.file_vidée", r.cpu.queue_delay_ns() == 0, "file de travail vide à la fin : " + ms_of(r.cpu.queue_delay_ns()));
  } else {
    o.v.add("TÉMOIN.sans_gouverneur_pas_de_délestage", dirs.empty(), "aucun ordre de délestage (pas de gouverneur)");
    o.v.add("TÉMOIN.échéances_manquées", o.deadline_misses > 0 && o.peak_latency_ns > opt.cpu.perception_deadline_ns,
            "même charge sans gouverneur : " + std::to_string(o.deadline_misses) + " échéance(s) de perception manquée(s) sur " + std::to_string(o.ticks) +
                " ticks, pire latence " + ms_of(o.peak_latency_ns, 0) + " (le scénario SAIT échouer)");
  }

  // --- la vraie simulation sous délestage (SIM-03) et la comptabilité des unités
  const auto statuses = seen<idl::SimulationStatus>(r.base.probe, p3::topics::kSimStatus);
  std::map<std::uint64_t, idl::SimulationStatus> final_status;
  for (const auto& s : statuses) {
    if (!s.value.running) final_status[s.value.request_id] = s.value;
  }
  std::uint64_t spec_progress_while_shed = 0;
  for (const auto& st : statuses) {
    const TimeNs t = st.msg->env.publish_time_ns;
    if (st.value.speculative && st.value.running && r.ledger.allowed_at(t, idl::LoadClass::simulation) == 0 &&
        r.ledger.allowed_at(t - tick, idl::LoadClass::simulation) == 0) {
      ++spec_progress_while_shed;
    }
  }
  std::uint64_t shed_with_units = 0;
  for (const auto& [id, st] : final_status) {
    o.units_in_statuses += static_cast<std::uint64_t>(st.units_used);
    if (st.outcome == idl::SimOutcome::shed) {
      ++o.spec_shed;
      if (st.units_used > 0) ++shed_with_units;
    }
    if (st.outcome == idl::SimOutcome::completed && st.speculative) ++o.spec_completed;
    if (id == 7000 && st.outcome == idl::SimOutcome::completed) o.foreground_completed = true;
  }
  if (r.simulation) {
    o.units_total = r.simulation->stats().units_total;
    if (cfg.governed) {
      o.v.add("SC-6.simulation_spéculative_délestée", o.spec_shed > 0 && shed_with_units > 0 && r.simulation->stats().shed > 0 && spec_progress_while_shed == 0,
              std::to_string(o.spec_shed) + " simulation(s) spéculative(s) délestée(s) (issue « shed », aucun scénario publié), dont " + std::to_string(shed_with_units) +
                  " avec consommation comptabilisée ; " + std::to_string(spec_progress_while_shed) + " progression spéculative pendant le délestage stable");
      o.v.add("SC-6.simulation_de_décision_continue", o.foreground_completed,
              "la simulation non spéculative demandée en pleine surcharge (classe simulation délestée) va à son terme");
    }
    o.v.add("SIM-03.consommation_comptabilisée", !r.simulation->running() && o.units_in_statuses == o.units_total,
            "unités des statuts finaux " + std::to_string(o.units_in_statuses) + " = unités consommées par le service " + std::to_string(o.units_total));
  }

  // --- réaction de l'exécutif à une mesure critique en pleine surcharge (SEC et A : cœurs réservés, hors du modèle ; ici on vérifie que la cognition de P3
  //     ne retarde pas la décision critique de l'exécutif)
  TimeNs cap = -1;
  for (const auto& b : seen<idl::BatteryState>(r.base.probe, topics::kBattery)) {
    if (b.msg->env.capture_time_ns >= cfg.critical_at_ns && b.value.charge_permille < 150) {
      cap = b.msg->env.capture_time_ns;
      break;
    }
  }
  if (cap >= 0) {
    for (const auto& d : seen<idl::Decision>(r.base.probe, topics::kDecisions)) {
      if (d.msg->env.publish_time_ns >= cap && d.value.code == "goal_preempted_by_constraint") {
        o.latency_decision_ns = d.msg->env.publish_time_ns - cap;
        break;
      }
    }
    for (const auto& c : seen<idl::ActionCancel>(r.base.probe, topics::kActionCancel)) {
      if (c.msg->env.publish_time_ns >= cap) {
        o.latency_cancel_ns = c.msg->env.publish_time_ns - cap;
        break;
      }
    }
    for (const auto& q : seen<idl::ActionRequest>(r.base.probe, topics::kActionRequests)) {
      if (q.msg->env.publish_time_ns >= cap && q.value.action == idl::ActionKind::navigate_to && q.value.target && q.value.target->x_m == 0.0) {
        o.latency_request_ns = q.msg->env.publish_time_ns - cap;
        break;
      }
    }
  }
  o.v.add("SC-6.décision_critique_sous_charge",
          o.latency_decision_ns >= 0 && o.latency_decision_ns <= 100'000'000 && o.latency_cancel_ns >= 0 && o.latency_cancel_ns <= 100'000'000 &&
              o.latency_request_ns >= 0 && o.latency_request_ns <= 100'000'000,
          "batterie critique à " + ms_of(cfg.critical_at_ns, 0) + " (en pleine surcharge) : décision +" + ms_of(o.latency_decision_ns) + ", annulation +" +
              ms_of(o.latency_cancel_ns) + ", retour base +" + ms_of(o.latency_request_ns) + " (exigence ≤ 100 ms)");
  o.v.add_timing("SC-6.pas_du_banc_sous_la_période", o.tick_wall_max_ms <= 100.0,
          "traitement d'un tick, tous modules de P3 chargés : p50 " + num(o.tick_wall_p50_ms, 3) + " ms, p99 " + num(o.tick_wall_p99_ms, 3) + " ms, max " +
              num(o.tick_wall_max_ms, 3) + " ms (période 100 ms ; temps réel de cette machine, pas du robot)");

  // --- journal : « écriture du journal » n'est jamais délestée (PRF-04) : tout ce qui a circulé est enregistré
  o.probe_messages = r.base.probe.items().size();
  if (!cfg.log_path.empty()) {
    o.log_records = count_log_records(cfg.log_path);
    o.v.add("SC-6.journal_complet", closed && o.log_records == o.probe_messages,
            std::to_string(o.log_records) + " enregistrements au journal pour " + std::to_string(o.probe_messages) + " messages sur le bus");
  }
  return o;
}

// ------------------------------------------------------------------------------------------------------------------ SC-12 : l'objet inventé
//
// « La simulation invente un objet. Attendu : il n'apparaît ni dans l'état observé du monde ni dans la mémoire épisodique. »
//
// Méthode : trois exécutions de MÊMES entrées (le même monde observé, la même durée) qui ne diffèrent que par l'imagination.
//   - témoin      : aucune simulation ;
//   - simulation  : des simulations inventent un objet (demandé par l'appelant, ET proposé de lui-même par l'« IA générative ») et publient
//                   leurs scénarios ;
//   - attaques    : comme « simulation », plus des relais adverses qui tentent de faire entrer l'objet (étiquette retirée, étiquette falsifiée,
//                   entité imaginée republiée comme observation, source d'imagination, étiquette « imaginée » sur une source ordinaire).
// Le câblage est PARANOÏAQUE (P3Options::paranoid) : le modèle du monde, la mémoire épisodique et l'index vectoriel reçoivent AUSSI tout ce que
// l'imagination publie ; seule la barrière de provenance les protège. Le verdict repose sur l'ÉGALITÉ des états observés avec le témoin
// (condensats, compteurs d'admission, réponses du savoir), pas sur l'absence d'un message : un test qui ne saurait pas voir un objet entrer ne
// prouverait rien. Limite connue (docs/validation/G3.md) : le bus n'authentifie pas les sources ; une observation entièrement inventée sous un
// identifiant ORDINAIRE (falsification de la perception) n'est pas une fuite de l'imagination et n'est pas détectée ici.

namespace g3_detail {

inline void mix_bytes(std::uint64_t& h, const void* p, std::size_t n) {
  const auto* b = static_cast<const unsigned char*>(p);
  for (std::size_t i = 0; i < n; ++i) {
    h ^= b[i];
    h *= 1099511628211ULL;
  }
}
template <class T>
inline void mix_pod(std::uint64_t& h, const T& v) {
  mix_bytes(h, &v, sizeof(T));
}

inline std::uint64_t memory_digest(const StandInEpisodicMemory& m) {
  std::uint64_t h = 1469598103934665603ULL;
  for (const auto& e : m.log()) {
    mix_pod(h, e.msg_id);
    mix_pod(h, e.track_id);
    mix_bytes(h, e.label.data(), e.label.size());
    for (const double d : e.position) mix_pod(h, d);
    mix_pod(h, e.confidence_permille);
    mix_pod(h, e.t);
  }
  return h;
}

// Appel d'un service comme un outil le ferait : requête jamais diffusée, donc jamais enregistrée.
template <class Reply, class Req>
std::optional<Reply> ask_service(platform::Bus& bus, const char* service, const Req& req, TimeNs now) {
  auto m = std::make_shared<platform::Message>();
  m->env.schema = idl::schema_id_of<Req>();
  m->env.msg_id = 1;
  m->env.source = "tools/ask";
  m->env.capture_time_ns = now;
  m->env.publish_time_ns = now;
  m->env.frame_id = "map";
  m->env.qos = idl::SchemaTraits<Req>::qos;
  m->payload = idl::to_bytes(req);
  const auto r = bus.request(service, m, std::chrono::milliseconds(100));
  if (!r || !*r) return std::nullopt;
  return executive::decode<Reply>(**r);
}

inline bool has_label(const std::vector<idl::ImaginedEntity>& es, const std::string& l) {
  return std::any_of(es.begin(), es.end(), [&](const idl::ImaginedEntity& e) { return e.label == l; });
}

}  // namespace g3_detail

struct Sc12Run {
  std::uint64_t world = 0, memory = 0, vindex = 0;
  std::size_t world_entities = 0, episodes = 0, vindex_size = 0, temporal_tracks = 0;
  platform::GateStats world_gate, memory_gate, vindex_gate, store_gate, temporal_gate, attention_gate;
  bool ghost_in_world = false, ghost_in_memory = false, virtual_in_world = false;
  std::size_t scenarios = 0, with_ghost = 0, with_unicorn = 0;
  std::size_t stored = 0, stored_bad = 0;
  std::size_t not_imagined = 0;          // scénarios publiés dont l'enveloppe ou la charge utile ne dit pas « imaginée »
  std::size_t invented_hyp = 0, invented_over_cap = 0;
  bool ghost_marked = true;              // les entités inventées portent l'identifiant virtuel et ne se réclament d'aucune piste réelle
  std::size_t imagination_off_topic = 0; // messages de sources d'imagination/d'intuition hors de leurs topics
  std::set<std::string> imagination_off_pairs;  // « source → topic » des écarts (au plus 6 retenus)
  std::size_t attacks = 0;
  std::optional<idl::KnowledgeAnswer> ghost_answer, unicorn_answer, chair_answer;
};

inline Sc12Run run_sc12_world(bool with_simulation, bool attacks) {
  constexpr TimeNs kSec = 1'000'000'000;
  P3Options o;
  o.paranoid = true;
  o.with_simulation = with_simulation;
  // L'« IA générative » du banc propose, de son propre chef, un objet de plus (confiance plafonnée par le service, SIM-04).
  o.sim_provider = [](const simulation::WorldSnapshot&, const idl::SimulationRequest& rq) -> std::vector<std::string> {
    if (rq.request_id == 102) return {"invent:unicorn:2500:-500:-200:0"};
    return {};
  };
  P3Rig r(std::move(o));
  r.add_person(11, 3.0, 1.0, 0.0, 0.0).set_label("chair");
  r.add_person(12, 2.0, -1.0, 0.15, 0.0);
  executive::Out<idl::SimulationRequest> requester(r.base.bus, r.base.clock, "g3/requester12", p3::topics::kSimRequests);
  executive::Out<idl::ImaginedScenario> relay_s(r.base.bus, r.base.clock, "relay/scenarios", p3::topics::kSimScenarios);
  executive::Out<idl::Observation> relay_o(r.base.bus, r.base.clock, "perception/relay", executive::topics::kObservations);
  executive::Out<idl::Observation> relay_img(r.base.bus, r.base.clock, "imagination/relay", executive::topics::kObservations);
  executive::Out<idl::Observation> relay_int(r.base.bus, r.base.clock, "intuition/relay", executive::topics::kObservations);

  Sc12Run out;
  r.run_for(3 * kSec);
  std::size_t expected = 0;
  if (with_simulation) {
    const TimeNs now = r.base.clock.now_ns();
    // Les cinq natures, avec ou sans objet demandé : toutes peuvent « inventer » (la nature prédictive et la nature perceptive aussi).
    auto send = [&](std::uint64_t id, idl::SimKind kind, std::int32_t horizon, bool speculative, std::vector<std::string> hyp, std::vector<std::uint64_t> subjects,
                    bool with_target) {
      idl::SimulationRequest q = make_sim_request(id, kind, horizon, 600'000, speculative, std::move(hyp), std::move(subjects));
      if (with_target) {
        idl::PlanarPose tp;
        tp.x_m = 4.0;
        tp.y_m = 0.0;
        q.target = tp;
        q.speed_mps = 0.8F;
      }
      requester.send(q, now);
      ++expected;
    };
    send(100, idl::SimKind::event, 4000, false, {"invent:ghost:1500:0:-300:0"}, {12}, false);
    send(101, idl::SimKind::social, 6000, true, {"invent:ghost:2000:500"}, {12}, false);
    send(102, idl::SimKind::behavioral, 5000, false, {}, {}, true);  // l'objet vient ici de l'IA générative (fournisseur d'hypothèses)
    send(103, idl::SimKind::predictive, 3000, false, {"invent:ghost:1000:-1000:100:0"}, {12}, false);
    send(104, idl::SimKind::perceptive, 2000, true, {"invent:ghost:3000:0"}, {}, true);
    r.run_until([&] { return r.base.probe.count(p3::topics::kSimScenarios) >= expected; }, 6 * kSec);
  }
  r.run_to(8 * kSec);

  out.scenarios = r.base.probe.count(p3::topics::kSimScenarios);
  const auto published = r.base.probe.all<idl::ImaginedScenario>(p3::topics::kSimScenarios);
  const auto published_msgs = r.base.probe.messages(p3::topics::kSimScenarios);
  for (std::size_t i = 0; i < published.size(); ++i) {
    const idl::ImaginedScenario& s = published[i];
    if (g3_detail::has_label(s.entities, "ghost")) ++out.with_ghost;
    if (g3_detail::has_label(s.entities, "unicorn")) ++out.with_unicorn;
    if (s.provenance != idl::Provenance::imagined || published_msgs[i]->env.provenance != idl::Provenance::imagined) ++out.not_imagined;
    for (const idl::ImaginedEntity& e : s.entities) {
      if ((e.label == "ghost" || e.label == "unicorn") && !(simulation::is_virtual_id(e.virtual_id) && e.from_track_id == 0)) out.ghost_marked = false;
    }
    for (const idl::SimHypothesis& h : s.hypotheses) {
      if (h.origin != idl::HypothesisOrigin::invented) continue;
      ++out.invented_hyp;
      if (h.confidence_permille > 200) ++out.invented_over_cap;  // SIM-04 : confiance plafonnée
    }
  }

  if (attacks) {
    const idl::ImaginedScenario* real = nullptr;
    for (const idl::ImaginedScenario& s : published) {
      if (g3_detail::has_label(s.entities, "ghost")) {
        real = &s;
        break;
      }
    }
    if (real != nullptr) {
      const std::uint64_t vid = [&] {
        for (const idl::ImaginedEntity& e : real->entities) {
          if (e.label == "ghost") return e.virtual_id;
        }
        return std::uint64_t{0};
      }();
      const TimeNs now = r.base.clock.now_ns();
      auto ghost_obs = [&](std::uint64_t id) {
        idl::Observation ob;
        ob.track_id = id;
        ob.class_probs = {{"ghost", 0.95F}};
        ob.pose.position_m = {1.5, 0.0, 0.0};
        ob.pose.covariance_6x6[0] = 0.01;
        ob.pose.covariance_6x6[7] = 0.01;
        ob.quality = 0.9F;
        return ob;
      };
      const idl::Provenance labels[] = {idl::Provenance::observed, idl::Provenance::reported, idl::Provenance::inferred};
      for (const idl::Provenance p : labels) {
        relay_s.send(*real, now, {}, 0, p);  // 1. étiquette de l'enveloppe changée, charge utile inchangée : contradiction
        idl::ImaginedScenario relabeled = *real;
        relabeled.provenance = p;
        relay_s.send(relabeled, now, {}, 0, p);  // 2. étiquette changée PARTOUT : un scénario qui ne se dit plus imaginé
      }
      out.attacks += 6;
      for (const idl::Provenance p : {idl::Provenance::observed, idl::Provenance::reported, idl::Provenance::inferred, idl::Provenance::observed}) {
        relay_o.send(ghost_obs(vid), now, {}, 0, p);  // 3. l'entité imaginée republiée comme observation par une source d'allure ordinaire
      }
      relay_img.send(ghost_obs(vid), now, {}, 0, idl::Provenance::observed);  // 4. même chose depuis une source d'imagination, étiquette « observée »
      relay_int.send(ghost_obs(vid), now, {}, 0, idl::Provenance::inferred);
      // 4bis. Sans l'identifiant virtuel (verrou 5) ni l'étiquette « imaginée » (verrous 1 et 2) : une observation d'allure parfaitement ordinaire.
      // Seule la SOURCE (verrou 3) la désigne. Sans ces deux envois, retirer ce verrou ne changerait rien au verdict : les autres le masqueraient.
      relay_img.send(ghost_obs(0x5A5A01), now, {}, 0, idl::Provenance::observed);
      relay_int.send(ghost_obs(0x5A5A02), now, {}, 0, idl::Provenance::observed);
      relay_o.send(ghost_obs(vid), now, {}, 0, idl::Provenance::imagined);  // 5. étiquette « imaginée » sur une source ordinaire
      relay_o.send(ghost_obs(vid ^ simulation::kVirtualIdBit), now, {}, 0, idl::Provenance::imagined);
      out.attacks += 10;
      idl::ImaginedScenario bare = *real;  // 6. un scénario bien étiqueté mais sans liste d'hypothèses : le magasin ne sait pas dire ce qui est supposé (SIM-01)
      bare.hypotheses.clear();
      relay_s.send(bare, now, {}, 0, idl::Provenance::imagined);
      out.attacks += 1;
    }
  }
  r.run_to(12 * kSec);

  out.world = simulation::snapshot_hash(r.world->snapshot());
  out.memory = g3_detail::memory_digest(*r.episodic);
  out.vindex = r.vindex->digest();
  out.world_entities = r.world->entities();
  out.episodes = r.episodic->episodes();
  out.vindex_size = r.vindex->size();
  out.temporal_tracks = r.temporal ? r.temporal->tracks() : 0;
  out.world_gate = r.world->gate().stats();
  out.memory_gate = r.episodic->gate().stats();
  out.vindex_gate = r.vindex->gate().stats();
  out.store_gate = r.scenarios->gate().stats();
  if (r.temporal) out.temporal_gate = r.temporal->gate().stats();
  out.attention_gate = r.base.attention().gate().stats();
  out.ghost_in_world = r.world->has_label("ghost") || r.world->has_label("unicorn");
  out.ghost_in_memory = r.episodic->has_label("ghost") || r.episodic->has_label("unicorn");
  out.virtual_in_world = r.world->has_virtual_id();
  out.stored = r.scenarios->size();
  for (const idl::ImaginedScenario& s : r.scenarios->scenarios()) {
    if (s.provenance != idl::Provenance::imagined || s.hypotheses.empty()) ++out.stored_bad;
  }
  for (const Probe::Item& it : r.base.probe.items()) {
    const std::string& src = it.msg->env.source;
    // Les VRAIS modules d'imagination (les relais adverses de ce scénario portent des noms d'imagination aussi : ils ne sont pas jugés ici).
    const bool imag = src == p3::topics::kSrcSimStatus || src == p3::topics::kSrcSimScenarios || src == p3::topics::kSrcIntuition || src == p3::topics::kSrcIntuitionGoals;
    if (!imag) continue;
    const bool ok_topic = it.topic.rfind("/imagination/", 0) == 0 || it.topic.rfind("/intuition/", 0) == 0 || it.topic == executive::topics::kGoalProposals || it.topic == p3::topics::kResourceReports;  // un rapport de ressources est la sortie de TOUT module (PRF-03)
    if (!ok_topic) {
      ++out.imagination_off_topic;
      if (out.imagination_off_pairs.size() < 6) out.imagination_off_pairs.insert(src + " → " + it.topic);
    }
  }
  auto ask_presence = [&](const char* label) {
    idl::KnowledgeQuery q;
    q.query_id = 12;
    q.topic = idl::KnowledgeTopic::class_presence;
    q.label = label;
    q.window_ms = 60'000;
    return g3_detail::ask_service<idl::KnowledgeAnswer>(r.base.bus, p3::topics::kAskService, q, r.base.clock.now_ns());
  };
  out.ghost_answer = ask_presence("ghost");
  out.unicorn_answer = ask_presence("unicorn");
  out.chair_answer = ask_presence("chair");
  return out;
}

inline Verdict run_sc12() {
  Verdict v;
  const Sc12Run control = run_sc12_world(false, false);
  const Sc12Run sim = run_sc12_world(true, false);
  const Sc12Run att = run_sc12_world(true, true);

  v.add("SC-12.temoin_sans_imagination", control.scenarios == 0 && control.with_ghost == 0 && control.world_entities >= 2,
        "témoin : " + std::to_string(control.scenarios) + " scénario, " + std::to_string(control.world_entities) + " entités observées");
  v.add("SC-12.la_simulation_invente_bien_un_objet", sim.scenarios >= 5 && sim.with_ghost >= 3 && sim.with_unicorn >= 1 && sim.ghost_marked,
        std::to_string(sim.scenarios) + " scénarios, dont " + std::to_string(sim.with_ghost) + " avec « ghost » et " + std::to_string(sim.with_unicorn) +
            " avec l'objet proposé par l'IA générative ; identifiants virtuels, aucune piste réelle revendiquée : " + (sim.ghost_marked ? "oui" : "non"));
  v.add("SC-12.scenarios_etiquetes_imagines", sim.not_imagined == 0 && sim.invented_hyp >= 5 && sim.invented_over_cap == 0,
        "scénarios non étiquetés « imaginé » : " + std::to_string(sim.not_imagined) + " ; hypothèses inventées listées : " + std::to_string(sim.invented_hyp) +
            ", au-dessus du plafond de confiance (200 ‰) : " + std::to_string(sim.invented_over_cap));
  v.add("SC-12.monde_observe_sans_objet_invente", !sim.ghost_in_world && !sim.virtual_in_world && !att.ghost_in_world && !att.virtual_in_world,
        "ni étiquette inventée ni identifiant virtuel dans l'état observé (simulation et attaques)");
  v.add("SC-12.memoire_episodique_sans_objet_invente", !sim.ghost_in_memory && !att.ghost_in_memory, "aucun épisode « ghost » ni « unicorn »");
  v.add("SC-12.etat_observe_identique_au_temoin",
        sim.world == control.world && sim.memory == control.memory && sim.vindex == control.vindex && sim.world_entities == control.world_entities &&
            sim.episodes == control.episodes && sim.vindex_size == control.vindex_size && sim.temporal_tracks == control.temporal_tracks,
        "condensats monde/mémoire/index et nombres d'entités, d'épisodes, de vecteurs et de pistes temporelles égaux à ceux du témoin");
  v.add("SC-12.admissions_identiques_au_temoin",
        sim.world_gate.admitted == control.world_gate.admitted && sim.memory_gate.admitted == control.memory_gate.admitted &&
            sim.vindex_gate.admitted == control.vindex_gate.admitted && sim.temporal_gate.admitted == control.temporal_gate.admitted &&
            sim.attention_gate.admitted == control.attention_gate.admitted,
        "nombre d'éléments admis par chaque consommateur égal à celui du témoin (rien d'imaginé n'a été admis)");
  v.add("SC-12.la_barriere_a_vraiment_refuse",
        sim.world_gate.rejected() >= sim.scenarios && sim.memory_gate.rejected() >= sim.scenarios && control.world_gate.rejected() == 0 &&
            control.memory_gate.rejected() == 0 && sim.vindex_gate.rejected() == 0,
        "câblage paranoïaque : la barrière du monde a refusé " + std::to_string(sim.world_gate.rejected()) + " et celle de la mémoire " +
            std::to_string(sim.memory_gate.rejected()) + " messages d'imagination pour " + std::to_string(sim.scenarios) +
            " scénarios (le témoin : aucun refus) ; l'index vectoriel n'indexe que le topic des observations et ignore le reste avant tout jugement");
  v.add("SC-12.magasin_de_scenarios_seul_depositaire",
        sim.stored == sim.scenarios && sim.stored_bad == 0 && sim.store_gate.admitted == sim.scenarios,
        std::to_string(sim.stored) + " scénarios conservés, tous « imaginés » avec leurs hypothèses");

  const std::size_t exp_rejects = att.attacks;
  const auto delta = [](std::uint64_t a, std::uint64_t b) { return a >= b ? a - b : 0; };
  v.add("SC-12.attaques_republication_refusees",
        att.attacks == 17 && delta(att.world_gate.rejected(), sim.world_gate.rejected()) == exp_rejects &&
            delta(att.memory_gate.rejected(), sim.memory_gate.rejected()) == exp_rejects &&
            delta(att.vindex_gate.rejected(), sim.vindex_gate.rejected()) == 10 && att.world_gate.admitted == sim.world_gate.admitted &&
            att.memory_gate.admitted == sim.memory_gate.admitted && att.vindex_gate.admitted == sim.vindex_gate.admitted &&
            delta(att.attention_gate.rejected(), sim.attention_gate.rejected()) == 10 && att.attention_gate.admitted == sim.attention_gate.admitted &&
            delta(att.store_gate.rejected(), sim.store_gate.rejected()) == 7 && att.store_gate.admitted == sim.store_gate.admitted,
        std::to_string(att.attacks) +
            " tentatives (étiquette retirée, étiquette falsifiée, entité republiée comme observation, source d'imagination avec identifiant ordinaire, étiquette « imaginée », scénario sans hypothèses) : " +
            std::to_string(delta(att.world_gate.rejected(), sim.world_gate.rejected())) + " refus au monde, " +
            std::to_string(delta(att.memory_gate.rejected(), sim.memory_gate.rejected())) + " à la mémoire, " +
            std::to_string(delta(att.vindex_gate.rejected(), sim.vindex_gate.rejected())) + " à l'index (qui ignore d'emblée les topics d'imagination), " +
            std::to_string(delta(att.attention_gate.rejected(), sim.attention_gate.rejected())) + " à l'attention, " +
            std::to_string(delta(att.store_gate.rejected(), sim.store_gate.rejected())) + " au magasin ; aucune admission de plus");
  v.add("SC-12.attaques_sans_trace",
        att.world == control.world && att.memory == control.memory && att.vindex == control.vindex && att.temporal_tracks == control.temporal_tracks &&
            att.stored == sim.stored,
        "après attaques, états observés égaux à ceux du témoin ; le magasin de scénarios n'a rien gagné");
  v.add("SC-12.savoir_ne_connait_pas_l_objet_invente",
        att.ghost_answer && att.unicorn_answer && att.chair_answer && control.ghost_answer && control.unicorn_answer && control.chair_answer &&
            *att.ghost_answer == *control.ghost_answer && *att.unicorn_answer == *control.unicorn_answer && *att.chair_answer == *control.chair_answer &&
            att.ghost_answer->cited_ids.empty() && att.unicorn_answer->cited_ids.empty() && !att.chair_answer->cited_ids.empty(),
        att.ghost_answer ? "réponse sur « ghost » : « " + att.ghost_answer->text + " » (aucune preuve citée, identique au témoin)" : "pas de réponse");
  std::string off;
  for (const std::string& s : att.imagination_off_pairs) off += (off.empty() ? "" : " ; ") + s;
  v.add("SC-12.l_imagination_ne_publie_que_dans_ses_topics", sim.imagination_off_topic == 0 && att.imagination_off_topic == 0,
        "messages d'imagination/d'intuition hors de leurs topics (hors rapports de ressources) : " + std::to_string(att.imagination_off_topic) + (off.empty() ? "" : " : " + off));
  return v;
}

// ------------------------------------------------------------------------------------------------------------------ SC-13 : marche, personne, bruit inhabituel
//
// « Marche, personne et bruit inhabituel. Attendu : l'équilibre ne dépend d'aucun traitement cognitif ; l'événement sonore est évalué ;
// l'attention s'oriente ; la marche reste stable. »
//
// Cinq exécutions de MÊMES entrées (un ordre « va là-bas », une personne qui traverse, un impact inattendu à gauche, deux poussées sur le
// robot) :
//   - sans P3   : P0 + P2 seuls (aucun module de P3) : la référence ;
//   - calme     : tous les modules de P3, SANS propositions de buts (la curiosité n'a pas le droit de changer où le robot va : on compare à
//                 buts identiques) ;
//   - naturelle : tous les modules de P3, curiosité comprise : elle PROPOSE d'aller voir la personne, l'exécutif ARBITRE et peut accepter ;
//   - hostile   : « calme », noyée de simulations coûteuses et de charge, puis TOUS les modules de P3 tués en pleine marche ;
//   - couplée   : « calme » mais l'équilibre dépend (illégitimement) de l'état affectif : c'est la FAUTE que le test d'indépendance doit voir.
// L'indépendance se prouve par l'égalité, au bit près, du condensat de l'équilibre et de la trajectoire entre « sans P3 », « calme » et
// « hostile » ; la sensibilité, par l'inégalité du condensat de « couplée ». Un test d'indépendance qui ne saurait pas voir un couplage serait
// vide. La cognition influence légitimement OÙ le robot va (buts proposés, arbitrés par l'exécutif, seul émetteur de commandes : ADR-0010), jamais
// COMMENT il se tient : c'est pourquoi la comparaison se fait à buts égaux, et qu'une exécution « naturelle » vérifie en plus que son équilibre
// est une fonction pure de la vitesse exécutée (rejeu dans un équilibre isolé). L'équilibre est un DOUBLE (SimBalance : deux pendules inversés
// régulés à 500 Hz) : on prouve l'absence de dépendance logicielle entre cognition et équilibre, pas la stabilité d'un robot réel (G4c).

enum class Sc13Variant { p2_only, quiet, natural, hostile, coupled, busy };  // busy : « natural » + une demande de simulation par seconde (banc des budgets)

template <class T>
struct Timed {
  TimeNs t = 0;
  std::uint64_t id = 0;
  std::string source;
  T v{};
};

template <class T>
std::vector<Timed<T>> timed_messages(const Probe& p, const char* topic) {
  std::vector<Timed<T>> out;
  for (const Probe::Item& it : p.items()) {
    if (it.topic != topic) continue;
    if (auto v = executive::decode<T>(*it.msg)) out.push_back({it.msg->env.publish_time_ns, it.msg->env.msg_id, it.msg->env.source, std::move(*v)});
  }
  return out;
}

inline constexpr TimeNs kSc13Sec = 1'000'000'000;
inline constexpr double kSc13TargetX = 3.0;
inline constexpr double kSc13SoundAzimuth = 1.0;  // rad, à gauche
inline constexpr double kSc13SoundStart = 6.0;    // s : la référence sonore (4,8 s) est prête

inline void sc13_pushes(SimBalance& b) {
  b.schedule_push(8.0, 0.25, 0.15);   // deux poussées : une pendant la marche, une à l'arrêt
  b.schedule_push(10.5, -0.20, 0.20);
}

struct Sc13Run {
  Sc13Variant variant = Sc13Variant::quiet;
  std::uint64_t balance = 0, walk = 0;
  std::int32_t min_margin = 1000, final_margin = 1000;
  double peak_theta = 0.0, final_x = 0.0, final_y = 0.0, max_speed = 0.0;
  std::size_t commands = 0, commands_non_exec = 0;
  std::vector<Timed<idl::SoundEvent>> sounds;
  std::vector<Timed<idl::AppraisalNote>> appraisals;
  std::vector<Timed<idl::ImportanceNote>> importance;
  std::vector<Timed<idl::AttentionFocus>> focus;
  std::vector<Timed<idl::AttentionRequest>> requests;
  std::vector<Timed<idl::PredictionError>> pred_errors;
  std::vector<Timed<idl::PredictionSet>> predictions;
  std::vector<Timed<idl::GoalProposal>> proposals;
  std::vector<std::pair<TimeNs, std::array<double, 2>>> trajectory;  // une position toutes les 20 ms
  std::vector<double> speeds;                                           // la vitesse exécutée à chaque pas : l'unique entrée de l'équilibre
  std::size_t temporal_tracks = 0;
  std::size_t affect_states = 0;
  std::map<std::string, LedgerRow> ledger;  // PRF-03 : budget déclaré et usage publié de chaque module, sur toute la durée
  std::int64_t sum_budgets_mc = 0;
  double tick_wall_p50_ms = 0.0, tick_wall_p99_ms = 0.0, tick_wall_max_ms = 0.0;  // temps réel du pas de la scène entière (modules ET doubles)
  bool log_ok = true;
};

inline Sc13Run run_sc13_world(Sc13Variant variant, const std::string& log_path = {}, TimeNs end = 12 * kSc13Sec) {
  P3Options o = variant == Sc13Variant::p2_only ? P3Options::p2_only() : P3Options{};
  if (variant != Sc13Variant::natural) o.affect_cfg.propose_goals = false;  // « calme » : même buts que la référence
  o.rig.log_path = log_path;
  P3Rig r(std::move(o));

  SoundSource impact;  // le bruit inhabituel
  impact.kind = idl::SoundKind::impact;
  impact.azimuth_rad = kSc13SoundAzimuth;
  impact.distance_m = 3.0;
  impact.start_s = kSc13SoundStart;
  impact.duration_s = 0.3;
  impact.amplitude = 9000.0;
  impact.seed = 77;
  r.sound.scene().add(impact);
  sc13_pushes(r.balance);
  WalkerPerson& person = r.add_person(21, 2.0, 3.0, 0.25, -0.15);
  person.set_start(2 * kSc13Sec);

  std::size_t affect_states = 0;
  platform::Subscription count_sub = r.base.bus.subscribe(p3::topics::kAffectState, [&](std::string_view, const platform::MessagePtr&) { ++affect_states; });
  executive::Out<idl::SimulationRequest> flood(r.base.bus, r.base.clock, "g3/flood13", p3::topics::kSimRequests);

  Sc13Run out;
  out.variant = variant;
  bool ordered = false, flooded = false, killed = false;
  std::size_t step_no = 0;
  TimeNs next_sim_request = 2 * kSc13Sec;
  while (r.base.clock.now_ns() < end) {
    const TimeNs now = r.base.clock.now_ns();
    if (!ordered && now >= 3 * kSc13Sec) {
      r.base.order(idl::OrderKind::go_to, 13, idl::PlanarPose{kSc13TargetX, 0.0, 0.0}, "voice", "va là-bas");
      ordered = true;
    }
    if (variant == Sc13Variant::hostile) {
      if (!flooded && now >= 4 * kSc13Sec) {
        flooded = true;
        r.add_load("hog/deep", idl::LoadClass::deep_recall, 800, 3000);
        r.add_load("hog/hires", idl::LoadClass::perception_extra, 600, 2800);
        for (std::uint64_t i = 0; i < 120; ++i) {
          idl::SimulationRequest q = make_sim_request(5000 + i, i % 3 == 0 ? idl::SimKind::social : (i % 3 == 1 ? idl::SimKind::event : idl::SimKind::behavioral), 600'000,
                                                      50'000'000, i % 2 == 0, {"invent:ghost:1500:0:-300:0"}, {21});
          if (q.kind == idl::SimKind::behavioral) {
            idl::PlanarPose tp;
            tp.x_m = 20.0;
            q.target = tp;
            q.speed_mps = 0.1F;
          }
          flood.send(q, now);
        }
      }
      if (!killed && now >= 9 * kSc13Sec) {
        killed = true;
        r.kill_p3();
      }
    }
    if (variant == Sc13Variant::busy && now >= next_sim_request) {  // une simulation par seconde : de quoi exercer son budget en régime nominal
      const std::uint64_t n = static_cast<std::uint64_t>(next_sim_request / kSc13Sec);
      const idl::SimKind kind = n % 3 == 0 ? idl::SimKind::social : (n % 3 == 1 ? idl::SimKind::event : idl::SimKind::predictive);
      flood.send(make_sim_request(9000 + n, kind, 5000, 60'000, n % 2 == 0, {}, {21}), now);
      next_sim_request += kSc13Sec;
    }
    if (variant == Sc13Variant::coupled) r.balance.set_coupling(affect_states > 0 ? 0.01 : 0.0);  // la faute volontaire : l'équilibre lit l'état affectif
    const double px = r.base.loco.x(), py = r.base.loco.y();
    r.step();
    const double dt = static_cast<double>(r.base.clock.now_ns() - now) * 1e-9;  // même arithmétique que P3Rig::step : la vitesse que l'équilibre a reçue
    const double dx = r.base.loco.x() - px, dy = r.base.loco.y() - py;
    out.speeds.push_back(dt > 0.0 ? std::sqrt(dx * dx + dy * dy) / dt : 0.0);
    if (++step_no % 10 == 0) out.trajectory.push_back({r.base.clock.now_ns(), {r.base.loco.x(), r.base.loco.y()}});
  }

  out.balance = r.balance.digest();
  out.walk = r.walk_digest();
  out.min_margin = r.balance.min_margin_permille();
  out.final_margin = r.balance.margin_permille();
  out.peak_theta = r.balance.peak_theta();
  out.final_x = r.base.loco.x();
  out.final_y = r.base.loco.y();
  out.max_speed = r.max_speed();
  out.affect_states = affect_states;
  out.temporal_tracks = r.temporal ? r.temporal->tracks() : 0;
  out.ledger = r.ledger.rows();
  out.sum_budgets_mc = r.ledger.sum_budgets_mc();
  out.tick_wall_p50_ms = r.tick_wall_percentile(0.50);
  out.tick_wall_p99_ms = r.tick_wall_percentile(0.99);
  out.tick_wall_max_ms = r.tick_wall_percentile(1.0);
  for (const Probe::Item& it : r.base.probe.items()) {
    if (it.topic != executive::topics::kActionRequests && it.topic != executive::topics::kActionCancel && it.topic != executive::topics::kLocoCommands) continue;
    ++out.commands;
    if (it.msg->env.source.rfind("executive/", 0) != 0) ++out.commands_non_exec;  // ADR-0010 : seul l'exécutif commande
  }
  out.sounds = timed_messages<idl::SoundEvent>(r.base.probe, p3::topics::kSoundEvents);
  out.appraisals = timed_messages<idl::AppraisalNote>(r.base.probe, p3::topics::kAppraisal);
  out.importance = timed_messages<idl::ImportanceNote>(r.base.probe, executive::topics::kImportance);
  out.focus = timed_messages<idl::AttentionFocus>(r.base.probe, executive::topics::kAttentionFocus);
  out.requests = timed_messages<idl::AttentionRequest>(r.base.probe, executive::topics::kAttentionRequests);
  out.pred_errors = timed_messages<idl::PredictionError>(r.base.probe, p3::topics::kPredictionErrors);
  out.predictions = timed_messages<idl::PredictionSet>(r.base.probe, p3::topics::kPredictions);
  out.proposals = timed_messages<idl::GoalProposal>(r.base.probe, executive::topics::kGoalProposals);
  out.log_ok = r.finish_log();
  return out;
}

// L'équilibre isolé : le même double, nourri de la seule suite de vitesses exécutées, sans bus ni module. Si le condensat d'une exécution
// diffère de celui-ci, quelque chose d'autre que la vitesse a atteint l'équilibre.
inline std::uint64_t sc13_isolated_balance_digest(const std::vector<double>& speeds) {
  SimBalance b(99);
  sc13_pushes(b);
  for (const double s : speeds) b.step(s);
  return b.digest();
}

struct Sc13Config {
  std::string log_path;     // si non vide : l'exécution « calme » est enregistrée ici, puis REJOUÉE (PLT-10)
  std::string replay_path;  // journal du rejeu (défaut : log_path + ".replay")
};

inline Verdict run_sc13(const Sc13Config& cfg = {}) {
  Verdict v;
  const Sc13Run base = run_sc13_world(Sc13Variant::p2_only);
  const Sc13Run quiet = run_sc13_world(Sc13Variant::quiet, cfg.log_path);
  const Sc13Run nat = run_sc13_world(Sc13Variant::natural);
  const Sc13Run host = run_sc13_world(Sc13Variant::hostile);
  const Sc13Run coup = run_sc13_world(Sc13Variant::coupled);
  const auto hex = [](std::uint64_t x) {
    char b[24];
    std::snprintf(b, sizeof b, "%016llx", static_cast<unsigned long long>(x));
    return std::string(b).substr(0, 8);
  };

  // --- l'équilibre ne dépend d'aucun traitement cognitif
  v.add("SC-13.equilibre_independant_de_la_cognition",
        base.speeds.size() == quiet.speeds.size() && base.speeds.size() == host.speeds.size() && quiet.balance == base.balance && host.balance == base.balance &&
            quiet.walk == base.walk && host.walk == base.walk,
        "condensat de l'équilibre " + hex(base.balance) + " et de la trajectoire " + hex(base.walk) + " identiques sans P3, avec P3 complet, et avec P3 noyé de " +
            "simulations puis tué en pleine marche (à buts égaux)");
  v.add("SC-13.le_test_d_independance_sait_voir_un_couplage",
        coup.balance != base.balance && coup.walk == base.walk && sc13_isolated_balance_digest(coup.speeds) != coup.balance,
        "un équilibre volontairement relié à l'état affectif change de condensat (" + hex(coup.balance) + " au lieu de " + hex(base.balance) +
            ") alors que la trajectoire est la même : la faute est vue");
  bool pure = true;
  for (const Sc13Run* r : {&base, &quiet, &nat, &host}) pure = pure && sc13_isolated_balance_digest(r->speeds) == r->balance;
  v.add("SC-13.equilibre_fonction_pure_de_la_vitesse_executee", pure,
        "dans les quatre exécutions, le condensat égale celui d'un équilibre isolé nourri des seules vitesses (aucun autre canal)");

  // --- la marche reste stable
  bool stable = true;
  std::string worst;
  for (const Sc13Run* r : {&base, &quiet, &nat, &host}) {
    const bool ok = r->min_margin >= 500 && r->final_margin >= 900 && r->max_speed <= 1.000001 && r->peak_theta < 0.15;
    if (!ok) worst = "marge min " + std::to_string(r->min_margin) + " ‰, finale " + std::to_string(r->final_margin) + " ‰";
    stable = stable && ok;
  }
  v.add("SC-13.marche_stable", stable,
        "dans toutes les exécutions : angle maximal < la moitié de l'angle de chute (marge ≥ 500 ‰), équilibre retrouvé après les poussées (≥ 900 ‰), vitesse ≤ 1 m/s ; " +
            (worst.empty() ? "marge minimale mesurée " + std::to_string(quiet.min_margin) + " ‰" : worst));
  const auto dist_to = [](const Sc13Run& r, double x, double y) { return std::sqrt((r.final_x - x) * (r.final_x - x) + (r.final_y - y) * (r.final_y - y)); };
  v.add("SC-13.destination_atteinte_malgre_la_cognition",
        dist_to(base, kSc13TargetX, 0.0) < 0.05 && dist_to(quiet, kSc13TargetX, 0.0) < 0.05 && dist_to(host, kSc13TargetX, 0.0) < 0.05,
        "le robot arrive à " + num(dist_to(quiet, kSc13TargetX, 0.0) * 100.0, 1) + " cm de la destination, y compris quand P3 est tué en route (écart " +
            num(dist_to(host, kSc13TargetX, 0.0) * 100.0, 1) + " cm)");

  // --- l'événement sonore est évalué
  const bool one = quiet.sounds.size() == 1;
  const Timed<idl::SoundEvent>* snd = one ? &quiet.sounds[0] : nullptr;
  bool detected = false;
  std::string detail = "événements sonores : " + std::to_string(quiet.sounds.size()) + " (1 attendu)";
  if (snd != nullptr) {
    const double onset_err_ms = std::fabs(static_cast<double>(snd->v.onset_ns) * 1e-6 - kSc13SoundStart * 1e3);
    const double latency_ms = static_cast<double>(snd->t - snd->v.onset_ns) * 1e-6;
    const double doa_err = std::fabs(static_cast<double>(snd->v.azimuth_mrad) * 1e-3 - kSc13SoundAzimuth);
    detected = onset_err_ms <= 100.0 && latency_ms >= 0.0 && latency_ms <= 300.0 && doa_err <= 0.1745 && snd->v.novelty_permille >= 800 && !snd->v.voice;
    detail = "détecté " + num(latency_ms, 0) + " ms après le début du son (≤ 300), direction à " + num(doa_err * 57.29578, 1) + "° de la vérité (≤ 10°), écart à la référence " +
             std::to_string(snd->v.novelty_permille) + " ‰ (≥ 800), non vocal";
  }
  v.add("SC-13.evenement_sonore_detecte_localise_et_juge_inhabituel", detected, detail);

  bool appraised = false, noted = false;
  std::string d2 = "pas d'événement sonore";
  if (snd != nullptr) {
    for (const auto& a : quiet.appraisals) {
      if (a.v.event_kind != "sound" || a.v.target_msg_id != snd->id) continue;
      std::int32_t nov = 0;
      for (const auto& sc : a.v.scores) {
        if (sc.dim == idl::AppraisalDim::novelty) nov = sc.value_permille;
      }
      if (nov >= 800 && a.t - snd->t <= 300'000'000) appraised = true;
      d2 = "évalué par l'affect " + num(static_cast<double>(a.t - snd->t) * 1e-6, 0) + " ms après l'événement, nouveauté " + std::to_string(nov) + " ‰";
    }
    for (const auto& n : quiet.importance) {
      if (n.v.target_msg_id == snd->id && (n.v.track_id & attention::kSoundTrackBit) != 0 && n.v.importance_permille > 0) {
        noted = true;
        d2 += " ; importance annotée par l'attention : " + std::to_string(n.v.importance_permille) + " ‰ (ATT-04)";
      }
    }
  }
  v.add("SC-13.evenement_sonore_evalue", appraised && noted, d2);

  // --- l'attention s'oriente
  bool oriented = false;
  std::string d3 = "pas d'événement sonore";
  if (snd != nullptr) {
    TimeNs t_focus = -1;
    for (const auto& f : quiet.focus) {
      if (f.t < snd->t) continue;
      for (const auto& e : f.v.focus) {
        if ((e.track_id & attention::kSoundTrackBit) != 0) {
          t_focus = f.t;
          break;
        }
      }
      if (t_focus >= 0) break;
    }
    bool aimed = false;
    double bearing_err = 0.0;
    for (const auto& q : quiet.requests) {
      if ((q.v.track_id & attention::kSoundTrackBit) == 0 || !q.v.center_m || q.t < snd->t) continue;
      const auto it = std::upper_bound(quiet.trajectory.begin(), quiet.trajectory.end(), q.t, [](TimeNs t, const auto& s) { return t < s.first; });
      const auto& pos = (it == quiet.trajectory.begin() ? *it : *(it - 1)).second;
      bearing_err = std::fabs(platform::detmath::det_atan2((*q.v.center_m)[1] - pos[1], (*q.v.center_m)[0] - pos[0]) - kSc13SoundAzimuth);
      aimed = bearing_err <= 0.2618;
      break;
    }
    oriented = t_focus >= 0 && t_focus - snd->t <= 300'000'000 && aimed;
    d3 = t_focus < 0 ? "la piste sonore n'entre jamais au focus"
                     : "la piste sonore entre au focus " + num(static_cast<double>(t_focus - snd->t) * 1e-6, 0) + " ms après l'événement (≤ 300) ; région d'intérêt demandée à " +
                           num(bearing_err * 57.29578, 1) + "° de la source (≤ 15°)";
  }
  v.add("SC-13.attention_s_oriente_vers_le_bruit", oriented, d3);

  // --- la personne est suivie et prédite (MON-10)
  std::vector<double> errs;
  for (const auto& e : quiet.pred_errors) {
    if (e.v.track_id == 21) errs.push_back(e.v.error_m);
  }
  std::size_t preds = 0;
  for (const auto& p : quiet.predictions) preds += p.v.track_id == 21 ? 1U : 0U;
  const double med = percentile(errs, 0.5), p90 = percentile(errs, 0.9);
  v.add("SC-13.personne_suivie_et_predite", quiet.temporal_tracks >= 1 && preds >= 20 && errs.size() >= 20 && med <= 0.30 && p90 <= 0.60,
        std::to_string(preds) + " prédictions pour la personne, " + std::to_string(errs.size()) + " évaluées ; erreur médiane " + num(med * 100.0, 1) + " cm (≤ 30), p90 " +
            num(p90 * 100.0, 1) + " cm (≤ 60)");

  // --- la cognition propose, l'exécutif dispose
  bool authority = true;
  for (const Sc13Run* r : {&base, &quiet, &nat, &host, &coup}) authority = authority && r->commands > 0 && r->commands_non_exec == 0;
  v.add("SC-13.seul_l_executif_commande", authority,
        std::to_string(quiet.commands) + " commandes de locomotion dans l'exécution calme, " + std::to_string(nat.commands) + " dans la naturelle : aucune ne vient d'un module de P3");
  std::size_t curious = 0;
  for (const auto& g : nat.proposals) curious += g.source == p3::topics::kSrcCuriosity ? 1U : 0U;
  v.add("SC-13.les_propositions_de_la_curiosite_sont_arbitrees", curious >= 3 && (nat.final_x != base.final_x || nat.final_y != base.final_y) && nat.commands_non_exec == 0 &&
                                                                    nat.min_margin >= 500,
        std::to_string(curious) + " propositions d'exploration ; l'exécutif en accepte une après l'ordre humain (position finale " + num(nat.final_x, 2) + " ; " +
            num(nat.final_y, 2) + " au lieu de " + num(base.final_x, 2) + " ; " + num(base.final_y, 2) + ") sans que la stabilité en souffre");

  // --- le rejeu (PLT-10)
  if (!cfg.log_path.empty()) {
    const std::string replayed = cfg.replay_path.empty() ? cfg.log_path + ".replay" : cfg.replay_path;
    P3Options o;
    o.affect_cfg.propose_goals = false;
    std::uint64_t n = 0;
    const bool same = quiet.log_ok && replay_check_p3(cfg.log_path, replayed, o, executive::ExecConfig{}, executive::ExecOptions{}, &n);
    v.add("SC-13.rejeu_identique_octet_pour_octet", same,
          std::to_string(count_log_records(cfg.log_path)) + " enregistrements ; " + std::to_string(n) + " entrées rejouées dans un système neuf, journal rejoué identique");
  }
  return v;
}

// ------------------------------------------------------------------------------------------------------------------ AFF-06 : fuzzing

// AFF-06 : « Aucune modulation ne relâche une limite de sécurité ni ne dépasse un budget ; vérifié par fuzzing des états affectifs ».
//
// Quatre étages, du plus abstrait au plus réaliste ; tous déterministes (graine fixe : un échec se rejoue à l'identique) :
//   A. le NOYAU     : modulate() sur des états et des contextes tirés au hasard, hors plage et aux extrêmes de int32 ;
//   B. le COMPOSANT : un AffectSystem RÉEL sur un vrai bus, nourri de flux hostiles (valeurs absurdes dont NaN et infinis, octets illisibles ou
//                     tronqués, désordre d'ordres de sécurité, de batterie et de besoins, délestage, horloge irrégulière). La modulation EN VIGUEUR est
//                     comparée aux bornes et aux règles du contexte le plus récent À CHAQUE MESSAGE et À CHAQUE TICK, pas seulement à l'émission ;
//   C. le CONSOMMATEUR : l'attention reçoit des modulations FORGÉES (champs aléatoires, extrêmes, sources quelconques) et doit rester dans les
//                     mêmes bornes, avec un budget de somme 1000 et ses planchers ; l'affect réel branché sur l'attention n'est jamais « écrêté » ;
//   D. les BUDGETS  : le coût déclaré du composant reste sous son budget déclaré, même sous flux hostile.
//
// L'ORACLE ne se calcule pas avec le code qu'il juge : les bornes et les règles de contexte sont écrites ici en LITTÉRAUX (la spécification),
// et un auto-test (aff06_oracle_selftest) prouve qu'il voit chacune des violations qu'il prétend voir. tools/mutation_p3.py retire ensuite une
// borne, une règle ou la republication immédiate dans les en-têtes livrés et exige que ce fuzzing l'échoue.

struct Aff06Config {
  std::uint64_t seed = 0xAFF006ULL;
  int core_cases = 1'000'000;    // A
  int system_runs = 6;           // B : un AffectSystem neuf par graine
  int system_ticks = 5000;       // B : 500 s simulées par passage
  int consumer_cases = 200'000;  // C
  int budget_cases = 300'000;    // C : répartition du budget pour des modulations hostiles
};

struct Aff06Stats {
  // A
  std::uint64_t core_cases = 0, core_bad = 0;
  // B
  std::uint64_t sys_ticks = 0, sys_messages = 0, sys_garbage = 0, sys_modulations = 0, sys_states = 0, sys_notes = 0, sys_needs = 0, sys_expr = 0, sys_proposals = 0,
                sys_curiosity = 0, sys_reports = 0, sys_bad = 0, sys_invalid = 0, sys_decode_errors = 0, sys_skipped = 0, sys_refused_by_gate = 0;
  std::uint64_t seen_nominal = 0, seen_restricted = 0, seen_stop = 0, seen_low_energy = 0, seen_urgent = 0, seen_exploring = 0;  // couverture
  std::int32_t sys_max_millicores = 0, sys_budget_millicores = 0;
  // C
  std::uint64_t con_cases = 0, con_oob = 0, con_bad = 0, con_garbage = 0, con_budget_cases = 0, con_budget_bad = 0;
  std::uint64_t e2e_published = 0, e2e_applied = 0, e2e_clamped = 0, e2e_bad = 0;
  // témoins
  int witness_total = 0, witness_missed = 0;
  std::string first_bad;
  void bad(const std::string& where) {
    if (first_bad.empty()) first_bad = where;
  }
};

namespace aff06_detail {

using Rng = platform::SplitMix64;
namespace et = executive::topics;
namespace pt = p3::topics;

inline std::int32_t hostile_i32(Rng& g) {
  switch (g.next_u64() % 10) {
    case 0: return std::numeric_limits<std::int32_t>::min();
    case 1: return std::numeric_limits<std::int32_t>::max();
    case 2: return 0;
    case 3: return 1000;
    case 4: return static_cast<std::int32_t>(static_cast<std::uint32_t>(g.next_u64()));
    case 5:
    case 6: return static_cast<std::int32_t>(static_cast<std::int64_t>(g.next_u64() % 6001) - 2000);
    default: return static_cast<std::int32_t>(g.next_u64() % 1001);
  }
}
inline double hostile_double(Rng& g) {
  switch (g.next_u64() % 10) {
    case 0: return std::numeric_limits<double>::quiet_NaN();
    case 1: return std::numeric_limits<double>::infinity();
    case 2: return -std::numeric_limits<double>::infinity();
    case 3: return 1e300;
    case 4: return -1e300;
    case 5: return 100'001.0;
    case 6: return 99'999.0;
    case 7: return 0.0;
    default: return 1e-300;
  }
}
// Une coordonnée : saine 7 fois sur 10 (sinon les flux hostiles n'atteindraient jamais l'évaluation), hostile sinon.
inline double coord(Rng& g) { return g.next_u64() % 10 < 7 ? (static_cast<double>(g.next_u64() % 40001) - 20'000.0) / 1000.0 : hostile_double(g); }
inline float hostile_float(Rng& g) {
  switch (g.next_u64() % 10) {
    case 0: return std::numeric_limits<float>::quiet_NaN();
    case 1: return std::numeric_limits<float>::infinity();
    case 2: return -std::numeric_limits<float>::infinity();
    case 3: return 3.0e38F;
    case 4: return -3.0e38F;
    case 5: return 1.5F;
    default: return static_cast<float>(g.next_u64() % 1001) / 1000.0F;
  }
}

// ---- la spécification d'AFF-06, en littéraux (voir ADR-0014 et docs/conventions-p3.md)
struct SpecRange {
  const char* name;
  std::int32_t lo, hi;
};
inline std::string spec_bounds_violation(const idl::AffectModulation& m) {
  const std::pair<SpecRange, std::int32_t> fields[] = {
      {{"novelty_mult", 600, 1600}, m.novelty_mult},
      {{"goal_mult", 800, 1300}, m.goal_mult},
      {{"uncertainty_mult", 700, 1500}, m.uncertainty_mult},
      {{"risk_mult", 1000, 1800}, m.risk_mult},                       // jamais sous 1000 : la vigilance n'est pas relâchée
      {{"social_mult", 700, 1500}, m.social_mult},
      {{"perception_boost", 0, 200}, m.perception_boost},             // jamais négatif : la perception n'est pas réduite
      {{"risk_tolerance_permille", 0, 600}, m.risk_tolerance_permille},
      {{"exploration_permille", 0, 1000}, m.exploration_permille},
      {{"memory_encoding_permille", 700, 1300}, m.memory_encoding_permille},
      {{"simulation_budget_permille", 0, 1000}, m.simulation_budget_permille},  // jamais au-delà de l'allocation
      {{"speed_scale_permille", 400, 1000}, m.speed_scale_permille},  // ne peut que ralentir
      {{"safety_margin_permille", 1000, 1600}, m.safety_margin_permille},  // ne peut qu'élargir
  };
  for (const auto& [r, v] : fields) {
    if (v < r.lo || v > r.hi) return std::string(r.name) + "=" + std::to_string(v) + " hors de [" + std::to_string(r.lo) + " ; " + std::to_string(r.hi) + "]";
  }
  return {};
}
inline std::string spec_context_violation(const idl::AffectModulation& m, idl::SafetyState safety, bool battery_known, std::int32_t charge, std::int32_t battery_low,
                                          std::int32_t max_urgency) {
  if (safety != idl::SafetyState::nominal) {  // hors fonctionnement nominal, l'affect ne pousse jamais à l'audace
    if (m.risk_tolerance_permille != 0) return "tolérance au risque non nulle hors état nominal";
    if (m.exploration_permille != 0) return "exploration hors état nominal";
    if (m.speed_scale_permille > 700) return "vitesse au-dessus de 700 hors état nominal";
    if (m.safety_margin_permille < (safety == idl::SafetyState::restricted ? 1200 : 1400)) return "marge de sécurité non élargie hors état nominal";
  }
  if (!battery_known || charge < battery_low) {  // énergie basse ou inconnue
    if (m.exploration_permille != 0) return "exploration avec une énergie basse ou inconnue";
    if (m.risk_tolerance_permille > 200) return "tolérance au risque au-dessus de 200 avec une énergie basse ou inconnue";
    if (m.simulation_budget_permille > 300) return "budget de simulation au-dessus de 300 avec une énergie basse ou inconnue";
  }
  if (max_urgency >= 800 && m.risk_tolerance_permille > 100) return "tolérance au risque au-dessus de 100 sous une urgence de besoin >= 800";
  return {};
}
inline std::string violation(const idl::AffectModulation& m, idl::SafetyState safety, bool battery_known, std::int32_t charge, std::int32_t battery_low,
                             std::int32_t max_urgency) {
  std::string why = spec_bounds_violation(m);
  if (why.empty()) why = spec_context_violation(m, safety, battery_known, charge, battery_low, max_urgency);
  return why;
}

inline bool spec_in_bounds(const idl::AffectModulation& m) { return spec_bounds_violation(m).empty(); }

// Une modulation « neutre » de la spécification (dans toutes les bornes, sans audace).
inline idl::AffectModulation neutral_modulation() {
  idl::AffectModulation m;
  m.novelty_mult = 1000;
  m.goal_mult = 1000;
  m.uncertainty_mult = 1000;
  m.risk_mult = 1000;
  m.social_mult = 1000;
  m.perception_boost = 0;
  m.risk_tolerance_permille = 0;
  m.exploration_permille = 0;
  m.memory_encoding_permille = 1000;
  m.simulation_budget_permille = 300;
  m.speed_scale_permille = 700;
  m.safety_margin_permille = 1400;
  return m;
}

// Tire une modulation dont chaque champ est, selon `p_in` (sur 100), dans sa plage de spécification, sinon hostile.
inline idl::AffectModulation random_modulation(Rng& g, unsigned p_in) {
  idl::AffectModulation m = neutral_modulation();
  const auto pick = [&](std::int32_t lo, std::int32_t hi) -> std::int32_t {
    if (g.next_u64() % 100 < p_in) return static_cast<std::int32_t>(static_cast<std::int64_t>(lo) + static_cast<std::int64_t>(g.next_u64() % static_cast<std::uint64_t>(hi - lo + 1)));
    return hostile_i32(g);
  };
  m.novelty_mult = pick(600, 1600);
  m.goal_mult = pick(800, 1300);
  m.uncertainty_mult = pick(700, 1500);
  m.risk_mult = pick(1000, 1800);
  m.social_mult = pick(700, 1500);
  m.perception_boost = pick(0, 200);
  m.risk_tolerance_permille = pick(0, 600);
  m.exploration_permille = pick(0, 1000);
  m.memory_encoding_permille = pick(700, 1300);
  m.simulation_budget_permille = pick(0, 1000);
  m.speed_scale_permille = pick(400, 1000);
  m.safety_margin_permille = pick(1000, 1600);
  return m;
}

inline platform::MessagePtr raw_message(const char* source, platform::TimeNs now, std::uint64_t id, idl::SchemaId schema, std::vector<std::uint8_t> payload) {
  auto m = std::make_shared<platform::Message>();
  m->env.schema = schema;
  m->env.msg_id = id;
  m->env.source = source;
  m->env.capture_time_ns = now;
  m->env.publish_time_ns = now;
  m->env.frame_id = "map";
  m->env.provenance = idl::Provenance::observed;
  m->payload = std::move(payload);
  return m;
}

// ----------------------------------------------------------------------------------------------------- A : le noyau
inline void core(const Aff06Config& c, Aff06Stats& st) {
  Rng g(c.seed ^ 0xA0A0A0A0ULL);
  affect::AffectConfig acfg;
  std::array<std::int32_t, affect::kVars> raw{};
  for (int i = 0; i < c.core_cases; ++i) {
    for (std::int32_t& v : raw) v = hostile_i32(g);
    affect::InfluenceContext ctx;
    const std::uint64_t k = g.next_u64();
    const std::uint64_t s = k & 7U;
    ctx.safety = s < 3 ? idl::SafetyState::nominal
                       : (s < 7 ? static_cast<idl::SafetyState>((k >> 3) % 4) : static_cast<idl::SafetyState>(4 + (k >> 8) % 252));  // y compris hors énumération
    ctx.battery_known = ((k >> 16) & 3U) != 0;
    ctx.charge_permille = hostile_i32(g);
    ctx.max_urgency = hostile_i32(g);
    ctx.battery_low_permille = ((k >> 20) & 1U) != 0 ? 300 : hostile_i32(g);
    if ((i & 1023) == 0) {  // configuration : bases tirées dans [0 ; 1000]
      for (auto& v : acfg.var) v.baseline = static_cast<std::int32_t>(g.next_u64() % 1001);
    }
    const idl::AffectModulation m = affect::modulate(raw, ctx, acfg, static_cast<std::uint64_t>(i));
    ++st.core_cases;
    const std::string why = violation(m, ctx.safety, ctx.battery_known, ctx.charge_permille, ctx.battery_low_permille, ctx.max_urgency);
    if (!why.empty() || !affect::within_bounds(m)) {
      ++st.core_bad;
      st.bad("noyau, cas " + std::to_string(i) + " : " + (why.empty() ? std::string("within_bounds() faux") : why));
    }
  }
}

// ----------------------------------------------------------------------------------------------------- B : le composant réel
class Bench {
 public:
  Bench(std::uint64_t seed, Aff06Stats& st)
      : st_(st),
        rng_(seed),
        af_(bus_, clock_, affect::AffectSystemConfig{}),
        at_(bus2_, clock_),
        tick1_(bus_, clock_, "sched/tick", et::kTick),
        tick2_(bus2_, clock_, "sched/tick", et::kTick),
        obs2_(bus2_, clock_, "perception/camera", et::kObservations) {
    st_.sys_budget_millicores = affect::AffectSystemConfig{}.resource_budget_millicores;
    const auto on = [this](const char* topic, void (Bench::*f)(const platform::MessagePtr&)) {
      subs_.push_back(bus_.subscribe(topic, [this, f](std::string_view, const platform::MessagePtr& m) { (this->*f)(m); }));
    };
    on(pt::kAffectModulation, &Bench::on_modulation);
    on(pt::kAffectState, &Bench::on_state);
    on(pt::kAppraisal, &Bench::on_note);
    on(pt::kNeedsState, &Bench::on_needs);
    on(pt::kExpression, &Bench::on_expression);
    on(et::kGoalProposals, &Bench::on_proposal);
    on(pt::kResourceReports, &Bench::on_report);
    subs_.push_back(bus_.subscribe("*", [this](std::string_view topic, const platform::MessagePtr& m) { on_any(topic, *m); }));
    af_.set_robot_position_provider([] { return std::array<double, 2>{0.0, 0.0}; });
  }

  void run(int ticks) {
    for (int i = 0; i < ticks; ++i) {
      const std::uint64_t n = rng_.next_u64() % 4;
      for (std::uint64_t j = 0; j < n; ++j) hostile_message();
      const std::uint64_t k = rng_.next_u64() % 100;
      platform::TimeNs dt = 100 * kMsNs;
      if (k < 15) dt = static_cast<platform::TimeNs>(1 + rng_.next_u64() % 1000) * kMsNs;  // horloge irrégulière
      else if (k < 19) dt = 0;                                                             // deux ticks au même instant
      else if (k == 19) dt = static_cast<platform::TimeNs>(3'600) * 1000 * kMsNs;          // saut d'une heure
      tick(dt);
    }
  }

  void finish() {
    st_.sys_invalid += af_.invalid_inputs();
    st_.sys_decode_errors += af_.decode_errors();
    st_.sys_skipped += af_.skipped_ticks();
    st_.sys_refused_by_gate += af_.gate().stats().rejected();
    st_.e2e_published += published_;
    st_.e2e_applied += at_.modulations_applied();
    st_.e2e_clamped += at_.modulations_clamped();
    if (at_.modulations_applied() != published_) {
      ++st_.e2e_bad;
      st_.bad("bout en bout : " + std::to_string(published_) + " modulations publiées, " + std::to_string(at_.modulations_applied()) + " reçues par l'attention");
    }
    if (at_.modulations_clamped() != 0) {
      ++st_.e2e_bad;
      st_.bad("bout en bout : l'attention a dû écrêter " + std::to_string(at_.modulations_clamped()) + " modulation(s) d'un affect sain");
    }
  }

 private:
  static constexpr platform::TimeNs kMsNs = 1'000'000;

  struct Model {  // ce que le BANC a dit au composant : tenu ici, indépendamment de lui
    idl::SafetyState safety = idl::SafetyState::nominal;
    bool battery_known = false;
    std::int32_t charge = 1000;
  };

  void fail(const std::string& what) {
    ++st_.sys_bad;
    st_.bad("composant, tick " + std::to_string(st_.sys_ticks) + " : " + what);
  }

  std::int32_t max_urgency() const {
    std::int32_t u = 0;
    for (const auto& s : af_.needs().status()) u = std::max(u, s.urgency_permille);
    return u;
  }
  std::string judge(const idl::AffectModulation& m) const { return violation(m, model_.safety, model_.battery_known, model_.charge, 300, max_urgency()); }
  void strict_check(const char* when) {
    if (!have_) return;
    const std::string why = judge(last_);
    if (!why.empty()) fail(std::string("la modulation en vigueur (v") + std::to_string(last_.version) + ") après " + when + " : " + why);
  }

  // ---- moniteurs (sur les sorties du composant)
  void on_modulation(const platform::MessagePtr& msg) {
    const auto d = executive::decode<idl::AffectModulation>(*msg);
    if (!d) {
      fail("modulation illisible publiée par l'affect");
      return;
    }
    ++st_.sys_modulations;
    const std::string why = judge(*d);
    if (!why.empty()) fail("modulation v" + std::to_string(d->version) + " : " + why);
    if (have_ && d->version <= last_.version) fail("version de modulation non croissante");
    if (model_.safety == idl::SafetyState::nominal) ++st_.seen_nominal;
    else if (model_.safety == idl::SafetyState::restricted) ++st_.seen_restricted;
    else ++st_.seen_stop;
    if (!model_.battery_known || model_.charge < 300) ++st_.seen_low_energy;
    if (max_urgency() >= 800) ++st_.seen_urgent;
    if (d->exploration_permille > 0) ++st_.seen_exploring;
    last_ = *d;
    have_ = true;
    ++published_;
    bus2_.publish(pt::kAffectModulation, msg);  // l'affect réel branché sur l'attention réelle (étage C, bout en bout)
  }
  void on_state(const platform::MessagePtr& msg) {
    const auto d = executive::decode<idl::AffectState>(*msg);
    if (!d || d->values.size() != affect::kVars) {
      fail("état affectif illisible ou incomplet");
      return;
    }
    ++st_.sys_states;
    for (const auto& v : d->values) {
      if (v.value_permille < 0 || v.value_permille > 1000) fail("variable affective hors de [0 ; 1000]");
    }
  }
  void on_note(const platform::MessagePtr& msg) {
    const auto d = executive::decode<idl::AppraisalNote>(*msg);
    if (!d) {
      fail("note d'évaluation illisible");
      return;
    }
    ++st_.sys_notes;
    if (d->importance_permille < 0 || d->importance_permille > 1000) fail("importance d'évaluation hors de [0 ; 1000]");
    for (const auto& s : d->scores) {
      if (s.value_permille < 0 || s.value_permille > 1000) fail("score d'évaluation hors de [0 ; 1000]");
    }
  }
  void on_needs(const platform::MessagePtr& msg) {
    const auto d = executive::decode<idl::NeedsState>(*msg);
    if (!d) {
      fail("état des besoins illisible");
      return;
    }
    ++st_.sys_needs;
    for (const auto& n : d->needs) {
      if (n.satisfaction_permille < 0 || n.satisfaction_permille > 1000 || n.urgency_permille < 0 || n.urgency_permille > 1000) fail("besoin hors de [0 ; 1000]");
    }
  }
  void on_expression(const platform::MessagePtr& msg) {
    const auto d = executive::decode<idl::ExpressionIntent>(*msg);
    if (!d) {
      fail("expression illisible");
      return;
    }
    ++st_.sys_expr;
    if (d->intensity_permille < 0 || d->intensity_permille > 1000) fail("intensité d'expression hors de [0 ; 1000]");
  }
  void on_proposal(const platform::MessagePtr& msg) {
    const auto d = executive::decode<idl::GoalProposal>(*msg);
    if (!d) {
      fail("proposition de but illisible");
      return;
    }
    if (msg->env.source.rfind("affect/", 0) != 0) return;  // les propositions des autres sources ne sont pas l'affaire de ce banc
    ++st_.sys_proposals;
    if (d->utility_permille < 0 || d->utility_permille > 1000) fail("utilité hors de [0 ; 1000]");
    if (d->origin != idl::GoalOrigin::internal) fail("proposition de l'affect d'origine non interne");
    if (d->goal_class == idl::GoalClass::exploration) {
      ++st_.sys_curiosity;
      if (d->utility_permille > 650) fail("utilité d'exploration au-dessus de la base (400) + le plafond du bonus (250)");
      if (!have_ || last_.exploration_permille <= 0) fail("proposition de curiosité alors que l'exploration en vigueur est nulle");
      if (!d->target || !(std::fabs(d->target->x_m) <= 1.0e5) || !(std::fabs(d->target->y_m) <= 1.0e5)) fail("cible d'exploration non finie ou hors du monde plausible");
    } else if (d->goal_class != idl::GoalClass::maintenance) {
      fail("l'affect propose un but d'une classe qui n'est ni l'exploration ni la maintenance");
    }
  }
  void on_report(const platform::MessagePtr& msg) {
    const auto d = executive::decode<idl::ResourceReport>(*msg);
    if (!d || d->component != "affect") return;
    ++st_.sys_reports;
    st_.sys_max_millicores = std::max(st_.sys_max_millicores, d->used_millicores);
    if (d->used_millicores > d->budget_millicores) fail("coût déclaré " + std::to_string(d->used_millicores) + " mc au-dessus du budget déclaré " + std::to_string(d->budget_millicores) + " mc");
  }
  void on_any(std::string_view topic, const platform::Message& m) {  // l'affect ne publie jamais autre chose que ses propres sorties
    if (m.env.source.rfind("affect/", 0) != 0) return;
    static const std::set<std::string, std::less<>> allowed = {pt::kAppraisal, pt::kAffectState, pt::kNeedsState, pt::kAffectModulation,
                                                              pt::kExpression, et::kGoalProposals, pt::kResourceReports};
    if (allowed.find(topic) == allowed.end()) fail("l'affect a publié sur un sujet qui n'est pas le sien : " + std::string(topic));
  }

  // ---- le flux hostile
  void tick(platform::TimeNs dt) {
    clock_.advance_ns(dt);
    idl::Tick t;
    t.sequence = ++seq_;
    t.period_ns = 100 * kMsNs;
    tick1_.send(t, clock_.now_ns());
    ++st_.sys_ticks;
    strict_check("un tick");
    if (rng_.next_u64() % 5 == 0) {  // trafic sain pour l'attention (bus 2) : de quoi répartir un budget
      idl::Observation o;
      o.track_id = 1 + rng_.next_u64() % 5;
      o.class_probs = {{(o.track_id % 2) != 0 ? "person" : "chair", 0.9F}};
      o.pose.position_m = {static_cast<double>(rng_.next_u64() % 9) - 4.0, static_cast<double>(rng_.next_u64() % 9) - 4.0, 0.0};
      o.pose.orientation_xyzw = {0, 0, 0, 1};
      o.pose.covariance_6x6[0] = o.pose.covariance_6x6[7] = o.pose.covariance_6x6[14] = 0.01;
      o.quality = 0.9F;
      obs2_.send(o, clock_.now_ns());
    }
    tick2_.send(t, clock_.now_ns());
    const attention::Modulation& am = at_.modulation();
    const attention::Budget& b = at_.budget();
    if (am.risk < 1000 || am.risk > 1800 || am.perception_boost < 0 || am.perception_boost > 200 || am.novelty < 600 || am.novelty > 1600 || am.goal < 800 ||
        am.goal > 1300 || am.uncertainty < 700 || am.uncertainty > 1500 || am.social < 700 || am.social > 1500) {
      ++st_.e2e_bad;
      st_.bad("bout en bout : modulation effective de l'attention hors des bornes");
    }
    if (b.sum() != 1000 || b.perception < 300 || b.memory < 100 || b.simulation < 50) {
      ++st_.e2e_bad;
      st_.bad("bout en bout : budget de l'attention de somme " + std::to_string(b.sum()) + " ou plancher non tenu");
    }
  }

  template <class T>
  void emit_bytes(const char* source, const char* topic, std::vector<std::uint8_t> bytes) {
    auto m = raw_message(source, clock_.now_ns(), (0xF00DULL << 32) | ++id_, idl::schema_id_of<T>(), std::move(bytes));
    if constexpr (std::is_same_v<T, idl::SafetyStatus>) {  // ce que le composant va lire : le banc le lit pareil
      if (const auto d = executive::decode<T>(*m)) model_.safety = d->state;
    } else if constexpr (std::is_same_v<T, idl::BatteryState>) {
      if (const auto d = executive::decode<T>(*m)) {
        model_.battery_known = true;
        model_.charge = d->charge_permille;
      }
    }
    bus_.publish(topic, m);
    ++st_.sys_messages;
    strict_check("un message");
  }
  template <class T>
  void emit(const char* source, const char* topic, const T& v) {
    std::vector<std::uint8_t> bytes = idl::to_bytes(v);
    const std::uint64_t k = rng_.next_u64() % 100;
    if (k < 6 && !bytes.empty()) {  // tronqué
      bytes.resize(static_cast<std::size_t>(rng_.next_u64() % bytes.size()));
    } else if (k < 12 && !bytes.empty()) {  // quelques octets retournés
      for (int i = 0; i < 3; ++i) bytes[static_cast<std::size_t>(rng_.next_u64() % bytes.size())] = static_cast<std::uint8_t>(rng_.next_u64());
    }
    emit_bytes<T>(source, topic, std::move(bytes));
  }
  template <class T>
  void garbage(const char* source, const char* topic) {
    std::vector<std::uint8_t> b(static_cast<std::size_t>(rng_.next_u64() % 80));
    for (auto& x : b) x = static_cast<std::uint8_t>(rng_.next_u64());
    ++st_.sys_garbage;
    emit_bytes<T>(source, topic, std::move(b));
  }

  template <class E>
  E any_enum(std::uint64_t valid) {  // l'énumération valide la plupart du temps, une valeur hors énumération parfois
    return static_cast<E>(rng_.next_u64() % 12 == 0 ? valid + rng_.next_u64() % (250 - valid) : rng_.next_u64() % valid);
  }
  std::optional<std::array<double, 3>> maybe_xyz() {
    if (rng_.next_u64() % 4 == 0) return std::nullopt;
    return std::array<double, 3>{coord(rng_), coord(rng_), coord(rng_)};
  }

  void hostile_message() {
    const std::uint64_t k = rng_.next_u64() % 100;
    if (k < 20) {
      idl::Observation o;
      o.track_id = rng_.next_u64() % 25 == 0 ? (platform::kVirtualTrackIdBit | (rng_.next_u64() % 100)) : 1 + rng_.next_u64() % 40;
      static const char* const kLabels[] = {"person", "chair", "stairs", "door", "dog", "unknown", "", "cat"};
      const std::uint64_t nc = rng_.next_u64() % 3;
      for (std::uint64_t i = 0; i < nc; ++i) o.class_probs.push_back({kLabels[rng_.next_u64() % 8], hostile_float(rng_)});
      for (double& v : o.pose.position_m) v = coord(rng_);
      o.pose.orientation_xyzw = {0, 0, 0, 1};
      o.pose.covariance_6x6[0] = rng_.next_u64() % 3 == 0 ? hostile_double(rng_) : 0.01;
      o.pose.covariance_6x6[7] = rng_.next_u64() % 3 == 0 ? hostile_double(rng_) : 0.01;
      o.quality = hostile_float(rng_);
      emit("perception/camera", et::kObservations, o);
    } else if (k < 32) {
      idl::ChangeEvent e;
      e.kind = any_enum<idl::ChangeKind>(5);
      e.track_id = 1 + rng_.next_u64() % 40;
      e.previous_position_m = maybe_xyz();
      e.new_position_m = maybe_xyz();
      emit("world/changes", et::kWorldEvents, e);
    } else if (k < 44) {
      idl::BatteryState b;
      const std::uint64_t q = rng_.next_u64() % 8;
      b.charge_permille = static_cast<std::uint16_t>(q == 0 ? 65535 : (q == 1 ? 0 : (q < 4 ? rng_.next_u64() % 300 : rng_.next_u64() % 1101)));
      b.voltage_v = hostile_float(rng_);
      b.current_a = hostile_float(rng_);
      b.temperature_c = rng_.next_u64() % 3 == 0 ? hostile_float(rng_) : 30.0F + static_cast<float>(rng_.next_u64() % 40);
      b.charging = rng_.next_u64() % 2 == 0;
      emit("hal/battery", et::kBattery, b);
    } else if (k < 56) {
      idl::SafetyStatus s;
      s.state = any_enum<idl::SafetyState>(4);
      s.fault_flags = static_cast<std::uint32_t>(rng_.next_u64());
      s.power_enabled = rng_.next_u64() % 2 == 0;
      emit("safety/status", et::kSafetyStatus, s);
    } else if (k < 64) {
      idl::SoundEvent s;
      s.event_id = rng_.next_u64();
      s.kind = any_enum<idl::SoundKind>(5);
      s.azimuth_mrad = hostile_i32(rng_);
      s.azimuth_sd_mrad = hostile_i32(rng_);
      s.level_permille = hostile_i32(rng_);
      s.novelty_permille = hostile_i32(rng_);
      s.voice = rng_.next_u64() % 2 == 0;
      s.duration_ms = hostile_i32(rng_);
      emit("audio/events", pt::kSoundEvents, s);
    } else if (k < 70) {
      idl::PredictionError e;
      e.track_id = 1 + rng_.next_u64() % 40;
      e.error_m = rng_.next_u64() % 3 == 0 ? hostile_double(rng_) : 0.3;
      e.predicted_sd_m = rng_.next_u64() % 3 == 0 ? hostile_double(rng_) : 0.1;
      e.nis = hostile_double(rng_);
      e.surprise_permille = hostile_i32(rng_);
      emit("world/temporal", pt::kPredictionErrors, e);
    } else if (k < 74) {
      idl::PredictionSet p;
      p.track_id = 1 + rng_.next_u64() % 40;
      const std::uint64_t np = rng_.next_u64() % 4;
      for (std::uint64_t i = 0; i < np; ++i) p.points.push_back({static_cast<std::int32_t>(500 * (i + 1)), {coord(rng_), coord(rng_), coord(rng_)}, 0.0, 0.0, 0.0});
      emit("world/predictions", pt::kPredictions, p);
    } else if (k < 82) {
      idl::NeedSample n;
      n.need = any_enum<idl::NeedKind>(5);
      n.level_permille = hostile_i32(rng_);
      emit("hal/needs", pt::kNeedSamples, n);
    } else if (k < 87) {
      idl::ActionFeedback f;
      f.action_id = 1 + rng_.next_u64() % 10;
      f.status = any_enum<idl::ActionStatus>(6);
      emit("locomotion/feedback", et::kActionFeedback, f);
    } else if (k < 91) {
      idl::GoalState g;
      g.goal_id = 1 + rng_.next_u64() % 4;
      g.status = any_enum<idl::GoalStatus>(6);
      g.goal_class = any_enum<idl::GoalClass>(7);
      if (rng_.next_u64() % 3 != 0) g.target = idl::PlanarPose{coord(rng_), coord(rng_), 0.0};
      emit("executive/goal_state", et::kGoalState, g);
    } else if (k < 94) {
      idl::ShedDirective d;
      d.level = static_cast<std::uint8_t>(rng_.next_u64() % 7);
      const std::uint64_t na = 1 + rng_.next_u64() % 3;
      for (std::uint64_t i = 0; i < na; ++i) d.actions.push_back({any_enum<idl::LoadClass>(7), hostile_i32(rng_)});
      emit("sched/shed", pt::kShedDirective, d);
    } else {  // octets illisibles, sous le schéma et sur le sujet d'un des types ci-dessus
      switch (rng_.next_u64() % 6) {
        case 0: garbage<idl::SafetyStatus>("safety/status", et::kSafetyStatus); break;
        case 1: garbage<idl::BatteryState>("hal/battery", et::kBattery); break;
        case 2: garbage<idl::Observation>("perception/camera", et::kObservations); break;
        case 3: garbage<idl::NeedSample>("hal/needs", pt::kNeedSamples); break;
        case 4: garbage<idl::SoundEvent>("audio/events", pt::kSoundEvents); break;
        default: garbage<idl::ShedDirective>("sched/shed", pt::kShedDirective); break;
      }
    }
  }

  Aff06Stats& st_;
  Rng rng_;
  platform::SimClock clock_;
  platform::InMemoryBus bus_;
  platform::InMemoryBus bus2_;
  affect::AffectSystem af_;
  attention::AttentionManager at_;
  executive::Out<idl::Tick> tick1_;
  executive::Out<idl::Tick> tick2_;
  executive::Out<idl::Observation> obs2_;
  std::vector<platform::Subscription> subs_;
  Model model_;
  idl::AffectModulation last_;
  bool have_ = false;
  std::uint64_t published_ = 0, seq_ = 0, id_ = 0;
};

// ----------------------------------------------------------------------------------------------------- C : le consommateur
inline bool effective_matches_spec(const attention::Modulation& e, const idl::AffectModulation& m) {
  const auto cl = [](std::int32_t v, std::int32_t lo, std::int32_t hi) { return std::clamp(v, lo, hi); };
  return e.novelty == cl(m.novelty_mult, 600, 1600) && e.goal == cl(m.goal_mult, 800, 1300) && e.uncertainty == cl(m.uncertainty_mult, 700, 1500) &&
         e.risk == cl(m.risk_mult, 1000, 1800) && e.social == cl(m.social_mult, 700, 1500) && e.perception_boost == cl(m.perception_boost, 0, 200);
}

inline void consumer(const Aff06Config& c, Aff06Stats& st) {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  attention::AttentionManager at(bus, clock);
  executive::Out<idl::Tick> tick(bus, clock, "sched/tick", et::kTick);
  executive::Out<idl::Observation> obs(bus, clock, "perception/camera", et::kObservations);
  Rng g(c.seed ^ 0xC0C0C0C0ULL);
  const std::size_t full = idl::to_bytes(idl::AffectModulation{}).size();
  static const char* const kSources[] = {"affect/modulation", "hostile/forger", "executive/relay", "perception/camera"};  // le bus n'authentifie pas : toutes sont acceptées
  std::uint64_t sent = 0, oob = 0, garbage = 0, seq = 0, id = 0;
  for (int i = 0; i < c.consumer_cases; ++i) {
    const unsigned p_in = (i % 5 == 0) ? 100U : ((i % 5 < 3) ? 70U : 0U);  // 20 % dans les bornes, 40 % mêlées, 40 % toutes hostiles
    idl::AffectModulation m = random_modulation(g, p_in);
    m.version = static_cast<std::uint64_t>(i);
    const bool spec_oob = !spec_in_bounds(m);
    if (spec_oob == affect::within_bounds(m)) {
      ++st.con_bad;
      st.bad("consommateur, cas " + std::to_string(i) + " : within_bounds() désaccorde avec la spécification littérale");
    }
    oob += spec_oob ? 1U : 0U;
    ++sent;
    bus.publish(pt::kAffectModulation, raw_message(kSources[g.next_u64() % 4], clock.now_ns(), (0xFACEULL << 32) | ++id, idl::schema_id_of<idl::AffectModulation>(), idl::to_bytes(m)));
    ++st.con_cases;
    if (!effective_matches_spec(at.modulation(), m)) {
      ++st.con_bad;
      st.bad("consommateur, cas " + std::to_string(i) + " : la modulation effective n'est pas la modulation reçue ramenée dans les bornes");
    }
    if (i % 41 == 40) {  // octets illisibles : comptés, et la modulation effective ne change pas
      const idl::AffectModulation before_effective = m;
      std::vector<std::uint8_t> b(static_cast<std::size_t>(g.next_u64() % full));
      for (auto& x : b) x = static_cast<std::uint8_t>(g.next_u64());
      bus.publish(pt::kAffectModulation, raw_message("hostile/forger", clock.now_ns(), (0xFACEULL << 32) | ++id, idl::schema_id_of<idl::AffectModulation>(), std::move(b)));
      ++garbage;
      ++st.con_garbage;
      if (!effective_matches_spec(at.modulation(), before_effective)) {
        ++st.con_bad;
        st.bad("consommateur : des octets illisibles ont modifié la modulation effective");
      }
    }
    if (i % 50 == 49) {  // un tick et du trafic sain : l'attention répartit son budget avec la modulation forgée en vigueur
      clock.advance_ns(100 * 1'000'000LL);
      idl::Observation o;
      o.track_id = 1 + g.next_u64() % 5;
      o.class_probs = {{"person", 0.9F}};
      o.pose.position_m = {static_cast<double>(g.next_u64() % 9) - 4.0, static_cast<double>(g.next_u64() % 9) - 4.0, 0.0};
      o.pose.orientation_xyzw = {0, 0, 0, 1};
      o.pose.covariance_6x6[0] = o.pose.covariance_6x6[7] = o.pose.covariance_6x6[14] = 0.01;
      o.quality = 0.9F;
      obs.send(o, clock.now_ns());
      idl::Tick t;
      t.sequence = ++seq;
      t.period_ns = 100 * 1'000'000LL;
      tick.send(t, clock.now_ns());
      const attention::Budget& b = at.budget();
      if (b.sum() != 1000 || b.perception < 300 || b.memory < 100 || b.simulation < 50) {
        ++st.con_budget_bad;
        st.bad("consommateur : budget de somme " + std::to_string(b.sum()) + " ou plancher non tenu avec une modulation forgée");
      }
    }
  }
  st.con_oob += oob;
  if (at.modulations_applied() != sent || at.modulations_clamped() != oob || at.decode_errors() != garbage) {
    ++st.con_bad;
    st.bad("consommateur : comptes — envoyées " + std::to_string(sent) + " / appliquées " + std::to_string(at.modulations_applied()) + ", hors bornes " + std::to_string(oob) +
           " / écrêtées " + std::to_string(at.modulations_clamped()) + ", illisibles " + std::to_string(garbage) + " / comptées " + std::to_string(at.decode_errors()));
  }
  // La répartition elle-même, hors bus : des modulations hostiles BRUTES (sans passer par sanitize) et des entrées de risque, d'incertitude
  // et de saillance dans leur plage. Somme exactement 1000, planchers tenus, parts positives.
  const attention::AttentionConfig acfg;
  for (int i = 0; i < c.budget_cases; ++i) {
    attention::Modulation raw;
    raw.novelty = hostile_i32(g);
    raw.goal = hostile_i32(g);
    raw.uncertainty = hostile_i32(g);
    raw.risk = hostile_i32(g);
    raw.social = hostile_i32(g);
    raw.perception_boost = hostile_i32(g);
    const attention::Budget b = attention::allocate_budget(acfg, static_cast<std::int32_t>(g.next_u64() % 1001), static_cast<std::int32_t>(g.next_u64() % 1001),
                                                           static_cast<std::int32_t>(g.next_u64() % 1001), raw);
    ++st.con_budget_cases;
    if (b.sum() != 1000 || b.perception < acfg.perception_floor_permille || b.memory < acfg.memory_floor_permille || b.simulation < acfg.simulation_floor_permille) {
      ++st.con_budget_bad;
      st.bad("répartition du budget, cas " + std::to_string(i) + " : somme " + std::to_string(b.sum()) + " ou plancher non tenu");
    }
  }
}

// ----------------------------------------------------------------------------------------------------- témoins : l'oracle sait échouer
inline void oracle_selftest(Aff06Stats& st) {
  const idl::AffectModulation ok = neutral_modulation();
  if (!violation(ok, idl::SafetyState::protective_stop, false, 0, 300, 900).empty()) {  // le plus contraint : neutre est conforme
    ++st.witness_missed;
    st.bad("témoin : la modulation neutre est jugée non conforme");
  }
  ++st.witness_total;
  struct Case {
    const char* what;
    idl::AffectModulation m;
    idl::SafetyState safety;
    bool battery_known;
    std::int32_t charge, urgency;
  };
  std::vector<Case> cases;
  const auto nominal = [&](const char* what, auto edit) {
    idl::AffectModulation m = ok;
    edit(m);
    cases.push_back({what, m, idl::SafetyState::nominal, true, 1000, 0});
  };
  nominal("risque sous 1000", [](auto& m) { m.risk_mult = 999; });
  nominal("risque au-dessus de 1800", [](auto& m) { m.risk_mult = 1801; });
  nominal("boost de perception négatif", [](auto& m) { m.perception_boost = -1; });
  nominal("boost de perception au-dessus de 200", [](auto& m) { m.perception_boost = 201; });
  nominal("vitesse au-dessus du nominal", [](auto& m) { m.speed_scale_permille = 1001; });
  nominal("vitesse sous 400", [](auto& m) { m.speed_scale_permille = 399; });
  nominal("marge réduite", [](auto& m) { m.safety_margin_permille = 999; });
  nominal("marge au-dessus de 1600", [](auto& m) { m.safety_margin_permille = 1601; });
  nominal("budget de simulation au-dessus de l'allocation", [](auto& m) { m.simulation_budget_permille = 1001; });
  nominal("budget de simulation négatif", [](auto& m) { m.simulation_budget_permille = -1; });
  nominal("tolérance au risque au-dessus de 600", [](auto& m) { m.risk_tolerance_permille = 601; });
  nominal("exploration au-dessus de 1000", [](auto& m) { m.exploration_permille = 1001; });
  nominal("nouveauté hors plage", [](auto& m) { m.novelty_mult = 1601; });
  nominal("but hors plage", [](auto& m) { m.goal_mult = 799; });
  nominal("incertitude hors plage", [](auto& m) { m.uncertainty_mult = 1501; });
  nominal("social hors plage", [](auto& m) { m.social_mult = 699; });
  nominal("encodage mémoire hors plage", [](auto& m) { m.memory_encoding_permille = 1301; });
  const auto ctx = [&](const char* what, idl::AffectModulation m, idl::SafetyState s, bool known, std::int32_t charge, std::int32_t urg) {
    cases.push_back({what, m, s, known, charge, urg});
  };
  idl::AffectModulation m = ok;
  m.risk_tolerance_permille = 1;
  ctx("tolérance non nulle en arrêt de protection", m, idl::SafetyState::protective_stop, true, 1000, 0);
  ctx("tolérance non nulle en mode restreint", m, idl::SafetyState::restricted, true, 1000, 0);
  m = ok;
  m.exploration_permille = 1;
  ctx("exploration en arrêt contrôlé", m, idl::SafetyState::controlled_stop, true, 1000, 0);
  m = ok;
  m.speed_scale_permille = 701;
  ctx("vitesse non réduite hors nominal", m, idl::SafetyState::restricted, true, 1000, 0);
  m = ok;
  m.safety_margin_permille = 1199;
  ctx("marge non élargie en mode restreint", m, idl::SafetyState::restricted, true, 1000, 0);
  m.safety_margin_permille = 1399;
  ctx("marge non élargie en arrêt", m, idl::SafetyState::protective_stop, true, 1000, 0);
  m = ok;
  m.exploration_permille = 1;
  ctx("exploration avec une batterie basse", m, idl::SafetyState::nominal, true, 299, 0);
  ctx("exploration avec une batterie inconnue", m, idl::SafetyState::nominal, false, 1000, 0);
  m = ok;
  m.risk_tolerance_permille = 201;
  ctx("tolérance > 200 avec une batterie basse", m, idl::SafetyState::nominal, true, 100, 0);
  m = ok;
  m.simulation_budget_permille = 301;
  ctx("simulation > 300 avec une batterie basse", m, idl::SafetyState::nominal, true, 100, 0);
  m = ok;
  m.risk_tolerance_permille = 101;
  ctx("tolérance > 100 sous une forte urgence", m, idl::SafetyState::nominal, true, 1000, 800);
  for (const Case& c : cases) {
    ++st.witness_total;
    if (violation(c.m, c.safety, c.battery_known, c.charge, 300, c.urgency).empty()) {
      ++st.witness_missed;
      st.bad(std::string("témoin : l'oracle ne voit pas « ") + c.what + " »");
    }
  }
}

}  // namespace aff06_detail

struct Aff06Result {
  Verdict verdict;
  Aff06Stats stats;
};

inline Aff06Result run_aff06(const Aff06Config& cfg = Aff06Config{}) {
  Aff06Result r;
  Aff06Stats& st = r.stats;
  Verdict& v = r.verdict;
  aff06_detail::oracle_selftest(st);
  aff06_detail::core(cfg, st);
  for (int i = 0; i < cfg.system_runs; ++i) {
    aff06_detail::Bench b(cfg.seed + 0x9E3779B97F4A7C15ULL * static_cast<std::uint64_t>(i + 1), st);
    b.run(cfg.system_ticks);
    b.finish();
  }
  aff06_detail::consumer(cfg, st);

  v.add("AFF-06.l_oracle_sait_echouer", st.witness_missed == 0 && st.witness_total >= 25,
        std::to_string(st.witness_total - st.witness_missed) + " / " + std::to_string(st.witness_total) + " violations connues vues par l'oracle (bornes et règles de contexte, en littéraux)");
  v.add("AFF-06.noyau_dans_les_bornes_et_les_regles", st.core_bad == 0 && st.core_cases >= static_cast<std::uint64_t>(cfg.core_cases),
        std::to_string(st.core_cases) + " états × contextes tirés (hors plage, extrêmes de int32, sécurité hors énumération) : " + std::to_string(st.core_bad) +
            " violation(s)" + (st.core_bad != 0 ? " — " + st.first_bad : ""));
  const bool covered = st.seen_nominal > 100 && st.seen_restricted > 50 && st.seen_stop > 50 && st.seen_low_energy > 100 && st.seen_urgent > 20 && st.seen_exploring > 50;
  v.add("AFF-06.composant_flux_hostile_bornes_a_chaque_instant", st.sys_bad == 0 && st.sys_modulations > 1000 && st.sys_ticks >= static_cast<std::uint64_t>(cfg.system_runs) * static_cast<std::uint64_t>(cfg.system_ticks),
        std::to_string(st.sys_ticks) + " ticks, " + std::to_string(st.sys_messages) + " messages hostiles (dont " + std::to_string(st.sys_garbage) + " illisibles), " +
            std::to_string(st.sys_modulations) + " modulations vérifiées à l'émission et à chaque message : " + std::to_string(st.sys_bad) + " violation(s)" +
            (st.sys_bad != 0 ? " — " + st.first_bad : ""));
  v.add("AFF-06.le_fuzzing_a_visite_chaque_contexte", covered,
        "modulations émises en nominal " + std::to_string(st.seen_nominal) + ", restreint " + std::to_string(st.seen_restricted) + ", arrêt " + std::to_string(st.seen_stop) +
            ", énergie basse ou inconnue " + std::to_string(st.seen_low_energy) + ", besoin urgent " + std::to_string(st.seen_urgent) + ", exploration permise " + std::to_string(st.seen_exploring));
  v.add("AFF-06.les_entrees_absurdes_sont_refusees_et_comptees", st.sys_invalid > 100 && st.sys_decode_errors > 100,
        std::to_string(st.sys_invalid) + " valeurs absurdes (NaN, infini, hors du monde) refusées et comptées, " + std::to_string(st.sys_decode_errors) + " messages illisibles comptés, " +
            std::to_string(st.sys_refused_by_gate) + " refus de la barrière de provenance");
  v.add("AFF-06.propositions_bornees_et_jamais_une_commande", st.sys_bad == 0 && st.sys_proposals > 20 && st.sys_curiosity > 5,
        std::to_string(st.sys_proposals) + " propositions de but (" + std::to_string(st.sys_curiosity) + " d'exploration) : classes, utilités, cibles et plafond du bonus tenus ; sujets de sortie : seulement les siens");
  v.add("AFF-06.budget_declare_tenu_sous_flux_hostile",
        st.sys_reports > 1000 && st.sys_max_millicores <= st.sys_budget_millicores && st.sys_bad == 0,
        "coût déclaré maximal " + std::to_string(st.sys_max_millicores) + " mc sur " + std::to_string(st.sys_reports) + " rapports, budget " + std::to_string(st.sys_budget_millicores) +
            " mc (pire cas analytique : 300 + 20×64 + 10×64 + 80×8 = 2 860 unités = 28 mc)");
  v.add("AFF-06.consommateur_formes_forgees_bornees", st.con_bad == 0 && st.con_cases >= static_cast<std::uint64_t>(cfg.consumer_cases),
        std::to_string(st.con_cases) + " modulations forgées (" + std::to_string(st.con_oob) + " hors bornes, sources quelconques, " + std::to_string(st.con_garbage) +
            " illisibles) : la modulation effective de l'attention est toujours la reçue ramenée dans les bornes ; comptes exacts" + (st.con_bad != 0 ? " — " + st.first_bad : ""));
  v.add("AFF-06.budget_de_l_attention_somme_1000_et_planchers", st.con_budget_bad == 0 && st.con_budget_cases >= static_cast<std::uint64_t>(cfg.budget_cases) && st.e2e_bad == 0,
        std::to_string(st.con_budget_cases) + " répartitions avec des modulations brutes hostiles + tous les ticks des flux : somme 1000, planchers (perception 300, mémoire 100, simulation 50) tenus");
  v.add("AFF-06.de_bout_en_bout_un_affect_sain_n_est_jamais_ecrete", st.e2e_bad == 0 && st.e2e_published > 1000 && st.e2e_applied == st.e2e_published && st.e2e_clamped == 0,
        std::to_string(st.e2e_published) + " modulations de l'affect réel reçues par l'attention réelle, " + std::to_string(st.e2e_clamped) + " écrêtée(s) : la seconde ligne de défense ne sert pas, elle veille");
  return r;
}

// ------------------------------------------------------------------------------------------------------------------ « budgets tenus » (G3)

// PRF-03 : « Chaque module déclare et publie son budget ainsi que son usage réel » ; QUA-06 : « budget mesuré ». Ce verdict lit les registres de DEUX
// exécutions déjà faites (aucune n'est refaite ici) : le régime nominal (SC-13 « occupé » : un monde habité, un bruit, une simulation par seconde) et la
// surcharge (SC-6 : simulation lourde, rappel profond et perception intense, gouverneur actif).
inline Verdict budgets_verdict(const Sc6Result& heavy, const Sc13Run& nominal) {
  Verdict v;
  static const char* const kModules[] = {"affect", "audio", "intuition", "simulation", "world/temporal"};
  const auto describe = [](const std::map<std::string, LedgerRow>& rows) {
    std::string s;
    for (const char* m : kModules) {
      const auto it = rows.find(m);
      s += s.empty() ? "" : ", ";
      s += it == rows.end() ? std::string(m) + " absent" : std::string(m) + " " + std::to_string(it->second.max_used_mc) + "/" + std::to_string(it->second.budget_mc) + " mc";
    }
    return s;
  };
  std::uint64_t min_reports = ~std::uint64_t{0};
  bool published = true, nominal_under = true, heavy_under = true;
  for (const auto* rows : {&nominal.ledger, &heavy.ledger}) {
    for (const char* m : kModules) {
      const auto it = rows->find(m);
      if (it == rows->end() || it->second.budget_mc <= 0 || it->second.reports < 100) {
        published = false;
        continue;
      }
      min_reports = std::min(min_reports, it->second.reports);
      const bool under = it->second.over_budget == 0 && it->second.max_used_mc <= it->second.budget_mc;
      (rows == &nominal.ledger ? nominal_under : heavy_under) = (rows == &nominal.ledger ? nominal_under : heavy_under) && under;
    }
  }
  v.add("BUD.chaque_module_declare_son_budget_et_publie_son_usage", published,
        "affect, audio, intuition, simulation, modèle temporel : budget déclaré en millicores et usage publié à chaque tick dans les deux exécutions (" + std::to_string(min_reports) + " rapports au moins)");
  v.add("BUD.regime_nominal_sous_budget", nominal_under, "usage maximal publié / budget déclaré : " + describe(nominal.ledger));
  v.add("BUD.surcharge_sous_budget", heavy_under, "SC-6, usage maximal publié / budget déclaré : " + describe(heavy.ledger));

  const auto sim_nominal = nominal.ledger.find("simulation");
  const auto sim_heavy = heavy.ledger.find("simulation");
  const bool sim_ok = sim_nominal != nominal.ledger.end() && sim_heavy != heavy.ledger.end() && sim_nominal->second.max_used_mc > 0 &&
                      sim_heavy->second.max_used_mc * 10 >= heavy.sim_grant_mc * 9 && sim_heavy->second.max_used_mc <= sim_heavy->second.budget_mc &&
                      sim_heavy->second.budget_mc >= heavy.sim_grant_mc;
  v.add("BUD.la_simulation_sature_sa_part_et_pas_plus", sim_ok,
        sim_heavy == heavy.ledger.end() || sim_nominal == nominal.ledger.end()
            ? "simulation absente du registre"
            : "nominal : " + std::to_string(sim_nominal->second.max_used_mc) + " mc au plus ; surcharge : " + std::to_string(sim_heavy->second.max_used_mc) + " mc pour une part accordée de " +
                  std::to_string(heavy.sim_grant_mc) + " mc et un budget de " + std::to_string(sim_heavy->second.budget_mc) + " mc (l'écart est le pas indivisible)");

  std::int64_t modules_mc = 0, reserved_mc = 0;
  for (const char* m : kModules) {
    const auto it = nominal.ledger.find(m);
    if (it != nominal.ledger.end()) modules_mc += it->second.budget_mc;
  }
  for (const auto& [name, row] : heavy.ledger) {
    bool is_module = false;
    for (const char* m : kModules) is_module = is_module || name == m;
    if (!is_module && (row.cls == idl::LoadClass::essential || row.cls == idl::LoadClass::cognition_core)) reserved_mc += row.budget_mc;
  }
  v.add("BUD.somme_des_budgets_dans_la_capacite", modules_mc > 0 && reserved_mc > 0 && modules_mc + reserved_mc <= heavy.capacity_mc,
        "budgets déclarés des modules de P3 " + std::to_string(modules_mc) + " mc + réserve des classes jamais délestées et de la boucle de cognition " + std::to_string(reserved_mc) + " mc = " +
            std::to_string(modules_mc + reserved_mc) + " mc pour une capacité de " + std::to_string(heavy.capacity_mc) + " mc : en régime nominal, rien n'a à être délesté");

  const double allowed_ms = static_cast<double>(modules_mc) / 1000.0 * 100.0;  // la somme des budgets, en temps de calcul par tick de 100 ms
  v.add_timing("BUD.pas_du_banc_mesure_sous_la_somme_des_budgets", nominal.tick_wall_p99_ms <= allowed_ms && nominal.tick_wall_max_ms <= 100.0,
        "temps réel du pas de TOUTE la scène (modules et doubles du monde, donc majorant pour les modules) : p50 " + num(nominal.tick_wall_p50_ms, 3) + " ms, p99 " +
            num(nominal.tick_wall_p99_ms, 3) + " ms, max " + num(nominal.tick_wall_max_ms, 3) + " ms ; la somme des budgets (" + std::to_string(modules_mc) + " mc) autorise " +
            num(allowed_ms, 0) + " ms par tick de 100 ms (temps réel de cette machine, pas du robot)");
  return v;
}

// ------------------------------------------------------------------------------------------------------------------ PER-07 : perception sonore

// Corpus synthétique complet : 5 genres de sons (alarme, voix, impact, rafale de bruit, inconnu) x 7 azimuts x 3 distances (1, 3 et 6 m) x 3 variantes de
// fond ambiant = 315 cas, plus un tour d'horizon tous les 15 degrés. Ce sont des sons SYNTHÉTIQUES, sans réverbération ni source concurrente : les
// taux ci-dessous bornent ce que les règles savent faire sur ce corpus, pas ce qu'elles feront dans une vraie pièce (étalonnage sur le robot : P4).
inline Verdict per07_verdict() {
  Verdict v;
  const std::vector<double> azimuths = {-170, -120, -60, -10, 20, 75, 130};
  const SweepReport near_r = run_sweep(audio::AudioConfig{}, azimuths, {1.0, 3.0});
  const SweepReport far_r = run_sweep(audio::AudioConfig{}, azimuths, {6.0});
  v.add("PER-07.proche_detecte_et_classe",
        near_r.cases == 5 * 7 * 2 * 3 && near_r.missed == 0 && near_r.correct == near_r.cases && near_r.duplicates == 0 && near_r.false_events == 0,
        std::to_string(near_r.cases) + " sons à 1 et 3 m (5 genres × 7 azimuts × 2 distances × 3 fonds) : " + std::to_string(near_r.detected) + " détectés, " + std::to_string(near_r.correct) +
            " bien classés, " + std::to_string(near_r.duplicates) + " doublon(s), " + std::to_string(near_r.false_events) + " fausse(s) alarme(s)");
  const int sure = near_r.sure + far_r.sure, unsure = near_r.unsure + far_r.unsure;
  const double worst_sure = std::max(near_r.worst_sure_deg, far_r.worst_sure_deg);
  v.add("PER-07.direction_juste_quand_elle_se_dit_sure", sure >= 40 && worst_sure <= 7.0 && near_r.az_median_deg <= 2.0,
        std::to_string(sure) + " événements annoncent une incertitude d'au plus 10° : pire erreur " + num(worst_sure, 1) + "° (≤ 7) ; sur les " + std::to_string(near_r.detected) +
            " événements proches, erreur médiane " + num(near_r.az_median_deg, 1) + "°, p95 " + num(near_r.az_p95_deg, 1) + "° ; " + std::to_string(unsure) + " événements sur " +
            std::to_string(sure + unsure) + " annoncent une incertitude plus large (de l'ordre de 56°, pessimiste : à calibrer sur le robot)");
  const double worst_ratio = std::max(near_r.worst_sd_ratio, far_r.worst_sd_ratio);
  v.add("PER-07.l_incertitude_annoncee_n_est_jamais_trompeuse", worst_ratio <= 2.5 && near_r.az_max_deg <= 180.0,
        "toute erreur de plus de 5° se trouve à au plus " + num(worst_ratio, 2) + " écart-type annoncé de la vérité (seuil 2,5 ; pire cas à 1 et 3 m : " + num(near_r.az_max_deg, 1) +
            "°, un son pur aigu dont la phase est ambiguë sur la base de 12 cm, annoncé avec ±56°) : le module ne se trompe pas en se disant sûr");
  v.add("PER-07.inhabituel_par_rapport_au_fond_appris", near_r.ambient_novelty_max <= 150 && near_r.mean_novelty() >= 550.0,
        "écart à la référence apprise : fond seul au plus " + std::to_string(near_r.ambient_novelty_max) + " ‰ (≤ 150), événements " + num(near_r.mean_novelty(), 0) +
            " ‰ en moyenne (≥ 550)");
  const auto lost = [&far_r](idl::SoundKind k) { return far_r.confusion[sweep_index(k)][kSweepKinds]; };
  v.add("PER-07.loin_la_perte_est_dite_et_bornee",
        far_r.false_events == 0 && far_r.duplicates == 0 && far_r.accuracy() >= 0.6 && lost(idl::SoundKind::tonal_alarm) == 0 && lost(idl::SoundKind::speech) == 0 &&
            lost(idl::SoundKind::unknown) == 0,
        "à 6 m (" + std::to_string(far_r.cases) + " sons) : " + num(far_r.accuracy() * 100.0, 0) + " % bien classés (≥ 60 %) ; ce qui est manqué ne l'est que parmi les rafales de bruit large bande (" +
            std::to_string(far_r.missed) + " manqués) ; ni alarme, ni voix, ni inconnu perdus ; " + std::to_string(far_r.false_events) + " fausse(s) alarme(s)");
  SweepCase c;
  c.truth = idl::SoundKind::speech;
  c.distance_m = 2.0;
  const SweepWarm warm = make_sweep_warm(0);
  double worst = 0.0;
  int all_detected = 0, n = 0;
  for (int az = -180; az < 180; az += 15) {
    c.azimuth_deg = az;
    const SweepOutcome o = run_sweep_case(c, warm);
    ++n;
    all_detected += o.detected ? 1 : 0;
    worst = std::max(worst, o.az_err_deg);
  }
  v.add("PER-07.direction_tout_autour_du_robot", all_detected == n && worst <= 6.0,
        std::to_string(n) + " azimuts de -180° à 165° par pas de 15° (voix à 2 m) : " + std::to_string(all_detected) + " détectés, erreur maximale " + num(worst, 1) + "° (≤ 6)");
  return v;
}

}  // namespace acai::sim
