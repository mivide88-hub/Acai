// Gouverneur de charge (PRF-03, PRF-04) : ordre du délestage, hystérésis, classe « essential » jamais touchée, robustesse des entrées.
#include <algorithm>
#include <set>
#include <string>
#include <vector>

#include "../testing.hpp"
#include "acai/p3/load_governor.hpp"
#include "acai/sim/exec_world.hpp"
#include "p3_support.hpp"

using namespace acai;
using acai::executive::Out;
namespace et = acai::executive::topics;
namespace pt = acai::p3::topics;

namespace {

constexpr platform::TimeNs kTickNs = 100'000'000;

struct GovRig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  sim::Probe probe{bus};
  p3::LoadGovernor gov;
  Out<idl::Tick> tick{bus, clock, "sched/tick", et::kTick};
  Out<idl::ResourceReport> rep{bus, clock, "load/test", pt::kResourceReports};
  std::uint64_t seq = 0;

  explicit GovRig(p3::LoadConfig cfg = p3::LoadConfig{}) : gov(bus, clock, cfg) {}

  void report(const std::string& component, idl::LoadClass cls, std::int32_t used, std::int32_t budget = 1000) {
    idl::ResourceReport r;
    r.component = component;
    r.cls = cls;
    r.used_millicores = used;
    r.budget_millicores = budget;
    r.tick_seq = seq;
    rep.send(r, clock.now_ns());
  }
  void step() {
    clock.advance_ns(kTickNs);
    idl::Tick t;
    t.sequence = ++seq;
    t.period_ns = kTickNs;
    tick.send(t, clock.now_ns());
  }
};

struct Workload {
  std::int32_t consolidation = 0, simulation = 0, deep_recall = 0, language = 0, perception_extra = 0, cognition_core = 0, essential = 0;
  // Ce qu'une classe consomme quand elle est autorisée ; délestée, elle ne consomme plus que `shed_residual`.
};

// Une charge qui réagit aux directives, comme de vrais modules : classe délestée → 0 (cognition : divisée par 2).
void run_reactive(GovRig& r, const Workload& w, int ticks, int scale = 1) {
  for (int t = 0; t < ticks; ++t) {
    const idl::ShedDirective& d = r.gov.directive();
    const auto share = [&](idl::LoadClass c, std::int32_t demand) {
      return static_cast<std::int32_t>(static_cast<std::int64_t>(demand) * scale * (d.actions.empty() ? 1000 : p3::allowed_of(d, c)) / 1000);
    };
    r.report("consolidation", idl::LoadClass::consolidation, share(idl::LoadClass::consolidation, w.consolidation));
    r.report("simulation", idl::LoadClass::simulation, share(idl::LoadClass::simulation, w.simulation));
    r.report("recall", idl::LoadClass::deep_recall, share(idl::LoadClass::deep_recall, w.deep_recall));
    r.report("language", idl::LoadClass::language, share(idl::LoadClass::language, w.language));
    r.report("perception", idl::LoadClass::perception_extra, share(idl::LoadClass::perception_extra, w.perception_extra));
    r.report("cognition", idl::LoadClass::cognition_core, share(idl::LoadClass::cognition_core, w.cognition_core));
    r.report("safety", idl::LoadClass::essential, static_cast<std::int32_t>(w.essential * scale));
    r.step();
  }
}

}  // namespace

ACAI_TEST(governor_shed_order_is_prf04_and_essential_is_never_shed) {
  const auto& steps = p3::shed_steps();
  CHECK_EQ(steps.size(), std::size_t{5});
  CHECK(steps[0].classes[0] == idl::LoadClass::consolidation);                                                // 1) consolidation hors ligne
  CHECK(steps[1].classes[0] == idl::LoadClass::simulation);                                                   // 2) simulation spéculative
  CHECK(steps[2].classes[0] == idl::LoadClass::deep_recall && steps[2].classes[1] == idl::LoadClass::language);  // 3) rappel profond + langage
  CHECK(steps[3].classes[0] == idl::LoadClass::perception_extra);                                             // 4) perception hors zones d'intérêt
  CHECK(steps[4].classes[0] == idl::LoadClass::cognition_core);                                               // 5) fréquence de la cognition
  // À chaque niveau, l'ensemble délesté est un préfixe de cet ordre ; `essential` est à 1000 partout, même hors plage.
  for (int level = -3; level <= 9; ++level) {
    CHECK_EQ(p3::allowed_permille(level, idl::LoadClass::essential), 1000);
    std::set<std::string> shed_now;
    for (const idl::LoadClass c : p3::kAllLoadClasses) {
      if (p3::allowed_permille(level, c) < 1000) shed_now.insert(std::to_string(static_cast<int>(c)));
    }
    const int lv = std::clamp(level, 0, p3::kMaxShedLevel);
    std::size_t expected = 0;
    for (int i = 0; i < lv; ++i) expected += static_cast<std::size_t>(steps[static_cast<std::size_t>(i)].count);
    CHECK_EQ(shed_now.size(), expected);
  }
  CHECK_EQ(p3::allowed_permille(0, idl::LoadClass::simulation), 1000);
  CHECK_EQ(p3::allowed_permille(1, idl::LoadClass::simulation), 1000);
  CHECK_EQ(p3::allowed_permille(2, idl::LoadClass::simulation), 0);
  CHECK_EQ(p3::allowed_permille(5, idl::LoadClass::cognition_core), 500);  // la cognition ralentit mais ne s'arrête pas
  CHECK_EQ(p3::allowed_permille(4, idl::LoadClass::cognition_core), 1000);
}

ACAI_TEST(governor_config_validation) {
  CHECK(p3::validate(p3::LoadConfig{}).empty());
  const auto bad = [](auto mutate) {
    p3::LoadConfig c;
    mutate(c);
    return !p3::validate(c).empty();
  };
  CHECK(bad([](p3::LoadConfig& c) { c.capacity_millicores = 0; }));
  CHECK(bad([](p3::LoadConfig& c) { c.exit_permille = c.enter_permille; }));
  CHECK(bad([](p3::LoadConfig& c) { c.enter_permille = 1001; }));
  CHECK(bad([](p3::LoadConfig& c) { c.exit_permille = 0; }));
  CHECK(bad([](p3::LoadConfig& c) { c.up_ticks = 0; }));
  CHECK(bad([](p3::LoadConfig& c) { c.down_ticks = 0; }));
  CHECK(bad([](p3::LoadConfig& c) { c.max_components = 0; }));
  CHECK(bad([](p3::LoadConfig& c) { c.demand_forget_ticks = -1; }));
  p3::LoadConfig never;
  never.demand_forget_ticks = 0;  // 0 = ne jamais oublier : valide
  CHECK(p3::validate(never).empty());
}

ACAI_TEST(governor_overload_sheds_one_step_per_tick_in_prf04_order) {
  GovRig r;
  Workload w;  // tout demande énormément : 5 classes à 1200 mc + sécurité 400 = 6400 mc pour 4000 de capacité
  w.consolidation = w.simulation = w.deep_recall = w.perception_extra = w.cognition_core = 1200;
  w.essential = 400;
  run_reactive(r, w, 12);
  CHECK(r.gov.level_history().size() >= 3);
  for (std::size_t i = 0; i < r.gov.level_history().size(); ++i) CHECK_EQ(r.gov.level_history()[i], static_cast<int>(i) + 1);  // 1, 2, 3, ... : dans l'ordre
  // Chaque directive publiée porte les parts de chaque classe, une version croissante et une raison lisible.
  const auto ds = r.probe.all<idl::ShedDirective>(pt::kShedDirective);
  CHECK(!ds.empty());
  for (std::size_t i = 1; i < ds.size(); ++i) CHECK(ds[i].version > ds[i - 1].version);
  for (const auto& d : ds) {
    CHECK_EQ(d.actions.size(), p3::kAllLoadClasses.size());
    CHECK_EQ(p3::allowed_of(d, idl::LoadClass::essential), 1000);
    CHECK(!d.reason.empty());
    CHECK_EQ(p3::allowed_of(d, idl::LoadClass::simulation) == 0, d.level >= 2);
    CHECK_EQ(p3::allowed_of(d, idl::LoadClass::consolidation) == 0, d.level >= 1);
    if (d.level < 2) CHECK_EQ(p3::allowed_of(d, idl::LoadClass::deep_recall), 1000);  // jamais le rappel avant la simulation
  }
  // Les sources de la directive : le gouverneur, jamais un module qui se délesterait lui-même.
  for (const auto& it : r.probe.items()) {
    if (it.topic == pt::kShedDirective) CHECK(it.msg->env.source == pt::kSrcShed);
  }
}

ACAI_TEST(governor_stops_shedding_once_the_load_fits_and_does_not_overshoot) {
  GovRig r;
  Workload w;  // 1500 (consolidation) + 1500 (simulation) + 600 (cognition) + 500 (sécurité) = 4100 mc pour 4000
  w.consolidation = 1500;
  w.simulation = 1500;
  w.cognition_core = 600;
  w.essential = 500;
  run_reactive(r, w, 200);
  CHECK_EQ(r.gov.level(), 1);  // la consolidation seule suffit (charge 2600 / 4000 = 65 %) : on ne va pas plus loin
  CHECK(r.gov.load_permille() < 900);
  CHECK_EQ(p3::allowed_of(r.gov.directive(), idl::LoadClass::simulation), 1000);  // la simulation spéculative n'est PAS sacrifiée pour rien
}

ACAI_TEST(governor_essential_alone_cannot_be_shed_whatever_the_load) {
  GovRig r;
  Workload w;
  w.essential = 9000;  // la sécurité seule dépasse la capacité : on délestera tout le reste, jamais elle
  run_reactive(r, w, 30);
  CHECK_EQ(r.gov.level(), p3::kMaxShedLevel);
  CHECK_EQ(p3::allowed_of(r.gov.directive(), idl::LoadClass::essential), 1000);
  for (const auto& d : r.probe.all<idl::ShedDirective>(pt::kShedDirective)) CHECK_EQ(p3::allowed_of(d, idl::LoadClass::essential), 1000);
  CHECK_EQ(p3::allowed_of(r.gov.directive(), idl::LoadClass::cognition_core), 500);
}

ACAI_TEST(governor_hysteresis_prevents_flapping_and_releases_only_when_the_return_would_fit) {
  GovRig r;
  Workload w;
  w.simulation = 2000;
  w.perception_extra = 1500;
  w.cognition_core = 600;  // 4100 mc : surcharge
  run_reactive(r, w, 300);
  // La simulation est délestée (niveau 2). La charge est alors 2100 (52 %), mais son retour la ferait à 102 % : on ne relâche pas, pas de battement.
  CHECK_EQ(r.gov.level(), 2);
  CHECK_EQ(r.gov.level_changes(), std::uint64_t{2});  // 0 -> 1 -> 2, puis plus rien en 300 ticks
  // La perception se calme : le retour de la simulation tiendrait (700 + 2000 = 67 % < 70 %) : relâchement après 20 ticks de calme, pas avant.
  w.perception_extra = 100;
  const std::uint64_t before = r.gov.level_changes();
  int ticks_until_release = 0;
  for (; ticks_until_release < 200 && r.gov.level_changes() == before; ++ticks_until_release) run_reactive(r, w, 1);
  CHECK(ticks_until_release >= 20 && ticks_until_release <= 25);
  CHECK_EQ(r.gov.level(), 1);
  CHECK_EQ(p3::allowed_of(r.gov.directive(), idl::LoadClass::simulation), 1000);  // la simulation est rendue en premier (ordre inverse de PRF-04)
  // La consolidation, qui ne demande rien ici, est rendue ensuite (le retour tient aussi) : on revient au niveau 0 puis on s'y tient. Au total, deux
  // relâchements en 300 ticks et AUCUNE rechute : la simulation revenue avec sa demande (2000 mc) ne recrée pas de surcharge.
  run_reactive(r, w, 300);
  CHECK_EQ(r.gov.level(), 0);
  CHECK_EQ(r.gov.level_changes(), before + 2);
  CHECK(r.gov.load_permille() < 900);
  CHECK_EQ(p3::allowed_of(r.gov.directive(), idl::LoadClass::simulation), 1000);
}

// --- Oubli de la demande d'une classe délestée : sans lui, une surcharge disparue pendant le délestage ne serait jamais relâchée.

ACAI_TEST(governor_releases_a_shed_class_whose_load_disappeared_within_a_bounded_time) {
  GovRig r;  // oubli linéaire en 600 ticks (60 s)
  Workload w;
  w.simulation = 3000;
  w.cognition_core = 600;
  w.essential = 500;  // 4100 mc : surcharge, la simulation spéculative est délestée
  run_reactive(r, w, 50);
  CHECK_EQ(r.gov.level(), 2);  // consolidation (étape 1, rien à rendre) puis simulation (étape 2)
  const std::uint64_t base = r.gov.level_changes();
  w.simulation = 0;  // la charge disparaît PENDANT le délestage : le gouverneur ne peut pas le voir
  int ticks = 0;
  for (; ticks < 2000 && r.gov.level_changes() == base; ++ticks) run_reactive(r, w, 1);
  // Charge visible : 1100 mc. L'âge de la demande mémorisée court depuis le DÉLESTAGE (tick 1 ou 2), pas depuis la fin de la charge : le retour de la
  // simulation (3000 mc oubliés linéairement) tient quand 1100 + 3000 * (1 - âge/600) < 2800 mc, soit un âge > 260 ticks ; puis 20 ticks de calme.
  const int release_tick = 50 + ticks;
  CHECK(release_tick >= 275 && release_tick <= 290);
  CHECK_EQ(r.gov.level(), 1);
  run_reactive(r, w, 400);
  CHECK_EQ(r.gov.level(), 0);  // la consolidation, qui ne demande rien, est rendue ensuite
}

ACAI_TEST(governor_retests_a_persistent_overload_at_most_once_per_forgetting_period_at_the_cost_of_one_tick) {
  GovRig r;
  Workload w;
  w.simulation = 3000;
  w.cognition_core = 600;
  w.essential = 500;
  int overloaded_ticks = 0;
  const int kTicks = 3000;  // 5 minutes
  for (int t = 0; t < kTicks; ++t) {
    run_reactive(r, w, 1);
    if (r.gov.load_permille() >= 900) ++overloaded_ticks;
  }
  // Chaque essai (relâchement, retour de 4100 mc, surcharge détectée, délestage) coûte UN tick de surcharge ; il y en a au plus un toutes les ~300 ticks.
  const int probes = kTicks / 270;
  CHECK(overloaded_ticks <= 3 + probes);  // 3 = la montée initiale (un cran par tick : consolidation, simulation... jusqu'à ce que ça tienne)
  CHECK(r.gov.level_changes() <= static_cast<std::uint64_t>(2 + 2 * probes));
  CHECK(r.gov.level() >= 1);  // et la surcharge persistante finit toujours délestée
  for (const auto& d : r.probe.all<idl::ShedDirective>(pt::kShedDirective)) CHECK_EQ(p3::allowed_of(d, idl::LoadClass::essential), 1000);
}

ACAI_TEST(governor_without_forgetting_keeps_the_original_behavior_and_stays_shed) {
  p3::LoadConfig cfg;
  cfg.demand_forget_ticks = 0;
  GovRig r(cfg);
  Workload w;
  w.simulation = 3000;
  w.cognition_core = 600;
  w.essential = 500;
  run_reactive(r, w, 50);
  CHECK_EQ(r.gov.level(), 2);
  w.simulation = 0;
  run_reactive(r, w, 3000);
  CHECK_EQ(r.gov.level(), 2);  // la dernière demande connue (3000 mc) ne tiendrait pas : relâchement refusé, indéfiniment (limite assumée du mode 0)
}

ACAI_TEST(governor_decision_is_invariant_under_scaling_of_loads_and_capacity) {
  const auto history = [](int scale) {
    p3::LoadConfig cfg;
    cfg.capacity_millicores = 4000 * scale;
    GovRig r(cfg);
    Workload w;
    w.consolidation = 900;
    w.simulation = 1400;
    w.deep_recall = 600;
    w.perception_extra = 900;
    w.cognition_core = 700;
    w.essential = 300;
    run_reactive(r, w, 120, scale);
    return r.gov.level_history();
  };
  const std::vector<int> h1 = history(1);
  CHECK(!h1.empty());
  CHECK(h1 == history(2));
  CHECK(h1 == history(5));
}

ACAI_TEST(governor_ignores_silent_modules_and_never_waits_for_them) {
  GovRig r;
  r.report("heavy", idl::LoadClass::simulation, 9000);
  r.step();
  CHECK(r.gov.level() >= 1);
  // Le module se tait : 1 s plus tard son rapport est périmé et ne pèse plus. Le gouverneur relâche après le calme.
  for (int i = 0; i < 12; ++i) r.step();
  CHECK_EQ(r.gov.load_permille(), 0);
  for (int i = 0; i < 400; ++i) r.step();
  CHECK_EQ(r.gov.level(), 0);
}

ACAI_TEST(governor_bounded_table_and_garbage_inputs) {
  p3::LoadConfig cfg;
  cfg.max_components = 4;
  GovRig r(cfg);
  for (int i = 0; i < 50; ++i) r.report("mod" + std::to_string(i), idl::LoadClass::cognition_core, 10);
  r.step();
  CHECK_EQ(r.gov.load_permille(), 4 * 10 * 1000 / 4000);  // seuls les 4 premiers sont pris en compte : la table ne grossit pas sans limite
  auto junk = std::make_shared<platform::Message>();
  junk->env.schema = idl::schema_id_of<idl::ResourceReport>();
  junk->env.source = "load/junk";
  junk->payload = {0x01, 0x02, 0x03};
  r.bus.publish(pt::kResourceReports, junk);
  r.bus.publish(pt::kResourceReports, std::make_shared<platform::Message>());
  CHECK_EQ(r.gov.decode_errors(), std::uint64_t{2});
  r.report("neg", idl::LoadClass::cognition_core, -5000);  // consommation négative : traitée comme nulle
  r.step();
  CHECK(r.gov.load_permille() >= 0);
}

ACAI_TEST(governor_republishes_its_directive_periodically_for_late_joiners) {
  GovRig r;
  for (int i = 0; i < 55; ++i) r.step();  // 5,5 s sans aucun changement
  const auto ds = r.probe.all<idl::ShedDirective>(pt::kShedDirective);
  CHECK(ds.size() >= 5);  // au moins une par seconde
  CHECK_EQ(ds.back().level, 0);
  CHECK_EQ(r.gov.level_changes(), std::uint64_t{0});
}

ACAI_TEST(p3_capabilities_follow_hearing_and_the_shed_level) {
  const auto caps = [](bool hear, bool sim_ok, int level) { return p3::p3_capabilities(hear, sim_ok, level); };
  const auto find = [](const std::vector<idl::Capability>& v, const std::string& name) {
    for (const auto& c : v) {
      if (c.name == name) return c;
    }
    return idl::Capability{};
  };
  CHECK(find(caps(true, true, 0), "hear").available);
  CHECK(!find(caps(false, true, 0), "hear").available);
  CHECK(find(caps(true, true, 1), "simulate").available);   // niveau 1 : seule la consolidation est délestée
  CHECK(!find(caps(true, true, 2), "simulate").available);  // niveau 2 : la simulation spéculative est délestée
  CHECK(!find(caps(true, false, 0), "simulate").available);
  const auto shed = find(caps(true, true, 3), "simulate");
  CHECK(shed.limits.find("délestée") != std::string::npos);  // le texte dit POURQUOI (surcharge), pas seulement « non »
  const auto mute = find(caps(true, false, 0), "simulate");
  CHECK(mute.limits.find("muet") != std::string::npos);
}
