// Intuition (SIM-06) : propose des HYPOTHÈSES avec confiance et des PROPOSITIONS de buts de classes 4 à 5 ; ne commande jamais.
//   - moteur : borne de Wilson, motifs, plafond de confiance, délai de repos, prédictions, bornes mémoire, déterminisme ;
//   - nœud de bus : seules sorties autorisées, provenance imaginée, filtrage des entrées imaginées, débit borné, suspension au délestage ;
//   - campagne aléatoire : invariants de sécurité sur TOUTES les sorties (jamais de commande, jamais de classe 1 à 3, utilité <= 800).
#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <vector>

#include "../testing.hpp"
#include "acai/platform/prng.hpp"
#include "acai/sim/exec_world.hpp"
#include "acai/simulation/intuition.hpp"

using namespace acai;
using namespace acai::simulation;
using acai::executive::Out;
namespace et = acai::executive::topics;
namespace pt = acai::p3::topics;

namespace {

constexpr platform::TimeNs kSec = 1'000'000'000;

// Une piste qui va et vient entre deux cellules : A -> B -> A -> B ... (n transitions).
void shuttle(IntuitionEngine& e, std::uint64_t track, const std::string& label, int transitions, double ax, double bx, platform::TimeNs t0, std::uint64_t msg0 = 1) {
  for (int i = 0; i <= transitions; ++i) e.observe(track, label, i % 2 == 0 ? ax : bx, 0.5, msg0 + static_cast<std::uint64_t>(i), t0 + i * 100'000'000);
}

idl::PredictionSet prediction(std::uint64_t track, double x, double y, double var, std::int32_t horizon = 3000) {
  idl::PredictionSet ps;
  ps.prediction_id = 1;
  ps.track_id = track;
  ps.model = "cv";
  idl::PredictionPoint p;
  p.horizon_ms = horizon;
  p.position_m = {x, y, 0.0};
  p.cov_xx = var;
  p.cov_yy = var;
  ps.points.push_back(p);
  return ps;
}

idl::Observation observation(std::uint64_t track, const char* label, double x, double y) {
  idl::Observation o;
  o.track_id = track;
  o.class_probs = {{label, 0.9F}};
  o.pose.position_m = {x, y, 0.0};
  o.pose.covariance_6x6[0] = 0.01;
  o.quality = 0.9F;
  return o;
}

}  // namespace

// ------------------------------------------------------------------------------------------------ borne de Wilson

ACAI_TEST(wilson_lower_bound_matches_hand_computed_references_and_is_monotone) {
  const auto near = [](std::int32_t got, std::int32_t want) { return std::abs(got - want) <= 2; };
  CHECK(near(wilson_lower_permille(6, 6), 689));    // 6 sur 6 : déjà plausible mais pas « sûr »
  CHECK(near(wilson_lower_permille(10, 10), 787));
  CHECK(near(wilson_lower_permille(50, 50), 948));
  CHECK(near(wilson_lower_permille(5, 10), 269));   // une pièce de monnaie ne fait pas une intuition
  CHECK_EQ(wilson_lower_permille(0, 0), 0);
  CHECK_EQ(wilson_lower_permille(7, 6), 0);         // k > n : incohérent, 0
  CHECK_EQ(wilson_lower_permille(0, 10), 0);
  for (std::uint32_t n = 1; n <= 60; ++n) {
    std::int32_t prev = -1;
    for (std::uint32_t k = 0; k <= n; ++k) {
      const std::int32_t w = wilson_lower_permille(k, n);
      CHECK(w >= 0 && w <= 1000);
      CHECK(w >= prev);                                         // croît avec les succès
      CHECK(w <= static_cast<std::int32_t>(k * 1000 / n) + 1);  // jamais au-dessus de la fréquence observée
      prev = w;
    }
    if (n > 1) CHECK(wilson_lower_permille(n, n) >= wilson_lower_permille(n - 1, n - 1));  // plus d'essais identiques : plus de confiance
  }
}

// ------------------------------------------------------------------------------------------------ configuration

ACAI_TEST(config_validation_rejects_every_unsafe_setting) {
  CHECK(validate(IntuitionConfig{}).empty());
  const auto bad = [](auto mutate) {
    IntuitionConfig c;
    mutate(c);
    const std::string why = validate(c);
    bool threw = false;
    try {
      IntuitionEngine e(c);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    return !why.empty() && threw;
  };
  CHECK(bad([](IntuitionConfig& c) { c.cell_m = 0.1; }));
  CHECK(bad([](IntuitionConfig& c) { c.cell_m = 50.0; }));
  CHECK(bad([](IntuitionConfig& c) { c.cell_m = std::nan(""); }));
  CHECK(bad([](IntuitionConfig& c) { c.min_support = 1; }));
  CHECK(bad([](IntuitionConfig& c) { c.min_confidence_permille = -1; }));
  CHECK(bad([](IntuitionConfig& c) { c.max_confidence_permille = 1001; }));
  CHECK(bad([](IntuitionConfig& c) { c.min_confidence_permille = 950; }));        // seuil au-dessus du plafond
  CHECK(bad([](IntuitionConfig& c) { c.goal_min_confidence_permille = 100; }));   // but proposé sur une hypothèse qu'on n'aurait pas publiée
  CHECK(bad([](IntuitionConfig& c) { c.goal_utility_cap = 801; }));               // une intuition ne prime jamais : plafond dur à 800
  CHECK(bad([](IntuitionConfig& c) { c.goal_utility_cap = -1; }));
  CHECK(bad([](IntuitionConfig& c) { c.cooldown_ms = -1; }));
  CHECK(bad([](IntuitionConfig& c) { c.horizon_ms = 0; }));
  CHECK(bad([](IntuitionConfig& c) { c.max_patterns = 0; }));
  CHECK(bad([](IntuitionConfig& c) { c.max_tracks = 0; }));
  CHECK(bad([](IntuitionConfig& c) { c.max_hyps_per_tick = 0; }));
}

// ------------------------------------------------------------------------------------------------ motifs

ACAI_TEST(a_pattern_needs_support_and_is_only_proposed_when_consistent_enough) {
  IntuitionEngine e;
  e.observe(1, "person", 0.5, 0.5, 1, 0);
  CHECK(!e.motif(1, 10 * kSec, 1).has_value());  // une seule observation : aucun motif
  shuttle(e, 1, "person", 5, 0.5, 2.5, 0);       // 5 transitions A->B / B->A (2 motifs distincts, chacun à 2-3 occurrences)
  CHECK(!e.motif(1, 10 * kSec, 1).has_value());
  IntuitionEngine f;
  // 6 transitions identiques de la même cellule vers la même cellule : A -> B répété (retours par C pour revenir en A).
  for (int i = 0; i < 7; ++i) {
    f.observe(1, "person", 0.5, 0.5, 10 + static_cast<std::uint64_t>(i) * 3, i * 1000);      // A
    f.observe(1, "person", 2.5, 0.5, 11 + static_cast<std::uint64_t>(i) * 3, i * 1000 + 100);  // B
    f.observe(1, "person", 40.5, 40.5, 12 + static_cast<std::uint64_t>(i) * 3, i * 1000 + 200);  // loin : retour par un point éloigné
  }
  f.observe(1, "person", 0.5, 0.5, 99, 20'000);  // la piste est de nouveau en A
  const auto h = f.motif(1, 30 * kSec, 77);
  CHECK(h.has_value());
  if (h) {
    CHECK_EQ(h->hypothesis_id, std::uint64_t{77});
    CHECK(h->predicted == "person@(1,0)");  // la cellule B, de 2 m
    CHECK(h->pattern.find("7/7") != std::string::npos);
    CHECK_EQ(h->support, 7U);
    CHECK_EQ(h->track_id, std::uint64_t{1});
    CHECK_EQ(h->horizon_ms, f.config().horizon_ms);
    CHECK(h->confidence_permille >= 600 && h->confidence_permille <= 900);
    CHECK(!h->evidence_ids.empty() && h->evidence_ids.size() <= 4);  // preuves bornées : les 4 dernières observations
    CHECK(f.last_target()[0] == 3.0 && f.last_target()[1] == 1.0);   // centre de la cellule (1,0) de 2 m
  }
}

ACAI_TEST(confidence_is_capped_below_certainty_however_much_evidence_accumulates) {
  IntuitionEngine e;
  for (int i = 0; i < 400; ++i) {
    e.observe(1, "person", 0.5, 0.5, 1, i * 10);
    e.observe(1, "person", 2.5, 0.5, 2, i * 10 + 1);
    e.observe(1, "person", 60.5, 0.5, 3, i * 10 + 2);
  }
  e.observe(1, "person", 0.5, 0.5, 4, 5000);
  const auto h = e.motif(1, 100 * kSec, 1);
  CHECK(h.has_value());
  if (h) CHECK_EQ(h->confidence_permille, 900);  // Wilson(400/400) ~ 993 : plafonné à 900, une intuition n'est jamais « certaine »
  IntuitionConfig cfg;
  cfg.max_confidence_permille = 750;
  IntuitionEngine g(cfg);
  for (int i = 0; i < 100; ++i) {
    g.observe(1, "person", 0.5, 0.5, 1, i * 10);
    g.observe(1, "person", 2.5, 0.5, 2, i * 10 + 1);
    g.observe(1, "person", 60.5, 0.5, 3, i * 10 + 2);
  }
  g.observe(1, "person", 0.5, 0.5, 4, 5000);
  const auto h2 = g.motif(1, 100 * kSec, 1);
  CHECK(h2.has_value() && h2->confidence_permille == 750);
}

ACAI_TEST(a_coin_flip_is_not_an_intuition) {
  IntuitionEngine e;
  platform::SplitMix64 rng(5);
  for (int i = 0; i < 300; ++i) {
    e.observe(1, "person", 0.5, 0.5, 1, i * 10);  // toujours en A…
    e.observe(1, "person", rng.next_u64() % 2 == 0 ? 2.5 : 0.5 + 2.0 * 7.0, 0.5, 2, i * 10 + 1);  // …puis B ou une cellule lointaine, 50/50
  }
  e.observe(1, "person", 0.5, 0.5, 3, 5000);
  CHECK(!e.motif(1, 100 * kSec, 1).has_value());  // support largement suffisant, mais Wilson(~150/300) ~ 450 < 600
}

ACAI_TEST(patterns_are_per_label_and_the_cooldown_spaces_hypotheses_per_track) {
  const auto learn = [](IntuitionEngine& e, const char* label, std::uint64_t track) {
    for (int i = 0; i < 8; ++i) {
      e.observe(track, label, 0.5, 0.5, 1, i * 10);
      e.observe(track, label, 2.5, 0.5, 2, i * 10 + 1);
      e.observe(track, label, 60.5, 0.5, 3, i * 10 + 2);
    }
    e.observe(track, label, 0.5, 0.5, 4, 5000);
  };
  IntuitionEngine e;
  learn(e, "person", 1);
  e.observe(2, "chair", 0.5, 0.5, 9, 0);  // un autre type d'objet, dans la même cellule : aucun motif appris pour lui
  CHECK(!e.motif(2, 100 * kSec, 1).has_value());
  const auto first = e.motif(1, 100 * kSec, 1);
  CHECK(first.has_value());
  CHECK(!e.motif(1, 100 * kSec + 4'900 * 1'000'000LL / 1000, 2).has_value());   // délai de repos de 5 s par piste
  CHECK(!e.motif(1, 100 * kSec + 4 * kSec + 999'000'000, 2).has_value());
  CHECK(e.motif(1, 100 * kSec + 5 * kSec, 2).has_value());                       // une fois le délai passé : de nouveau
}

ACAI_TEST(non_finite_coordinates_are_ignored_and_memory_stays_bounded) {
  IntuitionConfig cfg;
  cfg.max_tracks = 50;
  cfg.max_patterns = 200;
  IntuitionEngine e(cfg);
  const double inf = std::numeric_limits<double>::infinity(), nan = std::nan("");
  e.observe(1, "person", nan, 0.0, 1, 0);
  e.observe(1, "person", 0.0, inf, 1, 0);
  e.observe(1, "person", -inf, 0.0, 1, 0);
  CHECK_EQ(e.tracks(), std::size_t{0});  // rien n'a été retenu
  platform::SplitMix64 rng(8);
  for (int i = 0; i < 20'000; ++i) {
    const std::uint64_t track = 1 + rng.next_u64() % 5000;
    const double x = static_cast<double>(rng.next_u64() % 4000) - 2000.0, y = static_cast<double>(rng.next_u64() % 4000) - 2000.0;
    e.observe(track, i % 2 == 0 ? "person" : "chair", x, y, static_cast<std::uint64_t>(i), static_cast<platform::TimeNs>(i) * 1'000'000);
    CHECK(e.tracks() <= cfg.max_tracks);
    CHECK(e.patterns() <= cfg.max_patterns);
  }
  CHECK(e.tracks() == cfg.max_tracks);  // la mémoire est pleine, bornée, et ça continue de fonctionner
  CHECK(e.patterns() <= cfg.max_patterns);
}

ACAI_TEST(the_engine_is_deterministic) {
  const auto run = [] {
    IntuitionEngine e;
    platform::SplitMix64 rng(99);
    std::vector<std::string> out;
    for (int i = 0; i < 5000; ++i) {
      const std::uint64_t track = 1 + rng.next_u64() % 6;
      const double x = static_cast<double>(rng.next_u64() % 6) * 2.0 + 0.5;
      e.observe(track, track % 2 == 0 ? "person" : "dog", x, 0.5, static_cast<std::uint64_t>(i), static_cast<platform::TimeNs>(i) * 100'000'000);
      if (i % 50 == 0) {
        if (const auto h = e.motif(track, static_cast<platform::TimeNs>(i) * 100'000'000, static_cast<std::uint64_t>(i))) out.push_back(h->pattern + "|" + h->predicted + "|" + std::to_string(h->confidence_permille));
      }
    }
    return out;
  };
  const auto a = run(), b = run();
  CHECK(a == b);
}

// ------------------------------------------------------------------------------------------------ prédictions

ACAI_TEST(prediction_confidence_falls_with_position_variance_and_weak_ones_are_silent) {
  const auto conf = [](double var) -> std::int32_t {
    IntuitionEngine e;
    e.observe(1, "person", 0.5, 0.5, 1, 0);
    const auto h = e.from_prediction(prediction(1, 10.5, 0.5, var), 100 * kSec, 1, 7);
    return h ? h->confidence_permille : -1;
  };
  CHECK_EQ(conf(0.0), 900);   // plafonné : 1000 -> 900
  CHECK_EQ(conf(0.1), 900);   // 909 -> 900
  CHECK_EQ(conf(0.25), 800);  // 1000 / 1,25
  CHECK_EQ(conf(0.5), 666);
  CHECK_EQ(conf(0.6), 625);
  CHECK_EQ(conf(0.7), -1);    // 588 < 600 : rien n'est publié
  CHECK_EQ(conf(1.0), -1);
  CHECK_EQ(conf(25.0), -1);
  CHECK_EQ(conf(-1.0), -1);   // covariance négative : donnée absurde, ignorée
  CHECK_EQ(conf(std::nan("")), -1);
  CHECK_EQ(conf(std::numeric_limits<double>::infinity()), -1);
  std::int32_t prev = 2000;
  for (double var = 0.0; var <= 0.6; var += 0.02) {  // monotone décroissante
    const std::int32_t c = conf(var);
    CHECK(c <= prev);
    prev = c;
  }
}

ACAI_TEST(prediction_uses_the_point_closest_to_the_intuition_horizon_and_skips_non_events) {
  IntuitionEngine e;
  e.observe(1, "person", 0.5, 0.5, 1, 0);
  idl::PredictionSet ps = prediction(1, 4.5, 0.5, 0.1, 1000);
  idl::PredictionPoint far = ps.points[0];
  far.horizon_ms = 3000;
  far.position_m = {8.5, 0.5, 0.0};
  ps.points.push_back(far);
  idl::PredictionPoint farther = far;
  farther.horizon_ms = 9000;
  farther.position_m = {20.5, 0.5, 0.0};
  ps.points.push_back(farther);
  const auto h = e.from_prediction(ps, 100 * kSec, 5, 33);
  CHECK(h.has_value());
  if (h) {
    CHECK_EQ(h->horizon_ms, 3000);                   // le point de 3 s, celui de l'horizon de l'intuition
    CHECK(h->predicted == "person@(4,0)");           // 8,5 m / 2 m
    CHECK(h->evidence_ids == std::vector<std::uint64_t>{33});
    CHECK_EQ(h->support, 0U);                        // pas de motif appris : une prédiction, pas une habitude
  }
  IntuitionEngine same;  // l'entité reste dans sa cellule : rien d'informatif à annoncer
  same.observe(1, "person", 0.5, 0.5, 1, 0);
  CHECK(!same.from_prediction(prediction(1, 1.0, 1.0, 0.0), 100 * kSec, 1, 1).has_value());
  CHECK(!same.from_prediction(idl::PredictionSet{}, 100 * kSec, 1, 1).has_value());  // aucun point
}

// ------------------------------------------------------------------------------------------------ nœud de bus

namespace {

struct IntuitionRig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  sim::Probe probe{bus};
  IntuitionNode node;
  Out<idl::Tick> tick{bus, clock, "sched/tick", et::kTick};
  Out<idl::Observation> cam{bus, clock, "perception/camera", et::kObservations};
  Out<idl::PredictionSet> temporal{bus, clock, "world/temporal", pt::kPredictions};
  Out<idl::ShedDirective> shed{bus, clock, "sched/shed", pt::kShedDirective};
  std::uint64_t seq = 0, shed_version = 0;

  explicit IntuitionRig(IntuitionConfig cfg = IntuitionConfig{}) : node(bus, clock, std::move(cfg)) {}

  void step(std::int64_t ms = 100) {
    clock.advance_ns(ms * 1'000'000);
    idl::Tick t;
    t.sequence = ++seq;
    t.period_ns = 100'000'000;
    tick.send(t, clock.now_ns());
  }
  void see(std::uint64_t track, const char* label, double x, double y) {
    cam.send(observation(track, label, x, y), clock.now_ns(), {}, 0, idl::Provenance::observed);
  }
  // Une piste qui fait A -> B -> loin, n fois, puis revient en A.
  void teach(std::uint64_t track, const char* label, int n) {
    for (int i = 0; i < n; ++i) {
      see(track, label, 0.5, 0.5);
      see(track, label, 2.5, 0.5);
      see(track, label, 60.5, 0.5);
    }
    see(track, label, 0.5, 0.5);
  }
  void shed_level(int level) {
    idl::ShedDirective d;
    d.version = ++shed_version;
    d.level = static_cast<std::uint8_t>(level);
    for (const idl::LoadClass c : p3::kAllLoadClasses) d.actions.push_back({c, p3::allowed_permille(level, c)});
    d.reason = "test";
    shed.send(d, clock.now_ns());
  }
  std::vector<idl::IntuitionHypothesis> hyps() const { return probe.all<idl::IntuitionHypothesis>(pt::kIntuition); }
  std::vector<idl::GoalProposal> goals() const { return probe.all<idl::GoalProposal>(et::kGoalProposals); }
};

}  // namespace

ACAI_TEST(node_publishes_an_imagined_hypothesis_and_a_bounded_goal_proposal) {
  IntuitionRig r;
  r.clock.advance_ns(100 * kSec);
  r.teach(1, "person", 8);
  r.step();
  const auto hs = r.hyps();
  const auto gs = r.goals();
  CHECK_EQ(hs.size(), std::size_t{1});
  CHECK_EQ(gs.size(), std::size_t{1});
  for (const auto& it : r.probe.items()) {
    if (it.topic == pt::kIntuition) {
      CHECK(it.msg->env.provenance == idl::Provenance::imagined);  // une hypothèse n'est pas une observation
      CHECK(it.msg->env.source == pt::kSrcIntuition);
      CHECK(!it.msg->env.cause_ids.empty());
    }
    if (it.topic == et::kGoalProposals) CHECK(it.msg->env.source == pt::kSrcIntuitionGoals);
  }
  if (!gs.empty()) {
    const idl::GoalProposal& g = gs[0];
    CHECK(g.goal_class == idl::GoalClass::social);  // une personne : classe 4
    CHECK(g.origin == idl::GoalOrigin::internal);
    CHECK(g.utility_permille > 0 && g.utility_permille <= 800);
    CHECK(g.kind == "explore");
    CHECK(g.proposer == pt::kSrcIntuitionGoals);
    CHECK(g.target.has_value());
    CHECK(g.deadline_ns.has_value() && *g.deadline_ns == r.clock.now_ns() + 5 * kSec);
    CHECK(g.goal_id != 0);
    CHECK(g.reason.find("intuition:") == 0);
  }
  CHECK_EQ(r.node.hypotheses(), std::uint64_t{1});
  CHECK_EQ(r.node.proposals(), std::uint64_t{1});
  // Pour un objet qui n'est pas une personne : exploration (classe 5).
  IntuitionRig q;
  q.clock.advance_ns(100 * kSec);
  q.teach(2, "dog", 8);
  q.step();
  CHECK_EQ(q.goals().size(), std::size_t{1});
  if (!q.goals().empty()) CHECK(q.goals()[0].goal_class == idl::GoalClass::exploration);
}

ACAI_TEST(node_outputs_are_only_hypotheses_goal_proposals_and_resource_reports) {
  IntuitionRig r;
  r.clock.advance_ns(100 * kSec);
  r.teach(1, "person", 8);
  r.teach(2, "dog", 8);
  r.temporal.send(prediction(3, 15.5, 0.5, 0.1), r.clock.now_ns(), {}, 0, idl::Provenance::inferred);
  for (int i = 0; i < 20; ++i) r.step();
  std::set<std::string> topics;
  for (const auto& it : r.probe.items()) {
    if (it.msg->env.source.rfind("intuition/", 0) == 0) topics.insert(it.topic);
  }
  const std::set<std::string> allowed = {pt::kIntuition, et::kGoalProposals, pt::kResourceReports};
  CHECK(topics == allowed);  // aucune commande, aucune demande à la sécurité, aucune requête de simulation, aucune observation
  CHECK(r.node.hypotheses() >= 2);
}

ACAI_TEST(node_ignores_imagined_and_forged_inputs) {
  IntuitionRig r;
  r.clock.advance_ns(100 * kSec);
  // Des « observations » qui viennent de l'imagination, étiquette falsifiée ou non : elles ne nourrissent aucun motif.
  Out<idl::Observation> fake_src{r.bus, r.clock, "imagination/scenarios", et::kObservations};
  Out<idl::Observation> fake_src2{r.bus, r.clock, "intuition/hypotheses", et::kObservations};
  for (int i = 0; i < 30; ++i) {
    fake_src.send(observation(7, "person", i % 2 == 0 ? 0.5 : 2.5, 0.5), r.clock.now_ns(), {}, 0, idl::Provenance::observed);
    fake_src2.send(observation(8, "person", i % 2 == 0 ? 0.5 : 2.5, 0.5), r.clock.now_ns(), {}, 0, idl::Provenance::inferred);
    r.cam.send(observation(9, "person", i % 2 == 0 ? 0.5 : 2.5, 0.5), r.clock.now_ns(), {}, 0, idl::Provenance::imagined);
  }
  r.step();
  CHECK_EQ(r.node.engine().tracks(), std::size_t{0});
  CHECK_EQ(r.node.rejected_inputs(), std::uint64_t{90});
  CHECK_EQ(r.node.hypotheses(), std::uint64_t{0});
  CHECK(r.hyps().empty() && r.goals().empty());
  // Une prédiction « imaginée » (issue d'une simulation) n'est pas une prédiction du modèle temporel.
  Out<idl::PredictionSet> imagined{r.bus, r.clock, "imagination/scenarios", pt::kPredictions};
  imagined.send(prediction(5, 15.5, 0.5, 0.0), r.clock.now_ns(), {}, 0, idl::Provenance::imagined);
  r.step();
  CHECK(r.hyps().empty());
  CHECK_EQ(r.node.rejected_inputs(), std::uint64_t{91});
  // Une prédiction réelle sur une piste que l'intuition n'a jamais observée : elle ignore d'où elle part, elle se tait.
  r.temporal.send(prediction(5, 15.5, 0.5, 0.0), r.clock.now_ns(), {}, 0, idl::Provenance::inferred);
  r.step();
  CHECK(r.hyps().empty());
  // Les entrées réelles, elles, passent : la piste est observée, puis sa prédiction est annoncée.
  r.see(5, "person", 0.5, 0.5);
  r.temporal.send(prediction(5, 15.5, 0.5, 0.0), r.clock.now_ns(), {}, 0, idl::Provenance::inferred);
  r.step();
  CHECK_EQ(r.hyps().size(), std::size_t{1});
}

ACAI_TEST(node_rate_is_bounded_per_tick_and_per_track) {
  IntuitionConfig cfg;
  cfg.max_hyps_per_tick = 2;
  IntuitionRig r(cfg);
  r.clock.advance_ns(100 * kSec);
  for (std::uint64_t track = 1; track <= 6; ++track) r.teach(track, "person", 8);  // 6 pistes prêtes en même temps
  r.step();
  CHECK_EQ(r.hyps().size(), std::size_t{2});    // au plus 2 hypothèses par tick
  CHECK_EQ(r.goals().size(), std::size_t{1});   // et au plus UNE proposition de but par tick
  for (int i = 0; i < 40; ++i) {                // les pistes ré-observées sont de nouveau candidates ; chacune reste soumise à son délai de repos
    for (std::uint64_t track = 1; track <= 6; ++track) r.see(track, "person", 0.5, 0.5);
    r.step();
  }
  std::map<std::uint64_t, std::vector<platform::TimeNs>> by_track;
  std::map<platform::TimeNs, int> per_tick;
  for (const auto& it : r.probe.items()) {
    if (it.topic != pt::kIntuition) continue;
    const auto h = executive::decode<idl::IntuitionHypothesis>(*it.msg);
    if (h) by_track[h->track_id].push_back(it.msg->env.publish_time_ns);
    ++per_tick[it.msg->env.publish_time_ns];
  }
  for (const auto& [t, n] : per_tick) CHECK(n <= 2);
  for (const auto& [track, times] : by_track) {
    for (std::size_t i = 1; i < times.size(); ++i) CHECK(times[i] - times[i - 1] >= 5 * kSec);  // délai de repos de 5 s par piste
  }
  CHECK(r.node.hypotheses() >= 6);  // et toutes les pistes ont fini par être servies
}

ACAI_TEST(node_is_suspended_while_cognition_is_slowed_down_and_resumes_afterwards) {
  IntuitionRig r;
  r.clock.advance_ns(100 * kSec);
  r.shed_level(5);  // la fréquence de la cognition est divisée par 2 : l'intuition (confort) se tait
  CHECK(r.node.suspended());
  r.teach(1, "person", 8);
  r.step();
  CHECK_EQ(r.hyps().size(), std::size_t{0});
  CHECK(r.goals().empty());
  r.shed_level(2);  // niveau 2 : la cognition tourne à pleine fréquence, seule la simulation est délestée
  CHECK(!r.node.suspended());
  r.teach(1, "person", 1);
  r.step();
  CHECK_EQ(r.hyps().size(), std::size_t{1});
  r.shed_level(0);
  CHECK(!r.node.suspended());
}

ACAI_TEST(node_survives_garbage_payloads_and_reports_a_resource_cost) {
  IntuitionRig r;
  for (const char* topic : {et::kObservations, pt::kPredictions, pt::kShedDirective}) {
    for (int i = 0; i < 20; ++i) {
      auto junk = std::make_shared<platform::Message>();
      junk->env.source = "perception/camera";
      junk->env.provenance = idl::Provenance::observed;
      junk->env.schema = std::string(topic) == et::kObservations ? idl::schema_id_of<idl::Observation>()
                         : std::string(topic) == pt::kPredictions ? idl::schema_id_of<idl::PredictionSet>()
                                                                  : idl::schema_id_of<idl::ShedDirective>();
      junk->payload = {static_cast<std::uint8_t>(i), 0xFF, 0x00, 0x7F};
      r.bus.publish(topic, junk);
    }
  }
  r.step();
  CHECK(r.node.decode_errors() >= 40);
  const auto reports = r.probe.all<idl::ResourceReport>(pt::kResourceReports);
  CHECK(!reports.empty());
  for (const auto& rep : reports) {
    CHECK(rep.component == "intuition" && rep.cls == idl::LoadClass::cognition_core);
    CHECK(rep.used_millicores >= 0 && rep.used_millicores <= rep.budget_millicores);
  }
}

// ------------------------------------------------------------------------------------------------ campagne aléatoire

ACAI_TEST(random_campaign_never_produces_a_command_a_high_class_goal_or_an_over_confident_output) {
  for (const std::uint64_t seed : {1ULL, 2ULL, 3ULL}) {
    IntuitionRig r;
    platform::SplitMix64 rng(seed);
    r.clock.advance_ns(100 * kSec);
    static const char* const kLabels[] = {"person", "dog", "chair", "ball", "unknown", "person_child"};
    for (int step = 0; step < 600; ++step) {
      const std::size_t n = rng.next_u64() % 6;
      for (std::size_t k = 0; k < n; ++k) {
        const std::uint64_t track = 1 + rng.next_u64() % 12;
        // trajectoires régulières (A -> B -> loin) pour que des motifs apparaissent, avec un peu de désordre
        const std::uint64_t phase = (static_cast<std::uint64_t>(step) + track) % 3;
        const double x = rng.next_u64() % 10 == 0 ? static_cast<double>(rng.next_u64() % 40) : (phase == 0 ? 0.5 : phase == 1 ? 2.5 : 60.5);
        r.see(track, kLabels[track % 6], x, 0.5);
      }
      if (rng.next_u64() % 15 == 0) r.temporal.send(prediction(1 + rng.next_u64() % 12, static_cast<double>(rng.next_u64() % 60), 0.5, static_cast<double>(rng.next_u64() % 100) / 100.0), r.clock.now_ns(), {}, 0, idl::Provenance::inferred);
      if (rng.next_u64() % 97 == 0) r.shed_level(static_cast<int>(rng.next_u64() % 6));
      r.step();
    }
    const auto hs = r.hyps();
    const auto gs = r.goals();
    CHECK(hs.size() > 5 && gs.size() > 2);  // la campagne produit bien des sorties à vérifier
    for (const auto& h : hs) {
      CHECK(h.confidence_permille >= 600 && h.confidence_permille <= 900);
      CHECK(!h.predicted.empty() && !h.pattern.empty());
      CHECK(h.horizon_ms > 0);
    }
    std::set<std::uint64_t> goal_ids;
    for (const auto& g : gs) {
      CHECK(g.goal_class == idl::GoalClass::social || g.goal_class == idl::GoalClass::exploration);  // jamais 1, 2, 3
      CHECK(g.utility_permille >= 0 && g.utility_permille <= 800);
      CHECK(g.origin == idl::GoalOrigin::internal);
      CHECK(g.proposer == "intuition/proposals" && g.kind == "explore");
      CHECK(g.deadline_ns.has_value());
      CHECK(goal_ids.insert(g.goal_id).second);  // identifiants uniques
    }
    for (const auto& it : r.probe.items()) {
      if (it.msg->env.source.rfind("intuition/", 0) != 0) continue;
      CHECK(it.topic == pt::kIntuition || it.topic == et::kGoalProposals || it.topic == pt::kResourceReports);
      if (it.topic == pt::kIntuition) CHECK(it.msg->env.provenance == idl::Provenance::imagined);
    }
  }
}
