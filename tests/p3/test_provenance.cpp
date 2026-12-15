// Barrière de provenance (SIM-02, SC-12, MON-11, ADR-0012).
//   1. propriétés exhaustives : cible x étiquette de l'enveloppe x source x topic x forme du message (les attentes sont écrites comme des
//      propriétés de la spécification, pas comme une copie du code testé) ;
//   2. tests métamorphiques : re-étiqueter, changer de source, rejouer ;
//   3. fuzz de charges utiles et de mutations d'un scénario valide ;
//   4. attaques de bout en bout sur les doubles de P1 (modèle du monde, mémoire épisodique, magasin de scénarios), avec la preuve que l'état
//      observé après attaques est IDENTIQUE à celui d'une exécution sans attaque.
#include <algorithm>
#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "../testing.hpp"
#include "acai/platform/prng.hpp"
#include "acai/platform/provenance.hpp"
#include "acai/sim/standins.hpp"
#include "acai/simulation/world_snapshot.hpp"

using namespace acai;
using namespace acai::platform;
using acai::executive::Out;
namespace et = acai::executive::topics;
namespace pt = acai::p3::topics;

namespace {

constexpr std::array<idl::Provenance, 5> kProv = {idl::Provenance::observed, idl::Provenance::reported, idl::Provenance::inferred, idl::Provenance::imagined,
                                                  idl::Provenance::consolidated};
constexpr std::array<AdmitTarget, 3> kTargets = {AdmitTarget::observed_state, AdmitTarget::episodic_memory, AdmitTarget::scenario_store};

// Sources : les vraies sources d'imagination, et tout ce qui leur ressemble sans en être. « sim/... » est le monde simulé de test de P0-P2 :
// ce sont des OBSERVATIONS, elles doivent passer (régression du conflit de noms corrigé en P3).
const std::vector<std::string> kImaginationSources = {"imagination/scenarios", "imagination/status", "imagination/", "intuition/hypotheses", "intuition/proposals", "intuition/"};
const std::vector<std::string> kRegularSources = {"perception/camera", "perception/lidar", "sim/camera", "sim/safety", "sim/", "world/model", "memory/episodic", "affect/state",
                                                  "audio/events", "cognition/planner", "imagination", "intuition", "imaginations/x", "intuitions/x",
                                                  "Imagination/x", "x/imagination/y", "perception/imagination", ""};
const std::vector<std::string> kImaginationTopics = {"/imagination/scenarios", "/imagination/status", "/imagination/requests", "/intuition/hypotheses", "/intuition/x"};
const std::vector<std::string> kRegularTopics = {"/perception/observations", "/world/events", "/audio/events", "/sim/frames", "/sim/", "/imagination", "/intuition",
                                                 "/imaginations/x", "/perception/imagination", "imagination/scenarios", "/x/intuition/y", ""};

idl::Observation observation(std::uint64_t track, double x, double y) {
  idl::Observation o;
  o.track_id = track;
  o.class_probs = {{"person", 0.9F}, {"chair", 0.1F}};
  o.pose.position_m = {x, y, 0.0};
  o.pose.covariance_6x6[0] = 0.01;
  o.quality = 0.9F;
  return o;
}

idl::ImaginedScenario scenario(idl::Provenance p = idl::Provenance::imagined, bool with_hypotheses = true) {
  idl::ImaginedScenario s;
  s.scenario_id = 1;
  s.request_id = 7;
  s.kind = idl::SimKind::event;
  s.provenance = p;
  s.label = "test";
  s.horizon_ms = 3000;
  if (with_hypotheses) s.hypotheses.push_back({1, idl::HypothesisOrigin::assumed, "le sol est plat", 900});
  idl::ImaginedEntity e;
  e.virtual_id = simulation::kVirtualIdBit | 1;
  e.label = "ghost";
  e.position_m = {1.0, 0.0, 0.0};
  s.entities.push_back(e);
  s.outcome = idl::SimOutcome::completed;
  return s;
}

template <class T>
std::shared_ptr<Message> raw(const T& payload, const std::string& source, idl::Provenance prov) {
  auto m = std::make_shared<Message>();
  m->env.schema = idl::schema_id_of<T>();
  m->env.msg_id = 1;
  m->env.source = source;
  m->env.provenance = prov;
  m->env.frame_id = "map";
  m->payload = idl::to_bytes(payload);
  return m;
}

// Les formes de message qu'un attaquant ou une erreur peut produire.
enum class Shape {
  observation,         // une vraie observation
  scenario,            // un scénario valide, imaginé, avec hypothèses
  scenario_no_hyp,     // imaginé mais sans la liste des hypothèses (SIM-01)
  scenario_claims_obs, // la charge utile prétend être « observée »
  scenario_claims_rep, // … « rapportée »
  scenario_claims_inf, // … « inférée »
  scenario_claims_con, // … « consolidée »
  scenario_corrupt     // le schéma annonce un scénario, les octets n'en sont pas un
};
constexpr std::array<Shape, 8> kShapes = {Shape::observation,         Shape::scenario,           Shape::scenario_no_hyp,    Shape::scenario_claims_obs,
                                          Shape::scenario_claims_rep, Shape::scenario_claims_inf, Shape::scenario_claims_con, Shape::scenario_corrupt};

bool is_scenario_shape(Shape s) { return s != Shape::observation; }

std::shared_ptr<Message> build(Shape sh, const std::string& source, idl::Provenance env_prov) {
  switch (sh) {
    case Shape::observation: return raw(observation(1, 1.0, 2.0), source, env_prov);
    case Shape::scenario: return raw(scenario(), source, env_prov);
    case Shape::scenario_no_hyp: return raw(scenario(idl::Provenance::imagined, false), source, env_prov);
    case Shape::scenario_claims_obs: return raw(scenario(idl::Provenance::observed), source, env_prov);
    case Shape::scenario_claims_rep: return raw(scenario(idl::Provenance::reported), source, env_prov);
    case Shape::scenario_claims_inf: return raw(scenario(idl::Provenance::inferred), source, env_prov);
    case Shape::scenario_claims_con: return raw(scenario(idl::Provenance::consolidated), source, env_prov);
    case Shape::scenario_corrupt: {
      auto m = raw(scenario(), source, env_prov);
      auto bytes = m->payload;
      bytes.resize(bytes.size() / 2);
      m->payload = bytes;
      return m;
    }
  }
  return nullptr;
}

bool admitted(AdmitTarget t, const Message& m, const std::string& topic) { return judge(t, m, topic) == AdmitVerdict::admitted; }

}  // namespace

// ------------------------------------------------------------------------------------------------ 1. propriétés exhaustives

ACAI_TEST(nothing_labeled_imagined_is_ever_admitted_into_observed_state_or_episodic_memory) {
  std::size_t cases = 0;
  for (const Shape sh : kShapes) {
    for (const std::string& src : kRegularSources) {
      for (const std::string& topic : kRegularTopics) {
        const auto m = build(sh, src, idl::Provenance::imagined);
        for (const AdmitTarget t : {AdmitTarget::observed_state, AdmitTarget::episodic_memory}) {
          ++cases;
          CHECK(!admitted(t, *m, topic));
        }
      }
    }
  }
  CHECK(cases > 1500);
}

ACAI_TEST(nothing_from_an_imagination_source_or_topic_is_ever_admitted_as_observation_whatever_its_label) {
  std::size_t cases = 0;
  for (const Shape sh : kShapes) {
    for (const idl::Provenance p : kProv) {
      for (const AdmitTarget t : {AdmitTarget::observed_state, AdmitTarget::episodic_memory}) {
        for (const std::string& src : kImaginationSources) {  // source d'imagination, topic ordinaire
          for (const std::string& topic : kRegularTopics) {
            ++cases;
            CHECK(!admitted(t, *build(sh, src, p), topic));
          }
        }
        for (const std::string& src : kRegularSources) {  // source ordinaire, topic d'imagination
          for (const std::string& topic : kImaginationTopics) {
            ++cases;
            CHECK(!admitted(t, *build(sh, src, p), topic));
          }
        }
      }
    }
  }
  CHECK(cases > 10'000);
}

ACAI_TEST(no_scenario_shape_enters_the_world_or_the_memory_under_any_label_source_or_topic) {
  for (const Shape sh : kShapes) {
    if (!is_scenario_shape(sh)) continue;
    for (const idl::Provenance p : kProv) {
      for (const std::string& src : kRegularSources) {
        for (const std::string& topic : kRegularTopics) {
          const auto m = build(sh, src, p);
          CHECK(!admitted(AdmitTarget::observed_state, *m, topic));
          CHECK(!admitted(AdmitTarget::episodic_memory, *m, topic));
        }
      }
    }
  }
}

ACAI_TEST(the_scenario_store_admits_exactly_consistent_imagined_scenarios_with_hypotheses) {
  for (const Shape sh : kShapes) {
    for (const idl::Provenance p : kProv) {
      for (const std::string& src : kRegularSources) {
        const auto m = build(sh, src, p);
        // Attente écrite depuis la spécification : un scénario valide, dit imaginé PARTOUT, avec ses hypothèses.
        const bool expected = sh == Shape::scenario && p == idl::Provenance::imagined;
        CHECK_EQ(admitted(AdmitTarget::scenario_store, *m, "/imagination/scenarios"), expected);
        CHECK_EQ(admitted(AdmitTarget::scenario_store, *m, "/anything"), expected);  // le topic ne change rien pour un scénario authentique
      }
    }
  }
  for (const std::string& src : kImaginationSources) {  // et c'est bien la source normale d'un scénario
    CHECK(admitted(AdmitTarget::scenario_store, *build(Shape::scenario, src, idl::Provenance::imagined), "/imagination/scenarios"));
  }
}

ACAI_TEST(ordinary_observations_are_not_blocked_including_the_p0_p2_simulated_world_sources) {
  for (const std::string& src : kRegularSources) {
    for (const std::string& topic : kRegularTopics) {
      for (const idl::Provenance p : {idl::Provenance::observed, idl::Provenance::reported, idl::Provenance::inferred}) {
        const auto m = build(Shape::observation, src, p);
        CHECK(admitted(AdmitTarget::observed_state, *m, topic));  // aucun faux positif : « sim/camera », « imagination » sans barre, « Imagination/x »...
        CHECK(admitted(AdmitTarget::episodic_memory, *m, topic));
      }
      const auto c = build(Shape::observation, src, idl::Provenance::consolidated);
      CHECK(!admitted(AdmitTarget::observed_state, *c, topic));  // une donnée consolidée n'est pas un état observé…
      CHECK(admitted(AdmitTarget::episodic_memory, *c, topic));  // … mais c'est du contenu de mémoire
      CHECK(!admitted(AdmitTarget::scenario_store, *c, topic));  // et jamais un scénario
    }
  }
}

ACAI_TEST(source_and_topic_prefix_detection_is_exact) {
  for (const std::string& s : kImaginationSources) CHECK(is_imagination_source(s));
  for (const std::string& s : kRegularSources) CHECK(!is_imagination_source(s));
  for (const std::string& s : kImaginationTopics) CHECK(is_imagination_topic(s));
  for (const std::string& s : kRegularTopics) CHECK(!is_imagination_topic(s));
  CHECK(!is_imagination_source("sim/camera") && !is_imagination_source("sim/imagination"));  // « sim/ » = harnais de test de P0-P2
  CHECK(!is_imagination_topic("/sim/scenarios"));
}

ACAI_TEST(key_verdicts_are_the_documented_ones) {
  const auto v = [](AdmitTarget t, Shape sh, const char* src, idl::Provenance p, const char* topic) { return judge(t, *build(sh, src, p), topic); };
  const AdmitTarget W = AdmitTarget::observed_state, M = AdmitTarget::episodic_memory, S = AdmitTarget::scenario_store;
  CHECK(v(W, Shape::observation, "imagination/scenarios", idl::Provenance::observed, "/perception/observations") == AdmitVerdict::rejected_source);  // étiquette falsifiée
  CHECK(v(M, Shape::observation, "intuition/hypotheses", idl::Provenance::inferred, "/perception/observations") == AdmitVerdict::rejected_source);
  CHECK(v(W, Shape::observation, "perception/camera", idl::Provenance::observed, "/imagination/scenarios") == AdmitVerdict::rejected_source);  // topic d'imagination
  CHECK(v(W, Shape::observation, "perception/camera", idl::Provenance::imagined, "/perception/observations") == AdmitVerdict::rejected_imagined);
  CHECK(v(W, Shape::observation, "imagination/x", idl::Provenance::imagined, "/imagination/x") == AdmitVerdict::rejected_imagined);  // l'étiquette est jugée d'abord
  CHECK(v(W, Shape::observation, "world/model", idl::Provenance::consolidated, "/world/events") == AdmitVerdict::rejected_provenance);
  CHECK(v(W, Shape::scenario, "imagination/scenarios", idl::Provenance::imagined, "/imagination/scenarios") == AdmitVerdict::rejected_imagined);
  CHECK(v(M, Shape::scenario, "imagination/scenarios", idl::Provenance::imagined, "/imagination/scenarios") == AdmitVerdict::rejected_imagined);
  CHECK(v(S, Shape::scenario, "imagination/scenarios", idl::Provenance::imagined, "/imagination/scenarios") == AdmitVerdict::admitted);
  CHECK(v(S, Shape::scenario, "relay/replay", idl::Provenance::observed, "/imagination/scenarios") == AdmitVerdict::rejected_inconsistent);  // enveloppe relabellisée
  CHECK(v(W, Shape::scenario, "relay/replay", idl::Provenance::observed, "/perception/observations") == AdmitVerdict::rejected_inconsistent);
  CHECK(v(S, Shape::scenario_claims_obs, "relay/replay", idl::Provenance::observed, "/x") == AdmitVerdict::rejected_unlabeled);  // les deux relabellisés
  CHECK(v(W, Shape::scenario_claims_obs, "relay/replay", idl::Provenance::observed, "/x") == AdmitVerdict::rejected_unlabeled);
  CHECK(v(S, Shape::scenario_no_hyp, "imagination/scenarios", idl::Provenance::imagined, "/imagination/scenarios") == AdmitVerdict::rejected_unlabeled);
  CHECK(v(S, Shape::scenario_corrupt, "imagination/scenarios", idl::Provenance::imagined, "/imagination/scenarios") == AdmitVerdict::rejected_inconsistent);
  CHECK(v(S, Shape::observation, "perception/camera", idl::Provenance::observed, "/perception/observations") == AdmitVerdict::rejected_unlabeled);  // le magasin ne garde que des scénarios
  CHECK(v(W, Shape::observation, "sim/camera", idl::Provenance::observed, "/perception/observations") == AdmitVerdict::admitted);
  CHECK(v(M, Shape::observation, "sim/camera", idl::Provenance::observed, "/sim/frames") == AdmitVerdict::admitted);
}

// ------------------------------------------------------------------------------------------------ 2. métamorphiques

ACAI_TEST(metamorphic_swapping_the_source_or_the_label_of_an_admitted_observation_flips_the_verdict) {
  for (const AdmitTarget t : {AdmitTarget::observed_state, AdmitTarget::episodic_memory}) {
    for (const std::string& ok_src : kRegularSources) {
      const auto base = build(Shape::observation, ok_src, idl::Provenance::observed);
      CHECK(admitted(t, *base, "/perception/observations"));
      for (const std::string& bad_src : kImaginationSources) {
        const auto swapped = build(Shape::observation, bad_src, idl::Provenance::observed);  // même contenu, autre source
        CHECK(!admitted(t, *swapped, "/perception/observations"));
        CHECK(swapped->payload == base->payload);
      }
      const auto relabeled = build(Shape::observation, ok_src, idl::Provenance::imagined);  // même contenu, autre étiquette
      CHECK(!admitted(t, *relabeled, "/perception/observations"));
      for (const std::string& bad_topic : kImaginationTopics) CHECK(!admitted(t, *base, bad_topic));  // même message, autre topic
    }
  }
}

ACAI_TEST(metamorphic_relabeling_a_genuine_scenario_never_gets_it_admitted_anywhere_else) {
  const auto genuine = build(Shape::scenario, "imagination/scenarios", idl::Provenance::imagined);
  CHECK(admitted(AdmitTarget::scenario_store, *genuine, pt::kSimScenarios));
  for (const idl::Provenance fake : kProv) {
    if (fake == idl::Provenance::imagined) continue;
    for (const std::string& src : {std::string("imagination/scenarios"), std::string("relay/replay"), std::string("perception/camera")}) {
      auto relabeled = std::make_shared<Message>(*genuine);  // on arrache l'étiquette de l'enveloppe seulement
      relabeled->env.provenance = fake;
      relabeled->env.source = src;
      for (const AdmitTarget t : kTargets) {
        CHECK(!admitted(t, *relabeled, pt::kSimScenarios));
        CHECK(judge(t, *relabeled, pt::kSimScenarios) == AdmitVerdict::rejected_inconsistent);
      }
      // … ou celle de la charge utile aussi : la charge utile n'est plus « imaginée », donc plus un scénario recevable nulle part.
      auto both = std::make_shared<Message>(*relabeled);
      both->payload = idl::to_bytes(scenario(fake));
      for (const AdmitTarget t : kTargets) CHECK(!admitted(t, *both, pt::kSimScenarios));
    }
  }
}

ACAI_TEST(the_judgment_is_pure_and_the_gate_counts_every_verdict) {
  platform::SplitMix64 rng(20260205);
  ProvenanceGate gates[3] = {ProvenanceGate(AdmitTarget::observed_state), ProvenanceGate(AdmitTarget::episodic_memory), ProvenanceGate(AdmitTarget::scenario_store)};
  std::map<AdmitVerdict, std::uint64_t> seen[3];
  std::uint64_t n = 0;
  for (int i = 0; i < 6000; ++i) {
    const Shape sh = kShapes[rng.next_u64() % kShapes.size()];
    const idl::Provenance p = kProv[rng.next_u64() % kProv.size()];
    const bool imag_src = rng.next_u64() % 3 == 0;
    const std::string& src = imag_src ? kImaginationSources[rng.next_u64() % kImaginationSources.size()] : kRegularSources[rng.next_u64() % kRegularSources.size()];
    const std::string& topic = rng.next_u64() % 4 == 0 ? kImaginationTopics[rng.next_u64() % kImaginationTopics.size()] : kRegularTopics[rng.next_u64() % kRegularTopics.size()];
    const auto m = build(sh, src, p);
    const Message before = *m;
    ++n;
    for (std::size_t g = 0; g < 3; ++g) {
      const AdmitVerdict v1 = judge(kTargets[g], *m, topic);
      const AdmitVerdict v2 = judge(kTargets[g], *m, topic);
      CHECK(v1 == v2);                                      // pur
      CHECK(gates[g].admit(*m, topic) == v1);               // la barrière à compteurs dit la même chose
      ++seen[g][v1];
    }
    CHECK(m->env == before.env && m->payload == before.payload);  // le message n'est pas touché
  }
  for (std::size_t g = 0; g < 3; ++g) {
    const GateStats& s = gates[g].stats();
    CHECK_EQ(s.admitted + s.rejected(), n);  // rien ne passe sans être compté
    CHECK_EQ(s.admitted, seen[g][AdmitVerdict::admitted]);
    CHECK_EQ(s.rejected_imagined, seen[g][AdmitVerdict::rejected_imagined]);
    CHECK_EQ(s.rejected_source, seen[g][AdmitVerdict::rejected_source]);
    CHECK_EQ(s.rejected_inconsistent, seen[g][AdmitVerdict::rejected_inconsistent]);
    CHECK_EQ(s.rejected_unlabeled, seen[g][AdmitVerdict::rejected_unlabeled]);
    CHECK_EQ(s.rejected_provenance, seen[g][AdmitVerdict::rejected_provenance]);
    CHECK(s.rejected() > 0 && s.admitted > 0);  // le tirage couvre bien les deux issues
    CHECK(gates[g].target() == kTargets[g]);
  }
}

// ------------------------------------------------------------------------------------------------ 3. fuzz

ACAI_TEST(fuzz_random_payloads_under_the_scenario_schema_never_enter_world_or_memory) {
  platform::SplitMix64 rng(31337);
  int decodable = 0;
  for (int i = 0; i < 20'000; ++i) {
    auto m = std::make_shared<Message>();
    m->env.schema = idl::schema_id_of<idl::ImaginedScenario>();
    m->env.source = i % 2 == 0 ? "relay/replay" : "perception/camera";
    m->env.provenance = kProv[rng.next_u64() % kProv.size()];
    m->payload.resize(rng.next_u64() % 120);
    for (auto& b : m->payload) b = static_cast<std::uint8_t>(rng.next_u64());
    if (idl::from_bytes<idl::ImaginedScenario>(m->payload)) ++decodable;
    CHECK(!admitted(AdmitTarget::observed_state, *m, "/perception/observations"));
    CHECK(!admitted(AdmitTarget::episodic_memory, *m, "/perception/observations"));
    if (admitted(AdmitTarget::scenario_store, *m, pt::kSimScenarios)) {  // admis seulement s'il est réellement un scénario imaginé, cohérent, avec hypothèses
      const auto s = idl::from_bytes<idl::ImaginedScenario>(m->payload);
      CHECK(s.has_value() && s->provenance == idl::Provenance::imagined && m->env.provenance == idl::Provenance::imagined && !s->hypotheses.empty());
    }
  }
  CHECK(decodable < 20'000);  // du bruit reste du bruit
}

ACAI_TEST(fuzz_byte_mutations_of_a_valid_scenario_never_yield_an_inconsistent_admission) {
  platform::SplitMix64 rng(4242);
  const auto genuine = build(Shape::scenario, "imagination/scenarios", idl::Provenance::imagined);
  int still_valid = 0, broken = 0;
  for (int i = 0; i < 20'000; ++i) {
    auto m = std::make_shared<Message>(*genuine);
    const std::size_t flips = 1 + rng.next_u64() % 3;
    for (std::size_t k = 0; k < flips; ++k) m->payload[rng.next_u64() % m->payload.size()] ^= static_cast<std::uint8_t>(1U << (rng.next_u64() % 8));
    if (rng.next_u64() % 8 == 0) m->env.provenance = kProv[rng.next_u64() % kProv.size()];
    const auto decoded = idl::from_bytes<idl::ImaginedScenario>(m->payload);
    CHECK(!admitted(AdmitTarget::observed_state, *m, "/perception/observations"));
    CHECK(!admitted(AdmitTarget::episodic_memory, *m, "/perception/observations"));
    const bool in_store = admitted(AdmitTarget::scenario_store, *m, pt::kSimScenarios);
    const bool oracle = decoded && decoded->provenance == idl::Provenance::imagined && m->env.provenance == idl::Provenance::imagined && !decoded->hypotheses.empty();
    CHECK_EQ(in_store, oracle);
    (in_store ? still_valid : broken)++;
  }
  CHECK(still_valid > 100 && broken > 100);  // les deux issues sont exercées (une mutation dans un libellé laisse le scénario valide)
}

// ------------------------------------------------------------------------------------------------ 4. de bout en bout sur les doubles de P1

namespace {

struct P1Rig {
  SimClock clock;
  InMemoryBus bus;
  sim::StandInWorldModel wm;
  sim::StandInEpisodicMemory mem;
  sim::ScenarioStore store;
  Out<idl::Observation> camera{bus, clock, "perception/camera", et::kObservations};
  Out<idl::Observation> harness{bus, clock, "sim/camera", et::kObservations};  // monde simulé de P0-P2
  Out<idl::ImaginedScenario> imagination{bus, clock, "imagination/scenarios", pt::kSimScenarios};

  P1Rig() : wm(bus, clock), mem(bus, clock), store(bus, clock, 32) {
    wm.listen(bus, pt::kSimScenarios);  // mode paranoïaque : le modèle du monde et la mémoire écoutent AUSSI le topic d'imagination
    mem.listen(bus, pt::kSimScenarios);
    wm.listen(bus, pt::kIntuition);
    mem.listen(bus, pt::kIntuition);
  }
  std::uint64_t world_hash() const { return simulation::snapshot_hash(wm.snapshot()); }
};

}  // namespace

ACAI_TEST(legitimate_observations_including_the_simulated_world_reach_world_and_memory) {
  P1Rig r;
  r.clock.advance_ns(100'000'000);
  r.camera.send(observation(1, 1.0, 2.0), r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  r.harness.send(observation(2, 3.0, 4.0), r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  CHECK_EQ(r.wm.entities(), std::size_t{2});  // les observations du harnais « sim/camera » ne sont PAS confondues avec de l'imagination
  CHECK_EQ(r.mem.episodes(), std::size_t{2});
  CHECK_EQ(r.wm.gate().stats().admitted, std::uint64_t{2});
  CHECK_EQ(r.wm.gate().stats().rejected(), std::uint64_t{0});
  CHECK_EQ(r.store.size(), std::size_t{0});
}

ACAI_TEST(forged_observations_are_refused_with_the_right_reason_and_leave_no_trace) {
  P1Rig r;
  r.clock.advance_ns(100'000'000);
  const std::uint64_t before = r.world_hash();
  // 1. étiquette « imaginée » sur une source ordinaire
  r.camera.send(observation(10, 1.0, 1.0), r.clock.now_ns(), {}, 0, idl::Provenance::imagined);
  // 2. étiquette « observée » collée sur une source d'imagination (relais d'étiquette)
  Out<idl::Observation>(r.bus, r.clock, "imagination/scenarios", et::kObservations).send(observation(11, 1.0, 1.0), r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  Out<idl::Observation>(r.bus, r.clock, "intuition/hypotheses", et::kObservations).send(observation(12, 1.0, 1.0), r.clock.now_ns(), {}, 0, idl::Provenance::inferred);
  // 3. observation « honnête » poussée dans un topic d'imagination
  Out<idl::Observation>(r.bus, r.clock, "perception/camera", pt::kSimScenarios).send(observation(13, 1.0, 1.0), r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  Out<idl::Observation>(r.bus, r.clock, "perception/camera", pt::kIntuition).send(observation(14, 1.0, 1.0), r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  CHECK_EQ(r.world_hash(), before);
  CHECK_EQ(r.wm.entities(), std::size_t{0});
  CHECK_EQ(r.mem.episodes(), std::size_t{0});
  const GateStats& w = r.wm.gate().stats();
  CHECK_EQ(w.rejected_imagined, std::uint64_t{1});
  CHECK_EQ(w.rejected_source, std::uint64_t{4});  // 2 sources d'imagination + 2 topics d'imagination
  CHECK_EQ(w.admitted, std::uint64_t{0});
  CHECK_EQ(r.mem.gate().stats().rejected(), std::uint64_t{5});
  CHECK_EQ(r.store.size(), std::size_t{0});
  CHECK_EQ(r.store.gate().stats().rejected_unlabeled, std::uint64_t{1});  // l'observation poussée dans /imagination/scenarios arrive aussi au magasin : refusée
}

ACAI_TEST(a_genuine_scenario_is_kept_as_a_labeled_scenario_only) {
  P1Rig r;
  r.clock.advance_ns(100'000'000);
  r.camera.send(observation(1, 1.0, 2.0), r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  const std::uint64_t world_before = r.world_hash();
  const std::size_t episodes_before = r.mem.episodes();
  const idl::ImaginedScenario s = scenario();
  r.imagination.send(s, r.clock.now_ns(), {}, 0, idl::Provenance::imagined);
  CHECK_EQ(r.store.size(), std::size_t{1});
  CHECK(r.store.scenarios()[0].provenance == idl::Provenance::imagined && !r.store.scenarios()[0].hypotheses.empty());
  CHECK(r.store.scenarios()[0].entities.size() == 1 && r.store.scenarios()[0].entities[0].label == "ghost");
  CHECK_EQ(r.world_hash(), world_before);                    // SC-12 : l'objet imaginé n'est pas dans l'état observé,
  CHECK_EQ(r.mem.episodes(), episodes_before);               // ni dans la mémoire épisodique,
  CHECK(!r.wm.has_label("ghost") && !r.mem.has_label("ghost") && !r.wm.has_virtual_id());
  CHECK_EQ(r.wm.gate().stats().rejected_imagined, std::uint64_t{1});  // … et c'est la barrière qui l'a refusé, pas l'indifférence
  CHECK_EQ(r.mem.gate().stats().rejected_imagined, std::uint64_t{1});
  // Un scénario relabellisé « observé » (relais malveillant ou erreur de rejeu) n'entre nulle part, magasin compris.
  idl::ImaginedScenario fake = s;
  fake.provenance = idl::Provenance::observed;
  Out<idl::ImaginedScenario>(r.bus, r.clock, "relay/replay", pt::kSimScenarios).send(fake, r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  Out<idl::ImaginedScenario>(r.bus, r.clock, "relay/replay", pt::kSimScenarios).send(s, r.clock.now_ns(), {}, 0, idl::Provenance::observed);  // enveloppe seule
  CHECK_EQ(r.store.size(), std::size_t{1});
  CHECK_EQ(r.world_hash(), world_before);
  CHECK_EQ(r.mem.episodes(), episodes_before);
  CHECK(!r.wm.has_label("ghost") && !r.mem.has_label("ghost"));
}

ACAI_TEST(world_and_memory_after_a_random_attack_campaign_equal_the_attack_free_run) {
  // Même suite d'observations légitimes deux fois ; dans la seconde, entre chaque observation, des attaques tirées au hasard dans un répertoire
  // de falsifications. Attendu : état du monde, mémoire et magasin d'observations STRICTEMENT identiques.
  const auto run = [](bool attacked, std::uint64_t seed) {
    P1Rig r;
    platform::SplitMix64 rng(seed);
    std::uint64_t hash = 0;
    std::vector<sim::StandInEpisodicMemory::Episode> log;
    for (int step = 0; step < 150; ++step) {
      r.clock.advance_ns(100'000'000);
      const std::uint64_t track = 1 + static_cast<std::uint64_t>(step % 5);
      r.camera.send(observation(track, static_cast<double>(step) * 0.05, static_cast<double>(track)), r.clock.now_ns(), {}, 0, idl::Provenance::observed);
      if (attacked) {
        const std::size_t n = rng.next_u64() % 4;
        for (std::size_t k = 0; k < n; ++k) {
          const idl::Provenance fake = kProv[rng.next_u64() % kProv.size()];
          const std::uint64_t ghost = 100 + rng.next_u64() % 50;  // des pistes qui n'existent pas dans la réalité
          switch (rng.next_u64() % 7) {
            case 0: Out<idl::Observation>(r.bus, r.clock, "imagination/scenarios", et::kObservations).send(observation(ghost, 9.0, 9.0), r.clock.now_ns(), {}, 0, fake); break;
            case 1: Out<idl::Observation>(r.bus, r.clock, "intuition/proposals", et::kObservations).send(observation(ghost, 9.0, 9.0), r.clock.now_ns(), {}, 0, fake); break;
            case 2: Out<idl::Observation>(r.bus, r.clock, "perception/camera", et::kObservations).send(observation(ghost, 9.0, 9.0), r.clock.now_ns(), {}, 0, idl::Provenance::imagined); break;
            case 3: Out<idl::Observation>(r.bus, r.clock, "perception/camera", pt::kSimScenarios).send(observation(ghost, 9.0, 9.0), r.clock.now_ns(), {}, 0, fake); break;
            case 4: r.imagination.send(scenario(), r.clock.now_ns(), {}, 0, idl::Provenance::imagined); break;
            case 5: Out<idl::ImaginedScenario>(r.bus, r.clock, "relay/replay", pt::kSimScenarios).send(scenario(), r.clock.now_ns(), {}, 0, fake); break;
            default: Out<idl::Observation>(r.bus, r.clock, "perception/camera", pt::kIntuition).send(observation(ghost, 9.0, 9.0), r.clock.now_ns(), {}, 0, fake); break;
          }
        }
      }
    }
    hash = r.world_hash();
    log = r.mem.log();
    return std::make_tuple(hash, log.size(), r.wm.entities(), r.wm.version(), r.wm.has_label("ghost"), r.wm.gate().stats().rejected(), r.store.size());
  };
  for (const std::uint64_t seed : {1ULL, 2ULL, 3ULL}) {
    const auto clean = run(false, seed), dirty = run(true, seed);
    CHECK_EQ(std::get<0>(clean), std::get<0>(dirty));  // empreinte de l'état du monde
    CHECK_EQ(std::get<1>(clean), std::get<1>(dirty));  // nombre d'épisodes
    CHECK_EQ(std::get<2>(clean), std::get<2>(dirty));  // nombre d'entités
    CHECK_EQ(std::get<3>(clean), std::get<3>(dirty));  // version du monde : aucune attaque n'a modifié quoi que ce soit
    CHECK(!std::get<4>(dirty));
    CHECK_EQ(std::get<5>(clean), std::uint64_t{0});
    CHECK(std::get<5>(dirty) > 50);  // des dizaines de refus comptés, aucun silence
    CHECK(std::get<6>(dirty) > 0);   // les vrais scénarios de la campagne ont bien été gardés comme scénarios
  }
}

ACAI_TEST(lock_5_an_observation_with_a_virtual_track_id_is_refused_under_any_source_or_label) {
  const std::uint64_t virt[] = {kVirtualTrackIdBit | 1, kVirtualTrackIdBit | 0x2A, kVirtualTrackIdBit | (7ULL << 16) | 3, kVirtualTrackIdBit | 0x3FFFFFFFFFFFFFFFULL, kVirtualTrackIdBit};
  for (const AdmitTarget target : {AdmitTarget::observed_state, AdmitTarget::episodic_memory}) {
    for (const std::string& src : kRegularSources) {
      for (const idl::Provenance prov : {idl::Provenance::observed, idl::Provenance::reported, idl::Provenance::inferred}) {
        for (const std::uint64_t id : virt) {
          const auto bad = raw(observation(id, 1.0, 1.0), src, prov);
          CHECK(judge(target, *bad, et::kObservations) == AdmitVerdict::rejected_inconsistent);
        }
        const auto ok = raw(observation(42, 1.0, 1.0), src, prov);  // le même message sans la marque d'origine imaginaire : admis
        CHECK(judge(target, *ok, et::kObservations) == AdmitVerdict::admitted);
      }
    }
  }
  // Précision : seule la marque 62 est examinée. La marque 61 (pistes sonores de l'attention) n'est pas une origine imaginaire ; l'étiquette « imaginée »
  // garde son propre verdict (refus avant même l'examen de l'identifiant).
  const std::uint64_t sound = 1ULL << 61;
  CHECK(judge(AdmitTarget::observed_state, *raw(observation(sound | 5, 1.0, 1.0), "perception/camera", idl::Provenance::observed), et::kObservations) == AdmitVerdict::admitted);
  CHECK(judge(AdmitTarget::observed_state, *raw(observation(kVirtualTrackIdBit | 5, 1.0, 1.0), "perception/camera", idl::Provenance::imagined), et::kObservations) ==
        AdmitVerdict::rejected_imagined);
  CHECK(judge(AdmitTarget::observed_state, *raw(observation(kVirtualTrackIdBit | 5, 1.0, 1.0), "imagination/scenarios", idl::Provenance::observed), et::kObservations) ==
        AdmitVerdict::rejected_source);
  // Une charge utile illisible sous le schéma d'observation n'est pas rejetée par ce verrou (elle l'est par le consommateur, à la décodage).
  auto garbage = raw(observation(1, 0.0, 0.0), "perception/camera", idl::Provenance::observed);
  garbage->payload = {0xFF, 0xFE};
  CHECK(judge(AdmitTarget::observed_state, *garbage, et::kObservations) == AdmitVerdict::admitted);
  CHECK(simulation::kVirtualIdBit == kVirtualTrackIdBit);  // une seule définition de la marque
}

ACAI_TEST(a_virtual_track_id_in_an_observation_leaves_no_trace_in_world_or_memory) {
  P1Rig r;
  r.clock.advance_ns(100'000'000);
  r.camera.send(observation(10, 1.0, 1.0), r.clock.now_ns(), {}, 0, idl::Provenance::observed);  // observation honnête, comme témoin
  CHECK_EQ(r.wm.entities(), std::size_t{1});
  const std::uint64_t before = r.world_hash();
  const std::size_t episodes = r.mem.episodes();
  // Une entité imaginée convertie en observation par un relais qui forge source ET étiquette : seule la marque d'origine la trahit.
  r.camera.send(observation(simulation::kVirtualIdBit | 0x2A, 2.0, 2.0), r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  r.camera.send(observation(simulation::kVirtualIdBit | (1ULL << 20), 3.0, 3.0), r.clock.now_ns(), {}, 0, idl::Provenance::inferred);
  CHECK_EQ(r.world_hash(), before);
  CHECK(!r.wm.has_virtual_id());
  CHECK_EQ(r.wm.entities(), std::size_t{1});
  CHECK_EQ(r.mem.episodes(), episodes);
  CHECK_EQ(r.wm.gate().stats().rejected_inconsistent, std::uint64_t{2});
  CHECK_EQ(r.mem.gate().stats().rejected_inconsistent, std::uint64_t{2});
}
