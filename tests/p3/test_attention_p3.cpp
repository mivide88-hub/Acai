// Attention (P3) : modulation bornée par l'affect (AFF-05, AFF-06), événements sonores comme pseudo-pistes (PER-07, SC-13), barrière de provenance
// (SIM-02). Le comportement de base de l'attention (ATT-01..04) reste couvert par tests/p2.
#include <algorithm>
#include <cmath>
#include <string>
#include <tuple>
#include <vector>

#include "../testing.hpp"
#include "acai/attention/attention.hpp"
#include "acai/platform/prng.hpp"
#include "acai/sim/exec_world.hpp"
#include "p3_support.hpp"

using namespace acai;
using acai::executive::Out;
namespace et = acai::executive::topics;
namespace pt = acai::p3::topics;

namespace {

constexpr platform::TimeNs kMs = 1'000'000;

struct AttRig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  sim::Probe probe{bus};
  attention::AttentionManager at;
  Out<idl::Tick> tick{bus, clock, "sched/tick", et::kTick};
  Out<idl::Observation> obs{bus, clock, "perception/camera", et::kObservations};
  Out<idl::ChangeEvent> ev{bus, clock, "world/changes", et::kWorldEvents};
  Out<idl::SoundEvent> snd{bus, clock, "audio/events", pt::kSoundEvents};
  Out<idl::AffectModulation> mod{bus, clock, "affect/modulation", pt::kAffectModulation};
  std::uint64_t seq = 0;

  explicit AttRig(attention::AttentionConfig cfg = attention::AttentionConfig{}) : at(bus, clock, cfg) {}

  void step(platform::TimeNs dt = 100 * kMs) {
    clock.advance_ns(dt);
    idl::Tick t;
    t.sequence = ++seq;
    t.period_ns = 100 * kMs;
    tick.send(t, clock.now_ns());
  }
  void run(int n) {
    for (int i = 0; i < n; ++i) step();
  }
  platform::MessagePtr observe(std::uint64_t track, const char* label, double x, double y, double sd = 0.05) {
    idl::Observation o;
    o.track_id = track;
    o.class_probs = {{label, 0.9F}};
    o.pose.position_m = {x, y, 0.0};
    o.pose.orientation_xyzw = {0, 0, 0, 1};
    o.pose.covariance_6x6[0] = sd * sd;
    o.pose.covariance_6x6[7] = sd * sd;
    o.pose.covariance_6x6[14] = sd * sd;
    o.quality = 0.9F;
    return obs.send(o, clock.now_ns());
  }
  platform::MessagePtr sound(std::uint64_t id, idl::SoundKind kind, std::int32_t az_mrad, std::int32_t level = 800, std::int32_t novelty = 900,
                             bool voice = false) {
    idl::SoundEvent s;
    s.event_id = id;
    s.kind = kind;
    s.azimuth_mrad = az_mrad;
    s.azimuth_sd_mrad = 80;
    s.level_permille = level;
    s.novelty_permille = novelty;
    s.voice = voice;
    s.duration_ms = 64;
    return snd.send(s, clock.now_ns(), {}, 0, idl::Provenance::observed, "base_link");
  }
  platform::MessagePtr modulate(const idl::AffectModulation& m) { return mod.send(m, clock.now_ns()); }
};

std::uint64_t sound_track(std::uint64_t event_id) { return attention::kSoundTrackBit | (event_id & (attention::kSoundTrackBit - 1)); }

idl::AffectModulation neutral() {
  idl::AffectModulation m;
  m.novelty_mult = m.goal_mult = m.uncertainty_mult = m.risk_mult = m.social_mult = 1000;
  m.perception_boost = 0;
  m.risk_tolerance_permille = 0;
  m.exploration_permille = 0;
  m.memory_encoding_permille = 1000;
  m.simulation_budget_permille = 1000;
  m.speed_scale_permille = 1000;
  m.safety_margin_permille = 1000;
  return m;
}

}  // namespace

// ------------------------------------------------------------------------------------------------ modulation (AFF-05, AFF-06)

ACAI_TEST(attention_modulation_conversion_never_loosens_vigilance) {
  bool clamped = true;
  const attention::Modulation ok = attention::modulation_from_affect(neutral(), &clamped);
  CHECK(!clamped);
  CHECK(ok.risk == 1000 && ok.perception_boost == 0);
  idl::AffectModulation hostile = neutral();
  hostile.risk_mult = 0;            // « baisser la garde »
  hostile.perception_boost = -500;  // « retirer de la perception »
  hostile.novelty_mult = 99999;
  hostile.goal_mult = -7;
  const attention::Modulation c = attention::modulation_from_affect(hostile, &clamped);
  CHECK(clamped);  // un éditeur fautif se voit
  CHECK_EQ(c.risk, 1000);
  CHECK_EQ(c.perception_boost, 0);
  CHECK_EQ(c.novelty, p3::ModBounds::kNoveltyMax);  // les bornes du consommateur sont celles de l'éditeur
  CHECK_EQ(c.goal, p3::ModBounds::kGoalMin);
  // Propriété : quelle que soit l'entrée, les bornes tiennent.
  platform::SplitMix64 rng(31);
  for (int i = 0; i < 100'000; ++i) {
    idl::AffectModulation m;
    const auto any = [&] { return static_cast<std::int32_t>(rng.next_u64()); };
    m.novelty_mult = any();
    m.goal_mult = any();
    m.uncertainty_mult = any();
    m.risk_mult = any();
    m.social_mult = any();
    m.perception_boost = any();
    const attention::Modulation r = attention::modulation_from_affect(m);
    using B = p3::ModBounds;
    CHECK(r.novelty >= B::kNoveltyMin && r.novelty <= B::kNoveltyMax);
    CHECK(r.goal >= B::kGoalMin && r.goal <= B::kGoalMax);
    CHECK(r.uncertainty >= B::kUncertaintyMin && r.uncertainty <= B::kUncertaintyMax);
    CHECK(r.social >= B::kSocialMin && r.social <= B::kSocialMax);
    CHECK(r.risk >= B::kRiskMin && r.risk <= B::kRiskMax);
    CHECK(r.perception_boost >= B::kBoostMin && r.perception_boost <= B::kBoostMax);
  }
}

ACAI_TEST(attention_budget_always_sums_to_1000_and_respects_floors_for_any_modulation) {
  const attention::AttentionConfig cfg;
  platform::SplitMix64 rng(5);
  for (int i = 0; i < 100'000; ++i) {
    attention::Modulation m;
    const auto any = [&] { return static_cast<std::int32_t>(rng.next_u64() % 6000) - 2000; };
    m.novelty = any();
    m.goal = any();
    m.uncertainty = any();
    m.risk = any();
    m.social = any();
    m.perception_boost = static_cast<std::int32_t>(rng.next_u64() % 2000) - 1000;
    const std::int32_t risk = static_cast<std::int32_t>(rng.next_u64() % 1001), unc = static_cast<std::int32_t>(rng.next_u64() % 1001),
                       sal = static_cast<std::int32_t>(rng.next_u64() % 1001);
    const attention::Budget b = attention::allocate_budget(cfg, risk, unc, sal, m);
    CHECK_EQ(b.sum(), 1000);  // AFF-06 : aucun budget dépassé, quelle que soit la modulation
    CHECK(b.perception >= cfg.perception_floor_permille);
    CHECK(b.memory >= cfg.memory_floor_permille);
    CHECK(b.simulation >= cfg.simulation_floor_permille);
  }
}

ACAI_TEST(attention_applies_a_published_modulation_and_counts_it) {
  AttRig r;
  CHECK_EQ(r.at.modulation().risk, 1000);
  idl::AffectModulation m = neutral();
  m.risk_mult = 1500;
  m.perception_boost = 200;
  m.novelty_mult = 700;
  r.modulate(m);
  CHECK_EQ(r.at.modulations_applied(), std::uint64_t{1});
  CHECK_EQ(r.at.modulations_clamped(), std::uint64_t{0});
  CHECK_EQ(r.at.modulation().risk, 1500);
  CHECK_EQ(r.at.modulation().perception_boost, 200);
  CHECK_EQ(r.at.modulation().novelty, 700);
  // Une modulation hostile sur le bus est ramenée aux bornes ET comptée comme telle.
  idl::AffectModulation h = neutral();
  h.risk_mult = 0;
  h.perception_boost = -300;
  r.modulate(h);
  CHECK_EQ(r.at.modulations_applied(), std::uint64_t{2});
  CHECK_EQ(r.at.modulations_clamped(), std::uint64_t{1});
  CHECK_EQ(r.at.modulation().risk, 1000);
  CHECK_EQ(r.at.modulation().perception_boost, 0);
  // Illisible : comptée, sans effet.
  auto junk = std::make_shared<platform::Message>();
  junk->env.schema = idl::schema_id_of<idl::AffectModulation>();
  junk->env.source = "affect/modulation";
  junk->payload = {0x01};
  r.bus.publish(pt::kAffectModulation, junk);
  CHECK_EQ(r.at.decode_errors(), std::uint64_t{1});
  CHECK_EQ(r.at.modulation().risk, 1000);
}

ACAI_TEST(attention_caution_favours_risky_entities_and_perception_but_never_below_the_floor) {
  // La saillance est une moyenne pondérée : la prudence reporte du poids vers le risque, donc elle avantage les entités RISQUÉES par
  // rapport aux inoffensives (l'écart de saillance se creuse) ; elle n'élève pas toutes les saillances.
  const auto run = [](std::int32_t risk_mult, std::int32_t boost) {
    AttRig r;
    idl::AffectModulation m = neutral();
    m.risk_mult = risk_mult;
    m.perception_boost = boost;
    r.modulate(m);
    r.observe(1, "stairs", 2.0, 0.0);  // dangereux
    r.observe(2, "chair", 2.0, 1.0);   // inoffensif, même distance
    r.run(3);
    return std::make_tuple(r.at.saliency_of(1) - r.at.saliency_of(2), r.at.budget().perception, r.at.saliency_of(1));
  };
  const auto base = run(1000, 0), cautious = run(p3::ModBounds::kRiskMax, p3::ModBounds::kBoostMax);
  CHECK(std::get<2>(base) > 0);
  CHECK(std::get<0>(cautious) >= std::get<0>(base));  // l'écart en faveur du risqué ne diminue pas
  CHECK(std::get<0>(cautious) > 0);
  CHECK(std::get<1>(cautious) > std::get<1>(base));   // et plus de perception est demandée
  const attention::AttentionConfig cfg;
  CHECK(std::get<1>(base) >= cfg.perception_floor_permille);
  // Même avec un « retrait » forgé, la perception ne passe pas sous le plancher et rien ne change par rapport au neutre.
  const auto forged = run(0, -300);
  CHECK(std::get<1>(forged) >= cfg.perception_floor_permille);
  CHECK(forged == base);  // strictement neutralisé
}

ACAI_TEST(attention_curious_modulation_raises_novelty_weight_only_within_bounds) {
  const auto saliency_with = [](std::int32_t novelty_mult) {
    AttRig r;
    idl::AffectModulation m = neutral();
    m.novelty_mult = novelty_mult;
    r.modulate(m);
    r.observe(1, "obstacle", 4.0, 1.0);
    r.run(2);
    return r.at.saliency_of(1);
  };
  CHECK(saliency_with(p3::ModBounds::kNoveltyMax) >= saliency_with(1000));
  CHECK(saliency_with(1000) >= saliency_with(p3::ModBounds::kNoveltyMin));
  CHECK_EQ(saliency_with(50000), saliency_with(p3::ModBounds::kNoveltyMax));  // au-delà de la borne : même résultat
}

// ------------------------------------------------------------------------------------------------ sons (PER-07, SC-13)

ACAI_TEST(attention_a_sound_becomes_a_pseudo_track_at_the_heard_direction) {
  AttRig r;
  r.at.set_robot_position_provider([] { return std::array<double, 2>{1.0, 2.0}; });
  r.at.set_robot_yaw_provider([] { return 0.0; });
  r.sound(7, idl::SoundKind::impact, 1571);  // 90° à gauche
  CHECK_EQ(r.at.sound_events(), std::uint64_t{1});
  const std::uint64_t id = sound_track(7);
  const auto it = r.at.entities().find(id);
  CHECK(it != r.at.entities().end());
  if (it == r.at.entities().end()) return;
  const attention::EntityRecord& e = it->second;
  CHECK(e.sound);
  CHECK(std::fabs(e.position[0] - 1.0) < 0.01);
  CHECK(std::fabs(e.position[1] - 4.0) < 0.01);  // distance supposée 2 m dans la direction entendue
  CHECK(e.sd_m >= 1.0);                          // distance inconnue : incertitude de position maximale, jamais une fausse précision
  CHECK(r.at.saliency_of(id) > 400);
  r.step();
  CHECK(!r.at.focus().empty() && r.at.focus().front().track_id == id);  // un son fort et inhabituel entre au focus
  // L'importance est calculée par l'attention (ATT-04), pas par le producteur du son, et cite le message source.
  const auto notes = r.probe.all<idl::ImportanceNote>(et::kImportance);
  CHECK(!notes.empty());
  CHECK_EQ(notes[0].track_id, id);
  CHECK(notes[0].importance_permille > 300);
  // PER-08 : l'attention demande à la perception une région d'intérêt dans cette direction.
  bool asked = false;
  for (const auto& q : r.probe.all<idl::AttentionRequest>(et::kAttentionRequests)) {
    if (q.track_id == id && q.center_m && std::fabs((*q.center_m)[1] - 4.0) < 0.01 && q.radius_m >= 1.0F) asked = true;
  }
  CHECK(asked);
}

ACAI_TEST(attention_heard_direction_follows_the_robot_heading) {
  AttRig r;
  r.at.set_robot_position_provider([] { return std::array<double, 2>{0.0, 0.0}; });
  r.at.set_robot_yaw_provider([] { return 1.5707963267948966; });  // le robot regarde vers +y
  r.sound(1, idl::SoundKind::tonal_alarm, 0);                       // son droit devant lui
  const auto& e = r.at.entities().at(sound_track(1));
  CHECK(std::fabs(e.position[0]) < 0.01);
  CHECK(std::fabs(e.position[1] - 2.0) < 0.01);
  r.sound(2, idl::SoundKind::tonal_alarm, 3142);  // derrière lui
  const auto& b = r.at.entities().at(sound_track(2));
  CHECK(std::fabs(b.position[1] + 2.0) < 0.01);
}

ACAI_TEST(attention_sound_ranking_uses_novelty_risk_and_social_relevance) {
  const auto saliency = [](idl::SoundKind k, std::int32_t level, std::int32_t novelty, bool voice) {
    AttRig r;
    r.sound(1, k, 0, level, novelty, voice);
    return r.at.saliency_of(sound_track(1));
  };
  CHECK(saliency(idl::SoundKind::tonal_alarm, 900, 900, false) > saliency(idl::SoundKind::speech, 900, 900, false));  // une alarme pèse plus que la parole
  CHECK(saliency(idl::SoundKind::impact, 900, 900, false) > saliency(idl::SoundKind::impact, 200, 900, false));       // plus fort : plus saillant
  CHECK(saliency(idl::SoundKind::impact, 800, 1000, false) > saliency(idl::SoundKind::impact, 800, 0, false));        // inhabituel : plus saillant
  CHECK(saliency(idl::SoundKind::speech, 600, 300, true) > saliency(idl::SoundKind::noise_burst, 600, 300, false));   // une voix est socialement pertinente
}

ACAI_TEST(attention_a_sound_fades_and_leaves_after_its_lifetime) {
  attention::AttentionConfig cfg;
  cfg.sound_ttl_ms = 4000;
  cfg.min_dwell_ms = 500;
  AttRig r(cfg);
  r.sound(3, idl::SoundKind::impact, 500);
  const std::uint64_t id = sound_track(3);
  const std::int32_t fresh = r.at.saliency_of(id);
  r.run(20);  // 2 s
  CHECK(r.at.saliency_of(id) < fresh);  // il s'estompe
  CHECK(r.at.entities().count(id) == 1);
  r.run(25);  // 4,5 s au total
  CHECK_EQ(r.at.entities().count(id), std::size_t{0});
  for (const auto& f : r.at.focus()) CHECK(f.track_id != id);
}

ACAI_TEST(attention_sound_ids_cannot_collide_with_real_or_imagined_tracks) {
  platform::SplitMix64 rng(99);
  AttRig r;
  for (int i = 0; i < 2000; ++i) {
    const std::uint64_t ev = rng.next_u64();
    r.sound(ev, idl::SoundKind::unknown, static_cast<std::int32_t>(rng.next_u64() % 6000) - 3000);
  }
  for (const auto& [id, e] : r.at.entities()) {
    CHECK((id & attention::kSoundTrackBit) != 0);   // piste sonore
    CHECK((id & (1ULL << 62)) == 0);                 // jamais un identifiant d'entité imaginée
    CHECK((id & (1ULL << 63)) == 0);
    CHECK(e.sound);
  }
  // Un événement dont l'identifiant porte déjà les bits hauts est replié, sans collision avec une piste réelle de même numéro bas.
  AttRig q;
  q.observe(5, "chair", 3.0, 3.0);
  q.sound((1ULL << 62) | 5ULL, idl::SoundKind::unknown, 0);
  CHECK(q.at.entities().count(5) == 1);
  CHECK(q.at.entities().count(sound_track(5)) == 1);
  CHECK_EQ(q.at.entities().size(), std::size_t{2});
}

ACAI_TEST(attention_entity_table_stays_bounded_under_a_sound_flood) {
  attention::AttentionConfig cfg;
  cfg.max_entities = 64;
  AttRig r(cfg);
  for (int i = 0; i < 5000; ++i) {
    r.sound(static_cast<std::uint64_t>(i) + 1, idl::SoundKind::noise_burst, (i * 37) % 3000, 300, 100);
    if (i % 50 == 0) r.step();
  }
  CHECK(r.at.entities().size() <= cfg.max_entities);
  CHECK(r.at.focus().size() <= cfg.focus_size);
  r.run(5);
  const attention::Budget b = r.at.budget();
  CHECK_EQ(b.sum(), 1000);
}

ACAI_TEST(attention_garbage_sound_payloads_are_counted_not_fatal) {
  AttRig r;
  auto junk = std::make_shared<platform::Message>();
  junk->env.schema = idl::schema_id_of<idl::SoundEvent>();
  junk->env.source = "audio/events";
  junk->payload = {0xAA, 0xBB};
  r.bus.publish(pt::kSoundEvents, junk);
  CHECK_EQ(r.at.decode_errors(), std::uint64_t{1});
  CHECK_EQ(r.at.sound_events(), std::uint64_t{0});
  r.sound(1, idl::SoundKind::impact, 0);  // et le flux sain continue
  CHECK_EQ(r.at.sound_events(), std::uint64_t{1});
}

// ------------------------------------------------------------------------------------------------ provenance (SIM-02)

ACAI_TEST(attention_never_tracks_imagined_observations_events_or_sounds) {
  AttRig r;
  // 1. étiquette « imaginée » sur l'enveloppe
  {
    idl::Observation o;
    o.track_id = 11;
    o.class_probs = {{"person", 0.9F}};
    o.pose.position_m = {1, 1, 0};
    r.obs.send(o, r.clock.now_ns(), {}, 0, idl::Provenance::imagined);
  }
  // 2. source d'imagination, même avec l'étiquette « observée » collée dessus
  {
    Out<idl::Observation> liar{r.bus, r.clock, "imagination/rollout", et::kObservations};
    idl::Observation o;
    o.track_id = 12;
    o.class_probs = {{"vehicle", 0.9F}};
    o.pose.position_m = {2, 2, 0};
    liar.send(o, r.clock.now_ns(), {}, 0, idl::Provenance::observed);
    Out<idl::Observation> liar2{r.bus, r.clock, "intuition/hypotheses", et::kObservations};
    liar2.send(o, r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  }
  // 3. événements de changement et sons imaginés
  {
    Out<idl::ChangeEvent> ev{r.bus, r.clock, "imagination/world", et::kWorldEvents};
    idl::ChangeEvent e;
    e.kind = idl::ChangeKind::appearance;
    e.track_id = 13;
    ev.send(e, r.clock.now_ns(), {}, 0, idl::Provenance::observed);
    Out<idl::SoundEvent> sv{r.bus, r.clock, "audio/events", pt::kSoundEvents};
    idl::SoundEvent s;
    s.event_id = 14;
    s.kind = idl::SoundKind::impact;
    s.level_permille = 900;
    s.novelty_permille = 900;
    sv.send(s, r.clock.now_ns(), {}, 0, idl::Provenance::imagined);
  }
  r.run(3);
  CHECK(r.at.entities().empty());  // rien de tout cela n'est devenu une piste
  CHECK(r.at.focus().empty());
  CHECK_EQ(r.at.sound_events(), std::uint64_t{0});
  CHECK(r.at.gate().stats().rejected() >= 5);
  CHECK(r.at.gate().stats().rejected_imagined >= 2);
  CHECK(r.at.gate().stats().rejected_source >= 3);
  CHECK_EQ(r.at.gate().stats().admitted, std::uint64_t{0});  // et rien n'a été admis : tout ce qui est arrivé était imaginé
}

ACAI_TEST(attention_still_accepts_the_p0_p2_simulated_world_sources) {
  // Garde-fou de non-régression du conflit de noms : « sim/... » est le monde SIMULÉ de test de P0-P2 (observations de substitution), pas
  // de l'imagination. Si ce test échoue, la barrière de provenance se met à rejeter les capteurs simulés de P0-P2.
  AttRig r;
  Out<idl::Observation> camera{r.bus, r.clock, "sim/camera", et::kObservations};
  idl::Observation o;
  o.track_id = 21;
  o.class_probs = {{"person", 0.9F}};
  o.pose.position_m = {1.0, 0.0, 0.0};
  o.pose.covariance_6x6[0] = o.pose.covariance_6x6[7] = o.pose.covariance_6x6[14] = 0.0025;
  o.quality = 0.9F;
  camera.send(o, r.clock.now_ns());
  r.step();
  CHECK(r.at.entities().count(21) == 1);
  CHECK_EQ(r.at.gate().stats().rejected(), std::uint64_t{0});
  CHECK(platform::is_imagination_source("imagination/scenarios"));
  CHECK(platform::is_imagination_source("intuition/hypotheses"));
  CHECK(!platform::is_imagination_source("sim/camera"));
  CHECK(!platform::is_imagination_source("perception/camera"));
}

ACAI_TEST(attention_accepts_the_inferred_and_observed_labels) {
  AttRig r;
  r.observe(1, "chair", 3.0, 0.0);  // « inférée » (étiquette par défaut du producteur d'observations de test)
  Out<idl::Observation> cam{r.bus, r.clock, "perception/camera2", et::kObservations};
  idl::Observation o;
  o.track_id = 2;
  o.class_probs = {{"chair", 0.9F}};
  o.pose.position_m = {3, 1, 0};
  cam.send(o, r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  r.step();
  CHECK_EQ(r.at.entities().size(), std::size_t{2});
  CHECK_EQ(r.at.gate().stats().rejected(), std::uint64_t{0});
}
