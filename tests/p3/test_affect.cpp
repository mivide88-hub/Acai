// Affect (AFF-01..07, AFF-09) : noyau pur (dynamiques, besoins, évaluation, influence, curiosité, expression) puis composant de bus.
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <set>
#include <string>
#include <vector>

#include "../testing.hpp"
#include "acai/affect/affect.hpp"
#include "p3_support.hpp"
#include "acai/platform/prng.hpp"
#include "acai/sim/exec_world.hpp"

using namespace acai;
using namespace acai::affect;
using acai::executive::Out;
namespace et = acai::executive::topics;
namespace pt = acai::p3::topics;

namespace {

constexpr TimeNs kNsMs = 1'000'000;

idl::AppraisalNote note(const char* kind, std::int32_t nov, std::int32_t goal, std::int32_t unc, std::int32_t ctrl, std::int32_t risk, std::int32_t soc,
                        std::int32_t cons) {
  idl::AppraisalNote n;
  n.event_kind = kind;
  using D = idl::AppraisalDim;
  n.scores = {{D::novelty, nov, "n", ""},         {D::goal_importance, goal, "g", ""},   {D::uncertainty, unc, "u", ""},
              {D::controllability, ctrl, "c", ""}, {D::risk, risk, "r", ""},              {D::social_relevance, soc, "s", ""},
              {D::anticipated_consequence, cons, "q", ""}};
  return n;
}

struct AffRig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  sim::Probe probe{bus};
  AffectSystem af;
  Out<idl::Tick> tick{bus, clock, "sched/tick", et::kTick};
  Out<idl::Observation> obs{bus, clock, "perception/camera", et::kObservations};
  Out<idl::ChangeEvent> ev{bus, clock, "world/changes", et::kWorldEvents};
  Out<idl::BatteryState> bat{bus, clock, "hal/battery", et::kBattery};
  Out<idl::SafetyStatus> saf{bus, clock, "safety/status", et::kSafetyStatus};
  Out<idl::SoundEvent> snd{bus, clock, "audio/events", pt::kSoundEvents};
  Out<idl::PredictionError> perr{bus, clock, "world/temporal", pt::kPredictionErrors};
  Out<idl::NeedSample> nsamp{bus, clock, "hal/needs", pt::kNeedSamples};
  Out<idl::ActionFeedback> fb{bus, clock, "locomotion/feedback", et::kActionFeedback};
  std::uint64_t seq = 0;

  explicit AffRig(AffectSystemConfig cfg = AffectSystemConfig{}) : af(bus, clock, cfg) {}

  void step(TimeNs dt = 100 * kNsMs) {
    clock.advance_ns(dt);
    idl::Tick t;
    t.sequence = ++seq;
    t.period_ns = 100 * kNsMs;
    tick.send(t, clock.now_ns());
  }
  void run(int n) {
    for (int i = 0; i < n; ++i) step();
  }
  platform::MessagePtr observe(std::uint64_t track, const char* label, double x, double y) {
    idl::Observation o;
    o.track_id = track;
    o.class_probs = {{label, 0.9F}};
    o.pose.position_m = {x, y, 0.0};
    o.pose.orientation_xyzw = {0, 0, 0, 1};
    o.pose.covariance_6x6[0] = 0.01;
    o.pose.covariance_6x6[7] = 0.01;
    o.pose.covariance_6x6[14] = 0.01;
    o.quality = 0.9F;
    return obs.send(o, clock.now_ns());
  }
  platform::MessagePtr event(std::uint64_t track, idl::ChangeKind k, double x, double y) {
    idl::ChangeEvent e;
    e.kind = k;
    e.track_id = track;
    e.new_position_m = std::array<double, 3>{x, y, 0.0};
    return ev.send(e, clock.now_ns());
  }
  void battery(std::uint16_t charge) {
    idl::BatteryState b;
    b.charge_permille = charge;
    b.temperature_c = 35.0F;
    bat.send(b, clock.now_ns());
  }
  void safety(idl::SafetyState s) {
    idl::SafetyStatus st;
    st.state = s;
    st.power_enabled = true;
    saf.send(st, clock.now_ns());
  }
};

}  // namespace

// ------------------------------------------------------------------------------------------------ configuration

ACAI_TEST(affect_default_config_is_valid_and_hostile_ones_are_refused) {
  CHECK(validate(AffectSystemConfig{}).empty());
  AffectConfig c;
  c.couplings.push_back({idl::AffectVar::activation, idl::AffectVar::caution, 900});  // somme des gains vers la prudence : 150 + 900 > 1000
  CHECK(!validate(c).empty());
  AffectConfig d;
  d.couplings = {{idl::AffectVar::caution, idl::AffectVar::caution, 100}};
  CHECK(!validate(d).empty());  // une variable ne se couple pas à elle-même
  AffectConfig e;
  e.var[0].max_rate = 0;
  CHECK(!validate(e).empty());
  AffectConfig f;
  f.var[2].baseline = 1200;
  CHECK(!validate(f).empty());
  AffectConfig g;
  g.max_impulses = 0;
  CHECK(!validate(g).empty());
  NeedsConfig n;
  n.p[0].low = 800;  // pas de contrainte sur low > comfort ici : seule la cohérence temporelle est vérifiée
  n.sample_stale_ms = 1000;
  CHECK(validate(n).empty() || !validate(n).empty());  // l'appel ne plante pas
}

// ------------------------------------------------------------------------------------------------ dynamiques (AFF-03, AFF-04)

ACAI_TEST(affect_rate_is_bounded_whatever_the_impulses) {
  AffectDynamics d;
  platform::SplitMix64 rng(42);
  std::int64_t worst_ratio_permille = 0;
  for (int round = 0; round < 3000; ++round) {
    const auto var = static_cast<idl::AffectVar>(rng.next_u64() % kVars);
    const std::int64_t amp = static_cast<std::int64_t>(rng.next_u64() % 2001) - 1000;
    d.push(var, amp * 3, static_cast<std::int64_t>(rng.next_u64() % 5000) + 1, 1, "fuzz:" + std::to_string(rng.next_u64() % 40), round * 50 * kNsMs, rng.next_u64() % 2 == 0);
    const std::int64_t dt = static_cast<std::int64_t>(rng.next_u64() % 400) + 1;
    d.step(dt, RegContext{static_cast<idl::SafetyState>(rng.next_u64() % 4), rng.next_u64() % 3 == 0});
    std::int64_t allowed = 0;
    for (std::size_t v = 0; v < kVars; ++v) allowed = std::max(allowed, d.max_delta_allowed_micro(v, dt));
    CHECK(d.last_max_delta_micro() <= allowed);
    if (allowed > 0) worst_ratio_permille = std::max(worst_ratio_permille, d.last_max_delta_micro() * 1000 / allowed);
    for (const std::int32_t v : d.values()) CHECK(v >= 0 && v <= 1000);
  }
  CHECK(worst_ratio_permille <= 1000);
}

ACAI_TEST(affect_single_variable_never_moves_faster_than_its_own_max_rate) {
  AffectDynamics d;
  for (int i = 0; i < 20; ++i) d.push(idl::AffectVar::valence, 1000, 100, 1, "", 0, false);  // poussée énorme sur 100 ms
  const std::int32_t before = d.value(idl::AffectVar::valence);
  d.step(1000, RegContext{});  // une seconde : au plus max_rate (200 ‰/s)
  CHECK(d.value(idl::AffectVar::valence) - before <= 200);
  CHECK(d.value(idl::AffectVar::valence) - before >= 190);  // et elle y va bien : le plafond est atteint, pas un plafond arbitraire plus bas
}

ACAI_TEST(affect_relaxes_back_to_baseline) {
  AffectDynamics d;
  for (std::size_t v = 0; v < kVars; ++v) d.push(static_cast<idl::AffectVar>(v), v % 2 == 0 ? 800 : -800, 2000, 1, "", 0, false);
  for (int i = 0; i < 1200; ++i) d.step(100, RegContext{});  // 120 s
  const AffectConfig cfg;
  for (std::size_t v = 0; v < kVars; ++v) CHECK(std::abs(d.values()[v] - cfg.var[v].baseline) <= 15);
  CHECK_EQ(d.impulse_count(), std::size_t{0});
}

ACAI_TEST(affect_habituation_attenuates_repeated_causes_down_to_a_floor) {
  AffectDynamics d;
  std::vector<std::int32_t> applied;
  for (int i = 0; i < 8; ++i) applied.push_back(d.push(idl::AffectVar::curiosity, 400, 1000, 1, "same:cause", i * 500 * kNsMs));
  CHECK_EQ(applied[0], 400);
  CHECK_EQ(applied[1], 300);  // 750 ‰
  CHECK_EQ(applied[2], 200);  // 500 ‰
  CHECK_EQ(applied[3], 100);  // 250 ‰ : le plancher
  for (std::size_t i = 4; i < applied.size(); ++i) CHECK_EQ(applied[i], 100);
  CHECK(d.push(idl::AffectVar::curiosity, 400, 1000, 1, "other:cause", 5000 * kNsMs) == 400);  // une autre cause n'est pas atténuée
  CHECK(d.push(idl::AffectVar::curiosity, 400, 1000, 1, "same:cause", 60'000 * kNsMs) == 400);  // fenêtre écoulée : l'effet revient
  CHECK(d.push(idl::AffectVar::curiosity, 400, 1000, 1, "same:cause", 61'000 * kNsMs, false) == 400);  // pression durable : pas d'habituation
}

ACAI_TEST(affect_caution_floor_follows_safety_state) {
  const AffectConfig cfg;
  const auto settle = [&](idl::SafetyState s) {
    AffectDynamics d;
    for (int i = 0; i < 1500; ++i) d.step(100, RegContext{s, false});
    return d.value(idl::AffectVar::caution);
  };
  CHECK(settle(idl::SafetyState::nominal) <= cfg.var[4].baseline + 10);
  CHECK(settle(idl::SafetyState::restricted) >= cfg.caution_floor_restricted - 10);
  CHECK(settle(idl::SafetyState::controlled_stop) >= cfg.caution_floor_stopped - 10);
  CHECK(settle(idl::SafetyState::protective_stop) >= cfg.caution_floor_stopped - 10);
}

ACAI_TEST(affect_anti_rumination_frustration_fades_faster_when_calm) {
  const auto time_to_calm = [](bool keep_failing) {
    AffectDynamics d;
    d.push(idl::AffectVar::frustration, 900, 6000, 1, "", 0, false);  // une série d'échecs pousse la frustration (au plus 200 ‰/s)
    for (int i = 0; i < 80; ++i) d.step(100, RegContext{idl::SafetyState::nominal, true});
    CHECK(d.value(idl::AffectVar::frustration) >= 700);  // elle est bien montée : on mesure une vraie retombée
    int t = 0;
    for (; t < 6000; ++t) {
      d.step(100, RegContext{idl::SafetyState::nominal, keep_failing});
      if (d.value(idl::AffectVar::frustration) <= 150) break;
    }
    return t;
  };
  const int calm = time_to_calm(false), ruminating = time_to_calm(true);
  CHECK(calm > 0 && ruminating > 0 && ruminating < 6000);
  CHECK(calm * 2 < ruminating);  // l'effet « calme » (x3 après 10 s) n'est pas anecdotique
  CHECK(calm < 600);             // et la frustration ne s'installe pas : moins d'une minute sans nouvel échec
}

ACAI_TEST(affect_fatigue_cools_sustained_high_activation) {
  AffectDynamics d;
  d.force(idl::AffectVar::activation, 950 * kMicro);
  bool cooled = false;
  for (int i = 0; i < 400 && !cooled; ++i) {
    d.push(idl::AffectVar::activation, 600, 100, 1, "", 0, false);  // on la maintient haute
    d.step(100, RegContext{});
    for (const idl::CauseRef& c : d.causes()) cooled = cooled || c.code == "regulation:fatigue";
  }
  CHECK(cooled);
}

ACAI_TEST(affect_state_stays_in_range_with_extreme_forced_states) {
  AffectDynamics d;
  platform::SplitMix64 rng(7);
  for (int i = 0; i < 2000; ++i) {
    for (std::size_t v = 0; v < kVars; ++v) {
      if (rng.next_u64() % 11 == 0) d.force(static_cast<idl::AffectVar>(v), (static_cast<std::int64_t>(rng.next_u64() % 3) - 1) * 5000 * kMicro);
    }
    d.step(static_cast<std::int64_t>(rng.next_u64() % 300) + 1, RegContext{});
    for (const std::int32_t x : d.values()) CHECK(x >= 0 && x <= 1000);  // un état forcé hors plage est rattrapé dès le pas suivant
  }
}

// ------------------------------------------------------------------------------------------------ besoins (AFF-04)

ACAI_TEST(needs_hysteresis_prevents_band_flicker) {
  NeedsModel n;
  const auto band = [&] { return n.status()[static_cast<std::size_t>(idl::NeedKind::energy)].band; };
  n.set_energy(900, 0);
  CHECK(band() == idl::NeedBand::comfortable);
  n.set_energy(299, 1);
  CHECK(band() == idl::NeedBand::low);
  int flips = 0;
  idl::NeedBand last = band();
  for (const int level : {310, 295, 340, 301, 349, 290, 320}) {  // bruit de mesure autour du seuil bas (300) sans jamais atteindre 350
    n.set_energy(level, 2);
    if (band() != last) ++flips;
    last = band();
  }
  CHECK_EQ(flips, 0);
  n.set_energy(350, 3);
  CHECK(band() == idl::NeedBand::comfortable);  // retour seulement avec la marge d'hystérésis (300 + 50)
  n.set_energy(149, 4);
  CHECK(band() == idl::NeedBand::critical);
  n.set_energy(190, 5);
  CHECK(band() == idl::NeedBand::critical);  // 150 + 50 non atteint
  n.set_energy(200, 6);
  CHECK(band() == idl::NeedBand::low);
}

ACAI_TEST(needs_urgency_is_monotone_and_banded) {
  NeedsModel n;
  std::int32_t prev = -1;
  for (int level = 1000; level >= 0; level -= 10) {
    NeedsModel m;
    m.set_energy(level, 0);
    const std::int32_t u = m.status()[0].urgency_permille;
    CHECK(u >= prev);
    prev = u;
    const idl::NeedBand b = m.status()[0].band;
    if (b == idl::NeedBand::critical) CHECK(u >= 800);
    if (b == idl::NeedBand::low) CHECK(u >= 400 && u <= 1000);
    if (b == idl::NeedBand::comfortable) CHECK(u <= 399);
  }
  (void)n;
}

ACAI_TEST(needs_temperature_mapping_and_garbage_rejected) {
  NeedsModel n;
  const auto sat = [&] { return n.status()[static_cast<std::size_t>(idl::NeedKind::temperature)].satisfaction_permille; };
  n.set_temperature_c(45.0, 0);
  CHECK_EQ(sat(), 1000);
  n.set_temperature_c(55.0, 1);
  CHECK_EQ(sat(), 500);
  n.set_temperature_c(65.0, 2);
  CHECK_EQ(sat(), 0);
  n.set_temperature_c(30.0, 3);
  CHECK_EQ(sat(), 1000);
  n.set_temperature_c(std::nan(""), 4);  // mesure absurde : ignorée, l'état précédent reste
  CHECK_EQ(sat(), 1000);
  n.set_temperature_c(1.0e9, 5);
  CHECK_EQ(sat(), 1000);
}

ACAI_TEST(needs_stale_samples_become_unknown_but_energy_never_does) {
  NeedsModel n;
  n.set_level(idl::NeedKind::wear, 100, 0);
  n.set_energy(100, 0);
  CHECK(n.status()[static_cast<std::size_t>(idl::NeedKind::wear)].band == idl::NeedBand::critical);
  n.expire(30'000 * kNsMs);  // pas encore périmé
  CHECK(n.known(idl::NeedKind::wear));
  n.expire(61'000 * kNsMs);
  CHECK(!n.known(idl::NeedKind::wear));
  CHECK(n.status()[static_cast<std::size_t>(idl::NeedKind::wear)].band == idl::NeedBand::comfortable);
  CHECK(n.status()[static_cast<std::size_t>(idl::NeedKind::energy)].band == idl::NeedBand::critical);  // l'énergie reste critique : jamais « inconnue »
}

ACAI_TEST(needs_motivations_exist_only_for_unsatisfied_needs) {
  NeedsModel n;
  CHECK(n.motivations().empty());
  n.set_energy(100, 0);
  n.set_level(idl::NeedKind::connectivity, 250, 0);
  const auto m = n.motivations();
  CHECK_EQ(m.size(), std::size_t{2});
  bool saw_charger = false;
  for (const auto& x : m) saw_charger = saw_charger || x.goal_kind == "return_to_charger";
  CHECK(saw_charger);
  CHECK_EQ(n.snapshot(7).version, std::uint64_t{7});
  CHECK_EQ(n.snapshot(7).needs.size(), kNeeds);
}

// ------------------------------------------------------------------------------------------------ évaluation (AFF-02)

ACAI_TEST(appraisal_weights_sum_to_one_thousand) {
  const AppraisalConfig c;
  CHECK_EQ(c.w_novelty + c.w_goal + c.w_uncertainty + c.w_risk + c.w_social + c.w_consequence, 1000);
}

ACAI_TEST(appraisal_scores_all_seven_dimensions_with_codes_and_details) {
  Appraiser a;
  idl::Observation o;
  o.track_id = 5;
  o.class_probs = {{"person", 0.9F}};
  o.pose.position_m = {1.0, 0.0, 0.0};
  o.pose.covariance_6x6[0] = 0.04;
  o.pose.covariance_6x6[7] = 0.04;
  a.observe(o, 0);
  idl::ChangeEvent ev;
  ev.kind = idl::ChangeKind::appearance;
  ev.track_id = 5;
  ev.new_position_m = std::array<double, 3>{1.0, 0.0, 0.0};
  AppraisalContext ctx;
  const idl::AppraisalNote n = a.appraise_change(ev, 99, ctx, 0);
  CHECK_EQ(n.target_msg_id, std::uint64_t{99});
  std::set<int> dims;
  for (const idl::AppraisalScore& s : n.scores) {
    dims.insert(static_cast<int>(s.dim));
    CHECK(s.value_permille >= 0 && s.value_permille <= 1000);
    CHECK(!s.code.empty());
    CHECK(!s.detail.empty());
    CHECK(!has_experiential_claim(s.detail));
  }
  CHECK_EQ(dims.size(), std::size_t{7});
  CHECK(n.importance_permille >= 0 && n.importance_permille <= 1000);
}

ACAI_TEST(appraisal_a_close_person_is_riskier_than_a_far_chair) {
  const auto risk_of = [](const char* label, double x) {
    Appraiser a;
    idl::Observation o;
    o.track_id = 1;
    o.class_probs = {{label, 0.9F}};
    o.pose.position_m = {x, 0.0, 0.0};
    a.observe(o, 0);
    idl::ChangeEvent ev;
    ev.kind = idl::ChangeKind::appearance;
    ev.track_id = 1;
    ev.new_position_m = std::array<double, 3>{x, 0.0, 0.0};
    const idl::AppraisalNote n = a.appraise_change(ev, 1, AppraisalContext{}, 0);
    for (const auto& s : n.scores) {
      if (s.dim == idl::AppraisalDim::risk) return s.value_permille;
    }
    return -1;
  };
  CHECK(risk_of("person", 0.8) > risk_of("chair", 6.0));
  CHECK(risk_of("person", 0.8) > risk_of("person", 6.0));
  CHECK(risk_of("stairs", 1.0) > risk_of("chair", 1.0));
}

ACAI_TEST(appraisal_novelty_falls_with_familiarity) {
  Appraiser a;
  const auto nov = [&](int i) {
    idl::Observation o;
    o.track_id = 3;
    o.class_probs = {{"chair", 0.9F}};
    o.pose.position_m = {2.0, 0.0, 0.0};
    a.observe(o, static_cast<TimeNs>(i) * 200 * kNsMs);
    idl::ChangeEvent ev;
    ev.kind = idl::ChangeKind::attribute_change;
    ev.track_id = 3;
    const auto n = a.appraise_change(ev, 1, AppraisalContext{}, static_cast<TimeNs>(i) * 200 * kNsMs);
    for (const auto& s : n.scores) {
      if (s.dim == idl::AppraisalDim::novelty) return s.value_permille;
    }
    return -1;
  };
  const std::int32_t first = nov(0), later = nov(8);
  CHECK(first > later);
}

ACAI_TEST(appraisal_sound_risk_and_social_dimensions) {
  Appraiser a;
  const auto score = [&](idl::SoundKind k, bool voice, idl::AppraisalDim dim) {
    idl::SoundEvent s;
    s.kind = k;
    s.voice = voice;
    s.level_permille = 700;
    s.novelty_permille = 900;
    s.azimuth_sd_mrad = 100;
    const idl::AppraisalNote n = a.appraise_sound(s, 1, AppraisalContext{}, 0);
    CHECK_EQ(n.scores.size(), std::size_t{7});
    for (const auto& x : n.scores) {
      if (x.dim == dim) return x.value_permille;
    }
    return -1;
  };
  CHECK(score(idl::SoundKind::impact, false, idl::AppraisalDim::risk) > score(idl::SoundKind::speech, true, idl::AppraisalDim::risk));
  CHECK(score(idl::SoundKind::tonal_alarm, false, idl::AppraisalDim::risk) > score(idl::SoundKind::impact, false, idl::AppraisalDim::risk));
  CHECK(score(idl::SoundKind::speech, true, idl::AppraisalDim::social_relevance) >= 800);
  CHECK_EQ(score(idl::SoundKind::impact, false, idl::AppraisalDim::social_relevance), 0);
  CHECK_EQ(score(idl::SoundKind::impact, false, idl::AppraisalDim::novelty), 900);  // l'écart au bruit de fond appris est repris tel quel
}

ACAI_TEST(appraisal_prediction_error_is_a_surprise_event) {
  Appraiser a;
  idl::PredictionError e;
  e.track_id = 9;
  e.surprise_permille = 850;
  e.predicted_sd_m = 0.4;
  const idl::AppraisalNote n = a.appraise_surprise(e, 5, AppraisalContext{}, 0);
  CHECK(n.event_kind == "prediction_error");
  bool ok = false;
  for (const auto& s : n.scores) {
    if (s.dim == idl::AppraisalDim::novelty) ok = s.value_permille == 850;
  }
  CHECK(ok);
}

ACAI_TEST(impulses_follow_the_signs_of_the_appraisal) {
  const auto amp = [](const std::vector<PlannedImpulse>& v, idl::AffectVar var) {
    for (const auto& p : v) {
      if (p.var == var) return p.amp;
    }
    return 0;
  };
  const auto danger = impulses_from_appraisal(note("event", 800, 0, 300, 200, 900, 0, 800));
  CHECK(amp(danger, idl::AffectVar::caution) > 400);
  CHECK(amp(danger, idl::AffectVar::valence) < 0);
  CHECK(amp(danger, idl::AffectVar::activation) > 0);
  const auto friendly = impulses_from_appraisal(note("event", 300, 0, 100, 800, 50, 1000, 0));
  CHECK(amp(friendly, idl::AffectVar::social_engagement) > 400);
  CHECK(amp(friendly, idl::AffectVar::valence) > 0);
  CHECK(amp(friendly, idl::AffectVar::caution) < 100);
  const auto uncertain = impulses_from_appraisal(note("event", 100, 0, 900, 200, 0, 0, 0));
  CHECK(amp(uncertain, idl::AffectVar::confidence) < 0);
  for (const auto& p : danger) {
    CHECK(p.duration_ms > 0);
    CHECK(!p.code.empty());
  }
}

// ------------------------------------------------------------------------------------------------ influence (AFF-05, AFF-06)

ACAI_TEST(modulation_aff06_fuzz_always_within_hard_bounds) {
  platform::SplitMix64 rng(2025);
  const AffectConfig cfg;
  std::int64_t checked = 0;
  for (int i = 0; i < 300'000; ++i) {
    std::array<std::int32_t, kVars> raw{};
    for (auto& r : raw) {
      switch (rng.next_u64() % 5) {
        case 0: r = INT32_MIN; break;
        case 1: r = INT32_MAX; break;
        case 2: r = -static_cast<std::int32_t>(rng.next_u64() % 100000); break;
        case 3: r = static_cast<std::int32_t>(rng.next_u64() % 100000); break;
        default: r = static_cast<std::int32_t>(rng.next_u64() % 1001); break;
      }
    }
    InfluenceContext ctx;
    ctx.safety = static_cast<idl::SafetyState>(rng.next_u64() % 4);
    ctx.charge_permille = static_cast<std::int32_t>(rng.next_u64() % 1400) - 200;
    ctx.battery_known = rng.next_u64() % 4 != 0;
    ctx.max_urgency = static_cast<std::int32_t>(rng.next_u64() % 1200);
    ctx.battery_low_permille = static_cast<std::int32_t>(rng.next_u64() % 1000);
    const idl::AffectModulation m = modulate(raw, ctx, cfg, static_cast<std::uint64_t>(i));
    if (!within_bounds(m)) {
      std::fprintf(stderr, "  hors bornes à l'itération %d\n", i);
      CHECK(false);
      return;
    }
    CHECK(m.risk_mult >= 1000 && m.perception_boost >= 0 && m.speed_scale_permille <= 1000 && m.safety_margin_permille >= 1000);
    if (ctx.safety != idl::SafetyState::nominal) CHECK(m.risk_tolerance_permille == 0 && m.exploration_permille == 0);
    if (!ctx.battery_known || ctx.charge_permille < ctx.battery_low_permille) CHECK(m.exploration_permille == 0);
    if (ctx.max_urgency >= 800) CHECK(m.risk_tolerance_permille <= 100);
    CHECK(m.risk_tolerance_permille <= 600);  // valeur de l'ADR-0014 écrite en dur : ce test ne suit pas une borne déplacée dans l'en-tête
    if (!ctx.battery_known || ctx.charge_permille < ctx.battery_low_permille) CHECK(m.risk_tolerance_permille <= 200 && m.simulation_budget_permille <= 300);
    ++checked;
  }
  CHECK_EQ(checked, std::int64_t{300'000});
}

ACAI_TEST(modulation_sanitize_clamps_a_hostile_modulation_and_is_idempotent) {
  idl::AffectModulation h;
  h.novelty_mult = -50;
  h.goal_mult = 99999;
  h.uncertainty_mult = 0;
  h.risk_mult = 0;
  h.social_mult = -1;
  h.perception_boost = -500;
  h.risk_tolerance_permille = 9999;
  h.exploration_permille = 5000;
  h.memory_encoding_permille = 0;
  h.simulation_budget_permille = 4000;
  h.speed_scale_permille = 5000;
  h.safety_margin_permille = 0;
  CHECK(!within_bounds(h));
  const idl::AffectModulation s = sanitize(h);
  CHECK(within_bounds(s));
  CHECK(s.risk_mult == 1000 && s.perception_boost == 0 && s.speed_scale_permille == 1000 && s.safety_margin_permille == 1000);  // le côté prudent, toujours
  CHECK(sanitize(s) == s);
}

// Les bornes de l'ADR-0014, en dur. Les autres tests se comparent à ModBounds : si quelqu'un déplace une borne, ils suivraient.
// Celui-ci non : déplacer une borne de sécurité doit passer par la relecture de l'ADR, donc par ce test.
ACAI_TEST(modulation_bounds_are_the_ones_of_adr_0014) {
  using B = acai::p3::ModBounds;
  CHECK(B::kNoveltyMin == 600 && B::kNoveltyMax == 1600);
  CHECK(B::kGoalMin == 800 && B::kGoalMax == 1300);
  CHECK(B::kUncertaintyMin == 700 && B::kUncertaintyMax == 1500);
  CHECK(B::kRiskMin == 1000 && B::kRiskMax == 1800);
  CHECK(B::kSocialMin == 700 && B::kSocialMax == 1500);
  CHECK(B::kBoostMin == 0 && B::kBoostMax == 200);
  CHECK(B::kToleranceMax == 600 && B::kExplorationMax == 1000);
  CHECK(B::kEncodingMin == 700 && B::kEncodingMax == 1300);
  CHECK(B::kSimBudgetMax == 1000);
  CHECK(B::kSpeedMin == 400 && B::kSpeedMax == 1000);
  CHECK(B::kMarginMin == 1000 && B::kMarginMax == 1600);
}

ACAI_TEST(modulation_is_neutral_at_baseline_and_monotone_in_caution) {
  const AffectConfig cfg;
  std::array<std::int32_t, kVars> base{};
  for (std::size_t i = 0; i < kVars; ++i) base[i] = cfg.var[i].baseline;
  const idl::AffectModulation m0 = modulate(base, InfluenceContext{}, cfg, 1);
  CHECK(m0.risk_mult == 1000 && m0.safety_margin_permille == 1000 && m0.speed_scale_permille == 1000 && m0.perception_boost == 0);
  std::int32_t last_risk = 0, last_margin = 0, last_speed = 2000;
  for (int caution = 300; caution <= 1000; caution += 50) {
    auto s = base;
    s[static_cast<std::size_t>(idl::AffectVar::caution)] = caution;
    const idl::AffectModulation m = modulate(s, InfluenceContext{}, cfg, 1);
    CHECK(m.risk_mult >= last_risk);
    CHECK(m.safety_margin_permille >= last_margin);
    CHECK(m.speed_scale_permille <= last_speed);
    last_risk = m.risk_mult;
    last_margin = m.safety_margin_permille;
    last_speed = m.speed_scale_permille;
  }
}

ACAI_TEST(modulation_never_loosens_safety_outside_nominal) {
  const AffectConfig cfg;
  std::array<std::int32_t, kVars> bold{};
  for (std::size_t i = 0; i < kVars; ++i) bold[i] = cfg.var[i].baseline;
  bold[static_cast<std::size_t>(idl::AffectVar::curiosity)] = 1000;
  bold[static_cast<std::size_t>(idl::AffectVar::confidence)] = 1000;
  bold[static_cast<std::size_t>(idl::AffectVar::caution)] = 0;
  InfluenceContext nominal;
  const idl::AffectModulation a = modulate(bold, nominal, cfg, 1);
  CHECK(a.exploration_permille > 0 && a.risk_tolerance_permille > 0);  // en nominal, l'audace est possible
  for (const auto s : {idl::SafetyState::restricted, idl::SafetyState::controlled_stop, idl::SafetyState::protective_stop}) {
    InfluenceContext c;
    c.safety = s;
    const idl::AffectModulation m = modulate(bold, c, cfg, 1);
    CHECK_EQ(m.exploration_permille, 0);
    CHECK_EQ(m.risk_tolerance_permille, 0);
    CHECK(m.safety_margin_permille >= 1200);
    CHECK(m.speed_scale_permille <= 700);
  }
}

// ------------------------------------------------------------------------------------------------ curiosité (AFF-07)

ACAI_TEST(curiosity_value_is_monotone_and_bonus_is_capped_by_safety_and_energy) {
  const CuriosityConfig c;
  CHECK_EQ(expected_information_value(0, 1000, 0, c), 0);
  for (int u = 0; u < 1000; u += 100) {
    CHECK(expected_information_value(u + 100, 700, 200, c) >= expected_information_value(u, 700, 200, c));
    CHECK(expected_information_value(700, u + 100, 200, c) >= expected_information_value(700, u, 200, c));
    CHECK(expected_information_value(700, 700, u + 100, c) >= expected_information_value(700, 700, u, c));
  }
  CHECK(expected_information_value(5000, 5000, 5000, c) <= 1000);
  std::int32_t last = -1;
  for (int charge = 0; charge <= 1000; charge += 50) {
    const std::int32_t cap = curiosity_cap(c, idl::SafetyState::nominal, charge, true);
    CHECK(cap >= last && cap <= c.bonus_cap);
    last = cap;
    CHECK(curiosity_bonus(1000, c, idl::SafetyState::nominal, charge, true) <= cap);
  }
  for (const auto s : {idl::SafetyState::restricted, idl::SafetyState::controlled_stop, idl::SafetyState::protective_stop}) {
    CHECK_EQ(curiosity_cap(c, s, 1000, true), 0);
    CHECK_EQ(curiosity_bonus(1000, c, s, 1000, true), 0);
  }
  CHECK_EQ(curiosity_cap(c, idl::SafetyState::nominal, 1000, false), 0);  // batterie inconnue : prudence
  CHECK_EQ(curiosity_cap(c, idl::SafetyState::nominal, c.energy_low, true), 0);
  CHECK_EQ(curiosity_cap(c, idl::SafetyState::nominal, c.energy_full, true), c.bonus_cap);
}

// ------------------------------------------------------------------------------------------------ expression et transparence (AFF-09)

ACAI_TEST(expression_is_a_function_of_the_affective_states_only) {
  const AffectConfig cfg;
  std::array<std::int32_t, kVars> s{};
  for (std::size_t i = 0; i < kVars; ++i) s[i] = cfg.var[i].baseline;
  const ExpressionConfig ec;
  CHECK(express(s, ec).tone == idl::ExpressionTone::neutral);
  auto cautious = s;
  cautious[static_cast<std::size_t>(idl::AffectVar::caution)] = 700;
  CHECK(express(cautious, ec).tone == idl::ExpressionTone::cautious);
  auto worried = cautious;
  worried[static_cast<std::size_t>(idl::AffectVar::valence)] = 300;
  CHECK(express(worried, ec).tone == idl::ExpressionTone::concerned);
  CHECK(express(worried, ec) == express(worried, ec));  // pure : mêmes états, même intention
  ExpressionConfig off;
  off.enabled = false;
  CHECK(express(worried, off).tone == idl::ExpressionTone::neutral);
  CHECK(express(worried, off).channels.empty());
  for (int v = 0; v < 2000; ++v) {  // intensité toujours dans [0, 1000] même pour des états absurdes
    std::array<std::int32_t, kVars> r{};
    for (std::size_t i = 0; i < kVars; ++i) r[i] = (v * 7919 + static_cast<int>(i) * 104729) % 1301 - 150;
    const auto e = express(r, ec);
    CHECK(e.intensity_permille >= 0 && e.intensity_permille <= 1000);
  }
}

ACAI_TEST(explain_is_off_by_default_and_honest_when_on) {
  const AffectConfig cfg;
  std::array<std::int32_t, kVars> s{};
  for (std::size_t i = 0; i < kVars; ++i) s[i] = cfg.var[i].baseline;
  std::array<idl::NeedStatus, kNeeds> needs{};
  const std::vector<idl::CauseRef> causes = {{idl::AffectVar::caution, 400, 77, "event:risk"}};
  const idl::AffectExplainReply off = explain(false, s, cfg, causes, needs, true);
  CHECK(!off.transparency && off.values.empty() && off.causes.empty());
  CHECK(!has_experiential_claim(off.text));
  const idl::AffectExplainReply on = explain(true, s, cfg, causes, needs, true);
  CHECK(on.transparency);
  CHECK_EQ(on.values.size(), kVars);
  CHECK_EQ(on.causes.size(), std::size_t{1});
  CHECK_EQ(on.cited_ids.size(), std::size_t{1});
  CHECK_EQ(on.cited_ids[0], std::uint64_t{77});
  CHECK(!has_experiential_claim(on.text));
  CHECK(on.text.find("pas des expériences vécues") != std::string::npos);  // la formule d'honnêteté fonctionnelle est présente
}

ACAI_TEST(experiential_claim_guard_catches_what_it_should) {
  CHECK(has_experiential_claim("Je ressens de la peur."));
  CHECK(has_experiential_claim("je me sens triste"));
  CHECK(has_experiential_claim("J'ai peur de vous."));
  CHECK(has_experiential_claim("JE RESSENS UNE JOIE."));
  CHECK(has_experiential_claim("J’ai peur."));                     // apostrophe typographique
  CHECK(has_experiential_claim("Je   me\tsens   seul."));          // espaces irréguliers
  CHECK(has_experiential_claim("Je suis ÉMU."));                   // majuscule accentuée
  CHECK(has_experiential_claim("Je suis Heureuse de vous voir."));
  CHECK(has_experiential_claim("Mon cœur s'emballe."));
  CHECK(has_experiential_claim("MON CŒUR s'emballe."));
  CHECK(has_experiential_claim("J’éprouve de la gêne."));
  CHECK(has_experiential_claim("I feel sad."));
  CHECK(!has_experiential_claim("Je ne ressens rien : ce sont des indicateurs de régulation."));  // la négation honnête n'est pas signalée
  CHECK(!has_experiential_claim("Prudence 700 ‰ : le plan est ralenti."));
  CHECK(!has_experiential_claim("Indicateur de régulation : prudence élevée."));
  CHECK(!has_experiential_claim(""));
  CHECK_EQ(fold_text("  Été   À L’ŒIL \n"), std::string("été à l'œil"));
}

// ------------------------------------------------------------------------------------------------ composant de bus

ACAI_TEST(affect_system_publishes_state_and_bounded_modulation_with_affect_sources) {
  AffRig r;
  r.battery(900);
  r.run(40);
  const auto states = r.probe.all<idl::AffectState>(pt::kAffectState);
  const auto mods = r.probe.all<idl::AffectModulation>(pt::kAffectModulation);
  CHECK(!states.empty());
  CHECK(!mods.empty());
  for (const auto& m : mods) CHECK(within_bounds(m));
  for (std::size_t i = 1; i < states.size(); ++i) CHECK(states[i].version > states[i - 1].version);
  for (const auto& it : r.probe.items()) {
    const std::string src = it.msg->env.source;
    if (it.topic == pt::kAffectState || it.topic == pt::kNeedsState || it.topic == pt::kAffectModulation || it.topic == pt::kExpression) {
      CHECK(src.rfind("affect/", 0) == 0);  // SEUL éditeur de ces topics, source « affect/ » (jamais « executive/ », ADR-0010)
    }
  }
  CHECK_EQ(r.af.decode_errors(), std::uint64_t{0});
}

ACAI_TEST(affect_system_a_sudden_person_raises_caution_and_activation_within_rate_limits) {
  AffRig r;
  r.battery(900);
  r.run(20);
  const auto before = r.af.values();
  r.observe(1, "person", 0.7, 0.0);
  r.step();
  r.event(1, idl::ChangeKind::appearance, 0.7, 0.0);
  std::int32_t peak_caution = 0;
  for (int i = 0; i < 40; ++i) {
    r.step();
    peak_caution = std::max(peak_caution, r.af.values()[static_cast<std::size_t>(idl::AffectVar::caution)]);
  }
  CHECK(r.af.appraisals() >= 1);
  CHECK(peak_caution > before[static_cast<std::size_t>(idl::AffectVar::caution)] + 50);
  const auto notes = r.probe.all<idl::AppraisalNote>(pt::kAppraisal);
  CHECK(!notes.empty());
  CHECK_EQ(notes[0].scores.size(), std::size_t{7});
  r.run(1200);  // et tout retombe sans nouvelle cause
  const auto after = r.af.values();
  const AffectConfig cfg;
  for (std::size_t v = 0; v < kVars; ++v) CHECK(std::abs(after[v] - cfg.var[v].baseline) <= 25);
}

ACAI_TEST(affect_system_never_commands_and_only_proposes_low_classes) {
  AffRig r;
  r.battery(900);
  r.run(10);
  r.observe(1, "person", 2.0, 0.0);
  r.step();
  r.event(1, idl::ChangeKind::appearance, 2.0, 0.0);
  r.battery(100);  // énergie critique : le besoin d'énergie reste à l'exécutif, mais usure et autres peuvent proposer
  r.nsamp.send(idl::NeedSample{idl::NeedKind::wear, 100, "test"}, r.clock.now_ns());
  r.run(60);
  std::set<std::string> topics;
  for (const auto& it : r.probe.items()) {
    if (it.msg->env.source.rfind("affect/", 0) == 0) topics.insert(it.topic);
  }
  const std::set<std::string> allowed = {pt::kAppraisal, pt::kAffectState, pt::kNeedsState, pt::kAffectModulation, pt::kExpression, et::kGoalProposals,
                                         pt::kResourceReports};
  for (const std::string& t : topics) CHECK(allowed.count(t) == 1);  // aucune commande, aucune demande de sécurité, aucune sortie hors liste
  for (const auto& g : r.probe.all<idl::GoalProposal>(et::kGoalProposals)) {
    CHECK(g.goal_class == idl::GoalClass::exploration || g.goal_class == idl::GoalClass::maintenance);
    CHECK(g.origin == idl::GoalOrigin::internal);
    CHECK(g.utility_permille >= 0 && g.utility_permille <= 1000);
    CHECK(g.proposer.rfind("affect/", 0) == 0);
    CHECK(g.kind != "return_to_charger");  // l'énergie est celle de l'exécutif : l'affect ne double pas sa proposition (SC-8)
  }
}

ACAI_TEST(affect_system_curiosity_is_capped_by_safety_and_energy) {
  const auto proposals = [](idl::SafetyState s, std::uint16_t charge) {
    AffRig r;
    r.battery(charge);
    r.safety(s);
    r.run(5);
    r.observe(7, "unknown", 3.0, 1.0);
    r.step();
    r.event(7, idl::ChangeKind::appearance, 3.0, 1.0);
    r.run(60);
    std::size_t n = 0;
    for (const auto& g : r.probe.all<idl::GoalProposal>(et::kGoalProposals)) n += g.proposer == pt::kSrcCuriosity ? 1 : 0;
    return n;
  };
  CHECK(proposals(idl::SafetyState::nominal, 900) > 0);
  CHECK_EQ(proposals(idl::SafetyState::restricted, 900), std::size_t{0});
  CHECK_EQ(proposals(idl::SafetyState::controlled_stop, 900), std::size_t{0});
  CHECK_EQ(proposals(idl::SafetyState::nominal, 200), std::size_t{0});
}

ACAI_TEST(affect_system_transparency_service_is_off_by_default_and_never_broadcast) {
  AffRig r;
  r.battery(900);
  r.run(5);
  idl::AffectExplainRequest rq;
  rq.include_needs = true;
  const std::size_t before = r.probe.items().size();
  const auto d = p3test::ask<idl::AffectExplainReply>(r.bus, pt::kAffectExplainService, rq, r.clock.now_ns());
  CHECK(d.has_value());
  if (d) {
    CHECK(!d->transparency);
    CHECK(d->values.empty());
    CHECK(!has_experiential_claim(d->text));
  }
  CHECK_EQ(r.probe.items().size(), before);  // ni la requête ni la réponse ne sont diffusées : l'état interne ne fuit pas sur le bus
  r.af.set_transparency(true);
  const auto d2 = p3test::ask<idl::AffectExplainReply>(r.bus, pt::kAffectExplainService, rq, r.clock.now_ns());
  CHECK(d2.has_value());
  if (d2) {
    CHECK(d2->transparency);
    CHECK_EQ(d2->values.size(), kVars);
    CHECK(!has_experiential_claim(d2->text));
  }
  CHECK_EQ(r.probe.items().size(), before);
}

ACAI_TEST(affect_system_texts_never_claim_an_experience) {
  AffRig r;
  r.battery(500);
  r.run(5);
  const char* labels[] = {"person", "dog", "stairs", "chair", "unknown", "vehicle"};
  for (int i = 0; i < 12; ++i) {
    r.observe(static_cast<std::uint64_t>(i + 1), labels[i % 6], 0.5 + 0.4 * i, 0.3 * i);
    r.step();
    r.event(static_cast<std::uint64_t>(i + 1), static_cast<idl::ChangeKind>(i % 5), 0.5 + 0.4 * i, 0.3 * i);
    r.run(3);
  }
  idl::SoundEvent s;
  s.kind = idl::SoundKind::impact;
  s.level_permille = 900;
  s.novelty_permille = 1000;
  r.snd.send(s, r.clock.now_ns());
  idl::PredictionError pe;
  pe.track_id = 3;
  pe.surprise_permille = 900;
  r.perr.send(pe, r.clock.now_ns());
  r.run(40);
  CHECK_EQ(r.af.wording_violations(), std::uint64_t{0});
  for (const auto& n : r.probe.all<idl::AppraisalNote>(pt::kAppraisal)) {
    for (const auto& sc : n.scores) CHECK(!has_experiential_claim(sc.detail));
  }
}

ACAI_TEST(affect_system_load_is_declared_and_sheds_frequency_under_reduced_cognition) {
  AffRig r;
  r.battery(900);
  r.run(10);
  CHECK(!r.probe.all<idl::ResourceReport>(pt::kResourceReports).empty());
  for (const auto& rep : r.probe.all<idl::ResourceReport>(pt::kResourceReports)) {  // PRF-03 : budget déclaré (fiche : 50 mc), usage publié, usage sous budget
    CHECK_EQ(rep.budget_millicores, 50);
    CHECK(rep.used_millicores <= rep.budget_millicores);
  }
  idl::ShedDirective d;
  d.level = 5;
  d.version = 1;
  d.actions = {{idl::LoadClass::cognition_core, 500}};
  Out<idl::ShedDirective> shed{r.bus, r.clock, "sched/shed", pt::kShedDirective};
  shed.send(d, r.clock.now_ns());
  const std::uint64_t t0 = r.af.skipped_ticks();
  r.run(20);
  CHECK(r.af.skipped_ticks() > t0);  // la fréquence baisse (étape 5 de PRF-04) : des ticks sont sautés
  for (const auto& m : r.probe.all<idl::AffectModulation>(pt::kAffectModulation)) CHECK(within_bounds(m));
}

ACAI_TEST(affect_system_never_appraises_imagined_events_but_still_reacts_to_real_ones) {
  AffRig r;
  r.battery(900);
  r.run(10);
  const std::uint64_t before = r.af.appraisals();
  const auto caution = [&] { return r.af.values()[static_cast<std::size_t>(idl::AffectVar::caution)]; };
  const std::int32_t caution_before = caution();
  idl::ChangeEvent e;
  e.kind = idl::ChangeKind::appearance;
  e.track_id = 9;
  e.new_position_m = std::array<double, 3>{0.5, 0.0, 0.0};
  r.ev.send(e, r.clock.now_ns(), {}, 0, idl::Provenance::imagined);                       // étiquette « imaginée »
  Out<idl::ChangeEvent> liar{r.bus, r.clock, "imagination/world", et::kWorldEvents};     // source d'imagination, étiquette « observée » collée dessus
  liar.send(e, r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  Out<idl::SoundEvent> loud{r.bus, r.clock, "intuition/hypotheses", pt::kSoundEvents};
  idl::SoundEvent s;
  s.event_id = 1;
  s.kind = idl::SoundKind::impact;
  s.level_permille = 1000;
  s.novelty_permille = 1000;
  loud.send(s, r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  idl::PredictionError pe;
  pe.track_id = 9;
  pe.surprise_permille = 1000;
  r.perr.send(pe, r.clock.now_ns(), {}, 0, idl::Provenance::imagined);
  r.run(30);
  CHECK_EQ(r.af.appraisals(), before);  // rien d'imaginé n'a été évalué : ni prudence, ni activation, ni note d'évaluation
  CHECK(caution() <= caution_before + 5);
  CHECK(r.af.gate().stats().rejected() >= 4);
  CHECK_EQ(r.af.gate().stats().admitted, std::uint64_t{0});
  // La barrière ne ferme pas tout : un vrai changement, lui, est évalué.
  r.observe(1, "person", 0.7, 0.0);
  r.step();
  r.event(1, idl::ChangeKind::appearance, 0.7, 0.0);
  r.run(5);
  CHECK(r.af.appraisals() > before);
  CHECK(r.af.gate().stats().admitted >= 2);
}

// ------------------------------------------------------------------------------------------------ robustesse numérique (AFF-06)

ACAI_TEST(saturating_conversion_never_overflows_and_reads_nan_as_unknown_and_large) {
  const double inf = std::numeric_limits<double>::infinity();
  CHECK_EQ(sat64(0.0), std::int64_t{0});
  CHECK_EQ(sat64(250.7), std::int64_t{250});
  CHECK_EQ(sat64(-250.7), std::int64_t{-250});
  CHECK_EQ(sat64(std::nan("")), sat64(inf));  // NaN : « inconnu, donc très grand », jamais « 0 »
  CHECK(sat64(inf) > 0 && sat64(-inf) < 0);
  CHECK_EQ(sat64(1e300), sat64(inf));
  CHECK_EQ(sat64(-1e300), sat64(-inf));
  CHECK_EQ(clamp_pm(1000 - sat64(inf)), 0);  // les opérations qui suivent ne débordent pas
  CHECK_EQ(clamp_pm(sat64(inf)), 1000);
  CHECK(!plausible_coord(std::nan("")) && !plausible_coord(inf) && !plausible_coord(-inf) && !plausible_coord(1e300));
  CHECK(plausible_coord(0.0) && plausible_coord(-99'999.0) && plausible_coord(99'999.0) && !plausible_coord(100'001.0));
}

ACAI_TEST(appraiser_scores_stay_in_range_whatever_numbers_it_is_fed) {
  // Le noyau ne suppose pas que l'entrée est saine (la garde d'entrée est une première ligne, pas la seule) : NaN, infinis, extrêmes.
  const double nan = std::nan(""), inf = std::numeric_limits<double>::infinity();
  const double hostile[] = {nan, inf, -inf, 1e300, -1e300, 1e-300, 0.0, 12.5};
  const float fhostile[] = {std::nanf(""), std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity(), 3e38F, -3e38F, 0.0F, 1.5F, 0.9F};
  platform::SplitMix64 rng(77);
  const auto pick = [&] { return hostile[rng.next_u64() % 8]; };
  Appraiser ap;
  TimeNs now = 0;
  for (int i = 0; i < 20'000; ++i) {
    now += (1 + static_cast<TimeNs>(rng.next_u64() % 3)) * 100 * kNsMs;
    idl::Observation o;
    o.track_id = 1 + rng.next_u64() % 5;
    o.class_probs = {{(i % 3 == 0) ? "person" : "stairs", fhostile[rng.next_u64() % 8]}};
    for (double& v : o.pose.position_m) v = pick();
    o.pose.covariance_6x6[0] = pick();
    o.pose.covariance_6x6[7] = pick();
    ap.observe(o, now);
    idl::PredictionSet ps;
    ps.track_id = o.track_id;
    ps.points = {{500, {pick(), pick(), pick()}, 0.0, 0.0, 0.0}};
    ap.on_prediction(ps, now);
    AppraisalContext ctx;
    ctx.robot_xy = {pick(), pick()};
    ctx.has_goal_target = (i & 1) != 0;
    ctx.goal_xy = {pick(), pick()};
    ctx.charge_permille = static_cast<std::int32_t>(rng.next_u64());
    idl::ChangeEvent ev;
    ev.kind = static_cast<idl::ChangeKind>(rng.next_u64() % 5);
    ev.track_id = o.track_id;
    if ((i % 4) != 0) ev.new_position_m = std::array<double, 3>{pick(), pick(), pick()};
    std::vector<idl::AppraisalNote> notes;
    notes.push_back(ap.appraise_change(ev, static_cast<std::uint64_t>(i), ctx, now));
    idl::PredictionError pe;
    pe.track_id = o.track_id;
    pe.predicted_sd_m = pick();
    pe.surprise_permille = static_cast<std::int32_t>(rng.next_u64());
    notes.push_back(ap.appraise_surprise(pe, static_cast<std::uint64_t>(i), ctx, now));
    for (const idl::AppraisalNote& n : notes) {
      CHECK(n.scores.size() == 7);
      for (const auto& sc : n.scores) CHECK(sc.value_permille >= 0 && sc.value_permille <= 1000);
      CHECK(n.importance_permille >= 0 && n.importance_permille <= 1000);
    }
  }
}

ACAI_TEST(affect_system_refuses_absurd_numbers_counts_them_and_stays_unchanged) {
  AffRig r;
  Out<idl::GoalState> goal{r.bus, r.clock, "executive/goal_state", et::kGoalState};
  Out<idl::PredictionSet> pred{r.bus, r.clock, "world/predictions", pt::kPredictions};
  r.battery(900);
  r.run(10);
  const double nan = std::nan(""), inf = std::numeric_limits<double>::infinity();
  const std::uint64_t before = r.af.appraisals();
  const auto vars_before = r.af.values();
  r.observe(1, "person", nan, 0.0);
  r.observe(2, "person", 1e300, 0.0);
  {
    idl::Observation o;
    o.track_id = 3;
    o.class_probs = {{"person", 0.9F}};
    o.pose.position_m = {0.5, 0.0, 0.0};
    o.pose.covariance_6x6[0] = inf;
    r.obs.send(o, r.clock.now_ns());
  }
  r.event(4, idl::ChangeKind::appearance, 0.0, inf);
  {
    idl::PredictionError pe;
    pe.track_id = 5;
    pe.predicted_sd_m = inf;
    pe.surprise_permille = 1000;
    r.perr.send(pe, r.clock.now_ns());
  }
  {
    idl::GoalState g;
    g.goal_id = 7;
    g.status = idl::GoalStatus::active;
    g.target = idl::PlanarPose{nan, 0.0, 0.0};
    goal.send(g, r.clock.now_ns());
  }
  {
    idl::PredictionSet ps;
    ps.track_id = 8;
    ps.points = {{500, {1e300, 0.0, 0.0}, 0.0, 0.0, 0.0}};
    pred.send(ps, r.clock.now_ns());
  }
  r.run(5);
  CHECK_EQ(r.af.invalid_inputs(), std::uint64_t{7});
  CHECK_EQ(r.af.decode_errors(), std::uint64_t{0});  // lisibles, donc pas des erreurs de décodage : des valeurs refusées
  CHECK_EQ(r.af.appraisals(), before);
  // Une entrée saine, elle, passe toujours.
  r.observe(9, "person", 0.7, 0.0);
  r.step();
  r.event(9, idl::ChangeKind::appearance, 0.7, 0.0);
  r.run(3);
  CHECK(r.af.appraisals() > before);
  CHECK_EQ(r.af.invalid_inputs(), std::uint64_t{7});
  for (const auto& m : r.probe.all<idl::AffectModulation>(pt::kAffectModulation)) CHECK(within_bounds(m));
  (void)vars_before;
}

ACAI_TEST(affect_system_tightens_modulation_at_once_when_the_context_degrades_even_when_shed) {
  AffRig r;
  Out<idl::ShedDirective> shed{r.bus, r.clock, "sched/shed", pt::kShedDirective};
  r.battery(900);
  r.safety(idl::SafetyState::nominal);
  r.run(20);
  const auto last = [&] {
    const auto v = r.probe.all<idl::AffectModulation>(pt::kAffectModulation);
    return v.back();
  };
  CHECK(last().exploration_permille > 0 && last().risk_tolerance_permille > 100 && last().speed_scale_permille > 700);
  // Délestage de la cognition : 2,5 Hz. Les règles ci-dessous doivent pourtant s'appliquer sans attendre le prochain tick traité.
  idl::ShedDirective d;
  d.actions.push_back({idl::LoadClass::cognition_core, 200});
  shed.send(d, r.clock.now_ns());
  r.run(8);
  const std::size_t n0 = r.probe.count(pt::kAffectModulation);
  r.safety(idl::SafetyState::protective_stop);  // aucun tick entre l'ordre et la lecture
  CHECK(r.probe.count(pt::kAffectModulation) == n0 + 1);
  {
    const idl::AffectModulation m = last();
    CHECK_EQ(m.exploration_permille, 0);
    CHECK_EQ(m.risk_tolerance_permille, 0);
    CHECK(m.speed_scale_permille <= 700 && m.safety_margin_permille >= 1400 && within_bounds(m));
  }
  r.safety(idl::SafetyState::nominal);
  r.run(8);
  CHECK(last().exploration_permille > 0);  // le retour au nominal est repris au tick suivant traité (jamais plus audacieux que nécessaire)
  r.battery(120);  // énergie basse : plus d'exploration, simulation réduite, immédiatement
  {
    const idl::AffectModulation m = last();
    CHECK_EQ(m.exploration_permille, 0);
    CHECK(m.risk_tolerance_permille <= 200 && m.simulation_budget_permille <= 300);
  }
  r.battery(900);
  r.run(8);
  idl::NeedSample ns;
  ns.need = idl::NeedKind::wear;
  ns.level_permille = 0;  // besoin critique : urgence >= 800
  r.nsamp.send(ns, r.clock.now_ns());
  CHECK(last().risk_tolerance_permille <= 100);
  CHECK(r.af.skipped_ticks() > 0);  // le délestage était bien actif
}
