// Attention (ATT-01..04, PER-08) et modèle de soi (SOI-01, SOI-02).
#include <algorithm>
#include <string>
#include <vector>

#include "../testing.hpp"
#include "acai/attention/attention.hpp"
#include "acai/platform/prng.hpp"
#include "acai/self/self_model.hpp"
#include "acai/sim/g2_scenarios.hpp"

using namespace acai;
using namespace acai::executive;

namespace {

struct AttRig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  sim::Probe probe{bus};
  attention::AttentionManager at;
  Out<idl::Tick> tick{bus, clock, "sched/tick", topics::kTick};
  Out<idl::Observation> obs{bus, clock, "sim/camera", topics::kObservations};
  Out<idl::ChangeEvent> ev{bus, clock, "sim/world", topics::kWorldEvents};
  Out<idl::GoalState> goal{bus, clock, "executive/goals", topics::kGoalState};
  std::uint64_t seq = 0;

  explicit AttRig(attention::AttentionConfig cfg = attention::AttentionConfig{}) : at(bus, clock, cfg) {}

  void step(TimeNs dt = 100 * kMs) {
    clock.advance_ns(dt);
    idl::Tick t;
    t.sequence = ++seq;
    t.period_ns = 100 * kMs;
    tick.send(t, clock.now_ns());
  }
  void run(int n) {
    for (int i = 0; i < n; ++i) step();
  }
  platform::MessagePtr observe(std::uint64_t track, const char* label, double x, double y, double sd = 0.05, float q = 0.9F) {
    idl::Observation o;
    o.track_id = track;
    o.class_probs = {{label, 0.9F}};
    o.pose.position_m = {x, y, 0.0};
    o.pose.orientation_xyzw = {0, 0, 0, 1};
    o.pose.covariance_6x6[0] = sd * sd;
    o.pose.covariance_6x6[7] = sd * sd;
    o.pose.covariance_6x6[14] = sd * sd;
    o.quality = q;
    return obs.send(o, clock.now_ns());
  }
  platform::MessagePtr event(std::uint64_t track, idl::ChangeKind k, double x, double y) {
    idl::ChangeEvent e;
    e.kind = k;
    e.track_id = track;
    e.new_position_m = std::array<double, 3>{x, y, 0.0};
    return ev.send(e, clock.now_ns());
  }
  void active_goal(double x, double y, idl::GoalClass cls = idl::GoalClass::human_request) {
    idl::GoalState g;
    g.goal_id = 1;
    g.goal_class = cls;
    g.kind = "goto";
    g.status = idl::GoalStatus::active;
    g.target = idl::PlanarPose{x, y, 0.0};
    goal.send(g, clock.now_ns());
  }
};

}  // namespace

ACAI_TEST(attention_ranks_a_close_person_above_a_far_chair) {
  AttRig r;
  r.observe(1, "person", 1.0, 0.0);
  r.observe(2, "chair", 6.0, 0.0);
  r.step();
  CHECK(r.at.saliency_of(1) > r.at.saliency_of(2));
  CHECK(r.at.saliency_of(1) > 400);
  CHECK(!r.at.focus().empty() && r.at.focus().front().track_id == 1);
  CHECK_EQ(r.at.saliency_of(999), 0);
}

ACAI_TEST(attention_uses_goal_relevance_uncertainty_and_novelty) {
  AttRig r;
  r.active_goal(5.0, 5.0);
  r.observe(1, "obstacle", 5.0, 5.0, 0.05);   // sur le but
  r.observe(2, "obstacle", -5.0, -5.0, 0.05);  // loin du but, même nature
  r.step();
  CHECK(r.at.saliency_of(1) > r.at.saliency_of(2));
  AttRig u;
  u.observe(1, "obstacle", 3.0, 0.0, 0.5);   // très incertain : information à gagner
  u.observe(2, "obstacle", 3.0, 0.0, 0.01);  // bien connu
  u.step();
  CHECK(u.at.saliency_of(1) > u.at.saliency_of(2));
  AttRig n;  // la nouveauté s'érode avec les observations répétées
  n.observe(1, "obstacle", 3.0, 3.0);
  n.step();
  const std::int32_t fresh = n.at.saliency_of(1);
  for (int i = 0; i < 12; ++i) n.observe(1, "obstacle", 3.0, 3.0);
  n.step();
  CHECK(n.at.saliency_of(1) < fresh);
  AttRig e;  // la mémoire (P1) peut fournir la nouveauté : un objet familier est peu saillant
  e.at.set_novelty_source([](std::uint64_t, const std::string&) { return 0; });
  e.observe(1, "obstacle", 3.0, 3.0);
  e.step();
  CHECK(e.at.saliency_of(1) < fresh);
}

ACAI_TEST(focus_is_bounded_and_protected_by_hysteresis) {
  attention::AttentionConfig cfg;
  cfg.focus_size = 2;
  cfg.min_dwell_ms = 2000;
  cfg.enter_margin = 100;
  cfg.exit_threshold = 150;
  attention::FocusManager f(cfg);
  using Ranked = std::vector<std::pair<std::uint64_t, std::int32_t>>;
  CHECK(f.update(Ranked{{1, 800}, {2, 700}, {3, 600}}, 0));
  CHECK_EQ(f.members().size(), std::size_t{2});  // taille bornée
  CHECK(f.contains(1) && f.contains(2) && !f.contains(3));
  CHECK(!f.update(Ranked{{3, 780}, {1, 770}, {2, 700}}, 2500 * kMs));  // 780 < 700 + marge 100 : pas de remplacement
  CHECK(!f.update(Ranked{{3, 900}, {1, 800}, {2, 700}}, 1000 * kMs));  // assez fort mais durée minimale non atteinte
  CHECK(f.update(Ranked{{3, 900}, {1, 800}, {2, 700}}, 2500 * kMs));   // marge et durée : 3 remplace le plus faible
  CHECK(f.contains(3) && f.contains(1) && !f.contains(2));
  CHECK(f.update(Ranked{{2, 400}, {3, 900}, {1, 100}}, 6000 * kMs));   // 1 tombe sous le seuil de sortie
  CHECK(!f.contains(1) && f.contains(2) && f.contains(3));
  CHECK(f.update(Ranked{{3, 900}}, 7000 * kMs));  // une entité oubliée disparaît du focus
  CHECK(!f.contains(2));
  CHECK_EQ(f.members().size(), std::size_t{1});
}

ACAI_TEST(budget_always_sums_to_1000_and_keeps_the_perception_floor) {
  const attention::AttentionConfig cfg;
  platform::SplitMix64 rng(321);
  for (int i = 0; i < 4000; ++i) {
    attention::Modulation m;
    m.novelty = static_cast<std::int32_t>(rng.range(-500, 5000));
    m.goal = static_cast<std::int32_t>(rng.range(-500, 5000));
    m.risk = static_cast<std::int32_t>(rng.range(-500, 5000));
    m.perception_boost = static_cast<std::int32_t>(rng.range(-2000, 2000));
    const auto risk = static_cast<std::int32_t>(rng.range(0, 1000));
    const auto unc = static_cast<std::int32_t>(rng.range(0, 1000));
    const auto sal = static_cast<std::int32_t>(rng.range(0, 1000));
    const attention::Budget b = attention::allocate_budget(cfg, risk, unc, sal, m);
    CHECK_EQ(b.sum(), 1000);                                   // jamais plus que le budget (AFF-06)
    CHECK(b.perception >= cfg.perception_floor_permille);      // jamais sous la perception minimale de sécurité (PER-08)
    CHECK(b.memory >= cfg.memory_floor_permille);
    CHECK(b.simulation >= cfg.simulation_floor_permille);
    CHECK(attention::allocate_budget(cfg, risk, unc, sal, m).perception == b.perception);  // déterministe
  }
  const attention::Modulation wild = attention::clamp_modulation({-9, 99999, 0, 77777, 5, -99999});
  CHECK(wild.novelty == 250 && wild.goal == 2000 && wild.risk == 2000 && wild.perception_boost == -300);
  const attention::Budget risky = attention::allocate_budget(cfg, 1000, 0, 1000, {});
  const attention::Budget calm = attention::allocate_budget(cfg, 0, 0, 0, {});
  CHECK(risky.perception > calm.perception);  // plus de risque : plus de perception ; calme : plus de simulation
  CHECK(calm.simulation > risky.simulation);
}

ACAI_TEST(importance_is_an_annotation_computed_by_attention) {
  AttRig r;
  r.observe(1, "person", 1.0, 0.0);
  const platform::MessagePtr appear = r.event(1, idl::ChangeKind::appearance, 1.0, 0.0);
  r.observe(2, "obstacle", 8.0, 8.0);
  const platform::MessagePtr attr = r.event(2, idl::ChangeKind::attribute_change, 8.0, 8.0);
  const auto notes = sim::seen<idl::ImportanceNote>(r.probe, topics::kImportance);
  CHECK_EQ(notes.size(), std::size_t{2});
  if (notes.size() != 2) return;
  CHECK_EQ(notes[0].value.target_msg_id, appear->env.msg_id);
  CHECK_EQ(notes[1].value.target_msg_id, attr->env.msg_id);
  CHECK(std::find(notes[0].msg->env.cause_ids.begin(), notes[0].msg->env.cause_ids.end(), appear->env.msg_id) != notes[0].msg->env.cause_ids.end());
  CHECK(notes[0].value.importance_permille > notes[1].value.importance_permille);  // un humain proche qui apparaît compte plus
  for (const auto& n : notes) {
    CHECK(n.value.importance_permille >= 0 && n.value.importance_permille <= 1000);
    CHECK_EQ(n.value.components.size(), std::size_t{3});
    CHECK(n.msg->env.source.rfind("attention/", 0) == 0);  // l'annotation vient de l'attention, pas du producteur
  }
  CHECK_EQ(r.at.importance_notes(), std::uint64_t{2});
}

ACAI_TEST(attention_requests_never_go_below_the_perception_floor) {
  AttRig r;
  r.observe(1, "person", 1.0, 0.0, 0.3);
  r.observe(2, "dog", 2.0, 1.0, 0.1);
  r.observe(3, "obstacle", 4.0, 0.0, 0.02);
  r.run(30);
  const auto reqs = sim::seen<idl::AttentionRequest>(r.probe, topics::kAttentionRequests);
  CHECK(!reqs.empty());
  for (const auto& q : reqs) {
    CHECK(q.value.min_rate_hz >= 10.0F && q.value.min_rate_hz <= 30.0F);
    CHECK(q.value.resolution_scale >= 1.0F && q.value.resolution_scale <= 2.0F);
    CHECK(q.value.radius_m >= 0.5F);
    CHECK(q.value.center_m.has_value());
  }
  const auto foci = sim::seen<idl::AttentionFocus>(r.probe, topics::kAttentionFocus);
  CHECK(!foci.empty());
  for (const auto& f : foci) {
    CHECK(f.value.focus.size() <= 3);
    std::int32_t sum = 0;
    for (const auto& b : f.value.budget) sum += b.share_permille;
    CHECK_EQ(sum, 1000);
  }
  for (std::size_t i = 1; i < foci.size(); ++i) CHECK(foci[i].value.version > foci[i - 1].value.version);
}

ACAI_TEST(attention_forgets_stale_entities_and_bounds_its_memory) {
  AttRig r;
  r.observe(1, "obstacle", 1.0, 1.0);
  r.step();
  CHECK(r.at.saliency_of(1) > 0);
  r.run(105);  // 10,5 s sans revoir l'entité
  CHECK(r.at.entities().find(1) == r.at.entities().end());
  for (std::uint64_t t = 1; t <= 400; ++t) r.observe(1000 + t, "obstacle", static_cast<double>(t % 7), 0.0);
  CHECK(r.at.entities().size() <= 256);
  r.bus.publish(topics::kObservations, std::make_shared<platform::Message>());  // message vide : compté, sans plantage
  CHECK(r.at.decode_errors() >= 1);
}

ACAI_TEST(attention_is_deterministic_and_never_publishes_commands) {
  const auto run = [] {
    AttRig r;
    platform::SplitMix64 rng(9);
    std::vector<std::vector<std::uint8_t>> out;
    for (int i = 0; i < 200; ++i) {
      r.observe(static_cast<std::uint64_t>(rng.range(1, 6)), rng.range(0, 1) != 0 ? "person" : "obstacle", static_cast<double>(rng.range(-5, 5)),
                static_cast<double>(rng.range(-5, 5)), 0.05 * static_cast<double>(rng.range(1, 8)));
      if (i % 7 == 0) r.event(static_cast<std::uint64_t>(rng.range(1, 6)), idl::ChangeKind::displacement, 1.0, 1.0);
      r.step();
    }
    for (const auto& it : r.probe.items()) {
      if (it.msg->env.source.rfind("attention/", 0) == 0) out.push_back(it.msg->payload);
      CHECK(it.topic != topics::kActionRequests && it.topic != topics::kLocoCommands);  // EXE-09
    }
    return out;
  };
  const auto a = run();
  CHECK(!a.empty());
  CHECK(a == run());
}

// ------------------------------------------------------------------------------------------------ modèle de soi

namespace {
struct SelfRig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  sim::Probe probe{bus};
  self::SelfModel sm;
  Out<idl::Tick> tick{bus, clock, "sched/tick", topics::kTick};
  Out<idl::ModuleHealth> health{bus, clock, "sim/health", topics::kHealth};
  Out<idl::BatteryState> battery{bus, clock, "sim/battery", topics::kBattery};
  Out<idl::SafetyStatus> safety{bus, clock, "sim/safety", topics::kSafetyStatus};
  Out<idl::ModeTransition> mode{bus, clock, "executive/modes", topics::kModes};
  std::uint64_t seq = 0;
  explicit SelfRig(self::SelfConfig cfg = self::SelfConfig{}) : sm(bus, clock, cfg) {}
  void step() {
    clock.advance_ns(100 * kMs);
    idl::Tick t;
    t.sequence = ++seq;
    t.period_ns = 100 * kMs;
    tick.send(t, clock.now_ns());
  }
  void beat(const char* name, idl::HealthState st = idl::HealthState::ok) {
    idl::ModuleHealth h;
    h.module_name = name;
    h.state = st;
    health.send(h, clock.now_ns());
  }
};
}  // namespace

ACAI_TEST(self_state_is_published_at_least_once_per_second) {
  SelfRig r;
  for (int i = 0; i < 100; ++i) r.step();  // 10 s sans aucun changement
  const auto states = sim::seen<idl::SelfState>(r.probe, topics::kSelfState);
  CHECK(states.size() >= 10 && states.size() <= 12);  // >= 1 Hz (SOI-02), sans inondation
  for (std::size_t i = 1; i < states.size(); ++i) {
    CHECK(states[i].msg->env.publish_time_ns - states[i - 1].msg->env.publish_time_ns <= 1000 * kMs);
  }
}

ACAI_TEST(self_state_aggregates_and_flags_silent_modules) {
  SelfRig r;
  for (int i = 0; i < 20; ++i) {
    if (i % 5 == 0) {
      r.beat("perception/camera");
      r.beat("locomotion");
    }
    idl::BatteryState b;
    b.charge_permille = 500;
    b.charging = false;
    r.battery.send(b, r.clock.now_ns());
    r.step();
  }
  idl::ModeTransition t;
  t.from_mode = idl::ExecMode::rest;
  t.to_mode = idl::ExecMode::exploration;
  r.mode.send(t, r.clock.now_ns());
  r.step();
  const idl::SelfState s1 = r.sm.state();
  CHECK(s1.mode == idl::ExecMode::exploration);
  CHECK_EQ(s1.charge_permille, 500);
  CHECK_EQ(s1.modules.size(), std::size_t{2});
  CHECK(s1.modules[0].name == "locomotion" && s1.modules[1].name == "perception/camera");  // ordre stable
  CHECK(s1.faults.empty());
  const auto cap = [&](const char* name) {
    for (const auto& c : r.sm.capabilities()) {
      if (c.name == name) return c.available;
    }
    return false;
  };
  CHECK(cap("navigate") && cap("explore") && cap("perceive_vision"));
  const std::uint64_t v1 = r.sm.capability_version();
  for (int i = 0; i < 45; ++i) {  // la caméra se tait 4,5 s ; la locomotion continue
    if (i % 5 == 0) r.beat("locomotion");
    r.step();
  }
  const idl::SelfState s2 = r.sm.state();
  bool camera_failed = false;
  for (const auto& m : s2.modules) camera_failed |= m.name == "perception/camera" && m.state == idl::HealthState::failed;
  CHECK(camera_failed);  // module muet = en panne (PLT-09)
  CHECK(std::find(s2.faults.begin(), s2.faults.end(), "module:perception/camera:silent") != s2.faults.end());
  CHECK(std::find(s2.faults.begin(), s2.faults.end(), "vision:lost") != s2.faults.end());
  CHECK(!cap("perceive_vision") && !cap("explore") && cap("navigate"));
  CHECK(r.sm.capability_version() > v1);  // les capacités ne sont republiées que sur changement
  const std::uint64_t v2 = r.sm.capability_version();
  for (int i = 0; i < 20; ++i) {
    r.beat("locomotion");
    r.step();
  }
  CHECK_EQ(r.sm.capability_version(), v2);
  r.bus.publish(topics::kHealth, std::make_shared<platform::Message>());
  CHECK(r.sm.decode_errors() >= 1);
}

ACAI_TEST(capabilities_reflect_conditions_and_limits) {
  const self::SelfConfig cfg;
  const auto find = [](const std::vector<idl::Capability>& v, const char* n) {
    for (const auto& c : v) {
      if (c.name == n) return c;
    }
    return idl::Capability{};
  };
  self::CapabilityInputs in;
  in.mode = idl::ExecMode::rest;
  in.charge_permille = 800;
  auto caps = self::compute_capabilities(cfg, in);
  CHECK(find(caps, "navigate").available && find(caps, "explore").available && find(caps, "dock").available);
  CHECK(find(caps, "navigate").limits.find("1,0 m/s") != std::string::npos);
  in.safety = idl::SafetyState::restricted;
  CHECK(find(self::compute_capabilities(cfg, in), "navigate").limits.find("0,3 m/s") != std::string::npos);
  in.safety = idl::SafetyState::controlled_stop;
  caps = self::compute_capabilities(cfg, in);
  CHECK(!find(caps, "navigate").available && !find(caps, "explore").available && !find(caps, "dock").available);
  CHECK(find(caps, "hold").available);
  in.safety = idl::SafetyState::protective_stop;
  CHECK(!find(self::compute_capabilities(cfg, in), "hold").available);
  in.safety = idl::SafetyState::nominal;
  in.charge_permille = 250;  // charge basse : on n'explore plus, on navigue encore
  caps = self::compute_capabilities(cfg, in);
  CHECK(!find(caps, "explore").available && find(caps, "navigate").available);
  CHECK(find(caps, "explore").limits.find("25,0 %") != std::string::npos);
  in.charge_permille = 800;
  in.mode = idl::ExecMode::degraded;
  CHECK(!find(self::compute_capabilities(cfg, in), "explore").available);
  self::SelfConfig blind = cfg;
  blind.base_known = false;
  in.mode = idl::ExecMode::rest;
  CHECK(!find(self::compute_capabilities(blind, in), "dock").available);
  in.locomotion_ok = false;
  CHECK(!find(self::compute_capabilities(cfg, in), "navigate").available);
}
