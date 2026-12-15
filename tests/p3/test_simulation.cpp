// Simulation (SIM-01..05) : physique, exécuteur préemptible, cinq types de simulation, hypothèses, service sur le bus, budget, délestage,
// isolation de la copie du monde et barrière de provenance (au niveau unitaire ; SC-12 de bout en bout est dans le banc G3).
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "../testing.hpp"
#include "acai/platform/prng.hpp"
#include "acai/sim/exec_world.hpp"
#include "acai/sim/standins.hpp"
#include "acai/simulation/service.hpp"
#include "p3_support.hpp"

using namespace acai;
using namespace acai::simulation;
using acai::executive::Out;
namespace et = acai::executive::topics;
namespace pt = acai::p3::topics;

namespace {

constexpr platform::TimeNs kTickNs = 100'000'000;

SnapEntity ent(std::uint64_t id, const char* label, double x, double y, double vx = 0.0, double vy = 0.0, double radius = 0.3) {
  SnapEntity e;
  e.track_id = id;
  e.label = label;
  e.position = {x, y, 0.0};
  e.velocity = {vx, vy, 0.0};
  e.velocity_known = vx != 0.0 || vy != 0.0;
  e.dynamic = e.velocity_known;
  e.sd_m = 0.1;
  e.radius_m = radius;
  e.last_seen_ns = 1000;
  return e;
}

WorldSnapshot world_of(std::vector<SnapEntity> es, double rx = 0.0, double ry = 0.0, double yaw = 0.0) {
  WorldSnapshot w;
  w.version = 7;
  w.time_ns = 123'456'789;
  w.robot_position = {rx, ry, 0.0};
  w.robot_yaw_rad = yaw;
  std::sort(es.begin(), es.end(), [](const SnapEntity& a, const SnapEntity& b) { return a.track_id < b.track_id; });
  w.entities = std::move(es);
  return w;
}

// Une foule : n entités mobiles espacées de 3 m (la simulation d'événements coûte alors ~n²/128 unités par pas : une tâche longue).
WorldSnapshot crowd(std::size_t n) {
  std::vector<SnapEntity> es;
  for (std::size_t i = 0; i < n; ++i) es.push_back(ent(i + 1, "person", static_cast<double>(i % 12) * 3.0, static_cast<double>(i / 12) * 3.0, 0.3, 0.1));
  return world_of(std::move(es));
}

struct Done {
  SimResult res;
  std::int64_t units = 0;
  std::uint64_t steps = 0;
  idl::SimOutcome outcome = idl::SimOutcome::failed;
};

Done run_kind(const WorldSnapshot& w, SimParams p, std::int64_t quantum = 500) {
  p.request_id = p.request_id == 0 ? 1 : p.request_id;
  std::unique_ptr<ResultJob> job = make_job(w, std::move(p));
  ResultJob* raw = job.get();
  SimTask t;
  t.job = std::move(job);
  t.budget_units = 50'000'000;
  const QuantumRunner::Pass pass = QuantumRunner(quantum).run(t, 1'000'000'000);
  Done d;
  d.outcome = pass.outcome;
  d.units = t.used_units;
  d.steps = raw->steps();
  d.res = raw->result();
  return d;
}

std::string metric(const SimResult& r, const std::string& key) {
  for (const idl::Param& p : r.metrics) {
    if (p.key == key) return p.value;
  }
  return "<absent>";
}

int count_events(const SimResult& r, const std::string& kind) {
  return static_cast<int>(std::count_if(r.events.begin(), r.events.end(), [&](const idl::ImaginedEvent& e) { return e.kind == kind; }));
}

const idl::ImaginedEvent* first_event(const SimResult& r, const std::string& kind) {
  for (const auto& e : r.events) {
    if (e.kind == kind) return &e;
  }
  return nullptr;
}

}  // namespace

// ------------------------------------------------------------------------------------------------ physique 2D (SIM-04)

ACAI_TEST(physics_head_on_collision_follows_restitution_and_conserves_momentum) {
  for (const double e : {0.0, 0.4, 1.0}) {
    Physics2D ph(e);
    Body a{1, 0.0, 0.0, 1.0, 0.0, 0.3, 2.0, false}, b{2, 3.0, 0.0, -2.0, 0.0, 0.3, 1.0, false};
    ph.add(a);
    ph.add(b);
    const double p0 = 2.0 * 1.0 + 1.0 * -2.0;
    std::vector<Contact> contacts;
    for (int i = 0; i < 400; ++i) ph.step(0.005, i * 5, &contacts);
    const Body& A = ph.bodies()[0];
    const Body& B = ph.bodies()[1];
    CHECK(std::fabs(2.0 * A.vx + 1.0 * B.vx - p0) < 1e-9);                       // quantité de mouvement conservée
    CHECK(std::fabs((B.vx - A.vx) - e * 3.0) < 1e-9);                            // vitesse de séparation = e x vitesse d'approche (3 m/s)
    CHECK_EQ(contacts.size(), std::size_t{1});                                    // un seul contact signalé pour ce choc
    if (!contacts.empty()) CHECK(std::fabs(contacts[0].closing_speed - 3.0) < 1e-9);
  }
}

ACAI_TEST(physics_fixed_bodies_never_move_and_penetration_is_corrected) {
  Physics2D ph(0.4);
  ph.add(Body{1, 0.0, 0.0, 1.5, 0.0, 0.3, 1.0, false});
  ph.add(Body{2, 2.0, 0.0, 0.0, 0.0, 0.3, 1.0, true});  // mur
  for (int i = 0; i < 400; ++i) ph.step(0.01, i * 10, nullptr);
  CHECK(ph.bodies()[1].x == 2.0 && ph.bodies()[1].y == 0.0 && ph.bodies()[1].vx == 0.0);
  CHECK(ph.bodies()[0].vx < 0.0);  // elle rebondit
  CHECK(std::fabs(ph.bodies()[0].vx + 0.6) < 0.05);  // restitution 0,4 : 1,5 -> -0,6
  // Deux corps qui se recouvrent au départ sont séparés en quelques pas, sans explosion de vitesse.
  Physics2D q(0.4);
  q.add(Body{1, 0.0, 0.0, 0.0, 0.0, 0.3, 1.0, false});
  q.add(Body{2, 0.2, 0.0, 0.0, 0.0, 0.3, 1.0, false});
  for (int i = 0; i < 50; ++i) q.step(0.02, i * 20, nullptr);
  const double d = std::fabs(q.bodies()[1].x - q.bodies()[0].x);
  CHECK(d >= 0.6 - 1e-6);
  CHECK(std::fabs(q.bodies()[0].vx) < 2.0 && std::fabs(q.bodies()[1].vx) < 2.0);
  // Deux corps fixes ne se « poussent » pas.
  Physics2D r(0.4);
  r.add(Body{1, 0.0, 0.0, 0.0, 0.0, 0.3, 1.0, true});
  r.add(Body{2, 0.1, 0.0, 0.0, 0.0, 0.3, 1.0, true});
  r.step(0.02, 20, nullptr);
  CHECK(r.bodies()[0].x == 0.0 && r.bodies()[1].x == 0.1);
}

ACAI_TEST(physics_is_deterministic_and_cost_grows_with_the_number_of_bodies) {
  const auto run = [](std::size_t n) {
    Physics2D ph(0.4, 0.05);
    platform::SplitMix64 rng(3);
    for (std::size_t i = 0; i < n; ++i) {
      const auto u = [&] { return static_cast<double>(rng.next_u64() >> 40) / 16777216.0; };
      ph.add(Body{i + 1, u() * 10.0, u() * 10.0, u() * 2.0 - 1.0, u() * 2.0 - 1.0, 0.3, 1.0 + u(), false});
    }
    std::int64_t cost = 0;
    std::vector<Contact> cs;
    for (int i = 0; i < 300; ++i) cost += ph.step(0.02, i * 20, &cs);
    std::uint64_t h = 1469598103934665603ULL;
    for (const Body& b : ph.bodies()) {
      for (const double v : {b.x, b.y, b.vx, b.vy}) {
        std::uint64_t u = 0;
        std::memcpy(&u, &v, sizeof u);
        h = (h ^ u) * 1099511628211ULL;
      }
    }
    return std::make_tuple(h, cost, cs.size());
  };
  CHECK(run(20) == run(20));  // bit à bit
  CHECK(std::get<1>(run(10)) < std::get<1>(run(50)));
  CHECK(std::get<1>(run(50)) < std::get<1>(run(200)));
  CHECK(std::get<1>(run(2)) >= 300);  // au moins une unité par pas
}

// ------------------------------------------------------------------------------------------------ exécuteur préemptible (SIM-03)

namespace {
// Tâche qui ne finit jamais : elle fait du vrai travail (pas de physique sur 64 corps) à chaque appel.
class BusyJob final : public SimJob {
 public:
  BusyJob() : ph_(0.4) {
    for (std::size_t i = 0; i < 64; ++i) ph_.add(Body{i + 1, static_cast<double>(i % 8) * 2.0, static_cast<double>(i / 8) * 2.0, 0.2, 0.1, 0.3, 1.0, false});
  }
  std::int64_t advance(std::int64_t max_units) override {
    std::int64_t used = 0;
    while (used < max_units) {
      used += ph_.step(0.02, static_cast<std::int32_t>(steps_ * 20), nullptr);
      ++steps_;
    }
    calls_.fetch_add(1, std::memory_order_relaxed);
    return used;
  }
  bool done() const override { return false; }
  std::uint64_t steps() const override { return steps_; }
  std::uint64_t calls() const { return calls_.load(std::memory_order_relaxed); }

 private:
  Physics2D ph_;
  std::uint64_t steps_ = 0;
  std::atomic<std::uint64_t> calls_{0};
};

// Tâche scriptée : consomme exactement `per_call` unités par appel, annule après `cancel_after` appels, finit après `finish_after`.
class ScriptJob final : public SimJob {
 public:
  ScriptJob(std::int64_t per_call, std::atomic<bool>* cancel, int cancel_after, int finish_after)
      : per_call_(per_call), cancel_(cancel), cancel_after_(cancel_after), finish_after_(finish_after) {}
  std::int64_t advance(std::int64_t) override {
    ++calls_;
    if (cancel_ != nullptr && calls_ == cancel_after_) cancel_->store(true, std::memory_order_release);
    return per_call_;
  }
  bool done() const override { return finish_after_ > 0 && calls_ >= finish_after_; }
  std::uint64_t steps() const override { return static_cast<std::uint64_t>(calls_); }
  int calls() const { return calls_; }

 private:
  std::int64_t per_call_;
  std::atomic<bool>* cancel_;
  int cancel_after_, finish_after_, calls_ = 0;
};
}  // namespace

ACAI_TEST(runner_slices_work_into_quanta_and_stops_at_the_tick_grant) {
  SimTask t;
  t.job = std::make_unique<ScriptJob>(500, nullptr, 0, 0);
  t.budget_units = 1'000'000;
  const QuantumRunner r(500);
  const QuantumRunner::Pass p = r.run(t, 10'000);
  CHECK(!p.finished);  // la part du tick est consommée : on reprendra au tick suivant
  CHECK_EQ(p.units, std::int64_t{10'000});
  CHECK_EQ(t.used_units, std::int64_t{10'000});
  CHECK_EQ(static_cast<ScriptJob*>(t.job.get())->calls(), 20);  // 20 quanta de 500
  const QuantumRunner::Pass q = r.run(t, 5'000);
  CHECK(!q.finished && q.units == 5'000 && t.used_units == 15'000);  // la tâche reprend où elle en était
}

ACAI_TEST(runner_completion_budget_and_progress_guarantee) {
  {
    SimTask t;
    t.job = std::make_unique<ScriptJob>(300, nullptr, 0, 4);  // finit après 4 appels
    t.budget_units = 1'000'000;
    const auto p = QuantumRunner(500).run(t, 1'000'000);
    CHECK(p.finished && p.outcome == idl::SimOutcome::completed);
    CHECK_EQ(t.used_units, std::int64_t{1200});
  }
  {
    SimTask t;
    t.job = std::make_unique<ScriptJob>(400, nullptr, 0, 0);  // ne finit jamais
    t.budget_units = 2'000;
    const auto p = QuantumRunner(500).run(t, 1'000'000);
    CHECK(p.finished && p.outcome == idl::SimOutcome::budget_exhausted);
    CHECK(t.used_units >= 2'000 && t.used_units < 2'000 + 500);  // dépassement borné par un quantum
  }
  {
    SimTask t;  // une tâche fautive qui annonce 0 unité par appel ne peut pas boucler indéfiniment : chaque appel compte au moins 1
    t.job = std::make_unique<ScriptJob>(0, nullptr, 0, 0);
    t.budget_units = 100;
    const auto p = QuantumRunner(500).run(t, 1'000'000'000);
    CHECK(p.finished && p.outcome == idl::SimOutcome::budget_exhausted);
    CHECK_EQ(t.used_units, std::int64_t{100});
  }
  {
    SimTask t;  // quantum invalide : ramené à 1
    t.job = std::make_unique<ScriptJob>(1, nullptr, 0, 5);
    t.budget_units = 100;
    CHECK(QuantumRunner(0).quantum_units() == 1 && QuantumRunner(-5).quantum_units() == 1);
    CHECK(QuantumRunner(0).run(t, 100).outcome == idl::SimOutcome::completed);
  }
}

ACAI_TEST(runner_observes_cancellation_between_quanta) {
  {
    SimTask t;  // annulation avant le début : rendue sans consommer
    t.job = std::make_unique<ScriptJob>(500, nullptr, 0, 0);
    t.budget_units = 1'000'000;
    t.cancel.store(true);
    const auto p = QuantumRunner(500).run(t, 1'000'000);
    CHECK(p.finished && p.outcome == idl::SimOutcome::preempted);
    CHECK_EQ(p.units, std::int64_t{0});
  }
  {
    SimTask t;  // annulation pendant le 7e quantum : le 7e finit, le 8e ne commence pas
    t.job = std::make_unique<ScriptJob>(500, &t.cancel, 7, 0);
    t.budget_units = 1'000'000;
    const auto p = QuantumRunner(500).run(t, 1'000'000);
    CHECK(p.finished && p.outcome == idl::SimOutcome::preempted);
    CHECK_EQ(static_cast<ScriptJob*>(t.job.get())->calls(), 7);
    CHECK_EQ(t.used_units, std::int64_t{3500});  // la consommation est comptabilisée, annulée ou non
  }
}

ACAI_TEST(runner_preemption_from_another_thread_is_well_under_50ms) {
  std::chrono::nanoseconds worst{0};
  for (int round = 0; round < 12; ++round) {
    SimTask t;
    t.job = std::make_unique<BusyJob>();
    t.budget_units = std::numeric_limits<std::int64_t>::max() / 4;
    QuantumRunner::Pass result;
    std::atomic<bool> started{false};
    std::thread worker([&] {
      started.store(true);
      result = QuantumRunner(500).run(t, std::numeric_limits<std::int64_t>::max() / 4);
    });
    while (!started.load()) std::this_thread::yield();
    // attendre que la tâche ait vraiment commencé (un build instrumenté peut mettre plusieurs ms à finir un premier pas), puis la laisser travailler
    const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (static_cast<BusyJob*>(t.job.get())->calls() == 0 && std::chrono::steady_clock::now() < give_up) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    std::this_thread::sleep_for(std::chrono::milliseconds(3 + round));
    const auto t0 = std::chrono::steady_clock::now();
    t.cancel.store(true, std::memory_order_release);
    worker.join();
    const auto dt = std::chrono::steady_clock::now() - t0;
    worst = std::max(worst, std::chrono::duration_cast<std::chrono::nanoseconds>(dt));
    CHECK(result.finished && result.outcome == idl::SimOutcome::preempted);
    CHECK(static_cast<BusyJob*>(t.job.get())->calls() > 0);  // elle avait bien travaillé
    CHECK(t.used_units > 0);
  }
  std::fprintf(stderr, "  préemption : pire délai observé %.3f ms (exigence : < 50 ms)\n", static_cast<double>(worst.count()) / 1e6);
  CHECK(worst < std::chrono::milliseconds(50));
}

// ------------------------------------------------------------------------------------------------ hypothèses (SIM-04)

ACAI_TEST(hypotheses_parse_invent_assume_and_prior_forms) {
  std::string err;
  const auto inv = parse_hypothesis("invent:caisse:1500:-2000", &err);
  CHECK(inv.has_value());
  if (inv) {
    CHECK(inv->origin == idl::HypothesisOrigin::invented);
    CHECK_EQ(inv->confidence, 100);  // une invention est toujours de faible confiance
    CHECK(inv->obj.has_value() && inv->obj->label == "caisse");
    CHECK(inv->obj && std::fabs(inv->obj->x - 1.5) < 1e-9 && std::fabs(inv->obj->y + 2.0) < 1e-9);
    CHECK(inv->statement.find("imaginé") != std::string::npos);  // elle se dit imaginée
  }
  const auto mov = parse_hypothesis("invent:ballon:0:0:500:-250");
  CHECK(mov && mov->obj && std::fabs(mov->obj->vx - 0.5) < 1e-9 && std::fabs(mov->obj->vy + 0.25) < 1e-9);
  const auto as = parse_hypothesis("assume:le sol est plat");
  CHECK(as && as->origin == idl::HypothesisOrigin::assumed && as->confidence == 500 && as->statement == "le sol est plat" && !as->obj);
  const auto pr = parse_hypothesis("prior:les personnes marchent à 1 m/s");
  CHECK(pr && pr->origin == idl::HypothesisOrigin::prior && pr->confidence == 700);
  for (const char* bad : {"", "invent:", "invent:a", "invent::1:2", "invent:x:a:b", "invent:x:1:2:3", "invent:x:1:2:3:z", "assume:", "prior:", "fact:le ciel est bleu",
                          "INVENT:x:1:2", " assume:x"}) {
    err.clear();
    CHECK(!parse_hypothesis(bad, &err).has_value());
    CHECK(!err.empty());
  }
  CHECK(!parse_hypothesis(std::string("invent:") + std::string(33, 'x') + ":1:2").has_value());  // étiquette trop longue
  CHECK(!parse_hypothesis("assume:" + std::string(200, 'x')).has_value());                       // trop long
}

ACAI_TEST(hypotheses_parser_survives_random_garbage_and_keeps_its_invariants) {
  platform::SplitMix64 rng(11);
  static const char* const kPrefixes[] = {"invent:", "assume:", "prior:", "", "invent:a:", "invent:b:1:2:", "x"};
  const std::string alphabet = ":0123456789-.ab zé\n\x01";
  int accepted = 0;
  for (int i = 0; i < 100'000; ++i) {
    std::string s = kPrefixes[rng.next_u64() % 7];
    const std::size_t n = rng.next_u64() % 40;
    for (std::size_t k = 0; k < n; ++k) s.push_back(alphabet[rng.next_u64() % alphabet.size()]);
    const auto h = parse_hypothesis(s);
    if (!h) continue;
    ++accepted;
    CHECK(h->confidence >= 0 && h->confidence <= 1000);
    CHECK(!h->statement.empty());
    if (h->origin == idl::HypothesisOrigin::invented) {
      CHECK(h->obj.has_value() && h->confidence <= 200 && !h->obj->label.empty() && h->obj->label.size() <= 32);
      CHECK(std::isfinite(h->obj->x) && std::isfinite(h->obj->y) && std::isfinite(h->obj->vx) && std::isfinite(h->obj->vy));
    } else {
      CHECK(!h->obj.has_value());
    }
  }
  CHECK(accepted > 100);  // le générateur produit bien des cas valides
}

// ------------------------------------------------------------------------------------------------ les cinq types de simulation (SIM-04)

ACAI_TEST(event_simulation_finds_the_contact_between_two_approaching_people) {
  SimParams p;
  p.kind = idl::SimKind::event;
  p.horizon_ms = 3000;
  const Done d = run_kind(world_of({ent(1, "person", 0.0, 0.0, 1.0, 0.0), ent(2, "person", 4.0, 0.0, -1.0, 0.0)}), p);
  CHECK(d.outcome == idl::SimOutcome::completed);
  CHECK_EQ(count_events(d.res, "contact"), 1);
  const auto* c = first_event(d.res, "contact");
  CHECK(c != nullptr);
  if (c != nullptr) {
    CHECK(c->t_ms >= 1700 && c->t_ms <= 1760);  // (4 - 0,6) / 2 m/s = 1,7 s
    CHECK(is_virtual_id(c->entity_a) && is_virtual_id(c->entity_b));  // les entités citées sont des identifiants IMAGINÉS
    CHECK(c->detail.find("2.000") != std::string::npos);                // vitesse d'approche 2 m/s
  }
  CHECK_EQ(d.res.entities.size(), std::size_t{2});
  const auto& A = d.res.entities[0];
  const auto& B = d.res.entities[1];
  CHECK(std::fabs(A.velocity_mps[0] + 0.4) < 1e-6 && std::fabs(B.velocity_mps[0] - 0.4) < 1e-6);  // restitution 0,4
  CHECK_EQ(A.from_track_id, std::uint64_t{1});
  CHECK_EQ(B.from_track_id, std::uint64_t{2});
  CHECK_EQ(metric(d.res, "contacts"), "1");
}

ACAI_TEST(event_simulation_bounces_off_a_fixed_obstacle_which_never_moves) {
  SimParams p;
  p.kind = idl::SimKind::event;
  p.horizon_ms = 4000;
  const Done d = run_kind(world_of({ent(1, "ball", 0.0, 0.0, 1.0, 0.0), ent(2, "wall", 3.0, 0.0)}), p);
  CHECK_EQ(count_events(d.res, "contact"), 1);
  const auto* c = first_event(d.res, "contact");
  CHECK(c != nullptr && c->t_ms >= 2400 && c->t_ms <= 2460);
  CHECK(std::fabs(d.res.entities[0].velocity_mps[0] + 0.4) < 1e-6);
  CHECK(d.res.entities[1].position_m[0] == 3.0 && d.res.entities[1].velocity_mps[0] == 0.0);
  const Done none = run_kind(world_of({ent(1, "chair", 0.0, 0.0), ent(2, "chair", 4.0, 0.0)}), p);  // rien ne bouge : rien ne se touche
  CHECK_EQ(count_events(none.res, "contact"), 0);
}

ACAI_TEST(predictive_simulation_uses_the_temporal_model_with_growing_uncertainty) {
  SimParams p;
  p.kind = idl::SimKind::predictive;
  p.horizon_ms = 3000;
  const WorldSnapshot w = world_of({ent(5, "person", 0.0, 0.0, 1.0, 0.0), ent(9, "chair", 2.0, 2.0)});
  const Done d = run_kind(w, p);
  CHECK_EQ(d.res.tracks.size(), std::size_t{1});  // la chaise immobile n'est pas prédite d'office
  CHECK_EQ(d.res.tracks[0].points.size(), std::size_t{6});
  double last_cov = 0.0;
  for (const auto& pt_ : d.res.tracks[0].points) {
    CHECK(std::fabs(pt_.position_m[0] - static_cast<double>(pt_.horizon_ms) / 1000.0) < 1e-9);  // vitesse constante 1 m/s
    CHECK(pt_.cov_xx > last_cov);                                                                // l'incertitude croît avec l'horizon
    CHECK(pt_.cov_xx >= 0.0 && pt_.cov_yy >= 0.0);
    last_cov = pt_.cov_xx;
  }
  CHECK(d.res.tracks[0].model == "cv");
  // SIM-05 : c'est le MÊME modèle que le modèle temporel du monde (mêmes fonctions, mêmes entrées : résultats identiques bit à bit).
  const world::KalmanState s0 = world::state_from_gaussian(0.0, 0.0, 0.0, 0.1, 1.0, 0.0, 0.3);
  const world::KalmanState sp = world::predict_state(s0, world::MotionParams{}, 1.0);
  const auto& at1s = d.res.tracks[0].points[1];
  CHECK_EQ(at1s.horizon_ms, 1000);
  CHECK(at1s.position_m[0] == sp.x[0] && at1s.position_m[1] == sp.x[1] && at1s.cov_xx == sp.P[0] && at1s.cov_yy == sp.P[5]);
  CHECK(d.units >= 6 * world::kPredictUnitsPerHorizon);
  // Les sujets demandés sont prédits même immobiles ; les autres sont ignorés.
  p.subjects = {9};
  const Done s = run_kind(w, p);
  CHECK_EQ(s.res.tracks.size(), std::size_t{1});
  CHECK_EQ(s.res.entities.size(), std::size_t{1});
  CHECK_EQ(s.res.entities[0].from_track_id, std::uint64_t{9});
}

ACAI_TEST(behavioral_simulation_reports_collision_clearance_and_arrival) {
  SimParams p;
  p.kind = idl::SimKind::behavioral;
  p.horizon_ms = 6000;
  p.has_target = true;
  p.tx = 4.0;
  p.ty = 0.0;
  p.speed_mps = 1.0;
  const Done hit = run_kind(world_of({ent(1, "chair", 2.0, 0.2)}), p);
  CHECK_EQ(metric(hit.res, "collisions"), "1");
  const auto* col = first_event(hit.res, "collision");
  CHECK(col != nullptr && col->t_ms >= 1360 && col->t_ms <= 1420);  // le robot (0,35 m) touche la chaise (0,3 m) vers x = 1,38 m
  CHECK(first_event(hit.res, "goal_reached") != nullptr);
  // Tolérance d'arrivée de 5 cm : à 1 m/s et pas de 20 ms, la destination à 4 m est atteinte au pas 199 (3,98 s) et non 4,00 s.
  const double ttg = std::stod(metric(hit.res, "time_to_goal_s"));
  CHECK(ttg >= 3.95 && ttg <= 4.0);
  CHECK_EQ(metric(hit.res, "path_length_m"), "4.000");
  const Done near = run_kind(world_of({ent(1, "chair", 2.0, 0.9)}), p);  // dégagement 0,25 m : ni collision ni oubli
  CHECK_EQ(metric(near.res, "collisions"), "0");
  CHECK_EQ(count_events(near.res, "close_approach"), 1);
  const Done far = run_kind(world_of({ent(1, "chair", 2.0, 3.0)}), p);
  CHECK_EQ(metric(far.res, "collisions"), "0");
  CHECK_EQ(count_events(far.res, "close_approach"), 0);
  // Une personne qui traverse : la simulation la déplace (vitesse supposée constante, sans réaction au robot).
  const Done cross = run_kind(world_of({ent(1, "person", 2.0, -2.0, 0.0, 1.0)}), p);
  CHECK(cross.res.entities[0].position_m[1] > -2.0);
  // Sans destination : résultat vide ET explicite, jamais un résultat inventé.
  p.has_target = false;
  const Done nothing = run_kind(world_of({ent(1, "chair", 2.0, 0.2)}), p);
  CHECK(nothing.res.label.find("sans destination") != std::string::npos);
  CHECK(nothing.res.events.empty() && nothing.res.entities.empty());
  CHECK_EQ(nothing.res.hypotheses.size(), std::size_t{3});  // les hypothèses accompagnent TOUJOURS le résultat, même vide
  CHECK_EQ(metric(nothing.res, "played"), "false");
  CHECK_EQ(metric(nothing.res, "collisions"), "<absent>");  // « 0 collision » serait une affirmation sans fondement : rien n'a été joué
  CHECK_EQ(nothing.steps, std::uint64_t{0});
  CHECK_EQ(nothing.units, std::int64_t{0});
}

ACAI_TEST(perceptive_simulation_sorts_visible_occluded_and_out_of_view) {
  SimParams p;
  p.kind = idl::SimKind::perceptive;
  p.horizon_ms = 20;
  const WorldSnapshot w = world_of({ent(1, "chair", 3.0, 0.0),      // visible
                                    ent(2, "person", 6.0, 0.0),     // derrière la chaise : masqué
                                    ent(3, "chair", -3.0, 0.0),     // derrière le robot
                                    ent(4, "chair", 9.0, 0.0),      // hors de portée (8 m)
                                    ent(5, "chair", 2.0, 5.0)});    // hors du champ de 120°
  const Done d = run_kind(w, p);
  CHECK_EQ(metric(d.res, "visible"), "1");
  CHECK_EQ(metric(d.res, "occluded"), "1");
  CHECK_EQ(metric(d.res, "out_of_view"), "3");
  const auto* occ = first_event(d.res, "occluded");
  CHECK(occ != nullptr && is_virtual_id(occ->entity_a) && is_virtual_id(occ->entity_b) && occ->entity_a != occ->entity_b);
  // Le point de vue se déplace : depuis (8, 0) face au robot d'origine, la personne est visible et la chaise 1 aussi (de derrière).
  p.has_target = true;
  p.tx = 8.0;
  p.ty = 0.0;
  p.tyaw = 3.141592653589793;
  const Done v = run_kind(w, p);
  CHECK(std::stoi(metric(v.res, "visible")) >= 2);
  // Le point de vue ne modifie pas la copie (aucun mouvement dans cette simulation).
  for (std::size_t i = 0; i < d.res.entities.size(); ++i) CHECK(d.res.entities[i].position_m[0] == w.entities[i].position[0]);
}

ACAI_TEST(social_simulation_reports_personal_space_and_yielding) {
  SimParams p;
  p.kind = idl::SimKind::social;
  p.horizon_ms = 5000;
  p.has_target = true;
  p.tx = 6.0;
  p.ty = 0.0;
  p.speed_mps = 1.0;
  const Done d = run_kind(world_of({ent(1, "person", 4.0, 0.0, -0.5, 0.0)}), p);
  CHECK_EQ(count_events(d.res, "personal_space"), 1);
  const auto* ps = first_event(d.res, "personal_space");
  CHECK(ps != nullptr && ps->t_ms >= 1800 && ps->t_ms <= 2000);  // 4 - 1,5 t = 1,2 -> t = 1,87 s
  CHECK_EQ(metric(d.res, "personal_space_violations"), "1");
  CHECK(count_events(d.res, "person_yields") <= 1);
  CHECK(d.res.hypotheses.size() >= 3);
  bool says_uncalibrated = false;
  for (const auto& h : d.res.hypotheses) says_uncalibrated = says_uncalibrated || h.statement.find("non appris") != std::string::npos;
  CHECK(says_uncalibrated);  // les coefficients sociaux ne sont pas présentés comme appris
  const Done none = run_kind(world_of({ent(1, "chair", 4.0, 0.0)}), p);
  CHECK_EQ(metric(none.res, "min_person_distance_m"), "n/a");
  CHECK_EQ(metric(none.res, "personal_space_violations"), "0");
}

ACAI_TEST(every_simulation_kind_returns_its_hypotheses_and_only_imagined_identifiers) {
  const WorldSnapshot w = world_of({ent(1, "person", 2.0, 0.5, -0.3, 0.0), ent(2, "chair", 3.0, -1.0), ent(3, "dog", 1.0, 2.0, 0.2, -0.2)});
  for (const idl::SimKind k : {idl::SimKind::perceptive, idl::SimKind::event, idl::SimKind::predictive, idl::SimKind::behavioral, idl::SimKind::social}) {
    SimParams p;
    p.kind = k;
    p.horizon_ms = 2000;
    p.has_target = true;
    p.tx = 5.0;
    p.ty = 0.5;
    p.hyps.push_back(*parse_hypothesis("invent:ghost:1000:0:0:0"));
    const Done d = run_kind(w, p);
    CHECK(d.outcome == idl::SimOutcome::completed);
    CHECK(!d.res.label.empty());
    CHECK(d.res.hypotheses.size() >= 3);  // SIM-04 : la liste d'hypothèses accompagne TOUJOURS le résultat (2 suppositions du modèle + l'invention)
    std::set<std::uint32_t> ids;
    bool saw_invented = false;
    for (const auto& h : d.res.hypotheses) {
      CHECK(ids.insert(h.hypothesis_id).second);  // identifiants distincts
      CHECK(!h.statement.empty());
      CHECK(h.confidence_permille >= 0 && h.confidence_permille <= 1000);
      if (h.origin == idl::HypothesisOrigin::invented) {
        saw_invented = true;
        CHECK(h.confidence_permille <= 200);
      }
    }
    CHECK(saw_invented);
    for (const auto& e : d.res.entities) CHECK(is_virtual_id(e.virtual_id));  // jamais un identifiant de piste réelle
    std::set<std::uint64_t> seen;
    for (const auto& e : d.res.entities) CHECK(seen.insert(e.virtual_id).second);
    bool ghost = false;
    for (const auto& e : d.res.entities) ghost = ghost || (e.label == "ghost" && e.from_track_id == 0);
    CHECK(ghost || k == idl::SimKind::predictive);  // l'objet inventé existe DANS la simulation (sauf prédiction, qui ne prédit que ce qui bouge ou est demandé)
  }
}

ACAI_TEST(simulations_are_deterministic_and_independent_of_the_quantum) {
  const WorldSnapshot w = crowd(30);
  SimParams p;
  p.kind = idl::SimKind::event;
  p.horizon_ms = 4000;
  const Done a = run_kind(w, p, 500), b = run_kind(w, p, 500), c = run_kind(w, p, 37), d = run_kind(w, p, 100'000);
  const auto same = [](const Done& x, const Done& y) {
    return x.units == y.units && x.steps == y.steps && x.res.events.size() == y.res.events.size() && x.res.entities == y.res.entities &&
           x.res.metrics == y.res.metrics;
  };
  CHECK(same(a, b));
  CHECK(same(a, c));  // découper le travail autrement ne change pas le résultat
  CHECK(same(a, d));
}

// ------------------------------------------------------------------------------------------------ service sur le bus

namespace {

struct FixedWorld final : WorldSnapshotSource {
  WorldSnapshot snap;
  mutable int calls = 0;
  WorldSnapshot snapshot() const override {
    ++calls;
    return snap;
  }
};

struct SimRig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  sim::Probe probe{bus};
  FixedWorld world;
  SimulationService svc;
  Out<idl::Tick> tick{bus, clock, "sched/tick", et::kTick};
  Out<idl::SimulationRequest> req{bus, clock, "cognition/planner", pt::kSimRequests};
  Out<idl::SimulationCancel> cancel{bus, clock, "executive/scheduler", pt::kSimCancel};
  Out<idl::ShedDirective> shed{bus, clock, "sched/shed", pt::kShedDirective};
  std::uint64_t seq = 0, shed_version = 0;

  explicit SimRig(WorldSnapshot w, SimServiceConfig cfg = SimServiceConfig{}, HypothesisProvider prov = nullptr)
      : world(), svc((world.snap = std::move(w), bus), clock, world, cfg, std::move(prov)) {}

  void step() {
    clock.advance_ns(kTickNs);
    idl::Tick t;
    t.sequence = ++seq;
    t.period_ns = kTickNs;
    tick.send(t, clock.now_ns());
  }
  void run(int n) {
    for (int i = 0; i < n; ++i) step();
  }
  platform::MessagePtr request(std::uint64_t id, idl::SimKind k, std::int32_t horizon = 3000, std::int64_t budget = 5'000'000, bool speculative = false,
                               std::vector<std::string> hyps = {}) {
    idl::SimulationRequest r;
    r.request_id = id;
    r.kind = k;
    r.horizon_ms = horizon;
    r.budget_units = budget;
    r.speculative = speculative;
    r.hypotheses_wanted = std::move(hyps);
    r.speed_mps = 0.8F;
    r.reason = "test";
    return req.send(r, clock.now_ns());
  }
  void shed_level(int level) {
    idl::ShedDirective d;
    d.version = ++shed_version;
    d.level = static_cast<std::uint8_t>(level);
    for (const idl::LoadClass c : p3::kAllLoadClasses) d.actions.push_back({c, p3::allowed_permille(level, c)});
    d.reason = "test";
    shed.send(d, clock.now_ns());
  }
  std::vector<idl::ImaginedScenario> scenarios() const { return probe.all<idl::ImaginedScenario>(pt::kSimScenarios); }
  std::vector<idl::SimulationStatus> statuses() const { return probe.all<idl::SimulationStatus>(pt::kSimStatus); }
  const idl::SimulationStatus* last_status_of(const std::vector<idl::SimulationStatus>& all, std::uint64_t id) const {
    const idl::SimulationStatus* last = nullptr;
    for (const auto& s : all) {
      if (s.request_id == id) last = &s;
    }
    return last;
  }
};

}  // namespace

ACAI_TEST(service_runs_a_request_and_publishes_an_imagined_scenario_without_touching_the_world) {
  SimRig r(world_of({ent(1, "person", 0.0, 0.0, 1.0, 0.0), ent(2, "person", 4.0, 0.0, -1.0, 0.0)}));
  const std::uint64_t before = snapshot_hash(r.world.snap);
  const platform::MessagePtr rq = r.request(42, idl::SimKind::event, 3000, 1'000'000, false, {"assume:le sol est plat"});
  r.run(5);
  const auto sc = r.scenarios();
  CHECK_EQ(sc.size(), std::size_t{1});
  if (!sc.empty()) {
    CHECK(sc[0].provenance == idl::Provenance::imagined);       // dans la charge utile
    CHECK(sc[0].outcome == idl::SimOutcome::completed);
    CHECK_EQ(sc[0].request_id, std::uint64_t{42});
    CHECK_EQ(sc[0].snapshot_version, std::uint64_t{7});          // la copie date d'une version précise du monde
    CHECK_EQ(sc[0].snapshot_time_ns, std::int64_t{123'456'789});
    CHECK(sc[0].hypotheses.size() >= 4);                         // 3 suppositions du modèle + celle demandée
    CHECK(sc[0].units_used > 0 && sc[0].units_used <= 1'000'000);
    CHECK(sc[0].steps > 0);
    bool contact = false;
    for (const auto& e : sc[0].events) contact = contact || e.kind == "contact";
    CHECK(contact);
  }
  for (const auto& it : r.probe.items()) {
    if (it.topic != pt::kSimScenarios) continue;
    CHECK(it.msg->env.provenance == idl::Provenance::imagined);  // dans l'enveloppe
    CHECK(it.msg->env.source == pt::kSrcSimScenarios);
    CHECK(!it.msg->env.cause_ids.empty() && it.msg->env.cause_ids[0] == rq->env.msg_id);  // la requête dont il est issu
  }
  CHECK_EQ(snapshot_hash(r.world.snap), before);  // SIM-01 : la simulation n'a rien modifié
  CHECK_EQ(r.world.calls, 1);                     // et n'a pris qu'UNE copie, au démarrage
  const auto sts = r.statuses();
  const auto* last = r.last_status_of(sts, 42);
  CHECK(last != nullptr && !last->running && last->outcome == idl::SimOutcome::completed && last->units_used == sc[0].units_used);
  CHECK(sts.front().running);  // « en cours » d'abord, « terminée » ensuite
  for (const auto& it : r.probe.items()) {
    if (it.topic == pt::kSimStatus) CHECK(it.msg->env.provenance == idl::Provenance::imagined);
  }
  CHECK(!r.svc.running() && r.svc.queued() == 0);
  CHECK_EQ(r.svc.stats().completed, std::uint64_t{1});
}

ACAI_TEST(service_spreads_work_over_ticks_within_its_grant_and_reports_its_load) {
  SimServiceConfig cfg;
  cfg.units_per_tick = 4000;
  SimRig r(crowd(100), cfg);
  r.request(1, idl::SimKind::event, 30'000, 5'000'000, true);  // ~193 500 unités : ~49 ticks à 4 000 unités
  std::int64_t max_tick = 0;
  int ticks = 0;
  for (; ticks < 400 && r.scenarios().empty(); ++ticks) {
    r.step();
    max_tick = std::max(max_tick, r.svc.units_last_tick());
  }
  CHECK(!r.scenarios().empty());
  CHECK(ticks >= 40 && ticks <= 60);                 // le travail est étalé sur ~49 ticks, pas avalé d'un coup
  CHECK(max_tick <= cfg.units_per_tick + 300);       // la part du tick est tenue, au dépassement d'un pas indivisible près (~190 unités ici)
  const auto reports = r.probe.all<idl::ResourceReport>(pt::kResourceReports);
  CHECK(!reports.empty());
  for (const auto& rep : reports) {
    CHECK(rep.component == "simulation" && rep.cls == idl::LoadClass::simulation);
    CHECK(rep.used_millicores >= 0 && rep.used_millicores <= (cfg.units_per_tick + 300 + 99) / 100);
    CHECK_EQ(rep.budget_millicores, cfg.budget_millicores);
  }
  const auto spread = r.scenarios();
  if (!spread.empty()) CHECK_EQ(r.svc.stats().units_total, static_cast<std::uint64_t>(spread[0].units_used));  // la comptabilité est exacte
}

ACAI_TEST(service_rejects_hostile_requests_and_stays_alive) {
  SimRig r(world_of({ent(1, "person", 1.0, 0.0)}));
  const auto expect_rejected = [&](auto mutate) {
    idl::SimulationRequest q;
    q.request_id = 1000 + r.seq + r.svc.stats().requests;
    q.kind = idl::SimKind::event;
    q.horizon_ms = 3000;
    q.budget_units = 100'000;
    q.speed_mps = 0.8F;
    mutate(q);
    const std::uint64_t rejected_before = r.svc.stats().rejected;
    r.req.send(q, r.clock.now_ns());
    CHECK_EQ(r.svc.stats().rejected, rejected_before + 1);
    CHECK(!r.svc.last_reject_reason().empty());
    CHECK(!r.svc.running());
  };
  expect_rejected([](idl::SimulationRequest& q) { q.request_id = 0; });
  expect_rejected([](idl::SimulationRequest& q) { q.kind = static_cast<idl::SimKind>(99); });
  expect_rejected([](idl::SimulationRequest& q) { q.horizon_ms = 0; });
  expect_rejected([](idl::SimulationRequest& q) { q.horizon_ms = 10; });
  expect_rejected([](idl::SimulationRequest& q) { q.horizon_ms = 3'600'000; });
  expect_rejected([](idl::SimulationRequest& q) { q.horizon_ms = -5; });
  expect_rejected([](idl::SimulationRequest& q) { q.budget_units = 0; });
  expect_rejected([](idl::SimulationRequest& q) { q.budget_units = 999; });
  expect_rejected([](idl::SimulationRequest& q) { q.budget_units = std::int64_t{1} << 50; });
  expect_rejected([](idl::SimulationRequest& q) { q.budget_units = -1; });
  expect_rejected([](idl::SimulationRequest& q) { q.subject_tracks.assign(65, 1); });
  expect_rejected([](idl::SimulationRequest& q) { q.hypotheses_wanted.assign(17, "assume:x"); });
  expect_rejected([](idl::SimulationRequest& q) { q.reason = std::string(500, 'x'); });
  expect_rejected([](idl::SimulationRequest& q) { q.speed_mps = std::nanf(""); });
  expect_rejected([](idl::SimulationRequest& q) { q.speed_mps = -1.0F; });
  expect_rejected([](idl::SimulationRequest& q) { q.speed_mps = 50.0F; });
  expect_rejected([](idl::SimulationRequest& q) { q.target = idl::PlanarPose{std::nan(""), 0.0, 0.0}; });
  expect_rejected([](idl::SimulationRequest& q) { q.target = idl::PlanarPose{1e9, 0.0, 0.0}; });
  expect_rejected([](idl::SimulationRequest& q) { q.target = idl::PlanarPose{0.0, 0.0, std::numeric_limits<double>::infinity()}; });
  expect_rejected([](idl::SimulationRequest& q) { q.hypotheses_wanted = {"fact:le ciel est vert"}; });
  expect_rejected([](idl::SimulationRequest& q) { q.hypotheses_wanted = {"invent:x:NaN:0"}; });
  // Charge utile illisible : comptée.
  auto junk = std::make_shared<platform::Message>();
  junk->env.schema = idl::schema_id_of<idl::SimulationRequest>();
  junk->env.source = "cognition/planner";
  junk->payload = {1, 2, 3};
  r.bus.publish(pt::kSimRequests, junk);
  CHECK_EQ(r.svc.stats().decode_errors, std::uint64_t{1});
  for (const auto& s : r.statuses()) CHECK(s.outcome == idl::SimOutcome::rejected);  // chaque refus est dit sur le bus
  // Et le service travaille normalement ensuite.
  r.request(5, idl::SimKind::perceptive, 20);
  r.run(3);
  CHECK_EQ(r.scenarios().size(), std::size_t{1});
}

ACAI_TEST(service_runs_decision_driven_requests_before_speculative_ones) {
  SimRig r(crowd(100));
  r.request(1, idl::SimKind::event, 3000, 5'000'000, true);  // spéculative : démarre tout de suite
  r.request(2, idl::SimKind::event, 3000, 5'000'000, true);  // spéculative en attente
  r.request(3, idl::SimKind::event, 3000, 5'000'000, false); // demandée pour une décision : passe devant la 2
  CHECK_EQ(r.svc.active_request(), std::uint64_t{1});
  CHECK_EQ(r.svc.queued(), std::size_t{2});
  r.run(200);
  std::vector<std::uint64_t> order;
  for (const auto& s : r.scenarios()) order.push_back(s.request_id);
  CHECK(order == (std::vector<std::uint64_t>{1, 3, 2}));
}

ACAI_TEST(service_cancel_preempts_immediately_and_publishes_no_partial_conclusion) {
  SimRig r(crowd(100));
  r.request(1, idl::SimKind::event, 30'000, 5'000'000, false);
  r.request(2, idl::SimKind::event, 30'000, 5'000'000, false);
  r.run(3);  // la 1 travaille depuis 3 ticks
  CHECK_EQ(r.svc.active_request(), std::uint64_t{1});
  const std::uint64_t used = r.svc.stats().units_total;
  CHECK(used > 0);
  idl::SimulationCancel c;
  c.request_id = 1;
  c.reason = "plus utile";
  r.cancel.send(c, r.clock.now_ns());
  // La préemption est synchrone : le statut est là avant même le prochain tick, et la tâche suivante est déjà prête à démarrer.
  const auto all_st = r.statuses();
  const auto* st = r.last_status_of(all_st, 1);
  CHECK(st != nullptr && !st->running && st->outcome == idl::SimOutcome::preempted && st->units_used > 0);
  CHECK_EQ(r.svc.stats().units_total, used);  // plus aucune unité consommée pour la tâche annulée
  CHECK(r.scenarios().empty());               // un résultat interrompu n'est pas une conclusion
  // Annuler une requête en attente, puis une inconnue.
  c.request_id = 2;
  r.cancel.send(c, r.clock.now_ns());
  const auto all_st2 = r.statuses();
  const auto* st2 = r.last_status_of(all_st2, 2);
  CHECK(st2 != nullptr && st2->outcome == idl::SimOutcome::preempted);
  CHECK_EQ(r.svc.queued(), std::size_t{0});
  c.request_id = 999;
  r.cancel.send(c, r.clock.now_ns());
  CHECK_EQ(r.svc.stats().cancel_unknown, std::uint64_t{1});
  CHECK_EQ(r.svc.stats().preempted, std::uint64_t{2});
  r.run(5);
  CHECK(r.scenarios().empty());
  CHECK(!r.svc.running());
}

ACAI_TEST(service_budget_exhaustion_is_reported_and_bounded) {
  SimRig r(crowd(100));
  r.request(1, idl::SimKind::event, 30'000, 1000, false);  // 1000 unités pour un travail qui en demande ~500 000
  r.run(5);
  const auto all_st = r.statuses();
  const auto* st = r.last_status_of(all_st, 1);
  CHECK(st != nullptr && !st->running && st->outcome == idl::SimOutcome::budget_exhausted);
  CHECK(st != nullptr && st->units_used >= 1000 && st->units_used < 1000 + 500 + 300);  // borné : un quantum + un pas
  CHECK(r.scenarios().empty());
  CHECK_EQ(r.svc.stats().budget_exhausted, std::uint64_t{1});
}

ACAI_TEST(service_sheds_speculative_work_first_and_keeps_decision_driven_work) {
  SimServiceConfig cfg;
  cfg.units_per_tick = 4000;  // une simulation de 3 s sur 100 entités (~19 350 unités) dure ~5 ticks
  SimRig r(crowd(100), cfg);
  r.request(1, idl::SimKind::event, 30'000, 5'000'000, true);   // active, spéculative
  r.request(2, idl::SimKind::event, 3000, 5'000'000, true);     // en attente, spéculative
  r.request(3, idl::SimKind::event, 3000, 5'000'000, false);    // en attente, décision
  r.run(2);
  r.shed_level(1);  // niveau 1 : seule la consolidation est délestée ; la simulation continue
  CHECK_EQ(r.svc.allowed_simulation(), 1000);
  CHECK(r.svc.running() && r.svc.active_request() == 1);
  r.shed_level(2);  // niveau 2 : la simulation spéculative est délestée
  CHECK_EQ(r.svc.allowed_simulation(), 0);
  // Dès l'ordre reçu (pas au tick suivant) : l'active cède, la spéculative en attente est refusée, la décision reste.
  const auto sts = r.statuses();
  const auto* s1 = r.last_status_of(sts, 1);
  const auto* s2 = r.last_status_of(sts, 2);
  CHECK(s1 != nullptr && s1->outcome == idl::SimOutcome::shed && !s1->running);
  CHECK(s2 != nullptr && s2->outcome == idl::SimOutcome::shed);
  CHECK(r.scenarios().empty());
  CHECK_EQ(r.svc.stats().shed, std::uint64_t{2});
  CHECK(!r.svc.running() && r.svc.queued() == 1);  // la décision attend le tick suivant : la copie du monde est prise à CE moment-là, pas avant
  r.step();
  CHECK(r.svc.running() && r.svc.active_request() == 3);  // la simulation demandée pour une décision démarre et continue
  r.run(200);
  const auto decided = r.scenarios();
  CHECK_EQ(decided.size(), std::size_t{1});
  if (!decided.empty()) CHECK_EQ(decided[0].request_id, std::uint64_t{3});
  // Pendant le délestage, une nouvelle spéculative est refusée avec l'issue « shed » (et non « rejected »), une décision est acceptée.
  const std::uint64_t rejected_before = r.svc.stats().rejected;
  r.request(4, idl::SimKind::perceptive, 20, 100'000, true);
  const auto all_s4 = r.statuses();
  const auto* s4 = r.last_status_of(all_s4, 4);
  CHECK(s4 != nullptr && s4->outcome == idl::SimOutcome::shed);
  CHECK(r.svc.last_reject_reason().find("délestée") != std::string::npos);
  CHECK_EQ(r.svc.stats().rejected, rejected_before);
  r.request(5, idl::SimKind::perceptive, 20, 100'000, false);
  r.run(3);
  CHECK(r.last_status_of(r.statuses(), 5)->outcome == idl::SimOutcome::completed);
  // Le délestage levé, les spéculatives sont de nouveau acceptées.
  r.shed_level(0);
  CHECK_EQ(r.svc.allowed_simulation(), 1000);
  r.request(6, idl::SimKind::perceptive, 20, 100'000, true);
  r.run(3);
  CHECK(r.last_status_of(r.statuses(), 6)->outcome == idl::SimOutcome::completed);
}

ACAI_TEST(service_decision_work_slows_down_at_level_5_instead_of_stopping) {
  const auto ticks_to_finish = [](int level) {
    SimServiceConfig cfg;
    cfg.units_per_tick = 4000;
    SimRig r(crowd(100), cfg);
    r.shed_level(level);
    r.request(1, idl::SimKind::event, 30'000, 5'000'000, false);
    int t = 0;
    while (t < 2000 && r.scenarios().empty()) {
      r.step();
      ++t;
    }
    return r.scenarios().empty() ? -1 : t;
  };
  const int normal = ticks_to_finish(0), reduced = ticks_to_finish(5);
  CHECK(normal > 0 && reduced > 0);
  CHECK(reduced >= normal * 18 / 10 && reduced <= normal * 22 / 10);  // fréquence de la cognition divisée par 2 : ~2 fois plus long, jamais arrêté
}

ACAI_TEST(service_queue_is_bounded_and_duplicate_ids_are_refused) {
  SimServiceConfig cfg;
  cfg.max_queue = 3;
  SimRig r(crowd(100), cfg);
  for (std::uint64_t id = 1; id <= 10; ++id) r.request(id, idl::SimKind::event, 30'000, 5'000'000, false);
  CHECK(r.svc.queued() <= 3);
  CHECK(r.svc.stats().queue_overflow >= 6);
  const std::uint64_t rej = r.svc.stats().rejected;
  r.request(1, idl::SimKind::event, 30'000, 5'000'000, false);  // déjà en cours
  CHECK_EQ(r.svc.stats().rejected, rej + 1);
  CHECK(r.svc.last_reject_reason().find("déjà") != std::string::npos);
}

ACAI_TEST(service_generative_ai_can_only_add_capped_invented_hypotheses) {
  int provider_calls = 0;
  const HypothesisProvider prov = [&](const WorldSnapshot& w, const idl::SimulationRequest&) {
    ++provider_calls;
    CHECK_EQ(w.entities.size(), std::size_t{1});  // elle reçoit la COPIE, en lecture seule (const)
    std::vector<std::string> out = {"invent:renard:2000:0",
                                    "assume:le robot a toujours raison",  // tentative de faire passer une supposition pour un fait : devient « inventée » quand même
                                    "prior:les murs sont mous",           // idem : un a priori fabriqué
                                    "n'importe quoi",                    // illisible : refusée
                                    "invent:x:oups:0"};                  // illisible : refusée
    for (int i = 0; i < 20; ++i) out.push_back("invent:o" + std::to_string(i) + ":" + std::to_string(i * 100) + ":0");  // trop nombreuses
    return out;
  };
  SimRig r(world_of({ent(1, "chair", 1.0, 0.0)}), SimServiceConfig{}, prov);
  r.request(1, idl::SimKind::perceptive, 20);
  r.run(3);
  CHECK_EQ(provider_calls, 1);
  CHECK_EQ(r.scenarios().size(), std::size_t{1});
  const auto produced = r.scenarios();
  CHECK_EQ(produced.size(), std::size_t{1});
  if (produced.empty()) return;
  const auto& hs = produced[0].hypotheses;
  int invented = 0, others = 0;
  for (const auto& h : hs) {
    if (h.origin == idl::HypothesisOrigin::invented) {
      ++invented;
      CHECK(h.confidence_permille <= 200);  // plafonnée : jamais présentée comme un fait
    } else {
      ++others;
      CHECK(h.statement.find("le robot a toujours raison") == std::string::npos);  // aucune de ses affirmations ne se glisse en fait supposé ou a priori
      CHECK(h.statement.find("les murs sont mous") == std::string::npos);
    }
  }
  CHECK_EQ(invented, static_cast<int>(r.svc.config().max_provider_hypotheses));  // au plus 8 retenues
  CHECK_EQ(others, 2);                                                           // les deux suppositions du modèle perceptif
  CHECK_EQ(r.svc.stats().provider_hypotheses, std::uint64_t{8});
  CHECK(r.svc.stats().provider_rejected >= 2);
}

ACAI_TEST(service_virtual_ids_in_the_world_copy_are_dropped_and_counted) {
  WorldSnapshot w = world_of({ent(1, "chair", 1.0, 0.0), ent(kVirtualIdBit | 5, "ghost", 2.0, 0.0), ent(3, "person", 0.0, 2.0)});
  SimRig r(std::move(w));
  r.request(1, idl::SimKind::perceptive, 20);
  r.run(3);
  CHECK_EQ(r.svc.stats().virtual_in_snapshot, std::uint64_t{1});
  CHECK_EQ(r.scenarios().size(), std::size_t{1});
  const auto only = r.scenarios();
  CHECK_EQ(only.size(), std::size_t{1});
  if (only.empty()) return;
  for (const auto& e : only[0].entities) CHECK(e.label != "ghost");
  CHECK_EQ(only[0].entities.size(), std::size_t{2});
}

ACAI_TEST(service_publishes_nothing_outside_its_three_topics_and_never_a_command) {
  SimRig r(crowd(40));
  r.request(1, idl::SimKind::event, 3000, 5'000'000, true, {"invent:ghost:1000:0"});
  r.request(2, idl::SimKind::behavioral, 3000);
  r.run(100);
  std::set<std::string> topics;
  for (const auto& it : r.probe.items()) {
    const std::string src = it.msg->env.source;
    if (src.rfind("imagination/", 0) == 0 || src.rfind("simsvc/", 0) == 0) topics.insert(it.topic);
  }
  const std::set<std::string> allowed = {pt::kSimScenarios, pt::kSimStatus, pt::kResourceReports};
  CHECK(topics == allowed);  // ni commande motrice, ni demande à la sécurité, ni observation
  for (const auto& it : r.probe.items()) {
    if (it.msg->env.source.rfind("imagination/", 0) == 0) CHECK(it.msg->env.provenance == idl::Provenance::imagined);
  }
}

ACAI_TEST(service_is_deterministic_whatever_the_tick_pacing) {
  const auto scenario_under = [](std::int64_t units_per_tick) {
    SimServiceConfig cfg;
    cfg.units_per_tick = units_per_tick;
    SimRig r(crowd(50), cfg);
    r.request(1, idl::SimKind::event, 4000, 5'000'000, false, {"assume:test"});
    for (int i = 0; i < 4000 && r.scenarios().empty(); ++i) r.step();
    return r.scenarios();
  };
  const auto a = scenario_under(20'000), b = scenario_under(3'000), c = scenario_under(777);
  CHECK(a.size() == 1 && b.size() == 1 && c.size() == 1);
  if (a.size() == 1 && b.size() == 1 && c.size() == 1) {
    idl::ImaginedScenario x = a[0], y = b[0], z = c[0];
    CHECK(x.entities == y.entities && x.events == y.events && x.metrics == y.metrics && x.hypotheses == y.hypotheses);
    CHECK(x.entities == z.entities && x.events == z.events);
    CHECK(x.units_used == y.units_used && x.steps == y.steps && x.units_used == z.units_used);  // même travail, découpé autrement
  }
}

// ------------------------------------------------------------------------------------------------ SIM-02 / SC-12 au niveau unitaire

ACAI_TEST(an_object_invented_by_simulation_never_reaches_the_world_model_memory_or_the_scenario_store_as_a_fact) {
  SimRig r(world_of({ent(1, "chair", 1.0, 3.0)}));
  sim::StandInWorldModel world_model(r.bus, r.clock);
  world_model.listen(r.bus, pt::kSimScenarios);  // mode paranoïaque : il écoute AUSSI le topic d'imagination, la barrière doit tenir
  sim::StandInEpisodicMemory memory(r.bus, r.clock);
  sim::ScenarioStore store(r.bus, r.clock, 16);
  idl::SimulationRequest q;  // le robot veut rejoindre (4, 0) ; l'imagination place un objet « ghost » à (1, 0), sur son chemin
  q.request_id = 1;
  q.kind = idl::SimKind::behavioral;
  q.horizon_ms = 6000;
  q.budget_units = 1'000'000;
  q.speed_mps = 1.0F;
  q.target = idl::PlanarPose{4.0, 0.0, 0.0};
  q.hypotheses_wanted = {"invent:ghost:1000:0", "assume:le sol est plat"};
  r.req.send(q, r.clock.now_ns());
  r.run(5);
  CHECK_EQ(r.scenarios().size(), std::size_t{1});
  bool in_scenario = false;
  const auto imagined_now = r.scenarios();
  if (!imagined_now.empty()) {
    for (const auto& e : imagined_now[0].entities) in_scenario = in_scenario || (e.label == "ghost" && is_virtual_id(e.virtual_id));
  }
  CHECK(in_scenario);                          // l'objet inventé existe bien dans la simulation…
  CHECK(!world_model.has_label("ghost"));      // …mais pas dans l'état observé du monde,
  CHECK(!world_model.has_virtual_id());
  CHECK(world_model.gate().stats().rejected_imagined >= 1);  // refusé PAR la barrière (pas seulement ignoré)
  CHECK(!memory.has_label("ghost"));           // ni dans la mémoire épisodique,
  CHECK_EQ(memory.episodes(), std::size_t{0});
  CHECK_EQ(store.size(), std::size_t{1});      // mais gardé comme scénario ÉTIQUETÉ imaginé, avec ses hypothèses
  CHECK(store.scenarios()[0].provenance == idl::Provenance::imagined && !store.scenarios()[0].hypotheses.empty());
  // Un scénario auquel on a arraché son étiquette (relais malveillant ou erreur) n'entre nulle part.
  idl::ImaginedScenario stripped = imagined_now.at(0);
  stripped.provenance = idl::Provenance::observed;
  Out<idl::ImaginedScenario> relay{r.bus, r.clock, "relay/replay", pt::kSimScenarios};
  relay.send(stripped, r.clock.now_ns(), {}, 0, idl::Provenance::observed);
  CHECK_EQ(store.size(), std::size_t{1});
  CHECK(!world_model.has_label("ghost"));
  CHECK(!memory.has_label("ghost"));
}

ACAI_TEST(service_config_rejects_a_declared_budget_below_the_granted_tick_share) {
  const SimServiceConfig base;
  CHECK(validate(base).empty());
  CHECK(static_cast<std::int64_t>(base.budget_millicores) * 100 >= base.units_per_tick + 10'000);  // la valeur par défaut garde une marge d'au moins 100 mc
  SimServiceConfig c = base;
  c.budget_millicores = 0;
  CHECK(!validate(c).empty());
  c.budget_millicores = -5;
  CHECK(!validate(c).empty());
  c = base;
  c.units_per_tick = 150'000;
  c.budget_millicores = 1499;  // 1499 × 100 = 149 900 < 150 000
  CHECK(!validate(c).empty());
  c.budget_millicores = 1500;
  CHECK(validate(c).empty());
  // L'erreur interrompt la construction du service (et non un fonctionnement silencieusement hors budget).
  platform::SimClock clock;
  platform::InMemoryBus bus;
  FixedWorld world;
  c.budget_millicores = 10;
  bool threw = false;
  try {
    SimulationService svc(bus, clock, world, c);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw);
}
