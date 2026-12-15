// Banc d'intégration de P3 : le banc de P2 (exécutif, attention, modèle de soi, monde simulé) + tous les modules de P3 + les doubles de P1.
//
// Ce que ce fichier fournit, et ce que ce n'est PAS :
//   * P3Rig        assemble les vrais modules (affect, audio, simulation, intuition, modèle temporel, gouverneur de charge, savoir, introspection,
//                  index vectoriel) sur le bus et l'horloge simulée de P2, avec les doubles de P1 (sim/standins.hpp). Rien ici n'est un résultat :
//                  ce sont les scénarios (g3_scenarios.hpp) qui jugent.
//   * SyntheticLoad, CpuModel   un MODÈLE de charge et de processeur partagé, déterministe, pour SC-6. Les millicores des vrais modules sont
//                  ceux qu'ils déclarent ; les charges synthétiques tiennent la place des modules de P1/P5/P6 absents (consolidation, rappel profond,
//                  langage, perception d'appoint, perception minimale, estimation d'état, écriture du journal). Aucun de ces nombres n'est mesuré
//                  sur du matériel : « valeurs initiales à calibrer » (PRF-03).
//   * SimBalance   double de test de l'équilibre (A) : un pendule inversé par axe, régulé par un PD à 500 Hz, qui ne reçoit QUE la vitesse de marche.
//                  Il n'a aucune référence au bus : c'est ce qui rend « l'équilibre ne dépend d'aucun traitement cognitif » vérifiable (SC-13).
//                  Ce n'est pas la commande du robot : P4 apporte la vraie boucle, sur matériel.
//
// Règle de rejeu (PLT-10), héritée de P2 : aucun double ne publie DEPUIS un gestionnaire de message. Les doubles publient depuis step() (appelé
// par le banc, hors du bus) : l'ordre des entrées enregistrées est donc exactement celui que le rejeu reproduira.
#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "acai/affect/affect.hpp"
#include "acai/audio/audio.hpp"
#include "acai/memory/vector_index.hpp"
#include "acai/p3/load_governor.hpp"
#include "acai/p3/pose.hpp"
#include "acai/platform/detmath.hpp"
#include "acai/platform/prng.hpp"
#include "acai/self/introspection.hpp"
#include "acai/self/knowledge.hpp"
#include "acai/sim/exec_world.hpp"
#include "acai/sim/g2_scenarios.hpp"
#include "acai/sim/sound_scene.hpp"
#include "acai/sim/standins.hpp"
#include "acai/simulation/intuition.hpp"
#include "acai/simulation/service.hpp"
#include "acai/world/temporal_model.hpp"

namespace acai::sim {

// Sources de sorties du système sous test, pour le rejeu : tout ce que P3 produit est régénéré par le rejeu, jamais rejoué.
// (« sched/shed » seulement : « sched/tick » est une ENTRÉE ; « load/ », « hal/ » et « sim/ » sont des doubles, donc des entrées.)
inline bool is_p3_output_source(const std::string& s) {
  for (const char* p : {"affect/", "audio/", "imagination/", "intuition/", "world/", "temporal/", "simsvc/"}) {
    if (s.rfind(p, 0) == 0) return true;
  }
  return s == "sched/shed";
}

// ------------------------------------------------------------------------------------------------------------------ registre des ressources

// PRF-03 : ce que chaque module déclare (budget) et publie (usage réel) à chaque tick, et les ordres de délestage reçus.
struct LedgerRow {
  idl::LoadClass cls = idl::LoadClass::essential;
  std::int32_t budget_mc = 0;
  std::int32_t max_used_mc = 0;
  std::int64_t sum_used_mc = 0;
  std::uint64_t reports = 0;
  std::uint64_t over_budget = 0;  // rapports où l'usage dépasse le budget déclaré
  std::int32_t last_used_mc = 0;
  TimeNs last_ns = -1;
};

struct DirectiveRecord {
  TimeNs t = 0;
  int level = 0;
  std::array<std::int32_t, 7> allowed{};  // par idl::LoadClass (index = valeur de l'énumération)
};

struct UsageSample {
  TimeNs t = 0;
  std::string component;
  idl::LoadClass cls = idl::LoadClass::essential;
  std::int32_t used_mc = 0;
};

class ResourceLedger {
 public:
  ResourceLedger(platform::Bus& bus, const platform::Clock& clock) : clock_(clock) {
    subs_.push_back(bus.subscribe(p3::topics::kResourceReports, [this](std::string_view, const platform::MessagePtr& m) {
      if (const auto r = executive::decode<idl::ResourceReport>(*m)) on_report(*r);
    }));
    subs_.push_back(bus.subscribe(p3::topics::kShedDirective, [this](std::string_view, const platform::MessagePtr& m) {
      if (const auto d = executive::decode<idl::ShedDirective>(*m)) on_directive(*d);
    }));
  }
  ResourceLedger(const ResourceLedger&) = delete;
  ResourceLedger& operator=(const ResourceLedger&) = delete;

  const std::map<std::string, LedgerRow>& rows() const { return rows_; }
  const std::vector<DirectiveRecord>& directives() const { return directives_; }
  const std::vector<UsageSample>& samples() const { return samples_; }
  // Somme des derniers usages frais (même règle que le gouverneur : un rapport plus vieux que `stale_ns` est ignoré).
  std::int64_t demand_mc(TimeNs now, TimeNs stale_ns) const {
    std::int64_t s = 0;
    for (const auto& [name, r] : rows_) {
      if (r.last_ns >= 0 && now - r.last_ns <= stale_ns) s += r.last_used_mc;
    }
    return s;
  }
  std::int64_t sum_budgets_mc() const {
    std::int64_t s = 0;
    for (const auto& [name, r] : rows_) s += r.budget_mc;
    return s;
  }
  // Part autorisée de la classe `c` à l'instant `t`, d'après les ordres reçus (1000 avant le premier ordre).
  std::int32_t allowed_at(TimeNs t, idl::LoadClass c) const {
    std::int32_t a = 1000;
    for (const DirectiveRecord& d : directives_) {
      if (d.t > t) break;
      a = d.allowed[static_cast<std::size_t>(c)];
    }
    return a;
  }

 private:
  void on_report(const idl::ResourceReport& r) {
    const TimeNs now = clock_.now_ns();
    LedgerRow& row = rows_[r.component];
    row.cls = r.cls;
    row.budget_mc = r.budget_millicores;
    row.max_used_mc = std::max(row.max_used_mc, r.used_millicores);
    row.sum_used_mc += r.used_millicores;
    ++row.reports;
    if (r.used_millicores > r.budget_millicores) ++row.over_budget;
    row.last_used_mc = r.used_millicores;
    row.last_ns = now;
    samples_.push_back({now, r.component, r.cls, r.used_millicores});
  }
  void on_directive(const idl::ShedDirective& d) {
    DirectiveRecord rec;
    rec.t = clock_.now_ns();
    rec.level = d.level;
    rec.allowed.fill(1000);
    for (const idl::ShedAction& a : d.actions) rec.allowed[static_cast<std::size_t>(a.cls)] = a.allowed_permille;
    directives_.push_back(rec);
  }
  const platform::Clock& clock_;
  std::map<std::string, LedgerRow> rows_;
  std::vector<DirectiveRecord> directives_;
  std::vector<UsageSample> samples_;
  std::vector<platform::Subscription> subs_;
};

// ------------------------------------------------------------------------------------------------------------------ charge synthétique

// Charge DÉCLARÉE d'un module absent de ce dépôt : publie un ResourceReport par tick (depuis step(), pas depuis un gestionnaire) et obéit à
// l'ordre de délestage de sa classe, comme un vrai module : classe délestée -> usage nul ; fréquence de la cognition divisée par deux -> moitié.
class SyntheticLoad {
 public:
  SyntheticLoad(platform::Bus& bus, const platform::Clock& clock, std::string component, idl::LoadClass cls, std::int32_t budget_mc)
      : component_(std::move(component)),
        cls_(cls),
        budget_(budget_mc),
        out_(bus, clock, ("load/" + component_).c_str(), p3::topics::kResourceReports) {
    sub_ = bus.subscribe(p3::topics::kShedDirective, [this](std::string_view, const platform::MessagePtr& m) {
      if (const auto d = executive::decode<idl::ShedDirective>(*m)) allowed_ = p3::allowed_of(*d, cls_);
    });
  }
  SyntheticLoad(const SyntheticLoad&) = delete;
  SyntheticLoad& operator=(const SyntheticLoad&) = delete;

  void set_demand(std::int32_t mc) { demand_ = std::max<std::int32_t>(mc, 0); }
  std::int32_t demand() const { return demand_; }
  std::int32_t allowed_permille() const { return allowed_; }
  std::int32_t used() const { return static_cast<std::int32_t>(static_cast<std::int64_t>(demand_) * allowed_ / 1000); }
  const std::string& component() const { return component_; }
  idl::LoadClass cls() const { return cls_; }

  void report(TimeNs now, std::uint64_t tick_seq) {
    idl::ResourceReport r;
    r.component = component_;
    r.cls = cls_;
    r.used_millicores = used();
    r.budget_millicores = budget_;
    r.backlog_ms = 0;
    r.tick_seq = tick_seq;
    out_.send(r, now, {}, 0, idl::Provenance::observed);
  }

 private:
  std::string component_;
  idl::LoadClass cls_;
  std::int32_t budget_;
  executive::Out<idl::ResourceReport> out_;
  std::int32_t demand_ = 0;
  std::int32_t allowed_ = 1000;
  platform::Subscription sub_;
};

// ------------------------------------------------------------------------------------------------------------------ processeur partagé (modèle)

// MODÈLE de la part de calcul PARTAGÉE (cœurs non réservés ; PRF-03 : A et SEC ont leurs cœurs isolés, hors de ce modèle).
//   * à chaque tick, les modules demandent `demand` millicores ; la capacité est `capacity` millicores (1 millicore = 100 unités = 100 µs par tick de 100 ms) ;
//   * le travail non fait s'accumule en file : file' = max(0, file + demande - capacité) ; le délai de file est le temps de la vider à pleine capacité ;
//   * la perception minimale (capture -> événement de changement, PRF-02 : <= 300 ms) met son travail propre PLUS le délai de file.
// Simplifications assumées : processeur partagé équitable, pas de priorités ni de cœurs isolés pour la perception, pas de GPU, pas de mémoire ;
// c'est un modèle qui sépare « le gouverneur évite l'embouteillage » de « le matériel est assez rapide », il ne mesure pas le second.
struct CpuModelConfig {
  std::int64_t capacity_mc = 4000;
  TimeNs tick_ns = 100'000'000;
  TimeNs perception_work_ns = 60'000'000;       // capture -> événement sans contention (valeur initiale à calibrer)
  TimeNs perception_deadline_ns = 300'000'000;  // PRF-02 / MON-06 : capture -> événement de changement
};

class CpuModel {
 public:
  explicit CpuModel(CpuModelConfig c = CpuModelConfig{}) : c_(c) {}
  void on_tick(std::int64_t demand_mc) {
    const std::int64_t cap_units = c_.capacity_mc * 100;
    backlog_units_ = std::max<std::int64_t>(0, backlog_units_ + std::max<std::int64_t>(demand_mc, 0) * 100 - cap_units);
    queue_delay_ns_ = backlog_units_ * c_.tick_ns / std::max<std::int64_t>(cap_units, 1);
    latency_ns_ = c_.perception_work_ns + queue_delay_ns_;
    ++ticks_;
    if (latency_ns_ > c_.perception_deadline_ns) ++misses_;
    peak_queue_ns_ = std::max(peak_queue_ns_, queue_delay_ns_);
    peak_latency_ns_ = std::max(peak_latency_ns_, latency_ns_);
    peak_demand_mc_ = std::max(peak_demand_mc_, demand_mc);
    latencies_.push_back(latency_ns_);
  }
  const CpuModelConfig& config() const { return c_; }
  TimeNs queue_delay_ns() const { return queue_delay_ns_; }
  TimeNs latency_ns() const { return latency_ns_; }
  TimeNs peak_queue_ns() const { return peak_queue_ns_; }
  TimeNs peak_latency_ns() const { return peak_latency_ns_; }
  std::int64_t peak_demand_mc() const { return peak_demand_mc_; }
  std::int64_t backlog_units() const { return backlog_units_; }
  std::uint64_t ticks() const { return ticks_; }
  std::uint64_t deadline_misses() const { return misses_; }
  const std::vector<TimeNs>& latencies() const { return latencies_; }

 private:
  CpuModelConfig c_;
  std::int64_t backlog_units_ = 0;
  TimeNs queue_delay_ns_ = 0, latency_ns_ = 0, peak_queue_ns_ = 0, peak_latency_ns_ = 0;
  std::int64_t peak_demand_mc_ = 0;
  std::uint64_t ticks_ = 0, misses_ = 0;
  std::vector<TimeNs> latencies_;
};

// ------------------------------------------------------------------------------------------------------------------ équilibre (double de A)

struct BalanceParams {
  double com_height_m = 0.45;
  double kp = 80.0, kd = 12.0;  // pôles : s^2 + 12 s + (80 - g/h) ; amortissement ~ 0,8
  double gait_hz = 2.2;
  double gait_gain = 1.6;       // rad/s^2 par m/s de vitesse
  double process_noise = 0.3;   // rad/s^2, uniforme
  double sensor_noise = 0.002;  // rad
  double gyro_noise = 0.02;     // rad/s
  double fall_rad = 0.30;
  double dt_s = 0.002;
};

// Deux pendules inversés (sagittal et latéral) régulés par un PD à 500 Hz. Entrées : la VITESSE de marche (l'excitation de la démarche) et, pour
// les essais, des poussées à dates fixées. Sorties : angles, vitesses angulaires, marge de stabilité (1000 = parfaitement droit, 0 = chute).
// Aucune référence au bus, à l'horloge simulée ni à un module cognitif : l'état suivant ne dépend que de l'état, de la vitesse et de la graine.
// `coupling` (essai de sensibilité seulement) branche une valeur « cognitive » dans la régulation : c'est la faute que le test d'indépendance doit voir.
class SimBalance {
 public:
  using Params = BalanceParams;
  explicit SimBalance(std::uint64_t seed = 99, Params p = Params{}) : p_(p), rng_(seed) {}

  void schedule_push(double at_s, double d_omega_sagittal, double d_omega_lateral) { pushes_.push_back({at_s, d_omega_sagittal, d_omega_lateral, false}); }
  void set_coupling(double value) { coupling_ = value; }  // valeur cognitive illégitime (essai de sensibilité)

  void step(double speed_mps) {
    namespace dm = platform::detmath;
    const double g = 9.80665;
    for (Push& pu : pushes_) {
      if (!pu.done && t_ >= pu.at_s) {
        omega_[0] += pu.ds;
        omega_[1] += pu.dl;
        pu.done = true;
      }
    }
    const double w = dm::kTwoPi * p_.gait_hz * t_;
    const double forcing[2] = {p_.gait_gain * speed_mps * dm::det_sin(w), 0.5 * p_.gait_gain * speed_mps * dm::det_sin(0.5 * w + 1.0)};
    for (std::size_t a = 0; a < 2; ++a) {
      const double th_m = theta_[a] + p_.sensor_noise * unit();
      const double om_m = omega_[a] + p_.gyro_noise * unit();
      const double u = -p_.kp * th_m - p_.kd * om_m;
      const double alpha = g / p_.com_height_m * theta_[a] + u + forcing[a] + p_.process_noise * unit() + coupling_;
      omega_[a] += alpha * p_.dt_s;
      theta_[a] += omega_[a] * p_.dt_s;
      peak_theta_ = std::max(peak_theta_, std::fabs(theta_[a]));
    }
    t_ += p_.dt_s;
    ++steps_;
    const std::int32_t m = margin_permille();
    min_margin_ = std::min(min_margin_, m);
    mix(theta_[0]);
    mix(theta_[1]);
    mix(omega_[0]);
    mix(omega_[1]);
  }
  std::int32_t margin_permille() const {
    const double worst = std::max(std::fabs(theta_[0]), std::fabs(theta_[1]));
    return static_cast<std::int32_t>(std::clamp(1000.0 * (1.0 - worst / p_.fall_rad), 0.0, 1000.0));
  }
  std::int32_t min_margin_permille() const { return min_margin_; }
  double peak_theta() const { return peak_theta_; }
  std::uint64_t steps() const { return steps_; }
  std::uint64_t digest() const { return digest_; }
  double time_s() const { return t_; }

 private:
  struct Push {
    double at_s, ds, dl;
    bool done;
  };
  double unit() { return static_cast<double>(rng_.range(-1'000'000, 1'000'000)) / 1'000'000.0; }  // [-1, 1] : une division IEEE, reproductible
  void mix(double v) {
    std::uint64_t bits = 0;
    static_assert(sizeof bits == sizeof v);
    std::memcpy(&bits, &v, sizeof v);
    for (int i = 0; i < 8; ++i) {
      digest_ ^= (bits >> (8 * i)) & 0xFFU;
      digest_ *= 0x100000001B3ULL;
    }
  }
  Params p_;
  platform::SplitMix64 rng_;
  std::array<double, 2> theta_{}, omega_{};
  std::vector<Push> pushes_;
  double t_ = 0.0, coupling_ = 0.0, peak_theta_ = 0.0;
  std::int32_t min_margin_ = 1000;
  std::uint64_t steps_ = 0, digest_ = 0xCBF29CE484222325ULL;
};

// ------------------------------------------------------------------------------------------------------------------ scène sonore sur le bus

// Réseau de micros simulé : une trame de 256 échantillons tous les 16 ms, publiée depuis step() (jamais depuis un gestionnaire).
class SoundFeeder {
 public:
  SoundFeeder(platform::Bus& bus, const platform::Clock& clock, SoundScene scene = SoundScene{})
      : scene_(std::move(scene)), out_(bus, clock, "hal/mics", p3::topics::kMicFrames) {}
  SoundScene& scene() { return scene_; }
  void set_enabled(bool on) { enabled_ = on; }
  std::uint64_t frames() const { return frames_; }
  const std::vector<std::uint64_t>& frame_msg_ids() const { return ids_; }
  // Publie toutes les trames dues à l'instant `now` (le pas du banc divise 16 ms : au plus une trame par pas).
  void step(TimeNs now) {
    if (next_ns_ < 0) next_ns_ = now + kFrameNs;
    while (enabled_ && now >= next_ns_) {
      const platform::MessagePtr m = out_.send(scene_.next(), next_ns_, {}, 0, idl::Provenance::observed, "base_link");
      if (ids_.size() < 100'000) ids_.push_back(m->env.msg_id);
      ++frames_;
      next_ns_ += kFrameNs;
    }
    if (!enabled_ && now >= next_ns_) next_ns_ = now + kFrameNs;
  }
  static constexpr TimeNs kFrameNs = 16'000'000;

 private:
  SoundScene scene_;
  executive::Out<idl::MicArrayFrame> out_;
  bool enabled_ = true;
  TimeNs next_ns_ = -1;
  std::uint64_t frames_ = 0;
  std::vector<std::uint64_t> ids_;
};

// Une personne qui marche en ligne droite : une observation à 10 Hz, bruitée de façon reproductible (le double de la perception de P1).
class WalkerPerson {
 public:
  WalkerPerson(SimPerception& perception, std::uint64_t track, double x0, double y0, double vx, double vy, double noise_m = 0.03, std::uint64_t seed = 5)
      : perception_(perception), track_(track), x0_(x0), y0_(y0), vx_(vx), vy_(vy), noise_(noise_m), rng_(seed) {}
  void set_label(std::string l) { label_ = std::move(l); }
  void set_active(bool on) { active_ = on; }
  void set_start(TimeNs t) { start_ = t; }
  double x_at(TimeNs t) const { return x0_ + vx_ * static_cast<double>(t - start_) * 1e-9; }
  double y_at(TimeNs t) const { return y0_ + vy_ * static_cast<double>(t - start_) * 1e-9; }
  std::uint64_t track() const { return track_; }
  void step(TimeNs now) {
    if (!active_ || now < start_ || now % 100'000'000 != 0) return;
    const double nx = noise_ * static_cast<double>(rng_.range(-1000, 1000)) / 1000.0;
    const double ny = noise_ * static_cast<double>(rng_.range(-1000, 1000)) / 1000.0;
    const bool first = !seen_;
    seen_ = true;
    perception_.observe(now, track_, label_, x_at(now) + nx, y_at(now) + ny, std::max(noise_, 0.02), first ? idl::ChangeKind::appearance : idl::ChangeKind::displacement, first);
  }

 private:
  SimPerception& perception_;
  std::uint64_t track_;
  double x0_, y0_, vx_, vy_, noise_;
  platform::SplitMix64 rng_;
  std::string label_ = "person";
  bool active_ = true, seen_ = false;
  TimeNs start_ = 0;
};

// ------------------------------------------------------------------------------------------------------------------ le banc

struct P3Options {
  RigConfig rig;
  bool with_stores = true;       // doubles de P1 : modèle du monde, mémoire épisodique, magasin de scénarios, index vectoriel
  bool with_simulation = true;
  bool with_affect = true;
  bool with_audio = true;
  bool with_temporal = true;
  bool with_intuition = true;
  bool with_governor = true;
  bool with_self_services = true;  // savoir (SOI-03) et introspection (SOI-04)
  bool paranoid = false;           // les doubles de P1 écoutent AUSSI tous les topics de l'imagination (scénarios, statuts, hypothèses d'intuition) : la barrière doit tenir
  simulation::SimServiceConfig sim;
  simulation::HypothesisProvider sim_provider;  // « IA générative » du banc : ne peut que proposer des hypothèses (SIM-04) ; vide par défaut
  p3::LoadConfig gov;
  affect::AffectSystemConfig affect_cfg;
  audio::AudioConfig audio_cfg;
  world::TemporalConfig temporal_cfg;
  CpuModelConfig cpu;

  P3Options() { rig.step_ns = 2'000'000; }  // 500 Hz : la boucle d'équilibre, et des trames de 16 ms qui tombent juste
  static P3Options p2_only() {
    P3Options o;
    o.with_stores = o.with_simulation = o.with_affect = o.with_audio = o.with_temporal = o.with_intuition = o.with_governor = o.with_self_services = false;
    return o;
  }
};

class P3Rig {
 public:
  explicit P3Rig(P3Options o = P3Options{}, executive::ExecConfig ecfg = executive::ExecConfig{}, executive::ExecOptions eopt = executive::ExecOptions{})
      : opt(o),
        base(o.rig, std::move(ecfg), std::move(eopt)),
        ledger(base.bus, base.clock),
        cpu(o.cpu),
        sound(base.bus, base.clock),
        balance(99),
        pose(base.bus),
        pose_out(base.bus, base.clock, p3::topics::kSrcPoseFeed, p3::topics::kRobotPose) {
    platform::Bus& bus = base.bus;
    const platform::Clock& clk = base.clock;
    // La position du robot arrive PAR LE BUS (estimation d'état, journalisée donc rejouable), jamais par un accès direct au double de locomotion.
    const auto robot_xy = [this]() { return pose.xy(); };
    base.attention().set_robot_position_provider(robot_xy);
    if (o.with_stores) {
      world = std::make_unique<StandInWorldModel>(bus, clk);
      episodic = std::make_unique<StandInEpisodicMemory>(bus, clk);
      scenarios = std::make_unique<ScenarioStore>(bus, clk);
      vindex = std::make_unique<memory::VectorIndex>();
      vindex_sub = bus.subscribe(executive::topics::kObservations, [this](std::string_view t, const platform::MessagePtr& m) { vindex->add_message(t, *m); });
      if (o.paranoid) {  // câblage fautif volontaire : tout ce que l'imagination publie arrive aussi aux consommateurs d'observations
        for (const char* topic : {p3::topics::kSimScenarios, p3::topics::kSimStatus, p3::topics::kIntuition}) {
          world->listen(bus, topic);
          episodic->listen(bus, topic);
          vindex_sub_paranoid.push_back(bus.subscribe(topic, [this](std::string_view t, const platform::MessagePtr& m) { vindex->add_message(t, *m); }));
        }
      }
    }
    if (o.with_affect) {
      affect = std::make_unique<affect::AffectSystem>(bus, clk, o.affect_cfg);
      affect->set_robot_position_provider(robot_xy);
    }
    if (o.with_audio) audio = std::make_unique<audio::AudioNode>(bus, clk, o.audio_cfg);
    if (o.with_temporal) temporal = std::make_unique<world::TemporalNode>(bus, clk, o.temporal_cfg);
    if (o.with_intuition) intuition = std::make_unique<simulation::IntuitionNode>(bus, clk);
    if (o.with_simulation && world) simulation = std::make_unique<simulation::SimulationService>(bus, clk, *world, o.sim, o.sim_provider);
    if (o.with_self_services && episodic) {
      knowledge = std::make_unique<self::KnowledgeService>(bus, clk, *episodic);
      introspection = std::make_unique<self::IntrospectionService>(bus, clk);
    }
    if (o.with_governor) governor = std::make_unique<p3::LoadGovernor>(bus, clk, o.gov);  // dernier : voit, à chaque tick, les rapports de tous les autres
  }
  P3Rig(const P3Rig&) = delete;
  P3Rig& operator=(const P3Rig&) = delete;

  SyntheticLoad& add_load(const std::string& component, idl::LoadClass cls, std::int32_t budget_mc, std::int32_t demand_mc) {
    loads.push_back(std::make_unique<SyntheticLoad>(base.bus, base.clock, component, cls, budget_mc));
    loads.back()->set_demand(demand_mc);
    return *loads.back();
  }
  SyntheticLoad* load(const std::string& component) {
    for (auto& l : loads) {
      if (l->component() == component) return l.get();
    }
    return nullptr;
  }
  WalkerPerson& add_person(std::uint64_t track, double x0, double y0, double vx, double vy, double noise_m = 0.03) {
    people.push_back(std::make_unique<WalkerPerson>(base.perception, track, x0, y0, vx, vy, noise_m, 5 + track));
    people.back()->set_start(base.clock.now_ns());
    return *people.back();
  }

  // « Panne totale de la cognition de P3 » : tous les modules de P3 disparaissent d'un coup (abonnements compris) ; le reste continue.
  void kill_p3() {
    introspection.reset();
    knowledge.reset();
    simulation.reset();
    governor.reset();
    intuition.reset();
    temporal.reset();
    audio.reset();
    affect.reset();
    killed_ = true;
  }
  bool killed() const { return killed_; }

  void step() {
    const auto t0 = std::chrono::steady_clock::now();
    const TimeNs before = base.clock.now_ns();
    const double px = base.loco.x(), py = base.loco.y();
    base.step();
    const TimeNs now = base.clock.now_ns();
    sound.step(now);
    for (auto& p : people) p->step(now);
    const bool tick_step = now % opt.rig.tick_ns == 0;
    if (tick_step) {
      const std::uint64_t seq = static_cast<std::uint64_t>(now / opt.rig.tick_ns);
      for (auto& l : loads) l->report(now, seq);
      cpu.on_tick(ledger.demand_mc(now, 1'000'000'000));
    }
    const double dt = static_cast<double>(now - before) * 1e-9;
    const double dx = base.loco.x() - px, dy = base.loco.y() - py;
    const double speed = dt > 0.0 ? std::sqrt(dx * dx + dy * dy) / dt : 0.0;
    balance.step(speed);
    if (tick_step) {  // l'estimation d'état de A : une pose par période de tick (10 Hz), entrée de l'attention et de l'affect
      idl::RobotPose rp;
      rp.pose.x_m = base.loco.x();
      rp.pose.y_m = base.loco.y();
      rp.pose.yaw_rad = 0.0;
      rp.speed_mps = static_cast<float>(speed);
      rp.estimated_ns = now;
      pose_out.send(rp, now, {}, 0, idl::Provenance::observed);
    }
    walk_mix(base.loco.x());
    walk_mix(base.loco.y());
    max_speed_ = std::max(max_speed_, speed);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    worst_step_ms_ = std::max(worst_step_ms_, ms);
    if (tick_step) tick_wall_ms_.push_back(ms);
  }
  void run_for(TimeNs d) {
    const TimeNs end = base.clock.now_ns() + d;
    while (base.clock.now_ns() < end) step();
  }
  template <class Pred>
  bool run_until(Pred pred, TimeNs max_d) {
    const TimeNs end = base.clock.now_ns() + max_d;
    while (base.clock.now_ns() < end) {
      if (pred()) return true;
      step();
    }
    return pred();
  }
  void run_to(TimeNs t_abs) {
    while (base.clock.now_ns() < t_abs) step();
  }

  double worst_step_ms() const { return worst_step_ms_; }
  const std::vector<double>& tick_wall_ms() const { return tick_wall_ms_; }
  double tick_wall_percentile(double q) const {
    if (tick_wall_ms_.empty()) return 0.0;
    std::vector<double> v = tick_wall_ms_;
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, static_cast<std::size_t>(static_cast<double>(v.size()) * q))];
  }
  std::uint64_t walk_digest() const { return walk_digest_; }
  double max_speed() const { return max_speed_; }
  bool finish_log() { return base.finish_log(); }

  P3Options opt;
  ExecRig base;  // exécutif, attention, soi, locomotion, batterie, sécurité, perception simulés, enregistreur, sonde
  ResourceLedger ledger;
  CpuModel cpu;
  SoundFeeder sound;
  SimBalance balance;
  p3::PoseTracker pose;                   // la pose du robot telle que le bus la porte
  executive::Out<idl::RobotPose> pose_out;  // le double de l'estimation d'état (source hal/pose) : une ENTRÉE, rejouée telle quelle
  std::unique_ptr<StandInWorldModel> world;
  std::unique_ptr<StandInEpisodicMemory> episodic;
  std::unique_ptr<ScenarioStore> scenarios;
  std::unique_ptr<memory::VectorIndex> vindex;
  platform::Subscription vindex_sub;
  std::vector<platform::Subscription> vindex_sub_paranoid;
  std::unique_ptr<affect::AffectSystem> affect;
  std::unique_ptr<audio::AudioNode> audio;
  std::unique_ptr<world::TemporalNode> temporal;
  std::unique_ptr<simulation::IntuitionNode> intuition;
  std::unique_ptr<simulation::SimulationService> simulation;
  std::unique_ptr<self::KnowledgeService> knowledge;
  std::unique_ptr<self::IntrospectionService> introspection;
  std::unique_ptr<p3::LoadGovernor> governor;
  std::vector<std::unique_ptr<SyntheticLoad>> loads;
  std::vector<std::unique_ptr<WalkerPerson>> people;

 private:
  void walk_mix(double v) {
    std::uint64_t bits = 0;
    std::memcpy(&bits, &v, sizeof v);
    for (int i = 0; i < 8; ++i) {
      walk_digest_ ^= (bits >> (8 * i)) & 0xFFU;
      walk_digest_ *= 0x100000001B3ULL;
    }
  }
  bool killed_ = false;
  double worst_step_ms_ = 0.0, max_speed_ = 0.0;
  std::vector<double> tick_wall_ms_;
  std::uint64_t walk_digest_ = 0xCBF29CE484222325ULL;
};

// Demande de simulation prête à l'emploi (le même format que le service attend ; jamais une commande motrice).
inline idl::SimulationRequest make_sim_request(std::uint64_t id, idl::SimKind kind, std::int32_t horizon_ms, std::int64_t budget_units, bool speculative,
                                               std::vector<std::string> hypotheses = {}, std::vector<std::uint64_t> subjects = {}) {
  idl::SimulationRequest r;
  r.request_id = id;
  r.kind = kind;
  r.horizon_ms = horizon_ms;
  r.budget_units = budget_units;
  r.speculative = speculative;
  r.seed = 1;
  r.subject_tracks = std::move(subjects);
  r.hypotheses_wanted = std::move(hypotheses);
  r.speed_mps = 0.0F;
  r.reason = speculative ? "banc G3 : simulation spéculative" : "banc G3 : simulation pour une décision";
  return r;
}

}  // namespace acai::sim
