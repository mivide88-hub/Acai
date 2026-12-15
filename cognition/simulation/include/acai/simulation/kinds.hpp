// Les cinq types de simulation (SIM-04) : perceptive, événementielle, prédictive, comportementale, sociale.
//
// Toutes travaillent sur une COPIE PAR VALEUR du modèle du monde (SIM-01) : le constructeur d'une tâche prend un WorldSnapshot et ne garde
// aucun pointeur vers la source. Toutes produisent un SimResult dont les entités portent des identifiants virtuels (bit 62, jamais un
// identifiant de piste réel) et une liste d'hypothèses explicites : celles qu'on a supposées, celles qu'on a inventées sur demande, celles
// que la mémoire fournit comme a priori. L'IA générative n'a de place que dans la production d'hypothèses (HypothesisProvider du service) :
// ce qu'elle propose entre ici comme « inventée » avec une confiance faible, jamais comme observation (SIM-04, SIM-02).
//
// Syntaxe des hypothèses demandées (SimulationRequest.hypotheses_wanted) :
//   invent:<étiquette>:<x_mm>:<y_mm>[:<vx_mm_s>:<vy_mm_s>]   un objet imaginé (confiance 100 ‰)
//   assume:<texte>                                            une supposition de travail (confiance 500 ‰)
//   prior:<texte>                                             un a priori issu de la mémoire (confiance 700 ‰)
// Toute autre forme est refusée (la simulation ne devine pas ce qu'on lui demande d'imaginer).
//
// Déterminisme : + - * / et sqrt ; le modèle de mouvement prédictif est celui du modèle temporel (world::predict_state).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "acai/idl/idl.hpp"
#include "acai/platform/detmath.hpp"
#include "acai/simulation/runner.hpp"
#include "acai/simulation/world_snapshot.hpp"
#include "acai/world/temporal_model.hpp"

namespace acai::simulation {

struct Invented {
  std::string label;
  double x = 0.0, y = 0.0, vx = 0.0, vy = 0.0;
};
struct ParsedHyp {
  idl::HypothesisOrigin origin = idl::HypothesisOrigin::assumed;
  std::string statement;
  std::int32_t confidence = 500;
  std::optional<Invented> obj;
};

inline std::string milli_str(double v) {  // 3 décimales sans passer par printf (déterminisme, pas de dépendance à la locale)
  const bool neg = v < 0.0;
  auto m = static_cast<std::int64_t>((neg ? -v : v) * 1000.0 + 0.5);
  std::string s = std::to_string(m / 1000) + "." + std::string(m % 1000 < 100 ? (m % 1000 < 10 ? "00" : "0") : "") + std::to_string(m % 1000);
  return (neg && m != 0 ? "-" : "") + s;
}

namespace detail {
inline std::vector<std::string> split_colon(const std::string& s) {
  std::vector<std::string> out;
  std::size_t start = 0;
  for (;;) {
    const std::size_t p = s.find(':', start);
    if (p == std::string::npos) {
      out.push_back(s.substr(start));
      return out;
    }
    out.push_back(s.substr(start, p - start));
    start = p + 1;
  }
}
inline bool parse_mm(const std::string& s, double& out) {
  if (s.empty() || s.size() > 8) return false;
  std::size_t i = (s[0] == '-' || s[0] == '+') ? 1 : 0;
  if (i >= s.size()) return false;
  std::int64_t v = 0;
  for (; i < s.size(); ++i) {
    if (s[i] < '0' || s[i] > '9') return false;
    v = v * 10 + (s[i] - '0');
  }
  if (v > 100000) return false;  // 100 m (ou 100 m/s) : au-delà, c'est une faute de frappe
  out = static_cast<double>(s[0] == '-' ? -v : v) / 1000.0;
  return true;
}
inline double mass_of(const std::string& label) {
  if (label.find("person") != std::string::npos) return 70.0;
  if (label.find("ball") != std::string::npos) return 0.5;
  return 5.0;
}
inline bool is_person(const std::string& label) { return label.find("person") != std::string::npos; }
}  // namespace detail

inline std::optional<ParsedHyp> parse_hypothesis(const std::string& s, std::string* err = nullptr) {
  const auto fail = [&](const char* m) -> std::optional<ParsedHyp> {
    if (err != nullptr) *err = m;
    return std::nullopt;
  };
  if (s.size() > 160) return fail("hypothèse trop longue");
  ParsedHyp h;
  if (s.rfind("invent:", 0) == 0) {
    const auto parts = detail::split_colon(s);
    if ((parts.size() != 4 && parts.size() != 6) || parts[1].empty() || parts[1].size() > 32) return fail("invent: attend <étiquette>:<x_mm>:<y_mm>[:<vx>:<vy>]");
    Invented o;
    o.label = parts[1];
    if (!detail::parse_mm(parts[2], o.x) || !detail::parse_mm(parts[3], o.y)) return fail("invent: coordonnées invalides");
    if (parts.size() == 6 && (!detail::parse_mm(parts[4], o.vx) || !detail::parse_mm(parts[5], o.vy))) return fail("invent: vitesse invalide");
    h.origin = idl::HypothesisOrigin::invented;
    h.confidence = 100;
    h.statement = "un objet imaginé « " + o.label + " » existe en (" + milli_str(o.x) + " ; " + milli_str(o.y) + ") m";
    h.obj = std::move(o);
    return h;
  }
  if (s.rfind("assume:", 0) == 0 && s.size() > 7) {
    h.origin = idl::HypothesisOrigin::assumed;
    h.confidence = 500;
    h.statement = s.substr(7);
    return h;
  }
  if (s.rfind("prior:", 0) == 0 && s.size() > 6) {
    h.origin = idl::HypothesisOrigin::prior;
    h.confidence = 700;
    h.statement = s.substr(6);
    return h;
  }
  return fail("hypothèse : forme inconnue (invent:, assume: ou prior:)");
}

struct SimParams {
  idl::SimKind kind = idl::SimKind::predictive;
  std::uint64_t request_id = 0;
  std::int32_t horizon_ms = 3000;
  std::int32_t step_ms = 20;
  std::vector<std::uint64_t> subjects;
  bool has_target = false;
  double tx = 0.0, ty = 0.0, tyaw = 0.0;
  double speed_mps = 0.8;
  std::vector<ParsedHyp> hyps;
  std::size_t max_entities = 128;
};

struct SimResult {
  std::string label;
  std::vector<idl::SimHypothesis> hypotheses;
  std::vector<idl::ImaginedEntity> entities;
  std::vector<idl::ImaginedEvent> events;
  std::vector<idl::PredictedTrack> tracks;
  std::vector<idl::Param> metrics;
};

class ResultJob : public SimJob {
 public:
  // Valide quand done(). Finalise au besoin : une tâche déjà terminée au départ (comportementale sans destination) n'est jamais « avancée » par
  // l'exécuteur, et ne doit pas pour autant rendre un résultat vide, sans libellé ni hypothèses (SIM-04 : les hypothèses accompagnent toujours).
  virtual const SimResult& result() = 0;
};

namespace detail {

class JobBase : public ResultJob {
 public:
  std::uint64_t steps() const override { return steps_; }
  bool done() const override { return t_ms_ >= horizon_ms_ || stop_; }
  const SimResult& result() override {
    ensure_final();
    return res_;
  }

  std::int64_t advance(std::int64_t max_units) override {
    std::int64_t used = 0;
    while (!done() && used < max_units) {
      used += step_once();
      t_ms_ += step_ms_;
      ++steps_;
    }
    ensure_final();
    return used;
  }

 protected:
  JobBase(WorldSnapshot snap, SimParams p) : snap_(std::move(snap)), p_(std::move(p)) {
    step_ms_ = std::max<std::int32_t>(p_.step_ms, 1);
    horizon_ms_ = std::max<std::int32_t>(p_.horizon_ms, step_ms_);
    for (const SnapEntity& e : snap_.entities) {
      if (is_virtual_id(e.track_id)) continue;  // défense en profondeur : la copie ne contient jamais d'imaginé (SIM-02)
      if (ents_.size() >= p_.max_entities) break;
      ents_.push_back(e);
    }
    for (const ParsedHyp& h : p_.hyps) {
      if (!h.obj || ents_.size() >= p_.max_entities) continue;
      SnapEntity e;
      e.track_id = 0;
      e.label = h.obj->label;
      e.position = {h.obj->x, h.obj->y, 0.0};
      e.velocity = {h.obj->vx, h.obj->vy, 0.0};
      e.velocity_known = true;
      e.dynamic = h.obj->vx != 0.0 || h.obj->vy != 0.0;
      e.existence_permille = h.confidence;
      e.radius_m = 0.2;
      e.sd_m = 0.0;
      ents_.push_back(e);
    }
  }

  void ensure_final() {
    if (done() && !finalized_) {
      finalized_ = true;
      finalize();
    }
  }

  virtual std::int64_t step_once() = 0;  // avance de step_ms ; retourne les unités consommées
  virtual void finalize() = 0;           // remplit res_ (appelé une fois, à la fin)

  std::uint64_t vid(std::size_t i) const { return kVirtualIdBit | ((p_.request_id & 0xFFFFFFFFULL) << 16) | static_cast<std::uint64_t>(i + 1); }
  double dt() const { return static_cast<double>(step_ms_) * 1e-3; }

  void base_result(const char* label, std::vector<std::string> assumptions) {
    res_.label = label;
    std::uint32_t id = 0;
    for (std::string& a : assumptions) res_.hypotheses.push_back({++id, idl::HypothesisOrigin::assumed, std::move(a), 900});
    for (const ParsedHyp& h : p_.hyps) res_.hypotheses.push_back({++id, h.origin, h.statement, h.confidence});
  }
  void export_entity(std::size_t i, const std::array<double, 3>& pos, const std::array<double, 3>& vel, double sd) {
    idl::ImaginedEntity e;
    e.virtual_id = vid(i);
    e.label = ents_[i].label;
    e.position_m = pos;
    e.velocity_mps = vel;
    e.sd_m = static_cast<float>(sd);
    e.existence_permille = ents_[i].existence_permille;
    e.from_track_id = ents_[i].track_id;
    res_.entities.push_back(std::move(e));
  }
  void metric(const char* key, const std::string& v) { res_.metrics.push_back({key, v}); }

  WorldSnapshot snap_;
  SimParams p_;
  std::vector<SnapEntity> ents_;  // copie de travail (modifiable à volonté : ce n'est pas le monde)
  std::int32_t t_ms_ = 0, step_ms_ = 20, horizon_ms_ = 3000;
  std::uint64_t steps_ = 0;
  bool finalized_ = false, stop_ = false;
  SimResult res_;
};

}  // namespace detail

// ---------------------------------------------------------------------------------------------------------------- événementielle

class EventSim final : public detail::JobBase {
 public:
  EventSim(WorldSnapshot s, SimParams p) : JobBase(std::move(s), std::move(p)), phys_(0.4, 0.0) {
    for (std::size_t i = 0; i < ents_.size(); ++i) {
      const SnapEntity& e = ents_[i];
      Body b;
      b.id = vid(i);
      b.x = e.position[0];
      b.y = e.position[1];
      b.vx = e.velocity_known && e.dynamic ? e.velocity[0] : 0.0;
      b.vy = e.velocity_known && e.dynamic ? e.velocity[1] : 0.0;
      b.radius = e.radius_m;
      b.mass = detail::mass_of(e.label);
      b.fixed = !e.dynamic;
      phys_.add(b);
    }
  }

 private:
  std::int64_t step_once() override { return phys_.step(dt(), t_ms_ + step_ms_, &contacts_); }
  void finalize() override {
    base_result("simulation événementielle : contacts entre entités sur l'horizon",
                {"les entités gardent leur vitesse jusqu'à un contact (pas d'intention, pas de frottement)",
                 "seules les entités de la copie du monde et celles qu'on a inventées existent",
                 "collisions élastiques partielles (restitution 0,4), disques rigides"});
    for (const Contact& c : contacts_) {
      res_.events.push_back({c.t_ms, "contact", c.a, c.b, "vitesse d'approche " + milli_str(c.closing_speed) + " m/s"});
    }
    const auto& bodies = phys_.bodies();
    for (std::size_t i = 0; i < bodies.size(); ++i) {
      export_entity(i, {bodies[i].x, bodies[i].y, ents_[i].position[2]}, {bodies[i].vx, bodies[i].vy, 0.0}, ents_[i].sd_m);
    }
    metric("contacts", std::to_string(contacts_.size()));
  }
  Physics2D phys_;
  std::vector<Contact> contacts_;
};

// ---------------------------------------------------------------------------------------------------------------- prédictive

class PredictiveSim final : public detail::JobBase {
 public:
  PredictiveSim(WorldSnapshot s, SimParams p) : JobBase(std::move(s), std::move(p)) {
    horizon_ms_ = step_ms_;  // un seul passage : les points sont calculés d'un coup depuis l'état initial
  }

 private:
  std::int64_t step_once() override {
    std::int64_t units = 0;
    const world::MotionParams mp;  // modèle de vitesse constante, bruit d'accélération 0,5 m/s² : celui du modèle temporel (SIM-05)
    std::vector<std::int32_t> hs;
    for (std::int32_t h = 500; h <= p_.horizon_ms && hs.size() < 12; h += 500) hs.push_back(h);
    if (hs.empty()) hs.push_back(p_.horizon_ms);
    for (std::size_t i = 0; i < ents_.size(); ++i) {
      const SnapEntity& e = ents_[i];
      if (!p_.subjects.empty() && std::find(p_.subjects.begin(), p_.subjects.end(), e.track_id) == p_.subjects.end() && e.track_id != 0) continue;
      if (p_.subjects.empty() && !(e.dynamic && e.velocity_known)) continue;
      const world::KalmanState s0 = world::state_from_gaussian(e.position[0], e.position[1], e.position[2], std::max(e.sd_m, 0.05), e.velocity[0],
                                                               e.velocity[1], 0.3);
      idl::PredictedTrack tr;
      tr.entity_id = vid(i);
      tr.model = "cv";
      for (const std::int32_t h : hs) {
        const world::KalmanState sp = world::predict_state(s0, mp, static_cast<double>(h) * 1e-3);
        idl::PredictionPoint pt;
        pt.horizon_ms = h;
        pt.position_m = {sp.x[0], sp.x[1], sp.z};
        pt.cov_xx = sp.P[0];
        pt.cov_xy = sp.P[1];
        pt.cov_yy = sp.P[5];
        tr.points.push_back(pt);
        units += world::kPredictUnitsPerHorizon;
      }
      units += 4;
      tracks_.push_back(std::move(tr));
      last_state_.push_back({i, world::predict_state(s0, mp, static_cast<double>(hs.back()) * 1e-3)});
    }
    return std::max<std::int64_t>(units, 1);
  }
  void finalize() override {
    base_result("simulation prédictive : positions à 0,5 s, 1 s... avec incertitude",
                {"vitesse constante, bruit d'accélération blanc (modèle temporel, SIM-05)", "aucune interaction entre entités ni avec le robot",
                 "chaque point déclare son horizon et sa covariance de position"});
    res_.tracks = std::move(tracks_);
    for (const auto& [i, s] : last_state_) {
      export_entity(i, {s.x[0], s.x[1], s.z}, {s.x[2], s.x[3], 0.0}, std::sqrt(std::max(s.P[0], 0.0)));
    }
    metric("tracks", std::to_string(res_.tracks.size()));
  }
  std::vector<idl::PredictedTrack> tracks_;
  std::vector<std::pair<std::size_t, world::KalmanState>> last_state_;
};

// ---------------------------------------------------------------------------------------------------------------- comportementale

class BehavioralSim final : public detail::JobBase {
 public:
  BehavioralSim(WorldSnapshot s, SimParams p) : JobBase(std::move(s), std::move(p)) {
    rx_ = snap_.robot_position[0];
    ry_ = snap_.robot_position[1];
    pos_.reserve(ents_.size());
    for (const SnapEntity& e : ents_) pos_.push_back({e.position[0], e.position[1]});
    min_clear_.assign(ents_.size(), 1e9);
    min_t_.assign(ents_.size(), 0);
    collided_.assign(ents_.size(), 0);
    speed_ = std::clamp(p_.speed_mps, 0.0, 3.0);
    if (!p_.has_target) stop_ = true;  // sans destination, il n'y a rien à jouer : résultat vide et explicite (voir finalize)
  }

 private:
  static constexpr double kRobotRadius = 0.35;
  std::int64_t step_once() override {
    const double d = dt();
    const double gx = p_.tx - rx_, gy = p_.ty - ry_;
    const double gd = std::sqrt(gx * gx + gy * gy);
    const double stepl = speed_ * d;
    if (gd <= stepl || gd < 0.05) {
      rx_ = p_.tx;
      ry_ = p_.ty;
      path_ += gd;
      goal_ms_ = t_ms_ + step_ms_;
      stop_ = true;
    } else {
      rx_ += gx / gd * stepl;
      ry_ += gy / gd * stepl;
      path_ += stepl;
    }
    for (std::size_t i = 0; i < ents_.size(); ++i) {
      const SnapEntity& e = ents_[i];
      if (e.dynamic && e.velocity_known) {
        pos_[i][0] += e.velocity[0] * d;
        pos_[i][1] += e.velocity[1] * d;
      }
      const double dx = pos_[i][0] - rx_, dy = pos_[i][1] - ry_;
      const double clear = std::sqrt(dx * dx + dy * dy) - kRobotRadius - e.radius_m;
      if (clear < min_clear_[i]) {
        min_clear_[i] = clear;
        min_t_[i] = t_ms_ + step_ms_;
      }
      if (clear <= 0.0 && collided_[i] == 0) {
        collided_[i] = 1;
        res_.events.push_back({t_ms_ + step_ms_, "collision", 0, vid(i), "le robot toucherait « " + e.label + " »"});
      }
    }
    return 2 + static_cast<std::int64_t>(ents_.size()) / 2;
  }
  void finalize() override {
    base_result(p_.has_target ? "simulation comportementale : le robot rejoint la destination" : "simulation comportementale : sans destination (rien à jouer)",
                {"le robot suit une ligne droite à vitesse constante, sans évitement", "les entités dynamiques gardent leur vitesse, sans réaction au robot",
                 "rayon du robot 0,35 m"});
    if (!p_.has_target) {  // rien n'a été joué : ni entités, ni événements, ni chiffres (« 0 collision » serait une affirmation sans fondement)
      metric("played", "false");
      return;
    }
    double worst = 1e9;
    std::size_t worst_i = 0;
    std::int32_t collisions = 0;
    for (std::size_t i = 0; i < ents_.size(); ++i) {
      collisions += collided_[i];
      if (min_clear_[i] < worst) {
        worst = min_clear_[i];
        worst_i = i;
      }
      if (min_clear_[i] < 0.5 && collided_[i] == 0) {
        res_.events.push_back({min_t_[i], "close_approach", 0, vid(i), "passage à " + milli_str(min_clear_[i]) + " m de « " + ents_[i].label + " »"});
      }
      export_entity(i, {pos_[i][0], pos_[i][1], ents_[i].position[2]}, {ents_[i].velocity[0], ents_[i].velocity[1], 0.0}, ents_[i].sd_m);
    }
    if (goal_ms_ >= 0) res_.events.push_back({goal_ms_, "goal_reached", 0, 0, "destination atteinte"});
    metric("min_clearance_m", ents_.empty() ? "n/a" : milli_str(worst));
    metric("min_clearance_entity", ents_.empty() ? "0" : std::to_string(vid(worst_i)));
    metric("collisions", std::to_string(collisions));
    metric("time_to_goal_s", goal_ms_ >= 0 ? milli_str(static_cast<double>(goal_ms_) * 1e-3) : "n/a");
    metric("path_length_m", milli_str(path_));
  }
  double rx_ = 0.0, ry_ = 0.0, speed_ = 0.8, path_ = 0.0;
  std::int32_t goal_ms_ = -1;
  std::vector<std::array<double, 2>> pos_;
  std::vector<double> min_clear_;
  std::vector<std::int32_t> min_t_;
  std::vector<std::uint8_t> collided_;
};

// ---------------------------------------------------------------------------------------------------------------- perceptive

class PerceptiveSim final : public detail::JobBase {
 public:
  PerceptiveSim(WorldSnapshot s, SimParams p) : JobBase(std::move(s), std::move(p)) { horizon_ms_ = step_ms_; }

 private:
  static constexpr double kRange = 8.0;
  static constexpr double kHalfFov = 1.0471975511965976;  // 60° de part et d'autre : champ de 120°
  std::int64_t step_once() override {
    const double vx = p_.has_target ? p_.tx : snap_.robot_position[0], vy = p_.has_target ? p_.ty : snap_.robot_position[1];
    const double yaw = p_.has_target ? p_.tyaw : snap_.robot_yaw_rad;
    const double cx = platform::detmath::det_cos(yaw), sx = platform::detmath::det_sin(yaw);
    std::int64_t units = 2;
    for (std::size_t i = 0; i < ents_.size(); ++i) {
      const SnapEntity& e = ents_[i];
      const double dx = e.position[0] - vx, dy = e.position[1] - vy;
      const double dist = std::sqrt(dx * dx + dy * dy);
      const double along = dx * cx + dy * sx;     // projection sur l'axe de visée
      const double lateral = -dx * sx + dy * cx;  // composante latérale
      const bool in_range = dist > 1e-9 && dist <= kRange;
      const bool in_fov = in_range && along > 0.0 && std::abs(lateral) <= along * 1.7320508075688772;  // tan(60°)
      std::uint64_t blocker = 0;
      if (in_fov) {
        for (std::size_t k = 0; k < ents_.size(); ++k) {
          if (k == i) continue;
          const SnapEntity& o = ents_[k];
          const double ox = o.position[0] - vx, oy = o.position[1] - vy;
          const double t = (ox * dx + oy * dy) / (dist * dist);  // abscisse du pied de l'écran sur le segment
          units += 1;
          if (t <= 0.0 || t >= 1.0) continue;
          const double px = ox - t * dx, py = oy - t * dy;
          if (px * px + py * py < o.radius_m * o.radius_m) {
            blocker = vid(k);
            break;
          }
        }
      }
      if (!in_fov) {
        ++out_;
        events_.push_back({0, "out_of_view", 0, vid(i), "« " + e.label + " » hors du champ ou de portée depuis le point de vue"});
      } else if (blocker != 0) {
        ++occluded_;
        events_.push_back({0, "occluded", blocker, vid(i), "« " + e.label + " » masqué"});
      } else {
        ++visible_;
        events_.push_back({0, "visible", 0, vid(i), "« " + e.label + " » visible à " + milli_str(dist) + " m"});
      }
    }
    return units;
  }
  void finalize() override {
    base_result("simulation perceptive : ce qui serait vu depuis ce point de vue",
                {"champ de vision de 120°, portée 8 m, entités opaques assimilées à des disques", "positions figées à l'instant de la copie (pas de mouvement)"});
    res_.events = std::move(events_);
    for (std::size_t i = 0; i < ents_.size(); ++i) export_entity(i, ents_[i].position, {0.0, 0.0, 0.0}, ents_[i].sd_m);
    metric("visible", std::to_string(visible_));
    metric("occluded", std::to_string(occluded_));
    metric("out_of_view", std::to_string(out_));
  }
  std::int32_t visible_ = 0, occluded_ = 0, out_ = 0;
  std::vector<idl::ImaginedEvent> events_;
};

// ---------------------------------------------------------------------------------------------------------------- sociale

class SocialSim final : public detail::JobBase {
 public:
  SocialSim(WorldSnapshot s, SimParams p) : JobBase(std::move(s), std::move(p)) {
    rx_ = snap_.robot_position[0];
    ry_ = snap_.robot_position[1];
    for (const SnapEntity& e : ents_) {
      P q;
      q.x = e.position[0];
      q.y = e.position[1];
      q.vx = q.v0x = e.velocity_known ? e.velocity[0] : 0.0;
      q.vy = q.v0y = e.velocity_known ? e.velocity[1] : 0.0;
      st_.push_back(q);
    }
    speed_ = std::clamp(p_.speed_mps, 0.0, 3.0);
  }

 private:
  struct P {
    double x = 0, y = 0, vx = 0, vy = 0, v0x = 0, v0y = 0, min_d = 1e9;
    bool violated = false, yielded = false;
  };
  static constexpr double kPersonalSpace = 1.2;  // m
  std::int64_t step_once() override {
    const double d = dt();
    if (p_.has_target) {
      const double gx = p_.tx - rx_, gy = p_.ty - ry_;
      const double gd = std::sqrt(gx * gx + gy * gy);
      if (gd > 0.05) {
        const double l = std::min(speed_ * d, gd);
        rx_ += gx / gd * l;
        ry_ += gy / gd * l;
      }
    }
    for (std::size_t i = 0; i < ents_.size(); ++i) {
      P& q = st_[i];
      if (!(ents_[i].dynamic || detail::is_person(ents_[i].label))) continue;
      if (detail::is_person(ents_[i].label)) {
        const double dx = q.x - rx_, dy = q.y - ry_;
        const double dist = std::sqrt(dx * dx + dy * dy);
        double ax = (q.v0x - q.vx) / 0.5, ay = (q.v0y - q.vy) / 0.5;  // retour à la vitesse désirée (temps de relaxation 0,5 s)
        if (dist < kPersonalSpace && dist > 1e-6) {
          const double push = 2.0 * (kPersonalSpace - dist) / kPersonalSpace;  // m/s²
          ax += push * dx / dist;
          ay += push * dy / dist;
        }
        q.vx += ax * d;
        q.vy += ay * d;
        const double n0 = std::sqrt(q.v0x * q.v0x + q.v0y * q.v0y), n1 = std::sqrt(q.vx * q.vx + q.vy * q.vy);
        if (n0 > 0.05 && n1 > 0.05 && (q.vx * q.v0x + q.vy * q.v0y) < 0.866 * n0 * n1 && !q.yielded) {  // écart de cap > 30°
          q.yielded = true;
          res_.events.push_back({t_ms_ + step_ms_, "person_yields", 0, vid(i), "« " + ents_[i].label + " » dévie pour laisser de la place"});
        }
      }
      q.x += q.vx * d;
      q.y += q.vy * d;
    }
    for (std::size_t i = 0; i < ents_.size(); ++i) {
      if (!detail::is_person(ents_[i].label)) continue;
      P& q = st_[i];
      const double dx = q.x - rx_, dy = q.y - ry_;
      const double dist = std::sqrt(dx * dx + dy * dy);
      q.min_d = std::min(q.min_d, dist);
      if (dist < kPersonalSpace && !q.violated) {
        q.violated = true;
        res_.events.push_back({t_ms_ + step_ms_, "personal_space", 0, vid(i), "le robot entre dans l'espace personnel de « " + ents_[i].label + " » (" + milli_str(dist) + " m)"});
      }
    }
    return 2 + static_cast<std::int64_t>(ents_.size());
  }
  void finalize() override {
    base_result("simulation sociale : réaction supposée des personnes au robot",
                {"les personnes évitent le robot en deçà de 1,2 m (force sociale simplifiée, coefficients non appris)",
                 "les personnes reviennent à leur vitesse initiale avec un temps de relaxation de 0,5 s", "le robot ne s'arrête ni ne dévie"});
    double min_person = 1e9;
    std::int32_t violations = 0;
    for (std::size_t i = 0; i < ents_.size(); ++i) {
      export_entity(i, {st_[i].x, st_[i].y, ents_[i].position[2]}, {st_[i].vx, st_[i].vy, 0.0}, ents_[i].sd_m);
      if (detail::is_person(ents_[i].label)) {
        min_person = std::min(min_person, st_[i].min_d);
        violations += st_[i].violated ? 1 : 0;
      }
    }
    metric("min_person_distance_m", min_person > 1e8 ? "n/a" : milli_str(min_person));
    metric("personal_space_violations", std::to_string(violations));
  }
  double rx_ = 0.0, ry_ = 0.0, speed_ = 0.8;
  std::vector<P> st_;
};

inline std::unique_ptr<ResultJob> make_job(WorldSnapshot snap, SimParams p) {
  switch (p.kind) {
    case idl::SimKind::perceptive:
      return std::make_unique<PerceptiveSim>(std::move(snap), std::move(p));
    case idl::SimKind::event:
      return std::make_unique<EventSim>(std::move(snap), std::move(p));
    case idl::SimKind::predictive:
      return std::make_unique<PredictiveSim>(std::move(snap), std::move(p));
    case idl::SimKind::behavioral:
      return std::make_unique<BehavioralSim>(std::move(snap), std::move(p));
    case idl::SimKind::social:
      return std::make_unique<SocialSim>(std::move(snap), std::move(p));
  }
  return nullptr;
}

}  // namespace acai::simulation
