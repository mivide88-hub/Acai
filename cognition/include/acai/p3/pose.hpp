// Pose du robot lue SUR LE BUS : l'entrée « où suis-je ? » de l'attention (distance au robot) et de l'affect (proximité).
//
// Pourquoi un message plutôt qu'une fonction qui interroge le double de locomotion : tout ce qui entre dans un module doit passer par le bus
// pour être journalisé, donc rejouable (PLT-10). Une entrée lue ailleurs rend le rejeu infidèle : c'est ce que SC-13 a montré, quatre messages
// de focus manquaient au journal rejoué, parce que la position du robot ne se trouvait pas dans le journal.
//
// Ce que garantit le suiveur :
//   - une pose n'est jamais imaginée : la même barrière de provenance que le modèle du monde la juge (cible « état observé ») ;
//   - une pose non finie, ou illisible, est comptée et ignorée : le suiveur garde la dernière pose valide ;
//   - une estimation plus ancienne que la courante n'écrase pas la courante (un relais rejoué en retard ne ramène pas le robot en arrière) ;
//   - tant qu'aucune pose n'est arrivée, la position est (0, 0) et `known()` vaut faux : le module consommateur peut le dire.
// Il ne décide de rien : il rend la dernière pose valide, à qui la demande.
#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <string_view>

#include "acai/executive/types.hpp"
#include "acai/p3/topics.hpp"
#include "acai/platform/bus.hpp"
#include "acai/platform/provenance.hpp"

namespace acai::p3 {

struct PoseStats {
  std::uint64_t accepted = 0;
  std::uint64_t refused_by_gate = 0;  // imaginée, source d'imagination, étiquette incohérente...
  std::uint64_t undecodable = 0;
  std::uint64_t non_finite = 0;
  std::uint64_t stale = 0;  // estimation plus ancienne que la courante
};

class PoseTracker {
 public:
  explicit PoseTracker(platform::Bus& bus)
      : sub_(bus.subscribe(topics::kRobotPose, [this](std::string_view topic, const platform::MessagePtr& m) { handle(topic, *m); })) {}

  std::array<double, 2> xy() const {
    std::lock_guard<std::mutex> lk(mu_);
    return {x_, y_};
  }
  double yaw() const {
    std::lock_guard<std::mutex> lk(mu_);
    return yaw_;
  }
  double speed_mps() const {
    std::lock_guard<std::mutex> lk(mu_);
    return speed_;
  }
  bool known() const {
    std::lock_guard<std::mutex> lk(mu_);
    return known_;
  }
  std::int64_t estimated_ns() const {
    std::lock_guard<std::mutex> lk(mu_);
    return last_ns_;
  }
  PoseStats stats() const {
    std::lock_guard<std::mutex> lk(mu_);
    return stats_;
  }

 private:
  void handle(std::string_view topic, const platform::Message& m) {
    std::lock_guard<std::mutex> lk(mu_);
    if (gate_.admit(m, topic) != platform::AdmitVerdict::admitted) {
      ++stats_.refused_by_gate;
      return;
    }
    const auto p = executive::decode<idl::RobotPose>(m);
    if (!p) {
      ++stats_.undecodable;
      return;
    }
    const double speed = static_cast<double>(p->speed_mps);
    if (!std::isfinite(p->pose.x_m) || !std::isfinite(p->pose.y_m) || !std::isfinite(p->pose.yaw_rad) || !std::isfinite(speed)) {
      ++stats_.non_finite;
      return;
    }
    if (known_ && p->estimated_ns < last_ns_) {
      ++stats_.stale;
      return;
    }
    x_ = p->pose.x_m;
    y_ = p->pose.y_m;
    yaw_ = p->pose.yaw_rad;
    speed_ = speed;
    last_ns_ = p->estimated_ns;
    known_ = true;
    ++stats_.accepted;
  }

  mutable std::mutex mu_;
  platform::ProvenanceGate gate_{platform::AdmitTarget::observed_state};
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0, speed_ = 0.0;
  std::int64_t last_ns_ = 0;
  bool known_ = false;
  PoseStats stats_;
  platform::Subscription sub_;  // en dernier : détruit en premier, avant que le reste ne disparaisse
};

}  // namespace acai::p3
