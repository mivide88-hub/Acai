// Planification de tâches (EXE-06) : un but devient une suite d'actions annulables déléguées à la locomotion (la navigation et
// le mouvement n'appartiennent pas à l'exécutif). Méthodes déclaratives par type de but ; un plan vide = but déjà satisfait.
// Les plafonds de vitesse suivent l'état de sécurité (RESTREINT = limites réduites, SEC-03).
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "acai/executive/types.hpp"

namespace acai::executive {

struct PlanStep {
  idl::ActionKind action = idl::ActionKind::hold;
  std::optional<idl::PlanarPose> target;
  float max_speed_mps = 0.0F;
  std::string label;
};

struct Plan {
  std::uint64_t goal_id = 0;
  std::string kind;
  std::vector<PlanStep> steps;
};

struct PlanError {
  std::string code;    // no_target | no_base | no_method | motion_blocked
  std::string detail;
};

struct PlanResult {
  std::optional<Plan> plan;
  PlanError error;
  bool ok() const { return plan.has_value(); }
};

class TaskPlanner {
 public:
  explicit TaskPlanner(const ExecConfig& cfg) : cfg_(cfg) {}

  PlanResult plan(const idl::GoalState& g, const Facts& f, idl::ExecMode mode) const {
    Plan p;
    p.goal_id = g.goal_id;
    p.kind = g.kind;
    const float cap = speed_cap_mps(cfg_.speed, f.safety, mode);
    const auto fail = [](std::string code, std::string detail) {
      PlanResult r;
      r.error = {std::move(code), std::move(detail)};
      return r;
    };
    const auto nav = [&](const idl::PlanarPose& to, const char* label) {
      p.steps.push_back({idl::ActionKind::navigate_to, to, cap, label});
    };
    if (needs_motion(g.kind) && cap <= 0.0F) return fail("motion_blocked", "aucun déplacement autorisé dans l'état de sécurité actuel");

    if (g.kind == "explore" || g.kind == "goto" || g.kind == "come_here") {
      if (!g.target) return fail("no_target", "le but « " + g.kind + " » n'a pas de destination");
      nav(*g.target, "aller à la destination");
    } else if (g.kind == "return_to_charger") {
      if (!cfg_.base_known) return fail("no_base", "le point de recharge n'est pas défini");
      if (!f.docked) {
        nav(cfg_.base_pose, "rejoindre la base");
        p.steps.push_back({idl::ActionKind::dock, cfg_.base_pose, 0.0F, "s'arrimer à la base"});
      }
    } else if (g.kind == "rest") {
      nav(cfg_.rest_pose, "rejoindre le point de repos");
      p.steps.push_back({idl::ActionKind::hold, std::nullopt, 0.0F, "tenir la posture"});
    } else if (g.kind == "interact" || g.kind == "consolidate") {
      p.steps.push_back({idl::ActionKind::hold, std::nullopt, 0.0F, "rester immobile"});
    } else {
      return fail("no_method", "aucune méthode de planification pour le type de but « " + g.kind + " »");
    }
    PlanResult r;
    r.plan = std::move(p);
    return r;
  }

 private:
  ExecConfig cfg_;
};

}  // namespace acai::executive
