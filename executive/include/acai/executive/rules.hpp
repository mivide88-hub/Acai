// Décisions de routine par règles et contraintes, SANS IA (EXE-05, ≤ 100 ms) : verrous d'énergie et de température, contraintes
// dures dérivées de l'état de sécurité, de la vision et d'un ordre d'arrêt, et conseil de recharge. Fonctions pures sur `Facts`.
#pragma once

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

#include "acai/executive/types.hpp"

namespace acai::executive {

// Met à jour les verrous (hystérésis) d'énergie et de température d'après la dernière mesure.
inline void update_latches(Facts& f, const ExecConfig& c) {
  if (f.battery_known) {
    if (f.charge_permille >= c.battery_resume_permille) {
      f.critical_latch = false;
      f.low_latch = false;
    } else if (!f.charging) {
      if (f.charge_permille < c.battery_critical_permille) f.critical_latch = true;
      if (f.charge_permille < c.battery_low_permille) f.low_latch = true;
    }
    if (f.temp_c > c.temp_hot_c) {
      f.thermal_latch = true;
    } else if (f.temp_c < c.temp_ok_c) {
      f.thermal_latch = false;
    }
  }
}

inline const char* safety_name_fr(idl::SafetyState s) {
  switch (s) {
    case idl::SafetyState::nominal: return "nominal";
    case idl::SafetyState::restricted: return "restreint";
    case idl::SafetyState::controlled_stop: return "arrêt contrôlé";
    case idl::SafetyState::protective_stop: return "arrêt de protection";
  }
  return "inconnu";
}

// Contraintes dures actives. L'ordre fixe aussi la contrainte citée quand plusieurs excluent le même but.
inline std::vector<Constraint> compute_constraints(const Facts& f, const ExecConfig& c) {
  std::vector<Constraint> out;
  if (f.stop_latched) {
    Constraint k;
    k.id = "STOP_ORDER";
    k.detail = "un ordre d'arrêt humain est en vigueur";
    k.min_class_forbidden = 1;
    k.motion_only = true;
    k.sources = {f.stop_msg};
    out.push_back(std::move(k));
  }
  if (f.safety == idl::SafetyState::controlled_stop || f.safety == idl::SafetyState::protective_stop) {
    Constraint k;
    k.id = "SAFETY_STOP";
    k.detail = std::string("le superviseur de sécurité est en état ") + safety_name_fr(f.safety);
    k.min_class_forbidden = 1;
    k.motion_only = true;
    k.sources = {f.safety_msg};
    out.push_back(std::move(k));
  } else if (f.safety == idl::SafetyState::restricted) {
    Constraint k;
    k.id = "SAFETY_RESTRICTED";
    k.detail = "état restreint : pas de nouvelle tâche dynamique";
    k.min_class_forbidden = 1;
    k.motion_only = true;
    k.only_new = true;
    k.sources = {f.safety_msg};
    out.push_back(std::move(k));
  }
  if (f.safety_stale) {  // plus de nouvelles du superviseur : on ne lance rien de nouveau tant qu'on ne sait plus où il en est
    Constraint k;
    k.id = "SAFETY_LINK_LOST";
    k.detail = "plus de nouvelles du superviseur de sécurité depuis plus de " + std::to_string(c.sensor_stale_ms / 1000) + " s";
    k.min_class_forbidden = 1;
    k.motion_only = true;
    k.only_new = true;
    k.sources = {f.safety_msg};
    out.push_back(std::move(k));
  }
  if (f.battery_stale) {
    Constraint k;
    k.id = "ENERGY_UNKNOWN";
    k.detail = "plus de mesure de batterie depuis plus de " + std::to_string(c.sensor_stale_ms / 1000) + " s";
    k.min_class_forbidden = 1;
    k.motion_only = true;
    k.only_new = true;
    k.kinds_exempt = {"return_to_charger"};
    k.sources = {f.battery_msg};
    out.push_back(std::move(k));
  }
  if (f.critical_latch) {
    Constraint k;
    k.id = "ENERGY_CRITICAL";
    k.detail = f.charge_permille < c.battery_critical_permille
                   ? "charge " + fmt_percent(f.charge_permille) + " sous le seuil critique de " + fmt_percent(c.battery_critical_permille)
                   : "charge " + fmt_percent(f.charge_permille) + " sous le seuil de reprise de " + fmt_percent(c.battery_resume_permille) +
                         " (recharge incomplète après un niveau critique)";
    k.min_class_forbidden = 3;
    k.motion_only = true;
    k.abandons = true;
    k.kinds_exempt = {"return_to_charger"};
    k.sources = {f.battery_msg};
    out.push_back(std::move(k));
  }
  if (f.thermal_latch) {
    Constraint k;
    k.id = "THERMAL";
    k.detail = "batterie trop chaude, niveau de reprise " + std::to_string(static_cast<int>(c.temp_ok_c)) + " °C";
    k.min_class_forbidden = 5;
    k.motion_only = true;
    k.sources = {f.battery_msg};
    out.push_back(std::move(k));
  }
  if (!f.vision_ok) {
    Constraint k;
    k.id = "VISION_LOST";
    k.detail = "la vision est indisponible";
    k.kinds_forbidden = {"explore"};
    k.sources = {f.vision_msg};
    out.push_back(std::move(k));
  }
  if (f.low_latch && (f.charging || f.docked)) {
    Constraint k;
    k.id = "RECHARGING";
    k.detail = "recharge en cours : " + fmt_percent(f.charge_permille) + " sur " + fmt_percent(c.battery_resume_permille) + " attendus";
    k.min_class_forbidden = 5;
    k.motion_only = true;
    k.kinds_exempt = {"return_to_charger"};
    k.sources = {f.battery_msg};
    out.push_back(std::move(k));
  }
  return out;
}

struct RechargeAdvice {
  enum class Kind : std::uint8_t { none, low, critical } kind = Kind::none;
  idl::GoalClass goal_class = idl::GoalClass::none;
  std::int32_t utility = 0;
  std::string reason;
};

// Conseil de recharge : critique -> classe 2, utilité 1000 ; basse -> classe 5 avec une utilité qui monte quand la charge baisse
// (400 à 30 %, +10 par point de permille manquant), donc elle ne détrône l'exploration (500 + marge) que sous ~27 %.
inline RechargeAdvice recharge_advice(const Facts& f, const ExecConfig& c) {
  RechargeAdvice a;
  if (!f.battery_known || f.charging || f.docked) return a;
  if (f.critical_latch) {
    a.kind = RechargeAdvice::Kind::critical;
    a.goal_class = idl::GoalClass::critical_constraint;
    a.utility = 1000;
    a.reason = "charge critique";
  } else if (f.low_latch) {
    a.kind = RechargeAdvice::Kind::low;
    a.goal_class = idl::GoalClass::exploration;
    a.utility = std::clamp(400 + (c.battery_low_permille - f.charge_permille) * 10, 0, 1000);
    a.reason = "charge basse";
  }
  return a;
}

}  // namespace acai::executive
