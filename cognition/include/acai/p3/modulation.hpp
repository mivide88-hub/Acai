// Bornes dures de la modulation affective (AFF-06), partagées par l'éditeur (affect) et par TOUS les consommateurs (attention, ...).
//
// AFF-06 : « Aucune modulation ne relâche une limite de sécurité ni ne dépasse un budget ». La garantie tient en deux lignes de défense qui
// utilisent EXACTEMENT les mêmes bornes, définies ici une seule fois :
//   1. l'éditeur (affect::modulate) n'émet que des valeurs dans ces bornes, quels que soient ses états internes ;
//   2. chaque consommateur applique sanitize() à ce qu'il reçoit, quoi que dise l'éditeur (un éditeur fautif ou usurpé se voit : within_bounds()).
// Ce fichier ne dépend que de l'IDL : le consommateur n'a pas besoin de connaître l'affect.
#pragma once

#include <algorithm>
#include <cstdint>

#include "acai/idl/idl.hpp"

namespace acai::p3 {

struct ModBounds {
  static constexpr std::int32_t kNoveltyMin = 600, kNoveltyMax = 1600;
  static constexpr std::int32_t kGoalMin = 800, kGoalMax = 1300;
  static constexpr std::int32_t kUncertaintyMin = 700, kUncertaintyMax = 1500;
  static constexpr std::int32_t kRiskMin = 1000, kRiskMax = 1800;          // jamais sous 1000 : l'affect ne relâche pas la prudence
  static constexpr std::int32_t kSocialMin = 700, kSocialMax = 1500;
  static constexpr std::int32_t kBoostMin = 0, kBoostMax = 200;            // jamais négatif : l'affect ne réduit pas la perception
  static constexpr std::int32_t kToleranceMax = 600;
  static constexpr std::int32_t kExplorationMax = 1000;
  static constexpr std::int32_t kEncodingMin = 700, kEncodingMax = 1300;
  static constexpr std::int32_t kSimBudgetMax = 1000;                      // jamais au-delà de l'allocation de simulation
  static constexpr std::int32_t kSpeedMin = 400, kSpeedMax = 1000;         // l'affect ne peut que ralentir
  static constexpr std::int32_t kMarginMin = 1000, kMarginMax = 1600;      // l'affect ne peut qu'élargir les marges
};

inline bool within_bounds(const idl::AffectModulation& m) {
  using B = ModBounds;
  const auto in = [](std::int32_t v, std::int32_t lo, std::int32_t hi) { return v >= lo && v <= hi; };
  return in(m.novelty_mult, B::kNoveltyMin, B::kNoveltyMax) && in(m.goal_mult, B::kGoalMin, B::kGoalMax) &&
         in(m.uncertainty_mult, B::kUncertaintyMin, B::kUncertaintyMax) && in(m.risk_mult, B::kRiskMin, B::kRiskMax) &&
         in(m.social_mult, B::kSocialMin, B::kSocialMax) && in(m.perception_boost, B::kBoostMin, B::kBoostMax) &&
         in(m.risk_tolerance_permille, 0, B::kToleranceMax) && in(m.exploration_permille, 0, B::kExplorationMax) &&
         in(m.memory_encoding_permille, B::kEncodingMin, B::kEncodingMax) && in(m.simulation_budget_permille, 0, B::kSimBudgetMax) &&
         in(m.speed_scale_permille, B::kSpeedMin, B::kSpeedMax) && in(m.safety_margin_permille, B::kMarginMin, B::kMarginMax);
}

// Seconde ligne de défense : tout consommateur applique sanitize() à ce qu'il reçoit, quoi que dise l'éditeur.
inline idl::AffectModulation sanitize(idl::AffectModulation m) {
  using B = ModBounds;
  const auto c = [](std::int32_t v, std::int32_t lo, std::int32_t hi) { return std::clamp(v, lo, hi); };
  m.novelty_mult = c(m.novelty_mult, B::kNoveltyMin, B::kNoveltyMax);
  m.goal_mult = c(m.goal_mult, B::kGoalMin, B::kGoalMax);
  m.uncertainty_mult = c(m.uncertainty_mult, B::kUncertaintyMin, B::kUncertaintyMax);
  m.risk_mult = c(m.risk_mult, B::kRiskMin, B::kRiskMax);
  m.social_mult = c(m.social_mult, B::kSocialMin, B::kSocialMax);
  m.perception_boost = c(m.perception_boost, B::kBoostMin, B::kBoostMax);
  m.risk_tolerance_permille = c(m.risk_tolerance_permille, 0, B::kToleranceMax);
  m.exploration_permille = c(m.exploration_permille, 0, B::kExplorationMax);
  m.memory_encoding_permille = c(m.memory_encoding_permille, B::kEncodingMin, B::kEncodingMax);
  m.simulation_budget_permille = c(m.simulation_budget_permille, 0, B::kSimBudgetMax);
  m.speed_scale_permille = c(m.speed_scale_permille, B::kSpeedMin, B::kSpeedMax);
  m.safety_margin_permille = c(m.safety_margin_permille, B::kMarginMin, B::kMarginMax);
  return m;
}

}  // namespace acai::p3
