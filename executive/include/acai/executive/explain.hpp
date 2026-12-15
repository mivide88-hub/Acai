// Explicabilité de premier rang (LAN-04, volet « pourquoi as-tu fait cela ? », P2) : les réponses sont construites UNIQUEMENT à
// partir du registre de décision (entrées, options et scores, contraintes, choix), par gabarits, sans modèle de langage.
// Chaque réponse cite des identifiants (décision, messages d'entrée, buts) ; ce que le registre ignore est dit comme tel.
#pragma once

#include <algorithm>
#include <charconv>
#include <cstdint>
#include <string>
#include <vector>

#include "acai/executive/decision_registry.hpp"
#include "acai/executive/types.hpp"

namespace acai::executive {

struct Explanation {
  bool known = false;
  std::string text;
  std::vector<std::uint64_t> cited;
};

namespace explain_detail {

inline std::string q(const std::string& s) { return "« " + s + " »"; }

inline std::int64_t to_int(const std::string& s, std::int64_t dflt = 0) {
  std::int64_t v = dflt;
  const auto r = std::from_chars(s.data(), s.data() + s.size(), v);
  return r.ec == std::errc() ? v : dflt;
}
inline std::string param_or(const idl::Decision& d, const char* key, const std::string& dflt = "?") {
  const std::string* p = find_param(d, key);
  return p != nullptr ? *p : dflt;
}
inline const char* class_fr_from(const std::string& s) { return class_name_fr(static_cast<idl::GoalClass>(to_int(s, 0))); }
inline const char* mode_fr_from(const std::string& s) { return mode_name_fr(static_cast<idl::ExecMode>(to_int(s, 0))); }

inline std::string verdict_fr(const std::string& v) {
  if (v.rfind("forbidden:", 0) == 0) return "interdit par " + v.substr(10);
  if (v == "lower_class") return "classe moins prioritaire";
  if (v == "lower_score") return "utilité inférieure";
  if (v == "hysteresis") return "but en cours maintenu (hystérésis)";
  return v;
}

inline std::string constraint_text(const idl::Decision& d, const std::string& id) {
  for (const auto& c : d.constraints) {
    if (c.id == id) return id + " (" + c.detail + ")";
  }
  return id;
}

// Contrainte qui a exclu un but donné (ou le premier but exclu si goal_id == 0).
inline std::string excluding_constraint(const idl::Decision& d, std::uint64_t goal_id) {
  for (const auto& o : d.options) {
    if ((goal_id == 0 || o.goal_id == goal_id) && o.verdict.rfind("forbidden:", 0) == 0) return constraint_text(d, o.verdict.substr(10));
  }
  return "une contrainte active";
}

inline std::int64_t utility_of(const idl::Decision& d, std::uint64_t goal_id) {
  for (const auto& o : d.options) {
    if (o.goal_id == goal_id) return o.score % 1'000'000;
  }
  return -1;
}

inline std::string join(const std::vector<std::string>& parts, const char* sep) {
  std::string s;
  for (std::size_t i = 0; i < parts.size(); ++i) s += (i == 0 ? "" : sep) + parts[i];
  return s;
}

inline std::string headline(const idl::Decision& d) {
  const std::string prev = q(param_or(d, "previous_kind"));
  const std::string& c = d.code;
  if (c == "goal_started")
    return "J'ai commencé " + q(d.chosen) + " (" + class_fr_from(param_or(d, "chosen_class")) + ") : c'était le but autorisé le plus prioritaire et aucun autre but n'était actif.";
  if (c == "goal_preempted_by_constraint")
    return "J'ai abandonné " + prev + " et choisi " + q(d.chosen) + " : " + excluding_constraint(d, d.previous_goal_id) + ".";
  if (c == "goal_stopped_by_constraint")
    return "J'ai arrêté " + prev + " : " + excluding_constraint(d, d.previous_goal_id) + ". Aucun autre but n'est autorisé.";
  if (c == "goal_preempted_by_priority")
    return "J'ai remplacé " + prev + " (" + class_fr_from(param_or(d, "previous_class")) + ") par " + q(d.chosen) + " (" +
           class_fr_from(param_or(d, "chosen_class")) + "), de priorité supérieure.";
  if (c == "goal_switched_utility")
    return "Je suis passé de " + prev + " à " + q(d.chosen) + " : utilité " + std::to_string(utility_of(d, d.chosen_goal_id)) + " contre " +
           std::to_string(utility_of(d, d.previous_goal_id)) + ", au-delà de la marge d'hystérésis de " + param_or(d, "margin_permille") + ".";
  if (c == "goal_achieved") return "J'ai terminé " + q(d.chosen) + " : toutes les étapes du plan ont réussi.";
  if (c == "plan_failed") return "J'ai abandonné " + q(d.chosen) + " : " + param_or(d, "failure_detail") + " (" + param_or(d, "failure_code") + ").";
  if (c == "goals_excluded_by_constraint") {
    std::vector<std::string> names;
    for (const auto& o : d.options) {
      if (o.verdict.rfind("forbidden:", 0) == 0) names.push_back(q(o.option));
    }
    return "J'ai écarté " + (names.empty() ? std::string("un but") : join(names, ", ")) + " : " + excluding_constraint(d, 0) + ".";
  }
  if (c == "goal_expired") return "J'ai abandonné " + q(d.chosen) + " : son échéance est dépassée.";
  if (c == "mode_change")
    return std::string("Je suis passé du mode ") + mode_fr_from(param_or(d, "from")) + " au mode " + mode_fr_from(param_or(d, "to")) + " : " + param_or(d, "cause_detail") + ".";
  if (c == "mode_refused")
    return std::string("Je suis resté en mode ") + mode_fr_from(param_or(d, "from")) + " : le passage au mode " + mode_fr_from(param_or(d, "to")) + " n'est pas autorisé depuis ce mode.";
  if (c == "stop_order")
    return "J'ai immobilisé le robot sur ordre d'arrêt (canal " + param_or(d, "channel") +
           ") : plan annulé, commande d'arrêt envoyée, arrêt contrôlé demandé au superviseur de sécurité.";
  if (c == "stop_unacknowledged")
    return "La commande d'arrêt n'a pas été acquittée à temps : je l'ai renvoyée et j'ai demandé l'arrêt contrôlé au superviseur de sécurité.";
  if (c == "safety_reaction")
    return "J'ai annulé tout mouvement : le superviseur de sécurité est passé à l'état " + param_or(d, "state") + ".";
  if (c == "safety_link_lost")
    return "Le superviseur de sécurité ne donne plus de nouvelles depuis plus de " + param_or(d, "silent_s") +
           " s : plus aucune nouvelle tâche de déplacement, et mode dégradé.";
  if (c == "safety_link_restored") return "Les nouvelles du superviseur de sécurité sont revenues : les nouvelles tâches de déplacement redeviennent possibles.";
  if (c == "battery_lost")
    return "Plus de mesure de batterie depuis plus de " + param_or(d, "silent_s") + " s : énergie inconnue, plus aucune nouvelle tâche de déplacement, et mode dégradé.";
  if (c == "battery_restored") return "La mesure de batterie est revenue.";
  if (c == "vision_lost")
    return "La vision est indisponible : j'ai interdit l'exploration, demandé l'état restreint au superviseur et passé en mode dégradé.";
  if (c == "vision_restored") return "La vision est revenue : j'ai demandé au superviseur la remontée d'état.";
  if (c == "resume_order")
    return "J'ai levé l'arrêt sur ordre humain (canal " + param_or(d, "channel") + ") et demandé au superviseur de sécurité la remontée d'état.";
  if (c == "goal_resumed") return "J'ai repris " + q(d.chosen) + " après le redémarrage : " + param_or(d, "reason") + ".";
  if (c == "goal_dropped") return "Je n'ai pas repris " + q(d.chosen) + " après le redémarrage : " + param_or(d, "reason") + ".";
  if (c == "proposal_rejected")
    return "J'ai refusé la proposition " + q(d.chosen) + " de " + param_or(d, "proposer") + " : " + param_or(d, "reason") + ".";
  if (c == "init_done") return "L'initialisation est terminée : les mesures attendues (batterie, sécurité) sont arrivées.";
  if (c == "init_failed") return "L'initialisation a échoué : " + param_or(d, "reason") + ".";
  return "J'ai choisi " + q(d.chosen.empty() ? c : d.chosen) + ".";
}


}  // namespace explain_detail

class Explainer {
 public:
  static std::string render(const idl::Decision& d) {
    using namespace explain_detail;
    std::string t = headline(d);
    if (!d.constraints.empty()) {
      std::vector<std::string> cs;
      for (const auto& c : d.constraints) cs.push_back(c.id + " (" + c.detail + ")");
      t += " Contraintes actives : " + join(cs, " ; ") + ".";
    }
    std::vector<std::string> rejected;
    for (const auto& o : d.options) {
      if (!o.chosen) rejected.push_back(q(o.option) + " (" + verdict_fr(o.verdict) + ")");
    }
    if (!rejected.empty()) t += " Options écartées : " + join(rejected, " ; ") + ".";
    std::vector<std::string> ins;
    for (const std::uint64_t id : d.input_ids) ins.push_back(hex_id(id));
    t += " Décision n°" + std::to_string(d.decision_id) + (ins.empty() ? ", sans entrée externe (déclenchée par l'horloge)." : ", entrées : " + join(ins, ", ") + ".");
    return t;
  }

  static std::vector<std::uint64_t> cited_ids(const idl::Decision& d) {
    std::vector<std::uint64_t> out{d.decision_id};
    const auto add = [&out](std::uint64_t id) {
      if (id != 0 && std::find(out.begin(), out.end(), id) == out.end()) out.push_back(id);
    };
    for (const std::uint64_t id : d.input_ids) add(id);
    add(d.chosen_goal_id);
    add(d.previous_goal_id);
    return out;
  }

  static Explanation of(const idl::Decision& d) { return Explanation{true, render(d), cited_ids(d)}; }

  static Explanation why_decision(const DecisionRegistry& reg, std::uint64_t id) {
    if (const idl::Decision* d = reg.get(id)) return of(*d);
    return {false, "Je n'ai aucune décision n°" + std::to_string(id) + " dans mon registre : elle n'a jamais été prise ou elle a été évincée.", {}};
  }
  static Explanation why_last(const DecisionRegistry& reg) {
    if (const idl::Decision* d = reg.latest()) return of(*d);
    return {false, "Je n'ai encore pris aucune décision.", {}};
  }
  static Explanation what_now(const DecisionRegistry& reg, idl::ExecMode mode, const idl::GoalState* goal) {
    std::string t = std::string("Je suis en mode ") + mode_name_fr(mode);
    if (goal == nullptr) return {true, t + " et je n'ai aucun but actif.", {}};
    std::vector<std::uint64_t> cited{goal->goal_id};
    t += " et je poursuis " + explain_detail::q(goal->kind) + " (but " + fmt_goal_id(goal->goal_id) + ", " + class_name_fr(goal->goal_class) + ")";
    if (const idl::Decision* d = reg.latest_for_goal(goal->goal_id)) {
      t += ", choisi par la décision n°" + std::to_string(d->decision_id) + ".";
      cited.push_back(d->decision_id);
    } else {
      t += " ; aucune décision enregistrée ne le concerne (registre évincé ou but restauré).";
    }
    return {true, t, cited};
  }
};

}  // namespace acai::executive
