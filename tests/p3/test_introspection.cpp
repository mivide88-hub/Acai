// Introspection (SOI-04) : ce qui est en cours de traitement, pourquoi (références de décisions), ce qui est suspendu.
//   - le moteur ne lit que des messages publiés : réponse pure, déterministe, indépendante de l'ordre d'arrivée, rejouable ;
//   - textes bornés, UTF-8 valide, sans caractère de contrôle, sans revendication d'expérience vécue (PRN-10) ;
//   - service de bus : requête-réponse, publication des réponses, requête illisible, accès concurrents.
#include <algorithm>
#include <atomic>
#include <string>
#include <thread>
#include <vector>

#include "../testing.hpp"
#include "acai/affect/affect_core.hpp"
#include "acai/platform/prng.hpp"
#include "acai/self/introspection.hpp"
#include "acai/sim/exec_world.hpp"
#include "p3_support.hpp"

using namespace acai;
using namespace acai::self;
using acai::executive::Out;
namespace et = acai::executive::topics;
namespace pt = acai::p3::topics;

namespace {

constexpr platform::TimeNs kSec = 1'000'000'000;

idl::GoalState goal(std::uint64_t id, idl::GoalClass c, idl::GoalStatus st, const char* kind, const char* reason = "", std::uint64_t decision = 0,
                    platform::TimeNs created = 1000) {
  idl::GoalState g;
  g.goal_id = id;
  g.goal_class = c;
  g.kind = kind;
  g.status = st;
  g.utility_permille = 500;
  g.origin = idl::GoalOrigin::internal;
  g.proposer = "cognition/planner";
  g.created_ns = created;
  g.reason = reason;
  g.decision_id = decision;
  return g;
}

idl::SimulationStatus sim_status(std::uint64_t id, idl::SimKind k, bool running, idl::SimOutcome o, bool speculative = false, std::uint64_t steps = 0,
                                 std::int64_t used = 0, std::int64_t budget = 5000) {
  idl::SimulationStatus s;
  s.request_id = id;
  s.kind = k;
  s.running = running;
  s.outcome = o;
  s.steps = steps;
  s.units_used = used;
  s.units_budget = budget;
  s.speculative = speculative;
  return s;
}

idl::ShedDirective shed(int level, std::vector<std::pair<idl::LoadClass, int>> acts, const char* reason, std::uint64_t version) {
  idl::ShedDirective d;
  d.level = static_cast<std::uint8_t>(level);
  for (const auto& [c, p] : acts) d.actions.push_back({c, p});
  d.reason = reason;
  d.version = version;
  return d;
}

idl::ResourceReport res(const char* name, idl::LoadClass c, int used, int budget = 300) {
  idl::ResourceReport r;
  r.component = name;
  r.cls = c;
  r.used_millicores = used;
  r.budget_millicores = budget;
  return r;
}

bool has(const std::string& text, const char* needle) { return text.find(needle) != std::string::npos; }

// UTF-8 bien formé (pas de séquence coupée, pas d'octet isolé).
bool valid_utf8(const std::string& s) {
  std::size_t i = 0;
  while (i < s.size()) {
    const auto c = static_cast<unsigned char>(s[i]);
    std::size_t n = 0;
    if (c < 0x80) n = 1;
    else if ((c & 0xE0U) == 0xC0U) n = 2;
    else if ((c & 0xF0U) == 0xE0U) n = 3;
    else if ((c & 0xF8U) == 0xF0U) n = 4;
    else return false;
    if (i + n > s.size()) return false;
    for (std::size_t k = 1; k < n; ++k) {
      if ((static_cast<unsigned char>(s[i + k]) & 0xC0U) != 0x80U) return false;
    }
    i += n;
  }
  return true;
}

bool clean(const std::string& s) {
  return valid_utf8(s) && std::none_of(s.begin(), s.end(), [](char ch) { return static_cast<unsigned char>(ch) < 0x20 || static_cast<unsigned char>(ch) == 0x7F; });
}

void check_reply_hygiene(const idl::IntrospectionReply& r, const IntrospectionConfig& cfg) {
  CHECK(r.text.size() <= cfg.max_text);
  CHECK(clean(r.text));
  CHECK(!affect::has_experiential_claim(r.text));  // des traitements, jamais un vécu (PRN-10)
  CHECK(r.processing.size() <= cfg.max_items && r.suspended.size() <= cfg.max_items);
  for (const auto* list : {&r.processing, &r.suspended}) {
    for (const idl::IntrospectionItem& it : *list) {
      CHECK(clean(it.what) && clean(it.why));
      CHECK(!affect::has_experiential_claim(it.what) && !affect::has_experiential_claim(it.why));
      CHECK(!it.what.empty());
    }
  }
}

}  // namespace

// ------------------------------------------------------------------------------------------------ le moteur

ACAI_TEST(an_idle_robot_says_nothing_is_running_and_nothing_is_suspended) {
  const IntrospectionEngine e;
  const auto r = e.reply(idl::IntrospectionRequest{}, 10 * kSec);
  CHECK(r.processing.empty() && r.suspended.empty());
  CHECK(r.text == "Rien n'est en cours de traitement. Rien n'est suspendu.");
  idl::IntrospectionRequest q;
  q.include_idle = true;
  CHECK(has(e.reply(q, 10 * kSec).text, "Au repos : aucun module."));
}

ACAI_TEST(the_active_goal_is_reported_with_its_reason_and_its_decision_reference) {
  IntrospectionEngine e;
  e.on_goal(goal(5, idl::GoalClass::exploration, idl::GoalStatus::active, "explore", "intuition:person@(1,0);conf=800", 42, 1 * kSec), 2 * kSec);
  auto r = e.reply({}, 5 * kSec);
  CHECK_EQ(r.processing.size(), std::size_t{1});
  if (!r.processing.empty()) {
    const auto& it = r.processing[0];
    CHECK(it.what == "but actif « explore » (classe exploration)");
    CHECK(it.why == "intuition:person@(1,0);conf=800");
    CHECK_EQ(it.decision_id, std::uint64_t{42});  // la référence de décision est citée
    CHECK_EQ(it.since_ns, 1 * kSec);
  }
  CHECK(has(r.text, "En cours : but actif « explore » (classe exploration) (décision n°42).") && has(r.text, "Rien n'est suspendu."));
  // Sans motif : on dit qui l'a proposé. Sans décision : pas de référence inventée. « Engagé depuis » l'emporte sur « créé à ».
  idl::GoalState g = goal(6, idl::GoalClass::social, idl::GoalStatus::active, "interact", "", 0, 1 * kSec);
  g.committed_since_ns = 3 * kSec;
  e.on_goal(g, 4 * kSec);
  r = e.reply({}, 5 * kSec);
  CHECK_EQ(r.processing.size(), std::size_t{2});
  const auto it6 = std::find_if(r.processing.begin(), r.processing.end(), [](const idl::IntrospectionItem& i) { return has(i.what, "interact"); });
  CHECK(it6 != r.processing.end());
  if (it6 != r.processing.end()) {
    CHECK(it6->why == "proposé par cognition/planner" && it6->decision_id == 0 && it6->since_ns == 3 * kSec);
  }
  CHECK(!has(r.text, "interact » (classe social) (décision"));  // aucune décision n'y renvoie : rien n'est affiché
  // Un but terminé n'est ni en cours, ni suspendu.
  e.on_goal(goal(5, idl::GoalClass::exploration, idl::GoalStatus::achieved, "explore"), 6 * kSec);
  e.on_goal(goal(7, idl::GoalClass::social, idl::GoalStatus::abandoned, "greet"), 6 * kSec);
  e.on_goal(goal(8, idl::GoalClass::social, idl::GoalStatus::proposed, "wave"), 6 * kSec);
  r = e.reply({}, 7 * kSec);
  CHECK_EQ(r.processing.size(), std::size_t{1});
  CHECK(r.suspended.empty());
}

ACAI_TEST(suspended_and_pending_goals_are_listed_as_suspended) {
  IntrospectionEngine e;
  e.on_goal(goal(1, idl::GoalClass::maintenance, idl::GoalStatus::suspended, "return_to_charger", "", 9), kSec);
  e.on_goal(goal(2, idl::GoalClass::human_request, idl::GoalStatus::pending_revalidation, "goto", "demande de Marie", 10), kSec);
  const auto r = e.reply({}, 2 * kSec);
  CHECK(r.processing.empty());
  CHECK_EQ(r.suspended.size(), std::size_t{2});
  CHECK(r.suspended[0].what == "but suspendu « goto » (classe demande humaine)");  // classe 3 avant classe 6
  CHECK(r.suspended[0].why == "demande de Marie" && r.suspended[0].decision_id == 10);
  CHECK(r.suspended[1].what == "but suspendu « return_to_charger » (classe maintenance)" && r.suspended[1].why == "préempté ou à revalider");
  CHECK(has(r.text, "Suspendu :") && has(r.text, "(décision n°9)") && has(r.text, "Rien n'est en cours de traitement."));
}

ACAI_TEST(the_reply_does_not_depend_on_the_arrival_order_of_published_messages) {
  const std::vector<idl::GoalState> goals = {goal(3, idl::GoalClass::exploration, idl::GoalStatus::active, "explore", "a", 1), goal(1, idl::GoalClass::safety, idl::GoalStatus::active, "stop", "b", 2),
                                             goal(2, idl::GoalClass::social, idl::GoalStatus::suspended, "greet", "c", 3), goal(9, idl::GoalClass::social, idl::GoalStatus::active, "wave", "d", 4)};
  const std::vector<idl::ResourceReport> reports = {res("perception", idl::LoadClass::perception_extra, 120), res("memory", idl::LoadClass::consolidation, 5), res("simulation", idl::LoadClass::simulation, 40), res("audio", idl::LoadClass::essential, 12)};
  idl::IntrospectionRequest q;
  q.include_idle = true;
  platform::SplitMix64 rng(3);
  std::vector<idl::IntrospectionReply> replies;
  for (int k = 0; k < 20; ++k) {
    auto g = goals;
    auto rs = reports;
    for (std::size_t i = g.size(); i > 1; --i) std::swap(g[i - 1], g[rng.next_u64() % i]);
    for (std::size_t i = rs.size(); i > 1; --i) std::swap(rs[i - 1], rs[rng.next_u64() % i]);
    IntrospectionEngine e;
    for (const auto& x : g) e.on_goal(x, kSec);
    for (const auto& x : rs) e.on_resources(x, kSec);
    replies.push_back(e.reply(q, 2 * kSec));
  }
  for (const auto& r : replies) CHECK(r == replies[0]);
  // Tri documenté : classe croissante puis identifiant ; modules du plus gourmand au moins gourmand.
  const auto& p = replies[0].processing;
  CHECK(p.size() >= 6);
  CHECK(has(p[0].what, "« stop »") && has(p[1].what, "« wave »") && has(p[2].what, "« explore »"));
  CHECK(has(p[3].what, "« perception »") && has(p[4].what, "« simulation »") && has(p[5].what, "« audio »"));
}

ACAI_TEST(the_focus_of_attention_is_reported_and_its_start_changes_only_with_a_new_version) {
  IntrospectionEngine e;
  idl::AttentionFocus f;
  f.version = 3;
  f.focus = {{3, 400, "mouvement"}, {9, 800, "personne proche"}, {4, 800, "égalité"}};
  e.on_focus(f, 5 * kSec);
  auto r = e.reply({}, 6 * kSec);
  CHECK_EQ(r.processing.size(), std::size_t{1});
  CHECK(has(r.processing[0].what, "3 entité(s) dans le foyer") && has(r.processing[0].what, "la piste 9"));  // à égalité : la première rencontrée
  CHECK(has(r.processing[0].why, "saillance 800 ‰ : personne proche"));
  CHECK_EQ(r.processing[0].since_ns, 5 * kSec);
  e.on_focus(f, 8 * kSec);  // même version : le foyer n'a pas changé, sa date de début non plus
  const auto same_version = e.reply({}, 9 * kSec);  // (une copie nommée : CHECK_EQ garde une référence, qu'un temporaire indexé laisserait pendante)
  CHECK_EQ(same_version.processing.size(), std::size_t{1});
  CHECK_EQ(same_version.processing[0].since_ns, 5 * kSec);
  f.version = 4;
  e.on_focus(f, 9 * kSec);
  const auto new_version = e.reply({}, 9 * kSec);
  CHECK_EQ(new_version.processing.size(), std::size_t{1});
  CHECK_EQ(new_version.processing[0].since_ns, 9 * kSec);
  f.focus.clear();  // plus rien dans le foyer : rien n'est annoncé
  f.version = 5;
  e.on_focus(f, 10 * kSec);
  CHECK(e.reply({}, 10 * kSec).processing.empty());
}

ACAI_TEST(simulations_are_running_then_gone_or_suspended_according_to_their_outcome) {
  IntrospectionEngine e;
  idl::SimulationRequest rq;
  rq.request_id = 5;
  rq.reason = "vérifier le passage vers la porte";
  e.on_sim_request(rq);
  e.on_sim_status(sim_status(5, idl::SimKind::predictive, true, idl::SimOutcome::completed, true, 12, 300, 5000), 2 * kSec);
  e.on_sim_status(sim_status(5, idl::SimKind::predictive, true, idl::SimOutcome::completed, true, 40, 900, 5000), 3 * kSec);
  auto r = e.reply({}, 4 * kSec);
  CHECK_EQ(r.processing.size(), std::size_t{1});
  CHECK(r.processing[0].what == "simulation prédictive n°5 (spéculative) : 40 pas, 900/5000 unités");
  CHECK(r.processing[0].why == "vérifier le passage vers la porte");
  CHECK_EQ(r.processing[0].since_ns, 2 * kSec);  // la date de début est celle du PREMIER statut « en cours »
  // Terminée normalement : ni en cours ni suspendue.
  e.on_sim_status(sim_status(5, idl::SimKind::predictive, false, idl::SimOutcome::completed, true, 60, 1200, 5000), 5 * kSec);
  r = e.reply({}, 6 * kSec);
  CHECK(r.processing.empty() && r.suspended.empty());
  // Interrompues : listées comme suspendues, avec leur issue ; motif absent si la requête n'a pas été vue.
  e.on_sim_status(sim_status(6, idl::SimKind::event, true, idl::SimOutcome::completed), 6 * kSec);
  e.on_sim_status(sim_status(6, idl::SimKind::event, false, idl::SimOutcome::preempted), 7 * kSec);
  e.on_sim_status(sim_status(7, idl::SimKind::social, false, idl::SimOutcome::shed, true), 7 * kSec);  // refusée dès l'arrivée : jamais « en cours »
  e.on_sim_status(sim_status(8, idl::SimKind::behavioral, false, idl::SimOutcome::budget_exhausted), 7 * kSec);
  e.on_sim_status(sim_status(9, idl::SimKind::perceptive, false, idl::SimOutcome::rejected), 7 * kSec);
  r = e.reply({}, 8 * kSec);
  CHECK(r.processing.empty());
  CHECK_EQ(r.suspended.size(), std::size_t{4});
  CHECK(r.suspended[0].what == "simulation événementielle n°6 préemptée sur ordre" && r.suspended[0].why == "motif non déclaré");
  CHECK(r.suspended[1].what == "simulation sociale n°7 délestée");
  CHECK(r.suspended[2].what == "simulation comportementale n°8 arrêtée, budget épuisé");
  CHECK(r.suspended[3].what == "simulation perceptive n°9 refusée");
  // Mémoire bornée : seules les 8 dernières interruptions sont gardées.
  for (std::uint64_t id = 100; id < 120; ++id) e.on_sim_status(sim_status(id, idl::SimKind::event, false, idl::SimOutcome::preempted), 9 * kSec);
  r = e.reply({}, 10 * kSec);
  CHECK_EQ(r.suspended.size(), std::size_t{8});
  CHECK(has(r.suspended.back().what, "n°119") && has(r.suspended.front().what, "n°112"));
}

ACAI_TEST(shed_classes_are_reported_as_suspended_or_reduced_with_their_level_and_reason) {
  IntrospectionEngine e;
  e.on_shed(shed(3, {{idl::LoadClass::consolidation, 0}, {idl::LoadClass::simulation, 0}, {idl::LoadClass::deep_recall, 500}, {idl::LoadClass::language, 1000},
                     {idl::LoadClass::essential, 1000}},
                 "charge élevée : 3 étapes de délestage", 1),
            4 * kSec);
  auto r = e.reply({}, 5 * kSec);
  CHECK_EQ(r.suspended.size(), std::size_t{3});
  CHECK(r.suspended[0].what == "consolidation de la mémoire suspendue" && has(r.suspended[0].why, "délestage de niveau 3 : charge élevée"));
  CHECK(r.suspended[1].what == "simulation spéculative suspendue");
  CHECK(r.suspended[2].what == "rappel profond réduit à 50 %");
  CHECK_EQ(r.suspended[0].since_ns, 4 * kSec);
  for (const auto& it : r.suspended) CHECK(!has(it.what, "fonctions essentielles") && !has(it.what, "langage"));  // ce qui tourne normalement n'est pas listé
  e.on_shed(shed(3, {{idl::LoadClass::simulation, 0}}, "même niveau", 1), 8 * kSec);  // même version : date de début inchangée
  const auto later = e.reply({}, 9 * kSec);
  CHECK(!later.suspended.empty());  // (copie nommée : voir plus haut)
  CHECK_EQ(later.suspended[0].since_ns, 4 * kSec);
  e.on_shed(shed(0, {{idl::LoadClass::simulation, 1000}, {idl::LoadClass::consolidation, 1000}}, "retour au calme", 2), 10 * kSec);
  CHECK(e.reply({}, 11 * kSec).suspended.empty());  // le délestage levé, plus rien de suspendu
}

ACAI_TEST(shed_texts_agree_in_gender_and_number_for_every_load_class) {
  using introspect_detail::load_class_fr;
  using introspect_detail::load_state_fr;
  CHECK(load_state_fr(idl::LoadClass::deep_recall, 0) == " suspendu");           // masculin : « rappel profond suspendu »
  CHECK(load_state_fr(idl::LoadClass::language, 500) == " réduit à 50 %");
  CHECK(load_state_fr(idl::LoadClass::simulation, 0) == " suspendue");          // féminin
  CHECK(load_state_fr(idl::LoadClass::consolidation, 250) == " réduite à 25 %");
  CHECK(load_state_fr(idl::LoadClass::perception_extra, 0) == " suspendue");
  CHECK(load_state_fr(idl::LoadClass::cognition_core, 500) == " réduite à 50 %");
  CHECK(load_state_fr(idl::LoadClass::essential, 0) == " suspendues");          // féminin pluriel : « fonctions essentielles suspendues »
  CHECK(std::string(load_class_fr(idl::LoadClass::deep_recall)) + load_state_fr(idl::LoadClass::deep_recall, 0) == "rappel profond suspendu");
}

ACAI_TEST(busy_modules_are_listed_by_load_idle_ones_on_request_and_stale_reports_are_ignored) {
  IntrospectionEngine e;
  e.on_resources(res("memory", idl::LoadClass::consolidation, 9), 10 * kSec);       // 9 < 10 : au repos
  e.on_resources(res("attention", idl::LoadClass::cognition_core, 10), 10 * kSec);  // 10 : occupé (borne incluse)
  e.on_resources(res("perception", idl::LoadClass::perception_extra, 120), 10 * kSec);
  e.on_resources(res("old", idl::LoadClass::language, 200), 1 * kSec);              // rapport vieux de 9 s…
  auto r = e.reply({}, 10 * kSec);
  CHECK_EQ(r.processing.size(), std::size_t{3});  // perception, attention, old (9 s < 10 s) ; memory au repos
  CHECK(has(r.processing[0].what, "« old » : 200 millicœurs sur 300"));
  CHECK(has(r.processing[1].what, "« perception » : 120 millicœurs sur 300") && has(r.processing[1].why, "classe perception d'appoint"));
  CHECK(has(r.processing[2].what, "« attention »"));
  r = e.reply({}, 11 * kSec + 1);  // … et plus de 10 s : ignoré (module muet ≠ module occupé)
  CHECK(std::none_of(r.processing.begin(), r.processing.end(), [](const auto& i) { return has(i.what, "« old »"); }));
  idl::IntrospectionRequest q;
  q.include_idle = true;
  const auto with_idle = e.reply(q, 11 * kSec);
  CHECK(has(with_idle.text, "Au repos : memory."));
  CHECK(!has(e.reply({}, 11 * kSec).text, "Au repos"));  // seulement sur demande
  const auto none = e.reply(q, 100 * kSec);              // tout est périmé
  CHECK(none.processing.empty() && has(none.text, "aucun module."));
}

ACAI_TEST(lists_and_texts_are_bounded_clean_utf8_and_hostile_strings_are_defused) {
  IntrospectionConfig cfg;
  IntrospectionEngine e(cfg);
  const std::string accents(10'000, 'x');
  std::string hostile_kind;
  for (int i = 0; i < 400; ++i) hostile_kind += "é";  // 800 octets d'UTF-8 sur deux octets : la coupe à 32 octets doit tomber entre deux caractères
  for (std::uint64_t id = 1; id <= 60; ++id) {
    idl::GoalState g = goal(id, idl::GoalClass::exploration, idl::GoalStatus::active, hostile_kind.c_str(), "raison\nsur\x01" "deux\tlignes ", id);
    g.reason += std::string(5000, 'r');
    g.proposer = std::string("proposeur\x07") + accents;
    e.on_goal(g, kSec);
    e.on_goal(goal(1000 + id, idl::GoalClass::maintenance, idl::GoalStatus::suspended, hostile_kind.c_str(), "", id), kSec);
  }
  for (int i = 0; i < 40; ++i) e.on_resources(res(("module\n" + std::to_string(i) + hostile_kind).c_str(), idl::LoadClass::cognition_core, 50 + i), kSec);
  const auto r = e.reply({}, 2 * kSec);
  CHECK_EQ(r.processing.size(), cfg.max_items);
  CHECK_EQ(r.suspended.size(), cfg.max_items);
  check_reply_hygiene(r, cfg);
  CHECK(r.text.size() <= cfg.max_text);
  for (const auto& it : r.processing) CHECK(it.why.size() <= cfg.max_why);
  // La requête de simulation : motif nettoyé et borné.
  idl::SimulationRequest rq;
  rq.request_id = 1;
  rq.reason = std::string("motif\x1b[31m") + std::string(1000, 'm');
  e.on_sim_request(rq);
  e.on_sim_status(sim_status(1, idl::SimKind::event, true, idl::SimOutcome::completed), kSec);
  for (const auto& it : e.reply({}, 2 * kSec).processing) CHECK(clean(it.what) && clean(it.why) && it.why.size() <= cfg.max_why);
}

ACAI_TEST(goal_memory_is_bounded_and_finished_goals_are_evicted_first) {
  IntrospectionConfig cfg;
  cfg.max_goals = 20;
  cfg.max_items = 1000;
  IntrospectionEngine e(cfg);
  for (std::uint64_t id = 1; id <= 10; ++id) e.on_goal(goal(id, idl::GoalClass::exploration, idl::GoalStatus::achieved, "old", "", 0, static_cast<platform::TimeNs>(id)), kSec);
  for (std::uint64_t id = 11; id <= 40; ++id) e.on_goal(goal(id, idl::GoalClass::exploration, idl::GoalStatus::active, "live", "", 0, static_cast<platform::TimeNs>(id)), kSec);
  const auto r = e.reply({}, 2 * kSec);
  CHECK(r.processing.size() <= cfg.max_goals);
  CHECK(r.processing.size() == 20);  // la mémoire est pleine de buts ACTIFS : tous les terminés sont partis
  // Quand il n'y a plus de terminé à évincer, le plus ancien (plus petit identifiant) part.
  IntrospectionEngine f(cfg);
  for (std::uint64_t id = 1; id <= 25; ++id) f.on_goal(goal(id, idl::GoalClass::social, idl::GoalStatus::active, "live", "", 0, static_cast<platform::TimeNs>(id)), kSec);
  const auto r2 = f.reply({}, 2 * kSec);
  CHECK_EQ(r2.processing.size(), std::size_t{20});
  CHECK(std::none_of(r2.processing.begin(), r2.processing.end(), [](const auto& i) { return i.since_ns == 0; }));
}

ACAI_TEST(replaying_the_same_published_messages_gives_the_same_reply_and_texts_never_claim_experience) {
  const auto run = [](std::uint64_t seed) {
    platform::SplitMix64 rng(seed);
    IntrospectionEngine e;
    static const char* const kReasons[] = {"intuition:person@(1,0)", "demande de Marie", "batterie basse", "préempté par la sécurité", "", "exploration de la zone nord"};
    static const char* const kKinds[] = {"explore", "goto", "greet", "return_to_charger", "rest"};
    idl::IntrospectionReply last;
    for (int i = 0; i < 400; ++i) {
      const platform::TimeNs now = static_cast<platform::TimeNs>(i) * 100'000'000;
      switch (rng.next_u64() % 6) {
        case 0: e.on_goal(goal(1 + rng.next_u64() % 12, static_cast<idl::GoalClass>(1 + rng.next_u64() % 6), static_cast<idl::GoalStatus>(rng.next_u64() % 6), kKinds[rng.next_u64() % 5], kReasons[rng.next_u64() % 6], rng.next_u64() % 50, now), now); break;
        case 1: {
          idl::AttentionFocus f;
          f.version = rng.next_u64() % 5;
          for (std::uint64_t k = 0; k < rng.next_u64() % 4; ++k) f.focus.push_back({1 + rng.next_u64() % 9, static_cast<std::int32_t>(rng.next_u64() % 1000), kReasons[rng.next_u64() % 6]});
          e.on_focus(f, now);
          break;
        }
        case 2: e.on_sim_status(sim_status(1 + rng.next_u64() % 6, static_cast<idl::SimKind>(rng.next_u64() % 5), rng.next_u64() % 2 == 0, static_cast<idl::SimOutcome>(rng.next_u64() % 6), rng.next_u64() % 2 == 0, rng.next_u64() % 100, static_cast<std::int64_t>(rng.next_u64() % 5000)), now); break;
        case 3: e.on_shed(shed(static_cast<int>(rng.next_u64() % 6), {{idl::LoadClass::simulation, static_cast<int>(rng.next_u64() % 3) * 500}, {idl::LoadClass::deep_recall, static_cast<int>(rng.next_u64() % 3) * 500}}, kReasons[rng.next_u64() % 6], rng.next_u64() % 4), now); break;
        case 4: e.on_resources(res(kKinds[rng.next_u64() % 5], static_cast<idl::LoadClass>(rng.next_u64() % 7), static_cast<int>(rng.next_u64() % 200)), now); break;
        default: {
          idl::IntrospectionRequest q;
          q.include_idle = rng.next_u64() % 2 == 0;
          last = e.reply(q, now);
          check_reply_hygiene(last, IntrospectionConfig{});
          break;
        }
      }
    }
    return last;
  };
  CHECK(run(7) == run(7));  // rejouable (PLT-10)
  CHECK(!(run(7) == run(8)));
  for (const std::uint64_t seed : {11ULL, 12ULL, 13ULL}) {
    const auto r = run(seed);
    CHECK(!r.text.empty());
  }
}

// ------------------------------------------------------------------------------------------------ le service de bus

namespace {
struct IntroRig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  p3test::SafeProbe probe{bus};  // plusieurs fils publient dans le test de concurrence : sim::Probe n'est pas fait pour cela
  IntrospectionService svc{bus, clock};
  Out<idl::GoalState> goals{bus, clock, "executive/goals", et::kGoalState};
  Out<idl::AttentionFocus> focus{bus, clock, "attention/focus", et::kAttentionFocus};
  Out<idl::SimulationRequest> sim_req{bus, clock, "cognition/planner", pt::kSimRequests};
  Out<idl::SimulationStatus> sim_st{bus, clock, "imagination/status", pt::kSimStatus};
  Out<idl::ShedDirective> shed_out{bus, clock, "sched/shed", pt::kShedDirective};
  Out<idl::ResourceReport> resources{bus, clock, "sched/resources", pt::kResourceReports};
  std::optional<idl::IntrospectionReply> ask(bool idle = false) {
    idl::IntrospectionRequest q;
    q.include_idle = idle;
    return p3test::ask<idl::IntrospectionReply>(bus, pt::kIntrospectService, q, clock.now_ns());
  }
};
}  // namespace

ACAI_TEST(service_builds_its_answer_only_from_published_messages) {
  IntroRig r;
  r.clock.advance_ns(10 * kSec);
  CHECK(r.ask().has_value() && r.ask()->text == "Rien n'est en cours de traitement. Rien n'est suspendu.");
  r.goals.send(goal(5, idl::GoalClass::exploration, idl::GoalStatus::active, "explore", "intuition:x", 42, 5 * kSec), r.clock.now_ns());
  idl::SimulationRequest rq;
  rq.request_id = 8;
  rq.reason = "anticiper la traversée";
  r.sim_req.send(rq, r.clock.now_ns(), {}, 0, idl::Provenance::inferred);
  r.sim_st.send(sim_status(8, idl::SimKind::event, true, idl::SimOutcome::completed, false, 10, 200), r.clock.now_ns(), {}, 0, idl::Provenance::imagined);
  r.shed_out.send(shed(2, {{idl::LoadClass::simulation, 0}}, "charge élevée", 1), r.clock.now_ns());
  r.resources.send(res("perception", idl::LoadClass::perception_extra, 150), r.clock.now_ns());
  const auto a = r.ask(true);
  CHECK(a.has_value());
  if (a) {
    CHECK(has(a->text, "but actif « explore »") && has(a->text, "(décision n°42)") && has(a->text, "simulation événementielle n°8"));
    CHECK(has(a->text, "simulation spéculative suspendue") && has(a->text, "« perception » : 150 millicœurs"));
    CHECK(a->processing.size() == 3 && a->suspended.size() == 1);
    CHECK(has(a->processing[1].why, "anticiper la traversée") || has(a->processing[2].why, "anticiper la traversée"));
    check_reply_hygiene(*a, IntrospectionConfig{});
  }
  // Chaque réponse est aussi publiée : rejouable depuis le journal.
  const auto published = r.probe.all<idl::IntrospectionReply>(pt::kIntrospectReplies);
  CHECK_EQ(published.size(), std::size_t{3});
  for (const auto& it : r.probe.items()) {
    if (it.topic != pt::kIntrospectReplies) continue;
    CHECK(it.msg->env.source == pt::kSrcIntrospection && it.msg->env.provenance == idl::Provenance::inferred);
    CHECK(!it.msg->env.cause_ids.empty());
  }
  // La simulation se termine : elle disparaît des traitements en cours.
  r.sim_st.send(sim_status(8, idl::SimKind::event, false, idl::SimOutcome::completed, false, 150, 3000), r.clock.now_ns(), {}, 0, idl::Provenance::imagined);
  const auto b = r.ask();
  CHECK(b.has_value() && !has(b->text, "simulation événementielle n°8"));
}

ACAI_TEST(service_survives_garbage_input_and_garbage_requests) {
  IntroRig r;
  for (const char* topic : {et::kGoalState, et::kAttentionFocus, pt::kSimRequests, pt::kSimStatus, pt::kShedDirective, pt::kResourceReports}) {
    auto junk = std::make_shared<platform::Message>();
    junk->env.source = "x/y";
    junk->env.schema = idl::schema_id_of<idl::GoalState>();
    junk->payload = {0xFF, 0x00, 0x13};
    r.bus.publish(topic, junk);
  }
  auto bad = std::make_shared<platform::Message>();
  bad->env.schema = idl::schema_id_of<idl::IntrospectionRequest>();
  bad->env.source = "tools/ask";
  bad->payload = {9, 9, 9, 9, 9, 9, 9, 9, 9, 9};
  const auto reply = r.bus.request(pt::kIntrospectService, bad, std::chrono::milliseconds(100));
  CHECK(reply.has_value() && *reply != nullptr);
  if (reply && *reply) {
    const auto a = executive::decode<idl::IntrospectionReply>(**reply);
    CHECK(a.has_value() && has(a->text, "illisible") && a->processing.empty());
  }
  CHECK_EQ(r.svc.unreadable(), std::uint64_t{1});
  CHECK(r.ask().has_value());  // et le service répond toujours
}

ACAI_TEST(service_is_thread_safe_while_messages_keep_arriving) {
  IntroRig r;
  std::atomic<bool> stop{false};
  std::atomic<int> answers{0};
  std::vector<std::thread> askers;
  for (int t = 0; t < 3; ++t) {
    askers.emplace_back([&] {
      while (!stop.load()) {
        const auto a = p3test::ask<idl::IntrospectionReply>(r.bus, pt::kIntrospectService, idl::IntrospectionRequest{true}, r.clock.now_ns());
        if (a && !a->text.empty()) answers.fetch_add(1);
      }
    });
  }
  for (std::uint64_t i = 1; i <= 300; ++i) {
    r.goals.send(goal(i % 20 + 1, idl::GoalClass::exploration, i % 3 == 0 ? idl::GoalStatus::suspended : idl::GoalStatus::active, "explore", "x", i), r.clock.now_ns());
    r.resources.send(res("perception", idl::LoadClass::perception_extra, static_cast<int>(i % 100)), r.clock.now_ns());
  }
  stop.store(true);
  for (auto& t : askers) t.join();
  CHECK(answers.load() > 0);
  CHECK(r.svc.answered() >= static_cast<std::uint64_t>(answers.load()));
  const auto final_reply = r.ask();
  CHECK(final_reply.has_value() && !final_reply->processing.empty());
}
