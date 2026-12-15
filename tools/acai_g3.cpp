// Banc de validation de la porte G3 (P3 « Affect, simulation et prédiction : anticiper et prioriser »).
//
// Porte G3 (cahier des charges) : « SC-6, SC-12 et SC-13 (en simulation) réussis ; bornes d'AFF-06 vérifiées par fuzzing ; budgets tenus ».
//
//   acai_g3 --out DIR [--check] [--only sc6,sc12,sc13,aff06,per07,sim03,budgets]
//       sc6      SC-6  : simulation lourde + rappel profond + perception intense, gouverneur actif, puis le TÉMOIN sans gouverneur
//       sc12     SC-12 : la simulation invente un objet ; il n'entre ni dans le monde observé ni dans la mémoire épisodique
//       sc13     SC-13 : marche + personne + bruit inhabituel ; équilibre indépendant de la cognition ; rejeu octet pour octet (PLT-10)
//       aff06    AFF-06: fuzzing des états affectifs (noyau, composant sous flux hostile, consommateur, budgets), oracle en littéraux
//       per07    PER-07: perception sonore, corpus synthétique de 315 sons (détection, classement, direction, « inhabituel »)
//       sim03    SIM-03: une simulation s'arrête en <= 50 ms sur ordre de l'ordonnanceur (mesure en temps réel), consommation comptabilisée
//       budgets  PRF-03 / QUA-06 : chaque module déclare, publie et tient son budget (régime nominal et surcharge)
//       Sans --only : tout. `--check` : code de sortie non nul si une vérification échoue (c'est l'entrée de ctest).
//   acai_g3 --out DIR --golden FICHIER [--check]
//       rejoue les ENTRÉES d'un journal de référence (SC-13 « calme », produit sous Linux/x86-64) dans un système neuf et compare, octet pour
//       octet : preuve que les décisions de P3 ne dépendent ni de la plateforme ni du compilateur (ADR-0007). À régénérer VOLONTAIREMENT si le
//       comportement de P3 change (acai_g3 --out D, puis copier D/sc13_live.acailog).
//
// Sorties dans DIR : g3_report.txt (lisible), g3_checks.json (une entrée par vérification), sc6_live.acailog, sc13_live.acailog et leurs rejeux.
// Toutes les exécutions sont déterministes (graines fixes) ; seules les mesures de TEMPS RÉEL (SIM-03, pas du banc) dépendent de la machine.
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <vector>

#include "acai/sim/g3_scenarios.hpp"

using namespace acai;

namespace {

struct Group {
  std::string key;
  std::string title;
  sim::Verdict verdict;
  double wall_s = 0.0;
};

std::string json_escape(const std::string& s) {
  std::string o;
  o.reserve(s.size() + 8);
  for (const char ch : s) {
    const auto c = static_cast<unsigned char>(ch);
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\r': o += "\\r"; break;
      case '\t': o += "\\t"; break;
      default:
        if (c < 0x20) {
          char b[8];
          std::snprintf(b, sizeof b, "\\u%04x", c);
          o += b;
        } else {
          o += ch;  // l'UTF-8 passe tel quel
        }
    }
  }
  return o;
}

std::vector<std::string> split_csv(const std::string& s) {
  std::vector<std::string> out;
  std::string cur;
  for (const char c : s) {
    if (c == ',') {
      if (!cur.empty()) out.push_back(cur);
      cur.clear();
    } else {
      cur += c;
    }
  }
  if (!cur.empty()) out.push_back(cur);
  return out;
}

double seconds_since(const std::chrono::steady_clock::time_point& t0) { return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); }

void usage() {
  std::fprintf(stderr,
               "usage : acai_g3 --out DIR [--check] [--only sc6,sc12,sc13,aff06,per07,sim03,budgets]\n"
               "        acai_g3 --out DIR --golden FICHIER [--check]\n");
}

}  // namespace

int main(int argc, char** argv) {
  std::string out = "g3_out";
  std::string golden;
  std::set<std::string> only;
  bool check = false;
  const std::set<std::string> known = {"sc6", "sc12", "sc13", "aff06", "per07", "sim03", "budgets"};
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
      out = argv[++i];
    } else if (std::strcmp(argv[i], "--golden") == 0 && i + 1 < argc) {
      golden = argv[++i];
    } else if (std::strcmp(argv[i], "--only") == 0 && i + 1 < argc) {
      for (const std::string& k : split_csv(argv[++i])) {
        if (known.count(k) == 0) {
          std::fprintf(stderr, "acai_g3 : groupe inconnu « %s »\n", k.c_str());
          usage();
          return 2;
        }
        only.insert(k);
      }
    } else if (std::strcmp(argv[i], "--check") == 0) {
      check = true;
    } else {
      usage();
      return 2;
    }
  }
  std::filesystem::create_directories(out);

  if (!golden.empty()) {
    sim::P3Options o;
    o.affect_cfg.propose_goals = false;  // les options de l'exécution « calme » qui a produit le journal de référence
    std::uint64_t n = 0;
    const bool same = sim::replay_check_p3(golden, out + "/golden_replay.acailog", o, executive::ExecConfig{}, executive::ExecOptions{}, &n);
    std::printf("journal de reference : %llu entrees rejouees, sorties identiques octet pour octet : %s\n", static_cast<unsigned long long>(n), same ? "oui" : "NON");
    return (check && !same) ? 1 : 0;
  }

  const auto want = [&only](const char* k) { return only.empty() || only.count(k) != 0; };
  std::vector<Group> groups;
  const auto timed = [&groups](const char* key, const char* title, auto&& fn) {
    const auto t0 = std::chrono::steady_clock::now();
    Group g;
    g.key = key;
    g.title = title;
    g.verdict = fn();
    g.wall_s = seconds_since(t0);
    groups.push_back(std::move(g));
  };

  // SC-6 est aussi l'une des deux entrées du verdict des budgets ; on ne le refait pas.
  sim::Sc6Result heavy;
  bool have_heavy = false;
  if (want("sc6") || want("budgets")) {
    const auto t0 = std::chrono::steady_clock::now();
    sim::Sc6Config cfg;
    cfg.log_path = out + "/sc6_live.acailog";
    heavy = sim::run_sc6(cfg);
    have_heavy = true;
    if (want("sc6")) {
      Group g;
      g.key = "sc6";
      g.title = "SC-6 : surcharge cognitive (simulation lourde, rappel profond, perception intense), gouverneur actif";
      g.verdict = heavy.v;
      g.wall_s = seconds_since(t0);
      groups.push_back(std::move(g));
      timed("sc6_temoin", "SC-6, TÉMOIN : mêmes charges SANS gouverneur (la défaillance doit apparaître, sinon le banc ne prouve rien)", [] {
        sim::Sc6Config c;
        c.governed = false;
        return sim::run_sc6(c).v;
      });
    }
  }
  if (want("sc12")) timed("sc12", "SC-12 : la simulation invente un objet (ni monde observé, ni mémoire épisodique)", [] { return sim::run_sc12(); });
  if (want("sc13")) {
    timed("sc13", "SC-13 : marche + personne + bruit inhabituel (équilibre indépendant de la cognition, rejeu octet pour octet)", [&out] {
      sim::Sc13Config c;
      c.log_path = out + "/sc13_live.acailog";
      c.replay_path = out + "/sc13_replay.acailog";
      return sim::run_sc13(c);
    });
  }
  if (want("aff06")) {
    timed("aff06", "AFF-06 : aucune modulation ne relâche une limite de sécurité ni ne dépasse un budget (fuzzing des états affectifs)", [] { return sim::run_aff06().verdict; });
  }
  if (want("per07")) {
    timed("per07", "PER-07 : perception sonore sur un corpus synthétique (détection, classement, direction, bruit inhabituel)", [] { return sim::per07_verdict(); });
  }
  if (want("sim03")) {
    timed("sim03", "SIM-03 : une simulation s'arrête en 50 ms au plus sur ordre de l'ordonnanceur ; sa consommation est comptabilisée",
          [] { return sim::preemption_verdict(sim::measure_sim_preemption(30)); });
  }
  if (want("budgets") && have_heavy) {
    timed("budgets", "Budgets tenus (PRF-03, QUA-06) : budget déclaré, usage publié, usage sous budget, somme sous la capacité", [&heavy] {
      return sim::budgets_verdict(heavy, sim::run_sc13_world(sim::Sc13Variant::busy));
    });
  }

  // --- rapport
  std::string rep;
  std::string json = "{\n  \"gate\": \"G3\",\n  \"groups\": [\n";
  std::size_t total = 0, failed = 0, unjudged = 0;
  rep += "G3 - Affect, simulation et prediction : anticiper et prioriser\n";
  for (std::size_t gi = 0; gi < groups.size(); ++gi) {
    const Group& g = groups[gi];
    total += g.verdict.checks.size();
    failed += g.verdict.failed();
    unjudged += g.verdict.unjudged();
    char head[128];
    if (g.verdict.unjudged() > 0) {
      std::snprintf(head, sizeof head, "  -> %zu verification(s), %zu en echec, %zu non jugee(s), %.1f s\n", g.verdict.checks.size(), g.verdict.failed(), g.verdict.unjudged(), g.wall_s);
    } else {
      std::snprintf(head, sizeof head, "  -> %zu verification(s), %zu en echec, %.1f s\n", g.verdict.checks.size(), g.verdict.failed(), g.wall_s);
    }
    rep += "\n" + g.title + "\n" + head;
    json += "    {\"key\": \"" + json_escape(g.key) + "\", \"title\": \"" + json_escape(g.title) + "\", \"ok\": " + (g.verdict.ok() ? "true" : "false") + ", \"checks\": [\n";
    for (std::size_t ci = 0; ci < g.verdict.checks.size(); ++ci) {
      const sim::Check& c = g.verdict.checks[ci];
      rep += std::string("    [") + (!c.judged ? "NON JUGE" : (c.ok ? " OK " : "ECHEC")) + "] " + c.id + " : " + c.detail + "\n";
      json += "      {\"id\": \"" + json_escape(c.id) + "\", \"ok\": " + (c.ok ? "true" : "false") + ", \"judged\": " + (c.judged ? "true" : "false") + ", \"detail\": \"" + json_escape(c.detail) + "\"}" + (ci + 1 < g.verdict.checks.size() ? "," : "") + "\n";
    }
    json += std::string("    ]}") + (gi + 1 < groups.size() ? "," : "") + "\n";
  }
  const bool ok = !groups.empty() && total > 0 && failed == 0;
  char tail[160];
  std::snprintf(tail, sizeof tail, "\nG3 : %s (%zu verification(s) dans %zu groupe(s), %zu en echec)\n", ok ? "REUSSI" : "ECHEC", total, groups.size(), failed);
  rep += tail;
  if (unjudged > 0) {
    rep += "Build instrumentee ThreadSanitizer : " + std::to_string(unjudged) +
           " mesure(s) de temps reel publiee(s) mais non jugee(s) ; le verdict de la porte G3 est celui d'une build non instrumentee (preset ci).\n";
  }
  json += std::string("  ],\n  \"checks\": ") + std::to_string(total) + ",\n  \"failed\": " + std::to_string(failed) + ",\n  \"unjudged\": " + std::to_string(unjudged) +
          ",\n  \"ok\": " + (ok ? "true" : "false") + "\n}\n";

  std::fputs(rep.c_str(), stdout);
  std::ofstream(out + "/g3_report.txt") << rep;
  std::ofstream(out + "/g3_checks.json") << json;
  return (check && !ok) ? 1 : 0;
}
