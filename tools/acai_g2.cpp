// Banc de validation de la porte G2 (P2 « Décider et expliquer ») : rejoue SC-8, mesure les latences, vérifie le rejeu octet
// pour octet et l'explicabilité depuis le journal seul. `--check` échoue si un critère n'est pas tenu.
//   acai_g2 --out DIR [--check]            scénario SC-8, mesures, rejeu, explicabilité
//   acai_g2 --out DIR --golden FICHIER      rejoue les ENTRÉES d'un journal de référence (produit sous Linux/x86-64) dans un
//                                           système neuf et compare, octet pour octet : preuve que les décisions ne dépendent
//                                           ni de la plateforme ni du compilateur (ADR-0007). À régénérer VOLONTAIREMENT si le
//                                           comportement de P2 change (acai_g2 --out D, puis copier D/sc8_live.acailog).
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>

#include "acai/sim/g2_scenarios.hpp"

using namespace acai;

static std::string F(const char* fmt, ...) __attribute__((format(printf, 1, 2)));
static std::string F(const char* fmt, ...) {
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  return buf;
}

int main(int argc, char** argv) {
  std::string out = "g2_out";
  std::string golden;
  bool check = false;
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--out") == 0 && i + 1 < argc) out = argv[++i];
    else if (std::strcmp(argv[i], "--golden") == 0 && i + 1 < argc) golden = argv[++i];
    else if (std::strcmp(argv[i], "--check") == 0) check = true;
    else {
      std::fprintf(stderr, "usage : acai_g2 --out DIR [--check]\n");
      return 2;
    }
  }
  std::filesystem::create_directories(out);
  if (!golden.empty()) {
    std::uint64_t n = 0;
    const bool same = sim::replay_check(golden, out + "/golden_replay.acailog", executive::ExecConfig{}, executive::ExecOptions{}, &n);
    std::printf("journal de reference : %llu entrees rejouees, sorties identiques octet pour octet : %s\n", static_cast<unsigned long long>(n), same ? "oui" : "NON");
    return (check && !same) ? 1 : 0;
  }
  const std::string live = out + "/sc8_live.acailog";
  const std::string replayed = out + "/sc8_replay.acailog";
  const sim::Sc8Result o = sim::run_sc8(live);
  std::uint64_t replayed_inputs = 0;
  const bool identical = sim::replay_check(live, replayed, executive::ExecConfig{}, executive::ExecOptions{}, &replayed_inputs);
  executive::DecisionRegistry reloaded;
  const std::size_t n_reloaded = reloaded.load_from_log(live);
  std::size_t explainable = 0;
  for (std::uint64_t id = 1; id < reloaded.next_id(); ++id) {
    const executive::Explanation e = executive::Explainer::why_decision(reloaded, id);
    explainable += (e.known && !e.text.empty() && !e.cited.empty()) ? std::size_t{1} : std::size_t{0};
  }
  const auto ms = [](platform::TimeNs ns) { return static_cast<double>(ns) / 1e6; };
  const bool lat_ok = o.latency_decision_ns >= 0 && o.latency_decision_ns <= 100'000'000 && o.latency_cancel_ns >= 0 && o.latency_cancel_ns <= 100'000'000 &&
                      o.latency_request_ns >= 0 && o.latency_request_ns <= 100'000'000;
  const bool flow_ok = o.init_ok && o.exploring && o.decision_found && o.exploration_abandoned && o.recharge_started && o.degraded_entered && o.docked && o.back_to_rest;
  const bool explain_ok = n_reloaded > 0 && explainable == n_reloaded && o.explanation.find("ENERGY_CRITICAL") != std::string::npos;
  const bool wall_ok = o.worst_step_wall_ms < 100.0;

  std::string rep;
  const auto line = [&rep](const std::string& text) { rep += text + "\n"; };
  line("G2 - Decider et expliquer : SC-8 (batterie critique en exploration)");
  line(F("  chaine complete (init, exploration, abandon, retour, arrimage, repos) : %s", flow_ok ? "oui" : "NON"));
  line(F("  latence capture -> decision     : %.1f ms  (cible <= 100 ms)", ms(o.latency_decision_ns)));
  line(F("  latence capture -> annulation   : %.1f ms  (cible <= 100 ms)", ms(o.latency_cancel_ns)));
  line(F("  latence capture -> retour base  : %.1f ms  (cible <= 100 ms)", ms(o.latency_request_ns)));
  line(F("  calcul reel du pas le plus long : %.3f ms  (EXE-05 : <= 100 ms, sans IA)", o.worst_step_wall_ms));
  line(F("  mesure critique recue : %s de charge", executive::fmt_percent(o.battery_charge_permille).c_str()));
  line(F("  decisions du journal : %zu, expliquees : %zu", n_reloaded, explainable));
  line(F("  rejeu : %llu entrees republiees, journaux identiques octet pour octet : %s", static_cast<unsigned long long>(replayed_inputs), identical ? "oui" : "NON"));
  line("  explication (sans modele de langage) :");
  line("    " + o.explanation);
  const bool ok = flow_ok && lat_ok && explain_ok && wall_ok && identical;
  line(std::string("G2 : ") + (ok ? "REUSSI" : "ECHEC"));
  std::fputs(rep.c_str(), stdout);
  std::ofstream(out + "/g2_report.txt") << rep;
  return (check && !ok) ? 1 : 0;
}
