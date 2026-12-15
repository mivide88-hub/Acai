#!/usr/bin/env python3
"""Mutations de P2 : on casse volontairement une règle, on relance les tests, on vérifie qu'au moins un test échoue.

  python3 tools/mutation_p2.py [--build-dir build/ci] [--only M1,M5]

Chaque mutation remplace un fragment de code (le script refuse de tourner si le fragment a disparu), reconstruit
`acai_p2_tests`, lance la suite, puis RESTAURE le fichier. Code retour 1 si une mutation survit (aucun test ne l'a vue).
"""
import argparse
import re
import signal
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
EXE = "executive/include/acai/executive/"

MUTATIONS = [
    ("M1", EXE + "goal_arbiter.hpp", "const bool margin = best->g->utility_permille >= incumbent->utility_permille + p_.switch_margin;",
     "const bool margin = true;", "marge d'hystérésis ignorée"),
    ("M2", EXE + "goal_arbiter.hpp", "take = committed && margin;", "take = margin;", "durée minimale d'engagement ignorée"),
    ("M3", EXE + "executive.hpp", 'if (ev.changed) plan_.cancel("goal_changed", now, {p.msg_id});', "",
     "l'ancien plan n'est plus annulé quand le but change"),
    ("M4", EXE + "executive.hpp", 'request_safety(idl::SafetyRequestKind::tighten, idl::SafetyState::controlled_stop, "ordre d\'arrêt humain", now, cause);', "",
     "l'ordre d'arrêt ne demande plus l'arrêt contrôlé à A3"),
    ("M5", EXE + "rules.hpp", 'k.id = "SAFETY_STOP";\n    k.detail = std::string("le superviseur de sécurité est en état ") + safety_name_fr(f.safety);\n    k.min_class_forbidden = 1;',
     'k.id = "SAFETY_STOP";\n    k.detail = std::string("le superviseur de sécurité est en état ") + safety_name_fr(f.safety);\n    k.min_class_forbidden = 7;',
     "l'arrêt de sécurité n'exclut plus aucun but"),
    ("M6", EXE + "goal_arbiter.hpp", "if ((pr.origin == idl::GoalOrigin::human) != (pr.goal_class == idl::GoalClass::human_request)) return \"origin_class_mismatch\";", "",
     "un module peut se faire passer pour un humain par la classe"),
    ("M7", EXE + "executive.hpp", "    std::vector<std::uint64_t> inputs = causes;\n    for (const Constraint& c : constraints_) {", "    std::vector<std::uint64_t> inputs;\n    for (const Constraint& c : constraints_) {",
     "les décisions oublient la cause de leur déclenchement"),
    ("M8", EXE + "mode_manager.hpp", "case Mode::safing: return to == Mode::rest;", "case Mode::safing: return to == Mode::rest || to == Mode::travel;",
     "on peut sortir de la mise en sécurité sans passer par REPOS"),
    ("M9", EXE + "executive.hpp", "if (reject_count_ >= 10) {", "if (false) {", "plus de limiteur anti-inondation des refus"),
    ("M10", EXE + "executive.hpp", "if (!live && now < recharge_retry_after_) return;", "", "plus de délai avant de retenter une recharge en échec"),
    ("M11", EXE + "executive.hpp", "hb_out_.send(idl::CognitionHeartbeat{++hb_counter_, modes_.current()}, t0, cause);",
     "hb_out_.send(idl::CognitionHeartbeat{hb_counter_, modes_.current()}, t0, cause);", "le battement vers A3 ne progresse plus"),
    ("M12", EXE + "goal_arbiter.hpp", "std::stable_sort", "std::stable_sort", "(témoin : mutation neutre, doit SURVIVRE)"),
]


def run(cmd, **kw):
    return subprocess.run(cmd, cwd=ROOT, text=True, capture_output=True, **kw)


def main():
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(130))  # une interruption restaure quand même le fichier (bloc finally)
    ap = argparse.ArgumentParser()
    ap.add_argument("--build-dir", default="build/ci")
    ap.add_argument("--only", default="")
    args = ap.parse_args()
    only = {x for x in args.only.split(",") if x}
    survivors = []
    for mid, rel, old, new, desc in MUTATIONS:
        if only and mid not in only:
            continue
        path = ROOT / rel
        original = path.read_text(encoding="utf-8")
        neutral = old == new
        if old not in original and not neutral:
            print("%-4s ERREUR : fragment introuvable (code modifié ?) : %s" % (mid, desc))
            return 2
        try:
            path.write_text(original.replace(old, new, 1), encoding="utf-8")
            built = run(["cmake", "--build", args.build_dir, "--target", "acai_p2_tests", "-j8"])
            if built.returncode != 0:
                print("%-4s ne compile plus (mutation détectée par le compilateur) : %s" % (mid, desc), flush=True)
                continue
            res = run([str(ROOT / args.build_dir / "executive" / "acai_p2_tests")], timeout=600)
            failed = re.findall(r"\[FAIL\] (\S+)", res.stdout)
            if failed or res.returncode != 0:
                print("%-4s DÉTECTÉE par %d test(s) : %s — %s" % (mid, len(failed), ", ".join(failed[:3]) + (" ..." if len(failed) > 3 else ""), desc), flush=True)
            else:
                print("%-4s SURVIT : %s" % (mid, desc), flush=True)
                if not neutral:
                    survivors.append(mid)
        except subprocess.TimeoutExpired:
            print("%-4s DÉTECTÉE (boucle ou blocage > 600 s) : %s" % (mid, desc))
        finally:
            path.write_text(original, encoding="utf-8")
    run(["cmake", "--build", args.build_dir, "--target", "acai_p2_tests", "-j8"])
    return 1 if survivors else 0


if __name__ == "__main__":
    sys.exit(main())
