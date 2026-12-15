#!/usr/bin/env python3
"""host_report.py — exécute toute la suite hôte et génère docs/validation/host-report.md avec les résultats MESURÉS.

Usage : python3 tools/host_report.py [--mutation] [--mutation-logs journal ...]
  --mutation        lance aussi tools/mutation_check.py en entier (quelques minutes)
  --mutation-logs   intègre des journaux de mutation déjà produits (par tranches)
Code de sortie : 0 si toute la suite hôte est conforme, 1 sinon. Ce rapport ne valide PAS la porte G4a (voir le plan)."""
import argparse
import datetime
import glob
import hashlib
import os
import platform
import re
import subprocess
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OUT = os.path.join(ROOT, "docs", "validation", "host-report.md")


def run(cmd, timeout=3600):
    p = subprocess.run(cmd, cwd=ROOT, shell=True, capture_output=True, text=True, timeout=timeout)
    return p.returncode, (p.stdout or "") + (p.stderr or "")


def head(cmd):
    return run(cmd + " 2>&1 | head -1")[1].strip()


def source_digest():
    h = hashlib.sha256()
    for sub in ("robot/safety-firmware/src", "robot/safety-firmware/include/sv"):
        for f in sorted(glob.glob(os.path.join(ROOT, sub, "*"))):
            h.update(os.path.basename(f).encode())
            h.update(open(f, "rb").read())
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--mutation", action="store_true")
    ap.add_argument("--mutation-logs", nargs="*", default=[])
    a = ap.parse_args()
    problems, md = [], []
    t0 = datetime.datetime.now()

    # ---- suite C -------------------------------------------------------------------------------------------
    rc, out = run("make test")
    c_rows = re.findall(r"^== (\S+) : (\d+) verifications, (\d+) echec\(s\)", out, re.M)
    fuzz = re.findall(r"^   (SC-10 .*|marche aleatoire .*|liaison .*)$", out, re.M)
    if rc != 0 or any(int(f) for _, _, f in c_rows) or len(c_rows) < 7:
        problems.append("suite C en échec")
    # ---- boucle temps réel C++ -----------------------------------------------------------------------------
    rc2, out2 = run("make rt")
    rt_rows = re.findall(r"^== (\S+) : (\d+) verifications, (\d+) echec\(s\)", out2, re.M)
    rt_info = re.findall(r"^   (boucle reelle .*)$", out2, re.M)
    if rc2 != 0 or not rt_rows or any(int(f) for _, _, f in rt_rows):
        problems.append("tests C++ en échec")
    # ---- outillage ----------------------------------------------------------------------------------------
    rc3, out3 = run("make test-tools")
    tl_pass, tl_fail = len(re.findall(r"^PASS ", out3, re.M)), len(re.findall(r"^FAIL ", out3, re.M))
    if rc3 != 0 or tl_fail or tl_pass == 0:
        problems.append("tests d'outillage en échec")
    # ---- inspection SEC-01 ---------------------------------------------------------------------------------
    rc4, out4 = run("make inspect")
    insp = "\n".join(l for l in out4.splitlines() if not l.startswith(("sh ", "cc ", "make")))
    if rc4 != 0:
        problems.append("inspection SEC-01 non conforme")
    # ---- couverture ----------------------------------------------------------------------------------------
    rc5, out5 = run("sh tools/coverage.sh")
    cov = re.findall(r"^(sv_\w+\.c)\s+([\d.]+) %\s+\((\d+)\)", out5, re.M)
    if rc5 != 0 or not cov or any(float(p) < 90.0 for _, p, _ in cov):
        problems.append("couverture de lignes < 90 % ou mesure impossible")
    # ---- mutation ------------------------------------------------------------------------------------------
    mut_lines = []
    if a.mutation:
        _, mo = run("python3 tools/mutation_check.py", timeout=7200)
        mut_lines = mo.splitlines()
    for lg in a.mutation_logs:
        mut_lines += open(lg, encoding="utf-8").read().splitlines()
    muts = re.findall(r"^\s*(\d+)\. (TUE|SURVIVANT|INVALIDE)\s+(.*?)(?:\s+<- (\S+))?\s*$", "\n".join(mut_lines), re.M)
    # ---- gigue (fumée) -------------------------------------------------------------------------------------
    rcj, outj = run("./build/jitter_bench --period-us 1000 --seconds 3 --no-rt --busy-us 100")

    # ---- rapport -------------------------------------------------------------------------------------------
    md.append("# Rapport de validation hôte — P4a (généré)\n")
    md.append("Généré le %s par `tools/host_report.py`. Les nombres ci-dessous sont **mesurés par cette exécution**.\n" % t0.strftime("%Y-%m-%d %H:%M"))
    md.append("> **Ce rapport ne valide PAS la porte G4a.** Il établit que la logique du superviseur satisfait ses exigences en simulation "
              "sur hôte. La porte exige la validation sur banc (`G4a-plan-de-validation.md`, procédures B-01 à B-11).\n")
    verdict = "CONFORME (hôte)" if not problems else "NON CONFORME : " + " ; ".join(problems)
    md.append("**Verdict hôte : %s**\n" % verdict)
    md.append("## Environnement\n")
    md.append("| | |\n|---|---|\n| Compilateur C | %s |\n| Compilateur C++ | %s |\n| Python | %s |\n| Système | %s |\n| Empreinte SHA-256 des sources du noyau | `%s` |\n" %
              (head("cc --version"), head("c++ --version"), platform.python_version(), platform.platform(), source_digest()))
    md.append("## 1. Suite de tests C (avec AddressSanitizer + UndefinedBehaviorSanitizer, avertissements en erreurs)\n")
    md.append("| Fichier de test | Vérifications | Échecs |\n|---|---|---|")
    tot = 0
    for f, n, e in c_rows:
        md.append("| `%s` | %s | %s |" % (f, n, e)); tot += int(n)
    md.append("| **Total** | **%d** | **%d** |\n" % (tot, sum(int(e) for _, _, e in c_rows)))
    md.append("## 2. Propriétés et fuzzing (graine fixe, reproductible)\n")
    md.extend("* %s" % l.strip() for l in fuzz)
    md.append("\nInvariants vérifiés à chaque pas de la marche aléatoire : puissance autorisée ⇔ état ≠ ARRÊT DE PROTECTION ; "
              "aucune commande valide en arrêt de protection ; arrêt d'urgence ⇒ arrêt de protection (hors fenêtre d'épreuve ≤ 100 ms) ; "
              "locomotion muette > 50 ms ⇒ arrêt de protection ; remontée d'état uniquement par les chemins autorisés (acquittement physique "
              "valide pour quitter la protection, demande récente d'un cran à la fois sinon, épreuve de l'arrêt d'urgence avant NOMINAL) ; "
              "enveloppe de la commande transmise ; paramètres inchangés.\n")
    md.append("## 3. Boucle temps réel C++, estimation d'horloge, intégration boucle → liaison → superviseur\n")
    md.append("| Fichier de test | Vérifications | Échecs |\n|---|---|---|")
    md.extend("| `%s` | %s | %s |" % r for r in rt_rows)
    md.extend("\n* %s (informatif, non temps réel)" % l.strip() for l in rt_info[:1])
    md.append("\n## 4. Outillage (paramètres scellés, décodeur de boîte noire, cohérence Python ⇄ C)\n")
    md.append("%d vérifications réussies, %d échecs.\n" % (tl_pass, tl_fail))
    md.append("## 5. Inspection SEC-01 et empreinte mémoire\n")
    md.append("```\n%s\n```\n" % insp.strip())
    md.append("## 6. Couverture de lignes (QUA-02 : cible ≥ 90 % sur SEC et PLT)\n")
    md.append("| Fichier | Lignes exécutées | Lignes |\n|---|---|---|")
    md.extend("| `%s` | %s %% | %s |" % r for r in cov)
    md.append("")
    md.append("## 7. Contrôle par mutation\n")
    if muts:
        k = sum(1 for m in muts if m[1] == "TUE"); s = sum(1 for m in muts if m[1] == "SURVIVANT"); i = sum(1 for m in muts if m[1] == "INVALIDE")
        md.append("On injecte un défaut de sécurité à la fois dans une copie du firmware et on relance la suite : **%d mutants tués, %d survivants, %d invalides** sur %d.\n" % (k, s, i, len(muts)))
        md.append("| # | Défaut injecté | Résultat | Détecté par |\n|---|---|---|---|")
        md.extend("| %s | %s | %s | %s |" % (n, d, st, by or "—") for n, st, d, by in muts)
        if s or i:
            problems.append("mutants survivants ou invalides")
    else:
        md.append("Non exécuté dans cette génération (`make validate MUTATION=1` ou `make mutation`).")
    md.append("\n## 8. Banc de gigue — essai de fumée de 3 s (**NON temps réel : ne valide pas ROB-04**)\n")
    md.append("```\n%s\n```\n" % outj.strip())
    md.append("Le conteneur d'essai n'a ni SCHED_FIFO, ni mémoire verrouillée, ni noyau PREEMPT_RT, ni cœur isolé : la gigue observée "
              "(de l'ordre de la milliseconde) est sans rapport avec la cible. `jitter_bench` le signale lui-même et refuse de conclure.\n")
    md.append("## 9. Ce que ce rapport ne prouve pas\n")
    md.append("* Le comportement du **matériel** : chemin d'arrêt d'urgence, contacteur, dead-man, chien de garde, capteurs (B-01 à B-09).\n"
              "* La tenue **temps réel** d'un microcontrôleur (pire cas du tick) et la gigue sur 24 h du calculateur (B-10).\n"
              "* L'analyse SEC-06 (puissance coupée), la calibration des seuils, les décisions DO-2, DO-3, DO-7.\n"
              "* SC-10 **sur matériel** (1 000 000 de commandes sur le robot, porte G4b) : seule sa version hôte est faite ici.\n")
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    text = "\n".join(md) + "\n"
    if problems and "NON CONFORME" not in text:
        text = text.replace("**Verdict hôte : CONFORME (hôte)**", "**Verdict hôte : NON CONFORME : %s**" % " ; ".join(problems))
    open(OUT, "w", encoding="utf-8").write(text)
    print("rapport écrit : %s — %s" % (os.path.relpath(OUT, ROOT), "CONFORME (hôte)" if not problems else "; ".join(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
