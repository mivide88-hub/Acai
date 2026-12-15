#!/usr/bin/env python3
"""Mutations de P3 : on casse volontairement une règle, on vérifie que les tests ou la porte G3 le voient.

  python3 tools/mutation_p3.py [--only M01,M12] [--jobs 2] [--json mutation_p3.json] [--check-patterns]

Principe (voir docs/validation/G3.md) : chaque mutant est une copie modifiée d'UN en-tête, placée en tête du chemin d'inclusion ;
le dépôt n'est jamais modifié. Pour chaque mutant on compile les détecteurs qui devraient le voir et on les lance :

  unit:<famille>  tests/p3/test_<famille>.cpp + tests/test_main.cpp   (un test qui échoue = détecté)
  g3:<groupe>     tools/acai_g3.cpp --only <groupe> --check           (une vérification de la porte qui échoue = détecté)
  lint            tests/p3/test_detmath.cpp sur une COPIE des sources (le contrôle de source lit les fichiers, pas le chemin d'inclusion)

Un mutant « neutre » (témoin) doit SURVIVRE : il prouve que le montage ne détecte pas à tort. Code retour 1 si un mutant réel survit,
si un témoin est « détecté », ou si un mutant ne compile pas (ce n'est pas une détection).
"""
import argparse
import concurrent.futures
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CXX = os.environ.get("CXX", "g++")
FLAGS = ["-std=c++20", "-O1", "-ffp-contract=off", "-w", "-pthread"]
INC = ["interfaces/include", "interfaces/generated/cpp", "platform/include", "sim/include", "executive/include", "cognition/include",
       "cognition/attention/include", "cognition/self/include", "cognition/affect/include", "cognition/simulation/include",
       "world/temporal/include", "perception/audio/include", "memory/vector/include", "tests", "tests/p3"]
SCAN_DIRS = ["cognition", "world", "perception", "memory", "executive/include", "platform/include", "sim/include"]  # voir test_detmath.cpp

MOD = "cognition/include/acai/p3/modulation.hpp"
AFF = "cognition/affect/include/acai/affect/affect_core.hpp"
AFS = "cognition/affect/include/acai/affect/affect.hpp"
ATT = "cognition/attention/include/acai/attention/attention.hpp"
PRV = "platform/include/acai/platform/provenance.hpp"
GOV = "cognition/include/acai/p3/load_governor.hpp"
RUN = "cognition/simulation/include/acai/simulation/runner.hpp"
SIM = "cognition/simulation/include/acai/simulation/service.hpp"
TMP = "world/temporal/include/acai/world/temporal_model.hpp"
KNW = "cognition/self/include/acai/self/knowledge.hpp"
AUD = "perception/audio/include/acai/audio/audio.hpp"
VEC = "memory/vector/include/acai/memory/vector_index.hpp"
G3S = "sim/include/acai/sim/g3_scenarios.hpp"

# (id, fichier, ancien, nouveau, description, détecteurs, neutre)
MUTANTS = [
    # --- AFF-06 : bornes de la modulation et règles de contexte (ADR-0014)
    ("M01", MOD, "kRiskMin = 1000", "kRiskMin = 900", "borne basse du poids de risque abaissée (l'affect pourrait relâcher la vigilance)", ["unit:affect", "g3:aff06"], False),
    ("M02", MOD, "kToleranceMax = 600", "kToleranceMax = 1000", "tolérance au risque autorisée jusqu'à 1000 ‰", ["unit:affect", "g3:aff06"], False),
    ("M03", AFF, "    m.exploration_permille = 0;\n    m.safety_margin_permille = std::max(", "    m.safety_margin_permille = std::max(",
     "exploration permise hors de l'état de sécurité nominal", ["unit:affect", "g3:aff06"], False),
    ("M04", AFF, "    m.speed_scale_permille = std::min(m.speed_scale_permille, 700);\n", "", "vitesse non réduite hors de l'état de sécurité nominal", ["unit:affect", "g3:aff06"], False),
    ("M05", AFF, "    m.risk_tolerance_permille = std::min(m.risk_tolerance_permille, 200);\n", "", "règle « batterie basse ou inconnue » sans effet sur la tolérance", ["unit:affect", "g3:aff06"], False),
    ("M06", AFF, "  if (ctx.max_urgency >= 800) m.risk_tolerance_permille = std::min(m.risk_tolerance_permille, 100);\n", "",
     "règle « besoin urgent » supprimée", ["unit:affect", "g3:aff06"], False),
    ("M07", AFS, "    if (mod_version_ == 0) return;\n    publish_modulation(dyn_.values(), now, cause, false);", "    (void)now; (void)cause;",
     "pas de republication immédiate quand le contexte se resserre", ["unit:affect", "g3:aff06"], False),
    ("M08", ATT, "const idl::AffectModulation s = p3::sanitize(a);", "const idl::AffectModulation s = a;",
     "l'attention ne re-borne plus la modulation reçue (seconde ligne de défense)", ["unit:attention_p3", "g3:aff06"], False),
    ("M09", ATT, "  share[top] += 1000 - given;\n", "", "le reste du budget d'attention n'est plus distribué (somme ≠ 1000)", ["unit:attention_p3", "g3:aff06"], False),
    ("M10", AFS, "if (refuse(plausible_xyz(o->pose.position_m) && plausible_spread(o->pose.covariance_6x6[0]) && plausible_spread(o->pose.covariance_6x6[7]))) return;", "",
     "observations absurdes (NaN, hors du monde) acceptées par l'affect", ["unit:affect", "g3:aff06"], False),
    ("M11", AFS, "std::int32_t resource_budget_millicores = 50;", "std::int32_t resource_budget_millicores = 10;", "budget déclaré de l'affect inférieur à son usage", ["unit:affect", "g3:aff06"], False),
    # --- SC-12 : l'imaginé ne devient jamais un fait (cinq verrous, ADR-0012)
    ("M12", PRV, "  if (env_prov == idl::Provenance::imagined) return AdmitVerdict::rejected_imagined;\n", "",
     "verrou 1 supprimé : une enveloppe « imaginée » n'est plus refusée comme observation", ["unit:provenance", "g3:sc12"], False),
    ("M13", PRV, "if (!s || s->provenance != env_prov) return AdmitVerdict::rejected_inconsistent;", "if (!s) return AdmitVerdict::rejected_inconsistent;",
     "verrou 2 supprimé : la provenance de la charge peut contredire l'enveloppe", ["unit:provenance", "g3:sc12"], False),
    ("M14", PRV, "  if (is_imagination_source(m.env.source) || is_imagination_topic(topic)) return AdmitVerdict::rejected_source;  // verrou 3\n", "",
     "verrou 3 supprimé : sources et topics d'imagination admis comme observation", ["unit:provenance", "g3:sc12"], False),
    ("M15", PRV, "if (o && is_virtual_track_id(o->track_id)) return AdmitVerdict::rejected_inconsistent;", "if (o && false) return AdmitVerdict::rejected_inconsistent;",
     "verrou 5 supprimé : un identifiant de piste virtuel (bit 62) passe", ["unit:provenance", "g3:sc12"], False),
    ("M16", PRV, "return s->hypotheses.empty() ? AdmitVerdict::rejected_unlabeled : AdmitVerdict::admitted;", "return AdmitVerdict::admitted;",
     "un scénario sans liste d'hypothèses est admis (SIM-01)", ["unit:provenance", "g3:sc12"], False),
    ("M17", VEC, "if (v != platform::AdmitVerdict::admitted) return v;", "(void)v;",
     "l'index vectoriel n'applique plus la barrière : un objet imaginé devient rappelable", ["unit:vector_index", "g3:sc12"], False),
    ("M18", ATT, "gate_.admit(m, t) != platform::AdmitVerdict::admitted) {\n      return;", "false) {\n      return;",
     "l'attention suit une observation imaginée", ["unit:attention_p3", "g3:sc12"], False),
    ("M19", SIM, "s.provenance = idl::Provenance::imagined;\n    return out_.send(s, capture_ns, std::move(causes), 0, idl::Provenance::imagined, \"map\");",
     "s.provenance = idl::Provenance::observed;\n    return out_.send(s, capture_ns, std::move(causes), 0, idl::Provenance::observed, \"map\");",
     "la simulation étiquette ses scénarios « observés »", ["unit:simulation", "g3:sc12"], False),
    # --- SC-6 : gouverneur de charge (PRF-03, PRF-04)
    ("M20", GOV, "std::int32_t exit_permille = 700;", "std::int32_t exit_permille = 900;", "plus d'hystérésis (sortie = entrée) : le délestage bat", ["unit:governor", "g3:sc6"], False),
    ("M21", GOV, "      {{idl::LoadClass::consolidation, idl::LoadClass::consolidation}, 1, \"consolidation hors ligne\"},\n"
                 "      {{idl::LoadClass::simulation, idl::LoadClass::simulation}, 1, \"simulation spéculative\"},\n",
     "      {{idl::LoadClass::simulation, idl::LoadClass::simulation}, 1, \"simulation spéculative\"},\n"
     "      {{idl::LoadClass::consolidation, idl::LoadClass::consolidation}, 1, \"consolidation hors ligne\"},\n",
     "ordre de délestage de PRF-04 permuté (simulation avant consolidation)", ["unit:governor", "g3:sc6"], False),
    ("M22", GOV, "  return 1000;  // dont `essential` : jamais délestée", "  return (c == idl::LoadClass::essential && lv >= kMaxShedLevel) ? 500 : 1000;",
     "la classe essentielle (sécurité, temps réel, journal) peut être délestée au dernier cran", ["unit:governor", "g3:sc6"], False),
    ("M23", GOV, "const std::int64_t left = std::max<std::int64_t>(cfg_.demand_forget_ticks - age, 0);", "const std::int64_t left = cfg_.demand_forget_ticks;",
     "la demande d'une classe délestée n'est jamais oubliée : le délestage ne se lève plus", ["unit:governor", "g3:sc6"], False),
    ("M24", GOV, "if (++over_ >= cfg_.up_ticks) {\n        ++level_;", "if (++over_ >= cfg_.up_ticks) {\n        level_ = kMaxShedLevel;",
     "tout est délesté d'un coup au lieu d'un cran par tick", ["unit:governor", "g3:sc6"], False),
    ("M25", GOV, "if (now - r.last <= cfg_.stale_ms * executive::kMs) used += r.used;", "used += r.used;",
     "un module muet compte toujours dans la charge", ["unit:governor"], False),
    # --- SIM-03 : préemption et comptabilité de la simulation
    ("M26", RUN, "const std::int64_t q = std::min({quantum_, max_units_now - r.units, left_budget});", "const std::int64_t q = std::min({max_units_now - r.units, left_budget});",
     "plus de quantum : l'ordre d'arrêt n'est vu qu'à la fin du pas", ["unit:simulation", "g3:sim03"], False),
    ("M27", RUN, "if (t.cancel.load(std::memory_order_acquire)) return finish(r, idl::SimOutcome::preempted);", "",
     "l'ordre d'arrêt est ignoré", ["unit:simulation", "g3:sim03"], False),
    ("M28", RUN, "      t.used_units += used;\n", "", "la consommation n'est plus comptabilisée contre le budget", ["unit:simulation", "g3:sim03"], False),
    # --- MON-10, SOI-03, PER-07
    ("M29", TMP, "if (!(r.nis <= gate)) return r;", "if (!(r.nis <= 1e300)) return r;", "le filtre temporel accepte les mesures aberrantes", ["unit:temporal"], False),
    ("M30", TMP, "propagate_with(s, F, process_noise_cv(accel_sd, dt));", "propagate_with(s, F, process_noise_cv(accel_sd * 0.01, dt));",
     "bruit de processus quasi nul : prédictions trop sûres d'elles", ["unit:temporal"], False),
    ("M31", KNW, "return c.last_observed_ns >= now || now - c.last_observed_ns <= cfg_.absence_max_age_ms * 1'000'000;", "return true;",
     "une absence est affirmée même sur une zone regardée il y a longtemps", ["unit:knowledge"], False),
    ("M32", KNW, "know_detail::clamp_pm(decay ? know_detail::decay_permille(conf, s.age_ns, half_life_ms(e.label) * 1'000'000) : conf)", "know_detail::clamp_pm(conf)",
     "la confiance ne décroît plus avec l'âge de l'indice", ["unit:knowledge"], False),
    ("M33", KNW, "if (need_cov && cov < cfg_.know_coverage_permille) {", "if (need_cov && cov < 0) {", "« je sais » sans couverture suffisante de la zone", ["unit:knowledge"], False),
    ("M34", AUD, "const double az = (static_cast<double>(best) + frac) * (dm::kTwoPi / static_cast<double>(kAz)) - dm::kPi;",
     "const double az = -((static_cast<double>(best) + frac) * (dm::kTwoPi / static_cast<double>(kAz)) - dm::kPi);", "direction du son en miroir", ["unit:audio", "g3:per07"], False),
    ("M35", AUD, "const double sd = std::clamp(70.0 / std::max(coh, 0.15) + (rival ? 900.0 : 0.0), 70.0, 1500.0);", "const double sd = 70.0;",
     "incertitude de direction toujours annoncée faible (même quand le son replie)", ["unit:audio", "g3:per07"], False),
    ("M36", AUD, "if (analyse && !active_ && !ev_.on) learn_reference(ft);", "if (analyse) learn_reference(ft);",
     "la référence « bruit habituel » apprend aussi pendant un événement (vu par les tests unitaires seulement : la porte ne mesure pas l'habituation)", ["unit:audio"], False),
    # --- ADR-0011 : pas de libm dans les valeurs publiées
    ("M37", G3S, "platform::detmath::det_atan2(", "std::atan2(", "un atan2 de la libm dans un en-tête publié", ["lint"], False),
    # --- témoins : ne changent rien, doivent SURVIVRE
    ("N01", GOV, "std::int64_t republish_ms = 1000;", "std::int64_t republish_ms = 1000;  // témoin neutre", "témoin neutre (gouverneur)", ["unit:governor", "g3:sc6"], True),
    # Témoin neutre pour l'affect : la même valeur écrite autrement.
    ("N02", MOD, "kRiskMin = 1000", "kRiskMin = (500 + 500)", "témoin neutre (affect : même valeur écrite autrement)",
     ["unit:affect", "unit:attention_p3", "g3:aff06"], True),
]


UNIT_TIMEOUT_S = 60  # toute la suite de P3 dure ≈ 6 s, une famille < 3 s (mesuré sur cette machine, -O2) ; au-delà, le mutant empêche un test de terminer
G3_TIMEOUT_S = 60    # le groupe le plus long de la porte dure ≈ 4 s (per07)


def summarize_unit(rc: int, out: str) -> str:
    fails = [l.strip() for l in out.splitlines() if l.startswith("[FAIL]")]
    checks = [l.strip() for l in out.splitlines() if "FAILED" in l]
    if rc == TIMEOUT_RC:
        what = f" après {len(checks)} vérification(s) en échec" if checks else ""
        return f"dépassement du délai ({UNIT_TIMEOUT_S} s){what} : le mutant empêche un test de terminer"
    if rc == 0:
        return "tous les tests passent"
    return f"{len(fails)} test(s) en échec : " + "; ".join(f[7:].strip() for f in fails[:3])


def include_rel(path: str) -> str:
    m = re.search(r"/include/(acai/.*)$", path)
    if not m:
        raise SystemExit(f"chemin sans /include/acai/ : {path}")
    return m.group(1)


TIMEOUT_RC = 124


def sh(cmd, cwd=ROOT, timeout=900, env=None):
    """Retourne (code, sortie, secondes). Un dépassement de délai rend TIMEOUT_RC : pour un détecteur, un mutant qui empêche un test de
    terminer est un mutant tué (convention de la mutation), et la sortie partielle est conservée pour le résumé."""
    t0 = time.time()
    try:
        p = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, timeout=timeout, env=env)
        return p.returncode, p.stdout + p.stderr, time.time() - t0
    except subprocess.TimeoutExpired as e:
        def txt(x):
            return x.decode("utf-8", "replace") if isinstance(x, bytes) else (x or "")
        return TIMEOUT_RC, txt(e.stdout) + txt(e.stderr), time.time() - t0


def compile_exe(mutdir: Path, sources, exe: Path, extra=None, mutated_rel=None):
    dep = exe.with_suffix(".d")
    cmd = [CXX, *FLAGS, "-MD", "-MF", str(dep), "-I", str(mutdir)] + [x for d in INC for x in ("-I", d)] + (extra or []) + sources + ["-o", str(exe)]
    rc, out, dt = sh(cmd)
    if rc != 0:
        return False, out[-600:], dt
    # preuve que le mutant a bien été compilé, et non l'original
    if mutated_rel is not None:
        deps = dep.read_text()
        if str(mutdir / mutated_rel) not in deps:
            return False, "le fichier muté n'apparaît pas dans les dépendances", dt
        orig = re.escape(mutated_rel)
        for line in deps.replace("\\\n", " ").split():
            if line.endswith(mutated_rel) and not line.startswith(str(mutdir)):
                return False, f"l'original est inclus à la place du mutant : {line}", dt
    return True, "", dt


def run_detector(det: str, mutdir: Path, work: Path, mutated_rel: str, src_copy: Path | None):
    """Retourne (detecte: bool|None, resume, secondes). None = erreur du montage (compilation)."""
    if det.startswith("unit:"):
        fam = det[5:]
        exe = work / f"unit_{fam}"
        extra = [f'-DACAI_SOURCE_DIR="{ROOT}"'] if fam == "detmath" else []
        ok, msg, dt = compile_exe(mutdir, ["tests/test_main.cpp", f"tests/p3/test_{fam}.cpp"], exe, extra, mutated_rel)
        if not ok:
            return None, "COMPILATION : " + msg, dt
        rc, out, dt2 = sh([str(exe)], timeout=UNIT_TIMEOUT_S)
        return rc != 0, summarize_unit(rc, out), dt + dt2
    if det.startswith("g3:"):
        grp = det[3:]
        exe = work / "g3"
        if not exe.exists():
            ok, msg, dt = compile_exe(mutdir, ["tools/acai_g3.cpp"], exe, None, mutated_rel)
            if not ok:
                return None, "COMPILATION : " + msg, dt
        rc, out, dt2 = sh([str(exe), "--only", grp, "--check", "--out", str(work / f"g3out_{grp}")], timeout=G3_TIMEOUT_S)
        fails = [l.strip()[:150] for l in out.splitlines() if "[ECHEC]" in l][:2]
        if rc == TIMEOUT_RC:
            return True, f"dépassement du délai ({G3_TIMEOUT_S} s) : le mutant empêche la porte de terminer" + ("; " + "; ".join(fails) if fails else ""), dt2
        return rc != 0, ("; ".join(fails) if rc != 0 else "toutes les vérifications passent"), dt2
    if det == "lint":
        exe = work / "lint_detmath"
        ok, msg, dt = compile_exe(mutdir, ["tests/test_main.cpp", "tests/p3/test_detmath.cpp"], exe, [f'-DACAI_SOURCE_DIR="{src_copy}"'], None)
        if not ok:
            return None, "COMPILATION : " + msg, dt
        rc, out, dt2 = sh([str(exe)], timeout=UNIT_TIMEOUT_S)
        return rc != 0, summarize_unit(rc, out), dt + dt2
    raise SystemExit(f"détecteur inconnu : {det}")


def run_mutant(m, keep: bool, first: bool = False):
    mid, rel, old, new, desc, dets, neutral = m
    src = (ROOT / rel).read_text(encoding="utf-8")
    work = Path(tempfile.mkdtemp(prefix=f"mut_{mid}_", dir=os.environ.get("ACAI_MUT_TMP")))
    try:
        mutdir = work / "inc"
        dst = mutdir / include_rel(rel)
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_text(src.replace(old, new), encoding="utf-8")
        src_copy = None
        if "lint" in dets:  # copie des sources que le contrôle lit, avec le fichier muté
            src_copy = work / "tree"
            for d in SCAN_DIRS:
                shutil.copytree(ROOT / d, src_copy / d, ignore=shutil.ignore_patterns("build", "*.o"))
            (src_copy / rel).write_text(src.replace(old, new), encoding="utf-8")
        results, detected_by, error = [], [], False
        for det in dets:
            r, summary, dt = run_detector(det, mutdir, work, include_rel(rel), src_copy)
            if r is None:
                error = True
            elif r:
                detected_by.append(det)
            results.append({"detecteur": det, "detecte": r, "resume": summary, "secondes": round(dt, 1)})
            if first and r:
                break
        return {"id": mid, "fichier": rel, "description": desc, "neutre": neutral, "detecte_par": detected_by, "erreur": error, "details": results}
    finally:
        if not keep:
            shutil.rmtree(work, ignore_errors=True)


def check_patterns(mutants) -> int:
    bad = 0
    for mid, rel, old, new, desc, dets, neutral in mutants:
        n = (ROOT / rel).read_text(encoding="utf-8").count(old)
        if n != 1:
            print(f"[{mid}] motif trouvé {n} fois (attendu 1) dans {rel}")
            bad += 1
        if old == new:
            print(f"[{mid}] mutation vide")
            bad += 1
    print("motifs : OK" if not bad else f"motifs : {bad} problème(s)")
    return bad


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", default="", help="identifiants séparés par des virgules (M01,N01…)")
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--json", default="", help="écrit le détail dans ce fichier")
    ap.add_argument("--check-patterns", action="store_true", help="vérifie seulement que chaque motif existe exactement une fois")
    ap.add_argument("--keep", action="store_true", help="garde les répertoires de travail")
    ap.add_argument("--first", action="store_true", help="s'arrête au premier détecteur qui voit le mutant (plus rapide, matrice incomplète)")
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()
    sel = [x for x in args.only.split(",") if x]
    mutants = [m for m in MUTANTS if not sel or m[0] in sel]
    if args.list:
        for m in mutants:
            print(f"{m[0]}  {m[4]}  -> {', '.join(m[5])}{'  (témoin)' if m[6] else ''}")
        return 0
    if check_patterns(mutants):
        return 1
    if args.check_patterns:
        return 0
    results = []
    t0 = time.time()
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(args.jobs, 1)) as ex:
        futs = {ex.submit(run_mutant, m, args.keep, args.first): m for m in mutants}
        for f in concurrent.futures.as_completed(futs):
            r = f.result()
            results.append(r)
            if r["erreur"]:
                tag = "ERREUR"
            elif r["neutre"]:
                tag = "TÉMOIN OK (survit)" if not r["detecte_par"] else "TÉMOIN DÉTECTÉ !!"
            else:
                tag = "DÉTECTÉ" if r["detecte_par"] else "SURVIT !!"
            print(f"[{r['id']}] {tag:<20} {r['description']}  -> {', '.join(r['detecte_par']) or '-'}", flush=True)
    results.sort(key=lambda r: r["id"])
    real = [r for r in results if not r["neutre"]]
    survivors = [r for r in real if not r["detecte_par"] and not r["erreur"]]
    errors = [r for r in results if r["erreur"]]
    bad_neutral = [r for r in results if r["neutre"] and r["detecte_par"]]
    print(f"\n{len(real)} mutant(s) réel(s) : {len(real) - len(survivors) - len([r for r in real if r['erreur']])} détecté(s), {len(survivors)} survivant(s), "
          f"{len(errors)} erreur(s) de montage ; témoins : {len([r for r in results if r['neutre']]) - len(bad_neutral)} sain(s), {len(bad_neutral)} détecté(s) à tort "
          f"({time.time() - t0:.0f} s)")
    if args.json:
        Path(args.json).write_text(json.dumps(results, ensure_ascii=False, indent=2), encoding="utf-8")
    return 1 if (survivors or errors or bad_neutral) else 0


if __name__ == "__main__":
    sys.exit(main())
