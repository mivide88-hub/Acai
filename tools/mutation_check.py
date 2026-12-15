#!/usr/bin/env python3
"""Contrôle par mutation : introduit volontairement un défaut de sécurité dans une COPIE du firmware et vérifie
que la suite de tests le détecte. Un mutant « survivant » révèle un test trop faible ou une exigence non couverte.

Usage : python3 tools/mutation_check.py [motif | a-b]   (motif : mutants dont la description le contient ; a-b : numéros a à b)
Sortie : une ligne par mutant (TUE / SURVIVANT / INVALIDE) et un bilan ; code 1 s'il reste un survivant."""
import os
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
SRC = "robot/safety-firmware/src/"
TESTS = ["test_crc_hmac", "test_link", "test_params", "test_filter", "test_supervisor", "test_blackbox", "test_fuzz"]

# (fichier, texte exact, remplacement, description)
M = [
    ("sv_supervisor.c", "cond[SV_F_LOCO_SILENT] = al > p->loco_timeout_us;", "cond[SV_F_LOCO_SILENT] = al > 2u * p->loco_timeout_us;", "SEC-04 : délai de silence locomotion doublé"),
    ("sv_supervisor.c", "cond[SV_F_COG_SOFT] = ac > p->cog_soft_us;", "cond[SV_F_COG_SOFT] = ac > p->cog_hard_us;", "SEC-04 : RESTREINT déclenché au seuil des 5 s"),
    ("sv_supervisor.c", "(int32_t)(h.counter - s->cog_ctr) <= 0", "(int32_t)(h.counter - s->cog_ctr) < -1000000", "SEC-04 : compteur cognitif figé accepté comme battement"),
    ("sv_supervisor.c", "if (s->seq_cmd_ok && !seq_newer(f->seq, s->seq_cmd)) {", "if (0) {", "SEC-04 : trame rejouée acceptée comme battement"),
    ("sv_supervisor.c", "if (t > (unsigned)s->state) {", "if (t != (unsigned)s->state) {", "SEC-03 : l'hôte peut relâcher l'état"),
    ("sv_supervisor.c", "target = s->host_req; cause = SV_CAUSE_HOST;", "cause = SV_CAUSE_HOST;", "SEC-03 : demande d'escalade de l'hôte ignorée"),
    ("sv_supervisor.c", "transition(s, SV_STATE_CONTROLLED_STOP, now, SV_CAUSE_ACK);", "transition(s, SV_STATE_NOMINAL, now, SV_CAUSE_ACK);", "SEC-03 : sortie de l'arrêt de protection directement en NOMINAL"),
    ("sv_supervisor.c", "age_us(now, s->ack_t0_us) >= p->ack_hold_us", "age_us(now, s->ack_t0_us) >= p->ack_hold_us / 100u", "SEC-03 : maintien de l'acquittement quasi supprimé"),
    ("sv_supervisor.c", "        if (ack) s->ack_t0_us = now;\n        else if (age_us(now, s->ack_t0_us) >= p->ack_min_release_us) s->ack_phase = ACK_ARMED;",
     "        if (age_us(now, s->ack_t0_us) >= p->ack_min_release_us) s->ack_phase = ACK_ARMED;", "SEC-03 : bouton d'acquittement coincé accepté"),
    ("sv_supervisor.c", "s->latched |= live & prot_mask;", "s->latched |= 0u;", "SEC-03 : défauts « arrêt de protection » non verrouillés"),
    ("sv_supervisor.c", "age_us(now, s->ok_since_us) < p->recover_stable_us", "age_us(now, s->ok_since_us) < p->recover_stable_us / 10u", "SEC-03 : durée de stabilité avant remontée divisée par 10"),
    ("sv_supervisor.c", "cond[SV_F_ESTOP] = estop && !test_window;", "cond[SV_F_ESTOP] = estop && !test_window && s->tick > 1000000u;", "SEC-05 : arrêt d'urgence ignoré par le firmware"),
    ("sv_supervisor.c", "const bool credited = s->estop_armed && s->power_allow;", "const bool credited = s->estop_armed;", "SEC-05 : épreuve créditée alors que le firmware a coupé lui-même"),
    ("sv_supervisor.c", "p->require_estop_proof && !s->estop_proof_ok", "0 && !s->estop_proof_ok", "SEC-05 : NOMINAL sans épreuve de l'arrêt d'urgence"),
    ("sv_supervisor.c", "if (cond[k] && s->acc_us[k] >= p->fault_debounce_us[k]) live |= 1u << k;", "if (cond[k] && s->acc_us[k] >= 10u * p->fault_debounce_us[k]) live |= 1u << k;", "SEC-08 : antirebond ×10 (détection trop lente)"),
    ("sv_supervisor.c", "age_us(now, s->cs_enter_us) > p->cs_timeout_us", "age_us(now, s->cs_enter_us) > 4u * p->cs_timeout_us", "SEC-04 : délai d'immobilisation ×4"),
    ("sv_filter.c", "if (!isfinite(x->sp) || !isfinite(x->vel_cap) || !isfinite(x->eff_cap)) return SV_REJ_NAN;", "if (0) return SV_REJ_NAN;", "SEC-02 : valeurs non finies acceptées"),
    ("sv_filter.c", "if (ptot > pmax) {", "if (ptot > pmax * 2.0f) {", "SEC-02 : budget de puissance doublé"),
    ("sv_filter.c", "* p->state_eff_scale[st] * d_temp * d_volt;", "* p->state_eff_scale[st] * (d_temp * 0.0f + 1.0f) * d_volt;", "SEC-02 : déclassement en température supprimé"),
    ("sv_filter.c", "* p->state_eff_scale[st] * d_temp * d_volt;", "* p->state_eff_scale[st] * d_temp * (d_volt * 0.0f + 1.0f);", "SEC-02 : déclassement en sous-tension supprimé"),
    ("sv_filter.c", "if ((at_hi && sp > 0.0f) || (at_lo && sp < 0.0f)) sp = 0.0f;", "if (0) sp = 0.0f;", "SEC-02 : poussée dans la butée tolérée (vitesse)"),
    ("sv_filter.c", "x->sp = clampf(clampf(x->sp, l.pos_lo, l.pos_hi), ref - step, ref + step);", "x->sp = clampf(clampf(x->sp, l.pos_lo, l.pos_hi), ref - step * 1e9f, ref + step * 1e9f);", "SEC-02 : limitation de variation de consigne supprimée"),
    ("sv_filter.c", "if (lvl > l.level_max) lvl = l.level_max;", "if (0) lvl = l.level_max;", "SEC-02 : niveaux de recrutement non bornés par l'état"),
    ("sv_link.c", "if (sv_crc32(h + 2, 6u + len) != get_u32(h + SV_LINK_HEADER + len)) {", "if (0) {", "CYB-02 : CRC non vérifié"),
    ("sv_link.c", "if (h[2] != SV_LINK_VERSION || len > SV_LINK_MAX_PAYLOAD) {", "if (len > SV_LINK_MAX_PAYLOAD) {", "CYB-02 : version de protocole non vérifiée"),
    ("sv_params.c", "if (!sv_ct_equal(mac, blob + len - SV_PARAMS_MAC_LEN, SV_PARAMS_MAC_LEN)) {", "if (0) {", "SEC-07 : sceau des paramètres non vérifié"),
    ("sv_params.c", "<= SV_REQ_PROTECTIVE_LATENCY_US,", "<= 10u * SV_REQ_PROTECTIVE_LATENCY_US,", "SEC-08 : borne de 20 ms du validateur relâchée"),
    ("sv_params.c", "p->loco_timeout_us <= SV_REQ_LOCO_TIMEOUT_US_MAX,", "p->loco_timeout_us <= 10u * SV_REQ_LOCO_TIMEOUT_US_MAX,", "SEC-04 : borne de 50 ms du validateur relâchée"),
    ("sv_blackbox.c", "bb->slot = (uint8_t)(bb->last_valid_slot == 0 ? 1 : 0);", "bb->slot = 0;", "SEC-10 : la sauvegarde valide peut être écrasée"),
    ("sv_blackbox.c", "bb->trig_n > SV_BB_PRE_N ? bb->trig_n - SV_BB_PRE_N : 0u", "bb->trig_n > SV_BB_PRE_N / 2 ? bb->trig_n - SV_BB_PRE_N / 2 : 0u", "SEC-10 : 30 s conservées au lieu de 60 s"),
]


def build_and_run(workdir):
    """Retourne ('ok', '') si tout passe, ('tue', test) si un test échoue, ('invalide', msg) si la construction échoue."""
    r = subprocess.run(["make", "SAN=", "build/params_bench.bin"] + ["build/" + t for t in TESTS],
                       cwd=workdir, capture_output=True, text=True)
    if r.returncode != 0:
        return "invalide", (r.stderr or r.stdout)[-400:]
    for t in TESTS:
        try:
            p = subprocess.run(["./build/" + t], cwd=workdir, capture_output=True, text=True, timeout=180)
        except subprocess.TimeoutExpired:
            return "tue", t + " (délai dépassé)"
        if p.returncode != 0:
            return "tue", t
    return "ok", ""


def main():
    arg = sys.argv[1] if len(sys.argv) > 1 else ""
    lo, hi, pattern = 1, len(M), ""
    if arg and "-" in arg and arg.replace("-", "").isdigit():
        lo, hi = (int(x) for x in arg.split("-"))
    else:
        pattern = arg
    tmp = tempfile.mkdtemp(prefix="sv-mut-")
    work = os.path.join(tmp, "w")
    os.makedirs(work)
    for item in ("robot", "tests", "tools", "Makefile"):
        src = os.path.join(ROOT, item)
        dst = os.path.join(work, item)
        shutil.copytree(src, dst) if os.path.isdir(src) else shutil.copy(src, dst)
    os.makedirs(os.path.join(work, "build"))
    for f in ("params_bench.json", "test.key", "params_bench.bin"):
        if os.path.exists(os.path.join(ROOT, "build", f)):
            shutil.copy2(os.path.join(ROOT, "build", f), os.path.join(work, "build", f))
    t0 = time.time()
    status, info = build_and_run(work)
    if status != "ok":
        print("Base de référence en échec (%s %s) : abandon." % (status, info))
        return 2
    print("Base de référence (sans mutation) : tous les tests passent.  [%d mutants]" % len(M))
    killed = survived = invalid = 0
    for n, (fname, old, new, desc) in enumerate(M, 1):
        if (pattern and pattern not in desc) or not (lo <= n <= hi):
            continue
        path = os.path.join(work, SRC, fname)
        original = open(path, encoding="utf-8").read()
        if old not in original:
            print("%2d. INVALIDE (motif introuvable)  %s" % (n, desc))
            invalid += 1
            continue
        open(path, "w", encoding="utf-8").write(original.replace(old, new, 1))
        status, info = build_and_run(work)
        open(path, "w", encoding="utf-8").write(original)
        if status == "tue":
            killed += 1
            print("%2d. TUE        %-70s <- %s" % (n, desc, info))
        elif status == "ok":
            survived += 1
            print("%2d. SURVIVANT  %s" % (n, desc))
        else:
            invalid += 1
            print("%2d. INVALIDE   %s\n      %s" % (n, desc, info.strip().splitlines()[-1] if info.strip() else ""))
        sys.stdout.flush()
    shutil.rmtree(tmp, ignore_errors=True)
    print("Bilan : %d mutants tués, %d survivants, %d invalides  (%.0f s)" % (killed, survived, invalid, time.time() - t0))
    return 1 if survived or invalid else 0


if __name__ == "__main__":
    sys.exit(main())
