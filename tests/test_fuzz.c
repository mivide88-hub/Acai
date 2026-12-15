/* Tests de propriétés et de fuzzing : SC-10 (>= 1 million de commandes adverses, aucun franchissement de
 * l'enveloppe), marche aléatoire de la machine à états (invariants SEC-03/04/05/07), fuzz de la liaison (CYB-02).
 * Graine fixe : tout échec est reproductible. Tailles réglables : SV_FUZZ_CMDS, SV_FUZZ_STEPS, SV_FUZZ_FRAMES. */
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include "tiny.h"
#include "common.h"
#include "sv/sv_supervisor.h"

static sv_params_t P;

static uint64_t rng_s = 88172645463325252ull;
static uint64_t rnd(void) { rng_s ^= rng_s >> 12; rng_s ^= rng_s << 25; rng_s ^= rng_s >> 27; return rng_s * 2685821657736338717ull; }
static unsigned rndu(unsigned n) { return (unsigned)(rnd() % n); }
static float rndf(void) { return (float)(rnd() >> 40) / 16777216.0f; }          /* [0,1) */
static unsigned long env_ul(const char *name, unsigned long def)
{
    const char *v = getenv(name);
    return v ? strtoul(v, NULL, 10) : def;
}

static float special(void)
{
    static const float t[] = {0.0f, -0.0f, 1.0f, -1.0f, 1e-30f, -1e-30f, FLT_MIN, -FLT_MIN, FLT_MAX, -FLT_MAX,
                              (float)INFINITY, (float)-INFINITY, (float)NAN, 1e30f, -1e30f, 65535.0f, 1e-7f};
    return t[rndu(sizeof t / sizeof t[0])];
}
/* Valeur adverse autour d'une limite lim : uniforme, spéciale, sur la limite, juste au-delà, extrême. */
static float pick(float lim)
{
    switch (rndu(10)) {
    case 0: case 1: case 2: return (rndf() * 4.0f - 2.0f) * lim;
    case 3: case 4: return special();
    case 5: return lim;
    case 6: return -lim;
    case 7: return nextafterf(lim, 1e30f);
    case 8: return nextafterf(-lim, -1e30f);
    default: return (rndf() * 2.0f - 1.0f) * 1e6f;
    }
}

static float mid(const sv_params_t *p, unsigned j) { return 0.5f * (p->joint_pos_min[j] + p->joint_pos_max[j]); }

static unsigned long g_fail_details;
#define VIOLATION(...) do { g_fail++; if (g_fail_details++ < 12) { fprintf(stderr, "  VIOLATION %s:%d: ", __FILE__, __LINE__); fprintf(stderr, __VA_ARGS__); fputc('\n', stderr); } } while (0)

/* Enveloppe de sécurité, bornes volontairement larges et indépendantes de l'implémentation du filtre :
 * jamais au-delà de (maximum configuré x facteur d'état), butées utiles, niveaux, budget de puissance. */
static void check_envelope(const sv_params_t *p, sv_state_t st, const sv_cmd_t *c, unsigned long it)
{
    float ptot = 0.0f;
    if (c->n != p->n_joints) { VIOLATION("n=%u iter=%lu", c->n, it); return; }
    for (unsigned j = 0; j < c->n; j++) {
        const sv_jcmd_t *x = &c->j[j];
        const float vmax = p->joint_vel_max[j] * p->state_vel_scale[st];
        const float emax = p->joint_eff_max[j] * p->state_eff_scale[st];
        const float lo = p->joint_pos_min[j] + p->joint_margin[j], hi = p->joint_pos_max[j] - p->joint_margin[j];
        const bool neutral = x->vel_cap == 0.0f && x->eff_cap == 0.0f;
        float pw = 0.0f;
        if (!isfinite(x->sp) || !isfinite(x->vel_cap) || !isfinite(x->eff_cap)) { VIOLATION("non fini j=%u iter=%lu", j, it); continue; }
        if (x->vel_cap < 0.0f || x->vel_cap > vmax * 1.00001f + 1e-6f) VIOLATION("vel_cap=%g > %g j=%u st=%d iter=%lu", (double)x->vel_cap, (double)vmax, j, (int)st, it);
        if (x->eff_cap < 0.0f || x->eff_cap > emax * 1.00001f + 1e-6f) VIOLATION("eff_cap=%g > %g j=%u st=%d iter=%lu", (double)x->eff_cap, (double)emax, j, (int)st, it);
        switch (x->mode) {
        case SV_ACT_POSITION:
            if (!neutral && (x->sp < lo - 1e-5f || x->sp > hi + 1e-5f)) VIOLATION("pos sp=%g hors [%g,%g] j=%u iter=%lu", (double)x->sp, (double)lo, (double)hi, j, it);
            pw = x->eff_cap * x->vel_cap;
            break;
        case SV_ACT_VELOCITY:
            if (fabsf(x->sp) > vmax * 1.00001f + 1e-6f) VIOLATION("vel sp=%g > %g j=%u iter=%lu", (double)x->sp, (double)vmax, j, it);
            pw = x->eff_cap * fmaxf(fabsf(x->sp), x->vel_cap);
            break;
        case SV_ACT_EFFORT:
            if (fabsf(x->sp) > emax * 1.00001f + 1e-6f) VIOLATION("eff sp=%g > %g j=%u iter=%lu", (double)x->sp, (double)emax, j, it);
            pw = fmaxf(fabsf(x->sp), x->eff_cap) * x->vel_cap;
            break;
        default:
            if (x->level > (unsigned)((float)p->joint_level_max[j] * p->state_level_scale[st])) VIOLATION("level=%u j=%u st=%d iter=%lu", x->level, j, (int)st, it);
            pw = x->eff_cap * x->vel_cap;
            break;
        }
        ptot += pw;
    }
    if (ptot > p->state_power_max_w[st] * 1.0001f + 1e-3f) VIOLATION("puissance %g > %g st=%d iter=%lu", (double)ptot, (double)p->state_power_max_w[st], (int)st, it);
}

/* ---------------------------------------------------------------- SC-10 ---------------------------------- */
static void sc10_adversarial_commands_never_cross_the_envelope(void)
{
    const unsigned long N = env_ul("SV_FUZZ_CMDS", 1000000ul);
    sv_params_t pf = P, ref;
    sv_filter_t f;
    sv_meas_t m;
    sv_cmd_t in, out;
    uint64_t now = 1000000u;
    unsigned long verdicts[3] = {0, 0, 0}, per_state[4] = {0, 0, 0, 0}, per_mode[4] = {0, 0, 0, 0};
    /* modes mixtes pour exercer tous les chemins du filtre */
    for (unsigned j = 4; j < 6; j++) pf.joint_type[j] = SV_ACT_VELOCITY;
    for (unsigned j = 6; j < 8; j++) pf.joint_type[j] = SV_ACT_EFFORT;
    for (unsigned j = 8; j < 10; j++) { pf.joint_type[j] = SV_ACT_LEVELS; pf.joint_level_max[j] = 12; pf.joint_level_rate[j] = 50.0f; }
    memcpy(&ref, &pf, sizeof pf);
    sv_filter_init(&f);
    for (unsigned long it = 0; it < N; it++) {
        sv_state_t st = (sv_state_t)rndu(4);
        sv_filter_result_t r;
        now += rndu(3) == 0 ? 0u : (uint64_t)rndu(40000);
        if (rndu(500) == 0) sv_filter_reset(&f);
        memset(&m, 0, sizeof m);
        for (unsigned j = 0; j < SV_MAX_JOINTS; j++) {
            m.pos[j] = rndu(4) == 0 ? special() : pick(pf.joint_pos_max[j]);
            m.vel[j] = pick(6.0f); m.cur[j] = pick(25.0f);
            m.temp[j] = rndu(3) == 0 ? special() : 30.0f + pick(60.0f);
            m.joint_valid[j] = rndu(10) != 0;
        }
        m.vbus = rndu(4) == 0 ? special() : 24.0f + pick(10.0f);
        m.vbus_valid = rndu(20) != 0;
        memset(&in, 0, sizeof in);
        in.n = rndu(40) == 0 ? (uint8_t)rndu(20) : (uint8_t)pf.n_joints;
        in.validity_ms = rndu(30) == 0 ? (uint16_t)rndu(200) : 20;
        in.cycle = (uint32_t)it;
        for (unsigned j = 0; j < SV_MAX_JOINTS; j++) {
            sv_jcmd_t *x = &in.j[j];
            x->mode = rndu(40) == 0 ? (uint8_t)rndu(6) : pf.joint_type[j];
            switch (x->mode) {
            case SV_ACT_VELOCITY: x->sp = pick(pf.joint_vel_max[j]); break;
            case SV_ACT_EFFORT: x->sp = pick(pf.joint_eff_max[j]); break;
            case SV_ACT_LEVELS: x->sp = special(); break;
            default: x->sp = rndu(5) == 0 ? special() : mid(&pf, j) + pick(pf.joint_pos_max[j] - pf.joint_pos_min[j]); break;
            }
            x->vel_cap = pick(pf.joint_vel_max[j]);
            x->eff_cap = pick(pf.joint_eff_max[j]);
            x->level = rndu(3) == 0 ? (uint16_t)rndu(65536) : (uint16_t)rndu(14);
        }
        if (rndu(20) == 0 && st != SV_STATE_PROTECTIVE_STOP) {     /* commande bénigne : doit passer INCHANGÉE */
            sv_cmd_t keep;
            sv_filter_reset(&f);
            memset(&m, 0, sizeof m);
            for (unsigned j = 0; j < SV_MAX_JOINTS; j++) { m.pos[j] = mid(&pf, j); m.temp[j] = 30.0f; m.cur[j] = 1.0f; m.joint_valid[j] = true; }
            m.vbus = 24.0f; m.vbus_valid = true;
            memset(&in, 0, sizeof in);
            in.n = (uint8_t)pf.n_joints; in.validity_ms = 20;
            for (unsigned j = 0; j < pf.n_joints; j++) {
                in.j[j].mode = pf.joint_type[j]; in.j[j].vel_cap = 0.5f; in.j[j].eff_cap = 0.5f;
                in.j[j].sp = pf.joint_type[j] == SV_ACT_POSITION ? mid(&pf, j) : (pf.joint_type[j] == SV_ACT_LEVELS ? 0.0f : 0.1f);
                in.j[j].level = pf.joint_type[j] == SV_ACT_LEVELS ? 1 : 0;
            }
            keep = in;
            r = sv_filter_apply(&f, &pf, st, &m, &in, now, &out);
            if (r.verdict != SV_VERDICT_PASS) VIOLATION("commande benigne non passee (verdict %d, st %d) iter=%lu", (int)r.verdict, (int)st, it);
            for (unsigned j = 0; j < pf.n_joints; j++)
                if (out.j[j].sp != keep.j[j].sp || out.j[j].vel_cap != keep.j[j].vel_cap || out.j[j].eff_cap != keep.j[j].eff_cap || out.j[j].level != keep.j[j].level)
                    VIOLATION("commande benigne modifiee j=%u iter=%lu", j, it);
            verdicts[r.verdict]++; per_state[st]++;
            continue;
        }
        r = sv_filter_apply(&f, &pf, st, &m, &in, now, &out);
        verdicts[r.verdict]++; per_state[st]++; per_mode[in.j[0].mode & 3]++;
        check_envelope(&pf, st, &out, it);
        if (st == SV_STATE_PROTECTIVE_STOP && r.verdict != SV_VERDICT_REJECTED) VIOLATION("commande acceptee en arret de protection iter=%lu", it);
        if (g_fail_details > 12) break;
    }
    printf("   SC-10 : %lu commandes adverses (passees %lu, saturees %lu, rejetees %lu), etats %lu/%lu/%lu/%lu\n", N,
           verdicts[0], verdicts[1], verdicts[2], per_state[0], per_state[1], per_state[2], per_state[3]);
    CHECK(memcmp(&ref, &pf, sizeof pf) == 0);                      /* SEC-07 : le filtre ne modifie jamais les paramètres */
    CHECK(verdicts[SV_VERDICT_PASS] > 1000 && verdicts[SV_VERDICT_CLAMPED] > 1000 && verdicts[SV_VERDICT_REJECTED] > 1000);   /* couverture */
    (void)per_mode;
}

/* ------------------------------------------- marche aléatoire de la machine à états --------------------- */
typedef struct {
    sv_t sv;
    sv_params_t p;
    sv_inputs_t in;
    sv_outputs_t out;
    uint64_t now;
    unsigned long ms;
    uint16_t seq_cmd, seq_cog, seq_misc, ref_seq;
    bool ref_seq_ok;
    uint32_t cog_ctr, cyc;
    bool allow_prev, welded, hw_prev;
    uint64_t estop_t0;
    /* épisodes en cours (durées restantes en ms) */
    unsigned ep_estop, ep_meas, ep_meas_kind, ep_loco_off, ep_cog_off, ep_ack_down;
    bool estop_two;
    /* modèle de référence pour les invariants */
    sv_state_t prev;
    bool ack_down, estop_armed_ep;
    uint64_t ack_down_since_us, ack_up_since_us, ack_up_before_press_us, last_fresh_cmd_us, last_recover_us;
    bool calm;
    /* couverture */
    unsigned long in_state[4], relax_p_cs, relax_cs_r, relax_r_n, esc_count;
} W;

static void w_cmd(W *w)
{
    sv_cmd_t c;
    uint8_t pl[SV_LINK_MAX_PAYLOAD];
    sv_frame_t f;
    unsigned kind = rndu(100);
    uint16_t seq;
    memset(&c, 0, sizeof c);
    c.n = (uint8_t)w->p.n_joints; c.validity_ms = 20; c.cycle = w->cyc++;
    for (unsigned j = 0; j < w->p.n_joints; j++) {
        c.j[j].mode = w->p.joint_type[j];
        c.j[j].sp = mid(&w->p, j) + (rndf() - 0.5f) * 0.1f;
        c.j[j].vel_cap = rndf() * 8.0f; c.j[j].eff_cap = rndf() * 15.0f;
    }
    if (kind < 3) c.j[rndu(12)].sp = (float)NAN;
    else if (kind < 5) c.j[rndu(12)].mode = SV_ACT_EFFORT;
    else if (kind < 7) c.n = (uint8_t)rndu(14);
    else if (kind < 10) c.j[rndu(12)].eff_cap = 1e9f;
    kind = rndu(100);
    seq = (uint16_t)(w->seq_cmd + 1u);
    if (kind < 5) seq = w->seq_cmd;                       /* rejeu */
    else if (kind < 8) seq = (uint16_t)(w->seq_cmd - 3u); /* ancien numéro */
    else if (kind < 10) seq = (uint16_t)(w->seq_cmd + 5u);/* trames perdues */
    if ((int16_t)(uint16_t)(seq - w->ref_seq) > 0 || !w->ref_seq_ok) {   /* règle de fraîcheur du cahier : seul un numéro plus récent prouve la vie */
        w->ref_seq = seq; w->ref_seq_ok = true; w->last_fresh_cmd_us = w->now;
    }
    w->seq_cmd = seq;
    f.type = SV_MSG_CMD; f.seq = seq; f.len = (uint16_t)sv_cmd_pack(pl, sizeof pl, &c);
    memcpy(f.payload, pl, f.len);
    sv_on_frame(&w->sv, &f, w->now);
}

static void w_frame(W *w, uint8_t type, const void *pl, uint16_t len)
{
    sv_frame_t f;
    f.type = type; f.seq = w->seq_misc++; f.len = len;
    if (len) memcpy(f.payload, pl, len);
    sv_on_frame(&w->sv, &f, w->now);
}

static void w_regime(W *w) { w->calm = (rnd() & 3u) != 0; }       /* 75 % de périodes calmes pour que les remontées aient lieu */

static void walk_step(W *w, unsigned long it)
{
    sv_event_t e;
    sv_status_t st;
    bool hw_estop, rail;
    const bool calm = w->calm;
    if (it % 10000 == 0) w_regime(w);
    w->ms++; w->now += 1000;
    if (rndu(20000) == 0) w->now += 3000u + (uint64_t)rndu(6000);     /* tick en retard : défaut interne attendu si > 5 ms */

    /* --- événements du monde --- */
    if (w->ep_estop == 0 && rndu(calm ? 6000 : 1500) == 0) { w->ep_estop = 50 + rndu(450); w->estop_two = rndu(10) != 0; w->estop_armed_ep = rndu(10) < 7; }
    w->in.estop_ch[0] = w->ep_estop > 0; w->in.estop_ch[1] = w->ep_estop > 0 && w->estop_two;
    w->in.estop_test_arm = w->ep_estop > 0 && w->estop_armed_ep;
    if (w->ep_estop) w->ep_estop--;
    if (w->ep_meas == 0 && !calm && rndu(800) == 0) { w->ep_meas = 1 + rndu(300); w->ep_meas_kind = rndu(9); }
    for (unsigned j = 0; j < 12; j++) { w->in.meas.cur[j] = 1.0f; w->in.meas.temp[j] = 30.0f; w->in.meas.joint_valid[j] = true; w->in.meas.vel[j] = 0.0f; }
    w->in.meas.vbus = 24.0f; w->in.meas.vbus_valid = true; w->in.meas.imu_valid = true; w->in.meas.accel_mag = 9.81f;
    w->in.meas.roll = w->in.meas.pitch = w->in.meas.gyro_mag = 0.0f;
    if (w->ep_meas) {
        const unsigned j = w->ms % 12;
        switch (w->ep_meas_kind) {
        case 0: w->in.meas.cur[j] = 26.0f + rndf() * 20.0f; break;
        case 1: w->in.meas.temp[j] = 72.0f + rndf() * 25.0f; break;
        case 2: w->in.meas.accel_mag = 70.0f + rndf() * 100.0f; break;
        case 3: w->in.meas.roll = 0.5f + rndf(); break;
        case 4: w->in.meas.gyro_mag = 9.0f; break;
        case 5: w->in.meas.vbus = 18.0f + rndf() * 3.9f; break;
        case 6: w->in.meas.joint_valid[j] = false; break;
        case 7: w->in.meas.vel[j] = (float)NAN; break;
        default: w->in.meas.imu_valid = false; break;
        }
        w->ep_meas--;
    }
    if (w->ep_loco_off == 0 && !calm && rndu(1000) == 0) w->ep_loco_off = 10 + rndu(200);
    if (w->ep_cog_off == 0 && !calm && rndu(1500) == 0) w->ep_cog_off = 100 + rndu(1500);
    if (w->ep_loco_off) w->ep_loco_off--;
    if (w->ep_cog_off) w->ep_cog_off--;
    if (!w->ep_loco_off && rndu(2) == 0) w_cmd(w);
    if (!w->ep_cog_off && w->ms % 50 == 0) {
        sv_hbcog_t b; uint8_t pl[8];
        if (rndu(10) != 0) w->cog_ctr++;                              /* parfois le compteur ne progresse pas */
        b.counter = w->cog_ctr; b.exec_mode = 1;
        w_frame(w, SV_MSG_HB_COG, pl, (uint16_t)sv_hbcog_pack(pl, sizeof pl, &b));
        w->seq_misc--; { sv_frame_t f; f.type = SV_MSG_HB_COG; f.seq = w->seq_cog++; f.len = 5; memcpy(f.payload, pl, 5); sv_on_frame(&w->sv, &f, w->now); }
    }
    if (rndu(calm ? 5000 : 400) == 0) { uint8_t t = (uint8_t)rndu(5); w_frame(w, SV_MSG_REQ_STATE, &t, 1); }
    if (rndu(calm ? 50 : 200) == 0) { w_frame(w, SV_MSG_REQ_RECOVER, NULL, 0); w->last_recover_us = w->now; }
    if (w->ep_ack_down == 0 && rndu(calm ? 100 : 300) == 0) w->ep_ack_down = (calm || rndu(2)) ? 350 : 20 + rndu(1500);
    w->in.ack = w->ep_ack_down > 0;
    if (w->ep_ack_down) w->ep_ack_down--;
    if (rndu(300000) == 0) w->welded = !w->welded;

    /* --- contacteur de puissance + chemin matériel de l'arrêt d'urgence --- */
    hw_estop = w->in.estop_ch[0] || w->in.estop_ch[1];
    if (hw_estop && !w->hw_prev) w->estop_t0 = w->now;
    w->hw_prev = hw_estop;
    rail = w->allow_prev;
    if (hw_estop && w->now - w->estop_t0 >= 30000u) rail = false;
    if (w->welded) rail = true;
    w->in.power_rail_on = rail;
    w->in.now_us = w->now;

    /* suivi de la touche d'acquittement pour le modèle de référence */
    if (w->in.ack) {
        if (!w->ack_down) { w->ack_down = true; w->ack_down_since_us = w->now; w->ack_up_before_press_us = w->now - w->ack_up_since_us; }
    } else if (w->ack_down) { w->ack_down = false; w->ack_up_since_us = w->now; }

    sv_step(&w->sv, &w->in, &w->out);
    w->allow_prev = w->out.power_allow;
    while (sv_poll_event(&w->sv, &e)) { }
    sv_status(&w->sv, w->now, &st);

    /* --- invariants --- */
    if (w->out.power_allow != (w->out.state != SV_STATE_PROTECTIVE_STOP)) VIOLATION("puissance autorisee incoherente it=%lu", it);
    if (w->out.state == SV_STATE_PROTECTIVE_STOP && w->out.cmd_valid) VIOLATION("commande valide en arret de protection it=%lu", it);
    if (!w->out.wdt_ok) VIOLATION("wdt_ok faux it=%lu", it);
    if (hw_estop && !w->in.estop_test_arm && w->out.state != SV_STATE_PROTECTIVE_STOP) VIOLATION("arret d'urgence sans arret de protection it=%lu", it);   /* SEC-05 */
    if (hw_estop && w->in.estop_test_arm && w->now - w->estop_t0 > 100000u && w->out.state != SV_STATE_PROTECTIVE_STOP) VIOLATION("fenetre d'epreuve depassee it=%lu", it);
    if (w->now - w->last_fresh_cmd_us > 50000u && w->out.state != SV_STATE_PROTECTIVE_STOP) VIOLATION("locomotion muette > 50 ms sans arret de protection it=%lu", it);   /* SEC-04 */
    if (w->out.cmd_valid) check_envelope(&w->p, w->out.state, &w->out.cmd, it);
    if (w->out.state < w->prev) {                                                   /* remontée : chemins autorisés uniquement (SEC-03) */
        if (w->prev == SV_STATE_PROTECTIVE_STOP) {
            if (w->out.state != SV_STATE_CONTROLLED_STOP) VIOLATION("sortie d'arret de protection vers %d it=%lu", (int)w->out.state, it);
            if (!w->ack_down || w->now - w->ack_down_since_us < 300000u || w->ack_up_before_press_us < 100000u) VIOLATION("sortie d'arret de protection sans acquittement physique valide it=%lu", it);
            if (hw_estop) VIOLATION("sortie d'arret de protection avec arret d'urgence enfonce it=%lu", it);
            w->relax_p_cs++;
        } else {
            if ((unsigned)w->out.state + 1u != (unsigned)w->prev) VIOLATION("remontee de plus d'un cran it=%lu", it);
            if (w->now - w->last_recover_us > 500000u) VIOLATION("remontee sans demande recente it=%lu", it);
            if (w->out.state == SV_STATE_NOMINAL && w->p.require_estop_proof && !(st.flags & SV_ST_ESTOP_PROOF)) VIOLATION("NOMINAL sans epreuve de l'arret d'urgence it=%lu", it);
            if (w->prev == SV_STATE_CONTROLLED_STOP) w->relax_cs_r++; else w->relax_r_n++;
        }
    } else if (w->out.state > w->prev) {
        w->esc_count++;
    }
    w->in_state[w->out.state]++;
    w->prev = w->out.state;
}

static void random_walk_keeps_every_state_machine_invariant(void)
{
    const unsigned long N = env_ul("SV_FUZZ_STEPS", 2000000ul);
    static W w;
    sv_params_t ref;
    memset(&w, 0, sizeof w);
    w.p = P; memcpy(&ref, &w.p, sizeof ref);
    w.now = 1000000u; w.calm = true; w.prev = SV_STATE_PROTECTIVE_STOP; w.ack_up_since_us = w.now;
    sv_init(&w.sv, &w.p, w.now);
    for (unsigned j = 0; j < 12; j++) w.in.meas.joint_valid[j] = true;
    for (unsigned long it = 0; it < N && g_fail_details <= 12; it++) walk_step(&w, it);
    printf("   marche aleatoire : %lu pas ; pas par etat NOMINAL %lu / RESTREINT %lu / CONTROLE %lu / PROTECTION %lu ; escalades %lu ; "
           "remontees PROT->CTRL %lu, CTRL->REST %lu, REST->NOM %lu\n", N, w.in_state[0], w.in_state[1], w.in_state[2], w.in_state[3],
           w.esc_count, w.relax_p_cs, w.relax_cs_r, w.relax_r_n);
    CHECK(memcmp(&ref, &w.p, sizeof ref) == 0);                                      /* SEC-07 : paramètres inchangés */
    CHECK(w.in_state[0] > N / 100 && w.in_state[1] > N / 200 && w.in_state[2] > N / 200 && w.in_state[3] > N / 20);   /* couverture des 4 états */
    CHECK(w.relax_p_cs >= 20 && w.relax_cs_r >= 20 && w.relax_r_n >= 5);               /* les trois remontées ont eu lieu */
}

/* ----------------------------------------------------- fuzz de la liaison ----------------------------- */
static void link_fuzz_never_accepts_a_corrupted_frame_and_never_crashes(void)
{
    const unsigned long N = env_ul("SV_FUZZ_FRAMES", 1000000ul);
    static sv_t sv;
    sv_params_t pp = P, ref;
    sv_link_parser_t pr;
    sv_frame_t f;
    uint8_t buf[512], pl[SV_LINK_MAX_PAYLOAD];
    unsigned long sent_ok = 0, got_ok = 0, flipped = 0, accepted_corrupt = 0, noise_frames = 0;
    static const uint8_t types[] = {SV_MSG_CMD, SV_MSG_HB_COG, SV_MSG_REQ_STATE, SV_MSG_REQ_RECOVER, SV_MSG_SYNC, SV_MSG_STATUS, SV_MSG_EVENT, 0x7E};
    memcpy(&ref, &pp, sizeof ref);
    sv_init(&sv, &pp, 1000000u);
    sv_link_parser_init(&pr);
    for (unsigned long it = 0; it < N; it++) {
        const unsigned mode = rndu(4);
        uint16_t len;
        size_t n;
        if (mode == 0) {                                   /* bruit pur */
            n = rndu(400);
            for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)rnd();
            sv_link_parser_init(&pr);
            sv_link_feed(&pr, buf, n);
            while (sv_link_next(&pr, &f)) { noise_frames++; sv_on_frame(&sv, &f, 1000000u + it); }
            continue;
        }
        len = (uint16_t)(rndu(5) == 0 ? rndu(SV_LINK_MAX_PAYLOAD + 1) : rndu(60));
        for (uint16_t i = 0; i < len; i++) pl[i] = (uint8_t)rnd();
        n = sv_link_encode(buf, sizeof buf, types[rndu(8)], (uint16_t)rnd(), pl, len);
        sv_link_parser_init(&pr);
        if (mode == 1) {                                   /* témoin positif : trame intacte -> acceptée */
            sent_ok++;
            sv_link_feed(&pr, buf, n);
            if (sv_link_next(&pr, &f)) { got_ok++; sv_on_frame(&sv, &f, 1000000u + it); }
        } else {                                           /* 1 à 3 bits retournés : jamais acceptée (distance de Hamming du CRC-32) */
            unsigned flips = 1 + rndu(3);
            size_t used[3] = {0, 0, 0};
            for (unsigned k = 0; k < flips; k++) {
                size_t b;
                bool dup;
                do {
                    b = rndu((unsigned)(n * 8));
                    dup = false;
                    for (unsigned q = 0; q < k; q++) if (used[q] == b) dup = true;
                } while (dup);                                  /* positions distinctes : sinon la trame resterait intacte */
                used[k] = b;
                buf[b / 8] ^= (uint8_t)(1u << (b % 8));
            }
            flipped++;
            sv_link_feed(&pr, buf, n);
            if (sv_link_next(&pr, &f)) accepted_corrupt++;
        }
    }
    CHECK_EQ_U(accepted_corrupt, 0);
    CHECK_EQ_U(got_ok, sent_ok);
    CHECK_EQ_U(noise_frames, 0);
    CHECK(memcmp(&ref, &pp, sizeof ref) == 0);             /* aucun message ne modifie les paramètres */
    printf("   liaison : %lu trames intactes acceptees (%lu/%lu), %lu trames corrompues refusees, bruit sans fausse trame\n",
           got_ok, got_ok, sent_ok, flipped);
}

int main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    load_baseline(&P);
    RUN(sc10_adversarial_commands_never_cross_the_envelope);
    RUN(random_walk_keeps_every_state_machine_invariant);
    RUN(link_fuzz_never_accepts_a_corrupted_frame_and_never_crashes);
    TEST_DONE();
}
