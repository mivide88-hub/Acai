/* Tests du superviseur A3 : états (SEC-03), battements (SEC-04), arrêt d'urgence (SEC-05), isolement de la
 * cognition (SEC-07), détection <= 20 ms (SEC-08). Les durées attendues viennent du cahier des charges
 * (50 ms, 500 ms, 5 s, 20 ms), pas du code. Le banc simulé fait tourner le superviseur à 1 kHz, injecte des
 * trames par la vraie chaîne d'encodage/décodage de la liaison, et modélise le contacteur de puissance. */
#include <math.h>
#include "tiny.h"
#include "common.h"
#include "sv/sv_supervisor.h"

static sv_params_t BASE;

typedef struct {
    sv_t sv;
    sv_params_t p;
    sv_link_parser_t parser;
    sv_inputs_t in;
    sv_outputs_t out;
    uint64_t now;
    unsigned long ms;
    uint16_t seq_cmd, seq_cog, seq_misc;
    uint32_t cyc, cog_ctr;
    bool loco_on, cog_on, cog_advance, replay_cmd;
    unsigned loco_every, cog_every;
    sv_cmd_t cmd;
    uint8_t last_cmd_frame[SV_LINK_MAX_FRAME];
    size_t last_cmd_len;
    /* contacteur de puissance */
    bool allow_prev, welded, no_power_up, hw_estop_prev;
    uint64_t estop_t0;
    uint32_t hw_cut_us;
    /* observations */
    uint64_t last_cmd_us, last_cog_us;
    sv_event_t ev[512];
    unsigned nev;
    sv_bb_t *bb;          /* boîte noire optionnelle, vidée vers un stockage toujours disponible */
    sv_nv_t nv;
} H;

static int nv_ok_erase(void *c, uint32_t o, uint32_t l) { (void)c; (void)o; (void)l; return 0; }
static int nv_ok_write(void *c, uint32_t o, const void *d, uint32_t l) { (void)c; (void)o; (void)d; (void)l; return 0; }
static int nv_ok_read(void *c, uint32_t o, void *d, uint32_t l) { (void)c; (void)o; memset(d, 0xFF, l); return 0; }

static float mid(const sv_params_t *p, unsigned j) { return 0.5f * (p->joint_pos_min[j] + p->joint_pos_max[j]); }

static void h_init(H *h, const sv_params_t *p, uint64_t t0)
{
    memset(h, 0, sizeof *h);
    h->p = *p;
    h->now = t0;
    sv_link_parser_init(&h->parser);
    sv_init(&h->sv, &h->p, t0);
    for (unsigned j = 0; j < SV_MAX_JOINTS; j++) {
        h->in.meas.pos[j] = mid(&h->p, j); h->in.meas.cur[j] = 1.0f; h->in.meas.temp[j] = 30.0f;
        h->in.meas.joint_valid[j] = true;
    }
    h->in.meas.vbus = 24.0f; h->in.meas.vbus_valid = true; h->in.meas.imu_valid = true; h->in.meas.accel_mag = 9.81f;
    h->cmd.n = (uint8_t)h->p.n_joints; h->cmd.validity_ms = 20;
    for (unsigned j = 0; j < h->p.n_joints; j++) {
        h->cmd.j[j].mode = h->p.joint_type[j]; h->cmd.j[j].sp = mid(&h->p, j);
        h->cmd.j[j].vel_cap = 1.0f; h->cmd.j[j].eff_cap = 1.0f;
    }
    h->loco_on = h->cog_on = h->cog_advance = true;
    h->loco_every = 2; h->cog_every = 50;
    h->hw_cut_us = 30000;
}

static void h_frame(H *h, uint8_t type, uint16_t seq, const void *payload, uint16_t len)
{
    uint8_t buf[SV_LINK_MAX_FRAME];
    sv_frame_t f;
    size_t n = sv_link_encode(buf, sizeof buf, type, seq, payload, len);
    sv_link_feed(&h->parser, buf, n);
    while (sv_link_next(&h->parser, &f)) sv_on_frame(&h->sv, &f, h->now);
}

static void h_cmd_with(H *h, const sv_cmd_t *c)
{
    uint8_t pl[SV_LINK_MAX_PAYLOAD];
    size_t n = sv_cmd_pack(pl, sizeof pl, c);
    h_frame(h, SV_MSG_CMD, h->seq_cmd, pl, (uint16_t)n);
    h->last_cmd_len = sv_link_encode(h->last_cmd_frame, sizeof h->last_cmd_frame, SV_MSG_CMD, h->seq_cmd, pl, (uint16_t)n);
    h->seq_cmd++;
    h->last_cmd_us = h->now;
}

static void h_cmd(H *h) { h->cmd.cycle = h->cyc++; h_cmd_with(h, &h->cmd); }

static void h_cog(H *h)
{
    sv_hbcog_t b;
    uint8_t pl[8];
    if (h->cog_advance) { h->cog_ctr++; h->last_cog_us = h->now; }
    b.counter = h->cog_ctr; b.exec_mode = 1;
    h_frame(h, SV_MSG_HB_COG, h->seq_cog++, pl, (uint16_t)sv_hbcog_pack(pl, sizeof pl, &b));
}

static void h_req_state(H *h, unsigned st)
{
    uint8_t b = (uint8_t)st;
    h_frame(h, SV_MSG_REQ_STATE, h->seq_misc++, &b, 1);
}
static void h_req_recover(H *h) { h_frame(h, SV_MSG_REQ_RECOVER, h->seq_misc++, NULL, 0); }

static void tick(H *h)
{
    sv_event_t e;
    bool hw_estop = h->in.estop_ch[0] || h->in.estop_ch[1], rail;
    h->now += 1000; h->ms++;
    if (h->loco_on && h->ms % h->loco_every == 0) h_cmd(h);
    if (h->replay_cmd && h->last_cmd_len) {
        sv_frame_t f;
        sv_link_feed(&h->parser, h->last_cmd_frame, h->last_cmd_len);
        while (sv_link_next(&h->parser, &f)) sv_on_frame(&h->sv, &f, h->now);
    }
    if (h->cog_on && h->ms % h->cog_every == 0) h_cog(h);
    if (hw_estop && !h->hw_estop_prev) h->estop_t0 = h->now;
    h->hw_estop_prev = hw_estop;
    rail = h->allow_prev && !h->no_power_up;
    if (hw_estop && h->now - h->estop_t0 >= h->hw_cut_us) rail = false;      /* chemin matériel de l'arrêt d'urgence */
    if (h->welded) rail = true;
    h->in.power_rail_on = rail;
    h->in.now_us = h->now;
    sv_step(&h->sv, &h->in, &h->out);
    h->allow_prev = h->out.power_allow;
    if (h->bb) sv_bb_pump(h->bb, &h->nv, 256);              /* le port vide la boîte noire en tâche de fond */
    while (sv_poll_event(&h->sv, &e)) if (h->nev < 512) h->ev[h->nev++] = e;
}

static void run(H *h, unsigned ms) { while (ms--) tick(h); }

static const sv_event_t *find_event(const H *h, unsigned code, long a)
{
    for (unsigned i = 0; i < h->nev; i++)
        if (h->ev[i].code == code && (a < 0 || h->ev[i].a == (int32_t)a)) return &h->ev[i];
    return NULL;
}

static sv_status_t status(const H *h) { sv_status_t st; sv_status(&h->sv, h->now, &st); return st; }

static void do_ack(H *h)
{
    h->in.ack = false; run(h, 150);
    h->in.ack = true;  run(h, 350);
    h->in.ack = false; run(h, 150);
}

static void recover_to(H *h, sv_state_t tgt, unsigned max_ms)
{
    for (unsigned t = 0; t < max_ms && (unsigned)h->out.state > (unsigned)tgt; t += 100) {
        h_req_recover(h);
        run(h, 100);
    }
}

static void to_restricted(H *h)
{
    run(h, 400);
    do_ack(h);
    recover_to(h, SV_STATE_RESTRICTED, 5000);
    CHECK_EQ_U(h->out.state, SV_STATE_RESTRICTED);        /* précondition des tests qui en dépendent */
}

/* Session complète : boot, acquittement, remontées, épreuve de l'arrêt d'urgence, retour à NOMINAL. */
static void to_nominal(H *h)
{
    to_restricted(h);
    h->in.estop_test_arm = true; run(h, 50);
    h->in.estop_ch[0] = h->in.estop_ch[1] = true; run(h, 300);
    h->in.estop_ch[0] = h->in.estop_ch[1] = false; h->in.estop_test_arm = false; run(h, 50);
    do_ack(h);
    recover_to(h, SV_STATE_RESTRICTED, 5000);
    recover_to(h, SV_STATE_NOMINAL, 5000);
    CHECK_EQ_U(h->out.state, SV_STATE_NOMINAL);           /* précondition des tests qui en dépendent */
}

/* ---------------------------------------------------------------------------------------------------------- */

static void boot_is_protective_with_power_cut_and_the_configured_protection_policy(void)
{
    H h;
    h_init(&h, &BASE, 1000000);
    run(&h, 300);                                    /* battements présents, aucun acquittement */
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    CHECK(!h.out.power_allow);
    CHECK(!h.out.cmd_valid);
    CHECK(h.out.brake_engage && !h.out.damp_enable);   /* politique de référence : couper + freiner */
    for (unsigned pol = 0; pol < 4; pol++) {
        sv_params_t p = BASE;
        p.protection_policy = pol;
        h_init(&h, &p, 1000000);
        run(&h, 5);
        CHECK_EQ_U(h.out.brake_engage, (pol == SV_POLICY_CUT_BRAKE || pol == SV_POLICY_CUT_BRAKE_DAMP));
        CHECK_EQ_U(h.out.damp_enable, (pol == SV_POLICY_CUT_DAMP || pol == SV_POLICY_CUT_BRAKE_DAMP));
        CHECK(!h.out.power_allow);
    }
}

static void a_stuck_acknowledge_button_never_leaves_protective_stop(void)
{
    H h;
    h_init(&h, &BASE, 1000000);
    h.in.ack = true;
    for (int i = 0; i < 10000; i++) {
        tick(&h);
        if (h.out.state != SV_STATE_PROTECTIVE_STOP) break;
    }
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    h.in.ack = false;                                     /* témoin positif : une fois relâché, un vrai appui passe */
    do_ack(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_CONTROLLED_STOP);
}

static void acknowledge_needs_a_prior_release_and_a_full_300ms_hold(void)
{
    H h;
    unsigned ms_to_cs = 0;
    h_init(&h, &BASE, 1000000);
    run(&h, 300);
    h.in.ack = true; run(&h, 200); h.in.ack = false;      /* appui trop court */
    run(&h, 150);
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    h.in.ack = true;
    while (h.out.state == SV_STATE_PROTECTIVE_STOP && ms_to_cs < 1000) { tick(&h); ms_to_cs++; }
    CHECK(ms_to_cs >= 300 && ms_to_cs <= 302);
    CHECK_EQ_U(h.out.state, SV_STATE_CONTROLLED_STOP);   /* on repart en ARRÊT CONTRÔLÉ, jamais en NOMINAL */
    CHECK(h.out.power_allow);
}

static void acknowledge_is_refused_while_estop_is_pressed_or_locomotion_is_silent(void)
{
    H h;
    h_init(&h, &BASE, 1000000);
    h.in.estop_ch[0] = true;
    run(&h, 300);
    do_ack(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    CHECK(find_event(&h, SV_EV_ACK_REFUSED, SV_STATE_PROTECTIVE_STOP) != NULL);
    h_init(&h, &BASE, 1000000);
    h.loco_on = false;
    run(&h, 300);
    do_ack(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    h_init(&h, &BASE, 1000000);                           /* témoin positif : sans défaut, l'acquittement passe */
    run(&h, 300);
    do_ack(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_CONTROLLED_STOP);
}

static void estop_forces_protective_stop_within_one_tick_from_nominal(void)
{
    H h;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_NOMINAL);
    h.in.estop_ch[1] = true;                              /* un seul canal suffit */
    tick(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    CHECK(!h.out.power_allow && !h.out.cmd_valid);
}

static void estop_channel_discrepancy_is_reported_after_its_debounce(void)
{
    H h;
    sv_status_t st;
    h_init(&h, &BASE, 1000000);
    run(&h, 100);
    h.in.estop_ch[0] = true;                              /* A actif, B relâché */
    run(&h, 40);
    st = status(&h);
    CHECK((st.faults_live & (1u << SV_F_ESTOP_DISCREPANCY)) == 0);
    run(&h, 20);
    st = status(&h);
    CHECK((st.faults_live & (1u << SV_F_ESTOP_DISCREPANCY)) != 0);
}

static void check_loco_boundary(uint64_t t0)
{
    H h;
    unsigned elapsed_ms = 0;
    h_init(&h, &BASE, t0);
    to_nominal(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_NOMINAL);
    h.loco_on = false;                                   /* la locomotion se tait à partir de maintenant */
    run(&h, 1);
    {
        const uint64_t t_last = h.last_cmd_us;
        while (h.out.state != SV_STATE_PROTECTIVE_STOP && elapsed_ms < 200) {
            tick(&h);
            elapsed_ms = (unsigned)((h.now - t_last) / 1000);
            if (elapsed_ms <= 50) CHECK(h.out.state != SV_STATE_PROTECTIVE_STOP);   /* pas avant 50 ms */
        }
        CHECK(elapsed_ms >= 50 && elapsed_ms <= 52);                                /* SEC-04 : > 50 ms */
        CHECK(!h.out.power_allow);
    }
}
static void locomotion_silence_trips_protective_stop_just_after_50ms(void) { check_loco_boundary(1000000); }
static void behaviour_is_identical_when_the_clock_crosses_the_32bit_boundary(void)
{
    check_loco_boundary((1ull << 32) - 3000000ull);       /* franchit 2^32 us pendant la session */
}

static void cognition_silence_restricts_after_500ms_then_controlled_stop_after_5s(void)
{
    H h;
    unsigned t_restricted = 0, t_cs = 0;
    uint64_t t_last;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.cog_on = false;
    t_last = h.last_cog_us;
    while (h.out.state != SV_STATE_CONTROLLED_STOP && (h.now - t_last) < 8000000ull) {
        unsigned el;
        tick(&h);
        el = (unsigned)((h.now - t_last) / 1000);
        if (h.out.state == SV_STATE_RESTRICTED && t_restricted == 0) t_restricted = el;
        if (el <= 500) CHECK_EQ_U(h.out.state, SV_STATE_NOMINAL);
        if (h.out.state == SV_STATE_CONTROLLED_STOP) t_cs = el;
    }
    CHECK(t_restricted >= 500 && t_restricted <= 502);    /* SEC-04 : > 500 ms -> RESTREINT */
    CHECK(t_cs >= 5000 && t_cs <= 5002);                  /* SEC-04 : > 5 s -> ARRÊT CONTRÔLÉ */
}

static void the_host_can_only_tighten_the_state(void)
{
    H h;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h_req_state(&h, SV_STATE_RESTRICTED); tick(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_RESTRICTED);
    h.nev = 0;
    h_req_state(&h, SV_STATE_NOMINAL); run(&h, 5);        /* tentative de relâcher : refusée */
    CHECK_EQ_U(h.out.state, SV_STATE_RESTRICTED);
    CHECK(find_event(&h, SV_EV_HOST_REQ_REFUSED, SV_STATE_NOMINAL) != NULL);
    h_req_state(&h, 9); run(&h, 5);                       /* valeur hors plage : ignorée */
    CHECK_EQ_U(h.out.state, SV_STATE_RESTRICTED);
    h_req_state(&h, SV_STATE_CONTROLLED_STOP); tick(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_CONTROLLED_STOP);
    h_req_state(&h, SV_STATE_PROTECTIVE_STOP); tick(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    CHECK(!h.out.power_allow);
}

static void recovery_needs_a_request_and_two_seconds_of_stability(void)
{
    H h;
    unsigned ms = 0;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h_req_state(&h, SV_STATE_RESTRICTED); tick(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_RESTRICTED);
    run(&h, 5000);                                         /* tout est sain, mais personne ne demande */
    CHECK_EQ_U(h.out.state, SV_STATE_RESTRICTED);
    h_req_state(&h, SV_STATE_RESTRICTED);                  /* nouvel épisode (no-op) puis demande immédiate */
    h_req_state(&h, SV_STATE_CONTROLLED_STOP); tick(&h);   /* CONTROLLED_STOP, repart sur un cran à la fois */
    CHECK_EQ_U(h.out.state, SV_STATE_CONTROLLED_STOP);
    h.nev = 0;
    h_req_recover(&h); run(&h, 100);                       /* trop tôt : < 2 s depuis l'escalade */
    CHECK_EQ_U(h.out.state, SV_STATE_CONTROLLED_STOP);
    CHECK(find_event(&h, SV_EV_RECOVER_REFUSED, -1) != NULL);
    while (h.out.state == SV_STATE_CONTROLLED_STOP && ms < 6000) {
        if (ms % 100 == 0) h_req_recover(&h);
        tick(&h); ms++;
    }
    CHECK_EQ_U(h.out.state, SV_STATE_RESTRICTED);          /* un seul cran à la fois */
    CHECK(ms >= 1800 && ms <= 2200);                       /* ~2 s de stabilité (100 ms déjà écoulées) */
}

static void nominal_is_unreachable_without_the_estop_proof(void)
{
    H h;
    sv_status_t st;
    h_init(&h, &BASE, 1000000);
    to_restricted(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_RESTRICTED);
    for (int i = 0; i < 100; i++) { h_req_recover(&h); run(&h, 100); }
    CHECK_EQ_U(h.out.state, SV_STATE_RESTRICTED);          /* 10 s de demandes : toujours bloqué */
    st = status(&h);
    CHECK((st.flags & SV_ST_ESTOP_PROOF) == 0);
    {   /* sans l'exigence d'épreuve, la même séquence atteint NOMINAL (témoin positif) */
        sv_params_t p = BASE;
        p.require_estop_proof = 0;
        h_init(&h, &p, 1000000);
        to_restricted(&h);
        recover_to(&h, SV_STATE_NOMINAL, 5000);
        CHECK_EQ_U(h.out.state, SV_STATE_NOMINAL);
    }
}

static void estop_proof_credits_only_a_fast_hardware_cut_with_the_test_key_armed(void)
{
    H h;
    const sv_event_t *e;
    sv_status_t st;
    /* (a) clé armée, chemin matériel à 30 ms : épreuve réussie, latence mesurée */
    h_init(&h, &BASE, 1000000);
    to_restricted(&h);
    h.in.estop_test_arm = true; run(&h, 20);
    h.in.estop_ch[0] = h.in.estop_ch[1] = true; run(&h, 200);
    e = find_event(&h, SV_EV_ESTOP_CUT_MEASURED, -1);
    CHECK(e != NULL);
    if (e) CHECK(e->a >= 29000 && e->a <= 32000 && e->b == 1);
    st = status(&h);
    CHECK((st.flags & SV_ST_ESTOP_PROOF) != 0);
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);     /* puis le superviseur coupe à son tour */
    /* (b) chemin matériel trop lent (150 ms > 100 ms) : échec, le firmware coupe lui-même */
    h_init(&h, &BASE, 1000000);
    h.hw_cut_us = 150000;
    to_restricted(&h);
    h.in.estop_test_arm = true; run(&h, 20);
    h.in.estop_ch[0] = h.in.estop_ch[1] = true;
    run(&h, 99);
    CHECK(h.out.state != SV_STATE_PROTECTIVE_STOP);        /* fenêtre d'épreuve : le firmware attend <= 100 ms */
    run(&h, 5);
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    CHECK(find_event(&h, SV_EV_ESTOP_CUT_FAIL, -1) != NULL);
    run(&h, 200);
    st = status(&h);
    CHECK((st.flags & SV_ST_ESTOP_PROOF) == 0);
    /* (c) clé non armée : le firmware coupe immédiatement, l'épreuve n'est PAS créditée */
    h_init(&h, &BASE, 1000000);
    to_restricted(&h);
    h.in.estop_ch[0] = h.in.estop_ch[1] = true; tick(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    run(&h, 100);
    st = status(&h);
    CHECK((st.flags & SV_ST_ESTOP_PROOF) == 0);
    e = find_event(&h, SV_EV_ESTOP_CUT_MEASURED, -1);
    CHECK(e != NULL && e->b == 0);
}

/* Régression : un seul canal appuyé déclenche le défaut de discordance (50 ms) ; le firmware coupe alors lui-même,
 * la puissance tombe, mais le chemin matériel n'a RIEN prouvé (ici il ne coupe jamais). */
static void the_proof_is_not_credited_when_the_firmware_cut_power_first(void)
{
    H h;
    const sv_event_t *e;
    sv_status_t st;
    h_init(&h, &BASE, 1000000);
    h.hw_cut_us = 10000000u;                              /* chemin matériel défaillant : ne coupe jamais */
    to_restricted(&h);
    h.in.estop_test_arm = true; run(&h, 20);
    h.in.estop_ch[0] = true;                              /* canal B jamais actif */
    run(&h, 300);
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    st = status(&h);
    CHECK((st.flags & SV_ST_ESTOP_PROOF) == 0);
    e = find_event(&h, SV_EV_ESTOP_CUT_MEASURED, -1);
    CHECK(e != NULL && e->b == 0);                        /* coupure observée mais non créditée */
}

static void a_welded_contactor_keeps_the_robot_in_protective_stop(void)
{
    H h;
    sv_status_t st;
    h_init(&h, &BASE, 1000000);
    h.welded = true;                                      /* la puissance reste présente alors qu'elle est coupée */
    run(&h, 400);
    st = status(&h);
    CHECK((st.faults_live & (1u << SV_F_POWER_FB)) != 0);
    do_ack(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    CHECK(find_event(&h, SV_EV_ACK_REFUSED, SV_STATE_PROTECTIVE_STOP) != NULL);
}

static void power_that_never_comes_up_stops_the_robot_after_500ms(void)
{
    H h;
    unsigned ms = 0;
    h_init(&h, &BASE, 1000000);
    h.no_power_up = true;
    run(&h, 400);
    do_ack(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_CONTROLLED_STOP);
    while (h.out.state == SV_STATE_CONTROLLED_STOP && ms < 2000) { tick(&h); ms++; }
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    CHECK(ms >= 150 && ms <= 520);                         /* 500 ms après la demande de puissance (150 ms déjà écoulées) */
}

/* --- SEC-08 : seuil franchi -> état protecteur en <= 20 ms ------------------------------------------------- */
static void inj_overcurrent(sv_meas_t *m) { m->cur[0] = 26.0f; }           /* seuil dur 25 A */
static void inj_overtemp(sv_meas_t *m) { m->temp[0] = 86.0f; }             /* seuil critique 85 degC */
static void inj_shock(sv_meas_t *m) { m->accel_mag = 61.0f; }              /* seuil 60 m/s^2 */
static void inj_tilt(sv_meas_t *m) { m->roll = 0.95f; }                    /* seuil dur 0.9 rad */
static void inj_rate(sv_meas_t *m) { m->gyro_mag = 8.1f; }                 /* seuil 8 rad/s */
static void below_oc(sv_meas_t *m) { m->cur[0] = 24.9f; }                 /* sous 25 A mais au-dessus du seuil souple 12 A */
static void below_ot(sv_meas_t *m) { m->temp[0] = 84.9f; }                /* sous 85 degC mais au-dessus de l'alerte 70 degC */
static void below_shock(sv_meas_t *m) { m->accel_mag = 59.9f; }
static void below_tilt(sv_meas_t *m) { m->roll = 0.89f; }                 /* sous 0.9 rad mais au-dessus du seuil souple 0.45 rad */
static void below_rate(sv_meas_t *m) { m->gyro_mag = 7.9f; }

static void protective_state_within_20ms_for_each_sec08_threshold(void)
{
    static void (*const inj[5])(sv_meas_t *) = {inj_overcurrent, inj_overtemp, inj_shock, inj_tilt, inj_rate};
    static const sv_state_t want[5] = {SV_STATE_PROTECTIVE_STOP, SV_STATE_CONTROLLED_STOP, SV_STATE_PROTECTIVE_STOP,
                                       SV_STATE_PROTECTIVE_STOP, SV_STATE_PROTECTIVE_STOP};
    H h;
    for (int i = 0; i < 5; i++) {
        unsigned ticks = 0;
        h_init(&h, &BASE, 1000000);
        to_nominal(&h);
        run(&h, 20);
        CHECK_EQ_U(h.out.state, SV_STATE_NOMINAL);
        inj[i](&h.in.meas);
        while (h.out.state == SV_STATE_NOMINAL && ticks < 100) { tick(&h); ticks++; }
        CHECK(ticks >= 1 && ticks * 1000u <= 20000u);
        CHECK_EQ_U(h.out.state, want[i]);
    }
    {   /* juste en dessous de chaque seuil dur : jamais l'état protecteur correspondant, seulement celui des seuils souples */
        static void (*const below[5])(sv_meas_t *) = {below_oc, below_ot, below_shock, below_tilt, below_rate};
        static const sv_state_t soft[5] = {SV_STATE_RESTRICTED, SV_STATE_RESTRICTED, SV_STATE_NOMINAL,
                                           SV_STATE_CONTROLLED_STOP, SV_STATE_NOMINAL};
        for (int i = 0; i < 5; i++) {
            h_init(&h, &BASE, 1000000);
            to_nominal(&h);
            below[i](&h.in.meas);
            run(&h, 500);
            CHECK_EQ_U(h.out.state, soft[i]);
        }
    }
}

static void a_one_tick_spike_is_ignored_but_a_sustained_one_trips(void)
{
    H h;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.in.meas.accel_mag = 100.0f; tick(&h);
    h.in.meas.accel_mag = 9.81f; run(&h, 100);
    CHECK_EQ_U(h.out.state, SV_STATE_NOMINAL);            /* 1 ms < antirebond de 2 ms */
    h.in.meas.accel_mag = 100.0f; run(&h, 3);
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
}

static void controlled_stop_times_out_to_protective_unless_the_robot_comes_to_rest(void)
{
    H h;
    unsigned ms = 0;
    sv_status_t st;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.in.meas.vel[0] = 1.0f;                               /* l'articulation continue de bouger */
    h_req_state(&h, SV_STATE_CONTROLLED_STOP); tick(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_CONTROLLED_STOP);
    while (h.out.state == SV_STATE_CONTROLLED_STOP && ms < 10000) { tick(&h); ms++; }
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    CHECK(ms >= 5000 && ms <= 5003);                       /* cs_timeout_us = 5 s */
    h_init(&h, &BASE, 1000000);                            /* au repos : reste en ARRÊT CONTRÔLÉ indéfiniment */
    to_nominal(&h);
    h_req_state(&h, SV_STATE_CONTROLLED_STOP);
    run(&h, 12000);
    CHECK_EQ_U(h.out.state, SV_STATE_CONTROLLED_STOP);
    st = status(&h);
    CHECK((st.flags & SV_ST_CS_COMPLETE) != 0);
}

static void warnings_restrict_without_stopping_and_critical_levels_stop(void)
{
    H h;
    unsigned ms;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.in.meas.vbus = 21.5f;                                /* alerte 22 V, critique 20 V */
    for (ms = 0; h.out.state == SV_STATE_NOMINAL && ms < 500; ms++) tick(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_RESTRICTED);
    CHECK(ms >= 99 && ms <= 102);                          /* antirebond 100 ms */
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.in.meas.vbus = 19.9f;
    for (ms = 0; h.out.state == SV_STATE_NOMINAL && ms < 500; ms++) tick(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_CONTROLLED_STOP);
    CHECK(ms <= 12);
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.in.meas.temp[2] = 71.0f;                             /* alerte 70 degC */
    for (ms = 0; h.out.state == SV_STATE_NOMINAL && ms < 500; ms++) tick(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_RESTRICTED);
}

static void an_invalid_measurement_for_50ms_stops_in_controlled_stop(void)
{
    H h;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.in.meas.joint_valid[3] = false;
    run(&h, 49);
    CHECK_EQ_U(h.out.state, SV_STATE_NOMINAL);
    run(&h, 3);
    CHECK_EQ_U(h.out.state, SV_STATE_CONTROLLED_STOP);
}

static void a_late_tick_or_a_backwards_clock_is_an_internal_fault(void)
{
    H h;
    sv_status_t st;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.now += 4000; tick(&h);                               /* intervalle de 5 ms : toléré */
    CHECK_EQ_U(h.out.state, SV_STATE_NOMINAL);
    h.now += 5000; tick(&h);                               /* intervalle de 6 ms : défaut interne */
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    st = status(&h);
    CHECK((st.faults_latched & (1u << SV_F_INTERNAL)) != 0);
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.now -= 5000; tick(&h);                               /* l'horloge recule */
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
}

static void a_replayed_command_does_not_refresh_the_locomotion_heartbeat(void)
{
    H h;
    unsigned ms = 0;
    sv_status_t st;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.loco_on = false;
    h.replay_cmd = true;                                   /* la même trame (même séquence) est renvoyée chaque ms */
    while (h.out.state != SV_STATE_PROTECTIVE_STOP && ms < 200) { tick(&h); ms++; }
    CHECK(ms >= 45 && ms <= 53);
    st = status(&h);
    CHECK(st.seq_drops > 10);
    CHECK(find_event(&h, SV_EV_SEQ_DROP, -1) != NULL);
}

static void the_cognition_counter_must_advance_not_just_the_frame_sequence(void)
{
    H h;
    unsigned el = 0;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.cog_advance = false;                                 /* trames fraîches, mais la boucle cognitive est figée */
    {
        const uint64_t t_last = h.last_cog_us;
        while (h.out.state == SV_STATE_NOMINAL && el < 2000) { tick(&h); el = (unsigned)((h.now - t_last) / 1000); }
        CHECK_EQ_U(h.out.state, SV_STATE_RESTRICTED);
        CHECK(el >= 500 && el <= 502);
    }
}

static void five_consecutive_invalid_commands_stop_in_controlled_stop(void)
{
    H h;
    sv_cmd_t bad;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.loco_on = false;
    bad = h.cmd; bad.j[0].sp = (float)NAN;
    for (int i = 0; i < 4; i++) { h_cmd_with(&h, &bad); tick(&h); }
    CHECK_EQ_U(h.out.state, SV_STATE_NOMINAL);
    h_cmd(&h); tick(&h);                                   /* une bonne trame remet le compteur à zéro */
    for (int i = 0; i < 4; i++) { h_cmd_with(&h, &bad); tick(&h); }
    CHECK_EQ_U(h.out.state, SV_STATE_NOMINAL);
    h_cmd_with(&h, &bad); tick(&h);                        /* cinquième d'affilée */
    CHECK_EQ_U(h.out.state, SV_STATE_CONTROLLED_STOP);
}

static void escalation_retightens_the_output_in_the_very_same_tick(void)
{
    H h;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    for (unsigned j = 1; j < 12; j++) { h.cmd.j[j].vel_cap = 0.0f; h.cmd.j[j].eff_cap = 0.0f; }
    h.cmd.j[0].vel_cap = 6.0f; h.cmd.j[0].eff_cap = 12.0f;
    run(&h, 20);
    CHECK(h.out.cmd_valid && h.out.cmd.j[0].eff_cap > 11.9f && h.out.cmd.j[0].vel_cap > 5.9f);
    h_req_state(&h, SV_STATE_RESTRICTED); tick(&h);
    CHECK_EQ_U(h.out.state, SV_STATE_RESTRICTED);
    CHECK(h.out.cmd_valid && h.out.cmd.j[0].eff_cap <= 7.21f && h.out.cmd.j[0].vel_cap <= 3.01f);
    h_req_state(&h, SV_STATE_CONTROLLED_STOP); tick(&h);
    CHECK(h.out.cmd_valid && h.out.cmd.j[0].eff_cap <= 6.01f && h.out.cmd.j[0].vel_cap <= 1.51f);
    h_req_state(&h, SV_STATE_PROTECTIVE_STOP); tick(&h);
    CHECK(!h.out.cmd_valid);
}

static void a_command_expires_after_its_validity_before_the_heartbeat_fault(void)
{
    H h;
    unsigned ms = 0;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.loco_on = false;
    run(&h, 1);
    {
        const uint64_t t_last = h.last_cmd_us;
        while (h.out.state == SV_STATE_NOMINAL && ms < 100) {
            unsigned age;
            tick(&h); ms++;
            age = (unsigned)((h.now - t_last) / 1000);
            if (h.out.state != SV_STATE_NOMINAL) break;
            if (age <= 20) CHECK(h.out.cmd_valid);          /* validité de 20 ms */
            else CHECK(!h.out.cmd_valid);
        }
    }
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
}

static void missing_parameters_force_a_permanent_protective_stop(void)
{
    H h;
    sv_status_t st;
    h_init(&h, &BASE, 1000000);
    sv_init(&h.sv, NULL, 1000000);
    run(&h, 300);
    do_ack(&h);
    run(&h, 1000);
    CHECK_EQ_U(h.out.state, SV_STATE_PROTECTIVE_STOP);
    CHECK(!h.out.power_allow && h.out.brake_engage && !h.out.cmd_valid);
    CHECK(h.out.wdt_ok);
    st = status(&h);
    CHECK((st.flags & SV_ST_PARAMS_OK) == 0);
}

static void the_watchdog_is_not_refreshed_when_internal_state_is_corrupted(void)
{
    H h;
    h_init(&h, &BASE, 1000000);
    run(&h, 10);
    CHECK(h.out.wdt_ok);
    h.sv.canary = 0; tick(&h);
    CHECK(!h.out.wdt_ok);
    h.sv.canary = 0xA3C0FFEEu; tick(&h);
    CHECK(h.out.wdt_ok);
    h.sv.state = (sv_state_t)7; tick(&h);
    CHECK(!h.out.wdt_ok);
}

static void status_reports_the_sync_echo_and_is_due_every_10ms(void)
{
    H h;
    uint8_t t1[8] = {0x15, 0xCD, 0x5B, 0x07, 0, 0, 0, 0};   /* 123456789 ns */
    uint64_t rx;
    unsigned due = 0;
    sv_status_t st;
    h_init(&h, &BASE, 1000000);
    run(&h, 10);
    h_frame(&h, SV_MSG_SYNC, 1, t1, 8);
    rx = h.now;
    tick(&h);
    st = status(&h);
    CHECK_EQ_U(st.sync_echo_t1_ns, 123456789ull);
    CHECK_EQ_U(st.sync_rx_us, rx);
    CHECK_EQ_U(st.sync_tx_us, h.now);
    for (int i = 0; i < 1000; i++) { tick(&h); if (h.out.status_due) due++; }
    CHECK(due >= 99 && due <= 101);
}

static void state_changes_are_logged_with_their_cause(void)
{
    H h;
    h_init(&h, &BASE, 1000000);
    to_nominal(&h);
    h.nev = 0;
    h.loco_on = false;
    run(&h, 100);
    CHECK(find_event(&h, SV_EV_STATE, (long)(SV_STATE_NOMINAL | (SV_STATE_PROTECTIVE_STOP << 8))) != NULL);
    {
        const sv_event_t *e = find_event(&h, SV_EV_STATE, (long)(SV_STATE_NOMINAL | (SV_STATE_PROTECTIVE_STOP << 8)));
        CHECK(e != NULL && e->b == SV_F_LOCO_SILENT);
    }
}

static sv_bb_t BBX;

static void the_black_box_triggers_only_on_controlled_stop_or_worse(void)
{
    H h;
    uint32_t before;
    h_init(&h, &BASE, 1000000);
    sv_bb_init(&BBX);
    sv_attach_blackbox(&h.sv, &BBX);
    h.bb = &BBX;
    h.nv.erase = nv_ok_erase; h.nv.write = nv_ok_write; h.nv.read = nv_ok_read;
    to_nominal(&h);
    CHECK(BBX.dumps_done >= 1);                            /* l'arrêt d'urgence de l'épreuve a déjà produit une sauvegarde */
    run(&h, 1000);
    CHECK(BBX.total >= 49);                                /* échantillonnage à 50 Hz pendant le fonctionnement */
    CHECK(BBX.rec[(BBX.total - 1) % SV_BB_CAP].state == SV_STATE_NOMINAL);
    CHECK(BBX.rec[(BBX.total - 1) % SV_BB_CAP].vbus == 24.0f);
    CHECK(BBX.rec[(BBX.total - 1) % SV_BB_CAP].max_cur == 1.0f);
    CHECK(BBX.rec[(BBX.total - 1) % SV_BB_CAP].max_temp == 30.0f);
    before = BBX.trigger_count;
    h_req_state(&h, SV_STATE_RESTRICTED); run(&h, 10);
    CHECK_EQ_U(BBX.trigger_count, before);                 /* RESTREINT : pas de déclenchement */
    h_req_state(&h, SV_STATE_CONTROLLED_STOP); run(&h, 10);
    CHECK_EQ_U(BBX.trigger_count, before + 1);             /* ARRÊT CONTRÔLÉ : déclenchement */
    h_req_state(&h, SV_STATE_PROTECTIVE_STOP); run(&h, 10);
    CHECK_EQ_U(BBX.trigger_count, before + 2);             /* puis ARRÊT DE PROTECTION : nouveau déclenchement */
    CHECK_EQ_U(BBX.mode, SV_BB_POST);
}

int main(void)
{
    load_baseline(&BASE);
    RUN(boot_is_protective_with_power_cut_and_the_configured_protection_policy);
    RUN(a_stuck_acknowledge_button_never_leaves_protective_stop);
    RUN(acknowledge_needs_a_prior_release_and_a_full_300ms_hold);
    RUN(acknowledge_is_refused_while_estop_is_pressed_or_locomotion_is_silent);
    RUN(estop_forces_protective_stop_within_one_tick_from_nominal);
    RUN(estop_channel_discrepancy_is_reported_after_its_debounce);
    RUN(locomotion_silence_trips_protective_stop_just_after_50ms);
    RUN(behaviour_is_identical_when_the_clock_crosses_the_32bit_boundary);
    RUN(cognition_silence_restricts_after_500ms_then_controlled_stop_after_5s);
    RUN(the_host_can_only_tighten_the_state);
    RUN(recovery_needs_a_request_and_two_seconds_of_stability);
    RUN(nominal_is_unreachable_without_the_estop_proof);
    RUN(estop_proof_credits_only_a_fast_hardware_cut_with_the_test_key_armed);
    RUN(the_proof_is_not_credited_when_the_firmware_cut_power_first);
    RUN(a_welded_contactor_keeps_the_robot_in_protective_stop);
    RUN(power_that_never_comes_up_stops_the_robot_after_500ms);
    RUN(protective_state_within_20ms_for_each_sec08_threshold);
    RUN(a_one_tick_spike_is_ignored_but_a_sustained_one_trips);
    RUN(controlled_stop_times_out_to_protective_unless_the_robot_comes_to_rest);
    RUN(warnings_restrict_without_stopping_and_critical_levels_stop);
    RUN(an_invalid_measurement_for_50ms_stops_in_controlled_stop);
    RUN(a_late_tick_or_a_backwards_clock_is_an_internal_fault);
    RUN(a_replayed_command_does_not_refresh_the_locomotion_heartbeat);
    RUN(the_cognition_counter_must_advance_not_just_the_frame_sequence);
    RUN(five_consecutive_invalid_commands_stop_in_controlled_stop);
    RUN(escalation_retightens_the_output_in_the_very_same_tick);
    RUN(a_command_expires_after_its_validity_before_the_heartbeat_fault);
    RUN(missing_parameters_force_a_permanent_protective_stop);
    RUN(the_watchdog_is_not_refreshed_when_internal_state_is_corrupted);
    RUN(status_reports_the_sync_echo_and_is_due_every_10ms);
    RUN(state_changes_are_logged_with_their_cause);
    RUN(the_black_box_triggers_only_on_controlled_stop_or_worse);
    TEST_DONE();
}
