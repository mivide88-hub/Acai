/* Tests du filtre de commande (SEC-02). Valeurs attendues calculées à la main à partir des paramètres de
 * référence : vitesse max 6 rad/s, effort max 12 N.m, facteurs d'état (1,1) (0.5,0.6) (0.25,0.5), budget de
 * puissance 300/120/60 W, marge de butée 0.05 rad, pas de temps maximal 20 ms. */
#include <math.h>
#include "tiny.h"
#include "common.h"
#include "sv/sv_filter.h"

static sv_params_t P;
static sv_meas_t M;
static sv_filter_t F;
static const uint64_t T0 = 1000000u;

#define NEAR(a, b) (fabsf((float)(a) - (float)(b)) < 1e-3f)

static float mid(const sv_params_t *p, unsigned j) { return 0.5f * (p->joint_pos_min[j] + p->joint_pos_max[j]); }

static void healthy(void)
{
    memset(&M, 0, sizeof M);
    for (unsigned j = 0; j < SV_MAX_JOINTS; j++) {
        M.pos[j] = mid(&P, j); M.cur[j] = 1.0f; M.temp[j] = 30.0f; M.joint_valid[j] = true;
    }
    M.vbus = 24.0f; M.vbus_valid = true; M.imu_valid = true; M.accel_mag = 9.81f;
    sv_filter_init(&F);
}

static sv_cmd_t cmd_for(const sv_params_t *p, float vel_cap, float eff_cap)
{
    sv_cmd_t c;
    memset(&c, 0, sizeof c);
    c.n = (uint8_t)p->n_joints; c.validity_ms = 20;
    for (unsigned j = 0; j < p->n_joints; j++) {
        c.j[j].mode = p->joint_type[j]; c.j[j].sp = mid(p, j); c.j[j].vel_cap = vel_cap; c.j[j].eff_cap = eff_cap;
    }
    return c;
}
static sv_cmd_t cmd(float vel_cap, float eff_cap) { return cmd_for(&P, vel_cap, eff_cap); }

/* Commande à une seule articulation active (les autres : plafonds nuls) pour isoler un plafond du budget de puissance. */
static sv_cmd_t cmd_joint0(float vel_cap, float eff_cap)
{
    sv_cmd_t c = cmd(0.0f, 0.0f);
    c.j[0].vel_cap = vel_cap; c.j[0].eff_cap = eff_cap;
    return c;
}

static float power_of(const sv_cmd_t *c)
{
    float w = 0.0f;
    for (unsigned j = 0; j < c->n; j++) w += c->j[j].eff_cap * c->j[j].vel_cap;
    return w;
}

static sv_filter_result_t apply(sv_state_t st, const sv_cmd_t *in, uint64_t t, sv_cmd_t *out)
{
    return sv_filter_apply(&F, &P, st, &M, in, t, out);
}

static void in_envelope_command_passes_unchanged(void)
{
    sv_cmd_t in = cmd(1.0f, 1.0f), out;
    sv_filter_result_t r;
    healthy();
    r = apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK_EQ_U(r.verdict, SV_VERDICT_PASS);
    CHECK_EQ_U(r.clamped_mask, 0);
    CHECK(NEAR(out.j[2].sp, 1.4f) && NEAR(out.j[2].vel_cap, 1.0f) && NEAR(out.j[2].eff_cap, 1.0f));
    CHECK_EQ_U(out.n, 12);
    CHECK_EQ_U(out.validity_ms, 20);
}

static void position_setpoint_is_clamped_to_range_minus_margin(void)
{
    sv_cmd_t in = cmd(1.0f, 1.0f), out;
    healthy();
    M.pos[0] = 0.74f; M.pos[1] = -1.54f;               /* près des butées : le pas autorisé dépasse la butée */
    in.j[0].sp = 5.0f; in.j[1].sp = -9.0f;
    apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].sp, 0.75f));                    /* +0.8 - marge 0.05 */
    CHECK(NEAR(out.j[1].sp, -1.55f));                   /* -1.6 + marge 0.05 */
}

static void first_command_is_rate_limited_from_the_measured_position(void)
{
    sv_cmd_t in = cmd(1.0f, 1.0f), out;
    sv_filter_result_t r;
    healthy();
    in.j[0].sp = 0.5f;
    r = apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].sp, 0.12f));                    /* 6 rad/s x 20 ms */
    CHECK_EQ_U(r.verdict, SV_VERDICT_CLAMPED);
    CHECK_EQ_U(r.clamped_mask, 1);
}

static void rate_limit_follows_the_elapsed_time_between_frames(void)
{
    sv_cmd_t in = cmd(1.0f, 1.0f), out;
    healthy();
    apply(SV_STATE_NOMINAL, &in, T0, &out);              /* référence : consigne au milieu */
    in.j[0].sp = 1.0f;
    apply(SV_STATE_NOMINAL, &in, T0 + 5000u, &out);      /* 5 ms plus tard */
    CHECK(NEAR(out.j[0].sp, 0.03f));                    /* 6 rad/s x 5 ms */
    apply(SV_STATE_NOMINAL, &in, T0 + 5000u + 1000000u, &out); /* longue pause : plafonné à 20 ms de course */
    CHECK(NEAR(out.j[0].sp, 0.03f + 0.12f));
}

static void caps_follow_the_safety_state(void)
{
    sv_cmd_t in = cmd_joint0(6.0f, 12.0f), out;
    healthy();
    apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].vel_cap, 6.0f) && NEAR(out.j[0].eff_cap, 12.0f));
    healthy();
    apply(SV_STATE_RESTRICTED, &in, T0, &out);
    CHECK(NEAR(out.j[0].vel_cap, 3.0f) && NEAR(out.j[0].eff_cap, 7.2f));
    healthy();
    apply(SV_STATE_CONTROLLED_STOP, &in, T0, &out);
    CHECK(NEAR(out.j[0].vel_cap, 1.5f) && NEAR(out.j[0].eff_cap, 6.0f));
}

static void negative_caps_are_clamped_to_zero(void)
{
    sv_cmd_t ok = cmd_joint0(2.0f, 3.0f), in = cmd_joint0(-5.0f, -2.0f), out;
    healthy();
    apply(SV_STATE_NOMINAL, &ok, T0, &out);              /* témoin positif : les plafonds valides survivent */
    CHECK(NEAR(out.j[0].vel_cap, 2.0f) && NEAR(out.j[0].eff_cap, 3.0f));
    apply(SV_STATE_NOMINAL, &in, T0 + 2000u, &out);
    CHECK(NEAR(out.j[0].vel_cap, 0.0f) && NEAR(out.j[0].eff_cap, 0.0f));
}

static void temperature_derates_effort_linearly_between_warn_and_crit(void)
{
    sv_cmd_t in = cmd_joint0(1.0f, 12.0f), out;
    healthy(); M.temp[0] = 60.0f; apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].eff_cap, 12.0f));               /* sous le seuil d'alerte (70) */
    healthy(); M.temp[0] = 77.5f; apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].eff_cap, 6.0f));                /* milieu de [70, 85] */
    healthy(); M.temp[0] = 85.0f; apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].eff_cap, 0.0f));                /* au seuil critique */
    healthy(); M.temp[0] = 120.0f; apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].eff_cap, 0.0f));                /* au-delà : jamais négatif */
}

static void undervoltage_derates_effort_and_multiplies_with_temperature(void)
{
    sv_cmd_t in = cmd_joint0(1.0f, 12.0f), out;
    healthy(); M.vbus = 21.0f; apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].eff_cap, 6.0f));                /* milieu de [20, 22] */
    healthy(); M.vbus = 19.0f; apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].eff_cap, 0.0f));
    healthy(); M.vbus = 21.0f; M.temp[0] = 77.5f; apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].eff_cap, 3.0f));                /* 12 x 0.5 x 0.5 */
}

static void invalid_measurements_apply_the_conservative_scale_without_rejecting(void)
{
    sv_cmd_t in = cmd_joint0(1.0f, 12.0f), out;
    sv_filter_result_t r;
    healthy();
    apply(SV_STATE_NOMINAL, &in, T0, &out);              /* établit l'historique de position */
    M.joint_valid[0] = false;
    r = apply(SV_STATE_NOMINAL, &in, T0 + 2000u, &out);
    CHECK(r.verdict != SV_VERDICT_REJECTED);
    CHECK(NEAR(out.j[0].eff_cap, 6.0f));                /* meas_invalid_scale = 0.5 */
    healthy();
    apply(SV_STATE_NOMINAL, &in, T0, &out);
    M.vbus_valid = false;
    apply(SV_STATE_NOMINAL, &in, T0 + 2000u, &out);
    CHECK(NEAR(out.j[0].eff_cap, 6.0f));
}

static void body_power_budget_scales_all_efforts_to_the_state_cap(void)
{
    sv_cmd_t in = cmd(6.0f, 12.0f), out;
    sv_filter_result_t r;
    healthy();
    r = apply(SV_STATE_NOMINAL, &in, T0, &out);          /* 12 x 72 W = 864 W demandés pour 300 W autorisés */
    CHECK(NEAR(out.j[0].eff_cap, 12.0f * 300.0f / 864.0f));
    CHECK(power_of(&out) <= 300.01f);
    CHECK_EQ_U(r.clamped_mask, 0x0FFF);                  /* toutes les articulations touchées */
    healthy();
    in = cmd(6.0f, 12.0f);
    apply(SV_STATE_RESTRICTED, &in, T0, &out);           /* plafonds 3 rad/s et 7.2 N.m -> 259.2 W pour 120 W */
    CHECK(NEAR(out.j[0].eff_cap, 7.2f * 120.0f / 259.2f));
    CHECK(power_of(&out) <= 120.01f);
    healthy();
    in = cmd(3.0f, 5.0f);                                /* 180 W < 300 W : rien à réduire */
    apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].eff_cap, 5.0f));
}

static void effort_and_velocity_pushing_into_an_end_stop_are_zeroed(void)
{
    sv_params_t p = P;
    sv_cmd_t in, out;
    p.joint_type[0] = SV_ACT_EFFORT;
    in = cmd_for(&p, 1.0f, 12.0f);
    healthy();
    M.pos[0] = 0.75f;                                    /* sur la butée haute utile */
    in.j[0].sp = 5.0f;
    sv_filter_apply(&F, &p, SV_STATE_NOMINAL, &M, &in, T0, &out);
    CHECK(NEAR(out.j[0].sp, 0.0f));                     /* pousser vers l'extérieur : annulé */
    in.j[0].sp = -5.0f;
    sv_filter_apply(&F, &p, SV_STATE_NOMINAL, &M, &in, T0 + 2000u, &out);
    CHECK(NEAR(out.j[0].sp, -5.0f));                    /* revenir vers l'intérieur : permis */
    M.pos[0] = -0.75f;
    in.j[0].sp = -5.0f;
    sv_filter_apply(&F, &p, SV_STATE_NOMINAL, &M, &in, T0 + 4000u, &out);
    CHECK(NEAR(out.j[0].sp, 0.0f));
    in.j[0].sp = 99.0f;                                  /* et l'effort reste borné à 12 N.m */
    sv_filter_apply(&F, &p, SV_STATE_NOMINAL, &M, &in, T0 + 6000u, &out);
    CHECK(NEAR(out.j[0].sp, 12.0f));

    p.joint_type[0] = SV_ACT_VELOCITY;
    in = cmd_for(&p, 1.0f, 12.0f);
    healthy();
    M.pos[0] = 0.75f;
    in.j[0].mode = SV_ACT_VELOCITY; in.j[0].sp = 3.0f;
    sv_filter_apply(&F, &p, SV_STATE_NOMINAL, &M, &in, T0, &out);
    CHECK(NEAR(out.j[0].sp, 0.0f));
    in.j[0].sp = -3.0f;
    sv_filter_apply(&F, &p, SV_STATE_NOMINAL, &M, &in, T0 + 2000u, &out);
    CHECK(NEAR(out.j[0].sp, -3.0f));
    in.j[0].sp = -50.0f;
    sv_filter_apply(&F, &p, SV_STATE_NOMINAL, &M, &in, T0 + 4000u, &out);
    CHECK(NEAR(out.j[0].sp, -6.0f));                    /* borné à la vitesse max */
}

static void recruitment_levels_are_clamped_per_state_and_rate_limited(void)
{
    sv_params_t p = P;
    sv_cmd_t in, out;
    p.joint_type[1] = SV_ACT_LEVELS; p.joint_level_max[1] = 12; p.joint_level_rate[1] = 50.0f;
    healthy();
    in = cmd_for(&p, 0.0f, 0.0f);
    in.j[1].level = 12;
    sv_filter_apply(&F, &p, SV_STATE_NOMINAL, &M, &in, T0, &out);
    CHECK_EQ_U(out.j[1].level, 1);                       /* 50 niveaux/s x 20 ms = 1 niveau depuis 0 */
    for (int i = 1; i <= 11; i++) sv_filter_apply(&F, &p, SV_STATE_NOMINAL, &M, &in, T0 + 20000u * (uint64_t)i, &out);
    CHECK_EQ_U(out.j[1].level, 12);                      /* plafond configuré atteint, jamais dépassé */
    sv_filter_apply(&F, &p, SV_STATE_RESTRICTED, &M, &in, T0 + 20000u * 12u, &out);
    CHECK_EQ_U(out.j[1].level, 6);                       /* resserrement immédiat : 12 x 0.5 */
    sv_filter_apply(&F, &p, SV_STATE_CONTROLLED_STOP, &M, &in, T0 + 20000u * 13u, &out);
    CHECK_EQ_U(out.j[1].level, 3);                       /* 12 x 0.25 */
}

static void malformed_commands_are_rejected_with_the_right_reason(void)
{
    sv_cmd_t out;
    sv_cmd_t good = cmd(1.0f, 1.0f), c;
    sv_filter_result_t r;
    healthy();
    c = good; c.j[3].mode = SV_ACT_EFFORT;
    r = apply(SV_STATE_NOMINAL, &c, T0, &out);  CHECK_EQ_U(r.verdict, SV_VERDICT_REJECTED); CHECK_EQ_U(r.reason, SV_REJ_MODE);
    c = good; c.n = 11;
    r = apply(SV_STATE_NOMINAL, &c, T0, &out);  CHECK_EQ_U(r.reason, SV_REJ_COUNT);
    c = good; c.validity_ms = 0;
    r = apply(SV_STATE_NOMINAL, &c, T0, &out);  CHECK_EQ_U(r.reason, SV_REJ_VALIDITY);
    c = good; c.validity_ms = 51;
    r = apply(SV_STATE_NOMINAL, &c, T0, &out);  CHECK_EQ_U(r.reason, SV_REJ_VALIDITY);
    c = good; c.j[2].sp = (float)NAN;
    r = apply(SV_STATE_NOMINAL, &c, T0, &out);  CHECK_EQ_U(r.reason, SV_REJ_NAN);
    c = good; c.j[7].eff_cap = (float)INFINITY;
    r = apply(SV_STATE_NOMINAL, &c, T0, &out);  CHECK_EQ_U(r.reason, SV_REJ_NAN);
    c = good; c.j[7].vel_cap = (float)NAN;
    r = apply(SV_STATE_NOMINAL, &c, T0, &out);  CHECK_EQ_U(r.reason, SV_REJ_NAN);
    c = good; c.validity_ms = 50;                         /* témoin positif : limite haute permise */
    r = apply(SV_STATE_NOMINAL, &c, T0, &out);  CHECK(r.verdict != SV_VERDICT_REJECTED);
}

static void rejection_holds_the_last_output_retightened_to_the_current_state(void)
{
    sv_cmd_t in = cmd_joint0(4.0f, 5.0f), out, bad;
    sv_filter_result_t r;
    healthy();
    in.j[0].sp = 0.05f;
    apply(SV_STATE_NOMINAL, &in, T0, &out);
    bad = in; bad.j[0].sp = (float)NAN;
    r = apply(SV_STATE_RESTRICTED, &bad, T0 + 2000u, &out);
    CHECK_EQ_U(r.verdict, SV_VERDICT_REJECTED);
    CHECK(NEAR(out.j[0].sp, 0.05f));                    /* tient la dernière consigne acceptée */
    CHECK(NEAR(out.j[0].vel_cap, 3.0f));                /* mais resserrée : 4.0 -> 6 x 0.5 */
    CHECK(NEAR(out.j[0].eff_cap, 5.0f));
}

static void rejection_without_history_yields_a_neutral_command(void)
{
    sv_cmd_t in = cmd(1.0f, 1.0f), out;
    sv_filter_result_t r;
    healthy();
    in.j[0].sp = (float)NAN;
    r = apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK_EQ_U(r.verdict, SV_VERDICT_REJECTED);
    CHECK_EQ_U(out.n, 12);
    for (unsigned j = 0; j < 12; j++) CHECK(out.j[j].sp == 0.0f && out.j[j].vel_cap == 0.0f && out.j[j].eff_cap == 0.0f);
}

static void protective_stop_transmits_nothing_and_does_not_count_as_sender_fault(void)
{
    sv_cmd_t in = cmd(1.0f, 1.0f), out;
    sv_filter_result_t r;
    healthy();
    r = apply(SV_STATE_PROTECTIVE_STOP, &in, T0, &out);
    CHECK_EQ_U(r.verdict, SV_VERDICT_REJECTED);
    CHECK_EQ_U(r.reason, SV_REJ_STATE);
    for (unsigned j = 0; j < 12; j++) CHECK(out.j[j].eff_cap == 0.0f && out.j[j].vel_cap == 0.0f);
    CHECK_EQ_U(F.consecutive_rejects, 0);
}

static void position_without_any_reference_is_rejected(void)
{
    sv_cmd_t in = cmd(1.0f, 1.0f), out;
    sv_filter_result_t r;
    healthy();
    M.joint_valid[0] = false;
    r = apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK_EQ_U(r.reason, SV_REJ_NOREF);
}

static void consecutive_rejects_count_and_reset_on_a_good_frame(void)
{
    sv_cmd_t in = cmd(1.0f, 1.0f), bad, out;
    healthy();
    bad = in; bad.j[0].sp = (float)NAN;
    apply(SV_STATE_NOMINAL, &bad, T0, &out);
    apply(SV_STATE_NOMINAL, &bad, T0 + 2000u, &out);
    apply(SV_STATE_NOMINAL, &bad, T0 + 4000u, &out);
    CHECK_EQ_U(F.consecutive_rejects, 3);
    apply(SV_STATE_NOMINAL, &in, T0 + 6000u, &out);
    CHECK_EQ_U(F.consecutive_rejects, 0);
}

static void retighten_applies_the_new_state_to_the_last_output(void)
{
    sv_cmd_t in = cmd_joint0(6.0f, 12.0f), out;
    healthy();
    CHECK(!sv_filter_retighten(&F, &P, SV_STATE_RESTRICTED, &M, T0, &out));   /* rien à resserrer */
    apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].eff_cap, 12.0f));
    CHECK(sv_filter_retighten(&F, &P, SV_STATE_RESTRICTED, &M, T0 + 1000u, &out));
    CHECK(NEAR(out.j[0].vel_cap, 3.0f) && NEAR(out.j[0].eff_cap, 7.2f));
    CHECK(sv_filter_retighten(&F, &P, SV_STATE_CONTROLLED_STOP, &M, T0 + 2000u, &out));
    CHECK(NEAR(out.j[0].vel_cap, 1.5f) && NEAR(out.j[0].eff_cap, 6.0f));
}

static void reset_forgets_history_so_the_next_command_restarts_from_the_measurement(void)
{
    sv_cmd_t in = cmd(1.0f, 1.0f), out;
    healthy();
    in.j[0].sp = 0.1f;
    apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK(NEAR(out.j[0].sp, 0.1f));
    sv_filter_reset(&F);
    M.pos[0] = -0.5f;                                    /* le corps a bougé pendant l'arrêt */
    in.j[0].sp = 0.0f;
    apply(SV_STATE_NOMINAL, &in, T0 + 1000000u, &out);
    CHECK(NEAR(out.j[0].sp, -0.38f));                   /* -0.5 + 6 x 20 ms, et non 0.0 */
}

static void clamped_mask_reports_exactly_the_modified_joints(void)
{
    sv_cmd_t in = cmd(1.0f, 1.0f), out;
    sv_filter_result_t r;
    healthy();
    in.j[2].eff_cap = 99.0f; in.j[5].vel_cap = 99.0f;
    r = apply(SV_STATE_NOMINAL, &in, T0, &out);
    CHECK_EQ_U(r.verdict, SV_VERDICT_CLAMPED);
    CHECK_EQ_U(r.clamped_mask, (1u << 2) | (1u << 5));
}

int main(void)
{
    load_baseline(&P);
    RUN(in_envelope_command_passes_unchanged);
    RUN(position_setpoint_is_clamped_to_range_minus_margin);
    RUN(first_command_is_rate_limited_from_the_measured_position);
    RUN(rate_limit_follows_the_elapsed_time_between_frames);
    RUN(caps_follow_the_safety_state);
    RUN(negative_caps_are_clamped_to_zero);
    RUN(temperature_derates_effort_linearly_between_warn_and_crit);
    RUN(undervoltage_derates_effort_and_multiplies_with_temperature);
    RUN(invalid_measurements_apply_the_conservative_scale_without_rejecting);
    RUN(body_power_budget_scales_all_efforts_to_the_state_cap);
    RUN(effort_and_velocity_pushing_into_an_end_stop_are_zeroed);
    RUN(recruitment_levels_are_clamped_per_state_and_rate_limited);
    RUN(malformed_commands_are_rejected_with_the_right_reason);
    RUN(rejection_holds_the_last_output_retightened_to_the_current_state);
    RUN(rejection_without_history_yields_a_neutral_command);
    RUN(protective_stop_transmits_nothing_and_does_not_count_as_sender_fault);
    RUN(position_without_any_reference_is_rejected);
    RUN(consecutive_rejects_count_and_reset_on_a_good_frame);
    RUN(retighten_applies_the_new_state_to_the_last_output);
    RUN(reset_forgets_history_so_the_next_command_restarts_from_the_measurement);
    RUN(clamped_mask_reports_exactly_the_modified_joints);
    TEST_DONE();
}
