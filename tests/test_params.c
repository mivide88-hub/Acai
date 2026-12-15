/* Tests des paramètres signés (SEC-07) et de leur validation (SEC-04, SEC-08). */
#include <math.h>
#include "tiny.h"
#include "common.h"

static uint8_t g_blob[4096], g_key[64];
static size_t g_len, g_klen;
static sv_params_t base;

static void load_fixtures(void)
{
    g_len = read_file(SV_TEST_PARAMS_BIN, g_blob, sizeof g_blob);
    g_klen = read_key_hex(SV_TEST_KEY_FILE, g_key, sizeof g_key);
}

static void blob_size_matches_declared_layout(void)
{
    CHECK(g_len > 32);
    CHECK_EQ_U(g_len, sv_params_blob_size());
}

static void baseline_blob_loads_and_layout_is_aligned(void)
{
    const char *why = NULL;
    CHECK_EQ_U(sv_params_load(g_blob, g_len, g_key, g_klen, &base, &why), SV_PARAMS_OK);
    CHECK_EQ_U(base.n_joints, 12);
    CHECK_EQ_U(base.loco_timeout_us, 50000);
    CHECK_EQ_U(base.cog_soft_us, 500000);
    CHECK_EQ_U(base.cog_hard_us, 5000000);
    CHECK_EQ_U(base.fault_target[SV_F_ESTOP], SV_STATE_PROTECTIVE_STOP);
    CHECK_EQ_U(base.fault_target[SV_F_CS_TIMEOUT], SV_STATE_PROTECTIVE_STOP);
    CHECK_EQ_U(base.joint_type[0], SV_ACT_POSITION);
    /* champs placés tout au bout de la disposition : un décalage d'un seul octet les brouillerait */
    CHECK(base.joint_temp_crit[11] == 85.0f);
    CHECK(base.joint_temp_warn[0] == 70.0f);
}

static void any_single_bit_tamper_is_rejected(void)
{
    uint8_t c[4096];
    sv_params_t p;
    for (size_t i = 0; i < g_len; i++) {
        memcpy(c, g_blob, g_len);
        c[i] ^= 0x10;
        CHECK(sv_params_load(c, g_len, g_key, g_klen, &p, NULL) == SV_PARAMS_BAD_MAC);
    }
}

static void wrong_key_and_wrong_sizes_are_rejected(void)
{
    sv_params_t p;
    uint8_t k2[64];
    memcpy(k2, g_key, g_klen);
    k2[0] ^= 1;
    CHECK(sv_params_load(g_blob, g_len, k2, g_klen, &p, NULL) == SV_PARAMS_BAD_MAC);
    CHECK(sv_params_load(g_blob, g_len - 1, g_key, g_klen, &p, NULL) == SV_PARAMS_BAD_SIZE);
    CHECK(sv_params_load(g_blob, g_len + 1, g_key, g_klen, &p, NULL) == SV_PARAMS_BAD_SIZE);
    CHECK(sv_params_load(g_blob, 0, g_key, g_klen, &p, NULL) == SV_PARAMS_BAD_SIZE);
}

static void resign(uint8_t *blob, size_t len)
{
    sv_hmac_sha256(g_key, g_klen, blob, len - 32, blob + len - 32);
}

static void bad_magic_or_layout_with_valid_seal_is_rejected(void)
{
    uint8_t c[4096];
    sv_params_t p;
    memcpy(c, g_blob, g_len); c[0] ^= 0xFF; resign(c, g_len);
    CHECK(sv_params_load(c, g_len, g_key, g_klen, &p, NULL) == SV_PARAMS_BAD_LAYOUT);
    memcpy(c, g_blob, g_len); c[4] = 2; resign(c, g_len);           /* layout_version = 2 */
    CHECK(sv_params_load(c, g_len, g_key, g_klen, &p, NULL) == SV_PARAMS_BAD_LAYOUT);
}

static void semantically_invalid_but_validly_sealed_blob_is_rejected(void)
{
    /* Un bloc correctement scellé mais incohérent (n_joints = 0) ne doit pas être chargé : le sceau garantit
     * l'origine, pas la validité. n_joints est le 4e champ u32 (offset 12). */
    uint8_t c[4096];
    sv_params_t p;
    memcpy(c, g_blob, g_len);
    c[12] = 0; c[13] = 0; c[14] = 0; c[15] = 0;
    resign(c, g_len);
    CHECK(sv_params_load(c, g_len, g_key, g_klen, &p, NULL) == SV_PARAMS_INVALID);
}

static void failed_load_leaves_output_untouched(void)
{
    sv_params_t p, ref;
    uint8_t c[4096];
    memset(&p, 0x5A, sizeof p);
    memcpy(&ref, &p, sizeof p);
    memcpy(c, g_blob, g_len);
    c[100] ^= 1;
    CHECK(sv_params_load(c, g_len, g_key, g_klen, &p, NULL) != SV_PARAMS_OK);
    CHECK(memcmp(&p, &ref, sizeof p) == 0);
}

#define EXPECT_INVALID(field, stmt) do { sv_params_t q = base; const char *why = NULL; stmt; \
    CHECK(sv_params_validate(&q, &why) == SV_PARAMS_INVALID); \
    CHECK(why != NULL && strstr(why, field) != NULL); } while (0)
#define EXPECT_VALID(stmt) do { sv_params_t q = base; const char *why = NULL; stmt; \
    CHECK(sv_params_validate(&q, &why) == SV_PARAMS_OK); } while (0)

static void validator_accepts_the_baseline(void)
{
    const char *why = NULL;
    CHECK(sv_params_validate(&base, &why) == SV_PARAMS_OK);
}

static void validator_enforces_sec04_timing_bounds(void)
{
    EXPECT_VALID(q.loco_timeout_us = 50000);
    EXPECT_INVALID("loco_timeout_us", q.loco_timeout_us = 50001);
    EXPECT_INVALID("loco_timeout_us", q.loco_timeout_us = 4000);              /* < 5 ticks : déclenchements intempestifs */
    EXPECT_VALID(q.cog_soft_us = 500000);
    EXPECT_INVALID("cog_soft_us", q.cog_soft_us = 500001);
    EXPECT_VALID(q.cog_hard_us = 5000000);
    EXPECT_INVALID("cog_hard_us", q.cog_hard_us = 5000001);
    EXPECT_INVALID("cog_hard_us", q.cog_hard_us = q.cog_soft_us);
}

static void validator_enforces_sec08_latency_for_the_four_protective_faults(void)
{
    static const int f[4] = {SV_F_OVERCURRENT_HARD, SV_F_OVERTEMP_CRIT, SV_F_SHOCK, SV_F_TILT_HARD};
    for (int i = 0; i < 4; i++) {
        EXPECT_VALID(q.fault_debounce_us[f[i]] = 18000);                       /* 18 ms + 2 ticks = 20 ms */
        EXPECT_INVALID("fault_debounce_us", q.fault_debounce_us[f[i]] = 18001);
        EXPECT_INVALID("fault_target", q.fault_target[f[i]] = SV_STATE_RESTRICTED);
    }
}

static void validator_forces_protective_stop_for_critical_faults(void)
{
    static const int f[7] = {SV_F_ESTOP, SV_F_ESTOP_DISCREPANCY, SV_F_LOCO_SILENT, SV_F_POWER_FB,
                             SV_F_PARAMS, SV_F_INTERNAL, SV_F_CS_TIMEOUT};
    for (int i = 0; i < 7; i++)
        EXPECT_INVALID("fault_target", q.fault_target[f[i]] = SV_STATE_CONTROLLED_STOP);
    EXPECT_INVALID("fault_target", q.fault_target[SV_F_COG_SOFT] = SV_STATE_NOMINAL);
    EXPECT_INVALID("fault_target", q.fault_target[SV_F_COG_HARD] = SV_STATE_RESTRICTED);
    EXPECT_INVALID("fault_target", q.fault_target[SV_F_SHOCK] = 4);
}

static void validator_rejects_non_finite_and_inverted_limits(void)
{
    EXPECT_INVALID("joint_pos_min", q.joint_pos_min[0] = (float)NAN);
    EXPECT_INVALID("joint_vel_max", q.joint_vel_max[5] = (float)INFINITY);
    EXPECT_INVALID("joint_pos", q.joint_pos_min[3] = q.joint_pos_max[3]);
    EXPECT_INVALID("joint_margin", q.joint_margin[2] = (q.joint_pos_max[2] - q.joint_pos_min[2]) / 2.0f);
    EXPECT_INVALID("joint_eff_max", q.joint_eff_max[0] = 0.0f);
    EXPECT_INVALID("joint_cur", q.joint_cur_soft[0] = q.joint_cur_hard[0] + 1.0f);
    EXPECT_INVALID("joint_temp", q.joint_temp_warn[0] = q.joint_temp_crit[0]);
    EXPECT_INVALID("joint_type", q.joint_type[0] = 4);
    EXPECT_INVALID("joint_level", q.joint_type[1] = SV_ACT_LEVELS; q.joint_level_max[1] = 0);
    EXPECT_VALID(q.joint_type[1] = SV_ACT_LEVELS; q.joint_level_max[1] = 12; q.joint_level_rate[1] = 50.0f);
}

static void validator_rejects_bad_scales_thresholds_and_policies(void)
{
    EXPECT_INVALID("state_eff_scale", q.state_eff_scale[SV_STATE_PROTECTIVE_STOP] = 0.1f);
    EXPECT_INVALID("state_vel_scale", q.state_vel_scale[SV_STATE_RESTRICTED] = 1.5f);
    EXPECT_INVALID("state_vel_scale", q.state_vel_scale[SV_STATE_CONTROLLED_STOP] = q.state_vel_scale[SV_STATE_RESTRICTED] + 0.1f);
    EXPECT_INVALID("state_power_max_w", q.state_power_max_w[SV_STATE_PROTECTIVE_STOP] = 1.0f);
    EXPECT_INVALID("vbus", q.vbus_crit_v = q.vbus_warn_v);
    EXPECT_INVALID("tilt", q.tilt_soft_rad = q.tilt_hard_rad);
    EXPECT_INVALID("protection_policy", q.protection_policy = 4);
    EXPECT_INVALID("require_estop_proof", q.require_estop_proof = 2);
    EXPECT_INVALID("tick_period_us", q.tick_period_us = 0);
    EXPECT_INVALID("ack_hold_us", q.ack_hold_us = 50000);
    EXPECT_INVALID("n_joints", q.n_joints = 0);
    EXPECT_INVALID("n_joints", q.n_joints = SV_MAX_JOINTS + 1);
}

int main(void)
{
    load_fixtures();
    if (g_len < 64 || g_klen == 0) { fprintf(stderr, "  fixtures absentes : lancer `make` (genere build/params_bench.bin)\n"); return 2; }
    RUN(blob_size_matches_declared_layout);
    RUN(baseline_blob_loads_and_layout_is_aligned);
    RUN(any_single_bit_tamper_is_rejected);
    RUN(wrong_key_and_wrong_sizes_are_rejected);
    RUN(bad_magic_or_layout_with_valid_seal_is_rejected);
    RUN(semantically_invalid_but_validly_sealed_blob_is_rejected);
    RUN(failed_load_leaves_output_untouched);
    RUN(validator_accepts_the_baseline);
    RUN(validator_enforces_sec04_timing_bounds);
    RUN(validator_enforces_sec08_latency_for_the_four_protective_faults);
    RUN(validator_forces_protective_stop_for_critical_faults);
    RUN(validator_rejects_non_finite_and_inverted_limits);
    RUN(validator_rejects_bad_scales_thresholds_and_policies);
    TEST_DONE();
}
