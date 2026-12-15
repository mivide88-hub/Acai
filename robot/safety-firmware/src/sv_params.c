/* sv_params.c — chargement scellé et validation des paramètres de sécurité (SEC-07, SEC-04, SEC-08). */
#include <math.h>
#include <string.h>
#include "sv/sv_hmac.h"
#include "sv/sv_params.h"

/* Les constantes dupliquées dans le .def (lues par l'outil Python) doivent rester synchronisées. */
#define SV_CONST(n, v) _Static_assert((n) == (v), #n " desynchronise avec sv_params_fields.def");
#define SV_U8(f)
#define SV_U16(f)
#define SV_U32(f)
#define SV_F32(f)
#define SV_U8A(f, c)
#define SV_U16A(f, c)
#define SV_U32A(f, c)
#define SV_F32A(f, c)
#include "sv/sv_params_fields.def"
#undef SV_CONST
#undef SV_U8
#undef SV_U16
#undef SV_U32
#undef SV_F32
#undef SV_U8A
#undef SV_U16A
#undef SV_U32A
#undef SV_F32A

size_t sv_params_blob_size(void)
{
    size_t n = 0;
#define SV_CONST(a, b)
#define SV_U8(f) n += 1;
#define SV_U16(f) n += 2;
#define SV_U32(f) n += 4;
#define SV_F32(f) n += 4;
#define SV_U8A(f, c) n += 1u * (c);
#define SV_U16A(f, c) n += 2u * (c);
#define SV_U32A(f, c) n += 4u * (c);
#define SV_F32A(f, c) n += 4u * (c);
#include "sv/sv_params_fields.def"
#undef SV_CONST
#undef SV_U8
#undef SV_U16
#undef SV_U32
#undef SV_F32
#undef SV_U8A
#undef SV_U16A
#undef SV_U32A
#undef SV_F32A
    return n + SV_PARAMS_MAC_LEN;
}

typedef struct {
    const uint8_t *p;
    size_t n, off;
    bool ok;
} rd_t;

static uint32_t rd_u(rd_t *r, unsigned bytes)
{
    uint32_t v = 0;
    if (r->off + bytes > r->n) { r->ok = false; return 0; }
    for (unsigned i = 0; i < bytes; i++) v |= (uint32_t)r->p[r->off + i] << (8u * i);
    r->off += bytes;
    return v;
}

static float rd_f32(rd_t *r)
{
    uint32_t u = rd_u(r, 4);
    float f;
    memcpy(&f, &u, 4);
    return f;
}

/* Retourne NULL si valide, sinon un motif commençant par le nom du champ fautif. */
static const char *check(const sv_params_t *p)
{
#define REQ(cond, msg) do { if (!(cond)) return (msg); } while (0)
    const unsigned n = p->n_joints;
    const uint32_t tick = p->tick_period_us;

    /* 1. aucune valeur flottante non finie (avant toute comparaison : NaN fausse les tests d'ordre) */
#define SV_CONST(a, b)
#define SV_U8(f)
#define SV_U16(f)
#define SV_U32(f)
#define SV_U8A(f, c)
#define SV_U16A(f, c)
#define SV_U32A(f, c)
#define SV_F32(f) REQ(isfinite(p->f), #f " non fini");
#define SV_F32A(f, c) for (size_t i_ = 0; i_ < (c); i_++) REQ(isfinite(p->f[i_]), #f " non fini");
#include "sv/sv_params_fields.def"
#undef SV_CONST
#undef SV_U8
#undef SV_U16
#undef SV_U32
#undef SV_F32
#undef SV_U8A
#undef SV_U16A
#undef SV_U32A
#undef SV_F32A

    /* 2. structure */
    REQ(p->magic == SV_PARAMS_MAGIC, "magic invalide");
    REQ(p->layout_version == SV_PARAMS_LAYOUT_VERSION, "layout_version non supportee");
    REQ(n >= 1 && n <= SV_MAX_JOINTS, "n_joints hors [1, SV_MAX_JOINTS]");

    /* 3. temps */
    REQ(tick >= 100 && tick <= 10000, "tick_period_us hors [100, 10000]");
    REQ(p->tick_overrun_us >= tick && p->tick_overrun_us <= 50000, "tick_overrun_us hors [tick, 50 ms]");
    REQ(p->loco_timeout_us >= 5u * tick && p->loco_timeout_us <= SV_REQ_LOCO_TIMEOUT_US_MAX,
        "loco_timeout_us hors [5 ticks, 50 ms] (SEC-04)");
    REQ(p->cog_soft_us >= 200000u && p->cog_soft_us <= SV_REQ_COG_SOFT_US_MAX, "cog_soft_us hors [200 ms, 500 ms] (SEC-04)");
    REQ(p->cog_hard_us > p->cog_soft_us, "cog_hard_us doit etre > cog_soft_us");
    REQ(p->cog_hard_us <= SV_REQ_COG_HARD_US_MAX, "cog_hard_us > 5 s (SEC-04)");
    REQ(p->max_consecutive_rejects >= 1 && p->max_consecutive_rejects <= 100, "max_consecutive_rejects hors [1, 100]");
    REQ(p->cmd_validity_max_ms >= 1 && p->cmd_validity_max_ms <= 100, "cmd_validity_max_ms hors [1, 100]");
    REQ(p->recover_stable_us <= 60000000u, "recover_stable_us > 60 s");
    REQ(p->recover_req_ttl_us >= tick, "recover_req_ttl_us < 1 tick");
    REQ(p->cs_stable_us >= tick, "cs_stable_us < 1 tick");
    REQ(p->cs_timeout_us > p->cs_stable_us, "cs_timeout_us doit etre > cs_stable_us");
    REQ(p->ack_hold_us >= 100000u && p->ack_hold_us <= 5000000u, "ack_hold_us hors [100 ms, 5 s]");
    REQ(p->ack_min_release_us >= tick, "ack_min_release_us < 1 tick");
    REQ(p->estop_cut_max_us >= 1 && p->estop_cut_max_us <= 1000000u, "estop_cut_max_us hors [1 us, 1 s]");
    REQ(p->power_on_timeout_us >= 10000u && p->power_on_timeout_us <= 5000000u, "power_on_timeout_us hors [10 ms, 5 s]");
    REQ(p->power_off_timeout_us >= 10000u && p->power_off_timeout_us <= 5000000u, "power_off_timeout_us hors [10 ms, 5 s]");
    REQ(p->protection_policy <= SV_POLICY_CUT_BRAKE_DAMP, "protection_policy inconnue");
    REQ(p->require_estop_proof <= 1, "require_estop_proof doit valoir 0 ou 1");

    /* 4. seuils */
    REQ(p->vbus_crit_v > 0.0f && p->vbus_crit_v < p->vbus_warn_v, "vbus_crit_v/vbus_warn_v incoherents");
    REQ(p->tilt_soft_rad > 0.0f && p->tilt_soft_rad < p->tilt_hard_rad && p->tilt_hard_rad <= 3.1416f,
        "tilt_soft_rad/tilt_hard_rad incoherents");
    REQ(p->rate_hard_rad_s > 0.0f, "rate_hard_rad_s doit etre > 0");
    REQ(p->shock_accel_ms2 > 0.0f, "shock_accel_ms2 doit etre > 0");
    REQ(p->stop_vel_thresh >= 0.0f, "stop_vel_thresh doit etre >= 0");
    REQ(p->meas_invalid_scale >= 0.0f && p->meas_invalid_scale <= 1.0f, "meas_invalid_scale hors [0, 1]");

    /* 5. facteurs par état : dans [0,1], décroissants avec la sévérité, nuls en arrêt de protection */
    for (unsigned s = 0; s < SV_NUM_STATES; s++) {
        REQ(p->state_vel_scale[s] >= 0.0f && p->state_vel_scale[s] <= 1.0f, "state_vel_scale hors [0, 1]");
        REQ(p->state_eff_scale[s] >= 0.0f && p->state_eff_scale[s] <= 1.0f, "state_eff_scale hors [0, 1]");
        REQ(p->state_level_scale[s] >= 0.0f && p->state_level_scale[s] <= 1.0f, "state_level_scale hors [0, 1]");
        REQ(p->state_power_max_w[s] >= 0.0f, "state_power_max_w negatif");
        if (s > 0) {
            REQ(p->state_vel_scale[s] <= p->state_vel_scale[s - 1], "state_vel_scale non decroissant");
            REQ(p->state_eff_scale[s] <= p->state_eff_scale[s - 1], "state_eff_scale non decroissant");
            REQ(p->state_level_scale[s] <= p->state_level_scale[s - 1], "state_level_scale non decroissant");
            REQ(p->state_power_max_w[s] <= p->state_power_max_w[s - 1], "state_power_max_w non decroissant");
        }
    }
    REQ(p->state_vel_scale[SV_STATE_PROTECTIVE_STOP] == 0.0f, "state_vel_scale doit etre 0 en arret de protection");
    REQ(p->state_eff_scale[SV_STATE_PROTECTIVE_STOP] == 0.0f, "state_eff_scale doit etre 0 en arret de protection");
    REQ(p->state_level_scale[SV_STATE_PROTECTIVE_STOP] == 0.0f, "state_level_scale doit etre 0 en arret de protection");
    REQ(p->state_power_max_w[SV_STATE_PROTECTIVE_STOP] == 0.0f, "state_power_max_w doit etre 0 en arret de protection");

    /* 6. table des défauts */
    for (unsigned f = 0; f < SV_FAULT_COUNT; f++)
        REQ(p->fault_target[f] <= SV_STATE_PROTECTIVE_STOP, "fault_target > 3");
    REQ(p->fault_target[SV_F_COG_SOFT] >= SV_STATE_RESTRICTED, "fault_target[COG_SOFT] doit etre >= RESTREINT (SEC-04)");
    REQ(p->fault_target[SV_F_COG_HARD] >= SV_STATE_CONTROLLED_STOP, "fault_target[COG_HARD] doit etre >= ARRET CONTROLE (SEC-04)");
    {
        static const sv_fault_t must_protect[] = {SV_F_ESTOP, SV_F_ESTOP_DISCREPANCY, SV_F_LOCO_SILENT, SV_F_POWER_FB,
                                                  SV_F_PARAMS, SV_F_INTERNAL, SV_F_CS_TIMEOUT};
        static const sv_fault_t sec08[] = {SV_F_OVERCURRENT_HARD, SV_F_OVERTEMP_CRIT, SV_F_SHOCK, SV_F_TILT_HARD};
        for (size_t i = 0; i < sizeof must_protect / sizeof must_protect[0]; i++)
            REQ(p->fault_target[must_protect[i]] == SV_STATE_PROTECTIVE_STOP,
                "fault_target doit valoir ARRET DE PROTECTION pour ce defaut (SEC-03/SEC-04)");
        for (size_t i = 0; i < sizeof sec08 / sizeof sec08[0]; i++) {
            REQ(p->fault_target[sec08[i]] >= SV_STATE_CONTROLLED_STOP, "fault_target doit etre un etat protecteur (SEC-08)");
            REQ(p->fault_debounce_us[sec08[i]] + 2u * tick <= SV_REQ_PROTECTIVE_LATENCY_US,
                "fault_debounce_us + 2 ticks > 20 ms (SEC-08)");
        }
    }

    /* 7. articulations utilisées */
    for (unsigned j = 0; j < n; j++) {
        const float range = p->joint_pos_max[j] - p->joint_pos_min[j];
        REQ(p->joint_type[j] <= SV_ACT_LEVELS, "joint_type inconnu");
        REQ(p->joint_pos_min[j] < p->joint_pos_max[j], "joint_pos_min/joint_pos_max incoherents");
        REQ(p->joint_margin[j] >= 0.0f && 2.0f * p->joint_margin[j] < range, "joint_margin hors [0, etendue/2)");
        REQ(p->joint_vel_max[j] > 0.0f, "joint_vel_max doit etre > 0");
        REQ(p->joint_eff_max[j] > 0.0f, "joint_eff_max doit etre > 0");
        REQ(p->joint_cur_soft[j] > 0.0f && p->joint_cur_soft[j] <= p->joint_cur_hard[j], "joint_cur_soft/joint_cur_hard incoherents");
        REQ(p->joint_temp_warn[j] < p->joint_temp_crit[j], "joint_temp_warn/joint_temp_crit incoherents");
        if (p->joint_type[j] == SV_ACT_LEVELS)
            REQ(p->joint_level_max[j] >= 1 && p->joint_level_rate[j] > 0.0f, "joint_level_max/joint_level_rate requis (LEVELS)");
    }
    return NULL;
#undef REQ
}

sv_params_status_t sv_params_validate(const sv_params_t *p, const char **why)
{
    const char *r = check(p);
    if (why) *why = r ? r : "";
    return r ? SV_PARAMS_INVALID : SV_PARAMS_OK;
}

sv_params_status_t sv_params_load(const uint8_t *blob, size_t len, const uint8_t *key, size_t keylen,
                                  sv_params_t *out, const char **why)
{
    uint8_t mac[SV_PARAMS_MAC_LEN];
    sv_params_t tmp;
    rd_t r;
    if (why) *why = "";
    if (len != sv_params_blob_size()) { if (why) *why = "taille du bloc"; return SV_PARAMS_BAD_SIZE; }
    /* Le sceau est vérifié AVANT tout décodage : rien de non authentifié n'est interprété. */
    sv_hmac_sha256(key, keylen, blob, len - SV_PARAMS_MAC_LEN, mac);
    if (!sv_ct_equal(mac, blob + len - SV_PARAMS_MAC_LEN, SV_PARAMS_MAC_LEN)) {
        if (why) *why = "sceau HMAC invalide";
        return SV_PARAMS_BAD_MAC;
    }
    r.p = blob; r.n = len - SV_PARAMS_MAC_LEN; r.off = 0; r.ok = true;
    memset(&tmp, 0, sizeof tmp);
#define SV_CONST(a, b)
#define SV_U8(f) tmp.f = (uint8_t)rd_u(&r, 1);
#define SV_U16(f) tmp.f = (uint16_t)rd_u(&r, 2);
#define SV_U32(f) tmp.f = rd_u(&r, 4);
#define SV_F32(f) tmp.f = rd_f32(&r);
#define SV_U8A(f, c) for (size_t i_ = 0; i_ < (c); i_++) tmp.f[i_] = (uint8_t)rd_u(&r, 1);
#define SV_U16A(f, c) for (size_t i_ = 0; i_ < (c); i_++) tmp.f[i_] = (uint16_t)rd_u(&r, 2);
#define SV_U32A(f, c) for (size_t i_ = 0; i_ < (c); i_++) tmp.f[i_] = rd_u(&r, 4);
#define SV_F32A(f, c) for (size_t i_ = 0; i_ < (c); i_++) tmp.f[i_] = rd_f32(&r);
#include "sv/sv_params_fields.def"
#undef SV_CONST
#undef SV_U8
#undef SV_U16
#undef SV_U32
#undef SV_F32
#undef SV_U8A
#undef SV_U16A
#undef SV_U32A
#undef SV_F32A
    if (!r.ok || r.off != r.n) { if (why) *why = "disposition"; return SV_PARAMS_BAD_SIZE; }
    if (tmp.magic != SV_PARAMS_MAGIC || tmp.layout_version != SV_PARAMS_LAYOUT_VERSION) {
        if (why) *why = "magic ou layout_version";
        return SV_PARAMS_BAD_LAYOUT;
    }
    {
        sv_params_status_t st = sv_params_validate(&tmp, why);
        if (st != SV_PARAMS_OK) return st;
    }
    *out = tmp;
    return SV_PARAMS_OK;
}
