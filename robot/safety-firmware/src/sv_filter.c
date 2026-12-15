/* sv_filter.c — filtre de commande du superviseur (SEC-02). Sans allocation, sans état global. */
#include <math.h>
#include <string.h>
#include "sv/sv_filter.h"

/* Pas de temps maximal pour limiter les variations de consigne : après une pause, la consigne ne peut pas
 * « rattraper » plus de 20 ms de course à vitesse maximale. */
#define DT_MAX_S 0.02f
#define DT_MAX_US 20000u

typedef struct {
    float pos_lo, pos_hi, vel, eff;
    uint16_t level_max;
} lim_t;

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static float absf(float v) { return v < 0.0f ? -v : v; }
static float maxf(float a, float b) { return a > b ? a : b; }

static void neutral_cmd(sv_cmd_t *c, const sv_params_t *p)
{
    memset(c, 0, sizeof *c);
    c->n = (uint8_t)p->n_joints;
    c->validity_ms = (uint16_t)p->cmd_validity_max_ms;
    for (unsigned j = 0; j < p->n_joints; j++) c->j[j].mode = p->joint_type[j];
}

/* Enveloppe d'une articulation : butées utiles, plafonds de vitesse et d'effort, niveaux de recrutement. */
static lim_t limits_for(const sv_params_t *p, sv_state_t st, unsigned j, const sv_meas_t *m)
{
    lim_t l;
    float d_temp, d_volt;
    if (m->joint_valid[j] && isfinite(m->temp[j]))
        d_temp = clampf((p->joint_temp_crit[j] - m->temp[j]) / (p->joint_temp_crit[j] - p->joint_temp_warn[j]), 0.0f, 1.0f);
    else
        d_temp = p->meas_invalid_scale;
    if (m->vbus_valid && isfinite(m->vbus))
        d_volt = clampf((m->vbus - p->vbus_crit_v) / (p->vbus_warn_v - p->vbus_crit_v), 0.0f, 1.0f);
    else
        d_volt = p->meas_invalid_scale;
    l.pos_lo = p->joint_pos_min[j] + p->joint_margin[j];
    l.pos_hi = p->joint_pos_max[j] - p->joint_margin[j];
    l.vel = p->joint_vel_max[j] * p->state_vel_scale[st];
    l.eff = p->joint_eff_max[j] * p->state_eff_scale[st] * d_temp * d_volt;
    l.level_max = (uint16_t)((float)p->joint_level_max[j] * p->state_level_scale[st]);
    return l;
}

static sv_reject_reason_t validate(const sv_params_t *p, const sv_filter_t *f, const sv_meas_t *m, const sv_cmd_t *in)
{
    if (in->n != p->n_joints) return SV_REJ_COUNT;
    if (in->validity_ms == 0 || in->validity_ms > p->cmd_validity_max_ms) return SV_REJ_VALIDITY;
    for (unsigned j = 0; j < in->n; j++) {
        const sv_jcmd_t *x = &in->j[j];
        if (x->mode != p->joint_type[j]) return SV_REJ_MODE;
        if (!isfinite(x->sp) || !isfinite(x->vel_cap) || !isfinite(x->eff_cap)) return SV_REJ_NAN;
        if (x->mode == SV_ACT_POSITION && !f->have_last && !(m->joint_valid[j] && isfinite(m->pos[j]))) return SV_REJ_NOREF;
    }
    return SV_REJ_NONE;
}

/* Ramène c dans l'enveloppe de l'état st. Retourne le masque des articulations modifiées. */
static uint16_t apply_limits(const sv_filter_t *f, const sv_params_t *p, sv_state_t st, const sv_meas_t *m,
                             sv_cmd_t *c, uint64_t now_us)
{
    uint16_t mask = 0;
    float dt = DT_MAX_S, ptot = 0.0f;
    if (f->have_last) {
        uint64_t d = now_us - f->last_accept_us;
        dt = d >= DT_MAX_US ? DT_MAX_S : (float)d * 1e-6f;
    }
    for (unsigned j = 0; j < c->n; j++) {
        sv_jcmd_t *x = &c->j[j];
        const lim_t l = limits_for(p, st, j, m);
        const sv_jcmd_t o = *x;
        const bool pos_ok = m->joint_valid[j] && isfinite(m->pos[j]);
        const bool at_hi = pos_ok && m->pos[j] >= l.pos_hi, at_lo = pos_ok && m->pos[j] <= l.pos_lo;
        float pw;
        switch (x->mode) {
        case SV_ACT_POSITION: {
            const float ref = f->have_last ? f->last_sp[j] : clampf(m->pos[j], l.pos_lo, l.pos_hi);
            const float step = l.vel * dt;
            x->sp = clampf(clampf(x->sp, l.pos_lo, l.pos_hi), ref - step, ref + step);
            x->vel_cap = clampf(x->vel_cap, 0.0f, l.vel);
            x->eff_cap = clampf(x->eff_cap, 0.0f, l.eff);
            x->level = 0;
            pw = x->eff_cap * x->vel_cap;
            break;
        }
        case SV_ACT_VELOCITY: {
            float sp = clampf(x->sp, -l.vel, l.vel);
            if ((at_hi && sp > 0.0f) || (at_lo && sp < 0.0f)) sp = 0.0f;   /* ne jamais pousser dans la butée */
            x->sp = sp;
            x->vel_cap = clampf(x->vel_cap, 0.0f, l.vel);
            x->eff_cap = clampf(x->eff_cap, 0.0f, l.eff);
            x->level = 0;
            pw = x->eff_cap * maxf(absf(x->sp), x->vel_cap);
            break;
        }
        case SV_ACT_EFFORT: {
            float sp = clampf(x->sp, -l.eff, l.eff);
            if ((at_hi && sp > 0.0f) || (at_lo && sp < 0.0f)) sp = 0.0f;
            x->sp = sp;
            x->vel_cap = clampf(x->vel_cap, 0.0f, l.vel);
            x->eff_cap = clampf(x->eff_cap, 0.0f, l.eff);
            x->level = 0;
            pw = maxf(absf(x->sp), x->eff_cap) * x->vel_cap;
            break;
        }
        default: {   /* SV_ACT_LEVELS */
            const uint16_t ref = f->have_last ? f->last_level[j] : 0u;
            uint16_t lvl = x->level;
            uint16_t step = (uint16_t)(p->joint_level_rate[j] * dt + 0.999999f);
            uint16_t hi, lo;
            if (step < 1u) step = 1u;
            hi = (uint16_t)((uint32_t)ref + step > 65535u ? 65535u : (uint32_t)ref + step);
            lo = ref > step ? (uint16_t)(ref - step) : 0u;
            if (lvl > hi) lvl = hi;
            if (lvl < lo) lvl = lo;
            if (lvl > l.level_max) lvl = l.level_max;   /* la limite d'état l'emporte, même vers le bas */
            x->level = lvl;
            x->sp = 0.0f;
            x->vel_cap = clampf(x->vel_cap, 0.0f, l.vel);
            x->eff_cap = clampf(x->eff_cap, 0.0f, l.eff);
            pw = x->eff_cap * x->vel_cap;
            break;
        }
        }
        ptot += pw;
        if (x->sp != o.sp || x->vel_cap != o.vel_cap || x->eff_cap != o.eff_cap || x->level != o.level)
            mask = (uint16_t)(mask | (1u << j));
    }
    {   /* budget de puissance du corps (énergie selon l'état de sécurité) */
        const float pmax = p->state_power_max_w[st];
        if (ptot > pmax) {
            const float k = pmax > 0.0f ? pmax / ptot : 0.0f;
            for (unsigned j = 0; j < c->n; j++) {
                c->j[j].eff_cap *= k;
                if (c->j[j].mode == SV_ACT_EFFORT) c->j[j].sp *= k;
            }
            mask = (uint16_t)((1u << c->n) - 1u);
        }
    }
    return mask;
}

static void remember(sv_filter_t *f, const sv_cmd_t *out, uint64_t now_us)
{
    for (unsigned j = 0; j < out->n; j++) {
        f->last_sp[j] = out->j[j].sp;
        f->last_level[j] = out->j[j].level;
    }
    f->have_last = true;
    f->last_accept_us = now_us;
    f->last_out = *out;
    f->last_out_valid = true;
}

void sv_filter_init(sv_filter_t *f) { memset(f, 0, sizeof *f); }

void sv_filter_reset(sv_filter_t *f)
{
    f->have_last = false;
    f->last_out_valid = false;
    f->last_accept_us = 0;
    f->consecutive_rejects = 0;
}

sv_filter_result_t sv_filter_apply(sv_filter_t *f, const sv_params_t *p, sv_state_t st, const sv_meas_t *m,
                                   const sv_cmd_t *in, uint64_t now_us, sv_cmd_t *out)
{
    sv_filter_result_t r;
    r.verdict = SV_VERDICT_PASS;
    r.reason = SV_REJ_NONE;
    r.clamped_mask = 0;
    if (st == SV_STATE_PROTECTIVE_STOP) {            /* aucune commande n'est transmise ; pas la faute de l'émetteur */
        r.verdict = SV_VERDICT_REJECTED;
        r.reason = SV_REJ_STATE;
        neutral_cmd(out, p);
        return r;
    }
    r.reason = validate(p, f, m, in);
    if (r.reason != SV_REJ_NONE) {
        r.verdict = SV_VERDICT_REJECTED;
        f->n_rejected++;
        f->consecutive_rejects++;
        if (f->last_out_valid) {                      /* tient la dernière consigne, resserrée sous l'état courant */
            *out = f->last_out;
            (void)apply_limits(f, p, st, m, out, f->last_accept_us);
        } else {
            neutral_cmd(out, p);
        }
        return r;
    }
    *out = *in;
    r.clamped_mask = apply_limits(f, p, st, m, out, now_us);
    if (r.clamped_mask != 0) {
        r.verdict = SV_VERDICT_CLAMPED;
        f->n_clamped++;
    }
    remember(f, out, now_us);
    f->consecutive_rejects = 0;
    return r;
}

bool sv_filter_retighten(sv_filter_t *f, const sv_params_t *p, sv_state_t st, const sv_meas_t *m,
                         uint64_t now_us, sv_cmd_t *out)
{
    (void)now_us;
    if (!f->last_out_valid) return false;
    if (st == SV_STATE_PROTECTIVE_STOP) {
        sv_filter_reset(f);
        neutral_cmd(out, p);
        return false;
    }
    *out = f->last_out;
    (void)apply_limits(f, p, st, m, out, f->last_accept_us);
    for (unsigned j = 0; j < out->n; j++) {
        f->last_sp[j] = out->j[j].sp;
        f->last_level[j] = out->j[j].level;
    }
    f->last_out = *out;
    return true;
}
