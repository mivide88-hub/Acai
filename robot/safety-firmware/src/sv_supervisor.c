/* sv_supervisor.c — superviseur de sécurité A3. Voir sv_supervisor.h pour le modèle d'exécution.
 * Sans allocation, sans état global, sans accès matériel : testable à l'identique sur hôte et sur cible. */
#include <math.h>
#include <string.h>
#include "sv/sv_supervisor.h"

#define CANARY 0xA3C0FFEEu
#define STATUS_PERIOD_US 10000u
#define CLAMP_EVENT_PERIOD_US 100000u
#define REFUSE_EVENT_PERIOD_US 500000u
#define SEQDROP_EVENT_PERIOD_US 100000u

enum { ACK_RELEASING = 0, ACK_ARMED, ACK_PRESSING, ACK_WAIT_RELEASE };
/* Conditions manquantes pour remonter d'un cran (masque de SV_EV_RECOVER_REFUSED) */
enum { RC_FAULTS = 1, RC_STABLE = 2, RC_CS_NOT_COMPLETE = 4, RC_ESTOP_PROOF = 8 };

static uint64_t get_u64(const uint8_t *p)
{
    uint64_t v = 0;
    for (int i = 7; i >= 0; i--) v = (v << 8) | p[i];
    return v;
}

static uint64_t age_us(uint64_t now, uint64_t t) { return now >= t ? now - t : 0u; }
static float absf(float v) { return v < 0.0f ? -v : v; }
static float maxf(float a, float b) { return a > b ? a : b; }

static void push_event(sv_t *s, uint64_t t, uint16_t code, int32_t a, int32_t b)
{
    const uint8_t next = (uint8_t)((s->ev_head + 1u) % SV_EVENT_QUEUE);
    if (next == s->ev_tail) {            /* file pleine : on perd le plus ancien, et on le compte */
        s->ev_tail = (uint8_t)((s->ev_tail + 1u) % SV_EVENT_QUEUE);
        s->ev_lost++;
    }
    s->ev[s->ev_head].t_us = t;
    s->ev[s->ev_head].code = code;
    s->ev[s->ev_head].a = a;
    s->ev[s->ev_head].b = b;
    s->ev_head = next;
}

/* Limiteur d'événements répétitifs : au plus un par période. */
static bool allow_event(uint64_t *last, uint64_t now, uint64_t period)
{
    if (*last != 0 && age_us(now, *last) < period) return false;
    *last = now;
    return true;
}

bool sv_poll_event(sv_t *s, sv_event_t *e)
{
    if (s->ev_head == s->ev_tail) return false;
    *e = s->ev[s->ev_tail];
    s->ev_tail = (uint8_t)((s->ev_tail + 1u) % SV_EVENT_QUEUE);
    return true;
}

void sv_init(sv_t *s, const sv_params_t *p, uint64_t now_us)
{
    memset(s, 0, sizeof *s);
    s->p = p;
    s->state = SV_STATE_PROTECTIVE_STOP;       /* démarrage sûr : puissance coupée jusqu'à acquittement physique */
    s->started = true;
    s->last_tick_us = now_us;
    s->boot_us = now_us;
    s->power_change_us = now_us;
    s->ack_t0_us = now_us;
    s->last_status_us = now_us;
    s->canary = CANARY;
    sv_filter_init(&s->filt);
    if (p == NULL) s->latched |= 1u << SV_F_PARAMS;
}

void sv_attach_blackbox(sv_t *s, sv_bb_t *bb) { s->bb = bb; }

static void transition(sv_t *s, sv_state_t to, uint64_t now, int32_t cause)
{
    const sv_state_t from = s->state;
    if (to == from) return;
    s->state = to;
    push_event(s, now, SV_EV_STATE, (int32_t)from | ((int32_t)to << 8), cause);
    s->recover_until_us = 0;
    s->ok_valid = false;
    if (to == SV_STATE_CONTROLLED_STOP) {
        s->cs_enter_us = now;
        s->cs_still_valid = false;
        s->cs_complete = false;
    }
    if (to == SV_STATE_PROTECTIVE_STOP) sv_filter_reset(&s->filt);
    if (to > from && to >= SV_STATE_CONTROLLED_STOP && s->bb != NULL) sv_bb_trigger(s->bb, now);   /* SEC-10 */
}

static bool seq_newer(uint16_t n, uint16_t last) { return (int16_t)(uint16_t)(n - last) > 0; }

void sv_on_frame(sv_t *s, const sv_frame_t *f, uint64_t now_us)
{
    if (s->p == NULL) return;
    switch (f->type) {
    case SV_MSG_CMD: {
        sv_cmd_t c, filtered;
        sv_filter_result_t r;
        if (s->seq_cmd_ok && !seq_newer(f->seq, s->seq_cmd)) {   /* doublon ou rejeu : ne prouve pas que la boucle tourne */
            s->seq_drops++;
            if (allow_event(&s->last_seqdrop_ev_us, now_us, SEQDROP_EVENT_PERIOD_US)) push_event(s, now_us, SV_EV_SEQ_DROP, SV_MSG_CMD, 0);
            return;
        }
        s->seq_cmd_ok = true;
        s->seq_cmd = f->seq;
        s->loco_seen = true;                                      /* trame fraîche : la boucle de locomotion est vivante */
        s->loco_rx_us = now_us;
        if (!sv_cmd_unpack(f->payload, f->len, &c)) {
            s->filt.consecutive_rejects++;
            s->rejects++;
            push_event(s, now_us, SV_EV_REJECT, SV_REJ_COUNT, 0);
            return;
        }
        r = sv_filter_apply(&s->filt, s->p, s->state, &s->meas, &c, now_us, &filtered);
        if (r.verdict == SV_VERDICT_REJECTED) {
            if (r.reason != SV_REJ_STATE) {      /* en arrêt de protection tout est écarté : ce n'est pas un défaut de la trame */
                s->rejects++;
                push_event(s, now_us, SV_EV_REJECT, (int32_t)r.reason, 0);
            }
        } else if (r.verdict == SV_VERDICT_CLAMPED) {
            s->clamps++;
            if (allow_event(&s->last_clamp_ev_us, now_us, CLAMP_EVENT_PERIOD_US)) {
                push_event(s, now_us, SV_EV_CLAMP, (int32_t)r.clamped_mask, (int32_t)s->clamp_suppressed);
                s->clamp_suppressed = 0;
            } else {
                s->clamp_suppressed++;
            }
        }
        return;
    }
    case SV_MSG_HB_COG: {
        sv_hbcog_t h;
        if (s->seq_cog_ok && !seq_newer(f->seq, s->seq_cog)) { s->seq_drops++; return; }
        s->seq_cog_ok = true;
        s->seq_cog = f->seq;
        if (!sv_hbcog_unpack(f->payload, f->len, &h)) return;
        if (s->cog_ctr_ok && (int32_t)(h.counter - s->cog_ctr) <= 0) { s->seq_drops++; return; }   /* boucle cognitive figée */
        s->cog_ctr_ok = true;
        s->cog_ctr = h.counter;
        s->cog_seen = true;
        s->cog_rx_us = now_us;
        return;
    }
    case SV_MSG_REQ_STATE: {
        unsigned t;
        if (f->len != 1) return;
        t = f->payload[0];
        if (t > (unsigned)SV_STATE_PROTECTIVE_STOP) return;
        if (t > (unsigned)s->state) {                              /* seul un état PLUS restrictif est accepté */
            if (!s->host_req_pending || (sv_state_t)t > s->host_req) s->host_req = (sv_state_t)t;
            s->host_req_pending = true;
        } else if (allow_event(&s->last_hostreq_ev_us, now_us, REFUSE_EVENT_PERIOD_US)) {
            push_event(s, now_us, SV_EV_HOST_REQ_REFUSED, (int32_t)t, 0);
        }
        return;
    }
    case SV_MSG_REQ_RECOVER:
        s->recover_until_us = now_us + s->p->recover_req_ttl_us;
        return;
    case SV_MSG_SYNC:
        if (f->len == 8) {
            s->sync_t1_ns = get_u64(f->payload);
            s->sync_rx_us = now_us;
            s->sync_have = true;
        }
        return;
    default:
        return;
    }
}

/* Acquittement physique : relâché >= ack_min_release, puis maintenu >= ack_hold, une seule impulsion par appui.
 * Un bouton coincé ou court-circuité ne s'arme jamais. */
static bool ack_update(sv_t *s, bool ack, uint64_t now)
{
    const sv_params_t *p = s->p;
    switch (s->ack_phase) {
    case ACK_RELEASING:
        if (ack) s->ack_t0_us = now;
        else if (age_us(now, s->ack_t0_us) >= p->ack_min_release_us) s->ack_phase = ACK_ARMED;
        return false;
    case ACK_ARMED:
        if (ack) { s->ack_phase = ACK_PRESSING; s->ack_t0_us = now; }
        return false;
    case ACK_PRESSING:
        if (!ack) { s->ack_phase = ACK_RELEASING; s->ack_t0_us = now; return false; }
        if (age_us(now, s->ack_t0_us) >= p->ack_hold_us) { s->ack_phase = ACK_WAIT_RELEASE; return true; }
        return false;
    default:
        if (!ack) { s->ack_phase = ACK_RELEASING; s->ack_t0_us = now; }
        return false;
    }
}

/* ARRÊT CONTRÔLÉ : immobilisé (vitesses faibles) et stable (inclinaison sous le seuil souple) pendant cs_stable. */
static void track_cs(sv_t *s, const sv_meas_t *m, uint64_t now)
{
    const sv_params_t *p = s->p;
    bool still = m->imu_valid && isfinite(m->roll) && isfinite(m->pitch) &&
                 maxf(absf(m->roll), absf(m->pitch)) <= p->tilt_soft_rad;
    for (unsigned j = 0; j < p->n_joints && still; j++)
        if (!(m->joint_valid[j] && isfinite(m->vel[j]) && absf(m->vel[j]) <= p->stop_vel_thresh)) still = false;
    if (still) {
        if (!s->cs_still_valid) { s->cs_still_valid = true; s->cs_still_since_us = now; }
        s->cs_complete = age_us(now, s->cs_still_since_us) >= p->cs_stable_us;
    } else {
        s->cs_still_valid = false;
        s->cs_complete = false;
    }
}

/* Conditions qui manquent pour remonter de l'état courant vers tgt (0 = remontée possible). */
static unsigned missing_for(const sv_t *s, uint64_t now, sv_state_t tgt)
{
    const sv_params_t *p = s->p;
    unsigned miss = 0;
    if (!s->ok_valid) miss |= RC_FAULTS;
    else if (age_us(now, s->ok_since_us) < p->recover_stable_us) miss |= RC_STABLE;
    if (s->state == SV_STATE_CONTROLLED_STOP && !s->cs_complete) miss |= RC_CS_NOT_COMPLETE;
    if (tgt == SV_STATE_NOMINAL && p->require_estop_proof && !s->estop_proof_ok) miss |= RC_ESTOP_PROOF;
    return miss;
}

static void bb_sample(sv_t *s, const sv_outputs_t *out, uint64_t now)
{
    const sv_params_t *p = s->p;
    const sv_meas_t *m = &s->meas;
    sv_bb_rec_t r;
    memset(&r, 0, sizeof r);
    r.t_ms = (uint32_t)(now / 1000u);
    r.faults = s->live;
    r.state = (uint8_t)s->state;
    r.flags = (uint8_t)((s->power_allow ? 1u : 0u) | (s->rail_prev ? 2u : 0u) | (s->cs_complete ? 4u : 0u) |
                        (s->estop_prev ? 8u : 0u) | (out->cmd_valid ? 16u : 0u));
    r.vbus = m->vbus;
    for (unsigned j = 0; j < p->n_joints; j++) {
        r.max_cur = maxf(r.max_cur, absf(m->cur[j]));
        r.max_temp = j == 0 ? m->temp[j] : maxf(r.max_temp, m->temp[j]);
        if (out->cmd_valid) r.max_eff_cmd = maxf(r.max_eff_cmd, out->cmd.j[j].eff_cap);
    }
    r.tilt = maxf(absf(m->roll), absf(m->pitch));
    r.accel = m->accel_mag;
    r.age_loco_ms = s->loco_seen ? (uint16_t)(age_us(now, s->loco_rx_us) / 1000u > 65535u ? 65535u : age_us(now, s->loco_rx_us) / 1000u) : 65535u;
    r.age_cog_ms = s->cog_seen ? (uint16_t)(age_us(now, s->cog_rx_us) / 1000u > 65535u ? 65535u : age_us(now, s->cog_rx_us) / 1000u) : 65535u;
    sv_bb_record(s->bb, now, &r);
}

void sv_step(sv_t *s, const sv_inputs_t *in, sv_outputs_t *out)
{
    const sv_params_t *p = s->p;
    const uint64_t now = in->now_us;
    const sv_meas_t *m = &in->meas;
    bool cond[SV_FAULT_COUNT];
    uint32_t live = 0, prot_mask = 0, active;
    uint64_t dt = 0;
    bool backwards = false, tightened = false, changed = false;
    bool estop, rail, test_window = false, cut_overdue = false, pulse;
    sv_state_t req = SV_STATE_NOMINAL, target;
    int32_t cause = 0;

    memset(out, 0, sizeof *out);
    out->wdt_ok = (s->canary == CANARY) && ((unsigned)s->state <= (unsigned)SV_STATE_PROTECTIVE_STOP);
    if (p == NULL) {                                   /* repli : paramètres absents -> arrêt de protection définitif */
        out->state = SV_STATE_PROTECTIVE_STOP;
        out->brake_engage = true;
        return;
    }
    if ((unsigned)s->state > (unsigned)SV_STATE_PROTECTIVE_STOP) {   /* état corrompu : repli sûr et défaut verrouillé */
        s->state = SV_STATE_PROTECTIVE_STOP;
        s->latched |= 1u << SV_F_INTERNAL;
        out->wdt_ok = false;
    }
    if (now < s->last_tick_us) backwards = true;
    else dt = now - s->last_tick_us;
    s->last_tick_us = now;
    s->tick++;
    s->meas = *m;

    if (s->state == SV_STATE_CONTROLLED_STOP) track_cs(s, m, now);

    /* ---- arrêt d'urgence et épreuve du chemin matériel (SEC-05) ---- */
    estop = in->estop_ch[0] || in->estop_ch[1];
    rail = in->power_rail_on;
    if (estop && !s->estop_prev) {
        s->estop_edge_us = now;
        s->estop_measuring = s->rail_prev && s->power_allow;      /* il faut de la puissance à couper */
        s->estop_armed = in->estop_test_arm;
        s->estop_fail_reported = false;
    }
    if (s->estop_measuring) {
        const uint64_t el = age_us(now, s->estop_edge_us);
        if (!rail) {
            s->estop_measuring = false;
            /* Crédité seulement si la clé d'épreuve était armée ET si le firmware n'avait pas déjà coupé lui-même :
             * sinon la coupure observée ne prouve rien sur le chemin matériel indépendant. */
            const bool credited = s->estop_armed && s->power_allow;
            if (el <= p->estop_cut_max_us) {
                if (credited) s->estop_proof_ok = true;
                push_event(s, now, SV_EV_ESTOP_CUT_MEASURED, (int32_t)el, credited ? 1 : 0);
            } else if (!s->estop_fail_reported) {
                s->estop_fail_reported = true;
                push_event(s, now, SV_EV_ESTOP_CUT_FAIL, (int32_t)el, 0);
            }
        } else if (el > p->estop_cut_max_us) {
            cut_overdue = true;
            if (!s->estop_fail_reported) {
                s->estop_fail_reported = true;
                push_event(s, now, SV_EV_ESTOP_CUT_FAIL, (int32_t)el, 0);
            }
        } else {
            test_window = s->estop_armed;    /* épreuve : le firmware laisse le chemin matériel agir <= estop_cut_max */
        }
    }
    if (!estop) s->estop_measuring = false;

    /* ---- conditions instantanées ---- */
    memset(cond, 0, sizeof cond);
    cond[SV_F_ESTOP] = estop && !test_window;
    cond[SV_F_ESTOP_DISCREPANCY] = in->estop_ch[0] != in->estop_ch[1];
    {
        const uint64_t al = s->loco_seen ? age_us(now, s->loco_rx_us) : UINT64_MAX;
        const uint64_t ac = s->cog_seen ? age_us(now, s->cog_rx_us) : UINT64_MAX;
        cond[SV_F_LOCO_SILENT] = al > p->loco_timeout_us;
        cond[SV_F_COG_SOFT] = ac > p->cog_soft_us;
        cond[SV_F_COG_HARD] = ac > p->cog_hard_us;
    }
    cond[SV_F_CMD_INVALID] = s->filt.consecutive_rejects >= p->max_consecutive_rejects;
    {
        bool invalid = !m->vbus_valid || !isfinite(m->vbus) || !m->imu_valid;
        bool oc_hard = false, oc_soft = false, ot_warn = false, ot_crit = false;
        for (unsigned j = 0; j < p->n_joints; j++) {
            float c;
            if (!m->joint_valid[j] || !isfinite(m->cur[j]) || !isfinite(m->temp[j]) || !isfinite(m->pos[j]) ||
                !isfinite(m->vel[j])) { invalid = true; continue; }
            c = absf(m->cur[j]);
            if (c > p->joint_cur_hard[j]) oc_hard = true;
            if (c > p->joint_cur_soft[j]) oc_soft = true;
            if (m->temp[j] >= p->joint_temp_crit[j]) ot_crit = true;
            if (m->temp[j] >= p->joint_temp_warn[j]) ot_warn = true;
        }
        if (m->imu_valid && !(isfinite(m->roll) && isfinite(m->pitch) && isfinite(m->gyro_mag) && isfinite(m->accel_mag)))
            invalid = true;
        cond[SV_F_MEAS_INVALID] = invalid;
        cond[SV_F_OVERCURRENT_HARD] = oc_hard;
        cond[SV_F_OVERCURRENT_SOFT] = oc_soft;
        cond[SV_F_OVERTEMP_WARN] = ot_warn;
        cond[SV_F_OVERTEMP_CRIT] = ot_crit;
        if (m->vbus_valid && isfinite(m->vbus)) {
            cond[SV_F_UNDERVOLT_WARN] = m->vbus < p->vbus_warn_v;
            cond[SV_F_UNDERVOLT_CRIT] = m->vbus < p->vbus_crit_v;
        }
        if (m->imu_valid && isfinite(m->roll) && isfinite(m->pitch) && isfinite(m->gyro_mag) && isfinite(m->accel_mag)) {
            const float tilt = maxf(absf(m->roll), absf(m->pitch));
            cond[SV_F_TILT_SOFT] = tilt > p->tilt_soft_rad;
            cond[SV_F_TILT_HARD] = tilt > p->tilt_hard_rad || m->gyro_mag > p->rate_hard_rad_s;
            cond[SV_F_SHOCK] = m->accel_mag > p->shock_accel_ms2;
        }
    }
    if (!s->power_allow) cond[SV_F_POWER_FB] = rail && age_us(now, s->power_change_us) > p->power_off_timeout_us;
    else cond[SV_F_POWER_FB] = !estop && !rail && age_us(now, s->power_change_us) > p->power_on_timeout_us;
    if (cut_overdue) cond[SV_F_POWER_FB] = true;
    cond[SV_F_INTERNAL] = backwards || (s->tick > 1u && dt > p->tick_overrun_us);
    cond[SV_F_CS_TIMEOUT] = s->state == SV_STATE_CONTROLLED_STOP && !s->cs_complete &&
                            age_us(now, s->cs_enter_us) > p->cs_timeout_us;
    s->estop_prev = estop;
    s->rail_prev = rail;

    /* ---- antirebond, verrouillage, état exigé ---- */
    for (unsigned k = 0; k < SV_FAULT_COUNT; k++) {
        if (cond[k]) s->acc_us[k] += dt;
        else s->acc_us[k] = 0;
        if (cond[k] && s->acc_us[k] >= p->fault_debounce_us[k]) live |= 1u << k;
        if (p->fault_target[k] == SV_STATE_PROTECTIVE_STOP) prot_mask |= 1u << k;
    }
    s->live = live;
    s->latched |= live & prot_mask;                  /* les défauts « arrêt de protection » restent jusqu'à acquittement */
    active = live | s->latched;
    for (unsigned k = 0; k < SV_FAULT_COUNT; k++) {
        if ((active & (1u << k)) && p->fault_target[k] > req) { req = (sv_state_t)p->fault_target[k]; cause = (int32_t)k; }
    }

    /* ---- escalade : toujours possible, immédiate, jamais refusée (SEC-03) ---- */
    target = req;
    if (s->host_req_pending) {
        if (s->host_req > s->state && s->host_req > target) { target = s->host_req; cause = SV_CAUSE_HOST; }
        s->host_req_pending = false;
    }
    if (target > s->state) {
        transition(s, target, now, cause);
        tightened = true;
        changed = true;
    }

    /* ---- sortie de l'arrêt de protection : acquittement physique + conditions vérifiées ---- */
    pulse = ack_update(s, in->ack, now);
    if (pulse && !tightened && s->state == SV_STATE_PROTECTIVE_STOP) {
        sv_state_t req2 = SV_STATE_NOMINAL;
        s->latched &= live;                           /* on purge les verrous dont la cause a disparu */
        active = live | s->latched;
        for (unsigned k = 0; k < SV_FAULT_COUNT; k++)
            if ((active & (1u << k)) && p->fault_target[k] > req2) req2 = (sv_state_t)p->fault_target[k];
        if (req2 <= SV_STATE_CONTROLLED_STOP) {
            transition(s, SV_STATE_CONTROLLED_STOP, now, SV_CAUSE_ACK);   /* on ne repart jamais directement en NOMINAL */
            changed = true;
        } else {
            push_event(s, now, SV_EV_ACK_REFUSED, (int32_t)req2, 0);
        }
    }

    /* ---- remontée d'un cran, à la demande, sous conditions (EXE-07 : l'exécutif revalide avant de demander) ---- */
    if (!changed && (s->state == SV_STATE_RESTRICTED || s->state == SV_STATE_CONTROLLED_STOP)) {
        const sv_state_t tgt = (sv_state_t)((unsigned)s->state - 1u);
        if (req <= tgt) {
            if (!s->ok_valid) { s->ok_valid = true; s->ok_since_us = now; }
        } else {
            s->ok_valid = false;
        }
        if (now < s->recover_until_us) {
            const unsigned miss = missing_for(s, now, tgt);
            if (miss == 0) {
                transition(s, tgt, now, SV_CAUSE_RECOVER);
                s->recover_until_us = 0;
            } else if (allow_event(&s->last_recover_ev_us, now, REFUSE_EVENT_PERIOD_US)) {
                push_event(s, now, SV_EV_RECOVER_REFUSED, (int32_t)miss, 0);
            }
        }
    } else if (!changed) {
        s->ok_valid = false;
    }

    /* ---- sorties ---- */
    out->state = s->state;
    {
        const bool allow = s->state != SV_STATE_PROTECTIVE_STOP;
        if (allow != s->power_allow) { s->power_allow = allow; s->power_change_us = now; }
        out->power_allow = allow;
        if (!allow) {
            out->brake_engage = p->protection_policy == SV_POLICY_CUT_BRAKE || p->protection_policy == SV_POLICY_CUT_BRAKE_DAMP;
            out->damp_enable = p->protection_policy == SV_POLICY_CUT_DAMP || p->protection_policy == SV_POLICY_CUT_BRAKE_DAMP;
        }
    }
    /* La commande transmise est resserrée À CHAQUE TICK sous l'enveloppe courante (état, température, tension) :
     * elle ne peut jamais dépasser les limites du moment, même si aucune trame fraîche n'est arrivée. */
    out->cmd_valid = false;
    if (s->state != SV_STATE_PROTECTIVE_STOP &&
        sv_filter_retighten(&s->filt, p, s->state, &s->meas, now, &out->cmd)) {
        out->cmd_valid = age_us(now, s->filt.last_accept_us) <= (uint64_t)out->cmd.validity_ms * 1000u;
    }
    if (age_us(now, s->last_status_us) >= STATUS_PERIOD_US) {
        out->status_due = true;
        s->last_status_us = now;
    }
    if (s->bb != NULL && sv_bb_due(s->bb, now)) bb_sample(s, out, now);
}

void sv_status(const sv_t *s, uint64_t now_us, sv_status_t *st)
{
    uint64_t al, ac;
    memset(st, 0, sizeof *st);
    st->state = (uint8_t)s->state;
    st->flags = (uint8_t)((s->power_allow ? SV_ST_POWER_ALLOW : 0u) | (s->rail_prev ? SV_ST_POWER_RAIL : 0u) |
                          (s->cs_complete ? SV_ST_CS_COMPLETE : 0u) | (s->estop_proof_ok ? SV_ST_ESTOP_PROOF : 0u) |
                          (s->p != NULL ? SV_ST_PARAMS_OK : 0u) | (s->estop_prev ? SV_ST_ESTOP_ACTIVE : 0u) |
                          ((s->bb != NULL && s->bb->mode == SV_BB_DUMP) ? SV_ST_BB_DUMPING : 0u));
    if (s->p != NULL && (s->state == SV_STATE_RESTRICTED || s->state == SV_STATE_CONTROLLED_STOP) &&
        missing_for(s, now_us, (sv_state_t)((unsigned)s->state - 1u)) == 0)
        st->flags |= SV_ST_RECOVER_READY;
    st->faults_live = s->live;
    st->faults_latched = s->latched;
    al = s->loco_seen ? age_us(now_us, s->loco_rx_us) / 1000u : 65535u;
    ac = s->cog_seen ? age_us(now_us, s->cog_rx_us) / 1000u : 65535u;
    st->age_loco_ms = (uint16_t)(al > 65535u ? 65535u : al);
    st->age_cog_ms = (uint16_t)(ac > 65535u ? 65535u : ac);
    st->vbus = s->meas.vbus;
    st->tick = s->tick;
    st->clamps = s->clamps;
    st->rejects = s->rejects;
    st->seq_drops = s->seq_drops;
    st->crc_errors = (uint16_t)s->crc_errors_ext;
    if (s->sync_have) {
        st->sync_echo_t1_ns = s->sync_t1_ns;
        st->sync_rx_us = s->sync_rx_us;
    }
    st->sync_tx_us = now_us;
}
