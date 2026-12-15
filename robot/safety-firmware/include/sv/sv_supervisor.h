/* sv_supervisor.h — superviseur de sécurité A3 : machine à quatre états, défauts, battements, acquittement
 * physique, récupération, épreuve de l'arrêt d'urgence, filtre de commande (SEC-01 à SEC-10).
 *
 * Conception : fonction pure de ses entrées. Le port appelle sv_on_frame() à chaque trame reçue puis sv_step()
 * à chaque tick (>= 1 kHz) avec des entrées échantillonnées, et applique les sorties. Aucune allocation, aucun
 * accès matériel, aucune dépendance à un système d'exploitation : le même code tourne sur banc d'essai (tests)
 * et sur le microcontrôleur. Principe : le logiciel hôte ne peut que RESSERRER l'état ; la remontée est
 * décidée ici, d'un cran à la fois, sous conditions vérifiées (SEC-03). */
#ifndef SV_SUPERVISOR_H
#define SV_SUPERVISOR_H

#include "sv/sv_blackbox.h"
#include "sv/sv_filter.h"
#include "sv/sv_link.h"
#include "sv/sv_params.h"
#include "sv/sv_types.h"

typedef struct {
    const sv_params_t *p;           /* lecture seule ; NULL = repli : arrêt de protection définitif */
    sv_state_t state;
    uint32_t live, latched;         /* défauts actifs / verrouillés (cibles ARRÊT DE PROTECTION) */
    uint64_t acc_us[SV_FAULT_COUNT];
    bool started;
    uint64_t last_tick_us, boot_us;
    uint32_t tick;
    bool loco_seen, cog_seen;
    uint64_t loco_rx_us, cog_rx_us;
    bool seq_cmd_ok, seq_cog_ok, cog_ctr_ok;
    uint16_t seq_cmd, seq_cog;
    uint32_t cog_ctr;
    uint8_t ack_phase;
    uint64_t ack_t0_us;
    bool host_req_pending;
    sv_state_t host_req;
    uint64_t recover_until_us;
    bool ok_valid;
    uint64_t ok_since_us;
    uint64_t cs_enter_us, cs_still_since_us;
    bool cs_still_valid, cs_complete;
    bool power_allow, rail_prev;
    uint64_t power_change_us;
    bool estop_prev, estop_measuring, estop_armed, estop_fail_reported, estop_proof_ok;
    uint64_t estop_edge_us;
    sv_filter_t filt;
    sv_meas_t meas;
    bool sync_have;
    uint64_t sync_t1_ns, sync_rx_us;
    uint16_t clamps, rejects, seq_drops;
    uint32_t crc_errors_ext;        /* recopié par le port depuis le décodeur de trames */
    sv_event_t ev[SV_EVENT_QUEUE];
    uint8_t ev_head, ev_tail;
    uint16_t ev_lost;
    uint64_t last_clamp_ev_us, last_hostreq_ev_us, last_recover_ev_us, last_seqdrop_ev_us;
    uint32_t clamp_suppressed;
    sv_bb_t *bb;
    uint64_t last_status_us;
    uint32_t canary;
} sv_t;

void sv_init(sv_t *s, const sv_params_t *p, uint64_t now_us);
void sv_attach_blackbox(sv_t *s, sv_bb_t *bb);
void sv_on_frame(sv_t *s, const sv_frame_t *f, uint64_t now_us);
void sv_step(sv_t *s, const sv_inputs_t *in, sv_outputs_t *out);
bool sv_poll_event(sv_t *s, sv_event_t *ev);
void sv_status(const sv_t *s, uint64_t now_us, sv_status_t *st);

#endif
