/* sv_filter.h — filtre de commande du superviseur A3 (SEC-02).
 * Toute commande bas niveau vers les actionneurs le traverse. Il sature (valeur hors enveloppe) ou rejette
 * (trame incohérente) et publie l'événement. Enveloppe = limites articulaires, type d'actionneur, état de
 * sécurité, température, sous-tension et budget de puissance du corps. */
#ifndef SV_FILTER_H
#define SV_FILTER_H

#include "sv/sv_params.h"
#include "sv/sv_types.h"

typedef enum { SV_VERDICT_PASS = 0, SV_VERDICT_CLAMPED, SV_VERDICT_REJECTED } sv_verdict_t;

typedef enum {
    SV_REJ_NONE = 0,
    SV_REJ_NAN,        /* valeur non finie */
    SV_REJ_MODE,       /* mode différent du type configuré pour l'articulation */
    SV_REJ_COUNT,      /* nombre d'articulations différent de n_joints */
    SV_REJ_VALIDITY,   /* péremption nulle ou supérieure au maximum */
    SV_REJ_NOREF,      /* aucune référence de position (ni dernière consigne, ni mesure valide) */
    SV_REJ_STATE       /* arrêt de protection : aucune commande n'est transmise */
} sv_reject_reason_t;

typedef struct {
    sv_verdict_t verdict;
    sv_reject_reason_t reason;
    uint16_t clamped_mask;      /* bit j : articulation j modifiée par le filtre */
} sv_filter_result_t;

typedef struct {
    float last_sp[SV_MAX_JOINTS];
    uint16_t last_level[SV_MAX_JOINTS];
    bool have_last;
    uint64_t last_accept_us;
    sv_cmd_t last_out;
    bool last_out_valid;
    uint32_t consecutive_rejects;
    uint32_t n_clamped, n_rejected;
} sv_filter_t;

void sv_filter_init(sv_filter_t *f);
/* Oublie la dernière consigne (entrée en arrêt de protection) : la prochaine commande repart de la mesure. */
void sv_filter_reset(sv_filter_t *f);

/* Filtre une commande. out est toujours renseigné : commande filtrée, dernière sortie acceptée resserrée sous
 * l'état courant (rejet avec historique), ou commande neutre (aucun effort). */
sv_filter_result_t sv_filter_apply(sv_filter_t *f, const sv_params_t *p, sv_state_t st, const sv_meas_t *m,
                                   const sv_cmd_t *in, uint64_t now_us, sv_cmd_t *out);

/* Resserre la dernière sortie acceptée sous les limites d'un nouvel état (à chaque escalade).
 * Retourne false s'il n'y a rien à resserrer. */
bool sv_filter_retighten(sv_filter_t *f, const sv_params_t *p, sv_state_t st, const sv_meas_t *m,
                         uint64_t now_us, sv_cmd_t *out);

#endif
