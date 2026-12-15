/* sv_blackbox.h — boîte noire (SEC-10) : à chaque passage vers ARRÊT CONTRÔLÉ ou pire, les 60 dernières
 * secondes de données de sécurité (plus une courte queue) sont écrites durablement, en deux emplacements
 * alternés pour qu'une coupure en cours d'écriture ne détruise jamais la sauvegarde précédente.
 * L'écriture est cadencée par sv_bb_pump() (budget d'octets par appel) : elle ne bloque jamais la boucle 1 kHz. */
#ifndef SV_BLACKBOX_H
#define SV_BLACKBOX_H

#include "sv/sv_types.h"

typedef struct {
    uint32_t t_ms;
    uint32_t faults;
    uint8_t state, flags, rsv0, rsv1;
    float vbus, max_cur, max_temp, tilt, accel;
    uint16_t age_loco_ms, age_cog_ms;
    float max_eff_cmd;
} sv_bb_rec_t;

#define SV_BB_REC_SIZE 40u
#define SV_BB_PRE_N (SV_BB_RATE_HZ * SV_BB_PRE_S)
#define SV_BB_POST_N (SV_BB_RATE_HZ * SV_BB_POST_S)
#define SV_BB_POST_MAX_N (SV_BB_RATE_HZ * SV_BB_POST_MAX_S)
#define SV_BB_CAP (SV_BB_PRE_N + SV_BB_POST_MAX_N)
#define SV_BB_HEADER_SIZE 32u
#define SV_BB_TRAILER_SIZE 8u
#define SV_BB_SLOT_SIZE (SV_BB_HEADER_SIZE + SV_BB_CAP * SV_BB_REC_SIZE + SV_BB_TRAILER_SIZE)
#define SV_BB_MAGIC 0x31424253u      /* "SBB1" */
#define SV_BB_MAGIC_END 0x444E4542u  /* "BEND" */

typedef enum { SV_BB_RUN = 0, SV_BB_POST, SV_BB_DUMP } sv_bb_mode_t;
typedef enum { SV_BB_PUMP_IDLE = 0, SV_BB_PUMP_BUSY, SV_BB_PUMP_DONE, SV_BB_PUMP_ERROR } sv_bb_pump_t;

/* Stockage non volatil fourni par le port. Valeurs de retour : 0 = fait, 1 = occupé (réessayer), < 0 = erreur. */
typedef struct {
    int (*erase)(void *ctx, uint32_t offset, uint32_t len);
    int (*write)(void *ctx, uint32_t offset, const void *data, uint32_t len);
    int (*read)(void *ctx, uint32_t offset, void *data, uint32_t len);
    void *ctx;
} sv_nv_t;

typedef struct {
    sv_bb_rec_t rec[SV_BB_CAP];
    uint32_t total;                 /* échantillons enregistrés depuis l'init = index absolu du prochain */
    uint64_t last_sample_us;
    bool have_sample;
    sv_bb_mode_t mode;
    uint32_t trig_n, post_left, post_deadline_n;
    uint64_t trigger_t_us;
    uint32_t dump_first_n, dump_count, dump_pos;
    uint32_t dump_seq;              /* numéro de la prochaine sauvegarde (>= 1) */
    int8_t last_valid_slot;         /* -1 : aucune sauvegarde valide connue */
    uint32_t last_valid_seq;
    uint8_t phase, slot;
    uint32_t crc;
    uint32_t trigger_count, dumps_done, dumps_aborted, nv_errors;
} sv_bb_t;

void sv_bb_init(sv_bb_t *bb);
/* Restaure last_valid_slot / dump_seq depuis le stockage (à appeler au démarrage). */
bool sv_bb_boot_scan(sv_bb_t *bb, const sv_nv_t *nv);
/* Faut-il enregistrer un échantillon à cet instant ? (cadence SV_BB_RATE_HZ, jamais pendant l'écriture) */
bool sv_bb_due(const sv_bb_t *bb, uint64_t now_us);
void sv_bb_record(sv_bb_t *bb, uint64_t now_us, const sv_bb_rec_t *rec);
/* Passage vers ARRÊT CONTRÔLÉ ou pire. Pendant une écriture : l'abandonne et repart (dernier passage gagnant). */
void sv_bb_trigger(sv_bb_t *bb, uint64_t now_us);
/* Fait avancer l'écriture d'au plus un bloc de budget octets (<= 256). */
sv_bb_pump_t sv_bb_pump(sv_bb_t *bb, const sv_nv_t *nv, uint32_t budget);

#endif
