/* sv_types.h — types communs du superviseur de sécurité A3 (cahier des charges §6.2). */
#ifndef SV_TYPES_H
#define SV_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "sv/sv_config.h"

/* SEC-03 : quatre états, ordonnés du moins au plus restrictif. */
typedef enum {
    SV_STATE_NOMINAL = 0,
    SV_STATE_RESTRICTED = 1,        /* RESTREINT */
    SV_STATE_CONTROLLED_STOP = 2,   /* ARRÊT CONTRÔLÉ */
    SV_STATE_PROTECTIVE_STOP = 3    /* ARRÊT DE PROTECTION */
} sv_state_t;

/* Défauts surveillés. L'ordre est contractuel (tables de paramètres indexées par ce numéro). */
typedef enum {
    SV_F_ESTOP = 0,
    SV_F_ESTOP_DISCREPANCY,
    SV_F_LOCO_SILENT,
    SV_F_COG_SOFT,
    SV_F_COG_HARD,
    SV_F_CMD_INVALID,
    SV_F_OVERCURRENT_HARD,
    SV_F_OVERCURRENT_SOFT,
    SV_F_OVERTEMP_WARN,
    SV_F_OVERTEMP_CRIT,
    SV_F_UNDERVOLT_WARN,
    SV_F_UNDERVOLT_CRIT,
    SV_F_SHOCK,
    SV_F_TILT_SOFT,
    SV_F_TILT_HARD,
    SV_F_MEAS_INVALID,
    SV_F_POWER_FB,
    SV_F_PARAMS,
    SV_F_INTERNAL,
    SV_F_CS_TIMEOUT,
    SV_FAULT_COUNT
} sv_fault_t;

/* ROB-01 : interfaces d'actionneur typées. */
typedef enum {
    SV_ACT_POSITION = 0,
    SV_ACT_VELOCITY = 1,
    SV_ACT_EFFORT = 2,
    SV_ACT_LEVELS = 3     /* niveaux discrets de recrutement */
} sv_act_type_t;

/* DO-3 : politique de l'ARRÊT DE PROTECTION (puissance toujours coupée). */
enum {
    SV_POLICY_CUT_FREEWHEEL = 0,
    SV_POLICY_CUT_BRAKE = 1,
    SV_POLICY_CUT_DAMP = 2,
    SV_POLICY_CUT_BRAKE_DAMP = 3
};

/* Commande bas niveau d'une articulation. Les plafonds (vel_cap, eff_cap) sont bornés par le filtre
 * puis appliqués par les pilotes (limite de courant matérielle). */
typedef struct {
    uint8_t mode;       /* sv_act_type_t, doit correspondre au type configuré */
    float sp;           /* consigne : position, vitesse ou effort selon le mode */
    float vel_cap;      /* plafond de vitesse demandé (>= 0) */
    float eff_cap;      /* plafond d'effort demandé (>= 0) */
    uint16_t level;     /* niveau de recrutement (mode LEVELS) */
} sv_jcmd_t;

typedef struct {
    uint32_t cycle;         /* compteur de cycle de la boucle de locomotion */
    uint16_t validity_ms;   /* péremption de la commande */
    uint8_t n;
    sv_jcmd_t j[SV_MAX_JOINTS];
} sv_cmd_t;

/* Mesures propres au superviseur (indépendantes du calculateur principal, SEC-01). */
typedef struct {
    float pos[SV_MAX_JOINTS];
    float vel[SV_MAX_JOINTS];
    float cur[SV_MAX_JOINTS];
    float temp[SV_MAX_JOINTS];
    bool joint_valid[SV_MAX_JOINTS];
    float vbus;
    bool vbus_valid;
    float roll, pitch;      /* rad */
    float gyro_mag;         /* rad/s */
    float accel_mag;        /* m/s^2 */
    bool imu_valid;
} sv_meas_t;

typedef struct {
    uint64_t now_us;        /* horloge monotone du superviseur, 64 bits */
    bool estop_ch[2];       /* true = actif (bouton enfoncé, boucle ouverte ou radio perdue) */
    bool ack;               /* bouton d'acquittement physique */
    bool estop_test_arm;    /* clé/cavalier d'épreuve de l'arrêt d'urgence (SEC-05), sur la carte du superviseur */
    bool power_rail_on;     /* retour de contacteur / tension actionneurs présente */
    sv_meas_t meas;
} sv_inputs_t;

typedef struct {
    sv_state_t state;
    bool power_allow;       /* autorisation de puissance (le port la convertit en signal dead-man) */
    bool brake_engage;
    bool damp_enable;
    bool cmd_valid;         /* false : appliquer la commande neutre (aucun effort) */
    sv_cmd_t cmd;
    bool wdt_ok;            /* le port ne rafraîchit le chien de garde que si true */
    bool status_due;        /* une trame d'état est à émettre (>= 100 Hz) */
} sv_outputs_t;

typedef enum {
    SV_EV_STATE = 1,            /* a = ancien | (nouveau << 8), b = cause */
    SV_EV_CLAMP = 2,            /* a = masque d'articulations saturées, b = nombre supprimé */
    SV_EV_REJECT = 3,           /* a = motif (sv_reject_reason_t) */
    SV_EV_HOST_REQ_REFUSED = 4, /* a = état demandé */
    SV_EV_ACK_REFUSED = 5,      /* a = état exigé par les défauts */
    SV_EV_RECOVER_REFUSED = 6,  /* a = masque de conditions manquantes */
    SV_EV_ESTOP_CUT_MEASURED = 7, /* a = latence arrêt d'urgence -> puissance coupée (us) */
    SV_EV_ESTOP_CUT_FAIL = 8,   /* la puissance n'est pas tombée à temps */
    SV_EV_SEQ_DROP = 9,         /* trame dupliquée ou rejouée ignorée */
    SV_EV_BB_DUMP_DONE = 10,
    SV_EV_BB_DUMP_FAIL = 11
} sv_event_code_t;

#define SV_CAUSE_HOST     100
#define SV_CAUSE_ACK      101
#define SV_CAUSE_RECOVER  102

typedef struct {
    uint64_t t_us;
    uint16_t code;
    int32_t a;
    int32_t b;
} sv_event_t;

#endif
