/* sv_link.h — liaison de sécurité calculateur <-> superviseur A3 (CYB-02).
 * Trame : SOF(2) | version | type | longueur(u16) | séquence(u16) | charge utile | CRC-32(u32), little-endian.
 * Le CRC couvre version..charge utile. Spécification : interfaces/safety_link.md. */
#ifndef SV_LINK_H
#define SV_LINK_H

#include "sv/sv_types.h"

#define SV_LINK_SOF1 0xA5u
#define SV_LINK_SOF2 0x5Au
#define SV_LINK_VERSION 1u
#define SV_LINK_HEADER 8u
#define SV_LINK_TRAILER 4u
#define SV_LINK_MAX_FRAME (SV_LINK_HEADER + SV_LINK_MAX_PAYLOAD + SV_LINK_TRAILER)

enum {
    SV_MSG_CMD = 0x01,          /* locomotion -> A3 : commande bas niveau (sert aussi de battement) */
    SV_MSG_HB_COG = 0x02,       /* cognition -> A3 : battement */
    SV_MSG_REQ_STATE = 0x03,    /* demande d'un état PLUS restrictif */
    SV_MSG_REQ_RECOVER = 0x04,  /* demande de remontée d'un cran (soumise aux conditions de A3) */
    SV_MSG_SYNC = 0x05,         /* horodatage hôte pour l'estimation du décalage d'horloge (PLT-02) */
    SV_MSG_STATUS = 0x81,       /* A3 -> hôte : état de sécurité, >= 100 Hz */
    SV_MSG_EVENT = 0x82         /* A3 -> hôte : événement */
};

typedef struct {
    uint8_t type;
    uint16_t seq;
    uint16_t len;
    uint8_t payload[SV_LINK_MAX_PAYLOAD];
} sv_frame_t;

/* Encodage. Retourne la taille de la trame, 0 si la charge utile est trop grande ou le tampon trop petit. */
size_t sv_link_encode(uint8_t *out, size_t cap, uint8_t type, uint16_t seq, const void *payload, uint16_t len);

typedef struct {
    uint8_t buf[2u * SV_LINK_MAX_FRAME];
    size_t start, end;
    uint32_t frames_ok, crc_errors, len_errors, resyncs, overflows;
} sv_link_parser_t;

void sv_link_parser_init(sv_link_parser_t *p);
/* Ajoute des octets reçus ; si le tampon déborde, les plus anciens sont jetés (overflows++). */
size_t sv_link_feed(sv_link_parser_t *p, const uint8_t *data, size_t n);
/* Extrait la prochaine trame valide (CRC vérifié) ; false s'il n'y en a pas encore. */
bool sv_link_next(sv_link_parser_t *p, sv_frame_t *out);

/* Charges utiles */
size_t sv_cmd_pack(uint8_t *out, size_t cap, const sv_cmd_t *c);
bool sv_cmd_unpack(const uint8_t *in, size_t len, sv_cmd_t *out);

typedef struct {
    uint32_t counter;   /* compteur incrémenté par la boucle cognitive elle-même */
    uint8_t exec_mode;
} sv_hbcog_t;
size_t sv_hbcog_pack(uint8_t *out, size_t cap, const sv_hbcog_t *h);
bool sv_hbcog_unpack(const uint8_t *in, size_t len, sv_hbcog_t *out);

#define SV_ST_POWER_ALLOW    (1u << 0)
#define SV_ST_POWER_RAIL     (1u << 1)
#define SV_ST_CS_COMPLETE    (1u << 2)
#define SV_ST_ESTOP_PROOF    (1u << 3)
#define SV_ST_PARAMS_OK      (1u << 4)
#define SV_ST_ESTOP_ACTIVE   (1u << 5)
#define SV_ST_RECOVER_READY  (1u << 6)
#define SV_ST_BB_DUMPING     (1u << 7)

typedef struct {
    uint8_t state;
    uint8_t flags;
    uint32_t faults_live;
    uint32_t faults_latched;
    uint16_t age_loco_ms;
    uint16_t age_cog_ms;
    float vbus;
    uint32_t tick;
    uint16_t clamps, rejects, seq_drops, crc_errors;
    uint64_t sync_echo_t1_ns;   /* écho du dernier SYNC reçu */
    uint64_t sync_rx_us;        /* instant de réception (horloge A3) */
    uint64_t sync_tx_us;        /* instant d'émission de cette trame (horloge A3) */
} sv_status_t;
#define SV_STATUS_LEN 54u
size_t sv_status_pack(uint8_t *out, size_t cap, const sv_status_t *s);
bool sv_status_unpack(const uint8_t *in, size_t len, sv_status_t *out);

#define SV_EVENT_LEN 18u
size_t sv_event_pack(uint8_t *out, size_t cap, const sv_event_t *e);
bool sv_event_unpack(const uint8_t *in, size_t len, sv_event_t *out);

#endif
