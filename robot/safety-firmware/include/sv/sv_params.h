/* sv_params.h — paramètres de sécurité signés (SEC-07).
 * Les paramètres n'entrent dans le firmware que par sv_params_load() : sceau HMAC-SHA256 vérifié AVANT tout
 * décodage, puis validation de cohérence et de conformité aux exigences chiffrées du cahier des charges.
 * Aucun message de la liaison ne peut les modifier (le superviseur n'en détient qu'un pointeur const). */
#ifndef SV_PARAMS_H
#define SV_PARAMS_H

#include "sv/sv_types.h"

#define SV_PARAMS_MAGIC 0x31505653u   /* "SVP1" */
#define SV_PARAMS_LAYOUT_VERSION 1u
#define SV_PARAMS_MAC_LEN 32u

/* Bornes issues du cahier des charges : un jeu de paramètres qui les viole est refusé. */
#define SV_REQ_LOCO_TIMEOUT_US_MAX    50000u    /* SEC-04 : locomotion muette > 50 ms -> arrêt de protection */
#define SV_REQ_COG_SOFT_US_MAX       500000u    /* SEC-04 : cognition muette > 500 ms -> RESTREINT */
#define SV_REQ_COG_HARD_US_MAX      5000000u    /* SEC-04 : cognition muette > 5 s -> ARRÊT CONTRÔLÉ */
#define SV_REQ_PROTECTIVE_LATENCY_US 20000u     /* SEC-08 : seuil franchi -> état protecteur en <= 20 ms */

typedef struct {
#define SV_CONST(n, v)
#define SV_U8(f) uint8_t f;
#define SV_U16(f) uint16_t f;
#define SV_U32(f) uint32_t f;
#define SV_F32(f) float f;
#define SV_U8A(f, c) uint8_t f[c];
#define SV_U16A(f, c) uint16_t f[c];
#define SV_U32A(f, c) uint32_t f[c];
#define SV_F32A(f, c) float f[c];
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
} sv_params_t;

typedef enum {
    SV_PARAMS_OK = 0,
    SV_PARAMS_BAD_SIZE,
    SV_PARAMS_BAD_MAC,
    SV_PARAMS_BAD_LAYOUT,
    SV_PARAMS_INVALID
} sv_params_status_t;

/* Taille attendue du bloc binaire (champs + sceau). */
size_t sv_params_blob_size(void);

/* Charge un bloc scellé. N'écrit *out qu'en cas de succès. why (optionnel) reçoit un motif lisible. */
sv_params_status_t sv_params_load(const uint8_t *blob, size_t len, const uint8_t *key, size_t keylen,
                                  sv_params_t *out, const char **why);

/* Cohérence + conformité SEC-04 / SEC-08. Les motifs commencent par le nom du champ fautif. */
sv_params_status_t sv_params_validate(const sv_params_t *p, const char **why);

#endif
