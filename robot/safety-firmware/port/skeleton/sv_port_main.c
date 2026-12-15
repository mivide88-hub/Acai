/* sv_port_main.c — SQUELETTE de port du superviseur A3 sur microcontrôleur (cible à choisir : DO-2).
 * Ce fichier n'est compilé ici que pour vérifier que le contrat avec le noyau est cohérent (cc -c) ; les fonctions
 * port_* sont à écrire pour le MCU retenu. Contraintes : aucune allocation, tick >= 1 kHz piloté par un timer
 * matériel (jamais par un sleep), corps du tick borné et mesuré (pire cas < tick_overrun_us du bloc de paramètres). */
#include "sv/sv_supervisor.h"

/* ---- contrat matériel (à fournir par le port) ---- */
extern uint64_t port_now_us(void);               /* horloge monotone 64 bits : étendre le compteur matériel 32 bits */
extern void port_wait_tick(void);                /* attend le prochain tick de 1 ms (interruption du timer) */
extern void port_sample(sv_inputs_t *in);        /* ADC courant/tension/température, IMU PROPRE à A3, E-stop 2 canaux, ack, clé d'épreuve, retour contacteur */
extern size_t port_link_read(uint8_t *buf, size_t cap);          /* octets reçus (DMA), non bloquant */
extern void port_link_write(const uint8_t *buf, size_t n);
extern void port_apply(const sv_outputs_t *out); /* dead-man (bascule tant que power_allow), frein, amortissement, commandes filtrées vers les pilotes */
extern void port_wdt_kick(void);                 /* chien de garde MATÉRIEL : ne rafraîchir que si out.wdt_ok */
extern bool port_params_blob(const uint8_t **blob, size_t *len, const uint8_t **key, size_t *keylen);   /* flash lecture seule */
extern int port_nv_erase(void *ctx, uint32_t off, uint32_t len);  /* non bloquant : 1 = occupé */
extern int port_nv_write(void *ctx, uint32_t off, const void *d, uint32_t len);
extern int port_nv_read(void *ctx, uint32_t off, void *d, uint32_t len);

static sv_t g_sv;
static sv_params_t g_params;
static sv_link_parser_t g_parser;
static sv_bb_t g_bb;                              /* ~140 Ko de RAM : à placer dans une RAM dédiée */

int main(void)
{
    const sv_nv_t nv = {port_nv_erase, port_nv_write, port_nv_read, 0};
    const uint8_t *blob, *key;
    size_t blen, klen;
    const char *why = "";
    uint8_t rx[64];

    if (port_params_blob(&blob, &blen, &key, &klen) &&
        sv_params_load(blob, blen, key, klen, &g_params, &why) == SV_PARAMS_OK)
        sv_init(&g_sv, &g_params, port_now_us());
    else
        sv_init(&g_sv, 0, port_now_us());         /* paramètres absents ou falsifiés : arrêt de protection définitif (SEC-07) */
    sv_link_parser_init(&g_parser);
    sv_bb_init(&g_bb);
    (void)sv_bb_boot_scan(&g_bb, &nv);
    sv_attach_blackbox(&g_sv, &g_bb);

    for (;;) {
        sv_inputs_t in;
        sv_outputs_t out;
        sv_frame_t f;
        sv_event_t ev;
        size_t n;

        port_wait_tick();
        n = port_link_read(rx, sizeof rx);
        if (n) sv_link_feed(&g_parser, rx, n);
        while (sv_link_next(&g_parser, &f)) sv_on_frame(&g_sv, &f, port_now_us());
        port_sample(&in);
        in.now_us = port_now_us();
        sv_step(&g_sv, &in, &out);
        port_apply(&out);
        if (out.status_due) {
            uint8_t pl[SV_STATUS_LEN], fr[SV_LINK_MAX_FRAME];
            static uint16_t seq;
            sv_status_t st;
            g_sv.crc_errors_ext = g_parser.crc_errors;
            sv_status(&g_sv, in.now_us, &st);
            n = sv_link_encode(fr, sizeof fr, SV_MSG_STATUS, seq++, pl, (uint16_t)sv_status_pack(pl, sizeof pl, &st));
            port_link_write(fr, n);
        }
        while (sv_poll_event(&g_sv, &ev)) {
            uint8_t pl[SV_EVENT_LEN], fr[SV_LINK_MAX_FRAME];
            static uint16_t eseq;
            n = sv_link_encode(fr, sizeof fr, SV_MSG_EVENT, eseq++, pl, (uint16_t)sv_event_pack(pl, sizeof pl, &ev));
            port_link_write(fr, n);
        }
        (void)sv_bb_pump(&g_bb, &nv, 64);         /* budget borné par tick : l'écriture durable ne bloque jamais la boucle */
        if (out.wdt_ok) port_wdt_kick();
    }
}
