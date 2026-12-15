/* sv_blackbox.c — boîte noire (SEC-10). Anneau de mesures de sécurité en RAM, figé puis écrit durablement
 * dans l'emplacement NON valide (A/B) à chaque passage vers ARRÊT CONTRÔLÉ ou pire. Aucune allocation. */
#include <string.h>
#include "sv/sv_blackbox.h"
#include "sv/sv_crc32.h"

#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "format de sauvegarde defini en little-endian"
#endif
_Static_assert(sizeof(sv_bb_rec_t) == SV_BB_REC_SIZE, "enregistrement de boite noire : taille inattendue");

enum { PH_ERASE = 0, PH_HEADER, PH_RECORDS, PH_TRAILER };

static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_u32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_u64(uint8_t *p, uint64_t v) { for (int i = 0; i < 8; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint32_t slot_base(unsigned slot) { return (uint32_t)slot * SV_BB_SLOT_SIZE; }

void sv_bb_init(sv_bb_t *bb)
{
    memset(bb, 0, sizeof *bb);
    bb->dump_seq = 1;
    bb->last_valid_slot = -1;
}

/* Restaure le dernier emplacement complet (marque de fin présente) : un effacement préalable garantit qu'une
 * sauvegarde interrompue n'a pas de marque de fin. Le CRC est vérifié hors ligne (tools/bbx_decode.py). */
bool sv_bb_boot_scan(sv_bb_t *bb, const sv_nv_t *nv)
{
    uint32_t best_seq = 0;
    int best_slot = -1;
    if (nv == NULL || nv->read == NULL) return false;
    for (unsigned slot = 0; slot < 2; slot++) {
        uint8_t h[SV_BB_HEADER_SIZE], tr[SV_BB_TRAILER_SIZE];
        uint32_t count, seq;
        const uint32_t base = slot_base(slot);
        if (nv->read(nv->ctx, base, h, sizeof h) != 0) continue;
        if (get_u32(h) != SV_BB_MAGIC || get_u16(h + 4) != 1u || get_u16(h + 6) != SV_BB_REC_SIZE) continue;
        count = get_u32(h + 16);
        if (count > SV_BB_CAP) continue;
        if (nv->read(nv->ctx, base + SV_BB_HEADER_SIZE + count * SV_BB_REC_SIZE, tr, sizeof tr) != 0) continue;
        if (get_u32(tr + 4) != SV_BB_MAGIC_END) continue;
        seq = get_u32(h + 12);
        if (best_slot < 0 || seq > best_seq) { best_seq = seq; best_slot = (int)slot; }
    }
    if (best_slot < 0) return false;
    bb->last_valid_slot = (int8_t)best_slot;
    bb->last_valid_seq = best_seq;
    bb->dump_seq = best_seq + 1u;
    return true;
}

bool sv_bb_due(const sv_bb_t *bb, uint64_t now_us)
{
    if (bb->mode == SV_BB_DUMP) return false;           /* tampon figé pendant l'écriture */
    if (!bb->have_sample) return true;
    return now_us >= bb->last_sample_us && now_us - bb->last_sample_us >= 1000000u / SV_BB_RATE_HZ;
}

static void start_dump(sv_bb_t *bb)
{
    const uint32_t end_n = bb->total;
    const uint32_t first = bb->trig_n > SV_BB_PRE_N ? bb->trig_n - SV_BB_PRE_N : 0u;
    bb->dump_first_n = first;
    bb->dump_count = end_n - first;
    bb->dump_pos = 0;
    bb->mode = SV_BB_DUMP;
    bb->phase = PH_ERASE;
    bb->slot = (uint8_t)(bb->last_valid_slot == 0 ? 1 : 0);   /* jamais l'emplacement qui porte la dernière sauvegarde valide */
    bb->crc = sv_crc32_begin();
}

void sv_bb_record(sv_bb_t *bb, uint64_t now_us, const sv_bb_rec_t *rec)
{
    if (bb->mode == SV_BB_DUMP) return;
    bb->rec[bb->total % SV_BB_CAP] = *rec;
    bb->total++;
    bb->last_sample_us = now_us;
    bb->have_sample = true;
    if (bb->mode == SV_BB_POST) {
        if (bb->post_left > 0) bb->post_left--;
        if (bb->post_left == 0) start_dump(bb);
    }
}

static void begin_burst(sv_bb_t *bb, uint64_t now_us)
{
    bb->mode = SV_BB_POST;
    bb->trig_n = bb->total;
    bb->post_deadline_n = bb->total + SV_BB_POST_MAX_N;
    bb->post_left = SV_BB_POST_N;
    bb->trigger_t_us = now_us;
}

void sv_bb_trigger(sv_bb_t *bb, uint64_t now_us)
{
    bb->trigger_count++;
    switch (bb->mode) {
    case SV_BB_RUN:
        begin_burst(bb, now_us);
        break;
    case SV_BB_POST: {                       /* rafale : la queue est prolongée, plafonnée à SV_BB_POST_MAX_S */
        const uint32_t room = bb->post_deadline_n > bb->total ? bb->post_deadline_n - bb->total : 0u;
        bb->post_left = room < SV_BB_POST_N ? room : SV_BB_POST_N;
        break;
    }
    default:                                  /* écriture en cours : on l'abandonne, le dernier passage gagne */
        bb->dumps_aborted++;
        begin_burst(bb, now_us);
        break;
    }
}

static sv_bb_pump_t fail(sv_bb_t *bb)
{
    bb->nv_errors++;
    bb->mode = SV_BB_RUN;
    return SV_BB_PUMP_ERROR;
}

sv_bb_pump_t sv_bb_pump(sv_bb_t *bb, const sv_nv_t *nv, uint32_t budget)
{
    uint8_t tmp[256];
    const uint32_t base = slot_base(bb->slot);
    int r;
    if (bb->mode != SV_BB_DUMP) return SV_BB_PUMP_IDLE;
    if (budget > sizeof tmp) budget = sizeof tmp;
    switch (bb->phase) {
    case PH_ERASE:
        r = nv->erase(nv->ctx, base, SV_BB_SLOT_SIZE);
        if (r > 0) return SV_BB_PUMP_BUSY;
        if (r < 0) return fail(bb);
        bb->phase = PH_HEADER;
        return SV_BB_PUMP_BUSY;
    case PH_HEADER: {
        uint8_t h[SV_BB_HEADER_SIZE];
        memset(h, 0, sizeof h);
        put_u32(h, SV_BB_MAGIC);
        put_u16(h + 4, 1u);
        put_u16(h + 6, SV_BB_REC_SIZE);
        put_u16(h + 8, SV_BB_RATE_HZ);
        put_u32(h + 12, bb->dump_seq);
        put_u32(h + 16, bb->dump_count);
        put_u64(h + 20, bb->trigger_t_us);
        r = nv->write(nv->ctx, base, h, sizeof h);
        if (r > 0) return SV_BB_PUMP_BUSY;
        if (r < 0) return fail(bb);
        bb->crc = sv_crc32_update(bb->crc, h, sizeof h);
        bb->phase = PH_RECORDS;
        return SV_BB_PUMP_BUSY;
    }
    case PH_RECORDS: {
        uint32_t n = budget / SV_BB_REC_SIZE, left = bb->dump_count - bb->dump_pos;
        if (n == 0) n = 1;
        if (n > left) n = left;
        if (n == 0) { bb->phase = PH_TRAILER; return SV_BB_PUMP_BUSY; }
        for (uint32_t i = 0; i < n; i++)
            memcpy(tmp + (size_t)i * SV_BB_REC_SIZE, &bb->rec[(bb->dump_first_n + bb->dump_pos + i) % SV_BB_CAP], SV_BB_REC_SIZE);
        r = nv->write(nv->ctx, base + SV_BB_HEADER_SIZE + bb->dump_pos * SV_BB_REC_SIZE, tmp, n * SV_BB_REC_SIZE);
        if (r > 0) return SV_BB_PUMP_BUSY;
        if (r < 0) return fail(bb);
        bb->crc = sv_crc32_update(bb->crc, tmp, n * SV_BB_REC_SIZE);
        bb->dump_pos += n;
        if (bb->dump_pos >= bb->dump_count) bb->phase = PH_TRAILER;
        return SV_BB_PUMP_BUSY;
    }
    default: {   /* PH_TRAILER : la marque de fin est écrite EN DERNIER ; sans elle, l'emplacement est invalide */
        uint8_t tr[SV_BB_TRAILER_SIZE];
        put_u32(tr, sv_crc32_end(bb->crc));
        put_u32(tr + 4, SV_BB_MAGIC_END);
        r = nv->write(nv->ctx, base + SV_BB_HEADER_SIZE + bb->dump_count * SV_BB_REC_SIZE, tr, sizeof tr);
        if (r > 0) return SV_BB_PUMP_BUSY;
        if (r < 0) return fail(bb);
        bb->last_valid_slot = (int8_t)bb->slot;
        bb->last_valid_seq = bb->dump_seq;
        bb->dump_seq++;
        bb->dumps_done++;
        bb->mode = SV_BB_RUN;
        return SV_BB_PUMP_DONE;
    }
    }
}
