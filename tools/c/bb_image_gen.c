/* bb_image_gen — fabrique une image de stockage non volatil (2 emplacements) avec le VRAI code de la boîte noire,
 * pour tester le décodeur hors ligne tools/bbx_decode.py. Usage : bb_image_gen <image.bin> */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sv/sv_blackbox.h"

static uint8_t *g_mem;

static int nv_erase(void *c, uint32_t o, uint32_t l) { (void)c; memset(g_mem + o, 0xFF, l); return 0; }
static int nv_write(void *c, uint32_t o, const void *d, uint32_t l) { (void)c; memcpy(g_mem + o, d, l); return 0; }
static int nv_read(void *c, uint32_t o, void *d, uint32_t l) { (void)c; memcpy(d, g_mem + o, l); return 0; }

static void dump(sv_bb_t *bb, uint32_t *idx, uint8_t state_after, uint64_t *t)
{
    const sv_nv_t nv = {nv_erase, nv_write, nv_read, NULL};
    for (int i = 0; i < 4000; i++, *t += 20000u) {
        sv_bb_rec_t r;
        memset(&r, 0, sizeof r);
        r.t_ms = (*idx)++; r.state = 0; r.vbus = 24.0f; r.max_cur = (float)(*idx % 7); r.max_temp = 30.0f;
        sv_bb_record(bb, *t, &r);
    }
    sv_bb_trigger(bb, *t);
    for (int i = 0; i < (int)SV_BB_POST_N; i++, *t += 20000u) {
        sv_bb_rec_t r;
        memset(&r, 0, sizeof r);
        r.t_ms = (*idx)++; r.state = state_after; r.faults = 1u << 2; r.vbus = 23.5f;
        sv_bb_record(bb, *t, &r);
    }
    while (sv_bb_pump(bb, &nv, 256) == SV_BB_PUMP_BUSY) { }
}

int main(int argc, char **argv)
{
    static sv_bb_t bb;
    uint32_t idx = 0;
    uint64_t t = 1000000u;
    FILE *f;
    const size_t size = 2u * SV_BB_SLOT_SIZE;
    if (argc != 2) { fprintf(stderr, "usage: %s <image.bin>\n", argv[0]); return 2; }
    g_mem = (uint8_t *)malloc(size);
    if (!g_mem) return 2;
    memset(g_mem, 0xFF, size);
    sv_bb_init(&bb);
    dump(&bb, &idx, 2, &t);                /* sauvegarde 1 -> emplacement 0 (ARRET CONTROLE) */
    dump(&bb, &idx, 3, &t);                /* sauvegarde 2 -> emplacement 1 (ARRET DE PROTECTION) */
    f = fopen(argv[1], "wb");
    if (!f || fwrite(g_mem, 1, size, f) != size) return 2;
    fclose(f);
    printf("expected: slot=1 seq=2 count=%u first_t=%u last_t=%u state_last=3 older_slot=0 older_seq=1\n",
           (unsigned)(SV_BB_PRE_N + SV_BB_POST_N), 4000u + (unsigned)SV_BB_POST_N + 4000u - (unsigned)SV_BB_PRE_N, idx - 1u);
    free(g_mem);
    return 0;
}
