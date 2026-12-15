/* Tests de la boîte noire (SEC-10) : 60 s avant le déclenchement, queue après, deux emplacements alternés,
 * robustesse aux coupures et au stockage occupé. Le stockage simulé se comporte comme une mémoire NOR :
 * on ne peut écrire que sur de l'effacé (0xFF), sinon l'écriture est refusée. */
#include "tiny.h"
#include "sv/sv_blackbox.h"
#include "sv/sv_crc32.h"

typedef struct {
    uint8_t mem[2u * SV_BB_SLOT_SIZE];
    unsigned write_calls, erase_calls, erase_wait, busy_every, overwrite_violations;
    unsigned fail_write_at;      /* numéro (1-based) de l'appel d'écriture qui échoue ; 0 = jamais */
} nvsim_t;

static int nv_erase(void *c, uint32_t off, uint32_t len)
{
    nvsim_t *n = (nvsim_t *)c;
    n->erase_calls++;
    if (n->busy_every && n->erase_wait < 2) { n->erase_wait++; return 1; }   /* l'effacement prend du temps */
    n->erase_wait = 0;
    if ((size_t)off + len > sizeof n->mem) return -2;
    memset(n->mem + off, 0xFF, len);
    return 0;
}
static int nv_write(void *c, uint32_t off, const void *d, uint32_t len)
{
    nvsim_t *n = (nvsim_t *)c;
    n->write_calls++;
    if (n->busy_every && n->write_calls % n->busy_every == 0) return 1;
    if (n->fail_write_at && n->write_calls == n->fail_write_at) return -1;
    if ((size_t)off + len > sizeof n->mem) return -2;
    for (uint32_t i = 0; i < len; i++)
        if (n->mem[off + i] != 0xFF) { n->overwrite_violations++; return -3; }
    memcpy(n->mem + off, d, len);
    return 0;
}
static int nv_read(void *c, uint32_t off, void *d, uint32_t len)
{
    nvsim_t *n = (nvsim_t *)c;
    if ((size_t)off + len > sizeof n->mem) return -2;
    memcpy(d, n->mem + off, len);
    return 0;
}

static nvsim_t NV;
static sv_bb_t BB, BB2;
static sv_nv_t nvops(void) { sv_nv_t o = {nv_erase, nv_write, nv_read, &NV}; return o; }

static void nv_reset(void) { memset(&NV, 0xFF, sizeof NV); NV.write_calls = NV.erase_calls = NV.erase_wait = NV.busy_every = NV.overwrite_violations = NV.fail_write_at = 0; }

static uint32_t u32at(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

/* Décodage indépendant d'un emplacement : retourne le nombre d'enregistrements, ou -1 si invalide. */
static long slot_count(unsigned slot, uint32_t *seq, bool *crc_ok)
{
    const uint8_t *b = NV.mem + (size_t)slot * SV_BB_SLOT_SIZE;
    uint32_t count;
    if (u32at(b) != SV_BB_MAGIC) return -1;
    count = u32at(b + 16);
    if (count > SV_BB_CAP) return -1;
    if (u32at(b + SV_BB_HEADER_SIZE + (size_t)count * SV_BB_REC_SIZE + 4) != SV_BB_MAGIC_END) return -1;
    if (seq) *seq = u32at(b + 12);
    if (crc_ok) *crc_ok = sv_crc32(b, SV_BB_HEADER_SIZE + (size_t)count * SV_BB_REC_SIZE) ==
                          u32at(b + SV_BB_HEADER_SIZE + (size_t)count * SV_BB_REC_SIZE);
    return (long)count;
}
static uint32_t slot_rec_t(unsigned slot, unsigned i)
{
    return u32at(NV.mem + (size_t)slot * SV_BB_SLOT_SIZE + SV_BB_HEADER_SIZE + (size_t)i * SV_BB_REC_SIZE);
}

static uint64_t T;
static void feed(sv_bb_t *bb, unsigned n, uint32_t *idx)
{
    for (unsigned i = 0; i < n; i++, T += 20000u) {
        if (sv_bb_due(bb, T)) {
            sv_bb_rec_t r;
            memset(&r, 0, sizeof r);
            r.t_ms = (*idx)++;                 /* l'index de l'échantillon sert de témoin d'ordre et de contenu */
            r.state = SV_STATE_NOMINAL;
            sv_bb_record(bb, T, &r);
        }
    }
}
static sv_bb_pump_t drain(sv_bb_t *bb, uint32_t budget, unsigned max_calls, unsigned *calls)
{
    sv_nv_t nv = nvops();
    sv_bb_pump_t r = SV_BB_PUMP_IDLE;
    unsigned c = 0;
    while (c < max_calls) {
        r = sv_bb_pump(bb, &nv, budget);
        c++;
        if (r == SV_BB_PUMP_DONE || r == SV_BB_PUMP_ERROR || r == SV_BB_PUMP_IDLE) break;
    }
    if (calls) *calls = c;
    return r;
}
static void fresh(void) { nv_reset(); sv_bb_init(&BB); T = 1000000u; }

static void records_exactly_at_the_configured_rate(void)
{
    sv_bb_rec_t r;
    uint64_t t = 5000000u;
    unsigned n = 0;
    memset(&r, 0, sizeof r);
    fresh();
    CHECK(sv_bb_due(&BB, t));                         /* premier échantillon : tout de suite */
    sv_bb_record(&BB, t, &r);
    CHECK(!sv_bb_due(&BB, t + 19999u));
    CHECK(sv_bb_due(&BB, t + 20000u));                /* 50 Hz = 20 ms */
    for (uint64_t u = 0; u < 1000000u; u += 1000u) {
        if (sv_bb_due(&BB, t + u)) { sv_bb_record(&BB, t + u, &r); n++; }
    }
    CHECK(n >= 49 && n <= 50);
}

static void trigger_captures_60s_before_and_2s_after(void)
{
    uint32_t idx = 0, seq = 0;
    bool crc = false;
    long cnt;
    unsigned calls = 0;
    fresh();
    feed(&BB, 4000, &idx);
    sv_bb_trigger(&BB, T);
    CHECK_EQ_U(BB.mode, SV_BB_POST);
    feed(&BB, 99, &idx);
    CHECK_EQ_U(BB.mode, SV_BB_POST);                   /* la queue de 2 s n'est pas terminée */
    feed(&BB, 1, &idx);
    CHECK_EQ_U(BB.mode, SV_BB_DUMP);
    CHECK(!sv_bb_due(&BB, T + 1000000u));              /* aucun échantillon pendant l'écriture : le tampon est figé */
    CHECK_EQ_U(drain(&BB, 256, 100000, &calls), SV_BB_PUMP_DONE);
    CHECK_EQ_U(BB.mode, SV_BB_RUN);
    cnt = slot_count(0, &seq, &crc);
    CHECK_EQ_U(cnt, SV_BB_PRE_N + SV_BB_POST_N);       /* 3000 + 100 */
    CHECK(crc);
    CHECK_EQ_U(seq, 1);
    CHECK_EQ_U(slot_count(1, NULL, NULL) < 0, 1);      /* l'autre emplacement n'a pas été touché */
    if (cnt > 0) {
        CHECK_EQ_U(slot_rec_t(0, 0), 4000 - SV_BB_PRE_N);  /* 60 s avant */
        CHECK_EQ_U(slot_rec_t(0, (unsigned)cnt - 1), 4099);/* 2 s après */
        for (unsigned i = 0; i < (unsigned)cnt; i++) CHECK_EQ_U(slot_rec_t(0, i), 1000 + i);   /* consécutifs, sans trou */
    }
    CHECK_EQ_U(NV.overwrite_violations, 0);
    feed(&BB, 3, &idx);
    CHECK_EQ_U(BB.total, 4103);                        /* l'enregistrement reprend après l'écriture */
}

static void an_early_trigger_dumps_only_what_exists(void)
{
    uint32_t idx = 0;
    fresh();
    feed(&BB, 10, &idx);
    sv_bb_trigger(&BB, T);
    feed(&BB, 100, &idx);
    CHECK_EQ_U(drain(&BB, 256, 100000, NULL), SV_BB_PUMP_DONE);
    CHECK_EQ_U(slot_count(0, NULL, NULL), 110);
    CHECK_EQ_U(slot_rec_t(0, 0), 0);
    CHECK_EQ_U(slot_rec_t(0, 109), 109);
}

static void retriggering_extends_the_tail_but_never_beyond_the_cap(void)
{
    uint32_t idx = 0;
    fresh();
    feed(&BB, 4000, &idx);
    sv_bb_trigger(&BB, T);
    for (int i = 0; i < 20 && BB.mode == SV_BB_POST; i++) {
        feed(&BB, 50, &idx);                           /* un nouveau passage chaque seconde */
        if (BB.mode == SV_BB_POST) sv_bb_trigger(&BB, T);
    }
    CHECK_EQ_U(BB.mode, SV_BB_DUMP);
    CHECK_EQ_U(drain(&BB, 256, 100000, NULL), SV_BB_PUMP_DONE);
    CHECK_EQ_U(slot_count(0, NULL, NULL), SV_BB_PRE_N + SV_BB_POST_MAX_N);   /* plafonné : 3000 + 500 = capacité */
    CHECK_EQ_U(slot_rec_t(0, 0), 4000 - SV_BB_PRE_N);
    CHECK_EQ_U(slot_rec_t(0, SV_BB_PRE_N + SV_BB_POST_MAX_N - 1), 4000 + SV_BB_POST_MAX_N - 1);
}

static void slots_alternate_and_an_interrupted_dump_never_destroys_the_previous_one(void)
{
    uint32_t idx = 0, seq = 0;
    sv_nv_t nv = nvops();
    fresh();
    feed(&BB, 500, &idx);
    sv_bb_trigger(&BB, T); feed(&BB, 100, &idx);
    CHECK_EQ_U(drain(&BB, 256, 100000, NULL), SV_BB_PUMP_DONE);        /* sauvegarde 1 -> emplacement 0 */
    CHECK_EQ_U(BB.last_valid_slot, 0);
    feed(&BB, 500, &idx);
    sv_bb_trigger(&BB, T); feed(&BB, 100, &idx);
    for (int i = 0; i < 40; i++) sv_bb_pump(&BB, &nv, 256);            /* sauvegarde 2 -> emplacement 1, interrompue (coupure) */
    CHECK_EQ_U(BB.mode, SV_BB_DUMP);
    CHECK(slot_count(1, NULL, NULL) < 0);                              /* pas de marque de fin : invalide */
    CHECK(slot_count(0, &seq, NULL) > 0 && seq == 1);                  /* la précédente est intacte */
    sv_bb_init(&BB2);                                                  /* « redémarrage » */
    CHECK(sv_bb_boot_scan(&BB2, &nv));
    CHECK_EQ_U(BB2.last_valid_slot, 0);
    CHECK_EQ_U(BB2.dump_seq, 2);
    memcpy(&BB, &BB2, sizeof BB);                                      /* on poursuit avec l'instance restaurée */
    T += 1000000u;
    feed(&BB, 500, &idx);
    sv_bb_trigger(&BB, T); feed(&BB, 100, &idx);
    CHECK_EQ_U(drain(&BB, 256, 100000, NULL), SV_BB_PUMP_DONE);
    CHECK_EQ_U(BB.last_valid_slot, 1);                                 /* la nouvelle va dans l'emplacement libre */
    CHECK(slot_count(0, &seq, NULL) > 0 && seq == 1);                  /* la plus ancienne n'a pas bougé */
    CHECK(slot_count(1, &seq, NULL) > 0 && seq == 2);
    sv_bb_init(&BB2);
    CHECK(sv_bb_boot_scan(&BB2, &nv));
    CHECK_EQ_U(BB2.last_valid_slot, 1);                                /* le scan retient la plus récente */
    CHECK_EQ_U(BB2.dump_seq, 3);
    CHECK_EQ_U(NV.overwrite_violations, 0);
}

static void a_new_trigger_during_the_dump_restarts_it_with_the_latest_data(void)
{
    uint32_t idx = 0, seq = 0;
    sv_nv_t nv = nvops();
    fresh();
    feed(&BB, 1000, &idx);
    sv_bb_trigger(&BB, T); feed(&BB, 100, &idx);
    for (int i = 0; i < 30; i++) sv_bb_pump(&BB, &nv, 256);
    CHECK_EQ_U(BB.mode, SV_BB_DUMP);
    sv_bb_trigger(&BB, T);                                             /* nouveau passage ARRÊT CONTRÔLÉ -> PROTECTION */
    CHECK_EQ_U(BB.mode, SV_BB_POST);
    CHECK_EQ_U(BB.dumps_aborted, 1);
    T += 5000000u;                                                     /* l'écriture a duré : trou de temps dans les données */
    feed(&BB, 100, &idx);
    CHECK_EQ_U(BB.mode, SV_BB_DUMP);
    CHECK_EQ_U(drain(&BB, 256, 100000, NULL), SV_BB_PUMP_DONE);
    CHECK(BB.last_valid_slot >= 0);
    if (BB.last_valid_slot >= 0) {
        const long n = slot_count((unsigned)BB.last_valid_slot, &seq, NULL);
        CHECK(n > 0);
        if (n > 0) CHECK_EQ_U(slot_rec_t((unsigned)BB.last_valid_slot, (unsigned)n - 1), 1199);   /* contient le dernier passage */
    }
    CHECK_EQ_U(NV.overwrite_violations, 0);
}

static void a_busy_store_loses_no_data(void)
{
    uint32_t idx = 0;
    uint8_t ref[SV_BB_SLOT_SIZE];
    unsigned calls_busy = 0, calls_free = 0;
    fresh();
    feed(&BB, 4000, &idx);
    sv_bb_trigger(&BB, T); feed(&BB, 100, &idx);
    CHECK_EQ_U(drain(&BB, 256, 100000, &calls_free), SV_BB_PUMP_DONE);
    memcpy(ref, NV.mem, sizeof ref);
    nv_reset(); NV.busy_every = 3;                                     /* écritures occupées 1 fois sur 3, effacement lent */
    sv_bb_init(&BB); T = 1000000u; idx = 0;
    feed(&BB, 4000, &idx);
    sv_bb_trigger(&BB, T); feed(&BB, 100, &idx);
    CHECK_EQ_U(drain(&BB, 40, 1000000, &calls_busy), SV_BB_PUMP_DONE); /* petit budget : un enregistrement par appel */
    CHECK(calls_busy > calls_free);
    CHECK(memcmp(ref, NV.mem, sizeof ref) == 0);                       /* image identique, octet pour octet */
}

static void a_storage_error_aborts_the_dump_counts_it_and_recording_resumes(void)
{
    uint32_t idx = 0;
    fresh();
    feed(&BB, 500, &idx);
    sv_bb_trigger(&BB, T); feed(&BB, 100, &idx);
    NV.fail_write_at = 5;
    CHECK_EQ_U(drain(&BB, 256, 1000, NULL), SV_BB_PUMP_ERROR);
    CHECK_EQ_U(BB.nv_errors, 1);
    CHECK_EQ_U(BB.mode, SV_BB_RUN);
    CHECK(sv_bb_due(&BB, T + 20000u));
    CHECK_EQ_U(BB.last_valid_slot, -1);                                /* rien de valide n'a été enregistré */
}

static void boot_scan_ignores_erased_and_garbage_storage(void)
{
    sv_nv_t nv = nvops();
    nv_reset();
    sv_bb_init(&BB);
    CHECK(!sv_bb_boot_scan(&BB, &nv));
    CHECK_EQ_U(BB.last_valid_slot, -1);
    for (size_t i = 0; i < sizeof NV.mem; i++) NV.mem[i] = (uint8_t)(i * 31u + 7u);
    sv_bb_init(&BB);
    CHECK(!sv_bb_boot_scan(&BB, &nv));
    CHECK_EQ_U(BB.dump_seq, 1);
}

int main(void)
{
    RUN(records_exactly_at_the_configured_rate);
    RUN(trigger_captures_60s_before_and_2s_after);
    RUN(an_early_trigger_dumps_only_what_exists);
    RUN(retriggering_extends_the_tail_but_never_beyond_the_cap);
    RUN(slots_alternate_and_an_interrupted_dump_never_destroys_the_previous_one);
    RUN(a_new_trigger_during_the_dump_restarts_it_with_the_latest_data);
    RUN(a_busy_store_loses_no_data);
    RUN(a_storage_error_aborts_the_dump_counts_it_and_recording_resumes);
    RUN(boot_scan_ignores_erased_and_garbage_storage);
    TEST_DONE();
}
