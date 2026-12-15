// Tests de la boucle temps réel (ROB-04, ROB-05), de l'absence d'allocation (QUA-01), de l'estimation d'horloge (PLT-02)
// et de l'intégration boucle -> liaison -> superviseur A3 (SIL). Horloge simulée : déterministe, sans dormir.
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <new>
#include <vector>

#include "tiny.h"
#include "clock_sync.hpp"
#include "rt_loop.hpp"
#include "safety_client.hpp"

extern "C" {
#include "sv/sv_supervisor.h"
}

using namespace acai::rt;

// ---- comptage des allocations (QUA-01 : ni allocation dans la boucle) -----------------------------------
static std::atomic<unsigned long> g_allocs{0};
static std::atomic<bool> g_counting{false};
void* operator new(std::size_t n) {
    if (g_counting.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
    void* p = std::malloc(n ? n : 1);
    if (!p) throw std::bad_alloc();
    return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void* operator new[](std::size_t n) { return operator new(n); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

// ---- horloge simulée ---------------------------------------------------------------------------------------
class SimClock : public IClock {
public:
    int64_t now_ns() noexcept override { return now_; }
    void sleep_until_ns(int64_t t) noexcept override {
        if (on_sleep) on_sleep(t);                                   // permet de faire vivre le superviseur A3 en parallèle
        now_ = t + (extra_latency ? extra_latency(t) : 0);           // latence de réveil injectée (gigue)
    }
    void advance(int64_t d) noexcept { now_ += d; }
    int64_t now_ = 1'000'000'000;
    int64_t (*extra_latency)(int64_t) = nullptr;
    void (*on_sleep)(int64_t) = nullptr;
};

struct RecCycle : ICycle {                  // enregistre l'ordre des appels et simule un coût de calcul
    SimClock* clk = nullptr;
    int64_t cost_ns = 0;
    int64_t (*cost_of)(uint64_t) = nullptr;
    std::array<char, 64> order{};
    std::size_t n = 0;
    uint64_t last_cycle = ~0ull, count = 0;
    void read(uint64_t c, int64_t) noexcept override { if (n < order.size()) order[n++] = 'R'; last_cycle = c; ++count; }
    void update() noexcept override { if (n < order.size()) order[n++] = 'U'; clk->advance(cost_of ? cost_of(count) : cost_ns); }
    void write() noexcept override { if (n < order.size()) order[n++] = 'W'; }
};

static void jitter_stats_follow_the_rob04_criterion(void) {
    JitterStats s;
    s.configure(1'000'000);
    CHECK(s.within_percent(10));                         // vide : conforme
    s.record(100'000);                                   // exactement 10 % de la période
    CHECK_EQ_U(s.max_ns(), 100'000);
    CHECK(s.within_percent(10));
    s.record(-100'001);                                  // 100,001 us : au-delà, et le signe est ignoré
    CHECK_EQ_U(s.max_ns(), 100'001);
    CHECK(!s.within_percent(10));
    CHECK_EQ_U(s.count(), 2);
    CHECK_EQ_U(s.bin_count(5), 2);                       // 100,000 et 100,001 us / 20 us par classe : classe 5 pour les deux
    s.record(50'000'000);                                // valeur extrême : classe de débordement, jamais hors tableau
    CHECK_EQ_U(s.bin_count(JitterStats::kBins - 1), 1);
    CHECK_EQ_U(s.max_ns(), 50'000'000);
    JitterStats p;
    p.configure(1'000'000);
    for (int i = 0; i < 99; ++i) p.record(10'000);       // 99 réveils à 10 us
    p.record(500'000);                                   // un pic à 500 us
    CHECK(p.percentile_ns(0.99) <= 20'000);              // p99 : le pic n'y est pas
    CHECK(p.percentile_ns(1.0) >= 500'000);              // p100 : il y est
}

static void cycle_runs_read_update_write_in_order_without_drift(void) {
    SimClock clk;
    RecCycle cyc;
    cyc.clk = &clk;
    cyc.cost_ns = 200'000;
    RtLoop loop(Config{1'000'000, -1, 80, false, false}, clk, cyc);
    const int64_t t0 = clk.now_ns();
    loop.run(1000);
    CHECK(cyc.order[0] == 'R' && cyc.order[1] == 'U' && cyc.order[2] == 'W' && cyc.order[3] == 'R');   // ROB-05
    CHECK_EQ_U(cyc.last_cycle, 999);
    CHECK_EQ_U(loop.snapshot().cycles, 1000);
    CHECK_EQ_U(loop.snapshot().deadline_misses, 0);
    CHECK_EQ_U(loop.stats().max_ns(), 0);
    CHECK_EQ_U(loop.snapshot().worst_cycle_ns, 200'000);
    CHECK_EQ_U(clk.now_ns() - t0, 1000 * 1'000'000 + 200'000);   // 1000 périodes exactes : pas de dérive cumulée
}

static int64_t cost_overrun_at_cycle_100(uint64_t c) { return c == 101 ? 2'500'000 : 200'000; }   // le 101e cycle dure 2,5 périodes

static void a_missed_deadline_is_counted_published_and_the_schedule_is_recovered(void) {
    SimClock clk;
    RecCycle cyc;
    cyc.clk = &clk;
    cyc.cost_of = cost_overrun_at_cycle_100;
    RtLoop loop(Config{1'000'000, -1, 80, false, false}, clk, cyc);
    loop.run(200);
    const RtLoop::Snapshot s = loop.snapshot();
    CHECK_EQ_U(s.deadline_misses, 1);                    // ROB-05 : chaque dépassement est compté...
    CHECK_EQ_U(s.skipped_cycles, 2);                     // ...avec le nombre d'échéances sautées
    CHECK_EQ_U(s.worst_cycle_ns, 2'500'000);
    CHECK_EQ_U(s.cycles, 200);
    CHECK_EQ_U(loop.stats().max_ns(), 0);                // et la boucle est revenue sur ses échéances : plus de retard
}

static int64_t jitter_150us_every_50th(int64_t t) { return (t / 1'000'000) % 50 == 0 ? 150'000 : 0; }

static void injected_wake_latency_is_measured_and_judged_against_ten_percent(void) {
    SimClock clk;
    RecCycle cyc;
    cyc.clk = &clk;
    cyc.cost_ns = 100'000;
    clk.extra_latency = jitter_150us_every_50th;
    RtLoop loop(Config{1'000'000, -1, 80, false, false}, clk, cyc);
    loop.run(500);
    CHECK_EQ_U(loop.stats().max_ns(), 150'000);
    CHECK(!loop.stats().within_percent(10));             // 150 us > 100 us : ROB-04 non satisfait
    CHECK(loop.stats().within_percent(15));
    CHECK_EQ_U(loop.snapshot().max_latency_ns, 150'000);
    CHECK(loop.stats().mean_ns() > 0.0 && loop.stats().mean_ns() < 10'000.0);
}

static void the_loop_never_allocates(void) {
    SimClock clk;
    RecCycle cyc;
    cyc.clk = &clk;
    cyc.cost_ns = 100'000;
    clk.extra_latency = jitter_150us_every_50th;
    RtLoop loop(Config{1'000'000, -1, 80, false, false}, clk, cyc);
    g_allocs = 0;
    g_counting = true;
    loop.run(100'000);
    g_counting = false;
    CHECK_EQ_U(g_allocs.load(), 0);                      // QUA-01 : aucune allocation dans la boucle (100 000 cycles)
    g_counting = true;                                   // témoin positif : le compteur détecte bien une allocation
    { std::vector<int> v(10); (void)v; }
    g_counting = false;
    CHECK(g_allocs.load() >= 1);
}

// ---- PLT-02 : estimation du décalage d'horloge ----------------------------------------------------------
static uint64_t xs = 0x9E3779B97F4A7C15ull;
static uint64_t rnd() { xs ^= xs >> 12; xs ^= xs << 25; xs ^= xs >> 27; return xs * 2685821657736338717ull; }
static int64_t uni(int64_t lo, int64_t hi) { return lo + static_cast<int64_t>(rnd() % static_cast<uint64_t>(hi - lo + 1)); }

struct SimLink {                                          // horloge A3 = hôte x (1 + dérive) + décalage constant
    int64_t offset_ns = 3'200'000'000LL;
    double drift = 100e-6;
    int64_t sup_ns(int64_t host_ns) const { return host_ns + offset_ns + static_cast<int64_t>(static_cast<double>(host_ns) * drift); }
    int64_t true_offset_ns(int64_t host_ns) const { return sup_ns(host_ns) - host_ns; }
};

static void clock_sync_error_stays_below_1ms_and_below_its_own_bound(void) {
    SimLink link;
    ClockSync cs;
    int64_t host = 5'000'000'000LL, worst_err = 0;
    unsigned violations = 0;
    for (int i = 0; i < 6000; ++i) {                      // 10 min à 10 Hz, dérive 100 ppm
        host += 100'000'000;
        const int64_t d1 = uni(100'000, 400'000) + (rnd() % 100 == 0 ? uni(5'000'000, 20'000'000) : 0);   // pics rares
        const int64_t d2 = uni(100'000, 400'000) + (rnd() % 100 == 0 ? uni(5'000'000, 20'000'000) : 0);
        const int64_t proc = uni(0, 10'000'000);          // attente jusqu'à la prochaine trame d'état (jusqu'à 10 ms)
        const int64_t t1 = host, t4 = host + d1 + proc + d2;
        const uint64_t t2_us = static_cast<uint64_t>(link.sup_ns(host + d1) / 1000);
        const uint64_t t3_us = static_cast<uint64_t>(link.sup_ns(host + d1 + proc) / 1000);
        cs.add(t1, t4, t2_us, t3_us);
        if (i > 40) {
            const int64_t err = std::llabs(cs.offset_ns(t4) - link.true_offset_ns(t4));
            if (err > worst_err) worst_err = err;
            if (err > cs.error_bound_ns(t4) + 2'000) ++violations;      // la borne annoncée doit être une vraie borne (2 us de marge : quantification en us)
            if (!cs.within(1'000'000, t4)) ++violations;                // PLT-02 : <= 1 ms
        }
    }
    CHECK_EQ_U(violations, 0);
    CHECK(worst_err < 1'000'000);
    CHECK(worst_err > 0);                                  // le test mesure bien quelque chose (délais asymétriques)
}

static void clock_sync_publishes_one_degradation_event_per_violation(void) {
    SimLink link;
    ClockSync cs;
    int64_t host = 5'000'000'000LL;
    for (int i = 0; i < 40; ++i) {                          // liaison saine
        host += 100'000'000;
        cs.add(host, host + 400'000, static_cast<uint64_t>(link.sup_ns(host + 200'000) / 1000), static_cast<uint64_t>(link.sup_ns(host + 200'000) / 1000));
        CHECK(!cs.update_degraded(1'000'000, host + 400'000));
    }
    CHECK_EQ_U(cs.degrade_events(), 0);
    int fired = 0;
    for (int i = 0; i < 80; ++i) {                          // liaison dégradée : aller-retour de 6 ms (incertitude 3 ms)
        host += 100'000'000;
        cs.add(host, host + 6'000'000, static_cast<uint64_t>(link.sup_ns(host + 3'000'000) / 1000), static_cast<uint64_t>(link.sup_ns(host + 3'000'000) / 1000));
        if (cs.update_degraded(1'000'000, host + 6'000'000)) ++fired;
    }
    // La fenêtre garde d'abord les bons échantillons (32 x 100 ms) : la dégradation n'est constatée que quand ils vieillissent.
    CHECK_EQ_U(fired, 1);
    CHECK_EQ_U(cs.degrade_events(), 1);
    CHECK(!cs.within(1'000'000, host + 6'000'000));
}

// ---- SIL : boucle C++ -> liaison -> superviseur A3 (C) -> état renvoyé -------------------------------------
struct Sil : ILinkWriter {
    sv_params_t params;
    sv_t sv;
    sv_inputs_t in;
    sv_outputs_t out;
    sv_link_parser_t a3_parser;
    SafetyLinkClient* client = nullptr;
    int64_t next_tick_ns = 0;
    bool a3_alive = true;
    uint64_t status_seen = 0;
    sv_status_t last{};
    void write(const uint8_t* d, std::size_t n) noexcept override {   // octets hôte -> A3
        sv_frame_t f;
        sv_link_feed(&a3_parser, d, n);
        while (sv_link_next(&a3_parser, &f)) sv_on_frame(&sv, &f, static_cast<uint64_t>(now_ns / 1000));
    }
    void a3_step_to(int64_t t_ns) {                                    // A3 tourne à 1 kHz, indépendamment de la boucle
        while (next_tick_ns <= t_ns) {
            now_ns = next_tick_ns;
            in.now_us = static_cast<uint64_t>(next_tick_ns / 1000);
            in.power_rail_on = sv.power_allow;
            sv_step(&sv, &in, &out);
            if (out.status_due) {
                uint8_t pl[SV_STATUS_LEN], fr[SV_LINK_MAX_FRAME];
                sv_status_t st;
                sv_status(&sv, in.now_us, &st);
                const std::size_t m = sv_link_encode(fr, sizeof fr, SV_MSG_STATUS, 0, pl, static_cast<uint16_t>(sv_status_pack(pl, sizeof pl, &st)));
                client->feed(fr, m);
            }
            next_tick_ns += 1'000'000;
        }
        sv_status_t st;
        while (client->poll_status(st)) { last = st; ++status_seen; }
    }
    int64_t now_ns = 0;
};

struct SilCycle : ICycle {
    Sil* sil = nullptr;
    SafetyLinkClient* client = nullptr;
    SimClock* clk = nullptr;
    sv_cmd_t cmd{};
    uint32_t hb = 0;
    void read(uint64_t c, int64_t) noexcept override { cmd.cycle = static_cast<uint32_t>(c); }
    void update() noexcept override {}
    void write() noexcept override {
        sil->now_ns = clk->now_ns();
        client->send_cmd(cmd);
        if (cmd.cycle % 25 == 0) client->send_hb_cog(++hb, 1);   // cognition à 20 Hz (cycle de 2 ms)
    }
};

static Sil* g_sil = nullptr;
static void sil_on_sleep(int64_t t) { g_sil->a3_step_to(t); }

static void the_cpp_client_and_the_c_supervisor_interoperate_end_to_end(void) {
    static Sil sil;
    static SilCycle cyc;
    SimClock clk;
    uint8_t key[64];
    (void)key;
    {   // paramètres de référence par le chemin de production (sceau + validation)
        static uint8_t blob[4096];
        uint8_t k[64];
        FILE* f = std::fopen(SV_TEST_PARAMS_BIN, "rb");
        CHECK(f != nullptr);
        if (!f) return;
        const std::size_t n = std::fread(blob, 1, sizeof blob, f);
        std::fclose(f);
        f = std::fopen(SV_TEST_KEY_FILE, "rb");
        CHECK(f != nullptr);
        if (!f) return;
        char txt[200] = {0};
        const std::size_t tn = std::fread(txt, 1, sizeof txt - 1, f);
        std::fclose(f);
        std::size_t kn = 0;
        for (std::size_t i = 0; i + 1 < tn && kn < sizeof k; i += 2) { char h[3] = {txt[i], txt[i + 1], 0}; k[kn++] = static_cast<uint8_t>(std::strtoul(h, nullptr, 16)); }
        const char* why = "";
        CHECK_EQ_U(sv_params_load(blob, n, k, kn, &sil.params, &why), SV_PARAMS_OK);
    }
    std::memset(&sil.in, 0, sizeof sil.in);
    for (unsigned j = 0; j < SV_MAX_JOINTS; ++j) {
        sil.in.meas.pos[j] = 0.5f * (sil.params.joint_pos_min[j] + sil.params.joint_pos_max[j]);
        sil.in.meas.temp[j] = 30.0f; sil.in.meas.cur[j] = 1.0f; sil.in.meas.joint_valid[j] = true;
    }
    sil.in.meas.vbus = 24.0f; sil.in.meas.vbus_valid = true; sil.in.meas.imu_valid = true; sil.in.meas.accel_mag = 9.81f;
    sv_link_parser_init(&sil.a3_parser);
    SafetyLinkClient client(sil);
    sil.client = &client;
    sv_init(&sil.sv, &sil.params, 1'000'000);
    sil.next_tick_ns = clk.now_ns();
    cyc.sil = &sil; cyc.client = &client; cyc.clk = &clk;
    cyc.cmd.n = static_cast<uint8_t>(sil.params.n_joints); cyc.cmd.validity_ms = 20;
    for (unsigned j = 0; j < sil.params.n_joints; ++j) {
        cyc.cmd.j[j].mode = sil.params.joint_type[j];
        cyc.cmd.j[j].sp = sil.in.meas.pos[j]; cyc.cmd.j[j].vel_cap = 1.0f; cyc.cmd.j[j].eff_cap = 1.0f;
    }
    g_sil = &sil;
    clk.on_sleep = sil_on_sleep;
    RtLoop loop(Config{2'000'000, -1, 80, false, false}, clk, cyc);   // 500 Hz
    sil.in.ack = false;
    loop.run(200);                                         // 400 ms : A3 reste en ARRÊT DE PROTECTION (aucun acquittement)
    CHECK(sil.status_seen > 20);                           // A3 émet son état à >= 50 Hz et l'hôte le décode
    CHECK_EQ_U(sil.last.state, SV_STATE_PROTECTIVE_STOP);
    CHECK((sil.last.flags & SV_ST_POWER_ALLOW) == 0);
    CHECK(sil.last.age_loco_ms <= 3);                      // la trame de commande C++ est reconnue comme battement
    CHECK_EQ_U(sil.last.rejects, 0);                       // aucune trame de la boucle n'est rejetée par le décodeur C
    CHECK_EQ_U(sil.last.crc_errors, 0);
    sil.in.ack = true;
    loop.run(175);                                         // 350 ms d'appui sur le bouton physique
    sil.in.ack = false;
    loop.run(25);
    CHECK_EQ_U(sil.last.state, SV_STATE_CONTROLLED_STOP);  // l'hôte voit l'état atteint
    CHECK((sil.last.flags & SV_ST_POWER_ALLOW) != 0);
    CHECK_EQ_U(loop.snapshot().deadline_misses, 0);
    // La boucle de locomotion « plante » : plus aucune trame. A3 doit passer en ARRÊT DE PROTECTION en > 50 ms.
    const int64_t t_crash = clk.now_ns();
    int64_t t_protect = -1;
    for (int64_t t = t_crash; t < t_crash + 200'000'000; t += 1'000'000) {
        sil.a3_step_to(t);
        if (sil.out.state == SV_STATE_PROTECTIVE_STOP) { t_protect = t; break; }
    }
    CHECK(t_protect > 0);
    CHECK(t_protect - t_crash >= 48'000'000 && t_protect - t_crash <= 54'000'000);    // ~50 ms après la dernière trame
    sil.a3_step_to(t_protect + 30'000'000);
    CHECK_EQ_U(sil.last.state, SV_STATE_PROTECTIVE_STOP);   // et l'hôte en est informé par la liaison
    CHECK((sil.last.flags & SV_ST_POWER_ALLOW) == 0);
}

static void the_real_clock_loop_runs_and_reports_its_capabilities(void) {   // fumée : aucune affirmation de gigue hors cible RT
    MonotonicClock clk;
    struct Nop : ICycle { void read(uint64_t, int64_t) noexcept override {} void update() noexcept override {} void write() noexcept override {} } nop;
    RtLoop loop(Config{1'000'000, -1, 80, false, false}, clk, nop);
    const Capabilities caps = loop.setup();
    (void)caps;
    const int64_t t0 = clk.now_ns();
    loop.run(100);
    const int64_t el = clk.now_ns() - t0;
    CHECK_EQ_U(loop.snapshot().cycles, 100);
    CHECK(el >= 99'000'000);                                // 100 périodes de 1 ms au minimum
    CHECK(el < 2'000'000'000);                              // et pas de blocage
    std::printf("   boucle reelle (non temps reel, informatif) : max %lld us sur %llu cycles, fifo=%d rt_kernel=%d\n",
                static_cast<long long>(loop.stats().max_ns() / 1000), static_cast<unsigned long long>(loop.stats().count()),
                caps.fifo, caps.preempt_rt_kernel);
}

int main() {
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    RUN(jitter_stats_follow_the_rob04_criterion);
    RUN(cycle_runs_read_update_write_in_order_without_drift);
    RUN(a_missed_deadline_is_counted_published_and_the_schedule_is_recovered);
    RUN(injected_wake_latency_is_measured_and_judged_against_ten_percent);
    RUN(the_loop_never_allocates);
    RUN(clock_sync_error_stays_below_1ms_and_below_its_own_bound);
    RUN(clock_sync_publishes_one_degradation_event_per_violation);
    RUN(the_cpp_client_and_the_c_supervisor_interoperate_end_to_end);
    RUN(the_real_clock_loop_runs_and_reports_its_capabilities);
    TEST_DONE();
}
