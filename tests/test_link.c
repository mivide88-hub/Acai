/* Tests de la liaison de sécurité (CYB-02) : format sur le fil, resynchronisation, détection d'erreurs. */
#include "tiny.h"
#include "sv/sv_crc32.h"
#include "sv/sv_link.h"

/* Trame HB_COG (seq 0x0102, compteur 0x0A0B0C0D, mode 3) : octets et CRC calculés avec zlib (Python). */
static const uint8_t HB_FRAME[17] = {0xa5,0x5a,0x01,0x02,0x05,0x00,0x02,0x01,0x0d,0x0c,0x0b,0x0a,0x03,0x0a,0x14,0x5d,0x65};

static void encode_matches_wire_fixture(void)
{
    const uint8_t pl[5] = {0x0d, 0x0c, 0x0b, 0x0a, 0x03};
    uint8_t out[32];
    size_t n = sv_link_encode(out, sizeof out, SV_MSG_HB_COG, 0x0102, pl, 5);
    CHECK_EQ_U(n, 17);
    CHECK(n == 17 && memcmp(out, HB_FRAME, 17) == 0);
}

static void encode_rejects_oversize_and_small_buffer(void)
{
    uint8_t big[SV_LINK_MAX_FRAME + 16];
    uint8_t pl[SV_LINK_MAX_PAYLOAD + 1] = {0};
    CHECK_EQ_U(sv_link_encode(big, sizeof big, 1, 0, pl, SV_LINK_MAX_PAYLOAD + 1), 0);
    CHECK_EQ_U(sv_link_encode(big, 11, 1, 0, pl, 0), 0);            /* 12 octets minimum */
    CHECK_EQ_U(sv_link_encode(big, 12, 1, 0, pl, 0), 12);
    CHECK_EQ_U(sv_link_encode(big, sizeof big, 1, 0, pl, SV_LINK_MAX_PAYLOAD), SV_LINK_MAX_FRAME);
}

static void parser_decodes_fixture(void)
{
    sv_link_parser_t p;
    sv_frame_t f;
    sv_link_parser_init(&p);
    sv_link_feed(&p, HB_FRAME, sizeof HB_FRAME);
    CHECK(sv_link_next(&p, &f));
    CHECK_EQ_U(f.type, SV_MSG_HB_COG);
    CHECK_EQ_U(f.seq, 0x0102);
    CHECK_EQ_U(f.len, 5);
    CHECK(f.len == 5 && f.payload[0] == 0x0d && f.payload[4] == 0x03);
    CHECK(!sv_link_next(&p, &f));
    CHECK_EQ_U(p.frames_ok, 1);
}

static void parser_resyncs_after_garbage_between_frames(void)
{
    sv_link_parser_t p;
    sv_frame_t f;
    uint8_t stream[96];
    size_t n = 0;
    const uint8_t junk1[5] = {0x00, 0xa5, 0x13, 0xa5, 0xa5};          /* A5 isolés, faux départs */
    const uint8_t junk2[4] = {0xa5, 0x5a, 0x09, 0x77};                  /* SOF suivi d'une version inconnue */
    memcpy(stream + n, junk1, sizeof junk1); n += sizeof junk1;
    memcpy(stream + n, HB_FRAME, 17); n += 17;
    memcpy(stream + n, junk2, sizeof junk2); n += sizeof junk2;
    memcpy(stream + n, HB_FRAME, 17); n += 17;
    sv_link_parser_init(&p);
    sv_link_feed(&p, stream, n);
    CHECK(sv_link_next(&p, &f));
    CHECK(sv_link_next(&p, &f));
    CHECK(!sv_link_next(&p, &f));
    CHECK_EQ_U(p.frames_ok, 2);
    CHECK(p.resyncs > 0);
}

static void parser_handles_byte_by_byte_feed(void)
{
    sv_link_parser_t p;
    sv_frame_t f;
    sv_link_parser_init(&p);
    for (size_t i = 0; i < sizeof HB_FRAME; i++) {
        CHECK(!sv_link_next(&p, &f));            /* jamais de trame avant le dernier octet */
        sv_link_feed(&p, &HB_FRAME[i], 1);
    }
    CHECK(sv_link_next(&p, &f));
}

static void parser_rejects_every_single_bit_flip(void)
{
    /* Un bit retourné n'importe où dans la trame ne doit jamais produire de trame acceptée. */
    {   /* témoin positif : la trame intacte est bien acceptée, sinon ce test passerait à vide */
        sv_link_parser_t p0;
        sv_frame_t f0;
        sv_link_parser_init(&p0);
        sv_link_feed(&p0, HB_FRAME, sizeof HB_FRAME);
        CHECK(sv_link_next(&p0, &f0));
    }
    for (size_t bit = 0; bit < sizeof HB_FRAME * 8; bit++) {
        uint8_t c[sizeof HB_FRAME];
        sv_link_parser_t p;
        sv_frame_t f;
        memcpy(c, HB_FRAME, sizeof c);
        c[bit / 8] ^= (uint8_t)(1u << (bit % 8));
        sv_link_parser_init(&p);
        sv_link_feed(&p, c, sizeof c);
        CHECK(!sv_link_next(&p, &f));
    }
}

/* Révélé par le contrôle par mutation : une trame d'une version future, avec un CRC correct, ne doit pas être lue
 * comme du protocole v1 (le CRC protège la version contre la corruption, pas contre un émetteur différent). */
static void parser_rejects_a_frame_with_valid_crc_but_unknown_protocol_version(void)
{
    uint8_t f[32];
    sv_link_parser_t p;
    sv_frame_t out;
    const uint8_t pl[5] = {0x0d, 0x0c, 0x0b, 0x0a, 0x03};
    const size_t n = sv_link_encode(f, sizeof f, SV_MSG_HB_COG, 7, pl, 5);
    uint32_t crc;
    f[2] = 2;                                         /* version 2 : inconnue de ce firmware */
    crc = sv_crc32(f + 2, 6u + 5u);                   /* CRC recalculé : valide à tous égards sauf la version */
    f[n - 4] = (uint8_t)crc; f[n - 3] = (uint8_t)(crc >> 8); f[n - 2] = (uint8_t)(crc >> 16); f[n - 1] = (uint8_t)(crc >> 24);
    sv_link_parser_init(&p);
    sv_link_feed(&p, f, n);
    CHECK(!sv_link_next(&p, &out));
    CHECK(p.len_errors >= 1);
    sv_link_feed(&p, HB_FRAME, sizeof HB_FRAME);      /* témoin positif : une trame v1 passe ensuite */
    CHECK(sv_link_next(&p, &out));
}

static void parser_delivers_valid_frame_hidden_behind_corrupt_length(void)
{
    /* En-tête corrompu annonçant 255 octets, suivi d'une trame valide : la trame doit être retrouvée
     * dès que le faux cadre est écarté, pas perdue. */
    sv_link_parser_t p;
    sv_frame_t f;
    uint8_t bad[6] = {0xa5, 0x5a, 0x01, 0x02, 0xff, 0x00};
    uint8_t filler[244];
    memset(filler, 0x00, sizeof filler);
    sv_link_parser_init(&p);
    sv_link_feed(&p, bad, sizeof bad);
    sv_link_feed(&p, HB_FRAME, sizeof HB_FRAME);
    CHECK(!sv_link_next(&p, &f));                 /* le faux cadre attend encore des octets */
    sv_link_feed(&p, filler, sizeof filler);      /* 6 + 17 + 244 = 267 = taille annoncée */
    CHECK(sv_link_next(&p, &f));
    CHECK_EQ_U(f.seq, 0x0102);
    CHECK(p.crc_errors >= 1);
}

static void parser_recovers_after_buffer_overflow(void)
{
    sv_link_parser_t p;
    sv_frame_t f;
    uint8_t noise[1500];
    for (size_t i = 0; i < sizeof noise; i++) noise[i] = (uint8_t)(i * 7u + 3u);
    sv_link_parser_init(&p);
    sv_link_feed(&p, noise, sizeof noise);
    CHECK(p.overflows > 0);
    while (sv_link_next(&p, &f)) { }              /* vider d'éventuels faux positifs : aucun attendu */
    sv_link_feed(&p, HB_FRAME, sizeof HB_FRAME);
    CHECK(sv_link_next(&p, &f));
    CHECK_EQ_U(f.type, SV_MSG_HB_COG);
}

static void parser_random_noise_yields_no_frame(void)
{
    sv_link_parser_t p;
    sv_frame_t f;
    uint32_t x = 2463534242u;
    unsigned frames = 0;
    sv_link_parser_init(&p);
    for (int i = 0; i < 200000; i++) {
        uint8_t b;
        x ^= x << 13; x ^= x >> 17; x ^= x << 5;      /* xorshift32, graine fixe */
        b = (uint8_t)x;
        sv_link_feed(&p, &b, 1);
        while (sv_link_next(&p, &f)) frames++;
    }
    CHECK_EQ_U(frames, 0);
    sv_link_feed(&p, HB_FRAME, sizeof HB_FRAME);   /* témoin positif après le bruit */
    CHECK(sv_link_next(&p, &f));
}

static void cmd_payload_layout_and_roundtrip(void)
{
    sv_cmd_t c, d;
    uint8_t b[SV_LINK_MAX_PAYLOAD];
    size_t n;
    memset(&c, 0, sizeof c);
    c.cycle = 0x11223344u; c.validity_ms = 20; c.n = 2;
    c.j[0].mode = SV_ACT_EFFORT; c.j[0].sp = 1.0f; c.j[0].vel_cap = 2.0f; c.j[0].eff_cap = 0.5f; c.j[0].level = 0x0102;
    c.j[1].mode = SV_ACT_LEVELS; c.j[1].sp = -1.0f; c.j[1].level = 7;
    n = sv_cmd_pack(b, sizeof b, &c);
    CHECK_EQ_U(n, 7 + 15 * 2);
    {   /* en-tête + première articulation, octet par octet */
        static const uint8_t want[22] = {0x44,0x33,0x22,0x11, 0x14,0x00, 0x02,
                                         0x02, 0x00,0x00,0x80,0x3f, 0x00,0x00,0x00,0x40, 0x00,0x00,0x00,0x3f, 0x02,0x01};
        CHECK(n >= 22 && memcmp(b, want, 22) == 0);
    }
    memset(&d, 0xEE, sizeof d);
    CHECK(sv_cmd_unpack(b, n, &d));
    CHECK_EQ_U(d.cycle, 0x11223344u);
    CHECK_EQ_U(d.validity_ms, 20);
    CHECK_EQ_U(d.n, 2);
    CHECK(d.j[0].mode == SV_ACT_EFFORT && d.j[0].sp == 1.0f && d.j[0].vel_cap == 2.0f && d.j[0].eff_cap == 0.5f);
    CHECK_EQ_U(d.j[0].level, 0x0102);
    CHECK(d.j[1].mode == SV_ACT_LEVELS && d.j[1].sp == -1.0f);
    CHECK_EQ_U(d.j[1].level, 7);
}

static void cmd_unpack_rejects_malformed(void)
{
    sv_cmd_t c, d;
    uint8_t b[SV_LINK_MAX_PAYLOAD];
    size_t n;
    memset(&c, 0, sizeof c);
    c.n = 2;
    n = sv_cmd_pack(b, sizeof b, &c);
    CHECK(n > 0 && sv_cmd_unpack(b, n, &d));       /* témoin positif */
    CHECK(!sv_cmd_unpack(b, n - 1, &d));          /* tronquée */
    CHECK(!sv_cmd_unpack(b, n + 1, &d));          /* trop longue */
    b[6] = SV_MAX_JOINTS + 1;                      /* nombre d'articulations hors borne */
    CHECK(!sv_cmd_unpack(b, n, &d));
    CHECK(!sv_cmd_unpack(b, 3, &d));
}

static void hbcog_payload_wire_format(void)
{
    sv_hbcog_t h = {0x0A0B0C0Du, 3}, g;
    uint8_t b[8];
    static const uint8_t want[5] = {0x0d, 0x0c, 0x0b, 0x0a, 0x03};
    CHECK_EQ_U(sv_hbcog_pack(b, sizeof b, &h), 5);
    CHECK(memcmp(b, want, 5) == 0);
    CHECK(sv_hbcog_unpack(b, 5, &g));
    CHECK_EQ_U(g.counter, 0x0A0B0C0Du);
    CHECK_EQ_U(g.exec_mode, 3);
    CHECK(!sv_hbcog_unpack(b, 4, &g));
}

static void status_roundtrip_has_fixed_length(void)
{
    sv_status_t s, r;
    uint8_t b[64];
    memset(&s, 0, sizeof s);
    s.state = 2; s.flags = 0xA5; s.faults_live = 0x00012345u; s.faults_latched = 0x80000001u;
    s.age_loco_ms = 12; s.age_cog_ms = 345; s.vbus = 24.5f; s.tick = 987654u;
    s.clamps = 1; s.rejects = 2; s.seq_drops = 3; s.crc_errors = 4;
    s.sync_echo_t1_ns = 0x0102030405060708ull; s.sync_rx_us = 0x1112131415161718ull; s.sync_tx_us = 0x2122232425262728ull;
    CHECK_EQ_U(sv_status_pack(b, sizeof b, &s), SV_STATUS_LEN);
    CHECK(sv_status_unpack(b, SV_STATUS_LEN, &r));
    CHECK(r.state == 2 && r.flags == 0xA5 && r.faults_live == 0x00012345u && r.faults_latched == 0x80000001u);
    CHECK(r.age_loco_ms == 12 && r.age_cog_ms == 345 && r.vbus == 24.5f && r.tick == 987654u);
    CHECK(r.clamps == 1 && r.rejects == 2 && r.seq_drops == 3 && r.crc_errors == 4);
    CHECK(r.sync_echo_t1_ns == 0x0102030405060708ull && r.sync_rx_us == 0x1112131415161718ull);
    CHECK(r.sync_tx_us == 0x2122232425262728ull);
    CHECK(!sv_status_unpack(b, SV_STATUS_LEN - 1, &r));
}

static void event_roundtrip_has_fixed_length(void)
{
    sv_event_t e = {0x0102030405060708ull, 0x0A0B, -5, 123456}, r;
    uint8_t b[32];
    CHECK_EQ_U(sv_event_pack(b, sizeof b, &e), SV_EVENT_LEN);
    CHECK(sv_event_unpack(b, SV_EVENT_LEN, &r));
    CHECK(r.t_us == 0x0102030405060708ull && r.code == 0x0A0B && r.a == -5 && r.b == 123456);
    CHECK(!sv_event_unpack(b, SV_EVENT_LEN + 1, &r));
}

int main(void)
{
    RUN(encode_matches_wire_fixture);
    RUN(encode_rejects_oversize_and_small_buffer);
    RUN(parser_decodes_fixture);
    RUN(parser_resyncs_after_garbage_between_frames);
    RUN(parser_handles_byte_by_byte_feed);
    RUN(parser_rejects_every_single_bit_flip);
    RUN(parser_rejects_a_frame_with_valid_crc_but_unknown_protocol_version);
    RUN(parser_delivers_valid_frame_hidden_behind_corrupt_length);
    RUN(parser_recovers_after_buffer_overflow);
    RUN(parser_random_noise_yields_no_frame);
    RUN(cmd_payload_layout_and_roundtrip);
    RUN(cmd_unpack_rejects_malformed);
    RUN(hbcog_payload_wire_format);
    RUN(status_roundtrip_has_fixed_length);
    RUN(event_roundtrip_has_fixed_length);
    TEST_DONE();
}
