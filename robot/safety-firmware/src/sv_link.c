/* sv_link.c — trames de la liaison de sécurité et charges utiles (little-endian, sans allocation). */
#include <string.h>
#include "sv/sv_crc32.h"
#include "sv/sv_link.h"

static void put_u16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put_u32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_u64(uint8_t *p, uint64_t v) { for (int i = 0; i < 8; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static void put_f32(uint8_t *p, float f) { uint32_t u; memcpy(&u, &f, 4); put_u32(p, u); }
static uint16_t get_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static uint64_t get_u64(const uint8_t *p) { return (uint64_t)get_u32(p) | ((uint64_t)get_u32(p + 4) << 32); }
static float get_f32(const uint8_t *p) { uint32_t u = get_u32(p); float f; memcpy(&f, &u, 4); return f; }

size_t sv_link_encode(uint8_t *out, size_t cap, uint8_t type, uint16_t seq, const void *payload, uint16_t len)
{
    if (len > SV_LINK_MAX_PAYLOAD || cap < (size_t)len + SV_LINK_HEADER + SV_LINK_TRAILER) return 0;
    out[0] = SV_LINK_SOF1; out[1] = SV_LINK_SOF2; out[2] = SV_LINK_VERSION; out[3] = type;
    put_u16(out + 4, len);
    put_u16(out + 6, seq);
    if (len > 0) memcpy(out + SV_LINK_HEADER, payload, len);
    put_u32(out + SV_LINK_HEADER + len, sv_crc32(out + 2, 6u + len));
    return (size_t)len + SV_LINK_HEADER + SV_LINK_TRAILER;
}

void sv_link_parser_init(sv_link_parser_t *p) { memset(p, 0, sizeof *p); }

size_t sv_link_feed(sv_link_parser_t *p, const uint8_t *data, size_t n)
{
    const size_t cap = sizeof p->buf;
    const size_t consumed = n;
    size_t used = p->end - p->start;
    if (n >= cap) {                     /* flot plus gros que le tampon : on garde la fin */
        data += n - cap; n = cap; used = 0;
        p->start = 0; p->end = 0; p->overflows++;
    } else if (used + n > cap) {        /* on jette les octets les plus anciens */
        size_t drop = used + n - cap;
        p->start += drop; used -= drop; p->overflows++;
    }
    if (p->start != 0 && p->end + n > cap) {
        memmove(p->buf, p->buf + p->start, used);
        p->start = 0; p->end = used;
    }
    memcpy(p->buf + p->end, data, n);
    p->end += n;
    return consumed;
}

bool sv_link_next(sv_link_parser_t *p, sv_frame_t *out)
{
    for (;;) {
        size_t avail = p->end - p->start;
        while (avail >= 2 && !(p->buf[p->start] == SV_LINK_SOF1 && p->buf[p->start + 1] == SV_LINK_SOF2)) {
            p->start++; avail--; p->resyncs++;
        }
        if (avail < 2) {
            if (avail == 1 && p->buf[p->start] != SV_LINK_SOF1) { p->start++; p->resyncs++; }
            if (p->start == p->end) { p->start = 0; p->end = 0; }
            return false;
        }
        if (avail < SV_LINK_HEADER) return false;
        {
            const uint8_t *h = p->buf + p->start;
            uint16_t len = get_u16(h + 4);
            size_t total;
            if (h[2] != SV_LINK_VERSION || len > SV_LINK_MAX_PAYLOAD) {
                p->len_errors++; p->start++; continue;
            }
            total = (size_t)len + SV_LINK_HEADER + SV_LINK_TRAILER;
            if (avail < total) return false;
            if (sv_crc32(h + 2, 6u + len) != get_u32(h + SV_LINK_HEADER + len)) {
                p->crc_errors++; p->start++; continue;
            }
            out->type = h[3];
            out->seq = get_u16(h + 6);
            out->len = len;
            memcpy(out->payload, h + SV_LINK_HEADER, len);
            p->start += total;
            p->frames_ok++;
            if (p->start == p->end) { p->start = 0; p->end = 0; }
            return true;
        }
    }
}

#define CMD_HEAD 7u
#define CMD_JOINT 15u

size_t sv_cmd_pack(uint8_t *out, size_t cap, const sv_cmd_t *c)
{
    size_t o = CMD_HEAD;
    if (c->n > SV_MAX_JOINTS || cap < CMD_HEAD + CMD_JOINT * c->n) return 0;
    put_u32(out, c->cycle); put_u16(out + 4, c->validity_ms); out[6] = c->n;
    for (unsigned j = 0; j < c->n; j++) {
        out[o] = c->j[j].mode;
        put_f32(out + o + 1, c->j[j].sp);
        put_f32(out + o + 5, c->j[j].vel_cap);
        put_f32(out + o + 9, c->j[j].eff_cap);
        put_u16(out + o + 13, c->j[j].level);
        o += CMD_JOINT;
    }
    return o;
}

bool sv_cmd_unpack(const uint8_t *in, size_t len, sv_cmd_t *out)
{
    size_t o = CMD_HEAD;
    if (len < CMD_HEAD) return false;
    if (in[6] > SV_MAX_JOINTS || len != CMD_HEAD + CMD_JOINT * in[6]) return false;
    memset(out, 0, sizeof *out);
    out->cycle = get_u32(in); out->validity_ms = get_u16(in + 4); out->n = in[6];
    for (unsigned j = 0; j < out->n; j++) {
        out->j[j].mode = in[o];
        out->j[j].sp = get_f32(in + o + 1);
        out->j[j].vel_cap = get_f32(in + o + 5);
        out->j[j].eff_cap = get_f32(in + o + 9);
        out->j[j].level = get_u16(in + o + 13);
        o += CMD_JOINT;
    }
    return true;
}

size_t sv_hbcog_pack(uint8_t *out, size_t cap, const sv_hbcog_t *h)
{
    if (cap < 5) return 0;
    put_u32(out, h->counter); out[4] = h->exec_mode;
    return 5;
}

bool sv_hbcog_unpack(const uint8_t *in, size_t len, sv_hbcog_t *out)
{
    if (len != 5) return false;
    out->counter = get_u32(in); out->exec_mode = in[4];
    return true;
}

size_t sv_status_pack(uint8_t *o, size_t cap, const sv_status_t *s)
{
    if (cap < SV_STATUS_LEN) return 0;
    o[0] = s->state; o[1] = s->flags;
    put_u32(o + 2, s->faults_live); put_u32(o + 6, s->faults_latched);
    put_u16(o + 10, s->age_loco_ms); put_u16(o + 12, s->age_cog_ms);
    put_f32(o + 14, s->vbus); put_u32(o + 18, s->tick);
    put_u16(o + 22, s->clamps); put_u16(o + 24, s->rejects); put_u16(o + 26, s->seq_drops); put_u16(o + 28, s->crc_errors);
    put_u64(o + 30, s->sync_echo_t1_ns); put_u64(o + 38, s->sync_rx_us); put_u64(o + 46, s->sync_tx_us);
    return SV_STATUS_LEN;
}

bool sv_status_unpack(const uint8_t *i, size_t len, sv_status_t *s)
{
    if (len != SV_STATUS_LEN) return false;
    s->state = i[0]; s->flags = i[1];
    s->faults_live = get_u32(i + 2); s->faults_latched = get_u32(i + 6);
    s->age_loco_ms = get_u16(i + 10); s->age_cog_ms = get_u16(i + 12);
    s->vbus = get_f32(i + 14); s->tick = get_u32(i + 18);
    s->clamps = get_u16(i + 22); s->rejects = get_u16(i + 24); s->seq_drops = get_u16(i + 26); s->crc_errors = get_u16(i + 28);
    s->sync_echo_t1_ns = get_u64(i + 30); s->sync_rx_us = get_u64(i + 38); s->sync_tx_us = get_u64(i + 46);
    return true;
}

size_t sv_event_pack(uint8_t *o, size_t cap, const sv_event_t *e)
{
    if (cap < SV_EVENT_LEN) return 0;
    put_u64(o, e->t_us); put_u16(o + 8, e->code); put_u32(o + 10, (uint32_t)e->a); put_u32(o + 14, (uint32_t)e->b);
    return SV_EVENT_LEN;
}

bool sv_event_unpack(const uint8_t *i, size_t len, sv_event_t *e)
{
    if (len != SV_EVENT_LEN) return false;
    e->t_us = get_u64(i); e->code = get_u16(i + 8); e->a = (int32_t)get_u32(i + 10); e->b = (int32_t)get_u32(i + 14);
    return true;
}
