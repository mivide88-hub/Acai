// safety_client.hpp — côté calculateur de la liaison de sécurité (CYB-02) : encode les trames vers le superviseur A3
// et décode ses trames d'état. Réutilise le codec C du firmware (une seule implémentation du protocole).
#pragma once
#include <cstddef>
#include <cstdint>

extern "C" {
#include "sv/sv_link.h"
}

namespace acai::rt {

class ILinkWriter {
public:
    virtual ~ILinkWriter() = default;
    virtual void write(const uint8_t* data, std::size_t n) noexcept = 0;
};

class SafetyLinkClient {
public:
    explicit SafetyLinkClient(ILinkWriter& w) noexcept : w_(w) { sv_link_parser_init(&parser_); }

    // La trame de commande est AUSSI le battement de la locomotion : la boucle en envoie une à chaque cycle.
    void send_cmd(const sv_cmd_t& c) noexcept {
        uint8_t pl[SV_LINK_MAX_PAYLOAD];
        send(SV_MSG_CMD, seq_cmd_++, pl, sv_cmd_pack(pl, sizeof pl, &c));
    }
    void send_hb_cog(uint32_t counter, uint8_t exec_mode) noexcept {
        uint8_t pl[8];
        const sv_hbcog_t h{counter, exec_mode};
        send(SV_MSG_HB_COG, seq_cog_++, pl, sv_hbcog_pack(pl, sizeof pl, &h));
    }
    void send_req_state(sv_state_t s) noexcept {            // seul un état plus restrictif sera accepté par A3
        const uint8_t b = static_cast<uint8_t>(s);
        send(SV_MSG_REQ_STATE, seq_misc_++, &b, 1);
    }
    void send_req_recover() noexcept { send(SV_MSG_REQ_RECOVER, seq_misc_++, nullptr, 0); }
    void send_sync(uint64_t t1_ns) noexcept {
        uint8_t pl[8];
        for (int i = 0; i < 8; ++i) pl[i] = static_cast<uint8_t>(t1_ns >> (8 * i));
        send(SV_MSG_SYNC, seq_misc_++, pl, 8);
    }

    void feed(const uint8_t* data, std::size_t n) noexcept { sv_link_feed(&parser_, data, n); }
    // Dernier état de sécurité complet reçu (false si aucun nouveau).
    bool poll_status(sv_status_t& out) noexcept {
        sv_frame_t f;
        bool got = false;
        while (sv_link_next(&parser_, &f)) {
            sv_status_t st;
            if (f.type == SV_MSG_STATUS && sv_status_unpack(f.payload, f.len, &st)) { out = st; got = true; }
        }
        return got;
    }

private:
    void send(uint8_t type, uint16_t seq, const void* pl, std::size_t n) noexcept {
        uint8_t fr[SV_LINK_MAX_FRAME];
        const std::size_t m = sv_link_encode(fr, sizeof fr, type, seq, pl, static_cast<uint16_t>(n));
        if (m > 0) w_.write(fr, m);
    }
    ILinkWriter& w_;
    sv_link_parser_t parser_;
    uint16_t seq_cmd_ = 0, seq_cog_ = 0, seq_misc_ = 0;
};

}  // namespace acai::rt
