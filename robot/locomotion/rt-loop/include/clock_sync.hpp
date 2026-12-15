// clock_sync.hpp — estimation continue du décalage d'horloge calculateur <-> superviseur A3 (PLT-02).
// Échange de type NTP : l'hôte envoie SYNC(t1), A3 renvoie dans son état t1 (écho), t2 (réception) et t3 (émission,
// horloge A3, en microsecondes) ; l'hôte note t4 à la réception. Décalage = ((t2-t1)+(t3-t4))/2 ; aller-retour =
// (t4-t1)-(t3-t2). On retient l'échantillon dont la borne d'erreur (rtt/2 + dérive x âge) est la plus petite : un pic de
// latence ne dégrade pas l'estimation. L'exigence PLT-02 (<= 1 ms) est vérifiée sur CETTE borne, pas sur un souhait.
#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

namespace acai::rt {

class ClockSync {
public:
    static constexpr std::size_t kWindow = 32;
    static constexpr int64_t kDriftDivisor = 5000;      // dérive maximale supposée : 200 ppm (1/5000)

    void add(int64_t t1_ns, int64_t t4_ns, uint64_t t2_us, uint64_t t3_us) noexcept {
        const int64_t t2 = static_cast<int64_t>(t2_us) * 1000, t3 = static_cast<int64_t>(t3_us) * 1000;
        const int64_t rtt = (t4_ns - t1_ns) - (t3 - t2);
        if (rtt < 0) return;                            // mesure incohérente : ignorée
        ring_[head_] = {((t2 - t1_ns) + (t3 - t4_ns)) / 2, rtt, t4_ns};
        head_ = (head_ + 1) % kWindow;
        if (n_ < kWindow) ++n_;
    }
    bool has_estimate() const noexcept { return n_ > 0; }
    // Décalage estimé (horloge A3 - horloge hôte, ns) au moment now_ns.
    int64_t offset_ns(int64_t now_ns) const noexcept { return best(now_ns).offset; }
    // Borne de l'erreur d'estimation à now_ns.
    int64_t error_bound_ns(int64_t now_ns) const noexcept {
        const Sample b = best(now_ns);
        return b.rtt / 2 + (now_ns - b.at) / kDriftDivisor;
    }
    bool within(int64_t limit_ns, int64_t now_ns) const noexcept { return n_ > 0 && error_bound_ns(now_ns) <= limit_ns; }
    // Suit les transitions vers l'état dégradé : « un dépassement publie un événement de dégradation ».
    // Retourne true à chaque PASSAGE de conforme à dégradé.
    bool update_degraded(int64_t limit_ns, int64_t now_ns) noexcept {
        const bool ok = within(limit_ns, now_ns);
        const bool fresh_violation = !ok && !degraded_;
        degraded_ = !ok;
        if (fresh_violation) ++degrade_events_;
        return fresh_violation;
    }
    uint32_t degrade_events() const noexcept { return degrade_events_; }

private:
    struct Sample { int64_t offset = 0, rtt = 0, at = 0; };
    Sample best(int64_t now_ns) const noexcept {
        Sample b;
        int64_t best_score = INT64_MAX;
        for (std::size_t i = 0; i < n_; ++i) {
            const int64_t score = ring_[i].rtt / 2 + (now_ns - ring_[i].at) / kDriftDivisor;
            if (score < best_score) { best_score = score; b = ring_[i]; }
        }
        return b;
    }
    std::array<Sample, kWindow> ring_{};
    std::size_t head_ = 0, n_ = 0;
    bool degraded_ = false;
    uint32_t degrade_events_ = 0;
};

}  // namespace acai::rt
