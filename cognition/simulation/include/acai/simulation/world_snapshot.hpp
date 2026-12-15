// Copie isolée du modèle du monde (SIM-01). La simulation ne voit JAMAIS le modèle du monde lui-même : elle reçoit une copie
// par valeur, prise à un instant et à une version précis ; elle peut la modifier à volonté sans effet sur la réalité.
//
// Le modèle du monde de P1 n'est pas dans ce dépôt : `WorldSnapshotSource` est le point d'intégration. Tant que P1 n'est pas là,
// sim/standins.hpp fournit un double de test (étiqueté comme tel). Contrat que P1 doit respecter : snapshot() ne retourne que des
// données observées, rapportées ou inférées (jamais imaginées, SIM-02) et ne donne aucun accès en écriture au modèle.
#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "acai/platform/clock.hpp"
#include "acai/platform/provenance.hpp"

namespace acai::simulation {

struct SnapEntity {
  std::uint64_t track_id = 0;
  std::string label;
  std::array<double, 3> position{};  // repère map, mètres
  std::array<double, 3> velocity{};  // m/s ; significatif seulement si velocity_known
  bool velocity_known = false;
  double sd_m = 0.0;                 // écart-type de position
  std::int32_t existence_permille = 1000;
  double radius_m = 0.3;             // emprise pour les collisions
  bool dynamic = false;              // vu en mouvement
  platform::TimeNs last_seen_ns = 0;
  bool operator==(const SnapEntity&) const = default;
};

struct WorldSnapshot {
  std::uint64_t version = 0;         // version du modèle du monde au moment de la copie
  platform::TimeNs time_ns = 0;
  std::array<double, 3> robot_position{};
  double robot_yaw_rad = 0.0;
  std::vector<SnapEntity> entities;  // triées par track_id croissant
  bool operator==(const WorldSnapshot&) const = default;
};

class WorldSnapshotSource {
 public:
  virtual ~WorldSnapshotSource() = default;
  virtual WorldSnapshot snapshot() const = 0;  // copie par valeur : la simulation n'a aucun accès en écriture au modèle
};

namespace detail {
inline void mix(std::uint64_t& h, const void* data, std::size_t n) {
  const auto* p = static_cast<const std::uint8_t*>(data);
  for (std::size_t i = 0; i < n; ++i) {
    h ^= p[i];
    h *= 0x100000001B3ULL;
  }
}
template <class T>
inline void mix_value(std::uint64_t& h, const T& v) {
  mix(h, &v, sizeof(v));
}
}  // namespace detail

// Empreinte FNV-1a d'un instantané (champ par champ, doubles par leur motif binaire) : sert à prouver qu'une simulation n'a rien changé.
inline std::uint64_t snapshot_hash(const WorldSnapshot& s) {
  std::uint64_t h = 0xCBF29CE484222325ULL;
  detail::mix_value(h, s.version);
  detail::mix_value(h, s.time_ns);
  for (const double d : s.robot_position) detail::mix_value(h, d);
  detail::mix_value(h, s.robot_yaw_rad);
  for (const SnapEntity& e : s.entities) {
    detail::mix_value(h, e.track_id);
    detail::mix(h, e.label.data(), e.label.size());
    for (const double d : e.position) detail::mix_value(h, d);
    for (const double d : e.velocity) detail::mix_value(h, d);
    detail::mix_value(h, e.velocity_known);
    detail::mix_value(h, e.sd_m);
    detail::mix_value(h, e.existence_permille);
    detail::mix_value(h, e.radius_m);
    detail::mix_value(h, e.dynamic);
    detail::mix_value(h, e.last_seen_ns);
  }
  return h;
}

// Identifiants d'entités imaginées : le bit 62 est levé, jamais un identifiant de piste réel (les pistes réelles n'ont pas ce bit).
inline constexpr std::uint64_t kVirtualIdBit = platform::kVirtualTrackIdBit;  // une seule définition (platform), vue aussi par la barrière de provenance
inline constexpr bool is_virtual_id(std::uint64_t id) { return platform::is_virtual_track_id(id); }

}  // namespace acai::simulation
