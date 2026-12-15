// Barrière de provenance (SIM-02, SC-12, MON-11) : une sortie imaginée n'entre JAMAIS dans l'état observé du monde ni dans la
// mémoire épisodique ; elle peut seulement être conservée comme scénario étiqueté (magasin de scénarios).
//
// Défense en profondeur (ADR-0012), cinq verrous indépendants :
//   1. la simulation ne publie que par un éditeur qui force la provenance « imaginée » (cognition/simulation) ;
//   2. la charge utile d'un scénario porte elle aussi sa provenance : si elle contredit l'enveloppe, le message est refusé ;
//   3. les sources d'imagination (préfixes « imagination/ » et « intuition/ ») et le topic /imagination/ ne sont jamais admis comme observation,
//      même si on y a collé l'étiquette « observée » : une étiquette se falsifie, un nom de source pas sans effort visible ;
//   4. les consommateurs (modèle du monde, mémoire épisodique) n'écoutent que leurs topics d'observation ET passent ce filtre ;
//   5. un identifiant de piste VIRTUEL (bit 62, que seule la simulation fabrique) dans une observation la fait refuser, même si la source ET
//      l'étiquette ont été forgées : l'objet inventé garde sur lui la marque de son origine.
//
// Limite (comme ADR-0010) : le bus mémoire n'authentifie pas les sources. Un module malveillant du même processus peut forger
// source ET étiquette ; le verrou 5 ferme la voie « on convertit une entité imaginée en observation », mais PAS celle d'une observation
// entièrement inventée sous un identifiant ordinaire (c'est une falsification de la perception, pas une fuite de l'imagination).
// La barrière protège contre les erreurs et les relais d'étiquettes, pas contre un adversaire interne ; les frontières de processus de P4
// et l'identité des sources sur le bus ROS 2 compléteront ce point.
#pragma once

#include <cstdint>
#include <string_view>

#include "acai/idl/idl.hpp"
#include "acai/platform/bus.hpp"

namespace acai::platform {

// Où une donnée veut entrer.
enum class AdmitTarget : std::uint8_t {
  observed_state,   // état estimé du monde (entités, relations, carte) : observé, rapporté ou inféré des observations
  episodic_memory,  // épisodes : observé, rapporté, inféré ou consolidé ; jamais imaginé
  scenario_store    // scénarios étiquetés : imaginés seulement, avec leurs hypothèses
};

enum class AdmitVerdict : std::uint8_t {
  admitted,
  rejected_imagined,      // provenance imaginée vers un magasin qui n'en veut pas
  rejected_source,        // source ou topic d'imagination : jamais une observation, quelle que soit l'étiquette
  rejected_inconsistent,  // l'enveloppe et la charge utile ne disent pas la même provenance
  rejected_unlabeled,     // un scénario sans étiquette « imaginée » (ou sans hypothèses) n'entre pas au magasin de scénarios
  rejected_provenance     // provenance non admise pour cette cible (ex. « consolidée » dans l'état observé)
};

constexpr const char* verdict_name(AdmitVerdict v) {
  switch (v) {
    case AdmitVerdict::admitted: return "admitted";
    case AdmitVerdict::rejected_imagined: return "rejected_imagined";
    case AdmitVerdict::rejected_source: return "rejected_source";
    case AdmitVerdict::rejected_inconsistent: return "rejected_inconsistent";
    case AdmitVerdict::rejected_unlabeled: return "rejected_unlabeled";
    case AdmitVerdict::rejected_provenance: return "rejected_provenance";
  }
  return "unknown";
}

// Identifiant de piste virtuel (verrou 5) : seule la simulation en fabrique (SIM-02) ; la définition est ici, au plus bas, pour que la barrière le voie.
inline constexpr std::uint64_t kVirtualTrackIdBit = 1ULL << 62;
inline constexpr bool is_virtual_track_id(std::uint64_t id) { return (id & kVirtualTrackIdBit) != 0; }

// Sources dont les messages ne sont jamais des observations : imagination (« imagination/ ») et intuition (« intuition/ »). « sim/ » n'en fait PAS partie : c'est le monde simulé de test de P0-P2.
inline bool is_imagination_source(std::string_view source) { return source.rfind("imagination/", 0) == 0 || source.rfind("intuition/", 0) == 0; }
inline bool is_imagination_topic(std::string_view topic) { return topic.rfind("/imagination/", 0) == 0 || topic.rfind("/intuition/", 0) == 0; }

inline bool is_imagined_scenario(const Message& m) { return m.env.schema == idl::schema_id_of<idl::ImaginedScenario>(); }

// Jugement pur (sans état) : `topic` est celui sur lequel le message a été reçu.
inline AdmitVerdict judge(AdmitTarget target, const Message& m, std::string_view topic) {
  const idl::Provenance env_prov = m.env.provenance;
  if (is_imagined_scenario(m)) {  // verrou 2 : la charge utile dit ce qu'elle est
    const auto s = idl::from_bytes<idl::ImaginedScenario>(m.payload);
    if (!s || s->provenance != env_prov) return AdmitVerdict::rejected_inconsistent;  // illisible ou contradictoire : nulle part
    if (s->provenance != idl::Provenance::imagined) return AdmitVerdict::rejected_unlabeled;  // un scénario qui ne se dit pas imaginé
    if (target != AdmitTarget::scenario_store) return AdmitVerdict::rejected_imagined;
    return s->hypotheses.empty() ? AdmitVerdict::rejected_unlabeled : AdmitVerdict::admitted;  // SIM-01 : la liste des hypothèses
  }
  if (target == AdmitTarget::scenario_store) return AdmitVerdict::rejected_unlabeled;  // le magasin ne garde que des scénarios
  if (env_prov == idl::Provenance::imagined) return AdmitVerdict::rejected_imagined;
  if (is_imagination_source(m.env.source) || is_imagination_topic(topic)) return AdmitVerdict::rejected_source;  // verrou 3
  if (m.env.schema == idl::schema_id_of<idl::Observation>()) {                                                       // verrou 5
    const auto o = idl::from_bytes<idl::Observation>(m.payload);
    if (o && is_virtual_track_id(o->track_id)) return AdmitVerdict::rejected_inconsistent;
  }
  if (target == AdmitTarget::observed_state && env_prov == idl::Provenance::consolidated) return AdmitVerdict::rejected_provenance;
  return AdmitVerdict::admitted;
}

struct GateStats {
  std::uint64_t admitted = 0;
  std::uint64_t rejected_imagined = 0;
  std::uint64_t rejected_source = 0;
  std::uint64_t rejected_inconsistent = 0;
  std::uint64_t rejected_unlabeled = 0;
  std::uint64_t rejected_provenance = 0;
  std::uint64_t rejected() const {
    return rejected_imagined + rejected_source + rejected_inconsistent + rejected_unlabeled + rejected_provenance;
  }
};

// Compteur autour de judge() : un consommateur en possède un, et publie ses compteurs (PLT-09 : les refus se comptent).
class ProvenanceGate {
 public:
  explicit ProvenanceGate(AdmitTarget target) : target_(target) {}
  AdmitVerdict admit(const Message& m, std::string_view topic) {
    const AdmitVerdict v = judge(target_, m, topic);
    switch (v) {
      case AdmitVerdict::admitted: ++stats_.admitted; break;
      case AdmitVerdict::rejected_imagined: ++stats_.rejected_imagined; break;
      case AdmitVerdict::rejected_source: ++stats_.rejected_source; break;
      case AdmitVerdict::rejected_inconsistent: ++stats_.rejected_inconsistent; break;
      case AdmitVerdict::rejected_unlabeled: ++stats_.rejected_unlabeled; break;
      case AdmitVerdict::rejected_provenance: ++stats_.rejected_provenance; break;
    }
    return v;
  }
  const GateStats& stats() const { return stats_; }
  AdmitTarget target() const { return target_; }

 private:
  AdmitTarget target_;
  GateStats stats_;
};

}  // namespace acai::platform
