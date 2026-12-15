// Types communs de l'exécutif (P2) : configuration, faits observés, contraintes dures, boîte aux lettres, utilitaires.
// Tout le calcul de décision est en ENTIERS (permille, nanosecondes) : les décisions se rejouent à l'identique sur toutes les
// plateformes (conventions §5). Les flottants ne servent qu'à lire des mesures ; aucune fonction transcendante.
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "acai/idl/idl.hpp"
#include "acai/platform/bus.hpp"
#include "acai/platform/clock.hpp"

namespace acai::executive {

using platform::TimeNs;
inline constexpr TimeNs kMs = 1'000'000;

// Les buts créés par l'exécutif lui-même (règles) ont le bit 63 : ils ne peuvent pas entrer en collision avec ceux des modules.
inline constexpr std::uint64_t kInternalGoalBit = 1ULL << 63;

struct SpeedLimits {  // plafonds de vitesse du plan selon l'état de sécurité (SEC-03 : RESTREINT = limites réduites)
  float nominal_mps = 1.0F;
  float restricted_mps = 0.3F;
  float degraded_mps = 0.5F;
};

inline float speed_cap_mps(const SpeedLimits& l, idl::SafetyState s, idl::ExecMode m) {
  if (s == idl::SafetyState::controlled_stop || s == idl::SafetyState::protective_stop) return 0.0F;
  if (s == idl::SafetyState::restricted) return l.restricted_mps;
  if (m == idl::ExecMode::degraded) return l.degraded_mps;
  return l.nominal_mps;
}

struct ExecConfig {
  // Énergie (permille de charge). Valeurs initiales à calibrer (cahier §0).
  std::int32_t battery_critical_permille = 150;
  std::int32_t battery_low_permille = 300;
  std::int32_t battery_resume_permille = 900;  // fin de la contrainte « recharge en cours »
  float temp_hot_c = 60.0F;
  float temp_ok_c = 55.0F;  // hystérésis thermique
  // Arbitrage (EXE-03)
  std::int64_t min_commit_ms = 3000;          // durée minimale d'engagement avant de changer de but de même classe
  std::int32_t switch_margin_permille = 150;  // avantage d'utilité exigé d'un challenger de même classe
  // Temps
  std::int64_t sensor_stale_ms = 3000;  // module ou mesure muets au-delà : tenus pour en panne (PLT-09)
  std::int64_t person_ttl_ms = 3000;
  std::int64_t ack_timeout_ms = 500;           // action ou commande sans retour d'A2
  std::int64_t nav_timeout_ms = 120'000;       // une navigation plus longue est abandonnée
  std::int64_t short_action_timeout_ms = 15'000;
  std::int64_t human_goal_ttl_ms = 600'000;    // EXE-07 : un ordre humain plus vieux n'est pas repris après un redémarrage
  std::int64_t stop_validity_ms = 2000;
  // Lieux (H7 : point de recharge défini)
  idl::PlanarPose base_pose{0.0, 0.0, 0.0};
  bool base_known = true;
  idl::PlanarPose rest_pose{0.5, 0.0, 0.0};
  SpeedLimits speed;
  std::size_t registry_capacity = 4096;
  std::size_t max_goals = 64;
};

// Retourne un texte d'erreur, vide si la configuration est cohérente.
inline std::string validate(const ExecConfig& c) {
  if (c.battery_critical_permille <= 0 || c.battery_critical_permille >= c.battery_low_permille) return "seuils batterie : 0 < critique < bas";
  if (c.battery_low_permille >= c.battery_resume_permille || c.battery_resume_permille > 1000) return "seuils batterie : bas < reprise <= 1000";
  if (c.temp_ok_c >= c.temp_hot_c) return "seuils thermiques : ok < chaud";
  if (c.min_commit_ms < 0 || c.switch_margin_permille < 0) return "hystérésis négative";
  if (c.ack_timeout_ms <= 0 || c.nav_timeout_ms <= 0 || c.short_action_timeout_ms <= 0) return "délais d'action non positifs";
  if (c.registry_capacity == 0 || c.max_goals == 0) return "capacités nulles";
  return {};
}

// Ce que l'exécutif sait du monde et de lui-même, avec le msg_id de la source de chaque fait (pour citer ses entrées, EXE-04).
struct Facts {
  TimeNs now = 0;
  bool battery_known = false;
  std::int32_t charge_permille = 1000;
  bool charging = false;
  bool docked = false;
  float temp_c = 25.0F;
  std::uint64_t battery_msg = 0;
  TimeNs battery_capture = 0;
  TimeNs battery_last = 0;       // instant de réception de la dernière mesure de batterie
  bool battery_stale = false;    // plus de mesure depuis sensor_stale_ms : énergie inconnue
  bool safety_known = false;
  idl::SafetyState safety = idl::SafetyState::nominal;
  std::uint64_t safety_msg = 0;
  TimeNs safety_last = 0;
  bool safety_stale = false;     // plus de nouvelles d'A3 depuis sensor_stale_ms : liaison perdue
  bool vision_ok = true;
  std::uint64_t vision_msg = 0;
  bool person_present = false;
  std::uint64_t person_msg = 0;
  bool stop_latched = false;  // un ordre d'arrêt humain est en vigueur jusqu'à un ordre « reprendre »
  std::uint64_t stop_msg = 0;
  bool critical_latch = false;  // charge critique : levée seulement à battery_resume_permille (hystérésis)
  bool low_latch = false;       // charge basse : idem
  bool thermal_latch = false;
};

// Contrainte dure (EXE-03) : exclut des buts. `abandons` : le but exclu est abandonné (cause durable) plutôt que suspendu.
struct Constraint {
  std::string id;
  std::string detail;
  std::uint8_t min_class_forbidden = 7;  // exclut les buts de classe >= cette valeur (7 = aucune classe)
  bool motion_only = false;              // n'exclut que les buts qui demandent un déplacement
  bool only_new = false;                 // n'exclut que les buts pas encore actifs (RESTREINT : pas de nouvelle tâche dynamique)
  bool abandons = false;
  std::vector<std::string> kinds_forbidden;  // exclut ces types de but, quelle que soit leur classe
  std::vector<std::string> kinds_exempt;     // ne touche jamais ces types de but (ex. le retour à la recharge)
  std::vector<std::uint64_t> sources;        // msg_id des faits qui l'ont déclenchée
};

inline bool needs_motion(const std::string& kind) {
  return kind == "explore" || kind == "goto" || kind == "return_to_charger" || kind == "come_here" || kind == "rest";
}

inline bool forbids(const Constraint& c, const idl::GoalState& g) {
  for (const auto& k : c.kinds_exempt) {
    if (k == g.kind) return false;
  }
  for (const auto& k : c.kinds_forbidden) {
    if (k == g.kind) return true;
  }
  if (static_cast<std::uint8_t>(g.goal_class) < c.min_class_forbidden) return false;
  if (c.motion_only && !needs_motion(g.kind)) return false;
  if (c.only_new && g.status == idl::GoalStatus::active) return false;
  return true;
}

// ---------------------------------------------------------------- utilitaires de présentation (en français, sans flottants)

inline const char* mode_name_fr(idl::ExecMode m) {
  switch (m) {
    case idl::ExecMode::initialization: return "initialisation";
    case idl::ExecMode::rest: return "repos";
    case idl::ExecMode::exploration: return "exploration";
    case idl::ExecMode::interaction: return "interaction";
    case idl::ExecMode::travel: return "déplacement";
    case idl::ExecMode::consolidation: return "consolidation";
    case idl::ExecMode::degraded: return "dégradé";
    case idl::ExecMode::safing: return "mise en sécurité";
  }
  return "inconnu";
}

inline const char* class_name_fr(idl::GoalClass c) {
  switch (c) {
    case idl::GoalClass::none: return "sans classe";
    case idl::GoalClass::safety: return "classe 1, sécurité des personnes et du robot";
    case idl::GoalClass::critical_constraint: return "classe 2, contraintes critiques d'énergie et d'intégrité";
    case idl::GoalClass::human_request: return "classe 3, demandes humaines";
    case idl::GoalClass::social: return "classe 4, interaction sociale";
    case idl::GoalClass::exploration: return "classe 5, exploration et curiosité";
    case idl::GoalClass::maintenance: return "classe 6, maintenance et consolidation";
  }
  return "inconnue";
}

// 149 -> "14,9 %"
inline std::string fmt_percent(std::int64_t permille) {
  const std::int64_t a = permille < 0 ? -permille : permille;
  return std::string(permille < 0 ? "-" : "") + std::to_string(a / 10) + "," + std::to_string(a % 10) + " %";
}

inline std::string hex_id(std::uint64_t id) {
  static constexpr char kDigits[] = "0123456789abcdef";
  std::string s = "0x";
  bool started = false;
  for (int shift = 60; shift >= 0; shift -= 4) {
    const auto d = static_cast<unsigned>((id >> static_cast<unsigned>(shift)) & 0xFU);
    if (d != 0 || started || shift == 0) {
      s.push_back(kDigits[d]);
      started = true;
    }
  }
  return s;
}

template <class T>
std::optional<T> decode(const platform::Message& m) {
  return idl::from_bytes<T>(m.payload);
}

inline idl::Param param(std::string key, std::string value) { return idl::Param{std::move(key), std::move(value)}; }

// Identifiants de but : décimal pour les buts des modules, hexadécimal pour ceux que l'exécutif crée lui-même (bits 62/63).
inline std::string fmt_goal_id(std::uint64_t id) { return id < (1ULL << 32) ? std::to_string(id) : hex_id(id); }

inline const std::string* find_param(const idl::Decision& d, const std::string& key) {
  for (const auto& p : d.params) {
    if (p.key == key) return &p.value;
  }
  return nullptr;
}

// Boîte aux lettres « exécuter jusqu'au bout » : un message reçu pendant le traitement d'un autre (réentrance via le bus
// synchrone) est mis en file et traité après, dans l'ordre d'arrivée. Sûre si plusieurs threads postent ; un seul traite à la fois.
template <class T>
class Mailbox {
 public:
  using Handler = std::function<void(T&)>;
  explicit Mailbox(Handler handler, std::size_t capacity = 1024) : handler_(std::move(handler)), capacity_(capacity) {}

  void post(T item) {
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (q_.size() >= capacity_) {
        q_.pop_front();  // file pleine : on perd le plus ancien, on le compte (PLT-09)
        ++dropped_;
      }
      q_.push_back(std::move(item));
      if (draining_) return;
      draining_ = true;
    }
    try {
      for (;;) {
        T next;
        {
          std::lock_guard<std::mutex> lock(mu_);
          if (q_.empty()) {
            draining_ = false;
            return;
          }
          next = std::move(q_.front());
          q_.pop_front();
        }
        handler_(next);
      }
    } catch (...) {
      std::lock_guard<std::mutex> lock(mu_);
      draining_ = false;
      throw;
    }
  }
  std::size_t depth() const {
    std::lock_guard<std::mutex> lock(mu_);
    return q_.size();
  }
  std::uint64_t dropped() const {
    std::lock_guard<std::mutex> lock(mu_);
    return dropped_;
  }

 private:
  Handler handler_;
  std::size_t capacity_;
  mutable std::mutex mu_;
  std::deque<T> q_;
  bool draining_ = false;
  std::uint64_t dropped_ = 0;
};

struct Inbound {
  std::string topic;
  platform::MessagePtr msg;
};

// Éditeur léger : un type, un topic, une source ; renseigne l'enveloppe via platform::Publisher.
template <class T>
class Out {
 public:
  Out(platform::Bus& bus, const platform::Clock& clock, const char* source, const char* topic) : pub_(bus, clock, source, topic) {}
  platform::MessagePtr send(const T& payload, TimeNs capture_ns, std::vector<std::uint64_t> causes = {}, std::uint32_t validity_ms = 0,
                            idl::Provenance prov = idl::Provenance::inferred, const char* frame = "map") {
    platform::PublishMeta meta;
    meta.capture_ns = capture_ns;
    meta.frame_id = frame;
    meta.cause_ids = std::move(causes);
    meta.provenance = prov;
    meta.validity_ms = validity_ms;
    return pub_.publish(payload, meta);
  }

 private:
  platform::Publisher<T> pub_;
};

}  // namespace acai::executive
