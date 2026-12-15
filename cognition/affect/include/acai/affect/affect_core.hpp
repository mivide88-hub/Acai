// Affect, noyau pur (AFF-01 à AFF-07, AFF-09) : les six étages, sans bus ni horloge, donc testables et rejouables.
//
//   1. évaluation (Appraiser)      : un événement est noté sur sept dimensions dans [0, 1], chacune justifiée (AFF-02)
//   2. besoins et motivations      : énergie, température, usure, connectivité, maintenance → seuils, hystérésis, urgence (AFF-04)
//   3. états affectifs             : sept variables bornées, dynamique définie (AFF-03) ; un seul composant les écrit
//   4. régulation                  : habituation, anti-ruminage, fatigue, plancher de prudence selon l'état de sécurité
//   5. influence                   : modulation de PARAMÈTRES bornés, jamais un ordre moteur (AFF-05), bornes vérifiées (AFF-06)
//   6. expression + transparence   : intention d'expression fonction des seuls états ; variables et causes sur demande (AFF-09)
//
// Honnêteté fonctionnelle (PRN-10, AFF-09) : ces variables sont des INDICATEURS DE RÉGULATION qui pilotent des paramètres ; aucun
// texte produit ici n'affirme une expérience subjective (voir has_experiential_claim, vérifié en test sur toutes les branches).
//
// Déterminisme (ADR-0007) : tout est en entiers (permille, micro-permille, ms) ; les rares flottants (distances) n'utilisent que
// + - * / sqrt. Les états sont tenus en micro-permille pour que de petits pas de temps ne s'arrondissent pas à zéro.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "acai/idl/idl.hpp"
#include "acai/p3/modulation.hpp"
#include "acai/platform/clock.hpp"

namespace acai::affect {

using platform::TimeNs;
inline constexpr TimeNs kMs = 1'000'000;
inline constexpr std::size_t kVars = 7;
inline constexpr std::size_t kNeeds = 5;
inline constexpr std::int64_t kMicro = 1'000'000;  // micro-permille par permille

inline std::int32_t i32(std::int64_t v) { return static_cast<std::int32_t>(std::clamp<std::int64_t>(v, INT32_MIN, INT32_MAX)); }
inline std::int32_t clamp_pm(std::int64_t v) { return static_cast<std::int32_t>(std::clamp<std::int64_t>(v, 0, 1000)); }

// Conversion flottant -> entier SATURANTE (AFF-06 : les bornes doivent tenir quoi qu'arrive du bus). Un flottant publié (position, covariance,
// probabilité) peut valoir n'importe quoi, NaN et l'infini compris ; convertir directement hors plage est un comportement indéfini, et la
// valeur obtenue dépend de la machine. NaN est lu « inconnu, donc très grand », jamais comme 0 : un NaN ne passe pas pour une mesure nulle.
// Les bornes sont loin de celles de int64 : les opérations qui suivent (soustraction, produit par un permille) ne débordent pas.
inline std::int64_t sat64(double v) {
  constexpr double kLim = 9.0e15;  // < 2^53 : exactement représentable
  if (!(v == v) || v >= kLim) return static_cast<std::int64_t>(kLim);
  if (v <= -kLim) return -static_cast<std::int64_t>(kLim);
  return static_cast<std::int64_t>(v);
}
// Une coordonnée du monde est plausible si elle est finie et à moins de 100 km de l'origine ; sinon la donnée est refusée à l'entrée
// (et comptée), jamais évaluée : une position absurde ne doit pas devenir un but de curiosité ni une émotion.
inline constexpr double kMaxWorldCoord_m = 1.0e5;
inline bool plausible_coord(double v) { return v >= -kMaxWorldCoord_m && v <= kMaxWorldCoord_m; }  // faux pour NaN : les comparaisons échouent
inline bool plausible_xyz(const std::array<double, 3>& p) { return plausible_coord(p[0]) && plausible_coord(p[1]) && plausible_coord(p[2]); }
// Une incertitude ou une covariance diagonale plausible : finie, d'amplitude raisonnable (le signe est borné à 0 par l'appelant).
inline bool plausible_spread(double v) { return v >= -1.0e12 && v <= 1.0e12; }
constexpr std::size_t ix(idl::AffectVar v) { return static_cast<std::size_t>(v); }
constexpr std::size_t ix(idl::NeedKind n) { return static_cast<std::size_t>(n); }
constexpr std::size_t ix(idl::AppraisalDim d) { return static_cast<std::size_t>(d); }

// 625 -> "62,5 %" (affichage sans flottant)
inline std::string fmt_pm(std::int64_t pm) {
  const std::int64_t a = pm < 0 ? -pm : pm;
  std::string s = (pm < 0 ? "-" : "") + std::to_string(a / 10);
  if (a % 10 != 0) s += "," + std::to_string(a % 10);
  return s + " %";
}

inline const char* var_name_fr(idl::AffectVar v) {
  switch (v) {
    case idl::AffectVar::valence: return "valence";
    case idl::AffectVar::activation: return "activation";
    case idl::AffectVar::curiosity: return "curiosité";
    case idl::AffectVar::confidence: return "confiance";
    case idl::AffectVar::caution: return "prudence";
    case idl::AffectVar::frustration: return "frustration";
    case idl::AffectVar::social_engagement: return "engagement social";
  }
  return "inconnue";
}
inline const char* need_name_fr(idl::NeedKind n) {
  switch (n) {
    case idl::NeedKind::energy: return "énergie";
    case idl::NeedKind::temperature: return "température";
    case idl::NeedKind::wear: return "usure";
    case idl::NeedKind::connectivity: return "connectivité";
    case idl::NeedKind::maintenance: return "maintenance";
  }
  return "inconnu";
}
inline const char* tone_name_fr(idl::ExpressionTone t) {
  switch (t) {
    case idl::ExpressionTone::neutral: return "neutre";
    case idl::ExpressionTone::attentive: return "attentif";
    case idl::ExpressionTone::curious: return "curieux";
    case idl::ExpressionTone::cautious: return "prudent";
    case idl::ExpressionTone::concerned: return "préoccupé";
    case idl::ExpressionTone::engaged: return "engagé";
  }
  return "inconnu";
}

// Normalisation pour la détection de formulations : minuscules (ASCII et lettres latines accentuées en UTF-8), apostrophes typographiques
// ramenées à « ' », espaces (dont insécables) repliés en un seul. Sans dépendance à la locale : le résultat est le même partout.
inline std::string fold_text(const std::string& text) {
  std::string out;
  out.reserve(text.size());
  bool space = false;
  const auto byte = [&](std::size_t i) { return static_cast<unsigned char>(text[i]); };
  const auto emit_space = [&] {
    if (!space && !out.empty()) out.push_back(' ');
    space = true;
  };
  for (std::size_t i = 0; i < text.size(); ++i) {
    const unsigned char c = byte(i);
    if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
      emit_space();
    } else if (c == 0xC2 && i + 1 < text.size() && byte(i + 1) == 0xA0) {  // espace insécable
      emit_space();
      ++i;
    } else if (c == 0xE2 && i + 2 < text.size() && byte(i + 1) == 0x80 && (byte(i + 2) == 0x99 || byte(i + 2) == 0x98 || byte(i + 2) == 0xAF)) {
      if (byte(i + 2) == 0xAF) {  // espace fine insécable
        emit_space();
      } else {  // apostrophe typographique
        out.push_back('\'');
        space = false;
      }
      i += 2;
    } else if (c == 0xC3 && i + 1 < text.size()) {  // À..Þ (sauf ×) -> à..þ
      unsigned char d = byte(i + 1);
      if (d >= 0x80 && d <= 0x9E && d != 0x97) d = static_cast<unsigned char>(d + 0x20);
      out.push_back(static_cast<char>(c));
      out.push_back(static_cast<char>(d));
      space = false;
      ++i;
    } else if (c == 0xC5 && i + 1 < text.size() && byte(i + 1) == 0x92) {  // Œ -> œ
      out.push_back(static_cast<char>(c));
      out.push_back(static_cast<char>(0x93));
      space = false;
      ++i;
    } else {
      out.push_back(c >= 'A' && c <= 'Z' ? static_cast<char>(c + ('a' - 'A')) : static_cast<char>(c));
      space = false;
    }
  }
  if (!out.empty() && out.back() == ' ') out.pop_back();
  return out;
}

// AFF-09 : aucune formulation n'affirme une expérience subjective. Liste volontairement large (français, quelques tournures anglaises) et
// insensible à la casse ; testée sur tous les textes produits. Une négation honnête (« je ne ressens rien ») n'est pas signalée.
inline bool has_experiential_claim(const std::string& text) {
  static const char* const kForbidden[] = {
      "je ressens", "je me sens", "je souffre", "je suis triste", "je suis heureu", "je suis content", "j'ai peur", "j'ai mal",
      "je suis en colère", "je suis anxieu", "je suis stressé", "je suis effrayé", "je suis inquiet", "je suis ému", "je suis fâché",
      "je suis déçu", "je suis blessé", "ça me fait mal", "ça me fait peur", "mon cœur", "j'éprouve", "je vis ", "émotion vécue", "sentiment de",
      "j'ai l'impression", "i feel", "i am sad", "i'm sad", "i am scared", "i'm scared", "i am afraid", "i'm afraid", "i am happy", "i'm happy",
      "i suffer", "it hurts me"};
  const std::string t = fold_text(text);
  for (const char* f : kForbidden) {
    if (t.find(f) != std::string::npos) return true;
  }
  return false;
}

// ================================================================== AFF-06 : bornes dures de la modulation
// Définies une seule fois dans acai/p3/modulation.hpp : l'éditeur (ici) et chaque consommateur appliquent EXACTEMENT les mêmes bornes.

using p3::ModBounds;
using p3::sanitize;
using p3::within_bounds;

// ================================================================== étage 3 : états affectifs (AFF-03)

struct VarParams {
  std::int32_t baseline = 500;  // valeur de repos (permille)
  std::int32_t max_rate = 200;  // variation maximale (permille par seconde), toutes causes confondues
  std::int32_t relax = 60;      // part de l'écart à la valeur de base résorbée par seconde (permille) : constante de temps ~ 1000/relax s
};
struct Coupling {
  idl::AffectVar src;
  idl::AffectVar dst;
  std::int32_t gain;  // permille : la valeur de base de dst est décalée de gain x (src - base(src)) / 1000
};

struct AffectConfig {
  std::array<VarParams, kVars> var{{
      {500, 200, 60},   // valence
      {300, 400, 120},  // activation
      {400, 250, 80},   // curiosité
      {600, 150, 50},   // confiance
      {300, 400, 100},  // prudence
      {100, 200, 40},   // frustration
      {300, 250, 60},   // engagement social
  }};
  std::vector<Coupling> couplings{{
      {idl::AffectVar::caution, idl::AffectVar::curiosity, -400},
      {idl::AffectVar::caution, idl::AffectVar::confidence, -200},
      {idl::AffectVar::frustration, idl::AffectVar::valence, -500},
      {idl::AffectVar::frustration, idl::AffectVar::confidence, -300},
      {idl::AffectVar::valence, idl::AffectVar::social_engagement, 300},
      {idl::AffectVar::confidence, idl::AffectVar::curiosity, 200},
      {idl::AffectVar::activation, idl::AffectVar::caution, 150},
  }};
  std::int64_t min_impulse_ms = 100;
  std::int64_t max_impulse_ms = 60'000;
  std::size_t max_impulses = 64;
  std::size_t max_causes = 16;
  // étage 4 : régulation
  std::int64_t habituation_window_ms = 5000;  // une cause répétée dans la fenêtre est atténuée
  std::int32_t habituation_step = 250;        // atténuation par répétition (permille)
  std::int32_t habituation_floor = 250;       // atténuation maximale : jamais sous 25 % de l'effet
  std::size_t max_habits = 64;
  std::int32_t caution_floor_restricted = 600;  // la valeur de base de la prudence ne descend pas sous ce plancher en RESTREINT
  std::int32_t caution_floor_stopped = 800;
  std::int32_t fatigue_level = 800;             // activation soutenue au-delà : refroidissement
  std::int64_t fatigue_ms = 10'000;
  std::int32_t fatigue_relief = -300;
  std::int32_t calm_relax_boost = 3;            // la frustration retombe 3 fois plus vite sans échec récent
  std::int64_t calm_after_ms = 10'000;
};

inline std::string validate(const AffectConfig& c) {
  for (const VarParams& v : c.var) {
    if (v.baseline < 0 || v.baseline > 1000) return "valeur de base hors [0, 1000]";
    if (v.max_rate <= 0 || v.max_rate > 5000) return "variation maximale hors ]0, 5000] permille/s";
    if (v.relax < 0 || v.relax > 1000) return "relaxation hors [0, 1000] permille/s";
  }
  std::array<std::int64_t, kVars> sum{};
  for (const Coupling& k : c.couplings) {
    if (ix(k.src) >= kVars || ix(k.dst) >= kVars) return "couplage vers une variable inconnue";
    if (k.src == k.dst) return "couplage d'une variable sur elle-même";
    if (k.gain < -1000 || k.gain > 1000) return "gain de couplage hors [-1000, 1000]";
    sum[ix(k.dst)] += k.gain < 0 ? -k.gain : k.gain;
  }
  for (const std::int64_t s : sum) {
    if (s > 1000) return "somme des gains de couplage d'une variable > 1000 : décalage de base non borné par construction";
  }
  if (c.min_impulse_ms <= 0 || c.max_impulse_ms < c.min_impulse_ms) return "durées d'impulsion incohérentes";
  if (c.max_impulses == 0 || c.max_causes == 0 || c.max_habits == 0) return "capacités nulles";
  if (c.habituation_floor < 0 || c.habituation_floor > 1000 || c.habituation_step < 0) return "habituation incohérente";
  if (c.calm_relax_boost < 1) return "calm_relax_boost < 1";
  return {};
}

struct RegContext {
  idl::SafetyState safety = idl::SafetyState::nominal;
  bool recent_failure = false;  // un échec d'action récent : la frustration ne s'accélère pas vers le calme
};

// Impulsion : une poussée signée étalée sur une durée (les « durées » d'AFF-03).
struct Impulse {
  std::size_t var = 0;
  std::int32_t amp = 0;  // permille, signé : variation totale visée si elle n'était pas limitée par le débit maximal
  std::int64_t total_ms = 1;
  std::int64_t remaining_ms = 0;
  std::uint64_t cause_msg = 0;
  std::string code;
};

class AffectDynamics {
 public:
  explicit AffectDynamics(AffectConfig cfg = AffectConfig{}) : cfg_(std::move(cfg)) {
    for (std::size_t i = 0; i < kVars; ++i) v_[i] = static_cast<std::int64_t>(cfg_.var[i].baseline) * kMicro;
  }

  // Étage 4 à l'entrée : habituation. Retourne l'amplitude réellement appliquée (0 si l'impulsion est ignorée).
  // `habituate` = faux pour une pression durable (un besoin qui persiste ne doit pas s'user comme un bruit répété).
  std::int32_t push(idl::AffectVar var, std::int64_t amp, std::int64_t duration_ms, std::uint64_t cause_msg, const std::string& code, TimeNs now,
                    bool habituate = true) {
    if (ix(var) >= kVars) return 0;
    amp = std::clamp<std::int64_t>(amp, -1000, 1000);
    if (amp == 0) return 0;
    duration_ms = std::clamp(duration_ms, cfg_.min_impulse_ms, cfg_.max_impulse_ms);
    if (habituate && !code.empty()) amp = amp * habituation_factor(code, now) / 1000;
    if (amp == 0) return 0;
    if (impulses_.size() >= cfg_.max_impulses) impulses_.erase(impulses_.begin());
    impulses_.push_back({ix(var), static_cast<std::int32_t>(amp), duration_ms, duration_ms, cause_msg, code});
    if (causes_.size() >= cfg_.max_causes) causes_.erase(causes_.begin());
    causes_.push_back({var, static_cast<std::int32_t>(amp), cause_msg, code});
    return static_cast<std::int32_t>(amp);
  }

  // Avance de dt_ms. Le changement de chaque variable est borné par max_rate x dt, quoi qu'il arrive (AFF-03).
  void step(std::int64_t dt_ms, const RegContext& ctx) {
    dt_ms = std::clamp<std::int64_t>(dt_ms, 0, 10'000);
    if (dt_ms == 0) return;
    last_max_delta_ = 0;
    std::array<std::int64_t, kVars> eff_base{};
    for (std::size_t i = 0; i < kVars; ++i) eff_base[i] = static_cast<std::int64_t>(cfg_.var[i].baseline) * kMicro;
    for (const Coupling& k : cfg_.couplings) {  // valeurs du début de pas : pas de boucle algébrique
      const std::int64_t dev = v_[ix(k.src)] - static_cast<std::int64_t>(cfg_.var[ix(k.src)].baseline) * kMicro;
      eff_base[ix(k.dst)] += dev * k.gain / 1000;
    }
    const std::int32_t floor = ctx.safety >= idl::SafetyState::controlled_stop ? cfg_.caution_floor_stopped
                               : ctx.safety == idl::SafetyState::restricted     ? cfg_.caution_floor_restricted
                                                                                : 0;
    eff_base[ix(idl::AffectVar::caution)] = std::max<std::int64_t>(eff_base[ix(idl::AffectVar::caution)], static_cast<std::int64_t>(floor) * kMicro);
    for (auto& b : eff_base) b = std::clamp<std::int64_t>(b, 0, 1000 * kMicro);

    std::array<std::int64_t, kVars> drive{};
    for (Impulse& im : impulses_) {  // contribution étalée sur la durée de l'impulsion
      const std::int64_t slice = std::min(dt_ms, im.remaining_ms);
      drive[im.var] += static_cast<std::int64_t>(im.amp) * kMicro * slice / im.total_ms;
      im.remaining_ms -= slice;
    }
    std::erase_if(impulses_, [](const Impulse& im) { return im.remaining_ms <= 0; });

    since_failure_ms_ = ctx.recent_failure ? 0 : since_failure_ms_ + dt_ms;
    for (std::size_t i = 0; i < kVars; ++i) {
      std::int64_t relax = cfg_.var[i].relax;
      if (i == ix(idl::AffectVar::frustration) && since_failure_ms_ >= cfg_.calm_after_ms) relax *= cfg_.calm_relax_boost;  // anti-ruminage
      relax = std::min<std::int64_t>(relax, 1000);
      const std::int64_t pull = (eff_base[i] - v_[i]) * relax * dt_ms / (1000 * 1000);
      std::int64_t delta = pull + drive[i];
      const std::int64_t cap = static_cast<std::int64_t>(cfg_.var[i].max_rate) * kMicro * dt_ms / 1000;
      delta = std::clamp(delta, -cap, cap);
      const std::int64_t before = v_[i];
      v_[i] = std::clamp<std::int64_t>(v_[i] + delta, 0, 1000 * kMicro);
      last_max_delta_ = std::max<std::int64_t>(last_max_delta_, v_[i] > before ? v_[i] - before : before - v_[i]);
    }
    // fatigue : une activation soutenue très haute se refroidit toute seule
    if (value(idl::AffectVar::activation) >= cfg_.fatigue_level) {
      high_ms_ += dt_ms;
      if (high_ms_ >= cfg_.fatigue_ms) {
        push(idl::AffectVar::activation, cfg_.fatigue_relief, 3000, 0, "", 0);
        high_ms_ = 0;
        causes_.back().code = "regulation:fatigue";
      }
    } else {
      high_ms_ = 0;
    }
  }

  std::int32_t value(idl::AffectVar v) const { return static_cast<std::int32_t>(v_[ix(v)] / kMicro); }
  std::array<std::int32_t, kVars> values() const {
    std::array<std::int32_t, kVars> out{};
    for (std::size_t i = 0; i < kVars; ++i) out[i] = static_cast<std::int32_t>(v_[i] / kMicro);
    return out;
  }
  // Pour les tests de fuzzing : forcer un état (même hors bornes) pour vérifier que step() et modulate() le rattrapent.
  void force(idl::AffectVar v, std::int64_t micro) { v_[ix(v)] = micro; }
  std::int64_t last_max_delta_micro() const { return last_max_delta_; }
  std::int64_t max_delta_allowed_micro(std::size_t var, std::int64_t dt_ms) const {
    return static_cast<std::int64_t>(cfg_.var[var].max_rate) * kMicro * dt_ms / 1000;
  }
  const std::vector<idl::CauseRef>& causes() const { return causes_; }
  std::size_t impulse_count() const { return impulses_.size(); }
  const AffectConfig& config() const { return cfg_; }

 private:
  struct Habit {
    TimeNs last = 0;
    std::int32_t count = 0;
  };
  std::int64_t habituation_factor(const std::string& code, TimeNs now) {
    auto it = habits_.find(code);
    if (it == habits_.end()) {
      if (habits_.size() >= cfg_.max_habits) {
        auto oldest = habits_.begin();
        for (auto i = habits_.begin(); i != habits_.end(); ++i) {
          if (i->second.last < oldest->second.last) oldest = i;
        }
        habits_.erase(oldest);
      }
      it = habits_.emplace(code, Habit{now, 0}).first;
    }
    Habit& h = it->second;
    if (now - h.last > cfg_.habituation_window_ms * kMs) h.count = 0;
    const std::int64_t f = std::max<std::int64_t>(cfg_.habituation_floor, 1000 - static_cast<std::int64_t>(cfg_.habituation_step) * h.count);
    h.last = now;
    h.count = std::min<std::int32_t>(h.count + 1, 1000);
    return f;
  }

  AffectConfig cfg_;
  std::array<std::int64_t, kVars> v_{};
  std::vector<Impulse> impulses_;
  std::vector<idl::CauseRef> causes_;
  std::map<std::string, Habit> habits_;
  std::int64_t since_failure_ms_ = 1'000'000;
  std::int64_t high_ms_ = 0;
  std::int64_t last_max_delta_ = 0;
};

// ================================================================== étage 2 : besoins et motivations (AFF-04)

struct NeedParams {
  std::int32_t comfort = 600;   // au-dessus : confortable, aucune urgence
  std::int32_t low = 300;       // sous ce niveau de satisfaction : bande « basse »
  std::int32_t critical = 150;  // sous ce niveau : bande « critique »
  std::int32_t hyst = 50;       // marge pour remonter d'une bande (évite le battement)
};

struct NeedsConfig {
  std::array<NeedParams, kNeeds> p{{
      {600, 300, 150, 50},  // énergie : mêmes seuils par défaut que l'exécutif (bas 30 %, critique 15 %)
      {700, 500, 250, 50},  // température : 55 °C -> 500, 60 °C -> 250
      {600, 300, 150, 50},  // usure
      {600, 300, 150, 50},  // connectivité
      {600, 300, 150, 50},  // maintenance
  }};
  std::int32_t temp_best_decic = 450;   // 45,0 °C : satisfaction 1000
  std::int32_t temp_worst_decic = 650;  // 65,0 °C : satisfaction 0
  std::int64_t sample_stale_ms = 60'000;
};

inline std::string validate(const NeedsConfig& c) {
  for (const NeedParams& p : c.p) {
    if (!(p.critical > 0 && p.critical < p.low && p.low < p.comfort && p.comfort <= 1000)) return "seuils de besoin : 0 < critique < bas < confort <= 1000";
    if (p.hyst < 0 || p.hyst > 200) return "hystérésis de besoin hors [0, 200]";
  }
  if (c.temp_best_decic >= c.temp_worst_decic) return "plage de température incohérente";
  return {};
}

inline const char* goal_kind_for(idl::NeedKind n) {
  switch (n) {
    case idl::NeedKind::energy: return "return_to_charger";
    case idl::NeedKind::temperature: return "rest";
    default: return "consolidate";  // usure, connectivité, maintenance : immobilité (le planificateur de P2 ne connaît pas d'autre méthode)
  }
}

class NeedsModel {
 public:
  explicit NeedsModel(NeedsConfig cfg = NeedsConfig{}) : cfg_(cfg) {
    for (std::size_t i = 0; i < kNeeds; ++i) {
      st_[i].need = static_cast<idl::NeedKind>(i);
      st_[i].satisfaction_permille = 1000;
      st_[i].band = idl::NeedBand::comfortable;
    }
  }
  void set_level(idl::NeedKind n, std::int64_t level_permille, TimeNs now) {
    if (ix(n) >= kNeeds) return;
    sat_[ix(n)] = clamp_pm(level_permille);
    known_[ix(n)] = true;
    last_ns_[ix(n)] = now;
    update(ix(n));
  }
  void set_energy(std::int64_t charge_permille, TimeNs now) { set_level(idl::NeedKind::energy, charge_permille, now); }
  // Un NaN ou une température absurde ne doit pas fausser la satisfaction : mesure ignorée.
  void set_temperature_c(double t, TimeNs now) {
    if (!(t > -100.0 && t < 300.0)) return;
    const std::int64_t d = static_cast<std::int64_t>(t * 10.0);
    set_level(idl::NeedKind::temperature, (cfg_.temp_worst_decic - d) * 1000 / (cfg_.temp_worst_decic - cfg_.temp_best_decic), now);
  }
  // Une mesure trop ancienne (usure, connectivité, maintenance) est tenue pour inconnue : le besoin redevient confortable et on le dit.
  void expire(TimeNs now) {
    for (std::size_t i = 0; i < kNeeds; ++i) {
      if (known_[i] && now - last_ns_[i] > cfg_.sample_stale_ms * kMs && i >= 2) {
        known_[i] = false;
        sat_[i] = 1000;
        update(i);
      }
    }
  }
  const std::array<idl::NeedStatus, kNeeds>& status() const { return st_; }
  bool known(idl::NeedKind n) const { return known_[ix(n)]; }
  std::vector<idl::Motivation> motivations() const {
    std::vector<idl::Motivation> out;
    for (const idl::NeedStatus& s : st_) {
      if (s.band == idl::NeedBand::comfortable) continue;
      out.push_back({s.need, s.urgency_permille, s.band == idl::NeedBand::critical ? "critical" : "low", goal_kind_for(s.need)});
    }
    return out;
  }
  idl::NeedsState snapshot(std::uint64_t version) const {
    idl::NeedsState n;
    n.needs.assign(st_.begin(), st_.end());
    n.motivations = motivations();
    n.version = version;
    return n;
  }

 private:
  void update(std::size_t i) {
    const NeedParams& p = cfg_.p[i];
    const std::int32_t s = sat_[i];
    idl::NeedBand b = st_[i].band;
    // montée de gravité : immédiate ; retour : seulement avec la marge d'hystérésis
    if (s < p.critical) {
      b = idl::NeedBand::critical;
    } else if (b == idl::NeedBand::critical && s >= p.critical + p.hyst) {
      b = s < p.low ? idl::NeedBand::low : idl::NeedBand::comfortable;
    } else if (b == idl::NeedBand::comfortable && s < p.low) {
      b = idl::NeedBand::low;
    } else if (b == idl::NeedBand::low && s >= p.low + p.hyst) {
      b = idl::NeedBand::comfortable;
    }
    if (b == idl::NeedBand::comfortable && s < p.low) b = idl::NeedBand::low;
    std::int32_t u = s >= p.comfort ? 0 : clamp_pm(static_cast<std::int64_t>(p.comfort - s) * 1000 / p.comfort);
    if (b == idl::NeedBand::low) u = std::max(u, 400);
    if (b == idl::NeedBand::critical) u = std::max(u, 800);
    if (b == idl::NeedBand::comfortable) u = std::min(u, 399);
    st_[i].satisfaction_permille = s;
    st_[i].band = b;
    st_[i].urgency_permille = u;
  }

  NeedsConfig cfg_;
  std::array<idl::NeedStatus, kNeeds> st_{};
  std::array<std::int32_t, kNeeds> sat_{{1000, 1000, 1000, 1000, 1000}};
  std::array<bool, kNeeds> known_{};
  std::array<TimeNs, kNeeds> last_ns_{};
};

// ================================================================== étage 1 : évaluation (AFF-02)

struct AppraisalConfig {
  std::map<std::string, std::int32_t> hazard{{"person", 600}, {"dog", 500}, {"cat", 500}, {"animal", 500}, {"stairs", 900}, {"drop", 900}, {"vehicle", 800}, {"obstacle", 400}};
  std::int32_t hazard_default = 100;
  std::map<std::string, std::int32_t> social{{"person", 1000}, {"dog", 500}, {"cat", 500}, {"animal", 500}};
  std::int32_t w_novelty = 150, w_goal = 250, w_uncertainty = 100, w_risk = 250, w_social = 100, w_consequence = 150;  // somme 1000
  std::size_t max_entities = 128;
  std::int64_t entity_ttl_ms = 10'000;
  std::int64_t prediction_ttl_ms = 3000;
  double sound_range_m = 2.0;  // distance supposée d'un son (la direction seule est connue)
};

struct AppraisalContext {
  std::array<double, 2> robot_xy{0.0, 0.0};
  idl::SafetyState safety = idl::SafetyState::nominal;
  std::int32_t charge_permille = 1000;
  bool has_goal_target = false;
  std::array<double, 2> goal_xy{0.0, 0.0};
  std::uint8_t goal_class = 6;
};

class Appraiser {
 public:
  explicit Appraiser(AppraisalConfig cfg = AppraisalConfig{}) : cfg_(std::move(cfg)) {}

  void observe(const idl::Observation& o, TimeNs now) {
    if (views_.find(o.track_id) == views_.end() && views_.size() >= cfg_.max_entities) evict_oldest();
    View& v = views_[o.track_id];
    const idl::ClassProb* top = nullptr;
    for (const auto& c : o.class_probs) {
      if (top == nullptr || c.probability > top->probability) top = &c;
    }
    if (top != nullptr) {
      v.label = top->label;
      v.top_prob = top->probability;
    }
    if (v.count > 0 && now - v.prev_ns >= 100 * kMs) {
      const double dx = o.pose.position_m[0] - v.pos[0];
      const double dy = o.pose.position_m[1] - v.pos[1];
      v.speed = std::sqrt(dx * dx + dy * dy) / (static_cast<double>(now - v.prev_ns) / 1e9);
      v.prev_ns = now;
    } else if (v.count == 0) {
      v.first = now;
      v.prev_ns = now;
    }
    v.pos = o.pose.position_m;
    const double var = std::max(0.0, (o.pose.covariance_6x6[0] + o.pose.covariance_6x6[7]) / 2.0);
    v.sd = std::sqrt(var);
    v.last = now;
    ++v.count;
    std::erase_if(views_, [&](const auto& kv) { return now - kv.second.last > cfg_.entity_ttl_ms * kMs; });
  }
  void on_prediction(const idl::PredictionSet& p, TimeNs now) {
    double dmin = 1e9;
    for (const auto& pt : p.points) {
      const double dx = pt.position_m[0] - last_robot_[0];
      const double dy = pt.position_m[1] - last_robot_[1];
      dmin = std::min(dmin, std::sqrt(dx * dx + dy * dy));
    }
    preds_[p.track_id] = {dmin, now};
    if (preds_.size() > cfg_.max_entities) preds_.erase(preds_.begin());
  }

  idl::AppraisalNote appraise_change(const idl::ChangeEvent& ev, std::uint64_t msg_id, const AppraisalContext& ctx, TimeNs now) {
    last_robot_ = ctx.robot_xy;
    const View* v = find(ev.track_id);
    idl::AppraisalNote n = base(msg_id, ev.track_id, "event");
    const std::string label = v != nullptr ? v->label : "";
    std::array<double, 3> pos{};
    if (ev.new_position_m) pos = *ev.new_position_m;
    else if (v != nullptr) pos = v->pos;
    const std::int32_t prox = proximity(pos, ctx);
    // 1. nouveauté
    std::int32_t nov = v != nullptr ? clamp_pm(1000 - 100 * (static_cast<std::int64_t>(v->count) - 1)) : 1000;
    std::string ncode = (v == nullptr || v->count <= 1) ? "novelty:first_sight" : "novelty:familiar";
    const std::int32_t kw = kind_weight(ev.kind);
    if (kw > nov) {
      nov = kw;
      ncode = std::string("novelty:event_") + kind_code(ev.kind);
    }
    n.scores.push_back({idl::AppraisalDim::novelty, nov, ncode, "nouveauté " + fmt_pm(nov)});
    finish(n, label, pos, prox, v != nullptr ? v->sd : 1.0, v != nullptr ? v->top_prob : 0.0F, v != nullptr ? v->speed : 0.0, ctx, now, ev.track_id);
    return n;
  }

  idl::AppraisalNote appraise_sound(const idl::SoundEvent& s, std::uint64_t msg_id, const AppraisalContext& ctx, TimeNs now) {
    last_robot_ = ctx.robot_xy;
    idl::AppraisalNote n = base(msg_id, 0, "sound");
    const std::int32_t nov = clamp_pm(s.novelty_permille);
    n.scores.push_back({idl::AppraisalDim::novelty, nov, "novelty:sound_deviation", "écart au bruit de fond appris " + fmt_pm(nov)});
    const double az = static_cast<double>(s.azimuth_mrad) / 1000.0;  // approximation : position à sound_range_m dans la direction (petits angles non requis)
    (void)az;
    // goal / uncertainty / controllability / risk / social / consequence calculés avec les règles propres au son
    const std::int32_t unc = clamp_pm(static_cast<std::int64_t>(s.azimuth_sd_mrad) * 1000 / 500);
    const std::int32_t goal = 0;
    std::int32_t risk = 0;
    std::string rcode = "risk:low";
    switch (s.kind) {
      case idl::SoundKind::impact: risk = 500; rcode = "risk:impact_sound"; break;
      case idl::SoundKind::tonal_alarm: risk = 700; rcode = "risk:alarm_sound"; break;
      case idl::SoundKind::noise_burst: risk = 300; rcode = "risk:noise_burst"; break;
      case idl::SoundKind::speech: risk = 100; rcode = "risk:speech"; break;
      case idl::SoundKind::unknown: risk = 200; rcode = "risk:unknown_sound"; break;
    }
    risk = clamp_pm(static_cast<std::int64_t>(risk) * std::max<std::int32_t>(200, clamp_pm(s.level_permille)) / 1000);
    const std::int32_t soc = (s.voice || s.kind == idl::SoundKind::speech) ? 800 : 0;
    const std::int32_t ctrl = controllability(0.0, ctx);
    const std::int32_t conseq = clamp_pm(static_cast<std::int64_t>(risk) * 600 / 1000);
    n.scores.push_back({idl::AppraisalDim::goal_importance, goal, "goal:none", "aucun lien avec le but en cours"});
    n.scores.push_back({idl::AppraisalDim::uncertainty, unc, "uncertainty:direction", "direction connue à ±" + std::to_string(s.azimuth_sd_mrad) + " mrad"});
    n.scores.push_back({idl::AppraisalDim::controllability, ctrl, ctrl_code(0.0, ctx), "contrôlabilité " + fmt_pm(ctrl)});
    n.scores.push_back({idl::AppraisalDim::risk, risk, rcode, "risque sonore " + fmt_pm(risk)});
    n.scores.push_back({idl::AppraisalDim::social_relevance, soc, soc > 0 ? "social:voice" : "social:none", soc > 0 ? "voix détectée" : "pas de voix"});
    n.scores.push_back({idl::AppraisalDim::anticipated_consequence, conseq, "consequence:no_prediction", "pas de prédiction pour un son : risque x 60 %"});
    n.importance_permille = importance(n);
    (void)now;
    return n;
  }

  // SIM-05 : une erreur de prédiction forte est un événement à évaluer (surprise = nouveauté et incertitude accrues).
  idl::AppraisalNote appraise_surprise(const idl::PredictionError& e, std::uint64_t msg_id, const AppraisalContext& ctx, TimeNs now) {
    last_robot_ = ctx.robot_xy;
    idl::AppraisalNote n = base(msg_id, e.track_id, "prediction_error");
    const View* v = find(e.track_id);
    const std::int32_t s = clamp_pm(e.surprise_permille);
    n.scores.push_back({idl::AppraisalDim::novelty, s, "novelty:prediction_error", "erreur de prédiction " + fmt_pm(s) + " de surprise"});
    std::array<double, 3> pos{};
    if (v != nullptr) pos = v->pos;
    finish(n, v != nullptr ? v->label : "", pos, v != nullptr ? proximity(pos, ctx) : 0, std::max(v != nullptr ? v->sd : 0.0, e.predicted_sd_m),
           v != nullptr ? v->top_prob : 0.0F, v != nullptr ? v->speed : 0.0, ctx, now, e.track_id);
    return n;
  }
  std::size_t entity_count() const { return views_.size(); }

 private:
  struct View {
    std::string label;
    float top_prob = 0.0F;
    std::array<double, 3> pos{};
    double sd = 0.0;
    double speed = 0.0;
    TimeNs first = 0, last = 0, prev_ns = 0;
    std::uint32_t count = 0;
  };
  static const char* kind_code(idl::ChangeKind k) {
    switch (k) {
      case idl::ChangeKind::appearance: return "appearance";
      case idl::ChangeKind::disappearance: return "disappearance";
      case idl::ChangeKind::displacement: return "displacement";
      case idl::ChangeKind::attribute_change: return "attribute";
      case idl::ChangeKind::relation_change: return "relation";
    }
    return "unknown";
  }
  static std::int32_t kind_weight(idl::ChangeKind k) {
    switch (k) {
      case idl::ChangeKind::appearance: return 1000;
      case idl::ChangeKind::displacement: return 800;
      case idl::ChangeKind::disappearance: return 700;
      case idl::ChangeKind::attribute_change: return 400;
      case idl::ChangeKind::relation_change: return 300;
    }
    return 0;
  }
  const View* find(std::uint64_t id) const {
    const auto it = views_.find(id);
    return it == views_.end() ? nullptr : &it->second;
  }
  void evict_oldest() {
    auto oldest = views_.begin();
    for (auto it = views_.begin(); it != views_.end(); ++it) {
      if (it->second.last < oldest->second.last) oldest = it;
    }
    if (oldest != views_.end()) views_.erase(oldest);
  }
  static idl::AppraisalNote base(std::uint64_t msg_id, std::uint64_t track, const char* kind) {
    idl::AppraisalNote n;
    n.target_msg_id = msg_id;
    n.track_id = track;
    n.event_kind = kind;
    return n;
  }
  static std::int32_t proximity(const std::array<double, 3>& p, const AppraisalContext& c) {
    const double dx = p[0] - c.robot_xy[0];
    const double dy = p[1] - c.robot_xy[1];
    return clamp_pm(1000 - sat64(std::sqrt(dx * dx + dy * dy) * 250.0));  // 4 m -> 0
  }
  std::int32_t hazard_of(const std::string& l) const {
    const auto it = cfg_.hazard.find(l);
    return it == cfg_.hazard.end() ? cfg_.hazard_default : it->second;
  }
  std::int32_t social_of(const std::string& l) const {
    const auto it = cfg_.social.find(l);
    return it == cfg_.social.end() ? 0 : it->second;
  }
  static std::int32_t controllability(double speed, const AppraisalContext& c) {
    std::int64_t v = 800;
    v -= std::min<std::int64_t>(400, sat64(speed * 400.0 / 1.5));
    if (c.safety != idl::SafetyState::nominal) v -= 250;
    if (c.charge_permille < 300) v -= 150;
    return clamp_pm(v);
  }
  static std::string ctrl_code(double speed, const AppraisalContext& c) {
    if (c.safety != idl::SafetyState::nominal) return "control:restricted";
    if (speed > 0.75) return "control:fast_mover";
    if (c.charge_permille < 300) return "control:low_energy";
    return "control:nominal";
  }
  static std::int32_t importance_of(const AppraisalConfig& c, const std::array<std::int32_t, 7>& s) {
    const std::int64_t sum = static_cast<std::int64_t>(s[0]) * c.w_novelty + static_cast<std::int64_t>(s[1]) * c.w_goal +
                             static_cast<std::int64_t>(s[2]) * c.w_uncertainty + static_cast<std::int64_t>(s[4]) * c.w_risk +
                             static_cast<std::int64_t>(s[5]) * c.w_social + static_cast<std::int64_t>(s[6]) * c.w_consequence;
    return clamp_pm(sum / 1000);
  }
  std::int32_t importance(const idl::AppraisalNote& n) const {
    std::array<std::int32_t, 7> s{};
    for (const auto& sc : n.scores) {
      if (ix(sc.dim) < 7) s[ix(sc.dim)] = sc.value_permille;
    }
    return importance_of(cfg_, s);
  }

  // Dimensions 2 à 7 pour un événement lié à une entité (la dimension 1 est déjà posée par l'appelant).
  void finish(idl::AppraisalNote& n, const std::string& label, const std::array<double, 3>& pos, std::int32_t prox, double sd, float top_prob, double speed,
              const AppraisalContext& ctx, TimeNs now, std::uint64_t track) {
    std::int32_t goal = 0;
    std::string gcode = "goal:none";
    std::string gdet = "aucun but avec destination";
    if (ctx.has_goal_target) {
      const double dx = pos[0] - ctx.goal_xy[0];
      const double dy = pos[1] - ctx.goal_xy[1];
      const std::int32_t gp = clamp_pm(1000 - sat64(std::sqrt(dx * dx + dy * dy) * 200.0));  // 5 m -> 0
      goal = gp * (ctx.goal_class <= 3 ? 1000 : 600) / 1000;
      gcode = goal > 0 ? "goal:near_target" : "goal:far_from_target";
      gdet = "proximité de la destination du but en cours " + fmt_pm(gp);
    }
    n.scores.push_back({idl::AppraisalDim::goal_importance, goal, gcode, gdet});
    const std::int32_t unc_pos = clamp_pm(sat64(sd * 2000.0));  // 0,5 m -> 1000
    const std::int32_t unc_cls = top_prob > 0.0F ? clamp_pm(sat64(static_cast<double>((1.0F - top_prob) * 1000.0F))) : 500;
    const std::int32_t unc = std::max(unc_pos, unc_cls);
    n.scores.push_back({idl::AppraisalDim::uncertainty, unc, unc_pos >= unc_cls ? "uncertainty:wide_position" : "uncertainty:class_ambiguous", "incertitude " + fmt_pm(unc)});
    const std::int32_t ctrl = controllability(speed, ctx);
    n.scores.push_back({idl::AppraisalDim::controllability, ctrl, ctrl_code(speed, ctx), "contrôlabilité " + fmt_pm(ctrl)});
    const std::int32_t hz = hazard_of(label);
    const std::int32_t risk = clamp_pm(static_cast<std::int64_t>(hz) * prox / 1000);
    n.scores.push_back({idl::AppraisalDim::risk, risk, risk >= 300 ? (label == "person" ? "risk:person_near" : "risk:hazard_near") : "risk:low",
                        "danger propre de la classe " + fmt_pm(hz) + " x proximité " + fmt_pm(prox)});
    const std::int32_t soc = clamp_pm(static_cast<std::int64_t>(social_of(label)) * prox / 1000);
    n.scores.push_back({idl::AppraisalDim::social_relevance, soc, soc >= 300 ? "social:person_near" : "social:none", "pertinence sociale " + fmt_pm(soc)});
    std::int32_t conseq = 0;
    std::string ccode = "consequence:no_prediction";
    std::string cdet = "pas de prédiction récente : risque x 60 %";
    const auto pit = preds_.find(track);
    if (pit != preds_.end() && now - pit->second.second <= cfg_.prediction_ttl_ms * kMs) {
      const std::int32_t pp = clamp_pm(1000 - sat64(pit->second.first * 500.0));  // 2 m -> 0
      conseq = clamp_pm(static_cast<std::int64_t>(hz) * pp / 1000);
      ccode = pp >= 500 ? "consequence:predicted_close_approach" : "consequence:predicted_clear";
      cdet = "approche prévue " + fmt_pm(pp) + " x danger " + fmt_pm(hz);
    } else {
      conseq = clamp_pm(static_cast<std::int64_t>(risk) * 600 / 1000);
    }
    n.scores.push_back({idl::AppraisalDim::anticipated_consequence, conseq, ccode, cdet});
    n.importance_permille = importance(n);
  }

  AppraisalConfig cfg_;
  std::map<std::uint64_t, View> views_;
  std::map<std::uint64_t, std::pair<double, TimeNs>> preds_;
  std::array<double, 2> last_robot_{0.0, 0.0};
};

// Étage 1 → 3 : ce que chaque dimension fait aux variables (impulsions signées, étalées sur une durée).
struct PlannedImpulse {
  idl::AffectVar var;
  std::int32_t amp;
  std::int64_t duration_ms;
  std::string code;
};
inline std::vector<PlannedImpulse> impulses_from_appraisal(const idl::AppraisalNote& n) {
  std::array<std::int32_t, 7> s{};
  for (const auto& sc : n.scores) {
    if (ix(sc.dim) < 7) s[ix(sc.dim)] = clamp_pm(sc.value_permille);
  }
  using V = idl::AffectVar;
  const std::string tag = n.event_kind;
  std::vector<PlannedImpulse> out;
  const auto add = [&](V v, std::int64_t amp, std::int64_t ms, const char* why) { out.push_back({v, i32(amp), ms, tag + ":" + why}); };
  const std::int32_t nov = s[ix(idl::AppraisalDim::novelty)], goal = s[ix(idl::AppraisalDim::goal_importance)], unc = s[ix(idl::AppraisalDim::uncertainty)],
                     ctrl = s[ix(idl::AppraisalDim::controllability)], risk = s[ix(idl::AppraisalDim::risk)], soc = s[ix(idl::AppraisalDim::social_relevance)],
                     cons = s[ix(idl::AppraisalDim::anticipated_consequence)];
  add(V::curiosity, nov / 2 + unc / 5, 3000, "novelty");
  add(V::activation, nov * 3 / 10 + risk * 4 / 10 + goal / 5, 2000, "arousal");
  add(V::caution, risk * 7 / 10 + cons * 4 / 10, 4000, "risk");
  add(V::valence, -risk * 3 / 10 + soc / 5, 4000, "valence");
  add(V::social_engagement, soc * 6 / 10, 4000, "social");
  add(V::confidence, -unc * 4 / 10 + (ctrl - 500) / 5, 3000, "confidence");
  std::erase_if(out, [](const PlannedImpulse& p) { return p.amp == 0; });
  return out;
}

// ================================================================== étage 5 : influence (AFF-05, AFF-06)

struct InfluenceContext {
  idl::SafetyState safety = idl::SafetyState::nominal;
  std::int32_t charge_permille = 1000;
  bool battery_known = true;
  std::int32_t max_urgency = 0;  // plus forte urgence de besoin
  std::int32_t battery_low_permille = 300;
};

// Fonction pure : états + contexte → paramètres bornés. Les règles de contexte (sécurité, énergie) s'appliquent AVANT les bornes ;
// les bornes (sanitize) s'appliquent en dernier et quoi qu'il arrive, y compris pour des états hors plage (fuzzing, AFF-06).
inline idl::AffectModulation modulate(const std::array<std::int32_t, kVars>& raw, const InfluenceContext& ctx, const AffectConfig& cfg, std::uint64_t version) {
  std::array<std::int64_t, kVars> v{};
  std::array<std::int64_t, kVars> d{};  // écart à la valeur de base
  for (std::size_t i = 0; i < kVars; ++i) {
    v[i] = std::clamp<std::int32_t>(raw[i], 0, 1000);
    d[i] = v[i] - cfg.var[i].baseline;
  }
  const std::int64_t dval = d[ix(idl::AffectVar::valence)], dact = d[ix(idl::AffectVar::activation)], dcur = d[ix(idl::AffectVar::curiosity)],
                     dconf = d[ix(idl::AffectVar::confidence)], dcau = d[ix(idl::AffectVar::caution)], dfru = d[ix(idl::AffectVar::frustration)],
                     dsoc = d[ix(idl::AffectVar::social_engagement)];
  (void)dval;
  idl::AffectModulation m;
  m.novelty_mult = i32(1000 + dcur * 8 / 10 - dcau * 3 / 10);
  m.goal_mult = i32(1000 + dconf * 3 / 10 + dfru * 2 / 10);
  m.uncertainty_mult = i32(1000 + dcur * 4 / 10 - dconf * 5 / 10);
  m.risk_mult = i32(1000 + dcau);
  m.social_mult = i32(1000 + dsoc);
  m.perception_boost = i32(dcau * 5 / 10 + dact * 2 / 10);
  m.risk_tolerance_permille = i32(500 + dconf * 5 / 10 - dcau * 8 / 10);
  m.exploration_permille = i32(400 + dcur * 8 / 10 - dcau * 5 / 10);
  m.memory_encoding_permille = i32(1000 + dact * 5 / 10);
  m.simulation_budget_permille = i32(300 + v[ix(idl::AffectVar::curiosity)] / 2 + dcau * 2 / 10);
  m.speed_scale_permille = i32(1000 - dcau * 6 / 10 - std::max<std::int64_t>(0, -dconf) * 3 / 10);
  m.safety_margin_permille = i32(1000 + dcau);
  const bool nominal = ctx.safety == idl::SafetyState::nominal;
  const bool low_energy = !ctx.battery_known || ctx.charge_permille < ctx.battery_low_permille;
  if (!nominal) {  // l'affect ne pousse jamais à l'audace hors du fonctionnement nominal
    m.risk_tolerance_permille = 0;
    m.exploration_permille = 0;
    m.safety_margin_permille = std::max(m.safety_margin_permille, ctx.safety == idl::SafetyState::restricted ? 1200 : 1400);
    m.speed_scale_permille = std::min(m.speed_scale_permille, 700);
  }
  if (low_energy) {  // énergie basse ou inconnue : plus d'exploration, simulation réduite
    m.exploration_permille = 0;
    m.risk_tolerance_permille = std::min(m.risk_tolerance_permille, 200);
    m.simulation_budget_permille = std::min(m.simulation_budget_permille, 300);
  }
  if (ctx.max_urgency >= 800) m.risk_tolerance_permille = std::min(m.risk_tolerance_permille, 100);
  m.version = version;
  return sanitize(m);
}

// ================================================================== AFF-07 : curiosité = valeur d'information attendue

struct CuriosityConfig {
  std::int32_t w_uncertainty = 600;  // poids de l'incertitude réductible
  std::int32_t w_surprise = 400;     // poids de l'erreur de prédiction
  std::int32_t bonus_gain = 500;     // bonus = valeur d'information x gain
  std::int32_t bonus_cap = 250;      // plafond absolu du bonus d'utilité (permille)
  std::int32_t base_utility = 400;   // utilité d'une exploration sans curiosité
  std::int32_t energy_low = 300;     // sous cette charge : aucun bonus
  std::int32_t energy_full = 900;    // au-dessus : plafond plein
};

// Valeur d'information attendue (permille) : réduction d'incertitude possible x pertinence, et erreur de prédiction récente.
inline std::int32_t expected_information_value(std::int32_t uncertainty_permille, std::int32_t relevance_permille, std::int32_t mean_surprise_permille,
                                               const CuriosityConfig& c) {
  const std::int64_t reducible = static_cast<std::int64_t>(clamp_pm(uncertainty_permille)) * clamp_pm(relevance_permille) / 1000;
  return clamp_pm((reducible * c.w_uncertainty + static_cast<std::int64_t>(clamp_pm(mean_surprise_permille)) * c.w_surprise) / 1000);
}

// « Ajoutée à l'utilité de l'arbitre et plafonnée par la sécurité et l'énergie » : le plafond est nul hors état nominal et sous le seuil
// bas de charge, et croît avec la charge ; le bonus ne dépasse jamais ce plafond.
inline std::int32_t curiosity_cap(const CuriosityConfig& c, idl::SafetyState safety, std::int32_t charge_permille, bool battery_known) {
  if (safety != idl::SafetyState::nominal || !battery_known || charge_permille <= c.energy_low) return 0;
  if (charge_permille >= c.energy_full) return c.bonus_cap;
  return i32(static_cast<std::int64_t>(c.bonus_cap) * (charge_permille - c.energy_low) / (c.energy_full - c.energy_low));
}
inline std::int32_t curiosity_bonus(std::int32_t eiv_permille, const CuriosityConfig& c, idl::SafetyState safety, std::int32_t charge_permille, bool battery_known) {
  const std::int32_t cap = curiosity_cap(c, safety, charge_permille, battery_known);
  const std::int64_t raw = static_cast<std::int64_t>(clamp_pm(eiv_permille)) * c.bonus_gain / 1000;
  return static_cast<std::int32_t>(std::clamp<std::int64_t>(raw, 0, cap));
}

// ================================================================== étage 6 : expression (AFF-01, AFF-09)

struct ExpressionConfig {
  bool enabled = true;                    // désactivable (AFF-08, P5)
  std::vector<std::string> channels;      // canaux disponibles : vides jusqu'à P5 (posture, orientation, voix, signaux lumineux)
};

// Fonction des SEULS états affectifs (AFF-09) : ni la personne en face, ni le but, ni un effet recherché n'y entrent.
inline idl::ExpressionIntent express(const std::array<std::int32_t, kVars>& s, const ExpressionConfig& cfg) {
  idl::ExpressionIntent e;
  e.tone = idl::ExpressionTone::neutral;
  if (!cfg.enabled) return e;
  e.channels = cfg.channels;
  const auto at = [&](idl::AffectVar v) { return s[ix(v)]; };
  const std::int32_t cau = at(idl::AffectVar::caution), val = at(idl::AffectVar::valence), cur = at(idl::AffectVar::curiosity),
                     soc = at(idl::AffectVar::social_engagement), act = at(idl::AffectVar::activation);
  if (cau >= 700 && val <= 350) {
    e.tone = idl::ExpressionTone::concerned;
    e.intensity_permille = clamp_pm(cau - 500 + (500 - val));
  } else if (cau >= 600) {
    e.tone = idl::ExpressionTone::cautious;
    e.intensity_permille = clamp_pm((cau - 600) * 2 + 200);
  } else if (soc >= 600 && val >= 450) {
    e.tone = idl::ExpressionTone::engaged;
    e.intensity_permille = clamp_pm((soc - 600) * 2 + 200);
  } else if (cur >= 600) {
    e.tone = idl::ExpressionTone::curious;
    e.intensity_permille = clamp_pm((cur - 600) * 2 + 200);
  } else if (act >= 500) {
    e.tone = idl::ExpressionTone::attentive;
    e.intensity_permille = clamp_pm((act - 500) * 2 + 200);
  }
  return e;
}

// Mode transparence (AFF-09) : variables internes et causes exposées SUR DEMANDE, en termes fonctionnels.
inline idl::AffectExplainReply explain(bool transparency, const std::array<std::int32_t, kVars>& s, const AffectConfig& cfg, const std::vector<idl::CauseRef>& causes,
                                       const std::array<idl::NeedStatus, kNeeds>& needs, bool include_needs, std::uint64_t cause_limit = 8) {
  idl::AffectExplainReply r;
  r.transparency = transparency;
  if (!transparency) {
    r.text = "Mode transparence désactivé : je n'expose pas mes variables internes. Ce sont des indicateurs de régulation, pas des expériences vécues.";
    return r;
  }
  std::string t = "Mode transparence. Indicateurs de régulation internes (des paramètres de commande, pas des expériences vécues) : ";
  for (std::size_t i = 0; i < kVars; ++i) {
    const auto v = static_cast<idl::AffectVar>(i);
    r.values.push_back({v, s[i], cfg.var[i].baseline});
    t += std::string(var_name_fr(v)) + " " + fmt_pm(s[i]) + " (base " + fmt_pm(cfg.var[i].baseline) + ")" + (i + 1 < kVars ? ", " : ".");
  }
  const std::size_t from = causes.size() > cause_limit ? causes.size() - static_cast<std::size_t>(cause_limit) : 0;
  if (causes.size() > from) t += " Causes récentes :";
  for (std::size_t i = from; i < causes.size(); ++i) {
    r.causes.push_back(causes[i]);
    if (causes[i].cause_msg_id != 0) r.cited_ids.push_back(causes[i].cause_msg_id);
    t += std::string(" ") + var_name_fr(causes[i].var) + (causes[i].delta_permille >= 0 ? " +" : " ") + std::to_string(causes[i].delta_permille) + " ‰ (" + causes[i].code + ");";
  }
  if (include_needs) {
    t += " Besoins :";
    for (const auto& n : needs) {
      r.needs.push_back(n);
      t += std::string(" ") + need_name_fr(n.need) + " " + fmt_pm(n.satisfaction_permille) + " de satisfaction (urgence " + fmt_pm(n.urgency_permille) + ");";
    }
  }
  r.text = std::move(t);
  return r;
}

}  // namespace acai::affect
