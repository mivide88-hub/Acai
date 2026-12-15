// Savoir, incertain, j'ignore (SOI-03) : face à une question, le robot répond d'après SA CONFIANCE et la COUVERTURE de sa mémoire.
//
//   - « je sais »   : un indice assez fiable (après décroissance par l'âge) ET une zone assez regardée ; ou une absence constatée
//                      dans une zone presque entièrement et récemment observée ;
//   - « incertain » : il y a un indice mais trop faible, trop vieux ou trop peu couvert ; ou pas d'indice et une zone à demi vue ;
//   - « j'ignore »  : pas d'indice et une zone à peine regardée. Ne pas avoir vu n'est pas avoir vérifié.
//
// Ce que le moteur NE fait jamais : dire « je sais » sans indice ni couverture. Les réponses sont des gabarits français (aucun modèle de
// langage, PRN-10), en entiers, avec les identifiants des indices cités (cited_ids). Tout est fonction pure de (question, mémoire,
// instant) : testable et rejouable.
//
// Intégration : la mémoire de P1 n'est pas dans ce dépôt ; `KnowledgeSource` est le point d'intégration. Les doubles de test sont
// dans sim/standins.hpp. L'adaptateur de P1 devra tenir le contrat ci-dessous (evidence ne renvoie que ce que la mémoire contient
// réellement ; coverage dit la part de la zone réellement regardée dans la fenêtre, pas une estimation optimiste).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/p3/topics.hpp"

namespace acai::self {

using platform::TimeNs;

// Un indice de la mémoire : ce que le robot a effectivement vu, avec la confiance qu'il y accorde.
struct Evidence {
  std::uint64_t id = 0;        // msg_id du message source (citable)
  std::uint64_t track_id = 0;
  std::string label;
  std::array<double, 3> position{};
  std::int32_t confidence_permille = 0;  // confiance mémorisée, AVANT décroissance par l'âge
  TimeNs last_seen_ns = 0;
  std::uint32_t count = 0;               // nombre d'observations qui l'étayent
};

// Part de la zone (ou de l'espace connu) réellement observée dans la fenêtre interrogée.
struct Coverage {
  std::int32_t coverage_permille = 0;
  TimeNs last_observed_ns = 0;  // 0 = jamais observée
};

class KnowledgeSource {
 public:
  virtual ~KnowledgeSource() = default;
  // Indices correspondant à la question (piste, ou étiquette dans la zone). Peut être vide.
  virtual std::vector<Evidence> evidence(const idl::KnowledgeQuery& q, TimeNs now) const = 0;
  // Couverture de la zone interrogée (q.region, q.radius_m ; rayon nul = tout l'espace connu) dans la fenêtre q.window_ms.
  virtual Coverage coverage(const idl::KnowledgeQuery& q, TimeNs now) const = 0;
};

struct KnowledgeConfig {
  // Seuils (permille) : valeurs initiales, à calibrer sur les scénarios de P1 (cahier §0).
  std::int32_t know_confidence_permille = 700;    // confiance minimale, après décroissance, pour « je sais »
  std::int32_t know_coverage_permille = 500;      // couverture minimale pour « je sais »
  std::int32_t unknown_coverage_permille = 300;   // sans indice, sous cette couverture : « j'ignore »
  std::int32_t absence_coverage_permille = 800;   // l'absence ne s'affirme qu'au-dessus de cette couverture...
  std::int64_t absence_max_age_ms = 30'000;       // ... et si la zone a été regardée il y a moins que cela
  // Fenêtres et bornes
  std::int64_t default_window_ms = 60'000;        // question sans fenêtre
  std::int64_t max_window_ms = 86'400'000;
  float max_radius_m = 50.0F;
  float probe_radius_m = 1.5F;                    // « où est X ? » : zone autour de la dernière position connue
  std::size_t max_label = 64;                     // octets de l'étiquette repris dans une réponse
  std::size_t max_evidence = 256;                 // un indice de trop et la source est tenue pour défaillante : on tronque
  std::size_t max_cited = 8;
  // Demi-vie de la confiance par classe d'entité (ms) : un meuble reste où il est, une personne non.
  std::int64_t half_life_static_ms = 3'600'000;
  std::int64_t half_life_default_ms = 300'000;
  std::int64_t half_life_mobile_ms = 20'000;
  std::vector<std::string> mobile_labels = {"person", "child", "dog", "cat", "animal", "pet", "robot", "vehicle"};
  std::vector<std::string> static_labels = {"chair", "table", "door", "sofa", "shelf", "bed", "desk", "cupboard", "wall", "stairs", "plant"};
};

// Retourne un texte d'erreur, vide si la configuration est cohérente.
inline std::string validate(const KnowledgeConfig& c) {
  const auto pm = [](std::int32_t v) { return v >= 0 && v <= 1000; };
  if (!pm(c.know_confidence_permille) || !pm(c.know_coverage_permille) || !pm(c.unknown_coverage_permille) || !pm(c.absence_coverage_permille)) {
    return "seuils : chaque seuil doit être entre 0 et 1000";
  }
  if (c.unknown_coverage_permille > c.know_coverage_permille) return "seuils : « j'ignore » doit se situer sous « je sais » (couverture)";
  if (c.absence_coverage_permille < c.know_coverage_permille) return "seuils : l'absence exige au moins la couverture de « je sais »";
  if (c.absence_max_age_ms <= 0) return "absence : l'âge maximal doit être positif";
  if (c.default_window_ms <= 0 || c.max_window_ms < c.default_window_ms) return "fenêtres : 0 < défaut <= maximum";
  constexpr std::int64_t kMaxHalfLifeMs = 1'000'000'000;  // ~11 jours : garde le calcul de décroissance dans 64 bits
  for (const std::int64_t h : {c.half_life_static_ms, c.half_life_default_ms, c.half_life_mobile_ms}) {
    if (h <= 0 || h > kMaxHalfLifeMs) return "demi-vies : 0 < durée <= 1 000 000 000 ms";
  }
  if (!(c.max_radius_m > 0.0F) || !(c.probe_radius_m > 0.0F) || !std::isfinite(c.max_radius_m) || !std::isfinite(c.probe_radius_m)) {
    return "rayons : positifs et finis";
  }
  if (c.max_label == 0 || c.max_evidence == 0 || c.max_cited == 0) return "bornes nulles";
  return {};
}

namespace know_detail {

inline std::int32_t clamp_pm(std::int64_t v) { return static_cast<std::int32_t>(std::clamp<std::int64_t>(v, 0, 1000)); }

// 69,9 % -> « 69 % » : on tronque, pour qu'un 699 ne s'affiche jamais « 70 % » face à un seuil de 70 %.
inline std::string pct(std::int64_t permille) { return std::to_string(clamp_pm(permille) / 10) + " %"; }

inline std::string secs(TimeNs age_ns) { return std::to_string(std::max<TimeNs>(age_ns, 0) / 1'000'000'000) + " s"; }

// Texte venu d'ailleurs : pas de caractères de contrôle, longueur bornée, pas de séquence UTF-8 coupée.
inline std::string clean_text(const std::string& s, std::size_t max_bytes) {
  std::string out;
  out.reserve(std::min(s.size(), max_bytes));
  for (const char ch : s) {
    if (out.size() >= max_bytes) break;
    const auto u = static_cast<unsigned char>(ch);
    out.push_back(u < 0x20 || u == 0x7F ? ' ' : ch);
  }
  if (out.size() == max_bytes && s.size() > max_bytes) {  // ne pas laisser une séquence UTF-8 tronquée
    std::size_t i = out.size();
    while (i > 0 && (static_cast<unsigned char>(out[i - 1]) & 0xC0U) == 0x80U) --i;           // octets de continuation en queue
    if (i > 0 && static_cast<unsigned char>(out[i - 1]) >= 0xC0U) out.resize(i - 1);            // et leur octet de tête
  }
  return out;
}

// 1,5 -> « 1,5 » ; position illisible -> « ? » (jamais de NaN ni d'infini dans un texte).
inline std::string fmt_m(double v) {
  if (!std::isfinite(v) || v > 1.0e6 || v < -1.0e6) return "?";
  const auto tenths = static_cast<std::int64_t>(v * 10.0 + (v >= 0.0 ? 0.5 : -0.5));
  const std::int64_t a = tenths < 0 ? -tenths : tenths;
  return std::string(tenths < 0 ? "-" : "") + std::to_string(a / 10) + "," + std::to_string(a % 10);
}
inline std::string fmt_xy(const std::array<double, 3>& p) { return "(" + fmt_m(p[0]) + " ; " + fmt_m(p[1]) + ") m"; }

// Décroissance exponentielle par demi-vies, en entiers : 2^-(âge/demi-vie), interpolée linéairement à l'intérieur d'une demi-vie
// (continue, monotone, exacte aux multiples de la demi-vie). Aucune fonction transcendante : même résultat partout (ADR-0007).
inline std::int64_t decay_permille(std::int64_t conf, std::int64_t age_ns, std::int64_t half_life_ns) {
  if (conf <= 0) return 0;
  if (age_ns <= 0) return conf;
  if (half_life_ns <= 0) return 0;
  const std::int64_t whole = age_ns / half_life_ns;
  if (whole >= 30) return 0;  // 2^-30 de 1000 : zéro
  const std::int64_t rem = age_ns % half_life_ns;
  const std::int64_t v = conf >> whole;
  return v * (2 * half_life_ns - rem) / (2 * half_life_ns);
}

}  // namespace know_detail

class KnowledgeEngine {
 public:
  explicit KnowledgeEngine(KnowledgeConfig cfg = KnowledgeConfig{}) : cfg_(std::move(cfg)) {}
  const KnowledgeConfig& config() const { return cfg_; }

  // Une question reçue du réseau n'est pas digne de confiance : étiquette nettoyée, fenêtre et rayon bornés, zone illisible ignorée.
  idl::KnowledgeQuery sanitize(idl::KnowledgeQuery q) const {
    q.label = know_detail::clean_text(q.label, cfg_.max_label);
    const std::int64_t max_ms = std::min<std::int64_t>(cfg_.max_window_ms, 2'147'483'647);
    q.window_ms = q.window_ms <= 0 ? static_cast<std::int32_t>(std::min<std::int64_t>(cfg_.default_window_ms, max_ms))
                                   : static_cast<std::int32_t>(std::min<std::int64_t>(q.window_ms, max_ms));
    if (!std::isfinite(q.radius_m) || q.radius_m < 0.0F) q.radius_m = 0.0F;
    q.radius_m = std::min(q.radius_m, cfg_.max_radius_m);
    if (q.region && (!std::isfinite(q.region->x_m) || !std::isfinite(q.region->y_m) || std::fabs(q.region->x_m) > 1.0e6 ||
                     std::fabs(q.region->y_m) > 1.0e6)) {
      q.region.reset();
      q.radius_m = 0.0F;
    }
    if (!q.region) q.radius_m = 0.0F;  // un rayon sans centre ne désigne rien
    return q;
  }

  std::int64_t half_life_ms(const std::string& label) const {
    for (const auto& l : cfg_.mobile_labels) {
      if (l == label) return cfg_.half_life_mobile_ms;
    }
    for (const auto& l : cfg_.static_labels) {
      if (l == label) return cfg_.half_life_static_ms;
    }
    return cfg_.half_life_default_ms;
  }

  idl::KnowledgeAnswer answer(const idl::KnowledgeQuery& raw, const KnowledgeSource& src, TimeNs now) const {
    const idl::KnowledgeQuery q = sanitize(raw);
    switch (q.topic) {
      case idl::KnowledgeTopic::entity_position: return entity_position(q, src, now);
      case idl::KnowledgeTopic::class_presence: return class_presence(q, src, now);
      case idl::KnowledgeTopic::last_seen: return last_seen(q, src, now);
    }
    idl::KnowledgeAnswer a;
    a.query_id = raw.query_id;
    a.status = idl::KnowledgeStatus::unknown;
    a.text = "J'ignore : je ne sais pas répondre à ce type de question (sujet inconnu).";
    return a;
  }

  // Réponse « j'ignore » pour une question illisible : on le dit, on ne devine pas.
  static idl::KnowledgeAnswer unreadable_answer(const std::string& why) {
    idl::KnowledgeAnswer a;
    a.status = idl::KnowledgeStatus::unknown;
    a.text = "J'ignore : la question est illisible (" + know_detail::clean_text(why, 80) + ").";
    return a;
  }

 private:
  struct Scored {
    Evidence ev;
    TimeNs age_ns = 0;
    std::int32_t decayed = 0;
  };

  // Indices triés du meilleur au pire : confiance restante, puis plus récent, puis identifiant.
  std::vector<Scored> gather(const idl::KnowledgeQuery& q, const KnowledgeSource& src, TimeNs now, bool decay) const {
    std::vector<Evidence> raw = src.evidence(q, now);
    if (raw.size() > cfg_.max_evidence) raw.resize(cfg_.max_evidence);
    std::vector<Scored> out;
    out.reserve(raw.size());
    for (Evidence& e : raw) {
      Scored s;
      s.age_ns = e.last_seen_ns > now ? 0 : now - e.last_seen_ns;  // un indice « du futur » est un indice d'à l'instant
      const std::int64_t conf = know_detail::clamp_pm(e.confidence_permille);
      s.decayed = know_detail::clamp_pm(decay ? know_detail::decay_permille(conf, s.age_ns, half_life_ms(e.label) * 1'000'000) : conf);
      s.ev = std::move(e);
      out.push_back(std::move(s));
    }
    std::sort(out.begin(), out.end(), [](const Scored& a, const Scored& b) {
      if (a.decayed != b.decayed) return a.decayed > b.decayed;
      if (a.ev.last_seen_ns != b.ev.last_seen_ns) return a.ev.last_seen_ns > b.ev.last_seen_ns;
      return a.ev.id < b.ev.id;
    });
    return out;
  }

  Coverage coverage_of(const idl::KnowledgeQuery& q, const KnowledgeSource& src, TimeNs now) const {
    Coverage c = src.coverage(q, now);
    c.coverage_permille = know_detail::clamp_pm(c.coverage_permille);
    return c;
  }

  bool recent(const Coverage& c, TimeNs now) const {
    if (c.last_observed_ns <= 0) return false;
    return c.last_observed_ns >= now || now - c.last_observed_ns <= cfg_.absence_max_age_ms * 1'000'000;
  }

  std::vector<std::uint64_t> cite(const std::vector<Scored>& s) const {
    std::vector<std::uint64_t> ids;
    for (const Scored& x : s) {
      if (ids.size() >= cfg_.max_cited) break;
      ids.push_back(x.ev.id);
    }
    return ids;
  }

  std::string subject(const idl::KnowledgeQuery& q) const {
    std::string name = "« " + q.label + " »";
    if (q.track_id != 0) name = "la piste " + executive::fmt_goal_id(q.track_id) + (q.label.empty() ? std::string() : " (« " + q.label + " »)");
    return q.track_id == 0 && q.label.empty() ? std::string("l'entité demandée") : name;
  }

  // Ce qui manque pour passer à « je sais » : on le dit plutôt que de laisser croire à une panne.
  std::string shortfall(std::int32_t conf, std::int32_t cov, bool need_cov) const {
    std::string s;
    if (conf < cfg_.know_confidence_permille) {
      s += "confiance restante " + know_detail::pct(conf) + " pour un seuil de " + know_detail::pct(cfg_.know_confidence_permille);
    }
    if (need_cov && cov < cfg_.know_coverage_permille) {
      if (!s.empty()) s += " ; ";
      s += "je n'ai regardé que " + know_detail::pct(cov) + " de cette zone pour un seuil de " + know_detail::pct(cfg_.know_coverage_permille);
    }
    return s;
  }

  static idl::KnowledgeAnswer make(const idl::KnowledgeQuery& q, idl::KnowledgeStatus st, std::int32_t conf, std::int32_t cov, std::string text,
                                   std::vector<std::uint64_t> cited) {
    idl::KnowledgeAnswer a;
    a.query_id = q.query_id;
    a.status = st;
    a.confidence_permille = conf;
    a.coverage_permille = cov;
    a.text = std::move(text);
    a.cited_ids = std::move(cited);
    return a;
  }

  // --- « où est X ? »
  idl::KnowledgeAnswer entity_position(const idl::KnowledgeQuery& q, const KnowledgeSource& src, TimeNs now) const {
    const std::vector<Scored> ev = gather(q, src, now, true);
    const std::string who = subject(q);
    if (ev.empty()) {
      const Coverage cov = coverage_of(q, src, now);
      if (cov.coverage_permille < cfg_.unknown_coverage_permille) {
        return make(q, idl::KnowledgeStatus::unknown, 0, cov.coverage_permille,
                    "J'ignore : je n'ai aucun indice sur " + who + " et je n'ai regardé que " + know_detail::pct(cov.coverage_permille) + " de l'espace.", {});
      }
      return make(q, idl::KnowledgeStatus::uncertain, 0, cov.coverage_permille,
                  "Incertain : je n'ai aucun indice sur " + who + ", alors que j'ai regardé " + know_detail::pct(cov.coverage_permille) +
                      " de l'espace ; je ne peux pas dire où " + (q.track_id != 0 ? "elle" : "il/elle") + " est.",
                  {});
    }
    const Scored& best = ev.front();
    idl::KnowledgeQuery cq = q;  // la zone qui compte est celle où il a été vu, sauf si la question en désigne une
    if (!q.region || q.radius_m <= 0.0F) {
      cq.region = idl::PlanarPose{best.ev.position[0], best.ev.position[1], 0.0};
      cq.radius_m = cfg_.probe_radius_m;
      if (!std::isfinite(cq.region->x_m) || !std::isfinite(cq.region->y_m)) {
        cq.region.reset();
        cq.radius_m = 0.0F;
      }
    }
    const Coverage cov = coverage_of(cq, src, now);
    const bool know = best.decayed >= cfg_.know_confidence_permille && cov.coverage_permille >= cfg_.know_coverage_permille;
    const std::string where = know_detail::fmt_xy(best.ev.position);
    const std::string when = "vu il y a " + know_detail::secs(best.age_ns);
    if (know) {
      return make(q, idl::KnowledgeStatus::know, best.decayed, cov.coverage_permille,
                  "Je sais : " + who + " est en " + where + ", " + when + ", confiance " + know_detail::pct(best.decayed) + ", zone observée à " +
                      know_detail::pct(cov.coverage_permille) + ".",
                  cite(ev));
    }
    return make(q, idl::KnowledgeStatus::uncertain, best.decayed, cov.coverage_permille,
                "Incertain : " + who + " était en " + where + ", " + when + " (" + shortfall(best.decayed, cov.coverage_permille, true) + ").", cite(ev));
  }

  // --- « y a-t-il un X dans la zone ? »
  idl::KnowledgeAnswer class_presence(const idl::KnowledgeQuery& q, const KnowledgeSource& src, TimeNs now) const {
    const std::vector<Scored> all = gather(q, src, now, true);
    const std::int64_t window_ns = static_cast<std::int64_t>(q.window_ms) * 1'000'000;
    std::vector<Scored> fresh;
    std::vector<Scored> stale;
    for (const Scored& s : all) (s.age_ns <= window_ns ? fresh : stale).push_back(s);
    const Coverage cov = coverage_of(q, src, now);
    const std::int32_t cp = cov.coverage_permille;
    const std::string what = "« " + q.label + " »";

    if (!fresh.empty()) {
      const Scored& best = fresh.front();
      const bool know = best.decayed >= cfg_.know_confidence_permille && cp >= cfg_.know_coverage_permille;
      const std::string many = fresh.size() > 1 ? std::to_string(fresh.size()) + " entités " + what + " vues ; la plus fiable : " : std::string();
      const std::string detail = "vu il y a " + know_detail::secs(best.age_ns) + " en " + know_detail::fmt_xy(best.ev.position);
      if (know) {
        return make(q, idl::KnowledgeStatus::know, best.decayed, cp,
                    "Oui : " + many + what + " présent(e), " + detail + ", confiance " + know_detail::pct(best.decayed) + ", zone observée à " +
                        know_detail::pct(cp) + ".",
                    cite(fresh));
      }
      return make(q, idl::KnowledgeStatus::uncertain, best.decayed, cp,
                  "Incertain : " + many + what + " peut-être présent(e), " + detail + " (" + shortfall(best.decayed, cp, true) + ").", cite(fresh));
    }
    if (!stale.empty()) {  // vu, mais pas dans la fenêtre : ce n'est pas une présence actuelle, et ce n'est pas une absence non plus
      const Scored& best = stale.front();
      return make(q, idl::KnowledgeStatus::uncertain, best.decayed, cp,
                  "Incertain : " + what + " a été vu(e) il y a " + know_detail::secs(best.age_ns) + ", au-delà de la fenêtre de " +
                      know_detail::secs(window_ns) + " ; je n'ai pas d'indice plus récent et la zone est observée à " + know_detail::pct(cp) + ".",
                  cite(stale));
    }
    if (cp >= cfg_.absence_coverage_permille && recent(cov, now)) {
      return make(q, idl::KnowledgeStatus::know, cp, cp,
                  "Non : aucune entité " + what + " dans la zone, observée à " + know_detail::pct(cp) + " (dernière observation il y a " +
                      know_detail::secs(now - cov.last_observed_ns) + ").",
                  {});
    }
    if (cp < cfg_.unknown_coverage_permille) {
      return make(q, idl::KnowledgeStatus::unknown, 0, cp,
                  "J'ignore : je n'ai pas vu d'entité " + what + ", mais je n'ai regardé que " + know_detail::pct(cp) + " de cette zone.", {});
    }
    return make(q, idl::KnowledgeStatus::uncertain, 0, cp,
                "Incertain : je n'ai pas vu d'entité " + what + ", mais je n'ai regardé que " + know_detail::pct(cp) +
                    (cp >= cfg_.absence_coverage_permille ? " de cette zone, depuis trop longtemps pour l'affirmer."
                                                            : " de cette zone (il en faut " + know_detail::pct(cfg_.absence_coverage_permille) + " pour affirmer une absence)."),
                {});
  }

  // --- « quand as-tu vu X pour la dernière fois ? » : un fait PASSÉ ; sa fiabilité est celle de l'observation, qui ne vieillit pas.
  idl::KnowledgeAnswer last_seen(const idl::KnowledgeQuery& q, const KnowledgeSource& src, TimeNs now) const {
    const std::vector<Scored> ev = gather(q, src, now, false);
    const std::string who = subject(q);
    if (!ev.empty()) {
      const Scored& best = *std::max_element(ev.begin(), ev.end(), [](const Scored& a, const Scored& b) {
        if (a.ev.last_seen_ns != b.ev.last_seen_ns) return a.ev.last_seen_ns < b.ev.last_seen_ns;
        return a.ev.id > b.ev.id;  // à égalité, l'identifiant le plus petit l'emporte (ordre total)
      });
      const std::string text = who + " : dernière observation il y a " + know_detail::secs(best.age_ns) + " en " + know_detail::fmt_xy(best.ev.position) +
                               ", confiance " + know_detail::pct(best.decayed);
      if (best.decayed >= cfg_.know_confidence_permille) {
        return make(q, idl::KnowledgeStatus::know, best.decayed, 0, "Je sais : " + text + ".", cite(ev));
      }
      return make(q, idl::KnowledgeStatus::uncertain, best.decayed, 0,
                  "Incertain : " + text + " (" + shortfall(best.decayed, 0, false) + ").", cite(ev));
    }
    const Coverage cov = coverage_of(q, src, now);
    const std::int32_t cp = cov.coverage_permille;
    if (cp >= cfg_.absence_coverage_permille && recent(cov, now)) {
      return make(q, idl::KnowledgeStatus::know, cp, cp, "Je sais : je n'ai jamais vu " + who + ", dans un espace observé à " + know_detail::pct(cp) + ".", {});
    }
    if (cp < cfg_.unknown_coverage_permille) {
      return make(q, idl::KnowledgeStatus::unknown, 0, cp,
                  "J'ignore : je n'ai aucun souvenir de " + who + ", mais je n'ai regardé que " + know_detail::pct(cp) + " de l'espace.", {});
    }
    return make(q, idl::KnowledgeStatus::uncertain, 0, cp,
                "Incertain : je n'ai aucun souvenir de " + who + ", mais je n'ai regardé que " + know_detail::pct(cp) + " de l'espace.", {});
  }

  KnowledgeConfig cfg_;
};

// Service de bus « /self/ask » : KnowledgeQuery -> KnowledgeAnswer. Chaque réponse est aussi publiée sur /self/answers : les appels de
// service ne sont pas enregistrés, la publication, si (PLT-10 : on peut rejouer ce qui a été répondu).
class KnowledgeService {
 public:
  KnowledgeService(platform::Bus& bus, const platform::Clock& clock, const KnowledgeSource& source, KnowledgeConfig cfg = KnowledgeConfig{})
      : clock_(clock),
        source_(source),
        engine_(std::move(cfg)),
        out_(bus, clock, p3::topics::kSrcKnowledge, p3::topics::kAskAnswers) {
    const std::weak_ptr<int> alive = alive_;
    bus.serve(p3::topics::kAskService, [this, alive](const platform::MessagePtr& req) -> platform::MessagePtr {
      return alive.lock() ? serve(req) : nullptr;
    });
  }
  KnowledgeService(const KnowledgeService&) = delete;
  KnowledgeService& operator=(const KnowledgeService&) = delete;

  const KnowledgeEngine& engine() const { return engine_; }
  std::uint64_t answered() const { return answered_.load(); }
  std::uint64_t unreadable() const { return unreadable_.load(); }
  std::uint64_t count(idl::KnowledgeStatus s) const { return by_status_[static_cast<std::size_t>(s) % 3].load(); }

 private:
  platform::MessagePtr serve(const platform::MessagePtr& req) {
    const TimeNs now = clock_.now_ns();
    idl::KnowledgeAnswer a;
    if (!req) {
      a = KnowledgeEngine::unreadable_answer("requête absente");
      unreadable_.fetch_add(1);
    } else if (const auto q = executive::decode<idl::KnowledgeQuery>(*req)) {
      a = engine_.answer(*q, source_, now);
    } else {
      a = KnowledgeEngine::unreadable_answer("charge utile non décodable");
      unreadable_.fetch_add(1);
    }
    answered_.fetch_add(1);
    by_status_[static_cast<std::size_t>(a.status) % 3].fetch_add(1);
    std::vector<std::uint64_t> causes;
    if (req) causes.push_back(req->env.msg_id);
    std::lock_guard<std::mutex> lock(mu_);  // le compteur de msg_id de l'éditeur n'est pas partagé entre threads
    return out_.send(a, now, std::move(causes), 0, idl::Provenance::inferred);
  }

  const platform::Clock& clock_;
  const KnowledgeSource& source_;
  KnowledgeEngine engine_;
  executive::Out<idl::KnowledgeAnswer> out_;
  std::mutex mu_;
  std::atomic<std::uint64_t> answered_{0};
  std::atomic<std::uint64_t> unreadable_{0};
  std::array<std::atomic<std::uint64_t>, 3> by_status_{};
  std::shared_ptr<int> alive_ = std::make_shared<int>(0);
};

}  // namespace acai::self
