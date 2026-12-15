// Index vectoriel (MEM-10) : FACULTATIF, RECONSTRUCTIBLE DEPUIS LE JOURNAL, et aucune requête critique n'en dépend seul.
//
// Ce que cela veut dire, concrètement, et comment c'est tenu :
//   * dérivé, pas source de vérité : l'index ne contient que des données recalculables depuis le journal (observations réelles) ; rebuild_from_log()
//     le reconstruit à l'identique (même condensat) quel que soit l'ordre d'arrivée, et l'index construit au fil de l'eau == l'index reconstruit
//     (testé) ;
//   * jamais d'imaginé : les entrées passent la barrière de provenance (cible « mémoire épisodique ») ; les scénarios, les sources « imagination/ » et
//     « intuition/ » sont refusés, à l'ajout comme à la reconstruction (SC-12) ;
//   * facultatif : RecallService répond aux requêtes CRITIQUES par la voie symbolique seule (KnowledgeSource) ; l'index n'y est pas consulté. Les
//     requêtes de similarité (« ce qui ressemble à... ») l'utilisent s'il est sain, sinon se replient sur un balayage symbolique et le disent
//     (degraded) ; un index absent, vide, défaillant ou corrompu ne change donc AUCUNE réponse critique (testé octet pour octet) ;
//   * entiers : plongements en int16 bornés à ±1000, similarité cosinus EXACTE en int64 (pas de flottant : même classement partout), égalités
//     départagées par identifiant de message ;
//   * borné et non quadratique : l'index garde les `capacity` épisodes les plus récents (fonction de l'ensemble des observations admises, pas de leur
//     ordre d'arrivée) ; doublons et éviction en O(log n), contrôle d'intégrité verify()/repair().
//
// Limite assumée : le plongement fourni (HashingEmbedder) est un hachage de traits (étiquette, cellule de 1 m et de 4 m, minute), pas un modèle
// appris : il classe des épisodes qui partagent des traits, pas des épisodes « sémantiquement proches ». L'interface Embedder permet d'y brancher un
// vrai modèle sans toucher à l'index. L'effacement à la demande (propagation aux dérivés) est prévu : erase_track / erase_before.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "acai/executive/topics.hpp"
#include "acai/executive/types.hpp"
#include "acai/idl/idl.hpp"
#include "acai/platform/log.hpp"
#include "acai/platform/provenance.hpp"
#include "acai/self/knowledge.hpp"

namespace acai::memory {

using platform::TimeNs;

inline constexpr std::size_t kEmbedDim = 32;
using Embedding = std::array<std::int16_t, kEmbedDim>;  // |v| <= 1000

// Traits d'un épisode, tels que l'embedder les voit.
struct EpisodeFeatures {
  std::string label;
  double x = 0.0, y = 0.0;
  TimeNs t = 0;
};

class Embedder {
 public:
  virtual ~Embedder() = default;
  virtual Embedding embed(const EpisodeFeatures& f) const = 0;
};

namespace vec_detail {
inline std::uint64_t fnv1a(std::string_view s, std::uint64_t h = 1469598103934665603ULL) {
  for (const char c : s) {
    h ^= static_cast<unsigned char>(c);
    h *= 1099511628211ULL;
  }
  return h;
}
inline std::uint64_t mix(std::uint64_t z) {
  z += 0x9E3779B97F4A7C15ULL;
  z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
  z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
  return z ^ (z >> 31);
}
inline std::int64_t isqrt(std::uint64_t v) {
  if (v == 0) return 0;
  auto r = static_cast<std::uint64_t>(std::sqrt(static_cast<double>(v)));
  while (r * r > v) --r;
  while ((r + 1) * (r + 1) <= v) ++r;
  return static_cast<std::int64_t>(r);
}
inline std::int64_t floor_div(double v, double d) { return static_cast<std::int64_t>(std::floor(v / d)); }
}  // namespace vec_detail

// Hachage de traits (« feature hashing ») : chaque trait ajoute ±poids sur 3 dimensions choisies par son hachage. Déterministe, sans apprentissage.
class HashingEmbedder final : public Embedder {
 public:
  Embedding embed(const EpisodeFeatures& f) const override {
    std::array<std::int32_t, kEmbedDim> acc{};
    add(acc, "L:" + f.label, 300);
    add(acc, "C1:" + std::to_string(vec_detail::floor_div(f.x, 1.0)) + "," + std::to_string(vec_detail::floor_div(f.y, 1.0)), 200);
    add(acc, "C4:" + std::to_string(vec_detail::floor_div(f.x, 4.0)) + "," + std::to_string(vec_detail::floor_div(f.y, 4.0)), 150);
    add(acc, "T:" + std::to_string(f.t / 60'000'000'000LL), 100);
    Embedding e{};
    for (std::size_t i = 0; i < kEmbedDim; ++i) e[i] = static_cast<std::int16_t>(std::clamp<std::int32_t>(acc[i], -1000, 1000));
    return e;
  }

 private:
  static void add(std::array<std::int32_t, kEmbedDim>& acc, const std::string& token, std::int32_t w) {
    const std::uint64_t h = vec_detail::mix(vec_detail::fnv1a(token));
    for (int j = 0; j < 3; ++j) {
      const std::uint64_t part = (h >> (j * 16)) & 0xFFFF;
      acc[part % kEmbedDim] += (part & 0x8000) != 0 ? -w : w;
    }
  }
};

// Similarité cosinus exacte, en millièmes (-1000 à 1000), en entiers 64 bits.
inline std::int32_t cosine_permille(const Embedding& a, const Embedding& b) {
  std::int64_t dot = 0, na = 0, nb = 0;
  for (std::size_t i = 0; i < kEmbedDim; ++i) {
    dot += static_cast<std::int64_t>(a[i]) * b[i];
    na += static_cast<std::int64_t>(a[i]) * a[i];
    nb += static_cast<std::int64_t>(b[i]) * b[i];
  }
  if (na == 0 || nb == 0) return 0;
  const std::int64_t den = vec_detail::isqrt(static_cast<std::uint64_t>(na) * static_cast<std::uint64_t>(nb));
  return den == 0 ? 0 : static_cast<std::int32_t>(std::clamp<std::int64_t>(dot * 1000 / den, -1000, 1000));
}

struct IndexedEpisode {
  std::uint64_t msg_id = 0;
  std::uint64_t track_id = 0;
  std::string label;
  std::array<double, 3> position{};
  TimeNs t = 0;
  Embedding emb{};
};

struct Hit {
  std::uint64_t msg_id = 0;
  std::uint64_t track_id = 0;
  std::int32_t score_permille = 0;
  bool operator==(const Hit&) const = default;
};

struct RebuildStats {
  std::uint64_t records = 0;       // enregistrements lus
  std::uint64_t indexed = 0;
  std::uint64_t rejected = 0;      // refusés par la barrière de provenance (imaginés, sources d'imagination...)
  std::uint64_t ignored = 0;       // autres topics
  std::uint64_t undecodable = 0;
  platform::ReadStatus end = platform::ReadStatus::End;
};

class VectorIndex {
 public:
  explicit VectorIndex(std::size_t capacity = 100'000, std::shared_ptr<const Embedder> embedder = std::make_shared<HashingEmbedder>())
      : capacity_(std::max<std::size_t>(capacity, 1)), embedder_(std::move(embedder)), gate_(platform::AdmitTarget::episodic_memory) {}

  std::size_t size() const { return by_id_.size(); }
  const platform::ProvenanceGate& gate() const { return gate_; }
  std::uint64_t duplicates() const { return duplicates_; }
  std::uint64_t evicted() const { return evicted_; }
  bool healthy() const { return !failed_; }
  void set_failed(bool f) { failed_ = f; }  // simule une panne (tests, MEM-11) : l'index se déclare indisponible, rien d'autre ne change
  const Embedder& embedder() const { return *embedder_; }

  // Ajout d'un message reçu : passe la barrière de provenance, décode l'observation, calcule son plongement.
  platform::AdmitVerdict add_message(std::string_view topic, const platform::Message& m) {
    if (topic != executive::topics::kObservations) return platform::AdmitVerdict::admitted;  // pas un topic indexé : ignoré (jugé admissible)
    const platform::AdmitVerdict v = gate_.admit(m, topic);
    if (v != platform::AdmitVerdict::admitted) return v;
    const auto o = executive::decode<idl::Observation>(m);
    if (!o) {
      ++undecodable_;
      return v;
    }
    IndexedEpisode e;
    e.msg_id = m.env.msg_id;
    e.track_id = o->track_id;
    e.label = top_label(*o);
    e.position = o->pose.position_m;
    e.t = m.env.capture_time_ns;
    insert(std::move(e));
    return v;
  }

  // Reconstruction depuis le journal : on repart de zéro. Même journal => même condensat, quel que soit le moment de la reconstruction.
  RebuildStats rebuild_from_log(platform::LogReader& reader) {
    clear();
    RebuildStats st;
    const std::uint64_t rej0 = gate_.stats().rejected(), und0 = undecodable_;
    platform::LogRecord rec;
    for (;;) {
      const platform::ReadStatus s = reader.next(rec);
      if (s != platform::ReadStatus::Ok) {
        st.end = s;
        break;
      }
      ++st.records;
      const std::size_t before = by_id_.size() + evicted_;
      const bool candidate = rec.topic == executive::topics::kObservations || platform::is_imagination_topic(rec.topic) || platform::is_imagined_scenario(rec.message);
      if (!candidate) {
        ++st.ignored;
        continue;
      }
      // Un scénario imaginé ne se trouve jamais sur le topic des observations, mais un journal peut contenir n'importe quoi : on juge TOUT ce qui
      // pourrait s'y glisser avec le topic d'origine, comme à l'ajout.
      if (rec.topic == executive::topics::kObservations) {
        add_message(rec.topic, rec.message);
      } else {
        gate_.admit(rec.message, rec.topic);  // refus compté ; jamais indexé
      }
      if (by_id_.size() + evicted_ > before) ++st.indexed;
    }
    st.rejected = gate_.stats().rejected() - rej0;
    st.undecodable = undecodable_ - und0;
    return st;
  }

  // Les k épisodes les plus proches du plongement q (cosinus exact ; égalités : plus petit msg_id d'abord).
  std::vector<Hit> search(const Embedding& q, std::size_t k) const {
    std::vector<Hit> hits;
    hits.reserve(by_id_.size());
    for (const auto& [id, e] : by_id_) hits.push_back({id, e.track_id, cosine_permille(q, e.emb)});
    const auto better = [](const Hit& a, const Hit& b) { return a.score_permille != b.score_permille ? a.score_permille > b.score_permille : a.msg_id < b.msg_id; };
    k = std::min(k, hits.size());
    std::partial_sort(hits.begin(), hits.begin() + static_cast<std::ptrdiff_t>(k), hits.end(), better);
    hits.resize(k);
    return hits;
  }
  std::vector<Hit> search_features(const EpisodeFeatures& f, std::size_t k) const { return search(embedder_->embed(f), k); }

  // Effacement à la demande (propagation aux dérivés) : irréversible.
  std::size_t erase_track(std::uint64_t track_id) {
    std::size_t n = 0;
    for (auto it = by_id_.begin(); it != by_id_.end();) {
      if (it->second.track_id == track_id) {
        by_time_.erase({it->second.t, it->first});
        it = by_id_.erase(it);
        ++n;
      } else {
        ++it;
      }
    }
    return n;
  }
  std::size_t erase_before(TimeNs t) {
    std::size_t n = 0;
    while (!by_time_.empty() && by_time_.begin()->first < t) {
      by_id_.erase(by_time_.begin()->second);
      by_time_.erase(by_time_.begin());
      ++n;
    }
    return n;
  }
  void clear() {
    by_id_.clear();
    by_time_.clear();
  }

  // Condensat indépendant de l'ordre d'insertion (FNV-1a sur les entrées triées par msg_id : c'est l'ordre naturel de la table).
  std::uint64_t digest() const {
    std::uint64_t h = 1469598103934665603ULL;
    const auto feed = [&h](std::uint64_t x) {
      for (int i = 0; i < 8; ++i) {
        h ^= (x >> (8 * i)) & 0xFF;
        h *= 1099511628211ULL;
      }
    };
    for (const auto& [id, e] : by_id_) {
      feed(id);
      feed(e.track_id);
      feed(static_cast<std::uint64_t>(e.t));
      for (const std::int16_t c : e.emb) feed(static_cast<std::uint64_t>(static_cast<std::int64_t>(c)));
    }
    return h;
  }

  // Contrôle d'intégrité : recalcule chaque plongement depuis les traits conservés et compte les écarts (corruption de mémoire, plongeur changé).
  // 0 = sain. L'appelant décide : set_failed(true) pour replier les requêtes de similarité sur la voie symbolique, repair() ou rebuild_from_log().
  std::size_t verify() const {
    std::size_t bad = 0;
    for (const auto& [id, e] : by_id_) {
      if (embedder_->embed({e.label, e.position[0], e.position[1], e.t}) != e.emb) ++bad;
    }
    return bad;
  }
  // Recalcule les plongements écartés ; retourne combien ont été corrigés. Après repair(), verify() vaut 0 et le condensat est celui d'une reconstruction.
  std::size_t repair() {
    std::size_t fixed = 0;
    for (auto& [id, e] : by_id_) {
      const Embedding fresh = embedder_->embed({e.label, e.position[0], e.position[1], e.t});
      if (fresh != e.emb) {
        e.emb = fresh;
        ++fixed;
      }
    }
    return fixed;
  }
  // Pour les tests de corruption : modifie un plongement en place (le i-ème dans l'ordre des msg_id).
  void corrupt_for_test(std::size_t i, std::int16_t v) {
    if (i < by_id_.size()) std::next(by_id_.begin(), static_cast<std::ptrdiff_t>(i))->second.emb[0] = v;
  }

 private:
  static std::string top_label(const idl::Observation& o) {
    std::string best;
    float p = -1.0F;
    for (const idl::ClassProb& c : o.class_probs) {
      if (c.probability > p) {
        p = c.probability;
        best = c.label;
      }
    }
    return best.empty() ? "unknown" : best;
  }
  // L'index garde les `capacity` épisodes les plus récents (t, puis msg_id) : une fonction de l'ENSEMBLE des observations admises, pas de leur ordre
  // d'arrivée (le plus ancien part, y compris si c'est l'épisode qu'on vient d'ajouter ; il reste dans le journal, donc reconstructible).
  // Doublons et éviction en O(log n) : la reconstruction depuis un long journal n'est pas quadratique.
  void insert(IndexedEpisode e) {
    if (by_id_.count(e.msg_id) != 0) {  // double livraison : l'index est idempotent
      ++duplicates_;
      return;
    }
    e.emb = embedder_->embed({e.label, e.position[0], e.position[1], e.t});
    by_time_.emplace(e.t, e.msg_id);
    const std::uint64_t id = e.msg_id;
    by_id_.emplace(id, std::move(e));
    while (by_id_.size() > capacity_) {
      by_id_.erase(by_time_.begin()->second);
      by_time_.erase(by_time_.begin());
      ++evicted_;
    }
  }

  std::size_t capacity_;
  std::shared_ptr<const Embedder> embedder_;
  platform::ProvenanceGate gate_;
  std::map<std::uint64_t, IndexedEpisode> by_id_;         // par msg_id : itération déterministe, doublon en O(log n)
  std::set<std::pair<TimeNs, std::uint64_t>> by_time_;    // (t, msg_id) : le plus ancien en O(1)
  std::uint64_t duplicates_ = 0, evicted_ = 0, undecodable_ = 0;
  bool failed_ = false;
};

// Rappel : la voie CRITIQUE est symbolique seule ; la similarité est un complément qui se replie proprement.
class RecallService {
 public:
  struct Similar {
    std::vector<Hit> hits;
    bool from_index = false;
    bool degraded = false;  // l'index était absent ou défaillant : balayage symbolique, plus lent et moins riche
  };
  RecallService(const self::KnowledgeSource& symbolic, const VectorIndex* index) : symbolic_(symbolic), index_(index) {}

  // Requête critique : AUCUN accès à l'index (MEM-10).
  std::vector<self::Evidence> recall_critical(const idl::KnowledgeQuery& q, TimeNs now) const { return symbolic_.evidence(q, now); }

  Similar recall_similar(const EpisodeFeatures& f, std::size_t k, const idl::KnowledgeQuery& fallback_query, TimeNs now) const {
    Similar out;
    if (index_ != nullptr && index_->healthy()) {
      out.hits = index_->search_features(f, k);
      out.from_index = true;
      return out;
    }
    out.degraded = true;  // repli : les indices symboliques de même étiquette, du plus proche au plus loin
    std::vector<std::pair<double, self::Evidence>> v;
    for (self::Evidence& e : symbolic_.evidence(fallback_query, now)) {
      if (!f.label.empty() && e.label != f.label) continue;
      const double dx = e.position[0] - f.x, dy = e.position[1] - f.y;
      v.emplace_back(std::sqrt(dx * dx + dy * dy), std::move(e));
    }
    std::sort(v.begin(), v.end(), [](const auto& a, const auto& b) {  // ordre total : distance, puis identifiant (comme l'index), quel que soit l'ordre de la source
      return a.first != b.first ? a.first < b.first : a.second.id < b.second.id;
    });
    for (std::size_t i = 0; i < v.size() && i < k; ++i) {
      out.hits.push_back({v[i].second.id, v[i].second.track_id, static_cast<std::int32_t>(1000.0 / (1.0 + v[i].first))});
    }
    return out;
  }

 private:
  const self::KnowledgeSource& symbolic_;
  const VectorIndex* index_;
};

}  // namespace acai::memory
