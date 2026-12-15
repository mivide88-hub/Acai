// Index vectoriel (MEM-10) : FACULTATIF, RECONSTRUCTIBLE DEPUIS LE JOURNAL, aucune requête critique n'en dépend seul.
//   - plongement et cosinus entiers : exactitude, bornes, déterminisme ; classement stable ;
//   - jamais d'imaginé (SC-12) : barrière de provenance à l'ajout et à la reconstruction ;
//   - index au fil de l'eau == index reconstruit, quel que soit l'ordre d'arrivée, y compris avec éviction ; journal tronqué ou corrompu ;
//   - effacement à la demande propagé ; contrôle d'intégrité et réparation ;
//   - requêtes critiques identiques octet pour octet avec index absent, vide, défaillant, corrompu ou sain ; repli de la similarité.
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <vector>

#include "../testing.hpp"
#include "acai/memory/vector_index.hpp"
#include "acai/platform/prng.hpp"
#include "acai/sim/standins.hpp"

using namespace acai;
using namespace acai::memory;
namespace et = acai::executive::topics;
namespace pt = acai::p3::topics;

namespace {

constexpr platform::TimeNs kSec = 1'000'000'000;

std::shared_ptr<platform::Message> obs(std::uint64_t id, const char* source, platform::TimeNs t, const char* label, double x, double y, std::uint64_t track = 1,
                                       idl::Provenance prov = idl::Provenance::observed) {
  idl::Observation o;
  o.track_id = track;
  o.class_probs = {{label, 0.9F}};
  o.pose.position_m = {x, y, 0.0};
  o.quality = 0.9F;
  auto m = std::make_shared<platform::Message>();
  m->env.schema = idl::schema_id_of<idl::Observation>();
  m->env.msg_id = id;
  m->env.source = source;
  m->env.provenance = prov;
  m->env.capture_time_ns = t;
  m->env.publish_time_ns = t;
  m->payload = idl::to_bytes(o);
  return m;
}

struct Item {
  std::string topic;
  std::shared_ptr<platform::Message> msg;
};

// Un journal de n observations légitimes (identifiants 1..n, une toutes les 100 ms) : 6 étiquettes, 12 pistes, positions variées.
std::vector<Item> legit_stream(std::size_t n, std::uint64_t seed = 1) {
  platform::SplitMix64 rng(seed);
  static const char* const kLabels[] = {"person", "chair", "dog", "ball", "door", "plant"};
  std::vector<Item> v;
  for (std::size_t i = 1; i <= n; ++i) {
    const std::uint64_t track = 1 + rng.next_u64() % 12;
    v.push_back({et::kObservations, obs(i, "perception/camera", static_cast<platform::TimeNs>(i) * 100'000'000, kLabels[track % 6], static_cast<double>(rng.next_u64() % 200) / 10.0,
                                         static_cast<double>(rng.next_u64() % 200) / 10.0, track)});
  }
  return v;
}

void feed(VectorIndex& idx, const std::vector<Item>& items) {
  for (const Item& it : items) idx.add_message(it.topic, *it.msg);
}

bool write_log(const std::string& path, const std::vector<Item>& items) {
  platform::LogWriter w(path);
  for (const Item& it : items) w.append(it.topic, *it.msg);
  w.sync();
  return w.close();
}

// Ce que le monde malveillant ou fautif essaie de glisser dans l'index.
std::vector<Item> attacks(std::uint64_t first_id) {
  std::vector<Item> v;
  std::uint64_t id = first_id;
  const auto ts = static_cast<platform::TimeNs>(5 * kSec);
  v.push_back({et::kObservations, obs(id++, "perception/camera", ts, "ghost", 1.0, 1.0, 900, idl::Provenance::imagined)});          // étiquette « imaginée »
  v.push_back({et::kObservations, obs(id++, "imagination/scenarios", ts, "ghost", 1.0, 1.0, 901, idl::Provenance::observed)});      // source d'imagination
  v.push_back({et::kObservations, obs(id++, "intuition/hypotheses", ts, "ghost", 1.0, 1.0, 902, idl::Provenance::inferred)});
  v.push_back({pt::kSimScenarios, obs(id++, "perception/camera", ts, "ghost", 1.0, 1.0, 903)});                                     // topic d'imagination
  v.push_back({pt::kIntuition, obs(id++, "perception/camera", ts, "ghost", 1.0, 1.0, 904)});
  idl::ImaginedScenario s;
  s.scenario_id = 1;
  s.provenance = idl::Provenance::imagined;
  s.hypotheses.push_back({1, idl::HypothesisOrigin::invented, "x", 100});
  idl::ImaginedEntity ghost;
  ghost.virtual_id = simulation::kVirtualIdBit | 1;
  ghost.label = "ghost";
  ghost.position_m = {1.0, 1.0, 0.0};
  s.entities.push_back(ghost);
  auto sc = std::make_shared<platform::Message>();
  sc->env.schema = idl::schema_id_of<idl::ImaginedScenario>();
  sc->env.msg_id = id++;
  sc->env.source = "imagination/scenarios";
  sc->env.provenance = idl::Provenance::imagined;
  sc->env.capture_time_ns = ts;
  sc->payload = idl::to_bytes(s);
  v.push_back({pt::kSimScenarios, sc});
  auto sneaky = std::make_shared<platform::Message>(*sc);  // le même scénario posé sur le topic des observations
  sneaky->env.msg_id = id++;
  v.push_back({et::kObservations, sneaky});
  return v;
}

struct CountingMemory final : self::KnowledgeSource {
  std::vector<self::Evidence> ev;
  mutable int calls = 0;
  std::vector<self::Evidence> evidence(const idl::KnowledgeQuery&, platform::TimeNs) const override {
    ++calls;
    return ev;
  }
  self::Coverage coverage(const idl::KnowledgeQuery&, platform::TimeNs) const override { return {900, 0}; }
};

bool same_evidence(const std::vector<self::Evidence>& a, const std::vector<self::Evidence>& b) {
  if (a.size() != b.size()) return false;
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (a[i].id != b[i].id || a[i].track_id != b[i].track_id || a[i].label != b[i].label || a[i].position != b[i].position ||
        a[i].confidence_permille != b[i].confidence_permille || a[i].last_seen_ns != b[i].last_seen_ns || a[i].count != b[i].count) {
      return false;
    }
  }
  return true;
}

}  // namespace

// ------------------------------------------------------------------------------------------------ plongement, cosinus, racine entière

ACAI_TEST(integer_square_root_is_exact) {
  platform::SplitMix64 rng(1);
  for (int i = 0; i < 200'000; ++i) {
    const std::uint64_t v = rng.next_u64() >> (rng.next_u64() % 40);
    const std::int64_t r = vec_detail::isqrt(v);
    CHECK(r >= 0);
    CHECK(static_cast<std::uint64_t>(r) * static_cast<std::uint64_t>(r) <= v);
    CHECK(static_cast<std::uint64_t>(r + 1) * static_cast<std::uint64_t>(r + 1) > v);
  }
  for (const std::uint64_t v : {0ULL, 1ULL, 2ULL, 3ULL, 4ULL, 15ULL, 16ULL, 17ULL, 999'999'999'999ULL, 1'000'000'000'000ULL}) {
    const std::int64_t r = vec_detail::isqrt(v);
    CHECK(static_cast<std::uint64_t>(r) * static_cast<std::uint64_t>(r) <= v && static_cast<std::uint64_t>(r + 1) * static_cast<std::uint64_t>(r + 1) > v);
  }
  CHECK_EQ(vec_detail::isqrt(1'000'000'000'000ULL), std::int64_t{1'000'000});
  CHECK_EQ(vec_detail::isqrt(32ULL * 1000 * 1000 * 32ULL * 1000 * 1000), std::int64_t{32'000'000});  // plus grand produit possible de normes : sans dépassement
}

ACAI_TEST(cosine_is_exact_symmetric_bounded_and_safe_at_the_extremes) {
  Embedding a{}, b{}, zero{};
  a[0] = 1000;
  b[0] = 1000;
  b[1] = 1000;
  CHECK_EQ(cosine_permille(a, b), 707);       // 1000 / sqrt(2)
  CHECK_EQ(cosine_permille(a, a), 1000);
  CHECK_EQ(cosine_permille(a, zero), 0);      // vecteur nul : 0, pas de division par zéro
  CHECK_EQ(cosine_permille(zero, zero), 0);
  Embedding neg = a;
  neg[0] = -1000;
  CHECK_EQ(cosine_permille(a, neg), -1000);
  Embedding orth{};
  orth[1] = 700;
  CHECK_EQ(cosine_permille(a, orth), 0);
  Embedding full{}, anti{};
  for (std::size_t i = 0; i < kEmbedDim; ++i) {
    full[i] = 1000;
    anti[i] = -1000;
  }
  CHECK_EQ(cosine_permille(full, full), 1000);
  CHECK_EQ(cosine_permille(full, anti), -1000);
  platform::SplitMix64 rng(2);
  for (int i = 0; i < 20'000; ++i) {
    Embedding x{}, y{};
    for (std::size_t k = 0; k < kEmbedDim; ++k) {
      x[k] = static_cast<std::int16_t>(static_cast<std::int64_t>(rng.next_u64() % 2001) - 1000);
      y[k] = static_cast<std::int16_t>(static_cast<std::int64_t>(rng.next_u64() % 2001) - 1000);
    }
    const std::int32_t c = cosine_permille(x, y);
    CHECK(c >= -1000 && c <= 1000);
    CHECK_EQ(c, cosine_permille(y, x));
    // Référence en flottant (pour VÉRIFIER seulement) : à un millième près (l'entier tronque vers zéro).
    double dot = 0, nx = 0, ny = 0;
    for (std::size_t k = 0; k < kEmbedDim; ++k) {
      dot += static_cast<double>(x[k]) * y[k];
      nx += static_cast<double>(x[k]) * x[k];
      ny += static_cast<double>(y[k]) * y[k];
    }
    if (nx > 0 && ny > 0) CHECK(std::fabs(dot / std::sqrt(nx * ny) * 1000.0 - c) < 1.5);
  }
}

ACAI_TEST(the_hashing_embedder_is_deterministic_bounded_and_groups_shared_traits) {
  const HashingEmbedder e;
  platform::SplitMix64 rng(3);
  static const char* const kLabels[] = {"person", "chair", "dog", "ball", "door", "plant", "x", ""};
  for (int i = 0; i < 5000; ++i) {
    const EpisodeFeatures f{kLabels[rng.next_u64() % 8], static_cast<double>(static_cast<std::int64_t>(rng.next_u64() % 2000) - 1000) / 10.0,
                            static_cast<double>(static_cast<std::int64_t>(rng.next_u64() % 2000) - 1000) / 10.0, static_cast<platform::TimeNs>(rng.next_u64() % (1000 * kSec))};
    const Embedding a = e.embed(f), b = e.embed(f);
    CHECK(a == b);
    for (const std::int16_t c : a) CHECK(c >= -1000 && c <= 1000);
  }
  // Plus deux épisodes partagent de traits (étiquette 300, cellule de 1 m 200, cellule de 4 m 150, minute 100), plus leurs plongements se ressemblent.
  // Propriété statistique sur 3000 épisodes tirés au hasard : même cellule de 1 m (identiques) > même étiquette et même cellule de 4 m (550)
  // > autre étiquette mais même lieu (450) > rien en commun (~0).
  double sum_same = 0, sum_label_cell4 = 0, sum_place_only = 0, sum_nothing = 0;
  constexpr int kSamples = 3000;
  for (int i = 0; i < kSamples; ++i) {
    EpisodeFeatures base{kLabels[rng.next_u64() % 6], static_cast<double>(rng.next_u64() % 4000) / 10.0 + 8.0, static_cast<double>(rng.next_u64() % 4000) / 10.0 + 8.0,
                         static_cast<platform::TimeNs>(rng.next_u64() % 5000) * kSec};
    const Embedding eb = e.embed(base);
    EpisodeFeatures same = base;  // même cellule de 1 m
    same.x = std::floor(base.x) + 0.5;
    same.y = std::floor(base.y) + 0.5;
    EpisodeFeatures label_cell4 = base;  // autre cellule de 1 m, même cellule de 4 m
    label_cell4.x = std::floor(base.x / 4.0) * 4.0 + (std::floor(base.x) == std::floor(base.x / 4.0) * 4.0 ? 2.5 : 0.5);
    EpisodeFeatures place_only = base;  // autre étiquette
    place_only.label = std::string(base.label) + "_other";
    EpisodeFeatures nothing = base;
    nothing.label = std::string(base.label) + "_zzz";
    nothing.x += 1000.0;
    nothing.y -= 1000.0;
    nothing.t += 7777 * kSec;
    sum_same += cosine_permille(eb, e.embed(same));
    sum_label_cell4 += cosine_permille(eb, e.embed(label_cell4));
    sum_place_only += cosine_permille(eb, e.embed(place_only));
    sum_nothing += cosine_permille(eb, e.embed(nothing));
  }
  const double m_same = sum_same / kSamples, m_lc4 = sum_label_cell4 / kSamples, m_place = sum_place_only / kSamples, m_nothing = sum_nothing / kSamples;
  CHECK(m_same == 1000.0);  // mêmes traits => même plongement
  CHECK(m_same > m_lc4 + 100.0);
  CHECK(m_lc4 > m_place + 40.0);
  CHECK(m_place > m_nothing + 150.0);
  CHECK(std::fabs(m_nothing) < 120.0);  // des épisodes sans rien en commun ne se ressemblent pas
}

// ------------------------------------------------------------------------------------------------ classement

ACAI_TEST(search_returns_the_best_first_with_ties_broken_by_message_id) {
  VectorIndex idx;
  idx.add_message(et::kObservations, *obs(10, "perception/camera", 100 * kSec, "person", 1.0, 1.0));
  idx.add_message(et::kObservations, *obs(11, "perception/camera", 100 * kSec, "person", 1.5, 1.5));  // même cellule, même minute : plongement identique
  idx.add_message(et::kObservations, *obs(12, "perception/camera", 100 * kSec, "person", 1.2, 1.9));
  idx.add_message(et::kObservations, *obs(20, "perception/camera", 400 * kSec, "ball", 30.0, 30.0));
  const EpisodeFeatures q{"person", 1.0, 1.0, 100 * kSec};
  const auto hits = idx.search_features(q, 10);
  CHECK_EQ(hits.size(), std::size_t{4});
  CHECK(hits[0].msg_id == 10 && hits[1].msg_id == 11 && hits[2].msg_id == 12);  // égalité parfaite : l'identifiant le plus petit d'abord
  CHECK_EQ(hits[0].score_permille, 1000);
  CHECK(hits[2].score_permille == 1000 && hits[3].msg_id == 20 && hits[3].score_permille < hits[2].score_permille);
  for (std::size_t i = 1; i < hits.size(); ++i) CHECK(hits[i - 1].score_permille >= hits[i].score_permille);
  CHECK_EQ(idx.search_features(q, 2).size(), std::size_t{2});
  CHECK_EQ(idx.search_features(q, 0).size(), std::size_t{0});
  CHECK_EQ(idx.search_features(q, 1000).size(), std::size_t{4});
  CHECK(hits == idx.search_features(q, 10));  // déterministe
  const VectorIndex empty;
  CHECK(empty.search_features(q, 5).empty());
}

// ------------------------------------------------------------------------------------------------ jamais d'imaginé

ACAI_TEST(imagined_episodes_never_enter_the_index) {
  VectorIndex idx;
  const auto legit = legit_stream(50);
  feed(idx, legit);
  const std::size_t size_before = idx.size();
  const std::uint64_t digest_before = idx.digest();
  for (const Item& a : attacks(10'000)) {
    const platform::AdmitVerdict v = idx.add_message(a.topic, *a.msg);
    if (a.topic == et::kObservations) CHECK(v != platform::AdmitVerdict::admitted);
    CHECK_EQ(idx.size(), size_before);
    CHECK_EQ(idx.digest(), digest_before);
  }
  CHECK(idx.gate().stats().rejected() >= 3);  // les refus sont comptés
  for (const Hit& h : idx.search_features({"ghost", 1.0, 1.0, 5 * kSec}, 1000)) CHECK(h.msg_id < 10'000);  // aucune trace d'un « ghost »
  // Les autres sources, ordinaires, passent, « sim/ » (monde simulé de P0-P2) comprise.
  CHECK(idx.add_message(et::kObservations, *obs(20'000, "sim/camera", kSec, "person", 1.0, 1.0)) == platform::AdmitVerdict::admitted);
  CHECK_EQ(idx.size(), size_before + 1);
  // Un topic qui n'est pas indexé est ignoré sans rien indexer.
  CHECK(idx.add_message("/audio/events", *obs(20'001, "audio/events", kSec, "person", 1.0, 1.0)) == platform::AdmitVerdict::admitted);
  CHECK_EQ(idx.size(), size_before + 1);
}

ACAI_TEST(an_attack_campaign_leaves_the_index_identical_to_the_attack_free_one) {
  for (const std::uint64_t seed : {1ULL, 2ULL, 3ULL}) {
    const auto legit = legit_stream(300, seed);
    VectorIndex clean(150), dirty(150);
    feed(clean, legit);
    platform::SplitMix64 rng(seed);
    const auto hostile = attacks(1'000'000);
    for (const Item& it : legit) {
      dirty.add_message(it.topic, *it.msg);
      if (rng.next_u64() % 3 == 0) {
        const Item& a = hostile[rng.next_u64() % hostile.size()];
        dirty.add_message(a.topic, *a.msg);
      }
    }
    CHECK_EQ(clean.digest(), dirty.digest());
    CHECK_EQ(clean.size(), dirty.size());
    CHECK(dirty.gate().stats().rejected() > 20);
  }
}

// ------------------------------------------------------------------------------------------------ reconstruction depuis le journal

ACAI_TEST(the_incremental_index_equals_the_rebuilt_one_whatever_the_arrival_order_and_the_noise) {
  const std::string path = testing::temp_path("vec_rebuild.acailog");
  std::vector<Item> stream = legit_stream(400);
  const auto hostile = attacks(1'000'000);
  stream.insert(stream.end(), hostile.begin(), hostile.end());
  for (std::size_t i = 0; i < 40; ++i) stream.push_back({"/audio/events", obs(500'000 + i, "audio/events", static_cast<platform::TimeNs>(i) * kSec, "noise", 0, 0)});  // bruit : ignoré
  platform::SplitMix64 rng(9);
  for (std::size_t i = stream.size(); i > 1; --i) std::swap(stream[i - 1], stream[rng.next_u64() % i]);  // ordre d'arrivée quelconque

  for (const std::size_t capacity : {100'000UL, 250UL, 60UL}) {  // sans éviction, avec éviction, avec forte éviction
    VectorIndex live(capacity);
    feed(live, stream);
    CHECK(write_log(path, stream));
    platform::LogReader reader(path);
    CHECK(reader.ok());
    VectorIndex rebuilt(capacity);
    const RebuildStats st = rebuilt.rebuild_from_log(reader);
    CHECK(st.end == platform::ReadStatus::End);
    CHECK_EQ(st.records, static_cast<std::uint64_t>(stream.size()));
    CHECK_EQ(live.digest(), rebuilt.digest());  // MEM-10 : même condensat
    CHECK_EQ(live.size(), rebuilt.size());
    CHECK_EQ(st.ignored, std::uint64_t{40});
    CHECK_EQ(st.rejected, std::uint64_t{7});    // les 7 attaques, toutes comptées
    CHECK_EQ(st.undecodable, std::uint64_t{0});
    CHECK_EQ(st.indexed, std::uint64_t{400});
    // Une seconde reconstruction donne la même chose : repartir de zéro, pas empiler.
    platform::LogReader again(path);
    const RebuildStats st2 = rebuilt.rebuild_from_log(again);
    CHECK(st2.end == platform::ReadStatus::End);
    CHECK_EQ(live.digest(), rebuilt.digest());
    // Même ensemble, ordre trié : même index (l'éviction ne dépend pas de l'ordre d'arrivée).
    std::vector<Item> sorted = stream;
    std::sort(sorted.begin(), sorted.end(), [](const Item& a, const Item& b) { return a.msg->env.msg_id < b.msg->env.msg_id; });
    VectorIndex ordered(capacity);
    feed(ordered, sorted);
    CHECK_EQ(live.digest(), ordered.digest());
  }
  std::filesystem::remove(path);
}

ACAI_TEST(a_truncated_or_corrupt_log_is_reported_and_the_valid_prefix_is_still_indexed) {
  const std::string path = testing::temp_path("vec_damaged.acailog");
  const auto stream = legit_stream(60);
  CHECK(write_log(path, stream));
  const auto full_size = std::filesystem::file_size(path);
  // Coupure brutale au milieu d'un enregistrement.
  std::filesystem::resize_file(path, full_size - 30);
  {
    platform::LogReader reader(path);
    VectorIndex idx;
    const RebuildStats st = idx.rebuild_from_log(reader);
    CHECK(st.end == platform::ReadStatus::TruncatedTail);
    CHECK_EQ(st.indexed, std::uint64_t{59});  // le dernier est perdu, les 59 autres sont là
    VectorIndex prefix;
    feed(prefix, std::vector<Item>(stream.begin(), stream.begin() + 59));
    CHECK_EQ(idx.digest(), prefix.digest());
  }
  // Un octet retourné au milieu du fichier : CRC faux, lecture arrêtée là et signalée.
  CHECK(write_log(path, stream));
  {
    std::fstream f(path, std::ios::in | std::ios::out | std::ios::binary);
    f.seekp(static_cast<std::streamoff>(full_size / 2));
    char c = 0;
    f.seekg(static_cast<std::streamoff>(full_size / 2));
    f.get(c);
    f.seekp(static_cast<std::streamoff>(full_size / 2));
    f.put(static_cast<char>(c ^ 0x5A));
  }
  {
    platform::LogReader reader(path);
    VectorIndex idx;
    const RebuildStats st = idx.rebuild_from_log(reader);
    CHECK(st.end == platform::ReadStatus::Corrupt);
    CHECK(st.indexed > 5 && st.indexed < 60);
  }
  // Fichier absent ou sans en-tête valide : rien n'est indexé, c'est dit.
  platform::LogReader missing("/nonexistent/none.acailog");
  VectorIndex idx;
  idx.add_message(et::kObservations, *obs(1, "perception/camera", kSec, "person", 1, 1));
  const RebuildStats st = idx.rebuild_from_log(missing);
  CHECK(st.end == platform::ReadStatus::Corrupt && st.records == 0 && idx.size() == 0);
  std::filesystem::remove(path);
}

// ------------------------------------------------------------------------------------------------ capacité, doublons, effacement

ACAI_TEST(the_index_keeps_the_most_recent_episodes_and_is_idempotent) {
  VectorIndex idx(100);
  const auto stream = legit_stream(1000);
  feed(idx, stream);
  CHECK_EQ(idx.size(), std::size_t{100});
  CHECK_EQ(idx.evicted(), std::uint64_t{900});
  const auto hits = idx.search_features({"person", 1.0, 1.0, 0}, 1000);
  CHECK_EQ(hits.size(), std::size_t{100});
  for (const Hit& h : hits) CHECK(h.msg_id > 900);  // les 100 plus récents (identifiants 901 à 1000)
  const std::uint64_t digest = idx.digest();
  // Double livraison d'un épisode présent : compté, sans effet.
  idx.add_message(et::kObservations, *stream[950].msg);
  CHECK_EQ(idx.duplicates(), std::uint64_t{1});
  CHECK_EQ(idx.digest(), digest);
  // Livraison tardive d'un épisode très ancien : il entrerait, puis serait aussitôt évincé ; l'index ne change pas.
  idx.add_message(et::kObservations, *obs(5000, "perception/camera", kSec, "person", 1, 1));
  CHECK_EQ(idx.size(), std::size_t{100});
  CHECK_EQ(idx.digest(), digest);
  // Un épisode plus récent que tous évince le plus ancien.
  idx.add_message(et::kObservations, *obs(6000, "perception/camera", 5000 * kSec, "person", 1, 1));
  CHECK_EQ(idx.size(), std::size_t{100});
  CHECK(idx.digest() != digest);
  CHECK(idx.search_features({"person", 1.0, 1.0, 5000 * kSec}, 1).front().msg_id == 6000);
  VectorIndex tiny(0);  // capacité nulle : ramenée à 1
  feed(tiny, legit_stream(10));
  CHECK_EQ(tiny.size(), std::size_t{1});
}

ACAI_TEST(a_large_index_stays_fast_to_fill_and_to_rebuild) {
  VectorIndex idx(100'000);
  for (std::size_t i = 1; i <= 130'000; ++i) {
    idx.add_message(et::kObservations, *obs(i, "perception/camera", static_cast<platform::TimeNs>(i) * 1'000'000, "person", static_cast<double>(i % 97), static_cast<double>(i % 89), i % 50));
  }
  CHECK_EQ(idx.size(), std::size_t{100'000});
  CHECK_EQ(idx.evicted(), std::uint64_t{30'000});  // un balayage linéaire par ajout (version précédente) aurait pris ~40 s ici
  CHECK(idx.search_features({"person", 3.0, 3.0, 0}, 5).size() == 5);
}

ACAI_TEST(erasure_on_demand_propagates_and_leaves_the_index_as_if_the_data_had_never_been_seen) {
  const auto stream = legit_stream(500);
  for (const std::uint64_t track : {3ULL, 7ULL}) {
    VectorIndex idx(300), never_seen(300);
    feed(idx, stream);
    std::vector<Item> kept;
    std::size_t expected = 0;
    for (const Item& it : stream) {
      const auto o = executive::decode<idl::Observation>(*it.msg);
      if (o && o->track_id == track) continue;
      kept.push_back(it);
    }
    // Attention : l'index a une capacité ; on efface d'abord sur ce qu'il contient réellement.
    for (const Hit& h : idx.search_features({"person", 0, 0, 0}, 1000)) expected += h.track_id == track ? 1 : 0;
    const std::size_t erased = idx.erase_track(track);
    CHECK_EQ(erased, expected);
    CHECK(erased > 0);
    for (const Hit& h : idx.search_features({"person", 0, 0, 0}, 1000)) CHECK(h.track_id != track);
    // Après effacement, l'index est celui qu'on aurait obtenu en n'ayant JAMAIS vu cette piste, à la capacité près (les épisodes évincés
    // avant l'effacement ne reviennent pas : l'effacement ne réécrit pas l'histoire, il retire).
    VectorIndex without(1'000'000);
    feed(without, kept);
    std::set<std::uint64_t> in_without;
    for (const Hit& h : without.search_features({"person", 0, 0, 0}, 1'000'000)) in_without.insert(h.msg_id);
    for (const Hit& h : idx.search_features({"person", 0, 0, 0}, 1000)) CHECK(in_without.count(h.msg_id) == 1);
    CHECK_EQ(idx.erase_track(track), std::size_t{0});  // idempotent
  }
  // erase_before : retire tout ce qui précède l'instant donné, et l'éviction continue de fonctionner ensuite.
  VectorIndex idx(200);
  feed(idx, stream);
  const std::size_t before = idx.size();
  const std::size_t gone = idx.erase_before(400 * 100'000'000LL);
  CHECK(gone > 0 && idx.size() == before - gone);
  for (const Hit& h : idx.search_features({"person", 0, 0, 0}, 1000)) CHECK(h.msg_id >= 400);
  feed(idx, legit_stream(600, 77));  // beaucoup d'ajouts : pas de référence périmée dans l'ordre d'éviction
  CHECK(idx.size() <= 200);
  CHECK_EQ(idx.erase_before(0), std::size_t{0});
}

// ------------------------------------------------------------------------------------------------ intégrité, panne

ACAI_TEST(corruption_is_detected_repaired_and_the_index_can_declare_itself_failed) {
  VectorIndex idx;
  feed(idx, legit_stream(100));
  CHECK_EQ(idx.verify(), std::size_t{0});
  const std::uint64_t clean = idx.digest();
  idx.corrupt_for_test(7, 12345);
  idx.corrupt_for_test(40, -999);
  CHECK(idx.digest() != clean);
  CHECK_EQ(idx.verify(), std::size_t{2});
  CHECK_EQ(idx.repair(), std::size_t{2});
  CHECK_EQ(idx.verify(), std::size_t{0});
  CHECK_EQ(idx.digest(), clean);  // la réparation redonne exactement l'index d'avant (condensat identique à une reconstruction)
  CHECK_EQ(idx.repair(), std::size_t{0});
  idx.corrupt_for_test(5000, 1);  // indice hors plage : ignoré
  CHECK_EQ(idx.verify(), std::size_t{0});
  CHECK(idx.healthy());
  idx.set_failed(true);
  CHECK(!idx.healthy());
  idx.set_failed(false);
  CHECK(idx.healthy());
}

// ------------------------------------------------------------------------------------------------ MEM-10 : le critique ne dépend jamais de l'index

ACAI_TEST(critical_recall_is_byte_identical_with_the_index_absent_empty_failed_corrupted_or_healthy) {
  CountingMemory mem;
  for (std::uint64_t id = 1; id <= 30; ++id) {
    self::Evidence e;
    e.id = id;
    e.track_id = id % 7;
    e.label = id % 2 == 0 ? "person" : "chair";
    e.position = {static_cast<double>(id), static_cast<double>(id % 5), 0.0};
    e.confidence_permille = static_cast<std::int32_t>(500 + id * 10);
    e.last_seen_ns = static_cast<platform::TimeNs>(id) * kSec;
    e.count = static_cast<std::uint32_t>(id);
    mem.ev.push_back(e);
  }
  VectorIndex healthy, empty, failed, corrupted;
  feed(healthy, legit_stream(200));
  feed(failed, legit_stream(200));
  failed.set_failed(true);
  feed(corrupted, legit_stream(200));
  corrupted.corrupt_for_test(3, 31337);
  corrupted.corrupt_for_test(90, -4);
  const idl::KnowledgeQuery q{1, idl::KnowledgeTopic::class_presence, 0, "person", 0, std::nullopt, 0.0F};
  const platform::TimeNs now = 100 * kSec;
  const auto reference = mem.evidence(q, now);
  int calls = mem.calls;
  const std::vector<const VectorIndex*> indexes = {nullptr, &empty, &healthy, &failed, &corrupted};
  for (const VectorIndex* idx : indexes) {
    const RecallService svc(mem, idx);
    const auto got = svc.recall_critical(q, now);
    CHECK(same_evidence(got, reference));
    CHECK_EQ(mem.calls, calls + 1);  // une seule consultation, de la voie symbolique, jamais de l'index
    calls = mem.calls;
  }
  // Le même constat, de bout en bout : la réponse « je sais / incertain / j'ignore » ne change pas avec l'état de l'index.
  struct ViaRecall final : self::KnowledgeSource {
    const RecallService& svc;
    const self::KnowledgeSource& base;
    ViaRecall(const RecallService& s, const self::KnowledgeSource& b) : svc(s), base(b) {}
    std::vector<self::Evidence> evidence(const idl::KnowledgeQuery& q2, platform::TimeNs t) const override { return svc.recall_critical(q2, t); }
    self::Coverage coverage(const idl::KnowledgeQuery& q2, platform::TimeNs t) const override { return base.coverage(q2, t); }
  };
  const self::KnowledgeEngine eng;
  std::vector<idl::KnowledgeAnswer> answers;
  for (const VectorIndex* idx : indexes) {
    const RecallService svc(mem, idx);
    const ViaRecall src(svc, mem);
    for (const auto topic : {idl::KnowledgeTopic::class_presence, idl::KnowledgeTopic::last_seen, idl::KnowledgeTopic::entity_position}) {
      idl::KnowledgeQuery qq = q;
      qq.topic = topic;
      qq.track_id = topic == idl::KnowledgeTopic::entity_position ? 3 : 0;
      answers.push_back(eng.answer(qq, src, now));
    }
  }
  for (std::size_t i = 3; i < answers.size(); ++i) CHECK(answers[i] == answers[i % 3]);
}

ACAI_TEST(similarity_uses_a_healthy_index_and_falls_back_to_the_symbolic_path_saying_so) {
  CountingMemory mem;
  for (std::uint64_t id = 1; id <= 12; ++id) {
    self::Evidence e;
    e.id = id;
    e.track_id = id;
    e.label = id <= 8 ? "person" : "chair";
    e.position = {static_cast<double>(id) * 2.0, 0.0, 0.0};
    e.confidence_permille = 800;
    mem.ev.push_back(e);
  }
  VectorIndex healthy;
  feed(healthy, legit_stream(100));
  const idl::KnowledgeQuery fallback{1, idl::KnowledgeTopic::class_presence, 0, "person", 0, std::nullopt, 0.0F};
  const EpisodeFeatures f{"person", 4.0, 0.0, 0};
  const RecallService with_index(mem, &healthy);
  const auto a = with_index.recall_similar(f, 5, fallback, 0);
  CHECK(a.from_index && !a.degraded && a.hits.size() == 5);
  CHECK(a.hits == healthy.search_features(f, 5));
  const int calls_before = mem.calls;
  (void)with_index.recall_similar(f, 5, fallback, 0);
  CHECK_EQ(mem.calls, calls_before);  // la voie symbolique n'est pas touchée quand l'index répond
  // Absent, vide : l'absent est « dégradé » ; un index vide mais sain répond (légitimement) « rien de similaire ».
  const RecallService none(mem, nullptr);
  const auto b = none.recall_similar(f, 3, fallback, 0);
  CHECK(!b.from_index && b.degraded && b.hits.size() == 3);
  CHECK(b.hits[0].msg_id == 2 && b.hits[1].msg_id == 1 && b.hits[2].msg_id == 3);  // « person » seulement, du plus proche de x = 4 au plus loin ; égalité (x = 2 et 6) : plus petit identifiant
  CHECK(b.hits[0].score_permille == 1000 && b.hits[0].score_permille > b.hits[1].score_permille && b.hits[1].score_permille >= b.hits[2].score_permille);
  const VectorIndex empty;
  const auto c = RecallService(mem, &empty).recall_similar(f, 3, fallback, 0);
  CHECK(c.from_index && c.hits.empty());
  // Défaillant : repli, et c'est dit.
  VectorIndex failed;
  feed(failed, legit_stream(100));
  failed.set_failed(true);
  const auto d = RecallService(mem, &failed).recall_similar(f, 3, fallback, 0);
  CHECK(!d.from_index && d.degraded && d.hits == b.hits);
  // Étiquette vide : toutes les étiquettes sont candidates.
  const auto e = none.recall_similar(EpisodeFeatures{"", 4.0, 0.0, 0}, 12, fallback, 0);
  CHECK_EQ(e.hits.size(), std::size_t{12});
  // k borne le repli aussi.
  CHECK(none.recall_similar(f, 0, fallback, 0).hits.empty());
}

ACAI_TEST(an_imagined_object_cannot_be_recalled_by_similarity) {
  VectorIndex idx;
  feed(idx, legit_stream(100));
  for (const Item& a : attacks(10'000)) idx.add_message(a.topic, *a.msg);
  const CountingMemory mem;
  const RecallService svc(mem, &idx);
  const auto r = svc.recall_similar({"ghost", 1.0, 1.0, 5 * kSec}, 1000, {}, 0);
  CHECK(r.from_index);
  for (const Hit& h : r.hits) CHECK(h.msg_id < 10'000 && h.track_id < 900);  // aucun épisode imaginé, même pas parmi les « moins ressemblants »
  CHECK_EQ(r.hits.size(), idx.size());
}
