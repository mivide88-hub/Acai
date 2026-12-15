// Savoir, incertain, j'ignore (SOI-03) : le robot répond d'après sa CONFIANCE et la COUVERTURE de sa mémoire.
//   - décroissance entière de la confiance (valeurs exactes, monotonie, bornes) ;
//   - assainissement des questions venues du réseau ;
//   - tables de décision des trois sujets, bornes exactes des seuils, et la propriété centrale : jamais « je sais » sans indice ET couverture ;
//   - métamorphiques : plus de couverture / de confiance ne dégrade jamais la réponse, plus de vieillesse ne l'améliore jamais ;
//   - service de bus et intégration avec les doubles de P1 (y compris : un objet imaginé n'est jamais « su »).
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <thread>
#include <vector>

#include "../testing.hpp"
#include "acai/platform/prng.hpp"
#include "acai/sim/exec_world.hpp"
#include "acai/sim/standins.hpp"
#include "acai/self/knowledge.hpp"
#include "p3_support.hpp"

using namespace acai;
using namespace acai::self;
using acai::executive::Out;
namespace et = acai::executive::topics;
namespace pt = acai::p3::topics;

namespace {

constexpr platform::TimeNs kSec = 1'000'000'000;
constexpr platform::TimeNs kNow = 1000 * kSec;

struct FakeMemory final : KnowledgeSource {
  std::vector<Evidence> ev;
  Coverage cov;
  std::vector<Evidence> evidence(const idl::KnowledgeQuery&, platform::TimeNs) const override { return ev; }
  Coverage coverage(const idl::KnowledgeQuery&, platform::TimeNs) const override { return cov; }
};

Evidence evidence(std::uint64_t id, const char* label, std::int32_t conf, std::int64_t age_s, double x = 1.5, double y = 2.5) {
  Evidence e;
  e.id = id;
  e.track_id = id;
  e.label = label;
  e.position = {x, y, 0.0};
  e.confidence_permille = conf;
  e.last_seen_ns = kNow - age_s * kSec;
  e.count = 3;
  return e;
}

idl::KnowledgeQuery query(idl::KnowledgeTopic t, std::uint64_t track = 0, const char* label = "", std::int32_t window_ms = 0) {
  idl::KnowledgeQuery q;
  q.query_id = 77;
  q.topic = t;
  q.track_id = track;
  q.label = label;
  q.window_ms = window_ms;
  return q;
}

bool has(const std::string& text, const char* needle) { return text.find(needle) != std::string::npos; }
int quality(idl::KnowledgeStatus s) { return 2 - static_cast<int>(s); }  // savoir 2, incertain 1, j'ignore 0

}  // namespace

// ------------------------------------------------------------------------------------------------ décroissance

ACAI_TEST(decay_is_exact_at_half_lives_monotone_bounded_and_overflow_safe) {
  using know_detail::decay_permille;
  const std::int64_t hl = 20'000'000'000LL;
  CHECK_EQ(decay_permille(800, 0, hl), 800);
  CHECK_EQ(decay_permille(800, hl / 2, hl), 600);  // interpolation linéaire à l'intérieur d'une demi-vie
  CHECK_EQ(decay_permille(800, hl, hl), 400);
  CHECK_EQ(decay_permille(800, 2 * hl, hl), 200);
  CHECK_EQ(decay_permille(800, 3 * hl, hl), 100);
  CHECK_EQ(decay_permille(1000, 30 * hl, hl), 0);  // au-delà de 30 demi-vies : plus rien
  CHECK_EQ(decay_permille(1000, std::numeric_limits<std::int64_t>::max() / 4, hl), 0);
  CHECK_EQ(decay_permille(0, 5, hl), 0);
  CHECK_EQ(decay_permille(-5, 5, hl), 0);
  CHECK_EQ(decay_permille(500, -1, hl), 500);  // un âge négatif (indice « du futur ») ne rajeunit rien
  CHECK_EQ(decay_permille(500, 5, 0), 0);      // demi-vie nulle : donnée inexploitable
  CHECK_EQ(decay_permille(500, 5, -3), 0);
  constexpr std::int64_t kMaxHl = 1'000'000'000LL * 1'000'000LL;  // la demi-vie maximale autorisée par la validation, en ns
  CHECK(decay_permille(1000, kMaxHl / 3, kMaxHl) > 800);           // pas de dépassement d'entier : résultat sensé
  CHECK(decay_permille(1000, kMaxHl * 5 + 7, kMaxHl) <= 32);
  for (const std::int64_t conf : {1, 2, 3, 50, 333, 700, 999, 1000}) {
    std::int64_t prev = conf;
    for (std::int64_t age = 0; age <= 6 * hl; age += hl / 97) {
      const std::int64_t d = decay_permille(conf, age, hl);
      CHECK(d >= 0 && d <= conf);
      CHECK(d <= prev);  // jamais plus fiable en vieillissant
      prev = d;
    }
  }
}

// ------------------------------------------------------------------------------------------------ assainissement des questions

ACAI_TEST(questions_from_the_network_are_sanitized) {
  const KnowledgeEngine eng;
  idl::KnowledgeQuery q = query(idl::KnowledgeTopic::class_presence);
  q.label = std::string("per\x01son\n\x7F") + std::string(200, 'x');
  const idl::KnowledgeQuery s = eng.sanitize(q);
  CHECK(s.label.size() <= eng.config().max_label);
  for (const char c : s.label) CHECK(static_cast<unsigned char>(c) >= 0x20 && static_cast<unsigned char>(c) != 0x7F);
  CHECK(s.label.rfind("per son", 0) == 0);  // les caractères de contrôle deviennent des espaces
  // Séquence UTF-8 coupée par la troncature : supprimée en entier, jamais laissée à moitié.
  q.label = std::string(63, 'a') + "é";
  CHECK(eng.sanitize(q).label == std::string(63, 'a'));
  q.label = std::string(62, 'a') + "é";
  CHECK(eng.sanitize(q).label == std::string(62, 'a') + "é");  // qui tient entier : conservée
  // Fenêtre
  q = query(idl::KnowledgeTopic::class_presence);
  q.window_ms = 0;
  CHECK_EQ(eng.sanitize(q).window_ms, 60'000);
  q.window_ms = -9;
  CHECK_EQ(eng.sanitize(q).window_ms, 60'000);
  q.window_ms = 2'000'000'000;
  CHECK_EQ(eng.sanitize(q).window_ms, 86'400'000);
  q.window_ms = 5000;
  CHECK_EQ(eng.sanitize(q).window_ms, 5000);
  // Zone et rayon
  q.region = idl::PlanarPose{1.0, 2.0, 0.0};
  for (const float bad : {std::nanf(""), std::numeric_limits<float>::infinity(), -1.0F}) {
    q.radius_m = bad;
    CHECK_EQ(eng.sanitize(q).radius_m, 0.0F);
  }
  q.radius_m = 1000.0F;
  CHECK_EQ(eng.sanitize(q).radius_m, 50.0F);
  q.radius_m = 3.0F;
  CHECK(eng.sanitize(q).region.has_value() && eng.sanitize(q).radius_m == 3.0F);
  for (const double bad : {std::nan(""), std::numeric_limits<double>::infinity(), 1.0e7, -1.0e7}) {
    q.region = idl::PlanarPose{bad, 0.0, 0.0};
    q.radius_m = 3.0F;
    const idl::KnowledgeQuery t = eng.sanitize(q);
    CHECK(!t.region.has_value() && t.radius_m == 0.0F);  // zone illisible : ignorée, pas devinée
  }
  q.region.reset();
  q.radius_m = 3.0F;
  CHECK_EQ(eng.sanitize(q).radius_m, 0.0F);  // un rayon sans centre ne désigne rien
}

ACAI_TEST(an_unknown_topic_is_answered_i_dont_know_never_guessed) {
  FakeMemory m;
  m.ev = {evidence(1, "chair", 900, 1)};
  m.cov = {1000, kNow};
  idl::KnowledgeQuery q = query(idl::KnowledgeTopic::entity_position, 1);
  q.topic = static_cast<idl::KnowledgeTopic>(99);
  const auto a = KnowledgeEngine().answer(q, m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::unknown);
  CHECK_EQ(a.query_id, std::uint64_t{77});
  CHECK(has(a.text, "J'ignore") && has(a.text, "sujet inconnu"));
  CHECK(a.cited_ids.empty());
  const auto u = KnowledgeEngine::unreadable_answer(std::string("octets\x01\x02") + std::string(500, 'z'));
  CHECK(u.status == idl::KnowledgeStatus::unknown && has(u.text, "illisible") && u.text.size() < 200);
  for (const char c : u.text) CHECK(static_cast<unsigned char>(c) >= 0x20);
}

// ------------------------------------------------------------------------------------------------ « où est X ? »

ACAI_TEST(entity_position_follows_the_decision_table_and_its_exact_thresholds) {
  const KnowledgeEngine eng;
  FakeMemory m;
  // Je sais : indice fiable (statique, récent) ET zone regardée.
  m.ev = {evidence(11, "chair", 900, 10)};
  m.cov = {800, kNow - 2 * kSec};
  auto a = eng.answer(query(idl::KnowledgeTopic::entity_position, 11, "chair"), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::know);
  CHECK(has(a.text, "Je sais") && has(a.text, "(1,5 ; 2,5) m") && has(a.text, "10 s") && has(a.text, "80 %"));
  CHECK(a.cited_ids == std::vector<std::uint64_t>{11});
  CHECK_EQ(a.query_id, std::uint64_t{77});
  CHECK(a.confidence_permille > 890 && a.confidence_permille <= 900);
  CHECK_EQ(a.coverage_permille, 800);
  // Bornes exactes : couverture 500 suffit, 499 non ; confiance 700 suffit, 699 non (et « 69 % » ne s'affiche jamais « 70 % »).
  m.ev = {evidence(11, "chair", 900, 0)};
  m.cov = {500, kNow};
  CHECK(eng.answer(query(idl::KnowledgeTopic::entity_position, 11), m, kNow).status == idl::KnowledgeStatus::know);
  m.cov = {499, kNow};
  a = eng.answer(query(idl::KnowledgeTopic::entity_position, 11), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::uncertain && has(a.text, "je n'ai regardé que 49 %") && has(a.text, "seuil de 50 %"));
  m.cov = {900, kNow};
  m.ev = {evidence(11, "chair", 700, 0)};
  CHECK(eng.answer(query(idl::KnowledgeTopic::entity_position, 11), m, kNow).status == idl::KnowledgeStatus::know);
  m.ev = {evidence(11, "chair", 699, 0)};
  a = eng.answer(query(idl::KnowledgeTopic::entity_position, 11), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::uncertain && has(a.text, "confiance restante 69 %") && has(a.text, "seuil de 70 %"));
  // Un meuble garde sa confiance une minute ; une personne la perd (demi-vie 20 s : 900 -> 112 à 60 s).
  m.ev = {evidence(11, "chair", 900, 60)};
  CHECK(eng.answer(query(idl::KnowledgeTopic::entity_position, 11), m, kNow).status == idl::KnowledgeStatus::know);
  m.ev = {evidence(12, "person", 900, 60)};
  a = eng.answer(query(idl::KnowledgeTopic::entity_position, 12), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::uncertain);
  CHECK_EQ(a.confidence_permille, 112);
  // Sans indice : jamais « je sais » ; « j'ignore » si la zone est à peine regardée.
  m.ev.clear();
  for (const std::int32_t cov : {0, 100, 299}) {
    m.cov = {cov, kNow};
    a = eng.answer(query(idl::KnowledgeTopic::entity_position, 5, "person"), m, kNow);
    CHECK(a.status == idl::KnowledgeStatus::unknown && has(a.text, "J'ignore") && a.cited_ids.empty());
  }
  for (const std::int32_t cov : {300, 600, 1000}) {
    m.cov = {cov, kNow};
    a = eng.answer(query(idl::KnowledgeTopic::entity_position, 5, "person"), m, kNow);
    CHECK(a.status == idl::KnowledgeStatus::uncertain && has(a.text, "Incertain") && has(a.text, "aucun indice") && a.cited_ids.empty());
  }
}

// ------------------------------------------------------------------------------------------------ « y a-t-il un X ? »

ACAI_TEST(class_presence_distinguishes_present_stale_absent_and_unobserved) {
  const KnowledgeEngine eng;
  FakeMemory m;
  m.cov = {900, kNow - 3 * kSec};
  m.ev = {evidence(1, "dog", 850, 4, 2.0, 1.0)};  // un chien vu il y a 4 s (demi-vie 20 s : ~700+ après décroissance)
  auto a = eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "dog"), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::know && has(a.text, "Oui") && has(a.text, "« dog »") && a.cited_ids.size() == 1);
  m.ev = {evidence(1, "dog", 850, 4, 2.0, 1.0), evidence(2, "dog", 900, 1, 3.0, 1.0)};
  a = eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "dog"), m, kNow);
  CHECK(has(a.text, "2 entités") && a.cited_ids.size() == 2);
  // Vu, mais hors de la fenêtre : ni présence actuelle, ni absence.
  m.ev = {evidence(3, "chair", 900, 300)};
  a = eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "chair", 60'000), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::uncertain && has(a.text, "au-delà de la fenêtre") && has(a.text, "300 s") && a.cited_ids.size() == 1);
  a = eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "chair", 600'000), m, kNow);  // fenêtre élargie : maintenant dans la fenêtre
  CHECK(a.status == idl::KnowledgeStatus::know && has(a.text, "Oui"));
  // Absence constatée : zone presque entièrement ET récemment observée.
  m.ev.clear();
  m.cov = {800, kNow - 30 * kSec};
  a = eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "ghost"), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::know && has(a.text, "Non : aucune entité") && has(a.text, "« ghost »") && a.cited_ids.empty());
  m.cov = {799, kNow};  // juste en dessous du seuil de couverture
  CHECK(eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "ghost"), m, kNow).status == idl::KnowledgeStatus::uncertain);
  m.cov = {1000, kNow - 31 * kSec};  // couverture totale mais trop ancienne
  a = eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "ghost"), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::uncertain && has(a.text, "depuis trop longtemps"));
  m.cov = {1000, 0};  // jamais observée (last_observed = 0) : pas d'absence affirmée, quelle que soit la couverture annoncée
  CHECK(eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "ghost"), m, kNow).status != idl::KnowledgeStatus::know);
  m.cov = {200, kNow};
  a = eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "ghost"), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::unknown && has(a.text, "J'ignore") && has(a.text, "20 %"));
  m.cov = {500, kNow};
  a = eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "ghost"), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::uncertain && has(a.text, "il en faut 80 %"));
}

// ------------------------------------------------------------------------------------------------ « quand l'as-tu vu ? »

ACAI_TEST(last_seen_is_a_past_fact_that_does_not_decay_and_picks_the_most_recent_sighting) {
  const KnowledgeEngine eng;
  FakeMemory m;
  m.cov = {100, 0};
  m.ev = {evidence(1, "person", 900, 3600, 4.0, 5.0)};  // il y a une heure : une personne, donc fiabilité de présence nulle…
  auto a = eng.answer(query(idl::KnowledgeTopic::last_seen, 1, "person"), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::know);  // … mais l'observation passée, elle, ne vieillit pas
  CHECK(has(a.text, "dernière observation il y a 3600 s") && has(a.text, "(4,0 ; 5,0) m"));
  // Plusieurs observations : la plus RÉCENTE, pas la plus fiable.
  m.ev = {evidence(1, "person", 950, 500, 1.0, 1.0), evidence(2, "person", 720, 40, 7.0, 8.0), evidence(3, "person", 990, 900, 3.0, 3.0)};
  a = eng.answer(query(idl::KnowledgeTopic::last_seen, 0, "person"), m, kNow);
  CHECK(has(a.text, "il y a 40 s") && has(a.text, "(7,0 ; 8,0) m"));
  m.ev = {evidence(2, "person", 650, 40)};
  a = eng.answer(query(idl::KnowledgeTopic::last_seen, 2), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::uncertain && has(a.text, "confiance restante 65 %"));
  // Jamais vu : on ne le dit que si l'espace a été bien et récemment regardé.
  m.ev.clear();
  m.cov = {900, kNow - 5 * kSec};
  a = eng.answer(query(idl::KnowledgeTopic::last_seen, 0, "ghost"), m, kNow);
  CHECK(a.status == idl::KnowledgeStatus::know && has(a.text, "je n'ai jamais vu"));
  m.cov = {200, kNow};
  CHECK(eng.answer(query(idl::KnowledgeTopic::last_seen, 0, "ghost"), m, kNow).status == idl::KnowledgeStatus::unknown);
  m.cov = {600, kNow};
  CHECK(eng.answer(query(idl::KnowledgeTopic::last_seen, 0, "ghost"), m, kNow).status == idl::KnowledgeStatus::uncertain);
}

// ------------------------------------------------------------------------------------------------ la propriété centrale

ACAI_TEST(never_i_know_without_evidence_and_coverage_over_the_whole_grid) {
  const KnowledgeEngine eng;
  const std::int32_t confs[] = {0, 300, 650, 699, 700, 760, 900, 1000};
  const std::int64_t ages[] = {0, 5, 30, 120, 3600};
  const char* const labels[] = {"person", "chair", "widget"};
  const std::int32_t covs[] = {0, 299, 300, 499, 500, 799, 800, 1000};
  const std::int64_t cov_ages[] = {0, 10, 30, 31, 3600, -1};  // -1 : jamais observée
  const idl::KnowledgeTopic topics[] = {idl::KnowledgeTopic::entity_position, idl::KnowledgeTopic::class_presence, idl::KnowledgeTopic::last_seen};
  std::size_t cases = 0, know = 0, uncertain = 0, unknown = 0;
  for (const idl::KnowledgeTopic topic : topics) {
    for (const int has_ev : {0, 1}) {
      for (const std::int32_t conf : confs) {
        for (const std::int64_t age : ages) {
          for (const char* label : labels) {
            for (const std::int32_t cov : covs) {
              for (const std::int64_t cov_age : cov_ages) {
                FakeMemory m;
                if (has_ev != 0) m.ev = {evidence(5, label, conf, age)};
                m.cov = {cov, cov_age < 0 ? 0 : kNow - cov_age * kSec};
                const auto a = eng.answer(query(topic, topic == idl::KnowledgeTopic::entity_position ? 5 : 0, label), m, kNow);
                ++cases;
                (a.status == idl::KnowledgeStatus::know ? know : a.status == idl::KnowledgeStatus::uncertain ? uncertain : unknown)++;
                // Oracle tiré de la table documentée (l'implémentation n'est utilisée que pour la décroissance, testée plus haut).
                const std::int64_t half_life = eng.half_life_ms(label) * 1'000'000;
                const std::int64_t decayed = has_ev != 0 ? know_detail::decay_permille(conf, age * kSec, half_life) : 0;
                const bool reliable = has_ev != 0 && decayed >= 700;
                const bool recent = cov_age >= 0 && cov_age <= 30 && cov >= 0;
                bool expect_know = false;
                switch (topic) {
                  case idl::KnowledgeTopic::entity_position: expect_know = reliable && cov >= 500; break;
                  case idl::KnowledgeTopic::class_presence: {
                    const bool fresh = has_ev != 0 && age <= 60;  // fenêtre par défaut : 60 s
                    expect_know = (fresh && reliable && cov >= 500) || (has_ev == 0 && cov >= 800 && recent);
                    break;
                  }
                  case idl::KnowledgeTopic::last_seen: expect_know = (has_ev != 0 && conf >= 700) || (has_ev == 0 && cov >= 800 && recent); break;
                }
                CHECK_EQ(a.status == idl::KnowledgeStatus::know, expect_know);
                CHECK(a.confidence_permille >= 0 && a.confidence_permille <= 1000 && a.coverage_permille >= 0 && a.coverage_permille <= 1000);
                if (a.status == idl::KnowledgeStatus::know) {
                  CHECK(has_ev != 0 ? !a.cited_ids.empty() : a.cited_ids.empty());  // « je sais » avec indice cite l'indice ; une absence n'en cite aucun
                }
                if (a.status == idl::KnowledgeStatus::unknown) CHECK(has(a.text, "J'ignore"));
                if (a.status == idl::KnowledgeStatus::uncertain) CHECK(has(a.text, "Incertain"));
                CHECK(!has(a.text, "nan") && !has(a.text, "inf") && !has(a.text, "-1 "));
              }
            }
          }
        }
      }
    }
  }
  CHECK(cases > 30'000);
  CHECK(know > 1000 && uncertain > 1000 && unknown > 100);  // la grille couvre bien les trois réponses
}

ACAI_TEST(metamorphic_more_coverage_or_confidence_never_hurts_and_age_never_helps) {
  const KnowledgeEngine eng;
  const idl::KnowledgeTopic topics[] = {idl::KnowledgeTopic::entity_position, idl::KnowledgeTopic::class_presence, idl::KnowledgeTopic::last_seen};
  platform::SplitMix64 rng(77);
  static const char* const labels[] = {"person", "chair", "widget", "dog"};
  for (int i = 0; i < 4000; ++i) {
    const idl::KnowledgeTopic topic = topics[rng.next_u64() % 3];
    const char* label = labels[rng.next_u64() % 4];
    const bool has_ev = rng.next_u64() % 4 != 0;
    const auto conf = static_cast<std::int32_t>(rng.next_u64() % 1001);
    const auto age = static_cast<std::int64_t>(rng.next_u64() % 200);
    const auto cov = static_cast<std::int32_t>(rng.next_u64() % 1001);
    const auto cov_age = static_cast<std::int64_t>(rng.next_u64() % 25);  // toujours « récent » : on isole l'effet de la couverture
    const auto status = [&](std::int32_t c, std::int32_t cv, std::int64_t a) {
      FakeMemory m;
      if (has_ev) m.ev = {evidence(5, label, c, a)};
      m.cov = {cv, kNow - cov_age * kSec};
      return eng.answer(query(topic, topic == idl::KnowledgeTopic::entity_position ? 5 : 0, label), m, kNow).status;
    };
    const int base = quality(status(conf, cov, age));
    const int more_cov = quality(status(conf, std::min(1000, cov + 1 + static_cast<std::int32_t>(rng.next_u64() % 300)), age));
    CHECK(more_cov >= base);  // regarder davantage ne dégrade jamais la réponse
    if (has_ev && topic != idl::KnowledgeTopic::last_seen) {
      const int more_conf = quality(status(std::min(1000, conf + 1 + static_cast<std::int32_t>(rng.next_u64() % 300)), cov, age));
      CHECK(more_conf >= base);
    }
    if (has_ev && topic == idl::KnowledgeTopic::last_seen) {
      CHECK(quality(status(std::min(1000, conf + 50), cov, age)) >= base);
    }
    if (has_ev && topic != idl::KnowledgeTopic::last_seen) {
      const int older = quality(status(conf, cov, age + 1 + static_cast<std::int64_t>(rng.next_u64() % 400)));
      CHECK(older <= base);  // un indice plus vieux n'améliore jamais la réponse
    }
  }
}

ACAI_TEST(answers_are_pure_order_independent_and_bounded) {
  const KnowledgeEngine eng;
  platform::SplitMix64 rng(5);
  FakeMemory m;
  for (std::uint64_t id = 1; id <= 12; ++id) m.ev.push_back(evidence(id, "person", static_cast<std::int32_t>(500 + rng.next_u64() % 450), static_cast<std::int64_t>(rng.next_u64() % 50), static_cast<double>(id), 1.0));
  m.ev.push_back(evidence(13, "person", 900, 5));  // deux indices à égalité parfaite : l'identifiant tranche
  m.ev.push_back(evidence(14, "person", 900, 5));
  m.cov = {900, kNow - kSec};
  for (const idl::KnowledgeTopic t : {idl::KnowledgeTopic::class_presence, idl::KnowledgeTopic::last_seen}) {
    const auto q = query(t, 0, "person");
    const auto ref = eng.answer(q, m, kNow);
    CHECK(eng.answer(q, m, kNow) == ref);  // pur
    CHECK(ref.cited_ids.size() <= eng.config().max_cited);
    for (int k = 0; k < 50; ++k) {  // l'ordre dans lequel la mémoire livre ses indices ne change rien
      FakeMemory shuffled = m;
      for (std::size_t i = shuffled.ev.size(); i > 1; --i) std::swap(shuffled.ev[i - 1], shuffled.ev[rng.next_u64() % i]);
      CHECK(eng.answer(q, shuffled, kNow) == ref);
    }
  }
  // Une mémoire défaillante qui renvoie des milliers d'indices : tronquée, réponse bornée.
  FakeMemory flood;
  for (std::uint64_t id = 1; id <= 5000; ++id) flood.ev.push_back(evidence(id, "chair", 900, 1));
  flood.cov = {900, kNow};
  const auto a = eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "chair"), flood, kNow);
  CHECK(a.cited_ids.size() <= 8 && a.text.size() < 600);
  CHECK(has(a.text, "256 entités"));  // 256 indices pris en compte, pas 5000
}

ACAI_TEST(hostile_evidence_values_never_leak_into_the_text_or_break_the_answer) {
  const KnowledgeEngine eng;
  const double nan = std::nan(""), inf = std::numeric_limits<double>::infinity();
  FakeMemory m;
  m.cov = {900, kNow};
  for (const auto& pos : {std::array<double, 2>{nan, 1.0}, {inf, 1.0}, {1.0, -inf}, {1e300, 1.0}, {-5.55, 1e7}}) {
    Evidence e = evidence(1, "chair", 900, 1);
    e.position = {pos[0], pos[1], 0.0};
    m.ev = {e};
    for (const idl::KnowledgeTopic t : {idl::KnowledgeTopic::entity_position, idl::KnowledgeTopic::class_presence, idl::KnowledgeTopic::last_seen}) {
      const auto a = eng.answer(query(t, 1, "chair"), m, kNow);
      CHECK(!has(a.text, "nan") && !has(a.text, "inf") && !has(a.text, "e+") && !has(a.text, "E+"));
      CHECK(has(a.text, "?") || pos[0] == -5.55);  // une position illisible s'écrit « ? »
    }
  }
  Evidence odd = evidence(2, "chair", 5000, 1);  // confiance hors plage : ramenée à [0, 1000]
  odd.last_seen_ns = kNow + 100 * kSec;           // indice « du futur » : âge nul, pas négatif
  m.ev = {odd};
  auto a = eng.answer(query(idl::KnowledgeTopic::entity_position, 2, "chair"), m, kNow);
  CHECK(a.confidence_permille == 1000 && a.status == idl::KnowledgeStatus::know && has(a.text, "il y a 0 s"));
  odd.confidence_permille = -300;
  m.ev = {odd};
  a = eng.answer(query(idl::KnowledgeTopic::entity_position, 2, "chair"), m, kNow);
  CHECK(a.confidence_permille == 0 && a.status != idl::KnowledgeStatus::know);
  m.cov = {5000, kNow};  // couverture hors plage : ramenée
  CHECK(eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "x"), m, kNow).coverage_permille <= 1000);
  m.cov = {-70, kNow};
  CHECK(eng.answer(query(idl::KnowledgeTopic::class_presence, 0, "x"), m, kNow).coverage_permille == 0);
}

ACAI_TEST(knowledge_config_validation_rejects_incoherent_thresholds) {
  CHECK(validate(KnowledgeConfig{}).empty());
  const auto bad = [](auto mutate) {
    KnowledgeConfig c;
    mutate(c);
    return !validate(c).empty();
  };
  CHECK(bad([](KnowledgeConfig& c) { c.know_confidence_permille = 1001; }));
  CHECK(bad([](KnowledgeConfig& c) { c.know_coverage_permille = -1; }));
  CHECK(bad([](KnowledgeConfig& c) { c.unknown_coverage_permille = 600; }));   // « j'ignore » au-dessus de « je sais »
  CHECK(bad([](KnowledgeConfig& c) { c.absence_coverage_permille = 400; }));   // affirmer une absence avec moins de couverture que « je sais »
  CHECK(bad([](KnowledgeConfig& c) { c.absence_max_age_ms = 0; }));
  CHECK(bad([](KnowledgeConfig& c) { c.default_window_ms = 0; }));
  CHECK(bad([](KnowledgeConfig& c) { c.max_window_ms = 10; }));
  CHECK(bad([](KnowledgeConfig& c) { c.half_life_mobile_ms = 0; }));
  CHECK(bad([](KnowledgeConfig& c) { c.half_life_static_ms = 2'000'000'000; }));
  CHECK(bad([](KnowledgeConfig& c) { c.max_radius_m = std::nanf(""); }));
  CHECK(bad([](KnowledgeConfig& c) { c.probe_radius_m = 0.0F; }));
  CHECK(bad([](KnowledgeConfig& c) { c.max_evidence = 0; }));
}

// ------------------------------------------------------------------------------------------------ service de bus et doubles de P1

namespace {
struct KnowRig {
  platform::SimClock clock;
  platform::InMemoryBus bus;
  sim::Probe probe{bus};
  sim::StandInEpisodicMemory mem;
  KnowledgeService svc;
  Out<idl::Observation> cam{bus, clock, "perception/camera", et::kObservations};
  KnowRig() : mem(bus, clock), svc(bus, clock, mem) { clock.advance_ns(100 * kSec); }
  void see(std::uint64_t track, const char* label, double x, double y, float quality = 0.9F) {
    idl::Observation o;
    o.track_id = track;
    o.class_probs = {{label, 0.95F}};
    o.pose.position_m = {x, y, 0.0};
    o.quality = quality;
    cam.send(o, clock.now_ns(), {}, 0, idl::Provenance::observed);
  }
  std::optional<idl::KnowledgeAnswer> ask(const idl::KnowledgeQuery& q) { return p3test::ask<idl::KnowledgeAnswer>(bus, pt::kAskService, q, clock.now_ns()); }
};
}  // namespace

ACAI_TEST(service_answers_from_the_memory_and_publishes_every_answer) {
  KnowRig r;
  r.see(5, "person", 3.0, 2.0);
  r.mem.mark_seen(3.0, 2.0, 4.0, r.clock.now_ns());  // le robot a regardé autour
  r.clock.advance_ns(5 * kSec);
  const auto a = r.ask(query(idl::KnowledgeTopic::entity_position, 5, "person"));
  CHECK(a.has_value());
  if (a) {
    CHECK(a->status == idl::KnowledgeStatus::know && has(a->text, "Je sais") && has(a->text, "(3,0 ; 2,0) m") && has(a->text, "5 s"));
    CHECK_EQ(a->query_id, std::uint64_t{77});
    CHECK(a->cited_ids.size() == 1);
  }
  const auto published = r.probe.all<idl::KnowledgeAnswer>(pt::kAskAnswers);  // les appels de service ne sont pas enregistrés : la publication, si
  CHECK_EQ(published.size(), std::size_t{1});
  for (const auto& it : r.probe.items()) {
    if (it.topic != pt::kAskAnswers) continue;
    CHECK(it.msg->env.source == pt::kSrcKnowledge && it.msg->env.provenance == idl::Provenance::inferred);
    CHECK(!it.msg->env.cause_ids.empty());  // la question dont elle est issue
  }
  // Deux minutes plus tard, la personne a pu partir : plus « je sais », et l'on dit pourquoi.
  r.clock.advance_ns(120 * kSec);
  const auto later = r.ask(query(idl::KnowledgeTopic::entity_position, 5, "person"));
  CHECK(later.has_value() && later->status == idl::KnowledgeStatus::uncertain && has(later->text, "confiance restante"));
  CHECK_EQ(r.svc.answered(), std::uint64_t{2});
  CHECK_EQ(r.svc.count(idl::KnowledgeStatus::know), std::uint64_t{1});
  CHECK_EQ(r.svc.count(idl::KnowledgeStatus::uncertain), std::uint64_t{1});
}

ACAI_TEST(service_survives_garbage_and_answers_i_dont_know) {
  KnowRig r;
  auto junk = std::make_shared<platform::Message>();
  junk->env.schema = idl::schema_id_of<idl::KnowledgeQuery>();
  junk->env.source = "tools/ask";
  junk->env.msg_id = 9;
  junk->payload = {1, 2, 3, 4};
  const auto reply = r.bus.request(pt::kAskService, junk, std::chrono::milliseconds(100));
  CHECK(reply.has_value() && *reply != nullptr);
  if (reply && *reply) {
    const auto a = executive::decode<idl::KnowledgeAnswer>(**reply);
    CHECK(a.has_value() && a->status == idl::KnowledgeStatus::unknown && has(a->text, "illisible"));
  }
  CHECK_EQ(r.svc.unreadable(), std::uint64_t{1});
  // Une question démesurée est assainie, pas subie.
  idl::KnowledgeQuery q = query(idl::KnowledgeTopic::class_presence, 0, "chair", 2'000'000'000);
  q.label = std::string(100'000, 'q');
  q.region = idl::PlanarPose{std::nan(""), 0.0, 0.0};
  q.radius_m = std::numeric_limits<float>::infinity();
  const auto a = r.ask(q);
  CHECK(a.has_value() && a->text.size() < 400);
}

ACAI_TEST(service_is_thread_safe_and_counts_every_question) {
  KnowRig r;
  r.see(5, "chair", 3.0, 2.0);
  r.mem.mark_seen(3.0, 2.0, 4.0, r.clock.now_ns());
  std::vector<std::thread> threads;
  std::atomic<int> ok{0};
  for (int t = 0; t < 4; ++t) {
    threads.emplace_back([&] {
      for (int i = 0; i < 150; ++i) {
        const auto a = p3test::ask<idl::KnowledgeAnswer>(r.bus, pt::kAskService, query(idl::KnowledgeTopic::entity_position, 5, "chair"), r.clock.now_ns());
        if (a && a->status == idl::KnowledgeStatus::know) ok.fetch_add(1);
      }
    });
  }
  for (auto& t : threads) t.join();
  CHECK_EQ(ok.load(), 600);
  CHECK_EQ(r.svc.answered(), std::uint64_t{600});
}

ACAI_TEST(an_object_invented_by_simulation_is_never_known_by_the_memory) {
  KnowRig r;
  r.see(1, "chair", 3.0, 0.5);
  r.mem.mark_seen(1.0, 0.0, 6.0, r.clock.now_ns());  // le robot a bien regardé la pièce
  // Une simulation « invente » un objet « ghost » : le scénario circule, mais la mémoire (qui passe la barrière) ne l'a jamais vu.
  Out<idl::ImaginedScenario> imagination{r.bus, r.clock, "imagination/scenarios", pt::kSimScenarios};
  idl::ImaginedScenario s;
  s.scenario_id = 1;
  s.provenance = idl::Provenance::imagined;
  s.hypotheses.push_back({1, idl::HypothesisOrigin::invented, "objet inventé", 100});
  idl::ImaginedEntity e;
  e.virtual_id = simulation::kVirtualIdBit | 1;
  e.label = "ghost";
  e.position_m = {1.0, 0.0, 0.0};
  s.entities.push_back(e);
  imagination.send(s, r.clock.now_ns(), {}, 0, idl::Provenance::imagined);
  idl::KnowledgeQuery q = query(idl::KnowledgeTopic::class_presence, 0, "ghost");
  q.region = idl::PlanarPose{1.0, 0.0, 0.0};
  q.radius_m = 2.0F;
  const auto a = r.ask(q);
  CHECK(a.has_value());
  if (a) {
    CHECK(has(a->text, "Non : aucune entité") || a->status != idl::KnowledgeStatus::know);  // jamais « Oui, un ghost est là »
    CHECK(!has(a->text, "Oui") && a->cited_ids.empty());
  }
  const auto pos = r.ask(query(idl::KnowledgeTopic::entity_position, simulation::kVirtualIdBit | 1, "ghost"));
  CHECK(pos.has_value() && pos->status != idl::KnowledgeStatus::know && pos->cited_ids.empty());
  const auto seen = r.ask(query(idl::KnowledgeTopic::last_seen, 0, "ghost"));
  CHECK(seen.has_value() && !has(seen->text, "dernière observation il y a"));
}
