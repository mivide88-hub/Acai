// Trigonométrie déterministe (ADR-0011) : précision contre la libm (le seul usage de la libm dans le dépôt est ici, pour VÉRIFIER), domaine,
// symétries, conversion en milliradians, et empreinte binaire figée des résultats (la même sur toute plateforme IEEE 754 sans FMA fusionné).
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <set>
#include <string>
#include <vector>

#include "../testing.hpp"
#include "acai/platform/detmath.hpp"
#include "acai/platform/prng.hpp"

using namespace acai;
namespace dm = acai::platform::detmath;

namespace {
double unit(platform::SplitMix64& r) { return static_cast<double>(r.next_u64() >> 11) / 9007199254740992.0; }  // [0, 1)
std::uint64_t bits(double v) {
  std::uint64_t u = 0;
  std::memcpy(&u, &v, sizeof u);
  return u;
}
}  // namespace

ACAI_TEST(detmath_sin_cos_match_libm_to_1e12_on_the_working_domain) {
  platform::SplitMix64 rng(123);
  double worst_sin = 0.0, worst_cos = 0.0;
  for (int i = 0; i < 200'000; ++i) {
    const double x = (unit(rng) * 2.0 - 1.0) * 50.0;
    worst_sin = std::max(worst_sin, std::fabs(dm::det_sin(x) - std::sin(x)));
    worst_cos = std::max(worst_cos, std::fabs(dm::det_cos(x) - std::cos(x)));
  }
  CHECK(worst_sin < 1e-12);
  CHECK(worst_cos < 1e-12);
  // Points remarquables, sans erreur visible.
  for (const double x : {0.0, dm::kHalfPi, dm::kPi, -dm::kHalfPi, -dm::kPi, dm::kTwoPi, 3.0 * dm::kHalfPi}) {
    CHECK(std::fabs(dm::det_sin(x) - std::sin(x)) < 1e-12);
    CHECK(std::fabs(dm::det_cos(x) - std::cos(x)) < 1e-12);
  }
}

ACAI_TEST(detmath_large_arguments_stay_accurate_and_out_of_domain_is_zero) {
  platform::SplitMix64 rng(9);
  double worst = 0.0;
  for (int i = 0; i < 50'000; ++i) {
    const double x = (unit(rng) * 2.0 - 1.0) * 9990.0;
    worst = std::max({worst, std::fabs(dm::det_sin(x) - std::sin(x)), std::fabs(dm::det_cos(x) - std::cos(x))});
  }
  CHECK(worst < 1e-10);  // la réduction d'argument perd un peu de précision loin de zéro
  for (const double x : {1e5, -1e5, 1e300, std::numeric_limits<double>::infinity(), -std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
    CHECK_EQ(dm::det_sin(x), 0.0);
    CHECK_EQ(dm::reduce_angle(x), 0.0);
  }
}

ACAI_TEST(detmath_symmetries_and_pythagoras_hold) {
  platform::SplitMix64 rng(77);
  for (int i = 0; i < 20'000; ++i) {
    const double x = (unit(rng) * 2.0 - 1.0) * 30.0;
    CHECK(std::fabs(dm::det_sin(-x) + dm::det_sin(x)) < 1e-13);
    CHECK(std::fabs(dm::det_cos(-x) - dm::det_cos(x)) < 1e-13);
    const double s = dm::det_sin(x), c = dm::det_cos(x);
    CHECK(std::fabs(s * s + c * c - 1.0) < 1e-12);
    CHECK(std::fabs(dm::det_sin(x + dm::kTwoPi) - s) < 1e-12);
    const double r = dm::reduce_angle(x);
    CHECK(r >= -dm::kPi && r <= dm::kPi);
  }
}

ACAI_TEST(detmath_atan2_matches_libm_in_all_quadrants_and_on_the_axes) {
  platform::SplitMix64 rng(5);
  double worst = 0.0;
  for (int i = 0; i < 200'000; ++i) {
    const double y = (unit(rng) * 2.0 - 1.0) * 100.0, x = (unit(rng) * 2.0 - 1.0) * 100.0;
    if (x == 0.0 && y == 0.0) continue;
    worst = std::max(worst, std::fabs(dm::det_atan2(y, x) - std::atan2(y, x)));
  }
  CHECK(worst < 1e-12);
  for (const double v : {1.0, 1e-9, 1e9, 3.5}) {  // axes
    CHECK(std::fabs(dm::det_atan2(0.0, v) - 0.0) < 1e-15);
    CHECK(std::fabs(dm::det_atan2(v, 0.0) - dm::kHalfPi) < 1e-12);
    CHECK(std::fabs(dm::det_atan2(-v, 0.0) + dm::kHalfPi) < 1e-12);
    CHECK(std::fabs(dm::det_atan2(0.0, -v) - dm::kPi) < 1e-12);
  }
  // Valeurs dégénérées : 0, jamais NaN.
  const double inf = std::numeric_limits<double>::infinity(), nan = std::numeric_limits<double>::quiet_NaN();
  CHECK_EQ(dm::det_atan2(0.0, 0.0), 0.0);
  CHECK_EQ(dm::det_atan2(inf, 1.0), 0.0);
  CHECK_EQ(dm::det_atan2(1.0, -inf), 0.0);
  CHECK_EQ(dm::det_atan2(nan, 1.0), 0.0);
  CHECK_EQ(dm::det_atan2(1.0, nan), 0.0);
  CHECK_EQ(dm::det_atan2(1e301, 1e301), 0.0);
  // Très petits et très grands rapports.
  CHECK(std::fabs(dm::det_atan2(1e-300, 1.0) - 1e-300) < 1e-15);
  CHECK(std::fabs(dm::det_atan2(1.0, 1e-300) - dm::kHalfPi) < 1e-12);
}

ACAI_TEST(detmath_to_mrad_rounds_saturates_and_never_returns_garbage) {
  CHECK_EQ(dm::to_mrad(0.0), 0);
  CHECK_EQ(dm::to_mrad(1.0), 1000);
  CHECK_EQ(dm::to_mrad(-1.0), -1000);
  CHECK_EQ(dm::to_mrad(0.0004), 0);
  CHECK_EQ(dm::to_mrad(0.0006), 1);
  CHECK_EQ(dm::to_mrad(-0.0006), -1);
  CHECK_EQ(dm::to_mrad(dm::kPi), 3142);
  CHECK_EQ(dm::to_mrad(-dm::kPi), -3142);
  CHECK_EQ(dm::to_mrad(1.9e6), 1'900'000'000);
  CHECK_EQ(dm::to_mrad(2.1e6), 0);  // hors domaine : 0 (jamais de dépassement d'entier)
  CHECK_EQ(dm::to_mrad(std::numeric_limits<double>::infinity()), 0);
  CHECK_EQ(dm::to_mrad(std::numeric_limits<double>::quiet_NaN()), 0);
}

// Empreinte binaire : tout changement de formule, d'ordre d'opérations ou de drapeau de compilation (FMA) qui altère un seul bit d'un seul
// résultat fait échouer ce test. La valeur a été figée sur GCC 13 / x86-64 ; la même valeur est attendue sur clang, arm64 et macOS.
ACAI_TEST(detmath_results_are_bit_identical_to_the_frozen_digest) {
  platform::SplitMix64 rng(20260101);
  std::uint64_t h = 1469598103934665603ULL;
  const auto mix = [&h](double v) { h = (h ^ bits(v)) * 1099511628211ULL; };
  for (int i = 0; i < 20'000; ++i) {
    const double x = (unit(rng) * 2.0 - 1.0) * 40.0, y = (unit(rng) * 2.0 - 1.0) * 10.0;
    mix(dm::det_sin(x));
    mix(dm::det_cos(x));
    mix(dm::det_atan2(y, x));
    mix(static_cast<double>(dm::to_mrad(x)));
  }
  constexpr std::uint64_t kFrozen = 0xD34A792C86965FF7ULL;
  if (h != kFrozen) std::fprintf(stderr, "  empreinte detmath = 0x%016llXULL\n", static_cast<unsigned long long>(h));
  CHECK_EQ(h, kFrozen);
}

// ---------------------------------------------------------------------------------------------------------------------------------------
// ADR-0011 : aucune fonction transcendante de la libm dans le code qui produit une valeur publiée, journalisée ou comparée. Un balayage des sources
// (en-têtes de tous les modules, plateforme, monde simulé et scénarios) échoue dès qu'une telle fonction y est APPELÉE ; la libm reste permise ici,
// dans les tests, pour vérifier.
namespace {

// Ne garde que le code : retire commentaires, littéraux de chaîne et de caractère (ce qu'ils disent n'est pas un appel). Une apostrophe précédée d'un
// chiffre ou d'une lettre est un séparateur de chiffres (1'000'000), pas un littéral de caractère.
std::string code_only(const std::string& src) {
  std::string out;
  out.reserve(src.size());
  enum class St { code, line, block, str, chr } st = St::code;
  for (std::size_t i = 0; i < src.size(); ++i) {
    const char c = src[i];
    const char n = i + 1 < src.size() ? src[i + 1] : '\0';
    switch (st) {
      case St::code:
        if (c == '/' && n == '/') {
          st = St::line;
          ++i;
        } else if (c == '/' && n == '*') {
          st = St::block;
          ++i;
          out += ' ';
        } else if (c == '"' && i > 0 && src[i - 1] == 'R') {
          // littéral brut R"delim( ... )delim" : tout ce qui est entre les marques est du texte
          const std::size_t open = src.find('(', i);
          if (open == std::string::npos) {
            i = src.size();
          } else {
            const std::string close = ")" + src.substr(i + 1, open - i - 1) + "\"";
            const std::size_t end = src.find(close, open);
            i = end == std::string::npos ? src.size() : end + close.size() - 1;
            out += "\"\"";
          }
        } else if (c == '"') {
          st = St::str;
          out += '"';
        } else if (c == '\'' && !(i > 0 && (std::isalnum(static_cast<unsigned char>(src[i - 1])) != 0 || src[i - 1] == '_'))) {
          st = St::chr;
          out += '\'';
        } else {
          out += c;
        }
        break;
      case St::line:
        if (c == '\n') {
          st = St::code;
          out += '\n';
        }
        break;
      case St::block:
        if (c == '*' && n == '/') {
          st = St::code;
          ++i;
        } else if (c == '\n') {
          out += '\n';
        }
        break;
      case St::str:
      case St::chr:
        if (c == '\\') {
          ++i;
        } else if ((st == St::str && c == '"') || (st == St::chr && c == '\'')) {
          out += c;
          st = St::code;
        }
        break;
    }
  }
  return out;
}

// Les appels de fonctions transcendantes : qualifiés (std::sin, ::exp) ou non ; un appel de MEMBRE (x.log(), p->exp()) n'en est pas un, et « log » nu
// n'est retenu que qualifié (un journal s'appelle souvent log()).
std::vector<std::string> transcendental_calls(const std::string& source) {
  static const std::set<std::string> kBanned = {"sin",  "cos",  "tan",   "asin",  "acos",  "atan",  "atan2", "sinh",  "cosh",  "tanh",
                                                "exp",  "exp2", "expm1", "log",   "log2",  "log10", "log1p", "pow",   "hypot", "cbrt"};
  const std::string c = code_only(source);
  std::vector<std::string> found;
  std::size_t i = 0;
  while (i < c.size()) {
    if (std::isalpha(static_cast<unsigned char>(c[i])) == 0 && c[i] != '_') {
      ++i;
      continue;
    }
    std::size_t j = i;
    while (j < c.size() && (std::isalnum(static_cast<unsigned char>(c[j])) != 0 || c[j] == '_')) ++j;
    const std::string name = c.substr(i, j - i);
    std::size_t k = j;
    while (k < c.size() && (c[k] == ' ' || c[k] == '\t')) ++k;
    if (kBanned.count(name) != 0 && k < c.size() && c[k] == '(') {
      std::size_t b = i;
      while (b > 0 && (c[b - 1] == ' ' || c[b - 1] == '\t')) --b;
      const bool qualified = b >= 2 && c[b - 1] == ':' && c[b - 2] == ':';
      const bool member = b >= 1 && (c[b - 1] == '.' || (b >= 2 && c[b - 1] == '>' && c[b - 2] == '-'));
      if (!member && (qualified || name != "log")) {
        std::size_t line = 1;
        for (std::size_t q = 0; q < i; ++q) line += c[q] == '\n' ? 1U : 0U;
        found.push_back(name + " (ligne " + std::to_string(line) + ")");
      }
    }
    i = j;
  }
  return found;
}

}  // namespace

ACAI_TEST(the_call_scanner_finds_transcendentals_and_ignores_comments_strings_members_and_digit_separators) {
  CHECK_EQ(transcendental_calls("double a = std::sin(x);").size(), 1U);
  CHECK_EQ(transcendental_calls("double a = ::exp(x) + atan2(y, x);").size(), 2U);
  CHECK_EQ(transcendental_calls("const long n = 1'000'000; double a = n + std::pow(x, 2.0);").size(), 1U);  // le séparateur ne masque pas l'appel
  CHECK_EQ(transcendental_calls("// std::sin(x) dans un commentaire\n/* std::exp(x) */ double a = 0;").size(), 0U);
  CHECK_EQ(transcendental_calls("const char* s = \"std::cos(x)\"; char q = '\\''; double a = 0;").size(), 0U);
  CHECK_EQ(transcendental_calls("double a = det_sin(x) + platform::detmath::det_atan2(y, x) + std::sqrt(x) + std::fabs(x);").size(), 0U);
  CHECK_EQ(transcendental_calls("w.log(); p->exp(); LogWriter log(path); auto& l = log();").size(), 0U);
  CHECK_EQ(transcendental_calls("double a = std::log(x);").size(), 1U);
  CHECK_EQ(transcendental_calls("const char* t = R\"BT(un \"texte\" avec std::sin(x) et \" isolé)BT\"; double a = std::cos(x);").size(), 1U);  // texte brut ignoré
}

ACAI_TEST(no_published_value_comes_from_a_libm_transcendental) {
#ifdef ACAI_SOURCE_DIR
  namespace fs = std::filesystem;
  const fs::path root = ACAI_SOURCE_DIR;
  std::size_t files = 0;
  std::vector<std::string> offenders;
  for (const char* dir : {"cognition", "world", "perception", "memory", "executive/include", "platform/include", "sim/include"}) {
    std::error_code ec;
    for (fs::recursive_directory_iterator it(root / dir, ec), end; !ec && it != end; it.increment(ec)) {
      if (!it->is_regular_file() || it->path().extension() != ".hpp") continue;
      std::ifstream in(it->path());
      const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
      ++files;
      for (const std::string& call : transcendental_calls(text)) offenders.push_back(it->path().filename().string() + " : " + call);
    }
  }
  CHECK(files >= 40);  // le balayage a bien lu les sources (un mauvais chemin ne doit pas réussir en silence)
  for (const std::string& o : offenders) std::fprintf(stderr, "  appel de la libm : %s\n", o.c_str());
  CHECK(offenders.empty());
#else
  CHECK(false);  // ACAI_SOURCE_DIR non défini : le balayage ne peut pas lire les sources (le définir à la racine du dépôt)
#endif
}
