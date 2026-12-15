// Arbres de comportement (EXE-02) : syntaxe, validation « tout ou rien », exécution réactive, annulation, délais, fuzzing du parseur.
#include <string>
#include <vector>

#include "../testing.hpp"
#include "acai/executive/bt.hpp"
#include "acai/platform/prng.hpp"

using namespace acai;
using namespace acai::executive;

namespace {

struct Probe {
  bool a = true;
  bool b = true;
  int starts = 0;
  int ticks = 0;
  int cancels = 0;
  int other_starts = 0;
  bt::Status result = bt::Status::running;
};

bt::Behaviors make(Probe& p) {
  bt::Behaviors b;
  b.conditions["a"] = [&p](bt::Ctx&) { return p.a; };
  b.conditions["b"] = [&p](bt::Ctx&) { return p.b; };
  b.actions["x"] = {[&p](bt::Ctx&) { ++p.starts; return p.result; }, [&p](bt::Ctx&) { ++p.ticks; return p.result; }, [&p](bt::Ctx&) { ++p.cancels; }};
  b.actions["y"] = {[&p](bt::Ctx&) { ++p.other_starts; return bt::Status::success; }, [](bt::Ctx&) { return bt::Status::success; }, [](bt::Ctx&) {}};
  return b;
}

std::vector<std::string> load(bt::Library& lib, const std::string& text, const bt::Behaviors& b) { return lib.load(text, b); }

}  // namespace

ACAI_TEST(bt_valid_definition_loads) {
  Probe p;
  const bt::Behaviors b = make(p);
  bt::Library lib;
  const auto errs = load(lib, "; commentaire\n(tree t1 (sequence (cond a) (action x :timeout 500 :pre b)))\n(tree t2 (invert (cond a)))", b);
  CHECK(errs.empty());
  CHECK_EQ(lib.size(), std::size_t{2});
  CHECK(lib.tree("t1") != nullptr);
  CHECK(lib.tree("nope") == nullptr);
}

ACAI_TEST(bt_invalid_definitions_are_rejected_and_nothing_is_loaded) {
  Probe p;
  const bt::Behaviors b = make(p);
  bt::Library lib;
  CHECK(load(lib, "(tree ok (cond a))", b).empty());
  std::string deep = "(tree d ";
  for (int i = 0; i < 20; ++i) deep += "(sequence ";
  deep += "(cond a)";
  for (int i = 0; i < 20; ++i) deep += ")";
  deep += ")";
  std::string wide = "(tree w (sequence";
  for (int i = 0; i < 140; ++i) wide += " (cond a)";
  wide += "))";
  const std::vector<std::string> bad = {
      "(tree t (cond inconnue))",                          // condition inconnue
      "(tree t (action inconnue))",                        // action inconnue
      "(tree t (frobnicate))",                             // nœud inconnu
      "(tree t (sequence))",                               // composite vide
      "(tree t (cond a)",                                  // parenthèse manquante
      "(tree t (cond a)))",                                // parenthèse en trop
      "(tree t (action x :timeout 0))",                    // délai nul
      "(tree t (action x :timeout -5))",                   // délai négatif
      "(tree t (action x :timeout abc))",                  // délai non numérique
      "(tree t (timeout 99999999 (cond a)))",              // délai hors bornes
      "(tree t (action x :option 3))",                     // option inconnue
      "(tree t (cond a)) (tree t (cond b))",               // doublon
      "(tree t (cond a)) ;; ok\n (tree u (cond zzz))",     // une seule erreur suffit à tout refuser
      "(tree t (cond a$))",                                // caractère interdit
      deep,                                                // trop profond
      wide,                                                // trop de nœuds
      "",                                                  // vide
      "(tree)",
  };
  for (const std::string& text : bad) {
    const auto errs = load(lib, text, b);
    if (errs.empty()) std::fprintf(stderr, "  accepté à tort : %s\n", text.substr(0, 40).c_str());
    CHECK(!errs.empty());
    CHECK(lib.tree("ok") != nullptr);  // l'ancienne bibliothèque est intacte : chargement tout ou rien
    CHECK(lib.tree("t") == nullptr);
  }
  CHECK(!load(lib, std::string(40 * 1024, ' '), b).empty());  // source trop longue
}

ACAI_TEST(bt_sequence_and_fallback_semantics) {
  Probe p;
  const bt::Behaviors b = make(p);
  bt::Library lib;
  CHECK(load(lib, "(tree s (sequence (cond a) (cond b) (action y))) (tree f (fallback (cond a) (cond b) (action y)))", b).empty());
  bt::Ctx ctx{0};
  bt::Instance s(*lib.tree("s"), b);
  bt::Instance f(*lib.tree("f"), b);
  CHECK(s.tick(ctx) == bt::Status::success);
  p.b = false;
  CHECK(s.tick(ctx) == bt::Status::failure);  // la séquence échoue au premier échec
  CHECK(p.other_starts == 1);                 // et n'a pas lancé y la seconde fois
  p.a = false;
  CHECK(f.tick(ctx) == bt::Status::success);  // le repli finit par y
  CHECK(p.other_starts == 2);
  p.a = true;
  const int before = p.other_starts;
  CHECK(f.tick(ctx) == bt::Status::success);  // le repli s'arrête à la première réussite : y n'est pas lancé
  CHECK(p.other_starts == before);
}

ACAI_TEST(bt_lost_precondition_cancels_the_running_action) {
  Probe p;
  const bt::Behaviors b = make(p);
  bt::Library lib;
  CHECK(load(lib, "(tree t (sequence (cond a) (action x)))", b).empty());
  bt::Instance t(*lib.tree("t"), b);
  bt::Ctx ctx{0};
  CHECK(t.tick(ctx) == bt::Status::running);
  CHECK(t.tick(ctx) == bt::Status::running);
  CHECK_EQ(p.starts, 1);
  CHECK_EQ(p.ticks, 1);
  p.a = false;  // précondition perdue : annulation, une seule fois
  CHECK(t.tick(ctx) == bt::Status::failure);
  CHECK_EQ(p.cancels, 1);
  CHECK(t.tick(ctx) == bt::Status::failure);
  CHECK_EQ(p.cancels, 1);
  p.a = true;  // retour de la précondition : l'action redémarre proprement
  CHECK(t.tick(ctx) == bt::Status::running);
  CHECK_EQ(p.starts, 2);
}

ACAI_TEST(bt_timeout_cancels_and_fails) {
  Probe p;
  const bt::Behaviors b = make(p);
  bt::Library lib;
  CHECK(load(lib, "(tree t (action x :timeout 500))", b).empty());
  bt::Instance t(*lib.tree("t"), b);
  bt::Status st = bt::Status::running;
  TimeNs now = 1'000'000'000;
  for (int i = 0; i < 5; ++i, now += 100 * kMs) {  // 0, 100, ..., 400 ms
    bt::Ctx ctx{now};
    st = t.tick(ctx);
    CHECK(st == bt::Status::running);
  }
  bt::Ctx late{now};  // 500 ms écoulées
  CHECK(t.tick(late) == bt::Status::failure);
  CHECK_EQ(p.cancels, 1);
  CHECK(!t.running());
}

ACAI_TEST(bt_halt_cancels_everything_running) {
  Probe p;
  const bt::Behaviors b = make(p);
  bt::Library lib;
  CHECK(load(lib, "(tree t (fallback (sequence (cond b) (action x)) (action y)))", b).empty());
  bt::Instance t(*lib.tree("t"), b);
  bt::Ctx ctx{0};
  CHECK(t.tick(ctx) == bt::Status::running);
  CHECK(t.running());
  t.halt(ctx);
  CHECK_EQ(p.cancels, 1);
  CHECK(!t.running());
  t.halt(ctx);
  CHECK_EQ(p.cancels, 1);  // pas de double annulation
}

ACAI_TEST(bt_invert_and_unknown_behavior_cannot_be_instantiated) {
  Probe p;
  bt::Behaviors b = make(p);
  bt::Library lib;
  CHECK(load(lib, "(tree t (invert (cond a)))", b).empty());
  bt::Instance t(*lib.tree("t"), b);
  bt::Ctx ctx{0};
  CHECK(t.tick(ctx) == bt::Status::failure);
  p.a = false;
  CHECK(t.tick(ctx) == bt::Status::success);
  bt::Behaviors empty;  // un arbre validé contre d'autres comportements ne s'instancie pas
  bool threw = false;
  try {
    bt::Instance bad(*lib.tree("t"), empty);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw);
}

ACAI_TEST(bt_parser_never_crashes_on_garbage) {
  Probe p;
  const bt::Behaviors b = make(p);
  platform::SplitMix64 rng(0xB7E);
  const std::string valid = "(tree t (fallback (sequence (cond a) (action x :timeout 300 :pre b)) (action y)))";
  const std::string alphabet = "()  \n;:-_abxyt0123456789treeqncodisfalbckwmu";
  int accepted = 0;
  for (int i = 0; i < 6000; ++i) {
    std::string s = valid;
    const int mutations = static_cast<int>(rng.range(1, 6));
    for (int m = 0; m < mutations && !s.empty(); ++m) {
      const auto pos = static_cast<std::size_t>(rng.range(0, static_cast<std::int64_t>(s.size()) - 1));
      const char c = alphabet[static_cast<std::size_t>(rng.range(0, static_cast<std::int64_t>(alphabet.size()) - 1))];
      switch (rng.range(0, 2)) {
        case 0: s[pos] = c; break;
        case 1: s.insert(pos, 1, c); break;
        default: s.erase(pos, 1); break;
      }
    }
    if (i % 5 == 0) {  // aléatoire pur
      s.clear();
      const auto n = static_cast<int>(rng.range(0, 80));
      for (int k = 0; k < n; ++k) s.push_back(alphabet[static_cast<std::size_t>(rng.range(0, static_cast<std::int64_t>(alphabet.size()) - 1))]);
    }
    bt::Library lib;
    const auto errs = lib.load(s, b);
    if (errs.empty()) {  // ce qui est accepté doit pouvoir s'exécuter sans plantage
      ++accepted;
      CHECK(lib.size() >= 1);
      bt::Ctx ctx{0};
      for (const char* name : {"t"}) {
        if (const bt::Tree* t = lib.tree(name)) {
          bt::Instance inst(*t, b);
          for (int k = 0; k < 3; ++k) {
            ctx.now += 100 * kMs;
            (void)inst.tick(ctx);
          }
          inst.halt(ctx);
        }
      }
    }
  }
  CHECK(accepted >= 1);  // le texte valide non muté (ou quasi) passe : le fuzzing ne rejette pas tout
}
