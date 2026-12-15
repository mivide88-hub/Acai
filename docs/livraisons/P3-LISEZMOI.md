> Document d'origine de la livraison, conservé tel quel. Les chemins et liens qu'il cite sont relatifs à la racine du dépôt.

# P3 — Anticiper et prioriser (affect, simulation et prédiction, perception sonore, modèle temporel, délestage)

Livraison sous forme de **recouvrement** pour le dépôt assemblé P0 + P2 + P4a : des fichiers nouveaux, quelques fichiers de P2 remplacés par leur version étendue, six retouches dans quatre fichiers de configuration, et les messages de P3 ajoutés à l'IDL par fragment. P1 n'est pas touchée. Le firmware de P4a non plus.

## Installer

```
python3 INSTALLER.py ~/chemin/vers/acai --dry-run     # ce qui sera fait, sans rien écrire
python3 INSTALLER.py ~/chemin/vers/acai
cd ~/chemin/vers/acai && cmake --preset ci && cmake --build --preset ci -j && ctest --preset ci
build/ci/cognition/acai_g3 --out /tmp/g3 --check      # porte G3 : 69 vérifications
```

Prérequis : P2 installée (le dépôt assemblé P0 + P2 + P4a convient), Python ≥ 3.9, CMake ≥ 3.21, un compilateur C++20. Le mieux est de lancer l'installateur sur un dépôt propre (`git status` vide) : un `git checkout .` et la suppression des fichiers nouveaux annuleraient tout.

L'installateur **contrôle tout d'abord et n'écrit rien tant qu'un contrôle échoue** : intégrité de la livraison (empreintes SHA-256), P2 présente, chaque fichier nouveau absent ou déjà identique, chaque fichier remplacé dans l'état attendu, chaque retouche applicable, fragment IDL fusionnable (essayé sur une copie des contrats). Puis :

1. **copie les fichiers nouveaux**, sans jamais écraser un fichier différent ;
2. **remplace** `attention.hpp`, `self_model.hpp` et `tests/py/test_idl_fragment.py` (versions étendues par P3) *uniquement* s'ils sont exactement tels que dans l'assemblage d'origine ; sinon il s'arrête, et `payload/diffs/` donne les changements à reporter à la main. Les documents (`D-attention.md`, `D-soi.md`, `README.md`, `project_state.md`) suivent la même règle, mais un document modifié depuis est laissé en place et la version de P3 est écrite à côté, en `<nom>.p3` ;
3. **retouche** `CMakeLists.txt` (racine : `add_subdirectory(cognition)` et UB fatal sous sanitizer), `executive/CMakeLists.txt` (dossier d'en-têtes `cognition/include`), `CMakePresets.json` (le preset `asan` ajoute `float-cast-overflow`) et `.github/workflows/ci.yml` (libellé). Les retouches sont repérées par une ancre et un témoin ; si une ancre a disparu, les retouches cosmétiques ou de validation sont signalées « à faire à la main », celles qui sont indispensables arrêtent l'installation ;
4. **ajoute les messages de P3 à l'IDL** (`interfaces/fragments/p3.idl.json`, 50 définitions, aucune existante modifiée), régénère le code et gèle les contrats (v0.3.0). Si P1 a déjà modifié l'IDL, ça fusionne ; si un nom est en collision avec un message de P1, l'installateur s'arrête sans rien écrire et le nom est à changer dans le fragment ;
5. **tout ou rien** : si une écriture échoue, tout ce qui avait été écrit est remis dans son état d'origine. Relancé sur un dépôt déjà installé, il répond « rien à faire ».

## Ce que contient P3

| Dossier | Contenu |
|---|---|
| `cognition/affect/`, `cognition/simulation/`, `cognition/include/acai/p3/` | affect (évaluation, besoins, états, régulation, modulation bornée, curiosité, transparence) ; simulation interne et prédiction (cinq types, préemption), intuition, gouverneur de charge ; bornes de la modulation, topics, pose |
| `cognition/self/` (ajouts) | service « savoir » (je sais / incertain / j'ignore), introspection |
| `world/temporal/`, `perception/audio/`, `memory/vector/` | modèle temporel et prédiction de la personne, perception sonore, index vectoriel reconstructible |
| `platform/include/acai/platform/` | `detmath.hpp` (trigonométrie déterministe), `provenance.hpp` (barrière de provenance : l'imaginé n'entre jamais comme observé) |
| `sim/include/acai/sim/` | banc de G3 : scène sonore synthétique, doubles de P1, scénarios SC-6, SC-12, SC-13, fuzzing |
| `interfaces/fragments/p3.idl.json` | 50 définitions IDL (12 énumérations, 12 structures, 26 messages) ; IDL v0.2.0 → v0.3.0 |
| `tests/p3/`, `tests/py/test_idl_fragment_p3.py`, `tests/golden/p3_sc13.acailog` | 265 tests C++ en 13 familles, 14 tests Python, journal de référence de SC-13 |
| `tools/` | `acai_g3` (validation G3), `mutation_p3.py` (37 mutations et 2 témoins neutres) |
| `docs/` | `validation/G3.md` (**à lire en premier**), six fiches de module nouvelles et deux mises à jour, ADR 0011 à 0016, `conventions-p3.md` |

## Résultat en une ligne

G3 : SC-6, SC-12 et SC-13 réussis en simulation, bornes d'AFF-06 vérifiées par fuzzing (1 000 000 de tirages, 30 000 ticks hostiles, 200 000 modulations forgées), budgets tenus : **69 vérifications, 0 échec** ; 13 tests CTest sur 13 sous GCC, ASan + UBSan, TSan et clang ; 37 mutations volontaires sur 37 détectées. Détails, limites, mesures : `docs/validation/G3.md`.

## Ce que cette livraison ne fait pas

- **AFF-05 n'est que partiellement appliqué.** L'affect publie une modulation bornée et vérifiée ; **seule l'attention l'applique** (poids de saillance, part de perception). Tolérance au risque, marge de sécurité, vitesse, budget de simulation et force d'encodage mémoire n'ont pas encore de lecteur : arbitre, service de simulation, mémoire (P1) et locomotion (P4) devront les lire.
- **P1 n'existe pas ici.** Le magasin de scénarios, la source de connaissances et la copie du monde sont des **doubles de test** (`sim/include/acai/sim/standins.hpp`) avec leurs contrats écrits ; rien n'a été essayé contre la vraie P1.
- **Tout est en simulation** : son synthétique (aucun microphone réel), plongements par hachage, unités de calcul modélisées (pas un profil de CPU), préemption mesurée sur une machine non temps réel. L'équilibre de marche de SC-13 est un double.
- **Le bus n'authentifie pas les sources** : les cinq verrous de provenance arrêtent tout ce qui trahit l'imagination, pas un faussaire qui imiterait source, étiquette et identifiant ordinaires. P4 (identité des sources) le ferme.
- **Rien n'a tourné sur arm64 ni sur macOS**, ni avec clang sous libc++. L'identité des résultats entre plateformes est préparée (entiers, `-ffp-contract=off`, trigonométrie sans libm) mais non prouvée : lancer `ctest --preset ci` sur le Mac, notamment `p3_unit` (empreinte gelée de `detmath`) et `g3_golden`.
- AFF-08 (expression par les canaux) et le langage : P5 ; apprentissage : P6 ; robot réel : P4b/c. Le pont de liaison vers A3 n'est toujours pas écrit.

## Lignes à ajouter à `project_state.md`

(L'installateur met déjà à jour `project_state.md` et `README.md` s'ils sont inchangés depuis l'assemblage ; sinon ils sont écrits à côté en `.p3`.)

```
- P3 « Anticiper et prioriser » : livrée en recouvrement (acai-p3). G3 : SC-6, SC-12, SC-13 réussis en simulation, bornes d'AFF-06 vérifiées par fuzzing, budgets tenus
  (69 vérifications) ; 265 tests C++ + 14 Python ; GCC 13, ASan/UBSan, TSan et clang 18 propres ; mutations 37/37 détectées. IDL v0.3.0 (105 définitions).
  Limites : P1 absente (savoir, scénarios et monde sont des doubles), son synthétique, seule l'attention applique la modulation affective (AFF-05), AFF-08 en P5,
  le bus n'authentifie pas les sources (P4), arm64/macOS non vérifiés (voir p3_unit et g3_golden).
```
