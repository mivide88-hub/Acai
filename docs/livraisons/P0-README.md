> Document d'origine de la livraison, conservé tel quel. Les chemins et liens qu'il cite sont relatifs à la racine du dépôt.

# ACAI — P0 « Cadrage technique »

Premier livrable de réalisation du cahier des charges ACAI (architecture cognitive universelle pour robots, v1.0 du 21 novembre 2026 ; le quadrupède est un exemple d'application) :
le **dépôt**, les **contrats** (IDL gelé en v0.1), la **CI**, et la chaîne minimale
**capteur simulé → bus → détecteur → enregistrement → rejeu déterministe**.

C++20, un peu de Python pour l'outillage, **zéro dépendance externe**. Ça se compile nativement sur **macOS (Apple Silicon)** et sur Linux.

> Seul le domaine temps réel du robot (P4 et après : PREEMPT_RT, ros2_control, cœurs isolés) devra tourner sous Linux.
> Le Mac sert à tout le reste : P0 à P3, outillage, rejeu, visualisation → [docs/macos.md](docs/macos.md).

## Porte G0 : où on en est

| Critère | État | Où |
|---|---|---|
| Contrats gelés en v0.1 | ✅ | `interfaces/acai.idl.json` + `acai.idl.lock.json` ; test `idl_frozen` |
| Rejeu déterministe démontré | ✅ | `acai_demo` ; test `replaying_the_inputs_reproduces_the_live_run_byte_for_byte` |
| CI verte | ⏳ | workflow écrit (`.github/workflows/ci.yml`), **pas encore lancé sur GitHub** ; mêmes commandes passées sous Linux |
| ADR DO-1, DO-4, DO-5, DO-6 | 📝 | `docs/adr/` : statut « Proposé », à trancher |
| Analyse de risques initiale (SEC-11) | 📝 | `docs/risques-initiaux.md` : brouillon |
| Profilage de deux calculateurs | ⏳ | outil prêt (`acai_bench`), à lancer sur le Mac puis sur les candidats |

Rapport complet (preuves, écarts, ce qui reste) : [docs/validation/G0.md](docs/validation/G0.md).

## Démarrer

**macOS (Terminal)** — il faut les outils Apple (`xcode-select --install`, une fois) et CMake ≥ 3.21 (`brew install cmake`, une fois).

```sh
cd acai                              # le dossier dézippé
cmake --preset dev                   # "configure" : prépare le build dans build/dev
cmake --build --preset dev -j        # compile (en parallèle)
ctest --preset dev                   # lance les 5 tests (unit, demo_replay, bench_smoke, idl_frozen, python_idl)
./build/dev/acai_demo                # enregistre un run simulé, le rejoue, compare les deux fichiers
./build/dev/acai_bench               # profile CETTE machine (à coller dans docs/profiling/)
```

**Linux** : pareil (`sudo apt install build-essential cmake python3`).

Presets : `dev` (RelWithDebInfo), `ci` (avertissements = erreurs), `asan` (ASan + UBSan), `tsan`. Ex. : `cmake --preset asan && cmake --build --preset asan -j && ctest --preset asan`.
Analyse statique : `cmake -S . -B build/tidy -DACAI_CLANG_TIDY=ON` puis `cmake --build build/tidy` (macOS : `brew install llvm`).

Regarder un enregistrement : `python3 tools/acai_log.py stats build/dev/demo/live.acailog` puis `... dump ... --topic /world/events`.

## Carte du dépôt

| Dossier | Contenu |
|---|---|
| `interfaces/` | IDL (`acai.idl.json`), fichier de gel, runtime de codec C++ et Python, **code généré** (ne pas éditer) |
| `platform/` | horloges, PRNG, bus mémoire, journal ACAILOG, enregistreur et rejeu (en-têtes seulement) |
| `sim/` | scénario simulé + étage de démonstration jetable |
| `tools/` | `idl_gen.py`, `acai_log.py`, `acai_demo`, `acai_bench` |
| `tests/` | tests C++ (mini-framework maison), tests Python, octets d'or |
| `docs/` | conventions, macOS, ADR, risques, modèle de fiche de module, registre des dépendances, rapport G0 |
| `robot/ perception/ world/ cognition/ memory/ executive/ language/` | vides pour l'instant : remplis par les phases suivantes |

## Modifier un contrat (IDL)

1. Éditer `interfaces/acai.idl.json`.
2. `python3 tools/idl_gen.py` régénère le C++ et le Python.
3. Incrémenter la version du message touché (ou `idl_version` pour un enum/struct), puis `python3 tools/idl_gen.py --freeze`.
   Sans l'incrément, le gel refuse : c'est voulu (une dépendance modifiée compte aussi).
4. Les octets d'or (`tests/golden/`) se régénèrent avec `python3 tests/py/test_idl.py --make-golden` si l'encodage change.

## Ce que P0 ne fait pas (encore)

- Pas de `RosBus` (PLT-07 demande ROS 2 en second bus) → ADR-0002, à solder en P4a.
- Pas de configuration déclarative par profils (PLT-11) → à traiter au début de P1, quand de vrais paramètres existent.
- Pas de conteneur de développement (QUA-05), pas de mesure de couverture dans la CI.
- Aucune des décisions DO-1, DO-3, DO-10 n'est prise : les ADR sont des **propositions**.
