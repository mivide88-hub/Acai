> Document d'origine de la livraison, conservé tel quel. Les chemins et liens qu'il cite sont relatifs à la racine du dépôt.

# P2 — Décider et expliquer (exécutif, attention, modèle de soi)

Livraison sous forme de **recouvrement** : uniquement des fichiers nouveaux, plus un installateur qui fait les quatre modifications nécessaires dans les fichiers existants. P1 n'est pas touchée.

## Installer

```
python3 INSTALLER.py ~/chemin/vers/acai --dry-run     # ce qui sera fait, sans rien écrire
python3 INSTALLER.py ~/chemin/vers/acai
cd ~/chemin/vers/acai && cmake --preset ci && cmake --build --preset ci && ctest --preset ci
```

L'installateur : (1) copie les fichiers nouveaux, sans jamais écraser un fichier différent ; (2) ajoute les messages de P2 à l'IDL par **fragment** (`interfaces/fragments/p2.idl.json`) puis régénère et gèle les contrats : si P1 a déjà modifié l'IDL, ça fusionne ; si un nom de message est en collision avec un message de P1, il s'arrête sans rien écrire et le nom est à changer dans le fragment ; (3) ajoute `add_subdirectory(executive)` au `CMakeLists.txt` ; (4) rend relatifs deux tests Python de P0 (liste exacte des messages, version d'IDL en dur) — P1 en aura besoin aussi.

## Ce que contient P2

| Dossier | Contenu |
|---|---|
| `executive/include/acai/executive/` | modes, arbitre de buts, règles et contraintes, arbres de comportement, planificateur et exécuteur de plan, registre de décision, persistance des buts, explication, orchestrateur (`executive.hpp`) |
| `cognition/attention/`, `cognition/self/` | attention (saillance, focus, budget, importance) ; modèle de soi (capacités, état de soi ≥ 1 Hz) |
| `sim/include/acai/sim/` | monde simulé (locomotion, batterie, sécurité, perception) et banc ; scénarios G2 |
| `interfaces/fragments/p2.idl.json` | 43 définitions IDL ajoutées (aucune existante modifiée) |
| `tests/p2/`, `tests/py/test_idl_fragment.py`, `tests/golden/` | 65 tests C++, 11 tests Python, journal de référence |
| `tools/` | `acai_g2` (validation G2), `idl_apply_fragment.py`, `mutation_p2.py` |
| `docs/` | `validation/G2.md` (**à lire en premier**), fiches de module, ADR 0006 à 0010, `conventions-p2.md` |

## Résultat en une ligne

SC-8 réussi (décision, annulation et retour à la base dans le message de la mesure ; 8 décisions sur 8 expliquées depuis le registre ; rejeu identique à l'octet). Détails, mutations, limites : `docs/validation/G2.md`.

## Ce que cette livraison ne fait pas

P3 (affect, simulation, intuition), P4b/c (robot réel), P5 (langage), P6 (apprentissage), P7. Le pont de liaison vers A3 n'est pas écrit. Rien n'a tourné avec clang ni sur arm64 : lancer `ctest --preset ci` (notamment `g2_golden`) sur le Mac.

## Lignes à ajouter à `project_state.md`

```
- P2 « Décider et expliquer » : livrée en recouvrement (acai-p2). G2 : SC-8 réussi, 65 tests C++ + 11 Python, ASan/UBSan/TSan propres sur GCC 13.
  Non vérifié : clang/arm64 (voir tests g2_golden), intégration avec la vraie P1, pont A3.
```
