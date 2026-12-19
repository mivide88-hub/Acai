# ACAI — dépôt assemblé (P0 + P2 + P3 + P4a)

**Version logicielle ACAI en cours de développement — ce dépôt contient du logiciel, pas un robot ni du matériel physique.**
Architecture cognitive universelle destinée à être intégrée à des robots autonomes : perception, mémoire,
décision, anticipation, sécurité et supervision temps réel. Réalisation du
[cahier des charges ACAI v1.0](docs/cahier-des-charges/Cahier_des_charges_ACAI_Architecture_cognitive.pdf)
(21 novembre 2026, brouillon à valider).

Le quadrupède est un exemple d'application et un scénario de validation. Les services, contrats IDL,
interfaces et mécanismes de sécurité sont conçus pour rester indépendants d'une morphologie particulière ;
leur adaptation à un autre type de robot doit néanmoins fournir ses capteurs, ses actionneurs, ses limites
mécaniques et sa politique de sécurité.

## Projet communautaire open source

ACAI est un projet communautaire open source. Toute personne souhaitant participer est la bienvenue :
développeurs, chercheurs, étudiants, passionnés de robotique ou simples curieux peuvent proposer une amélioration,
signaler un problème, partager une idée ou contribuer au code, à la documentation ou aux tests.

Les contributions sont réalisées dans le respect des licences du projet et peuvent être discutées librement sur
GitHub. Toute contribution doit conserver l'attribution de son auteur et ne donne pas à celui-ci un droit sur
la propriété ou l'exploitation commerciale de l'ensemble du projet.

Une partie de la conception, de la rédaction technique et des corrections du projet a été assistée par Claude,
sous la direction du propriétaire du projet. Celui-ci a fixé les objectifs, choisi les orientations, demandé les
modifications, vérifié les résultats et conservé les décisions finales. Les outils d'IA ont apporté une aide à la
production, sans remplacer la responsabilité, les arbitrages ni les validations du propriétaire du projet.

## Licence

Le code source est publié pour l'étude, les contributions communautaires, la recherche et les usages personnels ou
non commerciaux sous la licence [PolyForm Noncommercial 1.0.0](LICENSE.md).

Un usage commercial, une intégration dans un produit commercial ou une redistribution à des fins commerciales
nécessite une autorisation distincte du propriétaire du projet. Cette licence n'est pas une licence open source au sens
de l'OSI, mais elle permet la transparence et la collaboration communautaire tout en protégeant contre l'exploitation
commerciale non autorisée.

Ce dépôt réunit les quatre livraisons reçues séparément : **P0** (base), **P2** (installée avec son `INSTALLER.py`, qui a fusionné
l'IDL et branché `executive/` dans CMake), **P4a** (recouvrement : aucun fichier de P0 ni de P2 n'est écrasé) et **P3** (installée avec son
`INSTALLER.py` de recouvrement : fichiers nouveaux, quelques fichiers de P2 étendus, fragment IDL).
**P1 n'est pas incluse** : elle est développée à part. Le README de chaque livraison d'origine est conservé dans
[docs/livraisons/](docs/livraisons/).

## Licence

Le code source est publié pour l'étude, les contributions communautaires, la recherche et les usages personnels ou
non commerciaux sous la licence [PolyForm Noncommercial 1.0.0](LICENSE.md).

Un usage commercial, une intégration dans un produit commercial ou une redistribution à des fins commerciales
nécessite une autorisation distincte du propriétaire du projet. Cette licence n'est pas une licence open source au sens
de l'OSI, mais elle permet la transparence et la collaboration communautaire tout en protégeant contre l'exploitation
commerciale non autorisée.

Toute copie, fork ou dérivation doit conserver la notice d'origine du dépôt
[NOTICE.md](NOTICE.md). Les copies ne peuvent pas présenter le projet comme une création entièrement indépendante
de son auteur ou propriétaire original.

## Contributions

Toute contribution doit être publiée sous la même licence PolyForm Noncommercial 1.0.0. Le contributeur conserve
le droit d'attribution sur ses propres modifications, sauf accord écrit contraire, et confirme disposer des droits
nécessaires pour soumettre son code.

Une contribution ne donne pas par elle-même au contributeur un droit commercial sur le projet ni sur les œuvres
dérivées. Toute licence commerciale reste accordée séparément par le propriétaire du dépôt.

## Où en est chaque phase

| Phase | Contenu | État | Rapport |
|---|---|---|---|
| P0 Cadrage technique | dépôt, IDL gelé, CI, chaîne capteur simulé → bus → enregistrement → rejeu | livrée ; CI GitHub écrite mais jamais lancée ; ADR 0001-0005 « proposés » | [G0](docs/validation/G0.md) |
| P1 Percevoir, comprendre, se souvenir | — | **absente de cet assemblage** | — |
| P2 Décider et expliquer | exécutif, attention, modèle de soi, monde simulé de test | livrée ; SC-8 réussi ; rapport « brouillon à valider » | [G2](docs/validation/G2.md) |
| P3 Anticiper et prioriser | affect, simulation interne et prédiction, intuition, perception sonore, modèle temporel, index vectoriel, savoir et introspection, gouverneur de charge, barrière de provenance | livrée ; **SC-6, SC-12, SC-13, bornes d'AFF-06 et budgets réussis en simulation** (69 vérifications) ; rapport « brouillon à valider » | [G3](docs/validation/G3.md) |
| P4a Superviseur A3 et boucle temps réel | firmware C du superviseur, filtre, liaison, paramètres scellés, boîte noire, boucle C++ | écrite et vérifiée sur hôte ; **validation sur banc (porte G4a) non faite** | [plan G4a](docs/validation/G4a-plan-de-validation.md), [rapport hôte](docs/validation/host-report.md) |
| P4b, P4c, P5, P6, P7 | — | hors de cet assemblage | — |

Quatre points ouverts à connaître :

- **P2 et P3 n'ont jamais été intégrées à la vraie P1.** Les noms de topics et de messages d'entrée sont supposés (`executive/include/acai/executive/topics.hpp`) ; si
  un message de P1 porte le même nom qu'un de P2 ou de P3 (`Tick`, `BatteryState`…), il faudra renommer (G2, §6 ; l'installateur de P3 refuse la collision au lieu d'écraser).
  Côté P3, le magasin de scénarios, la source de connaissances et la copie du monde sont des **doubles de test** (`sim/include/acai/sim/standins.hpp`).
- **La modulation affective n'est appliquée que par l'attention** (AFF-05) : elle est publiée, bornée et vérifiée, mais l'arbitre, la simulation, la mémoire et la locomotion ne la lisent pas encore (G3, §5).
- **Les résultats de P3 sont ceux d'un banc** : son synthétique, plongements par hachage, coûts de calcul modélisés, aucune exécution sur arm64 ni macOS (G3, §6 et §7).
- **Le pont A3 n'est pas écrit.** `SafetyStatus`, `CognitionHeartbeat` et `SafetyRequest` (IDL de P2) ne sont pas encore reliés aux trames
  `STATUS`, `HB_COG`, `REQ_STATE` et `REQ_RECOVER` de la liaison de P4a ([interfaces/safety_link.md](interfaces/safety_link.md)).

## Construire et tester

Deux chaînes de build indépendantes cohabitent. Le Mac suffit pour tout ; seul le domaine temps réel du robot (P4 et après)
exigera Linux PREEMPT_RT ([docs/macos.md](docs/macos.md)).

**P0, P2 et P3 : CMake ≥ 3.21, C++20, aucune dépendance externe**

```sh
cmake --preset ci && cmake --build --preset ci -j && ctest --preset ci     # 13 tests
build/ci/executive/acai_g2 --out /tmp/g2 --check                           # validation G2 (SC-8)
build/ci/cognition/acai_g3 --out /tmp/g3 --check                           # validation G3 (SC-6, SC-12, SC-13, AFF-06, budgets : 69 vérifications)
```

Presets : `dev` (RelWithDebInfo), `ci` (avertissements = erreurs), `asan` (ASan + UBSan + conversions flottant vers entier ; un comportement indéfini fait échouer le test), `tsan`.
Les builds `asan` et `tsan` rejouent toute la porte G3 : compter quelques minutes (≈ 4 min et ≈ 5 min sur 2 cœurs). Sous `tsan`, trois mesures de temps réel de G3 sont publiées mais « NON JUGÉ ».
Validation des tests de P3 par mutation : `python3 tools/mutation_p3.py --jobs 2` (37 défauts injectés et 2 témoins neutres, ≈ 11 min ; `--list` pour les voir).
Outils de P0 : `acai_demo` (enregistre un run simulé, le rejoue, compare) et `acai_bench` (profile la machine) ; `python3 tools/acai_log.py stats <fichier.acailog>`.
Analyse statique : `cmake -S . -B build/tidy -DACAI_CLANG_TIDY=ON && cmake --build build/tidy`.

**P4a : `Makefile` à la racine, C11 + C++20 + Python 3, aucune dépendance externe**

```sh
make test         # suite C avec ASan + UBSan (dont le fuzzing SC-10 : 1 000 000 de commandes)
make rt           # boucle temps réel C++ → liaison → superviseur
make test-tools   # paramètres scellés, décodeur de boîte noire
make inspect      # inspection SEC-01 (aucun tas, aucune E/S, aucun état global modifiable)
make coverage     # couverture de lignes (gcov)
make mutation     # injecte 30 défauts de sécurité (quelques minutes)
make validate     # tout, et RÉGÉNÈRE docs/validation/host-report.md (MUTATION=1 pour inclure la mutation)
```

Les deux chaînes écrivent dans `build/` (CMake dans `build/<preset>/`, `make` à plat). **`make clean` supprime tout `build/`**, builds CMake compris.

## Carte du dépôt

| Dossier | Contenu | Phase |
|---|---|---|
| `interfaces/` | IDL (`acai.idl.json`, v0.3.0, 105 définitions) et fichier de gel, code généré (**ne pas éditer**), `fragments/p2.idl.json` et `p3.idl.json`, protocole de liaison A3 (`safety_link.md`) | P0, P2, P3, P4a |
| `platform/` | horloges, PRNG, bus mémoire, journal ACAILOG, enregistreur, rejeu (en-têtes seulement) ; P3 : `detmath.hpp` (trigonométrie déterministe), `provenance.hpp` (barrière de provenance) | P0, P3 |
| `sim/` | scénario simulé de P0 ; monde simulé et banc de G2 ; banc de G3 (scène sonore synthétique, doubles de P1, scénarios SC-6, SC-12, SC-13, fuzzing) | P0, P2, P3 |
| `executive/`, `cognition/attention/`, `cognition/self/` | exécutif (modes, arbitre, arbres de comportement, registre de décision, explication), attention, modèle de soi ; P3 étend l'attention (modulation, sons, provenance) et le modèle de soi (savoir, introspection) | P2, P3 |
| `cognition/affect/`, `cognition/simulation/`, `cognition/include/acai/p3/` | affect, simulation interne, prédiction, intuition, gouverneur de charge ; bornes de la modulation, topics, pose | P3 |
| `world/temporal/`, `perception/audio/`, `memory/vector/` | modèle temporel, perception sonore, index vectoriel (le reste de `world/`, `perception/` et `memory/` est P1) | P3 |
| `robot/safety-firmware/` | superviseur A3 : noyau C (`include/sv`, `src`), squelette de port | P4a |
| `robot/locomotion/rt-loop/` | boucle à période fixe, client de liaison, estimation d'horloge, `jitter_bench` | P4a |
| `tools/` | P0 : `idl_gen.py`, `acai_log.py`, `acai_demo`, `acai_bench` · P2 : `acai_g2`, `idl_apply_fragment.py`, `mutation_p2.py` · P3 : `acai_g3`, `mutation_p3.py` · P4a : `params_tool.py`, `bbx_decode.py`, `mutation_check.py`, `host_report.py`, `coverage.sh`, `inspect_firmware.sh`, `c/` | tous |
| `tests/` | tests C++ (P0, `p2/`, `p3/`), tests Python (`py/`), octets d'or et journaux de référence (`golden/`), tests C du superviseur (`test_*.c`) | tous |
| `docs/` | voir ci-dessous | tous |
| `language/ robot/hal config/` | vides pour l'instant | — |

`docs/` : `cahier-des-charges/` (le PDF) · `validation/` (rapports et plans de porte, gabarit SEC-06) · `adr/` (0000-0016 ; les ADR de P4a gardent
leur préfixe `ADR-P4a-01` à `05`, statut « proposé ») · `modules/` (fiches de module) · `hardware/` (exigences de la carte A3) ·
`livraisons/` (README d'origine de P0, P2, P3, P4a) · conventions (`conventions.md`, `conventions-p2.md`, `conventions-p3.md`), `macos.md`, `risques-initiaux.md`,
`registre-dependances.md`, `fiche-module-modele.md`, `profiling/`.

## Modifier un contrat (IDL)

1. Éditer `interfaces/acai.idl.json`, ou ajouter les messages d'une phase par **fragment** (`python3 tools/idl_apply_fragment.py interfaces/fragments/<phase>.idl.json`, collision de nom refusée : ADR-0008).
2. `python3 tools/idl_gen.py` régénère le C++ et le Python.
3. Incrémenter la version du message touché (ou `idl_version` pour un enum/struct), puis `python3 tools/idl_gen.py --freeze`.
   Sans l'incrément, le gel refuse : c'est voulu.
4. Les octets d'or (`tests/golden/`) se régénèrent avec `python3 tests/py/test_idl.py --make-golden` si l'encodage change.
