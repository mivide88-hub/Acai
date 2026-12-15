# ACAI — état du projet (à jour au 2026-12-15)

**But.** Réaliser le cahier des charges ACAI v1.0 (brouillon à valider, 21 nov. 2026) : architecture cognitive universelle pour robots autonomes. Le quadrupède reste un exemple d'application et un scénario de validation, pas le périmètre exclusif du projet.
**Cible de travail.** Poste de dév = MacBook Air M4 (macOS, arm64), natif pour P0 à P3 ; le domaine temps réel du robot (P4+) sera sous Linux.

## Fait : P0
- Dépôt C++20 / CMake (presets dev, ci, asan, tsan), zéro dépendance externe, CI GitHub écrite (Linux gcc/clang, macOS, ASan, TSan, clang-tidy).
- IDL v0.1 gelé (`interfaces/acai.idl.json` + lock) : `Envelope`, `ImuSample`, `Observation`, `ChangeEvent`, `ModuleHealth` ; générateur C++/Python ; octets d'or vérifiés des deux côtés.
- Plateforme : `MonotonicClock`/`SimClock`, `InMemoryBus` (publier/s'abonner/requête-réponse), `Publisher<T>`, journal `ACAILOG` v1 (CRC, tolérant à la coupure), `Recorder`, `replay`.
- Chaîne de démonstration : scénario simulé → bus → `DemoChangeDetector` → enregistrement → rejeu des seules entrées → journaux identiques à l'octet.
- 30 tests C++ + 10 tests Python + 3 tests d'outils ; mutations de validation 7/7 détectées ; couverture `platform/` 99 %.

## Fait : P2 « Décider et expliquer » (livrée en recouvrement, installée)
- P2 « Décider et expliquer » : livrée en recouvrement (acai-p2). G2 : SC-8 réussi, 65 tests C++ + 11 Python, ASan/UBSan/TSan propres sur GCC 13.
  Non vérifié : clang/arm64 (voir tests g2_golden), intégration avec la vraie P1, pont A3.
- IDL passé en v0.2.0 (55 définitions) par le fragment `interfaces/fragments/p2.idl.json`.

## Fait : P3 « Anticiper et prioriser » (livrée en recouvrement, installée)
- Affect (AFF-01 à 07 et 09), simulation interne et prédiction (SIM-01 à 06), intuition, perception sonore (PER-07), modèle temporel (MON-10), index vectoriel (MEM-10), savoir et introspection (SOI-03/04), gouverneur de charge (PRF-03/04), barrière de provenance de l'imaginé (SC-12). IDL passé en v0.3.0 (105 définitions) par le fragment `interfaces/fragments/p3.idl.json`.
- **G3 réussie sur le banc** (`docs/validation/G3.md`, « brouillon à valider ») : SC-6, SC-12 et SC-13 en simulation, bornes d'AFF-06 par fuzzing, budgets tenus : 69 vérifications, 0 échec. 265 tests C++ + 14 Python ; `ctest` 13/13 sous GCC 13.3, ASan + UBSan + float-cast-overflow (UB fatal), TSan et clang 18 ; journaux gcc et clang identiques à l'octet ; mutations 37/37 détectées (2 témoins neutres survivent, comme prévu).
- **Limites** : P1 absente (savoir, magasin de scénarios, copie du monde : doubles de test) ; son synthétique ; **seule l'attention applique la modulation affective** (AFF-05 : tolérance au risque, marge, vitesse, budget de simulation et force d'encodage n'ont pas de lecteur) ; AFF-08 (expression) en P5 ; fournisseur d'hypothèses génératif = double (SIM-04) ; le bus n'authentifie pas les sources (P4) ; unités de calcul modélisées ; arm64/macOS non vérifiés (`p3_unit`, `g3_golden`).
- ADR 0011 à 0016 (trigonométrie déterministe, barrière de provenance, gouverneur de charge, bornes de modulation, toute entrée par le bus, deux évaluateurs d'importance) : « Proposé ».

## Fait : P4a « Superviseur de sécurité A3, filtre, arrêt d'urgence, boucle temps réel » (recouvrement)
- Écrit et vérifié sur hôte (`docs/validation/host-report.md`, généré par `make validate`) : superviseur C sans OS ni allocation, filtre, liaison, paramètres scellés (HMAC-SHA256), boîte noire, boucle temps réel C++, estimation d'horloge.
- **Porte G4a non franchie** : validation sur banc non faite (aucun matériel) ; procédures B-01 à B-11 dans `docs/validation/G4a-plan-de-validation.md`.
- DO-2, DO-3, DO-7 : ADR proposés (`docs/adr/ADR-P4a-*`), à décider ; paramètres d'exemple non calibrés ; analyse SEC-06 à faire.

## Assemblage P0 + P2 + P4a (2026-12-01)
- Un seul dépôt : P0 en base, P2 installée par son `INSTALLER.py`, P4a en recouvrement (seuls `.gitignore` et `README.md` étaient en collision : fusionné / réécrit). README d'origine des trois livraisons dans `docs/livraisons/` ; cahier des charges PDF dans `docs/cahier-des-charges/` ; job CI `superviseur-p4a` ajouté (jamais lancé sur GitHub).
- Vérifié sur Linux x86-64, GCC 13.3 : `cmake --preset ci` sans avertissement, `ctest --preset ci` 9/9, `acai_g2 --check` réussi ; sur copie propre, `make test rt test-tools inspect` réussi (inspection SEC-01 conforme).
- Non relancé après l'assemblage : presets `asan` et `tsan`, `make coverage`, `make mutation`, `make validate`. Non vérifié ici : clang, arm64, macOS.
- Piège : `make clean` (P4a) supprime tout `build/`, builds CMake compris.

## Ajout de P3 (2026-12-15)
- P3 ajoutée au dépôt assemblé par son recouvrement (`INSTALLER.py`, essayé sur une copie vierge du dépôt assemblé du 2026-12-01 : arbre obtenu identique à l'arbre de développement ; voir `docs/livraisons/P3-LISEZMOI.md`). `README.md` et ce fichier mis à jour.
- L'installateur ne remplace un fichier de P2 étendu par P3 (`attention.hpp`, `self_model.hpp`, un test Python) que s'il est resté tel qu'à l'assemblage ; sinon il s'arrête et `payload/diffs/` donne les changements à reporter.

## Hypothèses retenues (à confirmer)
- « Faire P0 » = étape « Lancer P0 » de la section 15 du cahier des charges.
- « Pour macOS » = le Mac est le poste de dév de P0 à P3 ; pas de ROS 2 natif (macOS = Tier 3 pour ROS 2 Lyrical).
- « Fait la P3 » = la phase P3 du cahier des charges (section 15 : AFF-01 à 07 et 09, SIM-01 à 06, SOI-03/04, PER-07, MON-10, MEM-10, PRF-03/04) avec sa porte G3, au même niveau d'exigence que P2 ; AFF-08 (expression) reste en P5, où le cahier la place.

## Décisions ouvertes (aucune n'est tranchée)
- DO-1 calculateur embarqué (ADR-0001 propose : dév Mac natif, candidats à profiler avec `acai_bench`).
- DO-3 arrêt de protection, DO-10 environnement d'usage et autonomie : dépendent de la spécification du robot.
- ADR-0002 à 0005 : proposés (middleware, simulateur, stockage mémoire, IDL/format d'enregistrement) ; ADR-0006 à 0016 : proposés aussi (P2 et P3).

## Écarts connus par rapport à la phase P0 du cahier des charges
PLT-07 (second bus ROS 2), PLT-11 (configuration déclarative), QUA-05 (conteneur de dev), profilage matériel réel, CI jamais exécutée sur GitHub.

## Reprendre
`cmake --preset ci && cmake --build --preset ci -j && ctest --preset ci` (13 tests), `build/ci/cognition/acai_g3 --out /tmp/g3 --check` (69 vérifications), puis `make test rt test-tools inspect` ; lire `docs/validation/G0.md`, `G2.md`, `G3.md` et `G4a-plan-de-validation.md`.
**Prochaines étapes :** lancer `ctest --preset ci` et `acai_g3 --check` sur le Mac (première vérification arm64 de `detmath` et des journaux de référence) ; intégrer la P1 (développée à part ; collisions de noms IDL possibles avec P2 et P3, voir G2 §6 et G3 §6) ; donner des lecteurs à la modulation affective (arbitre, simulation, mémoire, locomotion : G3 §5, AFF-05) ; écrire le pont A3 (`SafetyStatus`, `CognitionHeartbeat`, `SafetyRequest` ↔ trames `STATUS`, `HB_COG`, `REQ_STATE`, `REQ_RECOVER`) ; passer G4a sur banc.
