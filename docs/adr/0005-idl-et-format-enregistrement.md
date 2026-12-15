# ADR-0005 : IDL des contrats et format d'enregistrement

**Statut :** Proposé — **décision non prévue par le cahier des charges, imposée par P0**  
**Date :** 2026-11-22  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** PLT-03, PLT-04, PLT-10, QUA-05, section 8

## Contexte
PLT-03 exige un IDL unique générant les types C++ et Python ; PLT-10 un enregistrement dans un format ouvert, rejouable ; G0 demande des contrats gelés en v0.1. Contraintes de P0 : zéro dépendance externe (le Mac doit compiler sans rien installer de plus que CMake), encodage **déterministe** (le rejeu compare des octets), un seul développeur (H5).

## Décision
1. **IDL maison en JSON** (`interfaces/acai.idl.json`) + générateur Python (`tools/idl_gen.py`, ~400 lignes) produisant un en-tête C++ et un module Python.
2. **Encodage canonique** décrit dans `docs/conventions.md` §6 ; vérifié par des octets d'or écrits par Python et relus par C++.
3. **Gel des contrats** par empreinte par définition (dépendances comprises) dans `interfaces/acai.idl.lock.json`, contrôlé par `idl_gen.py --check` (CI).
4. **Enregistrement ACAILOG v1** (`docs/conventions.md` §8), documenté et lisible par `tools/acai_log.py`. Un **pont vers MCAP / rosbag2** (Foxglove, outillage ROS) sera écrit avec `RosBus` (ADR-0002).

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| A. IDL JSON maison + générateur (proposée) | zéro dépendance ; encodage maîtrisé et déterministe ; gel intégré | un générateur à maintenir ; pas d'évolution de schéma rétro-compatible tant qu'on est en 0.x |
| B. Protobuf | standard, outillage mature | dépendance (`protoc`) ; sérialisation non garantie canonique ; installation en plus sur Mac |
| C. FlatBuffers | zéro copie, format stable | dépendance (`flatc`) ; accès par accesseurs, moins simple à tester par égalité |
| D. IDL ROS (`.msg`, rosidl) | natif ROS 2 | impose ROS 2, absent sur Mac (ADR-0002) |

## Conséquences
- Le contrat est lisible en une page et testable octet par octet ; le prix est un générateur à tenir à jour.
- Réévaluer B ou C si le nombre de types ou le besoin d'évolution rétro-compatible fait peser le générateur (critère à fixer en P1).
- Les messages restent immuables et versionnés ; tout changement passe par `--freeze` (donc par une revue).

## Actions
- [ ] Valider ce choix avec le propriétaire.
- [ ] Écrire le pont ACAILOG → MCAP avec l'adaptateur ROS 2 (P4a ou avant si Foxglove est utile plus tôt).
