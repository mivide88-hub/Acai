# ADR-0001 : Calculateur principal et poste de développement (DO-1)

**Statut :** Proposé  
**Date :** 2026-11-22  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** DO-1, H1, H3, PRF-01, PRF-03, ROB-04

## Contexte
DO-1 est à trancher avant G0 : accélérateur IA, noyau temps réel, consommation, entrées-sorties. Mais le robot (mécanique, énergie, environnement : DO-3, DO-10) n'est pas spécifié, et H3 prévoit P1 à P3 en simulation et sur rejeu. Deux questions à séparer : **où on développe** (maintenant) et **quel calculateur embarque le robot** (plus tard).

## Décision
1. **Poste de développement (P0 à P3)** : le MacBook Air M4 (macOS, arm64), en natif pour le cœur C++ et l'outillage ; conteneur ou VM Linux arm64 seulement pour ce qui n'existe pas proprement sur Mac (ROS 2 : ADR-0002).
2. **Calculateur embarqué** : non décidé. Deux candidats seront comparés **par mesure** plutôt que sur fiche technique : `acai_bench` (horloge, bus, codec, disque), latence temps réel sous PREEMPT_RT (outil à choisir, p. ex. cyclictest), débit d'inférence des modèles retenus (DO-9). Les deux candidats sont à choisir par le propriétaire (l'offre matérielle actuelle n'a pas été vérifiée ici).
3. `platform/` reste portable macOS et Linux ; tout appel propre à un OS est isolé derrière `#if` (c'est déjà le cas de `durable_sync`).

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| A. Mac natif + Linux en conteneur (proposée) | itération rapide, outils habituels, CI sur les deux OS | PREEMPT_RT, cgroups et `ros2_control` matériel non testables sur Mac |
| B. Tout sous Linux (machine ou VM dédiée) | un seul environnement, proche de la cible | VM : performances et outils graphiques moindres ; une machine de plus |
| C. Choisir le calculateur cible maintenant | développer sur le matériel final | prématuré (DO-3 et DO-10 ouvertes), risque de verrouiller un mauvais choix |

## Conséquences
- P0 à P3 avancent sans matériel. Les mesures de gigue temps réel (ROB-04) n'ont de sens que sur le calculateur cible : prévues en P4a.
- La CI teste macOS **et** Linux (`.github/workflows/ci.yml`).
- À revoir quand DO-3 et DO-10 seront tranchées.

## Actions
- [ ] Choisir deux calculateurs candidats.
- [ ] Lancer `acai_bench` sur le Mac M4 et sur chaque candidat ; archiver les tableaux dans `docs/profiling/`.
- [ ] Mesurer la latence temps réel sous PREEMPT_RT sur les candidats Linux.
