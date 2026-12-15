# ADR-0015 : toute entrée d'un module passe par le bus (la pose du robot)

**Statut :** Proposé  
**Date :** 2026-12-11  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** PLT-10, ATT-01, AFF-01, SC-13

## Contexte
PLT-10 : tout ce qui entre dans un module doit être enregistrable et rejouable. En P2, l'attention lisait la position du robot par une **fonction** (`set_robot_position_provider`) branchée sur le double de locomotion : cette entrée n'était pas dans le journal. SC-13 l'a montré : au rejeu, quatre messages de foyer d'attention manquaient, parce que la position du robot, qui les avait influencés, ne se trouvait pas dans le journal rejoué.

## Décision
La pose du robot est un **message** (`RobotPose`, topic `/state/pose`, source d'entrée `hal/pose` : le double de l'estimation d'état en simulation, la sortie de l'estimateur de P1 en production). `p3::PoseTracker` s'y abonne et rend la dernière pose valide ; l'attention et l'affect la lisent par `set_robot_position_provider(tracker.xy)`. Le suiveur : ne prend jamais une pose imaginée (même barrière de provenance, cible « état observé »), compte et ignore une pose non finie ou illisible, ne laisse pas une estimation plus ancienne écraser la courante, dit `known() == false` tant qu'aucune pose n'est arrivée.

## Conséquences
Le rejeu de SC-13 est identique à l'octet (journal entier et sorties) : c'est la vérification. **Règle générale :** une nouvelle entrée de module qui n'est pas un message du bus est un défaut de conception (le rejeu serait infidèle sans le dire).

## Actions
- [ ] P1 : l'estimation d'état publie `RobotPose` sur `/state/pose` (source `state/...`, à ajouter aux entrées du rejeu) au lieu du double `hal/pose`.
