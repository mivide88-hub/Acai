# ADR-0006 : arbres de comportement écrits dans le projet

**Statut :** Proposé  
**Date :** 2026-11-29  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** EXE-02, QUA-05, H5 (un développeur), section 9 (BehaviorTree.CPP candidat)

## Contexte
EXE-02 exige des arbres de comportement avec préconditions, délais, annulation, et des définitions validées avant chargement. Contraintes de P0 : zéro dépendance externe, exécution déterministe rejouable, un seul développeur.

## Décision
Un moteur d'arbres de ~500 lignes (`executive/bt.hpp`) : définitions textuelles, parseur et validateur avec limites (profondeur 16, 128 nœuds, 32 Ko), chargement « tout ou rien », exécution réactive (on réévalue depuis la racine, un nœud qui tournait et n'est plus atteint est annulé). Nœuds : `sequence`, `fallback`, `cond`, `action` (`:timeout`, `:pre`), `timeout`, `invert`.

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| A. Moteur maison (retenue) | zéro dépendance ; temps injecté (rejeu) ; validation à notre mesure ; annulation réactive testée | pas de nœud parallèle ni de sous-arbres ; pas d'outil graphique |
| B. BehaviorTree.CPP | mature, outil Groot | dépendance ; temps et exécution moins faciles à rendre déterministes ; installation en plus sur Mac |

## Conséquences
Ce qu'on perd : parallélisme et réutilisation de sous-arbres. À réévaluer si un comportement l'exige (interaction sociale en P5, par exemple) : les comportements nommés (`Behaviors`) restent la frontière, donc la migration ne toucherait que `bt.hpp`.

## Actions
- [ ] Réévaluer au début de P5.
