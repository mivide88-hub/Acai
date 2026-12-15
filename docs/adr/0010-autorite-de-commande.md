# ADR-0010 : autorité de commande par préfixe de source, et sa limite

**Statut :** Proposé  
**Date :** 2026-11-29  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** EXE-09, PRN-2, SEC-07, CYB-04

## Contexte
EXE-09 : seul l'exécutif émet des commandes ; intuition, simulation et langage ne produisent que des propositions.

## Décision
Les messages de commande vers la locomotion et vers A3 portent une source `executive/...`. La locomotion refuse le reste (`unauthorized_source`) et le compte ; les autres composants n'ont **aucun** éditeur sur ces topics (vérifié par test sur tout un journal aléatoire). Les modules proposent par `GoalProposal`, qui n'est jamais exécuté tel quel : il passe par les contraintes, l'arbitre et le planificateur.

## Limite
Le bus mémoire **n'authentifie pas** les sources : un module du même processus peut écrire « executive/... » dans une enveloppe. La garantie réelle est donc : (1) l'architecture (aucun éditeur), (2) le filtre de sécurité A3, qui borne toute commande quelle que soit son origine (SEC-02, SC-10), (3) à l'étape P4, des frontières de processus et la liaison A3 minimale vérifiée (CYB-02).

## Conséquences
Ne pas présenter EXE-09 comme une propriété de sécurité : c'est une propriété de conception ; la sécurité vient d'A3.

## Actions
- [ ] P4 : frontière de processus pour l'exécutif ; identité des sources sur le bus ROS 2.
