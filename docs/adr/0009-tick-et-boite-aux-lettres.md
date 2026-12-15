# ADR-0009 : le temps arrive par `Tick` ; messages traités jusqu'au bout

**Statut :** Proposé  
**Date :** 2026-11-29  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** PLT-08, PLT-10, PRF-04

## Contexte
Le bus mémoire est synchrone : un gestionnaire qui publie fait exécuter les gestionnaires des autres **avant** de terminer le sien (réentrance). Et un rejeu ne reproduit une logique dépendant du temps que si ce temps est lui-même un message enregistré.

## Décision
1. Les composants cognitifs n'agissent dans le temps que sur le message `Tick` (10 Hz, produit par l'ordonnanceur de P1) et sur leurs messages d'entrée.
2. Chaque composant range les messages reçus dans une **boîte aux lettres** (`Mailbox`) : un message reçu pendant le traitement d'un autre est mis en file et traité après, dans l'ordre d'arrivée ; un seul thread traite à la fois ; file bornée (perte du plus ancien, comptée).
3. Les composants **simulés** ne publient jamais depuis un gestionnaire (ils répondent dans `step()`), pour que l'ordre des entrées enregistrées soit celui que le rejeu reproduit.

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| A. `Tick` + boîte aux lettres (retenue) | pas de réentrance ; rejeu octet pour octet (SC-8 et 3 scénarios aléatoires) | une file de plus par composant ; latence nulle en simulation, bornée par la file sinon |
| B. Appels directs de `tick()` | simple | le temps n'est pas rejoué ; réentrance possible |

## Conséquences
L'ordonnanceur de P1 devra publier `Tick`. La boîte aux lettres (`Mailbox`, `Out`) sera à remonter dans `platform/` quand P1 aura son propre mécanisme de file (PLT-08).

## Actions
- [ ] P1 : produire `Tick`, ou fournir l'adaptateur.
