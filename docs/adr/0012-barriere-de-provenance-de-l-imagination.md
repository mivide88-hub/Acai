# ADR-0012 : barrière de provenance de l'imagination, en cinq verrous

**Statut :** Proposé  
**Date :** 2026-12-11  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** SIM-01, SIM-02, MON-11, SC-12, PRN-4 ; prolonge l'ADR-0010 (même limite)

## Contexte
SC-12 : une simulation invente un objet ; il ne doit entrer ni dans l'état observé du monde ni dans la mémoire épisodique. Un champ « provenance » seul ne suffit pas : une étiquette se falsifie ou se perd dans un relais. Le bus mémoire n'authentifie pas les sources (ADR-0010).

## Décision
Défense en profondeur, cinq verrous **indépendants** (`platform/provenance.hpp`, tous testés un à un, `tests/p3/test_provenance.cpp`, et par SC-12 sur tout un système) :
1. la simulation ne publie un scénario que par `ImaginedOut`, qui **force** la provenance « imaginée » dans l'enveloppe ;
2. la charge utile d'un scénario porte aussi sa provenance ; si elle contredit l'enveloppe, le message est refusé ;
3. les préfixes de source `imagination/` et `intuition/`, et le topic `/imagination/`, ne sont jamais admis comme observation, **même avec l'étiquette « observée »** ;
4. les consommateurs (modèle du monde, mémoire épisodique, index vectoriel, suiveur de pose) n'écoutent que leurs topics d'observation **et** passent la barrière, à l'ajout comme à la reconstruction ;
5. un identifiant de piste **virtuel** (bit 62, `platform::kVirtualTrackIdBit`, que seule la simulation fabrique) dans une observation la fait refuser (`rejected_inconsistent`), même si la source et l'étiquette ont été forgées : l'objet inventé garde sur lui la marque de son origine.

La simulation travaille en outre sur une copie **par valeur** du monde (SIM-01) ; tout identifiant imaginé qui s'y glisserait est écarté et compté. Le préfixe `sim/` reste réservé au monde simulé de test de P0 à P2 (capteurs et sécurité simulés) : il publie des observations de substitution, pas des imaginations.

## Limite (à ne pas masquer)
Un module **malveillant** du même processus peut encore forger une observation entièrement inventée sous un identifiant ordinaire, avec une source et une étiquette plausibles. C'est une falsification de la perception, pas une fuite de l'imagination, et le bus mémoire ne peut pas la distinguer. La barrière protège contre les **erreurs** (relais d'étiquette, conversion d'une entité imaginée, consommateur trop confiant), pas contre un adversaire interne.

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| une étiquette seule | simple | se perd ou se falsifie sans bruit |
| un bus séparé pour l'imaginé | isolement physique | rend le rejeu et le journal plus complexes ; sans objet tant que tout tient dans un processus |
| cinq verrous indépendants (retenu) | chaque faille se voit ; chaque verrou est testé seul (mutations) | l'identité des sources reste hors de portée du bus mémoire |

## Conséquences
Tout nouveau consommateur d'observations doit passer la barrière (la mémoire de P1 aussi, ADR à lier à son intégration). Un identifiant de piste réel ne doit jamais utiliser le bit 62.

## Actions
- [ ] P4 : identité des sources sur le bus ROS 2 et frontières de processus (ferment la limite ci-dessus).
- [ ] P1 : faire passer la mémoire épisodique réelle par `ProvenanceGate` (cible « mémoire épisodique »).
