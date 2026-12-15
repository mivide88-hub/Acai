# ADR-P4a-02 — Répartition du contrôle bas niveau (DO-2)

**Statut** : Proposé (recommandation du cahier, à confirmer) — avant 4a · **Date** : 2026-11-24

## Contexte
La chaîne d'autorité (§5.2) impose : exécutif → locomotion (A2) → **filtre de sécurité (A3)** → actionneurs. A3 doit donc être
sur le chemin de commande, ou pouvoir couper ce chemin. Le cahier recommande : boucles articulaires sur microcontrôleurs ou
pilotes intelligents ; locomotion du corps entier sur le calculateur sous PREEMPT_RT.

## Décision proposée
* Boucles de courant et de position articulaires **dans les pilotes** ; A3 leur impose par la liaison des **plafonds** (vitesse,
  effort/courant) et des consignes déjà saturées, que les pilotes appliquent comme limites matérielles (`eff_cap` → limite de courant).
* Locomotion du corps entier sur le calculateur (A2, PREEMPT_RT, 500 Hz à 1 kHz) ; une trame de commande par cycle vers A3.
* A3 coupe la puissance par le signal dead-man indépendamment de toute commande.

## Options
| Option | Avantage | Inconvénient |
|---|---|---|
| **A3 passerelle** (commandes transitent par A3, qui relaie les ordres filtrés) | enveloppe imposée avant les pilotes | débit ≈ 100 ko/s à 500 Hz, latence ajoutée |
| A3 en simple coupe-circuit (commandes directes vers les pilotes) | peu de débit | l'enveloppe n'est plus imposée : **contredit SEC-02** |

## Conséquences
Débit de liaison ≥ 2 Mbaud (`interfaces/safety_link.md`) ; les pilotes doivent exposer une limite de courant réglable par
trame (vérifié par B-06) ; le port (`port_apply`) transmet la commande filtrée ou la commande neutre.

## Actions
Choisir le microcontrôleur de A3 et le bus des pilotes · confirmer l'option passerelle · mesurer la latence ajoutée.
