# ADR-0007 : décisions en entiers, sans multiply-add fusionné

**Statut :** Proposé  
**Date :** 2026-11-29  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** PLT-10 (rejeu : mêmes décisions), EXE-03, `conventions.md` §5

## Contexte
Le rejeu compare des octets. Un score flottant peut différer entre x86-64 et arm64 (instructions multiply-add fusionnées, fonctions transcendantes), donc une décision différer d'une plateforme à l'autre.

## Décision
Utilités, classes, scores d'arbitrage, saillances et parts de budget sont des **entiers** (permille, `int64`). Les rares flottants lus (température, covariance) ne passent que par `+ - * /` et `sqrt`. La cible `acai_p2` compile avec `-ffp-contract=off`. Les conteneurs parcourus sont ordonnés.

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| A. Entiers + `-ffp-contract=off` (retenue) | égalité exacte entre plateformes ; comparaisons simples à tester | échelle de permille à garder en tête |
| B. Flottants partout | plus naturel | rejeu non garanti entre x86-64 et arm64 |

## Conséquences
Les tests comparent des scores à l'égalité. Ce qui n'est **pas** encore prouvé : l'identité des sorties entre x86-64 et arm64 (vérifiée ici seulement sur x86-64) → à exécuter sur le Mac.

## Actions
- [ ] Rejouer sur le Mac un journal produit sous Linux (voir G2, §7).
