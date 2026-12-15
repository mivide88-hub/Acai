# ADR-0011 : trigonométrie déterministe (`platform/detmath.hpp`)

**Statut :** Proposé  
**Date :** 2026-12-11  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** PLT-10, PER-07, MON-10 ; prolonge l'ADR-0007

## Contexte
L'ADR-0007 fixe la règle : décisions en entiers, `-ffp-contract=off`, mêmes sorties sur x86-64 et arm64. P3 publie pourtant des valeurs qui passent par sin, cos et atan2 : l'azimut d'un son (direction d'arrivée déduite de l'intercorrélation de 4 micros, publiée en mrad), le cap d'un son pour l'attention, la scène sonore synthétique des tests. Les fonctions transcendantes de la libm ne sont pas spécifiées au bit près : on sait que glibc, la libm d'Apple et musl peuvent différer d'un dernier bit. **Cela n'a pas été observé ici** (une seule libm à disposition), c'est une propriété connue des libm, pas une mesure de ce dépôt. Un dernier bit différent change un mrad arrondi de temps en temps, donc un octet du journal, donc casse le rejeu inter-plateformes (`g3_golden`).

## Décision
- `platform/detmath.hpp` fournit `det_sin`, `det_cos`, `det_atan2`, `to_mrad` avec **les seules opérations + − × ÷ et `sqrt`**, exactes en IEEE 754 : identiques au bit près partout où le code est compilé sans multiply-add fusionné.
- Réduction d'angle par soustraction de multiples de 2π (domaine |x| ≤ 10⁴ rad ; hors domaine ou non fini : 0), série de Taylor jusqu'à r¹⁷ sur [−π/2, π/2] (erreur < 5·10⁻¹⁴), arc tangente par deux réductions de moitié d'angle puis série.
- Le modèle temporel n'emploie pas `exp()` : l'amortissement de la vitesse utilise un développement de Padé.
- La libm n'est utilisée que **pour vérifier**, dans les tests (`test_detmath.cpp` : erreur mesurée < 10⁻¹² contre la libm sur le domaine d'usage, toutes les orientations, les axes, les symétries, et un condensat gelé des résultats).
- Aucun code qui produit une valeur publiée, journalisée ou comparée n'appelle `std::sin`, `std::cos`, `std::atan2`, `std::exp`, `std::log`, `std::pow`, `std::tan` ni `std::hypot` : un test balaie les sources et échoue si l'un d'eux y apparaît.

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| libm + tolérance dans les comparaisons | trivial | la comparaison du journal est **à l'octet** (ADR-0007) ; une tolérance la rend sans objet |
| tables et CORDIC en entiers | aucun flottant | plus de code et de tables à valider ; inutile : + − × ÷ et sqrt sont exacts en IEEE 754 |
| `detmath` (retenu) | court (60 lignes), testé contre la libm, mêmes octets partout | un peu plus lent que la libm (non mesuré isolément ; compris dans le budget audio mesuré, 13 sur 40 millicœurs au pire) |

## Conséquences
Toute nouvelle fonction mathématique dans le chemin des décisions doit être écrite avec les mêmes opérations, ou être vérifiée au bit près ailleurs. Le domaine limité (|x| ≤ 10⁴ rad) convient aux angles du robot (quelques tours) ; une entrée absurde donne 0 plutôt qu'un comportement indéfini.

**Piège constaté.** Ce « 0 » est silencieux. Il a faussé le banc sonore de P3 sans être vu : la scène synthétique passait à `det_sin` une phase 2π·f·t qui dépasse 10⁴ rad après 0,8 s à 2 kHz et après 16 s à 100 Hz, si bien qu'un ton long se taisait et que le ronflement du fond disparaissait. C'est la mutation M36 qui l'a révélé (`tools/mutation_p3.py`). Règle : **tout appelant dont l'angle croît avec le temps réduit sa phase lui-même, en tours** (`cycles − floor(cycles)`, exact), avant d'appeler `det_sin` ; la scène le fait (`sound_detail::sin_phase`), et un test vérifie que le fond et un ton ont la même énergie au bout de 30 s qu'au début. Les angles du robot (cap, azimut) ne dépassent pas quelques tours et ne sont pas concernés ; la phase de marche du banc d'équilibre (2π × 2,2 Hz × t) reste sous 10⁴ rad pendant 12 minutes de simulation, soit plus de dix fois la durée des scénarios (≤ 60 s) : limite connue du banc, non corrigée.

## Actions
- [ ] Exécuter sur le Mac (arm64, clang) `detmath_results_are_bit_identical_to_the_frozen_digest` et `g3_golden` : c'est la preuve que les octets sont les mêmes (**non vérifié ici**, GCC 13 sur x86-64 seulement).
