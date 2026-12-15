# ADR-0014 : bornes de la modulation affective (AFF-06) et leur vérification

**Statut :** Proposé  
**Date :** 2026-12-11  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** AFF-05, AFF-06, PRN-2, SEC-03, G3

## Contexte
AFF-06 : « aucune modulation ne relâche une limite de sécurité ni ne dépasse un budget ; vérifié par fuzzing des états affectifs ». L'affect module des **paramètres** (poids de saillance, tolérance au risque, exploration, vitesse, marge de sécurité, budget de simulation) ; il ne commande rien (AFF-05).

## Décision
1. **Un seul fichier de bornes**, `cognition/include/acai/p3/modulation.hpp` (`ModBounds`, `within_bounds`, `sanitize`), partagé par l'éditeur (affect) et par les consommateurs (attention).
2. **Deux lignes de défense qui emploient exactement les mêmes bornes** : l'éditeur n'émet que des valeurs dans les bornes, quels que soient ses états internes ; chaque consommateur applique `sanitize()` à ce qu'il reçoit (un éditeur fautif ou usurpé se voit : `within_bounds`, compteur `clamped`).
3. **Règles de contexte** (le plancher de prudence monte quand la sécurité l'exige) : état de sécurité non nominal ⇒ tolérance au risque 0, exploration 0, vitesse ≤ 700 ‰, marge ≥ 1200 (restreint) ou 1400 (autre) ; batterie basse ou inconnue (charge < 300 ‰) ⇒ exploration 0, tolérance ≤ 200, budget de simulation ≤ 300 ; besoin urgent (≥ 800) ⇒ tolérance ≤ 100.
4. **Republication immédiate** : tout ce qui resserre le contexte (batterie, sécurité, échantillon de besoin) republie la modulation dans le même message. Sans cela, sous délestage (affect à 2,5 Hz), une modulation périmée pouvait rester émise jusqu'à 400 ms après une dégradation de la sécurité : trouvé en concevant l'oracle, corrigé, couvert par un test et par une mutation.
5. **Durcissement numérique des entrées** : toute conversion flottant→entier est saturante (`sat64` ; NaN lu comme « inconnu et grand »), les positions, covariances et écarts absurdes sont **refusés et comptés** (`invalid_inputs()`) ; vérifié sous UBSan avec `float-cast-overflow`.
6. **L'oracle de G3 écrit les bornes de la spécification en littéraux**, indépendamment des constantes du code : si quelqu'un relâche une borne dans `modulation.hpp`, le fuzzing échoue (mutation kRiskMin 900 : détectée).

Bornes (millièmes ; ×1000 = ×1,0) : nouveauté 600–1600 · but 800–1300 · incertitude 700–1500 · risque **1000**–1800 · social 700–1500 · bonus de perception **0**–200 · tolérance au risque 0–600 · exploration 0–1000 · encodage mémoire 700–1300 · budget de simulation 0–1000 · vitesse 400–1000 · marge de sécurité 1000–1600. Les deux gras sont les bornes de sécurité : la prudence ne descend jamais sous 1000, la perception n'est jamais réduite.

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| bornes seulement chez l'éditeur | simple | un éditeur fautif ou usurpé passe |
| bornes seulement chez le consommateur | robuste | la dérive de l'éditeur ne se voit pas |
| les deux, mêmes bornes, un seul fichier (retenu) | l'écart se voit (`clamped`) ; une borne ne peut pas diverger | un fichier partagé : un changement touche tout le monde (voulu) |
| oracle déduit des constantes du code | pas de duplication | un code relâché relâche aussi l'oracle |

## Conséquences
Le fuzzing de G3 (1 000 000 de cas sur le noyau, 6 × 5 000 ticks de flux hostile sur le composant, 200 000 modulations forgées au consommateur, 300 000 cas de budget) est la vérification ; il se relance en moins d'une seconde. Limites : voir `docs/validation/G3.md`.

## Actions
- [ ] Calibrer les bornes (valeurs initiales) sur des essais du robot réel, sans jamais en relâcher une de sécurité.
