# ADR-P4a-01 — Politique de l'ARRÊT DE PROTECTION (DO-3)

**Statut** : Proposé — décision de l'opérateur requise avant 4a (cahier §13) · **Date** : 2026-11-24 · **Numérotation provisoire** (P0 n'a pas encore attribué les numéros d'ADR).

## Contexte
L'ARRÊT DE PROTECTION coupe la puissance (SEC-03). Ce qui arrive ensuite à un robot dépend de la mécanique : réversibilité
des actionneurs, présence de freins ou de verrouillages, énergie stockée. Couper brutalement peut faire tomber le robot (cahier
§3, point 3), d'où l'existence de l'ARRÊT CONTRÔLÉ. L'analyse SEC-06 (puissance coupée) n'est pas faite.

## Décision (provisoire, valable pour le banc robot suspendu uniquement)
`protection_policy = 1` : **couper la puissance et engager le frein à manque de tension s'il existe** (`brake_engage`),
sans amortissement. La politique est un paramètre signé du bloc (0 roue libre · 1 couper+freiner · 2 couper+amortir · 3 les deux),
changeable sans toucher au code. Les sorties `brake_engage` / `damp_enable` sont sans effet si le matériel n'a ni frein ni
amortissement.

## Options considérées
| Option | Avantage | Inconvénient |
|---|---|---|
| 0 roue libre | simple | chute libre des pattes, pincements |
| **1 couper + freiner** | retient la charge si frein à manque de tension | dépend d'un frein ; blocage brutal possible |
| 2 couper + amortir | chute freinée sans frein mécanique | couple d'amortissement dépend de la vitesse, nul à l'arrêt |
| 3 les deux | cumule | complexité, à valider |
| descente autonome par A3 | pas de chute | A3 devrait détenir l'autorité sur les actionneurs : **non implémenté**, change l'architecture (§5.2) |

## Conséquences
* Silence de la locomotion (> 50 ms) → ARRÊT DE PROTECTION (pas d'arrêt contrôlé autonome), conformément à l'alternative
  autorisée par SEC-04 tant que A3 n'a pas d'autorité sur les actionneurs.
* **SEC-06 reste ouverte** et conditionne la marche libre (gabarit : `docs/validation/SEC-06-analyse-puissance-coupee.md`).
* Question à trancher pour les actionneurs à recrutement discret (ROB-01) : si un cliquet est présent, retient-il la charge hors
  tension, dans quel sens, et comment se déverrouille-t-il en arrêt contrôlé ? Cela peut faire de la politique 0 ou 1 un choix
  naturellement sûr — ou au contraire bloquer un membre en position dangereuse.

## Actions
Renseigner SEC-06 · décider la politique · mesurer le délai de coupure (B-03, B-07) · relire cet ADR avant 4b.
