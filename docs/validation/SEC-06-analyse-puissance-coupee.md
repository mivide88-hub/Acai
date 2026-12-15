# SEC-06 — analyse du comportement à puissance coupée (gabarit à compléter)

> Exigence : *« Le comportement du robot à puissance coupée (chute, amortissement, frein, verrouillage mécanique) est analysé,
> documenté et accepté avant toute marche libre. »* (M · A · P4). Cette analyse **dépend de la mécanique du robot**, hors du
> périmètre de ce document : elle ne peut pas être faite à partir du logiciel. Ce gabarit fixe ce qu'il faut renseigner.
> Elle décide la politique DO-3 (ADR-P4a-01) et conditionne le passage de 4a à 4b/4c.

## 1. Données d'entrée (à renseigner)

| Donnée | Valeur | Source |
|---|---|---|
| Masse totale, masse par patte | | |
| Hauteur du centre de masse (posé, suspendu) | | |
| Course et vitesse maximales des articulations | | |
| Type d'actionneur par articulation : réversible / irréversible / **à cliquet** / à recrutement discret | | |
| Frein à manque de tension ? couple de maintien | | |
| Amortissement par court-circuit des phases possible ? couple de freinage vs vitesse | | |
| Énergie stockée (ressorts, pneumatique, inertie) | | |
| Délai coupure : détection → `power_allow` → contacteur (mesuré B-03/B-07) | | |

Si des actionneurs à cliquet ou à recrutement discret sont retenus, répondre explicitement : le cliquet retient-il la charge à
puissance coupée ? dans quel sens ? comment (et avec quelle énergie) se déverrouille-t-il en arrêt contrôlé ? un niveau de
recrutement peut-il se perdre à la coupure ?

## 2. Scénarios à analyser

| Scénario | Question | Grandeurs à calculer | Critère d'acceptation (à fixer par l'opérateur) |
|---|---|---|---|
| S-A robot suspendu (banc, 4a) | que font les pattes à la coupure ? | énergie de chute d'une patte E = m·g·h, vitesse d'impact, risque de pincement | aucune blessure possible par la procédure de banc ; mains hors zone |
| S-B robot posé, longe ou harnais (4b) | le corps s'affaisse-t-il ? à quelle vitesse ? | énergie du corps, course d'affaissement, effort dans la longe | descente amortie ≤ … m/s ; longe dimensionnée |
| S-C marche libre (4c) | chute possible à pleine vitesse ? | énergie cinétique + potentielle, zone d'essai | zone d'essai contrôlée ; politique de coupure acceptée |

## 3. Décision DO-3 liée

Politique retenue (`protection_policy` : 0 roue libre, 1 couper + freiner, 2 couper + amortir, 3 les deux) : …
Descente contrôlée autonome par A3 : **non implémentée** (exigerait que A3 détienne l'autorité sur les actionneurs) ; à décider
séparément (DO-3, DO-2).

## 4. Acceptation

Analyse réalisée par : … le : … — acceptée par : … le : … — documents joints : …
**Aucune commande de la cognition n'atteint un actionneur réel en marche libre tant que cette analyse n'est pas acceptée.**
