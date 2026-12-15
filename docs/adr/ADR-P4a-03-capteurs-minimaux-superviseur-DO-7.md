# ADR-P4a-03 — Capteurs propres au superviseur (DO-7)

**Statut** : Proposé — avant 4a · **Date** : 2026-11-24

## Contexte
SEC-01 impose que A3 ne dépende ni du calculateur principal ni d'un système généraliste ; SEC-08 exige la détection de
sur-courant, sur-température, choc et perte d'équilibre. La proposition du cahier (IMU, position et courant par articulation,
caméra de profondeur, micros, batterie, température) mélange capteurs de cognition et capteurs de sécurité.

## Décision proposée
A3 lit **lui-même** : une IMU dédiée, le courant et la température par articulation (chaînes indépendantes des pilotes), la
position/vitesse articulaires (lecture indépendante), la tension de bus, le retour de contacteur, les deux canaux d'arrêt
d'urgence. Caméra, profondeur, micros restent à la perception (B) ; A3 n'en dépend pas (SEC-09, réduction de risque
non certifiée, est hors de ce périmètre).

## Conséquences
* Pas d'estimation de la vitesse du corps (m/s) dans A3 : la vitesse est bornée indirectement (plafonds articulaires + budget
  de puissance). Une estimation indépendante est possible plus tard, sans changer l'interface.
* Exigences chiffrées des capteurs : `docs/hardware/A3-exigences-materielles.md`.
* Seuils d'exemple (choc 60 m/s², inclinaison 0,45/0,9 rad) **à calibrer** : un robot à pattes produit des chocs d'appui
  importants ; en 4b/4c calibrer sur des enregistrements de marche avant de durcir.

## Actions
Valider le choix des capteurs · calibrer les seuils en 4b · intégrer les mesures dans le port (`port_sample`).
