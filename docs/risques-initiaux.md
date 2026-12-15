# Analyse de risques initiale (SEC-11) — BROUILLON

> Trame ISO 12100 (identification des phénomènes dangereux) ; ISO 13482 et ISO 13849-1 seulement consultées. **Aucune certification n'est visée** et ce document ne remplace pas une analyse faite avec la mécanique réelle du robot (DO-3, DO-10 encore ouvertes). Chaque ligne doit être reliée à une exigence **testée** avant G4a.

| ID | Phénomène dangereux | Situation | Conséquence | Exigences liées | Vérification prévue |
|---|---|---|---|---|---|
| H-01 | Chute du robot (perte d'équilibre) | marche, pente, choc | coups, écrasement, casse | ROB-03, SEC-03, SEC-04, SEC-08 | SC-13, essais 4a/4b |
| H-02 | Collision avec une personne ou un animal | déplacement autonome | choc, pincement | SEC-02, SEC-09, EXE-03 (classe 1) | SC-13, injection de pannes |
| H-03 | Comportement à puissance coupée | arrêt d'urgence, coupure d'alimentation | chute libre ou pattes qui lâchent | SEC-05, SEC-06, DO-3 | analyse SEC-06, G4a |
| H-04 | Pincement / cisaillement aux articulations | manipulation, nettoyage, essais | blessure | limites de couple SEC-02 ; mécanique (hors périmètre) | spec mécanique |
| H-05 | Commande aberrante issue de la cognition | bug, sortie d'IA, état affectif extrême | mouvement dangereux | SEC-02, SEC-07, AFF-06, EXE-09 | SC-10 (1 M de commandes), fuzzing AFF |
| H-06 | Perte de la cognition en marche | plantage, blocage | robot non piloté | SEC-04, ROB-03, FIA-01 | SC-9 |
| H-07 | Batterie : surchauffe, sous-tension, incendie | charge, effort prolongé | brûlure, incendie | SEC-02, SEC-08, FIA-01, PRF-05 | essais énergie (spec robot) |
| H-08 | Accès distant malveillant ou téléopération | réseau | prise de contrôle | CYB-01 à CYB-04 | tests CYB, revue |
| H-09 | Perception fausse (occlusion, capteur en panne) | mouvement près d'obstacles | collision | PER-02, PER-06, MON-05, FIA-01 | SC-4, SC-7 |
| H-10 | Atteinte à la vie privée | caméras et micros allumés | fuite de données personnelles | PRV-01 à PRV-04 | tests PRV, DO-8 |
| H-11 | Surchauffe des actionneurs | effort prolongé | brûlure, arrêt brutal | SEC-02, SEC-08 | essais thermiques |
| H-12 | Arrêt d'urgence inaccessible ou non testé | essais | impossible d'arrêter le robot | SEC-05, SEC-12 | test avant chaque session |
| H-13 | Enregistrement corrompu ou faux souvenir | coupure brutale, bug | décision fondée sur une donnée fausse | MEM-01, MEM-08, SIM-02, PLT-04 | SC-5, SC-12 ; journal ACAILOG (CRC) |

## Reste à faire
- Relier chaque ligne à une mesure de réduction du risque **et** à un test (colonne « Vérification » = test réel, pas intention).
- Compléter avec la spécification du robot : masse, vitesse maximale, énergie cinétique des pattes, environnement (DO-10).
- Décider la politique d'arrêt de protection (DO-3) : elle conditionne H-01 et H-03.
