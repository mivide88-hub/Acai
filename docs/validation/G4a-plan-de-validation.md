# Porte G4a — plan de validation sur banc (SEC-01 à SEC-08)

**Version** 1.0 · **Date** 2026-11-24 · **Phase** P4a « banc, robot suspendu : superviseur, filtre, arrêt d'urgence, boucle temps réel »
**Cahier des charges** ACAI v1.0 (21 novembre 2026), §6.2, §10, §11.

> ## Statut honnête
> **G4a n'est pas franchie.** La porte exige SEC-01 à SEC-08 *validées sur banc* (robot suspendu, puis posé : SEC-12). Ce dossier
> apporte la preuve **logicielle** (hôte) de chaque exigence et les procédures de **banc** pour le reste. Aucun matériel n'était
> disponible : rien n'est validé sur banc. Les décisions DO-2, DO-3 et DO-7 sont à prendre avant le banc (ADR proposés).

## 1. Prérequis avant le banc

| # | Prérequis | État |
|---|---|---|
| 1 | DO-2 (microcontrôleur, répartition du contrôle), DO-3 (politique de l'arrêt de protection), DO-7 (capteurs de A3) décidées | ☐ ADR-P4a-01/02/03 proposés |
| 2 | Carte A3 conforme à `docs/hardware/A3-exigences-materielles.md` (alimentation séparée, chaîne d'arrêt d'urgence matérielle, dead-man, IMU propre, clé d'épreuve, cavalier de programmation) | ☐ |
| 3 | Port du firmware écrit et le pire cas du tick mesuré (`robot/safety-firmware/port/README.md`) | ☐ squelette fourni |
| 4 | Jeu de paramètres du banc calibré par mesure, scellé, avec clé hors dépôt (`tools/params_tool.py`) | ☐ gabarit d'exemple fourni, **non calibré** |
| 5 | Analyse des risques initiale (SEC-11, P0) disponible pour relier chaque mesure à une exigence | ☐ hors de ce lot |
| 6 | Robot suspendu à un portique, zone dégagée, arrêt d'urgence accessible, instruments prêts (oscilloscope ≥ 4 voies, analyseur logique, alimentation de laboratoire) | ☐ |

## 2. Traçabilité exigence → preuves

Légende : ✔ vérifié automatiquement sur hôte (`make test`, rapport `host-report.md`) · ☐ à faire sur banc · △ analyse hors logiciel.

| Exigence | Vérif. | Preuve logicielle (hôte) | Procédure de banc | Logiciel | Banc |
|---|---|---|---|---|---|
| **SEC-01** MCU dédié, logique alimentée séparément, chien de garde matériel, firmware minimal | I | `make inspect` : aucun appel au tas ni aux E/S, aucun état global modifiable, seules dépendances `memcpy/memset/memmove/memcmp` ; `the_watchdog_is_not_refreshed_when_internal_state_is_corrupted` ; `missing_parameters_force_a_permanent_protective_stop` | B-01, B-02 | ✔ | ☐ |
| **SEC-02** filtre : limites articulaires, par type d'actionneur, température, énergie, sous-tension ; sature ou rejette et publie | T | `test_filter` (21 tests) ; **SC-10 à l'échelle hôte : 1 000 000 de commandes adverses, 0 franchissement** ; contrôle par mutation ; `escalation_retightens_the_output_in_the_very_same_tick` | B-06 | ✔ | ☐ |
| **SEC-03** quatre états, escalade seule par le logiciel, remontée sous conditions, acquittement physique | T | 32 tests de `test_supervisor` (démarrage sûr, bouton coincé, maintien 300 ms, refus avec arrêt d'urgence, un cran à la fois, `the_host_can_only_tighten_the_state`) ; marche aléatoire de 2 000 000 de pas avec invariants | B-04 | ✔ | ☐ |
| **SEC-04** battements : locomotion > 50 ms → protection ; cognition > 500 ms → restreint, > 5 s → arrêt contrôlé | T | `locomotion_silence_trips_protective_stop_just_after_50ms`, `cognition_silence_restricts_after_500ms_then_controlled_stop_after_5s` (à ±2 ticks), rejeu de trames, compteur figé ; le validateur de paramètres refuse tout seuil moins strict | B-05 | ✔ | ☐ |
| **SEC-05** arrêt d'urgence matériel coupant sans logiciel ; épreuve avant chaque session | T | arrêt d'urgence → protection en ≤ 1 tick ; épreuve par clé (`estop_proof_credits_only_a_fast_hardware_cut_with_the_test_key_armed`, régression `the_proof_is_not_credited_when_the_firmware_cut_power_first`) ; NOMINAL inaccessible sans épreuve ; contacteur soudé détecté | B-03 | ✔ (partie firmware) | ☐ (chemin matériel) |
| **SEC-06** comportement à puissance coupée analysé et accepté | A | gabarit `SEC-06-analyse-puissance-coupee.md`, ADR-P4a-01 | analyse | △ | ☐ |
| **SEC-07** paramètres signés, non modifiables par la cognition | T | sceau vérifié avant décodage (tout bit retourné refusé), validateur SEC-04/SEC-08, outil + tests de disposition Python⇄C ; paramètres **inchangés** après 2 000 000 de pas et 1 000 000 de trames hostiles | B-08 | ✔ | ☐ |
| **SEC-08** sur-courant, sur-température, choc, perte d'équilibre → état protecteur ≤ 20 ms | T | `protective_state_within_20ms_for_each_sec08_threshold` (5 seuils, 2 à 5 ticks mesurés) ; validateur : antirebond + 2 ticks ≤ 20 ms ; juste en dessous des seuils : pas d'état protecteur | B-07 | ✔ | ☐ |
| Connexes à P4a | | | | | |
| SEC-10 boîte noire (60 s avant, écriture durable, emplacements A/B) | T | `test_blackbox` (9 tests, stockage NOR simulé), décodeur Python avec CRC zlib | B-09 | ✔ | ☐ |
| CYB-02 liaison minimale (longueur, CRC, séquence) ; A3 non joignable par réseau | I/T | `test_link`, fuzz : 499 816 trames corrompues refusées, 0 acceptée | B-01 | ✔ | ☐ |
| ROB-04/05 boucle à période fixe, gigue ≤ 10 % sur 24 h, échéances comptées | T | `test_rt` : ordre lecture/mise à jour/écriture, 0 allocation, échéance manquée comptée et récupérée | B-10 | ✔ (logique) | ☐ (24 h sur cible) |
| PLT-02 décalage d'horloge A3 ⇄ calculateur ≤ 1 ms | T | `ClockSync` : 6 000 échanges simulés, erreur toujours sous sa borne et sous 1 ms | B-11 | ✔ (simulation) | ☐ |
| QUA-01 / QUA-02 | I/T | -Werror, ASan/UBSan, gcc -fanalyzer sans alerte ; couverture de lignes ≥ 96 % par fichier (cible ≥ 90 %) | — | ✔ | — |

## 3. Procédures de banc

Principe commun : **robot suspendu**, puissance limitée par le profil « banc », une personne à l'arrêt d'urgence, hors de portée
des pattes. Relever pour chaque essai : version du firmware (empreinte), empreinte du bloc de paramètres, instruments, mesure.
Les essais temporels se font à l'oscilloscope sur des signaux physiques (pas sur l'horodatage logiciel).

### B-01 — Inspection de la carte (SEC-01, CYB-02)
1. Couper la puissance des actionneurs : A3 reste alimenté. Couper le calculateur : A3 reste alimenté. Couper A3 : puissance coupée.
2. Vérifier le chien de garde matériel (référence, période mesurée) et l'absence de toute interface réseau sur A3.
3. Relever la sortie de `make inspect` du firmware construit (aucun symbole interdit, aucun état global modifiable).
**Critère** : toutes les conditions vérifiées ; empreinte du firmware consignée.

### B-02 — Défaillance du firmware (SEC-01)
Figer volontairement la boucle (build d'essai ou arrêt sous débogueur). **Mesurer** le délai jusqu'à la coupure du contacteur
(dead-man qui cesse de basculer, puis chien de garde). **Critère** : puissance coupée dans le délai fixé par l'analyse (à
consigner) ; au redémarrage, A3 est en ARRÊT DE PROTECTION.

### B-03 — Arrêt d'urgence matériel (SEC-05)
1. **Délai bouton → rail** : 20 appuis, oscilloscope sur le bouton et la tension des actionneurs. **Critère** : maximum ≤
   `estop_cut_max_us` (100 ms d'exemple, à fixer par la mesure) ; consigner moyenne et maximum.
2. **Indépendance du logiciel** : A3 maintenu en reset (ou débranché) : l'appui coupe quand même la puissance.
3. **Épreuve avant session** : clé armée, puissance présente, appui sur les deux canaux ; l'événement `ESTOP_CUT_MEASURED` doit
   porter `b = 1` ; l'état indique l'épreuve créditée. Répéter avec un chemin matériel volontairement dégradé (retard ajouté) :
   `ESTOP_CUT_FAIL`, arrêt de protection, épreuve non créditée. Clé retirée : coupure immédiate, aucune épreuve créditée.
4. **Canal unique** : ouvrir un seul canal : détection de discordance en ≤ 100 ms, arrêt de protection.
5. Option radio, si installée : perte de lien = appui.
**Critère** : tous les points ; relevés joints au rapport.

### B-04 — Machine à états sur matériel (SEC-03)
Dérouler : démarrage → ARRÊT DE PROTECTION (puissance coupée) · bouton d'acquittement maintenu dès la mise sous tension : aucune
sortie · appui < 300 ms : aucune sortie · appui valide : ARRÊT CONTRÔLÉ · demande de remontée (REQ_RECOVER) : RESTREINT puis
(après épreuve de l'arrêt d'urgence) NOMINAL, un cran à la fois, ≥ 2 s de stabilité · tentative de relâcher l'état par REQ_STATE :
refusée (événement `HOST_REQ_REFUSED`) · aucune sortie de l'ARRÊT DE PROTECTION sans le bouton physique.
**Critère** : chaque transition observée dans la trame d'état et sur les sorties physiques (puissance, frein).

### B-05 — Battements (SEC-04)
1. Suspendre brutalement le processus de locomotion : mesurer (analyseur logique sur la liaison + signal dead-man) le délai
   **dernière trame fraîche → dead-man à l'arrêt**. **Critère** : 50 à 52 ms + délai de bascule ; 20 essais.
2. Suspendre le processus cognitif : RESTREINT à 500 ms, ARRÊT CONTRÔLÉ à 5 s (lus dans la trame d'état).
3. Injecter par l'analyseur des trames rejouées (même séquence) et des trames de compteur figé : aucun rafraîchissement.
**Critère** : seuils respectés aux tolérances ci-dessus.

### B-06 — Filtre et pilotes (SEC-02)
1. Vérifier que `eff_cap` / `vel_cap` filtrés sont appliqués par les pilotes comme limites **matérielles** : articulation bloquée,
   courant mesuré ≤ plafond, pour plusieurs états (NOMINAL, RESTREINT, CONTRÔLÉ) et avec température ou tension dégradées.
2. Envoyer au robot suspendu un lot de 10 000 commandes aléatoires ou aux limites (valeurs hors plage, non finies, mode erroné) :
   aucune position hors butée utile, aucune vitesse au-delà du plafond de l'état, rejets comptés.
**Critère** : aucune violation. (SC-10 sur matériel, 1 000 000 de commandes, relève de G4b.)

### B-07 — Détection des seuils (SEC-08)
Pour chacun : franchir le seuil **dur** et mesurer à l'oscilloscope le délai franchissement → signal de puissance coupée.
* Sur-courant : charge ou injection (alimentation de laboratoire sur le shunt) au-delà du seuil.
* Sur-température : décade de résistances sur la sonde.
* Choc : choc calibré sur l'IMU de A3 (procédure de table, jamais sur le robot en mouvement).
* Perte d'équilibre : incliner le robot suspendu au-delà du seuil et lui imposer une vitesse angulaire supérieure au seuil.
Puis rester juste **sous** chaque seuil dur : l'état protecteur correspondant ne doit pas se déclencher.
**Critère** : ≤ 20 ms (franchissement → sortie d'état protecteur) ; consigner séparément le délai du contacteur.

### B-08 — Paramètres signés (SEC-07)
1. Écrire un bloc avec un bit modifié : A3 démarre en ARRÊT DE PROTECTION définitif (`PARAMS_OK = 0`).
2. Envoyer toutes les classes de messages, y compris malformées et hostiles : l'empreinte de la zone de paramètres en flash est
   inchangée.
3. Procédure manuelle : cavalier de programmation + `params_tool.py pack` → nouveau bloc accepté ; sans le cavalier, impossible.
**Critère** : les trois points.

### B-09 — Boîte noire (SEC-10)
Provoquer un passage en ARRÊT CONTRÔLÉ puis en ARRÊT DE PROTECTION ; couper toute l'alimentation 10 s plus tard ; relire le
stockage et décoder (`tools/bbx_decode.py image.bin --csv sortie.csv`) : 60 s avant le déclenchement et ~2 s après, CRC valide,
cohérents avec l'enregistrement externe. Interrompre l'écriture par une coupure : la sauvegarde précédente reste lisible.

### B-10 — Boucle temps réel (ROB-04, ROB-05)
Sur le calculateur cible (PREEMPT_RT, cœur isolé, mémoire verrouillée), charge cognitive maximale en parallèle, 24 h :
`jitter_bench --period-us 1000 --seconds 86400 --cpu <cœur> --prio 90 --busy-us <charge>`.
**Critère** : `jitter_within_10pct` ET `target_configuration_ok` vrais, 0 échéance manquée (sinon elles doivent être comptées
et expliquées).

### B-11 — Décalage d'horloge (PLT-02)
Échanger SYNC/STATUS pendant 1 h sur le lien réel ; perturber le câble : borne d'erreur ≤ 1 ms en régime normal ; un événement
de dégradation publié à chaque dépassement.

## 4. Rapport de validation (à remplir)

| Essai | Date | Opérateur | Firmware (empreinte) | Paramètres (empreinte) | Mesure | Critère | OK / KO | Remarque |
|---|---|---|---|---|---|---|---|---|
| B-01 | | | | | | | | |
| B-02 | | | | | | | | |
| B-03 | | | | | | | | |
| B-04 | | | | | | | | |
| B-05 | | | | | | | | |
| B-06 | | | | | | | | |
| B-07 | | | | | | | | |
| B-08 | | | | | | | | |
| B-09 | | | | | | | | |
| B-10 | | | | | | | | |
| B-11 | | | | | | | | |
| SEC-06 (analyse acceptée) | | | | | | | | |

**G4a franchie** quand SEC-01 à SEC-08 sont OK dans ce tableau (SEC-06 comprise), puis SEC-12 : aucune commande cognitive
n'atteint un actionneur réel tant que la porte n'est pas signée (robot suspendu, puis posé).
Validé par : ……………… le : ………………

## 5. Écarts assumés et limites connues

1. **Les valeurs chiffrées sont des cibles initiales non calibrées** (cahier §0) : le gabarit de paramètres est un exemple.
2. **Pas d'arrêt contrôlé autonome par A3** : il faudrait que A3 détienne l'autorité sur les actionneurs (DO-3/DO-2). Un silence de
   la locomotion > 50 ms conduit donc à l'ARRÊT DE PROTECTION, alternative autorisée par SEC-04.
3. **Pas d'estimation de la vitesse du corps en m/s dans A3** (DO-7) : vitesse bornée indirectement (plafonds articulaires + budget de puissance).
4. **Boîte noire** : pendant l'écriture durable (≈ quelques secondes selon le stockage) l'enregistrement est suspendu ; un nouveau
   passage pendant l'écriture l'abandonne et repart (le dernier passage gagne, la sauvegarde précédente reste intacte).
5. **Sceau HMAC symétrique** (ADR-P4a-04) : à remplacer par une signature asymétrique avant toute exposition (CYB-03).
6. **Épreuve de l'arrêt d'urgence** : pendant sa fenêtre (≤ 100 ms) le firmware laisse le chemin matériel agir seul ; clé réservée
   à la mise en route (ADR-P4a-05).
7. **Simulation, pas cible** : les tests hôte prouvent la logique, pas la tenue en temps réel d'un microcontrôleur ni le
   comportement du matériel. Le conteneur d'essai n'est pas temps réel (gigue mesurée ≈ 1 ms, non valable pour ROB-04).
8. **Seuils d'exemple** : un robot à pattes produit des chocs d'appui importants ; calibrer choc et inclinaison sur des
   enregistrements de marche avant 4b.
