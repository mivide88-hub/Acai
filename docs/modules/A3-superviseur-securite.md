# Fiche de module — A3 superviseur de sécurité (QUA-03)

| | |
|---|---|
| **Rôle** | Garantir que la cognition **propose** et que la sécurité **dispose** (PRN-2) : filtrer toute commande vers les actionneurs, surveiller les battements et les mesures propres, décider de l'état de sécurité, couper la puissance. |
| **Phase / porte** | P4a / G4a (SEC-01 à SEC-08) ; livre aussi SEC-10 (boîte noire), CYB-02 (liaison), PLT-02 (horloge). |
| **Code** | `robot/safety-firmware/` (C11, sans allocation, sans OS) — `sv_supervisor`, `sv_filter`, `sv_params`, `sv_link`, `sv_blackbox`, `sv_crc32`, `sv_hmac`. |
| **Données possédées** | état de sécurité, défauts actifs et verrouillés, dernier ordre filtré, boîte noire. **Seul écrivain** : A3 (PRN-4). Les autres modules ne reçoivent que des états publiés. |
| **Entrées** | `sv_inputs_t` à chaque tick (arrêt d'urgence 2 canaux, acquittement, clé d'épreuve, retour de contacteur, mesures propres) ; trames CMD, HB_COG, REQ_STATE, REQ_RECOVER, SYNC. |
| **Sorties** | `sv_outputs_t` (état, `power_allow`, frein, amortissement, commande filtrée valide ou neutre, `wdt_ok`, `status_due`) ; trames STATUS (≥ 100 Hz) et EVENT. |
| **Budget** | tick 1 kHz ; RAM et flash : voir `docs/validation/host-report.md` (mesurés) ; pire cas du tick **à mesurer sur cible** (port/README.md §3). |

## États (SEC-03)

`NOMINAL` < `RESTREINT` < `ARRÊT CONTRÔLÉ` < `ARRÊT DE PROTECTION`. Au démarrage : **ARRÊT DE PROTECTION**, puissance coupée.

| Transition | Condition | Qui décide |
|---|---|---|
| vers un état plus restrictif | un défaut actif l'exige, **ou** demande REQ_STATE plus restrictive | A3, immédiate (même tick), jamais refusée |
| PROTECTION → ARRÊT CONTRÔLÉ | acquittement **physique** (relâché ≥ 100 ms, puis maintenu ≥ 300 ms, une impulsion par appui) ; arrêt d'urgence relâché ; battement de locomotion présent ; aucun défaut actif ou verrouillé encore vrai (retour de contacteur cohérent compris) | A3 |
| ARRÊT CONTRÔLÉ → RESTREINT | REQ_RECOVER récente (< 500 ms) ; défauts exigeant ≤ RESTREINT depuis ≥ 2 s ; robot immobile et stable depuis ≥ 500 ms | A3 sur demande de l'exécutif |
| RESTREINT → NOMINAL | REQ_RECOVER récente ; aucun défaut depuis ≥ 2 s ; **épreuve de l'arrêt d'urgence faite** (si `require_estop_proof`) | A3 sur demande de l'exécutif |

Le logiciel hôte ne peut **jamais** relâcher l'état ; une demande de remontée est une demande, vérifiée ici, d'un cran à la fois
(l'exécutif revalide buts et intentions avant de la formuler : EXE-07). On ne repart jamais directement en NOMINAL.
Un arrêt contrôlé non terminé (robot non immobilisé) en 5 s passe en ARRÊT DE PROTECTION (`CS_TIMEOUT`).

## Défauts et valeurs initiales (profil banc/robot suspendu — NON calibrées)

| Défaut | État visé | Antirebond | Seuil d'exemple |
|---|---|---|---|
| `ESTOP` | PROTECTION | 0 | canal appuyé, boucle ouverte |
| `ESTOP_DISCREPANCY` | PROTECTION | 50 ms | canaux discordants |
| `LOCO_SILENT` | PROTECTION | immédiat | aucune trame CMD fraîche depuis > 50 ms (SEC-04) |
| `COG_SOFT` / `COG_HARD` | RESTREINT / CONTRÔLÉ | immédiat | battement muet > 500 ms / > 5 s (SEC-04) |
| `CMD_INVALID` | CONTRÔLÉ | — | 5 trames de commande rejetées d'affilée |
| `OVERCURRENT_HARD` / `_SOFT` | PROTECTION / RESTREINT | 3 ms / 200 ms | 25 A / 12 A |
| `OVERTEMP_CRIT` / `_WARN` | CONTRÔLÉ / RESTREINT | 5 ms / 100 ms | 85 °C / 70 °C |
| `UNDERVOLT_CRIT` / `_WARN` | CONTRÔLÉ / RESTREINT | 10 ms / 100 ms | 20 V / 22 V |
| `SHOCK` | PROTECTION | 2 ms | 60 m/s² |
| `TILT_HARD` / `_SOFT` | PROTECTION / CONTRÔLÉ | 5 ms / 10 ms | 0,9 rad ou 8 rad/s / 0,45 rad |
| `MEAS_INVALID` | CONTRÔLÉ | 50 ms | capteur absent, saturé ou NaN |
| `POWER_FB` | PROTECTION | immédiat | contacteur soudé, puissance qui ne monte pas, coupure d'urgence trop lente |
| `PARAMS`, `INTERNAL`, `CS_TIMEOUT` | PROTECTION | — | paramètres absents ou falsifiés ; tick > 5 ms, horloge qui recule, état corrompu ; arrêt non terminé |

Les défauts dont la cible est l'ARRÊT DE PROTECTION sont **verrouillés** jusqu'à l'acquittement physique. **SEC-08** : le
validateur de paramètres refuse tout jeu où `antirebond + 2 ticks > 20 ms` pour les quatre seuils durs (sur-courant,
sur-température critique, choc, perte d'équilibre) ; avec les valeurs d'exemple la détection prend 2 à 5 ms en simulation.

## Filtre de commande (SEC-02)

Pour chaque articulation, selon son type (position, vitesse, effort, **niveaux discrets de recrutement**) : saturation de la
consigne à l'intérieur des butées utiles (marge configurable), limitation de la variation de consigne (≤ vitesse × 20 ms),
plafonds de vitesse et d'effort = maximum configuré × facteur de l'état × déclassement linéaire en température × déclassement
linéaire en sous-tension, annulation de toute poussée dans une butée, budget de puissance du corps (Σ effort × vitesse ≤ budget
de l'état, tous les efforts mis à l'échelle). Une trame incohérente (mode ≠ type configuré, nombre d'articulations, péremption,
valeur non finie, aucune référence) est **rejetée** : A3 tient la dernière consigne acceptée, resserrée sous l'état courant, ou
une commande neutre. La commande transmise est **re-resserrée à chaque tick** sous l'enveloppe du moment.
Limite connue (DO-7) : A3 ne reconstruit pas la vitesse du corps en m/s ; la vitesse est bornée indirectement par les plafonds
articulaires et le budget de puissance.

## Modes dégradés (PRN-8)

| Situation | Comportement |
|---|---|
| paramètres absents ou falsifiés | ARRÊT DE PROTECTION définitif, freinage selon repli, `PARAMS_OK = 0` dans l'état |
| capteur invalide | échelle conservatrice (`meas_invalid_scale`) puis ARRÊT CONTRÔLÉ à 50 ms |
| stockage de la boîte noire occupé ou en erreur | l'écriture attend ou est abandonnée et comptée ; la boucle de sécurité n'est jamais bloquée |
| tick en retard / horloge qui recule / état corrompu | défaut interne verrouillé ; le chien de garde n'est plus rafraîchi si le canari est détruit |
| aucune trame | silence locomotion → PROTECTION ; silence cognition → RESTREINT puis CONTRÔLÉ |

## Paramètres

Bloc binaire scellé HMAC-SHA256, disposition définie par `sv_params_fields.def` (source unique C/Python), validé au chargement
(cohérence, bornes SEC-04 et SEC-08). Aucun message ne peut le modifier. Outil : `tools/params_tool.py`
(`genkey`, `template`, `pack`, `verify`, `show`). Le gabarit fourni est un **exemple non calibré**.

## Tests et métriques

Voir `docs/validation/host-report.md` (généré) : tests unitaires et de scénarios, propriétés et fuzzing (SC-10 : 1 000 000
commandes adverses ; marche aléatoire de la machine à états : 2 000 000 pas ; liaison : 1 000 000 trames), contrôle par
mutation (30 défauts injectés), couverture de lignes (≥ 96 % par fichier), inspection SEC-01.
