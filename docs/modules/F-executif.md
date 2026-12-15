# Fiche de module — F : exécutif (`executive/`)

Modèle : `docs/fiche-module-modele.md` (QUA-03). Exigences : EXE-01 à EXE-09, LAN-04 (volet « pourquoi »), PLT-04, PRF-02.

| Rubrique | Contenu |
|---|---|
| Rôle | Seul émetteur de commandes : choisit quoi poursuivre (buts), dans quel mode, le fait exécuter par la locomotion au moyen d'actions annulables, consigne et explique chaque décision. |
| Données possédées | états des buts (arbitre), mode courant, registre de décision, plan en cours, faits (batterie, sécurité, vision, personne, arrêt humain, verrous d'énergie et de température), contraintes actives. |
| Entrées | `Tick`, `BatteryState`, `SafetyStatus`, `HumanOrder`, `GoalProposal`, `ActionFeedback`, `CommandAck`, `ModuleHealth` (modules `perception*`), `Observation` (présence d'une personne). |
| Sorties | `GoalState`, `Decision`, `ModeTransition`, `CognitionHeartbeat`, `ActionRequest`, `ActionCancel`, `LocomotionCommand`, `SafetyRequest`, `ModuleHealth` ; service `/executive/explain`. |
| Budget | mesuré (1 cœur x86-64, `-O2`) : pas simulé de 10 ms complet (exécutif + attention + soi + simulateur) p50 0,0001 ms, p99 0,05 ms, max 1,6 ms sur 20 000 pas ; pas le plus long autour de la réaction SC-8 : 0,08 ms. Mémoire : registre borné (4096 décisions), 64 buts, boîte aux lettres de 1024 messages. |
| Modes dégradés | **normal** : tick 10 Hz. **ralenti** : jamais délesté (PRF-04) ; boîte aux lettres pleine → perte du plus ancien, comptée dans `dropped_count`, santé `degraded`. **indisponible** : le compteur de `CognitionHeartbeat` se fige → A3 : RESTREINT en 500 ms, ARRÊT CONTRÔLÉ en 5 s (SEC-04). **récupération** : buts restaurés « à revalider » (EXE-07) ; registre rechargeable depuis le journal. |
| Paramètres | `ExecConfig` (voir ci-dessous) ; valeurs initiales à calibrer ; aucun n'est modifiable à chaud pour l'instant. |
| Tests | `tests/p2/test_bt.cpp`, `test_decide.cpp`, `test_scenarios.cpp` (voir G2). |
| Métriques | `ModuleHealth` « executive » à 1 Hz : `cycle_time_ns`, `queue_depth`, `dropped_count`. Compteurs `ExecStats`. |

## Composition

```
GoalProposal ─┐                                    ┌─► ActionRequest / ActionCancel ─► locomotion (A2)
HumanOrder ───┼─► règles ─► contraintes ─► ARBITRE ─┼─► LocomotionCommand (arrêt, maintien)
BatteryState ─┤            (dures)        (classe + │─► SafetyRequest ─► A3 (resserrer / remonter)
SafetyStatus ─┤                           hystérésis)└─► Decision ─► registre ─► explication
ModuleHealth ─┘                    │
                                   └─► modes (automate) ─► arbre de comportement du mode ─► exécution du plan
```

1. **Règles et contraintes** (`rules.hpp`) : verrous d'énergie (bas 30 %, critique 15 %, reprise 90 %) et de température (hystérésis), contraintes dures : `STOP_ORDER`, `SAFETY_STOP`, `SAFETY_RESTRICTED` (pas de *nouvelle* tâche dynamique), `SAFETY_LINK_LOST`, `ENERGY_UNKNOWN`, `ENERGY_CRITICAL` (abandonne), `THERMAL`, `VISION_LOST` (interdit l'exploration), `RECHARGING`. Une contrainte « qui abandonne » abandonne le but, sinon elle le suspend (il reprend si elle disparaît).
2. **Arbitre** (`goal_arbiter.hpp`) : `score = (7 − classe) × 1 000 000 + utilité`. Une classe strictement plus prioritaire passe devant tout de suite ; à classe égale, on ne change qu'après `min_commit_ms` d'engagement **et** si l'utilité dépasse de `switch_margin`. Un module interne ne peut pas se faire passer pour un humain par la classe (`origin_class_mismatch`).
3. **Recharge** : le conseil de recharge est un but interne : classe 5 avec une utilité qui monte quand la charge baisse (400 à 30 %, +10 par permille manquant : elle ne détrône l'exploration, utilité 500, qu'autour de 27 %), classe 2 (utilité 1000) sous le seuil critique. Après un échec de plan : nouvel essai après 2 s, 4 s, 8 s… (au plus 30 s).
4. **Modes** (`mode_manager.hpp`) : table exhaustive testée (64 couples) ; MISE EN SÉCURITÉ depuis tout mode ; on ne sort de DÉGRADÉ et de MISE EN SÉCURITÉ que par REPOS ; chaque transition est une `Decision` + un `ModeTransition` avec sa cause.
5. **Arbres de comportement** (`bt.hpp`) : un par mode (`default_trees_text()`), définitions validées avant chargement, exécution réactive (une précondition perdue annule l'action en cours), délais.
6. **Planificateur et exécuteur** (`planner.hpp`, `plan_executor.hpp`) : un but devient une suite d'actions annulables ; plafonds de vitesse selon l'état de sécurité ; délai d'accusé (500 ms), délai par étape.
7. **Arrêt humain** : chemin court dans le gestionnaire du message, sans planificateur, arbre ni langage : annulation du plan, commande d'arrêt (priorité 255, périmée après 2 s), demande d'arrêt contrôlé à A3, décision. Sans accusé de la locomotion : renvoi unique et escalade auprès d'A3.
8. **Explication** (`explain.hpp`) : gabarits en français construits **uniquement** depuis le registre ; chaque réponse cite la décision, ses messages d'entrée et les buts ; ce que le registre ignore est dit comme tel.

## Paramètres (`ExecConfig`)

| Nom | Défaut | Rôle |
|---|---|---|
| `battery_critical_permille` / `low` / `resume` | 150 / 300 / 900 | seuils d'énergie (hystérésis) |
| `temp_hot_c` / `temp_ok_c` | 60 / 55 | seuils thermiques |
| `min_commit_ms`, `switch_margin_permille` | 3000, 150 | hystérésis de l'arbitre |
| `sensor_stale_ms` | 3000 | un module ou une mesure muets plus longtemps sont tenus pour perdus |
| `ack_timeout_ms`, `nav_timeout_ms`, `short_action_timeout_ms` | 500, 120 000, 15 000 | délais d'action |
| `human_goal_ttl_ms` | 600 000 | âge maximal d'un ordre humain repris après un redémarrage |
| `stop_validity_ms` | 2000 | péremption de la commande d'arrêt |
| `base_pose`, `base_known`, `rest_pose` | (0, 0), oui, (0,5 ; 0) | lieux (H7) |
| `speed` | 1,0 / 0,3 / 0,5 m/s | plafonds nominal / restreint / dégradé |
| `registry_capacity`, `max_goals` | 4096, 64 | bornes mémoire |

## Adaptation à P1

Tout ce que l'exécutif lit et écrit passe par `topics.hpp`. P1 n'a pas à modifier l'exécutif :
- noms de topics différents : changer la constante ;
- mesure de batterie portée par un autre message (par exemple un état du corps) : écrire un adaptateur de 10 lignes qui republie `BatteryState` ;
- `Tick` : produit par l'ordonnanceur cognitif (PLT-08) à 10 Hz ;
- `SafetyStatus`, `CognitionHeartbeat`, `SafetyRequest` : à relier à `HB_COG`, `REQ_STATE` et `REQ_RECOVER` du protocole P4a par le pont de liaison (non écrit : voir G2, §6).

## Limites connues

Voir `docs/validation/G2.md`, §6.
