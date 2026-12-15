# Fiche de module — D : attention (`cognition/attention/`)

Modèle : `docs/fiche-module-modele.md` (QUA-03). Exigences : ATT-01 à ATT-04, PER-08, AFF-05/06 (P2 : interface de modulation ; **P3 : modulation réellement reçue de l'affect, bornée une seconde fois ici**), PER-07 (un son attire l'attention) et SIM-02 (l'imaginé n'oriente jamais l'attention).

| Rubrique | Contenu |
|---|---|
| Rôle | Dire ce qui compte : saillance des entités et des événements, focus borné, répartition du budget de traitement, demandes à la perception, annotation d'importance. |
| Données possédées | table des entités suivies (≤ 256), focus (≤ 3), parts de budget, version du focus. |
| Entrées | `Tick`, `Observation`, `ChangeEvent`, `GoalState` (but actif et sa cible) ; **P3 : `SoundEvent`, `AffectModulation`** et la pose du robot (`RobotPose`, par `p3::PoseTracker` branché sur `set_robot_position_provider` / `set_robot_yaw_provider`). |
| Sorties | `AttentionFocus` (état, versionné), `AttentionRequest` (vers B), `ImportanceNote` (événement). Aucune commande motrice. Inchangées en P3. |
| Budget | négligeable aux échelles testées (inclus dans la mesure de la fiche de l'exécutif). |
| Modes dégradés | entité non revue depuis 10 s : oubliée ; au-delà de 256 entités : la plus ancienne est évincée (y compris sous une inondation de sons) ; message illisible : compté (`decode_errors`), jamais fatal ; **modulation hors bornes** : ramenée dans les bornes et comptée (`modulations_clamped`) — un éditeur fautif ou usurpé se voit ; **donnée imaginée ou forgée** (observation, changement, son) : refusée par la barrière de provenance, jamais suivie ; **aucune pose reçue** : le robot est supposé à l'origine, cap 0. |
| Paramètres | `AttentionConfig` : poids des 5 composantes (250/250/150/250/100), focus 3, marge d'entrée 100, seuil de sortie 150, durée minimale 2 s, planchers de budget (perception 300, mémoire 100, simulation 50 permille), fréquence 10 à 30 Hz, résolution ×1 à ×2 ; **P3 : `sound_ttl_ms` 4000 (un son attire l'attention quelques secondes), `sound_range_m` 2,0 (distance supposée : seule la direction d'un son est connue)**. |
| Tests | `tests/p2/test_attention_self.cpp` : classement, but/incertitude/nouveauté, hystérésis du focus, budget (4000 tirages), annotation, plancher des demandes, oubli, déterminisme. **P3 : `tests/p3/test_attention_p3.cpp` (15)** : la conversion de modulation ne relâche jamais la vigilance, le budget fait toujours 1000 avec ses planchers pour toute modulation, la modulation publiée est appliquée et comptée, prudence/curiosité dans leurs bornes, un son devient une pseudo-piste à la direction entendue (qui suit le cap du robot), classement des sons, un son s'estompe, ses identifiants ne collisionnent ni avec une piste réelle ni avec une entité imaginée, table bornée, charges de son illisibles, **jamais d'imaginé**, sources simulées de P0/P2 toujours acceptées. G3 : AFF-06 (fuzzing de l'attention par modulations forgées) et SC-13. |
| Métriques | compteurs : notes d'importance, demandes envoyées, erreurs de décodage, **modulations ramenées dans les bornes**, verdicts de la barrière de provenance (`gate()`). |

## Saillance (ATT-01)

Cinq composantes en permille : **nouveauté** (érodée par les observations répétées, relevée 2 s par un changement, ou fournie par la mémoire via `set_novelty_source`), **pertinence pour le but** (proximité de la cible du but actif, 5 m → 0), **incertitude réductible** (écart-type de position, 0,5 m → 1000), **risque** (danger de la classe × proximité du robot, 4 m → 0), **pertinence sociale** (personne 1000, animal 500, × proximité). Saillance = moyenne pondérée, calculée en entiers.

## Importance (ATT-04)

`ImportanceNote.importance = (saillance × 500 + poids du changement × 300 + pertinence du but × 200) / 1000`, avec ses trois composantes. Elle est publiée par l'attention avec la cause de l'événement. Aucun message producteur (`Observation`, `ChangeEvent`, `SoundEvent`) ne porte de champ d'importance : invariant vérifié sur l'IDL (`tests/py/test_idl_fragment.py`, `tests/py/test_idl_fragment_p3.py`).

**P3 — deux évaluateurs, jamais un producteur** (ADR-0016) : l'attention (`ImportanceNote`) et l'affect (`AppraisalNote.importance_permille`, importance pour les buts) évaluent chacun de leur côté ; ce sont les deux seuls porteurs d'un champ d'importance. Le test d'IDL de P2 a été précisé en ce sens ; il reste vrai qu'aucun *producteur* ne s'auto-évalue.

## Budget et plancher de perception (ATT-02, PER-08, AFF-06)

Trois canaux (perception, rappel mémoire, simulation), parts en permille, **somme exactement 1000**, planchers garantis quelle que soit la modulation. Les demandes à la perception ne descendent jamais sous 10 Hz ni 1× de résolution. La modulation affective (`Modulation`) est bornée (multiplicateurs de ×0,25 à ×2, bonus de perception ±300) : l'affect de P3 la pilote sans pouvoir dépasser un budget ni retirer la perception de sécurité.

## Modulation reçue de l'affect (AFF-05, AFF-06) — seconde ligne de défense

L'affect borne ce qu'il publie (`affect/` → `p3::sanitize`) ; **l'attention re-borne ce qu'elle reçoit** avec les *mêmes* bornes (`modulation_from_affect`, `cognition/include/acai/p3/modulation.hpp`) : poids de risque ≥ 1000 (l'affect ne relâche pas la vigilance), perception jamais retirée (bonus ≥ 0), chaque multiplicateur dans sa plage. Si la modulation reçue violait une borne, l'attention applique la version ramenée et incrémente `modulations_clamped`. Même une modulation forgée ne retire donc ni la perception de sécurité ni un plancher de budget (G3 : 200 000 modulations forgées dont 156 045 hors bornes — la modulation effective de l'attention est toujours la reçue ramenée dans les bornes ; ADR-0014).

## Sons (PER-07) et pose

Un `SoundEvent` devient une **pseudo-piste** dont l'identifiant porte le bit 61 (`kSoundTrackBit`) : jamais un identifiant de piste réelle, ni d'entité imaginée (bit 62). Elle est placée à la direction entendue (azimut dans le repère du robot + cap du robot), à une distance supposée de 2 m avec la pleine incertitude de position, évaluée comme les autres entités (nouveauté du son, risque d'une alarme, pertinence sociale d'une voix, pas de facteur de proximité), puis elle **s'estompe en 4 s**. Quand elle entre au focus, l'attention demande à la perception une région d'intérêt dans cette direction (PER-08). Le cap et la position viennent du bus (`/state/pose`) et non d'une lecture privée : le rejeu reste fidèle (ADR-0015).

## À brancher avec P1

- `set_robot_position_provider` et `set_robot_yaw_provider` : position et cap du robot (estimation d'état) ; par défaut l'origine et le cap 0. En P3 ils sont branchés sur `p3::PoseTracker` (message `RobotPose`).
- `set_novelty_source` : nouveauté d'après la mémoire épisodique.
