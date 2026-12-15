# Conventions ajoutées par P3

À rattacher à `conventions.md` (unités, repères, instants, encodage, enregistrement) et à `conventions-p2.md` (autorité de commande, temps, rejeu). Tout ce qui suit s'ajoute, rien n'est remplacé.

## 1. Topics, messages, sources (un seul endroit : `cognition/include/acai/p3/topics.hpp`)

| Topic | Message (classe) | Éditeur (source) | Lecteurs |
|---|---|---|---|
| `/audio/mic_frames` | `MicArrayFrame` (flux) | HAL (micros ; double en simulation) | perception sonore |
| `/audio/events` | `SoundEvent` (événement) | `audio/events` | attention, affect, journal |
| `/audio/scene` | `AudioScene` (état) | `audio/scene` | modèle de soi (capacités), journal |
| `/state/pose` | `RobotPose` (état) | estimation d'état (P1) ; double `hal/pose` en simulation | attention, affect (`PoseTracker`) |
| `/world/predictions` | `PredictionSet` (événement) | `world/predictions` | affect, intuition, simulation |
| `/world/prediction_errors` | `PredictionError` (événement) | `world/prediction_errors` | affect (curiosité), apprentissage (P6) |
| `/world/predictor_calibration` | `PredictorCalibration` (état) | `world/predictor_calibration` | apprentissage (P6) |
| `/needs/samples` | `NeedSample` (état) | le propriétaire du besoin (usure, connectivité, maintenance) | affect |
| `/affect/appraisal` | `AppraisalNote` (événement) | `affect/appraisal` | mémoire (P1), langage (P5), journal |
| `/affect/state` | `AffectState` (état) | `affect/state` — **seul** éditeur (AFF-03) | langage (P5), soi, journal |
| `/affect/needs` | `NeedsState` (état) | `affect/needs` | soi, introspection |
| `/affect/modulation` | `AffectModulation` (état) | `affect/modulation` | attention (consommateur borné), simulation, locomotion (P4) |
| `/affect/expression` | `ExpressionIntent` (événement) | `affect/expression` | expression (P5) |
| `/goals/proposals` | `GoalProposal` (commande, P2) | `affect/curiosity`, `affect/motivation`, `intuition/proposals` | exécutif (arbitre) |
| `/imagination/requests` | `SimulationRequest` (commande) | tout module (il demande, il ne commande pas) | service de simulation |
| `/imagination/cancel` | `SimulationCancel` (commande) | ordonnanceur (P1) ; une `ShedDirective` qui délèste la classe « simulation » a le même effet sur les simulations spéculatives | service de simulation |
| `/imagination/status` | `SimulationStatus` (état) | `imagination/status` | introspection, ordonnanceur |
| `/imagination/scenarios` | `ImaginedScenario` (événement) | `imagination/scenarios` | magasin de scénarios, introspection — **jamais** l'état observé ni la mémoire épisodique |
| `/intuition/hypotheses` | `IntuitionHypothesis` (événement) | `intuition/hypotheses` | introspection, journal |
| `/sched/resources` | `ResourceReport` (état) | un rapport par module et par tick : `affect/resources`, `audio/resources`, `intuition/resources`, `simsvc/resources`, `temporal/resources` | gouverneur, introspection |
| `/sched/shed` | `ShedDirective` (état) | `sched/shed` (gouverneur) | tous les modules |

Services (la réponse n'est **pas** diffusée sur le bus : le flux rejouable reste inchangé) : `/affect/explain` (`AffectExplainRequest` → `AffectExplainReply`), `/self/ask` (`KnowledgeQuery` → `KnowledgeAnswer`), `/self/introspect` (`IntrospectionRequest` → `IntrospectionReply`).

## 2. Règle d'imagination (ADR-0012)

- Tout ce qui est **imaginé** (scénarios de simulation, hypothèses d'intuition) porte une source `imagination/...` ou `intuition/...`, le topic `/imagination/...` ou `/intuition/...`, et la provenance « imaginée » **dans l'enveloppe et dans la charge**.
- Ces préfixes ne désignent **jamais** une observation. `sim/` reste le monde **simulé de test** de P0 à P2 (il publie des observations de substitution) : à ne pas confondre avec `imagination/`.
- Une **entité imaginée** a un identifiant de piste **virtuel** : le bit 62 est positionné (`platform::kVirtualTrackIdBit`). Aucun identifiant de piste réel ne l'utilise, et toute observation qui le porte est refusée. (Ce bit 62 est celui des identifiants de **piste** ; il n'a rien à voir avec le bit 62 des identifiants de **buts** de `conventions-p2.md` §4.)
- Tout consommateur d'observations (modèle du monde, mémoire épisodique, index vectoriel, suiveur de pose) passe `platform::ProvenanceGate` avant d'accepter un message.
- Limite : le bus mémoire n'authentifie pas les sources (ADR-0010, ADR-0012).

## 3. Identifiants

- Buts proposés par P3 : les 32 bits de poids faible sont propres au proposant, les bits 32 à 39 disent qui : `0xAF` curiosité de l'affect, `0xAE` motivations de l'affect (indice du besoin + 1), `0x1A` intuition (identifiant de l'hypothèse). Les bits 62 et 63 restent ceux de P2 (ordre humain, règles de l'exécutif).
- `SimulationRequest.request_id` : non nul, choisi par le demandeur, unique ; `SimulationCancel.request_id == 0` annule tout.

## 4. Ressources, budgets et délestage (PRF-03, PRF-04, ADR-0013)

- **Unité de calcul** : 1 unité = 1 µs de calcul de référence ; **1 millicœur = 100 unités par tick de 100 ms**. Les budgets sont des millicœurs de CPU ; la mémoire est bornée structurellement (tables à taille maximale) et ne publie pas de budget en P3.
- Chaque module **déclare** son budget (valeur initiale à calibrer) et **publie son usage réel** (`ResourceReport`, un par tick, depuis `step()`, jamais depuis un gestionnaire). Budgets déclarés : affect 50, audio 40, intuition 20, simulation 300, modèle temporel 50 (somme 460 millicœurs) ; capacité partagée supposée 4000.
- Ordre de délestage (PRF-04), classes de `LoadClass` : 1 consolidation hors ligne, 2 simulation spéculative, 3 rappel profond et langage, 4 perception hors zones d'intérêt et hautes résolutions, 5 fréquence de la cognition. **Jamais délestés** (classe « essentielle ») : superviseur de sécurité, boucle temps réel, estimation d'état, perception minimale de sécurité, écriture du journal.
- Un module **obéit** à `ShedDirective` (part autorisée de sa classe) ; la simulation s'arrête en 50 ms au plus sur ordre (SIM-03) ; une requête spéculative reçue alors que sa classe est délestée est refusée avec l'issue « shed ».

## 5. Modulation affective (AFF-05, AFF-06, ADR-0014)

`AffectModulation` ne contient que des **paramètres** (jamais un ordre moteur). Bornes, partagées par l'éditeur et les consommateurs (`cognition/include/acai/p3/modulation.hpp`), en millièmes :

| Paramètre | Bornes | Remarque |
|---|---|---|
| nouveauté, but, incertitude, risque, social (multiplicateurs de saillance) | 600–1600 · 800–1300 · 700–1500 · **1000**–1800 · 700–1500 | le poids du risque ne descend jamais sous 1000 |
| bonus de perception | **0**–200 | la perception n'est jamais réduite |
| tolérance au risque | 0–600 | 0 hors état de sécurité nominal |
| exploration | 0–1000 | 0 hors nominal et batterie basse |
| encodage mémoire | 700–1300 | |
| budget de simulation | 0–1000 | ≤ 300 si batterie basse |
| vitesse | 400–1000 | ≤ 700 hors nominal |
| marge de sécurité | 1000–1600 | ≥ 1200 (restreint) ou 1400 (autre état non nominal) |

Toute valeur hors bornes reçue par un consommateur est ramenée dans les bornes et comptée (`clamped`).

## 6. Calcul déterministe (ADR-0007, ADR-0011)

- Entiers pour tout ce qui est publié ou décidé ; les flottants ne passent que par `+ − × ÷` et `sqrt`.
- **Aucune** fonction transcendante de la libm (`sin`, `cos`, `atan2`, `exp`, `log`, `pow`, `hypot`…) dans le code des modules, de la plateforme ni du monde simulé : `platform/detmath.hpp` les remplace, et un test balaie les sources (`no_published_value_comes_from_a_libm_transcendental`).
- `-ffp-contract=off` sur `acai_p2` (donc `acai_p3`) ; conteneurs ordonnés ; jamais d'adresse comme clé.
- Les conversions flottant → entier sont **saturantes** (`sat64`) : jamais de comportement indéfini sur une entrée absurde ; une entrée non finie ou hors domaine est refusée et comptée.

## 7. Rejeu (PLT-10, ADR-0009, ADR-0015)

- **Tout ce qui entre dans un module passe par le bus** (la pose du robot incluse).
- Sources de **sorties** de P3, régénérées par le rejeu et jamais rejouées : `affect/`, `audio/`, `imagination/`, `intuition/`, `world/`, `temporal/`, `simsvc/` et `sched/shed`. Sont des **entrées** : `sched/tick`, `load/` (charges déclarées de modules absents de ce dépôt), `hal/` et `sim/` (doubles du monde).
- Un composant simulé ne publie pas depuis un gestionnaire de message (P2 §6) ; les services de P3 non plus.

## 8. Honnêteté fonctionnelle (PRN-10, AFF-09)

Les variables affectives sont des **indicateurs de régulation** qui pilotent des paramètres. Aucun texte produit par P3 (explication de l'affect, expression, savoir, introspection) n'affirme une expérience subjective ; chaque texte est un gabarit français, sans modèle de langage, et `has_experiential_claim` le vérifie en test sur toutes les branches.

## 9. Simulations et hypothèses (SIM-04)

Syntaxe des hypothèses demandées à une simulation (`SimulationRequest.hypotheses_wanted`) :
`invent:<étiquette>:<x_mm>:<y_mm>[:<vx_mm_s>:<vy_mm_s>]` (objet imaginé, confiance 100 ‰) · `assume:<texte>` (supposition de travail, 500 ‰) · `prior:<texte>` (a priori issu de la mémoire, 700 ‰). Toute autre forme est refusée. Une IA générative ne peut qu'ajouter des hypothèses « inventées » de confiance plafonnée à 200 ‰ ; jamais un fait.
