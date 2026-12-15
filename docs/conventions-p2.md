# Conventions ajoutées par P2

À rattacher à `conventions.md` (qui reste la référence pour les unités, repères, instants, encodage et enregistrement).

## 1. Topics, messages, sources (un seul endroit : `executive/include/acai/executive/topics.hpp`)

| Topic | Message (classe) | Éditeur (source) | Lecteurs |
|---|---|---|---|
| `/sched/tick` | `Tick` (événement) | ordonnanceur (`sched/tick`) | exécutif, attention, soi |
| `/hal/battery` | `BatteryState` (état) | HAL | exécutif, soi |
| `/safety/status` | `SafetyStatus` (état) | pont A3 | exécutif, soi |
| `/safety/requests` | `SafetyRequest` (commande) | `executive/safety_req` | pont A3 |
| `/human/orders` | `HumanOrder` (commande) | bouton, voix, télécommande | exécutif |
| `/goals/proposals` | `GoalProposal` (commande) | **tout module** (il propose, il ne commande pas) | exécutif |
| `/executive/goals` | `GoalState` (état) | `executive/goals` | attention, soi |
| `/executive/decisions` | `Decision` (événement) | `executive/decisions` | langage (P5), journal |
| `/executive/modes` | `ModeTransition` (événement) | `executive/modes` | soi |
| `/executive/heartbeat` | `CognitionHeartbeat` (état) | `executive/heartbeat` | pont A3 → `HB_COG` |
| `/locomotion/actions` | `ActionRequest` (commande) | `executive/actions` | locomotion A2 |
| `/locomotion/cancel` | `ActionCancel` (commande) | `executive/cancel` | locomotion A2 |
| `/locomotion/commands` | `LocomotionCommand` (commande) | `executive/loco` | locomotion A2 |
| `/locomotion/feedback` | `ActionFeedback` (événement) | locomotion A2 | exécutif |
| `/locomotion/acks` | `CommandAck` (événement) | locomotion A2 | exécutif |
| `/attention/focus` | `AttentionFocus` (état) | `attention/focus` | soi |
| `/attention/requests` | `AttentionRequest` (commande) | `attention/requests` | perception B |
| `/attention/importance` | `ImportanceNote` (événement) | `attention/importance` | mémoire (P1), langage |
| `/self/state` | `SelfState` (état) | `self/state` | tous |
| `/self/capabilities` | `CapabilityState` (état) | `self/capabilities` | tous |
| `/health` | `ModuleHealth` (état) | chaque module | soi, exécutif (vision) |
| `/perception/observations`, `/world/events` | `Observation`, `ChangeEvent` (P0) | perception, monde | attention, exécutif (personne) |

Service : `/executive/explain` (`ExplainRequest` → `ExplainReply`). La réponse n'est **pas** diffusée sur le bus : le flux rejouable reste inchangé.

## 2. Autorité de commande (EXE-09)

- Seules les sources dont le nom commence par `executive/` émettent sur `/locomotion/actions`, `/locomotion/cancel`, `/locomotion/commands` et `/safety/requests`.
- La locomotion refuse (`rejected`, `unauthorized_source`) tout ce qui vient d'ailleurs ; l'exécutif ignore les messages de ses propres sources.
- Limite connue : le bus mémoire n'authentifie pas les sources (ADR-0010).

## 3. Le temps

- Les composants cognitifs n'agissent dans le temps que sur `Tick` (10 Hz) et sur les messages qu'ils reçoivent. Ils lisent l'instant sur l'horloge injectée, jamais sur l'horloge murale.
- `offline_ns` (option de l'exécutif) : durée écoulée depuis l'enregistrement des buts, fournie par la plateforme d'après une horloge murale. L'horloge monotone ne survit pas à un redémarrage.

## 4. Identifiants de buts

- Buts des modules : choisis par eux, non nuls, uniques (le propriétaire est le proposant).
- Bit 63 : buts créés par les règles de l'exécutif (recharge). Bit 62 : buts créés pour un ordre humain (`1<<62 | order_id`).

## 5. Calcul de décision

- Entiers uniquement (permille, nanosecondes) ; scores d'arbitrage en `int64`. Les rares flottants lus (température, covariance) ne passent que par `+ - * /` et `sqrt`.
- `-ffp-contract=off` sur la cible `acai_p2` : pas de multiply-add fusionné, mêmes sorties sur x86-64 et arm64 (ADR-0007).
- Parcours de conteneurs ordonnés (`std::map`, `std::set`) ; jamais d'`unordered_*`, jamais d'adresse comme clé.

## 6. Composants simulés (rejeu, PLT-10)

Un composant simulé **ne publie jamais depuis un gestionnaire de message** : il note ce qu'il reçoit et répond dans son `step()`, appelé hors du bus. Sinon l'ordre des entrées enregistrées différerait de l'ordre vécu et le rejeu divergerait (ADR-0009). Un message dont la source commence par `executive/`, `attention/` ou `self/` est une **sortie** : le rejeu ne le republie pas, le système le régénère.

## 7. Numéros de modes (`ExecMode`) = octet `exec_mode` de `HB_COG`

`0` initialisation · `1` repos · `2` exploration · `3` interaction · `4` déplacement · `5` consolidation · `6` dégradé · `7` mise en sécurité.
