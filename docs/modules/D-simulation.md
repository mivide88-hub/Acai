# Fiche de module — D : simulation et intuition (`cognition/simulation/`)

Modèle : `docs/fiche-module-modele.md` (QUA-03). Exigences : SIM-01 à SIM-06. Décisions : ADR-0012 (barrière de provenance de l'imagination), ADR-0013 (délestage et budgets), ADR-0015 (toute entrée passe par le bus). Scénarios : SC-12 (l'imagination ne devient pas un fait), SC-6 (surcharge), SC-13 (anticipation).

Deux composants, deux budgets, une règle commune : **ce qui est imaginé reste imaginé**.

## 1. Service de simulation (SIM-01 à SIM-05)

| Rubrique | Contenu |
|---|---|
| Rôle | Exécuter, à la demande, des simulations **sur une copie du modèle du monde** et publier des scénarios étiquetés « imaginés », avec la liste de leurs hypothèses. |
| Données possédées | la file de demandes (≤ 8), la tâche en cours, les numéros de scénario, le statut. Rien du monde : la copie est prise **par valeur** au démarrage et jetée à la fin. |
| Entrées | `SimulationRequest`, `SimulationCancel`, `ShedDirective`, `Tick` ; une source de copie `WorldSnapshotSource` (point d'intégration vers P1 ; en attendant, un double de test étiqueté `sim/standins.hpp`) ; un `HypothesisProvider` facultatif (IA générative). |
| Sorties | `ImaginedScenario` (source `imagination/scenarios`, provenance « imaginée » **dans l'enveloppe et dans la charge**), `SimulationStatus` (`imagination/status` : à chaque changement d'état — démarrage, fin, annulation, refus — et toutes les 5 ticks tant qu'une tâche tourne), `ResourceReport` (`simsvc/resources`). Aucune autre sortie : ni commande, ni écriture de l'état observé, ni de mémoire. |
| Budget | déclaré **300 millicœurs** (classe `simulation`) pour une part accordée de **200 mc** (20 000 unités par tick) ; la validation refuse un budget déclaré inférieur à la part accordée. Mesuré : 8 mc en nominal (SC-13) ; sous SC-6 avec une part portée à 1500 mc (budget déclaré 1600) : 1501 mc, soit le dépassement d'un pas indivisible (~1 mc). Mémoire : copie bornée à 128 entités, file à 8 demandes, horizon ≤ 60 s. |
| Modes dégradés | **délestage** (`ShedDirective` sur la classe « simulation ») : une simulation *spéculative* en cours est interrompue, les nouvelles demandes spéculatives sont refusées (issue `shed`) ; une simulation *demandée par une décision en cours* continue, ralentie au niveau 5 (÷ 2) au lieu de s'arrêter. **Annulation** (`SimulationCancel`, id 0 = tout) : arrêt ≤ 50 ms, aucune conclusion partielle publiée. **Budget épuisé** : issue `budget_exhausted`, déclarée. **Demande hostile** (horizon, budget, entités, hypothèses ou forme inconnue) : issue `rejected`, le service reste vivant. **Identifiant virtuel dans la copie** (bit 62) : écarté et compté. Identifiants de demande en double : refusés. |
| Paramètres | `SimServiceConfig` (validée ; non modifiable à chaud) : 20 000 unités par tick, budget max 5 000 000 unités, horizon max 60 s, pas 20 ms, **quantum 500 unités**, file 8, entités 128, 8 hypothèses de fournisseur au plus, budget déclaré 300 mc. |
| Tests | `tests/p3/test_simulation.cpp` (32) : physique (collision, corps fixes, déterminisme), exécuteur (quanta, annulation entre quanta, **préemption depuis un autre fil bien sous 50 ms**), syntaxe des hypothèses (+ fuzz), cinq types, service (isolation, déterminisme quel que soit le rythme des ticks, priorités, file, délestage, fournisseur génératif plafonné), barrière d'imagination. G3 : `acai_g3 --only sc12` (13 contrôles), `--only sim03` (4 contrôles, 90 essais, p99 entre 0,06 et 0,25 ms selon les exécutions, ≈ 1 ms sous ThreadSanitizer ; borne 50 ms ; un départ lent est rejoué avec un délai double, compté et publié), `--only sc6` (la simulation spéculative est délestée en 2ᵉ, après la consolidation, 199 demandes refusées sans scénario ; une simulation de décision va à son terme). |
| Métriques | par requête : issue, pas, unités consommées / budget (`SimulationStatus`) ; par tick : `ResourceReport` ; compteurs : file, tâche active, unités du dernier tick, part accordée. |

### Les cinq types (SIM-04)

| Type | Question posée | Sortie |
|---|---|---|
| perceptive | qu'est-ce qui serait visible, occulté, hors champ ? | tri des entités |
| événementielle | quand deux objets se touchent-ils ? | contacts, rebonds sur obstacle fixe |
| prédictive | où seront les entités dans N secondes ? | trajectoires (modèle du `temporal`), incertitude croissante |
| comportementale | ce trajet évite-t-il la collision, arrive-t-il ? | dégagement minimal, arrivée |
| sociale | l'espace personnel est-il respecté, qui cède ? | espace personnel, priorité |

Un petit moteur physique 2D (disques, pas fixe, restitution, correction de pénétration) sert les mouvements et les contacts — pour **anticiper**, pas pour reproduire. Les hypothèses se déclarent : `invent:<étiquette>:<x_mm>:<y_mm>[:<vx>:<vy>]` (objet imaginé, 100 ‰), `assume:<texte>` (500 ‰), `prior:<texte>` (700 ‰) ; toute autre forme est refusée. Chaque entité imaginée porte un identifiant de piste **virtuel** (bit 62).

### Garanties vérifiées (SC-12)

Un objet inventé n'atteint **ni le modèle du monde, ni la mémoire épisodique, ni le magasin de scénarios comme un fait** ; il n'est rappelable ni par l'index vectoriel ni par la mémoire ; la barrière de provenance (`platform/provenance.hpp`) a **cinq verrous indépendants** : (1) un éditeur qui force la provenance « imaginée », (2) la provenance répétée dans la charge — une contradiction avec l'enveloppe est refusée, (3) les sources `imagination/` et `intuition/` et le topic `/imagination/` ne sont jamais admis comme observation, (4) les consommateurs n'écoutent que leurs topics d'observation *et* passent le filtre, (5) un identifiant de piste virtuel (bit 62) fait refuser l'observation même si source et étiquette sont forgées. Ils sont testés séparément (`tests/p3/test_provenance.cpp`, 18 tests) ; la preuve par mutants est dans `docs/validation/G3.md`.

## 2. Intuition (SIM-06)

| Rubrique | Contenu |
|---|---|
| Rôle | Proposer **vite et à bas coût** des hypothèses à partir de motifs appris (transitions de cellule) et de prédictions à court terme, avec une confiance, à l'arbitre. |
| Données possédées | la table de motifs (≤ 4096), le suivi des pistes (≤ 512), le délai de repos par piste. |
| Entrées | `Observation` (réelles : la barrière refuse imaginées et forgées), `PredictionSet`, `Tick`, `ShedDirective`. |
| Sorties | `IntuitionHypothesis` (`/intuition/hypotheses`, provenance imaginée), `GoalProposal` (identifiants `0x1A…`), `ResourceReport` (`intuition/resources`). **Jamais** une commande, une demande de sécurité ni une demande de simulation. |
| Budget | déclaré **20 mc** (classe `cognition_core`) ; mesuré 1 mc en nominal, 2 mc sous SC-6. |
| Modes dégradés | **suspendue** tant que la cognition est ralentie (< 1000 ‰ accordés) et reprend ensuite ; entrées imaginées ou forgées ignorées ; charge illisible comptée ; coordonnées non finies ignorées ; débit borné (≤ 2 hypothèses par tick, un délai de 5 s par piste). |
| Paramètres | `IntuitionConfig` : cellule 2 m, support minimal 6, confiance publiée **600 à 900 ‰** (borne basse de Wilson à 95 %, jamais « certain »), but proposé dès 700 ‰, utilité ≤ 800, horizon 3 s, repos 5 s. Propositions de buts : classes 4 à 6 seulement (social, exploration, maintenance), origine interne, jamais sécurité ni contrainte critique ni demande humaine. |
| Tests | `tests/p3/test_intuition.cpp` (17) : borne de Wilson (références calculées à la main), un « pile ou face » n'est pas une intuition, plafond de confiance, déterminisme, campagne aléatoire (jamais de commande, de but de classe haute ni de sortie sur-confiante). |
| Métriques | compteurs : hypothèses, propositions, entrées refusées par la barrière, erreurs de décodage, motifs et pistes en mémoire. |

## Limites connues

- Le magasin de scénarios et le modèle du monde sont des **doubles de test** tant que P1 manque ; le contrat que P1 doit respecter est écrit dans `world_snapshot.hpp` (copie sans imaginé, sans accès en écriture).
- La barrière de provenance se fie à ce que dit le message : le bus n'authentifie pas les sources (ADR-0010, ADR-0012) ; une charge forgée (source, étiquette et identifiant ordinaires) n'est pas détectée — P4 l'arrête à la frontière de sécurité.
- Les unités de calcul sont un **modèle** (1 unité = 1 µs de référence) : le budget réel en millicœurs se mesure sur le robot.
- La préemption est mesurée sur une machine non temps réel ; la borne structurelle (un quantum de 500 unités, soit quelques dizaines de µs) est ce qui porte la garantie.
