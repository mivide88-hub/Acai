# Fiche de module — D : affect (`cognition/affect/`)

Modèle : `docs/fiche-module-modele.md` (QUA-03). Exigences : AFF-01 à AFF-07, AFF-09 (AFF-08, l'expression par les canaux, est en P5 : P3 ne publie que l'**intention** d'expression). Décisions : ADR-0014 (bornes), ADR-0016 (importance), ADR-0013 (budget).

| Rubrique | Contenu |
|---|---|
| Rôle | Évaluer les événements, suivre les besoins du robot, entretenir sept états affectifs bornés et traduire le tout en **paramètres** bornés pour les autres modules. Jamais un ordre moteur. |
| Données possédées | les sept états affectifs et leur dynamique (**seul** éditeur de `/affect/state`, AFF-03), les besoins homéostatiques et leurs motivations, les évaluations (`AppraisalNote`), la modulation courante, l'habituation et les impulsions en cours. |
| Entrées | `Tick`, `ChangeEvent`, `Observation` (réelles seulement), `SoundEvent`, `PredictionSet`, `PredictionError`, `BatteryState`, `SafetyStatus`, `ActionFeedback`, `GoalState`, `NeedSample`, `ShedDirective`. |
| Sorties | `AppraisalNote` (événement), `AffectState` et `NeedsState` (états versionnés), `AffectModulation` (état, **borné**), `ExpressionIntent` (événement), `GoalProposal` (curiosité `0xAF…`, motivations `0xAE…` : classes 4 à 6 seulement), `ResourceReport` ; service `/affect/explain` (réponse **non** diffusée). Sources : `affect/…`, jamais `executive/`. |
| Budget | déclaré **50 millicœurs** (classe `cognition_core`) ; usage réel publié à chaque tick. Mesuré : 5 mc en nominal (SC-13), 9 mc au pire sous la charge de SC-6 ; au plus 8 évaluations par tick (le reste est compté `appraisals_lost`). Mémoire bornée : 64 impulsions, 16 causes, 64 habitudes, 128 entités, 64 cibles. |
| Modes dégradés | **ralenti** : sous `ShedDirective` (classe cognition), la fréquence passe de 10 Hz à 5 puis 2,5 Hz — mais la modulation est **resserrée immédiatement** si le contexte se dégrade, même ralenti. **Entrée absurde** (NaN, coordonnée hors ±100 km, flottant non fini) : refusée et comptée (`invalid_inputs`), l'état ne bouge pas. **Message illisible** : compté (`decode_errors`). **Donnée imaginée ou forgée** : refusée par la barrière de provenance, jamais évaluée. **Besoin sans échantillon depuis 60 s** : « inconnu » (sauf l'énergie, qui ne devient jamais inconnue en silence). |
| Paramètres | `AffectSystemConfig` (non modifiable à chaud, validée à la construction : une configuration incohérente est refusée) : publication 1 s, ≤ 8 évaluations par tick, seuil de surprise 400 ‰, budget 50 mc. Dynamique par état (base / variation max par s / retour par s, en ‰) : valence 500/200/60, activation 300/400/120, curiosité 400/250/80, confiance 600/150/50, prudence 300/400/100, frustration 100/200/40, engagement social 300/250/60 ; 7 couplages ; habituation (fenêtre 5 s, −250 ‰ par répétition, plancher 250 ‰) ; plancher de prudence 600 (restreint) / 800 (arrêt) ; fatigue (activation ≥ 800 pendant 10 s). Besoins : seuils confort 600 / bas 300 / critique 150, hystérésis 50, température 45 °C (1000) → 65 °C (0). Évaluation : poids 150/250/100/250/100/150 (somme 1000). Curiosité : poids incertitude 600 / surprise 400, gain 500, **plafond 250 ‰**. Seul `set_transparency` se change à chaud (AFF-09). |
| Tests | `tests/p3/test_affect.cpp` (42) : dynamique bornée, retour à la base, habituation, hystérésis des besoins, sept dimensions justifiées, modulation (fuzz AFF-06 ; **bornes de l'ADR-0014 écrites en dur**, pour qu'un test ne suive pas une borne déplacée dans l'en-tête), budget déclaré ≥ usage publié, curiosité plafonnée, expression, honnêteté (`has_experiential_claim`), composant de bus, conversions saturantes, entrées absurdes. `tools/acai_g3 --only aff06` : **1 000 000** de cas du noyau, 30 000 ticks hostiles, 200 000 modulations forgées, 300 000 cas de budget (G3, AFF-06). `tests/p3/test_attention_p3.cpp` : l'attention n'applique que la modulation bornée. |
| Métriques | compteurs : évaluations, évaluations perdues, propositions envoyées, erreurs de décodage, **entrées invalides**, violations de formulation, ticks sautés, profondeur de la boîte aux lettres, bonus de curiosité courant, surprise moyenne ; `ResourceReport` (déclaré / utilisé) à chaque tick. |

## Les six étages (AFF-01)

1. **Évaluation** (AFF-02) : sept dimensions dans [0, 1] — nouveauté, importance pour les buts, incertitude, contrôlabilité, risque, pertinence sociale, conséquence anticipée — chacune avec un **code** de justification (`novelty:first_sight`, `risk:alarm_sound`, `uncertainty:direction`…) et un détail en français (« direction connue à ±… mrad », « écart au bruit de fond appris … »). Une personne proche est plus risquée qu'une chaise lointaine ; un son n'a qu'une direction (distance supposée 2 m) ; une erreur de prédiction forte est un événement « surprise ». L'importance est le **second évaluateur** d'ATT-04 (ADR-0016), jamais un champ des producteurs.
2. **Besoins et motivations** (AFF-04) : énergie, température, usure, connectivité, maintenance → satisfaction, bande (confort / basse / critique, hystérésis), **urgence** monotone, et une motivation (but proposé : recharge, repos thermique…) seulement quand le besoin est insatisfait.
3. **États affectifs** (AFF-03) : valence, activation, curiosité, confiance, prudence, frustration, engagement social ; entiers en micro-permille (un petit pas de temps ne s'arrondit pas à zéro) ; variation par seconde plafonnée **toutes causes confondues** ; retour vers la base ; couplages (prudence ↓ curiosité, frustration ↓ valence…).
4. **Régulation** : habituation (une cause répétée pèse moins, jamais sous 25 %), anti-ruminage (la frustration retombe plus vite au calme), fatigue (activation soutenue → refroidissement), **plancher de prudence** selon l'état de sécurité.
5. **Influence** (AFF-05, AFF-06) : `modulate()` est une fonction pure *états + contexte → paramètres*. Les règles de contexte s'appliquent **avant** les bornes, les bornes (`sanitize`) **en dernier** quoi qu'il arrive :
   - état de sécurité non nominal ⇒ tolérance au risque 0, exploration 0, vitesse ≤ 700 ‰, marge ≥ 1200 (restreint) ou 1400 (autre) ;
   - batterie basse (< 300 ‰) **ou inconnue** ⇒ exploration 0, tolérance ≤ 200, budget de simulation ≤ 300 ;
   - urgence de besoin ≥ 800 ⇒ tolérance ≤ 100.
   Le consommateur (attention) **re-borne** ce qu'il reçoit (deux lignes de défense, ADR-0014). Table des bornes littérales : `conventions-p3.md` §5.
6. **Expression et transparence** (AFF-09) : l'intention d'expression est fonction des **seuls états** (ni la personne en face, ni le but, ni un effet recherché) ; les canaux sont vides jusqu'à P5. `/affect/explain` répond « désactivé » par défaut et, en mode transparence, expose les variables et leurs causes **à la demande seulement** (jamais diffusé).

## Curiosité (AFF-07)

Valeur d'information attendue = incertitude réductible × pertinence, et erreur de prédiction récente (poids 600/400). Le bonus d'utilité ajouté à une proposition d'exploration vaut gain × valeur, **plafonné** : nul hors état nominal, nul sous 300 ‰ de charge ou batterie inconnue, croissant jusqu'à 250 ‰ vers 900 ‰ de charge. La curiosité modifie *où* le robot regarde, pas *comment* il se déplace (limite connue).

## Limites connues

- Les valeurs par défaut (bases, taux, poids) sont des **points de départ à calibrer** sur le robot réel ; les bornes, elles, sont des invariants.
- Le fuzzing hostile couvre l'affect ; l'attention ne reçoit en pratique que du trafic sain et des modulations forgées.
- La règle « urgence ≥ 800 » est redondante avec la dynamique réelle (elle n'est attrapée que par le fuzzing du noyau) : conservée par défense en profondeur.
- Aucune des variables n'est une expérience : ce sont des indicateurs de régulation (PRN-10, AFF-09).
