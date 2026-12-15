# ADR-0016 : l'importance d'un événement a deux évaluateurs, jamais un producteur (ATT-04)

**Statut :** Proposé  
**Date :** 2026-12-11  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** ATT-04, AFF-02

## Contexte
ATT-04 : « l'importance d'un événement est une annotation calculée par l'évaluation (ATT, AFF) ; les producteurs ne la fixent pas ». En P2, seule l'attention évaluait (`ImportanceNote`) et un test d'invariants IDL exigeait qu'un seul message porte un champ d'importance. L'évaluation de l'affect (AFF-02 : sept dimensions, chacune justifiée) en produit une aussi (`AppraisalNote.importance_permille`).

## Décision
Deux **évaluateurs** annotent l'importance, chacun avec **ses** composantes et **sa** source : l'attention (`ImportanceNote`, saillance × 500 + poids du changement × 300 + pertinence du but × 200) et l'affect (`AppraisalNote`, moyenne pondérée des sept dimensions de l'évaluation). Les deux notes sont des événements distincts qui citent l'événement évalué ; aucune ne remplace l'autre. **Aucun producteur** (`Observation`, `ChangeEvent`, `SoundEvent`, `PredictionSet`, `PredictionError`, `IntuitionHypothesis`, `NeedSample`, `ImaginedScenario`, trames et scène sonores) n'a de champ d'importance : le test d'invariants IDL est élargi à ces deux messages et vérifie cette liste (`tests/py/test_idl_fragment.py`, `tests/py/test_idl_fragment_p3.py`).

## Conséquences
Un lecteur qui veut « l'importance » d'un événement doit dire quelle évaluation il veut (attention ou affect) ; les deux peuvent différer, et c'est voulu (la première dit ce qui mérite d'être traité, la seconde ce qui compte pour l'état du robot).
