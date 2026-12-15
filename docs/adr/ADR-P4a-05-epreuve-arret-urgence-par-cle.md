# ADR-P4a-05 — Épreuve de l'arrêt d'urgence par clé d'armement matérielle

**Statut** : Proposé (implémenté dans le firmware, à valider sur banc) · **Date** : 2026-11-24

## Contexte
SEC-05 : l'arrêt d'urgence coupe la puissance par un chemin **non logiciel**, « testé avant chaque session ». Problème découvert
par les tests : si le firmware coupe aussi la puissance au même moment, la coupure observée ne prouve **rien** sur le chemin
matériel indépendant (un chemin matériel défaillant passerait l'épreuve). Une première version créditait l'épreuve dès que la
puissance tombait ; le test de régression `the_proof_is_not_credited_when_the_firmware_cut_power_first` l'a démontré.

## Décision
* Une **clé d'épreuve** (entrée `estop_test_arm`, interrupteur ou cavalier sur la carte A3) autorise le firmware à **laisser le
  chemin matériel agir seul** pendant au plus `estop_cut_max_us` (100 ms d'exemple) lors d'un appui, puis à couper lui-même.
* L'épreuve n'est **créditée** que si la clé était armée, la puissance présente à l'appui, la coupure observée dans le délai,
  et si le firmware **n'avait pas déjà coupé** (`power_allow` encore vrai quand la puissance tombe).
* Tant que l'épreuve n'est pas créditée dans la session, **NOMINAL est inaccessible** (`require_estop_proof`). Clé non armée :
  coupure immédiate par le firmware, sans crédit, la latence est seulement journalisée (événement `ESTOP_CUT_MEASURED`).

## Conséquences
* Pendant la fenêtre d'épreuve (≤ 100 ms) le firmware ne protège pas : la clé est réservée à la mise en route, avec le robot
  suspendu ou immobilisé, et doit être retirée en marche.
* Une session sans épreuve reste limitée à RESTREINT (puissance réduite) : comportement voulu.
* Une coupure trop lente (> 100 ms) ou un contacteur soudé est détecté (`POWER_FB`) et verrouille l'arrêt de protection.

## Actions
Câbler la clé sur la carte (B-03) · mesurer le délai bouton → rail · fixer `estop_cut_max_us` par mesure.
