> Document d'origine de la livraison, conservé tel quel. Les chemins et liens qu'il cite sont relatifs à la racine du dépôt.

# ACAI — P4a : superviseur de sécurité A3, filtre, arrêt d'urgence, boucle temps réel

Livraison de la sous-phase **P4a** du cahier des charges ACAI v1.0 (§11) : « banc, robot suspendu : superviseur, filtre, arrêt
d'urgence, boucle temps réel ». Porte visée : **G4a = SEC-01 à SEC-08 validées sur banc**.

## Statut — à lire d'abord

| | État |
|---|---|
| Logiciel du superviseur (C, sans OS, sans allocation), filtre, liaison, paramètres signés, boîte noire | ✔ écrit et vérifié sur hôte |
| Boucle temps réel C++, client de liaison, estimation d'horloge | ✔ écrits et vérifiés sur hôte |
| Dossier de validation sur banc (11 procédures, traçabilité, rapport à remplir) | ✔ prêt : `docs/validation/G4a-plan-de-validation.md` |
| **Validation sur banc (porte G4a)** | ☐ **non faite** — aucun matériel ici |
| Décisions DO-2, DO-3, DO-7 ; analyse SEC-06 ; calibration des seuils | ☐ ADR *proposés*, à décider ; paramètres d'exemple **non calibrés** |

Résultats mesurés (nombre de tests, fuzzing, mutation, couverture, empreintes mémoire) : `docs/validation/host-report.md`
(généré par `make validate`).

## Démarrer

Prérequis : un compilateur C11 et C++20 (gcc ou clang), `make`, Python 3.8+ (bibliothèque standard seule).

```
make test         # suite C : unitaires, scénarios, propriétés, fuzzing (SC-10 à 1 000 000 de commandes), avec ASan + UBSan
make rt           # boucle temps réel C++, estimateur d'horloge, intégration boucle → liaison → superviseur
make test-tools   # outil de paramètres signés, décodeur de boîte noire (cohérence Python ⇄ C)
make inspect      # inspection SEC-01 : aucun tas, aucune E/S, aucun état global modifiable
make coverage     # couverture de lignes (gcov)
make mutation     # injecte 30 défauts de sécurité et vérifie que les tests les détectent (quelques minutes)
make validate     # tout, et régénère docs/validation/host-report.md
```

## Contenu

```
robot/safety-firmware/   noyau du superviseur A3 (include/sv, src), squelette de port (port/)
robot/locomotion/rt-loop/ boucle à période fixe, client de liaison, ClockSync, jitter_bench
interfaces/safety_link.md protocole de la liaison (trames, messages, fraîcheur, débit)
tools/                   params_tool.py (paramètres scellés), bbx_decode.py (boîte noire), mutation_check.py, host_report.py…
tests/                   tests C et script d'outillage
docs/modules/            fiches de module A3 et A2 (QUA-03)
docs/hardware/           exigences matérielles de la carte A3
docs/adr/                ADR proposés : DO-3, DO-2, DO-7, scellement des paramètres, épreuve de l'arrêt d'urgence
docs/validation/         plan de validation G4a, gabarit SEC-06, rapport hôte généré
```

## Principes de conception (PRN-2 : la cognition propose, la sécurité dispose)

* Le logiciel hôte ne peut que **resserrer** l'état ; la remontée est décidée par A3, d'un cran à la fois, sous conditions
  vérifiées ; la sortie de l'ARRÊT DE PROTECTION exige un **acquittement physique**.
* Le battement de la locomotion **est** la trame de commande ; une trame rejouée ou un compteur figé ne prouvent pas la vie.
* Aucune commande n'est transmise hors de l'enveloppe (limites, état, température, tension, budget de puissance) ; A3 tient la
  dernière consigne valide resserrée, ou une commande neutre.
* Les paramètres sont scellés (HMAC-SHA256), validés (bornes SEC-04 / SEC-08) et sans voie d'écriture depuis la liaison.
* L'arrêt d'urgence coupe par un chemin **matériel** ; son épreuve avant chaque session ne compte que si le firmware n'a pas
  coupé lui-même.

## Limites (détail : §5 du plan de validation)

Valeurs d'exemple non calibrées · pas d'arrêt contrôlé autonome par A3 · pas d'estimation de la vitesse du corps · sceau
symétrique provisoire · les tests hôte prouvent la logique, pas le comportement du matériel ni la tenue temps réel d'une cible.
