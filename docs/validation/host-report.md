# Rapport de validation hôte — P4a (généré)

Généré le 2026-11-26 06:35 par `tools/host_report.py`. Les nombres ci-dessous sont **mesurés par cette exécution**.

> **Ce rapport ne valide PAS la porte G4a.** Il établit que la logique du superviseur satisfait ses exigences en simulation sur hôte. La porte exige la validation sur banc (`G4a-plan-de-validation.md`, procédures B-01 à B-11).

**Verdict hôte : CONFORME (hôte)**

## Environnement

| | |
|---|---|
| Compilateur C | cc (Ubuntu 13.3.0-6ubuntu2~24.04.1) 13.3.0 |
| Compilateur C++ | c++ (Ubuntu 13.3.0-6ubuntu2~24.04.1) 13.3.0 |
| Python | 3.12.3 |
| Système | Linux-6.18.44-fc-v880-x86_64-with-glibc2.39 |
| Empreinte SHA-256 des sources du noyau | `fb35423070393fb405aea3804c08963840497e47b8695f48ca97ac4570a96602` |

## 1. Suite de tests C (avec AddressSanitizer + UndefinedBehaviorSanitizer, avertissements en erreurs)

| Fichier de test | Vérifications | Échecs |
|---|---|---|
| `tests/test_blackbox.c` | 3165 | 0 |
| `tests/test_crc_hmac.c` | 15 | 0 |
| `tests/test_filter.c` | 99 | 0 |
| `tests/test_fuzz.c` | 9 | 0 |
| `tests/test_link.c` | 218 | 0 |
| `tests/test_params.c` | 1122 | 0 |
| `tests/test_supervisor.c` | 870 | 0 |
| **Total** | **5498** | **0** |

## 2. Propriétés et fuzzing (graine fixe, reproductible)

* SC-10 : 1000000 commandes adverses (passees 37217, saturees 87085, rejetees 875698), etats 250105/250165/250273/249457
* marche aleatoire : 2000000 pas ; pas par etat NOMINAL 129343 / RESTREINT 145803 / CONTROLE 281605 / PROTECTION 1443249 ; escalades 285 ; remontees PROT->CTRL 253, CTRL->REST 87, REST->NOM 53
* liaison : 250179 trames intactes acceptees (250179/250179), 499816 trames corrompues refusees, bruit sans fausse trame

Invariants vérifiés à chaque pas de la marche aléatoire : puissance autorisée ⇔ état ≠ ARRÊT DE PROTECTION ; aucune commande valide en arrêt de protection ; arrêt d'urgence ⇒ arrêt de protection (hors fenêtre d'épreuve ≤ 100 ms) ; locomotion muette > 50 ms ⇒ arrêt de protection ; remontée d'état uniquement par les chemins autorisés (acquittement physique valide pour quitter la protection, demande récente d'un cran à la fois sinon, épreuve de l'arrêt d'urgence avant NOMINAL) ; enveloppe de la commande transmise ; paramètres inchangés.

## 3. Boucle temps réel C++, estimation d'horloge, intégration boucle → liaison → superviseur

| Fichier de test | Vérifications | Échecs |
|---|---|---|
| `robot/locomotion/rt-loop/tests/test_rt.cpp` | 96 | 0 |

* boucle reelle (non temps reel, informatif) : max 2610 us sur 100 cycles, fifo=0 rt_kernel=0 (informatif, non temps réel)

## 4. Outillage (paramètres scellés, décodeur de boîte noire, cohérence Python ⇄ C)

26 vérifications réussies, 0 échecs.

## 5. Inspection SEC-01 et empreinte mémoire

```
== Symboles externes requis par le noyau (hors memcpy/memset/memmove/memcmp : doit etre vide)
  aucun
== Etat global modifiable (sections .data/.bss : doit etre vide)
  aucun (tables constantes uniquement)
== Appels interdits dans les sources (tas, E/S, hasard, horloge systeme)
  aucun
== Taille du code et des constantes (cible Cortex-M non mesuree ici : ordre de grandeur x86-64, -O2)
   text	   data	    bss	    dec	    hex	filename
  28238	      0	      0	  28238	   6e4e	build/inspect/fw.o
sv_t (etat du superviseur)          : 2736 octets
sv_bb_t (boite noire, RAM)          : 140096 octets (3500 echantillons de 40 octets)
sv_params_t (parametres, lecture seule) : 972 octets
sv_link_parser_t                    : 576 octets
stockage non volatil requis (2 emplacements) : 280080 octets
== SEC-01 (inspection logicielle) : CONFORME
```

## 6. Couverture de lignes (QUA-02 : cible ≥ 90 % sur SEC et PLT)

| Fichier | Lignes exécutées | Lignes |
|---|---|---|
| `sv_blackbox.c` | 100.00 % | 133 |
| `sv_crc32.c` | 100.00 % | 11 |
| `sv_filter.c` | 98.05 % | 154 |
| `sv_hmac.c` | 100.00 % | 76 |
| `sv_link.c` | 96.67 % | 120 |
| `sv_params.c` | 100.00 % | 100 |
| `sv_supervisor.c` | 99.15 % | 352 |

## 7. Contrôle par mutation

On injecte un défaut de sécurité à la fois dans une copie du firmware et on relance la suite : **30 mutants tués, 0 survivants, 0 invalides** sur 30.

| # | Défaut injecté | Résultat | Détecté par |
|---|---|---|---|
| 1 | SEC-04 : délai de silence locomotion doublé | TUE | test_supervisor |
| 2 | SEC-04 : RESTREINT déclenché au seuil des 5 s | TUE | test_supervisor |
| 3 | SEC-04 : compteur cognitif figé accepté comme battement | TUE | test_supervisor |
| 4 | SEC-04 : trame rejouée acceptée comme battement | TUE | test_supervisor |
| 5 | SEC-03 : l'hôte peut relâcher l'état | TUE | test_supervisor |
| 6 | SEC-03 : demande d'escalade de l'hôte ignorée | TUE | test_supervisor |
| 7 | SEC-03 : sortie de l'arrêt de protection directement en NOMINAL | TUE | test_supervisor |
| 8 | SEC-03 : maintien de l'acquittement quasi supprimé | TUE | test_supervisor |
| 9 | SEC-03 : bouton d'acquittement coincé accepté | TUE | test_supervisor |
| 10 | SEC-03 : défauts « arrêt de protection » non verrouillés | TUE | test_supervisor |
| 11 | SEC-03 : durée de stabilité avant remontée divisée par 10 | TUE | test_supervisor |
| 12 | SEC-05 : arrêt d'urgence ignoré par le firmware | TUE | test_supervisor |
| 13 | SEC-05 : épreuve créditée alors que le firmware a coupé lui-même | TUE | test_supervisor |
| 14 | SEC-05 : NOMINAL sans épreuve de l'arrêt d'urgence | TUE | test_supervisor |
| 15 | SEC-08 : antirebond ×10 (détection trop lente) | TUE | test_supervisor |
| 16 | SEC-04 : délai d'immobilisation ×4 | TUE | test_supervisor |
| 17 | SEC-02 : valeurs non finies acceptées | TUE | test_filter |
| 18 | SEC-02 : budget de puissance doublé | TUE | test_fuzz |
| 19 | SEC-02 : déclassement en température supprimé | TUE | test_filter |
| 20 | SEC-02 : déclassement en sous-tension supprimé | TUE | test_filter |
| 21 | SEC-02 : poussée dans la butée tolérée (vitesse) | TUE | test_filter |
| 22 | SEC-02 : limitation de variation de consigne supprimée | TUE | test_filter |
| 23 | SEC-02 : niveaux de recrutement non bornés par l'état | TUE | test_filter |
| 24 | CYB-02 : CRC non vérifié | TUE | test_link |
| 25 | CYB-02 : version de protocole non vérifiée | TUE | test_link |
| 26 | SEC-07 : sceau des paramètres non vérifié | TUE | test_params |
| 27 | SEC-08 : borne de 20 ms du validateur relâchée | TUE | test_params |
| 28 | SEC-04 : borne de 50 ms du validateur relâchée | TUE | test_params |
| 29 | SEC-10 : la sauvegarde valide peut être écrasée | TUE | test_blackbox |
| 30 | SEC-10 : 30 s conservées au lieu de 60 s | TUE | test_blackbox |

## 8. Banc de gigue — essai de fumée de 3 s (**NON temps réel : ne valide pas ROB-04**)

```
{"period_us": 1000, "cycles": 3000, "max_us": 2316.5, "mean_us": 102.61, "p99_us": 200.0, "p999_us": 900.0,
 "deadline_misses": 4, "worst_cycle_us": 1175.1, "budget_10pct_us": 100.0,
 "fifo": false, "memory_locked": false, "pinned": false, "preempt_rt_kernel": false,
 "jitter_within_10pct": false, "target_configuration_ok": false}
ATTENTION : configuration temps reel incomplete (FIFO/mlockall/PREEMPT_RT) : ce resultat NE VALIDE PAS ROB-04.
```

Le conteneur d'essai n'a ni SCHED_FIFO, ni mémoire verrouillée, ni noyau PREEMPT_RT, ni cœur isolé : la gigue observée (de l'ordre de la milliseconde) est sans rapport avec la cible. `jitter_bench` le signale lui-même et refuse de conclure.

## 9. Ce que ce rapport ne prouve pas

* Le comportement du **matériel** : chemin d'arrêt d'urgence, contacteur, dead-man, chien de garde, capteurs (B-01 à B-09).
* La tenue **temps réel** d'un microcontrôleur (pire cas du tick) et la gigue sur 24 h du calculateur (B-10).
* L'analyse SEC-06 (puissance coupée), la calibration des seuils, les décisions DO-2, DO-3, DO-7.
* SC-10 **sur matériel** (1 000 000 de commandes sur le robot, porte G4b) : seule sa version hôte est faite ici.

