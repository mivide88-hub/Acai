# ADR-0013 : gouverneur de charge et contrat de coopération (PRF-03, PRF-04)

**Statut :** Proposé  
**Date :** 2026-12-11  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** PRF-03, PRF-04, PRF-02, SC-6, SIM-03, PLT-08 (ordonnanceur de P1)

## Contexte
SC-6 : simulation lourde, rappel profond et perception intense ensemble ; le robot doit rester réactif (la perception minimale ne rate pas ses échéances). PRF-04 fixe l'ordre de délestage : 1) consolidation hors ligne, 2) simulation spéculative, 3) rappel profond et service de langage, 4) perception hors zones d'intérêt et hautes résolutions, 5) fréquence de la cognition ; ne sont **jamais** délestés : superviseur de sécurité, boucle temps réel, estimation d'état, perception minimale de sécurité, écriture du journal. L'ordonnanceur de P1 possède PLT-08 ; il n'est pas dans ce dépôt.

## Décision
Un **gouverneur** (`cognition/include/acai/p3/load_governor.hpp`) lit les `ResourceReport` (budget et usage réel, par module et par tick) et publie un `ShedDirective` (niveau 0 à 5, part autorisée par classe). Il ne touche aucun module : chacun **applique** sa part (contrat de coopération). Règles :
- **un cran par tick** à la montée (charge ≥ 90 % pendant 1 tick), dans l'ordre de PRF-04 ; la classe « essentielle » n'est jamais délestée, quelle que soit la charge ;
- **hystérésis** : on ne redescend d'un cran que si la charge **prévue après le retour** de la classe libérée (sa dernière demande connue) resterait sous 70 % pendant 20 ticks (2 s) ; sans cela, délester ferait baisser la charge, donc relâcher, donc surcharger, en battement ;
- **oubli de la demande** d'une classe délestée, linéaire en 600 ticks (60 s) : le gouverneur ne voit pas ce que fait une classe délestée, donc sa dernière demande connue devient fausse ; sans oubli, une classe délestée ne reviendrait **jamais** après la fin de la surcharge (défaut trouvé par SC-6 à la première version, corrigé et couvert par deux tests) ; une surcharge qui dure est re-testée au plus une fois par minute, au prix d'un tick ;
- un module **muet** (rapport plus vieux que 1 s) est ignoré, jamais attendu ; le tableau est borné (64 composants) ; la décision est invariante par changement d'échelle des charges et de la capacité ;
- la directive est **republiée** toutes les secondes pour les modules qui arrivent tard.
Unité de calcul : 1 unité = 1 µs de calcul de référence ; 1 millicœur = 100 unités par tick de 100 ms.

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| chaque module se délestait seul | aucun composant central | aucun ordre global : PRF-04 est un ordre **entre** classes |
| cgroups seulement | PRF-03 : « le reste est borné par cgroups » | borne le total, n'ordonne rien ; s'applique à P4, pas à la simulation de P3 |
| gouverneur central + modules coopératifs (retenu) | ordre de PRF-04 lisible, testable, rejouable (le journal contient directives et rapports) | un module qui ignore la directive n'est pas contraint (voir limites) |

## Conséquences
- Le gouverneur de P3 est une **implémentation de référence** testée en simulation ; P1 peut l'adopter telle quelle (`ShedDirective`, `ResourceReport` sont dans l'IDL) ou la remplacer.
- Les modules de P3 publient leur rapport (affect, audio, intuition, simulation, modèle temporel) ; **les services sur requête** (savoir, introspection, index vectoriel, attention) n'en publient pas par tick : leur coût est borné par requête, pas par période.
- Le calcul est **modélisé** (unités déclarées), pas mesuré en cycles du processeur ; la mesure en temps réel du pas du banc est un majorant (G3, budgets).

## Actions
- [ ] P1 : brancher `ShedDirective` / `ResourceReport` sur l'ordonnanceur et les cgroups réels.
- [ ] P4 : mesurer les budgets sur le calculateur cible ; calibrer `capacity_millicores`.
