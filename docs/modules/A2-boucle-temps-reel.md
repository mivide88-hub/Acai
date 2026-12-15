# Fiche de module — A2 boucle temps réel (QUA-03)

| | |
|---|---|
| **Rôle** | Exécuter la boucle de contrôle à période fixe (lecture → mise à jour des contrôleurs → écriture, ROB-05), émettre à chaque cycle la trame de commande qui sert aussi de battement vers A3, publier les échéances manquées. |
| **Phase** | P4a (boucle et mesure de gigue) ; contrôleurs de locomotion et équilibre : P4b/4c. |
| **Code** | `robot/locomotion/rt-loop/` : `rt_loop.hpp/.cpp` (boucle), `safety_client.hpp` (liaison vers A3), `clock_sync.hpp` (PLT-02), `tools/jitter_bench.cpp`. |
| **Données possédées** | compteurs de cycles, échéances manquées, histogramme de gigue (publiés sans verrou). |

## Définition précise de la gigue (ROB-04)

**Gigue** = écart absolu entre l'instant de réveil effectif et l'instant théorique (échéance absolue
`clock_nanosleep(TIMER_ABSTIME)`). Critère : **maximum ≤ 10 % de la période sur 24 h sous charge cognitive maximale**
(1 kHz → 100 µs). Le maximum, pas un centile : c'est la lecture la plus stricte de l'exigence. Un dépassement d'échéance
(cycle plus long que la période) est compté (`deadline_misses`) avec le nombre d'échéances sautées.

## Garanties de conception (QUA-01)

* Aucune allocation, aucune exception, aucun verrou dans la boucle (vérifié : 100 000 cycles, 0 allocation, avec témoin positif).
* Réveil à échéance absolue : pas de dérive cumulée (vérifié : 1 000 cycles = 1 000 périodes exactes).
* `setup()` rapporte ce qui a **réellement** été obtenu (mémoire verrouillée, SCHED_FIFO, cœur isolé, noyau PREEMPT_RT) ;
  `jitter_bench` refuse de conclure à la conformité si cette configuration est incomplète.

## Ce qui n'est PAS validé ici

Les 24 h de gigue sous charge sur le calculateur cible : **le conteneur d'essai n'est ni temps réel ni isolé** (premier essai
de fumée : gigue maximale ≈ 1 ms, résultat explicitement marqué non valable). Procédure B-10 du plan de validation :

```
jitter_bench --period-us 1000 --seconds 86400 --cpu <cœur isolé> --prio 90 --busy-us <charge de la boucle>
# en parallèle : charge cognitive maximale (inférence, mémoire, perception)
```
Sortie : JSON avec `jitter_within_10pct` et `target_configuration_ok` ; code 0 seulement si les deux sont vrais.

## PLT-02 — décalage d'horloge calculateur ⇄ A3

`ClockSync` estime le décalage par échange SYNC/STATUS (voir `interfaces/safety_link.md`), retient l'échantillon de plus petite
borne d'erreur, et publie **un** événement de dégradation à chaque passage au-delà de 1 ms. Vérifié en simulation : 6 000
échanges, dérive 100 ppm, délais asymétriques 100–400 µs avec pics de 5–20 ms : erreur réelle toujours sous la borne annoncée
et sous 1 ms. À valider sur le lien réel (B-11).
