# ADR-0002 : Middleware (DO-4)

**Statut :** Proposé  
**Date :** 2026-11-22  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** DO-4, PLT-07, PRN-11, R6

## Contexte
PLT-07 demande un bus abstrait (publier, s'abonner, requête/réponse) avec deux implémentations : en mémoire et ROS 2 ; « ROS 2 n'est pas le cœur cognitif ». DO-4 demande de figer une distribution ROS 2 LTS et un RMW (Cyclone DDS, Fast DDS, Zenoh) par benchmark.

Faits vérifiés le 2026-11-22 (docs.ros.org, annonce de la version) :
- **ROS 2 Lyrical Luth** (mai 2026) est une version LTS annoncée supportée jusqu'en mai 2031. Tier 1 : Ubuntu 26.04 (amd64 et arm64), Windows 11. Tier 2 : RHEL 10. **Tier 3 : macOS**, Ubuntu 24.04, Debian Trixie.
- Sur une plateforme Tier 3, il faut compiler ROS depuis les sources, et l'équipe ROS n'y exécute pas ses tests.
- RMW en Tier 1 : Fast DDS (défaut), Cyclone DDS, Zenoh ; Connext (sauf arm64).

## Décision
1. Le **cœur cognitif ne dépend pas de ROS 2** : interface `Bus` + `InMemoryBus` (livrés en P0). P1 à P3 tournent donc nativement sur Mac, avec rejeu.
2. ROS 2 entre **aux frontières** (matériel, processus, outillage) via un second `Bus` (`RosBus`) écrit quand on en a besoin, **au plus tard en P4a**. Distribution visée : Lyrical Luth sur Ubuntu 26.04, en conteneur arm64 sur le Mac et sur le calculateur embarqué.
3. **RMW** : benchmark en P4a sur le matériel réel (latence, gigue, pertes, CPU). Point de départ : le RMW par défaut (Fast DDS), avec Cyclone DDS et Zenoh en comparaison.

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| A. ROS 2 partout, y compris sur Mac | un seul modèle | macOS est Tier 3 : build maison fragile, travail perdu à chaque version |
| B. Bus abstrait + ROS 2 aux frontières (proposée) | conforme au cahier des charges ; cœur testable sans ROS ; rejeu déterministe facile | un adaptateur à écrire et à maintenir |
| C. Middleware maison | contrôle total | réinvente DDS ; contraire à PRN-9 et H5 (un seul développeur) |

## Conséquences
- PLT-07 (« deux implémentations ») n'est pas complet à la fin de P0 : **écart assumé**, à solder en P4a.
- L'adaptateur devra faire correspondre `Envelope` et les en-têtes ROS (horodatage, `frame_id`).
- Les `msg_id` et `cause_ids` ne sont pas des concepts ROS : ils voyageront dans les messages, pas dans les en-têtes.

## Actions
- [ ] Figer la distribution (Lyrical Luth) et le conteneur au démarrage de P4a.
- [ ] Écrire `RosBus` et les adaptateurs de messages ; réutiliser le test de contrat du bus mémoire.
- [ ] Benchmark RMW sur le calculateur retenu (ADR-0001).
