# ADR-0003 : Simulateur (DO-5)

**Statut :** Proposé — **écart avec la recommandation du cahier des charges**  
**Date :** 2026-11-22  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** DO-5, SIM-04, H3, ROB-07

## Contexte
Le cahier des charges recommande Gazebo pour P1 et P2 (intégration ROS 2), MuJoCo pour la dynamique et la prédiction, Isaac Sim seulement avec un GPU NVIDIA.

Faits vérifiés le 2026-11-22 :
- **Gazebo Jetty** : paquets Homebrew précompilés pour macOS Sequoia sur Apple Silicon ; sur les autres versions de macOS, compilation depuis les sources (« peut prendre beaucoup de temps »).
- **Gazebo Harmonic et Fortress** : support macOS arrêté le 2027-01-10 (annonce du PMC, 2026-11-07).
- **MuJoCo** : binaires précompilés pour macOS (universal), `pip install mujoco`.
- **Isaac Sim** : exige un GPU NVIDIA (d'après le cahier des charges lui-même) : inutilisable sur Mac.

## Décision
1. **P1 et P2 : pas de simulateur physique.** Les scénarios sont pilotés par `sim/` (déjà livré : horloge simulée, PRNG à graine, enregistrement et rejeu) : SC-1 à SC-5 et SC-8 n'ont besoin ni de physique ni de rendu.
2. **P3 : MuJoCo** en natif sur Mac pour la prédiction et la simulation interne (SIM-04), derrière une interface de moteur physique remplaçable.
3. **Gazebo** : reporté à la préparation de P4a, dans un conteneur ou une VM Linux (ou sur le calculateur), quand ROS 2 entre en jeu (ADR-0002).
4. **Isaac Sim** : hors périmètre tant qu'il n'y a pas de GPU NVIDIA.

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| A. Gazebo dès P1 (recommandation du cahier des charges) | intégration ROS 2 directe | ROS 2 et Gazebo fragiles sur Mac ; inutile tant qu'il n'y a pas de physique à simuler |
| B. Scénarios `sim/` en P1–P2, MuJoCo en P3, Gazebo en P4a (proposée) | tout tourne en natif et de façon déterministe ; peu de dépendances | Gazebo arrive tard ; l'écart sim/réel (R4) se mesure plus tard |
| C. Isaac Sim | rendu réaliste | NVIDIA seulement |

## Conséquences
- Le contrat de capteur simulé reste celui de l'IDL (`ImuSample`, `Observation`) : changer de simulateur ne touche pas le reste (OBJ-7).
- Le risque R4 (écart simulation/réel) est traité à partir de 4a, comme prévu.

## Actions
- [ ] Choisir MuJoCo ou un autre moteur physique en début de P3 (comparaison MuJoCo, Bullet, Jolt prévue par la section 9).
- [ ] Valider l'écart avec le propriétaire (Gazebo : P4a au lieu de P1).
