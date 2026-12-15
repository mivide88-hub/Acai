# ADR-0008 : les phases ajoutent à l'IDL par fragments

**Statut :** Proposé  
**Date :** 2026-11-29  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** PLT-03 (IDL unique), QUA-05, ADR-0005

## Contexte
P1 et P2 avancent en parallèle et modifient toutes deux `interfaces/acai.idl.json`. Un fichier JSON édité à la main par deux branches produit des conflits difficiles à résoudre, et les fichiers générés (C++, Python, gel) en découlent.

## Décision
Une phase livre ses ajouts sous forme de **fragment** (`interfaces/fragments/<phase>.idl.json`) que `tools/idl_apply_fragment.py` insère dans l'IDL sans reformater le reste (4 lignes d'origine touchées : la version et les virgules de fin de tableau). Une collision de nom avec une définition différente est refusée (rien n'est écrit) ; une définition identique est ignorée (idempotent) ; la version de l'IDL ne baisse jamais. Ensuite : `python3 tools/idl_gen.py --freeze`.

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| A. Fragments + outil (retenue) | fusion triviale quel que soit l'ordre ; collisions explicites | un outil de plus (100 lignes, testé) |
| B. Édition manuelle | rien à écrire | conflits à chaque fusion |
| C. Plusieurs IDL avec imports | séparation nette | générateur à étendre, gel à repenser |

## Conséquences
Les tests de P0 qui supposaient le contenu **exact** de l'IDL (liste des messages, version `0.2.0` figée en dur) ont été rendus relatifs : ils valent pour toutes les phases.

## Actions
- [ ] P1 : livrer ses ajouts en fragment.
