# ADR-P4a-04 — Scellement des paramètres de sécurité par HMAC-SHA256

**Statut** : Accepté à titre **provisoire** (banc) · **Date** : 2026-11-24

## Contexte
SEC-07 : les paramètres de A3 sont **signés**, en lecture seule en fonctionnement, et ne changent que par procédure manuelle.
CYB-03 (P4) exigera aussi des mises à jour logicielles signées avec retour arrière.

## Décision
Bloc binaire (disposition unique `sv_params_fields.def`) suivi d'un HMAC-SHA256. Le sceau est vérifié **avant tout décodage**,
puis le bloc est validé (cohérence + bornes SEC-04 et SEC-08). Un bloc invalide ou falsifié laisse A3 en ARRÊT DE PROTECTION
définitif. Aucun message de la liaison ne peut écrire les paramètres ; la réécriture exige un cavalier de programmation physique.

## Options
| Option | Avantage | Inconvénient |
|---|---|---|
| **HMAC-SHA256 (clé symétrique)** | ~100 lignes de C, testé contre les vecteurs RFC 4231, aucune dépendance | la clé réside aussi dans le firmware : qui lit la flash peut forger un bloc |
| Ed25519 (clé publique dans le firmware) | la clé de signature ne quitte pas le poste de l'opérateur | bibliothèque tierce à auditer, plus de code et de flash |

## Conséquences
Acceptable pour un développeur unique sur banc (H5) si la flash est protégée en lecture et la clé hors dépôt. **À remplacer par
Ed25519 avant toute exposition** et au plus tard avec CYB-03. Rotation de clé = nouveau firmware et nouveaux blocs.

## Actions
Protéger la lecture de la flash sur la cible · décider Ed25519 avant G4c · documenter la procédure de réécriture manuelle.
