# ADR-0004 : Stockage de la mémoire (DO-6)

**Statut :** Proposé  
**Date :** 2026-11-22  
**Décideur :** propriétaire du projet  
**Réf. cahier des charges :** DO-6, MEM-01, MEM-06, MEM-08, MEM-11

## Contexte
MEM-01 : un journal d'événements en ajout seul est la source de vérité, les représentations en sont dérivées et reconstructibles. MEM-08 : écritures transactionnelles, perte ≤ 5 s après coupure brutale, intégrité vérifiée au démarrage. La recommandation du cahier des charges : journal append-only + SQLite en mode WAL, à revoir si MEM-06 échoue.

Point propre à macOS : `fsync()` n'y garantit pas que les données sont sur le support (le cache du disque n'est pas vidé) ; `fcntl(F_FULLFSYNC)` le garantit, en plus lent. SQLite expose ce comportement par `PRAGMA fullfsync` (désactivé par défaut) — à confirmer dans la documentation SQLite à l'implémentation.

## Décision
1. **Journal** : le format ACAILOG v1 (livré, testé : CRC par enregistrement, lecture tolérante à la troncature) devient la base du journal de la mémoire (MEM-01). Il évoluera (index, rotation) au besoin.
2. **Représentations dérivées** (épisodique, sémantique, associations) : SQLite en mode WAL, comme recommandé ; **à valider par les mesures MEM-06 en P1** (rappel p95 ≤ 50 ms et ≤ 300 ms sur un million d'éléments).
3. **Durabilité** : `durable_sync()` (déjà : F_FULLFSYNC sur macOS, `fdatasync` sous Linux). La fréquence de synchronisation se règle à partir de la mesure « durable_sync » de `acai_bench` pour tenir la perte ≤ 5 s sans saturer le disque.
4. Le test « 100 coupures aléatoires » (MEM-08) se fait **sur le matériel cible**, pas sur le Mac.

## Options considérées
| Option | Pour | Contre |
|---|---|---|
| A. Journal ACAILOG + SQLite WAL (proposée) | composants éprouvés (R9), reconstructible, déjà partiellement livré | deux formats à maintenir |
| B. SQLite seul | un seul format, transactions | le journal n'est plus « source de vérité » ordonnée et simple à rejouer |
| C. Base clé-valeur embarquée (LSM) | écriture rapide | dépendance de plus ; moins de requêtes relationnelles pour le rappel associatif |

## Conséquences
- MEM-11 (moteur de mémoire isolé) : le processus mémoire possède le journal ; les autres modules passent par le bus.
- Les index vectoriels restent facultatifs et reconstructibles (MEM-10).

## Actions
- [ ] P1 : mesurer MEM-06 avec SQLite WAL sur des données réalistes ; revoir A si ça échoue.
- [ ] P1 : confirmer `PRAGMA fullfsync` et `checkpoint_fullfsync` dans la documentation SQLite et les activer sous macOS.
