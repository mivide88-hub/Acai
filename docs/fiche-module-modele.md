# Fiche de module — modèle (QUA-03)

Une fiche par module, mise à jour avec le code (définition de « terminé », QUA-06).

| Rubrique | Contenu |
|---|---|
| Rôle | une phrase |
| Données possédées | ce que **seul** ce module écrit (PRN-4) |
| Entrées | topics lus (message, classe de données) |
| Sorties | topics publiés ; requêtes servies |
| Budget | cœurs-équivalents, mémoire, latence p95 (PRF-03) : mesuré, pas deviné |
| Modes dégradés | normal, ralenti, indisponible, récupération (PRN-8) |
| Paramètres | nom, unité, valeur par défaut, modifiable à chaud ? |
| Tests | contrat, intégration par rejeu, propriétés/fuzzing, performance |
| Métriques | ce qu'il publie dans `ModuleHealth` |

---

## Exemple rempli : `platform/bus` (bus mémoire)

| Rubrique | Contenu |
|---|---|
| Rôle | Distribuer les messages entre modules d'un même processus, de façon synchrone et ordonnée. |
| Données possédées | la table des abonnés, des services et des préfixes de source. |
| Entrées / sorties | `publish`, `subscribe`, `serve`, `request`, `register_source`. |
| Budget | mesuré par `acai_bench` (ligne « bus mémoire ») ; aucun budget fixé avant P1. |
| Modes dégradés | pas d'état dégradé : un abonné lent ralentit l'éditeur (livraison synchrone) → les abonnés lourds passeront par une file bornée (PLT-08, P1). |
| Paramètres | aucun. |
| Tests | `bus_*`, `publisher_*`, `subscription_may_outlive_its_bus` ; sous TSan : `bus_is_safe_under_concurrent_publishers_and_subscribers`. |
| Métriques | à ajouter en P1 (profondeur, pertes). |
