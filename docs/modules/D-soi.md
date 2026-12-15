# Fiche de module — D : modèle de soi (`cognition/self/`)

Modèle : `docs/fiche-module-modele.md` (QUA-03). Exigences : SOI-01, SOI-02 (P2), **SOI-03 et SOI-04 (P3)**. Trois composants : le modèle de soi (état et capacités), le service « savoir » et le service d'introspection.

## 1. Modèle de soi minimal (SOI-01, SOI-02)

| Rubrique | Contenu |
|---|---|
| Rôle | Savoir et dire ce que le robot peut faire (capacités, conditions, limites actuelles) et dans quel état il est. |
| Données possédées | table des modules vus (dernier `ModuleHealth`), état de soi agrégé, registre des capacités. |
| Entrées | `Tick`, `ModuleHealth`, `BatteryState`, `SafetyStatus`, `ModeTransition`, `GoalState`, `AttentionFocus` (budgets). |
| Sorties | `SelfState` (état, ≥ 1 Hz, immédiatement sur changement de mode, de sécurité, de but ou de panne, au plus 10 Hz), `CapabilityState` (sur changement seulement, version croissante). |
| Budget | négligeable. |
| Modes dégradés | module muet depuis plus de 3 s : tenu pour **en panne** (`module:<nom>:silent`) ; perception ou locomotion en panne : capacités correspondantes indisponibles. |
| Paramètres | `SelfConfig` : période 1 s, péremption 3 s, seuil de charge basse 300 ‰, plafonds de vitesse, point de recharge défini. |
| Tests | `tests/p2/test_attention_self.cpp` : publication ≥ 1 Hz, agrégation, module muet, capacités selon les conditions. |
| Métriques | compteurs : publications, version des capacités, erreurs de décodage. |

### Capacités (SOI-01)

`navigate`, `explore`, `dock`, `perceive_vision`, `hold` (P2). Chacune porte sa condition de validité et sa limite actuelle, ou la raison de son indisponibilité (« indisponible : la vision est perdue », « charge 25,0 % sous le seuil bas »…). La fonction `compute_capabilities` est pure : testable et rejouable.

**Étendu en P3** : un module optionnel déclare ses propres capacités avec `SelfModel::add_capability_source` (recalculées à chaque `Tick`). P3 en ajoute deux, `p3_capabilities(...)` : **`hear`** (réseau de micros en service : voix, direction, événements, bruit inhabituel — « indisponible : micros muets ou en panne ») et **`simulate`** (service de simulation en service *et* charge supportable : « simulation spéculative délestée : surcharge » quand le gouverneur l'a coupée). Sans ces sources, les sorties de P2 sont inchangées (les tests de P2 passent sans modification).

## 2. Service « savoir » (SOI-03) — `self/knowledge.hpp`

| Rubrique | Contenu |
|---|---|
| Rôle | Répondre à une question « je sais », « incertain » ou « j'ignore » **d'après la confiance et la couverture de la mémoire**. Ne pas avoir vu n'est pas avoir vérifié. |
| Données possédées | aucune : le moteur est une fonction pure de (question, mémoire, instant). Il ne garde que ses compteurs. |
| Entrées | `KnowledgeQuery` sur le service `/self/ask` (nature : position d'une entité, présence d'une classe dans une zone, dernière fois vue ; piste ou étiquette, fenêtre, zone). Une `KnowledgeSource` (la mémoire : point d'intégration vers P1 ; double de test `sim/standins.hpp`). |
| Sorties | `KnowledgeAnswer` (`know` / `uncertain` / `unknown`, confiance et couverture en ‰, texte en français, ≤ 8 identifiants d'indices cités) rendue à l'appelant **et** publiée sur `/self/answers` (source `self/knowledge`, provenance inférée) pour être journalisée et rejouée. |
| Règles | « je sais » : un indice assez fiable *après décroissance par l'âge* (≥ 700 ‰) **et** une zone assez regardée (≥ 500 ‰) ; ou une **absence constatée** dans une zone presque entièrement (≥ 800 ‰) et récemment (< 30 s) observée. « incertain » : indice trop faible, trop vieux ou trop peu couvert ; ou pas d'indice et zone à demi vue. « j'ignore » : pas d'indice et couverture < 300 ‰, ou sujet inconnu. **Jamais « je sais » sans indice ni couverture.** Demi-vie de la confiance : 1 h pour un meuble, 5 min par défaut, 20 s pour une personne ou un animal. « Dernière fois vue » est un fait passé : il ne décroît pas. |
| Budget | à la demande ; pas de rapport de ressources par tick. |
| Modes dégradés | question illisible, étiquette hostile, valeurs d'indice hostiles : désamorcées, jamais copiées dans le texte ; source qui renvoie plus de 256 indices : tronquée et tenue pour défaillante ; sujet inconnu : « j'ignore » ; **un objet inventé par la simulation n'est jamais connu de la mémoire** (SC-12 : « Non : aucune entité « ghost » dans la zone, observée à 100 % »). |
| Paramètres | `KnowledgeConfig` (validée : seuils cohérents) : seuils ci-dessus, fenêtre par défaut 60 s (max 24 h), rayon ≤ 50 m, rayon de sonde 1,5 m, listes d'étiquettes mobiles et statiques. Valeurs initiales, **à calibrer sur les scénarios de P1**. |
| Tests | `tests/p3/test_knowledge.cpp` (15) : décroissance exacte aux demi-vies, table de décision et seuils exacts, jamais « je sais » sans indice ni couverture, relations métamorphiques (plus de couverture ou de confiance ne nuit jamais ; l'âge n'aide jamais), réponses pures et indépendantes de l'ordre, valeurs hostiles, thread-safety, objet imaginé jamais connu. G3 : SC-12. |
| Métriques | `answered()`, `unreadable()`, `count(statut)` (réponses par statut) ; chaque réponse est dans le journal. |

## 3. Introspection (SOI-04) — `self/introspection.hpp`

| Rubrique | Contenu |
|---|---|
| Rôle | Dire ce qui est en cours de traitement, **pourquoi** (références de décisions) et ce qui est suspendu. |
| Données possédées | aucune donnée propre : le moteur se nourrit **uniquement de messages publiés** (buts, foyer d'attention, requêtes et statuts de simulation, délestage, rapports de ressources). Sa réponse est donc une fonction pure de ce que le journal contient : rejouable, vérifiable, jamais plus riche que la réalité publiée (PLT-10). |
| Entrées | `GoalState`, `AttentionFocus`, `SimulationRequest`, `SimulationStatus`, `ShedDirective`, `ResourceReport` ; requête `IntrospectionRequest` sur le service `/self/introspect`. |
| Sorties | `IntrospectionReply` : liste « en cours » (but actif, foyer, simulations en cours, modules à ≥ 10 mc), liste « suspendu » (buts suspendus ou à revalider, classes délestées avec leur niveau et leur raison, simulations interrompues récemment), texte de synthèse ; chaque élément porte sa référence de décision (`decision_id`, 0 = « aucune décision n'y renvoie »). Rendue à l'appelant et publiée (`/self/introspection`, source `self/introspection`). |
| Budget | à la demande. |
| Modes dégradés | requête illisible : réponse « illisible », service vivant ; listes bornées à 16 éléments, 256 buts mémorisés (les terminés évincés d'abord), 8 simulations interrompues ; rapports de ressources de plus de 10 s ignorés ; chaînes hostiles désamorcées (UTF-8 propre, tronquées). |
| Paramètres | `IntrospectionConfig` : 16 éléments par liste, péremption 10 s, seuil « au repos » 10 mc, texte ≤ 1200 octets, raison ≤ 160. |
| Tests | `tests/p3/test_introspection.cpp` (15) : robot au repos, but actif avec sa raison et sa décision, suspendus, **indépendance de l'ordre d'arrivée**, foyer, simulations, délestage (accords en genre et en nombre pour chaque classe), modules occupés, bornes, rejeu identique, **honnêteté fonctionnelle** (aucun texte ne revendique un vécu : `has_experiential_claim`), concurrence (3 fils interrogent pendant que 300 messages arrivent — vérifié sous ThreadSanitizer). |
| Métriques | `answered()`, `unreadable()` ; chaque réponse est dans le journal. |

## Limites connues

- La mémoire de P1 n'est pas dans ce dépôt : `KnowledgeSource` en est le point d'intégration, avec un contrat écrit (`evidence` ne renvoie que ce que la mémoire contient ; `coverage` dit la part réellement regardée, pas une estimation optimiste). Les seuils sont des valeurs de départ.
- Les réponses sont des **gabarits français** (pas de modèle de langage, PRN-10) : fiables et vérifiables, mais peu variées.
- Les deux services publient leur réponse **pendant qu'ils tiennent leur verrou** (le compteur de messages de l'éditeur n'est pas partageable entre fils) : un abonné à `/self/answers` ou `/self/introspection` ne doit pas rappeler le service de façon synchrone depuis son rappel (interblocage). Aucun module du dépôt ne le fait.
