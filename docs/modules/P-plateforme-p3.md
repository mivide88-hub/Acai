# Fiche de module — P : plateforme de P3 (gouverneur de charge, provenance, pose, trigonométrie)

Modèle : `docs/fiche-module-modele.md` (QUA-03). Exigences : PRF-03, PRF-04 (gouverneur), PLT-10 et SC-12 (provenance, pose), PLT-01/PLT-10 et ADR-0007 (calcul déterministe). Décisions : ADR-0011, ADR-0012, ADR-0013, ADR-0015. Code : `cognition/include/acai/p3/` et `platform/include/acai/platform/`.

Quatre pièces transverses, communes à tous les modules de P3. Elles n'ont pas de logique « cognitive » : elles tiennent des **garanties**.

## 1. Gouverneur de charge (`p3/load_governor.hpp`)

| Rubrique | Contenu |
|---|---|
| Rôle | Lire le budget et l'usage que chaque module déclare, et, en cas de surcharge, ordonner le délestage **dans l'ordre de PRF-04**. Il ne touche à aucun module : il publie un ordre que chacun applique à sa part. |
| Données possédées | la table des rapports (≤ 64 composants), le niveau de délestage, la dernière directive, l'historique des changements de niveau. |
| Entrées | `ResourceReport` (`/sched/resources`, un par module et par tick), `Tick`. |
| Sorties | `ShedDirective` (`/sched/shed`, source `sched/shed`) : niveau 0 à 5, part autorisée (‰) de chacune des sept classes, raison en français, version. Republiée au moins toutes les secondes (modules qui arrivent tard). |
| Budget | négligeable (une somme sur ≤ 64 lignes par tick) ; l'ordonnanceur de P1 possède PRF-03/04 : ce gouverneur en est une **implémentation de référence testée en simulation**, que P1 peut adopter telle quelle ou remplacer (ADR-0013). |
| Modes dégradés | **module muet** (rapport de plus de 1 s) : ignoré, jamais attendu. **Table pleine** ou rapport illisible : ignoré, compté. **Classe délestée** : on ne voit plus sa consommation, sa dernière demande est donc **oubliée linéairement en 600 ticks (60 s)** pour qu'elle revienne si la surcharge a disparu ; une surcharge persistante est re-testée au plus une fois par minute, au prix d'un tick. |
| Paramètres | capacité 4000 mc ; entrée à **900 ‰** de charge (un cran de plus, un cran par tick) ; sortie quand la charge *prévue après retour de la classe libérée* reste sous **700 ‰** pendant **20 ticks** (2 s) ; péremption 1000 ms ; oubli 600 ticks (0 = jamais) ; republication 1000 ms. |
| Ordre de délestage | 1 consolidation hors ligne → 2 simulation spéculative → 3 rappel profond et langage → 4 perception hors zones d'intérêt et hautes résolutions → 5 fréquence de la cognition (÷ 2). **Jamais délestés** (classe `essential`) : superviseur de sécurité, boucle temps réel, estimation d'état, perception minimale de sécurité, écriture du journal. |
| Tests | `tests/p3/test_governor.cpp` (14) : ordre de PRF-04, un cran par tick, arrêt dès que la charge tient, hystérésis (pas de battement), retour d'une classe dont la charge a disparu en temps borné, surcharge persistante re-testée, invariance par changement d'échelle, modules muets, entrées hostiles, republication. G3 : SC-6 (13 contrôles + un **témoin sans gouverneur** qui doit échouer : 399 échéances de perception manquées contre 0) et `BUD.*`. |
| Métriques | `level()`, `load_permille()`, `directives_sent()`, `level_changes()`, `decode_errors()`, `level_history()`. |

## 2. Barrière de provenance (`platform/provenance.hpp`)

| Rubrique | Contenu |
|---|---|
| Rôle | Décider si un message peut entrer dans un état **observé** (modèle du monde, mémoire épisodique, index vectoriel, pistes de l'attention) : jamais un objet imaginé. Fonction **pure** ; la barrière compte chaque verdict. |
| Données possédées | des compteurs de verdicts ; aucun état métier. |
| Entrées / sorties | un message (topic, source, enveloppe, charge) → un verdict (`AdmitVerdict`) et sa raison. |
| Verrous | cinq, indépendants : (1) l'éditeur force la provenance « imaginée » ; (2) la provenance est répétée dans la charge, une contradiction est refusée ; (3) les sources `imagination/` et `intuition/` et le topic `/imagination/` ne sont jamais une observation ; (4) les consommateurs n'écoutent que leurs topics d'observation *et* passent le filtre ; (5) un identifiant de piste virtuel (`kVirtualTrackIdBit`, bit 62) est refusé sous toute source et toute étiquette. |
| Tests | `tests/p3/test_provenance.cpp` (18) : refus par verrou, relations métamorphiques (changer la source ou l'étiquette d'une observation admise change le verdict), fuzzing de charges aléatoires et de mutations d'octets d'un scénario valide, une campagne d'attaques laisse le monde et la mémoire **identiques** à l'exécution sans attaque. G3 : SC-12 (13 contrôles, 14 attaques de republication). |
| Limite connue | **le bus n'authentifie pas les sources** : une charge forgée avec une source, une étiquette et un identifiant ordinaires n'est pas détectée. C'est la frontière de sécurité de P4 qui l'arrête (ADR-0010, ADR-0012). |

## 3. Suiveur de pose (`p3/pose.hpp`)

| Rubrique | Contenu |
|---|---|
| Rôle | Rendre « où suis-je ? » à l'attention (distance au robot) et à l'affect (proximité) **à partir du bus**, donc du journal : une entrée lue ailleurs rend le rejeu infidèle (ADR-0015 ; SC-13 l'avait montré : quatre messages de focus manquaient au journal rejoué). |
| Entrées / sorties | `RobotPose` (`/state/pose`, source `hal/pose` en simulation ; produit par P1 en production) → dernière pose valide. |
| Modes dégradés | pose non finie ou illisible : comptée et ignorée (on garde la dernière valide) ; estimation plus ancienne que la courante : n'écrase pas ; **aucune pose reçue** : position (0, 0) et `known()` faux, que le consommateur peut dire. Une pose n'est jamais imaginée (même barrière). |
| Tests | `tests/p3/test_pose.cpp` (5), dont un lecteur concurrent. |

## 4. Trigonométrie déterministe (`platform/detmath.hpp`)

| Rubrique | Contenu |
|---|---|
| Rôle | `det_sin`, `det_cos`, `det_atan2` avec les seules opérations `+ - * / sqrt` : **identiques au bit près** sur toute plateforme IEEE 754 compilée sans multiply-add fusionné (`-ffp-contract=off`). La libm n'offre pas cette garantie (glibc, libm d'Apple et musl diffèrent d'un dernier bit), ce qui casserait le rejeu inter-plateformes des azimuts sonores et des cibles d'attention (ADR-0011). |
| Domaine | `|x| ≤ 1e4` rad pour sin/cos ; hors domaine ou non fini : 0. Erreur absolue < 1e-12 sur le domaine d'usage (mesurée contre la libm dans les tests seulement). |
| Tests | `tests/p3/test_detmath.cpp` (8) : exactitude, symétries, extrêmes, **empreinte figée des valeurs**, et un **contrôle de source** — aucun en-tête publié des modules n'appelle une fonction transcendante de la libm (le lecteur du contrôle est lui-même testé sur des cas piégés : commentaires, chaînes, appels de membres, séparateurs de chiffres). |
| Vérifié | gcc 13.3 et clang 18.1.3 (x86-64) produisent des journaux **identiques octet pour octet** (SC-6 : 10,8 Mo ; SC-13 : 2,0 Mo). |
| Reste à faire | l'empreinte sur **arm64 / macOS** (liste de contrôle dans `docs/validation/G3.md`). |
