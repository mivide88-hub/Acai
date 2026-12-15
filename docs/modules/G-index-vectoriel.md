# Fiche de module — G : index vectoriel (`memory/vector/`)

Modèle : `docs/fiche-module-modele.md` (QUA-03). Exigence : MEM-10 — l'index vectoriel est **facultatif, reconstructible depuis le journal, et aucune requête critique n'en dépend seul**. Scénario : SC-12 (un objet imaginé ne doit jamais être rappelable).

| Rubrique | Contenu |
|---|---|
| Rôle | Retrouver par **similarité** les épisodes réels qui ressemblent à une requête (« ce qui ressemble à… »), en complément — jamais à la place — de la voie symbolique. |
| Données possédées | **aucune donnée source** : l'index est un dérivé du journal. Il contient un plongement entier (32 composantes `int16`, |v| ≤ 1000) par épisode réel admis, au plus `capacity` épisodes (défaut 100 000, les plus récents). |
| Entrées | les messages d'observation réels du bus (après la barrière de provenance, cible « mémoire épisodique ») ; le journal (`rebuild_from_log`) ; une requête de similarité. |
| Sorties | des réponses de recherche (identifiant de message, score) ; un condensat (`digest()`) ; l'état de santé (`verify()`, `failed()`). Rien n'est publié sur le bus. |
| Budget | CPU : à la demande, hors boucle de cognition (aucun budget par tick, aucun `ResourceReport`). Ajout et éviction en **O(log n)** . Mesuré : le test de 130 000 ajouts (dont 30 000 évictions) tient dans les ~6 s de toute la suite P3 (un balayage linéaire par ajout aurait pris ~40 s). Mémoire : plafonnée par `capacity` (estimation : quelques dizaines de Mo à 100 000 épisodes, non mesurée). |
| Modes dégradés | **absent, vide, défaillant (`set_failed`), corrompu** : `RecallService` répond aux requêtes *critiques* par la voie symbolique seule (inchangée **octet pour octet**), et aux requêtes de similarité par un balayage symbolique plus lent et plus pauvre, avec `degraded = true`. **Corruption** détectée par `verify()`, réparée par `repair()` (recalcul des plongements écartés) ou par reconstruction. **Journal tronqué ou corrompu** : signalé, le préfixe valide est indexé. **Entrée imaginée** (scénario, source `imagination/` ou `intuition/`, étiquette ou identifiant virtuel) : refusée à l'ajout *et* à la reconstruction. |
| Paramètres | `capacity` (100 000) ; l'`Embedder` : `HashingEmbedder` fourni — un hachage de traits (étiquette, cellule de 1 m, cellule de 4 m, minute), **pas un modèle appris** ; l'interface permet d'en brancher un vrai sans toucher à l'index. |
| Tests | `tests/p3/test_vector_index.cpp` (15) : racine carrée entière exacte, cosinus exact et symétrique aux extrêmes, plongeur déterministe, classement avec égalités départagées par identifiant de message, **objets imaginés jamais indexés** (et une campagne d'attaques laisse l'index identique à celui sans attaque), **index incrémental = index reconstruit quel que soit l'ordre d'arrivée et le bruit**, journal tronqué, éviction idempotente, gros index, **effacement à la demande** (propagé : l'index est comme s'il n'avait jamais vu la donnée), corruption détectée et réparée, **requête critique identique octet pour octet** avec l'index absent / vide / défaillant / corrompu / sain, repli de la similarité, impossibilité de rappeler un objet imaginé. G3 : SC-12 (condensat de l'index égal à celui du témoin sans imagination). |
| Métriques | accesseurs : `size()`, `evicted()`, `duplicates()`, `healthy()`, `digest()`, `verify()` ; chaque réponse de `RecallService` dit si elle vient de l'index (`from_index`) ou d'un repli (`degraded`). |

## Pourquoi cette forme

- **Entiers** : plongements en `int16`, similarité cosinus **exacte** en `int64` — aucun flottant, donc le même classement sur toutes les machines, et un condensat comparable entre une reconstruction et un index construit au fil de l'eau.
- **Fonction de l'ensemble, pas de l'ordre** : l'index garde les épisodes les plus récents d'après (temps, identifiant de message) ; deux ordres d'arrivée donnent le même index.
- **Effacement** (`erase_track`, `erase_before`) : une donnée effacée de la mémoire disparaît de ses dérivés ; l'index est une copie, pas une seconde source de vérité.

## Limites connues

- Le plongement par hachage regroupe des épisodes qui **partagent des traits**, pas des épisodes « sémantiquement proches ». C'est suffisant pour tester le contrat (reconstructible, facultatif, jamais d'imaginé) ; la qualité de rappel d'un vrai modèle reste à évaluer (P5/P6).
- Pas de budget de ressources publié (hors boucle de cognition) : si l'index devait servir en continu, il faudrait lui en déclarer un (PRF-03).
- Le journal est la seule source : un journal perdu est un index perdu (c'est le contrat, pas un défaut).
