# Conventions (contrats de P0)

Ces règles sont gelées avec l'IDL v0.1. Les changer demande un ADR.

## 1. Temps (PLT-01)
- Une seule horloge monotone de référence : `MonotonicClock` (`std::chrono::steady_clock`), en **nanosecondes**, `int64`.
- `SimClock` : horloge pilotée à la main, pour les scénarios et le rejeu. Les composants lisent **l'horloge qu'on leur injecte**, jamais l'heure du système.
- Chaque message porte `capture_time_ns` (quand le capteur a vu la chose) et `publish_time_ns` (quand le bus l'a reçue). Un événement dérivé hérite du `capture_time_ns` de sa cause.
- Sur Apple Silicon la résolution réelle de l'horloge est plus grossière que 1 ns : `acai_bench` la mesure (« plus petit pas observé »).

## 2. Repères et unités (section 8.1)
- Unités SI : m, s, rad, kg, N. Probabilités dans [0, 1].
- Repères ROS : x avant, y gauche, z haut (REP-103) ; `map`, `odom`, `base_link` (REP-105). `frame_id` est dans l'enveloppe.
- Quaternion = (x, y, z, w). Covariance de pose = 6×6 en ligne, ordre (x, y, z, rx, ry, rz) comme `PoseWithCovariance` de ROS.

## 3. Identifiants
- `msg_id` (64 bits) = hash FNV-1a 32 bits de la source (poids forts) + compteur 32 bits. Le bus refuse deux sources dont le hash entre en collision.
- `cause_ids` contient des `msg_id` : ils sont donc globaux (PLT-04, chaîne de causalité).
- `validity_ms = 0` signifie « sans péremption ».

## 4. Classes de données et topics (PLT-05)
`Qos` : `stream` (dernier gagnant), `event` (livraison fiable, ordre par source), `state` (un propriétaire, version), `command`.
La classe est fixée **par l'IDL** pour chaque message, pas par l'appelant. Topics : `/domaine/nom` ; `*` est réservé aux abonnés « tout ».

| Topic | Message | Classe |
|---|---|---|
| `/sensors/imu` | `ImuSample` | stream |
| `/perception/observations` | `Observation` | event |
| `/world/events` | `ChangeEvent` | event |

## 5. Déterminisme (PLT-10)
Rejouer les **entrées** d'un enregistrement dans un système neuf doit régénérer exactement les mêmes sorties, octet pour octet. Pour ça :
- exécution mono-thread pilotée par `SimClock` (le bus mémoire livre de façon synchrone, dans l'ordre de publication, abonnés dans l'ordre d'abonnement) ;
- aucune lecture de l'heure système, aucun `std::random_device` ;
- PRNG maison (`SplitMix64`) : les distributions de `<random>` diffèrent entre libstdc++ et libc++, donc entre Linux et macOS ;
- calculs flottants à arrondi unique (conversion entier → double puis une division) : pas de `sin`/`log`, pas de multiply-add fusionné, pour rester identique entre x86-64 et arm64.

## 6. Encodage IDL canonique
Little-endian, sans remplissage, sans alignement.

| Type | Encodage |
|---|---|
| `u8…u64`, `i8…i64` | taille fixe |
| `f32`, `f64` | bits IEEE-754 |
| `bool` | 1 octet, 0 ou 1 (autre = erreur) |
| `string` | `u32` longueur + octets UTF-8 |
| `list<T>` | `u32` nombre + éléments (nombre > octets restants = erreur) |
| `array<T,N>` | N éléments, sans préfixe |
| `optional<T>` | `u8` 0 ou 1, puis la valeur si 1 |
| `enum` | son entier sous-jacent (valeur inconnue acceptée à la lecture) |
| `struct` | ses champs dans l'ordre de l'IDL |

Le décodage est strict : tampon tronqué ou octets en trop = échec, jamais de lecture hors tampon (testé sur chaque préfixe tronqué).

## 7. Versions et gel
- Chaque message a une version SemVer ; l'IDL a un `idl_version`. Pas de rétro-compatibilité de schéma tant qu'on est en 0.x.
- `acai.idl.lock.json` mémorise une empreinte par définition (dépendances comprises). `tools/idl_gen.py --check` (test `idl_frozen`) échoue si le contrat a bougé sans `--freeze`, et `--freeze` refuse tout changement non versionné.

## 8. Format d'enregistrement ACAILOG v1
```
fichier        := en-tête enregistrement*
en-tête        := "ACAILOG1" | u32 format_version (=1) | u32 réservé (=0)          16 octets
enregistrement := u32 longueur_corps | corps | u32 crc32(corps)
corps          := u16 longueur_topic | topic | Envelope | u32 longueur_payload | payload
```
Le lecteur renvoie `End` (fin propre), `TruncatedTail` (coupure brutale : tous les enregistrements complets restent lisibles) ou `Corrupt` (CRC faux ou longueur invalide).
