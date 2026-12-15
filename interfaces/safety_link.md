# Liaison de sécurité calculateur ⇄ superviseur A3 — protocole v1

Exigences : CYB-02 (protocole minimal vérifié : longueur, CRC, numéro de séquence), SEC-04 (battements), SEC-07 (aucune voie
d'écriture vers les paramètres), PLT-02 (horodatage pour la synchronisation d'horloge). Implémentation de référence unique :
`robot/safety-firmware/src/sv_link.c` (C, utilisée telle quelle par le firmware, les tests et le client C++ du calculateur).

## Trame (octets, little-endian)

| Offset | Taille | Champ | Remarque |
|---|---|---|---|
| 0 | 1 | `0xA5` | début de trame 1 |
| 1 | 1 | `0x5A` | début de trame 2 |
| 2 | 1 | version | `1` ; toute autre valeur est rejetée **même avec un CRC correct** |
| 3 | 1 | type | voir ci-dessous |
| 4 | 2 | longueur `n` | charge utile, 0 à 256 |
| 6 | 2 | séquence | un compteur **par flux** (CMD, HB_COG, divers), modulo 2¹⁶ |
| 8 | n | charge utile | |
| 8+n | 4 | CRC-32 | ISO-HDLC (zlib), calculé sur les octets 2 à 8+n−1 |

Taille : 12 octets de surcharge, 268 octets au maximum. Le CRC-32 détecte toutes les erreurs de 1 à 3 bits à ces longueurs
(vérifié : 499 816 trames corrompues refusées, 0 acceptée, voir `docs/validation/host-report.md`). **Le CRC n'est pas une
authentification** : la liaison est point à point à l'intérieur du robot et A3 n'a aucune interface réseau (CYB-02).

## Messages

| Type | Sens | Charge utile | Rôle |
|---|---|---|---|
| `0x01` CMD | locomotion → A3 | 7 + 15·n octets : `cycle u32`, `validité_ms u16`, `n u8`, puis par articulation `mode u8`, `consigne f32`, `plafond_vitesse f32`, `plafond_effort f32`, `niveau u16` | commande bas niveau **et battement de la locomotion** (une trame par cycle, ≥ 100 Hz) |
| `0x02` HB_COG | cognition → A3 | 5 octets : `compteur u32`, `mode_exécutif u8` | battement de la cognition (≥ 10 Hz) ; le compteur doit progresser |
| `0x03` REQ_STATE | hôte → A3 | 1 octet : état demandé (0 à 3) | **resserrer** l'état ; une demande pas plus restrictive est refusée et journalisée |
| `0x04` REQ_RECOVER | hôte → A3 | aucune | demande de remontée d'un cran ; valable `recover_req_ttl_us` (500 ms) : à renvoyer tant qu'elle est voulue |
| `0x05` SYNC | hôte → A3 | 8 octets : `t1 u64` (ns, horloge hôte) | mesure du décalage d'horloge |
| `0x81` STATUS | A3 → hôte | 54 octets (voir `sv_status_t`) | état de sécurité, défauts, âges des battements, écho SYNC ; **≥ 100 Hz** |
| `0x82` EVENT | A3 → hôte | 18 octets : `t_us u64`, `code u16`, `a i32`, `b i32` | transitions, saturations, rejets, épreuve de l'arrêt d'urgence |

Aucun message ne permet de lire ou d'écrire les paramètres de sécurité, de désactiver le superviseur ou de le contourner
(SEC-07) : les paramètres n'entrent que par le bloc scellé chargé au démarrage (`tools/params_tool.py`).

## Fraîcheur et battements

* Un CMD ou HB_COG n'est pris en compte que si `(int16)(séq − dernière_séq) > 0`. Une trame **dupliquée ou rejouée ne prouve
  pas que l'émetteur est vivant** : elle ne rafraîchit pas le battement (testé : trame rejouée à 1 kHz → arrêt de protection
  ≈ 50 ms après la dernière trame fraîche).
* HB_COG exige en plus que `compteur` progresse (`(int32)(c − dernier) > 0`) : un émetteur qui renvoie des trames fraîches
  mais dont la boucle cognitive est figée est tenu pour muet.
* Silence de la locomotion > 50 ms → ARRÊT DE PROTECTION ; silence de la cognition > 500 ms → RESTREINT, > 5 s → ARRÊT
  CONTRÔLÉ (SEC-04, valeurs initiales, bornées par le validateur de paramètres).
* Le battement de la locomotion **est** la trame de commande : une boucle qui n'a rien à commander envoie une commande de
  maintien. Cela évite qu'un fil de battement indépendant continue de battre alors que la boucle de contrôle est bloquée.

## Resynchronisation

Le décodeur travaille octet par octet dans un tampon borné : il cherche `A5 5A`, lit l'en-tête, vérifie version et longueur,
attend la trame complète, vérifie le CRC. En cas d'échec il écarte **un seul octet** et recommence : une trame valide cachée
derrière un en-tête corrompu est retrouvée (délai maximal : une trame). Un débordement jette les octets les plus anciens
(compteur `overflows`). Compteurs publiés : `crc_errors`, `len_errors`, `resyncs`.

## Débit

CMD à 12 articulations : 187 + 12 = 199 octets ; à 500 Hz : ≈ 100 ko/s, soit ≈ 1 Mbit/s utile (10 bits par octet en UART 8N1).
Prévoir une UART ≥ 2 Mbaud (3 Mbaud recommandé), ou SPI / USB / Ethernet dédié. Les flottants sont en IEEE-754 binaire32.

## Synchronisation d'horloge (PLT-02)

L'hôte envoie `SYNC(t1)`. A3 renvoie dans son prochain STATUS `t1` (écho), `t2` (instant de réception) et `t3` (instant
d'émission), en µs sur **son** horloge. Avec `t4` (réception côté hôte) : décalage = ((t2−t1)+(t3−t4))/2, aller-retour =
(t4−t1)−(t3−t2). `clock_sync.hpp` retient l'échantillon de plus petite borne d'erreur (rtt/2 + dérive × âge) et publie un
événement de dégradation quand cette borne dépasse 1 ms.
