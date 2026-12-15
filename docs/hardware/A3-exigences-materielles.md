# Superviseur de sécurité A3 — exigences matérielles (SEC-01, SEC-05, CYB-02, SEC-07)

Ce document est la **spécification de la carte du superviseur** (dans le périmètre du cahier des charges §2). Il n'impose pas
de composant : le microcontrôleur est une décision ouverte (DO-2), le comportement à puissance coupée aussi (DO-3). Les
exigences ci-dessous sont celles que le firmware suppose ; chacune est vérifiée par une procédure de banc (B-xx) de
`docs/validation/G4a-plan-de-validation.md`.

```mermaid
flowchart LR
    ES["Bouton d'arrêt d'urgence<br/>2 canaux NF, ouverture forcée"] -->|chaîne série, SANS logiciel| CT["Contacteur de puissance<br/>(contacts auxiliaires à guidage forcé)"]
    DM["Signal dead-man<br/>(monostable redéclenchable)"] --> CT
    ES -->|2 entrées| MCU
    CT -->|retour de contacteur| MCU
    MCU["MCU de sécurité A3<br/>firmware minimal, sans OS"] -->|power_allow : bascule ≥ 1 kHz| DM
    MCU --> BR["Frein / amortissement<br/>(selon DO-3)"]
    IMU["IMU propre à A3"] --> MCU
    SH["Mesures courant / température<br/>par articulation, tension batterie"] --> MCU
    PC["Calculateur principal"] <-->|liaison série ≥ 2 Mbaud| MCU
    MCU --> NV[("Stockage non volatil ≥ 512 Ko<br/>boîte noire A/B")]
    WD["Chien de garde externe"] --> MCU
    KEY["Clé d'épreuve de l'arrêt d'urgence"] --> MCU
    JP["Cavalier de programmation<br/>(paramètres, firmware)"] --> MCU
```

## Alimentation et indépendance (SEC-01)

* Logique de A3 alimentée **séparément** de la puissance des actionneurs et du calculateur : couper l'un ou l'autre ne coupe
  pas A3. Surveillance de sous-tension de la logique (brown-out) qui force un état sûr (puissance coupée).
* Réserve d'énergie (supercondensateur ou équivalent) pour terminer l'écriture de la boîte noire après une perte totale
  d'alimentation : à dimensionner avec la durée d'écriture mesurée (≈ 124 Ko à débit du stockage retenu).
* Chien de garde **matériel, externe** si possible, fenêtré ; période à fixer par analyse (délai de remise en état sûr).
  Le firmware ne le rafraîchit que si `wdt_ok` est vrai.
* Aucun lien réseau, aucune pile logicielle généraliste : le firmware n'utilise que `memcpy/memset/memmove/memcmp`
  (vérifié par `make inspect`).

## Chaîne d'arrêt d'urgence (SEC-05) — chemin NON logiciel

* Bouton à ouverture forcée, **deux canaux** normalement fermés indépendants. Ils coupent la bobine du contacteur de
  puissance par un chemin purement matériel ; ils sont aussi lus par deux entrées de A3 (`estop_ch[0..1]`, vrai = actif).
  Boucle ouverte, fil coupé ou radio perdue valent « appuyé » (sécurité positive).
* Option radio : en série, mêmes règles.
* Contacteur avec contacts auxiliaires à guidage forcé : leur état alimente `power_rail_on` (détection d'un contacteur
  soudé, ou d'une puissance qui ne monte pas).
* **Signal dead-man** : `power_allow` n'est pas un niveau statique mais une bascule (≥ 1 kHz) qui retrigge un monostable
  commandant le contacteur en série avec la chaîne d'arrêt d'urgence. Un MCU gelé ou une broche bloquée à l'état haut
  coupe la puissance.
* **Clé d'épreuve** (`estop_test_arm`) : interrupteur à clé ou cavalier **sur la carte A3**, hors de portée de la cognition.
  Armée, elle permet de vérifier que le chemin matériel coupe seul (voir ADR-P4a-05). Elle doit être retirée en marche.

## Mesures propres à A3 (SEC-08, DO-7)

| Grandeur | Exigence | Pourquoi |
|---|---|---|
| IMU propre à A3 | accéléromètre ≥ ±16 g (seuil d'exemple : 60 m/s² ≈ 6 g), gyroscope ≥ ±2000 °/s, échantillonné ≥ 1 kHz | choc et perte d'équilibre sans dépendre du calculateur |
| Courant par articulation | shunts / capteurs **indépendants** des pilotes, échantillonnés ≥ 1 kHz | sur-courant ≤ 20 ms |
| Température par articulation | sonde indépendante, ≥ 100 Hz | sur-température, déclassement |
| Position / vitesse articulaires | lecture indépendante (codeur partagé en lecture seule) | butées, immobilité de l'arrêt contrôlé |
| Tension de bus | ADC dédié, ≥ 1 kHz | sous-tension |

Chaque mesure invalide (capteur absent, saturé, NaN) doit être signalée par le pilote de port (`joint_valid`, `vbus_valid`,
`imu_valid`) ; au-delà de 50 ms le firmware passe en ARRÊT CONTRÔLÉ.

## Microcontrôleur et ressources

* 32 bits, virgule flottante simple précision matérielle recommandée, **little-endian** (format de la boîte noire).
* RAM : ≈ 3 Ko d'état (`sv_t`) + ≈ 140 Ko pour la boîte noire (3 500 échantillons de 40 octets à 50 Hz) + piles. Valeurs
  exactes mesurées dans `docs/validation/host-report.md` ; la cadence et la durée sont réglables dans `sv_config.h`.
* Flash : le noyau pèse de l'ordre de 25 à 30 Ko (mesuré sur x86-64, à remesurer sur cible).
* Timer matériel 1 kHz (tick), DMA UART, interruptions à priorité fixe ; le corps du tick doit être borné et **mesuré**
  (pire cas < `tick_overrun_us`, 5 ms par défaut, sinon défaut interne).
* Stockage non volatil non bloquant (FRAM, flash avec effacement asynchrone, ou carte) : 2 × 140 040 octets = 280 080 octets,
  soit ≥ 512 Ko avec marge.

## Accès aux paramètres et au firmware (SEC-07, CYB-02)

* Les paramètres résident en flash lecture seule. Leur remplacement exige un **cavalier de programmation** physique et la
  procédure manuelle de `tools/params_tool.py` ; aucune commande de la liaison ne peut les modifier.
* Le microcontrôleur n'est pas joignable par le réseau ; sa seule liaison avec le calculateur est la liaison série
  (protocole v1, `interfaces/safety_link.md`).
* La clé de scellement ne doit pas figurer dans le dépôt ni sur le calculateur de marche (voir ADR-P4a-04).

## Points à trancher avant le banc

DO-2 (répartition du contrôle bas niveau, MCU), DO-3 (politique d'arrêt de protection), DO-7 (capteurs minimaux) — voir
les ADR proposés dans `docs/adr/`.
