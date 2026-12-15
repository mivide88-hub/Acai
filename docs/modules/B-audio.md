# Fiche de module — B : perception sonore (`perception/audio/`)

Modèle : `docs/fiche-module-modele.md` (QUA-03). Exigence : PER-07 (priorité S). Scénario : SC-13 (un bruit inhabituel pendant la marche). Banc : `sim/include/acai/sim/sound_scene.hpp` (scène sonore synthétique, vérité terrain connue) et `audio_sweep.hpp` (balayage de G3).

| Rubrique | Contenu |
|---|---|
| Rôle | Entendre : dire si quelqu'un parle et d'où, détecter et classer les événements sonores, et mesurer l'**écart à un fond appris** (« le bruit inhabituel »). |
| Données possédées | le plancher de bruit adaptatif, la référence apprise (spectre moyen et dispersion par bande), l'état « voix », la file d'événements en attente (≤ 64). |
| Entrées | `MicArrayFrame` (`/audio/mic_frames`, 4 voies entrelacées, 16 kHz, trames de 256 échantillons = 16 ms ; double en simulation), `Tick`, `ShedDirective`. |
| Sorties | `SoundEvent` (`audio/events` : genre — inconnu, parole, impact, alarme tonale, rafale de bruit —, azimut et **écart-type d'azimut annoncé** en mrad, niveau, **nouveauté**, voix, durée, probabilités par genre), `AudioScene` (`audio/scene` : voix active et son azimut, niveau, plancher, nouveauté, référence prête ; au moins tous les 100 ms, et dès qu'un changement notable survient), `ResourceReport` (`audio/resources`). Provenance « observée ». Aucune commande. |
| Budget | déclaré **40 millicœurs** (classe `perception_extra`, l'écoute ne fait pas partie de la perception minimale de sécurité) ; usage publié à chaque tick, d'après un compteur d'opérations de référence. Mesuré : **13 mc** au maximum en nominal, 11 mc sous la charge de SC-6. Mémoire : tampons de trame et de spectre de taille fixe, file ≤ 64. |
| Modes dégradés | **ralenti** (`ShedDirective` : classe `perception_extra` à 0 — PRF-04, étape 4) : le niveau et l'activité sont conservés, l'analyse (direction, classement, événements) est abandonnée, et la référence **n'apprend pas** pendant ce temps ; le mode se lève dès que la charge le permet. **Trame illisible ou de mauvaise forme** (voies, longueur, fréquence) : refusée et comptée, sans effet sur l'état. **Échantillons extrêmes** : pas de dépassement d'entier. **Inondation** : file bornée à 64, le surplus est compté (`dropped`). Charge illisible : `decode_errors`. |
| Paramètres | `AudioConfig` (validée ; non modifiable à chaud) : 16 kHz, 4 voies aux coins d'un carré de **12 cm**, vitesse du son 343 m/s ; une trame est active au-delà de 2,5 × le plancher (sortie à 1,8 ×), confirmation 2 trames, classement sur les 4 premières trames (64 ms), claquement d'une seule trame retenu au-delà de 4 × ; référence prête après 300 trames (~4,8 s de fond calme) ; voix : autocorrélation ≥ 450 ‰, maintien 6 trames ; parole continue fusionnée si même direction (500 mrad) à moins de 1 s. |
| Tests | `tests/p3/test_audio.cpp` (23) : configuration, trames mal formées, échantillons extrêmes, fonds stationnaires (aucun événement), départ depuis le silence, sources à ≤ 3 m toutes détectées/classées/localisées, sources lointaines (dégradation dite), **son pur aigu : direction fausse mais jamais sûre d'elle**, direction tout autour du robot, voix, parole continue, bruit inhabituel (appris, adapté, **non appris pendant un événement long ni en mode dégradé**), **banc lui-même** (un ton et le fond ne s'éteignent pas avec le temps), cohérence des horodatages, déterminisme, coût déclaré, nœud de bus (inondation, délestage). G3 : `acai_g3 --only per07` (6 contrôles), SC-13 (bruit pendant la marche : détecté 48 ms après le début, direction à 1,9°). |
| Métriques | compteurs : trames reçues, trames refusées, événements publiés, opérations totales, éléments perdus, erreurs de décodage, événements « voix » fusionnés ; `ResourceReport`. |

## Ce qui est mesuré (G3, groupe PER-07, corpus synthétique)

| Contrôle | Résultat |
|---|---|
| sons à 1 et 3 m (5 genres × 7 azimuts × 2 distances × 3 fonds : 210) | **210** détectés, **210** bien classés, 0 doublon, 0 fausse alarme ; erreur de direction médiane 0,5°, p95 4,5° |
| direction quand l'écart-type annoncé est ≤ 10° (55 événements) | pire erreur **4,3°** (seuil 7°) |
| l'incertitude annoncée n'est jamais trompeuse | toute erreur au-delà de 5° reste à ≤ **1,85** écart-type annoncé de la vérité (seuil 2,5) |
| bruit inhabituel | fond seul : écart ≤ **56 ‰** (seuil 150) ; événements : **736 ‰** en moyenne (seuil 550) |
| à 6 m (105 sons) | **69 %** bien classés (seuil 60 %) ; seules les rafales de bruit large bande sont manquées (21), et **dites** manquées ; ni alarme, ni voix, ni inconnu inventés |
| direction tout autour (24 azimuts de −180° à 165°, voix à 2 m) | 24 détectés, erreur maximale **0,5°** |

## Limites connues (à lire avant d'en faire un usage réel)

- **Tout est calibré sur des sons synthétiques.** Les règles de classement et les seuils sont réglés sur `sound_scene.hpp` (sources ponctuelles, pas de réverbération, pas d'obstacle, une source dominante à la fois). L'étalonnage sur le robot réel est à faire en P4 ; aucun de ces chiffres n'est une mesure acoustique.
- **Repliement spatial.** Sur une base de 12 cm, un son *pur* au-dessus de ~1,4 kHz est ambigu en phase : la direction est alors **fausse** (jusqu'à 72° dans le corpus : une alarme à 2,5 kHz) — mais l'écart-type annoncé est grand (~56°, ≈ 980 mrad) et le contrôle « l'incertitude annoncée n'est jamais trompeuse » le vérifie. Conséquence : la direction ne doit être crue qu'avec son écart-type, ce que font l'attention et l'affect.
- **Annonce pessimiste.** 239 des 294 détections du balayage annoncent cet écart-type pessimiste : la valeur est prudente, à resserrer sur le robot réel.
- **La distance n'est pas estimée** : seule la direction l'est. L'affect suppose une distance de 2 m pour évaluer un son.
- **Une seule source dominante** est supposée ; quand deux lobes de corrélation rivalisent (deux sources, ou repliement), l'écart-type annoncé est relevé de 900 mrad : la direction est alors dite incertaine, pas moyennée en silence.
- Reconnaissance de personnes par la voix (PER-09) : hors périmètre (P5).

## Le banc lui-même : un défaut trouvé par la mutation

`det_sin` n'est défini que pour |x| ≤ 1e4 rad (ADR-0011) et rend 0 au-delà. La première version de `sound_scene.hpp` calculait ses phases sans réduction : un ton de 2 kHz s'éteignait donc après 0,8 s, les harmoniques élevées de la voix après 0,4 s et le ronflement du fond après 16 s (son 3ᵉ harmonique après 5 s). C'est la mutation M36 (« la référence apprend aussi pendant un événement ») qui l'a révélé : elle survivait parce qu'aucun « événement long » n'en était vraiment un. Le test « un sifflement durable finit par devenir normal » était lui aussi vide : son sifflement avait disparu depuis longtemps.

La scène réduit maintenant ses phases en **tours** hors du domaine de `det_sin` (`sound_detail::sin_phase`) ; dans le domaine, le calcul historique est conservé (mêmes octets). Conséquences mesurées : les 265 tests et les 69 vérifications de G3 passent avec des chiffres pratiquement inchangés (fond seul 56 ‰ au lieu de 62 ‰ ; SC-13 : mêmes résultats) ; le journal doré de SC-13 a été régénéré, ses octets changeant parce que le fond n'est plus tronqué après 5 s. Deux tests protègent la correction (`sound_scene_tones_and_background_hum_do_not_fade_with_time`, `audio_reference_is_not_learned_from_events_or_while_degraded` avec un son qui dure vraiment).
