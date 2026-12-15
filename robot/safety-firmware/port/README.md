# Porter le superviseur A3 sur un microcontrôleur

Le noyau (`src/`, `include/sv/`) est indépendant du matériel : **aucune** fonction `port_*` n'y figure. Le port fournit
l'horloge, l'échantillonnage, les sorties et le stockage ; `skeleton/sv_port_main.c` montre la boucle complète et se compile
(`cc -c`) pour vérifier le contrat. Procédure :

1. **Tick à 1 kHz** par un timer matériel (jamais un `sleep`). Le corps du tick appelle, dans l'ordre : lecture des octets reçus
   → `sv_link_feed` / `sv_link_next` / `sv_on_frame` ; échantillonnage (`port_sample`) ; `sv_step` ; `port_apply` ; émission
   de l'état et des événements ; `sv_bb_pump` (budget ≤ 64 octets) ; rafraîchissement du chien de garde si `out.wdt_ok`.
2. **Horloge** : `now_us` en 64 bits monotones (étendre le compteur 32 bits par un compteur de débordements). Le noyau
   n'utilise aucune horloge système.
3. **Mesurer le pire cas du tick** (bascule d'une broche en entrée/sortie du corps du tick, oscilloscope) : il doit rester
   très inférieur à `tick_overrun_us` (5 ms) ; la détection SEC-08 suppose un tick régulier de 1 ms.
4. **Échantillonnage cohérent** : toutes les mesures d'un `sv_inputs_t` doivent être prises au même tick ; marquer
   `joint_valid`, `vbus_valid`, `imu_valid` à faux dès qu'un capteur est absent, saturé ou périmé.
5. **Sorties** : `power_allow` → bascule dead-man ≥ 1 kHz (un niveau statique ne suffit pas) ; `brake_engage` / `damp_enable`
   selon la politique ; `cmd` filtrée → pilotes, avec `eff_cap` / `vel_cap` appliqués comme **limites matérielles** (courant,
   vitesse) ; `cmd_valid == false` → commande neutre (aucun effort).
6. **Stockage** : `port_nv_*` non bloquants (retour `1` = occupé). L'effacement de l'emplacement doit précéder l'écriture
   (le simulateur de test refuse toute écriture sur du non effacé, comme une mémoire NOR).
7. **Paramètres** : `port_params_blob` lit la flash (lecture seule) ; si le bloc est absent, falsifié ou invalide,
   `sv_init(&sv, NULL, …)` verrouille l'arrêt de protection. Réécriture uniquement via le cavalier de programmation.
8. **Compilation** : jamais `-ffast-math` (les contrôles NaN/Inf disparaîtraient) ; C11, avertissements en erreurs ;
   cible little-endian (la compilation échoue sinon dans `sv_blackbox.c`).
9. **Revalider sur cible** : relancer la suite hôte (`make test`) puis les procédures de banc B-01 à B-09.
