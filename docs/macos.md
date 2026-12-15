# ACAI sur macOS

Faits externes vérifiés le 2026-11-22 (sources en bas). Le reste est le résultat des tests de P0.

## En bref
| Quoi | Sur le Mac (natif) | Il faut Linux |
|---|---|---|
| P0 à P3 : cœur C++, IDL, bus mémoire, rejeu, mémoire (SQLite), outils Python | ✅ | — |
| MuJoCo (dynamique, prédiction) | ✅ binaires macOS universal, `pip install mujoco` | — |
| ROS 2, `ros2_control`, Gazebo | ⚠️ fragile (voir plus bas) | conteneur ou VM Linux arm64 |
| P4+ : robot réel (PREEMPT_RT, cœurs isolés, cgroups, `ros2_control` matériel) | outils, visualisation, développement | **le calculateur embarqué** |

## Ce qui est différent entre macOS et Linux (et ce que le code fait déjà)
- **Durabilité** : sur macOS `fsync()` ne vide pas le cache du disque ; il faut `fcntl(F_FULLFSYNC)`. `durable_sync()` le fait. Le coût est visible dans `acai_bench` (ligne « durable_sync »). Pour SQLite : `PRAGMA fullfsync=ON` (ADR-0004).
- **Temps réel** : pas de PREEMPT_RT, ni `isolcpus`, ni cgroups. Gigue (ROB-04) et budgets (PRF-03) ne se mesurent pas de façon fiable sur Mac : à faire sur le calculateur cible. `acai_bench` donne seulement une idée du dépassement de `sleep_for`.
- **Types entiers** : `uint64_t` est `unsigned long long` sur macOS et `unsigned long` sur Linux. Le codec dispatche donc par **taille** (jamais par type) pour éviter des surcharges ambiguës.
- **Aléatoire** : pas de distributions de `<random>` (elles diffèrent entre libstdc++ et libc++) → `SplitMix64`.
- **Outils** : `clang-tidy` n'est pas livré avec les Command Line Tools (`brew install llvm`). Python : à ma connaissance les outils Apple fournissent Python 3.9 ; le code Python est écrit pour rester compatible 3.9 (syntaxe vérifiée en 3.9, exécution testée en 3.12 seulement).
- **Sanitizers** : ASan et UBSan avec AppleClang (job CI `asan` sur macOS) ; TSan tourne sur Linux en CI.

## Faits externes vérifiés
- **ROS 2 Lyrical Luth** (mai 2026) : Ubuntu 26.04 en Tier 1 ; **macOS en Tier 3** = à compiler depuis les sources, sans tests de l'équipe ROS. → <https://docs.ros.org/en/lyrical/Releases/lyrical/supported-platforms.html>
- **Gazebo Jetty** : paquets Homebrew précompilés pour macOS Sequoia sur Apple Silicon ; sur les autres versions de macOS, compilation depuis les sources (longue). → <https://gazebosim.org/docs/latest/install_osx>
  Support de Gazebo Harmonic et Fortress sur macOS arrêté le 2027-01-10. → <https://discourse.openrobotics.org/t/early-end-of-support-of-gazebo-harmonic-fortress-on-macos/59605>
- **MuJoCo** : binaires précompilés pour Linux, Windows et macOS (universal), paquet `pip install mujoco`. → dépôt `google-deepmind/mujoco` (vérifié via une copie de son README).

## Amendements proposés au cahier des charges
| Où | Proposition |
|---|---|
| Hypothèses | **H8** : poste de développement = macOS arm64 pour P0 à P3 ; le robot (P4+) est sous Linux. |
| PLT-07 | Le second bus ROS 2 passe de P0 à P4a (ADR-0002) ; le bus mémoire suffit à P0–P3. |
| QUA-01 | Ajouter macOS aux plateformes de CI ; clang-tidy via Homebrew LLVM. |
| QUA-05 | « Conteneurs » : conteneur Linux arm64 pour la partie ROS 2 ; build natif CMake pour le cœur. |
| ROB-04, PLT-02, PRF-03 | Mesures de gigue, de décalage d'horloge MCU et budgets cgroups : **Linux/matériel cible uniquement**. |
| MEM-08 | Ajouter F_FULLFSYNC (macOS) ; le test « 100 coupures aléatoires » se fait sur le matériel cible, pas sur le Mac. |
| DO-5 | Gazebo reporté à la préparation de P4a (écart avec la recommandation « Gazebo pour P1 et P2 », ADR-0003). |
