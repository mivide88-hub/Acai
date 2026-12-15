# Registre des dépendances (QUA-05)

## Utilisées en P0
| Élément | Rôle | Politique de version | Testé avec |
|---|---|---|---|
| Compilateur C++20 : GCC, Clang, AppleClang | build | une version stable récente ; le test dit lesquelles passent | GCC 13.3, Clang 18.1.3 (libstdc++ et libc++) ; **AppleClang : non testé ici** |
| CMake ≥ 3.21 | build, presets | minimum déclaré dans `CMakeLists.txt` | 3.28.3 |
| Python ≥ 3.9 | générateur d'IDL, outils, tests | syntaxe 3.9 vérifiée | exécuté en 3.12.3 |
| clang-tidy (optionnel) | analyse statique | — | 18.1.3 |
| gcovr (optionnel) | couverture | — | 8.8 |

Aucune bibliothèque externe n'est liée au code (en-têtes standard seulement).

## Candidats pour la suite (aucun n'est adopté ; chacun demandera un ADR)
| Candidat | Pour quoi | Statut |
|---|---|---|
| ROS 2 (Lyrical Luth) | frontières matériel et processus | plateformes vérifiées, voir ADR-0002 |
| `ros2_control` | abstraction matérielle (ROB-01) | à évaluer en P4a |
| SQLite (WAL) | mémoire dérivée (MEM) | ADR-0004 |
| Eigen | estimation (PER-03) | à évaluer en P1 |
| BehaviorTree.CPP | comportements (EXE-02) | à évaluer en P2 |
| MuJoCo | simulation physique prédictive (SIM-04) | plateformes vérifiées, ADR-0003 |
| ONNX Runtime | service d'inférence (PLT-12) | à évaluer avec DO-1 et DO-9 |
| MCAP / rosbag2 | pont d'enregistrement, Foxglove | ADR-0005 |
