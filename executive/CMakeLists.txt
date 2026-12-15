# P2 « Décider et expliquer » : exécutif (F), attention (D) et modèle de soi (D).
# Comme le reste du cœur : des en-têtes seulement (cible INTERFACE), plus le banc de validation G2 et ses tests.
add_library(acai_p2 INTERFACE)
target_include_directories(acai_p2 INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_SOURCE_DIR}/cognition/attention/include
  ${CMAKE_SOURCE_DIR}/cognition/self/include
  # P3 : l'attention consomme la modulation affective, les événements sonores, la pose et les ordres de délestage ; ses en-têtes partagés
  # (acai/p3/topics.hpp, modulation.hpp, pose.hpp) sont dans cognition/include.
  ${CMAKE_SOURCE_DIR}/cognition/include)
target_link_libraries(acai_p2 INTERFACE acai)
# Pas de multiply-add fusionné : mêmes entrées, mêmes sorties sur x86-64 et arm64 (conventions §5 ; les décisions sont en entiers).
target_compile_options(acai_p2 INTERFACE -ffp-contract=off)

add_executable(acai_p2_tests
  ${CMAKE_SOURCE_DIR}/tests/test_main.cpp
  ${CMAKE_SOURCE_DIR}/tests/p2/test_bt.cpp
  ${CMAKE_SOURCE_DIR}/tests/p2/test_decide.cpp
  ${CMAKE_SOURCE_DIR}/tests/p2/test_attention_self.cpp
  ${CMAKE_SOURCE_DIR}/tests/p2/test_scenarios.cpp)
target_link_libraries(acai_p2_tests PRIVATE acai_p2)
target_compile_definitions(acai_p2_tests PRIVATE ACAI_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME p2_unit COMMAND acai_p2_tests)

add_executable(acai_g2 ${CMAKE_SOURCE_DIR}/tools/acai_g2.cpp)
target_link_libraries(acai_g2 PRIVATE acai_p2)
add_test(NAME g2_validation COMMAND acai_g2 --out ${CMAKE_BINARY_DIR}/g2 --check)
# Journal de référence produit sous Linux/x86-64 : ses sorties doivent se retrouver à l'octet près sur toute plateforme (ADR-0007).
add_test(NAME g2_golden COMMAND acai_g2 --out ${CMAKE_BINARY_DIR}/g2golden --golden ${CMAKE_SOURCE_DIR}/tests/golden/p2_sc8.acailog --check)

if(Python3_FOUND)
  add_test(NAME idl_fragment_p2 COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/py/test_idl_fragment.py)
endif()
