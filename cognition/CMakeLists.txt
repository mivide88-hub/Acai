# P3 « Affect, simulation et prédiction : anticiper et prioriser » : affect (D), simulation et prédiction (C, D), intuition, perception sonore (B),
# modèle temporel du monde (E), index vectoriel (G), délestage de charge (PLT-04), connaissance de soi et introspection (SOI-03, SOI-04).
# Comme le reste du cœur : des en-têtes seulement (cible INTERFACE), plus le banc de validation G3 et ses tests.
# Les modules vivent là où le cahier des charges les range (perception/, world/, memory/, cognition/) ; cette cible les rassemble.
add_library(acai_p3 INTERFACE)
target_include_directories(acai_p3 INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/affect/include
  ${CMAKE_CURRENT_SOURCE_DIR}/simulation/include
  ${CMAKE_SOURCE_DIR}/world/temporal/include
  ${CMAKE_SOURCE_DIR}/perception/audio/include
  ${CMAKE_SOURCE_DIR}/memory/vector/include)
# acai_p2 apporte l'exécutif, l'attention, le modèle de soi et -ffp-contract=off (décisions en entiers, mêmes sorties sur x86-64 et arm64).
target_link_libraries(acai_p3 INTERFACE acai_p2)

set(ACAI_P3_TEST_SOURCES
  test_affect test_attention_p3 test_audio test_detmath test_governor test_introspection test_intuition
  test_knowledge test_pose test_provenance test_simulation test_temporal test_vector_index)
set(ACAI_P3_TEST_FILES ${CMAKE_SOURCE_DIR}/tests/test_main.cpp)
foreach(t IN LISTS ACAI_P3_TEST_SOURCES)
  list(APPEND ACAI_P3_TEST_FILES ${CMAKE_SOURCE_DIR}/tests/p3/${t}.cpp)
endforeach()
add_executable(acai_p3_tests ${ACAI_P3_TEST_FILES})
target_link_libraries(acai_p3_tests PRIVATE acai_p3)
target_include_directories(acai_p3_tests PRIVATE ${CMAKE_SOURCE_DIR}/tests ${CMAKE_SOURCE_DIR}/tests/p3)
# Le balayage de sources de test_detmath.cpp (ADR-0011) lit les en-têtes du dépôt.
target_compile_definitions(acai_p3_tests PRIVATE ACAI_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
add_test(NAME p3_unit COMMAND acai_p3_tests)
set_tests_properties(p3_unit PROPERTIES TIMEOUT 900)

# Banc de la porte G3 : SC-6, SC-12, SC-13, AFF-06 (fuzzing), PER-07, SIM-03 et budgets. Quelques secondes (une minute sous sanitizers) ; des graines
# fixes, sauf deux mesures en temps réel (arrêt d'une simulation, durée du pas) qui ont plusieurs ordres de grandeur de marge. Sous ThreadSanitizer,
# le temps réel n'a plus de sens (instrumentation) : la mesure du pas du banc est alors PUBLIÉE mais « NON JUGÉE » (kWallClockJudged,
# sim/g3_scenarios.hpp) ; l'arrêt de la simulation (SIM-03, ≤ 50 ms) reste jugé partout.
add_executable(acai_g3 ${CMAKE_SOURCE_DIR}/tools/acai_g3.cpp)
target_link_libraries(acai_g3 PRIVATE acai_p3)
add_test(NAME g3_validation COMMAND acai_g3 --out ${CMAKE_BINARY_DIR}/g3 --check)
set_tests_properties(g3_validation PROPERTIES TIMEOUT 900)
# Journal de référence produit sous Linux/x86-64 : ses sorties doivent se retrouver à l'octet près sur toute plateforme (ADR-0007).
add_test(NAME g3_golden COMMAND acai_g3 --out ${CMAKE_BINARY_DIR}/g3golden --golden ${CMAKE_SOURCE_DIR}/tests/golden/p3_sc13.acailog --check)
set_tests_properties(g3_golden PROPERTIES TIMEOUT 300)

if(Python3_FOUND)
  add_test(NAME idl_fragment_p3 COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/tests/py/test_idl_fragment_p3.py)
endif()
