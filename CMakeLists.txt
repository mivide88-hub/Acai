cmake_minimum_required(VERSION 3.21)
project(acai VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Type de build" FORCE)
endif()

option(ACAI_WERROR "Avertissements traités comme des erreurs (QUA-01, activé en CI)" OFF)
set(ACAI_SANITIZE "" CACHE STRING "Sanitizers, ex. address,undefined ou thread (QUA-01)")

if(NOT CMAKE_CXX_COMPILER_ID MATCHES "Clang|GNU")
  message(FATAL_ERROR "ACAI P0 : compilateurs supportés = Clang, AppleClang, GCC (macOS et Linux).")
endif()

option(ACAI_CLANG_TIDY "Lancer clang-tidy pendant le build (macOS : brew install llvm)" OFF)
if(ACAI_CLANG_TIDY)
  find_program(ACAI_CLANG_TIDY_EXE NAMES clang-tidy clang-tidy-19 clang-tidy-18
               HINTS /opt/homebrew/opt/llvm/bin /usr/local/opt/llvm/bin)
  if(NOT ACAI_CLANG_TIDY_EXE)
    message(FATAL_ERROR "clang-tidy introuvable (macOS : brew install llvm)")
  endif()
  set(CMAKE_CXX_CLANG_TIDY ${ACAI_CLANG_TIDY_EXE})
endif()

find_package(Threads REQUIRED)

# Réglages communs (avertissements, sanitizers)
add_library(acai_options INTERFACE)
target_compile_features(acai_options INTERFACE cxx_std_20)
target_compile_options(acai_options INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Wconversion)
if(ACAI_WERROR)
  target_compile_options(acai_options INTERFACE -Werror)
endif()
if(ACAI_SANITIZE)
  target_compile_options(acai_options INTERFACE -fsanitize=${ACAI_SANITIZE} -fno-omit-frame-pointer)
  target_link_options(acai_options INTERFACE -fsanitize=${ACAI_SANITIZE})
  # Un comportement indéfini FAIT ÉCHOUER le test au lieu de s'afficher puis de passer (le fuzzing d'AFF-06 vise justement ces conversions).
  if(ACAI_SANITIZE MATCHES "undefined")
    target_compile_options(acai_options INTERFACE -fno-sanitize-recover=undefined)
  endif()
  if(ACAI_SANITIZE MATCHES "float-cast-overflow")
    target_compile_options(acai_options INTERFACE -fno-sanitize-recover=float-cast-overflow)
  endif()
endif()

# Le cœur de P0 est 100 % en-têtes : une seule cible, aucune dépendance externe.
add_library(acai INTERFACE)
target_include_directories(acai INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}/interfaces/include
  ${CMAKE_CURRENT_SOURCE_DIR}/interfaces/generated/cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/platform/include
  ${CMAKE_CURRENT_SOURCE_DIR}/sim/include)
target_link_libraries(acai INTERFACE acai_options Threads::Threads)

add_executable(acai_demo tools/acai_demo.cpp)
target_link_libraries(acai_demo PRIVATE acai)

add_executable(acai_bench tools/acai_bench.cpp)
target_link_libraries(acai_bench PRIVATE acai)

enable_testing()
add_executable(acai_tests
  tests/test_main.cpp tests/test_codec.cpp tests/test_platform.cpp tests/test_log_replay.cpp)
target_link_libraries(acai_tests PRIVATE acai)
target_compile_definitions(acai_tests PRIVATE ACAI_GOLDEN_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/golden")

add_test(NAME unit COMMAND acai_tests)
add_test(NAME demo_replay COMMAND acai_demo --out ${CMAKE_BINARY_DIR}/demo --check)
add_test(NAME bench_smoke COMMAND acai_bench --quick --dir ${CMAKE_BINARY_DIR}/bench)

find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(NAME idl_frozen COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/idl_gen.py --check)
  add_test(NAME python_idl COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/py/test_idl.py
                                   --demo-log ${CMAKE_BINARY_DIR}/demo/live.acailog)
  set_tests_properties(demo_replay PROPERTIES FIXTURES_SETUP demo_log)
  set_tests_properties(python_idl PROPERTIES FIXTURES_REQUIRED demo_log)
else()
  message(WARNING "Python 3 introuvable : les tests idl_frozen et python_idl sont désactivés.")
endif()

# P2 : exécutif, attention, modèle de soi (voir executive/CMakeLists.txt)
add_subdirectory(executive)

# P3 : affect, simulation et prédiction, perception sonore, modèle temporel, délestage (voir cognition/CMakeLists.txt)
add_subdirectory(cognition)
