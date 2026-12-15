# Makefile — build et tests hôte du superviseur A3 (P4a). Aucune dépendance hors toolchain C + Python 3.
CC  ?= cc
CXX ?= c++
B   := build
INC := -Irobot/safety-firmware/include
FW_SRC := $(wildcard robot/safety-firmware/src/*.c)
FW_HDR := $(wildcard robot/safety-firmware/include/sv/*)
# QUA-01 : avertissements traités comme erreurs ; jamais de -ffast-math (les tests NaN/Inf en dépendent).
WARN := -Wall -Wextra -Wpedantic -Wshadow -Wstrict-prototypes -Wmissing-prototypes -Wdouble-promotion -Werror
CFLAGS := -std=c11 -O1 -g $(WARN) $(INC)
SAN := -fsanitize=address,undefined -fno-sanitize-recover=undefined -fno-omit-frame-pointer
TESTS := $(patsubst tests/%.c,%,$(wildcard tests/test_*.c))
KEY  := $(B)/test.key
BLOB := $(B)/params_bench.bin
EXTRA_DEFS := -DSV_TEST_PARAMS_BIN='"$(BLOB)"' -DSV_TEST_KEY_FILE='"$(KEY)"'

all: test

$(B):
	mkdir -p $(B)

$(B)/%: tests/%.c $(wildcard tests/*.h) $(FW_SRC) $(FW_HDR) | $(B)
	$(CC) $(CFLAGS) $(SAN) $(EXTRA_DEFS) $< $(FW_SRC) -lm -o $@

# Paramètres de référence des tests : gabarit Python -> bloc scellé (clé de test jetable, jamais versionnée).
$(KEY): | $(B)
	python3 tools/params_tool.py genkey $@
$(B)/params_bench.json: tools/params_tool.py | $(B)
	python3 tools/params_tool.py template > $@
$(BLOB): $(B)/params_bench.json $(KEY) tools/params_tool.py robot/safety-firmware/include/sv/sv_params_fields.def
	python3 tools/params_tool.py pack $(B)/params_bench.json $(KEY) $@

$(B)/sv_params_check: tools/c/sv_params_check.c $(FW_SRC) $(FW_HDR) | $(B)
	$(CC) $(CFLAGS) tools/c/sv_params_check.c $(FW_SRC) -lm -o $@

test: $(BLOB) $(addprefix $(B)/,$(TESTS))
	@fail=0; for t in $(TESTS); do ./$(B)/$$t || fail=1; done; exit $$fail

$(B)/bb_image_gen: tools/c/bb_image_gen.c $(FW_SRC) $(FW_HDR) | $(B)
	$(CC) $(CFLAGS) tools/c/bb_image_gen.c $(FW_SRC) -lm -o $@

test-tools: $(BLOB) $(B)/sv_params_check $(B)/bb_image_gen
	sh tests/test_tools.sh

clean:
	rm -rf $(B)

# ---- Boucle temps réel C++ (ROB-04/05, PLT-02) : requiert un compilateur C++20 ----
RT_DIR := robot/locomotion/rt-loop
CXXFLAGS := -std=c++20 -O1 -g -Wall -Wextra -Wpedantic -Wshadow -Werror -I$(RT_DIR)/include -Irobot/safety-firmware/include -Itests
FW_OBJ := $(patsubst robot/safety-firmware/src/%.c,$(B)/fw/%.o,$(FW_SRC))

$(B)/fw/%.o: robot/safety-firmware/src/%.c $(FW_HDR) | $(B)
	mkdir -p $(B)/fw
	$(CC) $(CFLAGS) $(SAN) -c $< -o $@

$(B)/test_rt: $(RT_DIR)/tests/test_rt.cpp $(RT_DIR)/src/rt_loop.cpp $(wildcard $(RT_DIR)/include/*.hpp) tests/tiny.h $(FW_OBJ) $(BLOB)
	$(CXX) $(CXXFLAGS) $(SAN) $(EXTRA_DEFS) $(RT_DIR)/tests/test_rt.cpp $(RT_DIR)/src/rt_loop.cpp $(FW_OBJ) -lm -o $@

$(B)/jitter_bench: $(RT_DIR)/tools/jitter_bench.cpp $(RT_DIR)/src/rt_loop.cpp $(wildcard $(RT_DIR)/include/*.hpp)
	$(CXX) -std=c++20 -O2 -Wall -Wextra -Werror -I$(RT_DIR)/include $(RT_DIR)/tools/jitter_bench.cpp $(RT_DIR)/src/rt_loop.cpp -o $@

rt: $(B)/test_rt $(B)/jitter_bench
	./$(B)/test_rt

inspect:
	sh tools/inspect_firmware.sh

# Analyse statique GCC (non bloquante : signale, ne casse pas la construction)
analyze:
	@for f in $(FW_SRC); do $(CC) -std=c11 -O1 -fanalyzer -Wall -Wextra $(INC) -c $$f -o /dev/null || true; done; echo "analyse statique terminee"

coverage: $(BLOB)
	sh tools/coverage.sh

mutation: $(BLOB)
	python3 tools/mutation_check.py

# Exécute toute la suite et régénère docs/validation/host-report.md (ajouter MUTATION=1 pour inclure la mutation)
validate: $(BLOB)
	python3 tools/host_report.py $(if $(MUTATION),--mutation,)

.PHONY: all test test-tools rt inspect analyze coverage mutation validate clean
