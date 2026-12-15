#!/bin/sh
# Couverture de lignes du firmware (QUA-02 : cible >= 90 % sur SEC et PLT) mesurée avec gcov sur toute la suite C.
set -u
cd "$(dirname "$0")/.."
OUT=build/cov; rm -rf "$OUT"; mkdir -p "$OUT/fw"
INC=-Irobot/safety-firmware/include
for f in robot/safety-firmware/src/*.c; do
  cc -std=c11 -O0 -g --coverage $INC -c "$f" -o "$OUT/fw/$(basename "$f" .c).o" || exit 1
done
for t in tests/test_*.c; do
  n=$(basename "$t" .c)
  cc -std=c11 -O0 -g $INC -DSV_TEST_PARAMS_BIN='"build/params_bench.bin"' -DSV_TEST_KEY_FILE='"build/test.key"' "$t" "$OUT"/fw/*.o --coverage -lm -o "$OUT/$n" || exit 1
  "./$OUT/$n" > "$OUT/$n.log" 2>&1 || { echo "ECHEC de $n pendant la mesure de couverture"; tail -5 "$OUT/$n.log"; exit 1; }
done
cd "$OUT/fw" && gcov -n *.gcda 2>/dev/null | awk '
  /^File .*robot\/safety-firmware\/src/ { f=$2; gsub(/\047/,"",f); sub(/.*\//,"",f); next }
  /^Lines executed/ && f != "" { split($2,a,":"); pct=a[2]; sub(/%/,"",pct); printf "%-18s %6.2f %%  (%s)\n", f, pct, $4; tot_n+=1; f="" }'
