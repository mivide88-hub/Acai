#!/bin/sh
# Inspection SEC-01 : le noyau du superviseur n'utilise ni tas, ni entrées/sorties, ni état global modifiable,
# et ne dépend que de memcpy/memset/memmove/memcmp (fournis par tout environnement, y compris sans OS).
set -u
cd "$(dirname "$0")/.."
OUT=build/inspect; rm -rf "$OUT"; mkdir -p "$OUT"
CF="-std=c11 -O2 -ffreestanding -fno-stack-protector -Wall -Wextra -Wpedantic -Werror -Irobot/safety-firmware/include"
fail=0
for f in robot/safety-firmware/src/*.c; do cc $CF -c "$f" -o "$OUT/$(basename "$f" .c).o" || exit 1; done
ld -r "$OUT"/*.o -o "$OUT/fw.o"
echo "== Symboles externes requis par le noyau (hors memcpy/memset/memmove/memcmp : doit etre vide)"
extra=$(nm -u "$OUT/fw.o" | awk '{print $2}' | grep -Ev '^(memcpy|memset|memmove|memcmp)$' || true)
if [ -n "$extra" ]; then echo "$extra" | sed 's/^/  INTERDIT : /'; fail=1; else echo "  aucun"; fi
echo "== Etat global modifiable (sections .data/.bss : doit etre vide)"
rw=$(nm "$OUT/fw.o" | awk '$2 ~ /^[bBdDcC]$/ {print $3}' || true)
if [ -n "$rw" ]; then echo "$rw" | sed 's/^/  PRESENT : /'; fail=1; else echo "  aucun (tables constantes uniquement)"; fi
echo "== Appels interdits dans les sources (tas, E/S, hasard, horloge systeme)"
bad=$(grep -nE '\b(malloc|calloc|realloc|free|printf|fprintf|sprintf|snprintf|puts|putchar|exit|abort|fopen|fread|fwrite|system|rand|srand|time|clock|gettimeofday)[[:space:]]*\(' robot/safety-firmware/src/*.c || true)
if [ -n "$bad" ]; then echo "$bad" | sed 's/^/  INTERDIT : /'; fail=1; else echo "  aucun"; fi
echo "== Taille du code et des constantes (cible Cortex-M non mesuree ici : ordre de grandeur x86-64, -O2)"
size "$OUT/fw.o"
cc -std=c11 -Irobot/safety-firmware/include tools/c/sizes.c robot/safety-firmware/src/*.c -lm -o "$OUT/sizes" && "$OUT/sizes"
[ $fail -eq 0 ] && echo "== SEC-01 (inspection logicielle) : CONFORME" || echo "== SEC-01 (inspection logicielle) : NON CONFORME"
exit $fail
