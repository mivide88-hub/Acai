/* common.h — aides de test partagées (lecture des fixtures, paramètres de référence). */
#ifndef TEST_COMMON_H
#define TEST_COMMON_H
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sv/sv_hmac.h"
#include "sv/sv_params.h"

#define MAYBE_UNUSED __attribute__((unused))

#ifndef SV_TEST_PARAMS_BIN
#define SV_TEST_PARAMS_BIN "build/params_bench.bin"
#endif
#ifndef SV_TEST_KEY_FILE
#define SV_TEST_KEY_FILE "build/test.key"
#endif

MAYBE_UNUSED static size_t read_file(const char *path, uint8_t *buf, size_t cap)
{
    FILE *f = fopen(path, "rb");
    size_t n;
    if (!f) { fprintf(stderr, "  fichier introuvable : %s\n", path); return 0; }
    n = fread(buf, 1, cap, f);
    fclose(f);
    return n;
}

static int hexval(int c) { return isdigit(c) ? c - '0' : (tolower(c) - 'a' + 10); }

MAYBE_UNUSED static size_t read_key_hex(const char *path, uint8_t *key, size_t cap)
{
    uint8_t txt[256];
    size_t n = read_file(path, txt, sizeof txt), k = 0, i = 0;
    while (i + 1 < n && k < cap) {
        if (isxdigit(txt[i]) && isxdigit(txt[i + 1])) { key[k++] = (uint8_t)((hexval(txt[i]) << 4) | hexval(txt[i + 1])); i += 2; }
        else i++;
    }
    return k;
}

/* Paramètres de référence : le bloc produit par tools/params_tool.py puis chargé par le chemin de production. */
MAYBE_UNUSED static void load_baseline(sv_params_t *p)
{
    static uint8_t blob[4096];
    uint8_t key[64];
    size_t n = read_file(SV_TEST_PARAMS_BIN, blob, sizeof blob), kl = read_key_hex(SV_TEST_KEY_FILE, key, sizeof key);
    const char *why = "";
    if (n == 0 || kl == 0 || sv_params_load(blob, n, key, kl, p, &why) != SV_PARAMS_OK) {
        fprintf(stderr, "  paramètres de référence illisibles (%s) — lancer `make` pour les générer\n", why);
        exit(2);
    }
}
#endif
