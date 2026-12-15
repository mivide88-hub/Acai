/* sv_params_check — charge un bloc de paramètres par le chemin de production (sceau + validation).
 * Usage : sv_params_check <bloc.bin> <cle.hex> ; code 0 = accepté, 1 = refusé, 2 = usage. */
#include <ctype.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "sv/sv_params.h"

static size_t slurp(const char *path, uint8_t *buf, size_t cap)
{
    FILE *f = fopen(path, "rb");
    size_t n;
    if (!f) return 0;
    n = fread(buf, 1, cap, f);
    fclose(f);
    return n;
}

int main(int argc, char **argv)
{
    static uint8_t blob[4096];
    static sv_params_t p;
    uint8_t txt[256], key[64];
    size_t n, kn, i, k = 0;
    const char *why = "";
    sv_params_status_t st;
    if (argc != 3) { fprintf(stderr, "usage: %s <bloc.bin> <cle.hex>\n", argv[0]); return 2; }
    n = slurp(argv[1], blob, sizeof blob);
    kn = slurp(argv[2], txt, sizeof txt);
    for (i = 0; i + 1 < kn && k < sizeof key; ) {
        if (isxdigit(txt[i]) && isxdigit(txt[i + 1])) {
            char h[3] = {(char)txt[i], (char)txt[i + 1], 0};
            key[k++] = (uint8_t)strtoul(h, NULL, 16);
            i += 2;
        } else i++;
    }
    st = sv_params_load(blob, n, key, k, &p, &why);
    if (st == SV_PARAMS_OK) { printf("OK taille=%zu n_joints=%u\n", n, (unsigned)p.n_joints); return 0; }
    printf("REFUSE statut=%d raison=%s\n", (int)st, why ? why : "");
    return 1;
}
