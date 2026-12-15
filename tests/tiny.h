/* tiny.h — micro-harnais de test (aucune dépendance). */
#ifndef TINY_H
#define TINY_H
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static int g_fail = 0, g_checks = 0;

#define CHECK(c) do { g_checks++; if (!(c)) { g_fail++; \
    fprintf(stderr, "  ECHEC %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

#define CHECK_EQ_U(a, b) do { unsigned long long _a = (unsigned long long)(a), _b = (unsigned long long)(b); \
    g_checks++; if (_a != _b) { g_fail++; \
    fprintf(stderr, "  ECHEC %s:%d: %s == %s (obtenu %llu, attendu %llu)\n", __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)

#define RUN(fn) do { int _f0 = g_fail; fn(); printf("%s %s\n", g_fail == _f0 ? "PASS" : "FAIL", #fn); } while (0)

#define TEST_DONE() do { printf("== %s : %d verifications, %d echec(s)\n", __FILE__, g_checks, g_fail); \
    return g_fail ? 1 : 0; } while (0)

#endif
