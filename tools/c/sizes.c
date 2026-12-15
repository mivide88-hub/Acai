/* Empreinte mémoire statique du superviseur (aucune allocation dynamique : tout est ici). */
#include <stdio.h>
#include "sv/sv_supervisor.h"
int main(void)
{
    printf("sv_t (etat du superviseur)          : %zu octets\n", sizeof(sv_t));
    printf("sv_bb_t (boite noire, RAM)          : %zu octets (%u echantillons de %u octets)\n", sizeof(sv_bb_t), (unsigned)SV_BB_CAP, (unsigned)SV_BB_REC_SIZE);
    printf("sv_params_t (parametres, lecture seule) : %zu octets\n", sizeof(sv_params_t));
    printf("sv_link_parser_t                    : %zu octets\n", sizeof(sv_link_parser_t));
    printf("stockage non volatil requis (2 emplacements) : %u octets\n", (unsigned)(2u * SV_BB_SLOT_SIZE));
    return 0;
}
