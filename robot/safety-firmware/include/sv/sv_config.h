/* sv_config.h — dimensions compilées du superviseur de sécurité A3.
 * Aucune allocation dynamique : tout est dimensionné ici (SEC-01, QUA-01). */
#ifndef SV_CONFIG_H
#define SV_CONFIG_H

#define SV_MAX_JOINTS        16u   /* articulations / actionneurs gérés */
#define SV_NUM_STATES         4u
#define SV_LINK_MAX_PAYLOAD 256u
#define SV_EVENT_QUEUE       64u

/* Boîte noire (SEC-10) */
#define SV_BB_RATE_HZ        50u   /* cadence d'échantillonnage */
#define SV_BB_PRE_S          60u   /* secondes conservées avant le déclenchement */
#define SV_BB_POST_S          2u   /* secondes enregistrées après le déclenchement */
#define SV_BB_POST_MAX_S     10u   /* plafond d'extension de la queue (rafale de déclenchements) */

#endif
