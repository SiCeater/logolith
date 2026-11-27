#ifndef __GYRO_FILTER_H__
#define __GYRO_FILTER_H__

/* Chaîne de filtrage gyro du chemin de CONTRÔLE (voir gyro_filter.c).
 * L'estimateur d'attitude aura son propre filtrage, distinct. */

#include <stdint.h>

/* Coupures de départ [validées le 20/11/2026 comme points de départ, à
 * ajuster d'après les spectres blackbox]. */
#define GYRO_LPF_HZ         100.0f  /* biquad Butterworth, chemin P / I */
#define GYRO_DLPF_HZ        50.0f   /* PT1, chemin D (mesure seulement) */

#define GYRO_NOTCH_SLOTS    2U      /* notchs communs aux deux chemins, inactifs par défaut */

/* Sorties (rad/s, repère capteur). PRODUCTEUR UNIQUE : GyroFilter_Update(),
 * dans la fast loop (IRQ DMA2_Stream0), à ICM42688_ODR_HZ. Consommateurs :
 * PID et blackbox, dans la MÊME ISR → pas de mécanisme de cohérence requis.
 * Toute lecture hors de cette ISR devra passer par un instantané. */
extern float gyro_pi[3];    /* chemin P / I : notchs + passe-bas Butterworth */
extern float gyro_d[3];     /* chemin D     : notchs + PT1 (le PID en prendra −d/dt) */

/* Calcule tous les coefficients pour la fréquence d'échantillonnage fs_hz.
 * À appeler AVANT le démarrage de la fast loop (FastLoop_Init). */
void GyroFilter_Init(float fs_hz);

/* Active (fc_hz > 0) ou coupe (fc_hz ≤ 0) un notch sur les 3 axes.
 * q = fc / largeur à −3 dB. Hors fast loop uniquement tant que celle-ci ne
 * tourne pas (pas atomique). */
void GyroFilter_SetNotch(uint8_t slot, float fc_hz, float q);

/* Une itération : g = gyro calibré (rad/s). Appelée par FastLoop_Run. */
void GyroFilter_Update(const float g[3]);

#endif
