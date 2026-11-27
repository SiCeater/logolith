#ifndef __FILTER_H__
#define __FILTER_H__

/* Bibliothèque de filtres numériques (float), indépendante de la fréquence
 * d'échantillonnage : chaque filtre reçoit sa coupure fc ET la fréquence
 * d'échantillonnage fs à l'init, les coefficients sont calculés une fois.
 * Détails, formules et ordres de grandeur : filter.c.
 *
 * Règle d'usage : *_init() hors de la boucle qui appelle *_apply() (ou depuis
 * la même ISR), jamais en concurrence : la mise à jour des coefficients n'est
 * pas atomique. */

#include <stdbool.h>

/* ── Passe-bas du 1er ordre (PT1) ── */
typedef struct {
    float k;    /* gain de la récurrence y += k·(x − y), 0 < k ≤ 1 (1 = transparent) */
    float y;    /* état = dernière sortie */
} pt1_t;

void  pt1_init(pt1_t *f, float fc_hz, float fs_hz);
float pt1_apply(pt1_t *f, float x);

/* ── Biquad (2e ordre), forme directe II transposée ── */
typedef struct {
    float b0, b1, b2;   /* numérateur (a0 normalisé à 1) */
    float a1, a2;       /* dénominateur */
    float s1, s2;       /* états */
} biquad_t;

/* Passe-bas 2e ordre, q = 0,7071 → Butterworth (pas de surtension). */
void  biquad_init_lpf(biquad_t *f, float fc_hz, float fs_hz, float q);
/* Coupe-bande centré sur fc, q = fc / largeur à −3 dB. */
void  biquad_init_notch(biquad_t *f, float fc_hz, float fs_hz, float q);
/* Filtre transparent (y = x) : slot de notch inactif. */
void  biquad_init_bypass(biquad_t *f);
float biquad_apply(biquad_t *f, float x);

#define FILTER_Q_BUTTERWORTH    0.70710678f

#endif
