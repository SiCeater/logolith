/**
 * filter.c
 * Filtres numériques élémentaires : PT1, biquad passe-bas, biquad notch.
 *
 * ── Portabilité ──────────────────────────────────────────────────────────
 * Aucune fréquence codée en dur : fc et fs sont des paramètres, les
 * coefficients sont calculés à l'init. Passer la boucle de 1 à 2 kHz (ou
 * changer de MCU) ne demande que de rappeler les *_init() avec le nouveau fs.
 *
 * ── PT1 : y[n] = y[n−1] + k·(x[n] − y[n−1]) ─────────────────────────────
 * C'est le RC numérique. On prend k = 1 − exp(−2π·fc/fs) : le pôle discret
 * z = 1 − k = exp(−ωc·Ts) est exactement l'image du pôle continu −ωc
 * (« pôle apparié »). À fc ≪ fs, la réponse suit le RC analogique (pente
 * −20 dB/décade, retard ≈ 1/(2π·fc) à basse fréquence), puis s'en écarte en
 * approchant fs/2 (pas de zéro à Nyquist : le rejet plafonne).
 * Réponse calculée, fs = 1 kHz :
 *   fc = 100 Hz : −6,1° à 15 Hz, −2,9 dB à 100 Hz, −9,8 dB à 379 Hz, −10,3 dB à 499 Hz
 *   fc =  50 Hz : −14,1° à 15 Hz (−0,4 dB), −8,4 dB à 126 Hz, −15,5 dB à 379 Hz
 * Betaflight utilise k = Ts/(RC + Ts), qui revient au même à fc ≪ fs ; la
 * forme exponentielle reste juste quand fc se rapproche de fs/2.
 *
 * ── Biquad : transformée bilinéaire avec prewarp (formules RBJ) ─────────
 * La bilinéaire s = (2/Ts)·(1 − z⁻¹)/(1 + z⁻¹) déforme l'axe des fréquences
 * (f_numérique = (fs/π)·atan(π·f_analogique/fs)). Le « prewarp » choisit la
 * fréquence analogique pour que la coupure tombe EXACTEMENT sur fc après
 * transformation. Avec ω0 = 2π·fc/fs et α = sin(ω0)/(2q) :
 *   passe-bas : b0 = b2 = (1 − cos ω0)/2, b1 = 1 − cos ω0
 *   notch     : b0 = b2 = 1,              b1 = −2·cos ω0
 *   commun    : a0 = 1 + α, a1 = −2·cos ω0, a2 = 1 − α   (tout divisé par a0)
 * Effet secondaire utile de la bilinéaire sur le passe-bas : ses deux zéros
 * sont en z = −1, donc atténuation infinie à fs/2 (500 Hz à 1 kHz).
 * Réponse calculée, Butterworth (q = 0,7071) fc = 100 Hz à fs = 1 kHz :
 *   −11,8° à 15 Hz, −3,0 dB à 100 Hz, −5,7 dB à 126 Hz, −35,5 dB à 379 Hz
 *   (l'équivalent analogique ne ferait que −23 dB à 379 Hz : le zéro à
 *   Nyquist de la bilinéaire aide beaucoup en haut du spectre).
 * Notch : gain nul exactement à fc, −3 dB à fc ± fc/(2q). Plus q est grand,
 * plus il est étroit et moins il coûte de phase sous fc, mais plus il faut
 * que la raie visée soit stable en fréquence. Ex. fc = 126 Hz, q = 3 :
 * −2,2° et 0 dB à 15 Hz, −1,6 dB à 100 Hz.
 *
 * ── Forme directe II transposée (DF2T) ──────────────────────────────────
 *   y  = b0·x + s1
 *   s1 = b1·x − a1·y + s2
 *   s2 = b2·x − a2·y
 * Deux états seulement, et c'est la forme la moins sensible aux arrondis en
 * float simple précision (les états restent de l'ordre du signal). Le FPU du
 * F405 fait un biquad en ~10 cycles, soit < 0,1 µs.
 *
 * ── Garde-fous ───────────────────────────────────────────────────────────
 * fc ≤ 0 → filtre transparent (permet de « couper » un filtre par config).
 * fc est plafonnée à 0,45·fs : au-delà de fs/2 la formule n'a plus de sens.
 */
#include "filter.h"
#include <math.h>

#define FILTER_PI       3.14159265f
#define FILTER_FC_MAX   0.45f       /* fc maxi en fraction de fs */

static float clamp_fc(float fc_hz, float fs_hz)
{
    float fmax = FILTER_FC_MAX * fs_hz;
    return (fc_hz > fmax) ? fmax : fc_hz;
}

/* ── PT1 ───────────────────────────────────────────────────────────────── */

void pt1_init(pt1_t *f, float fc_hz, float fs_hz)
{
    f->y = 0.0f;
    if (fc_hz <= 0.0f || fs_hz <= 0.0f) { f->k = 1.0f; return; }   /* transparent */
    fc_hz = clamp_fc(fc_hz, fs_hz);
    f->k = 1.0f - expf(-2.0f * FILTER_PI * fc_hz / fs_hz);
}

float pt1_apply(pt1_t *f, float x)
{
    f->y += f->k * (x - f->y);
    return f->y;
}

/* ── Biquad ────────────────────────────────────────────────────────────── */

void biquad_init_bypass(biquad_t *f)
{
    f->b0 = 1.0f; f->b1 = 0.0f; f->b2 = 0.0f;
    f->a1 = 0.0f; f->a2 = 0.0f;
    f->s1 = 0.0f; f->s2 = 0.0f;
}

/* Termes communs aux deux types : renvoie cos ω0, écrit 1/a0, a1, a2. */
static float biquad_common(biquad_t *f, float fc_hz, float fs_hz, float q, float *inv_a0)
{
    float w0    = 2.0f * FILTER_PI * fc_hz / fs_hz;
    float cw    = cosf(w0);
    float alpha = sinf(w0) / (2.0f * q);
    *inv_a0 = 1.0f / (1.0f + alpha);
    f->a1   = -2.0f * cw * (*inv_a0);
    f->a2   = (1.0f - alpha) * (*inv_a0);
    f->s1   = 0.0f;
    f->s2   = 0.0f;
    return cw;
}

void biquad_init_lpf(biquad_t *f, float fc_hz, float fs_hz, float q)
{
    if (fc_hz <= 0.0f || fs_hz <= 0.0f || q <= 0.0f) { biquad_init_bypass(f); return; }
    fc_hz = clamp_fc(fc_hz, fs_hz);
    float inv_a0;
    float cw = biquad_common(f, fc_hz, fs_hz, q, &inv_a0);
    f->b0 = 0.5f * (1.0f - cw) * inv_a0;
    f->b1 = (1.0f - cw) * inv_a0;
    f->b2 = f->b0;
}

void biquad_init_notch(biquad_t *f, float fc_hz, float fs_hz, float q)
{
    if (fc_hz <= 0.0f || fs_hz <= 0.0f || q <= 0.0f) { biquad_init_bypass(f); return; }
    fc_hz = clamp_fc(fc_hz, fs_hz);
    float inv_a0;
    float cw = biquad_common(f, fc_hz, fs_hz, q, &inv_a0);
    f->b0 = inv_a0;
    f->b1 = -2.0f * cw * inv_a0;
    f->b2 = inv_a0;
}

float biquad_apply(biquad_t *f, float x)
{
    float y = f->b0 * x + f->s1;
    f->s1   = f->b1 * x - f->a1 * y + f->s2;
    f->s2   = f->b2 * x - f->a2 * y;
    return y;
}
