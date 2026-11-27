/**
 * gyro_filter.c
 * Chaîne de filtrage gyro du chemin de contrôle, à la fréquence de la fast loop.
 *
 * ── Schéma-bloc ──────────────────────────────────────────────────────────
 *
 *   gyro (rad/s) ─→ [notch 1] ─→ [notch 2] ─┬─→ [biquad LPF 100 Hz] ─→ gyro_pi ─→ P, I
 *   (ICM : AAF 213 Hz                        │
 *    + UI filter 493 Hz)                     └─→ [PT1 50 Hz] ─────────→ gyro_d ──→ −d/dt → D
 *
 * ── Pourquoi des notchs COMMUNS, en tête ────────────────────────────────
 * Une raie moteur (1×, 3× f_rot…) pollue les deux chemins. Un notch est
 * étroit : son coût en phase sous la raie est faible, et le placer une seule
 * fois avant la séparation évite de le dupliquer. Inactifs (transparents)
 * tant que la blackbox n'a pas montré où sont les raies.
 *
 * ── Pourquoi deux passe-bas différents ensuite ──────────────────────────
 *   - P / I : biquad Butterworth à 100 Hz : −11,8° à 15 Hz, −35,5 dB à
 *     379 Hz (3× f_rot plein gaz 4S estimé), contre −6,1° / −9,8 dB pour un
 *     PT1 à 100 Hz (valeurs discrètes calculées, voir filter.c). Mais
 *     seulement −5,7 dB à 126 Hz : contre la 1× il faut un notch.
 *   - D : la dérivée multiplie le bruit par 2π·f (×25 entre 15 et 379 Hz),
 *     d'où un filtre plus bas (PT1 50 Hz : −14° à 15 Hz, −15,5 dB à 379 Hz ;
 *     à resserrer d'après la blackbox). Il agit sur la MESURE seulement :
 *     le D ne voit jamais la consigne (pas de « derivative kick »). Filtrer
 *     puis dériver ou dériver puis filtrer revient au même (systèmes linéaires) :
 *     la dérivée sera faite dans le PID sur gyro_d.
 *   NB : le chemin D ne passe PAS par le Butterworth : chaque chemin a sa
 *   propre chaîne, réglable indépendamment.
 *
 * ── fs nominal ──────────────────────────────────────────────────────────
 * Les coefficients sont calculés pour fs = ICM42688_ODR_HZ (1000 Hz). L'ICM
 * tourne en réalité à ~996 Hz : les coupures réelles sont ~0,4 % plus basses
 * (99,6 Hz au lieu de 100), négligeable.
 *
 * ── Coût ────────────────────────────────────────────────────────────────
 * Par axe : 2 notchs + 1 biquad + 1 PT1 ≈ 35 cycles avec FPU → ~0,6 µs pour
 * les 3 axes (notchs inactifs compris : ils calculent quand même, ce qui
 * garde un temps d'exécution constant).
 */
#include "gyro_filter.h"
#include "filter.h"

float gyro_pi[3];
float gyro_d[3];

static float    fs;
static biquad_t notch[GYRO_NOTCH_SLOTS][3];
static biquad_t lpf_pi[3];
static pt1_t    lpf_d[3];

void GyroFilter_Init(float fs_hz)
{
    fs = fs_hz;
    for (uint8_t a = 0; a < 3U; a++) {
        for (uint8_t s = 0; s < GYRO_NOTCH_SLOTS; s++) biquad_init_bypass(&notch[s][a]);
        biquad_init_lpf(&lpf_pi[a], GYRO_LPF_HZ, fs, FILTER_Q_BUTTERWORTH);
        pt1_init(&lpf_d[a], GYRO_DLPF_HZ, fs);
        gyro_pi[a] = 0.0f;
        gyro_d[a]  = 0.0f;
    }
}

void GyroFilter_SetNotch(uint8_t slot, float fc_hz, float q)
{
    if (slot >= GYRO_NOTCH_SLOTS) return;
    for (uint8_t a = 0; a < 3U; a++) {
        if (fc_hz > 0.0f) biquad_init_notch(&notch[slot][a], fc_hz, fs, q);
        else              biquad_init_bypass(&notch[slot][a]);
    }
}

void GyroFilter_Update(const float g[3])
{
    for (uint8_t a = 0; a < 3U; a++) {
        float x = g[a];
        for (uint8_t s = 0; s < GYRO_NOTCH_SLOTS; s++) x = biquad_apply(&notch[s][a], x);
        gyro_pi[a] = biquad_apply(&lpf_pi[a], x);
        gyro_d[a]  = pt1_apply(&lpf_d[a], x);
    }
}
