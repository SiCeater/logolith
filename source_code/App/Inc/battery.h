#ifndef __BATTERY_H__
#define __BATTERY_H__

/* Mesure de la tension batterie (pont diviseur sur PC5 = ADC1_IN15, label
 * CubeMX V_BAT), détection du nombre d'éléments, alarmes basse tension.
 * Fonctionnement, précision et ordres de grandeur : battery.c. */

#include <stdint.h>
#include <stdbool.h>

/* ── Matériel ── pont 100 kΩ (haut) / 10 kΩ (bas) → rapport 11 */
#define BAT_DIV_R_TOP_OHM       100000.0f
#define BAT_DIV_R_BOT_OHM       10000.0f
/* Correction finale de gain (tolérance des résistances, fuite de l'entrée) :
 * mesurer la batterie au multimètre et mettre trim = V_multimètre / V_affichée. */
#define BAT_SCALE_TRIM          1.008f   /* banc 27/11/2026 : 15,32 V multimètre / 15,20 V lus */

/* ── Nombre d'éléments, FIXÉ en dur (pas de détection) ── affiché au boot.
 * 4 = banc actuel ; passer à 6 pour le 6S. Au plus 8 (8S plein = 33,6 V <
 * 36,3 V de pleine échelle). */
#define BAT_CELLS               4U
/* Contrôle de cohérence au branchement : tension par élément attendue */
#define BAT_CELL_SANE_MIN_V     3.00f
#define BAT_CELL_SANE_MAX_V     4.35f

/* ── Seuils par élément (LiPo), sur la tension filtrée lente ── */
#define BAT_CELL_WARN_V         3.50f    /* alarme : bips lents */
#define BAT_CELL_CRIT_V         3.30f    /* critique : bips rapides, armement refusé */
#define BAT_CELL_HYST_V         0.10f    /* retour à l'état meilleur : seuil + hystérésis */
#define BAT_ALARM_DELAY_MS      2000U    /* condition tenue en continu avant de changer d'état */

/* ── Présence ── en dessous : pas de batterie (alimentation USB seule) */
#define BAT_PRESENT_MIN_V       4.0f
#define BAT_SETTLE_MS           500U     /* attente après branchement (rebonds du connecteur) */

/* ── Filtres (PT1, fréquences de coupure) ── */
#define BAT_LPF_FAST_HZ         10.0f    /* blackbox, future compensation de tension */
#define BAT_LPF_SLOW_HZ         0.5f     /* alarmes, affichage */
#define BAT_LPF_VREF_HZ         0.5f     /* mesure de VDDA par VREFINT */

typedef enum {
    BAT_NONE = 0,       /* pas de batterie (USB seul) */
    BAT_DETECTING,      /* branchée, attente de stabilisation (BAT_SETTLE_MS) */
    BAT_OK,
    BAT_WARNING,
    BAT_CRITICAL
} bat_state_t;

/* À appeler une fois au boot, après MX_ADC1_Init. */
void Battery_Init(void);

/* Slow loop (~500 Hz). dt_s = temps réellement écoulé depuis l'appel
 * précédent. Non bloquant (lance une conversion, lit la précédente). */
void Battery_Process(float dt_s);

/* Boucle principale, temps libre : une ligne ~1 Hz sous debug_bat. */
void Battery_Debug_Process(void);

/* Lecteurs. Producteur unique : Battery_Process (boucle principale).
 * Battery_GetMillivolts et Battery_GetState lisent un mot de 16 / 8 bits
 * aligné, écrit d'un seul coup : lecture atomique, utilisables depuis la
 * fast loop (ISR) sans verrou. */
uint16_t    Battery_GetMillivolts(void);     /* filtré BAT_LPF_FAST_HZ, mV (0 si absente) */
bat_state_t Battery_GetState(void);
float       Battery_GetVoltage(void);        /* filtré rapide, V */
float       Battery_GetVoltageSlow(void);    /* filtré lent, V */
uint8_t     Battery_GetCells(void);          /* BAT_CELLS */
float       Battery_GetCellVoltage(void);    /* lent / éléments, V (0 si absente) */
bool        Battery_IsPresent(void);

#endif
