#ifndef __BLACKBOX_H__
#define __BLACKBOX_H__

/* Blackbox : enregistrement à la fréquence de la fast loop dans la flash
 * W25Q128 (SPI2). Format, fonctionnement et ordres de grandeur : blackbox.c.
 * Décodage côté PC : tools/blackbox.py (racine du dépôt). */

#include <stdint.h>
#include <stdbool.h>

#define BB_FORMAT_VERSION   2U          /* v2 : + vbat_mv, flags batterie (52 o) */
#define BB_HEADER_SIZE      256U        /* en-tête de session = 1 page entière */
#define BB_RING_SIZE        32768U      /* puissance de 2 ; 32 Ko ≈ 630 ms d'avance à 52 Ko/s */
#define BB_FRAME_SYNC       0xA5U

/* Bits de bb_frame_t.flags */
#define BB_FLAG_ARMED       0x01U
#define BB_FLAG_FAILSAFE    0x02U
#define BB_FLAG_ESCCAL      0x04U   /* mode calibration ESC (manche des gaz = ESC) */
#define BB_FLAG_BAT_WARN    0x08U   /* batterie basse (battery.c) */
#define BB_FLAG_BAT_CRIT    0x10U   /* batterie critique */

/* Service à la radio (désarmé, gaz en bas, lien OK) : voir blackbox.c et
 * rc_right_stick_corner() (remote_driver.h). */
#define BB_DUMP_HOLD_MS     2000U   /* stick droit coin BAS-GAUCHE + SA seul, 2 s → dump UART5 */
#define BB_ERASE_HOLD_MS    5000U   /* stick droit coin BAS-DROITE + SD seul, 5 s → effacement */

/* Une trame par itération de la fast loop (little-endian, sans bourrage). */
typedef struct __attribute__((packed)) {
    uint8_t  sync;          /* BB_FRAME_SYNC */
    uint8_t  flags;         /* BB_FLAG_* */
    uint16_t seq;           /* n° d'itération (trous = trames perdues) */
    uint32_t t_us;          /* horodatage fast loop, µs (DWT) */
    int16_t  gyro_raw[3];   /* LSB ICM, 16,4 LSB/(°/s), biais de boot déjà retiré par l'ICM */
    int16_t  gyro_pi[3];    /* chemin P / I filtré, même échelle */
    int16_t  gyro_d[3];     /* chemin D filtré, même échelle */
    int16_t  acc_raw[3];    /* LSB ICM, 2048 LSB/g, SANS la calibration 6 faces */
    uint16_t motor[4];      /* commandes M1..M4, 0..3000 */
    int16_t  rc[4];         /* roulis, tangage, lacet (−1..1), gaz (0..1), ×10000 */
    uint16_t exec_01us;     /* temps d'exécution de l'itération PRÉCÉDENTE, 0,1 µs */
    uint16_t vbat_mv;       /* v2 : tension batterie filtrée 10 Hz, mV (0 = absente) */
} bb_frame_t;               /* 52 octets */

/* À appeler une fois au boot, après MX_SPI2_Init, avant la fast loop. */
void Blackbox_Init(void);

/* Boucle principale, à CHAQUE tour (pas seulement à 500 Hz) : démarrage /
 * arrêt de session (armé ou calibration ESC), vidage du tampon vers la flash,
 * effacement par anticipation, commandes radio de dump / effacement complet.
 * Non bloquant, SAUF le dump (~11 µs par octet, voir blackbox.c). */
void Blackbox_Process(void);

/* Fast loop (ISR) uniquement : ajoute une trame si une session est ouverte.
 * t_us = horodatage, exec_cyc = cycles CPU de l'itération précédente. */
void Blackbox_Log(uint32_t t_us, uint32_t exec_cyc);

#endif
