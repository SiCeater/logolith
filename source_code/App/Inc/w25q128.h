#ifndef __W25Q128_H__
#define __W25Q128_H__

/* Driver bas niveau de la mémoire flash SPI Winbond W25Q128 (16 Mo), sur SPI2,
 * CS = FLASH_SPI2_CS (PB12). Détails : w25q128.c.
 *
 * Toutes les fonctions sont en polling et appelées UNIQUEMENT depuis la boucle
 * principale (propriétaire unique du bus SPI2, qui sera partagé plus tard avec
 * le PMW3901). Les commandes d'écriture et d'effacement rendent la main tout de
 * suite : la puce travaille ensuite seule, W25Q_IsBusy() dit quand elle a fini. */

#include <stdint.h>
#include <stdbool.h>

#define W25Q_PAGE_SIZE      256U        /* unité de programmation */
#define W25Q_SECTOR_SIZE    4096U       /* plus petite unité d'effacement */

/* Reset logiciel, lecture de l'identifiant JEDEC, levée de la protection en
 * écriture si besoin. Renvoie true si une puce Winbond est reconnue ;
 * *capacity reçoit alors sa taille en octets (16 Mo pour une W25Q128). */
bool W25Q_Init(uint32_t *capacity);

void W25Q_ReadJedec(uint8_t id[3]);

/* true tant qu'une programmation ou un effacement est en cours (bit BUSY). */
bool W25Q_IsBusy(void);

/* Attente active de la fin d'opération, timeout_ms au plus. true = terminé. */
bool W25Q_WaitIdle(uint32_t timeout_ms);

/* Lecture (commande 0x03), longueur et adresse quelconques. Puce non occupée. */
void W25Q_Read(uint32_t addr, uint8_t *buf, uint32_t len);

/* Programme len ≤ 256 octets à addr. /!\ Ne doit pas franchir une frontière de
 * page (sinon la puce reboucle au début de la page) et la zone doit être
 * effacée (on ne peut que faire passer des bits de 1 à 0). Non bloquant. */
void W25Q_PageProgram(uint32_t addr, const uint8_t *buf, uint16_t len);

/* Efface le secteur de 4 Ko qui contient addr (tout à 0xFF). Non bloquant. */
void W25Q_SectorErase(uint32_t addr);

/* Efface toute la puce. Non bloquant, mais la puce reste occupée ~40 s. */
void W25Q_ChipErase(void);

#endif
