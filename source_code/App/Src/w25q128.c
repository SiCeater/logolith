/**
 * w25q128.c
 * Driver bas niveau de la flash SPI W25Q128 (blackbox), SPI2 en polling.
 *
 * ── Bus ──────────────────────────────────────────────────────────────────
 * SPI2 (APB1, 42 MHz) / 2 = 21 MHz, mode 0 (CPOL 0, CPHA 0), MSB en premier,
 * NSS logiciel (CS = FLASH_SPI2_CS, PB12). La puce accepte les modes 0 et 3
 * et bien plus que 21 MHz (133 MHz en lecture rapide) ; la lecture « normale »
 * (0x03, sans octet d'attente) est garantie jusqu'à 50 MHz : suffisant ici.
 *
 * ── Pourquoi du polling et pas du DMA ────────────────────────────────────
 * Un octet dure 0,38 µs à 21 MHz ; une page de 256 octets + 4 de commande prend
 * ~0,15 ms en polling (boucle comprise). Au débit de la blackbox (50 Ko/s ≈
 * 200 pages/s), ça fait ~3 % du temps de la boucle principale, qui est
 * préemptable par toutes les IRQ : le polling ne gêne pas la fast loop. Le DMA
 * pourra venir plus tard (SPI2 : DMA1 Stream3 RX / Stream4 TX, canal 0) si le
 * bus partagé avec le PMW3901 le demande.
 *
 * ── Organisation de la puce ──────────────────────────────────────────────
 * 16 Mo = 65 536 pages de 256 octets = 4 096 secteurs de 4 Ko. Une case
 * effacée vaut 0xFF ; programmer ne fait passer des bits que de 1 à 0. On
 * efface donc par secteur avant d'écrire, et on écrit par page.
 *
 * ── Temps typiques / maximaux (datasheet W25Q128JV, caractéristiques AC) ─
 * Puce montée sur la LithCore : marquage « 25Q128JVS… Winbond » = W25Q128JV
 * en SOIC-8 208 mil. ID JEDEC attendu : EF 40 18 (EF 70 18 pour les variantes
 * « M », gérées aussi). Datasheet non encore copiée dans documentation/.
 *   programmation d'une page   0,4 ms /  3 ms
 *   effacement secteur 4 Ko    45 ms  / 400 ms
 *   effacement puce entière    40 s   / 200 s
 * Pendant ces opérations, seule la lecture du registre d'état répond.
 *
 * ── Commandes utilisées ─────────────────────────────────────────────────
 *   0x66 + 0x99  reset logiciel (tRST ≈ 30 µs)
 *   0x9F         ID JEDEC : constructeur (0xEF = Winbond), type, capacité
 *                (0x18 → 2^24 = 16 Mo)
 *   0x05         registre d'état 1 : bit 0 BUSY, bit 1 WEL, bits 2..6 protection
 *   0x06         Write Enable (obligatoire avant chaque programmation /
 *                effacement, la puce le retombe d'elle-même à la fin)
 *   0x50 + 0x01  écriture VOLATILE du registre d'état 1 (pour lever la
 *                protection sans user les cellules non volatiles)
 *   0x03         lecture, 0x02 programmation de page,
 *   0x20         effacement secteur, 0xC7 effacement puce
 */
#include "w25q128.h"
#include "main.h"       /* LL SPI / GPIO, labels CubeMX FLASH_SPI2_CS_* */
#include "global.h"     /* get_ms */

#define W25Q_SPI            SPI2

#define CMD_RESET_ENABLE    0x66U
#define CMD_RESET           0x99U
#define CMD_JEDEC_ID        0x9FU
#define CMD_READ_SR1        0x05U
#define CMD_WRITE_ENABLE    0x06U
#define CMD_VOLATILE_SR_WE  0x50U
#define CMD_WRITE_SR1       0x01U
#define CMD_READ            0x03U
#define CMD_PAGE_PROGRAM    0x02U
#define CMD_SECTOR_ERASE    0x20U
#define CMD_CHIP_ERASE      0xC7U

#define SR1_BUSY            0x01U
#define SR1_PROTECT_MASK    0x7CU   /* BP0..BP2, TB, SEC */

#define WINBOND_MFR_ID      0xEFU

static inline void cs_low(void)  { LL_GPIO_ResetOutputPin(FLASH_SPI2_CS_GPIO_Port, FLASH_SPI2_CS_Pin); }
static inline void cs_high(void)
{
    while (LL_SPI_IsActiveFlag_BSY(W25Q_SPI));   /* dernier octet réellement sorti */
    LL_GPIO_SetOutputPin(FLASH_SPI2_CS_GPIO_Port, FLASH_SPI2_CS_Pin);
}

/* Échange un octet (full duplex). On attend RXNE avant d'envoyer le suivant :
 * une IRQ peut interrompre entre deux octets sans risque de débordement, le
 * maître SPI attend simplement (l'horloge s'arrête). */
static uint8_t xfer(uint8_t b)
{
    while (!LL_SPI_IsActiveFlag_TXE(W25Q_SPI));
    LL_SPI_TransmitData8(W25Q_SPI, b);
    while (!LL_SPI_IsActiveFlag_RXNE(W25Q_SPI));
    return LL_SPI_ReceiveData8(W25Q_SPI);
}

static void cmd_addr(uint8_t cmd, uint32_t addr)
{
    xfer(cmd);
    xfer((uint8_t)(addr >> 16));
    xfer((uint8_t)(addr >> 8));
    xfer((uint8_t)addr);
}

static void cmd_only(uint8_t cmd)
{
    cs_low(); xfer(cmd); cs_high();
}

static uint8_t read_sr1(void)
{
    cs_low();
    xfer(CMD_READ_SR1);
    uint8_t sr = xfer(0xFFU);
    cs_high();
    return sr;
}

void W25Q_ReadJedec(uint8_t id[3])
{
    cs_low();
    xfer(CMD_JEDEC_ID);
    id[0] = xfer(0xFFU);
    id[1] = xfer(0xFFU);
    id[2] = xfer(0xFFU);
    cs_high();
}

bool W25Q_Init(uint32_t *capacity)
{
    *capacity = 0;
    LL_GPIO_SetOutputPin(FLASH_SPI2_CS_GPIO_Port, FLASH_SPI2_CS_Pin);
    LL_SPI_Enable(W25Q_SPI);   /* MX_SPI2_Init configure SPI2 mais ne l'active pas */

    /* Reset logiciel : remet la puce dans un état connu même si le MCU a
     * redémarré au milieu d'une commande (CS relâché en plein transfert). */
    cmd_only(CMD_RESET_ENABLE);
    cmd_only(CMD_RESET);
    LL_mDelay(1);              /* tRST ≈ 30 µs, 1 ms de marge */

    uint8_t id[3];
    W25Q_ReadJedec(id);
    if (id[0] != WINBOND_MFR_ID || id[2] < 0x10U || id[2] > 0x20U) return false;
    *capacity = 1UL << id[2];

    /* Protection en écriture : neuve, la puce sort d'usine avec BP = 0 (rien
     * de protégé). Si des bits de protection sont levés, programmations et
     * effacements seraient ignorés EN SILENCE : on les efface en volatile (la
     * levée est refaite à chaque boot, sans user la puce). */
    if (read_sr1() & SR1_PROTECT_MASK) {
        cmd_only(CMD_VOLATILE_SR_WE);
        cs_low(); xfer(CMD_WRITE_SR1); xfer(0x00U); cs_high();
        if (read_sr1() & SR1_PROTECT_MASK) return false;
    }
    return true;
}

bool W25Q_IsBusy(void)
{
    return (read_sr1() & SR1_BUSY) != 0U;
}

bool W25Q_WaitIdle(uint32_t timeout_ms)
{
    uint32_t t0 = get_ms();
    while (W25Q_IsBusy()) {
        if ((get_ms() - t0) >= timeout_ms) return false;
    }
    return true;
}

void W25Q_Read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    cs_low();
    cmd_addr(CMD_READ, addr);
    for (uint32_t i = 0; i < len; i++) buf[i] = xfer(0xFFU);
    cs_high();
}

void W25Q_PageProgram(uint32_t addr, const uint8_t *buf, uint16_t len)
{
    if (len == 0U || len > W25Q_PAGE_SIZE) return;
    cmd_only(CMD_WRITE_ENABLE);
    cs_low();
    cmd_addr(CMD_PAGE_PROGRAM, addr);
    for (uint16_t i = 0; i < len; i++) xfer(buf[i]);
    cs_high();                 /* la programmation démarre au front montant de CS */
}

void W25Q_SectorErase(uint32_t addr)
{
    cmd_only(CMD_WRITE_ENABLE);
    cs_low();
    cmd_addr(CMD_SECTOR_ERASE, addr);
    cs_high();
}

void W25Q_ChipErase(void)
{
    cmd_only(CMD_WRITE_ENABLE);
    cmd_only(CMD_CHIP_ERASE);
}
