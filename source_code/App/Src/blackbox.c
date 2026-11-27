/**
 * blackbox.c
 * Enregistrement haute fréquence (1 trame par itération de la fast loop) dans
 * la flash SPI W25Q128 (16 Mo, SPI2). Sert au réglage : spectre du gyro brut en
 * fonction des gaz, effet des filtres, plus tard P / I / D / F et consignes.
 *
 * ── Débit et autonomie ───────────────────────────────────────────────────
 * Trame de 52 octets (bb_frame_t, blackbox.h, format v2) à ICM42688_ODR_HZ
 * = 1 kHz → 52 Ko/s → 16 Mo ≈ 320 s ≈ 5,3 min d'enregistrement armé.
 * Côté flash : 52 Ko/s ≈ 200 pages/s ; une page se programme en 0,4 ms typ.
 * (3 ms max) → la puce est occupée ~8 % du temps (60 % dans le pire cas).
 * (v1 = 50 octets, sans la tension batterie ; tools/blackbox.py lit les deux.)
 * Plein débit nécessaire : le spectre gyro doit aller jusqu'à Nyquist (500 Hz).
 *
 * ── Chaîne de données ───────────────────────────────────────────────────
 *
 *   fast loop (ISR, 1 kHz)              boucle principale (thread)
 *   Blackbox_Log() ─→ [tampon circulaire 32 Ko] ─→ Blackbox_Process() ─→ SPI2 ─→ flash
 *     producteur unique : head                consommateur unique : tail
 *
 * Le tampon est sans verrou : un seul écrivain par index (head écrit par
 * l'ISR, tail par la boucle principale), lectures/écritures 32 bits atomiques
 * sur Cortex-M4. Une barrière mémoire (__DMB) garantit que la trame est
 * entièrement écrite AVANT que head n'avance (côté ISR) et qu'on lit head
 * AVANT les données (côté thread).
 * Pourquoi 32 Ko : le seul vrai trou dans le débit flash est l'effacement d'un
 * secteur (45 ms typ., 400 ms max) ; à 52 Ko/s il faut 21 Ko pour couvrir le
 * pire cas. S'ajoutent les prints debug bloquants (~1 ms). 32 Ko = 630 ms de
 * marge, 25 % de la RAM principale. Tampon plein → la trame est jetée et
 * comptée (bb_dropped), seq révèle le trou au décodage.
 *
 * ── Effacement par anticipation ─────────────────────────────────────────
 * On ne peut écrire que dans une zone effacée. Plutôt que d'effacer toute la
 * puce avant chaque vol (40 s), on garde en permanence BB_ERASE_AHEAD
 * secteurs effacés devant le pointeur d'écriture : quand la marge passe sous
 * ce seuil, on efface le secteur suivant (45 ms) et le tampon absorbe l'attente.
 *
 * ── Organisation en flash ───────────────────────────────────────────────
 * Les sessions sont écrites à la suite, à partir de l'adresse 0 :
 *
 *   | en-tête (1 page) | trame | trame | … | dernière page complétée à 0xFF |
 *   | en-tête session suivante | …                                         | 0xFF… (libre)
 *
 *   - une session = de l'armement au désarmement ;
 *   - elle commence toujours en début de page par un en-tête de 256 octets
 *     (magic "LGBB", version, tailles, échelles : voir bb_header_t) ;
 *   - à la fermeture, la dernière page partielle est programmée et le pointeur
 *     saute à la page suivante : le reste reste à 0xFF ;
 *   - le décodeur lit les trames à la suite (taille fixe, octet de synchro
 *     0xA5) jusqu'à trouver 0xFF (fin de session) ou "LGBB" en début de page.
 * Au boot, la fin des données est retrouvée par dichotomie sur les pages
 * (première page entièrement à 0xFF) : 16 lectures de page, ~3 ms. Une page
 * de données ne peut pas être entièrement à 0xFF : elle contient au moins 4
 * octets de synchro 0xA5 (256 / 52).
 *
 * ── Quand enregistre-t-on ───────────────────────────────────────────────
 *   - drone armé (Security_IsArmed) ;
 *   - OU mode calibration ESC (EscCal_InProgress) : le manche des gaz y est
 *     branché en direct sur les 4 ESC. Hélices montées et drone sanglé, c'est
 *     le mode banc pour balayer les gaz et relever le spectre gyro en fonction
 *     des gaz (flag BB_FLAG_ESCCAL dans les trames). On ne peut pas armer
 *     dans ce mode (security.c), d'où ce second déclencheur.
 * Flash pleine → plus d'enregistrement jusqu'à l'effacement complet.
 *
 * ── Dump et effacement à la radio ───────────────────────────────────────
 * La LithCore n'a que le TX de l'UART5 câblé (pas de RX : pas de console de
 * commandes avant la prochaine version de la carte). Les commandes passent
 * donc par la radio, désarmé, gaz en bas, lien OK, hors calibrations :
 *   - stick droit tenu dans le coin BAS-GAUCHE + SA SEUL, 2 s → dump ;
 *   - stick droit tenu dans le coin BAS-DROITE + SD SEUL, 5 s → effacement.
 * Pourquoi le stick droit : il est à ressort et revient toujours au centre ;
 * il faut donc le TENIR en butée pendant toute la durée, en même temps qu'un
 * poussoir. Impossible à déclencher par un interrupteur oublié dans une
 * position (ce qui pouvait arriver avec SC). Coins plutôt que butées : le
 * stick s'y cale, plus facile à tenir. Le coin haut-gauche (avec SA + SD) est
 * la calibration accel : voir le tableau dans remote_driver.h.
 * « Seul » : l'autre poussoir relâché, pour ne jamais se confondre avec SA+SD
 * (calibrations accel et ESC). Il faut relâcher SA et SD avant un nouveau
 * déclenchement. Durée plus longue pour l'effacement : il détruit les données.
 * /!\ Sens des butées = valeurs brutes (gauche / bas ≈ 191 si les voies ne
 * sont pas inversées dans EdgeTX) : à vérifier avec debug_rc.
 *
 * ── Format du dump (UART5, 921600 bauds) : TEXTE hexadécimal ───────────
 *   BBDUMP <taille en octets> HEX
 *   000000: 4C 47 42 42 01 00 00 01 32 00 E8 03 A4 00 00 08
 *   000010: ...                       (16 octets par ligne, adresse en tête)
 *   BBEND <crc32 hex>
 * Chaque ligne finit par CR LF. Pourquoi du texte et pas du binaire : un
 * terminal série ordinaire abîme le binaire (fins de ligne converties, octets
 * non imprimables remplacés), alors que ces lignes restent lisibles et
 * intactes dans n'importe quel log. L'adresse en tête de ligne permet au
 * décodeur de repérer une ligne perdue, et le CRC32 (calculé sur les octets
 * binaires, comme zlib.crc32) valide le tout.
 * Coût : 58 caractères pour 16 octets (×3,6) → ~0,63 ms par ligne à
 * 921600 bauds, soit ~40 s par Mo (455 Ko ≈ 18 s, 16 Mo pleins ≈ 11 min).
 * tools/blackbox.py le récupère en direct (« dump ») ou depuis un log de
 * terminal enregistré (« fromlog ») : tout le texte debug autour est ignoré.
 */
#include "blackbox.h"
#include "w25q128.h"
#include "gyro_filter.h"
#include "icm42688_driver.h"
#include "esc_driver.h"
#include "esc_calib.h"
#include "remote_driver.h"
#include "security.h"
#include "accel_calib.h"   /* ACAL_TRIG_CH_SA / SD / HIGH : poussoirs SA et SD */
#include "led_driver.h"
#include "battery.h"
#include "debug.h"
#include "global.h"
#include "main.h"       /* __DMB (CMSIS) */
#include <string.h>

#define BB_RING_MASK        (BB_RING_SIZE - 1U)
#define BB_ERASE_AHEAD      2U                          /* secteurs effacés d'avance */
#define BB_FRAME_SIZE       ((uint32_t)sizeof(bb_frame_t))
#define BB_CPU_HZ           168000000UL

/* LSB gyro par rad/s : 16,4 LSB/(°/s) × 57,29578 (°/rad) */
#define BB_GYRO_LSB_PER_RAD 939.6508f
#define BB_RC_SCALE         10000.0f
#define BB_SVC_THROTTLE_MAX 0.05f       /* gaz en bas exigés pour dump / effacement */

_Static_assert((BB_RING_SIZE & BB_RING_MASK) == 0U, "BB_RING_SIZE doit etre une puissance de 2");
_Static_assert(sizeof(bb_frame_t) == 52U, "trame blackbox : 52 octets attendus");

/* En-tête de session : une page entière, complétée par des zéros. Tout ce que
 * le décodeur doit savoir pour interpréter les trames sans deviner. */
typedef struct __attribute__((packed)) {
    char     magic[4];              /* "LGBB" */
    uint16_t version;               /* BB_FORMAT_VERSION */
    uint16_t header_size;           /* BB_HEADER_SIZE */
    uint16_t frame_size;            /* sizeof(bb_frame_t) */
    uint16_t loop_hz;               /* fréquence NOMINALE ; la vraie se déduit de t_us */
    uint16_t gyro_lsb_per_dps_x10;  /* 164 */
    uint16_t acc_lsb_per_g;         /* 2048 */
    uint16_t motor_max;             /* 3000 */
    uint16_t rc_scale;              /* 10000 */
    uint16_t gyro_lpf_hz;           /* coupure chemin P / I */
    uint16_t gyro_dlpf_hz;          /* coupure chemin D */
    uint16_t boot_session;          /* n° de session depuis le boot (0, 1…) */
    uint16_t reserved;
    uint32_t start_ms;              /* get_ms() à l'ouverture */
    char     build[24];             /* date de compilation du firmware */
} bb_header_t;
_Static_assert(sizeof(bb_header_t) <= BB_HEADER_SIZE, "en-tete trop grand");

typedef enum {
    BB_OFF,         /* pas de puce reconnue : module inerte */
    BB_IDLE,        /* pas de session */
    BB_START,       /* armé : attente puce libre + secteurs effacés pour l'en-tête */
    BB_REC,         /* session ouverte, l'ISR remplit le tampon */
    BB_STOP,        /* désarmé : vidage du reste du tampon */
    BB_ERASING,     /* effacement complet en cours */
} bb_state_t;

static bb_state_t state = BB_OFF;
static uint32_t   capacity;         /* octets */
static uint32_t   wp;               /* prochaine adresse à programmer (toujours en début de page) */
static uint32_t   erased_end;       /* [wp, erased_end) est connu effacé */
static bool       full;             /* plus de place : enregistrement refusé */
static uint16_t   boot_session;
static uint32_t   session_start_addr;
static uint32_t   erase_t0, erase_last_print;

/* ── Tampon circulaire ISR → thread ── */
static uint8_t           ring[BB_RING_SIZE];
static volatile uint32_t head;          /* écrit par l'ISR seulement */
static volatile uint32_t tail;          /* écrit par le thread seulement */
static volatile bool     recording;     /* autorise l'ISR à produire */
static volatile uint32_t bb_dropped;    /* trames jetées (tampon plein), par session */
static uint16_t          seq;           /* ISR seulement */

static uint8_t page[W25Q_PAGE_SIZE];    /* tampon de page côté thread */

/* ── Suivi des combinaisons radio de service (thread) ── */
static bool     svc_rearmed = false;    /* false au boot : SA / SD tenus au démarrage ne déclenchent rien */
static uint8_t  svc_holding;            /* 0 rien, 1 SA seul, 2 SD seul */
static uint32_t svc_since;

static void bb_dump(void);
static void bb_erase_all(void);
static void bb_print_info(void);

/* Session souhaitée : armé, ou manche des gaz en direct (calibration ESC). */
static bool session_wanted(void)
{
    return Security_IsArmed() || EscCal_InProgress();
}

/* ── Affichage ─────────────────────────────────────────────────────────── */

static void bb_print(const char *s) { print_to_console((char *)s, (uint16_t)strlen(s)); }

static void bb_print_u32(uint32_t v)
{
    char tmp[10], out[10];
    uint8_t k = 0;
    do { tmp[k++] = (char)('0' + v % 10U); v /= 10U; } while (v != 0U);
    for (uint8_t i = 0; i < k; i++) out[i] = tmp[k - 1U - i];
    print_to_console(out, k);
}

static void bb_print_hex32(uint32_t v)
{
    char out[8];
    for (int i = 7; i >= 0; i--) { uint8_t d = (uint8_t)(v & 0xFU); out[i] = (char)(d < 10U ? (uint8_t)('0' + d) : (uint8_t)('a' + d - 10U)); v >>= 4; }
    print_to_console(out, 8);
}

/* ── Fast loop : production des trames ────────────────────────────────── */

static int16_t sat16(float x)
{
    if (x >  32767.0f) return  32767;
    if (x < -32768.0f) return -32768;
    return (int16_t)(x + (x >= 0.0f ? 0.5f : -0.5f));
}

void Blackbox_Log(uint32_t t_us, uint32_t exec_cyc)
{
    if (!recording) return;

    uint32_t h = head;
    if ((BB_RING_SIZE - (h - tail)) < BB_FRAME_SIZE) {   /* tampon plein */
        bb_dropped++;
        seq++;
        return;
    }

    bb_frame_t f;
    f.sync  = BB_FRAME_SYNC;
    f.flags = (Security_IsArmed() ? BB_FLAG_ARMED : 0U) |
              (rc_failsafe.state == FAILSAFE_ACTIVE ? BB_FLAG_FAILSAFE : 0U) |
              (EscCal_InProgress() ? BB_FLAG_ESCCAL : 0U);
    {
        bat_state_t bs = Battery_GetState();          /* octet atomique, battery.h */
        if (bs == BAT_WARNING)  f.flags |= BB_FLAG_BAT_WARN;
        if (bs == BAT_CRITICAL) f.flags |= BB_FLAG_BAT_CRIT;
    }
    f.seq   = seq++;
    f.t_us  = t_us;
    f.gyro_raw[0] = icm42688.raw_gx;
    f.gyro_raw[1] = icm42688.raw_gy;
    f.gyro_raw[2] = icm42688.raw_gz;
    for (uint8_t a = 0; a < 3U; a++) {
        f.gyro_pi[a] = sat16(gyro_pi[a] * BB_GYRO_LSB_PER_RAD);
        f.gyro_d[a]  = sat16(gyro_d[a]  * BB_GYRO_LSB_PER_RAD);
    }
    f.acc_raw[0] = icm42688.raw_ax;
    f.acc_raw[1] = icm42688.raw_ay;
    f.acc_raw[2] = icm42688.raw_az;
    for (uint8_t m = 0; m < 4U; m++) f.motor[m] = ESC_Get_Cmd((uint8_t)(m + 1U));
    f.rc[0] = sat16(rc_axes.roll     * BB_RC_SCALE);
    f.rc[1] = sat16(rc_axes.pitch    * BB_RC_SCALE);
    f.rc[2] = sat16(rc_axes.yaw      * BB_RC_SCALE);
    f.rc[3] = sat16(rc_axes.throttle * BB_RC_SCALE);
    {
        uint32_t e = exec_cyc * 10U / (BB_CPU_HZ / 1000000UL);   /* 0,1 µs */
        f.exec_01us = (uint16_t)(e > 0xFFFFU ? 0xFFFFU : e);
    }
    f.vbat_mv = Battery_GetMillivolts();              /* mot 16 bits atomique */

    /* Copie dans le tampon, en deux morceaux si on passe la fin */
    const uint8_t *src = (const uint8_t *)&f;
    uint32_t idx   = h & BB_RING_MASK;
    uint32_t first = BB_RING_SIZE - idx;
    if (first >= BB_FRAME_SIZE) {
        memcpy(&ring[idx], src, BB_FRAME_SIZE);
    } else {
        memcpy(&ring[idx], src, first);
        memcpy(&ring[0], src + first, BB_FRAME_SIZE - first);
    }
    __DMB();                    /* trame complète en mémoire AVANT de publier head */
    head = h + BB_FRAME_SIZE;
}

/* ── Boucle principale ────────────────────────────────────────────────── */

static bool page_is_erased(uint32_t addr)
{
    W25Q_Read(addr, page, W25Q_PAGE_SIZE);
    for (uint32_t i = 0; i < W25Q_PAGE_SIZE; i++) if (page[i] != 0xFFU) return false;
    return true;
}

/* Première page effacée, par dichotomie (les données sont contiguës depuis 0). */
static uint32_t find_end(void)
{
    uint32_t lo = 0, hi = capacity / W25Q_PAGE_SIZE;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2U;
        if (page_is_erased(mid * W25Q_PAGE_SIZE)) hi = mid; else lo = mid + 1U;
    }
    return lo * W25Q_PAGE_SIZE;
}

void Blackbox_Init(void)
{
    uint8_t id[3];
    bool ok = W25Q_Init(&capacity);
    W25Q_ReadJedec(id);
    if (!ok) {
        state = BB_OFF;
        if (debug_init) {
            bb_print("\n\rBB : flash SPI2 non reconnue (JEDEC ");
            bb_print_hex32(((uint32_t)id[0] << 16) | ((uint32_t)id[1] << 8) | id[2]);
            bb_print("), blackbox desactivee");
        }
        return;
    }
    wp = find_end();
    /* Le reste du secteur courant a été effacé avec lui ; au-delà, on ne
     * présume rien : l'effacement par anticipation s'en charge. */
    erased_end = (wp + W25Q_SECTOR_SIZE - 1U) & ~(W25Q_SECTOR_SIZE - 1U);
    full  = (wp + 2U * W25Q_PAGE_SIZE > capacity);
    state = BB_IDLE;
    if (debug_init) {
        bb_print("\n\rBB : flash ");
        bb_print_u32(capacity >> 20); bb_print(" Mo (JEDEC ");
        bb_print_hex32(((uint32_t)id[0] << 16) | ((uint32_t)id[1] << 8) | id[2]);
        bb_print("), ");
        bb_print_u32(wp >> 10); bb_print(" Ko utilises");
        bb_print("\n\r     dump : desarme, gaz bas, stick droit bas-gauche + SA 2 s | effacement : stick droit bas-droite + SD 5 s\r\n");
    }
}

/* Renvoie 1 (dump) ou 2 (effacement) UNE fois quand la combinaison est tenue
 * assez longtemps ; 0 sinon. Voir l'en-tête du fichier pour les conditions. */
static uint8_t svc_event(uint32_t now)
{
    bool sa = rc_ch[ACAL_TRIG_CH_SA] > ACAL_TRIG_HIGH;
    bool sd = rc_ch[ACAL_TRIG_CH_SD] > ACAL_TRIG_HIGH;
    rc_corner_t corner = rc_right_stick_corner();
    bool stick_dump  = (corner == RC_CORNER_BOTTOM_LEFT);
    bool stick_erase = (corner == RC_CORNER_BOTTOM_RIGHT);
    bool ok = rc_is_valid() && rc_failsafe.state == FAILSAFE_OK &&
              rc_axes.throttle < BB_SVC_THROTTLE_MAX &&
              !Security_IsArmed() && !EscCal_InProgress() && !AccelCal_InProgress();

    if (!sa && !sd) svc_rearmed = true;
    uint8_t which = !ok                         ? 0U :
                    (sa && !sd && stick_dump)   ? 1U :
                    (sd && !sa && stick_erase)  ? 2U : 0U;
    if (which == 0U) { svc_holding = 0U; return 0U; }
    if (which != svc_holding) { svc_holding = which; svc_since = now; }
    uint32_t hold = (which == 1U) ? BB_DUMP_HOLD_MS : BB_ERASE_HOLD_MS;
    if (svc_rearmed && (now - svc_since) >= hold) {
        svc_rearmed = false;
        return which;
    }
    return 0U;
}

/* Ouvre la session : programme l'en-tête à wp (puce libre, zone effacée). */
static void write_header(void)
{
    bb_header_t h;
    memset(page, 0, sizeof(page));
    memset(&h, 0, sizeof(h));
    memcpy(h.magic, "LGBB", 4);
    h.version              = BB_FORMAT_VERSION;
    h.header_size          = BB_HEADER_SIZE;
    h.frame_size           = (uint16_t)BB_FRAME_SIZE;
    h.loop_hz              = ICM42688_ODR_HZ;
    h.gyro_lsb_per_dps_x10 = 164U;
    h.acc_lsb_per_g        = 2048U;
    h.motor_max            = ESC_CMD_MAX;
    h.rc_scale             = (uint16_t)BB_RC_SCALE;
    h.gyro_lpf_hz          = (uint16_t)GYRO_LPF_HZ;
    h.gyro_dlpf_hz         = (uint16_t)GYRO_DLPF_HZ;
    h.boot_session         = boot_session;
    h.start_ms             = get_ms();
    strncpy(h.build, __DATE__ " " __TIME__, sizeof(h.build) - 1U);
    memcpy(page, &h, sizeof(h));
    W25Q_PageProgram(wp, page, W25Q_PAGE_SIZE);
    session_start_addr = wp;
    wp += BB_HEADER_SIZE;
}

/* Une action flash au plus par appel (la puce ne fait qu'une chose à la fois) :
 * effacement d'avance si la marge manque, sinon programmation d'une page.
 * flush = programmer aussi une page incomplète (fermeture de session). */
static void drain(bool flush)
{
    if (W25Q_IsBusy()) return;

    if (erased_end < capacity && (erased_end - wp) < BB_ERASE_AHEAD * W25Q_SECTOR_SIZE) {
        W25Q_SectorErase(erased_end);
        erased_end += W25Q_SECTOR_SIZE;
        return;
    }

    uint32_t h = head;
    __DMB();                    /* lire head AVANT les données qu'il couvre */
    uint32_t avail = h - tail;
    if (avail == 0U) return;
    uint32_t n = (avail >= W25Q_PAGE_SIZE) ? W25Q_PAGE_SIZE : avail;
    if (n < W25Q_PAGE_SIZE && !flush) return;

    if (wp + W25Q_PAGE_SIZE > capacity) {          /* plus de place */
        recording = false;
        full      = true;
        tail      = h;                             /* on abandonne le reste */
        if (debug_warn) bb_print("\n\rBB : FLASH PLEINE, enregistrement arrete (bb dump puis bb erase)");
        return;
    }

    uint32_t t   = tail;
    uint32_t idx = t & BB_RING_MASK;
    uint32_t first = BB_RING_SIZE - idx;
    if (first >= n) {
        memcpy(page, &ring[idx], n);
    } else {
        memcpy(page, &ring[idx], first);
        memcpy(page + first, &ring[0], n - first);
    }
    W25Q_PageProgram(wp, page, (uint16_t)n);
    tail = t + n;
    wp  += W25Q_PAGE_SIZE;      /* page partielle (fermeture) : le reste reste à 0xFF */
}

void Blackbox_Process(void)
{
    bool armed = session_wanted();   /* « armé » au sens blackbox : armé OU calibration ESC */
    uint32_t now = get_ms();

    switch (state) {
    case BB_OFF:
        break;

    case BB_IDLE: {
        if (armed && !full) { state = BB_START; break; }
        uint8_t ev = svc_event(now);
        if (ev == 1U) bb_dump();
        if (ev == 2U) bb_erase_all();
        break;
    }

    case BB_START:
        if (!armed) { state = BB_IDLE; break; }
        if (W25Q_IsBusy()) break;
        if (wp + 2U * W25Q_PAGE_SIZE > capacity) {
            full = true; state = BB_IDLE;
            if (debug_warn) bb_print("\n\rBB : flash pleine, pas d'enregistrement");
            break;
        }
        if (erased_end < capacity && (erased_end - wp) < BB_ERASE_AHEAD * W25Q_SECTOR_SIZE) {
            W25Q_SectorErase(erased_end);
            erased_end += W25Q_SECTOR_SIZE;
            break;
        }
        write_header();
        head = 0; tail = 0; bb_dropped = 0; seq = 0;   /* l'ISR ne produit pas encore */
        recording = true;                              /* en dernier */
        state = BB_REC;
        if (debug_warn) {
            bb_print("\n\rBB : session "); bb_print_u32(boot_session);
            bb_print(" ouverte a "); bb_print_u32(session_start_addr >> 10); bb_print(" Ko\r\n");
        }
        break;

    case BB_REC:
        if (!armed || !recording) {
            /* Fin de session. L'ISR, plus prioritaire, ne peut pas être « en
             * cours » ici : si elle avait commencé une trame, elle l'a finie
             * avant de nous rendre la main. Après cette ligne, head est figé. */
            recording = false;
            state = BB_STOP;
            break;
        }
        drain(false);
        break;

    case BB_STOP:
        if (head != tail) { drain(true); break; }
        if (W25Q_IsBusy()) break;
        if (debug_warn) {
            bb_print("\n\rBB : session "); bb_print_u32(boot_session);
            bb_print(" fermee, "); bb_print_u32((wp - session_start_addr) >> 10);
            bb_print(" Ko, trames perdues : "); bb_print_u32(bb_dropped);
        }
        boot_session++;
        state = BB_IDLE;
        if (debug_warn) bb_print_info();
        break;

    case BB_ERASING:
        if (W25Q_IsBusy()) {
            if (((now / 250U) & 1U) != 0U) B_LED_On(); else B_LED_Off();   /* LED bleue 2 Hz */
            if ((now - erase_last_print) >= 5000U) {
                erase_last_print = now;
                bb_print("\n\rBB : effacement en cours, "); bb_print_u32((now - erase_t0) / 1000U); bb_print(" s");
            }
            break;
        }
        wp = 0; erased_end = capacity; full = false;
        B_LED_Off();
        state = BB_IDLE;
        bb_print("\n\rBB : flash effacee en "); bb_print_u32((now - erase_t0) / 1000U); bb_print(" s\r\n");
        break;
    }
}

/* ── Info, dump, effacement ───────────────────────────────────────────── */

static const char *bb_state_name(void)
{
    switch (state) {
    case BB_OFF:     return "absente";
    case BB_IDLE:    return "au repos";
    case BB_START:   return "ouverture";
    case BB_REC:     return "ENREGISTREMENT";
    case BB_STOP:    return "fermeture";
    case BB_ERASING: return "effacement";
    }
    return "?";
}

static void bb_print_info(void)
{
    bb_print("\n\rBB : etat "); bb_print(bb_state_name());
    if (state == BB_OFF) return;
    bb_print(", "); bb_print_u32(wp >> 10); bb_print(" / "); bb_print_u32(capacity >> 10);
    bb_print(" Ko utilises, reste ~");
    uint32_t bytes_per_s = BB_FRAME_SIZE * ICM42688_ODR_HZ;
    bb_print_u32((capacity - wp) / bytes_per_s); bb_print(" s d'enregistrement");
    bb_print(", trames perdues (derniere session) : "); bb_print_u32(bb_dropped); bb_print("\r\n");
}

/* CRC32 (zip / Ethernet, polynôme réfléchi 0xEDB88320), incrémental : même
 * algorithme que flash_storage.c, et que zlib.crc32() côté Python. */
static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n)
{
    crc = ~crc;
    while (n--) {
        crc ^= *p++;
        for (uint8_t k = 0; k < 8U; k++) crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1UL)));
    }
    return ~crc;
}

/* Envoie [0, wp) en binaire sur l'UART5 (format en tête de fichier).
 * BLOQUANT : ~40 µs par octet en hexa à 921600 bauds (455 Ko ≈ 18 s, 16 Mo ≈ 11 min).
 * Pendant ce temps la boucle principale ne tourne plus (radio, sécurité,
 * prints) ; la fast loop continue (IRQ) et envoie l'arrêt aux ESC. Le drone ne
 * peut pas s'armer pendant le dump puisque Security_Process ne tourne pas.
 * LEDs rouge + bleue allumées pendant l'envoi. */
static void bb_dump(void)
{
    if (state == BB_OFF)                     { bb_print("\n\rBB : pas de flash"); return; }
    if (state != BB_IDLE)                    { bb_print("\n\rBB : occupee ("); bb_print(bb_state_name()); bb_print(")"); return; }
    if (Security_IsArmed() || EscCal_InProgress()) { bb_print("\n\rBB : dump refuse (arme ou calibration ESC)"); return; }
    if (!W25Q_WaitIdle(500U))                { bb_print("\n\rBB : flash occupee"); return; }

    bb_print_info();
    R_LED_On(); B_LED_On();
    bb_print("\r\nBBDUMP "); bb_print_u32(wp); bb_print(" HEX\r\n");
    static const char hex[] = "0123456789ABCDEF";
    char     line[6 + 2 + 16U * 3U + 2];   /* "AAAAAA: " + 16 × "XX " + CR LF */
    uint32_t crc = 0;
    for (uint32_t a = 0; a < wp; a += W25Q_PAGE_SIZE) {
        uint32_t n = (wp - a >= W25Q_PAGE_SIZE) ? W25Q_PAGE_SIZE : (wp - a);
        W25Q_Read(a, page, n);
        crc = crc32_update(crc, page, n);
        for (uint32_t o = 0; o < n; o += 16U) {
            uint32_t addr = a + o;
            uint32_t cnt  = (n - o >= 16U) ? 16U : (n - o);
            uint8_t  k    = 0;
            for (int d = 5; d >= 0; d--) line[k++] = hex[(addr >> (4 * d)) & 0xFU];
            line[k++] = ':';
            for (uint32_t b = 0; b < cnt; b++) {
                line[k++] = ' ';
                line[k++] = hex[page[o + b] >> 4];
                line[k++] = hex[page[o + b] & 0xFU];
            }
            line[k++] = '\r';
            line[k++] = '\n';
            print_to_console(line, k);
        }
    }
    bb_print("BBEND "); bb_print_hex32(crc); bb_print("\r\n");
    R_LED_Off(); B_LED_Off();
}

/* Lance l'effacement complet (~40 s typ., 200 s max), non bloquant : suivi
 * dans l'état BB_ERASING, LED bleue clignotante pendant l'effacement. */
static void bb_erase_all(void)
{
    if (state == BB_OFF)  { bb_print("\n\rBB : pas de flash"); return; }
    if (state != BB_IDLE || Security_IsArmed()) { bb_print("\n\rBB : effacement refuse (arme ou occupee)"); return; }
    if (!W25Q_WaitIdle(500U)) { bb_print("\n\rBB : flash occupee"); return; }
    W25Q_ChipErase();
    erase_t0 = erase_last_print = get_ms();
    state = BB_ERASING;
    bb_print("\n\rBB : effacement complet lance (~40 s, jusqu'a 200 s)");
}
