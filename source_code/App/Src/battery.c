/**
 * battery.c
 * Tension batterie : mesure, détection du nombre d'éléments, alarmes.
 *
 * ── Chaîne de mesure ─────────────────────────────────────────────────────
 *
 *   VBAT ──[100 kΩ]──┬──[10 kΩ]── GND
 *                    └── PC5 (ADC1_IN15)        V_pin = VBAT / 11
 *
 *   rapport            k = (100 + 10) / 10 = 11
 *   pleine échelle     3,3 V × 11 = 36,3 V   (8S plein = 33,6 V : OK)
 *   6S plein           25,2 V → 2,29 V sur la broche (69 % de l'échelle)
 *   résolution         3,3 / 4096 × 11 = 8,9 mV par LSB
 *   courant du pont    25,2 V / 110 kΩ = 0,23 mA (négligeable)
 *
 * ── Impédance de source et temps d'échantillonnage ───────────────────────
 * L'ADC charge un condensateur interne (C_ADC = 4 pF, R_ADC ≤ 6 kΩ) pendant
 * le temps d'échantillonnage. La source vue par l'ADC est 100 k ∥ 10 k =
 * 9,1 kΩ. Formule de la datasheet (eq. 1, erreur < 1/4 LSB) :
 *   R_AIN max = (k − 0,5) / (f_ADC · C_ADC · ln(2^(N+2))) − R_ADC
 * avec f_ADC = PCLK2 / 4 = 21 MHz, N = 12 bits :
 *   k = 480 cycles (config CubeMX) → R_AIN max ≈ 580 kΩ   ≫ 9,1 kΩ
 *   (même 15 cycles suffiraient : ~12 kΩ). 480 cycles ne coûtent rien ici :
 *   une conversion dure (480 + 12) / 21 MHz = 23 µs et on ne l'attend pas.
 *
 * ── Correction de VDDA par VREFINT ───────────────────────────────────────
 * Sur le boîtier LQFP64, VREF+ est relié à VDDA : la mesure est
 * proportionnelle à VDDA, qui vient du régulateur 3,3 V (± 1 à 3 % selon le
 * régulateur et la charge). On mesure donc aussi la référence interne
 * VREFINT (≈ 1,21 V, canal 17, ADC1 seulement), dont la valeur brute a été
 * mesurée en usine sous VDDA = 3,3 V à 30 °C (VREFIN_CAL, 0x1FFF7A2A,
 * datasheet STM32F405 tableau 73) :
 *   VDDA = 3,3 V × VREFIN_CAL / vrefint_brut
 *   VBAT = vbat_brut / 4095 × VDDA × 11 × trim
 * Dérive de VREFINT : 30 à 50 ppm/°C, négligeable. Temps d'échantillonnage
 * minimal pour VREFINT : 10 µs (on a 23 µs). Si la valeur d'usine semble
 * absurde, on garde VDDA = 3,3 V nominal.
 *
 * ── Erreurs restantes (pourquoi BAT_SCALE_TRIM) ──────────────────────────
 *   - résistances à 1 % : erreur sur le rapport jusqu'à ± 1,8 % (± 0,45 V
 *     sur un 6S plein) ;
 *   - courant de fuite de l'entrée (≤ 1 µA max garanti, typiquement ≪) ×
 *     9,1 kΩ = 9 mV sur la broche au pire, soit 0,1 V sur la batterie.
 * Une comparaison au multimètre (trim = V_multimètre / V_affichée) supprime
 * l'erreur de rapport, qui est la plus grosse.
 *
 * ── Séquencement (non bloquant) ──────────────────────────────────────────
 * À chaque appel de Battery_Process (slow loop ~500 Hz) : on lit le résultat
 * de la conversion lancée à l'appel précédent, on bascule de canal
 * (VBAT ↔ VREFINT) et on lance la suivante. Chaque canal est donc échantillonné
 * à ~250 Hz. Pas d'IRQ ni de DMA : rien à partager avec une ISR.
 * Le temps entre deux échantillons d'un canal est mesuré (somme des dt réels),
 * les filtres restent justes si la boucle principale prend du retard (prints).
 *
 * ── Filtrage ─────────────────────────────────────────────────────────────
 * Il n'y a PAS de condensateur sur PC5 (LithCore actuelle) : l'ADC
 * échantillonne 23 µs de la tension batterie, qui porte l'ondulation de
 * découpage des ESC (dizaines de kHz) et les pointes de courant. Échantillonnée
 * à 250 Hz, elle se replie en bruit large bande, que seuls les filtres
 * logiciels ci-dessous atténuent. Pour la prochaine carte : un condensateur
 * entre PC5 et la masse fait du pont un filtre anti-repliement RC, avec
 * R = 100 k ∥ 10 k = 9,1 kΩ :
 *   100 nF → fc = 1 / (2π · 9,1 kΩ · 100 nF) ≈ 175 Hz
 *   1 µF   → fc ≈ 17 Hz   (recommandé : coupe tout le découpage, et reste
 *            assez rapide pour le creux de tension sous charge)
 * Il sert aussi de réservoir pour le condensateur d'échantillonnage de l'ADC
 * (4 pF ≪ 1 µF) et protège l'entrée des pointes. Deux PT1 :
 *   - rapide, BAT_LPF_FAST_HZ = 10 Hz (τ = 16 ms) : suit le creux de tension
 *     sous charge (résistance interne de la batterie) ; enregistré dans la
 *     blackbox, servira à la compensation de tension du mixeur (ArduPilot
 *     filtre la sienne bien plus bas, ~0,5 Hz : on choisira à ce moment-là) ;
 *   - lent, BAT_LPF_SLOW_HZ = 0,5 Hz (τ = 0,32 s) : alarmes et affichage. Un
 *     coup de gaz de quelques dixièmes de seconde ne déclenche rien.
 * PT1 à dt variable : k = 1 − exp(−2π·fc·dt) (pôle apparié, comme filter.c).
 *
 * ── Présence et nombre d'éléments ────────────────────────────────────────
 * Le nombre d'éléments est FIXÉ en dur (BAT_CELLS, battery.h), affiché au
 * boot. Pas de détection automatique : elle est ambiguë pour une batterie
 * entamée (un 6S à 3,55 V/élément = 21,3 V se lit comme un 5S à 4,26 V).
 * Sur USB seul, le pont est à 0 V : batterie absente si VBAT < 4 V. Au
 * branchement (au boot ou plus tard, ex. au banc en calibration ESC), on
 * attend BAT_SETTLE_MS de tension stable, puis on vérifie la cohérence :
 * tension par élément hors de [3,00 ; 4,35] V → message « BAT_CELLS
 * incohérent ? » et état CRITIQUE (armement refusé, bips rapides) VERROUILLÉ
 * jusqu'au débranchement. Exemples : 6S branché avec BAT_CELLS = 4 →
 * 6,3 V/élément : sans ce verrou, les alarmes ne se déclencheraient qu'à
 * ~2,2 V par vrai élément (batterie détruite) ; 4S branché avec BAT_CELLS = 6
 * → 2,8 V/élément.
 * Les filtres sont recalés sur la tension mesurée au branchement : sans ça,
 * le filtre lent partirait de 0 V et passerait par « critique ».
 * Batterie débranchée (VBAT < 4 V pendant BAT_SETTLE_MS) → retour à BAT_NONE.
 *
 * ── Alarmes ──────────────────────────────────────────────────────────────
 * Sur la tension LENTE par élément, seuils LiPo :
 *   < 3,50 V → BAT_WARNING  : 2 bips courts toutes les 2 s
 *   < 3,30 V → BAT_CRITICAL : bips rapides continus, armement refusé
 * Une condition doit tenir BAT_ALARM_DELAY_MS = 2 s en continu pour changer
 * d'état (sauf au branchement : batterie au repos, état fixé d'emblée). Dégradation possible à tout moment ; amélioration seulement
 * DÉSARMÉ et au-dessus du seuil + 0,10 V (hystérésis) : pas d'alarme qui
 * clignote en vol au gré des gaz. Une fois posé, la tension remonte (le
 * creux dû à la résistance interne disparaît) et l'état est réévalué.
 * Avec une batterie absente, aucune alarme et aucun refus d'armement (banc
 * sur USB, ESC non alimentés).
 */
#include "battery.h"
#include "buzzer.h"
#include "security.h"
#include "global.h"
#include "debug.h"
#include "main.h"       /* LL ADC */

_Static_assert(BAT_CELLS >= 1U && BAT_CELLS <= 8U, "BAT_CELLS : 1 a 8 (pleine echelle 36,3 V)");
#include <math.h>
#include <string.h>

#define BAT_ADC             ADC1
#define BAT_CH_VBAT         LL_ADC_CHANNEL_15
#define BAT_CH_VREF         LL_ADC_CHANNEL_VREFINT
#define BAT_ADC_FULL        4095.0f
#define BAT_VREF_CAL_VDDA   3.3f        /* VDDA lors de la mesure d'usine */
#define BAT_VDDA_NOMINAL    3.3f
#define BAT_DIV_RATIO       ((BAT_DIV_R_TOP_OHM + BAT_DIV_R_BOT_OHM) / BAT_DIV_R_BOT_OHM)
#define BAT_TWO_PI          6.28318531f
#define BAT_DEBUG_PERIOD_MS 1000U

/* VREFIN_CAL attendu ≈ 1,21 / 3,3 × 4095 ≈ 1500 (VREFINT de 1,18 à 1,24 V) */
#define BAT_VREF_CAL_MIN    1400U
#define BAT_VREF_CAL_MAX    1600U

enum { CH_VBAT = 0, CH_VREF = 1 };

/* ── État publié (producteur unique : Battery_Process) ── */
static volatile uint16_t pub_mv;
static volatile uint8_t  pub_state = BAT_NONE;

/* ── État interne (boucle principale uniquement) ── */
static uint8_t  cur_ch;                 /* canal en cours de conversion */
static bool     conv_running;
static float    ch_dt[2];               /* temps écoulé depuis le dernier échantillon du canal */
static uint16_t vref_cal;               /* 0 si valeur d'usine absurde */
static float    vref_f;                 /* VREFINT brut filtré */
static bool     vref_init;
static float    vdda = BAT_VDDA_NOMINAL;
static float    v_fast, v_slow;
static uint16_t vbat_raw_last;          /* dernier brut ADC du pont (debug) */
static bool     v_init;
static bool     cells_bad;              /* BAT_CELLS incohérent avec la batterie branchée */
static uint32_t present_since, absent_since;
static bool     present_raw;            /* tension au-dessus de BAT_PRESENT_MIN_V */
static uint32_t cond_since;             /* début de la condition d'alarme en cours */
static bat_state_t cond_target;         /* état visé par cette condition */
static uint32_t dbg_last;

static void bat_print(const char *s)
{
    print_to_console((char *)s, (uint16_t)strlen(s));
}

/* Écrit v (≥ 0) avec dec décimales ; renvoie le nombre de caractères. */
static uint8_t fmt_fixed(char *p, float v, uint8_t dec)
{
    uint32_t scale = 1U;
    for (uint8_t i = 0; i < dec; i++) scale *= 10U;
    if (v < 0.0f) v = 0.0f;
    uint32_t x = (uint32_t)(v * (float)scale + 0.5f);
    uint32_t ip = x / scale, fp = x % scale;
    char tmp[10];
    uint8_t n = 0, k = 0;
    do { tmp[n++] = (char)('0' + ip % 10U); ip /= 10U; } while (ip && n < sizeof(tmp));
    while (n) p[k++] = tmp[--n];
    if (dec) {
        p[k++] = '.';
        for (uint32_t d = scale / 10U; d; d /= 10U) { p[k++] = (char)('0' + (fp / d) % 10U); }
    }
    return k;
}

static uint8_t put(char *p, const char *s)
{
    uint8_t k = 0;
    while (s[k]) { p[k] = s[k]; k++; }
    return k;
}

static float pt1_k(float fc, float dt)
{
    return 1.0f - expf(-BAT_TWO_PI * fc * dt);
}

static const char *state_name(bat_state_t s)
{
    switch (s) {
    case BAT_NONE:      return "absente";
    case BAT_DETECTING: return "detection";
    case BAT_OK:        return "OK";
    case BAT_WARNING:   return "BASSE";
    default:            return "CRITIQUE";
    }
}

static void set_state(bat_state_t s)
{
    if (s == (bat_state_t)pub_state) return;
    pub_state = (uint8_t)s;
    switch (s) {
    case BAT_WARNING:  Buzzer_Request(BUZ_SRC_BATTERY, BUZ_BAT_WARN); break;
    case BAT_CRITICAL: Buzzer_Request(BUZ_SRC_BATTERY, BUZ_BAT_CRIT); break;
    default:           Buzzer_Request(BUZ_SRC_BATTERY, BUZ_OFF);      break;
    }
    if (debug_warn && s >= BAT_WARNING) {
        char line[64];
        uint8_t k = put(line, "\r\nBAT : ");
        k += put(&line[k], state_name(s));
        k += put(&line[k], " (");
        k += fmt_fixed(&line[k], Battery_GetCellVoltage(), 2);
        k += put(&line[k], " V/elem)\r\n");
        print_to_console(line, k);
    }
}

/* Batterie qui vient d'être branchée : recalage des filtres, cohérence,
 * état initial. */
static void on_plugged(void)
{
    v_slow = v_fast;
    float vc = v_fast / (float)BAT_CELLS;

    /* État initial fixé TOUT DE SUITE, sans le délai de 2 s : au branchement
     * la batterie est au repos, sa tension est fiable. Sinon une batterie déjà
     * vide passerait 2 s en « OK », assez pour armer. */
    cells_bad = (vc < BAT_CELL_SANE_MIN_V || vc > BAT_CELL_SANE_MAX_V);
    bat_state_t s0 = (cells_bad || vc < BAT_CELL_CRIT_V) ? BAT_CRITICAL :
                     (vc < BAT_CELL_WARN_V)              ? BAT_WARNING  : BAT_OK;
    pub_state   = BAT_OK;
    cond_since  = get_ms();
    cond_target = s0;

    if (debug_warn) {
        char line[96];
        uint8_t k = put(line, "\r\nBAT : ");
        k += fmt_fixed(&line[k], v_fast, 2);
        k += put(&line[k], " V, ");
        line[k++] = (char)('0' + BAT_CELLS);
        k += put(&line[k], "S, ");
        k += fmt_fixed(&line[k], vc, 2);
        k += put(&line[k], " V/elem");
        if (cells_bad) k += put(&line[k], " : BAT_CELLS INCOHERENT ? ARMEMENT BLOQUE");
        k += put(&line[k], "\r\n");
        print_to_console(line, k);
    }
    set_state(s0);              /* buzzer + message si basse / critique */
    if (s0 == BAT_OK) Buzzer_Beep(BUZ_PLUG_BEEP_MS);   /* bip de confirmation */
}

/* Alarmes : état visé d'après la tension lente par élément, avec délai et
 * hystérésis (voir l'en-tête). */
static void eval_alarm(uint32_t now)
{
    bat_state_t s  = (bat_state_t)pub_state;
    float       vc = v_slow / (float)BAT_CELLS;

    /* État que la tension justifie, avec hystérésis vers le haut */
    bat_state_t want;
    float h_warn = (s >= BAT_WARNING)  ? BAT_CELL_HYST_V : 0.0f;
    float h_crit = (s >= BAT_CRITICAL) ? BAT_CELL_HYST_V : 0.0f;
    if      (vc < BAT_CELL_CRIT_V + h_crit) want = BAT_CRITICAL;
    else if (vc < BAT_CELL_WARN_V + h_warn) want = BAT_WARNING;
    else                                    want = BAT_OK;

    if (cells_bad) want = BAT_CRITICAL;     /* verrou jusqu'au débranchement */

    /* Amélioration interdite en vol */
    if (want < s && Security_IsArmed()) want = s;

    if (want == s) { cond_target = s; cond_since = now; return; }
    if (want != cond_target) { cond_target = want; cond_since = now; return; }
    if ((now - cond_since) >= BAT_ALARM_DELAY_MS) set_state(want);
}

void Battery_Init(void)
{
    /* Valeur d'usine de VREFINT (mesurée sous 3,3 V à 30 °C) */
    uint16_t c = *VREFINT_CAL_ADDR;
    vref_cal = (c >= BAT_VREF_CAL_MIN && c <= BAT_VREF_CAL_MAX) ? c : 0U;

    /* MX_ADC1_Init configure le canal 15 (480 cycles, déclenchement logiciel,
     * conversion unique) mais n'active ni l'ADC ni le chemin VREFINT. */
    LL_ADC_SetCommonPathInternalCh(__LL_ADC_COMMON_INSTANCE(BAT_ADC), LL_ADC_PATH_INTERNAL_VREFINT);
    LL_ADC_SetChannelSamplingTime(BAT_ADC, BAT_CH_VREF, LL_ADC_SAMPLINGTIME_480CYCLES);
    LL_ADC_Enable(BAT_ADC);
    /* Stabilisation : ADC 3 µs, VREFINT 10 µs. La première conversion part au
     * premier Battery_Process, des ms plus tard (ICM42688_Init est bloquant). */

    cur_ch       = CH_VBAT;
    conv_running = false;
    pub_state    = BAT_NONE;
    pub_mv       = 0U;
    dbg_last     = get_ms();

    if (debug_init) {
        char line[80];
        uint8_t k = put(line, "\r\nBAT : ");
        line[k++] = (char)('0' + BAT_CELLS);
        k += put(&line[k], "S (BAT_CELLS), pont x");
        k += fmt_fixed(&line[k], BAT_DIV_RATIO * BAT_SCALE_TRIM, 3);
        k += put(&line[k], vref_cal ? ", VREFINT_CAL OK\r\n" : ", VREFINT_CAL absurde : VDDA = 3,3 V suppose\r\n");
        print_to_console(line, k);
    }
}

void Battery_Process(float dt_s)
{
    uint32_t now = get_ms();
    ch_dt[CH_VBAT] += dt_s;
    ch_dt[CH_VREF] += dt_s;

    /* ── 1. Résultat de la conversion précédente ── */
    if (conv_running) {
        if (!LL_ADC_IsActiveFlag_EOCS(BAT_ADC)) return;   /* impossible en 2 ms (23 µs), par sécurité */
        float raw = (float)LL_ADC_REG_ReadConversionData12(BAT_ADC);   /* efface EOC */
        conv_running = false;

        if (cur_ch == CH_VREF) {
            if (!vref_init) { vref_f = raw; vref_init = true; }
            else            vref_f += pt1_k(BAT_LPF_VREF_HZ, ch_dt[CH_VREF]) * (raw - vref_f);
            ch_dt[CH_VREF] = 0.0f;
            if (vref_cal && vref_f > 100.0f) vdda = BAT_VREF_CAL_VDDA * (float)vref_cal / vref_f;
        } else {
            vbat_raw_last = (uint16_t)raw;
            float v = raw / BAT_ADC_FULL * vdda * BAT_DIV_RATIO * BAT_SCALE_TRIM;
            float dt = ch_dt[CH_VBAT];
            ch_dt[CH_VBAT] = 0.0f;
            if (!v_init) { v_fast = v_slow = v; v_init = true; }
            else {
                v_fast += pt1_k(BAT_LPF_FAST_HZ, dt) * (v - v_fast);
                v_slow += pt1_k(BAT_LPF_SLOW_HZ, dt) * (v - v_slow);
            }

            /* ── Présence / branchement / débranchement ── */
            bool p = (v_fast >= BAT_PRESENT_MIN_V);
            if (p != present_raw) { present_raw = p; present_since = absent_since = now; }
            bat_state_t s = (bat_state_t)pub_state;
            if (!p) {
                if (s != BAT_NONE && (now - absent_since) >= BAT_SETTLE_MS) {
                    set_state(BAT_NONE);
                    if (debug_warn) bat_print("\r\nBAT : debranchee\r\n");
                }
            } else if (s == BAT_NONE) {
                pub_state = BAT_DETECTING;
            } else if (s == BAT_DETECTING) {
                if ((now - present_since) >= BAT_SETTLE_MS) on_plugged();
            } else {
                eval_alarm(now);
            }

            float mv = (pub_state >= BAT_OK) ? v_fast * 1000.0f : 0.0f;
            pub_mv = (uint16_t)(mv > 65535.0f ? 65535.0f : mv);
        }
    }

    /* ── 2. Canal suivant, conversion suivante ── */
    cur_ch = (cur_ch == CH_VBAT) ? CH_VREF : CH_VBAT;
    LL_ADC_REG_SetSequencerRanks(BAT_ADC, LL_ADC_REG_RANK_1,
                                 cur_ch == CH_VBAT ? BAT_CH_VBAT : BAT_CH_VREF);
    LL_ADC_REG_StartConversionSWStart(BAT_ADC);
    conv_running = true;
}

void Battery_Debug_Process(void)
{
    uint32_t now = get_ms();
    if ((now - dbg_last) < BAT_DEBUG_PERIOD_MS) return;
    dbg_last = now;

    char line[112];
    uint8_t k = put(line, "\r\nBAT ");
    k += fmt_fixed(&line[k], v_fast, 2);
    k += put(&line[k], " V (lent ");
    k += fmt_fixed(&line[k], v_slow, 2);
    k += put(&line[k], ") ");
    if (pub_state >= BAT_OK) {
        line[k++] = (char)('0' + BAT_CELLS);
        k += put(&line[k], "S ");
        k += fmt_fixed(&line[k], Battery_GetCellVoltage(), 2);
        k += put(&line[k], " V/elem ");
    }
    k += put(&line[k], state_name((bat_state_t)pub_state));
    k += put(&line[k], " | brut ");
    k += fmt_fixed(&line[k], (float)vbat_raw_last, 0);
    k += put(&line[k], " | VDDA ");
    k += fmt_fixed(&line[k], vdda, 3);
    k += put(&line[k], " V\r\n");   /* fin de ligne : certains prints (RC) n'en mettent pas en tête */
    print_to_console(line, k);
}

uint16_t    Battery_GetMillivolts(void) { return pub_mv; }
bat_state_t Battery_GetState(void)      { return (bat_state_t)pub_state; }
float       Battery_GetVoltage(void)    { return v_fast; }
float       Battery_GetVoltageSlow(void){ return v_slow; }
uint8_t     Battery_GetCells(void)      { return BAT_CELLS; }
bool        Battery_IsPresent(void)     { return pub_state >= BAT_OK; }

float Battery_GetCellVoltage(void)
{
    return (pub_state >= BAT_OK) ? v_slow / (float)BAT_CELLS : 0.0f;
}
