/**
 * buzzer.c
 * Buzzer de la LithCore : PC13 → transistor de la carte → module HW-508 v0.2
 * alimenté en 5 V, équipé d'un TMB12A05 : buzzer électromagnétique ACTIF
 * (oscillateur intégré, ~2,3 kHz, ~30 mA sous 5 V). Il suffit de
 * l'alimenter pour qu'il sonne : du tout-ou-rien à l'échelle de la ms suffit.
 * Tant mieux, car PC13 n'a pas de sortie timer (un buzzer passif, qui demande
 * un signal carré de quelques kHz, ne pourrait pas être piloté proprement).
 * PC13 est une broche « faible » du domaine sauvegarde (3 mA, 2 MHz max) :
 * d'où le transistor.
 *
 * ── Polarité (BUZZER_ACTIVE_HIGH, buzzer.h) ──────────────────────────────
 * Ces modules 3 broches (VCC, I/O, GND) ont souvent leur propre transistor
 * PNP côté 5 V, commandé à l'état BAS. Selon la façon dont le module est
 * raccordé au transistor de la LithCore, le son correspond à PC13 haut ou
 * bas : à vérifier au premier essai (bip au branchement de la batterie).
 * /!\ Ne pas relier l'I/O d'un module à PNP sur 5 V directement à une broche
 * 3,3 V : l'état haut (3,3 V) laisse V_BE ≈ −1,7 V, le PNP reste passant et
 * le buzzer sonne en permanence.
 *
 * ── Motifs ───────────────────────────────────────────────────────────────
 * Un motif = une suite de durées alternées son / silence (ms), rejouée en
 * boucle. Chaque demandeur (batterie, plus tard perte de lien, recherche du
 * drone, confirmation d'armement…) mémorise le motif qu'il veut ; on joue
 * celui de plus haute priorité (valeur d'enum la plus grande). Changer de
 * motif le redémarre depuis le début, pour qu'il soit reconnaissable.
 *
 * Non bloquant : Buzzer_Process() est appelé depuis la slow loop (~500 Hz),
 * résolution 2 ms, largement suffisante pour l'oreille.
 */
#include "buzzer.h"
#include "main.h"       /* LL GPIO, labels CubeMX BUZZER_* */
#include "global.h"     /* get_ms */

/* Durées alternées son, silence, son, silence… (ms), 0 = fin de motif */
#define BUZ_STEPS_MAX   6U
typedef struct { uint16_t step_ms[BUZ_STEPS_MAX]; } buz_seq_t;

static const buz_seq_t seqs[BUZ_PATTERN_COUNT] = {
    [BUZ_OFF]      = { { 0 } },
    [BUZ_BAT_WARN] = { { 80, 120, 80, 1720, 0 } },   /* bip-bip … période 2 s */
    [BUZ_BAT_CRIT] = { { 200, 200, 0 } },            /* bips continus 2,5 Hz */
};

static buzzer_pattern_t req[BUZ_SRC_COUNT];
static buzzer_pattern_t playing = BUZ_OFF;
static uint32_t beep_t0, beep_len;     /* bip unique en cours (beep_len = 0 : aucun) */
static uint8_t  step;
static uint32_t step_t0;

static void pin(bool on)
{
    if (on == (BUZZER_ACTIVE_HIGH != 0)) LL_GPIO_SetOutputPin(BUZZER_GPIO_Port, BUZZER_Pin);
    else                                 LL_GPIO_ResetOutputPin(BUZZER_GPIO_Port, BUZZER_Pin);
}

void Buzzer_Init(void)
{
    pin(false);
}

void Buzzer_Request(buzzer_src_t src, buzzer_pattern_t p)
{
    if (src < BUZ_SRC_COUNT && p < BUZ_PATTERN_COUNT) req[src] = p;
}

void Buzzer_Beep(uint16_t ms)
{
    beep_t0  = get_ms();
    beep_len = ms;
}

void Buzzer_Process(void)
{
    buzzer_pattern_t want = BUZ_OFF;
    for (uint8_t s = 0; s < (uint8_t)BUZ_SRC_COUNT; s++) {
        if (req[s] > want) want = req[s];
    }

    uint32_t now = get_ms();
    if (want != playing) {              /* nouveau motif : depuis le début */
        playing = want;
        step    = 0;
        step_t0 = now;
    }
    if (beep_len) {                     /* bip unique : prioritaire */
        if ((now - beep_t0) < beep_len) { pin(true); return; }
        beep_len = 0;
    }
    if (playing == BUZ_OFF) { pin(false); return; }

    const uint16_t *d = seqs[playing].step_ms;
    while ((now - step_t0) >= d[step]) {
        step_t0 += d[step];
        step++;
        if (step >= BUZ_STEPS_MAX || d[step] == 0U) step = 0;
    }
    pin((step & 1U) == 0U);             /* pas pairs = son, impairs = silence */
}
