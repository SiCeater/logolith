#ifndef __BUZZER_H__
#define __BUZZER_H__

/* Buzzer sur PC13 (label CubeMX BUZZER) : module HW-508 v0.2 (buzzer actif
 * TMB12A05), alimenté en 5 V. Motifs temporels non bloquants, plusieurs
 * demandeurs possibles : c'est le motif de plus haute priorité demandé qui
 * joue. Voir buzzer.c (câblage et polarité). */

#include <stdint.h>

/* Polarité vue de PC13 : 1 = PC13 haut → son, 0 = PC13 bas → son.
 * Test : si le buzzer sonne en continu dès la mise sous tension et se tait
 * quand il devrait biper, la polarité est inversée → changer ici. */
#define BUZZER_ACTIVE_HIGH  1

#define BUZ_PLUG_BEEP_MS    150U    /* bip unique : batterie branchée, état OK */

/* Motifs, par priorité croissante (le plus grand gagne) */
typedef enum {
    BUZ_OFF = 0,
    BUZ_BAT_WARN,       /* 2 bips courts toutes les 2 s */
    BUZ_BAT_CRIT,       /* bips rapides continus (200 ms / 200 ms) */
    BUZ_PATTERN_COUNT
} buzzer_pattern_t;

/* Demandeurs (un motif mémorisé par demandeur) */
typedef enum {
    BUZ_SRC_BATTERY = 0,
    BUZ_SRC_COUNT
} buzzer_src_t;

/* Tout premier appel au boot : met PC13 au repos selon BUZZER_ACTIVE_HIGH
 * (MX_GPIO_Init le met à 0, ce qui ferait sonner un buzzer actif à l'état bas). */
void Buzzer_Init(void);

/* Le demandeur src veut entendre le motif p (BUZ_OFF pour se retirer). */
void Buzzer_Request(buzzer_src_t src, buzzer_pattern_t p);

/* Bip unique de ms millisecondes, par-dessus le motif en cours. */
void Buzzer_Beep(uint16_t ms);

/* Boucle principale (slow loop) : pilote la broche selon get_ms(). */
void Buzzer_Process(void);

#endif
