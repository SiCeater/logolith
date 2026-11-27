/**
 * security.c
 * Armement / désarmement et réaction à la perte du lien radio.
 *
 * ── Switch d'armement : SF (CH10) ─────────────────────────────────────────
 * SF est un poussoir VERROUILLABLE : il reste dans sa position, c'est donc un
 * vrai interrupteur. SA (CH5) ne convient pas : c'est un poussoir à rappel
 * (relâché = désarmé), et il sert déjà au déclencheur SA+SD de la calibration
 * accel (appuyer SA+SD aurait armé le drone).
 *
 * ── Règles ────────────────────────────────────────────────────────────────
 * 1. On n'arme que sur un FRONT MONTANT de SF (bas → haut), jamais sur un
 *    niveau. Conséquences, toutes voulues :
 *      - SF déjà levé au boot             → pas d'armement tant qu'il n'a pas
 *                                           été baissé une fois ;
 *      - retour du lien après un failsafe → idem (sinon le drone se réarmerait
 *                                           tout seul si SF était resté levé) ;
 *      - armement refusé (gaz pas en bas…) → il faut baisser puis relever SF
 *        une fois le problème corrigé (pas d'armement "surprise" plus tard,
 *        par exemple au moment où la calibration accel se termine).
 * 2. Conditions à remplir au moment du front montant, sinon refus (message) :
 *      - lien radio OK (pas de failsafe, LQ ≥ 50 % → FAILSAFE_OK) ;
 *      - gaz en bas (< ARM_THROTTLE_MAX) ;
 *      - pas de calibration accel en cours ;
 *      - une calibration accel valide est chargée (sans elle l'horizon du
 *        futur mode ANGLE serait faux) ;
 *      - la calibration gyro du boot a réussi (sinon ~10 °/s de biais brut :
 *        le drone tournerait en permanence sur lui-même) ;
 *      - le gyro est au repos : |gyro_pi| < ARM_GYRO_REST_MAX_DPS sur chaque
 *        axe. Le drone est posé quand on arme, il doit donc lire ~0. Ce test
 *        attrape ce que la calibration du boot ne peut pas voir : une rotation
 *        LENTE et RÉGULIÈRE pendant la calibration (drone porté en douceur)
 *        passe le test d'immobilité (crête-crête et dérive faibles) mais est
 *        apprise comme un biais. Résidu normal après calibration ≈ 0,2 °/s,
 *        bruit ≈ 0,1 °/s RMS avant filtrage : 3 °/s laisse une large marge
 *        tout en attrapant une calibration ratée (~10 °/s) ;
 *      - batterie pas en état CRITIQUE (< 3,30 V/élément, ou BAT_CELLS
 *        incohérent avec la batterie branchée, battery.c) et pas
 *        en cours de détection (500 ms après le branchement). Batterie
 *        absente (USB seul, banc) : pas de refus, les ESC ne sont de toute
 *        façon pas alimentés.
 * 3. Désarmement immédiat si SF est baissé ou si le lien est perdu
 *    (FAILSAFE_ACTIVE, ~100 ms sans trame valide).
 *
 * Réciproquement, accel_calib refuse de démarrer une calibration si le drone
 * est armé (Security_IsArmed()).
 *
 * /!\ Aucun moteur ne dépend encore de Security_IsArmed() : la fast loop / PID
 * et le mixeur devront couper les sorties ESC (impulsion d'arrêt) dès qu'il
 * repasse à false.
 *
 * Tout est non bloquant (appelé depuis la slow loop ~500 Hz). Les LEDs ne sont
 * pas utilisées ici : accel_calib s'en sert pendant une calibration.
 */
#include "security.h"
#include "global.h"
#include "debug.h"
#include "remote_driver.h"
#include "accel_calib.h"
#include "esc_calib.h"
#include "icm42688_driver.h"
#include "gyro_filter.h"
#include "battery.h"
#include <string.h>

#define ARM_SWITCH_CH       9U      /* index 9 = CH10 = SF (poussoir verrouillable) */
#define ARM_SWITCH_HIGH     CRSF_CHANNEL_VALUE_MID   /* repos 191, actif ≈ 1792 */
#define ARM_THROTTLE_MAX    0.05f   /* gaz < 5 % obligatoires pour armer */
#define ARM_GYRO_REST_MAX_DPS   3.0f    /* gyro au repos exigé pour armer, par axe */
#define ARM_DEG2RAD             0.01745329252f

static bool armed     = false;
static bool sw_prev   = true;   /* true au boot : SF levé au démarrage n'arme pas (règle 1) */
static bool link_prev = true;   /* état du lien au tour précédent (messages perte / retour) */

static void sec_print(const char *s)
{
    if (debug_warn) print_to_console((char *)s, (uint16_t)strlen(s));
}

static void disarm(const char *why)
{
    if (!armed) return;
    armed = false;
    sec_print("\n\rARM : DESARME (");
    sec_print(why);
    sec_print(")");
}

/* Raison du refus d'armement, ou NULL si toutes les conditions sont remplies. */
static const char *arm_refusal(void)
{
    if (rc_failsafe.state != FAILSAFE_OK)  return "lien radio faible";
    if (rc_axes.throttle >= ARM_THROTTLE_MAX) return "gaz pas en bas";
    if (AccelCal_InProgress())             return "calibration accel en cours";
    if (EscCal_InProgress())               return "calibration ESC en cours";
    if (!AccelCal_IsValid())               return "pas de calibration accel";
    if (!ICM42688_GyroCalOk())             return "calibration gyro du boot ratee, redemarrer drone pose";
    /* gyro_pi est produit par la fast loop (ISR) : chaque float est lu
     * atomiquement, et un test de seuil axe par axe n'a pas besoin que les
     * 3 axes viennent du même échantillon. */
    for (uint8_t a = 0; a < 3U; a++) {
        float r = gyro_pi[a];
        if (r < 0.0f) r = -r;
        if (r > ARM_GYRO_REST_MAX_DPS * ARM_DEG2RAD) return "gyro non nul au repos (drone qui bouge ou biais mal calibre)";
    }
    if (Battery_GetState() == BAT_CRITICAL)  return "batterie critique ou BAT_CELLS incoherent";
    if (Battery_GetState() == BAT_DETECTING) return "batterie en cours de detection, reessayer";
    return NULL;
}

void Security_Process(void)
{
    /* ── Lien radio ── */
    bool link_ok = (rc_failsafe.state != FAILSAFE_ACTIVE);
    if (link_ok != link_prev) {
        sec_print(link_ok ? "\n\rRC : lien radio retabli" : "\n\rRC : LIEN RADIO PERDU (failsafe)");
        link_prev = link_ok;
    }
    if (!link_ok) {
        disarm("failsafe");
        /* rc_ch est figé sur ses dernières valeurs pendant le failsafe : on
         * force sw_prev à "levé" pour qu'au retour du lien, SF doive être vu
         * BAS avant qu'un front montant puisse réarmer (règle 1). */
        sw_prev = true;
        return;
    }

    /* ── Switch d'armement ── */
    bool sw     = (rc_ch[ARM_SWITCH_CH] > ARM_SWITCH_HIGH);
    bool rising = sw && !sw_prev;
    sw_prev = sw;

    if (!sw) { disarm("switch"); return; }

    if (rising && !armed) {
        const char *why = arm_refusal();
        if (why != NULL) {
            sec_print("\n\rARM : refuse (");
            sec_print(why);
            sec_print("), baisser puis relever SF");
        } else {
            armed = true;
            sec_print("\n\rARM : ARME");
        }
    }
}

bool Security_IsArmed(void)
{
    return armed;
}
