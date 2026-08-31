/* ===========================================================================
 *  AI_RC — controles de plausibilite
 *
 *  LA REGLE QUI FONDE CE MODULE — CDC ENF-301 :
 *
 *      La donnee brute N'EST JAMAIS ecrasee, bornee ni filtree.
 *      Elle est ACCOMPAGNEE d'un drapeau de qualite.
 *
 *  Sans cette regle on perd definitivement la capacite de distinguer
 *  « la voiture a fait quelque chose d'extraordinaire » de « le capteur a
 *  menti ». A 97 m/s, c'est exactement la distinction qui compte.
 *
 *  COROLLAIRE — CDC ENF-302 : les bornes sont des IMPOSSIBILITES PHYSIQUES,
 *  jamais des seuils statistiques. A 350 km/h les valeurs SONT extremes ; un
 *  seuil regle sur « inhabituel » rejetterait precisement les instants
 *  interessants.
 *
 *  Ce module ne modifie aucune valeur. Il rend des drapeaux.
 *  ========================================================================= */

#ifndef AIRC_PLAUSIBILITE_H
#define AIRC_PLAUSIBILITE_H

#include <stdint.h>
#include <stdbool.h>
#include "airc_trames.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 *  Bornes — CDC robustesse.md §4.1
 *  Toutes en unites brutes ou en unites physiques entieres.
 * ------------------------------------------------------------------------- */

/* GNSS */
#define AIRC_VITESSE_MAX_MMS        120000   /* 120 m/s = 432 km/h */
#define AIRC_SAUT_VITESSE_MAX_MMS     8000   /* 8 m/s entre deux fixes a 10 Hz
                                                (5 g pendant 0,1 s = 4,9 m/s,
                                                 marge x1,6) */
#define AIRC_SAUT_POSITION_MAX_MM    20000   /* 20 m entre deux fixes */
#define AIRC_SATELLITES_MIN              5

/* Environnement */
#define AIRC_PRESSION_MIN_PA         30000   /* 300 hPa */
#define AIRC_PRESSION_MAX_PA        110000   /* 1100 hPa */
#define AIRC_TEMPERATURE_MIN_CDEG    -4000   /* -40 C */
#define AIRC_TEMPERATURE_MAX_CDEG     8500   /* +85 C */

/* Inertiel — SEUILS D'ECRETAGE, pas de rejet */
#define AIRC_ACCEL_ECRETAGE          15500   /* 15,5 g en milli-g */
#define AIRC_GYRO_ECRETAGE         2000000   /* 2000 deg/s en milli-deg/s */

/* Magnetometre */
#define AIRC_CHAMP_SATURATION        29500   /* 29,5 G en milli-G, pleine
                                                echelle +/-30 G. A 10-15 cm des
                                                ESC la saturation est un cas
                                                NOMINAL — CDC EF-109b */

/* Temporel */
#define AIRC_GIGUE_TOLEREE_PMILLE       50   /* +/-5 % de la periode nominale */
#define AIRC_FIGE_SEUIL_DEFAUT         100   /* echantillons identiques */

/* ---------------------------------------------------------------------------
 *  Etat d'un detecteur de valeur figee
 *
 *  Un capteur vivant bruite TOUJOURS. Une valeur rigoureusement identique
 *  repetee est le signe d'un bus mort ou d'un capteur bloque.
 * ------------------------------------------------------------------------- */
typedef struct {
    int32_t  derniere_valeur;
    uint16_t compteur;
    uint16_t seuil;
    bool     amorce;
} AircDetecteurFige;

void airc_fige_init(AircDetecteurFige *d, uint16_t seuil);
bool airc_fige_maj(AircDetecteurFige *d, int32_t valeur);

/* ---------------------------------------------------------------------------
 *  Etat GNSS — necessaire aux controles de vitesse de variation
 * ------------------------------------------------------------------------- */
typedef struct {
    bool    amorce;
    int32_t derniere_lat_udeg;
    int32_t derniere_lon_udeg;
    int32_t derniere_vitesse_mms;
} AircEtatGnss;

void airc_gnss_init(AircEtatGnss *e);

/* ---------------------------------------------------------------------------
 *  Controles
 *
 *  Chacun rend un masque de drapeaux AIRC_Q_*. Aucune valeur n'est modifiee.
 * ------------------------------------------------------------------------- */

/* ⚠️ CDC ENF-303 — AUCUN controle de vitesse de variation sur les voies
 *  inertielles. Un impact reel passe de 1 g a 16 g EN UN ECHANTILLON ; un tel
 *  controle supprimerait precisement l'evenement le plus important du run.
 *  Sur ces voies, seul l'ECRETAGE se signale — et il conserve la valeur. */
uint16_t airc_verifier_accel(const int16_t *x, const int16_t *y, const int16_t *z,
                             uint8_t n, int32_t echelle_mg_par_lsb);

uint16_t airc_verifier_gyro(const int16_t *x, const int16_t *y, const int16_t *z,
                            uint8_t n, int32_t echelle_mdegs_par_lsb);

/* Magnetometre : seule la saturation est signalee. Un champ sature donne un
 * courant BORNE, pas mesure — et le PC doit le dire (CDC EF-109b). */
uint16_t airc_verifier_magneto(const int16_t *x, const int16_t *y, const int16_t *z,
                               uint8_t n, int32_t echelle_mg_par_lsb);

/* GNSS : bornes physiques ET controles de vitesse de variation. Ici le
 * controle de variation EST legitime — c'est une voie lente. */
uint16_t airc_verifier_gnss(const AircGnss *g, AircEtatGnss *etat);

/* Environnement.
 *
 * ⚠️ La borne de variation de pression DOIT tenir compte de la vitesse : la
 * pression dynamique atteint ~5790 Pa a 97,2 m/s, soit l'equivalent de 480 m
 * d'altitude. Un controle regle sur une altitude plausible se declencherait a
 * chaque acceleration. C'est un bon exemple du fait qu'un controle de
 * plausibilite doit connaitre le contexte du vehicule, pas seulement le
 * capteur. */
uint16_t airc_verifier_env(const AircEnv *e, int32_t vitesse_sol_mms);

/* Temporel : ecart entre deux horodatages face a la periode nominale. */
uint16_t airc_verifier_cadence(uint32_t delta_us, uint32_t periode_nominale_us);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_PLAUSIBILITE_H */
