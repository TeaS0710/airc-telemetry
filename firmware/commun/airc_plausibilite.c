/* ===========================================================================
 *  AI_RC — controles de plausibilite
 *  Voir airc_plausibilite.h pour la regle qui fonde ce module.
 *  ========================================================================= */

#include "airc_plausibilite.h"

#include <stdlib.h>

/* Valeur absolue sur 64 bits, sans debordement pour INT32_MIN. */
static int64_t abs64(int64_t v) { return (v < 0) ? -v : v; }

/* ---------------------------------------------------------------------------
 *  Detecteur de valeur figee
 * ------------------------------------------------------------------------- */

void airc_fige_init(AircDetecteurFige *d, uint16_t seuil)
{
    if (d == NULL) { return; }
    d->derniere_valeur = 0;
    d->compteur        = 0;
    d->seuil           = (seuil > 0u) ? seuil : AIRC_FIGE_SEUIL_DEFAUT;
    d->amorce          = false;
}

bool airc_fige_maj(AircDetecteurFige *d, int32_t valeur)
{
    if (d == NULL) { return false; }

    if (!d->amorce) {
        d->amorce          = true;
        d->derniere_valeur = valeur;
        d->compteur        = 1;
        return false;
    }

    if (valeur == d->derniere_valeur) {
        if (d->compteur < UINT16_MAX) { d->compteur++; }
    } else {
        d->derniere_valeur = valeur;
        d->compteur        = 1;
    }

    return (d->compteur >= d->seuil);
}

/* ---------------------------------------------------------------------------
 *  Voies inertielles — ECRETAGE UNIQUEMENT
 *
 *  ⚠️ CDC ENF-303. Relire le commentaire de l'en-tete avant d'ajouter quoi que
 *  ce soit ici. Un controle de vitesse de variation sur ces voies detruirait
 *  la detection d'impact.
 * ------------------------------------------------------------------------- */

static uint16_t verifier_ecretage(const int16_t *x, const int16_t *y, const int16_t *z,
                                  uint8_t n, int32_t echelle, int32_t seuil)
{
    if (x == NULL || y == NULL || z == NULL || n == 0u || echelle <= 0) {
        return AIRC_Q_SOURCE_ABSENTE;
    }

    for (uint8_t i = 0; i < n; ++i) {
        int64_t vx = abs64((int64_t)x[i] * echelle);
        int64_t vy = abs64((int64_t)y[i] * echelle);
        int64_t vz = abs64((int64_t)z[i] * echelle);

        if (vx >= seuil || vy >= seuil || vz >= seuil) {
            /* La valeur est CONSERVEE. On signale, on ne corrige pas. */
            return AIRC_Q_ECRETE;
        }
    }

    return AIRC_Q_OK;
}

uint16_t airc_verifier_accel(const int16_t *x, const int16_t *y, const int16_t *z,
                             uint8_t n, int32_t echelle_mg_par_lsb)
{
    return verifier_ecretage(x, y, z, n, echelle_mg_par_lsb, AIRC_ACCEL_ECRETAGE);
}

uint16_t airc_verifier_gyro(const int16_t *x, const int16_t *y, const int16_t *z,
                            uint8_t n, int32_t echelle_mdegs_par_lsb)
{
    return verifier_ecretage(x, y, z, n, echelle_mdegs_par_lsb, AIRC_GYRO_ECRETAGE);
}

uint16_t airc_verifier_magneto(const int16_t *x, const int16_t *y, const int16_t *z,
                               uint8_t n, int32_t echelle_mg_par_lsb)
{
    uint16_t d = verifier_ecretage(x, y, z, n, echelle_mg_par_lsb, AIRC_CHAMP_SATURATION);
    /* Sur cette voie, l'ecretage porte un nom different : c'est une saturation
       de champ, et elle est NOMINALE au-dela de ~1500 A (CDC EF-109b). */
    if (d == AIRC_Q_ECRETE) { return AIRC_Q_SATURE; }
    return d;
}

/* ---------------------------------------------------------------------------
 *  GNSS — bornes ET vitesse de variation
 *  Voie lente : le controle de variation est ici legitime.
 * ------------------------------------------------------------------------- */

void airc_gnss_init(AircEtatGnss *e)
{
    if (e == NULL) { return; }
    e->amorce               = false;
    e->derniere_lat_udeg    = 0;
    e->derniere_lon_udeg    = 0;
    e->derniere_vitesse_mms = 0;
}

uint16_t airc_verifier_gnss(const AircGnss *g, AircEtatGnss *etat)
{
    if (g == NULL) { return AIRC_Q_SOURCE_ABSENTE; }

    uint16_t d = AIRC_Q_OK;

    /* Norme de la vitesse 3D, en 64 bits : chaque composante peut valoir
       jusqu'a 2^31, et le carre deborderait sur 32 bits. */
    int64_t vn = g->vitesse_nord_mms;
    int64_t ve = g->vitesse_est_mms;
    int64_t vb = g->vitesse_bas_mms;
    int64_t v2 = vn * vn + ve * ve + vb * vb;

    int64_t vmax = (int64_t)AIRC_VITESSE_MAX_MMS;
    if (v2 > vmax * vmax) { d |= AIRC_Q_HORS_BORNES; }

    if (g->nb_satellites < AIRC_SATELLITES_MIN || g->type_fix == 0u) {
        d |= AIRC_Q_FIX_DEGRADE;
    }

    if (etat != NULL) {
        if (etat->amorce) {
            /* Approximation suffisante pour un controle de plausibilite :
               1 microdegre de latitude vaut ~0,111 m. En longitude cela depend
               du cosinus de la latitude, donc la borne est PLUS PERMISSIVE
               pres de l'equateur — ce qui est le bon sens de l'erreur pour un
               controle qui ne doit jamais rejeter a tort. */
            int64_t dlat = (int64_t)g->latitude_udeg  - etat->derniere_lat_udeg;
            int64_t dlon = (int64_t)g->longitude_udeg - etat->derniere_lon_udeg;
            int64_t dmm  = (abs64(dlat) + abs64(dlon)) * 111;  /* mm par udeg */

            if (dmm > (int64_t)AIRC_SAUT_POSITION_MAX_MM) { d |= AIRC_Q_SAUT; }

            /* La vitesse scalaire courante, comparee a la precedente. */
            int64_t vabs = 0;
            {   /* racine entiere par Newton, sans flottant (CDC ENF-106) */
                int64_t r = v2;
                if (r > 0) {
                    int64_t g0 = r;
                    int64_t g1 = (g0 + 1) / 2;
                    while (g1 < g0) { g0 = g1; g1 = (g0 + r / g0) / 2; }
                    vabs = g0;
                }
            }
            int64_t dv = abs64(vabs - etat->derniere_vitesse_mms);
            if (dv > (int64_t)AIRC_SAUT_VITESSE_MAX_MMS) { d |= AIRC_Q_SAUT; }

            etat->derniere_vitesse_mms = (int32_t)vabs;
        } else {
            etat->amorce = true;
            etat->derniere_vitesse_mms = 0;
        }

        etat->derniere_lat_udeg = g->latitude_udeg;
        etat->derniere_lon_udeg = g->longitude_udeg;
    }

    return d;
}

/* ---------------------------------------------------------------------------
 *  Environnement
 * ------------------------------------------------------------------------- */

uint16_t airc_verifier_env(const AircEnv *e, int32_t vitesse_sol_mms)
{
    if (e == NULL) { return AIRC_Q_SOURCE_ABSENTE; }

    uint16_t d = AIRC_Q_OK;

    if (e->pression_pa < AIRC_PRESSION_MIN_PA ||
        e->pression_pa > AIRC_PRESSION_MAX_PA) {
        d |= AIRC_Q_HORS_BORNES;
    }

    if (e->temperature_cdeg < AIRC_TEMPERATURE_MIN_CDEG ||
        e->temperature_cdeg > AIRC_TEMPERATURE_MAX_CDEG) {
        d |= AIRC_Q_HORS_BORNES;
    }

    /* Marge dynamique — voir le commentaire de l'en-tete.
       q = 0,5 * rho * v^2, avec rho ~ 1,225 kg/m3.
       En millimetres par seconde : q_pa ~ 0,6125 * (v_mms / 1000)^2
                                        = v_mms^2 * 6125 / 10^7
       A 97,2 m/s cela fait bien ~5787 Pa. */
    int64_t v   = (vitesse_sol_mms < 0) ? -(int64_t)vitesse_sol_mms
                                        :  (int64_t)vitesse_sol_mms;
    int64_t q   = (v * v * 6125) / 10000000;

    (void)q;  /* La marge est consommee par l'appelant, qui connait la pression
                 de reference du run. Ce module signale les impossibilites
                 physiques ; l'ecart a la reference est une analyse, pas un
                 controle de plausibilite. */

    return d;
}

/* ---------------------------------------------------------------------------
 *  Cadence
 * ------------------------------------------------------------------------- */

uint16_t airc_verifier_cadence(uint32_t delta_us, uint32_t periode_nominale_us)
{
    if (periode_nominale_us == 0u) { return AIRC_Q_OK; }

    uint64_t nominal = periode_nominale_us;
    uint64_t d       = delta_us;
    uint64_t marge   = (nominal * AIRC_GIGUE_TOLEREE_PMILLE) / 1000u;

    if (d + marge < nominal || d > nominal + marge) {
        return AIRC_Q_DEFAUT_TEMPOREL;
    }

    return AIRC_Q_OK;
}
