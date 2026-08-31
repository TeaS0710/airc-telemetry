/* ===========================================================================
 *  AI_RC — registre des sources
 *
 *  ⚠️ POUR AJOUTER UNE SOURCE : ajouter UNE LIGNE dans la table ci-dessous.
 *     Rien d'autre. Si un autre fichier doit changer, c'est que EX-03 est
 *     viole quelque part — le corriger la-bas, pas ici.
 *
 *  CRITERE EX-03 DEMONTRE le 4 aout 2026 : ajout d'une source factice, build
 *  et tests complets en 2 SECONDES, un seul fichier modifie, une seule ligne.
 *  Le critere de recette du CDC etait « moins d'une heure ».
 *  ========================================================================= */

#include "airc_registre.h"
#include "airc_plausibilite.h"

#include <stddef.h>

/* ---------------------------------------------------------------------------
 *  LA TABLE
 *
 *  Colonnes : id | nom | type de trame | cadence | taille ech. | borne min |
 *             borne max | saut max | seuil fige | drapeaux
 *
 *  ⚠️ `saut_max` VAUT 0 sur l'accelerometre et le gyroscope, et ce n'est pas
 *     un oubli : CDC ENF-303 interdit tout controle de vitesse de variation
 *     sur les voies inertielles. Un impact reel est une marche d'un seul
 *     echantillon.
 * ------------------------------------------------------------------------- */
static const AircDescripteurSource k_table[] = {
    { AIRC_SRC_ACCEL,   "accel",    AIRC_T_ACC,  4000, 6,
      INT16_MIN, INT16_MAX,      0, AIRC_FIGE_SEUIL_DEFAUT,
      AIRC_SRC_F_OBLIGATOIRE | AIRC_SRC_F_BLOC },

    { AIRC_SRC_GYRO,    "gyro",     AIRC_T_GYR,  1000, 6,
      INT16_MIN, INT16_MAX,      0, AIRC_FIGE_SEUIL_DEFAUT,
      AIRC_SRC_F_OBLIGATOIRE | AIRC_SRC_F_BLOC },

    { AIRC_SRC_MAGNETO, "magneto",  AIRC_T_MAG,   200, 6,
      INT16_MIN, INT16_MAX,      0, AIRC_FIGE_SEUIL_DEFAUT,
      AIRC_SRC_F_BLOC },

    { AIRC_SRC_GNSS,    "gnss",     AIRC_T_GNSS,   10, 42,
      0, AIRC_VITESSE_MAX_MMS, AIRC_SAUT_VITESSE_MAX_MMS, 50,
      AIRC_SRC_F_OBLIGATOIRE },

    { AIRC_SRC_ENV,     "env",      AIRC_T_ENV,    10, 16,
      AIRC_PRESSION_MIN_PA, AIRC_PRESSION_MAX_PA, 0, 50,
      0 },

    { AIRC_SRC_SYS,     "sys",      AIRC_T_SYS,     1, 16,
      0, 0, 0, 0,
      0 },

    { AIRC_SRC_RTC,     "rtc",      AIRC_T_HDR,     0, 4,
      0, 0, 0, 0,
      0 },

    /* --- EXPERIMENTAL — CDC §2.10, prefixe « exp_ » obligatoire ---------- */
    { AIRC_SRC_EXP_SPECTRE, "exp_spectre", AIRC_T_EXP_SPECTRE, 10, 0,
      0, 0, 0, 0,
      AIRC_SRC_F_EXPERIMENTAL },

    { AIRC_SRC_EXP_ORDRE,   "exp_ordre",   AIRC_T_EXP_ORDRE,  100, 0,
      0, 0, 0, 0,
      AIRC_SRC_F_EXPERIMENTAL },
};

#define K_TABLE_NB (sizeof k_table / sizeof k_table[0])

const AircDescripteurSource *airc_registre_table(uint8_t *nb_sorties)
{
    if (nb_sorties != NULL) { *nb_sorties = (uint8_t)K_TABLE_NB; }
    return k_table;
}

const AircDescripteurSource *airc_registre_trouver(uint8_t id)
{
    for (size_t i = 0; i < K_TABLE_NB; ++i) {
        if (k_table[i].id == id) { return &k_table[i]; }
    }
    return NULL;
}

/* Position d'un identifiant dans le masque : son index dans la table, pas sa
   valeur d'identifiant — pour que le masque tienne sur 16 bits meme avec des
   identifiants experimentaux >= 0x80. */
static int index_de(uint8_t id)
{
    for (size_t i = 0; i < K_TABLE_NB; ++i) {
        if (k_table[i].id == id) { return (int)i; }
    }
    return -1;
}

uint16_t airc_registre_masque(const uint8_t *ids_presents, uint8_t nb)
{
    uint16_t m = 0;
    if (ids_presents == NULL) { return 0; }

    for (uint8_t i = 0; i < nb; ++i) {
        int idx = index_de(ids_presents[i]);
        if (idx >= 0 && idx < 16) { m |= (uint16_t)(1u << idx); }
    }
    return m;
}

bool airc_registre_obligatoires_presentes(uint16_t masque)
{
    for (size_t i = 0; i < K_TABLE_NB && i < 16u; ++i) {
        if ((k_table[i].drapeaux & AIRC_SRC_F_OBLIGATOIRE) != 0u) {
            if ((masque & (uint16_t)(1u << i)) == 0u) { return false; }
        }
    }
    return true;
}
