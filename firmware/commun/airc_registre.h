/* ===========================================================================
 *  AI_RC — registre des sources de mesure
 *
 *  CDC EX-03 :
 *    « Ajouter une source de mesure DOIT se reduire a declarer un DESCRIPTEUR
 *      dans un registre. Aucune modification du tampon, du log, de la radio ni
 *      du PC. »
 *    Critere de recette : ajouter une source factice en moins d'une heure,
 *    chronometre en main.
 *
 *  CDC EX-08 :
 *    « Le PC DOIT decouvrir les sources presentes DEPUIS L'EN-TETE DU LOG,
 *      jamais par une liste codee en dur. »
 *
 *  Consequence sur ce fichier : c'est le SEUL endroit ou une source est
 *  nommee. Un `switch` sur une liste de capteurs ailleurs dans le code viole
 *  EX-03 (CDC §4.2).
 *  ========================================================================= */

#ifndef AIRC_REGISTRE_H
#define AIRC_REGISTRE_H

#include <stdint.h>
#include <stdbool.h>
#include "airc_trames.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Identifiants de source. Le bit 7 marque l'experimental, comme pour les
 * types de trames — meme convention, meme cloison (CDC EF-951, EF-952). */
typedef enum {
    AIRC_SRC_ACCEL    = 0,
    AIRC_SRC_GYRO     = 1,
    AIRC_SRC_MAGNETO  = 2,
    AIRC_SRC_GNSS     = 3,
    AIRC_SRC_ENV      = 4,
    AIRC_SRC_SYS      = 5,
    AIRC_SRC_RTC      = 6,

    AIRC_SRC_EXP_SPECTRE = 0x80,
    AIRC_SRC_EXP_ORDRE   = 0x81,

    AIRC_SRC_NB_MAX   = 16
} AircIdSource;

/* Drapeaux de descripteur */
#define AIRC_SRC_F_EXPERIMENTAL  0x01u
#define AIRC_SRC_F_OBLIGATOIRE   0x02u  /* son absence interdit d'armer */
#define AIRC_SRC_F_BLOC          0x04u  /* transmise par blocs, pas a l'unite */

typedef struct {
    uint8_t     id;
    const char *nom;               /* prefixe « exp_ » si experimentale */
    uint8_t     type_trame;
    uint16_t    cadence_hz;
    uint8_t     taille_echantillon;
    int32_t     borne_min;         /* unites brutes capteur, 0 = pas de borne */
    int32_t     borne_max;
    int32_t     saut_max;          /* 0 = AUCUN controle de variation.
                                      ⚠️ DOIT valoir 0 sur les voies
                                      inertielles — CDC ENF-303 */
    uint16_t    fige_seuil;
    uint8_t     drapeaux;
} AircDescripteurSource;

/* Le registre lui-meme. Table statique : aucune allocation (CDC ENF-101). */
const AircDescripteurSource *airc_registre_table(uint8_t *nb_sorties);

/* Recherche par identifiant. NULL si absent. */
const AircDescripteurSource *airc_registre_trouver(uint8_t id);

/* Masque des sources presentes, tel qu'il est journalise dans l'en-tete de
 * run et relu par le PC (CDC EX-08). */
uint16_t airc_registre_masque(const uint8_t *ids_presents, uint8_t nb);

/* Vrai si toutes les sources obligatoires sont dans le masque. C'est ce que
 * consulte le refus d'armer (CDC EF-904, EF-406). */
bool airc_registre_obligatoires_presentes(uint16_t masque);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_REGISTRE_H */
