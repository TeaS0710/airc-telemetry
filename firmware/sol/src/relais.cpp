/* ===========================================================================
 *  AI_RC — relais fidele : implementation
 *  ========================================================================= */

#include "relais.h"

#include <string.h>

/* Recherche d'une sequence d'octets dans une autre. Volontairement naive :
 * les tailles sont bornees a 263 octets, et un algorithme malin serait plus
 * difficile a relire qu'a executer. Aucune lecture hors bornes possible : la
 * borne de boucle est calculee AVANT, en arithmetique non signee protegee. */
static bool zone_contient(const uint8_t *foin, size_t n_foin,
                          const uint8_t *aiguille, size_t n_aiguille)
{
    if (foin == NULL || aiguille == NULL) { return false; }
    if (n_aiguille == 0u)                 { return false; }
    if (n_aiguille > n_foin)              { return false; }

    const size_t derniere = n_foin - n_aiguille;   /* sur, teste juste au-dessus */
    for (size_t i = 0; i <= derniere; ++i) {
        if (memcmp(foin + i, aiguille, n_aiguille) == 0) {
            return true;
        }
    }
    return false;
}

int airc_relais_preparer(const AircTrame *trame,
                         const uint8_t *paquet, size_t taille_paquet,
                         uint8_t *sortie, size_t taille_sortie,
                         size_t *longueur_sortie)
{
    if (longueur_sortie != NULL) { *longueur_sortie = 0; }
    if (trame == NULL || paquet == NULL || sortie == NULL) {
        return AIRC_RELAIS_ARGUMENT;
    }

    const int n = airc_encoder_trame(trame, sortie, taille_sortie);
    if (n <= 0) {
        return AIRC_RELAIS_ENCODAGE;
    }
    if (longueur_sortie != NULL) { *longueur_sortie = (size_t)n; }

    if (!zone_contient(paquet, taille_paquet, sortie, (size_t)n)) {
        return AIRC_RELAIS_INFIDELE;
    }
    return AIRC_RELAIS_FIDELE;
}
