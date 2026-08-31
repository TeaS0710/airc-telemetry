/* ===========================================================================
 *  AI_RC — voie montante : serialisation de la commande
 *
 *  Voir commande_sol.h pour la disposition et pour le raisonnement sur le
 *  choix du type de trame.
 *  ========================================================================= */

#include "commande_sol.h"

bool airc_cmd_valide(uint8_t c)
{
    switch (c) {
        case AIRC_CMD_ARMER:
        case AIRC_CMD_DESARMER:
        case AIRC_CMD_MARQUE:
        case AIRC_CMD_RESUME:
            return true;
        default:
            /* AIRC_CMD_AUCUNE comprise : ce n'est pas une commande emissible,
               c'est l'absence de commande. */
            return false;
    }
}

const char *airc_cmd_nom(uint8_t c)
{
    switch (c) {
        case AIRC_CMD_ARMER:    return "ARMER";
        case AIRC_CMD_DESARMER: return "DESARMER";
        case AIRC_CMD_MARQUE:   return "MARQUE";
        case AIRC_CMD_RESUME:   return "RESUME";
        case AIRC_CMD_AUCUNE:   return "-";
        default:                return "?";
    }
}

size_t airc_cmd_serialiser(const AircChargeCommande *cmd,
                           uint8_t *charge, size_t taille_charge)
{
    if (cmd == NULL || charge == NULL) { return 0; }
    if (taille_charge < (size_t)AIRC_CMD_TAILLE_CHARGE) { return 0; }
    if (!airc_cmd_valide(cmd->commande)) {
        /* On refuse d'emettre une commande qui n'existe pas : elle traverserait
           le lien, passerait le CRC, et le vehicule devrait la refuser. Autant
           ne jamais la fabriquer. */
        return 0;
    }

    charge[0] = (uint8_t)AIRC_CMD_VERSION_CHARGE;
    charge[1] = cmd->commande;
    charge[2] = (uint8_t)(cmd->id_commande & 0xFFu);
    charge[3] = (uint8_t)((cmd->id_commande >> 8) & 0xFFu);
    charge[4] = (uint8_t)(cmd->t_emission_ms & 0xFFu);
    charge[5] = (uint8_t)((cmd->t_emission_ms >> 8) & 0xFFu);
    charge[6] = (uint8_t)((cmd->t_emission_ms >> 16) & 0xFFu);
    charge[7] = (uint8_t)((cmd->t_emission_ms >> 24) & 0xFFu);
    return (size_t)AIRC_CMD_TAILLE_CHARGE;
}

bool airc_cmd_deserialiser(const uint8_t *charge, size_t taille_charge,
                           AircChargeCommande *sortie)
{
    if (charge == NULL || sortie == NULL) { return false; }
    /* Egalite stricte, pas « au moins » : une charge plus longue que prevu
       vient d'une version que ce code ne connait pas. */
    if (taille_charge != (size_t)AIRC_CMD_TAILLE_CHARGE) { return false; }
    if (charge[0] != (uint8_t)AIRC_CMD_VERSION_CHARGE)   { return false; }
    if (!airc_cmd_valide(charge[1]))                     { return false; }

    sortie->commande      = charge[1];
    sortie->id_commande   = (uint16_t)((uint16_t)charge[2]
                          | (uint16_t)((uint16_t)charge[3] << 8));
    sortie->t_emission_ms =  (uint32_t)charge[4]
                          | ((uint32_t)charge[5] << 8)
                          | ((uint32_t)charge[6] << 16)
                          | ((uint32_t)charge[7] << 24);
    return true;
}
