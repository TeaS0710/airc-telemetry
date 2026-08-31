/* ===========================================================================
 *  AI_RC — voie montante sol -> vehicule
 *
 *  CDC EF-308 : « Une voie montante DOIT permettre au minimum : armer,
 *                 desarmer, poser une marque, demander un resume de run. »
 *  CDC features.md 3.7 : « jamais dans une boucle de controle. »
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ POINT A ARBITRER PAR LE PROPRIETAIRE DU PROTOCOLE
 *  ---------------------------------------------------------------------------
 *  Le protocole (revision G, GELE) ne definit AUCUN type de trame pour la voie
 *  montante. Trois issues etaient possibles :
 *
 *    (a) reutiliser AIRC_T_EVT — REFUSE. Un evenement est un FAIT observe par
 *        le vehicule et horodate a la source. Une commande venue du sol n'est
 *        pas un fait observe : la journaliser comme tel corromprait le sens
 *        des logs, et c'est precisement le genre de valeur fausse mais
 *        credible que le CDC combat.
 *    (b) utiliser le compartiment experimental (bit 7) — REFUSE. EF-951 met
 *        en quarantaine les fonctions experimentales ; la voie montante est
 *        une exigence de phase A, etablie.
 *    (c) reserver un type dans la plage « meta et controle », la ou 0x06 est
 *        libre, et le declarer ici en attendant une revision du protocole.
 *        ➜ RETENU.
 *
 *  Consequence, VOULUE : un decodeur qui ne connait pas 0x06 le traite comme
 *  AIRC_TYPE_INCONNU, c'est-a-dire « trame valide, type non gere, on
 *  poursuit » (CDC EX-01). Rien ne casse nulle part.
 *
 *  ➜ CE FICHIER DOIT MIGRER DANS `firmware/commun/` des que le protocole est
 *    rouvert : c'est une definition PARTAGEE entre deux cartes, et le projet
 *    interdit qu'une definition partagee vive a deux endroits. Tant que la
 *    migration n'est pas faite, le firmware vehicule DOIT inclure CE fichier,
 *    pas en recopier le contenu.
 *
 *  ---------------------------------------------------------------------------
 *  DISPOSITION — version 1, petit-boutiste, 8 octets
 *  ---------------------------------------------------------------------------
 *   off taille champ
 *    0    1    version_charge   = AIRC_CMD_VERSION_CHARGE
 *    1    1    commande         AircCommandeSol
 *    2    2    id_commande  u16 compteur station, croissant, boucle a 65535
 *    4    4    t_emission_ms u32 date d'emission, ms depuis demarrage station
 *                                (informatif : permet au vehicule de refuser
 *                                 une commande rejouee tardivement)
 *
 *  SEMANTIQUE IMPOSEE AU VEHICULE :
 *    - une commande est appliquee AU PLUS UNE FOIS pour un `id_commande`
 *      donne. La station emet la meme commande plusieurs fois (le lien perd
 *      des paquets et le protocole n'a pas d'accuse de reception) : sans
 *      deduplication, une marque unique en produirait trois ;
 *    - une version de charge inconnue est REFUSEE, jamais interpretee ;
 *    - ARMER n'est jamais applique sans que le vehicule verifie de son cote
 *      ses propres conditions d'armement (CDC EF-904, EF-406). Le sol
 *      DEMANDE, le bord DECIDE.
 *
 *  ⚠️ AUCUNE AUTHENTIFICATION. Un CRC16 protege de l'erreur, pas de la
 *     malveillance : n'importe qui disposant du meme materiel peut fabriquer
 *     une commande. C'est acceptable pour un usage de piste privee et cela
 *     DOIT etre su. Aucune commande de la voie montante n'entre dans une
 *     boucle de controle du vehicule (features.md 3.7) : le pire cas est un
 *     armement ou une marque non desires, jamais une perte de controle.
 *  ========================================================================= */

#ifndef AIRC_SOL_COMMANDE_H
#define AIRC_SOL_COMMANDE_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Type de trame de la voie montante. Plage « meta et controle » de
 * airc_trames.h : 0x01..0x05 sont pris, 0x06 est libre. */
#define AIRC_T_CMD_SOL             0x06u

#define AIRC_CMD_VERSION_CHARGE    1u
#define AIRC_CMD_TAILLE_CHARGE     8u

typedef enum {
    AIRC_CMD_AUCUNE   = 0,
    AIRC_CMD_ARMER    = 1,
    AIRC_CMD_DESARMER = 2,
    AIRC_CMD_MARQUE   = 3,   /* CDC EF-410, AIRC_EVT_MARQUE cote vehicule */
    AIRC_CMD_RESUME   = 4    /* demande de resume de run — decoupage.md §1 */
} AircCommandeSol;

typedef struct {
    uint8_t  commande;       /* AircCommandeSol */
    uint16_t id_commande;
    uint32_t t_emission_ms;
} AircChargeCommande;

/* Vrai si `c` est une commande definie. Sert au vehicule : une valeur hors
 * enumeration DOIT etre refusee, pas approximee. */
bool airc_cmd_valide(uint8_t c);

/* Nom court, pour l'affichage local. Rend "?" si la commande est inconnue —
 * jamais un nom plausible. */
const char *airc_cmd_nom(uint8_t c);

/* Serialise. Rend le nombre d'octets ecrits, ou 0. */
size_t airc_cmd_serialiser(const AircChargeCommande *cmd,
                           uint8_t *charge, size_t taille_charge);

/* Deserialise. Rend false si la taille, la version de charge ou le code de
 * commande sont invalides. C'est le point d'entree cote vehicule. */
bool airc_cmd_deserialiser(const uint8_t *charge, size_t taille_charge,
                           AircChargeCommande *sortie);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_SOL_COMMANDE_H */
