/* ===========================================================================
 *  AI_RC — trame LIEN (AIRC_T_LIEN, 0x30) : ce que la STATION ajoute
 *
 *  CDC EF-309 : « La station sol DOIT journaliser RSSI, SNR et compteur de
 *                 pertes PAR PAQUET. »
 *  CDC EF-502 : « La station DOIT relayer vers le PC en conservant
 *                 l'horodatage vehicule ET en ajoutant l'horodatage de
 *                 reception. »
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ POURQUOI CETTE CHARGE EST SERIALISEE ICI ET NON DANS commun/
 *  ---------------------------------------------------------------------------
 *  `AIRC_T_LIEN` est declare dans `commun/airc_trames.h` (protocole gele,
 *  revision G) mais sa charge n'y est PAS serialisee :
 *  `airc_taille_charge_attendue(0x30)` rend 0 et le decodeur range la charge
 *  dans `u.brut` en signalant AIRC_TYPE_INCONNU. Le protocole prevoit
 *  exactement ce cas (CDC EX-01) : un decodeur ancien ignore proprement un
 *  type qu'il ne connait pas et poursuit sa lecture.
 *
 *  Cette charge est donc definie ICI, avec trois garde-fous, parce qu'une
 *  definition de format qui vit a deux endroits finit toujours par diverger :
 *    1. le premier octet est un NUMERO DE VERSION DE CHARGE. Un consommateur
 *       qui lit une version qu'il ne connait pas DOIT refuser, pas deviner ;
 *    2. la disposition octet par octet est ecrite ci-dessous, exhaustive, et
 *       la taille est verifiee par assertion de compilation ;
 *    3. `pc/ingest.py` possede deja le point d'accroche prevu pour cela
 *       (`ConfigIngestion.decodeur_lien`) et REFUSE de deviner sans lui — il
 *       publie `rssi_dbm = None`, jamais un nombre plausible.
 *
 *  ➜ A DEPLACER dans `firmware/commun/` a la prochaine revision du protocole.
 *    Tant que ce n'est pas fait, le decodeur PC DOIT etre ecrit d'apres cette
 *    disposition, et la version de charge protege des deux cotes.
 *
 *  ---------------------------------------------------------------------------
 *  DISPOSITION — version 1, petit-boutiste, 106 octets, sans bourrage
 *  ---------------------------------------------------------------------------
 *   off  taille  champ
 *    0     1     version_charge            = AIRC_LIEN_VERSION_CHARGE
 *    1     1     drapeaux                    (AIRC_LIEN_D_*)
 *    2     1     mode_radio_actif            0 CLASSIQUE, 1 MAX, 2 BALISE
 *    3     1     nb_trames_relayees          trames de CE paquet
 *    4     8     t_reception_us      u64     us depuis le demarrage station
 *   12     4     d_traitement_us     u32     reception -> depot sur le pont USB
 *   16     2     rssi_ddbm           i16     dixiemes de dBm
 *   18     2     snr_ddb             i16     dixiemes de dB
 *   20     4     erreur_frequence_hz i32
 *   24     2     longueur_paquet     u16     octets recus du modem
 *   26     2     sequence_reference  u16     derniere sequence vehicule connue
 *   28     2     pertes_paquet       u16     trous de sequence dans CE paquet
 *   30     4     silence_ms          u32     depuis le paquet valide precedent
 *   34     4     cumul_paquets
 *   38     4     cumul_paquets_muets         recus, aucune trame extraite
 *   42     4     cumul_trames_ok
 *   46     4     cumul_type_inconnu
 *   50     4     cumul_crc_faux              CRC16 AI_RC
 *   54     4     cumul_crc_lora              CRC materiel du modem
 *   58     4     cumul_malformees
 *   62     4     cumul_resync
 *   66     4     cumul_octets_rejetes
 *   70     4     cumul_pertes_sequence
 *   74     4     cumul_sauts_ignores
 *   78     4     cumul_relais_non_fideles
 *   82     4     cumul_blocs_usb_perdus
 *   86     4     cumul_erreurs_radio
 *   90     4     cumul_commandes_emises
 *   94     4     cumul_cmd_refusees          commandes PC rejetees a l'entree
 *   98     4     cumul_pont_troncatures      ecritures USB partielles
 *  102     4     cumul_pont_erreurs_encodage
 *                                                             total = 106
 *
 *  ⚠️ AUCUNE de ces valeurs n'est une conclusion (CDC EF-411). Ce sont des
 *     comptages et des mesures de modem. Le verdict « le lien est mauvais »
 *     appartient au PC.
 *  ========================================================================= */

#ifndef AIRC_SOL_TRAME_LIEN_H
#define AIRC_SOL_TRAME_LIEN_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AIRC_LIEN_VERSION_CHARGE   1u
#define AIRC_LIEN_TAILLE_CHARGE    106u

/* --- drapeaux ------------------------------------------------------------ */
#define AIRC_LIEN_D_SILENCE          0x01u /* EF-310 : silence radio en cours */
#define AIRC_LIEN_D_ENDORMISSEMENT   0x02u /* EF-255 : sommeil ANNONCE, donc
                                              le silence n'est PAS une alerte */
#define AIRC_LIEN_D_BALAYAGE         0x04u /* mode radio non verrouille */
#define AIRC_LIEN_D_RELAIS_INFIDELE  0x08u /* une trame de ce paquet n'a pas pu
                                              etre relayee a l'identique */
#define AIRC_LIEN_D_PONT_SATURE      0x10u /* au moins un bloc USB perdu depuis
                                              la trame LIEN precedente */
#define AIRC_LIEN_D_CRC_LORA         0x20u /* paquet rejete par le CRC du modem :
                                              sa charge n'a PAS ete analysee */
#define AIRC_LIEN_D_EMISSION         0x40u /* une commande montante est en cours
                                              d'emission : la station est
                                              sourde par intermittence */

/* --- valeurs sentinelles -------------------------------------------------- */
/* RSSI et SNR viennent du modem. Quand le paquet n'a pas ete recu du modem
 * (cas impossible aujourd'hui, mais le champ existe), la valeur INDISPONIBLE
 * dit « je ne sais pas » au lieu de dire 0 dBm, qui serait un signal enorme. */
#define AIRC_LIEN_RSSI_INDISPONIBLE  ((int16_t)0x8000)
#define AIRC_LIEN_SNR_INDISPONIBLE   ((int16_t)0x8000)

/* --- etat a serialiser ---------------------------------------------------- */
typedef struct {
    uint8_t  drapeaux;
    uint8_t  mode_radio_actif;
    uint8_t  nb_trames_relayees;
    uint64_t t_reception_us;
    uint32_t d_traitement_us;
    int16_t  rssi_ddbm;
    int16_t  snr_ddb;
    int32_t  erreur_frequence_hz;
    uint16_t longueur_paquet;
    uint16_t sequence_reference;
    uint16_t pertes_paquet;
    uint32_t silence_ms;

    uint32_t cumul_paquets;
    uint32_t cumul_paquets_muets;
    uint32_t cumul_trames_ok;
    uint32_t cumul_type_inconnu;
    uint32_t cumul_crc_faux;
    uint32_t cumul_crc_lora;
    uint32_t cumul_malformees;
    uint32_t cumul_resync;
    uint32_t cumul_octets_rejetes;
    uint32_t cumul_pertes_sequence;
    uint32_t cumul_sauts_ignores;
    uint32_t cumul_relais_non_fideles;
    uint32_t cumul_blocs_usb_perdus;
    uint32_t cumul_erreurs_radio;
    uint32_t cumul_commandes_emises;
    /* Ces trois-la ferment la comptabilite du pont USB et de la voie montante :
       sans eux, une commande refusee ou un bloc tronque disparaitrait sans
       laisser de trace cote PC (CDC ENF-306). */
    uint32_t cumul_cmd_refusees;
    uint32_t cumul_pont_troncatures;
    uint32_t cumul_pont_erreurs_encodage;
} AircLienEtat;

/* Serialise `etat` dans `charge`. Rend le nombre d'octets ecrits
 * (AIRC_LIEN_TAILLE_CHARGE) ou 0 si le tampon est trop petit. */
size_t airc_lien_serialiser(const AircLienEtat *etat,
                            uint8_t *charge, size_t taille_charge);

/* Deserialisation — utilisee par les tests sur PC, et disponible telle quelle
 * pour ecrire le decodeur cote PC. Rend false si la taille ou la version de
 * charge ne correspond pas. ⚠️ Elle REFUSE une version inconnue : elle ne
 * lit jamais « au mieux ». */
bool airc_lien_deserialiser(const uint8_t *charge, size_t taille_charge,
                            AircLienEtat *sortie);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_SOL_TRAME_LIEN_H */
