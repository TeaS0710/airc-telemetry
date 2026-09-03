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
 *  ⚠️ CE FICHIER A ETE DEPLACE DEPUIS firmware/sol/src/ LE 2 SEPTEMBRE 2026,
 *     ET VOICI CE QUE SON ABSENCE ICI COUTAIT.
 *  ---------------------------------------------------------------------------
 *  La charge de la trame LIEN etait definie, serialisee et documentee dans
 *  `firmware/sol/src/trame_lien.{h,cpp}` — c'est-a-dire dans un repertoire que
 *  la station sol est SEULE a compiler. Consequences, toutes constatees :
 *
 *    1. le PC ne pouvait pas la lire. `pc/ingest.py` ne veut pas deviner une
 *       disposition d'octets (et il a raison), donc sans decodeur fourni il
 *       publie `rssi_dbm = None`, `snr_db = None` et incremente
 *       `nb_trames_lien_non_decodees`. Autrement dit : la station MESURAIT le
 *       RSSI, l'emettait a chaque paquet, et personne en aval ne pouvait le
 *       lire. EF-309 etait tenue sur le fil et perdue a l'arrivee.
 *
 *    2. la disposition ne vivait qu'en commentaire. L'ancien fichier annoncait
 *       « la taille est verifiee par assertion de compilation » — cette
 *       assertion N'EXISTAIT PAS (voir trame_lien.c, ou elle existe
 *       maintenant, et pourquoi elle n'est pas decorative).
 *
 *    3. tout consommateur futur (PC, banc, outil de terrain) n'avait d'autre
 *       choix que de RECOPIER la disposition. C'est exactement la fabrique a
 *       derive silencieuse que le noyau commun existe pour interdire — et ce
 *       depot a deja paye quatre fois le prix d'une logique dupliquee corrigee
 *       a un seul endroit.
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ POURQUOI DANS UN FICHIER A ELLE, ET PAS DANS airc_trames.h
 *  ---------------------------------------------------------------------------
 *  `airc_trames.h` inclut ce fichier : quiconque possede le protocole possede
 *  donc cette charge, sans rien avoir a savoir de plus. Mais elle n'y est pas
 *  ECRITE, et ce n'est pas une question de longueur :
 *
 *    - toutes les charges de `airc_trames.h` sont produites par le VEHICULE et
 *      rejouees par le simulateur. `pc/test_conventions.py` confronte, champ
 *      par champ, l'echelle appliquee par le firmware embarque a celle
 *      appliquee par le simulateur — c'est ce banc qui a attrape le defaut D6.
 *      Cette charge-ci n'a NI ecrivain embarque vehicule NI ecrivain
 *      simulateur : elle est ecrite par la station sol, a partir de mesures du
 *      modem. La confrontation n'a pas d'objet, et l'inscrire dans cette table
 *      reviendrait a y poser trente lignes qui ne comparent rien.
 *
 *    - la separation dit donc quelque chose de vrai : PRODUCTEUR DIFFERENT.
 *      Le vehicule ne remplit jamais cette structure ; la station ne remplit
 *      jamais les autres.
 *
 *  Ce qui la garde honnete, ce sont ses garde-fous a elle, ci-dessous.
 *
 *  ---------------------------------------------------------------------------
 *  LES TROIS GARDE-FOUS
 *  ---------------------------------------------------------------------------
 *    1. le premier octet est un NUMERO DE VERSION DE CHARGE. Un consommateur
 *       qui lit une version qu'il ne connait pas DOIT refuser, pas deviner ;
 *    2. la disposition octet par octet est ecrite ci-dessous, exhaustive, et
 *       la taille est verifiee par une assertion de compilation REELLE, dans
 *       `trame_lien.c` ;
 *    3. une seule serialisation et une seule deserialisation existent, ici, et
 *       le PC appelle CELLES-LA par cffi (`pc/protocole.py`, `lire_lien`) — il
 *       n'ecrit pas un `struct.unpack` de son cote.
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
 *  ⚠️ CETTE DISPOSITION EST GELEE, AU MEME TITRE QUE CELLES DE airc_trames.h.
 *  Un log deja ecrit la porte. On ne l'allonge pas : on incremente
 *  AIRC_LIEN_VERSION_CHARGE, et les deux cotes refusent ce qu'ils ne
 *  connaissent pas — ce qui est exactement le contraire de lire de travers.
 *
 *  ⚠️ AUCUNE de ces valeurs n'est une conclusion (CDC EF-411). Ce sont des
 *     comptages et des mesures de modem. Le verdict « le lien est mauvais »
 *     appartient au PC.
 *  ========================================================================= */

#ifndef AIRC_TRAME_LIEN_H
#define AIRC_TRAME_LIEN_H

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
 * dit « je ne sais pas » au lieu de dire 0 dBm, qui serait un signal enorme.
 *
 * ⚠️ CETTE SENTINELLE EST UN PIEGE POUR LE LECTEUR, ET C'EST POUR CELA QUE LE
 * DECODAGE VIT ICI. 0x8000 vaut -32768 en int16 ; divise par 10 comme le
 * ferait un lecteur naif, cela donne « -3276,8 dBm » : un nombre, dans la
 * bonne unite, parfaitement absurde et parfaitement affichable. Tout
 * consommateur DOIT tester la sentinelle AVANT de convertir — c'est ce que
 * fait `pc/protocole.py:lire_lien`, qui publie None. */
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
 * (AIRC_LIEN_TAILLE_CHARGE) ou 0 si le tampon est trop petit.
 *
 * ⚠️ CETTE SIGNATURE NE CHANGE PAS — 0 EST LE SEUL CODE D'ECHEC. Le reste du
 * noyau commun rend des codes NEGATIFS (AIRC_TAMPON_TROP_PETIT...), mais
 * l'appelant en service, `firmware/sol/src/principal.cpp`, teste `== 0u`.
 * Passer aux codes negatifs ferait lire « succes » a un echec, et la station
 * emettrait une charge non ecrite : une trame LIEN pleine de zeros, donc un
 * RSSI de 0 dBm parfaitement lisible et faux. */
size_t airc_lien_serialiser(const AircLienEtat *etat,
                            uint8_t *charge, size_t taille_charge);

/* Deserialisation — utilisee par le banc du noyau commun ET par le PC
 * (`pc/protocole.py`). Rend false si la taille ou la version de charge ne
 * correspond pas.
 *
 * ⚠️ Elle REFUSE une version inconnue : elle ne lit jamais « au mieux ».
 * ⚠️ Elle exige la taille EXACTE, la ou airc_deserialiser_chaud() accepte plus
 *    long. Ce n'est pas une incoherence : les charges de airc_trames.h n'ont
 *    pas de numero de version, leur seule marge d'evolution est l'ajout de
 *    champs a la fin. Ici, l'evolution passe par le numero de version — donc
 *    une charge de version 1 qui ne fait pas exactement 106 octets n'est pas
 *    une version plus recente, c'est une charge corrompue. */
bool airc_lien_deserialiser(const uint8_t *charge, size_t taille_charge,
                            AircLienEtat *sortie);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_TRAME_LIEN_H */
