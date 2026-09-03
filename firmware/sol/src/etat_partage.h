/* ===========================================================================
 *  AI_RC — etat partage entre la tache de reception et la tache d'affichage
 *
 *  DEUX TACHES, DEUX COEURS (decoupage.md §1, config_sol.h §7) :
 *    coeur 1  reception radio, validation, relais USB — NE BLOQUE JAMAIS
 *    coeur 0  ecran (24 ms d'I2C par image) et boutons — peut bloquer
 *
 *  Ce module est la SEULE frontiere entre les deux. Il ne contient que des
 *  faits deja valides : rien de ce qui est ici n'a echappe au CRC.
 *
 *  ⚠️ REGLE D'USAGE, NON NEGOCIABLE : entre `airc_etat_verrouiller()` et
 *     `airc_etat_liberer()`, on ne fait QUE des affectations de champs.
 *     Aucune ecriture SPI, I2C ou USB, aucune attente. La section critique
 *     masque les interruptions du coeur courant : la tenir longtemps ferait
 *     perdre des paquets radio, c'est-a-dire exactement ce que la separation
 *     en deux taches cherche a eviter.
 *
 *  L'entete est pur (stdint / stdbool) pour que la mise en forme d'ecran se
 *  compile et se teste sur PC.
 *  ========================================================================= */

#ifndef AIRC_SOL_ETAT_PARTAGE_H
#define AIRC_SOL_ETAT_PARTAGE_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Photographie complete de ce que la station sait a un instant donne. */
typedef struct {
    /* =====================================================================
     *  Ce que le VEHICULE a dit. Trames validees uniquement.
     *  Chaque valeur est accompagnee de sa date : une vitesse sans age n'est
     *  pas affichable — a 300 km/h, deux secondes valent 167 metres.
     * ===================================================================== */
    bool     vitesse_connue;
    int32_t  vitesse_sol_mms;      /* norme HORIZONTALE, mm/s — voir presentation.h */
    uint16_t vitesse_qualite;      /* drapeaux AIRC_Q_* de la trame GNSS */
    uint8_t  gnss_nsat;
    uint8_t  gnss_fix;
    uint64_t t_vitesse_us;

    /* ⚠️ `etat_code` est le code BRUT de `AircSys.etat` / `AircBattement.
     *    etat_systeme`. Le protocole gele ne definit AUCUNE correspondance
     *    entre ces codes et les etats nommes du CDC (BOOT, STAND, ARME, RUN,
     *    REFROIDISSEMENT, VEILLE, SOMMEIL — EF-250). La station affiche donc
     *    le NOMBRE, jamais un nom : ecrire « ARME » a cote d'un code dont on
     *    ignore la signification serait le pire defaut possible sur cet
     *    ecran-la. Le jour ou la correspondance est figee dans commun/, elle
     *    viendra de la. */
    bool     etat_connu;
    uint8_t  etat_code;
    uint64_t t_etat_us;

    /* =====================================================================
     *  POSITION — CDC EF-302c, defaut D3.
     *  Elle arrive par la trame CHAUD (25 Hz) et par la trame FROID (5 Hz, et
     *  toutes les 5 s en BALISE ou c'est la SEULE trame emise). C'est
     *  l'information pour laquelle le mode BALISE existe : la station est ce
     *  qu'on tient en main quand on cherche la voiture.
     *  ⚠️ Publiee uniquement quand elle est REELLE : une position absente
     *  laisse `position_connue` a faux, elle ne vaut jamais 0,0.
     * ===================================================================== */
    bool     position_connue;
    int32_t  latitude_udeg;        /* microdegres, WGS84 */
    int32_t  longitude_udeg;
    uint64_t t_position_us;

    /* Dernier evenement recu. Les types et gravites, eux, SONT definis par le
     * protocole (AircTypeEvenement) : ils peuvent etre nommes. */
    bool     evt_connu;
    uint8_t  evt_type;
    uint8_t  evt_gravite;          /* 0 info, 1 advisory, 2 caution, 3 warning */
    /* ⚠️ LE CHAMP QUI MANQUAIT, ET QUI RENDAIT L'ALARME MUETTE.
       La station affichait « DEFAUT SYS » sans jamais pouvoir dire LEQUEL :
       elle ne gardait que le type et la gravite, et jetait `valeur_a` — le
       seul champ qui porte la cause (masque DET_DEF_* pour un DEFAUT_SYS).
       Une alarme permanente qu'on ne peut pas nommer est une alarme qu'on
       finit par ignorer, et c'est exactement ce qui s'est passe. */
    int32_t  evt_valeur_a;
    uint64_t t_evt_us;

    bool     entete_connue;
    uint16_t version_format;
    uint8_t  mode_radio_declare;   /* annonce par l'en-tete de run */

    bool     sequence_connue;
    uint16_t derniere_sequence;

    /* =====================================================================
     *  Etat du lien — CDC EF-309, EF-310
     * ===================================================================== */
    bool     lien_mesure_connue;
    int16_t  rssi_ddbm;            /* dixiemes de dBm */
    int16_t  snr_ddb;              /* dixiemes de dB */
    uint8_t  mode_radio_actif;     /* mode reellement configure sur le modem */
    bool     balayage;             /* le mode n'est pas verrouille */
    bool     silence;
    uint32_t silence_ms;
    bool     endormissement;       /* EF-255 : sommeil ANNONCE */

    uint32_t cumul_paquets;
    uint32_t cumul_trames;
    uint32_t cumul_pertes_sequence;
    uint32_t cumul_crc_faux;
    uint32_t cumul_crc_lora;
    uint32_t cumul_relais_non_fideles;
    uint32_t cumul_blocs_usb_perdus;

    /* =====================================================================
     *  Etat de la STATION elle-meme
     * ===================================================================== */
    bool     radio_en_defaut;
    int16_t  radio_code_defaut;    /* code RadioLib, tel quel */
    uint32_t cumul_erreurs_radio;

    uint32_t cmd_emises;
    uint8_t  cmd_derniere;         /* AircCommandeSol */
    uint16_t cmd_dernier_id;
    bool     cmd_en_cours;

    bool     attente_confirmation; /* une commande d'armement attend confirmation */
    uint8_t  commande_proposee;
    uint32_t bouton_blocages;      /* bouton reste enfonce anormalement longtemps */
} AircInstantane;

/* Initialise l'etat et son verrou. A appeler avant toute autre fonction et
 * avant la creation des taches. */
void airc_etat_init(void);

/* Prend le verrou et rend l'etat modifiable. Ne JAMAIS bloquer entre les
 * deux appels — voir l'avertissement en tete de fichier. */
AircInstantane *airc_etat_verrouiller(void);
void            airc_etat_liberer(void);

/* Copie coherente de l'etat, pour l'affichage. */
void airc_etat_lire(AircInstantane *sortie);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_SOL_ETAT_PARTAGE_H */
