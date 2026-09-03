/* ===========================================================================
 *  AI_RC — station sol : programme principal
 *  Cible : LilyGO T3-S3 (ESP32-S3, 4 Mo flash, 2 Mo PSRAM, SX1262, OLED)
 *
 *  ---------------------------------------------------------------------------
 *  CE QUE FAIT CETTE STATION
 *  ---------------------------------------------------------------------------
 *    - elle ecoute la radio 915 MHz dans un des trois modes (EF-302) ;
 *    - elle VALIDE tout ce qu'elle recoit avec le code commun, celui qui a
 *      subi 10^8 entrees de fuzzing sous AddressSanitizer (EF-501, EF-505) ;
 *    - elle relaie au PC les trames valides, OCTET POUR OCTET, precedees
 *      d'une trame LIEN qui date la reception et porte RSSI, SNR et les
 *      compteurs de perte (EF-502, EF-309) ;
 *    - elle signale un silence radio, sauf si le vehicule a ANNONCE qu'il
 *      s'endormait (EF-310, EF-255) ;
 *    - elle affiche localement de quoi faire un essai sans PC (EF-503) ;
 *    - elle emet des commandes vers le vehicule (EF-308, EF-504).
 *
 *  ---------------------------------------------------------------------------
 *  CE QU'ELLE REFUSE — c'est la partie qui compte
 *  ---------------------------------------------------------------------------
 *    - un paquet rejete par le CRC materiel du modem n'est PAS analyse ;
 *    - une trame dont le CRC16 est faux n'a AUCUN effet : ni affichage, ni
 *      relais, ni compteur de vitesse. Seulement un compteur de rejet ;
 *    - une trame qui ne peut pas etre relayee A L'IDENTIQUE n'est pas relayee
 *      du tout, et le PC l'apprend (voir relais.h) ;
 *    - une valeur perimee n'est pas affichee comme courante ;
 *    - un code d'etat systeme n'est jamais traduit en nom d'etat : le
 *      protocole gele ne definit pas cette correspondance ;
 *    - une commande d'armement ne part jamais sur un seul appui.
 *
 *  ---------------------------------------------------------------------------
 *  DEUX TACHES, DEUX COEURS — decoupage.md §1
 *  ---------------------------------------------------------------------------
 *    coeur 1  « airc_rx »  radio -> validation -> relais USB. Ne bloque
 *                          jamais : reveil par interruption DIO1.
 *    coeur 0  « airc_ihm » ecran (24 ms d'I2C par image) et boutons.
 *
 *  L'unique frontiere entre les deux est `etat_partage.h` d'un cote et une
 *  file FreeRTOS de commandes de l'autre.
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ L'ANALYSEUR EST REINITIALISE A CHAQUE PAQUET RADIO
 *  ---------------------------------------------------------------------------
 *  Un paquet LoRa est une unite de livraison atomique, protegee par son
 *  propre CRC materiel, et les paquets se perdent. Conserver l'etat de
 *  l'analyseur d'un paquet a l'autre permettrait a la fin d'un paquet perdu
 *  de se recoller au debut du suivant et de former une trame plausible : un
 *  CRC16 sur 16 bits laisse passer une combinaison sur 65 536. C'est
 *  exactement le scenario « valeur fausse presentee comme juste ».
 *
 *  Consequence assumee : une trame qui serait fragmentee sur deux paquets ne
 *  serait jamais reconstituee. Elle apparaitrait dans `cumul_octets_rejetes`,
 *  donc dans la trame LIEN, donc a l'ecran du PC. Le vehicule ne doit pas
 *  fragmenter — et s'il le faisait, on le verrait, au lieu de le deviner.
 *  ========================================================================= */

#include <stdio.h>
#include <string.h>

#include <Arduino.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "airc_trames.h"

#include "affichage_oled.h"
#include "boutons.h"
#include "cobs.h"
#include "commande_sol.h"
#include "config_sol.h"
#include "etat_partage.h"
#include "pont_usb.h"
#include "presentation.h"
#include "qualite_lien.h"
#include "radio_sol.h"
#include "relais.h"
#include "trame_lien.h"

/* ===========================================================================
 *  Verifications de dimensionnement — a la COMPILATION
 *
 *  stack.md §4 : « une trame mal dimensionnee ne compile pas ».
 * ========================================================================= */

/* La charge de la trame LIEN doit tenir dans une charge de trame AI_RC. */
AIRC_ASSERT_COMPILATION(AIRC_LIEN_TAILLE_CHARGE <= AIRC_CHARGE_MAX,
                        charge_lien_tient);
/* La charge de commande aussi. */
AIRC_ASSERT_COMPILATION(AIRC_CMD_TAILLE_CHARGE <= AIRC_CHARGE_MAX,
                        charge_commande_tient);
/* Un paquet radio ne peut pas contenir plus de trames que d'emplacements de
 * relais : la plus petite trame possible fait 8 octets (6 d'en-tete + 0 de
 * charge + 2 de CRC). 255 / 8 = 31,875, donc 32 emplacements suffisent. */
#define AIRC_RELAIS_MAX_TRAMES  32u
AIRC_ASSERT_COMPILATION(
    (AIRC_RADIO_PAQUET_MAX / (AIRC_ENTETE_TAILLE + AIRC_CRC_TAILLE))
        < AIRC_RELAIS_MAX_TRAMES,
    emplacements_relais_suffisants);

/* ===========================================================================
 *  Base de temps
 *
 *  CDC ENF-106 : le temps est en microsecondes entieres, JAMAIS en flottant.
 *  `esp_timer_get_time()` compte depuis le demarrage de la station. La station
 *  n'a pas d'horloge temps reel (releve materiel §3) : elle ne PEUT PAS
 *  fournir une date absolue, et elle ne fait donc pas semblant. Le PC, lui,
 *  horodate en UTC ce qu'il recoit.
 * ========================================================================= */
static inline uint64_t maintenant_us(void)
{
    return (uint64_t)esp_timer_get_time();
}

/* Seuil de silence du mode courant — CDC EF-310, valeurs de config_sol.h §2.
 * Le seuil suit le mode REELLEMENT configure sur le modem, pas celui annonce
 * par l'en-tete de run : c'est le premier qui determine ce que la station peut
 * entendre. */
static uint32_t seuil_silence_ms(void)
{
    switch (airc_radio_mode()) {
        case AIRC_MODE_BALISE: return AIRC_SOL_SILENCE_BALISE_MS;
        case AIRC_MODE_MAX:    return AIRC_SOL_SILENCE_MAX_MS;
        default:               return AIRC_SOL_SILENCE_CLASSIQUE_MS;
    }
}

/* ===========================================================================
 *  Etat interne de la tache de reception
 * ========================================================================= */

static AircAnalyseur   s_analyseur_radio;   /* reinitialise a chaque paquet */
static AircAnalyseur   s_analyseur_usb;     /* flux du PC, continu */
static AircCobsDecodeur s_cobs_usb;
static AircSuiviLien   s_suivi;

static uint8_t  s_paquet[AIRC_RADIO_PAQUET_MAX];
static uint8_t  s_tampon_usb[256];
static uint8_t  s_trame_lien[AIRC_TRAME_MAX];
static uint8_t  s_trame_cmd[AIRC_TRAME_MAX];

/* Compteurs cumules, agreges depuis les analyseurs par paquet. */
static struct {
    uint32_t trames_ok;
    uint32_t type_inconnu;
    uint32_t crc_faux;
    uint32_t malformees;
    uint32_t resync;
    uint32_t octets_rejetes;
    uint32_t crc_lora;
    uint32_t relais_non_fideles;
    uint32_t blocs_usb_perdus_precedent;
    uint32_t cmd_emises;
    uint32_t cmd_refusees;
} s_cumuls;

/* Verrouillage du mode radio — voir config_sol.h §1, « balayage des modes ». */
static bool     s_mode_verrouille = false;
static uint64_t s_t_dernier_palier_us = 0;

/* Emission de la voie montante. */
static struct {
    bool     actif;
    uint8_t  commande;
    uint16_t id;
    uint8_t  restantes;
    uint64_t t_prochaine_us;
    uint8_t  mode_precedent;
    bool     premiere;
} s_emission;

static uint16_t s_prochain_id_commande = 1;

/* File des commandes venues des boutons ou du PC. Allouee statiquement
 * (CDC ENF-101 : aucune allocation dynamique apres l'initialisation). */
static QueueHandle_t s_file_commandes = NULL;
static StaticQueue_t s_file_memoire;
static uint8_t       s_file_stockage[AIRC_SOL_CMD_FILE_TAILLE * sizeof(uint8_t)];

/* ===========================================================================
 *  Contexte d'analyse d'UN paquet radio
 * ========================================================================= */

typedef struct {
    const uint8_t *paquet;
    size_t         taille_paquet;

    /* Trames relayables, mises de cote le temps d'emettre la trame LIEN qui
     * les precede. Leur total ne peut pas depasser la taille du paquet :
     * chacune est, par construction, une sous-chaine distincte de celui-ci. */
    uint8_t  staging[AIRC_RADIO_PAQUET_MAX];
    uint16_t debut[AIRC_RELAIS_MAX_TRAMES];
    uint16_t longueur[AIRC_RELAIS_MAX_TRAMES];
    size_t   staging_n;
    uint8_t  nb_relayees;

    uint16_t pertes_paquet;
    uint16_t sequence_reference;
    bool     sequence_vue;
    bool     relais_infidele;
    bool     endormissement;
    bool     debordement_staging;

    /* Ce que le paquet apprend sur le vehicule — publie APRES l'analyse, en
     * une seule section critique. */
    bool     maj_vitesse;
    int32_t  vitesse_sol_mms;
    uint16_t vitesse_qualite;

    /* ⚠️ La qualite GNSS a son PROPRE drapeau, et ce n'est pas un detail
       (defaut D2/D3). Elle voyage dans la trame FROID — elle ne change pas 25
       fois par seconde — alors que la vitesse arrive par la trame CHAUD. Les
       publier ensemble ferait ecrire « 0 satellite » a chaque trame rapide,
       c'est-a-dire une mesure fausse a 25 Hz. */
    bool     maj_qualite_gnss;
    uint8_t  gnss_nsat;
    uint8_t  gnss_fix;

    /* Position — defaut D3. Elle arrive par CHAUD (25 Hz) et par FROID (5 Hz,
       et toutes les 5 s en BALISE ou c'est la seule trame emise). */
    bool     maj_position;
    int32_t  latitude_udeg;
    int32_t  longitude_udeg;

    bool     maj_etat;
    uint8_t  etat_code;

    bool     maj_evt;
    uint8_t  evt_type;
    uint8_t  evt_gravite;
    /* Cause du defaut (masque AIRC_DEF_*), portee par `valeur_a`. Sans elle
       la station ne peut afficher que « DEFAUT SYS », pour huit causes. */
    int32_t  evt_valeur_a;

    bool     maj_entete;
    uint16_t version_format;
    uint8_t  mode_radio_declare;
} CtxPaquet;

/* ---------------------------------------------------------------------------
 *  Rappel de l'analyseur radio — appele UNE FOIS PAR TRAME VALIDE
 *
 *  Tout ce qui est fait ici l'est sur une trame dont le CRC16 est bon. Une
 *  trame rejetee n'atteint jamais cette fonction : c'est la definition meme
 *  du « rejet sans effet de bord » d'EF-501.
 * ------------------------------------------------------------------------- */
static void sur_trame_radio(const AircTrame *trame, AircResultat resultat,
                            void *contexte)
{
    CtxPaquet *ctx = (CtxPaquet *)contexte;
    if (ctx == NULL || trame == NULL) { return; }

    /* --- 1. comptabilite de transport, avant tout contenu ---------------- */
    ctx->pertes_paquet = (uint16_t)(ctx->pertes_paquet
        + airc_suivi_note_trame(&s_suivi, trame->sequence,
                                (uint16_t)AIRC_SOL_SAUT_SEQUENCE_MAX));
    ctx->sequence_reference = trame->sequence;
    ctx->sequence_vue       = true;

    /* --- 2. relais vers le PC, a l'identique ----------------------------- */
    if (ctx->nb_relayees >= AIRC_RELAIS_MAX_TRAMES
        || ctx->staging_n >= sizeof ctx->staging) {
        ctx->debordement_staging = true;
    } else {
        size_t n = 0;
        const int verdict = airc_relais_preparer(
            trame, ctx->paquet, ctx->taille_paquet,
            ctx->staging + ctx->staging_n,
            sizeof ctx->staging - ctx->staging_n, &n);

        if (verdict == AIRC_RELAIS_FIDELE) {
            ctx->debut[ctx->nb_relayees]    = (uint16_t)ctx->staging_n;
            ctx->longueur[ctx->nb_relayees] = (uint16_t)n;
            ctx->nb_relayees++;
            ctx->staging_n += n;
        } else {
            /* Le re-encodage differe de ce qui a ete recu, ou n'a pas abouti.
               On ne relaie PAS : une trame alteree mais bien formee est
               indetectable en aval. Voir relais.h. */
            ctx->relais_infidele = true;
            s_cumuls.relais_non_fideles++;
        }
    }

    /* --- 3. charges RADIO condensees — defauts D2 et D3 -------------------- *
     *  ⚠️ CHAUD (0x20) et FROID (0x21) ont une charge LIBRE dans le protocole :
     *  `airc_decoder` rend donc AIRC_TYPE_INCONNU et laisse les octets bruts.
     *  Ce n'est PAS une erreur (CDC EX-01) — mais ce sont les deux seules
     *  trames que le vehicule emet en continu, et cet ecran-ci ne les lisait
     *  pas : il attendait AIRC_T_GNSS et AIRC_T_SYS, qui ne passent jamais par
     *  la radio. La station affichait donc une vitesse et un etat qui ne
     *  venaient de nulle part.
     *  Le decodage passe par `firmware/commun/`, jamais par un cast : ces
     *  octets sortent d'un canal radio bruite, ils sont traites comme hostiles.
     *  ⚠️ Une charge trop COURTE est refusee (le deserialiseur rend
     *  AIRC_LONGUEUR_INVALIDE) : on n'affiche rien plutot qu'une position
     *  completee par des zeros.                                              */
    if (trame->type == (uint8_t)AIRC_T_CHAUD) {
        AircChaud c;
        if (airc_deserialiser_chaud(trame->u.brut, trame->longueur_charge, &c)
            == AIRC_OK) {
            ctx->maj_vitesse     = true;
            /* cm/s -> mm/s : l'ecran et la trame LIEN raisonnent en mm/s. La
               resolution perdue l'a ete a l'emission, pas ici. */
            ctx->vitesse_sol_mms = (int32_t)c.vitesse_sol_cms * 10;
            ctx->vitesse_qualite = c.drapeaux_qualite;
            ctx->maj_position    = true;
            ctx->latitude_udeg   = c.latitude_udeg;
            ctx->longitude_udeg  = c.longitude_udeg;
        }
        return;
    }
    if (trame->type == (uint8_t)AIRC_T_FROID) {
        AircFroid f;
        if (airc_deserialiser_froid(trame->u.brut, trame->longueur_charge, &f)
            == AIRC_OK) {
            ctx->maj_etat         = true;
            ctx->etat_code        = f.etat;
            ctx->maj_qualite_gnss = true;
            ctx->gnss_nsat        = f.nb_satellites;
            ctx->gnss_fix         = f.type_fix;
            /* ⚠️ Defaut D3 : en BALISE, c'est la SEULE trame emise, et la
               position qu'elle porte est tout ce qui permet de retrouver la
               voiture. `type_fix == 0` signifie « pas de position » : on ne
               publie alors PAS de coordonnees, plutot que d'afficher 0,0. */
            if (f.type_fix != 0u) {
                ctx->maj_position   = true;
                ctx->latitude_udeg  = f.latitude_udeg;
                ctx->longitude_udeg = f.longitude_udeg;
            }
        }
        return;
    }

    /* --- 4. lecture du contenu structure, pour l'ecran local --------------- *
     *  Uniquement sur AIRC_OK : AIRC_TYPE_INCONNU signifie que ce firmware ne
     *  connait pas la structure de la charge. Elle transite vers le PC, elle
     *  n'est pas interpretee ici (CDC EX-01, EF-951).                        */
    if (resultat != AIRC_OK) { return; }

    switch (trame->type) {
        case AIRC_T_GNSS:
            ctx->maj_vitesse     = true;
            ctx->vitesse_sol_mms = airc_vitesse_horizontale_mms(
                                        trame->u.gnss.vitesse_nord_mms,
                                        trame->u.gnss.vitesse_est_mms);
            ctx->vitesse_qualite = trame->u.gnss.drapeaux_qualite;
            /* Une trame GNSS complete porte les deux : vitesse ET qualite. */
            ctx->maj_qualite_gnss = true;
            ctx->gnss_nsat       = trame->u.gnss.nb_satellites;
            ctx->gnss_fix        = trame->u.gnss.type_fix;
            break;

        case AIRC_T_SYS:
            ctx->maj_etat  = true;
            ctx->etat_code = trame->u.sys.etat;
            break;

        case AIRC_T_BATTEMENT:
            ctx->maj_etat  = true;
            ctx->etat_code = trame->u.battement.etat_systeme;
            break;

        case AIRC_T_EVT:
            ctx->maj_evt     = true;
            ctx->evt_type    = trame->u.evenement.type;
            ctx->evt_gravite = trame->u.evenement.gravite;
            ctx->evt_valeur_a = trame->u.evenement.valeur_a;
            if (trame->u.evenement.type == AIRC_EVT_ENDORMISSEMENT) {
                /* CDC EF-255 : le vehicule PREVIENT avant de dormir. Le
                   silence qui suit n'est pas une panne. */
                ctx->endormissement = true;
            }
            break;

        case AIRC_T_HDR:
            ctx->maj_entete         = true;
            ctx->version_format     = trame->u.entete.version_format;
            ctx->mode_radio_declare = trame->u.entete.mode_radio;
            break;

        default:
            /* Types connus mais sans effet sur l'affichage local (ACC, GYR,
               MAG, ENV, PIED, CAL...). Ils sont relayes, c'est tout. */
            break;
    }
}

/* ---------------------------------------------------------------------------
 *  Emission de la trame LIEN — EF-309, EF-502
 * ------------------------------------------------------------------------- */
static void emettre_lien(const CtxPaquet *ctx, const AircMesureRadio *mesure,
                         uint64_t t_reception_us, size_t longueur_paquet,
                         bool crc_lora_faux, bool silence, uint32_t silence_ms)
{
    AircLienEtat lien;
    memset(&lien, 0, sizeof lien);

    const uint32_t blocs_perdus = airc_pont_blocs_perdus();

    lien.drapeaux = 0u;
    if (silence)                    { lien.drapeaux |= AIRC_LIEN_D_SILENCE; }
    if (s_suivi.endormissement_annonce) {
                                      lien.drapeaux |= AIRC_LIEN_D_ENDORMISSEMENT; }
    if (!s_mode_verrouille)         { lien.drapeaux |= AIRC_LIEN_D_BALAYAGE; }
    if (ctx->relais_infidele || ctx->debordement_staging) {
                                      lien.drapeaux |= AIRC_LIEN_D_RELAIS_INFIDELE; }
    if (blocs_perdus != s_cumuls.blocs_usb_perdus_precedent) {
                                      lien.drapeaux |= AIRC_LIEN_D_PONT_SATURE; }
    if (crc_lora_faux)              { lien.drapeaux |= AIRC_LIEN_D_CRC_LORA; }
    if (s_emission.actif)           { lien.drapeaux |= AIRC_LIEN_D_EMISSION; }
    s_cumuls.blocs_usb_perdus_precedent = blocs_perdus;

    lien.mode_radio_actif    = airc_radio_mode();
    lien.nb_trames_relayees  = ctx->nb_relayees;
    lien.t_reception_us      = t_reception_us;
    lien.rssi_ddbm           = (mesure != NULL) ? mesure->rssi_ddbm
                                                : AIRC_LIEN_RSSI_INDISPONIBLE;
    lien.snr_ddb             = (mesure != NULL) ? mesure->snr_ddb
                                                : AIRC_LIEN_SNR_INDISPONIBLE;
    lien.erreur_frequence_hz = (mesure != NULL) ? mesure->erreur_frequence_hz : 0;
    lien.longueur_paquet     = (uint16_t)longueur_paquet;
    lien.sequence_reference  = ctx->sequence_vue ? ctx->sequence_reference
                                                 : s_suivi.derniere_sequence;
    lien.pertes_paquet       = ctx->pertes_paquet;
    lien.silence_ms          = silence_ms;

    lien.cumul_paquets            = s_suivi.cumul_paquets;
    lien.cumul_paquets_muets      = s_suivi.cumul_paquets_muets;
    lien.cumul_trames_ok          = s_cumuls.trames_ok;
    lien.cumul_type_inconnu       = s_cumuls.type_inconnu;
    lien.cumul_crc_faux           = s_cumuls.crc_faux;
    lien.cumul_crc_lora           = s_cumuls.crc_lora;
    lien.cumul_malformees         = s_cumuls.malformees;
    lien.cumul_resync             = s_cumuls.resync;
    lien.cumul_octets_rejetes     = s_cumuls.octets_rejetes;
    lien.cumul_pertes_sequence    = s_suivi.cumul_pertes_sequence;
    lien.cumul_sauts_ignores      = s_suivi.cumul_sauts_ignores;
    lien.cumul_relais_non_fideles = s_cumuls.relais_non_fideles;
    lien.cumul_blocs_usb_perdus   = blocs_perdus;
    lien.cumul_erreurs_radio      = airc_radio_erreurs();
    lien.cumul_commandes_emises   = s_cumuls.cmd_emises;
    lien.cumul_cmd_refusees       = s_cumuls.cmd_refusees;
    lien.cumul_pont_troncatures   = airc_pont_troncatures();
    lien.cumul_pont_erreurs_encodage = airc_pont_erreurs_encodage();

    /* La date de depot sur le pont USB est prise ICI, au plus pres de
       l'ecriture : c'est ce qui mesure le temps propre de la station, celui
       que le PC ne peut pas voir depuis sa propre horloge. */
    lien.d_traitement_us = (uint32_t)(maintenant_us() - t_reception_us);

    uint8_t charge[AIRC_LIEN_TAILLE_CHARGE];
    if (airc_lien_serialiser(&lien, charge, sizeof charge) == 0u) { return; }

    /* ⚠️ Le numero de sequence de la trame LIEN est celui de la trame
       vehicule qu'elle decrit — et non un compteur propre a la station.
       Raison : le PC deduit le taux de perte des SAUTS de sequence sur le
       flux qu'il recoit (pc/ingest.py, SuiviLien). Un compteur station
       intercale creerait des sauts artificiels, donc un taux de perte faux
       sur un canal qui va bien. Avec ce choix, la trame LIEN produit au pire
       un doublon de sequence, qui est compte comme tel et n'invente aucune
       perte. */
    const int n = airc_encoder((uint8_t)AIRC_T_LIEN, lien.sequence_reference,
                               charge, (uint8_t)AIRC_LIEN_TAILLE_CHARGE,
                               s_trame_lien, sizeof s_trame_lien);
    if (n <= 0) { return; }

    (void)airc_pont_emettre(s_trame_lien, (size_t)n);
}

/* ---------------------------------------------------------------------------
 *  Publication de ce que le paquet a appris — une seule section critique
 * ------------------------------------------------------------------------- */
static void publier_etat(const CtxPaquet *ctx, const AircMesureRadio *mesure,
                         uint64_t t_us, bool silence, uint32_t silence_ms)
{
    AircInstantane *e = airc_etat_verrouiller();

    if (ctx->maj_vitesse) {
        e->vitesse_connue   = true;
        e->vitesse_sol_mms  = ctx->vitesse_sol_mms;
        e->vitesse_qualite  = ctx->vitesse_qualite;
        e->t_vitesse_us     = t_us;
    }
    if (ctx->maj_qualite_gnss) {
        /* Separee de la vitesse : voir CtxPaquet. Une trame CHAUD ne dit rien
           du nombre de satellites, et « rien » ne doit pas s'ecrire « 0 ». */
        e->gnss_nsat = ctx->gnss_nsat;
        e->gnss_fix  = ctx->gnss_fix;
    }
    if (ctx->maj_etat) {
        e->etat_connu = true;
        e->etat_code  = ctx->etat_code;
        e->t_etat_us  = t_us;
    }
    if (ctx->maj_position) {          /* defaut D3 */
        e->position_connue = true;
        e->latitude_udeg   = ctx->latitude_udeg;
        e->longitude_udeg  = ctx->longitude_udeg;
        e->t_position_us   = t_us;
    }
    if (ctx->maj_evt) {
        e->evt_connu   = true;
        e->evt_type    = ctx->evt_type;
        e->evt_gravite = ctx->evt_gravite;
        e->evt_valeur_a = ctx->evt_valeur_a;
        e->t_evt_us    = t_us;
    }
    if (ctx->maj_entete) {
        e->entete_connue      = true;
        e->version_format     = ctx->version_format;
        e->mode_radio_declare = ctx->mode_radio_declare;
    }
    if (ctx->sequence_vue) {
        e->sequence_connue   = true;
        e->derniere_sequence = ctx->sequence_reference;
    }

    if (mesure != NULL) {
        e->lien_mesure_connue = true;
        e->rssi_ddbm          = mesure->rssi_ddbm;
        e->snr_ddb            = mesure->snr_ddb;
    }
    e->mode_radio_actif        = airc_radio_mode();
    e->balayage                = !s_mode_verrouille;
    e->silence                 = silence;
    e->silence_ms              = silence_ms;
    e->endormissement          = s_suivi.endormissement_annonce;
    e->cumul_paquets           = s_suivi.cumul_paquets;
    e->cumul_trames            = s_suivi.cumul_trames;
    e->cumul_pertes_sequence   = s_suivi.cumul_pertes_sequence;
    e->cumul_crc_faux          = s_cumuls.crc_faux;
    e->cumul_crc_lora          = s_cumuls.crc_lora;
    e->cumul_relais_non_fideles = s_cumuls.relais_non_fideles;
    e->cumul_blocs_usb_perdus  = airc_pont_blocs_perdus();
    e->cumul_erreurs_radio     = airc_radio_erreurs();

    airc_etat_liberer();
}

/* ---------------------------------------------------------------------------
 *  Traitement complet d'un paquet radio
 * ------------------------------------------------------------------------- */
static void traiter_paquet(const uint8_t *paquet, size_t n,
                           const AircMesureRadio *mesure, bool crc_lora_faux,
                           uint64_t t_reception_us)
{
    static CtxPaquet ctx;   /* statique : 300 octets qui n'ont rien a faire
                               sur la pile d'une tache temps reel */
    memset(&ctx, 0, sizeof ctx);
    ctx.paquet        = paquet;
    ctx.taille_paquet = n;

    if (!crc_lora_faux && n > 0u) {
        /* Analyseur remis a neuf : voir l'avertissement en tete de fichier. */
        airc_analyseur_init(&s_analyseur_radio);
        airc_analyseur_alimenter(&s_analyseur_radio, paquet, n,
                                 sur_trame_radio, &ctx);

        s_cumuls.trames_ok      += s_analyseur_radio.nb_trames_ok;
        s_cumuls.type_inconnu   += s_analyseur_radio.nb_type_inconnu;
        s_cumuls.crc_faux       += s_analyseur_radio.nb_crc_faux;
        s_cumuls.malformees     += s_analyseur_radio.nb_malformees;
        s_cumuls.resync         += s_analyseur_radio.nb_resync;
        s_cumuls.octets_rejetes += s_analyseur_radio.nb_octets_rejetes;
    } else {
        s_cumuls.crc_lora++;
    }

    /* Un paquet dont rien n'a pu etre tire est compte comme MUET : le modem a
       entendu quelque chose, l'analyseur n'en a rien tire. Cette distinction
       separe « pas de lien » de « lien present mais inexploitable ». */
    airc_suivi_note_paquet(&s_suivi, t_reception_us, ctx.nb_relayees);

    /* L'ordre compte : `note_paquet` efface l'annonce d'endormissement (toute
       trame recue constate le reveil). Si CE paquet contient l'annonce, elle
       doit etre posee APRES. */
    if (ctx.endormissement) {
        airc_suivi_note_endormissement(&s_suivi);
    }

    if (ctx.nb_relayees > 0u) {
        /* Un paquet exploitable verrouille le mode : la station sait
           desormais sur quoi le vehicule emet, et cesse de balayer. */
        s_mode_verrouille = true;
    }

    uint32_t silence_ms = 0;
    const bool silence = airc_suivi_maj_silence(&s_suivi, maintenant_us(),
                                                seuil_silence_ms(), &silence_ms);

    /* 1. la trame LIEN, qui date la reception et decrit le paquet ;
       2. puis les trames du vehicule, telles qu'elles ont ete emises. */
    emettre_lien(&ctx, mesure, t_reception_us, n, crc_lora_faux,
                 silence, silence_ms);

    for (unsigned i = 0; i < ctx.nb_relayees; ++i) {
        (void)airc_pont_emettre(ctx.staging + ctx.debut[i], ctx.longueur[i]);
    }

    publier_etat(&ctx, mesure, t_reception_us, silence, silence_ms);
}

/* ===========================================================================
 *  Voie montante — EF-308
 * ========================================================================= */

/* ⚠️ Une nouvelle commande REMPLACE celle en cours de repetition. C'est le
 *    comportement voulu : si l'operateur demande DESARMER pendant que ARMER
 *    part encore, c'est la derniere intention qui doit atteindre le vehicule.
 *    Les repetitions restantes de la precedente sont abandonnees, et le
 *    compteur `cumul_commandes_emises` de la trame LIEN dit combien de
 *    repetitions sont reellement parties. */
static void demarrer_emission(uint8_t commande)
{
    if (!airc_cmd_valide(commande)) { return; }

    s_emission.actif          = true;
    s_emission.commande       = commande;
    s_emission.id             = s_prochain_id_commande++;
    if (s_prochain_id_commande == 0u) { s_prochain_id_commande = 1u; }
    s_emission.restantes      = (uint8_t)AIRC_SOL_CMD_REPETITIONS;
    s_emission.t_prochaine_us = maintenant_us();
    s_emission.premiere       = true;
    s_emission.mode_precedent = airc_radio_mode();
}

/* Emet une repetition si le moment est venu.
 *
 * ⚠️ REPARTITION SUR LES MODES. Tant que le mode n'est pas verrouille, la
 *    station balaie : une commande emise trois fois de suite partirait trois
 *    fois dans le meme mode, et n'atteindrait pas un vehicule accorde
 *    ailleurs. La regle est donc : en balayage, une repetition par palier de
 *    mode ; en mode verrouille, une repetition par intervalle. */
static void poursuivre_emission(uint64_t t_us)
{
    if (!s_emission.actif) { return; }
    if (t_us < s_emission.t_prochaine_us) { return; }

    const uint8_t mode = airc_radio_mode();
    if (!s_mode_verrouille && !s_emission.premiere
        && mode == s_emission.mode_precedent) {
        return;   /* on attend le palier de mode suivant */
    }

    AircChargeCommande charge_cmd;
    charge_cmd.commande      = s_emission.commande;
    charge_cmd.id_commande   = s_emission.id;
    charge_cmd.t_emission_ms = (uint32_t)(t_us / 1000u);

    uint8_t charge[AIRC_CMD_TAILLE_CHARGE];
    if (airc_cmd_serialiser(&charge_cmd, charge, sizeof charge) == 0u) {
        s_emission.actif = false;
        return;
    }

    const int n = airc_encoder((uint8_t)AIRC_T_CMD_SOL, s_emission.id,
                               charge, (uint8_t)AIRC_CMD_TAILLE_CHARGE,
                               s_trame_cmd, sizeof s_trame_cmd);
    if (n <= 0) {
        s_emission.actif = false;
        return;
    }

    (void)airc_radio_emettre(s_trame_cmd, (size_t)n);
    s_cumuls.cmd_emises++;

    s_emission.premiere       = false;
    s_emission.mode_precedent = mode;
    s_emission.t_prochaine_us = t_us + (uint64_t)AIRC_SOL_CMD_INTERVALLE_MS * 1000u;
    if (s_emission.restantes > 0u) { s_emission.restantes--; }
    if (s_emission.restantes == 0u) { s_emission.actif = false; }

    AircInstantane *e = airc_etat_verrouiller();
    e->cmd_emises     = s_cumuls.cmd_emises;
    e->cmd_derniere   = s_emission.commande;
    e->cmd_dernier_id = s_emission.id;
    e->cmd_en_cours   = s_emission.actif;
    airc_etat_liberer();
}

/* ===========================================================================
 *  Commandes venues du PC par le pont USB
 *
 *  ⚠️ C'est une SECONDE entree hostile. Elle passe par exactement le meme
 *     decodeur que la radio : COBS pour la frontiere de bloc, puis
 *     `airc_analyseur_alimenter` pour la trame. Rien n'est analyse a la main.
 * ========================================================================= */

static void sur_trame_usb(const AircTrame *trame, AircResultat resultat,
                          void *contexte)
{
    (void)contexte;
    if (trame == NULL) { return; }

    /* Le type de commande n'est pas connu du decodeur commun : il ressort en
       AIRC_TYPE_INCONNU avec sa charge brute. C'est le comportement prevu par
       CDC EX-01, et c'est ce qui permet d'ajouter ce type sans toucher au
       noyau partage. */
    if (trame->type != (uint8_t)AIRC_T_CMD_SOL) {
        s_cumuls.cmd_refusees++;
        return;
    }
    if (resultat != AIRC_TYPE_INCONNU && resultat != AIRC_OK) {
        s_cumuls.cmd_refusees++;
        return;
    }

    AircChargeCommande cmd;
    if (!airc_cmd_deserialiser(trame->u.brut, trame->longueur_charge, &cmd)) {
        /* Version de charge inconnue, taille fausse, code de commande hors
           enumeration : on REFUSE. Une commande a moitie comprise ne
           s'execute pas « au mieux ». */
        s_cumuls.cmd_refusees++;
        return;
    }

    if (s_file_commandes != NULL) {
        const uint8_t c = cmd.commande;
        if (xQueueSend(s_file_commandes, &c, 0) != pdTRUE) {
            s_cumuls.cmd_refusees++;
        }
    }
}

static void sur_bloc_usb(const uint8_t *bloc, size_t n, void *contexte)
{
    (void)contexte;
    airc_analyseur_alimenter(&s_analyseur_usb, bloc, n, sur_trame_usb, NULL);
}

static void lire_pont_usb(void)
{
    for (;;) {
        const size_t n = airc_pont_lire(s_tampon_usb, sizeof s_tampon_usb);
        if (n == 0u) { return; }
        airc_cobs_decodeur_alimenter(&s_cobs_usb, s_tampon_usb, n,
                                     sur_bloc_usb, NULL);
        if (n < sizeof s_tampon_usb) { return; }
    }
}

/* ===========================================================================
 *  Balayage des modes — voir config_sol.h §1
 * ========================================================================= */
static void entretenir_balayage(uint64_t t_us, uint32_t silence_ms)
{
    if (s_suivi.endormissement_annonce) {
        /* EF-255 : le vehicule dort et l'a dit. Balayer serait chercher une
           panne qui n'existe pas — et perdre le mode ou il se reveillera. */
        return;
    }
    if (silence_ms < AIRC_SOL_BALAYAGE_APRES_MS) { return; }

    if (s_mode_verrouille) {
        /* Le verrouillage ne survit pas a un silence prolonge : le vehicule a
           pu changer de mode (EF-302c : BALISE s'active automatiquement a
           l'arret prolonge). */
        s_mode_verrouille     = false;
        s_t_dernier_palier_us = t_us;
        return;
    }

    if ((t_us - s_t_dernier_palier_us) / 1000u < AIRC_SOL_BALAYAGE_PALIER_MS) {
        return;
    }
    s_t_dernier_palier_us = t_us;

    const uint8_t suivant = (uint8_t)((airc_radio_mode() + 1u) % AIRC_MODE_NB);
    const int16_t st = airc_radio_appliquer_mode(suivant);

    AircInstantane *e = airc_etat_verrouiller();
    e->mode_radio_actif    = airc_radio_mode();
    e->balayage            = true;
    e->radio_en_defaut     = (st != 0);
    e->radio_code_defaut   = st;
    e->cumul_erreurs_radio = airc_radio_erreurs();
    airc_etat_liberer();
}

/* ===========================================================================
 *  Tache de reception — coeur 1
 * ========================================================================= */

static void tache_reception(void *arg)
{
    (void)arg;

    bool     radio_ok = (airc_radio_init((uint8_t)AIRC_SOL_MODE_DEFAUT) == 0);
    uint64_t t_prochain_essai_us = maintenant_us() + 5000000ull;

    {
        AircInstantane *e = airc_etat_verrouiller();
        e->radio_en_defaut  = !radio_ok;
        e->mode_radio_actif = airc_radio_mode();
        e->balayage         = true;   /* rien n'est encore verrouille */
        airc_etat_liberer();
    }
    /* ⚠️ Aucun acces a l'ecran depuis cette tache : l'OLED appartient a la
       tache de presentation, sur l'autre coeur. Deux taches sur le meme bus
       I2C sans arbitrage produiraient un affichage corrompu, et pire, une
       attente imprevisible sur le chemin de reception. La panne radio est
       PUBLIEE ; c'est l'autre tache qui l'affiche. */

    s_t_dernier_palier_us = maintenant_us();

    for (;;) {
        if (!radio_ok) {
            /* Mode degrade ANNONCE (CDC ENF-306) : la station reste vivante,
               affiche la panne, et retente. Une station morte n'apprend rien
               a personne. */
            const uint64_t t = maintenant_us();
            if (t >= t_prochain_essai_us) {
                t_prochain_essai_us = t + 5000000ull;
                const int16_t st = airc_radio_init((uint8_t)AIRC_SOL_MODE_DEFAUT);
                radio_ok = (st == 0);
                AircInstantane *e = airc_etat_verrouiller();
                e->radio_en_defaut   = !radio_ok;
                e->radio_code_defaut = st;
                airc_etat_liberer();
            }
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* Reveil immediat sur DIO1, sinon expiration periodique pour le
           silence, le balayage et la voie montante. */
        const bool paquet = airc_radio_attendre(AIRC_SOL_RECEPTION_REVEIL_MS);

        if (paquet) {
            /* Horodatage AU PLUS TOT : c'est ce qui donne un sens a la mesure
               de latence du lien (EF-502). */
            const uint64_t t_reception_us = maintenant_us();

            AircMesureRadio mesure;
            memset(&mesure, 0, sizeof mesure);
            size_t n = 0;
            const int16_t st = airc_radio_lire(s_paquet, sizeof s_paquet,
                                               &n, &mesure);
            traiter_paquet(s_paquet, n, &mesure, (st != 0), t_reception_us);
        }

        const uint64_t t_us = maintenant_us();

        /* Silence et balayage sont reevalues meme sans paquet : c'est
           precisement l'absence de paquet qu'il s'agit de detecter. */
        uint32_t silence_ms = 0;
        const bool silence = airc_suivi_maj_silence(&s_suivi, t_us,
                                                    seuil_silence_ms(),
                                                    &silence_ms);
        {
            AircInstantane *e = airc_etat_verrouiller();
            e->silence       = silence;
            e->silence_ms    = silence_ms;
            e->endormissement = s_suivi.endormissement_annonce;
            airc_etat_liberer();
        }

        entretenir_balayage(t_us, silence_ms);

        /* Commandes : boutons (tache d'affichage) et PC (pont USB). */
        lire_pont_usb();

        uint8_t commande = 0;
        while (s_file_commandes != NULL
               && xQueueReceive(s_file_commandes, &commande, 0) == pdTRUE) {
            demarrer_emission(commande);
        }
        poursuivre_emission(t_us);
    }
}

/* ===========================================================================
 *  Tache de presentation — coeur 0
 * ========================================================================= */

static bool lire_bouton(int broche)
{
    if (broche < 0) { return false; }
    const int niveau = digitalRead(broche);
#if AIRC_SOL_BOUTON_ACTIF_BAS
    return niveau == LOW;
#else
    return niveau == HIGH;
#endif
}

static void tache_presentation(void *arg)
{
    (void)arg;

    static const int k_broches[AIRC_BTN_NB] = {
        AIRC_SOL_BROCHE_BOUTON_PRINCIPAL,
        AIRC_SOL_BROCHE_BOUTON_MARQUE,
        AIRC_SOL_BROCHE_BOUTON_RESUME,
    };
    bool presents[AIRC_BTN_NB];
    bool appuyes[AIRC_BTN_NB];

    for (unsigned i = 0; i < (unsigned)AIRC_BTN_NB; ++i) {
        presents[i] = (k_broches[i] >= 0);
        if (presents[i]) {
#if AIRC_SOL_BOUTON_ACTIF_BAS
            pinMode(k_broches[i], INPUT_PULLUP);
#else
            pinMode(k_broches[i], INPUT_PULLDOWN);
#endif
        }
        appuyes[i] = lire_bouton(k_broches[i]);
    }

    static AircConsole console;
    airc_console_init(&console, presents, appuyes, maintenant_us());

    static AircEcranTexte ecran;
    static AircInstantane instantane;

    uint64_t t_prochain_affichage_us = 0;

    for (;;) {
        const uint64_t t_us = maintenant_us();

        /* --- boutons ---------------------------------------------------- */
        for (unsigned i = 0; i < (unsigned)AIRC_BTN_NB; ++i) {
            appuyes[i] = lire_bouton(k_broches[i]);
        }
        airc_console_scruter(&console, appuyes, t_us);

        for (;;) {
            const uint8_t cmd = airc_console_retirer(&console);
            if (cmd == (uint8_t)AIRC_CMD_AUCUNE) { break; }
            if (s_file_commandes != NULL) {
                (void)xQueueSend(s_file_commandes, &cmd, 0);
            }
        }

        /* L'ecran doit refleter la proposition d'armement en attente : sans
           cela, l'operateur ne saurait pas qu'une question lui est posee. */
        {
            AircInstantane *e = airc_etat_verrouiller();
            e->attente_confirmation = console.attente_confirmation;
            e->commande_proposee    = console.commande_proposee;
            e->bouton_blocages      = console.nb_blocages;
            airc_etat_liberer();
        }

        /* --- ecran ------------------------------------------------------- */
        if (t_us >= t_prochain_affichage_us) {
            t_prochain_affichage_us =
                t_us + (uint64_t)AIRC_SOL_OLED_PERIODE_MS * 1000u;
            airc_etat_lire(&instantane);
            if (instantane.radio_en_defaut) {
                /* Une station qui n'entend rien doit dire POURQUOI, en gros et
                   tout de suite. Le code est celui de RadioLib, tel quel. */
                char detail[AIRC_ECRAN_LARGEUR];
                (void)snprintf(detail, sizeof detail, "SX1262 code %d",
                               (int)instantane.radio_code_defaut);
                airc_affichage_panne("RADIO HS", detail);
            } else {
                airc_presentation_composer(&instantane, t_us, &ecran);
                airc_affichage_tracer(&ecran);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(AIRC_SOL_BOUTON_PERIODE_MS));
    }
}

/* ===========================================================================
 *  Demarrage
 * ========================================================================= */

static StackType_t  s_pile_reception[AIRC_SOL_PILE_RECEPTION / sizeof(StackType_t)];
static StaticTask_t s_tcb_reception;
static StackType_t  s_pile_presentation[AIRC_SOL_PILE_PRESENTATION / sizeof(StackType_t)];
static StaticTask_t s_tcb_presentation;

static void airc_sol_demarrer(void)
{
    memset(&s_cumuls, 0, sizeof s_cumuls);
    memset(&s_emission, 0, sizeof s_emission);

    airc_etat_init();
    airc_suivi_init(&s_suivi);
    airc_analyseur_init(&s_analyseur_radio);
    airc_analyseur_init(&s_analyseur_usb);
    airc_cobs_decodeur_init(&s_cobs_usb);

    airc_pont_init();
    (void)airc_affichage_init();   /* un ecran absent n'arrete pas la station */

    s_file_commandes = xQueueCreateStatic(AIRC_SOL_CMD_FILE_TAILLE,
                                          sizeof(uint8_t),
                                          s_file_stockage, &s_file_memoire);

    /* La tache de presentation demarre EN PREMIER : si la radio refuse de
       s'initialiser, il faut que quelqu'un puisse l'afficher. */
    (void)xTaskCreateStaticPinnedToCore(
        tache_presentation, "airc_ihm",
        sizeof s_pile_presentation / sizeof(StackType_t), NULL,
        AIRC_SOL_PRIO_PRESENTATION, s_pile_presentation, &s_tcb_presentation,
        AIRC_SOL_COEUR_PRESENTATION);

    (void)xTaskCreateStaticPinnedToCore(
        tache_reception, "airc_rx",
        sizeof s_pile_reception / sizeof(StackType_t), NULL,
        AIRC_SOL_PRIO_RECEPTION, s_pile_reception, &s_tcb_reception,
        AIRC_SOL_COEUR_RECEPTION);
}

/* ---------------------------------------------------------------------------
 *  Point d'entree
 *
 *  Le projet compile avec `framework = espidf, arduino`. Selon la
 *  configuration du composant Arduino, le point d'entree est `app_main()` ou
 *  le couple `setup()` / `loop()`. Les deux chemins appellent exactement la
 *  meme fonction : il n'y a pas deux demarrages a maintenir.
 * ------------------------------------------------------------------------- */

#if defined(CONFIG_AUTOSTART_ARDUINO)

void setup(void)
{
    airc_sol_demarrer();
}

void loop(void)
{
    /* Tout le travail est dans les deux taches. La tache Arduino n'a rien a
       faire et rend la main plutot que de tourner a vide. */
    vTaskDelay(pdMS_TO_TICKS(1000));
}

#else

extern "C" void app_main(void)
{
    initArduino();
    airc_sol_demarrer();
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

#endif
