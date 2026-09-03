/* ===========================================================================
 *  AI_RC — mise en forme de l'affichage local : implementation
 *
 *  `snprintf` est utilise ici, et NULLE PART ailleurs dans ce firmware. C'est
 *  volontaire et borne : ce module tourne sur le coeur 0, dans la tache de
 *  presentation, qui a le droit de bloquer (decoupage.md §1). Le chemin de
 *  reception, lui, n'appelle aucun formatage.
 *  ========================================================================= */

#include "presentation.h"

#include <stdio.h>
#include <string.h>

#include "airc_trames.h"
#include "commande_sol.h"
#include "config_sol.h"
#include "radio_sol.h"   /* AIRC_MODE_* — entete pur, testable sur PC */

/* ---------------------------------------------------------------------------
 *  Conversions
 * ------------------------------------------------------------------------- */

uint32_t airc_isqrt64(uint64_t v)
{
    /* Methode par restauration binaire : exacte, sans flottant, sans boucle
       de convergence. 32 iterations au plus. */
    uint64_t reste = v;
    uint64_t res   = 0;
    uint64_t bit   = (uint64_t)1 << 62;

    while (bit > reste) { bit >>= 2; }

    while (bit != 0u) {
        if (reste >= res + bit) {
            reste -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)res;
}

int32_t airc_vitesse_horizontale_mms(int32_t nord_mms, int32_t est_mms)
{
    const int64_t n = (int64_t)nord_mms;
    const int64_t e = (int64_t)est_mms;
    const uint64_t carre = (uint64_t)(n * n) + (uint64_t)(e * e);
    /* n et e tiennent sur 32 bits signes : n*n <= 4,6e18 en valeur absolue ne
       deborde pas un int64 (max 9,2e18), et la somme des deux carres non plus
       en non signe (max 1,8e19). Aucun ecretage n'est donc necessaire. */
    return (int32_t)airc_isqrt64(carre);
}

int32_t airc_mms_vers_kmh_x10(int32_t mms)
{
    const int64_t v = ((int64_t)mms * 36) / 1000;
    return (int32_t)v;
}

const char *airc_nom_evenement(uint8_t type)
{
    switch (type) {
        case AIRC_EVT_DEBUT_RUN:         return "DEBUT RUN";
        case AIRC_EVT_FIN_RUN:           return "FIN RUN";
        case AIRC_EVT_IMPACT:            return "IMPACT";
        case AIRC_EVT_DECOLLAGE:         return "DECOLLAGE";
        case AIRC_EVT_ATTERRISSAGE:      return "ATTERRIS.";
        case AIRC_EVT_TONNEAU:           return "TONNEAU";
        case AIRC_EVT_ECRETAGE:          return "ECRETAGE";
        case AIRC_EVT_FIX_PERDU:         return "FIX PERDU";
        case AIRC_EVT_DEFAUT_SYS:        return "DEFAUT SYS";
        case AIRC_EVT_MARQUE:            return "MARQUE";
        case AIRC_EVT_CHANGE_ETAT:       return "ETAT";
        case AIRC_EVT_ENDORMISSEMENT:    return "SOMMEIL";
        case AIRC_EVT_ENCOCHE_PUISSANCE: return "ENCOCHE P";
        default:                         return "EVT?";
    }
}

const char *airc_nom_mode_radio(uint8_t mode)
{
    switch (mode) {
        case 0u: return "CLA";   /* CLASSIQUE — EF-302a */
        case 1u: return "MAX";   /* EF-302b */
        case 2u: return "BAL";   /* BALISE — EF-302c */
        default: return "MOD?";
    }
}

/* ---------------------------------------------------------------------------
 *  Aides de mise en forme
 * ------------------------------------------------------------------------- */

/* Age en millisecondes, sature. Rend 0 si la date est dans le futur (ce qui
 * ne peut arriver qu'entre deux lectures non atomiques : on prefere 0 a un
 * age gigantesque par soustraction non signee). */
static uint32_t age_ms(uint64_t t_us, uint64_t t_ref_us)
{
    if (t_us <= t_ref_us) { return 0; }
    const uint64_t d = (t_us - t_ref_us) / 1000u;
    return (d > 0xFFFFFFFFull) ? 0xFFFFFFFFu : (uint32_t)d;
}

/* Compteur abrege sur QUATRE caracteres au plus : 9999, 999k, 999M, 4G.
 *
 * ⚠️ Le premier jet bornait le suffixe 'k' a 9999k (5 caracteres) : sur la
 *    ligne mode+compteurs, trois compteurs a 5 caracteres plus leurs libelles
 *    depassaient les 21 colonnes de l'ecran — une ligne qui deborde, trouvee
 *    a l'audit ECRAN.md. Chaque palier est donc borne pour que le NOMBRE
 *    figurant avant le suffixe ne depasse jamais trois chiffres, ce qui gele
 *    la largeur maximale a quatre caracteres, suffixe compris. Un compteur
 *    tronque par le formatage serait un compteur faux : ce n'est pas une
 *    troncature, c'est un ARRONDI EXPLICITE porte par le suffixe. */
static void compteur_court(uint32_t v, char *buf, size_t n)
{
    if (v < 10000u) {
        (void)snprintf(buf, n, "%lu", (unsigned long)v);
    } else if (v < 1000000u) {
        (void)snprintf(buf, n, "%luk", (unsigned long)(v / 1000u));
    } else if (v < 1000000000u) {
        (void)snprintf(buf, n, "%luM", (unsigned long)(v / 1000000u));
    } else {
        (void)snprintf(buf, n, "%luG", (unsigned long)(v / 1000000000u));
    }
}

/* Borne une valeur pour l'AFFICHAGE seulement.
 *
 * ⚠️ CDC ENF-301 : la donnee brute n'est jamais bornee dans le chemin
 *    d'acquisition. Ici on n'est pas dans ce chemin : la valeur relayee au PC
 *    dans la trame LIEN est intacte. Borner sert uniquement a garantir la
 *    largeur du texte — un RSSI de -3000 dBm n'existe pas, mais s'il arrivait
 *    il ne doit pas decaler la ligne. */
static int borner_affichage(int v, int mini, int maxi)
{
    if (v < mini) { return mini; }
    if (v > maxi) { return maxi; }
    return v;
}

/* Meme role que borner_affichage(), en 32 bits explicites : les coordonnees
 * GNSS et la vitesse sont des int32_t, et `int` n'est garanti que 16 bits par
 * la norme C — le distinguer evite une dependance silencieuse a la plate-
 * forme. */
static int32_t borner_i32(int32_t v, int32_t mini, int32_t maxi)
{
    if (v < mini) { return mini; }
    if (v > maxi) { return maxi; }
    return v;
}

/* Niveau de la barre de qualite de LIEN, 0 (creuse) a 5 (pleine) — ECRAN.md
 * §4. `marge = RSSI mesure - plancher de sensibilite du mode actif` : le
 * meme RSSI vaut un niveau different en BALISE (SF9, tres sensible) qu'en
 * CLASSIQUE, ce qu'un seuil fixe en dBm ignorerait.
 *
 * ⚠️ CECI EST UN RACCOURCI VISUEL, PAS UNE MESURE. Le dBm exact reste affiche
 *    en texte a cote, sur la ligne RSSI/SNR : cette fonction ne fait que
 *    classer cette meme valeur pour qu'une forme se lise sans etre lue. Les
 *    seuils de marge (config_sol.h) sont PROPOSES, PAS MESURES (ECRAN.md
 *    §4/§7) — a ajuster sur des sessions reelles. */
static uint8_t niveau_signal(int rssi_dbm, uint8_t mode_radio_actif)
{
    int plancher_dbm;
    switch (mode_radio_actif) {
        case (uint8_t)AIRC_MODE_CLASSIQUE: plancher_dbm = AIRC_SOL_LIEN_PLANCHER_CLA_DBM; break;
        case (uint8_t)AIRC_MODE_MAX:       plancher_dbm = AIRC_SOL_LIEN_PLANCHER_MAX_DBM; break;
        case (uint8_t)AIRC_MODE_BALISE:    plancher_dbm = AIRC_SOL_LIEN_PLANCHER_BAL_DBM; break;
        /* Mode non reconnu (protocole futur, EF-312) : voir config_sol.h —
           le plancher le moins sensible est l'estimation la moins flatteuse. */
        default:                          plancher_dbm = AIRC_SOL_LIEN_PLANCHER_CLA_DBM; break;
    }
    const int marge = rssi_dbm - plancher_dbm;
    if (marge >= AIRC_SOL_LIEN_MARGE_5_DB) { return 5u; }
    if (marge >= AIRC_SOL_LIEN_MARGE_4_DB) { return 4u; }
    if (marge >= AIRC_SOL_LIEN_MARGE_3_DB) { return 3u; }
    if (marge >= AIRC_SOL_LIEN_MARGE_2_DB) { return 2u; }
    if (marge >= AIRC_SOL_LIEN_MARGE_1_DB) { return 1u; }
    return 0u;
}

/* Duree en secondes avec un chiffre apres la virgule, saturee a 999,9 s. */
static void duree_courte(uint32_t ms, char *buf, size_t n)
{
    if (ms > 999900u) {
        (void)snprintf(buf, n, ">999s");
        return;
    }
    (void)snprintf(buf, n, "%lu.%lus",
                   (unsigned long)(ms / 1000u),
                   (unsigned long)((ms % 1000u) / 100u));
}

/* Une coordonnee en microdegres, ecrite avec CINQ decimales — defaut D3.
 *
 * ⚠️ Cinq decimales valent 1,1 m au sol : c'est la precision qui sert a
 * marcher vers une voiture, et deux coordonnees a cette precision tiennent
 * ensemble dans les 21 colonnes de l'ecran. La sixieme decimale, elle, part
 * intacte au PC dans la trame relayee (ENF-301 : rien n'est perdu, seule la
 * PRESENTATION choisit). La troncature — et non l'arrondi — est faite
 * symetriquement autour de zero, pour que -0,000004 s'affiche -0.00000 et
 * jamais 0.00000 avec un signe perdu. */
static void position_courte(int32_t udeg, char *buf, size_t n)
{
    const char *signe = (udeg < 0) ? "-" : "";
    /* Passage par uint32 : -2 147 483 648 n'a pas d'oppose en int32. Une
       latitude reelle vaut au plus 90 000 000, mais l'entree vient d'un canal
       radio et n'est bornee que par le CRC. */
    const uint32_t a = (udeg < 0) ? (uint32_t)(-(int64_t)udeg) : (uint32_t)udeg;
    (void)snprintf(buf, n, "%s%lu.%05lu",
                   signe,
                   (unsigned long)(a / 1000000u),
                   (unsigned long)((a % 1000000u) / 10u));
}

/* ---------------------------------------------------------------------------
 *  Composition
 * ------------------------------------------------------------------------- */

void airc_presentation_composer(const AircInstantane *etat, uint64_t t_us,
                                AircEcranTexte *sortie)
{
    if (sortie == NULL) { return; }
    memset(sortie, 0, sizeof *sortie);
    if (etat == NULL) {
        (void)snprintf(sortie->ligne[0], AIRC_ECRAN_LARGEUR, "ETAT ABSENT");
        return;
    }

    /* --- vitesse (nominal, case GRANDE) — calculee ici, ecrite plus bas
     *     seulement si aucun niveau de cascade ne prend sa place. ------- */
    const uint32_t age_vitesse = age_ms(t_us, etat->t_vitesse_us);
    const bool vitesse_fraiche = etat->vitesse_connue
                              && (age_vitesse <= AIRC_SOL_AGE_MAX_VALEUR_MS);
    char vitesse_txt[AIRC_ECRAN_LARGEUR];
    if (vitesse_fraiche) {
        const int32_t  kmh10 = airc_mms_vers_kmh_x10(etat->vitesse_sol_mms);
        /* `vitesse_sol_mms` est une norme, donc positive ou nulle. La garde
           existe quand meme : une trame corrompue ayant passe le CRC ne doit
           pas produire un modulo negatif dans un format non signe. */
        uint32_t k = (kmh10 < 0) ? 0u : (uint32_t)kmh10;
        /* ⚠️ Bornage a l'affichage — audit ECRAN.md : contrairement a
           RSSI/SNR ci-dessous, cette valeur n'etait bornee nulle part avant.
           Une trame corrompue ayant passe le CRC pourrait produire une
           « vitesse » de plusieurs milliers de km/h et deborder les 12
           colonnes du gros caractere, tronquant le chiffre en silence. 999,9
           km/h est deja hors de portee de ce vehicule ; au-dela, le chiffre
           est cape, jamais la mesure relayee au PC (ENF-301). */
        if (k > 9999u) { k = 9999u; }
        /* Un drapeau de qualite leve sur la trame GNSS ne CORRIGE pas la
           valeur (ENF-301) : il l'accompagne. Le « ? » dit a l'operateur que
           le vehicule lui-meme a mis un doute sur ce chiffre. */
        const char *doute = (etat->vitesse_qualite != AIRC_Q_OK) ? "?" : "";
        (void)snprintf(vitesse_txt, sizeof vitesse_txt, "%lu.%lu km/h%s",
                       (unsigned long)(k / 10u), (unsigned long)(k % 10u), doute);
    } else {
        (void)snprintf(vitesse_txt, sizeof vitesse_txt, "---.- km/h");
    }

    /* --- petite 1 (ligne[2]) : RSSI/SNR exacts — EF-309, INCHANGEE quel que
     *     soit l'etat de la zone haute (ECRAN.md : "zone basse inchangee
     *     dans tous les cas"). Calcule aussi rssi_dbm, reutilise plus bas
     *     pour la barre de LIEN nominale. ------------------------------- */
    bool rssi_connu = false;
    int  rssi_dbm   = 0;
    if (etat->lien_mesure_connue) {
        char rssi_txt[8];
        char snr_txt[8];
        rssi_dbm = borner_affichage((int)(etat->rssi_ddbm / 10), -999, 999);
        const int snr_ent  = borner_affichage((int)(etat->snr_ddb / 10),
                                              -99, 99);
        const int snr_abs  = (etat->snr_ddb < 0) ? -(int)etat->snr_ddb
                                                 :  (int)etat->snr_ddb;
        /* Le signe se perd quand la partie entiere vaut zero : -0,5 dB
           s'ecrirait « 0.5 ». Il est donc pose a la main. */
        const char *signe  = (etat->snr_ddb < 0 && snr_ent == 0) ? "-" : "";
        (void)snprintf(rssi_txt, sizeof rssi_txt, "%d", rssi_dbm);
        (void)snprintf(snr_txt, sizeof snr_txt, "%s%d.%d",
                       signe, snr_ent, borner_affichage(snr_abs % 10, 0, 9));
        (void)snprintf(sortie->ligne[2], AIRC_ECRAN_LARGEUR,
                       "RSSI %s SNR %s", rssi_txt, snr_txt);
        rssi_connu = true;
    } else {
        (void)snprintf(sortie->ligne[2], AIRC_ECRAN_LARGEUR,
                       "RSSI ---- SNR ----");
    }

    /* --- petite 2 (ligne[3]) : mode radio et comptages — INCHANGEE. ------ *
     *
     *  ⚠️ AUDIT ECRAN.md — BUG REEL, PAS SEULEMENT ESTHETIQUE : le premier
     *  jet, avec un compteur_court() a 5 caracteres et des espaces internes,
     *  atteignait 25 caracteres dans son pire cas realiste (mode inconnu
     *  "MOD?" + trois compteurs a "9999k"), contre 21 colonnes disponibles —
     *  et ce pire cas n'a rien d'exotique : au-dela de 10 000 paquets reçus,
     *  ce qui arrive en quelques minutes, le compteur X (erreurs CRC, la
     *  seule alerte de qualite de cette ligne) etait le premier a sortir de
     *  l'ecran puisqu'il etait ecrit en dernier. Corrige par : compteur_court()
     *  desormais borne a 4 caracteres, et suppression des espaces internes
     *  entre compteurs (les lettres P/L/X restent les separateurs).
     *  Pire cas verifie : "MOD?* P9999L9999X9999" = 21 caracteres. */
    {
        char paquets[8];
        char pertes[8];
        char crc[8];
        compteur_court(etat->cumul_paquets,         paquets, sizeof paquets);
        compteur_court(etat->cumul_pertes_sequence, pertes,  sizeof pertes);
        compteur_court(etat->cumul_crc_faux + etat->cumul_crc_lora,
                       crc, sizeof crc);
        (void)snprintf(sortie->ligne[3], AIRC_ECRAN_LARGEUR,
                       "%s%s P%sL%sX%s",
                       airc_nom_mode_radio(etat->mode_radio_actif),
                       etat->balayage ? "*" : "",
                       paquets, pertes, crc);
    }

    /* --- petite 3 (ligne[4]) : numero de sequence — INCHANGEE. ----------- */
    if (etat->sequence_connue) {
        (void)snprintf(sortie->ligne[4], AIRC_ECRAN_LARGEUR, "SEQ %u",
                       (unsigned)etat->derniere_sequence);
    } else {
        (void)snprintf(sortie->ligne[4], AIRC_ECRAN_LARGEUR, "SEQ -----");
    }

    /* --- etat_txt : "E<code>" — regle 3 de presentation.h, jamais un nom.
     *     Ignore par affichage_oled.cpp si `cascade_actif`. -------------- */
    if (etat->etat_connu) {
        (void)snprintf(sortie->etat_txt, sizeof sortie->etat_txt, "E%02u",
                       (unsigned)etat->etat_code);
    } else {
        (void)snprintf(sortie->etat_txt, sizeof sortie->etat_txt, "E--");
    }

    /* ---------------------------------------------------------------------
     *  Zone HAUTE — cascade de priorite (ECRAN.md §2.1). La premiere
     *  condition vraie GAGNE et remplace entierement vitesse + LIEN + ETAT.
     *  ⚠️ L'INVERSION VIDEO EST RESERVEE A CE QUI EST ANORMAL.
     *
     *  Elle etait posee sur TOUS les niveaux de cascade. Consequence vue a
     *  l'ecran le 5 aout : « PAS DE VEHICULE » — l'etat de REPOS, celui
     *  qu'on voit a chaque allumage avant meme d'avoir sorti la voiture —
     *  s'affichait en enorme sur fond blanc. L'ecran criait en permanence.
     *
     *  C'est le defaut que ce projet combat partout ailleurs : une alerte qui
     *  crie tout le temps est ignoree pour toujours. Un ecran qui hurle a
     *  l'etat normal ne signale plus rien quand ca compte vraiment.
     *
     *  Sont ANORMAUX, donc inverses : alerte vehicule (1), panne radio de la
     *  station (2), bouton bloque (4).
     *  Sont NORMAUX, donc en video droite : attente de confirmation (3, c'est
     *  l'operateur qui vient de la declencher), absence de vehicule (5, c'est
     *  le repos), mode balise (6, c'est un mode qu'on a CHOISI).
     *
     *  Seul le
     *  niveau 1 avec gravite 3 (WARNING) clignote — c'est la seule chose de
     *  cet ecran qui clignote (doctrine du projet).
     * --------------------------------------------------------------------- */
    if (etat->evt_connu
        && etat->evt_type != (uint8_t)AIRC_EVT_ENDORMISSEMENT
        && etat->evt_gravite >= 1u
        && age_ms(t_us, etat->t_evt_us) <= AIRC_SOL_ALERTE_RETENUE_MS) {
        /* Niveau 1 : evenement du vehicule. Gravite bornee a un chiffre —
           audit ECRAN.md : evt_gravite est un uint8_t brut de trame ; le
           protocole n'en definit que 0-3, mais rien n'empeche une trame
           corrompue d'y faire passer 255, ce qui deborderait sinon la case
           MOYENNE (18 colonnes). "! " + nom le plus long ("DEFAUT SYS", 10)
           = 12 caracteres <= 12 colonnes de la case GRANDE. */
        const int gravite = borner_affichage((int)etat->evt_gravite, 0, 9);
        char d[8];
        duree_courte(age_ms(t_us, etat->t_evt_us), d, sizeof d);
        /* ⚠️ NOMMER LA CAUSE, PAS SEULEMENT LE TYPE — 1er septembre 2026.
           « DEFAUT SYS » couvrait huit causes differentes et n'en designait
           aucune : SD absente, tampon sature, autonomie inconnue, budget radio
           s'affichaient tous a l'identique. L'operateur voyait une alarme
           permanente qu'il ne pouvait pas lever, donc qu'il apprenait a
           ignorer. Le masque de cause voyage dans `valeur_a` ; la station le
           jetait. Il est desormais conserve, et le nom vient du noyau commun
           — meme vocabulaire pour le vehicule qui emet et la station qui
           affiche. */
        if (etat->evt_type == AIRC_EVT_DEFAUT_SYS) {
            (void)snprintf(sortie->ligne[0], AIRC_ECRAN_LARGEUR, "! %s",
                           airc_nom_cause_defaut(etat->evt_valeur_a));
        } else {
            (void)snprintf(sortie->ligne[0], AIRC_ECRAN_LARGEUR, "! %s",
                           airc_nom_evenement(etat->evt_type));
        }
        (void)snprintf(sortie->ligne[1], AIRC_ECRAN_LARGEUR, "G%d %s",
                       gravite, d);
        sortie->cascade_actif  = true;
        sortie->video_inversee = true;
        if (gravite == 3) {
            /* Clignotement : reproductible et testable, fonction pure de
               t_us — voir presentation.h. */
            sortie->eteint_actuel =
                ((t_us / ((uint64_t)AIRC_SOL_CLIGNOTEMENT_DEMI_PERIODE_MS * 1000u)) % 2u) != 0u;
        }
    } else if (etat->radio_en_defaut) {
        /* Niveau 2 : panne radio de la STATION elle-meme. En pratique,
           principal.cpp bascule sur airc_affichage_panne() avant meme
           d'appeler ce composeur quand radio_en_defaut est vrai — cette
           branche reste correcte si jamais l'appelant change. */
        (void)snprintf(sortie->ligne[0], AIRC_ECRAN_LARGEUR, "RADIO");
        (void)snprintf(sortie->ligne[1], AIRC_ECRAN_LARGEUR, "DEFAUT %d",
                       (int)etat->radio_code_defaut);
        sortie->cascade_actif  = true;
        sortie->video_inversee = true;
    } else if (etat->attente_confirmation) {
        /* Niveau 3 : une commande attend une confirmation de l'operateur. */
        (void)snprintf(sortie->ligne[0], AIRC_ECRAN_LARGEUR, "%s",
                       airc_cmd_nom(etat->commande_proposee));
        (void)snprintf(sortie->ligne[1], AIRC_ECRAN_LARGEUR, "APPUI COURT = OUI");
        sortie->cascade_actif  = true;
        sortie->video_inversee = false;   /* l'operateur vient de la declencher */
    } else if (etat->bouton_blocages > 0u) {
        /* Niveau 4 : bouton reste bloque anormalement longtemps.
           compteur_court() : bouton_blocages est un uint32_t sans borne
           protocolaire ; un simple %lu ouvrirait la meme troncature que
           celle trouvee sur la ligne mode+compteurs (audit ECRAN.md). */
        char n[8];
        compteur_court(etat->bouton_blocages, n, sizeof n);
        (void)snprintf(sortie->ligne[0], AIRC_ECRAN_LARGEUR, "BOUTON");
        (void)snprintf(sortie->ligne[1], AIRC_ECRAN_LARGEUR, "BLOQUE x%s", n);
        sortie->cascade_actif  = true;
        sortie->video_inversee = true;
    } else if (etat->cumul_paquets == 0u) {
        /* Niveau 5 : aucun paquet jamais recu de ce vehicule.
           ⚠️ C'EST L'ETAT DE REPOS, PAS UNE ANOMALIE. C'est ce que la station
           affiche a chaque allumage, avant meme que la voiture soit sous
           tension. Ni inversion, ni majuscules criardes : elle attend, elle ne
           se plaint pas. La barre LIEN et les compteurs disent deja le reste. */
        (void)snprintf(sortie->ligne[0], AIRC_ECRAN_LARGEUR, "attente");
        (void)snprintf(sortie->ligne[1], AIRC_ECRAN_LARGEUR, "vehicule");
        sortie->cascade_actif  = true;
        sortie->video_inversee = false;
    } else if (etat->mode_radio_actif == (uint8_t)AIRC_MODE_BALISE
               && etat->position_connue
               && age_ms(t_us, etat->t_position_us) <= AIRC_SOL_SILENCE_BALISE_MS) {
        /* ⚠️ CDC EF-302c, defaut D3 — EN BALISE, LA POSITION EST CE QUI
           DEMANDE UNE DECISION. Ce mode existe pour retrouver une voiture, et
           la station est ce qu'on tient en main en la cherchant.
           La fraicheur est jugee au seuil de silence du mode (15 s = trois
           trames manquees) : au-dela, la cascade retombe au nominal plutot
           que de figer une position perimee (regle 2 de presentation.h).
           ⚠️ Bornage a l'affichage aux bornes PHYSIQUES d'une coordonnee
           terrestre (±90°, ±180°) — audit ECRAN.md : au-dela, il ne peut
           s'agir que d'une trame corrompue passee le CRC, jamais d'un lieu
           reel, et sans ce bornage un tel udeg gagnerait un chiffre de plus
           que prevu. La valeur relayee au PC, elle, reste intacte (ENF-301). */
        char lat[16];
        char lon[16];
        const int32_t lat_bornee = borner_i32(etat->latitude_udeg,
                                              -90000000, 90000000);
        const int32_t lon_bornee = borner_i32(etat->longitude_udeg,
                                              -180000000, 180000000);
        position_courte(lat_bornee, lat, sizeof lat);
        position_courte(lon_bornee, lon, sizeof lon);
        (void)snprintf(sortie->ligne[0], AIRC_ECRAN_LARGEUR, "%s", lat);
        (void)snprintf(sortie->ligne[1], AIRC_ECRAN_LARGEUR, "LON %s", lon);
        sortie->cascade_actif  = true;
        sortie->video_inversee = false;   /* mode BALISE : on l'a choisi */
    } else {
        /* --- Nominal : aucune condition de cascade. Vitesse (case GRANDE)
               + LIEN/ETAT (case MOYENNE, ECRAN.md §2.3). --------------- */
        (void)snprintf(sortie->ligne[0], AIRC_ECRAN_LARGEUR, "%s", vitesse_txt);

        if (etat->endormissement) {
            /* EF-255 : sommeil ANNONCE. Ce n'est pas une panne — et un
               sommeil n'a pas de "qualite" : pas de barre du tout. */
            (void)snprintf(sortie->ligne[1], AIRC_ECRAN_LARGEUR, "SOMMEIL");
            sortie->afficher_barre = false;
        } else if (etat->silence) {
            /* EF-310 : le silence EST l'absence de la donnee qui
               alimenterait la barre — pas de barre non plus. */
            char d[8];
            duree_courte(etat->silence_ms, d, sizeof d);
            (void)snprintf(sortie->ligne[1], AIRC_ECRAN_LARGEUR, "SIL. %s", d);
            sortie->afficher_barre = false;
        } else {
            (void)snprintf(sortie->ligne[1], AIRC_ECRAN_LARGEUR, "LIEN");
            sortie->afficher_barre = true;
            sortie->barre_niveau = rssi_connu
                ? niveau_signal(rssi_dbm, etat->mode_radio_actif)
                : 0u;   /* barre toute creuse : aucune mesure inventee */
        }
    }
}
