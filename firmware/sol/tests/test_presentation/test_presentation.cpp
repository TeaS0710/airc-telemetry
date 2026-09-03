/* ===========================================================================
 *  AI_RC — banc de la composition d'ecran (presentation.cpp)
 *
 *  POURQUOI CE FICHIER EXISTE : inventaire.md §4.7, lot S1 — priorite 2.
 *  `presentation.cpp` est PUR : il prend un `AircInstantane` et rend du
 *  texte. Il se teste donc entierement sur PC, sans OLED ni carte.
 *
 *  CE QUE CE BANC PROUVE, dans l'ordre de presentation.h :
 *    1. REGLE 1 — une valeur jamais recue s'affiche « --- », jamais 0.
 *    2. REGLE 2 — une valeur PERIMEE (age > AIRC_SOL_AGE_MAX_VALEUR_MS)
 *       n'est JAMAIS rendue comme courante : elle retombe a « --- ».
 *    3. REGLE 3 — l'etat systeme s'affiche par son CODE NUMERIQUE
 *       (« E12 »), jamais par un nom invente.
 *    4. La cascade de priorite a SIX niveaux (ECRAN.md §2.1) choisit le
 *       PREMIER niveau vrai, dans l'ordre exact du code — verifie en
 *       activant tous les niveaux a la fois et en les eteignant un par un.
 *    5. AUCUNE LIGNE NE TRONQUE EN SILENCE : les pires cas realistes
 *       documentes dans presentation.cpp (audit ECRAN.md) sont reproduits
 *       ici et compares OCTET PRES a la chaine attendue — une regression de
 *       troncature (le defaut historique de la ligne mode+compteurs, 25
 *       caracteres ecrits pour 21 colonnes) casserait ces egalites, pas
 *       seulement une longueur.
 *    6. Le module ne connait ni OLED ni Arduino (compile en `native`, aucun
 *       -DARDUINO_* ici) : la preuve elle-meme est la garantie qu'il reste
 *       testable sur PC.
 *
 *  COMPILATION :
 *    cd firmware/sol && ../../.venv-pio/bin/pio test -e native -f test_presentation
 *  ========================================================================= */

#include "presentation.h"

#include <cstdio>
#include <cstring>

#include "airc_trames.h"
#include "commande_sol.h"
#include "config_sol.h"
#include "radio_sol.h"

static unsigned g_verifs = 0;
static unsigned g_echecs = 0;

static void verifier(bool condition, const char *libelle)
{
    g_verifs++;
    if (!condition) {
        g_echecs++;
        printf("  ECHEC : %s\n", libelle);
    }
}

static void verifier_str(const char *obtenu, const char *attendu, const char *libelle)
{
    g_verifs++;
    if (std::strcmp(obtenu, attendu) != 0) {
        g_echecs++;
        printf("  ECHEC : %s — attendu \"%s\", obtenu \"%s\"\n", libelle, attendu, obtenu);
    }
}

static void verifier_egal_i(long obtenu, long attendu, const char *libelle)
{
    g_verifs++;
    if (obtenu != attendu) {
        g_echecs++;
        printf("  ECHEC : %s — attendu %ld, obtenu %ld\n", libelle, attendu, obtenu);
    }
}

/* Instantane a zero : c'est ce qu'un `memset(0)` produit reellement, donc ce
 * que la station affiche avant toute reception — utile pour la regle 1. */
static AircInstantane instantane_vierge()
{
    AircInstantane e;
    std::memset(&e, 0, sizeof e);
    return e;
}

int main()
{
    printf("=== banc de composition d'ecran (presentation.cpp) ===\n");

    /* -----------------------------------------------------------------
     *  1. REGLE 1 — rien de recu -> « --- », jamais 0
     * ----------------------------------------------------------------- */
    printf("\n1. regle 1 : valeur jamais recue -> \"---\", jamais 0\n");
    {
        AircInstantane e = instantane_vierge();
        /* cumul_paquets == 0 declenche le niveau 5 (repos) de la cascade :
           c'est attendu, mais la zone BASSE, elle, ne doit jamais inventer
           de zero. */
        AircEcranTexte s;
        airc_presentation_composer(&e, 1000000ull, &s);
        verifier_str(s.ligne[2], "RSSI ---- SNR ----", "lien inconnu -> RSSI/SNR en tirets");
        verifier_str(s.ligne[4], "SEQ -----", "sequence inconnue -> tirets, jamais SEQ 0");
        verifier_str(s.etat_txt, "E--", "etat inconnu -> E--, jamais E00");
    }
    {
        /* Vitesse jamais recue (mais paquets > 0, pour eviter la cascade
           « repos » et exercer directement le rendu nominal). */
        AircInstantane e = instantane_vierge();
        e.cumul_paquets   = 5;
        e.vitesse_connue  = false;
        AircEcranTexte s;
        airc_presentation_composer(&e, 1000000ull, &s);
        verifier(!s.cascade_actif, "paquets>0 et rien d'autre -> pas de cascade");
        verifier_str(s.ligne[0], "---.- km/h", "vitesse jamais recue -> \"---.- km/h\", jamais 0.0");
    }

    /* -----------------------------------------------------------------
     *  2. REGLE 2 — une valeur PERIMEE ne s'affiche jamais comme courante
     * ----------------------------------------------------------------- */
    printf("\n2. regle 2 : peremption a AIRC_SOL_AGE_MAX_VALEUR_MS (2000 ms)\n");
    {
        /* Pile au seuil (<=) : encore fraiche. */
        AircInstantane e = instantane_vierge();
        e.cumul_paquets    = 5;
        e.vitesse_connue   = true;
        e.vitesse_sol_mms  = 10000;   /* 36.0 km/h */
        e.t_vitesse_us     = 0;
        const uint64_t t_us = (uint64_t)AIRC_SOL_AGE_MAX_VALEUR_MS * 1000ull;
        AircEcranTexte s;
        airc_presentation_composer(&e, t_us, &s);
        verifier_str(s.ligne[0], "36.0 km/h", "age == seuil pile -> encore affichee comme courante");
    }
    {
        /* Un pas de temps au-dela du seuil : perimee, retombe a "---". */
        AircInstantane e = instantane_vierge();
        e.cumul_paquets    = 5;
        e.vitesse_connue   = true;
        e.vitesse_sol_mms  = 10000;
        e.t_vitesse_us     = 0;
        const uint64_t t_us = ((uint64_t)AIRC_SOL_AGE_MAX_VALEUR_MS + 1ull) * 1000ull;
        AircEcranTexte s;
        airc_presentation_composer(&e, t_us, &s);
        verifier_str(s.ligne[0], "---.- km/h",
                    "age > seuil -> \"---\", meme si vitesse_connue est vrai");
    }

    /* -----------------------------------------------------------------
     *  3. REGLE 3 — l'etat s'affiche par son CODE, jamais par un nom
     * ----------------------------------------------------------------- */
    printf("\n3. regle 3 : etat_txt est un code, jamais un nom\n");
    {
        AircInstantane e = instantane_vierge();
        e.cumul_paquets = 5;
        e.etat_connu    = true;
        e.etat_code     = 4;   /* code brut — le CDC n'en definit pas le nom ici */
        AircEcranTexte s;
        airc_presentation_composer(&e, 0, &s);
        verifier_str(s.etat_txt, "E04", "code 4 -> \"E04\", jamais \"ARME\" ou un autre nom");
    }
    {
        AircInstantane e = instantane_vierge();
        e.cumul_paquets = 5;
        e.etat_connu    = true;
        e.etat_code     = 255;
        AircEcranTexte s;
        airc_presentation_composer(&e, 0, &s);
        verifier_str(s.etat_txt, "E255", "code hors table connue -> le nombre quand meme, jamais approxime");
    }

    /* -----------------------------------------------------------------
     *  4. CASCADE — six niveaux, priorite au premier vrai
     * ----------------------------------------------------------------- */
    printf("\n4. cascade de priorite a six niveaux\n");

    /* Instantane ou LES SIX conditions de cascade sont vraies a la fois. */
    auto tout_declenche = []() {
        AircInstantane e = instantane_vierge();
        e.evt_connu             = true;
        e.evt_type               = (uint8_t)AIRC_EVT_IMPACT;
        e.evt_gravite            = 2;
        e.t_evt_us               = 0;
        e.radio_en_defaut        = true;
        e.radio_code_defaut      = -5;
        e.attente_confirmation   = true;
        e.commande_proposee      = (uint8_t)AIRC_CMD_ARMER;
        e.bouton_blocages        = 3;
        e.cumul_paquets          = 0;   /* niveau 5 : "aucun paquet" */
        e.mode_radio_actif       = (uint8_t)AIRC_MODE_BALISE;
        e.position_connue        = true;
        e.latitude_udeg          = 45000000;
        e.longitude_udeg         = 5000000;
        e.t_position_us          = 0;
        return e;
    };

    {
        AircInstantane e = tout_declenche();
        AircEcranTexte s;
        airc_presentation_composer(&e, 1000ull, &s);   /* t_us proche de 0 : tout est frais */
        verifier(s.cascade_actif, "niveau 1 (evenement) : cascade active");
        verifier_str(s.ligne[0], "! IMPACT", "niveau 1 gagne sur tous les autres");
        verifier(s.video_inversee, "niveau 1 : video inversee (anormal)");
    }
    {
        /* Niveau 1 desactive (pas d'evenement recu) -> niveau 2 (radio). */
        AircInstantane e = tout_declenche();
        e.evt_connu = false;
        AircEcranTexte s;
        airc_presentation_composer(&e, 1000ull, &s);
        verifier_str(s.ligne[0], "RADIO", "niveau 2 gagne quand le niveau 1 est absent");
        verifier(s.video_inversee, "niveau 2 : video inversee (anormal)");
    }
    {
        /* Niveaux 1 et 2 desactives -> niveau 3 (confirmation). */
        AircInstantane e = tout_declenche();
        e.evt_connu = false;
        e.radio_en_defaut = false;
        AircEcranTexte s;
        airc_presentation_composer(&e, 1000ull, &s);
        verifier_str(s.ligne[0], "ARMER", "niveau 3 : nom de la commande proposee");
        verifier_str(s.ligne[1], "APPUI COURT = OUI", "niveau 3 : instruction de confirmation");
        verifier(!s.video_inversee, "niveau 3 : PAS d'inversion — l'operateur vient de la declencher");
    }
    {
        /* 1-3 desactives -> niveau 4 (bouton bloque). */
        AircInstantane e = tout_declenche();
        e.evt_connu = false;
        e.radio_en_defaut = false;
        e.attente_confirmation = false;
        AircEcranTexte s;
        airc_presentation_composer(&e, 1000ull, &s);
        verifier_str(s.ligne[0], "BOUTON", "niveau 4 : bouton bloque");
        verifier_str(s.ligne[1], "BLOQUE x3", "niveau 4 : compteur de blocages");
        verifier(s.video_inversee, "niveau 4 : video inversee (anormal)");
    }
    {
        /* 1-4 desactives, cumul_paquets == 0 -> niveau 5 (repos, PAS une
           anomalie : aucune inversion video). */
        AircInstantane e = tout_declenche();
        e.evt_connu = false;
        e.radio_en_defaut = false;
        e.attente_confirmation = false;
        e.bouton_blocages = 0;
        AircEcranTexte s;
        airc_presentation_composer(&e, 1000ull, &s);
        verifier_str(s.ligne[0], "attente", "niveau 5 : repos, pas une alerte");
        verifier_str(s.ligne[1], "vehicule", "niveau 5 : deuxieme ligne");
        verifier(!s.video_inversee,
                "niveau 5 : PAS d'inversion — c'est l'etat normal a chaque allumage");
    }
    {
        /* 1-5 desactives, BALISE + position fraiche -> niveau 6. */
        AircInstantane e = tout_declenche();
        e.evt_connu = false;
        e.radio_en_defaut = false;
        e.attente_confirmation = false;
        e.bouton_blocages = 0;
        e.cumul_paquets = 5;   /* sort du niveau 5 */
        AircEcranTexte s;
        airc_presentation_composer(&e, 1000ull, &s);
        verifier(s.cascade_actif, "niveau 6 (balise) : cascade active");
        verifier(!s.video_inversee, "niveau 6 : PAS d'inversion — mode choisi");
    }
    {
        /* Tout desactive -> rendu NOMINAL (vitesse + LIEN). */
        AircInstantane e = instantane_vierge();
        e.cumul_paquets = 5;
        e.lien_mesure_connue = true;
        e.rssi_ddbm = -900;   /* -90.0 dBm */
        e.mode_radio_actif = (uint8_t)AIRC_MODE_CLASSIQUE;
        AircEcranTexte s;
        airc_presentation_composer(&e, 1000ull, &s);
        verifier(!s.cascade_actif, "aucune condition -> pas de cascade, rendu nominal");
        verifier_str(s.ligne[1], "LIEN", "nominal : ligne LIEN");
        verifier(s.afficher_barre, "nominal avec RSSI connu -> barre affichee");
    }

    /* -----------------------------------------------------------------
     *  5. EF-310 vs EF-255 — un endormissement ANNONCE n'affiche PAS
     *     de silence (voir aussi le banc qualite_lien pour la meme regle
     *     cote compteurs).
     * ----------------------------------------------------------------- */
    printf("\n5. EF-310 vs EF-255 : sommeil annonce prioritaire sur silence\n");
    {
        AircInstantane e = instantane_vierge();
        e.cumul_paquets   = 5;
        e.endormissement  = true;
        e.silence         = true;   /* les deux vrais a la fois : SOMMEIL doit gagner */
        e.silence_ms      = 999999;
        AircEcranTexte s;
        airc_presentation_composer(&e, 0, &s);
        verifier_str(s.ligne[1], "SOMMEIL",
                    "endormissement annonce -> \"SOMMEIL\", jamais une alerte de silence");
        verifier(!s.afficher_barre, "sommeil : pas de barre de qualite (rien a montrer)");
    }
    {
        AircInstantane e = instantane_vierge();
        e.cumul_paquets = 5;
        e.silence       = true;
        e.silence_ms    = 4200;
        AircEcranTexte s;
        airc_presentation_composer(&e, 0, &s);
        verifier_str(s.ligne[1], "SIL. 4.2s", "silence sans endormissement -> duree affichee");
        verifier(!s.afficher_barre, "silence : pas de barre de qualite non plus");
    }

    /* -----------------------------------------------------------------
     *  6. AUCUNE LIGNE NE TRONQUE EN SILENCE — pires cas realistes
     *     documentes par presentation.cpp (audit ECRAN.md).
     * ----------------------------------------------------------------- */
    printf("\n6. pires cas realistes : comparaison exacte, pas de troncature\n");
    {
        /* Ligne mode+compteurs (ligne[3]) : mode inconnu + balayage +
           trois compteurs a 4 chiffres pleins. C'est EXACTEMENT le defaut
           trouve par l'audit ECRAN.md (25 caracteres ecrits, 21 colonnes
           disponibles) — ce test echouerait si la troncature revenait. */
        AircInstantane e = instantane_vierge();
        e.cumul_paquets          = 9999;
        e.mode_radio_actif       = 255;   /* mode non reconnu -> "MOD?" */
        e.balayage               = true;
        e.cumul_pertes_sequence  = 9999;
        e.cumul_crc_faux         = 5000;
        e.cumul_crc_lora         = 4999;   /* somme = 9999 */
        AircEcranTexte s;
        airc_presentation_composer(&e, 0, &s);
        verifier_str(s.ligne[3], "MOD?* P9999L9999X9999",
                    "pire cas mode+compteurs : 21 caracteres exacts, aucune troncature");
        verifier_egal_i((long)std::strlen(s.ligne[3]), 21,
                        "pire cas mode+compteurs : longueur exacte 21 (<= 21 colonnes)");
    }
    {
        /* Ligne RSSI/SNR (ligne[2]) : bornage aux extremes negatifs. */
        AircInstantane e = instantane_vierge();
        e.cumul_paquets       = 5;
        e.lien_mesure_connue  = true;
        e.rssi_ddbm           = -20000;   /* borne a -999 dBm affiche */
        e.snr_ddb             = -999;     /* -99.9 dB */
        AircEcranTexte s;
        airc_presentation_composer(&e, 0, &s);
        verifier_str(s.ligne[2], "RSSI -999 SNR -99.9",
                    "pire cas RSSI/SNR bornes : chaine exacte, aucune troncature");
    }
    {
        /* Ligne evenement (ligne[0]/[1]) : nom le plus long + gravite bornee.
           ⚠️ MIS A JOUR LE 1er SEPTEMBRE 2026. Un DEFAUT_SYS affiche desormais
           SA CAUSE et non le libelle generique : « DEFAUT SYS » couvrait huit
           causes differentes et n'en designait aucune. L'invariant que ce banc
           protege — la case GRANDE fait 12 colonnes — est INCHANGE : les noms
           de cause les plus longs ("SD ABSENTE", "SOUS-TENS.", "CAPT. MUET",
           "TAMPON SAT", "MODE PERDU") font eux aussi 10 caracteres, donc
           « ! » + espace + 10 = 12. C'est le libelle qui change, pas la
           contrainte de place. */
        AircInstantane e = instantane_vierge();
        e.evt_connu    = true;
        e.evt_type     = (uint8_t)AIRC_EVT_DEFAUT_SYS;
        e.evt_valeur_a = (int32_t)AIRC_DEF_SD_ABSENTE;   /* nom le plus long */
        e.evt_gravite  = 255;  /* hors 0-3 protocolaire : borne, pas debordant */
        e.t_evt_us     = 0;
        AircEcranTexte s;
        airc_presentation_composer(&e, 0, &s);
        verifier_str(s.ligne[0], "! SD ABSENTE",
                    "pire cas evenement : cause la plus longue, exacte, 12 caracteres");
        verifier_egal_i((long)std::strlen(s.ligne[0]), 12,
                        "pire cas evenement : <= 12 colonnes de la case GRANDE");
        verifier(s.ligne[1][0] == 'G', "gravite hors-protocole bornee, jamais un octet brut affiche");
    }
    {
        /* Vitesse au plafond d'affichage (9999 -> cape a 999.9, avec doute). */
        AircInstantane e = instantane_vierge();
        e.cumul_paquets   = 5;
        e.vitesse_connue  = true;
        e.vitesse_sol_mms = 999999999;   /* trame corrompue plausible, valeur enorme */
        e.vitesse_qualite = 0x0001;      /* != AIRC_Q_OK -> le "?" de doute */
        e.t_vitesse_us    = 0;
        AircEcranTexte s;
        airc_presentation_composer(&e, 0, &s);
        verifier_str(s.ligne[0], "999.9 km/h?",
                    "vitesse enorme : capee a 999.9, jamais un nombre a 5+ chiffres");
    }
    {
        /* Toutes les lignes composees, pour n'importe quelle entree, restent
           dans le tampon (pas de depassement — verifie aussi par ASan). */
        AircInstantane e;
        std::memset(&e, 0xFF, sizeof e);   /* tous les octets a 1 : pire entree possible */
        AircEcranTexte s;
        airc_presentation_composer(&e, 0xFFFFFFFFFFFFFFFFull, &s);
        for (int i = 0; i < AIRC_ECRAN_NB_LIGNES; ++i) {
            char msg[64];
            std::snprintf(msg, sizeof msg, "ligne[%d] : tient dans le tampon", i);
            verifier((int)std::strlen(s.ligne[i]) < AIRC_ECRAN_LARGEUR, msg);
        }
    }

    /* -----------------------------------------------------------------
     *  7. Instantane NULL — ne doit pas planter
     * ----------------------------------------------------------------- */
    printf("\n7. instantane NULL\n");
    {
        AircEcranTexte s;
        airc_presentation_composer(nullptr, 0, &s);
        verifier_str(s.ligne[0], "ETAT ABSENT", "instantane NULL -> message explicite, pas un plantage");
    }
    {
        AircInstantane e = instantane_vierge();
        airc_presentation_composer(&e, 0, nullptr);   /* sortie NULL : ne doit pas planter */
        verifier(true, "sortie NULL geree sans plantage");
    }

    /* -----------------------------------------------------------------
     *  8. Conversions exportees — testees pour elles-memes
     * ----------------------------------------------------------------- */
    printf("\n8. conversions exportees\n");
    verifier_egal_i((long)airc_isqrt64(0), 0, "isqrt64(0) = 0");
    verifier_egal_i((long)airc_isqrt64(1), 1, "isqrt64(1) = 1");
    verifier_egal_i((long)airc_isqrt64(4), 2, "isqrt64(4) = 2");
    verifier_egal_i((long)airc_isqrt64(15), 3, "isqrt64(15) = 3 (partie entiere)");
    verifier_egal_i((long)airc_isqrt64(16), 4, "isqrt64(16) = 4");
    verifier_egal_i((long)airc_isqrt64(0xFFFFFFFFFFFFFFFFull), 4294967295L,
                    "isqrt64(UINT64_MAX) = 2^32 - 1, exact");

    /* Triangle 3-4-5 : norme horizontale exacte. */
    verifier_egal_i((long)airc_vitesse_horizontale_mms(3000, 4000), 5000,
                    "vitesse_horizontale_mms(3000,4000) = 5000 (3-4-5)");
    verifier_egal_i((long)airc_vitesse_horizontale_mms(-3000, -4000), 5000,
                    "vitesse_horizontale_mms : la norme ignore le signe");
    verifier_egal_i((long)airc_vitesse_horizontale_mms(0, 0), 0,
                    "vitesse_horizontale_mms(0,0) = 0");

    verifier_egal_i((long)airc_mms_vers_kmh_x10(1000), 36, "1000 mm/s = 36 (3.6 km/h x10)");
    verifier_egal_i((long)airc_mms_vers_kmh_x10(0), 0, "0 mm/s = 0");

    verifier_str(airc_nom_evenement((uint8_t)AIRC_EVT_MARQUE), "MARQUE", "nom_evenement(MARQUE)");
    verifier_str(airc_nom_evenement(200), "EVT?", "nom_evenement inconnu -> \"EVT?\", jamais invente");

    verifier_str(airc_nom_mode_radio((uint8_t)AIRC_MODE_BALISE), "BAL", "nom_mode_radio(BALISE)");
    verifier_str(airc_nom_mode_radio(200), "MOD?", "nom_mode_radio inconnu -> \"MOD?\", jamais invente");

    printf("\n=== %u verifications, %u echecs ===\n", g_verifs, g_echecs);
    return (g_echecs == 0) ? 0 : 1;
}
