/* ===========================================================================
 *  AI_RC — tests unitaires natifs de firmware/commun/
 *
 *  Aucune dependance : ni cadre de test, ni bibliotheque. S'execute en
 *  millisecondes sur desktop, ce qui est la raison d'etre du jalon J1 —
 *  un cycle de reflash coute 30 secondes, un test natif coute 3 ms.
 *
 *  Couvre : EF-206, EF-207, EF-208, EX-01, EX-02, EX-03, EX-08,
 *           ENF-301, ENF-302, ENF-303.
 *  ========================================================================= */

#include "../airc_trames.h"
#include "../airc_crc.h"
#include "../airc_plausibilite.h"
#include "../airc_registre.h"
#include "../airc_estimateur.h"

#include <stdio.h>
#include <string.h>
#include <assert.h>
#include <math.h>

static int g_reussis = 0;
static int g_echecs  = 0;

#define VERIF(cond, libelle)                                              \
    do {                                                                  \
        if (cond) { g_reussis++; }                                        \
        else { g_echecs++; printf("  ECHEC : %s  (%s:%d)\n",              \
                                  libelle, __FILE__, __LINE__); }         \
    } while (0)

static void titre(const char *s) { printf("\n== %s ==\n", s); }

/* ===========================================================================
 *  CRC
 * ========================================================================= */
static void test_crc(void)
{
    titre("CRC");

    /* Vecteur de reference CRC-16/CCITT-FALSE pour "123456789" = 0x29B1 */
    const uint8_t ref[] = "123456789";
    VERIF(airc_crc16(ref, 9) == 0x29B1u, "CRC16 vecteur de reference 0x29B1");

    /* Vecteur de reference CRC-32 IEEE pour "123456789" = 0xCBF43926 */
    VERIF(airc_crc32(ref, 9) == 0xCBF43926u, "CRC32 vecteur de reference");

    VERIF(airc_crc16(NULL, 0) == AIRC_CRC16_INIT, "CRC16 sur entree vide");
    VERIF(airc_crc16(NULL, 100) == AIRC_CRC16_INIT, "CRC16 tolere un pointeur nul");

    /* Un bit modifie DOIT changer le CRC */
    uint8_t a[16], b[16];
    memset(a, 0x5A, sizeof a);
    memcpy(b, a, sizeof b);
    b[7] ^= 0x01u;
    VERIF(airc_crc16(a, 16) != airc_crc16(b, 16), "CRC16 detecte un bit modifie");
}

/* ===========================================================================
 *  Encodage / decodage aller-retour
 * ========================================================================= */
static void test_aller_retour(void)
{
    titre("Encodage / decodage");

    uint8_t tampon[AIRC_TRAME_MAX];

    /* --- GNSS --- */
    AircTrame t;
    memset(&t, 0, sizeof t);
    t.type     = AIRC_T_GNSS;
    t.sequence = 4242;
    t.u.gnss.t0_us            = 1234567u;
    t.u.gnss.latitude_udeg    = -123456789;
    t.u.gnss.longitude_udeg   =  987654321;
    t.u.gnss.altitude_mm      =  -50000;
    t.u.gnss.vitesse_nord_mms =   97200;
    t.u.gnss.vitesse_est_mms  =   -1500;
    t.u.gnss.vitesse_bas_mms  =      30;
    t.u.gnss.route_mdeg       =  359999u;
    t.u.gnss.nb_satellites    =      12;
    t.u.gnss.type_fix         =       3;
    t.u.gnss.cn0_moyen_dbhz   =      42;

    int n = airc_encoder_trame(&t, tampon, sizeof tampon);
    VERIF(n > 0, "encodage GNSS reussit");

    AircTrame r;
    size_t consomme = 0;
    AircResultat res = airc_decoder(tampon, (size_t)n, &r, &consomme);
    VERIF(res == AIRC_OK, "decodage GNSS reussit");
    VERIF(consomme == (size_t)n, "tous les octets consommes");
    VERIF(r.sequence == 4242, "sequence preservee");
    VERIF(r.u.gnss.latitude_udeg == -123456789, "latitude negative preservee");
    VERIF(r.u.gnss.vitesse_nord_mms == 97200, "vitesse preservee");
    VERIF(r.u.gnss.route_mdeg == 359999u, "route preservee");
    VERIF(r.u.gnss.cn0_moyen_dbhz == 42, "C/N0 preserve");
    VERIF(r.experimental == false, "GNSS n'est pas experimental");

    /* --- Bloc inertiel a la capacite maximale --- */
    memset(&t, 0, sizeof t);
    t.type     = AIRC_T_ACC;
    t.sequence = 1;
    t.u.bloc.t0_us           = 999u;
    t.u.bloc.cadence_hz      = 4000u;
    t.u.bloc.nb_echantillons = AIRC_BLOC_ECH_MAX;
    for (unsigned i = 0; i < AIRC_BLOC_ECH_MAX; ++i) {
        t.u.bloc.x[i] = (int16_t)(i * 100);
        t.u.bloc.y[i] = (int16_t)(-i * 100);
        t.u.bloc.z[i] = (int16_t)(16384 - i);
    }

    n = airc_encoder_trame(&t, tampon, sizeof tampon);
    VERIF(n > 0, "encodage bloc plein reussit");
    VERIF((size_t)n <= AIRC_TRAME_MAX, "bloc plein tient dans la trame maximale");

    res = airc_decoder(tampon, (size_t)n, &r, &consomme);
    VERIF(res == AIRC_OK, "decodage bloc plein reussit");
    VERIF(r.u.bloc.nb_echantillons == AIRC_BLOC_ECH_MAX, "nb echantillons preserve");
    VERIF(r.u.bloc.x[0] == 0 && r.u.bloc.x[AIRC_BLOC_ECH_MAX - 1] == (int16_t)((AIRC_BLOC_ECH_MAX - 1) * 100),
          "axe X preserve");
    VERIF(r.u.bloc.z[0] == 16384, "axe Z preserve");

    /* --- En-tete de run --- */
    memset(&t, 0, sizeof t);
    t.type = AIRC_T_HDR;
    t.u.entete.version_format    = AIRC_FORMAT_VERSION;
    t.u.entete.horodatage_utc_us = 0x0123456789ABCDEFull;
    t.u.entete.masse_g           = 6200;
    t.u.entete.cadence_accel_hz  = 4000;
    t.u.entete.modele_dyn_gnss_confirme = 1;
    t.u.entete.sources_presentes = 0x1F;

    n = airc_encoder_trame(&t, tampon, sizeof tampon);
    VERIF(n > 0, "encodage en-tete reussit");
    res = airc_decoder(tampon, (size_t)n, &r, &consomme);
    VERIF(res == AIRC_OK, "decodage en-tete reussit");
    VERIF(r.u.entete.horodatage_utc_us == 0x0123456789ABCDEFull,
          "horodatage 64 bits preserve");
    VERIF(r.u.entete.masse_g == 6200, "masse preservee");
    VERIF(r.u.entete.modele_dyn_gnss_confirme == 1, "confirmation GNSS preservee");

    /* --- Incertitude des grandeurs vehicule — CDC EF-613 --- */
    memset(&t, 0, sizeof t);
    t.type = AIRC_T_INCERT;
    t.u.incert.masse_g_pmille             = 120u;   /* +/- 12 % */
    t.u.incert.diametre_pneu_um_pmille    =  50u;   /* +/-  5 % */
    t.u.incert.rapport_final_x1000_pmille = 200u;   /* +/- 20 % */

    n = airc_encoder_trame(&t, tampon, sizeof tampon);
    VERIF(n == (int)(AIRC_ENTETE_TAILLE + 6u + AIRC_CRC_TAILLE),
          "AIRC_T_INCERT serialise 6 octets de charge");
    VERIF(airc_type_experimental(AIRC_T_INCERT) == false,
          "AIRC_T_INCERT n'est pas experimental : consomme par les outils etablis");

    res = airc_decoder(tampon, (size_t)n, &r, &consomme);
    VERIF(res == AIRC_OK, "decodage de l'incertitude reussit");
    VERIF(r.u.incert.masse_g_pmille == 120u
          && r.u.incert.diametre_pneu_um_pmille == 50u
          && r.u.incert.rapport_final_x1000_pmille == 200u,
          "⚠️ les trois incertitudes declarees au .cfg traversent l'aller-retour "
          "intactes jusqu'a la structure decodee");
}

/* ===========================================================================
 *  EX-02 — le pied de run est GELE, les compteurs vivent dans AIRC_T_DIAG
 *
 *  ⚠️ CE TEST EXISTE PARCE QUE LE CONTRAIRE A ETE FAIT.
 *  Un correctif a ajoute huit compteurs DANS `AircPiedRun`, portant sa charge
 *  de 16 a 48 octets. Effet mesure : 11 des 12 logs du corpus de
 *  non-regression sont devenus illisibles, et le seul qui passait encore etait
 *  celui qui n'a pas de pied. EX-02 exige qu'un decodeur lise TOUTES les
 *  versions du format >= 1.
 *
 *  Ce que ce test fige :
 *    1. un pied de 16 octets — la charge de tous les logs deja ecrits — se
 *       decode sans erreur et rend les bonnes valeurs ;
 *    2. les compteurs voyagent dans un type A EUX, qui fait un aller-retour ;
 *    3. un decodeur qui ne connaitrait pas AIRC_T_DIAG le traverse proprement,
 *       donc un log NEUF reste lisible par un outil ANCIEN.
 * ========================================================================= */
static void test_pied_gele_et_diag(void)
{
    titre("EX-02 — pied de run gele, compteurs dans AIRC_T_DIAG");

    uint8_t tampon[AIRC_TRAME_MAX];
    AircTrame t, r;
    size_t consomme = 0;

    /* --- 1. le pied fait 16 octets, ni plus ni moins ---------------------- */
    memset(&t, 0, sizeof t);
    t.type     = AIRC_T_PIED;
    t.sequence = 77;
    t.u.pied.duree_us               = 53952433u;
    t.u.pied.nb_trames_ecrites      = 8206u;
    t.u.pied.nb_echantillons_perdus = 0u;
    t.u.pied.fin_normale            = 1u;

    int n = airc_encoder_trame(&t, tampon, sizeof tampon);
    VERIF(n == (int)(AIRC_ENTETE_TAILLE + 16u + AIRC_CRC_TAILLE),
          "⚠️ le pied de run serialise EXACTEMENT 16 octets de charge — le "
          "faire grossir rendrait illisibles tous les logs anterieurs (EX-02)");
    VERIF(tampon[3] == 16u, "le champ LONGUEUR du pied annonce 16");

    AircResultat res = airc_decoder(tampon, (size_t)n, &r, &consomme);
    VERIF(res == AIRC_OK, "decodage du pied de 16 octets reussit");
    VERIF(r.u.pied.duree_us == 53952433u, "duree preservee");
    VERIF(r.u.pied.nb_trames_ecrites == 8206u, "nb trames preserve");
    VERIF(r.u.pied.fin_normale == 1u, "fin normale preservee");

    /* --- 2. un pied de 48 octets, tel qu'ecrit par le correctif fautif, ne
     *        DOIT PAS empecher un decodeur d'aujourd'hui d'avancer.
     *        Les 16 premiers octets restent lisibles, les 32 suivants sont du
     *        rembourrage : c'est la propriete de compatibilite ascendante. */
    {
        uint8_t charge48[48];
        memset(charge48, 0, sizeof charge48);
        memcpy(charge48, &tampon[AIRC_ENTETE_TAILLE], 16u);
        for (int i = 16; i < 48; ++i) { charge48[i] = (uint8_t)i; }
        uint8_t gros[AIRC_TRAME_MAX];
        int m = airc_encoder(AIRC_T_PIED, 77, charge48, 48, gros, sizeof gros);
        VERIF(m > 0, "encodage d'un pied surdimensionne reussit");
        res = airc_decoder(gros, (size_t)m, &r, &consomme);
        VERIF(res == AIRC_OK && consomme == (size_t)m,
              "un pied plus long que prevu est consomme sans bloquer la lecture");
        VERIF(r.u.pied.duree_us == 53952433u,
              "les 16 premiers octets restent lus correctement");
    }

    /* --- 3. AIRC_T_DIAG : aller-retour des huit compteurs ----------------- */
    memset(&t, 0, sizeof t);
    t.type     = AIRC_T_DIAG;
    t.sequence = 78;
    t.u.diag.t0_us                     = 42000000u;
    t.u.diag.nb_renoncements_spi       = 1u;
    t.u.diag.nb_renoncements_wire      = 2u;
    t.u.diag.nb_cmd_perdues            = 3u;
    t.u.diag.nb_refus_occupation_chaud = 4u;
    t.u.diag.nb_refus_occupation_froid = 5u;
    t.u.diag.nb_reports_evenement      = 6u;
    t.u.diag.nb_creneaux_manques       = 7u;
    t.u.diag.attente_evenement_max_us  = 0xFFFFFFFFu;

    n = airc_encoder_trame(&t, tampon, sizeof tampon);
    VERIF(n == (int)(AIRC_ENTETE_TAILLE + 36u + AIRC_CRC_TAILLE),
          "AIRC_T_DIAG serialise 36 octets de charge");
    VERIF(airc_type_experimental(AIRC_T_DIAG) == false,
          "⚠️ AIRC_T_DIAG n'a pas le bit de poids fort : ce n'est PAS un type "
          "experimental, il est consomme par les outils etablis");

    res = airc_decoder(tampon, (size_t)n, &r, &consomme);
    VERIF(res == AIRC_OK, "decodage DIAG reussit");
    VERIF(r.u.diag.t0_us == 42000000u, "date du releve preservee");
    VERIF(r.u.diag.nb_renoncements_spi == 1u
          && r.u.diag.nb_renoncements_wire == 2u
          && r.u.diag.nb_cmd_perdues == 3u
          && r.u.diag.nb_refus_occupation_chaud == 4u
          && r.u.diag.nb_refus_occupation_froid == 5u
          && r.u.diag.nb_reports_evenement == 6u
          && r.u.diag.nb_creneaux_manques == 7u,
          "les huit compteurs traversent l'aller-retour");
    VERIF(r.u.diag.attente_evenement_max_us == 0xFFFFFFFFu,
          "un compteur sature a 2^32-1 n'est pas tronque");

    /* --- 4. un log NEUF reste lisible par un outil ANCIEN ----------------- *
     * On simule l'outil ancien : il ne connait pas 0x06, donc le decodeur le
     * lui rend en AIRC_TYPE_INCONNU. La seule chose qui compte est que la
     * lecture CONTINUE — ici, que la trame suivante soit retrouvee. */
    {
        uint8_t flux[2 * AIRC_TRAME_MAX];
        size_t  taille = 0;
        memcpy(flux, tampon, (size_t)n);            /* la trame DIAG */
        taille = (size_t)n;

        memset(&t, 0, sizeof t);
        t.type = AIRC_T_PIED;
        t.sequence = 79;
        t.u.pied.duree_us = 12345u;
        int m = airc_encoder_trame(&t, &flux[taille], sizeof flux - taille);
        VERIF(m > 0, "encodage de la trame qui suit le DIAG reussit");
        taille += (size_t)m;

        /* Un decodeur ancien saute la charge de 36 octets grace au champ
           LONGUEUR, sans jamais avoir vu la definition d'AircDiag. */
        size_t saut = (size_t)AIRC_ENTETE_TAILLE + (size_t)flux[3]
                    + (size_t)AIRC_CRC_TAILLE;
        VERIF(saut == (size_t)n,
              "⚠️ le champ LONGUEUR suffit a traverser un type inconnu : c'est "
              "ce qui rend un log neuf lisible par un outil ancien");
        res = airc_decoder(&flux[saut], taille - saut, &r, &consomme);
        VERIF(res == AIRC_OK && r.type == AIRC_T_PIED
              && r.u.pied.duree_us == 12345u,
              "la trame qui suit le DIAG est retrouvee intacte");
    }
}

/* ===========================================================================
 *  EX-01 — un type inconnu doit etre ignore PROPREMENT
 * ========================================================================= */
static void test_type_inconnu(void)
{
    titre("EX-01 — type inconnu ignore proprement");

    uint8_t charge[10];
    for (int i = 0; i < 10; ++i) { charge[i] = (uint8_t)(0xC0 + i); }

    uint8_t tampon[AIRC_TRAME_MAX];
    int n = airc_encoder(0x77u, 7, charge, 10, tampon, sizeof tampon);
    VERIF(n > 0, "encodage d'un type inconnu reussit");

    AircTrame r;
    size_t consomme = 0;
    AircResultat res = airc_decoder(tampon, (size_t)n, &r, &consomme);

    VERIF(res == AIRC_TYPE_INCONNU, "le decodeur signale le type inconnu");
    VERIF(consomme == (size_t)n,
          "⚠️ la trame est CONSOMMEE malgre le type inconnu — sans quoi la "
          "lecture se bloquerait");
    VERIF(r.longueur_charge == 10, "longueur preservee");
    VERIF(memcmp(r.u.brut, charge, 10) == 0,
          "charge brute conservee : un outil plus recent pourra la relire");

    /* Un type experimental est reconnaissable sans le connaitre */
    n = airc_encoder(0x9Fu, 1, charge, 4, tampon, sizeof tampon);
    res = airc_decoder(tampon, (size_t)n, &r, &consomme);
    VERIF(r.experimental == true,
          "⚠️ le bit de poids fort marque l'experimental — la cloison est DANS "
          "le protocole (EF-951)");
}

/* ===========================================================================
 *  Robustesse du decodeur
 * ========================================================================= */
static void test_robustesse_decodeur(void)
{
    titre("Robustesse du decodeur");

    AircTrame r;
    size_t consomme;

    /* Entrees degenerees */
    VERIF(airc_decoder(NULL, 100, &r, &consomme) == AIRC_ARGUMENT_INVALIDE,
          "pointeur nul rejete");

    uint8_t vide[1] = { 0 };
    VERIF(airc_decoder(vide, 0, &r, &consomme) == AIRC_INCOMPLET,
          "taille nulle : incomplet");

    uint8_t faux_sync[8] = { 0x00, 0x00, 0, 0, 0, 0, 0, 0 };
    VERIF(airc_decoder(faux_sync, 8, &r, &consomme) == AIRC_SYNC_ABSENT,
          "synchro absent detecte");

    /* CRC faux */
    uint8_t tampon[AIRC_TRAME_MAX];
    uint8_t charge[4] = { 1, 2, 3, 4 };
    int n = airc_encoder(AIRC_T_EVT, 1, charge, 4, tampon, sizeof tampon);
    tampon[n - 1] ^= 0xFFu;
    VERIF(airc_decoder(tampon, (size_t)n, &r, &consomme) == AIRC_CRC_FAUX,
          "CRC faux detecte");
    VERIF(consomme == 0,
          "⚠️ rien n'est consomme sur CRC faux : le synchro etait peut-etre "
          "fortuit et la vraie trame commence un octet plus loin");

    /* Charge tronquee pour le type annonce */
    n = airc_encoder(AIRC_T_GNSS, 1, charge, 4, tampon, sizeof tampon);
    VERIF(airc_decoder(tampon, (size_t)n, &r, &consomme) == AIRC_LONGUEUR_INVALIDE,
          "charge trop courte pour le type : signalee sans lecture hors bornes");

    /* Bloc annoncant plus d'echantillons que le maximum */
    uint8_t bloc[255];
    memset(bloc, 0, sizeof bloc);
    bloc[6] = 0xFFu;   /* nb_echantillons = 255 alors que le maximum vaut 40 */
    n = airc_encoder(AIRC_T_ACC, 1, bloc, 250, tampon, sizeof tampon);
    AircResultat res = airc_decoder(tampon, (size_t)n, &r, &consomme);
    VERIF(res == AIRC_LONGUEUR_INVALIDE,
          "⚠️ nb_echantillons hostile borne AVANT toute boucle");
    VERIF(consomme == (size_t)n, "trame integre : consommee malgre le champ invalide");

    /* Tampon de sortie trop petit */
    uint8_t petit[4];
    VERIF(airc_encoder(AIRC_T_EVT, 1, charge, 4, petit, sizeof petit)
              == AIRC_TAMPON_TROP_PETIT,
          "tampon de sortie trop petit rejete");
}

/* ===========================================================================
 *  Analyseur en flux
 * ========================================================================= */
typedef struct { int nb; uint8_t types[64]; } Collecte;

static void collecter(const AircTrame *t, AircResultat r, void *ctx)
{
    (void)r;
    Collecte *c = (Collecte *)ctx;
    if (c->nb < 64) { c->types[c->nb] = t->type; }
    c->nb++;
}

static void test_analyseur(void)
{
    titre("Analyseur en flux");

    /* Trames VALIDES : charge dimensionnee pour le type. Encoder un EVT avec
       8 octets alors qu'il en attend 20 produit une trame integre mais
       malformee — cas teste separement plus bas. */
    AircTrame modele;
    memset(&modele, 0, sizeof modele);
    modele.type = AIRC_T_EVT;
    modele.u.evenement.type    = AIRC_EVT_IMPACT;
    modele.u.evenement.gravite = 3;

    uint8_t flux[1024];
    size_t  taille = 0;

    /* Ordures en tete, dont un demi-synchro pour piéger la resynchronisation */
    flux[taille++] = 0xDE; flux[taille++] = 0xAD; flux[taille++] = AIRC_SYNC0;

    for (int i = 0; i < 3; ++i) {
        modele.sequence = (uint16_t)i;
        int n = airc_encoder_trame(&modele, flux + taille, sizeof flux - taille);
        VERIF(n > 0, "encodage de la trame de test");
        taille += (size_t)n;
        flux[taille++] = 0xFF;   /* ordure entre deux trames */
    }

    AircAnalyseur a;
    airc_analyseur_init(&a);
    Collecte c = { 0, { 0 } };
    airc_analyseur_alimenter(&a, flux, taille, collecter, &c);

    VERIF(c.nb == 3, "les trois trames sont extraites malgre les ordures");
    VERIF(a.nb_trames_ok == 3, "compteur de trames coherent");
    VERIF(a.nb_octets_rejetes > 0, "les octets d'ordure sont comptes");

    /* Alimentation octet par octet : le resultat doit etre identique */
    airc_analyseur_init(&a);
    Collecte c2 = { 0, { 0 } };
    for (size_t i = 0; i < taille; ++i) {
        airc_analyseur_alimenter(&a, &flux[i], 1, collecter, &c2);
    }
    VERIF(c2.nb == 3,
          "⚠️ meme resultat en alimentant octet par octet — le flux radio "
          "n'arrive pas en trames alignees");

    /* Une trame coupee en deux appels */
    airc_analyseur_init(&a);
    Collecte c3 = { 0, { 0 } };
    uint8_t une[AIRC_TRAME_MAX];
    modele.sequence = 77;
    int n = airc_encoder_trame(&modele, une, sizeof une);
    airc_analyseur_alimenter(&a, une, 5, collecter, &c3);
    VERIF(c3.nb == 0, "trame partielle : rien n'est encore livre");
    airc_analyseur_alimenter(&a, une + 5, (size_t)n - 5, collecter, &c3);
    VERIF(c3.nb == 1, "trame livree une fois complete");

    /* ⚠️ Trame integre mais malformee : CRC bon, type connu, charge trop
       courte. Elle ne doit PAS etre livree, et surtout elle ne doit pas
       s'evaporer sans trace (CDC ENF-306). */
    airc_analyseur_init(&a);
    Collecte c4 = { 0, { 0 } };
    uint8_t courte[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    uint8_t mal[AIRC_TRAME_MAX];
    n = airc_encoder(AIRC_T_EVT, 1, courte, 8, mal, sizeof mal);
    airc_analyseur_alimenter(&a, mal, (size_t)n, collecter, &c4);
    VERIF(c4.nb == 0, "trame malformee non livree a l'analyse");
    VERIF(a.nb_malformees == 1,
          "⚠️ ENF-306 — la trame malformee est COMPTEE, elle ne disparait pas "
          "en silence");
    VERIF(a.nb_trames_ok == 0, "et elle n'est pas comptee comme valide");

    /* Invariant global : tout ce qui entre ressort dans exactement un compteur */
    airc_analyseur_init(&a);
    Collecte c5 = { 0, { 0 } };
    airc_analyseur_alimenter(&a, flux, taille, collecter, &c5);
    uint32_t comptees = a.nb_trames_ok + a.nb_type_inconnu + a.nb_malformees;
    VERIF(comptees == (uint32_t)c5.nb + a.nb_malformees,
          "aucune trame integre n'echappe aux compteurs");
}

/* ===========================================================================
 *  Plausibilite
 * ========================================================================= */
/* ⚠️ LE PREDICAT DE FIX — ajoute le 2 septembre 2026, apres que son absence
   ait fait EMETTRE DES COORDONNEES SANS FIX. Le message NAV-PVT porte toujours
   une latitude et une longitude, meme sans fix ; le firmware les recopiait et
   annoncait « fix connu ». Releve sur silicium, carte immobile en interieur :
   fix=0 et pourtant lat=-23492660 lon=151319010, une position en Australie.
   Tout l'aval s'y fiait — les deux charges radio ET une condition
   d'armement. */
static void test_fix_porte_position(void)
{
    titre("Fix GNSS — quel type porte VRAIMENT une position");

    VERIF(!airc_fix_porte_position(AIRC_FIX_AUCUN),
             "fixType 0 (pas de fix) : AUCUNE position");
    VERIF(airc_fix_porte_position(AIRC_FIX_ESTIME),
             "fixType 1 (estime) : position");
    VERIF(airc_fix_porte_position(AIRC_FIX_2D),
             "fixType 2 (2D) : position");
    VERIF(airc_fix_porte_position(AIRC_FIX_3D),
             "fixType 3 (3D) : position");
    VERIF(airc_fix_porte_position(AIRC_FIX_GNSS_ESTIME),
             "fixType 4 (GNSS + estime) : position");

    /* ⚠️ LE CAS QUI JUSTIFIE A LUI SEUL D'AVOIR ECRIT CE PREDICAT UNE FOIS.
       « Temps seul » EST un fix pour le recepteur : un test naif
       `type_fix != 0` l'accepterait et publierait une position inexistante.
       C'est exactement la forme du defaut qu'on vient de corriger. */
    VERIF(!airc_fix_porte_position(AIRC_FIX_TEMPS_SEUL),
             "fixType 5 (temps seul) : AUCUNE position — le piege du "
             "test naif « != 0 »");

    /* Toute valeur hors protocole est refusee : une trame corrompue ne doit
       pas pouvoir fabriquer une position. */
    VERIF(!airc_fix_porte_position(6u),  "fixType 6 inconnu : refuse");
    VERIF(!airc_fix_porte_position(255u), "fixType 255 (trame corrompue) : refuse");
}

static void test_plausibilite(void)
{
    titre("Plausibilite");

    /* --- ENF-303 : AUCUN controle de variation sur l'inertiel ----------- */
    int16_t x[2] = { 100, 16000 };   /* marche brutale : un impact reel */
    int16_t y[2] = { 0, 0 };
    int16_t z[2] = { 0, 0 };
    uint16_t d = airc_verifier_accel(x, y, z, 2, 1);  /* 1 mg par LSB */
    VERIF((d & AIRC_Q_SAUT) == 0,
          "⚠️ ENF-303 — une marche d'un echantillon N'EST PAS rejetee : "
          "c'est la signature d'un impact reel");
    VERIF((d & AIRC_Q_ECRETE) == AIRC_Q_ECRETE,
          "16000 mg depasse le seuil d'ecretage a 15500 : signale");

    int16_t xn[2] = { 100, 200 };
    d = airc_verifier_accel(xn, y, z, 2, 1);
    VERIF(d == AIRC_Q_OK, "valeurs nominales : aucun drapeau");

    /* --- Magnetometre : saturation nominale ------------------------------ */
    int16_t m[1] = { 30000 };
    int16_t m0[1] = { 0 };
    d = airc_verifier_magneto(m, m0, m0, 1, 1);
    VERIF((d & AIRC_Q_SATURE) == AIRC_Q_SATURE,
          "saturation de champ signalee — cas NOMINAL au-dela de ~1500 A");

    /* --- Valeur figee ---------------------------------------------------- */
    AircDetecteurFige f;
    airc_fige_init(&f, 5);
    bool fige = false;
    for (int i = 0; i < 10; ++i) { fige = airc_fige_maj(&f, 42); }
    VERIF(fige == true, "valeur identique repetee : detectee");

    airc_fige_init(&f, 5);
    for (int i = 0; i < 10; ++i) { fige = airc_fige_maj(&f, i); }
    VERIF(fige == false, "valeur qui bouge : pas de faux positif");

    /* --- GNSS ------------------------------------------------------------ */
    AircEtatGnss e;
    airc_gnss_init(&e);

    AircGnss g;
    memset(&g, 0, sizeof g);
    g.vitesse_nord_mms = 40000;   /* 40 m/s */
    g.nb_satellites    = 10;
    g.type_fix         = 3;
    d = airc_verifier_gnss(&g, &e);
    VERIF((d & AIRC_Q_HORS_BORNES) == 0, "40 m/s est plausible");
    VERIF((d & AIRC_Q_FIX_DEGRADE) == 0, "fix a 10 satellites : bon");

    g.vitesse_nord_mms = 200000;  /* 200 m/s = 720 km/h : impossible */
    d = airc_verifier_gnss(&g, &e);
    VERIF((d & AIRC_Q_HORS_BORNES) == AIRC_Q_HORS_BORNES,
          "200 m/s depasse l'impossibilite physique");

    memset(&g, 0, sizeof g);
    g.nb_satellites = 3;
    g.type_fix      = 1;
    d = airc_verifier_gnss(&g, &e);
    VERIF((d & AIRC_Q_FIX_DEGRADE) == AIRC_Q_FIX_DEGRADE,
          "3 satellites : fix degrade signale");

    /* Saut de vitesse entre deux fixes */
    airc_gnss_init(&e);
    memset(&g, 0, sizeof g);
    g.nb_satellites = 10; g.type_fix = 3;
    g.vitesse_nord_mms = 10000;
    (void)airc_verifier_gnss(&g, &e);
    g.vitesse_nord_mms = 60000;   /* +50 m/s en un fix : impossible */
    d = airc_verifier_gnss(&g, &e);
    VERIF((d & AIRC_Q_SAUT) == AIRC_Q_SAUT,
          "saut de vitesse impossible detecte (voie lente : legitime)");

    /* --- Environnement --------------------------------------------------- */
    AircEnv env;
    memset(&env, 0, sizeof env);
    env.pression_pa      = 101325;
    env.temperature_cdeg = 2000;
    VERIF(airc_verifier_env(&env, 0) == AIRC_Q_OK, "pression nominale acceptee");

    env.pression_pa = 5000;
    VERIF((airc_verifier_env(&env, 0) & AIRC_Q_HORS_BORNES) == AIRC_Q_HORS_BORNES,
          "50 hPa hors domaine du capteur");

    /* --- Cadence --------------------------------------------------------- */
    VERIF(airc_verifier_cadence(250, 250) == AIRC_Q_OK, "periode exacte : OK");
    VERIF(airc_verifier_cadence(260, 250) == AIRC_Q_OK, "+4 % dans la tolerance");
    VERIF(airc_verifier_cadence(300, 250) == AIRC_Q_DEFAUT_TEMPOREL,
          "+20 % hors tolerance");
    VERIF(airc_verifier_cadence(0, 250) == AIRC_Q_DEFAUT_TEMPOREL,
          "echantillon manque detecte");
}

/* ===========================================================================
 *  Registre — EX-03, EX-08
 * ========================================================================= */
static void test_registre(void)
{
    titre("Registre des sources");

    uint8_t nb = 0;
    const AircDescripteurSource *t = airc_registre_table(&nb);
    VERIF(t != NULL && nb > 0, "table accessible");

    const AircDescripteurSource *accel = airc_registre_trouver(AIRC_SRC_ACCEL);
    VERIF(accel != NULL, "accelerometre trouve");
    VERIF(accel->cadence_hz == 4000, "cadence accelerometre a 4 kHz");
    VERIF(accel->saut_max == 0,
          "⚠️ ENF-303 — saut_max VAUT ZERO sur l'accelerometre, et ce n'est "
          "pas un oubli");

    const AircDescripteurSource *gyro = airc_registre_trouver(AIRC_SRC_GYRO);
    VERIF(gyro != NULL && gyro->saut_max == 0, "idem sur le gyroscope");

    const AircDescripteurSource *gnss = airc_registre_trouver(AIRC_SRC_GNSS);
    VERIF(gnss != NULL && gnss->saut_max > 0,
          "le GNSS, voie lente, a bien un controle de variation");

    VERIF(airc_registre_trouver(0xEE) == NULL, "identifiant absent rend NULL");

    /* Toutes les sources experimentales portent le prefixe — EF-952 */
    for (uint8_t i = 0; i < nb; ++i) {
        if ((t[i].drapeaux & AIRC_SRC_F_EXPERIMENTAL) != 0u) {
            VERIF(strncmp(t[i].nom, "exp_", 4) == 0,
                  "⚠️ EF-952 — toute source experimentale porte le prefixe exp_");
        } else {
            VERIF(strncmp(t[i].nom, "exp_", 4) != 0,
                  "aucune source etablie ne porte le prefixe exp_");
        }
    }

    /* Masque et refus d'armer — EX-08, EF-904 */
    uint8_t presents[] = { AIRC_SRC_ACCEL, AIRC_SRC_GYRO, AIRC_SRC_GNSS };
    uint16_t m = airc_registre_masque(presents, 3);
    VERIF(m != 0, "masque construit");
    VERIF(airc_registre_obligatoires_presentes(m) == true,
          "les trois sources obligatoires presentes : armement possible");

    uint8_t incomplet[] = { AIRC_SRC_ACCEL, AIRC_SRC_GYRO };
    m = airc_registre_masque(incomplet, 2);
    VERIF(airc_registre_obligatoires_presentes(m) == false,
          "⚠️ GNSS manquant : le refus d'armer se declenche");
}

/* ===========================================================================
 *  Contrat de taille — les static_assert du protocole
 * ========================================================================= */
static void test_tailles(void)
{
    titre("Contrat de taille");

    uint8_t tampon[AIRC_TRAME_MAX];
    AircTrame t;

    struct { uint8_t type; int attendu; const char *nom; } cas[] = {
        { AIRC_T_HDR,       62, "HDR" },
        { AIRC_T_INCERT,     6, "INCERT" },  /* EF-613 : 3 x uint16_t pmille */
        /* ⚠️ 16 et pas 48. Le pied de run est GELE depuis la version 1 du
           format : les huit compteurs D9 qui l'avaient fait passer a 48 o
           vivent maintenant dans AIRC_T_DIAG. Voir la regle d'evolution en
           tete de airc_trames.h. */
        { AIRC_T_PIED,      16, "PIED" },
        { AIRC_T_DIAG,      36, "DIAG" },   /* D9 : t0 + 8 compteurs u32 */
        { AIRC_T_BATTEMENT, 32, "BATTEMENT" },
        { AIRC_T_GNSS,      42, "GNSS" },
        { AIRC_T_ENV,       16, "ENV" },
        { AIRC_T_SYS,       16, "SYS" },
        { AIRC_T_EVT,       20, "EVT" },
    };

    for (size_t i = 0; i < sizeof cas / sizeof cas[0]; ++i) {
        memset(&t, 0, sizeof t);
        t.type = cas[i].type;
        int n = airc_encoder_trame(&t, tampon, sizeof tampon);
        int charge = n - (int)AIRC_ENTETE_TAILLE - (int)AIRC_CRC_TAILLE;
        if (charge != cas[i].attendu) {
            printf("  ECHEC : %s serialise %d octets, la table en annonce %d\n",
                   cas[i].nom, charge, cas[i].attendu);
            g_echecs++;
        } else {
            g_reussis++;
        }
        VERIF(airc_taille_charge_attendue(cas[i].type) == cas[i].attendu,
              "la table de tailles est coherente avec la serialisation");
    }

    VERIF(airc_taille_charge_attendue(0xEE) == -1, "type inconnu rend -1");

    /* Le bloc plein doit tenir : c'est ce qui dimensionne AIRC_BLOC_ECH_MAX */
    VERIF(10u + 6u * AIRC_BLOC_ECH_MAX <= AIRC_CHARGE_MAX,
          "un bloc inertiel plein tient dans la charge maximale");
}

/* ===========================================================================
 *  Charges RADIO condensees — CDC EF-302, EF-304, defauts D2 et D3
 *
 *  ⚠️ POURQUOI CES TAILLES SONT DES TESTS ET PAS DES COMMENTAIRES.
 *  Le budget d'antenne des trois modes est calcule dessus (radio.cpp,
 *  radio_cadences_defaut). Quand la trame CHAUD portait la charge d'un
 *  `AircGnss` (42 o, paquet 50 o), la demande montait a 68,7 % du canal pour
 *  50 % accordes : le gestionnaire refusait une trame sur trois et la cadence
 *  d'etat tombait a 17,3 Hz pour 25 exiges — sans qu'aucun compteur visible ne
 *  bouge. Un octet de plus ici, et c'est la cadence en vol qui tombe.
 * ========================================================================= */
static void test_charges_radio(void)
{
    titre("Charges radio CHAUD et FROID — defauts D2 et D3");

    uint8_t tampon[64];

    /* --- 1. tailles sur le fil ------------------------------------------- */
    AircChaud c;
    memset(&c, 0, sizeof c);
    c.t0_us           = 987654u;
    c.latitude_udeg   = 45123456;
    c.longitude_udeg  = -1234567;   /* ouest : le signe doit survivre */
    c.vitesse_sol_cms = 4321u;
    c.drapeaux_qualite = AIRC_Q_FIX_DEGRADE;

    int n = airc_serialiser_chaud(&c, tampon, sizeof tampon);
    VERIF(n == (int)AIRC_CHAUD_TAILLE, "la charge CHAUD serialise 16 octets");
    VERIF(AIRC_ENTETE_TAILLE + AIRC_CHAUD_TAILLE + AIRC_CRC_TAILLE <= 29u,
          "⚠️ paquet CHAUD <= 29 octets — au-dela, EF-302a n'est plus tenable "
          "sous EF-304 (phase-0 §3.1 D2)");

    AircChaud rc;
    VERIF(airc_deserialiser_chaud(tampon, (uint8_t)n, &rc) == AIRC_OK,
          "la charge CHAUD se relit");
    VERIF(rc.t0_us == 987654u, "date de mesure du fix preservee");
    VERIF(rc.latitude_udeg == 45123456, "latitude preservee");
    VERIF(rc.longitude_udeg == -1234567, "longitude ouest preservee (signe)");
    VERIF(rc.vitesse_sol_cms == 4321u, "vitesse preservee");
    VERIF(rc.drapeaux_qualite == AIRC_Q_FIX_DEGRADE, "drapeaux preserves");

    /* --- 2. FROID porte la POSITION — defaut D3 --------------------------- */
    AircFroid f;
    memset(&f, 0, sizeof f);
    f.t0_us               = 555u;
    f.latitude_udeg       = 45123456;
    f.longitude_udeg      = 5987654;
    f.tension_batterie_mv = 7830u;
    f.courant_batterie_ma = -1200;   /* en charge : le signe compte (EF-256) */
    f.etat                = 4u;
    f.nb_satellites       = 12u;
    f.type_fix            = 3u;

    n = airc_serialiser_froid(&f, tampon, sizeof tampon);
    VERIF(n == (int)AIRC_FROID_TAILLE, "la charge FROID serialise 25 octets");

    AircFroid rf;
    VERIF(airc_deserialiser_froid(tampon, (uint8_t)n, &rf) == AIRC_OK,
          "la charge FROID se relit");
    VERIF(rf.latitude_udeg == 45123456 && rf.longitude_udeg == 5987654,
          "⚠️ EF-302c : la trame lente PORTE une position — en BALISE elle est "
          "la seule emise, et c'est elle qui dit ou est la voiture (D3)");
    VERIF(rf.courant_batterie_ma == -1200, "courant negatif preserve");
    VERIF(rf.type_fix == 3u && rf.nb_satellites == 12u, "qualite GNSS preservee");

    /* --- 3. une charge TROP COURTE est refusee, jamais completee ---------- */
    AircChaud partiel;
    VERIF(airc_deserialiser_chaud(tampon, (uint8_t)(AIRC_CHAUD_TAILLE - 1u),
                                  &partiel) == AIRC_LONGUEUR_INVALIDE,
          "une charge CHAUD tronquee est REFUSEE (pas de position 0,0 fabriquee)");
    /* Plus long est accepte : un emetteur plus recent peut ajouter des champs
       a la fin, et un decodeur ancien lit ce qu'il connait (EX-02). */
    VERIF(airc_deserialiser_chaud(tampon, (uint8_t)(AIRC_CHAUD_TAILLE + 4u),
                                  &partiel) == AIRC_OK,
          "une charge CHAUD plus longue reste lisible (EX-02)");

    /* --- 4. la conversion de vitesse SIGNALE quand elle borne ------------- */
    uint16_t drapeaux = AIRC_Q_OK;
    VERIF(airc_vitesse_mms_vers_cms(25000, &drapeaux) == 2500u
          && drapeaux == AIRC_Q_OK,
          "25 m/s -> 2500 cm/s, sans drapeau");
    drapeaux = AIRC_Q_OK;
    VERIF(airc_vitesse_mms_vers_cms(700000000, &drapeaux) == 65535u
          && (drapeaux & AIRC_Q_HORS_BORNES) != 0u,
          "⚠️ ENF-306 : une vitesse hors bornes est bornee ET SIGNALEE");
    drapeaux = AIRC_Q_OK;
    VERIF(airc_vitesse_mms_vers_cms(-1, &drapeaux) == 0u
          && (drapeaux & AIRC_Q_HORS_BORNES) != 0u,
          "une norme negative est signalee, pas convertie en grand entier");

    /* --- 5. le protocole laisse ces charges LIBRES ------------------------ */
    VERIF(airc_taille_charge_attendue(AIRC_T_CHAUD) == 0,
          "CHAUD : charge libre, le decodeur commun ne la structure pas");
    VERIF(airc_taille_charge_attendue(AIRC_T_FROID) == 0,
          "FROID : charge libre");
}


/* ===========================================================================
 *  Charge LIEN — CDC EF-309, EF-502
 *
 *  ⚠️ POURQUOI CE BANC EXISTE, ET POURQUOI IL EST DANS LE NOYAU COMMUN.
 *  Jusqu'au 2 septembre 2026, cette charge etait serialisee dans
 *  `firmware/sol/src/trame_lien.cpp` — un fichier qu'aucun banc natif ne
 *  compilait et qu'aucun consommateur autre que la station ne pouvait lire. La
 *  station mesurait donc le RSSI, l'emettait a chaque paquet, et le PC
 *  publiait `rssi_dbm = None` faute de format partage a decoder. Elle vit
 *  maintenant dans `commun/trame_lien.c`, et ces tests sont ce qui rend la
 *  disposition documentee VERIFIEE plutot que promise.
 *
 *  Ce qui est eprouve ici, dans l'ordre : l'aller-retour de TOUS les champs,
 *  la disposition octet par octet (c'est elle qui voyage, pas la structure),
 *  les refus, et le chemin complet station -> fil -> analyseur PC.
 * ========================================================================= */

typedef struct {
    int          nb;
    AircResultat resultat;
    uint8_t      type;
    uint8_t      longueur;
    uint8_t      charge[AIRC_CHARGE_MAX];
} CollecteLien;

static void collecter_lien(const AircTrame *t, AircResultat r, void *ctx)
{
    CollecteLien *c = (CollecteLien *)ctx;
    c->nb++;
    c->resultat = r;
    c->type     = t->type;
    c->longueur = t->longueur_charge;
    memcpy(c->charge, t->u.brut, t->longueur_charge);
}

/* Remplit chaque champ d'une valeur DISTINCTE : deux champs echanges par
   erreur dans la serialisation resteraient invisibles avec des zeros ou des
   valeurs repetees. */
static void lien_remplir(AircLienEtat *v)
{
    memset(v, 0, sizeof *v);
    v->drapeaux            = AIRC_LIEN_D_SILENCE | AIRC_LIEN_D_ENDORMISSEMENT;
    v->mode_radio_actif    = 2u;              /* BALISE */
    v->nb_trames_relayees  = 7u;
    v->t_reception_us      = 0x0123456789ABCDEFull;
    v->d_traitement_us     = 900001u;
    v->rssi_ddbm           = -1187;           /* -118,7 dBm : le signe compte */
    v->snr_ddb             = -95;             /* -9,5 dB : negatif en LoRa    */
    v->erreur_frequence_hz = -4321;
    v->longueur_paquet     = 250u;
    v->sequence_reference  = 65001u;
    v->pertes_paquet       = 13u;
    v->silence_ms          = 123456u;

    v->cumul_paquets            = 1001u;
    v->cumul_paquets_muets      = 1002u;
    v->cumul_trames_ok          = 1003u;
    v->cumul_type_inconnu       = 1004u;
    v->cumul_crc_faux           = 1005u;
    v->cumul_crc_lora           = 1006u;
    v->cumul_malformees         = 1007u;
    v->cumul_resync             = 1008u;
    v->cumul_octets_rejetes     = 1009u;
    v->cumul_pertes_sequence    = 1010u;
    v->cumul_sauts_ignores      = 1011u;
    v->cumul_relais_non_fideles = 1012u;
    v->cumul_blocs_usb_perdus   = 1013u;
    v->cumul_erreurs_radio      = 1014u;
    v->cumul_commandes_emises   = 1015u;
    v->cumul_cmd_refusees       = 1016u;
    v->cumul_pont_troncatures   = 1017u;
    v->cumul_pont_erreurs_encodage = 1018u;
}

static void test_trame_lien(void)
{
    titre("Charge LIEN — station sol, EF-309");

    AircLienEtat v;
    lien_remplir(&v);

    uint8_t charge[AIRC_LIEN_TAILLE_CHARGE];
    size_t  n = airc_lien_serialiser(&v, charge, sizeof charge);
    VERIF(n == (size_t)AIRC_LIEN_TAILLE_CHARGE,
          "la charge LIEN serialise 106 octets");

    /* --- 1. aller-retour : AUCUN champ ne se perd ------------------------- */
    /* Pre-remplie de 0xEE : un champ que le deserialiseur oublierait ne
       ressortirait pas a zero par hasard, il ressortirait a 0xEEEE... et le
       test le verrait. */
    AircLienEtat r;
    memset(&r, 0xEE, sizeof r);
    VERIF(airc_lien_deserialiser(charge, n, &r) == true,
          "la charge LIEN se relit");

    VERIF(r.drapeaux == v.drapeaux
          && (r.drapeaux & AIRC_LIEN_D_ENDORMISSEMENT) != 0u,
          "⚠️ EF-255 : le drapeau d'endormissement survit — sans lui le PC "
          "prendrait un sommeil ANNONCE pour un silence radio");
    VERIF(r.mode_radio_actif == 2u, "mode radio actif preserve");
    VERIF(r.nb_trames_relayees == 7u, "nombre de trames relayees preserve");
    VERIF(r.t_reception_us == 0x0123456789ABCDEFull,
          "horodatage de reception 64 bits preserve (EF-502)");
    VERIF(r.d_traitement_us == 900001u, "duree de traitement preservee");
    VERIF(r.rssi_ddbm == -1187, "RSSI negatif preserve (signe et valeur)");
    VERIF(r.snr_ddb == -95, "SNR negatif preserve");
    VERIF(r.erreur_frequence_hz == -4321, "erreur de frequence negative preservee");
    VERIF(r.longueur_paquet == 250u, "longueur du paquet preservee");
    VERIF(r.sequence_reference == 65001u, "sequence de reference preservee");
    VERIF(r.pertes_paquet == 13u, "pertes du paquet preservees");
    VERIF(r.silence_ms == 123456u, "duree de silence preservee");

    VERIF(r.cumul_paquets == 1001u && r.cumul_paquets_muets == 1002u
          && r.cumul_trames_ok == 1003u && r.cumul_type_inconnu == 1004u
          && r.cumul_crc_faux == 1005u && r.cumul_crc_lora == 1006u,
          "cumuls 1 a 6 preserves, dans l'ordre");
    VERIF(r.cumul_malformees == 1007u && r.cumul_resync == 1008u
          && r.cumul_octets_rejetes == 1009u && r.cumul_pertes_sequence == 1010u
          && r.cumul_sauts_ignores == 1011u && r.cumul_relais_non_fideles == 1012u,
          "cumuls 7 a 12 preserves, dans l'ordre");
    VERIF(r.cumul_blocs_usb_perdus == 1013u && r.cumul_erreurs_radio == 1014u
          && r.cumul_commandes_emises == 1015u && r.cumul_cmd_refusees == 1016u
          && r.cumul_pont_troncatures == 1017u
          && r.cumul_pont_erreurs_encodage == 1018u,
          "⚠️ ENF-306 : les six derniers cumuls — dont commandes refusees, "
          "troncatures et erreurs d'encodage du pont — arrivent jusqu'au bout");

    /* --- 2. la DISPOSITION SUR LE FIL, octet par octet -------------------- */
    /* C'est elle qui voyage, pas la structure C. Ces trois ancres tiennent le
       tableau documente dans trame_lien.h : debut, milieu et FIN de charge. */
    VERIF(charge[0] == (uint8_t)AIRC_LIEN_VERSION_CHARGE,
          "octet 0 = numero de version de charge");
    VERIF(charge[4] == 0xEFu && charge[5] == 0xCDu && charge[6] == 0xABu
          && charge[7] == 0x89u && charge[8] == 0x67u && charge[9] == 0x45u
          && charge[10] == 0x23u && charge[11] == 0x01u,
          "offset 4 : horodatage u64 en petit-boutiste");
    VERIF(charge[16] == 0x5Du && charge[17] == 0xFBu,
          "offset 16 : RSSI i16 petit-boutiste (-1187 = 0xFB5D)");
    VERIF(charge[102] == 0xFAu && charge[103] == 0x03u
          && charge[104] == 0x00u && charge[105] == 0x00u,
          "offset 102 : le DERNIER cumul est bien le dernier des 106 octets");

    /* --- 3. la sentinelle « je ne sais pas » --------------------------- */
    /* ⚠️ 0x8000 vaut -32768. Un lecteur qui divise par 10 sans tester la
       sentinelle publie « -3276,8 dBm » : un nombre, dans la bonne unite,
       parfaitement faux. Il doit donc voyager INTACT jusqu'au lecteur, qui
       seul peut dire « inconnu » (pc/protocole.py, lire_lien). */
    v.rssi_ddbm = AIRC_LIEN_RSSI_INDISPONIBLE;
    v.snr_ddb   = AIRC_LIEN_SNR_INDISPONIBLE;
    n = airc_lien_serialiser(&v, charge, sizeof charge);
    memset(&r, 0xEE, sizeof r);
    VERIF(n == (size_t)AIRC_LIEN_TAILLE_CHARGE
          && airc_lien_deserialiser(charge, n, &r)
          && r.rssi_ddbm == AIRC_LIEN_RSSI_INDISPONIBLE
          && r.snr_ddb == AIRC_LIEN_SNR_INDISPONIBLE,
          "⚠️ la sentinelle INDISPONIBLE traverse intacte : « je ne sais pas » "
          "ne doit jamais devenir -3276,8 dBm");

    /* --- 4. les refus ----------------------------------------------------- */
    uint8_t petit[AIRC_LIEN_TAILLE_CHARGE];
    memset(petit, 0xA5, sizeof petit);
    VERIF(airc_lien_serialiser(&v, petit, AIRC_LIEN_TAILLE_CHARGE - 1u) == 0u,
          "un tampon trop petit fait REFUSER la serialisation");
    VERIF(petit[0] == 0xA5u && petit[AIRC_LIEN_TAILLE_CHARGE - 1u] == 0xA5u,
          "⚠️ et elle n'ecrit RIEN avant de refuser — le controle de taille "
          "est en entree, pas apres coup");
    VERIF(airc_lien_serialiser(NULL, charge, sizeof charge) == 0u,
          "serialisation d'un etat nul refusee");

    VERIF(airc_lien_deserialiser(charge, AIRC_LIEN_TAILLE_CHARGE - 1u, &r) == false,
          "une charge LIEN tronquee est REFUSEE (jamais completee de zeros)");
    VERIF(airc_lien_deserialiser(charge, AIRC_LIEN_TAILLE_CHARGE + 1u, &r) == false,
          "une charge LIEN plus longue est refusee : la version, pas la "
          "longueur, porte l'evolution de ce format");
    VERIF(airc_lien_deserialiser(NULL, AIRC_LIEN_TAILLE_CHARGE, &r) == false,
          "charge nulle refusee");

    const uint8_t version_juste = charge[0];
    charge[0] = (uint8_t)(version_juste + 1u);
    VERIF(airc_lien_deserialiser(charge, AIRC_LIEN_TAILLE_CHARGE, &r) == false,
          "⚠️ une version de charge INCONNUE est refusee, pas lue « au mieux » "
          "— sinon le PC publierait un RSSI credible et faux");
    charge[0] = 0u;
    VERIF(airc_lien_deserialiser(charge, AIRC_LIEN_TAILLE_CHARGE, &r) == false,
          "version 0 refusee");
    charge[0] = version_juste;

    /* --- 5. le chemin complet : station -> fil -> analyseur PC ------------- */
    /* La charge LIEN reste LIBRE pour le decodeur generique (EX-01) : un outil
       qui ne la connait pas doit traverser la trame sans erreur. Celui qui la
       connait recupere la charge brute et appelle le deserialiseur — c'est
       exactement ce que fait `pc/protocole.py`. */
    VERIF(airc_taille_charge_attendue(AIRC_T_LIEN) == 0,
          "LIEN : charge libre pour le decodeur generique");

    uint8_t trame[AIRC_TRAME_MAX];
    int taille = airc_encoder((uint8_t)AIRC_T_LIEN, 65001u, charge,
                              (uint8_t)AIRC_LIEN_TAILLE_CHARGE,
                              trame, sizeof trame);
    VERIF(taille == (int)(AIRC_ENTETE_TAILLE + AIRC_LIEN_TAILLE_CHARGE
                          + AIRC_CRC_TAILLE),
          "la trame LIEN complete fait 114 octets sur le fil");

    AircAnalyseur a;
    airc_analyseur_init(&a);
    CollecteLien c;
    memset(&c, 0, sizeof c);
    airc_analyseur_alimenter(&a, trame, (size_t)taille, collecter_lien, &c);

    VERIF(c.nb == 1 && c.type == (uint8_t)AIRC_T_LIEN,
          "la trame LIEN traverse l'analyseur");
    VERIF(c.resultat == AIRC_TYPE_INCONNU,
          "⚠️ EX-01 : le decodeur generique la rend en TYPE_INCONNU, ce qui "
          "n'est pas une erreur — la charge brute est conservee");
    VERIF(c.longueur == (uint8_t)AIRC_LIEN_TAILLE_CHARGE
          && memcmp(c.charge, charge, AIRC_LIEN_TAILLE_CHARGE) == 0,
          "la charge ressort du fil octet pour octet");

    AircLienEtat bout;
    memset(&bout, 0xEE, sizeof bout);
    VERIF(airc_lien_deserialiser(c.charge, c.longueur, &bout)
          && bout.rssi_ddbm == AIRC_LIEN_RSSI_INDISPONIBLE
          && bout.cumul_pont_erreurs_encodage == 1018u
          && bout.t_reception_us == 0x0123456789ABCDEFull,
          "⚠️ la chaine station -> fil -> lecteur se ferme avec UN SEUL code : "
          "c'est tout l'objet du deplacement dans le noyau commun");
}


/* ===========================================================================
 *  Estimateur d'etat — CDC EX-16
 *
 *  C'est du code critique : il tournera a bord en phase C, dans une boucle a
 *  echeance dure, sur un vehicule qui actionne des surfaces aerodynamiques.
 * ========================================================================= */

#define PRES(a, b, tol)  (fabsf((a) - (b)) < (tol))

static void test_estimateur(void)
{
    titre("Estimateur — initialisation et alignement");

    AircEstimateur e;
    airc_est_init(&e, NULL);
    VERIF(e.initialise, "initialise");
    VERIF(airc_est_sain(&e), "sain a l'initialisation");
    VERIF(PRES(e.q[0], 1.0f, 1e-6f), "quaternion identite");

    /* Alignement a plat : l'accelerometre mesure +g sur Z corps */
    float a_plat[3] = { 0.0f, 0.0f, -AIRC_G_MS2 };   /* force specifique, Z-bas */
    airc_est_aligner(&e, a_plat);
    float rtl[3];
    airc_est_angles(&e, rtl);
    VERIF(PRES(rtl[0], 0.0f, 0.01f), "a plat : roulis nul");
    VERIF(PRES(rtl[1], 0.0f, 0.01f), "a plat : tangage nul");

    /* Alignement incline de 30 degres en roulis */
    airc_est_init(&e, NULL);
    float s30 = 0.5f, c30 = 0.8660254f;
    float a_incl[3] = { 0.0f, -AIRC_G_MS2 * s30, -AIRC_G_MS2 * c30 };
    airc_est_aligner(&e, a_incl);
    airc_est_angles(&e, rtl);
    VERIF(PRES(rtl[0], 0.5236f, 0.02f), "roulis de 30 degres retrouve");

    /* Chute libre : rien a aligner, l'etat ne doit pas etre corrompu */
    airc_est_init(&e, NULL);
    float a_nul[3] = { 0.0f, 0.0f, 0.0f };
    airc_est_aligner(&e, a_nul);
    VERIF(airc_est_sain(&e), "chute libre : l'etat reste sain");

    titre("Estimateur — prediction");

    airc_est_init(&e, NULL);
    airc_est_aligner(&e, a_plat);

    /* Au repos, l'attitude ne doit pas deriver */
    float g_nul[3] = { 0.0f, 0.0f, 0.0f };
    for (int i = 0; i < 4000; ++i) {
        airc_est_predire(&e, g_nul, a_plat, 0.00025f);   /* 4 kHz, 1 s */
    }
    airc_est_angles(&e, rtl);
    VERIF(PRES(rtl[0], 0.0f, 0.01f) && PRES(rtl[1], 0.0f, 0.01f),
          "1 s au repos : aucune derive d'attitude");
    VERIF(airc_est_sain(&e), "sain apres 4000 predictions");

    /* Rotation pure de 90 degres en lacet en 1 s */
    airc_est_init(&e, NULL);
    airc_est_aligner(&e, a_plat);
    float g_lacet[3] = { 0.0f, 0.0f, 1.5707963f };   /* pi/2 rad/s */
    for (int i = 0; i < 1000; ++i) {
        airc_est_predire(&e, g_lacet, a_plat, 0.001f);
    }
    airc_est_angles(&e, rtl);
    VERIF(PRES(rtl[2], 1.5707963f, 0.02f),
          "rotation de 90 degres en lacet integree correctement");

    /* dt aberrant : doit etre rejete sans corrompre l'etat */
    airc_est_init(&e, NULL);
    airc_est_aligner(&e, a_plat);
    airc_est_predire(&e, g_lacet, a_plat, -1.0f);
    airc_est_predire(&e, g_lacet, a_plat, 100.0f);
    airc_est_predire(&e, g_lacet, a_plat, 0.0f);
    VERIF(e.nb_predictions == 0,
          "⚠️ dt aberrant rejete : un horodatage corrompu ferait diverger le "
          "filtre en un pas");
    VERIF(airc_est_sain(&e), "etat intact apres dt aberrants");

    titre("Estimateur — mise a jour vitesse");

    airc_est_init(&e, NULL);
    airc_est_aligner(&e, a_plat);

    float v_mes[3] = { 25.0f, 0.0f, 0.0f };
    for (int i = 0; i < 50; ++i) {
        for (int k = 0; k < 100; ++k) { airc_est_predire(&e, g_nul, a_plat, 0.001f); }
        airc_est_maj_vitesse(&e, v_mes);
    }
    VERIF(PRES(e.v[0], 25.0f, 0.5f),
          "la vitesse converge vers l'ancre Doppler");
    VERIF(airc_est_incertitude_vitesse(&e) < 0.2f,
          "l'incertitude de vitesse se resserre");

    titre("Estimateur — LES PORTES");

    /* --- porte de gravite : rejet sous acceleration --- */
    airc_est_init(&e, NULL);
    airc_est_aligner(&e, a_plat);
    float a_forte[3] = { 20.0f, 0.0f, -AIRC_G_MS2 };   /* ~2 g longitudinal */
    bool applique = airc_est_maj_gravite(&e, a_forte, g_nul);
    VERIF(applique == false,
          "⚠️ gravite REJETEE sous 2 g — sinon le filtre lirait une inclinaison "
          "de 63 degres");

    /* --- porte de gravite : rejet en rotation --- */
    float g_vite[3] = { 0.0f, 0.0f, 3.0f };
    applique = airc_est_maj_gravite(&e, a_plat, g_vite);
    VERIF(applique == false, "gravite rejetee en rotation rapide");

    /* --- porte de gravite : acceptation en quasi-statique --- */
    applique = airc_est_maj_gravite(&e, a_plat, g_nul);
    VERIF(applique == true, "gravite acceptee en quasi-statique");

    /* --- ⚠️ LA PORTE QUI SAUVE L'ANGLE DE DERIVE — CDC EF-606b --- */
    airc_est_init(&e, NULL);
    airc_est_aligner(&e, a_plat);

    applique = airc_est_maj_cap(&e, 1.0f, 2.0f, 0.0f);
    VERIF(applique == false,
          "cap rejete sous 5 m/s : la route GNSS y est trop bruitee");

    applique = airc_est_maj_cap(&e, 1.0f, 40.0f, 8.0f);
    VERIF(applique == false,
          "⚠️ EF-606b — cap REJETE sous 8 m/s2 lateraux : c'est ce qui empeche "
          "le filtre d'effacer une derive de 25 degres au moment ou on la mesure");

    applique = airc_est_maj_cap(&e, 1.0f, 40.0f, 0.5f);
    VERIF(applique == true, "cap accepte en ligne droite etablie");
    VERIF(e.nb_rejets_porte == 2, "les rejets de porte sont comptes");

    /* Repliement de l'innovation de cap autour de +/- pi */
    airc_est_init(&e, NULL);
    airc_est_aligner(&e, a_plat);
    for (int i = 0; i < 40; ++i) { airc_est_maj_cap(&e, 3.0f, 40.0f, 0.0f); }
    airc_est_angles(&e, rtl);
    VERIF(PRES(rtl[2], 3.0f, 0.2f), "cap converge vers 3,0 rad");

    airc_est_init(&e, NULL);
    airc_est_aligner(&e, a_plat);
    for (int i = 0; i < 40; ++i) { airc_est_maj_cap(&e, -3.0f, 40.0f, 0.0f); }
    airc_est_angles(&e, rtl);
    VERIF(PRES(rtl[2], -3.0f, 0.2f),
          "⚠️ cap converge vers -3,0 rad sans faire le tour : l'innovation est "
          "repliee dans (-pi, pi]");

    titre("Estimateur — biais gyro et acceleration NED");

    /* Un biais gyro constant doit etre appris */
    airc_est_init(&e, NULL);
    airc_est_aligner(&e, a_plat);
    float biais_reel = 0.02f;
    float g_biaise[3] = { 0.0f, 0.0f, biais_reel };
    for (int i = 0; i < 400; ++i) {
        for (int k = 0; k < 25; ++k) { airc_est_predire(&e, g_biaise, a_plat, 0.001f); }
        airc_est_maj_cap(&e, 0.0f, 40.0f, 0.0f);
        airc_est_maj_gravite(&e, a_plat, g_biaise);
    }
    VERIF(fabsf(e.b_gyro[2] - biais_reel) < 0.015f,
          "le biais gyro de lacet est appris");

    /* Acceleration NED : gravite retiree — CDC EF-604 */
    airc_est_init(&e, NULL);
    airc_est_aligner(&e, a_plat);
    float a_ned[3];
    airc_est_accel_ned(&e, a_plat, a_ned);
    VERIF(PRES(a_ned[0], 0.0f, 0.05f) && PRES(a_ned[1], 0.0f, 0.05f)
          && PRES(a_ned[2], 0.0f, 0.05f),
          "⚠️ EF-604 — au repos, l'acceleration NED est NULLE : la gravite est "
          "retiree au moyen de l'attitude, jamais supposee");

    float a_avant[3] = { 5.0f, 0.0f, -AIRC_G_MS2 };
    airc_est_accel_ned(&e, a_avant, a_ned);
    VERIF(PRES(a_ned[0], 5.0f, 0.1f), "acceleration longitudinale correcte");

    titre("Estimateur — stabilite numerique");

    /* 200 000 pas : c'est ce que subit le filtre sur une session touring.
       En simple precision, une forme de covariance mal choisie diverge bien
       avant. C'est ce que la forme de Joseph doit empecher. */
    airc_est_init(&e, NULL);
    airc_est_aligner(&e, a_plat);
    unsigned graine = 12345u;
    for (int i = 0; i < 200000; ++i) {
        graine = graine * 1103515245u + 12345u;
        float bruit = (float)((graine >> 16) & 0x7FFFu) / 32767.0f - 0.5f;
        float gr[3] = { bruit * 0.01f, bruit * 0.01f, bruit * 0.01f };
        float ac[3] = { bruit * 0.1f, bruit * 0.1f, -AIRC_G_MS2 + bruit * 0.1f };
        airc_est_predire(&e, gr, ac, 0.00025f);
        if ((i % 400) == 0) {
            float vv[3] = { 0.0f, 0.0f, 0.0f };
            airc_est_maj_vitesse(&e, vv);
            airc_est_maj_gravite(&e, ac, gr);
        }
    }
    VERIF(airc_est_sain(&e),
          "⚠️ sain apres 200 000 pas — la forme de Joseph garantit la symetrie "
          "et la positivite de la covariance en simple precision");
    VERIF(e.nb_predictions == 200000, "toutes les predictions comptees");
    /* ⚠️ L'incertitude PAR AXE, pas la moyenne. A l'arret, le lacet est
       REELLEMENT inobservable : ni magnetometre utilisable, ni route GNSS.
       Un filtre honnete doit l'annoncer, et c'est ce qu'on verifie ici. */
    float sig[3];
    airc_est_incertitude_attitude_axes(&e, sig);
    VERIF(sig[0] < 0.1f && sig[1] < 0.1f,
          "roulis et tangage restent contraints par la reference de gravite");
    VERIF(sig[2] > 1.0f,
          "⚠️ le lacet reste ANNONCE COMME INCONNU a l'arret — c'est correct, "
          "aucune mesure ne le contraint. Moyenner les axes masquerait ce fait.");
    airc_est_angles(&e, rtl);
    VERIF(fabsf(rtl[0]) < 0.05f && fabsf(rtl[1]) < 0.05f,
          "et l'assiette reste juste apres 200 000 pas");

    /* Detection de divergence : une covariance corrompue DOIT etre vue */
    e.P[0] = 1e30f;
    VERIF(airc_est_sain(&e) == false,
          "⚠️ une covariance divergente est DETECTEE, pas subie — le PC doit "
          "pouvoir annoncer un mode degrade plutot que publier une attitude fausse");

    airc_est_init(&e, NULL);
    e.q[0] = 5.0f;
    VERIF(airc_est_sain(&e) == false, "un quaternion non unitaire est detecte");
}

/* ========================================================================= */
int main(void)
{
    printf("=========================================\n");
    printf("  AI_RC — tests de firmware/commun/\n");
    printf("=========================================\n");

    test_crc();
    test_aller_retour();
    test_pied_gele_et_diag();
    test_type_inconnu();
    test_robustesse_decodeur();
    test_analyseur();
    test_plausibilite();
    test_fix_porte_position();
    test_registre();
    test_tailles();
    test_charges_radio();
    test_trame_lien();
    test_estimateur();

    printf("\n=========================================\n");
    printf("  %d reussis, %d echecs\n", g_reussis, g_echecs);
    printf("=========================================\n");

    return (g_echecs == 0) ? 0 : 1;
}
