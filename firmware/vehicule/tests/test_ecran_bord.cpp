/* ===========================================================================
 *  AI_RC — banc des ecrans OLED de bord, SANS MATERIEL
 *
 *  ---------------------------------------------------------------------------
 *  POURQUOI CE FICHIER EXISTE — mandat ecran du 6 aout 2026
 *  ---------------------------------------------------------------------------
 *
 *  Troisieme passage sur cet ecran : « debordement, mal cadre, display
 *  bizarre des infos ». Les deux premiers n'avaient AUCUN banc pour les
 *  suivre. Celui-ci garde deux choses, mesurees et non supposees :
 *
 *    1. LA LARGEUR. AUTOTEST_OLED_COLONNES valait 21 alors que l'ecran offre
 *       128 px et que la police 5x7 est a chasse FIXE de 5 px/car (verifie
 *       dans le fichier de police lui-meme, voir autotest.h) : 21 x 5 = 105 px
 *       sur 128, VINGT-TROIS PIXELS PERDUS A DROITE. Ce banc verifie
 *       l'arithmetique (static_assert, deja garde a la compilation) ET, cas
 *       par cas, qu'un texte legitime de bonne longueur (le libelle de
 *       blocage le plus long possible, 24 caracteres) tient desormais entier
 *       — il ne tenait PAS a 21 colonnes.
 *
 *    2. LA TRONCATURE SILENCIEUSE. Deux chaines de `etats.cpp` (fichier hors
 *       jeton de ce lot, donc jamais raccourci ici) depassent la largeur
 *       utile MEME A 25 COLONNES :
 *         - motif d'energie « etat de charge initial inconnu » (31 car.)
 *         - motif de refus  « position hors du terrain declare » (33 car.)
 *       Ce banc prouve qu'elles sont desormais MARQUEES ('>' final) et non
 *       lues comme un message complet qui s'arrete par hasard.
 *
 *  `ecran_bord.cpp` ne parle a AUCUN peripherique : entrees scalaires,
 *  buffer en sortie. Il se compile et se verifie donc integralement sur PC.
 *
 *  ---------------------------------------------------------------------------
 *  COMPILATION ET EXECUTION
 *  ---------------------------------------------------------------------------
 *    cd firmware/vehicule
 *    pio test -e native_test_ecran_bord
 *  ou directement :
 *    cd firmware/vehicule/tests
 *    g++ -std=gnu++17 -Wall -Wextra -Wshadow -Wdouble-promotion -Wformat=2 \
 *        -fsanitize=address,undefined -fno-sanitize-recover=all \
 *        -I../src \
 *        ../src/ecran_bord.cpp test_ecran_bord.cpp \
 *        -o /tmp/test_ecran_bord && /tmp/test_ecran_bord
 * ========================================================================= */

#include "ecran_bord.h"

#include <cstdio>
#include <cstring>

static unsigned g_verifs = 0;
static unsigned g_echecs = 0;

static void verifier(bool condition, const char* libelle)
{
    g_verifs++;
    if (!condition) {
        g_echecs++;
        printf("  ECHEC : %s\n", libelle);
    }
}

static bool contient(const char* hay, const char* aiguille)
{
    return hay != nullptr && aiguille != nullptr && strstr(hay, aiguille) != nullptr;
}

/* Verifie l'invariant qui doit tenir sur TOUT ecran, quel que soit le cas :
 * aucune ligne ne depasse le tampon (impossible par construction, mais c'est
 * exactement le genre de garantie qu'un debordement de tableau a deja violee
 * une fois sur ce projet — voir principal.cpp), et aucune ligne au-dela de
 * AUTOTEST_OLED_LIGNES n'existe meme (garanti par le TYPE du tableau : c'est
 * le compilateur, pas un test, qui l'empeche). */
static void verifier_bornes(
    const char lignes[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u],
    const char* libelle)
{
    for (uint8_t i = 0u; i < AUTOTEST_OLED_LIGNES; ++i) {
        g_verifs++;
        const size_t n = strlen(lignes[i]);
        if (n > AUTOTEST_OLED_COLONNES) {
            g_echecs++;
            printf("  ECHEC : %s — ligne %u fait %zu car., limite %u\n",
                   libelle, (unsigned)i, n, (unsigned)AUTOTEST_OLED_COLONNES);
        }
    }
}

/* ===========================================================================
 *  1. Largeur reelle de l'ecran — la mesure, pas l'estimation
 * ========================================================================= */

static void test_largeur_ecran(void)
{
    printf("Largeur ecran vs police\n");

    /* Le static_assert d'autotest.h a deja arrete la compilation si ce test
       etait faux ; on le revalide ici a l'execution pour que le nombre
       apparaisse dans la capture du banc, pas seulement dans un header. */
    const unsigned utilises_px = AUTOTEST_OLED_COLONNES * AIRC_OLED_LARGEUR_GLYPHE_PX;
    printf("  %u colonnes x %u px = %u px sur %u px d'ecran (%u px de garde)\n",
           (unsigned)AUTOTEST_OLED_COLONNES, (unsigned)AIRC_OLED_LARGEUR_GLYPHE_PX,
           utilises_px, (unsigned)AIRC_OLED_LARGEUR_PX,
           (unsigned)AIRC_OLED_LARGEUR_PX - utilises_px);
    verifier(utilises_px <= AIRC_OLED_LARGEUR_PX,
             "les colonnes tiennent dans la largeur reelle de l'ecran");

    /* ⚠️ Non-regression du defaut constate le 6 aout : l'ANCIENNE valeur
       (21 colonnes) laissait 23 px inutilises sur 128. La nouvelle doit
       laisser une garde NETTEMENT plus petite. */
    verifier((AIRC_OLED_LARGEUR_PX - utilises_px) < 10u,
             "la largeur reelle de l'ecran est exploitee (moins de 10 px perdus)");
}

/* ===========================================================================
 *  2. `ecran_champ` — la primitive de troncature marquee
 * ========================================================================= */

static void test_ecran_champ(void)
{
    printf("ecran_champ — troncature marquee\n");

    char court[8];
    airc::ecran_champ(court, sizeof court, "abc");
    verifier(strcmp(court, "abc") == 0, "chaine courte : recopiee telle quelle");

    char pile[6];
    airc::ecran_champ(pile, sizeof pile, "abcde");   /* 5 car. dans un tampon de 6 */
    verifier(strcmp(pile, "abcde") == 0,
             "chaine qui tombe EXACTEMENT sur la taille du tampon : intacte");

    char coupe[6];
    airc::ecran_champ(coupe, sizeof coupe, "abcdefgh");   /* 8 car., tampon de 6 */
    verifier(strlen(coupe) == 5u, "chaine trop longue : tronquee a la taille du tampon");
    verifier(coupe[4] == '>',
             "chaine trop longue : le dernier caractere visible est '>', pas un "
             "fragment du mot d'origine");

    /* Le marqueur ne doit JAMAIS faire deborder le tampon lui-meme. */
    verifier(coupe[5] == '\0', "le tampon reste termine par le nul, meme marque");
}

static void test_compteur_court(void)
{
    printf("compteur_court — l'ecretage se voit\n");
    unsigned v = 0xFFFFu;

    verifier(strcmp(airc::compteur_court(&v, 0ul), "") == 0 && v == 0u,
             "0 : pas de suffixe");
    verifier(strcmp(airc::compteur_court(&v, 999ul), "") == 0 && v == 999u,
             "999 : encore la valeur exacte, pas de suffixe");
    verifier(strcmp(airc::compteur_court(&v, 1000ul), "+") == 0 && v == 999u,
             "1000 : ecrete a 999, suffixe '+'");
    verifier(strcmp(airc::compteur_court(&v, 123456ul), "+") == 0 && v == 999u,
             "123456 : ecrete a 999, suffixe '+' — jamais '456' isole");
}

/* ===========================================================================
 *  3. Ecran de stand — 6 lignes
 * ========================================================================= */

static airc::EcranStandEntrees entrees_nominales(void)
{
    airc::EcranStandEntrees e;
    memset(&e, 0, sizeof e);
    e.nom_etat           = "STAND";
    e.vitesse_kmh         = 0;
    e.type_fix            = 0u;
    e.nb_satellites       = 0u;
    e.energie_valide      = true;
    e.tension_mv          = 7800u;
    e.charge_pct          = 82u;
    e.etat_sd             = "prete";
    e.tampon_pct          = 3u;
    e.radio_connue        = true;
    e.radio_occupation_pct = 12u;
    e.radio_rejets        = 0ul;
    e.radio_evenements    = 4ul;
    return e;
}

static void test_stand_nominal(void)
{
    printf("Ecran de stand — cas nominal\n");
    char l[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u];
    airc::EcranStandEntrees e = entrees_nominales();

    airc::construire_ecran_stand(e, l);
    verifier_bornes(l, "stand nominal");

    verifier(contient(l[0], "STAND"), "ligne 0 : etat present");
    verifier(contient(l[2], "7800mV"), "ligne 2 : tension presente");
    verifier(contient(l[2], "82%"), "ligne 2 : charge presente");
    verifier(contient(l[3], "prete"), "ligne 3 : etat SD present");
    verifier(contient(l[5], "rf 12%"), "ligne 5 : occupation radio presente");

    for (uint8_t i = 0u; i < AUTOTEST_OLED_LIGNES; ++i) {
        g_verifs++;
        if (strchr(l[i], '>') != NULL) {
            g_echecs++;
            printf("  ECHEC : cas nominal, ligne %u marquee tronquee a tort : "
                   "« %s »\n", (unsigned)i, l[i]);
        }
    }
}

static void test_stand_etat_refroidissement(void)
{
    /* ⚠️ NON-REGRESSION PRECISE : "AI_RC REFROIDISSEMENT" fait EXACTEMENT
       21 caracteres — la limite de l'ANCIENNE largeur d'ecran. Ce cas fixe
       la valeur pour que personne ne la retreicisse par megarde. */
    printf("Ecran de stand — etat le plus long (REFROIDISSEMENT)\n");
    char l[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u];
    airc::EcranStandEntrees e = entrees_nominales();
    e.nom_etat = "REFROIDISSEMENT";

    airc::construire_ecran_stand(e, l);
    verifier_bornes(l, "stand REFROIDISSEMENT");

    verifier(strcmp(l[0], "AI_RC REFROIDISSEMENT") == 0,
             "le nom d'etat le plus long tient ENTIER, sans marque de troncature");
}

static void test_stand_blocage_libelle_max(void)
{
    /* ⚠️ CAS QUI PROUVE LA CORRECTION DE LARGEUR : "C14 Valeurs incoherentes"
       fait 24 caracteres. A l'ANCIENNE largeur (21 colonnes) cette ligne
       etait tronquee ("C14 Valeurs incoheren"), perdant "tes" — un mot
       coupe qui ne se voyait meme pas comme coupe. A 25 colonnes elle tient
       ENTIERE. config.cpp documente le libelle le plus long : 20 caracteres
       ASCII maximum ; avec le code (3 lettres) et l'espace, 24 est le pire
       cas reel de ce champ. */
    printf("Ecran de stand — libelle de blocage au pire cas (24 car.)\n");
    char l[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u];
    airc::EcranStandEntrees e = entrees_nominales();
    e.blocage_actif    = true;
    e.code_blocage     = "C14";
    e.libelle_blocage  = "Valeurs incoherentes";   /* 20 car., le pire documente */

    airc::construire_ecran_stand(e, l);
    verifier_bornes(l, "stand blocage pire cas");

    verifier(strcmp(l[4], "C14 Valeurs incoherentes") == 0,
             "le pire libelle de blocage documente (24 car.) tient ENTIER a "
             "25 colonnes — il ne tenait PAS a 21");
}

static void test_stand_motif_energie_trop_long(void)
{
    /* Chaine REELLE de etats.cpp:etats_nom_motif_energie(ENERGIE_SOC_INITIAL_
       INCONNU). Fichier hors jeton de ce lot : on ne la raccourcit pas ici,
       on prouve qu'elle est MARQUEE plutot que coupee en silence. */
    printf("Ecran de stand — motif d'energie trop long pour tenir\n");
    char l[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u];
    airc::EcranStandEntrees e = entrees_nominales();
    e.energie_valide = false;
    e.tension_mv      = 4200u;
    e.motif_energie   = "etat de charge initial inconnu";   /* 31 car. */

    airc::construire_ecran_stand(e, l);
    verifier_bornes(l, "stand motif energie trop long");

    verifier(strlen(l[2]) == AUTOTEST_OLED_COLONNES,
             "la ligne deborde reellement : elle occupe tout le tampon");
    verifier(l[2][AUTOTEST_OLED_COLONNES - 1u] == '>',
             "la troncature du motif d'energie est MARQUEE, jamais silencieuse");
}

static void test_stand_refus_trop_long(void)
{
    /* Chaine REELLE de etats.cpp:etats_nom_refus(REFUS_HORS_TERRAIN). C'est
       LA SEULE ligne qui dit pourquoi l'armement est refuse : la perdre en
       silence serait exactement le defaut que ce projet combat. */
    printf("Ecran de stand — motif de refus trop long pour tenir\n");
    char l[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u];
    airc::EcranStandEntrees e = entrees_nominales();
    e.refus_actif = true;
    e.nom_refus   = "position hors du terrain declare";   /* 33 car. */

    airc::construire_ecran_stand(e, l);
    verifier_bornes(l, "stand refus trop long");

    verifier(strlen(l[4]) == AUTOTEST_OLED_COLONNES,
             "la ligne de refus deborde reellement : tampon plein");
    verifier(l[4][AUTOTEST_OLED_COLONNES - 1u] == '>',
             "la troncature du motif de refus est MARQUEE, jamais silencieuse");
}

static void test_stand_compteurs_ecretes(void)
{
    printf("Ecran de stand — compteurs radio ecretes\n");
    char l[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u];
    airc::EcranStandEntrees e = entrees_nominales();
    e.radio_rejets     = 5000ul;
    e.radio_evenements = 12345ul;

    airc::construire_ecran_stand(e, l);
    verifier_bornes(l, "stand compteurs ecretes");

    verifier(contient(l[5], "rj999+"), "rejets ecretes a 999+ (jamais un chiffre nu)");
    verifier(contient(l[5], "ev999+"), "evenements ecretes a 999+");
}

static void test_stand_radio_inconnue(void)
{
    printf("Ecran de stand — aucun instantane radio publie\n");
    char l[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u];
    airc::EcranStandEntrees e = entrees_nominales();
    e.radio_connue = false;

    airc::construire_ecran_stand(e, l);
    verifier_bornes(l, "stand radio inconnue");

    verifier(contient(l[5], "rf --%"),
             "sans instantane, aucune occupation n'est inventee (pas de 0 %)");
}

/* ===========================================================================
 *  4. Ecran de blocage — 4 lignes sur 6
 * ========================================================================= */

static void test_blocage_court(void)
{
    printf("Ecran de blocage — cas court\n");
    char l[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u];

    airc::construire_ecran_blocage("B1", "microSD REFUS", l);
    verifier_bornes(l, "blocage court");

    verifier(strcmp(l[0], "ARMEMENT REFUSE") == 0, "ligne 0 : le verdict");
    verifier(contient(l[1], "B1"), "ligne 1 : le code");
    verifier(contient(l[2], "microSD REFUS"), "ligne 2 : le libelle");
    verifier(contient(l[3], "corriger au stand"), "ligne 3 : l'instruction");
    /* ⚠️ Cet ecran n'ecrit QUE 4 lignes sur les 6 disponibles — c'est
       `oled_ecran(l, 4u)` (principal.cpp) qui borne l'affichage reel, mais
       le tampon lui-meme doit rester propre au-dela : aucune ligne fantome. */
    verifier(l[4][0] == '\0', "ligne 4 : jamais touchee, reste vide");
    verifier(l[5][0] == '\0', "ligne 5 : jamais touchee, reste vide");
}

static void test_blocage_code_null(void)
{
    /* Defense en profondeur : un appelant qui passerait NULL par erreur ne
       doit pas planter (ASan le verifierait de toute facon), et ne doit pas
       laisser un tampon non termine. */
    printf("Ecran de blocage — code/libelle NULL\n");
    char l[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u];

    airc::construire_ecran_blocage(NULL, NULL, l);
    verifier_bornes(l, "blocage NULL");
    verifier(strcmp(l[0], "ARMEMENT REFUSE") == 0, "ligne 0 tient malgre les NULL");
}

/* ===========================================================================
 *  5. Point d'entree
 * ========================================================================= */

int main(void)
{
    printf("=== banc ecran_bord.cpp — vehicule ===\n");

    test_largeur_ecran();
    test_ecran_champ();
    test_compteur_court();
    test_stand_nominal();
    test_stand_etat_refroidissement();
    test_stand_blocage_libelle_max();
    test_stand_motif_energie_trop_long();
    test_stand_refus_trop_long();
    test_stand_compteurs_ecretes();
    test_stand_radio_inconnue();
    test_blocage_court();
    test_blocage_code_null();

    printf("=== %u verifications, %u echecs ===\n", g_verifs, g_echecs);
    return (g_echecs == 0u) ? 0 : 1;
}
