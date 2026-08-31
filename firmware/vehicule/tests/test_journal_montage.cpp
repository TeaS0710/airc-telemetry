/* ===========================================================================
 *  AI_RC — banc du MONTAGE DE LA CARTE, avec une fausse carte injectee
 *
 *  POURQUOI CE FICHIER EXISTE : inventaire.md §4.4, lot J1 — defaut M1.
 *
 *  LE DEFAUT QU'IL DOIT VOIR, tel que le silicium l'a imprime le 5 aout 2026 :
 *      [sd] montage REFUSE
 *      [boot] journal : REFUSE (defaut 5)
 *  Defaut 5 = CARTE_SATUREE. Le journal annoncait UNE CARTE PLEINE SUR UNE
 *  CARTE ABSENTE, et envoyait l'operateur faire de la place sur une carte
 *  vide. C'est l'embleme du defaut que ce projet combat : pas un plantage,
 *  une valeur fausse d'apparence juste, sur laquelle on decide.
 *
 *  CHAINE DU DEFAUT, etablie en lisant SdFat 2.3.1 (voir tests/faux/SdFat.h,
 *  qui la reproduit ligne par ligne) :
 *      SdCardFactory::newCard() rend TOUJOURS l'adresse de sa carte, meme
 *      apres un echec  ->  `card()` non nul apres un begin() rate
 *   -> Journal::monter_carte() concluait « deja montee » et sautait le montage
 *   -> relever_espace_libre() lisait 0 octet libre sur un volume non monte
 *   -> 0 <= marge de 8 Mo  ->  CARTE_SATUREE
 *
 *  CE QUE CE BANC PROUVE, dans cet ordre :
 *    1. que la fausse carte ment EXACTEMENT comme SdFat (sinon elle ne prouve
 *       rien) ;
 *    2. TEMOIN DE REGRESSION : l'ancienne logique, reecrite ici telle qu'elle
 *       etait, rend bien CARTE_SATUREE sur cette carte — le banc aurait donc
 *       attrape le defaut d'origine ;
 *    3. qu'apres un montage rate, `initialiser()` ne rend JAMAIS CARTE_SATUREE,
 *       mais MONTAGE_REFUSE (11) ;
 *    4. que « jamais tente » (12) et « tente et refuse » (11) sont deux
 *       diagnostics distincts, parce qu'ils appellent deux gestes distincts ;
 *    5. qu'une declaration « montee » CONTREDITE par le volume est refusee et
 *       comptee, au lieu d'etre crue ;
 *    6. ⚠️ QUE LE JOURNAL N'EMET RIEN APRES UN MONTAGE RATE — zero acces au
 *       support, zero prise du verrou de bus. C'est la seconde moitie du
 *       correctif : sans elle, le journal ecrirait sur le bus SPI PARTAGE avec
 *       la centrale inertielle en croyant la carte montee, et le faux
 *       diagnostic serait devenu une corruption de bus silencieuse ;
 *    7. que CARTE_SATUREE reste atteignable la ou elle est VRAIE : volume
 *       ouvert, place insuffisante.
 *
 *  ⚠️ IL N'EXISTE PAS ENCORE D'ENVIRONNEMENT `native` DANS platformio.ini (un
 *  autre lot s'en charge). Ce banc se compile donc a la main :
 *
 *    cd firmware/vehicule/tests
 *    g++ -std=c++17 -Wall -Wextra -Wshadow -fsanitize=address,undefined \
 *        -I faux -I ../src -I ../../commun \
 *        test_journal_montage.cpp ../src/journal.cpp ../src/tampon.cpp \
 *        ../../commun/airc_trames.c ../../commun/airc_crc.c \
 *        ../../commun/airc_registre.c \
 *        -o /tmp/test_journal_montage && /tmp/test_journal_montage
 *
 *  ⚠️ C'est le MEME `journal.cpp` que celui de la carte : seules les entetes
 *  materielles sont fausses (tests/faux/), et elles sont fausses de facon
 *  DOCUMENTEE et VERIFIEE.
 * ========================================================================= */

#include "journal.h"

#include <stdio.h>
#include <string.h>

CompteursSupport g_acces_support = {0, 0, 0, 0, 0, 0};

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

static void verifier_egal(long obtenu, long attendu, const char* libelle)
{
    g_verifs++;
    if (obtenu != attendu) {
        g_echecs++;
        printf("  ECHEC : %s — attendu %ld, obtenu %ld\n", libelle, attendu, obtenu);
    }
}

/* --- ce que l'operateur voit reellement : l'annonce ----------------------- */
static int32_t g_dernier_code_annonce = -1;
static uint8_t g_derniere_gravite = 0;
static unsigned g_nb_annonces = 0;

static void annonce_de_banc(const AircEvenement& evenement, void* contexte)
{
    (void)contexte;
    g_nb_annonces++;
    g_derniere_gravite = evenement.gravite;
    /* poser_defaut() met le code de defaut dans valeur_a : c'est ce chiffre
     * qui part a la radio, a l'OLED et dans le log. C'est LUI qui mentait. */
    g_dernier_code_annonce = evenement.valeur_a;
}

/* --- verrou de bus SPI : on compte les prises ----------------------------- */
static unsigned g_prises_bus = 0;
static void prendre_bus_de_banc(void) { g_prises_bus++; }
static void rendre_bus_de_banc(void) {}

static void remettre_a_zero_les_compteurs(void)
{
    memset(&g_acces_support, 0, sizeof g_acces_support);
    g_prises_bus = 0;
    g_nb_annonces = 0;
    g_dernier_code_annonce = -1;
    g_derniere_gravite = 0;
}

/* --- configuration de journal, valide et sans surprise -------------------- */
static airc::ConfigJournal config_de_banc(SPIClass* bus)
{
    airc::ConfigJournal c;
    memset(&c, 0, sizeof c);
    c.mode                        = airc::ModeJournal::CONTINU;
    c.taille_bloc_o               = airc::JOURNAL_TAILLE_BLOC_DEFAUT_O;
    c.periode_battement_us        = airc::JOURNAL_PERIODE_BATTEMENT_DEFAUT_US;
    c.marge_carte_min_o           = airc::JOURNAL_MARGE_CARTE_DEFAUT_O;  /* 8 Mo */
    c.nb_battements_differes_max  = airc::JOURNAL_BATTEMENTS_DIFFERES_MAX;
    c.tension_vidange_mv          = 3300u;
    c.confirmations_tension       = 3u;
    c.seuil_tampon_pct            = 80u;
    c.hysteresis_tampon_pct       = 10u;
    c.bus_spi                     = bus;
    c.broche_cs                   = 47;      /* [S1] LilyGO issue #140 */
    c.frequence_hz                = 10000000u;
    c.prendre_bus                 = prendre_bus_de_banc;
    c.rendre_bus                  = rendre_bus_de_banc;
    return c;
}

/* ===========================================================================
 *  TEMOIN DE REGRESSION — l'ANCIENNE logique, reecrite telle qu'elle etait
 *
 *  ⚠️ Ce n'est pas du code mort : c'est la preuve que ce banc voit le defaut.
 *  Un banc ecrit APRES le correctif et qui ne verifie que le correctif ne
 *  demontre rien sur le defaut d'origine. Les deux lignes ci-dessous sont la
 *  copie fidele de `Journal::monter_carte()` + `relever_espace_libre()` +
 *  test de marge, tels qu'ils etaient avant le 6 aout 2026.
 * ========================================================================= */
static int ancien_diagnostic(SdFs& carte, uint32_t marge_o)
{
    if (carte.card() != nullptr) {
        /* « deja montee » — la conclusion fausse */
        const uint64_t libres =
            (uint64_t)carte.freeClusterCount() * (uint64_t)carte.bytesPerCluster();
        if (libres <= (uint64_t)marge_o) {
            return (int)airc::DefautJournal::CARTE_SATUREE;   /* 5 */
        }
        return (int)airc::DefautJournal::AUCUN;
    }
    return (int)airc::DefautJournal::CARTE_ABSENTE;           /* 3 */
}

/* ========================================================================= */

int main(void)
{
    printf("=== banc du montage de la carte — journal.cpp (lot J1) ===\n");

    static SPIClass bus_factice;
    static airc::Tampon tampon;
    static airc::SequenceurTrames sequenceur;
    static airc::CompteursSources compteurs;

    airc::ConfigTampon ct;
    memset(&ct, 0, sizeof ct);
    ct.taille_o            = 256u * 1024u;      /* puissance de deux, >= 64 ko */
    ct.debit_nominal_o_s   = 32u * 1024u;
    ct.pre_declenchement_s = 1u;
    verifier(tampon.initialiser(ct), "le tampon du banc s'initialise");

    /* -------------------------------------------------------------------
     *  1. FIDELITE DU FAUX — sans elle, tout le reste ne prouve rien
     * ------------------------------------------------------------------- */
    printf("\n1. la fausse carte ment-elle comme SdFat 2.3.1 ?\n");
    {
        SdFs carte;
        verifier(carte.card() == nullptr,
                 "avant tout begin() : card() est nul (SdFat.h:401)");
        verifier_egal((long)carte.fatType(), 0, "avant tout begin() : fatType() vaut 0");

        carte.regler_montage(false);
        const bool monte = carte.begin_de_banc();
        verifier(!monte, "begin() rate rend false");
        verifier(carte.card() != nullptr,
                 "⚠️ APRES UN begin() RATE : card() est NON NUL (SdCard.h:75)");
        verifier_egal((long)carte.fatType(), 0,
                      "apres un begin() rate : fatType() vaut 0 (aucun volume)");
        verifier_egal((long)carte.freeClusterCount(), 0,
                      "apres un begin() rate : freeClusterCount() vaut 0");
        verifier_egal((long)carte.bytesPerCluster(), 0,
                      "apres un begin() rate : bytesPerCluster() vaut 0");
    }

    /* -------------------------------------------------------------------
     *  2. TEMOIN DE REGRESSION — l'ancienne logique dit « carte saturee »
     * ------------------------------------------------------------------- */
    printf("\n2. temoin : l'ancienne logique sur une carte non montee\n");
    {
        SdFs carte;
        carte.regler_montage(false);
        (void)carte.begin_de_banc();
        const int code = ancien_diagnostic(carte, airc::JOURNAL_MARGE_CARTE_DEFAUT_O);
        verifier_egal((long)code, 5,
                      "l'ancienne logique rend bien CARTE_SATUREE (5) — le defaut du "
                      "premier allumage, reproduit");
    }

    /* -------------------------------------------------------------------
     *  3. LA SORTIE EXIGEE — montage rate : jamais CARTE_SATUREE
     * ------------------------------------------------------------------- */
    printf("\n3. montage RATE, etat deduit de l'objet (surcharge de transition)\n");
    {
        SdFs carte;
        carte.regler_montage(false);
        (void)carte.begin_de_banc();          /* c'est principal.cpp qui monte */

        remettre_a_zero_les_compteurs();
        airc::Journal* journal = new airc::Journal();
        const airc::ConfigJournal cj = config_de_banc(&bus_factice);
        const bool ok = journal->initialiser(tampon, sequenceur, compteurs, carte,
                                             cj, annonce_de_banc, nullptr);

        verifier(!ok, "initialiser() refuse");
        verifier((int)journal->defaut() != 5,
                 "⚠️ LE POINT DU LOT : defaut() n'est PAS CARTE_SATUREE");
        verifier_egal((long)(int)journal->defaut(), 11,
                      "defaut() vaut MONTAGE_REFUSE (11)");
        verifier((int)journal->montage_carte() == (int)airc::MontageCarte::REFUSE,
                 "montage_carte() vaut REFUSE");
        verifier(journal->etat() == airc::EtatJournal::DEFAUT,
                 "etat() vaut DEFAUT");

        /* Ce que l'operateur voit reellement partir a la radio et a l'OLED. */
        verifier_egal((long)g_dernier_code_annonce, 11,
                      "l'evenement annonce porte 11, et non 5");
        verifier_egal((long)g_derniere_gravite, 3, "annonce en gravite WARNING");

        /* ⚠️ LA SECONDE MOITIE DU CORRECTIF : rien n'a ete emis. */
        verifier_egal((long)g_acces_support.nb_begin, 0,
                      "⚠️ le journal n'a PAS monte la carte (monteur unique, Q4)");
        verifier_egal((long)g_acces_support.nb_free_cluster_count, 0,
                      "l'espace libre n'a meme pas ete releve");
        verifier_egal((long)(g_acces_support.nb_exists + g_acces_support.nb_mkdir
                             + g_acces_support.nb_open + g_acces_support.nb_write), 0,
                      "aucun acces au support");
        verifier_egal((long)g_prises_bus, 0,
                      "⚠️ le verrou du bus SPI partage n'a jamais ete pris");

        airc::StatsJournal st;
        journal->lire_stats(st);
        verifier_egal((long)st.nb_declarations_montage_contredites, 0,
                      "aucune declaration contredite : personne n'a menti ici");

        /* Et il reste muet ensuite : aucun run ne s'ouvre sur une carte absente. */
        AircEnteteRun entete;
        memset(&entete, 0, sizeof entete);
        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        airc::HorodatageRtc h;
        memset(&h, 0, sizeof h);
        verifier(!journal->ouvrir_run(entete, incert, h, 1000u),
                 "ouvrir_run() refuse apres un montage rate");
        verifier(!journal->servir(2000u), "servir() refuse apres un montage rate");
        verifier(!journal->fermer_run(3000u, true),
                 "fermer_run() refuse : aucun run n'a pu s'ouvrir");
        verifier_egal((long)(g_acces_support.nb_open + g_acces_support.nb_mkdir
                             + g_acces_support.nb_write), 0,
                      "⚠️ toujours aucun acces au support apres ouvrir/servir/fermer");
        verifier_egal((long)g_prises_bus, 0,
                      "⚠️ toujours aucune prise du bus partage avec la centrale");
        delete journal;
    }

    /* -------------------------------------------------------------------
     *  4. JAMAIS TENTE — un autre diagnostic, parce qu'un autre geste
     * ------------------------------------------------------------------- */
    printf("\n4. montage JAMAIS TENTE\n");
    {
        SdFs carte;                            /* aucun begin() n'a eu lieu */
        remettre_a_zero_les_compteurs();
        airc::Journal* journal = new airc::Journal();
        const airc::ConfigJournal cj = config_de_banc(&bus_factice);
        const bool ok = journal->initialiser(tampon, sequenceur, compteurs, carte,
                                             cj, annonce_de_banc, nullptr);
        verifier(!ok, "initialiser() refuse");
        verifier_egal((long)(int)journal->defaut(), 12,
                      "defaut() vaut MONTAGE_NON_TENTE (12), pas MONTAGE_REFUSE");
        verifier((int)journal->montage_carte() == (int)airc::MontageCarte::JAMAIS_TENTE,
                 "montage_carte() vaut JAMAIS_TENTE");
        verifier_egal((long)g_acces_support.nb_begin, 0,
                      "le journal n'a toujours pas monte la carte");
        delete journal;
    }

    /* -------------------------------------------------------------------
     *  5. DECLARATION EXPLICITE — l'interface que principal.cpp doit cabler
     * ------------------------------------------------------------------- */
    printf("\n5. etat DECLARE par l'appelant (interface CarteJournal)\n");
    {
        SdFs carte;
        carte.regler_montage(false);
        (void)carte.begin_de_banc();

        remettre_a_zero_les_compteurs();
        airc::Journal* journal = new airc::Journal();
        const airc::ConfigJournal cj = config_de_banc(&bus_factice);
        airc::CarteJournal declaration;
        declaration.systeme_de_fichiers = &carte;
        declaration.montage             = airc::MontageCarte::REFUSE;
        verifier(!journal->initialiser(tampon, sequenceur, compteurs, declaration,
                                       cj, annonce_de_banc, nullptr),
                 "REFUSE declare : initialiser() refuse");
        verifier_egal((long)(int)journal->defaut(), 11, "defaut() vaut MONTAGE_REFUSE");

        declaration.montage = airc::MontageCarte::JAMAIS_TENTE;
        verifier(!journal->initialiser(tampon, sequenceur, compteurs, declaration,
                                       cj, annonce_de_banc, nullptr),
                 "JAMAIS_TENTE declare : initialiser() refuse");
        verifier_egal((long)(int)journal->defaut(), 12, "defaut() vaut MONTAGE_NON_TENTE");
        delete journal;
    }

    /* -------------------------------------------------------------------
     *  6. DECLARATION CONTREDITE — on ne croit pas sur parole
     * ------------------------------------------------------------------- */
    printf("\n6. « MONTEE » declare sur un volume qui n'est pas ouvert\n");
    {
        SdFs carte;
        carte.regler_montage(false);
        (void)carte.begin_de_banc();

        remettre_a_zero_les_compteurs();
        airc::Journal* journal = new airc::Journal();
        const airc::ConfigJournal cj = config_de_banc(&bus_factice);
        airc::CarteJournal declaration;
        declaration.systeme_de_fichiers = &carte;
        declaration.montage             = airc::MontageCarte::MONTEE;
        verifier(!journal->initialiser(tampon, sequenceur, compteurs, declaration,
                                       cj, annonce_de_banc, nullptr),
                 "declaration contredite : initialiser() refuse");
        verifier_egal((long)(int)journal->defaut(), 11,
                      "defaut() vaut MONTAGE_REFUSE, jamais CARTE_SATUREE");
        airc::StatsJournal st;
        journal->lire_stats(st);
        verifier_egal((long)st.nb_declarations_montage_contredites, 1,
                      "le desaccord entre modules est COMPTE, pas absorbe");
        verifier_egal((long)g_prises_bus, 0, "et rien n'est parti sur le bus");

        /* Pointeur nul avec « MONTEE » : meme refus, aucun dereferencement. */
        declaration.systeme_de_fichiers = nullptr;
        verifier(!journal->initialiser(tampon, sequenceur, compteurs, declaration,
                                       cj, annonce_de_banc, nullptr),
                 "MONTEE sans objet : initialiser() refuse");
        verifier_egal((long)(int)journal->defaut(), 11, "defaut() vaut MONTAGE_REFUSE");
        delete journal;
    }

    /* -------------------------------------------------------------------
     *  7. CARTE REELLEMENT MONTEE — le journal doit demarrer
     * ------------------------------------------------------------------- */
    printf("\n7. carte montee et spacieuse : le journal demarre\n");
    {
        SdFs carte;
        carte.regler_montage(true);
        carte.regler_espace(4096u, 32u * 1024u);      /* 128 Mo libres */
        verifier(carte.begin_de_banc(), "le montage reussit");

        remettre_a_zero_les_compteurs();
        airc::Journal* journal = new airc::Journal();
        const airc::ConfigJournal cj = config_de_banc(&bus_factice);
        airc::CarteJournal declaration;
        declaration.systeme_de_fichiers = &carte;
        declaration.montage             = airc::MontageCarte::MONTEE;
        verifier(journal->initialiser(tampon, sequenceur, compteurs, declaration,
                                      cj, annonce_de_banc, nullptr),
                 "initialiser() accepte");
        verifier_egal((long)(int)journal->defaut(), 0, "aucun defaut");
        verifier(journal->etat() == airc::EtatJournal::PRET, "etat() vaut PRET");
        verifier((int)journal->montage_carte() == (int)airc::MontageCarte::MONTEE,
                 "montage_carte() vaut MONTEE");
        verifier_egal((long)g_acces_support.nb_free_cluster_count, 1,
                      "l'espace libre a ete releve UNE fois");
        verifier(g_prises_bus > 0u,
                 "le verrou du bus a ete pris pour ce releve — et pas avant");
        airc::StatsJournal st;
        journal->lire_stats(st);
        verifier_egal((long)st.octets_libres_estimes, 4096L * 32L * 1024L,
                      "l'espace libre releve est celui de la carte");
        delete journal;
    }

    /* -------------------------------------------------------------------
     *  8. CARTE MONTEE ET PLEINE — « carte saturee » redevient vraie
     * ------------------------------------------------------------------- */
    printf("\n8. carte montee mais pleine : CARTE_SATUREE, et c'est exact\n");
    {
        SdFs carte;
        carte.regler_montage(true);
        carte.regler_espace(4u, 32u * 1024u);         /* 128 ko libres < 8 Mo */
        (void)carte.begin_de_banc();

        remettre_a_zero_les_compteurs();
        airc::Journal* journal = new airc::Journal();
        const airc::ConfigJournal cj = config_de_banc(&bus_factice);
        airc::CarteJournal declaration;
        declaration.systeme_de_fichiers = &carte;
        declaration.montage             = airc::MontageCarte::MONTEE;
        verifier(!journal->initialiser(tampon, sequenceur, compteurs, declaration,
                                       cj, annonce_de_banc, nullptr),
                 "initialiser() refuse");
        verifier_egal((long)(int)journal->defaut(), 5,
                      "defaut() vaut CARTE_SATUREE (5) — atteignable la ou c'est VRAI");
        verifier_egal((long)g_dernier_code_annonce, 5, "l'annonce porte 5");
        delete journal;
    }

    /* -------------------------------------------------------------------
     *  9. LES CODES SONT FIGES — ils partent dans les traces
     * ------------------------------------------------------------------- */
    printf("\n9. numerotation des defauts (elle s'imprime, elle ne bouge pas)\n");
    verifier_egal((long)(int)airc::DefautJournal::CARTE_ABSENTE, 3, "CARTE_ABSENTE = 3");
    verifier_egal((long)(int)airc::DefautJournal::CARTE_SATUREE, 5, "CARTE_SATUREE = 5");
    verifier_egal((long)(int)airc::DefautJournal::APPEL_HORS_COEUR_0, 10,
                  "APPEL_HORS_COEUR_0 = 10");
    verifier_egal((long)(int)airc::DefautJournal::MONTAGE_REFUSE, 11, "MONTAGE_REFUSE = 11");
    verifier_egal((long)(int)airc::DefautJournal::MONTAGE_NON_TENTE, 12,
                  "MONTAGE_NON_TENTE = 12");

    /* -------------------------------------------------------------------
     * 10. LA DEDUCTION, EXERCEE POUR ELLE-MEME
     * ------------------------------------------------------------------- */
    printf("\n10. montage_deduit() sur les trois situations\n");
    {
        SdFs vierge;
        verifier((int)airc::montage_deduit(vierge) == (int)airc::MontageCarte::JAMAIS_TENTE,
                 "objet vierge -> JAMAIS_TENTE");
        SdFs ratee;
        ratee.regler_montage(false);
        (void)ratee.begin_de_banc();
        verifier((int)airc::montage_deduit(ratee) == (int)airc::MontageCarte::REFUSE,
                 "begin() rate -> REFUSE");
        SdFs bonne;
        bonne.regler_montage(true);
        (void)bonne.begin_de_banc();
        verifier((int)airc::montage_deduit(bonne) == (int)airc::MontageCarte::MONTEE,
                 "begin() reussi -> MONTEE");
    }

    printf("\n=== %u verifications, %u echecs ===\n", g_verifs, g_echecs);
    return (g_echecs == 0) ? 0 : 1;
}
