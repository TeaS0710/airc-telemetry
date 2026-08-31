/* ===========================================================================
 *  AI_RC — banc des commandes physiques (boutons.cpp)
 *
 *  POURQUOI CE FICHIER EXISTE : inventaire.md §4.7, lot S1.
 *  CDC EF-504 : armer, marquer, demander un resume — un seul bouton, trois
 *  commandes distinguees par la DUREE d'appui, et une confirmation
 *  OBLIGATOIRE avant tout armement (boutons.h : « ARMER NE PART JAMAIS SUR
 *  UN APPUI UNIQUE »).
 *
 *  `boutons.cpp` NE LIT AUCUNE BROCHE : on lui donne l'etat electrique et la
 *  date, il rend des commandes. Il se teste donc entierement en temps
 *  simule, sans materiel.
 *
 *  CE QUE CE BANC PROUVE :
 *    1. l'anti-rebond ignore une transition electrique trop breve ;
 *    2. les trois classes de duree (court/moyen/long) produisent les trois
 *       commandes attendues (MARQUE/RESUME/proposition d'ARMER) ;
 *    3. la confirmation d'armement : appui court confirme, appui long
 *       bascule ARMER<->DESARMER, appui moyen annule, et la proposition
 *       EXPIRE seule apres AIRC_SOL_CONFIRMATION_MS ;
 *    4. un bouton bloque (> AIRC_SOL_BOUTON_BLOQUE_MS) est compte, ne
 *       produit AUCUNE commande, et annule une proposition en attente sur
 *       n'importe quel bouton ;
 *    5. un bouton deja enfonce au demarrage (BOOT maintenu au flash) est
 *       ignore jusqu'a son relachement, puis redevient normal ;
 *    6. les boutons dedies annulent une proposition en cours et emettent
 *       leur commande sans passer par la classification de duree ;
 *    7. la file de sortie ne perd aucune commande sans la compter
 *       (ENF-306).
 *
 *  MODELE DE TEMPS : chaque appui simule traverse EXACTEMENT les memes
 *  etapes qu'une vraie scrutation (front electrique -> confirmation
 *  anti-rebond -> ... -> front de relachement -> confirmation anti-rebond),
 *  de sorte que la duree mesuree par le module soit EXACTE, pas approchee —
 *  voir `appuyer_relacher()`.
 *
 *  COMPILATION :
 *    cd firmware/sol && ../../.venv-pio/bin/pio test -e native -f test_boutons
 *  ========================================================================= */

#include "boutons.h"

#include <cstdio>
#include <cstring>

#include "commande_sol.h"
#include "config_sol.h"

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

static void verifier_egal(unsigned long obtenu, unsigned long attendu, const char *libelle)
{
    g_verifs++;
    if (obtenu != attendu) {
        g_echecs++;
        printf("  ECHEC : %s — attendu %lu, obtenu %lu\n", libelle, attendu, obtenu);
    }
}

/* ---------------------------------------------------------------------------
 *  Aides de simulation
 * ------------------------------------------------------------------------- */

static const uint64_t AR_US = (uint64_t)(AIRC_SOL_BOUTON_ANTIREBOND_MS + 1) * 1000ull;

static void console_init(AircConsole *c, bool marque = false, bool resume = false,
                         bool principal_deja_enfonce = false)
{
    bool presents[AIRC_BTN_NB] = {true, marque, resume};
    bool appuyes[AIRC_BTN_NB]  = {principal_deja_enfonce, false, false};
    airc_console_init(c, presents, appuyes, 0);
}

/* Simule un appui-relachement EXACT du bouton `id`, en partant de `t0_us`,
 * pour une duree mesuree par le module de PILE `duree_visee_ms` (l'anti-
 * rebond consomme du temps a l'entree ET a la sortie ; ce decalage est
 * compense pour que la duree mesuree soit exacte). `t0_us` doit avancer
 * d'un appel a l'autre pour ne pas chevaucher un appui precedent. Rend le
 * t_us du dernier appel (relachement confirme), pour enchainer. */
static uint64_t appuyer_relacher(AircConsole *c, AircIdBouton id, uint64_t t0_us,
                                 uint32_t duree_visee_ms)
{
    bool ap[AIRC_BTN_NB] = {false, false, false};

    /* front electrique de l'appui */
    ap[id] = true;
    airc_console_scruter(c, ap, t0_us);

    /* confirmation anti-rebond de l'appui */
    const uint64_t t_appui = t0_us + AR_US;
    airc_console_scruter(c, ap, t_appui);

    /* front electrique du relachement, place pour que la confirmation
       tombe EXACTEMENT a t_appui + duree_visee_ms */
    const uint64_t t_relache_elec = t_appui + (uint64_t)duree_visee_ms * 1000ull - AR_US;
    ap[id] = false;
    airc_console_scruter(c, ap, t_relache_elec);

    /* confirmation anti-rebond du relachement : c'est ICI que la commande
       est produite */
    const uint64_t t_relache_confirme = t_relache_elec + AR_US;
    airc_console_scruter(c, ap, t_relache_confirme);

    return t_relache_confirme;
}

int main()
{
    printf("=== banc des commandes physiques (boutons.cpp) ===\n");

    /* -----------------------------------------------------------------
     *  1. ANTI-REBOND — une transition trop breve n'est pas une commande
     * ----------------------------------------------------------------- */
    printf("\n1. anti-rebond\n");
    {
        AircConsole c;
        console_init(&c);
        bool ap[AIRC_BTN_NB] = {true, false, false};
        airc_console_scruter(&c, ap, 0);
        /* rebond : redescend puis remonte, tout dans la fenetre anti-rebond */
        ap[0] = false; airc_console_scruter(&c, ap, 5000);      /* 5 ms */
        ap[0] = true;  airc_console_scruter(&c, ap, 10000);     /* 10 ms */
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_AUCUNE,
                      "rebond dans la fenetre de 25 ms : aucune commande produite encore");
    }

    /* -----------------------------------------------------------------
     *  2. TROIS CLASSES DE DUREE — bouton principal seul
     * ----------------------------------------------------------------- */
    printf("\n2. classification par duree (bouton principal)\n");
    {
        AircConsole c;
        console_init(&c);
        appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, 0, 400);   /* < 800 */
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_MARQUE,
                      "appui court (400 ms) -> MARQUE");
        verifier_egal(c.nb_commandes_produites, 1, "une commande produite");
    }
    {
        AircConsole c;
        console_init(&c);
        appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, 0, 1500);   /* 800..2500 */
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_RESUME,
                      "appui moyen (1500 ms) -> RESUME");
    }
    {
        AircConsole c;
        console_init(&c);
        appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, 0, 4000);   /* >= 2500 */
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_AUCUNE,
                      "appui long (4000 ms) : AUCUNE commande directe — proposition seulement");
        verifier(c.attente_confirmation, "appui long -> propose une confirmation");
        verifier_egal(c.commande_proposee, (uint8_t)AIRC_CMD_ARMER,
                      "la proposition initiale est ARMER");
    }
    {
        /* Frontieres exactes des classes. */
        AircConsole c;
        console_init(&c);
        appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, 0, AIRC_SOL_BOUTON_COURT_MAX_MS - 1);
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_MARQUE,
                      "COURT_MAX - 1 -> encore MARQUE");
    }
    {
        AircConsole c;
        console_init(&c);
        appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, 0, AIRC_SOL_BOUTON_COURT_MAX_MS);
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_RESUME,
                      "COURT_MAX pile -> deja RESUME (frontiere exclusive)");
    }
    {
        AircConsole c;
        console_init(&c);
        appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, 0, AIRC_SOL_BOUTON_MOYEN_MAX_MS - 1);
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_RESUME,
                      "MOYEN_MAX - 1 -> encore RESUME");
    }
    {
        AircConsole c;
        console_init(&c);
        appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, 0, AIRC_SOL_BOUTON_MOYEN_MAX_MS);
        verifier(c.attente_confirmation, "MOYEN_MAX pile -> deja une proposition (frontiere exclusive)");
    }

    /* -----------------------------------------------------------------
     *  3. CONFIRMATION D'ARMEMENT
     * ----------------------------------------------------------------- */
    printf("\n3. confirmation d'armement\n");
    /* ⚠️ Les enchainements ci-dessous utilisent un ECART COURT (200 ms)
       entre deux appuis : la fenetre de confirmation est de 5 s
       (AIRC_SOL_CONFIRMATION_MS), et un ecart trop long ferait expirer la
       proposition AVANT le second appui — ce serait alors ce test-la (mal
       ecrit) qu'on observerait, pas le comportement de confirmation. */
    {
        /* Appui court PENDANT la fenetre de confirmation : ca confirme. */
        AircConsole c;
        console_init(&c);
        uint64_t t = appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, 0, 4000);   /* propose */
        verifier(c.attente_confirmation, "proposition active avant confirmation");
        t = appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, t + 200000ull /* +200 ms */, 300);
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_ARMER,
                      "confirmation par appui court -> ARMER part");
        verifier(!c.attente_confirmation, "la proposition est soldee apres confirmation");
        (void)t;
    }
    {
        /* Appui moyen PENDANT la fenetre : ni oui ni non -> annule. */
        AircConsole c;
        console_init(&c);
        uint64_t t = appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, 0, 4000);
        t = appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, t + 200000ull, 1500);
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_AUCUNE,
                      "appui moyen pendant confirmation -> aucune commande");
        verifier(!c.attente_confirmation,
                "appui moyen pendant confirmation -> la proposition ambigue est retiree");
        (void)t;
    }
    {
        /* Second appui long : bascule ARMER <-> DESARMER, sans emettre.
           Chaque bascule REFRESH t_proposition_us (code : bascule ET
           relance la fenetre) : le meme court ecart suffit donc a chaque
           etape, la fenetre repart a chaque fois de ce point. */
        AircConsole c;
        console_init(&c);
        uint64_t t = appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, 0, 4000);   /* propose ARMER */
        t = appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, t + 200000ull, 4000);   /* bascule */
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_AUCUNE,
                      "le second appui long ne fait QUE basculer, rien n'est emis");
        verifier(c.attente_confirmation, "la confirmation reste active apres la bascule");
        verifier_egal(c.commande_proposee, (uint8_t)AIRC_CMD_DESARMER,
                      "un second appui long bascule ARMER -> DESARMER");
        t = appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, t + 200000ull, 4000);   /* re-bascule */
        verifier_egal(c.commande_proposee, (uint8_t)AIRC_CMD_ARMER,
                      "un troisieme appui long re-bascule DESARMER -> ARMER");
        (void)t;
    }
    {
        /* Expiration SEULE, sans aucune action de l'operateur : passe
           AIRC_SOL_CONFIRMATION_MS et la proposition tombe d'elle-meme. */
        AircConsole c;
        console_init(&c);
        uint64_t t = appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, 0, 4000);
        verifier(c.attente_confirmation, "proposition active juste apres l'appui long");

        bool rien[AIRC_BTN_NB] = {false, false, false};
        /* Pile au seuil : encore active (comparaison stricte >). */
        airc_console_scruter(&c, rien, t + (uint64_t)AIRC_SOL_CONFIRMATION_MS * 1000ull);
        verifier(c.attente_confirmation, "au seuil pile : la proposition n'a pas encore expire");

        /* Un pas au-dela : expiree. */
        airc_console_scruter(&c, rien,
                             t + ((uint64_t)AIRC_SOL_CONFIRMATION_MS + 1ull) * 1000ull);
        verifier(!c.attente_confirmation, "au-dela du seuil : la proposition a expire seule");
        verifier_egal(c.nb_propositions_expirees, 1, "l'expiration est comptee (ENF-306)");
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_AUCUNE,
                      "une proposition expiree n'emet jamais de commande");
    }

    /* -----------------------------------------------------------------
     *  4. BOUTON BLOQUE
     * ----------------------------------------------------------------- */
    printf("\n4. bouton bloque\n");
    {
        AircConsole c;
        console_init(&c);
        bool ap[AIRC_BTN_NB] = {true, false, false};
        airc_console_scruter(&c, ap, 0);
        airc_console_scruter(&c, ap, AR_US);   /* appui confirme, t_appui_us = AR_US */

        /* Toujours enfonce, juste avant le seuil de blocage : rien. */
        airc_console_scruter(&c, ap,
                             AR_US + (uint64_t)AIRC_SOL_BOUTON_BLOQUE_MS * 1000ull);
        verifier_egal(c.nb_blocages, 0, "au seuil pile : pas encore signale (comparaison stricte)");

        /* Un pas au-dela : bloque, compte, une seule fois. */
        airc_console_scruter(&c, ap,
                             AR_US + ((uint64_t)AIRC_SOL_BOUTON_BLOQUE_MS + 1ull) * 1000ull);
        verifier_egal(c.nb_blocages, 1, "au-dela du seuil : bloque, compte");
        airc_console_scruter(&c, ap,
                             AR_US + ((uint64_t)AIRC_SOL_BOUTON_BLOQUE_MS + 2000ull) * 1000ull);
        verifier_egal(c.nb_blocages, 1, "un blocage deja signale ne se recompte pas en boucle");

        /* Relachement APRES blocage : aucune commande — un appui bloque
           n'a jamais existe comme commande. */
        ap[0] = false;
        airc_console_scruter(&c, ap,
                             AR_US + ((uint64_t)AIRC_SOL_BOUTON_BLOQUE_MS + 3000ull) * 1000ull);
        airc_console_scruter(&c, ap,
                             AR_US + ((uint64_t)AIRC_SOL_BOUTON_BLOQUE_MS + 3000ull) * 1000ull + AR_US);
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_AUCUNE,
                      "relachement d'un bouton bloque -> toujours aucune commande");
    }
    {
        /* Un blocage annule une proposition en attente — meme si c'est un
           AUTRE bouton qui est bloque.
           ⚠️ NON REPRODUCTIBLE PAR UNE SEQUENCE D'APPUIS REELLE : comme
           AIRC_SOL_BOUTON_BLOQUE_MS (30 s) > AIRC_SOL_CONFIRMATION_MS
           (5 s), toute proposition serait DEJA expiree d'elle-meme avant
           qu'un blocage ne puisse se declencher (l'expiration est
           verifiee en tete de `airc_console_scruter()`, avant le calcul de
           blocage). Le code de blocage appelle neanmoins
           `annuler_proposition()` sans condition : ce test isole CE code
           en injectant un etat "proposition tout juste posee" au moment
           du blocage — legitime, `AircConsole` est une structure publique
           que principal.cpp lit deja directement. */
        AircConsole c;
        console_init(&c, /*marque=*/true);

        bool ap[AIRC_BTN_NB] = {false, true, false};
        airc_console_scruter(&c, ap, 0);
        const uint64_t t_appui_marque = AR_US;
        airc_console_scruter(&c, ap, t_appui_marque);   /* confirme, t_appui_us = AR_US */

        const uint64_t t_bloc = t_appui_marque
                              + ((uint64_t)AIRC_SOL_BOUTON_BLOQUE_MS + 1ull) * 1000ull;
        c.attente_confirmation = true;
        c.commande_proposee    = (uint8_t)AIRC_CMD_ARMER;
        c.t_proposition_us     = t_bloc;   /* posee "a l'instant" du blocage : pas expiree */

        airc_console_scruter(&c, ap, t_bloc);
        verifier_egal(c.nb_blocages, 1, "le bouton MARQUE est bien signale bloque");
        verifier(!c.attente_confirmation,
                "⚠️ le blocage annule la proposition en cours, quel que soit le bouton qui bloque");
    }

    /* -----------------------------------------------------------------
     *  5. BOUTON DEJA ENFONCE AU DEMARRAGE (BOOT maintenu au flash)
     * ----------------------------------------------------------------- */
    printf("\n5. bouton deja enfonce au demarrage\n");
    {
        AircConsole c;
        console_init(&c, false, false, /*principal_deja_enfonce=*/true);
        verifier(c.boutons[AIRC_BTN_PRINCIPAL].ignore_jusqu_relache,
                "un bouton deja enfonce a init() est marque a ignorer");

        /* Relachement : ne doit produire AUCUNE commande. */
        bool ap[AIRC_BTN_NB] = {false, false, false};
        airc_console_scruter(&c, ap, 0);
        airc_console_scruter(&c, ap, AR_US);
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_AUCUNE,
                      "relachement du bouton deja enfonce au boot -> aucune commande");
        verifier(!c.boutons[AIRC_BTN_PRINCIPAL].ignore_jusqu_relache,
                "le drapeau est leve APRES ce relachement — pas bloque pour toujours");

        /* Un appui normal, ensuite, redevient une commande normale. */
        appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, AR_US + 1000000ull, 400);
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_MARQUE,
                      "apres le relachement initial, un appui normal fonctionne de nouveau");
    }

    /* -----------------------------------------------------------------
     *  6. BOUTONS DEDIES — annulent une proposition, emettent directement
     * ----------------------------------------------------------------- */
    printf("\n6. boutons dedies MARQUE et RESUME\n");
    {
        AircConsole c;
        console_init(&c, /*marque=*/true, /*resume=*/true);
        uint64_t t = appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, 0, 4000);   /* propose ARMER */
        verifier(c.attente_confirmation, "proposition active avant le bouton dedie");

        t = appuyer_relacher(&c, AIRC_BTN_MARQUE, t + 1000000ull, 100);
        verifier(!c.attente_confirmation, "le bouton MARQUE annule la proposition en cours");
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_MARQUE,
                      "le bouton MARQUE emet MARQUE, jamais la commande proposee");

        t = appuyer_relacher(&c, AIRC_BTN_RESUME, t + 1000000ull, 5000 /* duree quelconque */);
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_RESUME,
                      "le bouton RESUME emet RESUME quelle que soit la duree d'appui");
        (void)t;
    }

    /* -----------------------------------------------------------------
     *  7. FILE DE SORTIE — rien ne se perd sans etre compte
     * ----------------------------------------------------------------- */
    printf("\n7. file de sortie (AIRC_CONSOLE_FILE = %u)\n", (unsigned)AIRC_CONSOLE_FILE);
    {
        AircConsole c;
        console_init(&c);
        uint64_t t = 0;
        for (unsigned i = 0; i < AIRC_CONSOLE_FILE + 1u; ++i) {
            t = appuyer_relacher(&c, AIRC_BTN_PRINCIPAL, t + 1000000ull, 300) ;
        }
        verifier_egal(c.nb_commandes_produites, AIRC_CONSOLE_FILE,
                      "la file plafonne a AIRC_CONSOLE_FILE commandes produites");
        verifier_egal(c.nb_commandes_perdues, 1,
                      "⚠️ la commande en trop est COMPTEE, jamais silencieusement ecrasee");

        unsigned recues = 0;
        while (airc_console_retirer(&c) != (uint8_t)AIRC_CMD_AUCUNE) { ++recues; }
        verifier_egal(recues, AIRC_CONSOLE_FILE, "retirer() rend exactement les commandes produites");
    }
    {
        AircConsole c;
        console_init(&c);
        verifier_egal(airc_console_retirer(&c), (uint8_t)AIRC_CMD_AUCUNE,
                      "retirer() sur une file vide -> AIRC_CMD_AUCUNE, pas un plantage");
    }

    printf("\n=== %u verifications, %u echecs ===\n", g_verifs, g_echecs);
    return (g_echecs == 0) ? 0 : 1;
}
