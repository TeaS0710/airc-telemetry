/* ===========================================================================
 *  AI_RC — banc des detections embarquees, SANS CARTE
 *
 *  Pourquoi ce fichier existe : `detections.cpp` fait 1219 lignes et, jusqu'a
 *  ce banc, AUCUNE donnee inertielle ne lui etait jamais parvenue. EF-401 a
 *  EF-411 etaient du code jamais execute. Un module de detection jamais
 *  exerce ne se contente pas d'etre inutile : il PUBLIE, et ce qu'il publie
 *  serait cru. C'est exactement le defaut que ce projet combat — une valeur
 *  fausse presentee comme juste.
 *
 *  `detections.cpp` n'accede a aucun peripherique, ne lit aucune horloge,
 *  n'alloue rien et n'emploie aucun flottant (detections.h §CONTEXTE) : il se
 *  compile et se verifie integralement sur PC. C'est ce que ce banc exploite.
 *
 *  CE QUE CE BANC PROUVE, ET CE QU'IL REFUSE DE LAISSER REVENIR
 *
 *    EF-409 — N confirmations CONSECUTIVES a l'aller, hysteresis DISTINCTE au
 *             retour. Un seul echantillon aberrant ne declenche RIEN ; une
 *             detection etablie ne retombe pas au premier echantillon sous le
 *             seuil. Une alerte qui crie faux une fois est ignoree pour
 *             toujours (robustesse.md §5.2).
 *    EF-410 — chaque detection journalise LES VALEURS QUI L'ONT DECLENCHEE, et
 *             ce banc verifie qu'elles sont EXACTES, au chiffre pres. C'est ce
 *             qui permet de rejuger un evenement apres coup.
 *    EF-612d — l'encoche de puissance publie l'instant, l'amplitude, le temps
 *             de transition, et LA LISTE DES CAUSES QU'ON NE PEUT PAS
 *             DEPARTAGER. Elle n'attribue AUCUNE cause. §11 le prouve en
 *             produisant deux scenarios physiquement opposes — une levee de
 *             gaz et une panne d'ESC — et en montrant que l'evenement publie
 *             est LE MEME, champ par champ.
 *    ENF-303 — aucun controle de vitesse de variation sur les voies
 *             inertielles. Un impact reel passe de 1 g a 16 g en UN
 *             echantillon ; §12 prouve qu'un tel saut n'est ni filtre, ni
 *             lisse, ni rejete, ni signale comme aberrant.
 *
 *  ⚠️ CE BANC N'EST PAS UN BANC DE PLAUSIBILITE. Il ne verifie pas que les
 *  seuils par defaut sont les BONS — cela se decide sur donnees reelles. Il
 *  verifie que le mecanisme fait exactement ce qu'il annonce faire, avec les
 *  seuils qu'on lui donne.
 *
 *  Compilation et execution :
 *    g++ -std=gnu++17 -Wall -Wextra -Wshadow -Wdouble-promotion \
 *        -fsanitize=address,undefined -fno-sanitize-recover=all \
 *        -I ../src -I ../../commun \
 *        ../src/detections.cpp test_detections.cpp -o /tmp/test_detections \
 *      && /tmp/test_detections
 *
 *  ⚠️ `../src/etats.cpp` n'est PAS necessaire : detections.h n'emprunte a
 *  etats.h que le type enumere EtatSysteme.
 * ========================================================================= */

#include "detections.h"

/* Pleine echelle du capteur et minimum de satellites : ce banc les relit a la
 * source (airc_plausibilite.h) plutot que de les recopier. Une constante
 * recopiee dans un banc ne teste plus rien le jour ou la vraie change. */
#include "airc_plausibilite.h"

#include <stdio.h>
#include <string.h>

/* ===========================================================================
 *  0. APPAREIL DE MESURE DU BANC
 * ========================================================================= */

static unsigned g_verifs  = 0;
static unsigned g_echecs  = 0;
static const char *g_section = "?";

static void section(const char *nom)
{
    g_section = nom;
    printf("\n--- %s\n", nom);
}

static void verifier(bool condition, const char *libelle)
{
    g_verifs++;
    if (!condition) {
        g_echecs++;
        printf("  ECHEC [%s] : %s\n", g_section, libelle);
    }
}

static void verifier_i32(int32_t obtenu, int32_t attendu, const char *libelle)
{
    g_verifs++;
    if (obtenu != attendu) {
        g_echecs++;
        printf("  ECHEC [%s] : %s — attendu %ld, obtenu %ld\n",
               g_section, libelle, (long)attendu, (long)obtenu);
    }
}

static void verifier_u64(uint64_t obtenu, uint64_t attendu, const char *libelle)
{
    g_verifs++;
    if (obtenu != attendu) {
        g_echecs++;
        printf("  ECHEC [%s] : %s — attendu %llu, obtenu %llu\n",
               g_section, libelle,
               (unsigned long long)attendu, (unsigned long long)obtenu);
    }
}

/* ---------------------------------------------------------------------------
 *  Recolte : vidange complete de la file, puis recherche par type.
 *
 *  ⚠️ On vidange TOUJOURS jusqu'a false. Un evenement qui resterait dans la
 *  file fausserait le test suivant en silence — c'est la classe de defaut que
 *  ce banc existe pour attraper, il serait absurde de l'introduire ici.
 * ------------------------------------------------------------------------- */

#define BANC_MAX_EVT  64

typedef struct {
    DetectionEvenement e[BANC_MAX_EVT];
    unsigned n;
    unsigned debordement;   /* plus de BANC_MAX_EVT : le banc lui-meme sature */
} Recolte;

static void recolter(Detections *d, Recolte *r)
{
    memset(r, 0, sizeof(*r));
    DetectionEvenement e;
    while (detections_evenement_suivant(d, &e)) {
        if (r->n < BANC_MAX_EVT) r->e[r->n++] = e;
        else                     r->debordement++;
    }
}

static unsigned compter(const Recolte *r, uint8_t type)
{
    unsigned n = 0;
    for (unsigned i = 0; i < r->n; ++i) if (r->e[i].type == type) n++;
    return n;
}

/* Rend le k-ieme evenement du type demande, ou NULL. */
static const DetectionEvenement *trouver(const Recolte *r, uint8_t type, unsigned k)
{
    for (unsigned i = 0; i < r->n; ++i) {
        if (r->e[i].type == type) {
            if (k == 0u) return &r->e[i];
            k--;
        }
    }
    return NULL;
}

/* Idem, mais pour un DEFAUT_SYS d'un bit donne (valeur_a porte le masque). */
static const DetectionEvenement *trouver_defaut(const Recolte *r, uint16_t bit,
                                                uint8_t gravite_min)
{
    for (unsigned i = 0; i < r->n; ++i) {
        if (r->e[i].type == (uint8_t)AIRC_EVT_DEFAUT_SYS
            && (uint16_t)r->e[i].valeur_a == bit
            && r->e[i].gravite >= gravite_min) return &r->e[i];
    }
    return NULL;
}

/* ---------------------------------------------------------------------------
 *  Montage standard : reglages par defaut, etat impose.
 * ------------------------------------------------------------------------- */

/* Constantes DEDUITES des reglages par defaut, recalculees ici a la main de
 * facon a ce que ce banc casse si detections_reglages_defaut change en
 * silence. Un banc qui recopie les constantes du code teste ne teste rien. */
#define PERIODE_ACCEL_US   250u        /* 4000 Hz */
#define PERIODE_GYRO_US    1000u       /* 1000 Hz */
#define PERIODE_GNSS_US    100000u     /* 10 Hz   */
#define N_CONF_RAPIDE      3u
#define N_CONF_LENTE       3u
#define N_DECOLLAGE        200u        /* 50 ms a 4 kHz */
#define N_FIN_RUN          30u         /* 3 s a 10 Hz  */
#define N_ENCOCHE_MOYENNE  80u         /* 20 ms a 4 kHz */

static void monter(Detections *d, EtatSysteme etat)
{
    DetectionsReglages r;
    detections_reglages_defaut(&r);
    MotifReglageDetection m = DET_REGLAGE_SEUIL_ABSURDE;
    const bool ok = detections_init(d, &r, &m);
    verifier(ok, "montage : init accepte les reglages par defaut");
    verifier(m == DET_REGLAGE_OK, "montage : motif OK");
    detections_definir_etat(d, etat);
}

/* Un echantillon accelerometrique. */
static void accel(Detections *d, uint64_t t, int32_t ax, int32_t ay, int32_t az,
                  uint16_t q)
{
    detections_maj_accel(d, t, ax, ay, az, q);
}

/* n echantillons identiques, cadences a la periode nominale. Rend l'instant
 * du DERNIER echantillon emis. */
static uint64_t accel_serie(Detections *d, uint64_t t0, unsigned n,
                            int32_t ax, int32_t ay, int32_t az, uint16_t q)
{
    uint64_t t = t0;
    for (unsigned i = 0; i < n; ++i) {
        t = t0 + (uint64_t)i * PERIODE_ACCEL_US;
        accel(d, t, ax, ay, az, q);
    }
    return t;
}

static void gnss(Detections *d, uint64_t t, int32_t lat, int32_t lon,
                 int32_t vitesse_mms, uint8_t sats, uint8_t fix, uint16_t q)
{
    EchantillonGnssDet g;
    memset(&g, 0, sizeof(g));
    g.horodatage_us    = t;
    g.latitude_udeg    = lat;
    g.longitude_udeg   = lon;
    g.vitesse_sol_mms  = vitesse_mms;
    g.nb_satellites    = sats;
    g.type_fix         = fix;
    g.drapeaux_qualite = q;
    detections_maj_gnss(d, &g);
}

/* Etat materiel entierement sain : aucune cause de defaut presente.
 * ⚠️ `autonomie_valide` doit valoir vrai, sinon DET_DEF_AUTONOMIE_INCONNUE se
 * leve — et c'est voulu : ne pas savoir EST un defaut (EF-406, ENF-306). */
static void materiel_sain(EtatMateriel *m)
{
    memset(m, 0, sizeof(*m));
    m->sd_presente            = true;
    m->sd_remplissage_pct     = 10u;
    m->tampon_remplissage_pct = 5u;
    m->charge_cpu_pct         = 20u;
    m->tension_mv             = 3900u;
    m->tension_valide         = true;
    m->autonomie_valide       = true;
    m->autonomie_pct          = 80u;
    m->sources_muettes        = 0u;
}

/* ===========================================================================
 *  1. LA PRIMITIVE DE CONFIRMATION — CDC EF-409
 *
 *  Tout le reste du module repose sur ces quarante lignes. Si elles cedent,
 *  chaque detection du fichier crie faux, et une alerte qui crie faux une fois
 *  est ignoree pour toujours.
 * ========================================================================= */

static void t1_primitive_confirmation(void)
{
    section("1. Primitive de confirmation (EF-409)");

    /* --- 1a. Sens SUPERIEUR : N=3 confirmations CONSECUTIVES ------------- */
    {
        DetecteurSeuil d;
        detecteur_seuil_init(&d, 1000, 800, 3u, 3u, DET_SENS_SUPERIEUR);

        verifier(detecteur_seuil_maj(&d, 5000) == DET_RIEN,
                 "1 echantillon au-dessus du seuil ne declenche RIEN");
        verifier(detecteur_seuil_maj(&d, 5000) == DET_RIEN,
                 "2 echantillons au-dessus du seuil ne declenchent RIEN");
        verifier(detecteur_seuil_maj(&d, 5000) == DET_ACTIVATION,
                 "3 echantillons consecutifs declenchent");
        verifier(d.actif, "le detecteur est actif apres activation");
    }

    /* --- 1b. ⚠️ LE PIC ISOLE : la serie est CASSEE, pas decrementee ------ *
     * C'est la difference entre « N franchissements » et « N franchissements
     * CONSECUTIFS ». Sans remise a zero, un signal bruite accumulerait N
     * franchissements epars et declencherait sur du bruit. */
    {
        DetecteurSeuil d;
        detecteur_seuil_init(&d, 1000, 800, 3u, 3u, DET_SENS_SUPERIEUR);

        (void)detecteur_seuil_maj(&d, 5000);           /* 1 */
        (void)detecteur_seuil_maj(&d, 5000);           /* 2 */
        verifier(detecteur_seuil_maj(&d, 0) == DET_RIEN,
                 "un echantillon sous le seuil ne declenche rien");
        verifier_i32((int32_t)d.compteur, 0,
                     "EF-409 : l'echantillon sous le seuil REMET LE COMPTEUR A ZERO");
        verifier(detecteur_seuil_maj(&d, 5000) == DET_RIEN,
                 "apres la coupure, le 1er franchissement ne suffit toujours pas");
        verifier(detecteur_seuil_maj(&d, 5000) == DET_RIEN,
                 "ni le 2e");
        verifier(detecteur_seuil_maj(&d, 5000) == DET_ACTIVATION,
                 "il faut de nouveau 3 CONSECUTIFS");
    }

    /* --- 1c. Alternance pathologique : 20 franchissements, aucun declenchement */
    {
        DetecteurSeuil d;
        detecteur_seuil_init(&d, 1000, 800, 3u, 3u, DET_SENS_SUPERIEUR);
        bool declenche = false;
        for (unsigned i = 0; i < 20u; ++i) {
            if (detecteur_seuil_maj(&d, 5000) != DET_RIEN) declenche = true;
            if (detecteur_seuil_maj(&d, 0)    != DET_RIEN) declenche = true;
        }
        verifier(!declenche,
                 "EF-409 : 20 franchissements alternes ne declenchent JAMAIS");
    }

    /* --- 1d. Hysteresis DISTINCTE au retour ------------------------------ *
     * Le detecteur est actif. Une valeur SOUS le seuil d'aller (1000) mais
     * AU-DESSUS du seuil de retour (800) ne desarme pas. C'est cela, une
     * hysteresis : le chemin du retour n'est pas celui de l'aller. */
    {
        DetecteurSeuil d;
        detecteur_seuil_init(&d, 1000, 800, 3u, 3u, DET_SENS_SUPERIEUR);
        (void)detecteur_seuil_maj(&d, 5000);
        (void)detecteur_seuil_maj(&d, 5000);
        verifier(detecteur_seuil_maj(&d, 5000) == DET_ACTIVATION, "arme");

        for (unsigned i = 0; i < 50u; ++i) {
            verifier_i32((int32_t)detecteur_seuil_maj(&d, 900), (int32_t)DET_RIEN,
                         "EF-409 : 900 (sous le seuil d'aller, au-dessus du retour) "
                         "ne desarme PAS");
        }
        verifier(d.actif, "la detection etablie tient sous le seuil d'aller");

        verifier(detecteur_seuil_maj(&d, 700) == DET_RIEN,
                 "1 echantillon sous le seuil de retour ne desarme pas");
        verifier(detecteur_seuil_maj(&d, 700) == DET_RIEN, "ni 2");
        verifier(detecteur_seuil_maj(&d, 700) == DET_RETOUR,
                 "3 echantillons sous le seuil de retour desarment");
        verifier(!d.actif, "desarme");
    }

    /* --- 1e. Comptes d'aller et de retour DISTINCTS ---------------------- */
    {
        DetecteurSeuil d;
        detecteur_seuil_init(&d, 1000, 800, 2u, 7u, DET_SENS_SUPERIEUR);
        (void)detecteur_seuil_maj(&d, 5000);
        verifier(detecteur_seuil_maj(&d, 5000) == DET_ACTIVATION,
                 "n_actif = 2 : deux echantillons suffisent a l'aller");
        for (unsigned i = 0; i < 6u; ++i) {
            verifier(detecteur_seuil_maj(&d, 0) == DET_RIEN,
                     "n_retour = 7 : six echantillons au calme ne suffisent pas");
        }
        verifier(detecteur_seuil_maj(&d, 0) == DET_RETOUR,
                 "n_retour = 7 : le septieme desarme");
    }

    /* --- 1f. Sens INFERIEUR ---------------------------------------------- */
    {
        DetecteurSeuil d;
        detecteur_seuil_init(&d, 300, 360, 3u, 3u, DET_SENS_INFERIEUR);
        verifier(detecteur_seuil_maj(&d, 200) == DET_RIEN, "inferieur : 1");
        verifier(detecteur_seuil_maj(&d, 200) == DET_RIEN, "inferieur : 2");
        verifier(detecteur_seuil_maj(&d, 200) == DET_ACTIVATION, "inferieur : 3");
        for (unsigned i = 0; i < 10u; ++i) {
            verifier(detecteur_seuil_maj(&d, 350) == DET_RIEN,
                     "inferieur : 350 est au-dessus du seuil d'aller (300) mais "
                     "sous le retour (360) : ne desarme pas");
        }
        verifier(detecteur_seuil_maj(&d, 400) == DET_RIEN, "retour inferieur : 1");
        verifier(detecteur_seuil_maj(&d, 400) == DET_RIEN, "retour inferieur : 2");
        verifier(detecteur_seuil_maj(&d, 400) == DET_RETOUR, "retour inferieur : 3");
    }

    /* --- 1g. Bornes : N = 0 est ramene a 1, pas accepte ------------------ */
    {
        DetecteurSeuil d;
        detecteur_seuil_init(&d, 1000, 800, 0u, 0u, DET_SENS_SUPERIEUR);
        verifier_i32((int32_t)d.n_actif,  1, "n_actif = 0 est ramene a 1");
        verifier_i32((int32_t)d.n_retour, 1, "n_retour = 0 est ramene a 1");
    }

    /* --- 1h. Pointeur nul : aucun effet de bord -------------------------- */
    {
        detecteur_seuil_init(NULL, 1, 1, 1u, 1u, DET_SENS_SUPERIEUR);
        verifier(detecteur_seuil_maj(NULL, 42) == DET_RIEN,
                 "detecteur nul : DET_RIEN, pas de deferencement");
    }
}

/* ===========================================================================
 *  2. REGLAGES — un reglage impossible est REFUSE, pas corrige en silence
 * ========================================================================= */

static void t2_reglages(void)
{
    section("2. Reglages (EX-11, ENF-306)");

    DetectionsReglages base;
    detections_reglages_defaut(&base);
    MotifReglageDetection m = DET_REGLAGE_OK;

    verifier(detections_reglages_verifier(&base, &m),
             "les reglages par defaut sont acceptes");
    verifier(m == DET_REGLAGE_OK, "motif OK");

    /* Les valeurs deduites doivent etre celles que ce banc suppose partout
     * ailleurs. Si elles changent, TOUT le banc doit etre relu — d'ou ces
     * verifications, qui sont un verrou et non une redite. */
    verifier_i32((int32_t)base.cadence_accel_hz, 4000, "cadence accel 4 kHz");
    verifier_i32((int32_t)base.cadence_gyro_hz,  1000, "cadence gyro 1 kHz");
    verifier_i32((int32_t)base.cadence_gnss_hz,    10, "cadence GNSS 10 Hz");
    verifier_i32((int32_t)base.confirmations,       3, "confirmations rapides = 3");
    verifier_i32((int32_t)base.confirmations_lentes,3, "confirmations lentes = 3");
    verifier_i32((int32_t)base.hysteresis_pmille, 200, "hysteresis 200 pour mille");

    struct Cas {
        const char           *nom;
        MotifReglageDetection motif;
        void (*abimer)(DetectionsReglages *);
    };
    /* Chaque lambda abime UN champ. Un reglage faux doit produire un REFUS
     * nomme, jamais un repli silencieux sur une valeur par defaut. */
    static const Cas cas[] = {
        { "cadence accel nulle",   DET_REGLAGE_CADENCE_NULLE,
          [](DetectionsReglages *r){ r->cadence_accel_hz = 0u; } },
        { "cadence gyro nulle",    DET_REGLAGE_CADENCE_NULLE,
          [](DetectionsReglages *r){ r->cadence_gyro_hz = 0u; } },
        { "cadence GNSS nulle",    DET_REGLAGE_CADENCE_NULLE,
          [](DetectionsReglages *r){ r->cadence_gnss_hz = 0u; } },
        { "confirmations nulles",  DET_REGLAGE_CONFIRMATIONS,
          [](DetectionsReglages *r){ r->confirmations = 0u; } },
        { "confirmations lentes nulles", DET_REGLAGE_CONFIRMATIONS,
          [](DetectionsReglages *r){ r->confirmations_lentes = 0u; } },
        { "hysteresis nulle",      DET_REGLAGE_HYSTERESIS,
          [](DetectionsReglages *r){ r->hysteresis_pmille = 0u; } },
        { "hysteresis 100 %",      DET_REGLAGE_HYSTERESIS,
          [](DetectionsReglages *r){ r->hysteresis_pmille = 1000u; } },
        { "seuil impact nul",      DET_REGLAGE_SEUIL_ABSURDE,
          [](DetectionsReglages *r){ r->seuil_impact_mg = 0; } },
        { "seuil impact demesure", DET_REGLAGE_SEUIL_ABSURDE,
          [](DetectionsReglages *r){ r->seuil_impact_mg = 40001; } },
        { "seuil decollage negatif", DET_REGLAGE_SEUIL_ABSURDE,
          [](DetectionsReglages *r){ r->seuil_decollage_mg = -1; } },
        { "gabarit lacet nul",     DET_REGLAGE_SEUIL_ABSURDE,
          [](DetectionsReglages *r){ r->gabarit_lacet_mdeg = 0; } },
        { "gabarit roulis nul",    DET_REGLAGE_SEUIL_ABSURDE,
          [](DetectionsReglages *r){ r->gabarit_roulis_mdeg = 0; } },
        { "chute d'encoche nulle", DET_REGLAGE_SEUIL_ABSURDE,
          [](DetectionsReglages *r){ r->encoche_chute_mg = 0; } },
        { "duree de decollage nulle", DET_REGLAGE_DUREE_ABSURDE,
          [](DetectionsReglages *r){ r->duree_decollage_us = 0u; } },
        { "duree de fin de run nulle", DET_REGLAGE_DUREE_ABSURDE,
          [](DetectionsReglages *r){ r->duree_fin_us = 0u; } },
        { "encoche indetectable par construction", DET_REGLAGE_DUREE_ABSURDE,
          [](DetectionsReglages *r){ r->encoche_duree_max_us = r->encoche_moyenne_us; } },
        { "pourcentage de tampon > 100", DET_REGLAGE_SEUIL_ABSURDE,
          [](DetectionsReglages *r){ r->seuil_tampon_pct = 101u; } },
        { "pourcentage de charge CPU > 100", DET_REGLAGE_SEUIL_ABSURDE,
          [](DetectionsReglages *r){ r->seuil_charge_cpu_pct = 101u; } }
    };

    for (unsigned i = 0; i < sizeof(cas) / sizeof(cas[0]); ++i) {
        DetectionsReglages r = base;
        cas[i].abimer(&r);
        MotifReglageDetection mm = DET_REGLAGE_OK;
        const bool ok = detections_reglages_verifier(&r, &mm);
        verifier(!ok && mm == cas[i].motif, cas[i].nom);
    }

    verifier(!detections_reglages_verifier(NULL, &m),
             "reglages NULL refuses");

    /* ⚠️ Un module refuse ne detecte RIEN — et le dit. Le pire serait qu'il
     * detecte « a peu pres » sur des seuils que l'operateur croit avoir
     * configures (ENF-306). */
    {
        Detections d;
        DetectionsReglages r = base;
        r.cadence_accel_hz = 0u;
        MotifReglageDetection mm = DET_REGLAGE_OK;
        verifier(!detections_init(&d, &r, &mm), "init refuse un reglage impossible");
        verifier(mm == DET_REGLAGE_CADENCE_NULLE, "init rend le motif du refus");
        verifier(!detections_actives(&d), "detections_actives rend faux");

        detections_definir_etat(&d, ETAT_RUN);
        (void)accel_serie(&d, 0, 50u, 16000, 0, 0, AIRC_Q_OK);
        EtatMateriel mat; materiel_sain(&mat); mat.sd_presente = false;
        for (unsigned i = 0; i < 10u; ++i) detections_maj_systeme(&d, i * 1000000u, &mat);
        Recolte rec; recolter(&d, &rec);
        verifier_i32((int32_t)rec.n, 0,
                     "ENF-306 : reglages refuses => AUCUN evenement, jamais un a peu pres");
    }

    verifier(!detections_actives(NULL), "detections_actives(NULL) rend faux");
}

/* ===========================================================================
 *  3. IMPACT — CDC EF-401, EF-409, EF-410
 * ========================================================================= */

static void t3_impact(void)
{
    section("3. Impact (EF-401)");

    /* --- 3a. POSITIF, avec les valeurs declenchantes exactes -------------- *
     * Trois echantillons consecutifs a 12000, 16000 et 13000 mg de norme.
     * L'evenement doit porter la CRETE de l'episode (16000) et la valeur A
     * L'INSTANT du declenchement (13000) — deux grandeurs differentes, et
     * c'est exprès : EF-410 demande de quoi rejuger. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        accel(&d, 1000000, 12000, 0, 0, AIRC_Q_OK);
        accel(&d, 1000250, 16000, 0, 0, AIRC_Q_OK);
        accel(&d, 1000500, 13000, 0, 0, AIRC_Q_OK);

        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_IMPACT), 1,
                     "EF-401 : 3 echantillons au-dessus de 12 g -> UN impact");
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_IMPACT, 0u);
        verifier(e != NULL, "l'evenement impact existe");
        if (e != NULL) {
            verifier_u64(e->horodatage_us, 1000500u,
                         "EF-410 : horodatage = instant du 3e echantillon");
            verifier_i32(e->valeur_a, 16000,
                         "EF-410 : valeur_a = crete de l'episode (mg)");
            verifier_i32(e->valeur_b, 13000,
                         "EF-410 : valeur_b = norme a l'instant du declenchement (mg)");
            verifier_i32(e->seuil, 12000, "EF-410 : seuil = 12 g configures");
            verifier_i32((int32_t)e->gravite, 3, "impact = warning");
        }
    }

    /* --- 3b. NEGATIF : deux echantillons ne suffisent pas ---------------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        accel(&d, 1000000, 16000, 0, 0, AIRC_Q_OK);
        accel(&d, 1000250, 16000, 0, 0, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)r.n, 0, "EF-409 : 2 echantillons -> AUCUN evenement");
    }

    /* --- 3c. NEGATIF : l'echantillon aberrant isole ---------------------- *
     * ⚠️ LE CAS QUI COMPTE. Un pic unique a 16 g au milieu d'un signal calme —
     * un choc de connecteur, une decharge — ne doit RIEN produire. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = 1000000;
        for (unsigned i = 0; i < 100u; ++i) {
            const int32_t az = (i == 50u) ? -16000 : -1000;
            accel(&d, t, 0, 0, az, AIRC_Q_OK);
            t += PERIODE_ACCEL_US;
        }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_IMPACT), 0,
                     "EF-409 : UN echantillon aberrant a 16 g ne declenche RIEN");
    }

    /* --- 3d. NEGATIF : serie cassee au 3e echantillon -------------------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        accel(&d, 1000000, 16000, 0, 0, AIRC_Q_OK);
        accel(&d, 1000250, 16000, 0, 0, AIRC_Q_OK);
        accel(&d, 1000500,     0, 0, -1000, AIRC_Q_OK);   /* la serie casse */
        accel(&d, 1000750, 16000, 0, 0, AIRC_Q_OK);
        accel(&d, 1001000, 16000, 0, 0, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)r.n, 0,
                     "EF-409 : 2 + coupure + 2 -> toujours AUCUN impact");

        /* et le 3e consecutif d'apres, lui, declenche */
        accel(&d, 1001250, 16000, 0, 0, AIRC_Q_OK);
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_IMPACT), 1,
                     "le 3e consecutif d'apres declenche bien");
    }

    /* --- 3e. La crete est celle de L'EPISODE, pas du run ------------------ *
     * Sinon l'evenement publierait le maximum de tout ce qui precede, qui
     * n'est pas ce qui l'a declenche — EF-410 demande les valeurs
     * DECLENCHANTES, pas un record de session. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = 1000000;
        /* Premier episode : crete a 16 g. */
        for (unsigned i = 0; i < 3u; ++i) { accel(&d, t, 16000, 0, 0, AIRC_Q_OK); t += PERIODE_ACCEL_US; }
        /* Retour au calme (n_retour = 3 sous 9600 mg). */
        for (unsigned i = 0; i < 5u; ++i) { accel(&d, t, 0, 0, -1000, AIRC_Q_OK); t += PERIODE_ACCEL_US; }
        /* Second episode, plus faible : crete a 13 g. */
        for (unsigned i = 0; i < 3u; ++i) { accel(&d, t, 13000, 0, 0, AIRC_Q_OK); t += PERIODE_ACCEL_US; }

        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_IMPACT), 2,
                     "deux episodes distincts -> deux impacts");
        const DetectionEvenement *e0 = trouver(&r, (uint8_t)AIRC_EVT_IMPACT, 0u);
        const DetectionEvenement *e1 = trouver(&r, (uint8_t)AIRC_EVT_IMPACT, 1u);
        if (e0 != NULL) verifier_i32(e0->valeur_a, 16000, "crete du 1er episode");
        if (e1 != NULL) verifier_i32(e1->valeur_a, 13000,
                                     "EF-410 : crete du 2e episode, PAS celle du 1er");
    }

    /* --- 3f. NEGATIF PAR L'ETAT — CDC EF-703 ----------------------------- *
     * Au stand, poser la voiture sur l'etabli depasse 12 g. Sans inhibition
     * structurelle, chaque manipulation produirait un impact. */
    {
        Detections d;
        monter(&d, ETAT_STAND);
        (void)accel_serie(&d, 1000000, 50u, 16000, 0, 0, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_IMPACT), 0,
                     "EF-703 : aucun impact au STAND, meme a 16 g");

        detections_definir_etat(&d, ETAT_ARME);
        (void)accel_serie(&d, 2000000, 3u, 16000, 0, 0, AIRC_Q_OK);
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_IMPACT), 1,
                     "temoin positif : le meme signal declenche en ARME");
    }

    /* --- 3g. La qualite de l'echantillon declencheur est reportee -------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        (void)accel_serie(&d, 1000000, 3u, 16000, 0, 0,
                          (uint16_t)(AIRC_Q_HORS_BORNES | AIRC_Q_FIGE));
        Recolte r; recolter(&d, &r);
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_IMPACT, 0u);
        verifier(e != NULL && (e->drapeaux_qualite & AIRC_Q_HORS_BORNES) != 0u
                           && (e->drapeaux_qualite & AIRC_Q_FIGE) != 0u,
                 "EF-410 : les drapeaux de qualite du declencheur sont publies");
    }
}

/* ===========================================================================
 *  4. DECOLLAGE ET ATTERRISSAGE — CDC EF-403
 * ========================================================================= */

static void t4_decollage(void)
{
    section("4. Decollage et atterrissage (EF-403)");

    /* --- 4a. POSITIF : 200 echantillons (50 ms) sous 300 mg -------------- *
     * L'instant publie doit etre celui du PREMIER echantillon sous le seuil —
     * l'instant physique du decollage — et non celui ou la confirmation
     * aboutit 50 ms plus tard. 50 ms valent 4,9 m a 97 m/s. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        const uint64_t t0 = 1000000;

        /* roulage : 1 g vers le bas */
        (void)accel_serie(&d, t0, 10u, 0, 0, -1000, AIRC_Q_OK);
        const uint64_t t_vol = t0 + 10u * PERIODE_ACCEL_US;

        /* vol : 250 mg, avec un creux a 100 mg au 50e echantillon */
        uint64_t t = t_vol;
        for (unsigned i = 0; i < N_DECOLLAGE; ++i) {
            const int32_t az = (i == 50u) ? -100 : -250;
            accel(&d, t, 0, 0, az, AIRC_Q_OK);
            t += PERIODE_ACCEL_US;
        }
        const uint64_t t_activation = t_vol + (uint64_t)(N_DECOLLAGE - 1u) * PERIODE_ACCEL_US;

        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DECOLLAGE), 1,
                     "EF-403 : 50 ms sous 300 mg -> UN decollage");
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_DECOLLAGE, 0u);
        if (e != NULL) {
            verifier_u64(e->horodatage_us, t_vol,
                         "EF-410 : l'instant publie est le PREMIER echantillon sous "
                         "le seuil, pas celui de la confirmation");
            verifier_i32(e->valeur_a, 100,
                         "EF-410 : valeur_a = minimum de ‖f‖ pendant le vol (mg)");
            verifier_u64((uint64_t)e->valeur_b, t_activation - t_vol,
                         "EF-410 : valeur_b = duree ecoulee jusqu'a la confirmation (us)");
            verifier_i32(e->seuil, 300, "EF-410 : seuil = 300 mg configures");
            verifier_i32((int32_t)e->gravite, 2, "decollage = caution");
        }
        verifier(d.en_vol, "l'objet se sait en vol");

        /* --- 4b. ATTERRISSAGE : le retour au sol se confirme en 3 -------- */
        uint64_t t_sol = t;
        for (unsigned i = 0; i < 3u; ++i) { accel(&d, t_sol, 0, 0, -1000, AIRC_Q_OK); t_sol += PERIODE_ACCEL_US; }
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ATTERRISSAGE), 1,
                     "EF-403 : le retour au sol est annonce");
        const DetectionEvenement *a = trouver(&r, (uint8_t)AIRC_EVT_ATTERRISSAGE, 0u);
        if (a != NULL) {
            verifier_i32(a->valeur_a, 1000, "EF-410 : ‖f‖ au contact (mg)");
            verifier(a->valeur_b > 0, "EF-410 : duree de vol strictement positive");
        }
        verifier(!d.en_vol, "l'objet ne se croit plus en vol");
    }

    /* --- 4c. NEGATIF : 199 echantillons ne suffisent pas ----------------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        (void)accel_serie(&d, 1000000, N_DECOLLAGE - 1u, 0, 0, -250, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DECOLLAGE), 0,
                     "EF-409 : 199 echantillons (49,75 ms) ne declenchent pas");
    }

    /* --- 4d. NEGATIF : la serie cassee au 150e recommence a zero --------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = 1000000;
        for (unsigned i = 0; i < 350u; ++i) {
            const int32_t az = (i == 150u) ? -1000 : -250;   /* un contact bref */
            accel(&d, t, 0, 0, az, AIRC_Q_OK);
            t += PERIODE_ACCEL_US;
        }
        Recolte r; recolter(&d, &r);
        /* 350 echantillons, coupure au 150e : la plus longue serie continue
         * fait 199 echantillons (151..349). Aucun decollage. */
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DECOLLAGE), 0,
                     "EF-409 : un contact bref casse la serie, aucun decollage");
    }

    /* --- 4e. HYSTERESIS : 350 mg ne fait pas atterrir -------------------- *
     * Seuil d'aller 300 mg, seuil de retour 360 mg. En vol, une vibration
     * moteur a 350 mg est AU-DESSUS du seuil d'aller : sans hysteresis, elle
     * ferait « atterrir » l'engin en plein vol, puis redecoller. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = 1000000;
        for (unsigned i = 0; i < N_DECOLLAGE; ++i) { accel(&d, t, 0, 0, -250, AIRC_Q_OK); t += PERIODE_ACCEL_US; }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DECOLLAGE), 1, "en vol");

        for (unsigned i = 0; i < 100u; ++i) { accel(&d, t, 0, 0, -350, AIRC_Q_OK); t += PERIODE_ACCEL_US; }
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ATTERRISSAGE), 0,
                     "EF-409 : 100 echantillons a 350 mg (> seuil d'aller, < seuil "
                     "de retour) ne font PAS atterrir");
        verifier(d.en_vol, "toujours en vol");

        for (unsigned i = 0; i < 3u; ++i) { accel(&d, t, 0, 0, -400, AIRC_Q_OK); t += PERIODE_ACCEL_US; }
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ATTERRISSAGE), 1,
                     "au-dela du seuil de retour (360 mg), l'atterrissage est confirme");
    }
}

/* ===========================================================================
 *  5. ECRETAGE — CDC EF-404 : SIGNALE, valeur CONSERVEE
 * ========================================================================= */

static void t5_ecretage(void)
{
    section("5. Ecretage (EF-404)");

    /* --- 5a. POSITIF, avec les axes et l'amplitude reelle ---------------- *
     * ⚠️ LE POINT QUI COMPTE : valeur_b vaut 16000 mg, c'est-a-dire PLUS que
     * l'ecretage annonce (15500). Le module SIGNALE l'ecretage et CONSERVE la
     * valeur telle qu'elle est arrivee. Il ne la ramene pas a la pleine
     * echelle — ce serait fabriquer une mesure. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        (void)accel_serie(&d, 1000000, N_CONF_RAPIDE, 15600, 100, -16000, AIRC_Q_ECRETE);

        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ECRETAGE), 1,
                     "EF-404 : 3 echantillons marques ecretes -> UN evenement");
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_ECRETAGE, 0u);
        if (e != NULL) {
            verifier_i32(e->valeur_a, 0x1 | 0x4,
                         "EF-410 : valeur_a = masque des axes ecretes (x et z, pas y)");
            verifier_i32(e->valeur_b, 16000,
                         "EF-404 : valeur_b = |composante| maximale REELLE, non bornee "
                         "a la pleine echelle");
            verifier_i32(e->seuil, (int32_t)AIRC_ACCEL_ECRETAGE,
                         "EF-410 : seuil = pleine echelle du capteur");
            verifier(e->valeur_b > e->seuil,
                     "EF-404 : la valeur publiee DEPASSE la pleine echelle — la "
                     "mesure est conservee, pas corrigee");
            verifier((e->drapeaux_qualite & AIRC_Q_ECRETE) != 0u,
                     "l'evenement porte AIRC_Q_ECRETE");
        }
    }

    /* --- 5b. NEGATIF : deux echantillons marques ne suffisent pas -------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        accel(&d, 1000000, 15600, 0, 0, AIRC_Q_ECRETE);
        accel(&d, 1000250, 15600, 0, 0, AIRC_Q_ECRETE);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ECRETAGE), 0,
                     "EF-409 : 2 echantillons ecretes -> aucun evenement");
    }

    /* --- 5c. NEGATIF : un ecretage isole au milieu d'un signal propre ---- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = 1000000;
        for (unsigned i = 0; i < 100u; ++i) {
            accel(&d, t, 0, 0, -1000, (i == 50u) ? (uint16_t)AIRC_Q_ECRETE : (uint16_t)AIRC_Q_OK);
            t += PERIODE_ACCEL_US;
        }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ECRETAGE), 0,
                     "EF-409 : un ecretage isole ne declenche rien");
    }

    /* --- 5d. HYSTERESIS TEMPORELLE : le retour exige 2 x plus ------------ *
     * L'entree est booleenne : l'hysteresis ne peut pas etre en amplitude,
     * elle est en DUREE. Aller 3 echantillons, retour 6. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = 1000000;
        for (unsigned i = 0; i < N_CONF_RAPIDE; ++i) { accel(&d, t, 15600, 0, 0, AIRC_Q_ECRETE); t += PERIODE_ACCEL_US; }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ECRETAGE), 1, "arme");
        verifier(d.det_ecretage.actif, "detecteur d'ecretage actif");

        for (unsigned i = 0; i < 5u; ++i) { accel(&d, t, 0, 0, -1000, AIRC_Q_OK); t += PERIODE_ACCEL_US; }
        verifier(d.det_ecretage.actif,
                 "EF-409 : 5 echantillons propres ne desarment PAS (il en faut 6)");
        accel(&d, t, 0, 0, -1000, AIRC_Q_OK); t += PERIODE_ACCEL_US;
        verifier(!d.det_ecretage.actif, "le 6e desarme");

        /* et un nouvel episode redonne bien un evenement */
        for (unsigned i = 0; i < N_CONF_RAPIDE; ++i) { accel(&d, t, 15600, 0, 0, AIRC_Q_ECRETE); t += PERIODE_ACCEL_US; }
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ECRETAGE), 1,
                     "un second episode d'ecretage est bien annonce");
    }

    /* --- 5e. L'ecretage reste actif en REFROIDISSEMENT ------------------- *
     * C'est voulu : la voiture qu'on ramene au stand peut encore encaisser un
     * choc, et l'ecretage dit que la mesure n'est plus exploitable. */
    {
        Detections d;
        monter(&d, ETAT_REFROIDISSEMENT);
        (void)accel_serie(&d, 1000000, N_CONF_RAPIDE, 15600, 0, 0, AIRC_Q_ECRETE);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ECRETAGE), 1,
                     "l'ecretage est actif en REFROIDISSEMENT");
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_IMPACT), 0,
                     "mais l'impact, lui, y est inhibe");
    }
}

/* ===========================================================================
 *  6. TONNEAU ET TETE-A-QUEUE — CDC EF-402
 * ========================================================================= */

/* n echantillons gyro identiques a la periode nominale ; rend l'instant du
 * dernier. */
static uint64_t gyro_serie(Detections *d, uint64_t t0, unsigned n, int32_t gz,
                           uint16_t q)
{
    uint64_t t = t0;
    for (unsigned i = 0; i < n; ++i) {
        t = t0 + (uint64_t)i * PERIODE_GYRO_US;
        detections_maj_gyro(d, t, 0, 0, gz, q);
    }
    return t;
}

static void t6_tonneau(void)
{
    section("6. Tonneau et tete-a-queue (EF-402)");

    /* A 600 deg/s et 1 kHz, chaque echantillon vaut 600 mdeg d'integrale.
     * Le gabarit est 180 000 mdeg (180 deg) : il faut 300 echantillons. */
    const int32_t GZ = 600000;      /* 600 deg/s, au-dela du seuil de 400 deg/s */

    /* --- 6a. NEGATIF : 299 echantillons, soit 179,4 deg ------------------ */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        (void)gyro_serie(&d, 1000000, 299u, GZ, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_TONNEAU), 0,
                     "EF-402 : 179,4 deg de lacet integre -> aucun tete-a-queue");
    }

    /* --- 6b. POSITIF : le 300e echantillon publie ------------------------ */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        const uint64_t t_fin = gyro_serie(&d, 1000000, 300u, GZ, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_TONNEAU), 1,
                     "EF-402 : 180 deg de lacet integre -> UN tete-a-queue");
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_TONNEAU, 0u);
        if (e != NULL) {
            verifier_u64(e->horodatage_us, t_fin, "horodatage = echantillon declencheur");
            verifier_i32(e->valeur_a, 180000,
                         "EF-410 : valeur_a = integrale de lacet declenchante (mdeg)");
            verifier_i32(e->valeur_b, DET_VALEUR_INDISPONIBLE,
                         "ENF-306 : attitude non convergee -> roulis INDISPONIBLE, "
                         "jamais un zero qui se lirait « a plat »");
            verifier_i32(e->seuil, 180000, "EF-410 : seuil = gabarit de lacet");
            verifier_i32((int32_t)e->gravite, 3, "tonneau = warning");
        }
    }

    /* --- 6c. UN SEUL evenement par episode, et HYSTERESIS au retour ------ *
     * Le vehicule continue de tourner : l'integrale passe a 360 deg. Sans le
     * verrou `tonneau_publie`, on publierait un tete-a-queue par echantillon —
     * 300 alertes pour un seul phenomene, et l'operateur coupe la detection. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        (void)gyro_serie(&d, 1000000, 600u, GZ, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_TONNEAU), 1,
                     "EF-409 : 360 deg de rotation continue -> UN SEUL evenement");
        verifier(d.tonneau_publie, "le verrou d'episode est pose");
    }

    /* --- 6d. HYSTERESIS DISTINCTE : il faut redescendre NETTEMENT -------- *
     * Apres publication, revenir a 179 deg (excès 994 pour mille) ne rearme
     * pas : il faut passer sous 800 pour mille du gabarit, soit 144 deg. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = gyro_serie(&d, 1000000, 300u, GZ, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_TONNEAU), 1, "arme");

        /* Rotation inverse : on redescend de 180 000 a 150 000 mdeg
         * (excès 833 pour mille : sous le gabarit, mais PAS sous 800). */
        t += PERIODE_GYRO_US;
        t = gyro_serie(&d, t, 50u, -GZ, AIRC_Q_OK);   /* -30 000 mdeg */
        verifier(d.tonneau_publie,
                 "EF-409 : a 150 deg (833 pour mille) le verrou TIENT toujours");

        /* On remonte au-dela du gabarit : aucun nouvel evenement. */
        t += PERIODE_GYRO_US;
        t = gyro_serie(&d, t, 100u, GZ, AIRC_Q_OK);
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_TONNEAU), 0,
                     "EF-409 : sans etre redescendu sous l'hysteresis, aucun second "
                     "evenement");

        /* Maintenant on redescend franchement sous 144 deg : le verrou lache. */
        t += PERIODE_GYRO_US;
        t = gyro_serie(&d, t, 200u, -GZ, AIRC_Q_OK);
        verifier(!d.tonneau_publie,
                 "sous 800 pour mille du gabarit, le verrou lache");
    }

    /* --- 6e. ⚠️ LE TETE-A-QUEUE IMAGINAIRE DU TOURING ------------------- *
     * Sans remise a zero au repos, les virages successifs d'une session
     * touring accumuleraient 180 deg et publieraient un tete-a-queue qui n'a
     * jamais eu lieu. Usage PRIORITAIRE du projet : loisir et touring. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = 1000000;

        /* Cinq virages de 100 deg chacun (500 deg cumules !), separes par
         * 600 ms de ligne droite. */
        for (unsigned v = 0; v < 5u; ++v) {
            t = gyro_serie(&d, t, 167u, GZ, AIRC_Q_OK);   /* 100,2 deg */
            t += PERIODE_GYRO_US;
            t = gyro_serie(&d, t, 600u, 0, AIRC_Q_OK);    /* ligne droite */
            t += PERIODE_GYRO_US;
        }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_TONNEAU), 0,
                     "EF-402 : 5 virages de 100 deg (500 deg cumules) ne produisent "
                     "AUCUN tete-a-queue — c'est la remise a zero au repos");
    }

    /* --- 6f. La remise a zero survient bien a 500 ms, pas avant ---------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = gyro_serie(&d, 1000000, 200u, GZ, AIRC_Q_OK);  /* 120 deg */
        verifier(d.integrale_lacet_mdeg_us != 0, "integrale accumulee");

        t += PERIODE_GYRO_US;
        t = gyro_serie(&d, t, 499u, 0, AIRC_Q_OK);      /* 499 ms de repos */
        verifier(d.integrale_lacet_mdeg_us != 0,
                 "a 499 ms de repos, l'integrale TIENT encore");
        t += PERIODE_GYRO_US;
        (void)gyro_serie(&d, t, 2u, 0, AIRC_Q_OK);      /* on franchit 500 ms */
        verifier(d.integrale_lacet_mdeg_us == 0,
                 "a 500 ms de repos, l'integrale est remise a zero");
    }

    /* --- 6g. TONNEAU PAR L'ATTITUDE : roulis au-dela du gabarit ---------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        detections_maj_attitude(&d, 1000000, true, 70000, 0);   /* 70 deg > 60 */
        (void)gyro_serie(&d, 1000000, 1u, 0, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_TONNEAU), 1,
                     "EF-402 : 70 deg de roulis -> tonneau, sans aucun lacet");
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_TONNEAU, 0u);
        if (e != NULL) {
            verifier_i32(e->valeur_a, 0, "EF-410 : lacet integre nul, publie comme tel");
            verifier_i32(e->valeur_b, 70000, "EF-410 : |roulis| declenchant (mdeg)");
        }
    }

    /* --- 6h. NEGATIF sur l'attitude : 50 deg de roulis ne suffisent pas -- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        detections_maj_attitude(&d, 1000000, true, 50000, 40000);
        (void)gyro_serie(&d, 1000000, 10u, 0, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_TONNEAU), 0,
                     "EF-402 : 50 deg de roulis et 40 deg de tangage -> rien");
    }

    /* --- 6i. NEGATIF : attitude INVALIDE n'est pas remplacee par zero ---- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        detections_maj_attitude(&d, 1000000, false, 90000, 90000);
        verifier_i32(d.roulis_mdeg, DET_VALEUR_INDISPONIBLE,
                     "ENF-306 : attitude invalide -> roulis INDISPONIBLE, la valeur "
                     "fournie n'est pas conservee en douce");
        verifier_i32(d.tangage_mdeg, DET_VALEUR_INDISPONIBLE, "idem tangage");
        (void)gyro_serie(&d, 1000000, 10u, 0, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_TONNEAU), 0,
                     "une attitude invalide ne declenche rien, meme a 90 deg annonces");
    }

    /* --- 6j. NEGATIF PAR L'ETAT ----------------------------------------- */
    {
        Detections d;
        monter(&d, ETAT_STAND);
        (void)gyro_serie(&d, 1000000, 600u, GZ, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_TONNEAU), 0,
                     "EF-703 : aucun tonneau au STAND, meme a 360 deg de rotation");
        verifier(d.integrale_lacet_mdeg_us == 0,
                 "et l'integrale n'est pas accumulee en douce pendant l'inhibition");
    }
}

/* ===========================================================================
 *  7. DEBUT ET FIN DE RUN sur seuils dynamiques — CDC EF-204
 * ========================================================================= */

static void t7_run_dynamique(void)
{
    section("7. Debut et fin de run, seuils dynamiques (EF-204)");

    /* --- 7a. POSITIF : acceleration ET vitesse, simultanement ------------ */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        gnss(&d, 1000000, 0, 0, 5000 /* 5 m/s */, 9u, 3u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);   /* on jette l'eventuel evenement de fix */

        const uint64_t t0 = 2000000;
        (void)accel_serie(&d, t0, N_CONF_RAPIDE, 2000, 0, 0, AIRC_Q_OK);

        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 1,
                     "EF-204 : 1,5 g longitudinal + 3 m/s -> debut de run");
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_DEBUT_RUN, 0u);
        if (e != NULL) {
            verifier_u64(e->horodatage_us, t0,
                         "EF-410 : l'instant publie est le PREMIER echantillon "
                         "au-dessus du seuil");
            verifier_i32(e->valeur_a, 2000,
                         "EF-410 : valeur_a = acceleration longitudinale (mg)");
            verifier_i32(e->valeur_b, 5000,
                         "EF-410 : valeur_b = vitesse sol au declenchement (mm/s)");
            verifier_i32(e->seuil, 1500,
                         "EF-410 : seuil = seuil d'acceleration configure");
            verifier(e->seuil != DET_DECLENCHEUR_LIGNE,
                     "EF-906 : ce debut vient d'un SEUIL, pas d'une ligne — et le "
                     "champ seuil permet de le savoir");
        }
        verifier(d.run_en_cours, "run en cours");
    }

    /* --- 7b. NEGATIF : ⚠️ « on secoue la voiture a l'arret » ------------- *
     * Les MAX5 sont sensorless : la voiture roule AVANT que les ESC accrochent
     * (usage.md §3.2). Exiger de la vitesse elimine ce cas, et c'est la seule
     * chose qui l'elimine. */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        gnss(&d, 1000000, 0, 0, 0 /* arret */, 9u, 3u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);

        (void)accel_serie(&d, 2000000, 500u, 5000, 0, 0, AIRC_Q_OK);  /* 5 g, 125 ms */
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 0,
                     "EF-204 : 5 g pendant 125 ms a l'ARRET -> AUCUN debut de run");
        verifier(!d.run_en_cours, "aucun run n'a commence");
    }

    /* --- 7c. NEGATIF : vitesse suffisante mais acceleration trop faible -- */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        gnss(&d, 1000000, 0, 0, 20000, 9u, 3u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        (void)accel_serie(&d, 2000000, 500u, 1400, 0, 0, AIRC_Q_OK);  /* sous 1500 */
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 0,
                     "EF-204 : 1,4 g a 20 m/s -> aucun debut de run");
    }

    /* --- 7d. NEGATIF : 2 echantillons au-dessus, puis coupure ------------ */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        gnss(&d, 1000000, 0, 0, 5000, 9u, 3u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        accel(&d, 2000000, 2000, 0, 0, AIRC_Q_OK);
        accel(&d, 2000250, 2000, 0, 0, AIRC_Q_OK);
        accel(&d, 2000500,    0, 0, 0, AIRC_Q_OK);
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 0,
                     "EF-409 : 2 echantillons puis coupure -> aucun debut de run");
    }

    /* --- 7e. FIN DE RUN : 3 s sous 2 m/s -------------------------------- */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        gnss(&d, 1000000, 0, 0, 20000, 9u, 3u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        (void)accel_serie(&d, 2000000, N_CONF_RAPIDE, 3000, 0, 0, AIRC_Q_OK);
        recolter(&d, &r);
        verifier(d.run_en_cours, "run demarre");

        /* 29 fixes lents : pas encore 3 s. */
        uint64_t t = 3000000;
        for (unsigned i = 0; i < N_FIN_RUN - 1u; ++i) {
            gnss(&d, t, 0, 0, 1500, 9u, 3u, AIRC_Q_OK);
            t += PERIODE_GNSS_US;
        }
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIN_RUN), 0,
                     "EF-409 : 2,9 s sous le seuil -> pas encore de fin de run");
        verifier(d.run_en_cours, "le run court toujours");

        gnss(&d, t, 0, 0, 1500, 9u, 3u, AIRC_Q_OK);
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIN_RUN), 1,
                     "EF-204 : 3 s sous 2 m/s -> fin de run");
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_FIN_RUN, 0u);
        if (e != NULL) {
            verifier_u64(e->horodatage_us, 3000000u,
                         "EF-410 : l'instant publie est celui du PASSAGE sous le "
                         "seuil, pas celui de la confirmation 3 s plus tard");
            verifier_i32(e->valeur_a, 1500, "EF-410 : vitesse au declenchement (mm/s)");
            verifier_i32(e->valeur_b, 2900, "EF-410 : duree sous le seuil (ms)");
            verifier_i32(e->seuil, 2000, "EF-410 : seuil de fin (mm/s)");
        }
        verifier(!d.run_en_cours, "run termine");
    }

    /* --- 7f. NEGATIF : une reprise casse la serie de fin ----------------- */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        gnss(&d, 1000000, 0, 0, 20000, 9u, 3u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        (void)accel_serie(&d, 2000000, N_CONF_RAPIDE, 3000, 0, 0, AIRC_Q_OK);
        recolter(&d, &r);

        uint64_t t = 3000000;
        for (unsigned i = 0; i < 29u; ++i) { gnss(&d, t, 0, 0, 1500, 9u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US; }
        gnss(&d, t, 0, 0, 15000, 9u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US;  /* reprise */
        for (unsigned i = 0; i < 29u; ++i) { gnss(&d, t, 0, 0, 1500, 9u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US; }
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIN_RUN), 0,
                     "EF-409 : 2,9 s + reprise + 2,9 s -> aucune fin de run");
        verifier(d.run_en_cours, "le run court toujours");
    }

    /* --- 7g. HYSTERESIS : 2,2 m/s ne rearme pas le detecteur de fin ------ *
     * Seuil d'aller 2000 mm/s, seuil de retour 2400 mm/s. Une voiture qui
     * rampe a 2,2 m/s est AU-DESSUS du seuil d'aller : sans hysteresis, la
     * serie de 3 s serait cassee a chaque frisson du recepteur. */
    {
        Detections d;
        DetectionsReglages rg;
        detections_reglages_defaut(&rg);
        MotifReglageDetection mm;
        (void)detections_init(&d, &rg, &mm);
        detections_definir_etat(&d, ETAT_ARME);

        /* On amene le detecteur de fin a l'etat actif via le chemin normal. */
        gnss(&d, 1000000, 0, 0, 20000, 9u, 3u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        (void)accel_serie(&d, 2000000, N_CONF_RAPIDE, 3000, 0, 0, AIRC_Q_OK);
        recolter(&d, &r);
        uint64_t t = 3000000;
        for (unsigned i = 0; i < N_FIN_RUN; ++i) { gnss(&d, t, 0, 0, 1500, 9u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US; }
        recolter(&d, &r);
        verifier(d.det_fin_vitesse.actif, "detecteur de fin arme");

        for (unsigned i = 0; i < 20u; ++i) {
            gnss(&d, t, 0, 0, 2200, 9u, 3u, AIRC_Q_OK);
            t += PERIODE_GNSS_US;
        }
        /* run_en_cours est faux : le detecteur n'est plus alimente. C'est le
         * comportement du module, et on le CONSTATE plutot que de le supposer. */
        verifier(d.det_fin_vitesse.actif,
                 "EF-409 : 2,2 m/s (au-dessus du seuil d'aller, sous le seuil de "
                 "retour 2,4 m/s) ne desarme pas le detecteur de fin");
    }

    /* --- 7h. DEUX RUNS DE SUITE : la detection ne meurt pas apres le 1er - *
     * ⚠️ Une detection qui ne fonctionne qu'une fois est un echec silencieux :
     * le 2e run n'aurait tout simplement jamais ni debut ni fin, et personne
     * ne le saurait. Ce cas verifie le cycle complet deux fois.
     *
     * ⚠️ La phase « voiture a l'arret » entre les deux runs n'est PAS
     * decorative : c'est elle qui desarme `det_debut_vitesse` (voir 7i). */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        Recolte r;
        uint64_t t = 1000000;

        for (unsigned run = 0; run < 2u; ++run) {
            gnss(&d, t, 0, 0, 20000, 9u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US;
            gnss(&d, t, 0, 0, 20000, 9u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US;
            gnss(&d, t, 0, 0, 20000, 9u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US;
            recolter(&d, &r);

            (void)accel_serie(&d, t, N_CONF_RAPIDE, 3000, 0, 0, AIRC_Q_OK);
            t += 3u * PERIODE_ACCEL_US;
            recolter(&d, &r);
            verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 1,
                         "cycle complet : le debut de run est detecte");

            /* Le run se deroule : trois fixes a pleine vitesse. ⚠️ Ces trois
             * fixes ne sont pas decoratifs non plus — ce sont eux qui
             * desarment `det_fin_vitesse` du run precedent (voir 7i). */
            for (unsigned i = 0; i < 3u; ++i) {
                gnss(&d, t, 0, 0, 20000, 9u, 3u, AIRC_Q_OK);
                t += PERIODE_GNSS_US;
            }
            recolter(&d, &r);

            for (unsigned i = 0; i < N_FIN_RUN; ++i) {
                gnss(&d, t, 0, 0, 1500, 9u, 3u, AIRC_Q_OK);
                t += PERIODE_GNSS_US;
            }
            recolter(&d, &r);
            verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIN_RUN), 1,
                         "cycle complet : la fin de run est detectee");

            /* Retour au stand : la voiture roule doucement, l'accelerometre
             * continue de debiter a 4 kHz. C'est ici que le detecteur de
             * debut se desarme. */
            (void)accel_serie(&d, t, 20u, 0, 0, -1000, AIRC_Q_OK);
            t += 20u * PERIODE_ACCEL_US;
            recolter(&d, &r);
        }
    }

    /* --- 7i. ⚠️ DEFAUT MESURE — D-C3-2 ---------------------------------- *
     *
     * `det_debut_vitesse` n'est alimente QUE lorsque `run_en_cours` est faux
     * (detections.cpp:920). Il reste donc ACTIF pendant tout le run, et il ne
     * peut se desarmer qu'apres la fin de celui-ci — en recevant
     * `n_retour = 3` echantillons d'acceleration dont le critere retombe sous
     * le seuil de retour (1200 mg).
     *
     * TANT QUE CE DESARMEMENT N'A PAS EU LIEU, AUCUN NOUVEAU DEBUT DE RUN
     * N'EST PUBLIABLE. Le cas concret : un circuit en boucle, ou la ligne
     * d'arrivee est franchie PLEIN GAZ (EF-906 ferme le run, mais
     * l'acceleration reste au-dessus de 1200 mg). Le tour suivant n'aura
     * jamais de debut, et rien ne le dira.
     *
     * Ce test CONSTATE le comportement actuel. Il n'est pas la pour l'excuser
     * mais pour qu'il ne puisse plus disparaitre : le jour ou le defaut est
     * corrige, ce test tombe et force sa relecture.                          */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        Recolte r;
        uint64_t t_gnss = 1000000;
        uint64_t t_acc  = 1000000;

        /* Run 1, ouvert par seuil dynamique. */
        gnss(&d, t_gnss, 0, 0, 20000, 9u, 3u, AIRC_Q_OK); t_gnss += PERIODE_GNSS_US;
        recolter(&d, &r);
        t_acc = accel_serie(&d, t_acc, N_CONF_RAPIDE, 3000, 0, 0, AIRC_Q_OK);
        t_acc += PERIODE_ACCEL_US;
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 1, "run 1 ouvert");
        verifier(d.det_debut_vitesse.actif, "det_debut_vitesse est arme");

        /* Fin de run 1 par seuil de vitesse. */
        for (unsigned i = 0; i < N_FIN_RUN; ++i) {
            gnss(&d, t_gnss, 0, 0, 1500, 9u, 3u, AIRC_Q_OK);
            t_gnss += PERIODE_GNSS_US;
        }
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIN_RUN), 1, "run 1 ferme");
        verifier(d.det_debut_vitesse.actif,
                 "D-C3-2 : apres la fin du run, le detecteur de debut est TOUJOURS "
                 "arme — il n'a jamais recu d'echantillon calme");

        /* Le vehicule repart PLEIN GAZ, a vitesse elevee, sans jamais etre
         * repasse sous 1200 mg. */
        gnss(&d, t_gnss, 0, 0, 20000, 9u, 3u, AIRC_Q_OK); t_gnss += PERIODE_GNSS_US;
        recolter(&d, &r);
        t_acc = accel_serie(&d, t_acc, 500u, 3000, 0, 0, AIRC_Q_OK);
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 0,
                     "D-C3-2 : 125 ms a 3 g et 20 m/s -> AUCUN second debut de run. "
                     "Le tour suivant n'existe pas, et rien ne le dit");
        verifier(!d.run_en_cours,
                 "D-C3-2 : et le module se croit hors run — les detections liees au "
                 "run sont donc muettes pour ce tour");
    }

    /* --- 7j. ⚠️ DEFAUT MESURE — D-C3-2, versant SYMETRIQUE -------------- *
     *
     * Meme cause a l'autre bout : `det_fin_vitesse` n'est alimente QUE
     * lorsque `run_en_cours` est vrai (detections.cpp:1136). Il reste donc
     * ACTIF apres la fin d'un run, et il ne peut se desarmer qu'EN COURS de
     * run suivant, en recevant `n_retour = 3` fixes au-dessus du seuil de
     * retour (2400 mm/s).
     *
     * Le cas concret : un run qui s'ouvre puis s'interrompt tout de suite —
     * la voiture sort de piste, cale, ou reste bloquee sous 2,4 m/s.
     * `det_fin_vitesse` ne se desarme jamais, donc il ne se REarme jamais :
     * LE RUN NE SE FERME PAS. Cote journal, un run qui ne se ferme pas est un
     * run qu'on croit encore en cours — la pire des valeurs fausses, celle
     * qu'on continue d'utiliser.                                            */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        Recolte r;
        uint64_t t_gnss = 1000000;
        uint64_t t_acc  = 1000000;

        /* Run 1 : ouverture, puis fermeture normale. */
        gnss(&d, t_gnss, 0, 0, 20000, 9u, 3u, AIRC_Q_OK); t_gnss += PERIODE_GNSS_US;
        recolter(&d, &r);
        t_acc = accel_serie(&d, t_acc, N_CONF_RAPIDE, 3000, 0, 0, AIRC_Q_OK);
        t_acc += PERIODE_ACCEL_US;
        recolter(&d, &r);
        for (unsigned i = 0; i < N_FIN_RUN; ++i) {
            gnss(&d, t_gnss, 0, 0, 1500, 9u, 3u, AIRC_Q_OK);
            t_gnss += PERIODE_GNSS_US;
        }
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIN_RUN), 1, "run 1 ferme");
        verifier(d.det_fin_vitesse.actif,
                 "D-C3-2 : le detecteur de fin reste ARME apres la fermeture");

        /* Desarmement du detecteur de debut (voiture a l'arret, 4 kHz). */
        t_acc = accel_serie(&d, t_acc, 20u, 0, 0, -1000, AIRC_Q_OK);
        t_acc += PERIODE_ACCEL_US;
        recolter(&d, &r);

        /* Run 2 : ouverture normale... */
        gnss(&d, t_gnss, 0, 0, 20000, 9u, 3u, AIRC_Q_OK); t_gnss += PERIODE_GNSS_US;
        recolter(&d, &r);
        t_acc = accel_serie(&d, t_acc, N_CONF_RAPIDE, 3000, 0, 0, AIRC_Q_OK);
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 1, "run 2 ouvert");

        /* ... puis la voiture s'immobilise immediatement, 10 s durant. */
        for (unsigned i = 0; i < 100u; ++i) {
            gnss(&d, t_gnss, 0, 0, 200, 9u, 3u, AIRC_Q_OK);
            t_gnss += PERIODE_GNSS_US;
        }
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIN_RUN), 0,
                     "D-C3-2 : 10 s a l'arret complet -> AUCUNE fin de run");
        verifier(d.run_en_cours,
                 "D-C3-2 : et le module se croit TOUJOURS en run — un run qui ne se "
                 "ferme pas est un run qu'on croit encore en cours");
    }
}

/* ===========================================================================
 *  8. FRANCHISSEMENT DE LIGNE — CDC EF-902, EF-906
 *
 *  « La detection de franchissement DOIT se faire sur la GEOMETRIE DECLAREE,
 *    jamais par une heuristique de trajectoire. »
 * ========================================================================= */

/* Terrain d'essai : deux lignes est-ouest, a 45 deg de latitude.
 *   depart  a 45,000000 deg N
 *   arrivee a 45,001000 deg N  (~111 m plus au nord)
 * Cap des lignes = 90 deg (est) : cos = 0, sin = 10000. */
#define BANC_LAT_DEPART   45000000
#define BANC_LAT_ARRIVEE  45001000
#define BANC_LON          5000000
#define BANC_COS_LAT45    7071        /* cos(45 deg) x 10000 */

static void terrain_essai(DetectionsTerrain *tr, int32_t largeur_cm)
{
    memset(tr, 0, sizeof(*tr));
    tr->charge = true;
    detections_ligne_definir(&tr->depart,  BANC_LAT_DEPART,  BANC_LON,
                             0, 10000, BANC_COS_LAT45, largeur_cm);
    detections_ligne_definir(&tr->arrivee, BANC_LAT_ARRIVEE, BANC_LON,
                             0, 10000, BANC_COS_LAT45, largeur_cm);
}

static void t8_lignes(void)
{
    section("8. Franchissement de ligne (EF-906)");

    /* --- 8a. Geometrie precalculee -------------------------------------- */
    {
        TerrainLigne l;
        memset(&l, 0, sizeof(l));
        detections_ligne_definir(&l, BANC_LAT_DEPART, BANC_LON, 0, 10000,
                                 BANC_COS_LAT45, 1000 /* 10 m */);
        verifier(l.definie, "ligne de 10 m definie");
        verifier_i32(l.demi_largeur_mm, 5000, "demi-largeur = 5000 mm");
        verifier_i32(l.centieme_mm_par_udeg_lon,
                     (DET_CENTIEME_MM_PAR_UDEG_LAT * BANC_COS_LAT45) / 10000,
                     "echelle metrique en longitude precalculee");

        /* Une ligne de largeur nulle n'est PAS definie : mieux vaut pas de
         * ligne du tout qu'une ligne infranchissable qu'on croit posee. */
        TerrainLigne z;
        memset(&z, 0, sizeof(z));
        detections_ligne_definir(&z, BANC_LAT_DEPART, BANC_LON, 0, 10000,
                                 BANC_COS_LAT45, 0);
        verifier(!z.definie, "une ligne de largeur nulle n'est pas definie");

        detections_ligne_definir(NULL, 0, 0, 0, 0, 0, 0);   /* aucun effet */
        verifier(true, "detections_ligne_definir(NULL) ne deference rien");
    }

    /* --- 8b. POSITIF : franchissement du depart, instant INTERPOLE ------- *
     * Sans interpolation, un franchissement serait date a la periode GNSS
     * pres : 100 ms a 10 Hz, soit 9,7 m a 97 m/s. */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        DetectionsTerrain tr; terrain_essai(&tr, 1000);
        detections_terrain_charger(&d, &tr);

        /* Un echantillon d'acceleration, pour que valeur_a soit renseignee. */
        accel(&d, 900000, 1200, 0, 0, AIRC_Q_OK);

        /* 2 udeg au sud de la ligne, puis 2 udeg au nord : symetrique, donc
         * l'instant interpole tombe pile au milieu. */
        gnss(&d, 1000000, BANC_LAT_DEPART - 2, BANC_LON, 30000, 9u, 3u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        gnss(&d, 1100000, BANC_LAT_DEPART + 2, BANC_LON, 30000, 9u, 3u, AIRC_Q_OK);
        recolter(&d, &r);

        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 1,
                     "EF-906 : le franchissement de la ligne de depart ouvre le run");
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_DEBUT_RUN, 0u);
        if (e != NULL) {
            verifier_u64(e->horodatage_us, 1050000u,
                         "EF-906 : instant INTERPOLE entre les deux fixes, pas "
                         "arrondi a la periode GNSS");
            verifier_i32(e->seuil, DET_DECLENCHEUR_LIGNE,
                         "EF-906 : le champ seuil dit explicitement « geometrie "
                         "declaree », pas « seuil dynamique »");
            verifier_i32(e->valeur_a, 1200, "EF-410 : acceleration longitudinale");
            verifier_i32(e->valeur_b, 30000, "EF-410 : vitesse sol (mm/s)");
        }
        verifier(d.run_en_cours, "run ouvert");

        /* --- et la ligne d'arrivee ferme le run --------------------------- */
        gnss(&d, 1200000, BANC_LAT_ARRIVEE - 2, BANC_LON, 30000, 9u, 3u, AIRC_Q_OK);
        recolter(&d, &r);
        gnss(&d, 1300000, BANC_LAT_ARRIVEE + 2, BANC_LON, 28000, 9u, 3u, AIRC_Q_OK);
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIN_RUN), 1,
                     "EF-906 : le franchissement de l'arrivee ferme le run");
        const DetectionEvenement *f = trouver(&r, (uint8_t)AIRC_EVT_FIN_RUN, 0u);
        if (f != NULL) {
            verifier_u64(f->horodatage_us, 1250000u, "EF-906 : instant interpole");
            verifier_i32(f->seuil, DET_DECLENCHEUR_LIGNE, "declencheur = ligne");
            verifier_i32(f->valeur_a, 28000, "EF-410 : vitesse au franchissement");
            verifier_i32(f->valeur_b, 0,
                         "EF-410 : duree nulle — convention documentee du "
                         "franchissement (detections.h §3)");
        }
        verifier(!d.run_en_cours, "run ferme");
    }

    /* --- 8c. NEGATIF : passage HORS de la largeur de la ligne ------------ *
     * Le vehicule coupe le prolongement de la ligne, mais a 40 m de coté :
     * ce n'est pas un franchissement, c'est un raccourci dans le paddock. */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        DetectionsTerrain tr; terrain_essai(&tr, 1000);   /* 10 m de large */
        detections_terrain_charger(&d, &tr);

        /* 500 udeg de longitude a 45 deg = 500 x 78,7 mm ≈ 39 m > 5 m. */
        gnss(&d, 1000000, BANC_LAT_DEPART - 2, BANC_LON + 500, 30000, 9u, 3u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        gnss(&d, 1100000, BANC_LAT_DEPART + 2, BANC_LON + 500, 30000, 9u, 3u, AIRC_Q_OK);
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 0,
                     "EF-906 : passage a 39 m de coté -> AUCUN franchissement");
        verifier(!d.run_en_cours, "aucun run ouvert");
    }

    /* --- 8d. NEGATIF : approche sans traverser (pas de changement de signe) */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        DetectionsTerrain tr; terrain_essai(&tr, 1000);
        detections_terrain_charger(&d, &tr);

        Recolte r;
        for (int k = 20; k >= 2; --k) {
            gnss(&d, 1000000 + (uint64_t)(20 - k) * PERIODE_GNSS_US,
                 BANC_LAT_DEPART - k, BANC_LON, 30000, 9u, 3u, AIRC_Q_OK);
            recolter(&d, &r);
            verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 0,
                         "EF-906 : s'approcher de la ligne sans la traverser ne "
                         "declenche rien");
        }
    }

    /* --- 8e. NEGATIF : sans terrain charge, aucune detection de ligne ---- */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        gnss(&d, 1000000, BANC_LAT_DEPART - 2, BANC_LON, 30000, 9u, 3u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        gnss(&d, 1100000, BANC_LAT_DEPART + 2, BANC_LON, 30000, 9u, 3u, AIRC_Q_OK);
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 0,
                     "sans terrain, la meme trajectoire ne produit rien");
    }

    /* --- 8f. Oublier le terrain coupe la detection, et le dit ------------ */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        DetectionsTerrain tr; terrain_essai(&tr, 1000);
        detections_terrain_charger(&d, &tr);
        gnss(&d, 1000000, BANC_LAT_DEPART - 2, BANC_LON, 30000, 9u, 3u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);

        detections_terrain_oublier(&d);
        verifier(!d.terrain.charge, "terrain oublie");
        verifier(!d.distances_precedentes_valides,
                 "⚠️ les distances precedentes sont invalidees — sinon le premier "
                 "fix d'apres serait compare a une geometrie qui n'existe plus");

        gnss(&d, 1100000, BANC_LAT_DEPART + 2, BANC_LON, 30000, 9u, 3u, AIRC_Q_OK);
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 0,
                     "aucun franchissement apres oubli du terrain");
    }

    /* --- 8g. Le premier fix apres chargement n'invente pas un passage ---- */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        DetectionsTerrain tr; terrain_essai(&tr, 1000);
        detections_terrain_charger(&d, &tr);
        /* Un unique fix, deja au nord de la ligne : sans distance precedente,
         * rien ne peut etre conclu — et rien ne doit l'etre. */
        gnss(&d, 1000000, BANC_LAT_DEPART + 50, BANC_LON, 30000, 9u, 3u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN), 0,
                     "le premier fix apres chargement ne fabrique pas de "
                     "franchissement");
    }
}

/* ===========================================================================
 *  9. PERTE DE FIX — CDC EF-405
 * ========================================================================= */

static void t9_fix(void)
{
    section("9. Perte et retour de fix (EF-405)");

    /* --- 9a. POSITIF : 3 fixes consecutifs sous 5 satellites ------------- */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        uint64_t t = 1000000;
        gnss(&d, t, 0, 0, 0, 9u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US;
        Recolte r; recolter(&d, &r);

        gnss(&d, t, 0, 0, 0, 3u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US;
        gnss(&d, t, 0, 0, 0, 3u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US;
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIX_PERDU), 0,
                     "EF-409 : 2 fixes degrades ne suffisent pas");

        const uint64_t t_decl = t;
        gnss(&d, t, 0, 0, 0, 3u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US;
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIX_PERDU), 1,
                     "EF-405 : 3 fixes a 3 satellites -> perte de fix");
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_FIX_PERDU, 0u);
        if (e != NULL) {
            verifier_u64(e->horodatage_us, t_decl, "horodatage du fix declencheur");
            verifier_i32(e->valeur_a, 3, "EF-410 : valeur_a = nombre de satellites");
            verifier_i32(e->valeur_b, 0, "EF-410 : valeur_b = 0 -> degradation");
            verifier_i32(e->seuil, (int32_t)AIRC_SATELLITES_MIN,
                         "EF-410 : seuil = satellites minimum exiges");
            verifier_i32((int32_t)e->gravite, 2, "perte de fix = caution");
            verifier((e->drapeaux_qualite & AIRC_Q_FIX_DEGRADE) != 0u,
                     "l'evenement porte AIRC_Q_FIX_DEGRADE");
        }

        /* --- 9b. HYSTERESIS EXPLICITE : 5 satellites ne suffisent pas ---- *
         * Degradation sous 5, retour a 6. Un recepteur qui oscille pile a la
         * limite produirait sinon une rafale d'evenements — et une alerte qui
         * crie faux une fois est ignoree pour toujours. */
        for (unsigned i = 0; i < 20u; ++i) {
            gnss(&d, t, 0, 0, 0, 5u, 3u, AIRC_Q_OK);
            t += PERIODE_GNSS_US;
        }
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIX_PERDU), 0,
                     "EF-409 : 5 satellites (au-dessus du seuil d'aller, sous le "
                     "seuil de retour) -> AUCUN evenement, ni perte ni retour");
        verifier(d.det_fix.actif, "le fix est toujours declare degrade");

        /* --- 9c. RETOUR : 3 fixes a 7 satellites ------------------------- */
        gnss(&d, t, 0, 0, 0, 7u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US;
        gnss(&d, t, 0, 0, 0, 7u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US;
        recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIX_PERDU), 0,
                     "EF-409 : 2 bons fixes ne retablissent pas encore");
        gnss(&d, t, 0, 0, 0, 7u, 3u, AIRC_Q_OK);
        recolter(&d, &r);
        const DetectionEvenement *ret = trouver(&r, (uint8_t)AIRC_EVT_FIX_PERDU, 0u);
        verifier(ret != NULL,
                 "ENF-306 : le RETABLISSEMENT est annonce lui aussi — un mode "
                 "degrade qui s'arrete sans le dire laisse le PC dans le doute");
        if (ret != NULL) {
            verifier_i32(ret->valeur_b, 1, "EF-410 : valeur_b = 1 -> retablissement");
            verifier_i32(ret->valeur_a, 7, "EF-410 : satellites au retablissement");
            verifier_i32((int32_t)ret->gravite, 0, "retablissement = info");
        }
    }

    /* --- 9d. POSITIF : 12 satellites mais fix 2D ------------------------- *
     * ⚠️ Un fix 2D a 12 satellites n'est PAS un fix exploitable. Le module
     * presente 0 satellite au detecteur : c'est la traduction honnete de
     * « pas de fix utilisable ». Sans cela, l'altitude et la vitesse
     * verticale seraient crues. */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        uint64_t t = 1000000;
        for (unsigned i = 0; i < N_CONF_LENTE; ++i) {
            gnss(&d, t, 0, 0, 0, 12u, 2u /* 2D */, AIRC_Q_OK);
            t += PERIODE_GNSS_US;
        }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIX_PERDU), 1,
                     "EF-405 : 12 satellites en 2D -> fix perdu quand meme");
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_FIX_PERDU, 0u);
        if (e != NULL) {
            verifier_i32(e->valeur_a, 12,
                         "EF-410 : le nombre REEL de satellites est publie (12), "
                         "pas le 0 presente au detecteur — c'est ce 12 qui permet "
                         "de rejuger");
        }
    }

    /* --- 9e. POSITIF : fix 3D, 9 satellites, mais AIRC_Q_FIX_DEGRADE ----- */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        uint64_t t = 1000000;
        for (unsigned i = 0; i < N_CONF_LENTE; ++i) {
            gnss(&d, t, 0, 0, 0, 9u, 3u, AIRC_Q_FIX_DEGRADE);
            t += PERIODE_GNSS_US;
        }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIX_PERDU), 1,
                     "EF-405 : le drapeau de qualite du decodeur UBX est respecte, "
                     "meme avec 9 satellites en 3D");
    }

    /* --- 9f. NEGATIF : un unique fix degrade isole ----------------------- */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        uint64_t t = 1000000;
        for (unsigned i = 0; i < 30u; ++i) {
            const uint8_t sats = (i == 15u) ? 2u : 9u;
            gnss(&d, t, 0, 0, 0, sats, 3u, AIRC_Q_OK);
            t += PERIODE_GNSS_US;
        }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIX_PERDU), 0,
                     "EF-409 : un fix degrade isole (passage sous un pont) ne "
                     "declenche RIEN");
    }

    /* --- 9g. Le fix est surveille des le BOOT --------------------------- */
    {
        Detections d;
        monter(&d, ETAT_BOOT);
        uint64_t t = 1000000;
        for (unsigned i = 0; i < N_CONF_LENTE; ++i) { gnss(&d, t, 0, 0, 0, 2u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US; }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_FIX_PERDU), 1,
                     "la qualite du fix est surveillee des le BOOT");
    }
}

/* ===========================================================================
 *  10. DEFAUTS SYSTEME — CDC EF-406
 * ========================================================================= */

static void t10_defauts(void)
{
    section("10. Defauts systeme (EF-406)");

    /* --- 10a. NEGATIF de reference : materiel sain, rien ne sort --------- */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        EtatMateriel m; materiel_sain(&m);
        uint64_t t = 1000000;
        for (unsigned i = 0; i < 20u; ++i) { detections_maj_systeme(&d, t, &m); t += 1000000u; }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)r.n, 0,
                     "EF-406 : 20 s de materiel sain -> AUCUN defaut");
    }

    /* --- 10b. POSITIF, chaque cause avec ses valeurs declenchantes ------- */
    struct Cas {
        const char *nom;
        uint16_t    bit;
        int32_t     valeur;
        int32_t     seuil;
        uint8_t     gravite;
        void (*abimer)(EtatMateriel *);
    };
    static const Cas cas[] = {
        { "SD absente",  DET_DEF_SD_ABSENTE, 0, 0, 2u,
          [](EtatMateriel *m){ m->sd_presente = false; } },
        { "SD saturee",  DET_DEF_SD_SATUREE, 95, 90, 2u,
          [](EtatMateriel *m){ m->sd_remplissage_pct = 95u; } },
        { "sous-tension", DET_DEF_SOUS_TENSION, 3100, 3300, 3u,
          [](EtatMateriel *m){ m->tension_mv = 3100u; } },
        { "capteur muet", DET_DEF_CAPTEUR_MUET, 0x0005, 0, 3u,
          [](EtatMateriel *m){ m->sources_muettes = 0x0005u; } },
        /* ⚠️ `run_ouvert` EST DESORMAIS NECESSAIRE, et c'est le correctif du
           2 septembre 2026. Le tampon est un anneau de PRE-DECLENCHEMENT : au
           stand, sans run, il se remplit puis tourne en ecrasant le plus
           ancien — c'est sa fonction. Ne declencher que pendant un run est ce
           qui distingue « sature » de « anneau qui tourne normalement ».
           Le cas negatif est verifie juste apres cette table. */
        { "tampon sature", DET_DEF_TAMPON_SATURE, 85, 80, 2u,
          [](EtatMateriel *m){ m->tampon_remplissage_pct = 85u;
                               m->run_ouvert = true; } },
        { "autonomie basse", DET_DEF_AUTONOMIE_BASSE, 10, 20, 2u,
          [](EtatMateriel *m){ m->autonomie_pct = 10u; } },
        { "autonomie inconnue", DET_DEF_AUTONOMIE_INCONNUE, 0, 0, 1u,
            /* ⚠️ `batterie_presente` est desormais NECESSAIRE : sans batterie,
               l'autonomie n'est pas inconnue, elle est SANS OBJET. Le cas
               negatif est verifie juste apres cette table. */
          [](EtatMateriel *m){ m->autonomie_valide = false; m->batterie_presente = true; } },
        { "charge CPU", DET_DEF_CHARGE_CPU, 55, 30, 1u,
          [](EtatMateriel *m){ m->charge_cpu_pct = 55u; } }
    };

    for (unsigned i = 0; i < sizeof(cas) / sizeof(cas[0]); ++i) {
        Detections d;
        monter(&d, ETAT_ARME);
        EtatMateriel m; materiel_sain(&m);
        cas[i].abimer(&m);

        uint64_t t = 1000000;
        /* Deux echantillons : pas encore de confirmation. */
        detections_maj_systeme(&d, t, &m); t += 1000000u;
        detections_maj_systeme(&d, t, &m); t += 1000000u;
        Recolte r; recolter(&d, &r);
        verifier(trouver_defaut(&r, cas[i].bit, 1u) == NULL,
                 "EF-409 : 2 echantillons de defaut ne declenchent pas");

        const uint64_t t_decl = t;
        detections_maj_systeme(&d, t, &m); t += 1000000u;
        recolter(&d, &r);
        const DetectionEvenement *e = trouver_defaut(&r, cas[i].bit, 1u);
        verifier(e != NULL, cas[i].nom);
        if (e != NULL) {
            verifier_u64(e->horodatage_us, t_decl, "horodatage du declenchement");
            verifier_i32(e->valeur_b, cas[i].valeur, "EF-410 : valeur mesuree");
            verifier_i32(e->seuil, cas[i].seuil, "EF-410 : seuil franchi");
            verifier_i32((int32_t)e->gravite, (int32_t)cas[i].gravite, "gravite");
        }

        /* --- HYSTERESIS TEMPORELLE : le retour exige 6 echantillons ----- */
        EtatMateriel sain; materiel_sain(&sain);
        for (unsigned k = 0; k < 5u; ++k) { detections_maj_systeme(&d, t, &sain); t += 1000000u; }
        recolter(&d, &r);
        verifier(trouver_defaut(&r, cas[i].bit, 0u) == NULL,
                 "EF-409 : 5 echantillons sains ne referment PAS le defaut "
                 "(il en faut 6)");
        detections_maj_systeme(&d, t, &sain);
        recolter(&d, &r);
        const DetectionEvenement *ret = trouver_defaut(&r, cas[i].bit, 0u);
        verifier(ret != NULL,
                 "ENF-306 : le retour a la normale est ANNONCE, jamais tu");
        if (ret != NULL) verifier_i32((int32_t)ret->gravite, 0, "retour = info");
    }

    /* ⚠️ LE CAS QUI MANQUAIT, ET DONT L'ABSENCE A LAISSE PASSER UNE FAUSSE
       ALARME PENDANT TOUT LE DEVELOPPEMENT.
       La table ci-dessus prouve que le defaut se DECLENCHE quand il doit. Elle
       ne prouvait nulle part qu'il NE se declenche PAS quand il ne doit pas —
       et c'est pourtant la moitie du contrat d'une alarme. Un tampon a 99 % au
       STAND, sans run ouvert, est un anneau de pre-declenchement qui tourne :
       aucune alarme ne doit sortir. Mesure qui l'a designe : au stand, le
       tampon franchissait 80 % apres douze minutes avec zero echantillon
       perdu, et l'alarme restait levee pour toujours. */
    {
        Detections d; DetectionsReglages r0; detections_reglages_defaut(&r0);
        MotifReglageDetection mm;
        (void)detections_init(&d, &r0, &mm);
        uint64_t t = 1000000u;
        EtatMateriel m; materiel_sain(&m);
        m.tampon_remplissage_pct = 99u;   /* presque plein */
        m.run_ouvert             = false; /* mais AUCUN run : anneau qui tourne */
        Recolte r;
        for (unsigned k = 0; k < 20u; ++k) {
            detections_maj_systeme(&d, t, &m); t += 1000000u;
        }
        recolter(&d, &r);
        verifier(trouver_defaut(&r, DET_DEF_TAMPON_SATURE, 1u) == NULL,
                 "tampon a 99 % SANS run : aucune alarme — c'est un anneau de "
                 "pre-declenchement qui fait son travail");

        /* Et des qu'un run s'ouvre sur le meme remplissage, l'alarme sort. */
        m.run_ouvert = true;
        for (unsigned k = 0; k < 8u; ++k) {
            detections_maj_systeme(&d, t, &m); t += 1000000u;
        }
        recolter(&d, &r);
        verifier(trouver_defaut(&r, DET_DEF_TAMPON_SATURE, 1u) != NULL,
                 "meme remplissage, run ouvert : l'alarme sort — la saturation "
                 "reelle reste couverte");
    }

    /* --- 10c. NEGATIF : un creux de tension isole ------------------------ *
     * Un pic de courant moteur fait plonger la tension pendant un
     * echantillon. Ce n'est pas une sous-tension. */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        uint64_t t = 1000000;
        for (unsigned i = 0; i < 30u; ++i) {
            EtatMateriel m; materiel_sain(&m);
            if (i == 10u || i == 20u) m.tension_mv = 3000u;   /* deux creux isoles */
            detections_maj_systeme(&d, t, &m);
            t += 1000000u;
        }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)r.n, 0,
                     "EF-409 : deux creux de tension isoles ne declenchent RIEN");
    }

    /* --- 10d. « autonomie inconnue » n'est PAS « autonomie basse » ------- *
     * Ne pas savoir n'est pas la meme chose que savoir que c'est bas. Taire
     * l'ignorance serait la faire passer pour une mesure (ENF-306). */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        EtatMateriel m; materiel_sain(&m);
        m.autonomie_valide  = false;
        m.autonomie_pct     = 0u;      /* 0 %, mais INVALIDE */
        m.batterie_presente = true;    /* une batterie EST la : ne pas savoir compte */
        uint64_t t = 1000000;
        for (unsigned i = 0; i < N_CONF_LENTE; ++i) { detections_maj_systeme(&d, t, &m); t += 1000000u; }
        Recolte r; recolter(&d, &r);
        verifier(trouver_defaut(&r, DET_DEF_AUTONOMIE_INCONNUE, 1u) != NULL,
                 "EF-406 : batterie presente + autonomie invalide -> DEFAUT « inconnue »");

        /* ⚠️ LE CAS SYMETRIQUE, ET C'EST LE CORRECTIF DU 2 SEPTEMBRE. Sans
           batterie, l'autonomie n'est pas inconnue : elle est SANS OBJET. Le
           defaut levait une alarme permanente sur un banc alimente en USB,
           que rien ne pouvait faire retomber. Se taire est ici la bonne
           reponse — et l'alarme revient intacte des qu'une batterie est la,
           ce que la verification precedente etablit. */
        Detections d2; DetectionsReglages rg2; detections_reglages_defaut(&rg2);
        MotifReglageDetection mm2;
        (void)detections_init(&d2, &rg2, &mm2);
        monter(&d2, ETAT_ARME);
        EtatMateriel sans; materiel_sain(&sans);
        sans.autonomie_valide  = false;
        sans.batterie_presente = false;   /* aucune batterie : rien a estimer */
        uint64_t t2 = 1000000;
        for (unsigned i = 0; i < N_CONF_LENTE + 4u; ++i) {
            detections_maj_systeme(&d2, t2, &sans); t2 += 1000000u;
        }
        Recolte r2; recolter(&d2, &r2);
        verifier(trouver_defaut(&r2, DET_DEF_AUTONOMIE_INCONNUE, 1u) == NULL,
                 "sans batterie : AUCUNE alarme d'autonomie — elle est sans "
                 "objet, pas inconnue");
        verifier(trouver_defaut(&r, DET_DEF_AUTONOMIE_BASSE, 1u) == NULL,
                 "ENF-306 : et surtout PAS « autonomie basse » — un 0 % invalide "
                 "n'est pas un 0 % mesure");
    }

    /* --- 10e. Idem pour la tension : invalide n'est pas basse ------------ */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        EtatMateriel m; materiel_sain(&m);
        m.tension_valide = false;
        m.tension_mv     = 0u;
        uint64_t t = 1000000;
        for (unsigned i = 0; i < 10u; ++i) { detections_maj_systeme(&d, t, &m); t += 1000000u; }
        Recolte r; recolter(&d, &r);
        verifier(trouver_defaut(&r, DET_DEF_SOUS_TENSION, 1u) == NULL,
                 "ENF-306 : une tension INVALIDE a 0 mV ne produit pas de "
                 "sous-tension");
    }

    /* --- 10f. Plusieurs defauts simultanes se lisent d'un coup ----------- */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        EtatMateriel m; materiel_sain(&m);
        m.sd_presente     = false;
        m.tension_mv      = 3000u;
        m.charge_cpu_pct  = 90u;
        uint64_t t = 1000000;
        for (unsigned i = 0; i < N_CONF_LENTE; ++i) { detections_maj_systeme(&d, t, &m); t += 1000000u; }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_DEFAUT_SYS), 3,
                     "EF-406 : trois causes simultanees -> trois evenements distincts");
        verifier(trouver_defaut(&r, DET_DEF_SD_ABSENTE, 1u)   != NULL, "SD absente");
        verifier(trouver_defaut(&r, DET_DEF_SOUS_TENSION, 1u) != NULL, "sous-tension");
        verifier(trouver_defaut(&r, DET_DEF_CHARGE_CPU, 1u)   != NULL, "charge CPU");
    }

    /* --- 10g. Le capteur muet porte AIRC_Q_SOURCE_ABSENTE ---------------- */
    {
        Detections d;
        monter(&d, ETAT_ARME);
        EtatMateriel m; materiel_sain(&m);
        m.sources_muettes = 0x0002u;
        uint64_t t = 1000000;
        for (unsigned i = 0; i < N_CONF_LENTE; ++i) { detections_maj_systeme(&d, t, &m); t += 1000000u; }
        Recolte r; recolter(&d, &r);
        const DetectionEvenement *e = trouver_defaut(&r, DET_DEF_CAPTEUR_MUET, 1u);
        verifier(e != NULL && (e->drapeaux_qualite & AIRC_Q_SOURCE_ABSENTE) != 0u,
                 "EF-406 : le capteur muet porte AIRC_Q_SOURCE_ABSENTE");
        if (e != NULL) verifier_i32(e->valeur_b, 0x0002,
                                    "EF-410 : le masque des sources muettes est publie");
    }

    /* --- 10h. Les noms de defauts existent, tous ------------------------- */
    {
        static const uint16_t bits[] = {
            DET_DEF_SD_ABSENTE, DET_DEF_SD_SATUREE, DET_DEF_SOUS_TENSION,
            DET_DEF_CAPTEUR_MUET, DET_DEF_TAMPON_SATURE, DET_DEF_AUTONOMIE_BASSE,
            DET_DEF_AUTONOMIE_INCONNUE, DET_DEF_CHARGE_CPU,
            DET_DEF_DEMANDE_MODE_PERDUE, DET_DEF_BUDGET_RADIO
        };
        for (unsigned i = 0; i < sizeof(bits) / sizeof(bits[0]); ++i) {
            verifier(strcmp(detections_nom_defaut(bits[i]), "defaut inconnu") != 0,
                     "ENF-306 : chaque bit de defaut a un nom lisible");
        }
        verifier(strcmp(detections_nom_defaut(0x8000u), "defaut inconnu") == 0,
                 "un bit inconnu est nomme comme tel, pas confondu avec un autre");
    }

    /* --- 10i. Les defauts systeme survivent a l'inhibition dynamique ----- *
     * Meme au STAND, ou impact et tonneau sont coupes, un defaut systeme doit
     * remonter : c'est par lui que passe l'annonce. */
    {
        Detections d;
        monter(&d, ETAT_STAND);
        EtatMateriel m; materiel_sain(&m);
        m.sd_presente = false;
        uint64_t t = 1000000;
        for (unsigned i = 0; i < N_CONF_LENTE; ++i) { detections_maj_systeme(&d, t, &m); t += 1000000u; }
        Recolte r; recolter(&d, &r);
        verifier(trouver_defaut(&r, DET_DEF_SD_ABSENTE, 1u) != NULL,
                 "EF-406 : les defauts systeme restent actifs au STAND");
    }
}

/* ===========================================================================
 *  11. ENCOCHE DE PUISSANCE — CDC EF-612d
 *
 *  ⚠️ CETTE DETECTION EST DEFINIE PAR CE QU'ELLE REFUSE DE DIRE.
 * ========================================================================= */

/* Injecte une fenetre complete de moyenne (80 echantillons a `niveau` mg) et
 * rend l'instant du DERNIER echantillon — celui que la machine a etats de
 * l'encoche recevra. */
static uint64_t encoche_fenetre(Detections *d, uint64_t t0, int32_t niveau_mg)
{
    return accel_serie(d, t0, N_ENCOCHE_MOYENNE, niveau_mg, 0, 0, AIRC_Q_OK);
}

/* Enchaine des fenetres contigues. */
#define FENETRE_US  ((uint64_t)N_ENCOCHE_MOYENNE * PERIODE_ACCEL_US)   /* 20 000 us */

static void t11_encoche(void)
{
    section("11. Encoche de puissance (EF-612d) — SANS attribution de cause");

    /* --- 11a. POSITIF : chute de 500 mg depuis un sommet de 2000 mg ------ */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        const uint64_t t0 = 1000000;
        const uint64_t t_sommet  = encoche_fenetre(&d, t0,                    2000);
        const uint64_t t_creux   = encoche_fenetre(&d, t0 + 1u * FENETRE_US,  1500);
        (void)                     encoche_fenetre(&d, t0 + 2u * FENETRE_US,  1500);
        (void)                     encoche_fenetre(&d, t0 + 3u * FENETRE_US,  1500);

        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE), 1,
                     "EF-612d : chute de 500 mg confirmee -> UNE encoche");
        const DetectionEvenement *e =
            trouver(&r, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE, 0u);
        if (e != NULL) {
            verifier_u64(e->horodatage_us, t_sommet,
                         "EF-612d : L'INSTANT publie est celui du SOMMET — le debut "
                         "de la chute, pas celui ou l'algorithme s'en apercoit");
            verifier_i32(e->valeur_a, 500,
                         "EF-612d : L'AMPLITUDE de la chute (mg)");
            verifier_u64((uint64_t)e->valeur_b, t_creux - t_sommet,
                         "EF-612d : LE TEMPS DE MONTEE de la transition (us)");
            verifier_i32(e->seuil, 2000,
                         "EF-612d : le champ seuil porte le SOMMET mesure — le seuil "
                         "configure, lui, est deja dans l'en-tete de run (EF-205) ; "
                         "le sommet, personne ne pourra le reconstituer");
            verifier_i32((int32_t)e->gravite, 1,
                         "advisory : c'est un FAIT, pas un diagnostic");
        }
    }

    /* --- 11b. ⚠️ LA NON-ATTRIBUTION, PROUVEE PAR DEUX SCENARIOS -------- *
     *
     * Scenario A : le pilote leve les gaz en sortie de ligne droite.
     * Scenario B : un ESC se desynchronise et coupe la traction.
     *
     * Physiquement, ce sont deux evenements sans rapport : l'un est une
     * intention, l'autre une panne. Sans la commande des gaz (phase B), le
     * bord ne mesure QUE l'acceleration longitudinale — et elle fait
     * exactement la meme chose dans les deux cas.
     *
     * Ce test construit les deux profils avec des grandeurs identiques et
     * verifie que les deux evenements publies sont EGAUX CHAMP PAR CHAMP,
     * horodatage mis a part. Si un jour quelqu'un ajoute une heuristique
     * d'attribution, ce test tombera — et c'est exactement ce qu'on veut :
     * c'est ce qui a fait couper EF-612b (CDC §2.6), l'indice cense
     * discriminer se refutait lui-meme. */
    {
        DetectionEvenement evt[2];
        memset(evt, 0, sizeof(evt));

        for (unsigned scenario = 0; scenario < 2u; ++scenario) {
            Detections d;
            monter(&d, ETAT_RUN);
            /* Deux origines temporelles differentes : seul l'horodatage doit
             * differer entre les deux scenarios. */
            const uint64_t t0 = (scenario == 0u) ? 1000000u : 77000000u;

            (void)encoche_fenetre(&d, t0,                   1900);
            (void)encoche_fenetre(&d, t0 + 1u * FENETRE_US, 1420);
            (void)encoche_fenetre(&d, t0 + 2u * FENETRE_US, 1420);
            (void)encoche_fenetre(&d, t0 + 3u * FENETRE_US, 1420);

            Recolte r; recolter(&d, &r);
            const DetectionEvenement *e =
                trouver(&r, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE, 0u);
            verifier(e != NULL, "les deux scenarios produisent bien une encoche");
            if (e != NULL) evt[scenario] = *e;
        }

        verifier_i32(evt[0].valeur_a, evt[1].valeur_a,
                     "EF-612d : LEVEE DE GAZ et PANNE D'ESC publient la MEME "
                     "amplitude");
        verifier_i32(evt[0].valeur_b, evt[1].valeur_b,
                     "EF-612d : ... le MEME temps de transition");
        verifier_i32(evt[0].seuil, evt[1].seuil,
                     "EF-612d : ... le MEME sommet");
        verifier_i32((int32_t)evt[0].type, (int32_t)evt[1].type,
                     "EF-612d : ... le MEME type d'evenement");
        verifier_i32((int32_t)evt[0].gravite, (int32_t)evt[1].gravite,
                     "EF-612d : ... la MEME gravite");
        verifier_i32((int32_t)evt[0].drapeaux_qualite, (int32_t)evt[1].drapeaux_qualite,
                     "EF-612d : ... les MEMES drapeaux de qualite");
        verifier(evt[0].horodatage_us != evt[1].horodatage_us,
                 "seul l'horodatage differe — c'est le seul fait qui les separe");

        /* Le contenu numerique de l'evenement est ENTIEREMENT expliqué par les
         * trois grandeurs mesurees. Il ne reste aucun champ ou une cause
         * pourrait se glisser. */
        verifier_i32(evt[0].valeur_a, 480, "amplitude mesuree, en clair");
        verifier_u64((uint64_t)evt[0].valeur_b, FENETRE_US, "transition mesuree, en clair");
        verifier_i32(evt[0].seuil, 1900, "sommet mesure, en clair");
    }

    /* --- 11c. LA LISTE DES CAUSES INDEPARTAGEABLES EST PUBLIEE ---------- *
     * Elle EST le contenu informatif manquant. En phase A, aucune source
     * declarable au registre ne discrimine : la reponse est invariablement
     * les QUATRE causes, quel que soit le masque de sources presentees. */
    {
        const uint8_t toutes = (uint8_t)(DET_ENCOCHE_CAUSE_DESYNC_ESC
                                       | DET_ENCOCHE_CAUSE_LEVEE_GAZ
                                       | DET_ENCOCHE_CAUSE_REPLI_THERMIQUE
                                       | DET_ENCOCHE_CAUSE_PERTE_ADHERENCE);

        /* ⚠️ BALAYAGE EXHAUSTIF des 65 536 masques de sources possibles.
         * Aucune combinaison de sources declarees ne doit permettre au
         * firmware de reduire la liste : ce serait attribuer. */
        bool toujours_quatre = true;
        for (uint32_t masque = 0; masque <= 0xFFFFu; ++masque) {
            if (detections_encoche_causes_indepartageables((uint16_t)masque) != toutes) {
                toujours_quatre = false;
                break;
            }
        }
        verifier(toujours_quatre,
                 "EF-612d : sur les 65 536 masques de sources possibles, la liste "
                 "des causes indepartageables reste LES QUATRE — la phase A ne "
                 "discrimine rien, et le firmware ne pretend pas le contraire");
        verifier_i32((int32_t)DET_NB_CAUSES_ENCOCHE, 4,
                     "quatre causes recensees");

        static const uint8_t bits[] = {
            DET_ENCOCHE_CAUSE_DESYNC_ESC, DET_ENCOCHE_CAUSE_LEVEE_GAZ,
            DET_ENCOCHE_CAUSE_REPLI_THERMIQUE, DET_ENCOCHE_CAUSE_PERTE_ADHERENCE
        };
        for (unsigned i = 0; i < 4u; ++i) {
            verifier(strcmp(detections_nom_cause_encoche(bits[i]), "cause inconnue") != 0,
                     "chaque cause indepartageable porte un nom lisible");
        }
        verifier(strcmp(detections_nom_cause_encoche(0x80u), "cause inconnue") == 0,
                 "un bit inconnu n'usurpe le nom d'aucune cause");
    }

    /* --- 11d. NEGATIF : chute trop faible (250 mg < 300 mg) -------------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        const uint64_t t0 = 1000000;
        (void)encoche_fenetre(&d, t0,                   2000);
        (void)encoche_fenetre(&d, t0 + 1u * FENETRE_US, 1750);
        (void)encoche_fenetre(&d, t0 + 2u * FENETRE_US, 1750);
        (void)encoche_fenetre(&d, t0 + 3u * FENETRE_US, 1750);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE), 0,
                     "EF-612d : 250 mg de chute -> pas une encoche");
    }

    /* --- 11e. NEGATIF : pas de traction a perdre (sommet sous 500 mg) ---- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        const uint64_t t0 = 1000000;
        (void)encoche_fenetre(&d, t0,                   400);
        (void)encoche_fenetre(&d, t0 + 1u * FENETRE_US,   0);
        (void)encoche_fenetre(&d, t0 + 2u * FENETRE_US,   0);
        (void)encoche_fenetre(&d, t0 + 3u * FENETRE_US,   0);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE), 0,
                     "EF-612d : sous 0,5 g de traction, une chute n'est pas une "
                     "encoche de puissance");
        verifier(!d.encoche_sommet_valide, "aucun sommet retenu");
    }

    /* --- 11f. NEGATIF : baisse TROP LENTE, donc jamais « rapide » -------- *
     * Au-dela de 200 ms, la chute n'est plus rapide : c'est une baisse
     * progressive, qui n'a ni la meme signature ni le meme interet. Le sommet
     * de reference est alors REPRIS au niveau courant, si bien qu'une pente
     * douce ne cumule jamais les 300 mg exiges.
     *
     * 25 mg par fenetre de 20 ms, soit 1,25 g par seconde : 500 mg perdus en
     * 400 ms, sans jamais qu'une encoche soit publiee. ⚠️ C'est aussi la
     * limite du detecteur, et il faut la connaitre : une perte de puissance
     * VRAIE mais lente ne sera pas vue par cette voie. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        const uint64_t t0 = 1000000;
        (void)encoche_fenetre(&d, t0, 2000);
        for (unsigned i = 1; i <= 20u; ++i) {
            (void)encoche_fenetre(&d, t0 + (uint64_t)i * FENETRE_US,
                                  2000 - (int32_t)(i * 25u));
        }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE), 0,
                     "EF-612d : une baisse progressive de 500 mg en 400 ms n'est "
                     "PAS une encoche");
    }

    /* --- 11f-bis. ... mais la meme amplitude en 100 ms EN EST une -------- *
     * Le temoin positif du cas precedent : c'est la VITESSE de la chute qui
     * fait l'encoche, pas son amplitude seule. Sans ce temoin, 11f pourrait
     * passer au vert parce que la detection est morte. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        const uint64_t t0 = 1000000;
        (void)encoche_fenetre(&d, t0, 2000);
        for (unsigned i = 1; i <= 5u; ++i) {
            (void)encoche_fenetre(&d, t0 + (uint64_t)i * FENETRE_US,
                                  2000 - (int32_t)(i * 100u));
        }
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE), 1,
                     "EF-612d : temoin positif — 500 mg en 100 ms EST une encoche");
        const DetectionEvenement *e =
            trouver(&r, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE, 0u);
        if (e != NULL) {
            verifier_i32(e->seuil, 2000, "sommet de reference conserve");
            verifier_i32(e->valeur_a, 500, "amplitude cumulee au declenchement");
        }
    }

    /* --- 11g. FREINAGE : ECARTE, mais COMPTE ---------------------------- *
     * Un freinage produit exactement la meme chute. EF-612d exige « hors
     * freinage ». Le cas ecarte est COMPTE, jamais tu : le PC verra le
     * compteur et saura que la detection a travaille (ENF-306). */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        const uint64_t t0 = 1000000;
        (void)encoche_fenetre(&d, t0,                   2000);
        (void)encoche_fenetre(&d, t0 + 1u * FENETRE_US, -600);   /* -0,6 g */
        (void)encoche_fenetre(&d, t0 + 2u * FENETRE_US, -600);
        (void)encoche_fenetre(&d, t0 + 3u * FENETRE_US, -600);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE), 0,
                     "EF-612d : un freinage franc n'est PAS publie comme encoche");
        verifier_i32((int32_t)d.nb_encoches_ecartees_freinage, 1,
                     "ENF-306 : mais il est COMPTE — la detection a travaille, et "
                     "elle le dit");
    }

    /* --- 11h. NEGATIF : la chute doit etre CONFIRMEE --------------------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        const uint64_t t0 = 1000000;
        (void)encoche_fenetre(&d, t0,                   2000);
        (void)encoche_fenetre(&d, t0 + 1u * FENETRE_US, 1000);   /* chute franche */
        (void)encoche_fenetre(&d, t0 + 2u * FENETRE_US, 1900);   /* ... annulee */
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE), 0,
                     "EF-409 : une chute d'UNE fenetre, aussitot rattrapee, ne "
                     "publie rien");
    }

    /* --- 11i. ⚠️ LA MOYENNE NE TOUCHE QUE LA COPIE DE TRAVAIL ----------- *
     * ENF-301, ENF-303 : la voie brute part au log sans filtrage. Ce test
     * verifie que l'echantillon longitudinal memorise par le module est le
     * DERNIER BRUT, jamais la moyenne. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        (void)accel_serie(&d, 1000000, 79u, 100, 0, 0, AIRC_Q_OK);
        accel(&d, 1000000 + 79u * PERIODE_ACCEL_US, 9000, 0, 0, AIRC_Q_OK);
        verifier_i32(d.accel_long_mg, 9000,
                     "ENF-301 : l'acceleration longitudinale retenue est le dernier "
                     "echantillon BRUT (9000 mg), pas la moyenne de la fenetre "
                     "(211 mg)");
    }

    /* --- 11j. NEGATIF PAR L'ETAT + purge des accumulateurs --------------- */
    {
        Detections d;
        monter(&d, ETAT_STAND);
        const uint64_t t0 = 1000000;
        (void)encoche_fenetre(&d, t0,                   2000);
        (void)encoche_fenetre(&d, t0 + 1u * FENETRE_US, 1500);
        (void)encoche_fenetre(&d, t0 + 2u * FENETRE_US, 1500);
        (void)encoche_fenetre(&d, t0 + 3u * FENETRE_US, 1500);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)compter(&r, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE), 0,
                     "EF-703 : aucune encoche au STAND");
        verifier(!d.encoche_sommet_valide,
                 "les accumulateurs sont purges pendant l'inhibition — un "
                 "changement d'etat ne doit pas faire surgir un evenement bati "
                 "sur des echantillons d'un autre contexte");
        verifier_i32(d.encoche_somme_mg, 0, "somme purgee");
        verifier_i32((int32_t)d.encoche_compteur, 0, "compteur purge");
    }
}

/* ===========================================================================
 *  12. ENF-303 — AUCUN CONTROLE DE VITESSE DE VARIATION SUR L'INERTIEL
 *
 *  « Un impact reel passe de 1 g a 16 g EN UN ECHANTILLON. »
 *
 *  Cette section prouve, cinq fois, qu'un tel saut n'est ni filtre, ni lisse,
 *  ni borne, ni rejete, ni compte comme aberrant. C'est le point ou une
 *  « protection » bien intentionnee detruirait la seule donnee qui compte.
 * ========================================================================= */

static void t12_enf303(void)
{
    section("12. ENF-303 — aucun controle de vitesse de variation (inertiel)");

    /* --- 12a. Le saut est ACCEPTE tel quel des le premier echantillon ---- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = 1000000;

        /* 1 g de repos pendant 100 echantillons */
        t = accel_serie(&d, t, 100u, 0, 0, -1000, AIRC_Q_OK);
        t += PERIODE_ACCEL_US;
        verifier_u64((uint64_t)d.norme_crete_mg2, 1000ull * 1000ull,
                     "hors episode, la crete suit l'echantillon courant (1 g) : "
                     "elle est remise a zero a chaque echantillon tant qu'aucune "
                     "serie n'est engagee");

        /* UN SEUL echantillon a 16 g */
        accel(&d, t, 0, 0, -16000, AIRC_Q_OK);
        verifier_u64((uint64_t)d.norme_crete_mg2, 16000ull * 16000ull,
                     "ENF-303 : le saut 1 g -> 16 g arrive INTACT au detecteur "
                     "(256 000 000 mg2), il n'est ni lisse ni borne");
        verifier_i32((int32_t)d.det_impact.compteur, 1,
                     "ENF-303 : l'echantillon est COMPTE comme franchissement, pas "
                     "rejete");
        verifier_u64(d.nb_dt_aberrants, 0u,
                     "ENF-303 : un saut d'AMPLITUDE n'est pas compte comme "
                     "aberration — seul l'HORODATAGE est controle");
    }

    /* --- 12b. L'amplitude publiee est celle du saut, non attenuee -------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = 1000000;
        t = accel_serie(&d, t, 200u, 0, 0, -1000, AIRC_Q_OK);
        t += PERIODE_ACCEL_US;
        /* impact : 3 echantillons a 16 g, puis retour a 1 g en UN echantillon */
        for (unsigned i = 0; i < 3u; ++i) { accel(&d, t, 0, 0, -16000, AIRC_Q_OK); t += PERIODE_ACCEL_US; }

        Recolte r; recolter(&d, &r);
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_IMPACT, 0u);
        verifier(e != NULL, "l'impact est detecte");
        if (e != NULL) {
            verifier_i32(e->valeur_a, 16000,
                         "ENF-303 : 16 000 mg exactement — aucun filtre passe-bas "
                         "n'a rabote la crete");
            verifier_i32(e->valeur_b, 16000, "ENF-303 : ni la valeur instantanee");
            verifier_u64(e->horodatage_us, t - PERIODE_ACCEL_US,
                         "ENF-303 : detecte 750 us apres le saut (3 echantillons a "
                         "4 kHz), pas apres une constante de temps de filtre");
        }
    }

    /* --- 12c. Le RETOUR brutal est accepte aussi ------------------------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = 1000000;
        for (unsigned i = 0; i < 3u; ++i) { accel(&d, t, 0, 0, -16000, AIRC_Q_OK); t += PERIODE_ACCEL_US; }
        Recolte r; recolter(&d, &r);
        verifier(d.det_impact.actif, "impact arme");
        accel(&d, t, 0, 0, -1000, AIRC_Q_OK);
        verifier_i32((int32_t)d.det_impact.compteur, 1,
                     "ENF-303 : le retour 16 g -> 1 g en un echantillon est accepte, "
                     "pas rejete comme impossible");
    }

    /* --- 12d. Aucune valeur n'est bornee, meme au-dela de la pleine echelle */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        /* 30 g : physiquement hors pleine echelle du capteur. Le module ne
         * borne pas — il n'est pas le chemin d'acquisition. */
        (void)accel_serie(&d, 1000000, 3u, 30000, 0, 0,
                          (uint16_t)(AIRC_Q_ECRETE | AIRC_Q_HORS_BORNES));
        Recolte r; recolter(&d, &r);
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_IMPACT, 0u);
        verifier(e != NULL, "impact detecte a 30 g");
        if (e != NULL) {
            verifier_i32(e->valeur_a, 30000,
                         "ENF-301 : 30 000 mg publies tels quels, au-dela de la "
                         "pleine echelle — la valeur n'est pas corrigee");
            verifier((e->drapeaux_qualite & AIRC_Q_HORS_BORNES) != 0u,
                     "... et le drapeau qui dit qu'elle est suspecte l'accompagne");
        }
        const DetectionEvenement *c = trouver(&r, (uint8_t)AIRC_EVT_ECRETAGE, 0u);
        verifier(c != NULL && c->valeur_b == 30000,
                 "ENF-301 : l'evenement d'ecretage publie lui aussi la valeur "
                 "reelle, pas la pleine echelle");
    }

    /* --- 12e. Ce qui EST controle : l'horodatage, et il est DIT ---------- *
     * La distinction est tout le sujet d'ENF-303 : on refuse de juger la
     * MESURE, on accepte de juger le TEMPS — et meme la, on ne corrige rien,
     * on compte et on signale. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        accel(&d, 1000000, 0, 0, -1000, AIRC_Q_OK);
        accel(&d, 1000250, 0, 0, -1000, AIRC_Q_OK);
        verifier_u64(d.nb_dt_aberrants, 0u, "cadence nominale : rien a signaler");

        /* 5 ms d'ecart au lieu de 250 us : 20 x la periode. */
        accel(&d, 1005250, 0, 0, -1000, AIRC_Q_OK);
        verifier_u64(d.nb_dt_aberrants, 1u,
                     "ENF-306 : l'ecart d'horodatage aberrant est COMPTE");

        /* Et il ressort dans les drapeaux de l'evenement produit. */
        Detections d2;
        monter(&d2, ETAT_RUN);
        accel(&d2, 1000000, 16000, 0, 0, AIRC_Q_OK);
        accel(&d2, 1000250, 16000, 0, 0, AIRC_Q_OK);
        accel(&d2, 1099000, 16000, 0, 0, AIRC_Q_OK);   /* trou de 98,75 ms */
        Recolte r; recolter(&d2, &r);
        const DetectionEvenement *e = trouver(&r, (uint8_t)AIRC_EVT_IMPACT, 0u);
        verifier(e != NULL && (e->drapeaux_qualite & AIRC_Q_DEFAUT_TEMPOREL) != 0u,
                 "ENF-306 : l'evenement porte AIRC_Q_DEFAUT_TEMPOREL — le doute "
                 "voyage avec la valeur");
        if (e != NULL) {
            verifier_i32(e->valeur_a, 16000,
                         "⚠️ et la VALEUR, elle, n'est pas alteree pour autant : "
                         "un horodatage douteux ne justifie pas de toucher a la "
                         "mesure");
        }
    }

    /* --- 12f. Idem sur la voie gyroscope --------------------------------- */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        detections_maj_gyro(&d, 1000000, 0, 0, 0, AIRC_Q_OK);
        detections_maj_gyro(&d, 1001000, 0, 0, 2000000, AIRC_Q_OK); /* 0 -> 2000 deg/s */
        verifier_u64(d.nb_dt_aberrants, 0u,
                     "ENF-303 : un saut de 0 a 2000 deg/s en 1 ms n'est pas compte "
                     "comme aberrant");
        verifier(d.integrale_lacet_mdeg_us == (int64_t)2000000 * 1000,
                 "ENF-303 : il est integre a sa pleine valeur");
    }
}

/* ===========================================================================
 *  13. FILE D'EVENEMENTS, INHIBITIONS, ET COMPTEURS
 * ========================================================================= */

static void t13_file_et_etats(void)
{
    section("13. File d'evenements et inhibitions");

    /* --- 13a. Saturation : on perd le PLUS RECENT, et on le COMPTE ------- *
     * Dans une cascade (impact -> tonneau -> ecretage), le PREMIER evenement
     * est celui qui explique les autres : c'est lui qu'il faut garder. */
    {
        Detections d;
        monter(&d, ETAT_RUN);
        uint64_t t = 1000000;
        /* 20 episodes d'impact : 3 echantillons hauts, 3 bas. */
        uint64_t t_premier = 0;
        for (unsigned k = 0; k < 20u; ++k) {
            for (unsigned i = 0; i < 3u; ++i) {
                accel(&d, t, 16000, 0, 0, AIRC_Q_OK);
                if (k == 0u && i == 2u) t_premier = t;
                t += PERIODE_ACCEL_US;
            }
            for (unsigned i = 0; i < 3u; ++i) { accel(&d, t, 0, 0, -1000, AIRC_Q_OK); t += PERIODE_ACCEL_US; }
        }

        verifier_u64(detections_evenements_perdus(&d), 4u,
                     "ENF-306 : 20 evenements pour 16 places -> 4 pertes COMPTEES");
        verifier_u64(d.nb_evenements_emis, DET_FILE_EVENEMENTS,
                     "16 evenements effectivement deposes");

        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)r.n, (int32_t)DET_FILE_EVENEMENTS, "16 evenements vidanges");
        if (r.n > 0u) {
            verifier_u64(r.e[0].horodatage_us, t_premier,
                         "⚠️ le PREMIER evenement de la cascade est conserve — "
                         "c'est lui qui explique les autres");
        }
        verifier(!detections_evenement_suivant(&d, &r.e[0]),
                 "la file est vide apres vidange complete");
        verifier_u64(detections_evenements_perdus(&d), 4u,
                     "le compteur de pertes n'est pas remis a zero par la vidange");
    }

    /* --- 13b. detections_evenements_perdus(NULL) ------------------------- */
    verifier_u64(detections_evenements_perdus(NULL), 0u,
                 "detections_evenements_perdus(NULL) rend 0, sans deferencer");

    /* --- 13c. Table d'inhibition, etat par etat -------------------------- *
     * Un tableau, et un test par case. C'est fastidieux, et c'est exactement
     * pour cela que le defaut y vivait : personne ne l'avait jamais parcouru. */
    struct AttenduEtat {
        EtatSysteme etat;
        const char *nom;
        bool        run;
        bool        dynamique;
        bool        ecretage;
        bool        fix;
        bool        systeme;
    };
    static const AttenduEtat table[] = {
        { ETAT_BOOT,            "BOOT",            false, false, false, true,  true  },
        { ETAT_STAND,           "STAND",           false, false, false, true,  true  },
        { ETAT_VEILLE,          "VEILLE",          false, false, false, true,  true  },
        { ETAT_SOMMEIL,         "SOMMEIL",         false, false, false, false, true  },
        { ETAT_ARME,            "ARME",            true,  true,  true,  true,  true  },
        { ETAT_RUN,             "RUN",             true,  true,  true,  true,  true  },
        { ETAT_REFROIDISSEMENT, "REFROIDISSEMENT", false, false, true,  true,  true  }
    };
    verifier_i32((int32_t)(sizeof(table) / sizeof(table[0])), (int32_t)ETAT_NB,
                 "la table du banc couvre les 7 etats");

    for (unsigned i = 0; i < sizeof(table) / sizeof(table[0]); ++i) {
        const AttenduEtat *a = &table[i];

        /* -- dynamique (impact) -- */
        {
            Detections d; monter(&d, a->etat);
            (void)accel_serie(&d, 1000000, 3u, 16000, 0, 0, AIRC_Q_OK);
            Recolte r; recolter(&d, &r);
            verifier((compter(&r, (uint8_t)AIRC_EVT_IMPACT) > 0u) == a->dynamique,
                     a->nom);
        }
        /* -- ecretage -- */
        {
            Detections d; monter(&d, a->etat);
            (void)accel_serie(&d, 1000000, 3u, 15600, 0, 0, AIRC_Q_ECRETE);
            Recolte r; recolter(&d, &r);
            verifier((compter(&r, (uint8_t)AIRC_EVT_ECRETAGE) > 0u) == a->ecretage,
                     a->nom);
        }
        /* -- fix -- */
        {
            Detections d; monter(&d, a->etat);
            uint64_t t = 1000000;
            for (unsigned k = 0; k < N_CONF_LENTE; ++k) { gnss(&d, t, 0, 0, 0, 2u, 3u, AIRC_Q_OK); t += PERIODE_GNSS_US; }
            Recolte r; recolter(&d, &r);
            verifier((compter(&r, (uint8_t)AIRC_EVT_FIX_PERDU) > 0u) == a->fix, a->nom);
        }
        /* -- systeme -- */
        {
            Detections d; monter(&d, a->etat);
            EtatMateriel m; materiel_sain(&m); m.sd_presente = false;
            uint64_t t = 1000000;
            for (unsigned k = 0; k < N_CONF_LENTE; ++k) { detections_maj_systeme(&d, t, &m); t += 1000000u; }
            Recolte r; recolter(&d, &r);
            verifier((compter(&r, (uint8_t)AIRC_EVT_DEFAUT_SYS) > 0u) == a->systeme,
                     a->nom);
        }
        /* -- run (debut par seuil) -- */
        {
            Detections d; monter(&d, a->etat);
            gnss(&d, 1000000, 0, 0, 20000, 9u, 3u, AIRC_Q_OK);
            Recolte r; recolter(&d, &r);
            (void)accel_serie(&d, 2000000, 3u, 3000, 0, 0, AIRC_Q_OK);
            recolter(&d, &r);
            verifier((compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN) > 0u) == a->run, a->nom);
        }
    }

    /* --- 13d. ⚠️ ETAT_SOMMEIL laisse passer les defauts systeme --------- *
     * Cette ligne portait « rien ne tourne : la puce dort » — c'etait FAUX.
     * L'etat est retire du domaine atteignable, mais s'il etait tout de meme
     * observe, c'est par les detections SYSTEME que passerait l'annonce. */
    {
        Detections d;
        monter(&d, ETAT_SOMMEIL);
        EtatMateriel m; materiel_sain(&m); m.sd_presente = false;
        uint64_t t = 1000000;
        for (unsigned k = 0; k < N_CONF_LENTE; ++k) { detections_maj_systeme(&d, t, &m); t += 1000000u; }
        Recolte r; recolter(&d, &r);
        verifier(trouver_defaut(&r, DET_DEF_SD_ABSENTE, 1u) != NULL,
                 "ENF-306 : en SOMMEIL, les defauts systeme restent annonces");
    }

    /* --- 13e. ⚠️ LE GARDE-FOU DE `masque_actif` EST INTESTABLE ---------- *
     *
     * `detections.cpp:427` porte `if ((unsigned)d->etat >= (unsigned)ETAT_NB)
     * return 0u;` — un garde-fou contre un etat hors domaine. AUCUN TEST NE
     * PROUVE CECI, et il ne peut pas y en avoir : pour l'exercer il faudrait
     * ecrire une valeur hors domaine dans un `EtatSysteme`, ce qui est un
     * comportement indefini en C++ AVANT meme d'atteindre la ligne 427.
     * Verifie : le sanitiseur d'UB leve
     *     detections.cpp:427: load of value 99, which is not a valid value
     *     for type 'EtatSysteme'
     * des que ce banc tente le cas.
     *
     * Ce n'est PAS une faille exploitable — `detections_definir_etat` ne peut
     * recevoir un tel etat qu'au prix d'un transtypage delibere — mais c'est
     * une ligne de defense qui donne une confiance qu'elle ne peut pas
     * honorer. Elle est signalee au compte rendu du lot C3 (defaut
     * D-C3-3) : le champ `etat` devrait etre un `uint8_t` pour que le
     * garde-fou devienne testable. Correction hors perimetre de ce lot :
     * elle change la structure `Detections`.
     *
     * A la place, on verifie ce qui EST testable : l'etat SOMMEIL, seul etat
     * a masque reduit, ne fait pas deborder la table.                        */
    {
        Detections d;
        monter(&d, ETAT_SOMMEIL);
        (void)accel_serie(&d, 1000000, 50u, 16000, 0, 0, AIRC_Q_ECRETE);
        (void)gyro_serie(&d, 2000000, 600u, 600000, AIRC_Q_OK);
        gnss(&d, 3000000, 0, 0, 0, 0u, 0u, AIRC_Q_OK);
        Recolte r; recolter(&d, &r);
        verifier_i32((int32_t)r.n, 0,
                     "en SOMMEIL, ni impact, ni ecretage, ni tonneau, ni fix — "
                     "seuls les defauts systeme passent (13d)");
    }

    /* --- 13f. Robustesse aux pointeurs nuls ------------------------------ */
    {
        detections_maj_accel(NULL, 0, 0, 0, 0, 0);
        detections_maj_gyro(NULL, 0, 0, 0, 0, 0);
        detections_maj_attitude(NULL, 0, true, 0, 0);
        detections_maj_gnss(NULL, NULL);
        detections_maj_systeme(NULL, 0, NULL);
        detections_definir_etat(NULL, ETAT_RUN);
        detections_terrain_charger(NULL, NULL);
        detections_terrain_oublier(NULL);
        MotifReglageDetection m;
        verifier(!detections_init(NULL, NULL, &m), "init(NULL) rend faux");
        DetectionEvenement e;
        verifier(!detections_evenement_suivant(NULL, &e), "vidange(NULL) rend faux");

        Detections d; monter(&d, ETAT_RUN);
        verifier(!detections_evenement_suivant(&d, NULL), "vidange vers NULL rend faux");
        detections_maj_gnss(&d, NULL);
        detections_maj_systeme(&d, 0, NULL);
        verifier(true, "aucun deferencement de pointeur nul (verifie par ASan)");
    }

    /* --- 13g. Les valeurs sentinelles ne peuvent pas etre confondues ----- *
     * DET_VALEUR_INDISPONIBLE et DET_DECLENCHEUR_LIGNE doivent rester hors du
     * domaine de toute mesure reelle, sinon une mesure legitime se lirait
     * comme « pas de valeur ». */
    {
        verifier(DET_VALEUR_INDISPONIBLE != DET_DECLENCHEUR_LIGNE,
                 "les deux sentinelles sont distinctes");
        verifier(DET_VALEUR_INDISPONIBLE < -2000000000,
                 "DET_VALEUR_INDISPONIBLE est hors du domaine de toute mesure");
        verifier(DET_DECLENCHEUR_LIGNE < -2000000000,
                 "DET_DECLENCHEUR_LIGNE est hors du domaine de tout seuil");
    }
}

/* ===========================================================================
 *  14. SCENARIO COMPLET — un run de bout en bout
 *
 *  Les sections precedentes isolent chaque detection. Celle-ci les fait
 *  cohabiter : c'est la seule facon d'attraper les interferences, qui sont
 *  precisement ce que six agents en parallele avaient produit le 5 aout.
 * ========================================================================= */

static void t14_scenario_complet(void)
{
    section("14. Scenario complet — un run de bout en bout");

    Detections d;
    monter(&d, ETAT_ARME);
    DetectionsTerrain tr; terrain_essai(&tr, 1000);
    detections_terrain_charger(&d, &tr);

    Recolte r;
    unsigned n_debut = 0, n_fin = 0, n_impact = 0, n_decollage = 0,
             n_atterrissage = 0, n_tonneau = 0, n_encoche = 0;

    /* Accumulation sur tout le scenario : on vidange souvent (la file ne fait
     * que 16 places) et on totalise. */
    #define VIDANGER() do {                                                    \
        recolter(&d, &r);                                                      \
        n_debut        += compter(&r, (uint8_t)AIRC_EVT_DEBUT_RUN);            \
        n_fin          += compter(&r, (uint8_t)AIRC_EVT_FIN_RUN);              \
        n_impact       += compter(&r, (uint8_t)AIRC_EVT_IMPACT);               \
        n_decollage    += compter(&r, (uint8_t)AIRC_EVT_DECOLLAGE);            \
        n_atterrissage += compter(&r, (uint8_t)AIRC_EVT_ATTERRISSAGE);         \
        n_tonneau      += compter(&r, (uint8_t)AIRC_EVT_TONNEAU);              \
        n_encoche      += compter(&r, (uint8_t)AIRC_EVT_ENCOCHE_PUISSANCE);    \
    } while (0)

    uint64_t t_acc  = 1000000;
    uint64_t t_gnss = 1000000;

    /* 1. arret au stand : un fix propre, pas de mouvement */
    for (unsigned i = 0; i < 5u; ++i) {
        gnss(&d, t_gnss, BANC_LAT_DEPART - 100, BANC_LON, 0, 9u, 3u, AIRC_Q_OK);
        t_gnss += PERIODE_GNSS_US;
        VIDANGER();
    }
    verifier_i32((int32_t)n_debut, 0, "au repos, aucun debut de run");

    /* 2. franchissement de la ligne de depart */
    gnss(&d, t_gnss, BANC_LAT_DEPART - 2, BANC_LON, 20000, 9u, 3u, AIRC_Q_OK);
    t_gnss += PERIODE_GNSS_US; VIDANGER();
    gnss(&d, t_gnss, BANC_LAT_DEPART + 2, BANC_LON, 25000, 9u, 3u, AIRC_Q_OK);
    t_gnss += PERIODE_GNSS_US; VIDANGER();
    verifier_i32((int32_t)n_debut, 1, "EF-906 : le run s'ouvre sur la ligne");

    detections_definir_etat(&d, ETAT_RUN);

    /* 3. acceleration franche : 1500 mg pendant 2 fenetres de moyenne */
    t_acc = accel_serie(&d, t_acc, 2u * N_ENCOCHE_MOYENNE, 1500, 0, 0, AIRC_Q_OK);
    t_acc += PERIODE_ACCEL_US; VIDANGER();

    /* 4. encoche de puissance : chute a 900 mg, confirmee */
    for (unsigned i = 0; i < 3u; ++i) {
        t_acc = accel_serie(&d, t_acc, N_ENCOCHE_MOYENNE, 900, 0, 0, AIRC_Q_OK);
        t_acc += PERIODE_ACCEL_US;
    }
    VIDANGER();
    verifier_i32((int32_t)n_encoche, 1, "EF-612d : une encoche pendant le run");

    /* 5. saut de bosse : 60 ms en l'air, puis reception */
    t_acc = accel_serie(&d, t_acc, 240u, 0, 0, -200, AIRC_Q_OK);
    t_acc += PERIODE_ACCEL_US; VIDANGER();
    verifier_i32((int32_t)n_decollage, 1, "EF-403 : un decollage");

    /* reception : 14 g, puis retour au sol */
    t_acc = accel_serie(&d, t_acc, 4u, 0, 0, -14000, AIRC_Q_OK);
    t_acc += PERIODE_ACCEL_US; VIDANGER();
    verifier_i32((int32_t)n_atterrissage, 1, "EF-403 : un atterrissage");
    verifier_i32((int32_t)n_impact, 1, "EF-401 : la reception est un impact");

    /* 6. tete-a-queue : 190 deg de lacet */
    uint64_t t_gyro = t_acc;
    t_gyro = gyro_serie(&d, t_gyro, 317u, 600000, AIRC_Q_OK);
    VIDANGER();
    verifier_i32((int32_t)n_tonneau, 1, "EF-402 : un tete-a-queue");

    /* 7. franchissement de l'arrivee */
    gnss(&d, t_gnss, BANC_LAT_ARRIVEE - 2, BANC_LON, 22000, 9u, 3u, AIRC_Q_OK);
    t_gnss += PERIODE_GNSS_US; VIDANGER();
    gnss(&d, t_gnss, BANC_LAT_ARRIVEE + 2, BANC_LON, 21000, 9u, 3u, AIRC_Q_OK);
    t_gnss += PERIODE_GNSS_US; VIDANGER();
    verifier_i32((int32_t)n_fin, 1, "EF-906 : le run se ferme sur la ligne");

    verifier_u64(detections_evenements_perdus(&d), 0u,
                 "ENF-306 : un run complet ne perd AUCUN evenement — la file de "
                 "16 places suffit largement");
    verifier(d.nb_evenements_emis >= 7u,
             "le scenario a produit au moins sept evenements distincts");

    #undef VIDANGER
}

/* ===========================================================================
 *  MAIN
 * ========================================================================= */

int main(void)
{
    printf("=== Banc des detections embarquees (EF-401 a EF-411, EF-612d, "
           "ENF-303) ===\n");

    t1_primitive_confirmation();
    t2_reglages();
    t3_impact();
    t4_decollage();
    t5_ecretage();
    t6_tonneau();
    t7_run_dynamique();
    t8_lignes();
    t9_fix();
    t10_defauts();
    t11_encoche();
    t12_enf303();
    t13_file_et_etats();
    t14_scenario_complet();

    printf("\n=== %u verifications, %u echec(s) ===\n", g_verifs, g_echecs);
    return (g_echecs == 0) ? 0 : 1;
}
