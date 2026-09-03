/* ===========================================================================
 *  AI_RC — lecture du profil vehicule et du terrain
 *  Voir config.h pour le contrat, la definition exacte du CRC32 et la
 *  justification des choix.
 *
 *  Discipline appliquee ici :
 *    - aucune allocation, aucun `printf`, aucun flottant ;
 *    - un seul passage sur le flux, tampon de ligne de taille fixe ;
 *    - toutes les tables sont `static const` : elles vivent en flash ;
 *    - toute anomalie est COMPTEE et NOMMEE, jamais absorbee.
 *
 *  Cout de pile de `config_lire_*` : la structure `Lecteur` (~250 octets) plus
 *  le tampon de travail (~161 octets), soit ~430 octets de trame. Mesure a
 *  refaire avec -fstack-usage a l'integration (CDC ENF-105).
 *
 *  ⚠️ Inclusion relative de `commun/` : `platformio.ini` compile bien les
 *     sources de `firmware/commun/` (build_src_filter) mais la cle
 *     `build_flags_extra_include` qui devait ajouter `-I../../commun` n'est
 *     pas une cle PlatformIO reconnue. Le chemin relatif ci-dessous compile
 *     dans tous les cas, avec ou sans l'option d'inclusion.
 *  ========================================================================= */

#include "config.h"

#include "../../commun/airc_crc.h"
#include "../../commun/airc_plausibilite.h"

#include <string.h>

/* ===========================================================================
 *  1. Description du format
 * ========================================================================= */

typedef enum {
    VAL_ENTIER = 0,   /* entier decimal signe, borne [min, max]              */
    VAL_ENUM,         /* un des libelles de la liste, code par son index     */
    VAL_TEXTE,        /* copie telle quelle, tronquage REFUSE                */
    VAL_CRC32         /* cas particulier : va dans le rapport, pas dans la
                         configuration, et sa ligne est EXCLUE du CRC        */
} TypeValeur;

typedef struct {
    uint8_t            section;    /* index dans la table des sections       */
    const char        *cle;
    uint8_t            type;       /* TypeValeur                             */
    uint16_t           offset;     /* position du champ dans la structure    */
    uint16_t           taille;     /* VAL_TEXTE : taille du tableau          */
    int32_t            min;
    int32_t            max;
    const char *const *libelles;   /* VAL_ENUM : liste terminee par NULL     */
} DescCle;

typedef struct {
    const char *const *sections;   /* liste terminee par NULL                */
    const DescCle     *cles;
    uint8_t            nb_cles;
} SchemaConfig;

/* --- Libelles enumeres — l'ordre EST le codage journalise ---------------- */
/* Ordre = codage de AircEnteteRun.profil_vehicule (airc_trames.h) : ne pas
 * reordonner, au meme titre que k_modes_log/k_modes_radio ci-dessous. */
static const char *const k_profils_vehicule[] = { "A", "B", NULL };
static const char *const k_modes_log[]     = { "rafale", "continu", NULL };
static const char *const k_modes_radio[]   = { "classique", "max", "balise", NULL };
static const char *const k_types_terrain[] = { "ligne_droite", "circuit", NULL };
static const char *const k_sens_rotation[] = { "horaire", "antihoraire", NULL };

/* ---------------------------------------------------------------------------
 *  Profil vehicule
 * ------------------------------------------------------------------------- */
enum {
    SV_IDENTITE = 0, SV_VEHICULE, SV_ACQUISITION, SV_LOG,
    SV_RADIO, SV_DETECTIONS, SV_ENERGIE, SV_INCERTITUDES, SV_INTEGRITE
};

static const char *const k_sections_vehicule[] = {
    "identite", "vehicule", "acquisition", "log",
    "radio", "detections", "energie", "incertitudes", "integrite", NULL
};

#define OFFV(champ)  ((uint16_t)offsetof(ConfigVehicule, champ))

/* ⚠️ Les bornes sont des IMPOSSIBILITES ou des LIMITES MATERIELLES, jamais des
 *    seuils « habituels » (CDC ENF-302). Une borne serree sur une valeur
 *    legitime rejetterait la configuration d'un futur vehicule ; une borne
 *    absente laisserait passer une faute de frappe d'un facteur 1000. */
static const DescCle k_cles_vehicule[] = {
/*  section         cle                     type        offset                        taille  min          max        libelles */
{ SV_IDENTITE,    "nom",                 VAL_TEXTE,  OFFV(nom),                 CONFIG_NOM_MAX, 0,          0,         NULL },
{ SV_IDENTITE,    "version",             VAL_ENTIER, OFFV(version),                          0, 1,          1000,      NULL },
/* profil : absent => CONFIG_PROFIL_A_SPEEDRUN (0), voir config_defauts_vehicule.
   C'est ce qui manquait pour qu'AircEnteteRun.profil_vehicule (airc_trames.h)
   puisse jamais valoir autre chose que 0 sur la carte. */
{ SV_IDENTITE,    "profil",              VAL_ENUM,   OFFV(profil),                           0, 0,          0,         k_profils_vehicule },

/* masse_g : 0 = A_MESURER (refus d'armer). Borne haute a 1 t — au-dela ce
   n'est plus un modele reduit, et c'est la signature d'une saisie en
   milligrammes ou d'un zero de trop. */
{ SV_VEHICULE,    "masse_g",             VAL_ENTIER, OFFV(masse_g),                          0, 0,          1000000,   NULL },
/* diametre_pneu_um : borne haute 2 m, meme raisonnement. */
{ SV_VEHICULE,    "diametre_pneu_um",    VAL_ENTIER, OFFV(diametre_pneu_um),                 0, 0,          2000000,   NULL },
/* rapport_final_x1000 : 2000 a 3000 attendu (CDC §1.1). Borne large : le
   rapport devient mesurable par le systeme lui-meme (materiel.md §3.2). */
{ SV_VEHICULE,    "rapport_final_x1000", VAL_ENTIER, OFFV(rapport_final_x1000),              0, 0,          100000,    NULL },
{ SV_VEHICULE,    "nb_moteurs",          VAL_ENTIER, OFFV(nb_moteurs),                       0, 1,          8,         NULL },
/* poles_moteur : nombre de POLES, pas de paires. 4 poles = 2 paires =>
   f_elec = 2 x f_meca (CDC §8.1, point M6 ferme). */
{ SV_VEHICULE,    "poles_moteur",        VAL_ENTIER, OFFV(poles_moteur),                     0, 2,          64,        NULL },
{ SV_VEHICULE,    "kv_moteur",           VAL_ENTIER, OFFV(kv_moteur),                        0, 1,          20000,     NULL },
{ SV_VEHICULE,    "cellules_pack",       VAL_ENTIER, OFFV(cellules_pack),                    0, 1,          24,        NULL },

/* Cadences : bornes hautes = ce que la chaine d'acquisition peut porter sans
   sortir du budget de decoupage.md §4.1. Le respect des MINIMA du CDC est
   verifie separement, pour produire le motif « sous exigence CDC » plutot
   qu'un vague « valeur hors bornes ». */
{ SV_ACQUISITION, "cadence_accel_hz",    VAL_ENTIER, OFFV(cadence_accel_hz),                 0, 1,          20000,     NULL },
{ SV_ACQUISITION, "cadence_gyro_hz",     VAL_ENTIER, OFFV(cadence_gyro_hz),                  0, 1,          8000,      NULL },
{ SV_ACQUISITION, "cadence_magneto_hz",  VAL_ENTIER, OFFV(cadence_magneto_hz),               0, 1,          1000,      NULL },
{ SV_ACQUISITION, "cadence_gnss_hz",     VAL_ENTIER, OFFV(cadence_gnss_hz),                  0, 1,          40,        NULL },
{ SV_ACQUISITION, "cadence_baro_hz",     VAL_ENTIER, OFFV(cadence_baro_hz),                  0, 1,          200,       NULL },

{ SV_LOG,         "mode",                VAL_ENUM,   OFFV(mode_log),                         0, 0,          0,         k_modes_log },
/* pre_declenchement_s : 60 s a 4 kHz depassent le budget PSRAM du mode
   RAFALE (CDC §4.3 : 330 ko pour un run de 10 s). */
{ SV_LOG,         "pre_declenchement_s", VAL_ENTIER, OFFV(pre_declenchement_s),              0, 0,          60,        NULL },
{ SV_LOG,         "spectre_brut",        VAL_ENTIER, OFFV(spectre_brut),                     0, 0,          1,         NULL },

/* bande_khz : bornes = domaine du SX1262 (150-960 MHz), une limite
   MATERIELLE et non un choix (materiel-verifie.md §4). */
{ SV_RADIO,       "bande_khz",           VAL_ENTIER, OFFV(bande_khz),                        0, 150000,     960000,    NULL },
{ SV_RADIO,       "mode_defaut",         VAL_ENUM,   OFFV(mode_radio),                       0, 0,          0,         k_modes_radio },
{ SV_RADIO,       "puissance_adaptative",VAL_ENTIER, OFFV(puissance_adaptative),             0, 0,          1,         NULL },

/* ⚠️ seuil_impact_mg : borne haute = seuil d'ecretage de l'accelerometre
   (AIRC_ACCEL_ECRETAGE = 15 500 mg). Un seuil au-dela de la pleine echelle ne
   se declencherait JAMAIS — la detection d'impact serait morte en silence. */
{ SV_DETECTIONS,  "seuil_impact_mg",     VAL_ENTIER, OFFV(seuil_impact_mg),                  0, 1,          AIRC_ACCEL_ECRETAGE, NULL },
{ SV_DETECTIONS,  "seuil_decollage_ms",  VAL_ENTIER, OFFV(seuil_decollage_ms),               0, 1,          5000,      NULL },
/* Meme raisonnement : au-dela de 2000 deg/s le gyroscope ecrete. */
{ SV_DETECTIONS,  "seuil_lacet_mdegs",   VAL_ENTIER, OFFV(seuil_lacet_mdegs),                0, 1,          AIRC_GYRO_ECRETAGE,  NULL },
/* confirmations : 0 signifierait « aucune confirmation », ce que EF-409
   interdit — une detection sur un seul echantillon est une fausse alerte en
   puissance, et une alerte qui crie faux une fois est ignoree pour toujours. */
{ SV_DETECTIONS,  "confirmations",       VAL_ENTIER, OFFV(confirmations),                    0, 1,          255,       NULL },

{ SV_ENERGIE,     "veille_apres_s",      VAL_ENTIER, OFFV(veille_apres_s),                   0, 1,          86400,     NULL },
{ SV_ENERGIE,     "sommeil_apres_s",     VAL_ENTIER, OFFV(sommeil_apres_s),                  0, 1,          86400,     NULL },
{ SV_ENERGIE,     "oled_au_stand",       VAL_ENTIER, OFFV(oled_au_stand),                    0, 0,          1,         NULL },
{ SV_ENERGIE,     "seuil_autonomie_pct", VAL_ENTIER, OFFV(seuil_autonomie_pct),              0, 0,          100,       NULL },

/* [incertitudes] — voir config.h. Toutes trois OPTIONNELLES : absentes, elles
   valent 0 (mesuree). Borne haute a 1000 pour mille (100 %) : au-dela,
   l'« estimation » ne dit plus rien d'exploitable sur la grandeur — c'est
   l'equivalent d'une valeur non mesuree, qui a deja son propre codage (0 sur
   la grandeur elle-meme, refus d'armer). Une valeur au-dela de 1000 est donc
   presque toujours une faute de frappe (un pourcentage ecrit a la place d'un
   pour-mille), et C10 la signale comme telle plutot que de la laisser passer. */
{ SV_INCERTITUDES,"masse_g_pmille",             VAL_ENTIER, OFFV(incert_masse_g_pmille),             0, 0, 1000, NULL },
{ SV_INCERTITUDES,"diametre_pneu_um_pmille",    VAL_ENTIER, OFFV(incert_diametre_pneu_um_pmille),    0, 0, 1000, NULL },
{ SV_INCERTITUDES,"rapport_final_x1000_pmille", VAL_ENTIER, OFFV(incert_rapport_final_x1000_pmille), 0, 0, 1000, NULL },

{ SV_INTEGRITE,   "crc32",               VAL_CRC32,  0,                                      0, 0,          0,         NULL },
};

static const SchemaConfig k_schema_vehicule = {
    k_sections_vehicule, k_cles_vehicule,
    (uint8_t)(sizeof k_cles_vehicule / sizeof k_cles_vehicule[0])
};

/* ---------------------------------------------------------------------------
 *  Terrain
 * ------------------------------------------------------------------------- */
enum {
    ST_IDENTITE = 0, ST_LIGNE_DEPART, ST_LIGNE_ARRIVEE,
    ST_COULOIR, ST_CIRCUIT, ST_INTEGRITE
};

static const char *const k_sections_terrain[] = {
    "identite", "ligne_depart", "ligne_arrivee",
    "couloir", "circuit", "integrite", NULL
};

#define OFFT(champ)  ((uint16_t)offsetof(ConfigTerrain, champ))

/* Bornes geographiques : ce sont des impossibilites, pas des preferences.
 * 1 udeg de latitude ~ 11 cm. */
#define LAT_MIN   (-90000000)
#define LAT_MAX   ( 90000000)
#define LON_MIN   (-180000000)
#define LON_MAX   ( 180000000)

static const DescCle k_cles_terrain[] = {
{ ST_IDENTITE,      "nom",             VAL_TEXTE,  OFFT(nom),                    CONFIG_NOM_MAX, 0,       0,       NULL },
{ ST_IDENTITE,      "type",            VAL_ENUM,   OFFT(type),                                0, 0,       0,       k_types_terrain },
{ ST_IDENTITE,      "version",         VAL_ENTIER, OFFT(version),                             0, 1,       1000,    NULL },

{ ST_LIGNE_DEPART,  "latitude_udeg",   VAL_ENTIER, OFFT(depart_latitude_udeg),                0, LAT_MIN, LAT_MAX, NULL },
{ ST_LIGNE_DEPART,  "longitude_udeg",  VAL_ENTIER, OFFT(depart_longitude_udeg),               0, LON_MIN, LON_MAX, NULL },
{ ST_LIGNE_DEPART,  "cap_mdeg",        VAL_ENTIER, OFFT(depart_cap_mdeg),                     0, 0,       359999,  NULL },
{ ST_LIGNE_DEPART,  "largeur_cm",      VAL_ENTIER, OFFT(depart_largeur_cm),                   0, 100,     100000,  NULL },

{ ST_LIGNE_ARRIVEE, "latitude_udeg",   VAL_ENTIER, OFFT(arrivee_latitude_udeg),               0, LAT_MIN, LAT_MAX, NULL },
{ ST_LIGNE_ARRIVEE, "longitude_udeg",  VAL_ENTIER, OFFT(arrivee_longitude_udeg),              0, LON_MIN, LON_MAX, NULL },
{ ST_LIGNE_ARRIVEE, "cap_mdeg",        VAL_ENTIER, OFFT(arrivee_cap_mdeg),                    0, 0,       359999,  NULL },
{ ST_LIGNE_ARRIVEE, "largeur_cm",      VAL_ENTIER, OFFT(arrivee_largeur_cm),                  0, 100,     100000,  NULL },

/* ⚠️ demi_largeur_cm : borne basse a 3 m, soit DEUX FOIS l'incertitude GNSS
   (~1,5 m, CDC §2.9.3). Un couloir plus etroit que l'incertitude leve une
   alerte de sortie a tort — et une alerte qui crie faux une fois est ignoree
   pour toujours (robustesse.md §5.2). */
{ ST_COULOIR,       "demi_largeur_cm", VAL_ENTIER, OFFT(couloir_demi_largeur_cm),             0, 300,     1000000, NULL },
{ ST_COULOIR,       "alerte_sortie",   VAL_ENTIER, OFFT(couloir_alerte_sortie),               0, 0,       1,       NULL },

{ ST_CIRCUIT,       "sens_rotation",   VAL_ENUM,   OFFT(sens_rotation),                       0, 0,       0,       k_sens_rotation },
{ ST_CIRCUIT,       "nb_secteurs",     VAL_ENTIER, OFFT(nb_secteurs),                         0, 0,       64,      NULL },
/* Les bornes de secteurs et la trajectoire de reference vivent dans des
   fichiers CSV separes — c'est ce qui permet de garder un format sans
   tableau (config/terrain-GABARIT.cfg). */
{ ST_CIRCUIT,       "secteurs",        VAL_TEXTE,  OFFT(fichier_secteurs),   CONFIG_FICHIER_MAX, 0,       0,       NULL },
{ ST_CIRCUIT,       "reference",       VAL_TEXTE,  OFFT(fichier_reference),  CONFIG_FICHIER_MAX, 0,       0,       NULL },

{ ST_INTEGRITE,     "crc32",           VAL_CRC32,  0,                                         0, 0,       0,       NULL },
};

static const SchemaConfig k_schema_terrain = {
    k_sections_terrain, k_cles_terrain,
    (uint8_t)(sizeof k_cles_terrain / sizeof k_cles_terrain[0])
};

/* Le suivi des cles deja vues tient dans un masque de 64 bits : il n'y a donc
   pas d'allocation, mais il y a une limite, et elle doit casser le BUILD si
   elle est franchie — pas le run. */
static_assert(sizeof k_cles_vehicule / sizeof k_cles_vehicule[0] <= 64,
              "trop de cles vehicule pour le masque de 64 bits");
static_assert(sizeof k_cles_terrain / sizeof k_cles_terrain[0] <= 64,
              "trop de cles terrain pour le masque de 64 bits");

/* ===========================================================================
 *  2. Lecteur de lignes, avec calcul du CRC en un seul passage
 * ========================================================================= */

typedef struct {
    ConfigLireFn lire;
    void        *contexte;

    uint8_t      tampon[64];
    uint32_t     remplissage;
    uint32_t     position;
    bool         fin;
    bool         erreur;

    char         ligne[CONFIG_LIGNE_MAX + 1u];
    uint32_t     longueur;
    bool         trop_longue;
    uint8_t      terminateur[2];
    uint8_t      nb_terminateur;
    bool         prefixe_integre;   /* contenu deja verse dans le CRC */

    uint32_t     crc;               /* registre courant, AVANT finalisation */
} Lecteur;

static void lecteur_init(Lecteur *l, ConfigLireFn lire, void *contexte)
{
    memset(l, 0, sizeof *l);
    l->lire     = lire;
    l->contexte = contexte;
    /* Meme initialisation que airc_crc32() : registre a 1, XOR final a la
       fermeture. C'est ce qui permet de calculer en incremental exactement le
       meme CRC que l'outil PC en un seul appel. */
    l->crc      = 0xFFFFFFFFu;
}

static bool lecteur_octet(Lecteur *l, uint8_t *octet)
{
    if (l->position >= l->remplissage) {
        if (l->fin || l->erreur) { return false; }

        int32_t n = l->lire(l->contexte, l->tampon, (uint32_t)sizeof l->tampon);
        if (n < 0) { l->erreur = true; return false; }
        if (n == 0) { l->fin = true;   return false; }
        if ((uint32_t)n > (uint32_t)sizeof l->tampon) {
            /* Source incoherente : elle annonce plus qu'elle ne peut ecrire.
               On ne fait confiance a rien de ce qui vient de l'exterieur. */
            l->erreur = true;
            return false;
        }
        l->remplissage = (uint32_t)n;
        l->position    = 0;
    }

    *octet = l->tampon[l->position];
    l->position++;
    return true;
}

/* Lit la ligne suivante. Rend false quand le flux est epuise.
 * `ligne` recoit le contenu SANS terminateur, termine par 0.
 * Une ligne trop longue n'est pas tronquee en silence : `trop_longue` est
 * vrai, et ses octets excedentaires sont quand meme verses dans le CRC. */
static bool lecteur_ligne(Lecteur *l)
{
    uint8_t o;
    bool    quelque_chose = false;

    l->longueur        = 0;
    l->trop_longue     = false;
    l->nb_terminateur  = 0;
    l->prefixe_integre = false;

    while (lecteur_octet(l, &o)) {
        quelque_chose = true;

        if (o == (uint8_t)'\n') {
            l->terminateur[0]  = o;
            l->nb_terminateur  = 1;
            break;
        }

        if (l->longueur < CONFIG_LIGNE_MAX) {
            l->ligne[l->longueur] = (char)o;
            l->longueur++;
        } else {
            /* Debordement : on verse d'abord le prefixe retenu, puis les
               octets suivants au fil de l'eau — le CRC porte sur le FICHIER
               reel, pas sur ce qu'on a pu memoriser. */
            if (!l->prefixe_integre) {
                l->crc = airc_crc32_maj(l->crc, (const uint8_t *)l->ligne, l->longueur);
                l->prefixe_integre = true;
            }
            l->crc = airc_crc32_maj(l->crc, &o, 1u);
            l->trop_longue = true;
        }
    }

    if (!quelque_chose) { return false; }

    /* Fin de ligne Windows : le CR appartient au terminateur, pas au contenu.
       Sur une ligne debordee le CR eventuel est deja parti dans le CRC par le
       chemin ci-dessus : on ne retouche rien. */
    if (!l->trop_longue && l->nb_terminateur == 1u &&
        l->longueur > 0u && l->ligne[l->longueur - 1u] == '\r') {
        l->longueur--;
        l->terminateur[1] = l->terminateur[0];
        l->terminateur[0] = '\r';
        l->nb_terminateur = 2u;
    }

    l->ligne[l->longueur] = '\0';
    return true;
}

/* Cloture la ligne courante cote CRC. `inclure` est faux pour la SEULE ligne
 * qui porte la cle crc32 — on ne peut evidemment pas faire entrer le CRC dans
 * son propre calcul. */
static void lecteur_finir_ligne(Lecteur *l, bool inclure)
{
    if (!inclure) { return; }

    if (!l->prefixe_integre) {
        l->crc = airc_crc32_maj(l->crc, (const uint8_t *)l->ligne, l->longueur);
    }
    l->crc = airc_crc32_maj(l->crc, l->terminateur, l->nb_terminateur);
}

static uint32_t lecteur_crc_final(const Lecteur *l)
{
    return l->crc ^ 0xFFFFFFFFu;
}

/* ===========================================================================
 *  3. Analyse d'une ligne
 * ========================================================================= */

static bool est_blanc(char c)
{
    return c == ' ' || c == '\t' || c == '\r' || c == '\v' || c == '\f';
}

/* Coupe la ligne au premier '#'.
 * ⚠️ Consequence assumee du format pauvre : un '#' ne peut pas apparaitre
 *    dans une valeur, meme textuelle. Aucun nom de profil ni de fichier n'en
 *    contient, et le format a ete choisi pauvre exactement pour ca. */
static void couper_commentaire(char *s)
{
    for (uint32_t i = 0u; s[i] != '\0'; ++i) {
        if (s[i] == '#') { s[i] = '\0'; return; }
    }
}

/* Rogne les blancs de tete et de queue. Rend le debut du texte utile. */
static char *rogner(char *s)
{
    uint32_t debut = 0u;
    while (s[debut] != '\0' && est_blanc(s[debut])) { debut++; }

    uint32_t fin = (uint32_t)strlen(&s[debut]);
    while (fin > 0u && est_blanc(s[debut + fin - 1u])) { fin--; }
    s[debut + fin] = '\0';

    return &s[debut];
}

static bool analyser_entier(const char *txt, int32_t min, int32_t max, int32_t *sortie)
{
    if (txt == NULL || txt[0] == '\0') { return false; }

    uint32_t i       = 0u;
    bool     negatif = false;

    if (txt[0] == '-' || txt[0] == '+') {
        negatif = (txt[0] == '-');
        i = 1u;
    }
    if (txt[i] == '\0') { return false; }

    int64_t v = 0;
    for (; txt[i] != '\0'; ++i) {
        if (txt[i] < '0' || txt[i] > '9') { return false; }
        v = (v * 10) + (int64_t)(txt[i] - '0');
        /* Garde-fou de debordement : au-dela on sait deja que la valeur sort
           de toutes les bornes possibles d'un int32. */
        if (v > 5000000000LL) { return false; }
    }
    if (negatif) { v = -v; }

    if (v < (int64_t)min || v > (int64_t)max) { return false; }

    *sortie = (int32_t)v;
    return true;
}

/* CRC declare : accepte le decimal et l'hexadecimal prefixe 0x, parce que les
 * deux se rencontrent selon l'outil qui a ecrit le fichier. */
static bool analyser_u32(const char *txt, uint32_t *sortie)
{
    if (txt == NULL || txt[0] == '\0') { return false; }

    uint32_t i    = 0u;
    uint32_t base = 10u;

    if (txt[0] == '0' && (txt[1] == 'x' || txt[1] == 'X')) {
        base = 16u;
        i    = 2u;
        if (txt[i] == '\0') { return false; }
    }

    uint64_t v = 0u;
    for (; txt[i] != '\0'; ++i) {
        uint32_t chiffre;
        char     c = txt[i];

        if (c >= '0' && c <= '9')      { chiffre = (uint32_t)(c - '0'); }
        else if (base == 16u && c >= 'a' && c <= 'f') { chiffre = (uint32_t)(c - 'a') + 10u; }
        else if (base == 16u && c >= 'A' && c <= 'F') { chiffre = (uint32_t)(c - 'A') + 10u; }
        else { return false; }

        v = (v * base) + chiffre;
        if (v > 0xFFFFFFFFu) { return false; }
    }

    *sortie = (uint32_t)v;
    return true;
}

static bool analyser_enum(const char *txt, const char *const *libelles, int32_t *sortie)
{
    for (int32_t i = 0; libelles[i] != NULL; ++i) {
        if (strcmp(txt, libelles[i]) == 0) { *sortie = i; return true; }
    }
    return false;
}

/* ===========================================================================
 *  4. Petits services de compte rendu
 * ========================================================================= */

/* Compteurs SATURANTS : un compteur qui repasse a zero ment (robustesse.md §6). */
static void inc16(uint16_t *compteur)
{
    if (*compteur < 0xFFFFu) { (*compteur)++; }
}

static void memoriser_nom(char cible[][CONFIG_NOM_MAX], uint8_t *nb, const char *nom)
{
    if (*nb >= CONFIG_NB_NOMS_MEMORISES) { return; }

    size_t n = strlen(nom);
    if (n >= CONFIG_NOM_MAX) { n = CONFIG_NOM_MAX - 1u; }

    memcpy(cible[*nb], nom, n);
    cible[*nb][n] = '\0';
    (*nb)++;
}

static int index_section(const char *const *sections, const char *nom)
{
    for (int i = 0; sections[i] != NULL; ++i) {
        if (strcmp(nom, sections[i]) == 0) { return i; }
    }
    return -1;
}

static const DescCle *trouver_cle(const SchemaConfig *schema, int section, const char *cle)
{
    if (section < 0) { return NULL; }

    for (uint8_t i = 0u; i < schema->nb_cles; ++i) {
        if ((int)schema->cles[i].section == section &&
            strcmp(cle, schema->cles[i].cle) == 0) {
            return &schema->cles[i];
        }
    }
    return NULL;
}

/* Affecte une valeur analysee. Rend false si la valeur est invalide — et dans
 * ce cas le champ garde sa valeur par defaut, ce qui est SIGNALE par
 * l'appelant. Jamais de valeur a moitie ecrite. */
static bool affecter(void *cible, const DescCle *d, const char *valeur)
{
    uint8_t *base = (uint8_t *)cible;

    switch ((TypeValeur)d->type) {
    case VAL_ENTIER: {
        int32_t v;
        if (!analyser_entier(valeur, d->min, d->max, &v)) { return false; }
        memcpy(base + d->offset, &v, sizeof v);
        return true;
    }
    case VAL_ENUM: {
        int32_t v;
        if (!analyser_enum(valeur, d->libelles, &v)) { return false; }
        memcpy(base + d->offset, &v, sizeof v);
        return true;
    }
    case VAL_TEXTE: {
        size_t n = strlen(valeur);
        /* Un tronquage silencieux transformerait « terrain-Vichy-long » en un
           autre terrain. On refuse. */
        if (n + 1u > (size_t)d->taille) { return false; }
        memcpy(base + d->offset, valeur, n + 1u);
        return true;
    }
    case VAL_CRC32:
    default:
        return false;   /* traite en amont, jamais ici */
    }
}

/* ===========================================================================
 *  5. L'analyseur
 * ========================================================================= */

static void analyser_flux(ConfigLireFn lire, void *contexte,
                          const SchemaConfig *schema,
                          void *cible, RapportConfig *rap)
{
    Lecteur  lecteur;
    char     travail[CONFIG_LIGNE_MAX + 1u];
    uint64_t vues    = 0u;
    int      section = -1;

    lecteur_init(&lecteur, lire, contexte);

    while (lecteur_ligne(&lecteur)) {
        bool inclure_dans_crc = true;

        inc16(&rap->nb_lignes);

        if (lecteur.trop_longue) {
            /* On ne devine pas ce qu'il y avait dans la partie perdue. */
            inc16(&rap->nb_lignes_trop_longues);
            rap->defauts_fichier |= CONFIG_BLOC_LIGNE_TROP_LONGUE;
            lecteur_finir_ligne(&lecteur, true);
            continue;
        }

        memcpy(travail, lecteur.ligne, (size_t)lecteur.longueur + 1u);
        couper_commentaire(travail);

        char *texte = rogner(travail);

        if (texte[0] == '\0') {                       /* ligne vide ou pur commentaire */
            lecteur_finir_ligne(&lecteur, true);
            continue;
        }

        if (texte[0] == '[') {                        /* changement de section */
            size_t n = strlen(texte);
            if (n < 3u || texte[n - 1u] != ']') {
                inc16(&rap->nb_lignes_malformees);
                rap->defauts_fichier |= CONFIG_BLOC_LIGNE_MALFORMEE;
            } else {
                texte[n - 1u] = '\0';
                char *nom = rogner(&texte[1]);
                section = index_section(schema->sections, nom);
                if (section < 0) {
                    inc16(&rap->nb_sections_inconnues);
                    rap->defauts_fichier |= CONFIG_BLOC_SECTION_INCONNUE;
                    memoriser_nom(rap->fautives, &rap->nb_fautives_memorisees, nom);
                }
            }
            lecteur_finir_ligne(&lecteur, true);
            continue;
        }

        /* couple cle = valeur */
        char *egal = strchr(texte, '=');
        if (egal == NULL) {
            inc16(&rap->nb_lignes_malformees);
            rap->defauts_fichier |= CONFIG_BLOC_LIGNE_MALFORMEE;
            lecteur_finir_ligne(&lecteur, true);
            continue;
        }

        *egal = '\0';
        char *cle    = rogner(texte);
        char *valeur = rogner(egal + 1);

        const DescCle *d = trouver_cle(schema, section, cle);

        if (d == NULL) {
            /* ⚠️ JAMAIS ignoree en silence : une faute de frappe dans un seuil
               laisserait le defaut s'appliquer sans que personne ne le sache. */
            inc16(&rap->nb_cles_inconnues);
            rap->defauts_fichier |= CONFIG_BLOC_CLE_INCONNUE;
            memoriser_nom(rap->fautives, &rap->nb_fautives_memorisees, cle);
            lecteur_finir_ligne(&lecteur, true);
            continue;
        }

        uint8_t  rang = (uint8_t)(d - schema->cles);
        uint64_t bit  = (uint64_t)1u << rang;

        if ((vues & bit) != 0u) {
            /* Deux fois la meme cle : impossible de savoir laquelle
               l'operateur croit avoir ecrite. */
            inc16(&rap->nb_cles_dupliquees);
            rap->defauts_fichier |= CONFIG_BLOC_CLE_DUPLIQUEE;
            memoriser_nom(rap->fautives, &rap->nb_fautives_memorisees, cle);
        }
        vues |= bit;

        if ((TypeValeur)d->type == VAL_CRC32) {
            inclure_dans_crc = false;             /* la ligne du CRC sort du CRC */
            if (!analyser_u32(valeur, &rap->crc_declare)) {
                inc16(&rap->nb_valeurs_invalides);
                rap->defauts_fichier |= CONFIG_BLOC_VALEUR_INVALIDE;
                rap->crc_declare = 0u;
            }
        } else if (!affecter(cible, d, valeur)) {
            inc16(&rap->nb_valeurs_invalides);
            rap->defauts_fichier |= CONFIG_BLOC_VALEUR_INVALIDE;
            memoriser_nom(rap->fautives, &rap->nb_fautives_memorisees, cle);
        } else {
            inc16(&rap->nb_cles_lues);
        }

        lecteur_finir_ligne(&lecteur, inclure_dans_crc);
    }

    /* --- Cles absentes : signalees et journalisees, NON bloquantes -------- */
    for (uint8_t i = 0u; i < schema->nb_cles; ++i) {
        if ((vues & ((uint64_t)1u << i)) != 0u) { continue; }
        if ((TypeValeur)schema->cles[i].type == VAL_CRC32) { continue; }

        inc16(&rap->nb_cles_manquantes);
        memoriser_nom(rap->manquantes, &rap->nb_manquantes_memorisees,
                      schema->cles[i].cle);
    }

    rap->crc_calcule = lecteur_crc_final(&lecteur);
    rap->fichier_lu  = (!lecteur.erreur) && (rap->nb_lignes > 0u);

    if (!rap->fichier_lu) {
        rap->defauts_fichier |= CONFIG_BLOC_FICHIER_ABSENT;
    }

    rap->crc_protege = (rap->crc_declare != 0u);
    rap->crc_valide  = rap->crc_protege && (rap->crc_declare == rap->crc_calcule);

    if (!rap->crc_protege) {
        /* Accepte au STAND, refus d'armer — CDC ENF-307. */
        rap->defauts_fichier |= CONFIG_BLOC_CRC_ABSENT;
    } else if (!rap->crc_valide) {
        rap->defauts_fichier |= CONFIG_BLOC_CRC_FAUX;
    }
}

/* ===========================================================================
 *  6. Valeurs par defaut
 *
 *  Elles reproduisent config/vehicule-A.cfg du 4 aout 2026, A UNE EXCEPTION
 *  PRES, et cette exception est le coeur du sujet : les trois grandeurs
 *  A_MESURER valent 0 ici, meme quand le fichier livre propose une valeur
 *  d'exemple. Un defaut plausible sur une grandeur non mesuree produirait des
 *  newtons, des watts et un CdA faux d'un facteur inconnu — sans que rien ne
 *  le signale. Zero, lui, refuse d'armer.
 * ========================================================================= */

void config_defauts_vehicule(ConfigVehicule *sortie)
{
    if (sortie == NULL) { return; }

    memset(sortie, 0, sizeof *sortie);

    sortie->nom[0]               = '\0';
    sortie->version              = 1;
    sortie->profil               = CONFIG_PROFIL_A_SPEEDRUN;

    sortie->masse_g              = 0;        /* A_MESURER — CDC §8.1, M7 */
    sortie->diametre_pneu_um     = 0;        /* A_MESURER — CDC §8.1, M4 */
    sortie->rapport_final_x1000  = 0;        /* A_MESURER — CDC §8.1, M3 */
    sortie->nb_moteurs           = 2;        /* releve materiel du 4 aout */
    sortie->poles_moteur         = 4;        /* 2 paires : f_elec = 2 x f_meca */
    sortie->kv_moteur            = 1600;
    sortie->cellules_pack        = 12;       /* 12S = 50,4 V charge */

    /* Incertitudes — CDC EF-613. 0 = mesuree, jusqu'a preuve du contraire
       DANS le fichier (cle presente et non nulle). Pas de defaut plausible
       ici non plus : un 0 qui ne serait pas explicitement voulu ferait
       disparaitre une incertitude reelle du resultat publie. */
    sortie->incert_masse_g_pmille              = 0;
    sortie->incert_diametre_pneu_um_pmille     = 0;
    sortie->incert_rapport_final_x1000_pmille  = 0;

    sortie->cadence_accel_hz     = 4000;     /* EF-101  */
    sortie->cadence_gyro_hz      = 1000;     /* EF-102  */
    sortie->cadence_magneto_hz   = 200;      /* EF-109b */
    sortie->cadence_gnss_hz      = 10;       /* EF-105  */
    sortie->cadence_baro_hz      = 10;       /* EF-107  */

    sortie->mode_log             = CONFIG_LOG_RAFALE;
    sortie->pre_declenchement_s  = 10;       /* EF-203  */
    sortie->spectre_brut         = 1;        /* EF-408c */

    /* ⚠️ 922 MHz, pas 915 — corrige le 1er septembre 2026. 915 MHz est hors
       de la bande ISM coreenne (920,0-923,0 MHz, region KR). C'est le DEFAUT
       de secours : il s'applique quand la carte SD est illisible, donc
       precisement quand personne ne peut corriger la valeur. Il doit donc etre
       legal a lui seul. Le materiel suit : variante 915, le SX1262 couvre
       902-928 MHz. Justification complete dans config/vehicule-A.cfg. */
    sortie->bande_khz            = 922000;
    sortie->mode_radio           = CONFIG_RADIO_CLASSIQUE;
    sortie->puissance_adaptative = 1;        /* EF-307 */

    sortie->seuil_impact_mg      = 12000;    /* 12 g — seuil LARGE au depart */
    sortie->seuil_decollage_ms   = 50;       /* EF-403 */
    sortie->seuil_lacet_mdegs    = 400000;   /* 400 deg/s */
    sortie->confirmations        = 3;        /* EF-409 */

    sortie->veille_apres_s       = 120;      /* EF-251 */
    sortie->sommeil_apres_s      = 900;      /* EF-253 */
    sortie->oled_au_stand        = 1;        /* EF-258 — ecran allume au stand */
    sortie->seuil_autonomie_pct  = 20;       /* EF-257 */
}

void config_defauts_terrain(ConfigTerrain *sortie)
{
    if (sortie == NULL) { return; }

    memset(sortie, 0, sizeof *sortie);

    /* ⚠️ Aucune geometrie par defaut. Un terrain suppose est un run perdu a
       l'analyse (CDC EF-904) : les coordonnees restent a 0, ce qui vaut
       « gabarit non rempli » et refus d'armer. */
    sortie->type                    = CONFIG_TERRAIN_LIGNE_DROITE;
    sortie->version                 = 1;
    sortie->depart_largeur_cm       = 2000;   /* 20 m */
    sortie->arrivee_largeur_cm      = 2000;
    sortie->couloir_demi_largeur_cm = 1500;   /* 15 m, > incertitude GNSS */
    sortie->couloir_alerte_sortie   = 1;      /* EF-908, niveau CAUTION */
    sortie->sens_rotation           = CONFIG_SENS_HORAIRE;
    sortie->nb_secteurs             = 0;
}

/* ===========================================================================
 *  7. Lecture publique
 * ========================================================================= */

int32_t config_lire_memoire(void *contexte, uint8_t *tampon, uint32_t taille_max)
{
    ConfigSourceMemoire *src = (ConfigSourceMemoire *)contexte;

    if (src == NULL || tampon == NULL) { return -1; }
    if (src->octets == NULL && src->taille > 0u) { return -1; }
    if (src->position >= src->taille) { return 0; }

    uint32_t reste = src->taille - src->position;
    uint32_t n     = (reste < taille_max) ? reste : taille_max;

    memcpy(tampon, &src->octets[src->position], n);
    src->position += n;

    return (int32_t)n;
}

/* Rapport local quand l'appelant n'en fournit pas : l'analyseur a besoin d'un
 * endroit ou compter, meme si personne ne lit le resultat.
 *
 * Statique, donc reserve au build (ENF-101) — mais NON REENTRANT. Ce n'est pas
 * une contrainte pratique : la configuration se lit une fois, au BOOT, depuis
 * un seul contexte. Fournir un `rapport` la supprime entierement. */
static RapportConfig g_rapport_jetable;

static RapportConfig *preparer_rapport(RapportConfig *fourni)
{
    RapportConfig *r = (fourni != NULL) ? fourni : &g_rapport_jetable;
    memset(r, 0, sizeof *r);
    return r;
}

uint32_t config_lire_vehicule(ConfigLireFn lire, void *contexte,
                              ConfigVehicule *sortie, RapportConfig *rapport)
{
    if (sortie == NULL) { return CONFIG_BLOC_FICHIER_ABSENT; }

    RapportConfig *rap = preparer_rapport(rapport);

    config_defauts_vehicule(sortie);

    if (lire == NULL) {
        rap->defauts_fichier |= CONFIG_BLOC_FICHIER_ABSENT | CONFIG_BLOC_CRC_ABSENT;
        rap->repli_defauts = true;
        return config_verdict_vehicule(sortie, rap);
    }

    analyser_flux(lire, contexte, &k_schema_vehicule, sortie, rap);

    /* ⚠️ CDC ENF-307 — repli DOCUMENTE et ANNONCE. Un fichier qui se declare
       protege et dont le CRC ne tombe pas juste n'est pas « presque bon » :
       on ne sait pas quels octets ont bouge. On repart des defauts, et on le
       dit. Jamais un melange de valeurs lues et de valeurs supposees. */
    if (!rap->fichier_lu || (rap->crc_protege && !rap->crc_valide)) {
        config_defauts_vehicule(sortie);
        rap->repli_defauts = true;
    }

    return config_verdict_vehicule(sortie, rap);
}

uint32_t config_lire_terrain(ConfigLireFn lire, void *contexte,
                             ConfigTerrain *sortie, RapportConfig *rapport)
{
    if (sortie == NULL) { return CONFIG_BLOC_FICHIER_ABSENT; }

    RapportConfig *rap = preparer_rapport(rapport);

    config_defauts_terrain(sortie);

    if (lire == NULL) {
        rap->defauts_fichier |= CONFIG_BLOC_FICHIER_ABSENT | CONFIG_BLOC_CRC_ABSENT;
        rap->repli_defauts = true;
        return config_verdict_terrain(sortie, rap);
    }

    analyser_flux(lire, contexte, &k_schema_terrain, sortie, rap);

    if (!rap->fichier_lu || (rap->crc_protege && !rap->crc_valide)) {
        config_defauts_terrain(sortie);
        rap->repli_defauts = true;
    }

    return config_verdict_terrain(sortie, rap);
}

/* ===========================================================================
 *  8. Verdicts d'armement
 * ========================================================================= */

uint32_t config_verdict_vehicule(const ConfigVehicule *cfg, const RapportConfig *rapport)
{
    uint32_t m = 0u;

    if (rapport != NULL) { m |= rapport->defauts_fichier; }
    if (cfg == NULL)     { return m | CONFIG_BLOC_FICHIER_ABSENT; }

    /* --- Les trois grandeurs A_MESURER --------------------------------- */
    if (cfg->masse_g             == 0) { m |= CONFIG_BLOC_MASSE_NULLE;   }
    if (cfg->diametre_pneu_um    == 0) { m |= CONFIG_BLOC_DIAMETRE_NUL;  }
    if (cfg->rapport_final_x1000 == 0) { m |= CONFIG_BLOC_RAPPORT_NUL;   }

    /* --- Minima imposes par le CDC ------------------------------------- */
    if (cfg->cadence_accel_hz    < 4000) { m |= CONFIG_BLOC_SOUS_CDC; }  /* EF-101  */
    if (cfg->cadence_gyro_hz     < 1000) { m |= CONFIG_BLOC_SOUS_CDC; }  /* EF-102  */
    if (cfg->cadence_magneto_hz  <  200) { m |= CONFIG_BLOC_SOUS_CDC; }  /* EF-109b */
    if (cfg->cadence_gnss_hz     <   10) { m |= CONFIG_BLOC_SOUS_CDC; }  /* EF-105  */
    if (cfg->cadence_baro_hz     <   10) { m |= CONFIG_BLOC_SOUS_CDC; }  /* EF-107  */
    if (cfg->pre_declenchement_s <   10) { m |= CONFIG_BLOC_SOUS_CDC; }  /* EF-203  */

    /* --- Coherences internes -------------------------------------------- */
    /* EF-253 : le SOMMEIL suit un arret LONG, la VEILLE un arret court. Si
       l'ordre est inverse, la carte saute la VEILLE — donc perd le fix GNSS
       qu'EF-252 promet de conserver. */
    if (cfg->sommeil_apres_s <= cfg->veille_apres_s) { m |= CONFIG_BLOC_INCOHERENCE; }

    return m;
}

uint32_t config_verdict_terrain(const ConfigTerrain *ter, const RapportConfig *rapport)
{
    uint32_t m = 0u;

    if (rapport != NULL) { m |= rapport->defauts_fichier; }
    if (ter == NULL)     { return m | CONFIG_BLOC_FICHIER_ABSENT; }

    /* Gabarit non rempli : le fichier livre porte litteralement A_REMPLIR et
       des coordonnees nulles. Armer dessus, c'est enregistrer un run sur le
       mauvais terrain — donc un run perdu a l'analyse (CDC EF-904). */
    if (strcmp(ter->nom, "A_REMPLIR") == 0 || ter->nom[0] == '\0') {
        m |= CONFIG_BLOC_TERRAIN_INCOMPLET;
    }
    if (ter->depart_latitude_udeg == 0 && ter->depart_longitude_udeg == 0) {
        m |= CONFIG_BLOC_TERRAIN_INCOMPLET;
    }
    if (ter->arrivee_latitude_udeg == 0 && ter->arrivee_longitude_udeg == 0) {
        m |= CONFIG_BLOC_TERRAIN_INCOMPLET;
    }

    /* EF-903 : un circuit DOIT porter ses bornes de secteurs et sa
       trajectoire de reference, sinon EF-608 et EF-804b n'ont pas de
       geometrie sur laquelle decouper. */
    if (ter->type == CONFIG_TERRAIN_CIRCUIT) {
        if (ter->nb_secteurs <= 0)             { m |= CONFIG_BLOC_TERRAIN_INCOMPLET; }
        if (ter->fichier_secteurs[0]  == '\0') { m |= CONFIG_BLOC_TERRAIN_INCOMPLET; }
        if (ter->fichier_reference[0] == '\0') { m |= CONFIG_BLOC_TERRAIN_INCOMPLET; }
    }

    /* Depart et arrivee confondus : sur une ligne droite il n'y aurait pas de
       parcours, sur un circuit c'est le cas nominal (meme ligne). */
    if (ter->type == CONFIG_TERRAIN_LIGNE_DROITE &&
        ter->depart_latitude_udeg  == ter->arrivee_latitude_udeg &&
        ter->depart_longitude_udeg == ter->arrivee_longitude_udeg) {
        m |= CONFIG_BLOC_INCOHERENCE;
    }

    return m;
}

/* ===========================================================================
 *  9. Restitution
 * ========================================================================= */

/* Ce qui reste tolerable AU STAND, et seulement au stand :
 *   - un fichier non protege : c'est l'etat normal pendant qu'on regle la
 *     voiture, l'outil PC ne pose le CRC qu'a la fin ;
 *   - les trois grandeurs A_MESURER encore a zero : on n'a pas encore pese la
 *     voiture, et on veut quand meme allumer la carte ;
 *   - un terrain incomplet : on ne l'a pas encore releve.
 * Tout le reste — fichier illisible, CRC faux, faute de frappe, valeur hors
 * bornes — decrit une configuration dont on ne peut RIEN affirmer. */
static const uint32_t k_tolere_au_stand =
    CONFIG_BLOC_CRC_ABSENT      |
    CONFIG_BLOC_MASSE_NULLE     |
    CONFIG_BLOC_DIAMETRE_NUL    |
    CONFIG_BLOC_RAPPORT_NUL     |
    CONFIG_BLOC_TERRAIN_INCOMPLET;

bool config_utilisable_au_stand(uint32_t masque_blocage)
{
    return (masque_blocage & ~k_tolere_au_stand) == 0u;
}

uint32_t config_premier_blocage(uint32_t masque_blocage)
{
    if (masque_blocage == 0u) { return 0u; }
    return masque_blocage & (~masque_blocage + 1u);   /* bit de poids faible */
}

typedef struct {
    uint32_t    bit;
    const char *code;
    const char *libelle;      /* 20 caracteres ASCII maximum */
} EntreeLibelle;

static const EntreeLibelle k_libelles[] = {
    { CONFIG_BLOC_FICHIER_ABSENT,    "C01", "Config illisible"     },
    { CONFIG_BLOC_CRC_ABSENT,        "C02", "Config non protegee"  },
    { CONFIG_BLOC_CRC_FAUX,          "C03", "CRC config faux"      },
    { CONFIG_BLOC_MASSE_NULLE,       "C04", "masse_g = 0"          },
    { CONFIG_BLOC_DIAMETRE_NUL,      "C05", "diametre pneu = 0"    },
    { CONFIG_BLOC_RAPPORT_NUL,       "C06", "rapport final = 0"    },
    { CONFIG_BLOC_CLE_INCONNUE,      "C07", "Cle inconnue"         },
    { CONFIG_BLOC_SECTION_INCONNUE,  "C08", "Section inconnue"     },
    { CONFIG_BLOC_CLE_DUPLIQUEE,     "C09", "Cle en double"        },
    { CONFIG_BLOC_VALEUR_INVALIDE,   "C10", "Valeur hors bornes"   },
    { CONFIG_BLOC_LIGNE_TROP_LONGUE, "C11", "Ligne trop longue"    },
    { CONFIG_BLOC_LIGNE_MALFORMEE,   "C12", "Ligne malformee"      },
    { CONFIG_BLOC_SOUS_CDC,          "C13", "Sous exigence CDC"    },
    { CONFIG_BLOC_INCOHERENCE,       "C14", "Valeurs incoherentes" },
    { CONFIG_BLOC_TERRAIN_INCOMPLET, "C15", "Terrain incomplet"    },
};

#define K_NB_LIBELLES (sizeof k_libelles / sizeof k_libelles[0])

const char *config_code_blocage(uint32_t bit)
{
    for (size_t i = 0u; i < K_NB_LIBELLES; ++i) {
        if (k_libelles[i].bit == bit) { return k_libelles[i].code; }
    }
    return "C00";
}

const char *config_libelle_blocage(uint32_t bit)
{
    for (size_t i = 0u; i < K_NB_LIBELLES; ++i) {
        if (k_libelles[i].bit == bit) { return k_libelles[i].libelle; }
    }
    return "";
}
