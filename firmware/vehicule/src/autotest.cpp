/* ===========================================================================
 *  AI_RC — auto-test au demarrage, BLOQUANT
 *  Voir autotest.h pour le contrat et pour la raison d'etre de la couche
 *  plateforme.
 *
 *  Discipline appliquee ici :
 *    - aucune allocation, aucun `printf` (formatage maison, borne, sans
 *      allocation ni duree variable — stack.md §4) ;
 *    - aucun flottant, aucune duree en flottant (CDC ENF-106) ;
 *    - aucune verification n'est sautee : on veut l'etat COMPLET de la carte
 *      en un passage, pas le premier defaut rencontre.
 *
 *  ⚠️ Inclusion relative de `commun/` : voir l'explication en tete de
 *     config.cpp — `build_flags_extra_include` n'est pas une cle PlatformIO
 *     reconnue, le chemin relatif compile dans tous les cas.
 *  ========================================================================= */

#include "autotest.h"

#include "../../commun/airc_registre.h"

#include <string.h>

/* ===========================================================================
 *  1. Ce qu'on verifie, et ce que chaque echec coute
 * ========================================================================= */

typedef enum {
    METH_PSRAM = 0,
    METH_I2C,
    METH_SPI_ID,      /* QMI8658 : lecture de l'octet d'identite */
    METH_SD,
    METH_RADIO,
    METH_GNSS
} MethodeVerif;

typedef struct {
    uint8_t     verification;
    const char *nom;        /* <= 8 caracteres ASCII, tient sur l'OLED */
    const char *code;
    uint8_t     methode;
    uint8_t     bus;        /* METH_I2C : AutotestBusI2c */
    uint8_t     adresse;    /* METH_I2C */
    uint8_t     source_a;   /* source alimentee, 0xFF si aucune */
    uint8_t     source_b;   /* seconde source (le QMI8658 en porte deux) */
    bool        bloquant;
} DescVerif;

#define SANS_SOURCE 0xFFu

/* ---------------------------------------------------------------------------
 *  ⚠️ LA COLONNE « bloquant » EST LA SEULE DECISION DE CE FICHIER.
 *     Chaque valeur y est justifiee, parce qu'un bloquant de trop immobilise
 *     la voiture pour rien, et un bloquant de moins laisse partir un run qui
 *     ne produira aucune donnee exploitable.
 * ------------------------------------------------------------------------- */
static const DescVerif k_verifs[] = {

/* PSRAM — BLOQUANT. Sans elle, ni tampon de log, ni pre-declenchement de 10 s
   (EF-203), ni mode RAFALE (EF-201). Et une PSRAM a zero n'accuse pas la
   carte : elle accuse le `memory_type` de compilation. */
{ AUTOTEST_V_PSRAM,    "PSRAM",    "A01", METH_PSRAM,  0, 0,
  SANS_SOURCE, SANS_SOURCE, true },

/* QMI8658 — BLOQUANT. Il porte l'accelerometre ET le gyroscope, deux sources
   declarees OBLIGATOIRES dans le registre commun. Sans lui il ne reste ni
   detection d'impact, ni attitude, ni analyse vibratoire : le run est vide. */
{ AUTOTEST_V_QMI8658,  "QMI8658",  "A02", METH_SPI_ID, 0, 0,
  AIRC_SRC_ACCEL, AIRC_SRC_GYRO, true },

/* QMC6310U — non bloquant. Le magnetometre n'est ni une boussole ni une
   entree d'attitude (EF-602) : c'est un moniteur de perturbation (EF-615).
   Son absence coute une covariable de qualite, pas un run — et le PC la
   decouvre par le masque de sources (EX-08). */
{ AUTOTEST_V_QMC6310U, "QMC6310",  "A03", METH_I2C,
  AUTOTEST_BUS_WIRE,  AUTOTEST_ADR_QMC6310U, AIRC_SRC_MAGNETO, SANS_SOURCE, false },

/* BME280 — non bloquant, mais lourd de consequences : sans densite de l'air,
   EF-609 (CdA) et EF-610 (puissance) sont desactives cote PC. Ils sont
   desactives PROPREMENT, par absence de source, et c'est exactement ce que
   ENF-306 demande : un mode degrade explicite plutot qu'un chiffre invente. */
{ AUTOTEST_V_BME280,   "BME280",   "A04", METH_I2C,
  AUTOTEST_BUS_WIRE,  AUTOTEST_ADR_BME280,   AIRC_SRC_ENV,     SANS_SOURCE, false },

/* OLED — non bloquant. On ne refuse pas de rouler parce que l'ecran est mort ;
   la console USB et la station sol portent la meme information. Le defaut est
   journalise, et l'operateur saura qu'il ne peut plus se fier a l'ecran. */
{ AUTOTEST_V_OLED,     "OLED",     "A05", METH_I2C,
  AUTOTEST_BUS_WIRE,  AUTOTEST_ADR_OLED,     SANS_SOURCE,      SANS_SOURCE, false },

/* AXP2101 — BLOQUANT. Sans lui, pas de tension ni de courant (EF-109,
   EF-256), donc pas d'autonomie restante (EF-257) et surtout AUCUNE detection
   de baisse de tension : la vidange d'urgence du tampon (ENF-308) devient
   impossible. On perdrait le run entier a la coupure, sans preavis. */
{ AUTOTEST_V_AXP2101,  "AXP2101",  "A06", METH_I2C,
  AUTOTEST_BUS_WIRE1, AUTOTEST_ADR_AXP2101,  AIRC_SRC_SYS,     SANS_SOURCE, true },

/* PCF8563 — non bloquant. L'heure de reference du run vient de l'UTC GNSS ;
   le RTC ne sert qu'a dater un run avant le fix, et son absence se voit dans
   l'en-tete. */
{ AUTOTEST_V_PCF8563,  "PCF8563",  "A07", METH_I2C,
  AUTOTEST_BUS_WIRE1, AUTOTEST_ADR_PCF8563,  AIRC_SRC_RTC,     SANS_SOURCE, false },

/* GNSS — BLOQUANT. Source obligatoire du registre : c'est l'ancre de vitesse
   (EF-603) et la reference de temps (EF-106). ⚠️ On teste que le module
   REPOND, pas qu'il a un fix : le fix s'acquiert apres l'auto-test. */
{ AUTOTEST_V_GNSS,     "GNSS",     "A08", METH_GNSS,   0, 0,
  AIRC_SRC_GNSS, SANS_SOURCE, true },

/* microSD — BLOQUANT. Meme en mode RAFALE, ou rien n'est ecrit PENDANT le run
   (EF-201), le contenu de la PSRAM doit atterrir quelque part apres la ligne.
   Sans carte inscriptible, le run existe pendant dix secondes puis disparait.
   Critere de sortie de plan-de-build.md §5. */
{ AUTOTEST_V_SD,       "microSD",  "A09", METH_SD,     0, 0,
  SANS_SOURCE, SANS_SOURCE, true },

/* SX1262 — BLOQUANT. ⚠️ A ne pas confondre avec le mode degrade LOG_SEUL
   (robustesse.md §5.1), qui couvre la perte de lien EN VOL. Une radio qui ne
   repond pas AU STAND est une panne franche, pas une degradation : plus
   d'alerte en direct, plus de voie montante (EF-308), plus de balise de
   recuperation (EF-302c) sur un vehicule qui va a 350 km/h. */
{ AUTOTEST_V_RADIO,    "SX1262",   "A10", METH_RADIO,  0, 0,
  SANS_SOURCE, SANS_SOURCE, true },
};

static_assert(sizeof k_verifs / sizeof k_verifs[0] == (size_t)AUTOTEST_NB_VERIFICATIONS,
              "la table des verifications et l'enumeration ont diverge");

/* ===========================================================================
 *  2. Formatage — sans printf, sans allocation, jamais de debordement
 * ========================================================================= */

static uint32_t ajouter_texte(char *dst, uint32_t taille, uint32_t pos, const char *src)
{
    if (dst == NULL || src == NULL || taille == 0u) { return pos; }

    while (*src != '\0' && pos + 1u < taille) {
        dst[pos] = *src;
        pos++;
        src++;
    }
    dst[pos] = '\0';
    return pos;
}

static uint32_t ajouter_entier(char *dst, uint32_t taille, uint32_t pos, int64_t valeur)
{
    char     chiffres[24];
    uint32_t n = 0u;
    uint64_t v;

    if (dst == NULL || taille == 0u) { return pos; }

    if (valeur < 0) {
        if (pos + 1u < taille) { dst[pos] = '-'; pos++; }
        v = (uint64_t)(-(valeur + 1)) + 1u;   /* pas de debordement sur INT64_MIN */
    } else {
        v = (uint64_t)valeur;
    }

    do {
        chiffres[n] = (char)('0' + (int)(v % 10u));
        n++;
        v /= 10u;
    } while (v != 0u && n < sizeof chiffres);

    while (n > 0u && pos + 1u < taille) {
        n--;
        dst[pos] = chiffres[n];
        pos++;
    }
    dst[pos] = '\0';
    return pos;
}

static uint32_t ajouter_hex(char *dst, uint32_t taille, uint32_t pos,
                            uint32_t valeur, uint8_t nb_chiffres)
{
    static const char k_hex[] = "0123456789ABCDEF";

    if (dst == NULL || taille == 0u) { return pos; }

    pos = ajouter_texte(dst, taille, pos, "0x");
    for (int8_t i = (int8_t)(nb_chiffres - 1u); i >= 0; --i) {
        if (pos + 1u >= taille) { break; }
        dst[pos] = k_hex[(valeur >> (4u * (uint8_t)i)) & 0x0Fu];
        pos++;
    }
    dst[pos] = '\0';
    return pos;
}

/* Complete par des espaces jusqu'a la colonne demandee — c'est ce qui met les
 * etats en colonne sur l'OLED et rend la liste lisible d'un coup d'oeil. */
static uint32_t aligner(char *dst, uint32_t taille, uint32_t pos, uint32_t colonne)
{
    while (pos < colonne && pos + 1u < taille) {
        dst[pos] = ' ';
        pos++;
    }
    dst[pos] = '\0';
    return pos;
}

/* ===========================================================================
 *  3. Execution
 * ========================================================================= */

static uint8_t executer_une(const AutotestPlateforme *p, const DescVerif *d,
                            AutotestResultat *r, int32_t *valeur_lue,
                            int32_t *valeur_attendue)
{
    *valeur_lue      = -1;
    *valeur_attendue = -1;

    switch ((MethodeVerif)d->methode) {

    case METH_PSRAM: {
        /* ⚠️ On publie le PLANCHER, pas le nominal : `valeur_attendue` est ce
           qui part dans la ligne de journal, et annoncer « attendu=8388608 »
           sous un critere « >= 8323072 » serait afficher un critere qui n'est
           pas celui qu'on applique. */
        *valeur_attendue = (int32_t)AUTOTEST_PSRAM_MIN_OCTETS;
        if (p->psram_octets == NULL) { return AUTOTEST_E_NON_TESTE; }

        r->psram_octets = p->psram_octets(p->contexte);
        *valeur_lue     = (int32_t)r->psram_octets;

        /* ⚠️ PLANCHER, PAS EGALITE STRICTE — decision Q3, et la raison
           complete est en tete de autotest.h. En resume : la valeur lue vient
           du TAS SPIRAM, pas de la puce, et l'allocateur en preleve quelques
           milliers d'octets avant qu'on puisse la lire. L'egalite stricte
           refusait donc l'armement d'une carte saine (lu=8386279, il manquait
           0,028 %). Le plancher de 8 Mio - 64 Kio garde intacte la capacite a
           refuser une PSRAM a zero ou une puce de 2 Mo, qui sont les vrais
           defauts vises : sans elles le pre-declenchement (EF-203) est
           impossible.
           « Plus grand que le nominal » reste accepte : une PSRAM plus GRANDE
           que prevue ne casse aucun budget. */
        return (r->psram_octets >= AUTOTEST_PSRAM_MIN_OCTETS)
               ? AUTOTEST_E_OK : AUTOTEST_E_INATTENDU;
    }

    case METH_I2C: {
        *valeur_attendue = (int32_t)d->adresse;
        if (p->i2c_present == NULL) { return AUTOTEST_E_NON_TESTE; }

        if (p->i2c_present(p->contexte, d->bus, d->adresse)) {
            *valeur_lue = (int32_t)d->adresse;
            return AUTOTEST_E_OK;
        }
        return AUTOTEST_E_ABSENT;
    }

    case METH_SPI_ID: {
        uint8_t id = 0u;
        *valeur_attendue = (int32_t)AUTOTEST_QMI8658_ID_ATTENDU;

        /* ⚠️ La revision (registre 0x01) est lue AVANT tout verdict, et elle
           est lue MEME SI le registre 0x00 se revele illisible : c'est la
           seule facon d'avoir les deux octets cote a cote dans la capture, y
           compris dans le cas ou l'un des deux ne repond pas. Elle n'entre
           dans AUCUNE comparaison — voir autotest.h, A02. */
        if (p->qmi8658_revision != NULL) {
            uint8_t rev = 0u;
            if (p->qmi8658_revision(p->contexte, &rev)) {
                r->qmi8658_revision_lue      = rev;
                r->qmi8658_revision_lisible  = true;
            }
        }

        if (p->qmi8658_identifiant == NULL) { return AUTOTEST_E_NON_TESTE; }
        if (!p->qmi8658_identifiant(p->contexte, &id)) { return AUTOTEST_E_ABSENT; }

        r->qmi8658_id_lu      = id;
        r->qmi8658_id_lisible = true;
        *valeur_lue           = (int32_t)id;

        /* ═══════════════════════════════════════════════════════════════════
           ⚠️ LE CONTROLE QUI PASSE AVANT L'IDENTITE : DEUX REGISTRES
              DIFFERENTS NE PEUVENT PAS PORTER LE MEME OCTET.

           Etabli par la mesure du 6 aout 2026 — douze lectures
           ({0x00, 0x01} x {MODE0, MODE3} x {10 MHz, 1 MHz} x {vierge, apres
           reset MODE3, apres reset MODE0}), TOUTES a 0x3E, au registre 0x00
           COMME au registre 0x01.

           Le registre 0x00 porte WHO_AM_I (0x05) et le registre 0x01 porte
           REVISION_ID (0x7C ou 0x79) : ces valeurs sont differentes sur toutes
           les variantes du QMI8658. Les voir egales ne veut donc pas dire
           « identite inattendue » — cela veut dire QUE L'ADRESSE EMISE N'A PAS
           ETE PRISE EN COMPTE, et donc que l'octet rendu ne se rapporte a
           aucun registre.

           ⚠️ POURQUOI CE N'EST PAS UN DETAIL DE LIBELLE. Rendre INATTENDU ici,
           c'est publier « le composant a repondu 0x3E » alors que RIEN n'a
           repondu. C'est une valeur fausse presentee comme juste, dans le
           module dont le seul role est de dire la verite sur l'etat de la
           carte — et cela a envoye chercher une erreur de reference (mauvaise
           puce, mauvaise constante) la ou il y a une absence de reponse
           (alimentation, selection, cablage). ABSENT est le verdict exact, et
           il est deja defini : « ne repond pas du tout ».

           Le verdict reste BLOQUANT dans les deux cas : ce controle ne relache
           rien, il NOMME correctement ce qui est mesure.

           Sans primitive de revision, la comparaison est impossible et on
           retombe sur le controle d'identite seul — jamais sur un « OK ».
           ═══════════════════════════════════════════════════════════════════ */
        if (r->qmi8658_revision_lisible && id == r->qmi8658_revision_lue) {
            return AUTOTEST_E_ABSENT;
        }

        /* Le module ne conclut rien sur un identifiant inattendu : il rapporte
           l'octet lu et refuse. Un inertiel qui repond autre chose que ce
           qu'on attend n'est pas « probablement le bon ».
           ⚠️ La constante comparee ici est TOUJOURS 0x7C au 6 aout 2026, et
           autotest.h dit pourquoi elle n'a pas ete relachee par le lot V3 : la
           table des seize lectures n'a pas encore ete capturee. Ce verdict est
           donc ROUGE A DESSEIN. */
        return (id == AUTOTEST_QMI8658_ID_ATTENDU)
               ? AUTOTEST_E_OK : AUTOTEST_E_INATTENDU;
    }

    case METH_SD: {
        if (p->sd_monter == NULL || p->sd_test_ecriture == NULL) {
            return AUTOTEST_E_NON_TESTE;
        }
        if (!p->sd_monter(p->contexte)) { return AUTOTEST_E_ABSENT; }

        if (p->sd_libre_kio != NULL) {
            r->sd_libre_kio = p->sd_libre_kio(p->contexte);
            *valeur_lue     = (int32_t)(r->sd_libre_kio & 0x7FFFFFFFu);
        }

        /* « Montee » ne veut pas dire « inscriptible » : une carte protegee en
           ecriture, pleine ou en fin de vie se monte parfaitement et refuse le
           premier octet — au moment ou on vide le tampon, donc trop tard. */
        return p->sd_test_ecriture(p->contexte)
               ? AUTOTEST_E_OK : AUTOTEST_E_INATTENDU;
    }

    case METH_RADIO:
        if (p->radio_repond == NULL) { return AUTOTEST_E_NON_TESTE; }
        return p->radio_repond(p->contexte) ? AUTOTEST_E_OK : AUTOTEST_E_ABSENT;

    case METH_GNSS:
    default:
        if (p->gnss_repond == NULL) { return AUTOTEST_E_NON_TESTE; }
        return p->gnss_repond(p->contexte) ? AUTOTEST_E_OK : AUTOTEST_E_ABSENT;
    }
}

bool autotest_executer(const AutotestPlateforme *plateforme, AutotestResultat *resultat)
{
    uint8_t  ids[AIRC_SRC_NB_MAX];
    uint8_t  nb_ids = 0u;
    uint64_t t0     = 0u;

    if (resultat == NULL) { return false; }
    memset(resultat, 0, sizeof *resultat);

    if (plateforme == NULL) {
        /* Aucun acces materiel : rien ne peut etre verifie, donc rien n'est
           reussi. Le masque de sources reste vide, ce qui refuse l'armement
           par la voie du registre, en plus des echecs bloquants. */
        for (uint8_t i = 0u; i < (uint8_t)AUTOTEST_NB_VERIFICATIONS; ++i) {
            resultat->lignes[i].nom             = k_verifs[i].nom;
            resultat->lignes[i].code            = k_verifs[i].code;
            resultat->lignes[i].verification    = k_verifs[i].verification;
            resultat->lignes[i].etat            = AUTOTEST_E_NON_TESTE;
            resultat->lignes[i].bloquant        = k_verifs[i].bloquant;
            resultat->lignes[i].valeur_lue      = -1;
            resultat->lignes[i].valeur_attendue = -1;
            resultat->nb_echecs++;
            if (k_verifs[i].bloquant) { resultat->nb_echecs_bloquants++; }
        }
        resultat->armement_autorise = false;
        return false;
    }

    if (plateforme->horloge_us != NULL) { t0 = plateforme->horloge_us(plateforme->contexte); }

    for (uint8_t i = 0u; i < (uint8_t)AUTOTEST_NB_VERIFICATIONS; ++i) {
        const DescVerif *d = &k_verifs[i];
        AutotestLigne   *l = &resultat->lignes[i];

        int32_t lue      = -1;
        int32_t attendue = -1;
        uint8_t etat     = executer_une(plateforme, d, resultat, &lue, &attendue);

        l->nom             = d->nom;
        l->code            = d->code;
        l->verification    = d->verification;
        l->etat            = etat;
        l->valeur_lue      = lue;
        l->valeur_attendue = attendue;
        /* Un echec NON bloquant reste un echec : il est compte, affiche et
           journalise. « Non bloquant » ne veut pas dire « sans consequence »,
           il veut dire « la consequence est une analyse desactivee, pas un run
           perdu ». */
        l->bloquant        = d->bloquant && (etat != AUTOTEST_E_OK);

        if (etat != AUTOTEST_E_OK) {
            resultat->nb_echecs++;
            if (d->bloquant) { resultat->nb_echecs_bloquants++; }
        } else {
            if (d->source_a != SANS_SOURCE && nb_ids < AIRC_SRC_NB_MAX) {
                ids[nb_ids] = d->source_a; nb_ids++;
            }
            if (d->source_b != SANS_SOURCE && nb_ids < AIRC_SRC_NB_MAX) {
                ids[nb_ids] = d->source_b; nb_ids++;
            }
        }
    }

    /* Masque des sources REELLEMENT presentes — CDC EX-08. C'est lui qui part
       dans l'en-tete de run et qui permet au PC de desactiver proprement les
       analyses dont la source manque, au lieu de les faire tourner sur du
       vide. */
    resultat->sources_presentes = airc_registre_masque(ids, nb_ids);

    if (plateforme->horloge_us != NULL) {
        resultat->duree_us = plateforme->horloge_us(plateforme->contexte) - t0;
    }

    resultat->armement_autorise = autotest_armement_autorise(resultat);
    return resultat->armement_autorise;
}

bool autotest_armement_autorise(const AutotestResultat *resultat)
{
    if (resultat == NULL) { return false; }

    /* Deux conditions independantes, volontairement redondantes :
       ① aucun echec bloquant selon la table de ce fichier ;
       ② toutes les sources declarees OBLIGATOIRES dans le registre commun
          sont presentes.
       La seconde est l'autorite (CDC EX-03 : le registre est le SEUL endroit
       ou une source est nommee). Si un jour les deux divergent, c'est la table
       locale qui a tort — et la redondance fera apparaitre la divergence au
       lieu de la laisser passer. */
    return (resultat->nb_echecs_bloquants == 0u) &&
           airc_registre_obligatoires_presentes(resultat->sources_presentes);
}

/* ===========================================================================
 *  4. Restitution
 * ========================================================================= */

const char *autotest_libelle_etat(uint8_t etat)
{
    switch ((AutotestEtat)etat) {
    case AUTOTEST_E_OK:         return "OK";
    case AUTOTEST_E_ABSENT:     return "ABSENT";
    case AUTOTEST_E_INATTENDU:  return "INATTENDU";
    case AUTOTEST_E_NON_TESTE:  return "NON TESTE";
    default:                    return "?";
    }
}

/* Abrege pour la colonne d'etat de l'OLED : 21 colonnes ne permettent pas
 * « NON TESTE » derriere un nom et un code. */
static const char *etat_abrege(uint8_t etat)
{
    switch ((AutotestEtat)etat) {
    case AUTOTEST_E_OK:         return "OK";
    case AUTOTEST_E_ABSENT:     return "ABSENT";
    case AUTOTEST_E_INATTENDU:  return "INATT.";
    case AUTOTEST_E_NON_TESTE:  return "N/TEST";
    default:                    return "?";
    }
}

uint32_t autotest_ligne_journal(const AutotestResultat *resultat, uint8_t index,
                                char *sortie, uint32_t taille)
{
    if (sortie == NULL || taille == 0u) { return 0u; }
    sortie[0] = '\0';
    if (resultat == NULL || index >= (uint8_t)AUTOTEST_NB_VERIFICATIONS) { return 0u; }

    const AutotestLigne *l   = &resultat->lignes[index];
    uint32_t             pos = 0u;

    pos = ajouter_texte(sortie, taille, pos, l->code);
    pos = ajouter_texte(sortie, taille, pos, " ");
    pos = ajouter_texte(sortie, taille, pos, l->nom);
    pos = aligner(sortie, taille, pos, 13u);
    pos = ajouter_texte(sortie, taille, pos, autotest_libelle_etat(l->etat));

    /* Chaque grandeur est ecrite dans SA base et avec SON unite : une adresse
       I2C en hexadecimal, une taille en octets, un espace libre en kio. Un
       « lu=28 » pour l'adresse 0x1C se relit mal a froid, et une valeur mal
       relue est une valeur fausse. */
    switch ((MethodeVerif)k_verifs[index].methode) {

    case METH_I2C:
        pos = ajouter_texte(sortie, taille, pos, " adr=");
        pos = ajouter_hex(sortie, taille, pos, k_verifs[index].adresse, 2u);
        pos = ajouter_texte(sortie, taille, pos,
                            (k_verifs[index].bus == AUTOTEST_BUS_WIRE) ? " Wire" : " Wire1");
        break;

    /* ⚠️ Les deux registres sont nommes par leur ADRESSE, pas par « id ».
       « id=0x3E attendu=0x7C » ne disait pas QUEL registre avait ete lu, et
       c'est exactement ce qui a permis de comparer pendant deux jours un
       WHO_AM_I a un REVISION_ID sans que la ligne le trahisse. */
    case METH_SPI_ID:
        pos = ajouter_texte(sortie, taille, pos, " r00=");
        if (resultat->qmi8658_id_lisible) {
            pos = ajouter_hex(sortie, taille, pos, resultat->qmi8658_id_lu, 2u);
        } else {
            pos = ajouter_texte(sortie, taille, pos, "?");
        }
        pos = ajouter_texte(sortie, taille, pos, " r01=");
        if (resultat->qmi8658_revision_lisible) {
            pos = ajouter_hex(sortie, taille, pos, resultat->qmi8658_revision_lue, 2u);
        } else {
            pos = ajouter_texte(sortie, taille, pos, "?");
        }
        /* ⚠️ QUAND LES DEUX REGISTRES RENDENT LE MEME OCTET, LA LIGNE NE DOIT
           PAS PARLER DE COMPARAISON. « compare=r00 attendu=0x7C » sous
           « r00=0x3E r01=0x3E » laisse croire qu'un identifiant a ete lu et
           juge, alors qu'aucune adresse n'a ete prise en compte : c'est la
           ligne elle-meme qui envoie chercher au mauvais endroit. Elle dit
           donc ce qui est reellement etabli, et rien de plus.
           Les valeurs de fiche (r00=0x05, r01=0x7C/0x79) ne sont PAS repetees
           ici : ce sont des constantes, elles sont en tete de autotest.h, et
           une ligne de journal qui deborde tronque en silence le mot
           « BLOQUANT » qui la termine. */
        if (resultat->qmi8658_id_lisible && resultat->qmi8658_revision_lisible &&
            resultat->qmi8658_id_lu == resultat->qmi8658_revision_lue) {
            pos = ajouter_texte(sortie, taille, pos, " r00=r01 aucun reg. adresse");
        } else {
            pos = ajouter_texte(sortie, taille, pos, " compare=r00 attendu=");
            pos = ajouter_hex(sortie, taille, pos, AUTOTEST_QMI8658_ID_ATTENDU, 2u);
        }
        break;

    /* ⚠️ « mini= » et non « attendu= » : le critere est un plancher. Le
       nominal de la puce suit entre parentheses parce qu'il reste utile a la
       lecture (il dit de combien l'allocateur a mordu), mais il n'est PAS ce
       qui est compare. */
    case METH_PSRAM:
        pos = ajouter_texte(sortie, taille, pos, " lu=");
        pos = ajouter_entier(sortie, taille, pos, (int64_t)resultat->psram_octets);
        pos = ajouter_texte(sortie, taille, pos, " mini=");
        pos = ajouter_entier(sortie, taille, pos, (int64_t)AUTOTEST_PSRAM_MIN_OCTETS);
        pos = ajouter_texte(sortie, taille, pos, " octets (nominal ");
        pos = ajouter_entier(sortie, taille, pos, (int64_t)AUTOTEST_PSRAM_NOMINALE_OCTETS);
        pos = ajouter_texte(sortie, taille, pos, ")");
        break;

    case METH_SD:
        if (l->etat != AUTOTEST_E_ABSENT) {
            pos = ajouter_texte(sortie, taille, pos, " libre=");
            pos = ajouter_entier(sortie, taille, pos, (int64_t)resultat->sd_libre_kio);
            pos = ajouter_texte(sortie, taille, pos, " kio");
        }
        break;

    case METH_RADIO:
    case METH_GNSS:
    default:
        break;
    }
    if (l->bloquant) {
        pos = ajouter_texte(sortie, taille, pos, " BLOQUANT");
    }

    return pos;
}

static void ecrire_oled(const AutotestPlateforme *p, uint8_t ligne, const char *texte)
{
    if (p->oled_ligne != NULL && ligne < AUTOTEST_OLED_LIGNES) {
        p->oled_ligne(p->contexte, ligne, texte);
    }
}

void autotest_afficher(const AutotestPlateforme *plateforme,
                       const AutotestResultat *resultat)
{
    char     tampon[AUTOTEST_OLED_COLONNES + 1u];
    uint32_t pos;
    uint8_t  ligne = 0u;

    if (plateforme == NULL || resultat == NULL) { return; }
    if (plateforme->oled_ligne == NULL) { return; }   /* pas d'ecran : rien a faire */

    if (plateforme->oled_effacer != NULL) { plateforme->oled_effacer(plateforme->contexte); }

    /* --- Ecran dedie : PSRAM absente ------------------------------------- */
    /* ⚠️ Ce cas a son propre ecran parce qu'il n'accuse PAS le materiel : il
       accuse le `memory_type` de compilation. Sans PSRAM, le tampon de log est
       impossible : il faut le dire tres fort, pas continuer.

       ⚠️ CE TEXTE DISAIT « T-Beam = qio_opi » ET IL ENVOYAIT DANS LE MUR.
       La carte a ete flashee le 5 aout avec `qio_opi` et l'ESP-IDF a repondu
       « PSRAM ID read error: 0x00000000, PSRAM chip not found ». La PSRAM de
       cette carte est QUAD, pas octale : platformio.ini porte `qio_qspi`
       depuis, et materiel-verifie.md §6 acte la correction. Un ecran de
       diagnostic qui nomme la mauvaise valeur coute plus cher qu'un ecran
       muet — c'est une valeur fausse presentee comme juste, au moment precis
       ou quelqu'un cherche une reponse.

       ⚠️ SIX LIGNES, PAS SEPT. `AUTOTEST_OLED_LIGNES` vaut 6 et `ecrire_oled`
       ignore en silence tout indice superieur : la version precedente ecrivait
       en ligne 6 et « ARMEMENT REFUSE » — la seule consequence operationnelle
       de l'ecran — n'etait JAMAIS affichee. La ligne sacrifiee est
       « Pre-declench. perdu », que « Tampon log IMPOSSIBLE » implique deja. */
    if (resultat->psram_octets == 0u &&
        resultat->lignes[AUTOTEST_V_PSRAM].etat != AUTOTEST_E_OK) {

        ecrire_oled(plateforme, 0u, "*** DEFAUT A01 ***");
        ecrire_oled(plateforme, 1u, "PSRAM LUE = 0 OCTET");
        ecrire_oled(plateforme, 2u, "Type memoire faux ?");
        ecrire_oled(plateforme, 3u, "T-Beam = qio_qspi");
        ecrire_oled(plateforme, 4u, "Tampon log IMPOSSIBLE");
        ecrire_oled(plateforme, 5u, "ARMEMENT REFUSE");
        return;
    }

    /* --- Ecran de defauts ------------------------------------------------ */
    if (resultat->nb_echecs > 0u) {
        pos = 0u;
        pos = ajouter_texte(tampon, sizeof tampon, pos, "AUTOTEST: ");
        pos = ajouter_entier(tampon, sizeof tampon, pos, (int64_t)resultat->nb_echecs);
        pos = ajouter_texte(tampon, sizeof tampon, pos, " KO");
        ecrire_oled(plateforme, ligne, tampon);
        ligne++;

        /* Les echecs bloquants d'abord : ce sont eux qui immobilisent. */
        for (uint8_t passe = 0u; passe < 2u; ++passe) {
            for (uint8_t i = 0u; i < (uint8_t)AUTOTEST_NB_VERIFICATIONS; ++i) {
                const AutotestLigne *l = &resultat->lignes[i];

                if (l->etat == AUTOTEST_E_OK) { continue; }
                if ((passe == 0u) != l->bloquant) { continue; }
                if (ligne >= AUTOTEST_OLED_LIGNES - 1u) { break; }

                pos = 0u;
                pos = ajouter_texte(tampon, sizeof tampon, pos, l->code);
                pos = ajouter_texte(tampon, sizeof tampon, pos, " ");
                pos = ajouter_texte(tampon, sizeof tampon, pos, l->nom);
                pos = aligner(tampon, sizeof tampon, pos, 12u);
                pos = ajouter_texte(tampon, sizeof tampon, pos, etat_abrege(l->etat));
                ecrire_oled(plateforme, ligne, tampon);
                ligne++;
            }
        }

        ecrire_oled(plateforme, (uint8_t)(AUTOTEST_OLED_LIGNES - 1u),
                    resultat->armement_autorise ? "ARMEMENT OK (degrade)"
                                                : "ARMEMENT REFUSE");
        return;
    }

    /* --- Ecran nominal --------------------------------------------------- */
    ecrire_oled(plateforme, 0u, "AUTOTEST OK");

    pos = 0u;
    pos = ajouter_texte(tampon, sizeof tampon, pos, "sources ");
    pos = ajouter_hex(tampon, sizeof tampon, pos, resultat->sources_presentes, 4u);
    ecrire_oled(plateforme, 1u, tampon);

    pos = 0u;
    pos = ajouter_texte(tampon, sizeof tampon, pos, "PSRAM ");
    pos = ajouter_entier(tampon, sizeof tampon, pos, (int64_t)resultat->psram_octets);
    pos = ajouter_texte(tampon, sizeof tampon, pos, " o");
    ecrire_oled(plateforme, 2u, tampon);

    pos = 0u;
    pos = ajouter_texte(tampon, sizeof tampon, pos, "SD libre ");
    pos = ajouter_entier(tampon, sizeof tampon, pos, (int64_t)(resultat->sd_libre_kio / 1024u));
    pos = ajouter_texte(tampon, sizeof tampon, pos, " Mio");
    ecrire_oled(plateforme, 3u, tampon);

    /* « r00 » et non « id » : c'est l'ADRESSE DU REGISTRE lu, et la nommer est
       tout le sujet du lot V3 (voir autotest.h, A02). Les deux registres
       tiennent dans les 21 colonnes. */
    pos = 0u;
    pos = ajouter_texte(tampon, sizeof tampon, pos, "IMU r00 ");
    pos = ajouter_hex(tampon, sizeof tampon, pos, resultat->qmi8658_id_lu, 2u);
    if (resultat->qmi8658_revision_lisible) {
        pos = ajouter_texte(tampon, sizeof tampon, pos, " r01 ");
        pos = ajouter_hex(tampon, sizeof tampon, pos, resultat->qmi8658_revision_lue, 2u);
    }
    ecrire_oled(plateforme, 4u, tampon);

    /* ⚠️ LA LIGNE « duree » A ETE SUPPRIMEE, ELLE N'A JAMAIS ETE AFFICHEE.
       Elle etait ecrite en ligne 5, puis le verdict d'armement — ecrit lui
       aussi en ligne AUTOTEST_OLED_LIGNES - 1, c'est-a-dire 5 — l'ecrasait
       immediatement. Un ecran a six lignes en portait sept. La duree reste
       dans `resultat->duree_us` et part sur la console ; le verdict, lui, est
       la seule information de cet ecran qui commande une action. */
    ecrire_oled(plateforme, (uint8_t)(AUTOTEST_OLED_LIGNES - 1u), "ARMEMENT OK");
}

/* ===========================================================================
 *  5. Journalisation
 * ========================================================================= */

bool autotest_remplir_evenement(const AutotestResultat *resultat,
                                uint32_t t0_us, AircEvenement *evenement)
{
    if (resultat == NULL || evenement == NULL) { return false; }
    if (resultat->nb_echecs == 0u) { return false; }

    uint32_t masque_echecs = 0u;
    for (uint8_t i = 0u; i < (uint8_t)AUTOTEST_NB_VERIFICATIONS; ++i) {
        if (resultat->lignes[i].etat != AUTOTEST_E_OK) {
            masque_echecs |= (uint32_t)1u << i;
        }
    }

    memset(evenement, 0, sizeof *evenement);
    evenement->t0_us = t0_us;
    evenement->type  = (uint8_t)AIRC_EVT_DEFAUT_SYS;
    /* 3 = warning, 2 = caution : un defaut bloquant immobilise la voiture, un
       defaut non bloquant desactive une analyse. Les deux se journalisent. */
    evenement->gravite = (resultat->nb_echecs_bloquants > 0u) ? 3u : 2u;
    evenement->drapeaux_qualite =
        (resultat->sources_presentes == 0u) ? AIRC_Q_SOURCE_ABSENTE : AIRC_Q_OK;

    /* CDC EF-410 — on journalise les valeurs qui ont declenche la detection,
       pour qu'elle puisse etre rejugee apres coup sans refaire de run. */
    evenement->valeur_a = (int32_t)masque_echecs;
    evenement->valeur_b = (int32_t)resultat->sources_presentes;
    evenement->seuil    = (int32_t)resultat->nb_echecs_bloquants;

    return true;
}
