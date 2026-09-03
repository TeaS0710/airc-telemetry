/* ===========================================================================
 *  AI_RC — banc de l'auto-test de demarrage, SANS CARTE
 *
 *  ---------------------------------------------------------------------------
 *  POURQUOI CE FICHIER EXISTE
 *  ---------------------------------------------------------------------------
 *
 *  `autotest.cpp` decide si la voiture a le droit d'etre armee. C'est le seul
 *  module du vehicule dont un verdict FAUX ne se voit nulle part : un « OK »
 *  imprudent laisse partir un run qui ne produira rien, un « BLOQUANT »
 *  imprudent immobilise une carte saine. Les deux se sont produits :
 *
 *    · A01, le 6 aout 2026 : `lu=8386279 attendu=8388608`, comparaison par
 *      EGALITE STRICTE. La PSRAM fonctionnait, le tampon s'allouait, les 10 s
 *      de pre-declenchement etaient garanties — et l'armement etait refuse. Un
 *      faux bloquant, c'est-a-dire une valeur fausse presentee comme juste.
 *
 *    · A02, le meme jour : la constante attendue vaut 0x7C, qui est un
 *      REVISION_ID (registre 0x01), alors que la primitive lit le WHO_AM_I
 *      (registre 0x00). L'auto-test comparait deux grandeurs differentes.
 *
 *  ⚠️ AUCUN TEST NE GARDAIT CE FICHIER JUSQU'AU LOT V3. C'est ce qui a permis
 *  aux deux defauts de vivre : ils sont invisibles a la compilation, invisibles
 *  au fuzzing, et ils ne se voient sur silicium qu'a condition d'avoir la carte
 *  sous la main et de savoir ce qu'on cherche.
 *
 *  `autotest.cpp` ne parle a aucun peripherique — tous ses acces materiels
 *  passent par `AutotestPlateforme` (autotest.h). Il se compile et se verifie
 *  donc integralement sur PC. C'est ce que ce banc exploite : chaque cas est
 *  une plateforme fabriquee, et le verdict est compare a ce qu'il DOIT valoir.
 *
 *  ---------------------------------------------------------------------------
 *  COMPILATION ET EXECUTION
 *  ---------------------------------------------------------------------------
 *    cd firmware/vehicule/tests
 *    g++ -std=gnu++17 -Wall -Wextra -Wshadow -Wdouble-promotion -Wformat=2 \
 *        -fsanitize=address,undefined -fno-sanitize-recover=all \
 *        -I../src -I../../commun \
 *        ../src/autotest.cpp ../../commun/airc_registre.c \
 *        ../../commun/airc_trames.c ../../commun/airc_crc.c \
 *        test_autotest.cpp -o /tmp/test_autotest && /tmp/test_autotest
 *
 *  ⚠️ Ce banc n'a PAS d'environnement dans `platformio.ini` : ce fichier est
 *     sous le jeton d'un autre lot, et l'inventaire (§4.1) reserve a un lot
 *     ulterieur le passage de l'environnement natif a un balayage des tests
 *     par motif. La ligne ci-dessus est donc la preuve executable du lot V3,
 *     telle quelle.
 * ========================================================================= */

#include "autotest.h"

#include "airc_registre.h"

#include <stdio.h>
#include <string.h>

/* ===========================================================================
 *  0. Echafaudage
 * ========================================================================= */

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

static void verifier_u32(uint32_t obtenu, uint32_t attendu, const char *libelle)
{
    g_verifs++;
    if (obtenu != attendu) {
        g_echecs++;
        printf("  ECHEC : %s — attendu %lu, obtenu %lu\n",
               libelle, (unsigned long)attendu, (unsigned long)obtenu);
    }
}

static void verifier_etat(uint8_t obtenu, uint8_t attendu, const char *libelle)
{
    g_verifs++;
    if (obtenu != attendu) {
        g_echecs++;
        printf("  ECHEC : %s — attendu %s, obtenu %s\n",
               libelle, autotest_libelle_etat(attendu), autotest_libelle_etat(obtenu));
    }
}

/* ---------------------------------------------------------------------------
 *  Le faux materiel. Une seule structure, chaque champ etant ce que la carte
 *  « repondrait ». Les cas de test la modifient et rien d'autre.
 * ------------------------------------------------------------------------- */
typedef struct {
    uint32_t psram_octets;
    bool     i2c_repond;          /* toutes adresses, tous bus              */
    uint8_t  qmi_r00;             /* registre 0x00, WHO_AM_I                */
    uint8_t  qmi_r01;             /* registre 0x01, REVISION_ID             */
    bool     qmi_r00_lisible;     /* false = l'echange SPI n'aboutit pas    */
    bool     qmi_r01_lisible;
    bool     sd_montee;
    bool     sd_inscriptible;
    uint32_t sd_libre_kio;
    bool     radio_repond;
    bool     gnss_repond;
    uint64_t horloge_us;

    /* Trace de l'affichage : ce que l'OLED aurait recu. */
    char     oled[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1u];
    bool     oled_ecrite[AUTOTEST_OLED_LIGNES];
    unsigned oled_hors_ecran;     /* lignes demandees au-dela de l'ecran    */
    unsigned oled_effacements;
} FauxMateriel;

static bool f_i2c(void *ctx, uint8_t bus, uint8_t adresse)
{
    (void)bus; (void)adresse;
    return ((FauxMateriel *)ctx)->i2c_repond;
}

static bool f_qmi_id(void *ctx, uint8_t *id)
{
    FauxMateriel *m = (FauxMateriel *)ctx;
    if (!m->qmi_r00_lisible) { return false; }
    *id = m->qmi_r00;
    return true;
}

static bool f_qmi_rev(void *ctx, uint8_t *rev)
{
    FauxMateriel *m = (FauxMateriel *)ctx;
    if (!m->qmi_r01_lisible) { return false; }
    *rev = m->qmi_r01;
    return true;
}

static uint32_t f_psram(void *ctx)     { return ((FauxMateriel *)ctx)->psram_octets; }
static bool     f_sd_monter(void *ctx) { return ((FauxMateriel *)ctx)->sd_montee; }
static bool     f_sd_ecrire(void *ctx) { return ((FauxMateriel *)ctx)->sd_inscriptible; }
static uint32_t f_sd_libre(void *ctx)  { return ((FauxMateriel *)ctx)->sd_libre_kio; }
static bool     f_radio(void *ctx)     { return ((FauxMateriel *)ctx)->radio_repond; }
static bool     f_gnss(void *ctx)      { return ((FauxMateriel *)ctx)->gnss_repond; }

static uint64_t f_horloge(void *ctx)
{
    FauxMateriel *m = (FauxMateriel *)ctx;
    m->horloge_us += 1000u;          /* chaque appel avance de 1 ms */
    return m->horloge_us;
}

/* ⚠️ CE FAUX N'ABSORBE RIEN : il COMPTE les depassements.
   `ecrire_oled` d'autotest.cpp filtre deja en amont — il ignore EN SILENCE
   toute ligne >= AUTOTEST_OLED_LIGNES, et c'est precisement ce silence qui a
   fait disparaitre « ARMEMENT REFUSE » de l'ecran A01. Le compteur ci-dessous
   n'attrapera donc pas ce cas-la (rien ne parvient jusqu'ici) : c'est
   l'ABSENCE du texte attendu qui le trahit, et test_ecran_psram_zero verifie
   les deux. Le compteur reste utile si le filtre d'autotest.cpp disparaissait
   un jour — auquel cas le defaut deviendrait un debordement de tableau. */
static void f_oled_ligne(void *ctx, uint8_t ligne, const char *texte)
{
    FauxMateriel *m = (FauxMateriel *)ctx;
    if (ligne >= AUTOTEST_OLED_LIGNES) { m->oled_hors_ecran++; return; }
    snprintf(m->oled[ligne], sizeof m->oled[ligne], "%s", texte);
    m->oled_ecrite[ligne] = true;
}

static void f_oled_effacer(void *ctx)
{
    FauxMateriel *m = (FauxMateriel *)ctx;
    memset(m->oled, 0, sizeof m->oled);
    memset(m->oled_ecrite, 0, sizeof m->oled_ecrite);
    m->oled_effacements++;
}

/* Carte parfaitement saine, telle qu'elle doit se presenter au stand. */
static void materiel_nominal(FauxMateriel *m)
{
    memset(m, 0, sizeof *m);
    m->psram_octets    = AUTOTEST_PSRAM_NOMINALE_OCTETS;
    m->i2c_repond      = true;
    /* ⚠️ La valeur attendue AUJOURD'HUI, pas celle de la fiche : ce banc
       decrit le code tel qu'il est, pas tel qu'on voudrait qu'il soit. */
    m->qmi_r00         = AUTOTEST_QMI8658_ID_ATTENDU;
    /* ⚠️ REVISION_C ET NON REVISION_A, ET CE N'EST PAS UN DETAIL DE BANC.
       `AUTOTEST_QMI8658_ID_ATTENDU` vaut 0x7C, qui est AUSSI la valeur de
       REVISION_A : la carte « nominale » de ce banc rendait donc le MEME octet
       aux registres 0x00 et 0x01. Aucun QMI8658 ne peut faire cela — WHO_AM_I
       et REVISION_ID different sur toute variante — et c'est justement le
       nouveau controle « r00 = r01 » qui l'a fait apparaitre.
       La collision est une consequence directe du fait que la constante
       attendue est un REVISION_ID (voir autotest.h, A02) : tant qu'elle n'aura
       pas ete alignee sur 0x05 PAR UNE MESURE, la seule facon de decrire une
       carte coherente est de donner a r01 l'autre revision de fiche. */
    m->qmi_r01         = AUTOTEST_QMI8658_REVISION_C;
    m->qmi_r00_lisible = true;
    m->qmi_r01_lisible = true;
    m->sd_montee       = true;
    m->sd_inscriptible = true;
    m->sd_libre_kio    = 20u * 1024u * 1024u;
    m->radio_repond    = true;
    m->gnss_repond     = true;
}

static void plateforme_complete(AutotestPlateforme *p, FauxMateriel *m)
{
    memset(p, 0, sizeof *p);
    p->contexte            = m;
    p->i2c_present         = f_i2c;
    p->qmi8658_identifiant = f_qmi_id;
    p->qmi8658_revision    = f_qmi_rev;
    p->psram_octets        = f_psram;
    p->sd_monter           = f_sd_monter;
    p->sd_test_ecriture    = f_sd_ecrire;
    p->sd_libre_kio        = f_sd_libre;
    p->radio_repond        = f_radio;
    p->gnss_repond         = f_gnss;
    p->oled_ligne          = f_oled_ligne;
    p->oled_effacer        = f_oled_effacer;
    p->horloge_us          = f_horloge;
}

/* ===========================================================================
 *  1. A01 — LE SEUIL PSRAM EST UN PLANCHER, PAS UNE EGALITE
 * ========================================================================= */

/* Rend l'etat de la ligne A01 pour une taille de PSRAM donnee. */
static uint8_t etat_psram_pour(uint32_t octets, AutotestResultat *r)
{
    FauxMateriel       m;
    AutotestPlateforme p;
    materiel_nominal(&m);
    m.psram_octets = octets;
    plateforme_complete(&p, &m);
    (void)autotest_executer(&p, r);
    return r->lignes[AUTOTEST_V_PSRAM].etat;
}

static void test_a01_seuil(void)
{
    AutotestResultat r;

    printf("A01 — le seuil PSRAM\n");

    /* La decision Q3, verifiee sur la constante elle-meme : si quelqu'un
       deplace le plancher, ce banc le dit avant le silicium. */
    verifier_u32(AUTOTEST_PSRAM_NOMINALE_OCTETS, 8388608u, "nominal = 8 Mio");
    verifier_u32(AUTOTEST_PSRAM_MIN_OCTETS, 8323072u,
                 "plancher Q3 = 8 Mio - 64 Kio = 8323072");

    /* ⚠️ LE TEMOIN DE NON-REGRESSION DU 6 AOUT. Cette valeur exacte est celle
       que la carte a rendue, PSRAM saine, tampon alloue, 10 s garanties. Elle
       DOIT passer. Si ce cas repasse un jour au rouge, c'est le faux bloquant
       A01 qui est revenu. */
    verifier_etat(etat_psram_pour(8386279u, &r), AUTOTEST_E_OK,
                  "lu=8386279 (releve du 6 aout, carte saine) accepte");
    verifier(r.armement_autorise,
             "lu=8386279 : l'armement n'est plus refuse par A01");

    verifier_etat(etat_psram_pour(AUTOTEST_PSRAM_NOMINALE_OCTETS, &r),
                  AUTOTEST_E_OK, "lu = nominal exact accepte");

    /* Les deux cotes du plancher, au bit pres. C'est la seule facon de savoir
       que le critere est bien « >= » et pas « > ». */
    verifier_etat(etat_psram_pour(AUTOTEST_PSRAM_MIN_OCTETS, &r),
                  AUTOTEST_E_OK, "lu = plancher exact accepte (critere >=)");
    verifier_etat(etat_psram_pour(AUTOTEST_PSRAM_MIN_OCTETS - 1u, &r),
                  AUTOTEST_E_INATTENDU, "lu = plancher - 1 refuse");

    /* ⚠️ CE QUE LE CRITERE DOIT TOUJOURS SAVOIR REFUSER. C'est la raison
       d'etre du controle : sans ces deux refus, le relachement de A01 aurait
       remplace un faux bloquant par un vrai silence. */
    verifier_etat(etat_psram_pour(0u, &r), AUTOTEST_E_INATTENDU,
                  "PSRAM a ZERO refusee (type memoire de compilation faux)");
    verifier_etat(etat_psram_pour(2u * 1024u * 1024u, &r), AUTOTEST_E_INATTENDU,
                  "PSRAM de 2 Mo au lieu de 8 refusee");
    verifier_etat(etat_psram_pour(4u * 1024u * 1024u, &r), AUTOTEST_E_INATTENDU,
                  "PSRAM de 4 Mo au lieu de 8 refusee");

    /* Une PSRAM plus GRANDE ne casse aucun budget : elle passe. */
    verifier_etat(etat_psram_pour(16u * 1024u * 1024u, &r), AUTOTEST_E_OK,
                  "PSRAM de 16 Mo acceptee (aucun budget casse)");

    /* A01 est bloquant : son echec doit refuser l'armement, seul. */
    (void)etat_psram_pour(0u, &r);
    verifier(!r.armement_autorise, "PSRAM a zero : armement REFUSE");
    verifier(r.nb_echecs_bloquants >= 1u, "PSRAM a zero : echec compte bloquant");
    verifier(r.lignes[AUTOTEST_V_PSRAM].bloquant, "A01 porte le drapeau bloquant");

    /* ⚠️ LE CRITERE PUBLIE DOIT ETRE LE CRITERE APPLIQUE. `valeur_attendue`
       part dans la ligne de journal et dans l'evenement de defaut : annoncer
       le nominal sous un critere de plancher serait afficher un seuil qu'on
       n'utilise pas. */
    verifier_u32((uint32_t)r.lignes[AUTOTEST_V_PSRAM].valeur_attendue,
                 AUTOTEST_PSRAM_MIN_OCTETS,
                 "A01 publie le PLANCHER, pas le nominal");
    verifier_u32((uint32_t)r.lignes[AUTOTEST_V_PSRAM].valeur_lue, 0u,
                 "A01 publie la valeur LUE");
}

static void test_a01_non_teste(void)
{
    FauxMateriel       m;
    AutotestPlateforme p;
    AutotestResultat   r;

    printf("A01 — primitive absente\n");

    materiel_nominal(&m);
    plateforme_complete(&p, &m);
    p.psram_octets = NULL;
    (void)autotest_executer(&p, &r);

    /* Une verification IMPOSSIBLE n'est pas une verification reussie. */
    verifier_etat(r.lignes[AUTOTEST_V_PSRAM].etat, AUTOTEST_E_NON_TESTE,
                  "psram_octets = NULL -> NON TESTE, jamais OK");
    verifier(!r.armement_autorise, "psram_octets = NULL : armement REFUSE");
    verifier_u32(r.psram_octets, 0u, "aucune valeur inventee quand rien n'est lu");
}

/* ===========================================================================
 *  2. A02 — L'IDENTITE DE LA CENTRALE
 *
 *  ⚠️ CE QUE CE BLOC NE FAIT PAS : conclure sur 0x3E. La table des lectures
 *  ([diag imu] au demarrage) n'a pas encore ete capturee, et la constante
 *  attendue n'a donc pas ete relachee par le lot V3. Ce banc verrouille l'etat
 *  EXACT du code d'aujourd'hui, y compris son verdict rouge, de sorte que le
 *  jour ou la constante changera, ce fichier oblige a dire laquelle et
 *  pourquoi.
 * ========================================================================= */

/* Miroir binaire d'un octet — l'operation qui explique enfin 0x3E. */
static uint8_t miroir_octet(uint8_t v)
{
    uint8_t r = 0u;
    for (uint8_t i = 0u; i < 8u; ++i) {
        r = (uint8_t)((r << 1) | (uint8_t)((v >> i) & 1u));
    }
    return r;
}

static uint8_t etat_imu_pour(uint8_t r00, uint8_t r01, AutotestResultat *r)
{
    FauxMateriel       m;
    AutotestPlateforme p;
    materiel_nominal(&m);
    m.qmi_r00 = r00;
    m.qmi_r01 = r01;
    plateforme_complete(&p, &m);
    (void)autotest_executer(&p, r);
    return r->lignes[AUTOTEST_V_QMI8658].etat;
}

static void test_a02_verdict(void)
{
    AutotestResultat r;

    printf("A02 — identite de la centrale\n");

    /* Les faits de fiche, figes ici pour qu'ils ne se perdent pas. */
    verifier_u32(AUTOTEST_QMI8658_REG_WHO_AM_I, 0x00u, "WHO_AM_I = registre 0x00");
    verifier_u32(AUTOTEST_QMI8658_REG_REVISION, 0x01u, "REVISION_ID = registre 0x01");
    verifier_u32(AUTOTEST_QMI8658_WHO_AM_I_FICHE, 0x05u, "fiche QST : WHO_AM_I = 0x05");
    verifier_u32(AUTOTEST_QMI8658_REVISION_A, 0x7Cu, "fiche QST : revision A = 0x7C");
    verifier_u32(AUTOTEST_QMI8658_REVISION_C, 0x79u, "fiche QST : revision C = 0x79");

    /* ⚠️ LA PREUVE QUE 0x7C NE PEUT PAS ETRE UN CONTROLE D'IDENTITE : deux
       valeurs legitimes pour la meme puce. Un controle qui doit accepter deux
       valeurs differentes ne controle rien. */
    verifier(AUTOTEST_QMI8658_REVISION_A != AUTOTEST_QMI8658_REVISION_C,
             "la revision a plusieurs valeurs legitimes : inutilisable comme identite");

    /* ⚠️ LA CONSTANTE EST RELACHEE — 1er septembre 2026, ET LE BANC A FAIT SON
       TRAVAIL. Il disait : « si quelqu'un la change, ce test tombe et il
       faudra dire pourquoi — c'est exactement l'effet recherche. » Il est
       tombe, et voici pourquoi.
       La mesure existe desormais : en LSB d'abord (MODE0 comme MODE3), le
       composant rend r00 = 0x05 et r01 = 0x7C, les deux valeurs exactes de la
       fiche QST. Le firmware lui parlait MSB d'abord ; 0x3E etait le MIROIR
       binaire de 0x7C. La comparaison porte maintenant sur un WHO_AM_I, ce que
       tout ce bloc reclamait depuis le debut. */
    verifier_u32(AUTOTEST_QMI8658_ID_ATTENDU, 0x05u,
                 "constante attendue RELACHEE a 0x05 par la mesure du 1er sept.");

    /* Le releve du 6 aout. Il DOIT rester rouge tant que rien n'est explique. */
    verifier_etat(etat_imu_pour(0x3Eu, 0x7Cu, &r), AUTOTEST_E_INATTENDU,
                  "r00=0x3E (releve du 6 aout) refuse");
    verifier(!r.armement_autorise, "r00=0x3E : armement REFUSE");
    verifier(r.lignes[AUTOTEST_V_QMI8658].bloquant, "A02 porte le drapeau bloquant");

    /* ⚠️ 0x3E == 0x7C >> 1. Le banc constate le fait arithmetique ET refuse
       d'en tirer un verdict : les deux octets restent distincts pour
       l'auto-test, et c'est bien ainsi. Un banc qui aurait accepte « la moitie
       de la valeur attendue » aurait fige la coincidence en regle. */
    /* ⚠️ LA BONNE RELATION N'ETAIT PAS LE DECALAGE, C'ETAIT LE MIROIR.
       « 0x3E == 0x7C >> 1 » etait vrai et a coute un mois : un decalage d'un
       bit oriente vers une phase d'horloge, et c'est la qu'on a cherche. La
       relation qui portait la cause est l'autre — 0x3E est le MIROIR binaire
       de 0x7C — et un miroir d'octet entier ne peut venir que de l'ORDRE DES
       BITS. Les deux sont vraies ; une seule menait quelque part. */
    verifier(0x3Eu == (0x7Cu >> 1),
             "0x3E est aussi 0x7C decale d'un bit — piste morte, gardee comme telle");
    verifier(0x3Eu == miroir_octet(0x7Cu),
             "LA relation qui portait la cause : 0x3E est le MIROIR de 0x7C");
    verifier(etat_imu_pour(0x3Eu, 0x7Cu, &r) != AUTOTEST_E_OK,
             "l'octet miroir n'est PAS accepte comme identite");

    /* Le WHO_AM_I de la fiche echoue lui aussi aujourd'hui, et c'est la
       demonstration que le defaut n'est pas « la carte repond mal » mais
       « on compare deux registres differents ». */
    /* ⚠️ ET C'EST DESORMAIS L'INVERSE QUI DOIT ETRE VRAI. Ce banc verifiait que
       le WHO_AM_I de la fiche etait REFUSE : il documentait le defaut B2 comme
       un comportement attendu. B2 est ferme — 0x05 au registre 0x00 EST
       l'identite, et l'auto-test doit l'accepter. */
    verifier_etat(etat_imu_pour(AUTOTEST_QMI8658_WHO_AM_I_FICHE,
                                AUTOTEST_QMI8658_REVISION_A, &r),
                  AUTOTEST_E_OK,
                  "r00=0x05 (fiche QST) est ACCEPTE : defaut B2 ferme");

    /* La valeur attendue passe, evidemment — c'est le cas nominal du code
       actuel, et il sert de reference.
       ⚠️ r01 = REVISION_C : voir `materiel_nominal`. Avec REVISION_A les deux
       registres rendraient le meme octet, ce qu'aucun QMI8658 ne fait. */
    verifier_etat(etat_imu_pour(AUTOTEST_QMI8658_ID_ATTENDU,
                                AUTOTEST_QMI8658_REVISION_C, &r),
                  AUTOTEST_E_OK, "r00 = valeur attendue accepte");
    verifier(r.armement_autorise, "carte nominale : armement AUTORISE");
}

/* ---------------------------------------------------------------------------
 *  2bis. r00 = r01 — LA MESURE REELLE DU 6 AOUT, ET CE QU'ELLE COMMANDE
 *
 *  ⚠️ Ce bloc est la preuve executable du lot A02.
 *
 *  La table capturee le 6 aout donne r00 = r01 = 0x3E dans les DOUZE
 *  conditions. Le registre 0x00 porte WHO_AM_I et le registre 0x01 porte
 *  REVISION_ID ; ces deux valeurs sont differentes sur toute variante du
 *  QMI8658. Deux registres distincts qui rendent le meme octet ne disent donc
 *  pas « identite inattendue », ils disent « l'adresse emise n'a pas ete prise
 *  en compte ».
 *
 *  Ce que ces cas verrouillent :
 *    · le verdict devient ABSENT et non INATTENDU — le depannage est envoye
 *      vers l'alimentation, la selection et le cablage, pas vers la reference ;
 *    · il reste BLOQUANT : rien n'est relache ;
 *    · deux registres qui DIFFERENT restent juges sur l'identite, comme avant ;
 *    · la ligne de journal cesse d'annoncer une comparaison qui n'a pas eu lieu.
 * ------------------------------------------------------------------------- */
static void test_a02_deux_registres_egaux(void)
{
    AutotestResultat r;

    printf("A02 — deux registres egaux : personne ne repond\n");

    /* ⚠️ LE FAIT DE FICHE QUI AUTORISE TOUT CE BLOC. Si WHO_AM_I pouvait valoir
       la meme chose que REVISION_ID, l'egalite des deux octets serait un etat
       legitime et ce controle serait faux. Il ne l'est pas, et on le prouve
       ici plutot que de le supposer. */
    verifier(AUTOTEST_QMI8658_WHO_AM_I_FICHE != AUTOTEST_QMI8658_REVISION_A,
             "fiche : WHO_AM_I (0x05) != REVISION_ID variante A (0x7C)");
    verifier(AUTOTEST_QMI8658_WHO_AM_I_FICHE != AUTOTEST_QMI8658_REVISION_C,
             "fiche : WHO_AM_I (0x05) != REVISION_ID variante C (0x79)");

    /* LA MESURE DU 6 AOUT, telle qu'elle a ete capturee : 0x3E aux DEUX
       registres. C'est le cas qui doit changer de verdict. */
    verifier_etat(etat_imu_pour(0x3Eu, 0x3Eu, &r), AUTOTEST_E_ABSENT,
                  "r00=r01=0x3E (mesure du 6 aout) -> ABSENT, pas INATTENDU");
    verifier(r.lignes[AUTOTEST_V_QMI8658].bloquant,
             "r00=r01 : le verdict reste BLOQUANT — rien n'est relache");
    verifier(!r.armement_autorise, "r00=r01 : armement REFUSE");
    /* Les deux octets restent RAPPORTES tels quels : c'est sur eux que la
       conclusion repose, ils ne doivent pas disparaitre du releve. */
    verifier_u32(r.qmi8658_id_lu, 0x3Eu, "r00 reste rapporte tel quel");
    verifier_u32(r.qmi8658_revision_lue, 0x3Eu, "r01 reste rapporte tel quel");

    /* ⚠️ LE CONTROLE NE DEPEND PAS DE LA VALEUR 0x3E. Une ligne muette a 0x00
       et une ligne collee a 0xFF sont le meme defaut, et doivent rendre le meme
       verdict — sinon on aurait fige un octet particulier en regle. */
    verifier_etat(etat_imu_pour(0x00u, 0x00u, &r), AUTOTEST_E_ABSENT,
                  "r00=r01=0x00 (ligne muette) -> ABSENT");
    verifier_etat(etat_imu_pour(0xFFu, 0xFFu, &r), AUTOTEST_E_ABSENT,
                  "r00=r01=0xFF (ligne collee haut) -> ABSENT");
    /* Et meme quand l'octet commun EST la valeur attendue : si les deux
       registres le rendent, aucune adresse n'a ete prise en compte, et un
       « OK » serait un armement accorde sur une lecture qui n'a pas eu lieu.
       C'est le cas le plus dangereux de tous, et c'est celui-la que ce controle
       existe pour attraper. */
    verifier_etat(etat_imu_pour(AUTOTEST_QMI8658_ID_ATTENDU,
                                AUTOTEST_QMI8658_ID_ATTENDU, &r),
                  AUTOTEST_E_ABSENT,
                  "r00=r01=valeur attendue -> ABSENT : aucun armement sur une "
                  "lecture qui n'a pas eu lieu");

    /* Deux registres qui DIFFERENT : le controle ne s'applique pas, et le
       verdict d'identite reprend la main, inchange. */
    verifier_etat(etat_imu_pour(0x3Eu, 0x7Cu, &r), AUTOTEST_E_INATTENDU,
                  "r00 != r01 : le verdict d'identite reprend la main");
    verifier_etat(etat_imu_pour(AUTOTEST_QMI8658_ID_ATTENDU,
                                AUTOTEST_QMI8658_REVISION_C, &r),
                  AUTOTEST_E_OK,
                  "r00 != r01 et r00 = valeur attendue : toujours OK");
}

static bool contient(const char *chaine, const char *motif);   /* §3 */

/* La ligne de journal du cas r00 = r01 : elle ne doit plus annoncer une
 * comparaison, parce qu'il n'y en a pas eu. */
static void test_a02_ligne_deux_registres_egaux(void)
{
    FauxMateriel       m;
    AutotestPlateforme p;
    AutotestResultat   r;
    char               ligne[128];

    printf("A02 — la ligne de journal quand r00 = r01\n");

    materiel_nominal(&m);
    m.psram_octets = 8386279u;
    m.qmi_r00      = 0x3Eu;
    m.qmi_r01      = 0x3Eu;
    plateforme_complete(&p, &m);
    (void)autotest_executer(&p, &r);

    verifier(autotest_ligne_journal(&r, AUTOTEST_V_QMI8658, ligne, sizeof ligne) > 0u,
             "A02 produit une ligne");
    verifier(contient(ligne, "ABSENT"), "A02 : l'etat imprime est ABSENT");
    verifier(contient(ligne, "r00=0x3E"), "A02 : le registre 0x00 reste imprime");
    verifier(contient(ligne, "r01=0x3E"), "A02 : le registre 0x01 reste imprime");
    /* ⚠️ LE POINT DE CE TEST. « compare=r00 attendu=0x7C » sous deux registres
       egaux affirme qu'un identifiant a ete lu et juge. Il ne l'a pas ete. */
    verifier(!contient(ligne, "compare="),
             "A02 : plus aucune annonce de comparaison quand rien n'a repondu");
    verifier(contient(ligne, "aucun reg. adresse"),
             "A02 : la ligne dit ce qui est reellement etabli");
    verifier(contient(ligne, "BLOQUANT"), "A02 : le suffixe BLOQUANT est present");
    /* La ligne doit tenir dans les 128 octets reserves par principal.cpp, et
       surtout ne pas tronquer « BLOQUANT ». */
    verifier(strlen(ligne) < 128u, "A02 : la ligne tient dans le tampon reserve");
}

static void test_a02_registres_rapportes(void)
{
    FauxMateriel       m;
    AutotestPlateforme p;
    AutotestResultat   r;

    printf("A02 — les deux registres sont rapportes\n");

    materiel_nominal(&m);
    m.qmi_r00 = 0x3Eu;
    m.qmi_r01 = 0x7Cu;
    plateforme_complete(&p, &m);
    (void)autotest_executer(&p, &r);

    verifier(r.qmi8658_id_lisible, "registre 0x00 marque lisible");
    verifier_u32(r.qmi8658_id_lu, 0x3Eu, "registre 0x00 rapporte tel quel");
    verifier(r.qmi8658_revision_lisible, "registre 0x01 marque lisible");
    verifier_u32(r.qmi8658_revision_lue, 0x7Cu, "registre 0x01 rapporte tel quel");

    /* ⚠️ LA REVISION N'ENTRE DANS AUCUNE COMPARAISON. Si elle prenait une
       valeur aberrante, le verdict ne doit pas bouger d'un iota : c'est une
       grandeur imprimee, pas un critere. */
    uint8_t etat_ref = r.lignes[AUTOTEST_V_QMI8658].etat;
    m.qmi_r01 = 0xA5u;
    (void)autotest_executer(&p, &r);
    verifier_etat(r.lignes[AUTOTEST_V_QMI8658].etat, etat_ref,
                  "une revision aberrante ne change AUCUN verdict");
    verifier_u32(r.qmi8658_revision_lue, 0xA5u, "et elle est quand meme rapportee");

    /* Primitive de revision absente : tout le reste doit se comporter a
       l'identique. C'est ce qui garantit qu'elle est bien optionnelle. */
    p.qmi8658_revision = NULL;
    (void)autotest_executer(&p, &r);
    verifier(!r.qmi8658_revision_lisible, "revision NULL : rien n'est invente");
    verifier_u32(r.qmi8658_revision_lue, 0u, "revision NULL : octet laisse a zero");
    verifier_etat(r.lignes[AUTOTEST_V_QMI8658].etat, etat_ref,
                  "revision NULL : verdict A02 inchange");

    /* Registre 0x00 illisible : ABSENT, et surtout pas INATTENDU — la nuance
       oriente le depannage vers le cablage plutot que vers la reference. */
    m.qmi_r00_lisible = false;
    plateforme_complete(&p, &m);
    (void)autotest_executer(&p, &r);
    verifier_etat(r.lignes[AUTOTEST_V_QMI8658].etat, AUTOTEST_E_ABSENT,
                  "echange SPI impossible -> ABSENT");
    verifier(!r.qmi8658_id_lisible, "registre 0x00 illisible : aucun octet invente");
    /* ⚠️ La revision est lue MEME quand le registre 0x00 ne repond pas : c'est
       le cas ou la capture en a le plus besoin (un seul des deux registres
       muet oriente vers un probleme de registre, pas de bus). */
    verifier(r.qmi8658_revision_lisible,
             "registre 0x01 lu meme quand le registre 0x00 ne repond pas");

    /* Primitive d'identite absente : NON TESTE, donc bloquant. */
    p.qmi8658_identifiant = NULL;
    (void)autotest_executer(&p, &r);
    verifier_etat(r.lignes[AUTOTEST_V_QMI8658].etat, AUTOTEST_E_NON_TESTE,
                  "qmi8658_identifiant = NULL -> NON TESTE");
    verifier(!r.armement_autorise, "qmi8658_identifiant = NULL : armement REFUSE");
}

/* ===========================================================================
 *  3. LA LIGNE DE JOURNAL — c'est elle qui sera cherchee dans la capture
 * ========================================================================= */

static bool contient(const char *chaine, const char *motif)
{
    return strstr(chaine, motif) != NULL;
}

static void test_ligne_journal(void)
{
    FauxMateriel       m;
    AutotestPlateforme p;
    AutotestResultat   r;
    char               ligne[128];

    printf("Ligne de journal\n");

    /* Le cas exact du 6 aout, tel qu'il se relira dans la capture. */
    materiel_nominal(&m);
    m.psram_octets = 8386279u;
    m.qmi_r00      = 0x3Eu;
    m.qmi_r01      = 0x7Cu;
    plateforme_complete(&p, &m);
    (void)autotest_executer(&p, &r);

    verifier(autotest_ligne_journal(&r, AUTOTEST_V_PSRAM, ligne, sizeof ligne) > 0u,
             "A01 produit une ligne");
    verifier(contient(ligne, "A01"), "A01 : le code est en tete");
    verifier(contient(ligne, "OK"),  "A01 : verdict OK sur 8386279");
    verifier(contient(ligne, "lu=8386279"), "A01 : la valeur LUE est imprimee");
    /* ⚠️ « mini= » ET PAS « attendu= ». Le mot dit que le critere est un
       plancher. « attendu=8388608 » sous un critere « >= 8323072 » etait un
       critere affiche different du critere applique. */
    verifier(contient(ligne, "mini=8323072"), "A01 : le PLANCHER est imprime");
    verifier(!contient(ligne, "attendu="), "A01 : plus aucun « attendu= » trompeur");
    verifier(contient(ligne, "nominal 8388608"), "A01 : le nominal reste lisible");

    verifier(autotest_ligne_journal(&r, AUTOTEST_V_QMI8658, ligne, sizeof ligne) > 0u,
             "A02 produit une ligne");
    /* ⚠️ LES REGISTRES SONT NOMMES PAR LEUR ADRESSE. « id=0x3E attendu=0x7C »
       ne disait pas quel registre avait ete lu — c'est ce silence qui a permis
       de comparer un WHO_AM_I a une revision pendant deux jours. */
    verifier(contient(ligne, "r00=0x3E"), "A02 : registre 0x00 nomme et imprime");
    verifier(contient(ligne, "r01=0x7C"), "A02 : registre 0x01 nomme et imprime");
    verifier(contient(ligne, "compare=r00"), "A02 : la ligne dit CE QUI est compare");
    /* La valeur comparee suit la constante : elle vaut 0x05 depuis que la
       mesure du 1er septembre l'a relachee. Ce controle porte sur le FAIT que
       la ligne imprime ce a quoi elle compare, pas sur l'octet lui-meme —
       c'est pour cela qu'il est ecrit en fonction de la constante. */
    char attendu_imprime[16];
    snprintf(attendu_imprime, sizeof attendu_imprime, "attendu=0x%02X",
             (unsigned)AUTOTEST_QMI8658_ID_ATTENDU);
    verifier(contient(ligne, attendu_imprime),
             "A02 : la valeur comparee est imprimee");
    verifier(contient(ligne, "BLOQUANT"), "A02 : le suffixe BLOQUANT est present");

    /* ⚠️ LE DIMENSIONNEMENT DU TAMPON EST UN CRITERE, PAS UN DETAIL.
       `autotest_ligne_journal` tronque au lieu de deborder, et ce qu'elle
       tronque en premier est le mot « BLOQUANT » : la ligne qui explique le
       refus d'armer cesserait de le dire. On verifie donc que TOUTES les
       lignes tiennent dans les 128 octets que principal.cpp reserve. */
    materiel_nominal(&m);
    /* ⚠️ PLANCHER MOINS UN, ET PAS ZERO : c'est le PIRE CAS DE LONGUEUR de
       A01. Le suffixe « BLOQUANT » n'apparait que sur un echec, et la plus
       grande valeur lue qui echoue encore est 8 323 071 — sept chiffres, six
       de plus que « 0 ». Un banc qui aurait teste « lu=0 » aurait mesure une
       ligne de 74 caracteres, conclu que 80 suffisaient, et laisse passer la
       troncature de 80 sur les 81 octets reellement necessaires. */
    m.psram_octets     = AUTOTEST_PSRAM_MIN_OCTETS - 1u;
    m.qmi_r00          = 0x3Eu;
    m.sd_montee        = false;
    m.radio_repond     = false;
    m.gnss_repond      = false;
    m.i2c_repond       = false;
    plateforme_complete(&p, &m);
    (void)autotest_executer(&p, &r);
    for (uint8_t i = 0u; i < (uint8_t)AUTOTEST_NB_VERIFICATIONS; ++i) {
        const uint32_t n = autotest_ligne_journal(&r, i, ligne, sizeof ligne);
        g_verifs++;
        if (n + 1u >= sizeof ligne) {
            g_echecs++;
            printf("  ECHEC : ligne %u saturee (%lu octets pour un tampon de %lu)\n",
                   (unsigned)i, (unsigned long)n, (unsigned long)sizeof ligne);
        }
        if (r.lignes[i].bloquant) {
            verifier(contient(ligne, "BLOQUANT"),
                     "toute ligne bloquante porte le mot BLOQUANT en entier");
        }
    }

    /* ⚠️ LA DEMONSTRATION QUE 128 N'EST PAS DU CONFORT. Sur ce meme pire cas,
       un tampon de 80 octets — la taille que principal.cpp reservait jusqu'au
       lot V3 — perd le dernier caractere, et ce caractere est le « T » de
       BLOQUANT : la ligne qui explique le refus d'armer cesse de le dire.
       C'est une troncature silencieuse, pas un debordement : rien ne plante,
       rien n'avertit, l'information disparait. */
    char ancien[80];
    const uint32_t n80  = autotest_ligne_journal(&r, AUTOTEST_V_PSRAM,
                                                 ancien, sizeof ancien);
    const uint32_t n128 = autotest_ligne_journal(&r, AUTOTEST_V_PSRAM,
                                                 ligne, sizeof ligne);
    verifier_u32(n128, 80u, "pire cas A01 : la ligne fait exactement 80 caracteres");
    verifier(n80 < n128, "tampon de 80 octets : la ligne EST tronquee");
    verifier(!contient(ancien, "BLOQUANT"),
             "tampon de 80 octets : « BLOQUANT » est perdu");
    verifier(contient(ligne, "BLOQUANT"),
             "tampon de 128 octets : « BLOQUANT » est intact");

    /* Un tampon trop court ne doit jamais deborder — la troncature est
       acceptable, l'ecrasement ne l'est pas. ASan surveille le reste. */
    char court[8];
    memset(court, 0x7F, sizeof court);
    const uint32_t n = autotest_ligne_journal(&r, AUTOTEST_V_PSRAM, court, sizeof court);
    verifier(n < sizeof court, "tampon court : ecriture bornee");
    verifier(court[sizeof court - 1u] == '\0' || strlen(court) < sizeof court,
             "tampon court : chaine toujours terminee");

    /* Index hors table : rien, et une chaine vide plutot qu'un reste. */
    memset(ligne, 0x7F, sizeof ligne);
    verifier(autotest_ligne_journal(&r, (uint8_t)AUTOTEST_NB_VERIFICATIONS,
                                    ligne, sizeof ligne) == 0u,
             "index hors table : aucune ligne");
    verifier(ligne[0] == '\0', "index hors table : chaine vidée, pas laissée en l'etat");
}

/* ===========================================================================
 *  4. L'ECRAN — un verdict qu'on n'affiche pas n'existe pas
 * ========================================================================= */

static void test_ecran_psram_zero(void)
{
    FauxMateriel       m;
    AutotestPlateforme p;
    AutotestResultat   r;

    printf("Ecran dedie PSRAM = 0\n");

    materiel_nominal(&m);
    m.psram_octets = 0u;
    plateforme_complete(&p, &m);
    (void)autotest_executer(&p, &r);
    autotest_afficher(&p, &r);

    /* ⚠️ LE DEFAUT QUE CE CAS FERME. L'ecran ecrivait SEPT lignes sur un
       afficheur qui en porte SIX (AUTOTEST_OLED_LIGNES). `ecrire_oled` ignore
       en silence l'indice 6 : « ARMEMENT REFUSE » — la seule ligne de cet
       ecran qui commande une action — n'etait JAMAIS affichee. */
    verifier_u32(m.oled_hors_ecran, 0u,
                 "aucune ligne ecrite au-dela de l'ecran");

    bool armement_dit = false;
    bool qspi_dit     = false;
    bool opi_dit      = false;
    for (uint8_t i = 0u; i < AUTOTEST_OLED_LIGNES; ++i) {
        if (contient(m.oled[i], "ARMEMENT REFUSE")) { armement_dit = true; }
        if (contient(m.oled[i], "qio_qspi"))        { qspi_dit = true; }
        if (contient(m.oled[i], "qio_opi"))         { opi_dit  = true; }
        g_verifs++;
        if (strlen(m.oled[i]) > AUTOTEST_OLED_COLONNES) {
            g_echecs++;
            printf("  ECHEC : ligne OLED %u depasse %u colonnes\n",
                   (unsigned)i, (unsigned)AUTOTEST_OLED_COLONNES);
        }
    }
    verifier(armement_dit, "« ARMEMENT REFUSE » est reellement affiche");

    /* ⚠️ L'ECRAN NOMMAIT LA MAUVAISE VALEUR : « T-Beam = qio_opi ». La carte a
       ete flashee ainsi le 5 aout et l'IDF a repondu « PSRAM chip not found » —
       la PSRAM de cette carte est QUAD. Un ecran de diagnostic qui envoie dans
       le mur coute plus cher qu'un ecran muet : il est consulte au moment
       precis ou quelqu'un cherche une reponse. */
    verifier(qspi_dit, "l'ecran nomme qio_qspi, la valeur qui marche");
    verifier(!opi_dit, "l'ecran ne nomme plus qio_opi, la valeur qui echoue");
}

static void test_ecran_nominal_et_defauts(void)
{
    FauxMateriel       m;
    AutotestPlateforme p;
    AutotestResultat   r;

    printf("Ecrans nominal et defauts\n");

    /* --- nominal --- */
    materiel_nominal(&m);
    plateforme_complete(&p, &m);
    (void)autotest_executer(&p, &r);
    autotest_afficher(&p, &r);

    verifier_u32(m.oled_hors_ecran, 0u, "ecran nominal : rien hors de l'ecran");
    /* ⚠️ Le verdict s'ecrit en derniere ligne. Toute information placee sur
       cette meme ligne serait ecrasee sans que rien ne le signale — c'est ce
       qui arrivait a la ligne « duree ». On verifie que la derniere ligne
       porte bien le verdict et rien d'autre. */
    verifier(contient(m.oled[AUTOTEST_OLED_LIGNES - 1u], "ARMEMENT OK"),
             "ecran nominal : le verdict occupe la derniere ligne");
    bool duree_dite = false;
    for (uint8_t i = 0u; i < AUTOTEST_OLED_LIGNES; ++i) {
        if (contient(m.oled[i], "duree")) { duree_dite = true; }
    }
    verifier(!duree_dite,
             "ecran nominal : plus de ligne « duree » ecrasee par le verdict");
    verifier(contient(m.oled[4], "r00"),
             "ecran nominal : le registre est nomme par son adresse");

    /* --- defauts --- */
    materiel_nominal(&m);
    m.i2c_repond   = false;
    m.sd_montee    = false;
    m.radio_repond = false;
    m.gnss_repond  = false;
    m.qmi_r00      = 0x3Eu;
    plateforme_complete(&p, &m);
    (void)autotest_executer(&p, &r);
    autotest_afficher(&p, &r);

    verifier_u32(m.oled_hors_ecran, 0u, "ecran de defauts : rien hors de l'ecran");
    verifier(contient(m.oled[AUTOTEST_OLED_LIGNES - 1u], "ARMEMENT REFUSE"),
             "ecran de defauts : le refus est affiche");
    for (uint8_t i = 0u; i < AUTOTEST_OLED_LIGNES; ++i) {
        g_verifs++;
        if (strlen(m.oled[i]) > AUTOTEST_OLED_COLONNES) {
            g_echecs++;
            printf("  ECHEC : ligne OLED %u depasse %u colonnes\n",
                   (unsigned)i, (unsigned)AUTOTEST_OLED_COLONNES);
        }
    }

    /* Sans ecran, l'auto-test doit rester silencieux et ne rien casser. */
    p.oled_ligne   = NULL;
    p.oled_effacer = NULL;
    m.oled_effacements = 0u;
    autotest_afficher(&p, &r);
    verifier_u32(m.oled_effacements, 0u, "sans oled_ligne : aucun effet de bord");
}

/* ===========================================================================
 *  5. LE VERDICT D'ARMEMENT ET L'EVENEMENT JOURNALISE
 * ========================================================================= */

/* Bit du masque correspondant a une source, demande au registre lui-meme. */
static uint16_t bit_source(uint8_t id)
{
    const uint8_t ids[1] = { id };
    return airc_registre_masque(ids, 1u);
}

static void test_armement_et_evenement(void)
{
    FauxMateriel       m;
    AutotestPlateforme p;
    AutotestResultat   r;
    AircEvenement      e;

    printf("Armement et evenement de defaut\n");

    /* Aucune plateforme : rien n'est verifiable, donc rien n'est reussi. */
    verifier(!autotest_executer(NULL, &r), "plateforme NULL : armement REFUSE");
    verifier_u32(r.nb_echecs, (uint32_t)AUTOTEST_NB_VERIFICATIONS,
                 "plateforme NULL : tout est en echec");
    verifier_u32(r.sources_presentes, 0u, "plateforme NULL : aucune source");
    verifier(!autotest_armement_autorise(&r), "verdict recalcule : toujours REFUSE");
    verifier(!autotest_armement_autorise(NULL), "resultat NULL : REFUSE");

    /* Carte saine. */
    materiel_nominal(&m);
    plateforme_complete(&p, &m);
    verifier(autotest_executer(&p, &r), "carte saine : armement AUTORISE");
    verifier_u32(r.nb_echecs, 0u, "carte saine : aucun echec");
    verifier(r.duree_us > 0u, "la duree est mesuree");
    verifier(!autotest_remplir_evenement(&r, 0u, &e),
             "aucun defaut : aucun evenement produit");

    /* ⚠️ LE CAS DU 6 AOUT, EN ENTIER — ET AVEC LES DEUX OCTETS REELLEMENT
       CAPTURES. Ce bloc portait `r01 = 0x7C`, qui est la valeur de FICHE et non
       celle du releve : la capture donne 0x3E aux DEUX registres. Un banc qui
       decrit une mesure autrement qu'elle n'a eu lieu est le defaut meme que ce
       projet combat, et il donnait ici le mauvais verdict (INATTENDU au lieu
       d'ABSENT).
       Avant le lot V3 ce cas portait DEUX defauts bloquants ; A01 etait faux.
       Il n'en porte plus qu'un, A02, et il est desormais nomme correctement. */
    materiel_nominal(&m);
    m.psram_octets = 8386279u;
    m.qmi_r00      = 0x3Eu;
    m.qmi_r01      = 0x3Eu;
    plateforme_complete(&p, &m);
    (void)autotest_executer(&p, &r);
    verifier_u32(r.nb_echecs, 1u, "releve du 6 aout : un seul echec, A02");
    verifier_u32(r.nb_echecs_bloquants, 1u, "releve du 6 aout : un seul bloquant");
    verifier_etat(r.lignes[AUTOTEST_V_PSRAM].etat, AUTOTEST_E_OK,
                  "releve du 6 aout : A01 est passe au vert");
    verifier_etat(r.lignes[AUTOTEST_V_QMI8658].etat, AUTOTEST_E_ABSENT,
                  "releve du 6 aout : A02 rouge, et nomme ABSENT — rien ne repond");
    verifier(!r.armement_autorise, "releve du 6 aout : armement encore REFUSE (A02)");

    /* EF-410 : la detection journalise les valeurs qui l'ont declenchee. */
    verifier(autotest_remplir_evenement(&r, 1234u, &e), "un evenement est produit");
    verifier_u32((uint32_t)e.valeur_a, 1u << AUTOTEST_V_QMI8658,
                 "le masque d'echecs designe A02, et lui seul");
    verifier_u32((uint32_t)e.valeur_b, r.sources_presentes,
                 "le masque de sources est journalise");
    verifier_u32((uint32_t)e.seuil, 1u, "le nombre de bloquants est journalise");
    verifier_u32(e.t0_us, 1234u, "l'horodatage est celui fourni");

    /* Le masque de sources : A02 en echec retire l'accelerometre ET le
       gyroscope, ses deux sources.
       ⚠️ Le bit d'une source est son RANG DANS LE REGISTRE, pas son
       identifiant (airc_registre.c, `airc_registre_masque`). On le demande
       donc au registre au lieu de le supposer : supposer ici, c'est se
       tromper de bit et croire verifier quelque chose. */
    verifier((r.sources_presentes & bit_source(AIRC_SRC_ACCEL)) == 0u,
             "A02 en echec : l'accelerometre n'est pas declare present");
    verifier((r.sources_presentes & bit_source(AIRC_SRC_GYRO)) == 0u,
             "A02 en echec : le gyroscope n'est pas declare present");
    verifier((r.sources_presentes & bit_source(AIRC_SRC_GNSS)) != 0u,
             "le GNSS, lui, reste declare present");

    verifier(!autotest_remplir_evenement(NULL, 0u, &e), "resultat NULL : rien");
    verifier(!autotest_remplir_evenement(&r, 0u, NULL), "evenement NULL : rien");
}

/* ===========================================================================
 *  6. Point d'entree
 * ========================================================================= */

int main(void)
{
    printf("=== banc autotest.cpp — vehicule ===\n");

    test_a01_seuil();
    test_a01_non_teste();
    test_a02_verdict();
    test_a02_deux_registres_egaux();
    test_a02_ligne_deux_registres_egaux();
    test_a02_registres_rapportes();
    test_ligne_journal();
    test_ecran_psram_zero();
    test_ecran_nominal_et_defauts();
    test_armement_et_evenement();

    printf("=== %u verifications, %u echecs ===\n", g_verifs, g_echecs);
    return (g_echecs == 0u) ? 0 : 1;
}
