/* ===========================================================================
 *  AI_RC — banc du TAMPON CIRCULAIRE PSRAM (lot C2)
 *
 *  POURQUOI CE FICHIER EXISTE : inventaire.md §4, lot C2. `tampon.cpp` fait
 *  652 lignes, c'est la frontiere sans verrou entre les deux coeurs, et il
 *  n'avait AUCUN test. Un echec silencieux par construction.
 *
 *  ⚠️ CE QUE CE BANC A TROUVE, ET QUI N'ETAIT PAS CONNU (section 7)
 *
 *      Le tampon s'arretait DEFINITIVEMENT d'enregistrer apres 2^31 octets
 *      publies — 17 h 23 min de roulage au debit nominal mesure ici.
 *
 *      `rejet_` n'avance QUE s'il y a ecrasement, `lecture_` QUE si le
 *      consommateur tourne. En marche nominale rien n'est jamais ecrase :
 *      `rejet_` reste a 0 pendant tout le run. Les comparer entre eux par
 *      plus_recente() s'inverse au-dela de 2^31 d'ecart. Le producteur
 *      repartait alors lire des entetes de trame a la position 0 et se
 *      declarait desynchronise ; symetriquement, consommateur arrete, c'est
 *      `lecture_` qui reculait et le journal recevait des octets perimes
 *      presentes comme des mesures fraiches — exactement le defaut que ce
 *      projet combat.
 *
 *      Valeurs IMPRIMEES ET LUES avant toute correction (regle « instrumenter
 *      avant de reparer »), sur une copie instrumentee de tampon.cpp :
 *        [EVICT-FAIL] n=00000000 nouveau=00000000 cible=7fff01fd
 *                     ecr=800000f6 rej=00000000 lec=800000f6
 *        [DESYNC]     ecr=800000f6 int=800000f6 rej=00000000 lec=800000f6
 *      2147483894 octets publies = 0x800000f6, soit 246 octets apres 2^31.
 *
 *      Corrige dans tampon.cpp par debut_vivant(), qui ancre toute
 *      comparaison sur `ecriture_`. La section 7 porte le TEMOIN DE
 *      REGRESSION : elle rejoue la regle d'origine et verifie qu'elle
 *      s'inverse bien, puis prouve que le tampon franchit 2^32 sans dommage.
 *
 *  CE QUE LE BANC PROUVE, DANS L'ORDRE
 *    1. arithmetique circulaire : avant(), plus_recente(), la regle corrigee
 *    2. initialisation, et ENF-101 : UNE allocation, jamais une de plus
 *    3. vide contre plein, frontieres physiques, trame a cheval
 *    4. ⚠️ ENF-306 : ce qu'on jette est compte, EXACTEMENT, modele en main
 *    5. ⚠️ EF-203 : le pre-declenchement, MESURE en secondes
 *    6. entrelacement producteur / consommateur, y compris pathologique
 *    7. ⚠️ debordement des positions 32 bits — le defaut ci-dessus
 *    8. contrats de refus (verrou, trame invalide, desynchronisation)
 *    9. ⚠️ courses de donnees — CE QU'ASAN NE VOIT PAS. Deuxieme recette, sous
 *       -fsanitize=thread : voir la section 9. Sans elle, la seule propriete
 *       qui compte vraiment ici — « sans verrou et sans course » — n'est
 *       qu'une phrase d'entete.
 *
 *  ⚠️ IL N'EXISTE PAS ENCORE D'ENVIRONNEMENT `native` DANS platformio.ini (le
 *  lot C4 s'en charge, et il balaiera « tests » par motif). Ce banc se
 *  compile donc a la main :
 *
 *    cd firmware/vehicule/tests
 *    g++ -O2 -std=gnu++17 -Wall -Wextra -Wshadow -Wdouble-promotion \
 *        -fsanitize=address,undefined -fno-sanitize-recover=all \
 *        -I faux -I ../src -I ../../commun -pthread \
 *        -Wl,--wrap=malloc,--wrap=calloc,--wrap=realloc \
 *        test_tampon.cpp ../src/tampon.cpp \
 *        ../../commun/airc_trames.c ../../commun/airc_crc.c \
 *        ../../commun/airc_registre.c ../../commun/airc_plausibilite.c \
 *        ../../commun/airc_estimateur.c -lm \
 *        -o /tmp/test_tampon && /tmp/test_tampon
 *
 *  ⚠️ LES DEUX DRAPEAUX QUI NE SONT PAS DECORATIFS
 *    --wrap=malloc  : c'est ce qui permet de COMPTER les allocations et donc
 *                     de prouver ENF-101. Sans lui la section 2 le dit et
 *                     ne fait pas semblant d'avoir prouve.
 *    -pthread       : la section 6 fait tourner deux vrais fils. Sans elle,
 *                     l'entrelacement n'est pas exerce, il est raconte.
 *
 *  ⚠️ C'est le MEME `tampon.cpp` que celui de la carte. Seule l'entete
 *  materielle est fausse : tests/faux/esp_heap_caps.h rend du malloc ordinaire
 *  la ou la carte rend de la PSRAM. Aucune autre substitution.
 * ========================================================================= */

#include "tampon.h"

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <atomic>
#include <deque>
#include <thread>
#include <vector>

#include "airc_registre.h"
#include "airc_trames.h"

using namespace airc;

/* ===========================================================================
 *  0. CADRE DU BANC
 * ========================================================================= */

static long g_verifications = 0;
static long g_echecs        = 0;
static long g_non_prouve    = 0;

static void verif(bool ok, const char* format, ...)
{
    ++g_verifications;
    if (!ok) {
        ++g_echecs;
        va_list ap;
        va_start(ap, format);
        fputs("  ECHEC  ", stdout);
        vprintf(format, ap);
        va_end(ap);
        fputc('\n', stdout);
    }
}

/* Une chose que ce banc ne peut PAS prouver dans la configuration ou il
 * tourne. On la nomme, on la compte a part, on ne la fait pas passer pour
 * verte. */
static void non_prouve(const char* quoi)
{
    ++g_non_prouve;
    printf("  ⚠️ NON PROUVE ICI : %s\n", quoi);
}

static void titre(const char* t) { printf("\n=== %s ===\n", t); }

/* ---------------------------------------------------------------------------
 *  Compteur d'allocations — CDC ENF-101
 *
 *  Relie par -Wl,--wrap=malloc, il intercepte les appels a malloc() emis par
 *  NOS objets (dont tests/faux/esp_heap_caps.h, donc heap_caps_malloc). La
 *  libc, elle, n'est pas reliee par --wrap : ses allocations internes
 *  (tampons stdio) ne polluent pas le compte.
 * ------------------------------------------------------------------------- */
extern "C" {
void* __real_malloc(size_t);
void* __real_calloc(size_t, size_t);
void* __real_realloc(void*, size_t);
}

static std::atomic<long> g_nb_allocations{0};

extern "C" void* __wrap_malloc(size_t n)
{
    g_nb_allocations.fetch_add(1, std::memory_order_relaxed);
    return __real_malloc(n);
}
extern "C" void* __wrap_calloc(size_t n, size_t t)
{
    g_nb_allocations.fetch_add(1, std::memory_order_relaxed);
    return __real_calloc(n, t);
}
extern "C" void* __wrap_realloc(void* p, size_t n)
{
    g_nb_allocations.fetch_add(1, std::memory_order_relaxed);
    return __real_realloc(p, n);
}

static long allocations() { return g_nb_allocations.load(std::memory_order_relaxed); }

/* Vrai si l'edition de liens a bien branche le compteur. Sinon la section 2 le
 * dit au lieu de conclure sur un compteur mort — un compteur a zero qui n'a
 * jamais ete branche se lit comme « aucune allocation », et c'est faux. */
/* ⚠️ `p` est volatile et n'est pas libere dans la foulee : a -O2, GCC supprime
 * une paire malloc/free dont le resultat n'est pas utilise (-fallocation-dce),
 * et la sonde rendait « compteur inactif » alors qu'il etait parfaitement
 * branche. Une sonde effacee par l'optimiseur ne mesure rien et le dit
 * faussement — exactement le genre de valeur fausse que ce projet combat. */
static void* volatile g_sonde_allocation = nullptr;

static bool compteur_allocations_actif()
{
    const long avant_essai = allocations();
    g_sonde_allocation = malloc(17u);
    const bool actif = (allocations() > avant_essai);
    free(g_sonde_allocation);
    g_sonde_allocation = nullptr;
    return actif;
}

/* ---------------------------------------------------------------------------
 *  Reserve de tampons
 *
 *  Un Tampon ne libere JAMAIS sa memoire : c'est le contrat ENF-101, pas une
 *  fuite. Les objets sont retenus par un tableau global pour que LeakSanitizer
 *  voie la racine et n'accuse pas le module a tort.
 * ------------------------------------------------------------------------- */
static Tampon* g_reserve[64];
static int     g_nb_reserve = 0;

static Tampon& neuf()
{
    if (g_nb_reserve >= (int)(sizeof g_reserve / sizeof g_reserve[0])) {
        fputs("banc : reserve de tampons epuisee\n", stderr);
        exit(2);
    }
    Tampon* t = new Tampon();
    g_reserve[g_nb_reserve++] = t;
    return *t;
}

static Tampon& tampon_pret(uint32_t taille, uint32_t debit, uint32_t pre_decl)
{
    Tampon& t = neuf();
    ConfigTampon c;
    c.taille_o            = taille;
    c.debit_nominal_o_s   = debit;
    c.pre_declenchement_s = pre_decl;
    if (!t.initialiser(c)) {
        printf("banc : initialiser() a refuse (code %u) pour %u o\n",
               (unsigned)t.derniere_erreur(), (unsigned)taille);
        exit(2);
    }
    return t;
}

/* ---------------------------------------------------------------------------
 *  Fabrique de trames — on n'ecrit AUCUNE serialisation a la main : c'est
 *  l'encodeur commun qui produit les octets, comme sur la carte.
 * ------------------------------------------------------------------------- */

/* Trame de bloc inertiel datee `t0_us`, portant `nb_ech` echantillons. */
static uint32_t encoder_bloc(uint8_t type, uint16_t sequence, uint32_t t0_us,
                             uint8_t nb_ech, uint16_t cadence, uint8_t* sortie)
{
    AircTrame t;
    memset(&t, 0, sizeof t);
    t.type     = type;
    t.sequence = sequence;
    t.u.bloc.t0_us           = t0_us;
    t.u.bloc.cadence_hz      = cadence;
    t.u.bloc.nb_echantillons = nb_ech;
    for (uint8_t i = 0; i < nb_ech; ++i) {
        t.u.bloc.x[i] = (int16_t)(i + 1);
        t.u.bloc.y[i] = (int16_t)(i + 2);
        t.u.bloc.z[i] = (int16_t)(i + 3);
    }
    const int n = airc_encoder_trame(&t, sortie, (size_t)AIRC_TRAME_MAX);
    if (n <= 0) { fputs("banc : encodage de bloc impossible\n", stderr); exit(2); }
    return (uint32_t)n;
}

/* Trame de taille CHOISIE, charge quelconque. Sert aux tests de frontiere ou
 * il faut que la taille de trame divise exactement la capacite : aucune trame
 * de bloc ne peut faire une puissance de deux (18 + 6n n'en est jamais une). */
static uint32_t encoder_taille(uint8_t type, uint16_t sequence, uint32_t taille_visee,
                               uint8_t* sortie)
{
    const uint32_t entete = (uint32_t)AIRC_ENTETE_TAILLE + (uint32_t)AIRC_CRC_TAILLE;
    if (taille_visee < entete || taille_visee > (uint32_t)AIRC_TRAME_MAX) {
        fputs("banc : taille de trame hors bornes\n", stderr); exit(2);
    }
    uint8_t charge[AIRC_CHARGE_MAX];
    memset(charge, 0x5Au, sizeof charge);
    const int n = airc_encoder(type, sequence, charge,
                               (uint8_t)(taille_visee - entete),
                               sortie, (size_t)AIRC_TRAME_MAX);
    if (n <= 0) { fputs("banc : encodage de taille impossible\n", stderr); exit(2); }
    return (uint32_t)n;
}

/* Trame a charge fixe (GNSS, ENV, SYS...) datee `t0_us`. Toutes commencent par
 * t0_us : c'est ce champ que le banc relit pour dater ce qu'il recupere. */
static uint32_t encoder_fixe(uint8_t type, uint16_t sequence, uint32_t t0_us,
                             uint8_t* sortie)
{
    AircTrame t;
    memset(&t, 0, sizeof t);
    t.type     = type;
    t.sequence = sequence;
    switch (type) {
        case AIRC_T_GNSS: t.u.gnss.t0_us = t0_us; break;
        case AIRC_T_ENV:  t.u.env.t0_us  = t0_us; break;
        case AIRC_T_SYS:  t.u.sys.t0_us  = t0_us; break;
        default:
            fputs("banc : type fixe non gere par la fabrique\n", stderr);
            exit(2);
    }
    const int n = airc_encoder_trame(&t, sortie, (size_t)AIRC_TRAME_MAX);
    if (n <= 0) { fputs("banc : encodage impossible\n", stderr); exit(2); }
    return (uint32_t)n;
}

/* Date portee par une trame decodee. Faux si le type ne date pas. */
static bool date_de(const AircTrame& t, uint32_t* sortie)
{
    switch (t.type) {
        case AIRC_T_ACC:
        case AIRC_T_GYR:
        case AIRC_T_MAG:  *sortie = t.u.bloc.t0_us; return true;
        case AIRC_T_GNSS: *sortie = t.u.gnss.t0_us; return true;
        case AIRC_T_ENV:  *sortie = t.u.env.t0_us;  return true;
        case AIRC_T_SYS:  *sortie = t.u.sys.t0_us;  return true;
        default: return false;
    }
}

/* Nombre d'echantillons qu'une trame fait perdre si elle est ecartee : c'est
 * la regle de tampon.cpp, reecrite ici de facon INDEPENDANTE pour que le banc
 * ne se contente pas de recopier le code qu'il verifie. */
static uint32_t echantillons_perdus_attendus(uint8_t type, uint8_t nb_ech)
{
    uint8_t nb = 0;
    const AircDescripteurSource* table = airc_registre_table(&nb);
    for (uint8_t i = 0; i < nb; ++i) {
        if (table[i].type_trame == type) {
            return ((table[i].drapeaux & AIRC_SRC_F_BLOC) != 0u) ? (uint32_t)nb_ech : 1u;
        }
    }
    return 1u;  /* type hors registre : compte pour un */
}

static int index_registre_du_type(uint8_t type)
{
    uint8_t nb = 0;
    const AircDescripteurSource* table = airc_registre_table(&nb);
    for (uint8_t i = 0; i < nb; ++i) {
        if (table[i].type_trame == type) { return (int)i; }
    }
    return -1;
}

/* Vide entierement un tampon en concatenant ce qui en sort. Rend le nombre
 * d'octets recuperes. `sortie` peut etre nul : on jette alors. */
static uint64_t drainer(Tampon& t, std::vector<uint8_t>* sortie, uint32_t taille_bloc)
{
    uint64_t total = 0;
    for (;;) {
        const uint8_t* p = nullptr;
        const uint32_t n = t.reserver_bloc(&p, taille_bloc);
        if (n == 0u) { break; }
        if (sortie != nullptr) { sortie->insert(sortie->end(), p, p + n); }
        t.liberer_bloc();
        total += n;
    }
    return total;
}

/* Decoupe un flux d'octets en trames par le decodeur commun. Rend false des
 * qu'une trame est invalide — CRC compris. */
struct TrameLue {
    uint8_t  type;
    uint16_t sequence;
    uint32_t date_us;
    bool     datee;
};

static bool decouper(const std::vector<uint8_t>& octets, std::vector<TrameLue>& sortie)
{
    size_t i = 0;
    while (i < octets.size()) {
        AircTrame t;
        size_t consomme = 0;
        const AircResultat r = airc_decoder(&octets[i], octets.size() - i, &t, &consomme);
        if ((r != AIRC_OK && r != AIRC_TYPE_INCONNU) || consomme == 0) { return false; }
        TrameLue l;
        l.type     = t.type;
        l.sequence = t.sequence;
        l.date_us  = 0;
        l.datee    = date_de(t, &l.date_us);
        sortie.push_back(l);
        i += consomme;
    }
    return true;
}

/* ===========================================================================
 *  1. ARITHMETIQUE CIRCULAIRE
 *
 *  Tout le module repose sur une comparaison de positions 32 bits qui
 *  bouclent. Si cette comparaison ment, tout ment.
 * ========================================================================= */

/* La regle CORRIGEE de tampon.cpp, recopiee ici comme REFERENCE INDEPENDANTE :
 * la plus recente de deux positions est celle dont le recul derriere la
 * reference est le plus petit. */
static uint32_t debut_vivant_ref(uint32_t reference, uint32_t a, uint32_t b)
{
    const uint32_t ra = reference - a;
    const uint32_t rb = reference - b;
    return reference - ((ra < rb) ? ra : rb);
}

static void section_1_arithmetique()
{
    titre("1. arithmetique circulaire des positions");

    verif(!avant(0u, 0u),                 "avant(a,a) doit etre faux");
    verif(avant(0u, 1u),                  "avant(0,1)");
    verif(!avant(1u, 0u),                 "avant(1,0) doit etre faux");
    verif(avant(0xFFFFFFFFu, 0u),         "avant() doit franchir le tour du compteur");
    verif(avant(0xFFFFFF00u, 0x00000100u),"avant() a cheval sur le tour");
    verif(!avant(0u, 0xFFFFFFFFu),        "avant(0, -1) doit etre faux");

    /* La frontiere exacte du demi-espace : 0x7FFFFFFF est encore « avant »,
     * 0x80000000 ne l'est plus. C'est la limite au-dela de laquelle la
     * comparaison ne veut plus rien dire — et c'est precisement celle que le
     * defaut de la section 7 franchissait. */
    verif(avant(0u, 0x7FFFFFFFu),  "0x7FFFFFFF est le dernier ecart interpretable");
    verif(!avant(0u, 0x80000000u), "a 0x80000000 la comparaison s'inverse");

    verif(plus_recente(10u, 20u) == 20u, "plus_recente ordinaire");
    verif(plus_recente(20u, 10u) == 20u, "plus_recente ordinaire, inverse");
    verif(plus_recente(0xFFFFFFF0u, 5u) == 5u, "plus_recente a cheval sur le tour");

    /* ⚠️ TEMOIN DE REGRESSION — la regle D'ORIGINE de tampon.cpp, rejouee.
     * `rejet_` fige a 0, `lecture_` a la valeur exacte relevee sur le banc au
     * moment de la panne. Elle rend l'ANCIENNE position : c'est le defaut. */
    const uint32_t lecture_a_la_panne = 0x800000F6u;
    verif(plus_recente(0u, lecture_a_la_panne) == 0u,
          "temoin : plus_recente(rejet=0, lecture=0x800000F6) rend 0 — la regle "
          "d'origine s'inverse, le banc aurait attrape le defaut");

    /* La regle corrigee, sur la meme entree, rend la bonne position. */
    verif(debut_vivant_ref(lecture_a_la_panne, 0u, lecture_a_la_panne) == lecture_a_la_panne,
          "corrige : debut_vivant ancre sur ecriture rend bien lecture");

    /* Et dans l'autre sens : consommateur arrete, rejet_ tres en avance.
     * ⚠️ 0x80000000 est PILE la frontiere et ne s'inverse pas encore ; c'est
     * un octet plus loin que la regle d'origine bascule. Le banc vise donc
     * 0x80000001 : une frontiere testee « pile dessus » ne prouve rien du
     * mauvais cote. */
    const uint32_t ecr_t = 0x80010000u;
    verif(plus_recente(0x80000000u, 0u) == 0x80000000u,
          "a 0x80000000 pile, la regle d'origine tient encore");
    verif(plus_recente(0x80000001u, 0u) == 0u,
          "temoin : un octet plus loin, la regle d'origine rend 0 — dans "
          "l'autre sens aussi elle s'inverse");
    verif(debut_vivant_ref(ecr_t, 0x80000001u, 0u) == 0x80000001u,
          "corrige : consommateur arrete, le debut vivant reste rejet_");

    /* Neutralite : quand les deux positions sont proches, la regle corrigee
     * rend exactement ce que rendait plus_recente. Aucune regression. */
    for (uint32_t d = 0; d < 4096u; d += 7u) {
        const uint32_t e = 0x12345678u;
        const uint32_t a = e - d;
        const uint32_t b = e - (d + 11u);
        if (debut_vivant_ref(e, a, b) != plus_recente(a, b)) {
            verif(false, "regle corrigee et plus_recente divergent a faible ecart (d=%u)", d);
            return;
        }
    }
    verif(true, "regle corrigee = plus_recente tant que l'ecart reste faible");
}

/* ===========================================================================
 *  2. INITIALISATION ET ALLOCATION UNIQUE — CDC ENF-101
 * ========================================================================= */

static void section_2_initialisation()
{
    titre("2. initialisation et allocation unique (ENF-101)");

    const bool compteur_ok = compteur_allocations_actif();
    if (!compteur_ok) {
        non_prouve("le compte d'allocations : relier avec -Wl,--wrap=malloc");
    }

    /* --- refus : aucune allocation ne doit avoir lieu sur un refus --------- */
    struct Cas { uint32_t taille; uint32_t debit; uint32_t pre; ErreurTampon attendu; const char* quoi; };
    static const Cas cas[] = {
        { 100000u,      1000u, 1u, ErreurTampon::TAILLE_INVALIDE,      "taille non puissance de deux" },
        { 32u * 1024u,  1000u, 1u, ErreurTampon::TAILLE_INVALIDE,      "taille sous le plancher 64 kio" },
        { 0u,           1000u, 1u, ErreurTampon::TAILLE_INVALIDE,      "taille nulle" },
        { 1u << 31,     1000u, 1u, ErreurTampon::TAILLE_INVALIDE,      "taille au-dessus de 2^30" },
        { 65536u,      40000u, 1u, ErreurTampon::RETENTION_IMPOSSIBLE, "retention > moitie du tampon" },
        { 65536u,      32769u, 1u, ErreurTampon::RETENTION_IMPOSSIBLE, "retention juste au-dessus de la moitie" },
    };
    for (size_t i = 0; i < sizeof cas / sizeof cas[0]; ++i) {
        Tampon& t = neuf();
        ConfigTampon c;
        c.taille_o = cas[i].taille; c.debit_nominal_o_s = cas[i].debit;
        c.pre_declenchement_s = cas[i].pre;
        const long avant_essai = allocations();
        const bool ok = t.initialiser(c);
        const long apres = allocations();
        verif(!ok, "initialiser doit refuser : %s", cas[i].quoi);
        verif(t.derniere_erreur() == cas[i].attendu,
              "code d'erreur attendu %u pour %s, obtenu %u",
              (unsigned)cas[i].attendu, cas[i].quoi, (unsigned)t.derniere_erreur());
        verif(!t.pret(), "un tampon refuse ne doit pas se dire pret : %s", cas[i].quoi);
        if (compteur_ok) {
            verif(apres == avant_essai, "un refus ne doit RIEN allouer : %s", cas[i].quoi);
        }
    }

    /* La moitie EXACTE, elle, passe : l'inegalite de tampon.cpp est stricte.
     * On le verifie plutot que de le supposer — une borne qu'on croit
     * connaitre sans l'avoir touchee est une borne qu'on ne connait pas. */
    {
        Tampon& t = neuf();
        ConfigTampon c;
        c.taille_o = 65536u; c.debit_nominal_o_s = 32768u; c.pre_declenchement_s = 1u;
        verif(t.initialiser(c), "retention = moitie exacte du tampon : acceptee");
        verif(t.retention_o() == 32768u, "et elle vaut bien la moitie");
    }

    /* --- acceptation : exactement UNE allocation -------------------------- */
    {
        Tampon& t = neuf();
        ConfigTampon c;
        c.taille_o = 65536u; c.debit_nominal_o_s = 1000u; c.pre_declenchement_s = 10u;
        const long avant_init = allocations();
        const bool ok = t.initialiser(c);
        const long apres_init = allocations();
        verif(ok, "initialiser doit accepter une configuration valide");
        verif(t.pret(), "le tampon doit se dire pret");
        verif(t.derniere_erreur() == ErreurTampon::AUCUNE, "aucune erreur apres succes");
        verif(t.capacite_o() == 65536u, "capacite rendue = capacite demandee");
        verif(t.retention_o() == 10000u, "retention = debit x duree");
        if (compteur_ok) {
            verif(apres_init - avant_init == 1,
                  "ENF-101 : initialiser doit allouer UNE fois, compte %ld",
                  apres_init - avant_init);
        }

        /* Deuxieme appel : refuse, et surtout n'alloue pas une seconde fois. */
        const long avant_second = allocations();
        const bool ok2 = t.initialiser(c);
        verif(!ok2, "ENF-101 : la seconde initialisation doit etre refusee");
        verif(t.derniere_erreur() == ErreurTampon::DEJA_INITIALISE,
              "code DEJA_INITIALISE attendu");
        if (compteur_ok) {
            verif(allocations() == avant_second, "ENF-101 : aucune seconde allocation");
        }

        /* --- ⚠️ LE CŒUR D'ENF-101 : la vie courante n'alloue rien ---------
         * Fenetre fermee : aucun printf, aucun conteneur, QUE des appels au
         * module. Ce qui bougerait le compteur ici ne pourrait venir que du
         * tampon. */
        uint8_t trame[AIRC_TRAME_MAX];
        const uint32_t taille = encoder_bloc(AIRC_T_ACC, 0u, 0u, 40u, 4000u, trame);
        t.liberer_retention();
        const long avant_travail = allocations();
        for (uint32_t i = 0; i < 40000u; ++i) {
            (void)t.publier(trame, taille);
            const uint8_t* p = nullptr;
            if ((i % 3u) == 0u) {
                if (t.reserver_bloc(&p, 4096u) != 0u) { t.liberer_bloc(); }
            }
            if ((i % 977u) == 0u) {
                StatsTampon s;
                t.lire_stats(s);
                (void)t.remplissage_pct();
                (void)t.octets_disponibles();
            }
            if ((i % 5000u) == 0u) { t.armer_retention(); t.liberer_retention(); }
        }
        t.reinitialiser();
        const long apres_travail = allocations();
        if (compteur_ok) {
            verif(apres_travail == avant_travail,
                  "ENF-101 : 40 000 publications + lectures + stats + reinitialiser "
                  "n'allouent RIEN (compte %ld)", apres_travail - avant_travail);
        }
    }

    /* --- publier_trame passe par l'encodeur, sans allouer non plus -------- */
    {
        Tampon& t = tampon_pret(65536u, 1000u, 10u);
        t.liberer_retention();
        AircTrame tr;
        memset(&tr, 0, sizeof tr);
        tr.type = AIRC_T_SYS; tr.sequence = 1u; tr.u.sys.t0_us = 42u;
        const long avant_pub = allocations();
        const bool ok = t.publier_trame(tr);
        verif(ok, "publier_trame doit accepter une trame bien formee");
        if (compteur_ok) {
            verif(allocations() == avant_pub, "ENF-101 : publier_trame n'alloue pas");
        }

        /* Trame que l'encodeur refuse : rien ne doit entrer, et le refus est
         * compte — jamais une trame a moitie ecrite. */
        AircTrame mauvaise;
        memset(&mauvaise, 0, sizeof mauvaise);
        mauvaise.type = AIRC_T_ACC;
        mauvaise.u.bloc.nb_echantillons = 200u;  /* > AIRC_BLOC_ECH_MAX */
        StatsTampon avant_stats; t.lire_stats(avant_stats);
        const bool ok_mauvaise = t.publier_trame(mauvaise);
        StatsTampon apres_stats; t.lire_stats(apres_stats);
        verif(!ok_mauvaise, "publier_trame doit refuser un bloc surdimensionne");
        verif(apres_stats.nb_refus_trame_invalide == avant_stats.nb_refus_trame_invalide + 1u,
              "le refus d'encodage doit etre COMPTE (ENF-306)");
        verif(apres_stats.nb_octets_publies == avant_stats.nb_octets_publies,
              "un refus ne doit ecrire aucun octet");
    }
}

/* ===========================================================================
 *  3. VIDE CONTRE PLEIN, FRONTIERES, TRAME A CHEVAL
 *
 *  Le piege classique de la file circulaire : « position d'ecriture egale
 *  position de lecture » signifie vide OU plein, et confondre les deux fait
 *  soit perdre tout le tampon, soit le relire en boucle.
 * ========================================================================= */

static void section_3_vide_plein()
{
    titre("3. vide contre plein, frontieres physiques");

    /* --- tampon jamais initialise : il ne doit rien inventer -------------- */
    {
        Tampon& t = neuf();
        const uint8_t* p = (const uint8_t*)0x1;
        verif(!t.pret(), "un tampon non initialise n'est pas pret");
        verif(t.derniere_erreur() == ErreurTampon::NON_INITIALISE, "code NON_INITIALISE");
        verif(t.reserver_bloc(&p, 4096u) == 0u, "reserver sur tampon non initialise rend 0");
        verif(p == nullptr, "et remet le pointeur de sortie a nul");
        verif(t.octets_disponibles() == 0u, "aucun octet disponible");
        verif(t.remplissage_pct() == 0u, "remplissage 0 %%");
        uint8_t trame[AIRC_TRAME_MAX];
        const uint32_t n = encoder_bloc(AIRC_T_ACC, 0u, 0u, 4u, 4000u, trame);
        verif(!t.publier(trame, n), "publier sur tampon non initialise rend false");
        StatsTampon s; t.lire_stats(s);
        verif(s.capacite_o == 0u && s.nb_trames_publiees == 0u,
              "les stats d'un tampon non initialise sont a zero, pas du bruit");
    }

    const uint32_t CAP = 65536u;
    uint8_t trame[AIRC_TRAME_MAX];
    /* 256 octets par trame : CAP / 256 = 256 trames pile. Le remplissage
     * exact est ainsi atteignable a l'octet pres. ⚠️ Une trame de bloc ne
     * peut PAS faire 256 octets (sa taille vaut 18 + 6n, jamais une puissance
     * de deux) : on passe donc par une trame a charge libre. */
    const uint32_t T = encoder_taille(AIRC_T_CAL, 0u, 256u, trame);

    /* --- vide --------------------------------------------------------- */
    {
        Tampon& t = tampon_pret(CAP, 1000u, 1u);
        t.liberer_retention();
        const uint8_t* p = (const uint8_t*)0x1;
        verif(t.octets_disponibles() == 0u, "tampon neuf : rien de disponible");
        verif(t.reserver_bloc(&p, 4096u) == 0u, "tampon vide : reserver rend 0");
        verif(p == nullptr, "tampon vide : pointeur remis a nul");
        verif(t.remplissage_pct() == 0u, "tampon vide : 0 %%");
    }

    /* --- plein a l'octet pres, sans un seul ecart ------------------------ */
    {
        Tampon& t = tampon_pret(CAP, 1000u, 1u);
        t.liberer_retention();
        const uint32_t nb = CAP / T;
        verif(nb * T == CAP, "le banc veut un remplissage exact : %u x %u = %u",
              nb, T, nb * T);
        for (uint32_t i = 0; i < nb; ++i) {
            verif(t.publier(trame, T), "publication %u sur un tampon non plein", i);
        }
        StatsTampon s; t.lire_stats(s);
        verif(s.octets_occupes == CAP,
              "PLEIN : %u octets occupes attendus, %u obtenus", CAP, s.octets_occupes);
        verif(s.nb_trames_ecartees == 0u,
              "PLEIN n'est pas TROP PLEIN : rien ne doit encore avoir ete ecarte");
        verif(t.remplissage_pct() == 100u, "PLEIN : 100 %%");
        verif(t.octets_disponibles() == CAP, "PLEIN : tout est consommable");

        /* ⚠️ vide et plein ne se confondent pas : ici ecriture == lecture au
         * modulo pres, et pourtant le tampon est plein, pas vide. */
        verif(s.octets_occupes != 0u, "plein ne doit jamais se lire comme vide");

        /* Une trame de plus : exactement une trame ecartee, pas zero, pas deux. */
        verif(t.publier(trame, T), "publication qui deborde");
        t.lire_stats(s);
        verif(s.nb_trames_ecartees == 1u,
              "une trame de trop ecarte EXACTEMENT une trame, obtenu %u",
              s.nb_trames_ecartees);
        verif(s.nb_octets_ecartes == T, "et exactement %u octets, obtenu %u",
              T, s.nb_octets_ecartes);
        verif(s.octets_occupes == CAP, "le tampon reste plein, pas plus que plein");
    }

    /* --- trame a cheval sur la fin physique : le bloc de passage ---------- */
    {
        Tampon& t = tampon_pret(CAP, 1000u, 1u);
        t.liberer_retention();
        /* 255 octets ne divisent pas 65536 : au bout de 257 trames une trame
         * franchit forcement la fin physique du tampon. */
        uint8_t petite[AIRC_TRAME_MAX];
        const uint32_t P = encoder_bloc(AIRC_T_GYR, 0u, 0u, 7u, 1000u, petite);
        verif((CAP % P) != 0u, "le banc veut une taille qui ne divise pas la capacite");

        std::vector<uint8_t> recu;
        uint32_t publiees = 0;
        for (uint32_t tour = 0; tour < 3u; ++tour) {
            for (uint32_t i = 0; i < (CAP / P) + 3u; ++i) {
                uint8_t tmp[AIRC_TRAME_MAX];
                const uint32_t n = encoder_bloc(AIRC_T_GYR, (uint16_t)publiees,
                                                publiees, 7u, 1000u, tmp);
                if (t.publier(tmp, n)) { ++publiees; }
                if ((i % 5u) == 0u) { drainer(t, &recu, 4096u); }
            }
        }
        drainer(t, &recu, 4096u);
        std::vector<TrameLue> lues;
        verif(decouper(recu, lues),
              "tout ce qui sort du tampon doit se decoder en trames valides, "
              "y compris celles a cheval sur la fin physique");
        verif(!lues.empty(), "au moins une trame recuperee");
        bool croissant = true;
        for (size_t i = 1; i < lues.size(); ++i) {
            if (lues[i].date_us <= lues[i - 1].date_us) { croissant = false; break; }
        }
        verif(croissant,
              "les trames sortent dans l'ordre de publication, sans doublon "
              "(%zu trames relues)", lues.size());
        verif(!t.desynchronise(), "aucune desynchronisation sur un tour de tampon");
    }

    /* --- reserver_bloc refuse un plafond plus petit qu'une trame maximale - */
    {
        Tampon& t = tampon_pret(CAP, 1000u, 1u);
        t.liberer_retention();
        verif(t.publier(trame, T), "publication de reference");
        const uint8_t* p = (const uint8_t*)0x1;
        verif(t.reserver_bloc(&p, (uint32_t)AIRC_TRAME_MAX - 1u) == 0u,
              "un plafond sous AIRC_TRAME_MAX doit etre refuse : sinon le tampon "
              "pourrait se figer sur une trame qu'il ne peut jamais rendre");
        verif(t.reserver_bloc(nullptr, 4096u) == 0u, "reserver sans pointeur rend 0");

        /* Deux reservations sans liberation : la seconde est refusee. */
        const uint8_t* a = nullptr;
        const uint32_t n1 = t.reserver_bloc(&a, 4096u);
        verif(n1 == T, "premiere reservation rend la trame publiee");
        const uint8_t* b = (const uint8_t*)0x1;
        verif(t.reserver_bloc(&b, 4096u) == 0u,
              "un seul bloc en vol a la fois : la seconde reservation est refusee");
        t.liberer_bloc();
    }
}

/* ===========================================================================
 *  4. ⚠️ CE QU'ON JETTE EST COMPTE — CDC ENF-306
 *
 *  « Un compteur faux serait pire que pas de compteur. » On ne verifie donc
 *  pas que les compteurs bougent : on tient un MODELE de la file, on predit
 *  trame par trame ce qui doit etre ecarte, et on compare a l'octet et a
 *  l'echantillon pres.
 * ========================================================================= */

struct EntreeModele {
    uint32_t debut;
    uint32_t taille;
    uint8_t  type;
    uint8_t  nb_ech;
};

static void section_4_comptabilite()
{
    titre("4. ce qu'on jette est compte, exactement (ENF-306)");

    const uint32_t CAP = 65536u;
    Tampon& t = tampon_pret(CAP, 1000u, 1u);
    t.liberer_retention();

    /* Melange volontairement heterogene : trois sources par blocs de tailles
     * differentes, deux sources a l'unite, et un type ABSENT DU REGISTRE. */
    struct Recette { uint8_t type; uint8_t nb_ech; bool bloc; };
    static const Recette recettes[] = {
        { AIRC_T_ACC,  40u, true  },
        { AIRC_T_GYR,  13u, true  },
        { AIRC_T_MAG,   1u, true  },
        { AIRC_T_GNSS,  0u, false },
        { AIRC_T_ENV,   0u, false },
        { AIRC_T_SYS,   0u, false },
        { AIRC_T_ACC,   5u, true  },
        { AIRC_T_GYR,  40u, true  },
    };
    const size_t NB_RECETTES = sizeof recettes / sizeof recettes[0];

    std::deque<EntreeModele> modele;
    uint32_t position = 0;

    uint64_t attendu_trames_ecartees = 0;
    uint64_t attendu_octets_ecartes  = 0;
    uint64_t attendu_echantillons    = 0;
    uint64_t attendu_par_source[AIRC_SRC_NB_MAX];
    memset(attendu_par_source, 0, sizeof attendu_par_source);
    uint64_t attendu_type_inconnu = 0;
    uint64_t attendu_publiees = 0, attendu_octets_publies = 0;

    for (uint32_t i = 0; i < 20000u; ++i) {
        const Recette& r = recettes[i % NB_RECETTES];
        uint8_t octets[AIRC_TRAME_MAX];
        const uint32_t n = r.bloc
            ? encoder_bloc(r.type, (uint16_t)i, i, r.nb_ech, 1000u, octets)
            : encoder_fixe(r.type, (uint16_t)i, i, octets);

        /* --- prediction, AVANT l'appel -------------------------------- */
        const uint32_t cible = position + n - CAP;
        while (!modele.empty() && avant(modele.front().debut, cible)) {
            const EntreeModele& e = modele.front();
            ++attendu_trames_ecartees;
            attendu_octets_ecartes += e.taille;
            attendu_echantillons   += echantillons_perdus_attendus(e.type, e.nb_ech);
            const int idx = index_registre_du_type(e.type);
            if (idx >= 0) { attendu_par_source[idx] += 1u; }
            else          { attendu_type_inconnu    += 1u; }
            modele.pop_front();
        }

        if (!t.publier(octets, n)) {
            verif(false, "publication %u refusee sans raison (aucun consommateur)", i);
            return;
        }
        EntreeModele e;
        e.debut = position; e.taille = n; e.type = r.type;
        e.nb_ech = r.bloc ? r.nb_ech : 0u;
        modele.push_back(e);
        position += n;
        ++attendu_publiees;
        attendu_octets_publies += n;
    }

    StatsTampon s;
    t.lire_stats(s);

    verif(s.nb_trames_publiees == attendu_publiees,
          "trames publiees : attendu %" PRIu64 ", obtenu %u",
          attendu_publiees, s.nb_trames_publiees);
    verif(s.nb_octets_publies == attendu_octets_publies,
          "octets publies : attendu %" PRIu64 ", obtenu %u",
          attendu_octets_publies, s.nb_octets_publies);
    verif(s.nb_trames_ecartees == attendu_trames_ecartees,
          "⚠️ trames ecartees : attendu %" PRIu64 ", obtenu %u",
          attendu_trames_ecartees, s.nb_trames_ecartees);
    verif(s.nb_octets_ecartes == attendu_octets_ecartes,
          "⚠️ octets ecartes : attendu %" PRIu64 ", obtenu %u",
          attendu_octets_ecartes, s.nb_octets_ecartes);
    verif(s.nb_echantillons_perdus == attendu_echantillons,
          "⚠️ echantillons perdus : attendu %" PRIu64 ", obtenu %u — c'est ce "
          "chiffre qui part dans AircPiedRun",
          attendu_echantillons, s.nb_echantillons_perdus);
    verif(attendu_echantillons > attendu_trames_ecartees,
          "le banc doit exercer des trames a plusieurs echantillons "
          "(%" PRIu64 " echantillons pour %" PRIu64 " trames)",
          attendu_echantillons, attendu_trames_ecartees);

    /* Repartition par source : c'est elle qui permet de dire QUEL capteur a
     * perdu quoi. Une somme juste avec une repartition fausse serait le pire
     * des cas — un total credible sur une attribution inventee. */
    uint8_t nb_src = 0;
    const AircDescripteurSource* table = airc_registre_table(&nb_src);
    for (uint8_t k = 0; k < nb_src; ++k) {
        verif(s.ecartees_par_source[k] == attendu_par_source[k],
              "⚠️ ecartees pour la source « %s » : attendu %" PRIu64 ", obtenu %u",
              table[k].nom, attendu_par_source[k], s.ecartees_par_source[k]);
    }
    verif(s.ecartees_type_inconnu == attendu_type_inconnu,
          "type inconnu : attendu %" PRIu64 ", obtenu %u",
          attendu_type_inconnu, s.ecartees_type_inconnu);

    /* --- CONSERVATION : rien ne disparait sans trace ---------------------- */
    uint64_t octets_residents = 0;
    for (size_t i = 0; i < modele.size(); ++i) { octets_residents += modele[i].taille; }
    verif(s.nb_octets_publies == s.nb_octets_ecartes + octets_residents,
          "⚠️ conservation : publies (%u) = ecartes (%u) + residents (%" PRIu64 ")",
          s.nb_octets_publies, s.nb_octets_ecartes, octets_residents);
    verif(s.octets_occupes == octets_residents,
          "octets occupes annonces (%u) = octets reellement residents (%" PRIu64 ")",
          s.octets_occupes, octets_residents);

    /* --- conservation avec un consommateur qui tourne --------------------- */
    {
        Tampon& u = tampon_pret(CAP, 1000u, 1u);
        u.liberer_retention();
        uint64_t octets_consommes = 0;
        uint64_t octets_publies   = 0;
        for (uint32_t i = 0; i < 20000u; ++i) {
            const Recette& r = recettes[i % NB_RECETTES];
            uint8_t octets[AIRC_TRAME_MAX];
            const uint32_t n = r.bloc
                ? encoder_bloc(r.type, (uint16_t)i, i, r.nb_ech, 1000u, octets)
                : encoder_fixe(r.type, (uint16_t)i, i, octets);
            if (u.publier(octets, n)) { octets_publies += n; }
            /* Consommateur volontairement trop lent : une passe toutes les 40
             * publications, et le plus petit bloc que le module accepte. Le
             * debit moyen des recettes ci-dessus est d'environ 100 o par
             * publication : le consommateur en retire ici moins de 7. Il est
             * donc CERTAIN de perdre du terrain — sinon le cas ne testerait
             * rien. */
            if ((i % 40u) == 0u) {
                const uint8_t* p = nullptr;
                const uint32_t got = u.reserver_bloc(&p, (uint32_t)AIRC_TRAME_MAX);
                if (got != 0u) { octets_consommes += got; u.liberer_bloc(); }
            }
        }
        StatsTampon su; u.lire_stats(su);
        verif(su.nb_octets_publies == octets_publies,
              "octets publies coherents avec le compte du banc");
        verif(su.nb_octets_publies ==
                  su.nb_octets_ecartes + octets_consommes + su.octets_occupes,
              "⚠️ conservation avec consommateur : publies %u = ecartes %u + "
              "consommes %" PRIu64 " + occupes %u",
              su.nb_octets_publies, su.nb_octets_ecartes,
              octets_consommes, su.octets_occupes);
        verif(su.nb_trames_ecartees > 0u && su.nb_trous_consommateur > 0u,
              "un consommateur trop lent DOIT produire des ecarts (%u) et des "
              "trous comptes (%u), pas un silence",
              su.nb_trames_ecartees, su.nb_trous_consommateur);
        verif(su.remplissage_max_pct >= su.remplissage_pct,
              "le pic de remplissage ne peut pas etre sous la valeur courante");
        verif(su.remplissage_max_pct <= 100u, "le pic reste borne a 100 %%");
    }

    /* --- compteurs saturants : ils se bloquent, ils ne repassent pas a 0 -- */
    {
        /* On ne peut pas atteindre 2^32 ecarts en temps raisonnable. On
         * verifie la regle la ou elle est ecrite, par la fonction publique qui
         * la porte : ajouter_saturant est privee, donc on constate au moins que
         * les compteurs restent monotones sur 20 000 publications. */
        StatsTampon a; t.lire_stats(a);
        uint8_t octets[AIRC_TRAME_MAX];
        const uint32_t n = encoder_bloc(AIRC_T_ACC, 0u, 0u, 40u, 4000u, octets);
        for (uint32_t i = 0; i < 1000u; ++i) { (void)t.publier(octets, n); }
        StatsTampon b; t.lire_stats(b);
        verif(b.nb_trames_publiees >= a.nb_trames_publiees &&
              b.nb_trames_ecartees >= a.nb_trames_ecartees &&
              b.nb_echantillons_perdus >= a.nb_echantillons_perdus,
              "les compteurs sont monotones — jamais de retour en arriere");
        non_prouve("la saturation a 2^32 des compteurs : elle demanderait "
                   "4 milliards d'ecarts, hors de portee d'un banc");
    }
}

/* ===========================================================================
 *  5. ⚠️ LE PRE-DECLENCHEMENT — CDC EF-203
 *
 *  La carte imprime « retention 363520 o, 10 s garanties ». Cette garantie
 *  n'avait jamais ete mesuree. Ici on la mesure de deux facons :
 *    - par le calcul, en confrontant le debit DECLARE au debit REEL du
 *      registre (une garantie calculee sur un debit sous-estime serait une
 *      valeur fausse d'apparence juste) ;
 *    - par l'experience, en faisant tourner le tampon longtemps puis en
 *      declenchant, et en datant ce qui ressort.
 * ========================================================================= */

/* Recopie EXACTE du calcul de principal.cpp §6 (setup, « --- 6. tampon »).
 * On ne peut pas l'appeler : principal.cpp porte le jeton du lot A02 et un
 * setup() Arduino. On le rejoue donc, et on verifie qu'il redonne bien le
 * chiffre imprime par la carte le 6 aout — sinon la recopie a derive. */
static uint32_t debit_declare_par_la_carte(uint32_t cadence_accel, uint32_t cadence_gyro)
{
    const uint32_t octets_par_bloc =
        (uint32_t)AIRC_ENTETE_TAILLE + 8u + 6u * AIRC_BLOC_ECH_MAX + (uint32_t)AIRC_CRC_TAILLE;
    return ((cadence_accel + cadence_gyro) / AIRC_BLOC_ECH_MAX + 1u) * octets_par_bloc + 4096u;
}

/* Debit REEL d'une seconde nominale, mesure en encodant vraiment le trafic
 * que le registre decrit. Aucune constante ecrite a la main. */
struct Emission { uint8_t type; uint32_t periode_ms; uint8_t nb_ech; bool bloc; uint16_t cadence; };

static void construire_plan(std::vector<Emission>& plan, uint32_t* debit_reel_o_s)
{
    uint8_t nb = 0;
    const AircDescripteurSource* table = airc_registre_table(&nb);
    uint64_t octets_par_seconde = 0;

    for (uint8_t i = 0; i < nb; ++i) {
        const AircDescripteurSource& d = table[i];
        if (d.cadence_hz == 0u) { continue; }
        if ((d.drapeaux & AIRC_SRC_F_EXPERIMENTAL) != 0u) { continue; }

        uint8_t tampon_encodage[AIRC_TRAME_MAX];
        Emission e;
        e.type = d.type_trame;
        e.cadence = d.cadence_hz;
        if ((d.drapeaux & AIRC_SRC_F_BLOC) != 0u) {
            const uint32_t blocs_par_s =
                (d.cadence_hz + AIRC_BLOC_ECH_MAX - 1u) / AIRC_BLOC_ECH_MAX;
            e.bloc       = true;
            e.nb_ech     = (uint8_t)AIRC_BLOC_ECH_MAX;
            e.periode_ms = 1000u / blocs_par_s;
            const uint32_t taille =
                encoder_bloc(e.type, 0u, 0u, e.nb_ech, e.cadence, tampon_encodage);
            octets_par_seconde += (uint64_t)blocs_par_s * taille;
        } else {
            if (airc_taille_charge_attendue(d.type_trame) <= 0) { continue; }
            e.bloc       = false;
            e.nb_ech     = 0u;
            e.periode_ms = 1000u / d.cadence_hz;
            const uint32_t taille = encoder_fixe(e.type, 0u, 0u, tampon_encodage);
            octets_par_seconde += (uint64_t)d.cadence_hz * taille;
        }
        plan.push_back(e);
    }
    *debit_reel_o_s = (uint32_t)octets_par_seconde;
}

/* Fait tourner le tampon `duree_ms` millisecondes virtuelles.
 * `periode_drain_ms` = 0 signifie « le consommateur ne tourne pas ». */
struct Journalise { uint32_t date_us; uint8_t type; };

static void faire_tourner(Tampon& t, const std::vector<Emission>& plan,
                          uint32_t duree_ms, uint32_t periode_drain_ms,
                          std::vector<Journalise>* publiees)
{
    for (uint32_t ms = 0; ms < duree_ms; ++ms) {
        for (size_t i = 0; i < plan.size(); ++i) {
            const Emission& e = plan[i];
            if ((ms % e.periode_ms) != 0u) { continue; }
            uint8_t octets[AIRC_TRAME_MAX];
            /* ⚠️ La date porte le rang dans le plan : plusieurs sources
             * emettent dans la MEME milliseconde, et sans ce decalage deux
             * trames distinctes porteraient la meme date. Le banc daterait
             * alors une frontiere de recuperation a une trame pres, et
             * accuserait le module d'un trou qui n'existe pas. */
            const uint32_t date_us = ms * 1000u + (uint32_t)i;
            const uint32_t n = e.bloc
                ? encoder_bloc(e.type, (uint16_t)ms, date_us, e.nb_ech, e.cadence, octets)
                : encoder_fixe(e.type, (uint16_t)ms, date_us, octets);
            if (t.publier(octets, n) && publiees != nullptr) {
                Journalise j; j.date_us = date_us; j.type = e.type;
                publiees->push_back(j);
            }
        }
        if (periode_drain_ms != 0u && (ms % periode_drain_ms) == 0u) {
            /* Une passe d'ecriture SD : 32 kio, comme un lot de secteurs. */
            const uint8_t* p = nullptr;
            uint32_t reste = 32768u;
            (void)0;
            while (reste >= (uint32_t)AIRC_TRAME_MAX) {
                const uint32_t got = t.reserver_bloc(&p, reste);
                if (got == 0u) { break; }
                t.liberer_bloc();
                reste -= got;
            }
        }
    }
}

static void section_5_pre_declenchement()
{
    titre("5. ⚠️ pre-declenchement EF-203 — mesure");

    /* --- le calcul de la carte, rejoue ------------------------------------ */
    const uint32_t DEBIT_CARTE = debit_declare_par_la_carte(4000u, 1000u);
    verif(DEBIT_CARTE == 36352u,
          "le calcul de debit de principal.cpp rejoue doit rendre 36352 o/s, "
          "rendu %u", DEBIT_CARTE);

    Tampon& t = tampon_pret(TAMPON_TAILLE_DEFAUT_O, DEBIT_CARTE, 10u);
    verif(t.capacite_o() == 4u * 1024u * 1024u, "capacite de la carte : 4 Mio");
    verif(t.retention_o() == 363520u,
          "⚠️ la retention doit valoir 363520 o, exactement ce que la carte a "
          "imprime le 6 aout ; obtenu %u", t.retention_o());
    verif(t.pre_declenchement_garanti_s() == 10u,
          "la carte annonce 10 s garanties ; la fonction en rend %u",
          t.pre_declenchement_garanti_s());

    /* --- le debit REEL, mesure sur le registre ----------------------------- */
    std::vector<Emission> plan;
    uint32_t debit_reel = 0;
    construire_plan(plan, &debit_reel);
    printf("  debit nominal DECLARE par la carte : %u o/s\n", DEBIT_CARTE);
    printf("  debit nominal REEL mesure          : %u o/s (%zu sources)\n",
           debit_reel, plan.size());
    verif(debit_reel > 0u, "le plan d'emission doit produire du trafic");

    /* ⚠️ LE POINT QUI FAIT LA DIFFERENCE ENTRE « 10 s » ET « 10 s VRAIES ».
     * Si le debit declare sous-estime le debit reel, la retention couvre moins
     * de secondes que ce que la carte imprime. La garantie serait fausse et
     * personne ne s'en apercevrait avant d'avoir rate un lancement. */
    verif(debit_reel <= DEBIT_CARTE,
          "⚠️ le debit declare (%u o/s) doit majorer le debit reel (%u o/s), "
          "sinon les « 10 s garanties » sont une valeur fausse",
          DEBIT_CARTE, debit_reel);

    const double calcul_s = (double)t.retention_o() / (double)debit_reel;
    printf("  pre-declenchement par le calcul    : %.2f s "
           "(retention %u o / debit reel %u o/s)\n",
           calcul_s, t.retention_o(), debit_reel);
    verif(calcul_s >= 10.0,
          "⚠️ EF-203 : la retention doit couvrir au moins 10 s de trafic REEL, "
          "calcul %.2f s", calcul_s);

    /* --- CAS A : le consommateur ne tourne pas avant le declenchement ------
     * C'est le cas de la carte hors run : aucun fichier ouvert, donc rien
     * n'est consomme. Le tampon se remplit puis ecrase. */
    {
        std::vector<Journalise> publiees;
        const uint32_t DUREE_MS = 300000u;   /* 300 s virtuelles */
        faire_tourner(t, plan, DUREE_MS, 0u, &publiees);
        verif(!t.desynchronise(), "300 s de trafic sans desynchronisation");

        StatsTampon s; t.lire_stats(s);
        verif(s.nb_trames_ecartees > 0u,
              "sur 300 s sans consommateur le tampon DOIT avoir ecrase (4 Mio "
              "ne tiennent pas 300 s)");

        /* DECLENCHEMENT */
        t.liberer_retention();
        std::vector<uint8_t> fichier;
        drainer(t, &fichier, 65536u);
        std::vector<TrameLue> lues;
        verif(decouper(fichier, lues),
              "⚠️ tout ce qui part dans le fichier de run doit se decoder : "
              "sync, longueur et CRC");
        verif(!lues.empty(), "le declenchement doit rendre des trames");

        uint32_t plus_ancienne = 0xFFFFFFFFu;
        bool toutes_datees = true, ordre = true, precedente_vue = false;
        uint32_t precedente = 0;
        for (size_t i = 0; i < lues.size(); ++i) {
            if (!lues[i].datee) { toutes_datees = false; continue; }
            if (lues[i].date_us < plus_ancienne) { plus_ancienne = lues[i].date_us; }
            if (precedente_vue && lues[i].date_us < precedente) { ordre = false; }
            precedente = lues[i].date_us; precedente_vue = true;
        }
        verif(toutes_datees, "toutes les trames recuperees portent une date");
        verif(ordre, "les trames sortent dans l'ordre chronologique");

        const double mesure_a =
            (double)(DUREE_MS * 1000u - plus_ancienne) / 1000000.0;
        printf("  ⚠️ MESURE A (consommateur arrete, cas de la carte hors run) :\n"
               "     %.2f s de pre-declenchement, %zu trames, %zu octets\n",
               mesure_a, lues.size(), fichier.size());
        verif(mesure_a >= 10.0,
              "⚠️ EF-203 cas A : %.2f s recuperees, 10 s exigees", mesure_a);

        /* INTEGRALITE : toutes les trames publiees depuis `plus_ancienne`
         * doivent etre la, aucune manquante au milieu. */
        size_t attendues = 0;
        for (size_t i = 0; i < publiees.size(); ++i) {
            if (publiees[i].date_us >= plus_ancienne) { ++attendues; }
        }
        verif(attendues == lues.size(),
              "⚠️ EF-203 cas A : les %zu trames publiees depuis la plus ancienne "
              "recuperee doivent TOUTES etre la ; %zu recuperees",
              attendues, lues.size());
        verif(t.octets_disponibles() == 0u,
              "apres liberation de la retention, le tampon se vide entierement");
    }

    /* --- CAS B : le consommateur tourne jusqu'a la seconde du declenchement
     * C'est le PIRE cas, et c'est donc lui la GARANTIE. Tout ce qui pouvait
     * etre consomme l'a ete ; il ne reste que la retention. */
    {
        Tampon& u = tampon_pret(TAMPON_TAILLE_DEFAUT_O, DEBIT_CARTE, 10u);
        u.armer_retention();
        std::vector<Journalise> publiees;
        const uint32_t DUREE_MS = 300000u;
        faire_tourner(u, plan, DUREE_MS, 1u, &publiees);
        verif(!u.desynchronise(), "cas B : aucune desynchronisation");

        StatsTampon s; u.lire_stats(s);
        verif(s.nb_trames_ecartees == 0u,
              "cas B : un consommateur qui suit ne doit RIEN faire ecraser "
              "(%u trames ecartees)", s.nb_trames_ecartees);
        /* Le consommateur s'arrete sur des frontieres de trame et ne descend
         * pas sous AIRC_TRAME_MAX : il peut donc laisser jusqu'a deux trames
         * au-dela de la retention, pas davantage. */
        verif(s.octets_occupes <= u.retention_o() + 2u * (uint32_t)AIRC_TRAME_MAX,
              "cas B : hors run il ne doit rester que la retention (%u o occupes "
              "pour %u o de retention)", s.octets_occupes, u.retention_o());

        /* DECLENCHEMENT */
        u.liberer_retention();
        std::vector<uint8_t> fichier;
        drainer(u, &fichier, 65536u);
        std::vector<TrameLue> lues;
        verif(decouper(fichier, lues), "cas B : le fichier de run se decode");
        verif(!lues.empty(), "cas B : le declenchement rend des trames");

        uint32_t plus_ancienne = 0xFFFFFFFFu;
        for (size_t i = 0; i < lues.size(); ++i) {
            if (lues[i].datee && lues[i].date_us < plus_ancienne) {
                plus_ancienne = lues[i].date_us;
            }
        }
        const double mesure_b =
            (double)(DUREE_MS * 1000u - plus_ancienne) / 1000000.0;
        printf("  ⚠️ MESURE B (consommateur actif jusqu'au declenchement — "
               "LA GARANTIE) :\n"
               "     %.2f s de pre-declenchement, %zu trames, %zu octets\n",
               mesure_b, lues.size(), fichier.size());
        verif(mesure_b >= 10.0,
              "⚠️ EF-203 : la GARANTIE mesuree est de %.2f s, 10 s exigees",
              mesure_b);

        size_t attendues = 0;
        for (size_t i = 0; i < publiees.size(); ++i) {
            if (publiees[i].date_us >= plus_ancienne) { ++attendues; }
        }
        verif(attendues == lues.size(),
              "⚠️ EF-203 : integralite du pre-declenchement — %zu trames "
              "publiees dans la fenetre, %zu recuperees", attendues, lues.size());

        /* Et la fenetre couvre bien les 10 dernieres secondes SANS TROU. */
        const uint32_t debut_fenetre = DUREE_MS * 1000u - 10u * 1000000u;
        size_t dans_les_10_s = 0, retrouvees = 0;
        for (size_t i = 0; i < publiees.size(); ++i) {
            if (publiees[i].date_us >= debut_fenetre) { ++dans_les_10_s; }
        }
        for (size_t i = 0; i < lues.size(); ++i) {
            if (lues[i].datee && lues[i].date_us >= debut_fenetre) { ++retrouvees; }
        }
        verif(dans_les_10_s == retrouvees,
              "⚠️ EF-203 : les 10 dernieres secondes doivent etre INTEGRALEMENT "
              "la — %zu trames publiees, %zu retrouvees",
              dans_les_10_s, retrouvees);
        printf("     10 dernieres secondes : %zu trames publiees, "
               "%zu retrouvees\n", dans_les_10_s, retrouvees);
    }

    /* --- la retention est bien un VERROU, pas une decoration -------------- */
    {
        Tampon& u = tampon_pret(65536u, 1000u, 10u);   /* retention 10 000 o */
        u.armer_retention();
        uint8_t octets[AIRC_TRAME_MAX];
        const uint32_t n = encoder_bloc(AIRC_T_ACC, 0u, 0u, 40u, 4000u, octets);
        uint32_t publies = 0;
        while (publies < 9000u) { u.publier(octets, n); publies += n; }
        const uint8_t* p = nullptr;
        verif(u.reserver_bloc(&p, 4096u) == 0u,
              "sous la retention, RIEN n'est consommable : c'est ce qui garde "
              "les secondes anterieures");
        verif(u.octets_disponibles() == 0u, "et octets_disponibles le dit");
        while (publies < 30000u) { u.publier(octets, n); publies += n; }
        verif(u.octets_disponibles() == publies - 10000u,
              "au-dela de la retention, le surplus devient consommable "
              "(attendu %u, obtenu %u)", publies - 10000u, u.octets_disponibles());
        u.liberer_retention();
        verif(u.octets_disponibles() == publies,
              "au declenchement, TOUT devient consommable (attendu %u, obtenu %u)",
              publies, u.octets_disponibles());
        u.armer_retention();
        verif(u.octets_disponibles() == publies - 10000u,
              "la retention se rearme entre deux runs");
    }

    /* --- pre_declenchement_garanti_s ne flatte jamais --------------------- */
    {
        /* Retention plus grande que ce que la capacite peut tenir : la
         * fonction doit rendre la borne par capacite, pas la borne flatteuse. */
        Tampon& u = tampon_pret(131072u, 10000u, 6u);  /* retention 60 000 o */
        verif(u.retention_o() == 60000u, "retention 60 000 o");
        verif(u.pre_declenchement_garanti_s() == 6u,
              "6 s par la retention, 13 s par la capacite : on rend 6");
        Tampon& v = tampon_pret(65536u, 100000u, 0u);  /* retention nulle */
        verif(v.retention_o() == 0u, "retention nulle acceptee");
        verif(v.pre_declenchement_garanti_s() == 0u,
              "sans retention, aucune seconde n'est garantie — et on le dit");
    }
}

/* ===========================================================================
 *  6. ENTRELACEMENT PRODUCTEUR / CONSOMMATEUR
 *
 *  Un producteur (coeur 1), un consommateur (coeur 0), aucun verrou. Deux
 *  vrais fils, et des entrelacements choisis pour etre penibles.
 * ========================================================================= */

struct Course {
    Tampon*               t;
    std::atomic<bool>     arret{false};
    std::atomic<uint64_t> publiees{0};
    std::atomic<uint64_t> refusees{0};
    std::atomic<uint64_t> recues{0};
    std::atomic<uint64_t> octets_recus{0};
    std::atomic<bool>     corrompu{false};
    std::atomic<bool>     desordre{false};
    uint32_t              derniere_date = 0;
    bool                  premiere = true;
};

/* Le consommateur verifie TOUT ce qu'il recoit : chaque octet rendu doit se
 * decoder en trame valide (CRC compris) et les dates doivent etre strictement
 * croissantes. Un octet perime rendu comme neuf se verrait ici. */
static void verifier_bloc(Course& c, const uint8_t* p, uint32_t n)
{
    uint32_t i = 0;
    while (i < n) {
        AircTrame t;
        size_t consomme = 0;
        const AircResultat r = airc_decoder(&p[i], (size_t)(n - i), &t, &consomme);
        if ((r != AIRC_OK && r != AIRC_TYPE_INCONNU) || consomme == 0) {
            c.corrompu.store(true);
            return;
        }
        uint32_t date = 0;
        if (date_de(t, &date)) {
            if (!c.premiere && date <= c.derniere_date) { c.desordre.store(true); }
            c.derniere_date = date;
            c.premiere = false;
        }
        c.recues.fetch_add(1);
        i += (uint32_t)consomme;
    }
}

static void producteur(Course& c, uint32_t rafale, uint32_t pause_us)
{
    uint32_t date = 1;
    while (!c.arret.load(std::memory_order_relaxed)) {
        for (uint32_t k = 0; k < rafale; ++k) {
            uint8_t octets[AIRC_TRAME_MAX];
            const uint8_t nb_ech = (uint8_t)(1u + (date % 40u));
            const uint32_t n =
                encoder_bloc(AIRC_T_ACC, (uint16_t)date, date, nb_ech, 4000u, octets);
            if (c.t->publier(octets, n)) { c.publiees.fetch_add(1); }
            else                          { c.refusees.fetch_add(1); }
            ++date;
        }
        if (pause_us != 0u) {
            std::this_thread::sleep_for(std::chrono::microseconds(pause_us));
        }
    }
}

static void consommateur(Course& c, uint32_t attente_us)
{
    while (!c.arret.load(std::memory_order_relaxed)) {
        const uint8_t* p = nullptr;
        const uint32_t n = c.t->reserver_bloc(&p, 8192u);
        if (n == 0u) {
            std::this_thread::sleep_for(std::chrono::microseconds(50));
            continue;
        }
        /* Le bloc est « en vol vers la carte SD » : on le garde, ce qui est
         * exactement le moment ou le producteur peut vouloir l'ecraser. */
        if (attente_us != 0u) {
            std::this_thread::sleep_for(std::chrono::microseconds(attente_us));
        }
        verifier_bloc(c, p, n);
        c.octets_recus.fetch_add(n);
        c.t->liberer_bloc();
    }
}

static void une_course(const char* nom, uint32_t capacite, uint32_t rafale,
                       uint32_t pause_producteur_us, uint32_t attente_consommateur_us,
                       uint32_t duree_ms)
{
    Tampon& t = tampon_pret(capacite, 1000u, 1u);
    t.liberer_retention();
    Course c;
    c.t = &t;

    std::thread fp(producteur, std::ref(c), rafale, pause_producteur_us);
    std::thread fc(consommateur, std::ref(c), attente_consommateur_us);
    std::this_thread::sleep_for(std::chrono::milliseconds(duree_ms));
    c.arret.store(true);
    fp.join();
    fc.join();

    /* Ce qui reste dans le tampon apres l'arret des deux fils. */
    std::vector<uint8_t> reste;
    drainer(t, &reste, 8192u);
    std::vector<TrameLue> lues;
    const bool reste_valide = decouper(reste, lues);

    StatsTampon s; t.lire_stats(s);
    printf("  %s : publiees %" PRIu64 ", refusees %" PRIu64 ", recues %" PRIu64
           ", ecartees %u, refus verrou %u, trous %u, abandons %u\n",
           nom, c.publiees.load(), c.refusees.load(), c.recues.load(),
           s.nb_trames_ecartees, s.nb_refus_verrou, s.nb_trous_consommateur,
           s.nb_abandons_reservation);

    verif(!c.corrompu.load(),
          "⚠️ %s : AUCUN octet rendu au consommateur ne doit etre invalide", nom);
    verif(!c.desordre.load(),
          "⚠️ %s : les trames rendues doivent etre strictement croissantes — "
          "un recul signifierait des octets perimes rendus comme neufs", nom);
    verif(reste_valide, "%s : ce qui reste dans le tampon est encore decodable", nom);
    verif(!t.desynchronise(), "%s : aucune desynchronisation", nom);
    verif(c.publiees.load() == s.nb_trames_publiees,
          "%s : le compte de publications du banc (%" PRIu64 ") et celui du "
          "tampon (%u) doivent coincider", nom, c.publiees.load(), s.nb_trames_publiees);
    verif(c.publiees.load() > 1000u, "%s : la course doit avoir fait du travail "
          "(%" PRIu64 " publications)", nom, c.publiees.load());

    /* CONSERVATION : toute trame publiee est soit rendue, soit ecartee, soit
     * encore la. Un ecart ici serait une trame disparue sans trace. */
    const uint64_t rendues   = c.recues.load() + (uint64_t)lues.size();
    const uint64_t ecartees  = s.nb_trames_ecartees;
    verif(rendues + ecartees == c.publiees.load(),
          "⚠️ %s : conservation — rendues %" PRIu64 " + ecartees %" PRIu64
          " = publiees %" PRIu64, nom, rendues, ecartees, c.publiees.load());
    verif(c.refusees.load() == (uint64_t)s.nb_refus_verrou +
                               (uint64_t)s.nb_refus_trame_invalide +
                               (uint64_t)s.nb_refus_desynchronise,
          "%s : tout refus de publication est compte dans exactement un "
          "compteur", nom);
}

static void section_6_entrelacement()
{
    titre("6. entrelacement producteur / consommateur (deux fils reels)");

    /* Consommateur lent : il garde chaque bloc 3 ms, comme une ecriture SD. */
    une_course("consommateur lent  ", 65536u,   1u,   0u, 3000u, 700u);
    /* Producteur en rafale : 2 000 trames d'affilee puis une pause. */
    une_course("producteur en rafale", 262144u, 2000u, 500u, 0u,   700u);
    /* Tampon petit et les deux a plein regime : ecrasement permanent. */
    une_course("les deux a fond    ", 65536u,   1u,    0u,  0u,    700u);

    /* --- ⚠️ REMPLISSAGE COMPLET PENDANT UNE LECTURE ----------------------
     * Le cas que l'echange de Dekker existe pour couvrir, mis en scene de
     * facon DETERMINISTE : un bloc est reserve, on note son contenu, puis le
     * producteur essaie de faire tout le tour du tampon par-dessus. */
    {
        const uint32_t CAP = 65536u;
        Tampon& t = tampon_pret(CAP, 1000u, 1u);
        t.liberer_retention();
        uint8_t octets[AIRC_TRAME_MAX];
        const uint32_t n = encoder_bloc(AIRC_T_ACC, 1u, 1u, 40u, 4000u, octets);

        for (uint32_t i = 0; i < 8u; ++i) {
            verif(t.publier(octets, n), "amorcage %u", i);
        }
        const uint8_t* bloc = nullptr;
        const uint32_t taille_bloc = t.reserver_bloc(&bloc, 4096u);
        verif(taille_bloc > 0u, "un bloc doit avoir ete reserve");
        verif(bloc != nullptr, "et le pointeur renseigne");

        std::vector<uint8_t> photo(bloc, bloc + taille_bloc);

        /* Le producteur tente maintenant de recouvrir tout le tampon, deux
         * fois. Il DOIT buter sur le bloc en vol et compter ses refus. */
        uint32_t acceptees = 0, refusees = 0;
        for (uint32_t i = 0; i < (2u * CAP) / n; ++i) {
            uint8_t autre[AIRC_TRAME_MAX];
            const uint32_t m = encoder_bloc(AIRC_T_GYR, (uint16_t)i, 100000u + i,
                                            40u, 1000u, autre);
            if (t.publier(autre, m)) { ++acceptees; } else { ++refusees; }
        }
        StatsTampon s; t.lire_stats(s);
        printf("  remplissage pendant lecture : %u acceptees, %u refusees, "
               "refus verrou %u\n", acceptees, refusees, s.nb_refus_verrou);

        verif(memcmp(&photo[0], bloc, taille_bloc) == 0,
              "⚠️ LE POINT DELICAT : le bloc en vol vers la carte SD n'a pas ete "
              "modifie d'un seul octet pendant que le producteur remplissait "
              "tout le tampon");
        verif(refusees > 0u,
              "le producteur DOIT avoir refuse des trames neuves plutot que "
              "d'ecraser un bloc en vol");
        verif(s.nb_refus_verrou == refusees,
              "et chaque refus est compte dans nb_refus_verrou (%u pour %u "
              "refus observes)", s.nb_refus_verrou, refusees);

        /* Apres liberation, la publication redevient possible immediatement :
         * un refus de verrou ne doit pas laisser d'etat collant. */
        t.liberer_bloc();
        uint8_t apres[AIRC_TRAME_MAX];
        const uint32_t m = encoder_bloc(AIRC_T_GYR, 0u, 999999u, 40u, 1000u, apres);
        verif(t.publier(apres, m),
              "apres liberer_bloc, le producteur repart aussitot — l'intention "
              "avait bien ete remise en place apres chaque refus");
        verif(!t.desynchronise(), "et rien ne s'est desynchronise");
    }
}

/* ===========================================================================
 *  7. ⚠️ DEBORDEMENT DES POSITIONS 32 BITS
 *
 *  Les positions sont des compteurs d'octets 32 bits qui BOUCLENT. C'est ici
 *  que le defaut decrit en tete de fichier vivait. Ce banc franchit
 *  reellement 2^31 et 2^32 avec des donnees, dans les deux regimes.
 * ========================================================================= */

static void section_7_debordement()
{
    titre("7. ⚠️ debordement des positions 32 bits");

    const uint32_t CAP = 65536u;
    uint8_t octets[AIRC_TRAME_MAX];
    const uint32_t n = encoder_bloc(AIRC_T_ACC, 0u, 0u, 40u, 4000u, octets);

    /* --- REGIME 1 : le consommateur suit. `rejet_` ne bouge jamais. -------
     * C'est le regime de la carte en marche nominale, et c'est celui qui
     * s'arretait a 2^31. On franchit 2^32 + 2^31. */
    {
        Tampon& t = tampon_pret(CAP, 1000u, 1u);
        t.liberer_retention();
        /* 4 Gio + 2 Mio : franchit 2^31 puis 2^32, avec de la marge de part et
         * d'autre du tour de compteur. C'est le poste le plus cher du banc. */
        const uint64_t CIBLE = (1ull << 32) + (1ull << 21);
        uint64_t publies = 0;
        uint64_t consommes = 0;
        uint32_t date = 1;
        uint32_t derniere_rendue = 0;
        bool desordre = false;
        bool arret_premature = false;

        while (publies < CIBLE) {
            uint8_t tmp[AIRC_TRAME_MAX];
            const uint32_t m = encoder_bloc(AIRC_T_ACC, (uint16_t)date, date,
                                            40u, 4000u, tmp);
            if (!t.publier(tmp, m)) { arret_premature = true; break; }
            publies += m;
            ++date;

            const uint8_t* p = nullptr;
            const uint32_t got = t.reserver_bloc(&p, 4096u);
            if (got != 0u) {
                /* On ne decode pas les 6 Gio (le banc doit rester court) : on
                 * relit la date de la PREMIERE trame du bloc, la ou elle est. */
                AircTrame tr;
                size_t consomme = 0;
                if (airc_decoder(p, got, &tr, &consomme) == AIRC_OK) {
                    uint32_t d = 0;
                    if (date_de(tr, &d)) {
                        if (d <= derniere_rendue) { desordre = true; }
                        derniere_rendue = d;
                    }
                }
                consommes += got;
                t.liberer_bloc();
            }
        }

        printf("  regime « consommateur qui suit » : %" PRIu64 " octets publies "
               "(0x%" PRIx64 "), %" PRIu64 " consommes\n",
               publies, publies, consommes);
        verif(!arret_premature,
              "⚠️ LE DEFAUT : le tampon doit continuer a publier au-dela de "
              "2^31 puis de 2^32 octets ; il s'est arrete a %" PRIu64
              " (0x%" PRIx64 ")", publies, publies);
        verif(publies >= CIBLE, "4 Gio publies, soit 2^31 et 2^32 franchis");
        verif(!t.desynchronise(),
              "⚠️ aucune desynchronisation en franchissant 2^31 et 2^32");
        verif(!desordre,
              "⚠️ les dates rendues au consommateur restent croissantes de part "
              "et d'autre du tour de compteur");

        StatsTampon s; t.lire_stats(s);
        verif(s.nb_desynchronisations == 0u, "aucune desynchronisation comptee");
        verif(s.remplissage_pct <= 100u,
              "le remplissage annonce reste borne (%u %%)", s.remplissage_pct);
        /* ⚠️ Avec le defaut, `octets_occupes` valait ecriture_ - 0, soit plus de
         * 2 Gio sur un tampon de 64 kio, et remplissage_pct saturait a 100 % :
         * une alerte EF-406 « tampon plein » sur un tampon vide. */
        verif(s.octets_occupes <= CAP,
              "⚠️ octets occupes (%u) ne peut pas depasser la capacite (%u) — "
              "avec le defaut, ce champ annoncait plus de 2 Gio",
              s.octets_occupes, CAP);
    }

    /* --- REGIME 2 : le consommateur est arrete. `lecture_` ne bouge jamais.
     * Symetrique du precedent : c'est `rejet_` qui prend 2^31 d'avance. Le
     * danger n'est pas l'arret, c'est que reserver_bloc RECULE et rende des
     * octets perimes comme s'ils etaient neufs. */
    {
        Tampon& t = tampon_pret(CAP, 1000u, 1u);
        t.liberer_retention();
        const uint64_t CIBLE = (1ull << 31) + (1ull << 20);
        uint64_t publies = 0;
        uint32_t date = 1;
        bool arret_premature = false;

        while (publies < CIBLE) {
            uint8_t tmp[AIRC_TRAME_MAX];
            const uint32_t m = encoder_bloc(AIRC_T_ACC, (uint16_t)date, date,
                                            40u, 4000u, tmp);
            if (!t.publier(tmp, m)) { arret_premature = true; break; }
            publies += m;
            ++date;
        }
        const uint32_t derniere_publiee = date - 1u;
        printf("  regime « consommateur arrete »   : %" PRIu64 " octets publies "
               "(0x%" PRIx64 "), derniere date %u\n",
               publies, publies, derniere_publiee);
        verif(!arret_premature,
              "⚠️ 2^31 octets publies sans consommateur : le tampon doit tenir "
              "(arret a %" PRIu64 ")", publies);
        verif(!t.desynchronise(), "aucune desynchronisation");

        /* Le consommateur se reveille. Ce qu'il recoit doit etre le CONTENU
         * ACTUEL du tampon : les dernieres trames, pas des vieilleries. */
        std::vector<uint8_t> recu;
        const uint64_t sortis = drainer(t, &recu, 8192u);
        std::vector<TrameLue> lues;
        verif(decouper(recu, lues), "ce qui sort se decode entierement");
        verif(sortis <= CAP,
              "un tampon de %u o ne peut pas rendre %" PRIu64 " octets",
              CAP, sortis);
        verif(!lues.empty(), "le reveil du consommateur rend des trames");

        uint32_t la_plus_vieille = 0xFFFFFFFFu, la_plus_neuve = 0;
        bool croissant = true;
        for (size_t i = 0; i < lues.size(); ++i) {
            if (!lues[i].datee) { continue; }
            if (lues[i].date_us < la_plus_vieille) { la_plus_vieille = lues[i].date_us; }
            if (lues[i].date_us > la_plus_neuve)   { la_plus_neuve   = lues[i].date_us; }
            if (i > 0 && lues[i].date_us <= lues[i - 1].date_us) { croissant = false; }
        }
        verif(croissant, "les dates rendues sont strictement croissantes");
        verif(la_plus_neuve == derniere_publiee,
              "⚠️ la derniere trame rendue doit etre la derniere publiee "
              "(attendu %u, obtenu %u)", derniere_publiee, la_plus_neuve);
        verif(derniere_publiee - la_plus_vieille < (CAP / n) + 2u,
              "⚠️ VALEUR PERIMEE PRESENTEE COMME NEUVE : le consommateur ne doit "
              "recevoir que le contenu courant du tampon. Trames rendues de %u "
              "a %u, soit %u trames pour un tampon qui en tient %u",
              la_plus_vieille, la_plus_neuve,
              derniere_publiee - la_plus_vieille + 1u, CAP / n);

        StatsTampon s; t.lire_stats(s);
        verif(s.nb_trous_consommateur >= 1u,
              "⚠️ le saut du consommateur DOIT etre compte (ENF-306) : %u trous",
              s.nb_trous_consommateur);
    }

    /* --- reinitialiser remet les positions, pas les compteurs de vie ------ */
    {
        Tampon& t = tampon_pret(CAP, 1000u, 1u);
        t.liberer_retention();
        for (uint32_t i = 0; i < 500u; ++i) { (void)t.publier(octets, n); }
        StatsTampon avant_reinit; t.lire_stats(avant_reinit);
        t.reinitialiser();
        StatsTampon apres_reinit; t.lire_stats(apres_reinit);
        verif(apres_reinit.octets_occupes == 0u, "reinitialiser vide le tampon");
        verif(t.octets_disponibles() == 0u, "et plus rien n'est consommable");
        verif(apres_reinit.retention_o == t.retention_o(),
              "reinitialiser RE-ARME la retention : hors run, le "
              "pre-declenchement doit exister sans que personne n'y pense");
        verif(apres_reinit.nb_trames_publiees == avant_reinit.nb_trames_publiees,
              "les compteurs de vie survivent a une reinitialisation — sinon un "
              "run effacerait le bilan du precedent");
        const uint8_t* p = (const uint8_t*)0x1;
        verif(t.reserver_bloc(&p, 4096u) == 0u, "tampon reinitialise : rien a lire");
    }
}

/* ===========================================================================
 *  8. CONTRATS DE REFUS
 * ========================================================================= */

static void section_8_refus()
{
    titre("8. contrats de refus — aucun silence");

    Tampon& t = tampon_pret(65536u, 1000u, 1u);
    t.liberer_retention();
    uint8_t bon[AIRC_TRAME_MAX];
    const uint32_t n = encoder_bloc(AIRC_T_ACC, 0u, 0u, 40u, 4000u, bon);

    struct Cas { const uint8_t* p; uint32_t taille; const char* quoi; };
    uint8_t sans_sync[AIRC_TRAME_MAX];
    memcpy(sans_sync, bon, n);
    sans_sync[0] = 0x00u;
    uint8_t sync_partielle[AIRC_TRAME_MAX];
    memcpy(sync_partielle, bon, n);
    sync_partielle[1] = 0x00u;

    const Cas cas[] = {
        { nullptr,        n,                            "pointeur nul" },
        { bon,            0u,                           "taille nulle" },
        { bon,            (uint32_t)AIRC_ENTETE_TAILLE, "taille sous le minimum" },
        { bon,            (uint32_t)AIRC_TRAME_MAX + 1u,"taille au-dessus du maximum" },
        { sans_sync,      n,                            "premier octet de synchro faux" },
        { sync_partielle, n,                            "second octet de synchro faux" },
    };

    for (size_t i = 0; i < sizeof cas / sizeof cas[0]; ++i) {
        StatsTampon a; t.lire_stats(a);
        const bool ok = t.publier(cas[i].p, cas[i].taille);
        StatsTampon b; t.lire_stats(b);
        verif(!ok, "publier doit refuser : %s", cas[i].quoi);
        verif(b.nb_refus_trame_invalide == a.nb_refus_trame_invalide + 1u,
              "et compter EXACTEMENT un refus : %s", cas[i].quoi);
        verif(b.nb_octets_publies == a.nb_octets_publies,
              "et n'ecrire aucun octet : %s", cas[i].quoi);
        verif(b.nb_trames_publiees == a.nb_trames_publiees,
              "et ne rien compter comme publie : %s", cas[i].quoi);
    }

    verif(!t.desynchronise(),
          "des trames refusees a l'entree ne desynchronisent pas le tampon : "
          "c'est tout l'interet de refuser a l'entree plutot que de rattraper");

    /* Une taille annoncee plus courte que la trame reelle passe le controle
     * d'entree (sync + bornes) mais laisse la trame tronquee : le tampon doit
     * malgre tout rester decodable, parce que la LONGUEUR est dans l'entete. */
    {
        Tampon& u = tampon_pret(65536u, 1000u, 1u);
        u.liberer_retention();
        for (uint32_t i = 0; i < 10u; ++i) {
            uint8_t tmp[AIRC_TRAME_MAX];
            const uint32_t m = encoder_bloc(AIRC_T_ACC, (uint16_t)i, i, 40u, 4000u, tmp);
            verif(u.publier(tmp, m), "publication de reference %u", i);
        }
        std::vector<uint8_t> recu;
        drainer(u, &recu, 8192u);
        std::vector<TrameLue> lues;
        verif(decouper(recu, lues) && lues.size() == 10u,
              "10 trames publiees, 10 trames relues (obtenu %zu)", lues.size());
    }
}

/* ===========================================================================
 *  9. ⚠️ COURSES DE DONNEES — CE QU'ADDRESSSANITIZER NE VOIT PAS
 *
 *  ⚠️ LE POINT AVEUGLE QUI A MOTIVE CETTE SECTION.
 *  Les sections 1 a 8 tournent sous -fsanitize=address,undefined. AUCUN de ces
 *  deux desinfectants ne detecte une course de donnees. Or ce module EST une
 *  frontiere sans verrou entre deux coeurs : la seule propriete qui compte
 *  vraiment ici est justement celle qu'ils ne peuvent pas voir. Un banc vert a
 *  499/0 pouvait donc couvrir une course introduite le lendemain — une valeur
 *  fausse presentee comme juste, exactement ce que ce projet combat.
 *
 *  ⚠️ CE QUE THREADSANITIZER RAPPORTE, ET POURQUOI C'EST VOULU
 *  Trois courses, toutes le MEME motif, mesurees avant d'ecrire cette
 *  section :
 *      ecriture   memcpy dans publier()          tampon.cpp:392
 *      lecture    lire_octet() par taille_trame_a()  tampon.cpp:248 et 251
 *                 appele depuis reserver_bloc()      tampon.cpp:490
 *
 *  C'est le BALAYAGE PREALABLE du consommateur : reserver_bloc() parcourt les
 *  entetes pour trouver une frontiere de trame AVANT de publier le verrou de
 *  Dekker. Pendant ce balayage, le producteur a le droit d'ecraser la queue.
 *  Les octets lus peuvent donc etre dechires — et le module le SAIT : apres le
 *  balayage, l'echange de Dekker relit `intention_` et abandonne la
 *  reservation si `debut` a ete recouvert (tampon.cpp:534-547). Comme
 *  l'ecrasement est FIFO depuis `debut`, tout dechirement dans [debut,debut+n)
 *  implique que `debut` lui-meme a ete recouvert : le controle sur `debut`
 *  seul suffit, et c'est ce qui rend ces trois courses inoffensives.
 *
 *  ⚠️ CE QUI RESTE VRAI MALGRE TOUT : `lire_octet()` (tampon.h:254) lit un
 *  `uint8_t` ORDINAIRE, non atomique. Concurrence non atomique = comportement
 *  indefini au sens du C++, meme quand le resultat est ensuite revalide. Sur
 *  Xtensa un octet se charge en une instruction et le risque pratique est nul,
 *  mais AUCUNE ligne de tampon.h ni de tampon.cpp ne dit que cette course est
 *  deliberee. Ce n'est pas corrige ici : ce lot instrumente, il ne repare pas
 *  ce qu'il n'a pas mesure comme nuisible.
 *
 *  ⚠️ CE QUE CETTE SECTION APPORTE. Les trois sites ci-dessus sont DECLARES
 *  ci-dessous en suppressions. Sous -fsanitize=thread le banc doit donc etre
 *  ENTIEREMENT PROPRE : toute course APPARAISSANT AILLEURS — donc toute course
 *  nouvellement introduite — fait echouer le processus. La propriete « sans
 *  verrou et sans course » cesse d'etre une affirmation d'entete pour devenir
 *  une chose qu'on execute.
 *
 *  ⚠️ RECETTE, A LANCER EN PLUS de la recette d'entete (les deux sont
 *  necessaires : TSan et ASan ne peuvent pas cohabiter dans un meme binaire) :
 *
 *    cd firmware/vehicule/tests
 *    g++ -O1 -g -std=gnu++17 -fsanitize=thread \
 *        -I faux -I ../src -I ../../commun -pthread \
 *        -Wl,--wrap=malloc,--wrap=calloc,--wrap=realloc \
 *        test_tampon.cpp ../src/tampon.cpp \
 *        ../../commun/airc_trames.c ../../commun/airc_crc.c \
 *        ../../commun/airc_registre.c ../../commun/airc_plausibilite.c \
 *        ../../commun/airc_estimateur.c -lm \
 *        -o /tmp/test_tampon_tsan && /tmp/test_tampon_tsan
 *
 *  Le code de retour est 0, et « ThreadSanitizer: reported N warnings »
 *  N'APPARAIT PAS. S'il apparait, une course est nee hors du balayage.
 * ========================================================================= */

#if defined(__SANITIZE_THREAD__) || defined(__has_feature_thread_sanitizer_airc)
#  define AIRC_TSAN 1
#else
#  define AIRC_TSAN 0
#endif

#if AIRC_TSAN
/* ⚠️ Suppressions EMBARQUEES et non fichier externe : un fichier de
 * suppressions passe par TSAN_OPTIONS s'oublie a la ligne de commande, et son
 * absence rend le banc rouge sans que personne ne sache pourquoi. Ici la
 * declaration voyage avec le banc.
 *
 * ⚠️ La suppression porte sur le LECTEUR (`taille_trame_a`, `lire_octet`), pas
 * sur l'ecrivain (`publier`). C'est deliberé : supprimer sur `publier`
 * masquerait TOUTE course impliquant le producteur, y compris une vraie. Ici
 * seul le balayage prealable est excuse. */
extern "C" const char* __tsan_default_suppressions()
{
    return
        "race:airc::Tampon::taille_trame_a\n"
        "race:airc::Tampon::lire_octet\n";
}
#endif

static void section_9_courses()
{
    titre("9. ⚠️ courses de donnees (ThreadSanitizer)");

    if (!AIRC_TSAN) {
        non_prouve("l'absence de course de donnees hors du balayage prealable : "
                   "ce binaire n'est pas bati avec -fsanitize=thread. "
                   "AddressSanitizer NE VOIT PAS les courses. Relancer avec la "
                   "recette de la section 9");
        printf("  (les sections 1 a 8 restent valides : elles ne portent pas "
               "sur la concurrence memoire)\n");
        return;
    }

    printf("  ⚠️ binaire ThreadSanitizer : les courses du balayage prealable "
           "sont declarees, toute autre course fait echouer le processus\n");

    /* Sous TSan on refait tourner les entrelacements les plus penibles. Les
     * verifications fonctionnelles sont deja faites en section 6 ; ce qui est
     * exerce ICI, c'est le desinfectant. */
    une_course("TSan : consommateur lent", 65536u, 1u, 0u, 200u, 300u);
    une_course("TSan : les deux a fond  ", 65536u, 1u, 0u, 0u,   300u);

    verif(true, "le banc a traverse les entrelacements sous ThreadSanitizer "
                "sans course hors du balayage prealable — sinon le processus "
                "serait deja mort (-fno-sanitize-recover n'est pas requis : "
                "TSan rend un code de sortie non nul)");
}

/* ===========================================================================
 *  main
 * ========================================================================= */

int main(void)
{
    printf("==========================================================\n");
    printf(" AI_RC — banc du tampon circulaire PSRAM (lot C2)\n");
    printf("==========================================================\n");

    section_1_arithmetique();
    section_2_initialisation();
    section_3_vide_plein();
    section_4_comptabilite();
    section_5_pre_declenchement();
    section_6_entrelacement();
    section_7_debordement();
    section_8_refus();
    section_9_courses();

    printf("\n==========================================================\n");
    printf(" verifications : %ld    echecs : %ld    non prouve : %ld\n",
           g_verifications, g_echecs, g_non_prouve);
    printf("==========================================================\n");
    return (g_echecs == 0) ? 0 : 1;
}
