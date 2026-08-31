/* ===========================================================================
 *  AI_RC — banc COBS (encadrement USB station sol -> PC, IF-02)
 *
 *  POURQUOI CE FICHIER EXISTE : inventaire.md §4.7, lot S1.
 *  « Un decodeur COBS faux corromprait TOUT le flux vers le PC sans qu'aucun
 *    CRC ne s'en apercoive, puisque le CRC est A L'INTERIEUR du bloc
 *    encadre. » COBS est donc le PREMIER banc de ce lot.
 *
 *  `cobs.cpp` ne depend de rien (ni Arduino, ni allocation) : ce banc
 *  compile et lie le VRAI fichier de la carte, via le filtre natif de
 *  `platformio.ini` (`test_build_src` + `build_src_filter`) — jamais une
 *  copie.
 *
 *  L'ENTREE EST HOSTILE AU SENS STRICT (CDC EF-501, EF-505) : c'est un canal
 *  radio bruite qui alimente ce decodeur. Ce banc verifie donc autant les cas
 *  BIEN FORMES (round-trip) que les cas MALFORMES (troncature, debordement,
 *  resynchronisation) : un decodeur qui plante, deborde ou avale un octet
 *  silencieusement sur une entree pourrie est aussi grave qu'un mauvais
 *  round-trip.
 *
 *  CAS LIMITES EXIGES PAR inventaire.md :
 *    - octet nul en tete, octet nul en queue
 *    - sequence de 254 octets non nuls (frontiere du groupe 0xFF)
 *    - bloc vide
 *    - bloc de longueur maximale (AIRC_COBS_BLOC_MAX = 300)
 *
 *  VECTEUR DE REFERENCE : `tests/vecteurs/cobs_reference.json` porte les
 *  memes cas, EN HEXADECIMAL, produits par CE MEME `airc_cobs_encoder()`.
 *  P6 (« decoder le COBS cote PC ») s'en sert pour prouver que
 *  `pc/ingest.py` decode a l'identique. Si `cobs.cpp` change de comportement,
 *  ce banc ET le vecteur divergent ensemble — les deux se regenerent par
 *  `tests/vecteurs/regenerer.sh` (documente dans le fichier lui-meme).
 *
 *  COMPILATION :
 *    cd firmware/sol && ../../.venv-pio/bin/pio test -e native -f test_cobs
 *  (ou sans -f pour tous les bancs). Jamais « pio test » seul : voir la
 *  note ⚠️ AUCUN LOT NE FLASHE dans platformio.ini.
 *  ========================================================================= */

#include "cobs.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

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

static void verifier_egal_u(unsigned long obtenu, unsigned long attendu,
                            const char *libelle)
{
    g_verifs++;
    if (obtenu != attendu) {
        g_echecs++;
        printf("  ECHEC : %s — attendu %lu, obtenu %lu\n", libelle, attendu, obtenu);
    }
}

/* ---------------------------------------------------------------------------
 *  Aides
 * ------------------------------------------------------------------------- */

static std::string vers_hex(const uint8_t *p, size_t n)
{
    static const char *h = "0123456789abcdef";
    std::string s;
    s.reserve(n * 2);
    for (size_t i = 0; i < n; ++i) {
        s += h[p[i] >> 4];
        s += h[p[i] & 0xF];
    }
    return s;
}

/* Rassemble tous les blocs livres par le decodeur, en un vecteur de vecteurs
 * — un test peut alimenter plusieurs blocs a la suite. */
struct BlocsRecus {
    std::vector<std::vector<uint8_t>> blocs;
};

static void rappel_collecter(const uint8_t *bloc, size_t n, void *ctx)
{
    auto *r = static_cast<BlocsRecus *>(ctx);
    r->blocs.emplace_back(bloc, bloc + n);
}

/* Encode `src`, verifie que la sortie ne contient AUCUN octet nul avant son
 * dernier octet (propriete COBS fondamentale), puis decode cette sortie et
 * verifie qu'elle redonne EXACTEMENT `src`. Rend le nombre d'octets encodes. */
static size_t round_trip(const char *nom, const std::vector<uint8_t> &src)
{
    uint8_t dst[600];
    const size_t n = airc_cobs_encoder(src.empty() ? nullptr : src.data(),
                                       src.size(), dst, sizeof dst);

    char msg[128];
    std::snprintf(msg, sizeof msg, "%s : encode() rend > 0", nom);
    verifier(n > 0, msg);
    if (n == 0) { return 0; }

    /* Propriete COBS : aucun octet nul avant le delimiteur final. */
    bool zero_premature = false;
    for (size_t i = 0; i + 1 < n; ++i) {
        if (dst[i] == 0x00u) { zero_premature = true; break; }
    }
    std::snprintf(msg, sizeof msg, "%s : aucun octet nul avant le delimiteur", nom);
    verifier(!zero_premature, msg);

    std::snprintf(msg, sizeof msg, "%s : le dernier octet encode est le delimiteur 0x00",
                 nom);
    verifier(dst[n - 1] == 0x00u, msg);

    /* Round-trip : decoder ce qu'on vient d'encoder doit rendre `src`. */
    AircCobsDecodeur d;
    airc_cobs_decodeur_init(&d);
    BlocsRecus recus;
    airc_cobs_decodeur_alimenter(&d, dst, n, rappel_collecter, &recus);

    std::snprintf(msg, sizeof msg, "%s : round-trip livre exactement 1 bloc", nom);
    verifier_egal_u(recus.blocs.size(), 1u, msg);
    if (recus.blocs.size() == 1u) {
        std::snprintf(msg, sizeof msg, "%s : round-trip rend la taille source", nom);
        verifier_egal_u(recus.blocs[0].size(), src.size(), msg);
        std::snprintf(msg, sizeof msg, "%s : round-trip rend le contenu source", nom);
        const bool egal = (recus.blocs[0].size() == src.size())
                        && (src.empty()
                            || std::memcmp(recus.blocs[0].data(), src.data(), src.size()) == 0);
        verifier(egal, msg);
    }
    std::snprintf(msg, sizeof msg, "%s : round-trip ne compte aucun rejet", nom);
    verifier_egal_u(d.nb_blocs_malformes + d.nb_blocs_trop_longs, 0u, msg);

    return n;
}

int main()
{
    printf("=== banc COBS (cobs.cpp) ===\n");

    /* -----------------------------------------------------------------
     *  1. CAS LIMITES DEMANDES PAR inventaire.md — round-trip complet
     * ----------------------------------------------------------------- */
    printf("\n1. cas limites (round-trip encode -> decode)\n");
    round_trip("bloc vide", {});
    round_trip("octet nul en tete", {0x00, 0x01, 0x02, 0x03});
    round_trip("octet nul en queue", {0x01, 0x02, 0x03, 0x00});
    round_trip("octet nul au milieu", {0x01, 0x00, 0x02});
    round_trip("tous nuls (3)", {0x00, 0x00, 0x00});
    round_trip("un seul octet non nul", {0x42});
    {
        /* Sequence de 254 octets non nuls : pile la frontiere du groupe
           0xFF (code = 0xFF -> pas de zero implicite ecrit). */
        std::vector<uint8_t> v;
        for (int i = 0; i < 254; ++i) { v.push_back((uint8_t)(1 + (i % 254))); }
        round_trip("sequence de 254 octets non nuls", v);
    }
    {
        /* Une frontiere de plus : 255 octets non nuls force DEUX groupes. */
        std::vector<uint8_t> v;
        for (int i = 0; i < 255; ++i) { v.push_back((uint8_t)(1 + (i % 254))); }
        round_trip("sequence de 255 octets non nuls (deux groupes)", v);
    }
    {
        /* Bloc de longueur maximale acceptee par le decodeur (300 octets,
           AIRC_COBS_BLOC_MAX). Pile a la limite : ne doit PAS etre rejete. */
        std::vector<uint8_t> v;
        for (int i = 0; i < (int)AIRC_COBS_BLOC_MAX; ++i) {
            v.push_back((uint8_t)((i * 7 + 1) % 251 + 1));
        }
        round_trip("bloc de longueur maximale (300)", v);
    }
    {
        /* Trame plausible : mot de synchro A5 5A, champs contenant des
           zeros francs — le cas qui ressemble le plus a une vraie charge
           utile AIRC. C'est CE vecteur qui est versionne pour P6. */
        round_trip("trame plausible avec zeros internes",
                   {0xA5, 0x5A, 0x01, 0x00, 0x02, 0x03, 0xFF, 0x00, 0x10, 0x00, 0x00, 0x2A});
    }

    /* -----------------------------------------------------------------
     *  2. ENCODAGE — refus explicite plutot que troncature
     * ----------------------------------------------------------------- */
    printf("\n2. encode() refuse plutot que de tronquer\n");
    {
        uint8_t src[4] = {1, 2, 3, 4};
        uint8_t dst[4];   /* trop petit : il faut AIRC_COBS_TAILLE_ENCODEE_MAX(4) = 6 */
        verifier_egal_u(airc_cobs_encoder(src, sizeof src, dst, sizeof dst), 0u,
                        "destination trop petite -> 0, jamais un bloc tronque");
    }
    {
        uint8_t dst[8];
        verifier_egal_u(airc_cobs_encoder(nullptr, 3, dst, sizeof dst), 0u,
                        "source NULL avec n>0 -> 0");
        verifier_egal_u(airc_cobs_encoder(nullptr, 0, nullptr, 0), 0u,
                        "destination NULL -> 0 (meme si n==0)");
    }

    /* -----------------------------------------------------------------
     *  3. DECODAGE — entree HOSTILE (EF-501/505) : rien ne doit deborder,
     *     rien ne doit disparaitre sans etre compte (ENF-306)
     * ----------------------------------------------------------------- */
    printf("\n3. decodage d'une entree hostile\n");
    {
        /* Delimiteur au milieu d'un groupe annonce : l'emetteur a promis
           plus d'octets qu'il n'en vient. Bloc entier refuse et compte. */
        AircCobsDecodeur d;
        airc_cobs_decodeur_init(&d);
        BlocsRecus recus;
        /* code=5 (4 octets de donnees attendus), mais delimiteur des le
           2e octet de donnee. */
        const uint8_t entree[] = {0x05, 0xAA, 0xBB, 0x00};
        airc_cobs_decodeur_alimenter(&d, entree, sizeof entree, rappel_collecter, &recus);
        verifier_egal_u(recus.blocs.size(), 0u, "groupe incomplet -> aucun bloc livre");
        verifier_egal_u(d.nb_blocs_malformes, 1u, "groupe incomplet -> compte comme malforme");
    }
    {
        /* Deux delimiteurs consecutifs : resynchronisation volontaire, PAS
           une erreur — ne doit rien livrer ni rien compter en rejet. */
        AircCobsDecodeur d;
        airc_cobs_decodeur_init(&d);
        BlocsRecus recus;
        const uint8_t entree[] = {0x00, 0x00};
        airc_cobs_decodeur_alimenter(&d, entree, sizeof entree, rappel_collecter, &recus);
        verifier_egal_u(recus.blocs.size(), 0u, "double delimiteur -> aucun bloc livre");
        verifier_egal_u(d.nb_blocs_malformes, 0u, "double delimiteur -> pas un defaut");
        verifier_egal_u(d.nb_blocs_trop_longs, 0u, "double delimiteur -> pas un defaut (2)");
    }
    {
        /* Bloc plus long que AIRC_COBS_BLOC_MAX : rejete ET compte, jamais
           tronque en silence (ENF-306). Verifie aussi l'absence de
           debordement du tampon fixe `bloc[AIRC_COBS_BLOC_MAX]` — ce banc
           est construit avec -fsanitize=address,undefined (platformio.ini),
           un depassement serait detecte a l'execution meme sans cette
           verification explicite. */
        std::vector<uint8_t> src;
        for (int i = 0; i < (int)AIRC_COBS_BLOC_MAX + 50; ++i) {
            src.push_back((uint8_t)((i % 250) + 1));
        }
        uint8_t enc[600];
        const size_t n = airc_cobs_encoder(src.data(), src.size(), enc, sizeof enc);
        verifier(n > 0, "encodage prealable du bloc surdimensionne reussit");

        AircCobsDecodeur d;
        airc_cobs_decodeur_init(&d);
        BlocsRecus recus;
        airc_cobs_decodeur_alimenter(&d, enc, n, rappel_collecter, &recus);
        verifier_egal_u(recus.blocs.size(), 0u,
                        "bloc > AIRC_COBS_BLOC_MAX -> jamais livre tronque");
        verifier_egal_u(d.nb_blocs_trop_longs, 1u,
                        "bloc > AIRC_COBS_BLOC_MAX -> compte comme trop long");
    }
    {
        /* Flux CASSE AU MILIEU D'UN BLOC puis un bloc SAIN qui suit : la
           resynchronisation doit livrer le second bloc intact, sans que le
           premier fragment ne le contamine.
           ⚠️ COBS ne resynchronise QU'A UN DELIMITEUR 0x00 explicite — un
           fragment sans le sien reste « en cours » indefiniment et avale
           les octets qui suivent (c'est la propriete meme qui rend la
           corruption non contagieuse : un bloc perdu ne peut PAS se
           refermer tout seul, il lui faut le prochain 0x00 du flux, que
           ce soit le sien ou celui du bloc suivant sur le fil). Ce test
           fournit donc ce 0x00 — sur le lien reel, c'est soit le
           delimiteur propre du fragment perdu, soit celui insere par le
           bord USB au moment ou il detecte la coupure. */
        AircCobsDecodeur d;
        airc_cobs_decodeur_init(&d);
        BlocsRecus recus;

        /* Fragment sans SA fin (simule une coupure de liaison), puis LE
           delimiteur qui le clot (resynchro), puis un bloc complet et
           valide. */
        std::vector<uint8_t> flux = {0x03, 0xAA, 0x00};   /* fragment + son 0x00 de cloture */
        uint8_t bon[16];
        const std::vector<uint8_t> charge_saine = {0x11, 0x22, 0x33};
        const size_t n_bon = airc_cobs_encoder(charge_saine.data(), charge_saine.size(),
                                               bon, sizeof bon);
        for (size_t i = 0; i < n_bon; ++i) { flux.push_back(bon[i]); }

        airc_cobs_decodeur_alimenter(&d, flux.data(), flux.size(), rappel_collecter, &recus);
        verifier_egal_u(d.nb_blocs_malformes, 1u,
                        "le fragment coupe est compte comme malforme, jamais tu");
        verifier_egal_u(recus.blocs.size(), 1u,
                        "flux coupe puis resynchronise -> exactement le bloc sain livre");
        if (recus.blocs.size() == 1u) {
            const bool egal = recus.blocs[0].size() == charge_saine.size()
                            && std::memcmp(recus.blocs[0].data(), charge_saine.data(),
                                          charge_saine.size()) == 0;
            verifier(egal, "flux coupe puis resynchronise -> contenu du bloc sain intact, non contamine");
        }
    }
    {
        /* Deux blocs valides collés dans le meme appel a alimenter() :
           chacun doit ressortir separement (frontiere exacte, raison d'etre
           de COBS face au seul mot de synchro). */
        AircCobsDecodeur d;
        airc_cobs_decodeur_init(&d);
        BlocsRecus recus;

        uint8_t flux[32];
        size_t pos = 0;
        const std::vector<uint8_t> a = {0x01, 0x00, 0x02};
        const std::vector<uint8_t> b = {0xFF, 0xEE};
        pos += airc_cobs_encoder(a.data(), a.size(), flux + pos, sizeof flux - pos);
        pos += airc_cobs_encoder(b.data(), b.size(), flux + pos, sizeof flux - pos);

        airc_cobs_decodeur_alimenter(&d, flux, pos, rappel_collecter, &recus);
        verifier_egal_u(recus.blocs.size(), 2u, "deux blocs colles -> deux livraisons");
        if (recus.blocs.size() == 2u) {
            verifier(recus.blocs[0] == a, "deux blocs colles -> premier bloc intact");
            verifier(recus.blocs[1] == b, "deux blocs colles -> second bloc intact");
        }
    }
    {
        /* Un seul octet (0x00) sur un decodeur fraichement initialise :
           ne doit pas planter, ne doit rien livrer. */
        AircCobsDecodeur d;
        airc_cobs_decodeur_init(&d);
        BlocsRecus recus;
        const uint8_t entree[] = {0x00};
        airc_cobs_decodeur_alimenter(&d, entree, sizeof entree, rappel_collecter, &recus);
        verifier_egal_u(recus.blocs.size(), 0u, "delimiteur seul sur decodeur vierge -> rien");
    }
    {
        /* Arguments NULL : ne doit pas planter (entree hostile au sens
           large — un appelant qui se trompe ne doit pas faire tomber la
           station). */
        airc_cobs_decodeur_alimenter(nullptr, nullptr, 0, rappel_collecter, nullptr);
        AircCobsDecodeur d;
        airc_cobs_decodeur_init(&d);
        airc_cobs_decodeur_alimenter(&d, nullptr, 5, rappel_collecter, nullptr);
        verifier(true, "arguments NULL geres sans plantage");
    }

    /* -----------------------------------------------------------------
     *  4. VECTEUR DE REFERENCE — memes valeurs que tests/vecteurs/
     *     cobs_reference.json, produites par LA MEME fonction. Un ecart
     *     ici veut dire que le JSON n'est plus a jour (le regenerer).
     * ----------------------------------------------------------------- */
    printf("\n4. vecteur de reference (verse pour P6)\n");
    {
        struct Cas { const char *nom; std::vector<uint8_t> src; const char *encode_hex; };
        const Cas cas[] = {
            {"trame_realiste_sync_A5_5A",
             {0xA5,0x5A,0x01,0x00,0x02,0x03,0xFF,0x00,0x10,0x00,0x00,0x2A},
             "04a55a01040203ff021001022a00"},
            {"bloc_vide", {}, "0100"},
            {"octet_nul_en_tete", {0x00,0x01,0x02,0x03}, "010401020300"},
            {"octet_nul_en_queue", {0x01,0x02,0x03,0x00}, "040102030100"},
            {"tous_nuls", {0x00,0x00,0x00}, "0101010100"},
            {"un_seul_octet_non_nul", {0x42}, "024200"},
        };
        for (const auto &c : cas) {
            uint8_t dst[600];
            const size_t n = airc_cobs_encoder(c.src.empty() ? nullptr : c.src.data(),
                                               c.src.size(), dst, sizeof dst);
            char msg[160];
            std::snprintf(msg, sizeof msg,
                          "vecteur '%s' : encode_hex identique au JSON verse", c.nom);
            verifier(vers_hex(dst, n) == c.encode_hex, msg);
        }
    }

    printf("\n=== %u verifications, %u echecs ===\n", g_verifs, g_echecs);
    return (g_echecs == 0) ? 0 : 1;
}
