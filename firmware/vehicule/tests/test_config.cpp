/* ===========================================================================
 *  AI_RC — banc de l'analyseur de configuration, AVEC DE VRAIS FICHIERS
 *
 *  POURQUOI CE FICHIER EXISTE : inventaire.md §4.6, lot C1. `config.cpp` fait
 *  1004 lignes et le SEUL chemin jamais exerce sur la carte est celui de la
 *  carte absente (`lire == NULL`). Ni l'analyseur .cfg, ni la verification
 *  CRC32, ni le verdict par cle n'ont jamais lu un vrai fichier. Ce banc
 *  construit des fichiers .cfg en memoire (via `config_lire_memoire`, deja
 *  fourni par le module) et verifie l'analyseur ligne par ligne, bit par bit.
 *
 *  CE QUE CE BANC EXPLIQUE, EXACTEMENT — le releve reel du 6 aout 2026 :
 *      [boot] config : blocage=0x00000039 terrain=0x00006001
 *  Voir `test_relve_reel_blocage_vehicule` et `test_relve_reel_blocage_terrain`
 *  ci-dessous : ils reproduisent LITTERALEMENT l'appel que fait
 *  `principal.cpp` quand `sd_monter()` echoue (`config_verdict_*(&cfg, NULL)
 *  | CONFIG_BLOC_FICHIER_ABSENT`, `rapport == NULL` donc le bit CRC_ABSENT,
 *  lui, N'APPARAIT PAS dans le masque — c'est ce qui explique pourquoi 0x39 et
 *  non 0x3B) et prouvent que le masque produit est EXACTEMENT celui observe
 *  sur silicium.
 *
 *  CE QUE CE BANC GARANTIT EN PLUS (ENF-307, la regle non negociable du lot) :
 *  un fichier qui SE DECLARE protege et dont le CRC ne tombe pas juste n'est
 *  JAMAIS accepte silencieusement : voir `test_crc_faux_est_refuse_et_replie`.
 *
 *  Compilation et execution (aucun environnement `native` n'existe encore
 *  dans platformio.ini — meme convention que test_etats.cpp/test_radio.cpp) :
 *
 *    cd firmware/vehicule/tests
 *    g++ -std=c++17 -Wall -Wextra -Wshadow -fsanitize=address,undefined \
 *        -I ../src -I ../../commun \
 *        test_config.cpp ../src/config.cpp ../../commun/airc_crc.c \
 *        -o /tmp/test_config && /tmp/test_config
 * ========================================================================= */

#include "config.h"
#include "../../commun/airc_crc.h"

#include <cstdio>
#include <cstdint>
#include <cstring>
#include <string>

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
        printf("  ECHEC : %s — attendu 0x%08X, obtenu 0x%08X\n",
               libelle, attendu, obtenu);
    }
}

static void verifier_str(const char *obtenu, const char *attendu, const char *libelle)
{
    g_verifs++;
    if (strcmp(obtenu, attendu) != 0) {
        g_echecs++;
        printf("  ECHEC : %s — attendu \"%s\", obtenu \"%s\"\n",
               libelle, attendu, obtenu);
    }
}

/* ===========================================================================
 *  Infrastructure : construire un flux memoire et un CRC32 valide
 * ========================================================================= */

/* Lit `texte` comme un flux d'octets, via l'API publique du module — c'est
 * EXACTEMENT le lecteur utilise par le fuzzer et par les tests natifs, donc
 * cette infrastructure ne triche pas sur le contrat de `ConfigLireFn`. */
static uint32_t lire_vehicule(const std::string &texte, ConfigVehicule *cfg,
                               RapportConfig *rap)
{
    ConfigSourceMemoire src;
    src.octets   = texte.empty() ? nullptr : (const uint8_t *)texte.data();
    src.taille   = (uint32_t)texte.size();
    src.position = 0u;
    return config_lire_vehicule(config_lire_memoire, &src, cfg, rap);
}

static uint32_t lire_terrain(const std::string &texte, ConfigTerrain *ter,
                              RapportConfig *rap)
{
    ConfigSourceMemoire src;
    src.octets   = texte.empty() ? nullptr : (const uint8_t *)texte.data();
    src.taille   = (uint32_t)texte.size();
    src.position = 0u;
    return config_lire_terrain(config_lire_memoire, &src, ter, rap);
}

/* Ajoute une section [integrite] / crc32 = 0x........ dont le CRC PROTEGE
 * REELLEMENT le fichier final — meme calcul que le module (airc_crc32, IEEE
 * 802.3), exactement comme le ferait `signer-config.py`.
 *
 * ⚠️ Le CRC porte sur TOUS les octets SAUF la ligne « crc32 = ... » elle-meme
 * — donc, ligne du titre de section [integrite] COMPRISE (config.h,
 * definition exacte du CRC32 : seule la ligne qui porte la cle `crc32` sort
 * du calcul). On calcule donc le CRC sur `corps + entete_integrite`, PAS sur
 * `corps` seul — piege que ce commentaire documente parce qu'un premier jet
 * de ce banc s'y est fait prendre (crc_calcule != crc_declare, verdict C03
 * alors que le fichier etait pourtant bien forme). */
static const char *const k_entete_integrite = "\n[integrite]\n";

static std::string avec_crc_valide(const std::string &corps)
{
    std::string protege = corps + k_entete_integrite;
    uint32_t crc = airc_crc32((const uint8_t *)protege.data(), protege.size());
    char ligne[64];
    snprintf(ligne, sizeof ligne, "crc32 = 0x%08X\n", crc);
    return protege + ligne;
}

/* Meme chose, mais avec un CRC delibrement FAUX (complement du bon) — pour
 * ENF-307 : jamais 0 (sinon on retombe sur "non protege", pas "CRC faux"). */
static std::string avec_crc_faux(const std::string &corps)
{
    std::string protege = corps + k_entete_integrite;
    uint32_t crc = ~airc_crc32((const uint8_t *)protege.data(), protege.size());
    if (crc == 0u) { crc = 1u; }
    char ligne[64];
    snprintf(ligne, sizeof ligne, "crc32 = 0x%08X\n", crc);
    return protege + ligne;
}

/* ===========================================================================
 *  Fichiers de reference — armables tels quels, une fois le CRC pose
 * ========================================================================= */

static std::string corps_vehicule_valide()
{
    return
        "[identite]\n"
        "nom = TestVehicule\n"
        "version = 1\n"
        "profil = A\n"
        "\n"
        "[vehicule]\n"
        "masse_g = 1450\n"
        "diametre_pneu_um = 65000\n"
        "rapport_final_x1000 = 2500\n"
        "nb_moteurs = 2\n"
        "poles_moteur = 4\n"
        "kv_moteur = 1600\n"
        "cellules_pack = 12\n"
        "\n"
        "[incertitudes]\n"
        "masse_g_pmille = 0\n"
        "diametre_pneu_um_pmille = 0\n"
        "rapport_final_x1000_pmille = 0\n"
        "\n"
        "[acquisition]\n"
        "cadence_accel_hz = 4000\n"
        "cadence_gyro_hz = 1000\n"
        "cadence_magneto_hz = 200\n"
        "cadence_gnss_hz = 10\n"
        "cadence_baro_hz = 10\n"
        "\n"
        "[log]\n"
        "mode = rafale\n"
        "pre_declenchement_s = 10\n"
        "spectre_brut = 1\n"
        "\n"
        "[radio]\n"
        "bande_khz = 915000\n"
        "mode_defaut = classique\n"
        "puissance_adaptative = 1\n"
        "\n"
        "[detections]\n"
        "seuil_impact_mg = 12000\n"
        "seuil_decollage_ms = 50\n"
        "seuil_lacet_mdegs = 400000\n"
        "confirmations = 3\n"
        "\n"
        "[energie]\n"
        "veille_apres_s = 120\n"
        "sommeil_apres_s = 900\n"
        "oled_hors_stand = 0\n"
        "seuil_autonomie_pct = 20\n";
}

static std::string corps_terrain_valide()
{
    return
        "[identite]\n"
        "nom = CircuitTest\n"
        "type = ligne_droite\n"
        "version = 1\n"
        "\n"
        "[ligne_depart]\n"
        "latitude_udeg = 45000000\n"
        "longitude_udeg = 5000000\n"
        "cap_mdeg = 0\n"
        "largeur_cm = 2000\n"
        "\n"
        "[ligne_arrivee]\n"
        "latitude_udeg = 45001000\n"
        "longitude_udeg = 5000000\n"
        "cap_mdeg = 0\n"
        "largeur_cm = 2000\n"
        "\n"
        "[couloir]\n"
        "demi_largeur_cm = 1500\n"
        "alerte_sortie = 1\n"
        "\n"
        "[circuit]\n"
        "sens_rotation = horaire\n"
        "nb_secteurs = 0\n";
}

/* ===========================================================================
 *  1. Le releve reel du 6 aout 2026 — deux masques a expliquer
 * ========================================================================= */

/* [boot] config : blocage=0x00000039 — carte absente, sd_monter() a echoue.
 * C'EST LE CHEMIN QUE PRINCIPAL.CPP EMPRUNTE REELLEMENT (principal.cpp,
 * branche `else` de `if (sd_monter())`) : `config_verdict_vehicule(&s_cfg,
 * NULL) | CONFIG_BLOC_FICHIER_ABSENT`, avec `s_cfg` remise aux defauts et
 * `rapport == NULL`. C'est CE `NULL` qui explique pourquoi le bit
 * CRC_ABSENT (0x02) N'APPARAIT PAS dans 0x39 : `config_verdict_vehicule` ne
 * l'ajoute que si `rapport != NULL` (config.cpp:869). */
static void test_relve_reel_blocage_vehicule()
{
    printf("test_relve_reel_blocage_vehicule\n");

    ConfigVehicule cfg;
    config_defauts_vehicule(&cfg);

    uint32_t masque = config_verdict_vehicule(&cfg, NULL) | CONFIG_BLOC_FICHIER_ABSENT;

    verifier_u32(masque, 0x00000039u, "carte absente reproduit EXACTEMENT le releve silicium");
    verifier(config_premier_blocage(masque) == CONFIG_BLOC_FICHIER_ABSENT,
             "motif affiche en premier = C01 fichier illisible");
    verifier_str(config_code_blocage(config_premier_blocage(masque)), "C01",
                 "code affiche = C01");

    /* Chaque bit du releve, nomme individuellement — item 1 du mandat. */
    verifier((masque & CONFIG_BLOC_FICHIER_ABSENT) != 0u, "0x39 porte C01 (carte absente)");
    verifier((masque & CONFIG_BLOC_MASSE_NULLE)    != 0u, "0x39 porte C04 (masse jamais mesuree)");
    verifier((masque & CONFIG_BLOC_DIAMETRE_NUL)   != 0u, "0x39 porte C05 (diametre jamais mesure)");
    verifier((masque & CONFIG_BLOC_RAPPORT_NUL)    != 0u, "0x39 porte C06 (rapport jamais mesure)");
    verifier((masque & CONFIG_BLOC_CRC_ABSENT)     == 0u, "0x39 NE porte PAS C02 (rapport==NULL)");
    verifier((masque & ~(uint32_t)0x39u)           == 0u, "0x39 n'a AUCUN autre bit");
}

/* terrain=0x00006001 — meme branche, `config_verdict_terrain(&s_terrain,
 * NULL) | CONFIG_BLOC_FICHIER_ABSENT` avec un terrain remis aux defauts :
 * nom vide (=> TERRAIN_INCOMPLET), depart ET arrivee a (0,0) (=>
 * TERRAIN_INCOMPLET encore, meme bit), et parce que le type par defaut est
 * LIGNE_DROITE avec depart == arrivee (0,0 == 0,0), l'incoherence C14 se
 * declenche AUSSI. */
static void test_relve_reel_blocage_terrain()
{
    printf("test_relve_reel_blocage_terrain\n");

    ConfigTerrain ter;
    config_defauts_terrain(&ter);

    uint32_t masque = config_verdict_terrain(&ter, NULL) | CONFIG_BLOC_FICHIER_ABSENT;

    verifier_u32(masque, 0x00006001u, "carte absente reproduit EXACTEMENT le releve silicium (terrain)");

    verifier((masque & CONFIG_BLOC_FICHIER_ABSENT)     != 0u, "0x6001 porte C01 (carte absente)");
    verifier((masque & CONFIG_BLOC_TERRAIN_INCOMPLET)  != 0u, "0x6001 porte C15 (gabarit non rempli)");
    verifier((masque & CONFIG_BLOC_INCOHERENCE)        != 0u, "0x6001 porte C14 (depart == arrivee par defaut)");
    verifier((masque & ~(uint32_t)0x6001u)             == 0u, "0x6001 n'a AUCUN autre bit");
}

/* ===========================================================================
 *  2. Le chemin nominal : un vrai fichier, un vrai CRC, un vrai verdict 0
 * ========================================================================= */

static void test_fichier_valide_est_armable()
{
    printf("test_fichier_valide_est_armable\n");

    std::string texte = avec_crc_valide(corps_vehicule_valide());
    ConfigVehicule cfg;
    RapportConfig  rap;

    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier_u32(masque, 0u, "fichier vehicule complet et signe => armable (masque 0)");
    verifier(rap.fichier_lu,        "fichier_lu vrai");
    verifier(rap.crc_protege,       "crc_protege vrai (crc32 non nul present)");
    verifier(rap.crc_valide,        "crc_valide vrai (CRC recalcule = CRC declare)");
    verifier(!rap.repli_defauts,    "pas de repli : les valeurs LUES sont conservees");
    verifier(rap.nb_cles_inconnues == 0u, "aucune cle inconnue");
    verifier(rap.nb_sections_inconnues == 0u, "aucune section inconnue");
    verifier(rap.nb_cles_dupliquees == 0u, "aucune cle dupliquee");
    verifier(rap.nb_valeurs_invalides == 0u, "aucune valeur invalide");
    verifier(cfg.masse_g == 1450, "masse_g LUE dans le fichier (pas le defaut)");
    verifier(cfg.diametre_pneu_um == 65000, "diametre_pneu_um LU");
    verifier(cfg.rapport_final_x1000 == 2500, "rapport_final_x1000 LU");
    verifier(cfg.kv_moteur == 1600, "kv_moteur LU");
    verifier(strcmp(cfg.nom, "TestVehicule") == 0, "nom LU (VAL_TEXTE)");
    verifier(cfg.mode_radio == CONFIG_RADIO_CLASSIQUE, "mode_defaut='classique' decode en enum 0");
    verifier(config_utilisable_au_stand(masque), "armable => utilisable au stand a fortiori");
}

static void test_terrain_valide_est_armable()
{
    printf("test_terrain_valide_est_armable\n");

    std::string texte = avec_crc_valide(corps_terrain_valide());
    ConfigTerrain  ter;
    RapportConfig  rap;

    uint32_t masque = lire_terrain(texte, &ter, &rap);

    verifier_u32(masque, 0u, "fichier terrain complet et signe => armable (masque 0)");
    verifier(strcmp(ter.nom, "CircuitTest") == 0, "nom terrain LU");
    verifier(ter.depart_latitude_udeg == 45000000, "latitude depart LUE");
    verifier(ter.arrivee_latitude_udeg == 45001000, "latitude arrivee LUE (distincte du depart)");
    verifier(!rap.repli_defauts, "pas de repli sur un terrain valide");
}

/* ===========================================================================
 *  3. ENF-307 — un CRC faux est REFUSE, jamais accepte silencieusement
 * ========================================================================= */

static void test_crc_faux_est_refuse_et_replie()
{
    printf("test_crc_faux_est_refuse_et_replie\n");

    std::string texte = avec_crc_faux(corps_vehicule_valide());
    ConfigVehicule cfg;
    RapportConfig  rap;

    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_CRC_FAUX) != 0u, "C03 leve sur un CRC qui ne correspond pas");
    verifier(rap.repli_defauts, "repli_defauts vrai — ENF-307");
    verifier(rap.crc_protege,   "crc_protege vrai (une ligne crc32 non nulle etait presente)");
    verifier(!rap.crc_valide,   "crc_valide faux");
    /* ⚠️ LE COEUR DE ENF-307 : les valeurs du fichier (masse_g=1450 etc.) ne
     * doivent JAMAIS atteindre `cfg`. Un melange lu/suppose sur une carte
     * corrompue par les vibrations est exactement le defaut que ce module
     * existe pour empecher. */
    verifier(cfg.masse_g == 0, "masse_g remis au defaut (0), PAS la valeur lue (1450)");
    verifier(cfg.diametre_pneu_um == 0, "diametre_pneu_um remis au defaut, PAS 65000");
    verifier(cfg.rapport_final_x1000 == 0, "rapport_final_x1000 remis au defaut, PAS 2500 — repli TOTAL, pas partiel");
    verifier(strcmp(cfg.nom, "") == 0, "nom remis au defaut (chaine vide), PAS \"TestVehicule\"");
    verifier(!config_utilisable_au_stand(masque), "un CRC faux N'EST PAS tolere, meme au stand");
}

static void test_crc_faux_est_refuse_terrain()
{
    printf("test_crc_faux_est_refuse_terrain\n");

    std::string texte = avec_crc_faux(corps_terrain_valide());
    ConfigTerrain  ter;
    RapportConfig  rap;

    uint32_t masque = lire_terrain(texte, &ter, &rap);

    verifier((masque & CONFIG_BLOC_CRC_FAUX) != 0u, "C03 leve sur le terrain aussi");
    verifier(rap.repli_defauts, "repli_defauts vrai (terrain)");
    verifier(strcmp(ter.nom, "") == 0, "nom terrain remis au defaut, PAS \"CircuitTest\"");
}

/* ===========================================================================
 *  4. CRC absent — tolere au stand, jamais a l'armement (ENF-307)
 * ========================================================================= */

static void test_crc_absent_conserve_les_valeurs_mais_bloque_armement()
{
    printf("test_crc_absent_conserve_les_valeurs_mais_bloque_armement\n");

    /* Aucune section [integrite] du tout : crc_declare reste a 0. */
    std::string texte = corps_vehicule_valide();
    ConfigVehicule cfg;
    RapportConfig  rap;

    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_CRC_ABSENT) != 0u, "C02 leve : fichier non protege");
    verifier((masque & CONFIG_BLOC_CRC_FAUX) == 0u, "C03 PAS leve — distinct de 'faux'");
    verifier(!rap.crc_protege, "crc_protege faux");
    verifier(!rap.repli_defauts, "PAS de repli : un fichier non protege reste LISIBLE (utile au stand)");
    verifier(cfg.masse_g == 1450, "les valeurs LUES restent en place malgre l'absence de CRC");
    verifier(config_utilisable_au_stand(masque), "tolere AU STAND (CDC ENF-307)");
}

static void test_crc_zero_explicite_equivaut_a_absent()
{
    printf("test_crc_zero_explicite_equivaut_a_absent\n");

    std::string texte = corps_vehicule_valide() + "\n[integrite]\ncrc32 = 0\n";
    ConfigVehicule cfg;
    RapportConfig  rap;

    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_CRC_ABSENT) != 0u, "crc32=0 explicite => C02, pas C03");
    verifier(!rap.repli_defauts, "pas de repli : crc32=0 est un etat NORMAL de stand");
}

/* ===========================================================================
 *  5. Fichier illisible — la carte absente et l'erreur de lecture
 * ========================================================================= */

static void test_fichier_absent_lire_null()
{
    printf("test_fichier_absent_lire_null\n");

    ConfigVehicule cfg;
    RapportConfig  rap;
    memset(&rap, 0xAA, sizeof rap);   /* pas d'etat initial credible */

    uint32_t masque = config_lire_vehicule(NULL, NULL, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_FICHIER_ABSENT) != 0u, "C01 leve quand lire == NULL");
    verifier((masque & CONFIG_BLOC_CRC_ABSENT) != 0u, "C02 AUSSI leve sur ce chemin (rapport fourni)");
    verifier(rap.repli_defauts, "repli_defauts vrai");
    verifier(cfg.masse_g == 0, "valeurs par defaut appliquees");
}

static void test_fichier_vide()
{
    printf("test_fichier_vide\n");

    ConfigVehicule cfg;
    RapportConfig  rap;

    uint32_t masque = lire_vehicule(std::string(""), &cfg, &rap);

    verifier((masque & CONFIG_BLOC_FICHIER_ABSENT) != 0u, "C01 leve sur un flux vide (0 octet)");
    verifier(!rap.fichier_lu, "fichier_lu faux (0 ligne)");
    verifier(rap.repli_defauts, "repli_defauts vrai");
}

/* Lecteur qui rend systematiquement une erreur — simule un octet illisible de
 * la carte SD (pas une fin de fichier : une PANNE de lecture, ENF-307 exige
 * qu'on ne la confonde pas avec une fin propre). */
static int32_t lecteur_en_panne(void *, uint8_t *, uint32_t)
{
    return -1;
}

static void test_erreur_de_lecture_nest_pas_une_fin_de_fichier_propre()
{
    printf("test_erreur_de_lecture_nest_pas_une_fin_de_fichier_propre\n");

    ConfigVehicule cfg;
    RapportConfig  rap;

    uint32_t masque = config_lire_vehicule(lecteur_en_panne, NULL, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_FICHIER_ABSENT) != 0u, "une panne de lecture => C01, comme un fichier absent");
    verifier(rap.repli_defauts, "repli_defauts vrai sur une panne de lecture");
}

/* ===========================================================================
 *  6. Les trois grandeurs A_MESURER — refus d'armer nomme, individuellement
 * ========================================================================= */

static std::string remplacer(std::string corps, const std::string &avant,
                              const std::string &apres)
{
    size_t pos = corps.find(avant);
    if (pos != std::string::npos) { corps.replace(pos, avant.length(), apres); }
    return corps;
}

static void test_masse_nulle_refuse_armement()
{
    printf("test_masse_nulle_refuse_armement\n");

    std::string corps  = remplacer(corps_vehicule_valide(), "masse_g = 1450\n", "masse_g = 0\n");
    std::string texte  = avec_crc_valide(corps);
    ConfigVehicule cfg;
    RapportConfig  rap;

    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_MASSE_NULLE) != 0u, "C04 leve : masse_g = 0");
    verifier((masque & CONFIG_BLOC_DIAMETRE_NUL) == 0u, "seul C04 est leve, pas C05");
    verifier((masque & CONFIG_BLOC_RAPPORT_NUL)  == 0u, "seul C04 est leve, pas C06");
    verifier(!rap.repli_defauts, "le reste du fichier reste exploitable (pas un repli total)");
    verifier(config_utilisable_au_stand(masque), "masse nulle SEULE reste utilisable au stand");
}

static void test_diametre_nul_refuse_armement()
{
    printf("test_diametre_nul_refuse_armement\n");

    std::string corps = remplacer(corps_vehicule_valide(),
                                   "diametre_pneu_um = 65000\n", "diametre_pneu_um = 0\n");
    std::string texte = avec_crc_valide(corps);
    ConfigVehicule cfg;
    RapportConfig  rap;

    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_DIAMETRE_NUL) != 0u, "C05 leve : diametre_pneu_um = 0");
    verifier((masque & CONFIG_BLOC_MASSE_NULLE) == 0u, "seul C05 est leve, pas C04");
}

static void test_rapport_nul_refuse_armement()
{
    printf("test_rapport_nul_refuse_armement\n");

    std::string corps = remplacer(corps_vehicule_valide(),
                                   "rapport_final_x1000 = 2500\n", "rapport_final_x1000 = 0\n");
    std::string texte = avec_crc_valide(corps);
    ConfigVehicule cfg;
    RapportConfig  rap;

    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_RAPPORT_NUL) != 0u, "C06 leve : rapport_final_x1000 = 0");
}

static void test_les_trois_a_mesurer_absentes_du_fichier()
{
    printf("test_les_trois_a_mesurer_absentes_du_fichier\n");

    /* Cle absente => 0 par defaut (config_defauts_vehicule) => memes bits que
     * si elle valait explicitement 0. C'est la garantie derriere "un fichier
     * livre avant que masse_g existe reste lisible sans que son CRC bouge". */
    std::string corps = corps_vehicule_valide();
    corps = remplacer(corps, "masse_g = 1450\n", "");
    corps = remplacer(corps, "diametre_pneu_um = 65000\n", "");
    corps = remplacer(corps, "rapport_final_x1000 = 2500\n", "");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_MASSE_NULLE)   != 0u, "cle absente => C04, comme une valeur 0");
    verifier((masque & CONFIG_BLOC_DIAMETRE_NUL)  != 0u, "cle absente => C05");
    verifier((masque & CONFIG_BLOC_RAPPORT_NUL)   != 0u, "cle absente => C06");
    verifier(rap.nb_cles_manquantes >= 3u, "les 3 cles sont comptees comme manquantes");
}

/* ===========================================================================
 *  7. Cle inconnue — jamais ignoree, jamais absorbee
 * ========================================================================= */

static void test_cle_inconnue_signalee_et_nommee()
{
    printf("test_cle_inconnue_signalee_et_nommee\n");

    /* Faute de frappe plausible : "masse_gr" au lieu de "masse_g". Le seuil
     * qu'on croit avoir regle ne l'est pas — c'est EXACTEMENT le scenario
     * decrit par config.h §"Asymetrie VOULUE". */
    std::string corps = corps_vehicule_valide() + "masse_gr = 1450\n";
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_CLE_INCONNUE) != 0u, "C07 leve sur une faute de frappe");
    verifier(rap.nb_cles_inconnues == 1u, "exactement une cle inconnue comptee");
    verifier(rap.nb_fautives_memorisees >= 1u, "au moins une fautive memorisee");
    verifier_str(rap.fautives[0], "masse_gr", "le NOM de la cle fautive est memorise (pas juste un compteur)");
    verifier(!config_utilisable_au_stand(masque), "une faute de frappe N'EST PAS tolerable, meme au stand");
}

/* ===========================================================================
 *  8. Section inconnue
 * ========================================================================= */

static void test_section_inconnue_signalee()
{
    printf("test_section_inconnue_signalee\n");

    /* Section fantome isolee (pas de cle a l'interieur), suivie de la section
     * suivante connue : elle ne doit produire QUE C08, pas C07 par ricochet. */
    std::string corps = remplacer(corps_vehicule_valide(),
                                   "[incertitudes]", "[bogus]\n\n[incertitudes]");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_SECTION_INCONNUE) != 0u, "C08 leve sur une section fantome");
    verifier(rap.nb_sections_inconnues == 1u, "exactement une section inconnue comptee");
    verifier_str(rap.fautives[0], "bogus", "le nom de la section fautive est memorise");
    verifier((masque & CONFIG_BLOC_CLE_INCONNUE) == 0u, "section vide => pas de C07 en plus");
}

/* ===========================================================================
 *  9. Cle dupliquee
 * ========================================================================= */

static void test_cle_dupliquee_signalee_et_derniere_valeur_gagne()
{
    printf("test_cle_dupliquee_signalee_et_derniere_valeur_gagne\n");

    std::string corps = remplacer(corps_vehicule_valide(),
                                   "nb_moteurs = 2\n", "nb_moteurs = 2\nnb_moteurs = 4\n");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_CLE_DUPLIQUEE) != 0u, "C09 leve sur une cle en double");
    verifier(rap.nb_cles_dupliquees == 1u, "exactement une duplication comptee");
    verifier_str(rap.fautives[0], "nb_moteurs", "nom de la cle dupliquee memorise");
    verifier(cfg.nb_moteurs == 4, "la DERNIERE valeur rencontree l'emporte (comportement documente)");
}

/* ===========================================================================
 *  10. Valeur hors bornes ou de mauvais type
 * ========================================================================= */

static void test_valeur_entiere_hors_bornes_refusee_et_nommee()
{
    printf("test_valeur_entiere_hors_bornes_refusee_et_nommee\n");

    /* nb_moteurs : borne [1, 8]. 999 est hors bornes. */
    std::string corps = remplacer(corps_vehicule_valide(), "nb_moteurs = 2\n", "nb_moteurs = 999\n");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_VALEUR_INVALIDE) != 0u, "C10 leve : 999 hors de [1,8]");
    verifier(rap.nb_valeurs_invalides == 1u, "exactement une valeur invalide comptee");
    verifier_str(rap.fautives[0], "nb_moteurs", "nom de la cle en cause memorise");
    verifier(cfg.nb_moteurs == 2, "le champ garde sa valeur PAR DEFAUT — jamais une valeur a moitie ecrite");
}

static void test_valeur_enum_inconnue_refusee()
{
    printf("test_valeur_enum_inconnue_refusee\n");

    std::string corps = remplacer(corps_vehicule_valide(),
                                   "mode_defaut = classique\n", "mode_defaut = turbo\n");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_VALEUR_INVALIDE) != 0u, "C10 leve : 'turbo' n'est pas un mode radio");
    verifier(cfg.mode_radio == CONFIG_RADIO_CLASSIQUE, "mode_radio garde son DEFAUT (classique = 0)");
}

static void test_valeur_texte_trop_longue_refusee_pas_tronquee()
{
    printf("test_valeur_texte_trop_longue_refusee_pas_tronquee\n");

    /* CONFIG_NOM_MAX = 32. 40 'x' ne rentrent pas — et NE DOIVENT PAS etre
     * tronques en silence (config.cpp:538, commentaire explicite). */
    std::string nom_trop_long(40, 'x');
    std::string corps = remplacer(corps_vehicule_valide(), "nom = TestVehicule\n",
                                   "nom = " + nom_trop_long + "\n");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_VALEUR_INVALIDE) != 0u, "C10 leve : nom trop long pour CONFIG_NOM_MAX");
    verifier(strcmp(cfg.nom, "") == 0, "nom garde sa valeur par defaut (vide), PAS un texte tronque");
}

/* ===========================================================================
 *  11. Ligne trop longue — comptee, jamais devinee
 * ========================================================================= */

static void test_ligne_trop_longue_signalee_sans_effet_de_bord()
{
    printf("test_ligne_trop_longue_signalee_sans_effet_de_bord\n");

    /* CONFIG_LIGNE_MAX = 160. Un commentaire de 200 caracteres depasse cette
     * borne AVANT meme que '#' ne soit interprete (lecteur_ligne travaille
     * sur les octets bruts). Isole : aucune autre anomalie ne doit
     * apparaitre. */
    std::string ligne_longue = "# " + std::string(200, 'a') + "\n";
    std::string corps = corps_vehicule_valide() + ligne_longue;
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_LIGNE_TROP_LONGUE) != 0u, "C11 leve sur une ligne > CONFIG_LIGNE_MAX");
    verifier(rap.nb_lignes_trop_longues == 1u, "exactement une ligne trop longue comptee");
    verifier((masque & CONFIG_BLOC_LIGNE_MALFORMEE) == 0u, "pas de C12 par ricochet");
    verifier((masque & CONFIG_BLOC_CLE_INCONNUE) == 0u, "pas de C07 par ricochet");
}

/* ===========================================================================
 *  12. Ligne malformee — ni section, ni cle=valeur
 * ========================================================================= */

static void test_ligne_sans_egal_est_malformee()
{
    printf("test_ligne_sans_egal_est_malformee\n");

    std::string corps = corps_vehicule_valide() + "ceci_nest_pas_une_ligne_valide\n";
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_LIGNE_MALFORMEE) != 0u, "C12 leve : ni '[section]' ni 'cle=valeur'");
    verifier(rap.nb_lignes_malformees == 1u, "exactement une ligne malformee comptee");
}

static void test_section_non_terminee_est_malformee()
{
    printf("test_section_non_terminee_est_malformee\n");

    std::string corps = corps_vehicule_valide() + "[section_non_fermee\n";
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_LIGNE_MALFORMEE) != 0u, "C12 leve : '[' sans ']' final");
}

/* ===========================================================================
 *  13. Minima CDC — 'sous exigence' est distingue de 'hors bornes'
 * ========================================================================= */

static void test_cadence_sous_minimum_cdc_signalee()
{
    printf("test_cadence_sous_minimum_cdc_signalee\n");

    /* 100 Hz est DANS les bornes du schema [1, 20000] : l'analyseur l'accepte
     * comme un entier valide. C'est le VERDICT (config_verdict_vehicule) qui
     * doit constater qu'on est sous le minimum CDC EF-101 (4000 Hz). */
    std::string corps = remplacer(corps_vehicule_valide(),
                                   "cadence_accel_hz = 4000\n", "cadence_accel_hz = 100\n");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_VALEUR_INVALIDE) == 0u, "100 Hz EST une valeur ENTIERE valide (pas C10)");
    verifier((masque & CONFIG_BLOC_SOUS_CDC) != 0u, "mais C13 leve : sous le minimum EF-101");
    verifier(cfg.cadence_accel_hz == 100, "la valeur LUE (100) est bien celle qui viole le minimum");
}

static void test_verdict_direct_sur_chacune_des_six_cadences_minimales()
{
    printf("test_verdict_direct_sur_chacune_des_six_cadences_minimales\n");

    /* Verdict pur, sans passer par un fichier : prouve que chacun des six
     * minima EF-101/102/109b/105/107/203 est bien branche, un a la fois. */
    ConfigVehicule base;
    config_defauts_vehicule(&base);
    base.masse_g = 1; base.diametre_pneu_um = 1; base.rapport_final_x1000 = 1;
    verifier(config_verdict_vehicule(&base, NULL) == 0u, "reglages par defaut, une fois A_MESURER combles, sont conformes CDC");

    ConfigVehicule c;

    c = base; c.cadence_accel_hz = 3999;
    verifier((config_verdict_vehicule(&c, NULL) & CONFIG_BLOC_SOUS_CDC) != 0u, "EF-101 : accel < 4000 Hz leve C13");

    c = base; c.cadence_gyro_hz = 999;
    verifier((config_verdict_vehicule(&c, NULL) & CONFIG_BLOC_SOUS_CDC) != 0u, "EF-102 : gyro < 1000 Hz leve C13");

    c = base; c.cadence_magneto_hz = 199;
    verifier((config_verdict_vehicule(&c, NULL) & CONFIG_BLOC_SOUS_CDC) != 0u, "EF-109b : magneto < 200 Hz leve C13");

    c = base; c.cadence_gnss_hz = 9;
    verifier((config_verdict_vehicule(&c, NULL) & CONFIG_BLOC_SOUS_CDC) != 0u, "EF-105 : gnss < 10 Hz leve C13");

    c = base; c.cadence_baro_hz = 9;
    verifier((config_verdict_vehicule(&c, NULL) & CONFIG_BLOC_SOUS_CDC) != 0u, "EF-107 : baro < 10 Hz leve C13");

    c = base; c.pre_declenchement_s = 9;
    verifier((config_verdict_vehicule(&c, NULL) & CONFIG_BLOC_SOUS_CDC) != 0u, "EF-203 : pre-declenchement < 10 s leve C13");
}

/* ===========================================================================
 *  14. Incoherences internes
 * ========================================================================= */

static void test_incoherence_veille_sommeil_inversees()
{
    printf("test_incoherence_veille_sommeil_inversees\n");

    /* EF-253 : le sommeil DOIT suivre un arret plus long que la veille. */
    std::string corps = corps_vehicule_valide();
    corps = remplacer(corps, "veille_apres_s = 120\n", "veille_apres_s = 900\n");
    corps = remplacer(corps, "sommeil_apres_s = 900\n", "sommeil_apres_s = 120\n");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_INCOHERENCE) != 0u, "C14 leve : sommeil <= veille (voiture saute la VEILLE)");
}

static void test_terrain_depart_egal_arrivee_sur_ligne_droite()
{
    printf("test_terrain_depart_egal_arrivee_sur_ligne_droite\n");

    std::string corps = remplacer(corps_terrain_valide(),
        "latitude_udeg = 45001000\n", "latitude_udeg = 45000000\n");
    std::string texte = avec_crc_valide(corps);

    ConfigTerrain  ter;
    RapportConfig  rap;
    uint32_t masque = lire_terrain(texte, &ter, &rap);

    verifier((masque & CONFIG_BLOC_INCOHERENCE) != 0u,
             "C14 leve : ligne droite avec depart == arrivee (aucun parcours)");
}

/* ===========================================================================
 *  15. Terrain incomplet — les quatre sous-conditions de C15
 * ========================================================================= */

static void test_terrain_incomplet_nom_a_remplir()
{
    printf("test_terrain_incomplet_nom_a_remplir\n");

    std::string corps = remplacer(corps_terrain_valide(), "nom = CircuitTest\n", "nom = A_REMPLIR\n");
    std::string texte = avec_crc_valide(corps);

    ConfigTerrain  ter;
    RapportConfig  rap;
    uint32_t masque = lire_terrain(texte, &ter, &rap);

    verifier((masque & CONFIG_BLOC_TERRAIN_INCOMPLET) != 0u,
             "C15 leve : nom encore a la valeur livree 'A_REMPLIR'");
}

static void test_terrain_incomplet_depart_zero()
{
    printf("test_terrain_incomplet_depart_zero\n");

    std::string corps = corps_terrain_valide();
    corps = remplacer(corps, "latitude_udeg = 45000000\n", "latitude_udeg = 0\n");
    corps = remplacer(corps, "longitude_udeg = 5000000\n", "longitude_udeg = 0\n");
    std::string texte = avec_crc_valide(corps);

    ConfigTerrain  ter;
    RapportConfig  rap;
    uint32_t masque = lire_terrain(texte, &ter, &rap);

    verifier((masque & CONFIG_BLOC_TERRAIN_INCOMPLET) != 0u,
             "C15 leve : ligne de depart encore a (0,0)");
}

static void test_terrain_incomplet_circuit_sans_secteurs()
{
    printf("test_terrain_incomplet_circuit_sans_secteurs\n");

    std::string corps = remplacer(corps_terrain_valide(), "type = ligne_droite\n", "type = circuit\n");
    /* nb_secteurs reste a 0, fichier_secteurs et fichier_reference restent
     * vides : EF-903 exige les trois pour un circuit. */
    std::string texte = avec_crc_valide(corps);

    ConfigTerrain  ter;
    RapportConfig  rap;
    uint32_t masque = lire_terrain(texte, &ter, &rap);

    verifier((masque & CONFIG_BLOC_TERRAIN_INCOMPLET) != 0u,
             "C15 leve : circuit sans nb_secteurs ni fichiers de bornes/reference");
}

static void test_terrain_circuit_complet_est_armable()
{
    printf("test_terrain_circuit_complet_est_armable\n");

    std::string corps = remplacer(corps_terrain_valide(), "type = ligne_droite\n", "type = circuit\n");
    corps = remplacer(corps, "nb_secteurs = 0\n",
                       "nb_secteurs = 4\n"
                       "secteurs = SECTEURS.CSV\n"
                       "reference = REF.CSV\n");
    std::string texte = avec_crc_valide(corps);

    ConfigTerrain  ter;
    RapportConfig  rap;
    uint32_t masque = lire_terrain(texte, &ter, &rap);

    verifier_u32(masque, 0u, "un circuit correctement rempli est armable");
    verifier(ter.nb_secteurs == 4, "nb_secteurs LU");
    verifier(strcmp(ter.fichier_secteurs, "SECTEURS.CSV") == 0, "nom de fichier de secteurs LU");
}

/* ===========================================================================
 *  16. Incertitudes — pour mille, bornees a [0, 1000]
 * ========================================================================= */

static void test_incertitudes_dans_bornes_acceptees()
{
    printf("test_incertitudes_dans_bornes_acceptees\n");

    std::string corps = corps_vehicule_valide();
    corps = remplacer(corps, "masse_g_pmille = 0\n", "masse_g_pmille = 120\n");
    corps = remplacer(corps, "diametre_pneu_um_pmille = 0\n", "diametre_pneu_um_pmille = 1000\n");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier_u32(masque, 0u, "120 et 1000 pour mille sont DANS la borne [0, 1000]");
    verifier(cfg.incert_masse_g_pmille == 120, "120 pour mille LU (12 %)");
    verifier(cfg.incert_diametre_pneu_um_pmille == 1000, "1000 pour mille (borne haute incluse) LU");
}

static void test_incertitude_hors_bornes_refusee()
{
    printf("test_incertitude_hors_bornes_refusee\n");

    /* 1001 depasse la borne haute — signature d'un pourcentage ecrit a la
     * place d'un pour-mille (config.cpp:154-157). */
    std::string corps = remplacer(corps_vehicule_valide(),
                                   "masse_g_pmille = 0\n", "masse_g_pmille = 1001\n");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_VALEUR_INVALIDE) != 0u, "C10 leve : 1001 pour mille > 1000");
    verifier(cfg.incert_masse_g_pmille == 0, "champ garde son defaut (0 = mesuree)");
}

static void test_incertitude_negative_refusee()
{
    printf("test_incertitude_negative_refusee\n");

    std::string corps = remplacer(corps_vehicule_valide(),
                                   "rapport_final_x1000_pmille = 0\n",
                                   "rapport_final_x1000_pmille = -1\n");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier((masque & CONFIG_BLOC_VALEUR_INVALIDE) != 0u, "C10 leve : incertitude negative refusee");
}

static void test_incertitude_absente_vaut_mesuree()
{
    printf("test_incertitude_absente_vaut_mesuree\n");

    std::string corps = remplacer(corps_vehicule_valide(), "masse_g_pmille = 0\n", "");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier_u32(masque, 0u, "cle d'incertitude absente => 0 => 'mesuree', non bloquant");
    verifier(cfg.incert_masse_g_pmille == 0, "0 par defaut");
}

/* ===========================================================================
 *  17. Cles absentes ≠ cles inconnues — l'asymetrie documentee de config.h
 * ========================================================================= */

static void test_cle_manquante_non_bloquante_mais_memorisee()
{
    printf("test_cle_manquante_non_bloquante_mais_memorisee\n");

    std::string corps = remplacer(corps_vehicule_valide(), "profil = A\n", "");
    std::string texte = avec_crc_valide(corps);

    ConfigVehicule cfg;
    RapportConfig  rap;
    uint32_t masque = lire_vehicule(texte, &cfg, &rap);

    verifier_u32(masque, 0u, "une cle MANQUANTE (pas dans le fichier) n'est PAS bloquante");
    verifier(rap.nb_cles_manquantes >= 1u, "mais elle est comptee");
    bool trouve = false;
    for (uint8_t i = 0; i < rap.nb_manquantes_memorisees; ++i) {
        if (strcmp(rap.manquantes[i], "profil") == 0) { trouve = true; }
    }
    verifier(trouve, "'profil' apparait nommement dans les cles manquantes");
    verifier(cfg.profil == CONFIG_PROFIL_A_SPEEDRUN, "defaut documente applique (profil A)");
}

/* ===========================================================================
 *  18. Utilitaires publics — premier_blocage, utilisable_au_stand, libelles
 * ========================================================================= */

static void test_config_utilisable_au_stand_liste_exacte()
{
    printf("test_config_utilisable_au_stand_liste_exacte\n");

    verifier(config_utilisable_au_stand(0u), "masque nul => utilisable");
    verifier(config_utilisable_au_stand(CONFIG_BLOC_CRC_ABSENT), "CRC absent seul => utilisable au stand");
    verifier(config_utilisable_au_stand(CONFIG_BLOC_MASSE_NULLE | CONFIG_BLOC_DIAMETRE_NUL |
                                         CONFIG_BLOC_RAPPORT_NUL),
             "les 3 A_MESURER seules => utilisable au stand");
    verifier(config_utilisable_au_stand(CONFIG_BLOC_TERRAIN_INCOMPLET), "terrain incomplet seul => utilisable au stand");

    verifier(!config_utilisable_au_stand(CONFIG_BLOC_FICHIER_ABSENT), "fichier illisible => PAS utilisable, meme au stand");
    verifier(!config_utilisable_au_stand(CONFIG_BLOC_CRC_FAUX), "CRC faux => PAS utilisable, meme au stand");
    verifier(!config_utilisable_au_stand(CONFIG_BLOC_CLE_INCONNUE), "faute de frappe => PAS utilisable, meme au stand");
    verifier(!config_utilisable_au_stand(CONFIG_BLOC_VALEUR_INVALIDE), "valeur hors bornes => PAS utilisable");
    verifier(!config_utilisable_au_stand(CONFIG_BLOC_INCOHERENCE), "incoherence => PAS utilisable");
}

static void test_premier_blocage_bit_de_poids_faible()
{
    printf("test_premier_blocage_bit_de_poids_faible\n");

    verifier(config_premier_blocage(0u) == 0u, "masque nul => aucun motif");
    verifier(config_premier_blocage(0x00000039u) == CONFIG_BLOC_FICHIER_ABSENT,
             "0x39 => le motif affiche en premier est C01 (le plus structurel)");
    verifier(config_premier_blocage(0x00006001u) == CONFIG_BLOC_FICHIER_ABSENT,
             "0x6001 => C01 egalement en premier");
    verifier(config_premier_blocage(CONFIG_BLOC_DIAMETRE_NUL | CONFIG_BLOC_RAPPORT_NUL) ==
             CONFIG_BLOC_DIAMETRE_NUL, "entre deux bits, le POIDS FAIBLE gagne");
}

static void test_chaque_bit_a_un_code_et_un_libelle_distincts()
{
    printf("test_chaque_bit_a_un_code_et_un_libelle_distincts\n");

    static const uint32_t k_tous_les_bits[] = {
        CONFIG_BLOC_FICHIER_ABSENT, CONFIG_BLOC_CRC_ABSENT, CONFIG_BLOC_CRC_FAUX,
        CONFIG_BLOC_MASSE_NULLE, CONFIG_BLOC_DIAMETRE_NUL, CONFIG_BLOC_RAPPORT_NUL,
        CONFIG_BLOC_CLE_INCONNUE, CONFIG_BLOC_SECTION_INCONNUE, CONFIG_BLOC_CLE_DUPLIQUEE,
        CONFIG_BLOC_VALEUR_INVALIDE, CONFIG_BLOC_LIGNE_TROP_LONGUE, CONFIG_BLOC_LIGNE_MALFORMEE,
        CONFIG_BLOC_SOUS_CDC, CONFIG_BLOC_INCOHERENCE, CONFIG_BLOC_TERRAIN_INCOMPLET,
    };
    const size_t n = sizeof k_tous_les_bits / sizeof k_tous_les_bits[0];
    verifier(n == 15u, "15 bits definis dans config.h — le compte n'a pas bouge sous nos pieds");

    for (size_t i = 0; i < n; ++i) {
        const char *code = config_code_blocage(k_tous_les_bits[i]);
        verifier(strcmp(code, "C00") != 0, "chaque bit reel a un code != C00");
        for (size_t j = 0; j < n; ++j) {
            if (i == j) { continue; }
            verifier(strcmp(code, config_code_blocage(k_tous_les_bits[j])) != 0,
                     "deux bits distincts n'ont jamais le meme code");
        }
    }

    verifier_str(config_code_blocage(0u), "C00", "bit nul => code de repli C00");
    verifier_str(config_libelle_blocage(0u), "", "bit nul => libelle vide");
    verifier_str(config_code_blocage((uint32_t)1u << 31), "C00", "bit inconnu (hors table) => C00");
}

/* ===========================================================================
 *  main
 * ========================================================================= */

int main()
{
    test_relve_reel_blocage_vehicule();
    test_relve_reel_blocage_terrain();

    test_fichier_valide_est_armable();
    test_terrain_valide_est_armable();

    test_crc_faux_est_refuse_et_replie();
    test_crc_faux_est_refuse_terrain();
    test_crc_absent_conserve_les_valeurs_mais_bloque_armement();
    test_crc_zero_explicite_equivaut_a_absent();

    test_fichier_absent_lire_null();
    test_fichier_vide();
    test_erreur_de_lecture_nest_pas_une_fin_de_fichier_propre();

    test_masse_nulle_refuse_armement();
    test_diametre_nul_refuse_armement();
    test_rapport_nul_refuse_armement();
    test_les_trois_a_mesurer_absentes_du_fichier();

    test_cle_inconnue_signalee_et_nommee();
    test_section_inconnue_signalee();
    test_cle_dupliquee_signalee_et_derniere_valeur_gagne();

    test_valeur_entiere_hors_bornes_refusee_et_nommee();
    test_valeur_enum_inconnue_refusee();
    test_valeur_texte_trop_longue_refusee_pas_tronquee();

    test_ligne_trop_longue_signalee_sans_effet_de_bord();
    test_ligne_sans_egal_est_malformee();
    test_section_non_terminee_est_malformee();

    test_cadence_sous_minimum_cdc_signalee();
    test_verdict_direct_sur_chacune_des_six_cadences_minimales();

    test_incoherence_veille_sommeil_inversees();
    test_terrain_depart_egal_arrivee_sur_ligne_droite();

    test_terrain_incomplet_nom_a_remplir();
    test_terrain_incomplet_depart_zero();
    test_terrain_incomplet_circuit_sans_secteurs();
    test_terrain_circuit_complet_est_armable();

    test_incertitudes_dans_bornes_acceptees();
    test_incertitude_hors_bornes_refusee();
    test_incertitude_negative_refusee();
    test_incertitude_absente_vaut_mesuree();

    test_cle_manquante_non_bloquante_mais_memorisee();

    test_config_utilisable_au_stand_liste_exacte();
    test_premier_blocage_bit_de_poids_faible();
    test_chaque_bit_a_un_code_et_un_libelle_distincts();

    printf("\n%u verifications, %u echec(s)\n", g_verifs, g_echecs);
    return (g_echecs == 0u) ? 0 : 1;
}
