/* ===========================================================================
 *  AI_RC — banc du budget radio, SANS CARTE
 *
 *  POURQUOI CE FICHIER EXISTE : phase-0.md §3.1 D2.
 *  La trame CHAUD transportait la charge d'un `AircGnss` (42 o), soit un paquet
 *  de 50 o. Demande d'occupation reelle : 68,67 % en CLASSIQUE et 73,96 % en
 *  MAX, pour un plafond de 50 % accorde au trafic periodique. Le gestionnaire
 *  refusait donc des trames et la cadence d'etat tombait a ~17,3 Hz pour 25
 *  exiges (EF-302a) — pendant que l'occupation MESUREE, elle, affichait ~500
 *  pour mille, c'est-a-dire une valeur d'apparence saine.
 *
 *  Le defaut a vecu parce que RIEN ne calculait ce chiffre : les commentaires
 *  de `radio.cpp` et de `materiel.md` parlaient d'une trame d'etat de 18 o qui
 *  n'existait nulle part. Ce banc calcule, a partir des TABLES REELLES du
 *  firmware et des tailles de charge figees par `airc_trames.h` :
 *    1. que la formule de temps d'antenne rend les valeurs de reference ;
 *    2. que chaque mode demande moins que son plafond, une trame de marge
 *       comprise, et moins que la borne dure d'EF-304 ;
 *    3. que la cadence d'EF-302 est REELLEMENT tenue, en faisant tourner le
 *       gestionnaire dix secondes contre une radio de banc ;
 *    4. qu'en BALISE il part bien une trame lente porteuse de POSITION
 *       (defaut D3) ;
 *    5. que l'ancien contenu — 42 o de charge CHAUD — serait ENCORE refuse
 *       aujourd'hui, et que ce banc le verrait.
 *
 *  ⚠️ C'est le MEME `radio.cpp` que celui de la carte : la seule partie exclue
 *  est le pilote SX1262 (voir -DAIRC_RADIO_SANS_MATERIEL dans radio.h).
 *
 *  Compilation et execution :
 *    g++ -std=c++17 -Wall -Wextra -fsanitize=address,undefined \
 *        -DAIRC_RADIO_SANS_MATERIEL -I ../src -I ../../commun \
 *        ../src/radio.cpp ../../commun/airc_trames.c ../../commun/airc_crc.c \
 *        test_radio.cpp -o /tmp/test_radio && /tmp/test_radio
 * ========================================================================= */

#include "radio.h"

#include <stdio.h>
#include <string.h>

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

static void verifier_egal(uint64_t obtenu, uint64_t attendu, const char *libelle)
{
    g_verifs++;
    if (obtenu != attendu) {
        g_echecs++;
        printf("  ECHEC : %s — attendu %llu, obtenu %llu\n", libelle,
               (unsigned long long)attendu, (unsigned long long)obtenu);
    }
}

/* ===========================================================================
 *  Radio de banc — le temps d'antenne est le VRAI calcul LoRa, le reste est
 *  instantane. Aucun registre, aucune attente : l'emission est achevee des
 *  qu'on la constate, et le gestionnaire imputera quand meme le cout complet
 *  du paquet a la fenetre d'occupation. C'est ce cout-la qu'on verifie.
 * ========================================================================= */
class RadioDeBanc : public InterfaceRadio {
public:
    explicit RadioDeBanc(const TableProfilsLoRa &profils)
        : profils_(profils), mode_(RADIO_MODE_CLASSIQUE),
          nb_emissions_(0u), octets_emis_(0u), derniere_taille_(0u)
    {
        memset(dernier_paquet_, 0, sizeof dernier_paquet_);
    }

    bool initialiser() override { return true; }
    bool appliquer_mode(ModeRadio mode) override { mode_ = mode; return true; }
    bool regler_puissance_dbm(int8_t) override { return true; }

    uint32_t temps_antenne_us(uint8_t taille_octets) const override
    {
        return radio_lora_temps_antenne_us(profils_.profil[mode_], taille_octets);
    }

    bool demarrer_emission(uint8_t *paquet, uint8_t taille) override
    {
        nb_emissions_++;
        octets_emis_ += taille;
        derniere_taille_ = taille;
        memcpy(dernier_paquet_, paquet, taille);
        return true;
    }
    bool emission_achevee() const override { return true; }
    bool terminer_emission() override { return true; }
    bool demarrer_reception() override { return true; }
    uint8_t lire_paquet(uint8_t *, uint8_t, QualiteLien *) override { return 0u; }
    bool repos() override { return true; }
    int16_t derniere_erreur() const override { return 0; }
    bool anomalie_configuration() const override { return false; }
    FamilleModulation famille() const override { return RADIO_FAMILLE_LORA; }

    uint32_t nb_emissions() const { return nb_emissions_; }
    uint8_t  derniere_taille() const { return derniere_taille_; }
    const uint8_t *dernier_paquet() const { return dernier_paquet_; }

private:
    TableProfilsLoRa profils_;
    ModeRadio        mode_;
    uint32_t         nb_emissions_;
    uint32_t         octets_emis_;
    uint8_t          derniere_taille_;
    uint8_t          dernier_paquet_[RADIO_PAQUET_MAX];
};

/* ===========================================================================
 *  Fournisseurs de charge
 * ========================================================================= */

/* Le fournisseur REEL du vehicule (principal.cpp) : AircChaud et AircFroid,
 * serialises par firmware/commun/. Les valeurs sont plausibles, ce qui compte
 * ici etant leur TAILLE et, pour la position, sa presence effective. */
static uint8_t fournisseur_reel(void *contexte, uint8_t type,
                                uint8_t *charge, uint8_t taille_max)
{
    (void)contexte;
    if (type == (uint8_t)AIRC_T_CHAUD) {
        AircChaud c;
        memset(&c, 0, sizeof c);
        c.t0_us           = 1234567u;
        c.latitude_udeg   = 45123456;
        c.longitude_udeg  = 5987654;
        c.vitesse_sol_cms = 2500u;
        const int n = airc_serialiser_chaud(&c, charge, taille_max);
        return (n > 0) ? (uint8_t)n : 0u;
    }
    if (type == (uint8_t)AIRC_T_FROID) {
        AircFroid f;
        memset(&f, 0, sizeof f);
        f.t0_us               = 1234567u;
        f.latitude_udeg       = 45123456;
        f.longitude_udeg      = 5987654;
        f.tension_batterie_mv = 7800u;
        f.etat                = 3u;
        f.nb_satellites       = 11u;
        f.type_fix            = 3u;
        const int n = airc_serialiser_froid(&f, charge, taille_max);
        return (n > 0) ? (uint8_t)n : 0u;
    }
    return 0u;
}

/* Le fournisseur D'AVANT le correctif : la charge d'un `AircGnss` (42 o) dans
 * la trame CHAUD. Il ne sert qu'a une chose — prouver que ce banc aurait vu le
 * defaut D2. */
static uint8_t fournisseur_avant_correctif(void *contexte, uint8_t type,
                                           uint8_t *charge, uint8_t taille_max)
{
    (void)contexte;
    AircTrame t;
    memset(&t, 0, sizeof t);
    if (type == (uint8_t)AIRC_T_CHAUD) {
        t.type = (uint8_t)AIRC_T_GNSS;
        t.u.gnss.latitude_udeg = 45123456;
    } else if (type == (uint8_t)AIRC_T_FROID) {
        t.type = (uint8_t)AIRC_T_SYS;
        t.u.sys.tension_batterie_mv = 7800u;
    } else {
        return 0u;
    }
    uint8_t brut[AIRC_TRAME_MAX];
    const int n = airc_encoder_trame(&t, brut, sizeof brut);
    if (n <= (int)(AIRC_ENTETE_TAILLE + AIRC_CRC_TAILLE)) { return 0u; }
    const uint8_t longueur = brut[3];
    if (longueur > taille_max) { return 0u; }
    memcpy(charge, brut + AIRC_ENTETE_TAILLE, longueur);
    return longueur;
}

/* ===========================================================================
 *  Outils de simulation
 * ========================================================================= */

struct ResultatSimulation {
    uint32_t emises_chaud;
    uint32_t emises_froid;
    uint32_t refus_chaud;
    uint32_t refus_froid;
    uint16_t occupation_pmille;
    uint16_t demande_pmille;
    bool     intenable;
};

/* Fait tourner le gestionnaire pendant `duree_s`, par pas de 2 ms — la periode
 * reelle de la tache radio du vehicule (AIRC_PERIODE_RF_MS). */
static ResultatSimulation simuler(ModeRadio mode, FournisseurCharge f,
                                  uint32_t duree_s)
{
    const TableProfilsLoRa profils = radio_profils_lora_defaut(868000000u);
    RadioDeBanc phy(profils);
    ConfigRadio cfg = radio_config_defaut(868000000u);
    cfg.mode_initial = mode;

    GestionnaireRadio g(phy, cfg);
    g.definir_fournisseur(f, NULL);
    (void)g.initialiser(0u);

    uint64_t t = 0u;
    for (uint32_t pas = 0u; pas < duree_s * 500u; ++pas) {
        t += 2000u;
        g.servir(t);
    }

    const DiagnosticRadio &d = g.diagnostic();
    ResultatSimulation r;
    r.emises_chaud      = d.nb_emises_chaud;
    r.emises_froid      = d.nb_emises_froid;
    r.refus_chaud       = d.nb_refus_occupation_chaud;
    r.refus_froid       = d.nb_refus_occupation_froid;
    r.occupation_pmille = d.occupation_pmille;
    r.demande_pmille    = d.demande_periodique_pmille;
    r.intenable         = d.cadence_periodique_intenable;
    return r;
}

/* ===========================================================================
 *  1. La formule de temps d'antenne rend les valeurs de reference
 * ========================================================================= */
static void banc_temps_antenne(void)
{
    printf("== Temps d'antenne — valeurs de reference ==\n");
    const TableProfilsLoRa p = radio_profils_lora_defaut(868000000u);

    /* Valeurs publiees par decoupage.md §4.2 et par phase-0.md §3.1 D2. Si
       elles bougent, c'est la formule qui a change, et tout le reste du budget
       avec elle. */
    verifier_egal(radio_lora_temps_antenne_us(p.profil[RADIO_MODE_CLASSIQUE], 18u),
                  12864u, "SF7/BW500, 18 o (decoupage.md §4.2)");
    verifier_egal(radio_lora_temps_antenne_us(p.profil[RADIO_MODE_CLASSIQUE], 50u),
                  24384u, "SF7/BW500, 50 o (le paquet du defaut D2)");
    verifier_egal(radio_lora_temps_antenne_us(p.profil[RADIO_MODE_MAX], 50u),
                  43648u, "SF8/BW500, 50 o");
    verifier_egal(radio_lora_temps_antenne_us(p.profil[RADIO_MODE_CLASSIQUE], 24u),
                  15424u, "SF7/BW500, 24 o (paquet CHAUD apres correctif)");
    verifier_egal(radio_lora_temps_antenne_us(p.profil[RADIO_MODE_MAX], 24u),
                  28288u, "SF8/BW500, 24 o");
    verifier_egal(radio_lora_temps_antenne_us(p.profil[RADIO_MODE_CLASSIQUE], 33u),
                  17984u, "SF7/BW500, 33 o (paquet FROID apres correctif)");
    verifier_egal(radio_lora_temps_antenne_us(p.profil[RADIO_MODE_MAX], 33u),
                  33408u, "SF8/BW500, 33 o");
    verifier_egal(radio_lora_temps_antenne_us(p.profil[RADIO_MODE_BALISE], 33u),
                  246784u, "SF9/BW125, 33 o");

    /* Hors domaine : refus explicite, pas un chiffre faux. */
    ProfilLoRa hs = p.profil[RADIO_MODE_CLASSIQUE];
    hs.facteur_etalement = 6u;
    verifier_egal(radio_lora_temps_antenne_us(hs, 24u), 0u,
                  "SF6 refuse (la constante 4,25 ne vaut que pour SF >= 7)");
}

/* ===========================================================================
 *  2. Tailles de paquet — ce que le vehicule met REELLEMENT sur le fil
 * ========================================================================= */
static void banc_tailles(void)
{
    printf("== Tailles de paquet ==\n");
    verifier_egal(AIRC_CHAUD_TAILLE, 16u, "charge CHAUD");
    verifier_egal(AIRC_FROID_TAILLE, 25u, "charge FROID");
    verifier_egal(AIRC_ENTETE_TAILLE + AIRC_CHAUD_TAILLE + AIRC_CRC_TAILLE, 24u,
                  "paquet CHAUD sur le fil");
    verifier_egal(AIRC_ENTETE_TAILLE + AIRC_FROID_TAILLE + AIRC_CRC_TAILLE, 33u,
                  "paquet FROID sur le fil");
    /* La borne du correctif D2, ecrite dans phase-0.md : <= 29 o. */
    verifier(AIRC_ENTETE_TAILLE + AIRC_CHAUD_TAILLE + AIRC_CRC_TAILLE <= 29u,
             "paquet CHAUD sous la borne de 29 o (phase-0 D2)");

    /* Ce que le fournisseur reel produit, et rien d'autre. */
    uint8_t charge[RADIO_CHARGE_MAX];
    verifier_egal(fournisseur_reel(NULL, (uint8_t)AIRC_T_CHAUD, charge, sizeof charge),
                  AIRC_CHAUD_TAILLE, "longueur servie pour CHAUD");
    verifier_egal(fournisseur_reel(NULL, (uint8_t)AIRC_T_FROID, charge, sizeof charge),
                  AIRC_FROID_TAILLE, "longueur servie pour FROID");
}

/* ===========================================================================
 *  3. Budget par mode — EF-304 (<= 60 %) et plafond periodique du mode
 * ========================================================================= */
static void banc_budget(void)
{
    printf("== Budget d'occupation, mode par mode ==\n");
    const TableProfilsLoRa profils = radio_profils_lora_defaut(868000000u);
    const TableCadences    cad     = radio_cadences_defaut();
    const ConfigRadio      cfg     = radio_config_defaut(868000000u);

    const uint8_t paquet_chaud = AIRC_ENTETE_TAILLE + AIRC_CHAUD_TAILLE + AIRC_CRC_TAILLE;
    const uint8_t paquet_froid = AIRC_ENTETE_TAILLE + AIRC_FROID_TAILLE + AIRC_CRC_TAILLE;

    for (unsigned m = 0; m < (unsigned)RADIO_NB_MODES; ++m) {
        const ProfilCadence &c = cad.profil[m];
        const uint32_t t_chaud = radio_lora_temps_antenne_us(profils.profil[m],
                                                             paquet_chaud);
        const uint32_t t_froid = radio_lora_temps_antenne_us(profils.profil[m],
                                                             paquet_froid);
        uint64_t demande = 0u;
        if (c.periode_chaud_us != 0u) {
            demande += (uint64_t)t_chaud * 1000000ull / c.periode_chaud_us;
        }
        if (c.periode_froid_us != 0u) {
            demande += (uint64_t)t_froid * 1000000ull / c.periode_froid_us;
        }
        const uint32_t pmille = (uint32_t)(demande / 1000ull);

        printf("   mode %u : demande %u pour mille (plafond periodique %u, EF-304 %u)\n",
               m, (unsigned)pmille, (unsigned)c.plafond_periodique_pmille,
               (unsigned)cfg.plafond_evenement_pmille);

        /* EF-304 : la borne dure du CDC, tous trafics confondus. */
        verifier(pmille <= 600u, "EF-304 : demande periodique <= 60 %");
        /* Le plafond du mode doit laisser passer la demande ET la trame
           suivante : c'est le critere qui manquait, et c'est celui qui decide
           si la cadence tient. */
        const uint32_t marge = (c.periode_chaud_us != 0u)
            ? (uint32_t)((uint64_t)t_chaud * 1000ull / RADIO_FENETRE_OCCUPATION_US)
            : (uint32_t)((uint64_t)t_froid * 1000ull / RADIO_FENETRE_OCCUPATION_US);
        verifier(pmille + marge <= c.plafond_periodique_pmille,
                 "demande + une trame <= plafond periodique du mode");
        /* La reserve d'evenements d'EF-303 ne doit jamais devenir negative. */
        verifier(c.plafond_periodique_pmille < cfg.plafond_evenement_pmille,
                 "reserve d'evenement non nulle (EF-303)");
    }
}

/* ===========================================================================
 *  4. Cadence REELLEMENT tenue — EF-302a/b/c
 * ========================================================================= */
static void banc_cadences(void)
{
    printf("== Cadence tenue, gestionnaire en marche (10 s simulees) ==\n");

    const ResultatSimulation cla = simuler(RADIO_MODE_CLASSIQUE, fournisseur_reel, 10u);
    printf("   CLASSIQUE : %u CHAUD, %u FROID, %u refus, occupation %u/1000,"
           " demande %u/1000\n",
           (unsigned)cla.emises_chaud, (unsigned)cla.emises_froid,
           (unsigned)(cla.refus_chaud + cla.refus_froid),
           (unsigned)cla.occupation_pmille, (unsigned)cla.demande_pmille);
    /* ⚠️ Tolerance d'UNE trame, et une seule : la premiere echeance tombe a
       t = periode, donc une fenetre de 10 s en contient au plus 10 x cadence,
       et la derniere peut tomber juste apres le dernier pas de simulation. La
       tolerance porte sur le bord de la simulation, pas sur la cadence. */
    verifier(cla.emises_chaud >= 250u - 1u, "EF-302a : >= 25 trames d'etat par seconde");
    verifier(cla.emises_froid >= 50u - 1u,  "EF-302a : >= 5 trames lentes par seconde");
    verifier(cla.refus_chaud == 0u && cla.refus_froid == 0u,
             "aucun refus d'occupation en CLASSIQUE");
    verifier(!cla.intenable, "CLASSIQUE : cadence declaree tenable");

    const ResultatSimulation max = simuler(RADIO_MODE_MAX, fournisseur_reel, 10u);
    printf("   MAX       : %u CHAUD, %u FROID, %u refus, occupation %u/1000,"
           " demande %u/1000\n",
           (unsigned)max.emises_chaud, (unsigned)max.emises_froid,
           (unsigned)(max.refus_chaud + max.refus_froid),
           (unsigned)max.occupation_pmille, (unsigned)max.demande_pmille);
    verifier(max.emises_chaud >= 150u - 1u, "EF-302b : >= 15 trames d'etat par seconde");
    verifier(max.emises_froid >= 30u - 1u,  "EF-302b : >= 3 trames lentes par seconde");
    verifier(max.refus_chaud == 0u && max.refus_froid == 0u,
             "aucun refus d'occupation en MAX");
    verifier(!max.intenable, "MAX : cadence declaree tenable");

    /* BALISE : une trame lente toutes les 5 s, aucune trame d'etat. */
    const ResultatSimulation bal = simuler(RADIO_MODE_BALISE, fournisseur_reel, 20u);
    printf("   BALISE    : %u CHAUD, %u FROID, occupation %u/1000, demande %u/1000\n",
           (unsigned)bal.emises_chaud, (unsigned)bal.emises_froid,
           (unsigned)bal.occupation_pmille, (unsigned)bal.demande_pmille);
    verifier_egal(bal.emises_chaud, 0u, "BALISE : pas de trame d'etat");
    verifier(bal.emises_froid >= 3u, "EF-302c : une trame toutes les 5 s");
    verifier(!bal.intenable, "BALISE : cadence declaree tenable");
}

/* ===========================================================================
 *  5. Defaut D3 — en BALISE, la trame emise PORTE une position
 * ========================================================================= */
static void banc_balise_position(void)
{
    printf("== BALISE : la trame emise porte une position (defaut D3) ==\n");

    const TableProfilsLoRa profils = radio_profils_lora_defaut(868000000u);
    RadioDeBanc phy(profils);
    ConfigRadio cfg = radio_config_defaut(868000000u);
    cfg.mode_initial = RADIO_MODE_BALISE;

    GestionnaireRadio g(phy, cfg);
    g.definir_fournisseur(fournisseur_reel, NULL);
    (void)g.initialiser(0u);

    uint64_t t = 0u;
    for (uint32_t pas = 0u; pas < 5000u; ++pas) {   /* 10 s */
        t += 2000u;
        g.servir(t);
    }
    verifier(phy.nb_emissions() >= 1u, "BALISE : au moins un paquet est parti");

    /* Le paquet est relu comme le fera la station sol : decodage de la trame,
       puis deserialisation de la charge FROID. Aucun cast. */
    AircTrame trame;
    size_t consomme = 0u;
    const AircResultat r = airc_decoder(phy.dernier_paquet(), phy.derniere_taille(),
                                        &trame, &consomme);
    /* CHAUD et FROID ont une charge libre : le decodeur commun rend
       AIRC_TYPE_INCONNU et conserve les octets bruts (CDC EX-01). */
    verifier(r == AIRC_TYPE_INCONNU, "charge FROID libre : type non structure");
    verifier_egal(trame.type, (uint8_t)AIRC_T_FROID, "le paquet de BALISE est un FROID");

    AircFroid f;
    verifier(airc_deserialiser_froid(trame.u.brut, trame.longueur_charge, &f) == AIRC_OK,
             "la charge FROID se deserialise");
    verifier_egal((uint64_t)(uint32_t)f.latitude_udeg, (uint64_t)(uint32_t)45123456,
                  "BALISE : latitude transmise");
    verifier_egal((uint64_t)(uint32_t)f.longitude_udeg, (uint64_t)(uint32_t)5987654,
                  "BALISE : longitude transmise");
    verifier_egal(f.tension_batterie_mv, 7800u, "BALISE : tension transmise");
}

/* ===========================================================================
 *  6. Le defaut D2 lui-meme : l'ancien contenu serait ENCORE refuse
 *
 *  ⚠️ Ce banc-ci ne verifie pas le correctif, il verifie QU'ON VERRAIT LE
 *  DEFAUT. Sans lui, rien ne prouve que les cinq bancs precedents mesurent
 *  quelque chose.
 * ========================================================================= */
static void banc_defaut_d2_serait_vu(void)
{
    printf("== Temoin : le contenu d'avant le correctif est refuse ==\n");

    const ResultatSimulation avant = simuler(RADIO_MODE_CLASSIQUE,
                                             fournisseur_avant_correctif, 10u);
    printf("   CLASSIQUE avec 42 o de charge CHAUD : %u emises, %u refusees,"
           " occupation %u/1000\n",
           (unsigned)avant.emises_chaud, (unsigned)avant.refus_chaud,
           (unsigned)avant.occupation_pmille);

    verifier(avant.refus_chaud > 0u,
             "temoin : le paquet de 50 o fait refuser des trames d'etat");
    verifier(avant.emises_chaud < 250u,
             "temoin : la cadence de 25 Hz n'est PAS tenue avec 50 o");
    /* Et l'occupation MESUREE, elle, reste sous le plafond : c'est tout le
       defaut. Le chiffre qui rassure est le chiffre qui ment. */
    verifier(avant.occupation_pmille <= 500u,
             "temoin : l'occupation mesuree reste d'apparence saine");
}

int main(void)
{
    printf("=== Banc du budget radio — defauts D2 et D3 ===\n\n");
    banc_temps_antenne();
    banc_tailles();
    banc_budget();
    banc_cadences();
    banc_balise_position();
    banc_defaut_d2_serait_vu();

    printf("\n=========================================\n");
    printf("  %u verifications, %u echecs\n", g_verifs, g_echecs);
    printf("=========================================\n");
    return (g_echecs == 0u) ? 0 : 1;
}
