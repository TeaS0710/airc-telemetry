/* ===========================================================================
 *  AI_RC — BANC DU JOURNAL DE BORD : ce qui part reellement sur la carte
 *
 *  POURQUOI CE FICHIER EXISTE : inventaire.md §4.4, lot J2 — et phase-0.md §4,
 *  qui le reclame depuis le debut. `journal.cpp` fait 1 018 lignes et n'a
 *  JAMAIS ecrit un octet, ni sur une vraie carte ni sur une fausse. Le lot J1 a
 *  prouve ce que le journal fait quand la carte n'est PAS montee (banc
 *  test_journal_montage.cpp, 59 verifications). Ce banc-ci prouve ce qu'il
 *  ECRIT quand elle l'est.
 *
 *  ⚠️ CE QUE CE BANC RELIT, ET AVEC QUOI. Les octets ecrits sont conserves par
 *  la fausse carte (tests/faux/SdFat.h, section « CAPTURE DU FLUX ECRIT ») puis
 *  redonnes a `airc_analyseur_alimenter()` — LE decodeur de commun/, celui-la
 *  meme que le PC emploiera. Un banc qui relirait avec son propre decodeur ne
 *  prouverait rien sur le fichier que le PC lira.
 *
 *  CE QU'IL PROUVE, dans cet ordre — chaque point avec un cas POSITIF et un cas
 *  NEGATIF, parce qu'une propriete qu'on ne sait pas faire echouer n'est pas
 *  verifiee :
 *
 *   §1  EN-TETE DE RUN (EF-205) + INCERTITUDE (EF-613)
 *   §2  ⚠️ LE PIED DE RUN (EF-208) — la trame qui distingue une fin normale
 *       d'une coupure d'alimentation. Positif : un run ferme proprement le
 *       porte, en DERNIERE position, en UN seul exemplaire. Negatif : un run
 *       interrompu n'en a pas, et AUCUN n'est fabrique apres coup.
 *   §3  ⚠️ D1 — fermeture demandee PENDANT une ecriture en cours. Positif : la
 *       demande deposee au pire instant et honoree APRES la tranche ne perd
 *       rien et ne double rien. TEMOIN : la meme demande servie EN REENTRANCE
 *       — ce que ferait une seconde tache — produit un fichier qui declare une
 *       FIN NORMALE alors que des octets ont ete perdus. Silencieux.
 *   §4  ⚠️ D7 — le chien de garde pendant une vidange longue. Positif : avec le
 *       rappel de progression, 8 s de plafond ne sont jamais approchees.
 *       TEMOIN : sans lui, a la duree de bloc que journal.h nomme lui-meme
 *       (62,5 ms), le chien EXPIRE et coupe la fermeture du run.
 *   §5  ENF-308 — vidange d'urgence sur baisse de tension, avec EF-409.
 *   §6  Le decoupage en tranches de 512 o : le verrou du bus partage avec la
 *       centrale inertielle est PRIS ET RENDU a chaque tranche.
 *   §7  Battements a compteurs cumules (EF-207) : ce qu'un log TRONQUE donne
 *       encore.
 *
 *  ⚠️ IL N'EXISTE PAS ENCORE D'ENVIRONNEMENT `native` DANS platformio.ini (lot
 *  C4). Ce banc se compile donc a la main, exactement comme celui de J1 :
 *
 *    cd firmware/vehicule/tests
 *    g++ -std=c++17 -Wall -Wextra -Wshadow -fsanitize=address,undefined \
 *        -I faux -I ../src -I ../../commun \
 *        test_journal.cpp ../src/journal.cpp ../src/tampon.cpp \
 *        ../../commun/airc_trames.c ../../commun/airc_crc.c \
 *        ../../commun/airc_registre.c \
 *        -o /tmp/test_journal && /tmp/test_journal
 *
 *  ⚠️ C'est le MEME `journal.cpp` que celui de la carte : seules les entetes
 *  materielles sont fausses (tests/faux/), et elles le sont de facon
 *  DOCUMENTEE et VERIFIEE — voir §0.1, qui verifie le faux avant de s'en servir.
 *
 * ========================================================================= */

// ⚠️⚠️ CE BANC N'EST PAS ENCORE ENREGISTRE DANS platformio.ini — ET CE N'EST PAS
// UN OUBLI. `platformio.ini` est sous le jeton du lot C4 ; le lot J2 ne le
// touche pas. Contrairement a ce qu'annonce son propre commentaire (il se dit
// balayer les bancs par motif), ce fichier nomme chaque banc un par un :
// l'environnement `native_test_journal` ne compile que
// `test_journal_montage.cpp`. Sans la strophe ci-dessous, ce banc ne tourne
// QU'A LA MAIN — et un banc qui ne tourne pas en integration finit par ne plus
// tourner du tout.
//
// ⚠️ Bloc en commentaires de LIGNE et non de bloc, deliberement : les motifs de
// `build_src_filter` contiennent une barre oblique suivie d'une etoile, qui
// fermerait un commentaire de bloc. journal.h porte le meme avertissement, pour
// s'etre fait prendre une fois.
//
//     [env:native_test_journal_contenu]
//     extends = env:native
//     build_src_filter =
//         -<*>
//         +<../tests/test_journal.cpp>
//         +<../tests/faux/*>
//         +<journal.cpp>
//         +<tampon.cpp>
//         +<../../commun/*.c>
//         -<../../commun/tests/*>

#include "journal.h"

#include <stdio.h>
#include <string.h>

/* Definition exigee par tests/faux/SdFat.h (comme dans le banc de J1). */
CompteursSupport g_acces_support = {0, 0, 0, 0, 0, 0};

/* ===========================================================================
 *  §0 — OUTILLAGE
 * ========================================================================= */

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

/* --- annonce : ce que l'operateur voit partir a la radio et a l'OLED ------ */
static unsigned g_nb_annonces = 0;
static int32_t  g_dernier_code_annonce = -1;
static uint8_t  g_derniere_gravite = 0;
static uint8_t  g_dernier_type_annonce = 0;

static void annonce_de_banc(const AircEvenement& evenement, void* contexte)
{
    (void)contexte;
    ++g_nb_annonces;
    g_dernier_type_annonce = evenement.type;
    g_derniere_gravite     = evenement.gravite;
    g_dernier_code_annonce = evenement.valeur_a;
}

/* ---------------------------------------------------------------------------
 *  §0.2 — VERROU DU BUS SPI PARTAGE, INSTRUMENTE
 *
 *  ⚠️ CE QUI EST MESURE ICI N'EST PAS « le verrou a-t-il ete pris », c'est
 *  « COMBIEN D'OCTETS SONT PARTIS PENDANT UNE MEME DETENTION ». C'est la seule
 *  grandeur qui distingue un journal qui decoupe ses ecritures d'un journal qui
 *  retient le bus pour tout un bloc de 32,5 ko — et le bus, ici, est
 *  PHYSIQUEMENT celui de la centrale inertielle (journal.h, en tete).
 * ------------------------------------------------------------------------- */
static unsigned g_prises_bus = 0;
static unsigned g_rendus_bus = 0;
static unsigned g_profondeur_bus = 0;
static unsigned g_profondeur_bus_max = 0;
static size_t   g_capture_a_la_prise = 0;
static size_t   g_octets_max_par_prise = 0;

static void prendre_bus_de_banc(void)
{
    ++g_prises_bus;
    ++g_profondeur_bus;
    if (g_profondeur_bus > g_profondeur_bus_max) {
        g_profondeur_bus_max = g_profondeur_bus;
    }
    /* Position du flux ecrit A L'INSTANT DE LA PRISE : la difference avec le
     * rendu donne le nombre d'octets partis sans que le bus ait ete rendu. */
    g_capture_a_la_prise = g_capture_sd.taille;
}

static void rendre_bus_de_banc(void)
{
    ++g_rendus_bus;
    const size_t dans_prise = g_capture_sd.taille - g_capture_a_la_prise;
    if (dans_prise > g_octets_max_par_prise) {
        g_octets_max_par_prise = dans_prise;
    }
    if (g_profondeur_bus > 0u) { --g_profondeur_bus; }
}

/* ---------------------------------------------------------------------------
 *  §0.3 — CHIEN DE GARDE MODELISE — defaut D7
 *
 *  Le journal ne connait pas le chien de garde et n'a pas a le connaitre : il
 *  SIGNALE sa progression (RappelProgression, journal.h) et l'appelant decide.
 *  Ce modele est donc du cote de l'appelant, comme sur la carte :
 *    - l'horloge n'avance que pendant les ecritures SD (c'est la seule chose
 *      qui bloque reellement) ;
 *    - `respirer()` -> `esp_task_wdt_reset()` -> rearmement ;
 *    - au-dela de `plafond_us` sans rearmement, `panic = true` redemarre la
 *      carte AU MILIEU de la fermeture du run.
 * ------------------------------------------------------------------------- */
struct ChienDeGarde {
    uint64_t horloge_us;
    uint64_t dernier_rearmement_us;
    uint32_t plafond_us;
    uint32_t nb_rearmements;
    uint64_t attente_max_us;
    unsigned nb_expirations;
};

static ChienDeGarde g_chien = {0u, 0u, 8000000u, 0u, 0u, 0u};

static void chien_armer(uint32_t plafond_us)
{
    g_chien.horloge_us            = 0u;
    g_chien.dernier_rearmement_us = 0u;
    g_chien.plafond_us            = plafond_us;
    g_chien.nb_rearmements        = 0u;
    g_chien.attente_max_us        = 0u;
    g_chien.nb_expirations        = 0u;
}

static void chien_avancer(uint64_t duree_us)
{
    g_chien.horloge_us += duree_us;
    const uint64_t attente = g_chien.horloge_us - g_chien.dernier_rearmement_us;
    if (attente > g_chien.attente_max_us) { g_chien.attente_max_us = attente; }
    if (attente > (uint64_t)g_chien.plafond_us) { ++g_chien.nb_expirations; }
}

static void progression_de_banc(void* contexte)
{
    (void)contexte;
    ++g_chien.nb_rearmements;
    g_chien.dernier_rearmement_us = g_chien.horloge_us;
}

/* ---------------------------------------------------------------------------
 *  §0.4 — RELECTURE DU FICHIER, avec le decodeur de commun/
 * ------------------------------------------------------------------------- */
#define BANC_TRAMES_JOURNAL_MAX 512u

struct Relecture {
    AircAnalyseur analyseur;
    uint32_t nb_total;
    uint32_t nb_par_type[256];
    uint8_t  type_derniere;
    uint32_t rang_dernier_pied;      /* rang de la derniere trame PIED lue */
    /* Trames PRODUITES PAR LE JOURNAL (HDR, INCERT, PIED, BATTEMENT, EVT),
     * conservees en entier : ce sont les seules dont le contenu est en jeu. */
    AircTrame journal[BANC_TRAMES_JOURNAL_MAX];
    uint32_t  nb_journal;
    /* Une sequence vue deux fois = une trame doublee ; c'est exactement ce que
     * D1 doit rendre impossible. Le compteur est indexe par la sequence sur
     * 16 bits, donc valable tant qu'un cas de banc reste sous 65 536 trames. */
    uint16_t vues_par_sequence[65536];
    uint32_t nb_sequences_doublees;
};

static Relecture g_relu;

static void rappel_relecture(const AircTrame* trame, AircResultat resultat, void* contexte)
{
    (void)contexte;
    if (resultat != AIRC_OK && resultat != AIRC_TYPE_INCONNU) { return; }

    ++g_relu.nb_total;
    ++g_relu.nb_par_type[trame->type];
    g_relu.type_derniere = trame->type;
    if (trame->type == (uint8_t)AIRC_T_PIED) {
        g_relu.rang_dernier_pied = g_relu.nb_total;
    }

    if (g_relu.vues_par_sequence[trame->sequence] == 1u) {
        ++g_relu.nb_sequences_doublees;
    }
    if (g_relu.vues_par_sequence[trame->sequence] < 0xFFFFu) {
        ++g_relu.vues_par_sequence[trame->sequence];
    }

    const bool trame_de_journal =
        trame->type == (uint8_t)AIRC_T_HDR ||
        trame->type == (uint8_t)AIRC_T_INCERT ||
        trame->type == (uint8_t)AIRC_T_PIED ||
        trame->type == (uint8_t)AIRC_T_BATTEMENT ||
        trame->type == (uint8_t)AIRC_T_EVT;
    if (trame_de_journal && g_relu.nb_journal < BANC_TRAMES_JOURNAL_MAX) {
        g_relu.journal[g_relu.nb_journal++] = *trame;
    }
}

/* Relit les `n` premiers octets de la capture. `n = 0` veut dire « tout ». */
static void relire(size_t n)
{
    memset(&g_relu, 0, sizeof g_relu);
    airc_analyseur_init(&g_relu.analyseur);

    size_t dispo = g_capture_sd.taille;
    if (dispo > g_capture_sd.capacite) { dispo = g_capture_sd.capacite; }
    if (n == 0u || n > dispo) { n = dispo; }

    airc_analyseur_alimenter(&g_relu.analyseur, g_capture_sd.octets, n,
                             rappel_relecture, nullptr);
}

/* ⚠️ Plusieurs verifications lisent `journal[nb_journal - 1]` en disant « la
 * derniere trame ». C'est vrai TANT QUE la table n'a pas sature. Une table
 * pleine ferait passer un battement pour un pied de run — precisement le genre
 * de valeur fausse d'apparence juste que ce banc traque. On le verifie. */
static void verifier_relecture_non_saturee(void)
{
    verifier(g_relu.nb_journal < BANC_TRAMES_JOURNAL_MAX,
             "la table de relecture n'a pas sature : « derniere trame » veut "
             "bien dire derniere trame");
}

/* Le journal a-t-il fabrique un flux propre ? Aucune resynchronisation, aucun
 * CRC faux, aucun octet jete : le PC lira exactement ce que le journal croit
 * avoir ecrit. */
static bool flux_propre(void)
{
    return g_relu.analyseur.nb_crc_faux == 0u &&
           g_relu.analyseur.nb_resync == 0u &&
           g_relu.analyseur.nb_octets_rejetes == 0u &&
           g_relu.analyseur.nb_malformees == 0u;
}

/* ---------------------------------------------------------------------------
 *  §0.5 — REMISE A ZERO ET CONFIGURATIONS
 * ------------------------------------------------------------------------- */
static void remettre_a_zero(void)
{
    memset(&g_acces_support, 0, sizeof g_acces_support);
    capture_sd_vider();
    g_octets_acceptes_restants = (size_t)-1;
    g_hook_ecriture = nullptr;
    g_hook_contexte = nullptr;
    g_prises_bus = 0;
    g_rendus_bus = 0;
    g_profondeur_bus = 0;
    g_profondeur_bus_max = 0;
    g_capture_a_la_prise = 0;
    g_octets_max_par_prise = 0;
    g_nb_annonces = 0;
    g_dernier_code_annonce = -1;
    g_derniere_gravite = 0;
    g_dernier_type_annonce = 0;
}

static airc::ConfigJournal config_de_banc(SPIClass* bus, airc::ModeJournal mode)
{
    airc::ConfigJournal c;
    memset(&c, 0, sizeof c);
    c.mode                        = mode;
    c.taille_bloc_o               = airc::JOURNAL_TAILLE_BLOC_DEFAUT_O;
    c.periode_battement_us        = airc::JOURNAL_PERIODE_BATTEMENT_DEFAUT_US;
    c.marge_carte_min_o           = airc::JOURNAL_MARGE_CARTE_DEFAUT_O;
    c.nb_battements_differes_max  = airc::JOURNAL_BATTEMENTS_DIFFERES_MAX;
    c.tension_vidange_mv          = 3300u;
    c.confirmations_tension       = 3u;
    c.seuil_tampon_pct            = 80u;
    c.hysteresis_tampon_pct       = 10u;
    c.bus_spi                     = bus;
    c.broche_cs                   = 47;      /* LilyGO issue #140 */
    c.frequence_hz                = 10000000u;
    c.prendre_bus                 = prendre_bus_de_banc;
    c.rendre_bus                  = rendre_bus_de_banc;
    return c;
}

/* En-tete de run REPERABLE : chaque champ porte une valeur qu'on ne peut pas
 * confondre avec un zero d'initialisation. EF-205 exige que l'en-tete vienne de
 * l'appelant ; on verifie qu'il ressort intact du fichier. */
static AircEnteteRun entete_de_banc(void)
{
    AircEnteteRun e;
    memset(&e, 0, sizeof e);
    e.version_format        = 0xEEEEu;   /* sera ECRASE par le journal */
    e.horodatage_utc_us     = 1700000000000000ull;
    e.horodatage_rtc_s      = 1754400000u;
    e.version_firmware      = 0x6F2ADDAu;
    e.crc_config            = 0x12345678u;
    e.crc_terrain           = 0x9ABCDEF0u;
    e.profil_vehicule       = 1u;        /* B touring */
    e.mode_log              = 0xAAu;     /* sera ECRASE par le journal */
    e.mode_radio            = 2u;
    e.modele_dyn_gnss_confirme = 1u;
    e.cadence_accel_hz      = 4000u;
    e.cadence_gyro_hz       = 1000u;
    e.cadence_magneto_hz    = 200u;
    e.cadence_gnss_hz       = 10u;
    e.cadence_baro_hz       = 10u;
    e.masse_g               = 1234567;
    e.diametre_pneu_um      = 86000;
    e.rapport_final_x1000   = 5250;
    e.pression_depart_pa    = 101325;
    e.temperature_depart_cdeg = 2150;
    e.humidite_depart_pmille  = 455u;
    e.sources_presentes     = 0x003Fu;
    return e;
}

static airc::HorodatageRtc rtc_de_banc(bool valide)
{
    airc::HorodatageRtc h;
    memset(&h, 0, sizeof h);
    h.annee = 2026u; h.mois = 8u; h.jour = 6u;
    h.heure = 14u;   h.minute = 32u; h.seconde = 7u;
    h.valide = valide;
    return h;
}

/* ---------------------------------------------------------------------------
 *  §0.6 — REMPLISSAGE DU TAMPON avec de vraies trames encodees
 *
 *  Le tampon porte des trames DEJA ENCODEES : le journal les recopie telles
 *  quelles. Publier de vraies trames d'accelerometre est donc la seule facon de
 *  relire ensuite le fichier comme le PC le fera.
 * ------------------------------------------------------------------------- */
static uint32_t publier_donnees(airc::Tampon& tampon, airc::SequenceurTrames& seq,
                                uint32_t octets_cible, uint32_t t0_us)
{
    airc::StatsTampon avant_stats;
    tampon.lire_stats(avant_stats);
    uint32_t publiees = 0u;
    uint32_t horodatage = t0_us;

    while (true) {
        airc::StatsTampon st;
        tampon.lire_stats(st);
        if (st.nb_octets_publies - avant_stats.nb_octets_publies >= octets_cible) {
            break;
        }
        AircTrame trame;
        memset(&trame, 0, sizeof trame);
        trame.type     = (uint8_t)AIRC_T_ACC;
        trame.sequence = seq.suivante();
        trame.u.bloc.t0_us          = horodatage;
        trame.u.bloc.cadence_hz     = 4000u;
        trame.u.bloc.nb_echantillons = AIRC_BLOC_ECH_MAX;
        for (uint8_t i = 0; i < AIRC_BLOC_ECH_MAX; ++i) {
            trame.u.bloc.x[i] = (int16_t)(i + 1);
            trame.u.bloc.y[i] = (int16_t)(-i);
            trame.u.bloc.z[i] = (int16_t)(1000 + i);
        }
        trame.u.bloc.drapeaux_qualite = AIRC_Q_OK;
        if (!tampon.publier_trame(trame)) { break; }
        ++publiees;
        horodatage += 10000u;
    }
    return publiees;
}

/* ===========================================================================
 *  Etat global de banc : objets lourds en statique (le tampon alloue une fois
 *  et ne libere jamais — c'est sa regle, ENF-101 — donc on ne le multiplie pas)
 * ========================================================================= */
static SPIClass                g_bus;
static airc::Tampon            g_tampon_petit;   /* 256 Kio */
static airc::Tampon            g_tampon_grand;   /* 4 Mio, comme la carte */
static airc::SequenceurTrames  g_sequenceur;
static airc::CompteursSources  g_compteurs;

/* Fausse carte montee, spacieuse. */
static void preparer_carte(SdFs& carte)
{
    carte.regler_montage(true);
    carte.regler_espace(65536u, 32768u);   /* 2 Gio libres */
    (void)carte.begin_de_banc();
}

/* ===========================================================================
 *  §3 — contexte du defaut D1 (declare ici : le hook d'ecriture y touche)
 * ========================================================================= */
struct ContexteD1 {
    airc::Journal* journal;
    unsigned       nb_writes_vues;
    unsigned       write_declencheur;
    bool           reentrant;        /* true = TEMOIN : on rentre dans le journal */
    bool           demande_posee;    /* discipline : on note, on ne fait rien */
    bool           deja_declenche;
    bool           fermeture_a_rendu_vrai;
};

static void hook_d1(size_t taille, void* contexte)
{
    (void)taille;
    ContexteD1* c = (ContexteD1*)contexte;
    ++c->nb_writes_vues;
    if (c->deja_declenche || c->nb_writes_vues != c->write_declencheur) { return; }
    c->deja_declenche = true;

    if (c->reentrant) {
        /* ⚠️ TEMOIN — CE QUE FAIT UNE SECONDE TACHE. `airc_sup` (priorite 5)
         * appelle fermer_run() pendant que `airc_log` (priorite 8) est bloquee
         * dans le pilote SD. C'est exactement l'instant que journal.h decrit
         * comme interdit ; on le rend ici REPRODUCTIBLE. */
        c->fermeture_a_rendu_vrai = c->journal->fermer_run(9000000u, true);
    } else {
        /* DISCIPLINE REELLE : le superviseur DEPOSE une demande dans une file
         * FreeRTOS, et `airc_log` la vide en tete de boucle — donc apres la
         * tranche en cours (principal.cpp §17). */
        c->demande_posee = true;
    }
}

/* ===========================================================================
 *  §4 — contexte du defaut D7
 * ========================================================================= */
static uint64_t g_cout_tranche_us = 0u;

static void hook_d7(size_t taille, void* contexte)
{
    (void)taille;
    (void)contexte;
    chien_avancer(g_cout_tranche_us);
}

/* ========================================================================= */

int main(void)
{
    printf("=== banc du journal de bord — ce qui part sur la carte (lot J2) ===\n");

    capture_sd_reserver(12u * 1024u * 1024u);

    airc::ConfigTampon ct_petit;
    memset(&ct_petit, 0, sizeof ct_petit);
    ct_petit.taille_o            = 256u * 1024u;
    ct_petit.debit_nominal_o_s   = 32u * 1024u;
    ct_petit.pre_declenchement_s = 1u;
    verifier(g_tampon_petit.initialiser(ct_petit), "tampon de 256 Kio initialise");

    airc::ConfigTampon ct_grand;
    memset(&ct_grand, 0, sizeof ct_grand);
    ct_grand.taille_o            = airc::TAMPON_TAILLE_DEFAUT_O;   /* 4 Mio */
    ct_grand.debit_nominal_o_s   = airc::TAMPON_DEBIT_NOMINAL_DEFAUT_O_S;
    ct_grand.pre_declenchement_s = 10u;                            /* EF-203 */
    verifier(g_tampon_grand.initialiser(ct_grand),
             "tampon de 4 Mio initialise (dimensionnement de la carte)");

    /* -------------------------------------------------------------------
     *  §0.1 — FIDELITE DU FAUX, POUR CE QUE CE BANC EN FAIT DE NOUVEAU
     *  Le lot J1 a verifie que la fausse carte MENT comme SdFat apres un
     *  begin() rate. Ce banc-ci s'appuie en plus sur sa CAPTURE : on verifie
     *  donc qu'elle rend bien les octets qu'on lui donne, avant de conclure
     *  quoi que ce soit d'un fichier relu.
     * ------------------------------------------------------------------- */
    printf("\n§0.1 la capture de la fausse carte rend-elle les octets tels quels ?\n");
    {
        remettre_a_zero();
        SdFs carte;
        preparer_carte(carte);
        FsFile f = carte.open("/essai.bin", O_WRONLY | O_CREAT | O_TRUNC);
        verifier((bool)f, "un fichier s'ouvre sur une carte montee");
        const uint8_t motif[5] = {0xA5u, 0x5Au, 0x03u, 0x00u, 0xFFu};
        verifier_egal((long)f.write(motif, sizeof motif), 5, "write() rend 5");
        verifier_egal((long)g_capture_sd.taille, 5, "la capture a 5 octets");
        verifier(memcmp(g_capture_sd.octets, motif, 5) == 0,
                 "les octets captures sont EXACTEMENT ceux ecrits");
        f.close();
        verifier(!(bool)f, "un fichier ferme n'accepte plus rien");
        verifier_egal((long)f.write(motif, sizeof motif), 0,
                      "write() sur fichier ferme rend 0 (comme SdFat)");
    }

    /* ===================================================================
     *  §1 — EN-TETE DE RUN (EF-205) ET INCERTITUDE (EF-613)
     * =================================================================== */
    printf("\n§1 en-tete de run : ce que l'appelant donne ressort intact\n");
    {
        remettre_a_zero();
        g_tampon_petit.reinitialiser();
        SdFs carte;
        preparer_carte(carte);

        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::CONTINU);
        verifier(journal->initialiser(g_tampon_petit, g_sequenceur, g_compteurs,
                                      decl, cj, annonce_de_banc, nullptr),
                 "le journal demarre sur une carte montee");

        const AircEnteteRun entete = entete_de_banc();
        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        incert.masse_g_pmille              = 120u;   /* 12 % — EF-613 */
        incert.diametre_pneu_um_pmille     = 5u;
        incert.rapport_final_x1000_pmille  = 0u;

        verifier(journal->ouvrir_run(entete, incert, rtc_de_banc(true), 1000000u),
                 "ouvrir_run() accepte");
        verifier(journal->run_ouvert(), "le run est ouvert");

        relire(0);
        verifier(flux_propre(), "flux propre : ni CRC faux, ni resynchronisation");
        verifier(g_relu.nb_total >= 3u, "au moins trois trames en tete de fichier");
        verifier_egal((long)g_relu.journal[0].type, (long)AIRC_T_HDR,
                      "la PREMIERE trame du fichier est l'en-tete de run");
        verifier_egal((long)g_relu.journal[1].type, (long)AIRC_T_INCERT,
                      "l'incertitude suit IMMEDIATEMENT l'en-tete (EF-613)");
        verifier_egal((long)g_relu.journal[2].type, (long)AIRC_T_EVT,
                      "puis l'evenement de debut de run (EF-204)");

        const AircEnteteRun& lu = g_relu.journal[0].u.entete;
        verifier_egal((long)lu.version_format, (long)AIRC_FORMAT_VERSION,
                      "version_format est posee PAR LE JOURNAL, pas par l'appelant");
        verifier_egal((long)lu.mode_log, 1,
                      "mode_log vaut 1 (CONTINU) — pose par le journal, seul a le savoir");
        verifier(lu.horodatage_utc_us == entete.horodatage_utc_us,
                 "horodatage_utc_us de l'appelant, intact");
        verifier_egal((long)lu.horodatage_rtc_s, (long)entete.horodatage_rtc_s,
                      "horodatage_rtc_s intact");
        verifier_egal((long)lu.version_firmware, (long)entete.version_firmware,
                      "version_firmware intacte");
        verifier_egal((long)lu.crc_config, (long)entete.crc_config, "crc_config intact");
        verifier_egal((long)lu.crc_terrain, (long)entete.crc_terrain, "crc_terrain intact");
        verifier_egal((long)lu.profil_vehicule, 1, "profil_vehicule intact");
        verifier_egal((long)lu.mode_radio, 2, "mode_radio intact");
        verifier_egal((long)lu.cadence_accel_hz, 4000, "cadence_accel_hz intacte");
        verifier_egal((long)lu.cadence_gnss_hz, 10, "cadence_gnss_hz intacte");
        verifier_egal((long)lu.masse_g, 1234567, "masse_g intacte");
        verifier_egal((long)lu.diametre_pneu_um, 86000, "diametre_pneu_um intact");
        verifier_egal((long)lu.rapport_final_x1000, 5250, "rapport_final_x1000 intact");
        verifier_egal((long)lu.pression_depart_pa, 101325, "pression_depart_pa intacte");
        verifier_egal((long)lu.temperature_depart_cdeg, 2150, "temperature intacte");
        verifier_egal((long)lu.sources_presentes, 0x003F, "sources_presentes intact");

        const AircIncert& li = g_relu.journal[1].u.incert;
        verifier_egal((long)li.masse_g_pmille, 120, "incertitude de masse transmise");
        verifier_egal((long)li.diametre_pneu_um_pmille, 5, "incertitude de pneu transmise");
        verifier_egal((long)li.rapport_final_x1000_pmille, 0,
                      "⚠️ une incertitude NULLE est EMISE, pas omise : "
                      "absence de trame et incertitude nulle ne disent pas la meme chose");

        /* Le nom du run est fige des l'ouverture, meme avant toute ecriture. */
        verifier(strncmp(journal->chemin_run(), "/runs/20260806_143207", 21) == 0,
                 "le dossier de run porte l'horodatage RTC");

        (void)journal->fermer_run(2000000u, true);
        delete journal;
    }

    printf("\n§1b sans RTC valide : le nom du dossier le DIT, il n'invente pas de date\n");
    {
        remettre_a_zero();
        g_tampon_petit.reinitialiser();
        SdFs carte;
        preparer_carte(carte);
        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::RAFALE);
        (void)journal->initialiser(g_tampon_petit, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);
        /* L'initialisation releve l'espace libre : elle prend le bus UNE fois,
         * et c'est le seul acces legitime avant le run. On compte a partir
         * d'ici, sinon on prouverait l'inverse de ce qu'on croit. */
        const unsigned prises_apres_init = g_prises_bus;
        verifier_egal((long)prises_apres_init, 1,
                      "l'initialisation a pris le bus une seule fois (espace libre)");

        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        verifier(journal->ouvrir_run(entete_de_banc(), incert, rtc_de_banc(false), 5000000u),
                 "ouvrir_run() accepte sans RTC (mode degrade EXPLICITE)");
        verifier(strncmp(journal->chemin_run(), "/runs/SANSRTC_", 14) == 0,
                 "le dossier s'appelle SANSRTC_... : l'operateur voit le manque");

        /* ⚠️ EF-201 — en RAFALE, ZERO ecriture SD pendant le run. */
        verifier_egal((long)g_acces_support.nb_write, 0,
                      "⚠️ RAFALE : aucune ecriture sur la carte a l'ouverture du run");
        verifier_egal((long)g_acces_support.nb_open, 0, "RAFALE : aucun fichier ouvert");
        verifier_egal((long)(g_prises_bus - prises_apres_init), 0,
                      "⚠️ RAFALE : le bus partage avec la centrale n'est plus pris "
                      "une seule fois pendant le run");
        for (int k = 1; k <= 5; ++k) {
            (void)journal->servir(5000000u + (uint64_t)k * 1000000u);
        }
        verifier_egal((long)g_acces_support.nb_write, 0,
                      "⚠️ RAFALE : toujours aucune ecriture apres 5 s de service");

        const AircEnteteRun e2 = entete_de_banc();
        (void)journal->fermer_run(11000000u, true);
        relire(0);
        verifier_egal((long)g_relu.journal[0].u.entete.mode_log, 0,
                      "mode_log vaut 0 (RAFALE) : le journal ne recopie pas la valeur "
                      "de l'appelant (0xAA)");
        verifier_egal((long)e2.mode_log, 0xAA,
                      "temoin : l'appelant avait bien fourni 0xAA");
        delete journal;
    }

    /* ===================================================================
     *  §2 — ⚠️ LE PIED DE RUN — CDC EF-208
     * =================================================================== */
    printf("\n§2 le pied de run : la seule trame qui distingue une fin d'une coupure\n");
    {
        remettre_a_zero();
        g_tampon_petit.reinitialiser();
        SdFs carte;
        preparer_carte(carte);

        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::CONTINU);
        (void)journal->initialiser(g_tampon_petit, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);

        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        const uint64_t t0 = 1000000u;
        (void)journal->ouvrir_run(entete_de_banc(), incert, rtc_de_banc(true), t0);

        const uint32_t publiees = publier_donnees(g_tampon_petit, g_sequenceur, 150u * 1024u, 0u);
        verifier(publiees > 0u, "des trames d'acquisition sont publiees dans le tampon");
        for (int k = 1; k <= 3; ++k) {
            (void)journal->servir(t0 + (uint64_t)k * 1000000u);
        }

        /* --- NEGATIF : run EN COURS -> pas de pied. C'est ce qu'une coupure
         * d'alimentation laisserait derriere elle. --- */
        relire(0);
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_PIED], 0,
                      "⚠️ run en cours : le fichier ne porte AUCUN pied");
        verifier(g_relu.nb_par_type[AIRC_T_HDR] == 1u,
                 "mais il porte deja son en-tete : il est exploitable");
        verifier(g_relu.nb_par_type[AIRC_T_ACC] > 0u,
                 "et des donnees : une coupure ne perd pas tout");

        /* --- POSITIF : fermeture normale -> pied, DERNIER, UNIQUE --- */
        const uint64_t tf = t0 + 12345678u;
        verifier(journal->fermer_run(tf, true), "fermer_run(fin_normale=true) reussit");
        relire(0);
        verifier(flux_propre(), "le fichier ferme est un flux propre");
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_PIED], 1,
                      "⚠️ EXACTEMENT UN pied de run");
        verifier_egal((long)g_relu.type_derniere, (long)AIRC_T_PIED,
                      "⚠️ le pied est la DERNIERE trame du fichier (EF-208)");
        verifier_egal((long)g_relu.rang_dernier_pied, (long)g_relu.nb_total,
                      "aucune trame ne le suit");

        verifier_relecture_non_saturee();
        const AircTrame& pied = g_relu.journal[g_relu.nb_journal - 1u];
        verifier_egal((long)pied.type, (long)AIRC_T_PIED, "la derniere trame de journal est le pied");
        verifier_egal((long)pied.u.pied.fin_normale, 1, "fin_normale = 1");
        verifier_egal((long)pied.u.pied.duree_us, 12345678L,
                      "duree_us = instant de fermeture - t0 du run");
        verifier(pied.u.pied.nb_trames_ecrites > 0u, "nb_trames_ecrites non nul");
        verifier_egal((long)pied.u.pied.nb_trames_ecrites, (long)g_relu.nb_total,
                      "⚠️ le pied annonce EXACTEMENT le nombre de trames du fichier");

        /* L'evenement de fin de run precede le pied : le pied reste dernier. */
        const AircTrame& avant_pied = g_relu.journal[g_relu.nb_journal - 2u];
        verifier_egal((long)avant_pied.type, (long)AIRC_T_EVT,
                      "l'evenement FIN_RUN est ecrit AVANT le pied");
        verifier_egal((long)avant_pied.u.evenement.type, (long)AIRC_EVT_FIN_RUN,
                      "et c'est bien un FIN_RUN");

        /* --- NEGATIF : aucun pied FABRIQUE apres coup --- */
        const size_t taille_apres_fermeture = g_capture_sd.taille;
        const unsigned writes_apres_fermeture = g_acces_support.nb_write;
        verifier(!journal->fermer_run(tf + 1000000u, true),
                 "⚠️ une seconde fermeture est REFUSEE");
        verifier_egal((long)g_capture_sd.taille, (long)taille_apres_fermeture,
                      "⚠️ et elle n'ecrit pas un octet de plus");
        verifier_egal((long)g_acces_support.nb_write, (long)writes_apres_fermeture,
                      "aucune ecriture supplementaire");
        relire(0);
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_PIED], 1,
                      "⚠️ toujours UN SEUL pied : rien n'est fabrique apres coup");
        delete journal;
    }

    printf("\n§2b run INTERROMPU mais ferme : le pied le DIT (fin_normale = 0)\n");
    {
        remettre_a_zero();
        g_tampon_petit.reinitialiser();
        SdFs carte;
        preparer_carte(carte);
        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::CONTINU);
        (void)journal->initialiser(g_tampon_petit, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);
        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        (void)journal->ouvrir_run(entete_de_banc(), incert, rtc_de_banc(true), 1000000u);
        (void)journal->fermer_run(3000000u, false);
        relire(0);
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_PIED], 1, "un pied est ecrit");
        verifier_relecture_non_saturee();
        const AircTrame& pied = g_relu.journal[g_relu.nb_journal - 1u];
        verifier_egal((long)pied.u.pied.fin_normale, 0,
                      "⚠️ fin_normale = 0 : interrompu, mais ferme — trois etats "
                      "distincts (ferme normal / ferme interrompu / sans pied)");
        delete journal;
    }

    printf("\n§2c run laisse ouvert puis journal RE-INITIALISE : aucun pied fabrique\n");
    {
        /* ⚠️ Ce que fait `initialiser()` quand un fichier traine d'une vie
         * precedente : il le FERME (sync + close), et il n'ecrit rien dedans.
         * C'est la bonne conduite — un pied ecrit ici mentirait sur une fin de
         * run qui n'a jamais eu lieu. Le fichier reste sans pied, et c'est
         * exactement ce qui le rend reconnaissable comme interrompu. */
        remettre_a_zero();
        g_tampon_petit.reinitialiser();
        SdFs carte;
        preparer_carte(carte);
        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::CONTINU);
        (void)journal->initialiser(g_tampon_petit, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);
        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        (void)journal->ouvrir_run(entete_de_banc(), incert, rtc_de_banc(true), 1000000u);
        (void)publier_donnees(g_tampon_petit, g_sequenceur, 100u * 1024u, 0u);
        (void)journal->servir(2000000u);
        const size_t taille_avant = g_capture_sd.taille;
        verifier(taille_avant > 0u, "le run en cours a bien ecrit sur la carte");

        /* Re-initialisation : c'est ce que fait un redemarrage logiciel. */
        (void)journal->initialiser(g_tampon_petit, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);
        verifier_egal((long)g_capture_sd.taille, (long)taille_avant,
                      "⚠️ la re-initialisation n'ecrit RIEN dans le fichier "
                      "precedent");
        relire(0);
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_PIED], 0,
                      "⚠️ AUCUN pied fabrique apres coup : le run interrompu reste "
                      "reconnaissable comme tel (EF-208)");
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_HDR], 1,
                      "et il garde son en-tete : il reste exploitable");
        verifier(journal->etat() == airc::EtatJournal::PRET,
                 "le journal est de nouveau PRET pour un run suivant");
        delete journal;
    }

    /* ===================================================================
     *  §3 — ⚠️ D1 : FERMETURE DEMANDEE PENDANT UNE ECRITURE EN COURS
     * =================================================================== */
    printf("\n§3 D1 — une demande de fermeture au pire instant\n");

    uint32_t d1_trames_disciplinees = 0u;
    {
        /* --- POSITIF : la demande est DEPOSEE pendant l'ecriture, honoree
         * apres. C'est la discipline reelle du firmware (file FreeRTOS videe
         * en tete de la boucle de `airc_log`). --- */
        remettre_a_zero();
        g_tampon_petit.reinitialiser();
        SdFs carte;
        preparer_carte(carte);
        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::CONTINU);
        (void)journal->initialiser(g_tampon_petit, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);

        const uint64_t t0 = 1000000u;
        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        (void)journal->ouvrir_run(entete_de_banc(), incert, rtc_de_banc(true), t0);
        airc::StatsTampon st_ouverture;
        g_tampon_petit.lire_stats(st_ouverture);
        (void)publier_donnees(g_tampon_petit, g_sequenceur, 200u * 1024u, 0u);

        ContexteD1 ctx;
        memset(&ctx, 0, sizeof ctx);
        ctx.journal           = journal;
        ctx.write_declencheur = 30u;   /* au milieu d'un bloc, pas d'une trame */
        ctx.reentrant         = false;
        g_hook_ecriture = hook_d1;
        g_hook_contexte = &ctx;

        (void)journal->servir(t0 + 1000000u);
        verifier(ctx.demande_posee,
                 "la demande de fermeture est bien arrivee PENDANT une ecriture");
        verifier(journal->run_ouvert(),
                 "le run est encore ouvert quand servir() rend la main");

        /* La demande est servie ICI, en tete de boucle — jamais en reentrance. */
        g_hook_ecriture = nullptr;
        verifier(journal->fermer_run(t0 + 2000000u, true),
                 "la fermeture differee reussit");
        airc::StatsTampon st_fermeture;
        g_tampon_petit.lire_stats(st_fermeture);

        airc::StatsJournal stats;
        journal->lire_stats(stats);
        verifier_egal((long)stats.nb_echecs_ecriture, 0,
                      "⚠️ AUCUN echec d'ecriture : rien n'est perdu");
        verifier_egal((long)stats.nb_octets_perdus_ecriture, 0,
                      "⚠️ ZERO octet perdu");

        relire(0);
        d1_trames_disciplinees = g_relu.nb_total;
        verifier_relecture_non_saturee();
        verifier(flux_propre(), "⚠️ le fichier est un flux propre de bout en bout");
        verifier_egal((long)g_relu.nb_sequences_doublees, 0,
                      "⚠️ AUCUNE sequence en double : rien n'est ecrit deux fois");
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_PIED], 1,
                      "un seul pied de run");
        verifier_egal((long)g_relu.type_derniere, (long)AIRC_T_PIED,
                      "et il est la derniere trame");
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_HDR], 1, "un seul en-tete");
        verifier_egal((long)g_relu.nb_total,
                      (long)g_relu.journal[g_relu.nb_journal - 1u].u.pied.nb_trames_ecrites,
                      "le compte du pied colle au fichier relu");
        verifier(g_relu.nb_par_type[AIRC_T_ACC] > 0u, "les donnees sont bien la");
        verifier_egal((long)g_relu.analyseur.remplissage, 0,
                      "⚠️ le fichier se termine EXACTEMENT sur une frontiere de "
                      "trame : pas un octet orphelin");
        /* ⚠️ RIEN N'EST PERDU ENTRE LE TAMPON ET LE FICHIER : chaque trame que
         * le tampon a remise au journal se retrouve dans le fichier relu. */
        verifier_egal((long)(st_fermeture.nb_trames_consommees
                             - st_ouverture.nb_trames_consommees),
                      (long)g_relu.nb_par_type[AIRC_T_ACC],
                      "⚠️ autant de trames dans le fichier que le tampon en a "
                      "remises : ni perte, ni doublon");
        verifier_egal((long)(st_fermeture.nb_echantillons_perdus
                             - st_ouverture.nb_echantillons_perdus),
                      (long)g_relu.journal[g_relu.nb_journal - 1u].u.pied.nb_echantillons_perdus,
                      "et le pied publie EXACTEMENT ce que le tampon a ecarte");
        delete journal;
    }

    {
        /* --- TEMOIN : la meme demande servie EN REENTRANCE ---------------
         * ⚠️ CE N'EST PAS DU CODE MORT. C'est la preuve que ce banc VOIT le
         * defaut : sans lui, « le journal est mono tache » resterait une phrase
         * dans un commentaire. Ici, la seconde tache est simulee en appelant
         * fermer_run() depuis l'interieur d'une ecriture SD — c'est-a-dire au
         * seul instant ou la premiere tache est reellement bloquee. */
        remettre_a_zero();
        g_tampon_petit.reinitialiser();
        SdFs carte;
        preparer_carte(carte);
        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::CONTINU);
        (void)journal->initialiser(g_tampon_petit, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);

        const uint64_t t0 = 1000000u;
        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        (void)journal->ouvrir_run(entete_de_banc(), incert, rtc_de_banc(true), t0);
        (void)publier_donnees(g_tampon_petit, g_sequenceur, 200u * 1024u, 0u);

        ContexteD1 ctx;
        memset(&ctx, 0, sizeof ctx);
        ctx.journal           = journal;
        ctx.write_declencheur = 30u;
        ctx.reentrant         = true;
        g_hook_ecriture = hook_d1;
        g_hook_contexte = &ctx;

        (void)journal->servir(t0 + 1000000u);
        g_hook_ecriture = nullptr;

        airc::StatsJournal stats;
        journal->lire_stats(stats);
        verifier(ctx.deja_declenche, "la fermeture reentrante a bien eu lieu");
        verifier(ctx.fermeture_a_rendu_vrai,
                 "⚠️ TEMOIN : fermer_run() a rendu VRAI a son appelant — le "
                 "superviseur croit le run ferme proprement");
        verifier(stats.nb_echecs_ecriture >= 1u,
                 "⚠️ TEMOIN : et pourtant une ecriture echoue — le fichier a ete "
                 "ferme sous les pieds de l'ecriture en cours");
        verifier(stats.nb_octets_perdus_ecriture > 0u,
                 "⚠️ TEMOIN : des octets du bloc en cours sont PERDUS, et chiffres");

        /* Le journal a bel et bien ECRIT un pied : en-tete, incertitude, debut
         * de run, battement, fin de run, pied — au moins six trames de journal
         * sont parties sur la carte, et `ecrire_trame` les a toutes comptees. */
        verifier(stats.nb_trames_ecrites >= 6u,
                 "le journal a compte l'ecriture de son pied de run");

        relire(0);
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_PIED], 0,
                      "⚠️⚠️ TEMOIN — LE DEFAUT : le journal a ECRIT un pied, et le "
                      "decodeur n'en trouve AUCUN. Le fichier se termine au milieu "
                      "d'une trame d'acquisition, qui avale la fin de run.");
        verifier(g_relu.analyseur.remplissage > 0u,
                 "⚠️ TEMOIN : le fichier se termine sur une trame INCOMPLETE — le "
                 "decodeur attend encore des octets qui ne viendront jamais");
        verifier(g_relu.nb_total < d1_trames_disciplinees,
                 "⚠️ TEMOIN : le fichier porte bien moins de trames que la version "
                 "disciplinee du meme run");
        printf("      [mesure] discipline : %u trames, pied lisible, 0 octet perdu — "
               "reentrance : %u trames, %u octets perdus, pied ECRIT mais ILLISIBLE "
               "(%zu octets orphelins en fin de fichier)\n",
               d1_trames_disciplinees, g_relu.nb_total,
               stats.nb_octets_perdus_ecriture, g_relu.analyseur.remplissage);
        printf("      ⚠️ le PC conclura « coupure d'alimentation » sur un run que le "
               "firmware a declare ferme normalement.\n");
        delete journal;
    }

    /* ===================================================================
     *  §4 — ⚠️ D7 : LE CHIEN DE GARDE PENDANT UNE VIDANGE LONGUE
     *
     *  journal.h le pose noir sur blanc : « au-dela de 62 ms de moyenne [par
     *  bloc], le chien de garde de 8 s expire et panic = true redemarre la
     *  carte AU MILIEU DE LA FERMETURE ». On le met a l'epreuve avec le tampon
     *  REEL (4 Mio) et la taille de bloc REELLE (32,5 ko), soit ~128 blocs.
     * =================================================================== */
    printf("\n§4 D7 — vidange complete de 4 Mio, chien de garde de 8 s\n");

    /* Duree modelisee d'une ecriture de bloc, en microsecondes. 40 ms est la
     * borne haute citee par journal.h (« une ecriture SD bloque 5 a 40 ms ») ;
     * 65 ms depasse le seuil de 62,5 ms que journal.h calcule lui-meme. */
    const uint64_t COUT_BLOC_MESURE_US = 40000u;
    const uint64_t COUT_BLOC_CRITIQUE_US = 65000u;
    const uint32_t TRANCHES_PAR_BLOC =
        airc::JOURNAL_TAILLE_BLOC_DEFAUT_O / airc::JOURNAL_SD_TRANCHE_O;

    uint32_t d7_blocs = 0u;
    {
        /* --- POSITIF : avec le rappel de progression --- */
        remettre_a_zero();
        g_tampon_grand.reinitialiser();
        SdFs carte;
        preparer_carte(carte);
        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::RAFALE);
        (void)journal->initialiser(g_tampon_grand, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);
        journal->definir_rappel_progression(progression_de_banc, nullptr);

        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        (void)journal->ouvrir_run(entete_de_banc(), incert, rtc_de_banc(true), 1000000u);
        (void)publier_donnees(g_tampon_grand, g_sequenceur,
                              airc::TAMPON_TAILLE_DEFAUT_O, 0u);

        g_cout_tranche_us = COUT_BLOC_CRITIQUE_US / TRANCHES_PAR_BLOC;
        g_hook_ecriture = hook_d7;
        chien_armer(8000000u);
        verifier(journal->fermer_run(2000000u, true), "la fermeture reussit");
        g_hook_ecriture = nullptr;

        airc::StatsJournal stats;
        journal->lire_stats(stats);
        d7_blocs = stats.nb_blocs_ecrits;
        verifier(d7_blocs >= 100u,
                 "la vidange a bien enchaine plus de 100 blocs (cas reel)");
        verifier_egal((long)g_chien.nb_expirations, 0,
                      "⚠️ AVEC le rappel de progression : le chien de garde "
                      "n'expire JAMAIS");
        verifier(g_chien.attente_max_us < 8000000u,
                 "l'attente maximale reste sous le plafond de 8 s");
        verifier(g_chien.attente_max_us <= COUT_BLOC_CRITIQUE_US * 2u,
                 "⚠️ et elle ne depasse pas la duree de DEUX blocs : on respire "
                 "a chaque bloc, pas a la fin");
        verifier(g_chien.nb_rearmements >= d7_blocs,
                 "au moins un rearmement par bloc ecrit");
        printf("      [mesure] %u blocs, %u rearmements, attente max %llu us "
               "(plafond 8 000 000 us)\n",
               d7_blocs, g_chien.nb_rearmements,
               (unsigned long long)g_chien.attente_max_us);
        delete journal;
    }

    {
        /* --- TEMOIN : le MEME run, sans rappel de progression -------------
         * `definir_rappel_progression` n'est pas appele : c'est le comportement
         * historique du module, celui d'avant ENF-104. Le chien de garde n'est
         * alors rearme que par la boucle de la tache appelante, ou elle ne
         * revient qu'apres la fermeture complete. */
        remettre_a_zero();
        g_tampon_grand.reinitialiser();
        SdFs carte;
        preparer_carte(carte);
        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::RAFALE);
        (void)journal->initialiser(g_tampon_grand, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);
        /* PAS de definir_rappel_progression : c'est tout le propos. */

        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        (void)journal->ouvrir_run(entete_de_banc(), incert, rtc_de_banc(true), 1000000u);
        (void)publier_donnees(g_tampon_grand, g_sequenceur,
                              airc::TAMPON_TAILLE_DEFAUT_O, 0u);

        g_cout_tranche_us = COUT_BLOC_CRITIQUE_US / TRANCHES_PAR_BLOC;
        g_hook_ecriture = hook_d7;
        chien_armer(8000000u);
        (void)journal->fermer_run(2000000u, true);
        g_hook_ecriture = nullptr;

        verifier_egal((long)g_chien.nb_rearmements, 0,
                      "aucun rearmement : le journal ne signale rien");
        verifier(g_chien.nb_expirations > 0u,
                 "⚠️ TEMOIN : SANS le rappel, a 65 ms par bloc, le chien de garde "
                 "EXPIRE — il coupe precisement l'operation qui sauve la fin du run");
        printf("      [mesure] sans rappel : attente max %llu us -> depassement du "
               "plafond de 8 s\n", (unsigned long long)g_chien.attente_max_us);
        delete journal;
    }

    {
        /* --- MARGE REELLE a la duree de bloc MESUREE (40 ms) --------------
         * ⚠️ Honnetete du banc : a 40 ms par bloc, le chien N'expire PAS meme
         * sans rappel. Ce n'est pas une raison de retirer le rappel — c'est une
         * marge, et la voici chiffree. */
        remettre_a_zero();
        g_tampon_grand.reinitialiser();
        SdFs carte;
        preparer_carte(carte);
        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::RAFALE);
        (void)journal->initialiser(g_tampon_grand, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);
        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        (void)journal->ouvrir_run(entete_de_banc(), incert, rtc_de_banc(true), 1000000u);
        (void)publier_donnees(g_tampon_grand, g_sequenceur,
                              airc::TAMPON_TAILLE_DEFAUT_O, 0u);

        g_cout_tranche_us = COUT_BLOC_MESURE_US / TRANCHES_PAR_BLOC;
        g_hook_ecriture = hook_d7;
        chien_armer(8000000u);
        (void)journal->fermer_run(2000000u, true);
        g_hook_ecriture = nullptr;

        verifier(g_chien.attente_max_us > 4000000u,
                 "⚠️ a 40 ms par bloc et sans rappel, la fermeture bloque plus de "
                 "4 s d'affilee : la marge au plafond de 8 s est inferieure a 2");
        printf("      [mesure] a 40 ms/bloc sans rappel : attente max %llu us, "
               "marge = %.2fx\n", (unsigned long long)g_chien.attente_max_us,
               8000000.0 / (double)g_chien.attente_max_us);
        delete journal;
    }

    /* ===================================================================
     *  §5 — ENF-308 : VIDANGE D'URGENCE SUR BAISSE DE TENSION (+ EF-409)
     * =================================================================== */
    printf("\n§5 ENF-308 — vidange d'urgence sur baisse de tension\n");
    {
        /* --- NEGATIF : une seule mesure basse ne declenche rien (EF-409) --- */
        remettre_a_zero();
        g_tampon_petit.reinitialiser();
        SdFs carte;
        preparer_carte(carte);
        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::RAFALE);
        (void)journal->initialiser(g_tampon_petit, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);
        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        const uint64_t t0 = 1000000u;
        (void)journal->ouvrir_run(entete_de_banc(), incert, rtc_de_banc(true), t0);
        (void)publier_donnees(g_tampon_petit, g_sequenceur, 100u * 1024u, 0u);

        verifier(!journal->surveiller_tension(t0 + 1000000u, 3200u),
                 "1 mesure basse : pas de vidange");
        verifier(!journal->surveiller_tension(t0 + 2000000u, 3100u),
                 "2 mesures basses : toujours pas (EF-409 en exige 3)");
        verifier_egal((long)g_acces_support.nb_write, 0,
                      "⚠️ et rien n'a ete ecrit : une vidange declenchee a tort "
                      "coupe le run");

        /* ⚠️ CE QUE FAIT REELLEMENT LE CODE, ET IL FAUT LE DIRE : le compteur de
         * confirmations ne retombe pas a zero d'un coup, il REDESCEND d'un cran
         * a chaque mesure haute (hysteresis). Une tension qui oscille autour du
         * seuil ne remet donc pas la detection a neuf a chaque alternance — mais
         * elle ne l'accumule pas non plus. Six alternances le montrent. */
        for (int k = 0; k < 3; ++k) {
            verifier(!journal->surveiller_tension(t0 + 3000000u + (uint64_t)k * 2000000u, 3900u),
                     "la tension remonte : pas de vidange");
            verifier(!journal->surveiller_tension(t0 + 4000000u + (uint64_t)k * 2000000u, 3100u),
                     "elle rebaisse : toujours pas — une oscillation n'est pas une "
                     "batterie qui lache");
        }
        verifier(journal->run_ouvert(), "le run tourne toujours");
        verifier_egal((long)g_acces_support.nb_write, 0, "toujours zero ecriture");

        /* --- POSITIF : trois mesures basses CONSECUTIVES ---
         * Quatre mesures hautes d'abord : le compteur redescend d'un cran par
         * mesure et se plancherait a zero. On repart donc d'un etat connu. */
        for (int k = 0; k < 4; ++k) {
            verifier(!journal->surveiller_tension(t0 + 9000000u + (uint64_t)k * 200000u, 3900u),
                     "tension nominale : rien ne part");
        }
        verifier(!journal->surveiller_tension(t0 + 10000000u, 3050u),
                 "1re basse consecutive");
        verifier(!journal->surveiller_tension(t0 + 11000000u, 3000u),
                 "2e basse consecutive");
        const uint64_t t_vidange = t0 + 12000000u;
        verifier(journal->surveiller_tension(t_vidange, 2950u),
                 "⚠️ 3e basse consecutive : LA VIDANGE D'URGENCE PART");

        airc::StatsJournal stats;
        journal->lire_stats(stats);
        verifier_egal((long)stats.nb_vidanges_urgence, 1, "une vidange comptee");
        verifier(g_acces_support.nb_write > 0u, "cette fois, la carte a ete ecrite");
        verifier(!journal->run_ouvert(), "le run est ferme");

        relire(0);
        verifier(flux_propre(), "le fichier de la vidange d'urgence est propre");
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_HDR], 1,
                      "⚠️ le fichier NAIT a la vidange (RAFALE) et porte son en-tete");
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_PIED], 1,
                      "⚠️ ET SON PIED : une vidange d'urgence n'est pas une coupure");
        verifier_egal((long)g_relu.type_derniere, (long)AIRC_T_PIED, "le pied est dernier");
        verifier_relecture_non_saturee();
        verifier_egal((long)g_relu.journal[g_relu.nb_journal - 1u].u.pied.fin_normale, 1,
                      "fin_normale = 1 : la fermeture a ete maitrisee, la CAUSE est "
                      "dans l'evenement");
        verifier(g_relu.nb_par_type[AIRC_T_ACC] > 0u,
                 "⚠️ et les donnees du run ont bien ete sauvees");

        /* L'evenement de sous-tension porte les valeurs qui l'ont declenche
         * (EF-410) : sans elles on ne peut pas rejuger la decision apres coup. */
        bool evt_tension_trouve = false;
        for (uint32_t i = 0; i < g_relu.nb_journal; ++i) {
            const AircTrame& t = g_relu.journal[i];
            if (t.type == (uint8_t)AIRC_T_EVT &&
                t.u.evenement.type == (uint8_t)AIRC_EVT_DEFAUT_SYS &&
                t.u.evenement.valeur_a == 2950) {
                evt_tension_trouve = true;
                verifier_egal((long)t.u.evenement.seuil, 3300,
                              "l'evenement porte le SEUIL qui a servi (EF-410)");
                verifier_egal((long)t.u.evenement.gravite, 3,
                              "gravite WARNING");
            }
        }
        verifier(evt_tension_trouve,
                 "⚠️ l'evenement de sous-tension est DANS le fichier, avec la "
                 "tension mesuree");

        /* --- NEGATIF : pas de seconde vidange --- */
        const size_t taille_apres = g_capture_sd.taille;
        verifier(!journal->surveiller_tension(t_vidange + 1000000u, 2900u),
                 "une seconde surveillance ne redeclenche rien");
        verifier(!journal->vidange_urgence(t_vidange + 2000000u, 2900u),
                 "vidange_urgence() hors run est refusee");
        verifier_egal((long)g_capture_sd.taille, (long)taille_apres,
                      "aucun octet de plus");
        relire(0);
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_PIED], 1,
                      "⚠️ toujours un seul pied");
        delete journal;
    }

    /* ===================================================================
     *  §6 — DECOUPAGE EN TRANCHES DE 512 o ET VERROU DU BUS PARTAGE
     * =================================================================== */
    printf("\n§6 tranches de 512 o : le bus est PRIS ET RENDU a chaque tranche\n");
    {
        verifier_egal((long)airc::JOURNAL_SD_TRANCHE_O, 512,
                      "la tranche vaut 512 o — un secteur SD");
        verifier_egal((long)airc::JOURNAL_TAILLE_BLOC_DEFAUT_O, 33280,
                      "le bloc vaut 32,5 ko (EF-202 : >= 32 ko apres decoupe)");

        remettre_a_zero();
        g_tampon_petit.reinitialiser();
        SdFs carte;
        preparer_carte(carte);
        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::CONTINU);
        (void)journal->initialiser(g_tampon_petit, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);
        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        const uint64_t t0 = 1000000u;
        (void)journal->ouvrir_run(entete_de_banc(), incert, rtc_de_banc(true), t0);
        (void)publier_donnees(g_tampon_petit, g_sequenceur, 200u * 1024u, 0u);

        const unsigned prises_avant = g_prises_bus;
        const unsigned writes_avant = g_acces_support.nb_write;
        (void)journal->servir(t0 + 1000000u);   /* ecrit jusqu'a 4 blocs */
        airc::StatsJournal stats;
        journal->lire_stats(stats);
        const unsigned writes_bloc = g_acces_support.nb_write - writes_avant;
        const unsigned prises_bloc = g_prises_bus - prises_avant;

        verifier(stats.nb_blocs_ecrits > 0u, "des blocs ont ete ecrits");
        verifier_egal((long)g_capture_sd.taille_write_max, 512,
                      "⚠️ AUCUNE transaction ne depasse 512 o — jamais 32,5 ko d'un coup");
        verifier_egal((long)g_octets_max_par_prise, 512,
                      "⚠️ AU PLUS 512 o partent pendant UNE MEME detention du bus "
                      "partage avec la centrale inertielle");
        verifier_egal((long)g_profondeur_bus_max, 1,
                      "le verrou n'est jamais imbrique");
        verifier_egal((long)g_prises_bus, (long)g_rendus_bus,
                      "⚠️ autant de prises que de rendus : aucun verrou n'est oublie "
                      "sur un chemin d'erreur (RAII)");
        verifier(prises_bloc >= writes_bloc,
                 "⚠️ au moins une prise de bus PAR TRANCHE — le verrou n'est pas "
                 "retenu pour tout le fichier");
        verifier(writes_bloc >= 4u * TRANCHES_PAR_BLOC,
                 "quatre blocs = au moins 4 x 65 transactions de 512 o");
        printf("      [mesure] %u transactions, %u prises de bus, max %zu o par "
               "detention (temoin : un bloc entier ferait 33 280 o)\n",
               writes_bloc, prises_bloc, g_octets_max_par_prise);

        verifier(g_capture_sd.nb_sync >= 1u,
                 "un fsync par battement : une coupure ne coute qu'une seconde");

        /* --- NEGATIF : une ecriture PARTIELLE est comptee et arrete la boucle
         * de tranches, au lieu d'etre absorbee en silence. --- */
        const unsigned writes_avant_panne = g_acces_support.nb_write;
        g_octets_acceptes_restants = 300u;   /* le support n'accepte plus que 300 o */
        (void)journal->servir(t0 + 2000000u);
        g_octets_acceptes_restants = (size_t)-1;

        airc::StatsJournal stats2;
        journal->lire_stats(stats2);
        verifier(stats2.nb_echecs_ecriture >= 1u,
                 "⚠️ l'ecriture partielle est COMPTEE (nb_echecs_ecriture)");
        verifier(stats2.nb_octets_perdus_ecriture > 0u,
                 "⚠️ et les octets perdus sont CHIFFRES, pas absorbes");
        verifier_egal((long)(int)journal->defaut(),
                      (long)(int)airc::DefautJournal::ECRITURE_ECHOUEE,
                      "defaut() vaut ECRITURE_ECHOUEE (8)");
        verifier_egal((long)g_dernier_code_annonce, 8,
                      "et l'operateur le voit : l'annonce porte le code 8");
        verifier(g_acces_support.nb_write - writes_avant_panne < TRANCHES_PAR_BLOC + 2u,
                 "⚠️ la boucle de tranches S'ARRETE a la premiere tranche courte : "
                 "elle n'ecrit pas le bloc entier par-dessus");
        delete journal;
    }

    /* ===================================================================
     *  §7 — BATTEMENTS A COMPTEURS CUMULES (EF-207) ET LOG TRONQUE
     * =================================================================== */
    printf("\n§7 battements a 1 Hz : ce qu'un log TRONQUE donne encore\n");
    {
        remettre_a_zero();
        g_tampon_petit.reinitialiser();
        g_compteurs.reinitialiser();
        SdFs carte;
        preparer_carte(carte);
        airc::Journal* journal = new airc::Journal();
        airc::CarteJournal decl;
        decl.systeme_de_fichiers = &carte;
        decl.montage             = airc::MontageCarte::MONTEE;
        const airc::ConfigJournal cj = config_de_banc(&g_bus, airc::ModeJournal::CONTINU);
        (void)journal->initialiser(g_tampon_petit, g_sequenceur, g_compteurs,
                                   decl, cj, annonce_de_banc, nullptr);

        journal->mettre_a_jour_supervision(AIRC_Q_FIX_DEGRADE, 4u, 37u);

        AircIncert incert;
        memset(&incert, 0, sizeof incert);
        const AircEnteteRun entete = entete_de_banc();
        const uint64_t t0 = 1000000u;
        (void)journal->ouvrir_run(entete, incert, rtc_de_banc(true), t0);

        for (int k = 1; k <= 5; ++k) {
            g_compteurs.enregistrer((uint8_t)AIRC_SRC_ACCEL, 4000u);
            g_compteurs.enregistrer((uint8_t)AIRC_SRC_GYRO, 1000u);
            g_compteurs.enregistrer((uint8_t)AIRC_SRC_GNSS, 10u);
            (void)publier_donnees(g_tampon_petit, g_sequenceur, 40u * 1024u, 0u);
            (void)journal->servir(t0 + (uint64_t)k * 1000000u);
        }

        airc::StatsJournal stats;
        journal->lire_stats(stats);
        verifier_egal((long)stats.nb_battements_produits, 5,
                      "5 battements pour 5 s de run — EF-207 : au moins 1 Hz");

        /* --- NEGATIF : pas de battement avant l'echeance --- */
        (void)journal->servir(t0 + 5500000u);
        journal->lire_stats(stats);
        verifier_egal((long)stats.nb_battements_produits, 5,
                      "⚠️ a t+5,5 s : toujours 5 battements — la cadence n'est pas "
                      "une salve");

        relire(0);
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_BATTEMENT], 5,
                      "5 battements dans le fichier");

        uint32_t rang = 0u;
        for (uint32_t i = 0; i < g_relu.nb_journal; ++i) {
            if (g_relu.journal[i].type != (uint8_t)AIRC_T_BATTEMENT) { continue; }
            ++rang;
            const AircBattement& b = g_relu.journal[i].u.battement;
            verifier_egal((long)b.compteur_accel, (long)(4000u * rang),
                          "compteur_accel CUMULE depuis le demarrage");
            verifier_egal((long)b.compteur_gyro, (long)(1000u * rang),
                          "compteur_gyro cumule");
            verifier_egal((long)b.compteur_gnss, (long)(10u * rang),
                          "compteur_gnss cumule");
            verifier(b.horodatage_us ==
                         entete.horodatage_utc_us + t0 + (uint64_t)rang * 1000000u,
                     "⚠️ horodatage ABSOLU = ancrage UTC de l'en-tete + horloge "
                     "monotone (ENF-106)");
            verifier_egal((long)b.drapeaux_qualite, (long)AIRC_Q_FIX_DEGRADE,
                          "les drapeaux de qualite poussés par le superviseur");
            verifier_egal((long)b.etat_systeme, 4, "etat systeme pousse");
            verifier_egal((long)b.charge_cpu_pct, 37, "charge CPU poussee");
        }
        verifier_egal((long)rang, 5, "les cinq battements ont ete examines");

        /* --- ⚠️ LE LOG TRONQUE : c'est LA mission d'EF-207 ---------------
         * On coupe le fichier a 60 % — exactement ce que laisse une coupure
         * d'alimentation — et on verifie ce qu'un lecteur en tire encore. */
        const size_t taille_complete = g_capture_sd.taille;
        relire(taille_complete * 6u / 10u);
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_PIED], 0,
                      "⚠️ log tronque : AUCUN pied — le PC lira « coupure », et il "
                      "aura raison");
        verifier_egal((long)g_relu.nb_par_type[AIRC_T_HDR], 1,
                      "⚠️ mais l'en-tete est la : le run reste identifiable");
        verifier(g_relu.nb_par_type[AIRC_T_BATTEMENT] >= 1u,
                 "⚠️ et au moins un battement : les compteurs cumules survivent");
        uint32_t dernier_accel = 0u;
        for (uint32_t i = 0; i < g_relu.nb_journal; ++i) {
            if (g_relu.journal[i].type == (uint8_t)AIRC_T_BATTEMENT) {
                dernier_accel = g_relu.journal[i].u.battement.compteur_accel;
            }
        }
        verifier(dernier_accel > 0u && (dernier_accel % 4000u) == 0u,
                 "⚠️ le dernier battement lisible CHIFFRE ce qui a ete acquis "
                 "jusque-la — un manque devient calculable, pas suppose");
        printf("      [mesure] tronque a 60%% : %u trames, dernier cumul accel = %u\n",
               g_relu.nb_total, dernier_accel);

        (void)journal->fermer_run(t0 + 6000000u, true);
        delete journal;
    }

    printf("\n=== %u verifications, %u echecs ===\n", g_verifs, g_echecs);
    return (g_echecs == 0) ? 0 : 1;
}
