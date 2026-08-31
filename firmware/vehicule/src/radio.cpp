/* ===========================================================================
 *  AI_RC — liaison radio 915 MHz : implementation
 *
 *  Voir radio.h pour le contrat, les exigences servies et les limites connues.
 *
 *  DISCIPLINE DE CE FICHIER (stack.md §4) :
 *    - aucune allocation dynamique, nulle part                     (ENF-101)
 *    - aucun conteneur STL qui alloue : tableaux de taille fixe
 *    - aucun printf : le formatage alloue et prend un temps variable. La
 *      sortie de diagnostic de ce module est la structure DiagnosticRadio,
 *      qui est publiee dans la trame d'etat et sur l'OLED.
 *    - le temps est en uint64_t microsecondes, jamais en flottant  (ENF-106)
 *    - les seuls flottants du fichier sont les arguments d'API imposes par
 *      RadioLib (frequence en MHz, bande en kHz, tension du TCXO). Ils ne
 *      touchent ni au temps, ni a une grandeur mesuree.
 *  ========================================================================= */

#include "radio.h"

#include <string.h>

/* Attribut d'interruption. Sur ESP32 la routine doit resider en RAM interne :
 * si elle est en flash et qu'une operation flash est en cours, l'acces fait
 * planter la puce. */
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#  define AIRC_ISR_ATTR IRAM_ATTR
#else
#  define AIRC_ISR_ATTR
#endif

/* Code d'erreur propre a ce module. Volontairement hors de la plage utilisee
 * par RadioLib (0 a -740 environ) pour qu'il ne puisse pas etre confondu avec
 * un code de la bibliotheque quand il apparait dans un log. */
static const int16_t RADIO_ERR_INSTANCE_MULTIPLE = -32000;

/* ===========================================================================
 *  Invariants figes a la compilation
 * ========================================================================= */

static_assert(RADIO_CHARGE_MAX == 247u,
              "charge radio = 255 - 6 (entete) - 2 (CRC)");
static_assert(RADIO_PAQUET_MAX <= 255u,
              "le SX1262 ne transporte pas plus de 255 octets par paquet");
static_assert((RADIO_FILE_EVT_PROFONDEUR & (RADIO_FILE_EVT_PROFONDEUR - 1u)) == 0u,
              "la file d'evenements sans verrou utilise un masque : profondeur "
              "puissance de deux obligatoire");
static_assert(RADIO_CHARGE_EVT_MAX >= 20u,
              "une charge AircEvenement serialisee fait 20 octets");
static_assert(RADIO_CMD_CHARGE_TAILLE == 4u,
              "destinataire + commande + argument + reserve");
static_assert(RADIO_FENETRE_OCCUPATION_US % RADIO_NB_TRANCHES == 0u,
              "les tranches doivent decouper la fenetre exactement");

#ifndef AIRC_RADIO_SANS_MATERIEL
/* ===========================================================================
 *  Interruption DIO1 — unique par carte
 *
 *  RadioLib prend un pointeur de fonction SANS contexte : il ne peut donc pas
 *  exister deux instances actives sur une meme carte. La contrainte est
 *  imposee explicitement (voir `initialiser`) plutot que subie : deux
 *  instances partageraient ce drapeau et chacune verrait les interruptions de
 *  l'autre — un mode de defaillance silencieux, donc inacceptable.
 * ========================================================================= */
static volatile bool  radio_drapeau_dio1   = false;
static const void    *radio_proprietaire_isr = NULL;

static void AIRC_ISR_ATTR radio_sur_dio1(void)
{
    radio_drapeau_dio1 = true;
}

/* Verrou de bus, en RAII (stack.md §4 : « un verrou pris est TOUJOURS
 * relache, meme sur un chemin d'erreur oublie »). Les deux pointeurs peuvent
 * etre nuls : cela signifie « bus dedie », et c'est un choix d'integration. */
namespace {
class VerrouBus {
public:
    explicit VerrouBus(const ParametresMaterielRadio &m) : m_(m)
    {
        if (m_.prendre_bus != NULL) { m_.prendre_bus(); }
    }
    ~VerrouBus()
    {
        if (m_.rendre_bus != NULL) { m_.rendre_bus(); }
    }
    VerrouBus(const VerrouBus &) = delete;
    VerrouBus &operator=(const VerrouBus &) = delete;
private:
    const ParametresMaterielRadio &m_;
};
} /* namespace */

/* ===========================================================================
 *  Valeurs par defaut
 * ========================================================================= */

BrochageRadio radio_brochage_defaut_vehicule(void)
{
    /* LilyGO T-Beam Supreme (ESP32-S3). ⚠️ Non verifie carte en main —
     * cf. l'avertissement de radio.h §4. */
    BrochageRadio b;
    b.nss    = 10;
    b.dio1   = 1;
    b.reinit = 5;
    b.occupe = 4;
    b.sck    = 12;
    b.miso   = 13;
    b.mosi   = 11;
    return b;
}

BrochageRadio radio_brochage_defaut_sol(void)
{
    /* LilyGO T3-S3 V1.X (ESP32-S3). ⚠️ Non verifie carte en main. */
    BrochageRadio b;
    b.nss    = 7;
    b.dio1   = 33;
    b.reinit = 8;
    b.occupe = 34;
    b.sck    = 5;
    b.miso   = 3;
    b.mosi   = 6;
    return b;
}

ParametresMaterielRadio radio_materiel_defaut(void)
{
    ParametresMaterielRadio m;
    /* TCXO commande par DIO3. 1,8 V est la valeur des modules LoRa LilyGO.
     * ⚠️ Une valeur fausse ne degrade pas la liaison, elle fait echouer
     * `begin()` avec RADIOLIB_ERR_SPI_CMD_TIMEOUT : la defaillance est franche
     * et immediate, jamais silencieuse. */
    m.tension_tcxo_v = 1.8f;

    /* DC-DC plutot que LDO : moitie moins de consommation a l'emission, et la
     * carte porte l'inductance necessaire. */
    m.regulateur_ldo = false;

    /* Protection de l'ampli de puissance.
     * ⚠️ CALCUL : a +22 dBm le SX1262 consomme ~118 mA sur son PA. Une limite
     * a 60 mA — valeur souvent laissee par defaut dans les exemples —
     * ECRETERAIT l'emission : la puce emettrait a puissance reduite sans rien
     * signaler, et le bilan de liaison serait faux de plusieurs decibels sans
     * qu'aucun compteur ne bouge. 140 mA est le maximum du SX1262 et laisse la
     * marge necessaire au +22 dBm exige par EF-302b et EF-302c. */
    m.limite_courant_ma = 140.0f;

    /* Les modules LilyGO commandent leur commutateur d'antenne par DIO2. */
    m.dio2_commande_antenne = true;

    m.mot_synchro = RADIOLIB_SX126X_SYNC_WORD_PRIVATE;
    m.spi         = &SPI;
    m.demarrer_bus = true;
    m.prendre_bus = NULL;
    m.rendre_bus  = NULL;
    return m;
}
#endif /* AIRC_RADIO_SANS_MATERIEL */

TableProfilsLoRa radio_profils_lora_defaut(uint32_t frequence_hz)
{
    TableProfilsLoRa t;

    /* --- CLASSIQUE — CDC EF-302a, materiel.md §4.3 -------------------------
     * SF7 / BW500, CR 4/5. Cible <= 500 m. 12 864 us de temps d'antenne pour
     * une trame d'etat de 18 octets. */
    t.profil[RADIO_MODE_CLASSIQUE].frequence_hz           = frequence_hz;
    t.profil[RADIO_MODE_CLASSIQUE].largeur_bande_hz       = 500000u;
    t.profil[RADIO_MODE_CLASSIQUE].facteur_etalement      = 7u;
    t.profil[RADIO_MODE_CLASSIQUE].codage_denominateur    = 5u;
    t.profil[RADIO_MODE_CLASSIQUE].preambule_symboles     = 8u;
    t.profil[RADIO_MODE_CLASSIQUE].entete_explicite       = true;
    t.profil[RADIO_MODE_CLASSIQUE].crc_materiel           = true;
    t.profil[RADIO_MODE_CLASSIQUE].optimisation_bas_debit = false;

    /* --- MAX — CDC EF-302b -------------------------------------------------
     * SF8 / BW500 : +3 dB de sensibilite, temps d'antenne double. */
    t.profil[RADIO_MODE_MAX].frequence_hz           = frequence_hz;
    t.profil[RADIO_MODE_MAX].largeur_bande_hz       = 500000u;
    t.profil[RADIO_MODE_MAX].facteur_etalement      = 8u;
    t.profil[RADIO_MODE_MAX].codage_denominateur    = 5u;
    t.profil[RADIO_MODE_MAX].preambule_symboles     = 8u;
    t.profil[RADIO_MODE_MAX].entete_explicite       = true;
    t.profil[RADIO_MODE_MAX].crc_materiel           = true;
    t.profil[RADIO_MODE_MAX].optimisation_bas_debit = false;

    /* --- BALISE — CDC EF-302c ---------------------------------------------
     * SF9 / BW125 : -129 dBm de sensibilite, plusieurs kilometres, traverse
     * les obstacles. Temps de symbole 4096 us : LDRO non requis (il ne l'est
     * qu'au-dela de 16 ms de symbole). */
    t.profil[RADIO_MODE_BALISE].frequence_hz           = frequence_hz;
    t.profil[RADIO_MODE_BALISE].largeur_bande_hz       = 125000u;
    t.profil[RADIO_MODE_BALISE].facteur_etalement      = 9u;
    t.profil[RADIO_MODE_BALISE].codage_denominateur    = 5u;
    t.profil[RADIO_MODE_BALISE].preambule_symboles     = 8u;
    t.profil[RADIO_MODE_BALISE].entete_explicite       = true;
    t.profil[RADIO_MODE_BALISE].crc_materiel           = true;
    t.profil[RADIO_MODE_BALISE].optimisation_bas_debit = false;

    return t;
}

TableCadences radio_cadences_defaut(void)
{
    TableCadences t;

    /* ⚠️ TAILLES DE PAQUET REELLES — defaut D2. Tous les chiffres ci-dessous
     * sont ceux de `radio_lora_temps_antenne_us` (calcules, pas estimes) pour
     * les paquets REELLEMENT emis :
     *   CHAUD = 6 (en-tete) + AIRC_CHAUD_TAILLE (16) + 2 (CRC) = 24 o
     *   FROID = 6           + AIRC_FROID_TAILLE (25) + 2       = 33 o
     * Ils portaient auparavant les charges du journal (`AircGnss`, 42 o, et
     * `AircSys`, 16 o), soit un paquet CHAUD de 50 o : la demande montait a
     * 68,7 % en CLASSIQUE, le gestionnaire refusait, et la cadence tombait a
     * 17,3 Hz. Les commentaires, eux, parlaient d'une trame de 18 o qui
     * n'existait nulle part — c'est ce desaccord qui a rendu le defaut
     * invisible. Ces tailles sont desormais FIGEES par une assertion de
     * compilation dans airc_trames.h.
     *
     * ⚠️ `AIRC_CHAUD_TAILLE` et `AIRC_FROID_TAILLE` sont les seules tailles
     * possibles : le fournisseur de charge du vehicule serialise ces deux
     * structures et rien d'autre. Le calcul de demande ci-dessous s'appuie
     * dessus, et `verifier_demande_periodique()` compare a ce que le canal
     * accepte au demarrage de chaque mode. */

    /* --- CLASSIQUE : etat >= 25 Hz, trame lente >= 5 Hz (EF-302a) ----------
     * 1 000 000 / 25 = 40 000 us ; 1 000 000 / 5 = 200 000 us.
     *   CHAUD 24 o -> 15 424 us x 25 Hz = 385 600 us/s = 38,56 %
     *   FROID 33 o -> 17 984 us x  5 Hz =  89 920 us/s =  8,99 %
     *   TOTAL                                          = 47,55 %
     * Plafond 500 : la demande + une trame CHAUD (49,0 %) reste dessous, donc
     * aucune trame periodique n'est refusee en regime etabli. */
    t.profil[RADIO_MODE_CLASSIQUE].periode_chaud_us     = 40000u;
    t.profil[RADIO_MODE_CLASSIQUE].periode_froid_us     = 200000u;
    t.profil[RADIO_MODE_CLASSIQUE].puissance_min_dbm    = 10;
    t.profil[RADIO_MODE_CLASSIQUE].puissance_max_dbm    = 17;   /* EF-302a */
    t.profil[RADIO_MODE_CLASSIQUE].distance_reference_m = 500u; /* materiel.md §4.3 */
    t.profil[RADIO_MODE_CLASSIQUE].plafond_periodique_pmille = 500u;

    /* --- MAX : etat >= 15 Hz, trame lente >= 3 Hz (EF-302b) ----------------
     * 1 000 000 / 15 = 66 666 us ; 1 000 000 / 3 = 333 333 us.
     *   CHAUD 24 o -> 28 288 us x 15 Hz = 424 320 us/s = 42,43 %
     *   FROID 33 o -> 33 408 us x  3 Hz = 100 224 us/s = 10,02 %
     *   TOTAL                                          = 52,45 %
     *
     * ⚠️ POURQUOI 560 ET NON 500 ICI.
     * SF8 double le temps de symbole de SF7 : a cadences EGALES, le mode MAX
     * demande structurellement ~1,8 fois plus de canal. Les 500 pour mille du
     * mode CLASSIQUE ne sont pas une exigence du CDC — le CDC dit 60 % (EF-304)
     * — mais une reserve interne pour les alertes (EF-303). Les appliquer a MAX
     * ferait refuser une trame d'etat sur dix et ramenerait la cadence a
     * 14,1 Hz pour 15 exiges : le mode ne tiendrait pas EF-302b, en silence.
     * 560 laisse passer la demande (524,5) plus une trame CHAUD (28,3), soit
     * 552,8 — et garde 40 pour mille sous la borne dure d'EF-304, c'est-a-dire
     * 40 ms/s, soit encore une trame d'evenement par seconde (30 848 us piece).
     * La reserve est plus mince qu'en CLASSIQUE ; elle est CHIFFREE, et les
     * alertes differees sont comptees (nb_reports_evenement, attente max). */
    t.profil[RADIO_MODE_MAX].periode_chaud_us     = 66666u;
    t.profil[RADIO_MODE_MAX].periode_froid_us     = 333333u;
    t.profil[RADIO_MODE_MAX].puissance_min_dbm    = 10;
    t.profil[RADIO_MODE_MAX].puissance_max_dbm    = 22;    /* EF-302b */
    t.profil[RADIO_MODE_MAX].distance_reference_m = 1000u; /* portee de recette EF-306 */
    t.profil[RADIO_MODE_MAX].plafond_periodique_pmille = 560u;

    /* --- BALISE : une trame toutes les 5 s (EF-302c) -----------------------
     * Pas de trame d'etat : `periode_chaud_us = 0` desactive le creneau.
     *   FROID 33 o -> 246 784 us / 5 s = 49 357 us/s = 4,94 %
     * ⚠️ La trame lente porte la POSITION dans les trois modes (defaut D3) :
     * ici elle est la SEULE trame periodique, et le mode dont la raison d'etre
     * est de retrouver la voiture n'a jamais dit ou elle etait. Le cout de la
     * position sur le budget de ce mode : 4,12 % -> 4,94 %. La place etait la.
     * Puissance FIGEE au maximum : on cherche une voiture qu'on ne voit plus,
     * la distance GNSS n'est plus une information de confiance. Borne basse =
     * borne haute : l'adaptation est neutralisee par les donnees, pas par un
     * cas particulier dans le code. */
    t.profil[RADIO_MODE_BALISE].periode_chaud_us     = 0u;
    t.profil[RADIO_MODE_BALISE].periode_froid_us     = 5000000u;
    t.profil[RADIO_MODE_BALISE].puissance_min_dbm    = 22;
    t.profil[RADIO_MODE_BALISE].puissance_max_dbm    = 22;
    t.profil[RADIO_MODE_BALISE].distance_reference_m = 0u;
    t.profil[RADIO_MODE_BALISE].plafond_periodique_pmille = 500u;

    return t;
}

ConfigRadio radio_config_defaut(uint32_t frequence_hz)
{
    ConfigRadio c;
    c.frequence_hz         = frequence_hz;
    c.mode_initial         = RADIO_MODE_CLASSIQUE;   /* config : mode_defaut */
    c.identifiant_vehicule = 0u;                     /* 0 = vehicule A       */
    c.puissance_adaptative = true;                   /* config : EF-307      */

    /* Au-dela de 2 s, une distance GNSS n'est plus une distance : a 97 m/s la
     * voiture a parcouru 194 m, soit 3,3 dB d'ecart de bilan en deux rayons.
     * On repasse alors a la puissance maximale du mode, en l'annoncant. */
    c.age_max_distance_us  = 2000000u;

    /* --- Plafonds d'occupation — CDC EF-304 --------------------------------
     * Le CDC impose <= 60 %, et c'est CE plafond-ci, la borne dure, qui le
     * porte : rien, evenement compris, ne passe au-dela.
     *
     * Les trames periodiques sont plafonnees plus bas, afin de RESERVER de la
     * place aux evenements : EF-303 exige qu'une alerte n'attende pas son tour,
     * et une alerte ne peut pas passer si le trafic regulier a deja mange tout
     * le canal. ⚠️ Ce plafond-la est desormais PAR MODE, dans
     * `radio_cadences_defaut()` (defaut D2) : la demande depend du facteur
     * d'etalement, un plafond unique ne peut pas convenir aux trois.
     *
     * En CLASSIQUE, les 100 pour mille de reserve valent 100 000 us/s, soit 5
     * trames d'evenement par seconde (16 704 us piece pour 20 octets de
     * charge). En MAX, la reserve tombe a 40 pour mille, soit 1 trame par
     * seconde (30 848 us piece). Au-dela, l'alerte n'est pas perdue : elle est
     * DIFFEREE, et son attente reelle est mesuree (attente_evenement_max_us). */
    c.plafond_evenement_pmille  = 600u;   /* la borne dure du CDC */

    /* Garde-temps d'emission = N x le temps d'antenne calcule. Trois laisse
     * passer une variation raisonnable et detecte un vrai blocage. */
    c.garde_emission_facteur = 3u;

    c.cadences = radio_cadences_defaut();
    return c;
}

/* ===========================================================================
 *  Temps d'antenne LoRa — arithmetique entiere
 * ========================================================================= */

static uint32_t division_plafond(uint32_t numerateur, uint32_t denominateur)
{
    if (denominateur == 0u) { return 0u; }
    return (numerateur + denominateur - 1u) / denominateur;
}

uint32_t radio_lora_temps_antenne_us(const ProfilLoRa &profil, uint8_t taille_octets)
{
    /* Refus explicite plutot que resultat faux : la constante 4,25 du
     * preambule ne vaut que pour SF >= 7, et LDRO n'a de sens que jusqu'a
     * SF12. Hors domaine, on rend 0 — que l'appelant traite comme un refus
     * d'emettre, pas comme « gratuit ». */
    if (profil.facteur_etalement < 7u || profil.facteur_etalement > 12u) { return 0u; }
    if (profil.largeur_bande_hz == 0u) { return 0u; }
    if (profil.codage_denominateur < 5u || profil.codage_denominateur > 8u) { return 0u; }

    const uint32_t sf = profil.facteur_etalement;

    /* Temps de symbole en nanosecondes : Tsym = 2^SF / BW.
     * Exemples exacts : SF7/BW500 -> 256 000 ns ; SF9/BW125 -> 4 096 000 ns. */
    const uint64_t tsym_ns = ((uint64_t)1u << sf) * 1000000000ULL
                           / (uint64_t)profil.largeur_bande_hz;

    /* Nombre de symboles de charge (Semtech AN1200.13) :
     *   n = 8 + max(0, ceil( (8 PL - 4 SF + 28 + 16 CRC - 20 IH)
     *                        / (4 (SF - 2 DE)) ) * (CR + 4))
     * DE = 1 si l'optimisation bas debit est active. */
    const int32_t de  = profil.optimisation_bas_debit ? 1 : 0;
    const int32_t den = 4 * ((int32_t)sf - 2 * de);
    if (den <= 0) { return 0u; }

    int32_t num = 8 * (int32_t)taille_octets
                - 4 * (int32_t)sf
                + 28
                + (profil.crc_materiel    ? 16 : 0)
                - (profil.entete_explicite ?  0 : 20);

    uint32_t n_charge = 0u;
    if (num > 0) {
        n_charge = division_plafond((uint32_t)num, (uint32_t)den)
                 * (uint32_t)profil.codage_denominateur;
    }
    const uint64_t n_symboles = 8ULL + (uint64_t)n_charge;

    /* Preambule = (n + 4,25) symboles. Compte en QUARTS de symbole pour rester
     * en entiers : 4 x (n + 4,25) = 4 n + 17. */
    const uint64_t quarts = 4ULL * (uint64_t)profil.preambule_symboles
                          + 17ULL
                          + 4ULL * n_symboles;

    const uint64_t duree_ns = quarts * tsym_ns / 4ULL;
    return (uint32_t)((duree_ns + 999ULL) / 1000ULL);
}

#ifndef AIRC_RADIO_SANS_MATERIEL
/* ===========================================================================
 *  RadioLoRaSX1262 — la SEULE partie de ce fichier qui touche la puce.
 *  Exclue du banc sans materiel : tout ce qui precede et tout ce qui suit s'y
 *  compile tel quel (defaut D2).
 * ========================================================================= */

/* Conversion d'une broche du projet (int8_t, -1 = absente) vers la convention
 * de RadioLib (uint32_t, RADIOLIB_NC = non connectee). */
static uint32_t broche(int8_t p)
{
    return (p < 0) ? (uint32_t)RADIOLIB_NC : (uint32_t)p;
}

RadioLoRaSX1262::RadioLoRaSX1262(const BrochageRadio &brochage,
                                 const ParametresMaterielRadio &materiel,
                                 const TableProfilsLoRa &profils)
    : brochage_(brochage),
      materiel_(materiel),
      profils_(profils),
      mode_courant_(RADIO_MODE_CLASSIQUE),
      puissance_courante_dbm_(10),
      derniere_erreur_(0),
      etat_(PHY_REPOS),
      initialise_(false),
      desaccord_toa_(false),
      /* ⚠️ Pas de « new Module(...) » : les exemples de RadioLib allouent, ce
       * qui est interdit ici (ENF-101). Module et SX1262 sont des membres.
       * 2 MHz est la cadence SPI par defaut de RadioLib — conservatrice, et
       * sans consequence : un paquet de 255 octets prend ~1 ms a transferer,
       * contre 13 ms de temps d'antenne.
       * ⚠️ ENF-101 (suite, voir radio.h) : `hal_` porte la configuration SPI
       * qu'on donnait avant directement a Module — c'est ELLE qui doit etre
       * construite avec le bus et les reglages, PAS Module. Module recoit
       * ensuite `&hal_` : son constructeur ne fait plus `new ArduinoHal(...)`
       * en coulisse. */
      hal_((materiel.spi != NULL) ? *materiel.spi : SPI,
           SPISettings(2000000, MSBFIRST, SPI_MODE0)),
      module_(&hal_, broche(brochage.nss), broche(brochage.dio1),
              broche(brochage.reinit), broche(brochage.occupe)),
      puce_(&module_)
{
}

bool RadioLoRaSX1262::initialiser()
{
    /* Une seule instance active par carte — cf. radio.h, limite L4. */
    if (radio_proprietaire_isr != NULL && radio_proprietaire_isr != this) {
        derniere_erreur_ = RADIO_ERR_INSTANCE_MULTIPLE;
        return false;
    }

    VerrouBus verrou(materiel_);

    if (materiel_.demarrer_bus && materiel_.spi != NULL) {
        materiel_.spi->begin(brochage_.sck, brochage_.miso, brochage_.mosi, brochage_.nss);
    }

    const ProfilLoRa &p = profils_.profil[mode_courant_];

    /* RadioLib veut des MHz et des kHz, en flottant. Conversion isolee ici :
     * aucune autre grandeur du module ne transite en flottant. */
    const float frequence_mhz = (float)p.frequence_hz / 1000000.0f;
    const float bande_khz     = (float)p.largeur_bande_hz / 1000.0f;

    int16_t r = puce_.begin(frequence_mhz,
                            bande_khz,
                            p.facteur_etalement,
                            p.codage_denominateur,
                            materiel_.mot_synchro,
                            puissance_courante_dbm_,
                            p.preambule_symboles,
                            materiel_.tension_tcxo_v,
                            materiel_.regulateur_ldo);
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    if (materiel_.dio2_commande_antenne) {
        r = puce_.setDio2AsRfSwitch(true);
        derniere_erreur_ = r;
        if (r != RADIOLIB_ERR_NONE) { return false; }
    }

    r = puce_.setCurrentLimit(materiel_.limite_courant_ma);
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    puce_.setDio1Action(radio_sur_dio1);
    radio_proprietaire_isr = this;
    radio_drapeau_dio1     = false;

    initialise_ = true;
    etat_       = PHY_REPOS;

    /* Applique le profil complet du mode courant (CRC, entete, LDRO) et lance
     * la verification croisee du temps d'antenne. */
    return appliquer_mode(mode_courant_);
}

bool RadioLoRaSX1262::appliquer_profil(const ProfilLoRa &profil, int8_t puissance_dbm)
{
    VerrouBus verrou(materiel_);
    int16_t r;

    r = puce_.setFrequency((float)profil.frequence_hz / 1000000.0f);
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    r = puce_.setBandwidth((float)profil.largeur_bande_hz / 1000.0f);
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    r = puce_.setSpreadingFactor(profil.facteur_etalement);
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    r = puce_.setCodingRate(profil.codage_denominateur);
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    r = puce_.setPreambleLength(profil.preambule_symboles);
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    /* CRC materiel du SX1262, EN PLUS du CRC16 de la trame AIRC. Les deux ne
     * font pas double emploi : celui de la puce evite de remonter un paquet
     * corrompu jusqu'a l'analyseur, celui d'AIRC protege la trame de bout en
     * bout, y compris sur la carte SD ou la radio n'intervient pas. */
    r = puce_.setCRC(profil.crc_materiel ? 2u : 0u);
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    r = profil.entete_explicite ? puce_.explicitHeader()
                                : puce_.implicitHeader(RADIO_PAQUET_MAX);
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    r = profil.optimisation_bas_debit ? puce_.forceLDRO(true) : puce_.autoLDRO();
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    r = puce_.setOutputPower(puissance_dbm);
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    puissance_courante_dbm_ = puissance_dbm;

    /* ⚠️ VERIFICATION CROISEE DU TEMPS D'ANTENNE (ENF-306).
     * Le budget d'occupation d'EF-304 repose entierement sur ce chiffre. S'il
     * est faux, rien ne plante : le canal sature en silence pendant que les
     * compteurs affichent 42 %. On confronte donc notre calcul entier a celui
     * de la bibliotheque sur un paquet de reference, et on ANNONCE tout ecart
     * superieur a 5 %. On ne corrige rien automatiquement : choisir tout seul
     * lequel des deux a raison serait exactement la substitution silencieuse
     * que le CDC interdit. */
    const uint8_t taille_reference = 18u;
    const uint32_t notre_toa   = radio_lora_temps_antenne_us(profil, taille_reference);
    const uint32_t toa_radiolib = (uint32_t)puce_.getTimeOnAir(taille_reference);
    if (notre_toa == 0u || toa_radiolib == 0u) {
        desaccord_toa_ = true;
    } else {
        const uint32_t ecart = (notre_toa > toa_radiolib) ? (notre_toa - toa_radiolib)
                                                          : (toa_radiolib - notre_toa);
        desaccord_toa_ = (ecart * 20u > notre_toa);   /* > 5 % */
    }

    return true;
}

bool RadioLoRaSX1262::appliquer_mode(ModeRadio mode)
{
    if (mode >= RADIO_NB_MODES) { return false; }
    if (!initialise_) { return false; }

    if (!appliquer_profil(profils_.profil[mode], puissance_courante_dbm_)) {
        return false;   /* le mode precedent reste actif, et l'appelant le sait */
    }
    mode_courant_ = mode;
    etat_         = PHY_REPOS;
    return true;
}

bool RadioLoRaSX1262::regler_puissance_dbm(int8_t puissance_dbm)
{
    if (!initialise_) { return false; }
    if (puissance_dbm == puissance_courante_dbm_) { return true; }

    VerrouBus verrou(materiel_);
    const int16_t r = puce_.setOutputPower(puissance_dbm);
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    puissance_courante_dbm_ = puissance_dbm;
    return true;
}

uint32_t RadioLoRaSX1262::temps_antenne_us(uint8_t taille_octets) const
{
    return radio_lora_temps_antenne_us(profils_.profil[mode_courant_], taille_octets);
}

bool RadioLoRaSX1262::demarrer_emission(uint8_t *paquet, uint8_t taille)
{
    if (!initialise_ || paquet == NULL || taille == 0u) { return false; }

    VerrouBus verrou(materiel_);
    radio_drapeau_dio1 = false;
    const int16_t r = puce_.startTransmit(paquet, taille);
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    etat_ = PHY_EMISSION;
    return true;
}

bool RadioLoRaSX1262::emission_achevee() const
{
    return (etat_ == PHY_EMISSION) && radio_drapeau_dio1;
}

bool RadioLoRaSX1262::terminer_emission()
{
    if (etat_ != PHY_EMISSION) { return false; }

    VerrouBus verrou(materiel_);
    const int16_t r = puce_.finishTransmit();
    derniere_erreur_ = r;
    radio_drapeau_dio1 = false;
    etat_ = PHY_REPOS;
    return (r == RADIOLIB_ERR_NONE);
}

bool RadioLoRaSX1262::demarrer_reception()
{
    if (!initialise_) { return false; }

    VerrouBus verrou(materiel_);
    radio_drapeau_dio1 = false;
    const int16_t r = puce_.startReceive();
    derniere_erreur_ = r;
    if (r != RADIOLIB_ERR_NONE) { return false; }

    etat_ = PHY_RECEPTION;
    return true;
}

uint8_t RadioLoRaSX1262::lire_paquet(uint8_t *destination, uint8_t taille_max,
                                     QualiteLien *qualite)
{
    if (etat_ != PHY_RECEPTION || destination == NULL) { return 0u; }
    if (!radio_drapeau_dio1) { return 0u; }

    VerrouBus verrou(materiel_);
    radio_drapeau_dio1 = false;

    size_t longueur = puce_.getPacketLength();
    if (longueur > (size_t)taille_max) { longueur = (size_t)taille_max; }

    const int16_t r = puce_.readData(destination, longueur);
    derniere_erreur_ = r;

    /* Re-armement immediat de l'ecoute : c'est la couche physique qui sait
     * qu'un SX1262 quitte le mode reception apres chaque paquet. Le
     * gestionnaire n'a pas a le savoir (EX-04). */
    (void)puce_.startReceive();
    etat_ = PHY_RECEPTION;

    /* RADIOLIB_ERR_CRC_MISMATCH : le paquet a ete demodule mais son CRC
     * materiel est faux. On le jette ici — il n'atteint pas l'analyseur — et
     * le code d'erreur reste lisible dans le diagnostic. */
    if (r != RADIOLIB_ERR_NONE) { return 0u; }

    if (qualite != NULL) {
        /* getRSSI et getSNR rendent des dBm et des dB en flottant. Convertis
         * immediatement en centiemes entiers : au-dela de cette ligne, plus
         * aucun flottant ne circule. */
        qualite->rssi_cdbm = (int16_t)(puce_.getRSSI() * 100.0f);
        qualite->snr_cdb   = (int16_t)(puce_.getSNR()  * 100.0f);
    }

    return (uint8_t)longueur;
}

bool RadioLoRaSX1262::repos()
{
    if (!initialise_) { return false; }

    VerrouBus verrou(materiel_);
    const int16_t r = puce_.standby();
    derniere_erreur_ = r;
    etat_ = PHY_REPOS;
    return (r == RADIOLIB_ERR_NONE);
}

#endif /* AIRC_RADIO_SANS_MATERIEL */

/* ===========================================================================
 *  GestionnaireRadio
 * ========================================================================= */

GestionnaireRadio::GestionnaireRadio(InterfaceRadio &physique, const ConfigRadio &config)
    : phy_(physique),
      config_(config),
      mode_courant_(config.mode_initial),
      mode_demande_(config.mode_initial),
      fournisseur_(NULL),
      contexte_fournisseur_(NULL),
      sequence_emission_(0u),
      prochain_chaud_us_(0u),
      prochain_froid_us_(0u),
      emission_en_cours_(false),
      debut_emission_us_(0u),
      garde_emission_us_(0u),
      distance_m_(0u),
      distance_horodatage_us_(0u),
      distance_valide_(false),
      derniere_sequence_cmd_(0u),
      sequence_cmd_connue_(false),
      evt_tete_(0u),
      evt_queue_(0u),
      evt_perdus_(0u),
      cmd_tete_(0u),
      cmd_queue_(0u)
{
    memset(&diag_, 0, sizeof diag_);
    memset(&occupation_, 0, sizeof occupation_);
    memset(file_evt_, 0, sizeof file_evt_);
    memset(file_cmd_, 0, sizeof file_cmd_);
    memset(tampon_charge_, 0, sizeof tampon_charge_);
    memset(tampon_emission_, 0, sizeof tampon_emission_);
    memset(tampon_reception_, 0, sizeof tampon_reception_);
    airc_analyseur_init(&analyseur_);

    diag_.mode_courant = mode_courant_;
    diag_.puissance_courante_dbm = config_.cadences.profil[mode_courant_].puissance_max_dbm;
    diag_.puissance_en_repli = true;
}

bool GestionnaireRadio::initialiser(uint64_t maintenant_us)
{
    diag_.radio_operationnelle = false;

    if (!phy_.initialiser()) {
        diag_.derniere_erreur_physique = phy_.derniere_erreur();
        return false;
    }
    if (!phy_.appliquer_mode(mode_courant_)) {
        diag_.derniere_erreur_physique = phy_.derniere_erreur();
        return false;
    }

    /* Puissance de depart = maximum du mode, et le repli est annonce : tant
     * qu'aucune distance valide n'est connue, on ne fait aucune hypothese sur
     * la portee necessaire. */
    const ProfilCadence &c = config_.cadences.profil[mode_courant_];
    (void)phy_.regler_puissance_dbm(c.puissance_max_dbm);
    diag_.puissance_courante_dbm = c.puissance_max_dbm;
    diag_.puissance_en_repli     = true;

    if (!phy_.demarrer_reception()) {
        diag_.derniere_erreur_physique = phy_.derniere_erreur();
        return false;
    }

    prochain_chaud_us_ = maintenant_us + c.periode_chaud_us;
    prochain_froid_us_ = maintenant_us + c.periode_froid_us;
    occupation_.debut_tranche_us = maintenant_us;
    occupation_.amorcee = true;

    diag_.radio_operationnelle     = true;
    diag_.mode_courant             = mode_courant_;
    diag_.derniere_erreur_physique = phy_.derniere_erreur();
    diag_.anomalie_configuration_physique = phy_.anomalie_configuration();

    /* Ce que le mode initial va DEMANDER au canal, face a ce que le canal lui
     * accorde (defaut D2). Calcule des l'initialisation : un dimensionnement
     * intenable doit se voir avant le premier run, pas se deduire apres coup
     * d'un compteur de refus. */
    verifier_demande_periodique();
    return true;
}

void GestionnaireRadio::definir_fournisseur(FournisseurCharge fournisseur, void *contexte)
{
    fournisseur_          = fournisseur;
    contexte_fournisseur_ = contexte;
}

/* --- Fenetre d'occupation ------------------------------------------------ */

void GestionnaireRadio::avancer_occupation(uint64_t maintenant_us)
{
    const uint32_t duree_tranche_us = RADIO_FENETRE_OCCUPATION_US / RADIO_NB_TRANCHES;

    if (!occupation_.amorcee) {
        occupation_.debut_tranche_us = maintenant_us;
        occupation_.amorcee = true;
        return;
    }
    if (maintenant_us < occupation_.debut_tranche_us) {
        /* Le temps ne recule pas. Si cela arrive, c'est que la base de temps a
         * ete rechargee : on repart proprement plutot que de boucler. */
        memset(occupation_.tranche_us, 0, sizeof occupation_.tranche_us);
        occupation_.index = 0u;
        occupation_.debut_tranche_us = maintenant_us;
        return;
    }

    uint64_t ecoule = maintenant_us - occupation_.debut_tranche_us;

    /* Silence radio plus long que la fenetre : tout est perime. */
    if (ecoule >= RADIO_FENETRE_OCCUPATION_US) {
        memset(occupation_.tranche_us, 0, sizeof occupation_.tranche_us);
        occupation_.index = 0u;
        occupation_.debut_tranche_us = maintenant_us;
        return;
    }

    /* Boucle bornee : au plus RADIO_NB_TRANCHES - 1 tours, garanti par le
     * test ci-dessus. */
    while (ecoule >= duree_tranche_us) {
        occupation_.index = (uint8_t)((occupation_.index + 1u) % RADIO_NB_TRANCHES);
        occupation_.tranche_us[occupation_.index] = 0u;
        occupation_.debut_tranche_us += duree_tranche_us;
        ecoule -= duree_tranche_us;
    }
}

uint32_t GestionnaireRadio::occupation_us() const
{
    uint32_t total = 0u;
    for (uint8_t i = 0u; i < RADIO_NB_TRANCHES; ++i) {
        total += occupation_.tranche_us[i];
    }
    return total;
}

bool GestionnaireRadio::budget_autorise(uint32_t cout_us, uint16_t plafond_pmille) const
{
    if (cout_us == 0u) { return false; }   /* temps d'antenne inconnu : on refuse */

    const uint64_t plafond_us = (uint64_t)plafond_pmille
                              * (uint64_t)RADIO_FENETRE_OCCUPATION_US / 1000ULL;
    const uint64_t apres = (uint64_t)occupation_us() + (uint64_t)cout_us;
    return apres <= plafond_us;
}

void GestionnaireRadio::imputer_occupation(uint32_t cout_us)
{
    occupation_.tranche_us[occupation_.index] += cout_us;
}

uint16_t GestionnaireRadio::occupation_pmille() const
{
    const uint64_t pmille = (uint64_t)occupation_us() * 1000ULL
                          / (uint64_t)RADIO_FENETRE_OCCUPATION_US;
    return (uint16_t)pmille;
}

/* --- Demande de canal du mode courant — defaut D2 -------------------------
 *
 * ⚠️ CE QUE CETTE FONCTION REPARE.
 * L'occupation MESUREE ne peut pas depasser le plafond : le gestionnaire
 * refuse ce qui deborde. Elle ne dit donc RIEN sur ce que le mode aurait voulu
 * emettre. C'est ainsi qu'une occupation de 500/1000 — parfaitement conforme en
 * apparence — a pu coexister avec une cadence d'etat de 17,3 Hz pour 25 exiges.
 * La demande, elle, se calcule : temps d'antenne du paquet x cadence. Elle est
 * publiee a cote de l'occupation, et comparee au plafond.
 *
 * Les tailles sont celles des charges radio du protocole, plus l'en-tete et le
 * CRC. Ce ne sont pas des hypotheses : `fournisseur_charge` (principal.cpp) ne
 * serialise que `AircChaud` et `AircFroid`, et airc_trames.h fige leur taille
 * par assertion de compilation.
 * ------------------------------------------------------------------------- */
uint16_t GestionnaireRadio::demande_periodique_pmille() const
{
    const ProfilCadence &c = config_.cadences.profil[mode_courant_];
    uint64_t us_par_seconde = 0ULL;

    if (c.periode_chaud_us != 0u) {
        const uint32_t cout = phy_.temps_antenne_us(
            (uint8_t)(AIRC_ENTETE_TAILLE + AIRC_CHAUD_TAILLE + AIRC_CRC_TAILLE));
        us_par_seconde += (uint64_t)cout * 1000000ULL / (uint64_t)c.periode_chaud_us;
    }
    if (c.periode_froid_us != 0u) {
        const uint32_t cout = phy_.temps_antenne_us(
            (uint8_t)(AIRC_ENTETE_TAILLE + AIRC_FROID_TAILLE + AIRC_CRC_TAILLE));
        us_par_seconde += (uint64_t)cout * 1000000ULL / (uint64_t)c.periode_froid_us;
    }
    return (uint16_t)(us_par_seconde / 1000ULL);
}

/* Recalcule la demande du mode courant et dit, une fois, si la cadence exigee
 * est tenable sous le plafond de ce mode.
 *
 * ⚠️ Le critere n'est pas « demande <= plafond » mais « demande + UNE trame
 * d'etat <= plafond ». Le budget est verifie AVANT chaque emission sur la
 * fenetre du passe : en regime etabli, cette fenetre porte deja la demande
 * entiere, et c'est le cout de la trame suivante qui fait franchir la ligne.
 * Verifier sans ce terme laisserait passer un dimensionnement qui refuserait
 * quand meme une trame sur N, ce qui est exactement le defaut D2. */
void GestionnaireRadio::verifier_demande_periodique()
{
    const ProfilCadence &c = config_.cadences.profil[mode_courant_];
    const uint16_t demande = demande_periodique_pmille();
    diag_.demande_periodique_pmille = demande;
    diag_.plafond_periodique_pmille = c.plafond_periodique_pmille;

    uint32_t marge_pmille = 0u;
    if (c.periode_chaud_us != 0u) {
        const uint32_t cout = phy_.temps_antenne_us(
            (uint8_t)(AIRC_ENTETE_TAILLE + AIRC_CHAUD_TAILLE + AIRC_CRC_TAILLE));
        marge_pmille = (uint32_t)((uint64_t)cout * 1000ULL
                                  / (uint64_t)RADIO_FENETRE_OCCUPATION_US);
    } else if (c.periode_froid_us != 0u) {
        const uint32_t cout = phy_.temps_antenne_us(
            (uint8_t)(AIRC_ENTETE_TAILLE + AIRC_FROID_TAILLE + AIRC_CRC_TAILLE));
        marge_pmille = (uint32_t)((uint64_t)cout * 1000ULL
                                  / (uint64_t)RADIO_FENETRE_OCCUPATION_US);
    }

    diag_.cadence_periodique_intenable =
        ((uint32_t)demande + marge_pmille) > (uint32_t)c.plafond_periodique_pmille
        || demande > config_.plafond_evenement_pmille;
}

/* --- Emission ------------------------------------------------------------ */

GestionnaireRadio::ResultatEmission
GestionnaireRadio::emettre_maintenant(uint8_t type, const uint8_t *charge,
                                      uint8_t longueur, uint16_t plafond_pmille,
                                      uint64_t maintenant_us)
{
    if (longueur > RADIO_CHARGE_MAX) {
        /* ⚠️ Refus, jamais troncature : une trame tronquee arriverait avec un
         * CRC faux et serait comptee comme une corruption du canal. On
         * mentirait sur la qualite du lien. */
        diag_.nb_refus_taille++;
        return EMIS_ECHEC;
    }

    const uint16_t taille_paquet = (uint16_t)AIRC_ENTETE_TAILLE
                                 + (uint16_t)longueur
                                 + (uint16_t)AIRC_CRC_TAILLE;
    const uint32_t cout_us = phy_.temps_antenne_us((uint8_t)taille_paquet);

    if (!budget_autorise(cout_us, plafond_pmille)) {
        return EMIS_BUDGET;
    }

    const int n = airc_encoder(type, sequence_emission_, charge, longueur,
                               tampon_emission_, sizeof tampon_emission_);
    if (n <= 0) {
        diag_.nb_echecs_emission++;
        return EMIS_ECHEC;
    }

    if (!phy_.demarrer_emission(tampon_emission_, (uint8_t)n)) {
        diag_.nb_echecs_emission++;
        diag_.derniere_erreur_physique = phy_.derniere_erreur();
        return EMIS_ECHEC;
    }

    /* Le numero de sequence est global a la liaison : c'est lui qui permet a
     * la station sol de chiffrer les pertes par paquet (EF-309). Il n'avance
     * que sur une emission REELLEMENT lancee — sinon un refus creerait un trou
     * indiscernable d'une perte radio. */
    sequence_emission_++;

    imputer_occupation(cout_us);
    emission_en_cours_ = true;
    debut_emission_us_ = maintenant_us;

    /* Garde-temps : N fois le temps d'antenne calcule, plus 20 ms de marge
     * fixe pour couvrir le passage en emission et le retour au repos, qui ne
     * sont pas du temps d'antenne. */
    garde_emission_us_ = cout_us * config_.garde_emission_facteur + 20000u;
    return EMIS_OK;
}

void GestionnaireRadio::achever_emission()
{
    (void)phy_.terminer_emission();
    (void)phy_.demarrer_reception();
    emission_en_cours_ = false;
    diag_.derniere_erreur_physique = phy_.derniere_erreur();
}

/* --- Evenements : le chemin prioritaire, EF-303 --------------------------- */

bool GestionnaireRadio::emettre_evenement(uint8_t type_trame, const uint8_t *charge,
                                          uint8_t longueur, uint64_t depot_us)
{
    if (charge == NULL && longueur > 0u)  { return false; }
    if (longueur > RADIO_CHARGE_EVT_MAX)  {
        evt_perdus_.fetch_add(1u, std::memory_order_relaxed);
        return false;
    }

    const uint8_t tete    = evt_tete_.load(std::memory_order_relaxed);
    const uint8_t suivant = (uint8_t)((tete + 1u) & (RADIO_FILE_EVT_PROFONDEUR - 1u));

    if (suivant == evt_queue_.load(std::memory_order_acquire)) {
        /* File pleine. ⚠️ C'est la SEULE perte possible d'un evenement, et
         * elle est comptee. Elle ne peut se produire que si la radio est
         * bloquee pendant que le coeur 1 detecte huit evenements — un cas qui
         * doit se voir dans le log, pas se deviner. */
        evt_perdus_.fetch_add(1u, std::memory_order_relaxed);
        return false;
    }

    EntreeEvenement &e = file_evt_[tete];
    e.depot_us = depot_us;
    e.type     = type_trame;
    e.longueur = longueur;
    if (longueur > 0u) { memcpy(e.charge, charge, longueur); }

    /* Publication : tout ce qui precede est visible du consommateur avant que
     * l'index ne le soit. */
    evt_tete_.store(suivant, std::memory_order_release);
    return true;
}

bool GestionnaireRadio::servir_evenement(uint64_t maintenant_us)
{
    const uint8_t queue = evt_queue_.load(std::memory_order_relaxed);
    if (queue == evt_tete_.load(std::memory_order_acquire)) {
        return false;   /* file vide */
    }

    EntreeEvenement &e = file_evt_[queue];

    const ResultatEmission r = emettre_maintenant(e.type, e.charge, e.longueur,
                                                  config_.plafond_evenement_pmille,
                                                  maintenant_us);
    if (r == EMIS_BUDGET) {
        /* ⚠️ L'evenement N'EST PAS retire de la file : une alerte se DIFFERE,
         * elle ne se jette pas. Le compteur qui monte est un compteur de
         * report, et l'attente reelle est mesuree ci-dessous — c'est la preuve
         * chiffree qu'EF-305 est tenu, ou qu'il ne l'est pas. */
        diag_.nb_reports_evenement++;
        return false;
    }
    if (r == EMIS_ECHEC) {
        /* Charge invalide ou couche physique en defaut : on retire l'entree,
         * sinon elle bloquerait la file indefiniment. Elle est deja comptee
         * dans nb_refus_taille ou nb_echecs_emission. */
        evt_queue_.store((uint8_t)((queue + 1u) & (RADIO_FILE_EVT_PROFONDEUR - 1u)),
                         std::memory_order_release);
        return false;
    }

    const uint32_t attente_us = (maintenant_us > e.depot_us)
                              ? (uint32_t)(maintenant_us - e.depot_us) : 0u;
    diag_.attente_evenement_derniere_us = attente_us;
    if (attente_us > diag_.attente_evenement_max_us) {
        diag_.attente_evenement_max_us = attente_us;
    }

    evt_queue_.store((uint8_t)((queue + 1u) & (RADIO_FILE_EVT_PROFONDEUR - 1u)),
                     std::memory_order_release);
    diag_.nb_emises_evenement++;
    return true;
}

/* --- Trames periodiques --------------------------------------------------- */

bool GestionnaireRadio::servir_creneau(uint8_t type, uint64_t *prochain_us,
                                       uint32_t periode_us, uint64_t maintenant_us)
{
    if (periode_us == 0u) { return false; }       /* creneau desactive */
    if (maintenant_us < *prochain_us) { return false; }

    /* ⚠️ Retard superieur a une periode : on RESYNCHRONISE au lieu de
     * rattraper. Rattraper enverrait une rafale de trames perimees qui
     * saturerait le canal juste apres l'incident qui a cause le retard —
     * c'est-a-dire au pire moment. Le creneau manque est compte. */
    if (maintenant_us - *prochain_us >= (uint64_t)periode_us) {
        diag_.nb_creneaux_manques++;
        *prochain_us = maintenant_us;
    }

    if (fournisseur_ == NULL) {
        *prochain_us += periode_us;
        diag_.nb_creneaux_sans_donnee++;
        return false;
    }

    const uint8_t longueur = fournisseur_(contexte_fournisseur_, type,
                                          tampon_charge_, RADIO_CHARGE_MAX);
    if (longueur == 0u) {
        /* Cas nominal : pas encore de fix, pas encore de run. Compte, jamais
         * remplace par une trame de valeurs par defaut — une trame de zeros
         * serait indiscernable d'une mesure (ENF-306). */
        *prochain_us += periode_us;
        diag_.nb_creneaux_sans_donnee++;
        return false;
    }

    /* Plafond du MODE COURANT (defaut D2) : voir radio_cadences_defaut(). */
    const ResultatEmission r = emettre_maintenant(
        type, tampon_charge_, longueur,
        config_.cadences.profil[mode_courant_].plafond_periodique_pmille,
        maintenant_us);
    *prochain_us += periode_us;

    if (r == EMIS_OK) {
        if (type == AIRC_T_CHAUD) { diag_.nb_emises_chaud++; }
        else                      { diag_.nb_emises_froid++; }
        return true;
    }
    if (r == EMIS_BUDGET) {
        /* EF-304 : « refuse d'emettre plutot que de saturer, en COMPTANT ce
         * que tu refuses ». Une trame periodique refusee est PERDUE — et c'est
         * le bon choix : la suivante arrive dans 40 ms avec une valeur plus
         * fraiche. */
        if (type == AIRC_T_CHAUD) { diag_.nb_refus_occupation_chaud++; }
        else                      { diag_.nb_refus_occupation_froid++; }
    }
    return false;
}

bool GestionnaireRadio::servir_periodique(uint64_t maintenant_us)
{
    const ProfilCadence &c = config_.cadences.profil[mode_courant_];

    const bool chaud_du = (c.periode_chaud_us != 0u) && (maintenant_us >= prochain_chaud_us_);
    const bool froid_du = (c.periode_froid_us != 0u) && (maintenant_us >= prochain_froid_us_);

    if (!chaud_du && !froid_du) { return false; }

    /* Les deux sont dus : on sert LE PLUS EN RETARD. Servir toujours la trame
     * rapide en premier affamerait la trame lente des que le canal se tend, et
     * le delta-time (EF-710) disparaitrait exactement quand la voiture est
     * loin — c'est-a-dire quand on en a besoin. */
    if (chaud_du && froid_du) {
        const uint64_t retard_chaud = maintenant_us - prochain_chaud_us_;
        const uint64_t retard_froid = maintenant_us - prochain_froid_us_;
        if (retard_froid > retard_chaud) {
            return servir_creneau(AIRC_T_FROID, &prochain_froid_us_,
                                  c.periode_froid_us, maintenant_us);
        }
        return servir_creneau(AIRC_T_CHAUD, &prochain_chaud_us_,
                              c.periode_chaud_us, maintenant_us);
    }
    if (chaud_du) {
        return servir_creneau(AIRC_T_CHAUD, &prochain_chaud_us_,
                              c.periode_chaud_us, maintenant_us);
    }
    return servir_creneau(AIRC_T_FROID, &prochain_froid_us_,
                          c.periode_froid_us, maintenant_us);
}

/* --- Puissance adaptative — EF-307 ---------------------------------------- */

void GestionnaireRadio::notifier_distance_m(uint32_t distance_m, bool valide,
                                            uint64_t maintenant_us)
{
    distance_m_             = distance_m;
    distance_valide_        = valide;
    distance_horodatage_us_ = maintenant_us;
}

int8_t GestionnaireRadio::puissance_pour_distance_dbm(uint32_t distance_m) const
{
    const ProfilCadence &c = config_.cadences.profil[mode_courant_];

    if (c.distance_reference_m == 0u)              { return c.puissance_max_dbm; }
    if (distance_m >= c.distance_reference_m)      { return c.puissance_max_dbm; }

    /* Descente par pas de 1 dB. En propagation deux rayons (d^4), 1 dB
     * correspond a un rapport de distance de 10^(1/40) = 1,05925, soit
     * 1059/1000 en virgule fixe. Les seuils sont tenus en MILLIMETRES pour que
     * la division entiere repetee ne perde pas de precision.
     * Boucle bornee par l'ecart entre les deux bornes de puissance, soit au
     * plus 12 tours avec les valeurs du CDC. */
    uint64_t seuil_mm = (uint64_t)c.distance_reference_m * 1000ULL;
    const uint64_t d_mm = (uint64_t)distance_m * 1000ULL;

    int8_t p = c.puissance_max_dbm;
    while (p > c.puissance_min_dbm) {
        seuil_mm = seuil_mm * 1000ULL / 1059ULL;
        if (d_mm >= seuil_mm) { break; }
        p--;
    }
    return p;
}

void GestionnaireRadio::rafraichir_puissance(uint64_t maintenant_us)
{
    const ProfilCadence &c = config_.cadences.profil[mode_courant_];

    int8_t cible = c.puissance_max_dbm;
    bool   repli = true;

    const bool fraiche = distance_valide_
                      && (maintenant_us >= distance_horodatage_us_)
                      && ((maintenant_us - distance_horodatage_us_)
                          <= (uint64_t)config_.age_max_distance_us);

    if (config_.puissance_adaptative && fraiche) {
        cible = puissance_pour_distance_dbm(distance_m_);
        repli = false;
    }

    /* Bornage final aux deux bornes du mode, elles-memes dans [+10, +22]
     * (EF-307). Le bornage est ici, en un seul endroit : aucune autre ligne du
     * fichier ne fixe une puissance. */
    if (cible < c.puissance_min_dbm) { cible = c.puissance_min_dbm; }
    if (cible > c.puissance_max_dbm) { cible = c.puissance_max_dbm; }

    diag_.puissance_en_repli = repli;

    if (cible != diag_.puissance_courante_dbm) {
        if (phy_.regler_puissance_dbm(cible)) {
            diag_.puissance_courante_dbm = cible;
        } else {
            diag_.derniere_erreur_physique = phy_.derniere_erreur();
        }
    }
}

/* --- Changement de mode — EF-302, sans reflash ---------------------------- */

void GestionnaireRadio::changer_mode(ModeRadio mode)
{
    if (mode >= RADIO_NB_MODES) { return; }
    mode_demande_ = mode;
}

void GestionnaireRadio::appliquer_mode_differe(uint64_t maintenant_us)
{
    if (mode_demande_ == mode_courant_) { return; }

    if (!phy_.appliquer_mode(mode_demande_)) {
        /* Echec : on reste dans le mode courant et on annule la demande, sinon
         * on retenterait a chaque tour de boucle. L'erreur reste lisible. */
        diag_.derniere_erreur_physique = phy_.derniere_erreur();
        mode_demande_ = mode_courant_;
        return;
    }

    mode_courant_ = mode_demande_;
    diag_.mode_courant = mode_courant_;
    diag_.nb_changements_mode++;

    /* Le mode a change, donc le facteur d'etalement et les cadences aussi :
     * la demande de canal est recalculee ici, et nulle part ailleurs (D2). */
    verifier_demande_periodique();

    /* Nouvelles cadences : les echeances repartent de maintenant. Ne pas les
     * reinitialiser ferait partir une rafale immediate si l'ancien mode avait
     * des periodes plus longues. */
    const ProfilCadence &c = config_.cadences.profil[mode_courant_];
    prochain_chaud_us_ = maintenant_us + c.periode_chaud_us;
    prochain_froid_us_ = maintenant_us + c.periode_froid_us;

    /* La puissance est reevaluee dans les bornes du nouveau mode. */
    rafraichir_puissance(maintenant_us);

    (void)phy_.demarrer_reception();
}

/* --- Voie montante — EF-308 ----------------------------------------------- */

void GestionnaireRadio::rappel_trame_montante(const AircTrame *trame,
                                              AircResultat resultat, void *contexte)
{
    if (trame == NULL || contexte == NULL) { return; }
    ContexteReception *ctx = (ContexteReception *)contexte;
    ctx->gestionnaire->traiter_trame_montante(*trame, resultat, ctx->qualite,
                                              ctx->horodatage_us);
}

void GestionnaireRadio::traiter_trame_montante(const AircTrame &trame,
                                               AircResultat resultat,
                                               const QualiteLien &qualite,
                                               uint64_t maintenant_us)
{
    /* Le decodeur commun rend AIRC_TYPE_INCONNU pour 0x40 — c'est le
     * comportement attendu et documente dans radio.h §2 : airc_trames.h est
     * gele, la charge brute est conservee, et nous sommes son seul
     * consommateur. */
    if (trame.type != RADIO_T_CMD || resultat != AIRC_TYPE_INCONNU) {
        diag_.nb_trames_montantes_ignorees++;
        return;
    }

    if (trame.longueur_charge != RADIO_CMD_CHARGE_TAILLE) {
        diag_.nb_commandes_invalides++;
        return;
    }

    const uint8_t destinataire = trame.u.brut[0];
    const uint8_t code         = trame.u.brut[1];
    const uint8_t argument     = trame.u.brut[2];
    const uint8_t reserve      = trame.u.brut[3];

    /* L'octet reserve DOIT valoir 0. Le refuser aujourd'hui, c'est garder le
     * droit de lui donner un sens demain sans qu'un ancien emetteur envoie du
     * bruit interprete comme un champ. */
    if (reserve != 0u) {
        diag_.nb_commandes_invalides++;
        return;
    }

    /* ⚠️ Filtre de destinataire. Deux vehicules sur le meme terrain partagent
     * la meme frequence : sans ce filtre, la commande ARMER destinee a l'un
     * armerait aussi l'autre. */
    if (destinataire != config_.identifiant_vehicule
        && destinataire != RADIO_DESTINATAIRE_DIFFUSION) {
        diag_.nb_commandes_autre_destinataire++;
        return;
    }

    if (code < RADIO_CMD_ARMER || code > RADIO_CMD_MODE_RADIO) {
        diag_.nb_commandes_invalides++;
        return;
    }

    /* Le seul argument dont le domaine est connu ici est celui du changement
     * de mode. Le laisser passer hors domaine reviendrait a remettre a la
     * machine d'etat une valeur plausible et fausse. */
    if (code == RADIO_CMD_MODE_RADIO && argument >= RADIO_NB_MODES) {
        diag_.nb_commandes_invalides++;
        return;
    }

    /* Deduplication : la station sol repete ses commandes, puisqu'elle ne sait
     * pas si le vehicule ecoutait (limite L2 de radio.h). Deux trames de meme
     * numero de sequence sont la meme commande. */
    if (sequence_cmd_connue_ && trame.sequence == derniere_sequence_cmd_) {
        diag_.nb_commandes_doublon++;
        return;
    }
    derniere_sequence_cmd_ = trame.sequence;
    sequence_cmd_connue_   = true;

    CommandeMontante cmd;
    cmd.code         = code;
    cmd.argument     = argument;
    cmd.sequence     = trame.sequence;
    cmd.reception_us = maintenant_us;
    cmd.qualite      = qualite;

    if (deposer_commande(cmd)) {
        diag_.nb_commandes_acceptees++;
    } else {
        diag_.nb_commandes_perdues_file++;
    }
}

bool GestionnaireRadio::deposer_commande(const CommandeMontante &commande)
{
    const uint8_t suivant = (uint8_t)((cmd_tete_ + 1u) % CMD_PROFONDEUR);
    if (suivant == cmd_queue_) { return false; }   /* file pleine */
    file_cmd_[cmd_tete_] = commande;
    cmd_tete_ = suivant;
    return true;
}

bool GestionnaireRadio::relever_commande(CommandeMontante *sortie)
{
    if (sortie == NULL)          { return false; }
    if (cmd_queue_ == cmd_tete_) { return false; }
    *sortie = file_cmd_[cmd_queue_];
    cmd_queue_ = (uint8_t)((cmd_queue_ + 1u) % CMD_PROFONDEUR);
    return true;
}

void GestionnaireRadio::drainer_reception(uint64_t maintenant_us)
{
    QualiteLien qualite;
    qualite.rssi_cdbm = 0;
    qualite.snr_cdb   = 0;

    const uint8_t n = phy_.lire_paquet(tampon_reception_, sizeof tampon_reception_,
                                       &qualite);
    if (n == 0u) { return; }

    diag_.nb_paquets_recus++;

    /* ⚠️ L'analyseur est REINITIALISE avant chaque paquet. Un paquet LoRa est
     * une unite atomique : son integrite est deja garantie par le CRC
     * materiel. Conserver un reliquat d'un paquet a l'autre permettrait a deux
     * fragments sans rapport de former par hasard une trame au CRC juste. */
    airc_analyseur_init(&analyseur_);

    ContexteReception ctx;
    ctx.gestionnaire  = this;
    ctx.qualite       = qualite;
    ctx.horodatage_us = maintenant_us;

    airc_analyseur_alimenter(&analyseur_, tampon_reception_, n,
                             &GestionnaireRadio::rappel_trame_montante, &ctx);

    /* Les compteurs de l'analyseur sont cumules dans le diagnostic avant de
     * disparaitre : aucune trame entree ne doit s'evaporer sans trace
     * (meme discipline qu'airc_trames.c). */
    diag_.nb_crc_montant_faux        += analyseur_.nb_crc_faux;
    diag_.nb_trames_montantes_ignorees += analyseur_.nb_malformees;
}

/* --- La pompe ------------------------------------------------------------- */

void GestionnaireRadio::servir(uint64_t maintenant_us)
{
    if (!diag_.radio_operationnelle) { return; }

    avancer_occupation(maintenant_us);

    /* Etat publie a chaque tour, y compris sur les chemins de sortie
     * anticipee : un diagnostic qui ne se rafraichit que sur le chemin
     * nominal ment exactement quand on a besoin de lui. */
    diag_.occupation_pmille  = occupation_pmille();
    diag_.mode_courant       = mode_courant_;
    diag_.anomalie_configuration_physique = phy_.anomalie_configuration();
    diag_.nb_evenements_perdus_file = evt_perdus_.load(std::memory_order_relaxed);

    /* 1. Emission en cours : rien d'autre n'est possible, le canal est unique
     *    et la puce est half-duplex. */
    if (emission_en_cours_) {
        const uint64_t depuis_us = (maintenant_us > debut_emission_us_)
                                 ? (maintenant_us - debut_emission_us_) : 0u;
        if (phy_.emission_achevee()) {
            achever_emission();
        } else if (depuis_us > (uint64_t)garde_emission_us_) {
            /* ⚠️ Le garde-temps. Sans lui, une interruption DIO1 perdue
             * bloquerait la liaison pour toujours, sans le moindre signe. On
             * force la sortie, on compte, et on repart en ecoute. */
            diag_.nb_expirations_emission++;
            (void)phy_.repos();
            achever_emission();
        } else {
            return;
        }
    }

    /* 2. Changement de mode demande : jamais au milieu d'un paquet. */
    appliquer_mode_differe(maintenant_us);

    /* 3. Voie montante. */
    drainer_reception(maintenant_us);

    /* 4. Puissance d'emission, reevaluee entre deux paquets. */
    rafraichir_puissance(maintenant_us);

    /* 5. ⚠️ EF-303 — L'EVENEMENT PASSE AVANT TOUT, DANS LES TROIS MODES.
     *    Il n'attend pas son creneau : il n'y a pas de creneau pour lui.
     *    Latence maximale d'une alerte = duree du paquet en cours (12 864 us
     *    pour une trame d'etat en CLASSIQUE) + son propre temps d'antenne
     *    (16 704 us pour 20 octets de charge) = ~30 ms — ce qui est exactement
     *    le chiffre annonce par decoupage.md §4.2, et tient dans le budget de
     *    50 ms d'EF-305.
     *    Une emission LoRa n'est pas interrompue : l'avorter perdrait le
     *    paquet en cours sans faire gagner de temps a l'alerte. */
    if (servir_evenement(maintenant_us)) { return; }

    /* 6. Trames periodiques. */
    (void)servir_periodique(maintenant_us);
}
