/* ===========================================================================
 *  AI_RC — pilote GNSS u-blox, protocole UBX binaire
 *  Voir gnss_ubx.h pour la raison d'etre du module et pour le piege EF-104.
 *
 *  Ce fichier ne contient AUCUN flottant, AUCUNE allocation, AUCUN printf.
 *  Toutes les divisions sont entieres et arrondies explicitement : sur un
 *  systeme ou la position est en microdegres et le temps en microsecondes, une
 *  troncature systematique est un BIAIS, pas un arrondi.
 *  ========================================================================= */

#include "gnss_ubx.h"

#include <string.h>

namespace airc {

/* ===========================================================================
 *  1. Constantes du protocole UBX
 * ========================================================================= */

static const uint8_t UBX_SYNC1 = 0xB5u;
static const uint8_t UBX_SYNC2 = 0x62u;

/* Classes et identifiants utilises. Rien d'autre n'est emis ni attendu. */
static const uint8_t CL_NAV = 0x01u;
static const uint8_t ID_NAV_PVT = 0x07u;
static const uint8_t ID_NAV_SAT = 0x35u;

static const uint8_t CL_ACK = 0x05u;
static const uint8_t ID_ACK_NAK = 0x00u;
static const uint8_t ID_ACK_ACK = 0x01u;

static const uint8_t CL_CFG = 0x06u;
static const uint8_t ID_CFG_PRT = 0x00u;
static const uint8_t ID_CFG_MSG = 0x01u;
static const uint8_t ID_CFG_RATE = 0x08u;
static const uint8_t ID_CFG_NAV5 = 0x24u;
static const uint8_t ID_CFG_TP5 = 0x31u;
static const uint8_t ID_CFG_VALSET = 0x8Au;
static const uint8_t ID_CFG_VALGET = 0x8Bu;

static const uint8_t CL_MON = 0x0Au;
static const uint8_t ID_MON_VER = 0x04u;

/* --- Longueurs de charge attendues -----------------------------------------
 *  Ces valeurs viennent de l'interface UBX et ne se devinent pas : une charge
 *  plus courte est un message d'une AUTRE version du protocole. On refuse de
 *  le decoder plutot que de lire des champs a la mauvaise place — c'est
 *  exactement le mecanisme qui produit « un nombre plausible et faux ». */
static const uint16_t PVT_LONGUEUR   = 92u;
static const uint16_t NAV5_LONGUEUR  = 36u;
static const uint16_t RATE_LONGUEUR  = 6u;
static const uint16_t SAT_ENTETE     = 8u;
static const uint16_t SAT_BLOC       = 12u;
static const uint16_t MONVER_BASE    = 40u;
static const uint16_t MONVER_EXT     = 30u;

/* --- Decalages dans UBX-NAV-PVT (version 0 et 1, 92 octets) ---------------- */
static const uint16_t PVT_ANNEE   = 4u;    /* U2 */
static const uint16_t PVT_MOIS    = 6u;    /* U1 */
static const uint16_t PVT_JOUR    = 7u;    /* U1 */
static const uint16_t PVT_HEURE   = 8u;    /* U1 */
static const uint16_t PVT_MINUTE  = 9u;    /* U1 */
static const uint16_t PVT_SECONDE = 10u;   /* U1 */
static const uint16_t PVT_VALID   = 11u;   /* X1 */
static const uint16_t PVT_NANO    = 16u;   /* I4, fraction de seconde, signee */
static const uint16_t PVT_FIXTYPE = 20u;   /* U1 */
static const uint16_t PVT_FLAGS   = 21u;   /* X1 */
static const uint16_t PVT_NUMSV   = 23u;   /* U1 */
static const uint16_t PVT_LON     = 24u;   /* I4, 1e-7 deg */
static const uint16_t PVT_LAT     = 28u;   /* I4, 1e-7 deg */
static const uint16_t PVT_HMSL    = 36u;   /* I4, mm */
static const uint16_t PVT_HACC    = 40u;   /* U4, mm */
static const uint16_t PVT_VELN    = 48u;   /* I4, mm/s */
static const uint16_t PVT_VELE    = 52u;   /* I4, mm/s */
static const uint16_t PVT_VELD    = 56u;   /* I4, mm/s */
static const uint16_t PVT_HEADMOT = 64u;   /* I4, 1e-5 deg */
static const uint16_t PVT_SACC    = 68u;   /* U4, mm/s */

static const uint8_t PVT_VALID_DATE  = 0x01u;
static const uint8_t PVT_VALID_TIME  = 0x02u;
static const uint8_t PVT_VALID_RESOL = 0x04u;
static const uint8_t PVT_FLAG_FIXOK  = 0x01u;

/* --- Cles de l'interface de configuration (generations 9 et 10) ------------
 *  La taille de la valeur est portee par les bits 28-30 de la cle : le
 *  decodeur peut donc sauter proprement une cle qu'il ne connait pas, sans
 *  jamais lire hors bornes. C'est cette propriete qui rend la relecture
 *  robuste. */
static const uint32_t CLE_UART1_BAUDRATE   = 0x40520001u; /* U4 */
static const uint32_t CLE_UART1IN_UBX      = 0x10730001u; /* L  */
static const uint32_t CLE_UART1IN_NMEA     = 0x10730002u; /* L  */
static const uint32_t CLE_UART1OUT_UBX     = 0x10740001u; /* L  */
static const uint32_t CLE_UART1OUT_NMEA    = 0x10740002u; /* L  */
static const uint32_t CLE_RATE_MEAS        = 0x30210001u; /* U2, ms */
static const uint32_t CLE_RATE_NAV         = 0x30210002u; /* U2, cycles */
static const uint32_t CLE_RATE_TIMEREF     = 0x20210003u; /* E1 */
static const uint32_t CLE_NAVSPG_DYNMODEL  = 0x20110021u; /* E1 */
static const uint32_t CLE_MSGOUT_PVT_UART1 = 0x20910007u; /* U1 */
static const uint32_t CLE_MSGOUT_SAT_UART1 = 0x20910016u; /* U1 */
static const uint32_t CLE_TP_PULSE_DEF     = 0x20050023u; /* E1 : 0 = periode */
static const uint32_t CLE_TP_LEN_DEF       = 0x20050030u; /* E1 : 0 = duree */
static const uint32_t CLE_TP_PERIOD_TP1    = 0x40050002u; /* U4, us */
static const uint32_t CLE_TP_PERIOD_LOCK   = 0x40050003u; /* U4, us */
static const uint32_t CLE_TP_LEN_TP1       = 0x40050004u; /* U4, us */
static const uint32_t CLE_TP_LEN_LOCK      = 0x40050005u; /* U4, us */
static const uint32_t CLE_TP_TP1_ENA       = 0x10050007u; /* L  */
static const uint32_t CLE_TP_USE_LOCKED    = 0x10050009u; /* L  */
static const uint32_t CLE_TP_ALIGN_TOW     = 0x1005000Au; /* L  */
static const uint32_t CLE_TP_POL           = 0x1005000Bu; /* L : 1 = front montant */
static const uint32_t CLE_TP_TIMEGRID      = 0x2005000Cu; /* E1 : 0 = UTC */

/* Couches de configuration : RAM (volatile) + BBR (sauvegardee par la pile).
 * ⚠️ Ecrire aussi en BBR n'est pas du confort : si le recepteur redemarre en
 * cours de journee, la RAM seule le ramenerait a dynModel = 0 (portable), donc
 * a une vitesse ecretee — silencieusement. La BBR le protege, et la relecture
 * a chaque armement le verifie. La FLASH n'est PAS ecrite : un pilote ne doit
 * pas user une memoire non volatile a chaque demarrage. */
static const uint8_t VALSET_COUCHES = 0x03u;   /* RAM | BBR */
static const uint8_t VALGET_COUCHE_RAM = 0x00u;

/* --- Budgets de temps de la sequence de configuration ----------------------
 *  Bornes hautes, justifiees, et non des « delais de confort » :
 *   - un ACK arrive en moins de 50 ms sur tous les u-blox testes ; 250 ms
 *     laisse un facteur 5 et reste compatible avec ENF-107 (10 s au demarrage) ;
 *   - un MON-VER fait jusqu'a ~200 octets, soit 210 ms a 9600 bauds : le
 *     sondage de debit doit donc etre plus long que l'ACK ;
 *   - NAV-PVT sort a la cadence configuree (>= 10 Hz) : 1,5 s est un ordre de
 *     grandeur au-dessus ;
 *   - NAV-SAT sort a 1 Hz : 1,5 s le couvre avec de la marge. */
static const uint32_t DELAI_ACK_US     =  250000u;
static const uint32_t DELAI_SONDAGE_US =  400000u;
static const uint32_t DELAI_PVT_US     = 1500000u;
static const uint32_t DELAI_SAT_US     = 1500000u;
static const uint32_t DELAI_BASCULE_US =  120000u; /* vidange du port apres un
                                                      changement de debit */

/* Debits sondes, dans l'ordre. Le debit cible en premier (cas nominal : la
 * carte a deja ete configuree lors d'un demarrage precedent, la BBR a tenu),
 * puis 9600 qui est le defaut d'usine u-blox, puis les autres. */
static const uint32_t DEBITS_SONDES[] = { 0u, 9600u, 38400u, 57600u, 115200u,
                                          230400u, 460800u, 921600u };
static const uint8_t  NB_DEBITS_SONDES = (uint8_t)(sizeof(DEBITS_SONDES) /
                                                   sizeof(DEBITS_SONDES[0]));

/* Nombre maximal d'octets consommes par appel a alimenter().
 *  Borne la duree de la fonction sur le coeur 1 (CDC ENF-103) : a 115200 bauds
 *  il arrive au plus 11 520 octets par seconde, soit 1 152 par 100 ms. 2048
 *  laisse un facteur 1,8 sur le pire cas d'appel a 100 ms, et la boucle ne
 *  peut pas s'allonger indefiniment si le port debite en continu. */
static const size_t AIRC_GNSS_OCTETS_PAR_APPEL = 2048u;
static const size_t TAILLE_LECTURE = 256u;

/* Tampon d'emission. La plus grosse charge que NOUS construisons est le
 * VALSET de configuration de navigation : 4 octets d'en-tete + 6 cles de 4 a 6
 * octets = 40 octets. 256 laisse un facteur 6 pour les evolutions. */
static const size_t TAILLE_TX = 256u;

/* Codes d'attente internes pour pomper_jusqu_a(). */
static const uint8_t ATT_ACK    = 1u;
static const uint8_t ATT_VALGET = 2u;
static const uint8_t ATT_NAV5   = 3u;
static const uint8_t ATT_RATE   = 4u;
static const uint8_t ATT_MONVER = 5u;
static const uint8_t ATT_PVT    = 6u;
static const uint8_t ATT_SAT    = 7u;

/* Verifications a la compilation — stack.md §4 : « une trame mal dimensionnee
 * ne compile pas ». */
static_assert(AIRC_UBX_CHARGE_MAX >= PVT_LONGUEUR,
              "le tampon UBX doit contenir un NAV-PVT complet");
static_assert(AIRC_UBX_CHARGE_MAX >= (uint16_t)(SAT_ENTETE + 40u * SAT_BLOC),
              "le tampon UBX doit contenir un NAV-SAT de 40 satellites");
static_assert(AIRC_UBX_CHARGE_MAX <= 0xFFFFu,
              "la longueur UBX tient sur 16 bits");
static_assert(AIRC_GNSS_CN0_INCONNU > 64u,
              "la sentinelle C/N0 doit etre hors du domaine physique");
static_assert(sizeof(((AircGnss *)0)->cn0_moyen_dbhz) == 1u,
              "la sentinelle C/N0 doit tenir dans le champ de la trame");

/* ===========================================================================
 *  2. Petits utilitaires — entiers uniquement
 * ========================================================================= */

static inline uint16_t lire_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t lire_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline int32_t lire_i32(const uint8_t *p)
{
    return (int32_t)lire_u32(p);
}

static inline void ecrire_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void ecrire_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/* Division entiere arrondie au plus proche, symetrique autour de zero.
 *
 * ⚠️ Pourquoi ce n'est pas cosmetique : la latitude arrive en 1e-7 degre et
 * la trame la porte en 1e-6 degre. Une troncature vers zero decalerait toutes
 * les positions de l'hemisphere nord vers le sud et celles du sud vers le
 * nord, de 5,5 cm en moyenne. Ce n'est pas grand — mais c'est un BIAIS
 * systematique, et un biais ne se moyenne pas. */
static inline int64_t arrondi_div(int64_t numerateur, int64_t denominateur)
{
    if (numerateur >= 0) {
        return (numerateur + denominateur / 2) / denominateur;
    }
    return (numerateur - denominateur / 2) / denominateur;
}

/* Somme de controle UBX : Fletcher 8 bits sur classe, identifiant, longueur et
 * charge. Ni CRC ni polynome — c'est ce que le recepteur calcule, on ne
 * choisit pas. */
static void somme_controle(const uint8_t *octets, size_t n,
                           uint8_t *ck_a, uint8_t *ck_b)
{
    uint8_t a = 0u;
    uint8_t b = 0u;
    for (size_t i = 0u; i < n; ++i) {
        a = (uint8_t)(a + octets[i]);
        b = (uint8_t)(b + a);
    }
    *ck_a = a;
    *ck_b = b;
}

/* Taille de la valeur associee a une cle de configuration, deduite des bits
 * 28-30 de la cle. 0 = codage inconnu : le decodeur s'arrete au lieu de
 * deviner. */
static uint8_t taille_valeur_cle(uint32_t cle)
{
    switch ((cle >> 28) & 0x07u) {
        case 0x01u: return 1u;   /* booleen, transporte sur un octet */
        case 0x02u: return 1u;
        case 0x03u: return 2u;
        case 0x04u: return 4u;
        case 0x05u: return 8u;
        default:    return 0u;
    }
}

/* Nombre de jours entre le 1970-01-01 et une date civile gregorienne.
 * Algorithme de Howard Hinnant (days_from_civil), exact en entiers sur tout
 * le domaine utile, sans table ni boucle. Aucun flottant, aucune dependance a
 * la bibliotheque C de la cible (dont les fonctions de temps sont locales,
 * donc inutilisables pour de l'UTC). */
static int64_t jours_depuis_epoque(int32_t annee, uint32_t mois, uint32_t jour)
{
    int32_t a = annee;
    a -= (mois <= 2u) ? 1 : 0;
    const int32_t ere = ((a >= 0) ? a : (a - 399)) / 400;
    const uint32_t annee_ere = (uint32_t)(a - ere * 400);                /* 0..399 */
    const uint32_t jour_annee =
        (153u * (mois + ((mois > 2u) ? (uint32_t)-3 : 9u)) + 2u) / 5u + jour - 1u;
    const uint32_t jour_ere =
        annee_ere * 365u + annee_ere / 4u - annee_ere / 100u + jour_annee;
    return (int64_t)ere * 146097 + (int64_t)jour_ere - 719468;
}

/* ===========================================================================
 *  3. Libelles et parametres par defaut
 * ========================================================================= */

const char *gnss_libelle(EvenementGnss evenement)
{
    switch (evenement) {
        case EvenementGnss::SONDAGE_DEBIT:      return "GNSS sondage de debit";
        case EvenementGnss::MODULE_IDENTIFIE:   return "GNSS module identifie";
        case EvenementGnss::MODULE_NON_IDENTIFIE: return "GNSS muet sur tous les debits";
        case EvenementGnss::PROTOCOLE_TROP_ANCIEN: return "GNSS protocole trop ancien, pas de NAV-PVT";
        case EvenementGnss::VOIE_VALSET:        return "GNSS configuration par VALSET";
        case EvenementGnss::VOIE_HERITEE:       return "GNSS configuration par CFG heritee";
        case EvenementGnss::DEBIT_RETENU:       return "GNSS debit retenu";
        case EvenementGnss::DEBIT_INSUFFISANT:  return "GNSS debit insuffisant pour la cadence";
        case EvenementGnss::NAK_RECU:           return "GNSS message refuse (NAK)";
        case EvenementGnss::ACK_ABSENT:         return "GNSS aucun acquittement";
        case EvenementGnss::MODELE_DYN_ECRIT:   return "GNSS modele dynamique ecrit";
        case EvenementGnss::MODELE_DYN_RELU:    return "GNSS modele dynamique relu";
        case EvenementGnss::MODELE_DYN_CONFIRME: return "GNSS modele dynamique CONFIRME";
        case EvenementGnss::MODELE_DYN_NON_CONFIRME: return "GNSS modele dynamique NON CONFIRME - vitesse possiblement ecretee";
        case EvenementGnss::CADENCE_RELUE:      return "GNSS periode de mesure relue";
        case EvenementGnss::CADENCE_NON_CONFIRMEE: return "GNSS cadence non confirmee";
        case EvenementGnss::PVT_ACTIF:          return "GNSS NAV-PVT actif";
        case EvenementGnss::PVT_ABSENT:         return "GNSS aucun NAV-PVT";
        case EvenementGnss::SAT_ABSENT:         return "GNSS aucun NAV-SAT, C/N0 indisponible";
        case EvenementGnss::PPS_CONFIGUREE:     return "GNSS PPS configuree";
        case EvenementGnss::PARAMETRE_REFUSE:   return "GNSS parametre invalide";
        default:                                return "GNSS evenement inconnu";
    }
}

ParametresGnss parametres_gnss_defaut(void)
{
    ParametresGnss p;
    p.cadence_hz      = 10u;      /* CDC EF-105 */
    p.cadence_sat_hz  = 1u;       /* C/N0 : une mesure par seconde suffit */
    p.debit_bauds     = 115200u;  /* cf. calcul de debit dans configurer() */
    p.dyn_model       = AIRC_UBX_DYNMODEL_AIRBORNE4G;  /* ⚠️ CDC EF-104 */
    p.desactiver_nmea = true;
    p.periode_pps_us  = 1000000u; /* CDC EF-106 */
    p.largeur_pps_us  = 100000u;  /* 10 % de rapport cyclique : front montant
                                     net, et visible a l'oscilloscope */
    return p;
}

/* ===========================================================================
 *  4. Construction et initialisation
 * ========================================================================= */

GnssUbx::GnssUbx()
    : port_(0), horloge_(0), journal_(0), contexte_journal_(0),
      etat_(EtatAnalyseur::SYNC1), classe_(0u), ident_(0u), longueur_(0u),
      recus_(0u), ck_a_(0u), ck_b_(0u), ck_a_recu_(0u), debut_message_us_(0u),
      ack_attendu_classe_(0u), ack_attendu_ident_(0u), ack_etat_(0u),
      valget_recu_(0u), valget_cle_(0u), valget_valeur_(0u),
      nav5_recu_(0u), nav5_dyn_model_(0u), rate_recu_(0u), rate_periode_ms_(0u),
      monver_recu_(0u), pvt_vus_config_(0u), sat_vus_config_(0u),
      fix_neuf_(false), origine_run_us_(0u), dernier_octet_us_(0u),
      dernier_pvt_us_(0u), cn0_moyen_(AIRC_GNSS_CN0_INCONNU),
      cn0_horodatage_us_(0u), periode_mesure_ms_(0u),
      dyn_model_demande_(AIRC_UBX_DYNMODEL_AIRBORNE4G),
      pps_sequence_(0u), pps_capture_us_(0u), pps_compteur_(0u),
      pps_compteur_traite_(0u)
{
    memset(charge_, 0, sizeof(charge_));
    memset(&fix_, 0, sizeof(fix_));
    memset(&pps_, 0, sizeof(pps_));
    memset(&module_, 0, sizeof(module_));
    memset(&compteurs_, 0, sizeof(compteurs_));
    airc_gnss_init(&etat_plausibilite_);
}

bool GnssUbx::init(PortSerie *port, HorlogeUs horloge,
                   JournalGnss journal, void *contexte_journal)
{
    if (port == 0 || horloge == 0) {
        return false;
    }
    port_ = port;
    horloge_ = horloge;
    journal_ = journal;
    contexte_journal_ = contexte_journal;
    return true;
}

void GnssUbx::journaliser(EvenementGnss evenement, int32_t valeur)
{
    if (journal_ != 0) {
        journal_(contexte_journal_, evenement, valeur);
    }
}

void GnssUbx::definir_origine_run(uint64_t origine_us)
{
    origine_run_us_ = origine_us;
}

uint16_t GnssUbx::cadence_reelle_hz(void) const
{
    if (periode_mesure_ms_ == 0u) {
        return 0u;
    }
    /* Cadence REELLE, deduite de la periode RELUE — CDC EF-101c : le PC lit la
     * cadence au lieu de la supposer. */
    return (uint16_t)((1000u + periode_mesure_ms_ / 2u) / periode_mesure_ms_);
}

bool GnssUbx::est_muet(uint64_t maintenant_us, uint32_t silence_max_us) const
{
    if (dernier_octet_us_ == 0u) {
        return true;   /* jamais rien recu : muet, et on le dit */
    }
    return (maintenant_us - dernier_octet_us_) > (uint64_t)silence_max_us;
}

bool GnssUbx::utc_depuis_local(uint64_t t_local_us, uint64_t *utc_us) const
{
    if (!pps_.liaison_utc_valide || utc_us == 0) {
        return false;
    }
    const int64_t utc = (int64_t)t_local_us - pps_.decalage_utc_us;
    if (utc < 0) {
        return false;
    }
    *utc_us = (uint64_t)utc;
    return true;
}

/* ===========================================================================
 *  5. PPS — capture en interruption, traitement en tache
 * ========================================================================= */

void GnssUbx::sur_impulsion_pps(uint64_t t_capture_us)
{
    /* Verrou de sequence cote ecrivain. Trois ecritures et deux barrieres :
     * rien qui puisse bloquer, rien qui puisse allouer, aucune division.
     * Appelable depuis une routine d'interruption. */
    const uint32_t s = pps_sequence_.load(std::memory_order_relaxed);
    pps_sequence_.store(s + 1u, std::memory_order_relaxed);   /* impair */
    std::atomic_thread_fence(std::memory_order_release);

    pps_capture_us_ = t_capture_us;
    pps_compteur_ += 1u;

    std::atomic_thread_fence(std::memory_order_release);
    pps_sequence_.store(s + 2u, std::memory_order_relaxed);   /* pair */
}

void GnssUbx::mettre_a_jour_pps(void)
{
    uint64_t capture = 0u;
    uint32_t compteur = 0u;
    bool lu = false;

    /* Lecture du verrou de sequence, avec un nombre d'essais BORNE : sur le
     * coeur 1 une boucle non bornee est une faute, meme si elle « ne peut pas »
     * tourner longtemps. Si la lecture echoue, on ne prend AUCUNE valeur — on
     * compte l'echec et on reessaiera au prochain appel. */
    for (uint8_t essai = 0u; essai < 8u; ++essai) {
        const uint32_t s0 = pps_sequence_.load(std::memory_order_acquire);
        if ((s0 & 1u) != 0u) {
            continue;   /* ecriture en cours */
        }
        capture = pps_capture_us_;
        compteur = pps_compteur_;
        std::atomic_thread_fence(std::memory_order_acquire);
        if (pps_sequence_.load(std::memory_order_relaxed) == s0) {
            lu = true;
            break;
        }
    }

    if (!lu) {
        pps_.nb_captures_perdues += 1u;
        return;
    }
    if (compteur == pps_compteur_traite_) {
        return;   /* rien de neuf */
    }

    const uint32_t nb_nouvelles = compteur - pps_compteur_traite_;

    if (pps_.impulsion_vue) {
        if (nb_nouvelles == 1u && capture > pps_.derniere_impulsion_us) {
            const uint64_t d = capture - pps_.derniere_impulsion_us;
            if (d >= AIRC_PPS_INTERVALLE_MIN_US && d <= AIRC_PPS_INTERVALLE_MAX_US) {
                pps_.dernier_intervalle_us = (uint32_t)d;
                /* Derive de l'horloge locale vue par la PPS, en us/s. C'est la
                 * grandeur exigee par CDC EF-106 (<= 1 ms/s) : l'ecart accumule
                 * entre deux ancrages successifs de l'application affine. */
                pps_.derive_us_par_s = (int32_t)((int64_t)d - 1000000);
                int32_t absolu = pps_.derive_us_par_s;
                if (absolu < 0) { absolu = -absolu; }
                if (absolu > pps_.derive_max_abs_us_par_s) {
                    pps_.derive_max_abs_us_par_s = absolu;
                }
            } else {
                /* Front parasite ou impulsion trop ecartee. On ne « corrige »
                 * pas : on rejette et on compte (CDC ENF-306). */
                pps_.nb_intervalles_rejetes += 1u;
            }
        } else {
            /* Plusieurs impulsions depuis le dernier passage, ou horloge non
             * monotone : l'intervalle n'est pas mesurable, il n'est pas
             * invente. */
            pps_.nb_intervalles_rejetes += 1u;
        }
    }

    pps_.derniere_impulsion_us = capture;
    pps_.impulsion_vue = true;
    pps_.nb_impulsions = compteur;
    pps_compteur_traite_ = compteur;
}

/* ===========================================================================
 *  6. Analyseur UBX
 *
 *  Machine a etats octet par octet. Trois proprietes, qui sont le contrat :
 *    - aucune lecture ni ecriture hors du tampon `charge_` ;
 *    - resynchronisation seule, sans intervention, apres n'importe quelle
 *      corruption ;
 *    - tout octet entre ressort dans exactement un compteur.
 *
 *  Le recepteur peut emettre n'importe quoi au demarrage — du NMEA, une trame
 *  tronquee, du bruit a l'ancien debit. Ce n'est pas un cas exceptionnel,
 *  c'est le cas nominal des 200 premieres millisecondes.
 * ========================================================================= */

void GnssUbx::consommer_octet(uint8_t octet, uint64_t maintenant_us)
{
    switch (etat_) {

    case EtatAnalyseur::SYNC1:
        if (octet == UBX_SYNC1) {
            etat_ = EtatAnalyseur::SYNC2;
            debut_message_us_ = maintenant_us;
        } else {
            if (octet == (uint8_t)'$') {
                /* Le recepteur parle encore NMEA : ce n'est pas une erreur,
                 * c'est une information de configuration. */
                compteurs_.lignes_nmea += 1u;
            }
            compteurs_.octets_rejetes += 1u;
        }
        break;

    case EtatAnalyseur::SYNC2:
        if (octet == UBX_SYNC2) {
            etat_ = EtatAnalyseur::CLASSE;
        } else if (octet == UBX_SYNC1) {
            /* Deux 0xB5 de suite : le second est peut-etre le vrai debut.
             * Sans ce cas, une rafale de 0xB5 ferait perdre une trame sur
             * deux. */
            compteurs_.octets_rejetes += 1u;
            debut_message_us_ = maintenant_us;
        } else {
            compteurs_.octets_rejetes += 2u;
            compteurs_.resynchronisations += 1u;
            etat_ = EtatAnalyseur::SYNC1;
        }
        break;

    case EtatAnalyseur::CLASSE:
        classe_ = octet;
        ck_a_ = octet;
        ck_b_ = octet;
        etat_ = EtatAnalyseur::IDENT;
        break;

    case EtatAnalyseur::IDENT:
        ident_ = octet;
        ck_a_ = (uint8_t)(ck_a_ + octet);
        ck_b_ = (uint8_t)(ck_b_ + ck_a_);
        etat_ = EtatAnalyseur::LONGUEUR_L;
        break;

    case EtatAnalyseur::LONGUEUR_L:
        longueur_ = octet;
        ck_a_ = (uint8_t)(ck_a_ + octet);
        ck_b_ = (uint8_t)(ck_b_ + ck_a_);
        etat_ = EtatAnalyseur::LONGUEUR_H;
        break;

    case EtatAnalyseur::LONGUEUR_H:
        longueur_ = (uint16_t)(longueur_ | ((uint16_t)octet << 8));
        ck_a_ = (uint8_t)(ck_a_ + octet);
        ck_b_ = (uint8_t)(ck_b_ + ck_a_);
        if (longueur_ > AIRC_UBX_CHARGE_MAX) {
            /* Longueur au-dela de ce que NOUS activons. Deux lectures
             * possibles : message inattendu, ou octet de longueur corrompu.
             * Dans les deux cas on refuse d'AVALER les octets annonces — un
             * analyseur qui fait confiance a une longueur non verifiee se fait
             * desynchroniser par un seul octet faux. On se resynchronise
             * immediatement : au pire on perd un message, jamais le flux. */
            compteurs_.longueur_invalide += 1u;
            compteurs_.resynchronisations += 1u;
            compteurs_.octets_rejetes += 6u;
            etat_ = EtatAnalyseur::SYNC1;
        } else {
            recus_ = 0u;
            etat_ = (longueur_ == 0u) ? EtatAnalyseur::CONTROLE_A
                                      : EtatAnalyseur::CHARGE;
        }
        break;

    case EtatAnalyseur::CHARGE:
        /* recus_ < longueur_ <= AIRC_UBX_CHARGE_MAX : l'indice est borne par
         * construction, la condition est verifiee malgre tout. */
        if (recus_ < AIRC_UBX_CHARGE_MAX) {
            charge_[recus_] = octet;
        }
        recus_ = (uint16_t)(recus_ + 1u);
        ck_a_ = (uint8_t)(ck_a_ + octet);
        ck_b_ = (uint8_t)(ck_b_ + ck_a_);
        if (recus_ >= longueur_) {
            etat_ = EtatAnalyseur::CONTROLE_A;
        }
        break;

    case EtatAnalyseur::CONTROLE_A:
        ck_a_recu_ = octet;
        etat_ = EtatAnalyseur::CONTROLE_B;
        break;

    case EtatAnalyseur::CONTROLE_B:
        if (ck_a_recu_ == ck_a_ && octet == ck_b_) {
            compteurs_.messages_ok += 1u;
            traiter_message(debut_message_us_);
        } else {
            compteurs_.somme_controle_fausse += 1u;
            compteurs_.octets_rejetes += (uint32_t)longueur_ + 8u;
            compteurs_.resynchronisations += 1u;
        }
        etat_ = EtatAnalyseur::SYNC1;
        break;

    default:
        /* Etat impossible : on repart proprement plutot que de continuer dans
         * un etat inconnu. */
        compteurs_.resynchronisations += 1u;
        etat_ = EtatAnalyseur::SYNC1;
        break;
    }
}

void GnssUbx::traiter_message(uint64_t arrivee_us)
{
    if (classe_ == CL_NAV && ident_ == ID_NAV_PVT) {
        traiter_pvt(charge_, longueur_, arrivee_us);
        return;
    }
    if (classe_ == CL_NAV && ident_ == ID_NAV_SAT) {
        traiter_sat(charge_, longueur_, arrivee_us);
        return;
    }
    if (classe_ == CL_MON && ident_ == ID_MON_VER) {
        traiter_monver(charge_, longueur_);
        monver_recu_ = 1u;
        return;
    }
    if (classe_ == CL_ACK && (ident_ == ID_ACK_ACK || ident_ == ID_ACK_NAK)) {
        if (longueur_ >= 2u &&
            charge_[0] == ack_attendu_classe_ && charge_[1] == ack_attendu_ident_) {
            ack_etat_ = (ident_ == ID_ACK_ACK) ? 1u : 2u;
        }
        return;
    }
    if (classe_ == CL_CFG && ident_ == ID_CFG_VALGET) {
        /* Reponse VALGET : version(1) couche(1) position(2) puis des couples
         * cle/valeur. La taille de chaque valeur se deduit de la cle, ce qui
         * permet de sauter les cles non demandees sans jamais sortir du
         * tampon. */
        uint16_t i = 4u;
        while ((uint16_t)(i + 4u) <= longueur_) {
            const uint32_t cle = lire_u32(&charge_[i]);
            const uint8_t taille = taille_valeur_cle(cle);
            if (taille == 0u || (uint16_t)(i + 4u + taille) > longueur_) {
                break;   /* codage inconnu ou charge tronquee : on s'arrete */
            }
            if (cle == valget_cle_) {
                uint64_t v = 0u;
                for (uint8_t k = 0u; k < taille; ++k) {
                    v |= (uint64_t)charge_[i + 4u + k] << (8u * k);
                }
                valget_valeur_ = v;
                valget_recu_ = 1u;
            }
            i = (uint16_t)(i + 4u + taille);
        }
        return;
    }
    if (classe_ == CL_CFG && ident_ == ID_CFG_NAV5 && longueur_ >= NAV5_LONGUEUR) {
        nav5_dyn_model_ = charge_[2];
        nav5_recu_ = 1u;
        return;
    }
    if (classe_ == CL_CFG && ident_ == ID_CFG_RATE && longueur_ >= RATE_LONGUEUR) {
        rate_periode_ms_ = lire_u16(&charge_[0]);
        rate_recu_ = 1u;
        return;
    }

    /* Message UBX valide dont nous n'avons pas l'usage. Ce n'est pas une
     * erreur : on le compte et on continue (meme esprit qu'AIRC_TYPE_INCONNU
     * dans commun/, CDC EX-01). */
    compteurs_.classes_ignorees += 1u;
}

/* ---------------------------------------------------------------------------
 *  UBX-NAV-PVT — la trame qui porte tout ce qui compte
 * ------------------------------------------------------------------------- */
void GnssUbx::traiter_pvt(const uint8_t *charge, uint16_t longueur,
                          uint64_t arrivee_us)
{
    if (longueur < PVT_LONGUEUR) {
        /* Charge plus courte qu'attendu = autre version du protocole. On ne
         * decode PAS : lire velN a un decalage faux donnerait une vitesse
         * parfaitement formee et completement fausse. */
        compteurs_.pvt_longueur_inattendue += 1u;
        return;
    }

    compteurs_.pvt_recus += 1u;
    if (pvt_vus_config_ < 255u) { pvt_vus_config_ = (uint8_t)(pvt_vus_config_ + 1u); }

    /* Trou dans le flux : trois periodes sans PVT. Un redemarrage du recepteur
     * ressemble exactement a cela — et un recepteur qui a redemarre a perdu sa
     * configuration RAM. L'appelant DOIT alors relire le modele dynamique. */
    if (dernier_pvt_us_ != 0u && periode_mesure_ms_ != 0u) {
        const uint64_t trou = arrivee_us - dernier_pvt_us_;
        if (trou > (uint64_t)periode_mesure_ms_ * 3000u) {
            compteurs_.interruptions_flux += 1u;
        }
    }
    dernier_pvt_us_ = arrivee_us;

    uint16_t drapeaux = AIRC_Q_OK;

    const uint8_t valid    = charge[PVT_VALID];
    const uint8_t fix_type = charge[PVT_FIXTYPE];
    const uint8_t flags    = charge[PVT_FLAGS];
    const uint8_t num_sv   = charge[PVT_NUMSV];

    /* ⚠️ fixType = 3 ne suffit pas : le recepteur peut annoncer un fix 3D dont
     * il sait lui-meme qu'il ne passe pas ses propres tests (gnssFixOK = 0).
     * On conserve fixType brut dans la trame — EF-108, unite brute capteur —
     * et on signale la degradation par un drapeau, sans toucher la valeur. */
    if ((flags & PVT_FLAG_FIXOK) == 0u) {
        drapeaux |= AIRC_Q_FIX_DEGRADE;
    }

    /* --- date et heure ---------------------------------------------------- */
    const bool date_resolue =
        ((valid & (PVT_VALID_DATE | PVT_VALID_TIME | PVT_VALID_RESOL)) ==
         (PVT_VALID_DATE | PVT_VALID_TIME | PVT_VALID_RESOL));

    const uint16_t annee   = lire_u16(&charge[PVT_ANNEE]);
    const uint8_t  mois    = charge[PVT_MOIS];
    const uint8_t  jour    = charge[PVT_JOUR];
    const uint8_t  heure   = charge[PVT_HEURE];
    const uint8_t  minute  = charge[PVT_MINUTE];
    const uint8_t  seconde = charge[PVT_SECONDE];
    const int32_t  nano    = lire_i32(&charge[PVT_NANO]);

    /* Bornes de domaine, pas de statistique : ces valeurs sont des index de
     * calendrier, pas des mesures. */
    const bool date_plausible =
        date_resolue &&
        annee >= 2000u && annee <= 2100u &&
        mois >= 1u && mois <= 12u &&
        jour >= 1u && jour <= 31u &&
        heure < 24u && minute < 60u && seconde < 61u &&
        nano > -1000000000 && nano < 1000000000;

    uint64_t utc_seconde_us = 0u;   /* frontiere de seconde UTC, = front PPS */
    uint64_t utc_epoque_us  = 0u;   /* instant exact de l'epoque de navigation */

    if (date_plausible) {
        const int64_t jours = jours_depuis_epoque((int32_t)annee, mois, jour);
        const int64_t secondes = jours * 86400 +
                                 (int64_t)heure * 3600 +
                                 (int64_t)minute * 60 +
                                 (int64_t)seconde;
        if (secondes > 0) {
            utc_seconde_us = (uint64_t)secondes * 1000000u;
            const int64_t frac_us = arrondi_div((int64_t)nano, 1000);
            const int64_t epoque = (int64_t)utc_seconde_us + frac_us;
            utc_epoque_us = (epoque > 0) ? (uint64_t)epoque : 0u;
        }
    }

    /* --- ancrage de l'application affine locale <-> UTC (CDC EF-106) -------
     * Condition d'ancrage : l'epoque de navigation tombe sur la frontiere de
     * seconde (|nano| < 25 ms), et une impulsion PPS recente existe. La PPS
     * est alignee sur la frontiere de seconde UTC (CFG-TP timegrid = UTC), pas
     * sur l'epoque : c'est donc utc_seconde_us, sans la fraction, qui lui
     * correspond.
     *
     * 25 ms est la tolerance d'appariement, pas une tolerance de mesure : elle
     * sert seulement a reconnaitre l'epoque « ronde » parmi les 10 epoques de
     * la seconde, qui sont espacees de 100 ms. Le facteur 4 est confortable.
     *
     * 500 ms d'age maximal pour l'impulsion : au-dela on ne saurait plus dire
     * a quelle seconde elle appartient, et un ancrage decale d'une seconde
     * entiere serait invisible dans les donnees. */
    if (date_plausible && pps_.impulsion_vue &&
        nano > -25000000 && nano < 25000000 &&
        arrivee_us >= pps_.derniere_impulsion_us &&
        (arrivee_us - pps_.derniere_impulsion_us) < 500000u) {

        const int64_t nouveau_decalage =
            (int64_t)pps_.derniere_impulsion_us - (int64_t)utc_seconde_us;

        pps_.decalage_utc_us = nouveau_decalage;
        pps_.liaison_utc_valide = true;
        pps_.nb_liaisons += 1u;
        pps_.derniere_liaison_us = pps_.derniere_impulsion_us;
    }

    /* --- horodatage de l'echantillon --------------------------------------
     * Preference stricte a l'instant de l'EPOQUE de navigation, reconstitue
     * par l'application affine. L'instant d'ARRIVEE est le meme evenement
     * retarde du temps de calcul du recepteur et du temps de transmission —
     * de 20 a 120 ms, soit 2 a 12 m a 97 m/s. Un horodatage d'arrivee presente
     * comme un horodatage de mesure est une erreur de position de plusieurs
     * metres qui ne se voit nulle part.
     *
     * Quand l'epoque n'est pas reconstituable, on retombe sur l'arrivee et on
     * LE DIT (AIRC_Q_DEFAUT_TEMPOREL) : le PC saura que cette voie n'est pas
     * disciplinee. CDC ENF-306, aucune substitution silencieuse. */
    uint64_t t_echantillon_us = arrivee_us;
    bool horodatage_discipline = false;

    if (date_plausible && pps_.liaison_utc_valide && utc_epoque_us != 0u) {
        const int64_t local = (int64_t)utc_epoque_us + pps_.decalage_utc_us;
        if (local > 0) {
            const uint64_t candidat = (uint64_t)local;
            /* Garde-fou : l'epoque precede toujours son arrivee, et de moins
             * d'une seconde. Au-dela, l'ancrage est faux (impulsion manquee,
             * seconde intercalaire mal appariee) — on ne s'en sert pas. */
            if (candidat <= arrivee_us && (arrivee_us - candidat) < 1000000u) {
                t_echantillon_us = candidat;
                horodatage_discipline = true;
            }
        }
    }
    if (!horodatage_discipline) {
        drapeaux |= AIRC_Q_DEFAUT_TEMPOREL;
    }

    /* --- construction de la trame ------------------------------------------ */
    AircGnss g;
    memset(&g, 0, sizeof(g));

    int64_t relatif = (int64_t)t_echantillon_us - (int64_t)origine_run_us_;
    if (relatif < 0) {
        /* Echantillon anterieur a l'origine de run declaree. On ne fabrique
         * pas un t0 de 0 en silence : on le borne et on le signale. */
        relatif = 0;
        drapeaux |= AIRC_Q_DEFAUT_TEMPOREL;
    }
    g.t0_us = (uint32_t)((uint64_t)relatif & 0xFFFFFFFFu);

    /* Position. ⚠️ Le recepteur donne 1e-7 degre, la trame porte 1e-6 degre :
     * la conversion PERD un chiffre, soit 11,1 cm de quantification. C'est un
     * facteur 13 sous l'incertitude GNSS reelle (~1,5 m, CDC §2.9.3), donc
     * sans consequence sur l'exploitation — mais c'est une perte, elle est
     * documentee, et l'arrondi est symetrique pour ne pas introduire de biais. */
    g.latitude_udeg  = (int32_t)arrondi_div((int64_t)lire_i32(&charge[PVT_LAT]), 10);
    g.longitude_udeg = (int32_t)arrondi_div((int64_t)lire_i32(&charge[PVT_LON]), 10);

    /* Altitude au-dessus du geoide (hMSL) plutot qu'au-dessus de l'ellipsoide :
     * c'est celle qui se compare a l'altitude barometrique du BME280 et a
     * l'altitude de reference du fichier de terrain (CDC EF-902). */
    g.altitude_mm = lire_i32(&charge[PVT_HMSL]);

    /* Vitesse Doppler 3D — l'ancre du systeme (CDC EF-603).
     * Deja en NED millimetre par seconde, exactement la convention du projet
     * (x Nord, y Est, z VERS LE BAS). Aucune transformation, aucun filtrage :
     * c'est la donnee brute du recepteur (CDC ENF-301). */
    g.vitesse_nord_mms = lire_i32(&charge[PVT_VELN]);
    g.vitesse_est_mms  = lire_i32(&charge[PVT_VELE]);
    g.vitesse_bas_mms  = lire_i32(&charge[PVT_VELD]);

    /* Route sol : 1e-5 deg -> 1e-3 deg, ramenee dans [0, 360000[ car le champ
     * de la trame n'est pas signe. */
    {
        int64_t route = arrondi_div((int64_t)lire_i32(&charge[PVT_HEADMOT]), 100);
        route %= 360000;
        if (route < 0) { route += 360000; }
        g.route_mdeg = (uint32_t)route;
    }

    /* Precisions estimees. Le champ de trame est sur 16 bits : au-dela on
     * SATURE et on le signale. Une precision de 655 m n'est de toute facon
     * plus une precision, c'est un aveu — le drapeau de fix degrade est le
     * bon message. */
    {
        const uint32_t h_acc_mm = lire_u32(&charge[PVT_HACC]);
        const uint32_t h_acc_cm = (h_acc_mm + 5u) / 10u;
        if (h_acc_cm >= 65535u) {
            g.precision_horiz_cm = 65535u;
            drapeaux |= AIRC_Q_FIX_DEGRADE;
        } else {
            g.precision_horiz_cm = (uint16_t)h_acc_cm;
        }

        const uint32_t s_acc = lire_u32(&charge[PVT_SACC]);
        if (s_acc >= 65535u) {
            g.precision_vit_mms = 65535u;
            drapeaux |= AIRC_Q_FIX_DEGRADE;
        } else {
            g.precision_vit_mms = (uint16_t)s_acc;
        }
    }

    g.nb_satellites = num_sv;
    g.type_fix      = fix_type;

    /* C/N0 moyen — CDC EF-615. Source : le dernier UBX-NAV-SAT.
     * Perime = inconnu. Un C/N0 vieux de plusieurs secondes presente comme
     * courant fausserait exactement la question a laquelle il doit repondre :
     * « le GNSS decroche-t-il a cause de l'electronique ou de la geometrie ? » */
    if (cn0_horodatage_us_ != 0u &&
        arrivee_us >= cn0_horodatage_us_ &&
        (arrivee_us - cn0_horodatage_us_) <= AIRC_GNSS_CN0_AGE_MAX_US) {
        g.cn0_moyen_dbhz = cn0_moyen_;
    } else {
        g.cn0_moyen_dbhz = AIRC_GNSS_CN0_INCONNU;
    }

    /* Plausibilite niveau 1, code partage bord/sol/PC/fuzzer (CDC robustesse
     * §3). Il n'ecrit aucune valeur, il rend des drapeaux. */
    drapeaux |= airc_verifier_gnss(&g, &etat_plausibilite_);
    g.drapeaux_qualite = drapeaux;

    if (fix_neuf_) {
        /* Le consommateur n'a pas releve le fix precedent. On garde le PLUS
         * RECENT et on compte la perte : un log qui saute un fix doit le dire
         * (CDC EF-207, ENF-306). */
        compteurs_.pvt_perdus += 1u;
    }
    fix_ = g;
    fix_neuf_ = true;
}

/* ---------------------------------------------------------------------------
 *  UBX-NAV-SAT — la source du C/N0 moyen (CDC EF-615)
 *
 *  ⚠️ Definition retenue : moyenne sur les satellites UTILISES DANS LA
 *  SOLUTION, c'est-a-dire exactement la population que compte numSV dans
 *  NAV-PVT. Le couple (nb_satellites, cn0_moyen) est ainsi coherent : les deux
 *  parlent du meme ensemble.
 *
 *  Le biais connu de cette definition est ecrit ici pour qu'il ne se
 *  redecouvre pas a l'analyse : quand un satellite faible cesse d'etre
 *  utilise, la moyenne MONTE alors que la situation se DEGRADE. C'est pourquoi
 *  la covariable ne s'interprete jamais seule — elle se lit avec le nombre de
 *  satellites et la precision estimee, qui bougent en sens inverse.
 * ------------------------------------------------------------------------- */
void GnssUbx::traiter_sat(const uint8_t *charge, uint16_t longueur,
                          uint64_t arrivee_us)
{
    if (longueur < SAT_ENTETE) {
        compteurs_.sat_tronques += 1u;
        return;
    }
    compteurs_.sat_recus += 1u;
    if (sat_vus_config_ < 255u) { sat_vus_config_ = (uint8_t)(sat_vus_config_ + 1u); }

    uint16_t nb_annonces = charge[5];
    const uint16_t nb_tenables = (uint16_t)((longueur - SAT_ENTETE) / SAT_BLOC);
    if (nb_annonces > nb_tenables) {
        /* Charge plus courte que ce qu'elle annonce : on n'utilise que ce qui
         * est reellement present, et on le compte. */
        compteurs_.sat_tronques += 1u;
        nb_annonces = nb_tenables;
    }

    uint32_t somme = 0u;
    uint16_t nb_utilises = 0u;

    for (uint16_t i = 0u; i < nb_annonces; ++i) {
        const uint16_t base = (uint16_t)(SAT_ENTETE + i * SAT_BLOC);
        const uint8_t  cn0 = charge[base + 2u];
        const uint32_t drapeaux_sat = lire_u32(&charge[base + 8u]);
        const bool utilise = ((drapeaux_sat & 0x00000008u) != 0u);  /* svUsed */
        if (utilise) {
            somme += cn0;
            nb_utilises = (uint16_t)(nb_utilises + 1u);
        }
    }

    if (nb_utilises == 0u) {
        /* Aucun satellite dans la solution : il n'y a pas de moyenne a
         * publier. On ne publie pas 0 dBHz, qui serait une mesure. */
        cn0_moyen_ = AIRC_GNSS_CN0_INCONNU;
    } else {
        uint32_t moyenne = (somme + nb_utilises / 2u) / nb_utilises;
        if (moyenne > 254u) { moyenne = 254u; }   /* 255 est la sentinelle */
        cn0_moyen_ = (uint8_t)moyenne;
    }
    cn0_horodatage_us_ = arrivee_us;
}

/* ---------------------------------------------------------------------------
 *  UBX-MON-VER — identification du module
 * ------------------------------------------------------------------------- */

/* Copie bornee d'un champ de caracteres UBX vers une chaine terminee.
 * Les champs UBX sont completes par des zeros mais rien ne le garantit sur un
 * message corrompu : on s'arrete au premier zero OU a la taille du champ, et
 * on termine toujours. */
static void copier_champ(char *dest, size_t taille_dest,
                         const uint8_t *source, size_t taille_source)
{
    size_t n = (taille_source < (taille_dest - 1u)) ? taille_source
                                                    : (taille_dest - 1u);
    size_t i = 0u;
    for (; i < n; ++i) {
        const uint8_t c = source[i];
        if (c == 0u) { break; }
        /* On ne recopie que de l'ASCII imprimable : une chaine issue d'un
         * message corrompu ne doit pas pouvoir contenir n'importe quoi. */
        dest[i] = (c >= 0x20u && c < 0x7Fu) ? (char)c : '?';
    }
    dest[i] = '\0';
}

/* Cherche « PROTVER » dans une extension et rend la version x100.
 * Accepte « PROTVER=34.10 » et « PROTVER 18.00 ». Rend 0 si absente. */
static uint16_t extraire_protver(const char *extension)
{
    static const char motif[] = "PROTVER";
    size_t i = 0u;
    while (extension[i] != '\0') {
        size_t k = 0u;
        while (motif[k] != '\0' && extension[i + k] == motif[k]) { ++k; }
        if (motif[k] == '\0') {
            size_t j = i + k;
            while (extension[j] == '=' || extension[j] == ' ') { ++j; }
            uint32_t entier = 0u;
            uint8_t nb_chiffres = 0u;
            while (extension[j] >= '0' && extension[j] <= '9' && nb_chiffres < 3u) {
                entier = entier * 10u + (uint32_t)(extension[j] - '0');
                ++j; ++nb_chiffres;
            }
            uint32_t centiemes = 0u;
            if (extension[j] == '.') {
                ++j;
                uint8_t nb_dec = 0u;
                while (extension[j] >= '0' && extension[j] <= '9' && nb_dec < 2u) {
                    centiemes = centiemes * 10u + (uint32_t)(extension[j] - '0');
                    ++j; ++nb_dec;
                }
                if (nb_dec == 1u) { centiemes *= 10u; }
            }
            const uint32_t total = entier * 100u + centiemes;
            return (total > 0xFFFFu) ? 0xFFFFu : (uint16_t)total;
        }
        ++i;
    }
    return 0u;
}

void GnssUbx::traiter_monver(const uint8_t *charge, uint16_t longueur)
{
    if (longueur < MONVER_BASE) {
        return;
    }
    copier_champ(module_.version_logicielle, sizeof(module_.version_logicielle),
                 &charge[0], 30u);
    copier_champ(module_.version_materielle, sizeof(module_.version_materielle),
                 &charge[30], 10u);
    module_.identifie = true;

    /* Extensions : blocs de 30 caracteres. On y cherche PROTVER et MOD.
     * Le nombre d'extensions est deduit de la longueur reelle, jamais suppose. */
    const uint16_t nb_ext = (uint16_t)((longueur - MONVER_BASE) / MONVER_EXT);
    char tampon[MONVER_EXT + 1u];
    for (uint16_t e = 0u; e < nb_ext; ++e) {
        const uint16_t base = (uint16_t)(MONVER_BASE + e * MONVER_EXT);
        copier_champ(tampon, sizeof(tampon), &charge[base], MONVER_EXT);

        const uint16_t protver = extraire_protver(tampon);
        if (protver != 0u) {
            module_.protocole_x100 = protver;
        }
        if (tampon[0] == 'M' && tampon[1] == 'O' && tampon[2] == 'D' &&
            (tampon[3] == '=' || tampon[3] == ' ')) {
            copier_champ(module_.modele, sizeof(module_.modele),
                         (const uint8_t *)&tampon[4], MONVER_EXT - 4u);
        }
    }
}

/* ===========================================================================
 *  7. Boucle d'alimentation — chemin d'acquisition (contexte ①)
 * ========================================================================= */

void GnssUbx::alimenter(void)
{
    if (port_ == 0 || horloge_ == 0) {
        return;
    }

    /* La PPS d'abord : l'ancrage doit etre a jour AVANT que le NAV-PVT de la
     * seconde en cours ne soit decode. */
    mettre_a_jour_pps();

    uint8_t tampon[TAILLE_LECTURE];
    size_t total = 0u;

    while (total < AIRC_GNSS_OCTETS_PAR_APPEL) {
        const int n = port_->lire(tampon, TAILLE_LECTURE);
        if (n <= 0) {
            break;   /* plus rien a lire, ou erreur de bus */
        }
        const uint64_t maintenant = horloge_();
        dernier_octet_us_ = maintenant;
        compteurs_.octets_lus += (uint32_t)n;
        for (int i = 0; i < n; ++i) {
            consommer_octet(tampon[i], maintenant);
        }
        total += (size_t)n;
    }
}

bool GnssUbx::prendre_fix(AircGnss *sortie)
{
    if (sortie == 0 || !fix_neuf_) {
        return false;
    }
    *sortie = fix_;
    fix_neuf_ = false;
    return true;
}

/* ===========================================================================
 *  8. Emission et attentes — contexte ② uniquement
 * ========================================================================= */

bool GnssUbx::envoyer(uint8_t classe, uint8_t ident,
                      const uint8_t *charge, uint16_t longueur)
{
    if (port_ == 0) { return false; }
    if ((size_t)longueur + 8u > TAILLE_TX) { return false; }

    uint8_t trame[TAILLE_TX];
    trame[0] = UBX_SYNC1;
    trame[1] = UBX_SYNC2;
    trame[2] = classe;
    trame[3] = ident;
    ecrire_u16(&trame[4], longueur);
    if (longueur > 0u && charge != 0) {
        memcpy(&trame[6], charge, longueur);
    }
    uint8_t ck_a = 0u;
    uint8_t ck_b = 0u;
    somme_controle(&trame[2], (size_t)longueur + 4u, &ck_a, &ck_b);
    trame[6u + longueur] = ck_a;
    trame[7u + longueur] = ck_b;

    const size_t total = (size_t)longueur + 8u;
    return port_->ecrire(trame, total) == (int)total;
}

void GnssUbx::patienter(uint32_t duree_us)
{
    /* Attente active. Acceptable ICI et nulle part ailleurs : la configuration
     * s'execute au demarrage, dans le contexte ② (coeur 0), avant toute
     * acquisition. Aucun appel de ce fichier ne patiente dans le chemin temps
     * reel. */
    const uint64_t fin = horloge_() + duree_us;
    while (horloge_() < fin) {
        alimenter();
    }
}

bool GnssUbx::pomper_jusqu_a(uint32_t delai_max_us, uint8_t attente)
{
    const uint64_t fin = horloge_() + delai_max_us;
    while (horloge_() < fin) {
        alimenter();
        switch (attente) {
            case ATT_ACK:    if (ack_etat_ != 0u)    { return ack_etat_ == 1u; } break;
            case ATT_VALGET: if (valget_recu_ != 0u) { return true; } break;
            case ATT_NAV5:   if (nav5_recu_ != 0u)   { return true; } break;
            case ATT_RATE:   if (rate_recu_ != 0u)   { return true; } break;
            case ATT_MONVER: if (monver_recu_ != 0u) { return true; } break;
            case ATT_PVT:    if (pvt_vus_config_ != 0u) { return true; } break;
            case ATT_SAT:    if (sat_vus_config_ != 0u) { return true; } break;
            default: return false;
        }
    }
    return false;
}

bool GnssUbx::envoyer_et_attendre_ack(uint8_t classe, uint8_t ident,
                                      const uint8_t *charge, uint16_t longueur,
                                      uint32_t delai_max_us)
{
    ack_attendu_classe_ = classe;
    ack_attendu_ident_ = ident;
    ack_etat_ = 0u;
    if (!envoyer(classe, ident, charge, longueur)) {
        return false;
    }
    const bool acquitte = pomper_jusqu_a(delai_max_us, ATT_ACK);

    /* ⚠️ Un ACK dit « message bien forme et accepte ». Il ne dit PAS « le
     * reglage est en vigueur ». C'est pour cela que toute la sequence se
     * termine par une relecture (CDC EF-104). */
    if (!acquitte) {
        if (ack_etat_ == 2u) {
            journaliser(EvenementGnss::NAK_RECU,
                        (int32_t)(((uint32_t)classe << 8) | ident));
        } else {
            journaliser(EvenementGnss::ACK_ABSENT,
                        (int32_t)(((uint32_t)classe << 8) | ident));
        }
    }
    return acquitte;
}

/* ===========================================================================
 *  9. Sondage de debit et identification
 * ========================================================================= */

bool GnssUbx::sonder_debit(uint32_t bauds, uint32_t delai_max_us)
{
    if (!port_->regler_debit(bauds)) {
        return false;
    }
    port_->vider_reception();
    /* L'analyseur peut etre au milieu d'un message recu a l'ancien debit :
     * on le remet a zero, sinon il attendrait une somme de controle qui
     * n'arrivera jamais. */
    etat_ = EtatAnalyseur::SYNC1;
    monver_recu_ = 0u;

    if (!envoyer(CL_MON, ID_MON_VER, 0, 0u)) {
        return false;
    }
    return pomper_jusqu_a(delai_max_us, ATT_MONVER);
}

bool GnssUbx::identifier_module(const ParametresGnss &p, ResultatConfigGnss *r)
{
    for (uint8_t i = 0u; i < NB_DEBITS_SONDES; ++i) {
        /* La premiere entree de la table vaut 0 : c'est le debit CIBLE, qui
         * n'est connu qu'a l'execution. Le cas nominal est qu'il reponde du
         * premier coup, parce que la configuration precedente a tenu en BBR. */
        const uint32_t bauds = (DEBITS_SONDES[i] == 0u) ? p.debit_bauds
                                                        : DEBITS_SONDES[i];
        if (i > 0u && bauds == p.debit_bauds) {
            continue;   /* deja sonde */
        }
        journaliser(EvenementGnss::SONDAGE_DEBIT, (int32_t)bauds);
        if (sonder_debit(bauds, DELAI_SONDAGE_US)) {
            r->recepteur_repond = true;
            r->debit_bauds = bauds;
            journaliser(EvenementGnss::MODULE_IDENTIFIE,
                        (int32_t)module_.protocole_x100);
            return true;
        }
    }
    journaliser(EvenementGnss::MODULE_NON_IDENTIFIE, (int32_t)NB_DEBITS_SONDES);
    return false;
}

/* ===========================================================================
 *  10. Voie « interface de configuration » — generations 9 et 10
 * ========================================================================= */

/* En-tete d'une charge VALSET : version, couches, deux octets reserves.
 * Ecrit integralement a chaque groupe — un en-tete « herite » du groupe
 * precedent est le genre de dependance implicite qui survit a une relecture et
 * casse a la premiere reorganisation. */
static size_t entete_valset(uint8_t *tampon)
{
    tampon[0] = 0u;                /* version de la requete */
    tampon[1] = VALSET_COUCHES;
    tampon[2] = 0u;
    tampon[3] = 0u;
    return 4u;
}

/* Ajoute une cle et sa valeur dans une charge VALSET. Retourne false si le
 * tampon deborderait ou si le codage de taille de la cle est inconnu. */
static bool ajouter_cle(uint8_t *tampon, size_t taille_tampon, size_t *n,
                        uint32_t cle, uint64_t valeur)
{
    const uint8_t taille = taille_valeur_cle(cle);
    if (taille == 0u || (*n + 4u + taille) > taille_tampon) {
        return false;
    }
    ecrire_u32(&tampon[*n], cle);
    for (uint8_t k = 0u; k < taille; ++k) {
        tampon[*n + 4u + k] = (uint8_t)((valeur >> (8u * k)) & 0xFFu);
    }
    *n += 4u + taille;
    return true;
}

bool GnssUbx::relire_valget(uint32_t cle, uint64_t *valeur, uint32_t delai_max_us)
{
    uint8_t charge[8];
    charge[0] = 0u;                    /* version de la requete */
    charge[1] = VALGET_COUCHE_RAM;     /* on relit ce qui est EN VIGUEUR */
    ecrire_u16(&charge[2], 0u);        /* position */
    ecrire_u32(&charge[4], cle);

    valget_recu_ = 0u;
    valget_cle_ = cle;
    valget_valeur_ = 0u;

    if (!envoyer(CL_CFG, ID_CFG_VALGET, charge, sizeof(charge))) {
        return false;
    }
    if (!pomper_jusqu_a(delai_max_us, ATT_VALGET)) {
        return false;
    }
    if (valeur != 0) { *valeur = valget_valeur_; }
    return true;
}

bool GnssUbx::configurer_valset(const ParametresGnss &p, ResultatConfigGnss *r)
{
    uint8_t charge[TAILLE_TX];
    size_t n;

    /* --- groupe 1 : protocoles du port ------------------------------------
     * Fait AVANT le changement de debit, tant que la communication est sure. */
    n = entete_valset(charge);
    bool ok = true;
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_UART1IN_UBX, 1u);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_UART1OUT_UBX, 1u);
    if (p.desactiver_nmea) {
        ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_UART1IN_NMEA, 0u);
        ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_UART1OUT_NMEA, 0u);
    }
    if (!ok) { return false; }
    if (!envoyer_et_attendre_ack(CL_CFG, ID_CFG_VALSET, charge,
                                 (uint16_t)n, DELAI_ACK_US)) {
        r->nb_ack_absents = (uint8_t)(r->nb_ack_absents + 1u);
    }

    /* --- groupe 2 : le debit, isole ---------------------------------------
     * ⚠️ L'acquittement de ce message part au NOUVEAU debit sur certains
     * micrologiciels et a l'ancien sur d'autres. On ne l'attend donc pas : on
     * bascule le port hote, puis on RE-SONDE. C'est la preuve de
     * communication qui fait foi, pas un ACK ambigu. */
    if (r->debit_bauds != p.debit_bauds) {
        n = entete_valset(charge);
        if (ajouter_cle(charge, sizeof(charge), &n,
                        CLE_UART1_BAUDRATE, p.debit_bauds)) {
            (void)envoyer(CL_CFG, ID_CFG_VALSET, charge, (uint16_t)n);
            patienter(DELAI_BASCULE_US);
            const uint32_t ancien = r->debit_bauds;
            if (sonder_debit(p.debit_bauds, DELAI_SONDAGE_US)) {
                r->debit_bauds = p.debit_bauds;
            } else if (sonder_debit(ancien, DELAI_SONDAGE_US)) {
                /* Le changement n'a pas pris. On continue a l'ancien debit —
                 * en le DISANT, et le controle de debit ci-dessous dira si la
                 * cadence demandee y tient. */
                r->debit_bauds = ancien;
            } else {
                return false;   /* plus personne au bout du fil */
            }
        }
    }
    journaliser(EvenementGnss::DEBIT_RETENU, (int32_t)r->debit_bauds);

    /* --- groupe 3 : navigation, cadence, messages -------------------------- */
    const uint16_t periode_ms = (uint16_t)((1000u + p.cadence_hz / 2u) / p.cadence_hz);
    uint32_t diviseur_sat = (p.cadence_sat_hz == 0u)
                              ? 0u
                              : (uint32_t)((p.cadence_hz + p.cadence_sat_hz / 2u) /
                                           p.cadence_sat_hz);
    if (diviseur_sat > 255u) { diviseur_sat = 255u; }

    n = entete_valset(charge);
    ok = true;
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_RATE_MEAS, periode_ms);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_RATE_NAV, 1u);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_RATE_TIMEREF, 0u); /* UTC */
    ok = ok && ajouter_cle(charge, sizeof(charge), &n,
                           CLE_NAVSPG_DYNMODEL, p.dyn_model);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_MSGOUT_PVT_UART1, 1u);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n,
                           CLE_MSGOUT_SAT_UART1, diviseur_sat);
    if (!ok) { return false; }
    if (envoyer_et_attendre_ack(CL_CFG, ID_CFG_VALSET, charge,
                                (uint16_t)n, DELAI_ACK_US)) {
        r->modele_dyn_ecrit = true;
        journaliser(EvenementGnss::MODELE_DYN_ECRIT, (int32_t)p.dyn_model);
    } else {
        r->nb_nak = (uint8_t)(r->nb_nak + 1u);
    }

    /* --- groupe 4 : impulsion par seconde ---------------------------------- */
    n = entete_valset(charge);
    ok = true;
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_TP_PULSE_DEF, 0u);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_TP_LEN_DEF, 0u);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n,
                           CLE_TP_PERIOD_TP1, p.periode_pps_us);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n,
                           CLE_TP_PERIOD_LOCK, p.periode_pps_us);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n,
                           CLE_TP_LEN_TP1, p.largeur_pps_us);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n,
                           CLE_TP_LEN_LOCK, p.largeur_pps_us);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_TP_TP1_ENA, 1u);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_TP_USE_LOCKED, 1u);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_TP_ALIGN_TOW, 1u);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_TP_POL, 1u);
    ok = ok && ajouter_cle(charge, sizeof(charge), &n, CLE_TP_TIMEGRID, 0u); /* UTC */
    if (ok && envoyer_et_attendre_ack(CL_CFG, ID_CFG_VALSET, charge,
                                      (uint16_t)n, DELAI_ACK_US)) {
        r->pps_configuree = true;
        journaliser(EvenementGnss::PPS_CONFIGUREE, (int32_t)p.periode_pps_us);
    } else {
        r->nb_nak = (uint8_t)(r->nb_nak + 1u);
    }

    /* --- RELECTURE — c'est ici que EF-104 se joue -------------------------- */
    uint64_t valeur = 0u;
    if (relire_valget(CLE_NAVSPG_DYNMODEL, &valeur, DELAI_ACK_US)) {
        r->modele_dyn_relu = true;
        r->modele_dyn_valeur = (uint8_t)(valeur & 0xFFu);
    }
    if (relire_valget(CLE_RATE_MEAS, &valeur, DELAI_ACK_US)) {
        r->cadence_relue = true;
        r->periode_mesure_ms = (uint16_t)(valeur & 0xFFFFu);
    }
    return true;
}

/* ===========================================================================
 *  11. Voie heritee — UBX-CFG-*, generations 7 et 8
 * ========================================================================= */

bool GnssUbx::relire_nav5(uint8_t *dyn_model, uint32_t delai_max_us)
{
    nav5_recu_ = 0u;
    if (!envoyer(CL_CFG, ID_CFG_NAV5, 0, 0u)) {   /* charge vide = interrogation */
        return false;
    }
    if (!pomper_jusqu_a(delai_max_us, ATT_NAV5)) {
        return false;
    }
    if (dyn_model != 0) { *dyn_model = nav5_dyn_model_; }
    return true;
}

bool GnssUbx::relire_rate(uint16_t *periode_ms, uint32_t delai_max_us)
{
    rate_recu_ = 0u;
    if (!envoyer(CL_CFG, ID_CFG_RATE, 0, 0u)) {
        return false;
    }
    if (!pomper_jusqu_a(delai_max_us, ATT_RATE)) {
        return false;
    }
    if (periode_ms != 0) { *periode_ms = rate_periode_ms_; }
    return true;
}

bool GnssUbx::configurer_heritee(const ParametresGnss &p, ResultatConfigGnss *r)
{
    uint8_t charge[36];

    /* --- port : protocoles et debit ---------------------------------------- */
    if (r->debit_bauds != p.debit_bauds) {
        memset(charge, 0, 20u);
        charge[0] = 1u;                       /* portID = UART1 */
        ecrire_u32(&charge[4], 0x000008D0u);  /* 8 bits, sans parite, 1 stop */
        ecrire_u32(&charge[8], p.debit_bauds);
        ecrire_u16(&charge[12], p.desactiver_nmea ? 0x0001u : 0x0003u); /* entree */
        ecrire_u16(&charge[14], p.desactiver_nmea ? 0x0001u : 0x0003u); /* sortie */
        (void)envoyer(CL_CFG, ID_CFG_PRT, charge, 20u);
        patienter(DELAI_BASCULE_US);
        const uint32_t ancien = r->debit_bauds;
        if (sonder_debit(p.debit_bauds, DELAI_SONDAGE_US)) {
            r->debit_bauds = p.debit_bauds;
        } else if (sonder_debit(ancien, DELAI_SONDAGE_US)) {
            r->debit_bauds = ancien;
        } else {
            return false;
        }
    }
    journaliser(EvenementGnss::DEBIT_RETENU, (int32_t)r->debit_bauds);

    /* --- cadence ----------------------------------------------------------- */
    const uint16_t periode_ms = (uint16_t)((1000u + p.cadence_hz / 2u) / p.cadence_hz);
    memset(charge, 0, 6u);
    ecrire_u16(&charge[0], periode_ms);
    ecrire_u16(&charge[2], 1u);      /* un cycle de navigation par mesure */
    ecrire_u16(&charge[4], 1u);      /* reference de temps : GPS */
    if (!envoyer_et_attendre_ack(CL_CFG, ID_CFG_RATE, charge, 6u, DELAI_ACK_US)) {
        r->nb_nak = (uint8_t)(r->nb_nak + 1u);
    }

    /* --- modele dynamique — ⚠️ CDC EF-104 ---------------------------------- */
    memset(charge, 0, NAV5_LONGUEUR);
    ecrire_u16(&charge[0], 0x0001u);   /* masque : seul le modele dynamique */
    charge[2] = p.dyn_model;
    if (envoyer_et_attendre_ack(CL_CFG, ID_CFG_NAV5, charge,
                                NAV5_LONGUEUR, DELAI_ACK_US)) {
        r->modele_dyn_ecrit = true;
        journaliser(EvenementGnss::MODELE_DYN_ECRIT, (int32_t)p.dyn_model);
    } else {
        r->nb_nak = (uint8_t)(r->nb_nak + 1u);
    }

    /* --- messages actifs --------------------------------------------------- */
    uint32_t diviseur_sat = (p.cadence_sat_hz == 0u)
                              ? 0u
                              : (uint32_t)((p.cadence_hz + p.cadence_sat_hz / 2u) /
                                           p.cadence_sat_hz);
    if (diviseur_sat > 255u) { diviseur_sat = 255u; }

    charge[0] = CL_NAV; charge[1] = ID_NAV_PVT; charge[2] = 1u;
    if (!envoyer_et_attendre_ack(CL_CFG, ID_CFG_MSG, charge, 3u, DELAI_ACK_US)) {
        r->nb_nak = (uint8_t)(r->nb_nak + 1u);
    }
    charge[0] = CL_NAV; charge[1] = ID_NAV_SAT; charge[2] = (uint8_t)diviseur_sat;
    if (!envoyer_et_attendre_ack(CL_CFG, ID_CFG_MSG, charge, 3u, DELAI_ACK_US)) {
        r->nb_nak = (uint8_t)(r->nb_nak + 1u);
    }

    /* --- impulsion par seconde (CFG-TP5) ----------------------------------- */
    memset(charge, 0, 32u);
    charge[0] = 0u;    /* tpIdx = TIMEPULSE 1 */
    charge[1] = 1u;    /* version */
    ecrire_u32(&charge[8],  p.periode_pps_us);
    ecrire_u32(&charge[12], p.periode_pps_us);
    ecrire_u32(&charge[16], p.largeur_pps_us);
    ecrire_u32(&charge[20], p.largeur_pps_us);
    /* actif | cale sur la frequence GNSS | jeu « verrouille » distinct |
     * duree en microsecondes | aligne sur le tour d'heure | front montant |
     * grille UTC (bits de grille a 0). */
    ecrire_u32(&charge[28], 0x00000077u);
    if (envoyer_et_attendre_ack(CL_CFG, ID_CFG_TP5, charge, 32u, DELAI_ACK_US)) {
        r->pps_configuree = true;
        journaliser(EvenementGnss::PPS_CONFIGUREE, (int32_t)p.periode_pps_us);
    } else {
        r->nb_nak = (uint8_t)(r->nb_nak + 1u);
    }

    /* --- RELECTURE — EF-104 ------------------------------------------------ */
    uint8_t relu = 0xFFu;
    if (relire_nav5(&relu, DELAI_ACK_US)) {
        r->modele_dyn_relu = true;
        r->modele_dyn_valeur = relu;
    }
    uint16_t periode_relue = 0u;
    if (relire_rate(&periode_relue, DELAI_ACK_US)) {
        r->cadence_relue = true;
        r->periode_mesure_ms = periode_relue;
    }
    return true;
}

/* ===========================================================================
 *  12. Sequence complete de configuration
 * ========================================================================= */

bool GnssUbx::configurer(const ParametresGnss &p, ResultatConfigGnss *resultat)
{
    ResultatConfigGnss r;
    memset(&r, 0, sizeof(r));
    r.voie = VoieConfig::INCONNUE;
    r.modele_dyn_valeur = 0xFFu;

    if (port_ == 0 || horloge_ == 0) {
        if (resultat != 0) { *resultat = r; }
        return false;
    }

    /* --- garde-fous sur les parametres -------------------------------------
     * Un parametre absurde ne doit pas se traduire par une division par zero
     * ni par une cadence silencieusement differente de celle demandee. */
    if (p.cadence_hz == 0u || p.cadence_hz > 40u ||
        p.debit_bauds < 4800u || p.periode_pps_us == 0u ||
        p.largeur_pps_us >= p.periode_pps_us) {
        journaliser(EvenementGnss::PARAMETRE_REFUSE, (int32_t)p.cadence_hz);
        if (resultat != 0) { *resultat = r; }
        return false;
    }
    dyn_model_demande_ = p.dyn_model;

    /* --- 1. qui est au bout du fil ? --------------------------------------- */
    if (!identifier_module(p, &r)) {
        if (resultat != 0) { *resultat = r; }
        return false;   /* aucune supposition : sans reponse, rien n'est acquis */
    }

    /* --- 2. le protocole permet-il ce que le CDC demande ? ------------------
     * UBX-NAV-PVT existe a partir du protocole 15. En dessous, EF-105 (vitesse
     * Doppler 3D, precision estimee, qualite de fix) n'est pas atteignable, et
     * on refuse plutot que de retomber sur du NMEA appauvri. */
    if (module_.protocole_x100 != 0u && module_.protocole_x100 < 1500u) {
        journaliser(EvenementGnss::PROTOCOLE_TROP_ANCIEN,
                    (int32_t)module_.protocole_x100);
        if (resultat != 0) { *resultat = r; }
        return false;
    }

    /* --- 3. controle de debit, avant d'y aller -----------------------------
     * NAV-PVT fait 100 octets sur le fil (92 + 8 d'encapsulation), NAV-SAT
     * environ 500 avec 40 satellites. En 8N1, un octet coute 10 bits.
     * Au-dela de 70 % d'occupation le tampon du recepteur deborde en rafale et
     * les pertes ne sont plus reparties uniformement : elles arrivent par
     * paquets, exactement au moment ou la scene est riche. */
    r.debit_requis_octets_s =
        (uint32_t)p.cadence_hz * 100u +
        ((p.cadence_sat_hz == 0u) ? 0u : (uint32_t)p.cadence_sat_hz * 500u);
    const uint32_t debit_dispo_octets_s = r.debit_bauds / 10u;
    r.debit_suffisant = (r.debit_requis_octets_s * 10u) <= (debit_dispo_octets_s * 7u);
    if (!r.debit_suffisant) {
        journaliser(EvenementGnss::DEBIT_INSUFFISANT,
                    (int32_t)r.debit_requis_octets_s);
    }

    /* --- 4. voie de configuration ------------------------------------------
     * Seuil 23.01 : c'est la version de protocole qui introduit l'interface de
     * configuration (VALSET/VALGET). Les generations 9 et 10 ne connaissent
     * plus les messages UBX-CFG-* historiques ; les generations anterieures ne
     * connaissent que ceux-la. Se tromper de voie donne un NAK — bruyant, donc
     * detectable. C'est le comportement voulu : mieux vaut un refus visible
     * qu'un reglage silencieusement absent. */
    bool voie_ok;
    if (module_.protocole_x100 >= 2301u) {
        r.voie = VoieConfig::VALSET;
        journaliser(EvenementGnss::VOIE_VALSET, (int32_t)module_.protocole_x100);
        voie_ok = configurer_valset(p, &r);
    } else if (module_.protocole_x100 != 0u) {
        r.voie = VoieConfig::HERITEE;
        journaliser(EvenementGnss::VOIE_HERITEE, (int32_t)module_.protocole_x100);
        voie_ok = configurer_heritee(p, &r);
    } else {
        /* Version de protocole non annoncee par MON-VER. On essaie la voie
         * moderne, puis l'ancienne — et le basculement est JOURNALISE, il
         * n'est pas silencieux (CDC ENF-306). */
        r.voie = VoieConfig::VALSET;
        journaliser(EvenementGnss::VOIE_VALSET, 0);
        voie_ok = configurer_valset(p, &r);
        if (!r.modele_dyn_relu) {
            r.voie = VoieConfig::HERITEE;
            journaliser(EvenementGnss::VOIE_HERITEE, 0);
            voie_ok = configurer_heritee(p, &r);
        }
    }
    if (!voie_ok) {
        if (resultat != 0) { *resultat = r; }
        return false;
    }

    /* --- 5. le verdict EF-104 ----------------------------------------------
     * ⚠️ Il ne porte QUE sur la valeur relue. Ni l'ACK, ni l'absence d'erreur,
     * ni le fait que « ca marchait la derniere fois » n'entrent ici. */
    r.modele_dyn_confirme = (r.modele_dyn_relu &&
                             r.modele_dyn_valeur == p.dyn_model);
    if (r.modele_dyn_relu) {
        journaliser(EvenementGnss::MODELE_DYN_RELU, (int32_t)r.modele_dyn_valeur);
    }
    if (r.modele_dyn_confirme) {
        journaliser(EvenementGnss::MODELE_DYN_CONFIRME, (int32_t)r.modele_dyn_valeur);
    } else {
        journaliser(EvenementGnss::MODELE_DYN_NON_CONFIRME,
                    r.modele_dyn_relu ? (int32_t)r.modele_dyn_valeur : -1);
    }

    const uint16_t periode_demandee =
        (uint16_t)((1000u + p.cadence_hz / 2u) / p.cadence_hz);
    r.cadence_confirmee = (r.cadence_relue && r.periode_mesure_ms == periode_demandee);
    if (r.cadence_relue) {
        /* La cadence REELLE est celle qu'on a relue, pas celle qu'on a
         * demandee — c'est elle qui part dans l'en-tete de run (EF-101c). */
        periode_mesure_ms_ = r.periode_mesure_ms;
        journaliser(EvenementGnss::CADENCE_RELUE, (int32_t)r.periode_mesure_ms);
    } else {
        periode_mesure_ms_ = 0u;
        journaliser(EvenementGnss::CADENCE_NON_CONFIRMEE, (int32_t)periode_demandee);
    }

    /* --- 6. le flux sort-il vraiment ? -------------------------------------- */
    pvt_vus_config_ = 0u;
    sat_vus_config_ = 0u;
    r.pvt_actif = pomper_jusqu_a(DELAI_PVT_US, ATT_PVT);
    if (r.pvt_actif) {
        journaliser(EvenementGnss::PVT_ACTIF, (int32_t)pvt_vus_config_);
    } else {
        journaliser(EvenementGnss::PVT_ABSENT, (int32_t)(DELAI_PVT_US / 1000u));
    }
    r.sat_actif = pomper_jusqu_a(DELAI_SAT_US, ATT_SAT);
    if (!r.sat_actif) {
        /* Mode degrade EXPLICITE : sans NAV-SAT, le C/N0 moyen restera
         * AIRC_GNSS_CN0_INCONNU et la covariable EF-615 sera indisponible.
         * Le reste du GNSS fonctionne — on annonce la perte de fonction, on ne
         * la remplace pas. */
        journaliser(EvenementGnss::SAT_ABSENT, (int32_t)(DELAI_SAT_US / 1000u));
    }

    if (resultat != 0) { *resultat = r; }
    return r.modele_dyn_confirme;
}

bool GnssUbx::reverifier_modele_dynamique(uint8_t *valeur_relue)
{
    if (port_ == 0 || horloge_ == 0) {
        return false;
    }
    uint8_t relu = 0xFFu;
    bool obtenu = false;

    if (module_.protocole_x100 >= 2301u) {
        uint64_t valeur = 0u;
        obtenu = relire_valget(CLE_NAVSPG_DYNMODEL, &valeur, DELAI_ACK_US);
        if (obtenu) { relu = (uint8_t)(valeur & 0xFFu); }
    } else {
        obtenu = relire_nav5(&relu, DELAI_ACK_US);
    }

    if (valeur_relue != 0) { *valeur_relue = obtenu ? relu : 0xFFu; }

    if (!obtenu) {
        journaliser(EvenementGnss::MODELE_DYN_NON_CONFIRME, -1);
        return false;
    }
    journaliser(EvenementGnss::MODELE_DYN_RELU, (int32_t)relu);
    if (relu == dyn_model_demande_) {
        journaliser(EvenementGnss::MODELE_DYN_CONFIRME, (int32_t)relu);
        return true;
    }
    journaliser(EvenementGnss::MODELE_DYN_NON_CONFIRME, (int32_t)relu);
    return false;
}

}  /* namespace airc */
