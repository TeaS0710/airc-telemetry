/* ===========================================================================
 *  AI_RC — journal de bord, implementation
 *
 *  Lire journal.h avant ce fichier : il porte le contrat, les exigences du CDC
 *  et la justification du choix de bus.
 *
 *  DEUX MODES, DEUX CHRONOLOGIES — c'est la cle de lecture du fichier
 *
 *    CONTINU (EF-202)
 *      ouvrir_run  : dossier + fichier + en-tete, retention liberee
 *      servir      : battement 1 Hz ecrit + vidange par blocs >= 32 ko
 *      fermer_run  : vidange du reste + pied de run
 *
 *    RAFALE (EF-201) — « sans AUCUNE ecriture sur carte SD pendant le run »
 *      ouvrir_run  : AUCUN acces a la carte. Retention liberee, c'est tout.
 *      servir      : battement 1 Hz PRODUIT et mis de cote, aucune ecriture
 *      fermer_run  : dossier + fichier + en-tete + tout le tampon +
 *                    battements differes + pied de run
 *
 *    ⚠️ En RAFALE, une coupure d'alimentation en plein run perd le run. Ce
 *    n'est pas un oubli : c'est la nature du mode, et c'est exactement le
 *    risque que couvre la vidange d'urgence sur baisse de tension (ENF-308).
 * ========================================================================= */

#include "journal.h"

#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace airc {

/* ---------------------------------------------------------------------------
 *  Invariants figes a la compilation — stack.md §4
 * ------------------------------------------------------------------------- */

/* Une trame de battement doit tenir dans le format de trame. */
static_assert(JOURNAL_CHARGE_BATTEMENT_O <= (uint32_t)AIRC_CHARGE_MAX,
              "charge de battement plus grande qu'une charge de trame");
static_assert(JOURNAL_TRAME_BATTEMENT_O <= (uint32_t)AIRC_TRAME_MAX,
              "trame de battement plus grande qu'une trame maximale");
/* Le calcul champ par champ de journal.h doit tomber juste. Si AircBattement
 * evolue, cette assertion casse le build au lieu de laisser passer des
 * battements mal dimensionnes. */
static_assert(JOURNAL_CHARGE_BATTEMENT_O == 32u,
              "AircBattement a change de taille : revoir JOURNAL_CHARGE_BATTEMENT_O");

/* La taille de bloc demandee doit depasser une trame maximale, sinon le tampon
 * ne pourrait jamais rendre la trame de tete et se figerait. */
static_assert(JOURNAL_TAILLE_BLOC_DEFAUT_O > (uint32_t)AIRC_TRAME_MAX,
              "taille de bloc trop petite pour garantir une progression");

/* ---------------------------------------------------------------------------
 *  Verrou de bus SPI partage, en RAII (stack.md §4 : « un verrou pris est
 *  TOUJOURS relache, meme sur un chemin d'erreur oublie »). Meme construction
 *  que radio.cpp::VerrouBus, pour la meme raison — voir l'avertissement en
 *  tete de journal.h : le bus SPI de la SD est PHYSIQUEMENT celui du QMI8658.
 *  L'implementation reelle des deux rappels (mesure de detention, plafond
 *  AIRC_SPI_DETENTION_MAX_US) vit dans principal.cpp, lot brochage-verrou —
 *  ce module ne fait qu'appeler ce qu'on lui donne, il ne connait ni l'autre
 *  client du bus ni sa priorite. Les deux rappels peuvent etre NULL : cela ne
 *  doit arriver QUE pour un bus reellement dedie, ce qui n'est pas le cas ici. */
namespace {
class VerrouBusSpi {
public:
    explicit VerrouBusSpi(const ConfigJournal& config) : config_(config)
    {
        if (config_.prendre_bus != nullptr) { config_.prendre_bus(); }
    }
    ~VerrouBusSpi()
    {
        if (config_.rendre_bus != nullptr) { config_.rendre_bus(); }
    }
    VerrouBusSpi(const VerrouBusSpi&) = delete;
    VerrouBusSpi& operator=(const VerrouBusSpi&) = delete;
private:
    const ConfigJournal& config_;
};
}  /* namespace */

/* Gravites, telles que les attend AircEvenement. */
static constexpr uint8_t GRAVITE_INFO     = 0u;
static constexpr uint8_t GRAVITE_ADVISORY = 1u;
static constexpr uint8_t GRAVITE_CAUTION  = 2u;
static constexpr uint8_t GRAVITE_WARNING  = 3u;

/* Nombre de suffixes essayes quand un dossier de run existe deja. Au-dela on
 * declare le defaut : creer un run de plus dans un dossier existant
 * melangerait deux runs dans le meme fichier, ce qui est pire qu'un refus. */
static constexpr uint32_t JOURNAL_SUFFIXES_MAX = 10u;

/* ---------------------------------------------------------------------------
 *  Formatage de noms — sans printf
 *
 *  Le formatage de la bibliotheque standard alloue et prend un temps variable.
 *  Ici on n'a besoin que de nombres decimaux a largeur fixe : dix lignes de
 *  code deterministes valent mieux qu'une dependance a snprintf.
 * ------------------------------------------------------------------------- */
static char* ecrire_texte(char* dst, const char* fin, const char* texte)
{
    while (*texte != '\0' && dst < fin) {
        *dst++ = *texte++;
    }
    return dst;
}

static char* ecrire_nombre(char* dst, const char* fin, uint32_t valeur, uint8_t largeur)
{
    char chiffres[10];
    if (largeur > 10u) { largeur = 10u; }
    for (uint8_t i = 0; i < largeur; ++i) {
        chiffres[largeur - 1u - i] = (char)('0' + (valeur % 10u));
        valeur /= 10u;
    }
    for (uint8_t i = 0; i < largeur && dst < fin; ++i) {
        *dst++ = chiffres[i];
    }
    return dst;
}

/* ===========================================================================
 *  Initialisation
 * ========================================================================= */

/* ---------------------------------------------------------------------------
 *  Deduction de l'etat de montage — surcharge de transition, journal.h
 *
 *  ⚠️ TROIS LIGNES, ET C'EST TOUT CE QU'UN OBJET SdFat PEUT DIRE DE LUI-MEME.
 *  `fatType()` rend 0 tant qu'aucun volume n'est ouvert (FsVolume.h:154 :
 *  `m_fVol ? ... : m_xVol ? ... : 0`) : c'est le SEUL temoin fiable d'un
 *  systeme de fichiers reellement monte, et il ne coute aucun acces au bus.
 *  `card()` ne distingue pas « montee » de « montage rate » — c'est tout le
 *  defaut qu'on ferme ici — mais il distingue « begin() tente » de « begin()
 *  jamais appele », parce que `m_card` naît a nullptr (SdFat.h:401) et n'est
 *  affecte que dans `cardBegin()` (SdFat.h:103).
 * ------------------------------------------------------------------------- */
MontageCarte montage_deduit(SdFs& carte)
{
    if (carte.fatType() != 0) {
        return MontageCarte::MONTEE;
    }
    if (carte.card() != nullptr) {
        return MontageCarte::REFUSE;
    }
    return MontageCarte::JAMAIS_TENTE;
}

bool Journal::initialiser(Tampon& tampon,
                          SequenceurTrames& sequenceur,
                          const CompteursSources& compteurs,
                          SdFs& carte,
                          const ConfigJournal& config,
                          RappelAnnonce rappel,
                          void* contexte_rappel)
{
    CarteJournal declaration;
    declaration.systeme_de_fichiers = &carte;
    declaration.montage             = montage_deduit(carte);
    return initialiser(tampon, sequenceur, compteurs, declaration, config,
                       rappel, contexte_rappel);
}

bool Journal::initialiser(Tampon& tampon,
                          SequenceurTrames& sequenceur,
                          const CompteursSources& compteurs,
                          const CarteJournal& carte,
                          const ConfigJournal& config,
                          RappelAnnonce rappel,
                          void* contexte_rappel)
{
    /* ⚠️ RE-INITIALISATION : un fichier peut rester ouvert d'une vie
     * precedente de cet objet. On le ferme ICI, AVANT d'ecraser `config_`,
     * donc avec le verrou de bus qui allait avec lui. Sans cela, un journal
     * re-initialise puis refuse garderait un fichier ouvert sur un support
     * qu'il ne revendique plus, et la premiere annonce venue y ecrirait
     * (annoncer() ecrit des que `fichier_` est vrai). */
    if (fichier_) {
        fermer_fichier();
    }
    entete_ecrite_ = false;

    tampon_           = &tampon;
    sequenceur_       = &sequenceur;
    compteurs_        = &compteurs;
    /* ⚠️ `carte_` RESTE NUL tant que le montage n'est pas confirme plus bas.
     * C'est le garde-fou materiel du correctif : un journal qui croirait la
     * carte montee alors qu'elle ne l'est pas emettrait des transactions SPI
     * sur le bus PARTAGE avec la centrale inertielle (journal.h, en tete). Ici
     * il n'a meme pas l'objet pour le faire. */
    carte_            = nullptr;
    montage_          = carte.montage;
    config_           = config;
    rappel_           = rappel;
    contexte_rappel_  = contexte_rappel;
    etat_             = EtatJournal::INACTIF;
    defaut_           = DefautJournal::AUCUN;
    memset(&stats_, 0, sizeof stats_);
    octets_libres_    = 0u;

    /* --- verification de la configuration, avant tout acces materiel ------ */
    if (config_.taille_bloc_o <= (uint32_t)AIRC_TRAME_MAX ||
        config_.periode_battement_us == 0u ||
        config_.periode_battement_us > 1000000u ||    /* EF-207 : au moins 1 Hz */
        config_.nb_battements_differes_max == 0u ||
        config_.nb_battements_differes_max > JOURNAL_BATTEMENTS_DIFFERES_MAX ||
        config_.confirmations_tension == 0u ||
        config_.seuil_tampon_pct == 0u || config_.seuil_tampon_pct > 100u ||
        config_.hysteresis_tampon_pct >= config_.seuil_tampon_pct ||
        config_.bus_spi == nullptr || config_.broche_cs < 0 ||
        config_.frequence_hz == 0u) {
        poser_defaut(DefautJournal::CONFIG_INVALIDE, 0u);
        return false;
    }

    /* --- verification du protocole ---------------------------------------
     * Ce fichier suppose une charge de battement de 32 octets pour dimensionner
     * sa reserve de battements differes. Si commun/ evoluait sans que ce module
     * suive, on refuse de demarrer : mieux vaut un refus bruyant qu'un log
     * plein de battements tronques (CDC ENF-306). */
    if (airc_taille_charge_attendue((uint8_t)AIRC_T_BATTEMENT)
            != (int)JOURNAL_CHARGE_BATTEMENT_O) {
        poser_defaut(DefautJournal::PROTOCOLE_INATTENDU, 0u);
        return false;
    }

    if (!tampon_->pret()) {
        poser_defaut(DefautJournal::CONFIG_INVALIDE, 0u);
        return false;
    }

    /* --- ETAT DU SUPPORT — LE CORRECTIF DU 6 AOUT 2026 -------------------
     *
     * ⚠️ TROIS SITUATIONS, TROIS DIAGNOSTICS, ET AUCUN N'EST « CARTE SATUREE ».
     * L'ordre compte : on ne releve l'espace libre QU'APRES avoir etabli qu'un
     * volume est ouvert. C'est l'inversion de cet ordre qui produisait le faux
     * diagnostic — 0 octet libre lu sur un volume non monte, donc « carte
     * pleine » annoncee sur une carte absente (voir MontageCarte, journal.h). */
    if (montage_ == MontageCarte::JAMAIS_TENTE) {
        poser_defaut(DefautJournal::MONTAGE_NON_TENTE, 0u);
        return false;
    }
    if (montage_ != MontageCarte::MONTEE) {
        poser_defaut(DefautJournal::MONTAGE_REFUSE, 0u);
        return false;
    }
    if (carte.systeme_de_fichiers == nullptr) {
        /* MONTEE declaree sans objet a consommer : la declaration ne peut pas
         * etre vraie. On refuse plutot que de deduire quoi que ce soit. */
        ++stats_.nb_declarations_montage_contredites;
        montage_ = MontageCarte::REFUSE;
        poser_defaut(DefautJournal::MONTAGE_REFUSE, 0u);
        return false;
    }
    if (carte.systeme_de_fichiers->fatType() == 0) {
        /* ⚠️ CONTRADICTION : l'appelant declare la carte montee, le volume
         * n'est pas ouvert. Croire la declaration, ce serait ecrire sur un
         * volume inexistant — donc emettre du SPI sur le bus de la centrale.
         * On compte le desaccord et on refuse. */
        ++stats_.nb_declarations_montage_contredites;
        montage_ = MontageCarte::REFUSE;
        poser_defaut(DefautJournal::MONTAGE_REFUSE, 0u);
        return false;
    }

    /* A partir d'ici, et seulement a partir d'ici, le journal detient une
     * carte dont le systeme de fichiers est OUVERT. */
    carte_ = carte.systeme_de_fichiers;

    relever_espace_libre();
    /* ⚠️ NE CONCLURE QUE SUR UNE VALEUR ETABLIE. Si le releve a echoue,
       `octets_libres_` n'a pas ete touche et ne veut rien dire : conclure
       « carte saturee » dessus reproduirait exactement le defaut M1, ou un
       zero d'ignorance envoyait l'operateur vider une carte vide. */
    if (stats_.espace_libre_connu
        && octets_libres_ <= (uint64_t)config_.marge_carte_min_o) {
        /* ⚠️ Ce code n'est plus atteignable que sur un volume reellement
         * ouvert : « carte saturee » veut de nouveau dire carte saturee. */
        poser_defaut(DefautJournal::CARTE_SATUREE, 0u);
        return false;
    }

    defaut_ = DefautJournal::AUCUN;
    etat_   = EtatJournal::PRET;
    return true;
}

/* ===========================================================================
 *  Acces au support — SPI, bus PARTAGE avec le QMI8658. EX-05 : les seules
 *  methodes qui parlent au materiel de stockage ; chacune prend le verrou de
 *  bus AUTOUR de son acces SdFat (voir l'avertissement en tete de journal.h).
 * ========================================================================= */

/* ⚠️ `Journal::monter_carte()` A ETE SUPPRIMEE LE 6 AOUT 2026 (inventaire.md
 * §8, Q4 : un seul monteur dans tout le firmware). Elle contenait DEUX defauts
 * qui ne pouvaient etre corriges que d'un seul geste :
 *   1. son garde `carte_->card() != nullptr` concluait « deja montee » apres
 *      un `begin()` RATE (SdFat rend l'adresse de sa carte quoi qu'il arrive),
 *      d'ou « carte saturee » annoncee sur une carte absente ;
 *   2. son `SdSpiConfig` valait `SHARED_SPI` SEUL, sans `USER_SPI_BEGIN` :
 *      SdFat aurait rappele `SPIClass::begin()` sans arguments et reconfigure
 *      le bus sous la centrale inertielle. Corriger (1) sans (2) aurait rendu
 *      ce chemin ATTEIGNABLE — un faux diagnostic serait devenu une corruption
 *      de bus silencieuse.
 * Le montage vit desormais dans principal.cpp, et lui seul. */

bool Journal::support_disponible() const
{
    /* Deux conditions, et la seconde n'est pas redondante : un volume peut
     * avoir ete ferme (`SdFs::end()`) apres l'initialisation. Aucun acces au
     * bus ici — voir montage_deduit(). */
    return carte_ != nullptr && carte_->fatType() != 0;
}

void Journal::relever_espace_libre()
{
    if (!support_disponible()) {
        /* ⚠️ ON N'ECRIT PAS 0 DANS `octets_libres_` PAR HASARD : c'est
         * exactement la valeur que `freeClusterCount()` rendait sur un volume
         * non monte, et c'est elle qui a produit le faux « carte saturee ».
         * La difference est qu'ici on ne l'INTERPRETE plus : sans support,
         * l'espace libre n'est pas « nul », il est INCONNU — et aucun appelant
         * ne peut plus atteindre le test de marge dans cet etat. */
        octets_libres_ = 0u;
        stats_.octets_libres_estimes = 0u;
        return;
    }
    /* ⚠️ Appel COUTEUX : `freeClusterCount()` parcourt la table d'allocation.
     * Il est fait a l'initialisation et a la fermeture d'un run, jamais
     * pendant. Entre deux releves, l'espace libre est suivi par soustraction. */
    /* ⚠️ LE CHEMIN RAPIDE D'ABORD — 17 SECONDES CONTRE UNE MILLISECONDE.
     *
     * `freeClusterCount()` parcourt toute la table d'allocation ET RETIENT LE
     * BUS PARTAGE pendant tout le parcours. Mesure sur une carte FAT32 de
     * 29 Go : 17 309 313 us, contre un plafond de detention de 8 000 us. Le
     * chiffre coincidait a six microsecondes pres avec `detention_max`, ce qui
     * a designe ce parcours comme la totalite de la detention.
     *
     * ⚠️ CE N'ETAIT PAS GRAVE HIER ET CA LE DEVIENT AUJOURD'HUI. Tant que la
     * centrale etait muette, 17 s de bus tenu au demarrage ne coutaient qu'un
     * demarrage lent. Depuis qu'elle debite 7174 echantillons par seconde,
     * chaque milliseconde de bus retenu vaut 43 mots de FIFO — et ce releve
     * est la seule chose du firmware qui depasse encore son plafond.
     *
     * L'appelant fournit un chemin rapide (secteur FSInfo de FAT32, une
     * lecture de 512 octets). On ne retombe sur le parcours complet que s'il
     * n'existe pas. */
    const int64_t t0_us = esp_timer_get_time();
    bool     obtenu = false;
    uint64_t libres = 0u;

    if (config_.espace_libre_rapide != NULL) {
        const VerrouBusSpi verrou(config_);
        obtenu = config_.espace_libre_rapide(config_.ctx_espace_libre, &libres);
    }

    if (!obtenu) {
        /* ⚠️ CHEMIN LENT, CONSERVE ET NON SUPPRIME : sans rappel fourni, ou si
           le FSInfo est inexploitable, mieux vaut un demarrage lent qu'un
           espace libre invente. Le cout est journalise juste apres, pour qu'il
           ne redevienne jamais invisible. */
        const VerrouBusSpi verrou(config_);
        const uint64_t o_par_cluster = (uint64_t)carte_->bytesPerCluster();
        const int32_t  n_libres      = carte_->freeClusterCount();
        if (n_libres >= 0) {
            libres = (uint64_t)n_libres * o_par_cluster;
            obtenu = true;
        }
    }

    const int64_t duree_us = esp_timer_get_time() - t0_us;
    stats_.duree_releve_espace_us = (duree_us > 0) ? (uint32_t)duree_us : 0u;

    /* ⚠️ « INCONNU » N'EST PAS « ZERO ». Confondre les deux a deja produit un
       faux « carte saturee » sur une carte vide (defaut M1). On laisse donc
       `octets_libres_` a sa valeur precedente et on DIT que le releve a
       echoue ; c'est a l'appelant du controle de marge de ne pas conclure. */
    stats_.espace_libre_connu = obtenu;
    if (obtenu) {
        octets_libres_ = libres;
        stats_.octets_libres_estimes = octets_libres_;
    }
}

bool Journal::creer_dossier_run()
{
    /* ⚠️ Garde-fou de dernier recours (voir support_disponible) : sans volume
     * ouvert on ne prend meme pas le verrou du bus. MONTAGE_REFUSE et non
     * DOSSIER_IMPOSSIBLE — on ne peut pas reprocher au dossier l'absence du
     * support qui devrait le porter. */
    if (!support_disponible()) {
        poser_defaut(DefautJournal::MONTAGE_REFUSE, 0u);
        return false;
    }

    const VerrouBusSpi verrou(config_);

    if (!carte_->exists(JOURNAL_RACINE_RUNS)) {
        if (!carte_->mkdir(JOURNAL_RACINE_RUNS)) {
            poser_defaut(DefautJournal::DOSSIER_IMPOSSIBLE, 0u);
            return false;
        }
    }

    for (uint32_t suffixe = 0; suffixe < JOURNAL_SUFFIXES_MAX; ++suffixe) {
        composer_nom_dossier(suffixe);
        if (carte_->exists(chemin_dossier_)) {
            continue;   /* deja pris : meme seconde RTC, ou RTC absente */
        }
        if (carte_->mkdir(chemin_dossier_)) {
            return true;
        }
    }

    poser_defaut(DefautJournal::DOSSIER_IMPOSSIBLE, 0u);
    return false;
}

bool Journal::ouvrir_fichier()
{
    if (!support_disponible()) {
        poser_defaut(DefautJournal::MONTAGE_REFUSE, 0u);
        return false;
    }

    const VerrouBusSpi verrou(config_);
    fichier_ = carte_->open(chemin_fichier_, O_WRONLY | O_CREAT | O_TRUNC);
    if (!fichier_) {
        poser_defaut(DefautJournal::FICHIER_IMPOSSIBLE, 0u);
        return false;
    }
    return true;
}

void Journal::fermer_fichier()
{
    if (fichier_) {
        const VerrouBusSpi verrou(config_);
        fichier_.sync();
        fichier_.close();
    }
}

bool Journal::ecrire_octets(const uint8_t* octets, uint32_t taille_o)
{
    if (octets == nullptr || taille_o == 0u) {
        return false;
    }

    /* ⚠️ CDC ENF-102 — le garde-fou, pas le commentaire.
     * Une ecriture SD depuis le coeur 1 bloquerait l'acquisition jusqu'a
     * 40 ms, soit 160 echantillons a 4 kHz. On refuse et on compte. */
    if (xPortGetCoreID() != 0) {
        ++stats_.nb_appels_hors_coeur_0;
        poser_defaut(DefautJournal::APPEL_HORS_COEUR_0, 0u);
        return false;
    }

    if (!fichier_) {
        poser_defaut(DefautJournal::FICHIER_IMPOSSIBLE, 0u);
        return false;
    }

    if (octets_libres_ < (uint64_t)taille_o + (uint64_t)config_.marge_carte_min_o) {
        poser_defaut(DefautJournal::CARTE_SATUREE, 0u);
        return false;
    }

    /* ⚠️ CDC ENF-102, principal.cpp §5 R2 — le bus SPI de la SD est PARTAGE
     * avec le QMI8658 (journal.h, en tete de fichier). Une ecriture de bloc
     * (jusqu'a JOURNAL_TAILLE_BLOC_DEFAUT_O, 32,5 ko) en UNE SEULE transaction
     * retiendrait le bus tres au-dela d'AIRC_SPI_DETENTION_MAX_US et priverait
     * le coeur 1 pendant toute sa duree. On decoupe donc en tranches de
     * JOURNAL_SD_TRANCHE_O, en prenant et en rendant le verrou SEPAREMENT pour
     * CHAQUE tranche — c'est exactement ce que R2 exige : « le journal doit
     * decouper ses ecritures et RENDRE le bus entre deux tranches ». Tout
     * depassement du plafond reste mesure et compte par `rendre_bus`
     * lui-meme (principal.cpp) : ce module ne le suppose pas, il le laisse
     * mesurer par qui tient le chronometre. */
    const int64_t debut_us = esp_timer_get_time();
    uint32_t ecrits_total = 0u;
    while (ecrits_total < taille_o) {
        const uint32_t reste   = taille_o - ecrits_total;
        const uint32_t tranche = (reste < JOURNAL_SD_TRANCHE_O) ? reste : JOURNAL_SD_TRANCHE_O;
        size_t ecrits_tranche;
        {
            const VerrouBusSpi verrou(config_);
            ecrits_tranche = fichier_.write(octets + ecrits_total, (size_t)tranche);
        }
        ecrits_total += (uint32_t)ecrits_tranche;
        if (ecrits_tranche != (size_t)tranche) {
            break;   /* ecriture partielle ou nulle : on s'arrete, voir plus bas */
        }
    }
    const size_t ecrits = (size_t)ecrits_total;
    const int64_t duree = esp_timer_get_time() - debut_us;
    if (duree > 0 && (uint32_t)duree > stats_.duree_max_ecriture_us) {
        /* Mesure directe du blocage SD reel : c'est ce chiffre qui justifie
         * a posteriori toute l'architecture a deux coeurs. */
        stats_.duree_max_ecriture_us = (uint32_t)duree;
    }

    if (ecrits != (size_t)taille_o) {
        ++stats_.nb_echecs_ecriture;
        stats_.nb_octets_perdus_ecriture += (uint32_t)(taille_o - (uint32_t)ecrits);
        poser_defaut(DefautJournal::ECRITURE_ECHOUEE, 0u);
        return false;
    }

    octets_libres_ -= (uint64_t)taille_o;
    stats_.octets_libres_estimes = octets_libres_;
    stats_.nb_octets_ecrits += (uint64_t)taille_o;
    return true;
}

/* ===========================================================================
 *  Noms de dossier et de fichier — CDC EF-205
 * ========================================================================= */

void Journal::composer_nom_dossier(uint32_t suffixe)
{
    char* p = chemin_dossier_;
    const char* fin = chemin_dossier_ + sizeof chemin_dossier_ - 1u;

    p = ecrire_texte(p, fin, JOURNAL_RACINE_RUNS);
    p = ecrire_texte(p, fin, "/");

    if (horodatage_run_.valide) {
        p = ecrire_nombre(p, fin, horodatage_run_.annee, 4u);
        p = ecrire_nombre(p, fin, horodatage_run_.mois, 2u);
        p = ecrire_nombre(p, fin, horodatage_run_.jour, 2u);
        p = ecrire_texte (p, fin, "_");
        p = ecrire_nombre(p, fin, horodatage_run_.heure, 2u);
        p = ecrire_nombre(p, fin, horodatage_run_.minute, 2u);
        p = ecrire_nombre(p, fin, horodatage_run_.seconde, 2u);
    } else {
        /* ⚠️ Mode degrade EXPLICITE (CDC ENF-306) : sans RTC valide on ne
         * FABRIQUE PAS une date plausible. Le nom du dossier dit lui-meme que
         * la date manque, et l'operateur le voit sur la carte. Le rang est le
         * temps depuis le demarrage, en secondes : il ordonne les runs d'une
         * meme session sans pretendre les dater. */
        p = ecrire_texte(p, fin, "SANSRTC_");
        p = ecrire_nombre(p, fin, (uint32_t)(t0_run_us_ / 1000000u), 8u);
    }

    if (suffixe > 0u) {
        p = ecrire_texte (p, fin, "_");
        p = ecrire_nombre(p, fin, suffixe, 1u);
    }
    *p = '\0';

    char* q = chemin_fichier_;
    const char* fin_q = chemin_fichier_ + sizeof chemin_fichier_ - 1u;
    q = ecrire_texte(q, fin_q, chemin_dossier_);
    q = ecrire_texte(q, fin_q, "/");
    q = ecrire_texte(q, fin_q, JOURNAL_NOM_FICHIER);
    *q = '\0';
}

/* ===========================================================================
 *  Trames
 * ========================================================================= */

void Journal::definir_origine_t0(uint64_t origine_us)
{
    origine_t0_us_      = origine_us;
    origine_t0_definie_ = true;
}

uint32_t Journal::t0_relatif_us(uint64_t maintenant_us) const
{
    /* Le temps relatif tient sur 32 bits, ce qui borne un run a 71 minutes
     * (airc_trames.h). L'horodatage absolu en uint64 vit dans l'en-tete et dans
     * chaque battement : un debordement reste rattrapable.
     *
     * ⚠️ L'ORIGINE N'EST PAS FORCEMENT L'OUVERTURE DU RUN. Le tampon circulaire
     * porte, au moment ou le run s'ouvre, des trames encodees AVANT lui
     * (pre-declenchement, EF-203) : leur `t0_us` a ete calcule par
     * l'acquisition avec SA propre origine. Si le journal datait ses trames
     * depuis l'ouverture, un meme fichier porterait DEUX origines de temps et
     * rien dans le fichier ne le dirait. L'appelant declare donc l'origine
     * explicitement (`definir_origine_t0`) ; sans declaration, on retombe sur
     * l'instant d'ouverture. */
    if (origine_t0_definie_) {
        return (maintenant_us > origine_t0_us_)
                   ? (uint32_t)(maintenant_us - origine_t0_us_) : 0u;
    }
    if (t0_run_us_ == 0u || maintenant_us <= t0_run_us_) {
        return 0u;
    }
    return (uint32_t)(maintenant_us - t0_run_us_);
}

bool Journal::ecrire_trame(const AircTrame& trame)
{
    const int n = airc_encoder_trame(&trame, tampon_trame_, sizeof tampon_trame_);
    if (n <= 0) {
        poser_defaut(DefautJournal::PROTOCOLE_INATTENDU, 0u);
        return false;
    }
    if (!ecrire_octets(tampon_trame_, (uint32_t)n)) {
        return false;
    }
    ++stats_.nb_trames_ecrites;
    return true;
}

bool Journal::ecrire_entete()
{
    AircTrame trame{};
    trame.type     = (uint8_t)AIRC_T_HDR;
    trame.sequence = sequenceur_->suivante();

    /* Le journal ne complete que ce qu'il est SEUL a connaitre : la version du
     * format et le mode de log. Tout le reste vient de l'appelant (EF-205) —
     * inventer une cadence ou une empreinte de configuration ici serait
     * fabriquer une valeur plausible et fausse. */
    entete_.version_format = (uint16_t)AIRC_FORMAT_VERSION;
    entete_.mode_log = (config_.mode == ModeJournal::RAFALE) ? 0u : 1u;
    trame.u.entete = entete_;

    if (!ecrire_trame(trame)) {
        return false;
    }
    entete_ecrite_ = true;

    /* CDC EF-613 — immediatement apres l'en-tete, jamais avant : un outil qui
     * lirait cette incertitude sans en-tete n'aurait pas de run auquel la
     * rattacher. Emise INCONDITIONNELLEMENT (y compris quand les trois
     * champs valent 0, c'est-a-dire « mesuree ») : une trame ABSENTE et une
     * trame qui declare une incertitude nulle ne veulent pas dire la meme
     * chose pour un lecteur ancien qui ne connaitrait pas ce type. */
    AircTrame incert{};
    incert.type     = (uint8_t)AIRC_T_INCERT;
    incert.sequence = sequenceur_->suivante();
    incert.u.incert = incert_;
    if (!ecrire_trame(incert)) {
        return false;
    }

    if (config_.mode == ModeJournal::RAFALE) {
        /* ⚠️ En RAFALE, l'evenement de debut de run n'a PAS pu etre ecrit a
         * l'instant t0 : aucun fichier n'existait (EF-201). Il est restitue
         * ici, juste apres l'en-tete, avec son horodatage relatif nul — donc
         * exact. Sans cela, EF-204 (« chaque transition journalisee comme
         * evenement horodate ») ne serait pas tenue en RAFALE. */
        AircTrame debut{};
        debut.type     = (uint8_t)AIRC_T_EVT;
        debut.sequence = sequenceur_->suivante();
        debut.u.evenement.t0_us   = 0u;
        debut.u.evenement.type    = (uint8_t)AIRC_EVT_DEBUT_RUN;
        debut.u.evenement.gravite = GRAVITE_INFO;
        debut.u.evenement.drapeaux_qualite = drapeaux_qualite_;
        debut.u.evenement.valeur_a = (int32_t)tampon_->pre_declenchement_garanti_s();
        debut.u.evenement.valeur_b = 0;
        debut.u.evenement.seuil    = 0;
        if (!ecrire_trame(debut)) {
            return false;
        }
    }
    return true;
}

bool Journal::produire_battement(uint64_t maintenant_us)
{
    AircTrame trame{};
    trame.type     = (uint8_t)AIRC_T_BATTEMENT;
    trame.sequence = sequenceur_->suivante();

    AircBattement& b = trame.u.battement;
    /* absolu — CDC ENF-106. `maintenant_us` est l'horloge MONOTONE depuis le
     * demarrage de la carte (esp_timer_get_time()) ; `entete_.horodatage_utc_us`
     * est l'offset UTC de cette meme origine (0 si aucun ancrage GNSS/RTC n'a
     * pu etre pris — voir principal.cpp). La somme des deux est ce que l'en-tete
     * promet : un horodatage absolu qui partage l'origine de
     * AircEnteteRun.horodatage_utc_us, seul ce qui permet au PC de recaler le
     * compteur de debordements de t0_us (2^32 us = 71,6 min, cf. ingest.py
     * BaseTempsVehicule.recaler_sur_battement). Ecrire `maintenant_us` seul —
     * l'ancien defaut — datait chaque battement ~56 ans avant l'origine des
     * qu'un ancrage UTC existait. */
    b.horodatage_us = entete_.horodatage_utc_us + maintenant_us;

    /* ⚠️ Les cinq compteurs du battement sont NOMMES par le protocole, qui est
     * gele. Ajouter une source au registre n'oblige a rien changer ici : ses
     * echantillons continuent d'etre journalises et comptes par le tampon.
     * Simplement, tant que le protocole n'evolue pas, son cumul n'apparait pas
     * dans le battement. C'est une limite du format, pas de ce module — et
     * elle est ecrite ici pour qu'on ne la redecouvre pas. */
    b.compteur_accel   = compteurs_->lire((uint8_t)AIRC_SRC_ACCEL);
    b.compteur_gyro    = compteurs_->lire((uint8_t)AIRC_SRC_GYRO);
    b.compteur_magneto = compteurs_->lire((uint8_t)AIRC_SRC_MAGNETO);
    b.compteur_gnss    = compteurs_->lire((uint8_t)AIRC_SRC_GNSS);
    b.compteur_env     = compteurs_->lire((uint8_t)AIRC_SRC_ENV);

    b.drapeaux_qualite = drapeaux_qualite_;
    b.etat_systeme     = etat_systeme_;
    b.charge_cpu_pct   = charge_cpu_pct_;

    ++stats_.nb_battements_produits;

    if (config_.mode == ModeJournal::CONTINU) {
        if (!ecrire_trame(trame)) {
            return false;
        }
        /* Synchronisation a chaque battement : une coupure d'alimentation ne
         * peut alors couter qu'une seconde de log, pas tout le cache FAT. */
        {
            const VerrouBusSpi verrou(config_);
            fichier_.sync();
        }
        return true;
    }

    /* --- RAFALE : le battement est mis de cote, pas ecrit (EF-201) -------- */
    if (nb_battements_differes_ >= config_.nb_battements_differes_max) {
        ++stats_.nb_battements_differes_perdus;
        if (stats_.nb_battements_differes_perdus == 1u) {
            /* Annonce UNE fois : le run depasse la reserve de battements. On
             * continue d'enregistrer les donnees — c'est la chronologie des
             * compteurs qui devient incomplete, et on le dit. */
            annoncer((uint8_t)AIRC_EVT_DEFAUT_SYS, GRAVITE_ADVISORY,
                     (int32_t)stats_.nb_battements_produits,
                     (int32_t)config_.nb_battements_differes_max,
                     (int32_t)config_.nb_battements_differes_max,
                     maintenant_us);
        }
        return false;
    }

    const int n = airc_encoder_trame(&trame,
                                     battements_differes_[nb_battements_differes_],
                                     (size_t)JOURNAL_TRAME_BATTEMENT_O);
    if (n != (int)JOURNAL_TRAME_BATTEMENT_O) {
        poser_defaut(DefautJournal::PROTOCOLE_INATTENDU, maintenant_us);
        return false;
    }
    ++nb_battements_differes_;
    return true;
}

bool Journal::ecrire_battements_differes()
{
    bool tout_ok = true;
    for (uint16_t i = 0; i < nb_battements_differes_; ++i) {
        if (!ecrire_octets(battements_differes_[i], JOURNAL_TRAME_BATTEMENT_O)) {
            tout_ok = false;
            break;
        }
        ++stats_.nb_trames_ecrites;
        /* ENF-104 — defaut D7 : jusqu'a plusieurs milliers de battements
         * differes sont ecrits ici, a la fermeture, l'un apres l'autre. */
        respirer();
    }
    nb_battements_differes_ = 0u;
    return tout_ok;
}

bool Journal::ecrire_pied(uint64_t maintenant_us, bool fin_normale)
{
    StatsTampon st;
    tampon_->lire_stats(st);

    AircTrame trame{};
    trame.type     = (uint8_t)AIRC_T_PIED;
    trame.sequence = sequenceur_->suivante();

    AircPiedRun& p = trame.u.pied;
    p.duree_us = (maintenant_us > t0_run_us_)
                     ? (uint32_t)(maintenant_us - t0_run_us_) : 0u;

    /* Trames du run = celles que le journal a fabriquees (en-tete, battements,
     * evenements) + celles que le tampon lui a remises depuis l'ouverture.
     * Le +1 anticipe le pied lui-meme, qui est en train d'etre ecrit. */
    const uint32_t trames_tampon =
        st.nb_trames_consommees - stats_tampon_ouverture_.nb_trames_consommees;
    p.nb_trames_ecrites = stats_.nb_trames_ecrites + trames_tampon + 1u;

    /* Echantillons perdus PENDANT CE RUN : la difference des cumuls du tampon.
     * Les pertes anterieures a l'ouverture concernent des donnees plus vieilles
     * que le pre-declenchement — elles ne font pas partie de ce run. */
    p.nb_echantillons_perdus =
        st.nb_echantillons_perdus - stats_tampon_ouverture_.nb_echantillons_perdus;

    p.fin_normale = fin_normale ? 1u : 0u;

    return ecrire_trame(trame);
}

/* ===========================================================================
 *  Annonce et defauts — CDC ENF-306
 * ========================================================================= */

void Journal::annoncer(uint8_t type_evenement, uint8_t gravite,
                       int32_t valeur_a, int32_t valeur_b, int32_t seuil,
                       uint64_t maintenant_us)
{
    AircEvenement evenement{};
    evenement.t0_us            = t0_relatif_us(maintenant_us);
    evenement.type             = type_evenement;
    evenement.gravite          = gravite;
    evenement.drapeaux_qualite = drapeaux_qualite_;
    /* CDC EF-410 : une detection journalise les valeurs qui l'ont declenchee,
     * afin d'etre rejugee apres coup. */
    evenement.valeur_a = valeur_a;
    evenement.valeur_b = valeur_b;
    evenement.seuil    = seuil;

    if (rappel_ != nullptr) {
        rappel_(evenement, contexte_rappel_);
    }

    /* Ecriture dans le log si un fichier est ouvert. Le garde-fou `dans_annonce_`
     * coupe la recursion : une ecriture qui echoue pose un defaut, qui annonce,
     * qui voudrait ecrire. */
    if (!dans_annonce_ && fichier_) {
        dans_annonce_ = true;
        AircTrame trame{};
        trame.type       = (uint8_t)AIRC_T_EVT;
        trame.sequence   = sequenceur_->suivante();
        trame.u.evenement = evenement;
        (void)ecrire_trame(trame);
        dans_annonce_ = false;
    }
}

void Journal::poser_defaut(DefautJournal defaut, uint64_t maintenant_us)
{
    if (defaut_ == defaut) {
        return;   /* deja annonce : on ne noie pas l'operateur sous les repetitions */
    }
    defaut_ = defaut;

    uint8_t gravite = GRAVITE_CAUTION;
    if (defaut == DefautJournal::CARTE_ABSENTE ||
        defaut == DefautJournal::MONTAGE_REFUSE ||
        defaut == DefautJournal::MONTAGE_NON_TENTE ||
        defaut == DefautJournal::CARTE_SATUREE ||
        defaut == DefautJournal::ECRITURE_ECHOUEE ||
        defaut == DefautJournal::APPEL_HORS_COEUR_0 ||
        defaut == DefautJournal::TAMPON_DESYNCHRONISE) {
        gravite = GRAVITE_WARNING;
    }

    annoncer((uint8_t)AIRC_EVT_DEFAUT_SYS, gravite,
             (int32_t)defaut, (int32_t)stats_.nb_echecs_ecriture,
             (int32_t)config_.marge_carte_min_o, maintenant_us);

    /* Un defaut n'interrompt pas une fermeture en cours : fermer_run() va
     * jusqu'au bout en best effort, parce qu'un pied de run ecrit vaut mieux
     * qu'un fichier abandonne. L'etat DEFAUT bloque en revanche l'ouverture
     * d'un nouveau run. */
    if (etat_ == EtatJournal::PRET || etat_ == EtatJournal::INACTIF) {
        etat_ = EtatJournal::DEFAUT;
    }
}

/* ===========================================================================
 *  Cycle de vie d'un run
 * ========================================================================= */

bool Journal::preparer_fichier()
{
    if (fichier_ && entete_ecrite_) {
        return true;
    }
    if (!fichier_) {
        if (!creer_dossier_run()) { return false; }
        if (!ouvrir_fichier())    { return false; }
    }
    if (!entete_ecrite_) {
        if (!ecrire_entete()) { return false; }
    }
    return true;
}

bool Journal::ouvrir_run(const AircEnteteRun& entete,
                         const AircIncert& incert,
                         const HorodatageRtc& horodatage,
                         uint64_t maintenant_us)
{
    if (etat_ != EtatJournal::PRET) {
        return false;
    }
    if (tampon_->desynchronise()) {
        poser_defaut(DefautJournal::TAMPON_DESYNCHRONISE, maintenant_us);
        return false;
    }

    entete_          = entete;
    incert_          = incert;
    horodatage_run_  = horodatage;
    t0_run_us_       = maintenant_us;
    prochain_battement_us_ = maintenant_us + config_.periode_battement_us;
    confirmations_tension_ = 0u;
    vidange_faite_   = false;
    entete_ecrite_   = false;
    alerte_tampon_active_ = false;
    nb_battements_differes_ = 0u;

    /* Le nom du run est fige DES MAINTENANT, meme en RAFALE ou le dossier ne
     * sera cree qu'a la fermeture : l'OLED et la voie montante doivent pouvoir
     * dire ou va le run pendant qu'il tourne, pas apres. Le suffixe peut encore
     * changer si le dossier existe deja (collision de seconde RTC). */
    composer_nom_dossier(0u);

    /* Instantane des compteurs du tampon : le pied de run publiera des ecarts,
     * pas des cumuls depuis le demarrage de la carte. */
    tampon_->lire_stats(stats_tampon_ouverture_);

    if (config_.mode == ModeJournal::CONTINU) {
        if (!preparer_fichier()) {
            return false;
        }
    }
    /* En RAFALE : aucun acces a la carte ici. EF-201 dit « sans AUCUNE
     * ecriture sur carte SD pendant le run », et l'ouverture du run EST le
     * debut du run. */

    /* ⚠️ C'est ici que le pre-declenchement se materialise : les >= 10 s
     * anterieures, jusque-la intouchables par le consommateur, deviennent
     * consommables et partiront dans ce fichier (CDC EF-203). */
    tampon_->liberer_retention();

    etat_ = EtatJournal::RUN_OUVERT;

    annoncer((uint8_t)AIRC_EVT_DEBUT_RUN, GRAVITE_INFO,
             (int32_t)tampon_->pre_declenchement_garanti_s(),
             (int32_t)tampon_->remplissage_pct(),
             0, maintenant_us);
    return true;
}

void Journal::definir_rappel_progression(RappelProgression rappel, void* contexte)
{
    progression_          = rappel;
    contexte_progression_ = contexte;
}

void Journal::respirer()
{
    if (progression_ != nullptr) {
        progression_(contexte_progression_);
    }
}

uint32_t Journal::vider(uint32_t nb_blocs_max, bool exiger_bloc_plein)
{
    uint32_t total = 0u;

    for (uint32_t i = 0; i < nb_blocs_max; ++i) {
        if (exiger_bloc_plein &&
            tampon_->octets_disponibles() < config_.taille_bloc_o) {
            break;   /* CDC EF-202 : on ecrit par blocs, pas au fil de l'eau */
        }

        const uint8_t* debut = nullptr;
        const uint32_t n = tampon_->reserver_bloc(&debut, config_.taille_bloc_o);
        if (n == 0u || debut == nullptr) {
            break;
        }

        const bool ok = ecrire_octets(debut, n);
        /* Le bloc est libere dans TOUS les cas : le garder verrouille
         * empecherait le producteur d'ecraser quoi que ce soit et ferait
         * refuser des donnees neuves indefiniment. */
        tampon_->liberer_bloc();

        /* ⚠️ CDC ENF-104 — defaut D7. UN bloc vient d'etre ecrit : 5 a 40 ms.
         * Une vidange complete en enchaine jusqu'a 128, soit potentiellement
         * plus que les 8 s du chien de garde. On respire ICI, a chaque bloc,
         * et non a la fin : a la fin il serait deja trop tard. */
        respirer();

        if (!ok) {
            break;
        }

        total += n;
        ++stats_.nb_blocs_ecrits;
    }
    return total;
}

bool Journal::servir(uint64_t maintenant_us)
{
    if (etat_ == EtatJournal::INACTIF || etat_ == EtatJournal::DEFAUT) {
        return false;
    }

    if (tampon_->desynchronise()) {
        poser_defaut(DefautJournal::TAMPON_DESYNCHRONISE, maintenant_us);
        return false;
    }

    if (etat_ != EtatJournal::RUN_OUVERT) {
        return true;   /* rien a faire hors run : le tampon garde sa retention */
    }

    /* --- battement — CDC EF-207 ------------------------------------------ */
    if (maintenant_us >= prochain_battement_us_) {
        (void)produire_battement(maintenant_us);
        prochain_battement_us_ += config_.periode_battement_us;
        if (prochain_battement_us_ <= maintenant_us) {
            /* On a pris du retard (ecriture longue, run tres charge). On se
             * recale sur l'instant courant plutot que de rattraper en rafale :
             * une salve de battements ne dit rien de plus et coute des octets. */
            prochain_battement_us_ = maintenant_us + config_.periode_battement_us;
        }
    }

    /* --- vidange — CDC EF-202 -------------------------------------------- */
    if (config_.mode == ModeJournal::CONTINU) {
        (void)vider(JOURNAL_BLOCS_MAX_PAR_SERVICE, true);
    }

    /* --- saturation du tampon — CDC EF-406, avec hysteresis EF-409 -------- */
    const uint8_t remplissage = tampon_->remplissage_pct();
    if (!alerte_tampon_active_ && remplissage >= config_.seuil_tampon_pct) {
        alerte_tampon_active_ = true;
        annoncer((uint8_t)AIRC_EVT_DEFAUT_SYS, GRAVITE_CAUTION,
                 (int32_t)remplissage, (int32_t)tampon_->capacite_o(),
                 (int32_t)config_.seuil_tampon_pct, maintenant_us);
    } else if (alerte_tampon_active_ &&
               remplissage + config_.hysteresis_tampon_pct < config_.seuil_tampon_pct) {
        alerte_tampon_active_ = false;
    }

    return defaut_ == DefautJournal::AUCUN;
}

bool Journal::fermer_run(uint64_t maintenant_us, bool fin_normale)
{
    if (etat_ != EtatJournal::RUN_OUVERT) {
        return false;
    }

    /* ⚠️ CDC ENF-104 — defaut D7. Tout ce qui suit est LONG : creation de
     * fichier, ecriture d'en-tete, vidange complete (jusqu'a 128 blocs),
     * battements differes, pied, fermeture de fichier. Le chien de garde de la
     * tache appelante ne se rearme que dans sa boucle, et elle n'y reviendra
     * pas avant la fin. On respire donc a chaque etape ; sans cela, un
     * redemarrage `panic` couperait exactement l'operation qui sauve la fin du
     * run (ENF-308, EF-208). */
    respirer();

    /* En RAFALE, c'est ici que le fichier nait. En CONTINU c'est deja fait. */
    const bool fichier_pret = preparer_fichier();
    respirer();

    if (fichier_pret) {
        /* Vidange complete. La borne couvre la totalite du tampon : ce n'est
         * pas une boucle infinie deguisee, c'est une borne calculee. */
        const uint32_t blocs_max =
            (tampon_->capacite_o() / config_.taille_bloc_o) + 2u;
        (void)vider(blocs_max, false);

        if (config_.mode == ModeJournal::RAFALE) {
            (void)ecrire_battements_differes();
        }

        /* L'evenement de fin de run est ecrit AVANT le pied : le pied doit
         * rester la derniere trame du fichier, c'est ce qui rend sa presence
         * ou son absence lisible sans rien parcourir (EF-208). */
        annoncer((uint8_t)AIRC_EVT_FIN_RUN, GRAVITE_INFO,
                 (int32_t)(maintenant_us > t0_run_us_
                               ? (uint32_t)((maintenant_us - t0_run_us_) / 1000u) : 0u),
                 (int32_t)stats_.nb_blocs_ecrits,
                 fin_normale ? 1 : 0,
                 maintenant_us);

        /* ⚠️ LE PIED DE RUN — CDC EF-208. C'est lui, et lui seul, qui distingue
         * une fin normale d'une coupure d'alimentation : un fichier sans pied
         * a ete interrompu, un point c'est tout. */
        (void)ecrire_pied(maintenant_us, fin_normale);
        respirer();
    } else {
        /* Sans fichier, l'annonce ne peut plus aller que vers la radio et
         * l'OLED — et c'est deja mieux que rien. */
        annoncer((uint8_t)AIRC_EVT_FIN_RUN, GRAVITE_INFO, 0,
                 (int32_t)stats_.nb_blocs_ecrits, fin_normale ? 1 : 0,
                 maintenant_us);
    }

    fermer_fichier();   /* fsync + fermeture : encore un blocage SD */
    respirer();
    entete_ecrite_ = false;

    /* Le pre-declenchement se rearme immediatement : le run suivant doit
     * pouvoir demarrer sans qu'on ait rien a faire (CDC EF-203). */
    tampon_->armer_retention();

    /* ⚠️ LA RELECTURE D'ESPACE LIBRE A ETE RETIREE D'ICI — 1er septembre 2026.
     *
     * Il y avait `relever_espace_libre()` a cet endroit. Le risque etait
     * calcule depuis le 6 aout (`premier-allumage.md` §5.d, « 50 ms a
     * plusieurs secondes ») ; il est desormais MESURE, et il est bien pire que
     * l'estimation pessimiste :
     *
     *     [spi2] detention_max = 17 254 662 us   (plafond 8 000)
     *
     * 17,25 secondes de bus SPI partage retenu, soit 2 157 fois le plafond.
     * La cause est `freeClusterCount()` (relever_espace_libre, plus haut) :
     * il parcourt toute la table d'allocation d'un volume FAT32 de 29 Go.
     *
     * Pourquoi ICI etait le pire endroit possible : a la fermeture d'un run,
     * les quatre taches TOURNENT ENCORE. Le coeur 1 ne peut plus lire la
     * centrale pendant tout le parcours, et son FIFO materiel ne tient que
     * 16 ms. On perdrait la voie inertielle entiere — et on la perdrait a la
     * FIN du run, c'est-a-dire sur la partie qui compte le plus.
     *
     * ⚠️ Ce n'est pas visible aujourd'hui : `DEBORDEMENTS_FIFO = 0` UNIQUEMENT
     * parce que le QMI8658 est muet (defaut A02) et ne remplit rien. Le jour
     * ou A02 tombe, ce chemin devient une perte de donnees silencieuse. On le
     * ferme AVANT, pendant qu'il est encore theorique.
     *
     * Ce qu'on perd en le retirant : RIEN. `octets_libres_` est tenu par
     * soustraction a chaque ecriture (`journal.cpp`, ecrire_bloc : `-=
     * taille_o`), et cette soustraction est EXACTE dans un cycle
     * d'alimentation — rien d'autre que nous n'ecrit sur cette carte. La
     * relecture ne corrigeait donc aucune derive : elle recalculait a grands
     * frais un nombre deja juste.
     *
     * Le releve subsiste a l'INITIALISATION (`initialiser()`), ou il est
     * legitime : `demarrer()` est monotache, aucune tache n'est creee, aucun
     * echantillon ne peut etre perdu. C'est la, et seulement la, qu'on peut
     * payer le parcours de la table — et c'est la qu'il sert, pour le controle
     * de marge qui produit CARTE_SATUREE. */

    etat_ = (defaut_ == DefautJournal::AUCUN) ? EtatJournal::PRET
                                              : EtatJournal::DEFAUT;
    t0_run_us_ = 0u;
    return defaut_ == DefautJournal::AUCUN;
}

/* ===========================================================================
 *  Vidange d'urgence — CDC ENF-308
 * ========================================================================= */

bool Journal::surveiller_tension(uint64_t maintenant_us, uint16_t tension_mv)
{
    if (etat_ != EtatJournal::RUN_OUVERT || vidange_faite_) {
        return false;
    }

    if (tension_mv < config_.tension_vidange_mv) {
        if (confirmations_tension_ < 255u) {
            ++confirmations_tension_;
        }
        /* CDC EF-409 : N confirmations consecutives. Une seule mesure basse est
         * un appel de courant, pas une batterie qui lache — et une vidange
         * declenchee a tort coupe le run. */
        if (confirmations_tension_ >= config_.confirmations_tension) {
            return vidange_urgence(maintenant_us, tension_mv);
        }
    } else if (confirmations_tension_ > 0u) {
        /* Hysteresis au retour : le compteur redescend au lieu de retomber a
         * zero d'un coup, pour qu'une tension qui oscille autour du seuil ne
         * remette pas la detection a neuf a chaque alternance. */
        --confirmations_tension_;
    }
    return false;
}

bool Journal::vidange_urgence(uint64_t maintenant_us, uint16_t tension_mv)
{
    if (etat_ != EtatJournal::RUN_OUVERT) {
        return false;
    }

    vidange_faite_ = true;
    ++stats_.nb_vidanges_urgence;

    /* ENF-104 — defaut D7 : la vidange d'urgence est LE chemin long par
     * excellence (en RAFALE, 4 Mo a ecrire d'un coup). Voir `fermer_run`. */
    respirer();

    /* Le fichier est prepare AVANT l'annonce : en RAFALE il n'existe pas
     * encore, et un evenement de sous-tension qui n'irait pas dans le log
     * n'aurait plus aucune valeur a l'analyse. */
    (void)preparer_fichier();

    annoncer((uint8_t)AIRC_EVT_DEFAUT_SYS, GRAVITE_WARNING,
             (int32_t)tension_mv,
             (int32_t)tampon_->remplissage_pct(),
             (int32_t)config_.tension_vidange_mv,
             maintenant_us);

    /* La fin est declaree NORMALE : le run se termine par une fermeture
     * maitrisee, et c'est l'evenement ci-dessus qui en donne la cause. Une
     * vraie coupure d'alimentation, elle, ne laisse aucun pied de run — c'est
     * ainsi qu'on les distingue (CDC EF-208). */
    return fermer_run(maintenant_us, true);
}

/* ===========================================================================
 *  Supervision
 * ========================================================================= */

void Journal::mettre_a_jour_supervision(uint16_t drapeaux_qualite,
                                        uint8_t etat_systeme,
                                        uint8_t charge_cpu_pct)
{
    drapeaux_qualite_ = drapeaux_qualite;
    etat_systeme_     = etat_systeme;
    charge_cpu_pct_   = charge_cpu_pct;
}

void Journal::lire_stats(StatsJournal& sortie) const
{
    sortie = stats_;
}

}  /* namespace airc */
