/* ===========================================================================
 *  AI_RC — tampon circulaire PSRAM, frontiere entre les deux coeurs
 *
 *  CDC rev. G : EF-201, EF-202, EF-203, EF-406, ENF-101, ENF-106, ENF-306,
 *               EX-03, EX-11.
 *  Voir aussi decoupage.md §1 et stack.md §2.4.
 *
 *  CE QUE C'EST
 *    Une file d'octets circulaire, allouee UNE FOIS dans la PSRAM externe et
 *    plus jamais ensuite (ENF-101). Elle porte des TRAMES DEJA ENCODEES par
 *    airc_encoder_trame() : le coeur 1 encode, le coeur 0 ecrit les octets tels
 *    quels sur la carte SD. Aucune serialisation n'est ecrite a la main, ni
 *    ici, ni dans le journal.
 *
 *  QUI PARLE A QUI
 *    PRODUCTEUR UNIQUE  coeur 1, temps reel. publier(). NE BLOQUE JAMAIS.
 *    CONSOMMATEUR UNIQUE coeur 0, best effort. reserver_bloc()/liberer_bloc().
 *    Aucun verrou, aucune section critique, aucune desactivation d'interruption.
 *
 *  ⚠️ CE QU'ON JETTE, ON LE COMPTE — CDC ENF-306
 *    Quand le tampon est plein le producteur ECRASE les plus vieilles trames
 *    plutot que de bloquer ou de perdre la donnee fraiche. Chaque trame
 *    ecartee est comptee, par source, EN ECHANTILLONS, et le total part dans
 *    le pied de run (AircPiedRun.nb_echantillons_perdus). Un manque est donc
 *    toujours CHIFFRABLE — jamais silencieux.
 *
 *  PRE-DECLENCHEMENT — CDC EF-203
 *    Le tampon garde en permanence une RETENTION : le consommateur ne peut pas
 *    consommer les N derniers octets ecrits. N est calcule depuis le debit
 *    nominal et la duree de pre-declenchement de la configuration. Au
 *    declenchement du run, liberer_retention() ouvre la vanne : les >= 10 s
 *    anterieures sont encore la et partent dans le fichier de run. C'est
 *    gratuit, c'est une consequence du tampon circulaire, et c'est ce qui fait
 *    qu'on ne rate jamais un lancement.
 *
 *  POURQUOI DES POSITIONS SUR 32 BITS ET NON SUR 64
 *    L'ESP32-S3 (Xtensa LX7) n'a pas d'acces atomique 64 bits sans verrou :
 *    std::atomic<uint64_t> retomberait sur libatomic, qui prend un verrou
 *    global — exactement ce que ce module doit eviter sur le coeur 1. Les
 *    positions sont donc des compteurs d'octets 32 bits qui BOUCLENT, compares
 *    par difference signee (cf. avant()). L'invariant qui rend ce choix sur :
 *    deux positions vivantes ne s'ecartent jamais de plus de `capacite`, et
 *    `capacite` est bornee a 2^30 par une assertion de compilation.
 *    ⚠️ CET INVARIANT NE VAUT QUE PAR RAPPORT A `ecriture_`. `rejet_` et
 *    `lecture_`, pris deux a deux, PEUVENT s'ecarter de plus de 2^31 : en
 *    marche nominale rien n'est jamais ecrase, donc `rejet_` ne bouge pas
 *    pendant que `lecture_` monte. Les comparer entre eux par avant() /
 *    plus_recente() s'inversait en silence apres 2^31 octets publies, soit
 *    17 h 23 min de roulage — defaut mesure par test_tampon.cpp §7 le 6 aout
 *    2026, corrige par debut_vivant() dans tampon.cpp. Toute comparaison de
 *    positions dans ce module DOIT etre ancree sur `ecriture_`.
 *    ⚠️ Ce ne sont PAS des horodatages : le temps reste en uint64_t
 *    microsecondes partout ailleurs (CDC ENF-106).
 * ========================================================================= */

#ifndef AIRC_VEHICULE_TAMPON_H
#define AIRC_VEHICULE_TAMPON_H

#include <atomic>
#include <stddef.h>
#include <stdint.h>

#include "airc_registre.h"
#include "airc_trames.h"

namespace airc {

/* ---------------------------------------------------------------------------
 *  Dimensionnement par defaut
 *
 *  CDC §4.3 (budget de croissance) : un run de phase A produit ~330 ko, le
 *  debit d'acquisition est de ~32 ko/s, et la PSRAM disponible est de 8 Mo.
 *
 *    4 Mo / 32 ko/s = 128 s de donnees               -> mode RAFALE : un run de
 *                                                       30 s (EF-201) tient 4x
 *    4 Mo / 2       = 2 Mo de retention maximale     -> 64 s de pre-declenchement
 *                                                       possibles pour 10 s exiges
 *    8 Mo - 4 Mo    = 4 Mo laisses libres            -> marge >= 50 % (ENF-201)
 *
 *  ⚠️ PUISSANCE DE DEUX OBLIGATOIRE : l'index dans le tampon est obtenu par un
 *  ET binaire et non par un modulo. Une division sur le chemin du coeur 1
 *  couterait un temps variable selon les operandes (stack.md §2.1).
 * ------------------------------------------------------------------------- */
static constexpr uint32_t TAMPON_TAILLE_DEFAUT_O = 4u * 1024u * 1024u;

/* Debit nominal de reference, phase A (CDC §4.3). Sert UNIQUEMENT a convertir
 * la duree de pre-declenchement en octets. Doit venir de la configuration
 * (CDC EX-11) : cette valeur n'est qu'un defaut documente. */
static constexpr uint32_t TAMPON_DEBIT_NOMINAL_DEFAUT_O_S = 32u * 1024u;

/* Nombre d'essais de reservation avant abandon. Une reservation echoue quand
 * le producteur a ecrase, pendant le parcours, la zone qu'on s'appretait a
 * lire. C'est borne : au-dela on rend 0 et on compte, plutot que de boucler
 * sur un coeur qui a autre chose a faire. */
static constexpr uint8_t TAMPON_ESSAIS_RESERVATION = 8u;

/* ---------------------------------------------------------------------------
 *  Codes d'erreur d'initialisation — tous ANNONCES, jamais silencieux
 * ------------------------------------------------------------------------- */
enum class ErreurTampon : uint8_t {
    AUCUNE = 0,
    DEJA_INITIALISE,      /* ENF-101 : on n'alloue qu'une fois */
    TAILLE_INVALIDE,      /* pas une puissance de deux, ou hors bornes */
    PSRAM_INDISPONIBLE,   /* ⚠️ memory_type != qio_opi : cf. platformio.ini */
    RETENTION_IMPOSSIBLE, /* le pre-declenchement demande ne tient pas */
    REGISTRE_TROP_GRAND,  /* plus de sources que de compteurs */
    NON_INITIALISE
};

struct ConfigTampon {
    uint32_t taille_o;            /* puissance de deux, >= 64 ko */
    uint32_t debit_nominal_o_s;   /* pour convertir la retention en octets */
    uint32_t pre_declenchement_s; /* CDC EF-203 — 10 s minimum */
};

/* ---------------------------------------------------------------------------
 *  Compteurs de supervision
 *
 *  Tout ce qui entre dans le tampon ressort dans exactement un compteur. C'est
 *  la meme discipline que AircAnalyseur dans commun/ : aucune trame ne
 *  disparait sans trace.
 * ------------------------------------------------------------------------- */
struct StatsTampon {
    uint32_t nb_trames_publiees;
    uint32_t nb_octets_publies;
    uint32_t nb_trames_consommees;    /* trames effectivement remises au journal */
    uint32_t nb_trames_ecartees;      /* ecrasees avant d'avoir ete lues */
    uint32_t nb_octets_ecartes;
    uint32_t nb_echantillons_perdus;  /* -> AircPiedRun.nb_echantillons_perdus */
    uint32_t nb_refus_verrou;         /* trame neuve refusee : bloc SD en vol */
    uint32_t nb_refus_trame_invalide; /* taille hors bornes ou mot de synchro absent */
    uint32_t nb_refus_desynchronise;
    uint32_t nb_trous_consommateur;   /* le consommateur a saute des octets */
    uint32_t nb_abandons_reservation;
    uint32_t nb_desynchronisations;
    /* Ecartees par source, indexees comme la table du registre (CDC EX-03 :
     * ajouter une source ne modifie pas ce fichier). */
    uint32_t ecartees_par_source[AIRC_SRC_NB_MAX];
    uint32_t ecartees_type_inconnu;
    uint32_t octets_occupes;
    uint32_t capacite_o;
    uint32_t retention_o;
    uint8_t  remplissage_pct;         /* -> AircSys.remplissage_tampon_pct */
    uint8_t  remplissage_max_pct;     /* pic sur toute la vie du tampon */
};

/* ===========================================================================
 *  Tampon
 * ========================================================================= */
class Tampon {
public:
    Tampon() = default;

    /* Non copiable : un tampon existe en un seul exemplaire et son adresse est
     * partagee entre deux taches. */
    Tampon(const Tampon&) = delete;
    Tampon& operator=(const Tampon&) = delete;

    /* --- initialisation, coeur 0, AVANT le demarrage de la tache d'acquisition
     *
     * Alloue le tampon dans la PSRAM. C'est la SEULE allocation de la vie du
     * programme cote tampon (CDC ENF-101). Rend false et renseigne
     * derniere_erreur() sur echec — jamais de repli silencieux sur la DRAM
     * interne, qui marcherait au banc et tomberait en vol (CDC ENF-306). */
    bool initialiser(const ConfigTampon& config);

    /* Remet le tampon a vide. ⚠️ A n'appeler QUE avec les deux taches
     * arretees : il n'existe pas de remise a zero atomique d'une file SPSC.
     * Usage prevu : entre deux runs, et apres une desynchronisation. */
    void reinitialiser();

    bool         pret() const { return memoire_ != nullptr; }
    ErreurTampon derniere_erreur() const { return erreur_; }
    uint32_t     capacite_o() const { return capacite_; }

    /* --- PRODUCTEUR — coeur 1 --------------------------------------------
     *
     * Publie une trame DEJA ENCODEE (sync + entete + charge + CRC), telle que
     * la rend airc_encoder() ou airc_encoder_trame().
     *
     * NE BLOQUE JAMAIS. Rend false quand la trame n'est pas entree, et dans ce
     * cas exactement un compteur de refus a ete incremente.
     *
     * Si la place manque, les plus vieilles trames sont ECARTEES — entieres,
     * jamais tronquees — et comptees par source et en echantillons. */
    bool publier(const uint8_t* trame_encodee, uint32_t taille_o);

    /* Encode puis publie. `trame.sequence` doit avoir ete alloue par le
     * sequenceur commun (cf. SequenceurTrames). Rend false si l'encodage
     * echoue — auquel cas rien n'est publie et nb_refus_trame_invalide est
     * incremente : une trame a moitie ecrite desynchroniserait tout le flux. */
    bool publier_trame(const AircTrame& trame);

    /* --- CONSOMMATEUR — coeur 0 ------------------------------------------
     *
     * Reserve un bloc CONTIGU et ALIGNE SUR DES FRONTIERES DE TRAME, pretes a
     * partir sur la carte SD sans recopie. Rend le nombre d'octets reserves,
     * 0 s'il n'y a rien de consommable.
     *
     * Le bloc rendu est protege de l'ecrasement par le producteur jusqu'a
     * liberer_bloc(). Un seul bloc peut etre en vol a la fois.
     *
     * ⚠️ Le bloc peut etre plus petit que `taille_max_o` pour trois raisons
     * legitimes : fin physique du tampon, frontiere de trame, retention de
     * pre-declenchement encore active. */
    uint32_t reserver_bloc(const uint8_t** debut, uint32_t taille_max_o);

    /* Libere le bloc reserve. A appeler APRES l'ecriture SD, qu'elle ait
     * reussi ou non : les octets sont deja comptes comme consommes, c'est au
     * journal de comptabiliser un echec d'ecriture. */
    void liberer_bloc();

    /* Octets immediatement consommables, retention deduite. */
    uint32_t octets_disponibles() const;

    /* --- PRE-DECLENCHEMENT — CDC EF-203 -----------------------------------
     *
     * armer_retention()  : le consommateur ne peut plus toucher aux N derniers
     *                      octets. Etat par defaut, hors run.
     * liberer_retention(): au declenchement du run, tout devient consommable —
     *                      donc les >= 10 s anterieures partent dans le
     *                      fichier de run. */
    void     armer_retention();
    void     liberer_retention();
    uint32_t retention_o() const { return retention_o_; }
    /* Duree reellement garantie par la retention, au debit nominal declare.
     * Le journal la journalise : une exigence tenue se chiffre. */
    uint32_t pre_declenchement_garanti_s() const;

    /* --- SUPERVISION ------------------------------------------------------ */

    /* Remplissage en pourcentage — CDC EF-406 (alerte) et AircSys. */
    uint8_t remplissage_pct() const;

    void lire_stats(StatsTampon& sortie) const;

    /* ⚠️ Vrai si le contenu du tampon n'est plus interpretable comme une suite
     * de trames. C'est un defaut de programmation, pas un aleas : il est
     * ANNONCE (CDC ENF-306) et il arrete la publication plutot que de laisser
     * ecrire des octets qui n'ont plus de sens dans un log. */
    bool desynchronise() const { return desync_.load(std::memory_order_acquire); }

private:
    /* Taille totale de la trame qui commence a `pos`, en parcourant le tampon.
     * Rend 0 si la trame n'est pas entierement disponible avant `fin`,
     * et TAILLE_DESYNC si le mot de synchro n'est pas au rendez-vous. */
    static constexpr uint32_t TAILLE_DESYNC = 0xFFFFFFFFu;
    uint32_t taille_trame_a(uint32_t pos, uint32_t fin) const;

    /* Comptabilise UNE trame ecartee : par source (via le registre) et en
     * echantillons. */
    void comptabiliser_ecart(uint32_t pos, uint32_t taille_o);

    uint8_t  lire_octet(uint32_t pos) const { return memoire_[pos & masque_]; }
    void     signaler_desynchronisation();
    static void ajouter_saturant(std::atomic<uint32_t>& compteur, uint32_t n);

    /* Tampon de passage pour LA seule trame qui ne peut pas etre rendue en
     * place : celle qui franchit la fin physique du tampon circulaire. Sans
     * lui, le consommateur se bloquerait a chaque tour de tampon sur une trame
     * qu'il ne peut ni rendre contigue ni sauter. Taille fixe, membre : aucune
     * allocation (CDC ENF-101). */
    uint8_t  bloc_passage_[AIRC_TRAME_MAX];

    uint8_t* memoire_  = nullptr;
    uint32_t capacite_ = 0;
    uint32_t masque_   = 0;
    uint32_t retention_o_ = 0;
    uint32_t debit_nominal_o_s_ = 0;
    ErreurTampon erreur_ = ErreurTampon::NON_INITIALISE;

    /* --- positions, en octets cumules (elles BOUCLENT, cf. en-tete) ------- */
    std::atomic<uint32_t> ecriture_{0};   /* ecrit par le producteur seul */
    std::atomic<uint32_t> intention_{0};  /* fin de l'ecriture en cours       */
    std::atomic<uint32_t> rejet_{0};      /* plus vieille position encore vivante */
    std::atomic<uint32_t> lecture_{0};    /* ecrit par le consommateur seul */
    std::atomic<uint32_t> verrou_debut_{0};
    std::atomic<uint32_t> verrou_actif_{0};
    std::atomic<uint32_t> retention_active_{0};
    std::atomic<uint32_t> desync_{0};

    /* --- compteurs ------------------------------------------------------- */
    std::atomic<uint32_t> nb_trames_publiees_{0};
    std::atomic<uint32_t> nb_octets_publies_{0};
    std::atomic<uint32_t> nb_trames_consommees_{0};
    std::atomic<uint32_t> nb_trames_ecartees_{0};
    std::atomic<uint32_t> nb_octets_ecartes_{0};
    std::atomic<uint32_t> nb_echantillons_perdus_{0};
    std::atomic<uint32_t> nb_refus_verrou_{0};
    std::atomic<uint32_t> nb_refus_trame_invalide_{0};
    std::atomic<uint32_t> nb_refus_desynchronise_{0};
    std::atomic<uint32_t> nb_trous_consommateur_{0};
    std::atomic<uint32_t> nb_abandons_reservation_{0};
    std::atomic<uint32_t> nb_desynchronisations_{0};
    std::atomic<uint32_t> ecartees_par_source_[AIRC_SRC_NB_MAX];
    std::atomic<uint32_t> ecartees_type_inconnu_{0};
    std::atomic<uint32_t> remplissage_max_pct_{0};
};

/* ===========================================================================
 *  SequenceurTrames — CDC EF-206
 *
 *  « Chaque trame DOIT porter un numero de sequence. »
 *
 *  ⚠️ UN SEUL compteur pour tout le vehicule. Le coeur 1 numerote les trames
 *  d'acquisition, le coeur 0 numerote l'en-tete, les battements et le pied :
 *  si chacun tenait sa propre suite, le PC verrait deux suites entrelacees et
 *  ne pourrait plus chiffrer les trous — ce qui viderait EF-207 de son sens.
 *
 *  Le compteur interne est sur 32 bits : c'est la largeur que le Xtensa LX7
 *  sait incrementer atomiquement sans verrou. La sequence emise est sa
 *  troncature sur 16 bits, comme le veut le protocole.
 * ========================================================================= */
class SequenceurTrames {
public:
    uint16_t suivante() {
        return (uint16_t)(compteur_.fetch_add(1u, std::memory_order_relaxed) & 0xFFFFu);
    }
    void reinitialiser() { compteur_.store(0u, std::memory_order_relaxed); }

private:
    std::atomic<uint32_t> compteur_{0};
};

/* ===========================================================================
 *  CompteursSources — CDC EF-207
 *
 *  Les compteurs CUMULES par source, alimentes par l'acquisition (coeur 1) et
 *  lus par le journal (coeur 0) pour la trame de battement. C'est ce qui rend
 *  un log tronque exploitable et les manques chiffrables.
 *
 *  Compteurs SATURANTS (robustesse.md §6) : un compteur qui repasse a zero
 *  ment. A 4 kHz, la saturation d'un uint32 arrive au bout de 12 jours de
 *  roulage continu — bien au-dela de tout run.
 * ========================================================================= */
class CompteursSources {
public:
    /* ⚠️ Le constructeur par defaut de std::atomic ne met PAS a zero avant
     * C++20 : un tableau d'atomiques nait avec des valeurs indeterminees. Il
     * est donc initialise explicitement ici — un compteur cumule qui demarre
     * sur du bruit produirait un battement faux, donc un manque mal chiffre. */
    CompteursSources() { reinitialiser(); }

    /* Appele par le coeur 1 apres chaque lot d'echantillons acquis. */
    void enregistrer(uint8_t id_source, uint32_t nb_echantillons);

    /* Cumul pour une source. 0 si la source n'est pas au registre. */
    uint32_t lire(uint8_t id_source) const;

    void reinitialiser();

private:
    /* Index dans la table du registre, -1 si inconnue. Aucun switch sur une
     * liste de capteurs codee en dur : CDC §4.2 l'interdit explicitement. */
    static int index_de(uint8_t id_source);

    std::atomic<uint32_t> cumul_[AIRC_SRC_NB_MAX];
};

/* Comparaison de positions circulaires. `a` est avant `b` si la distance qui
 * les separe, prise dans le sens croissant, est strictement inferieure a la
 * moitie de l'espace des positions. Arithmetique non signee uniquement : pas
 * de conversion vers int32_t, qui serait definie par l'implementation. */
static inline bool avant(uint32_t a, uint32_t b)
{
    return (uint32_t)((uint32_t)(b - a) - 1u) < 0x7FFFFFFFu;
}

static inline uint32_t plus_recente(uint32_t a, uint32_t b)
{
    return avant(a, b) ? b : a;
}

}  /* namespace airc */

#endif /* AIRC_VEHICULE_TAMPON_H */
