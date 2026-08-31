/* ===========================================================================
 *  AI_RC — pilote GNSS u-blox, protocole UBX BINAIRE
 *
 *  Pourquoi ce fichier existe alors qu'il existe des bibliotheques GPS :
 *  les bibliotheques grand public decodent du NMEA. Le NMEA rend mal nos DEUX
 *  donnees les plus precieuses — la vitesse Doppler 3D et la qualite reelle du
 *  fix. En NMEA la vitesse arrive en noeuds arrondis au centieme, la precision
 *  estimee est absente, le C/N0 par satellite est disperse sur plusieurs
 *  phrases, et le modele dynamique n'est pas configurable du tout.
 *  Voir stack.md §5 « les bibliotheques qu'on prend, et celles qu'on ecrit ».
 *
 *  ⚠️ LE PIEGE SILENCIEUX DU PROJET — CDC EF-104
 *
 *      Le modele dynamique DOIT etre « Airborne < 4 g » (dynModel = 8).
 *      Sans lui, le filtre interne du recepteur ECRETE la vitesse et les
 *      accelerations : la sortie reste lisse, plausible, datee — et FAUSSE.
 *      Rien ne le signale.
 *
 *      Consequence de conception, et c'est la raison d'etre de la moitie de ce
 *      module : ECRIRE NE PROUVE RIEN. Un ACK prouve que le recepteur a accepte
 *      le message, pas que le reglage est en vigueur. La configuration est donc
 *      RELUE depuis le recepteur, et c'est la valeur RELUE — jamais la valeur
 *      ecrite — qui alimente `modele_dyn_gnss_confirme` de l'en-tete de run.
 *
 *  Exigences servies : EF-104, EF-105, EF-106, EF-205, EF-405, EF-615,
 *                      EF-101c, ENF-101, ENF-106, ENF-301, ENF-306, EX-05,
 *                      EX-11.
 *
 *  Discipline C++ (stack.md §4) : -fno-exceptions -fno-rtti, aucune allocation
 *  apres l'initialisation, aucun conteneur STL, aucun printf, temps en
 *  uint64_t microsecondes.
 *  ========================================================================= */

#ifndef AIRC_GNSS_UBX_H
#define AIRC_GNSS_UBX_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <atomic>

#include "airc_trames.h"
#include "airc_plausibilite.h"

namespace airc {

/* ---------------------------------------------------------------------------
 *  Dimensions fixes — CDC ENF-101, aucune allocation
 * ------------------------------------------------------------------------- */

/* Plus grande charge UBX acceptee. Dimensionnee sur la plus grosse trame que
 * NOUS activons :
 *   UBX-NAV-SAT = 8 octets d'en-tete + 12 par satellite.
 *   Un M10 multi-constellation suit couramment 40 satellites :
 *   8 + 40 x 12 = 488 octets. 1024 laisse un facteur 2.
 * Une longueur annoncee au-dela est traitee comme une CORRUPTION : le message
 * n'est pas avale, l'analyseur se resynchronise immediatement. */
#define AIRC_UBX_CHARGE_MAX          1024u

/* Sentinelle « C/N0 non disponible » pour AircGnss.cn0_moyen_dbhz.
 * ⚠️ Il n'existe PAS de valeur neutre pour un C/N0 : 0 dBHz est une valeur
 * plausible (recepteur aveugle). Publier 0 quand on ne sait pas serait
 * exactement la faute que le projet interdit — une valeur fausse presentee
 * comme juste. 255 est hors du domaine physique (0-64 dBHz) et le PC DOIT le
 * lire comme « inconnu ». CDC ENF-306. */
#define AIRC_GNSS_CN0_INCONNU        255u

/* Modele dynamique exige — CDC EF-104. */
#define AIRC_UBX_DYNMODEL_AIRBORNE4G   8u

/* Age maximal d'un UBX-NAV-SAT pour que son C/N0 soit encore publiable.
 * Au-dela, le C/N0 devient AIRC_GNSS_CN0_INCONNU : un C/N0 perime presente
 * comme courant est un mensonge, et c'est precisement la covariable qui doit
 * dire si le GNSS decroche (CDC EF-615). */
#define AIRC_GNSS_CN0_AGE_MAX_US   3000000u

/* Bornes de validite d'un intervalle PPS, en microsecondes.
 * ⚠️ Bornes d'IMPOSSIBILITE PHYSIQUE (CDC ENF-302), pas de statistique : un
 * quartz d'ESP32 derive de quelques dizaines de ppm, jamais de 10 %. Un
 * intervalle hors de ces bornes n'est pas une horloge qui derive, c'est un
 * front parasite ou une impulsion manquee. */
#define AIRC_PPS_INTERVALLE_MIN_US  900000u
#define AIRC_PPS_INTERVALLE_MAX_US 1100000u

/* ---------------------------------------------------------------------------
 *  EX-05 — les bus derriere une interface abstraite
 *
 *  Le pilote ne connait ni l'UART d'ESP-IDF, ni Arduino, ni le numero de
 *  broche. Il connait ce port. Consequences directes :
 *    - le meme code se teste sur un poste de developpement, sur un fichier de
 *      capture ou sur un fuzzer, sans carte ;
 *    - changer le GNSS de bus (UART2, USB) ne touche pas une ligne d'ici.
 * ------------------------------------------------------------------------- */
class PortSerie {
public:
    virtual ~PortSerie() {}

    /* Lit au plus `taille` octets SANS BLOQUER. Retourne le nombre d'octets
     * lus (0 si rien de disponible), ou une valeur negative en cas d'erreur
     * de bus. */
    virtual int lire(uint8_t *dest, size_t taille) = 0;

    /* Ecrit `taille` octets. Retourne le nombre d'octets ecrits, ou negatif.
     * Appele uniquement depuis la configuration (contexte ②), jamais depuis
     * le chemin d'acquisition. */
    virtual int ecrire(const uint8_t *source, size_t taille) = 0;

    /* Change le debit du port hote. Retourne false si le port ne sait pas le
     * faire — le pilote traite alors ce debit comme non testable au lieu de
     * supposer qu'il a fonctionne. */
    virtual bool regler_debit(uint32_t bauds) = 0;

    /* Jette les octets en attente en reception. Utilise apres un changement
     * de debit : ce qui reste dans la file a ete recu a l'ancien debit, donc
     * c'est du bruit. */
    virtual void vider_reception() = 0;
};

/* Horloge monotone du systeme, en microsecondes — CDC ENF-106.
 * Injectee plutot qu'appelee directement : c'est ce qui rend le pilote
 * rejouable hors cible. */
typedef uint64_t (*HorlogeUs)(void);

/* ---------------------------------------------------------------------------
 *  Journalisation — CDC ENF-306 « tout mode degrade est explicite, annonce et
 *  journalise ».
 *
 *  Le journal transporte un CODE et une VALEUR, jamais une chaine formatee :
 *    - aucun printf, donc aucune allocation ni duree variable (stack.md §4) ;
 *    - le format d'affichage appartient a l'appelant (OLED, USB, trame EVT) ;
 *    - un code entier se journalise tel quel dans un AircEvenement.
 *
 *  ⚠️ REGLE : le journal n'est appele QUE depuis configurer() et
 *  reverifier_modele_dynamique(), c'est-a-dire hors du chemin temps reel.
 *  alimenter() ne journalise JAMAIS — il ne fait qu'incrementer des compteurs.
 * ------------------------------------------------------------------------- */
enum class EvenementGnss : uint8_t {
    SONDAGE_DEBIT           = 1,  /* valeur = bauds essayes */
    MODULE_IDENTIFIE        = 2,  /* valeur = version de protocole x100 */
    MODULE_NON_IDENTIFIE    = 3,  /* valeur = nombre de debits essayes */
    PROTOCOLE_TROP_ANCIEN   = 4,  /* valeur = protver x100 — pas de NAV-PVT */
    VOIE_VALSET             = 5,  /* valeur = protver x100 */
    VOIE_HERITEE            = 6,  /* valeur = protver x100 */
    DEBIT_RETENU            = 7,  /* valeur = bauds */
    DEBIT_INSUFFISANT       = 8,  /* valeur = octets/s requis */
    NAK_RECU                = 9,  /* valeur = (classe << 8) | identifiant */
    ACK_ABSENT              = 10, /* valeur = (classe << 8) | identifiant */
    MODELE_DYN_ECRIT        = 11, /* valeur = valeur ecrite */
    MODELE_DYN_RELU         = 12, /* valeur = valeur RELUE */
    MODELE_DYN_CONFIRME     = 13, /* valeur = valeur relue — EF-104 tenue */
    MODELE_DYN_NON_CONFIRME = 14, /* ⚠️ valeur = relue, ou -1 si pas de reponse */
    CADENCE_RELUE           = 15, /* valeur = periode de mesure en ms */
    CADENCE_NON_CONFIRMEE   = 16, /* valeur = periode demandee en ms */
    PVT_ACTIF               = 17, /* valeur = nombre de PVT vus a la config */
    PVT_ABSENT              = 18, /* valeur = duree d'attente en ms */
    SAT_ABSENT              = 19, /* valeur = duree d'attente en ms — C/N0 inconnu */
    PPS_CONFIGUREE          = 20, /* valeur = periode en us */
    PARAMETRE_REFUSE        = 21  /* valeur = code du parametre invalide */
};

/* Libelle humain d'un evenement. Chaine statique, jamais NULL. */
const char *gnss_libelle(EvenementGnss evenement);

typedef void (*JournalGnss)(void *contexte, EvenementGnss evenement, int32_t valeur);

/* ---------------------------------------------------------------------------
 *  Identification du module — CDC materiel-verifie.md §5, point ouvert n°3
 *
 *  « Reste a confirmer : le modele exact. MAX-M10S ou une generation
 *    anterieure ? Se lit par la commande UBX MON-VER, au premier flash. »
 *
 *  Ce n'est pas de la curiosite : la generation decide de la VOIE DE
 *  CONFIGURATION. Un M10 ne connait plus les messages UBX-CFG-* historiques,
 *  un M8 ancien ne connait pas encore CFG-VALSET. Choisir la mauvaise voie
 *  donne un NAK — bruyant — mais choisir « au hasard » sans relire donnerait un
 *  modele dynamique par defaut, silencieux.
 * ------------------------------------------------------------------------- */
struct InfoModuleGnss {
    bool     identifie;               /* un MON-VER a ete recu et decode */
    char     version_logicielle[31];  /* swVersion, 30 caracteres + NUL */
    char     version_materielle[11];  /* hwVersion, 10 caracteres + NUL */
    char     modele[31];              /* extension « MOD=... », vide si absente */
    uint16_t protocole_x100;          /* « PROTVER=34.10 » -> 3410 ; 0 = inconnu */
};

/* Voie de configuration effectivement empruntee. */
enum class VoieConfig : uint8_t {
    INCONNUE = 0,
    VALSET   = 1,   /* interface de configuration, protocole >= 23.01 */
    HERITEE  = 2    /* UBX-CFG-NAV5 / CFG-RATE / CFG-MSG / CFG-TP5 */
};

/* ---------------------------------------------------------------------------
 *  Parametres de configuration — CDC EX-11 : aucune valeur en dur qui devrait
 *  etre configurable. Ces champs viennent de config/vehicule-A.cfg.
 * ------------------------------------------------------------------------- */
struct ParametresGnss {
    uint16_t cadence_hz;         /* CDC EF-105 : >= 10 Hz */
    uint16_t cadence_sat_hz;     /* cadence UBX-NAV-SAT, source du C/N0 (EF-615) */
    uint32_t debit_bauds;        /* debit UART cible */
    uint8_t  dyn_model;          /* ⚠️ 8 = Airborne < 4 g (EF-104). Toute autre
                                    valeur est acceptee mais JOURNALISEE comme
                                    un ecart, et l'en-tete de run portera
                                    modele_dyn_gnss_confirme = 0. */
    bool     desactiver_nmea;    /* le NMEA ne sert a rien ici et coute la
                                    bande passante du port */
    uint32_t periode_pps_us;     /* CDC EF-106 : 1 000 000 us */
    uint32_t largeur_pps_us;     /* largeur d'impulsion */
};

/* Valeurs par defaut conformes au CDC. Point de depart, pas une fatalite :
 * l'appelant les remplace par la configuration lue sur la carte SD. */
ParametresGnss parametres_gnss_defaut(void);

/* ---------------------------------------------------------------------------
 *  Resultat de configuration — ce qui part dans l'en-tete de run (EF-205)
 *
 *  ⚠️ Tous les champs « _relu » proviennent du RECEPTEUR, pas de nous.
 * ------------------------------------------------------------------------- */
struct ResultatConfigGnss {
    bool       recepteur_repond;        /* un MON-VER a ete obtenu */
    uint32_t   debit_bauds;             /* debit finalement utilise */
    VoieConfig voie;

    bool       modele_dyn_ecrit;        /* le message a ete acquitte */
    bool       modele_dyn_relu;         /* une relecture a abouti */
    uint8_t    modele_dyn_valeur;       /* ⚠️ valeur RELUE. 255 = non relue */
    bool       modele_dyn_confirme;     /* CDC EF-104 : relu ET conforme */

    bool       cadence_relue;
    uint16_t   periode_mesure_ms;       /* relue. 0 = non relue */
    bool       cadence_confirmee;

    bool       pvt_actif;               /* au moins un NAV-PVT recu */
    bool       sat_actif;               /* au moins un NAV-SAT recu -> C/N0 */
    bool       pps_configuree;

    bool       debit_suffisant;         /* le debit porte-t-il la cadence ? */
    uint32_t   debit_requis_octets_s;   /* estimation, cf. .cpp */

    uint8_t    nb_nak;
    uint8_t    nb_ack_absents;
};

/* ---------------------------------------------------------------------------
 *  Etat de la discipline de temps — CDC EF-106
 *
 *  Le compteur monotone microseconde N'EST JAMAIS CORRIGE : on ne recule pas
 *  une base de temps sur laquelle 4000 echantillons par seconde sont deja
 *  dates. La PPS ne sert pas a bouger l'horloge, elle sert a MESURER son ecart
 *  et a entretenir une application affine vers l'UTC :
 *
 *      t_local_us = utc_us + decalage_utc_us
 *
 *  reancree a chaque seconde. La « derive residuelle » exigee <= 1 ms/s est
 *  alors exactement l'erreur accumulee entre deux ancrages, c'est-a-dire
 *  |derive_us_par_s|.
 * ------------------------------------------------------------------------- */
struct EtatPps {
    bool     impulsion_vue;
    uint64_t derniere_impulsion_us;      /* horloge locale, capture ISR */
    uint32_t dernier_intervalle_us;
    int32_t  derive_us_par_s;            /* intervalle - 1 000 000, signe */
    int32_t  derive_max_abs_us_par_s;
    uint32_t nb_impulsions;
    uint32_t nb_intervalles_rejetes;     /* front parasite ou impulsion manquee */
    uint32_t nb_captures_perdues;        /* seqlock : lecture abandonnee */

    bool     liaison_utc_valide;
    int64_t  decalage_utc_us;            /* t_local = utc + decalage */
    uint32_t nb_liaisons;
    uint64_t derniere_liaison_us;        /* horloge locale */
};

/* ---------------------------------------------------------------------------
 *  Compteurs de diagnostic — CDC ENF-306 : rien ne disparait sans trace.
 *  Tout octet entre dans l'analyseur ressort dans exactement un compteur.
 * ------------------------------------------------------------------------- */
struct CompteursGnss {
    uint32_t octets_lus;
    uint32_t octets_rejetes;          /* hors trame, resynchronisation */
    uint32_t messages_ok;
    uint32_t somme_controle_fausse;
    uint32_t longueur_invalide;
    uint32_t resynchronisations;
    uint32_t classes_ignorees;        /* message UBX valide, non exploite */
    uint32_t lignes_nmea;             /* le recepteur parle encore NMEA */
    uint32_t pvt_recus;
    uint32_t pvt_longueur_inattendue;
    uint32_t pvt_perdus;              /* ecrases avant d'etre consommes */
    uint32_t sat_recus;
    uint32_t sat_tronques;
    uint32_t interruptions_flux;      /* trou > 3 periodes entre deux PVT.
                                         ⚠️ un redemarrage du recepteur en fait
                                         partie : l'appelant DOIT alors
                                         reverifier le modele dynamique. */
};

/* ===========================================================================
 *  Le pilote
 *
 *  REGLES D'APPEL — elles font partie du contrat, pas du confort :
 *
 *    - configurer() et reverifier_modele_dynamique() BLOQUENT (attente d'ACK,
 *      sondage de debit). Elles s'appellent au demarrage ou a l'armement,
 *      depuis le contexte ② (coeur 0). JAMAIS pendant un run.
 *    - alimenter() et prendre_fix() ne bloquent pas et s'appellent depuis LA
 *      MEME tache, typiquement l'acquisition sur le coeur 1.
 *    - sur_impulsion_pps() est le SEUL point d'entree appelable depuis une
 *      interruption. Elle ne fait qu'une capture d'horodatage.
 * ========================================================================= */
class GnssUbx {
public:
    GnssUbx();

    /* Aucune allocation : l'objet porte tous ses tampons. `journal` peut etre
     * NULL (aucune journalisation), `port` et `horloge` ne le peuvent pas. */
    bool init(PortSerie *port, HorlogeUs horloge,
              JournalGnss journal, void *contexte_journal);

    /* Sonde le debit, identifie le module (MON-VER), configure, PUIS RELIT.
     * Retourne true si et seulement si le modele dynamique a ete RELU CONFORME
     * — c'est-a-dire si EF-104 est tenue. Tout le detail part dans `resultat`,
     * qui alimente l'en-tete de run (EF-205).
     *
     * ⚠️ Un false ne veut pas dire « le GNSS ne marche pas » : il veut dire
     * « la vitesse peut etre ecretee sans que rien ne le dise ». C'est a
     * l'appelant de decider (refus d'armer, ou run marque). Le pilote ne
     * decide pas a sa place, il constate — CDC EF-411. */
    bool configurer(const ParametresGnss &parametres, ResultatConfigGnss *resultat);

    /* Relit le modele dynamique sans rien reecrire. A appeler a chaque
     * armement, et apres toute interruption du flux (voir
     * CompteursGnss::interruptions_flux) : un recepteur qui a redemarre a
     * perdu sa configuration en RAM.
     * Retourne true si la valeur relue vaut celle demandee. */
    bool reverifier_modele_dynamique(uint8_t *valeur_relue);

    /* Origine du run, pour le champ t0_us des trames (relatif, 32 bits).
     * Tant qu'elle n'est pas definie, t0_us est l'horloge locale tronquee. */
    void definir_origine_run(uint64_t origine_us);

    /* Lit ce qui est disponible sur le port et fait avancer l'analyseur.
     * Non bloquant, duree bornee : au plus AIRC_GNSS_OCTETS_PAR_APPEL octets
     * par appel. A appeler au moins toutes les 100 ms pour la donnee, et au
     * moins toutes les 500 ms pour que la discipline PPS reste ancree. */
    void alimenter();

    /* Recupere le dernier fix non encore consomme. Retourne false s'il n'y a
     * rien de neuf — jamais un ancien fix repasse pour un neuf. */
    bool prendre_fix(AircGnss *sortie);

    /* Capture d'un front PPS. APPELABLE DEPUIS UNE INTERRUPTION :
     * pas d'allocation, pas de division, pas d'appel indirect, quelques
     * ecritures. Tout le calcul de derive est fait dans alimenter(). */
    void sur_impulsion_pps(uint64_t t_capture_us);

    /* Vrai si aucun octet n'est arrive depuis `silence_max_us`.
     * CDC EF-406 « capteur muet », et ENF-306 : c'est un fait publie, pas une
     * valeur remplacee. */
    bool est_muet(uint64_t maintenant_us, uint32_t silence_max_us) const;

    /* Conversion horloge locale -> UTC, via l'application affine disciplinee
     * par la PPS. Retourne false si aucun ancrage n'est encore valide — et
     * dans ce cas *utc_us n'est pas ecrit. Aucune extrapolation « au mieux » :
     * une date fausse est pire que pas de date. */
    bool utc_depuis_local(uint64_t t_local_us, uint64_t *utc_us) const;

    const InfoModuleGnss &module(void) const     { return module_; }
    const EtatPps        &pps(void) const        { return pps_; }
    const CompteursGnss  &compteurs(void) const  { return compteurs_; }
    uint16_t              cadence_reelle_hz(void) const;

private:
    /* --- analyseur UBX ---------------------------------------------------- */
    enum class EtatAnalyseur : uint8_t {
        SYNC1 = 0, SYNC2, CLASSE, IDENT, LONGUEUR_L, LONGUEUR_H,
        CHARGE, CONTROLE_A, CONTROLE_B
    };

    void     consommer_octet(uint8_t octet, uint64_t maintenant_us);
    void     traiter_message(uint64_t maintenant_us);
    void     traiter_pvt(const uint8_t *charge, uint16_t longueur, uint64_t arrivee_us);
    void     traiter_sat(const uint8_t *charge, uint16_t longueur, uint64_t arrivee_us);
    void     traiter_monver(const uint8_t *charge, uint16_t longueur);
    void     mettre_a_jour_pps(void);

    /* --- emission et attente ---------------------------------------------- */
    bool     envoyer(uint8_t classe, uint8_t ident,
                     const uint8_t *charge, uint16_t longueur);
    bool     envoyer_et_attendre_ack(uint8_t classe, uint8_t ident,
                                     const uint8_t *charge, uint16_t longueur,
                                     uint32_t delai_max_us);
    bool     pomper_jusqu_a(uint32_t delai_max_us, uint8_t attente);
    void     patienter(uint32_t duree_us);

    /* --- voies de configuration ------------------------------------------- */
    bool     sonder_debit(uint32_t bauds, uint32_t delai_max_us);
    bool     identifier_module(const ParametresGnss &p, ResultatConfigGnss *r);
    bool     configurer_valset(const ParametresGnss &p, ResultatConfigGnss *r);
    bool     configurer_heritee(const ParametresGnss &p, ResultatConfigGnss *r);
    bool     relire_valget(uint32_t cle, uint64_t *valeur, uint32_t delai_max_us);
    bool     relire_nav5(uint8_t *dyn_model, uint32_t delai_max_us);
    bool     relire_rate(uint16_t *periode_ms, uint32_t delai_max_us);
    void     journaliser(EvenementGnss evenement, int32_t valeur);

    /* --- collaborateurs --------------------------------------------------- */
    PortSerie  *port_;
    HorlogeUs   horloge_;
    JournalGnss journal_;
    void       *contexte_journal_;

    /* --- etat de l'analyseur ---------------------------------------------- */
    EtatAnalyseur etat_;
    uint8_t   classe_;
    uint8_t   ident_;
    uint16_t  longueur_;
    uint16_t  recus_;
    uint8_t   ck_a_;
    uint8_t   ck_b_;
    uint8_t   ck_a_recu_;
    uint64_t  debut_message_us_;
    uint8_t   charge_[AIRC_UBX_CHARGE_MAX];

    /* --- attentes de configuration ---------------------------------------- */
    uint8_t   ack_attendu_classe_;
    uint8_t   ack_attendu_ident_;
    uint8_t   ack_etat_;          /* 0 = rien, 1 = ACK, 2 = NAK */
    uint8_t   valget_recu_;
    uint32_t  valget_cle_;
    uint64_t  valget_valeur_;
    uint8_t   nav5_recu_;
    uint8_t   nav5_dyn_model_;
    uint8_t   rate_recu_;
    uint16_t  rate_periode_ms_;
    uint8_t   monver_recu_;
    /* Compteurs de sequence de configuration, distincts des compteurs de
     * diagnostic : ceux-ci se remettent a zero a chaque configuration, ceux de
     * CompteursGnss sont cumulatifs depuis le demarrage et ne doivent jamais
     * etre effaces — un compteur qu'on remet a zero ne prouve plus rien. */
    uint8_t   pvt_vus_config_;
    uint8_t   sat_vus_config_;

    /* --- sortie ------------------------------------------------------------ */
    AircGnss      fix_;
    bool          fix_neuf_;
    AircEtatGnss  etat_plausibilite_;
    uint64_t      origine_run_us_;
    uint64_t      dernier_octet_us_;
    uint64_t      dernier_pvt_us_;

    /* --- C/N0, source UBX-NAV-SAT (EF-615) --------------------------------- */
    uint8_t   cn0_moyen_;
    uint64_t  cn0_horodatage_us_;

    /* --- configuration retenue --------------------------------------------- */
    uint16_t  periode_mesure_ms_;
    uint8_t   dyn_model_demande_;

    /* --- PPS : capture en interruption, traitement en tache ---------------- */
    /* Seqlock minimal. Une ecriture de uint64_t n'est pas atomique sur une
     * machine 32 bits, et l'ISR peut s'executer sur l'autre coeur : sans ce
     * garde-fou, le lecteur peut composer une date avec la moitie haute d'une
     * capture et la moitie basse de la suivante — une date plausible et
     * fausse, exactement le defaut que ce projet refuse. */
    std::atomic<uint32_t> pps_sequence_;
    uint64_t              pps_capture_us_;
    uint32_t              pps_compteur_;
    uint32_t              pps_compteur_traite_;
    EtatPps               pps_;

    InfoModuleGnss module_;
    CompteursGnss  compteurs_;
};

}  /* namespace airc */

#endif /* AIRC_GNSS_UBX_H */
