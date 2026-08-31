/* ===========================================================================
 *  AI_RC — liaison radio 915 MHz, derriere une interface abstraite
 *
 *  Exigences CDC rev. G servies par ce module :
 *    EF-301   915 MHz, puissance non contrainte
 *    EF-302   trois modes commutables SANS REFLASH : CLASSIQUE / MAX / BALISE
 *    EF-303   les trames d'EVENEMENT sont emises HORS CADENCE, prioritaires,
 *             DANS LES TROIS MODES
 *    EF-304   occupation du canal <= 60 % dans chaque mode ; on REFUSE plutot
 *             que de saturer, et on COMPTE ce qu'on refuse
 *    EF-305   latence d'alerte <= 50 ms au 95e centile en CLASSIQUE
 *    EF-307   puissance adaptative a la distance GNSS, bornee +10 / +22 dBm
 *    EF-308   voie montante : armer, desarmer, marquer, resumer
 *    EF-311   un mode GFSK DOIT etre disponible derriere la MEME interface
 *    EX-04    la radio DOIT etre derriere une interface abstraite
 *    EX-11    aucune valeur en dur qui devrait etre configurable
 *    ENF-101  aucune allocation dynamique apres l'initialisation
 *    ENF-106  temps en uint64_t microsecondes, jamais en flottant
 *    ENF-306  aucune substitution silencieuse : tout refus est compte et publie
 *    EF-411   ce module transporte des GRANDEURS et des FAITS. Il ne decide
 *             rien : une commande montante est REMISE a la machine d'etat, pas
 *             executee ici.
 *
 *  ---------------------------------------------------------------------------
 *  LA SEPARATION QUI FONDE TOUT LE FICHIER — CDC EX-04
 *
 *    InterfaceRadio     ce qu'une modulation sait faire : configurer un mode,
 *                       emettre, recevoir, et DIRE COMBIEN DE TEMPS D'ANTENNE
 *                       COUTE UN PAQUET.
 *    GestionnaireRadio  la cadence, les priorites, le budget d'occupation, la
 *                       puissance adaptative, la voie montante. Ne connait
 *                       AUCUN registre, AUCUN facteur d'etalement.
 *
 *  Le calcul du temps d'antenne est DANS l'interface, pas dans le
 *  gestionnaire : c'est la seule grandeur dependante de la modulation dont le
 *  budget d'occupation a besoin. Une implementation GFSK (phase B) rend
 *  `taille_octets * 8 / debit_bps` et tout le reste — cadences, priorites,
 *  plafond a 60 %, puissance adaptative — fonctionne sans modification.
 *
 *  Ajouter le GFSK = une classe qui herite d'InterfaceRadio. Rien d'autre.
 *
 *  ---------------------------------------------------------------------------
 *  CONTEXTE D'EXECUTION — CDC decoupage.md §1
 *
 *  Ce module vit dans le contexte ② : coeur 0, best effort, A LE DROIT de
 *  bloquer. `servir()` est appelee en boucle par la tache radio du coeur 0.
 *  SEULE `emettre_evenement()` est appelable depuis le coeur 1 : elle depose
 *  dans une file circulaire sans verrou, en temps borne, et ne touche jamais
 *  au bus SPI.
 *  ========================================================================= */

#ifndef AIRC_RADIO_H
#define AIRC_RADIO_H

#include <stdint.h>
#include <stddef.h>
#include <atomic>

/* ⚠️ COMPILATION SANS MATERIEL — defaut D2.
 *
 * Le budget d'occupation (EF-304) et la tenue des cadences (EF-302) sont des
 * proprietes ARITHMETIQUES des tables de ce module : elles se verifient sans
 * carte, et elles DOIVENT l'etre, parce que le defaut D2 — une demande de
 * 68,7 % pour un plafond de 50 %, donc une cadence d'etat a 17,3 Hz pour 25
 * exiges — a vecu des mois sans qu'aucun banc ne le calcule.
 *
 * Avec -DAIRC_RADIO_SANS_MATERIEL, ce fichier et radio.cpp excluent la seule
 * partie qui touche le SX1262 (`RadioLoRaSX1262`). Tout le reste — tables de
 * profils, cadences, plafonds, temps d'antenne, `GestionnaireRadio` et sa
 * comptabilite d'occupation — se compile et s'execute sur PC contre une
 * `InterfaceRadio` de banc. C'est LE MEME CODE, pas une copie.
 * Voir firmware/vehicule/tests/test_radio.cpp. */
#ifndef AIRC_RADIO_SANS_MATERIEL
#include <RadioLib.h>
#include <SPI.h>
#endif

extern "C" {
#include "airc_trames.h"
}

/* ===========================================================================
 *  1. Constantes de dimensionnement
 * ========================================================================= */

/* ⚠️ LIMITE DURE DU SX1262 : une charge utile LoRa ne depasse pas 255 octets.
 *
 *  Or AIRC_TRAME_MAX vaut 6 + 255 + 2 = 263 octets. Une trame AIRC de charge
 *  maximale NE TIENT DONC PAS dans un paquet radio. Ce n'est pas un defaut du
 *  protocole — la carte SD, elle, accepte les 263 octets — c'est une contrainte
 *  du canal, et elle est traitee ici EXPLICITEMENT : toute trame trop grande
 *  est refusee et comptee (`nb_refus_taille`), jamais tronquee.
 *  Tronquer produirait une trame au CRC faux : une perte silencieuse. */
static const uint16_t RADIO_PAQUET_MAX      = 255u;
static const uint8_t  RADIO_CHARGE_MAX      = (uint8_t)(RADIO_PAQUET_MAX
                                              - AIRC_ENTETE_TAILLE
                                              - AIRC_CRC_TAILLE);   /* = 247 */

/* Charge maximale d'une trame d'evenement mise en file.
 * AircEvenement serialise fait 20 octets (airc_taille_charge_attendue). 64
 * laisse la place a une evolution du type sans redimensionner la file, pour un
 * cout memoire de 8 x 66 = 528 octets. */
static const uint8_t  RADIO_CHARGE_EVT_MAX  = 64u;

/* Profondeur de la file d'evenements. DOIT etre une puissance de deux : la
 * file sans verrou utilise un masque plutot qu'un modulo.
 *
 * ⚠️ La CAPACITE UTILE est de PROFONDEUR - 1, soit 7 evenements : un
 * emplacement est sacrifie pour distinguer « file pleine » de « file vide »
 * sans compteur partage entre les deux coeurs. Sept couvre la plus longue
 * rafale plausible (impact -> ecretage -> decollage -> atterrissage sur
 * quelques dizaines de millisecondes), et le 8e serait de toute facon compte
 * comme perdu, pas ignore. */
static const uint8_t  RADIO_FILE_EVT_PROFONDEUR = 8u;

/* Fenetre d'observation de l'occupation du canal (EF-304).
 *
 *  Pourquoi 1 seconde : la fenetre doit etre nettement plus longue que le plus
 *  long temps d'antenne du systeme, sinon un seul paquet la violerait
 *  mecaniquement. Le pire cas est le mode BALISE, SF9/BW125 : 226 ms pour une
 *  trame d'evenement de 20 octets de charge. 1 s laisse un facteur 4. */
static const uint32_t RADIO_FENETRE_OCCUPATION_US = 1000000u;
static const uint8_t  RADIO_NB_TRANCHES           = 10u;   /* 100 ms chacune */

/* ===========================================================================
 *  2. Modes, familles de modulation, commandes montantes
 * ========================================================================= */

/* CDC EF-302. L'ordre est fige : il sert d'index dans les tables de profils,
 * et il est journalise tel quel dans l'en-tete de run (champ `mode_radio` de
 * AircEnteteRun, ou 0 = classique, 1 = max, 2 = balise). */
typedef enum {
    RADIO_MODE_CLASSIQUE = 0,   /* EF-302a — SF7/BW500, +17 dBm, 25 Hz / 5 Hz */
    RADIO_MODE_MAX       = 1,   /* EF-302b — SF8/BW500, +22 dBm, 15 Hz / 3 Hz */
    RADIO_MODE_BALISE    = 2,   /* EF-302c — SF9/BW125, +22 dBm, 1 trame / 5 s */
    RADIO_NB_MODES       = 3
} ModeRadio;

/* Renseignee par chaque implementation. Journalisee, jamais interpretee par le
 * gestionnaire : c'est une information de tracabilite, pas un aiguillage.
 * Un `switch` sur cette valeur ailleurs dans le firmware violerait EX-04. */
typedef enum {
    RADIO_FAMILLE_LORA = 0,
    RADIO_FAMILLE_GFSK = 1      /* phase B — EF-311 */
} FamilleModulation;

/* CDC EF-308 — la voie montante. Le gestionnaire N'EXECUTE AUCUNE de ces
 * commandes : il les valide, les date, les compte et les remet a l'appelant
 * (EF-411). Armer est une decision de la machine d'etat, qui seule connait le
 * terrain charge, la configuration et les capteurs presents (EF-904). */
typedef enum {
    RADIO_CMD_AUCUNE     = 0,
    RADIO_CMD_ARMER      = 1,
    RADIO_CMD_DESARMER   = 2,
    RADIO_CMD_MARQUE     = 3,   /* -> AIRC_EVT_MARQUE, pose par le pilote */
    RADIO_CMD_RESUME     = 4,   /* demande de resume de run (decoupage.md §1) */
    RADIO_CMD_MODE_RADIO = 5    /* argument = ModeRadio — EF-302 sans reflash */
} CodeCommandeMontante;

/* Adresse de diffusion : acceptee par tous les vehicules.
 * ⚠️ NE PAS l'utiliser pour ARMER quand deux vehicules sont sur le terrain. */
static const uint8_t RADIO_DESTINATAIRE_DIFFUSION = 0xFFu;

/* ---------------------------------------------------------------------------
 *  Type de trame de la voie montante
 *
 *  ⚠️ 0x40 n'est PAS declare dans airc_trames.h, et c'est VOLONTAIRE :
 *  airc_trames.h est GELE et fait autorite ; on ne le modifie pas pour un
 *  besoin local. Le protocole est auto-descriptif (EX-01) : `airc_decoder`
 *  rend AIRC_TYPE_INCONNU pour ce type, RENSEIGNE type / sequence / longueur,
 *  et CONSERVE la charge brute dans `u.brut`. Ce module est le seul
 *  consommateur de cette charge.
 *
 *  Conséquences, toutes verifiees :
 *    - le decodeur de la station sol et celui du PC ignorent proprement ces
 *      trames sans se desynchroniser — c'est exactement ce que EX-01 exige ;
 *    - le fuzzer (ENF-304) couvre deja ce chemin, puisque c'est le chemin
 *      « type inconnu » ;
 *    - le jour ou le protocole sera revise, 0x40 pourra etre promu dans
 *      airc_trames.h SANS aucun changement de format binaire.
 *
 *  Le bit de poids fort est a 0 : cette trame n'est pas experimentale (EF-951).
 * ------------------------------------------------------------------------- */
static const uint8_t RADIO_T_CMD = 0x40u;

/* Charge d'une commande montante, telle qu'elle circule :
 *      octet 0 : destinataire (identifiant vehicule, ou 0xFF diffusion)
 *      octet 1 : commande (CodeCommandeMontante)
 *      octet 2 : argument
 *      octet 3 : reserve, DOIT valoir 0
 *  Le numero de sequence est celui de l'en-tete de trame AIRC : il sert a
 *  ignorer les repetitions (la station sol repete, cf. §5 « limites »). */
static const uint8_t RADIO_CMD_CHARGE_TAILLE = 4u;

/* ===========================================================================
 *  3. L'interface abstraite — CDC EX-04
 * ========================================================================= */

/* Qualite du lien telle que la couche physique la mesure sur le dernier paquet
 * recu. Entiers uniquement : le RSSI d'un SX1262 a une resolution de 0,5 dB,
 * le SNR de 0,25 dB. En centiemes de dB, aucune information n'est perdue. */
struct QualiteLien {
    int16_t rssi_cdbm;    /* centiemes de dBm : -10750 = -107,50 dBm */
    int16_t snr_cdb;      /* centiemes de dB */
};

/* ---------------------------------------------------------------------------
 *  InterfaceRadio — le contrat que toute modulation doit tenir.
 *
 *  Toutes les methodes sont NON BLOQUANTES sauf `initialiser()` et
 *  `appliquer_mode()`, qui n'arrivent qu'en dehors d'un run.
 *
 *  Aucun destructeur virtuel : les implementations sont des objets a duree de
 *  vie statique, jamais detruits, jamais alloues (ENF-101). Le destructeur est
 *  protege pour que « delete pointeur_interface » ne compile pas.
 * ------------------------------------------------------------------------- */
class InterfaceRadio {
public:
    /* Prend la main sur le materiel. Retourne false si la puce ne repond pas :
     * ⚠️ un echec ici N'EST PAS rattrape par un mode degrade interne. Il est
     * remonte, journalise et affiche (ENF-306). Une radio muette n'empeche ni
     * l'acquisition ni l'enregistrement SD, qui sont independants. */
    virtual bool initialiser() = 0;

    /* Applique les parametres de modulation du mode. Retourne false en cas
     * d'echec — le mode precedent reste alors actif, et l'appelant le sait. */
    virtual bool appliquer_mode(ModeRadio mode) = 0;

    /* Borne materielle incluse. Retourne false si la puce refuse la valeur. */
    virtual bool regler_puissance_dbm(int8_t puissance_dbm) = 0;

    /* Temps d'antenne, en microsecondes, d'un paquet de `taille_octets`, dans
     * le mode courant. C'EST LA METHODE QUI PORTE EF-304 : le budget
     * d'occupation est calcule AVANT d'emettre, donc on peut refuser.
     * Doit etre pure, deterministe, et ne toucher a aucun registre. */
    virtual uint32_t temps_antenne_us(uint8_t taille_octets) const = 0;

    /* Lance l'emission. Retourne false si la couche physique refuse.
     * Ne bloque pas : l'achevement se constate par `emission_achevee()`. */
    virtual bool demarrer_emission(uint8_t *paquet, uint8_t taille) = 0;

    /* Vrai des que la puce a signale la fin d'emission. */
    virtual bool emission_achevee() const = 0;

    /* Cloture l'emission cote pilote. A appeler une fois `emission_achevee()`
     * vraie, OU sur expiration du garde-temps de l'appelant. */
    virtual bool terminer_emission() = 0;

    /* Place la puce en ecoute continue. */
    virtual bool demarrer_reception() = 0;

    /* Retourne le nombre d'octets d'un paquet recu, 0 s'il n'y en a pas.
     * `qualite` est renseigne uniquement quand la valeur de retour est > 0. */
    virtual uint8_t lire_paquet(uint8_t *destination, uint8_t taille_max,
                                QualiteLien *qualite) = 0;

    /* Remet la puce au repos. */
    virtual bool repos() = 0;

    /* Dernier code d'erreur de la bibliotheque sous-jacente. 0 = aucune.
     * Publie tel quel dans le diagnostic : un code brut se cherche dans la
     * documentation, un code reinvente ne se cherche nulle part. */
    virtual int16_t derniere_erreur() const = 0;

    /* ⚠️ Vrai si l'implementation a detecte, sur elle-meme, une incoherence
     * qui rend son temps d'antenne — donc tout le budget d'occupation
     * d'EF-304 — suspect. Elle N'EN CORRIGE AUCUNE : elle l'annonce
     * (ENF-306). Une occupation calculee sur un temps d'antenne faux ne fait
     * rien planter, elle fait saturer le canal pendant que les compteurs
     * affichent 42 %.
     * L'implementation LoRa y met le desaccord entre son calcul entier et
     * celui de RadioLib ; une implementation GFSK y mettra le desaccord entre
     * le debit demande et le debit reellement programme. */
    virtual bool anomalie_configuration() const = 0;

    virtual FamilleModulation famille() const = 0;

protected:
    ~InterfaceRadio() = default;
};

/* ===========================================================================
 *  4. Implementation LoRa SX1262 — la seule de la phase A
 *
 *  ⚠️ La MEME classe sert le vehicule (T-Beam Supreme) et la station sol
 *  (T3-S3) : les deux cartes portent le MEME SX1262 (materiel-verifie.md §3).
 *  Seul le brochage change, et il est un parametre.
 *
 *  ⚠️ TOUTE CETTE SECTION EST LA PARTIE « MATERIEL » : elle disparait sous
 *  -DAIRC_RADIO_SANS_MATERIEL, et elle seule. Voir l'en-tete du fichier.
 * ========================================================================= */
#ifndef AIRC_RADIO_SANS_MATERIEL

/* Brochage du SX1262. Aucune valeur en dur dans le code (EX-11). */
struct BrochageRadio {
    int8_t nss;        /* selection de puce  */
    int8_t dio1;       /* interruption       */
    int8_t reinit;     /* RESET              */
    int8_t occupe;     /* BUSY               */
    int8_t sck;
    int8_t miso;
    int8_t mosi;
};

/* ⚠️ Ces deux jeux de broches proviennent du fichier `utilities.h` publie par
 * LilyGO pour ces cartes. ILS NE SONT PAS VERIFIES CARTE EN MAIN — le releve
 * du 4 aout (materiel-verifie.md) a confirme la PRESENCE du SX1262, pas son
 * brochage. A confronter au schema au premier flash.
 *
 * Le mode de defaillance est franc et immediat : un brochage faux fait echouer
 * `initialiser()` avec RADIOLIB_ERR_SPI_CMD_TIMEOUT (-705) ou
 * RADIOLIB_ERR_CHIP_NOT_FOUND (-2). Il ne produit pas de liaison degradee
 * silencieuse. */
BrochageRadio radio_brochage_defaut_vehicule(void);   /* T-Beam Supreme */
BrochageRadio radio_brochage_defaut_sol(void);        /* T3-S3 V1.X     */

/* Parametres materiels du module radio — tous configurables (EX-11, EX-13). */
struct ParametresMaterielRadio {
    float     tension_tcxo_v;        /* 0 = pas de TCXO. LilyGO : 1,8 V       */
    bool      regulateur_ldo;        /* false = DC-DC, meilleur rendement     */
    float     limite_courant_ma;     /* protection de l'ampli de puissance    */
    bool      dio2_commande_antenne; /* commutateur RF sur DIO2 (LilyGO : oui)*/
    uint8_t   mot_synchro;           /* RADIOLIB_SX126X_SYNC_WORD_PRIVATE     */
    SPIClass *spi;                   /* bus SPI a utiliser                    */
    bool      demarrer_bus;          /* false : le bus est deja ouvert par un
                                        autre pilote — ne pas le reinitialiser*/

    /* ⚠️ Si le SX1262 partage son bus SPI avec un autre peripherique lu depuis
     * le coeur 1 (le QMI8658 est sur SPI — materiel-verifie.md §2), les acces
     * DOIVENT etre serialises, sinon deux transactions s'entrelacent et LES
     * DEUX rendent des octets faux — silencieusement.
     *
     * Ce module ne cree pas le verrou : il ne connait ni les autres clients du
     * bus, ni leur priorite. Il appelle ces deux fonctions autour de chaque
     * transaction. Les laisser a NULL est LEGITIME et signifie « bus dedie ».
     * C'est un choix d'integration, et il doit etre explicite. */
    void (*prendre_bus)(void);
    void (*rendre_bus)(void);
};

ParametresMaterielRadio radio_materiel_defaut(void);

#endif /* AIRC_RADIO_SANS_MATERIEL — brochage, bus SPI, parametres de puce */

/* ⚠️ CE QUI SUIT N'EST PAS DU MATERIEL : les profils de modulation et le calcul
 * de temps d'antenne sont de l'ARITHMETIQUE. Ils restent compiles sans carte,
 * parce que c'est exactement ce qu'un banc doit pouvoir verifier (defaut D2). */

/* Parametres de modulation LoRa d'un mode. Ils vivent dans l'implementation
 * LoRa, pas dans le gestionnaire : un facteur d'etalement n'a aucun sens en
 * GFSK, et le gestionnaire ne doit pas en connaitre l'existence (EX-04). */
struct ProfilLoRa {
    uint32_t frequence_hz;
    uint32_t largeur_bande_hz;      /* 500000 ou 125000                      */
    uint8_t  facteur_etalement;     /* 7 a 12 — SF                           */
    uint8_t  codage_denominateur;   /* 5 a 8 : 5 = CR 4/5                    */
    uint16_t preambule_symboles;    /* 8 par defaut                          */
    bool     entete_explicite;      /* true : la longueur est sur le fil     */
    bool     crc_materiel;          /* CRC du SX1262, EN PLUS du CRC16 AIRC  */
    bool     optimisation_bas_debit;/* « LDRO », requis si Tsym > 16 ms      */
};

struct TableProfilsLoRa {
    ProfilLoRa profil[RADIO_NB_MODES];
};

/* Valeurs du CDC EF-302a/b/c et de materiel.md §4.3, a la frequence donnee. */
TableProfilsLoRa radio_profils_lora_defaut(uint32_t frequence_hz);

/* ---------------------------------------------------------------------------
 *  Temps d'antenne LoRa, en microsecondes, en ARITHMETIQUE ENTIERE.
 *
 *  Expose hors de la classe pour deux raisons : le budget d'occupation se
 *  verifie sur table a froid (EF-304, verification « A »), et le calcul est
 *  testable sans materiel.
 *
 *  Formule (Semtech AN1200.13) :
 *      Tsym      = 2^SF / BW
 *      n_charge  = 8 + max(0, ceil( (8*PL - 4*SF + 28 + 16*CRC - 20*IH)
 *                                   / (4*(SF - 2*DE)) ) * (CR + 4))
 *      T = (n_preambule + 4,25 + n_charge) * Tsym
 *
 *  ⚠️ La constante 4,25 vaut pour SF >= 7. Les SF 5 et 6 du SX1262 utilisent
 *  6,25 ; ils ne sont pas employes ici et la fonction les REFUSE (retour 0)
 *  plutot que de rendre une valeur fausse de 8 %.
 *
 *  ✅ Verification contre decoupage.md §4.2, qui annonce 12,9 ms pour 18 octets
 *     en SF7/BW500 : cette fonction rend 12 864 us. Concordance.
 * ------------------------------------------------------------------------- */
uint32_t radio_lora_temps_antenne_us(const ProfilLoRa &profil, uint8_t taille_octets);

#ifndef AIRC_RADIO_SANS_MATERIEL

class RadioLoRaSX1262 : public InterfaceRadio {
public:
    RadioLoRaSX1262(const BrochageRadio &brochage,
                    const ParametresMaterielRadio &materiel,
                    const TableProfilsLoRa &profils);

    bool     initialiser() override;
    bool     appliquer_mode(ModeRadio mode) override;
    bool     regler_puissance_dbm(int8_t puissance_dbm) override;
    uint32_t temps_antenne_us(uint8_t taille_octets) const override;
    bool     demarrer_emission(uint8_t *paquet, uint8_t taille) override;
    bool     emission_achevee() const override;
    bool     terminer_emission() override;
    bool     demarrer_reception() override;
    uint8_t  lire_paquet(uint8_t *destination, uint8_t taille_max,
                         QualiteLien *qualite) override;
    bool     repos() override;
    int16_t  derniere_erreur() const override { return derniere_erreur_; }
    /* Ici : desaccord de plus de 5 % entre le temps d'antenne calcule par
     * `radio_lora_temps_antenne_us` et celui rendu par RadioLib. */
    bool     anomalie_configuration() const override { return desaccord_toa_; }
    FamilleModulation famille() const override { return RADIO_FAMILLE_LORA; }

private:
    enum EtatPhy { PHY_REPOS = 0, PHY_EMISSION = 1, PHY_RECEPTION = 2 };

    bool appliquer_profil(const ProfilLoRa &profil, int8_t puissance_dbm);

    BrochageRadio           brochage_;
    ParametresMaterielRadio materiel_;
    TableProfilsLoRa        profils_;
    ModeRadio               mode_courant_;
    int8_t                  puissance_courante_dbm_;
    int16_t                 derniere_erreur_;
    EtatPhy                 etat_;
    bool                    initialise_;
    bool                    desaccord_toa_;

    /* Module et SX1262 sont des MEMBRES, pas des pointeurs alloues.
     * Les exemples RadioLib ecrivent « SX1262 radio = new Module(...) » :
     * c'est une allocation dynamique, interdite ici (ENF-101).
     *
     * ⚠️ ENF-101 (suite) : le constructeur Module(cs,irq,rst,gpio,SPIClass&,
     * SPISettings) — celui qu'on utilisait ici — fait LUI-MEME
     * `new ArduinoHal(spi, spiSettings)` (RadioLib Module.cpp). Membre ou
     * pas, une fois construit il restait un `new` cache dans la bibliotheque.
     * `hal_` est donc porte comme membre (pas de tas), et Module recoit son
     * ADRESSE via le constructeur Module(RadioLibHal*, cs, irq, rst, gpio),
     * qui ne fait `this->hal = hal;` — aucune allocation. Ordre de
     * declaration : `hal_` DOIT preceder `module_`, l'init des membres suit
     * l'ordre de declaration, pas celui de la liste d'initialisation. */
    ArduinoHal               hal_;
    Module                  module_;
    SX1262                  puce_;
};

#endif /* AIRC_RADIO_SANS_MATERIEL — fin de la partie materielle */

/* ===========================================================================
 *  5. Le gestionnaire — cadence, priorites, budget, puissance, voie montante
 * ========================================================================= */

/* Cadences et bornes de puissance d'un mode. Modulation-agnostique : ces
 * champs ont exactement le meme sens en GFSK. */
struct ProfilCadence {
    uint32_t periode_chaud_us;   /* 0 = trame d'etat desactivee (BALISE)     */
    uint32_t periode_froid_us;   /* 0 = trame lente desactivee               */
    int8_t   puissance_min_dbm;  /* borne basse de l'adaptation — EF-307     */
    int8_t   puissance_max_dbm;  /* borne haute, et repli sans distance      */
    /* Distance a laquelle le mode est dimensionne (materiel.md §4.3), donc
     * distance a laquelle il emet a `puissance_max_dbm`. C'est l'ancrage de
     * la marge constante : voir la note §6 en fin de fichier. */
    uint32_t distance_reference_m;
    /* ⚠️ PLAFOND DU TRAFIC PERIODIQUE, PAR MODE — CDC EF-304, defaut D2.
     * Il etait unique pour les trois modes. Or la demande, elle, ne l'est pas :
     * elle depend du facteur d'etalement ET des cadences exigees, qui changent
     * de mode en mode. Un plafond commun impose donc au mode le plus etale la
     * limite dimensionnee pour le plus rapide — et le gestionnaire refuse alors
     * des trames en silence au lieu de tenir la cadence du CDC.
     * Ce plafond reste TOUJOURS sous `plafond_evenement_pmille` (la borne dure
     * d'EF-304) : l'ecart entre les deux est la reserve d'EF-303. */
    uint16_t plafond_periodique_pmille;
};

struct TableCadences {
    ProfilCadence profil[RADIO_NB_MODES];
};

TableCadences radio_cadences_defaut(void);

struct ConfigRadio {
    uint32_t      frequence_hz;              /* config : bande_khz x 1000     */
    ModeRadio     mode_initial;              /* config : [radio] mode_defaut  */
    uint8_t       identifiant_vehicule;      /* filtre de la voie montante    */
    bool          puissance_adaptative;      /* config : puissance_adaptative */
    uint32_t      age_max_distance_us;       /* au-dela : repli annonce       */
    /* ⚠️ Le plafond du trafic PERIODIQUE n'est plus ici mais dans
     * `ProfilCadence`, mode par mode (defaut D2). Une seule source de verite :
     * il se lit a cote des cadences qu'il doit laisser passer. */
    uint16_t      plafond_evenement_pmille;  /* EF-304, borne dure, tous modes */
    uint32_t      garde_emission_facteur;    /* garde-temps = N x T_antenne   */
    TableCadences cadences;
};

ConfigRadio radio_config_defaut(uint32_t frequence_hz);

/* Une commande montante validee, datee, prete a etre remise a la machine
 * d'etat. Le gestionnaire ne l'execute pas (EF-411). */
struct CommandeMontante {
    uint8_t     code;            /* CodeCommandeMontante                     */
    uint8_t     argument;
    uint16_t    sequence;
    uint64_t    reception_us;    /* horodatage local, ENF-106                */
    QualiteLien qualite;         /* qualite du lien montant a cet instant    */
};

/* ---------------------------------------------------------------------------
 *  Diagnostic — CDC ENF-306, EF-304
 *
 *  « Calcule le temps d'antenne et refuse d'emettre plutot que de saturer,
 *    EN COMPTANT ce que tu refuses. »
 *
 *  Chaque trame presentee au gestionnaire ressort dans EXACTEMENT un
 *  compteur. C'est la meme discipline que celle de l'analyseur de trames
 *  (airc_trames.h) et elle a la meme raison d'etre : une trame qui disparait
 *  sans trace rend un log inexplicable trois semaines plus tard.
 * ------------------------------------------------------------------------- */
struct DiagnosticRadio {
    /* --- etat --- */
    bool     radio_operationnelle;
    bool     anomalie_configuration_physique;  /* cf. InterfaceRadio         */
    ModeRadio mode_courant;
    int8_t   puissance_courante_dbm;
    bool     puissance_en_repli;      /* distance inconnue -> puissance max   */
    uint16_t occupation_pmille;       /* sur la fenetre glissante de 1 s      */

    /* ⚠️ CE QUE LE MODE VA DEMANDER, ET NON CE QU'IL A OBTENU — defaut D2.
     *
     * `occupation_pmille` est bornee par construction : le gestionnaire refuse
     * ce qui depasse, donc l'occupation MESUREE colle au plafond et se tait sur
     * ce qui a ete refuse. C'est exactement ainsi qu'un ecran a pu afficher
     * « 500/1000 », valeur d'apparence saine, pendant que la cadence d'etat
     * tombait de 25 Hz a 17,3 Hz.
     *
     * `demande_periodique_pmille` est l'autre moitie de la verite : le temps
     * d'antenne que les cadences du mode REQUIERENT, calcule pour les tailles
     * de paquet reelles. Si elle depasse le plafond, la cadence du CDC n'est
     * pas tenable — et `cadence_periodique_intenable` le dit, une fois, au lieu
     * de laisser un compteur de refus grimper sans explication. */
    uint16_t demande_periodique_pmille;
    uint16_t plafond_periodique_pmille;   /* ce que le mode courant accorde   */
    bool     cadence_periodique_intenable;

    /* --- emis --- */
    uint32_t nb_emises_chaud;
    uint32_t nb_emises_froid;
    uint32_t nb_emises_evenement;

    /* --- refuse, reporte, perdu --- */
    uint32_t nb_refus_occupation_chaud;
    uint32_t nb_refus_occupation_froid;
    uint32_t nb_reports_evenement;        /* differe, PAS perdu               */
    uint32_t nb_evenements_perdus_file;   /* file pleine : la SEULE perte     */
    uint32_t nb_refus_taille;             /* > 255 octets sur le canal        */
    uint32_t nb_creneaux_sans_donnee;     /* le fournisseur n'avait rien      */
    uint32_t nb_creneaux_manques;         /* retard > 1 periode : resynchro   */
    uint32_t nb_echecs_emission;          /* la couche physique a refuse      */
    uint32_t nb_expirations_emission;     /* garde-temps atteint              */

    /* --- latence des alertes — la preuve chiffree d'EF-305 --- */
    uint32_t attente_evenement_max_us;
    uint32_t attente_evenement_derniere_us;

    /* --- voie montante --- */
    uint32_t nb_paquets_recus;
    uint32_t nb_commandes_acceptees;
    uint32_t nb_commandes_autre_destinataire;
    uint32_t nb_commandes_doublon;
    uint32_t nb_commandes_invalides;      /* code inconnu ou charge fausse    */
    uint32_t nb_trames_montantes_ignorees;/* trame valide, type non attendu   */
    uint32_t nb_crc_montant_faux;
    uint32_t nb_commandes_perdues_file;

    /* --- divers --- */
    uint32_t nb_changements_mode;
    int16_t  derniere_erreur_physique;
};

/* Le fournisseur de charge utile — modele « pull », pas « push ».
 *
 * ⚠️ DECISION : le gestionnaire ne stocke PAS de trame d'etat en attente. Il
 * reclame la charge a l'instant precis ou le creneau s'ouvre. Une trame mise
 * en file a 25 Hz attendrait jusqu'a 40 ms et partirait perimee — et rien sur
 * le fil ne dirait qu'elle l'est. Ici, la valeur emise est celle de l'instant
 * de l'emission.
 *
 * Retourne la longueur de charge ecrite, ou 0 pour « rien a emettre ». Zero
 * est un cas nominal (pas encore de fix, pas encore de run) et il est compte,
 * pas ignore. */
typedef uint8_t (*FournisseurCharge)(void *contexte, uint8_t type_trame,
                                     uint8_t *charge, uint8_t taille_max);

class GestionnaireRadio {
public:
    GestionnaireRadio(InterfaceRadio &physique, const ConfigRadio &config);

    /* Initialise la couche physique et applique le mode initial.
     * Retourne false si la radio ne repond pas : l'appelant DOIT le
     * journaliser et l'afficher. Le systeme continue sans liaison — le log SD
     * est un chemin independant. */
    bool initialiser(uint64_t maintenant_us);

    /* Branche le fournisseur de charge utile des trames periodiques. */
    void definir_fournisseur(FournisseurCharge fournisseur, void *contexte);

    /* La pompe. A appeler en boucle depuis la tache radio du coeur 0.
     * Ne bloque jamais plus que la duree d'un acces SPI.
     *
     * ⚠️ CONTRAINTE D'INTEGRATION : la periode d'appel devient la GIGUE des
     * creneaux d'emission et le retard minimal d'une alerte. Appeler toutes
     * les 1 a 2 ms tient les 25 Hz d'EF-302a sans gigue perceptible ; au-dela
     * de 40 ms d'intervalle, des creneaux seraient sautes — ils seraient
     * comptes (nb_creneaux_manques), mais la cadence exigee ne serait plus
     * tenue.
     * Les echeances sont avancees par « prochain += periode » : la cadence
     * moyenne ne derive donc pas, quelle que soit la periode d'appel. */
    void servir(uint64_t maintenant_us);

    /* ⚠️ EF-303 — LE CHEMIN DES ALERTES.
     *
     * Appelable DEPUIS LE COEUR 1 : depose dans une file circulaire sans
     * verrou, sans allocation, en temps borne, sans toucher au bus SPI.
     * Retourne false si la file est pleine ou la charge trop grande — et dans
     * ce cas, et seulement dans ce cas, l'evenement est perdu et compte.
     *
     * `depot_us` sert a mesurer l'attente reelle de l'alerte (EF-305). */
    bool emettre_evenement(uint8_t type_trame, const uint8_t *charge,
                           uint8_t longueur, uint64_t depot_us);

    /* Change de mode sans reflash (EF-302). Le changement est DIFFERE si une
     * emission est en cours : on ne reconfigure jamais la modulation au milieu
     * d'un paquet. Il est effectif au prochain `servir()`. */
    void changer_mode(ModeRadio mode);

    /* Distance vehicule <-> station, pour la puissance adaptative (EF-307).
     * `valide` doit refleter la qualite du fix : une distance issue d'un fix
     * degrade N'EST PAS une distance.
     *
     * ⚠️ Sans distance valide et fraiche, la puissance repasse au MAXIMUM du
     * mode, et `puissance_en_repli` passe a vrai. On ne devine pas une
     * distance : on annonce qu'on ne l'a pas et on protege la marge de
     * liaison. */
    void notifier_distance_m(uint32_t distance_m, bool valide, uint64_t maintenant_us);

    /* Retire une commande montante recue. Retourne false s'il n'y en a pas.
     * A appeler par la machine d'etat, qui decide seule d'y obeir. */
    bool relever_commande(CommandeMontante *sortie);

    const DiagnosticRadio &diagnostic() const { return diag_; }
    ModeRadio mode() const { return mode_courant_; }

    /* Occupation courante du canal, en pour mille de la fenetre glissante.
     * Publiee sur l'OLED et dans la trame d'etat : EF-304 se verifie en
     * marche, pas seulement sur tableur. */
    uint16_t occupation_pmille() const;

    /* Temps d'antenne que les cadences du mode courant REQUIERENT, en pour
     * mille, pour les tailles de paquet reellement emises (defaut D2). C'est
     * une propriete du dimensionnement, pas une mesure : elle ne change qu'au
     * changement de mode. Voir `demande_periodique_pmille` dans
     * DiagnosticRadio pour le pourquoi. */
    uint16_t demande_periodique_pmille() const;

private:
    struct EntreeEvenement {
        uint64_t depot_us;
        uint8_t  type;
        uint8_t  longueur;
        uint8_t  charge[RADIO_CHARGE_EVT_MAX];
    };

    /* Contexte passe au rappel de l'analyseur de trames. */
    struct ContexteReception {
        GestionnaireRadio *gestionnaire;
        QualiteLien        qualite;
        uint64_t           horodatage_us;
    };

    enum ResultatEmission { EMIS_OK = 0, EMIS_BUDGET = 1, EMIS_ECHEC = 2 };

    /* Fenetre glissante d'occupation, en tranches de 100 ms. */
    struct FenetreOccupation {
        uint32_t tranche_us[RADIO_NB_TRANCHES];
        uint8_t  index;
        uint64_t debut_tranche_us;
        bool     amorcee;
    };

    void     avancer_occupation(uint64_t maintenant_us);
    uint32_t occupation_us() const;
    /* Recalcule `demande_periodique_pmille` et `cadence_periodique_intenable`
     * du diagnostic. Appelee a l'initialisation et a chaque changement de mode
     * effectif — la demande ne depend que du mode (defaut D2). */
    void     verifier_demande_periodique();
    bool     budget_autorise(uint32_t cout_us, uint16_t plafond_pmille) const;
    void     imputer_occupation(uint32_t cout_us);

    ResultatEmission emettre_maintenant(uint8_t type, const uint8_t *charge,
                                        uint8_t longueur, uint16_t plafond_pmille,
                                        uint64_t maintenant_us);
    bool     servir_evenement(uint64_t maintenant_us);
    bool     servir_periodique(uint64_t maintenant_us);
    bool     servir_creneau(uint8_t type, uint64_t *prochain_us, uint32_t periode_us,
                            uint64_t maintenant_us);
    void     achever_emission();
    void     drainer_reception(uint64_t maintenant_us);
    void     appliquer_mode_differe(uint64_t maintenant_us);
    void     rafraichir_puissance(uint64_t maintenant_us);
    int8_t   puissance_pour_distance_dbm(uint32_t distance_m) const;
    bool     deposer_commande(const CommandeMontante &commande);

    /* Rappel de l'analyseur de trames. Statique parce que l'API C de
     * `airc_analyseur_alimenter` prend un pointeur de fonction et un contexte
     * opaque — c'est ce qui permet au vehicule de reutiliser TEL QUEL le
     * decodeur fuzze de commun/, au lieu d'en ecrire un second. */
    static void rappel_trame_montante(const AircTrame *trame, AircResultat resultat,
                                      void *contexte);
    void     traiter_trame_montante(const AircTrame &trame, AircResultat resultat,
                                    const QualiteLien &qualite, uint64_t maintenant_us);

    InterfaceRadio   &phy_;
    ConfigRadio       config_;
    DiagnosticRadio   diag_;

    ModeRadio         mode_courant_;
    ModeRadio         mode_demande_;

    FournisseurCharge fournisseur_;
    void             *contexte_fournisseur_;

    uint16_t          sequence_emission_;
    /* Echeances en microsecondes ABSOLUES, sur 64 bits (ENF-106). Pas de
     * temps relatif 32 bits ici : la radio tourne en continu sur une session,
     * pas seulement pendant un run de 71 minutes au plus. */
    uint64_t          prochain_chaud_us_;
    uint64_t          prochain_froid_us_;

    bool              emission_en_cours_;
    uint64_t          debut_emission_us_;
    uint32_t          garde_emission_us_;

    uint32_t          distance_m_;
    uint64_t          distance_horodatage_us_;
    bool              distance_valide_;

    uint16_t          derniere_sequence_cmd_;
    bool              sequence_cmd_connue_;

    FenetreOccupation occupation_;

    /* File d'evenements coeur 1 -> coeur 0, sans verrou, un producteur, un
     * consommateur. Les indices sont atomiques ; les donnees sont publiees par
     * la barriere « release » du producteur et lues apres l'« acquire » du
     * consommateur. */
    EntreeEvenement          file_evt_[RADIO_FILE_EVT_PROFONDEUR];
    std::atomic<uint8_t>     evt_tete_;
    std::atomic<uint8_t>     evt_queue_;
    std::atomic<uint32_t>    evt_perdus_;

    /* File des commandes montantes, remplie et videe sur le coeur 0.
     * Profondeur puissance de deux. */
    static const uint8_t CMD_PROFONDEUR = 4u;
    CommandeMontante  file_cmd_[CMD_PROFONDEUR];
    uint8_t           cmd_tete_;
    uint8_t           cmd_queue_;

    /* Tampons d'emission. Membres et non variables locales : ENF-105 exige
     * 30 % de marge de pile, et 500 octets de tampon dans une trame d'appel
     * les mangeraient sur une tache dimensionnee au plus juste.
     * Un seul jeu suffit : les emissions sont sequentielles par construction
     * (canal unique, half-duplex). */
    uint8_t           tampon_charge_[RADIO_CHARGE_MAX];
    uint8_t           tampon_emission_[RADIO_PAQUET_MAX];

    /* Analyseur de la voie montante — le MEME code que la station sol et le
     * PC, celui que le fuzzer martele (ENF-304). Le vehicule aussi recoit une
     * entree hostile : un canal 915 MHz ouvert. */
    AircAnalyseur     analyseur_;
    uint8_t           tampon_reception_[RADIO_PAQUET_MAX];
};

/* ===========================================================================
 *  6. Note de conception — la puissance adaptative, EF-307
 *
 *  Le modele de propagation retenu est le DEUX RAYONS (materiel.md §4.1), pas
 *  l'espace libre : a 15 cm du sol on est au-dela du point de rupture des 2,7 m
 *  des le depart. L'attenuation suit d^4, soit 40 log10(d).
 *
 *  Maintenir une MARGE DE LIAISON CONSTANTE, c'est donc :
 *
 *      P(d) = P_ref + 40 log10( d / d_ref ),   bornee [P_min, P_max]
 *
 *  Implementee en entiers par une echelle geometrique de pas 1 dB : un pas de
 *  1 dB en d^4 correspond a un rapport de distance de 10^(1/40) = 1,05925.
 *  L'echelle est donc parcourue par multiplications successives par
 *  1059/1000 — aucun flottant, aucune table, erreur bornee a 1 dB.
 *
 *  ⚠️ La reference est PAR MODE, et c'est le point qui evite une erreur
 *  grossiere. Chaque mode est dimensionne pour une distance (materiel.md
 *  §4.3) : CLASSIQUE +17 dBm a 500 m, MAX +22 dBm a 1000 m. Prendre une
 *  reference unique reviendrait, en CLASSIQUE a 500 m, a descendre a +10 dBm —
 *  la marge annoncee de ~10 dB tomberait a ~3 dB, c'est-a-dire sous le seuil
 *  de perte. L'adaptation ne doit RIEN retirer a la marge de conception : elle
 *  ne fait que ne pas arroser inutilement quand la voiture est proche.
 *
 *  Consequence chiffree, mode MAX : plancher a +10 dBm atteint a
 *  1000 x 10^(-12/40) = 501 m. Mode CLASSIQUE : plancher atteint a
 *  500 x 10^(-7/40) = 334 m. En dessous, la puissance reste au plancher et la
 *  marge croit — ce qui est sans inconvenient.
 *
 *  L'arrondi est fait VERS LE HAUT (jamais sous-puissance) : le pas de 1 dB
 *  est franchi des que la distance passe le seuil.
 * ========================================================================= */

/* ===========================================================================
 *  7. Limites connues — a lire avant de faire confiance a ce module
 *
 *  L1. VOIE MONTANTE NON AUTHENTIFIEE. N'importe quel emetteur 915 MHz
 *      connaissant le format peut envoyer ARMER. C'est accepte en phase A
 *      parce qu'armer n'actionne RIEN (CDC §1.2) : cela demarre un
 *      enregistrement. ⚠️ A revoir imperativement avant la phase C, qui
 *      introduit un actionnement.
 *
 *  L2. HALF-DUPLEX. Pendant une emission, la puce n'ecoute pas. En CLASSIQUE
 *      le canal est occupe ~42 % du temps : une commande montante a environ
 *      58 % de chances d'etre entendue du premier coup. La station sol DOIT
 *      repeter. La deduplication par numero de sequence est faite ici.
 *
 *  L3. PAS D'ACQUITTEMENT DE COMMANDE dans ce module. L'accuse de reception
 *      est un evenement AIRC emis par la machine d'etat (changement d'etat,
 *      marque posee) : c'est elle qui sait si la commande a ete SUIVIE, et
 *      c'est cela que le pilote doit voir — pas un « recu » qui ne prouverait
 *      que la reception.
 *
 *  L4. UNE SEULE INSTANCE de RadioLoXX par carte. L'interruption DIO1 de
 *      RadioLib est un pointeur de fonction sans contexte. Une seconde
 *      instance echoue a l'initialisation, explicitement, plutot que de
 *      partager silencieusement le drapeau d'interruption.
 *
 *  L5. TRAMES > 255 OCTETS IMPOSSIBLES sur le canal. Refusees et comptees,
 *      jamais tronquees, jamais fragmentees. La fragmentation ferait de
 *      l'analyseur un assembleur a etat — la cible de fuzzing la plus fragile
 *      qui soit.
 *
 *  L6. L'OCCUPATION EST IMPUTEE AU DEPART du paquet, dans la tranche de 100 ms
 *      courante. Sur un paquet de 226 ms (BALISE) le compte est donc grumeleux
 *      — mais grumeleux DU BON COTE : il majore l'occupation instantanee, donc
 *      il refuse un peu trop tot plutot qu'un peu trop tard.
 *
 *  L7. EN MODE BALISE, LA TAILLE UTILE EST BORNEE PAR LE BUDGET, PAS PAR LE
 *      PROTOCOLE. A SF9/BW125, 60 % d'une seconde valent 600 ms, soit environ
 *      111 octets de paquet. Un paquet de 255 octets y couterait 1 250 304 us
 *      — plus que la fenetre entiere — et serait donc REFUSE INDEFINIMENT,
 *      avec son compteur qui monte. Ce n'est pas silencieux, mais il faut le
 *      savoir : la trame de balise doit rester courte (position, etat,
 *      tension), ce que materiel.md §4.3 prevoit deja.
 * ========================================================================= */

#endif /* AIRC_RADIO_H */
