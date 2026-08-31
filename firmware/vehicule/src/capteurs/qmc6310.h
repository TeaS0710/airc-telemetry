/* ===========================================================================
 *  AI_RC — pilote QMC6310U, magnetometre 3 axes, I2C (bus Wire, adresse 0x1C)
 *
 *  CDC rev. G : EF-109b, EF-109c, EF-602, EF-615 a EF-619, EF-108,
 *               ENF-301, ENF-306, EX-11.
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ CE N'EST PAS UNE BOUSSOLE. NE JAMAIS L'UTILISER COMME TELLE.
 *  ---------------------------------------------------------------------------
 *
 *  A 10-15 cm des ESC, ce capteur mesure le champ cree par le COURANT MOTEUR,
 *  pas le champ terrestre. L'ordre de grandeur decide : le champ terrestre vaut
 *  ~0,5 G, le champ d'un cable parcouru par 1000 A a 12 cm vaut plusieurs
 *  dizaines de gauss. Le terrestre est du bruit dans cette mesure, pas le
 *  signal.
 *
 *  CDC EF-602 : « Le magnetometre NE DOIT JAMAIS entrer dans l'estimation
 *  d'attitude. » Ce pilote ne fournit donc AUCUN cap, AUCUN azimut, AUCUNE
 *  grandeur en unites de champ terrestre. Il fournit une grandeur RELATIVE,
 *  moniteur de perturbation et image du courant (EF-615 a EF-619), dont
 *  l'etalonnage est indirect et se fait au PC.
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ LA SATURATION EST UN CAS NOMINAL — EF-109b
 *  ---------------------------------------------------------------------------
 *
 *  Pleine echelle +/-30 G, imposee systematiquement par le CDC. Au-dela de
 *  ~1500 A la mesure sature, et c'est ATTENDU, pas une panne.
 *
 *  Un champ sature donne un courant BORNE, PAS MESURE. La difference est toute
 *  la difference entre « le pic valait au moins 1500 A » et « le pic valait
 *  1500 A ». La seconde phrase est fausse, et c'est celle qu'un logiciel qui ne
 *  signale pas la saturation ferait dire au PC.
 *
 *  Le pilote detecte donc la saturation par DEUX criteres independants :
 *    1. le bit de debordement du capteur lui-meme (registre d'etat) ;
 *    2. le seuil AIRC_CHAMP_SATURATION du noyau partage, via
 *       airc_verifier_magneto().
 *  Deux criteres parce qu'ils ne detectent pas la meme chose : le bit du
 *  capteur voit un debordement de sa chaine interne, le seuil voit une valeur
 *  en butee. La valeur, elle, est CONSERVEE telle quelle (ENF-301).
 *
 *  ---------------------------------------------------------------------------
 *  EF-109c — RELEVE D'OFFSET A COURANT NUL, AVANT CHAQUE RUN
 *  ---------------------------------------------------------------------------
 *
 *  Le releve se fait vehicule immobile, moteurs coupes. Il capture la somme du
 *  champ terrestre local, des aimants permanents des moteurs et du magnetisme
 *  remanent du chassis — tout ce qui n'est pas du courant.
 *
 *  ⚠️ L'OFFSET N'EST JAMAIS SOUSTRAIT A BORD (ENF-301). Il est MESURE et
 *     JOURNALISE ; la soustraction est une analyse, elle se fait au PC, ou elle
 *     reste rejugeable. Soustraire a bord rendrait impossible de distinguer
 *     apres coup « le chassis s'est aimante » de « le zero a bouge ».
 *
 *  Le releve REFUSE de conclure si un echantillon sature ou si la dispersion
 *  est trop grande : dans ces deux cas le vehicule n'etait pas au repos ou les
 *  ESC n'etaient pas coupes, et l'offset obtenu serait un chiffre plausible et
 *  faux.
 *
 *  ---------------------------------------------------------------------------
 *  DISCIPLINE
 *    C++17 restreint, aucune allocation, aucun flottant.
 *    Le pilote ne lit jamais l'horloge : `maintenant_us` est fourni.
 *    ⚠️ Le bus Wire porte aussi le BME280 et l'OLED. Ce pilote ne prend aucun
 *       verrou : TOUT le trafic Wire doit vivre dans UNE SEULE tache. La
 *       consequence d'architecture est assumee et documentee : le magnetometre
 *       est acquis sur le coeur 0, pas sur le coeur 1 — aucune exigence de
 *       gigue ne pese sur cette voie (EF-103 ne couvre que l'inertiel).
 *  ========================================================================= */

#ifndef AIRC_CAPTEUR_QMC6310_H
#define AIRC_CAPTEUR_QMC6310_H

#include <stdint.h>
#include <stdbool.h>

#include <Wire.h>

#include "../../../commun/airc_trames.h"
#include "../../../commun/airc_plausibilite.h"

/* ---------------------------------------------------------------------------
 *  Codes d'echec
 * ------------------------------------------------------------------------- */
typedef enum {
    QMC6310_OK = 0,
    QMC6310_E_CONFIG_INVALIDE,
    QMC6310_E_BUS_MUET,          /* aucun acquittement I2C a cette adresse    */
    QMC6310_E_IDENTITE,
    QMC6310_E_RELECTURE,
    QMC6310_E_PAS_INITIALISE
} Qmc6310Echec;

const char *qmc6310_texte_echec(Qmc6310Echec code);

/* ---------------------------------------------------------------------------
 *  Motifs de refus du releve d'offset — EF-109c
 * ------------------------------------------------------------------------- */
typedef enum {
    QMC6310_OFFSET_VALIDE = 0,
    QMC6310_OFFSET_EN_COURS,        /* pas encore assez d'echantillons        */
    QMC6310_OFFSET_SATURE,          /* du courant circulait : ESC non coupes  */
    QMC6310_OFFSET_DISPERSE,        /* vehicule pas immobile, ou perturbation */
    QMC6310_OFFSET_AUCUN_RELEVE
} Qmc6310MotifOffset;

const char *qmc6310_texte_motif_offset(Qmc6310MotifOffset motif);

/* ---------------------------------------------------------------------------
 *  Configuration
 * ------------------------------------------------------------------------- */
typedef struct {
    TwoWire *bus;              /* Wire, DEJA demarre par l'appelant           */
    uint8_t  adresse;          /* 0x1C sur la T-Beam Supreme                  */
    uint16_t cadence_hz;       /* 10, 50, 100 ou 200. EF-109b exige >= 200    */

    /* Echelle. ⚠️ Seul +/-30 G est accepte, pour deux raisons qui vont dans le
       meme sens : EF-109b l'impose systematiquement, et c'est la seule plage
       dont le quantum vaut exactement 1 mG — ce qui rend le seuil entier de
       airc_verifier_magneto() FIDELE. Sur +/-12 G le quantum vaut 0,4 mG,
       l'arrondi entier declencherait la saturation trop tot, donc un drapeau
       faux. Le champ est present pour etre journalise, pas pour etre change. */
    uint8_t  pleine_echelle_g;      /* 30                                     */
    int32_t  echelle_mg_par_lsb;    /* 1 a +/-30 G (1000 LSB/G)               */

    /* Sur-echantillonnage interne. Codes registre bruts, journalises tels
       quels : leur codage exact depend de la revision de fiche, et ce pilote
       publie l'octet REELLEMENT ecrit plutot qu'une interpretation. */
    uint8_t  code_osr1;
    uint8_t  code_osr2;

    /* Registre de signe d'axes (0x29) — particularite QST. Journalise,
       configurable (EX-11).
       ⚠️ WRITE-ONLY, source primaire : QST QMC6310 Datasheet Rev.C
       (Doc# 13-52-17), section 9.1 « Register Map » (Table 14). Ce tableau,
       qui fait autorite pour l'acces R/W de chaque registre, ne couvre QUE
       0x00-0x0B ; 0x29 en est absent. Le meme document n'emploie 0x29 QUE en
       ECRITURE, dans LES TROIS exemples d'application de la section 7
       (Normal/Continuous/Self-test Mode Setup) : jamais une seule relecture.
       Ce pilote ecrit ce registre et ne le relit pas — voir qmc6310.cpp. */
    uint8_t  valeur_registre_signe;

    uint8_t  identite_attendue;     /* 0x80                                   */
    uint16_t fige_seuil;            /* echantillons identiques toleres        */

    /* Releve d'offset : dispersion maximale toleree, en LSB, pour declarer le
       releve valable. 30 LSB a 1 mG/LSB = 30 mG, soit ~6 % du champ terrestre :
       assez serre pour attraper un vehicule qu'on bouge, assez large pour ne
       pas rejeter sur le bruit du capteur. */
    int32_t  offset_dispersion_max_lsb;
} Qmc6310Config;

void qmc6310_config_defaut(Qmc6310Config *c);

/* ---------------------------------------------------------------------------
 *  Mesure — unites BRUTES du capteur (EF-108), aucune correction appliquee
 * ------------------------------------------------------------------------- */
typedef struct {
    int16_t  x;
    int16_t  y;
    int16_t  z;
    uint64_t t_us;              /* base de temps fournie par l'appelant       */
    uint16_t drapeaux;          /* AIRC_Q_SATURE, AIRC_Q_FIGE, ...            */
    bool     debordement_capteur;  /* bit de debordement du capteur lui-meme  */
} Qmc6310Mesure;

/* ---------------------------------------------------------------------------
 *  Offset a courant nul — EF-109c. Journalise, JAMAIS applique a bord.
 * ------------------------------------------------------------------------- */
typedef struct {
    int32_t            moyenne[3];      /* LSB, moyenne entiere               */
    int32_t            dispersion[3];   /* max - min, LSB                     */
    uint16_t           nb_echantillons;
    Qmc6310MotifOffset motif;
    bool               valide;
} Qmc6310Offset;

/* ---------------------------------------------------------------------------
 *  Diagnostic
 * ------------------------------------------------------------------------- */
typedef struct {
    uint8_t  identite;
    uint8_t  ctrl1_ecrit;
    uint8_t  ctrl2_ecrit;
    uint16_t cadence_reelle_hz;
    uint8_t  pleine_echelle_g;

    uint32_t nb_mesures;
    uint32_t nb_saturations;       /* EF-109b : ce compteur part dans le log  */
    uint32_t nb_debordements_capteur;
    uint32_t nb_erreurs_bus;
    uint32_t nb_non_pretes;        /* appels sans donnee neuve : normal       */
} Qmc6310Diag;

/* ---------------------------------------------------------------------------
 *  Etat
 * ------------------------------------------------------------------------- */
typedef struct {
    Qmc6310Config cfg;
    bool          initialise;
    Qmc6310Echec  echec;
    uint8_t       registre_fautif;
    uint8_t       valeur_ecrite;    /* dernier octet ecrit au registre fautif  */
    uint8_t       valeur_relue;     /* dernier octet relu, si QMC6310_E_RELECTURE */

    AircDetecteurFige fige[3];

    /* releve d'offset en cours */
    bool     releve_actif;
    uint16_t releve_cible;
    uint16_t releve_nb;
    int64_t  releve_somme[3];
    int32_t  releve_min[3];
    int32_t  releve_max[3];
    bool     releve_sature;

    Qmc6310Offset offset;
    Qmc6310Diag   diag;
} Qmc6310;

/* ===========================================================================
 *  API
 * ========================================================================= */

/* Initialise le capteur : identite, reset logiciel, registre de signe, plage,
 * cadence, mode continu. Chaque registre de configuration est RELU et compare
 * a ce qui a ete ecrit ; une divergence fait echouer l'init.
 * Rend true si le capteur est utilisable. */
bool qmc6310_init(Qmc6310 *e, const Qmc6310Config *cfg);

/* Lecture NON BLOQUANTE.
 *
 * Rend true si une mesure NEUVE a ete recuperee, false sinon — sans attendre,
 * sans boucler sur le drapeau de donnee prete. Un false n'est pas une erreur :
 * a 200 Hz, la plupart des appels d'une boucle plus rapide rendent false.
 *
 * En cas d'erreur de bus, rend false, incremente `nb_erreurs_bus` et pose
 * AIRC_Q_SOURCE_ABSENTE dans `mesure->drapeaux` : le capteur muet est un fait
 * journalisable, pas un silence (ENF-306). */
bool qmc6310_lire(Qmc6310 *e, Qmc6310Mesure *mesure, uint64_t maintenant_us);

/* ---------------------------------------------------------------------------
 *  Releve d'offset a courant nul — EF-109c
 * ------------------------------------------------------------------------- */

/* Demarre un releve. Les appels suivants a qmc6310_lire() alimentent le releve
 * en plus de rendre la mesure. `nb_echantillons` : 200 a 200 Hz = 1 seconde.
 * Un releve en cours est abandonne et remplace. */
void qmc6310_offset_debut(Qmc6310 *e, uint16_t nb_echantillons);

/* Vrai quand le releve a reuni ses echantillons. Ne dit rien de sa validite. */
bool qmc6310_offset_pret(const Qmc6310 *e);

/* Conclut le releve. Rend true si l'offset est EXPLOITABLE ; sinon `sortie`
 * porte le motif du refus et `valide` est faux.
 *
 * ⚠️ Un refus n'est pas un incident : c'est le systeme qui dit « je n'ai pas
 *    mesure un zero, j'ai mesure autre chose ». Armer avec un offset refuse
 *    revient a soustraire au PC une constante fausse a toute la voie courant. */
bool qmc6310_offset_conclure(Qmc6310 *e, Qmc6310Offset *sortie);

/* Dernier offset releve, valide ou non. Toujours journalisable. */
const Qmc6310Offset *qmc6310_offset(const Qmc6310 *e);

const Qmc6310Diag *qmc6310_diag(const Qmc6310 *e);

#endif /* AIRC_CAPTEUR_QMC6310_H */
