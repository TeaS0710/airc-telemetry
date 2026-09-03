/* ===========================================================================
 *  AI_RC — definition unique du protocole de trames
 *
 *  C99 strict. AUCUNE dependance, AUCUNE allocation, AUCUNE entree/sortie,
 *  AUCUN acces a l'horloge. Ce module prend des octets et rend des structures,
 *  ou une erreur.
 *
 *  Il compile a l'identique sur QUATRE cibles :
 *    - T-Beam Supreme   fabrique les trames
 *    - T3-S3 station sol verifie ce qu'elle recoit
 *    - PC, via cffi      les decode
 *    - un fuzzer desktop prouve qu'aucune sequence d'octets ne le fait planter
 *
 *  C'est ce qui garantit qu'il ne peut pas exister deux definitions du
 *  protocole, donc pas de derive silencieuse entre l'emetteur et le decodeur.
 *
 *  Exigences CDC rev. G : EF-206, EF-207, EF-208, EX-01, EX-02, ENF-101,
 *  ENF-106, ENF-301, ENF-304.
 *  ========================================================================= */

#ifndef AIRC_TRAMES_H
#define AIRC_TRAMES_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

/* ⚠️ LA CHARGE DE LA TRAME LIEN (type 0x30) EST INCLUSE ICI, PAS ECRITE ICI.
 *  Elle est la seule charge du protocole que le vehicule n'ecrit jamais : elle
 *  est produite par la STATION SOL, a partir de mesures du modem. Elle vit donc
 *  dans son propre fichier — mais elle est incluse par celui-ci, pour que
 *  quiconque possede le protocole possede aussi cette charge, sans avoir a le
 *  savoir. Le raisonnement complet est en tete de `trame_lien.h`.
 *
 *  Inclus AVANT `extern "C" {` : `trame_lien.h` ouvre son propre bloc, et les
 *  en-tetes standards n'ont ainsi pas a etre traverses en liaison C. */
#include "trame_lien.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 *  Assertion a la compilation
 *
 *  CDC stack.md §4 : « une trame mal dimensionnee ne compile pas ».
 *  Ecrite a la main plutot qu'avec <assert.h> : ce module doit compiler en
 *  C99 strict sans aucune dependance, y compris sur des chaines d'outils
 *  embarquees minimales.
 * ------------------------------------------------------------------------- */
#define AIRC_ASSERT_COMPILATION(cond, nom) \
    typedef char airc_assert_##nom[(cond) ? 1 : -1]

/* ---------------------------------------------------------------------------
 *  Version du format — CDC EX-02
 *
 *  Le PC DOIT lire toutes les versions >= 1. Une evolution du protocole NE DOIT
 *  JAMAIS rendre un log anterieur illisible.
 * ------------------------------------------------------------------------- */
#define AIRC_FORMAT_VERSION   1u

/* ---------------------------------------------------------------------------
 *  Structure d'une trame — CDC EX-01 (auto-descriptive)
 *
 *     +--------+--------+--------+--------+----------+--------+
 *     | SYNC   | type   | long.  | seq    | charge   | CRC16  |
 *     | 2 o    | 1 o    | 1 o    | 2 o    | 0-255 o  | 2 o    |
 *     +--------+--------+--------+--------+----------+--------+
 *      \_________________ couvert par le CRC _________/
 *
 *  Le champ LONGUEUR est explicite, jamais deduit du type : c'est ce qui permet
 *  a un decodeur ancien d'ignorer proprement un type inconnu et de poursuivre
 *  la lecture (EX-01).
 *
 *  Mot de synchro asymetrique (A5 5A) : facilite la resynchronisation apres
 *  une rafale d'erreurs, et reduit la probabilite de faux positif dans des
 *  donnees d'accelerometre.
 * ------------------------------------------------------------------------- */
#define AIRC_SYNC0            0xA5u
#define AIRC_SYNC1            0x5Au

#define AIRC_ENTETE_TAILLE    6u      /* sync(2) + type(1) + long(1) + seq(2) */
#define AIRC_CRC_TAILLE       2u
#define AIRC_CHARGE_MAX       255u
#define AIRC_TRAME_MAX        (AIRC_ENTETE_TAILLE + AIRC_CHARGE_MAX + AIRC_CRC_TAILLE)

/* ---------------------------------------------------------------------------
 *  ⚠️ REGLE D'EVOLUTION DU PROTOCOLE — CDC EX-02, EX-01. A LIRE AVANT D'AJOUTER
 *     LE MOINDRE CHAMP.
 *
 *  ON FAIT GRANDIR CE PROTOCOLE EN AJOUTANT DES TYPES, JAMAIS EN FAISANT
 *  GROSSIR UNE CHARGE EXISTANTE.
 *
 *  Un type inconnu est deja consomme sans bloquer la lecture : le champ
 *  LONGUEUR est explicite, donc un decodeur qui ne connait pas un type sait
 *  quand meme ou finit la trame et poursuit (AIRC_TYPE_INCONNU n'est pas une
 *  erreur). Consequence, dans les DEUX sens :
 *    - un log ANCIEN reste lisible par un outil NEUF  : les types qu'il porte
 *      n'ont pas change de taille, donc pas de charge tronquee ;
 *    - un log NEUF reste lisible par un outil ANCIEN  : les types qu'il ne
 *      connait pas sont traverses proprement.
 *
 *  A l'inverse, allonger la charge d'un type deja emis casse les deux sens a
 *  la fois : l'outil neuf lit AIRC_LONGUEUR_INVALIDE sur tous les logs
 *  anterieurs, et l'outil ancien lit les nouveaux champs comme si de rien
 *  n'etait — c'est-a-dire lit du faux sans jamais le dire.
 *
 *  PRECEDENT VECU (defaut D9, aout 2026) : huit compteurs ont ete ajoutes DANS
 *  `AircPiedRun`, portant sa charge de 16 a 48 octets. Mesure : le rejeu du
 *  corpus de non-regression est tombe a 1 cas sur 12 — et le seul qui passait
 *  etait celui qui n'a pas de pied. Les compteurs vivent depuis dans un type
 *  a eux, AIRC_T_DIAG. La charge du pied n'a pas bouge et ne bougera pas.
 *
 *  Corollaires pratiques :
 *    - un champ `reserve[]` deja present peut etre CONSOMME (taille inchangee) ;
 *    - tout le reste passe par un type nouveau ;
 *    - un type nouveau se prend dans une plage etablie ci-dessous, jamais avec
 *      le bit de poids fort, qui est reserve a l'experimental.
 * ------------------------------------------------------------------------- */

/* ---------------------------------------------------------------------------
 *  Types de trames
 *
 *  ⚠️ LE BIT DE POIDS FORT MARQUE L'EXPERIMENTAL — CDC EF-952, EF-951.
 *
 *  type & 0x80 != 0  =>  fonction experimentale, en quarantaine.
 *
 *  Ce choix met la cloison DANS LE PROTOCOLE plutot que dans une convention de
 *  nommage : un consommateur etabli refuse structurellement un type >= 0x80,
 *  et l'oubli devient impossible.
 * ------------------------------------------------------------------------- */
#define AIRC_BIT_EXPERIMENTAL 0x80u

typedef enum {
    /* --- meta et controle --- */
    AIRC_T_HDR        = 0x01,  /* en-tete de run           — CDC EF-205 */
    AIRC_T_PIED       = 0x02,  /* pied de run              — CDC EF-208 */
    AIRC_T_BATTEMENT  = 0x03,  /* battement de coeur       — CDC EF-207 */
    AIRC_T_CAL        = 0x04,  /* offsets de calibration   — CDC EF-210 */
    AIRC_T_EVT        = 0x05,  /* evenement horodate       — CDC EF-401.. */
    AIRC_T_DIAG       = 0x06,  /* compteurs de renoncement — CDC ENF-306, D9 */
    AIRC_T_INCERT     = 0x07,  /* incertitude des grandeurs vehicule — EF-613 */

    /* --- acquisition, par blocs --- */
    AIRC_T_ACC        = 0x10,  /* accelerometre  4 kHz */
    AIRC_T_GYR        = 0x11,  /* gyroscope      1 kHz */
    AIRC_T_MAG        = 0x12,  /* magnetometre   200 Hz */
    AIRC_T_GNSS       = 0x13,  /* GNSS           10 Hz */
    AIRC_T_ENV        = 0x14,  /* BME280         10 Hz */
    AIRC_T_SYS        = 0x15,  /* etat systeme   1 Hz */

    /* --- liaison radio, condense --- */
    AIRC_T_CHAUD      = 0x20,  /* trame d'etat rapide */
    AIRC_T_FROID      = 0x21,  /* trame lente */

    /* --- ajoute par la station sol --- */
    /* Sa charge est definie dans `trame_lien.h` (inclus en tete de ce
       fichier) : `AircLienEtat`, 106 octets, avec son propre numero de
       version. Comme CHAUD et FROID, elle reste une charge LIBRE pour le
       decodeur generique — `airc_taille_charge_attendue` rend 0 — de sorte
       qu'un outil qui ne la connait pas la traverse proprement (EX-01) et que
       le relais n'ait rien a re-serialiser. */
    AIRC_T_LIEN       = 0x30,  /* RSSI, SNR, pertes        — CDC EF-309 */

    /* --- EXPERIMENTAL — CDC §2.10, bit de poids fort a 1 --- */
    AIRC_T_EXP_SPECTRE = 0x80, /* spectre brut             — CDC EF-408c */
    AIRC_T_EXP_ORDRE   = 0x81  /* suivi d'ordre            — CDC EF-407/408 */
} AircTypeTrame;

/* ---------------------------------------------------------------------------
 *  Drapeaux de qualite — CDC ENF-301
 *
 *  « La donnee brute NE DOIT JAMAIS etre ecrasee, bornee ni filtree dans le
 *    chemin d'acquisition. Elle DOIT etre accompagnee d'un champ de drapeaux. »
 *
 *  Ces drapeaux SIGNALENT, ils ne corrigent pas.
 * ------------------------------------------------------------------------- */
#define AIRC_Q_OK              0x0000u
#define AIRC_Q_ECRETE          0x0001u  /* pleine echelle atteinte, valeur conservee */
#define AIRC_Q_HORS_BORNES     0x0002u  /* impossibilite physique */
#define AIRC_Q_FIGE            0x0004u  /* valeur identique trop longtemps */
#define AIRC_Q_SAUT            0x0008u  /* variation impossible (voies lentes seulement) */
#define AIRC_Q_DEFAUT_TEMPOREL 0x0010u  /* echantillon manque ou gigue excessive */
#define AIRC_Q_FIX_DEGRADE     0x0020u  /* GNSS insuffisant */
#define AIRC_Q_SATURE          0x0040u  /* magnetometre en butee */
#define AIRC_Q_SOURCE_ABSENTE  0x0080u  /* capteur muet */
#define AIRC_Q_EXPERIMENTAL    0x0100u  /* issu du compartiment experimental */

/* ---------------------------------------------------------------------------
 *  Drapeaux de sortie experimentale — CDC EF-956
 *
 *  « Une sortie sans drapeau est refusee. »
 * ------------------------------------------------------------------------- */
typedef enum {
    AIRC_EXP_VALIDE       = 0,
    AIRC_EXP_RAIE_ABSENTE = 1,  /* pic < 8 dB au-dessus du plancher — EF-957 */
    AIRC_EXP_AMBIGU       = 2,  /* coincide avec un harmonique      — EF-958 */
    AIRC_EXP_HORS_DOMAINE = 3,  /* sous la borne de chirp           — EF-959 */
    AIRC_EXP_SATURE       = 4
} AircDrapeauExp;

/* ---------------------------------------------------------------------------
 *  Codes de retour
 * ------------------------------------------------------------------------- */
typedef enum {
    AIRC_OK               =  0,
    AIRC_INCOMPLET        = -1,  /* pas assez d'octets, rappeler plus tard */
    AIRC_SYNC_ABSENT      = -2,
    AIRC_CRC_FAUX         = -3,
    AIRC_TYPE_INCONNU     = -4,  /* trame valide, type non gere : a IGNORER, pas une erreur */
    AIRC_LONGUEUR_INVALIDE = -5,
    AIRC_ARGUMENT_INVALIDE = -6,
    AIRC_TAMPON_TROP_PETIT = -7
} AircResultat;

/* ===========================================================================
 *  CHARGES UTILES
 *
 *  Toutes les grandeurs sont en ENTIERS, en unites brutes capteur (CDC EF-108).
 *  La conversion physique se fait en aval, sur le PC.
 *
 *  Le temps est en microsecondes. Dans les blocs, il est RELATIF au debut de
 *  run sur 32 bits — ce qui borne un run a 71 minutes. La valeur absolue en
 *  uint64 vit dans l'en-tete et dans chaque battement (CDC ENF-106) : un
 *  debordement est donc detectable et rattrapable.
 * ========================================================================= */

/* --- En-tete de run — CDC EF-205 ---------------------------------------- */
typedef struct {
    uint16_t version_format;      /* AIRC_FORMAT_VERSION */
    uint64_t horodatage_utc_us;   /* origine absolue du run */
    uint32_t horodatage_rtc_s;    /* PCF8563, secondes depuis epoque */
    uint32_t version_firmware;    /* hash court du commit */
    uint32_t crc_config;          /* empreinte de la configuration active */
    uint32_t crc_terrain;         /* empreinte du terrain actif — CDC EF-905 */
    uint8_t  profil_vehicule;     /* 0 = A speedrun, 1 = B touring */
    uint8_t  mode_log;            /* 0 = rafale, 1 = continu */
    uint8_t  mode_radio;          /* 0 = classique, 1 = max, 2 = balise */
    uint8_t  modele_dyn_gnss_confirme; /* ⚠️ CDC EF-104 : relu, pas suppose */
    uint16_t cadence_accel_hz;    /* cadences REELLES — CDC EF-101c */
    uint16_t cadence_gyro_hz;
    uint16_t cadence_magneto_hz;
    uint16_t cadence_gnss_hz;
    uint16_t cadence_baro_hz;
    int32_t  masse_g;             /* caracteristiques vehicule */
    int32_t  diametre_pneu_um;
    int32_t  rapport_final_x1000;
    int32_t  pression_depart_pa;
    int16_t  temperature_depart_cdeg;
    uint16_t humidite_depart_pmille;
    uint16_t sources_presentes;   /* masque — CDC EX-08 : le PC decouvre */
} AircEnteteRun;

/* --- Incertitude des grandeurs vehicule — CDC EF-613 --------------------
 *
 *  ⚠️ POURQUOI CE TYPE EXISTE.
 *  `masse_g`, `diametre_pneu_um` et `rapport_final_x1000` ci-dessus voyagent
 *  comme des ENTIERS : rien ne distingue une mesure d'une estimation. Or la
 *  masse entre LINEAIREMENT dans la force (F = m*a + trainee) donc dans la
 *  puissance et dans le CdA identifie : 12 % d'erreur sur une masse ESTIMEE,
 *  c'est 12 % d'erreur sur le CdA publie — l'incertitude DOMINANTE de toute
 *  la chaine aerodynamique, et jusqu'ici invisible dans le resultat.
 *
 *  `config_lire_vehicule` (config.h/.cpp, section [incertitudes] du .cfg)
 *  connait desormais cette incertitude, EN POUR MILLE de la grandeur
 *  associee. Ce type la fait voyager jusqu'au PC, qui seul peut la
 *  PROPAGER dans l'intervalle de confiance publie (CDC EF-613 : « toute
 *  grandeur derivee porte un indicateur de validite issu de ses entrees »).
 *
 *  ⚠️ POURQUOI UN TYPE A PART, ET PAS TROIS CHAMPS DE PLUS DANS AircEnteteRun.
 *  Regle d'evolution du protocole ci-dessus (precedent D9) : on fait grandir
 *  ce protocole en AJOUTANT DES TYPES, jamais en faisant grossir une charge
 *  existante. AircEnteteRun est deja lue par tous les outils passes et
 *  futurs ; l'alonger casserait EX-02 dans les deux sens.
 *
 *  Emise UNE FOIS par run, immediatement apres AIRC_T_HDR — jamais avant : un
 *  outil qui lit l'incertitude avant l'en-tete n'a pas encore de run auquel
 *  la rattacher.
 *
 *  0 = valeur consideree comme MESUREE (cle absente du .cfg) : c'est aussi ce
 *  que rend un log ecrit par un firmware anterieur a ce type, qui ne l'emet
 *  simplement pas — absence de trame, pas un zero fabrique par le decodeur
 *  (un outil qui ne voit jamais ce type ne doit jamais inventer une certitude
 *  qu'il n'a pas constatee). */
typedef struct {
    uint16_t masse_g_pmille;              /* +/- masse_g_pmille / 1000        */
    uint16_t diametre_pneu_um_pmille;
    uint16_t rapport_final_x1000_pmille;
} AircIncert;

/* --- Pied de run — CDC EF-208 -------------------------------------------
 *
 *  ⚠️ CETTE CHARGE FAIT 16 OCTETS SUR LE FIL ET N'EN FERA JAMAIS PLUS.
 *  Tout log ecrit depuis la version 1 du format porte un pied de 16 octets.
 *  L'allonger casse la lecture de tous ces logs (voir la regle d'evolution en
 *  tete de fichier). Ce qu'on veut publier en plus va dans AIRC_T_DIAG.
 * ------------------------------------------------------------------------- */
typedef struct {
    uint32_t duree_us;
    uint32_t nb_trames_ecrites;
    uint32_t nb_echantillons_perdus;
    uint8_t  fin_normale;         /* 0 = coupure detectee au redemarrage */
    uint8_t  reserve[3];
} AircPiedRun;

/* --- Diagnostic de renoncement, de perte et de refus — CDC ENF-306 -------
 *
 *  ⚠️ POURQUOI CE TYPE EXISTE (defaut D9).
 *  Ces huit compteurs existent depuis l'origine cote firmware (principal.cpp,
 *  radio.h) et sont incrementes correctement : le defaut n'a jamais ete qu'ils
 *  manquent, c'est qu'AUCUN LECTEUR n'existait — ils mouraient dans la RAM a
 *  chaque redemarrage. « Renoncements comptes, jamais silencieux » n'a de sens
 *  que si le compte SORT de la carte.
 *
 *  ⚠️ POURQUOI DANS UN TYPE A EUX, ET PAS DANS LE PIED DE RUN.
 *  Un premier correctif les avait mis dans `AircPiedRun`, dont la charge est
 *  passee de 16 a 48 octets : tous les logs anterieurs sont devenus illisibles
 *  (11 cas du corpus de non-regression sur 12), en violation d'EX-02. Voir la
 *  regle d'evolution en tete de fichier.
 *
 *  Emise a 1 Hz pendant le run, en CUMULS depuis le demarrage : une trame
 *  perdue ne perd donc rien d'autre que sa resolution temporelle, et la
 *  derniere recue porte le total. `t0_us` date le releve — sans lui, on ne
 *  saurait pas dire QUAND les renoncements se sont concentres, or c'est
 *  exactement ce qu'on cherche quand un trou de cadence apparait dans le log.
 * ------------------------------------------------------------------------- */
typedef struct {
    uint32_t t0_us;                       /* relatif au debut de run */
    uint32_t nb_renoncements_spi;         /* -> principal.cpp s_nb_renoncements_spi  */
    uint32_t nb_renoncements_wire;        /* -> principal.cpp s_nb_renoncements_wire */
    uint32_t nb_cmd_perdues;              /* -> principal.cpp s_nb_cmd_perdues       */
    uint32_t nb_refus_occupation_chaud;   /* -> DiagnosticRadio (radio.h)            */
    uint32_t nb_refus_occupation_froid;   /* -> DiagnosticRadio (radio.h)            */
    uint32_t nb_reports_evenement;        /* -> DiagnosticRadio (radio.h)            */
    uint32_t nb_creneaux_manques;         /* -> DiagnosticRadio (radio.h)            */
    uint32_t attente_evenement_max_us;    /* -> DiagnosticRadio (radio.h)            */
} AircDiag;

/* --- Battement — CDC EF-207 --------------------------------------------- */
typedef struct {
    uint64_t horodatage_us;       /* absolu : rattrape un debordement du relatif */
    uint32_t compteur_accel;      /* cumuls par source : un log tronque reste */
    uint32_t compteur_gyro;       /* exploitable, et les manques chiffrables */
    uint32_t compteur_magneto;
    uint32_t compteur_gnss;
    uint32_t compteur_env;
    uint16_t drapeaux_qualite;
    uint8_t  etat_systeme;
    uint8_t  charge_cpu_pct;
} AircBattement;

/* --- Bloc inertiel — accelerometre ou gyroscope -------------------------- */
#define AIRC_BLOC_ECH_MAX  40u    /* (255 - 7) / 6 = 41, arrondi a 40 */

typedef struct {
    uint32_t t0_us;               /* relatif au debut de run */
    uint16_t cadence_hz;
    uint8_t  nb_echantillons;
    uint8_t  reserve;
    int16_t  x[AIRC_BLOC_ECH_MAX];
    int16_t  y[AIRC_BLOC_ECH_MAX];
    int16_t  z[AIRC_BLOC_ECH_MAX];
    uint16_t drapeaux_qualite;    /* agrege sur le bloc */
} AircBlocInertiel;

/* --- GNSS --------------------------------------------------------------- */
typedef struct {
    uint32_t t0_us;
    int32_t  latitude_udeg;
    int32_t  longitude_udeg;
    int32_t  altitude_mm;
    int32_t  vitesse_nord_mms;    /* Doppler 3D — l'ancre du systeme */
    int32_t  vitesse_est_mms;
    int32_t  vitesse_bas_mms;
    uint32_t route_mdeg;
    uint16_t precision_horiz_cm;
    uint16_t precision_vit_mms;
    uint8_t  nb_satellites;
    uint8_t  type_fix;
    uint8_t  cn0_moyen_dbhz;      /* ⚠️ covariable de perturbation — CDC EF-615 */
    uint8_t  reserve;
    uint16_t drapeaux_qualite;
} AircGnss;

/* --- Environnement ------------------------------------------------------ */
typedef struct {
    uint32_t t0_us;
    int32_t  pression_pa;
    int16_t  temperature_cdeg;
    uint16_t humidite_pmille;
    uint16_t drapeaux_qualite;
    uint16_t reserve;
} AircEnv;

/* --- Etat systeme ------------------------------------------------------- */
typedef struct {
    uint32_t t0_us;
    uint16_t tension_batterie_mv;
    int16_t  courant_batterie_ma; /* signe : negatif = charge — CDC EF-256 */
    uint8_t  etat;
    uint8_t  autonomie_pct;
    uint8_t  remplissage_tampon_pct;
    uint8_t  charge_cpu_pct;
    uint16_t marge_pile_min_pct;  /* CDC ENF-105 */
    uint16_t drapeaux_qualite;
} AircSys;

/* ===========================================================================
 *  Charges des trames RADIO condensees — CDC EF-302, EF-304
 *
 *  ⚠️ POURQUOI CES DEUX STRUCTURES EXISTENT.
 *  Les types AIRC_T_CHAUD (0x20) et AIRC_T_FROID (0x21) ont une charge LIBRE
 *  dans le protocole gele (`airc_taille_charge_attendue` rend 0). Le firmware
 *  y recopiait la charge d'un `AircGnss` (42 o) et d'un `AircSys` (16 o) —
 *  « pour ne pas inventer un format de plus ». Le resultat, mesure par le
 *  calcul de temps d'antenne : un paquet CHAUD de 50 o, une demande
 *  d'occupation de 68,7 % en CLASSIQUE et 74,0 % en MAX contre 60 % permis, et
 *  une cadence d'etat qui tombe a ~17,3 Hz pour 25 exiges — pendant que le
 *  compteur d'occupation affichait ~50 %, c'est-a-dire une valeur saine.
 *
 *  La liaison radio n'est PAS le journal. Le journal SD porte tout, a pleine
 *  resolution ; la radio porte ce qu'il faut pour DECIDER en direct, et rien
 *  d'autre. Ces deux structures sont ce tri, ecrit une seule fois, partage par
 *  le vehicule qui emet, la station qui affiche et le PC qui relit.
 *
 *  ⚠️ CE QUI RESTE ET CE QUI DESCEND DANS LA TRAME LENTE
 *    CHAUD, 25 Hz — ce qui change VRAIMENT toutes les 40 ms :
 *      la position, la vitesse, la date de MESURE du fix, et les drapeaux qui
 *      disent si on peut y croire (CDC EF-613 : toute grandeur derivee porte
 *      son indicateur de validite).
 *    FROID, 5 Hz — ce qui bouge a l'echelle de la seconde :
 *      l'etat systeme complet, ET la qualite GNSS (nombre de satellites, type
 *      de fix) qui ne change pas 25 fois par seconde.
 *
 *  Ce qui a ete RETIRE de la voie radio, et ou cela reste lisible :
 *    altitude, vitesses nord/est/bas separees, route, precisions, CN0 — dans
 *    le journal SD a 10 Hz (`AircGnss`, intact). Aucune de ces grandeurs ne
 *    sert a piloter en direct ; toutes servent a l'analyse, qui est hors ligne.
 * ========================================================================= */

/* --- Trame CHAUD (0x20) : position et vitesse, 25 Hz — 16 o sur le fil ---- */
typedef struct {
    uint32_t t0_us;               /* instant de MESURE du fix, PAS d'emission :
                                     a 25 Hz sur un GNSS a 10 Hz, la meme
                                     position part deux ou trois fois. Sans
                                     cette date, le sol compterait 25 mesures
                                     par seconde la ou il n'y en a que 10. */
    int32_t  latitude_udeg;
    int32_t  longitude_udeg;
    uint16_t vitesse_sol_cms;     /* norme HORIZONTALE, cm/s.
                                     ⚠️ Le mm/s (int32) du journal ne tient pas
                                     dans le budget : 4 o de plus font passer le
                                     paquet de 22 a 24 o, et le mode MAX de
                                     48,6 % a 52,5 % d'occupation, donc au-dessus
                                     du plafond periodique — les trames seraient
                                     refusees et la cadence retomberait. Le cm/s
                                     couvre 0 a 655,35 m/s ; au-dela la valeur
                                     est bornee ET AIRC_Q_HORS_BORNES est leve,
                                     jamais bornee en silence (CDC ENF-306). */
    uint16_t drapeaux_qualite;    /* CDC ENF-301 / EF-613 */
} AircChaud;

#define AIRC_CHAUD_TAILLE  16u    /* octets sur le fil */

/* --- Trame FROID (0x21) : etat systeme ET position, 5 Hz — 25 o ---------- */
typedef struct {
    uint32_t t0_us;

    /* ⚠️ LA POSITION EST DANS LA TRAME LENTE, DANS LES TROIS MODES.
     *  En BALISE (CDC EF-302c) la trame lente est la SEULE trame periodique
     *  emise : `periode_chaud_us = 0`. Une trame lente sans position faisait
     *  du mode « retrouver la voiture » un mode qui ne dit jamais ou elle est.
     *  La position n'est donc pas ajoutee « quand le mode est BALISE » — un
     *  format qui depend du mode est un format qu'on lit de travers le jour ou
     *  le mode n'est pas celui qu'on croit. Elle est LA, toujours. Effet de
     *  bord voulu : en CLASSIQUE et en MAX, une position continue d'arriver a
     *  5 Hz meme si toutes les trames CHAUD sont refusees. */
    int32_t  latitude_udeg;
    int32_t  longitude_udeg;

    uint16_t tension_batterie_mv;
    int16_t  courant_batterie_ma; /* signe : negatif = charge — CDC EF-256 */
    uint8_t  etat;
    uint8_t  autonomie_pct;
    uint8_t  remplissage_tampon_pct;
    uint8_t  charge_cpu_pct;
    uint8_t  marge_pile_min_pct;  /* CDC ENF-105 — un pourcentage tient sur 8 bits */
    uint8_t  nb_satellites;       /* descendus ici depuis CHAUD : ils changent */
    uint8_t  type_fix;            /* a l'echelle de la seconde, pas de 40 ms   */
    uint16_t drapeaux_qualite;
} AircFroid;

#define AIRC_FROID_TAILLE  25u    /* octets sur le fil */

/* ⚠️ CDC stack.md §4 : « une trame mal dimensionnee ne compile pas. »
 *  L'audit de phase 0 (defaut D2) chiffre la borne : paquet CHAUD <= 29 o,
 *  sinon EF-302a (>= 25 Hz) n'est plus tenable sous EF-304 (<= 60 %). La borne
 *  est ecrite ici, en dur, pour qu'un champ ajoute a la legere casse le build
 *  au lieu de casser la cadence en vol. */
AIRC_ASSERT_COMPILATION(
    AIRC_ENTETE_TAILLE + AIRC_CHAUD_TAILLE + AIRC_CRC_TAILLE <= 29u,
    paquet_chaud_sous_29_octets);
AIRC_ASSERT_COMPILATION(
    AIRC_ENTETE_TAILLE + AIRC_FROID_TAILLE + AIRC_CRC_TAILLE <= 40u,
    paquet_froid_sous_40_octets);

/* --- Evenement — CDC EF-410 --------------------------------------------- */
typedef enum {
    AIRC_EVT_DEBUT_RUN     = 1,
    AIRC_EVT_FIN_RUN       = 2,
    AIRC_EVT_IMPACT        = 3,
    AIRC_EVT_DECOLLAGE     = 4,
    AIRC_EVT_ATTERRISSAGE  = 5,
    AIRC_EVT_TONNEAU       = 6,
    AIRC_EVT_ECRETAGE      = 7,
    AIRC_EVT_FIX_PERDU     = 8,
    AIRC_EVT_DEFAUT_SYS    = 9,
    AIRC_EVT_MARQUE        = 10,
    AIRC_EVT_CHANGE_ETAT   = 11,
    AIRC_EVT_ENDORMISSEMENT = 12, /* ⚠️ CDC EF-255 : annonce AVANT de dormir */
    AIRC_EVT_ENCOCHE_PUISSANCE = 13 /* CDC EF-612d — SANS attribution de cause */
} AircTypeEvenement;

typedef struct {
    uint32_t t0_us;
    uint8_t  type;
    uint8_t  gravite;             /* 0 info, 1 advisory, 2 caution, 3 warning */
    uint16_t drapeaux_qualite;
    /* Les valeurs qui ont declenche la detection — CDC EF-410 :
       « Toute detection DOIT journaliser les valeurs qui l'ont declenchee,
         afin d'etre rejugee apres coup. » */
    int32_t  valeur_a;
    int32_t  valeur_b;
    int32_t  seuil;
} AircEvenement;

/* --- Trame decodee : union discriminee ---------------------------------- */
typedef struct {
    uint8_t  type;
    uint16_t sequence;
    uint8_t  longueur_charge;
    bool     experimental;        /* type & AIRC_BIT_EXPERIMENTAL */
    union {
        AircEnteteRun    entete;
        AircIncert       incert;
        AircPiedRun      pied;
        AircDiag         diag;
        AircBattement    battement;
        AircBlocInertiel bloc;
        AircGnss         gnss;
        AircEnv          env;
        AircSys          sys;
        AircEvenement    evenement;
        uint8_t          brut[AIRC_CHARGE_MAX];
    } u;
} AircTrame;

/* ===========================================================================
 *  API
 * ========================================================================= */

/* --- Encodage ----------------------------------------------------------- */

/* Encode une trame complete (sync + entete + charge + CRC) dans `sortie`.
 * Retourne le nombre d'octets ecrits, ou un code negatif.
 * N'alloue rien. N'ecrit jamais au-dela de `taille_sortie`. */
int airc_encoder(uint8_t type, uint16_t sequence,
                 const uint8_t *charge, uint8_t longueur_charge,
                 uint8_t *sortie, size_t taille_sortie);

/* Encode une trame typee : serialise la charge selon `trame->type`, puis
 * encapsule. Retourne le nombre d'octets ecrits, ou un code negatif. */
int airc_encoder_trame(const AircTrame *trame, uint8_t *sortie, size_t taille_sortie);

/* --- Charges radio condensees -------------------------------------------- *
 *
 *  Ces quatre fonctions sont DELIBEREMENT hors du dispatch de
 *  `airc_encoder_trame` / `airc_decoder`. Les types 0x20 et 0x21 restent, pour
 *  le decodeur generique, des types a charge libre : un outil qui ne les
 *  connait pas continue de les traverser proprement (CDC EX-01), et le relais
 *  fidele de la station sol n'a pas a re-serialiser ce qu'il ne fait que
 *  transporter. Celui qui VEUT lire le contenu appelle explicitement le
 *  deserialiseur — et il n'existe qu'une seule definition de ce contenu, ici.
 *
 *  Serialiseurs : rendent le nombre d'octets ecrits, ou un code negatif.
 *  Deserialiseurs : rendent AIRC_OK, ou AIRC_LONGUEUR_INVALIDE si la charge
 *  recue est trop courte — jamais une structure a moitie remplie qu'on
 *  prendrait pour une mesure.
 * ------------------------------------------------------------------------- */
int airc_serialiser_chaud(const AircChaud *v, uint8_t *sortie, size_t taille_sortie);
int airc_serialiser_froid(const AircFroid *v, uint8_t *sortie, size_t taille_sortie);
AircResultat airc_deserialiser_chaud(const uint8_t *charge, uint8_t longueur,
                                     AircChaud *sortie);
AircResultat airc_deserialiser_froid(const uint8_t *charge, uint8_t longueur,
                                     AircFroid *sortie);

/* La charge LIEN (0x30) suit exactement la meme regle et pour les memes
 * raisons : `airc_lien_serialiser` / `airc_lien_deserialiser`, declarees dans
 * `trame_lien.h`. Elle est hors du dispatch, le relais la transporte sans la
 * relire, et celui qui veut son contenu appelle explicitement le
 * deserialiseur — qui n'existe, lui aussi, qu'a un seul endroit. */

/* Convertit une vitesse du journal (mm/s, int32) vers la vitesse radio
 * (cm/s, uint16). ⚠️ CDC ENF-306 : si la valeur ne tient pas, elle est bornee
 * ET `*drapeaux` recoit AIRC_Q_HORS_BORNES. Une valeur bornee en silence
 * serait indiscernable d'une mesure. */
uint16_t airc_vitesse_mms_vers_cms(int32_t mms, uint16_t *drapeaux);

/* --- Decodage d'une trame isolee ---------------------------------------- */

/* Tente de decoder UNE trame au debut de `octets`.
 * `consomme` recoit le nombre d'octets consommes (utile meme en erreur).
 *
 * ⚠️ AIRC_TYPE_INCONNU n'est PAS une erreur : la trame est valide et bien
 *    formee, seul son type n'est pas connu de ce decodeur. `consomme` est
 *    renseigne et l'appelant DOIT poursuivre la lecture (CDC EX-01). */
AircResultat airc_decoder(const uint8_t *octets, size_t taille,
                          AircTrame *sortie, size_t *consomme);

/* --- Analyseur en flux -------------------------------------------------- */

/* Rappel invoque pour chaque trame valide. `resultat` vaut AIRC_OK ou
 * AIRC_TYPE_INCONNU (dans ce cas seuls type/sequence/longueur sont remplis). */
typedef void (*AircRappelTrame)(const AircTrame *trame, AircResultat resultat,
                                void *contexte);

typedef struct {
    uint8_t  tampon[AIRC_TRAME_MAX];
    size_t   remplissage;
    /* Diagnostic — la station sol en fait un canal de qualite de lien.
     *
     * ⚠️ CDC ENF-306 : « Aucune substitution silencieuse. » Ces compteurs
     * existent pour qu'AUCUNE trame ne disparaisse sans trace. Toute trame
     * entree dans l'analyseur ressort dans exactement un compteur. */
    uint32_t nb_trames_ok;
    uint32_t nb_crc_faux;
    uint32_t nb_resync;
    uint32_t nb_type_inconnu;
    uint32_t nb_malformees;      /* CRC bon, type connu, charge incoherente */
    uint32_t nb_octets_rejetes;
} AircAnalyseur;

void airc_analyseur_init(AircAnalyseur *a);

/* Consomme `n` octets. Appelle `rappel` pour chaque trame valide extraite.
 * Resynchronise seul apres n'importe quelle corruption.
 *
 * ⚠️ C'est LA cible de fuzzing (CDC ENF-304). Elle DOIT survivre a toute
 *    sequence d'octets : la station sol lit un canal radio bruite, ce n'est
 *    pas une entree « en general correcte », c'est une entree HOSTILE. */
void airc_analyseur_alimenter(AircAnalyseur *a, const uint8_t *octets, size_t n,
                              AircRappelTrame rappel, void *contexte);

/* --- Aides -------------------------------------------------------------- */

static inline bool airc_type_experimental(uint8_t type) {
    return (type & AIRC_BIT_EXPERIMENTAL) != 0u;
}

/* Taille attendue de la charge pour un type connu. 0 si taille variable,
 * -1 si type inconnu. */
int airc_taille_charge_attendue(uint8_t type);

const char *airc_nom_type(uint8_t type);

/* ===========================================================================
 *  CAUSES D'UN EVENEMENT AIRC_EVT_DEFAUT_SYS
 *
 *  ⚠️ CE VOCABULAIRE VIT ICI, ET C'EST LA CORRECTION DU 1er SEPTEMBRE 2026.
 *  Il etait defini dans `firmware/vehicule/src/detections.h`, donc accessible
 *  au SEUL vehicule. La station sol, qui recoit ces evenements et les affiche,
 *  ne pouvait pas les nommer : elle ecrivait « DEFAUT SYS » et rien d'autre,
 *  pour huit causes differentes. Une alarme permanente qu'on ne peut pas
 *  nommer est une alarme qu'on finit par ignorer.
 *
 *  Recopier les masques cote sol aurait cree deux sources de verite pour la
 *  meme chose — le defaut que ce noyau commun existe pour empecher. Ils sont
 *  donc ici, ou le vehicule, la station sol et le PC lisent le meme octet.
 *
 *  Le masque voyage dans `valeur_a` de l'evenement.
 * ========================================================================= */
/* ===========================================================================
 *  TYPE DE FIX GNSS — ET CE QUE CHACUN GARANTIT
 *
 *  ⚠️ CE VOCABULAIRE EXISTE PARCE QUE SON ABSENCE A FAIT EMETTRE DES
 *  COORDONNEES SANS FIX. Le message NAV-PVT d'u-blox porte TOUJOURS des champs
 *  de latitude et de longitude, y compris quand `fixType` vaut 0 : ce sont
 *  alors des residus, pas une position. Le firmware les recopiait telles
 *  quelles et annoncait « fix connu ». Releve du 2 septembre 2026, carte
 *  immobile en interieur :
 *      gnss : fix=0 sat=0  lat=-23492660 lon=151319010 udeg
 *  soit une position en Australie, publiee comme si elle etait mesuree.
 *
 *  Valeurs u-blox (NAV-PVT, champ fixType) :
 *      0 = pas de fix          -> AUCUNE position
 *      1 = navigation a l'estime -> position estimee
 *      2 = fix 2D              -> position, sans altitude fiable
 *      3 = fix 3D              -> position complete
 *      4 = GNSS + estime       -> position
 *      5 = temps seul          -> AUCUNE position, seulement l'heure
 *
 *  ⚠️ LE CAS 5 EST LE PIEGE. « Time only » est un fix au sens du recepteur, et
 *  un test naif `type_fix != 0` l'accepterait. Il ne porte pourtant aucune
 *  position. C'est pour cela que ce predicat est ecrit une fois, ici, et non
 *  redevine a chaque point d'usage.
 * ========================================================================= */
#define AIRC_FIX_AUCUN        0u
#define AIRC_FIX_ESTIME       1u
#define AIRC_FIX_2D           2u
#define AIRC_FIX_3D           3u
#define AIRC_FIX_GNSS_ESTIME  4u
#define AIRC_FIX_TEMPS_SEUL   5u

/* Vrai si ce type de fix porte REELLEMENT une position exploitable. */
static inline bool airc_fix_porte_position(uint8_t type_fix)
{
    return (type_fix == AIRC_FIX_ESTIME)
        || (type_fix == AIRC_FIX_2D)
        || (type_fix == AIRC_FIX_3D)
        || (type_fix == AIRC_FIX_GNSS_ESTIME);
}

#define AIRC_DEF_SD_ABSENTE          0x0001u
#define AIRC_DEF_SD_SATUREE          0x0002u
#define AIRC_DEF_SOUS_TENSION        0x0004u
#define AIRC_DEF_CAPTEUR_MUET        0x0008u
#define AIRC_DEF_TAMPON_SATURE       0x0010u
#define AIRC_DEF_AUTONOMIE_BASSE     0x0020u
#define AIRC_DEF_AUTONOMIE_INCONNUE  0x0040u
#define AIRC_DEF_CHARGE_CPU          0x0080u
#define AIRC_DEF_DEMANDE_MODE_PERDUE 0x0100u
#define AIRC_DEF_BUDGET_RADIO        0x0200u
/* ⚠️ AJOUTE LE 2 SEPTEMBRE 2026, ET IL COMBLE UN TROU QUI A DURE TOUT LE
 * PROJET. Aucune des causes ci-dessus ne peut dire « on acquiert MOINS VITE
 * que le capteur ne produit ». DEBORDEMENTS_FIFO compte ce qui a deborde du
 * tampon materiel ; les dt aberrants comptent les ruptures d'horodatage ;
 * TAMPON_SATURE compte l'anneau qui deborde. Aucun ne voit l'echantillon qui
 * n'est JAMAIS ENTRE dans le FIFO parce que celui-ci etait gele pendant qu'on
 * le lisait. Mesure du 2 septembre : 15 % des echantillons disparaissaient
 * ainsi, tous les voyants au vert. Un systeme qui perd une mesure sur sept
 * sans le dire est plus dangereux qu'un systeme en panne. */
#define AIRC_DEF_CADENCE_DEGRADEE    0x0400u

/* Nom court d'une cause, taille pour un afficheur : 10 caracteres au maximum,
 * ce qui est la largeur de la case GRANDE de l'ecran de la station sol
 * (`presentation.cpp`, « ! » + nom). Rend "?" pour une cause inconnue —
 * jamais une chaine vide, qui se lirait comme « pas de cause ». */
const char *airc_nom_cause_defaut(int32_t masque);

#ifdef __cplusplus
}
#endif


#endif /* AIRC_TRAMES_H */
