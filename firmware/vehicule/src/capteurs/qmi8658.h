/* ===========================================================================
 *  AI_RC — pilote QMI8658, centrale inertielle 6 axes, SPI
 *
 *  CDC rev. G : EF-101, EF-101b, EF-101c, EF-102, EF-103, EF-103b, EF-108,
 *               ENF-301, ENF-303, ENF-306, ENF-101, ENF-106, EX-11.
 *
 *  C'EST LE CAPTEUR CRITIQUE DU PROJET. Tout le reste se recale dessus.
 *
 *  ---------------------------------------------------------------------------
 *  1. LECTURE PAR LE FIFO MATERIEL — CE N'EST PAS UNE OPTIMISATION
 *  ---------------------------------------------------------------------------
 *
 *  EF-103 exige que l'ecart entre deux echantillons reste dans +/-5 % de la
 *  periode nominale pour 99,9 % des echantillons. A 4 kHz cela fait
 *  250 us +/- 12,5 us.
 *
 *  Une boucle logicielle, meme sur un coeur dedie, ne tient PAS 12,5 us : une
 *  interruption, un acces flash, un refresh PSRAM suffisent a la depasser. La
 *  cadence n'est donc pas tenue par l'ordonnanceur mais par le SEQUENCEUR DU
 *  CAPTEUR : le QMI8658 echantillonne sur son horloge interne et empile dans
 *  son FIFO. On vient vider ce FIFO par blocs, quand ca nous arrange.
 *
 *  Consequence a comprendre : L'AXE DES TEMPS N'EST PLUS CELUI DU LOGICIEL.
 *  A l'interieur d'un bloc, l'espacement des echantillons vaut exactement
 *  1/ODR_capteur — regulier, mais pas exact (voir §4).
 *
 *  ---------------------------------------------------------------------------
 *  2. ⚠️ EF-101 — LE FILTRE ANTI-REPLIEMENT NE PEUT PAS SATISFAIRE L'EXIGENCE
 *  ---------------------------------------------------------------------------
 *
 *  EF-101 demande une bande passante qui laisse passer 1,7 kHz (l'ordre
 *  electrique au pic de vitesse) tout en attenuant le decoupage ESC a 8-16 kHz.
 *
 *  Le filtre passe-bas interne du QMI8658 (registre CTRL5) est specifie en
 *  POURCENTAGE DE L'ODR, pas en hertz absolus :
 *
 *      mode 0 : 2,66 %   mode 1 : 3,63 %   mode 2 : 5,39 %   mode 3 : 13,37 %
 *
 *  Il en decoule, mode le plus large (13,37 %) :
 *
 *      ODR 4 kHz  ->  535 Hz     (4000 x 13370 / 100000)
 *      ODR 8 kHz  -> 1069 Hz     (8000 x 13370 / 100000)
 *
 *  ⚠️ AUCUN des deux ne laisse passer 1,7 kHz. Le repli EF-101b (« passer a
 *     8 kHz ») NE SUFFIT PAS : a 8 kHz le filtre coupe encore a 1069 Hz, sous
 *     l'ordre electrique (1125 a 1688 Hz selon le rapport final).
 *
 *  Il ne reste donc que deux configurations, et AUCUNE ne satisfait EF-101 au
 *  sens litteral. Le choix appartient a l'integrateur, pas a ce pilote :
 *
 *   A. FILTRE ACTIF, mode 3, ODR 8 kHz — bande 1069 Hz.
 *      L'anti-repliement est reel, le decoupage ESC est attenue.
 *      L'ordre electrique est ATTENUE, voire perdu. Les fonctions d'analyse
 *      d'ordre electrique doivent alors se declarer indisponibles (EF-100b),
 *      pas produire un chiffre.
 *
 *   B. FILTRE DESACTIVE, ODR 8 kHz — bande limitee par la seule reponse
 *      mecanique du MEMS (resonance vers 5-10 kHz).
 *      L'ordre electrique passe. MAIS il n'y a plus d'anti-repliement : un
 *      decoupage ESC a 10 kHz se replie a |10000 - 8000| = 2000 Hz, soit juste
 *      a cote de l'ordre electrique — indiscernable de lui.
 *      Cette configuration produit une raie qui a l'air juste et qui peut etre
 *      un repliement. C'est exactement le defaut que le CDC interdit.
 *
 *  CE QUE FAIT CE PILOTE : il calcule la bande passante reelle a partir de la
 *  configuration demandee, la JOURNALISE, et pose `ef101_satisfaite = false`
 *  quand elle ne couvre pas la bande exigee. Il n'echoue pas pour autant :
 *  ENF-306 demande un mode degrade EXPLICITE et ANNONCE, pas un refus muet.
 *  C'est a la couche d'armement de decider quoi faire de ce verdict.
 *
 *  Il ne choisit pas a la place de l'integrateur, et il ne pretend jamais que
 *  la bande est suffisante quand elle ne l'est pas.
 *
 *  ---------------------------------------------------------------------------
 *  3. ⚠️ CONVENTION D'AXES — UNE ERREUR DE SIGNE ICI NE FAIT PAS PLANTER
 *  ---------------------------------------------------------------------------
 *
 *  Elle produit une attitude PLAUSIBLE et FAUSSE. C'est la classe de defaut la
 *  plus couteuse du projet.
 *
 *  Fiche QMI8658, comme la quasi-totalite des MEMS : a plat, boitier vers le
 *  haut, l'axe Z lit +1 g. C'est la convention Z-HAUT.
 *  Repere corps du projet (airc_estimateur.h) : x avant, y droite, z VERS LE
 *  BAS. Au repos a plat, la force specifique DOIT valoir (0, 0, -g).
 *
 *  La conversion canonique est donc une rotation de 180 degres autour de X :
 *
 *      corps_x = + capteur_x        (avant reste avant)
 *      corps_y = - capteur_y        (le Y capteur pointe a GAUCHE si X est
 *                                    devant et Z en haut : repere direct)
 *      corps_z = - capteur_z        (+1 g mesure devient -1 g en Z-BAS)
 *
 *  Verification immediate : capteur au repos (0, 0, +1 g) -> corps (0, 0, -1 g).
 *
 *  Cette conversion N'EST PAS appliquee aux donnees journalisees : le log porte
 *  les unites BRUTES du capteur (EF-108) et l'orientation est journalisee a
 *  cote. `qmi8658_vers_corps()` est une fonction PURE, offerte aux consommateurs
 *  embarques (estimateur, detecteurs), et `qmi8658_verifier_orientation()` la
 *  rend VERIFIABLE au stand, vehicule immobile, sur la gravite reelle.
 *
 *  Le montage reel de la carte dans la voiture n'est pas connu de ce fichier :
 *  l'orientation est une CONFIGURATION (EX-11), pas une constante.
 *
 *  ---------------------------------------------------------------------------
 *  4. EF-103b — DEUX HORLOGES, PAS UNE
 *  ---------------------------------------------------------------------------
 *
 *  Le FIFO donne une cadence REGULIERE, pas EXACTE. L'oscillateur du capteur et
 *  la base de temps du systeme (disciplinee par la PPS du GNSS, EF-106) derivent
 *  l'une par rapport a l'autre de quelques centaines de ppm. Sur un run de 10 s
 *  c'est negligeable ; sur une session de 30 minutes, 200 ppm font 360 ms.
 *
 *  Ce pilote mesure donc la cadence de l'horloge du capteur CONTRE la PPS :
 *  `qmi8658_pps()` echantillonne le compteur d'horodatage du capteur a l'instant
 *  d'une PPS, et la derive se lit dans le diagnostic.
 *
 *  ⚠️ La periode d'un tick du compteur du capteur N'EST PAS CODEE EN DUR ici.
 *     Elle est soit fournie par la configuration (si la fiche la donne pour la
 *     variante montee), soit MESUREE contre la PPS. Tant qu'aucune mesure n'est
 *     disponible, la derive est declaree INDISPONIBLE — jamais estimee a zero.
 *     Zero serait un chiffre plausible et faux.
 *
 *  ---------------------------------------------------------------------------
 *  5. ECRETAGE — SIGNALE, JAMAIS BORNE (ENF-301, ENF-303)
 *  ---------------------------------------------------------------------------
 *
 *  A +/-16 g le capteur ecrete en speedrun, c'est acquis (materiel.md §423).
 *  L'echantillon ecrete est CONSERVE tel quel et le bloc porte AIRC_Q_ECRETE.
 *  Aucun controle de vitesse de variation n'est applique : ENF-303, un impact
 *  reel passe de 1 g a 16 g en un echantillon.
 *
 *  ---------------------------------------------------------------------------
 *  6. DISCIPLINE
 *  ---------------------------------------------------------------------------
 *    C++17 restreint : ni exception, ni RTTI, ni allocation, ni conteneur STL.
 *    Aucun flottant : la bande passante, les seuils et la derive sont calcules
 *    en entiers. Le temps est en uint64_t microsecondes (ENF-106).
 *    Ce pilote ne lit JAMAIS l'horloge : l'appelant fournit `maintenant_us`,
 *    qui est la base de temps disciplinee par la PPS. Deux horloges dans le
 *    firmware seraient deux verites.
 *    Aucune protection de concurrence : ce pilote n'est pas reentrant et doit
 *    etre appele depuis une seule tache (le coeur 1). Un verrou ici creerait
 *    une inversion de priorite sur le chemin a echeance dure.
 *  ========================================================================= */

#ifndef AIRC_CAPTEUR_QMI8658_H
#define AIRC_CAPTEUR_QMI8658_H

#include <stdint.h>
#include <stdbool.h>

#include <SPI.h>

/* Le noyau partage. Chemin relatif assume : ce fichier vit dans
 * vehicule/src/capteurs/, le noyau dans firmware/commun/. Un chemin relatif
 * plutot qu'un -I : il ne peut pas etre casse par un reglage de build. */
#include "../../../commun/airc_trames.h"
#include "../../../commun/airc_plausibilite.h"

/* ---------------------------------------------------------------------------
 *  Dimensions fixes — toute la memoire du pilote tient ici (ENF-101)
 * ------------------------------------------------------------------------- */

/* Profondeur maximale du FIFO du QMI8658, en echantillons (registre FIFO_CTRL :
 * 16, 32, 64 ou 128). On dimensionne pour le pire cas. */
#define QMI8658_FIFO_ECH_MAX        128u

/* Octets par echantillon FIFO : 6 par capteur actif (x, y, z sur 16 bits).
 * Accelerometre + gyroscope = 12. */
#define QMI8658_OCTETS_PAR_ECH_6DOF  12u

/* Taille du tampon de transfert SPI. */
#define QMI8658_TAMPON_MAX  (QMI8658_FIFO_ECH_MAX * QMI8658_OCTETS_PAR_ECH_6DOF)

/* Le bloc rendu par une lecture ne peut pas depasser le FIFO. */
#define QMI8658_BLOC_ECH_MAX  QMI8658_FIFO_ECH_MAX

/* ---------------------------------------------------------------------------
 *  Codes d'echec — jamais un simple `false` sans motif
 * ------------------------------------------------------------------------- */
typedef enum {
    QMI8658_OK = 0,
    QMI8658_E_CONFIG_INVALIDE,   /* parametre absurde ou broche non fournie   */
    QMI8658_E_BUS_MUET,          /* MISO colle a 0x00 ou 0xFF                 */
    QMI8658_E_IDENTITE,          /* WHO_AM_I inattendu                        */
    QMI8658_E_RELECTURE,         /* un registre ne relit pas ce qu'on a ecrit */
    QMI8658_E_FIFO_INCOHERENT,   /* l'autotest FIFO ne rend pas le compte     */
    QMI8658_E_PAS_INITIALISE,

    /* ⚠️ AJOUTE PAR LE LOT A02, SUR MESURE ET NON SUR HYPOTHESE.
       Releve du 6 aout 2026 : douze lectures d'identite, {registre 0x00,
       registre 0x01} x {MODE0, MODE3} x {10 MHz, 1 MHz} x {vierge, apres deux
       resets}, TOUTES a 0x3E — le registre 0x00 comme le registre 0x01.

       Le registre 0x00 porte WHO_AM_I (0x05) et le registre 0x01 porte
       REVISION_ID (0x7C ou 0x79) : ces deux valeurs sont DIFFERENTES sur toutes
       les variantes du QMI8658. Les voir egales ne dit pas « la puce a repondu
       autre chose », cela dit QUE L'ADRESSE EMISE N'A PAS ETE PRISE EN COMPTE.

       ⚠️ POURQUOI CE N'EST PAS UN LIBELLE DE PLUS. Sans ce code, ce cas rend
       QMI8658_E_IDENTITE, c'est-a-dire « le composant a repondu 0x3E » alors
       que RIEN n'a repondu : une valeur fausse presentee comme juste, dans le
       pilote de la source la plus critique du projet. Elle envoie chercher une
       erreur de reference (mauvaise puce, mauvaise constante) la ou il y a une
       absence de reponse (alimentation, selection, cablage) — et c'est
       exactement ce qui s'est produit pendant deux jours.
       `autotest.cpp` rend deja AUTOTEST_E_ABSENT dans ce cas ; les deux modules
       nomment desormais la meme mesure de la meme facon.
       Ce code est BLOQUANT comme les autres : il ne relache rien. */
    QMI8658_E_AUCUN_REGISTRE,

    /* ⚠️ Le reset logiciel n'a pas ete CONFIRME. Fiche QMI8658A Rev D §7.4 :
       « The register 0x4D will equals to 0x80 if there is a successful reset »
       et « It takes maximum 15ms ». Le pilote attendait 15 ms — le MAXIMUM de
       la fiche, sans une once de marge — et n'a JAMAIS relu 0x4D. Un reset
       inacheve rendait donc l'ecriture de configuration suivante muette, et
       l'echec sortait sous le nom d'un autre defaut (RELECTURE). */
    QMI8658_E_RESET
} Qmi8658Echec;

const char *qmi8658_texte_echec(Qmi8658Echec code);

/* ---------------------------------------------------------------------------
 *  Orientation du capteur dans le vehicule — CONFIGURATION (EX-11)
 *
 *  Pour chaque axe du repere CORPS (0 = x avant, 1 = y droite, 2 = z bas) :
 *    `axe_capteur[i]` : quel axe du capteur (0, 1 ou 2) l'alimente
 *    `signe[i]`       : +1 ou -1
 *
 *  Le defaut `qmi8658_orientation_defaut()` suppose le capteur monte a plat,
 *  X capteur vers l'avant, boitier vers le haut : c'est la conversion Z-HAUT
 *  vers Z-BAS decrite en tete de fichier. Tout autre montage DOIT etre declare.
 * ------------------------------------------------------------------------- */
typedef struct {
    int8_t axe_capteur[3];
    int8_t signe[3];
} OrientationCapteur;

void qmi8658_orientation_defaut(OrientationCapteur *o);

/* Vrai si l'orientation est une permutation signee valide (chaque axe capteur
 * utilise exactement une fois, signes a +1 ou -1). Une orientation qui utilise
 * deux fois le meme axe perdrait une dimension en silence. */
bool qmi8658_orientation_valide(const OrientationCapteur *o);

/* ---------------------------------------------------------------------------
 *  Configuration
 * ------------------------------------------------------------------------- */
typedef struct {
    /* --- bus. Aucune broche par defaut : les broches de la T-Beam Supreme ne
       sont pas devinables par logiciel, et une broche fausse ecrite ici serait
       une valeur plausible et fausse. L'appelant les fournit depuis la carte. */
    SPIClass *spi;                    /* bus DEJA demarre par l'appelant       */
    int8_t    broche_cs;              /* < 0 = non fournie -> init refuse      */
    uint32_t  frequence_spi_hz;       /* 10 MHz typique, 15 MHz maximum fiche  */

    /* --- cadences DEMANDEES. Les cadences REELLES sont dans le diagnostic et
       partent dans l'en-tete de run (EF-101c, EX-08). */
    uint16_t odr_accel_hz;
    uint16_t odr_gyro_hz;

    /* --- pleines echelles */
    uint8_t  pleine_echelle_accel_g;    /* 2, 4, 8 ou 16                       */
    uint16_t pleine_echelle_gyro_dps;   /* 16, 32, 64, 128, 256, 512, 1024,
                                           2048                                */

    /* --- filtre anti-repliement. Voir le §2 en tete de fichier AVANT de
       toucher a ces quatre champs. */
    bool     lpf_accel_actif;
    uint8_t  lpf_accel_mode;            /* 0 a 3, cf. table des pourcentages   */
    bool     lpf_gyro_actif;
    uint8_t  lpf_gyro_mode;

    /* Bande passante EXIGEE, en hertz. Sert uniquement a rendre le verdict
       EF-101 : le pilote compare la bande obtenue a celle-ci et journalise.
       1700 Hz = ordre electrique au pic de vitesse (materiel.md §2.3). */
    uint16_t bande_passante_exigee_hz;

    /* --- FIFO */
    uint16_t fifo_taille_ech;           /* 16, 32, 64 ou 128                   */
    uint16_t fifo_seuil_ech;            /* watermark : en dessous, on ne lit
                                           pas. 0 = lire des qu'il y a de quoi */
    bool     autotest_fifo;             /* voir §autotest ci-dessous           */

    /* --- horloge du capteur, EF-103b.
       0 = periode de tick inconnue : elle sera MESUREE contre la PPS. C'est le
       defaut, et c'est le choix sur : la fiche ne garantit pas la meme base de
       temps sur toutes les variantes. */
    uint32_t ticks_par_seconde_nominal;

    /* --- montage */
    OrientationCapteur orientation;

    /* --- identite attendue. Configurable : une revision de puce peut changer
       la valeur sans changer le protocole (EX-11). */
    uint8_t  identite_attendue;         /* WHO_AM_I, 0x05 sur QMI8658          */

    /* --- detection de valeur figee. Un capteur vivant bruite TOUJOURS. */
    uint16_t fige_seuil_blocs;
} Qmi8658Config;

/* Configuration par defaut : celle du CDC, materiel du 4 aout 2026.
 * Les broches restent a -1 et `spi` a NULL : ils DOIVENT etre renseignes. */
void qmi8658_config_defaut(Qmi8658Config *c);

/* ---------------------------------------------------------------------------
 *  Diagnostic — tout ce qui doit etre journalise et affiche
 *
 *  CDC EF-101c / EX-08 : le PC decouvre les cadences REELLES depuis l'en-tete,
 *  il ne les suppose pas. Ces champs en sont la source.
 * ------------------------------------------------------------------------- */
typedef struct {
    /* --- identite relue */
    /* Dernier compte brut du FIFO, EN MOTS, tel que le registre le rend.
       Publie parce que sa confusion avec un compte d'echantillons a coute la
       production entiere de la centrale : la grandeur brute doit rester
       visible a cote de la grandeur convertie. */
    uint16_t dernier_dispo_mots;
    uint8_t  dernier_statut_fifo;   /* FIFO_STATUS brut (0x16)              */
    uint32_t nb_appels_fifo;        /* combien de fois on a interroge        */
    uint8_t  who_am_i;
    /* Reset : ce que 0x4D a rendu, et en combien de lectures. `reset_essais`
       est la grandeur qui dit si 15 ms etaient tenables ou non — elle ne
       pouvait pas exister tant que l'attente etait aveugle. */
    uint8_t  reset_resultat;
    uint8_t  reset_essais;
    uint8_t  who_am_i_apres_reset;
    uint8_t  revision;

    /* --- ce qui a REELLEMENT ete programme */
    /* Cadences REELLES en milli-hertz — la valeur exacte de la fiche, sans
       arrondi. Les champs `_hz` voisins en sont l'arrondi au plus proche, et
       ils existent parce que la chaine aval porte des uint16_t en hertz. */
    uint32_t odr_accel_reel_mhz;
    uint32_t odr_gyro_reel_mhz;
    uint16_t odr_accel_reel_hz;
    uint16_t odr_gyro_reel_hz;
    uint8_t  pleine_echelle_accel_g;
    uint16_t pleine_echelle_gyro_dps;

    /* --- verdict EF-101, calcule, jamais suppose */
    uint16_t bande_passante_accel_hz;   /* 0 = filtre DESACTIVE                */
    uint16_t bande_passante_gyro_hz;
    bool     lpf_accel_actif;
    bool     ef101_satisfaite;          /* bande >= bande exigee ET filtre actif */
    bool     ef101_sans_anti_repliement;/* filtre desactive : repliement possible */

    /* --- substitutions ANNONCEES (ENF-306) */
    bool     odr_gyro_aligne_sur_accel; /* le FIFO impose une cadence unique   */
    uint16_t odr_gyro_demande_hz;       /* ce qui avait ete demande            */

    /* --- seuils d'ecretage effectivement appliques, en unites BRUTES */
    int32_t  seuil_ecretage_accel_lsb;
    int32_t  seuil_ecretage_gyro_lsb;
    int32_t  lsb_par_g;                 /* pour la verification d'orientation  */

    /* --- comptage. Tout ce qui est perdu est COMPTE (ENF-306). */
    uint32_t nb_blocs_lus;
    uint32_t nb_echantillons_lus;
    uint32_t nb_debordements_fifo;
    uint32_t nb_echantillons_perdus_estimes;
    uint32_t nb_lectures_incoherentes;
    uint32_t nb_blocs_ecretes_accel;
    uint32_t nb_blocs_ecretes_gyro;
    uint32_t nb_defauts_temporels;

    /* --- horloge capteur contre PPS, EF-103b */
    bool     derive_valide;             /* false tant qu'aucune mesure         */
    bool     reference_mesuree;         /* true : la reference vient de la PPS,
                                           false : elle vient de la config     */
    uint32_t ticks_par_seconde_milli;   /* cadence mesuree x 1000              */
    uint32_t ticks_par_seconde_ref_milli;
    int32_t  derive_ppm;                /* (mesure - reference) / reference    */
    uint32_t nb_pps;
    uint32_t nb_pps_rejetees;

    /* --- autotest FIFO : les deux chiffres qui rendent un echec actionnable.
       Si l'init echoue en QMI8658_E_FIFO_INCOHERENT, leur rapport dit
       directement quelle interpretation du compteur FIFO est la bonne. */
    uint16_t autotest_ech_attendus;
    uint16_t autotest_ech_lus;
} Qmi8658Diag;

/* ---------------------------------------------------------------------------
 *  Bloc d'echantillons rendu par une lecture FIFO
 *
 *  Les valeurs sont BRUTES, telles que le capteur les a produites (EF-108).
 *  Aucune conversion d'axe, aucun offset, aucun filtrage.
 *
 *  ANCRAGE TEMPOREL : `t_local_us` et `ticks_capteur` sont lus au MEME instant,
 *  juste apres la lecture du FIFO. Ils datent le DERNIER echantillon du bloc a
 *  la duree de transfert pres. Les echantillons precedents sont espaces de
 *  1/odr_reel sur l'horloge DU CAPTEUR — c'est la que la derive EF-103b entre
 *  en jeu, et c'est le PC qui la corrige.
 * ------------------------------------------------------------------------- */
typedef struct {
    uint16_t nb;
    int16_t  ax[QMI8658_BLOC_ECH_MAX];
    int16_t  ay[QMI8658_BLOC_ECH_MAX];
    int16_t  az[QMI8658_BLOC_ECH_MAX];
    int16_t  gx[QMI8658_BLOC_ECH_MAX];
    int16_t  gy[QMI8658_BLOC_ECH_MAX];
    int16_t  gz[QMI8658_BLOC_ECH_MAX];

    uint64_t t_local_us;        /* base de temps disciplinee, a la lecture     */
    uint64_t ticks_capteur;     /* compteur du capteur, cumule sur 64 bits     */
    bool     ticks_valides;

    uint16_t drapeaux_accel;    /* AIRC_Q_* — agreges sur le bloc              */
    uint16_t drapeaux_gyro;
} Qmi8658Bloc;

/* ---------------------------------------------------------------------------
 *  Etat du pilote — alloue par l'appelant, jamais par le pilote (ENF-101)
 * ------------------------------------------------------------------------- */
typedef struct {
    Qmi8658Config cfg;
    bool          initialise;
    Qmi8658Echec  echec;
    uint8_t       registre_fautif;   /* renseigne sur QMI8658_E_RELECTURE      */
    /* ⚠️ CE QUI MANQUAIT POUR DIAGNOSTIQUER. « relecture registre fausse » sans
       les deux octets ne dit pas si l'ecriture a ete IGNOREE (on relit le
       defaut du registre), si PERSONNE ne repond (0x00) ou si l'adressage est
       faux (autre chose). Trois causes opposees sous un seul message. */
    uint8_t       valeur_ecrite;
    uint8_t       valeur_relue;

    /* codes registres effectivement ecrits, journalisables tels quels */
    uint8_t       ctrl2_ecrit;
    uint8_t       ctrl3_ecrit;
    uint8_t       ctrl5_ecrit;
    uint8_t       fifo_ctrl_ecrit;

    uint16_t      octets_par_ech;

    /* horodatage capteur, compteur 24 bits recolle sur 64 */
    uint32_t      ticks_precedents;
    uint64_t      ticks_cumules;
    bool          ticks_amorces;

    /* cadence vue depuis la base de temps locale */
    uint64_t      t_local_precedent_us;
    uint64_t      t_local_origine_us;   /* premiere lecture reussie            */
    bool          bloc_precedent;

    /* derive EF-103b */
    bool          pps_amorcee;
    uint64_t      pps_ticks_ref;
    uint64_t      pps_us_ref;

    /* detecteurs de valeur figee : ax, ay, az, gx, gy, gz */
    AircDetecteurFige fige[6];

    Qmi8658Diag   diag;

    uint8_t       tampon[QMI8658_TAMPON_MAX];
} Qmi8658;

/* ===========================================================================
 *  API
 * ========================================================================= */

/* Initialise le capteur.
 *
 * Deroulement :
 *   1. verification de la configuration (broches, plages, modes) ;
 *   2. reset logiciel, puis lecture de WHO_AM_I et de la revision ;
 *   3. ecriture de CTRL1, CTRL2, CTRL3, CTRL5, CTRL7, CTRL8 et du FIFO ;
 *   4. RELECTURE de chacun de ces registres — un registre qui ne relit pas ce
 *      qu'on y a ecrit fait ECHOUER l'init. C'est ce qui rend une erreur de
 *      cartographie de registres visible au premier flash plutot que trois
 *      semaines plus tard sur une courbe qui n'a pas de sens ;
 *   5. si `autotest_fifo`, verification que le compteur du FIFO progresse au
 *      rythme attendu (voir ci-dessous).
 *
 * ⚠️ L'AUTOTEST FIFO verifie l'HYPOTHESE LA PLUS FRAGILE de ce pilote :
 *    l'interpretation du compteur FIFO_SMPL_CNT (nombre d'ENSEMBLES
 *    d'echantillons, capteurs actifs confondus). Le FIFO est vide, on attend
 *    une duree connue, on relit le compteur et on le compare a ce que l'ODR
 *    predit, a +/-25 %. Un ecart fait echouer l'init avec
 *    QMI8658_E_FIFO_INCOHERENT. Sans cet autotest, une interpretation fausse
 *    produirait des echantillons decales d'un demi-mot : des chiffres, et du
 *    bruit presente comme de la mesure.
 *
 * Bloque quelques dizaines de millisecondes (reset + autotest). C'est une
 * fonction d'initialisation : ce droit lui appartient, contrairement au chemin
 * d'acquisition.
 *
 * Rend true si le capteur est utilisable. En cas d'echec, `e->echec` porte le
 * motif et le diagnostic reste exploitable pour l'affichage.
 *
 * ⚠️ Un succes ne veut PAS dire « EF-101 satisfaite » : consulter
 *    `qmi8658_diag()->ef101_satisfaite`. Les deux verdicts sont independants. */
bool qmi8658_init(Qmi8658 *e, const Qmi8658Config *cfg);

/* Lecture NON BLOQUANTE du FIFO.
 *
 * Rend le nombre d'echantillons places dans `bloc`, 0 s'il n'y a rien a lire
 * (FIFO sous le seuil) ou si le pilote n'est pas initialise. N'attend jamais,
 * ne dort jamais, ne boucle jamais sur un drapeau du capteur.
 *
 * `maintenant_us` : base de temps disciplinee par la PPS (EF-106). Le pilote ne
 * lit pas l'horloge lui-meme, pour qu'il n'existe qu'UNE base de temps.
 *
 * Cout borne, et c'est ce qui compte sur le coeur 1 : une lecture de n
 * echantillons transfere 12 x n octets. A 10 MHz, 64 echantillons = 768 octets
 * = 614 us de transfert, toutes les 16 ms a 4 kHz, soit ~3,8 % d'un coeur.
 *
 * DRAPEAUX POSES SUR LE BLOC (aucune valeur n'est modifiee) :
 *   AIRC_Q_ECRETE          un echantillon au moins atteint la pleine echelle
 *   AIRC_Q_FIGE            valeurs rigoureusement identiques : bus ou capteur mort
 *   AIRC_Q_DEFAUT_TEMPOREL debordement du FIFO, ou cadence moyenne hors +/-5 %
 *   AIRC_Q_SOURCE_ABSENTE  lecture incoherente : rien n'est publie */
uint16_t qmi8658_lire_fifo(Qmi8658 *e, Qmi8658Bloc *bloc, uint64_t maintenant_us);

/* Temperature du die, en centiemes de degre Celsius.
 * Sert a compenser la derive de biais du gyroscope (signaux.md §1) — la
 * compensation elle-meme se fait en aval, ce pilote ne modifie rien.
 * Rend false si le pilote n'est pas initialise. */
bool qmi8658_lire_temperature(Qmi8658 *e, int16_t *temperature_cdeg);

/* ---------------------------------------------------------------------------
 *  Conversion de repere — fonction PURE, hors du chemin de journalisation
 * ------------------------------------------------------------------------- */

/* Applique l'orientation : capteur (Z-HAUT) -> corps (x avant, y droite, z bas).
 *
 * Sortie en int32_t et non int16_t A DESSEIN : la negation de INT16_MIN n'est
 * pas representable sur 16 bits. Saturer serait borner une valeur (ENF-301) et
 * perdre precisement l'echantillon d'impact. Sur 32 bits, la conversion est
 * exacte pour toute entree. */
void qmi8658_vers_corps(const OrientationCapteur *o,
                        const int16_t brut[3], int32_t corps[3]);

/* Verifie l'orientation sur la GRAVITE REELLE, vehicule immobile et a plat.
 *
 * C'est le controle qui rend le §3 verifiable au lieu de croyable. Il verifie
 * trois choses, et les trois sont necessaires :
 *   1. la norme mesuree vaut ~1 g   -> le capteur est bien au repos ;
 *   2. corps_z vaut ~ -1 g          -> le signe Z-HAUT/Z-BAS est bon ;
 *   3. corps_x et corps_y sont ~0   -> la voiture est bien a plat.
 *
 * `tolerance_pmille` : ecart tolere, en pour mille de 1 g. 100 = 10 %.
 * `motif` (optionnel) recoit 0 si tout va bien, 1 norme fausse, 2 signe Z
 * faux, 3 vehicule pas a plat.
 *
 * ⚠️ Un echec au motif 2 signifie que le log est en train d'etre produit avec
 *    une convention d'axes fausse. Aucune analyse d'attitude n'est valable dans
 *    cet etat. */
bool qmi8658_verifier_orientation(const Qmi8658 *e, const int16_t accel_brut[3],
                                  uint16_t tolerance_pmille, uint8_t *motif);

/* ---------------------------------------------------------------------------
 *  EF-103b — derive de l'horloge du capteur contre la PPS du GNSS
 * ------------------------------------------------------------------------- */

/* A appeler a chaque front PPS, avec l'horodatage de ce front dans la base de
 * temps disciplinee. Le pilote echantillonne alors le compteur du capteur
 * (transfert SPI de 3 octets, ~3 us) et met la derive a jour.
 *
 * Rend true si la mesure a ete prise en compte. Un intervalle aberrant
 * (< 0,5 s ou > 60 s : PPS manquee, redemarrage, fix perdu) est REJETE et
 * compte dans `nb_pps_rejetees` — jamais moyenne avec les bonnes.
 *
 * ⚠️ Doit etre appelee depuis la MEME tache que qmi8658_lire_fifo() : le pilote
 *    ne prend aucun verrou (voir §6 en tete de fichier). */
bool qmi8658_pps(Qmi8658 *e, uint64_t horodatage_pps_us);

/* Derive courante. Rend false tant qu'aucune mesure valable n'existe — et dans
 * ce cas les sorties ne sont PAS renseignees. Une derive de 0 ppm annoncee
 * faute de mesure serait un chiffre plausible et faux. */
bool qmi8658_derive(const Qmi8658 *e, int32_t *derive_ppm,
                    uint32_t *ticks_par_seconde_milli);

/* ---------------------------------------------------------------------------
 *  Diagnostic
 * ------------------------------------------------------------------------- */
const Qmi8658Diag *qmi8658_diag(const Qmi8658 *e);

/* Bande passante du filtre passe-bas, en hertz, pour un ODR et un mode donnes.
 * Exposee separement pour pouvoir etre testee sans capteur, et pour permettre a
 * l'outillage de stand d'afficher le compromis EF-101 avant de flasher.
 * Rend 0 si le mode est hors [0, 3]. */
uint16_t qmi8658_bande_passante_hz(uint16_t odr_hz, uint8_t mode_lpf);

#endif /* AIRC_CAPTEUR_QMI8658_H */
