/* ===========================================================================
 *  AI_RC — pilote AXP2101, gestion d'alimentation
 *  I2C, bus Wire1, adresse 0x34, cadence 1 Hz (CDC EF-109)
 *
 *  CDC rev. G : EF-109, EF-256, EF-257, ENF-306, ENF-308, EX-11.
 *
 *  ⚠️ BUS Wire1, PAS Wire. Sur la T-Beam Supreme, l'alimentation et le RTC sont
 *     sur un second bus I2C, separe de celui des capteurs. C'est une bonne
 *     nouvelle pour EF-103 : le trafic de ce pilote ne perturbe pas
 *     l'acquisition (materiel-verifie.md §2).
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ EF-256 N'EST PAS SATISFAITE PAR CE MATERIEL — LIRE AVANT D'UTILISER
 *  ---------------------------------------------------------------------------
 *
 *  EF-256 demande de journaliser « tension ET courant » pour en deduire une
 *  autonomie restante.
 *
 *  Le convertisseur analogique-numerique de l'AXP2101 expose les voies
 *  suivantes, et elles seules : tension batterie, sonde de temperature externe,
 *  tension VBUS, tension systeme, temperature du composant.
 *  IL N'Y A PAS DE VOIE DE COURANT BATTERIE. C'est une difference avec
 *  l'AXP192, qui, lui, mesure les courants de charge et de decharge — d'ou une
 *  confusion facile quand on transpose du code d'une carte a l'autre.
 *
 *  CE QUE FAIT CE PILOTE, ET CE QU'IL REFUSE DE FAIRE :
 *
 *    - il publie la TENSION, mesuree, a >= 1 Hz : EF-109 est satisfaite ;
 *    - il publie l'etat de charge, la presence de VBUS et la presence de la
 *      batterie : des FAITS, lisibles dans des registres d'etat ;
 *    - il publie la jauge de la puce comme une ESTIMATION DU FABRICANT, jamais
 *      comme une mesure — elle est deduite de la tension, pas comptee ;
 *    - il NE PUBLIE AUCUN COURANT. `courant_disponible` vaut false et le
 *      courant reste a zero, accompagne de AIRC_Q_SOURCE_ABSENTE.
 *
 *  Inventer un courant a partir de la tension et d'une resistance interne
 *  supposee donnerait des milliamperes parfaitement plausibles et faux, donc
 *  une autonomie fausse, donc une decision de course prise sur du faux. C'est
 *  precisement le defaut que le CDC classe comme le pire possible.
 *
 *  CONSEQUENCE EN AVAL, ET ELLE EST VOULUE : passe a etats_maj_energie() avec
 *  un courant nul, l'estimation d'energie se declare INVALIDE au lieu de
 *  publier une autonomie. Le systeme dit « je ne sais pas » plutot que de
 *  deviner (ENF-306).
 *
 *  POUR SATISFAIRE REELLEMENT EF-256, il faut une mesure de courant, et il n'y
 *  en a que deux sources honnetes :
 *    a. un shunt et un amplificateur de mesure sur l'alimentation de la carte
 *       (capteur externe, phase B) ;
 *    b. une caracterisation au banc de la consommation par etat, journalisee
 *       comme une CONSTANTE DE CONFIGURATION mesuree — pas comme une mesure de
 *       run.
 *  Les deux sont hors du perimetre de ce pilote, et aucune des deux ne peut
 *  etre simulee par du logiciel.
 *
 *  ---------------------------------------------------------------------------
 *  DISCIPLINE
 *    C++17 restreint, aucune allocation, aucun flottant.
 *    Le pilote ne lit jamais l'horloge : `maintenant_us` est fourni.
 *    ⚠️ Ce pilote NE COUPE ET NE MODIFIE AUCUNE ALIMENTATION. Il lit. Couper un
 *       rail depuis un module de mesure serait la meilleure facon d'eteindre le
 *       GNSS ou la radio par effet de bord ; la politique d'energie appartient
 *       a etats.h, et son application a l'application.
 *  ========================================================================= */

#ifndef AIRC_CAPTEUR_AXP2101_H
#define AIRC_CAPTEUR_AXP2101_H

#include <stdint.h>
#include <stdbool.h>

#include <Wire.h>

#include "../../../commun/airc_trames.h"
#include "../../../commun/airc_plausibilite.h"

/* ---------------------------------------------------------------------------
 *  Codes d'echec
 * ------------------------------------------------------------------------- */
typedef enum {
    AXP2101_OK = 0,
    AXP2101_E_CONFIG_INVALIDE,
    AXP2101_E_BUS_MUET,
    AXP2101_E_IDENTITE,
    AXP2101_E_RELECTURE,
    AXP2101_E_PAS_INITIALISE
} Axp2101Echec;

const char *axp2101_texte_echec(Axp2101Echec code);

/* ---------------------------------------------------------------------------
 *  Etat de charge, tel que le composant le rapporte — un FAIT, pas un calcul
 * ------------------------------------------------------------------------- */
typedef enum {
    AXP2101_CHARGE_REPOS    = 0,
    AXP2101_CHARGE_EN_COURS = 1,
    AXP2101_CHARGE_DECHARGE = 2,
    AXP2101_CHARGE_INCONNU  = 3
} Axp2101EtatCharge;

const char *axp2101_texte_etat_charge(Axp2101EtatCharge etat);

/* ---------------------------------------------------------------------------
 *  Configuration
 * ------------------------------------------------------------------------- */
typedef struct {
    TwoWire *bus;             /* ⚠️ Wire1, DEJA demarre par l'appelant        */
    uint8_t  adresse;         /* 0x34                                         */
    uint32_t periode_us;      /* 1 000 000 = 1 Hz. EF-109 exige >= 1 Hz       */

    uint8_t  identite_attendue;   /* 0x4A                                     */

    /* Bornes de plausibilite de la tension d'un accumulateur lithium-ion
       une cellule, en millivolts. Ce ne sont pas des seuils statistiques mais
       des IMPOSSIBILITES (ENF-302) : sous 2000 mV la protection du pack a deja
       coupe, au-dessus de 4500 mV il ne s'agit plus d'une cellule lithium.
       Une valeur hors de ces bornes est un defaut de mesure, pas un etat de
       batterie — et le drapeau le dit sans effacer la valeur. */
    uint16_t tension_min_mv;
    uint16_t tension_max_mv;

    uint16_t fige_seuil;      /* mesures identiques tolerees                  */
} Axp2101Config;

void axp2101_config_defaut(Axp2101Config *c);

/* ---------------------------------------------------------------------------
 *  Mesure
 * ------------------------------------------------------------------------- */
typedef struct {
    uint16_t tension_batterie_mv;   /* MESUREE                                */
    uint16_t tension_vbus_mv;       /* MESUREE — 0 si VBUS absent             */
    uint16_t tension_systeme_mv;    /* MESUREE                                */

    /* ⚠️ Toujours 0, et `courant_disponible` toujours false sur ce materiel.
       Voir l'avertissement EF-256 en tete de fichier. Le champ existe pour que
       la chaine en aval soit ecrite comme si le courant existait, et qu'elle
       n'ait rien a changer le jour ou un shunt sera monte (phase B). */
    int16_t  courant_batterie_ma;
    bool     courant_disponible;

    /* Jauge du composant, en pourcent. ⚠️ ESTIMATION DU FABRICANT deduite de la
       tension, PAS une mesure coulometrique. `jauge_disponible` est faux si le
       composant rend une valeur hors [0, 100] — ce qu'il fait quand sa jauge
       n'est pas encore initialisee. */
    uint8_t  jauge_pct;
    bool     jauge_disponible;

    Axp2101EtatCharge etat_charge;
    bool     vbus_present;
    bool     batterie_presente;

    uint64_t t_us;
    uint16_t drapeaux;              /* AIRC_Q_*                               */
} Axp2101Mesure;

/* ---------------------------------------------------------------------------
 *  Diagnostic
 * ------------------------------------------------------------------------- */
typedef struct {
    uint8_t  identite;
    uint8_t  adc_ctrl_ecrit;

    /* ⚠️ Constat materiel journalise dans le run : faux sur cette carte.
       Il est journalise plutot que sous-entendu, pour que le PC puisse dire
       « aucune consommation mesuree » au lieu de laisser une courbe vide sans
       explication (EF-100b applique a l'energie). */
    bool     courant_mesurable;

    uint16_t cadence_hz;
    bool     ef109_satisfaite;      /* cadence >= 1 Hz                        */
    bool     ef256_satisfaite;      /* faux : pas de voie de courant          */

    uint32_t nb_mesures;
    uint32_t nb_erreurs_bus;
    uint32_t nb_hors_bornes;
    uint32_t nb_jauge_absente;
} Axp2101Diag;

/* ---------------------------------------------------------------------------
 *  Etat
 * ------------------------------------------------------------------------- */
typedef struct {
    Axp2101Config cfg;
    bool          initialise;
    Axp2101Echec  echec;
    uint8_t       registre_fautif;

    uint64_t      t_derniere_us;
    bool          amorce;

    AircDetecteurFige fige_tension;

    Axp2101Diag   diag;
} Axp2101;

/* ===========================================================================
 *  API
 * ========================================================================= */

/* Initialise la lecture : identite, activation des voies de conversion utiles,
 * RELECTURE du registre de commande.
 *
 * ⚠️ N'active, ne coupe et ne reconfigure AUCUN rail d'alimentation : ce pilote
 *    lit un etat, il ne le change pas. Les rails de cette carte alimentent le
 *    GNSS et la radio.
 *
 * Rend true si le composant repond et si sa configuration a ete relue
 * conforme. */
bool axp2101_init(Axp2101 *e, const Axp2101Config *cfg);

/* Lecture NON BLOQUANTE, cadencee par `periode_us`.
 *
 * Rend true si une mesure NEUVE a ete produite ; false, sans attendre, si la
 * periode n'est pas ecoulee ou si le bus n'a pas repondu. Un bus muet pose
 * AIRC_Q_SOURCE_ABSENTE : l'estimation d'energie en aval doit alors se declarer
 * invalide, et surtout pas se figer sur sa derniere valeur, qui vieillirait en
 * silence (ENF-306). */
bool axp2101_lire(Axp2101 *e, Axp2101Mesure *mesure, uint64_t maintenant_us);

/* Reporte la mesure dans une trame d'etat systeme.
 *
 * ⚠️ Ne renseigne QUE les champs qui appartiennent a l'alimentation :
 *    tension_batterie_mv, courant_batterie_ma et drapeaux_qualite. Les autres
 *    champs de AircSys (etat, autonomie, remplissage du tampon, charge CPU)
 *    appartiennent a d'autres modules et ne sont pas touches — un pilote qui
 *    ecrit dans les champs des autres est un pilote qui les efface un jour.
 *
 * Les drapeaux sont AJOUTES a ceux deja presents, jamais remplaces. */
void axp2101_vers_sys(const Axp2101Mesure *mesure, AircSys *sys);

const Axp2101Diag *axp2101_diag(const Axp2101 *e);

/* ===========================================================================
 *  RAILS D'ALIMENTATION — lot K3, decision Q1 du 6 aout 2026
 *
 *  ⚠️ CETTE PARTIE ECRIT SUR LE MATERIEL. Tout le reste de ce pilote lit.
 *
 *  Pourquoi elle existe. Le firmware n'a jamais configure une seule sortie de
 *  l'AXP2101 : il a toujours tourne sur l'etat que le composant portait deja.
 *  Releve du 31 aout 2026 sur la carte, registres bruts :
 *
 *      0x90 = 0x17   ALDO1 on · ALDO2 on · ALDO3 on · ALDO4 OFF
 *                    BLDO1 on · BLDO2 OFF
 *      0x92 = 0x0D   ALDO1 = 1800 mV      <- LilyGO ecrit 3300
 *      0x95 = 0x1C   ALDO4 = 3300 mV mais le rail est ETEINT
 *      0x96 = 0x0D   BLDO1 = 1800 mV      <- LilyGO ecrit 3300
 *
 *  ⚠️ NE PAS ECRIRE « ce sont les defauts du composant ». Ils ne le sont pas :
 *  0x93/0x95/0x97 valent tous 3300 mV, ce qui est la signature ECRITE de
 *  LilyGO et non les 2,8/2,9/2,8 V de la Table 6-1 de la fiche. L'etat est
 *  HYBRIDE, et son origine n'est etablie par aucune source. Ce qui est
 *  etabli, et qui suffit : ALDO1 et BLDO1 sont a 1800 mV la ou le firmware
 *  d'usine ecrit 3300 mV, et ALDO4 est eteint la ou il l'allume.
 *
 *  Ce que ca casse, au niveau du schema (T-Beam-S3-Supreme-V3.0.pdf) :
 *
 *    BLDO1 -> broche 4 (VDD) du connecteur microSD. La norme SD exige
 *    2,7-3,6 V. A 1,8 V le coeur numerique de la carte est cadence
 *    correctement — les adaptateurs de niveau BSS123W lui donnent des niveaux
 *    coherents avec son propre 1,8 V — mais son regulateur interne et sa NAND
 *    ne demarrent jamais. D'ou le tableau observe : protocole PARFAIT
 *    (CMD0/CMD8/ACMD41/CMD58) et contenu FAUX (CID 00..01, 121 Mio annonces
 *    pour 29 Go, blocs 55 AA 55 AA). Un defaut de tension ne bouge pas avec
 *    l'horloge : c'est pourquoi l'essai a 400 kHz avait rendu le meme
 *    resultat, et c'est ce qui l'avait fait conclure a tort au materiel.
 *
 *    ALDO1 -> QMC6310U, BME280, ecran. Le QMC6310U demande 2,5 V MINIMUM
 *    (fiche Rev.C, Table 2) : a 1800 mV il est SOUS SON MINIMUM. Il acquitte
 *    son adresse — le bus repose sur des tirages alimentes par ce meme rail —
 *    et son initialisation echoue. C'est le defaut M3 de l'inventaire.
 *
 *    ALDO4 -> GNSS. Eteint : le module est muet a TOUS les debits.
 *
 *  ⚠️ CE QUE CE LOT N'EXPLIQUE PAS. Le QMI8658 (defaut A02) n'est PAS sur ces
 *  rails : le schema le montre alimente en VDD et VDDIO par le net VDD3V3,
 *  c'est-a-dire DCDC1, a 3,3 V en permanence. Son r00 = r01 = 0x3E a donc une
 *  autre cause. Hypothese non demontree : SPI_MISO rejoint SD_MISO par le
 *  transistor Q9 dont la GRILLE est sur BLDO1 ; une carte SD mal alimentee
 *  qui ne relache pas DAT0 clamperait la ligne quel que soit IMU_CS. Si c'est
 *  vrai, remonter BLDO1 corrige A02 par ricochet. Le test qui tranche est
 *  gratuit et ne demande aucun code : relire l'identite du QMI8658 avec la
 *  carte microSD PHYSIQUEMENT RETIREE.
 *
 *  ---------------------------------------------------------------------------
 *  LES TROIS GARDE-FOUS DE LA DECISION Q1, ET COMMENT ILS SONT TENUS
 *  ---------------------------------------------------------------------------
 *
 *  1. « aucune commande de rail hors initialisation »
 *     Tenu par l'appelant : `rails_configurer()` n'est appele que depuis
 *     `demarrer()`, avant la creation des taches.
 *
 *  2. « toute commande est journalisee avec le rail, la tension demandee et
 *     le verdict de relecture »
 *     Tenu par la structure meme : `axp2101_rail_appliquer` REND l'etat avant
 *     et l'etat apres, et ne peut pas rendre OK sans avoir relu.
 *
 *  3. « un rail dont la relecture ne confirme pas la consigne est un defaut
 *     annonce »
 *     Tenu par AXP2101_RAIL_E_RELECTURE, qui compare L'OCTET ENTIER et pas
 *     seulement les bits qu'on croyait changer — c'est ainsi qu'on attrape une
 *     lecture-modification-ecriture qui a perdu les autres bits.
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ L'INTERDIT EST STRUCTUREL, PAS DOCUMENTAIRE
 *  ---------------------------------------------------------------------------
 *
 *  DCDC1 alimente le coeur de l'ESP32-S3 (net VDD3V3, schema T-Beam-S3-Core :
 *  broches 22/21 -> inductance L1). Descendre sa tension sous 3,0 V arrete le
 *  processeur — et la valeur ecrite SURVIT au redemarrage du processeur, elle
 *  ne part qu'a la coupure franche du PMU. On fabriquerait une carte qui ne
 *  redemarre plus assez longtemps pour se corriger elle-meme.
 *
 *  Il n'y a donc PAS de fonction « ecrire le rail n ». L'enumeration
 *  ci-dessous ne contient que les trois rails autorises : DCDC1 n'est pas
 *  interdit par un commentaire, il est INNOMMABLE par cette API. Un commentaire
 *  se contourne par distraction ; un type, non.
 * ========================================================================= */

typedef enum {
    AXP2101_RAIL_ALDO1 = 0,  /* QMC6310U + BME280 + ecran   */
    AXP2101_RAIL_ALDO4,      /* GNSS                        */
    AXP2101_RAIL_BLDO1,      /* carte microSD               */
    AXP2101_NB_RAILS
} Axp2101Rail;

typedef enum {
    AXP2101_RAIL_OK = 0,
    AXP2101_RAIL_E_CONSIGNE,   /* tension non codable — rien n'a ete ecrit   */
    AXP2101_RAIL_E_BUS,        /* le PMU n'a pas repondu                     */
    AXP2101_RAIL_E_RELECTURE   /* l'octet relu ne confirme pas l'octet ecrit */
} Axp2101RailEchec;

typedef struct {
    bool     lu;            /* faux = bus muet : les champs ci-dessous ne
                               veulent RIEN dire. Jamais de 0 invente.       */
    uint16_t tension_mv;
    bool     allume;
    uint8_t  octet_tension; /* brut, pour la journalisation                  */
    uint8_t  octet_marche;  /* brut, 0x90 entier                             */
} Axp2101RailEtat;

const char *axp2101_rail_nom(Axp2101Rail rail);
const char *axp2101_rail_charge(Axp2101Rail rail);
const char *axp2101_rail_texte_echec(Axp2101RailEchec code);

/* Releve seul, sans rien ecrire. Rend false si le bus n'a pas repondu. */
bool axp2101_rail_relever(TwoWire *bus, uint8_t adresse,
                          Axp2101Rail rail, Axp2101RailEtat *etat);

/* Porte `rail` a `tension_mv` et l'allume.
 *
 * `recycler` : couper le rail, attendre, puis regler et rallumer — au lieu de
 * faire glisser la tension sous un composant deja alimente. C'est ce que fait
 * le firmware d'usine LilyGO, et son commentaire dit pourquoi : « In order to
 * avoid bus occupation, during initialization, the SD card and QMC sensor are
 * powered off and restarted ». Un composant qui a vecu sous son minimum est
 * dans un etat que personne ne connait ; on le remet a zero, on ne le reprend
 * pas.
 *
 * ⚠️ Bloque environ 300 ms quand `recycler` est vrai. Reserve au demarrage.
 *
 * `avant` et `apres` sont renseignes si non NULL — MEME EN CAS D'ECHEC, parce
 * que c'est justement en cas d'echec qu'on veut savoir ou on en est reste. */
Axp2101RailEchec axp2101_rail_appliquer(TwoWire *bus, uint8_t adresse,
                                        Axp2101Rail rail, uint16_t tension_mv,
                                        bool recycler,
                                        Axp2101RailEtat *avant,
                                        Axp2101RailEtat *apres);

#endif /* AIRC_CAPTEUR_AXP2101_H */
