/* ===========================================================================
 *  AI_RC — pilote BME280, pression / temperature / humidite
 *  I2C, bus Wire, adresse 0x77, cadence >= 10 Hz (CDC EF-107)
 *
 *  CDC rev. G : EF-107, EF-108, ENF-301, ENF-306, EX-11.
 *
 *  ---------------------------------------------------------------------------
 *  A QUOI SERT VRAIMENT CE CAPTEUR ICI
 *  ---------------------------------------------------------------------------
 *
 *  Deux usages, et ils n'ont pas la meme exigence :
 *    1. DENSITE DE L'AIR (rho = P / (R T), corrigee de l'humidite). C'est le
 *       denominateur de toute la chaine aerodynamique : CdA, trainee, puissance
 *       aero. Une erreur de 1 % sur la densite est une erreur de 1 % sur la
 *       trainee.
 *    2. ALTITUDE RELATIVE, resolution ~12 cm.
 *
 *  ⚠️ A 97 m/s, la pression DYNAMIQUE vaut ~5790 Pa, soit l'equivalent de 480 m
 *     d'altitude. Selon l'endroit ou la prise de pression est placee dans la
 *     carrosserie, le capteur voit une part de cette pression dynamique. Ce
 *     pilote ne corrige rien de cela : il publie ce que le capteur mesure, et
 *     le controle de plausibilite du noyau partage connait le contexte
 *     (airc_verifier_env prend la vitesse sol en parametre).
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ LE FILTRE IIR INTERNE EST DESACTIVE PAR DEFAUT — ENF-301
 *  ---------------------------------------------------------------------------
 *
 *  Le BME280 embarque un filtre recursif destine a lisser les perturbations
 *  breves. C'est un FILTRAGE DANS LE CHEMIN D'ACQUISITION, exactement ce que
 *  ENF-301 interdit : une fois lisse, on ne peut plus distinguer apres coup une
 *  vraie bouffee de pression d'un artefact, et la constante de temps du filtre
 *  n'est pas journalisee dans la mesure.
 *
 *  Le lissage, s'il en faut un, se fait au PC, ou il reste rejugeable.
 *  Le champ de configuration existe quand meme (EX-11) : s'il est mis a une
 *  valeur non nulle, le diagnostic pose `filtre_embarque_actif` et la couche
 *  d'armement doit le traiter comme un mode degrade ANNONCE (ENF-306), pas
 *  comme un detail de reglage.
 *
 *  ---------------------------------------------------------------------------
 *  COMPENSATION — POURQUOI ELLE SE FAIT A BORD, ALORS QUE EF-108 DIT « BRUT »
 *  ---------------------------------------------------------------------------
 *
 *  Les sorties brutes du BME280 sont des mots de 20 bits sans signification
 *  physique tant qu'on ne leur applique pas les coefficients d'etalonnage
 *  GRAVES DANS LA PUCE, propres a chaque exemplaire. Un log de valeurs brutes
 *  sans ces coefficients serait illisible : c'est le seul capteur du systeme
 *  dont la conversion ne peut pas etre differee sans emporter aussi une table.
 *
 *  Le pilote applique donc la compensation ENTIERE de la fiche Bosch (aucun
 *  flottant), et CONSERVE en meme temps les trois mots bruts dans la mesure,
 *  plus les coefficients d'etalonnage lisibles par `bme280_etalonnage()`.
 *  Le PC peut ainsi refaire le calcul et le verifier.
 *
 *  ⚠️ La formule d'humidite de Bosch comporte un ECRETAGE a 0 et a 100 %RH.
 *     Quand il se declenche, le pilote pose AIRC_Q_HORS_BORNES : l'entree est
 *     hors du domaine du modele, et la sortie est une borne, pas une mesure.
 *     Le mot brut, lui, est conserve.
 *
 *  ---------------------------------------------------------------------------
 *  DISCIPLINE
 *    C++17 restreint, aucune allocation, aucun flottant.
 *    Le pilote ne lit jamais l'horloge : `maintenant_us` est fourni.
 *    Bus Wire partage avec le QMC6310 et l'OLED : un seul appelant, pas de
 *    verrou (voir qmc6310.h).
 *  ========================================================================= */

#ifndef AIRC_CAPTEUR_BME280_H
#define AIRC_CAPTEUR_BME280_H

#include <stdint.h>
#include <stdbool.h>

#include <Wire.h>

#include "../../../commun/airc_trames.h"
#include "../../../commun/airc_plausibilite.h"

/* ---------------------------------------------------------------------------
 *  Codes d'echec
 * ------------------------------------------------------------------------- */
typedef enum {
    BME280_OK = 0,
    BME280_E_CONFIG_INVALIDE,
    BME280_E_BUS_MUET,
    BME280_E_IDENTITE,
    BME280_E_RELECTURE,
    BME280_E_ETALONNAGE,        /* coefficients absurdes : puce non etalonnee */
    BME280_E_PAS_INITIALISE
} Bme280Echec;

const char *bme280_texte_echec(Bme280Echec code);

/* ---------------------------------------------------------------------------
 *  Sur-echantillonnage — codes registre de la fiche Bosch
 *  0 = voie DESACTIVEE, 1 = x1, 2 = x2, 3 = x4, 4 = x8, 5 = x16
 * ------------------------------------------------------------------------- */
#define BME280_OSR_DESACTIVE  0u
#define BME280_OSR_X1         1u
#define BME280_OSR_X2         2u
#define BME280_OSR_X4         3u
#define BME280_OSR_X8         4u
#define BME280_OSR_X16        5u

/* ---------------------------------------------------------------------------
 *  Configuration
 * ------------------------------------------------------------------------- */
typedef struct {
    TwoWire *bus;               /* Wire, DEJA demarre par l'appelant          */
    uint8_t  adresse;           /* 0x77 sur la T-Beam Supreme                 */

    uint8_t  osr_pression;      /* x16 : la pression est la grandeur utile    */
    uint8_t  osr_temperature;   /* x2  : entre dans la compensation P et H    */
    uint8_t  osr_humidite;      /* x1  : varie lentement                      */

    /* ⚠️ 0 = filtre IIR DESACTIVE. Voir l'avertissement en tete de fichier
       avant de mettre autre chose. */
    uint8_t  filtre_iir_code;

    /* Temps de pause entre deux conversions, code registre de la fiche.
       0 = 0,5 ms : on veut la cadence maximale, pas l'economie d'energie —
       elle est prise en charge ailleurs (etats.h). */
    uint8_t  pause_code;

    uint8_t  identite_attendue; /* 0x60 pour un BME280                        */
    uint16_t fige_seuil;
} Bme280Config;

void bme280_config_defaut(Bme280Config *c);

/* ---------------------------------------------------------------------------
 *  Coefficients d'etalonnage, propres a l'exemplaire de puce
 *
 *  Journalisables : c'est ce qui permet au PC de REFAIRE la compensation et de
 *  verifier le calcul embarque. Sans eux, les mots bruts ne veulent rien dire.
 * ------------------------------------------------------------------------- */
typedef struct {
    uint16_t dig_T1; int16_t dig_T2; int16_t dig_T3;
    uint16_t dig_P1; int16_t dig_P2; int16_t dig_P3; int16_t dig_P4;
    int16_t  dig_P5; int16_t dig_P6; int16_t dig_P7; int16_t dig_P8;
    int16_t  dig_P9;
    uint8_t  dig_H1; int16_t dig_H2; uint8_t dig_H3;
    int16_t  dig_H4; int16_t dig_H5; int8_t  dig_H6;
} Bme280Etalonnage;

/* ---------------------------------------------------------------------------
 *  Mesure
 * ------------------------------------------------------------------------- */
typedef struct {
    /* --- mots BRUTS, conserves tels quels (EF-108, ENF-301) --------------- */
    int32_t  adc_pression;      /* 20 bits                                    */
    int32_t  adc_temperature;   /* 20 bits                                    */
    int32_t  adc_humidite;      /* 16 bits                                    */

    /* --- grandeurs compensees, entieres ----------------------------------- */
    int32_t  pression_pa;
    int16_t  temperature_cdeg;  /* centiemes de degre Celsius                 */
    uint16_t humidite_pmille;   /* pour mille de %HR : 1000 = 100 %HR         */

    uint64_t t_us;
    uint16_t drapeaux;
} Bme280Mesure;

/* ---------------------------------------------------------------------------
 *  Diagnostic
 * ------------------------------------------------------------------------- */
typedef struct {
    uint8_t  identite;
    uint8_t  ctrl_meas_ecrit;
    uint8_t  ctrl_hum_ecrit;
    uint8_t  config_ecrit;

    /* Duree d'un cycle de conversion, calculee depuis la fiche a partir du
       sur-echantillonnage retenu. Sert a la lecture non bloquante et donne la
       cadence maximale reellement atteignable — a comparer a EF-107. */
    uint32_t duree_cycle_us;
    uint16_t cadence_max_hz;
    bool     ef107_satisfaite;       /* cadence_max_hz >= 10                  */

    bool     filtre_embarque_actif;  /* ⚠️ ENF-301 : mode degrade a annoncer  */

    uint32_t nb_mesures;
    uint32_t nb_erreurs_bus;
    uint32_t nb_hors_bornes;
    uint32_t nb_ecretages_humidite;
    uint32_t nb_sorties_absentes;    /* mot brut a la valeur « pas de mesure »*/
} Bme280Diag;

/* ---------------------------------------------------------------------------
 *  Etat
 * ------------------------------------------------------------------------- */
typedef struct {
    Bme280Config     cfg;
    bool             initialise;
    Bme280Echec      echec;
    uint8_t          registre_fautif;

    Bme280Etalonnage etal;

    uint64_t         t_derniere_us;
    bool             amorce;

    AircDetecteurFige fige_pression;

    Bme280Diag       diag;
} Bme280;

/* ===========================================================================
 *  API
 * ========================================================================= */

/* Initialise le capteur : identite, reset, lecture des coefficients
 * d'etalonnage, ecriture et RELECTURE des registres de mode.
 *
 * Les coefficients sont controles : un dig_T1 ou un dig_P1 nul signifie une
 * puce non etalonnee ou une lecture ratee, et toute la compensation en
 * dependrait sans que rien ne le montre. Ce cas fait echouer l'init
 * (BME280_E_ETALONNAGE) plutot que de produire des pressions plausibles.
 *
 * Rend true si le capteur est utilisable. Un succes ne garantit pas EF-107 :
 * consulter `bme280_diag()->ef107_satisfaite`. */
bool bme280_init(Bme280 *e, const Bme280Config *cfg);

/* Lecture NON BLOQUANTE.
 *
 * Rend true si une mesure NEUVE a ete produite. Rend false, sans attendre, tant
 * qu'un cycle de conversion complet ne s'est pas ecoule depuis la derniere
 * lecture : relire plus vite rendrait deux fois la meme conversion, ce qui
 * ferait croire a une cadence qui n'existe pas.
 *
 * Drapeaux poses (aucune valeur n'est modifiee) :
 *   AIRC_Q_SOURCE_ABSENTE  mots bruts a la valeur « pas de mesure », ou bus muet
 *   AIRC_Q_HORS_BORNES     ecretage du modele d'humidite de Bosch
 *   AIRC_Q_FIGE            pression rigoureusement constante trop longtemps */
bool bme280_lire(Bme280 *e, Bme280Mesure *mesure, uint64_t maintenant_us);

/* Met la mesure en forme de trame AircEnv.
 *
 * `origine_run_us` : horodatage absolu du debut de run. Le champ t0_us du
 * protocole est RELATIF et sur 32 bits, ce qui borne un run a 71 minutes ; le
 * depassement est rattrapable par les battements, qui portent l'absolu
 * (airc_trames.h).
 *
 * `vitesse_sol_mms` est transmise a airc_verifier_env() : le controle de
 * plausibilite de la pression a besoin du contexte du vehicule, pas seulement
 * du capteur. Les drapeaux du controle sont AJOUTES a ceux de la mesure, aucun
 * n'est efface. */
void bme280_vers_env(const Bme280Mesure *mesure, uint64_t origine_run_us,
                     int32_t vitesse_sol_mms, AircEnv *env);

const Bme280Etalonnage *bme280_etalonnage(const Bme280 *e);
const Bme280Diag       *bme280_diag(const Bme280 *e);

/* Duree d'un cycle de conversion, en microsecondes, pour un jeu de
 * sur-echantillonnages donne. Exposee pour etre testable sans capteur et pour
 * que l'outillage de stand puisse verifier EF-107 avant de flasher.
 * Formule de la fiche Bosch, §9.1 (voir bme280.cpp). */
uint32_t bme280_duree_cycle_us(uint8_t osr_t, uint8_t osr_p, uint8_t osr_h,
                               uint8_t pause_code);

#endif /* AIRC_CAPTEUR_BME280_H */
