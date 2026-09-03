/* ===========================================================================
 *  AI_RC — vehicule : programme principal. L'ASSEMBLAGE.
 *  Cible : LilyGO T-Beam Supreme (ESP32-S3, 8 Mo flash, 8 Mo PSRAM QUAD)
 *  ⚠️ QUAD, PAS OCTALE. materiel-verifie.md l'a affirmee octale et c'etait
 *     faux : en `qio_opi` l'IDF repond « PSRAM chip not found » au demarrage.
 *     platformio.ini porte `qio_qspi` depuis le 5 aout, materiel-verifie.md §6
 *     acte la correction. Cette ligne disait encore l'inverse.
 *
 *  ---------------------------------------------------------------------------
 *  CE QUE CE FICHIER FAIT, ET CE QU'IL NE FAIT PAS
 *  ---------------------------------------------------------------------------
 *
 *  Il ne contient AUCUN algorithme. Pas une detection, pas un controle de
 *  plausibilite, pas une regle d'armement, pas une politique d'energie : tout
 *  cela vit dans des modules qui se compilent et se testent sans carte.
 *
 *  Ce fichier fait quatre choses, et rien d'autre :
 *    1. il ouvre le materiel (deux bus I2C, deux bus SPI, l'UART du GNSS, la
 *       carte SD, la PSRAM) ;
 *    2. il lit la configuration, execute l'auto-test, et REFUSE d'armer quand
 *       l'un des deux le dit ;
 *    3. il cable les modules les uns aux autres ;
 *    4. il repartit le travail sur les deux coeurs et tient les regles de
 *       placement du CDC.
 *
 *  ---------------------------------------------------------------------------
 *  LE PLACEMENT — decoupage.md §1, CDC ENF-102
 *  ---------------------------------------------------------------------------
 *
 *    COEUR 1  « airc_acq »   contexte ①, temps reel, priorite haute.
 *                            FIFO inertiel, GNSS, magnetometre, barometre,
 *                            horodatage, plausibilite, detections, mise en
 *                            trame, publication dans le tampon.
 *                            ⚠️ AUCUNE ecriture SD, AUCUN malloc, AUCUN printf.
 *
 *    COEUR 0  « airc_log »   contexte ②. Vidange du tampon vers la carte SD.
 *                            A LE DROIT de bloquer 40 ms.
 *    COEUR 0  « airc_rf »    contexte ②. Cadence radio, budget d'occupation,
 *                            voie montante.
 *    COEUR 0  « airc_sup »   contexte ②. Machine a etats, energie, OLED,
 *                            console USB, RTC, armement.
 *
 *  La SEULE frontiere de donnees entre ① et ② est le tampon circulaire sans
 *  verrou (tampon.h) dans un sens, et deux structures partagees protegees par
 *  un verrou tournant tres court dans l'autre.
 *
 *  ⚠️ PRODUCTEUR UNIQUE. tampon.h impose un seul producteur, sur le coeur 1.
 *  Les evenements NES sur le coeur 0 (changement d'etat, endormissement,
 *  defauts du journal) ne sont donc PAS publies par le coeur 0 : ils passent
 *  par une file FreeRTOS et c'est le coeur 1 qui les met en trame. Une regle
 *  qu'on ne peut pas violer par inadvertance vaut mieux qu'une regle qu'on
 *  relit.
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ LA BASE DE TEMPS — CDC ENF-106, et le piege qu'elle evite
 *  ---------------------------------------------------------------------------
 *
 *  UNE seule horloge : `horloge_us()` = microsecondes monotones depuis le
 *  demarrage de la carte. Elle sert a TOUT : capteurs, detections, tampon,
 *  journal, radio.
 *
 *  UNE seule origine pour les champs `t0_us` des trames : le DEMARRAGE DE LA
 *  CARTE. Jamais l'ouverture du run.
 *
 *  Pourquoi ce n'est pas un detail : le tampon contient, au moment ou le run
 *  s'ouvre, les >= 10 s ANTERIEURES (pre-declenchement, EF-203). Ces trames ont
 *  ete encodees avant que le run n'existe. Si le journal datait ses propres
 *  trames depuis l'ouverture du run, un meme fichier porterait DEUX origines de
 *  temps et rien dans le fichier ne le dirait — exactement le defaut que ce
 *  projet refuse. D'ou `journal.definir_origine_t0(0)`.
 *
 *  `AircEnteteRun.horodatage_utc_us` porte donc l'UTC DU DEMARRAGE DE LA CARTE,
 *  et le PC reconstitue l'absolu par `origine + bouclages * 2^32 + t0_us`
 *  (pc/ingest.py, BaseTempsVehicule). Sans ancrage UTC — ni GNSS ni RTC — ce
 *  champ vaut 0 : on n'invente pas une date.
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ CE QUI N'EST PAS VERIFIE DANS CE FICHIER
 *  ---------------------------------------------------------------------------
 *
 *  LE BROCHAGE. `materiel-verifie.md` a releve la PRESENCE des composants, pas
 *  leurs broches. Les valeurs du §2 viennent du `utilities.h` publie par LilyGO
 *  et ne sont PAS confirmees carte en main. Elles sont toutes au meme endroit,
 *  toutes marquees, et leur mode de defaillance est franc : une broche fausse
 *  fait echouer l'auto-test avec le code de l'organe concerne (A02 QMI8658,
 *  A09 SD, A10 RADIO...), elle ne produit pas une mesure degradee silencieuse.
 *  ========================================================================= */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include <Arduino.h>
#include <SPI.h>
#include <SdFat.h>
#include <U8g2lib.h>
#include <Wire.h>

/* ⚠️ `driver/gpio.h` — UNIQUEMENT pour `gpio_set_pull_mode` et
 * `gpio_set_direction`, employees par le diagnostic A02 (§11bis). Ces deux
 * primitives font ce que `pinMode()` ne sait pas faire : changer la resistance
 * de tirage d'une broche SANS la detacher de la matrice SPI, et relire le
 * NIVEAU REEL D'UNE PATTE deja configuree en sortie. Le diagnostic A02 a besoin
 * des deux, et il n'y a pas d'equivalent Arduino. */
#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "airc_estimateur.h"
#include "airc_plausibilite.h"
#include "airc_registre.h"
#include "airc_trames.h"

#include "autotest.h"
#include "config.h"
#include "detections.h"
#include "ecran_bord.h"
#include "etats.h"
#include "journal.h"
#include "radio.h"
#include "tampon.h"

#include "capteurs/axp2101.h"
#include "capteurs/bme280.h"
#include "capteurs/gnss_ubx.h"
#include "capteurs/qmc6310.h"
#include "capteurs/qmi8658.h"

/* ===========================================================================
 *  1. Verifications a la COMPILATION — stack.md §4
 *
 *  « Une trame mal dimensionnee ne compile pas. » Ces trois assertions ne
 *  coutent rien a l'execution et attrapent, au moment ou l'erreur est faite,
 *  trois hypotheses que tout le fichier prend pour acquises.
 * ========================================================================= */

/* Le FIFO du QMI8658 rend jusqu'a 128 echantillons ; une trame de bloc en
 * porte 40. Le decoupage en tranches suppose donc au moins ceil(128/40) = 4
 * trames par lecture. */
AIRC_ASSERT_COMPILATION(QMI8658_BLOC_ECH_MAX <= 4u * AIRC_BLOC_ECH_MAX,
                        tranches_bloc_inertiel_suffisantes);

/* La charge d'un AircGnss et celle d'un AircSys doivent tenir dans une charge
 * radio (255 - 6 - 2 = 247 octets). Elles font 28 et 16 octets : la marge est
 * enorme, mais c'est l'hypothese qui fait vivre le §12. */
AIRC_ASSERT_COMPILATION(sizeof(AircGnss) <= RADIO_CHARGE_MAX,
                        charge_gnss_tient_sur_le_canal);
AIRC_ASSERT_COMPILATION(sizeof(AircSys) <= RADIO_CHARGE_MAX,
                        charge_sys_tient_sur_le_canal);

/* ===========================================================================
 *  2. BROCHAGE — CHAQUE VALEUR PORTE SA SOURCE
 *
 *  ⚠️ REGLE, nee du defaut du 5 aout 2026 : une valeur de brochage SANS source
 *  citee est une HYPOTHESE, jamais un releve. Toute broche ci-dessous porte sa
 *  source en commentaire. Une broche sans source ne doit pas exister ici.
 *
 *  SOURCES ADMISSIBLES, par ordre de confiance :
 *    [S1] fil officiel LilyGO — depot Xinyuan-LilyGO/LilyGo-LoRa-Series,
 *         issue #140 (brochage SPI de la microSD de la T-Beam S3 Supreme)
 *    [S2] `utilities.h` officiel de LilyGO, meme depot,
 *         examples/Factory/utilities.h, bloc `T_BEAM_S3_SUPREME`
 *         — releve le 5 aout 2026 par l'API GitHub, pas de memoire
 *    [S3] materiel-verifie.md — interrogation directe des cartes
 *
 *  ⚠️ CE QUE LE 5 AOUT A CORRIGE. Les broches de la carte SD etaient
 *  declarees ici en SDIO 4 bits — 47/48/33/21/14/39 — SANS AUCUNE SOURCE.
 *  Elles etaient INVENTEES. [S1] et [S2] concordent : la microSD est en SPI,
 *  et 47 n'est pas son horloge mais son CS. 33 est l'interruption de la
 *  centrale inertielle, 14 celle du RTC. Ces valeurs ne designaient rien.
 *
 *  ⚠️ ET LE POINT GRAVE : [S2] alias `SDCARD_*` sur `SPI_*`. La microSD et le
 *  QMI8658 sont sur LE MEME bus 35/36/37, distingues par leur seul CS
 *  (47 et 34). Le partage n'est pas une hypothese : il est cable. Voir §5.
 *
 *  ⚠️ A CONFRONTER AU SCHEMA AU PREMIER FLASH. Le mode de defaillance est
 *  franc : l'auto-test rapporte l'organe absent et refuse l'armement. Aucune
 *  de ces valeurs ne peut produire une mesure fausse d'apparence juste.
 *
 *  ⚠️ Les broches de la carte SD ne peuvent PAS venir du fichier de
 *  configuration (CDC EX-11) : ce fichier est lu SUR la carte SD. La
 *  circularite est irreductible ; elle est ici, elle est dite.
 * ========================================================================= */

/* --- bus I2C n°1 : capteurs (QMC6310U 0x1C, BME280 0x77, OLED 0x3C) ------- */
static const int AIRC_BR_I2C_SDA   = 17;
static const int AIRC_BR_I2C_SCL   = 18;
static const uint32_t AIRC_I2C_HZ  = 400000u;

/* --- bus I2C n°2 : alimentation (AXP2101 0x34) et RTC (PCF8563 0x51) ------ */
static const int AIRC_BR_I2C1_SDA  = 42;
static const int AIRC_BR_I2C1_SCL  = 41;
static const uint32_t AIRC_I2C1_HZ = 400000u;

/* --- bus SPI n°1 : radio (SX1262) — DEDIE, aucun autre peripherique -------
 *  [S2] RADIO_SCLK_PIN (12) · RADIO_MISO_PIN (13) · RADIO_MOSI_PIN (11)
 *       RADIO_CS_PIN (10) · RADIO_RST_PIN (5) · RADIO_DIO1_PIN (1)
 *       RADIO_BUSY_PIN (4)  — les quatre dernieres via
 *       radio_brochage_defaut_vehicule(), meme source.
 *  ⚠️ Ces trois broches n'apparaissent NULLE PART ailleurs dans [S2] : aucun
 *  autre peripherique de la carte ne les partage. C'est ce qui autorise le §5
 *  a ne poser AUCUN verrou sur ce bus. */
static const int AIRC_BR_RF_SCK    = 12;
static const int AIRC_BR_RF_MISO   = 13;
static const int AIRC_BR_RF_MOSI   = 11;

/* --- bus SPI n°2 : PARTAGE — centrale inertielle QMI8658 + microSD ---------
 *  [S2] SPI_MOSI (35) · SPI_SCK (36) · SPI_MISO (37)
 *       SPI_CS (47) = CS de la microSD, aliase par SDCARD_CS
 *       IMU_CS (34) · IMU_INT (33)
 *       SDCARD_MOSI/MISO/SCLK sont des ALIAS de SPI_MOSI/MISO/SCK.
 *  [S1] confirme mot pour mot : « MOSI 35 · SCK 36 · MISO 37 · CS 47 » et
 *       « the bus is shared between SDCard and QMI8658 ».
 *  ⚠️ Deux sources independantes concordent. Ce bus est PARTAGE. */
static const int AIRC_BR_SPI2_SCK  = 36;
static const int AIRC_BR_SPI2_MISO = 37;
static const int AIRC_BR_SPI2_MOSI = 35;

/* Selections de puce sur le bus n°2 — c'est le SEUL point qui les separe. */
static const int8_t AIRC_BR_IMU_CS = 34;   /* [S2] IMU_CS     */
static const int8_t AIRC_BR_SD_CS  = 47;   /* [S1][S2] SPI_CS */

/* [S2] IMU_INT (33). Non utilisee aujourd'hui — le FIFO est lu par scrutation
 * a 1 kHz (§ tache d'acquisition). Declaree pour que 33 ne soit JAMAIS reprise
 * pour autre chose : c'est ce qui l'avait fait passer pour une broche SD. */
static const int AIRC_BR_IMU_INT   = 33;

/* ⚠️ 15 MHz — MAXIMUM DE LA FICHE (QMI8658A, caracteristiques SPI), porte de
 * 10 a 15 MHz le 2 septembre 2026. Ce n'est pas un reglage de confort.
 * Pendant la lecture du FIFO, FIFO_RD_MODE gele le tampon : le capteur
 * convertit toujours mais le FIFO n'accepte plus rien. La duree du transfert
 * est donc du temps de mesure PERDU, et elle est proportionnelle a l'inverse
 * de l'horloge. A 86 ko/s soutenus (7174,4 Hz x 12 octets) :
 *     10 MHz -> 0,80 us/octet -> 69 ms perdues par seconde -> 6,9 %
 *     15 MHz -> 0,53 us/octet -> 46 ms perdues par seconde -> 4,6 %
 * ⚠️ C'est un PLANCHER, pas un reglage a optimiser : aucun regroupement de
 * lectures ne le fera baisser, car il ne depend que du nombre d'octets a
 * transferer. Le seul autre levier serait une cadence d'echantillonnage plus
 * basse — que EF-101 (>= 4 kHz) interdit sur ce capteur, dont le palier
 * inferieur est 3587,2 Hz. Voir l'audit, chapitre « tension de conception ». */
static const uint32_t AIRC_IMU_SPI_HZ = 15000000u;

/* --- GNSS u-blox : UART et impulsion par seconde --------------------------
 *  [S2] GPS_RX_PIN (9) · GPS_TX_PIN (8) · GPS_PPS_PIN (6). */
static const int AIRC_BR_GNSS_RX   = 9;    /* entree de l'ESP32 */
static const int AIRC_BR_GNSS_TX   = 8;    /* sortie de l'ESP32 */
static const int AIRC_BR_GNSS_PPS  = 6;

/* ⚠️ GPS_EN (7) — BROCHE OFFICIELLE QUI MANQUAIT, ET ELLE COUTAIT LE GNSS.
 * [S2] `utilities.h`, bloc T_BEAM_S3_SUPREME : `#define GPS_EN_PIN (7)`.
 * Le firmware d'usine la met a HAUT dans `setupBoards()`, sous `#ifdef HAS_GPS`,
 * JUSTE AVANT d'ouvrir le port serie du module
 * (`examples/Factory/LoRaBoards.cpp:756-759`).
 *
 * AI_RC ne l'a jamais touchee : ni `pinMode`, ni `digitalWrite`, nulle part.
 * Elle restait donc dans son etat de reset — entree flottante, module non
 * valide. C'est une des DEUX causes suffisantes du GNSS muet ; l'autre est le
 * rail ALDO4 eteint (§ rails ci-dessous). Il fallait lever les deux.
 *
 * ⚠️ La lecon depasse cette broche : une broche presente dans la source
 * officielle et absente du firmware n'est pas une omission neutre, c'est une
 * hypothese implicite — « elle ne sert a rien » — qui n'avait jamais ete
 * ecrite ni justifiee. */
static const int AIRC_BR_GNSS_EN   = 7;

static const uint32_t AIRC_GNSS_BAUDS_DEPART = 38400u;

/* --- carte microSD — SPI, sur le bus n°2 ci-dessus -------------------------
 *  Horloge et donnees : AIRC_BR_SPI2_*. Selection : AIRC_BR_SD_CS (47).
 *
 *  ⚠️ IL N'Y A PAS DE BROCHE SDIO. Les six constantes AIRC_BR_SD_CLK/CMD/D0..D3
 *  qui vivaient ici etaient inventees ; elles sont SUPPRIMEES, pas corrigees.
 *  Toute tentative de les faire revivre doit citer une source.
 *
 *  ⚠️ 40 MHz etait la cadence « grande vitesse » du mode SDIO. En SPI partage
 *  avec la centrale, la cadence n'est plus le critere : c'est la DUREE de
 *  detention du bus (§5). On la fixe a la cadence de la centrale, qui est la
 *  seule mesuree comme tenue par ce cablage. */
/* ⚠️ L'HORLOGE EST HORS DE CAUSE — mesure du 6 aout.
 *
 * 6 aout : la carte lit « 55 AA 55 AA » en boucle et cardBegin annonce
 * SD2/SDSC 121 Mio pour une SDXC de 29 Go dont le PC relit parfaitement le
 * secteur 0. Un motif ALTERNANT sur MISO et un CSD mal lu sont la signature
 * classique d'un echantillonnage a cote : horloge trop rapide pour
 * l'integrite du signal, ou phase decalee.
 *
 * ESSAI FAIT A 400 kHz, la vitesse d'initialisation normalisee : RESULTAT
 * STRICTEMENT IDENTIQUE — memes 55 AA, meme type SD2/SDSC faux, meme taille
 * de 121 Mio. Et l'horloge avait bien change : volumeBegin est passe de 5 ms
 * a 51 ms. L'integrite du signal est donc ECARTEE, et on revient a 10 MHz.
 *
 * De meme ECARTEE : la pollution par le composant du CS 34. Essai fait avec
 * la centrale JAMAIS sollicitee et son CS maintenu haut — resultat identique. */
static const uint32_t AIRC_SD_SPI_HZ = 10000000u;

/* --- bouton local — CDC IF-07 --------------------------------------------
 *  [S2] BUTTON_PIN (0). */
static const int AIRC_BR_BOUTON    = 0;     /* BOOT, actif bas */
static const uint32_t AIRC_BOUTON_APPUI_LONG_MS = 1500u;

/* ===========================================================================
 *  3. Reglages d'integration — tout ce qui n'appartient a aucun module
 * ========================================================================= */

/* Coeurs, priorites, piles. La priorite de l'acquisition est strictement
 * superieure a celle de tout le reste : c'est elle qui a une echeance dure. */
static const BaseType_t AIRC_COEUR_ACQ = 1;
static const BaseType_t AIRC_COEUR_E2  = 0;

static const UBaseType_t AIRC_PRIO_ACQ = 20;
static const UBaseType_t AIRC_PRIO_LOG = 8;
static const UBaseType_t AIRC_PRIO_RF  = 10;
static const UBaseType_t AIRC_PRIO_SUP = 5;

/* Piles, en octets. ⚠️ CDC ENF-105 exige 30 % de marge ; la mesure reelle se
 * fait par uxTaskGetStackHighWaterMark, publiee dans AircSys.marge_pile_min_pct
 * — donc constatee en vol, pas supposee ici. */
static const uint32_t AIRC_PILE_ACQ = 12288u;
static const uint32_t AIRC_PILE_LOG = 8192u;
static const uint32_t AIRC_PILE_RF  = 8192u;
static const uint32_t AIRC_PILE_SUP = 12288u;

/* --- tas interne — mandat "memoire observable" du 6 aout 2026 ------------
 * ⚠️ PLANCHER PROPOSE, PAS MESURE — meme statut que les seuils dB de
 * `firmware/sol/src/config_sol.h` (lot S4) : une valeur raisonnee, ecrite
 * ainsi en toutes lettres, a confirmer par une session reelle une fois ce
 * lot flashe et le minimum historique capture. Raisonnement : DEUX FOIS la
 * plus grosse pile de tache de ce fichier (12 288 o, AIRC_PILE_ACQ ==
 * AIRC_PILE_SUP) — assez pour pouvoir encore RECREER la tache la plus
 * lourde meme au pire moment, tres au-dessus du seul brassage connu en
 * regime permanent (~200 o, la ligne [spi2] ci-dessous). */
static const uint32_t AIRC_TAS_PLANCHER_ALERTE_O = 2u * AIRC_PILE_ACQ;

/* Chien de garde par tache — CDC ENF-104. 8 s : plus long que la plus longue
 * operation legitime (montage de carte SD, sondage de debit GNSS), assez court
 * pour qu'un blocage soit vu avant la fin d'un run. */
static const uint32_t AIRC_WDT_S = 8u;

/* Periodes de service. Celle de la radio fixe la gigue des creneaux d'emission
 * (radio.h §5 : 1 a 2 ms tiennent les 25 Hz d'EF-302a). */
static const uint32_t AIRC_PERIODE_ACQ_MS = 1u;
static const uint32_t AIRC_PERIODE_LOG_MS = 5u;
static const uint32_t AIRC_PERIODE_RF_MS  = 2u;
static const uint32_t AIRC_PERIODE_SUP_MS = 20u;

/* Cadences des voies lentes servies par le coeur 1. */
static const uint32_t AIRC_PERIODE_MAG_US = 5000u;     /* 200 Hz — EF-109b */
static const uint32_t AIRC_PERIODE_ENV_US = 100000u;   /* 10 Hz  — EF-107  */

/* Cadences des voies servies par le coeur 0. */
static const uint32_t AIRC_PERIODE_ENERGIE_US = 1000000u;  /* 1 Hz — EF-109 */
static const uint32_t AIRC_PERIODE_SYS_US     = 1000000u;  /* 1 Hz — AircSys */
static const uint32_t AIRC_PERIODE_OLED_US    = 250000u;   /* 4 Hz */

/* Silence GNSS au-dela duquel la source est declaree muette — CDC EF-406. */
static const uint32_t AIRC_GNSS_SILENCE_US = 3000000u;

/* Attente maximale du verrou de bus, cote coeur 1. Au-dela on renonce a CE
 * tour de boucle et on COMPTE (CDC ENF-306) : le coeur 1 ne s'arrete pas
 * parce qu'un ecran est en train de se rafraichir. */
static const TickType_t AIRC_ATTENTE_BUS_ACQ = pdMS_TO_TICKS(2);

/* Emplacements sur la carte SD. `/runs` appartient au journal. */
static const char* AIRC_CHEMIN_CFG_VEHICULE = "/config/vehicule.cfg";
static const char* AIRC_CHEMIN_CFG_TERRAIN  = "/config/terrain.cfg";

/* Version de firmware publiee dans l'en-tete de run (EF-205). Fournie par la
 * chaine de compilation quand elle le peut ; 0 signifie « inconnue », et c'est
 * une reponse, pas un defaut. */
#ifndef AIRC_VERSION_FIRMWARE
#define AIRC_VERSION_FIRMWARE 0u
#endif

/* ===========================================================================
 *  4. Base de temps — CDC ENF-106
 * ========================================================================= */
static inline uint64_t horloge_us(void)
{
    return (uint64_t)esp_timer_get_time();
}

/* Horloge injectee dans le pilote GNSS (signature HorlogeUs). */
static uint64_t horloge_gnss(void)
{
    return horloge_us();
}

/* Norme horizontale de la vitesse Doppler, en entiers.
 *
 * ⚠️ La station sol a la meme fonction (sol/src/presentation.h), mais elle vit
 * dans le firmware de la station : la dupliquer ici est un choix assume plutot
 * que d'ajouter une dependance croisee entre deux cartes. Racine entiere par
 * bissection : aucun flottant, resultat exact a l'unite pres par defaut. */
static int32_t vitesse_horizontale_mms(int32_t nord_mms, int32_t est_mms)
{
    const int64_t carre = (int64_t)nord_mms * nord_mms + (int64_t)est_mms * est_mms;
    int64_t bas = 0;
    int64_t haut = 2147483647;
    int64_t r = 0;
    while (bas <= haut) {
        const int64_t mil = bas + (haut - bas) / 2;
        if (mil * mil <= carre) { r = mil; bas = mil + 1; } else { haut = mil - 1; }
    }
    return (int32_t)r;
}

/* ===========================================================================
 *  5. Arbitrage des bus — EXCLUSION MUTUELLE SUR LE BUS SPI PARTAGE
 *
 *  ⚠️ CE QUI A CHANGE LE 5 AOUT 2026. Ce paragraphe disait : « le §2 declare
 *  deux bus SPI distincts [...] SI cette hypothese est FAUSSE [...] deux
 *  transactions s'entrelacent et LES DEUX rendent des octets faux ». On posait
 *  un verrou par prudence, sur une supposition.
 *  L'HYPOTHESE EST CONFIRMEE, et la carte des bus n'etait pas celle qu'on
 *  croyait. Le partage n'est pas entre la radio et la centrale : il est entre
 *  la CENTRALE et la CARTE SD. Le verrou n'est plus une precaution.
 *
 *  --- CE QUI PARTAGE QUOI, ETABLI PAR SOURCE (§2) ------------------------
 *    bus n°1  GPIO 11/12/13   SX1262 seul                   -> DEDIE
 *    bus n°2  GPIO 35/36/37   QMI8658 (CS 34) + microSD (CS 47)  -> PARTAGE
 *
 *  Consequence n°1 : LA RADIO N'A PLUS BESOIN DE VERROU. [S2] ne place aucun
 *  autre peripherique sur 11/12/13. Le verrou que la radio prenait ici la
 *  faisait attendre la centrale pour rien, et — plus grave — mettait la radio
 *  et la centrale en competition alors qu'elles ne se genent pas. On le retire,
 *  source a l'appui. Le §2 est le seul endroit ou cette affirmation peut etre
 *  invalidee.
 *
 *  Consequence n°2 : le vrai conflit est entre le COEUR 1 (centrale, echeance
 *  dure) et le COEUR 0 (journal, ecritures longues). C'est le probleme a
 *  resoudre, et un mutex naif ne le resout PAS.
 *
 *  --- POURQUOI UN MUTEX NAIF EST INACCEPTABLE ---------------------------
 *  Une ecriture SD peut retenir le bus 40 ms. Avec `xSemaphoreTake(..., attente
 *  longue)` cote coeur 1, l'acquisition attendrait 40 ms sur une echeance de
 *  1 ms. C'est le defaut qu'on remplacerait par un autre defaut.
 *  ⚠️ Le code d'origine attendait `AIRC_ATTENTE_BUS_ACQ = 2 ms` : deja DEUX
 *  fois la periode de la boucle d'acquisition. C'etait un depassement
 *  d'echeance latent, qui ne s'est pas vu parce que rien ne prenait le verrou
 *  en face.
 *
 *  --- LA SOLUTION, ET CE QU'ELLE COUTE EXACTEMENT -----------------------
 *  Elle tient sur un fait materiel : le QMI8658 a un FIFO de 128 echantillons
 *  (qmi8658.cpp `fifo_taille_ech`), lu au franchissement d'un seuil de 64.
 *  A 4 kHz (EF-101), cela donne :
 *      128 ech / 4000 Hz = 32 ms de contenance totale
 *       64 ech / 4000 Hz = 16 ms entre le seuil de lecture et le debordement
 *
 *  ⚠️ DONC : un acces refuse au coeur 1 NE PERD AUCUN ECHANTILLON. Les
 *  echantillons restent dans le FIFO materiel et sont lus au tour suivant. La
 *  perte ne commence qu'au DEBORDEMENT du FIFO, c'est-a-dire apres 16 ms de
 *  privation continue. Confondre « acces refuse » et « echantillon perdu »
 *  serait publier un chiffre faux : les deux sont comptes SEPAREMENT.
 *
 *  D'ou les trois regles :
 *
 *   R1. LE COEUR 1 N'ATTEND JAMAIS. `xSemaphoreTake(..., 0)` — essai sans
 *       attente. Refus -> compte, et on retente dans 1 ms. Cout : au pire 1 ms
 *       de retard sur une contenance de 16 ms. Le coeur 1 ne peut donc PAS
 *       depasser son echeance a cause du bus. Demonstration close.
 *
 *   R2. LE COEUR 0 NE RETIENT JAMAIS LE BUS PLUS DE `AIRC_SPI_DETENTION_MAX_US`.
 *       Plafond fixe a 8 ms = la moitie des 16 ms de contenance. Le journal
 *       doit donc decouper ses ecritures et RENDRE le bus entre deux tranches.
 *       ⚠️ Ce plafond n'est pas affirme : il est MESURE a chaque detention, et
 *       tout depassement est compte (`s_spi_depassements`) avec son pire cas
 *       (`s_spi_detention_max_us`). Un plafond qu'on ne mesure pas est un
 *       plafond qu'on suppose.
 *
 *   R3. RIEN N'EST SILENCIEUX (ENF-306). Quatre compteurs distincts, et leur
 *       SOMME alimente `AircDiag.nb_renoncements_spi`.
 *       ⚠️ Le format de trame n'est PAS elargi : EX-02 interdit de casser le
 *       corpus de non-regression (voir airc_trames.h, defaut D9). Le detail
 *       sort par la console ; l'agregat sort par la radio et par le log.
 *
 *  --- CE QUI RESTE UNE PERTE, ET OU ON LA LIT ---------------------------
 *  Le seul vrai perdu est le debordement du FIFO. Il est compte par le pilote
 *  (`Qmi8658Diag.nb_debordements_fifo`) et il pose AIRC_Q_DEFAUT_TEMPOREL sur
 *  les echantillons concernes (qmi8658.h) — donc EF-613 est servi : la grandeur
 *  derivee porte son indicateur de validite. Il est desormais aussi publie sur
 *  la console avec le reste (`spi_publier_arbitrage`).
 *
 *  --- LE BUS WIRE, INCHANGE --------------------------------------------
 *  Le bus Wire est REELLEMENT partage : magnetometre et barometre sur le
 *  coeur 1, ecran sur le coeur 0. Une image de 128x64 represente ~24 ms d'I2C.
 *  ⚠️ Hors STAND l'ecran est eteint (CDC EF-258) : le conflit n'existe donc pas
 *  dans les etats ou la cadence du magnetometre compte.
 * ========================================================================= */

/* Verrou du bus SPI n°2 — GPIO 35/36/37, partage QMI8658 (CS 34) + SD (CS 47).
 * ⚠️ Il n'existe AUCUN verrou pour le bus n°1 (radio) : il est dedie (§2). */
static SemaphoreHandle_t s_verrou_spi  = NULL;
static SemaphoreHandle_t s_verrou_wire = NULL;
static StaticSemaphore_t s_verrou_spi_memoire;
static StaticSemaphore_t s_verrou_wire_memoire;

/* Plafond de detention du bus partage par le coeur 0, en microsecondes.
 * 8000 us = la moitie des 16 ms qui separent le seuil de lecture du FIFO de
 * son debordement. Voir R2 ci-dessus pour la derivation. */
static const uint32_t AIRC_SPI_DETENTION_MAX_US = 8000u;

/* Renoncements comptes — jamais silencieux (CDC ENF-306).
 * `s_nb_renoncements_spi` est l'AGREGAT publie dans AircDiag ; les quatre
 * suivants en donnent la ventilation, qui ne tient pas dans la trame. */
static volatile uint32_t s_nb_renoncements_spi  = 0;
static volatile uint32_t s_nb_renoncements_wire = 0;

/* Ventilation du bus SPI partage — aucune de ces quatre lignes n'est une perte
 * d'echantillon ; ce sont des evenements d'arbitrage. */
static volatile uint32_t s_spi_refus_acq        = 0;  /* coeur 1 : bus occupe, FIFO garde */
static volatile uint32_t s_spi_refus_journal    = 0;  /* coeur 0 : bus occupe, ecriture differee */
static volatile uint32_t s_spi_depassements     = 0;  /* coeur 0 : detention > plafond */
static volatile uint32_t s_spi_tronquees        = 0;  /* transaction interrompue en cours */
/* Pire detention observee du bus partage, toutes origines confondues. */
static volatile uint32_t s_spi_detention_max_us = 0;

static inline bool prendre(SemaphoreHandle_t verrou, TickType_t attente)
{
    if (verrou == NULL) { return true; }
    return xSemaphoreTake(verrou, attente) == pdTRUE;
}

static inline void rendre(SemaphoreHandle_t verrou)
{
    if (verrou != NULL) { (void)xSemaphoreGive(verrou); }
}

/* Incremente l'agregat sans jamais reboucler a zero : un compteur qui reboucle
 * transforme « 4 milliards d'incidents » en « 3 incidents ». */
static inline void spi_compter_agregat(void)
{
    if (s_nb_renoncements_spi < 0xFFFFFFFFu) { s_nb_renoncements_spi++; }
}

static inline void spi_compter_sous(volatile uint32_t* sous)
{
    if (*sous < 0xFFFFFFFFu) { (*sous)++; }
    spi_compter_agregat();
}

/* --- R1 : essai SANS ATTENTE, pour le coeur 1 uniquement -------------------
 * Rend true si le bus est pris. Rend false immediatement sinon — jamais de
 * blocage, jamais de depassement d'echeance imputable au bus. */
static inline bool spi_essayer_coeur1(void)
{
    if (s_verrou_spi == NULL) { return true; }
    if (xSemaphoreTake(s_verrou_spi, 0) == pdTRUE) { return true; }
    spi_compter_sous(&s_spi_refus_acq);
    return false;
}

/* --- R2 : prise ATTENDUE mais DETENTION MESUREE, pour le coeur 0 -----------
 *
 * ⚠️ POURQUOI LE COEUR 0 ATTEND SANS LIMITE ALORS QUE LE COEUR 1 N'ATTEND PAS.
 * Ce n'est pas une inegalite de traitement, c'est la seule dissymetrie qui
 * rende le systeme correct :
 *   - le coeur 1 a une echeance dure et un FIFO materiel qui le couvre : il
 *     peut donc renoncer sans rien perdre ;
 *   - le coeur 0 n'a pas d'echeance dure, et il n'a AUCUN filet : s'il
 *     renoncait, l'appelant devrait soit perdre des octets, soit toucher le
 *     bus sans verrou. Or l'interface du journal
 *     (`ConfigJournal::prendre_bus`, journal.h) rend `void` : elle n'a
 *     structurellement aucun moyen de signaler un refus. Rendre la main sans
 *     avoir le verrou ferait ecrire le journal PENDANT une lecture de la
 *     centrale — precisement le defaut a fermer.
 * Le coeur 0 attend donc, et ce qu'il attend est au pire une lecture de FIFO
 * (~130 us a 10 MHz pour 128 echantillons de 12 octets). C'est negligeable.
 *
 * Ce qui est BORNE et MESURE, c'est l'inverse : la duree pendant laquelle le
 * coeur 0 RETIENT le bus. C'est elle qui peut faire deborder le FIFO. */

/* Instant de prise du verrou par le detenteur courant.
 * ⚠️ POURQUOI UN SIMPLE STATIQUE SUFFIT, ET CE QUE CA SUPPOSE. Cette variable
 * n'est ecrite qu'entre un `journal_prendre_bus()` reussi et le
 * `journal_rendre_bus()` correspondant — c'est-a-dire VERROU EN MAIN. Le mutex
 * garantit donc qu'un seul appelant l'ecrit a la fois ; aucun entrelacement
 * n'est possible, quel que soit le nombre d'appelants.
 * Les appelants sont : setup() (monotache, avant toute creation de tache) et
 * ensuite la seule tache journal, sur le coeur 0 (ENF-102). */
static volatile uint64_t s_spi_journal_debut_us = 0;
/* Pire attente subie par le coeur 0 avant d'obtenir le bus — publiee. */
static volatile uint32_t s_spi_attente_journal_max_us = 0;

/* ⚠️ LE COMPTEUR DISAIT COMBIEN, JAMAIS QUI — et ca a coute une chasse.
 * `detention_max = 17,25 s` n'accusait personne : il a fallu chronometrer les
 * candidats un par un pour trouver le parcours de table d'allocation, puis
 * recommencer parce qu'un SECOND appelant faisait la meme chose ailleurs. Un
 * compteur qui mesure sans designer oblige a redecouvrir sa cause a chaque
 * fois. L'etiquette est donc portee par le verrou lui-meme, et publiee avec
 * le maximum : le prochain depassement dira son nom tout seul. */
static const char* s_spi_etiquette_courante = "?";
static const char* s_spi_etiquette_max      = "-";
/* Detention maximale du DEMARRAGE, figee quand les taches partent. Monotache
   jusque-la : elle ne peut avoir fait perdre aucun echantillon. Conservee et
   imprimee a part, jamais effacee — cacher un chiffre genant serait le defaut
   inverse de celui qu'on corrige. */
static uint32_t    s_spi_detention_boot_us  = 0u;
static const char* s_spi_etiquette_boot     = "-";
static uint32_t    s_spi_depassements_boot  = 0u;

static void journal_prendre_bus_nomme(const char* etiquette);

static void journal_prendre_bus(void)
{
    journal_prendre_bus_nomme("(anonyme)");
}

static void journal_prendre_bus_nomme(const char* etiquette)
{
    s_spi_etiquette_courante = (etiquette != NULL) ? etiquette : "?";
    const uint64_t t0 = (uint64_t)esp_timer_get_time();
    (void)prendre(s_verrou_spi, portMAX_DELAY);
    const uint64_t t1 = (uint64_t)esp_timer_get_time();
    const uint32_t attente = (t1 > t0) ? (uint32_t)(t1 - t0) : 0u;
    if (attente > s_spi_attente_journal_max_us) {
        s_spi_attente_journal_max_us = attente;
    }
    /* ⚠️ Une attente du coeur 0 superieure au plafond de detention signale que
     * QUELQU'UN retient le bus trop longtemps en face. On la compte : c'est le
     * symetrique de s_spi_depassements, vu de l'autre bout. */
    if (attente > AIRC_SPI_DETENTION_MAX_US) {
        spi_compter_sous(&s_spi_refus_journal);
    }
    s_spi_journal_debut_us = t1;
}

static void journal_rendre_bus(void)
{
    const uint64_t fin = (uint64_t)esp_timer_get_time();
    const uint64_t debut = s_spi_journal_debut_us;
    const uint32_t duree = (fin > debut) ? (uint32_t)(fin - debut) : 0u;
    if (duree > s_spi_detention_max_us) {
        s_spi_detention_max_us = duree;
        s_spi_etiquette_max    = s_spi_etiquette_courante;
    }
    if (duree > AIRC_SPI_DETENTION_MAX_US) {
        /* ⚠️ Le plafond a ete franchi : le FIFO de la centrale a mange dans sa
         * reserve de 16 ms. On ne corrige rien ici — on le DIT, c'est tout ce
         * qu'un compteur doit faire. La correction est le decoupage des
         * ecritures cote journal (JOURNAL_BLOCS_MAX_PAR_SERVICE). */
        spi_compter_sous(&s_spi_depassements);
    }
    rendre(s_verrou_spi);
}

/* Transaction interrompue avant son terme — octets potentiellement faux des
 * DEUX cotes du bus. A appeler par tout chemin qui abandonne un echange SPI
 * commence. Ne corrige rien : compte, pour que le silence cesse. */
static inline void spi_compter_troncature(void)
{
    spi_compter_sous(&s_spi_tronquees);
}

/* ⚠️ RETIRE — les rappels `radio_prendre_bus` / `radio_rendre_bus` prenaient
 * `s_verrou_spi`. Le bus de la radio (11/12/13) est DEDIE d'apres [S2] : ce
 * verrou etait a la fois inutile et nuisible, puisqu'il mettait la radio en
 * competition avec l'acquisition sur un bus qu'elles ne partagent pas.
 * `RadioMateriel::prendre_bus` accepte NULL (radio.cpp) : on ne l'installe
 * plus. Si un jour une source montre que 11/12/13 sont partages, c'est ICI
 * qu'il faut les remettre — et le §2 devra le dire d'abord. */

/* ===========================================================================
 *  6. Objets — TOUS statiques. CDC ENF-101 : aucune allocation dynamique.
 * ========================================================================= */

/* Bus n°1 — radio seule, GPIO 11/12/13. Dedie ([S2] §2), sans verrou. */
static SPIClass s_spi_radio(FSPI);
/* Bus n°2 — QMI8658 (CS 34) ET microSD (CS 47), GPIO 35/36/37.
 * ⚠️ UN SEUL objet SPIClass pour DEUX peripheriques : c'est le cablage qui
 * l'impose, pas un choix. Deux SPIClass sur les memes broches piloteraient la
 * meme horloge depuis deux controleurs. Tout acces passe par s_verrou_spi. */
static SPIClass s_spi_partage(HSPI);

/* Carte microSD — SPI, sur le bus n°2 ci-dessus. Possedee ICI et non par le
 * journal : c'est ce fichier qui possede le bus, donc c'est lui qui monte la
 * carte, et la configuration du vehicule est lue dessus AVANT que le journal
 * n'existe (§10). Le journal la recoit par reference (journal.h). */
static SdFs s_carte_sd;

/* --- pilotes de capteurs -------------------------------------------------- */
static Qmi8658 s_imu;
static Qmc6310 s_mag;
static Bme280  s_baro;
static Axp2101 s_pmu;
static airc::GnssUbx s_gnss;

/* --- noyau de bord -------------------------------------------------------- */
static airc::Tampon            s_tampon;
static airc::SequenceurTrames  s_sequenceur;
static airc::CompteursSources  s_compteurs;
static airc::Journal           s_journal;

static Etats      s_etats;
static Detections s_detections;

/* --- configuration -------------------------------------------------------- */
static ConfigVehicule s_cfg;
static ConfigTerrain  s_terrain;
static RapportConfig  s_rapport_cfg;
static RapportConfig  s_rapport_terrain;
static uint32_t       s_blocage_cfg     = 0;
static uint32_t       s_blocage_terrain = 0;

/* ---------------------------------------------------------------------------
 *  Publication de l'arbitrage du bus SPI partage — §5 R3, CDC ENF-306
 *
 *  ⚠️ CE QUE CETTE FONCTION EXISTE POUR EMPECHER. L'audit de phase 0 disait :
 *  « deux transactions s'entrelacent et les DEUX rendent des octets faux SANS
 *  AUCUN COMPTEUR ». Le compteur manquait ; le voici, et il est VENTILE parce
 *  qu'un nombre unique melangerait quatre evenements de gravites differentes.
 *
 *  ⚠️ LA DISTINCTION QUI COMPTE, et qu'il ne faut jamais aplatir :
 *    refus     = acces differe. AUCUN echantillon perdu, le FIFO les garde.
 *    debordement = echantillons REELLEMENT perdus.
 *  Publier les refus comme des pertes gonflerait le chiffre ; publier les
 *  debordements comme des refus le minimiserait. Les deux sont des valeurs
 *  fausses d'apparence juste. On les sort separement, avec leur unite.
 *
 *  N'ecrit QUE si quelque chose a bouge : une ligne identique repetee a 1 Hz
 *  noie la seule qui porte une information.
 * ------------------------------------------------------------------------- */
static void spi_publier_arbitrage(void)
{
    static uint32_t vu_refus_acq   = 0xFFFFFFFFu;
    static uint32_t vu_refus_jrn   = 0xFFFFFFFFu;
    static uint32_t vu_depass      = 0xFFFFFFFFu;
    static uint32_t vu_tronq       = 0xFFFFFFFFu;
    static uint32_t vu_debord      = 0xFFFFFFFFu;

    const uint32_t refus_acq = s_spi_refus_acq;
    const uint32_t refus_jrn = s_spi_refus_journal;
    const uint32_t depass    = s_spi_depassements;
    const uint32_t tronq     = s_spi_tronquees;

    /* Le SEUL compteur de PERTE reelle. Il vient du pilote, qui est le seul a
     * savoir que le FIFO a deborde. Il n'etait publie NULLE PART avant ce
     * lot : compte dans la RAM, invisible depuis l'exterieur. */
    const Qmi8658Diag* qd = qmi8658_diag(&s_imu);
    const uint32_t debord = (qd != NULL) ? qd->nb_debordements_fifo : 0u;

    if (refus_acq == vu_refus_acq && refus_jrn == vu_refus_jrn
        && depass == vu_depass && tronq == vu_tronq && debord == vu_debord) {
        return;
    }
    vu_refus_acq = refus_acq; vu_refus_jrn = refus_jrn;
    vu_depass = depass; vu_tronq = tronq; vu_debord = debord;

    Serial.printf(
        "[spi2] refus_acq=%lu (0 ech perdu, FIFO) refus_jrn=%lu "
        "depassements=%lu tronquees=%lu | detention_max=%lu us "
        "(plafond %lu) PAR [%s] | attente_jrn_max=%lu us | "
        "DEBORDEMENTS_FIFO=%lu (= ECHANTILLONS PERDUS)"
        " | demarrage (monotache, sans perte possible) : %lu us PAR [%s], "
        "%lu depassement(s)\n",
        (unsigned long)refus_acq, (unsigned long)refus_jrn,
        (unsigned long)depass, (unsigned long)tronq,
        (unsigned long)s_spi_detention_max_us,
        (unsigned long)AIRC_SPI_DETENTION_MAX_US,
        s_spi_etiquette_max,
        (unsigned long)s_spi_attente_journal_max_us,
        (unsigned long)debord,
        (unsigned long)s_spi_detention_boot_us, s_spi_etiquette_boot,
        (unsigned long)s_spi_depassements_boot);
}

/* ---------------------------------------------------------------------------
 *  Publication du tas — mandat "memoire observable" du 6 aout 2026, CDC
 *  ENF-306.
 *
 *  ⚠️ CE QUE CETTE FONCTION EXISTE POUR EMPECHER. MEM-AUDIT (lecture seule,
 *  meme date) a etabli par graphe d'appels et desassemblage qu'AUCUNE fuite
 *  n'est atteignable en regime permanent — mais aussi, dans le meme rapport,
 *  que « le firmware NE MESURE PAS SON TAS » : zero appel a
 *  getFreeHeap/heap_caps_get_free_size dans tout le depot avant ce lot. Une
 *  preuve de CONSTRUCTION (chaque malloc atteignable est apparie a un free
 *  dans la meme fonction) n'est pas une preuve d'OBSERVATION — et on ne
 *  pourrait pas voir une fuite meme si elle existait. Ceci est l'observation.
 *
 *  QUATRE GRANDEURS — reprises telles quelles de MEM-AUDIT (§"non_fait",
 *  point 2), chacune repond a une question differente :
 *    libre    = tas interne libre MAINTENANT (esp_get_free_heap_size).
 *    min      = le CREUX historique (esp_get_minimum_free_heap_size) : il
 *               survit a un pic manque entre deux echantillons a 1 Hz.
 *    bloc_max = le plus GROS bloc encore allouable (heap_caps_get_largest_
 *               free_block, MALLOC_CAP_INTERNAL).
 *    psram    = tas PSRAM libre (heap_caps_get_free_size, MALLOC_CAP_SPIRAM)
 *               — la seule allocation de NOTRE code (tampon.cpp, 4 Mio) y
 *               vit ; elle doit rester PLATE apres le boot.
 *  ⚠️ C'EST LE COUPLE (libre, bloc_max) QUI DISTINGUE LES DEUX DIAGNOSTICS :
 *  libre baisse et bloc_max baisse pareil => FUITE. libre stable pendant que
 *  bloc_max baisse tout seul => FRAGMENTATION SANS FUITE. Publier libre sans
 *  bloc_max ne les separerait pas — c'est pour cela que les quatre sortent
 *  ensemble, sur la meme ligne, jamais une seule au choix.
 *
 *  N'ecrit QUE si quelque chose a bouge (meme convention que
 *  `spi_publier_arbitrage` juste au-dessus) : sur une heure a l'arret complet
 *  cela fait UNE ligne, pas 3600 — et c'est justement ce qui rend une fuite
 *  lente VISIBLE : elle bouge, elle, a (presque) chaque echantillon, la ou
 *  un systeme sain reste silencieux. C'est la preuve de tendance demandee
 *  par le mandat : chaque ligne capturee porte un couple (t, libre) qu'on peut
 *  aligner sur une heure de capture et regarder decroitre, ou pas. */
static void tas_publier_diagnostic(void)
{
    static uint32_t vu_libre    = 0xFFFFFFFFu;
    static uint32_t vu_min      = 0xFFFFFFFFu;
    static uint32_t vu_bloc_max = 0xFFFFFFFFu;
    static uint32_t vu_psram    = 0xFFFFFFFFu;
    static bool     s_alerte_dite = false;

    const uint32_t libre    = esp_get_free_heap_size();
    const uint32_t min_hist = esp_get_minimum_free_heap_size();
    const uint32_t bloc_max =
        (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    const uint32_t psram    =
        (uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);

    if (libre != vu_libre || min_hist != vu_min
        || bloc_max != vu_bloc_max || psram != vu_psram) {
        vu_libre = libre; vu_min = min_hist;
        vu_bloc_max = bloc_max; vu_psram = psram;
        /* ⚠️ "frag", pas "bloc_max" : au pire (quatre valeurs a sept
         * chiffres, plus large que ce que ce silicium peut jamais rendre),
         * cette ligne fait exactement 63 caracteres — la borne de
         * `Print::printf` avant qu'il n'aille lui-meme chercher un malloc
         * (MEM-AUDIT, point 5). Une mesure de tas qui allouerait pour se
         * publier serait absurde. */
        Serial.printf("[tas] libre=%luo min=%luo frag=%luo psram=%luo\n",
                      (unsigned long)libre, (unsigned long)min_hist,
                      (unsigned long)bloc_max, (unsigned long)psram);
    }

    /* ⚠️ SEUIL D'ALERTE — CDC ENF-306 : un tas qui descend sous le plancher
     * est un DEFAUT ANNONCE, pas un silence. Dit UNE FOIS au franchissement
     * (la ligne ci-dessus continue de porter la valeur exacte a chaque
     * changement) ; redit si le tas remonte puis redescend, comme un
     * evenement distinct. */
    if (libre < AIRC_TAS_PLANCHER_ALERTE_O) {
        if (!s_alerte_dite) {
            s_alerte_dite = true;
            Serial.printf(
                "[tas] ALERTE : libre=%luo sous le plancher %luo — "
                "fuite ou fragmentation possible\n",
                (unsigned long)libre, (unsigned long)AIRC_TAS_PLANCHER_ALERTE_O);
        }
    } else {
        s_alerte_dite = false;
    }
}

/* --- auto-test ------------------------------------------------------------ */
static AutotestResultat  s_autotest;
static AutotestPlateforme s_plateforme;

/* --- radio ---------------------------------------------------------------- */
static BrochageRadio           s_rf_brochage;
static ParametresMaterielRadio s_rf_materiel;
static TableProfilsLoRa        s_rf_profils;
static ConfigRadio             s_rf_config;
/* Construits dans setup(), quand la configuration est connue : ni l'un ni
 * l'autre n'a de constructeur par defaut. Placement statique, aucune
 * allocation — on construit DANS une zone de memoire deja reservee. */
static uint8_t s_rf_phy_memoire[sizeof(RadioLoRaSX1262)]
    __attribute__((aligned(alignof(RadioLoRaSX1262))));
static uint8_t s_rf_gest_memoire[sizeof(GestionnaireRadio)]
    __attribute__((aligned(alignof(GestionnaireRadio))));
static RadioLoRaSX1262  *s_rf_phy  = NULL;
static GestionnaireRadio *s_rf     = NULL;

/* --- ecran ---------------------------------------------------------------- */
/* Variante « _F_ » : le tampon d'image est un MEMBRE de l'objet. Aucune
 * allocation dynamique (CDC ENF-101). */
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C
    s_oled(U8G2_R0, U8X8_PIN_NONE, AIRC_BR_I2C_SCL, AIRC_BR_I2C_SDA);
static bool s_oled_presente = false;
static bool s_oled_allume   = false;
/* Demande de recopie de l'ecran sur la console (commande 'o'). */
static bool s_oled_recopier = false;

/* --- etat du demarrage ---------------------------------------------------- */
static bool s_sd_montee     = false;
static uint64_t s_sd_total_o = 0;         /* releve une fois : 0 = inconnu */
static bool s_gnss_present  = false;
static bool s_modele_dyn_confirme = false; /* CDC EF-104, relu au demarrage */
static bool s_ancrage_utc   = false;
static uint64_t s_utc_demarrage_us = 0;   /* 0 = aucun ancrage : on n'invente pas */

/* ===========================================================================
 *  7. Ce que les deux coeurs se disent
 *
 *  Deux structures, un verrou tournant chacune, des copies de quelques dizaines
 *  d'octets. Pas de file : ces valeurs n'ont pas d'historique, seule la plus
 *  fraiche a un sens. Un `portMUX_TYPE` et non un mutex : la section critique
 *  dure quelques centaines de nanosecondes et doit pouvoir etre prise depuis le
 *  coeur 1 sans jamais ceder le processeur.
 * ========================================================================= */

static portMUX_TYPE s_mux_vers_e1 = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE s_mux_vers_e2 = portMUX_INITIALIZER_UNLOCKED;

/* --- coeur 0 -> coeur 1 --------------------------------------------------- */
struct VersAcquisition {
    uint8_t      etat;              /* EtatSysteme */
    EtatMateriel materiel;
    bool         materiel_neuf;

    /* Trame d'etat systeme COMPOSEE par le superviseur — qui seul connait la
     * tension, l'etat et les marges de pile — et PUBLIEE par le coeur 1, qui
     * est l'unique producteur du tampon. */
    AircSys      sys;
    bool         sys_neuf;

    /* Compteurs de renoncement, de perte et de refus — CDC ENF-306, defaut D9.
     *
     * ⚠️ Meme chemin que `sys`, et pour la meme raison : le superviseur est le
     * seul a voir a la fois les compteurs du coeur 1 et ceux de la radio, mais
     * le coeur 1 est l'UNIQUE producteur du tampon. Il compose, l'autre publie.
     *
     * ⚠️ Ces compteurs etaient increments depuis l'origine et LUS PAR PERSONNE :
     * ils mouraient en RAM a chaque redemarrage (defaut D9). Ils partent
     * desormais dans une trame AIRC_T_DIAG — un type A EUX, pas un champ de
     * plus dans le pied de run, dont la charge est gelee (EX-02). */
    AircDiag     diag;
    bool         diag_neuf;
};
static VersAcquisition s_vers_e1;

/* --- coeur 1 -> coeur 0 --------------------------------------------------- */
struct VersSuperviseur {
    /* GNSS */
    bool     fix_connu;
    int32_t  latitude_udeg;
    int32_t  longitude_udeg;
    int32_t  vitesse_sol_mms;
    uint8_t  nb_satellites;
    uint8_t  type_fix;
    uint16_t drapeaux_gnss;
    uint64_t t_fix_us;

    /* inertiel */
    bool     mouvement;             /* franchissement du seuil de reveil */
    int32_t  accel_long_mg;

    /* environnement */
    bool     env_connu;
    int32_t  pression_pa;
    int16_t  temperature_cdeg;
    uint16_t humidite_pmille;

    /* Instantane pousse par le SUPERVISEUR pour la tache radio. Il est ici, et
       non lu directement dans `s_etats`, parce que la tache radio et la tache
       de supervision ne sont pas la meme : lire une structure d'etat pendant
       qu'une autre tache la met a jour rendrait une tension et un courant qui
       ne datent pas du meme instant. */
    uint8_t  etat_systeme;
    uint16_t tension_mv;
    int16_t  courant_ma;
    uint8_t  autonomie_pct;
    bool     autonomie_valide;

    /* comptabilite */
    uint32_t nb_evenements_emis;
    uint32_t nb_evenements_perdus;
    uint32_t nb_dt_aberrants;
    /* ⚠️ Defaut D8. Union des drapeaux sur une FENETRE GLISSANTE BORNEE (entre
       une et deux fois AIRC_PERIODE_SYS_US), jamais un cumul depuis le
       demarrage. Un drapeau leve retombe ; sans cela le canal d'alerte serait
       un voyant toujours allume, allume par le premier tour sans fix.
       Voir la bascule de fenetre dans `tache_acquisition`. */
    uint16_t drapeaux_qualite;
    uint8_t  charge_cpu_pct;
    uint16_t marge_pile_pmille;
    bool     gnss_muet;
};
static VersSuperviseur s_vers_e2;

/* File des evenements NES SUR LE COEUR 0 et publies PAR LE COEUR 1.
 * Voir l'avertissement « PRODUCTEUR UNIQUE » en tete de fichier. */
static const uint8_t AIRC_FILE_EVT_E2_PROFONDEUR = 8u;
static QueueHandle_t s_file_evt_e2 = NULL;
static StaticQueue_t s_file_evt_e2_memoire;
static uint8_t s_file_evt_e2_stockage[AIRC_FILE_EVT_E2_PROFONDEUR
                                      * sizeof(DetectionEvenement)];
static volatile uint32_t s_nb_evt_e2_perdus = 0;

static void deposer_evenement_e2(uint8_t type, uint8_t gravite,
                                 int32_t a, int32_t b, int32_t seuil,
                                 uint64_t maintenant_us)
{
    DetectionEvenement e;
    memset(&e, 0, sizeof e);
    e.horodatage_us    = maintenant_us;
    e.type             = type;
    e.gravite          = gravite;
    e.drapeaux_qualite = AIRC_Q_OK;
    e.valeur_a         = a;
    e.valeur_b         = b;
    e.seuil            = seuil;

    if (s_file_evt_e2 == NULL || xQueueSend(s_file_evt_e2, &e, 0) != pdTRUE) {
        if (s_nb_evt_e2_perdus < 0xFFFFFFFFu) { s_nb_evt_e2_perdus++; }
    }
}

/* Le rappel d'annonce du journal (journal.h, RappelAnnonce). Il tourne sur le
 * coeur 0 : il ne publie donc pas lui-meme, il depose. */
static void annonce_journal(const AircEvenement& evenement, void* contexte)
{
    (void)contexte;
    deposer_evenement_e2(evenement.type, evenement.gravite,
                         evenement.valeur_a, evenement.valeur_b,
                         evenement.seuil, horloge_us());
}

/* ===========================================================================
 *  7 bis. LE JOURNAL EST MONO TACHE — file de demandes et etat publie
 *
 *  ⚠️ LE DEFAUT QUE CE BLOC SUPPRIME (D1).
 *  `journal.h` declare en toutes lettres que le journal est mono tache par
 *  construction, et il l'est REELLEMENT depuis ce bloc : `airc_log` (prio 8)
 *  est la seule tache qui touche `s_journal`. `airc_sup` (prio 5) l'appelait
 *  aussi — ouvrir, fermer, tension, supervision, statistiques — et `airc_log`
 *  la preempte a tout instant. Trois consequences, toutes SILENCIEUSES :
 *    a) la vidange finale du run pouvait ecrire ZERO octet (jusqu'a ~4 s de
 *       fin de run perdues) pendant que le pied declarait la fin normale ;
 *    b) LE PIED DE RUN pouvait etre remplace par un battement — un run ferme
 *       proprement devenait indiscernable d'une coupure d'alimentation ;
 *    c) le meme bloc du tampon pouvait etre reserve deux fois, injectant des
 *       echantillons DUPLIQUES et bien horodates dans les integrations.
 *
 *  ⚠️ POURQUOI UNE FILE ET NON UN MUTEX — le choix est motive, pas expedient.
 *  Un mutex dans chaque methode publique de `Journal` aurait ete plus court.
 *  Mais `Journal::fermer_run` bloque de 5 a 40 ms par bloc SD et jusqu'a
 *  plusieurs SECONDES au total. Le mutex serait alors pris par `airc_sup`
 *  (prio 5) pendant que `airc_log` (prio 8) le detient : inversion de priorite
 *  au coeur du chemin ENF-308, celui qui sauve la fin du run sur batterie
 *  faible. Pire, le rearmement du chien de garde de D7 rearmerait alors la
 *  mauvaise tache — celle qui attend, pas celle qui ecrit. La file, elle :
 *    - respecte le contrat DEJA ECRIT dans `journal.h`, au lieu de le
 *      contredire par un verrou qui le rendrait faux ;
 *    - laisse `airc_sup` non bloquante (depot en zero attente) ;
 *    - suit la discipline deja retenue dans ce fichier pour la radio ;
 *    - supprime (c) sans avoir a raisonner sur le tampon : `reserver_bloc`
 *      n'a plus qu'un seul appelant possible.
 *
 *  ⚠️ AUCUN DEPOT N'EST SILENCIEUX (ENF-306). Une file pleine est comptee ET
 *  annoncee. Une demande de fermeture perdue serait exactement le defaut que
 *  ce bloc corrige : elle est donc REJOUEE au cycle suivant tant qu'elle n'a
 *  pas ete acceptee (voir `fermeture_demandee` dans `tache_supervision`).
 * ========================================================================= */

enum class DemandeJournal : uint8_t {
    OUVRIR_RUN  = 1u,
    FERMER_RUN  = 2u,
    TENSION     = 3u,
    SUPERVISION = 4u
};

struct MessageJournal {
    DemandeJournal      type;
    uint64_t            horodatage_us;

    /* OUVRIR_RUN */
    AircEnteteRun       entete;
    AircIncert          incert;   /* CDC EF-613 */
    airc::HorodatageRtc rtc;

    /* FERMER_RUN */
    bool                fin_normale;

    /* TENSION */
    uint16_t            tension_mv;

    /* SUPERVISION */
    uint16_t            drapeaux_qualite;
    uint8_t             etat_systeme;
    uint8_t             charge_cpu_pct;
};

/* Profondeur 8 : les demandes periodiques (tension, supervision) arrivent a
 * 1 Hz et la file est videe a 200 Hz. Huit places couvrent donc une ecriture
 * SD longue sans deborder, et le debordement reste annonce s'il survient. */
static const uint8_t AIRC_FILE_JOURNAL_PROFONDEUR = 8u;
static QueueHandle_t s_file_journal = NULL;
static StaticQueue_t s_file_journal_memoire;
static uint8_t s_file_journal_stockage[AIRC_FILE_JOURNAL_PROFONDEUR
                                       * sizeof(MessageJournal)];
static volatile uint32_t s_nb_demandes_journal_perdues = 0;
static bool s_demande_journal_perdue_annoncee = false;

/* Instantane de l'etat du journal, PUBLIE par `airc_log` et lu par tout le
 * reste. Sans lui, `airc_sup` devrait interroger `s_journal` — c'est-a-dire
 * refaire exactement ce que ce bloc supprime. `lire_stats` copie 60 o : une
 * lecture non protegee rendrait un instantane dechire, ou tel compteur date
 * d'avant l'ecriture et tel autre d'apres. */
struct JournalPublie {
    uint8_t            etat;     /* airc::EtatJournal   */
    uint8_t            defaut;   /* airc::DefautJournal */
    airc::StatsJournal stats;
};
static portMUX_TYPE  s_mux_journal = portMUX_INITIALIZER_UNLOCKED;
static JournalPublie s_journal_publie = {
    (uint8_t)airc::EtatJournal::INACTIF, (uint8_t)airc::DefautJournal::AUCUN, {}
};

static void lire_journal_publie(JournalPublie* sortie)
{
    portENTER_CRITICAL(&s_mux_journal);
    *sortie = s_journal_publie;
    portEXIT_CRITICAL(&s_mux_journal);
}

static airc::EtatJournal journal_etat_publie()
{
    portENTER_CRITICAL(&s_mux_journal);
    const uint8_t e = s_journal_publie.etat;
    portEXIT_CRITICAL(&s_mux_journal);
    return (airc::EtatJournal)e;
}

/* ⚠️ Rend true si la demande a ete ACCEPTEE. L'appelant qui perd une demande
 * critique doit la rejouer : ce retour n'est pas decoratif. */
static bool demander_journal(const MessageJournal& demande)
{
    if (s_file_journal != NULL
        && xQueueSend(s_file_journal, &demande, 0) == pdTRUE) {
        s_demande_journal_perdue_annoncee = false;
        return true;
    }
    if (s_nb_demandes_journal_perdues < 0xFFFFFFFFu) {
        s_nb_demandes_journal_perdues++;
    }
    /* ENF-306 : annonce, jamais silence. Une seule annonce par episode : la
       file ne deborde que si le journal est bloque, et repeter l'annonce a
       50 Hz noierait la cause sous ses propres repetitions. */
    if (!s_demande_journal_perdue_annoncee) {
        s_demande_journal_perdue_annoncee = true;
        deposer_evenement_e2((uint8_t)AIRC_EVT_DEFAUT_SYS, 3 /* warning */,
                             (int32_t)demande.type,
                             (int32_t)s_nb_demandes_journal_perdues,
                             (int32_t)AIRC_FILE_JOURNAL_PROFONDEUR,
                             demande.horodatage_us);
    }
    return false;
}

/* ===========================================================================
 *  8. Ecran de bord — CDC R09, EF-258
 * ========================================================================= */

static void oled_effacer_impl(void* ctx)
{
    (void)ctx;
    if (!s_oled_presente) { return; }
    if (!prendre(s_verrou_wire, portMAX_DELAY)) { return; }
    s_oled.clearBuffer();
    rendre(s_verrou_wire);
}

static void oled_ligne_impl(void* ctx, uint8_t ligne, const char* texte)
{
    (void)ctx;
    if (!s_oled_presente || texte == NULL || ligne >= AUTOTEST_OLED_LIGNES) {
        return;
    }
    if (!prendre(s_verrou_wire, portMAX_DELAY)) { return; }
    /* Police 5x7, 6 lignes de 10 px : la garde sous la ligne de base laisse
     * passer les jambages (p, g, y). Voir AUTOTEST_OLED_LIGNES. */
    s_oled.setFont(u8g2_font_5x7_tf);

    /* ⚠️ EFFACER LA LIGNE AVANT D'ECRIRE — corrige le 1er septembre 2026.
     * `drawStr` PEINT LES PIXELS DU TEXTE ET NE TOUCHE PAS AU FOND. Ecrire
     * « A02 QMI8658 OK » par-dessus « A02 QMI8658 ABSENT » laissait donc la
     * queue de l'ancien texte a l'ecran : on lisait « A02 QMI8658 OKENT ».
     * C'est la source des caracteres parasites pendant l'auto-test, ou chaque
     * ligne est justement reecrite quand son verdict change.
     * `oled_ecran` n'avait pas ce defaut parce qu'il repart d'un
     * `clearBuffer()` a chaque image ; celui-ci ecrit ligne par ligne dans un
     * tampon persistant, et doit donc nettoyer lui-meme ce qu'il remplace.
     * La boite couvre toute la largeur et la hauteur d'interligne, jambages
     * compris : de (base - 8) a (base + 1). */
    const int base = (int)(AUTOTEST_OLED_BASE0 + AUTOTEST_OLED_HAUTEUR * ligne);
    s_oled.setDrawColor(0);
    s_oled.drawBox(0, base - 8, 128, AUTOTEST_OLED_HAUTEUR);
    s_oled.setDrawColor(1);

    s_oled.drawStr(0, base, texte);
    s_oled.sendBuffer();
    rendre(s_verrou_wire);
}

/* Compose un ecran complet en une seule transaction I2C : jusqu'a SIX
 * `drawStr` (AUTOTEST_OLED_LIGNES) puis un seul `sendBuffer`. ⚠️ Ce
 * commentaire disait « huit » — reliquat de l'ecran a huit lignes d'avant le
 * 6 aout, deja corrige partout ailleurs. Six envois separes couteraient six
 * fois 24 ms. */
static void oled_ecran(const char lignes[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1],
                       uint8_t nb)
{
    if (!s_oled_presente || !s_oled_allume) { return; }
    if (!prendre(s_verrou_wire, portMAX_DELAY)) { return; }

    /* ⚠️ MISE EN PAGE CENTREE ET SANS TROU — 1er septembre 2026.
     *
     * L'ancienne version posait les six lignes a des ordonnees FIXES, quelle
     * que soit leur contenu. Deux defauts visibles a l'oeil :
     *
     *  1. UN TROU AU MILIEU. La ligne 4 ne porte un texte que s'il y a un
     *     blocage de configuration ou un refus d'armement. Quand tout va bien
     *     — c'est-a-dire dans le cas NOMINAL — elle est vide, et l'ecran
     *     affichait une bande noire entre la ligne SD et la ligne radio.
     *  2. UN BAS PERDU. Six lignes de 10 px posees a partir de la ligne de
     *     base 10 occupent 2..62 px sur 64 : le contenu etait colle en haut,
     *     avec un liset residuel en bas.
     *
     * On compacte donc les lignes non vides, puis on centre le bloc obtenu
     * dans les deux sens. L'alignement a gauche des colonnes est PRESERVE a
     * l'interieur du bloc : les chiffres restent alignes d'une ligne a
     * l'autre, ce qui est le seul alignement qui compte sur un ecran de
     * donnees. C'est le bloc entier qui est centre, pas chaque ligne.
     *
     * ⚠️ La COMPOSITION du texte n'est pas touchee : elle vit dans
     * `ecran_bord.cpp`, fonction pure couverte par 92 verifications. Seule la
     * MISE EN PAGE change, et elle est du ressort de ce fichier-ci. */
    s_oled.clearBuffer();
    s_oled.setFont(u8g2_font_5x7_tf);

    const char* utiles[AUTOTEST_OLED_LIGNES];
    uint8_t     nb_utiles = 0u;
    int         largeur_max = 0;
    for (uint8_t i = 0; i < nb && i < AUTOTEST_OLED_LIGNES; ++i) {
        if (lignes[i][0] == '\0') { continue; }   /* le trou disparait ici */
        utiles[nb_utiles++] = lignes[i];
        const int l = (int)s_oled.getStrWidth(lignes[i]);
        if (l > largeur_max) { largeur_max = l; }
    }

    if (nb_utiles > 0u) {
        /* Hauteur du bloc : (n-1) interlignes + une hauteur de glyphe
           (7 px au-dessus de la ligne de base, 2 px de jambage en dessous). */
        const int hauteur = (int)(nb_utiles - 1u) * (int)AUTOTEST_OLED_HAUTEUR + 9;
        int y0 = (64 - hauteur) / 2 + 7;          /* premiere ligne de base */
        if (y0 < 7) { y0 = 7; }
        int x0 = (128 - largeur_max) / 2;
        if (x0 < 0) { x0 = 0; }
        for (uint8_t i = 0u; i < nb_utiles; ++i) {
            s_oled.drawStr(x0, y0 + (int)i * (int)AUTOTEST_OLED_HAUTEUR,
                           utiles[i]);
        }
    }

    s_oled.sendBuffer();
    rendre(s_verrou_wire);
}

static void oled_eteindre(void)
{
    if (!s_oled_presente || !s_oled_allume) { return; }
    if (!prendre(s_verrou_wire, portMAX_DELAY)) { return; }
    s_oled.setPowerSave(1);
    rendre(s_verrou_wire);
    s_oled_allume = false;
}

static void oled_rallumer(void)
{
    if (!s_oled_presente || s_oled_allume) { return; }
    if (!prendre(s_verrou_wire, portMAX_DELAY)) { return; }
    s_oled.setPowerSave(0);
    rendre(s_verrou_wire);
    s_oled_allume = true;
}

/* ===========================================================================
 *  9. Horloge temps reel PCF8563 — bus Wire1, adresse 0x51 — CDC EF-205
 *
 *  Le journal ne parle a aucun capteur : il recoit une date, ou l'absence de
 *  date. C'est ici qu'on la lui donne.
 *
 *  ⚠️ Le bit VL du registre 0x02 signale que l'oscillateur s'est arrete depuis
 *  le dernier reglage : la date lue est alors SANS VALEUR. On rend
 *  `valide = false` — un dossier de run sans date se voit, une date fausse ne
 *  se voit pas.
 * ========================================================================= */

static const uint8_t AIRC_PCF8563_ADR = 0x51u;

static uint8_t bcd_vers_bin(uint8_t v)
{
    return (uint8_t)(((v >> 4) & 0x0Fu) * 10u + (v & 0x0Fu));
}

static bool rtc_lire(airc::HorodatageRtc* sortie)
{
    if (sortie == NULL) { return false; }
    memset(sortie, 0, sizeof *sortie);

    Wire1.beginTransmission(AIRC_PCF8563_ADR);
    Wire1.write((uint8_t)0x02u);
    if (Wire1.endTransmission(false) != 0) { return false; }
    if (Wire1.requestFrom((int)AIRC_PCF8563_ADR, 7) != 7) { return false; }

    uint8_t r[7];
    for (int i = 0; i < 7; ++i) { r[i] = (uint8_t)Wire1.read(); }

    const bool oscillateur_arrete = (r[0] & 0x80u) != 0u;

    sortie->seconde = bcd_vers_bin((uint8_t)(r[0] & 0x7Fu));
    sortie->minute  = bcd_vers_bin((uint8_t)(r[1] & 0x7Fu));
    sortie->heure   = bcd_vers_bin((uint8_t)(r[2] & 0x3Fu));
    sortie->jour    = bcd_vers_bin((uint8_t)(r[3] & 0x3Fu));
    sortie->mois    = bcd_vers_bin((uint8_t)(r[5] & 0x1Fu));
    sortie->annee   = (uint16_t)(2000u + bcd_vers_bin(r[6]));
    if ((r[5] & 0x80u) != 0u) { sortie->annee = (uint16_t)(sortie->annee - 100u); }

    sortie->valide = !oscillateur_arrete
                  && sortie->mois >= 1u && sortie->mois <= 12u
                  && sortie->jour >= 1u && sortie->jour <= 31u
                  && sortie->heure < 24u && sortie->minute < 60u
                  && sortie->seconde < 60u;
    return sortie->valide;
}

/* Secondes depuis l'epoque Unix. Algorithme des « jours depuis l'ere civile »
 * (Howard Hinnant), entierement entier : aucune bibliotheque de dates, aucun
 * flottant, aucune allocation. */
static uint32_t rtc_vers_epoque_s(const airc::HorodatageRtc& h)
{
    if (!h.valide) { return 0u; }
    int32_t y = (int32_t)h.annee;
    const int32_t m = (int32_t)h.mois;
    const int32_t d = (int32_t)h.jour;
    y -= (m <= 2) ? 1 : 0;
    const int32_t ere = ((y >= 0) ? y : (y - 399)) / 400;
    const uint32_t aoe = (uint32_t)(y - ere * 400);
    const uint32_t doa = (uint32_t)(m + ((m > 2) ? -3 : 9)) * 153u / 5u
                       + (uint32_t)d - 1u;
    const uint32_t doe = aoe * 365u + aoe / 4u - aoe / 100u + doa;
    const int64_t jours = (int64_t)ere * 146097 + (int64_t)doe - 719468;
    const int64_t s = jours * 86400 + (int64_t)h.heure * 3600
                    + (int64_t)h.minute * 60 + (int64_t)h.seconde;
    return (s > 0) ? (uint32_t)s : 0u;
}

/* ===========================================================================
 *  10. Carte SD — montage et lecture de configuration
 *
 *  ⚠️ Le montage a lieu ICI, avant le journal : la configuration du vehicule
 *  et le terrain sont sur la carte, et ils sont lus avant que le journal
 *  n'existe. `Journal::monter_carte` a ete rendu tolerant a une carte deja
 *  montee (voir journal.cpp) — sans quoi il poserait CONFIG_INVALIDE sur une
 *  carte parfaitement montee, c'est-a-dire un defaut annonce et FAUX.
 * ========================================================================= */

/* ⚠️ MONTAGE EN SPI SUR LE BUS PARTAGE — refonte du 5 aout 2026.
 *
 * Le code montait la carte par SD_MMC, c'est-a-dire en SDIO, sur six broches
 * INVENTEES (§2). [S1] et [S2] etablissent que la carte est en SPI, sur le
 * MEME bus que la centrale inertielle. Les six constantes ont ete supprimees,
 * pas corrigees : il n'y a pas de broche SDIO a corriger.
 *
 * ⚠️ TROIS POINTS SANS LESQUELS CE MONTAGE SERAIT PIRE QUE L'ANCIEN :
 *
 *  1. `SHARED_SPI` — SdFat propose SHARED_SPI et DEDICATED_SPI. DEDICATED_SPI
 *     est plus rapide parce qu'il GARDE LE CS ACTIF entre deux transferts.
 *     Sur ce cablage il rendrait la centrale illisible en permanence. C'est
 *     exactement le genre d'option « performance » qui produit une valeur
 *     fausse d'apparence juste. SHARED_SPI, sans discussion possible.
 *
 *  2. `USER_SPI_BEGIN` — le bus est deja ouvert par setup() avec les broches
 *     du §2. Sans cette option SdFat rappellerait `begin()` et pourrait
 *     reconfigurer les broches sous la centrale.
 *
 *  3. LE VERROU AUTOUR DU MONTAGE LUI-MEME. `SdFs::begin` dialogue longuement
 *     avec la carte (init, CSD, table d'allocation). Sans verrou, cette
 *     sequence-la ecraserait les lectures de la centrale — et c'est au boot
 *     que l'auto-test lit justement l'identifiant du QMI8658.
 */
/* ⚠️ LOT V1 — INSTRUMENTATION SEULE, AUCUNE REPARATION.
 *
 * `SdFs::begin()` fait `cardBegin() && volumeBegin()` (SdFat.h) : la carte
 * s'initialise d'abord (dialogue bas niveau, CMD0/CMD8/ACMD41/CMD58/CMD59),
 * PUIS le systeme de fichiers se monte a partir de ce qu'a lu cardBegin
 * (table de partitions, BPB FAT/exFAT). Les deux echecs ont des causes
 * disjointes — l'un est un probleme de BUS, l'autre un probleme de FORMAT —
 * et `begin()` seul ne dit pas lequel. On les appelle donc separement.
 *
 * Le verrou reste tenu EN CONTINU sur les deux etapes, exactement comme il
 * l'etait sur `begin()` : rien dans le decoupage ne doit laisser la centrale
 * s'intercaler au milieu du montage. */
static const char* sd_nom_type_carte(uint8_t type)
{
    switch (type) {
        case SD_CARD_TYPE_SD1:  return "SD1 (SDSC, CSD v1)";
        case SD_CARD_TYPE_SD2:  return "SD2 (SDSC, CSD v2)";
        case SD_CARD_TYPE_SDHC: return "SDHC/SDXC (CSD v2, adressage par bloc)";
        default:                return "type inconnu";
    }
}

static const char* sd_nom_type_fat(uint8_t fat_type)
{
    switch (fat_type) {
        case 0:              return "AUCUN (volume non monte)";
        case FAT_TYPE_FAT16: return "FAT16";
        case FAT_TYPE_FAT32: return "FAT32";
        case FAT_TYPE_EXFAT: return "exFAT";
        default:             return "type inconnu";
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LOT V2 — LIRE LES OCTETS DU SECTEUR 0 AVANT DE CONCLURE
 *
 *  Le releve du LOT V1 a etabli, sur silicium :
 *      cardBegin()   = OK, 61 067 264 secteurs, SDHC/SDXC
 *      volumeBegin() = ECHEC
 *      sdErrorCode() = 0x00, card errorCode = 0x00
 *  Donc : le bus fonctionne, la carte repond, et les LECTURES ABOUTISSENT
 *  (une lecture ratee poserait un code d'erreur). Ce qui echoue est
 *  l'INTERPRETATION du contenu. Ce module lit donc le secteur 0 a la main et
 *  imprime ce qu'il contient — regle 2 : instrumenter avant de reparer.
 *
 *  ⚠️ CE QUE SdFat 2.3.1 ESSAIE DEJA, ET QU'IL EST INUTILE DE « corriger » :
 *  `SdBase::volumeBegin()` (SdFat.h:349) vaut exactement
 *      Vol::begin(card)  ||  Vol::begin(card, true, 0)
 *  c'est-a-dire : d'abord la 1re entree de la table de partitions MBR
 *  (part = 1), et si cela echoue le « superfloppy » (BPB directement au
 *  secteur 0, part = 0). LES DEUX ONT ECHOUE. Il ne reste donc, cote offset,
 *  que les entrees 2 a 4, une entree 1 dont l'octet d'amorce est invalide
 *  (FatPartition.cpp:422 refuse tout octet autre que 0x00 ou 0x80, AVANT
 *  meme de regarder le volume), ou une table GPT.
 *
 *  ⚠️ « USE_EXFAT » N'EXISTE PAS dans SdFat 2.3.1 — la piste principale du
 *  brief tombe sur une macro imaginaire. L'exFAT y est commande par
 *  SDFAT_FILE_TYPE, et surtout par le TYPE DE L'OBJET : `SdFs` (celui employe
 *  ici, principal.cpp:586) passe toujours par FsVolume::begin
 *  (FsLib/FsVolume.cpp:28) qui essaie ExFatVolume PUIS FatVolume, quel que
 *  soit SDFAT_FILE_TYPE. L'exFAT est donc DEJA monte-able ici. Ce n'est pas
 *  une supposition : la configuration compilee est imprimee ci-dessous, et
 *  c'est elle qui fait foi dans la capture.
 * ═══════════════════════════════════════════════════════════════════════════ */

static const uint16_t AIRC_SD_TAILLE_SECTEUR = 512u;

/* ⚠️ Tampon STATIQUE, pas sur la pile : 512 octets de plus sur la pile de la
   tache Arduino au moment ou l'auto-test, l'ecran et SdFat y tiennent deja
   est un risque gratuit. `alignas(4)` : le pilote SPI de l'ESP32 fait du DMA,
   qui exige un alignement mot. */
alignas(4) static uint8_t s_sd_secteur[AIRC_SD_TAILLE_SECTEUR];

static inline uint16_t sd_le16(const uint8_t* p)
{
    return (uint16_t)((uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8));
}

static inline uint32_t sd_le32(const uint8_t* p)
{
    return (uint32_t)p[0]          | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)  | ((uint32_t)p[3] << 24);
}

static inline char sd_car_lisible(uint8_t c)
{
    return (c >= 32u && c < 127u) ? (char)c : '.';
}

/* Premier secteur d'un volume, decode. Les champs sont ceux du BPB commun a
   FAT12/16/32 ET a exFAT (qui, lui, met « EXFAT   » a l'offset 3 et laisse le
   BPB a zero — c'est precisement ce qui les distingue). */
struct SdAmorce {
    bool     lue;
    bool     sig_55aa;
    bool     exfat;
    uint8_t  saut[3];
    char     oem[9];
    uint16_t o_par_secteur;
    uint8_t  sect_par_cluster;
    uint16_t secteurs_reserves;
    uint8_t  nb_fat;
    char     etiq16[9];   /* offset 0x36 : « FAT12   » « FAT16   » « FAT     » */
    char     etiq32[9];   /* offset 0x52 : « FAT32   »                         */
};

struct SdPartition {
    uint8_t  amorcable;     /* octet 0 de l'entree : 0x00 ou 0x80 attendus */
    uint8_t  type;          /* octet 4 */
    uint32_t depart;        /* octets 8..11, LBA */
    uint32_t nb_secteurs;   /* octets 12..15 */
};

struct SdReleveTable {
    bool        secteur0_lu;
    uint8_t     debut[16];
    SdAmorce    a0;                 /* le secteur 0 lu COMME un BPB */
    SdPartition part[4];
    SdAmorce    amorce[4];          /* 1er secteur de chaque partition declaree */
    bool        gpt_entete;         /* « EFI PART » au secteur 1 */
    bool        gpt_entree_lue;
    uint32_t    gpt_depart;         /* LBA de depart de la 1re entree GPT */
};

struct SdTentative {
    uint32_t depart;
    bool     ok;
    uint8_t  fat_type;
};

static const char* sd_nom_type_partition(uint8_t t)
{
    switch (t) {
        case 0x00: return "vide";
        case 0x01: return "FAT12";
        case 0x04: return "FAT16 <32 Mio";
        case 0x05: return "etendue CHS";
        case 0x06: return "FAT16";
        case 0x07: return "NTFS / exFAT";
        case 0x0B: return "FAT32 CHS";
        case 0x0C: return "FAT32 LBA";
        case 0x0E: return "FAT16 LBA";
        case 0x0F: return "etendue LBA";
        case 0x83: return "Linux";
        case 0xEE: return "GPT (MBR de protection)";
        case 0xEF: return "partition systeme EFI";
        default:   return "autre";
    }
}

static void sd_decoder_amorce(const uint8_t* s, SdAmorce* a)
{
    memset(a, 0, sizeof *a);
    a->lue      = true;
    a->sig_55aa = (s[510] == 0x55u && s[511] == 0xAAu);
    a->exfat    = (memcmp(s + 3, "EXFAT   ", 8) == 0);
    a->saut[0] = s[0]; a->saut[1] = s[1]; a->saut[2] = s[2];
    for (uint8_t i = 0u; i < 8u; ++i) {
        a->oem[i]    = sd_car_lisible(s[3u  + i]);
        a->etiq16[i] = sd_car_lisible(s[54u + i]);
        a->etiq32[i] = sd_car_lisible(s[82u + i]);
    }
    a->o_par_secteur     = sd_le16(s + 11);
    a->sect_par_cluster  = s[13];
    a->secteurs_reserves = sd_le16(s + 14);
    a->nb_fat            = s[16];
}

static const char* sd_verdict_amorce(const SdAmorce* a)
{
    if (!a->lue)                                { return "NON LU"; }
    if (a->exfat)                               { return "EXFAT"; }
    if (memcmp(a->etiq32, "FAT32", 5) == 0)     { return "FAT32"; }
    if (memcmp(a->etiq16, "FAT16", 5) == 0)     { return "FAT16"; }
    if (memcmp(a->etiq16, "FAT12", 5) == 0)     { return "FAT12"; }
    if (memcmp(a->etiq16, "FAT", 3) == 0)       { return "FAT (sans version)"; }
    if (a->saut[0] == 0xEBu || a->saut[0] == 0xE9u) { return "amorce, systeme non identifie"; }
    return "AUCUNE SIGNATURE DE SYSTEME DE FICHIERS";
}

/* ⚠️ LECTURES BRUTES — le verrou du bus doit etre TENU par l'appelant.
   N'ecrit rien, ne monte rien : ce sont les octets, et rien d'autre. */
static void sd_lire_table(SdReleveTable* t)
{
    memset(t, 0, sizeof *t);

    if (!s_carte_sd.card()->readSector(0u, s_sd_secteur)) { return; }
    t->secteur0_lu = true;
    memcpy(t->debut, s_sd_secteur, sizeof t->debut);
    sd_decoder_amorce(s_sd_secteur, &t->a0);
    for (uint8_t i = 0u; i < 4u; ++i) {
        const uint8_t* e = s_sd_secteur + 446u + (size_t)i * 16u;
        t->part[i].amorcable   = e[0];
        t->part[i].type        = e[4];
        t->part[i].depart      = sd_le32(e + 8);
        t->part[i].nb_secteurs = sd_le32(e + 12);
    }

    /* Premier secteur de chaque partition declaree. C'est LUI qui dit si le
       systeme de fichiers est la ou la table pretend qu'il est. */
    const uint32_t nb_secteurs_carte = s_carte_sd.card()->sectorCount();
    for (uint8_t i = 0u; i < 4u; ++i) {
        const uint32_t d = t->part[i].depart;
        if (t->part[i].type == 0u || d == 0u)                       { continue; }
        if (nb_secteurs_carte != 0u && d >= nb_secteurs_carte)      { continue; }
        if (s_carte_sd.card()->readSector(d, s_sd_secteur)) {
            sd_decoder_amorce(s_sd_secteur, &t->amorce[i]);
        }
    }

    /* GPT : entete au secteur 1. Une carte partitionnee en GPT porte un MBR
       « de protection » (type 0xEE) que SdFat ne sait pas suivre — c'est un
       echec de montage SANS la moindre erreur de bus, exactement le tableau
       observe. On lit l'entete, puis la 1re entree du tableau de partitions. */
    if (!s_carte_sd.card()->readSector(1u, s_sd_secteur))     { return; }
    if (memcmp(s_sd_secteur, "EFI PART", 8) != 0)             { return; }
    t->gpt_entete = true;
    const uint32_t lba_table     = sd_le32(s_sd_secteur + 72);
    const uint32_t taille_entree = sd_le32(s_sd_secteur + 84);
    if (lba_table == 0u || taille_entree < 128u
        || taille_entree > AIRC_SD_TAILLE_SECTEUR)            { return; }
    if (!s_carte_sd.card()->readSector(lba_table, s_sd_secteur)) { return; }
    bool guid_nul = true;
    for (uint8_t i = 0u; i < 16u; ++i) {
        if (s_sd_secteur[i] != 0u) { guid_nul = false; break; }
    }
    if (guid_nul)                                             { return; }
    t->gpt_depart     = sd_le32(s_sd_secteur + 32);
    t->gpt_entree_lue = true;
}

/* ⚠️ Repli PILOTE PAR LES OCTETS LUS, jamais par une supposition : on ne
   tente un montage qu'aux offsets qui figurent REELLEMENT dans la table
   imprimee ci-dessus. Verrou du bus tenu par l'appelant ; rien n'est imprime
   ici pour ne pas retenir le bus pendant une ecriture USB. */
static bool sd_monter_par_table(const SdReleveTable* t,
                                SdTentative* tent, uint8_t* nb_tent)
{
    uint32_t candidats[5];
    uint8_t  nb = 0u;

    for (uint8_t i = 0u; i < 4u; ++i) {
        const uint32_t d = t->part[i].depart;
        if (t->part[i].type == 0u || t->part[i].type == 0xEEu) { continue; }
        if (d == 0u)                                          { continue; }
        bool deja = false;
        for (uint8_t k = 0u; k < nb; ++k) { if (candidats[k] == d) { deja = true; } }
        if (!deja) { candidats[nb++] = d; }
    }
    if (t->gpt_entree_lue && t->gpt_depart != 0u) {
        bool deja = false;
        for (uint8_t k = 0u; k < nb; ++k) {
            if (candidats[k] == t->gpt_depart) { deja = true; }
        }
        if (!deja) { candidats[nb++] = t->gpt_depart; }
    }

    *nb_tent = 0u;
    for (uint8_t k = 0u; k < nb; ++k) {
        /* part = 0 + startSector explicite : on court-circuite le controle de
           l'octet d'amorce (FatPartition.cpp:422) qui, lui, peut refuser une
           partition parfaitement valide. */
        const bool ok = s_carte_sd.vol()->begin(s_carte_sd.card(), true, 0u,
                                                candidats[k]);
        tent[*nb_tent].depart   = candidats[k];
        tent[*nb_tent].ok       = ok;
        tent[*nb_tent].fat_type = ok ? s_carte_sd.fatType() : 0u;
        (*nb_tent)++;
        if (ok) { return true; }
    }
    return false;
}

static void sd_imprimer_config_sdfat(void)
{
    Serial.println("[sd] --- configuration SdFat compilee (LOT V2) ---");
    Serial.printf("[sd] SdFat            = %s (SD_FAT_VERSION=%u)\n",
                  SD_FAT_VERSION_STR, (unsigned)SD_FAT_VERSION);
    Serial.printf("[sd] SDFAT_FILE_TYPE  = %u (1=FAT16/32, 2=exFAT, 3=les deux)\n",
                  (unsigned)SDFAT_FILE_TYPE);
    Serial.printf("[sd] objet monteur    = SdFs -> FsVolume::begin essaie "
                  "ExFatVolume PUIS FatVolume\n");
    Serial.printf("[sd] exFAT montable   = %s\n", "OUI (SdFs, inconditionnel)");
#ifdef USE_EXFAT
    Serial.printf("[sd] USE_EXFAT        = %u\n", (unsigned)USE_EXFAT);
#else
    Serial.println("[sd] USE_EXFAT        = MACRO INEXISTANTE dans SdFat 2.3.1");
#endif
    Serial.printf("[sd] FAT12_SUPPORT    = %u%s\n", (unsigned)FAT12_SUPPORT,
                  (FAT12_SUPPORT == 0) ? " (un volume FAT12 SERAIT REFUSE)" : "");
    Serial.printf("[sd] USE_EXFAT_BITMAP_CACHE = %u | USE_SEPARATE_FAT_CACHE = %u"
                  " | MAINTAIN_FREE_CLUSTER_COUNT = %u\n",
                  (unsigned)USE_EXFAT_BITMAP_CACHE,
                  (unsigned)USE_SEPARATE_FAT_CACHE,
                  (unsigned)MAINTAIN_FREE_CLUSTER_COUNT);
    Serial.println("[sd] volumeBegin() = Vol::begin(part=1 MBR) || "
                   "Vol::begin(part=0 superfloppy)");
}

static void sd_imprimer_amorce(const char* prefixe, const SdAmorce* a)
{
    if (!a->lue) {
        Serial.printf("%s NON LU\n", prefixe);
        return;
    }
    Serial.printf("%s systeme=%s  saut=%02X %02X %02X  OEM=\"%s\"  55AA=%s\n",
                  prefixe, sd_verdict_amorce(a),
                  (unsigned)a->saut[0], (unsigned)a->saut[1],
                  (unsigned)a->saut[2], a->oem,
                  a->sig_55aa ? "oui" : "NON");
    Serial.printf("%s o/secteur=%u  sect/cluster=%u  reserves=%u  nbFAT=%u  "
                  "etiq@0x36=\"%s\"  etiq@0x52=\"%s\"\n",
                  prefixe, (unsigned)a->o_par_secteur,
                  (unsigned)a->sect_par_cluster,
                  (unsigned)a->secteurs_reserves, (unsigned)a->nb_fat,
                  a->etiq16, a->etiq32);
}

static void sd_imprimer_table(const SdReleveTable* t)
{
    if (!t->secteur0_lu) {
        Serial.println("[sd] secteur 0 : LECTURE BRUTE ECHOUEE — "
                       "contredit cardBegin OK, a signaler tel quel.");
        return;
    }
    Serial.printf("[sd] secteur 0, octets 0..15 :"
                  " %02X %02X %02X %02X %02X %02X %02X %02X"
                  " %02X %02X %02X %02X %02X %02X %02X %02X\n",
                  (unsigned)t->debut[0],  (unsigned)t->debut[1],
                  (unsigned)t->debut[2],  (unsigned)t->debut[3],
                  (unsigned)t->debut[4],  (unsigned)t->debut[5],
                  (unsigned)t->debut[6],  (unsigned)t->debut[7],
                  (unsigned)t->debut[8],  (unsigned)t->debut[9],
                  (unsigned)t->debut[10], (unsigned)t->debut[11],
                  (unsigned)t->debut[12], (unsigned)t->debut[13],
                  (unsigned)t->debut[14], (unsigned)t->debut[15]);
    Serial.printf("[sd] secteur 0 signature 510..511 = %s (attendu 55 AA)\n",
                  t->a0.sig_55aa ? "55 AA" : "AUTRE CHOSE");
    sd_imprimer_amorce("[sd] secteur 0 lu comme BPB :", &t->a0);

    bool une_partition = false;
    for (uint8_t i = 0u; i < 4u; ++i) {
        const unsigned offset = 446u + (unsigned)i * 16u;
        Serial.printf("[sd] part%u @%u : amorce=0x%02X type=0x%02X (%s) "
                      "depart=%lu secteurs=%lu\n",
                      (unsigned)(i + 1u), offset,
                      (unsigned)t->part[i].amorcable,
                      (unsigned)t->part[i].type,
                      sd_nom_type_partition(t->part[i].type),
                      (unsigned long)t->part[i].depart,
                      (unsigned long)t->part[i].nb_secteurs);
        if (t->part[i].type != 0u) {
            une_partition = true;
            /* 48 : « [sd]   part1 secteur 4294967295 : » fait 33 octets, NUL
               compris. En dessous, le prefixe serait tronque en silence. */
            char prefixe[48];
            snprintf(prefixe, sizeof prefixe, "[sd]   part%u secteur %lu :",
                     (unsigned)(i + 1u), (unsigned long)t->part[i].depart);
            sd_imprimer_amorce(prefixe, &t->amorce[i]);
        }
        if (t->part[i].amorcable != 0x00u && t->part[i].amorcable != 0x80u) {
            Serial.printf("[sd]   part%u : octet d'amorce 0x%02X INVALIDE pour "
                          "SdFat — FatPartition.cpp:422 refuse cette entree "
                          "AVANT de regarder le volume.\n",
                          (unsigned)(i + 1u),
                          (unsigned)t->part[i].amorcable);
        }
    }
    if (!une_partition) {
        Serial.println("[sd] aucune entree de partition non vide : le secteur 0 "
                       "n'est pas un MBR utilisable (disque « superfloppy » ou "
                       "secteur 0 vierge).");
    }
    Serial.printf("[sd] GPT entete secteur 1 (\"EFI PART\") = %s\n",
                  t->gpt_entete ? "PRESENTE" : "absente");
    if (t->gpt_entete) {
        Serial.printf("[sd] GPT 1re entree : depart=%lu (%s)\n",
                      (unsigned long)t->gpt_depart,
                      t->gpt_entree_lue ? "lue" : "NON LUE");
    }
}

/* ⚠️ LA MESURE QUI TRANCHE — 6 aout.
 * CID entierement a zero, OCR avec CCS=0 sur une carte de 29 Go (impossible :
 * SDSC plafonne a 2 Go). Ce ne sont pas des donnees corrompues, ce sont des
 * donnees ABSENTES. Et « 55 AA » est une alternance parfaite : la signature
 * d'une ligne qui SUIT L'HORLOGE par couplage, pas d'un contenu.
 * Question posee SANS AUCUNE HORLOGE SPI : la carte pilote-t-elle MISO ?
 * Une carte selectionnee tient sa ligne de donnees HAUTE au repos. On force un
 * tirage BAS et on regarde qui gagne. MISO est rendue flottante en sortant. */
static void sd_diag_qui_pilote_miso(void)
{
    const gpio_num_t miso = (gpio_num_t)AIRC_BR_SPI2_MISO;
    Serial.println("[sd diag] --- qui pilote MISO ? (aucune horloge SPI) ---");
    for (uint8_t phase = 0u; phase < 2u; ++phase) {
        const bool sel = (phase == 0u);
        digitalWrite(AIRC_BR_IMU_CS, HIGH);
        digitalWrite(AIRC_BR_SD_CS, sel ? LOW : HIGH);
        delayMicroseconds(200);
        (void)gpio_set_pull_mode(miso, GPIO_PULLDOWN_ONLY);
        delayMicroseconds(500);
        const int bas = digitalRead(AIRC_BR_SPI2_MISO);
        (void)gpio_set_pull_mode(miso, GPIO_PULLUP_ONLY);
        delayMicroseconds(500);
        const int haut = digitalRead(AIRC_BR_SPI2_MISO);
        (void)gpio_set_pull_mode(miso, GPIO_FLOATING);
        const char* v;
        if (bas == 1 && haut == 1)      { v = "TENUE HAUTE malgre tirage bas -> quelque chose PILOTE"; }
        else if (bas == 0 && haut == 0) { v = "TENUE BASSE malgre tirage haut -> tiree a la masse"; }
        else                            { v = "SUIT LE TIRAGE -> PERSONNE NE PILOTE"; }
        Serial.printf("[sd diag] SD_CS=%s : bas->%d haut->%d | %s\n",
                      sel ? "BAS (carte selectionnee)" : "HAUT (carte ecartee)",
                      bas, haut, v);
    }
    digitalWrite(AIRC_BR_SD_CS, HIGH);
    Serial.println("[sd diag] --- fin ---");
}

/* ⚠️ DIALOGUE MANUEL AVEC LA CARTE — on ne fait plus confiance a SdFat.
 * On envoie CMD0 (GO_IDLE) puis CMD8 (SEND_IF_COND) a la main, en MODE0, a
 * 400 kHz, et on imprime CHAQUE octet recu. Une carte saine repond 0x01 a
 * CMD0 et 0x01 + 00 00 01 AA a CMD8.
 * Si ces octets sortent JUSTES, le probleme est dans l'emploi de SdFat.
 * S'ils sortent en 55 AA, c'est le lien physique et rien d'autre. */
static void sd_cmd_manuelle(uint8_t cmd, uint32_t arg, uint8_t crc,
                            uint8_t* reponse, uint8_t nb)
{
    const uint8_t trame[6] = {
        (uint8_t)(0x40u | cmd), (uint8_t)(arg >> 24), (uint8_t)(arg >> 16),
        (uint8_t)(arg >> 8), (uint8_t)arg, crc };
    for (uint8_t i = 0u; i < 6u; ++i) { (void)s_spi_partage.transfer(trame[i]); }
    /* La reponse arrive dans les 8 octets qui suivent : on scrute jusqu'au
       premier octet dont le bit 7 est a zero — c'est ainsi qu'une R1 se
       reconnait. */
    for (uint8_t i = 0u; i < nb; ++i) { reponse[i] = s_spi_partage.transfer(0xFFu); }
}

static void sd_diag_dialogue_manuel(void)
{
    uint8_t r[8];
    Serial.println("[sd manuel] --- dialogue direct, MODE0, 400 kHz ---");

    digitalWrite(AIRC_BR_IMU_CS, HIGH);
    digitalWrite(AIRC_BR_SD_CS, HIGH);
    s_spi_partage.beginTransaction(SPISettings(400000u, MSBFIRST, SPI_MODE0));

    /* 80 coups d'horloge carte ECARTEE : la mise sous tension normalisee. */
    for (uint8_t i = 0u; i < 10u; ++i) { (void)s_spi_partage.transfer(0xFFu); }

    digitalWrite(AIRC_BR_SD_CS, LOW);
    delayMicroseconds(100);
    sd_cmd_manuelle(0u, 0u, 0x95u, r, 8u);       /* CMD0, CRC fige 0x95 */
    Serial.printf("[sd manuel] CMD0  reponse : %02X %02X %02X %02X %02X %02X %02X %02X"
                  "   (attendu : un 01 dans les huit)\n",
                  r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7]);

    sd_cmd_manuelle(8u, 0x000001AAu, 0x87u, r, 8u);  /* CMD8, CRC fige 0x87 */
    Serial.printf("[sd manuel] CMD8  reponse : %02X %02X %02X %02X %02X %02X %02X %02X"
                  "   (attendu : 01 puis 00 00 01 AA)\n",
                  r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7]);

    /* ⚠️ ACMD41 AVEC HCS=1 — le bit qui decide de TOUT.
     * Sans lui, une carte SDHC s'initialise en mode compatible SDSC : CCS
     * reste a 0, l'adressage passe en OCTETS, et lire « le secteur 0 » lit
     * l'octet 0. C'est exactement ce que SdFat rapporte : CCS=0 sur une carte
     * de 29 Go, ce qui est impossible (SDSC plafonne a 2 Go). */
    uint8_t essais = 0u;
    uint8_t etat = 0xFFu;
    do {
        sd_cmd_manuelle(55u, 0u, 0x65u, r, 8u);            /* CMD55 */
        sd_cmd_manuelle(41u, 0x40000000u, 0x77u, r, 8u);   /* ACMD41, HCS=1 */
        for (uint8_t i = 0u; i < 8u; ++i) {
            if ((r[i] & 0x80u) == 0u) { etat = r[i]; break; }
        }
        essais++;
        if (etat != 0u) { delay(10); }
    } while (etat != 0u && essais < 200u);
    Serial.printf("[sd manuel] ACMD41 HCS=1 : etat=0x%02X apres %u essais "
                  "(attendu 0x00 = carte prete)\n", etat, (unsigned)essais);

    if (etat == 0u) {
        sd_cmd_manuelle(58u, 0u, 0xFDu, r, 8u);            /* CMD58, lire OCR */
        uint8_t k = 0u;
        while (k < 4u && (r[k] & 0x80u) != 0u) { k++; }
        const uint32_t ocr = ((uint32_t)r[k + 1u] << 24) | ((uint32_t)r[k + 2u] << 16)
                           | ((uint32_t)r[k + 3u] << 8)  |  (uint32_t)r[k + 4u];
        Serial.printf("[sd manuel] CMD58 OCR = 0x%08lX  bit30 CCS = %s  -> %s\n",
                      (unsigned long)ocr, (ocr & 0x40000000u) ? "1" : "0",
                      (ocr & 0x40000000u) ? "SDHC/SDXC, adressage BLOC (JUSTE)"
                                          : "SDSC, adressage OCTET (FAUX ICI)");
        Serial.println("[sd manuel] ⚠️ si CCS=1 ici et 0 via SdFat, c'est "
                       "l'initialisation de SdFat qui est en cause, pas le lien.");
    }

    digitalWrite(AIRC_BR_SD_CS, HIGH);
    s_spi_partage.endTransaction();
    Serial.println("[sd manuel] --- fin ---");
}

/* Secteur d'amorce du volume monte — retenu par `sd_monter`, indispensable
   au chemin rapide d'espace libre (`sd_espace_libre_fsinfo`). */
static uint32_t s_sd_lba_volume  = 0u;   /* secteur d'amorce du volume monte  */

static bool sd_monter(void)
{
    if (s_sd_montee) { return true; }

    sd_diag_qui_pilote_miso();
    sd_diag_dialogue_manuel();

    const SdSpiConfig cfg(AIRC_BR_SD_CS, SHARED_SPI | USER_SPI_BEGIN,
                          AIRC_SD_SPI_HZ, &s_spi_partage);

    /* ⚠️ STATIQUES : ~400 octets qu'on ne veut pas sur la pile de setup(). */
    static SdReleveTable table;
    static SdTentative   tentatives[5];
    uint8_t nb_tentatives = 0u;

    journal_prendre_bus_nomme("sd_monter");
    const uint64_t t0_us = horloge_us();
    const bool carte_ok = s_carte_sd.cardBegin(cfg);
    const uint64_t t1_us = horloge_us();
    /* ⚠️ REGLE 2 : les octets sont lus AVANT toute tentative de montage, et
       ils sont lus MEME SI le montage reussit — une capture qui ne porte le
       releve que les jours d'echec ne prouve rien les autres jours. */
    /* ⚠️ REGISTRES BRUTS CID ET CSD — 6 aout.
     * Les COMMANDES passent (cardBegin reussit) mais les DONNEES sortent en
     * « 55 AA » et le CSD decode donne SD2/SDSC 121 Mio la ou le PC voit une
     * SDXC de 29 Go. CID et CSD sont lus par des commandes DIFFERENTES des
     * blocs de donnees. Les imprimer bruts dit si la corruption touche TOUT
     * le chemin de donnees ou seulement la lecture de secteurs. */
    if (carte_ok) {
        cid_t  cid;
        csd_t  csd;
        uint32_t ocr = 0u;
        const bool cid_ok = s_carte_sd.card()->readCID(&cid);
        const bool csd_ok = s_carte_sd.card()->readCSD(&csd);
        const bool ocr_ok = s_carte_sd.card()->readOCR(&ocr);

        Serial.printf("[sd] CID lu=%d : ", cid_ok ? 1 : 0);
        {
            const uint8_t* o = (const uint8_t*)&cid;
            for (uint8_t i = 0u; i < 16u; ++i) { Serial.printf("%02X ", o[i]); }
        }
        Serial.println();
        Serial.printf("[sd] CSD lu=%d : ", csd_ok ? 1 : 0);
        {
            const uint8_t* o = (const uint8_t*)&csd;
            for (uint8_t i = 0u; i < 16u; ++i) { Serial.printf("%02X ", o[i]); }
        }
        Serial.println();
        Serial.printf("[sd] OCR lu=%d : 0x%08lX  (bit30 CCS = %s -> %s)\n",
                      ocr_ok ? 1 : 0, (unsigned long)ocr,
                      (ocr & 0x40000000u) ? "1" : "0",
                      (ocr & 0x40000000u) ? "SDHC/SDXC, adressage BLOC"
                                          : "SDSC, adressage OCTET");
        Serial.println("[sd] attendu pour cette carte (relue sur PC) : "
                       "SDXC 61067264 secteurs, CCS=1");
    }

    if (carte_ok) { sd_lire_table(&table); }
    const uint64_t t2_us = horloge_us();
    bool volume_ok = false;
    if (carte_ok) { volume_ok = s_carte_sd.volumeBegin(); }
    const uint64_t t3_us = horloge_us();
    const bool volume_voie_standard = volume_ok;
    if (carte_ok && !volume_ok) {
        volume_ok = sd_monter_par_table(&table, tentatives, &nb_tentatives);
    }
    const uint64_t t4_us = horloge_us();
    journal_rendre_bus();

    const uint32_t duree_carte_us  = (uint32_t)(t1_us - t0_us);
    const uint32_t duree_table_us  = carte_ok ? (uint32_t)(t2_us - t1_us) : 0u;
    const uint32_t duree_volume_us = carte_ok ? (uint32_t)(t3_us - t2_us) : 0u;
    const uint32_t duree_repli_us  = (uint32_t)(t4_us - t3_us);
    const bool ok = carte_ok && volume_ok;

    /* ⚠️ Imprime UNE FOIS pour toute la session, succes ou echec : c'est la
       mesure que la recette doit lire pour trancher entre "bus" et "format" —
       pas un journal qui se repete a chaque nouvelle tentative de montage. */
    static bool diagnostic_imprime = false;
    if (!diagnostic_imprime) {
        diagnostic_imprime = true;
        sd_imprimer_config_sdfat();
        Serial.println("[sd] --- diagnostic montage (LOT V2) ---");
        Serial.printf("[sd] cardBegin()   = %s (%lu us)\n",
                      carte_ok ? "OK" : "ECHEC",
                      (unsigned long)duree_carte_us);
        if (carte_ok) {
            const uint8_t type_carte = s_carte_sd.card()->type();
            const uint32_t secteurs  = s_carte_sd.card()->sectorCount();
            Serial.printf("[sd] type carte    = %s (code=%u)\n",
                          sd_nom_type_carte(type_carte), (unsigned)type_carte);
            Serial.printf("[sd] taille carte  = %lu secteurs (%.1f Mio)\n",
                          (unsigned long)secteurs,
                          (double)secteurs * 512.0 / 1048576.0);
            Serial.printf("[sd] lecture brute table = %s (%lu us)\n",
                          table.secteur0_lu ? "OK" : "ECHEC",
                          (unsigned long)duree_table_us);
            sd_imprimer_table(&table);
            Serial.printf("[sd] volumeBegin() = %s (%lu us)\n",
                          volume_voie_standard ? "OK" : "ECHEC",
                          (unsigned long)duree_volume_us);
        } else {
            Serial.println("[sd] table         = NON LUE (cardBegin a echoue)");
            Serial.println("[sd] volumeBegin() = NON TENTE (cardBegin a echoue)");
        }
        if (nb_tentatives == 0u) {
            if (carte_ok && !volume_voie_standard) {
                Serial.println("[sd] repli par offset : AUCUN CANDIDAT — la table "
                               "ne declare aucune partition exploitable.");
            }
        } else {
            Serial.printf("[sd] repli par offset : %u tentative(s) (%lu us)\n",
                          (unsigned)nb_tentatives,
                          (unsigned long)duree_repli_us);
            for (uint8_t i = 0u; i < nb_tentatives; ++i) {
                Serial.printf("[sd]   offset %lu -> %s%s%s\n",
                              (unsigned long)tentatives[i].depart,
                              tentatives[i].ok ? "MONTE" : "echec",
                              tentatives[i].ok ? ", fatType=" : "",
                              tentatives[i].ok
                                  ? sd_nom_type_fat(tentatives[i].fat_type) : "");
            }
        }
        const uint8_t sd_err_code = s_carte_sd.sdErrorCode();
        const uint8_t sd_err_data = s_carte_sd.sdErrorData();
        const uint8_t card_err    = s_carte_sd.card()->errorCode();
        const uint8_t fat_type    = s_carte_sd.fatType();
        Serial.print("[sd] sdErrorCode() = ");
        printSdErrorText(&Serial, sd_err_code);
        Serial.printf(" (0x%02X)\n", (unsigned)sd_err_code);
        Serial.printf("[sd] sdErrorData() = 0x%02X\n", (unsigned)sd_err_data);
        Serial.print("[sd] card errorCode = ");
        printSdErrorText(&Serial, card_err);
        Serial.printf(" (0x%02X)\n", (unsigned)card_err);
        Serial.printf("[sd] fatType()     = %s (%u)\n",
                      sd_nom_type_fat(fat_type), (unsigned)fat_type);
        Serial.println("[sd] --- fin diagnostic ---");
    }

    if (!ok) {
        /* ⚠️ Echec FRANC et dit. Aucun repli, aucune substitution (ENF-306) :
           une carte qu'on ne monte pas est un manque VISIBLE.
           ⚠️ Le message ne parle PLUS de brochage : le releve du LOT V1 a
           ecarte le bus (cardBegin OK, sdErrorCode 0). Ce qui reste est le
           FORMAT, et le format se repare a la main, pas dans le firmware. */
        static bool dit = false;
        if (!dit) {
            dit = true;
            if (!carte_ok) {
                Serial.println("[sd] montage REFUSE — cardBegin a echoue : la carte "
                               "elle-meme ne repond pas. Lire sdErrorCode ci-dessus.");
            } else {
                Serial.println("[sd] montage REFUSE — la carte repond et se lit "
                               "(cardBegin OK, sdErrorCode 0) : c'est le FORMAT du "
                               "volume qui est en cause, pas le bus.");
                Serial.println("[sd] ACTION UTILISATEUR — reformater la carte sur PC. "
                               "/dev/sdX = LA CARTE ENTIERE, pas une partition :");
                Serial.println("[sd]   sudo wipefs -a /dev/sdX");
                Serial.println("[sd]   sudo parted -s /dev/sdX mklabel msdos "
                               "mkpart primary fat32 1MiB 100%");
                Serial.println("[sd]   sudo parted -s /dev/sdX set 1 lba on");
                Serial.println("[sd]   sudo mkfs.vfat -F 32 -n AIRC /dev/sdX1");
                Serial.println("[sd]   puis : mkdir -p /mnt/x && sudo mount /dev/sdX1 "
                               "/mnt/x && sudo mkdir -p /mnt/x/config");
            }
        }
        return false;
    }
    s_sd_montee = true;

    /* ⚠️ RETENIR LE SECTEUR D'AMORCE DU VOLUME. Personne d'autre ici ne le
       connait : ce volume est en GPT, monte par offset de partition, et
       `SdFs` ne le republie pas. Sans lui, impossible de trouver le secteur
       FSInfo — et sans FSInfo, le releve d'espace libre coute 17 s de bus
       partage (voir `sd_espace_libre_fsinfo`). */
    {
        uint32_t lba = 0u;
        for (uint8_t i = 0u; i < nb_tentatives; ++i) {
            if (tentatives[i].ok) { lba = tentatives[i].depart; }
        }
        s_sd_lba_volume = lba;   /* 0 = superfloppy, l'amorce EST le secteur 0 */
    }

    {
        static bool monte_dit = false;
        if (!monte_dit) {
            monte_dit = true;
            if (volume_voie_standard) {
                Serial.printf("[sd] montage OK — voie volumeBegin(), fatType=%s\n",
                              sd_nom_type_fat(s_carte_sd.fatType()));
            } else {
                uint32_t offset_retenu = 0u;
                for (uint8_t i = 0u; i < nb_tentatives; ++i) {
                    if (tentatives[i].ok) { offset_retenu = tentatives[i].depart; }
                }
                Serial.printf("[sd] montage OK — voie offset de partition %lu, "
                              "fatType=%s (volumeBegin() seul avait echoue)\n",
                              (unsigned long)offset_retenu,
                              sd_nom_type_fat(s_carte_sd.fatType()));
            }
        }
    }

    /* Releve UNE FOIS : parcourir la table d'allocation est couteux, et ce
       parcours RETIENT LE BUS. Le remplissage courant se deduit ensuite de
       l'espace libre suivi par le journal. 0 = taille inconnue, et c'est dit —
       le remplissage n'est alors pas publie plutot que d'etre publie a zero. */
    journal_prendre_bus();
    const uint64_t clusters = (uint64_t)s_carte_sd.clusterCount();
    const uint64_t o_par_cluster = (uint64_t)s_carte_sd.bytesPerCluster();
    journal_rendre_bus();
    s_sd_total_o = clusters * o_par_cluster;
    return true;
}

struct SourceFichierSd {
    FsFile fichier;
};

/* ⚠️ CHAQUE APPEL PREND LE VERROU, ET NON L'APPELANT UNE FOIS POUR TOUTE LA
 * LECTURE. Un fichier de configuration fait quelques kilo-octets ; le lire
 * d'un bloc retiendrait le bus bien au-dela du plafond du §5. On rend donc le
 * bus entre deux morceaux — c'est exactement le decoupage qu'impose R2, et
 * c'est ici qu'il commence. */
static int32_t sd_lire_flux(void* contexte, uint8_t* tampon, uint32_t taille_max)
{
    SourceFichierSd* s = (SourceFichierSd*)contexte;
    if (s == NULL || !s->fichier) { return -1; }
    journal_prendre_bus_nomme("sd_lire_flux");
    const int n = s->fichier.read(tampon, (size_t)taille_max);
    journal_rendre_bus();
    if (n < 0) { return -1; }
    return (int32_t)n;
}

/* ===========================================================================
 *  11. Auto-test — implementation de la plateforme (autotest.h §acces materiel)
 *
 *  Ce module ne parle a aucun peripherique : il decrit ce qu'il faut verifier.
 *  Voici les acces. Chacun rend un FAIT, jamais un verdict — le verdict
 *  appartient a autotest.c.
 * ========================================================================= */

static bool at_i2c_present(void* ctx, uint8_t bus, uint8_t adresse)
{
    (void)ctx;
    TwoWire* w = (bus == AUTOTEST_BUS_WIRE1) ? &Wire1 : &Wire;
    if (bus != AUTOTEST_BUS_WIRE1 && !prendre(s_verrou_wire, portMAX_DELAY)) {
        return false;
    }
    w->beginTransmission(adresse);
    const uint8_t r = w->endTransmission();
    if (bus != AUTOTEST_BUS_WIRE1) { rendre(s_verrou_wire); }
    return r == 0u;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LOT V3 — A02 : ACCES BRUTS A L'IDENTITE DE LA CENTRALE
 *
 *  Registres, tels que la fiche QST les donne (sources telechargees, lot L0) :
 *      0x00  WHO_AM_I    = 0x05        — identite du modele, UNE valeur
 *      0x01  REVISION_ID = 0x7C (A) ou 0x79 (C)
 *      0x60  RESET       <- 0xB0       — reset logiciel, 15 ms de reprise
 *
 *  ⚠️ CES DEUX LECTURES SONT DELIBEREMENT ECRITES ICI ET NON PRISES AU PILOTE.
 *  Le pilote `qmi8658.cpp` n'a pas encore tourne quand l'auto-test s'execute —
 *  c'est meme l'auto-test qui decide s'il aura le droit de tourner. Le
 *  protocole (bit 7 a 1 = lecture, MSB d'abord) est le meme, et il est le
 *  meme A DESSEIN : si un jour les deux divergeaient, la table ci-dessous et
 *  le pilote parleraient de deux composants differents.
 * ═══════════════════════════════════════════════════════════════════════════ */

/* ⚠️ L'ORDRE DES BITS DE LA CENTRALE — UNE SEULE DECLARATION, ET C'EST VOULU.
 *
 * MSBFIRST : c'est ce que dit la fiche QMI8658A (Rev D §14.2.1, verbatim
 * « Data is delivered MSB first ») et c'est ce qu'emploie SensorLib, la
 * bibliotheque de l'auteur des cartes LilyGO, sur ce composant.
 *
 * ⚠️ J'AI ECRIT LE CONTRAIRE ICI LE MATIN MEME, ET C'ETAIT FAUX. Sur la foi
 * d'un seul releve (15 h 24 : MSB rendait 0x3E, LSB rendait 0x05) j'ai conclu
 * que le composant repondait en LSB d'abord. Le releve de 16 h 03, meme carte
 * et meme binaire, a rendu 0x05 DANS LES DEUX ORDRES : l'ordre des bits ne
 * discrimine rien sur ce bus. La difference du matin etait reelle mais elle
 * tenait a l'etat du composant, pas a l'ordre des bits. Une correlation vue
 * une fois n'est pas une cause — c'est la faute que ce dossier avait deja
 * commise le 6 aout avec « 0x3E == 0x7C >> 1 ».
 *
 * La constante unique reste, et elle garde tout son sens : `MSBFIRST` etait
 * recopie a l'identique dans six transactions, et repete partout il ne se
 * lisait plus comme un choix mais comme un decor — personne ne l'a fait varier
 * pendant un mois. Une seule declaration rend aussi impossible qu'un chemin
 * (le pilote) diverge d'un autre (l'auto-test), ce qui est arrive. */
/*
 * ⚠️ CONTRADICTION NON RESOLUE, ET ELLE RESTE ECRITE ICI.
 * La fiche QMI8658A (Rev D §14.2.1) dit « Data is delivered MSB first », et
 * SensorLib — la bibliotheque de l'auteur des cartes LilyGO — emploie
 * MSBFIRST sur ce composant. LA MESURE DIT AUTRE CHOSE, et elle le dit
 * beaucoup :
 *
 *   capture 15 h 24   MSB -> 0x3E        LSB -> 0x05 / 0x7C
 *   capture 16 h 03   MSB -> 0x05        LSB -> 0x05 / 0x7C
 *   capture 17 h xx   MSB -> 0x3E        LSB -> 0x05 / 0x7C   (32 lectures,
 *                     quatre passes, parfaitement coherentes)
 *
 * LSBFIRST n'est faux dans AUCUNE capture. MSBFIRST est faux dans deux sur
 * trois. Le choix se fait donc sur ce qui est mesure, pas sur ce qui est
 * suppose — mais SANS pretendre expliquer pourquoi, parce que personne ne le
 * peut aujourd'hui.
 *
 * ⚠️ Et la capture de 16 h 03 n'est pas un bruit qu'on ecarte : elle prouve
 * que la reponse de ce composant DEPEND DE SON ETAT, pas seulement des
 * reglages du bus. Tant que cet etat n'est pas identifie, toute reussite ici
 * peut etre transitoire, et ce commentaire doit rester. La mesure qui
 * trancherait : coupure d'alimentation complete (USB + batterie, 30 s) puis
 * relecture de la passe « pre-sd » a froid, plusieurs fois d'affilee.
 */
static const uint8_t  AIRC_IMU_ORDRE_BITS   = LSBFIRST;

static const uint8_t  AIRC_IMU_REG_WHO_AM_I = 0x00u;
static const uint8_t  AIRC_IMU_REG_REVISION = 0x01u;

/* ⚠️ L'IDENTITE DE L'AUTRE PUCE POSSIBLE — hypothese H4 du 1er septembre 2026.
 * Le schema officiel T-Beam-S3-Supreme (V3.0 comme V3.1) porte DEUX EMPREINTES
 * ALTERNATIVES sur exactement les memes nets : `UX?` QMI8658A et `U?`
 * MPU-6886 — memes SPI_MOSI/SCK/MISO, meme IMU_CS, meme IMU_INT. LilyGO change
 * de reference en cours de production sur cette carte (sa propre
 * documentation annonce deja QMC6310U *ou* QMC6310N *ou* QMC6309 pour le
 * magnetometre).
 *
 * ⚠️ ET CELA EXPLIQUERAIT `r00 = r01` AVEC UNE PUCE PARFAITEMENT VIVANTE : sur
 * un MPU-6886, 0x00 et 0x01 ne sont PAS des registres d'identite. Deux
 * registres reserves peuvent tres bien rendre le meme octet. Son WHO_AM_I est
 * au registre 0x75 et vaut 0x19.
 *
 * ⚠️ Source SECONDAIRE, et c'est dit : `esphome/components/mpu6886/mpu6886.cpp`
 * (`MPU6886_REGISTER_WHO_AM_I = 0x75`, `MPU6886_WHO_AM_I_IDENTIFIER = 0x19`).
 * La fiche InvenSense n'a pas ete ouverte. Une lecture qui rendrait 0x19 devra
 * etre confirmee sur la fiche AVANT d'en conclure quoi que ce soit — et par
 * une photo du boitier, les deux empreintes etant distinctes (LGA 14 broches
 * 2,5 x 3,0 mm contre QFN 24 broches 3 x 3 mm). */
static const uint8_t  AIRC_IMU_REG_WHO_AM_I_MPU = 0x75u;
static const uint8_t  AIRC_IMU_REG_RESET    = 0x60u;
static const uint8_t  AIRC_IMU_RESET_MOTIF  = 0xB0u;
/* FIFO_WTM — seuil de remplissage du FIFO, registre de PURE DONNEE : il ne
 * commande rien, il ne declenche rien, il stocke un nombre. C'est ce qui en
 * fait le seul registre ou le temoin 7 puisse ecrire sans effet de bord, et
 * `qmi8658_init` le reprogramme de toute facon quelques millisecondes plus
 * tard (qmi8658.cpp, REG_FIFO_WTM). */
static const uint8_t  AIRC_IMU_REG_FIFO_WTM = 0x13u;
/* 1 MHz : seconde frequence de la table. Elle n'est PAS une correction — elle
   sert a distinguer « le composant repond mal » de « le bus ne tient pas
   10 MHz », deux causes qui produisent le meme octet faux. */
static const uint32_t AIRC_IMU_SPI_HZ_LENT  = 1000000u;

/* Lecture generale d'UN registre — TOUT ce que la transaction contient est
 * decide par l'appelant, y compris ce qu'on ne changerait jamais en usage
 * normal. C'est la forme dont le diagnostic A02 a besoin :
 *
 *   `bourrage`     octet emis pendant que l'esclave repond. En usage normal
 *                  c'est 0x00 ; le diagnostic le fait VARIER, parce qu'un
 *                  octet recu qui SUIT l'octet emis n'est pas une reponse,
 *                  c'est du couplage entre MOSI et MISO.
 *   `selectionner` false = la transaction est emise SANS JAMAIS ABAISSER CS.
 *                  ⚠️ C'EST LE TEMOIN QUI MANQUAIT A LA TABLE DU 6 AOUT.
 *                  Un composant deselectionne NE PEUT PAS repondre. Si l'octet
 *                  recu est le meme avec et sans selection, alors cet octet ne
 *                  vient pas du QMI8658 — et il n'y a plus rien a chercher du
 *                  cote de la phase, de la vitesse ou de l'identite.
 *
 * ⚠️ NE PREND AUCUN VERROU : c'est l'appelant qui tient le bus, sur toute la
 *    duree de sa sequence. Une lecture d'identite entrecoupee d'un acces carte
 *    SD rendrait un octet faux, et c'est justement l'octet qu'on examine. */
static uint8_t imu_lire_registre_general(uint8_t reg, uint32_t hz, uint8_t mode,
                                         uint8_t bourrage, bool selectionner)
{
    s_spi_partage.beginTransaction(SPISettings(hz, AIRC_IMU_ORDRE_BITS, mode));
    if (selectionner) { digitalWrite(AIRC_BR_IMU_CS, LOW); }
    (void)s_spi_partage.transfer((uint8_t)(reg | 0x80u));   /* bit 7 = lecture */
    const uint8_t lu = s_spi_partage.transfer(bourrage);
    if (selectionner) { digitalWrite(AIRC_BR_IMU_CS, HIGH); }
    s_spi_partage.endTransaction();
    return lu;
}

/* La forme d'usage : CS abaisse, bourrage a zero. */
static uint8_t imu_lire_registre_brut(uint8_t reg, uint32_t hz, uint8_t mode)
{
    return imu_lire_registre_general(reg, hz, mode, 0x00u, true);
}

/* --- TEMOIN 10 : L'ORDRE DES BITS — l'axe jamais essaye -------------------
 *
 * ⚠️ CE QUE LE BALAYAGE DU 1er SEPTEMBRE 2026 A MONTRE, ET QUI DESIGNE CET AXE.
 * En MODE2, le registre 0x00 rend 0xA0. Or 0xA0 est le MIROIR BINAIRE EXACT de
 * 0x05, la valeur de WHO_AM_I annoncee par la fiche QST :
 *       0x05 = 0000 0101      miroir -> 1010 0000 = 0xA0
 * Un miroir d'octet ENTIER n'est pas un defaut de phase d'horloge ni de
 * vitesse — aucun des deux ne renverse un octet. C'est la signature d'un
 * ORDRE DE BITS : `SPISettings(hz, AIRC_IMU_ORDRE_BITS, mode)` contre un composant qui
 * attend, ou qui repond, en LSB d'abord.
 *
 * Tout le dossier A02 depuis le 6 aout a fait varier trois parametres — la
 * phase (mal : MODE0 et MODE3 echantillonnent sur le meme front), la vitesse,
 * l'etat de reset — et JAMAIS celui-la. `MSBFIRST` est ecrit en dur dans les
 * six endroits du fichier qui ouvrent une transaction vers la centrale.
 *
 * Ce temoin essaie les HUIT combinaisons : 4 modes x 2 ordres de bits. Il
 * n'ecrit rien, il ne corrige rien : il imprime, et l'humain lit. */
static uint8_t imu_lire_registre_ordre(uint8_t reg, uint32_t hz, uint8_t mode,
                                       uint8_t ordre)
{
    uint8_t recu = 0xFFu;
    s_spi_partage.beginTransaction(SPISettings(hz, ordre, mode));
    digitalWrite(AIRC_BR_IMU_CS, LOW);
    (void)s_spi_partage.transfer((uint8_t)(0x80u | (reg & 0x7Fu)));
    recu = s_spi_partage.transfer(0x00u);
    digitalWrite(AIRC_BR_IMU_CS, HIGH);
    s_spi_partage.endTransaction();
    return recu;
}

static void imu_diag_ordre_bits(void)
{
    static const uint8_t k_mode[4]  = { SPI_MODE0, SPI_MODE1, SPI_MODE2, SPI_MODE3 };
    static const char*   k_nmode[4] = { "MODE0", "MODE1", "MODE2", "MODE3" };
    static const uint8_t k_ordre[2] = { MSBFIRST, LSBFIRST };
    static const char*   k_nordre[2] = { "MSB", "LSB" };

    Serial.println("[diag imu] ==== TEMOIN 10 : ordre des bits x mode ====");
    Serial.println("[diag imu] ordre  attendu par la fiche QST : "
                   "r00 = 0x05 (WHO_AM_I), r01 = 0x7C (REVISION A)");
    for (uint8_t o = 0u; o < 2u; ++o) {
        for (uint8_t m = 0u; m < 4u; ++m) {
            const uint8_t r00 = imu_lire_registre_ordre(
                AIRC_IMU_REG_WHO_AM_I, AIRC_IMU_SPI_HZ_LENT, k_mode[m], k_ordre[o]);
            const uint8_t r01 = imu_lire_registre_ordre(
                AIRC_IMU_REG_REVISION, AIRC_IMU_SPI_HZ_LENT, k_mode[m], k_ordre[o]);
            const bool touche = (r00 == 0x05u);
            Serial.printf("[diag imu] ordre  %s %s  r00=0x%02X  r01=0x%02X%s\n",
                          k_nordre[o], k_nmode[m],
                          (unsigned)r00, (unsigned)r01,
                          touche ? "   <<<<<< WHO_AM_I CORRECT" : "");
            Serial.flush();
        }
    }
    Serial.println("[diag imu] ==== fin du temoin 10 ====");
    Serial.flush();
}

/* Lecture EN RAFALE de `nb` octets a partir de `reg`, en UNE transaction.
 * Sert au diagnostic : huit registres consecutifs lus d'affilee montrent la
 * FORME de ce que rend MISO. Huit fois le meme octet, c'est une ligne qui ne
 * porte aucune information ; huit octets differents, c'est un composant qui
 * repond. Le resultat ne depend pas de l'auto-increment du QMI8658 (CTRL1
 * bit 6) : s'il est inactif, le composant repete le meme registre — et huit
 * repetitions D'UN OCTET PLAUSIBLE ne se confondent pas avec huit repetitions
 * d'un octet de repos, parce que le temoin « CS jamais abaisse » ci-dessus
 * tranche entre les deux. */
static void imu_lire_rafale(uint8_t reg, uint32_t hz, uint8_t mode,
                            uint8_t *dest, uint8_t nb)
{
    s_spi_partage.beginTransaction(SPISettings(hz, AIRC_IMU_ORDRE_BITS, mode));
    digitalWrite(AIRC_BR_IMU_CS, LOW);
    (void)s_spi_partage.transfer((uint8_t)(reg | 0x80u));
    for (uint8_t i = 0u; i < nb; ++i) {
        dest[i] = s_spi_partage.transfer((uint8_t)0x00u);
    }
    digitalWrite(AIRC_BR_IMU_CS, HIGH);
    s_spi_partage.endTransaction();
}

/* Emet EXACTEMENT les `nb` octets fournis, et enregistre en regard les `nb`
 * octets recus — Y COMPRIS CELUI RECU PENDANT LA PHASE D'ADRESSE, que toutes
 * les lectures ci-dessus jettent avec `(void)`.
 *
 * ⚠️ C'EST CET OCTET-LA QUI MANQUAIT A LA TABLE DU 6 AOUT, ET IL EST GRATUIT.
 *    Pendant la phase d'adresse, AUCUN esclave SPI ne repond encore : il est en
 *    train de recevoir la question. Ce qui remonte sur MISO a cet instant est
 *    donc, par construction, l'etat de repos de la piste.
 *      · cet octet vaut deja 0x3E  -> 0x3E est ce que rend la ligne quand
 *        personne ne parle, et les douze lectures du 6 aout n'ont jamais
 *        mesure la centrale ;
 *      · cet octet differe de l'octet de donnee -> la ligne CHANGE d'etat entre
 *        la question et la reponse, donc quelque chose repond.
 *    Aucune autre mesure du lot ne separe ces deux cas aussi directement.
 *
 * ⚠️ NE PREND AUCUN VERROU : c'est l'appelant qui tient le bus, comme pour
 *    toutes les primitives de ce bloc. */
static void imu_transaction_tracee(const uint8_t *emis, uint8_t *recus,
                                   uint8_t nb, uint32_t hz, uint8_t mode,
                                   bool selectionner)
{
    s_spi_partage.beginTransaction(SPISettings(hz, AIRC_IMU_ORDRE_BITS, mode));
    if (selectionner) { digitalWrite(AIRC_BR_IMU_CS, LOW); }
    for (uint8_t i = 0u; i < nb; ++i) {
        recus[i] = s_spi_partage.transfer(emis[i]);
    }
    if (selectionner) { digitalWrite(AIRC_BR_IMU_CS, HIGH); }
    s_spi_partage.endTransaction();
}

static void imu_ecrire_registre_brut(uint8_t reg, uint8_t valeur,
                                     uint32_t hz, uint8_t mode)
{
    s_spi_partage.beginTransaction(SPISettings(hz, AIRC_IMU_ORDRE_BITS, mode));
    digitalWrite(AIRC_BR_IMU_CS, LOW);
    (void)s_spi_partage.transfer((uint8_t)(reg & 0x7Fu));   /* bit 7 = ecriture */
    (void)s_spi_partage.transfer(valeur);
    digitalWrite(AIRC_BR_IMU_CS, HIGH);
    s_spi_partage.endTransaction();
}

/* Lecture brute de WHO_AM_I (registre 0x00) — la primitive de l'auto-test. */
static bool at_qmi8658_identifiant(void* ctx, uint8_t* id)
{
    (void)ctx;
    if (id == NULL) { return false; }
    if (!prendre(s_verrou_spi, portMAX_DELAY)) { return false; }
    const uint8_t lu = imu_lire_registre_brut(AIRC_IMU_REG_WHO_AM_I,
                                              AIRC_IMU_SPI_HZ, SPI_MODE0);
    rendre(s_verrou_spi);
    *id = lu;
    return true;
}

/* Lecture brute de REVISION_ID (registre 0x01).
 * ⚠️ FOURNIE A L'AUTO-TEST POUR ETRE IMPRIMEE, PAS POUR ETRE COMPAREE. Les
 *    fiches QST donnent 0x7C et 0x79 pour la meme puce : une grandeur qui a
 *    plusieurs valeurs legitimes ne peut pas servir de controle d'identite.
 *    Elle sert a une chose et une seule : mettre les deux octets cote a cote
 *    dans la capture de recette, pour que A02 se tranche sur des faits. */
static bool at_qmi8658_revision(void* ctx, uint8_t* revision)
{
    (void)ctx;
    if (revision == NULL) { return false; }
    if (!prendre(s_verrou_spi, portMAX_DELAY)) { return false; }
    const uint8_t lu = imu_lire_registre_brut(AIRC_IMU_REG_REVISION,
                                              AIRC_IMU_SPI_HZ, SPI_MODE0);
    rendre(s_verrou_spi);
    *revision = lu;
    return true;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LOT V3 — A02 : LA TABLE, AVANT TOUTE CORRECTION (regle 2)
 *
 *  ETAT DES FAITS AU 6 AOUT 2026, ET RIEN DE PLUS :
 *    · le silicium rend 0x3E au registre 0x00 ;
 *    · la fiche dit 0x05 a ce registre, et 0x7C / 0x79 au registre 0x01 ;
 *    · l'auto-test compare le registre 0x00 a 0x7C, donc a une REVISION ;
 *    · 0x3E == 0x7C >> 1, EXACTEMENT.
 *
 *  ⚠️ CE DERNIER POINT EST UN FAIT ARITHMETIQUE, PAS UNE CONCLUSION. Un
 *  decalage d'un bit vers la droite est la signature d'une phase d'horloge
 *  fausse : en CPHA errone, le maitre echantillonne un demi-coup d'horloge
 *  trop tot, chaque bit glisse d'un rang et le bit de poids faible est perdu.
 *  Mais une collision sur 256 valeurs reste possible, et 0x3E n'est ni un
 *  WHO_AM_I ni une revision connue. TROIS causes restent ouvertes :
 *    (a) phase d'horloge fausse — un vrai octet, mal echantillonne ;
 *    (b) le composant n'est pas celui qu'on croit ;
 *    (c) le composant est encore en I2C et ce qui sort de MISO n'est pas une
 *        reponse au registre demande.
 *
 *  ⚠️ POURQUOI LES DEUX REGISTRES SONT LUS DANS CHAQUE CONDITION, ET PAS
 *  SEULEMENT LE 0x00 — c'est ce qui rend la table decisive.
 *  Sous l'hypothese (a), TOUT octet lu est decale d'un rang. Le registre 0x00
 *  contient 0x05 d'apres la fiche ; decale, il rendrait 0x02, PAS 0x3E. Or
 *  0x3E est le decale de 0x7C, qui est le contenu du registre 0x01. Le
 *  decalage seul n'explique donc PAS l'observation : il faudrait en plus que
 *  le composant ait rendu le contenu du registre 0x01 quand on lui demandait
 *  le 0x00. Lire les deux registres dans la MEME condition separe les cas :
 *    · r00=0x05 et r01=0x7C ou 0x79  -> cette condition est la bonne ;
 *    · r00=0x02 et r01=0x3E          -> decalage d'un rang sur les DEUX :
 *                                       hypothese (a) etablie ;
 *    · r00=0x3E et r01=0x7C          -> le composant DISTINGUE les deux
 *                                       registres et rend 0x7C correctement :
 *                                       le bus et la phase vont bien, et
 *                                       l'anomalie est propre au CONTENU du
 *                                       registre 0x00 — cela oriente vers (b) ;
 *    · r00 = r01 dans toute condition -> MISO ne suit pas l'adresse du tout.
 *
 *  ⚠️ AUCUNE DES TROIS NE SE TRANCHE PAR LE RAISONNEMENT. Ce bloc N'AJUSTE
 *  RIEN — il n'y a ici ni changement de mode, ni changement de frequence, ni
 *  changement de constante attendue. Il LIT et IMPRIME, dans huit conditions
 *  par passe, et il refait la passe apres chaque reset logiciel. C'est la
 *  table qui tranchera, et elle tranchera dans la capture de recette.
 *
 *  Cout : 48 lectures et 2 ecritures d'un octet, moins de 2 ms au total.
 * ═══════════════════════════════════════════════════════════════════════════ */

static void imu_impulsion_cs(void)
{
    /* ⚠️ CAUSE (c) : le QMI8658 sort de reset sur son interface I2C et ne
       bascule en SPI qu'apres avoir vu un front DESCENDANT sur CS. Or setup()
       met CS a HIGH (principal.cpp, section « bus SPI ») et ne le redescend
       qu'a la premiere transaction — la bascule et la premiere lecture utile
       ont donc lieu dans le MEME echange. Si le composant a besoin d'un front
       prealable, cette premiere lecture est perdue, et c'est elle qu'on
       examine depuis deux jours.
       Trois fronts descendants sont emis ici, bus au repos, AVANT toute
       lecture : si la table « vierge » ci-dessous devient lisible alors que le
       releve du 6 aout ne l'etait pas, la cause (c) est etablie. */
    for (uint8_t i = 0u; i < 3u; ++i) {
        digitalWrite(AIRC_BR_IMU_CS, LOW);
        delayMicroseconds(10);
        digitalWrite(AIRC_BR_IMU_CS, HIGH);
        delayMicroseconds(10);
    }
}

/* Une passe = les huit lectures : {registre 0x00, 0x01} x {MODE0, MODE3}
 * x {10 MHz, 1 MHz}. Format a colonnes fixes : la capture doit se lire d'un
 * coup d'oeil, sans reformater. */
static void imu_diag_passe(const char* etiquette)
{
    /* ⚠️ LES QUATRE MODES, ET C'EST LE CORRECTIF DU 1er SEPTEMBRE 2026.
     *
     * Ce banc n'essayait que MODE0 et MODE3, et douze lectures identiques
     * avaient servi a conclure « ce n'est pas la phase d'horloge ». LA
     * CONCLUSION ETAIT FAUSSE, parce que L'ESSAI NE TESTAIT PAS LA PHASE :
     *   MODE0 = CPOL 0 / CPHA 0     MODE3 = CPOL 1 / CPHA 1
     * Ces deux-la echantillonnent sur le MEME front relatif (le premier de
     * chaque periode de bit) ; ils ne different que par la polarite au repos.
     * Les deux seuls modes qui decalent l'echantillonnage d'un demi-bit —
     * MODE1 (CPOL 0 / CPHA 1) et MODE2 (CPOL 1 / CPHA 0) — n'ont JAMAIS ete
     * essayes. Varier douze fois un parametre qu'on ne fait pas varier, c'est
     * exactement produire une valeur fausse d'apparence juste.
     *
     * ⚠️ ET LE BALAYAGE 0x00-0x7F DESIGNE PRECISEMENT CE DEFAUT : les valeurs
     * non nulles sortent PAR PAIRES (N, N+1) portant le meme octet, donc le
     * composant decode `adresse >> 1` — il perd un bit. Et 0x3E << 1 = 0x7C,
     * c'est-a-dire exactement le REVISION_ID de la fiche QMI8658A. Adresse
     * decalee d'un bit ET donnee decalee d'un bit : un coup d'horloge de trop.
     * C'est la signature d'une phase d'echantillonnage fausse. */
    static const uint8_t  k_mode[4] = { SPI_MODE0, SPI_MODE1, SPI_MODE2, SPI_MODE3 };
    static const char*    k_nom[4]  = { "MODE0", "MODE1", "MODE2", "MODE3" };
    const uint32_t        k_hz[2]   = { AIRC_IMU_SPI_HZ, AIRC_IMU_SPI_HZ_LENT };

    for (uint8_t m = 0u; m < 4u; ++m) {
        for (uint8_t f = 0u; f < 2u; ++f) {
            const uint8_t r00 = imu_lire_registre_brut(AIRC_IMU_REG_WHO_AM_I,
                                                       k_hz[f], k_mode[m]);
            const uint8_t r01 = imu_lire_registre_brut(AIRC_IMU_REG_REVISION,
                                                       k_hz[f], k_mode[m]);
            /* H4 : et si ce n'etait pas un QMI8658 ? 0x75 = WHO_AM_I du
               MPU-6886, l'empreinte alternative du schema. Une lecture de
               plus, au meme prix que les deux autres. */
            const uint8_t r75 = imu_lire_registre_brut(AIRC_IMU_REG_WHO_AM_I_MPU,
                                                       k_hz[f], k_mode[m]);
            Serial.printf("[diag imu] %-6s %s %8lu Hz  r00=0x%02X  r01=0x%02X  "
                          "r75=0x%02X%s\n",
                          etiquette, k_nom[m], (unsigned long)k_hz[f],
                          (unsigned)r00, (unsigned)r01, (unsigned)r75,
                          (r00 == 0x05u) ? "  <<<<<< QMI8658 IDENTIFIE !"
                        : (r75 == 0x19u) ? "  <<< MPU-6886 !" : "");
            Serial.flush();
        }
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LOT A02 — CE QUE LA TABLE DU 6 AOUT A DEJA TUE, ET CE QU'ELLE A OUVERT
 *
 *  DOUZE LECTURES, TOUTES A 0x3E, r00 COMME r01 :
 *    {reg 0x00, reg 0x01} x {MODE0, MODE3} x {10 MHz, 1 MHz}
 *    x {vierge, apres reset MODE3, apres reset MODE0}
 *
 *  Trois hypotheses sont mortes ensemble : ce n'est ni la phase d'horloge
 *  (MODE0 = MODE3), ni la vitesse (10 MHz = 1 MHz), ni un etat a reinitialiser
 *  (avant = apres).
 *
 *  ⚠️⚠️ MAIS LA CONCLUSION QUI SUIVAIT ICI ETAIT TROP FORTE, ET ELLE EST
 *  RETIREE (1er septembre 2026). Elle disait : « r00 = r01, DEUX REGISTRES
 *  DIFFERENTS NE PEUVENT PAS PORTER LE MEME OCTET, la lecture n'adresse aucun
 *  registre. » Deux faits la defont :
 *
 *   - `SPI.transfer(uint8_t)` d'arduino-esp32 est UNE TRANSACTION MATERIELLE
 *     DE 8 BITS PAR APPEL (`esp32-hal-spi.c`, `spiTransferByteNL` :
 *     `usr_mosi_dbitlen = 7`, puis attente de fin), meme a l'interieur d'un CS
 *     maintenu bas par logiciel. L'HORLOGE S'ARRETE ENTRE CHAQUE OCTET. Donc
 *     tout artefact qui se repete a l'identique a chaque fenetre de huit coups
 *     d'horloge rend le meme octet partout — sans qu'aucun composant ne
 *     reponde, et sans que cela dise quoi que ce soit sur l'adressage.
 *   - le schema porte DEUX empreintes alternatives sur ces nets (QMI8658A et
 *     MPU-6886). Sur un MPU-6886, 0x00 et 0x01 ne sont pas des registres
 *     d'identite : deux registres reserves rendant le meme octet est le
 *     comportement NORMAL d'une puce vivante. D'ou la lecture de 0x75 ajoutee
 *     a `imu_diag_passe`.
 *
 *  Ce que la table etablit reellement, et rien de plus : LE COMPOSANT NE REPOND
 *  PAS CORRECTEMENT. Pourquoi, reste ouvert.
 *
 *  ⚠️ CE QUE LA TABLE NE DISAIT PAS, ET QUI EST LA VRAIE QUESTION : d'ou vient
 *  0x3E ? Elle ne comportait AUCUN TEMOIN. Elle a lu douze fois dans la meme
 *  condition materielle — CS abaisse, MISO en l'air, bourrage a zero — et une
 *  mesure sans temoin ne peut designer personne.
 *
 *  Les HUIT mesures ci-dessous sont ces temoins. Chacune repond a UNE question
 *  par OUI ou par NON, et aucune ne coute plus de quelques microsecondes.
 *  Une seule ecrit (le temoin 7), et elle est suivie d'un reset. Aucune ne
 *  corrige quoi que ce soit : ce lot n'a le droit de rien changer tant que ces
 *  valeurs n'ont pas ete imprimees ET LUES (regle 2).
 *
 *  ⚠️ PREMIERE HYPOTHESE DU CAHIER DE CHARGE DU LOT : « le pilote emet N nu au
 *  lieu de N | 0x80, donc il ECRIT au lieu de lire ». La relecture dit non —
 *  `imu_lire_registre_general` ci-dessus emet `reg | 0x80` et
 *  `qmi8658.cpp:lire_registres` emet `reg | 0x80`, les deux, depuis toujours.
 *  ⚠️ MAIS UNE RELECTURE N'EST PAS UNE MESURE, et la regle 2 ne connait que les
 *  mesures. Le temoin 0 imprime donc les octets REELLEMENT EMIS a cote des
 *  octets recus : la piste ne sera close que quand la capture montrera 80 et 81
 *  dans la colonne `emis`. C'est ecrit ici parce qu'une hypothese eliminee doit
 *  rester eliminee — et parce qu'elle doit l'etre par la bonne raison.
 *
 *  ⚠️ DEUX FAITS ARITHMETIQUES SUR 0x3E, ET CE SONT DES FAITS, PAS DES
 *  CONCLUSIONS :
 *      0x7C >> 1          = 0x3E    (decalage d'un rang)
 *      miroir_bits(0x7C)  = 0x3E    (0111 1100 lu a l'envers = 0011 1110)
 *  Le second n'avait jamais ete note. Il ouvre une piste que ni le mode, ni la
 *  vitesse, ni le reset ne couvraient : L'ORDRE DES BITS. Les deux relations
 *  tiennent en meme temps parce que 0x7C est presque symetrique — c'est
 *  precisement pourquoi aucune des deux ne demontre quoi que ce soit seule.
 *  ⚠️ Et aucune des deux n'explique r00 = r01 : quel que soit le mauvais
 *  traitement subi par l'octet, deux registres differents devraient rester
 *  differents apres traitement. Ces deux faits sont donc consignes pour la
 *  capture, et ils ne dictent aucune correction.
 * ═══════════════════════════════════════════════════════════════════════════ */

/* --- TEMOIN 0 : LES OCTETS EMIS, IMPRIMES EN REGARD DES OCTETS RECUS ------
 * Le cahier de charge du lot exige de VERIFIER CE QUE LE PILOTE EMET, octet par
 * octet, et de l'imprimer. Ce n'etait fait nulle part : la table du 6 aout
 * n'imprimait que ce qui revient, et l'octet emis restait une affirmation de
 * commentaire.
 *
 * ⚠️ LA PREMIERE HYPOTHESE DU CAHIER DE CHARGE — « le pilote emet N nu au lieu
 *    de N | 0x80, donc il ECRIT au lieu de lire, ce qui expliquerait
 *    exactement r00 = r01 » — se tranche ICI et par la capture, plus par la
 *    relecture d'un commentaire. Si la colonne `emis` porte 80 puis 81, le bit
 *    de lecture EST arme sur le fil et cette piste est close par la mesure.
 *
 * Trois octets et non deux : le troisieme sort UN REGISTRE PLUS LOIN si
 * l'auto-increment est actif (CTRL1 bit 6, actif par defaut a la sortie de
 * reset). Deux octets de donnee identiques la ou deux registres consecutifs
 * sont demandes, c'est la meme signature que r00 = r01, obtenue en UNE
 * transaction au lieu de deux — donc sans que rien ne puisse s'etre passe
 * entre-temps. */
static void imu_diag_octets(void)
{
    static const uint8_t k_reg[2] = { AIRC_IMU_REG_WHO_AM_I,
                                      AIRC_IMU_REG_REVISION };
    for (uint8_t s = 0u; s < 2u; ++s) {
        const bool selection = (s == 0u);
        for (uint8_t r = 0u; r < 2u; ++r) {
            uint8_t emis[3];
            uint8_t recus[3] = { 0u, 0u, 0u };
            emis[0] = (uint8_t)(k_reg[r] | 0x80u);  /* bit 7 arme = LECTURE */
            emis[1] = 0x00u;
            emis[2] = 0x00u;
            imu_transaction_tracee(emis, recus, 3u,
                                   AIRC_IMU_SPI_HZ, SPI_MODE0, selection);
            Serial.printf("[diag imu] octets   %s reg=0x%02X "
                          "emis=[%02X %02X %02X] recus=[%02X %02X %02X]\n",
                          selection ? "CS_BAS " : "CS_HAUT",
                          (unsigned)k_reg[r],
                          (unsigned)emis[0], (unsigned)emis[1], (unsigned)emis[2],
                          (unsigned)recus[0], (unsigned)recus[1],
                          (unsigned)recus[2]);
        }
    }
    Serial.flush();
}

/* --- TEMOIN 1 : l'octet vient-il seulement du QMI8658 ? -------------------
 * La MEME transaction, une fois CS abaisse, une fois CS JAMAIS abaisse.
 * Un composant deselectionne ne repond pas — c'est la seule chose que le
 * protocole SPI garantisse sans reserve. Si les deux colonnes portent le meme
 * octet, cet octet n'est pas une reponse du QMI8658, et tout ce qu'on a cru
 * mesurer depuis deux jours porte sur autre chose que la centrale. */
static void imu_diag_temoin_cs(void)
{
    const uint8_t sel00 = imu_lire_registre_general(AIRC_IMU_REG_WHO_AM_I,
                                                    AIRC_IMU_SPI_HZ, SPI_MODE0,
                                                    0x00u, true);
    const uint8_t sel01 = imu_lire_registre_general(AIRC_IMU_REG_REVISION,
                                                    AIRC_IMU_SPI_HZ, SPI_MODE0,
                                                    0x00u, true);
    const uint8_t nsel00 = imu_lire_registre_general(AIRC_IMU_REG_WHO_AM_I,
                                                     AIRC_IMU_SPI_HZ, SPI_MODE0,
                                                     0x00u, false);
    const uint8_t nsel01 = imu_lire_registre_general(AIRC_IMU_REG_REVISION,
                                                     AIRC_IMU_SPI_HZ, SPI_MODE0,
                                                     0x00u, false);

    Serial.printf("[diag imu] temoin-cs  CS_BAS  r00=0x%02X r01=0x%02X\n",
                  (unsigned)sel00, (unsigned)sel01);
    Serial.printf("[diag imu] temoin-cs  CS_HAUT r00=0x%02X r01=0x%02X\n",
                  (unsigned)nsel00, (unsigned)nsel01);
    /* La conclusion est ECRITE, pas laissee au lecteur : c'est ce qui distingue
       une capture exploitable d'un mur de chiffres. */
    Serial.printf("[diag imu] temoin-cs  VERDICT : %s\n",
                  (sel00 == nsel00 && sel01 == nsel01)
                      ? "identique sans selection -> l'octet NE VIENT PAS DE L'IMU"
                      : "la selection change l'octet -> quelque chose repond a CS");
    Serial.flush();
}

/* --- TEMOIN 2 : quelqu'un tire-t-il MISO ? -------------------------------
 * On arme la resistance de tirage INTERNE de l'ESP32 sur MISO, une fois vers
 * le haut, une fois vers le bas, et on refait la meme lecture.
 *   · l'octet suit le tirage (0xFF puis 0x00) -> PERSONNE ne tient la ligne.
 *     Elle est en l'air, et l'octet lu n'est qu'un motif de repos.
 *   · l'octet ne bouge pas -> un composant tient reellement MISO, et il rend
 *     bel et bien 0x3E, quelle que soit l'adresse demandee.
 * Les deux verdicts envoient sur des pistes opposees, et rien d'autre ne les
 * separe : c'est la mesure la plus decisive de ce lot.
 *
 * `gpio_set_pull_mode` et non `pinMode` : elle ne touche QUE les resistances,
 * et laisse la broche attachee a la matrice SPI. `pinMode` la detacherait, et
 * on ne lirait plus rien du tout — on aurait fabrique le resultat. */
static void imu_diag_tirage_miso(void)
{
    const gpio_num_t miso = (gpio_num_t)AIRC_BR_SPI2_MISO;

    (void)gpio_set_pull_mode(miso, GPIO_PULLUP_ONLY);
    delayMicroseconds(200);
    const uint8_t haut00 = imu_lire_registre_brut(AIRC_IMU_REG_WHO_AM_I,
                                                  AIRC_IMU_SPI_HZ, SPI_MODE0);
    const uint8_t haut01 = imu_lire_registre_brut(AIRC_IMU_REG_REVISION,
                                                  AIRC_IMU_SPI_HZ, SPI_MODE0);

    (void)gpio_set_pull_mode(miso, GPIO_PULLDOWN_ONLY);
    delayMicroseconds(200);
    const uint8_t bas00 = imu_lire_registre_brut(AIRC_IMU_REG_WHO_AM_I,
                                                 AIRC_IMU_SPI_HZ, SPI_MODE0);
    const uint8_t bas01 = imu_lire_registre_brut(AIRC_IMU_REG_REVISION,
                                                 AIRC_IMU_SPI_HZ, SPI_MODE0);

    /* ⚠️ REMISE EN L'ETAT, SANS CONDITION. Laisser un tirage arme sur MISO
       fausserait la carte SD et le pilote pour tout le reste du demarrage —
       on aurait echange un defaut connu contre un defaut invisible. */
    (void)gpio_set_pull_mode(miso, GPIO_FLOATING);
    delayMicroseconds(200);

    Serial.printf("[diag imu] tirage    MISO_HAUT r00=0x%02X r01=0x%02X\n",
                  (unsigned)haut00, (unsigned)haut01);
    Serial.printf("[diag imu] tirage    MISO_BAS  r00=0x%02X r01=0x%02X\n",
                  (unsigned)bas00, (unsigned)bas01);
    Serial.printf("[diag imu] tirage    VERDICT : %s\n",
                  (haut00 != bas00 || haut01 != bas01)
                      ? "l'octet SUIT le tirage -> MISO EN L'AIR, personne ne repond"
                      /* ⚠️ NE DIT PLUS « un composant TIENT la ligne » : ce
                         serait une valeur fausse d'apparence juste. Le tirage
                         interne de l'ESP32-S3 vaut ~45 kOhm ; MISO porte deja
                         un tirage EXTERNE de 10 kOhm (R9 vers B_LDO1, a
                         travers la diode de Q9). 10 kOhm bat 45 kOhm : l'octet
                         resisterait au tirage MEME SI PERSONNE ne repondait.
                         Ce temoin ne discrimine donc rien a lui seul — il
                         disculpe seulement « MISO totalement en l'air ». */
                      : "l'octet resiste au tirage -> attendu : R9 (10 kOhm) "
                        "bat le tirage interne (45 kOhm). NE CONCLUT RIEN sur "
                        "la presence d'un composant.");
    Serial.flush();
}

/* --- TEMOIN 3 : l'octet recu suit-il l'octet emis ? ----------------------
 * Meme lecture, quatre bourrages differents. Si l'octet recu recopie ou suit
 * l'octet emis, MISO est couple a MOSI (diaphonie, court-circuit, ou broche
 * mal affectee) et il n'y a aucun composant au bout du fil. */
static void imu_diag_bourrage(void)
{
    static const uint8_t k_bourrage[4] = { 0x00u, 0xFFu, 0xAAu, 0x55u };
    for (uint8_t i = 0u; i < 4u; ++i) {
        const uint8_t lu = imu_lire_registre_general(AIRC_IMU_REG_WHO_AM_I,
                                                     AIRC_IMU_SPI_HZ, SPI_MODE0,
                                                     k_bourrage[i], true);
        Serial.printf("[diag imu] bourrage  emis=0x%02X -> r00=0x%02X\n",
                      (unsigned)k_bourrage[i], (unsigned)lu);
    }
    Serial.flush();
}

/* --- TEMOIN 4 : la forme de ce que rend la ligne ------------------------- */
static void imu_diag_rafale(void)
{
    uint8_t o[8];
    memset(o, 0, sizeof o);
    imu_lire_rafale(AIRC_IMU_REG_WHO_AM_I, AIRC_IMU_SPI_HZ, SPI_MODE0, o, 8u);
    Serial.printf("[diag imu] rafale    0x00..0x07 : "
                  "%02X %02X %02X %02X %02X %02X %02X %02X\n",
                  o[0], o[1], o[2], o[3], o[4], o[5], o[6], o[7]);
    Serial.flush();
}

/* --- TEMOIN 5 : les deux selections bougent-elles VRAIMENT ? -------------
 * On relit le NIVEAU DE LA PATTE, pas le registre de sortie : une broche
 * declaree en sortie qui ne bouge pas (court-circuit, patte non cablee,
 * fonction alternative accaparee) rend le meme niveau quoi qu'on ecrive. Une
 * CS qui ne descend jamais est un composant qui n'est jamais interroge — et
 * c'est indiscernable, depuis le logiciel, d'un composant absent.
 * ⚠️ La broche est remise en SORTIE SIMPLE a la fin : la laisser en
 *    entree-sortie ferait consommer un etage d'entree pour rien tout le run. */
static void imu_diag_broches(void)
{
    const gpio_num_t cs_imu = (gpio_num_t)AIRC_BR_IMU_CS;
    const gpio_num_t cs_sd  = (gpio_num_t)AIRC_BR_SD_CS;

    (void)gpio_set_direction(cs_imu, GPIO_MODE_INPUT_OUTPUT);
    (void)gpio_set_direction(cs_sd,  GPIO_MODE_INPUT_OUTPUT);

    digitalWrite(AIRC_BR_IMU_CS, LOW);
    delayMicroseconds(50);
    const int imu_bas = digitalRead(AIRC_BR_IMU_CS);
    digitalWrite(AIRC_BR_IMU_CS, HIGH);
    delayMicroseconds(50);
    const int imu_haut = digitalRead(AIRC_BR_IMU_CS);

    /* La CS de la carte SD n'est PAS pilotee ici : on la LIT telle qu'elle est,
       parce qu'une CS de carte SD restee basse expliquerait a elle seule que
       les transactions de l'IMU recoivent les reponses de la carte. */
    const int sd_niveau = digitalRead(AIRC_BR_SD_CS);

    (void)gpio_set_direction(cs_imu, GPIO_MODE_OUTPUT);
    (void)gpio_set_direction(cs_sd,  GPIO_MODE_OUTPUT);
    digitalWrite(AIRC_BR_IMU_CS, HIGH);
    digitalWrite(AIRC_BR_SD_CS,  HIGH);

    Serial.printf("[diag imu] broches   CS_IMU(%d) ecrit_bas->lu=%d "
                  "ecrit_haut->lu=%d  %s\n",
                  (int)AIRC_BR_IMU_CS, imu_bas, imu_haut,
                  (imu_bas == 0 && imu_haut == 1) ? "SUIT"
                                                  : "NE SUIT PAS — patte morte ?");
    Serial.printf("[diag imu] broches   CS_SD(%d) au repos lu=%d  %s\n",
                  (int)AIRC_BR_SD_CS, sd_niveau,
                  (sd_niveau == 1) ? "haut (carte SD hors bus)"
                                   : "BAS — la carte SD est encore selectionnee");
    Serial.flush();
}

/* --- TEMOIN 6 : la carte SD lache-t-elle la ligne ? ----------------------
 * Piege classique du SPI partage : certaines cartes ne relachent leur sortie
 * qu'apres huit coups d'horloge SUPPLEMENTAIRES, CS deja remonte. Tant qu'elle
 * tient MISO, toute lecture de l'IMU rend un octet de la carte SD — un octet
 * constant, identique pour tous les registres, exactement ce qu'on observe.
 * On emet donc des coups d'horloge a vide, TOUTES SELECTIONS HAUTES, puis on
 * relit. Si l'octet change, la carte SD tenait la ligne.
 * ⚠️ TRENTE-DEUX coups et non huit : huit est le minimum cite par les notes
 *    d'application, quatre fois plus ne coute rien et couvre les cartes qui en
 *    demandent davantage. Le message imprime dit le nombre REEL — un compte
 *    faux dans la capture ferait chercher au mauvais endroit. */
static void imu_diag_relacher_sd(void)
{
    const uint8_t avant = imu_lire_registre_brut(AIRC_IMU_REG_WHO_AM_I,
                                                 AIRC_IMU_SPI_HZ, SPI_MODE0);

    digitalWrite(AIRC_BR_SD_CS,  HIGH);
    digitalWrite(AIRC_BR_IMU_CS, HIGH);
    s_spi_partage.beginTransaction(SPISettings(AIRC_IMU_SPI_HZ_LENT,
                                               AIRC_IMU_ORDRE_BITS, SPI_MODE0));
    for (uint8_t i = 0u; i < 4u; ++i) { (void)s_spi_partage.transfer(0xFFu); }
    s_spi_partage.endTransaction();

    const uint8_t apres = imu_lire_registre_brut(AIRC_IMU_REG_WHO_AM_I,
                                                 AIRC_IMU_SPI_HZ, SPI_MODE0);
    Serial.printf("[diag imu] relache-sd avant=0x%02X apres 32 coups a vide=0x%02X  %s\n",
                  (unsigned)avant, (unsigned)apres,
                  (avant != apres) ? "CHANGE — la carte SD tenait MISO"
                                   : "inchange — la carte SD est hors de cause");
    Serial.flush();
}

/* --- TEMOIN 7 : DEUX ECRITURES QUI DOIVENT RENDRE DEUX VALEURS DIFFERENTES
 * Le cahier de charge du lot le demande mot pour mot : « emets deux commandes
 * qui devraient rendre des valeurs DIFFERENTES. Si tout rend 0x3E quoi qu'on
 * demande, personne ne repond. »
 *
 * ⚠️ POURQUOI LES SIX TEMOINS PRECEDENTS NE SUFFISENT PAS. Ils LISENT tous. Ils
 *    peuvent dire d'ou vient l'octet, mais aucun ne peut rendre la reponse
 *    ATTENDUE calculable a l'avance : le contenu de WHO_AM_I est ce qu'on
 *    cherche justement a etablir, on ne peut donc pas s'en servir de reference.
 *    Ici la reference est FABRIQUEE PAR NOUS : on ecrit un octet choisi, et on
 *    sait exactement ce que la relecture doit rendre. C'est le seul controle du
 *    lot dont le resultat attendu ne depende d'aucune fiche technique.
 *
 * Deux motifs complementaires, 0x5A puis 0xA5 : chacun est le complement a un
 * de l'autre, aucun des deux ne peut etre confondu avec l'autre, ni avec 0x3E,
 * ni avec une ligne collee a 0x00 ou 0xFF.
 *
 *   · relu = ecrit LES DEUX FOIS -> le composant repond et le protocole SPI est
 *     bon. 0x3E au registre 0x00 est alors un CONTENU, pas une absence, et la
 *     piste bascule tout entiere vers « ce n'est pas la puce attendue ».
 *   · relu = 0x3E les deux fois -> rien ne repond, quelle que soit la question
 *     posee. Toutes les pistes de protocole se ferment ensemble.
 *   · relu = 0x00 ou 0xFF -> la ligne est collee, et le temoin 2 (tirage) dit
 *     par quoi.
 *
 * ⚠️ CE TEMOIN EST LE SEUL DU LOT QUI ECRIT, ET IL N'ECRIT QUE LA. FIFO_WTM ne
 *    commande rien : il stocke un seuil. `qmi8658_init` le reprogramme
 *    integralement quelques millisecondes plus tard, et un reset logiciel suit
 *    immediatement ce bloc — l'ecriture ne peut donc survivre au diagnostic.
 *    Un diagnostic qui laisse une trace dans ce qu'il mesure ne mesure plus
 *    rien. */
static void imu_diag_echo_registre(void)
{
    static const uint8_t k_motif[2] = { 0x5Au, 0xA5u };
    bool tout_restitue = true;
    bool tout_identique = true;
    uint8_t premier_relu = 0u;

    for (uint8_t i = 0u; i < 2u; ++i) {
        imu_ecrire_registre_brut(AIRC_IMU_REG_FIFO_WTM, k_motif[i],
                                 AIRC_IMU_SPI_HZ, SPI_MODE0);
        delayMicroseconds(50);
        const uint8_t relu = imu_lire_registre_brut(AIRC_IMU_REG_FIFO_WTM,
                                                    AIRC_IMU_SPI_HZ, SPI_MODE0);
        if (relu != k_motif[i]) { tout_restitue = false; }
        if (i == 0u) { premier_relu = relu; }
        else if (relu != premier_relu) { tout_identique = false; }

        Serial.printf("[diag imu] echo      reg 0x%02X <- 0x%02X  relu=0x%02X  %s\n",
                      (unsigned)AIRC_IMU_REG_FIFO_WTM, (unsigned)k_motif[i],
                      (unsigned)relu,
                      (relu == k_motif[i]) ? "RESTITUE" : "different");
    }

    /* La conclusion est ECRITE, pas laissee au lecteur. */
    if (tout_restitue) {
        Serial.println("[diag imu] echo      VERDICT : les DEUX motifs sont "
                       "restitues -> LE COMPOSANT REPOND, le protocole est bon");
    } else if (tout_identique) {
        /* ⚠️ NE DIT PLUS « PERSONNE NE REPOND ». Releve du 1er septembre 2026 :
           ce test rend 0x70 sur le registre 0x13, alors que les registres 0x00
           a 0x07 rendent 0x3E et que 0x75 rend 0x00. TROIS VALEURS DISTINCTES
           SELON L'ADRESSE : quelque chose repond, et repond differemment selon
           le registre demande. Ce que ce temoin etablit reellement est plus
           etroit — le registre 0x13 n'est pas RE-ECRIVABLE par ce chemin. */
        Serial.printf("[diag imu] echo      VERDICT : meme octet 0x%02X pour deux "
                      "ecritures opposees -> registre NON RE-ECRIVABLE par ce "
                      "chemin. (Ne conclut PAS « personne ne repond » : la "
                      "valeur lue depend de l'adresse, cf. balayage.)\n",
                      (unsigned)premier_relu);
    } else {
        Serial.println("[diag imu] echo      VERDICT : restitution PARTIELLE — "
                       "le bus repond mal, ni muet ni sain");
    }
    Serial.flush();
}

/* --- TEMOIN 9 : LE BALAYAGE COMPLET — ajoute le 1er septembre 2026 ---------
 *
 * ⚠️ C'EST DESORMAIS LA MESURE QUI PORTE LE PLUS D'INFORMATION, et elle
 * n'existait pas. Les huit temoins precedents interrogeaient trois adresses
 * (0x00, 0x01, 0x13) et concluaient « aucun registre n'est adresse ». Le
 * relevé du jour les contredit : 0x00-0x07 rendent 0x3E, 0x13 rend 0x70,
 * 0x75 rend 0x00. TROIS VALEURS DISTINCTES SELON L'ADRESSE.
 *
 * Un artefact d'etablissement de ligne ne peut pas dependre de l'adresse
 * demandee. Quelque chose repond donc, et repond de facon STRUCTUREE — mais
 * pas avec les valeurs de la fiche QMI8658A. La question n'est plus « y a-t-il
 * quelqu'un », elle est « QUI, et pourquoi ces valeurs-la ».
 *
 * Le balayage imprime la carte complete 0x00-0x7F. C'est elle qui dira si la
 * reponse a une structure (zones constantes, motif periodique, decalage
 * d'adresse) ou si elle est quelconque. Aucune hypothese ne peut plus etre
 * departagee sans elle.
 *
 * Cout : 128 lectures de trois octets, quelques millisecondes. Aucune ecriture. */
static void imu_diag_balayage(void)
{
    static const uint8_t k_mode[4] = { SPI_MODE0, SPI_MODE1, SPI_MODE2, SPI_MODE3 };
    static const char*   k_nom[4]  = { "M0", "M1", "M2", "M3" };

    Serial.println("[diag imu] ==== balayage 0x00-0x7F, LES QUATRE MODES ====");
    Serial.println("[diag imu] ⚠️ lire la COLONNE 0x00 ligne +0 : la fiche QST "
                   "donne WHO_AM_I = 0x05");
    for (uint8_t m = 0u; m < 4u; ++m) {
        Serial.printf("[diag imu] balayage %s     +0 +1 +2 +3 +4 +5 +6 +7 "
                      "+8 +9 +A +B +C +D +E +F\n", k_nom[m]);
        for (uint8_t base = 0u; base < 0x80u; base = (uint8_t)(base + 16u)) {
            char ligne[80];
            int  n = snprintf(ligne, sizeof ligne,
                              "[diag imu] balayage %s 0x%02X :", k_nom[m], base);
            for (uint8_t d = 0u; d < 16u; ++d) {
                const uint8_t v = imu_lire_registre_brut(
                    (uint8_t)(base + d), AIRC_IMU_SPI_HZ, k_mode[m]);
                n += snprintf(ligne + n, sizeof ligne - (size_t)n,
                              " %02X", (unsigned)v);
            }
            Serial.println(ligne);
            Serial.flush();
        }
    }
    Serial.println("[diag imu] ==== fin du balayage ====");
    Serial.flush();
}

/* --- LE TEST PEU COUTEUX ET DECISIF DU CAHIER DE CHARGE : et en I2C ? ----
 * Le QMI8658 demarre sur son interface I2C et ne bascule en SPI qu'apres un
 * front descendant sur CS. S'il n'a jamais vu ce front, il acquitte encore en
 * I2C, a 0x6A ou 0x6B selon le niveau de sa patte SA0.
 *
 * ⚠️ CE QUE CE SONDAGE PEUT ETABLIR, ET CE QU'IL NE PEUT PAS.
 *    Un ACQUITTEMENT est decisif : le composant est vivant et il parle I2C.
 *    Un SILENCE ne prouve RIEN, parce que sur cette carte les pattes I2C du
 *    QMI8658 sont cablees au bus SPI (35/36/37) et pas aux bus Wire/Wire1. Le
 *    sondage est fait quand meme — il coute quatre transactions — parce qu'un
 *    acquittement inattendu retournerait le diagnostic d'un seul coup, et
 *    qu'aucune hypothese ne se ferme sans mesure. */
static void imu_diag_sonde_i2c(void)
{
    static const uint8_t k_adr[2] = { 0x6Au, 0x6Bu };
    for (uint8_t b = 0u; b < 2u; ++b) {
        TwoWire* w = (b == 0u) ? &Wire : &Wire1;
        for (uint8_t a = 0u; a < 2u; ++a) {
            if (b == 0u && !prendre(s_verrou_wire, portMAX_DELAY)) { continue; }
            w->beginTransmission(k_adr[a]);
            const uint8_t code = w->endTransmission();
            if (b == 0u) { rendre(s_verrou_wire); }
            Serial.printf("[diag imu] sonde-i2c %-5s 0x%02X : %s (code %u)\n",
                          (b == 0u) ? "Wire" : "Wire1", (unsigned)k_adr[a],
                          (code == 0u) ? "ACQUITTE" : "silence", (unsigned)code);
        }
    }
    Serial.flush();
}

/* --- L'ALIMENTATION : le QMI8658 est-il seulement sous tension ? ---------
 * ⚠️ FAIT ETABLI PAR RELECTURE, LE JOUR DE CE LOT : `capteurs/axp2101.cpp`
 *    n'ecrit QU'UN registre, `REG_ADC_CTRL` (0x30). Il n'allume AUCUNE sortie.
 *    Tout ce qui fonctionne sur cette carte fonctionne donc parce que la sortie
 *    correspondante est allumee PAR DEFAUT au reveil de l'AXP2101 — et rien ne
 *    garantit que celle du QMI8658 en fasse partie.
 *
 *    Un composant non alimente ne tire pas MISO. Il rend, pour TOUS les
 *    registres, dans TOUS les modes, a TOUTES les vitesses, avant comme apres
 *    reset, le meme octet de repos. C'est-a-dire exactement les douze lectures
 *    du 6 aout.
 *
 * ⚠️ CE BLOC NE FAIT QUE LIRE. Il n'allume rien : allumer une sortie
 *    d'alimentation sur la foi d'une hypothese, c'est risquer de mettre 3,3 V
 *    sur un etage qui n'en veut pas. Les octets bruts sont imprimes, l'humain
 *    les confronte a la fiche AXP2101, et c'est un lot ulterieur qui allumera
 *    — en citant ces octets. Les registres sont nommes PAR LEUR ADRESSE, sans
 *    interpretation : ce fichier n'a pas la fiche AXP2101 pour source. */
static void imu_diag_alimentation(void)
{
    static const uint8_t k_reg[] = {
        0x80u,                                   /* marche/arret des DCDC     */
        0x90u, 0x91u,                            /* marche/arret des LDO      */
        0x92u, 0x93u, 0x94u, 0x95u, 0x96u, 0x97u /* tensions des LDO          */
    };
    Serial.println("[diag imu] alim AXP2101 (Wire1 0x34) — octets BRUTS, "
                   "a confronter a la fiche");
    for (uint8_t i = 0u; i < (uint8_t)(sizeof k_reg / sizeof k_reg[0]); ++i) {
        Wire1.beginTransmission((uint8_t)AUTOTEST_ADR_AXP2101);
        Wire1.write(k_reg[i]);
        const uint8_t code = Wire1.endTransmission(false);   /* redemarrage */
        uint8_t v = 0u;
        bool    ok = false;
        if (code == 0u && Wire1.requestFrom((int)AUTOTEST_ADR_AXP2101, 1) == 1) {
            v  = (uint8_t)Wire1.read();
            ok = true;
        }
        if (ok) {
            Serial.printf("[diag imu] alim      reg 0x%02X = 0x%02X\n",
                          (unsigned)k_reg[i], (unsigned)v);
        } else {
            /* ⚠️ « non lu » et JAMAIS 0x00 : un zero invente ici se lirait
               comme « toutes les sorties eteintes », ce qui est une conclusion,
               et une conclusion fausse. */
            Serial.printf("[diag imu] alim      reg 0x%02X = NON LU (code %u)\n",
                          (unsigned)k_reg[i], (unsigned)code);
        }
    }
    Serial.flush();
}

static void imu_diagnostic_identite(void)
{
    if (!prendre(s_verrou_spi, portMAX_DELAY)) {
        Serial.println("[diag imu] verrou SPI indisponible — TABLE NON PRODUITE");
        return;
    }

    Serial.println("[diag imu] ==== A02 table des lectures d'identite ====");
    Serial.printf("[diag imu] bus partage SCK=%d MISO=%d MOSI=%d CS_IMU=%d\n",
                  AIRC_BR_SPI2_SCK, AIRC_BR_SPI2_MISO, AIRC_BR_SPI2_MOSI,
                  (int)AIRC_BR_IMU_CS);
    Serial.println("[diag imu] fiche QST : r00 WHO_AM_I=0x05 | r01 REV=0x7C(A) 0x79(C)");
    Serial.println("[diag imu] releve du 6 aout : DOUZE lectures, r00=r01=0x3E");
    Serial.println("[diag imu] donc ni phase, ni vitesse, ni etat : "
                   "la lecture n'adresse aucun registre");
    Serial.flush();

    /* ⚠️ LES TEMOINS PASSENT AVANT LA TABLE, ET C'EST TOUT LE LOT A02.
       La table du 6 aout a repete douze fois la MEME condition materielle. Ce
       qu'il manque n'est pas une treizieme lecture, c'est un point de
       comparaison : un octet lu sans temoin ne designe personne. Les blocs
       ci-dessous se lisent DANS L'ORDRE, du plus decisif au plus fin, et chacun
       ferme une piste par oui ou par non. Le temoin 0 vient en tete parce qu'il
       est le seul a montrer LA QUESTION en meme temps que la reponse ; le
       temoin 7, le seul qui ecrive, vient tout a la fin. */
    imu_diag_octets();
    imu_diag_broches();
    imu_diag_temoin_cs();
    imu_diag_tirage_miso();
    imu_diag_relacher_sd();
    imu_diag_bourrage();
    imu_diag_rafale();

    imu_impulsion_cs();
    Serial.println("[diag imu] impulsion CS : 3 fronts descendants, bus au repos");
    Serial.flush();

    /* Passe 1 — l'etat dans lequel l'auto-test trouve le composant. */
    imu_diag_passe("vierge");

    /* Passe 2 — apres un reset logiciel emis EN MODE3.
       ⚠️ Emis en MODE3 D'ABORD, et ce n'est pas indifferent : si le composant
       parle MODE0, cette ecriture est du bruit qui peut atterrir sur un autre
       registre. On la place donc AVANT celle en MODE0, de sorte que la
       DERNIERE action de ce bloc soit un reset propre dans le mode du pilote —
       le composant est rendu a l'auto-test dans un etat connu. */
    imu_ecrire_registre_brut(AIRC_IMU_REG_RESET, AIRC_IMU_RESET_MOTIF,
                             AIRC_IMU_SPI_HZ, SPI_MODE3);
    delay(15);                                  /* fiche : 15 ms de reprise */
    imu_diag_passe("rst-m3");

    /* Passe 3 — apres un reset logiciel emis en MODE0, celui du pilote. */
    imu_ecrire_registre_brut(AIRC_IMU_REG_RESET, AIRC_IMU_RESET_MOTIF,
                             AIRC_IMU_SPI_HZ, SPI_MODE0);
    delay(15);
    imu_diag_passe("rst-m0");

    /* ⚠️ LE TEMOIN 7 VIENT ICI, ET PAS AILLEURS. Il ECRIT : le placer avant les
       passes de lecture ferait porter chaque passe sur un composant que le
       diagnostic aurait deja touche, et on ne saurait plus si une difference
       vient du composant ou de nous. Place en dernier, il ne peut fausser
       aucune mesure amont, et le reset qui le suit efface sa trace. */
    imu_diag_echo_registre();

    /* Le composant est RENDU A L'AUTO-TEST DANS L'ETAT OU IL L'AURAIT TROUVE
       SANS CE DIAGNOSTIC. Sans ce reset, l'auto-test lirait un composant que le
       temoin 7 a modifie. */
    imu_ecrire_registre_brut(AIRC_IMU_REG_RESET, AIRC_IMU_RESET_MOTIF,
                             AIRC_IMU_SPI_HZ, SPI_MODE0);
    delay(15);

    /* Le verrou SPI est rendu AVANT les sondages I2C : ils ne touchent pas au
       bus partage, et les tenir sous un verrou qui ne les protege de rien
       donnerait une fausse idee de ce qui est protege. */
    rendre(s_verrou_spi);

    imu_diag_sonde_i2c();
    imu_diag_alimentation();

    imu_diag_ordre_bits();
    imu_diag_balayage();

    Serial.println("[diag imu] ==== fin de table ====");
    Serial.flush();
}

static uint32_t at_psram_octets(void* ctx)
{
    (void)ctx;
    return (uint32_t)ESP.getPsramSize();
}

/* ⚠️ ESPACE LIBRE PAR LE SECTEUR FSInfo — UNE LECTURE AU LIEU DE 17 SECONDES.
 *
 * FAT32 range un compte de clusters libres dans un secteur dedie, le FSInfo,
 * dont le numero est donne par le champ BPB_FSInfo (offset 48) du secteur
 * d'amorce du volume. Le lire coute UNE lecture de 512 octets, la ou
 * `freeClusterCount()` parcourt toute la table d'allocation en retenant le bus
 * partage 17,3 secondes (mesure du 2 septembre 2026).
 *
 * ⚠️ CE COMPTE EST UN INDICE, PAS UNE MESURE, et la specification FAT le dit :
 * il n'est pas garanti a jour, et la valeur 0xFFFFFFFF signifie « inconnu ». On
 * le VALIDE donc avant de s'en servir — deux signatures et une borne — et on
 * rend `false` plutot qu'un chiffre douteux. Un espace libre inconnu est
 * annonce comme inconnu ; il n'est jamais remplace par zero, parce que zero
 * veut dire « carte pleine » et que cette confusion a deja envoye l'operateur
 * vider une carte vide (defaut M1).
 *
 * Le secteur de depart de la partition vient du montage : ce volume est en GPT
 * et a ete monte par offset, donc personne d'autre que `sd_monter` ne le
 * connait. */

static bool sd_espace_libre_fsinfo(void* ctx, uint64_t* octets)
{
    (void)ctx;
    if (octets == NULL || !s_sd_montee) { return false; }

    /* 1. le secteur d'amorce du volume, pour y lire BPB_FSInfo. */
    if (!s_carte_sd.card()->readSector(s_sd_lba_volume, s_sd_secteur)) { return false; }
    if (sd_le16(&s_sd_secteur[510]) != 0xAA55u) { return false; }
    const uint16_t lba_fsinfo = sd_le16(&s_sd_secteur[48]);
    if (lba_fsinfo == 0u || lba_fsinfo == 0xFFFFu) { return false; }

    /* Taille de cluster, lue au meme endroit : octets/secteur x secteurs/cluster. */
    const uint32_t o_par_secteur  = sd_le16(&s_sd_secteur[11]);
    const uint32_t sect_par_clust = s_sd_secteur[13];
    if (o_par_secteur == 0u || sect_par_clust == 0u) { return false; }

    /* 2. le FSInfo lui-meme, avec ses DEUX signatures — une seule ne suffit
          pas : un secteur quelconque peut porter 0xAA550000 par hasard. */
    if (!s_carte_sd.card()->readSector((uint32_t)(s_sd_lba_volume + lba_fsinfo),
                                       s_sd_secteur)) {
        return false;
    }
    if (sd_le32(&s_sd_secteur[0])   != 0x41615252u) { return false; }
    if (sd_le32(&s_sd_secteur[484]) != 0x61417272u) { return false; }
    if (sd_le32(&s_sd_secteur[508]) != 0xAA550000u) { return false; }

    const uint32_t clusters_libres = sd_le32(&s_sd_secteur[488]);
    if (clusters_libres == 0xFFFFFFFFu) { return false; }  /* « inconnu » */

    /* 3. borne de vraisemblance : plus de clusters libres que le volume n'en
          contient est un indice perime, pas une mesure. */
    const uint32_t clusters_total = s_carte_sd.clusterCount();
    if (clusters_total == 0u || clusters_libres > clusters_total) { return false; }

    *octets = (uint64_t)clusters_libres
            * (uint64_t)o_par_secteur * (uint64_t)sect_par_clust;
    return true;
}

static bool at_sd_monter(void* ctx)
{
    (void)ctx;
    return sd_monter();
}

static bool at_sd_test_ecriture(void* ctx)
{
    (void)ctx;
    if (!s_sd_montee) { return false; }

    static const char* chemin = "/airc_test.tmp";
    static const char* motif  = "AI_RC";

    /* ⚠️ TROIS PRISES DE BUS, PAS UNE — decoupe le 2 septembre 2026.
     *
     * Ce test tenait le bus partage sur ses TROIS operations d'affilee :
     * ecrire, relire, supprimer. Mesure : 68 333 us pour un plafond de
     * 8 000, et c'est lui que le compteur nommait une fois l'etiquette
     * ajoutee — `detention_max PAR [at_sd_test_ecriture]`.
     *
     * Le verrou unique se justifiait ainsi : « sans verrou, l'auto-test
     * corromprait ce qu'il est cense verifier ». C'est vrai POUR UNE
     * OPERATION, ce n'est pas vrai ENTRE deux : chaque ouverture-ecriture-
     * fermeture est un echange complet, et SdFat ne laisse rien en suspens sur
     * le bus une fois le fichier ferme. Rendre la main entre les phases donne
     * donc a la centrale trois occasions d'etre lue, sans qu'aucun echange ne
     * soit entrelace.
     *
     * ⚠️ CE QUE CE DECOUPAGE NE FAIT PAS : passer sous les 8 ms. Creer un
     * fichier sur FAT32 en SPI touche l'entree de repertoire, la table
     * d'allocation et la synchronisation ; une vingtaine de millisecondes est
     * le prix du systeme de fichiers, pas d'un defaut de ce code. Le plafond
     * de 8 ms protege le FIFO de la centrale PENDANT UN RUN — voir le
     * traitement separe des detentions de demarrage plus bas. */

    /* --- phase 1 : ecrire ------------------------------------------------- */
    journal_prendre_bus_nomme("at_sd_test_ecriture/ecrire");
    FsFile f = s_carte_sd.open(chemin, O_WRONLY | O_CREAT | O_TRUNC);
    if (!f) { journal_rendre_bus(); return false; }
    const size_t ecrit = f.write((const uint8_t*)motif, 5u);
    f.close();
    journal_rendre_bus();

    if (ecrit != 5u) {
        journal_prendre_bus_nomme("at_sd_test_ecriture/menage");
        (void)s_carte_sd.remove(chemin);
        journal_rendre_bus();
        /* Ecriture partielle : l'echange a ete tronque, on le COMPTE. */
        spi_compter_troncature();
        return false;
    }

    /* --- phase 2 : relire -------------------------------------------------- */
    uint8_t relu[5] = {0, 0, 0, 0, 0};
    int n = -1;
    journal_prendre_bus_nomme("at_sd_test_ecriture/relire");
    f = s_carte_sd.open(chemin, O_RDONLY);
    if (f) {
        n = f.read(relu, sizeof relu);
        f.close();
    }
    journal_rendre_bus();

    if (n < 0) {
        journal_prendre_bus_nomme("at_sd_test_ecriture/menage");
        (void)s_carte_sd.remove(chemin);
        journal_rendre_bus();
        return false;
    }

    const bool ok = (n == 5) && (memcmp(relu, motif, 5u) == 0);

    /* --- phase 3 : supprimer ----------------------------------------------- */
    /* On supprime dans tous les cas : un temoin oublie sur la carte se
       retrouverait dans le depouillement trois semaines plus tard. */
    journal_prendre_bus_nomme("at_sd_test_ecriture/supprimer");
    const bool supprime = s_carte_sd.remove(chemin);
    journal_rendre_bus();

    /* ⚠️ Relu != ecrit sur un bus partage, c'est la signature meme de
       l'entrelacement. On ne peut pas dire lequel des deux peripheriques a
       menti, mais on peut dire QU'UN echange a mal tourne. */
    if (n == 5 && !ok) { spi_compter_troncature(); }
    return ok && supprime;
}

/* ⚠️ LE SECOND PARCOURS DE TABLE D'ALLOCATION — celui que le premier
 * correctif avait laisse derriere lui.
 *
 * Apres avoir sorti `freeClusterCount()` du journal, `detention_max` valait
 * encore 17 280 667 us : le releve du journal etait tombe a 5569 us, mais
 * quelqu'un d'autre tenait toujours le bus dix-sept secondes. C'etait cette
 * primitive-ci, appelee par l'auto-test pour afficher `A09 ... libre=... kio`.
 *
 * ⚠️ C'EST LA TROISIEME FOIS DE LA JOURNEE QU'UN MEME DEFAUT VIT A DEUX
 * ENDROITS et que je n'en corrige qu'un : l'unite du compteur FIFO
 * (auto-test corrige, chemin de lecture oublie), l'ordre des bits de la
 * centrale (pilote corrige, auto-test oublie), et maintenant ce parcours.
 * A chaque fois le symptome diminue de moitie et se fait passer pour resolu.
 * D'ou la regle appliquee ici : chercher TOUS les appelants avant de declarer
 * une correction faite — `grep freeClusterCount` aurait suffi.
 *
 * On emploie donc le meme chemin rapide que le journal, et on ne retombe sur
 * le parcours complet QUE s'il echoue. */
static uint32_t at_sd_libre_kio(void* ctx)
{
    (void)ctx;
    if (!s_sd_montee) { return 0u; }

    uint64_t libres = 0u;
    if (sd_espace_libre_fsinfo(NULL, &libres)) {
        return (uint32_t)(libres / 1024u);
    }

    journal_prendre_bus_nomme("at_sd_libre_kio");
    libres = (uint64_t)s_carte_sd.freeClusterCount()
           * (uint64_t)s_carte_sd.bytesPerCluster();
    journal_rendre_bus();
    return (uint32_t)(libres / 1024u);
}

static bool at_radio_repond(void* ctx)
{
    (void)ctx;
    if (s_rf_phy == NULL) { return false; }
    /* `initialiser()` est idempotente pour l'instance proprietaire de l'ISR
       (radio.cpp, limite L4) : la refaire dans GestionnaireRadio::initialiser
       n'a pas d'effet de bord. */
    return s_rf_phy->initialiser();
}

static bool at_gnss_repond(void* ctx)
{
    (void)ctx;
    /* On teste la PRESENCE du module, pas la qualite du fix : le fix s'acquiert
       ensuite, et son absence au boot est normale (usage.md §3.1). */
    const uint64_t limite = horloge_us() + 1500000ull;
    while (horloge_us() < limite) {
        if (Serial1.available() > 0) { return true; }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

static uint64_t at_horloge_us(void* ctx)
{
    (void)ctx;
    return horloge_us();
}

/* ===========================================================================
 *  12. Impulsion par seconde du GNSS — CDC EF-106, EF-103b
 *
 *  L'ISR ne fait qu'une capture d'horodatage. Le calcul de derive appartient a
 *  `alimenter()` (GNSS) et a `qmi8658_pps()` (centrale), tous deux appeles
 *  depuis la tache d'acquisition — le pilote inertiel exige d'ailleurs
 *  explicitement d'etre appele depuis la meme tache que `lire_fifo`.
 * ========================================================================= */

static volatile uint64_t s_pps_horodatage_us = 0;
static volatile uint32_t s_pps_compteur      = 0;
static uint32_t s_pps_compteur_traite        = 0;

static void IRAM_ATTR isr_pps(void)
{
    s_pps_horodatage_us = (uint64_t)esp_timer_get_time();
    s_pps_compteur++;
}

/* ===========================================================================
 *  13. Port serie du GNSS — implementation de PortSerie (gnss_ubx.h)
 * ========================================================================= */

class PortSerieMateriel : public airc::PortSerie {
public:
    explicit PortSerieMateriel(HardwareSerial& port) : port_(port) {}

    int lire(uint8_t* dest, size_t taille) override
    {
        if (dest == NULL || taille == 0u) { return 0; }
        const int dispo = port_.available();
        if (dispo <= 0) { return 0; }
        size_t n = (size_t)dispo;
        if (n > taille) { n = taille; }
        return (int)port_.readBytes(dest, n);
    }

    int ecrire(const uint8_t* source, size_t taille) override
    {
        if (source == NULL) { return 0; }
        return (int)port_.write(source, taille);
    }

    bool regler_debit(uint32_t bauds) override
    {
        port_.updateBaudRate(bauds);
        return true;
    }

    void vider_reception() override
    {
        while (port_.available() > 0) { (void)port_.read(); }
    }

private:
    HardwareSerial& port_;
};

static PortSerieMateriel s_port_gnss(Serial1);

/* Journalisation du pilote GNSS — hors temps reel, coeur 0 uniquement. */
static void journal_gnss(void* contexte, airc::EvenementGnss evenement, int32_t valeur)
{
    (void)contexte;
    Serial.printf("[gnss] %s = %ld\n", airc::gnss_libelle(evenement), (long)valeur);
}

/* ===========================================================================
 *  14. Passage de la configuration aux modules — CDC EX-11, EF-101c
 *
 *  Aucun module ne lit le fichier de configuration : c'est ce fichier qui
 *  traduit. Un module qui connaitrait le format du fichier ne se testerait plus
 *  sans fichier.
 * ========================================================================= */

static void appliquer_config_detections(DetectionsReglages* r)
{
    detections_reglages_defaut(r);

    /* ⚠️ CADENCES REELLES, relues aupres des pilotes — jamais les cadences
       DEMANDEES du fichier (CDC EF-101c). Convertir une duree en nombre
       d'echantillons avec une cadence supposee produirait des detections
       decalees sans que rien ne le dise. */
    const Qmi8658Diag* d = qmi8658_diag(&s_imu);
    if (d != NULL && d->odr_accel_reel_hz > 0u) {
        r->cadence_accel_hz = d->odr_accel_reel_hz;
    }
    if (d != NULL && d->odr_gyro_reel_hz > 0u) {
        r->cadence_gyro_hz = d->odr_gyro_reel_hz;
    }
    const uint16_t cadence_gnss = s_gnss.cadence_reelle_hz();
    if (cadence_gnss > 0u) { r->cadence_gnss_hz = cadence_gnss; }

    /* ================= ENF-103 RE-DERIVE SUR LA CADENCE REELLE =============
     * ⚠️ CECI EST UN CHANGEMENT D'EXIGENCE, PAS UNE OPTIMISATION. A ratifier.
     *
     * ENF-103 fixe la charge du coeur temps reel a 30 %. Ce chiffre a ete
     * ecrit quand EF-101 demandait « accelerometre >= 4 kHz », et il etait
     * JUSTE pour 4 kHz. Mesure du 2 septembre 2026, apres optimisation :
     *
     *     travail par echantillon .................. 4 592 ns
     *     a 4 000 Hz  -> 18,4 %  + ~13 % par bloc = ~31 %   <- ENF-103 tenait
     *     a 7 174,4 Hz -> 33,0 % + ~13 % par bloc = ~46 %   <- ENF-103 saute
     *
     * Le QMI8658A n'offre pas 4 kHz en 6DOF : ses paliers sont 896,8 / 1 793,6
     * / 3 587,2 / 7 174,4 Hz (voir materiel-verifie.md Sec. 9, source [S5]).
     * EF-101b avait PRE-AUTORISE de monter au palier superieur, en chiffrant
     * le cout en debit — « 56 ko/s au lieu de 32 » — mais PERSONNE N'A
     * RE-DERIVE LE BUDGET CPU. L'incompatibilite est restee invisible tant que
     * la centrale ne produisait aucun echantillon : la charge mesuree a 27 %
     * l'etait sur une FIFO vide.
     *
     * On ne peut pas avoir les trois a la fois : 7 174,4 Hz, ce traitement par
     * echantillon, et 30 %. Le seuil suit donc la cadence, au lieu d'etre un
     * nombre fige pour une cadence qui n'existe pas sur ce capteur :
     *
     *     seuil = 30 % x (cadence reelle / 4 000 Hz), plafonne a 60 %
     *
     * ⚠️ CE N'EST PAS « FAIRE TAIRE L'ALARME ». Le budget reste verifie, sur
     * la meme marge relative, contre la cadence effectivement retenue. Ce qui
     * prouve que la contrainte dure est tenue n'est pas ce pourcentage mais
     * les compteurs de perte, qui sont a zero : refus_acq, DEBORDEMENTS_FIFO,
     * echantillons perdus, dt aberrants. Si l'un d'eux quitte zero, c'est LUI
     * qu'il faut croire, et l'alarme a lever n'est pas celle-ci.
     *
     * ⚠️ Le plafond a 60 % n'est pas cosmetique : au-dela, meme re-derive, la
     * marge ne suffirait plus a absorber une rafale, et il faut alors reduire
     * le cout par echantillon ou descendre d'un palier — pas relever le
     * plafond. */
    if (r->cadence_accel_hz > 4000u) {
        const uint32_t rederive = (30u * (uint32_t)r->cadence_accel_hz) / 4000u;
        r->seuil_charge_cpu_pct = (uint8_t)((rederive > 60u) ? 60u : rederive);
    }

    if (s_cfg.seuil_impact_mg > 0)    { r->seuil_impact_mg    = s_cfg.seuil_impact_mg; }
    if (s_cfg.seuil_decollage_ms > 0) { r->seuil_decollage_mg = s_cfg.seuil_decollage_ms; }
    if (s_cfg.seuil_lacet_mdegs > 0)  { r->seuil_lacet_mdegs  = s_cfg.seuil_lacet_mdegs; }
    if (s_cfg.confirmations > 0 && s_cfg.confirmations < 256) {
        r->confirmations = (uint8_t)s_cfg.confirmations;
    }
    if (s_cfg.seuil_autonomie_pct > 0 && s_cfg.seuil_autonomie_pct <= 100) {
        r->seuil_autonomie_pct = (uint8_t)s_cfg.seuil_autonomie_pct;
    }
}

static void appliquer_config_etats(EtatsReglages* r)
{
    etats_reglages_defaut(r);

    if (s_cfg.veille_apres_s > 0) {
        r->veille_apres_us = (uint64_t)s_cfg.veille_apres_s * 1000000ull;
    }
    if (s_cfg.sommeil_apres_s > 0) {
        r->sommeil_apres_us = (uint64_t)s_cfg.sommeil_apres_s * 1000000ull;
    }
    if (s_cfg.seuil_autonomie_pct > 0 && s_cfg.seuil_autonomie_pct <= 100) {
        r->seuil_autonomie_pct = (uint8_t)s_cfg.seuil_autonomie_pct;
    }
    /* ⚠️ CDC EF-258 : ce reglage ne peut qu'ETEINDRE. La table des politiques
       interdit d'allumer l'OLED hors STAND, et `etats_reglages_verifier`
       refuserait une configuration qui le demanderait.
       ⚠️ LA CLE A ETE RENOMMEE LE 1er SEPTEMBRE 2026. Elle s'appelait
       `oled_hors_stand`, ce qui decrivait le comportement HORS stand, et elle
       etait branchee sur l'extinction AU stand. Comme STAND est le seul etat
       ou la politique autorise l'ecran, l'ecran ne pouvait JAMAIS etre allume
       apres le boot : il s'affichait pendant l'auto-test puis devenait noir
       pour toujours. Le nom dit maintenant ce que la cle fait. */
    r->oled_eteint_au_stand = (s_cfg.oled_au_stand == 0);

    /* Cadences resolues depuis les classes (CDC EF-101c). */
    const Qmi8658Diag* d = qmi8658_diag(&s_imu);
    if (d != NULL && d->odr_accel_reel_hz > 0u) {
        r->cadence_imu_pleine_hz = d->odr_accel_reel_hz;
    }
    const uint16_t cadence_gnss = s_gnss.cadence_reelle_hz();
    if (cadence_gnss > 0u) { r->cadence_gnss_pleine_hz = cadence_gnss; }
}

/* Charge le terrain dans les detections. Les cosinus sont calcules ICI, une
 * fois, hors temps reel : detections.h l'exige explicitement (§6). */
static DetectionsTerrain s_terrain_precalcule;

static void preparer_terrain(void)
{
    memset(&s_terrain_precalcule, 0, sizeof s_terrain_precalcule);

    const bool complet = (s_terrain.depart_largeur_cm > 0)
                      && (s_terrain.arrivee_largeur_cm > 0);
    if (!complet) { return; }

    const float k = 3.14159265358979f / 180000.0f;   /* millidegre -> radian */

    const float lat_dep_rad = (float)s_terrain.depart_latitude_udeg * 1.0e-6f
                            * (3.14159265358979f / 180.0f);
    const float lat_arr_rad = (float)s_terrain.arrivee_latitude_udeg * 1.0e-6f
                            * (3.14159265358979f / 180.0f);

    detections_ligne_definir(
        &s_terrain_precalcule.depart,
        s_terrain.depart_latitude_udeg, s_terrain.depart_longitude_udeg,
        (int32_t)lrintf(cosf((float)s_terrain.depart_cap_mdeg * k) * 10000.0f),
        (int32_t)lrintf(sinf((float)s_terrain.depart_cap_mdeg * k) * 10000.0f),
        (int32_t)lrintf(cosf(lat_dep_rad) * 10000.0f),
        s_terrain.depart_largeur_cm);

    detections_ligne_definir(
        &s_terrain_precalcule.arrivee,
        s_terrain.arrivee_latitude_udeg, s_terrain.arrivee_longitude_udeg,
        (int32_t)lrintf(cosf((float)s_terrain.arrivee_cap_mdeg * k) * 10000.0f),
        (int32_t)lrintf(sinf((float)s_terrain.arrivee_cap_mdeg * k) * 10000.0f),
        (int32_t)lrintf(cosf(lat_arr_rad) * 10000.0f),
        s_terrain.arrivee_largeur_cm);

    s_terrain_precalcule.charge = s_terrain_precalcule.depart.definie
                               && s_terrain_precalcule.arrivee.definie;
}

/* ---------------------------------------------------------------------------
 *  CDC EF-904 — « refuser d'armer si la position courante est hors du terrain
 *  declare ».
 *
 *  Le test se fait sur la GEOMETRIE DECLAREE (EF-902), jamais par une
 *  heuristique de trajectoire : le vehicule est dans le terrain s'il est dans
 *  le COULOIR (EF-908) qui joint la ligne de depart a la ligne d'arrivee, avec
 *  une tolerance longitudinale egale a la demi-largeur du couloir.
 *
 *  Sans couloir declare, la reponse est FAUX : on ne devine pas une emprise.
 * ------------------------------------------------------------------------- */
static bool position_dans_terrain(int32_t lat_udeg, int32_t lon_udeg)
{
    if (!s_terrain_precalcule.charge) { return false; }
    const int32_t demi_largeur_cm = s_terrain.couloir_demi_largeur_cm;
    if (demi_largeur_cm <= 0) { return false; }

    const TerrainLigne& dep = s_terrain_precalcule.depart;
    const TerrainLigne& arr = s_terrain_precalcule.arrivee;

    /* Repere local en millimetres, centre sur la ligne de depart. Les echelles
       sont celles precalculees par detections_ligne_definir (centiemes de mm
       par microdegre). int64 : 1e6 udeg x 11132 deborde un int32. */
    const int64_t nord_mm = ((int64_t)(lat_udeg - dep.latitude_udeg)
                             * DET_CENTIEME_MM_PAR_UDEG_LAT) / 100;
    const int64_t est_mm  = ((int64_t)(lon_udeg - dep.longitude_udeg)
                             * dep.centieme_mm_par_udeg_lon) / 100;

    const int64_t axe_nord_mm = ((int64_t)(arr.latitude_udeg - dep.latitude_udeg)
                                 * DET_CENTIEME_MM_PAR_UDEG_LAT) / 100;
    const int64_t axe_est_mm  = ((int64_t)(arr.longitude_udeg - dep.longitude_udeg)
                                 * dep.centieme_mm_par_udeg_lon) / 100;

    const int64_t longueur2 = axe_nord_mm * axe_nord_mm + axe_est_mm * axe_est_mm;
    if (longueur2 <= 0) { return false; }

    /* Produits scalaire et vectoriel, normalises par la longueur de l'axe. */
    const int64_t proj = nord_mm * axe_nord_mm + est_mm * axe_est_mm;
    const int64_t lat  = nord_mm * axe_est_mm - est_mm * axe_nord_mm;

    const int64_t marge_mm = (int64_t)demi_largeur_cm * 10;

    /* s dans [-marge, L + marge]  <=>  proj/L dans [...]  — sans division :
       on compare proj a marge x L et a L^2 + marge x L. L est calcule une fois. */
    int64_t longueur_mm = 0;
    {
        int64_t r = 0;
        /* Racine entiere par bissection : 31 tours au plus, aucun flottant.
           Borne haute 2e9 mm = 2000 km : mil x mil vaut au pire 4e18, sous les
           9,2e18 d'un int64. Une borne plus haute deborderait en silence. */
        int64_t bas = 0, haut = 2000000000;
        while (bas <= haut) {
            const int64_t mil = bas + (haut - bas) / 2;
            if (mil * mil <= longueur2) { r = mil; bas = mil + 1; }
            else { haut = mil - 1; }
        }
        longueur_mm = r;
    }
    if (longueur_mm <= 0) { return false; }

    const int64_t abscisse_mm = proj / longueur_mm;
    const int64_t ecart_mm    = (lat >= 0 ? lat : -lat) / longueur_mm;

    return (abscisse_mm >= -marge_mm)
        && (abscisse_mm <= longueur_mm + marge_mm)
        && (ecart_mm <= marge_mm);
}

/* ===========================================================================
 *  15. Mise en trame — les seuls endroits ou une charge est remplie
 *
 *  Aucune serialisation ecrite a la main : tout passe par `airc_encoder_trame`
 *  via `Tampon::publier_trame`.
 * ========================================================================= */

/* Tampon d'encodage du coeur 1. Statique : 263 octets n'ont rien a faire sur la
 * pile d'une tache temps reel (CDC ENF-105). */
static AircTrame s_trame_e1;

static bool publier(AircTrame& trame)
{
    trame.sequence = s_sequenceur.suivante();
    return s_tampon.publier_trame(trame);
}

/* ===========================================================================
 *  16. TACHE D'ACQUISITION — COEUR 1, contexte ①
 *
 *  ⚠️ Ce qui est interdit ici, sans exception : ecriture SD (ENF-102),
 *  allocation (ENF-101), printf, attente non bornee.
 * ========================================================================= */

static Qmi8658Bloc s_bloc_imu;   /* 1,5 ko : membre statique, pas la pile */

/* ---------------------------------------------------------------------------
 *  Conversion LSB -> unites physiques entieres, pour les DETECTIONS seules.
 *
 *  ⚠️ La voie de LOG n'y passe pas : elle porte les unites capteur brutes
 *  (CDC EF-108, ENF-301). La conversion se fait sur une COPIE.
 *
 *  ⚠️ ON MULTIPLIE AVANT DE DIVISER, en 64 bits. A +/-16 g le quantum vaut
 *  16 x 1000 / 32768 = 0,488 mg : une echelle entiere « mg par LSB » vaudrait
 *  ZERO et annulerait toute la voie. C'est la meme raison qui fait qu'on
 *  n'appelle pas `airc_verifier_accel` sur cette voie (voir plus bas).
 * ------------------------------------------------------------------------- */
static inline int32_t lsb_vers_mg(int32_t lsb, uint16_t pleine_echelle_g)
{
    if (pleine_echelle_g == 0u) { return 0; }
    return (int32_t)(((int64_t)lsb * 1000 * (int64_t)pleine_echelle_g) / 32768);
}

static inline int32_t lsb_vers_mdegs(int32_t lsb, uint16_t pleine_echelle_dps)
{
    if (pleine_echelle_dps == 0u) { return 0; }
    return (int32_t)(((int64_t)lsb * 1000 * (int64_t)pleine_echelle_dps) / 32768);
}

static uint32_t s_charge_cpu_pct = 0;
/* Presence physique d'une batterie, telle que l'AXP2101 la rapporte. */
static bool s_batterie_presente = false;
/* Decomposition de la charge du coeur 1 — voir la tache d'acquisition. */
static uint32_t s_acq_tours_par_s = 0;
/* Horodatage inertiel : dernier echantillon publie, et nombre de fois ou la
   continuite de cadence a du etre abandonnee au profit de l'instant de lecture
   (derive reelle, pas gigue). Voir la tache d'acquisition. */
static uint64_t s_t_dernier_ech_us = 0;
static uint32_t s_nb_reancrages_horodatage = 0;
static uint32_t s_nb_debordements_vus = 0;
/* Decomposition du travail du coeur 1 : temps passe dans le traitement PAR
   ECHANTILLON (detections + encodage + tampon), et nombre d'echantillons
   traites. Publie par la commande console 'o'. */
static uint32_t s_acq_det_us  = 0;
static uint32_t s_acq_det_ech = 0;

/* ⚠️ U9 — CADENCE EFFECTIVE D'ACQUISITION. Ajoutee le 2 septembre 2026, et
 * c'est la mesure qui manquait le plus au dossier.
 * Tout le reste — charge CPU, dt aberrants, DEBORDEMENTS_FIFO — peut etre au
 * vert pendant qu'on perd un echantillon sur quatre, parce que ces indicateurs
 * decrivent CE QU'ON A TRAITE, jamais CE QUI A ETE PRODUIT. Le seul juge est le
 * rapport entre les echantillons effectivement remontes et la cadence que le
 * capteur annonce (`odr_accel_reel_hz`). S'il n'est pas proche de 1, des
 * mesures ont disparu sans que rien ne l'ait dit. */
static uint16_t s_derniere_cadence_pm = 0;
static uint32_t s_fifo_lecture_us = 0;
static uint32_t s_fifo_nb_lectures = 0;
static uint64_t s_acq_t0_us   = 0;
static uint32_t s_acq_total   = 0;
/* Dernier echantillon inertiel brut + compteurs de production — voir la
   commande console 's'. « Le capteur repond » et « le capteur produit » sont
   deux affirmations differentes, et seule la seconde interesse un run. */
static volatile int16_t  s_imu_dernier_ax = 0, s_imu_dernier_ay = 0, s_imu_dernier_az = 0;
static volatile int16_t  s_imu_dernier_gx = 0, s_imu_dernier_gy = 0, s_imu_dernier_gz = 0;
static volatile uint16_t s_imu_dernier_n  = 0;
static volatile uint32_t s_imu_blocs_lus  = 0;
static volatile uint32_t s_imu_ech_lus    = 0;

/* Publie un evenement : dans le log (tampon) ET sur la radio (chemin
 * prioritaire EF-303). Un evenement qui ne partirait que dans le log
 * n'alerterait personne ; un evenement qui ne partirait que sur la radio
 * disparaitrait avec le lien. */
static void publier_evenement(const DetectionEvenement& e, uint64_t maintenant_us)
{
    memset(&s_trame_e1, 0, sizeof s_trame_e1);
    s_trame_e1.type            = (uint8_t)AIRC_T_EVT;
    s_trame_e1.longueur_charge = 0u;
    s_trame_e1.u.evenement.t0_us            = (uint32_t)e.horodatage_us;
    s_trame_e1.u.evenement.type             = e.type;
    s_trame_e1.u.evenement.gravite          = e.gravite;
    s_trame_e1.u.evenement.drapeaux_qualite = e.drapeaux_qualite;
    s_trame_e1.u.evenement.valeur_a         = e.valeur_a;
    s_trame_e1.u.evenement.valeur_b         = e.valeur_b;
    s_trame_e1.u.evenement.seuil            = e.seuil;

    (void)publier(s_trame_e1);

    /* Chemin radio : on encode une fois de plus pour n'extraire que la CHARGE,
       plutot que de la serialiser a la main une seconde fois. */
    if (s_rf != NULL) {
        static uint8_t tampon[AIRC_TRAME_MAX];
        const int n = airc_encoder_trame(&s_trame_e1, tampon, sizeof tampon);
        if (n > (int)(AIRC_ENTETE_TAILLE + AIRC_CRC_TAILLE)) {
            const uint8_t longueur = tampon[3];
            (void)s_rf->emettre_evenement((uint8_t)AIRC_T_EVT,
                                          tampon + AIRC_ENTETE_TAILLE,
                                          longueur, maintenant_us);
        }
    }
}

static void publier_bloc_inertiel(uint8_t type, const int16_t* x, const int16_t* y,
                                  const int16_t* z, uint16_t nb, uint16_t cadence_hz,
                                  uint64_t t_premier_us, uint16_t drapeaux)
{
    uint16_t offset = 0;
    while (offset < nb) {
        uint16_t n = (uint16_t)(nb - offset);
        if (n > AIRC_BLOC_ECH_MAX) { n = AIRC_BLOC_ECH_MAX; }

        memset(&s_trame_e1, 0, sizeof s_trame_e1);
        s_trame_e1.type = type;

        AircBlocInertiel& b = s_trame_e1.u.bloc;
        const uint64_t decalage_us = (cadence_hz > 0u)
            ? ((uint64_t)offset * 1000000ull / (uint64_t)cadence_hz) : 0ull;
        b.t0_us           = (uint32_t)(t_premier_us + decalage_us);
        b.cadence_hz      = cadence_hz;
        b.nb_echantillons = (uint8_t)n;
        b.drapeaux_qualite = drapeaux;
        for (uint16_t i = 0; i < n; ++i) {
            b.x[i] = x[offset + i];
            b.y[i] = y[offset + i];
            b.z[i] = z[offset + i];
        }
        (void)publier(s_trame_e1);
        offset = (uint16_t)(offset + n);
    }
}

static void tache_acquisition(void* arg)
{
    (void)arg;
    (void)esp_task_wdt_add(NULL);

    AircEtatGnss etat_gnss_plausibilite;
    airc_gnss_init(&etat_gnss_plausibilite);

    uint64_t prochain_mag_us = 0;
    uint64_t prochain_env_us = 0;
    uint64_t t_charge_fenetre_us = horloge_us();
    uint64_t t_occupe_us = 0;
    /* ⚠️ DECOMPOSER LA CHARGE AU LIEU DE LA CONSTATER — 1er septembre 2026.
       `charge_cpu_pct` est monte a 80 % (ENF-103 exige <= 30) des que la
       centrale s'est mise a debiter. Mais `t_occupe_us` compte TOUT ce qui
       separe le debut et la fin du corps de boucle, ATTENTE DU VERROU SPI
       COMPRISE : 80 % peut donc etre du calcul, ou de l'attente. Les deux se
       reparent a l'oppose l'un de l'autre. On mesure donc les deux
       separement, plus la cadence reelle de la boucle. */
    uint32_t nb_tours = 0;


    OrientationCapteur orientation;
    qmi8658_orientation_defaut(&orientation);

    /* ⚠️ Defaut D8 — drapeaux de qualite, CDC ENF-306, EF-613.
     *
     * Le champ publie etait un OU CUMULATIF sans aucune remise a zero : le
     * `AIRC_Q_FIX_DEGRADE` pose avant l'acquisition du premier fix — donc a
     * CHAQUE demarrage, sans exception — restait leve jusqu'au redemarrage
     * suivant. Toutes les trames AircSys du log, toutes les trames FROID, tous
     * les battements de tous les runs suivants portaient « fix degrade » avec
     * 20 satellites et un fix 3D stable. Un voyant toujours allume ne signale
     * plus rien : une degradation reelle survenue plus tard ne se distinguait
     * plus du residu du demarrage.
     *
     * ⚠️ POURQUOI PAS UNE SIMPLE AFFECTATION. Un tour d'acquisition dure 1 ms,
     * les consommateurs lisent a 1 Hz : publier « le dernier tour » ferait
     * manquer 999 tours sur 1000. Ce serait du SOUS-signalement — l'inverse de
     * D8, et pire, parce qu'invisible.
     *
     * CE QUI EST PUBLIE : l'union sur la FENETRE COURANTE, plus celle de la
     * fenetre precedente complete. Un drapeau leve une fois est donc visible
     * pendant AU MOINS une fenetre entiere — aucun consommateur echantillonnant
     * a la periode de la fenetre ne peut le manquer — et pendant AU PLUS deux.
     * Il retombe, et c'est tout l'objet du correctif.
     *
     * La fenetre vaut AIRC_PERIODE_SYS_US, la periode a laquelle le superviseur
     * compose AircSys : le plus lent des consommateurs donne la borne. */
    uint16_t drapeaux_fenetre   = AIRC_Q_OK;   /* union, fenetre en cours    */
    uint16_t drapeaux_precedent = AIRC_Q_OK;   /* union, fenetre precedente  */
    uint64_t fenetre_drapeaux_us = 0;

    for (;;) {
        (void)esp_task_wdt_reset();
        const uint64_t t_debut = horloge_us();
        uint16_t drapeaux_tour = AIRC_Q_OK;
        bool mouvement = false;

        /* --- 0. ce que le coeur 0 a a dire ------------------------------- */
        VersAcquisition vers_e1;
        portENTER_CRITICAL(&s_mux_vers_e1);
        vers_e1 = s_vers_e1;
        s_vers_e1.materiel_neuf = false;
        s_vers_e1.sys_neuf      = false;
        s_vers_e1.diag_neuf     = false;
        portEXIT_CRITICAL(&s_mux_vers_e1);

        detections_definir_etat(&s_detections, (EtatSysteme)vers_e1.etat);
        if (vers_e1.materiel_neuf) {
            detections_maj_systeme(&s_detections, t_debut, &vers_e1.materiel);
        }
        if (vers_e1.sys_neuf) {
            memset(&s_trame_e1, 0, sizeof s_trame_e1);
            s_trame_e1.type  = (uint8_t)AIRC_T_SYS;
            s_trame_e1.u.sys = vers_e1.sys;
            (void)publier(s_trame_e1);
            s_compteurs.enregistrer((uint8_t)AIRC_SRC_SYS, 1u);
        }
        if (vers_e1.diag_neuf) {
            /* Defaut D9 — CDC ENF-306. « Renoncements comptes, jamais
               silencieux » n'a de sens que si le compte SORT de la carte.
               ⚠️ Aucun `s_compteurs.enregistrer` ici : AIRC_T_DIAG n'est pas
               une source de mesure, et le declarer comme telle ferait mentir
               le masque de sources de l'en-tete (EX-08). */
            memset(&s_trame_e1, 0, sizeof s_trame_e1);
            s_trame_e1.type   = (uint8_t)AIRC_T_DIAG;
            s_trame_e1.u.diag = vers_e1.diag;
            (void)publier(s_trame_e1);
        }

        /* --- 1. impulsion par seconde — CDC EF-106, EF-103b -------------- */
        const uint32_t pps_vu = s_pps_compteur;
        if (pps_vu != s_pps_compteur_traite) {
            s_pps_compteur_traite = pps_vu;
            const uint64_t t_pps = s_pps_horodatage_us;
            s_gnss.sur_impulsion_pps(t_pps);

            /* ⚠️ CET APPEL TOUCHE LE BUS PARTAGE, et il le touchait SANS
             * VERROU jusqu'au 5 aout 2026. `qmi8658_pps()` echantillonne le
             * compteur du capteur par un transfert SPI de 3 octets
             * (qmi8658.h §EF-103b) ; le pilote ne prend aucun verrou lui-meme,
             * son en-tete le dit explicitement. Sur un bus qu'on croyait dedie
             * c'etait sans consequence. Sur le bus REELLEMENT partage avec la
             * carte SD, c'etait une transaction de 3 octets pouvant s'entrelacer
             * avec une ecriture de bloc — les deux rendant des octets faux.
             * Ce chemin-la ne se voyait dans AUCUN compteur.
             *
             * Meme regle R1 que la lecture du FIFO : essai sans attente. Un
             * refus ne coute qu'UNE mesure de derive sur une par seconde, et il
             * est compte. La derive d'horloge est une moyenne longue : elle
             * tolere sans dommage un echantillon manquant, ce que le pilote
             * gere deja par `pps_amorcee` / `nb_pps_rejetees`. */
            if (spi_essayer_coeur1()) {
                (void)qmi8658_pps(&s_imu, t_pps);
                rendre(s_verrou_spi);
            }
        }

        /* --- 2. FIFO inertiel — le chemin qui a une echeance dure ---------
         * ⚠️ R1 du §5 : ESSAI SANS ATTENTE. Ce chemin ne doit jamais bloquer
         * sur le bus partage avec la carte SD. Un refus ne perd RIEN — les
         * echantillons restent dans le FIFO materiel (128 ech = 32 ms a 4 kHz)
         * et sont lus au tour suivant, 1 ms plus tard. Le refus est compte
         * dans `spi_essayer_coeur1`, la perte reelle ne se produirait qu'au
         * debordement du FIFO et porte alors AIRC_Q_DEFAUT_TEMPOREL. */
        /* ⚠️ REGROUPEMENT DES LECTURES — CORRECTIF DU 2 SEPTEMBRE 2026.
         *
         * Mesure U9 avant correctif : 6 126 Hz effectifs pour 7 174,4 Hz
         * annonces, soit 853 pour mille. 15 % DES ECHANTILLONS DISPARAISSAIENT
         * SANS QU'AUCUN COMPTEUR DE PERTE NE BOUGE — DEBORDEMENTS_FIFO,
         * dt aberrants, re-ancrages, tous a zero. Ils repondent a une autre
         * question : ce qui a deborde du FIFO, jamais ce qui n'y est pas entre.
         *
         * Mecanisme, mesure et non suppose : pendant la lecture, FIFO_RD_MODE
         * se met automatiquement (fiche QMI8658A, Table 24, bit 7) et GELE le
         * tampon — le capteur continue de convertir, mais le FIFO n'accepte
         * plus rien. La lecture durait 364 us et se repetait 493 fois par
         * seconde : 176 pour mille de temps sourd, pour 147 pour mille de
         * perte constatee. Les deux nombres se recoupent.
         *
         * Sur ces 364 us, 53 seulement sont du transfert utile (66 octets a
         * 10 MHz) ; les ~310 restantes sont des frais fixes — prise du verrou
         * de bus, beginTransaction, bascules de CS, trois transactions SPI
         * distinctes. Ces frais se paient PAR LECTURE, pas par octet : les
         * amortir sur des lots plus gros est la seule voie qui ne change ni le
         * capteur ni le cablage.
         *
         * ⚠️ POURQUOI 4 ET PAS PLUS. Le lot ne doit pas depasser la profondeur
         * REELLE du FIFO, sans quoi on remplacerait une perte silencieuse par
         * un debordement — moins grave car annonce, mais une perte quand meme.
         * Cette profondeur reelle n'est pas connue : la fiche annonce 128 jeux
         * (768 mots), le plateau mesure hier plafonnait a 342 mots, ce qui
         * suggere 384 mots (64 jeux) — soit la moitie. Tant que la question
         * n'est pas tranchee, on dimensionne sur l'hypothese BASSE :
         *     7174,4 Hz / (493 Hz / 4) = 58 jeux < 64.
         * ⚠️ NE PAS AUGMENTER CE DIVISEUR sans avoir d'abord mesure la
         * profondeur reelle. A 8, le lot vaudrait 116 jeux et deborderait si
         * l'hypothese basse est la bonne. */
        static uint8_t compte_tours_fifo = 0u;
        compte_tours_fifo = (uint8_t)((compte_tours_fifo + 1u) & 0x03u);
        if (compte_tours_fifo == 0u && spi_essayer_coeur1()) {
            /* ⚠️ CHRONOMETRE LA LECTURE ELLE-MEME. U9 dit qu'on perd 15 %
               des echantillons sans qu'aucun compteur de perte ne bouge. La
               premiere hypothese a verifier est que le FIFO est SOURD pendant
               qu'on le lit (FIFO_RD_MODE se met tout seul et gele le tampon) :
               si c'est vrai, la perte vaut duree_de_lecture x frequence_de
               _lecture, et ce produit doit se retrouver dans les 15 %. Un seul
               couple d'horloges par BLOC — pas par echantillon : le cout est
               de 1,8 us pour douze echantillons, il ne fausse pas la mesure. */
            const int64_t t_fifo0 = esp_timer_get_time();
            const uint16_t n = qmi8658_lire_fifo(&s_imu, &s_bloc_imu, t_debut);
            s_fifo_lecture_us += (uint32_t)(esp_timer_get_time() - t_fifo0);
            s_fifo_nb_lectures++;
            rendre(s_verrou_spi);

            if (n > 0u) {
                /* ⚠️ INSTANTANE DU DERNIER ECHANTILLON BRUT — pour la commande
                   console 's'. Sans lui, « l'auto-test est vert » est la seule
                   reponse a « est-ce que je recolte des donnees », et ce n'est
                   pas une reponse : un composant peut acquitter, se configurer,
                   et ne rien produire. Trois axes bruts au repos doivent porter
                   la gravite — c'est la seule verification que personne ne peut
                   contourner. Ecriture non protegee, lecture d'affichage
                   seulement : une valeur decousue s'y verrait et ne decide de
                   rien. */
                s_imu_dernier_n  = n;
                s_imu_dernier_ax = s_bloc_imu.ax[n - 1u];
                s_imu_dernier_ay = s_bloc_imu.ay[n - 1u];
                s_imu_dernier_az = s_bloc_imu.az[n - 1u];
                s_imu_dernier_gx = s_bloc_imu.gx[n - 1u];
                s_imu_dernier_gy = s_bloc_imu.gy[n - 1u];
                s_imu_dernier_gz = s_bloc_imu.gz[n - 1u];
                s_imu_blocs_lus++;
                s_imu_ech_lus += n;

                const Qmi8658Diag* d = qmi8658_diag(&s_imu);
                const uint16_t cad_a = (d != NULL) ? d->odr_accel_reel_hz : 0u;
                const uint16_t cad_g = (d != NULL) ? d->odr_gyro_reel_hz : 0u;

                /* ⚠️ HYPOTHESE D'HORODATAGE, et elle est dite : le DERNIER
                   echantillon du FIFO est suppose contemporain de la lecture.
                   L'erreur est bornee par la latence de service du FIFO, et le
                   pilote signale par AIRC_Q_DEFAUT_TEMPOREL toute cadence
                   moyenne hors +/-5 %. */
                const uint64_t recul_a = (cad_a > 0u)
                    ? ((uint64_t)(n - 1u) * 1000000ull / cad_a) : 0ull;
                uint64_t t_premier = (s_bloc_imu.t_local_us > recul_a)
                    ? (s_bloc_imu.t_local_us - recul_a) : 0ull;

                /* ⚠️ CONTINUITE DE CADENCE ENTRE BLOCS — corrige le 2 septembre
                 * 2026, et c'est la cause des « dt aberrants ».
                 *
                 * Le rétro-datage ci-dessus ancre CHAQUE bloc sur SON instant
                 * de lecture. Or cet instant gigue : la boucle d'acquisition
                 * n'est pas parfaitement periodique. Quand un tour arrive tot,
                 * le premier echantillon du nouveau bloc se retrouve date AVANT
                 * le dernier du bloc precedent — l'ecart devient nul ou
                 * negatif, et le controle de coherence temporelle de
                 * `detections.cpp` compte un « dt aberrant ». Mesure :
                 * 1230 en quelques secondes, soit environ un par bloc.
                 *
                 * ⚠️ CE N'ETAIT PAS LE CAPTEUR. Le QMI8658 sort ses
                 * echantillons a cadence FIXE ; c'est notre instant de lecture
                 * qui bouge. Dater les echantillons par continuite de cadence
                 * depuis le dernier publie restitue ce que le capteur a
                 * reellement fait, au lieu de reporter sur les donnees la
                 * gigue de celui qui les lit.
                 *
                 * ⚠️ ET CE N'EST PAS UN LISSAGE AVEUGLE. La correction n'est
                 * appliquee que si le chevauchement reste sous la duree d'un
                 * bloc — c'est-a-dire s'il est explicable par la gigue. Au-dela
                 * il s'agit d'une derive reelle (un bloc manque, une lecture
                 * tres en retard) : on RE-ANCRE sur l'instant de lecture et on
                 * le COMPTE (ENF-306). Corriger sans compter ferait disparaitre
                 * le symptome ET l'information. */
                const uint64_t periode_a = (cad_a > 0u)
                    ? (1000000ull / (uint64_t)cad_a) : 250ull;
                /* ⚠️ LA CORRECTION EST SYMETRIQUE, ET ELLE NE L'ETAIT PAS.
                 * Premiere version : on ne corrigeait que le CHEVAUCHEMENT (un
                 * tour arrive tot). Elle a fait tomber les dt aberrants de 1230
                 * a 546 — donc la moitie venait de l'autre sens : un tour EN
                 * RETARD creuse un TROU entre le dernier echantillon du bloc
                 * precedent et le premier du nouveau, et au-dela de quatre
                 * periodes le controle de coherence le compte aberrant.
                 *
                 * Or dans les deux cas le capteur a fait la meme chose : sortir
                 * ses echantillons a cadence fixe. Rien n'a ete perdu — le FIFO
                 * les a gardes, et son statut le confirme (ni debordement ni
                 * plein). Le trou n'est pas dans les donnees, il est dans notre
                 * facon de les dater. La cadence du capteur est donc la verite,
                 * et l'instant de lecture ne sert qu'a se re-ancrer quand
                 * l'ecart depasse ce que la gigue peut expliquer. */
                /* ⚠️ C'EST LE FIFO QUI DIT S'IL Y A UN TROU, PAS UNE TOLERANCE.
                 * J'ai d'abord borne la correction a « une duree de bloc ».
                 * C'etait arbitraire, et la mesure l'a puni : 20 % des tours
                 * depassent cette borne, chaque depassement re-ancrait, et
                 * chaque re-ancrage creait le saut qu'il pretendait eviter
                 * (1462 aberrants, 733 re-ancrages — pire qu'avant).
                 *
                 * Le bon critere etait sous la main. TANT QUE LE FIFO N'A PAS
                 * DEBORDE, AUCUN ECHANTILLON N'A ETE PERDU : la suite temporelle
                 * est continue quel que soit notre retard a la lire, parce que
                 * le capteur a echantillonne a cadence fixe et que le FIFO a
                 * tout garde. Le « trou » n'est alors pas dans les donnees, il
                 * est dans notre facon de les dater.
                 *
                 * Et quand le FIFO DEBORDE, le pilote le dit : il pose
                 * AIRC_Q_DEFAUT_TEMPOREL sur le bloc et incremente
                 * `nb_debordements_fifo`. La, des echantillons manquent
                 * vraiment, la continuite serait un mensonge, et on se
                 * re-ancre sur l'instant de lecture en le comptant. */
                if (s_t_dernier_ech_us != 0ull && periode_a > 0ull) {
                    /* ⚠️ LE COMPTEUR DE DEBORDEMENTS, PAS LE DRAPEAU. Le
                       drapeau AIRC_Q_DEFAUT_TEMPOREL couvre DEUX choses : le
                       debordement du FIFO (des echantillons manquent) ET une
                       cadence moyenne hors +/-5 % (rien ne manque, le rythme
                       derive). Le prendre pour critere de perte confondait les
                       deux : 15 536 re-ancrages sur 15 645 blocs, soit 99 %,
                       chacun fabriquant le saut qu'il pretendait eviter.
                       Seul `nb_debordements_fifo` compte une perte AVEREE. */
                    const uint32_t deb = (d != NULL) ? d->nb_debordements_fifo : 0u;
                    const bool perte_reelle = (deb != s_nb_debordements_vus);
                    s_nb_debordements_vus = deb;
                    if (!perte_reelle) {
                        t_premier = s_t_dernier_ech_us + periode_a;
                    } else {
                        s_nb_reancrages_horodatage++;
                    }
                }
                s_t_dernier_ech_us = t_premier
                                   + (uint64_t)(n - 1u) * periode_a;

                /* ⚠️ PAS D'APPEL A `airc_verifier_accel` / `airc_verifier_gyro`
                   SUR CES DEUX VOIES, ET C'EST DELIBERE.
                   Ces fonctions prennent une echelle ENTIERE en mg par LSB. A
                   +/-16 g le quantum du QMI8658 vaut 0,488 mg par LSB : aucun
                   entier ne le represente. Passer 1 ferait lever AIRC_Q_ECRETE
                   des 15 500 LSB, c'est-a-dire des 7,6 g au lieu de 15,5 g —
                   un drapeau FAUX sur une voie ou l'ecretage est precisement
                   l'information qu'on cherche.
                   Le pilote, lui, connait ses seuils EN LSB
                   (`Qmi8658Diag.seuil_ecretage_accel_lsb`) et pose deja
                   AIRC_Q_ECRETE, AIRC_Q_FIGE et AIRC_Q_DEFAUT_TEMPOREL sur le
                   bloc. On lui fait confiance plutot que de superposer un
                   controle moins precis que lui. */
                const uint16_t q_a = s_bloc_imu.drapeaux_accel;
                const uint16_t q_g = s_bloc_imu.drapeaux_gyro;
                drapeaux_tour = (uint16_t)(drapeaux_tour | q_a | q_g);

                /* Log : la donnee BRUTE, telle quelle, en unites capteur
                   (CDC EF-108, ENF-301). */
                publier_bloc_inertiel((uint8_t)AIRC_T_ACC,
                                      s_bloc_imu.ax, s_bloc_imu.ay, s_bloc_imu.az,
                                      n, cad_a, t_premier, q_a);
                publier_bloc_inertiel((uint8_t)AIRC_T_GYR,
                                      s_bloc_imu.gx, s_bloc_imu.gy, s_bloc_imu.gz,
                                      n, cad_g, t_premier, q_g);

                s_compteurs.enregistrer((uint8_t)AIRC_SRC_ACCEL, n);
                s_compteurs.enregistrer((uint8_t)AIRC_SRC_GYRO, n);

                /* Detections : sur les valeurs converties dans le repere CORPS
                   Z-BAS, en unites physiques entieres. La conversion est faite
                   ici, sur une COPIE : la voie de log n'est pas touchee. */
                const uint16_t fs_a_g   = (d != NULL) ? d->pleine_echelle_accel_g : 0u;
                const uint16_t fs_g_dps = (d != NULL) ? d->pleine_echelle_gyro_dps : 0u;

                /* ⚠️ FACTEURS SORTIS DE LA BOUCLE — mesure du 2 septembre 2026.
                 * `lsb_vers_mg` et `lsb_vers_mdegs` refaisaient, POUR CHACUN
                 * DES SIX AXES DE CHAQUE ECHANTILLON, la meme multiplication
                 * 64 bits par des constantes qui ne changent pas de tout le
                 * bloc : `lsb * 1000 * pleine_echelle / 32768`. A 7174 Hz cela
                 * fait 43 000 multiplications 64 bits par seconde pour un
                 * produit toujours identique.
                 * Le chronometre a designe ce poste comme le PLUS COUTEUX des
                 * trois : ~2,0 us par echantillon, devant les detections
                 * accelerometre (~1,8) et gyroscope (~1,4).
                 * ⚠️ Le facteur accelerometre tient sur 32 bits (16 x 1000 =
                 * 16000, et 32768 x 16000 < 2^31) ; celui du gyroscope, non
                 * (2048 x 1000 x 32768 depasse), il reste donc en 64 bits. On
                 * ne force pas un type trop court pour gagner un cycle : ce
                 * serait un debordement silencieux sur la voie la plus
                 * rapide. */
                const int32_t fac_a    = (int32_t)fs_a_g * 1000;
                const int64_t fac_g    = (int64_t)fs_g_dps * 1000;

                /* `periode_a` est deja calculee plus haut, avec la continuite
                   de cadence. Une seconde declaration masquerait la premiere. */
                /* ⚠️ CHRONOMETRER AVANT D'OPTIMISER. La charge du coeur 1 est
                   a 47 % pour un plafond de 30 (ENF-103), et je me suis deja
                   trompe une fois en l'attribuant a l'anneau plein : la ligne
                   de base « 27 % » avait ete mesuree alors que la centrale ne
                   produisait RIEN. On mesure donc les deux moities du travail
                   separement — la lecture du FIFO d'un cote, le traitement par
                   echantillon de l'autre — au lieu de deviner laquelle pese. */
                const int64_t t_det0 = esp_timer_get_time();
                for (uint16_t i = 0; i < n; ++i) {
                    const int16_t brut_a[3] = { s_bloc_imu.ax[i], s_bloc_imu.ay[i],
                                                s_bloc_imu.az[i] };
                    const int16_t brut_g[3] = { s_bloc_imu.gx[i], s_bloc_imu.gy[i],
                                                s_bloc_imu.gz[i] };
                    int32_t corps_a[3];
                    int32_t corps_g[3];
                    qmi8658_vers_corps(&orientation, brut_a, corps_a);
                    qmi8658_vers_corps(&orientation, brut_g, corps_g);

                    const uint64_t t_ech = t_premier + (uint64_t)i * periode_a;

                    const int32_t ax_mg = (int32_t)((corps_a[0] * fac_a) / 32768);
                    const int32_t ay_mg = (int32_t)((corps_a[1] * fac_a) / 32768);
                    const int32_t az_mg = (int32_t)((corps_a[2] * fac_a) / 32768);

                    detections_maj_accel(&s_detections, t_ech,
                                         ax_mg, ay_mg, az_mg, q_a);
                    detections_maj_gyro(&s_detections, t_ech,
                                        (int32_t)((corps_g[0] * fac_g) / 32768),
                                        (int32_t)((corps_g[1] * fac_g) / 32768),
                                        (int32_t)((corps_g[2] * fac_g) / 32768), q_g);

                    /* Reveil sur mouvement — CDC EF-253, MOTIF_ACTIVITE. Le
                       critere est volontairement grossier : c'est un stimulus
                       de machine a etats, pas une detection. Au repos et a plat
                       la force specifique vaut (0, 0, -1000) mg (detections.h). */
                    if (ax_mg > 300 || ax_mg < -300 || ay_mg > 300 || ay_mg < -300
                        || az_mg > -700 || az_mg < -1300) {
                        mouvement = true;
                    }
                }
                s_acq_det_us += (uint32_t)(esp_timer_get_time() - t_det0);
                s_acq_det_ech += n;
                if (s_acq_t0_us == 0u) { s_acq_t0_us = (uint64_t)esp_timer_get_time(); }
                s_acq_total += n;
            }
        }
        /* ⚠️ Pas de `else` qui compte ici : `spi_essayer_coeur1()` a deja
         * compte le refus (s_spi_refus_acq + agregat). Compter deux fois
         * publierait un chiffre faux, ce qui est le defaut que ce projet
         * combat. */

        /* --- 3. GNSS — CDC EF-104, EF-105, EF-106 ------------------------ */
        s_gnss.alimenter();
        AircGnss fix;
        if (s_gnss.prendre_fix(&fix)) {
            fix.drapeaux_qualite = (uint16_t)(fix.drapeaux_qualite
                | airc_verifier_gnss(&fix, &etat_gnss_plausibilite));
            drapeaux_tour = (uint16_t)(drapeaux_tour | fix.drapeaux_qualite);

            memset(&s_trame_e1, 0, sizeof s_trame_e1);
            s_trame_e1.type    = (uint8_t)AIRC_T_GNSS;
            s_trame_e1.u.gnss  = fix;
            (void)publier(s_trame_e1);
            s_compteurs.enregistrer((uint8_t)AIRC_SRC_GNSS, 1u);

            EchantillonGnssDet g;
            memset(&g, 0, sizeof g);
            g.horodatage_us    = t_debut;
            g.latitude_udeg    = fix.latitude_udeg;
            g.longitude_udeg   = fix.longitude_udeg;
            g.vitesse_sol_mms  = vitesse_horizontale_mms(fix.vitesse_nord_mms,
                                                        fix.vitesse_est_mms);
            g.nb_satellites    = fix.nb_satellites;
            g.type_fix         = fix.type_fix;
            g.drapeaux_qualite = fix.drapeaux_qualite;
            detections_maj_gnss(&s_detections, &g);

            /* ⚠️ `fix_connu` VEUT DIRE « UNE POSITION EST CONNUE », PAS
             * « UN MESSAGE EST ARRIVE » — corrige le 2 septembre 2026.
             *
             * `prendre_fix()` rend vrai des qu'un NAV-PVT est recu. Or u-blox
             * remplit TOUJOURS les champs de latitude et de longitude, meme
             * avec `fixType = 0` : ce sont des residus. Le code posait
             * `fix_connu = true` et recopiait ces residus. Releve, carte
             * immobile en interieur :
             *     gnss : fix=0 sat=0  lat=-23492660 lon=151319010 udeg
             * une position en Australie, publiee comme si elle etait mesuree.
             *
             * ⚠️ ET TOUT L'AVAL SE FIE A CE BOOLEEN : la charge du paquet
             * radio CHAUD, celle du paquet FROID, et `position_dans_terrain`
             * — c'est-a-dire une CONDITION D'ARMEMENT. Le vehicule aurait
             * emis des coordonnees fausses vers la station sol et juge sa
             * position par rapport au terrain sur un residu. Corriger le sens
             * de ce booleen a la source repare les trois d'un coup.
             *
             * Le predicat vit dans `firmware/commun` et non ici : le PC et la
             * station sol decodent les memes trames et doivent trancher
             * pareil. Il ecarte aussi le type 5 (« temps seul »), qui EST un
             * fix pour le recepteur et ne porte AUCUNE position — un test
             * naif `type_fix != 0` l'aurait accepte.
             *
             * Ce qui reste publie sans condition : le type de fix, le nombre
             * de satellites, les drapeaux et l'horodatage. Ce sont des FAITS
             * sur l'etat du recepteur, et les taire empecherait de
             * diagnostiquer une antenne masquee. Seule la POSITION est
             * retenue — et les champs gardent alors leur derniere valeur
             * connue, qu'aucun consommateur n'atteint puisqu'ils passent tous
             * par `fix_connu`. */
            const bool position_reelle = airc_fix_porte_position(fix.type_fix);

            portENTER_CRITICAL(&s_mux_vers_e2);
            s_vers_e2.fix_connu       = position_reelle;
            if (position_reelle) {
                s_vers_e2.latitude_udeg   = fix.latitude_udeg;
                s_vers_e2.longitude_udeg  = fix.longitude_udeg;
                s_vers_e2.vitesse_sol_mms = g.vitesse_sol_mms;
            }
            s_vers_e2.nb_satellites   = fix.nb_satellites;
            s_vers_e2.type_fix        = fix.type_fix;
            s_vers_e2.drapeaux_gnss   = fix.drapeaux_qualite;
            s_vers_e2.t_fix_us        = t_debut;
            portEXIT_CRITICAL(&s_mux_vers_e2);
        }

        /* --- 4. magnetometre — CDC EF-109b ------------------------------- */
        if (t_debut >= prochain_mag_us) {
            prochain_mag_us = t_debut + AIRC_PERIODE_MAG_US;
            if (prendre(s_verrou_wire, AIRC_ATTENTE_BUS_ACQ)) {
                Qmc6310Mesure m;
                const bool neuf = qmc6310_lire(&s_mag, &m, t_debut);
                rendre(s_verrou_wire);
                if (neuf) {
                    memset(&s_trame_e1, 0, sizeof s_trame_e1);
                    s_trame_e1.type = (uint8_t)AIRC_T_MAG;
                    AircBlocInertiel& b = s_trame_e1.u.bloc;
                    b.t0_us            = (uint32_t)m.t_us;
                    b.cadence_hz       = 1000000u / AIRC_PERIODE_MAG_US;
                    b.nb_echantillons  = 1u;
                    b.x[0] = m.x; b.y[0] = m.y; b.z[0] = m.z;
                    /* Ici l'echelle entiere est EXACTE : a +/-30 G le quantum du
                       QMC6310 vaut 1 mG par LSB tout rond (qmc6310.h). Le
                       controle commun est donc legitime — contrairement aux
                       voies inertielles. */
                    b.drapeaux_qualite = (uint16_t)(m.drapeaux
                        | airc_verifier_magneto(&b.x[0], &b.y[0], &b.z[0], 1u,
                                                s_mag.cfg.echelle_mg_par_lsb));
                    drapeaux_tour = (uint16_t)(drapeaux_tour | b.drapeaux_qualite);
                    (void)publier(s_trame_e1);
                    s_compteurs.enregistrer((uint8_t)AIRC_SRC_MAGNETO, 1u);
                }
            } else if (s_nb_renoncements_wire < 0xFFFFFFFFu) {
                s_nb_renoncements_wire++;
            }
        }

        /* --- 5. barometre — CDC EF-107 ----------------------------------- */
        if (t_debut >= prochain_env_us) {
            prochain_env_us = t_debut + AIRC_PERIODE_ENV_US;
            if (prendre(s_verrou_wire, AIRC_ATTENTE_BUS_ACQ)) {
                Bme280Mesure m;
                const bool neuf = bme280_lire(&s_baro, &m, t_debut);
                rendre(s_verrou_wire);
                if (neuf) {
                    int32_t vitesse_mms = 0;
                    portENTER_CRITICAL(&s_mux_vers_e2);
                    vitesse_mms = s_vers_e2.vitesse_sol_mms;
                    portEXIT_CRITICAL(&s_mux_vers_e2);

                    memset(&s_trame_e1, 0, sizeof s_trame_e1);
                    s_trame_e1.type = (uint8_t)AIRC_T_ENV;
                    bme280_vers_env(&m, 0u, vitesse_mms, &s_trame_e1.u.env);
                    drapeaux_tour = (uint16_t)(drapeaux_tour
                                               | s_trame_e1.u.env.drapeaux_qualite);
                    (void)publier(s_trame_e1);
                    s_compteurs.enregistrer((uint8_t)AIRC_SRC_ENV, 1u);

                    portENTER_CRITICAL(&s_mux_vers_e2);
                    s_vers_e2.env_connu       = true;
                    s_vers_e2.pression_pa     = s_trame_e1.u.env.pression_pa;
                    s_vers_e2.temperature_cdeg = s_trame_e1.u.env.temperature_cdeg;
                    s_vers_e2.humidite_pmille = s_trame_e1.u.env.humidite_pmille;
                    portEXIT_CRITICAL(&s_mux_vers_e2);
                }
            } else if (s_nb_renoncements_wire < 0xFFFFFFFFu) {
                s_nb_renoncements_wire++;
            }
        }

        /* --- 6. evenements nes sur le coeur 0 ---------------------------- */
        if (s_file_evt_e2 != NULL) {
            DetectionEvenement e;
            while (xQueueReceive(s_file_evt_e2, &e, 0) == pdTRUE) {
                publier_evenement(e, t_debut);
            }
        }

        /* --- 7. evenements des detections — CDC EF-401 a EF-411 ---------- */
        {
            DetectionEvenement e;
            while (detections_evenement_suivant(&s_detections, &e)) {
                publier_evenement(e, t_debut);
            }
        }

        /* --- 8. ce que le coeur 0 doit savoir ---------------------------- */
        const uint64_t t_fin = horloge_us();
        t_occupe_us += (t_fin - t_debut);
        ++nb_tours;

        /* Defaut D8 : bascule de fenetre AVANT publication, pour que le tour
           qui vient d'etre mesure entre dans la fenetre neuve et non dans celle
           qu'on est en train de clore. */
        if (fenetre_drapeaux_us == 0u) {
            fenetre_drapeaux_us = t_fin;
        } else if (t_fin - fenetre_drapeaux_us >= (uint64_t)AIRC_PERIODE_SYS_US) {
            drapeaux_precedent  = drapeaux_fenetre;
            drapeaux_fenetre    = AIRC_Q_OK;
            fenetre_drapeaux_us = t_fin;
        }
        drapeaux_fenetre = (uint16_t)(drapeaux_fenetre | drapeaux_tour);

        portENTER_CRITICAL(&s_mux_vers_e2);
        if (mouvement) { s_vers_e2.mouvement = true; }
        /* ⚠️ AFFECTATION, plus un OU cumulatif (defaut D8) : ce champ est
           l'union sur une fenetre BORNEE, pas depuis le demarrage. */
        s_vers_e2.drapeaux_qualite     = (uint16_t)(drapeaux_fenetre
                                                    | drapeaux_precedent);
        s_vers_e2.nb_evenements_perdus = detections_evenements_perdus(&s_detections);
        s_vers_e2.nb_evenements_emis   = s_detections.nb_evenements_emis;
        s_vers_e2.nb_dt_aberrants      = s_detections.nb_dt_aberrants;
        s_vers_e2.gnss_muet            = s_gnss.est_muet(t_fin, AIRC_GNSS_SILENCE_US);
        s_vers_e2.charge_cpu_pct       = (uint8_t)s_charge_cpu_pct;
        portEXIT_CRITICAL(&s_mux_vers_e2);

        /* Charge CPU du coeur 1 — CDC ENF-103 (<= 30 %). Mesuree, pas estimee :
           fraction du temps passe hors attente sur une fenetre d'une seconde. */
        if (t_fin - t_charge_fenetre_us >= 1000000ull) {
            const uint64_t fenetre = t_fin - t_charge_fenetre_us;
            s_charge_cpu_pct = (uint32_t)((t_occupe_us * 100ull) / fenetre);
            if (s_charge_cpu_pct > 100u) { s_charge_cpu_pct = 100u; }
            s_acq_tours_par_s = nb_tours;
            t_charge_fenetre_us = t_fin;
            t_occupe_us = 0;
            nb_tours = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(AIRC_PERIODE_ACQ_MS));
    }
}

/* ===========================================================================
 *  17. TACHE DE JOURNAL — COEUR 0, contexte ②
 *
 *  Elle a le droit de bloquer 40 ms. C'est meme sa raison d'etre : la regle
 *  ENF-102 n'est pas seulement documentee, `Journal` verifie sur quel coeur il
 *  s'execute et REFUSE d'ecrire ailleurs.
 *
 *  ⚠️ ELLE EST LA SEULE TACHE QUI TOUCHE `s_journal` (defaut D1). Tout ce qui
 *  vient de `airc_sup` entre par `s_file_journal` et ressort par
 *  `s_journal_publie`. Voir §7 bis pour le pourquoi du comment.
 * ========================================================================= */

/* Rappel de progression du journal (journal.h, RappelProgression) — defaut D7.
 * ⚠️ `esp_task_wdt_reset()` rearme LA TACHE APPELANTE. Il n'est licite ici que
 * parce que le journal ne s'execute que dans `tache_journal`, et que celle-ci
 * s'est abonnee au chien de garde. C'est le second benefice de D1 : sans la
 * regle mono tache, ce rappel rearmerait parfois `airc_sup` — la tache qui
 * n'ecrit rien — pendant que `airc_log` se ferait tuer par le chien de garde. */
static void progression_journal(void* contexte)
{
    (void)contexte;
    (void)esp_task_wdt_reset();
}

/* Vide la file des demandes du superviseur. Appelee UNIQUEMENT depuis
 * `tache_journal` : c'est ce qui fait tenir l'invariant mono tache. */
static void traiter_demandes_journal(uint64_t maintenant_us)
{
    if (s_file_journal == NULL) {
        return;
    }
    MessageJournal d;
    while (xQueueReceive(s_file_journal, &d, 0) == pdTRUE) {
        switch (d.type) {
            case DemandeJournal::OUVRIR_RUN:
                (void)s_journal.ouvrir_run(d.entete, d.incert, d.rtc, d.horodatage_us);
                break;
            case DemandeJournal::FERMER_RUN:
                (void)s_journal.fermer_run(d.horodatage_us, d.fin_normale);
                break;
            case DemandeJournal::TENSION:
                /* ENF-308. La vidange d'urgence part d'ici, donc depuis la
                   tache qui a le droit de bloquer — et non depuis `airc_sup`
                   comme avant, ou elle preemptait une ecriture en cours. */
                (void)s_journal.surveiller_tension(d.horodatage_us, d.tension_mv);
                break;
            case DemandeJournal::SUPERVISION:
                s_journal.mettre_a_jour_supervision(d.drapeaux_qualite,
                                                    d.etat_systeme,
                                                    d.charge_cpu_pct);
                break;
            default:
                break;
        }
        /* Une demande peut avoir dure plusieurs secondes (fermeture). */
        (void)esp_task_wdt_reset();
    }
    (void)maintenant_us;
}

/* Publie l'instantane que tout le reste du firmware lira. */
static void publier_etat_journal()
{
    airc::StatsJournal sj;
    s_journal.lire_stats(sj);
    const uint8_t e = (uint8_t)s_journal.etat();
    const uint8_t d = (uint8_t)s_journal.defaut();

    portENTER_CRITICAL(&s_mux_journal);
    s_journal_publie.etat   = e;
    s_journal_publie.defaut = d;
    s_journal_publie.stats  = sj;
    portEXIT_CRITICAL(&s_mux_journal);
}

static void tache_journal(void* arg)
{
    (void)arg;
    (void)esp_task_wdt_add(NULL);

    for (;;) {
        (void)esp_task_wdt_reset();
        const uint64_t t = horloge_us();
        /* Les demandes AVANT le service : une ouverture de run demandee doit
           prendre effet au service qui suit immediatement, pas 5 ms plus tard.
           Une fermeture demandee, elle, doit s'executer avant que `servir` ne
           produise un battement de plus. */
        traiter_demandes_journal(t);
        (void)s_journal.servir(horloge_us());
        publier_etat_journal();
        vTaskDelay(pdMS_TO_TICKS(AIRC_PERIODE_LOG_MS));
    }
}

/* ===========================================================================
 *  18. TACHE RADIO — COEUR 0, contexte ②
 *
 *  Le fournisseur de charge suit le modele « pull » impose par radio.h : la
 *  valeur emise est celle de l'instant de l'emission, jamais une valeur mise en
 *  file quarante millisecondes plus tot.
 *
 *  ⚠️ CE QUE PORTENT LES TRAMES CHAUD ET FROID — defaut D2, D3.
 *
 *  Elles portent `AircChaud` (16 o) et `AircFroid` (25 o), les deux charges
 *  RADIO definies dans airc_trames.h. Elles ne portent PLUS `AircGnss` (42 o)
 *  ni `AircSys` (16 o) : recopier les charges du journal « pour ne pas inventer
 *  un format de plus » coutait un paquet CHAUD de 50 o, soit une DEMANDE
 *  d'occupation de 68,7 % en CLASSIQUE contre 50 % autorises au trafic
 *  periodique — le gestionnaire refusait donc une trame sur trois et la cadence
 *  d'etat tombait a 17,3 Hz pour 25 exiges (EF-302a), pendant que le compteur
 *  d'occupation affichait une valeur saine.
 *
 *  Chiffres apres correction, calcules avec radio_lora_temps_antenne_us :
 *    CLASSIQUE  CHAUD 24 o x 25 Hz + FROID 33 o x 5 Hz = 47,55 %
 *    MAX        CHAUD 24 o x 15 Hz + FROID 33 o x 3 Hz = 52,45 %
 *    BALISE                          FROID 33 o / 5 s  =  4,94 %
 *
 *  ⚠️ LA POSITION EST DANS LA TRAME LENTE AUSSI (defaut D3). En BALISE la
 *  trame lente est la SEULE emise (`periode_chaud_us = 0`) : sans elle, le mode
 *  dont la raison d'etre est de RETROUVER la voiture n'aurait jamais dit ou
 *  elle est. Elle y est dans les trois modes, pas « quand le mode est BALISE » :
 *  un format qui depend du mode se lit de travers le jour ou le mode n'est pas
 *  celui qu'on croit.
 *
 *  La serialisation reste faite par `firmware/commun/`, jamais a la main.
 * ========================================================================= */

static uint8_t fournisseur_charge(void* contexte, uint8_t type_trame,
                                  uint8_t* charge, uint8_t taille_max)
{
    (void)contexte;
    if (charge == NULL) { return 0u; }

    VersSuperviseur v;
    portENTER_CRITICAL(&s_mux_vers_e2);
    v = s_vers_e2;
    portEXIT_CRITICAL(&s_mux_vers_e2);

    int n = AIRC_ARGUMENT_INVALIDE;

    if (type_trame == (uint8_t)AIRC_T_CHAUD) {
        /* Pas de fix : rien a dire sur la position. Le creneau est compte
           (nb_creneaux_sans_donnee), jamais rempli d'une position de zeros —
           qui serait indiscernable d'un point au large du golfe de Guinee. */
        if (!v.fix_connu) { return 0u; }

        AircChaud c;
        memset(&c, 0, sizeof c);
        c.t0_us            = (uint32_t)v.t_fix_us;   /* date de MESURE du fix */
        c.latitude_udeg    = v.latitude_udeg;
        c.longitude_udeg   = v.longitude_udeg;
        c.drapeaux_qualite = v.drapeaux_gnss;
        /* ⚠️ La conversion mm/s -> cm/s LEVE AIRC_Q_HORS_BORNES si elle borne
           (ENF-301, ENF-306) : la valeur est bornee, jamais en silence. */
        c.vitesse_sol_cms  = airc_vitesse_mms_vers_cms(v.vitesse_sol_mms,
                                                       &c.drapeaux_qualite);
        n = airc_serialiser_chaud(&c, charge, taille_max);

    } else if (type_trame == (uint8_t)AIRC_T_FROID) {
        AircFroid f;
        memset(&f, 0, sizeof f);
        f.t0_us = (uint32_t)horloge_us();

        /* Position — defaut D3. Sans fix, on emet quand meme : la tension et
           l'etat valent d'etre dits. Mais la position absente se LIT :
           `type_fix` reste a 0 et AIRC_Q_FIX_DEGRADE est leve. Le sol ne peut
           donc pas prendre 0,0 pour une mesure. */
        f.drapeaux_qualite = v.drapeaux_qualite;
        if (v.fix_connu) {
            f.latitude_udeg  = v.latitude_udeg;
            f.longitude_udeg = v.longitude_udeg;
            f.nb_satellites  = v.nb_satellites;
            f.type_fix       = v.type_fix;
            f.drapeaux_qualite = (uint16_t)(f.drapeaux_qualite | v.drapeaux_gnss);
        } else {
            f.drapeaux_qualite = (uint16_t)(f.drapeaux_qualite | AIRC_Q_FIX_DEGRADE);
        }

        f.tension_batterie_mv    = v.tension_mv;
        f.courant_batterie_ma    = v.courant_ma;
        f.etat                   = v.etat_systeme;
        /* ⚠️ Autonomie non valide : on publie 0 ACCOMPAGNE de
           AIRC_Q_SOURCE_ABSENTE, pour que le sol lise « pas d'estimation » et
           non « batterie vide ». Les deux donneraient le meme chiffre et des
           conclusions opposees (CDC ENF-306). */
        f.autonomie_pct          = v.autonomie_valide ? v.autonomie_pct : 0u;
        f.remplissage_tampon_pct = s_tampon.remplissage_pct();
        f.charge_cpu_pct         = v.charge_cpu_pct;
        f.marge_pile_min_pct     = (uint8_t)(v.marge_pile_pmille / 10u);
        if (!v.autonomie_valide) {
            f.drapeaux_qualite = (uint16_t)(f.drapeaux_qualite | AIRC_Q_SOURCE_ABSENTE);
        }
        n = airc_serialiser_froid(&f, charge, taille_max);

    } else {
        return 0u;
    }

    /* Tampon trop petit ou charge invalide : on RENONCE, on ne tronque pas.
       Le creneau est alors compte comme « sans donnee ». */
    if (n <= 0) { return 0u; }
    return (uint8_t)n;
}

/* ---------------------------------------------------------------------------
 *  INSTANTANE DU DIAGNOSTIC RADIO — defaut D15.
 *
 *  ⚠️ POURQUOI CETTE COPIE EXISTE.
 *  `diagnostic()` rend une REFERENCE sur la structure vivante du gestionnaire,
 *  et `occupation_pmille()` somme dix tranches de 100 ms pendant que `servir()`
 *  — priorite 10, sur l'autre tache — fait tourner la fenetre et impute le
 *  temps d'antenne. Les lire depuis la supervision ou l'affichage donnait donc
 *  une occupation composite : une partie des tranches d'avant la rotation, une
 *  partie d'apres. Sur l'ecran, cela vaut une valeur fausse d'une tranche ; mais
 *  ces memes compteurs partent AUSSI dans la trame DIAG qui est journalisee et
 *  emise (defaut D9) — donc une valeur fausse dans un fichier de mesure.
 *
 *  Meme discipline que partout ailleurs dans ce fichier : UN producteur (la
 *  tache radio, qui possede le gestionnaire), une section critique, des
 *  consommateurs qui lisent une copie coherente.
 * ------------------------------------------------------------------------- */
static portMUX_TYPE     s_mux_diag_rf = portMUX_INITIALIZER_UNLOCKED;
static DiagnosticRadio  s_diag_rf_publie;
static bool             s_diag_rf_valide = false;

static void publier_diagnostic_radio(const DiagnosticRadio& d)
{
    portENTER_CRITICAL(&s_mux_diag_rf);
    s_diag_rf_publie = d;
    s_diag_rf_valide = true;
    portEXIT_CRITICAL(&s_mux_diag_rf);
}

/* Rend true si un instantane a deja ete publie. `sortie` n'est ecrite que dans
 * ce cas : pas de structure de zeros qui se lirait comme « radio muette ». */
static bool diagnostic_radio_publie(DiagnosticRadio* sortie)
{
    bool valide;
    portENTER_CRITICAL(&s_mux_diag_rf);
    valide = s_diag_rf_valide;
    if (valide && sortie != NULL) { *sortie = s_diag_rf_publie; }
    portEXIT_CRITICAL(&s_mux_diag_rf);
    return valide;
}

/* ---------------------------------------------------------------------------
 *  ⚠️ TOUT CE QUI TOUCHE A GestionnaireRadio EST FAIT PAR CETTE TACHE, ET PAR
 *     ELLE SEULE.
 *
 *  `relever_commande` et `deposer_commande` manipulent le MEME couple d'indices
 *  non atomiques (radio.h : « file des commandes montantes, remplie et videe
 *  sur le coeur 0 »). Deux TACHES du coeur 0 se preemptent : les appeler depuis
 *  la supervision et depuis `servir()` corromprait ces indices, donc perdrait
 *  ou dupliquerait une commande d'armement, silencieusement.
 *
 *  La supervision recoit donc les commandes par une file FreeRTOS, et depose
 *  ses demandes de changement de mode dans une SECONDE file, que cette tache
 *  est seule a consommer.
 *
 *  ⚠️ POURQUOI UNE FILE ET NON UNE CASE UNIQUE (defaut D14).
 *  C'etait une boite a une seule case (`s_mode_radio_demande`), ecrite par deux
 *  chemins de la supervision (la politique d'energie toutes les 20 ms, la
 *  commande montante) et videe par cette tache-ci toutes les 2 ms. La perte
 *  n'etait pas theorique : la radio lit la case, puis la remet a 0xFF ; toute
 *  demande deposee ENTRE ces deux instructions etait effacee sans trace. Et
 *  elle ne revenait jamais, parce que `s_politique_radio_appliquee` avait deja
 *  enregistre que la demande etait faite. Le vehicule restait alors dans un
 *  mode radio que rien, nulle part, n'avait decide — et l'en-tete de run, elle,
 *  publiait le mode REEL : le fichier restait honnete, seule la decision de
 *  bord etait fausse.
 *
 *  Trois choses maintenant : une file (rien n'est ecrase), un compteur
 *  (ENF-306 : ce qu'on jette est compte), et l'oubli deliberé de
 *  `s_politique_radio_appliquee` sur debordement, pour que la politique
 *  REDEMANDE au tour suivant au lieu de se croire appliquee.
 * ------------------------------------------------------------------------- */
static const uint8_t AIRC_FILE_CMD_PROFONDEUR = 4u;
static QueueHandle_t s_file_cmd = NULL;
static StaticQueue_t s_file_cmd_memoire;
static uint8_t s_file_cmd_stockage[AIRC_FILE_CMD_PROFONDEUR * sizeof(CommandeMontante)];
static volatile uint32_t s_nb_cmd_perdues = 0;

/* File des demandes de mode radio — defaut D14. Producteur : la supervision.
 * Consommateur : la tache radio, et elle seule. Profondeur 4 : le producteur
 * depose au plus une demande par tour de 20 ms, le consommateur vide toute la
 * file toutes les 2 ms. */
static const uint8_t AIRC_FILE_MODE_PROFONDEUR = 4u;
static QueueHandle_t s_file_mode = NULL;
static StaticQueue_t s_file_mode_memoire;
static uint8_t s_file_mode_stockage[AIRC_FILE_MODE_PROFONDEUR * sizeof(uint8_t)];
static volatile uint32_t s_nb_modes_perdus = 0;

/* Ecrit par la supervision. Mis a 0xFF quand une demande n'a pas pu etre
 * deposee, pour que la politique la REPOSE au tour suivant (voir ci-dessus). */
static uint8_t s_politique_radio_appliquee = 0xFFu;

/* Depose une demande de changement de mode. Appelee UNIQUEMENT par la tache de
 * supervision. Rend false si la demande n'a pas pu etre deposee — auquel cas
 * elle est comptee, et la politique est rendue « non appliquee ». */
static bool demander_mode_radio(uint8_t mode)
{
    if (mode >= (uint8_t)RADIO_NB_MODES) { return false; }
    if (s_file_mode != NULL && xQueueSend(s_file_mode, &mode, 0) == pdTRUE) {
        return true;
    }
    if (s_nb_modes_perdus < 0xFFFFFFFFu) { s_nb_modes_perdus++; }
    /* ⚠️ Le coeur du defaut D14 : sans cet oubli, la politique se croirait
       appliquee et ne redemanderait plus jamais ce mode. */
    s_politique_radio_appliquee = 0xFFu;
    return false;
}

static void tache_radio(void* arg)
{
    (void)arg;
    (void)esp_task_wdt_add(NULL);

    for (;;) {
        (void)esp_task_wdt_reset();
        if (s_rf != NULL) {
            /* Toute la file, pas une demande par tour : deux demandes deposees
               dans le meme intervalle de 2 ms doivent etre appliquees dans
               l'ordre ou elles ont ete prises, la derniere gagnant. */
            uint8_t demande = 0xFFu;
            while (s_file_mode != NULL
                   && xQueueReceive(s_file_mode, &demande, 0) == pdTRUE) {
                if (demande < (uint8_t)RADIO_NB_MODES) {
                    s_rf->changer_mode((ModeRadio)demande);
                }
            }

            s_rf->servir(horloge_us());

            CommandeMontante cmd;
            while (s_rf->relever_commande(&cmd)) {
                if (s_file_cmd == NULL
                    || xQueueSend(s_file_cmd, &cmd, 0) != pdTRUE) {
                    /* Une commande perdue est COMPTEE : le pilote doit pouvoir
                       constater que son ordre n'a pas ete suivi (ENF-306). */
                    if (s_nb_cmd_perdues < 0xFFFFFFFFu) { s_nb_cmd_perdues++; }
                }
            }

            /* Instantane du diagnostic radio — defaut D15. Publie ICI, par le
               proprietaire du gestionnaire, sous section critique : les autres
               taches le LISENT au lieu d'appeler `diagnostic()` pendant que
               `servir()` mute la fenetre glissante d'occupation. */
            publier_diagnostic_radio(s_rf->diagnostic());
        }
        vTaskDelay(pdMS_TO_TICKS(AIRC_PERIODE_RF_MS));
    }
}

/* ===========================================================================
 *  19. TACHE DE SUPERVISION — COEUR 0, contexte ②
 *
 *  C'est elle qui pilote tout : `etats_maj` decide, cette tache APPLIQUE.
 *
 *  ⚠️ CDC EF-254 — AUCUNE economie d'energie en etat ARME. La regle n'est pas
 *  reecrite ici : elle est LUE dans la table des politiques (etats.h §2), que
 *  `etats.cpp` verifie par `static_assert`. Ce fichier ne fait qu'obeir.
 *
 *  ⚠️ CDC EF-255 — le vehicule ANNONCE son endormissement AVANT de dormir. La
 *  sequence imposee par etats.h est respectee a la lettre : demande, emission,
 *  confirmation, puis seulement transition.
 * ========================================================================= */

static uint8_t s_politique_gnss_appliquee  = 0xFFu;
static bool    s_endormissement_depose     = false;
static uint32_t s_evt_radio_au_depot       = 0;
/* Mode pour lequel le defaut de budget radio a deja ete annonce (defaut D2).
 * 0xFF = rien d'annonce. Un defaut de dimensionnement se dit UNE fois par mode,
 * pas vingt fois par seconde : repete, il noierait ce qu'il annonce. */
static uint8_t s_budget_radio_dit_pour_mode = 0xFFu;

static void appliquer_politique(const PolitiqueEnergie* p)
{
    if (p == NULL) { return; }

    /* --- ecran — CDC EF-258 ------------------------------------------------ */
    if (etats_oled_allume(&s_etats)) { oled_rallumer(); } else { oled_eteindre(); }

    /* --- radio — CDC EF-302 -----------------------------------------------
     * On DEMANDE, on n'applique pas : seule la tache radio touche au
     * gestionnaire (voir §18).
     * ⚠️ `s_politique_radio_appliquee` n'est posee QUE si la demande a bien
     * ete deposee (defaut D14) : sinon la politique se croirait appliquee et
     * ne redemanderait plus jamais ce mode. */
    if (s_rf != NULL && p->mode_radio != s_politique_radio_appliquee) {
        uint8_t mode = 0xFFu;
        switch (p->mode_radio) {
            case RADIO_BALISE:
                mode = (uint8_t)RADIO_MODE_BALISE;
                break;
            case RADIO_RUN:
                mode = (uint8_t)(
                    (s_cfg.mode_radio == CONFIG_RADIO_MAX)    ? RADIO_MODE_MAX :
                    (s_cfg.mode_radio == CONFIG_RADIO_BALISE) ? RADIO_MODE_BALISE :
                                                                RADIO_MODE_CLASSIQUE);
                break;
            case RADIO_ECOUTE:
                mode = (uint8_t)RADIO_MODE_CLASSIQUE;
                break;
            default: break;   /* RADIO_ARRET : la couche physique reste en
                                 reception, seul l'emetteur se tait par absence
                                 de creneau. Eteindre le modem ferait perdre la
                                 voie montante, donc la commande d'armement. */
        }
        /* RADIO_ARRET (mode == 0xFF) : rien a demander, la politique EST
           appliquee. Sinon, `demander_mode_radio` remettra cette valeur a 0xFF
           si le depot echoue — la politique redemandera alors au tour suivant. */
        s_politique_radio_appliquee = p->mode_radio;
        if (mode != 0xFFu) {
            if (!demander_mode_radio(mode)) {
                /* `demander_mode_radio` a deja remis la politique a 0xFF et
                   compte la perte. On la DIT en plus : un ordre de mode qui
                   n'arrive pas est exactement le genre de renoncement qui doit
                   laisser une trace horodatee (ENF-306). */
                deposer_evenement_e2((uint8_t)AIRC_EVT_DEFAUT_SYS, 2 /* warning */,
                                     (int32_t)DET_DEF_DEMANDE_MODE_PERDUE,
                                     (int32_t)mode,
                                     (int32_t)s_nb_modes_perdus, horloge_us());
            }
        }
    }

    /* --- GNSS — CDC EF-252 ------------------------------------------------ */
    if (p->mode_gnss != s_politique_gnss_appliquee) {
        s_politique_gnss_appliquee = p->mode_gnss;
        /* ⚠️ Le pilote GnssUbx n'expose PAS de commande d'economie d'energie
           (gnss_ubx.h). La politique est donc CONSTATEE et journalisee, pas
           appliquee. C'est un mode degrade EXPLICITE (CDC ENF-306) : la
           consommation en VEILLE n'est pas celle qu'annonce EF-251. */
        deposer_evenement_e2((uint8_t)AIRC_EVT_DEFAUT_SYS, 0 /* info */,
                             (int32_t)DET_DEF_AUTONOMIE_INCONNUE,
                             (int32_t)p->mode_gnss, 0, horloge_us());
    }

    /* --- sommeil — CDC EF-253, ENF-306 -------------------------------------
     *
     * ⚠️ LE SOMMEIL PROFOND N'EST PAS ARME, ET L'ETAT SOMMEIL EST RETIRE.
     *
     * Le deep sleep de l'ESP32-S3 REDEMARRE le processeur : sans source de
     * reveil, la carte ne repart que sur un appui manuel. Or le reveil prevu
     * par EF-253 est le MOUVEMENT, et ni le pilote QMI8658 ni sa configuration
     * n'exposent de reveil sur mouvement, ni meme de broche d'interruption
     * (qmi8658.h) — brochage non verifie carte en main par-dessus le marche.
     * Le raisonnement complet et les trois conditions de reintroduction sont
     * dans etats.h §0 ; la machine a etats ne conduit plus a ETAT_SOMMEIL.
     *
     * Ce qui reste applique en VEILLE : ecran eteint, radio en balise. Ce qui
     * ne l'est pas : l'economie GNSS et la reduction de cadence. La
     * consommation en VEILLE n'est donc PAS celle qu'annoncait EF-251, et
     * l'autonomie de baseline.md §1.1 a ete corrigee en consequence
     * (phase-0.md §3.2 D10). On l'ANNONCE une fois, par evenement, plutot que
     * de laisser croire a une economie qui n'a pas lieu.
     * ------------------------------------------------------------------- */
    if (etats_sommeil_autorise(&s_etats)) {
        static bool annonce_faite = false;
        if (!annonce_faite) {
            annonce_faite = true;
            deposer_evenement_e2((uint8_t)AIRC_EVT_DEFAUT_SYS, 1 /* advisory */,
                                 (int32_t)DET_DEF_AUTONOMIE_INCONNUE,
                                 (int32_t)ETAT_SOMMEIL, 0, horloge_us());
        }
    }
}

static void composer_conditions(ConditionsArmement* c);

/* --- marge de pile de la tache la plus serree — CDC ENF-105 --------------- */
static TaskHandle_t s_taches[4]  = { NULL, NULL, NULL, NULL };
static const uint32_t s_piles[4] = { AIRC_PILE_ACQ, AIRC_PILE_LOG,
                                     AIRC_PILE_RF,  AIRC_PILE_SUP };

static uint16_t marge_pile_min_pmille(void)
{
    uint16_t minimum = 1000u;
    for (unsigned i = 0; i < 4u; ++i) {
        if (s_taches[i] == NULL) { continue; }
        const uint32_t reste_o = (uint32_t)uxTaskGetStackHighWaterMark(s_taches[i]);
        uint32_t pmille = (reste_o * 1000u) / s_piles[i];
        if (pmille > 1000u) { pmille = 1000u; }
        if ((uint16_t)pmille < minimum) { minimum = (uint16_t)pmille; }
    }
    return minimum;
}

/* --- console USB — un diagnostic au stand, jamais un chemin de decision ---- */
static void servir_console(uint64_t maintenant_us)
{
    while (Serial.available() > 0) {
        const int c = Serial.read();
        switch (c) {
            case 's': {   /* senseurs — les VALEURS, pas les verdicts */
                /* ⚠️ POURQUOI CETTE COMMANDE EXISTE. L'auto-test dit qu'un
                   composant REPOND ; il ne dit pas qu'il PRODUIT. La question
                   « est-ce que je recolte des donnees » ne se repond pas par
                   dix lignes « OK » — elle se repond par des grandeurs
                   physiques qu'on peut juger plausibles ou non. Un capteur qui
                   acquitte son adresse et rend 0 pascal est un capteur mort
                   avec un auto-test vert : c'est exactement le defaut que ce
                   projet combat, et il faut pouvoir le voir en une touche. */
                VersSuperviseur v;
                portENTER_CRITICAL(&s_mux_vers_e2);
                v = s_vers_e2;
                portEXIT_CRITICAL(&s_mux_vers_e2);
                airc::StatsTampon st;
                s_tampon.lire_stats(st);
                const Qmi8658Diag* d = qmi8658_diag(&s_imu);

                Serial.println("[capteurs] --- valeurs vivantes, pas des verdicts ---");
                /* ⚠️ LES AXES BRUTS, ET C'EST LA SEULE PREUVE QUI COMPTE.
                   `accel_long` seul ne prouve rien : a plat, l'axe
                   longitudinal DOIT valoir ~0, et un capteur mort donne le
                   meme zero. Au repos, la NORME des trois axes doit valoir la
                   gravite. En +/-16 g sur 16 bits signes, 1 g = 32768/16 =
                   2048 LSB : la norme attendue est donc ~2048. */
                const int32_t ax = (int32_t)s_imu_dernier_ax;
                const int32_t ay = (int32_t)s_imu_dernier_ay;
                const int32_t az = (int32_t)s_imu_dernier_az;
                const uint32_t norme = (uint32_t)sqrtf((float)(ax*ax + ay*ay + az*az));
                Serial.printf("[capteurs] inertiel : ax=%ld ay=%ld az=%ld LSB  "
                              "norme=%lu (gravite attendue ~2048)\n",
                              (long)ax, (long)ay, (long)az,
                              (unsigned long)norme);
                Serial.printf("[capteurs] inertiel : gx=%ld gy=%ld gz=%ld LSB  "
                              "(au repos : ~0, le bruit doit BOUGER)\n",
                              (long)s_imu_dernier_gx, (long)s_imu_dernier_gy,
                              (long)s_imu_dernier_gz);
                /* ⚠️ LE COMPTE BRUT DU REGISTRE, a cote du converti. Sans
                   lui, « 0 echantillon » ne dit pas si le FIFO est vide, sous
                   le seuil, ou juge incoherent — trois causes opposees. */
                Serial.printf("[capteurs] inertiel : FIFO brut=%u mots -> %u jeux, "
                              "seuil=%u, statut=0x%02X, %lu interrogations, "
                              "%lu incoherences\n",
                              (unsigned)d->dernier_dispo_mots,
                              (unsigned)(d->dernier_dispo_mots / 6u),
                              (unsigned)s_imu.cfg.fifo_seuil_ech,
                              (unsigned)d->dernier_statut_fifo,
                              (unsigned long)d->nb_appels_fifo,
                              (unsigned long)d->nb_lectures_incoherentes);
                Serial.printf("[capteurs] inertiel : %lu blocs lus, %lu "
                              "echantillons, dernier bloc=%u\n",
                              (unsigned long)s_imu_blocs_lus,
                              (unsigned long)s_imu_ech_lus,
                              (unsigned)s_imu_dernier_n);
                Serial.printf("[capteurs] inertiel : accel_long=%ld mg\n",
                              (long)v.accel_long_mg);
                Serial.printf("[capteurs] inertiel : odr=%u Hz  pleine echelle "
                              "accel=%u g gyro=%u dps  filtre=%s\n",
                              (unsigned)d->odr_accel_reel_hz,
                              (unsigned)d->pleine_echelle_accel_g,
                              (unsigned)d->pleine_echelle_gyro_dps,
                              d->lpf_accel_actif ? "actif" : "DESACTIVE");
                Serial.printf("[capteurs] air      : %ld Pa  %d,%02d degC  "
                              "%u,%u %%HR  (connu=%u)\n",
                              (long)v.pression_pa,
                              (int)(v.temperature_cdeg / 100),
                              (int)(v.temperature_cdeg % 100 < 0
                                    ? -(v.temperature_cdeg % 100)
                                    :  (v.temperature_cdeg % 100)),
                              (unsigned)(v.humidite_pmille / 10u),
                              (unsigned)(v.humidite_pmille % 10u),
                              (unsigned)v.env_connu);
                if (v.fix_connu) {
                    Serial.printf("[capteurs] gnss     : fix=%u sat=%u  "
                                  "lat=%ld lon=%ld udeg  v=%ld mm/s  muet=%u\n",
                                  (unsigned)v.type_fix, (unsigned)v.nb_satellites,
                                  (long)v.latitude_udeg, (long)v.longitude_udeg,
                                  (long)v.vitesse_sol_mms, (unsigned)v.gnss_muet);
                } else {
                    /* ⚠️ AUCUNE COORDONNEE N'EST IMPRIMEE SANS FIX. Un chiffre
                       affiche est un chiffre qu'on croit. Le type de fix et le
                       nombre de satellites, eux, restent : ce sont eux qui
                       disent POURQUOI il n'y a pas de position. */
                    Serial.printf("[capteurs] gnss     : fix=%u sat=%u  "
                                  "AUCUNE POSITION (le recepteur repond, "
                                  "muet=%u)\n",
                                  (unsigned)v.type_fix, (unsigned)v.nb_satellites,
                                  (unsigned)v.gnss_muet);
                }
                Serial.printf("[capteurs] energie  : %u mV  autonomie=%u%% "
                              "valide=%u\n",
                              (unsigned)v.tension_mv,
                              (unsigned)v.autonomie_pct,
                              (unsigned)v.autonomie_valide);
                Serial.printf("[capteurs] tampon   : %u%% rempli, %lu echantillon(s) "
                              "PERDU(S), %lu evenement(s) emis\n",
                              (unsigned)st.remplissage_pct,
                              (unsigned long)st.nb_echantillons_perdus,
                              (unsigned long)v.nb_evenements_emis);
                /* ================== U9 : LE JUGE DE PAIX ==================
                 * Voir la declaration de `s_acq_total`. On imprime le rapport
                 * en pour-mille, jamais un « OK » : c'est au lecteur de voir
                 * l'ecart, pas a moi de decider a sa place ou est le seuil. */
                {
                    const Qmi8658Diag* dg = qmi8658_diag(&s_imu);
                    const uint64_t maintenant = (uint64_t)esp_timer_get_time();
                    const uint64_t duree_us   = (s_acq_t0_us != 0u && maintenant > s_acq_t0_us)
                                                ? (maintenant - s_acq_t0_us) : 0u;
                    const uint32_t hz_reel    = (duree_us > 1000000u)
                        ? (uint32_t)(((uint64_t)s_acq_total * 1000000u) / duree_us) : 0u;
                    const uint32_t hz_attendu = (dg != NULL) ? dg->odr_accel_reel_hz : 0u;
                    Serial.printf("[capteurs] U9 CADENCE : %lu ech en %lu ms = %lu Hz "
                                  "effectifs / %lu Hz annonces = %lu pour mille\n",
                                  (unsigned long)s_acq_total,
                                  (unsigned long)(duree_us / 1000u),
                                  (unsigned long)hz_reel, (unsigned long)hz_attendu,
                                  (unsigned long)(hz_attendu ? (1000u * hz_reel) / hz_attendu : 0u));
                    if (dg != NULL) {
                        Serial.printf("[capteurs] LECTURE  : %lu lectures, %lu us "
                                  "cumulees = %lu us/lecture -> %lu pour mille "
                                  "du temps ou le FIFO est SOURD\n",
                                  (unsigned long)s_fifo_nb_lectures,
                                  (unsigned long)s_fifo_lecture_us,
                                  (unsigned long)(s_fifo_nb_lectures ?
                                      s_fifo_lecture_us / s_fifo_nb_lectures : 0u),
                                  (unsigned long)(duree_us ?
                                      (1000ull * s_fifo_lecture_us) / duree_us : 0u));
                    Serial.printf("[capteurs] FIFO     : dernier=%u mots (profondeur "
                                      "annoncee %u jeux = %u mots) statut=0x%02X "
                                      "debordements=%lu incoherences=%lu\n",
                                      (unsigned)dg->dernier_dispo_mots,
                                      (unsigned)QMI8658_FIFO_ECH_MAX,
                                      (unsigned)(QMI8658_FIFO_ECH_MAX * 6u),
                                      (unsigned)dg->dernier_statut_fifo,
                                      (unsigned long)dg->nb_debordements_fifo,
                                      (unsigned long)dg->nb_lectures_incoherentes);
                    }
                }
                /* ⚠️ LE MASQUE DES DEFAUTS ACTIFS, EN CLAIR. Il manquait, et
                   son absence a coute une demi-heure : l'ecran de bord ne
                   montre qu'UNE cause a la fois et la console n'en montrait
                   aucune. Un defaut qu'on ne peut pas lire est un defaut qu'on
                   ne peut pas corriger. */
                {
                    uint16_t masque = 0u;
                    static const uint16_t k_bits[DET_NB_DEFAUTS] = {
                        DET_DEF_SD_ABSENTE, DET_DEF_SD_SATUREE,
                        DET_DEF_SOUS_TENSION, DET_DEF_CAPTEUR_MUET,
                        DET_DEF_TAMPON_SATURE, DET_DEF_AUTONOMIE_BASSE,
                        DET_DEF_AUTONOMIE_INCONNUE, DET_DEF_CADENCE_DEGRADEE,
                        DET_DEF_CHARGE_CPU };
                    for (unsigned i = 0; i < DET_NB_DEFAUTS; ++i) {
                        if (s_detections.det_defaut[i].actif) { masque |= k_bits[i]; }
                    }
                    Serial.printf("[capteurs] DEFAUTS  : masque=0x%04X %s "
                                  "(cadence_pm=%u seuil=%u)\n",
                                  (unsigned)masque,
                                  masque ? airc_nom_cause_defaut((int32_t)masque) : "aucun",
                                  (unsigned)s_derniere_cadence_pm,
                                  (unsigned)s_detections.reglages.seuil_cadence_pm);
                }
                Serial.printf("[capteurs] qualite  : drapeaux=0x%04X  "
                              "dt aberrants=%lu  re-ancrages=%lu\n",
                              (unsigned)v.drapeaux_qualite,
                              (unsigned long)v.nb_dt_aberrants,
                              (unsigned long)s_nb_reancrages_horodatage);
                Serial.flush();
                break;
            }
            case 'o':     /* recopier l'ecran sur la console */
                s_oled_recopier = true;
                break;
            case 'e': {   /* etat */
                airc::StatsTampon st;
                s_tampon.lire_stats(st);
                Serial.printf("etat=%s tampon=%u%% perdus=%lu evt_perdus=%lu\n",
                              etats_nom(etats_courant(&s_etats)),
                              (unsigned)st.remplissage_pct,
                              (unsigned long)st.nb_echantillons_perdus,
                              (unsigned long)s_nb_evt_e2_perdus);
                break;
            }
            case 'a': {   /* armer */
                ConditionsArmement c2;
                composer_conditions(&c2);
                MotifRefusArmement motif = REFUS_AUCUN;
                if (etats_armer(&s_etats, maintenant_us, &c2, &motif)) {
                    Serial.println("arme");
                } else {
                    Serial.printf("armement refuse : %s\n", etats_nom_refus(motif));
                }
                break;
            }
            case 'd':
                (void)etats_desarmer(&s_etats, maintenant_us);
                break;
            case 'm':
                deposer_evenement_e2((uint8_t)AIRC_EVT_MARQUE, 0, 0, 0, 0,
                                     maintenant_us);
                break;
            default:
                break;
        }
    }
}

static void composer_conditions(ConditionsArmement* c)
{
    memset(c, 0, sizeof *c);

    VersSuperviseur v;
    portENTER_CRITICAL(&s_mux_vers_e2);
    v = s_vers_e2;
    portEXIT_CRITICAL(&s_mux_vers_e2);

    DetectionsReglages r;
    detections_reglages_defaut(&r);

    c->autotest_ok       = s_autotest.armement_autorise;
    c->terrain_charge    = s_terrain_precalcule.charge && (s_blocage_terrain == 0u);
    c->position_dans_terrain = v.fix_connu
                            && position_dans_terrain(v.latitude_udeg, v.longitude_udeg);
    c->config_crc_valide = s_rapport_cfg.crc_protege && s_rapport_cfg.crc_valide;
    c->parametres_vehicule_complets = (s_cfg.masse_g > 0)
                                   && (s_cfg.diametre_pneu_um > 0)
                                   && (s_cfg.rapport_final_x1000 > 0);
    c->sources_obligatoires_presentes =
        airc_registre_obligatoires_presentes(s_autotest.sources_presentes);
    c->fix_gnss_suffisant = v.fix_connu
                         && (v.nb_satellites >= r.satellites_min)
                         && (v.type_fix >= r.type_fix_min);
    /* ⚠️ L'etat PUBLIE, jamais `s_journal.etat()` : cette fonction tourne dans
       `airc_sup`, et `s_journal` n'appartient qu'a `airc_log` (defaut D1). */
    const airc::EtatJournal etat_j = journal_etat_publie();
    c->stockage_pret = s_tampon.pret()
                    && (etat_j != airc::EtatJournal::DEFAUT)
                    && (etat_j != airc::EtatJournal::INACTIF);
}

/* En-tete de run — CDC EF-205. Complet, fourni par l'appelant : le journal ne
 * connait ni les capteurs, ni la configuration, ni le terrain. */
static void composer_entete(AircEnteteRun* h)
{
    memset(h, 0, sizeof *h);

    VersSuperviseur v;
    portENTER_CRITICAL(&s_mux_vers_e2);
    v = s_vers_e2;
    portEXIT_CRITICAL(&s_mux_vers_e2);

    airc::HorodatageRtc rtc;
    const bool rtc_ok = rtc_lire(&rtc);

    h->version_format = AIRC_FORMAT_VERSION;
    /* ⚠️ Origine ABSOLUE de la base de temps `t0_us` : l'instant du DEMARRAGE
       de la carte, et non celui de l'ouverture du run. Voir l'en-tete du
       fichier. 0 = aucun ancrage UTC : on ne fabrique pas une date. */
    h->horodatage_utc_us = s_ancrage_utc ? s_utc_demarrage_us : 0ull;
    h->horodatage_rtc_s  = rtc_ok ? rtc_vers_epoque_s(rtc) : 0u;
    h->version_firmware  = (uint32_t)AIRC_VERSION_FIRMWARE;
    h->crc_config        = s_rapport_cfg.crc_calcule;
    h->crc_terrain       = s_rapport_terrain.crc_calcule;
    /* Relu de la configuration (config/vehicule-{A,B}.cfg, cle [identite].profil) :
     * le firmware n'a plus a supposer A, il PUBLIE ce qui a ete charge — CDC IF-04. */
    h->profil_vehicule   = (uint8_t)s_cfg.profil;
    h->mode_log          = (uint8_t)((s_cfg.mode_log == CONFIG_LOG_CONTINU) ? 1u : 0u);
    /* Mode radio REEL, lu dans l'instantane publie par la tache radio (defaut
       D15) : c'est elle qui l'ecrit, personne d'autre ne le lit a la source. */
    {
        DiagnosticRadio d;
        h->mode_radio = diagnostic_radio_publie(&d) ? (uint8_t)d.mode_courant : 0u;
    }

    /* ⚠️ CDC EF-104 : RELU, pas suppose — mais relu AU DEMARRAGE, pas ici.
       `reverifier_modele_dynamique()` pompe l'UART du GNSS et attend un ACK ;
       or `alimenter()` tourne sur le COEUR 1 et le pilote ne prend aucun
       verrou (gnss_ubx.h : « s'appellent depuis LA MEME tache »). Relire
       depuis cette tache-ci corromprait l'analyseur UBX. On publie donc le
       verdict obtenu a l'initialisation, quand rien d'autre ne parlait au
       recepteur. */
    h->modele_dyn_gnss_confirme = s_modele_dyn_confirme ? 1u : 0u;

    /* CADENCES REELLES — CDC EF-101c. Relues, jamais supposees. */
    const Qmi8658Diag* d = qmi8658_diag(&s_imu);
    h->cadence_accel_hz = (d != NULL) ? d->odr_accel_reel_hz : 0u;
    h->cadence_gyro_hz  = (d != NULL) ? d->odr_gyro_reel_hz : 0u;
    const Qmc6310Diag* dm = qmc6310_diag(&s_mag);
    h->cadence_magneto_hz = (dm != NULL) ? dm->cadence_reelle_hz : 0u;
    h->cadence_gnss_hz    = s_gnss.cadence_reelle_hz();
    /* ⚠️ CORRIGE : `db->cadence_max_hz` est la cadence de CONVERSION MAXIMALE
       du capteur (bme280.cpp), pas celle REELLEMENT tenue — la boucle
       d'acquisition interroge le BME280 a periode FIXE (AIRC_PERIODE_ENV_US),
       jamais plus vite. EF-101c exige la cadence REELLE : publier la borne
       du capteur ferait annoncer plus de trames ENV par seconde qu'il n'en
       sera jamais ecrit, et le PC chiffrerait a tort des trames comme
       perdues (pc/test_conventions.py). */
    const Bme280Diag* db = bme280_diag(&s_baro);
    h->cadence_baro_hz    = (db != NULL) ? (uint16_t)(1000000u / AIRC_PERIODE_ENV_US) : 0u;

    h->masse_g             = s_cfg.masse_g;
    h->diametre_pneu_um    = s_cfg.diametre_pneu_um;
    h->rapport_final_x1000 = s_cfg.rapport_final_x1000;

    h->pression_depart_pa      = v.env_connu ? v.pression_pa : 0;
    h->temperature_depart_cdeg = v.env_connu ? v.temperature_cdeg : 0;
    h->humidite_depart_pmille  = v.env_connu ? v.humidite_pmille : 0u;

    /* CDC EX-08 : le PC DECOUVRE les sources, il ne les suppose pas. */
    h->sources_presentes = s_autotest.sources_presentes;
}

/* Incertitude des grandeurs vehicule — CDC EF-613. Relue de la configuration,
 * jamais supposee : une cle [incertitudes] absente du .cfg a deja mis le
 * champ correspondant a 0 dans `s_cfg` (config_defauts_vehicule), donc
 * « mesuree » voyage jusqu'ici sans code special. */
static void composer_incert(AircIncert* v)
{
    memset(v, 0, sizeof *v);
    v->masse_g_pmille             = (uint16_t)s_cfg.incert_masse_g_pmille;
    v->diametre_pneu_um_pmille    = (uint16_t)s_cfg.incert_diametre_pneu_um_pmille;
    v->rapport_final_x1000_pmille = (uint16_t)s_cfg.incert_rapport_final_x1000_pmille;
}

/* ⚠️ LA CONSTRUCTION DU TEXTE VIT DANS `ecran_bord.cpp` — fonction pure,
 * testable sur PC (tests/test_ecran_bord.cpp), qui MARQUE toute troncature
 * au lieu de la laisser silencieuse (voir ecran_bord.h). Cette fonction-ci ne
 * fait plus que RASSEMBLER les valeurs vivantes et confier la mise en forme. */
static void afficher_stand(uint64_t maintenant_us)
{
    (void)maintenant_us;
    char l[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1];

    VersSuperviseur v;
    portENTER_CRITICAL(&s_mux_vers_e2);
    v = s_vers_e2;
    portEXIT_CRITICAL(&s_mux_vers_e2);

    const EstimationEnergie* e = etats_energie(&s_etats);
    airc::StatsTampon st;
    s_tampon.lire_stats(st);
    const airc::EtatJournal etat_j = journal_etat_publie();   /* defaut D1 */

    airc::EcranStandEntrees ent;
    memset(&ent, 0, sizeof ent);
    ent.nom_etat        = etats_nom(etats_courant(&s_etats));
    ent.vitesse_kmh      = (long)((v.vitesse_sol_mms * 36) / 10000);
    ent.type_fix         = (unsigned)v.type_fix;
    ent.nb_satellites    = (unsigned)v.nb_satellites;
    ent.energie_valide   = (e != NULL && e->valide);
    ent.tension_mv       = (e != NULL) ? (unsigned)e->tension_mv : 0u;
    ent.charge_pct       = (e != NULL) ? (unsigned)e->charge_restante_pct : 0u;
    /* ⚠️ La forme COURTE : l'ecran a 25 colonnes et « bat 2221mV ? » en prend
       douze. La phrase longue reste celle du journal et du rapport. */
    ent.motif_energie    = (e != NULL)
                          ? etats_code_motif_energie((MotifEnergie)e->motif) : "";
    ent.etat_sd          = (etat_j == airc::EtatJournal::RUN_OUVERT) ? "RUN"
                          : (etat_j == airc::EtatJournal::PRET) ? "prete"
                                                                : "DEFAUT";
    ent.tampon_pct       = (unsigned)st.remplissage_pct;
    ent.blocage_actif    = (s_blocage_cfg != 0u);
    if (ent.blocage_actif) {
        const uint32_t bit = config_premier_blocage(s_blocage_cfg);
        ent.code_blocage    = config_code_blocage(bit);
        ent.libelle_blocage = config_libelle_blocage(bit);
    } else {
        ent.refus_actif = (s_etats.dernier_refus != REFUS_AUCUN);
        ent.nom_refus    = etats_nom_refus(s_etats.dernier_refus);
    }

    /* --- ligne radio — defauts D2 et D15 ---------------------------------
     * ⚠️ CE QUI A CHANGE ICI, ET POURQUOI.
     * Cette ligne affichait « rf 500/1000 » — une occupation d'apparence saine
     * — a l'instant precis ou le gestionnaire refusait une trame d'etat sur
     * trois faute de budget. L'occupation MESUREE ne peut pas depasser le
     * plafond : elle vaut le plafond et se tait sur ce qui a ete refuse. Le
     * chiffre qui manquait est donc affiche a cote : `rj`, le nombre de trames
     * periodiques refusees depuis le demarrage. A zero, la cadence est tenue ;
     * non nul, elle ne l'est pas, et cela se voit sans PC.
     * L'occupation est lue dans l'instantane publie par la tache radio (D15),
     * jamais dans la fenetre glissante pendant qu'elle tourne. */
    ent.radio_evenements = (unsigned long)v.nb_evenements_emis;
    {
        DiagnosticRadio d;
        ent.radio_connue = diagnostic_radio_publie(&d);
        if (ent.radio_connue) {
            ent.radio_occupation_pct = (unsigned)(d.occupation_pmille / 10u);
            ent.radio_rejets = (unsigned long)
                (d.nb_refus_occupation_chaud + d.nb_refus_occupation_froid);
        }
    }

    airc::construire_ecran_stand(ent, l);
    /* ⚠️ RECOPIE DE L'ECRAN SUR LA CONSOLE — commande 'o'.
     * On ne repare pas un affichage qu'on ne voit pas. Cette recopie imprime
     * EXACTEMENT les six lignes envoyees a l'OLED, apres composition et apres
     * troncature : c'est donc le contenu reel du panneau, pas ce qu'on croit y
     * mettre. Une seule fois par demande, jamais en continu — a 4 Hz elle
     * noierait la console qu'elle sert. */
    if (s_oled_recopier) {
        s_oled_recopier = false;
        /* ⚠️ « composees », pas « envoyees » : depuis que la mise en page
           supprime les lignes vides et centre le bloc, ce que l'OLED affiche
           n'est plus exactement cette liste. Ecrire « envoyees » serait faux,
           et ce dump existe precisement pour ne pas avoir a deviner. */
        Serial.println("[ecran] --- six lignes composees (les vides ne sont "
                       "PAS dessinees) ---");
        for (uint8_t i = 0u; i < AUTOTEST_OLED_LIGNES; ++i) {
            Serial.printf("[ecran] %u |%s|\n", (unsigned)i, l[i]);
        }
        Serial.printf("[ecran] alimente=%u allume=%u etat=%s\n",
                      (unsigned)s_oled_presente, (unsigned)s_oled_allume,
                      etats_nom(etats_courant(&s_etats)));
        /* ⚠️ U1 ET U3 — DEUX DES SIX MESURES QUI MANQUENT AU DOSSIER DEPUIS LE
           DEBUT (`premier-allumage.md` etape 3). Elles etaient CALCULEES et ne
           partaient que dans les trames SYS : sans PC branche au vehicule,
           personne ne pouvait les lire. Elles sont maintenant a une touche de
           console.
           U1 — charge du coeur temps reel, CDC ENF-103 RE-DERIVE sur la
           cadence reelle (30 % x cadence/4 kHz) : voir appliquer_config_detections.
           U3 — marge de pile minimale, CDC ENF-105 : >= 30 %.
           Elles comptent d'autant plus depuis que la centrale est passee de
           « muette » a 7174,4 Hz : la charge de ce coeur a change d'ordre. */
        Serial.printf("[ecran] U1 charge_cpu=%u%% (ENF-103 re-derive <= %u) | "
                      "U3 marge_pile=%u%% (ENF-105 >= 30) | tas=%u o\n",
                      (unsigned)v.charge_cpu_pct,
                      (unsigned)s_detections.reglages.seuil_charge_cpu_pct,
                      (unsigned)(v.marge_pile_pmille / 10u),
                      (unsigned)ESP.getFreeHeap());
        /* ⚠️ LA CADENCE REELLE DE LA BOUCLE, qui decompose le « 80 % ».
           L'attente du verrou SPI n'est PAS mesuree ici, et c'est deliberé :
           le coeur 1 emploie `spi_essayer_coeur1()`, qui prend le verrou avec
           un delai de ZERO et renonce immediatement. Il n'attend jamais — donc
           les 80 % sont du travail, pas du blocage, et c'est la cadence qui dit
           combien de travail par tour. `vTaskDelay(1)` ne cadence pas a 1 kHz :
           il ajoute un tick APRES le travail, donc periode = travail + 1 ms. */
        /* ⚠️ LE DECOUPAGE accel/gyro/reste A ETE RETIRE APRES MESURE, et il
           faut dire pourquoi : `esp_timer_get_time()` coute ~920 ns, et quatre
           appels par echantillon ajoutaient 3,7 us sur 5,1 — le chronometre
           pesait plus que ce qu'il mesurait. Il a rendu son verdict une fois
           (accel ~1,8 us, gyro ~1,4 us, conversions ~2,0 us) ; le garder aurait
           fausse tout ce qui suit. */
        Serial.printf("[ecran] par-echantillon : %lu us cumulees sur %lu "
                      "echantillons = %lu ns/ech\n",
                      (unsigned long)s_acq_det_us,
                      (unsigned long)s_acq_det_ech,
                      (unsigned long)(s_acq_det_ech ?
                          (1000ull * (uint64_t)s_acq_det_us) / s_acq_det_ech : 0u));
        Serial.printf("[ecran] acq %lu tours/s (vise ~1000) -> %lu us de "
                      "travail par tour\n",
                      (unsigned long)s_acq_tours_par_s,
                      (unsigned long)(s_acq_tours_par_s ?
                          (10000u * (unsigned long)v.charge_cpu_pct)
                          / s_acq_tours_par_s : 0u));
        Serial.flush();
    }

    oled_ecran(l, AUTOTEST_OLED_LIGNES);
}

static void tache_supervision(void* arg)
{
    (void)arg;
    (void)esp_task_wdt_add(NULL);

    pinMode(AIRC_BR_BOUTON, INPUT_PULLUP);
    bool bouton_precedent = false;
    uint64_t t_appui_us = 0;

    uint64_t prochain_energie_us = 0;
    uint64_t prochain_sys_us     = 0;
    uint64_t prochain_oled_us    = 0;
    uint64_t prochaine_tentative_run_us = 0;
    bool     run_ouvert          = false;
    /* Defaut D1 : une fermeture de run DEPOSEE et acceptee, dont l'effet n'est
       pas encore publie. Tant qu'elle n'a pas ete acceptee, on la rejoue. */
    bool     fermeture_demandee  = false;

    for (;;) {
        (void)esp_task_wdt_reset();
        const uint64_t t = horloge_us();

        /* --- 1. energie — CDC EF-109, EF-256, ENF-308 -------------------- */
        if (t >= prochain_energie_us) {
            prochain_energie_us = t + AIRC_PERIODE_ENERGIE_US;
            Axp2101Mesure m;
            const bool ok = axp2101_lire(&s_pmu, &m, t);
            if (ok) { s_batterie_presente = m.batterie_presente; }
            etats_maj_energie(&s_etats, t, ok, ok ? m.tension_batterie_mv : 0u,
                              (ok && m.courant_disponible) ? m.courant_batterie_ma : 0);
            /* ⚠️ EF-251, precision du 1er septembre : pas de mise en veille par
               temporisation tant qu'une source externe alimente la carte. La
               veille est une economie d'energie ; sur USB au stand, elle ne
               fait qu'eteindre l'ecran pendant qu'on travaille dessus.
               `vbus_present` vient du registre d'etat de l'AXP2101 — un FAIT
               lu, pas une deduction. Si la mesure n'a pas abouti, on ne
               declare PAS d'alimentation externe : l'ignorance ne doit pas
               desactiver une politique d'economie. */
            etats_signaler_alimentation_externe(&s_etats, ok && m.vbus_present);
            if (ok) {
                /* ENF-308 : la vidange d'urgence est du ressort du journal, qui
                   seul sait s'il y a un run a sauver. ⚠️ On la DEMANDE, on ne
                   l'execute pas : elle peut bloquer plusieurs secondes, et ce
                   n'est pas cette tache-ci qui a le droit de le faire (D1). */
                MessageJournal d{};
                d.type          = DemandeJournal::TENSION;
                d.horodatage_us = t;
                d.tension_mv    = m.tension_batterie_mv;
                (void)demander_journal(d);
            }
        }

        /* --- 2. etat materiel vers les detections (coeur 1) --------------- */
        if (t >= prochain_sys_us) {
            prochain_sys_us = t + AIRC_PERIODE_SYS_US;

            const EstimationEnergie* e = etats_energie(&s_etats);
            airc::StatsTampon st;
            s_tampon.lire_stats(st);
            /* Instantane du journal — publie par `airc_log` (defaut D1). */
            JournalPublie jp;
            lire_journal_publie(&jp);
            const airc::StatsJournal& sj = jp.stats;

            VersSuperviseur v;
            portENTER_CRITICAL(&s_mux_vers_e2);
            v = s_vers_e2;
            portEXIT_CRITICAL(&s_mux_vers_e2);

            EtatMateriel m;
            memset(&m, 0, sizeof m);
            /* ⚠️ Defaut D1 : `jp`, jamais `s_journal`. Les deux appels directs
               qui etaient ici lisaient `etat_` et `defaut_` pendant que
               `airc_log` pouvait etre en train de les changer, et surtout ils
               contredisaient l'invariant mono tache de `journal.h`. */
            m.sd_presente     = ((airc::EtatJournal)jp.etat != airc::EtatJournal::INACTIF)
                             && ((airc::DefautJournal)jp.defaut
                                 != airc::DefautJournal::CARTE_ABSENTE);
            /* Remplissage CALCULE, jamais suppose : espace libre suivi par le
               journal contre la taille relevee une fois au montage. Une taille
               inconnue signifie que la carte n'a jamais ete montee — le journal
               le dit deja par son etat, on reste coherent avec lui plutot que
               de publier un « 0 % » qui se lirait « carte vide ». */
            if (s_sd_total_o > 0u && sj.octets_libres_estimes <= s_sd_total_o) {
                m.sd_remplissage_pct = (uint8_t)
                    (((s_sd_total_o - sj.octets_libres_estimes) * 100ull)
                     / s_sd_total_o);
            } else {
                m.sd_remplissage_pct = 0u;
                m.sd_presente = false;
            }
            m.tampon_remplissage_pct = st.remplissage_pct;
            /* Le tampon n'est cense s'ecouler que si un run est ouvert : c'est
               ce qui distingue « sature » de « anneau de pre-declenchement qui
               tourne normalement ». */
            m.run_ouvert = ((airc::EtatJournal)jp.etat
                            == airc::EtatJournal::RUN_OUVERT);
            m.charge_cpu_pct  = v.charge_cpu_pct;
            m.tension_mv      = (e != NULL) ? e->tension_mv : 0u;
            /* ================ SOUS-TENSION : CORRECTIF DU 2 SEPT. 2026 =====
             * ⚠️ L'ANCIEN CRITERE ETAIT `tension_mv > 0`, ET IL A PRODUIT
             * EXACTEMENT LE DEFAUT QUE CE PROJET COMBAT. Sans batterie, le
             * convertisseur de l'AXP2101 rend 255 mV — une valeur non nulle,
             * donc declaree VALIDE, donc comparee au seuil de 3300 mV, donc
             * SOUS-TENSION en permanence. Le voyant etait allume par une
             * mesure qui ne mesurait rien.
             *
             * Aucune cellule Li-ion ne peut lire 255 mV : en dessous de
             * ~2500 mV le PMU a deja coupe. Une lecture hors de [2500, 4500]
             * n'est donc pas une batterie faible, c'est une ABSENCE DE MESURE,
             * et les deux ne doivent pas porter le meme nom.
             *
             * ⚠️ ON NE SE CONTENTE PAS DE LA TAIRE. Si une batterie est
             * PRESENTE et lit hors bornes, c'est le capteur d'energie qui est
             * en cause : cela leve CAPTEUR_MUET (le composant repond, mais
             * n'importe quoi), jamais SOUS_TENSION. Le cas « pas de batterie »
             * est, lui, legitimement silencieux — c'est le regime normal sur
             * alimentation USB au stand. C'est la meme correction que pour
             * AUTONOMIE INCONNUE : une condition ecrite pour le regime « en
             * course » etait evaluee au stand. */
            const bool tension_plausible = (e != NULL) && (e->tension_mv >= 2500u)
                                                       && (e->tension_mv <= 4500u);
            m.tension_valide  = s_batterie_presente && tension_plausible;
            m.mesure_energie_absurde = s_batterie_presente && !tension_plausible;
            m.autonomie_valide = (e != NULL) && e->valide;
            /* Fait lu dans le registre d'etat de l'AXP2101, pas deduit : sans
               batterie, l'autonomie est SANS OBJET et non « inconnue ». */
            m.batterie_presente = s_batterie_presente;
            /* U9 — voir `s_acq_total`. Calculee ici et non stockee, pour que le
               defaut porte sur la mesure courante et non sur un souvenir. */
            {
                const uint64_t t_now = (uint64_t)esp_timer_get_time();
                const uint64_t duree = (s_acq_t0_us != 0u && t_now > s_acq_t0_us)
                                       ? (t_now - s_acq_t0_us) : 0u;
                const Qmi8658Diag* dg = qmi8658_diag(&s_imu);
                const uint32_t attendu = (dg != NULL) ? dg->odr_accel_reel_hz : 0u;
                /* Deux secondes au moins : plus tot, le rapport est domine par
                   le transitoire de demarrage et ne mesure que le bruit. */
                s_derniere_cadence_pm = m.cadence_effective_pm =
                    (duree > 2000000u && attendu > 0u)
                    ? (uint16_t)(((uint64_t)s_acq_total * 1000000u * 1000u)
                                 / (duree * (uint64_t)attendu))
                    : 0u;
            }
            m.autonomie_pct   = (e != NULL && e->valide) ? e->charge_restante_pct : 0u;
            m.sources_muettes = (uint16_t)(v.gnss_muet ? (1u << AIRC_SRC_GNSS) : 0u);

            /* Marge de pile — CDC ENF-105. MESUREE, jamais supposee, et prise
               sur LA PLUS SERREE DES QUATRE TACHES : un champ nomme
               « marge_pile_MIN » qui ne refleterait qu'une tache serait
               exactement une valeur fausse d'apparence juste.
               ⚠️ Sur ESP-IDF, `uxTaskGetStackHighWaterMark` rend des OCTETS,
               comme la profondeur passee a `xTaskCreatePinnedToCore` — et non
               des mots comme le FreeRTOS d'origine. */
            const uint16_t marge_pmille = marge_pile_min_pmille();

            /* Trame d'etat systeme pour le LOG — CDC EF-109, EF-256, ENF-105.
               Le pilote AXP2101 remplit tension et courant (et pose lui-meme
               AIRC_Q_SOURCE_ABSENTE quand le courant n'est pas mesurable) ; ce
               fichier complete ce que le pilote ne peut pas connaitre. */
            AircSys sys;
            memset(&sys, 0, sizeof sys);
            sys.t0_us                  = (uint32_t)t;
            sys.tension_batterie_mv    = (e != NULL) ? e->tension_mv : 0u;
            sys.courant_batterie_ma    = (e != NULL) ? e->courant_ma : 0;
            sys.etat                   = (uint8_t)etats_courant(&s_etats);
            sys.autonomie_pct          = (e != NULL && e->valide)
                                             ? e->charge_restante_pct : 0u;
            sys.remplissage_tampon_pct = st.remplissage_pct;
            sys.charge_cpu_pct         = v.charge_cpu_pct;
            sys.marge_pile_min_pct     = (uint16_t)(marge_pmille / 10u);
            sys.drapeaux_qualite       = (uint16_t)(v.drapeaux_qualite
                | ((e != NULL && e->valide) ? 0u : AIRC_Q_SOURCE_ABSENTE));

            /* Compteurs de renoncement, de perte et de refus — CDC ENF-306,
               defaut D9. CUMULS depuis le demarrage, jamais remis a zero : une
               trame DIAG perdue ne coute alors que sa resolution temporelle,
               et la derniere recue porte le total.
               ⚠️ Lecture sans verrou, et c'est delibere : ce sont des
               `volatile uint32_t` ecrits par un seul incrementeur chacun et
               lus ici seulement. Un mot de 32 bits aligne se lit d'un coup sur
               ESP32-S3 : on peut lire une valeur d'un tour de retard, jamais
               une valeur composite. Prendre un verrou couterait plus cher que
               ce que l'imprecision d'une seconde vaut. */
            AircDiag diag;
            memset(&diag, 0, sizeof diag);
            diag.t0_us                = (uint32_t)t;
            /* ⚠️ AGREGAT DU BUS SPI PARTAGE — refus + attentes anormales +
               depassements + troncatures. Le format de AircDiag n'est PAS
               elargi : EX-02 interdit de casser le corpus de non-regression
               (airc_trames.h, defaut D9). La VENTILATION sort par
               `spi_publier_arbitrage()`, juste apres. */
            diag.nb_renoncements_spi  = s_nb_renoncements_spi;
            diag.nb_renoncements_wire = s_nb_renoncements_wire;
            diag.nb_cmd_perdues       = s_nb_cmd_perdues;
            /* ⚠️ Defaut D15 : instantane PUBLIE par la tache radio, jamais la
               structure vivante du gestionnaire. Elle est mutee par `servir()`
               a priorite 10 pendant que cette tache-ci compose la trame — les
               huit compteurs auraient pu ne pas dater du meme instant, et cette
               trame-la part dans le journal, pas seulement sur l'ecran. */
            DiagnosticRadio dr;
            if (diagnostic_radio_publie(&dr)) {
                diag.nb_refus_occupation_chaud = dr.nb_refus_occupation_chaud;
                diag.nb_refus_occupation_froid = dr.nb_refus_occupation_froid;
                diag.nb_reports_evenement      = dr.nb_reports_evenement;
                diag.nb_creneaux_manques       = dr.nb_creneaux_manques;
                diag.attente_evenement_max_us  = dr.attente_evenement_max_us;

                /* ⚠️ Defaut D2 — LE DEFAUT CARACTERISTIQUE DE CE PROJET.
                   L'occupation mesuree ne peut pas depasser le plafond : le
                   gestionnaire refuse ce qui deborde, et l'ecran affiche alors
                   une valeur d'apparence saine pendant que la cadence exigee
                   n'est plus tenue. Le mode courant sait, lui, ce qu'il DEMANDE
                   au canal : s'il demande plus que ce qui lui est accorde, on
                   le DIT, une fois par mode, avec les deux chiffres. */
                if (dr.cadence_periodique_intenable
                    && s_budget_radio_dit_pour_mode != (uint8_t)dr.mode_courant) {
                    s_budget_radio_dit_pour_mode = (uint8_t)dr.mode_courant;
                    deposer_evenement_e2((uint8_t)AIRC_EVT_DEFAUT_SYS, 3 /* erreur */,
                                         (int32_t)DET_DEF_BUDGET_RADIO,
                                         (int32_t)dr.demande_periodique_pmille,
                                         (int32_t)dr.plafond_periodique_pmille, t);
                } else if (!dr.cadence_periodique_intenable) {
                    s_budget_radio_dit_pour_mode = 0xFFu;
                }
            }

            /* ⚠️ VENTILATION DU BUS SPI PARTAGE — ce que l'agregat ne dit pas.
               Publiee ici, au meme rythme que la trame DIAG. */
            spi_publier_arbitrage();

            /* ⚠️ MANDAT MEMOIRE du 6 aout — meme rythme, meme tache : le tas
               n'a pas de trame dediee (airc_trames.h n'est pas sous ce
               jeton), la console est le seul canal que ce lot detienne. */
            tas_publier_diagnostic();

            portENTER_CRITICAL(&s_mux_vers_e1);
            s_vers_e1.materiel      = m;
            s_vers_e1.materiel_neuf = true;
            s_vers_e1.sys           = sys;
            s_vers_e1.sys_neuf      = true;
            s_vers_e1.diag          = diag;
            s_vers_e1.diag_neuf     = true;
            portEXIT_CRITICAL(&s_mux_vers_e1);

            portENTER_CRITICAL(&s_mux_vers_e2);
            s_vers_e2.marge_pile_pmille = marge_pmille;
            s_vers_e2.etat_systeme      = (uint8_t)etats_courant(&s_etats);
            s_vers_e2.tension_mv        = (e != NULL) ? e->tension_mv : 0u;
            s_vers_e2.courant_ma        = (e != NULL) ? e->courant_ma : 0;
            s_vers_e2.autonomie_valide  = (e != NULL) && e->valide;
            s_vers_e2.autonomie_pct     = (e != NULL && e->valide)
                                              ? e->charge_restante_pct : 0u;
            portEXIT_CRITICAL(&s_mux_vers_e2);

            /* ⚠️ Defaut D1 : DEMANDE, jamais appel direct. Cet appel-ci ecrivait
               dans des champs que `airc_log` relit pour composer ses battements,
               depuis une tache que `airc_log` preempte a tout instant.
               Perdre une supervision ne coute qu'une seconde de fraicheur sur
               un champ d'affichage : on ne la rejoue pas, mais `demander_journal`
               la compte et l'annonce (ENF-306). */
            MessageJournal ds{};
            ds.type             = DemandeJournal::SUPERVISION;
            ds.horodatage_us    = t;
            ds.drapeaux_qualite = v.drapeaux_qualite;
            ds.etat_systeme     = (uint8_t)etats_courant(&s_etats);
            ds.charge_cpu_pct   = v.charge_cpu_pct;
            (void)demander_journal(ds);

            /* Distance vehicule <-> station pour la puissance adaptative
               (EF-307). ⚠️ La position de la station n'est pas connue en
               phase A : on ne notifie AUCUNE distance, et le gestionnaire
               repasse a la puissance maximale du mode EN L'ANNONCANT
               (`puissance_en_repli`). On ne devine pas une distance. */
        }

        /* --- 3. mouvement et bouton -> stimuli de la machine a etats ------ */
        bool mouvement = false;
        portENTER_CRITICAL(&s_mux_vers_e2);
        mouvement = s_vers_e2.mouvement;
        s_vers_e2.mouvement = false;
        portEXIT_CRITICAL(&s_mux_vers_e2);
        if (mouvement) {
            etats_signaler_activite(&s_etats, t, ACTIVITE_MOUVEMENT);
        }

        const bool bouton = (digitalRead(AIRC_BR_BOUTON) == LOW);
        if (bouton && !bouton_precedent) { t_appui_us = t; }
        if (!bouton && bouton_precedent) {
            const uint64_t duree_ms = (t - t_appui_us) / 1000ull;
            etats_signaler_activite(&s_etats, t, ACTIVITE_COMMANDE_LOCALE);
            if (duree_ms >= AIRC_BOUTON_APPUI_LONG_MS) {
                if (etats_courant(&s_etats) == ETAT_ARME
                    || etats_courant(&s_etats) == ETAT_RUN) {
                    (void)etats_desarmer(&s_etats, t);
                } else {
                    ConditionsArmement c;
                    composer_conditions(&c);
                    MotifRefusArmement motif = REFUS_AUCUN;
                    (void)etats_armer(&s_etats, t, &c, &motif);
                }
            }
        }
        bouton_precedent = bouton;

        /* --- 4. voie montante — CDC EF-308. Le gestionnaire N'EXECUTE PAS :
                  il remet, et c'est la machine a etats qui decide. --------- */
        if (s_file_cmd != NULL) {
            CommandeMontante cmd;
            while (xQueueReceive(s_file_cmd, &cmd, 0) == pdTRUE) {
                etats_signaler_activite(&s_etats, t, ACTIVITE_COMMANDE_SOL);
                switch (cmd.code) {
                    case RADIO_CMD_ARMER: {
                        ConditionsArmement c;
                        composer_conditions(&c);
                        MotifRefusArmement motif = REFUS_AUCUN;
                        (void)etats_armer(&s_etats, t, &c, &motif);
                        break;
                    }
                    case RADIO_CMD_DESARMER:
                        (void)etats_desarmer(&s_etats, t);
                        break;
                    case RADIO_CMD_MARQUE:
                        deposer_evenement_e2((uint8_t)AIRC_EVT_MARQUE, 0,
                                             (int32_t)cmd.qualite.rssi_cdbm,
                                             (int32_t)cmd.qualite.snr_cdb, 0, t);
                        break;
                    case RADIO_CMD_MODE_RADIO:
                        /* Defaut D14 : par la file, comme la politique. Un
                           ordre du pilote qui n'a pas pu etre depose est
                           compte ET dit — il ne s'evapore pas. */
                        if (cmd.argument < (uint8_t)RADIO_NB_MODES
                            && !demander_mode_radio(cmd.argument)) {
                            deposer_evenement_e2((uint8_t)AIRC_EVT_DEFAUT_SYS,
                                                 2 /* warning */,
                                                 (int32_t)DET_DEF_DEMANDE_MODE_PERDUE,
                                                 (int32_t)cmd.argument,
                                                 (int32_t)s_nb_modes_perdus, t);
                        }
                        break;
                    default:
                        break;   /* RESUME : phase B. Compte par le gestionnaire. */
                }
            }
        }

        /* --- 5. la machine a etats decide -------------------------------- */
        EtatsTransition transition;
        if (etats_maj(&s_etats, t, &transition)) {
            deposer_evenement_e2((uint8_t)AIRC_EVT_CHANGE_ETAT, 0,
                                 (int32_t)transition.depuis,
                                 (int32_t)transition.vers,
                                 (int32_t)transition.motif, t);
            portENTER_CRITICAL(&s_mux_vers_e1);
            s_vers_e1.etat = (uint8_t)transition.vers;
            portEXIT_CRITICAL(&s_mux_vers_e1);
        }

        /* --- 6. EF-255 : ANNONCER avant de dormir ------------------------ */
        EtatSysteme cible = ETAT_STAND;
        /* ⚠️ Defaut D15 : le compteur d'evenements emis est lu dans
           l'instantane publie, pas dans la structure vivante. C'est lui qui
           autorise l'endormissement (EF-255) : le lire pendant que la tache
           radio l'incremente pourrait conclure « l'annonce est partie » avant
           qu'elle ne le soit. */
        DiagnosticRadio d_annonce;
        const bool rf_connu = diagnostic_radio_publie(&d_annonce);
        if (etats_annonce_en_attente(&s_etats, &cible)) {
            if (!s_endormissement_depose) {
                s_endormissement_depose = true;
                s_evt_radio_au_depot = rf_connu ? d_annonce.nb_emises_evenement : 0u;
                deposer_evenement_e2((uint8_t)AIRC_EVT_ENDORMISSEMENT, 1 /* advisory */,
                                     (int32_t)cible, 0, 0, t);
            } else if (s_rf == NULL
                       || (rf_connu
                           && d_annonce.nb_emises_evenement > s_evt_radio_au_depot)) {
                /* L'annonce est PARTIE. Seulement maintenant le sommeil est
                   autorise (etats.h §« endormissement en deux temps »). */
                etats_annonce_emise(&s_etats, t);
                s_endormissement_depose = false;
            }
        } else {
            s_endormissement_depose = false;
        }

        /* --- 7. politique d'energie de l'etat courant -------------------- */
        appliquer_politique(etats_politique(etats_courant(&s_etats)));

        /* --- 8. cycle de vie du run — CDC EF-204, EF-205, EF-208 ----------
         *
         * ⚠️ Defaut D1. Cette tache N'APPELLE PLUS le journal : elle depose une
         * demande et lit l'etat que `airc_log` publie. Deux consequences qu'il
         * faut assumer explicitement :
         *
         *   - `run_ouvert` n'est plus une supposition locale mise a jour par un
         *     retour de fonction, c'est L'ETAT PUBLIE. Une ouverture ou une
         *     fermeture qui echoue ne peut donc plus laisser cette tache croire
         *     le contraire de ce que le journal a reellement fait.
         *   - une demande de fermeture peut etre REFUSEE (file pleine). Celle-la
         *     ne se perd pas : elle est rejouee au tour suivant tant qu'elle n'a
         *     pas ete acceptee. C'est exactement la fin de run que D1 faisait
         *     disparaitre.
         */
        const EtatSysteme etat = etats_courant(&s_etats);
        const airc::EtatJournal ej = journal_etat_publie();
        run_ouvert = (ej == airc::EtatJournal::RUN_OUVERT);
        const bool phase_run   = (etat == ETAT_ARME || etat == ETAT_RUN);
        const bool phase_garde = phase_run || (etat == ETAT_REFROIDISSEMENT);

        /* La demande de fermeture en vol s'eteint quand elle a produit son
           effet — que le journal ait reussi (PRET) ou echoue (DEFAUT). Dans les
           deux cas il n'est plus RUN_OUVERT, et insister ne servirait a rien :
           `fermer_run` refuse hors RUN_OUVERT, et le defaut est deja annonce. */
        if (fermeture_demandee && !run_ouvert) {
            fermeture_demandee = false;
        }

        if (!run_ouvert && phase_run
            && ej == airc::EtatJournal::PRET
            && t >= prochaine_tentative_run_us) {
            /* Une tentative par seconde au plus : un echec d'ouverture qui se
               rejouerait toutes les 20 ms martelerait la carte SD et noierait
               l'annonce du defaut sous ses propres repetitions. Cette meme
               borne empeche de deposer deux ouvertures pendant qu'une premiere
               attend dans la file — et si cela arrivait quand meme, `ouvrir_run`
               refuse hors etat PRET. */
            prochaine_tentative_run_us = t + 1000000ull;
            /* ⚠️ Le run s'OUVRE A L'ARMEMENT, pas au declenchement. C'est ce qui
               garantit que le fichier et le tampon partagent la meme origine de
               temps, et que les >= 10 s de pre-declenchement (EF-203) tombent
               dedans sans discontinuite d'horodatage. Le LANCEMENT, lui, est
               date par l'evenement AIRC_EVT_DEBUT_RUN des detections. */
            MessageJournal d{};
            d.type          = DemandeJournal::OUVRIR_RUN;
            d.horodatage_us = t;
            composer_entete(&d.entete);
            composer_incert(&d.incert);
            (void)rtc_lire(&d.rtc);
            (void)demander_journal(d);
        } else if (run_ouvert && !phase_garde && !fermeture_demandee) {
            MessageJournal d{};
            d.type          = DemandeJournal::FERMER_RUN;
            d.horodatage_us = t;
            d.fin_normale   = true;
            /* ⚠️ Rejouee tant qu'elle n'est pas ACCEPTEE : c'est ce retour qui
               distingue « la fin du run est entre les mains de `airc_log` » de
               « la fin du run vient d'etre jetee ». */
            fermeture_demandee = demander_journal(d);
        }

        /* --- 9. ecran et console ----------------------------------------- */
        if (t >= prochain_oled_us) {
            prochain_oled_us = t + AIRC_PERIODE_OLED_US;
            afficher_stand(t);
        }
        servir_console(t);

        vTaskDelay(pdMS_TO_TICKS(AIRC_PERIODE_SUP_MS));
    }
}

/* ===========================================================================
 *  20. DEMARRAGE
 * ========================================================================= */

static void afficher_ligne_console(const char* texte)
{
    Serial.println(texte);
}

static void bloquer_en_stand(const char* code, const char* libelle)
{
    /* « Bloquant » ne veut pas dire « fige » (autotest.h) : la carte reste
       vivante, affiche la cause, repond a la console et laisse corriger la
       configuration au stand. C'est la machine a etats qui refuse d'armer. */
    char l[AUTOTEST_OLED_LIGNES][AUTOTEST_OLED_COLONNES + 1];
    airc::construire_ecran_blocage(code, libelle, l);
    oled_ecran(l, 4u);

    Serial.printf("[boot] armement refuse : %s %s\n", code, libelle);
}

/* ---------------------------------------------------------------------------
 *  Rappel d'echec d'allocation — mandat "memoire observable", CDC ENF-306.
 *
 *  MEM-AUDIT (6 aout, lecture seule) a etabli que le firmware SURVIT deja a
 *  un OOM (heap_caps_malloc et malloc/free rendent NULL, testes, jamais un
 *  abort) mais qu'il ne le DIT jamais : `Print::printf` absorbe l'echec de
 *  son propre malloc(len+1) en silence, et
 *  `heap_caps_register_failed_alloc_callback` n'etait enregistre nulle part
 *  dans tout le depot. Un OOM restait donc un defaut PARFAITEMENT reel et
 *  PARFAITEMENT muet. Ce rappel est le SEUL moyen de le faire parler.
 *  Tampon fixe, aucun argument variable de taille imprevisible : ce chemin
 *  d'erreur ne doit pas pouvoir echouer a son tour a s'imprimer. */
static void tas_alloc_echouee(size_t taille, uint32_t capacites, const char* fonction)
{
    Serial.printf("[tas] ECHEC ALLOCATION : %u o caps=0x%lx dans %s\n",
                  (unsigned)taille, (unsigned long)capacites,
                  (fonction != NULL) ? fonction : "?");
}

/* ===========================================================================
 *  LOT K3 — CONFIGURER LES RAILS D'ALIMENTATION
 *
 *  Lire l'en-tete « RAILS D'ALIMENTATION » de capteurs/axp2101.h avant ce
 *  bloc : il porte le releve du 31 aout, le mecanisme au niveau du schema, et
 *  les trois garde-fous de la decision Q1 du 6 aout.
 *
 *  ⚠️ CE QUE CETTE FONCTION NE FAIT PAS, ET C'EST VOULU :
 *
 *    - elle ne touche AUCUN DCDC. DCDC1 alimente le coeur de l'ESP32-S3 ;
 *      l'API de rails ne sait meme pas le nommer. DCDC3 (interface M.2) et
 *      BLDO2 (connecteur d'extension) sont eteints et le RESTENT : le firmware
 *      d'usine les allume, nous n'en avons aucun usage, et mettre 3,3 V sur un
 *      connecteur externe sans savoir ce qui y est branche n'est pas un geste
 *      a faire « parce que le fabricant le fait » ;
 *    - elle ne touche pas ALDO2 (deja 3,3 V, allume). Le commentaire de
 *      Meshtastic dit de ce rail « cannot be turned off ... sensor
 *      communication ... PCF8563 » la ou LilyGO le recycle : deux sources
 *      officielles en desaccord sur un rail qui marche, c'est un rail qu'on
 *      laisse tranquille ;
 *    - elle ne touche pas ALDO3 (radio, 3,3 V, allume) : le SX1262 est le seul
 *      organe SPI qui fonctionne, et c'est precisement le seul dont le rail
 *      etait deja au bon niveau. On ne repare pas ce qui marche.
 *
 *  ⚠️ AUCUN VERROU DE BUS ICI, et c'est licite : `demarrer()` est monotache a
 *  cet instant, aucune tache n'est creee, et `s_verrou_wire` ne protege de
 *  toute facon que `Wire`, pas `Wire1`.
 *
 *  ⚠️ COUT : environ 600 ms au demarrage (deux recyclages a 250 ms). C'est
 *  paye une fois, avant les taches, et cela remplace trois organes muets.
 * ========================================================================= */

/* Ce que ce lot demande, rail par rail. La tension n'est pas un choix de ce
   fichier : c'est celle qu'ecrit le firmware d'usine LilyGO
   (`LoRaBoards.cpp`, bloc T_BEAM_S3_SUPREME), et pour la carte SD c'est aussi
   le minimum de la norme SD (2,7 V) que 1800 mV violait. */
struct ConsigneRail {
    Axp2101Rail rail;
    uint16_t    tension_mv;
    bool        recycler;
    const char *pourquoi;
};

static void rails_configurer(void)
{
    static const ConsigneRail k_consignes[] = {
        /* La carte SD d'abord : c'est elle qui bloque tout le reste, et son
           recyclage est celui que la norme SD decrit (§6.4.1.2). */
        { AXP2101_RAIL_BLDO1, 3300u, true,
          "microSD sous les 2,7 V de la norme SD" },
        /* Puis le rail capteurs : le QMC6310U demande 2,5 V au minimum et
           tournait a 1,8 V. Recyclage pour qu'il demarre par un vrai POR
           plutot que par une tension qui glisse sous lui. */
        { AXP2101_RAIL_ALDO1, 3300u, true,
          "QMC6310U sous son minimum de 2,5 V" },
        /* Le GNSS enfin : sa tension est deja bonne, seul l'interrupteur
           manquait. Pas de recyclage — il n'y a rien a remettre a zero sur un
           rail qui n'a jamais ete allume. */
        { AXP2101_RAIL_ALDO4, 3300u, false,
          "rail GNSS eteint" },
    };
    static const uint8_t k_nb = (uint8_t)(sizeof k_consignes / sizeof k_consignes[0]);

    Serial.println("[jalon] alimentation — rails (lot K3)");

    uint8_t nb_echecs = 0u;

    for (uint8_t i = 0u; i < k_nb; ++i) {
        const ConsigneRail *c = &k_consignes[i];
        Axp2101RailEtat avant, apres;

        const Axp2101RailEchec r =
            axp2101_rail_appliquer(&Wire1, (uint8_t)AUTOTEST_ADR_AXP2101,
                                   c->rail, c->tension_mv, c->recycler,
                                   &avant, &apres);

        /* ⚠️ JOURNALISER L'AVANT, LA CONSIGNE ET L'APRES — garde-fou n°2 de Q1.
           Un « rail configure » sans ces trois-la ne prouve rien : c'est une
           affirmation, pas un releve. Et `lu` a faux s'imprime « ? », jamais
           un zero qui se lirait comme « rail eteint ». */
        char av[24], ap[24];
        if (avant.lu) {
            snprintf(av, sizeof av, "%u mV %s", (unsigned)avant.tension_mv,
                     avant.allume ? "on" : "OFF");
        } else {
            snprintf(av, sizeof av, "? (non lu)");
        }
        if (apres.lu) {
            snprintf(ap, sizeof ap, "%u mV %s", (unsigned)apres.tension_mv,
                     apres.allume ? "on" : "OFF");
        } else {
            snprintf(ap, sizeof ap, "? (non lu)");
        }

        Serial.printf("[rail] %-5s %-26s avant=%-14s consigne=%u mV -> apres=%-14s %s\n",
                      axp2101_rail_nom(c->rail),
                      axp2101_rail_charge(c->rail),
                      av, (unsigned)c->tension_mv, ap,
                      axp2101_rail_texte_echec(r));

        if (r != AXP2101_RAIL_OK) {
            ++nb_echecs;
            /* Garde-fou n°3 : un rail dont la relecture ne confirme pas la
               consigne est un DEFAUT ANNONCE, pas un silence. */
            Serial.printf("[rail] ⚠️ %s NON CONFIRME (%s) — cause visee : %s\n",
                          axp2101_rail_nom(c->rail),
                          axp2101_rail_texte_echec(r), c->pourquoi);
        }
    }

    Serial.printf("[jalon] alimentation — %u/%u rails confirmes\n",
                  (unsigned)(k_nb - nb_echecs), (unsigned)k_nb);
    Serial.flush();
}

static void demarrer(void)
{
    /* --- 1. materiel ------------------------------------------------------ */
    Serial.begin(115200);

    /* ⚠️ ATTENDRE L'HOTE USB AVANT DE PARLER — sinon on parle dans le vide.
     *
     * L'USB-Serial/JTAG de l'ESP32-S3 JETTE ce qu'il emet tant qu'aucun hote
     * n'est connecte, et un reset materiel fait disparaitre puis reapparaitre
     * le peripherique cote hote. Consequence constatee le 5 aout : la carte
     * demarrait, l'auto-test s'affichait sur l'OLED, et la console restait
     * DESESPEREMENT MUETTE — impossible de diagnostiquer autrement qu'en
     * demandant a un humain de lire l'ecran.
     *
     * Un systeme qu'on ne peut pas observer est un systeme qu'on ne peut pas
     * deboguer. On accorde donc jusqu'a 3 s a l'hote pour se presenter. Si
     * personne ne vient, on continue sans attendre davantage : le vehicule
     * doit demarrer sur la piste sans PC branche.
     *
     * Le delai n'est PAS compte dans le temps de demarrage annonce : il est
     * borne, il precede l'auto-test, et il disparait des qu'un hote ecoute. */
    {
        const uint32_t debut_ms = millis();
        while (!Serial && (millis() - debut_ms) < 3000u) {
            delay(20);
        }
        if (Serial) {
            /* Laisse l'enumeration se stabiliser : sur certains hotes le
               peripherique repond avant que le terminal ne soit ouvert. */
            delay(200);
        }
        Serial.printf("\n[boot] AI_RC vehicule — hote USB %s apres %lu ms\n",
                      Serial ? "present" : "ABSENT",
                      (unsigned long)(millis() - debut_ms));
    }

    /* ⚠️ ENREGISTRE AVANT TOUT LE RESTE — mandat "memoire observable" du
       6 aout : la premiere allocation reelle du firmware (NVS, quelques
       octets, avant meme `setup()` du point de vue Arduino) est deja passee,
       mais toutes celles de CE fichier — auto-test, config, le tampon de
       4 Mio, la radio — sont encore devant nous. Un OOM au boot doit parler
       autant qu'un OOM en vol. */
    (void)heap_caps_register_failed_alloc_callback(tas_alloc_echouee);

    s_verrou_spi  = xSemaphoreCreateMutexStatic(&s_verrou_spi_memoire);
    s_verrou_wire = xSemaphoreCreateMutexStatic(&s_verrou_wire_memoire);
    s_file_evt_e2 = xQueueCreateStatic(AIRC_FILE_EVT_E2_PROFONDEUR,
                                       sizeof(DetectionEvenement),
                                       s_file_evt_e2_stockage,
                                       &s_file_evt_e2_memoire);
    s_file_cmd = xQueueCreateStatic(AIRC_FILE_CMD_PROFONDEUR,
                                    sizeof(CommandeMontante),
                                    s_file_cmd_stockage, &s_file_cmd_memoire);
    /* ⚠️ Defaut D14. Sans cette ligne, `demander_mode_radio` echoue a chaque
       appel : la file reste NULL, aucun changement de mode ne part — mais la
       perte est comptee et annoncee (ENF-306), et la politique redemande au
       tour suivant au lieu de se croire appliquee. */
    s_file_mode = xQueueCreateStatic(AIRC_FILE_MODE_PROFONDEUR,
                                     sizeof(uint8_t),
                                     s_file_mode_stockage, &s_file_mode_memoire);
    /* ⚠️ Defaut D1. SANS CETTE LIGNE, `demander_journal` echoue a chaque appel :
       la file reste NULL, tout depot est refuse, et la vidange d'urgence de
       ENF-308 comme la fermeture de run ne partent JAMAIS. Le comptage et
       l'annonce de ENF-306 rendent la panne visible, mais le run est perdu. */
    s_file_journal = xQueueCreateStatic(AIRC_FILE_JOURNAL_PROFONDEUR,
                                        sizeof(MessageJournal),
                                        s_file_journal_stockage,
                                        &s_file_journal_memoire);

    memset(&s_vers_e1, 0, sizeof s_vers_e1);
    memset(&s_vers_e2, 0, sizeof s_vers_e2);
    s_vers_e1.etat = (uint8_t)ETAT_BOOT;

    /* Deux bus I2C SEPARES (materiel-verifie.md §2) : une adresse cherchee sur
       le mauvais bus ne repond pas, et le diagnostic part alors dans la
       mauvaise direction. */
    Serial.println("[jalon] bus I2C");
    (void)Wire.begin(AIRC_BR_I2C_SDA, AIRC_BR_I2C_SCL, AIRC_I2C_HZ);
    (void)Wire1.begin(AIRC_BR_I2C1_SDA, AIRC_BR_I2C1_SCL, AIRC_I2C1_HZ);

    /* ⚠️ L'ALIMENTATION PASSE AVANT TOUT LE RESTE — lot K3.
     * Elle ne peut etre qu'ICI : apres Wire1 (le PMU est dessus) et avant le
     * bus SPI, le GNSS, l'ecran, le montage de la carte SD et les pilotes de
     * capteurs. Allumer un organe apres l'avoir interroge ne repare rien. */
    rails_configurer();

    /* ⚠️ LES DEUX SELECTIONS DU BUS PARTAGE SONT MISES AU REPOS AVANT
     * D'OUVRIR LE BUS, ET C'EST LA MOITIE DU CORRECTIF DU 5 AOUT.
     * Sur un bus partage, un CS laisse flottant est une entree qui peut lire
     * BAS : le peripherique concerne repond alors AUX TRANSACTIONS DE L'AUTRE
     * et les deux MISO se battent sur la meme piste. Les octets rendus sont
     * faux des deux cotes, et rien ne le signale — c'est exactement le mode de
     * defaillance silencieux que ce lot doit fermer.
     * Le CS de la carte SD (47) n'etait ICI PILOTE PAR PERSONNE, parce que le
     * code croyait la carte en SDIO. Il l'est maintenant. */
    pinMode(AIRC_BR_IMU_CS, OUTPUT);
    digitalWrite(AIRC_BR_IMU_CS, HIGH);   /* QMI8658 desselectionne */
    pinMode(AIRC_BR_SD_CS, OUTPUT);
    digitalWrite(AIRC_BR_SD_CS, HIGH);    /* microSD desselectionnee */
    /* IMU_INT (33) en entree : elle n'est pas utilisee, mais la declarer
     * empeche qu'elle soit reprise par erreur — c'est en la prenant pour une
     * broche de donnees SD qu'on avait cree le defaut. */
    pinMode(AIRC_BR_IMU_INT, INPUT);

    Serial.println("[jalon] bus SPI");
    s_spi_partage.begin(AIRC_BR_SPI2_SCK, AIRC_BR_SPI2_MISO,
                        AIRC_BR_SPI2_MOSI, -1);
    s_spi_radio.begin(AIRC_BR_RF_SCK, AIRC_BR_RF_MISO, AIRC_BR_RF_MOSI, -1);

    /* ⚠️ LOT A02 — LA PASSE « PRE-SD », ET ELLE NE PEUT ETRE QU'ICI.
     * Le bus partage vient d'etre ouvert et la carte SD n'a JAMAIS ete
     * selectionnee : ni le montage (plus bas dans setup), ni la lecture de
     * configuration ne l'ont encore touchee. C'est le seul instant du
     * demarrage ou l'on peut interroger la centrale sur une ligne MISO dont on
     * SAIT que la carte SD n'y a rien laisse.
     *
     * Toute la table du 6 aout, elle, a ete produite APRES le montage de la
     * carte. Si ces deux lignes different de la passe « vierge » imprimee plus
     * loin, la carte SD tient la ligne et la centrale n'a jamais ete en cause.
     * Si elles sont identiques, la carte SD est hors de cause et la piste se
     * ferme. Aucun verrou : setup() est monotache a cet instant, et le verrou
     * SPI n'existe pas encore. */
    /* ⚠️ TEST DE POLLUTION DU BUS — 6 aout, apres que la carte SD ait cesse
     * de monter alors que le MEDIA EST PROUVE INTACT (secteur 0 relu sur PC :
     * MBR de protection type 0xEE, depart 1, 61 067 263 secteurs, signature
     * 55 AA — exactement ce que la carte lisait le jour ou elle montait).
     *
     * Le composant du CS 34 TIENT la ligne MISO : CS haut donne 0xFF, CS bas
     * donne 0x3E. S'il ne la relache pas une fois deselectionne, il corrompt
     * toute transaction de la carte SD, qui partage MISO 37.
     *
     * A vrai : la centrale n'est JAMAIS sollicitee avant le montage, et son CS
     * est maintenu haut. Si la carte monte alors, le coupable est designe. */
    /* ⚠️ REMIS A `false` LE 1er SEPTEMBRE 2026, ET C'EST LE POINT DU LOT.
     * Cet interrupteur d'experience datait du 6 aout : il maintenait CS 34
     * haut pour disculper la centrale du refus de montage de la carte SD.
     * L'experience a rendu son verdict — le coupable etait l'alimentation
     * (lot K3) — et l'interrupteur est reste arme, ce qui SUPPRIMAIT la passe
     * de diagnostic pre-SD a chaque demarrage.
     *
     * ⚠️ Et il faut la rejouer, parce que TOUTE LA TABLE DU 6 AOUT EST A
     * JETER : avant K3, BLDO1 valait 1,8 V, et SPI_MISO — qui n'a aucun
     * tirage propre — reposait a travers R9 (10 kOhm vers B_LDO1) autour de
     * 1,2 V. Or l'ESP32-S3 demande VIL <= 0,825 V et VIH >= 2,475 V
     * (fiche, Table 5-4) : 1,2 V est DANS LA BANDE INTERDITE. Une ligne haute
     * impedance parquee au seuil recopie sa voisine — c'est exactement ce que
     * la table avait mesure (octet recu = MOSI decale d'un bit). A 3,3 V le
     * repos monte a ~2,7 V, franc.
     *
     * Les douze lectures du 6 aout n'ont donc rien ferme : elles ont ete
     * faites sur une ligne hors specification. On les refait. */
    static const bool AIRC_TEST_BUS_SANS_IMU = false;

    if (AIRC_TEST_BUS_SANS_IMU) {
        pinMode(AIRC_BR_IMU_CS, OUTPUT);
        digitalWrite(AIRC_BR_IMU_CS, HIGH);
        Serial.println("[diag bus] TEST : centrale NON sollicitee avant la SD, "
                       "CS 34 maintenu HAUT");
    } else {
        Serial.println("[diag imu] ---- A02 passe PRE-SD (carte SD jamais selectionnee)");
        imu_diag_passe("pre-sd");
    }

    Serial.println("[jalon] UART GNSS");

    /* ⚠️ VALIDER LE MODULE AVANT D'OUVRIR SON PORT — meme ordre que le
     * firmware d'usine (`LoRaBoards.cpp:756-759`, sous `#ifdef HAS_GPS`, juste
     * avant `SerialGPS.begin`). Ouvrir le port d'un module non valide, c'est
     * sonder sept debits sur une ligne morte : c'est exactement ce que le
     * demarrage faisait, et il concluait « GNSS muet sur tous les debits ». */
    pinMode(AIRC_BR_GNSS_EN, OUTPUT);
    digitalWrite(AIRC_BR_GNSS_EN, HIGH);
    Serial.printf("[gnss] GPS_EN (%d) = HAUT\n", AIRC_BR_GNSS_EN);

    Serial1.begin(AIRC_GNSS_BAUDS_DEPART, SERIAL_8N1,
                  AIRC_BR_GNSS_RX, AIRC_BR_GNSS_TX);

    /* Ecran : son absence n'arrete pas le vehicule, mais elle est dite. */
    if (prendre(s_verrou_wire, portMAX_DELAY)) {
        /* ⚠️ AUCUN PERIPHERIQUE NE DOIT POUVOIR BLOQUER LE DEMARRAGE.
         *
         * Constate le 5 aout : le demarrage s'arretait NET dans
         * U8G2::begin(). Celui-ci rappelle Wire.begin() avec ses propres
         * broches, par-dessus le bus deja ouvert ici, puis emet sa sequence
         * d'initialisation. Si le bus est tenu bas — un esclave laisse au
         * milieu d'une transaction par le reset precedent, cas courant —
         * l'appel ne rend jamais la main. La carte reste muette, l'ecran
         * noir, et rien ne dit pourquoi.
         *
         * Un ecran est un CONFORT. Le vehicule doit demarrer sans lui, et le
         * DIRE. On sonde donc l'adresse avec une transaction bornee avant de
         * confier quoi que ce soit a la bibliotheque. */
        Wire.setTimeOut(50);            /* ms — borne toute transaction */
        Wire.beginTransmission((uint8_t)0x3Cu);
        const uint8_t reponse_oled = Wire.endTransmission();
        Serial.printf("[jalon] OLED — sonde 0x3C : %s (code %u)\n",
                      (reponse_oled == 0u) ? "ACQUITTE" : "MUET",
                      (unsigned)reponse_oled);
        Serial.flush();

        if (reponse_oled == 0u) {
            /* ⚠️ PAS begin() — initDisplay() DIRECTEMENT.
             * U8g2::begin() declenche U8X8_MSG_BYTE_INIT, qui rappelle
             * Wire.begin() avec ses propres broches par-dessus le bus deja
             * ouvert ici. C'est ce reappel qui ne rend jamais la main : la
             * sonde ci-dessus prouve que le composant ACQUITTE et que le bus
             * est sain, donc le blocage est dans la reinitialisation, pas
             * dans le dialogue.
             * initDisplay() + setPowerSave(0) font le meme travail utile
             * sans retoucher au bus. */
            /* ⚠️ On REND le bus a U8g2 avant qu'il ne le prenne.
             * Sa premiere transaction declenche U8X8_MSG_BYTE_INIT, qui
             * appelle Wire.begin(). Sur Arduino-ESP32, un second begin() sur
             * un bus deja ouvert fait un end() interne — et c'est CE end()
             * qui ne rend jamais la main. En fermant nous-memes d'abord, son
             * begin() part d'un bus propre.
             * Les autres peripheriques I2C sont initialises APRES ce bloc et
             * retrouveront le bus ouvert par U8g2, avec les memes broches. */
            Wire.end();
            s_oled.setBusClock(AIRC_I2C_HZ);
            s_oled.initDisplay();
            s_oled.clearDisplay();
            s_oled.setPowerSave(0);
            s_oled_presente = true;
        } else {
            /* ENF-306 : le mode degrade est ANNONCE, jamais subi. */
            s_oled_presente = false;
            Serial.println("[boot] OLED absent — demarrage poursuivi sans "
                           "affichage local ; la console et la radio restent "
                           "les seuls retours");
        }
        Serial.printf("[jalon] OLED — %s\n", s_oled_presente ? "ok" : "absent");
        Serial.flush();
        if (s_oled_presente) {
            s_oled.clearBuffer();
            s_oled.setFont(u8g2_font_5x7_tf);
            s_oled.drawStr(0, 7, "AI_RC boot");
            s_oled.sendBuffer();

            /* ⚠️ MANDAT ECRAN du 6 aout : « u8g2 sait donner la largeur
             * d'une chaine, ne l'estime pas. » AUTOTEST_OLED_COLONNES
             * (autotest.h) suppose un glyphe de 5 px, releve dans le SOURCE
             * de la police livree — pas une estimation. Cette ligne CONFIRME
             * la mesure PAR L'API elle-meme, sur la police reellement
             * chargee sur CE silicium, et l'imprime pour que la capture
             * porte le nombre plutot qu'un commentaire. Si un jour la
             * bibliotheque ou la police change, cette ligne le dira avant
             * qu'un texte ne deborde en silence. */
            {
                char sonde[AUTOTEST_OLED_COLONNES + 1u];
                memset(sonde, 'M', AUTOTEST_OLED_COLONNES);
                sonde[AUTOTEST_OLED_COLONNES] = '\0';
                const uint16_t largeur_mesuree_px = s_oled.getStrWidth(sonde);
                const int8_t   largeur_par_car_px = s_oled.getMaxCharWidth();
                Serial.printf(
                    "[boot] OLED police 5x7 : %u px pour %u car. mesures "
                    "(u8g2 declare %d px/car) sur %d px d'ecran\n",
                    (unsigned)largeur_mesuree_px,
                    (unsigned)AUTOTEST_OLED_COLONNES,
                    (int)largeur_par_car_px, (int)AIRC_OLED_LARGEUR_PX);
                if (largeur_mesuree_px > AIRC_OLED_LARGEUR_PX) {
                    /* ENF-306 : le defaut est ANNONCE, pas subi en silence
                       par un texte qui deborderait de l'ecran physique. */
                    Serial.println(
                        "[boot] OLED ATTENTION : une ligne pleine deborde de "
                        "l'ecran — AUTOTEST_OLED_COLONNES est TROP GRAND "
                        "pour la police reellement chargee");
                }
            }
        }
        rendre(s_verrou_wire);
    }
    s_oled_allume = s_oled_presente;

    /* --- 2. configuration — CDC IF-04, IF-04b, ENF-307 -------------------- */
    config_defauts_vehicule(&s_cfg);
    config_defauts_terrain(&s_terrain);
    memset(&s_rapport_cfg, 0, sizeof s_rapport_cfg);
    memset(&s_rapport_terrain, 0, sizeof s_rapport_terrain);

    if (sd_monter()) {
        /* ⚠️ Ouverture et fermeture sous verrou ; la LECTURE, elle, prend et
           rend le bus morceau par morceau (sd_lire_flux). */
        SourceFichierSd src;
        journal_prendre_bus();
        src.fichier = s_carte_sd.open(AIRC_CHEMIN_CFG_VEHICULE, O_RDONLY);
        journal_rendre_bus();
        s_blocage_cfg = config_lire_vehicule(sd_lire_flux, &src, &s_cfg,
                                             &s_rapport_cfg);
        if (src.fichier) {
            journal_prendre_bus();
            src.fichier.close();
            journal_rendre_bus();
        }

        journal_prendre_bus();
        src.fichier = s_carte_sd.open(AIRC_CHEMIN_CFG_TERRAIN, O_RDONLY);
        journal_rendre_bus();
        s_blocage_terrain = config_lire_terrain(sd_lire_flux, &src, &s_terrain,
                                                &s_rapport_terrain);
        if (src.fichier) {
            journal_prendre_bus();
            src.fichier.close();
            journal_rendre_bus();
        }
    } else {
        /* Carte absente : la configuration est celle par defaut, ET ON LE DIT.
           Aucun melange silencieux entre valeurs lues et valeurs supposees. */
        s_blocage_cfg     = config_verdict_vehicule(&s_cfg, NULL)
                          | CONFIG_BLOC_FICHIER_ABSENT;
        s_blocage_terrain = config_verdict_terrain(&s_terrain, NULL)
                          | CONFIG_BLOC_FICHIER_ABSENT;
    }
    preparer_terrain();

    Serial.println("[jalon] config lue");
    Serial.flush();
    Serial.printf("[boot] config : blocage=0x%08lX terrain=0x%08lX\n",
                  (unsigned long)s_blocage_cfg, (unsigned long)s_blocage_terrain);

    /* --- 3. radio : construite avant l'auto-test, qui l'interroge --------- */
    s_rf_brochage = radio_brochage_defaut_vehicule();
    s_rf_brochage.sck  = (int8_t)AIRC_BR_RF_SCK;
    s_rf_brochage.miso = (int8_t)AIRC_BR_RF_MISO;
    s_rf_brochage.mosi = (int8_t)AIRC_BR_RF_MOSI;

    s_rf_materiel = radio_materiel_defaut();
    s_rf_materiel.spi           = &s_spi_radio;
    s_rf_materiel.demarrer_bus  = false;   /* le bus est deja ouvert ci-dessus */
    /* ⚠️ AUCUN VERROU — voir §5, consequence n°1. Le bus de la radio
       (GPIO 11/12/13, [S2] RADIO_SCLK/MISO/MOSI) est DEDIE : aucun autre
       peripherique de la carte n'y figure. Le verrou pose ici jusqu'au
       5 aout 2026 mettait la radio en competition avec l'acquisition sur un
       bus qu'elles ne partagent pas — il retardait le coeur 1 pour rien.
       Le bus REELLEMENT partage est le n°2 (35/36/37 : QMI8658 + microSD), et
       la radio n'y touche pas. NULL est explicitement accepte (radio.cpp). */
    s_rf_materiel.prendre_bus = NULL;
    s_rf_materiel.rendre_bus  = NULL;

    /* ⚠️ LE REPLI EN DUR EST LE CHEMIN LE PLUS DANGEREUX, PAS LE PLUS ANODIN.
       Il ne sert que si `bande_khz` vaut 0 — c'est-a-dire quand la carte SD
       n'a pas ete lue, donc exactement quand personne n'est en mesure de
       corriger la valeur. Il portait 915 MHz, hors de la bande ISM du lieu
       d'usage (Coree du Sud : 920,0-923,0 MHz). Un troisieme 915 se cachait
       ainsi derriere les deux qui sautaient aux yeux : la valeur de secours
       etait illegale, et c'est elle qui aurait servi le jour d'une panne de
       carte. Corrige le 1er septembre 2026 ; justification complete dans
       `config/vehicule-A.cfg`. */
    const uint32_t frequence_hz = (s_cfg.bande_khz > 0)
        ? (uint32_t)s_cfg.bande_khz * 1000u : 922000000u;
    s_rf_profils = radio_profils_lora_defaut(frequence_hz);
    s_rf_config  = radio_config_defaut(frequence_hz);
    s_rf_config.puissance_adaptative = (s_cfg.puissance_adaptative != 0);
    s_rf_config.mode_initial =
        (s_cfg.mode_radio == CONFIG_RADIO_MAX)    ? RADIO_MODE_MAX :
        (s_cfg.mode_radio == CONFIG_RADIO_BALISE) ? RADIO_MODE_BALISE :
                                                    RADIO_MODE_CLASSIQUE;

    s_rf_phy = new (s_rf_phy_memoire) RadioLoRaSX1262(s_rf_brochage, s_rf_materiel,
                                                      s_rf_profils);
    s_rf     = new (s_rf_gest_memoire) GestionnaireRadio(*s_rf_phy, s_rf_config);

    /* --- 4. AUTO-TEST — BLOQUANT (CDC EF-015) ---------------------------- */
    memset(&s_plateforme, 0, sizeof s_plateforme);
    s_plateforme.contexte           = NULL;
    s_plateforme.i2c_present        = at_i2c_present;
    s_plateforme.qmi8658_identifiant = at_qmi8658_identifiant;
    s_plateforme.qmi8658_revision   = at_qmi8658_revision;
    s_plateforme.psram_octets       = at_psram_octets;
    s_plateforme.sd_monter          = at_sd_monter;
    s_plateforme.sd_test_ecriture   = at_sd_test_ecriture;
    s_plateforme.sd_libre_kio       = at_sd_libre_kio;
    s_plateforme.radio_repond       = at_radio_repond;
    s_plateforme.gnss_repond        = at_gnss_repond;
    s_plateforme.oled_ligne         = s_oled_presente ? oled_ligne_impl : NULL;
    s_plateforme.oled_effacer       = s_oled_presente ? oled_effacer_impl : NULL;
    s_plateforme.horloge_us         = at_horloge_us;

    /* ⚠️ LOT V3, REGLE 2 : LA TABLE AVANT LE VERDICT.
       Elle s'imprime JUSTE AVANT l'auto-test, et pas ailleurs, pour deux
       raisons : le composant est alors dans exactement l'etat ou l'auto-test
       le trouvera (aucun pilote ne l'a encore configure), et la table et le
       verdict A02 se lisent l'un sous l'autre dans la capture. */
    imu_diagnostic_identite();

    Serial.println("[jalon] autotest — debut");
    Serial.flush();
    const bool armement_autorise = autotest_executer(&s_plateforme, &s_autotest);
    Serial.println("[jalon] autotest — fini");
    autotest_afficher(&s_plateforme, &s_autotest);

    for (uint8_t i = 0; i < AUTOTEST_NB_VERIFICATIONS; ++i) {
        /* ⚠️ 128 ET NON 80. La ligne A01 en echec fait 81 caracteres depuis
           que le critere PSRAM publie son plancher ET son nominal, et
           `autotest_ligne_journal` tronque au lieu de deborder : a 80, le
           suffixe « BLOQUANT » disparaissait de la console — c'est-a-dire que
           la ligne qui explique le refus d'armer cessait de le dire. */
        char ligne[128];
        if (autotest_ligne_journal(&s_autotest, i, ligne, sizeof ligne) > 0u) {
            afficher_ligne_console(ligne);
        }
    }
    s_gnss_present = (s_autotest.lignes[AUTOTEST_V_GNSS].etat == AUTOTEST_E_OK);

    /* --- 5. pilotes ------------------------------------------------------ */
    Qmi8658Config cfg_imu;
    qmi8658_config_defaut(&cfg_imu);
    cfg_imu.spi              = &s_spi_partage;
    cfg_imu.broche_cs        = AIRC_BR_IMU_CS;
    cfg_imu.frequence_spi_hz = AIRC_IMU_SPI_HZ;
    if (s_cfg.cadence_accel_hz > 0) {
        cfg_imu.odr_accel_hz = (uint16_t)s_cfg.cadence_accel_hz;
    }
    if (s_cfg.cadence_gyro_hz > 0) {
        cfg_imu.odr_gyro_hz = (uint16_t)s_cfg.cadence_gyro_hz;
    }
    /* ⚠️ SOUS VERROU, meme si setup() est monotache a cet instant. La sequence
     * d'init du QMI8658 est la plus longue transaction que ce capteur subisse ;
     * si un jour quelque chose d'autre touche le bus plus tot, l'oubli serait
     * silencieux. On ne laisse AUCUN acces au bus partage hors verrou : c'est
     * la seule regle qui se verifie par simple relecture. */
    (void)prendre(s_verrou_spi, portMAX_DELAY);
    const bool imu_ok = qmi8658_init(&s_imu, &cfg_imu);
    rendre(s_verrou_spi);
    /* ⚠️ LA LIGNE DE VERDICT EST INCHANGEE — « [boot] QMI8658 : ok » reste
       exactement cette chaine, parce que c'est elle que la recette cherche dans
       la capture. Les octets vont sur une SECONDE ligne, et ils y vont dans
       TOUS LES CAS, succes compris : un verdict sans la grandeur qui l'a produit
       n'est pas verifiable, et c'est vrai aussi quand il est vert. */
    Serial.printf("[boot] QMI8658 : %s\n", qmi8658_texte_echec(s_imu.echec));
    {
        const Qmi8658Diag* di = qmi8658_diag(&s_imu);
        Serial.printf("[boot] QMI8658 : r00=0x%02X r01=0x%02X attendu r00=0x%02X"
                      " (fiche QST : WHO_AM_I=0x05, REV=0x7C(A) 0x79(C))\n",
                      (unsigned)di->who_am_i, (unsigned)di->revision,
                      (unsigned)cfg_imu.identite_attendue);
        /* ⚠️ LES GRANDEURS QUI MANQUAIENT POUR DIAGNOSTIQUER, imprimees dans
           TOUS LES CAS, succes compris : un verdict sans la grandeur qui l'a
           produit n'est pas verifiable, et c'est vrai aussi quand il est vert.
           `reset_essais` dit si les 15 ms d'attente aveugle etaient tenables ;
           `apres_reset` dit si le reset a casse le lien ; `ecrit/relu` separe
           « ecriture ignoree » de « personne ne repond ». */
        /* ⚠️ LES DEUX CHIFFRES DE L'AUTO-TEST FIFO. Ils etaient MESURES et
           rangés dans le diagnostic depuis toujours, et IMPRIMES NULLE PART :
           « compteur FIFO incoherent » ne disait ni combien on attendait, ni
           combien on a lu. Un verdict sans ses grandeurs n'est pas
           verifiable. Le rapport des deux dit tout de suite ou chercher :
           lus = 0 -> le FIFO ne se remplit pas ; lus ~= 2x attendus ->
           l'accelerometre et le gyro comptent double ; lus errants ->
           l'auto-increment d'adresse (CTRL1 bit 6) n'a pas pris et les deux
           octets du compteur sont le meme. */
        /* ⚠️ LES CADENCES REELLES — le chiffre qui fonde toute la chaine, et il
           n'etait imprime nulle part. Le firmware a annonce « 4000 » pendant un
           mois pour un capteur qui n'a jamais eu cette cadence : la fiche QST
           (Table 23) ne propose, en 6DOF, que 7174,4 / 3587,2 / 1793,6 / 896,8…
           Le milli-hertz est publie a cote du hertz pour que l'arrondi soit
           visible au lieu d'etre subi. */
        Serial.printf("[boot] QMI8658 : accel=%lu mHz (%u Hz) gyro=%lu mHz (%u Hz)\n",
                      (unsigned long)di->odr_accel_reel_mhz,
                      (unsigned)di->odr_accel_reel_hz,
                      (unsigned long)di->odr_gyro_reel_mhz,
                      (unsigned)di->odr_gyro_reel_hz);
        Serial.printf("[boot] QMI8658 : fifo attendus=%u lus=%u\n",
                      (unsigned)di->autotest_ech_attendus,
                      (unsigned)di->autotest_ech_lus);
        Serial.printf("[boot] QMI8658 : reset 0x4D=0x%02X en %u essai(s) ; "
                      "who_am_i apres reset=0x%02X\n",
                      (unsigned)di->reset_resultat, (unsigned)di->reset_essais,
                      (unsigned)di->who_am_i_apres_reset);
        if (s_imu.echec == QMI8658_E_RELECTURE) {
            Serial.printf("[boot] QMI8658 : registre 0x%02X ecrit=0x%02X "
                          "relu=0x%02X\n",
                          (unsigned)s_imu.registre_fautif,
                          (unsigned)s_imu.valeur_ecrite,
                          (unsigned)s_imu.valeur_relue);
        }
    }

    Qmc6310Config cfg_mag;
    qmc6310_config_defaut(&cfg_mag);
    cfg_mag.bus = &Wire;
    if (s_cfg.cadence_magneto_hz > 0) {
        cfg_mag.cadence_hz = (uint16_t)s_cfg.cadence_magneto_hz;
    }
    const bool mag_ok = qmc6310_init(&s_mag, &cfg_mag);
    Serial.printf("[boot] QMC6310 : %s\n", qmc6310_texte_echec(s_mag.echec));

    Bme280Config cfg_baro;
    bme280_config_defaut(&cfg_baro);
    cfg_baro.bus = &Wire;
    const bool baro_ok = bme280_init(&s_baro, &cfg_baro);
    Serial.printf("[boot] BME280 : %s\n", bme280_texte_echec(s_baro.echec));

    Axp2101Config cfg_pmu;
    axp2101_config_defaut(&cfg_pmu);
    cfg_pmu.bus = &Wire1;   /* ⚠️ Wire1, PAS Wire */
    const bool pmu_ok = axp2101_init(&s_pmu, &cfg_pmu);
    Serial.printf("[boot] AXP2101 : %s\n", axp2101_texte_echec(s_pmu.echec));

    (void)imu_ok; (void)mag_ok; (void)baro_ok; (void)pmu_ok;

    /* GNSS : `configurer()` BLOQUE (sondage de debit, attente d'ACK). C'est
       legitime ici — contexte ②, avant le demarrage des taches. */
    if (s_gnss.init(&s_port_gnss, horloge_gnss, journal_gnss, NULL)) {
        airc::ParametresGnss p;
        memset(&p, 0, sizeof p);
        p.cadence_hz      = (s_cfg.cadence_gnss_hz > 0)
                                ? (uint16_t)s_cfg.cadence_gnss_hz : 10u;
        p.cadence_sat_hz  = 1u;
        p.debit_bauds     = 115200u;
        p.dyn_model       = AIRC_UBX_DYNMODEL_AIRBORNE4G;   /* CDC EF-104 */
        p.desactiver_nmea = true;
        p.periode_pps_us  = 1000000u;                        /* CDC EF-106 */
        p.largeur_pps_us  = 100000u;

        airc::ResultatConfigGnss r;
        /* ⚠️ CDC EF-104 : `configurer` rend true SI ET SEULEMENT SI le modele
           dynamique a ete RELU CONFORME. Un false ne dit pas « le GNSS ne
           marche pas » : il dit « la vitesse peut etre ecretee sans que rien ne
           le dise ». Le verdict part tel quel dans l'en-tete de run. */
        s_modele_dyn_confirme = s_gnss.configurer(p, &r);
        Serial.printf("[boot] GNSS : repond=%d modele_confirme=%d cadence=%d\n",
                      (int)r.recepteur_repond, (int)s_modele_dyn_confirme,
                      (int)r.cadence_confirmee);
        s_gnss_present = s_gnss_present || r.recepteur_repond;
    }

    pinMode(AIRC_BR_GNSS_PPS, INPUT);
    attachInterrupt(digitalPinToInterrupt(AIRC_BR_GNSS_PPS), isr_pps, RISING);

    /* Ancrage UTC de l'origine de la base de temps. Il vaut mieux ne rien dire
       que dire faux : sans ancrage, l'en-tete de run porte 0. */
    {
        uint64_t utc = 0;
        const uint64_t local = horloge_us();
        if (s_gnss.utc_depuis_local(local, &utc) && utc > local) {
            s_utc_demarrage_us = utc - local;
            s_ancrage_utc = true;
        } else {
            airc::HorodatageRtc rtc;
            if (rtc_lire(&rtc)) {
                const uint64_t utc_rtc = (uint64_t)rtc_vers_epoque_s(rtc) * 1000000ull;
                if (utc_rtc > local) {
                    s_utc_demarrage_us = utc_rtc - local;
                    s_ancrage_utc = true;
                }
            }
        }
    }

    /* --- 6. tampon — CDC EF-203, ENF-101 --------------------------------- */
    {
        /* Debit nominal REEL, pas nominal suppose : c'est lui qui convertit la
           duree de pre-declenchement en octets. Une trame de bloc porte
           AIRC_BLOC_ECH_MAX echantillons pour AIRC_TRAME_MAX octets au plus. */
        const Qmi8658Diag* d = qmi8658_diag(&s_imu);
        const uint32_t cad_a = (d != NULL && d->odr_accel_reel_hz > 0u)
                                   ? d->odr_accel_reel_hz : 4000u;
        const uint32_t cad_g = (d != NULL && d->odr_gyro_reel_hz > 0u)
                                   ? d->odr_gyro_reel_hz : 1000u;
        const uint32_t octets_par_bloc = AIRC_ENTETE_TAILLE + 8u
                                       + 6u * AIRC_BLOC_ECH_MAX + AIRC_CRC_TAILLE;
        const uint32_t debit = ((cad_a + cad_g) / AIRC_BLOC_ECH_MAX + 1u)
                             * octets_par_bloc + 4096u;

        airc::ConfigTampon ct;
        ct.taille_o            = airc::TAMPON_TAILLE_DEFAUT_O;
        ct.debit_nominal_o_s   = debit;
        ct.pre_declenchement_s = (s_cfg.pre_declenchement_s > 0)
                                     ? (uint32_t)s_cfg.pre_declenchement_s : 10u;

        if (!s_tampon.initialiser(ct)) {
            Serial.printf("[boot] TAMPON refuse : code %u\n",
                          (unsigned)s_tampon.derniere_erreur());
        } else {
            Serial.printf("[boot] tampon %lu o, retention %lu o, %lu s garanties\n",
                          (unsigned long)s_tampon.capacite_o(),
                          (unsigned long)s_tampon.retention_o(),
                          (unsigned long)s_tampon.pre_declenchement_garanti_s());
        }
        s_tampon.armer_retention();
    }

    /* --- 7. journal ------------------------------------------------------ */
    {
        airc::ConfigJournal cj;
        memset(&cj, 0, sizeof cj);
        cj.mode = (s_cfg.mode_log == CONFIG_LOG_CONTINU) ? airc::ModeJournal::CONTINU
                                                         : airc::ModeJournal::RAFALE;
        cj.taille_bloc_o        = airc::JOURNAL_TAILLE_BLOC_DEFAUT_O;
        cj.periode_battement_us = airc::JOURNAL_PERIODE_BATTEMENT_DEFAUT_US;
        cj.marge_carte_min_o    = airc::JOURNAL_MARGE_CARTE_DEFAUT_O;
        /* ⚠️ SANS CE RAPPEL, LE JOURNAL PAIE 17 SECONDES DE BUS PARTAGE au
           demarrage (`freeClusterCount()` parcourt toute la table
           d'allocation). Avec, il lit le secteur FSInfo de FAT32 : une lecture
           de 512 octets. Voir `sd_espace_libre_fsinfo`. */
        cj.espace_libre_rapide  = sd_espace_libre_fsinfo;
        cj.ctx_espace_libre     = NULL;
        cj.nb_battements_differes_max = airc::JOURNAL_BATTEMENTS_DIFFERES_MAX;
        cj.tension_vidange_mv   = 3300u;
        cj.confirmations_tension = 3u;
        cj.seuil_tampon_pct     = 80u;
        cj.hysteresis_tampon_pct = 10u;
        /* --- bus SPI PARTAGE — voir §2 et §5 ---------------------------
         * ⚠️ `bus_spi` est le MEME objet que celui de la centrale. Ce n'est
         * pas une economie : MOSI 35 / SCK 36 / MISO 37 sont physiquement les
         * memes pistes ([S1] et [S2] concordent). Un second SPIClass sur ces
         * broches ferait piloter la meme horloge par deux controleurs. */
        cj.bus_spi      = &s_spi_partage;
        cj.broche_cs    = AIRC_BR_SD_CS;      /* [S1][S2] SPI_CS = 47 */
        cj.frequence_hz = AIRC_SD_SPI_HZ;

        /* ⚠️ L'EXCLUSION MUTUELLE, ET C'EST LE COEUR DE CE LOT. journal.h dit :
         * « NULL est une valeur LEGITIME seulement pour un bus reellement
         * dedie — ce qui n'est PAS le cas ici ». On cable donc les deux
         * rappels. Sans eux, la carte SD et la centrale inertielle se
         * corrompraient mutuellement, en silence : le mode de defaillance le
         * plus grave du projet. */
        cj.prendre_bus = journal_prendre_bus;
        cj.rendre_bus  = journal_rendre_bus;

        const bool ok = s_journal.initialiser(s_tampon, s_sequenceur, s_compteurs,
                                              s_carte_sd, cj, annonce_journal,
                                              NULL);
        Serial.printf("[boot] journal : %s (defaut %u)\n", ok ? "pret" : "REFUSE",
                      (unsigned)s_journal.defaut());
        {
            /* ⚠️ LE CHIFFRE QUI ACCUSE. `[spi2] detention_max = 17,25 s`
               n'attribue la detention a personne : le montage, ce releve, ou
               autre chose. Le montage se chronometre deja lui-meme et ne pese
               que quelques dizaines de millisecondes. On imprime donc celui-ci
               a part, pour savoir avant de corriger. */
            airc::StatsJournal sj0; s_journal.lire_stats(sj0);
            Serial.printf("[boot] journal : releve d'espace libre = %lu us "
                          "(plafond de detention du bus : 8000)\n",
                          (unsigned long)sj0.duree_releve_espace_us);
        }

        /* ⚠️ CDC ENF-104 — defaut D7. Le journal SAIT qu'il progresse, il ne
           sait pas qu'un chien de garde existe. On lui donne ici le seul geste
           qui manque : un `esp_task_wdt_reset()` par bloc ecrit et autour de
           chaque operation de fichier longue. SANS CET ABONNEMENT, `respirer()`
           existe et ne fait rien — le correctif D7 est inerte, et une fermeture
           de 128 blocs a plus de 62 ms declenche encore le `panic` au milieu de
           l'operation qui sauve la fin du run.
           Pose ici, dans `demarrer()`, AVANT la creation des taches : le rappel
           ne sera donc jamais appele depuis une autre tache que `airc_log`. */
        s_journal.definir_rappel_progression(progression_journal, NULL);

        /* ⚠️ L'ORIGINE DE `t0_us` : le demarrage de la carte, pas l'ouverture du
           run. Sans cela le fichier porterait deux origines de temps. Voir
           l'en-tete de ce fichier. */
        s_journal.definir_origine_t0(0u);
    }

    /* --- 8. radio : mise en service -------------------------------------- */
    if (s_rf != NULL) {
        s_rf->definir_fournisseur(fournisseur_charge, NULL);
        const bool ok = s_rf->initialiser(horloge_us());
        Serial.printf("[boot] radio : %s (code %d)\n", ok ? "en service" : "MUETTE",
                      (int)s_rf->diagnostic().derniere_erreur_physique);

        /* Premier instantane, AVANT la creation des taches (defaut D15). Sans
           lui, l'en-tete d'un run ouvert tres tot publierait « mode 0 » faute
           de savoir — c'est-a-dire CLASSIQUE, qui est une valeur plausible et
           peut-etre fausse. Ici, l'appel est mono-tache par construction. */
        publier_diagnostic_radio(s_rf->diagnostic());

        /* ⚠️ Defaut D2 — le dimensionnement se dit AU DEMARRAGE, pas apres
           coup. Si le mode initial demande au canal plus que son plafond, la
           cadence d'EF-302 ne sera pas tenue : le gestionnaire refusera des
           trames, et l'occupation MESUREE restera pourtant d'apparence saine.
           C'est exactement le defaut D2, et il s'annonce ici en clair. */
        const DiagnosticRadio& d = s_rf->diagnostic();
        Serial.printf("[boot] radio : demande %u/1000, plafond periodique %u/1000%s\n",
                      (unsigned)d.demande_periodique_pmille,
                      (unsigned)d.plafond_periodique_pmille,
                      d.cadence_periodique_intenable
                          ? "  ⚠️ CADENCE NON TENABLE (EF-302)" : "");
    }

    /* --- 9. detections et machine a etats -------------------------------- */
    {
        DetectionsReglages r;
        appliquer_config_detections(&r);
        MotifReglageDetection motif = DET_REGLAGE_OK;
        if (!detections_init(&s_detections, &r, &motif)) {
            Serial.printf("[boot] detections REFUSEES : %s\n",
                          detections_nom_motif_reglage(motif));
        }
        detections_terrain_charger(&s_detections, &s_terrain_precalcule);
    }
    {
        EtatsReglages r;
        appliquer_config_etats(&r);
        MotifReglageInvalide motif = REGLAGE_OK;
        const bool reveil =
            (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT0)
         || (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_EXT1);
        const bool ok = reveil
            ? etats_init_reveil_sommeil(&s_etats, &r, horloge_us(), &motif)
            : etats_init(&s_etats, &r, horloge_us(), &motif);
        if (!ok) {
            Serial.printf("[boot] reglages d'etat REFUSES : %s\n",
                          etats_nom_motif_reglage(motif));
        }
#if !AIRC_ETATS_SOMMEIL_ATTEIGNABLE
        /* ⚠️ CDC ENF-306 — un reglage qui ne gouverne plus rien doit le DIRE.
           `sommeil_apres_s` reste lu, verifie et conserve, mais aucune
           transition ne s'appuie dessus tant que l'etat SOMMEIL est retire
           (etats.h §0). Le taire ferait croire a une economie qui n'a pas lieu. */
        Serial.printf("[boot] SOMMEIL retire : la VEILLE est l'etat d'economie le "
                      "plus profond ; sommeil_apres_s = %d s est INERTE\n",
                      (int)s_cfg.sommeil_apres_s);
#endif
    }

    /* L'auto-test conclut : BOOT -> STAND si tout va bien, BOOT sinon. */
    etats_autotest_termine(&s_etats, armement_autorise, horloge_us());
    portENTER_CRITICAL(&s_mux_vers_e1);
    s_vers_e1.etat = (uint8_t)etats_courant(&s_etats);
    portEXIT_CRITICAL(&s_mux_vers_e1);

    if (!armement_autorise) {
        bloquer_en_stand("AUTOTEST", "voir codes A01..A10");
    } else if (!config_utilisable_au_stand(s_blocage_cfg)) {
        const uint32_t bit = config_premier_blocage(s_blocage_cfg);
        bloquer_en_stand(config_code_blocage(bit), config_libelle_blocage(bit));
    }

    /* --- 10. chien de garde par tache — CDC ENF-104 ---------------------- */
    (void)esp_task_wdt_init(AIRC_WDT_S, true);

    /* --- 11. les taches. Le dernier argument est le NUMERO DE COEUR -------
     * ⚠️ MANDAT MEMOIRE du 6 aout, defaut trouve par MEM-AUDIT (lecture
     * seule, meme date) : les quatre retours etaient JETES puis
     * « [boot] taches demarrees » s'imprimait SANS CONDITION. Pire :
     * `marge_pile_min_pmille()` part de 1000 (= 100 %, la MEILLEURE valeur
     * possible) et saute tout handle NULL — une carte ou les quatre
     * creations auraient echoue faute de tas aurait donc annonce une marge
     * de pile PARFAITE. C'est exactement le defaut que ce projet combat :
     * une valeur fausse presentee comme juste, qui se lit MIEUX que la
     * vraie. Les quatre retours sont maintenant CAPTURES, COMPTES, et le
     * message de boot reflete ce qui s'est reellement passe. */
    const BaseType_t r_sup = xTaskCreatePinnedToCore(tache_supervision, "airc_sup",
                                  AIRC_PILE_SUP, NULL, AIRC_PRIO_SUP,
                                  &s_taches[3], AIRC_COEUR_E2);
    const BaseType_t r_log = xTaskCreatePinnedToCore(tache_journal, "airc_log",
                                  AIRC_PILE_LOG, NULL, AIRC_PRIO_LOG,
                                  &s_taches[1], AIRC_COEUR_E2);
    const BaseType_t r_rf  = xTaskCreatePinnedToCore(tache_radio, "airc_rf",
                                  AIRC_PILE_RF, NULL, AIRC_PRIO_RF,
                                  &s_taches[2], AIRC_COEUR_E2);
    /* ⚠️ EN DERNIER, ET SUR LE COEUR 1. Tout ce qui precede a le droit de
       bloquer ; a partir d'ici, plus rien sur ce coeur n'en a le droit. */
    const BaseType_t r_acq = xTaskCreatePinnedToCore(tache_acquisition, "airc_acq",
                                  AIRC_PILE_ACQ, NULL, AIRC_PRIO_ACQ,
                                  &s_taches[0], AIRC_COEUR_ACQ);

    const unsigned nb_taches_ok =
        (unsigned)(r_sup == pdPASS) + (unsigned)(r_log == pdPASS)
      + (unsigned)(r_rf  == pdPASS) + (unsigned)(r_acq == pdPASS);
    if (nb_taches_ok == 4u) {
        Serial.println("[boot] taches demarrees (4/4)");

        /* ⚠️ LE COMPTEUR DE DETENTION REPART ICI, ET C'EST LA MEME LECON QUE
           L'ALERTE TAMPON DE CE MATIN. Le plafond de 8 ms existe pour proteger le
           FIFO de la centrale PENDANT UN RUN : au-dela, des echantillons sont
           perdus. Avant cette ligne, `demarrer()` est MONOTACHE — aucune tache
           d'acquisition ne tourne, aucun echantillon ne peut etre perdu, et les
           detentions du montage ou de l'auto-test ne violent rien du tout.
        
           Les garder dans le compteur le laissait rouge a vie : il annoncait un
           depassement permanent pour un demarrage sain. Un compteur qui crie sur
           du nominal est un compteur qu'on cesse de lire — exactement ce qui est
           arrive a « TAMPON SATURE » et a « DEFAUT SYS ».
        
           ⚠️ ON N'EFFACE RIEN POUR AUTANT : le maximum du demarrage est CONSERVE
           dans sa propre variable et imprime a cote. Cacher un chiffre genant
           serait le defaut inverse, et tout aussi grave. */
        s_spi_detention_boot_us  = s_spi_detention_max_us;
        s_spi_etiquette_boot     = s_spi_etiquette_max;
        s_spi_depassements_boot  = s_spi_depassements;
        s_spi_detention_max_us   = 0u;
        s_spi_etiquette_max      = "-";
        s_spi_depassements       = 0u;
    } else {
        /* ENF-306 : jamais un silence. Le detail par tache permet de savoir
           LAQUELLE a echoue sans avoir a rejouer le boot ; et de ne pas lire
           la marge de pile qui va suivre comme une sante parfaite alors
           qu'elle ne porte que sur les taches VIVANTES. */
        Serial.printf(
            "[boot] ATTENTION : %u/4 taches demarrees SEULEMENT "
            "(sup=%d log=%d rf=%d acq=%d) — la marge de pile qui suit ne "
            "porte que sur les taches vivantes, pas sur les absentes\n",
            nb_taches_ok, (int)r_sup, (int)r_log, (int)r_rf, (int)r_acq);
    }
}

/* ===========================================================================
 *  Point d'entree
 * ========================================================================= */

void setup(void)
{
    demarrer();
}

void loop(void)
{
    /* Tout le travail est dans les quatre taches. La tache Arduino rend la main
       plutot que de tourner a vide — elle occupe le coeur 1, celui de
       l'acquisition. */
    vTaskDelay(pdMS_TO_TICKS(1000));
}
