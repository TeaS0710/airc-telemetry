/* ===========================================================================
 *  AI_RC — modem SX1262 : implementation
 *
 *  RadioLib 6.x. Aucune allocation dynamique : le `Module` et l'objet radio
 *  sont des objets statiques, pas des `new` (CDC ENF-101).
 *  ========================================================================= */

#include "radio_sol.h"

#include <math.h>

#include <Arduino.h>
#include <RadioLib.h>
#include <SPI.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "config_sol.h"

/* ---------------------------------------------------------------------------
 *  Table des trois modes — CDC EF-302
 *
 *  Une table plutot qu'un `switch` : ajouter un mode (le GFSK d'EF-311, par
 *  exemple) se reduit alors a ajouter une ligne.
 * ------------------------------------------------------------------------- */
typedef struct {
    uint8_t sf;
    float   bw_khz;
    int8_t  puissance_dbm;
} ReglageMode;

/* L'ordre suit AIRC_MODE_CLASSIQUE / MAX / BALISE, c'est-a-dire aussi les
   valeurs de `AircEnteteRun.mode_radio`. Les noms d'affichage vivent dans
   presentation.cpp : ils n'ont rien a faire dans le pilote. */
static const ReglageMode k_modes[AIRC_MODE_NB] = {
    { AIRC_SOL_MODE0_SF, (float)AIRC_SOL_MODE0_BW_KHZ,
      (int8_t)AIRC_SOL_MODE0_PUISSANCE_DBM },
    { AIRC_SOL_MODE1_SF, (float)AIRC_SOL_MODE1_BW_KHZ,
      (int8_t)AIRC_SOL_MODE1_PUISSANCE_DBM },
    { AIRC_SOL_MODE2_SF, (float)AIRC_SOL_MODE2_BW_KHZ,
      (int8_t)AIRC_SOL_MODE2_PUISSANCE_DBM },
};

/* ---------------------------------------------------------------------------
 *  Objets materiels — statiques
 * ------------------------------------------------------------------------- */
static SPIClass     s_spi(HSPI);
static SPISettings  s_spi_reglages(AIRC_SOL_RADIO_SPI_HZ, MSBFIRST, SPI_MODE0);
/* ⚠️ ENF-101 : Module(cs,irq,rst,gpio,SPIClass&,SPISettings) fait LUI-MEME
 * `new ArduinoHal(spi, spiSettings)` (RadioLib Module.cpp) — un `new` cache
 * dans la bibliotheque, meme si `s_module` est un objet statique. `s_hal`
 * porte la configuration SPI a la place ; Module recoit son ADRESSE via
 * Module(RadioLibHal*, cs, irq, rst, gpio), qui ne fait que
 * `this->hal = hal;` — aucune allocation. `s_hal` DOIT etre defini avant
 * `s_module` : l'ordre d'initialisation des objets statiques au sein d'une
 * meme unite de compilation suit l'ordre de definition. */
static ArduinoHal   s_hal(s_spi, s_spi_reglages);
static Module       s_module(&s_hal,
                             AIRC_SOL_BROCHE_RADIO_CS,
                             AIRC_SOL_BROCHE_RADIO_DIO1,
                             AIRC_SOL_BROCHE_RADIO_RST,
                             AIRC_SOL_BROCHE_RADIO_BUSY);
static SX1262       s_radio(&s_module);

static SemaphoreHandle_t s_signal = NULL;
static StaticSemaphore_t s_signal_memoire;

static volatile uint8_t s_mode_actif = AIRC_SOL_MODE_DEFAUT;
static uint32_t         s_erreurs    = 0;

/* ---------------------------------------------------------------------------
 *  Interruption DIO1
 *
 *  Elle ne fait qu'une chose : reveiller la tache. Toute lecture SPI depuis
 *  une interruption serait une faute — le bus est deja peut-etre en cours
 *  d'utilisation par la tache.
 * ------------------------------------------------------------------------- */
static void IRAM_ATTR sur_dio1(void)
{
    BaseType_t reveil = pdFALSE;
    if (s_signal != NULL) {
        xSemaphoreGiveFromISR(s_signal, &reveil);
    }
    if (reveil == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

/* ---------------------------------------------------------------------------
 *  Initialisation
 * ------------------------------------------------------------------------- */
int16_t airc_radio_init(uint8_t mode_initial)
{
    if (mode_initial >= AIRC_MODE_NB) { mode_initial = AIRC_MODE_CLASSIQUE; }
    s_mode_actif = mode_initial;

    /* Cree UNE SEULE FOIS : cette fonction est aussi le chemin de reprise
       apres un echec d'initialisation (voir principal.cpp), et recreer un
       semaphore sur la meme memoire statique detruirait celui sur lequel une
       tache est peut-etre deja bloquee. */
    if (s_signal == NULL) {
        s_signal = xSemaphoreCreateBinaryStatic(&s_signal_memoire);
    }
    /* Allocation statique : cet echec ne peut venir que d'une FreeRTOS
       compilee sans support statique. On rend le code generique de RadioLib
       plutot que d'inventer un code a nous. */
    if (s_signal == NULL) { return RADIOLIB_ERR_UNKNOWN; }

    s_spi.begin(AIRC_SOL_BROCHE_RADIO_SCK,
                AIRC_SOL_BROCHE_RADIO_MISO,
                AIRC_SOL_BROCHE_RADIO_MOSI,
                AIRC_SOL_BROCHE_RADIO_CS);

    const ReglageMode *m = &k_modes[mode_initial];

    int16_t st = s_radio.begin(
        (float)AIRC_SOL_FREQ_KHZ / 1000.0f,   /* MHz */
        m->bw_khz,
        m->sf,
        (uint8_t)AIRC_SOL_CODING_RATE,
        (uint8_t)AIRC_SOL_SYNCWORD,
        m->puissance_dbm,
        (uint16_t)AIRC_SOL_PREAMBULE,
        (float)AIRC_SOL_TCXO_V,
        false /* regulateur DC-DC, pas LDO : moins de consommation, et c'est
                 la configuration des modules LilyGO */);
    if (st != RADIOLIB_ERR_NONE) { s_erreurs++; return st; }

#if AIRC_SOL_DIO2_COMMUTE_ANTENNE
    st = s_radio.setDio2AsRfSwitch(true);
    if (st != RADIOLIB_ERR_NONE) { s_erreurs++; return st; }
#endif

    /* CRC materiel : la premiere des deux barrieres. Voir config_sol.h. */
    st = s_radio.setCRC((uint8_t)AIRC_SOL_CRC_LORA_OCTETS);
    if (st != RADIOLIB_ERR_NONE) { s_erreurs++; return st; }

#if AIRC_SOL_GAIN_RX_BOOSTE
    st = s_radio.setRxBoostedGainMode(true);
    if (st != RADIOLIB_ERR_NONE) { s_erreurs++; return st; }
#endif

    s_radio.setDio1Action(sur_dio1);

    st = s_radio.startReceive();
    if (st != RADIOLIB_ERR_NONE) { s_erreurs++; return st; }

    return RADIOLIB_ERR_NONE;
}

bool airc_radio_attendre(uint32_t delai_ms)
{
    if (s_signal == NULL) { return false; }
    return xSemaphoreTake(s_signal, pdMS_TO_TICKS(delai_ms)) == pdTRUE;
}

int16_t airc_radio_lire(uint8_t *dst, size_t taille_dst, size_t *n_sortie,
                        AircMesureRadio *mesure)
{
    if (n_sortie != NULL) { *n_sortie = 0; }
    if (dst == NULL || taille_dst == 0u) { return RADIOLIB_ERR_UNKNOWN; }

    /* Les mesures sont valides meme quand la charge ne l'est pas : un paquet
       corrompu renseigne quand meme sur l'etat du canal. */
    if (mesure != NULL) {
        mesure->rssi_ddbm = (int16_t)lroundf(s_radio.getRSSI() * 10.0f);
        mesure->snr_ddb   = (int16_t)lroundf(s_radio.getSNR() * 10.0f);
        mesure->erreur_frequence_hz = (int32_t)lroundf(s_radio.getFrequencyError());
    }

    size_t longueur = s_radio.getPacketLength();
    if (longueur > taille_dst) {
        /* Ne peut pas arriver avec un tampon de 255 octets — un paquet LoRa
           ne va pas au-dela. La borne existe pour que ce fait reste vrai
           quoi qu'il arrive au modem. */
        longueur = taille_dst;
    }

    const int16_t st = s_radio.readData(dst, longueur);

    /* Repartir en reception AVANT tout traitement : chaque microseconde hors
       reception est une microseconde de surdite. */
    const int16_t st_rx = s_radio.startReceive();
    if (st_rx != RADIOLIB_ERR_NONE) { s_erreurs++; }

    if (st != RADIOLIB_ERR_NONE) {
        /* Typiquement RADIOLIB_ERR_CRC_MISMATCH. Le contenu est connu
           corrompu : il n'est PAS livre (CDC EF-501). */
        s_erreurs++;
        return st;
    }

    if (n_sortie != NULL) { *n_sortie = longueur; }
    return RADIOLIB_ERR_NONE;
}

int16_t airc_radio_appliquer_mode(uint8_t mode)
{
    if (mode >= AIRC_MODE_NB) { return RADIOLIB_ERR_UNKNOWN; }
    const ReglageMode *m = &k_modes[mode];

    int16_t st = s_radio.standby();
    if (st != RADIOLIB_ERR_NONE) { s_erreurs++; return st; }

    st = s_radio.setSpreadingFactor(m->sf);
    if (st != RADIOLIB_ERR_NONE) { s_erreurs++; return st; }

    st = s_radio.setBandwidth(m->bw_khz);
    if (st != RADIOLIB_ERR_NONE) { s_erreurs++; return st; }

    st = s_radio.setOutputPower(m->puissance_dbm);
    if (st != RADIOLIB_ERR_NONE) { s_erreurs++; return st; }

    st = s_radio.startReceive();
    if (st != RADIOLIB_ERR_NONE) { s_erreurs++; return st; }

    s_mode_actif = mode;
    return RADIOLIB_ERR_NONE;
}

uint8_t airc_radio_mode(void)
{
    return s_mode_actif;
}

int16_t airc_radio_emettre(uint8_t *trame, size_t n)
{
    if (trame == NULL || n == 0u) { return RADIOLIB_ERR_UNKNOWN; }

    const int16_t st = s_radio.transmit(trame, n);
    if (st != RADIOLIB_ERR_NONE) { s_erreurs++; }

    /* Le retour en reception n'est pas conditionne au succes de l'emission :
       une station qui reste en veille apres un echec d'emission serait
       definitivement sourde, et c'est bien pire que la commande perdue. */
    const int16_t st_rx = s_radio.startReceive();
    if (st_rx != RADIOLIB_ERR_NONE) { s_erreurs++; return st_rx; }

    return st;
}

uint32_t airc_radio_erreurs(void)
{
    return s_erreurs;
}
