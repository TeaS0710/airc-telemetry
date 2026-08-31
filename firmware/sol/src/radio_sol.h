/* ===========================================================================
 *  AI_RC — modem SX1262 de la station sol
 *
 *  CDC EF-301 (915 MHz), EF-302 (trois modes), EF-308 (voie montante),
 *  EF-309 (RSSI, SNR par paquet).
 *
 *  MEME PUCE QUE LE VEHICULE (materiel-verifie.md §3) : ce fichier est la
 *  seule implementation radio du projet cote sol, et les memes registres, les
 *  memes parametres de modulation valent des deux cotes. Un mode GFSK
 *  (EF-311, phase B) se glisse derriere la meme interface sans toucher au
 *  reste du firmware.
 *
 *  ---------------------------------------------------------------------------
 *  RECEPTION PILOTEE PAR INTERRUPTION
 *  ---------------------------------------------------------------------------
 *  DIO1 leve un semaphore ; la tache de reception s'y bloque. Elle se reveille
 *  donc a l'arrivee du paquet, pas au prochain tour de boucle : la latence de
 *  relais ne depend d'aucune periode de scrutation. C'est ce qui laisse de la
 *  marge dans le budget de 50 ms d'EF-305.
 *
 *  ---------------------------------------------------------------------------
 *  ⚠️ PENDANT UNE EMISSION, LA STATION EST SOURDE
 *  ---------------------------------------------------------------------------
 *  Le SX1262 est half-duplex. Une commande montante coute son temps
 *  d'antenne : ~10 ms en CLASSIQUE, jusqu'a ~100 ms en BALISE. Les paquets
 *  qui arrivent pendant ce temps sont perdus. C'est pour cela que la trame
 *  LIEN porte le drapeau AIRC_LIEN_D_EMISSION : sans lui, le PC verrait un
 *  trou de reception sans jamais pouvoir l'expliquer.
 *  ========================================================================= */

#ifndef AIRC_SOL_RADIO_H
#define AIRC_SOL_RADIO_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Modes de EF-302. Les valeurs sont celles de `AircEnteteRun.mode_radio`. */
#define AIRC_MODE_CLASSIQUE  0u
#define AIRC_MODE_MAX        1u
#define AIRC_MODE_BALISE     2u
#define AIRC_MODE_NB         3u

/* Taille du tampon de reception : un paquet LoRa n'excede jamais 255 octets. */
#define AIRC_RADIO_PAQUET_MAX  255u

/* Mesures fournies par le modem pour le dernier paquet — CDC EF-309. */
typedef struct {
    int16_t rssi_ddbm;            /* dixiemes de dBm */
    int16_t snr_ddb;              /* dixiemes de dB */
    int32_t erreur_frequence_hz;  /* derive entre les deux quartz */
} AircMesureRadio;

/* Initialise SPI, le modem et l'interruption. Rend 0 si tout va bien, sinon
 * le code d'erreur RadioLib TEL QUEL — il est affiche a l'ecran et remonte
 * dans la trame LIEN. Aucune traduction : un code brut se cherche dans la
 * documentation, un message reecrit se cherche dans le code. */
int16_t airc_radio_init(uint8_t mode_initial);

/* Attend un paquet. Rend true si un paquet est signale, false sur expiration.
 * L'attente est un blocage FreeRTOS : la tache ne consomme rien. */
bool airc_radio_attendre(uint32_t delai_ms);

/* Lit le paquet en attente.
 *   `dst`      tampon d'au moins AIRC_RADIO_PAQUET_MAX octets ;
 *   `n_sortie` recoit le nombre d'octets recus ;
 *   `mesure`   recoit RSSI, SNR et erreur de frequence.
 *
 * Rend 0 si le paquet est integre, sinon le code RadioLib.
 *
 * ⚠️ Si le CRC MATERIEL du modem est faux, la fonction rend l'erreur ET NE
 *    LIVRE AUCUNE DONNEE (`*n_sortie == 0`). Le contenu ne doit pas etre
 *    analyse : il est connu corrompu (CDC EF-501 — rejet sans effet de bord).
 *    Les mesures RSSI/SNR restent renseignees : elles disent quelque chose du
 *    canal, meme quand le contenu ne dit rien. */
int16_t airc_radio_lire(uint8_t *dst, size_t taille_dst, size_t *n_sortie,
                        AircMesureRadio *mesure);

/* Reconfigure le modem sur un des trois modes et repart en reception.
 * Rend 0 ou le code RadioLib. */
int16_t airc_radio_appliquer_mode(uint8_t mode);

/* Mode actuellement configure. */
uint8_t airc_radio_mode(void);

/* Emet une trame complete (voie montante), puis repart en reception.
 * Bloque le temps de l'emission — voir l'avertissement en tete de fichier.
 * Rend 0 ou le code RadioLib.
 *
 * `trame` n'est pas `const` parce que RadioLib ne l'est pas ; le contenu
 * n'est pas modifie. */
int16_t airc_radio_emettre(uint8_t *trame, size_t n);

/* Nombre d'erreurs radio cumulees depuis le demarrage (echecs de lecture,
 * de reconfiguration ou d'emission). */
uint32_t airc_radio_erreurs(void);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_SOL_RADIO_H */
