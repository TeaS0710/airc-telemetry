/* ===========================================================================
 *  AI_RC — pont USB CDC : implementation
 *
 *  `Serial` designe ici le CDC NATIF de l'ESP32-S3 (USB-Serial-JTAG), active
 *  par -DARDUINO_USB_CDC_ON_BOOT=1 et -DARDUINO_USB_MODE=1 dans
 *  platformio.ini. Le debit affiche par le PC n'a aucune signification sur ce
 *  lien : ce n'est pas un UART, il n'y a pas d'horloge de ligne a accorder.
 *
 *  ⚠️ RIEN D'AUTRE NE DOIT ECRIRE SUR CE PORT. Un seul `print` de mise au
 *     point injecterait du texte au milieu d'un bloc COBS. Les traces
 *     ESP-IDF partent sur l'UART0 (console de `monitor_speed`), pas ici ; il
 *     ne faut pas les rerouter vers le CDC.
 *  ========================================================================= */

#include "pont_usb.h"

#include <Arduino.h>

#include "airc_trames.h"
#include "cobs.h"
#include "config_sol.h"

/* Tampon d'encodage : la plus grande trame possible, encadree.
 * AIRC_TRAME_MAX = 263 octets -> 263 + 1 + 2 = 266 octets au pire. */
static uint8_t s_bloc[AIRC_COBS_TAILLE_ENCODEE_MAX(AIRC_TRAME_MAX)];

static uint32_t s_blocs_emis        = 0;
static uint32_t s_blocs_perdus      = 0;
static uint32_t s_troncatures       = 0;
static uint32_t s_erreurs_encodage  = 0;

void airc_pont_init(void)
{
    Serial.begin();
    /* Ecriture non bloquante : voir la « regle de perte » dans pont_usb.h.
       C'est LA ligne qui garantit que le chemin radio ne depend pas du PC. */
    Serial.setTxTimeoutMs(AIRC_SOL_USB_TIMEOUT_TX_MS);
}

bool airc_pont_emettre(const uint8_t *octets, size_t n)
{
    if (octets == NULL || n == 0u) { return false; }

    const size_t n_cobs = airc_cobs_encoder(octets, n, s_bloc, sizeof s_bloc);
    if (n_cobs == 0u) {
        /* Ne peut se produire que si `n` depasse AIRC_TRAME_MAX, c'est-a-dire
           si un appelant a construit une trame trop longue. Compte plutot que
           d'emettre un bloc tronque. */
        s_erreurs_encodage++;
        return false;
    }

    /* Verification AVANT ecriture : c'est ce qui rend le bloc atomique. Un
       bloc a moitie ecrit serait indiscernable d'un bloc corrompu. */
    const int place = Serial.availableForWrite();
    if (place < 0 || (size_t)place < n_cobs) {
        s_blocs_perdus++;
        return false;
    }

    const size_t ecrit = Serial.write(s_bloc, n_cobs);
    if (ecrit != n_cobs) {
        /* Le tampon s'est vide autrement que prevu (debranchement a chaud).
           Le bloc est deja a moitie parti : on force une frontiere pour que
           le PC reparte proprement au bloc suivant. */
        s_troncatures++;
        const uint8_t delimiteur = 0u;
        (void)Serial.write(&delimiteur, 1u);
        return false;
    }

    s_blocs_emis++;
    return true;
}

size_t airc_pont_lire(uint8_t *dst, size_t taille_dst)
{
    if (dst == NULL || taille_dst == 0u) { return 0; }

    const int dispo = Serial.available();
    if (dispo <= 0) { return 0; }

    size_t a_lire = (size_t)dispo;
    if (a_lire > taille_dst) { a_lire = taille_dst; }

    /* La borne finale n'est pas une precaution de style : selon la variante de
       classe CDC, `read` rend un compte signe qui peut valoir -1. Converti en
       taille, cela donnerait un nombre enorme et un depassement en aval. */
    const size_t lus = (size_t)Serial.read(dst, a_lire);
    return (lus > a_lire) ? 0u : lus;
}

uint32_t airc_pont_blocs_perdus(void)     { return s_blocs_perdus; }
uint32_t airc_pont_troncatures(void)      { return s_troncatures; }
uint32_t airc_pont_erreurs_encodage(void) { return s_erreurs_encodage; }
uint32_t airc_pont_blocs_emis(void)       { return s_blocs_emis; }
