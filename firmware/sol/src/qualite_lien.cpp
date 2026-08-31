/* ===========================================================================
 *  AI_RC — qualite du lien : implementation
 *  ========================================================================= */

#include "qualite_lien.h"

#include <string.h>

void airc_suivi_init(AircSuiviLien *s)
{
    if (s == NULL) { return; }
    memset(s, 0, sizeof *s);
}

uint16_t airc_suivi_note_trame(AircSuiviLien *s, uint16_t sequence,
                               uint16_t saut_max)
{
    if (s == NULL) { return 0; }

    s->cumul_trames++;

    uint16_t manquantes = 0;
    if (s->sequence_connue) {
        /* Difference modulo 2^16 : c'est le compteur lui-meme qui boucle,
           pas une approximation. */
        const uint16_t saut = (uint16_t)(sequence - s->derniere_sequence);
        if (saut == 0u) {
            /* Meme numero deux fois : retransmission ou reflet. Compte, mais
               ce n'est pas une perte. */
            s->cumul_doublons_sequence++;
        } else if (saut > saut_max) {
            s->cumul_sauts_ignores++;
        } else {
            manquantes = (uint16_t)(saut - 1u);
            s->cumul_pertes_sequence += manquantes;
        }
    }

    s->derniere_sequence = sequence;
    s->sequence_connue   = true;
    return manquantes;
}

void airc_suivi_note_paquet(AircSuiviLien *s, uint64_t t_us, uint16_t nb_trames)
{
    if (s == NULL) { return; }

    s->cumul_paquets++;
    if (nb_trames == 0u) {
        s->cumul_paquets_muets++;
        /* ⚠️ Un paquet muet ne remet PAS a zero l'horloge de silence.
           Recevoir du bruit n'est pas recevoir le vehicule : si le seul
           trafic est inexploitable, l'operateur doit voir « silence », pas
           « lien present ». */
        return;
    }

    s->t_dernier_paquet_us = t_us;
    s->paquet_recu         = true;
    s->silence_en_cours    = false;

    /* Toute trame valide recue constate le reveil : l'annonce d'endormissement
       ne survit pas a une preuve de vie. */
    s->endormissement_annonce = false;
}

void airc_suivi_note_endormissement(AircSuiviLien *s)
{
    if (s == NULL) { return; }
    s->endormissement_annonce = true;
    s->cumul_endormissements++;
}

bool airc_suivi_maj_silence(AircSuiviLien *s, uint64_t t_us, uint32_t seuil_ms,
                            uint32_t *silence_ms_sortie)
{
    if (s == NULL) { return false; }

    uint32_t silence_ms = 0;
    if (s->paquet_recu && t_us > s->t_dernier_paquet_us) {
        const uint64_t ecoule_us = t_us - s->t_dernier_paquet_us;
        const uint64_t ecoule_ms = ecoule_us / 1000u;
        /* Saturation plutot que troncature : au-dela de 49 jours de silence
           la valeur exacte n'a plus d'interet, mais une valeur qui REPARTIRAIT
           DE ZERO ferait croire a un lien retabli. */
        silence_ms = (ecoule_ms > 0xFFFFFFFFull) ? 0xFFFFFFFFu
                                                 : (uint32_t)ecoule_ms;
    }
    if (silence_ms_sortie != NULL) { *silence_ms_sortie = silence_ms; }

    if (!s->paquet_recu) {
        /* Jamais rien recu : ce n'est pas un silence radio, c'est un lien qui
           n'a pas encore commence. */
        return false;
    }
    if (s->endormissement_annonce) {
        /* CDC EF-255 : le vehicule a PREVENU. Ce n'est pas une panne. */
        return false;
    }

    const bool silence = (silence_ms > seuil_ms);
    if (silence && !s->silence_en_cours) {
        s->cumul_silences++;
        s->silence_en_cours = true;
    }
    return silence;
}
