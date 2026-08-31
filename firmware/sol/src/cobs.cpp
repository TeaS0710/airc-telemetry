/* ===========================================================================
 *  AI_RC — encadrement COBS : implementation
 *
 *  Aucune dependance, aucune allocation, aucune boucle non bornee.
 *  Voir cobs.h pour le raisonnement.
 *  ========================================================================= */

#include "cobs.h"

#include <string.h>

/* ---------------------------------------------------------------------------
 *  Encodage
 * ------------------------------------------------------------------------- */

size_t airc_cobs_encoder(const uint8_t *src, size_t n,
                         uint8_t *dst, size_t taille_dst)
{
    if (dst == NULL)            { return 0; }
    if (n > 0u && src == NULL)  { return 0; }

    /* Verification par le MAJORANT, pas par la taille reelle : la place
       necessaire depend du contenu, et un encodeur qui decouvre a mi-chemin
       qu'il manque un octet ne peut plus revenir en arriere. Refuser d'emblee
       est la seule facon de ne jamais produire un bloc tronque. */
    if (taille_dst < AIRC_COBS_TAILLE_ENCODEE_MAX(n)) { return 0; }

    size_t  idx_code = 0;   /* position reservee pour l'octet de code courant */
    size_t  pos      = 1;   /* premiere position d'ecriture des donnees */
    uint8_t code     = 1;   /* 1 + nombre d'octets non nuls du groupe */

    for (size_t i = 0; i < n; ++i) {
        if (src[i] != 0u) {
            dst[pos++] = src[i];
            ++code;
            if (code == 0xFFu) {
                /* Groupe plein : on le ferme et on en ouvre un nouveau. */
                dst[idx_code] = code;
                idx_code = pos++;
                code = 1u;
            }
        } else {
            /* L'octet nul n'est pas ecrit : c'est le code du groupe suivant
               qui porte l'information de sa position. */
            dst[idx_code] = code;
            idx_code = pos++;
            code = 1u;
        }
    }

    dst[idx_code] = code;
    dst[pos++]    = 0x00u;   /* delimiteur de fin de bloc */
    return pos;
}

/* ---------------------------------------------------------------------------
 *  Decodage en flux
 * ------------------------------------------------------------------------- */

void airc_cobs_decodeur_init(AircCobsDecodeur *d)
{
    if (d == NULL) { return; }
    memset(d, 0, sizeof *d);
    d->debut_groupe = true;
    d->code         = 0xFFu;   /* voir `premier_groupe` ci-dessous */
    d->reste        = 0u;
    d->bloc_perdu   = false;
}

/* Remise a zero de l'etat de bloc, sans toucher aux compteurs de diagnostic. */
static void cobs_reinit_bloc(AircCobsDecodeur *d)
{
    d->remplissage  = 0;
    d->code         = 0xFFu;
    d->reste        = 0u;
    d->debut_groupe = true;
    d->bloc_perdu   = false;
}

void airc_cobs_decodeur_alimenter(AircCobsDecodeur *d,
                                  const uint8_t *octets, size_t n,
                                  AircCobsRappel rappel, void *contexte)
{
    if (d == NULL || (octets == NULL && n > 0u)) { return; }

    for (size_t i = 0; i < n; ++i) {
        const uint8_t b = octets[i];

        /* ---- delimiteur : fin de bloc ---------------------------------- */
        if (b == 0u) {
            if (d->bloc_perdu) {
                /* Deja compte au moment du debordement. */
                cobs_reinit_bloc(d);
                continue;
            }
            if (!d->debut_groupe) {
                /* Le delimiteur tombe au milieu d'un groupe : l'emetteur a
                   annonce plus d'octets qu'il n'en a envoyes. Bloc refuse
                   ENTIER — on ne livre jamais un bloc partiel, il passerait
                   pour une trame courte parfaitement plausible. */
                d->nb_blocs_malformes++;
                d->nb_octets_rejetes += (uint32_t)d->remplissage;
                cobs_reinit_bloc(d);
                continue;
            }
            if (d->code == 0xFFu && d->remplissage == 0u) {
                /* Deux delimiteurs de suite : c'est une resynchronisation
                   volontaire de l'emetteur, pas une erreur. Rien a livrer. */
                cobs_reinit_bloc(d);
                continue;
            }
            if (rappel != NULL) {
                rappel(d->bloc, d->remplissage, contexte);
            }
            d->nb_blocs_livres++;
            cobs_reinit_bloc(d);
            continue;
        }

        /* ---- bloc deja condamne : on attend le delimiteur --------------- */
        if (d->bloc_perdu) {
            d->nb_octets_rejetes++;
            continue;
        }

        /* ---- octet de code ---------------------------------------------- */
        if (d->debut_groupe) {
            /* L'octet nul implicite appartient au groupe PRECEDENT, et il
               n'existe que si un groupe suivant arrive. On ne peut donc
               l'ecrire qu'ici, une fois la suite connue. `code == 0xFF`
               marque a la fois « groupe plein, pas de zero implicite » et
               l'etat initial, ou il n'y a pas de groupe precedent. */
            if (d->code != 0xFFu) {
                if (d->remplissage >= AIRC_COBS_BLOC_MAX) {
                    d->nb_blocs_trop_longs++;
                    d->bloc_perdu = true;
                    d->nb_octets_rejetes++;
                    continue;
                }
                d->bloc[d->remplissage++] = 0u;
            }
            d->code         = b;
            d->reste        = (uint8_t)(b - 1u);
            d->debut_groupe = (d->reste == 0u);
            continue;
        }

        /* ---- octet de donnee -------------------------------------------- */
        if (d->remplissage >= AIRC_COBS_BLOC_MAX) {
            d->nb_blocs_trop_longs++;
            d->bloc_perdu = true;
            d->nb_octets_rejetes++;
            continue;
        }
        d->bloc[d->remplissage++] = b;
        d->reste--;
        if (d->reste == 0u) {
            d->debut_groupe = true;
        }
    }
}
