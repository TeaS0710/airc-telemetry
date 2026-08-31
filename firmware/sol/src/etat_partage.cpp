/* ===========================================================================
 *  AI_RC — etat partage : implementation
 *
 *  Un verrou tournant FreeRTOS (portMUX) plutot qu'un mutex : les sections
 *  critiques sont des affectations de champs, quelques dizaines de cycles.
 *  Un mutex y ajouterait un changement de contexte possible, c'est-a-dire la
 *  seule chose qu'on cherche a eviter du cote de la reception.
 *  ========================================================================= */

#include "etat_partage.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static AircInstantane s_etat;
static portMUX_TYPE   s_verrou = portMUX_INITIALIZER_UNLOCKED;

void airc_etat_init(void)
{
    memset(&s_etat, 0, sizeof s_etat);
    /* Tous les champs `*_connu` valent false : la station demarre en ne
       sachant RIEN. C'est la valeur juste — pas zero km/h, pas etat 0. */
}

AircInstantane *airc_etat_verrouiller(void)
{
    taskENTER_CRITICAL(&s_verrou);
    return &s_etat;
}

void airc_etat_liberer(void)
{
    taskEXIT_CRITICAL(&s_verrou);
}

void airc_etat_lire(AircInstantane *sortie)
{
    if (sortie == NULL) { return; }
    taskENTER_CRITICAL(&s_verrou);
    memcpy(sortie, &s_etat, sizeof s_etat);
    taskEXIT_CRITICAL(&s_verrou);
}
