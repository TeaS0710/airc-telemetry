/* ===========================================================================
 *  AI_RC — ecran local de la station sol (CDC EF-503)
 *
 *  Ce module ne fait que TRACER les lignes composees par `presentation.cpp`.
 *  Il ne decide rien, ne convertit rien, n'arrondit rien : toute la matiere
 *  a erreur est en amont, dans un module testable sur PC.
 *
 *  ⚠️ COUT DE L'AFFICHAGE. Une image complete de 128 x 64 represente 1024
 *     octets sur le bus I2C, soit ~24 ms a 400 kHz. C'est plus long que la
 *     periode d'une trame d'etat en mode CLASSIQUE (40 ms) : afficher depuis
 *     le chemin de reception ferait perdre des paquets. D'ou la tache dediee
 *     sur le coeur 0 (config_sol.h §7).
 *  ========================================================================= */

#ifndef AIRC_SOL_AFFICHAGE_H
#define AIRC_SOL_AFFICHAGE_H

#include <stdbool.h>

#include "presentation.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initialise le bus et l'ecran. Rend false si l'ecran ne repond pas.
 * ⚠️ Un ecran absent n'empeche PAS la station de fonctionner : le relais vers
 *    le PC et la voie montante ne dependent pas de lui. L'echec est signale,
 *    pas fatal — mais il est signale, jamais ignore. */
bool airc_affichage_init(void);

/* Trace les cinq lignes. Sans effet si l'initialisation a echoue. */
void airc_affichage_tracer(const AircEcranTexte *ecran);

/* Affiche une panne, en gros, sur deux lignes. Utilise quand la radio refuse
 * de demarrer : c'est le seul canal de diagnostic de la station, le port USB
 * etant integralement reserve au flux binaire vers le PC.
 * La station continue de tourner et retente l'initialisation ; le message le
 * dit, pour que l'operateur sache s'il doit debrancher ou attendre. */
void airc_affichage_panne(const char *ligne1, const char *ligne2);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_SOL_AFFICHAGE_H */
