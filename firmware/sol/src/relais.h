/* ===========================================================================
 *  AI_RC — relais fidele d'une trame vehicule vers le PC
 *
 *  CDC EF-502 : « relayer vers le PC en CONSERVANT l'horodatage vehicule. »
 *  CDC ENF-301 : la donnee brute n'est jamais ecrasee ni reecrite.
 *
 *  ---------------------------------------------------------------------------
 *  LE PROBLEME, ET POURQUOI IL N'EST PAS THEORIQUE
 *  ---------------------------------------------------------------------------
 *  `airc_analyseur_alimenter()` livre une trame DECODEE (`AircTrame`), pas les
 *  octets d'origine. Pour relayer, il faut donc re-encoder — et un
 *  re-encodage n'est pas toujours l'identite :
 *
 *    - si un vehicule plus recent ajoute des champs a la fin d'une charge de
 *      taille fixe (evolution prevue par CDC EX-01/EX-02), ce decodeur lit ce
 *      qu'il connait et IGNORE la fin. Re-encoder produirait alors une trame
 *      AMPUTEE, avec un CRC valide. Le PC recevrait une trame parfaitement
 *      bien formee, plus courte que celle emise, sans aucun moyen de le
 *      savoir. C'est exactement le defaut que ce projet refuse : une valeur
 *      fausse presentee comme juste.
 *
 *  ---------------------------------------------------------------------------
 *  LA PARADE : PROUVER L'IDENTITE, PAS LA SUPPOSER
 *  ---------------------------------------------------------------------------
 *  Le paquet radio d'origine est encore en memoire quand le rappel est
 *  invoque. On re-encode, puis on CHERCHE la sequence produite dans le paquet
 *  recu :
 *    - trouvee   -> le relais est prouve identique octet pour octet ;
 *    - absente   -> le re-encodage differe de ce qui a ete recu. La trame
 *                   n'est PAS relayee, elle est comptee, et le drapeau
 *                   AIRC_LIEN_D_RELAIS_INFIDELE part dans la trame LIEN.
 *                   L'operateur apprend qu'il lui manque une version de
 *                   firmware ; il n'apprend jamais une valeur fausse.
 *
 *  La recherche est une comparaison de memoire, pas une analyse : elle ne
 *  peut ni interpreter ni sortir de ses bornes. Cout : au plus 255 x 263
 *  comparaisons d'octets par paquet, soit quelques dizaines de microsecondes
 *  a 240 MHz — sans commune mesure avec les 13 ms de temps d'antenne d'un
 *  paquet en mode CLASSIQUE.
 *  ========================================================================= */

#ifndef AIRC_SOL_RELAIS_H
#define AIRC_SOL_RELAIS_H

#include <stdint.h>
#include <stddef.h>

#include "airc_trames.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Codes de retour de `airc_relais_preparer`. */
typedef enum {
    AIRC_RELAIS_FIDELE     =  0,  /* octets identiques a la reception : relayable */
    AIRC_RELAIS_INFIDELE   = -1,  /* re-encodage different : NE PAS relayer */
    AIRC_RELAIS_ENCODAGE   = -2,  /* le re-encodage lui-meme a echoue */
    AIRC_RELAIS_ARGUMENT   = -3
} AircRelaisVerdict;

/* Re-encode `trame` dans `sortie` et prouve que le resultat apparait tel quel
 * dans `paquet`.
 *
 * `longueur_sortie` recoit la taille de la trame re-encodee, y compris quand
 * le verdict est INFIDELE : la longueur reste une information utile pour le
 * diagnostic.
 *
 * Rend un AircRelaisVerdict. */
int airc_relais_preparer(const AircTrame *trame,
                         const uint8_t *paquet, size_t taille_paquet,
                         uint8_t *sortie, size_t taille_sortie,
                         size_t *longueur_sortie);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_SOL_RELAIS_H */
