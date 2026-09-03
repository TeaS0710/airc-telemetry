/* ===========================================================================
 *  AI_RC — trame LIEN, cote station sol : PLUS RIEN N'EST DEFINI ICI
 *
 *  ⚠️ CE FICHIER NE CONTIENT PLUS AUCUNE DEFINITION DE FORMAT, ET C'EST LE
 *     CORRECTIF DU 2 SEPTEMBRE 2026.
 *
 *  La charge de la trame LIEN (`AircLienEtat`, `airc_lien_serialiser`,
 *  `airc_lien_deserialiser`, `AIRC_LIEN_*`) vit desormais dans le noyau
 *  partage : `firmware/commun/trame_lien.h` et `trame_lien.c`.
 *
 *  POURQUOI ELLE A DEMENAGE — ce que son sejour ici coutait :
 *    - la station MESURAIT le RSSI et le SNR, les emettait a chaque paquet, et
 *      le PC ne pouvait pas les lire. `pc/ingest.py` refuse (a juste titre) de
 *      deviner une disposition d'octets : sans decodeur, il publie
 *      `rssi_dbm = None` et compte la trame comme non decodee. EF-309 etait
 *      tenue sur le fil et perdue a l'arrivee ;
 *    - une definition de format qui vit du seul cote de l'emetteur oblige tout
 *      lecteur a la RECOPIER. C'est la fabrique a derive silencieuse que le
 *      noyau commun existe pour interdire.
 *
 *  POURQUOI CE FICHIER SURVIT QUAND MEME :
 *    `principal.cpp` inclut « trame_lien.h » et emploie les noms historiques.
 *    Ces noms n'ont pas change — seul leur lieu de definition a bouge — donc
 *    une simple inclusion suffit, sans alias ni adaptateur. Meme construction
 *    que `firmware/vehicule/src/detections.h`, qui garde ses `DET_DEF_*`
 *    pointant vers les `AIRC_DEF_*` du noyau depuis le 1er septembre.
 *
 *  ⚠️ NE RIEN AJOUTER ICI. Un champ ajoute a la charge LIEN se met dans
 *     `firmware/commun/trame_lien.h`, ou le vehicule, la station et le PC le
 *     lisent avec le meme code — et ou son numero de version le protege.
 *
 *  L'inclusion passe par `airc_trames.h` et non directement par
 *  `commun/trame_lien.h` : les deux fichiers portent le meme nom court, et un
 *  `#include "trame_lien.h"` ecrit ici designerait CE fichier, pas l'autre.
 *  `airc_trames.h` inclut le bon, et c'est de toute facon lui qui definit le
 *  type de trame 0x30 auquel cette charge appartient.
 *  ========================================================================= */

#ifndef AIRC_SOL_TRAME_LIEN_H
#define AIRC_SOL_TRAME_LIEN_H

#include "airc_trames.h"

#endif /* AIRC_SOL_TRAME_LIEN_H */
