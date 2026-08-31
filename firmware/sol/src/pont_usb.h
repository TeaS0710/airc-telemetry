/* ===========================================================================
 *  AI_RC — pont USB CDC natif vers le PC
 *
 *  CDC IF-02 : « Sol <-> PC : USB CDC, trames encadrees (COBS). »
 *
 *  ---------------------------------------------------------------------------
 *  LE CONTRAT DE CE LIEN, EXACTEMENT
 *  ---------------------------------------------------------------------------
 *  Le flux est une suite de BLOCS COBS separes par l'octet 0x00.
 *  Chaque bloc, une fois decode, contient UNE trame AI_RC complete
 *  (synchro A5 5A, en-tete, charge, CRC16), et rien d'autre.
 *
 *  Deux natures de blocs circulent, dans cet ordre pour chaque paquet radio :
 *    1. UNE trame AIRC_T_LIEN (0x30) produite par la station, qui date la
 *       reception et porte RSSI, SNR et les compteurs (EF-309, EF-502) ;
 *    2. les trames du VEHICULE extraites de ce paquet, OCTET POUR OCTET
 *       telles qu'elles ont ete emises (voir relais.h : l'identite est
 *       prouvee, pas supposee).
 *
 *  La trame LIEN precede les trames qu'elle decrit : le PC peut ainsi
 *  appliquer un contexte de reception aux trames qui suivent, sans avoir a
 *  les retenir en attendant de savoir d'ou elles viennent.
 *
 *  ⚠️ ECART CONNU AVEC `pc/ingest.py` DANS SON ETAT ACTUEL. Ce module
 *     ecrit du COBS, comme l'exige IF-02 ; `pc/ingest.py` alimente
 *     aujourd'hui l'analyseur avec les octets bruts du port, sans etape de
 *     decapsulation. Il lui faut donc un decodeur COBS en amont de
 *     `Analyseur.alimenter` — et c'est trivialement detectable : un flux COBS
 *     contient des octets 0x00 aux frontieres de blocs, qu'un flux de trames
 *     brutes ne place jamais la. C'est signale ici parce que c'est le genre
 *     d'ecart qui, non dit, se decouvre au premier essai sur piste.
 *
 *  ---------------------------------------------------------------------------
 *  LA REGLE DE PERTE
 *  ---------------------------------------------------------------------------
 *  L'ecriture n'attend JAMAIS. Si le PC cesse de lire, la station doit
 *  continuer a recevoir la radio : bloquer ici ferait perdre des paquets, et
 *  la perte serait invisible, dans le modem, la ou personne ne la compte.
 *  Un bloc qui ne tient pas dans le tampon est donc perdu ENTIER, jamais
 *  tronque, et compte. Le compteur part dans la trame LIEN suivante : le PC
 *  apprend qu'il lui manque quelque chose (CDC ENF-306).
 *  ========================================================================= */

#ifndef AIRC_SOL_PONT_USB_H
#define AIRC_SOL_PONT_USB_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Prepare le port. A appeler une fois, avant les taches. */
void airc_pont_init(void);

/* Encadre `n` octets en COBS et les emet en un seul bloc atomique.
 * Rend true si le bloc est parti en entier.
 * Rend false — et compte — si le tampon de sortie ne pouvait pas l'accueillir
 * ou si l'ecriture a ete partielle. Dans ce dernier cas un delimiteur isole
 * est emis pour que le PC resynchronise immediatement au lieu de coller deux
 * moities de blocs. */
bool airc_pont_emettre(const uint8_t *octets, size_t n);

/* Lit ce que le PC a envoye. Rend le nombre d'octets copies (0 si rien).
 * Le contenu est une entree HOSTILE : il n'est jamais interprete ici. */
size_t airc_pont_lire(uint8_t *dst, size_t taille_dst);

/* Compteurs de diagnostic — remontes dans la trame LIEN. */
uint32_t airc_pont_blocs_perdus(void);
uint32_t airc_pont_troncatures(void);
uint32_t airc_pont_erreurs_encodage(void);
uint32_t airc_pont_blocs_emis(void);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_SOL_PONT_USB_H */
