/* ===========================================================================
 *  AI_RC — encadrement COBS du pont USB station sol <-> PC
 *
 *  CDC IF-02 : « Sol <-> PC : USB CDC, trames encadrees (COBS). »
 *
 *  POURQUOI UN ENCADREMENT ALORS QUE LES TRAMES ONT DEJA UN MOT DE SYNCHRO.
 *  Le mot de synchro A5 5A peut apparaitre par hasard dans une charge utile ;
 *  l'analyseur s'en sort par le CRC, mais au prix d'une resynchronisation qui
 *  peut avaler une trame voisine. COBS donne une frontiere de bloc EXACTE :
 *  l'octet 0x00 n'apparait nulle part ailleurs, par construction. Une
 *  corruption ne peut donc pas deborder sur le bloc suivant.
 *
 *  PROPRIETES DE COBS (Cheshire & Baker, 1999) :
 *    - la sortie ne contient AUCUN octet nul, sauf le delimiteur final ;
 *    - le surcout est de 1 octet, plus 1 octet par tranche de 254 ;
 *    - la resynchronisation apres corruption coute au plus un bloc.
 *
 *  CE MODULE NE DEPEND DE RIEN : ni Arduino, ni FreeRTOS, ni allocation. Il
 *  se compile et se teste sur PC, ce qui est la seule facon serieuse de
 *  verifier un codec sur entree hostile (CDC ENF-304).
 *
 *  ⚠️ Le DECODEUR lit ce qui vient du PC : c'est une entree a traiter comme
 *     hostile (EF-505). Il ne fait aucune hypothese sur son entree, ne sort
 *     jamais de son tampon, et signale explicitement chaque rejet.
 *  ========================================================================= */

#ifndef AIRC_SOL_COBS_H
#define AIRC_SOL_COBS_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Taille maximale de sortie pour `n` octets d'entree :
 *   n              octets de donnees
 * + 1 + n/254      octets de code (un par groupe de 254 non nuls)
 * + 1              delimiteur
 * Le calcul est volontairement majorant : il ne depend pas du contenu. */
#define AIRC_COBS_TAILLE_ENCODEE_MAX(n)  ((size_t)(n) + ((size_t)(n) / 254u) + 2u)

/* ---------------------------------------------------------------------------
 *  Encodage
 *
 *  Encode `n` octets et AJOUTE le delimiteur 0x00 final.
 *  Rend le nombre d'octets ecrits, delimiteur compris, ou 0 si `taille_dst`
 *  est insuffisante ou si un argument est invalide.
 *
 *  ⚠️ Rendre 0 plutot que d'ecrire une sortie tronquee : un bloc COBS
 *     incomplet serait indiscernable d'un bloc corrompu par la liaison.
 * ------------------------------------------------------------------------- */
size_t airc_cobs_encoder(const uint8_t *src, size_t n,
                         uint8_t *dst, size_t taille_dst);

/* ---------------------------------------------------------------------------
 *  Decodage en flux
 *
 *  Etat d'un decodeur. Taille de bloc fixe, aucune allocation (CDC ENF-101).
 *  `AIRC_COBS_BLOC_MAX` borne la taille d'un bloc DECODE accepte ; tout bloc
 *  plus long est rejete et compte, jamais tronque silencieusement.
 * ------------------------------------------------------------------------- */
#ifndef AIRC_COBS_BLOC_MAX
#define AIRC_COBS_BLOC_MAX  300u
#endif

typedef struct {
    uint8_t  bloc[AIRC_COBS_BLOC_MAX];
    size_t   remplissage;
    uint8_t  code;          /* nombre d'octets restants dans le groupe courant */
    uint8_t  reste;
    bool     debut_groupe;  /* le prochain octet est un octet de code */
    bool     bloc_perdu;    /* le bloc courant est deja condamne */

    /* Diagnostic — aucun rejet ne disparait sans trace (CDC ENF-306). */
    uint32_t nb_blocs_livres;
    uint32_t nb_blocs_trop_longs;
    uint32_t nb_blocs_malformes;   /* groupe incomplet a l'arrivee du delimiteur */
    uint32_t nb_octets_rejetes;
} AircCobsDecodeur;

/* Rappel invoque pour chaque bloc complet et bien forme. */
typedef void (*AircCobsRappel)(const uint8_t *bloc, size_t n, void *contexte);

void airc_cobs_decodeur_init(AircCobsDecodeur *d);

/* Consomme `n` octets. Invoque `rappel` pour chaque bloc decode.
 * Survit a n'importe quelle sequence d'octets : c'est le contrat. */
void airc_cobs_decodeur_alimenter(AircCobsDecodeur *d,
                                  const uint8_t *octets, size_t n,
                                  AircCobsRappel rappel, void *contexte);

#ifdef __cplusplus
}
#endif

#endif /* AIRC_SOL_COBS_H */
