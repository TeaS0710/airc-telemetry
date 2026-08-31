/* ===========================================================================
 *  AI_RC — cible de fuzzing de l'analyseur en flux
 *
 *  CDC ENF-304 : « Le module de decodage et de validation DOIT resister au
 *  fuzzing : >= 10^8 entrees sans plantage, sans lecture hors bornes, sans
 *  boucle infinie. »
 *
 *  POURQUOI CE N'EST PAS UN LUXE : la station sol lit des octets issus d'un
 *  canal radio bruite. Ce n'est pas une entree « en general correcte », c'est
 *  une ENTREE HOSTILE au sens strict. Un paquet corrompu ne doit jamais faire
 *  tomber la station ni le PC.
 *
 *  Deux modes :
 *    - avec libFuzzer   : clang -fsanitize=fuzzer,address,undefined
 *    - autonome         : generateur pseudo-aleatoire integre, sans dependance
 * ========================================================================= */

#include "../airc_trames.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

static unsigned long g_trames_vues = 0;

static void rappel(const AircTrame *t, AircResultat r, void *ctx)
{
    (void)ctx;
    /* Touche a tous les champs pour que les desinfecteurs voient les acces. */
    volatile uint8_t s = t->type ^ (uint8_t)t->sequence ^ t->longueur_charge;
    if (r == AIRC_OK && (t->type == AIRC_T_ACC || t->type == AIRC_T_GYR)) {
        uint8_t n = t->u.bloc.nb_echantillons;
        if (n > AIRC_BLOC_ECH_MAX) { abort(); }   /* invariant : jamais atteint */
        for (uint8_t i = 0; i < n; ++i) {
            s ^= (uint8_t)t->u.bloc.x[i];
        }
    }
    (void)s;
    g_trames_vues++;
}

int LLVMFuzzerTestOneInput(const uint8_t *donnees, size_t taille);

int LLVMFuzzerTestOneInput(const uint8_t *donnees, size_t taille)
{
    AircAnalyseur a;
    airc_analyseur_init(&a);
    airc_analyseur_alimenter(&a, donnees, taille, rappel, NULL);

    /* Rejoue en fragmentant : le flux radio n'arrive pas aligne. */
    airc_analyseur_init(&a);
    size_t i = 0;
    while (i < taille) {
        size_t bloc = (donnees[i] % 7u) + 1u;
        if (i + bloc > taille) { bloc = taille - i; }
        airc_analyseur_alimenter(&a, donnees + i, bloc, rappel, NULL);
        i += bloc;
    }

    /* Decodage isole sur la meme entree. */
    AircTrame t;
    size_t consomme = 0;
    (void)airc_decoder(donnees, taille, &t, &consomme);
    if (consomme > taille) { abort(); }   /* invariant : jamais depasser */

    return 0;
}

#ifndef AIRC_LIBFUZZER
/* --- Mode autonome : xorshift64*, sans dependance ----------------------- */
static uint64_t g_etat = 0x123456789ABCDEFull;

static uint64_t suivant(void)
{
    g_etat ^= g_etat >> 12;
    g_etat ^= g_etat << 25;
    g_etat ^= g_etat >> 27;
    return g_etat * 0x2545F4914F6CDD1Dull;
}

int main(int argc, char **argv)
{
    unsigned long iterations = 1000000ul;
    if (argc > 1) { iterations = strtoul(argv[1], NULL, 10); }
    if (argc > 2) { g_etat = strtoull(argv[2], NULL, 10) | 1ull; }

    uint8_t tampon[2048];
    unsigned long total_octets = 0;

    printf("fuzzing autonome : %lu iterations\n", iterations);

    for (unsigned long k = 0; k < iterations; ++k) {
        size_t n = (size_t)(suivant() % sizeof tampon);

        /* Trois regimes, pour couvrir a la fois le bruit pur et les entrees
           qui ressemblent a des trames — ce sont ces dernieres qui trouvent
           les vrais defauts. */
        unsigned regime = (unsigned)(suivant() % 3u);

        if (regime == 0u) {
            for (size_t i = 0; i < n; ++i) { tampon[i] = (uint8_t)suivant(); }
        } else if (regime == 1u) {
            /* Bruit sature en mots de synchro */
            for (size_t i = 0; i < n; ++i) {
                uint64_t r = suivant();
                tampon[i] = ((r & 3u) == 0u) ? AIRC_SYNC0
                          : ((r & 3u) == 1u) ? AIRC_SYNC1
                          : (uint8_t)(r >> 8);
            }
        } else {
            /* Vraies trames, puis corruption d'un octet au hasard */
            size_t pos = 0;
            while (pos + AIRC_TRAME_MAX < n) {
                uint8_t charge[AIRC_CHARGE_MAX];
                uint8_t lc = (uint8_t)(suivant() % 64u);
                for (uint8_t i = 0; i < lc; ++i) { charge[i] = (uint8_t)suivant(); }
                int m = airc_encoder((uint8_t)(suivant() % 256u),
                                     (uint16_t)suivant(), charge, lc,
                                     tampon + pos, n - pos);
                if (m <= 0) { break; }
                pos += (size_t)m;
            }
            n = pos;
            if (n > 0) {
                size_t c = (size_t)(suivant() % n);
                tampon[c] ^= (uint8_t)(1u << (suivant() % 8u));
            }
        }

        LLVMFuzzerTestOneInput(tampon, n);
        total_octets += n;

        if ((k % 200000ul) == 0ul && k > 0ul) {
            printf("  %lu iterations, %lu Mo, %lu trames extraites\n",
                   k, total_octets / 1000000ul, g_trames_vues);
            fflush(stdout);
        }
    }

    printf("OK — %lu iterations, %lu octets, %lu trames extraites, aucun plantage\n",
           iterations, total_octets, g_trames_vues);
    return 0;
}
#endif
